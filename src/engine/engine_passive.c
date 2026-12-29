// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "engine/engine_passive.h"

#include <limits.h>
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include "engine/engine_callback.h"
#include "engine/engine_core_constraint.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_plugin.h"
#include "engine/engine_sleep.h"
#include "engine/engine_support.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"


//----------------------------- passive forces -----------------------------------------------------


// passive forces for interpolated flex (stretch + bending)
static void mj_flexPassiveInterp(const mjModel* m, mjData* d, int f,
                                 int enbl_spring, int enbl_damper) {
  // check if we have any work to do (element 0 may be an empty cell with zero stiffness)
  if (m->flex_edgeequality[f] == 3 || !mj_flexHasStiffness(m, f)) {
    return;
  }
  enbl_damper = enbl_damper && (m->flex_damping[f] != 0);
  if (!enbl_spring && !enbl_damper) {
    return;
  }

  mjtNum* k = m->flex_stiffness + m->flex_stiffnessadr[f];
  int nodenum = m->flex_nodenum[f];

  int order = m->flex_interp[f];
  if (order <= 0) {
    return;
  }
  int cx = m->flex_cellnum[3*f+0];
  int cy = m->flex_cellnum[3*f+1];
  int cz = m->flex_cellnum[3*f+2];
  int npe = (order+1)*(order+1)*(order+1);
  int nelem_fe = cx * cy * cz;

  mj_markStack(d);

  // allocate global arrays
  mjtNum* xpos_g = mjSTACKALLOC(d, 3*nodenum, mjtNum);
  mjtNum* vel_g = mjSTACKALLOC(d, 3*nodenum, mjtNum);
  mjtNum* frc_g = mjSTACKALLOC(d, 3*nodenum, mjtNum);
  mjtNum* dmp_g = mjSTACKALLOC(d, 3*nodenum, mjtNum);
  mjtNum* xpos0 = m->flex_node0 + 3*m->flex_nodeadr[f];
  int* bodyid = m->flex_nodebodyid + m->flex_nodeadr[f];

  // gather global node positions and velocities (unrotated)
  mju_flexGatherState(m, d, f, xpos_g, enbl_damper ? vel_g : NULL);

  // zero global force accumulators
  mju_zero(frc_g, 3*nodenum);
  mju_zero(dmp_g, 3*nodenum);

  // per-element arrays (sized for npe)
  mjtNum* xpos_e = mjSTACKALLOC(d, 3*npe, mjtNum);
  mjtNum* vel_e = mjSTACKALLOC(d, 3*npe, mjtNum);
  mjtNum* xpos0_e = mjSTACKALLOC(d, 3*npe, mjtNum);
  mjtNum* displ_e = mjSTACKALLOC(d, 3*npe, mjtNum);
  mjtNum* frc_e = mjSTACKALLOC(d, 3*npe, mjtNum);
  mjtNum* dmp_e = mjSTACKALLOC(d, 3*npe, mjtNum);
  int* gindices = mjSTACKALLOC(d, npe, int);

  // stretch forces
  for (int fe = 0; fe < nelem_fe; fe++) {
    // get element stiffness matrix
    mjtNum* k_elem = k + fe * 3*npe * 3*npe;

    // skip empty elements (zero stiffness)
    if (k_elem[0] == 0) {
      continue;
    }

    // gather element-local node data and compute corotational rotation
    mjtNum quat[4];
    int ci = fe / (cy * cz);
    int cj = (fe / cz) % cy;
    int ck = fe % cz;
    mju_flexGatherCellState(order, cy, cz, ci, cj, ck, xpos_g, enbl_damper ? vel_g : NULL,
                            xpos0, xpos_e, enbl_damper ? vel_e : NULL, xpos0_e, gindices,
                            quat);

    // rotate to corotational frame
    if (enbl_spring) {
      for (int n = 0; n < npe; n++) {
        mju_rotVecQuat(xpos_e+3*n, xpos_e+3*n, quat);
      }
    }
    if (enbl_damper) {
      for (int n = 0; n < npe; n++) {
        mju_rotVecQuat(vel_e+3*n, vel_e+3*n, quat);
      }
    }

    // compute displacement
    for (int n = 0; n < npe; n++) {
      mju_addScl3(displ_e+3*n, xpos_e+3*n, xpos0_e+3*n, -1);
    }

    // subtract cell-center plastic displacement in corotational frame
    if (m->flex_plasticadr[f] >= 0) {
      const mjtNum* sp = d->plastic + m->flex_plasticadr[f] + 6 * fe;
      for (int n = 0; n < npe; n++) {
        mjtNum dx0[3];
        mju_sub3(dx0, xpos0_e + 3*n, xpos0_e);
        displ_e[3*n + 0] -= sp[0]*dx0[0] + sp[3]*dx0[1]/2 + sp[4]*dx0[2]/2;
        displ_e[3*n + 1] -= sp[3]*dx0[0]/2 + sp[1]*dx0[1] + sp[5]*dx0[2]/2;
        displ_e[3*n + 2] -= sp[4]*dx0[0]/2 + sp[5]*dx0[1]/2 + sp[2]*dx0[2];
      }
    }

    // compute force in corotational frame
    if (enbl_spring) {
      mju_mulMatVec(frc_e, k_elem, displ_e, 3*npe, 3*npe);
    }
    if (enbl_damper) {
      mju_mulMatVec(dmp_e, k_elem, vel_e, 3*npe, 3*npe);
    }

    // rotate back to global frame and scatter using node indices
    mju_negQuat(quat, quat);
    for (int n = 0; n < npe; n++) {
      int gidx = gindices[n];
      if (enbl_spring) {
        mjtNum qfrc[3];
        mju_rotVecQuat(qfrc, frc_e+3*n, quat);
        mju_addTo3(frc_g + 3*gidx, qfrc);
      }
      if (enbl_damper) {
        mjtNum qdmp[3];
        mju_rotVecQuat(qdmp, dmp_e+3*n, quat);
        mju_addTo3(dmp_g + 3*gidx, qdmp);
      }
    }
  }

  // apply accumulated forces to bodies
  for (int i = 0; i < nodenum; i++) {
    mju_scl3(dmp_g+3*i, dmp_g+3*i, m->flex_damping[f]);
    int bid = bodyid[i];
    int nidx = i + m->flex_nodeadr[f];

    // fast path: node at the origin of its own body with ordered XYZ slides and no moving
    // ancestors (J = R_body), direct DOF write; otherwise (e.g. nodes on or under a jointed
    // parent) the force must also reach the ancestor dofs
    if (m->body_dofnum[bid] == 3 && mj_flexBodySimple(m, bid) &&
        (m->flex_centered[f] ||
         (m->flex_node[3*nidx+0] == 0 &&
          m->flex_node[3*nidx+1] == 0 &&
          m->flex_node[3*nidx+2] == 0))) {
      if (enbl_spring) {
        mjtNum qfrc_loc[3];
        mju_mulMatTVec3(qfrc_loc, d->xmat+9*bid, frc_g+3*i);
        mju_addTo3(d->qfrc_spring + m->body_dofadr[bid], qfrc_loc);
      }
      if (enbl_damper) {
        mjtNum qdmp_loc[3];
        mju_mulMatTVec3(qdmp_loc, d->xmat+9*bid, dmp_g+3*i);
        mju_addTo3(d->qfrc_damper + m->body_dofadr[bid], qdmp_loc);
      }
    } else {
      if (enbl_spring) mj_applyFT(m, d, frc_g+3*i, 0, xpos_g+3*i, bid, d->qfrc_spring);
      if (enbl_damper) mj_applyFT(m, d, dmp_g+3*i, 0, xpos_g+3*i, bid, d->qfrc_damper);
    }
  }

  mj_freeStack(d);
}


// passive forces for 2D flex bending (area-weighted dependent-normal Crouzeix-Raviart;
// shared by standard 2D flexes and shrink-wrapped shell cages with flex_interp < 0)
static void mj_flexPassiveBend(const mjModel* m, mjData* d, int f,
                               int enbl_spring, int enbl_damper) {
  int is_cage = m->flex_interp[f] < 0;
  if (!is_cage && m->flex_dim[f] != 2) {
    return;
  }

  int bendingadr = m->flex_bendingadr[f];
  if (bendingadr < 0) {
    return;
  }
  mjtNum damp = enbl_damper ? m->flex_damping[f] : 0;
  enbl_damper = (damp != 0);
  if (!enbl_spring && !enbl_damper) {
    return;
  }

  int vertnum = is_cage ? m->flex_nodenum[f] : m->flex_vertnum[f];
  int edgenum = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
  int elemnum = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
  const mjtNum* b = m->flex_bending + bendingadr;
  const mjtNum* M_base = b + edgenum;
  const mjtNum* bend_plastic = NULL;
  if (m->flex_plasticadr[f] >= 0 && (m->flex_plasticmode[f] & 1)) {
    int stretch_pnum = (m->flex_plasticmode[f] & 2) ? 3 * elemnum : 0;
    bend_plastic = d->plastic + m->flex_plasticadr[f] + stretch_pnum;
  }

  mj_markStack(d);
  const int* fedge = m->flex_edge + 2*m->flex_edgeadr[f];
  const int* fflap = m->flex_edgeflap + 2*m->flex_edgeadr[f];
  const int* eedges = m->flex_elemedge + m->flex_elemedgeadr[f];
  if (is_cage) {
    int *ce = NULL, *cf = NULL, *cee = NULL;
    mj_flexCageTopoStack(m, d, f, NULL, &cee, &ce, &cf);
    fedge = ce;
    fflap = cf;
    eedges = cee;
  }
  mjtNum* xpos = is_cage ? mjSTACKALLOC(d, 3*vertnum, mjtNum)
                         : (d->flexvert_xpos + 3*m->flex_vertadr[f]);
  if (is_cage) {
    mju_flexGatherState(m, d, f, xpos, NULL);
  }
  mjtNum* vvel = enbl_damper ? mjSTACKALLOC(d, 3*vertnum, mjtNum) : NULL;
  mjtNum* spring = enbl_spring ? mjSTACKALLOC(d, 3*vertnum, mjtNum) : NULL;
  mjtNum* damper = enbl_damper ? mjSTACKALLOC(d, 3*vertnum, mjtNum) : NULL;
  mjtNum* dtheta = enbl_spring ? mjSTACKALLOC(d, edgenum, mjtNum) : NULL;
  mjtNum* dtheta_dot = enbl_damper ? mjSTACKALLOC(d, edgenum, mjtNum) : NULL;
  mjtNum* tau_spring = enbl_spring ? mjSTACKALLOC(d, edgenum, mjtNum) : NULL;
  mjtNum* tau_damp = enbl_damper ? mjSTACKALLOC(d, edgenum, mjtNum) : NULL;
  mjtNum* grads = mjSTACKALLOC(d, 12*edgenum, mjtNum);
  mjtByte* valid = mjSTACKALLOC(d, edgenum, mjtByte);

  if (enbl_spring) {
    mju_zero(spring, 3*vertnum);
    mju_zero(dtheta, edgenum);
    mju_zero(tau_spring, edgenum);
  }
  if (enbl_damper) {
    mju_zero(damper, 3*vertnum);
    mju_zero(dtheta_dot, edgenum);
    mju_zero(tau_damp, edgenum);
    if (is_cage) {
      mj_flexNodeGather(m, d, f, vvel, d->qvel);
    } else {
      mj_flexGather(m, d, f, vvel, d->qvel);
    }
  }

  // pass 1: dihedral angles, angle rates, and vertex gradients per interior edge
  for (int e = 0; e < edgenum; e++) {
    valid[e] = 0;
    const int* flap = fflap + 2*e;
    if (flap[1] == -1) {
      continue;
    }
    const int* edge = fedge + 2*e;
    int v[4] = {edge[0], edge[1], flap[0], flap[1]};
    mjtNum theta = 0;
    mjtNum grad[4][3];
    if (!mj_dihedralAngleGrad(xpos + 3*v[0], xpos + 3*v[1],
                              xpos + 3*v[2], xpos + 3*v[3],
                              enbl_spring ? &theta : NULL, grad)) {
      continue;
    }
    valid[e] = 1;
    mju_copy(grads + 12*e, &grad[0][0], 12);
    if (enbl_spring) {
      mjtNum ref = b[e] + (bend_plastic ? bend_plastic[e] : 0);
      dtheta[e] = mj_wrapAngle(theta - ref);
    }
    if (enbl_damper) {
      mjtNum rate = 0;
      for (int i = 0; i < 4; i++) {
        rate += mju_dot3(grad[i], vvel + 3*v[i]);
      }
      dtheta_dot[e] = rate;
    }
  }

  // pass 2: accumulate edge torques tau_e += (M_T * q_T)_k per triangle
  for (int t = 0; t < elemnum; t++) {
    const mjtNum* Mt = M_base + mjSHELL_BEND_SIZE*t;
    int e0 = eedges[3*t+0];
    int e1 = eedges[3*t+1];
    int e2 = eedges[3*t+2];
    if (enbl_spring) {
      mjtNum q0 = dtheta[e0], q1 = dtheta[e1], q2 = dtheta[e2];
      tau_spring[e0] += Mt[0]*q0 + Mt[1]*q1 + Mt[2]*q2;
      tau_spring[e1] += Mt[1]*q0 + Mt[3]*q1 + Mt[4]*q2;
      tau_spring[e2] += Mt[2]*q0 + Mt[4]*q1 + Mt[5]*q2;
    }
    if (enbl_damper) {
      mjtNum r0 = dtheta_dot[e0], r1 = dtheta_dot[e1], r2 = dtheta_dot[e2];
      tau_damp[e0] += Mt[0]*r0 + Mt[1]*r1 + Mt[2]*r2;
      tau_damp[e1] += Mt[1]*r0 + Mt[3]*r1 + Mt[4]*r2;
      tau_damp[e2] += Mt[2]*r0 + Mt[4]*r1 + Mt[5]*r2;
    }
  }

  // pass 3: scatter edge torques to the 4 flap vertices
  for (int e = 0; e < edgenum; e++) {
    if (!valid[e]) {
      continue;
    }
    const int* edge = fedge + 2*e;
    const int* flap = fflap + 2*e;
    int v[4] = {edge[0], edge[1], flap[0], flap[1]};
    const mjtNum* g = grads + 12*e;
    if (enbl_spring && tau_spring[e] != 0) {
      mjtNum ts = tau_spring[e];
      for (int i = 0; i < 4; i++) {
        mji_addToScl3(spring + 3*v[i], g + 3*i, ts);
      }
    }
    if (enbl_damper && tau_damp[e] != 0) {
      mjtNum td = tau_damp[e];
      for (int i = 0; i < 4; i++) {
        mji_addToScl3(damper + 3*v[i], g + 3*i, td);
      }
    }
  }

  if (is_cage) {
    if (enbl_spring) mj_flexNodeScatter(m, d, f, d->qfrc_spring, spring, -1);
    if (enbl_damper) mj_flexNodeScatter(m, d, f, d->qfrc_damper, damper, -damp);
  } else {
    if (enbl_spring) mj_flexScatter(m, d, f, d->qfrc_spring, spring, -1);
    if (enbl_damper) mj_flexScatter(m, d, f, d->qfrc_damper, damper, -damp);
  }

  mj_freeStack(d);
}


// passive forces for 1D flex bending: isotropic discrete elastic rod without twist, see
// Bergou et al., "Discrete Elastic Rods", https://www.cs.columbia.edu/cg/pdfs/143-rods.pdf
//   energy per hinge: k |kb|^2, with k = EI / (|e0| + |e1|) in the reference; curved references
//   compare kb with its reference value up to rotations about the edges, see mjROD_HINGE_SIZE
//   damping: Rayleigh, restricted so that rigid rotations are not damped
static void mj_flexPassiveBend1D(const mjModel* m, mjData* d, int f,
                                 int enbl_spring, int enbl_damper) {
  int bendingadr = m->flex_bendingadr[f];
  if (bendingadr < 0) {
    return;
  }
  mjtNum damp = enbl_damper ? m->flex_damping[f] : 0;
  enbl_damper = (damp != 0);
  if (!enbl_spring && !enbl_damper) {
    return;
  }

  const mjtNum* b = m->flex_bending + bendingadr;
  int nhinge = (int)b[0];
  int vertnum = m->flex_vertnum[f];
  const mjtNum* xpos = d->flexvert_xpos + 3*m->flex_vertadr[f];

  mj_markStack(d);
  mjtNum* vvel = enbl_damper ? mjSTACKALLOC(d, 3*vertnum, mjtNum) : NULL;
  mjtNum* frc = mjSTACKALLOC(d, 3*vertnum, mjtNum);
  mjtNum* dmp = mjSTACKALLOC(d, 3*vertnum, mjtNum);
  mju_zero(frc, 3*vertnum);
  mju_zero(dmp, 3*vertnum);
  if (enbl_damper) {
    mj_flexGather(m, d, f, vvel, d->qvel);
  }

  // under discrete, also record the bending stiffness of each per-edge twist angle in efm_ck so
  // mj_effShift (which runs after mj_passive in mj_fwdVelocity) and the qH backbone see it
  int need_ktheta = enbl_spring && d->efm_active && d->efm_ck && mj_effCouplings(m);
  mjtNum* ktheta = need_ktheta ? mjSTACKALLOC(d, nhinge + 1, mjtNum) : NULL;
  mjtNum* Wd_chain = enbl_damper ? mjSTACKALLOC(d, 9*nhinge, mjtNum) : NULL;
  if (mj_rodChain(m, d, f, NULL, enbl_spring ? frc : NULL,
                  enbl_spring ? d->qfrc_spring : NULL, NULL, Wd_chain, ktheta, NULL)) {
    if (ktheta) {
      mjtNum h = m->opt.timestep;
      for (int e = 0; e <= nhinge; e++) {
        int j = mj_rodChainTwistJnt(m, f, e);
        if (j >= 0) {
          int padr = m->jnt_qposadr[j];
          int dadr = m->jnt_dofadr[j];
          const mjtNum* spoly = m->jnt_stiffnesspoly + mjNPOLY*j;
          const mjtNum* qspring = m->jnt_plasticadr[j] >= 0 ?
                                  d->plastic + m->jnt_plasticadr[j] :
                                  m->qpos_spring + padr;
          mjtNum kjnt = (m->jnt_stiffness[j] != 0 || !mju_isZero(spoly, mjNPOLY)) ?
                        mju_max(0, mjd_xPolyForce(m->jnt_stiffness[j], spoly,
                                                  d->qpos[padr] - qspring[0], mjNPOLY, 0)) : 0;
          d->efm_ck[dadr] = h * (kjnt + ktheta[e]);
        }
      }
    }
    if (enbl_damper) {
      int va = m->flex_vertadr[f];
      int b0 = m->flex_vertbodyid[va + (int)b[1 + 0]];
      int bT = m->flex_vertbodyid[va + (int)b[1 + mjROD_HINGE_SIZE*(nhinge - 1) + 2]];
      int root_clamped, tail_clamped;
      mj_rodClampedEnds(m, f, &root_clamped, &tail_clamped);
      for (int h = 0; h < nhinge; h++) {
        const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
        int v[3] = {(int)hinge[0], (int)hinge[1], (int)hinge[2]};
        mjtNum kb[3], J[27], udot[3] = {0}, wd[3] = {0};
        if (!mj_rodHinge(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], kb, J)) {
          continue;
        }
        for (int r = 0; r < 3; r++) {
          for (int i = 0; i < 3; i++) {
            udot[r] += mju_dot3(J + 9*r + 3*i, vvel + 3*v[i]);
          }
        }
        mju_mulMatVec3(wd, Wd_chain + 9*h, udot);
        for (int i = 0; i < 3; i++) {
          for (int c = 0; c < 3; c++) {
            for (int r = 0; r < 3; r++) {
              dmp[3*v[i]+c] -= J[9*r + 3*i + c] * wd[r];
            }
          }
        }

        // frame-indifferent torsional Rayleigh damping on relative material twist rate
        mjtNum kt = hinge[8];
        int jnt1 = mj_rodChainTwistJnt(m, f, h + 1);
        int jnt0 = mj_rodChainTwistJnt(m, f, h);
        if (kt > 0 && (jnt0 >= 0 || jnt1 >= 0)) {
          mjtNum e0[3], e1[3];
          mju_sub3(e0, xpos + 3*v[1], xpos + 3*v[0]);
          mju_sub3(e1, xpos + 3*v[2], xpos + 3*v[1]);
          mjtNum l0 = mju_norm3(e0), l1 = mju_norm3(e1);
          if (l0 >= mjMINVAL && l1 >= mjMINVAL) {
            mjtNum w0 = 0;
            if (jnt0 >= 0) {
              w0 = d->qvel[m->jnt_dofadr[jnt0]];
            } else if (h == 0 && root_clamped && b0 > 0) {
              w0 = mju_dot3(d->cvel + 6*b0, e0) / l0;
            }
            int tail = (h == nhinge - 1 && tail_clamped && bT > 0);
            mjtNum w1 = 0;
            if (jnt1 >= 0) {
              w1 = d->qvel[m->jnt_dofadr[jnt1]];
            } else if (tail) {
              w1 = mju_dot3(d->cvel + 6*bT, e1) / l1;
            }
            mjtNum dv0[3], dv1[3];
            mju_sub3(dv0, vvel + 3*v[1], vvel + 3*v[0]);
            mju_sub3(dv1, vvel + 3*v[2], vvel + 3*v[1]);
            mjtNum gamma_dot = (w1 - w0) + mju_dot3(kb, dv0) / (2*l0) + mju_dot3(kb, dv1) / (2*l1);
            mjtNum tau_unscaled = 2 * kt * gamma_dot;
            mjtNum tau_d = damp * tau_unscaled;
            if (jnt1 >= 0) {
              d->qfrc_damper[m->jnt_dofadr[jnt1]] -= tau_d;
            } else if (tail) {
              mjtNum tau_bT[3];
              mju_scl3(tau_bT, e1, -tau_d / l1);
              int bw = m->body_weldid[bT];
              for (int i = m->body_dofadr[bw] + m->body_dofnum[bw] - 1;
                   i >= 0; i = m->dof_parentid[i]) {
                d->qfrc_damper[i] += mju_dot3(d->cdof + 6*i, tau_bT);
              }
            }
            if (jnt0 >= 0) {
              d->qfrc_damper[m->jnt_dofadr[jnt0]] += tau_d;
            } else if (h == 0 && root_clamped && b0 > 0) {
              mjtNum tau_b0[3];
              mju_scl3(tau_b0, e0, tau_d / l0);
              int bw = m->body_weldid[b0];
              for (int i = m->body_dofadr[bw] + m->body_dofnum[bw] - 1;
                   i >= 0; i = m->dof_parentid[i]) {
                d->qfrc_damper[i] += mju_dot3(d->cdof + 6*i, tau_b0);
              }
            }
            mji_addToScl3(dmp + 3*v[0], kb,  tau_unscaled / (2*l0));
            mji_addToScl3(dmp + 3*v[1], kb, -tau_unscaled / (2*l0) + tau_unscaled / (2*l1));
            mji_addToScl3(dmp + 3*v[2], kb, -tau_unscaled / (2*l1));
          }
        }
      }
    }
    if (enbl_spring) {
      mj_flexScatter(m, d, f, d->qfrc_spring, frc, 1);
    }
    if (enbl_damper) {
      mj_flexScatter(m, d, f, d->qfrc_damper, dmp, damp);
    }
    mj_freeStack(d);
    return;
  }

  int has_twist = mj_rodHasTwist(m, f);
  for (int h = 0; h < nhinge; h++) {
    const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
    int nvrt = mj_rodHingeVert(hinge);
    int v[4] = {(int)hinge[0], (int)hinge[1], (int)hinge[2], (int)hinge[3]};

    // w: weight in kb (single hinge) or om (hinge pair) space, mapped to vertex forces as -J'w
    mjtNum J[48], w[4] = {0}, Wd[16];
    if (nvrt == 3) {
      mjtNum kb[3];
      if (!mj_rodHinge(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], kb, J)) {
        continue;
      }
      mj_rodHingeWeights(enbl_spring ? w : NULL, NULL, enbl_damper ? Wd : NULL,
                         kb, hinge[4], mj_rodSingleKb0(m, d, f, hinge, has_twist));
    } else {
      mjtNum om[4], prm[4];
      if (!mj_rodPair(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], xpos + 3*v[3], om, J)) {
        continue;
      }
      mj_rodPairPrm(m, d, f, h, hinge, has_twist, prm);
      mj_rodPairWeights(enbl_spring ? w : NULL, NULL, enbl_damper ? Wd : NULL,
                        om, hinge[4], hinge[5], prm);
    }

    // damper weight: Wd J vel
    mjtNum wd[4] = {0};
    if (enbl_damper) {
      mjtNum udot[4] = {0};
      for (int r = 0; r < nvrt; r++) {
        for (int i = 0; i < nvrt; i++) {
          udot[r] += mju_dot3(J + 3*nvrt*r + 3*i, vvel + 3*v[i]);
        }
      }
      mju_mulMatVec(wd, Wd, udot, nvrt, nvrt);
    }

    for (int i = 0; i < nvrt; i++) {
      for (int c = 0; c < 3; c++) {
        for (int r = 0; r < nvrt; r++) {
          frc[3*v[i]+c] -= J[3*nvrt*r + 3*i + c] * w[r];
          dmp[3*v[i]+c] -= J[3*nvrt*r + 3*i + c] * wd[r];
        }
      }
    }
  }

  if (enbl_spring) mj_flexScatter(m, d, f, d->qfrc_spring, frc, 1);
  if (enbl_damper) mj_flexScatter(m, d, f, d->qfrc_damper, dmp, damp);

  mj_freeStack(d);
}


// passive forces for flex stretch
static void mj_flexPassiveStretch(const mjModel* m, mjData* d, int f,
                                  int enbl_spring, int enbl_damper) {
  int stiffnessadr = m->flex_stiffnessadr[f];
  if (stiffnessadr < 0) {
    return;
  }
  if (!mj_flexHasStiffness(m, f)) {
    return;
  }
  mjtNum* k = m->flex_stiffness + stiffnessadr;

  // Rayleigh damping coefficient, 0 if disabled
  mjtNum kD = enbl_damper && m->opt.timestep > 0 ? m->flex_damping[f] / m->opt.timestep : 0;
  if (!enbl_spring && !kD) {
    return;
  }

  int is_cage = m->flex_interp[f] < 0;
  int dim = is_cage ? 2 : m->flex_dim[f];
  int snh = !is_cage && dim == 3 && k[21] != 0;
  int vertnum = is_cage ? m->flex_nodenum[f] : m->flex_vertnum[f];
  int elemnum = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
  int edgenum = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
  const mjtNum* plastic = m->flex_plasticadr[f] >= 0 && (m->flex_plasticmode[f] & 2) ?
                          d->plastic + m->flex_plasticadr[f] : NULL;

  mj_markStack(d);
  const int* elem = m->flex_elem + m->flex_elemdataadr[f];
  const int* edgeelem = m->flex_elemedge + m->flex_elemedgeadr[f];
  mjtNum* xpos = is_cage ? mjSTACKALLOC(d, 3*vertnum, mjtNum)
                         : (d->flexvert_xpos + 3*m->flex_vertadr[f]);
  mjtNum* deformed = NULL;
  mjtNum* vel = NULL;
  const mjtNum* reference = NULL;
  if (is_cage) {
    int ncg = mj_flexCageEdgeNum(m, f);
    int *cel = NULL, *cee = NULL, *cedge = NULL;
    mj_flexCageTopoStack(m, d, f, &cel, &cee, &cedge, NULL);
    elem = cel;
    edgeelem = cee;
    mjtNum* vvel = kD ? mjSTACKALLOC(d, 3*vertnum, mjtNum) : NULL;
    mju_flexGatherState(m, d, f, xpos, NULL);
    if (kD) {
      mj_flexNodeGather(m, d, f, vvel, d->qvel);
    }
    deformed = mjSTACKALLOC(d, ncg, mjtNum);
    vel = kD ? mjSTACKALLOC(d, ncg, mjtNum) : NULL;
    mjtNum* ref_buf = mjSTACKALLOC(d, ncg, mjtNum);
    mj_flexCageEdgeLen0(m, f, cedge, ncg, ref_buf);
    reference = ref_buf;
    for (int e = 0; e < ncg; e++) {
      int n0 = cedge[2*e+0], n1 = cedge[2*e+1];
      mjtNum dif[3];
      mju_sub3(dif, xpos + 3*n1, xpos + 3*n0);
      mjtNum len = mju_norm3(dif);
      deformed[e] = len;
      if (kD) {
        mjtNum dv[3];
        mju_sub3(dv, vvel + 3*n1, vvel + 3*n0);
        vel[e] = len > mjMINVAL ? mju_dot3(dif, dv) / len : 0;
      }
    }
  } else {
    deformed = d->flexedge_length + m->flex_edgeadr[f];
    vel = d->flexedge_velocity + m->flex_edgeadr[f];
    reference = m->flexedge_length0 + m->flex_edgeadr[f];
  }

  mjtNum* frc = mjSTACKALLOC(d, 3*vertnum, mjtNum);
  mjtNum* dmp = mjSTACKALLOC(d, 3*vertnum, mjtNum);
  mju_zero(frc, 3*vertnum);
  mju_zero(dmp, 3*vertnum);

  // precompute per-edge squared-length differences and damping elongations once per unique edge
  mjtNum* edge_dsq = (enbl_spring && edgenum > 0) ? mjSTACKALLOC(d, edgenum, mjtNum) : NULL;
  mjtNum* edge_damp = (!snh && kD && edgenum > 0) ? mjSTACKALLOC(d, edgenum, mjtNum) : NULL;
  if (edge_dsq) {
    for (int e = 0; e < edgenum; e++) {
      edge_dsq[e] = deformed[e]*deformed[e] - reference[e]*reference[e];
    }
  }
  // damper force: generalized Rayleigh damping as described in Section 5.2 of
  // Kharevych et al., "Geometric, Variational Integrators for Computer
  // Animation" http://multires.caltech.edu/pubs/DiscreteLagrangian.pdf; its
  // elongation L^2 - Lprev^2 is factored as dL*(2*L - dL), dL = L - Lprev = vel*timestep,
  // so it has no cancellation and vanishes exactly at zero velocity
  if (edge_damp) {
    mjtNum dt = m->opt.timestep;
    for (int e = 0; e < edgenum; e++) {
      mjtNum dL = vel[e] * dt;
      edge_damp[e] = dL*(2*deformed[e] - dL) * kD;
    }
  }

  // compute forces element-by-element (specialized by dim for compile-time unrolling and direct
  // packed metric multiplication without unpacking metric[36])
  if (dim == 3 && !snh) {
    for (int t = 0; t < elemnum; t++) {
      const int* vert = elem + 4*t;
      const int* te = edgeelem + 6*t;
      const mjtNum* packed = k + 24*t;
      mjtNum edgevec[6][3];
      mj_stretchEdgeVectors(edgevec, xpos, vert, 3);

      if (enbl_spring) {
        mjtNum elongation[6], tension[6];
        if (plastic) {
          const mjtNum* ep = plastic + 6*t;
          for (int e = 0; e < 6; e++) elongation[e] = edge_dsq[te[e]] - ep[e];
        } else {
          for (int e = 0; e < 6; e++) elongation[e] = edge_dsq[te[e]];
        }
        mj_stretchTension6(tension, packed, elongation);
        mj_stretchForce(frc, vert, tension, edgevec, 3);
      }

      if (edge_damp) {
        mjtNum elongation[6], tension[6];
        for (int e = 0; e < 6; e++) elongation[e] = edge_damp[te[e]];
        mj_stretchTension6(tension, packed, elongation);
        mj_stretchForce(dmp, vert, tension, edgevec, 3);
      }
    }
  } else if (dim == 2) {
    for (int t = 0; t < elemnum; t++) {
      const int* vert = elem + 3*t;
      const int* te = edgeelem + 3*t;
      const mjtNum* packed = k + 21*t;
      mjtNum edgevec[6][3];
      mj_stretchEdgeVectors(edgevec, xpos, vert, 2);

      if (enbl_spring) {
        mjtNum elongation[3], tension[6];
        if (plastic) {
          const mjtNum* ep = plastic + 3*t;
          for (int e = 0; e < 3; e++) elongation[e] = edge_dsq[te[e]] - ep[e];
        } else {
          for (int e = 0; e < 3; e++) elongation[e] = edge_dsq[te[e]];
        }
        mj_stretchTension3(tension, packed, elongation);
        mj_stretchForce(frc, vert, tension, edgevec, 2);
      }

      if (edge_damp) {
        mjtNum elongation[3], tension[6];
        for (int e = 0; e < 3; e++) elongation[e] = edge_damp[te[e]];
        mj_stretchTension3(tension, packed, elongation);
        mj_stretchForce(dmp, vert, tension, edgevec, 2);
      }
    }
  } else if (enbl_spring) {
    // SNH 3D spring forces (SNH damping uses cached PSD Hessian below)
    for (int t = 0; t < elemnum; t++) {
      const int* vert = elem + 4*t;
      const int* te = edgeelem + 6*t;
      const mjtNum* packed = k + 24*t;
      mjtNum edgevec[6][3], elongation[6], tension[6], grad[4][3];
      mj_stretchEdgeVectors(edgevec, xpos, vert, 3);
      if (plastic) {
        const mjtNum* ep = plastic + 6*t;
        for (int e = 0; e < 6; e++) elongation[e] = edge_dsq[te[e]] - ep[e];
      } else {
        for (int e = 0; e < 6; e++) elongation[e] = edge_dsq[te[e]];
      }
      mj_stretchTension6(tension, packed, elongation);
      mj_snhCubic(tension, elongation, packed[21]);
      mjtNum pressure = 2*packed[22]*(mj_snhVolume(grad, edgevec, packed)-1);
      mj_stretchForce(frc, vert, tension, edgevec, 3);
      for (int v = 0; v < 4; v++) {
        mju_addToScl3(frc + 3*vert[v], grad[v], -pressure);
      }
    }
  }

  if (snh && kD) {
    // SNH Rayleigh damping uses the cached PSD tangent, so its instantaneous power is non-positive
    mjtNum* worldvel = mjSTACKALLOC(d, 3*m->flex_vertnum[f], mjtNum);
    mj_flexGather(m, d, f, worldvel, d->qvel);
    mj_flexHessian(m, d, f);
    mj_flexHessianMul(m, d, f, dmp, worldvel, -m->flex_damping[f]);
  }

  // insert forces into qfrc_spring and qfrc_damper
  if (is_cage) {
    if (enbl_spring) {
      mj_flexNodeScatter(m, d, f, d->qfrc_spring, frc, 1);
    }
    if (kD) {
      mj_flexNodeScatter(m, d, f, d->qfrc_damper, dmp, 1);
    }
  } else {
    if (enbl_spring) {
      mj_flexScatter(m, d, f, d->qfrc_spring, frc, 1);
    }
    if (kD) {
      mj_flexScatter(m, d, f, d->qfrc_damper, dmp, 1);
    }
  }

  mj_freeStack(d);
}


// 3D Cubic Spline SPH kernel W_tilde(q) (unnormalized by 8 / (pi * h^3))
static inline mjtNum sphCubicW(mjtNum q) {
  if (q <= (mjtNum)0.5) {
    return 6 * (q * q * q - q * q) + 1;
  }
  mjtNum u = 1 - q;
  return 2 * u * u * u;
}


// 3D Cubic Spline SPH negative radial derivative G_tilde(q) (unnormalized by 48 / (pi * h^4))
static inline mjtNum sphCubicNegDW(mjtNum q) {
  if (q <= (mjtNum)0.5) {
    return q * (2 - 3 * q);
  }
  mjtNum u = 1 - q;
  return u * u;
}


// context for SPH density accumulation over spatial hash pairs
typedef struct {
  const mjtNum* mass;
  const int* weld;
  const int* chain_len;
  mjtNum inv_h;
  mjtNum h2;
  mjtNum* rho;
  int has_pair;
  size_t upper_len;
} flexViscDensityCtx;


static void flexViscDensityCb(int i, int j, mjtNum r2, void* ctx) {
  flexViscDensityCtx* c = (flexViscDensityCtx*)ctx;
  if (r2 >= c->h2) {
    return;
  }
  mjtNum w = sphCubicW(mju_sqrt(r2) * c->inv_h);
  c->rho[i] += c->mass[j] * w;
  c->rho[j] += c->mass[i] * w;
  c->has_pair = 1;
  if (c->chain_len && c->weld[i] != c->weld[j] && r2 > mjMINVAL) {
    int pnnz = c->chain_len[i] + c->chain_len[j];
    if (pnnz > 0) {
      c->upper_len += (size_t)(1 + pnnz);
    }
  }
}


// compute sorted sparse DOF row r^T = n^T * (J(p1, b1) - J(p2, b2)); returns nnz
static int flexViscPairRow(const mjModel* m, const mjData* d,
                           int w1, const mjtNum p1[3],
                           int w2, const mjtNum p2[3],
                           const mjtNum n[3], int* colind, mjtNum* val) {
  int dn1 = m->body_dofnum[w1];
  int dn2 = m->body_dofnum[w2];
  if (!dn1 && !dn2) {
    return 0;
  }

  // fast path: both dynamic bodies are standalone simple translational sliders
  if ((!dn1 || m->body_simple[w1] == 2) && (!dn2 || m->body_simple[w2] == 2)) {
    int da1 = m->body_dofadr[w1];
    int da2 = m->body_dofadr[w2];
    int nnz = 0;
    if (dn1 && dn2) {
      int first_da, first_dn, second_da, second_dn;
      mjtNum first_sgn, second_sgn;
      if (da1 < da2) {
        first_da = da1; first_dn = dn1; first_sgn = 1;
        second_da = da2; second_dn = dn2; second_sgn = -1;
      } else {
        first_da = da2; first_dn = dn2; first_sgn = -1;
        second_da = da1; second_dn = dn1; second_sgn = 1;
      }
      for (int k = 0; k < first_dn; k++) {
        mjtNum v = first_sgn * mju_dot3(d->cdof + 6*(first_da + k) + 3, n);
        if (v) {
          colind[nnz] = first_da + k;
          val[nnz++] = v;
        }
      }
      for (int k = 0; k < second_dn; k++) {
        mjtNum v = second_sgn * mju_dot3(d->cdof + 6*(second_da + k) + 3, n);
        if (v) {
          colind[nnz] = second_da + k;
          val[nnz++] = v;
        }
      }
      return nnz;
    }
    int da = dn1 ? da1 : da2;
    int dn = dn1 ? dn1 : dn2;
    mjtNum sgn = dn1 ? (mjtNum)1 : (mjtNum)-1;
    for (int k = 0; k < dn; k++) {
      mjtNum v = sgn * mju_dot3(d->cdof + 6*(da + k) + 3, n);
      if (v) {
        colind[nnz] = da + k;
        val[nnz++] = v;
      }
    }
    return nnz;
  }

  // general articulated path: merge ancestor DOF chains in descending order, then reverse
  mjtNum off1[3], off2[3];
  int d1 = -1, d2 = -1;
  if (dn1) {
    mju_sub3(off1, p1, d->subtree_com + 3*m->body_rootid[w1]);
    d1 = m->body_dofadr[w1] + dn1 - 1;
  }
  if (dn2) {
    mju_sub3(off2, p2, d->subtree_com + 3*m->body_rootid[w2]);
    d2 = m->body_dofadr[w2] + dn2 - 1;
  }

  int nnz = 0;
  while (d1 >= 0 || d2 >= 0) {
    if (d1 > d2) {
      mjtNum col[3];
      mji_cross(col, d->cdof + 6*d1, off1);
      mju_addTo3(col, d->cdof + 6*d1 + 3);
      mjtNum v = mju_dot3(col, n);
      if (v) {
        colind[nnz] = d1;
        val[nnz++] = v;
      }
      d1 = m->dof_parentid[d1];
    } else if (d2 > d1) {
      mjtNum col[3];
      mji_cross(col, d->cdof + 6*d2, off2);
      mju_addTo3(col, d->cdof + 6*d2 + 3);
      mjtNum v = -mju_dot3(col, n);
      if (v) {
        colind[nnz] = d2;
        val[nnz++] = v;
      }
      d2 = m->dof_parentid[d2];
    } else {
      mjtNum col1[3], col2[3];
      mji_cross(col1, d->cdof + 6*d1, off1);
      mju_addTo3(col1, d->cdof + 6*d1 + 3);
      mji_cross(col2, d->cdof + 6*d2, off2);
      mju_addTo3(col2, d->cdof + 6*d2 + 3);
      mjtNum v = mju_dot3(col1, n) - mju_dot3(col2, n);
      if (v) {
        colind[nnz] = d1;
        val[nnz++] = v;
      }
      d1 = m->dof_parentid[d1];
      d2 = m->dof_parentid[d2];
    }
  }

  for (int lo = 0, hi = nnz - 1; lo < hi; lo++, hi--) {
    int ti = colind[lo];
    colind[lo] = colind[hi];
    colind[hi] = ti;
    mjtNum tv = val[lo];
    val[lo] = val[hi];
    val[hi] = tv;
  }
  return nnz;
}


// context for packing SPH viscosity rank-1 metric rows into efm_visc_ind / efm_visc_val
typedef struct {
  const mjModel* m;
  const mjData* d;
  const mjtNum* pos;
  const int* weld;
  const mjtNum* vol;
  mjtNum h2;
  mjtNum inv_h;
  mjtNum prefactor;
  int* out_ind;
  mjtNum* out_val;
  size_t adr;
} flexViscMetricCtx;


static void flexViscMetricCb(int i, int j, mjtNum r2, void* ctx) {
  flexViscMetricCtx* c = (flexViscMetricCtx*)ctx;
  if (c->weld[i] == c->weld[j] || r2 >= c->h2 || r2 <= mjMINVAL) {
    return;
  }
  mjtNum r = mju_sqrt(r2);
  mjtNum q = r * c->inv_h;
  mjtNum g = q * sphCubicNegDW(q) / (q * q + (mjtNum)0.01);
  mjtNum coeff = c->prefactor * c->vol[i] * c->vol[j] * g;
  if (coeff <= 0) {
    return;
  }
  const mjtNum* p1 = c->pos + 3 * i;
  const mjtNum* p2 = c->pos + 3 * j;
  mjtNum inv_r = 1 / r;
  mjtNum n[3] = {(p1[0] - p2[0]) * inv_r, (p1[1] - p2[1]) * inv_r, (p1[2] - p2[2]) * inv_r};
  int nnz = flexViscPairRow(c->m, c->d, c->weld[i], p1, c->weld[j], p2, n,
                            c->out_ind + c->adr + 1, c->out_val + c->adr + 1);
  if (!nnz) {
    return;
  }
  c->out_ind[c->adr] = nnz;
  c->out_val[c->adr] = coeff;
  c->adr += (size_t)(1 + nnz);
}


// prepared per-flex SPH viscosity state (stack-allocated arrays owned by caller's mj_markStack)
typedef struct {
  mjtNum h;
  mjtNum prefactor;
  const mjtNum* xpos;
  mjSpatialHash hash;
  int* weld;
  mjtNum* vol;
  mjtNum* inv_mass;
} flexViscState;


// build spatial hash, gather per-particle weld/mass (plus optional inv_mass or chain_len), and
// run Pass 1 SPH density accumulation; returns 1 if active pairs exist, 0 otherwise
static int flexViscPrep(const mjModel* m, mjData* d, int f, int need_inv_mass,
                        flexViscState* st, size_t* upper_len) {
  int nvert = m->flex_vertnum[f];
  mjtNum mu = m->flex_viscosity[f];
  mjtNum h = mjSPH_SUPPORT_RATIO * m->flex_radius[f];
  if (nvert < 2 || mu <= 0 || h <= mjMINVAL) {
    return 0;
  }

  int vadr = m->flex_vertadr[f];
  const mjtNum* xpos = d->flexvert_xpos + 3 * vadr;
  const int* bodyid = m->flex_vertbodyid + vadr;

  mjSpatialHash hash;
  mj_spatialHashBuild(d, &hash, xpos, nvert, h);
  if (!hash.nbuckets || hash.cell_start[hash.nbuckets] < 2) {
    return 0;
  }

  mjtNum* mass = mjSTACKALLOC(d, nvert, mjtNum);
  mjtNum* inv_mass = need_inv_mass ? mjSTACKALLOC(d, nvert, mjtNum) : NULL;
  int* weld = mjSTACKALLOC(d, nvert, int);
  int* chain_len = upper_len ? mjSTACKALLOC(d, nvert, int) : NULL;

  mjtNum mass_sum = 0;
  int dyn_count = 0;
  for (int i = 0; i < nvert; i++) {
    int w = m->body_weldid[bodyid[i]];
    weld[i] = w;
    int dn = m->body_dofnum[w];
    if (dn > 0 && m->body_mass[w] > mjMINVAL) {
      mjtNum bm = m->body_mass[w];
      mass[i] = bm;
      if (inv_mass) {
        inv_mass[i] = 1 / bm;
      }
      mass_sum += bm;
      dyn_count++;
    } else {
      mass[i] = 0;
      if (inv_mass) {
        inv_mass[i] = 0;
      }
    }
    if (chain_len) {
      if (!dn) {
        chain_len[i] = 0;
      } else if (m->body_simple[w] == 2) {
        chain_len[i] = dn;
      } else {
        int len = 0;
        for (int k = m->body_dofadr[w] + dn - 1; k >= 0; k = m->dof_parentid[k]) {
          len++;
        }
        chain_len[i] = len;
      }
    }
  }
  if (!dyn_count) {
    return 0;
  }
  mjtNum m_avg = mass_sum / dyn_count;
  for (int i = 0; i < nvert; i++) {
    if (mass[i] <= 0) {
      mass[i] = m_avg;
    }
  }

  // Pass 1: initialize dimensionless SPH density with self-term W_tilde(0) = 1 and accumulate pairs
  mjtNum* rho = mjSTACKALLOC(d, nvert, mjtNum);
  for (int i = 0; i < nvert; i++) {
    rho[i] = mass[i];
  }
  flexViscDensityCtx dctx = {mass, weld, chain_len, 1 / h, h * h, rho, 0, 0};
  mj_spatialHashPairs(&hash, h, flexViscDensityCb, &dctx);
  if (!dctx.has_pair || (upper_len && !dctx.upper_len)) {
    return 0;
  }

  // dimensionless volume weight vol[i] = mass[i] / rho[i] (rho[i] >= mass[i] > 0)
  mjtNum* vol = rho;
  for (int i = 0; i < nvert; i++) {
    vol[i] = mass[i] / rho[i];
  }

  // exact 3D Monaghan (2005) prefactor after cancelling sigma_3 = 8/(pi*h^3):
  //   10 * mu * (48 / (pi * h^5)) * (pi * h^3 / 8)^2 = 7.5 * pi * mu * h
  st->h = h;
  st->prefactor = (mjtNum)7.5 * (mjtNum)mjPI * mu * h;
  st->xpos = xpos;
  st->hash = hash;
  st->weld = weld;
  st->vol = vol;
  st->inv_mass = inv_mass;
  if (upper_len) {
    *upper_len = dctx.upper_len;
  }
  return 1;
}


// build packed 0D SPH viscosity rank-1 metric rows (d->efm_visc_ind / efm_visc_val) on the arena
void mj_effBuildFlexVisc(const mjModel* m, mjData* d) {
  d->nefmvisc = 0;
  d->efm_visc_ind = NULL;
  d->efm_visc_val = NULL;

  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int nvisc_flex = 0;
  for (int f = 0; f < m->nflex; f++) {
    if (mj_effFlexViscPossible(m, f) && m->flex_vertnum[f] >= 2 &&
        mjSPH_SUPPORT_RATIO * m->flex_radius[f] > mjMINVAL &&
        (!sleep_filter || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE)) {
      nvisc_flex++;
    }
  }
  if (!nvisc_flex) {
    return;
  }

  mj_markStack(d);
  flexViscState* states = mjSTACKALLOC(d, nvisc_flex, flexViscState);
  int kflex = 0;
  size_t total_upper = 0;

  // Pass 1: prepare each active viscous flex and sum packed-row upper bounds
  for (int f = 0; f < m->nflex; f++) {
    if (!mj_effFlexViscPossible(m, f) ||
        (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE)) {
      continue;
    }
    size_t ulen = 0;
    if (!flexViscPrep(m, d, f, /*need_inv_mass=*/0, states + kflex, &ulen)) {
      continue;
    }
    if (total_upper > (size_t)INT_MAX - ulen) {
      mjERROR("0D SPH viscosity metric overflow");
    }
    total_upper += ulen;
    kflex++;
  }

  // Pass 2: allocate once on the arena and fill all active viscous flexes directly
  if (total_upper > 0) {
    int* ind = (int*)mj_arenaAllocByte(d, sizeof(int) * total_upper, _Alignof(int));
    mjtNum* val = (mjtNum*)mj_arenaAllocByte(d, sizeof(mjtNum) * total_upper, _Alignof(mjtNum));
    if (!ind || !val) {
      mjERROR("arena overflow in implicit effective metric");
    }
    size_t adr = 0;
    for (int k = 0; k < kflex; k++) {
      const flexViscState* st = states + k;
      flexViscMetricCtx mctx = {
        m, d, st->xpos, st->weld, st->vol, st->h * st->h, 1 / st->h, st->prefactor, ind, val, adr
      };
      mj_spatialHashPairs(&st->hash, st->h, flexViscMetricCb, &mctx);
      adr = mctx.adr;
    }
    if (adr > 0) {
      d->efm_visc_ind = ind;
      d->efm_visc_val = val;
      d->nefmvisc = (int)adr;
    }
  }

  mj_freeStack(d);
}


// context for SPH pairwise viscosity force accumulation over spatial hash pairs
typedef struct {
  const mjtNum* pos;
  const mjtNum* vel;
  const int* weld;
  const mjtNum* vol;
  const mjtNum* stab;
  mjtNum h2;
  mjtNum inv_h;
  mjtNum prefactor;
  int clipped;
  mjtNum* c_sum;
  mjtNum* frc;
} flexViscForceCtx;


// Pass 2/3 callback: accumulate central SPH viscous forces (and row sums when !clipped)
static void flexViscForceCb(int i, int j, mjtNum r2, void* ctx) {
  flexViscForceCtx* c = (flexViscForceCtx*)ctx;
  if (c->weld[i] == c->weld[j] || r2 >= c->h2 || r2 <= mjMINVAL) {
    return;
  }
  mjtNum q = mju_sqrt(r2) * c->inv_h;
  mjtNum g = q * sphCubicNegDW(q) / (q * q + (mjtNum)0.01);
  mjtNum coeff = c->prefactor * c->vol[i] * c->vol[j] * g;
  if (!c->clipped) {
    c->c_sum[i] += coeff;
    c->c_sum[j] += coeff;
  } else {
    mjtNum smax = c->stab[i] > c->stab[j] ? c->stab[i] : c->stab[j];
    if (smax > 1) {
      coeff /= smax;
    }
  }
  const mjtNum* p1 = c->pos + 3 * i;
  const mjtNum* p2 = c->pos + 3 * j;
  const mjtNum* v1 = c->vel + 3 * i;
  const mjtNum* v2 = c->vel + 3 * j;
  mjtNum dx0 = p1[0] - p2[0], dx1 = p1[1] - p2[1], dx2 = p1[2] - p2[2];
  mjtNum dv0 = v1[0] - v2[0], dv1 = v1[1] - v2[1], dv2 = v1[2] - v2[2];
  mjtNum scl = -coeff * (dv0*dx0 + dv1*dx1 + dv2*dx2) / r2;
  mjtNum fx = scl * dx0, fy = scl * dx1, fz = scl * dx2;
  c->frc[3*i + 0] += fx;
  c->frc[3*i + 1] += fy;
  c->frc[3*i + 2] += fz;
  c->frc[3*j + 0] -= fx;
  c->frc[3*j + 1] -= fy;
  c->frc[3*j + 2] -= fz;
}


// meshless SPH viscosity forces for 0D particle flexes (Monaghan 2005 central Laplacian;
// applies symmetric Gershgorin explicit stability guard when clip != 0)
static void flexPassiveViscosity(const mjModel* m, mjData* d, int f, int clip) {
  int nvert = m->flex_vertnum[f];
  mjtNum mu = m->flex_viscosity[f];
  mjtNum h = mjSPH_SUPPORT_RATIO * m->flex_radius[f];
  if (nvert < 2 || mu <= 0 || h <= mjMINVAL) {
    return;
  }

  mj_markStack(d);

  // gather world particle velocities; early exit if all particles are at rest
  mjtNum* vvel = mjSTACKALLOC(d, (size_t)3 * nvert, mjtNum);
  mj_flexGather(m, d, f, vvel, d->qvel);
  if (mju_isZero(vvel, 3 * nvert)) {
    mj_freeStack(d);
    return;
  }

  flexViscState st;
  if (!flexViscPrep(m, d, f, /*need_inv_mass=*/1, &st, NULL)) {
    mj_freeStack(d);
    return;
  }

  mjtNum* c_sum = mjSTACKALLOC(d, nvert, mjtNum);
  mjtNum* frc = mjSTACKALLOC(d, (size_t)3 * nvert, mjtNum);
  mju_zero(c_sum, nvert);
  mju_zero(frc, 3 * nvert);

  const mjtNum two_dt = m->opt.timestep > 0 ? 2 * m->opt.timestep : 0;

  // Pass 2: accumulate raw viscous forces and per-particle damping sums simultaneously
  flexViscForceCtx fctx = {
    st.xpos, vvel, st.weld, st.vol, NULL, st.h * st.h, 1 / st.h, st.prefactor,
    /*clipped=*/0, c_sum, frc
  };
  mj_spatialHashPairs(&st.hash, st.h, flexViscForceCb, &fctx);

  // symmetric Gershgorin explicit stability bound: s_i = 2 * dt * sum_j c_ij / m_i
  if (clip && two_dt > 0) {
    mjtNum* stab = c_sum;
    int any_clipped = 0;
    for (int i = 0; i < nvert; i++) {
      mjtNum s = two_dt * c_sum[i] * st.inv_mass[i];
      stab[i] = s;
      if (s > 1) {
        any_clipped = 1;
      }
    }

    // Conditional Pass 3: only if max_i s_i > 1, re-accumulate forces scaled by 1 / max(1, s_i, s_j)
    if (any_clipped) {
      mju_zero(frc, 3 * nvert);
      fctx.clipped = 1;
      fctx.stab = stab;
      fctx.c_sum = NULL;
      mj_spatialHashPairs(&st.hash, st.h, flexViscForceCb, &fctx);
    }
  }

  mj_flexScatter(m, d, f, d->qfrc_damper, frc, 1);

  mj_freeStack(d);
}


// spring and damper forces
static void mj_springdamper(const mjModel* m, mjData* d) {
  int nv = m->nv, ntendon = m->ntendon;
  int enbl_spring = !mjDISABLED(mjDSBL_SPRING);
  int enbl_damper = !mjDISABLED(mjDSBL_DAMPER);
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;

  // joint-level springs
  if (enbl_spring) {
    for (int b=0; b < nbody; b++) {
      int i = sleep_filter ? d->body_awake_ind[b] : b;
      int jnt_start = m->body_jntadr[i];
      int jnt_end = jnt_start + m->body_jntnum[i];
      for (int j=jnt_start; j < jnt_end; j++) {
        mjtNum stiffness = m->jnt_stiffness[j];
        const mjtNum* spoly = m->jnt_stiffnesspoly + mjNPOLY*j;

        if (stiffness == 0 && mju_isZero(spoly, mjNPOLY)) {
          continue;
        }

        int padr = m->jnt_qposadr[j];
        int dadr = m->jnt_dofadr[j];
        const mjtNum* qspring = m->jnt_plasticadr[j] >= 0 ?
                                d->plastic + m->jnt_plasticadr[j] :
                                m->qpos_spring + padr;

        switch ((mjtJoint) m->jnt_type[j]) {
        case mjJNT_FREE:
          // apply force
          {
            mjtNum dif[3];
            mju_sub3(dif, d->qpos+padr, qspring);
            mjtNum r = mju_norm3(dif);
            mjtNum k = mju_polyForce(stiffness, spoly, r, mjNPOLY, 0);
            mju_addToScl3(d->qfrc_spring + dadr, dif, -k);
          }

          // continue with rotations
          dadr += 3;
          padr += 3;
          qspring += 3;
          mjFALLTHROUGH;

        case mjJNT_BALL:
          {
            // convert quaternion difference into angular "velocity"
            mjtNum dif[3], quat[4];
            mju_copy4(quat, d->qpos+padr);
            mju_normalize4(quat);
            mju_subQuat(dif, quat, qspring);
            mjtNum r = mju_norm3(dif);
            mjtNum k = mju_polyForce(stiffness, spoly, r, mjNPOLY, 0);

            // apply torque
            mju_addToScl3(d->qfrc_spring + dadr, dif, -k);
          }
          break;

        case mjJNT_SLIDE:
        case mjJNT_HINGE:
          {
            // apply force or torque
            mjtNum x = d->qpos[padr] - qspring[0];
            d->qfrc_spring[dadr] = -x * mju_polyForce(stiffness, spoly, x, mjNPOLY, 0);
          }
          break;
        }
      }
    }
  }

  // dof-level dampers
  if (enbl_damper) {
    int nv_awake = sleep_filter ? d->nv_awake : nv;
    for (int j = 0; j < nv_awake; j++) {
      int i = sleep_filter ? d->dof_awake_ind[j] : j;
      mjtNum poly[mjNPOLY];
      mju_copy(poly, m->dof_dampingpoly + mjNPOLY*i, mjNPOLY);
      mjtNum damping = m->dof_damping[i]
                       + mj_actuatorDamping(m, mjOBJ_JOINT, m->dof_jntid[i], poly);
      if (damping != 0 || !mju_isZero(poly, mjNPOLY)) {
        mjtNum v = d->qvel[i];
        d->qfrc_damper[i] = -v * mju_polyForce(damping, poly, v, mjNPOLY, 1);
      }
    }
  }

  // flex elasticity
  for (int f=0; f < m->nflex; f++) {
    // skip rigid, sleeping or static flex
    if (m->flex_rigid[f] || (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE)) {
      continue;
    }

    if (m->flex_dim[f] == 0) {
      if (enbl_damper && m->flex_viscosity[f] > 0 && !(d->efm_active && mj_effCouplings(m))) {
        flexPassiveViscosity(m, d, f, /*clip=*/!mj_isMetric(m));
      }
      continue;
    }

    if (m->flex_dim[f] == 1) {
      // rod bending forces
      mj_flexPassiveBend1D(m, d, f, enbl_spring, enbl_damper);
      continue;
    }

    if (m->flex_interp[f] > 0) {
      // volumetric interpolated flex: 3D corotational cell forces
      mj_flexPassiveInterp(m, d, f, enbl_spring, enbl_damper);
    } else {
      // standard flex or shrink-wrapped shell cage (flex_interp < 0): bend + stretch
      mj_flexPassiveBend(m, d, f, enbl_spring, enbl_damper);
      mj_flexPassiveStretch(m, d, f, enbl_spring, enbl_damper);
    }
  }

  // 0D SPH viscosity under discrete metric: apply unclipped -D * qvel from prebuilt efm_visc rows
  if (enbl_damper && d->efm_active && d->nefmvisc > 0 && mj_effCouplings(m)) {
    const int* ind = d->efm_visc_ind;
    const mjtNum* val = d->efm_visc_val;
    for (int adr = 0; adr < d->nefmvisc; ) {
      int nnz = ind[adr];
      mjtNum c = val[adr];
      const int* ci = ind + adr + 1;
      const mjtNum* rv = val + adr + 1;
      adr += 1 + nnz;
      mjtNum dot = 0;
      for (int k = 0; k < nnz; k++) {
        dot += rv[k] * d->qvel[ci[k]];
      }
      mjtNum scl = -c * dot;
      for (int k = 0; k < nnz; k++) {
        d->qfrc_damper[ci[k]] += scl * rv[k];
      }
    }
  }

  // flexedge-level spring-dampers
  for (int f=0; f < m->nflex; f++) {
    mjtNum stiffness = enbl_spring ? m->flex_edgestiffness[f] : 0;
    mjtNum damping = enbl_damper ? m->flex_edgedamping[f] : 0;

    // disabled or rigid: nothing to do
    if (m->flex_rigid[f] || (stiffness == 0 && damping == 0)) {
      continue;
    }

    // skip sleeping or static flex
    if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
      continue;
    }

    // process non-rigid edges of this flex (global edge index)
    int edgeend = m->flex_edgeadr[f] + m->flex_edgenum[f];
    for (int e=m->flex_edgeadr[f]; e < edgeend; e++) {
      // skip rigid
      if (m->flexedge_rigid[e]) {
        continue;
      }

      // compute spring-damper force along edge
      mjtNum frc_spring = stiffness * (m->flexedge_length0[e] - d->flexedge_length[e]);
      mjtNum frc_damper = -damping * d->flexedge_velocity[e];

      // transform to joint torque, add to qfrc_{spring, damper}: always sparse
      int end = m->flexedge_J_rowadr[e] + m->flexedge_J_rownnz[e];
      for (int j=m->flexedge_J_rowadr[e]; j < end; j++) {
        int colind = m->flexedge_J_colind[j];
        mjtNum J = d->flexedge_J[j];
        d->qfrc_spring[colind] += J * frc_spring;
        d->qfrc_damper[colind] += J * frc_damper;
      }
    }
  }

  // tendon-level spring-dampers
  for (int i=0; i < ntendon; i++) {
    // skip sleeping or static tendon
    if (sleep_filter && mj_tendonSleepState(m, d, i) != mjS_AWAKE) {
      continue;
    }

    // compute spring and damper forces along tendon
    mjtNum frc_spring, frc_damper;
    mj_tendonSpringDamper(m, d, i, &frc_spring, &frc_damper);

    // transform to joint torque, add to qfrc_{spring, damper}
    if (frc_spring || frc_damper) {
      int end = m->ten_J_rowadr[i] + m->ten_J_rownnz[i];
      for (int j=m->ten_J_rowadr[i]; j < end; j++) {
        int k = m->ten_J_colind[j];
        mjtNum J = d->ten_J[j];
        d->qfrc_spring[k] += J * frc_spring;
        d->qfrc_damper[k] += J * frc_damper;
      }
    }
  }
}


// body-level gravity compensation, return 1 if any, 0 otherwise
static int mj_gravcomp(const mjModel* m, mjData* d) {
  if (!m->flg_gravcomp || mjDISABLED(mjDSBL_GRAVITY) || mju_norm3(m->opt.gravity) == 0) {
    return 0;
  }

  int has_gravcomp = 0;
  mjtNum force[3], torque[3]={0};
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;

  // apply per-body gravity compensation
  for (int b=1; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;
    if (m->body_gravcomp[i]) {
      has_gravcomp = 1;
      mju_scl3(force, m->opt.gravity, -(m->body_mass[i]*m->body_gravcomp[i]));
      mj_applyFT(m, d, force, torque, d->xipos+3*i, i, d->qfrc_gravcomp);
    }
  }

  return has_gravcomp;
}


// forward declarations for local fluid model helpers
static void mj_inertiaBoxFluidModel(const mjModel* m, mjData* d, int i);
static void mj_ellipsoidFluidModel(const mjModel* m, mjData* d, int bodyid);
static void mj_addedMassForces(const mjtNum local_vels[6], const mjtNum local_accels[6],
                               const mjtNum fluid_density, const mjtNum virtual_mass[3],
                               const mjtNum virtual_inertia[3], mjtNum local_force[6]);
static void mj_viscousForces(const mjtNum local_vels[6], const mjtNum fluid_density,
                             const mjtNum fluid_viscosity, const mjtNum size[3],
                             const mjtNum magnus_lift_coef, const mjtNum kutta_lift_coef,
                             const mjtNum blunt_drag_coef, const mjtNum slender_drag_coef,
                             const mjtNum ang_drag_coef, mjtNum local_force[6]);


// fluid forces
static int mj_fluid(const mjModel* m, mjData* d) {
  // no fluid forces: early return
  if (!m->opt.viscosity && !m->opt.density) {
    return 0;
  }

  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nbody_awake < m->nbody;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;

  for (int b=0; b < nbody; b++) {
    int i = sleep_filter ? d->body_awake_ind[b] : b;

    if (m->body_mass[i] < mjMINVAL) {
      continue;
    }

    // if any child geom uses the ellipsoid model, inertia-box model is disabled for parent body
    int use_ellipsoid_model = 0;
    int geomnum = m->body_geomnum[i];
    for (int j=0; j < geomnum && use_ellipsoid_model == 0; j++) {
      const int geomid = m->body_geomadr[i] + j;
      use_ellipsoid_model += (m->geom_fluid[mjNFLUID*geomid] > 0);
    }

    if (use_ellipsoid_model) {
      mj_ellipsoidFluidModel(m, d, i);
    } else {
      mj_inertiaBoxFluidModel(m, d, i);
    }
  }

  return 1;
}


// adhesion forces: constant attraction along the normals of adhesive contacts
static int mj_adhesion(const mjModel* m, mjData* d) {
  int ncon = d->ncon, issparse = mj_isSparse(m);
  int NV, nv = m->nv, *chain = NULL;
  mjtNum *jac, *jacdif, *jac1p, *jac2p, *qfrc;
  mjContact* con;
  int has_adhesion = 0;

  if (!m->flg_adhesion || mjDISABLED(mjDSBL_CONTACT) || ncon == 0 || nv == 0) {
    return 0;
  }

  // early return if no adhesive contact
  for (int i=0; i < ncon; i++) {
    if (d->contact[i].adhesion && d->contact[i].exclude <= 1) {
      has_adhesion = 1;
      break;
    }
  }
  if (!has_adhesion) {
    return 0;
  }

  // allocate Jacobian; contacts are normal-only (dim 1): no rotational buffers
  mj_markStack(d);
  jac    = mjSTACKALLOC(d, nv, mjtNum);
  jacdif = mjSTACKALLOC(d, 3*nv, mjtNum);
  jac1p  = mjSTACKALLOC(d, 3*nv, mjtNum);
  jac2p  = mjSTACKALLOC(d, 3*nv, mjtNum);
  qfrc   = mjSTACKALLOC(d, nv, mjtNum);
  if (issparse) {
    chain = mjSTACKALLOC(d, nv, int);
  }

  // pull adhesive contacts together along the contact normal
  for (int i=0; i < ncon; i++) {
    con = d->contact + i;
    if (!con->adhesion || con->exclude > 1) {
      continue;
    }

    // normal Jacobian
    NV = mj_contactJacobian(m, d, con, 1, jacdif, NULL,
                            jac1p, jac2p, NULL, NULL, chain);
    if (NV == 0) {
      continue;
    }
    mju_mulMatMat(jac, con->frame, jacdif, 1, 3, NV);

    // accumulate qfrc_adhesion += jacN' * (-adhesion)
    if (!issparse) {
      mju_addToScl(d->qfrc_adhesion, jac, -con->adhesion, nv);
    } else {
      mju_scl(qfrc, jac, -con->adhesion, NV);
      for (int j=0; j < NV; j++) {
        d->qfrc_adhesion[chain[j]] += qfrc[j];
      }
    }
  }

  mj_freeStack(d);
  return 1;
}


// all passive forces
void mj_passive(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nv = sleep_filter ? d->nv_awake : m->nv;
  const int* dof_awake_ind = sleep_filter ? d->dof_awake_ind : NULL;

  // clear passive force vectors for awake dofs
  if (sleep_filter) {
    mju_zeroInd(d->qfrc_spring,   dof_awake_ind, nv);
    mju_zeroInd(d->qfrc_damper,   dof_awake_ind, nv);
    mju_zeroInd(d->qfrc_gravcomp, dof_awake_ind, nv);
    mju_zeroInd(d->qfrc_fluid,    dof_awake_ind, nv);
    mju_zeroInd(d->qfrc_adhesion, dof_awake_ind, nv);
    mju_zeroInd(d->qfrc_passive,  dof_awake_ind, nv);
  } else {
    mju_zero(d->qfrc_spring,   nv);
    mju_zero(d->qfrc_damper,   nv);
    mju_zero(d->qfrc_gravcomp, nv);
    mju_zero(d->qfrc_fluid,    nv);
    mju_zero(d->qfrc_adhesion, nv);
    mju_zero(d->qfrc_passive,  nv);
  }

  // both spring and damping disabled: skip all passive forces
  if (mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER)) {
    return;
  }

  // springs and dampers
  mj_springdamper(m, d);

  // gravity compensation
  int has_gravcomp = mj_gravcomp(m, d);

  // fluid forces
  int has_fluid = mj_fluid(m, d);

  // adhesion forces
  int has_adhesion = mj_adhesion(m, d);

  // add passive forces into qfrc_passive
  if (sleep_filter) {
    mju_addInd(d->qfrc_passive, d->qfrc_spring, d->qfrc_damper, dof_awake_ind, nv);
  } else {
    mju_add(d->qfrc_passive, d->qfrc_spring, d->qfrc_damper, nv);
  }

  if (has_fluid) {
    if (sleep_filter) {
      mju_addToInd(d->qfrc_passive, d->qfrc_fluid, dof_awake_ind, nv);
    } else {
      mju_addTo(d->qfrc_passive, d->qfrc_fluid, nv);
    }
  }

  if (has_adhesion) {
    if (sleep_filter) {
      mju_addToInd(d->qfrc_passive, d->qfrc_adhesion, dof_awake_ind, nv);
    } else {
      mju_addTo(d->qfrc_passive, d->qfrc_adhesion, nv);
    }
  }

  if (has_gravcomp) {
    int ndof = sleep_filter ? d->nv_awake : nv;
    for (int v=0; v < ndof; v++) {
      int dof = sleep_filter ? d->dof_awake_ind[v] : v;

      // add gravity compensation force unless added via actuators
      int jntid = m->dof_jntid[dof];
      if (!m->jnt_actgravcomp[jntid] && !mj_jointHasActuatorGravcomp(m, jntid)) {
        d->qfrc_passive[dof] += d->qfrc_gravcomp[dof];
      }
    }
  }

  // user callback: add custom passive forces
  if (mjcb_passive) {
    mj_callPassive(m, d);
  }

  // plugin: add custom passive forces
  if (m->nplugin) {
    const int nslot = mjp_pluginCount();

    // iterate over plugins, call compute if type is mjPLUGIN_PASSIVE
    for (int i=0; i < m->nplugin; i++) {
      const int slot = m->plugin[i];
      const mjpPlugin* plugin = mjp_getPluginAtSlotUnsafe(slot, nslot);
      if (!plugin) {
        mjERROR("invalid plugin slot: %d", slot);
      }
      if (plugin->capabilityflags & mjPLUGIN_PASSIVE) {
        if (!plugin->compute) {
          mjERROR("`compute` is a null function pointer for plugin at slot %d", slot);
        }
        plugin->compute(m, d, i, mjPLUGIN_PASSIVE);
      }
    }
  }
}


//---------------------------------- fluid models --------------------------------------------------

// fluid forces based on inertia-box approximation
static void mj_inertiaBoxFluidModel(const mjModel* m, mjData* d, int i) {
  mjtNum lvel[6], wind[6], lwind[6], lfrc[6], bfrc[6], box[3], diam, *inertia;
  inertia = m->body_inertia + 3*i;
  box[0] = mju_sqrt(mju_max(mjMINVAL,
                            (inertia[1] + inertia[2] - inertia[0])) / m->body_mass[i] * 6);
  box[1] = mju_sqrt(mju_max(mjMINVAL,
                            (inertia[0] + inertia[2] - inertia[1])) / m->body_mass[i] * 6);
  box[2] = mju_sqrt(mju_max(mjMINVAL,
                            (inertia[0] + inertia[1] - inertia[2])) / m->body_mass[i] * 6);

  // map from CoM-centered to local body-centered 6D velocity
  mj_objectVelocity(m, d, mjOBJ_BODY, i, lvel, 1);

  // compute wind in local coordinates
  mju_zero(wind, 6);
  mju_copy3(wind+3, m->opt.wind);
  mju_transformSpatial(lwind, wind, 0, d->xipos+3*i,
                       d->subtree_com+3*m->body_rootid[i], d->ximat+9*i);

  // subtract translational component from body velocity
  mju_subFrom3(lvel+3, lwind+3);
  mju_zero(lfrc, 6);

  // set viscous force and torque
  if (m->opt.viscosity > 0) {
    // diameter of sphere approximation
    diam = (box[0] + box[1] + box[2])/3;

    // angular viscosity
    mju_scl3(lfrc, lvel, -(mjtNum)mjPI*diam*diam*diam*m->opt.viscosity);

    // linear viscosity
    mju_scl3(lfrc+3, lvel+3, -3*(mjtNum)mjPI*diam*m->opt.viscosity);
  }

  // add lift and drag force and torque
  if (m->opt.density > 0) {
    // force
    lfrc[3] -= m->opt.density*box[1]*box[2]*mju_abs(lvel[3])*lvel[3]/2;
    lfrc[4] -= m->opt.density*box[0]*box[2]*mju_abs(lvel[4])*lvel[4]/2;
    lfrc[5] -= m->opt.density*box[0]*box[1]*mju_abs(lvel[5])*lvel[5]/2;

    // torque
    lfrc[0] -= m->opt.density*box[0]*(box[1]*box[1]*box[1]*box[1]+box[2]*box[2]*box[2]*box[2])*
               mju_abs(lvel[0])*lvel[0]/64;
    lfrc[1] -= m->opt.density*box[1]*(box[0]*box[0]*box[0]*box[0]+box[2]*box[2]*box[2]*box[2])*
               mju_abs(lvel[1])*lvel[1]/64;
    lfrc[2] -= m->opt.density*box[2]*(box[0]*box[0]*box[0]*box[0]+box[1]*box[1]*box[1]*box[1])*
               mju_abs(lvel[2])*lvel[2]/64;
  }
  // rotate to global orientation: lfrc -> bfrc
  mji_mulMatVec3(bfrc, d->ximat+9*i, lfrc);
  mji_mulMatVec3(bfrc+3, d->ximat+9*i, lfrc+3);

  // apply force and torque to body com
  mj_applyFT(m, d, bfrc+3, bfrc, d->xipos+3*i, i, d->qfrc_fluid);
}


// fluid forces based on ellipsoid approximation
static void mj_ellipsoidFluidModel(const mjModel* m, mjData* d, int bodyid) {
  mjtNum lvel[6], wind[6], lwind[6], lfrc[6], bfrc[6];
  mjtNum geom_interaction_coef, magnus_lift_coef, kutta_lift_coef;
  mjtNum semiaxes[3], virtual_mass[3], virtual_inertia[3];
  mjtNum blunt_drag_coef, slender_drag_coef, ang_drag_coef;

  for (int j=0; j < m->body_geomnum[bodyid]; j++) {
    const int geomid = m->body_geomadr[bodyid] + j;

    mju_geomSemiAxes(semiaxes, m->geom_size + 3*geomid, m->geom_type[geomid]);

    mj_readFluidGeomInteraction(
      m->geom_fluid + mjNFLUID*geomid, &geom_interaction_coef,
      &blunt_drag_coef, &slender_drag_coef, &ang_drag_coef,
      &kutta_lift_coef, &magnus_lift_coef,
      virtual_mass, virtual_inertia);

    // scales all forces, read from MJCF as boolean (0.0 or 1.0)
    if (geom_interaction_coef == 0) {
      continue;
    }

    // map from CoM-centered to local geom-centered 6D velocity
    mj_objectVelocity(m, d, mjOBJ_GEOM, geomid, lvel, 1);

    // compute wind in local coordinates
    mju_zero(wind, 6);
    mju_copy3(wind+3, m->opt.wind);
    mju_transformSpatial(lwind, wind, 0,
                         d->geom_xpos + 3*geomid,  // Frame of ref's origin.
                         d->subtree_com + 3*m->body_rootid[bodyid],
                         d->geom_xmat + 9*geomid);  // Frame of ref's orientation.

    // subtract translational component from geom velocity
    mju_subFrom3(lvel+3, lwind+3);

    // initialize viscous force and torque
    mju_zero(lfrc, 6);

    // added-mass forces and torques
    mj_addedMassForces(lvel, NULL, m->opt.density, virtual_mass, virtual_inertia, lfrc);

    // Magnus/Kutta-Joukowski lift and viscous/quadratic drag forces and torques
    mj_viscousForces(lvel, m->opt.density, m->opt.viscosity, semiaxes, magnus_lift_coef,
                     kutta_lift_coef, blunt_drag_coef, slender_drag_coef, ang_drag_coef, lfrc);

    // scale by geom_interaction_coef (1.0 by default)
    mju_scl(lfrc, lfrc, geom_interaction_coef, 6);

    // rotate to global orientation: lfrc -> bfrc
    mji_mulMatVec3(bfrc, d->geom_xmat + 9*geomid, lfrc);
    mji_mulMatVec3(bfrc+3, d->geom_xmat + 9*geomid, lfrc+3);

    // apply force and torque at geom center
    mj_applyFT(m, d, bfrc+3, bfrc,
               d->geom_xpos + 3*geomid,  // point where FT is generated
               bodyid, d->qfrc_fluid);
  }
}


// compute forces due to fluid mass moving with the body
static void mj_addedMassForces(const mjtNum local_vels[6], const mjtNum local_accels[6],
                               const mjtNum fluid_density, const mjtNum virtual_mass[3],
                               const mjtNum virtual_inertia[3], mjtNum local_force[6]) {
  const mjtNum lin_vel[3] = {local_vels[3], local_vels[4], local_vels[5]};
  const mjtNum ang_vel[3] = {local_vels[0], local_vels[1], local_vels[2]};
  const mjtNum virtual_lin_mom[3] = {
    fluid_density * virtual_mass[0] * lin_vel[0],
    fluid_density * virtual_mass[1] * lin_vel[1],
    fluid_density * virtual_mass[2] * lin_vel[2]
  };
  const mjtNum virtual_ang_mom[3] = {
    fluid_density * virtual_inertia[0] * ang_vel[0],
    fluid_density * virtual_inertia[1] * ang_vel[1],
    fluid_density * virtual_inertia[2] * ang_vel[2]
  };

  // disabled due to dependency on qacc but included for completeness
  if (local_accels) {
    local_force[0] -= fluid_density * virtual_inertia[0] * local_accels[0];
    local_force[1] -= fluid_density * virtual_inertia[1] * local_accels[1];
    local_force[2] -= fluid_density * virtual_inertia[2] * local_accels[2];
    local_force[3] -= fluid_density * virtual_mass[0] * local_accels[3];
    local_force[4] -= fluid_density * virtual_mass[1] * local_accels[4];
    local_force[5] -= fluid_density * virtual_mass[2] * local_accels[5];
  }

  mjtNum added_mass_force[3], added_mass_torque1[3], added_mass_torque2[3];
  mji_cross(added_mass_force, virtual_lin_mom, ang_vel);
  mji_cross(added_mass_torque1, virtual_lin_mom, lin_vel);
  mji_cross(added_mass_torque2, virtual_ang_mom, ang_vel);

  mju_addTo3(local_force, added_mass_torque1);
  mju_addTo3(local_force, added_mass_torque2);
  mju_addTo3(local_force+3, added_mass_force);
}


// inlined helper functions
static inline mjtNum mji_pow4(const mjtNum val) {
  return (val*val)*(val*val);
}


static inline mjtNum mji_pow2(const mjtNum val) {
  return val*val;
}


static inline mjtNum mji_ellipsoid_max_moment(const mjtNum size[3], const int dir) {
  const mjtNum d0 = size[dir], d1 = size[(dir+1) % 3], d2 = size[(dir+2) % 3];
  return ((mjtNum)8/15) * (mjtNum)mjPI * d0 * mji_pow4(mju_max(d1, d2));
}


// lift and drag forces due to motion in the fluid
static void mj_viscousForces(
  const mjtNum local_vels[6], const mjtNum fluid_density,
  const mjtNum fluid_viscosity, const mjtNum size[3],
  const mjtNum magnus_lift_coef, const mjtNum kutta_lift_coef,
  const mjtNum blunt_drag_coef, const mjtNum slender_drag_coef,
  const mjtNum ang_drag_coef, mjtNum local_force[6]) {
  const mjtNum lin_vel[3] = {local_vels[3], local_vels[4], local_vels[5]};
  const mjtNum ang_vel[3] = {local_vels[0], local_vels[1], local_vels[2]};
  const mjtNum pi = mjPI;
  const mjtNum volume = ((mjtNum)4/3) * pi * size[0] * size[1] * size[2];
  const mjtNum d_max = mju_max(mju_max(size[0], size[1]), size[2]);
  const mjtNum d_min = mju_min(mju_min(size[0], size[1]), size[2]);
  const mjtNum d_mid = size[0] + size[1] + size[2] - d_max - d_min;
  const mjtNum A_max = pi * d_max * d_mid;

  mjtNum magnus_force[3];
  mji_cross(magnus_force, ang_vel, lin_vel);
  magnus_force[0] *= magnus_lift_coef * fluid_density * volume;
  magnus_force[1] *= magnus_lift_coef * fluid_density * volume;
  magnus_force[2] *= magnus_lift_coef * fluid_density * volume;

  // unit velocity and normalized semi-axes
  const mjtNum speed = mju_norm3(lin_vel);
  const mjtNum inv_speed = speed > mjMINVAL ? 1 / speed : 0;
  const mjtNum v[3] = {lin_vel[0]*inv_speed, lin_vel[1]*inv_speed, lin_vel[2]*inv_speed};
  const mjtNum inv_dmax = d_max > mjMINVAL ? 1 / d_max : 0;
  const mjtNum s[3] = {size[0]*inv_dmax, size[1]*inv_dmax, size[2]*inv_dmax};

  // the dot product between velocity and the normal to the cross-section that
  // defines the body's projection along velocity is proj_num/sqrt(proj_denom)
  const mjtNum a_raw = mji_pow2(s[1] * s[2]);
  const mjtNum b_raw = mji_pow2(s[2] * s[0]);
  const mjtNum c_raw = mji_pow2(s[0] * s[1]);
  const mjtNum proj_num = a_raw * v[0]*v[0] + b_raw * v[1]*v[1] + c_raw * v[2]*v[2];
  const mjtNum inv_proj_num = proj_num > mjMINVAL ? 1 / proj_num : 0;
  const mjtNum a = a_raw * inv_proj_num;
  const mjtNum b = b_raw * inv_proj_num;
  const mjtNum c = c_raw * inv_proj_num;
  const mjtNum proj_denom = a*a * v[0]*v[0] + b*b * v[1]*v[1] + c*c * v[2]*v[2];

  // projected surface in the direction of the velocity
  const mjtNum A_proj = pi * d_max * d_max * mju_sqrt(proj_num * proj_denom);

  // not-unit normal to ellipsoid's projected area in the direction of velocity
  const mjtNum norm[3] = {a * v[0], b * v[1], c * v[2]};

  // cosine between velocity and normal to the surface
  // divided by proj_denom instead of sqrt(proj_denom) to account for skipped normalization in norm
  const mjtNum cos_alpha = proj_denom > mjMINVAL ? 1 / proj_denom : 0;
  mjtNum kutta_circ[3];
  mji_cross(kutta_circ, norm, lin_vel);
  kutta_circ[0] *= kutta_lift_coef * fluid_density * cos_alpha * A_proj;
  kutta_circ[1] *= kutta_lift_coef * fluid_density * cos_alpha * A_proj;
  kutta_circ[2] *= kutta_lift_coef * fluid_density * cos_alpha * A_proj;
  mjtNum kutta_force[3];
  mji_cross(kutta_force, kutta_circ, lin_vel);

  // viscous force and torque in Stokes flow, analytical for spherical bodies
  const mjtNum eq_sphere_D = ((mjtNum)2/3) * (size[0] + size[1] + size[2]);
  const mjtNum lin_visc_force_coef = 3 * pi * eq_sphere_D;
  const mjtNum lin_visc_torq_coef = pi * eq_sphere_D*eq_sphere_D*eq_sphere_D;

  // moments of inertia used to compute angular quadratic drag
  const mjtNum I_max = ((mjtNum)8/15) * pi * d_mid * mji_pow4(d_max);
  const mjtNum II[3] = {
    mji_ellipsoid_max_moment(size, 0),
    mji_ellipsoid_max_moment(size, 1),
    mji_ellipsoid_max_moment(size, 2)
  };
  const mjtNum mom_visc[3] = {
    ang_vel[0] * (ang_drag_coef*II[0] + slender_drag_coef*(I_max - II[0])),
    ang_vel[1] * (ang_drag_coef*II[1] + slender_drag_coef*(I_max - II[1])),
    ang_vel[2] * (ang_drag_coef*II[2] + slender_drag_coef*(I_max - II[2]))
  };

  const mjtNum drag_lin_coef =  // linear plus quadratic
                               fluid_viscosity*lin_visc_force_coef + fluid_density*speed*(
    A_proj*blunt_drag_coef + slender_drag_coef*(A_max - A_proj));
  const mjtNum drag_ang_coef =  // linear plus quadratic
                               fluid_viscosity * lin_visc_torq_coef +
                               fluid_density * mju_norm3(mom_visc);

  local_force[0] -= drag_ang_coef * ang_vel[0];
  local_force[1] -= drag_ang_coef * ang_vel[1];
  local_force[2] -= drag_ang_coef * ang_vel[2];
  local_force[3] += magnus_force[0] + kutta_force[0] - drag_lin_coef*lin_vel[0];
  local_force[4] += magnus_force[1] + kutta_force[1] - drag_lin_coef*lin_vel[1];
  local_force[5] += magnus_force[2] + kutta_force[2] - drag_lin_coef*lin_vel[2];
}
