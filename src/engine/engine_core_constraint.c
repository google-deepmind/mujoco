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

#include "engine/engine_core_constraint.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjxmacro.h>
#include "engine/engine_core_smooth.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_init.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_sleep.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"


//-------------------------- utility functions -----------------------------------------------------


// compute cell node Jacobians and combined chain for flex strain constraints
// npc: number of nodes per cell
// gindices: flex-local indices of cell nodes in flex
// cell_node_jac: output array of size 3*npc*cell_nnz (allocated on stack)
// mj_{mark/free}Stack in calling function
static mjtNum* cellNodeJac(const mjModel* m, mjData* d, int flex_id, int npc, const int* gindices,
                           int nv, const mjtNum* xpos_c, int* cell_chain, int* cell_nnz) {
  int nstart = m->flex_nodeadr[flex_id];
  const int* bodyid = m->flex_nodebodyid + nstart;

  // build per-cell sparse chain: union of bodyChain for npc nodes
  *cell_nnz = 0;
  int* dof_used = mjSTACKALLOC(d, nv, int);
  int* temp_chain = mjSTACKALLOC(d, nv, int);
  mju_zeroInt(dof_used, nv);
  for (int n = 0; n < npc; n++) {
    int temp_nnz = mj_bodyChain(m, bodyid[gindices[n]], temp_chain);
    for (int k = 0; k < temp_nnz; k++) {
      dof_used[temp_chain[k]] = 1;
    }
  }
  for (int q = 0; q < nv; q++) {
    if (dof_used[q]) {
      cell_chain[(*cell_nnz)++] = q;
    }
  }

  // build per-cell node Jacobians: 3*npc x cell_nnz
  mjtNum* cell_node_jac = mjSTACKALLOC(d, 3*npc*(*cell_nnz), mjtNum);
  mju_zero(cell_node_jac, 3*npc*(*cell_nnz));
  int* chain_col = mjSTACKALLOC(d, nv, int);
  mjtNum* blk_jac = mjSTACKALLOC(d, 3*nv, mjtNum);
  for (int n = 0; n < npc; n++) {
    int body = bodyid[gindices[n]];
    int chain_n = mj_bodyChain(m, body, chain_col);
    mju_zero(blk_jac, 3*chain_n);
    mj_jacSparse(m, d, blk_jac, NULL, xpos_c + 3*n,
                 body, chain_n, chain_col, 0);
    // map node's sparse chain into cell_chain indexing
    for (int r = 0; r < 3; r++) {
      for (int k = 0; k < chain_n; k++) {
        // find chain_col[k] in cell_chain via linear scan (chain is short)
        for (int cc = 0; cc < *cell_nnz; cc++) {
          if (cell_chain[cc] == chain_col[k]) {
            cell_node_jac[(3*n + r)*(*cell_nnz) + cc] = blk_jac[r*chain_n + k];
            break;
          }
        }
      }
    }
  }

  return cell_node_jac;
}


// compute strain Jacobian from strain derivative w.r.t. cell-local node positions
// dSdx: world-frame input array of size 3*npc (dStrain/dNodePosition for cell nodes)
// cell_node_jac: input array of size 3*npc*cell_nnz (sparse Jacobians)
// strain_jac: output array of size cell_nnz (dStrain/dq)
static void cellStrainJac(int npc, int cell_nnz,
                          const mjtNum* dSdx,
                          const mjtNum* cell_node_jac,
                          mjtNum* strain_jac) {
  mju_zero(strain_jac, cell_nnz);
  for (int n = 0; n < npc; n++) {
    for (int c = 0; c < 3; c++) {
      mjtNum w = dSdx[3*n + c];
      if (w == 0) continue;
      int row = 3*n + c;
      for (int k = 0; k < cell_nnz; k++) {
        strain_jac[k] += w * cell_node_jac[row*cell_nnz+k];
      }
    }
  }
}


// warn on constraint arena exhaustion and clear efc pointers
static void cnstrFull(mjData* d) {
  mj_warning(d, mjWARN_CNSTRFULL, d->narena);
  mj_clearEfc(d);
}


// allocate efc arrays on arena, return 1 on success, 0 on failure
static int arenaAllocEfc(const mjModel* m, mjData* d) {
#undef MJ_M
#define MJ_M(n) m->n
#undef MJ_D
#define MJ_D(n) d->n

  // move arena pointer to end of contact array
  d->parena = d->ncon * sizeof(mjContact);

  // poison remaining memory
#ifdef mjUSEASAN
  ASAN_POISON_MEMORY_REGION(
    (char*)d->arena + d->parena, d->narena - d->pstack - d->parena);
#endif

#define X(type, name, nr, nc)                                                 \
  d->name = mj_arenaAllocByte(d, sizeof(type) * (nr) * (nc), _Alignof(type)); \
  if (!d->name) {                                                             \
    cnstrFull(d);                                                             \
    return 0;                                                                 \
  }

  MJDATA_ARENA_POINTERS_SOLVER
#undef X

#undef MJ_M
#define MJ_M(n) n
#undef MJ_D
#define MJ_D(n) n

  return 1;
}


// mix 3D contact friction according to fricmix rule
void mj_mixFriction(mjtNum fri[3], const mjtNum friction1[3], const mjtNum friction2[3],
                    int fricmix) {
  for (int i=0; i < 3; i++) {
    switch ((mjtFricMix) fricmix) {
    case mjFRICMIX_MAX:
    default:
      fri[i] = mju_max(friction1[i], friction2[i]);
      break;
    case mjFRICMIX_GEOMETRIC: {
      mjtNum fri1 = friction1[i] > 0 ? friction1[i] : 0;
      mjtNum fri2 = friction2[i] > 0 ? friction2[i] : 0;
      fri[i] = mju_sqrt(fri1*fri2);
      break;
    }
    case mjFRICMIX_MIN:
      fri[i] = mju_min(friction1[i], friction2[i]);
      break;
    }
  }
}


// mix contact solver reference parameters according to solmix rule
void mj_mixSolRef(mjtNum solref[mjNREF], const mjtNum solref1[mjNREF],
                  const mjtNum solref2[mjNREF], int solmix) {
  mjtNum r10 = solref1[0], r11 = solref1[1];
  mjtNum r20 = solref2[0], r21 = solref2[1];

  switch ((mjtSolMix) solmix) {
  case mjSOLMIX_SERIES: {
    int std1 = (r10 > 0 && r11 > 0);
    int std2 = (r20 > 0 && r21 > 0);
    int dir1 = (r10 <= 0 && r11 <= 0);
    int dir2 = (r20 <= 0 && r21 <= 0);

    // valid standard, direct, or mixed inputs; malformed mixed-sign falls through to legacy
    if ((std1 || dir1) && (std2 || dir2)) {
      // pure-damper edge cases (k1 == 0 or k2 == 0; standard always has k > 0)
      int k1_zero = (dir1 && r10 == 0);
      int k2_zero = (dir2 && r20 == 0);
      if (k1_zero || k2_zero) {
        mjtNum b;
        if (k1_zero && k2_zero) {
          mjtNum b1 = -r11;
          mjtNum b2 = -r21;
          if (b1 > 0 && b2 > 0) {
            mjtNum lo = mju_min(b1, b2);
            mjtNum hi = mju_max(b1, b2);
            b = 2*lo / (1 + lo/hi);
          } else {
            b = 0;
          }
        } else {
          b = k1_zero ? -r11 : -r21;
        }
        solref[0] = 0;
        solref[1] = (b > 0) ? -b : 0;
        return;
      }

      // positive stiffness on both sides: s_i = 1 / sqrt(k_i), z_i = damping ratio
      mjtNum s1 = std1 ? r10*r11 : 1 / mju_sqrt(-r10);
      mjtNum s2 = std2 ? r20*r21 : 1 / mju_sqrt(-r20);
      mjtNum z1 = std1 ? r11 : -r11*s1/2;
      mjtNum z2 = std2 ? r21 : -r21*s2/2;
      mjtNum smax = mju_max(s1, s2);
      if (smax > 0) {
        mjtNum u1 = s1 / smax;
        mjtNum u2 = s2 / smax;
        mjtNum c1 = u1*u1;
        mjtNum c2 = u2*u2;
        mjtNum csum = c1 + c2;
        mjtNum zeta = (c1*z1 + c2*z2) / csum;
        mjtNum s = smax*mju_sqrt(csum/2);

        // stay in standard format when both inputs are standard (preserves refsafe clamping)
        if (std1 && std2) {
          solref[0] = s / zeta;
          solref[1] = zeta;
        } else {
          mjtNum inv_s = 1 / s;
          mjtNum b = 2*inv_s*zeta;
          solref[0] = -(inv_s*inv_s);
          solref[1] = (b > 0) ? -b : 0;
        }
        return;
      }
    }
    break;
  }

  case mjSOLMIX_AVERAGE:
  default:
    break;
  }

  // legacy average (standard) / min (direct or mixed)
  if (r10 > 0 && r20 > 0) {
    solref[0] = (r10 + r20)/2;
    solref[1] = (r11 + r21)/2;
  } else {
    solref[0] = mju_min(r10, r20);
    solref[1] = mju_min(r11, r21);
  }
}


// mix contact solver impedance parameters according to solmix rule
void mj_mixSolImp(mjtNum solimp[mjNIMP], const mjtNum solimp1[mjNIMP],
                  const mjtNum solimp2[mjNIMP], int solmix) {
  switch ((mjtSolMix) solmix) {
  case mjSOLMIX_SERIES:
    // d0 and dw: harmonic mean (average of series compliances R = (1-d)/d)
    for (int i=0; i < 2; i++) {
      mjtNum d1 = solimp1[i];
      mjtNum d2 = solimp2[i];
      if (d1 > 0 && d2 > 0) {
        mjtNum lo = mju_min(d1, d2);
        mjtNum hi = mju_max(d1, d2);
        solimp[i] = 2*lo / (1 + lo/hi);
      } else {
        solimp[i] = 0;
      }
    }

    // shape parameters (width, midpoint, power): arithmetic average
    for (int i=2; i < mjNIMP; i++) {
      solimp[i] = (solimp1[i] + solimp2[i])/2;
    }
    return;

  case mjSOLMIX_AVERAGE:
  default:
    for (int i=0; i < mjNIMP; i++) {
      solimp[i] = (solimp1[i] + solimp2[i])/2;
    }
    return;
  }
}


// compute per-particle adhesive force (N) for a flex contact side (0 for dim >= 1)
static inline mjtNum flexContactAdhesion(const mjModel* m, int f) {
  if (f < 0 || m->flex_dim[f] != 0) {
    return 0;
  }
  mjtNum r = m->flex_radius[f];
  return m->flex_adhesion[f] * (mjtNum)mjPI * r * r;
}


// compute contact condim, solref, solimp, friction, adhesion
void mj_contactParam(const mjModel* m, int* condim, mjtNum* solref, mjtNum* solimp,
                     mjtNum* friction, mjtNum* adhesion, int g1, int g2, int f1, int f2) {
  mjtNum fri[3] = {0, 0, 0};

  // get parameters from geom1 or flex1
  int priority1 =           (f1 < 0) ? m->geom_priority[g1]     : m->flex_priority[f1];
  int condim1 =             (f1 < 0) ? m->geom_condim[g1]       : m->flex_condim[f1];
  const mjtNum* solref1 =   (f1 < 0) ? m->geom_solref+g1*mjNREF : m->flex_solref+f1*mjNREF;
  const mjtNum* solimp1 =   (f1 < 0) ? m->geom_solimp+g1*mjNIMP : m->flex_solimp+f1*mjNIMP;
  const mjtNum* friction1 = (f1 < 0) ? m->geom_friction+g1*3    : m->flex_friction+f1*3;
  mjtNum adhesion1 =        (f1 < 0) ? m->geom_adhesion[g1]     : flexContactAdhesion(m, f1);

  // get parameters from geom2 or flex2
  int priority2 =           (f2 < 0) ? m->geom_priority[g2]     : m->flex_priority[f2];
  int condim2 =             (f2 < 0) ? m->geom_condim[g2]       : m->flex_condim[f2];
  const mjtNum* solref2 =   (f2 < 0) ? m->geom_solref+g2*mjNREF : m->flex_solref+f2*mjNREF;
  const mjtNum* solimp2 =   (f2 < 0) ? m->geom_solimp+g2*mjNIMP : m->flex_solimp+f2*mjNIMP;
  const mjtNum* friction2 = (f2 < 0) ? m->geom_friction+g2*3    : m->flex_friction+f2*3;
  mjtNum adhesion2 =        (f2 < 0) ? m->geom_adhesion[g2]     : flexContactAdhesion(m, f2);

  // different priority: copy from item with higher priority
  if (priority1 > priority2) {
    *condim = condim1;
    mju_copy(solref, solref1, mjNREF);
    mju_copy(solimp, solimp1, mjNIMP);
    mju_copy(fri, friction1, 3);
    *adhesion = adhesion1;
  }
  else if (priority1 < priority2) {
    *condim = condim2;
    mju_copy(solref, solref2, mjNREF);
    mju_copy(solimp, solimp2, mjNIMP);
    mju_copy(fri, friction2, 3);
    *adhesion = adhesion2;
  }

  // same priority
  else {
    // adhesion: each surface contributes its own attraction
    *adhesion = adhesion1 + adhesion2;
    // condim: max
    *condim = mjMAX(condim1, condim2);

    // reference
    mj_mixSolRef(solref, solref1, solref2, m->opt.solmix);

    // impedance
    mj_mixSolImp(solimp, solimp1, solimp2, m->opt.solmix);

    // friction: mix according to fricmix
    mj_mixFriction(fri, friction1, friction2, m->opt.fricmix);
  }

  // unpack 5D friction
  friction[0] = fri[0];
  friction[1] = fri[0];
  friction[2] = fri[1];
  friction[3] = fri[2];
  friction[4] = fri[2];

  // SHOULD NOT OCCUR
  if (*condim > 6 || *condim < 1) {
    mjERROR("Invalid condim value: %d", *condim);
  }
}


// assign/clamp contact friction parameters
void mj_assignFriction(const mjModel* m, mjtNum* target, const mjtNum* source) {
  if (mjENABLED(mjENBL_OVERRIDE)) {
    for (int i=0; i < 5; i++) {
      target[i] = mju_max(mjMINMU, m->opt.o_friction[i]);
    }
  } else {
    for (int i=0; i < 5; i++) {
      target[i] = mju_max(mjMINMU, source[i]);
    }
  }
}


// assign/override contact reference parameters
void mj_assignRef(const mjModel* m, mjtNum* target, const mjtNum* source) {
  if (mjENABLED(mjENBL_OVERRIDE)) {
    mju_copy(target, m->opt.o_solref, mjNREF);
  } else {
    mju_copy(target, source, mjNREF);
  }
}


// assign/override contact impedance parameters
void mj_assignImp(const mjModel* m, mjtNum* target, const mjtNum* source) {
  if (mjENABLED(mjENBL_OVERRIDE)) {
    mju_copy(target, m->opt.o_solimp, mjNIMP);
  } else {
    mju_copy(target, source, mjNIMP);
  }
}


// assign/override contact margin
mjtNum mj_assignMargin(const mjModel* m, mjtNum source) {
  if (mjENABLED(mjENBL_OVERRIDE)) {
    return m->opt.o_margin;
  } else {
    return source;
  }
}


// add contact to d->contact list; return 0 if success; 1 if buffer full
int mj_addContact(const mjModel* m, mjData* d, const mjContact* con) {
  // move arena pointer back to the end of the existing contact array and invalidate efc_ arrays
  mj_clearEfc(d);

  // copy contact
  mjContact* dst = mj_arenaAllocByte(d, sizeof(mjContact), _Alignof(mjContact));
  if (!dst) {
    mj_warning(d, mjWARN_CONTACTFULL, d->ncon);
    return 1;
  }
  *dst = *con;

  // increase counter, return success
  d->ncon++;
  return 0;
}


// add #size rows to constraint Jacobian; set pos, margin, frictionloss, type, id
static void mj_addConstraint(const mjModel* m, mjData* d,
                             const mjtNum* jac, const mjtNum* pos,
                             const mjtNum* margin, mjtNum frictionloss,
                             int size, int type, int id, int NV, const int* chain) {
  int empty, nv = m->nv, nefc = d->nefc;
  int *nnz = d->efc_J_rownnz, *adr = d->efc_J_rowadr, *ind = d->efc_J_colind;
  mjtNum *J = d->efc_J;

  // init empty guard for constraints other than contact and capstan friction
  if (type == mjCNSTR_CONTACT_FRICTIONLESS ||
      type == mjCNSTR_CONTACT_PYRAMIDAL ||
      type == mjCNSTR_CONTACT_ELLIPTIC ||
      type == mjCNSTR_FRICTION_CAPSTAN) {
    empty = 0;
  } else {
    empty = 1;
  }

  // dense: copy entire Jacobian
  if (!mj_isSparse(m)) {
    // make sure jac is not empty
    if (empty) {
      for (int i=0; i < size*nv; i++) {
        if (jac[i]) {
          empty = 0;
          break;
        }
      }
    }

    // copy if not empty
    if (!empty) {
      mju_copy(J + nefc*nv, jac, size*nv);
    }
  }

  // sparse: copy chain
  else {
    // clamp NV (in case -1 was used in constraint construction)
    NV = mjMAX(0, NV);

    if (NV) {
      empty = 0;
    } else if (empty) {
      // all rows are empty, return early
      return;
    }

    // chain required in sparse mode
    if (NV && !chain) {
      mjERROR("called with dense arguments");
    }

    // process size elements
    for (int i=0; i < size; i++) {
      // set row address
      adr[nefc+i] = (nefc+i ? adr[nefc+i-1]+nnz[nefc+i-1] : 0);

      // set row descriptor
      nnz[nefc+i] = NV;

      // copy if not empty
      if (NV) {
        mju_copyInt(ind + adr[nefc+i], chain, NV);
        mju_copy(J + adr[nefc+i], jac + i*NV, NV);
      }
    }
  }

  // all rows empty: skip constraint
  if (empty) {
    return;
  }

  // set constraint pos, margin, frictionloss, type, id
  for (int i=0; i < size; i++) {
    d->efc_pos[nefc+i] = (pos ? pos[i] : 0);
    d->efc_margin[nefc+i] = (margin ? margin[i] : 0);
    d->efc_frictionloss[nefc+i] = frictionloss;
    d->efc_type[nefc+i] = type;
    d->efc_id[nefc+i] = id;
  }

  // increase counters
  d->nefc += size;
  if (type == mjCNSTR_EQUALITY) {
    d->ne += size;
  } else if (type == mjCNSTR_FRICTION_DOF ||
             type == mjCNSTR_FRICTION_TENDON ||
             type == mjCNSTR_FRICTION_CAPSTAN) {
    d->nf += size;
  } else if (type == mjCNSTR_LIMIT_JOINT || type == mjCNSTR_LIMIT_TENDON) {
    d->nl += size;
  }
}


// compute global anchor points for connect/weld equality constraints
static void equalityAnchors(const mjModel* m, const mjData* d, int eq_id,
                            mjtNum pos1[3], mjtNum pos2[3],
                            int* body1, int* body2) {
  mjtEq type = (mjtEq) m->eq_type[eq_id];
  int obj1 = m->eq_obj1id[eq_id];
  int obj2 = m->eq_obj2id[eq_id];

  if (m->eq_objtype[eq_id] == mjOBJ_BODY) {
    const mjtNum* data = m->eq_data + mjNEQDATA*eq_id;
    if (type == mjEQ_CONNECT) {
      mju_mulMatVec3(pos1, d->xmat + 9*obj1, data);
      mju_addTo3(pos1, d->xpos + 3*obj1);
      mju_mulMatVec3(pos2, d->xmat + 9*obj2, data + 3);
      mju_addTo3(pos2, d->xpos + 3*obj2);
    } else {
      // weld uses data+3*(1-j) for anchor
      mju_mulMatVec3(pos1, d->xmat + 9*obj1, data + 3);
      mju_addTo3(pos1, d->xpos + 3*obj1);
      mju_mulMatVec3(pos2, d->xmat + 9*obj2, data);
      mju_addTo3(pos2, d->xpos + 3*obj2);
    }
    *body1 = obj1;
    *body2 = obj2;
  } else {
    mju_copy3(pos1, d->site_xpos + 3*obj1);
    mju_copy3(pos2, d->site_xpos + 3*obj2);
    *body1 = m->site_bodyid[obj1];
    *body2 = m->site_bodyid[obj2];
  }
}


// resolve 3D cell layout, optional local node indices, and stiffness block for mjEQ_FLEXSTRAIN
static const mjtNum* flexStrainCell(const mjModel* m, int eq_id, int* npe_out, int* neig_out,
                                    int* gindices) {
  int f = m->eq_obj1id[eq_id];
  int order = m->flex_interp[f];
  int cy = m->flex_cellnum[3*f+1];
  int cz = m->flex_cellnum[3*f+2];
  int npe = (order+1)*(order+1)*(order+1);
  const mjtNum* data = m->eq_data + mjNEQDATA*eq_id;
  int ci = (int)data[0];
  int cj = (int)data[1];
  int ck = (int)data[2];
  int elem_idx = ci*cy*cz + cj*cz + ck;
  int ndof_elem = 3*npe;

  *npe_out = npe;
  const mjtNum* k_elem = NULL;
  if (m->flex_stiffnessadr[f] >= 0) {
    k_elem = m->flex_stiffness + m->flex_stiffnessadr[f] + elem_idx*ndof_elem*ndof_elem;
  }
  if (neig_out) {
    *neig_out = k_elem ? (int)k_elem[0] : 0;
  }
  if (gindices) {
    mju_flexGatherCellState(order, cy, cz, ci, cj, ck,
                            NULL, NULL, NULL, NULL, NULL, NULL, gindices, NULL);
  }
  return k_elem;
}


// structural nonzeros in the edge constraint; distinct weld roots can both be DOF-less
static inline int flexEdgeNnz(const mjModel* m, int e) {
  return m->flexedge_rigid[e] ? 0 : m->flexedge_J_rownnz[e];
}


// return 1 if flex edge e has a constraint row: rigid edges have none, and mj_addConstraint drops
// rows with an empty (sparse) or all-zero (dense) Jacobian
static inline int flexEdgeHasRow(const mjModel* m, const mjData* d, int e, int issparse) {
  int nnz = flexEdgeNnz(m, e);
  if (!nnz) {
    return 0;
  }
  return issparse || !mju_isZero(d->flexedge_J + m->flexedge_J_rowadr[e], nnz);
}


// record the first constraint row address for tendon id
static inline void recordTendonEfcAdr(mjData* d, int id, int efcadr) {
  if (d->tendon_efcadr[id] == -1) {
    d->tendon_efcadr[id] = efcadr;
  }
}


//--------------------- instantiate constraints by type --------------------------------------------

// equality constraints
static void mj_instantiateEquality(const mjModel* m, mjData* d) {
  int issparse = mj_isSparse(m), nv = m->nv;
  int id[2], size, NV, NV2, *chain = NULL, *chain2 = NULL;
  int flex_edgeadr, flex_edgenum;
  mjtNum cpos[6], pos[2][3], ref[2], dif, deriv;
  mjtNum quat[4], quat1[4], quat2[4], quat3[4], axis[3];
  mjtNum *jac[2], *jacdif, *data;

  // disabled or no equality constraints: return
  if (mjDISABLED(mjDSBL_EQUALITY) || m->nemax == 0) {
    return;
  }

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  mj_markStack(d);

  // allocate space
  jac[0] = mjSTACKALLOC(d, 6*nv, mjtNum);
  jac[1] = mjSTACKALLOC(d, 6*nv, mjtNum);
  jacdif = mjSTACKALLOC(d, 6*nv, mjtNum);
  if (issparse) {
    chain = mjSTACKALLOC(d, nv, int);
    chain2 = mjSTACKALLOC(d, nv, int);
  }

  // find active equality constraints
  for (int i=0; i < m->neq; i++) {
    // skip inactive
    if (!d->eq_active[i]) {
      continue;
    }

    // skip sleeping
    if (sleep_filter && mj_sleepState(m, d, mjOBJ_EQUALITY, i) == mjS_ASLEEP) {
      continue;
    }

    // get constraint data
    data = m->eq_data + mjNEQDATA*i;
    id[0] = m->eq_obj1id[i];
    id[1] = m->eq_obj2id[i];
    size = 0;
    NV = 0;
    NV2 = 0;
    int body_id[2];

    // process according to type
    switch ((mjtEq) m->eq_type[i]) {
    case mjEQ_CONNECT:              // connect bodies with ball joint
      // find global anchor points (body or site semantics)
      equalityAnchors(m, d, i, pos[0], pos[1], body_id, body_id + 1);

      // compute position error
      mju_sub3(cpos, pos[0], pos[1]);

      // compute Jacobian difference (opposite of contact: 0 - 1)
      NV = mj_jacDifPair(m, d, chain, body_id[1], body_id[0], pos[1], pos[0],
                         jac[1], jac[0], jacdif, NULL, NULL, NULL, issparse,
                         /*flg_skipcommon=*/0);

      // copy difference into jac[0]
      mju_copy(jac[0], jacdif, 3*NV);

      size = 3;
      break;

    case mjEQ_WELD:                 // fix relative position and orientation
      // find global anchor points (body or site semantics)
      equalityAnchors(m, d, i, pos[0], pos[1], body_id, body_id + 1);

      // compute position error
      mju_sub3(cpos, pos[0], pos[1]);

      // get torquescale coefficient
      mjtNum torquescale = data[10];

      // compute error Jacobian (opposite of contact: 0 - 1)
      NV = mj_jacDifPair(m, d, chain, body_id[1], body_id[0], pos[1], pos[0],
                          jac[1], jac[0], jacdif,
                          jac[1]+3*nv, jac[0]+3*nv, jacdif+3*nv, issparse,
                          /*flg_skipcommon=*/0);

      // copy difference into jac[0], compress translation:rotation if sparse
      mju_copy(jac[0], jacdif, 3*NV);
      mju_copy(jac[0]+3*NV, jacdif+3*nv, 3*NV);

      // orientation, body semantic
      if (m->eq_objtype[i] == mjOBJ_BODY) {
        // compute orientation error: neg(q1) * q0 * relpose (axis components only)
        mjtNum* relpose = data+6;
        mji_mulQuat(quat, d->xquat+4*id[0], relpose);   // quat = q0*relpose
        mju_negQuat(quat1, d->xquat+4*id[1]);           // quat1 = neg(q1)
      }

      // orientation, site semantic
      else {
        mju_copy4(quat, d->site_xquat+4*id[0]);
        mju_negQuat(quat1, d->site_xquat+4*id[1]);
      }

      mji_mulQuat(quat2, quat1, quat);
      mju_scl3(cpos+3, quat2+1, torquescale);         // scale axis components by torquescale

      // correct rotation Jacobian: 0.5 * neg(q1) * (jac0-jac1) * q0 * relpose
      for (int j=0; j < NV; j++) {
        // axis = [jac0-jac1]_col(j)
        axis[0] = jac[0][3*NV+j];
        axis[1] = jac[0][4*NV+j];
        axis[2] = jac[0][5*NV+j];

        // apply formula
        mju_mulQuatAxis(quat2, quat1, axis);    // quat2 = neg(q1)*(jac0-jac1)
        mji_mulQuat(quat3, quat2, quat);        // quat3 = neg(q1)*(jac0-jac1)*q0*relpose

        // correct Jacobian
        jac[0][3*NV+j] = quat3[1]/2;
        jac[0][4*NV+j] = quat3[2]/2;
        jac[0][5*NV+j] = quat3[3]/2;
      }

      // scale rotational jacobian by torquescale
      mju_scl(jac[0]+3*NV, jac[0]+3*NV, torquescale, 3*NV);

      size = 6;
      break;

    case mjEQ_JOINT:                // couple joint values with quartic polynomial
    case mjEQ_TENDON:               // couple tendon lengths with quartic polynomial
      // get scalar positions and their Jacobians
      for (int j=0; j < 1+(id[1] >= 0); j++) {
        int* nv_j = j ? &NV2 : &NV;
        int* ch_j = j ? chain2 : chain;
        if (m->eq_type[i] == mjEQ_JOINT) {    // joint object
          pos[j][0] = d->qpos[m->jnt_qposadr[id[j]]];
          ref[j] = m->qpos0[m->jnt_qposadr[id[j]]];

          // make Jacobian: sparse or dense
          if (issparse) {
            *nv_j = 1;
            ch_j[0] = m->jnt_dofadr[id[j]];
            jac[j][0] = 1;
          } else {
            mju_zero(jac[j], nv);
            jac[j][m->jnt_dofadr[id[j]]] = 1;
          }
        } else {                            // tendon object
          pos[j][0] = d->ten_length[id[j]];
          ref[j] = m->tendon_length0[id[j]];

          // copy Jacobian: sparse or dense
          if (issparse) {
            *nv_j = m->ten_J_rownnz[id[j]];
            mju_copyInt(ch_j, m->ten_J_colind+m->ten_J_rowadr[id[j]], *nv_j);
            mju_copy(jac[j], d->ten_J+m->ten_J_rowadr[id[j]], *nv_j);
          } else {
            mju_sparse2dense(jac[j], d->ten_J, 1, nv, m->ten_J_rownnz+id[j],
                             m->ten_J_rowadr+id[j], m->ten_J_colind);
          }
        }
      }

      // both objects defined
      if (id[1] >= 0) {
        // compute position error
        dif = pos[1][0] - ref[1];
        cpos[0] = pos[0][0] - ref[0] - data[0] -
                  (data[1]*dif + data[2]*dif*dif + data[3]*dif*dif*dif + data[4]*dif*dif*dif*dif);

        // compute derivative
        deriv = data[1] + 2*data[2]*dif + 3*data[3]*dif*dif + 4*data[4]*dif*dif*dif;

        // compute Jacobian: sparse or dense
        if (issparse) {
          NV = mju_combineSparse(jac[0], jac[1], 1, -deriv, NV, NV2, chain, chain2);
        } else {
          mju_addToScl(jac[0], jac[1], -deriv, nv);
        }
      }

      // only one object defined
      else {
        // compute position error
        cpos[0] = pos[0][0] - ref[0] - data[0];

        // jac[0] already has the correct Jacobian
      }

      size = 1;
      break;

    case mjEQ_FLEXSTRAIN: {
      int f = id[0];
      int nodenum = m->flex_nodenum[f];
      int interp = m->flex_interp[f];
      if (interp <= 0 || !nodenum) {
        break;
      }

      // volume mode: each constraint represents a single 3D cell
      int order = interp;
      if (order > 2) {
        mjERROR("flex strain constraints only support order 1 and 2, got %d", order);
      }

      int nstart = m->flex_nodeadr[f];
      const int* bodyid = m->flex_nodebodyid + nstart;
      mj_markStack(d);

      // get element node indices and eigenmode block
      int npe, neig;
      int gindices[125];  // oversized scratch; max npe is 27 for order <= 2
      const mjtNum* k_elem = flexStrainCell(m, i, &npe, &neig, gindices);

      // compute positions only for element nodes (npe << nodenum)
      mjtNum* xpos_e = mjSTACKALLOC(d, 3*npe, mjtNum);
      mjtNum* refpos_e = mjSTACKALLOC(d, 3*npe, mjtNum);
      for (int n = 0; n < npe; n++) {
        int gn = gindices[n];
        mj_flexNodePos(m, d, f, gn + nstart, xpos_e + 3*n);
        mju_copy3(refpos_e + 3*n, m->flex_node0 + 3*(gn + nstart));
      }

      // compute corotational quaternion
      mjtNum elem_quat[4] = {1, 0, 0, 0};
      mjtNum center[3] = {0.5, 0.5, 0.5};
      mjtNum mat[9];
      mju_defGradient(mat, center, xpos_e, order);
      for (int col = 0; col < 3; col++) {
        mjtNum dc = refpos_e[3*(npe - 1) + col] - refpos_e[col];
        if (dc > mjMINVAL) {
          mjtNum inv = 1 / dc;
          mat[0*3+col] *= inv;
          mat[1*3+col] *= inv;
          mat[2*3+col] *= inv;
        }
      }
      mju_mat2Rot(elem_quat, mat);
      mju_negQuat(elem_quat, elem_quat);

      // check fast path: all element nodes sit on distinct simple 3-DOF slider bodies
      // (body_simple == 2 => J_n is 3x3 cdof[3..5] at body_dofadr[b]+0..2, zero cross product)
      int all_simple = 1, all_eye = 1;
      int node_da[125], order_idx[125], node_slot[125];
      for (int n=0; n < npe; n++) {
        int b = m->body_weldid[bodyid[gindices[n]]];
        if (m->body_simple[b] != 2 || m->body_dofnum[b] != 3) {
          all_simple = 0;
          break;
        }
        node_da[n] = m->body_dofadr[b];
        order_idx[n] = n;
      }
      if (all_simple) {
        for (int k=1; k < npe; k++) {
          int key = order_idx[k], kd = node_da[key], j = k - 1;
          while (j >= 0 && node_da[order_idx[j]] > kd) {
            order_idx[j+1] = order_idx[j];
            j--;
          }
          order_idx[j+1] = key;
        }
        for (int k=1; k < npe; k++) {
          if (node_da[order_idx[k]] == node_da[order_idx[k-1]]) {
            all_simple = 0;
            break;
          }
        }
      }

      // build per-element sparse chain and node Jacobians
      int elem_nnz = 0;
      int* elem_chain = NULL;
      mjtNum* elem_node_jac = NULL;
      mjtNum* dSdx = NULL;
      if (all_simple) {
        elem_nnz = 3 * npe;
        elem_chain = mjSTACKALLOC(d, elem_nnz, int);
        for (int k=0; k < npe; k++) {
          int n = order_idx[k];
          int da = node_da[n];
          node_slot[n] = 3*k;
          elem_chain[3*k+0] = da+0;
          elem_chain[3*k+1] = da+1;
          elem_chain[3*k+2] = da+2;
          if (all_eye && !mju_cdofSlideIsEye(d->cdof, da)) {
            all_eye = 0;
          }
        }
      } else {
        elem_chain = mjSTACKALLOC(d, nv, int);
        elem_node_jac = cellNodeJac(m, d, f, npe, gindices, nv, xpos_e, elem_chain, &elem_nnz);
        dSdx = mjSTACKALLOC(d, 3*npe, mjtNum);
      }

      mjtNum* strain_jac = mjSTACKALLOC(d, elem_nnz, mjtNum);

      // for dense mode: allocate and zero a dense Jacobian buffer once
      mjtNum* dense_jac = NULL;
      if (!issparse) {
        dense_jac = mjSTACKALLOC(d, nv, mjtNum);
        mju_zero(dense_jac, nv);
      }

      int ndof_elem = 3*npe;

      // compute displacement in corotational frame
      mjtNum* displ_e = mjSTACKALLOC(d, ndof_elem, mjtNum);
      for (int n = 0; n < npe; n++) {
        // rotate xpos_e to corotational frame
        mjtNum xrot[3];
        mju_rotVecQuat(xrot, xpos_e + 3*n, elem_quat);
        displ_e[3*n+0] = xrot[0] - refpos_e[3*n+0];
        displ_e[3*n+1] = xrot[1] - refpos_e[3*n+1];
        displ_e[3*n+2] = xrot[2] - refpos_e[3*n+2];
      }

      // compute inverse quaternion for rotating eigenvectors to world frame
      mjtNum elem_quat_inv[4];
      mju_negQuat(elem_quat_inv, elem_quat);

      // loop over eigenmodes
      for (int eig = 0; eig < neig; eig++) {
        const mjtNum* eigvec = k_elem + 1 + eig * ndof_elem;

        // constraint residual: dot product of scaled eigenvector with displacement
        mjtNum residual = 0;
        for (int j = 0; j < ndof_elem; j++) {
          residual += eigvec[j] * displ_e[j];
        }
        cpos[0] = residual;

        // rotate eigenvector to world frame and contract with node Jacobians
        if (all_simple) {
          if (all_eye) {
            for (int n=0; n < npe; n++) {
              mju_rotVecQuat(strain_jac + node_slot[n], eigvec + 3*n, elem_quat_inv);
            }
          } else {
            for (int n=0; n < npe; n++) {
              mjtNum v[3];
              mju_rotVecQuat(v, eigvec + 3*n, elem_quat_inv);
              int da = node_da[n], s = node_slot[n];
              strain_jac[s+0] = mju_dot3(v, d->cdof + 6*(da+0) + 3);
              strain_jac[s+1] = mju_dot3(v, d->cdof + 6*(da+1) + 3);
              strain_jac[s+2] = mju_dot3(v, d->cdof + 6*(da+2) + 3);
            }
          }
        } else {
          for (int n=0; n < npe; n++) {
            mju_rotVecQuat(dSdx + 3*n, eigvec + 3*n, elem_quat_inv);
          }
          cellStrainJac(npe, elem_nnz, dSdx, elem_node_jac, strain_jac);
        }

        if (issparse) {
          mj_addConstraint(m, d, strain_jac, cpos, 0, 0, 1, mjCNSTR_EQUALITY, i,
                           elem_nnz, elem_chain);
        } else {
          for (int k = 0; k < elem_nnz; k++) {
            dense_jac[elem_chain[k]] = strain_jac[k];
          }
          mj_addConstraint(m, d, dense_jac, cpos, 0, 0, 1, mjCNSTR_EQUALITY, i, 0, NULL);
          for (int k = 0; k < elem_nnz; k++) {
            dense_jac[elem_chain[k]] = 0;
          }
        }
      }

      mj_freeStack(d);
      break;
    }

  case mjEQ_FLEX:
    // edge constraint mode: add one constraint per non-rigid edge with nonzero Jacobian
    flex_edgeadr = m->flex_edgeadr[id[0]];
    flex_edgenum = m->flex_edgenum[id[0]];
    for (int e=flex_edgeadr; e < flex_edgeadr+flex_edgenum; e++) {
      // skip rigid or zero Jacobian
      if (!flexEdgeHasRow(m, d, e, issparse)) {
        continue;
      }

      // position error
      cpos[0] = d->flexedge_length[e] - m->flexedge_length0[e];

      // add constraint: sparse or dense
      if (issparse) {
        mj_addConstraint(m, d, d->flexedge_J+m->flexedge_J_rowadr[e], cpos, 0, 0,
                          1, mjCNSTR_EQUALITY, i,
                          m->flexedge_J_rownnz[e],
                          m->flexedge_J_colind+m->flexedge_J_rowadr[e]);
      } else {
        mju_sparse2dense(jac[0], d->flexedge_J, 1, nv, m->flexedge_J_rownnz+e,
                         m->flexedge_J_rowadr+e, m->flexedge_J_colind);
        mj_addConstraint(m, d, jac[0], cpos, 0, 0, 1, mjCNSTR_EQUALITY, i, 0, NULL);
      }
    }
    break;

    default:                    // SHOULD NOT OCCUR
      mjERROR("invalid equality constraint type %d", m->eq_type[i]);
    }

    // add constraint
    if (size) {
      int efcadr = d->nefc;
      mj_addConstraint(m, d, jac[0], cpos, 0, 0,
                       size, mjCNSTR_EQUALITY, i,
                       issparse ? NV : 0,
                       issparse ? chain : NULL);

      // set tendon_efcadr
      if (m->eq_type[i] == mjEQ_TENDON && d->nefc > efcadr) {
        recordTendonEfcAdr(d, id[0], efcadr);
        if (id[1] >= 0) {
          recordTendonEfcAdr(d, id[1], efcadr);
        }
      }
    }
  }

  mj_freeStack(d);
}


// subtract Jdot*v correction from result vector for equality constraints
void mj_Jdotv(const mjModel* m, mjData* d, mjtNum* result) {
  int nv = m->nv, ne = d->ne;

  // nothing to do
  if (!ne || !nv) {
    return;
  }

  int issparse = mj_isSparse(m);

  mj_markStack(d);

  // allocate scratch for jacDot matrices (translational and rotational)
  int* chain = issparse ? mjSTACKALLOC(d, nv, int) : NULL;
  mjtNum* jacdot1 = NULL;
  mjtNum* jacdot2 = NULL;
  mjtNum* jacrdot1 = NULL;
  mjtNum* jacrdot2 = NULL;

  // iterate over equality constraint efc rows
  int row = 0;
  while (row < ne) {
    int eq_id = d->efc_id[row];
    mjtEq type = (mjtEq) m->eq_type[eq_id];

    // connect or weld: compute Jdot*v for translational part
    if (type == mjEQ_CONNECT || type == mjEQ_WELD) {
      const mjtNum* data = m->eq_data + mjNEQDATA*eq_id;

      // allocate translational scratch on first connect or weld
      if (!jacdot1) {
        jacdot1 = mjSTACKALLOC(d, 3*nv, mjtNum);
        jacdot2 = mjSTACKALLOC(d, 3*nv, mjtNum);
      }

      // allocate rotational scratch on first weld
      if (type == mjEQ_WELD && !jacrdot1) {
        jacrdot1 = mjSTACKALLOC(d, 3*nv, mjtNum);
        jacrdot2 = mjSTACKALLOC(d, 3*nv, mjtNum);
      }

      // compute global anchor points and body ids
      int obj1 = m->eq_obj1id[eq_id];
      int obj2 = m->eq_obj2id[eq_id];
      mjtNum pos1[3], pos2[3];
      int body1, body2;
      equalityAnchors(m, d, eq_id, pos1, pos2, &body1, &body2);

      // compute jacDot*v for each body point
      mjtNum jdv1[3], jdv2[3];
      mjtNum jrdv1[3] = {0}, jrdv2[3] = {0};
      if (issparse) {
        // get merged chain for the two bodies
        int NV = mj_mergeChain(m, chain, body1, body2, /*flg_skipcommon=*/0);

        if (NV) {
          // sparse: translational and rotational
          mjtNum* jacr1 = (type == mjEQ_WELD) ? jacrdot1 : NULL;
          mjtNum* jacr2 = (type == mjEQ_WELD) ? jacrdot2 : NULL;
          mj_jacDotSparse(m, d, jacdot1, jacr1, pos1, body1, NV, chain, /*flg_skipcommon=*/0);
          mj_jacDotSparse(m, d, jacdot2, jacr2, pos2, body2, NV, chain, /*flg_skipcommon=*/0);

          // translational jdv = jacDot * qvel
          mju_dotSparseX3(jdv1, jdv1+1, jdv1+2, jacdot1, jacdot1+NV, jacdot1+2*NV,
                          d->qvel, NV, chain);
          mju_dotSparseX3(jdv2, jdv2+1, jdv2+2, jacdot2, jacdot2+NV, jacdot2+2*NV,
                          d->qvel, NV, chain);

          // rotational jdv for welds
          if (type == mjEQ_WELD) {
            mju_dotSparseX3(jrdv1, jrdv1+1, jrdv1+2, jacrdot1, jacrdot1+NV, jacrdot1+2*NV,
                            d->qvel, NV, chain);
            mju_dotSparseX3(jrdv2, jrdv2+1, jrdv2+2, jacrdot2, jacrdot2+NV, jacrdot2+2*NV,
                            d->qvel, NV, chain);
          }
        } else {
          mju_zero3(jdv1);
          mju_zero3(jdv2);
        }
      } else {
        // dense: translational and rotational
        mjtNum* jacr1 = (type == mjEQ_WELD) ? jacrdot1 : NULL;
        mjtNum* jacr2 = (type == mjEQ_WELD) ? jacrdot2 : NULL;
        mj_jacDot(m, d, jacdot1, jacr1, pos1, body1);
        mj_jacDot(m, d, jacdot2, jacr2, pos2, body2);

        // translational jdv = jacDot * qvel
        mju_mulMatVec(jdv1, jacdot1, d->qvel, 3, nv);
        mju_mulMatVec(jdv2, jacdot2, d->qvel, 3, nv);

        // rotational jdv for welds
        if (type == mjEQ_WELD) {
          mju_mulMatVec(jrdv1, jacrdot1, d->qvel, 3, nv);
          mju_mulMatVec(jrdv2, jacrdot2, d->qvel, 3, nv);
        }
      }

      // subtract translational Jdot*v
      result[row+0] -= jdv1[0] - jdv2[0];
      result[row+1] -= jdv1[1] - jdv2[1];
      result[row+2] -= jdv1[2] - jdv2[2];

      // advance past translational rows
      row += 3;

      // weld: compute rotational Jdot*v
      if (type == mjEQ_WELD) {
        mjtNum torquescale = data[10];

        // get body quaternions and relpose, following mj_instantiateEquality
        int is_body = (m->eq_objtype[eq_id] == mjOBJ_BODY);
        mjtNum q0r[4], qsite1[4], negq1[4];  // q0*relpose for bodies, site0 quat for sites
        const mjtNum* q0 = d->xquat + 4*body1;
        const mjtNum* q1 = d->xquat + 4*body2;
        if (is_body) {
          mju_mulQuat(q0r, q0, data+6);
        } else {
          mju_mulQuat(q0r, q0, m->site_quat+4*obj1);
          mju_mulQuat(qsite1, q1, m->site_quat+4*obj2);
          q0 = q0r;
          q1 = qsite1;
        }
        mju_negQuat(negq1, q1);

        // angular velocities from cvel (first 3 components are angular)
        const mjtNum* omega1 = d->cvel+6*body1;
        const mjtNum* omega2 = d->cvel+6*body2;

        // relative angular velocity: domega = omega1 - omega2
        mjtNum domega[3];
        mju_sub3(domega, omega1, omega2);

        // quaternion derivatives: qdot = 0.5 * q * (0, omega)
        mjtNum qdot0[4], qdot0r[4];  // d/dt(q0 * relpose) = qdot0 * relpose
        mju_derivQuat(qdot0, q0, omega1);
        if (is_body) {
          mju_mulQuat(qdot0r, qdot0, data+6);
        } else {
          mju_copy4(qdot0r, qdot0);
        }

        // neg(qdot1): d/dt(neg(q1)) = neg(qdot1)
        mjtNum qdot1[4], negqdot1[4];
        mju_derivQuat(qdot1, q1, omega2);
        mju_negQuat(negqdot1, qdot1);

        // Jdot_rot * v differentiates: 0.5 * neg(q1) * (J0-J1)*v * q0*relpose
        // three terms from product rule:

        // djrdv = Jrdot0*v - Jrdot1*v (rotational jacDot difference * v)
        mjtNum djrdv[3];
        mju_sub3(djrdv, jrdv1, jrdv2);

        // term1: neg(qdot1) * domega * q0r
        mjtNum t1a[4], t1[4];
        mju_mulQuatAxis(t1a, negqdot1, domega);
        mju_mulQuat(t1, t1a, q0r);

        // term2: neg(q1) * djrdv * q0r
        mjtNum t2a[4], t2[4];
        mju_mulQuatAxis(t2a, negq1, djrdv);
        mju_mulQuat(t2, t2a, q0r);

        // term3: neg(q1) * domega * qdot0r
        mjtNum t3a[4], t3[4];
        mju_mulQuatAxis(t3a, negq1, domega);
        mju_mulQuat(t3, t3a, qdot0r);

        // combine: 0.5 * (term1 + term2 + term3), take vector part, scale
        result[row+0] -= (t1[1] + t2[1] + t3[1]) * torquescale/2;
        result[row+1] -= (t1[2] + t2[2] + t3[2]) * torquescale/2;
        result[row+2] -= (t1[3] + t2[3] + t3[3]) * torquescale/2;

        row += 3;
      }
    }

    // other types: advance past all rows with this efc_id
    else {
      while (row < ne && d->efc_id[row] == eq_id) {
        row++;
      }
    }
  }

  mj_freeStack(d);
}


// return constraint row count (size or 0), handling dense and dof-less cases
static inline int addConstraintCount(const mjModel* m, int size, int NV) {
  // over count for dense allocation
  if (!mj_isSparse(m)) {
    return m->nv ? size : 0;
  }
  return mjMAX(0, NV) ? size : 0;
}


// instantiate capstan friction rows for one spatial tendon
static mjNOINLINE int instantiateCapstanTendon(const mjModel* m, mjData* d, int i, int count_only,
                                               int* nnz, int issparse, mjtNum* jac) {
  int capadr = m->tendon_capadr[i];
  int capnum = m->tendon_capnum[i];
  int slipadr = m->tendon_slipadr[i];
  int ten_nnz = m->ten_J_rownnz[i];
  if (!ten_nnz) {
    return 0;
  }
  int has_slip = 0;
  for (int b=0; b < capnum; b++) {
    if (d->cap_beta[capadr+b] > 0 &&
        !mju_isZero(d->ten_Jslip + slipadr + b*ten_nnz, ten_nnz)) {
      has_slip = 1;
      break;
    }
  }
  if (!has_slip) {
    return 0;
  }
  int nf = 0;
  int nv = m->nv;
  const int* colind = m->ten_J_colind + m->ten_J_rowadr[i];
  for (int b=0; b < capnum; b++) {
    int c = capadr + b;
    if (!(d->cap_beta[c] > 0)) {
      continue;
    }
    const mjtNum* Jslip = d->ten_Jslip + slipadr + b*ten_nnz;
    if (count_only) {
      nf += addConstraintCount(m, 1, ten_nnz);
      if (nnz) *nnz += ten_nnz;
    } else {
      int efcadr = d->nefc;
      if (issparse) {
        mj_addConstraint(m, d, Jslip, 0, 0, 0,
                         1, mjCNSTR_FRICTION_CAPSTAN, c, ten_nnz, colind);
      } else {
        mju_zero(jac, nv);
        for (int k=0; k < ten_nnz; k++) {
          jac[colind[k]] = Jslip[k];
        }
        mj_addConstraint(m, d, jac, 0, 0, 0,
                         1, mjCNSTR_FRICTION_CAPSTAN, c, 0, NULL);
      }
      if (d->nefc > efcadr) {
        recordTendonEfcAdr(d, i, efcadr);
      }
    }
  }
  return nf;
}


// frictional DOFs and tendons
// count_only: count constraints and Jacobian nonzeros without instantiating
static int mj_instantiateFriction(const mjModel* m, mjData* d, int count_only, int* nnz) {
  int nv = m->nv, issparse = mj_isSparse(m);
  int nf = 0;
  mjtNum* jac = NULL;

  // disabled: return
  if (mjDISABLED(mjDSBL_FRICTIONLOSS)) {
    return 0;
  }

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  if (!count_only) {
    mj_markStack(d);

    // allocate Jacobian
    jac = mjSTACKALLOC(d, nv, mjtNum);
  }

  // find frictional DOFs
  for (int i=0; i < nv; i++) {
    // no friction loss and no load-dependent actuator efficiency: skip
    if (!m->dof_frictionloss[i] &&
        !(m->flg_efficiency && mj_actuatorHasEfficiency(m, mjOBJ_JOINT, m->dof_jntid[i]))) {
      continue;
    }

    // sleeping tree: skip
    if (sleep_filter && mj_dofSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    if (count_only) {
      nf += addConstraintCount(m, 1, 1);
      if (nnz) *nnz += 1;
    } else {
      // prepare Jacobian: sparse or dense
      if (issparse) {
        jac[0] = 1;
      } else {
        mju_zero(jac, nv);
        jac[i] = 1;
      }

      // add constraint
      mj_addConstraint(m, d, jac, 0, 0, m->dof_frictionloss[i],
                        1, mjCNSTR_FRICTION_DOF, i,
                        issparse ? 1 : 0,
                        issparse ? &i : NULL);
    }
  }

  // find frictional tendons
  for (int i=0; i < m->ntendon; i++) {
    if (m->tendon_frictionloss[i] > 0 ||
        (m->flg_efficiency && mj_actuatorHasEfficiency(m, mjOBJ_TENDON, i))) {
      // sleeping tendon: skip
      if (sleep_filter && mj_tendonSleepState(m, d, i) == mjS_ASLEEP) {
        continue;
      }

      if (count_only) {
        nf += addConstraintCount(m, 1, m->ten_J_rownnz[i]);
        if (nnz) *nnz += m->ten_J_rownnz[i];
      } else {
        int efcadr = d->nefc;
        // add constraint
        if (issparse) {
          mj_addConstraint(m, d, d->ten_J + m->ten_J_rowadr[i],
                           0, 0, m->tendon_frictionloss[i],
                           1, mjCNSTR_FRICTION_TENDON, i,
                           m->ten_J_rownnz[i],
                           m->ten_J_colind+m->ten_J_rowadr[i]);
        } else {
          mju_sparse2dense(jac, d->ten_J, 1, nv, m->ten_J_rownnz+i,
                           m->ten_J_rowadr+i, m->ten_J_colind);
          mj_addConstraint(m, d, jac, 0, 0, m->tendon_frictionloss[i],
                           1, mjCNSTR_FRICTION_TENDON, i, 0, NULL);
        }
        // set tendon_efcadr
        if (d->nefc > efcadr) {
          recordTendonEfcAdr(d, i, efcadr);
        }
      }
    }
  }

  // find capstan tendons
  if (m->ncap > 0) {
    for (int i=0; i < m->ntendon; i++) {
      if (m->tendon_capnum[i] > 0) {
        if (sleep_filter && mj_tendonSleepState(m, d, i) == mjS_ASLEEP) {
          continue;
        }
        nf += instantiateCapstanTendon(m, d, i, count_only, nnz, issparse, jac);
      }
    }
  }

  if (!count_only) {
    mj_freeStack(d);
  }

  return nf;
}


// joint and tendon limits
// count_only: count constraints and Jacobian nonzeros without instantiating
static int mj_instantiateLimit(const mjModel* m, mjData* d, int count_only, int* nnz) {
  int nv = m->nv, issparse = mj_isSparse(m);
  int nl = 0;
  mjtNum margin, value, dist, angleAxis[3];
  mjtNum* jac = NULL;

  // disabled: return
  if (mjDISABLED(mjDSBL_LIMIT)) {
    return 0;
  }

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  if (!count_only) {
    mj_markStack(d);

    // allocate Jacobian
    jac = mjSTACKALLOC(d, nv, mjtNum);
  }

  // find joint limits
  for (int i=0; i < m->njnt; i++) {
    // no limit: skip
    if (!m->jnt_limited[i]) {
      continue;
    }

    // sleeping tree: skip
    if (sleep_filter && mj_jointSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    // get margin
    margin = m->jnt_margin[i];

    // HINGE or SLIDE joint
    if (m->jnt_type[i] == mjJNT_SLIDE || m->jnt_type[i] == mjJNT_HINGE) {
      // get joint value
      value = d->qpos[m->jnt_qposadr[i]];

      // process lower and upper limits
      for (int side=-1; side <= 1; side+=2) {
        // compute distance (negative: penetration)
        dist = side * (m->jnt_range[2*i+(side+1)/2] - value);

        // detect joint limit
        if (dist < margin) {
          if (count_only) {
            nl += addConstraintCount(m, 1, 1);
            if (nnz) *nnz += 1;
          } else {
            // prepare Jacobian: sparse or dense
            if (issparse) {
              jac[0] = -(mjtNum)side;
            } else {
              mju_zero(jac, nv);
              jac[m->jnt_dofadr[i]] = -(mjtNum)side;
            }

            // add constraint
            mj_addConstraint(m, d, jac, &dist, &margin, 0,
                             1, mjCNSTR_LIMIT_JOINT, i,
                             issparse ? 1 : 0,
                             issparse ? m->jnt_dofadr+i : NULL);
          }
        }
      }
    }

    // BALL joint
    else if (m->jnt_type[i] == mjJNT_BALL) {
      // convert joint quaternion to axis-angle
      int adr = m->jnt_qposadr[i];
      mjtNum quat[4] = {d->qpos[adr], d->qpos[adr+1], d->qpos[adr+2], d->qpos[adr+3]};
      mju_normalize4(quat);
      mju_quat2Vel(angleAxis, quat, 1);

      // get rotation angle, normalize
      value = mju_normalize3(angleAxis);

      // compute distance, using max of range (negative: penetration)
      dist = mju_max(m->jnt_range[2*i], m->jnt_range[2*i+1]) - value;

      // detect joint limit
      if (dist < margin) {
        if (count_only) {
          nl += addConstraintCount(m, 1, 3);
          if (nnz) *nnz += 3;
        }

        // sparse
        else if (issparse) {
          // prepare dof index array
          int chain[3] = {
            m->jnt_dofadr[i] + 0,
            m->jnt_dofadr[i] + 1,
            m->jnt_dofadr[i] + 2
          };

          // prepare Jacobian
          mju_scl3(jac, angleAxis, -1);

          // add constraint
          mj_addConstraint(m, d, jac, &dist, &margin, 0,
                           1, mjCNSTR_LIMIT_JOINT, i, 3, chain);
        }

        // dense
        else {
          // prepare Jacobian
          mju_zero(jac, nv);
          mju_scl3(jac + m->jnt_dofadr[i], angleAxis, -1);

          // add constraint
          mj_addConstraint(m, d, jac, &dist, &margin, 0,
                           1, mjCNSTR_LIMIT_JOINT, i, 0, 0);
        }
      }
    }
  }

  // find tendon limits
  for (int i=0; i < m->ntendon; i++) {
    if (!m->tendon_limited[i]) {
      continue;
    }

    // sleeping tendon: skip
    if (sleep_filter && mj_tendonSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    // get value = length, margin
    value = d->ten_length[i];
    margin = m->tendon_margin[i];

    // process lower and upper limits
    for (int side=-1; side <= 1; side+=2) {
      // compute distance (negative: penetration)
      dist = side * (m->tendon_range[2*i+(side+1)/2] - value);

      // detect tendon limit
      if (dist < margin) {
        if (count_only) {
          nl += addConstraintCount(m, 1, m->ten_J_rownnz[i]);
          if (nnz) *nnz += m->ten_J_rownnz[i];
        } else {
          // prepare Jacobian
          int efcadr = d->nefc;
          if (issparse) {
            mju_scl(jac, d->ten_J+m->ten_J_rowadr[i], -side, m->ten_J_rownnz[i]);
            mj_addConstraint(m, d, jac, &dist, &margin, 0,
                             1, mjCNSTR_LIMIT_TENDON, i,
                             m->ten_J_rownnz[i],
                             m->ten_J_colind+m->ten_J_rowadr[i]);
          } else {
            mju_sparse2dense(jac, d->ten_J, 1, nv, m->ten_J_rownnz+i,
                             m->ten_J_rowadr+i, m->ten_J_colind);
            mju_scl(jac, jac, -side, nv);
            mj_addConstraint(m, d, jac, &dist, &margin, 0,
                             1, mjCNSTR_LIMIT_TENDON, i, 0, NULL);
          }
          // set tendon_efcadr
          if (d->nefc > efcadr) {
            recordTendonEfcAdr(d, i, efcadr);
          }
        }
      }
    }
  }

  if (!count_only) {
    mj_freeStack(d);
  }

  return nl;
}


// return 1 if all bodies are welded together or have no dofs, 0 otherwise
static int noDofs(const mjModel* m, const int* body, int n) {
  int wid0 = m->body_treeid[body[0]] >= 0 ? m->body_weldid[body[0]] : 0;
  for (int i=1; i < n; i++) {
    int wid = m->body_treeid[body[i]] >= 0 ? m->body_weldid[body[i]] : 0;
    if (wid != wid0) {
      return 0;
    }
  }
  return 1;
}


// return 1 if flex f can have negative node weights (higher-order or shrink-wrapped shell cage)
static inline int flexHasSignedWeights(const mjModel* m, int f) {
  return f >= 0 && (m->flex_interp[f] >= 2 || m->flex_interp[f] < 0);
}


// return 1 and populate bid[2] if contact has a single non-interpolated, non-twist body per side
static inline int contactSingleBody(const mjModel* m, const mjContact* con, int bid[2]) {
  for (int side=0; side < 2; side++) {
    if (con->geom[side] >= 0) {
      bid[side] = m->geom_bodyid[con->geom[side]];
    } else if (con->vert[side] >= 0 && m->flex_interp[con->flex[side]] == 0 &&
               !mj_rodHasTwist(m, con->flex[side])) {
      bid[side] = m->flex_vertbodyid[m->flex_vertadr[con->flex[side]] + con->vert[side]];
    } else {
      return 0;
    }
  }
  return 1;
}


static inline int contactPairNnz(const mjModel* m, int b1, int b2);
static int jacSumCount(const mjModel* m, mjData* d, int* chain, int n, const int* body);


// compute contact Jacobian (or count NV only when jacdifp == NULL) from precomputed bodies/weights
// (negative weights for side 0, positive for side 1)
int mj_contactJacobianBodies(const mjModel* m, mjData* d, const mjContact* con, int dim,
                             int nb, const int* bid, const mjtNum* bweight,
                             mjtNum* jacdifp, mjtNum* jacdifr, int* chain) {
  // no relative dofs: return 0
  if (!nb || noDofs(m, bid, nb)) {
    return 0;
  }
  if (!jacdifp) {
    return mj_isSparse(m) ? jacSumCount(m, d, chain, nb, bid) : m->nv;
  }

  // combine weighted Jacobians
  int rot = (dim > 3 && jacdifr);
  int NV = mj_jacSum(m, d, chain, nb, bid, bweight, con->pos, jacdifp, jacdifr, rot);
  if (NV > 0) {
    for (int side = 0; side < 2; side++) {
      if (con->flex[side] >= 0 && mj_rodHasTwist(m, con->flex[side])) {
        mj_rodContactJac(m, d, con, side, NV, mj_isSparse(m) ? chain : NULL,
                         jacdifp, rot ? jacdifr : NULL);
      }
    }
  }
  return NV;
}


// compute Jacobian for contact (or count NV only when jacdifp == NULL), return number of DOFs
int mj_contactJacobian(const mjModel* m, mjData* d, const mjContact* con, int dim,
                       mjtNum* jacdifp, mjtNum* jacdifr,
                       mjtNum* jac1p, mjtNum* jac2p,
                       mjtNum* jac1r, mjtNum* jac2r, int* chain) {
  // special case: single body on each side
  int body[2];
  if (contactSingleBody(m, con, body)) {
    // no relative dofs: return 0
    if (noDofs(m, body, 2)) {
      return 0;
    }
    if (!jacdifp) {
      return mj_isSparse(m) ? contactPairNnz(m, body[0], body[1]) : m->nv;
    }

    // compute Jacobian differences, skipping common DOFs
    if (dim > 3 && jacdifr && jac1r && jac2r) {
      return mj_jacDifPair(m, d, chain, body[0], body[1], con->pos, con->pos,
                           jac1p, jac2p, jacdifp, jac1r, jac2r, jacdifr, mj_isSparse(m), 1);
    } else {
      return mj_jacDifPair(m, d, chain, body[0], body[1], con->pos, con->pos,
                           jac1p, jac2p, jacdifp, NULL, NULL, NULL, mj_isSparse(m), 1);
    }
  }

  // general case: flex elements involved
  else {
    // get bodies and weights, negative sign for first side of contact
    int bid[2*mjMAXFLEXINTERPW];
    mjtNum bweight[2*mjMAXFLEXINTERPW];
    int nb = mj_contactBodyWeight(m, d, con, 0, bid, jacdifp ? bweight : NULL);
    if (jacdifp) {
      mju_scl(bweight, bweight, -1, nb);
    }
    nb += mj_contactBodyWeight(m, d, con, 1, bid+nb, jacdifp ? bweight+nb : NULL);
    return mj_contactJacobianBodies(m, d, con, dim, nb, bid, jacdifp ? bweight : NULL,
                                    jacdifp, jacdifr, chain);
  }
}


// return row count and constraint type for a contact with given dim and cone
static inline int contactRowInfo(int* type, int dim, int ispyramid) {
  if (dim == 1) {
    *type = mjCNSTR_CONTACT_FRICTIONLESS;
    return 1;
  } else if (ispyramid) {
    *type = mjCNSTR_CONTACT_PYRAMIDAL;
    return 2*(dim - 1);
  } else {
    *type = mjCNSTR_CONTACT_ELLIPTIC;
    return dim;
  }
}


// return last DOF index of body's weld body, or -1 if static
static inline int bodyLastDof(const mjModel* m, int body) {
  int b = m->body_weldid[body];
  return m->body_dofnum[b] ? m->body_dofadr[b] + m->body_dofnum[b] - 1 : -1;
}


// count nonzeros in one body's sparse ancestor DOF chain
static inline int contactSideNnz(const mjModel* m, int body) {
  // simple or world/static body: contiguous own DOFs only
  if (m->body_simple[body]) {
    return m->body_dofnum[body];
  }

  // walk ancestor DOFs to root
  const int* dof_parentid = m->dof_parentid;
  int da = bodyLastDof(m, body);
  int n = 0;
  while (da >= 0) {
    da = dof_parentid[da];
    n++;
  }
  return n;
}


// count nonzeros between two same-tree DOFs down to their LCA (outlined off cross-tree path)
static mjNOINLINE int sameTreeNnz(const int* dof_parentid, int da1, int da2) {
  int NV = 0;
  while (da1 != da2) {
    if (da2 > da1) {
      da2 = dof_parentid[da2];
    } else {
      da1 = dof_parentid[da1];
    }
    NV++;
  }
  return NV;
}


// count nonzeros in the sparse DOF chain of a single-body-per-side contact
static inline int contactPairNnz(const mjModel* m, int b1, int b2) {
  // different kinematic trees (or one static side): chains are disjoint
  if (m->body_treeid[b1] != m->body_treeid[b2]) {
    return contactSideNnz(m, b1) + contactSideNnz(m, b2);
  }

  // same tree: walk ancestor chains until they meet at the lowest common ancestor
  return sameTreeNnz(m->dof_parentid, bodyLastDof(m, b1), bodyLastDof(m, b2));
}


// shared context for per-contact Jacobian helpers
typedef struct {
  const mjModel* m;
  const mjData* d;
  const mjContact* con;
  int ispyramid;
} mjContactCtx;


// lazily allocated stack scratch buffers for flex/multi-body contacts
typedef struct {
  mjtNum* jac;
  mjtNum* jacdifp;
  mjtNum* jacdifr;
  int* chain;
} mjContactScratch;


// populate contact constraint metadata rows starting at nefc
static inline void setContactMeta(mjData* d, const mjContact* con, int conid,
                                  int nefc, int nrows, int type) {
  // set pos and margin
  if (type == mjCNSTR_CONTACT_ELLIPTIC) {
    d->efc_pos[nefc] = con->dist;
    d->efc_margin[nefc] = con->includemargin;
    for (int r=1; r < nrows; r++) {
      d->efc_pos[nefc+r] = 0;
      d->efc_margin[nefc+r] = 0;
    }
  } else {
    for (int r=0; r < nrows; r++) {
      d->efc_pos[nefc+r] = con->dist;
      d->efc_margin[nefc+r] = con->includemargin;
    }
  }

  // set frictionloss, type and id
  for (int r=0; r < nrows; r++) {
    d->efc_frictionloss[nefc+r] = 0;
    d->efc_type[nefc+r] = type;
    d->efc_id[nefc+r] = conid;
  }
}


// negate 3x3 contact frame
static inline void negFrame(mjtNum Fneg[9], const mjtNum F[9]) {
  for (int k=0; k < 9; k++) {
    Fneg[k] = -F[k];
  }
}


// compute one DOF's translational contact Jacobian column: jp = cdof[3..5] + cross(cdof[0..2], off)
static inline void computeContactDof(mjtNum jp[3], const mjtNum* cdof, const mjtNum offset[3]) {
  mjtNum tmp[3];
  mji_cross(tmp, cdof, offset);
  mju_add3(jp, cdof+3, tmp);
}


// write rotated dim=3 contact Jacobian column into row-strided J at column col, return normal j[0]
static inline mjtNum writeContactDof3(mjtNum* restrict J, int stride, int col,
                                      const mjtNum F[9], const mjtNum friction[5],
                                      int ispyramid, const mjtNum jp[3]) {
  mjtNum j[3];
  mji_mulMatVec3(j, F, jp);

  // pyramidal friction cone
  if (ispyramid) {
    mjtNum mu0 = friction[0], mu1 = friction[1];
    J[0*stride+col] = j[0] + j[1]*mu0;
    J[1*stride+col] = j[0] + j[1]*(-mu0);
    J[2*stride+col] = j[0] + j[2]*mu1;
    J[3*stride+col] = j[0] + j[2]*(-mu1);
  }

  // elliptic friction cone
  else {
    J[0*stride+col] = j[0];
    J[1*stride+col] = j[1];
    J[2*stride+col] = j[2];
  }
  return j[0];
}


// write rotational contact Jacobian rows (dim > 3) for one DOF at column col
static inline void writeContactDofRot(mjtNum* restrict J, int stride, int col,
                                      const mjtNum F[9], const mjContact* con, int ispyramid,
                                      mjtNum j0, const mjtNum jr[3]) {
  int dim = mjMIN(con->dim, 6);

  // pyramidal friction cone
  if (ispyramid) {
    for (int k=3; k < dim; k++) {
      mjtNum jk = mju_dot3(F + 3*(k-3), jr);
      mjtNum muk = con->friction[k-1];
      J[(2*k-2)*stride+col] = j0 + jk*muk;
      J[(2*k-1)*stride+col] = j0 + jk*(-muk);
    }
  }

  // elliptic friction cone
  else {
    for (int r=3; r < dim; r++) {
      J[r*stride+col] = mju_dot3(F + 3*(r-3), jr);
    }
  }
}


// rotate one DOF of a contact Jacobian into signed frame F and write rows at column col
static inline void writeContactDof(mjtNum* restrict J, int stride, int col,
                                   const mjtNum F[9], const mjContact* con, int ispyramid,
                                   const mjtNum jp[3], const mjtNum jr[3]) {
  int dim = con->dim;

  // rotate into contact frame and write directly into d->efc_J
  if (dim == 1) {
    J[col] = mju_dot3(F, jp);
  } else {
    mjtNum j0 = writeContactDof3(J, stride, col, F, con->friction, ispyramid, jp);

    // torsional and rolling rows
    if (dim > 3) {
      writeContactDofRot(J, stride, col, F, con, ispyramid, j0, jr);
    }
  }
}


// rotate 3xNV Jacobian rows by the first nr (1..3) rows of 3x3 frame F: res = F[0:nr,:] * src
static inline void rotateJac3(mjtNum* restrict res, const mjtNum F[9],
                              const mjtNum* restrict src, int nr, int NV) {
  const mjtNum* s0 = src;
  const mjtNum* s1 = src + NV;
  const mjtNum* s2 = src + 2*NV;

  // 3-row fast path: read src once for all three frame rows
  if (nr == 3) {
    mjtNum* r0 = res;
    mjtNum* r1 = res + NV;
    mjtNum* r2 = res + 2*NV;
    int c = 0;

    // 4-wide SIMD: r_i[c..c+3] = F[3*i+0]*s0 + F[3*i+1]*s1 + F[3*i+2]*s2
    for (; c+4 <= NV; c += 4) {
      mjtNum4 v0 = v4_load(s0+c), v1 = v4_load(s1+c), v2 = v4_load(s2+c);
      v4_store(r0+c, v4_lincomb3(v0, v1, v2, F[0], F[1], F[2]));
      v4_store(r1+c, v4_lincomb3(v0, v1, v2, F[3], F[4], F[5]));
      v4_store(r2+c, v4_lincomb3(v0, v1, v2, F[6], F[7], F[8]));
    }

    // scalar tail
    for (; c < NV; c++) {
      mjtNum v0 = s0[c], v1 = s1[c], v2 = s2[c];
      r0[c] = F[0]*v0 + F[1]*v1 + F[2]*v2;
      r1[c] = F[3]*v0 + F[4]*v1 + F[5]*v2;
      r2[c] = F[6]*v0 + F[7]*v1 + F[8]*v2;
    }
  }

  // 1- or 2-row path (dim == 1 or rotational rows for dim == 4)
  else {
    for (int r=0; r < nr; r++) {
      mjtNum* rr = res + r*NV;
      mjtNum f0 = F[3*r+0], f1 = F[3*r+1], f2 = F[3*r+2];
      int c = 0;

      // 4-wide SIMD: rr[c..c+3] = f0*s0 + f1*s1 + f2*s2
      for (; c+4 <= NV; c += 4) {
        mjtNum4 v0 = v4_load(s0+c), v1 = v4_load(s1+c), v2 = v4_load(s2+c);
        v4_store(rr+c, v4_lincomb3(v0, v1, v2, f0, f1, f2));
      }

      // scalar tail
      for (; c < NV; c++) {
        rr[c] = f0*s0[c] + f1*s1[c] + f2*s2[c];
      }
    }
  }
}


// general (flex/multi-body) contact instantiation (outlined off rigid fast path)
static mjNOINLINE void instantiateContactGeneral(const mjModel* m, mjData* d, mjContact* con,
                                                 int conid, int issparse, int ispyramid,
                                                 mjContactScratch* scratch, mjtNum* con_diag) {
  int dim = con->dim, nv = m->nv;
  mjtNum cpos[6], cmargin[6];

  // lazily allocate stack scratch once for the contact loop (caller marks/frees stack)
  if (!scratch->jac) {
    scratch->jac = mjSTACKALLOC(d, 6*nv, mjtNum);
    scratch->jacdifp = mjSTACKALLOC(d, 3*nv, mjtNum);
    scratch->jacdifr = mjSTACKALLOC(d, 3*nv, mjtNum);
    scratch->chain = issparse ? mjSTACKALLOC(d, nv, int) : NULL;
  }

  mjtNum* jac = scratch->jac;
  mjtNum* jacdifp = scratch->jacdifp;
  mjtNum* jacdifr = scratch->jacdifr;
  int* chain = scratch->chain;

  // get bodies and weights once; optionally save (tran, rot) for mj_diagApprox
  int bid[2*mjMAXFLEXINTERPW];
  mjtNum bweight[2*mjMAXFLEXINTERPW];
  int nb0 = mj_contactBodyWeight(m, d, con, 0, bid, bweight);
  int nb1 = mj_contactBodyWeight(m, d, con, 1, bid+nb0, bweight+nb0);
  int nb = nb0 + nb1;
  if (con_diag) {
    // higher-order (flex_interp >= 2) and shell-cage (flex_interp < 0) flexes have negative shape
    // weights; use w^2 on those sides so pinned nodes cannot cancel tran/rot near 0 and blow up D
    int sq0 = flexHasSignedWeights(m, con->flex[0]);
    int sq1 = flexHasSignedWeights(m, con->flex[1]);
    mjtNum tran = 0, rot = 0;
    for (int k=0; k < nb; k++) {
      mjtNum w = bweight[k];
      mjtNum wk = (k < nb0 ? sq0 : sq1) ? w*w : w;
      tran += m->body_invweight0[2*bid[k]] * wk;
      rot += m->body_invweight0[2*bid[k]+1] * wk;
    }
    // redirected flex_interp == 1 sliver vertices extrapolate into [-0.02, 1.02]^3 (and
    // barycentric weights can round slightly negative), so keep the squared fallback for <= 0
    if (tran <= 0 || rot < 0) {
      mjtNum t2 = 0, r2 = 0;
      for (int k=0; k < nb; k++) {
        mjtNum ww = bweight[k] * bweight[k];
        t2 += m->body_invweight0[2*bid[k]] * ww;
        r2 += m->body_invweight0[2*bid[k]+1] * ww;
      }
      if (tran <= 0) tran = t2;
      if (rot < 0) rot = r2;
    }
    con_diag[2*conid] = tran;
    con_diag[2*conid+1] = rot;
  }
  mju_scl(bweight, bweight, -1, nb0);
  int NV = mj_contactJacobianBodies(m, d, con, dim, nb, bid, bweight,
                                    jacdifp, jacdifr, chain);

  // skip contact if no DOFs affected
  if (NV == 0) {
    con->efc_address = -1;
    con->exclude = 3;
    return;
  }

  // rotate Jacobian differences to contact frame
  rotateJac3(jac, con->frame, jacdifp, dim > 1 ? 3 : 1, NV);
  if (dim > 3) {
    rotateJac3(jac + 3*NV, con->frame, jacdifr, dim-3, NV);
  }

  // make frictionless contact
  if (dim == 1) {
    // add constraint
    mj_addConstraint(m, d, jac, &(con->dist), &(con->includemargin), 0,
                     1, mjCNSTR_CONTACT_FRICTIONLESS, conid,
                     issparse ? NV : 0,
                     issparse ? chain : NULL);
  }

  // make pyramidal friction cone
  else if (ispyramid) {
    // pos = dist
    cpos[0] = cpos[1] = con->dist;
    cmargin[0] = cmargin[1] = con->includemargin;

    // one pair per friction dimension
    for (int k=1; k < con->dim; k++) {
      // Jacobian for pair of opposing pyramid edges
      mju_addScl(jacdifp, jac, jac + k*NV, con->friction[k-1], NV);
      mju_addScl(jacdifp + NV, jac, jac + k*NV, -con->friction[k-1], NV);

      // add constraint
      mj_addConstraint(m, d, jacdifp, cpos, cmargin, 0,
                       2, mjCNSTR_CONTACT_PYRAMIDAL, conid,
                       issparse ? NV : 0,
                       issparse ? chain : NULL);
    }
  }

  // make elliptic friction cone
  else {
    // normal pos = dist, all others 0
    mju_zero(cpos, con->dim);
    mju_zero(cmargin, con->dim);
    cpos[0] = con->dist;
    cmargin[0] = con->includemargin;

    // add constraint
    mj_addConstraint(m, d, jac, cpos, cmargin, 0,
                     con->dim, mjCNSTR_CONTACT_ELLIPTIC, conid,
                     issparse ? NV : 0,
                     issparse ? chain : NULL);
  }
}


// dense single-body-per-side contact instantiation: fuse Jacobian walk, frame rotation, and cone
static void instantiateContactDense(const mjModel* m, mjData* d, const mjContact* con,
                                    int conid, const int bid[2], int ispyramid) {
  int nv = m->nv, dim = con->dim, nefc = d->nefc;
  int da1 = bodyLastDof(m, bid[0]);
  int da2 = bodyLastDof(m, bid[1]);

  mjtNum offset1[3], offset2[3];
  if (da1 >= 0) {
    mju_sub3(offset1, con->pos, d->subtree_com + 3*m->body_rootid[bid[0]]);
  }
  if (da2 >= 0) {
    mju_sub3(offset2, con->pos, d->subtree_com + 3*m->body_rootid[bid[1]]);
  }

  int type, nrows = contactRowInfo(&type, dim, ispyramid);

  // zero output rows once; only affected non-common ancestor DOFs are written
  mjtNum* J = d->efc_J + nefc*nv;
  mju_zero(J, nrows*nv);

  const mjtNum* F = con->frame;
  const int* dof_parentid = m->dof_parentid;
  const mjtNum* cdof_all = d->cdof;
  while (da1 >= 0 || da2 >= 0) {
    // common ancestor: body 1 and body 2 share subtree_com so jac2 - jac1 == 0
    if (da1 == da2) {
      break;
    }

    int dof;
    mjtNum jp[3], jr[3];
    if (da2 > da1) {
      dof = da2;
      da2 = dof_parentid[da2];
      const mjtNum* cdof = cdof_all + 6*dof;
      mjtNum tmp[3];
      mji_cross(tmp, cdof, offset2);
      mju_add3(jp, cdof + 3, tmp);
      if (dim > 3) {
        mju_copy3(jr, cdof);
      }
    } else {
      dof = da1;
      da1 = dof_parentid[da1];
      const mjtNum* cdof = cdof_all + 6*dof;
      mjtNum tmp[3];
      mji_cross(jp, cdof, offset1);
      mju_add3(tmp, cdof + 3, jp);
      mju_scl3(jp, tmp, -1);
      if (dim > 3) {
        mju_scl3(jr, cdof, -1);
      }
    }

    // rotate into contact frame and write directly into d->efc_J
    if (dim == 1) {
      J[dof] = mju_dot3(F, jp);
    } else {
      mjtNum j[3];
      mji_mulMatVec3(j, F, jp);
      if (ispyramid) {
        mjtNum mu0 = con->friction[0], mu1 = con->friction[1];
        J[0*nv + dof] = j[0] + j[1]*mu0;
        J[1*nv + dof] = j[0] + j[1]*(-mu0);
        J[2*nv + dof] = j[0] + j[2]*mu1;
        J[3*nv + dof] = j[0] + j[2]*(-mu1);
        if (dim > 3) {
          for (int k=3; k < dim; k++) {
            mjtNum jk = mju_dot3(F + 3*(k-3), jr);
            mjtNum muk = con->friction[k-1];
            J[(2*k-2)*nv + dof] = j[0] + jk*muk;
            J[(2*k-1)*nv + dof] = j[0] + jk*(-muk);
          }
        }
      } else {
        J[0*nv + dof] = j[0];
        J[1*nv + dof] = j[1];
        J[2*nv + dof] = j[2];
        if (dim > 3) {
          for (int r=3; r < dim; r++) {
            J[r*nv + dof] = mju_dot3(F + 3*(r-3), jr);
          }
        }
      }
    }
  }

  // set constraint metadata
  setContactMeta(d, con, conid, nefc, nrows, type);
  d->nefc = nefc + nrows;
}


// write one simple body's DOFs into shifted J and ind (outlined to keep slider loop small)
static mjNOINLINE void writeContactSimpleSide(mjtNum* restrict J, int* restrict ind, int NV,
                                              int body, const mjtNum F[9],
                                              const mjContactCtx* ctx) {
  const mjModel* m = ctx->m;
  const mjData* d = ctx->d;
  const mjContact* con = ctx->con;
  const mjtNum* cdof_all = d->cdof;
  int adr = m->body_dofadr[body];
  int n = m->body_dofnum[body];
  int dim = con->dim, ispyramid = ctx->ispyramid;

  // simple body has contiguous own DOFs
  for (int k=0; k < n; k++) {
    ind[k] = adr + k;
  }

  // simple slider body with dim > 1: angular cdof is zero, so jp = cdof[3..5] and jr = 0
  if (m->body_simple[body] == 2) {
    mjtNum jr[3] = {0, 0, 0};
    for (int k=0; k < n; k++) {
      writeContactDof(J, NV, k, F, con, ispyramid, cdof_all + 6*(adr+k) + 3, jr);
    }
    return;
  }

  // compute point-to-com offset
  mjtNum offset[3];
  mju_sub3(offset, con->pos, d->subtree_com + 3*m->body_rootid[body]);

  // freejoint body: first 3 DOFs have jp = I_3 and jr = 0, so F * jp = F
  int k0 = 0;
  if (m->body_jntnum[body] == 1 && m->jnt_type[m->body_jntadr[body]] == mjJNT_FREE) {
    k0 = 3;

    // frictionless contact
    if (dim == 1) {
      mju_copy3(J, F);
    }

    // pyramidal friction cone
    else if (ispyramid) {
      mjtNum mu0 = con->friction[0], mu1 = con->friction[1];
      for (int k=0; k < 3; k++) {
        mjtNum j0 = F[k], j1 = F[3+k], j2 = F[6+k];
        J[0*NV+k] = j0 + j1*mu0;
        J[1*NV+k] = j0 + j1*(-mu0);
        J[2*NV+k] = j0 + j2*mu1;
        J[3*NV+k] = j0 + j2*(-mu1);
        for (int r=3; r < dim; r++) {
          J[(2*r-2)*NV+k] = j0;
          J[(2*r-1)*NV+k] = j0;
        }
      }
    }

    // elliptic friction cone
    else {
      mju_copy3(J, F);
      mju_copy3(J + NV, F + 3);
      mju_copy3(J + 2*NV, F + 6);
      for (int r=3; r < dim; r++) {
        mju_zero3(J + r*NV);
      }
    }
  }

  // remaining simple-body DOFs (freejoint rotational 3..5, hinge, ball)
  if (dim == 3) {
    for (int k=k0; k < n; k++) {
      mjtNum jp[3];
      computeContactDof(jp, cdof_all + 6*(adr+k), offset);
      writeContactDof3(J, NV, k, F, con->friction, ispyramid, jp);
    }
  }

  // general dim path (dim == 1, 4, 6)
  else {
    for (int k=k0; k < n; k++) {
      const mjtNum* cdof = cdof_all + 6*(adr+k);
      mjtNum jp[3];
      computeContactDof(jp, cdof, offset);
      writeContactDof(J, NV, k, F, con, ispyramid, jp, cdof);
    }
  }
}


// write articulated ancestor chain into shifted J and ind (outlined off simple-body fast path)
static mjNOINLINE void writeContactChainSparse(mjtNum* restrict J, int* restrict ind, int NV,
                                               int n, int body, const mjtNum F[9],
                                               const mjContactCtx* ctx) {
  const mjModel* m = ctx->m;
  const mjData* d = ctx->d;
  const mjContact* con = ctx->con;
  const mjtNum* cdof_all = d->cdof;
  const int* dof_parentid = m->dof_parentid;
  int da = bodyLastDof(m, body);

  mjtNum offset[3];
  mju_sub3(offset, con->pos, d->subtree_com + 3*m->body_rootid[body]);

  // walk ancestor DOFs backwards into [0, n)
  for (int ci=n-1; ci >= 0; ci--) {
    int dof = da;
    da = dof_parentid[da];
    ind[ci] = dof;
    const mjtNum* cdof = cdof_all + 6*dof;
    mjtNum jp[3];
    computeContactDof(jp, cdof, offset);
    writeContactDof(J, NV, ci, F, con, ctx->ispyramid, jp, cdof);
  }
}


// write one sparse contact side into shifted J and ind
static inline void writeContactSideSparse(mjtNum* restrict J, int* restrict ind, int NV,
                                          int n, int body, const mjtNum F[9],
                                          const mjContactCtx* ctx) {
  const mjModel* m = ctx->m;

  // simple slider body with frictionless contact: direct dot product with slide axes
  if (m->body_simple[body] == 2 && ctx->con->dim == 1) {
    int adr = m->body_dofadr[body];
    const mjtNum* cdof_all = ctx->d->cdof;
    for (int k=0; k < n; k++) {
      ind[k] = adr + k;
      J[k] = mju_dot3(F, cdof_all + 6*(adr+k) + 3);
    }
    return;
  }

  // other simple bodies (freejoint, hinge, ball, frictional slider)
  if (m->body_simple[body]) {
    writeContactSimpleSide(J, ind, NV, body, F, ctx);
  }

  // articulated ancestor chain
  else {
    writeContactChainSparse(J, ind, NV, n, body, F, ctx);
  }
}


// merge two same-tree ancestor chains into J and ind (outlined off cross-tree fast path)
static mjNOINLINE int writeContactSameTreeSparse(mjtNum* restrict J, int* restrict ind,
                                                 const int bid[2], const mjContactCtx* ctx) {
  const mjModel* m = ctx->m;
  const mjData* d = ctx->d;
  const mjContact* con = ctx->con;
  int da1 = bodyLastDof(m, bid[0]);
  int da2 = bodyLastDof(m, bid[1]);
  const int* dof_parentid = m->dof_parentid;
  const mjtNum* cdof_all = d->cdof;

  // count nonzeros before writing directly into CSR rows
  int NV = sameTreeNnz(dof_parentid, da1, da2);
  if (!NV) {
    return 0;
  }

  mjtNum offset1[3], offset2[3], Fneg[9];
  mju_sub3(offset1, con->pos, d->subtree_com + 3*m->body_rootid[bid[0]]);
  mju_sub3(offset2, con->pos, d->subtree_com + 3*m->body_rootid[bid[1]]);
  negFrame(Fneg, con->frame);

  // merge descending chains backwards into [0, NV)
  int ci = NV - 1;
  while (da1 != da2) {
    int dof;
    const mjtNum* F;
    const mjtNum* offset;
    if (da2 > da1) {
      dof = da2;
      da2 = dof_parentid[da2];
      F = con->frame;
      offset = offset2;
    } else {
      dof = da1;
      da1 = dof_parentid[da1];
      F = Fneg;
      offset = offset1;
    }
    ind[ci] = dof;
    const mjtNum* cdof = cdof_all + 6*dof;
    mjtNum jp[3];
    computeContactDof(jp, cdof, offset);
    writeContactDof(J, NV, ci, F, con, ctx->ispyramid, jp, cdof);
    ci--;
  }
  return NV;
}


// copy first row's column indices across rows 1..nrows-1 (outlined for dim > 3)
static mjNOINLINE void copyContactColindMany(int* restrict ind, int NV, int nrows) {
  for (int r=1; r < nrows; r++) {
    mju_copyInt(ind + r*NV, ind, NV);
  }
}


// duplicate first row's column indices across rows 1..nrows-1 of a sparse contact block
static inline void copyContactColind(int* restrict ind, int NV, int nrows) {
  // single row: nothing to duplicate
  if (nrows == 1) {
    return;
  }

  // elliptic dim == 3 (3 rows)
  else if (nrows == 3) {
    int* restrict ind1 = ind + NV;
    int* restrict ind2 = ind + 2*NV;
    for (int k=0; k < NV; k++) {
      int c = ind[k];
      ind1[k] = c;
      ind2[k] = c;
    }
  }

  // pyramidal dim == 3 (4 rows)
  else if (nrows == 4) {
    int* restrict ind1 = ind + NV;
    int* restrict ind2 = ind + 2*NV;
    int* restrict ind3 = ind + 3*NV;
    for (int k=0; k < NV; k++) {
      int c = ind[k];
      ind1[k] = c;
      ind2[k] = c;
      ind3[k] = c;
    }
  }

  // higher-dim contacts (dim == 4, 6)
  else {
    copyContactColindMany(ind, NV, nrows);
  }
}


// sparse contact instantiation loop (outlined from instantiateContact)
static mjNOINLINE void instantiateContactSparse(const mjModel* m, mjData* d, int ispyramid,
                                                mjtNum* con_diag) {
  int ncon = d->ncon;
  int nefc = d->nefc;
  int adr0 = nefc ? d->efc_J_rowadr[nefc-1] + d->efc_J_rownnz[nefc-1] : 0;

  // zero jac sentinel only (avoids = {0} YMM stores on rigid path; rest set on first use)
  mjContactScratch scratch;
  scratch.jac = NULL;

  // find contacts to be included
  for (int i=0; i < ncon; i++) {
    mjContact* con = d->contact + i;
    if (con->exclude) {
      continue;
    }

    // flex or multi-body contact
    int bid[2];
    if (!contactSingleBody(m, con, bid)) {
      if (!scratch.jac) {
        mj_markStack(d);
      }
      d->nefc = nefc;
      con->efc_address = nefc;
      instantiateContactGeneral(m, d, con, i, /*issparse=*/1, ispyramid, &scratch, con_diag);
      nefc = d->nefc;
      adr0 = nefc ? d->efc_J_rowadr[nefc-1] + d->efc_J_rownnz[nefc-1] : 0;
      continue;
    }

    // skip contacts between welded or static bodies
    if (noDofs(m, bid, 2)) {
      con->efc_address = -1;
      con->exclude = 3;
      continue;
    }

    int type, nrows = contactRowInfo(&type, con->dim, ispyramid);
    mjtNum* J = d->efc_J + adr0;
    int* ind = d->efc_J_colind + adr0;
    int t1 = m->body_treeid[bid[0]];
    int t2 = m->body_treeid[bid[1]];
    mjContactCtx ctx = {m, d, con, ispyramid};
    int NV;

    // different trees (or static/world side): DOF intervals are disjoint and ordered by treeid
    if (t1 != t2) {
      int n1 = contactSideNnz(m, bid[0]);
      int n2 = contactSideNnz(m, bid[1]);
      NV = n1 + n2;

      // place lower-treeid side first so column indices stay ascending
      int s1 = t1 < t2 ? 0 : n2;
      int s2 = t2 < t1 ? 0 : n1;
      if (n1) {
        mjtNum Fneg[9];
        negFrame(Fneg, con->frame);
        writeContactSideSparse(J+s1, ind+s1, NV, n1, bid[0], Fneg, &ctx);
      }
      if (n2) {
        writeContactSideSparse(J+s2, ind+s2, NV, n2, bid[1], con->frame, &ctx);
      }
    }

    // same tree (self-collision): merge descending chains backwards to common ancestor
    else {
      NV = writeContactSameTreeSparse(J, ind, bid, &ctx);
    }

    // skip contact if no DOFs affected
    if (!NV) {
      con->efc_address = -1;
      con->exclude = 3;
      continue;
    }

    // set CSR row descriptors and duplicate column indices across remaining rows
    con->efc_address = nefc;
    for (int r=0; r < nrows; r++) {
      d->efc_J_rowadr[nefc+r] = adr0 + r*NV;
      d->efc_J_rownnz[nefc+r] = NV;
    }
    copyContactColind(ind, NV, nrows);

    // set constraint metadata
    setContactMeta(d, con, i, nefc, nrows, type);
    nefc += nrows;
    adr0 += nrows*NV;
  }

  d->nefc = nefc;
  if (scratch.jac) {
    mj_freeStack(d);
  }
}


// frictionless and frictional contacts, optionally saving flex (tran, rot) into con_diag
static void instantiateContact(const mjModel* m, mjData* d, mjtNum* con_diag) {
  int ncon = d->ncon;
  if (mjDISABLED(mjDSBL_CONTACT) || ncon == 0 || m->nv == 0) {
    return;
  }

  int ispyramid = mj_isPyramidal(m);
  if (mj_isSparse(m)) {
    instantiateContactSparse(m, d, ispyramid, con_diag);
    return;
  }

  // zero jac sentinel only (avoids = {0} YMM stores on rigid path; rest set on first use)
  mjContactScratch scratch;
  scratch.jac = NULL;

  // find contacts to be included
  for (int i=0; i < ncon; i++) {
    if (d->contact[i].exclude) {
      continue;
    }

    // get contact info, save efc_address
    mjContact* con = d->contact + i;
    con->efc_address = d->nefc;

    // dense single-body-per-side fast path: bypass scratch buffers and rotateJac3
    int bid[2];
    if (contactSingleBody(m, con, bid)) {
      if (noDofs(m, bid, 2)) {
        con->efc_address = -1;
        con->exclude = 3;
        continue;
      }
      instantiateContactDense(m, d, con, i, bid, ispyramid);
      continue;
    }

    // flex or multi-body contact
    if (!scratch.jac) {
      mj_markStack(d);
    }
    instantiateContactGeneral(m, d, con, i, /*issparse=*/0, ispyramid, &scratch, con_diag);
  }

  if (scratch.jac) {
    mj_freeStack(d);
  }
}


//------------------------ compute constraint parameters -------------------------------------------

// approximate inverse inertia for one capstan friction constraint row
static mjNOINLINE mjtNum diagApproxCapstan(const mjModel* m, const mjData* d, int i) {
  mjtNum row_w = 0;
  if (mj_isSparse(m)) {
    int nnz_r = d->efc_J_rownnz[i], adr_r = d->efc_J_rowadr[i];
    for (int k=0; k < nnz_r; k++) {
      mjtNum Jval = d->efc_J[adr_r+k];
      row_w += Jval * Jval * m->dof_invweight0[d->efc_J_colind[adr_r+k]];
    }
  } else {
    const mjtNum* Jrow = d->efc_J + i*m->nv;
    for (int k=0; k < m->nv; k++) {
      row_w += Jrow[k] * Jrow[k] * m->dof_invweight0[k];
    }
  }
  return mju_max(mjMINVAL, row_w);
}


// compute diagApprox, optionally reusing precomputed flex contact (tran, rot) from con_diag
static void diagApprox(const mjModel* m, mjData* d, const mjtNum* con_diag) {
  int id, dim, b1, b2, f, weldcnt = 0;
  int ne = d->ne, nefc = d->nefc, issparse = mj_isSparse(m);
  const int* efc_id = d->efc_id;
  mjtNum tran, rot, fri, *dA = d->efc_diagA;
  mjContact* con = NULL;

  // loop over all constraints, compute approximate inverse inertia
  for (int i=0; i < nefc; i++) {
    // get constraint id
    id = efc_id[i];

    // process according to constraint type
    switch ((mjtConstraint) d->efc_type[i]) {
    case mjCNSTR_EQUALITY:
      // process according to equality-constraint type
      switch (m->eq_type[id]) {
      case mjEQ_CONNECT:
      case mjEQ_WELD:
        b1 = m->eq_obj1id[id];
        b2 = m->eq_obj2id[id];

        // get body ids if using site semantics
        if (m->eq_objtype[id] == mjOBJ_SITE) {
          b1 = m->site_bodyid[b1];
          b2 = m->site_bodyid[b2];
        }

        // body translation, or rotation for the last 3 weld rows
        int is_rot = (m->eq_type[id] == mjEQ_WELD && weldcnt > 2);
        dA[i] = m->body_invweight0[2*b1+is_rot] + m->body_invweight0[2*b2+is_rot];
        if (m->eq_type[id] == mjEQ_WELD) {
          weldcnt = (weldcnt + 1) % 6;
        }
        break;

      case mjEQ_JOINT:
      case mjEQ_TENDON:
        // object 1 contribution
        dA[i] = (m->eq_type[id] == mjEQ_JOINT ?
                 m->dof_invweight0[m->jnt_dofadr[m->eq_obj1id[id]]] :
                 m->tendon_invweight0[m->eq_obj1id[id]]);

        // add object 2 contribution if present
        if (m->eq_obj2id[id] >= 0) {
          dA[i] += (m->eq_type[id] == mjEQ_JOINT ?
                    m->dof_invweight0[m->jnt_dofadr[m->eq_obj2id[id]]] :
                    m->tendon_invweight0[m->eq_obj2id[id]]);
        }
        break;

      case mjEQ_FLEX:
        // process all edges of this flex which have a row
        f = m->eq_obj1id[id];
        int flex_edgeadr = m->flex_edgeadr[f];
        int flex_edgenum = m->flex_edgenum[f];
        for (int e=flex_edgeadr; e<flex_edgeadr+flex_edgenum; e++) {
          if (flexEdgeHasRow(m, d, e, issparse)) {
            dA[i++] = m->flexedge_invweight0[e];
          }
        }

        // adjust constraint counter
        i--;
        break;

      case mjEQ_FLEXSTRAIN: {
        int flex_id = m->eq_obj1id[id];
        if (m->flex_interp[flex_id] <= 0) {
          break;
        }

        // volume mode: avg inv weight of 3D cell's nodes
        int nstart = m->flex_nodeadr[flex_id];
        int npe;
        int gindices[125];
        flexStrainCell(m, id, &npe, NULL, gindices);

        mjtNum avg_invweight = 0;
        for (int n = 0; n < npe; n++) {
          int bodyid = m->flex_nodebodyid[nstart + gindices[n]];
          avg_invweight += m->body_invweight0[2*bodyid];
        }
        avg_invweight /= npe;

        // dense mode can drop individual eigenmodes with zero Jacobian
        while (i < ne && efc_id[i] == id) {
          dA[i++] = avg_invweight;
        }

        // adjust constraint counter
        i--;
        break;
      }

      default:
        mjERROR("unknown constraint type %d", m->eq_type[id]);    // SHOULD NOT OCCUR
      }
      break;

    case mjCNSTR_FRICTION_DOF:
      dA[i] = m->dof_invweight0[id];
      break;

    case mjCNSTR_LIMIT_JOINT:
      dA[i] = m->dof_invweight0[m->jnt_dofadr[id]];
      break;

    case mjCNSTR_FRICTION_TENDON:
    case mjCNSTR_LIMIT_TENDON:
      dA[i] = m->tendon_invweight0[id];
      break;

    case mjCNSTR_FRICTION_CAPSTAN:
      dA[i] = diagApproxCapstan(m, d, i);
      break;

    case mjCNSTR_CONTACT_FRICTIONLESS:
    case mjCNSTR_CONTACT_PYRAMIDAL:
    case mjCNSTR_CONTACT_ELLIPTIC:
      // get contact info
      con = d->contact + id;
      dim = con->dim;

      // add the average translation and rotation components from both sides
      {
        int sbid[2];
        if (contactSingleBody(m, con, sbid)) {
          tran = m->body_invweight0[2*sbid[0]] + m->body_invweight0[2*sbid[1]];
          rot = m->body_invweight0[2*sbid[0]+1] + m->body_invweight0[2*sbid[1]+1];
        } else if (con_diag) {
          // instantiateContact and diagApprox both gate on contactSingleBody, so con_diag is filled
          tran = con_diag[2*id];
          rot = con_diag[2*id+1];
        } else {
          tran = rot = 0;
          mjtNum t2 = 0, r2 = 0;
          for (int side=0; side < 2; side++) {
            int bid[mjMAXFLEXINTERPW];
            mjtNum bweight[mjMAXFLEXINTERPW];
            int nb = mj_contactBodyWeight(m, d, con, side, bid, bweight);
            int sq = flexHasSignedWeights(m, con->flex[side]);
            for (int k=0; k < nb; k++) {
              mjtNum w = bweight[k], ww = w*w, wk = sq ? ww : w;
              mjtNum it = m->body_invweight0[2*bid[k]], ir = m->body_invweight0[2*bid[k]+1];
              tran += it * wk; rot += ir * wk;
              t2 += it * ww;   r2 += ir * ww;
            }
          }
          if (tran <= 0) tran = t2;
          if (rot < 0) rot = r2;
        }
      }

      // set frictionless
      if (d->efc_type[i] == mjCNSTR_CONTACT_FRICTIONLESS) {
        dA[i] = tran;
      }

      // set elliptical
      else if (d->efc_type[i] == mjCNSTR_CONTACT_ELLIPTIC) {
        for (int j=0; j < dim; j++) {
          dA[i+j] = (j < 3 ? tran : rot);
        }

        // processed dim elements in one i-loop iteration; advance counter
        i += (dim-1);
      }

      // set pyramidal
      else {
        for (int j=0; j < dim-1; j++) {
          fri = con->friction[j];
          dA[i+2*j] = dA[i+2*j+1] = tran + fri*fri*(j < 2 ? tran : rot);
        }

        // processed 2*dim-2 elements in one i-loop iteration; advance counter
        i += (2*dim-3);
      }
    }
  }
}


// compute diagApprox
static void mj_diagApprox(const mjModel* m, mjData* d) {
  diagApprox(m, d, NULL);
}


// validate and clamp solref, return 1 if valid (no mixed-sign warning), 0 if replaced with default
static inline int clampSolRef(mjtNum* solref, const mjtNum* raw, int refsafe, int metric,
                              mjtNum min_ref0, int is_friction) {
  mjtNum r0 = raw[0], r1 = raw[1];
  int valid = 1;

  // check reference format: standard or direct, cannot be mixed
  if ((r0 > 0) ^ (r1 > 0)) {
    valid = 0;
    if (is_friction) {
      mju_warning("solreffriction values should have the same sign, replacing with default");
      r0 = r1 = 0;  // default solreffriction is (0, 0)
    } else {
      mju_warning("mixed solref format, replacing with default");
      mj_defaultSolRefImp(solref, NULL);
      r0 = solref[0];
      r1 = solref[1];
    }
  }

  // integrator safety: impose ref[0]>=2*timestep for standard format. Not applied under
  // the discrete integrator: implicitly treated rows (mj_makeImpedance) are stable at
  // any timeconst, and timeconst -> 0 is their rigid limit
  if (refsafe && r0 > 0 && !metric) {
    r0 = mju_max(r0, min_ref0);
  }

  solref[0] = r0;
  solref[1] = r1;
  return valid;
}


// compute B from clamped solref and solimp[1]
static inline mjtNum computeB(const mjtNum* ref, mjtNum dmax) {
  // standard: B = 2 / (d_width*timeconst)
  if (ref[1] > 0) {
    return 2 / mju_max(mjMINVAL, dmax*ref[0]);
  }

  // direct: B = -solref[1] / d_width
  return -ref[1] / mju_max(mjMINVAL, dmax);
}


// return a to the power of b, quick return for powers 1 and 2
// solimp[4] == 2 is the default, so these branches are common
static inline mjtNum power(mjtNum a, mjtNum b) {
  if (b == 1) {
    return a;
  } else if (b == 2) {
    return a*a;
  }
  return mju_pow(a, b);
}


// compute impedance and derivative for one constraint using precomputed power denominators (a, b)
static inline void getimpedance(const mjtNum* solimp, mjtNum pos, mjtNum margin,
                                int is_flat, mjtNum a, mjtNum b, mjtNum* imp, mjtNum* impP) {
  // flat function
  if (is_flat) {
    *imp = (solimp[0] + solimp[1])/2;
    *impP = 0;
    return;
  }

  // zero error: exact quick return without dividing by width
  mjtNum dif = pos - margin;
  if (dif == 0) {
    *imp = solimp[0];
    *impP = 0;
    return;
  }

  // saturated error: quick return without dividing by width
  mjtNum abs_dif = mju_abs(dif);
  if (abs_dif >= solimp[2]) {
    *imp = solimp[1];
    *impP = 0;
    return;
  }

  // x = abs((pos-margin) / width)
  mjtNum x = abs_dif / solimp[2];
  mjtNum sgn = (dif < 0) ? -1 : 1;

  // fully saturated (handles rounding of abs_dif / width up to 1)
  if (x >= 1 || x <= 0) {
    *imp = (x >= 1 ? solimp[1] : solimp[0]);
    *impP = 0;
    return;
  }

  // quadratic (default: solimp[4] == 2)
  mjtNum y, yP;
  if (solimp[4] == 2) {
    // y(x) = a*x^2 if x <= midpoint
    if (x <= solimp[3]) {
      y = a*(x*x);
      yP = 2*a*x;
    }

    // y(x) = 1 - b*(1-x)^2 if x > midpoint
    else {
      mjtNum omx = 1 - x;
      y = 1 - b*(omx*omx);
      yP = 2*b*omx;
    }
  }

  // linear
  else if (solimp[4] == 1) {
    y = x;
    yP = 1;
  }

  // y(x) = a*x^p if x<=midpoint
  else if (x <= solimp[3]) {
    y = a*power(x, solimp[4]);
    yP = solimp[4] * a*power(x, solimp[4]-1);
  }

  // y(x) = 1-b*(1-x)^p if x>midpoint
  else {
    y = 1 - b*power(1-x, solimp[4]);
    yP = solimp[4] * b*power(1-x, solimp[4]-1);
  }

  // scale
  *imp = solimp[0] + y*(solimp[1]-solimp[0]);
  *impP = yP * sgn * (solimp[1]-solimp[0]) / solimp[2];
}


// write K, B, I = imp, P = imp' to one efc_KBIP row
static inline void setKBIP(mjtNum* kbip, mjtNum K, mjtNum B, mjtNum imp, mjtNum impP) {
  kbip[0] = K;
  kbip[1] = B;
  kbip[2] = imp;
  kbip[3] = impP;
}


// implicit-row factor f = 1 + h*B + h^2*K*I of a constraint row (kbip = its efc_KBIP)
static inline mjtNum implicitFactor(const mjtNum* kbip, mjtNum h) {
  return 1 + h*kbip[1] + h*h*kbip[0]*kbip[2];
}


// compute constraint row impedance R, applying the discrete implicit floor when metric is set
static inline mjtNum computeRowR(mjtNum dA, mjtNum om_imp, mjtNum imp,
                                 int metric, mjtNum rmin_ratio, mjtNum f0) {
  mjtNum R = mju_max(mjMINVAL, om_imp*dA/imp);

  // discrete: implicit row factor R <- R/f (matching reference in mj_referenceConstraint).
  // Floor at mjMAXIMP ceiling to keep weights well-conditioned as timeconst -> 0
  if (metric) {
    mjtNum Rmin = mju_max(mjMINVAL, rmin_ratio*dA);
    R = mju_max(R/f0, Rmin);
  }
  return R;
}


// compute efc_R, efc_D, efc_KBIP, adjust efc_diagA
static void mj_makeImpedance(const mjModel* m, mjData* d) {
  int nefc = d->nefc;
  if (!nefc) {
    return;
  }

  mjtNum* restrict R = d->efc_R;
  mjtNum* restrict D = d->efc_D;
  mjtNum* restrict diagA = d->efc_diagA;
  mjtNum* restrict KBIP = d->efc_KBIP;
  const mjtNum* restrict efc_pos = d->efc_pos;
  const mjtNum* restrict efc_margin = d->efc_margin;
  const int* restrict efc_type = d->efc_type;
  const int* restrict efc_id = d->efc_id;
  mjContact* restrict contact = d->contact;

  // hoist model-wide options outside the constraint loop
  int metric = mj_isMetric(m);
  int refsafe = !mjDISABLED(mjDSBL_REFSAFE);
  mjtNum h = m->opt.timestep;
  mjtNum h2 = h*h;
  mjtNum min_ref0 = 2*h;
  mjtNum impratio = m->opt.impratio;
  int impratio_is_one = (impratio == 1);
  mjtNum impratio_den = mju_max(mjMINVAL, impratio);
  mjtNum rmin_ratio = (1 - mjMAXIMP) / mjMAXIMP;

  // per-call cache of validated/clamped (solref, solimp) and derived K, B, power denominators
  int cache_valid = 0;
  int c_flat = 0;
  mjtNum prev_sr[mjNREF] = {0, 0};
  mjtNum prev_si[mjNIMP] = {0, 0, 0, 0, 0};
  mjtNum solref[mjNREF] = {0, 0};
  mjtNum solimp[mjNIMP] = {0, 0, 0, 0, 0};
  mjtNum c_K = 0, c_B = 0, c_a = 2, c_b = 2;

  // single fused pass: set efc_KBIP, efc_R, efc_D, contact.mu, and adjust efc_diagA
  for (int i=0; i < nefc; i++) {
    // set (dim, pos) for common case and extract raw solver parameters
    int tp = efc_type[i];
    int id = efc_id[i];
    int dim = 1;
    int is_friction = 0;
    int is_unilateral = 0;
    mjtNum pos = efc_pos[i];
    const mjtNum* raw_sr = NULL;
    const mjtNum* raw_srf = NULL;
    const mjtNum* raw_si = NULL;
    mjContact* con = NULL;

    // extract solver parameters, pos, and dim from corresponding model element
    switch ((mjtConstraint) tp) {
    case mjCNSTR_EQUALITY:
      raw_sr = m->eq_solref + mjNREF*id;
      raw_si = m->eq_solimp + mjNIMP*id;
      if (m->eq_type[id] == mjEQ_WELD) {
        dim = 6;
        pos = mju_norm(efc_pos+i, 6);
      } else if (m->eq_type[id] == mjEQ_CONNECT) {
        dim = 3;
        pos = mju_norm(efc_pos+i, 3);
      }
      break;

    case mjCNSTR_LIMIT_JOINT:
      raw_sr = m->jnt_solref + mjNREF*id;
      raw_si = m->jnt_solimp + mjNIMP*id;
      is_unilateral = 1;
      break;

    case mjCNSTR_FRICTION_DOF:
      raw_sr = m->dof_solref + mjNREF*id;
      raw_si = m->dof_solimp + mjNIMP*id;
      is_friction = 1;
      break;

    case mjCNSTR_LIMIT_TENDON:
      raw_sr = m->tendon_solref_lim + mjNREF*id;
      raw_si = m->tendon_solimp_lim + mjNIMP*id;
      is_unilateral = 1;
      break;

    case mjCNSTR_FRICTION_TENDON:
      raw_sr = m->tendon_solref_fri + mjNREF*id;
      raw_si = m->tendon_solimp_fri + mjNIMP*id;
      is_friction = 1;
      break;

    case mjCNSTR_FRICTION_CAPSTAN: {
      int t = m->cap_tendonid[id];
      raw_sr = m->tendon_solref_fri + mjNREF*t;
      raw_si = m->tendon_solimp_fri + mjNIMP*t;
      is_friction = 1;
      break;
    }

    case mjCNSTR_CONTACT_FRICTIONLESS:
      con = contact + id;
      raw_sr = con->solref;
      raw_srf = con->solreffriction;
      raw_si = con->solimp;
      is_unilateral = 1;
      break;

    case mjCNSTR_CONTACT_PYRAMIDAL:
      con = contact + id;
      raw_sr = con->solref;
      raw_srf = con->solreffriction;
      raw_si = con->solimp;
      dim = 2*(con->dim - 1);
      is_unilateral = 1;
      break;

    case mjCNSTR_CONTACT_ELLIPTIC:
      con = contact + id;
      raw_sr = con->solref;
      raw_srf = con->solreffriction;
      raw_si = con->solimp;
      dim = con->dim;
      is_unilateral = 1;
      break;
    }

    // reuse clamped solref/solimp and precomputed K, B when raw params match previous constraint
    if (!cache_valid ||
        raw_sr[0] != prev_sr[0] || raw_sr[1] != prev_sr[1] ||
        raw_si[0] != prev_si[0] || raw_si[1] != prev_si[1] ||
        raw_si[2] != prev_si[2] || raw_si[3] != prev_si[3] ||
        raw_si[4] != prev_si[4]) {
      int valid = clampSolRef(solref, raw_sr, refsafe, metric, min_ref0, /*is_friction=*/0);

      // enforce constraints on solimp
      solimp[0] = mju_min(mjMAXIMP, mju_max(mjMINIMP, raw_si[0]));
      solimp[1] = mju_min(mjMAXIMP, mju_max(mjMINIMP, raw_si[1]));
      solimp[2] = mju_max(0, raw_si[2]);
      solimp[3] = mju_min(mjMAXIMP, mju_max(mjMINIMP, raw_si[3]));
      solimp[4] = mju_max(1, raw_si[4]);

      // standard: K = 1 / (d_width^2 * timeconst^2 * dampratio^2)
      // direct:   K = -solref[0] / d_width^2
      if (solref[0] > 0) {
        c_K = 1 / mju_max(mjMINVAL,
                          solimp[1]*solimp[1] * solref[0]*solref[0] * solref[1]*solref[1]);
      } else {
        c_K = -solref[0] / mju_max(mjMINVAL, solimp[1]*solimp[1]);
      }
      c_B = computeB(solref, solimp[1]);

      // precompute impedance flat flag and power denominators
      c_flat = (solimp[0] == solimp[1] || solimp[2] <= mjMINVAL);
      if (solimp[4] == 2) {
        c_a = (solimp[3] == 0.5f) ? 2 : 1 / solimp[3];
        c_b = (solimp[3] == 0.5f) ? 2 : 1 / (1 - solimp[3]);
      } else if (solimp[4] != 1) {
        c_a = 1 / power(solimp[3], solimp[4] - 1);
        c_b = 1 / power(1 - solimp[3], solimp[4] - 1);
      }

      // update cache only for valid (non-mixed) solref so warnings still fire
      if (valid) {
        prev_sr[0] = raw_sr[0];
        prev_sr[1] = raw_sr[1];
        prev_si[0] = raw_si[0];
        prev_si[1] = raw_si[1];
        prev_si[2] = raw_si[2];
        prev_si[3] = raw_si[3];
        prev_si[4] = raw_si[4];
        cache_valid = 1;
      } else {
        cache_valid = 0;
      }
    }

    // validate contact solreffriction only when non-zero (zero is the default and always valid)
    mjtNum srf[mjNREF] = {0, 0};
    int has_srf = 0;
    if (raw_srf && (raw_srf[0] != 0 || raw_srf[1] != 0)) {
      clampSolRef(srf, raw_srf, refsafe, metric, min_ref0, /*is_friction=*/1);
      has_srf = (srf[0] != 0 || srf[1] != 0);
    }

    // get imp and impP
    mjtNum imp, impP;
    getimpedance(solimp, pos, efc_margin[i], c_flat, c_a, c_b, &imp, &impP);
    mjtNum om_imp = 1 - imp;

    // per-constraint K, B (hoisted out of j < dim; friction: K = 0)
    mjtNum K0 = is_friction ? 0 : c_K;
    mjtNum B0 = c_B;

    // discrete: implicit row factor and refsafe clamping (hoisted out of j < dim)
    mjtNum f_unclamped = 1, f0 = 1;
    if (metric) {
      f0 = f_unclamped = 1 + h*B0 + h2*K0*imp;

      // refsafe: a contact or limit row whose spring the step cannot resolve
      // (h^2*K*I > 1) rebounds on impact with restitution (h^2*K*I - 1)/f. Replace it
      // by the resolved row: timeconst shortened to the stiffest zero-restitution
      // value, damping ratio kept (K /= excess, B /= sqrt(excess)), damping bounded by
      // the impedance ceiling so that the statics stay exact
      if (refsafe && solref[0] > 0 && K0 > 0 && is_unilateral) {
        mjtNum excess = h2*K0*imp;
        if (excess > 1) {
          mjtNum fmax = (mjtNum)mjMAXIMP*om_imp / mju_max(mjMINVAL, imp*(1 - (mjtNum)mjMAXIMP));
          K0 = 1 / (h2*imp);
          B0 = mju_min(B0/mju_sqrt(excess), mju_max(0, fmax-2)/h);
          f0 = 1 + h*B0 + h2*K0*imp;
        }
      }
    }

    // pyramidal: common R matching friction impedance of elliptic model
    if (tp == mjCNSTR_CONTACT_PYRAMIDAL) {
      // R = (1-imp)/imp * diagApprox for row 0, scaled by 1/f0 under discrete metric
      mjtNum R0 = computeRowR(diagA[i], om_imp, imp, metric, rmin_ratio, f0);

      // set R[1] = R[0]/impratio and mu of regularized cone = mu[1]*sqrt(R[1]/R[0])
      const mjtNum* friction = con->friction;
      mjtNum mu;
      if (impratio_is_one) {
        mu = friction[0];
      } else {
        mjtNum R1 = R0 / impratio_den;
        mu = friction[0] * mju_sqrt(R1 / R0);
      }
      con->mu = mu;

      // D0_el = 2*(dim-1)*D_py : normal match
      // D0_el = 2*mu^2*D_py    : friction match
      mjtNum Rpy = 2*mu*mu*R0;

      // set D = 1 / R and adjust diagA so that R = (1-imp)/imp * diagA
      mjtNum Dpy = 1 / Rpy;
      mjtNum dApy = Rpy * imp / om_imp;

      // assign KBIP, Rpy, Dpy, diagA to all pyramidal rows
      for (int j=0; j < dim; j++) {
        setKBIP(KBIP + 4*(i+j), K0, B0, imp, impP);
        R[i+j] = Rpy;
        D[i+j] = Dpy;
        diagA[i+j] = dApy;
      }
    }

    // elliptic: normal row uses (K0, B0), friction rows use (0, Bf) and scaled R
    else if (tp == mjCNSTR_CONTACT_ELLIPTIC) {
      // R = (1-imp)/imp * diagApprox for normal row, scaled by 1/f under discrete metric
      mjtNum R0_unclamped = computeRowR(diagA[i], om_imp, imp, metric, rmin_ratio, f_unclamped);
      mjtNum R0 = (f0 == f_unclamped)
                  ? R0_unclamped
                  : computeRowR(diagA[i], om_imp, imp, metric, rmin_ratio, f0);

      // normal row: set KBIP, R, D = 1 / R, and adjust diagA so that R = (1-imp)/imp * diagA
      setKBIP(KBIP + 4*i, K0, B0, imp, impP);
      mjtNum D0 = 1 / R0;
      mjtNum dA0 = R0 * imp / om_imp;
      R[i] = R0;
      D[i] = D0;
      diagA[i] = dA0;

      // elliptic contacts use solreffriction in non-normal directions, if non-zero
      mjtNum Bf = has_srf ? computeB(srf, solimp[1]) : c_B;

      // set R[1] = R[0]/impratio (using unclamped normal R[0]) and mu = mu[1]*sqrt(R[1]/R[0])
      const mjtNum* friction = con->friction;
      mjtNum R1 = impratio_is_one ? R0_unclamped : R0_unclamped / impratio_den;
      mjtNum D1, dA1;
      if (R1 == R0) {
        con->mu = friction[0];
        D1 = D0;
        dA1 = dA0;
      } else {
        con->mu = friction[0] * mju_sqrt(R1 / R0);
        D1 = 1 / R1;
        dA1 = R1 * imp / om_imp;
      }

      // first friction row (friction: K = 0)
      setKBIP(KBIP + 4*(i+1), 0, Bf, imp, impP);
      R[i+1] = R1;
      D[i+1] = D1;
      diagA[i+1] = dA1;

      // set remaining R's such that R[j]*mu[j]^2 = R[1]*mu[1]^2
      mjtNum mu0 = friction[0];
      mjtNum num = (R1*mu0)*mu0;
      for (int j=1; j < dim-1; j++) {
        setKBIP(KBIP + 4*(i+j+1), 0, Bf, imp, impP);

        // reuse R[1] when friction is 1, or previous row when equal, else scale
        mjtNum fj = friction[j];
        if (mu0 == 1 && fj == 1) {
          R[i+j+1] = R1;
          D[i+j+1] = D1;
          diagA[i+j+1] = dA1;
        } else if (j > 1 && fj == friction[j-1]) {
          R[i+j+1] = R[i+j];
          D[i+j+1] = D[i+j];
          diagA[i+j+1] = diagA[i+j];
        } else {
          mjtNum Rj = num / (fj*fj);
          R[i+j+1] = Rj;
          D[i+j+1] = 1 / Rj;
          diagA[i+j+1] = Rj * imp / om_imp;
        }
      }
    }

    // scalar / non-frictional-contact constraints (equality, friction, limit, frictionless)
    else {
      mjtNum prev_dA = -1;
      mjtNum r = 0, dval = 0, da_new = 0;
      for (int j=0; j < dim; j++) {
        setKBIP(KBIP + 4*(i+j), K0, B0, imp, impP);

        // recompute R, D, diagA only when diagA changes across constraint rows
        mjtNum dAj = diagA[i+j];
        if (j == 0 || dAj != prev_dA) {
          prev_dA = dAj;

          // R = (1-imp)/imp * diagApprox, scaled by 1/f0 under discrete metric
          r = computeRowR(dAj, om_imp, imp, metric, rmin_ratio, f0);

          // set D = 1 / R and adjust diagA so that R = (1-imp)/imp * diagA
          dval = 1 / r;
          da_new = r * imp / om_imp;
        }
        R[i+j] = r;
        D[i+j] = dval;
        diagA[i+j] = da_new;
      }
    }

    // skip the rest of this constraint
    i += (dim - 1);
  }
}


// forward declarations (defined in the projection section below)
static void makeYSymbolic(const mjModel* m, mjData* d);
static void makeYNumeric(const mjModel* m, mjData* d, int flg_diagexact);
static void makeARSymbolic(const mjModel* m, mjData* d);
static void makeARNumeric(const mjModel* m, mjData* d);


// accumulate scalar J^2/dms and J^2/dm
static inline void accumDiagRatio(mjtNum* num, mjtNum* den,
                                  mjtNum J, mjtNum dms, mjtNum dm) {
  mjtNum J2 = J*J;
  mjtNum td = J2 / dm;
  *den += td;
  *num += (dms == dm) ? td : J2 / dms;
}


// accumulate 4-wide J^2/dms and J^2/dm in sequential lane order
static inline void accumDiagRatio4(mjtNum* num, mjtNum* den,
                                   mjtNum4 vJ, mjtNum4 vdms, mjtNum4 vdm) {
  // scalar equivalent: for k=0..3: num += J[k]*J[k] / dms[k]; den += J[k]*J[k] / dm[k]
  mjtNum4 vJ2 = v4_mul(vJ, vJ);
  mjtNum4 vtd = v4_div(vJ2, vdm);
  mjtNum4 vtn = v4_all(v4_cmpeq(vdms, vdm)) ? vtd : v4_div(vJ2, vdms);
  *num = v4_addseq(*num, vtn);
  *den = v4_addseq(*den, vtd);
}


// scale approximate diagonal by per-row diagonal-class metric ratio
//  outlined to keep mj_regularizeConstraint free of AVX spills on non-metric solves
static mjNOINLINE void scaleDiagApproxMetric(const mjModel* m, mjData* d) {
  int nefc = d->nefc, nv = m->nv;
  mj_markStack(d);

  // precompute per-dof clamped denominators
  mjtNum* dm  = mjSTACKALLOC(d, 2*nv, mjtNum);
  mjtNum* dms = dm + nv;
  for (int c=0; c < nv; c++) {
    mjtNum Mdiag = d->M[m->M_rowadr[c] + m->M_rownnz[c] - 1];
    mjtNum Msum  = Mdiag + d->efm_sdiag[c];
    dm[c]  = mjMAX(mjMINVAL, Mdiag);
    dms[c] = mjMAX(mjMINVAL, Msum);
  }

  // sparse Jacobian
  if (mj_isSparse(m)) {
    for (int r=0; r < nefc; r++) {
      int rownnz = d->efc_J_rownnz[r];
      int rowadr = d->efc_J_rowadr[r];
      const mjtNum* Jrow = d->efc_J + rowadr;
      const int* colind  = d->efc_J_colind + rowadr;
      mjtNum num = 0, den = 0;

      // 4-wide SIMD division over row nonzeros
      int a = 0;
      for (; a+4 <= rownnz; a += 4) {
        mjtNum4 vJ = v4_load(Jrow+a);
        int c0 = colind[a+0], c1 = colind[a+1], c2 = colind[a+2], c3 = colind[a+3];
        mjtNum4 vdms = v4_set(dms[c0], dms[c1], dms[c2], dms[c3]);
        mjtNum4 vdm  = v4_set(dm[c0],  dm[c1],  dm[c2],  dm[c3]);
        accumDiagRatio4(&num, &den, vJ, vdms, vdm);
      }

      // scalar remainder
      for (; a < rownnz; a++) {
        int c = colind[a];
        accumDiagRatio(&num, &den, Jrow[a], dms[c], dm[c]);
      }

      // scale row diagonal approximation
      if (den > mjMINVAL) {
        d->efc_diagA[r] *= num / den;
      }
    }
  }

  // dense Jacobian
  else {
    mjtNum4 vzero = v4_splat(0);
    for (int r=0; r < nefc; r++) {
      const mjtNum* Jrow = d->efc_J + r*nv;
      mjtNum num = 0, den = 0;

      // 4-wide SIMD division, skipping all-zero chunks
      int a = 0;
      for (; a+4 <= nv; a += 4) {
        mjtNum4 vJ = v4_load(Jrow+a);
        if (v4_all(v4_cmpeq(vJ, vzero))) {
          continue;
        }
        accumDiagRatio4(&num, &den, vJ, v4_load(dms+a), v4_load(dm+a));
      }

      // scalar remainder
      for (; a < nv; a++) {
        if (Jrow[a]) {
          accumDiagRatio(&num, &den, Jrow[a], dms[a], dm[a]);
        }
      }

      // scale row diagonal approximation
      if (den > mjMINVAL) {
        d->efc_diagA[r] *= num / den;
      }
    }
  }

  mj_freeStack(d);
}


// refresh island copies of efc_D and efc_R when islands hold separate buffers
static inline void refreshIslandDR(mjData* d, int nefc) {
  if (d->nisland && d->iefc_D != d->efc_D) {
    mju_gather(d->iefc_D, d->efc_D, d->map_iefc2efc, nefc);
    mju_gather(d->iefc_R, d->efc_R, d->map_iefc2efc, nefc);
  }
}


// compute constraint regularization in the current solve metric: efc_diagA (approximate,
// or exact under diagexact), then R, D, KBIP. Under the discrete integrator this runs at
// the actuation stage, where the effective metric is final; islands are discovered at the
// position stage, so their R/D copies are refreshed here. flg_AR: assemble the dual's AR
// (forward path); inverse dynamics never consumes it and passes 0. flg_diag: recompute
// unscaled efc_diagA before metric scaling (0 when mj_makeConstraint just populated it)
void mj_regularizeConstraint(const mjModel* m, mjData* d, int flg_AR, int flg_diag) {
  int nefc = d->nefc;
  if (!nefc) {
    return;
  }

  // whitened Jacobian against the metric factor: exact diagonal, and/or the dual's AR.
  // Numeric phase only -- the pattern and its arena allocation are position-stage facts,
  // laid down by mj_projectConstraint; re-running this stage allocates nothing
  int isDual = mj_isDual(m);
  if (mjENABLED(mjENBL_DIAGEXACT) || (isDual && flg_AR)) {
    makeYNumeric(m, d, mjENABLED(mjENBL_DIAGEXACT));
  }

  // approximate diagonal, corrected per row by the diagonal-class metric ratio
  if (!mjENABLED(mjENBL_DIAGEXACT)) {
    if (flg_diag) {
      mj_diagApprox(m, d);
    }
    if (mj_isMetric(m) && d->efm_sdiag) {
      scaleDiagApproxMetric(m, d);
    }
  }

  // R, D, KBIP from diagA
  mj_makeImpedance(m, d);

  // assemble AR = Y*Y' + diag(R) for the dual solvers
  if (isDual && flg_AR) {
    makeARNumeric(m, d);
  }

  // refresh island copies of R and D
  refreshIslandDR(d, nefc);
}


//------------------------------------- constraint counting ----------------------------------------

// count the non-zero columns of the Jacobian returned by mj_jacSum
static int jacSumCount(const mjModel* m, mjData* d, int* chain,
                       int n, const int* body) {
  if (n <= 0) {
    return 0;
  }

  // fast path when all dynamic welded bodies lie in distinct kinematic trees
  int dyn_bw[2*mjMAXFLEXINTERPW];
  int u = mj_jacDisjointBodies(m, n, body, NULL, dyn_bw, NULL, 2*mjMAXFLEXINTERPW);
  if (u >= 0) {
    int NV = 0;
    for (int i=0; i < u; i++) {
      NV += contactSideNnz(m, dyn_bw[i]);
    }
    return NV;
  }

  int nv = m->nv, NV;

  mj_markStack(d);
  int* bodychain = mjSTACKALLOC(d, nv, int);
  int* tempchain = mjSTACKALLOC(d, nv, int);

  // set first
  NV = mj_bodyChain(m, body[0], chain);

  // accumulate remaining
  for (int i=1; i < n; i++) {
    // get body chain
    int bodyNV = mj_bodyChain(m, body[i], bodychain);
    if (!bodyNV) {
      continue;
    }

    // accumulate chains
    NV = mju_addChains(tempchain, nv, NV, bodyNV, chain, bodychain);
    if (NV) {
      mju_copyInt(chain, tempchain, NV);
    }
  }

  mj_freeStack(d);
  return NV;
}


// count equality constraints, count Jacobian nonzeros if nnz is not NULL
//   nnz == NULL uses dense row-counting semantics (issparse = 0)
static int countEquality(const mjModel* m, mjData* d, int* nnz) {
  int ne = 0, nnze = 0;
  int nv = m->nv, neq = m->neq;
  int id[2], size, NV, NV2, *chain = NULL, *chain2 = NULL;
  int issparse = (nnz != NULL);
  int flex_edgeadr, flex_edgenum;

  // disabled or no equality constraints: return
  if (mjDISABLED(mjDSBL_EQUALITY) || m->nemax == 0) {
    return 0;
  }

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  mj_markStack(d);

  if (nnz) {
    chain = mjSTACKALLOC(d, nv, int);
    chain2 = mjSTACKALLOC(d, nv, int);
  }

  // pre-allocate buffer for cell body IDs (oversized; max npe is 27 for order <= 2)
  int* cell_bodies = nnz ? mjSTACKALLOC(d, 125, int) : NULL;

  // find active equality constraints
  for (int i=0; i < neq; i++) {
    // skip inactive
    if (!d->eq_active[i]) {
      continue;
    }

    // skip sleeping
    if (sleep_filter && mj_sleepState(m, d, mjOBJ_EQUALITY, i) == mjS_ASLEEP) {
      continue;
    }

    id[0] = m->eq_obj1id[i];
    id[1] = m->eq_obj2id[i];
    size = 0;
    NV = 0;
    NV2 = 0;

    // process according to type
    switch ((mjtEq) m->eq_type[i]) {
    case mjEQ_CONNECT:
    case mjEQ_WELD:
      size = (m->eq_type[i] == mjEQ_CONNECT) ? 3 : 6;
      if (!nnz) {
        break;
      }

      // get body ids if using site semantics
      if (m->eq_objtype[i] == mjOBJ_SITE) {
        id[0] = m->site_bodyid[id[0]];
        id[1] = m->site_bodyid[id[1]];
      }

      NV = mj_jacDifPair(m, NULL, chain, id[1], id[0], NULL, NULL,
                         NULL, NULL, NULL, NULL, NULL, NULL, issparse,
                         /*flg_skipcommon=*/0);
      break;

    case mjEQ_JOINT:
    case mjEQ_TENDON:
      size = 1;
      if (!nnz) {
        break;
      }

      for (int j=0; j < 1+(id[1] >= 0); j++) {
        int* nv_j = j ? &NV2 : &NV;
        int* ch_j = j ? chain2 : chain;
        if (m->eq_type[i] == mjEQ_JOINT) {
          *nv_j = 1;
          ch_j[0] = m->jnt_dofadr[id[j]];
        } else {
          *nv_j = m->ten_J_rownnz[id[j]];
          mju_copyInt(ch_j, m->ten_J_colind+m->ten_J_rowadr[id[j]], *nv_j);
        }
      }

      if (id[1] >= 0) {
        NV = mju_combineSparseCount(NV, NV2, chain, chain2);
      }
      break;

    case mjEQ_FLEX:
      flex_edgeadr = m->flex_edgeadr[id[0]];
      flex_edgenum = m->flex_edgenum[id[0]];

      // count structurally nonempty edges; dense mode may drop more at instantiation
      for (int e=flex_edgeadr; e < flex_edgeadr+flex_edgenum; e++) {
        int n = flexEdgeNnz(m, e);
        size += (n > 0);
        NV += n;
      }
      break;

    case mjEQ_FLEXSTRAIN: {
      int f = id[0];
      if (m->flex_interp[f] <= 0 || !m->flex_nodenum[f]) {
        break;
      }

      // volume mode: per-cell strain constraints
      int npe;
      int gindices[125];
      flexStrainCell(m, i, &npe, &size, nnz ? gindices : NULL);

      if (nnz) {
        int nstart = m->flex_nodeadr[f];
        for (int n = 0; n < npe; n++) {
          cell_bodies[n] = m->flex_nodebodyid[nstart + gindices[n]];
        }
        NV = jacSumCount(m, d, chain, npe, cell_bodies);
        NV = size * NV;
      }
      break;
    }

    default:
      // might occur in case of the now-removed distance equality constraint
      mjERROR("unknown constraint type %d", m->eq_type[i]);    // SHOULD NOT OCCUR
    }

    // accumulate counts; flex NV already accumulated
    ne += addConstraintCount(m, size, NV);
    if (m->eq_type[i] == mjEQ_FLEX || m->eq_type[i] == mjEQ_FLEXSTRAIN) {
      nnze += NV;
    } else {
      nnze += size*NV;
    }
  }

  if (nnz) {
    *nnz += nnze;
  }

  mj_freeStack(d);
  return ne;
}


// count contact constraints, count Jacobian nonzeros if nnz is not NULL
static int countContact(const mjModel* m, mjData* d, int* nnz) {
  int nnzc = 0, nc = 0;
  int ispyramid = mj_isPyramidal(m), ncon = d->ncon;

  if (mjDISABLED(mjDSBL_CONTACT) || !ncon) {
    return 0;
  }

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  int* chain = NULL;

  for (int i=0; i < ncon; i++) {
    mjContact* con = d->contact + i;

    // skip if excluded
    if (con->exclude) {
      continue;
    }

    // check for contact with sleeping tree; SHOULD NOT OCCUR
    if (sleep_filter) {
      int g1 = con->geom[0];
      int g2 = con->geom[1];
      if (g1 >= 0 && g2 >= 0) {
        int b1 = m->body_weldid[m->geom_bodyid[g1]];
        int b2 = m->body_weldid[m->geom_bodyid[g2]];
        int asleep1 = d->body_awake[b1] == mjS_ASLEEP;
        int asleep2 = d->body_awake[b2] == mjS_ASLEEP;
        if (asleep1 || asleep2) {
          mjERROR("contact %d involves sleeping geom %d", i, asleep1 ? g1 : g2);
        }
      }

      // check flex contact sides
      for (int side = 0; side < 2; side++) {
        if (con->geom[side] >= 0) continue;
        int b = mj_flexBody(m, con, side);
        if (d->body_awake[m->body_weldid[b]] == mjS_ASLEEP) {
          mjERROR("contact %d involves sleeping flex %d", i, con->flex[side]);
        }
      }
    }

    // compute NV only if nnz requested
    int NV = 0;
    if (nnz) {
      // single body on each side (geom-geom or flex vert-vert): skip common dofs
      int body[2];
      if (contactSingleBody(m, con, body)) {
        if (!noDofs(m, body, 2)) {
          NV = contactPairNnz(m, body[0], body[1]);
        }
      }

      // general case: flex elements involved
      else {
        // get bodies
        int bid[2*mjMAXFLEXINTERPW];
        int nb = mj_contactBodyWeight(m, d, con, 0, bid, NULL);
        nb += mj_contactBodyWeight(m, d, con, 1, bid+nb, NULL);

        // count non-zeros in merged chain
        if (!noDofs(m, bid, nb)) {
          // lazily allocate scratch chain for flex elements
          if (!chain) {
            mj_markStack(d);
            chain = mjSTACKALLOC(d, m->nv, int);
          }
          NV = jacSumCount(m, d, chain, nb, bid);
        }
      }
      if (!NV) {
        continue;
      }
    }

    // count according to friction type
    int dim = con->dim;
    if (dim == 1) {
      nc++;
      nnzc += NV;
    } else if (ispyramid) {
      nc += 2*(dim-1);
      nnzc += 2*(dim-1)*NV;
    } else {
      nc += dim;
      nnzc += dim*NV;
    }
  }

  if (nnz) {
    *nnz += nnzc;
  }

  if (chain) {
    mj_freeStack(d);
  }
  return nc;
}


// pre-count Y_rownnz, Y_rowadr, return total nonzeros nY
//   Y has the sparsity of J * inv(L'), where L is the Cholesky factor of M
//   rows in one supernode of J (J_rowsuper) have the same J pattern, hence the same Y pattern
static int countY(int* Y_rownnz, int* Y_rowadr, int nefc, int nv,
                  const int* J_rownnz, const int* J_rowadr, const int* J_colind,
                  const int* J_rowsuper,
                  const int* M_rownnz, const int* M_rowadr, const int* M_colind,
                  int* marker) {
  mju_fillInt(marker, -1, nv);

  Y_rowadr[0] = 0;
  for (int r=0; r < nefc; r++) {
    // same J pattern as the previous row: same count
    if (r > 0 && J_rowsuper[r-1] > 0) {
      Y_rownnz[r] = Y_rownnz[r-1];
      if (r < nefc - 1) {
        Y_rowadr[r+1] = Y_rowadr[r] + Y_rownnz[r];
      }
      continue;
    }

    int nnz = 0;  // nonzeros in row r of Y

    // traverse row r of J in reverse, count unique nonzeros
    int start = J_rowadr[r];
    int end = start + J_rownnz[r];
    for (int i=end-1; i >= start; i--) {
      int j = J_colind[i];

      // if dof j is marked, it was already counted by a child dof: skip it
      if (marker[j] == r) {
        continue;
      }

      // traverse row j of M, marking new unique nonzeros
      int nnzM = M_rownnz[j];
      int adrM = M_rowadr[j];
      for (int k=0; k < nnzM; k++) {
        int c = M_colind[adrM+k];
        if (marker[c] != r) {
          marker[c] = r;
          nnz++;
        }
      }
    }

    // update rownnz and rowadr
    Y_rownnz[r] = nnz;
    if (r < nefc - 1) {
      Y_rowadr[r+1] = Y_rowadr[r] + nnz;
    }
  }

  // total non-zeros in Y
  return Y_rowadr[nefc-1] + Y_rownnz[nefc-1];
}


// fill Y column indices and values from J, chaining up the pattern of M counted by
// countY; with Y == NULL, fill only the column indices (pattern-only)
static void fillY(mjtNum* Y, int* Y_colind,
                  const int* Y_rownnz, const int* Y_rowadr, int nefc,
                  const mjtNum* J, const int* J_rownnz, const int* J_rowadr,
                  const int* J_colind, const int* J_rowsuper,
                  const int* M_rownnz, const int* M_rowadr, const int* M_colind) {
  for (int r=0; r < nefc; r++) {
    // same J pattern as the previous row (J supernode): copy its Y pattern, then place the
    // values of J at their columns and 0 elsewhere, as the chain below does. The columns of J
    // are a subset of the columns of Y, both ascending
    if (r > 0 && J_rowsuper[r-1] > 0) {
      int nnz = Y_rownnz[r];
      int adr = Y_rowadr[r];
      mju_copyInt(Y_colind + adr, Y_colind + Y_rowadr[r-1], nnz);
      if (Y) {
        int adrJ = J_rowadr[r];
        int nnzJ = J_rownnz[r];
        int k = 0;
        for (int i=0; i < nnz; i++) {
          if (k < nnzJ && J_colind[adrJ + k] == Y_colind[adr + i]) {
            Y[adr + i] = J[adrJ + k++];
          } else {
            Y[adr + i] = 0;
          }
        }

        // all of J placed: SHOULD NOT OCCUR
        if (k != nnzJ) {
          mjERROR("J pattern not contained in Y pattern on row %d", r);
        }
      }
      continue;
    }

    // init row
    int end = Y_rowadr[r] + Y_rownnz[r];
    int adrJ = J_rowadr[r];
    int remainJ = J_rownnz[r];
    int nnzY = 0;

    // complete chain in reverse
    while (1) {
      // get previous dof in src and dst: the parent of the last added dof is the entry before
      // the diagonal in its row of M, none for simple dofs (diagonal rows)
      int prev_src = (remainJ > 0 ? J_colind[adrJ + remainJ - 1] : -1);
      int prev_dst = -1;
      if (nnzY > 0) {
        int j = Y_colind[end-nnzY];
        if (M_rownnz[j] > 1) {
          prev_dst = M_colind[M_rowadr[j] + M_rownnz[j] - 2];
        }
      }

      // both finished: break
      if (prev_src < 0 && prev_dst < 0) {
        break;
      }

      // add src
      else if (prev_src >= prev_dst) {
        nnzY++;
        remainJ--;
        Y_colind[end-nnzY] = prev_src;
        if (Y) {
          Y[end-nnzY] = J[adrJ+remainJ];
        }
      }

      // add dst
      else {
        nnzY++;
        Y_colind[end-nnzY] = prev_dst;
        if (Y) {
          Y[end-nnzY] = 0;
        }
      }
    }

    // compare with Y_rownnz: SHOULD NOT OCCUR
    if (nnzY != Y_rownnz[r]) {
      mjERROR("pre and post-count of Y_rownnz are not equal on row %d", r);
    }
  }
}


// max number of rows of one J supernode back-substituted together in backsubY
#define mjMAXYBATCH 8

// in-place sparse back-substitution:  Y <- Y * M^{-1/2}
//   work: dense scratch of size nv*mjMAXYBATCH, need not be initialized; if NULL, each row is
//   updated by sparse merges (mju_addToSclSparseInc)
//
// Each row of Y is scattered into work, back-substituted there with direct indexing, and gathered
// back. The pattern of a row of Y is closed under the ancestors of its dofs (countY), and every
// update of column j goes to the ancestors of j, so it lands on a column of the row: each element
// receives the same updates, in the same order and with the same arithmetic, as a sparse merge
// (mju_addToSclSparseInc) into the row would apply, and the result is the same bit for bit. Rows of
// one J supernode share the pattern of Y and are done together, up to mjMAXYBATCH at a time; each
// element still receives exactly its own sequence of operations, and a zero is skipped per row.
static void backsubY(mjtNum* restrict Y, const int* restrict Y_rownnz,
                     const int* restrict Y_rowadr, const int* restrict Y_colind,
                     const int* restrict J_rowsuper,
                     int nefc, const mjtNum* restrict qLD,
                     const int* restrict M_rownnz, const int* restrict M_rowadr,
                     const int* restrict M_colind, const mjtNum* restrict sqrtInvD,
                     mjtNum* restrict work) {
  // no scratch: sparse merges, one row at a time
  if (!work) {
    for (int r=0; r < nefc; r++) {
      int nnzY = Y_rownnz[r];
      int adrY = Y_rowadr[r];

      // Y(r,:) <- inv(L') * Y(r,:), exploit sparsity of input vector
      for (int i=adrY + nnzY-1; i >= adrY; i--) {
        mjtNum val = Y[i];
        if (val == 0) {
          continue;
        }
        int j = Y_colind[i];
        int adrM = M_rowadr[j];
        mju_addToSclSparseInc(Y + adrY, qLD + adrM,
                              nnzY, Y_colind + adrY,
                              M_rownnz[j]-1, M_colind + adrM, -val);
      }

      // Y(r,:) <- sqrt(inv(D)) * Y(r,:)
      for (int i=adrY; i < adrY + nnzY; i++) {
        int j = Y_colind[i];
        Y[i] *= sqrtInvD[j];
      }
    }
    return;
  }

  int ns;  // rows in the current batch, set in the loop
  for (int r=0; r < nefc; r += ns) {
    ns = mjMIN(1 + J_rowsuper[r], mjMAXYBATCH);
    int nnzY = Y_rownnz[r];
    const int* restrict ind = Y_colind + Y_rowadr[r];

    // one row: work[col]
    if (ns == 1) {
      mjtNum* restrict y = Y + Y_rowadr[r];
      for (int i=0; i < nnzY; i++) {
        work[ind[i]] = y[i];
      }

      // Y(r,:) <- inv(L') * Y(r,:), exploit sparsity of input vector
      for (int i=nnzY-1; i >= 0; i--) {
        int j = ind[i];
        mjtNum val = work[j];
        if (val == 0) {
          continue;
        }
        mjtNum scl = -val;
        int adrM = M_rowadr[j];
        int nnzM = M_rownnz[j] - 1;
        const int* restrict indM = M_colind + adrM;
        const mjtNum* restrict valM = qLD + adrM;
        for (int k=0; k < nnzM; k++) {
          work[indM[k]] += scl * valM[k];
        }
      }

      // Y(r,:) <- sqrt(inv(D)) * Y(r,:)
      for (int i=0; i < nnzY; i++) {
        int j = ind[i];
        y[i] = work[j] * sqrtInvD[j];
      }
      continue;
    }

    // ns rows with the same pattern: work[col*mjMAXYBATCH + s]
    for (int s=0; s < ns; s++) {
      const mjtNum* restrict y = Y + Y_rowadr[r+s];
      for (int i=0; i < nnzY; i++) {
        work[ind[i]*mjMAXYBATCH + s] = y[i];
      }
    }

    // Y(r+s,:) <- inv(L') * Y(r+s,:), all rows of the batch at once
    for (int i=nnzY-1; i >= 0; i--) {
      int j = ind[i];
      int adrM = M_rowadr[j];
      int nnzM = M_rownnz[j] - 1;
      if (nnzM <= 0) {
        continue;
      }
      const int* restrict indM = M_colind + adrM;
      const mjtNum* restrict valM = qLD + adrM;

      // scale per row, skip the rows whose value is zero
      mjtNum scl[mjMAXYBATCH];
      int allnz = 1;
      for (int s=0; s < ns; s++) {
        mjtNum val = work[j*mjMAXYBATCH + s];
        scl[s] = -val;
        allnz &= (val != 0);
      }
      if (allnz) {
        for (int k=0; k < nnzM; k++) {
          mjtNum* restrict w = work + indM[k]*mjMAXYBATCH;
          mjtNum q = valM[k];
          for (int s=0; s < ns; s++) {
            w[s] += scl[s] * q;
          }
        }
      } else {
        for (int s=0; s < ns; s++) {
          if (scl[s] == 0) {
            continue;
          }
          for (int k=0; k < nnzM; k++) {
            work[indM[k]*mjMAXYBATCH + s] += scl[s] * valM[k];
          }
        }
      }
    }

    // Y(r+s,:) <- sqrt(inv(D)) * Y(r+s,:)
    for (int s=0; s < ns; s++) {
      mjtNum* restrict y = Y + Y_rowadr[r+s];
      for (int i=0; i < nnzY; i++) {
        int j = ind[i];
        y[i] = work[j*mjMAXYBATCH + s] * sqrtInvD[j];
      }
    }
  }
}


//---------------------------- top-level API for constraint construction ---------------------------

// main driver: precount, allocate, instantiate constraints, compute diagApprox and,
// if non-metric, impedance
void mj_makeConstraint(const mjModel* m, mjData* d) {
  // clear sizes
  d->ne = d->nf = d->nl = d->nefc = d->nJ = d->nA = d->nY = 0;
  if (m->ncap) {
    // clear before re-allocating efc_force so vis cannot read stale tref with uninitialized forces
    mju_zero(d->ten_tref, m->ntendon);
  }

  // disabled: return
  if (mjDISABLED(mjDSBL_CONSTRAINT)) {
    return;
  }

  // precount sizes for constraint Jacobian matrices
  int* nnz = mj_isSparse(m) ? &(d->nJ) : NULL;
  int ne_allocated = countEquality(m, d, nnz);
  int nf_allocated = mj_instantiateFriction(m, d, 1, nnz);
  int nl_allocated = mj_instantiateLimit(m, d, 1, nnz);
  int nc_allocated = countContact(m, d, nnz);
  int nefc_allocated = ne_allocated + nf_allocated + nl_allocated + nc_allocated;
  if (!mj_isSparse(m)) {
    d->nJ = nefc_allocated * m->nv;
  }
  d->nefc = nefc_allocated;

  // allocate efc arrays on arena
  if (!arenaAllocEfc(m, d)) {
    return;
  }

  // clear tendon_efcadr
  mju_fillInt(d->tendon_efcadr, -1, m->ntendon);

  // reuse flex contact (tran, rot) between instantiateContact and diagApprox
  int need_diag = !mj_isMetric(m) || !mjENABLED(mjENBL_DIAGEXACT);
  mjtNum* con_diag = NULL;
  if (need_diag && m->nflex && d->ncon) {
    mj_markStack(d);
    con_diag = mjSTACKALLOC(d, 2*d->ncon, mjtNum);
  }

  // reset nefc for the instantiation functions, instantiate all elements of Jacobian
  d->nefc = 0;
  mj_instantiateEquality(m, d);
  mj_instantiateFriction(m, d, 0, NULL);
  mj_instantiateLimit(m, d, 0, NULL);
  instantiateContact(m, d, con_diag);

  // check sparse allocation
  if (mj_isSparse(m)) {
    if (d->ne != ne_allocated) {
      mjERROR("ne mis-allocation: found ne=%d but allocated %d", d->ne, ne_allocated);
    }

    if (d->nf != nf_allocated) {
      mjERROR("nf mis-allocation: found nf=%d but allocated %d", d->nf, nf_allocated);
    }

    if (d->nl != nl_allocated) {
      mjERROR("nl mis-allocation: found nl=%d but allocated %d", d->nl, nl_allocated);
    }

    // check that nefc was computed correctly
    if (d->nefc != nefc_allocated) {
      mjERROR("nefc mis-allocation: found nefc=%d but allocated %d", d->nefc, nefc_allocated);
    }

    // check that nJ was computed correctly
    if (d->nefc > 0) {
      int nJ = d->efc_J_rownnz[d->nefc - 1] + d->efc_J_rowadr[d->nefc - 1];
      if (d->nJ != nJ) {
        mjERROR("constraint Jacobian mis-allocation: found nJ=%d but allocated %d", nJ, d->nJ);
      }
    }
  } else if (d->nefc > nefc_allocated) {
    mjERROR("nefc under-allocation: found nefc=%d but allocated only %d", d->nefc, nefc_allocated);
  }

  // collect memory use statistics
  d->maxuse_con = mjMAX(d->maxuse_con, d->ncon);
  d->maxuse_efc = mjMAX(d->maxuse_efc, d->nefc);

  if (d->nefc) {
    // compute supernodes of J
    if (mj_isSparse(m)) {
      mju_superSparse(d->nefc, d->efc_J_rowsuper, d->efc_J_rownnz, d->efc_J_rowadr,
                      d->efc_J_colind);
    }

    // compute approximate diagonal; under the discrete integrator, scaling and impedance
    // follow at the actuation stage (mj_regularizeConstraint) once the solve metric is final
    if (need_diag) {
      diagApprox(m, d, con_diag);
    }
    if (!mj_isMetric(m)) {
      // compute KBIP, D, R, adjust diagA
      mj_makeImpedance(m, d);
    }
  }

  if (con_diag) {
    mj_freeStack(d);
  }
}


// symbolic phase of Y = J*M^{-1/2}: the sparsity pattern and its arena allocation.
// The pattern depends only on efc_J and the tree factor's pattern (M's), both fixed at
// the position stage, so this runs once per step in mj_projectConstraint
static void makeYSymbolic(const mjModel* m, mjData* d) {
  int nefc = d->nefc, nv = m->nv;

  // sparse: pre-counted pattern
  if (mj_isSparse(m)) {
    // arena-allocate Y rownnz and rowadr
    d->efc_Y_rownnz = mj_arenaAllocByte(d, sizeof(int) * nefc, _Alignof(int));
    d->efc_Y_rowadr = mj_arenaAllocByte(d, sizeof(int) * nefc, _Alignof(int));
    if (!d->efc_Y_rownnz || !d->efc_Y_rowadr) {
      cnstrFull(d);
      return;
    }

    // pre-count Y_rownnz, Y_rowadr, nY (total nonzeros)
    mj_markStack(d);
    int* marker = mjSTACKALLOC(d, nv, int);
    d->nY = countY(d->efc_Y_rownnz, d->efc_Y_rowadr, nefc, nv,
                   d->efc_J_rownnz, d->efc_J_rowadr, d->efc_J_colind, d->efc_J_rowsuper,
                   m->M_rownnz, m->M_rowadr, m->M_colind, marker);
    mj_freeStack(d);

    // arena-allocate values and column indices
    d->efc_Y = mj_arenaAllocByte(d, sizeof(mjtNum) * d->nY, _Alignof(mjtNum));
    d->efc_Y_colind = mj_arenaAllocByte(d, sizeof(int) * d->nY, _Alignof(int));
    if (!d->efc_Y || !d->efc_Y_colind) {
      cnstrFull(d);
      return;
    }

    // under discrete the numeric phase is deferred to the actuation stage, but
    // makeARSymbolic consumes the column indices now: fill the pattern here.
    // Classic integrators fill it in the numeric phase which follows immediately
    if (mj_isMetric(m)) {
      fillY(NULL, d->efc_Y_colind, d->efc_Y_rownnz, d->efc_Y_rowadr, nefc,
            NULL, d->efc_J_rownnz, d->efc_J_rowadr, d->efc_J_colind, d->efc_J_rowsuper,
            m->M_rownnz, m->M_rowadr, m->M_colind);
    }
  }

  // dense: one block
  else {
    d->nY = nefc * nv;
    d->efc_Y = mj_arenaAllocByte(d, sizeof(mjtNum) * d->nY, _Alignof(mjtNum));
    if (!d->efc_Y) {
      cnstrFull(d);
      return;
    }
  }
}


// numeric phase of Y = J*M^{-1/2}: refill values from J and backsubstitute against the
// current solve metric's factor; if flg_diagexact, overwrite efc_diagA with ||Y_i||^2.
// No allocation: safe to re-run at the actuation stage (mj_regularizeConstraint)
static void makeYNumeric(const mjModel* m, mjData* d, int flg_diagexact) {
  int nefc = d->nefc, nv = m->nv;

  // symbolic phase did not run (option flags changed mid-step): nothing to fill
  if (!d->efc_Y) {
    return;
  }

  mj_markStack(d);

  // factor of the solve metric: the qH backbone under discrete, else qLD. The backbone is
  // all the dual solvers see: under PGS the coupling classes are excluded from the metric
  // (mj_effCouplings) so the backbone IS the metric; flex is rejected (mj_checkDiscrete);
  // under a primal solver without mjENBL_PRIMALNOSLIP the noslip post-pass consumes this AR as an
  // approximation
  const mjtNum* factor = d->qLD;
  if (mj_effUseQH(d)) {
    factor = d->qH;
  }

  // inverse square root of D from the metric factor's LDL decomposition
  mjtNum* sqrtInvD = mjSTACKALLOC(d, nv, mjtNum);
  for (int i=0; i < nv; i++) {
    int diag = m->M_rowadr[i] + m->M_rownnz[i] - 1;
    sqrtInvD[i] = 1 / mju_sqrt(factor[diag]);
  }

  // sparse Y = backsubM2(J')'
  if (mj_isSparse(m)) {
    // fill in Y column indices, copy values from J (reconstructs every slot: re-entrant)
    fillY(d->efc_Y, d->efc_Y_colind, d->efc_Y_rownnz, d->efc_Y_rowadr, nefc,
          d->efc_J, d->efc_J_rownnz, d->efc_J_rowadr, d->efc_J_colind, d->efc_J_rowsuper,
          m->M_rownnz, m->M_rowadr, m->M_colind);

    // in-place sparse back-substitution:  Y <- Y * M^-1/2, with dense scratch if the stack has
    // room for it (the result is the same either way)
    mjtNum* work = NULL;
    if (mj_stackBytesAvailable(d) >=
        mj_stackBytes(sizeof(mjtNum) * nv * mjMAXYBATCH, _Alignof(mjtNum))) {
      work = mjSTACKALLOC(d, nv * mjMAXYBATCH, mjtNum);
    }
    backsubY(d->efc_Y, d->efc_Y_rownnz, d->efc_Y_rowadr,
             d->efc_Y_colind, d->efc_J_rowsuper, nefc,
             factor, m->M_rownnz, m->M_rowadr, m->M_colind, sqrtInvD, work);

    // overwrite diagA with exact diagonal: diagA[i] = ||Y_i||^2
    if (flg_diagexact) {
      for (int i=0; i < nefc; i++) {
        int adr = d->efc_Y_rowadr[i];
        int nnz = d->efc_Y_rownnz[i];
        d->efc_diagA[i] = mju_dot(d->efc_Y+adr, d->efc_Y+adr, nnz);
      }
    }
  }

  // dense Y = backsubM2(J')'
  else {
    mj_solveM2_impl(d->efc_Y, d->efc_J, sqrtInvD, factor, m->nv, nefc,
                    m->M_rownnz, m->M_rowadr, m->M_colind, m->dof_simplenum);

    // overwrite diagA with exact diagonal: diagA[i] = ||Y_i||^2
    if (flg_diagexact) {
      for (int i=0; i < nefc; i++) {
        d->efc_diagA[i] = mju_dot(d->efc_Y+i*nv, d->efc_Y+i*nv, nv);
      }
    }
  }

  mj_freeStack(d);
}


// symbolic phase of AR = Y*Y' + diag(R): the sparsity pattern and its arena allocation.
// The pattern depends only on Y's pattern, so this runs once per step in
// mj_projectConstraint, after makeYSymbolic
static void makeARSymbolic(const mjModel* m, mjData* d) {
  int nefc = d->nefc, nv = m->nv;

  // sparse: symbolic square from Y's pattern
  if (mj_isSparse(m)) {
    // Y supernodes are identical to J supernodes
    const int* Y_rowsuper = d->efc_J_rowsuper;

    mj_markStack(d);

    // Y transposed, pattern and row supernodes
    int* YT_rownnz = mjSTACKALLOC(d, nv, int);
    int* YT_rowadr = mjSTACKALLOC(d, nv, int);
    int* YT_colind = mjSTACKALLOC(d, d->nY, int);
    int* YT_rowsuper = mjSTACKALLOC(d, nv, int);
    mju_transposeSparse(NULL, NULL, nefc, nv,
                        YT_rownnz, YT_rowadr, YT_colind, YT_rowsuper,
                        d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper);

    // allocate AR row nonzeros and addresses on arena
    d->efc_AR_rownnz = mj_arenaAllocByte(d, sizeof(int) * nefc, _Alignof(int));
    d->efc_AR_rowadr = mj_arenaAllocByte(d, sizeof(int) * nefc, _Alignof(int));
    if (!d->efc_AR_rownnz || !d->efc_AR_rowadr) {
      cnstrFull(d);
      mj_freeStack(d);
      return;
    }

    int* diagind = mjSTACKALLOC(d, nefc, int);
    d->nA = mju_sqrMatTDSparseSymbolic(
        d->efc_AR_rownnz, d->efc_AR_rowadr, NULL, diagind,
        nv, nefc, YT_rownnz, YT_rowadr, YT_colind, YT_rowsuper,
        d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper, d);

    // allocate A values and column indices on arena
    d->efc_AR = mj_arenaAllocByte(d, sizeof(mjtNum) * d->nA, _Alignof(mjtNum));
    d->efc_AR_colind = mj_arenaAllocByte(d, sizeof(int) * d->nA, _Alignof(int));
    if (!d->efc_AR || !d->efc_AR_colind) {
      cnstrFull(d);
      mj_freeStack(d);
      return;
    }

    // A = Y * Y': symbolic phase
    mju_sqrMatTDSparseSymbolic(
        d->efc_AR_rownnz, d->efc_AR_rowadr, d->efc_AR_colind, diagind,
        nv, nefc, YT_rownnz, YT_rowadr, YT_colind, YT_rowsuper,
        d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper, d);

    mj_freeStack(d);
  }

  // dense: one block
  else {
    d->nA = nefc * nefc;
    d->efc_AR = mj_arenaAllocByte(d, sizeof(mjtNum) * d->nA, _Alignof(mjtNum));
    if (!d->efc_AR) {
      cnstrFull(d);
      return;
    }
  }
}


// numeric phase of AR = Y*Y' + diag(R), into the pattern laid down by the symbolic
// phase. No allocation: safe to re-run at the actuation stage (mj_regularizeConstraint)
static void makeARNumeric(const mjModel* m, mjData* d) {
  int nefc = d->nefc, nv = m->nv;

  // symbolic phase did not run (option flags changed mid-step): nothing to fill
  if (!d->efc_AR) {
    return;
  }

  mj_markStack(d);

  // sparse
  if (mj_isSparse(m)) {
    // Y supernodes are identical to J supernodes
    const int* Y_rowsuper = d->efc_J_rowsuper;

    // construct Y transposed
    int* YT_rownnz = mjSTACKALLOC(d, nv, int);
    int* YT_rowadr = mjSTACKALLOC(d, nv, int);
    int* YT_colind = mjSTACKALLOC(d, d->nY, int);
    mjtNum* YT = mjSTACKALLOC(d, d->nY, mjtNum);
    mju_transposeSparse(YT, d->efc_Y, nefc, nv,
                        YT_rownnz, YT_rowadr, YT_colind, NULL,
                        d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper);

    // diagonal positions, recovered from the stored pattern (rows are sorted)
    int* diagind = mjSTACKALLOC(d, nefc, int);
    for (int i=0; i < nefc; i++) {
      int adr = d->efc_AR_rowadr[i];
      int end = adr + d->efc_AR_rownnz[i];
      while (adr < end && d->efc_AR_colind[adr] < i) {
        adr++;
      }
      diagind[i] = adr;
    }

    // A = Y * Y': numeric phase
    mju_sqrMatTDSparseNumeric(
        d->efc_AR, nefc, d->efc_AR_rownnz, d->efc_AR_rowadr,
        d->efc_AR_colind, diagind, YT, YT_rownnz, YT_rowadr,
        YT_colind, d->efc_Y, d->efc_Y_rownnz, d->efc_Y_rowadr,
        d->efc_Y_colind, Y_rowsuper, NULL, d);

    // AR = A + diag(R)
    for (int i=0; i < nefc; i++) {
      d->efc_AR[diagind[i]] += d->efc_R[i];
    }
  }

  // dense
  else {
    // construct YT on stack
    mjtNum* YT = mjSTACKALLOC(d, nv*nefc, mjtNum);
    mju_transpose(YT, d->efc_Y, nefc, nv);

    // AR = Y * Y'
    mju_sqrMatTD(d->efc_AR, YT, NULL, nv, nefc);

    // add R to diagonal of AR
    for (int r=0; r < nefc; r++) {
      d->efc_AR[r*(nefc+1)] += d->efc_R[r];
    }
  }

  mj_freeStack(d);
}


// AR = Y*Y' + diag(R), symbolic and numeric phase in one call, sparse: used where both phases
// run together (classic integrators). The symbolic phase is that of makeARSymbolic, with the same
// arena and stack allocations in the same order. The numeric phase then reuses its transposed
// pattern of Y and its diagonal positions, instead of transposing Y again and scanning each row
// of AR for its diagonal, and gives the values of makeARNumeric. It runs only if the stack has
// room for all it needs while the pattern is still on it; otherwise makeARNumeric runs instead,
// so that a model short of memory behaves exactly as before
static void makeARSparse(const mjModel* m, mjData* d) {
  int nefc = d->nefc, nv = m->nv;

  // Y supernodes are identical to J supernodes
  const int* Y_rowsuper = d->efc_J_rowsuper;

  mj_markStack(d);

  // Y transposed, pattern and row supernodes
  int* YT_rownnz = mjSTACKALLOC(d, nv, int);
  int* YT_rowadr = mjSTACKALLOC(d, nv, int);
  int* YT_colind = mjSTACKALLOC(d, d->nY, int);
  int* YT_rowsuper = mjSTACKALLOC(d, nv, int);
  mju_transposeSparse(NULL, NULL, nefc, nv,
                      YT_rownnz, YT_rowadr, YT_colind, YT_rowsuper,
                      d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper);

  // allocate AR row nonzeros and addresses on arena
  d->efc_AR_rownnz = mj_arenaAllocByte(d, sizeof(int) * nefc, _Alignof(int));
  d->efc_AR_rowadr = mj_arenaAllocByte(d, sizeof(int) * nefc, _Alignof(int));
  if (!d->efc_AR_rownnz || !d->efc_AR_rowadr) {
    cnstrFull(d);
    mj_freeStack(d);
    return;
  }

  int* diagind = mjSTACKALLOC(d, nefc, int);
  d->nA = mju_sqrMatTDSparseSymbolic(
      d->efc_AR_rownnz, d->efc_AR_rowadr, NULL, diagind,
      nv, nefc, YT_rownnz, YT_rowadr, YT_colind, YT_rowsuper,
      d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper, d);

  // allocate A values and column indices on arena
  d->efc_AR = mj_arenaAllocByte(d, sizeof(mjtNum) * d->nA, _Alignof(mjtNum));
  d->efc_AR_colind = mj_arenaAllocByte(d, sizeof(int) * d->nA, _Alignof(int));
  if (!d->efc_AR || !d->efc_AR_colind) {
    cnstrFull(d);
    mj_freeStack(d);
    return;
  }

  // A = Y * Y': symbolic phase, with the diagonal positions
  mju_sqrMatTDSparseSymbolic(
      d->efc_AR_rownnz, d->efc_AR_rowadr, d->efc_AR_colind, diagind,
      nv, nefc, YT_rownnz, YT_rowadr, YT_colind, YT_rowsuper,
      d->efc_Y_rownnz, d->efc_Y_rowadr, d->efc_Y_colind, Y_rowsuper, d);

  // no room for the values of Y transposed and the numeric phase next to the pattern: separate
  // numeric phase, exactly as without this function
  size_t need = mj_stackBytes(sizeof(mjtNum) * d->nY, _Alignof(mjtNum)) +
                mj_stackBytes(sizeof(int) * nv, _Alignof(int)) +
                mju_sqrMatTDSparseNumericStackBytes(nefc);
  if (mj_stackBytesAvailable(d) < need) {
    mj_freeStack(d);
    makeARNumeric(m, d);
    return;
  }

  // values of Y transposed, into the pattern above: rows of Y in ascending order, as
  // mju_transposeSparse places them
  mjtNum* YT = mjSTACKALLOC(d, d->nY, mjtNum);
  int* cursor = mjSTACKALLOC(d, nv, int);
  mju_copyInt(cursor, YT_rowadr, nv);
  for (int r=0; r < nefc; r++) {
    int adr = d->efc_Y_rowadr[r];
    int end = adr + d->efc_Y_rownnz[r];
    for (int i=adr; i < end; i++) {
      YT[cursor[d->efc_Y_colind[i]]++] = d->efc_Y[i];
    }
  }

  // an empty row has no diagonal (-1): use the position makeARNumeric's scan finds for it
  for (int i=0; i < nefc; i++) {
    if (diagind[i] < 0) {
      diagind[i] = d->efc_AR_rowadr[i];
    }
  }

  // A = Y * Y': numeric phase
  mju_sqrMatTDSparseNumeric(
      d->efc_AR, nefc, d->efc_AR_rownnz, d->efc_AR_rowadr,
      d->efc_AR_colind, diagind, YT, YT_rownnz, YT_rowadr,
      YT_colind, d->efc_Y, d->efc_Y_rownnz, d->efc_Y_rowadr,
      d->efc_Y_colind, Y_rowsuper, NULL, d);

  // AR = A + diag(R)
  for (int i=0; i < nefc; i++) {
    d->efc_AR[diagind[i]] += d->efc_R[i];
  }

  mj_freeStack(d);
}


// compute efc_Y, optionally efc_diagA, optionally efc_AR
void mj_projectConstraint(const mjModel* m, mjData* d) {
  int nefc = d->nefc;

  // nothing to do
  if (!nefc) {
    return;
  }

  int isDual = mj_isDual(m);
  int diagexact = mjENABLED(mjENBL_DIAGEXACT);

  // under the discrete integrator the numeric phase runs at the actuation stage
  // (mj_regularizeConstraint), against the final effective metric. The patterns are
  // position-stage facts, so their symbolic phase and arena allocation happen here:
  // the arena's contract is that all allocation is position-stage, which keeps
  // re-evaluation from the velocity stage on (mj_forwardSkip, finite differences)
  // allocation-free
  if (mj_isMetric(m)) {
    if (isDual || diagexact) {
      makeYSymbolic(m, d);
      if (isDual && d->nefc) {
        makeARSymbolic(m, d);
      }
    }
    return;
  }

  // compute Y = J*M^{-1/2}; overwrite diagApprox if diagexact
  if (isDual || diagexact) {
    makeYSymbolic(m, d);
    if (d->nefc) {
      makeYNumeric(m, d, diagexact);
    }
  }

  // recompute impedance from exact diagonal
  if (diagexact && d->nefc) {
    mj_makeImpedance(m, d);

    // re-gather island D/R
    refreshIslandDR(d, d->nefc);
  }

  // assemble AR for dual solver
  if (isDual && d->nefc) {
    if (mj_isSparse(m)) {
      makeARSparse(m, d);
    } else {
      makeARSymbolic(m, d);
      if (d->nefc) {
        makeARNumeric(m, d);
      }
    }
  }
}


// add relative surface velocity of contacts to contact rows of efc_vel
static void addSurfaceVel(const mjModel* m, mjData* d) {
  // no surface velocity: quick return
  if (!m->flg_surfacevel) {
    return;
  }

  int ispyramid = mj_isPyramidal(m);
  int ncon = d->ncon;

  // loop over contacts, add surface velocity to efc_vel
  for (int i=0; i < ncon; i++) {
    // get contact, skip excluded or frictionless
    const mjContact* con = d->contact + i;
    if (con->efc_address < 0 || con->dim <= 1) {
      continue;
    }

    // skip contact with no surface velocity
    const mjtNum* sv = con->surfacevel;
    if (!sv[0] && !sv[1] && !sv[2]) {
      continue;
    }

    // add to contact rows: (tangent1, tangent2, spin) map to directions k = 1, 2, 3
    int adr = con->efc_address, n = mjMIN(con->dim, 4);
    if (!ispyramid) {
      for (int k=1; k < n; k++) {
        d->efc_vel[adr+k] += sv[k-1];
      }
    } else {
      for (int k=1; k < n; k++) {
        mjtNum mu = con->friction[k-1];
        d->efc_vel[adr + 2*(k-1)]     += mu*sv[k-1];
        d->efc_vel[adr + 2*(k-1) + 1] -= mu*sv[k-1];
      }
    }
  }
}


// bias aref of adhesive contact rows: makes the compression branch of the net
// force-penetration curve independent of adhesion (exact translated-cone semantics)
static void mj_adhesionRef(const mjModel* m, mjData* d) {
  // no adhesion on any geom, pair, or 0D flex: quick return
  if (!m->flg_adhesion) {
    return;
  }

  int ispyramid = mj_isPyramidal(m), ncon = d->ncon;

  for (int i=0; i < ncon; i++) {
    const mjContact* con = d->contact + i;
    if (!con->adhesion || con->efc_address < 0) {
      continue;
    }

    int adr = con->efc_address, dim = con->dim;
    if (dim == 1 || !ispyramid) {
      // normal row
      d->efc_aref[adr] += d->efc_R[adr] * con->adhesion;
    } else {
      // pyramid rows: the normal decomposes equally over the 2*(dim-1) edges
      mjtNum edge = con->adhesion / (2*(dim-1));
      for (int j=0; j < 2*(dim-1); j++) {
        d->efc_aref[adr+j] += d->efc_R[adr+j] * edge;
      }
    }
  }
}


// compute efc_vel
void mj_velocityConstraint(const mjModel* m, mjData* d) {
  mj_mulJacVec(m, d, d->efc_vel, d->qvel);
  addSurfaceVel(m, d);
}


// compute efc_vel, efc_aref
void mj_referenceConstraint(const mjModel* m, mjData* d) {
  int nefc = d->nefc;
  const mjtNum* KBIP = d->efc_KBIP;
  int metric = mj_isMetric(m);
  mjtNum h = m->opt.timestep;

  // compute efc_vel
  mj_velocityConstraint(m, d);

  // compute aref = -B*vel - K*I*(pos-margin). Under the discrete integrator the row's spring-damper
  // is treated implicitly (backward Euler on the row): evaluated at the end-of-step state,
  // the position transported by h*vel
  mjtNum shift = metric ? h : 0;
  for (int i=0; i < nefc; i++) {
    const mjtNum* kbip = KBIP + 4*i;
    d->efc_aref[i] = -kbip[1]*d->efc_vel[i]
                     -kbip[0]*kbip[2]*(d->efc_pos[i]-d->efc_margin[i] + shift*d->efc_vel[i]);
  }

  // implicit rows: divide by the factor which scaled the row weight in mj_makeImpedance;
  // weight and reference are one identity, neither is valid alone
  if (metric) {
    int ne = d->ne;

    // subtract Jdot*v with the chord-consistent midpoint factor (1 + 1/f)/2;
    // use a zeroed buffer to avoid cancellation against stiff rows and f*jdv overflow
    if (ne > 0) {
      mj_markStack(d);
      mjtNum* jdv = mjSTACKALLOC(d, ne, mjtNum);
      mju_zero(jdv, ne);
      mj_Jdotv(m, d, jdv);  // stores -Jdot*v
      for (int i=0; i < ne; i++) {
        mjtNum f = implicitFactor(KBIP + 4*i, h);
        d->efc_aref[i] /= f;
        if (jdv[i] != 0) {
          d->efc_aref[i] += jdv[i] * (1 + 1/f) / 2;
        }
      }
      mj_freeStack(d);
    }

    for (int i=ne; i < nefc; i++) {
      d->efc_aref[i] /= implicitFactor(KBIP + 4*i, h);
    }
  }

  // subtract Jdot*v correction for connect/weld equality constraints
  else if (d->ne > 0) {
    mj_Jdotv(m, d, d->efc_aref);
  }

  // bias adhesive contact rows: a force offset (D*R*edge = edge), independent of the row factor,
  // so it is added after the division
  mj_adhesionRef(m, d);
}


//---------------------------- capstan friction block solver ---------------------------------------

// active-set codes of a capstan bend
enum {
  mjCAPFREE = 0,                   // jump strictly inside its ratio bounds
  mjCAPUP   = 1,                   // T_{k+1} = e^beta T_k
  mjCAPLO   = 2,                   // T_{k+1} = e^-beta T_k
  mjCAPEQ   = 3                    // zero angle: T_{k+1} = T_k
};


// bend exponents are clamped at about -log(epsilon), so that e^beta cannot overflow; this is exact
// to rounding for tensionref "mean", and caps the tension ratio across a bend at e^mjCAPBETAMAX for
// "first" and "last" (MuJoCo Warp uses 16, capstan.BETA_MAX)
#ifdef mjUSESINGLE
  #define mjCAPBETAMAX 16.0f
#else
  #define mjCAPBETAMAX 36.0
#endif


// exp(b) - 1 without cancellation
static mjtNum capstanExpm1(mjtNum b) {
#ifdef mjUSESINGLE
  return expm1f(b);
#else
  return expm1(b);
#endif
}


// ratios minus one of a bend: up = e^beta - 1, dn = e^-beta - 1 (0 for zero angle), em = e^-beta
static void capstanRatios(int M, const mjtNum* beta, mjtNum* up, mjtNum* dn, mjtNum* em) {
  for (int k=0; k < M; k++) {
    up[k] = beta[k] > 0 ? capstanExpm1(beta[k]) : 0;
    dn[k] = beta[k] > 0 ? capstanExpm1(-beta[k]) : 0;
    em[k] = 1 / (1 + up[k]);
  }
}


// ratio minus one of a linked bend
static mjtNum capstanGain(int code, mjtNum up, mjtNum dn) {
  return code == mjCAPUP ? up : (code == mjCAPLO ? dn : 0);
}


// tension basis of a face: tensions joined by linked bends are T_g = tau_c*u_g in cluster c, with
//  u the products of the tension ratios, scaled to 1 at the largest tension of each cluster (kept
//  below 1e30 while building, so that float does not overflow)
static void capstanBasis(int M, const int* sig, const mjtNum* up, const mjtNum* em, mjtNum* u) {
  int linked = 0;
  for (int k=0; k < M; k++) {
    linked |= sig[k] == mjCAPUP || sig[k] == mjCAPLO;
  }
  for (int g=0; g <= M; g++) {
    u[g] = 1;
  }
  if (!linked) {
    return;
  }

  int g0 = 0;
  for (int k=0; k <= M; k++) {
    // end of a cluster: scale to 1 at its largest tension
    if (k == M || sig[k] == mjCAPFREE) {
      mjtNum top = 0;
      for (int g=g0; g <= k; g++) {
        top = mju_max(top, u[g]);
      }
      if (top != 1) {
        mjtNum inv = 1 / top;
        for (int g=g0; g <= k; g++) {
          u[g] *= inv;
        }
      }
      g0 = k + 1;
      continue;
    }

    // linked bend: ratio e^beta, e^-beta or 1
    u[k+1] = sig[k] == mjCAPUP ? u[k]*(1 + up[k]) :
             sig[k] == mjCAPLO ? u[k]*em[k] : u[k];
    if (u[k+1] > (mjtNum)1e30) {
      for (int g=g0; g <= k + 1; g++) {
        u[g] *= (mjtNum)1e-30;
      }
    }
  }
}


// inward Riccati sweep along an unweighted tail toward the anchor cluster
//  sgn = +1 sweeps left side start..end-1 forward; sgn = -1 sweeps right side start..end+1 backward
static void capstanSweepTailIn(int start, int end, int sgn, const int* sig, const mjtNum* up,
                               const mjtNum* dn, const mjtNum* R, const mjtNum* x,
                               const mjtNum* u, mjtNum* phi, mjtNum* psi, mjtNum* rho,
                               mjtNum* A_out, mjtNum* B_out) {
  mjtNum A = 0, B = 0;
  for (int k=start; k != end; k += sgn) {
    if (sig[k] == mjCAPFREE) {
      mjtNum a = u[sgn > 0 ? k : k+1], b = u[sgn > 0 ? k+1 : k];
      mjtNum D = R[k]*a*a + A, inv = 1 / (D > 0 ? D : mjMINVAL);
      mjtNum An = R[k]*b*b*A*inv;
      mjtNum Bn = b*(sgn > 0 ? R[k]*a*B + x[k]*A : R[k]*a*B - x[k]*A)*inv;
      phi[k] = R[k]*a*b*inv;
      psi[k] = sgn > 0 ? b*A*inv : -b*A*inv;
      rho[k] = (sgn > 0 ? x[k]*a - B : -(x[k]*a + B))*inv;
      A = An;
      B = Bn;
    } else {
      mjtNum d = capstanGain(sig[k], up[k], dn[k])*u[k];
      A += R[k]*d*d;
      B += x[k]*d;
    }
  }
  *A_out = A;
  *B_out = B;
}


// outward recovery sweep along an unweighted tail away from the anchor cluster
//  sgn = +1 sweeps left side downward; sgn = -1 sweeps right side upward; returns 1 if all finite
static int capstanSweepTailOut(int start, int end, int sgn, mjtNum tau, const int* sig,
                               const mjtNum* up, const mjtNum* dn, const mjtNum* u,
                               const mjtNum* phi, const mjtNum* psi, const mjtNum* rho,
                               mjtNum* T, mjtNum* f) {
  for (int k=start; k != end; k -= sgn) {
    int next = sgn > 0 ? k : k + 1;
    if (sig[k] == mjCAPFREE) {
      f[k] = sgn > 0 ? psi[k]*tau - u[k]*rho[k] : psi[k]*tau + u[k+1]*rho[k];
      int diff = u[k] == 1 && u[k+1] == 1 && (sgn > 0 ? psi[k] <= 0.5f : psi[k] >= -0.5f);
      tau = diff ? (sgn > 0 ? tau - f[k] : tau + f[k]) : phi[k]*tau + rho[k];
    } else {
      f[k] = capstanGain(sig[k], up[k], dn[k])*u[k]*tau;
    }
    T[next] = tau*u[next];
    if (!isfinite(f[k]) || !isfinite(T[next])) {
      return 0;
    }
  }
  return 1;
}


// preparation and direct solve for non-root or small-weight capstanFace inputs: runs whenever
//  w[0]*u[0] < wmin (every face solve for tensionref="last" where w[0] == 0, interior anchors,
//  or deeply attenuated root weights); rescales wu = w*u/wumax when wumax < wmin so det does not
//  underflow (*scaled_out = 1), and solves directly if all nonzero weights lie in a single
//  non-root cluster (avoiding cancellation down a free tail when |x| >> c);
//  returns 1 if solved, 0 to run the general sweep, -1 on underflow/overflow
static int capstanFaceAnchored(int M, const int* sig, const mjtNum* up, const mjtNum* dn,
                               const mjtNum* w, mjtNum c, mjtNum wmin, const mjtNum* R,
                               const mjtNum* x, const mjtNum* u, mjtNum* wu, mjtNum* cs_out,
                               int* scaled_out, mjtNum* T, mjtNum* f, mjtNum* nu) {
  wu[0] = w[0]*u[0];
  mjtNum wumax = wu[0];
  int wlo = wu[0] > 0 ? 0 : M + 1, whi = wu[0] > 0 ? 0 : -1;
  for (int g=1; g <= M; g++) {
    wu[g] = w[g]*u[g];
    if (wu[g] > 0) {
      if (g < wlo) {
        wlo = g;
      }
      whi = g;
      wumax = mju_max(wumax, wu[g]);
    }
  }
  if (wumax <= 0) {
    return -1;
  }
  mjtNum cs = c;
  int scaled = 0;
  if (wumax < wmin) {
    for (int g=0; g <= M; g++) {
      wu[g] /= wumax;
    }
    cs = c / wumax;
    if (!isfinite(cs)) {
      return -1;
    }
    scaled = 1;
  }
  *cs_out = cs;
  *scaled_out = scaled;
  if (wlo <= 0) {
    return 0;
  }
  for (int k=wlo; k < whi; k++) {
    if (sig[k] == mjCAPFREE) {
      return 0;
    }
  }
  int g0 = wlo, g1 = whi;
  while (g0 > 0 && sig[g0-1] != mjCAPFREE) {
    g0--;
  }
  while (g1 < M && sig[g1] != mjCAPFREE) {
    g1++;
  }
  if (g0 <= 0) {
    return 0;
  }

  mjtNum phi[mjMAXCAPBEND], psi[mjMAXCAPBEND], rho[mjMAXCAPBEND];
  mjtNum wsum = 0;
  for (int g=g0; g <= g1; g++) {
    wsum += wu[g];
  }
  mjtNum tauc = cs / wsum;
  if (!isfinite(tauc)) {
    return -1;
  }

  // left side 0..g0-1: forward sweep toward cluster g0
  mjtNum Al, Bl;
  capstanSweepTailIn(0, g0, 1, sig, up, dn, R, x, u, phi, psi, rho, &Al, &Bl);

  // anchor cluster g0..g1
  mjtNum Ac = 0, Bc = 0;
  for (int g=g0; g <= g1; g++) {
    T[g] = tauc*u[g];
  }
  for (int k=g0; k < g1; k++) {
    mjtNum d = capstanGain(sig[k], up[k], dn[k])*u[k];
    f[k] = d*tauc;
    if (!isfinite(f[k])) {
      return -1;
    }
    Ac += R[k]*d*d;
    Bc += x[k]*d;
  }

  // right side g1..M-1: backward sweep toward cluster g1
  mjtNum Ar, Br;
  capstanSweepTailIn(M - 1, g1 - 1, -1, sig, up, dn, R, x, u, phi, psi, rho, &Ar, &Br);

  *nu = ((Al + Ac + Ar)*tauc + (Bl + Bc + Br)) / wsum;
  if (!isfinite(*nu)) {
    return -1;
  }

  // outward sweeps from anchor cluster (skip tau +- f when |psi| > 0.5 to avoid cancellation)
  if (!capstanSweepTailOut(g0 - 1, -1, 1, tauc, sig, up, dn, u, phi, psi, rho, T, f) ||
      !capstanSweepTailOut(g1, M, -1, tauc, sig, up, dn, u, phi, psi, rho, T, f)) {
    return -1;
  }
  return 1;
}


// solve the 2x2 root system A*tau + E*nu = -B, sb*tau + se*nu = r2 (A, sb, se >= 0, E = -sb <= 0);
//  solves directly when se = 0 so small sb never squares and underflows, and falls back to a
//  row-scaled solve when det = A*se - E*sb or a numerator underflows or overflows
static int capstanFaceRoot(mjtNum A, mjtNum B, mjtNum E, mjtNum sb, mjtNum se, mjtNum r2,
                           mjtNum det, mjtNum* tau_out, mjtNum* nu_out) {
  mjtNum tau = 0, nu = 0;
  if (se == 0) {
    tau = r2 / sb;
    nu = (-B - A*tau) / E;
  } else {
    int need_scale = !(det > 0 && isfinite(det));
    if (!need_scale) {
      tau = (-B*se - E*r2) / det;
      nu = (A*r2 + sb*B) / det;
      need_scale = !isfinite(tau) || !isfinite(nu);
    }
    if (need_scale) {
      // row-scaled 2x2 solve when A*se - E*sb or a numerator underflows or overflows
      mjtNum s0 = mju_max(A, -E), s1 = mju_max(sb, se);
      mjtNum a0 = A / s0, e0 = E / s0, b0 = -B / s0;
      mjtNum b1 = sb / s1, e1 = se / s1, r1 = r2 / s1;
      mjtNum dets = a0*e1 - e0*b1;
      tau = (b0*e1 - e0*r1) / dets;
      nu = (a0*r1 - b1*b0) / dets;
    }
  }
  if (!isfinite(tau) || !isfinite(nu)) {
    return 0;
  }
  *tau_out = tau;
  *nu_out = nu;
  return 1;
}


// forward sensitivity sweep s* = sum_k w_k u_k dtau_k/d(1, tau0, nu); sb_out/se_out are optional
static void capstanFaceForward(int M, const int* sig, const mjtNum* w, const mjtNum* u,
                               const mjtNum* wu, int scaled, const mjtNum* phi,
                               const mjtNum* psi, const mjtNum* rho, const mjtNum* eps,
                               mjtNum* sa_out, mjtNum* samax_out,
                               mjtNum* sb_out, mjtNum* se_out) {
  mjtNum a = 0, b = 1, e = 0, sa = 0, samax = 0, sb = scaled ? wu[0] : w[0]*u[0], se = 0;
  for (int k=0; k < M; k++) {
    if (sig[k] == mjCAPFREE) {
      int diff = u[k] == 1 && u[k+1] == 1 && mju_abs(psi[k]) <= 0.5f;
      a = diff ? a + (psi[k]*a + rho[k]) : phi[k]*a + rho[k];
      if (sb_out) {
        b = diff ? b + psi[k]*b : phi[k]*b;
        e = diff ? e + (psi[k]*e + eps[k]) : phi[k]*e + eps[k];
      }
    }
    mjtNum wuk = scaled ? wu[k+1] : w[k+1]*u[k+1];
    sa += wuk*a;
    samax += mju_abs(wuk*a);
    if (sb_out) {
      sb += wuk*b;
      se += wuk*e;
    }
  }
  *sa_out = sa;
  *samax_out = samax;
  if (sb_out) {
    *sb_out = sb;
    *se_out = se;
  }
}


// minimizer on a face of the capstan block: T0, jumps f, multiplier nu of w.T = c, in the cluster
//  scales tau of the face basis u (all coefficients stay bounded for any ratios)
//  backward: tail value V(tau) = A tau^2/2 + (B + nu E) tau of the cluster of tension k, and across
//  a free bend k: tau_next = phi tau + rho + nu eps, jump f_k = psi tau + u_{k+1} (rho + nu eps);
//  writes the basis u, and when tiny weights are rescaled sets *scaled_out = 1 with wu = w*u/wscale
//  (leaving nu scaled by wscale); otherwise *scaled_out = 0 so callers use w directly and preserve
//  exact float32 multiplication order on subnormal u; returns 1 on success, 0 on under/overflow
static int capstanFace(int M, const int* sig, const mjtNum* up, const mjtNum* dn,
                       const mjtNum* em, const mjtNum* w, mjtNum c, const mjtNum* R,
                       const mjtNum* x, mjtNum* T, mjtNum* f, mjtNum* nu, mjtNum* u,
                       mjtNum* wu, int* scaled_out) {
#ifdef mjUSESINGLE
  const mjtNum wmin = 1e-4f;
#else
  const mjtNum wmin = 1e-12;
#endif
  mjtNum phi[mjMAXCAPBEND], psi[mjMAXCAPBEND], rho[mjMAXCAPBEND], eps[mjMAXCAPBEND];
  mjtNum inva[mjMAXCAPBEND];
  capstanBasis(M, sig, up, em, u);

  mjtNum cs = c, wu0 = w[0]*u[0];
  int scaled = 0;
  if (wu0 < wmin) {
    int st = capstanFaceAnchored(M, sig, up, dn, w, c, wmin, R, x, u, wu, &cs, &scaled, T, f, nu);
    *scaled_out = scaled;
    if (st) {
      return st > 0;
    }
  } else {
    *scaled_out = 0;
  }

  mjtNum A = 0, B = 0, E = -(scaled ? wu[M] : w[M]*u[M]);
  for (int k=M-1; k >= 0; k--) {
    if (sig[k] == mjCAPFREE) {
      // free jump f_k = a tau_next - b tau
      mjtNum a = u[k+1], b = u[k];
      mjtNum D = R[k]*a*a + A, inv = 1 / (D > 0 ? D : mjMINVAL);
      mjtNum An = R[k]*b*b*A*inv, Bn = b*(R[k]*a*B - x[k]*A)*inv;
      inva[k] = inv;
      phi[k] = R[k]*a*b*inv;
      psi[k] = -b*A*inv;
      rho[k] = -(x[k]*a + B)*inv;
      eps[k] = -E*inv;
      E = R[k]*a*b*E*inv;
      A = An;
      B = Bn;
    } else {
      // linked jump f_k = g u_k tau
      mjtNum d = capstanGain(sig[k], up[k], dn[k])*u[k];
      inva[k] = phi[k] = psi[k] = rho[k] = eps[k] = 0;
      A += R[k]*d*d;
      B += x[k]*d;
    }
    E -= scaled ? wu[k] : w[k]*u[k];
  }

  // root: [A E; sb se] [tau0; nu] = [-B; cs - sa], s* = sum_k w_k u_k dtau_k/d(1, tau0, nu)
  mjtNum sa, samax, sb, se;
  capstanFaceForward(M, sig, w, u, wu, scaled, phi, psi, rho, eps, &sa, &samax, &sb, &se);
  mjtNum det = A*se - E*sb, tau = 0;
  *nu = 0;
  if (!capstanFaceRoot(A, B, E, sb, se, cs - sa, det, &tau, nu)) {
    return 0;
  }

  // shift nu = nu0 + dnu once when large sliding x causes cancellation in cs - sa or rho + nu*eps
  mjtNum dnu = *nu;
  if (se > 0 && *nu != 0 && samax > 4*(mju_abs(cs) + mju_abs(sb*tau))) {
    mjtNum nu0 = *nu, rho2[mjMAXCAPBEND];
    mjtNum B2 = -(scaled ? nu0*wu[M] : nu0*w[M]*u[M]);
    int ok2 = isfinite(B2);
    for (int k=M-1; k >= 0 && ok2; k--) {
      if (sig[k] == mjCAPFREE) {
        rho2[k] = -(x[k]*u[k+1] + B2)*inva[k];
        B2 = phi[k]*B2 + psi[k]*x[k];
        ok2 = isfinite(rho2[k]) && isfinite(B2);
      } else {
        mjtNum d = capstanGain(sig[k], up[k], dn[k])*u[k];
        rho2[k] = 0;
        B2 += x[k]*d;
        ok2 = isfinite(B2);
      }
      B2 -= scaled ? nu0*wu[k] : nu0*w[k]*u[k];
    }
    if (ok2 && isfinite(B2)) {
      mjtNum sa2, samax2;
      capstanFaceForward(M, sig, w, u, wu, scaled, phi, psi, rho2, NULL, &sa2, &samax2, NULL, NULL);
      mjtNum t2 = 0, dn2 = 0;
      if (isfinite(sa2) && samax2 < samax &&
          capstanFaceRoot(A, B2, E, sb, se, cs - sa2, det, &t2, &dn2) &&
          isfinite(nu0 + dn2)) {
        tau = t2;
        dnu = dn2;
        *nu = nu0 + dn2;
        for (int k=0; k < M; k++) {
          if (sig[k] == mjCAPFREE) {
            rho[k] = rho2[k];
          }
        }
      }
    }
  }

  T[0] = tau*u[0];
  int ok = 1;

  // forward: jumps directly, no tension differences
  for (int k=0; k < M; k++) {
    if (sig[k] == mjCAPFREE) {
      f[k] = psi[k]*tau + u[k+1]*rho[k] + u[k+1]*(dnu*eps[k]);
      int diff = u[k] == 1 && u[k+1] == 1 && mju_abs(psi[k]) <= 0.5f;
      tau = diff ? tau + f[k] : phi[k]*tau + rho[k] + dnu*eps[k];
    } else {
      f[k] = capstanGain(sig[k], up[k], dn[k])*u[k]*tau;
    }
    T[k+1] = tau*u[k+1];
    if (!isfinite(f[k]) || !isfinite(T[k+1])) {
      ok = 0;
    }
  }
  return ok;
}


// signed multipliers of linked bends (dual capstan recursion) and the size of their terms, scaled
//  by the face basis u (from capstanFace) of the bend's second tension; each multiplier follows
//  from the stationarity of the tensions on either side of it in its cluster, picking the side
//  with the smaller dual tolerance floor mag_k + base*s_k (the other side cancels when a cluster
//  spans many orders of magnitude); s_k: largest u among the tensions of the side used, the scale
//  of its terms; when scaled != 0, uses rescaled weights wu = w*u/wscale from capstanFace;
//  otherwise uses w directly in nu*w*u order so subnormal u[k] in float32 is not truncated by
//  pre-multiplying w[k]*u[k]; for free bends rfa bounds cancellation error in f_k = T_{k+1} - T_k
//  at free_scale = eps/tol_d so tol_d*rfa matches eps*R_k*max(|T_k|,|T_{k+1}|) (eps = 2*u)
static void capstanMultipliers(int M, const int* sig, const mjtNum* up, const mjtNum* dn,
                               const mjtNum* w, const mjtNum* wu, int scaled, const mjtNum* R,
                               const mjtNum* x, const mjtNum* f, const mjtNum* T, mjtNum nu,
                               const mjtNum* u, mjtNum tol_d, mjtNum base, mjtNum* mu,
                               mjtNum* mag, mjtNum* s) {
  int linked = 0;
  for (int k=0; k < M; k++) {
    mu[k] = mag[k] = 0;
    s[k] = u[k+1];
    linked |= sig[k] == mjCAPUP || sig[k] == mjCAPLO;
  }
  if (!linked) {
    return;
  }
#ifdef mjUSESINGLE
  const mjtNum free_scale = FLT_EPSILON / tol_d;
#else
  const mjtNum free_scale = DBL_EPSILON / tol_d;
#endif

  mjtNum y[mjMAXCAPBEND], ya[mjMAXCAPBEND];
  for (int k=0; k < M; k++) {
    mjtNum rf = R[k]*f[k], rfa = mju_abs(rf);
    if (sig[k] == mjCAPFREE) {
      rfa = mju_max(rfa, (free_scale*R[k])*mju_max(mju_abs(T[k]), mju_abs(T[k+1])));
    }
    y[k] = rf + x[k];
    ya[k] = rfa + mju_abs(x[k]);
  }

  // from the tensions after the bend: mu_k = q_{k+1} - y_k
  mjtNum q = scaled ? nu*wu[M] : nu*w[M]*u[M], qa = mju_abs(q), sb = u[M];
  for (int k=M-1; k >= 0; k--) {
    if (sig[k] != mjCAPFREE) {
      mjtNum d = capstanGain(sig[k], up[k], dn[k])*u[k];
      mu[k] = q - u[k+1]*y[k];
      mag[k] = qa + u[k+1]*ya[k];
      s[k] = sb;
      q = q - d*y[k] + (scaled ? nu*wu[k] : nu*w[k]*u[k]);
      qa = qa + (u[k] + u[k+1])*ya[k] + (scaled ? mju_abs(nu)*wu[k] : mju_abs(nu)*w[k]*u[k]);
      sb = mju_max(sb, u[k]);
    } else {
      mjtNum uk = u[k];
      q = scaled ? (uk > 0 ? uk*y[k] : 0) + nu*wu[k]
                 : (uk > 0 ? uk*(y[k] + nu*w[k]) : 0);
      qa = scaled ? (uk > 0 ? uk*ya[k] : 0) + mju_abs(nu)*wu[k]
                  : (uk > 0 ? uk*(ya[k] + mju_abs(nu)*w[k]) : 0);
      sb = uk;
    }
  }

  // from the tensions before the bend: r_k mu_k = y_{k-1} - y_k - nu w_k + mu_{k-1}
  mjtNum p = 0, pa = 0, sf = 0, yp = 0, ypa = 0;
  for (int k=0; k < M; k++) {
    if (sig[k] != mjCAPFREE) {
      mjtNum uk = u[k];
      if (uk > 0) {
        p += scaled ? uk*(yp - y[k]) - nu*wu[k] : uk*(yp - y[k] - nu*w[k]);
        pa += scaled ? uk*(ypa + ya[k]) + mju_abs(nu)*wu[k]
                     : uk*(ypa + ya[k] + mju_abs(nu)*w[k]);
      } else if (scaled) {
        p -= nu*wu[k];
        pa += mju_abs(nu)*wu[k];
      }
      sf = mju_max(sf, uk);
      if (sf > 0 && (s[k] == 0 || pa + base*sf < mag[k] + base*s[k])) {
        mu[k] = p;
        mag[k] = pa;
        s[k] = sf;
      }
    } else {
      p = pa = sf = 0;
    }
    yp = y[k];
    ypa = ya[k];
  }
}


// pack per-bend active-set codes into an int (2 bits/bend, fits exactly in float32 mantissa)
static int capstanPackSig(int M, const int* sig) {
  _Static_assert(2*mjMAXCAPBEND <= 23, "packed capstan active set must fit in float32 mantissa");
  int packed = 0;
  for (int k=0; k < M; k++) {
    packed |= (sig[k] & 3) << (2*k);
  }
  return packed;
}


// exact projection onto the capstan polytope with diagonal R, by the primal active-set method
//  with O(M) face solves along the chain; w: M+1 group weights; returns face rank (free bends),
//  -1 if the active set does not settle
static int capstanProjectChain(int M, const mjtNum* w, const mjtNum* beta, mjtNum c,
                               const mjtNum* R, const mjtNum* x, int* sig, mjtNum* f,
                               mjtNum* T, mjtNum* cost, int strict_primal) {
#ifdef mjUSESINGLE
  const mjtNum tol_p = 1e-5f, tol_d = 1e-5f;
#else
  const mjtNum tol_p = 1e-12, tol_d = 1e-11;
#endif
  mjtNum up[mjMAXCAPBEND], dn[mjMAXCAPBEND], ft[mjMAXCAPBEND], mu[mjMAXCAPBEND];
  mjtNum mag[mjMAXCAPBEND], ms[mjMAXCAPBEND], u[mjMAXCAPBEND+1], em[mjMAXCAPBEND];
  mjtNum wu[mjMAXCAPBEND+1], Tt[mjMAXCAPBEND+1];
  mjtNum nu = 0, nut = 0, xmax = 0;

  capstanRatios(M, beta, up, dn, em);
  for (int g=0; g <= M; g++) {
    T[g] = c;
  }
  for (int k=0; k < M; k++) {
    sig[k] = beta[k] > 0 ? mjCAPFREE : mjCAPEQ;
    f[k] = 0;
    xmax = mju_max(xmax, mju_abs(x[k]));
  }

  int maxit = 8*M + 20, done = 0, scaled = 0, last_vsig = -1, dbl_vsig = -1;
  for (int it=0; it < maxit && !done; it++) {
    if (!capstanFace(M, sig, up, dn, em, w, c, R, x, Tt, ft, &nut, u, wu, &scaled)) {
      return -1;
    }

    // ratio test over free bends (first minimum, upper before lower)
    mjtNum scale = c, tmin = Tt[0];
    for (int g=0; g <= M; g++) {
      scale = mju_max(scale, mju_max(mju_abs(T[g]), mju_abs(Tt[g])));
      tmin = mju_min(tmin, Tt[g]);
    }
    // a clearly negative tension means slack violations below the tolerance were amplified by
    // linked bends: then test the slacks strictly
    int strict = strict_primal || tmin < -tol_p*scale;
    mjtNum amin = 1;
    int bm = -1, bs = 0;
    for (int k=0; k < M; k++) {
      if (sig[k] == mjCAPFREE) {
        // slacks T_k - e^-beta T_{k+1} >= 0 and T_{k+1} - e^-beta T_k >= 0: from the exact
        //  cluster tensions when e^-beta <= 1/2 (no cancellation against f_k when one tension is
        //  tiny), from (f_k, dn_k) otherwise (no cancellation at small beta); local tolerance
        //  scales match the two terms; a violated bound is taken even if its step rounds to 1
        mjtNum hp_t = em[k] <= 0.5f ? Tt[k] - em[k]*Tt[k+1] : -dn[k]*Tt[k] - em[k]*ft[k];
        mjtNum hm_t = em[k] <= 0.5f ? Tt[k+1] - em[k]*Tt[k] : ft[k] - dn[k]*Tt[k];
        mjtNum sp = em[k] <= 0.5f ? mju_abs(Tt[k]) + em[k]*mju_abs(Tt[k+1])
                                  : (-dn[k])*mju_abs(Tt[k]) + em[k]*mju_abs(ft[k]);
        mjtNum sm = em[k] <= 0.5f ? mju_abs(Tt[k+1]) + em[k]*mju_abs(Tt[k])
                                  : mju_abs(ft[k]) + (-dn[k])*mju_abs(Tt[k]);
        mjtNum thr_p = strict ? 0 : -tol_p*sp;
        mjtNum thr_m = strict ? 0 : -tol_p*sm;
        if (hp_t < thr_p) {
          mjtNum hp_c = em[k] <= 0.5f ? T[k] - em[k]*T[k+1] : -dn[k]*T[k] - em[k]*f[k];
          hp_c = mju_max(0, hp_c);
          mjtNum a = hp_c / (hp_c - hp_t);
          if (a < amin || bm < 0) {
            amin = a;
            bm = k;
            bs = mjCAPUP;
          }
        }
        if (hm_t < thr_m) {
          mjtNum hm_c = em[k] <= 0.5f ? T[k+1] - em[k]*T[k] : f[k] - dn[k]*T[k];
          hm_c = mju_max(0, hm_c);
          mjtNum a = hm_c / (hm_c - hm_t);
          if (a < amin || bm < 0) {
            amin = a;
            bm = k;
            bs = mjCAPLO;
          }
        }
      }
    }
    if (bm >= 0) {
      for (int k=0; k < M; k++) {
        f[k] = (1 - amin)*f[k] + amin*ft[k];
      }
      for (int g=0; g <= M; g++) {
        T[g] = (1 - amin)*T[g] + amin*Tt[g];
      }
      sig[bm] = bs;
      continue;
    }

    // stationary on the face: drop the most negative multiplier, if any
    nu = nut;
    mju_copy(f, ft, M);
    mju_copy(T, Tt, M + 1);
    mjtNum rfmax = 0;
    for (int k=0; k < M; k++) {
      rfmax = mju_max(rfmax, mju_abs(R[k]*f[k]));
    }
    mjtNum base = xmax + rfmax + mjMINVAL, lmin = 0;
    capstanMultipliers(M, sig, up, dn, w, wu, scaled, R, x, f, T, nu, u, tol_d, base,
                       mu, mag, ms);
    int jm = -1;
    for (int k=0; k < M; k++) {
      if (sig[k] == mjCAPUP || sig[k] == mjCAPLO) {
        mjtNum bterm = ms[k] > 0 ? base*ms[k] : 0;
        mjtNum lam = (sig[k] == mjCAPUP ? mu[k] : -mu[k]) + tol_d*(mag[k] + bterm);
        if (lam < lmin) {
          lmin = lam;
          jm = k;
        }
      }
    }
    if (jm < 0) {
      // an LO bend followed, through EQ bends, by an UP bend can pass the single-bend test
      // by cancellation: check the uncancelled valley residual y_lo - y_up - nu*w_floor
      int jlo = -1, jup = -1, in_lo = 0, klo = 0;
      mjtNum vmin = 0, ylo = 0, yalo = 0, umid = 0, wacc = 0, wuacc = 0;
      for (int k=0; k < M; k++) {
        if (in_lo && sig[k] == mjCAPUP) {
          mjtNum rf = R[k]*f[k];
          mjtNum y = rf + x[k], ya = mju_abs(rf) + mju_abs(x[k]);
          mjtNum v;
          if (!scaled) {
            v = ylo - y - nu*wacc + tol_d*(yalo + ya + mju_abs(nu)*wacc + base);
          } else if (wacc == 0) {
            v = ylo - y + tol_d*(yalo + ya + base);
          } else {
            v = umid*(ylo - y) - nu*wuacc +
                tol_d*(umid*(yalo + ya + base) + mju_abs(nu)*wuacc);
          }
          if (v < vmin) {
            vmin = v;
            jlo = klo;
            jup = k;
          }
        }
        if (sig[k] == mjCAPLO) {
          mjtNum rf = R[k]*f[k];
          in_lo = 1;
          klo = k;
          ylo = rf + x[k];
          yalo = mju_abs(rf) + mju_abs(x[k]);
          umid = u[k+1];
          wacc = w[k+1];
          wuacc = scaled ? wu[k+1] : 0;
        } else if (in_lo && sig[k] == mjCAPEQ) {
          wacc += w[k+1];
          wuacc += scaled ? wu[k+1] : 0;
        } else {
          in_lo = 0;
        }
      }
      if (jup < 0) {
        done = 1;
        break;
      }
      // try dropping only the single violated wall first; double-drop when both or neither
      // wall is negative (symmetric cancellation) or if rounding sent us back to the same face
      int vsig = capstanPackSig(M, sig);
      int dlo = -mu[jlo] < 0, dup = mu[jup] < 0;
      if (dlo != dup && vsig != last_vsig) {
        last_vsig = vsig;
        sig[dlo ? jlo : jup] = mjCAPFREE;
      } else if (vsig != dbl_vsig) {
        dbl_vsig = vsig;
        sig[jlo] = mjCAPFREE;
        sig[jup] = mjCAPFREE;
      } else {
        // already tried double drop on this face; exit unsettled (done = 0)
        break;
      }
      continue;
    }
    sig[jm] = mjCAPFREE;
  }

  int rank = 0;
  mjtNum s = 0;
  for (int k=0; k < M; k++) {
    rank += (sig[k] == mjCAPFREE);
    s -= x[k]*f[k] + R[k]*f[k]*f[k]/2;
  }
  *cost = s;
  return (done && isfinite(s)) ? rank : -1;
}


// factor F (rank x M, F'F = H) of the face Hessian H = -df/dx, by pivoted Cholesky;
//  returns the achieved rank (pivots exceeding mjMINVAL, 0 if any column solve failed)
static int capstanFaceFactor(int M, const int* sig, const mjtNum* w, const mjtNum* beta,
                             const mjtNum* R, int rank, mjtNum* F) {
  mjtNum up[mjMAXCAPBEND], dn[mjMAXCAPBEND], em[mjMAXCAPBEND], e[mjMAXCAPBEND], df[mjMAXCAPBEND];
  mjtNum H[mjMAXCAPBEND*mjMAXCAPBEND], Tb[mjMAXCAPBEND+1], nu, ub[mjMAXCAPBEND+1];
  mjtNum wu[mjMAXCAPBEND+1];
  int used[mjMAXCAPBEND], scaled;
  capstanRatios(M, beta, up, dn, em);
  for (int k=0; k < M; k++) {
    e[k] = 0;
    used[k] = 0;
  }

  // columns of H: face solves for unit directions, with c = 0
  for (int j=0; j < M; j++) {
    e[j] = 1;
    if (!capstanFace(M, sig, up, dn, em, w, 0, R, e, Tb, df, &nu, ub, wu, &scaled)) {
      mju_zero(F, rank*M);
      return 0;
    }
    e[j] = 0;
    for (int k=0; k < M; k++) {
      H[k*M + j] = -df[k];
    }
  }
  for (int i=0; i < M; i++) {
    for (int j=0; j < i; j++) {
      H[i*M + j] = H[j*M + i] = H[i*M + j]/2 + H[j*M + i]/2;
    }
  }

  // pivoted Cholesky, largest remaining diagonal first
  mju_zero(F, rank*M);
  int u = 0;
  for (; u < rank; u++) {
    int p = -1;
    for (int k=0; k < M; k++) {
      if (!used[k] && (p < 0 || H[k*M + k] > H[p*M + p])) {
        p = k;
      }
    }
    if (p < 0 || !(H[p*M + p] > mjMINVAL) || !isfinite(H[p*M + p])) {
      break;
    }
    used[p] = 1;
    mjtNum inv = 1 / mju_sqrt(H[p*M + p]);
    for (int k=0; k < M; k++) {
      F[u*M + k] = H[p*M + k]*inv;
    }
    for (int i=0; i < M; i++) {
      for (int j=0; j < M; j++) {
        H[i*M + j] -= F[u*M + i]*F[u*M + j];
      }
    }
  }
  return u;
}


// directional Hessian-vector product Hdir = H * dir = -df/dx(dir) on face sig;
//  returns 1 on success, 0 on under/overflow
static int capstanFaceMul(int M, const int* sig, const mjtNum* w, const mjtNum* beta,
                          const mjtNum* R, const mjtNum* dir, mjtNum* Hdir) {
  mjtNum up[mjMAXCAPBEND], dn[mjMAXCAPBEND], em[mjMAXCAPBEND];
  mjtNum Tb[mjMAXCAPBEND+1], df[mjMAXCAPBEND], ub[mjMAXCAPBEND+1], wu[mjMAXCAPBEND+1];
  mjtNum nu;
  int scaled;
  capstanRatios(M, beta, up, dn, em);
  if (!capstanFace(M, sig, up, dn, em, w, 0, R, dir, Tb, df, &nu, ub, wu, &scaled)) {
    mju_zero(Hdir, M);
    return 0;
  }
  for (int k=0; k < M; k++) {
    Hdir[k] = -df[k];
  }
  return 1;
}


// solve the capstan-friction block QP and optionally compute its cost and Hessian factor/product
static int capstanSolveBlock(mjtNum* force, mjtNum* tension, mjtNum* cost, mjtNum* Hfac,
                             const mjtNum* dir, mjtNum* Hdir,
                             int M, const mjtNum* beta, const mjtNum* weight, mjtNum Tref,
                             const mjtNum* x, const mjtNum* R, int strict_primal, int* ok_out,
                             int* sig_out) {
  if (M <= 0 || M > mjMAXCAPBEND || !(Tref > 0 && isfinite(Tref))) {
    if (force && M > 0 && M <= mjMAXCAPBEND) {
      mju_zero(force, M);
    }
    if (tension && M > 0 && M <= mjMAXCAPBEND) {
      mju_zero(tension, M + 1);
    }
    if (Hdir && M > 0 && M <= mjMAXCAPBEND) {
      mju_zero(Hdir, M);
    }
    if (cost) {
      *cost = 0;
    }
    if (ok_out) {
      *ok_out = M > 0 && M <= mjMAXCAPBEND && isfinite(Tref);
    }
    if (sig_out) {
      *sig_out = -1;
    }
    return 0;
  }

  // clamp bend exponents
  mjtNum betac[mjMAXCAPBEND];
  for (int m=0; m < M; m++) {
    betac[m] = beta[m] > 0 ? mju_min(beta[m], mjCAPBETAMAX) : 0;
  }
  beta = betac;

  int N = M + 1;

  // group weights from monotone tail weights
  mjtNum wgrp[mjMAXCAPBEND+1];
  wgrp[0] = mju_max(0, 1 - weight[0]);
  for (int g=1; g < M; g++) {
    wgrp[g] = mju_max(0, weight[g-1] - weight[g]);
  }
  wgrp[M] = mju_max(0, weight[M-1]);
  mjtNum wsum = 0;
  for (int g=0; g < N; g++) {
    wsum += wgrp[g];
  }
  if (wsum > mjMINVAL) {
    for (int g=0; g < N; g++) {
      wgrp[g] /= wsum;
    }
  } else {
    for (int g=0; g < N; g++) {
      wgrp[g] = 1 / (mjtNum)N;
    }
  }

  // exact O(M)-per-face active-set chain solve
  int sig[mjMAXCAPBEND];
  mjtNum f[mjMAXCAPBEND], T[mjMAXCAPBEND+1], s = 0;
  int rank = capstanProjectChain(M, wgrp, beta, Tref, R, x, sig, f, T, &s, strict_primal);
  int settled = rank >= 0;
  if (ok_out) {
    *ok_out = settled;
  }

  // if the active set did not settle, keep the last finite passive iterate or fall back to zero
  if (rank < 0) {
    int fok = 1;
    s = 0;
    for (int k=0; k < M; k++) {
      fok = fok && isfinite(f[k]);
      s -= x[k]*f[k] + R[k]*f[k]*f[k]/2;
    }
    for (int g=0; g <= M; g++) {
      fok = fok && isfinite(T[g]);
    }
    if (!fok || !isfinite(s) || s < 0) {
      mju_zero(f, M);
      for (int g=0; g <= M; g++) {
        T[g] = Tref;
      }
      s = 0;
    }
    rank = 0;
  }
  if (force) {
    mju_copy(force, f, M);
  }
  if (tension) {
    mju_copy(tension, T, M + 1);
  }
  if (cost) {
    *cost = mju_max(0, s);
  }
  int fac_ok = 1;
  if (Hfac && rank > 0) {
    int achieved = capstanFaceFactor(M, sig, wgrp, beta, R, rank, Hfac);
    fac_ok = (achieved == rank);
    rank = achieved;
  }
  if (Hdir) {
    if (rank > 0) {
      fac_ok = capstanFaceMul(M, sig, wgrp, beta, R, dir, Hdir) && fac_ok;
    } else {
      mju_zero(Hdir, M);
    }
  }
  if (sig_out) {
    *sig_out = (settled && fac_ok) ? capstanPackSig(M, sig) : -1;
  }
  return rank;
}


// solve the capstan-friction block QP, compute H*dir and return the packed active set (-1 if
// unsettled or directional solve failed), for exact same-face detection in primal line search
int mj_capstanSolveBlockDir(mjtNum* force, mjtNum* Hdir, int* sig_out,
                            int M, const mjtNum* beta, const mjtNum* weight, mjtNum Tref,
                            const mjtNum* x, const mjtNum* R, const mjtNum* dir) {
  return capstanSolveBlock(force, NULL, NULL, NULL, dir, Hdir, M, beta, weight, Tref,
                           x, R, 0, NULL, sig_out);
}


// solve the capstan-friction block QP and optionally compute its cost and Hessian factor
int mj_capstanSolveBlock(mjtNum* force, mjtNum* cost, mjtNum* Hfac,
                         int M, const mjtNum* beta, const mjtNum* weight, mjtNum Tref,
                         const mjtNum* x, const mjtNum* R) {
  return capstanSolveBlock(force, NULL, cost, Hfac, NULL, NULL, M, beta, weight, Tref,
                           x, R, 0, NULL, NULL);
}


// strict-primal projection for iterative dual solvers (no deadband skip of violated ratio bounds)
int mj_capstanProjectStrict(mjtNum* force, mjtNum* tension, int M, const mjtNum* beta,
                            const mjtNum* weight, mjtNum Tref, const mjtNum* x, const mjtNum* R) {
  int ok = 0;
  int rank = capstanSolveBlock(force, tension, NULL, NULL, NULL, NULL, M, beta, weight, Tref,
                               x, R, 1, &ok, NULL);
  return ok ? rank : -1;
}


// number of consecutive capstan rows of the tendon of capstan row i, among rows i..end-1
int mj_capstanBlockLen(const int* type, const int* id, const int* cap_tendonid, int i, int end) {
  int t = cap_tendonid[id[i]];
  int M = 1;
  while (i + M < end && type[i+M] == mjCNSTR_FRICTION_CAPSTAN && cap_tendonid[id[i+M]] == t) {
    M++;
  }
  return M;
}


// gather bend coefficients and tail weights of the M capstan rows with ids id[0..M-1]
void mj_capstanGather(mjtNum* beta, mjtNum* weight, const int* id, const mjtNum* cap_beta,
                      const mjtNum* cap_weight, int M) {
  for (int k=0; k < M; k++) {
    beta[k] = cap_beta[id[k]];
    weight[k] = cap_weight[id[k]];
  }
}


//---------------------------- update constraint state ---------------------------------------------

// compute 4-bit top (satisfied) and bottom (quadratic) zone masks for 4 elliptic contacts
static inline void ellipticZoneMasks(mjtNum4 vmu, mjtNum4 vN, mjtNum4 vT,
                                     int* top_bits, int* bot_bits) {
  mjtNum4 vzero = v4_splat(0);
  mjtMask4 m_tle0 = v4_cmple(vT, vzero);

  // top zone: N >= mu*T || (T <= 0 && N >= 0)
  mjtMask4 m_top = v4_or(v4_cmpge(vN, v4_mul(vmu, vT)),
                         v4_and(m_tle0, v4_cmpge(vN, vzero)));

  // bottom zone: !top && (mu*N + T <= 0 || (T <= 0 && N < 0))
  mjtMask4 m_bot = v4_andnot(m_top,
                             v4_or(v4_cmple(v4_add(v4_mul(vmu, vN), vT), vzero),
                                   v4_and(m_tle0, v4_cmplt(vN, vzero))));
  *top_bits = v4_movemask(m_top);
  *bot_bits = v4_movemask(m_bot);
}


// satisfied update for n = 4*dim contiguous rows (all 4 contacts in top zone)
static inline void updateEllipticAllTop(int i, int n, int* state, mjtNum* force) {
  // zero force and replicate state in all cone dimensions
  for (int k=0; k < n; k++) {
    force[i+k] = 0;
    state[i+k] = mjCNSTRSTATE_SATISFIED;
  }
}


// quadratic update for n = 4*dim contiguous rows (all 4 contacts in bottom zone)
static inline void updateEllipticAllBottom(int i, int n, const mjtNum* D,
                                           const mjtNum* jar, int* state, mjtNum* force,
                                           int flg_cost, mjtNum* s) {
  // scalar equivalent: force[r] = -D[r]*jar[r], cost += 0.5*D[r]*jar[r]*jar[r]
  if (flg_cost) {
    mjtNum4 vhalf = v4_splat(0.5);
    mjtNum acc = *s;
    for (int k=0; k < n; k += 4) {
      mjtNum4 vj = v4_load(jar+i+k);
      mjtNum4 vd = v4_load(D+i+k);
      v4_store(force+i+k, v4_mul(v4_xorsign(vd, 1, 1, 1, 1), vj));

      // compute 4 cost terms in SIMD, accumulate sequentially to match scalar FP order
      acc = v4_addseq(acc, v4_mul(v4_mul(v4_mul(vhalf, vd), vj), vj));
    }
    *s = acc;
  } else {
    for (int k=0; k < n; k += 4) {
      mjtNum4 vj = v4_load(jar+i+k);
      mjtNum4 vd = v4_load(D+i+k);
      v4_store(force+i+k, v4_mul(v4_xorsign(vd, 1, 1, 1, 1), vj));
    }
  }

  // replicate state in all cone dimensions
  for (int k=0; k < n; k++) {
    state[i+k] = mjCNSTRSTATE_QUADRATIC;
  }
}


// compute 4-wide middle-zone (cone) normal force and accumulate cost in scalar lane order
static inline void ellipticConeNormal4(mjtNum4 vD0, mjtNum4 vmu, mjtNum4 vN, mjtNum4 vT,
                                       int flg_cost, mjtNum4* vfn, mjtNum* s) {
  // cost: 0.5*D0/(mu*mu*(1+mu*mu))*(N-mu*T)^2
  mjtNum4 vmu2 = v4_mul(vmu, vmu);
  mjtNum4 vDm = v4_div(vD0, v4_mul(vmu2, v4_add(v4_splat(1), vmu2)));
  mjtNum4 vNmT = v4_sub(vN, v4_mul(vmu, vT));
  if (flg_cost) {
    *s = v4_addseq(*s, v4_mul(v4_mul(v4_mul(v4_splat(0.5), vDm), vNmT), vNmT));
  }

  // force: - ds/djar = dU/djar * ds/dU  (dU/djar = diag(mu, friction))
  *vfn = v4_mul(v4_mul(v4_xorsign(vDm, 1, 1, 1, 1), vNmT), vmu);
}


// scalar update for one elliptic contact with precomputed N, T, and tangent vector U
static inline void updateEllipticLane(int r, int dim, const mjContact* con,
                                      mjtNum N, mjtNum T, const mjtNum* U,
                                      int is_top, int is_bot,
                                      const mjtNum* D, const mjtNum* jar,
                                      int* state, mjtNum* force, int flg_cost, mjtNum* s) {
  int st;

  // top zone
  if (is_top) {
    for (int k=0; k < dim; k++) {
      force[r+k] = 0;
    }
    st = mjCNSTRSTATE_SATISFIED;
  }

  // bottom zone
  else if (is_bot) {
    for (int k=0; k < dim; k++) {
      mjtNum jk = jar[r+k], dk = D[r+k];
      force[r+k] = -dk*jk;
      if (flg_cost) {
        *s += (mjtNum)0.5*dk*jk*jk;
      }
    }
    st = mjCNSTRSTATE_QUADRATIC;
  }

  // middle zone
  else {
    // cost: 0.5*D0/(mu*mu*(1+mu*mu))*(N-mu*T)^2
    mjtNum mu = con->mu;
    const mjtNum* friction = con->friction;
    mjtNum Dm = D[r] / (mu*mu*(1 + mu*mu));
    mjtNum NmT = N - mu*T;
    if (flg_cost) {
      *s += (mjtNum)0.5*Dm*NmT*NmT;
    }

    // force: - ds/djar = dU/djar * ds/dU  (dU/djar = diag(mu, friction))
    // unit tangent vector: Uhat[k-1] = U[k-1] / T
    mjtNum fn = -Dm*NmT*mu;
    force[r] = fn;
    for (int k=1; k < dim; k++) {
      force[r+k] = -fn*(U[k-1] / T)*friction[k-1];
    }
    st = mjCNSTRSTATE_CONE;
  }

  // replicate state in all cone dimensions
  for (int k=0; k < dim; k++) {
    state[r+k] = st;
  }
}


// 4-wide batched update for 4 contiguous dim=3 elliptic contacts
static inline void updateEllipticBatch3(int i, const mjContact* c0, const mjContact* c1,
                                        const mjContact* c2, const mjContact* c3,
                                        const mjtNum* D, const mjtNum* jar,
                                        int* state, mjtNum* force, int flg_cost, mjtNum* s) {
  // load and deinterleave 4 contacts (normal + 2 tangents)
  mjtNum4 vj0, vj1, vj2;
  v4_load4x3(jar+i, &vj0, &vj1, &vj2);
  mjtNum4 vf0 = v4_set(c0->friction[0], c1->friction[0], c2->friction[0], c3->friction[0]);
  mjtNum4 vf1 = v4_set(c0->friction[1], c1->friction[1], c2->friction[1], c3->friction[1]);
  mjtNum4 vmu = v4_set(c0->mu, c1->mu, c2->mu, c3->mu);

  // map to regular dual cone space and decompose into normal N and tangent norm T
  mjtNum4 vU1 = v4_mul(vj1, vf0);
  mjtNum4 vU2 = v4_mul(vj2, vf1);
  mjtNum4 vT = v4_sqrt(v4_add(v4_mul(vU1, vU1), v4_mul(vU2, vU2)));
  mjtNum4 vN = v4_mul(vj0, vmu);

  // classify all 4 contacts into top, bottom, or middle (cone) zones
  int top_bits, bot_bits;
  ellipticZoneMasks(vmu, vN, vT, &top_bits, &bot_bits);

  // all 4 in top zone
  if (top_bits == 15) {
    updateEllipticAllTop(i, 12, state, force);
    return;
  }

  // all 4 in bottom zone
  if (bot_bits == 15) {
    updateEllipticAllBottom(i, 12, D, jar, state, force, flg_cost, s);
    return;
  }

  // all 4 in middle (cone) zone: 4-wide SIMD divisions
  if ((top_bits | bot_bits) == 0) {
    mjtNum4 vD0 = v4_set(D[i+0], D[i+3], D[i+6], D[i+9]);
    mjtNum4 vfn;
    ellipticConeNormal4(vD0, vmu, vN, vT, flg_cost, &vfn, s);

    // unit tangent vector Uhat = U / T
    // force: - ds/djar = dU/djar * ds/dU  (dU/djar = diag(mu, friction))
    mjtNum4 vnegfn = v4_xorsign(vfn, 1, 1, 1, 1);
    mjtNum4 vft0 = v4_mul(v4_mul(vnegfn, v4_div(vU1, vT)), vf0);
    mjtNum4 vft1 = v4_mul(v4_mul(vnegfn, v4_div(vU2, vT)), vf1);

    // store interleaved forces
    mjtNum fn[4], ft0[4], ft1[4];
    v4_store(fn, vfn);
    v4_store(ft0, vft0);
    v4_store(ft1, vft1);
    for (int lane=0; lane < 4; lane++) {
      int r = i + 3*lane;
      force[r+0] = fn[lane];
      force[r+1] = ft0[lane];
      force[r+2] = ft1[lane];
    }

    // replicate state in all cone dimensions
    for (int k=0; k < 12; k++) {
      state[i+k] = mjCNSTRSTATE_CONE;
    }
    return;
  }

  // mixed zones: reuse 4-wide N, T, U1, U2
  const mjContact* cons[4] = {c0, c1, c2, c3};
  mjtNum N[4], T[4], U1[4], U2[4];
  v4_store(N, vN);
  v4_store(T, vT);
  v4_store(U1, vU1);
  v4_store(U2, vU2);

  for (int lane=0; lane < 4; lane++) {
    int bit = 1 << lane;
    mjtNum u[2] = {U1[lane], U2[lane]};
    updateEllipticLane(i + 3*lane, 3, cons[lane], N[lane], T[lane], u,
                       top_bits & bit, bot_bits & bit, D, jar, state, force, flg_cost, s);
  }
}


// 4-wide batched update for 4 contiguous dim=4 elliptic contacts
static inline void updateEllipticBatch4(int i, const mjContact* c0, const mjContact* c1,
                                        const mjContact* c2, const mjContact* c3,
                                        const mjtNum* D, const mjtNum* jar,
                                        int* state, mjtNum* force, int flg_cost, mjtNum* s) {
  // load and transpose 4 contacts (normal + 3 tangents) into lane-major vectors
  mjtNum4 vj0 = v4_load(jar+i+0);
  mjtNum4 vj1 = v4_load(jar+i+4);
  mjtNum4 vj2 = v4_load(jar+i+8);
  mjtNum4 vj3 = v4_load(jar+i+12);
  v4_transpose(&vj0, &vj1, &vj2, &vj3);

  mjtNum4 vf0 = v4_load3(c0->friction);
  mjtNum4 vf1 = v4_load3(c1->friction);
  mjtNum4 vf2 = v4_load3(c2->friction);
  mjtNum4 vf3 = v4_load3(c3->friction);
  v4_transpose(&vf0, &vf1, &vf2, &vf3);
  mjtNum4 vmu = v4_set(c0->mu, c1->mu, c2->mu, c3->mu);

  // map to regular dual cone space and decompose into normal N and tangent norm T
  mjtNum4 vU1 = v4_mul(vj1, vf0);
  mjtNum4 vU2 = v4_mul(vj2, vf1);
  mjtNum4 vU3 = v4_mul(vj3, vf2);
  mjtNum4 vT = v4_sqrt(v4_add(v4_add(v4_mul(vU1, vU1), v4_mul(vU2, vU2)), v4_mul(vU3, vU3)));
  mjtNum4 vN = v4_mul(vj0, vmu);

  // classify all 4 contacts into top, bottom, or middle (cone) zones
  int top_bits, bot_bits;
  ellipticZoneMasks(vmu, vN, vT, &top_bits, &bot_bits);

  // all 4 in top zone
  if (top_bits == 15) {
    updateEllipticAllTop(i, 16, state, force);
    return;
  }

  // all 4 in bottom zone
  if (bot_bits == 15) {
    updateEllipticAllBottom(i, 16, D, jar, state, force, flg_cost, s);
    return;
  }

  // all 4 in middle (cone) zone: 4-wide SIMD divisions + transpose store
  if ((top_bits | bot_bits) == 0) {
    mjtNum4 vD0 = v4_set(D[i+0], D[i+4], D[i+8], D[i+12]);
    mjtNum4 vfn;
    ellipticConeNormal4(vD0, vmu, vN, vT, flg_cost, &vfn, s);

    // unit tangent vector Uhat = U / T
    // force: - ds/djar = dU/djar * ds/dU  (dU/djar = diag(mu, friction))
    mjtNum4 vnegfn = v4_xorsign(vfn, 1, 1, 1, 1);
    mjtNum4 vft0 = v4_mul(v4_mul(vnegfn, v4_div(vU1, vT)), vf0);
    mjtNum4 vft1 = v4_mul(v4_mul(vnegfn, v4_div(vU2, vT)), vf1);
    mjtNum4 vft2 = v4_mul(v4_mul(vnegfn, v4_div(vU3, vT)), vf2);

    // transpose back to per-contact order and store forces
    v4_transpose(&vfn, &vft0, &vft1, &vft2);
    v4_store(force+i+0, vfn);
    v4_store(force+i+4, vft0);
    v4_store(force+i+8, vft1);
    v4_store(force+i+12, vft2);

    // replicate state in all cone dimensions
    for (int k=0; k < 16; k++) {
      state[i+k] = mjCNSTRSTATE_CONE;
    }
    return;
  }

  // mixed zones: reuse 4-wide N, T, U1..U3
  const mjContact* cons[4] = {c0, c1, c2, c3};
  mjtNum N[4], T[4], U1[4], U2[4], U3[4];
  v4_store(N, vN);
  v4_store(T, vT);
  v4_store(U1, vU1);
  v4_store(U2, vU2);
  v4_store(U3, vU3);

  for (int lane=0; lane < 4; lane++) {
    int bit = 1 << lane;
    mjtNum u[3] = {U1[lane], U2[lane], U3[lane]};
    updateEllipticLane(i + 4*lane, 4, cons[lane], N[lane], T[lane], u,
                       top_bits & bit, bot_bits & bit, D, jar, state, force, flg_cost, s);
  }
}


// 4-wide batched update for 4 contiguous dim=6 elliptic contacts
static inline void updateEllipticBatch6(int i, const mjContact* c0, const mjContact* c1,
                                        const mjContact* c2, const mjContact* c3,
                                        const mjtNum* D, const mjtNum* jar,
                                        int* state, mjtNum* force, int flg_cost, mjtNum* s) {
  // load and transpose 4 contacts (normal + 5 tangents) into lane-major vectors
  mjtNum4 vj0 = v4_load(jar+i+0);
  mjtNum4 vj1 = v4_load(jar+i+6);
  mjtNum4 vj2 = v4_load(jar+i+12);
  mjtNum4 vj3 = v4_load(jar+i+18);
  v4_transpose(&vj0, &vj1, &vj2, &vj3);
  mjtNum4 vj4 = v4_set(jar[i+4], jar[i+10], jar[i+16], jar[i+22]);
  mjtNum4 vj5 = v4_set(jar[i+5], jar[i+11], jar[i+17], jar[i+23]);

  mjtNum4 vf0 = v4_load(c0->friction);
  mjtNum4 vf1 = v4_load(c1->friction);
  mjtNum4 vf2 = v4_load(c2->friction);
  mjtNum4 vf3 = v4_load(c3->friction);
  v4_transpose(&vf0, &vf1, &vf2, &vf3);
  mjtNum4 vf4 = v4_set(c0->friction[4], c1->friction[4], c2->friction[4], c3->friction[4]);
  mjtNum4 vmu = v4_set(c0->mu, c1->mu, c2->mu, c3->mu);

  // map to regular dual cone space and decompose into normal N and tangent norm T
  // match mju_norm(U+1, 5) fixed (l0+l2)+(l1+l3)+l4 reduction order
  mjtNum4 vU1 = v4_mul(vj1, vf0);
  mjtNum4 vU2 = v4_mul(vj2, vf1);
  mjtNum4 vU3 = v4_mul(vj3, vf2);
  mjtNum4 vU4 = v4_mul(vj4, vf3);
  mjtNum4 vU5 = v4_mul(vj5, vf4);
  mjtNum4 vTsqr = v4_add(v4_add(v4_mul(vU1, vU1), v4_mul(vU3, vU3)),
                         v4_add(v4_mul(vU2, vU2), v4_mul(vU4, vU4)));
  mjtNum4 vT = v4_sqrt(v4_add(vTsqr, v4_mul(vU5, vU5)));
  mjtNum4 vN = v4_mul(vj0, vmu);

  // classify all 4 contacts into top, bottom, or middle (cone) zones
  int top_bits, bot_bits;
  ellipticZoneMasks(vmu, vN, vT, &top_bits, &bot_bits);

  // all 4 in top zone
  if (top_bits == 15) {
    updateEllipticAllTop(i, 24, state, force);
    return;
  }

  // all 4 in bottom zone
  if (bot_bits == 15) {
    updateEllipticAllBottom(i, 24, D, jar, state, force, flg_cost, s);
    return;
  }

  // all 4 in middle (cone) zone: 4-wide SIMD divisions
  if ((top_bits | bot_bits) == 0) {
    mjtNum4 vD0 = v4_set(D[i+0], D[i+6], D[i+12], D[i+18]);
    mjtNum4 vfn;
    ellipticConeNormal4(vD0, vmu, vN, vT, flg_cost, &vfn, s);

    // unit tangent vector Uhat = U / T
    // force: - ds/djar = dU/djar * ds/dU  (dU/djar = diag(mu, friction))
    mjtNum4 vnegfn = v4_xorsign(vfn, 1, 1, 1, 1);
    mjtNum4 vft0 = v4_mul(v4_mul(vnegfn, v4_div(vU1, vT)), vf0);
    mjtNum4 vft1 = v4_mul(v4_mul(vnegfn, v4_div(vU2, vT)), vf1);
    mjtNum4 vft2 = v4_mul(v4_mul(vnegfn, v4_div(vU3, vT)), vf2);
    mjtNum4 vft3 = v4_mul(v4_mul(vnegfn, v4_div(vU4, vT)), vf3);
    mjtNum4 vft4 = v4_mul(v4_mul(vnegfn, v4_div(vU5, vT)), vf4);

    // transpose first 4 rows back to per-contact order and store all 6 rows per contact
    mjtNum ft3[4], ft4[4];
    v4_store(ft3, vft3);
    v4_store(ft4, vft4);
    v4_transpose(&vfn, &vft0, &vft1, &vft2);
    v4_store(force+i+0, vfn);
    force[i+4] = ft3[0];
    force[i+5] = ft4[0];
    v4_store(force+i+6, vft0);
    force[i+10] = ft3[1];
    force[i+11] = ft4[1];
    v4_store(force+i+12, vft1);
    force[i+16] = ft3[2];
    force[i+17] = ft4[2];
    v4_store(force+i+18, vft2);
    force[i+22] = ft3[3];
    force[i+23] = ft4[3];

    // replicate state in all cone dimensions
    for (int k=0; k < 24; k++) {
      state[i+k] = mjCNSTRSTATE_CONE;
    }
    return;
  }

  // mixed zones: reuse 4-wide N, T, U1..U5
  const mjContact* cons[4] = {c0, c1, c2, c3};
  mjtNum N[4], T[4], U1[4], U2[4], U3[4], U4[4], U5[4];
  v4_store(N, vN);
  v4_store(T, vT);
  v4_store(U1, vU1);
  v4_store(U2, vU2);
  v4_store(U3, vU3);
  v4_store(U4, vU4);
  v4_store(U5, vU5);

  for (int lane=0; lane < 4; lane++) {
    int bit = 1 << lane;
    mjtNum u[5] = {U1[lane], U2[lane], U3[lane], U4[lane], U5[lane]};
    updateEllipticLane(i + 6*lane, 6, cons[lane], N[lane], T[lane], u,
                       top_bits & bit, bot_bits & bit, D, jar, state, force, flg_cost, s);
  }
}


// check whether 4 contiguous elliptic contacts of dimension dim start at row i
static inline int matchEllipticBatch4(int i, int nefc, int dim,
                                      const int* type, const int* id,
                                      const mjContact* contact, const mjContact* cons[4]) {
  if (i + 4*dim > nefc ||
      type[i+0*dim] != mjCNSTR_CONTACT_ELLIPTIC ||
      type[i+1*dim] != mjCNSTR_CONTACT_ELLIPTIC ||
      type[i+2*dim] != mjCNSTR_CONTACT_ELLIPTIC ||
      type[i+3*dim] != mjCNSTR_CONTACT_ELLIPTIC) {
    return 0;
  }
  cons[0] = contact + id[i+0*dim];
  cons[1] = contact + id[i+1*dim];
  cons[2] = contact + id[i+2*dim];
  cons[3] = contact + id[i+3*dim];
  return cons[0]->dim == dim && cons[1]->dim == dim &&
         cons[2]->dim == dim && cons[3]->dim == dim;
}


// scalar update for a single elliptic contact (inline tangent norm, avoids mju_norm/mju_dot call)
static inline void updateEllipticScalar(int i, const mjContact* con,
                                        const mjtNum* D, const mjtNum* jar,
                                        int* state, mjtNum* force, int flg_cost, mjtNum* s) {
  // get contact parameters
  mjtNum mu = con->mu;
  const mjtNum* friction = con->friction;
  int dim = con->dim;

  // map to regular dual cone space and decompose into normal and tangent
  mjtNum U[5];
  mjtNum N = jar[i]*mu;
  for (int j=1; j < dim; j++) {
    U[j-1] = jar[i+j]*friction[j-1];
  }

  // match mju_norm(U, dim-1) reduction order bit-for-bit
  mjtNum Tsqr;
  if (dim == 3) {
    Tsqr = U[0]*U[0] + U[1]*U[1];
  } else if (dim == 4) {
    Tsqr = (U[0]*U[0] + U[1]*U[1]) + U[2]*U[2];
  } else if (dim == 6) {
    Tsqr = ((U[0]*U[0] + U[2]*U[2]) + (U[1]*U[1] + U[3]*U[3])) + U[4]*U[4];
  } else {
    Tsqr = mju_dot(U, U, dim-1);
  }
  mjtNum T = mju_sqrt(Tsqr);

  // classify zone and delegate to per-contact lane updater
  int is_top = (N >= mu*T || (T <= 0 && N >= 0));
  int is_bot = (!is_top && (mu*N + T <= 0 || (T <= 0 && N < 0)));
  updateEllipticLane(i, dim, con, N, T, U, is_top, is_bot, D, jar, state, force, flg_cost, s);
}


// update contacts from first elliptic cone, outlined to avoid stack realignment in caller
static mjNOINLINE mjtNum updateEllipticContacts(int start, int nefc,
                                                const mjtNum* D, const mjtNum* jar,
                                                const int* type, const int* id,
                                                const mjContact* contact, int* state,
                                                mjtNum* force, int flg_cost, mjtNum s) {
  int i = start;
  while (i < nefc) {
    // non-negative constraint
    if (type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
      // constraint is satisfied: no cost
      if (jar[i] >= 0) {
        force[i] = 0;
        state[i] = mjCNSTRSTATE_SATISFIED;
      }

      // quadratic
      else {
        force[i] = -D[i]*jar[i];
        if (flg_cost) {
          s += D[i]*jar[i]*jar[i]/2;
        }
        state[i] = mjCNSTRSTATE_QUADRATIC;
      }
      i++;
      continue;
    }

    // contact with elliptic cone: 4-wide batch by dim (3, 4, 6), else scalar
    const mjContact* c0 = contact + id[i];
    const mjContact* cons[4];
    int dim = c0->dim;

    if (dim == 3) {
      // 4-wide batched path for contiguous dim=3 elliptic contacts
      while (matchEllipticBatch4(i, nefc, 3, type, id, contact, cons)) {
        updateEllipticBatch3(i, cons[0], cons[1], cons[2], cons[3],
                             D, jar, state, force, flg_cost, &s);
        i += 12;
      }

      // scalar tail for remaining contiguous dim=3 elliptic contacts
      while (i < nefc && type[i] == mjCNSTR_CONTACT_ELLIPTIC && (contact + id[i])->dim == 3) {
        updateEllipticScalar(i, contact + id[i], D, jar, state, force, flg_cost, &s);
        i += 3;
      }
    } else if (dim == 4) {
      // 4-wide batched path for contiguous dim=4 elliptic contacts
      while (matchEllipticBatch4(i, nefc, 4, type, id, contact, cons)) {
        updateEllipticBatch4(i, cons[0], cons[1], cons[2], cons[3],
                             D, jar, state, force, flg_cost, &s);
        i += 16;
      }

      // scalar tail for remaining contiguous dim=4 elliptic contacts
      while (i < nefc && type[i] == mjCNSTR_CONTACT_ELLIPTIC && (contact + id[i])->dim == 4) {
        updateEllipticScalar(i, contact + id[i], D, jar, state, force, flg_cost, &s);
        i += 4;
      }
    } else if (dim == 6) {
      // 4-wide batched path for contiguous dim=6 elliptic contacts
      while (matchEllipticBatch4(i, nefc, 6, type, id, contact, cons)) {
        updateEllipticBatch6(i, cons[0], cons[1], cons[2], cons[3],
                             D, jar, state, force, flg_cost, &s);
        i += 24;
      }

      // scalar tail for remaining contiguous dim=6 elliptic contacts
      while (i < nefc && type[i] == mjCNSTR_CONTACT_ELLIPTIC && (contact + id[i])->dim == 6) {
        updateEllipticScalar(i, contact + id[i], D, jar, state, force, flg_cost, &s);
        i += 6;
      }
    } else {
      // fallback scalar update for other elliptic dimensions
      updateEllipticScalar(i, c0, D, jar, state, force, flg_cost, &s);
      i += dim;
    }
  }
  return s;
}


// update trailing capstan friction blocks in [cap_start, end), outlined to keep caller stack small
static mjNOINLINE mjtNum updateCapstanFriction(int cap_start, int end,
                                               const mjtNum* R, const mjtNum* jar,
                                               const int* type, const int* id,
                                               const int* cap_tendonid, const mjtNum* cap_beta,
                                               const mjtNum* cap_weight, const mjtNum* ten_tref,
                                               int* state, mjtNum* force, int flg_cost, mjtNum s) {
  for (int i=cap_start; i < end; ) {
    // capstan friction block: contiguous bends of one tendon
    int M = mj_capstanBlockLen(type, id, cap_tendonid, i, end);
    mjtNum Tref = mj_capstanTref(cap_tendonid, ten_tref, id[i]);
    if (!(Tref > 0)) {
      for (int m=0; m < M; m++) {
        force[i+m] = 0;
        state[i+m] = mjCNSTRSTATE_SATISFIED;
      }
    } else {
      mjtNum beta_b[mjMAXCAPBEND], weight_b[mjMAXCAPBEND];
      mj_capstanGather(beta_b, weight_b, id + i, cap_beta, cap_weight, M);
      mjtNum blk_cost = 0;
      mj_capstanSolveBlock(force + i, flg_cost ? &blk_cost : NULL, NULL,
                           M, beta_b, weight_b, Tref, jar + i, R + i);
      if (flg_cost) {
        s += blk_cost;
      }
      for (int m=0; m < M; m++) {
        state[i+m] = mjCNSTRSTATE_CONE;
      }
    }
    i += M;
  }
  return s;
}


// update limit and contact rows in [start, nefc), accumulating optional primal cost into s
static mjALWAYS_INLINE mjtNum updateContacts(int start, int nefc, const mjtNum* D,
                                             const mjtNum* jar, const int* type, const int* id,
                                             const mjContact* contact, int* state, mjtNum* force,
                                             int flg_cost, mjtNum s) {
  // fast path when no elliptic contacts exist (contact == NULL)
  if (!contact) {
    for (int i=start; i < nefc; i++) {
      if (jar[i] >= 0) {
        force[i] = 0;
        state[i] = mjCNSTRSTATE_SATISFIED;
      } else {
        force[i] = -D[i]*jar[i];
        if (flg_cost) {
          s += D[i]*jar[i]*jar[i]/2;
        }
        state[i] = mjCNSTRSTATE_QUADRATIC;
      }
    }
    return s;
  }

  // general path with elliptic cones
  int i = start;
  while (i < nefc && type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
    if (jar[i] >= 0) {
      force[i] = 0;
      state[i] = mjCNSTRSTATE_SATISFIED;
    } else {
      force[i] = -D[i]*jar[i];
      if (flg_cost) {
        s += D[i]*jar[i]*jar[i]/2;
      }
      state[i] = mjCNSTRSTATE_QUADRATIC;
    }
    i++;
  }

  // contacts with elliptic cones (outlined to keep this function small)
  if (i < nefc) {
    s = updateEllipticContacts(i, nefc, D, jar, type, id, contact, state, force, flg_cost, s);
  }
  return s;
}


// compute efc_state, efc_force
//  optional: cost(qacc) = s_hat(jar)
void mj_constraintUpdate_impl(int ne, int nf, int nefc,
                              const mjtNum* D, const mjtNum* R, const mjtNum* floss,
                              const mjtNum* jar, const int* type, const int* id,
                              const mjContact* contact, int* state, mjtNum* force,
                              mjtNum cost[1]) {
  mjtNum s = 0;

  // no constraints: clear cost, return
  if (!nefc) {
    if (cost) {
      *cost = 0;
    }
    return;
  }

  // ==== equality
  for (int i=0; i < ne; i++) {
    force[i] = -D[i]*jar[i];
    if (cost) {
      s += D[i]*jar[i]*jar[i]/2;
    }
    state[i] = mjCNSTRSTATE_QUADRATIC;
  }

  // ==== friction
  for (int i=ne; i < ne + nf; i++) {
    // linear negative
    if (jar[i] <= -R[i]*floss[i]) {
      if (cost) {
        s += -R[i]*floss[i]*floss[i]/2 - floss[i]*jar[i];
      }

      force[i] = floss[i];
      state[i] = mjCNSTRSTATE_LINEARNEG;
    }

    // linear positive
    else if (jar[i] >= R[i]*floss[i]) {
      if (cost) {
        s += -R[i]*floss[i]*floss[i]/2 + floss[i]*jar[i];
      }

      force[i] = -floss[i];
      state[i] = mjCNSTRSTATE_LINEARPOS;
    }

    // quadratic
    else {
      force[i] = -D[i]*jar[i];
      if (cost) {
        s += D[i]*jar[i]*jar[i]/2;
      }
      state[i] = mjCNSTRSTATE_QUADRATIC;
    }
  }

  // ==== contact
  s = updateContacts(ne + nf, nefc, D, jar, type, id, contact, state, force, cost != NULL, s);

  // assign cost
  if (cost) {
    *cost = s;
  }
}


// compute efc_state, efc_force when trailing capstan friction rows may be present
void mj_constraintUpdateCapstan(int ne, int nf, int nefc,
                                const mjtNum* D, const mjtNum* R, const mjtNum* floss,
                                const mjtNum* jar, const int* type, const int* id,
                                const mjContact* contact, const int* cap_tendonid,
                                const mjtNum* cap_beta, const mjtNum* cap_weight,
                                const mjtNum* ten_tref, int* state, mjtNum* force,
                                mjtNum cost[1]) {
  int end_f = ne + nf;
  int end_scalar = end_f;
  if (cap_tendonid) {
    while (end_scalar > ne && type[end_scalar-1] == mjCNSTR_FRICTION_CAPSTAN) {
      end_scalar--;
    }
  }
  if (end_scalar == end_f) {
    mj_constraintUpdate_impl(ne, nf, nefc, D, R, floss, jar, type, id, contact,
                             state, force, cost);
    return;
  }

  mjtNum s = 0;
  mj_constraintUpdate_impl(ne, end_scalar - ne, end_scalar, D, R, floss, jar, type, id,
                           NULL, state, force, cost ? &s : NULL);
  s = updateCapstanFriction(end_scalar, end_f, R, jar, type, id, cap_tendonid, cap_beta,
                            cap_weight, ten_tref, state, force, cost != NULL, s);
  if (end_f < nefc) {
    s = updateContacts(end_f, nefc, D, jar, type, id, contact, state, force, cost != NULL, s);
  }
  if (cost) {
    *cost = s;
  }
}


// accumulate one actuator's load-dependent friction increment and midpoint shift
static void addActuatorEfficiency(const mjModel* m, const mjData* d, int a, int sleep_filter,
                                  mjtNum* floss_add, mjtNum* shift) {
  const mjtNum* eta = m->actuator_efficiency + 2*a;
  if (eta[0] >= 1 && eta[1] >= 1) {
    return;
  }
  if (mjACTUATORDISABLED(a)) {
    return;
  }
  if (sleep_filter && mj_actuatorSleepState(m, d, a) == mjS_ASLEEP) {
    return;
  }
  int oadr = m->actuator_outadr[a];
  mjtNum tau_m = d->actuator_force[oadr] * m->actuator_gear[6*oadr];
  if (tau_m == 0) {
    return;
  }
  mjtNum mu_avg, mu_dif;
  mj_actuatorEfficiencyMu(eta, &mu_avg, &mu_dif);
  if (floss_add) *floss_add += mu_avg * mju_abs(tau_m);
  if (shift) *shift += mu_dif * tau_m;
}


// sum actuator-efficiency friction bound increment and midpoint shift for one friction row
void mj_efficiencyRow(const mjModel* m, const mjData* d, int efc_type, int efc_id,
                      mjtNum* floss_add, mjtNum* shift) {
  if (floss_add) *floss_add = 0;
  if (shift) *shift = 0;
  if (!m->flg_efficiency || mjDISABLED(mjDSBL_ACTUATION) || mjDISABLED(mjDSBL_FRICTIONLOSS)) {
    return;
  }

  int is_joint, id, actuatorid;
  if (efc_type == mjCNSTR_FRICTION_DOF) {
    is_joint = 1;
    id = m->dof_jntid[efc_id];
    actuatorid = m->jnt_actuatorid[id];
  } else if (efc_type == mjCNSTR_FRICTION_TENDON) {
    is_joint = 0;
    id = efc_id;
    actuatorid = m->tendon_actuatorid[id];
  } else {
    return;
  }
  if (actuatorid == -1) {
    return;
  }

  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  if (actuatorid >= 0) {
    addActuatorEfficiency(m, d, actuatorid, sleep_filter, floss_add, shift);
    return;
  }

  // actuatorid < -1: scan all actuators targeting this joint or tendon
  for (int k=0; k < m->nactuator; k++) {
    if (m->actuator_trnid[2*k] != id) {
      continue;
    }
    int trn = m->actuator_trntype[k];
    if (is_joint ? (trn != mjTRN_JOINT && trn != mjTRN_JOINTINPARENT) : (trn != mjTRN_TENDON)) {
      continue;
    }
    addActuatorEfficiency(m, d, k, sleep_filter, floss_add, shift);
  }
}


// overwrite scalar friction-row efc_frictionloss with base + load-dependent loss; optionally fill
// shift[0..d->nf-1] and return 1 if any shift is nonzero
int mj_efficiencyRefresh(const mjModel* m, mjData* d, mjtNum* shift) {
  int ne = d->ne, nf = d->nf;
  if (!m->flg_efficiency || nf <= 0 || mjDISABLED(mjDSBL_FRICTIONLOSS)) {
    if (shift && nf > 0) {
      mju_zero(shift, nf);
    }
    return 0;
  }

  int has_shift = 0;
  for (int k=0; k < nf; k++) {
    int r = ne + k;
    int tp = d->efc_type[r];
    int id = d->efc_id[r];
    mjtNum base;
    if (tp == mjCNSTR_FRICTION_DOF) {
      base = m->dof_frictionloss[id];
    } else if (tp == mjCNSTR_FRICTION_TENDON) {
      base = m->tendon_frictionloss[id];
    } else {
      if (shift) shift[k] = 0;
      continue;
    }

    mjtNum floss_add = 0, s = 0;
    mj_efficiencyRow(m, d, tp, id, &floss_add, shift ? &s : NULL);
    d->efc_frictionloss[r] = base + floss_add;
    if (shift) {
      shift[k] = s;
      if (s != 0) {
        has_shift = 1;
      }
    }
  }
  return has_shift;
}


// add scale * J_f' * shift to res (length nv) for scalar friction rows
void mj_efficiencyAddJacT(const mjModel* m, const mjData* d, mjtNum* res,
                          const mjtNum* shift, mjtNum scale) {
  int ne = d->ne, nf = d->nf;
  for (int k=0; k < nf; k++) {
    mjtNum s = shift[k];
    if (!s) {
      continue;
    }
    s *= scale;
    int r = ne + k;
    int id = d->efc_id[r];
    if (d->efc_type[r] == mjCNSTR_FRICTION_DOF) {
      res[id] += s;
    } else if (d->efc_type[r] == mjCNSTR_FRICTION_TENDON) {
      int end = m->ten_J_rowadr[id] + m->ten_J_rownnz[id];
      for (int j=m->ten_J_rowadr[id]; j < end; j++) {
        res[m->ten_J_colind[j]] += s * d->ten_J[j];
      }
    }
  }
}


// compute efc_state, efc_force, qfrc_constraint
// optional: cost(qacc) = s_hat(jar) where jar = Jac*qacc-aref
void mj_constraintUpdate(const mjModel* m, mjData* d, const mjtNum* jar, mjtNum cost[1]) {
  int ne = d->ne, nf = d->nf, nefc = d->nefc;
  int has_eff = m->flg_efficiency && nf > 0 &&
                !mjDISABLED(mjDSBL_FRICTIONLOSS) && !mjDISABLED(mjDSBL_ACTUATION);
  int has_shift = 0;
  const mjtNum* jar_use = jar;
  mjtNum* shift = NULL;

  // translate asymmetric actuator-efficiency friction rows into the symmetric box
  if (has_eff) {
    mj_markStack(d);
    shift = mjSTACKALLOC(d, nf, mjtNum);
    for (int k=0; k < nf; k++) {
      int r = ne + k;
      mj_efficiencyRow(m, d, d->efc_type[r], d->efc_id[r], NULL, shift + k);
      if (shift[k] != 0) {
        has_shift = 1;
      }
    }
    if (has_shift) {
      mjtNum* jar_s = mjSTACKALLOC(d, nefc, mjtNum);
      mju_copy(jar_s, jar, nefc);
      for (int k=0; k < nf; k++) {
        jar_s[ne+k] -= d->efc_R[ne+k] * shift[k];
      }
      jar_use = jar_s;
    }
  }

  if (m->ncap) {
    mj_constraintUpdateCapstan(ne, nf, nefc, d->efc_D, d->efc_R, d->efc_frictionloss,
                               jar_use, d->efc_type, d->efc_id, d->contact, m->cap_tendonid,
                               d->cap_beta, d->cap_weight, d->ten_tref, d->efc_state,
                               d->efc_force, cost);
  } else {
    mj_constraintUpdate_impl(ne, nf, nefc, d->efc_D, d->efc_R, d->efc_frictionloss,
                             jar_use, d->efc_type, d->efc_id, d->contact, d->efc_state,
                             d->efc_force, cost);
  }

  // map translated-box friction force and cost back to unshifted coordinates (s_asym(0) = 0)
  if (has_shift) {
    for (int k=0; k < nf; k++) {
      mjtNum s = shift[k];
      if (!s) {
        continue;
      }
      int r = ne + k;
      d->efc_force[r] -= s;
      if (cost) {
        *cost += s * (jar[r] - d->efc_R[r] * s / 2);
      }
    }
  }
  if (has_eff) {
    mj_freeStack(d);
  }

  mj_mulJacTVec(m, d, d->qfrc_constraint, d->efc_force);
}
