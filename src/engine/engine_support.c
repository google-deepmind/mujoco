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

#include "engine/engine_support.h"

#include <inttypes.h>  // IWYU pragma: keep
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include "engine/engine_collision_convex.h"
#include "engine/engine_collision_driver.h"
#include "engine/engine_collision_gjk.h"
#include "engine/engine_collision_primitive.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"
#include "engine/engine_version.h"

//-------------------------- Constants -------------------------------------------------------------

// names of disable flags
const char* mjDISABLESTRING[mjNDISABLE] = {
  "Constraint",
  "Equality",
  "Frictionloss",
  "Limit",
  "Contact",
  "Spring",
  "Damper",
  "Gravity",
  "Clampctrl",
  "Warmstart",
  "Filterparent",
  "Actuation",
  "Refsafe",
  "Sensor",
  "Midphase",
  "Eulerdamp",
  "AutoReset",
  "NativeCCD",
  "Island",
  "MultiCCD"
};


// names of enable flags
const char* mjENABLESTRING[mjNENABLE] = {
  "Override",
  "Energy",
  "Fwdinv",
  "InvDiscrete",
  "Sleep",
  "DiagExact",
  "IPC",
  "Speculative",
  "PrimalNoSlip"
};


// names of timers
const char* mjTIMERSTRING[mjNTIMER]= {
  "step",
  "forward",
  "inverse",
  "position",
  "velocity",
  "actuation",
  "constraint",
  "advance",
  "pos_kinematics",
  "pos_inertia",
  "pos_collision",
  "pos_make",
  "pos_project",
  "col_broadphase",
  "col_narrowphase"
};


// names of log topics (index i corresponds to topic i+1)
const char* mjTOPICSTRING[mjNTOPIC] = {
  "Step timing",
  "Compile timing",
  "Sleep/wake"
};


// size of contact data fields
const int mjCONDATA_SIZE[mjNCONDATA] = {
  1,  // mjCONDATA_FOUND
  3,  // mjCONDATA_FORCE
  3,  // mjCONDATA_TORQUE
  1,  // mjCONDATA_DIST
  3,  // mjCONDATA_POS
  3,  // mjCONDATA_NORMAL
  3,  // mjCONDATA_TANGENT
  3,  // mjCONDATA_LINVEL
  3   // mjCONDATA_ANGVEL
};


// size of ray data fields
const int mjRAYDATA_SIZE[mjNRAYDATA] = {
  1,  // mjRAYDATA_DIST
  3,  // mjRAYDATA_DIR
  3,  // mjRAYDATA_ORIGIN
  3,  // mjRAYDATA_POINT
  3,  // mjRAYDATA_NORMAL
  1   // mjRAYDATA_DEPTH
};

//-------------------------- get/set state ---------------------------------------------------------

// return size of a single state element
static inline int mj_stateElemSize(const mjModel* m, mjtState sig) {
  switch (sig) {
  case mjSTATE_TIME:          return 1;
  case mjSTATE_QPOS:          return m->nq;
  case mjSTATE_QVEL:          return m->nv;
  case mjSTATE_ACT:           return m->na;
  case mjSTATE_HISTORY:       return m->nhistory;
  case mjSTATE_WARMSTART:     return m->nv;
  case mjSTATE_CTRL:          return m->nu;
  case mjSTATE_QFRC_APPLIED:  return m->nv;
  case mjSTATE_XFRC_APPLIED:  return 6*m->nbody;
  case mjSTATE_EQ_ACTIVE:     return m->neq;    // mjtBool, stored as mjtNum in state vector
  case mjSTATE_MOCAP_POS:     return 3*m->nmocap;
  case mjSTATE_MOCAP_QUAT:    return 4*m->nmocap;
  case mjSTATE_USERDATA:      return m->nuserdata;
  case mjSTATE_PLUGIN:        return m->npluginstate;
  case mjSTATE_PLASTIC:       return m->nplastic;
  default:
    mjERROR("invalid state element %u", sig);
    return 0;
  }
}


// return pointer to a single state element
static inline mjtNum* mj_stateElemPtr(const mjModel* m, mjData* d, mjtState sig) {
  switch (sig) {
  case mjSTATE_TIME:          return &d->time;
  case mjSTATE_QPOS:          return d->qpos;
  case mjSTATE_QVEL:          return d->qvel;
  case mjSTATE_ACT:           return d->act;
  case mjSTATE_HISTORY:       return d->history;
  case mjSTATE_WARMSTART:     return d->qacc_warmstart;
  case mjSTATE_CTRL:          return d->ctrl;
  case mjSTATE_QFRC_APPLIED:  return d->qfrc_applied;
  case mjSTATE_XFRC_APPLIED:  return d->xfrc_applied;
  case mjSTATE_MOCAP_POS:     return d->mocap_pos;
  case mjSTATE_MOCAP_QUAT:    return d->mocap_quat;
  case mjSTATE_USERDATA:      return d->userdata;
  case mjSTATE_PLUGIN:        return d->plugin_state;
  case mjSTATE_PLASTIC:       return d->plastic;
  default:
    mjERROR("invalid state element %u", sig);
    return NULL;
  }
}


// return const pointer to a single state element
static inline const mjtNum* mj_stateElemConstPtr(const mjModel* m, const mjData* d, mjtState sig) {
  return mj_stateElemPtr(m, (mjData*) d, sig);  // discard const qualifier from d
}


// mark cached flex Hessians invalid for flexes carrying plastic state
static void invalidatePlasticHessian(const mjModel* m, mjData* d) {
  if (!d->flex_hessian_valid) {
    return;
  }
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_plasticadr[f] >= 0) {
      d->flex_hessian_valid[f] = 0;
    }
  }
}


// validate state signature as a macro to preserve __func__ in mjERROR
#define CHECK_STATE_SIG(sig, label, ret)                   \
  if ((sig) < 0) {                                         \
    mjERROR("invalid " label " %d < 0", (sig));            \
    ret;                                                   \
  }                                                        \
  if ((sig) >= (1<<mjNSTATE)) {                            \
    mjERROR("invalid " label " %d >= 2^mjNSTATE", (sig));  \
    ret;                                                   \
  }


// get size of state signature
int mj_stateSize(const mjModel* m, int sig) {
  CHECK_STATE_SIG(sig, "state signature", return 0);

  int size = 0;
  for (int i=0; i < mjNSTATE; i++) {
    mjtState element = 1<<i;
    if (element & sig) {
      size += mj_stateElemSize(m, element);
    }
  }

  return size;
}


// get state
void mj_getState(const mjModel* m, const mjData* d, mjtNum* state, int sig) {
  CHECK_STATE_SIG(sig, "state signature", return);

  int adr = 0;
  for (int i=0; i < mjNSTATE; i++) {
    mjtState element = 1<<i;
    if (element & sig) {
      int size = mj_stateElemSize(m, element);

      // special handling of eq_active (mjtBool)
      if (element == mjSTATE_EQ_ACTIVE) {
        int neq = m->neq;
        for (int j=0; j < neq; j++) {
          state[adr++] = d->eq_active[j];
        }
      }

      // regular state components (mjtNum)
      else {
        const mjtNum* ptr = mj_stateElemConstPtr(m, d, element);
        mju_copy(state + adr, ptr, size);
        adr += size;
      }
    }
  }
}


// extract a sub-state from a state
void mj_extractState(const mjModel* m, const mjtNum* src, int srcsig, mjtNum* dst, int dstsig) {
  CHECK_STATE_SIG(srcsig, "srcsig", return);

  if ((srcsig & dstsig) != dstsig) {
    mjERROR("dstsig is not a subset of srcsig");
    return;
  }

  for (int i=0; i < mjNSTATE; i++) {
    mjtState element = 1<<i;
    if (element & srcsig) {
      int size = mj_stateElemSize(m, element);
      if (element & dstsig) {
        mju_copy(dst, src, size);
        dst += size;
      }
      src += size;
    }
  }
}


// set state
void mj_setState(const mjModel* m, mjData* d, const mjtNum* state, int sig) {
  CHECK_STATE_SIG(sig, "state signature", return);

  int adr = 0;
  for (int i=0; i < mjNSTATE; i++) {
    mjtState element = 1<<i;
    if (element & sig) {
      int size = mj_stateElemSize(m, element);

      // special handling of eq_active (mjtBool)
      if (element == mjSTATE_EQ_ACTIVE) {
        int neq = m->neq;
        for (int j=0; j < neq; j++) {
          d->eq_active[j] = state[adr++];
        }
      }

      // regular state components (mjtNum)
      else {
        mjtNum* ptr = mj_stateElemPtr(m, d, element);
        mju_copy(ptr, state + adr, size);
        adr += size;
        if (element == mjSTATE_PLASTIC) {
          invalidatePlasticHessian(m, d);
        }
      }
    }
  }
}


// copy state from src to dst
void mj_copyState(const mjModel* m, const mjData* src, mjData* dst, int sig) {
  CHECK_STATE_SIG(sig, "state signature", return);

  for (int i=0; i < mjNSTATE; i++) {
    mjtState element = 1<<i;
    if (element & sig) {
      int size = mj_stateElemSize(m, element);

      // special handling of eq_active (mjtBool)
      if (element == mjSTATE_EQ_ACTIVE) {
        int neq = m->neq;
        for (int j=0; j < neq; j++) {
          dst->eq_active[j] = src->eq_active[j];
        }
      }

      // regular state components (mjtNum)
      else {
        mjtNum* dst_ptr = mj_stateElemPtr(m, dst, element);
        const mjtNum* src_ptr = mj_stateElemConstPtr(m, src, element);
        mju_copy(dst_ptr, src_ptr, size);
        if (element == mjSTATE_PLASTIC) {
          invalidatePlasticHessian(m, dst);
        }
      }
    }
  }
}

#undef CHECK_STATE_SIG


// copy current state to the k-th model keyframe
void mj_setKeyframe(mjModel* m, const mjData* d, int k) {
  // check keyframe index
  if (k >= m->nkey) {
    mjERROR("index must be smaller than %" PRId64 " (keyframes allocated in model)", m->nkey);
  }
  if (k < 0) {
    mjERROR("keyframe index cannot be negative");
  }

  // copy state to model keyframe
  m->key_time[k] = d->time;
  mju_copy(m->key_qpos + k*m->nq, d->qpos, m->nq);
  mju_copy(m->key_qvel + k*m->nv, d->qvel, m->nv);
  mju_copy(m->key_act + k*m->na, d->act, m->na);
  mju_copy(m->key_mpos + k*3*m->nmocap, d->mocap_pos, 3*m->nmocap);
  mju_copy(m->key_mquat + k*4*m->nmocap, d->mocap_quat, 4*m->nmocap);
  mju_copy(m->key_ctrl + k*m->nu, d->ctrl, m->nu);
  mju_copy(m->key_plastic + k*m->nplastic, d->plastic, m->nplastic);
}


//-------------------------- inertia functions -----------------------------------------------------

// convert sparse inertia matrix M into full matrix
void mj_fullM(const mjModel* m, const mjData* d, mjtNum* dst) {
  mju_sym2dense(dst, d->M, m->nv, m->M_rownnz, m->M_rowadr, m->M_colind);
}


// multiply vector by inertia matrix
void mj_mulM(const mjModel* m, const mjData* d, mjtNum* res, const mjtNum* vec) {
  mju_mulSymVecSparse(res, d->M, vec, m->nv, m->M_rownnz, m->M_rowadr, m->M_colind);
}


// multiply vector by M^(1/2)
void mj_mulM2(const mjModel* m, const mjData* d, mjtNum* res, const mjtNum* vec) {
  int  nv = m->nv;
  const mjtNum* qLD = d->qLD;

  // res = L * vec
  for (int i=0; i < nv; i++) {
    // diagonal
    res[i] = vec[i];

    // non-simple: add off-diagonals
    if (!m->dof_simplenum[i]) {
      int adr = m->M_rowadr[i];
      res[i] += mju_dotSparse(qLD+adr, vec, m->M_rownnz[i] - 1, m->M_colind+adr);
    }
  }

  // res *= sqrt(D)
  for (int i=0; i < nv; i++) {
    int diag = m->M_rowadr[i] + m->M_rownnz[i] - 1;
    res[i] *= mju_sqrt(qLD[diag]);
  }
}


// add inertia matrix to destination matrix
//  destination can be sparse or dense when all int* are NULL
void mj_addM(const mjModel* m, mjData* d, mjtNum* dst,
             int* rownnz, int* rowadr, int* colind) {
  int nv = m->nv;

  // sparse
  if (rownnz && rowadr && colind) {
    mju_addToMatSparse(dst, rownnz, rowadr, colind, nv, d->M,
                       m->M_rownnz, m->M_rowadr, m->M_colind);
  }

  // dense
  else {
    mju_addToSymSparse(dst, d->M, nv, m->M_rownnz, m->M_rowadr, m->M_colind, /*flg_upper*/ 0);
  }
}


//-------------------------- perturbations ---------------------------------------------------------

// add Cartesian force and torque to qfrc_target
void mj_applyFT(const mjModel* m, mjData* d,
                const mjtNum force[3], const mjtNum torque[3],
                const mjtNum point[3], int body, mjtNum* qfrc_target) {
  // make sure body is in range
  if (body < 0 || body >= m->nbody) {
    mjERROR("invalid body %d", body);
    return;
  }

  // body_weldid is the nearest ancestor with DOFs (or world/mocap), so
  // body_dofnum[b] == 0 means there are no ancestor DOFs
  int b = m->body_weldid[body];
  if (!m->nv || (!force && !torque) || m->body_dofnum[b] == 0) {
    return;
  }

  // express the torque about the root subtree center of mass
  mjtNum tau[3] = {0, 0, 0};
  if (force) {
    mjtNum offset[3];
    mju_sub3(offset, point, d->subtree_com + 3*m->body_rootid[body]);
    mji_cross(tau, offset, force);
  }
  if (torque) {
    tau[0] += torque[0];
    tau[1] += torque[1];
    tau[2] += torque[2];
  }

  // backward pass over ancestor DOFs
  if (force) {
    mjtNum fx = force[0], fy = force[1], fz = force[2];
    mjtNum tx = tau[0], ty = tau[1], tz = tau[2];
    for (int da=m->body_dofadr[b]+m->body_dofnum[b]-1; da >= 0; da=m->dof_parentid[da]) {
      const mjtNum* cdof = d->cdof + 6*da;
      qfrc_target[da] += (cdof[0]*tx + cdof[1]*ty + cdof[2]*tz) +
                         (cdof[3]*fx + cdof[4]*fy + cdof[5]*fz);
    }
  } else {
    mjtNum tx = tau[0], ty = tau[1], tz = tau[2];
    for (int da=m->body_dofadr[b]+m->body_dofnum[b]-1; da >= 0; da=m->dof_parentid[da]) {
      const mjtNum* cdof = d->cdof + 6*da;
      qfrc_target[da] += cdof[0]*tx + cdof[1]*ty + cdof[2]*tz;
    }
  }
}


// accumulate xfrc_applied in qfrc
void mj_xfrcAccumulate(const mjModel* m, mjData* d, mjtNum* qfrc) {
  int nbody = m->nbody;
  const mjtNum* xfrc = d->xfrc_applied;

  // quick return if identically zero (efficient memcmp implementation)
  if (mju_isZeroByte((const unsigned char*)(xfrc+6), 6*(nbody-1)*sizeof(mjtNum))) {
    return;
  }

  // some non-zero wrenches, apply them
  for (int i=1; i < nbody; i++) {
    if (!mju_isZero(xfrc+6*i, 6)) {
      mj_applyFT(m, d, xfrc+6*i, xfrc+6*i+3, d->xipos+3*i, i, qfrc);
    }
  }
}



//-------------------------- miscellaneous ---------------------------------------------------------

// returns the smallest distance between two CCD objects (using nativeccd)
static mjtNum ccdDistance(const mjModel* m, mjData* d, mjCCDObj* obj1,
                          mjCCDObj* obj2, mjtNum distmax, mjtNum fromto[6]) {
  mj_markStack(d);
  mjCCDConfig config;
  mjCCDStatus status;

  // set config
  config.max_iterations = m->opt.ccd_iterations;
  config.tolerance = m->opt.ccd_tolerance;
  config.npolygonmax = 0;
  config.nmeshdegmax = 0;
  config.max_contacts = 1;        // want contacts
  config.dist_cutoff = distmax;   // want distances
  config.buffer = mj_stackAllocByte(d, mjc_ccdSize(0, 0, config.max_iterations), mjCCD_ALIGN);

  mjtNum dist = mjc_ccd(&config, &status, obj1, obj2);
  mj_freeStack(d);

  // witness points are only computed if dist <= distmax
  if (fromto && status.nx > 0) {
    mju_copy3(fromto, status.x1);
    mju_copy3(fromto+3, status.x2);
  }

  // clamp dist to distmax as mjc_ccd returns DBL_MAX if dist > distmax
  return dist < distmax ? dist : distmax;
}


// returns the smallest distance between two geoms
mjtNum mj_geomDistance(const mjModel* m, mjData* d, int geom1, int geom2, mjtNum distmax,
                       mjtNum fromto[6]) {
  mjPreContact con[mjMAXCONPAIR];
  mjtNum dist = distmax;
  if (fromto) mju_zero(fromto, 6);

  // flip geom order if required
  int flip = m->geom_type[geom1] > m->geom_type[geom2];
  int g1 = flip ? geom2 : geom1;
  int g2 = flip ? geom1 : geom2;
  int type1 = m->geom_type[g1];
  int type2 = m->geom_type[g2];

  mjfCollision func = mjCOLLISIONFUNC[type1][type2];

  // call collision function if it exists
  if (!func) {
    return dist;
  }

  // use nativeccd if flag is enabled
  if (!mjDISABLED(mjDSBL_NATIVECCD)) {
    if (func == mjc_Convex || func == mjc_BoxBox) {
      mjCCDObj obj1, obj2;
      mjc_initCCDObj(&obj1, m, d, geom1, 0);
      mjc_initCCDObj(&obj2, m, d, geom2, 0);
      return ccdDistance(m, d, &obj1, &obj2, distmax, fromto);
    }
  }

  // call collision function with distmax as margin
  int num = mj_callCollision(func, m, d, con, g1, g2, distmax);

  // find smallest distance
  int smallest = -1;
  for (int i=0; i < num; i++) {
    mjtNum dist_i = con[i].dist;
    if (dist_i < dist || (dist_i == dist && smallest < 0)) {
      dist = dist_i;
      smallest = i;
    }
  }

  // write fromto if given and a collision has been found
  if (fromto && smallest >= 0) {
    mjtNum sign = flip ? -1 : 1;
    mju_addScl3(fromto+0, con[smallest].pos, con[smallest].normal, -sign*dist/2);
    mju_addScl3(fromto+3, con[smallest].pos, con[smallest].normal, sign*dist/2);
  }

  return dist;
}


// returns the smallest distance between a plane geom and a site
static mjtNum planeSiteDistance(const mjModel* m, mjData* d, int plane_id,
                                int site_id, int flip, mjtNum distmax,
                                mjtNum fromto[6]) {
  mjCCDObj site_obj;
  mjc_initCCDObjSite(&site_obj, m, d, site_id, 0);

  const mjtNum* pmat = d->geom_xmat + 9*plane_id;
  const mjtNum* ppos = d->geom_xpos + 3*plane_id;
  mjtNum normal[3] = {pmat[2], pmat[5], pmat[8]};
  mjtNum neg_normal[3] = {-normal[0], -normal[1], -normal[2]};

  mjtNum pt_site[3];
  site_obj.support(pt_site, &site_obj, neg_normal);

  mjtNum diff[3];
  mju_sub3(diff, pt_site, ppos);
  mjtNum dist = mju_dot3(diff, normal);
  if (dist >= distmax) {
    return distmax;
  }

  if (fromto) {
    mjtNum pt_plane[3];
    mju_addScl3(pt_plane, pt_site, normal, -dist);
    if (flip) {
      mju_copy3(fromto, pt_site);
      mju_copy3(fromto+3, pt_plane);
    } else {
      mju_copy3(fromto, pt_plane);
      mju_copy3(fromto+3, pt_site);
    }
  }
  return dist;
}


// initialize a CCD object descriptor for a geom or site
static void initCCDObj(mjCCDObj* obj, const mjModel* m, mjData* d, mjtObj type, int id) {
  if (type == mjOBJ_SITE) {
    mjc_initCCDObjSite(obj, m, d, id, 0);
  } else {
    mjc_initCCDObj(obj, m, d, id, 0);
  }
}


// returns the smallest distance between two objects (geom or site)
mjtNum mj_objectDistance(const mjModel* m, mjData* d, mjtObj type1, int id1,
                         mjtObj type2, int id2, mjtNum distmax,
                         mjtNum fromto[6]) {
  if (fromto) mju_zero(fromto, 6);

  if (type1 == mjOBJ_GEOM && type2 == mjOBJ_GEOM) {
    return mj_geomDistance(m, d, id1, id2, distmax, fromto);
  }

  // plane geom vs site: use site support function along -plane_normal
  if (type1 == mjOBJ_GEOM && m->geom_type[id1] == mjGEOM_PLANE) {
    return planeSiteDistance(m, d, id1, id2, /*flip=*/0, distmax, fromto);
  }
  if (type2 == mjOBJ_GEOM && m->geom_type[id2] == mjGEOM_PLANE) {
    return planeSiteDistance(m, d, id2, id1, /*flip=*/1, distmax, fromto);
  }

  mjCCDObj obj1, obj2;
  initCCDObj(&obj1, m, d, type1, id1);
  initCCDObj(&obj2, m, d, type2, id2);

  return ccdDistance(m, d, &obj1, &obj2, distmax, fromto);
}


// return 1 if point is inside a site (convex hull for meshes), 0 otherwise
int mj_insideSite(const mjModel* m, const mjData* d, int siteid, const mjtNum point[3]) {
  int type = m->site_type[siteid];
  const mjtNum* pos = d->site_xpos + 3*siteid;
  const mjtNum* mat = d->site_xmat + 9*siteid;
  const mjtNum* size = m->site_size + 3*siteid;

  if (type == mjGEOM_MESH) {
    int meshid = m->site_dataid[siteid];
    if (meshid < 0) {
      return 0;
    }
    int pn = m->mesh_polynum[meshid];
    if (pn <= 0) {
      return 0;
    }

    // rotate into local frame
    mjtNum vec[3], plocal[3], meshmat[9];
    mju_sub3(vec, point, pos);
    mju_mulMatTVec3(plocal, mat, vec);

    // transform from authored site frame to canonical mesh frame
    mju_sub3(vec, plocal, m->mesh_pos+3*meshid);
    mju_quat2Mat(meshmat, m->mesh_quat+4*meshid);
    mju_mulMatTVec3(plocal, meshmat, vec);

    // check bounding box
    if (mju_abs(plocal[0]) > size[0] ||
        mju_abs(plocal[1]) > size[1] ||
        mju_abs(plocal[2]) > size[2]) {
      return 0;
    }

    // check convex hull polygon face planes
    const float* vbase = m->mesh_vert + 3*m->mesh_vertadr[meshid];
    int polyadr = m->mesh_polyadr[meshid];
    for (int p=0; p < pn; p++) {
      const mjtNum* pnl = m->mesh_polynormal + 3*(polyadr + p);
      const float* v0 = vbase + 3*m->mesh_polyvert[m->mesh_polyvertadr[polyadr+p]];
      mjtNum c = pnl[0]*v0[0] + pnl[1]*v0[1] + pnl[2]*v0[2];
      mjtNum dd = pnl[0]*plocal[0] + pnl[1]*plocal[1] + pnl[2]*plocal[2] - c;
      if (dd > 0) {
        return 0;
      }
    }
    return 1;
  }

  return mju_insidePrimitive(pos, mat, size, (mjtGeom)type, point);
}


// compute velocity by finite-differencing two positions
void mj_differentiatePos(const mjModel* m, mjtNum* qvel, mjtNum dt,
                         const mjtNum* qpos1, const mjtNum* qpos2) {
  // loop over joints
  for (int j=0; j < m->njnt; j++) {
    // get addresses in qpos and qvel
    int padr = m->jnt_qposadr[j];
    int vadr = m->jnt_dofadr[j];

    switch ((mjtJoint) m->jnt_type[j]) {
    case mjJNT_FREE:
      for (int i=0; i < 3; i++) {
        qvel[vadr+i] = (qpos2[padr+i] - qpos1[padr+i]) / dt;
      }
      vadr += 3;
      padr += 3;

      // continue with rotations
      mjFALLTHROUGH;

    case mjJNT_BALL:
      // solve:  qpos1 * quat(qvel * dt) = qpos2
      mju_subQuat(qvel+vadr, qpos2+padr, qpos1+padr);
      mju_scl3(qvel+vadr, qvel+vadr, 1/dt);
      break;

    case mjJNT_HINGE:
    case mjJNT_SLIDE:
      qvel[vadr] = (qpos2[padr] - qpos1[padr]) / dt;
    }
  }
}


// integrate qpos with given qvel for given body indices
void mj_integratePosInd(const mjModel* m, mjtNum* qpos, const mjtNum* qvel, mjtNum dt,
                        const int* index, int nbody) {
  for (int b=1; b < nbody; b++) {
    int k = index ? index[b] : b;
    int start = m->body_jntadr[k];
    int end = start + m->body_jntnum[k];
    for (int j=start; j < end; j++) {
      // get addresses in qpos and qvel
      int padr = m->jnt_qposadr[j];
      int vadr = m->jnt_dofadr[j];

      switch ((mjtJoint) m->jnt_type[j]) {
      case mjJNT_FREE:
        // position update
        for (int i=0; i < 3; i++) {
          qpos[padr+i] += dt * qvel[vadr+i];
        }
        padr += 3;
        vadr += 3;

        // continue with rotation update
        mjFALLTHROUGH;

      case mjJNT_BALL:
        // quaternion update
        mju_quatIntegrate(qpos+padr, qvel+vadr, dt);
        break;

      case mjJNT_HINGE:
      case mjJNT_SLIDE:
        // scalar update: same for rotation and translation
        qpos[padr] += dt * qvel[vadr];
      }
    }
  }
}


// integrate qpos with given qvel
void mj_integratePos(const mjModel* m, mjtNum* qpos, const mjtNum* qvel, mjtNum dt) {
  mj_integratePosInd(m, qpos, qvel, dt, NULL, m->nbody);
}


// normalize all quaternions in qpos-type vector
void mj_normalizeQuat(const mjModel* m, mjtNum* qpos) {
  // find quaternion fields and normalize
  for (int i=0; i < m->njnt; i++) {
    if (m->jnt_type[i] == mjJNT_BALL || m->jnt_type[i] == mjJNT_FREE) {
      mju_normalize4(qpos+m->jnt_qposadr[i]+3*(m->jnt_type[i] == mjJNT_FREE));
    }
  }
}


// return 1 if actuator i is disabled, 0 otherwise
int mj_actuatorDisabled(const mjModel* m, int i) {
  int group = m->actuator_group[i];
  if (group < 0 || group > 30) {
    return 0;
  } else {
    return m->opt.disableactuator & (1 << group) ? 1 : 0;
  }
}


// integrate a first-order filter exactly over step h
static mjtNum stepExactFilter(mjtNum act, mjtNum act_dot, mjtNum tau, mjtNum h) {
  tau = mju_max(mjMINVAL, tau);
  return act + act_dot * tau * (1 - mju_exp(-h / tau));
}


// returns the next activation given current act_dot, after clamping
mjtNum mj_nextActivation(const mjModel* m, const mjData* d,
                         int actuator_id, int act_adr, mjtNum act_dot) {
  mjtNum act = d->act[act_adr];
  int dyntype = m->actuator_dyntype[actuator_id];

  if (dyntype == mjDYN_FILTEREXACT) {
    // exact filter integration
    // act_dot(0) = (ctrl-act(0)) / tau
    // act(h) = act(0) + (ctrl-act(0)) (1 - exp(-h / tau))
    //        = act(0) + act_dot(0) * tau * (1 - exp(-h / tau))
    act = stepExactFilter(act, act_dot, m->actuator_dynprm[actuator_id*mjNDYN], m->opt.timestep);
  } else if (dyntype == mjDYN_DCMOTOR) {
    const mjtNum* dynprm = m->actuator_dynprm + actuator_id * mjNDYN;
    const mjtNum* gainprm = m->actuator_gainprm + actuator_id * mjNGAIN;
    mjDCMotorSlots slots = mj_dcmotorSlots(dynprm, gainprm);

    int offset = act_adr - m->actuator_actadr[actuator_id];

    // current filter: exact integration
    if (offset == slots.current) {
      act = stepExactFilter(act, act_dot, dynprm[0], m->opt.timestep);
    }

    // LuGre bristle:  dz/dt = a*z + v  where a = -sigma0*|v|/g(v)
    else if (offset == slots.bristle) {
      // bristle ZOH ignores act_dot, so skip explicitly when disabled
      if (mj_actuatorDisabled(m, actuator_id)) {
        return act;
      }
      const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*actuator_id;
      mjtNum F_C = biasprm[3];    // Coulomb friction
      mjtNum F_S = biasprm[4];    // static friction
      mjtNum v_S = biasprm[5];    // Stribeck velocity
      mjtNum sigma0 = dynprm[5];  // bristle stiffness
      mjtNum velocity = d->actuator_velocity[m->actuator_outadr[actuator_id]];
      mjtNum g = mj_lugreStribeck(velocity, F_C, F_S, v_S);

      // exact ZOH integration: z(h) = exp(ah)*z(0) + ((exp(ah)-1)/a)*v
      mjtNum a = -sigma0 * mju_abs(velocity) / mju_max(mjMINVAL, g);  // decay rate
      mjtNum h = m->opt.timestep;
      mjtNum exp_ah = mju_exp(a * h);                                 // state transition
      mjtNum int_h = mju_abs(a) > mjMINVAL ? (exp_ah - 1) / a : h;    // input integral
      act = exp_ah * act + int_h * velocity;
    }

    // integral state: Euler integration with anti-windup clamp
    else if (offset == slots.integral) {
      act = act + act_dot * m->opt.timestep;
      mjtNum Imax = dynprm[8];
      if (Imax > 0) {
        act = mju_clip(act, -Imax, Imax);
      }
    }

    // temperature and slew: Euler integration
    else {
      act = act + act_dot * m->opt.timestep;
    }
  }

  // otherwise Euler integration
  else {
    act = act + act_dot * m->opt.timestep;
  }

  // clamp to actrange unless DC motor
  if (dyntype != mjDYN_DCMOTOR && m->actuator_actlimited[actuator_id]) {
    const mjtNum* actrange = m->actuator_actrange + 2*actuator_id;
    act = mju_clip(act, actrange[0], actrange[1]);
  }

  return act;
}


// sum all body masses
mjtNum mj_getTotalmass(const mjModel* m) {
  mjtNum res = 0;

  for (int i=1; i < m->nbody; i++) {
    res += m->body_mass[i];
  }

  return res;
}


// scale all body masses and inertias to achieve specified total mass
void mj_setTotalmass(mjModel* m, mjtNum newmass) {
  // compute scale factor, avoid zeros
  mjtNum scale = mju_max(mjMINVAL, newmass / mju_max(mjMINVAL, mj_getTotalmass(m)));

  // scale all masses and inertias
  for (int i=1; i < m->nbody; i++) {
    m->body_mass[i] *= scale;
    m->body_inertia[3*i] *= scale;
    m->body_inertia[3*i+1] *= scale;
    m->body_inertia[3*i+2] *= scale;
  }

  // don't forget to call mj_setConst after changing masses
}


// version number
int mj_version(void) {
  return mjVERSION;
}


// current version of MuJoCo as a null-terminated string
const char* mj_versionString(void) {
  static const char versionstring[] = mjVERSIONSTRING;
  return versionstring;
}


// return sum of sizes[i] for each set bit i in dataspec
static int bitfieldDataSize(int dataspec, const int* sizes, int n) {
  int size = 0;
  for (int i=0; i < n; i++) {
    if (dataspec & (1 << i)) {
      size += sizes[i];
    }
  }
  return size;
}


// return total size of data in a contact sensor bitfield specification
int mju_condataSize(int dataspec) {
  return bitfieldDataSize(dataspec, mjCONDATA_SIZE, mjNCONDATA);
}


// return total size of data in a rangefinder sensor bitfield specification
int mju_raydataSize(int dataspec) {
  return bitfieldDataSize(dataspec, mjRAYDATA_SIZE, mjNRAYDATA);
}


// compute camera pixel parameters from model, output are:
//   pixel units: fx, fy (focal lengths), cx, cy (principal point)
//   length units: extent
void mju_camIntrinsics(const mjModel* m, int camid,
                       mjtNum* fx, mjtNum* fy, mjtNum* cx, mjtNum* cy, mjtNum* extent) {
  const int width = m->cam_resolution[2*camid];
  const int height = m->cam_resolution[2*camid+1];
  const float* sensorsize = m->cam_sensorsize + 2*camid;
  const float* intrinsic = m->cam_intrinsic + 4*camid;
  const mjtProjection projection = (mjtProjection)m->cam_projection[camid];

  switch (projection) {
  case mjPROJ_PERSPECTIVE:
  case mjPROJ_FISHEYE:
    if (sensorsize[0] && sensorsize[1]) {
      // intrinsic-based perspective camera
      *fx = intrinsic[0] / sensorsize[0] * width;
      *fy = intrinsic[1] / sensorsize[1] * height;
      *cx = intrinsic[2] / sensorsize[0] * width;
      *cy = intrinsic[3] / sensorsize[1] * height;
    } else {
      // fovy-based perspective camera
      *fx = *fy = 0.5f / mju_tan(m->cam_fovy[camid] * (mjtNum)mjPI / 360) * height;
      *cx = (mjtNum)width/2;
      *cy = (mjtNum)height/2;
    }
    break;
  case mjPROJ_ORTHOGRAPHIC:
    // orthographic: normalize pixel offset to [-1, 1]
    *fx = (mjtNum)width/2;
    *fy = (mjtNum)height/2;
    *cx = *fx;
    *cy = *fy;
    break;
  }

  // extent only used for orthographic cameras
  *extent = m->cam_fovy[camid];
}


// read delayed ctrl value for actuator at given time
const mjtNum* mj_readCtrl(const mjModel* m, const mjData* d, int id, mjtNum time,
                          mjtNum* result, int interp) {
  // validate actuator id
  if (id < 0 || id >= m->nactuator) {
    mjERROR("invalid actuator id %d", id);
    return NULL;
  }

  // no delay: return current ctrl value
  int nsample = m->actuator_history[2*id];
  if (nsample == 0) {
    return d->ctrl + m->actuator_ctrladr[id];
  }

  // resolve interpolation order: use model's interp if argument is -1
  if (interp < 0) interp = m->actuator_history[2*id+1];

  // get buffer pointer and read from history buffer
  int dim = m->actuator_ctrlnum[id];
  mjtNum delay = m->actuator_delay[id];
  const mjtNum* buf = d->history + m->actuator_historyadr[id];
  return mju_historyRead(buf, nsample, dim, result, time - delay, interp);
}


// read sensor value from history buffer at given time
const mjtNum* mj_readSensor(const mjModel* m, const mjData* d, int id, mjtNum time,
                            mjtNum* result, int interp) {
  // validate sensor id
  if (id < 0 || id >= m->nsensor) {
    mjERROR("invalid sensor id %d", id);
    return NULL;
  }

  // no history: return current sensor value
  int nsample = m->sensor_history[2*id];
  if (nsample == 0) {
    return d->sensordata + m->sensor_adr[id];
  }

  // resolve interpolation order: use model's interp if argument is -1
  if (interp < 0) interp = m->sensor_history[2*id+1];

  // get buffer pointer and read from history buffer
  int dim = m->sensor_dim[id];
  mjtNum delay = m->sensor_delay[id];
  const mjtNum* buf = d->history + m->sensor_historyadr[id];
  return mju_historyRead(buf, nsample, dim, result, time - delay, interp);
}


// initialize history buffer for actuator
void mj_initCtrlHistory(const mjModel* m, mjData* d, int id,
                        const mjtNum* times, const mjtNum* values) {
  // validate actuator id
  if (id < 0 || id >= m->nactuator) {
    mjERROR("invalid actuator id %d", id);
    return;
  }

  // check that actuator has a history buffer
  int nsample = m->actuator_history[2*id];
  if (nsample == 0) {
    mjERROR("actuator %d has no history buffer", id);
    return;
  }

  // get buffer pointer and dimension
  mjtNum* buf = d->history + m->actuator_historyadr[id];
  int dim = m->actuator_ctrlnum[id];

  // if times is NULL, use existing buffer times
  const mjtNum* buf_times = times ? times : buf + 2;

  // get existing user value (preserve it)
  mjtNum user = buf[0];

  // initialize history buffer
  mju_historyInit(buf, nsample, dim, buf_times, values, user);
}


// initialize history buffer for sensor
void mj_initSensorHistory(const mjModel* m, mjData* d, int id,
                          const mjtNum* times, const mjtNum* values, mjtNum phase) {
  // validate sensor id
  if (id < 0 || id >= m->nsensor) {
    mjERROR("invalid sensor id %d", id);
    return;
  }

  // check that sensor has a history buffer
  int nsample = m->sensor_history[2*id];
  if (nsample == 0) {
    mjERROR("sensor %d has no history buffer", id);
    return;
  }

  // get buffer pointer and dimension
  mjtNum* buf = d->history + m->sensor_historyadr[id];
  int dim = m->sensor_dim[id];

  // if times is NULL, use existing buffer times
  const mjtNum* buf_times = times ? times : buf + 2;

  // initialize history buffer with provided phase
  mju_historyInit(buf, nsample, dim, buf_times, values, phase);
}
