// Copyright 2025 DeepMind Technologies Limited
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

#include "engine/engine_core_util.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"



//-------------------------- model properties ------------------------------------------------------

// determine type of constraint Jacobian
int mj_isSparse(const mjModel* m) {
  if (m->opt.jacobian == mjJAC_SPARSE ||
      (m->opt.jacobian == mjJAC_AUTO && m->nv >= 60)) {
    return 1;
  } else {
    return 0;
  }
}


// multiply Jacobian by vector
void mj_mulJacVec(const mjModel* m, const mjData* d, mjtNum* res, const mjtNum* vec) {
  // exit if no constraints
  if (!d->nefc) {
    return;
  }

  // sparse Jacobian
  if (mj_isSparse(m)) {
    mju_mulMatVecSparse(res, d->efc_J, vec, d->nefc,
                        d->efc_J_rownnz, d->efc_J_rowadr,
                        d->efc_J_colind, d->efc_J_rowsuper);
  }

  // dense Jacobian
  else {
    mju_mulMatVec(res, d->efc_J, vec, d->nefc, m->nv);
  }
}


// multiply JacobianT by vector
void mj_mulJacTVec(const mjModel* m, const mjData* d, mjtNum* res, const mjtNum* vec) {
  // exit if no constraints
  if (!d->nefc) {
    return;
  }

  // sparse Jacobian
  if (mj_isSparse(m)) {
    mju_mulMatTVecSparse(res, d->efc_J, vec, d->nefc, m->nv,
                        d->efc_J_rownnz, d->efc_J_rowadr, d->efc_J_colind);
  }

  // dense Jacobian
  else {
    mju_mulMatTVec(res, d->efc_J, vec, d->nefc, m->nv);
  }
}


// determine type of friction cone
int mj_isPyramidal(const mjModel* m) {
  if (m->opt.cone == mjCONE_PYRAMIDAL) {
    return 1;
  } else {
    return 0;
  }
}


// return 1 if body is the root of a free rigid subtree (single free joint, fixed descendants)
mjtBool mj_isFreeBody(const mjModel* m, int body) {
  // must have exactly one joint, of free type
  if (m->body_jntnum[body] != 1 || m->jnt_type[m->body_jntadr[body]] != mjJNT_FREE) {
    return false;
  }

  int adr = m->jnt_dofadr[m->body_jntadr[body]];

  // descendants must not add degrees of freedom
  return m->tree_dofnum[m->dof_treeid[adr]] == 6;
}


// determine type of solver
int mj_isDual(const mjModel* m) {
  if (m->opt.solver == mjSOL_PGS ||
      (m->opt.noslip_iterations > 0 && !mjENABLED(mjENBL_PRIMALNOSLIP))) {
    return 1;
  } else {
    return 0;
  }
}


//-------------------------- sparse chains ---------------------------------------------------------

// reverse an integer array in place
static void reverseInt(int* arr, int n) {
  for (int i=0; i < n/2; i++) {
    int tmp = arr[i];
    arr[i] = arr[n-i-1];
    arr[n-i-1] = tmp;
  }
}


// merge dof chains for two bodies
int mj_mergeChain(const mjModel* m, int* chain, int b1, int b2, int flg_skipcommon) {
  int da1, da2, NV = 0;

  // skip fixed bodies
  b1 = m->body_weldid[b1];
  b2 = m->body_weldid[b2];

  // neither weld root has dofs: empty chain
  if (m->body_dofnum[b1] == 0 && m->body_dofnum[b2] == 0) {
    return 0;
  }

  // initialize last dof address for each body
  da1 = m->body_dofadr[b1] + m->body_dofnum[b1] - 1;
  da2 = m->body_dofadr[b2] + m->body_dofnum[b2] - 1;

  // merge chains
  while (da1 >= 0 || da2 >= 0) {
    int da = mjMAX(da1, da2);
    if (flg_skipcommon && da1 == da && da2 == da) {
      break;
    }
    if (chain) {
      chain[NV] = da;
    }
    if (da1 == da) {
      da1 = m->dof_parentid[da1];
    }
    if (da2 == da) {
      da2 = m->dof_parentid[da2];
    }
    NV++;
  }

  // reverse order of chain: make it increasing
  if (chain) {
    reverseInt(chain, NV);
  }

  return NV;
}


// merge dof chains for two different simple bodies
static int mj_mergeChainSimple(const mjModel* m, int* chain, int b1, int b2) {
  // swap bodies if wrong order
  if (b1 > b2) {
    int tmp = b1;
    b1 = b2;
    b2 = tmp;
  }

  // init
  int n1 = m->body_dofnum[b1];
  int n2 = m->body_dofnum[b2];

  // both fixed: nothing to do
  if (n1 == 0 && n2 == 0) {
    return 0;
  }

  // copy b1 dofs
  for (int i=0; i < n1; i++) {
    chain[i] = m->body_dofadr[b1] + i;
  }

  // copy b2 dofs
  for (int i=0; i < n2; i++) {
    chain[n1+i] = m->body_dofadr[b2] + i;
  }

  return (n1+n2);
}


// get body chain
int mj_bodyChain(const mjModel* m, int body, int* chain) {
  // simple body
  if (m->body_simple[body]) {
    int dofnum = m->body_dofnum[body];
    for (int i=0; i < dofnum; i++) {
      chain[i] = m->body_dofadr[body] + i;
    }
    return dofnum;
  }

  // general case
  else {
    // skip fixed bodies
    body = m->body_weldid[body];

    // weld root has no dofs: empty chain
    if (m->body_dofnum[body] == 0) {
      return 0;
    }

    // initialize last dof
    int da = m->body_dofadr[body] + m->body_dofnum[body] - 1;
    int NV = 0;

    // construct chain from child to parent
    while (da >= 0) {
      chain[NV++] = da;
      da = m->dof_parentid[da];
    }

    // reverse order of chain: make it increasing
    reverseInt(chain, NV);

    return NV;
  }
}


// lowest common ancestor of two bodies
int mj_bodyLCA(const mjModel* m, int b1, int b2) {
  while (b1 != b2) {
    if (b1 > b2) {
      b1 = m->body_parentid[b1];
    } else {
      b2 = m->body_parentid[b2];
    }
  }
  return b1;
}


// body id of a wrap object, or -1 if none
int mj_wrapBodyId(const mjModel* m, int wrap_index) {
  int objid = m->wrap_objid[wrap_index];
  switch ((mjtWrap)m->wrap_type[wrap_index]) {
  case mjWRAP_JOINT:
    return m->jnt_bodyid[objid];
  case mjWRAP_SITE:
    return m->site_bodyid[objid];
  case mjWRAP_SPHERE:
  case mjWRAP_CYLINDER:
  case mjWRAP_SPOOL:
    return m->geom_bodyid[objid];
  case mjWRAP_PULLEY:
  case mjWRAP_NONE:
    return -1;
  }
  return -1;
}


//-------------------------- Jacobians -------------------------------------------------------------

// write one column of point Jacobian into row-major jacp and jacr
static inline void writeJacCol(mjtNum* jacp, mjtNum* jacr, const mjtNum* cdof,
                               const mjtNum offset[3], int col, int stride) {
  if (jacr) {
    jacr[col+0*stride] = cdof[0];
    jacr[col+1*stride] = cdof[1];
    jacr[col+2*stride] = cdof[2];
  }
  if (jacp) {
    mjtNum tmp[3];
    mji_cross(tmp, cdof, offset);
    jacp[col+0*stride] = cdof[3] + tmp[0];
    jacp[col+1*stride] = cdof[4] + tmp[1];
    jacp[col+2*stride] = cdof[5] + tmp[2];
  }
}


// compute 3/6-by-nv Jacobian of global point attached to given body
void mj_jac(const mjModel* m, const mjData* d,
            mjtNum* jacp, mjtNum* jacr, const mjtNum point[3], int body) {
  int nv = m->nv;
  mjtNum offset[3];

  // clear jacobians, compute offset if required
  if (jacp) {
    mju_zero(jacp, 3*nv);
    mju_sub3(offset, point, d->subtree_com+3*m->body_rootid[body]);
  }
  if (jacr) {
    mju_zero(jacr, 3*nv);
  }

  // skip fixed bodies
  body = m->body_weldid[body];

  // weld root has no dofs: nothing to do
  if (m->body_dofnum[body] == 0) {
    return;
  }

  // get last dof that affects this (as well as the original) body
  int i = m->body_dofadr[body] + m->body_dofnum[body] - 1;

  // backward pass over dof ancestor chain
  while (i >= 0) {
    const mjtNum* cdof = d->cdof+6*i;

    // construct rotation and translation jacobian column
    writeJacCol(jacp, jacr, cdof, offset, i, nv);

    // advance to parent dof
    i = m->dof_parentid[i];
  }
}


// compute body Jacobian
void mj_jacBody(const mjModel* m, const mjData* d, mjtNum* jacp, mjtNum* jacr, int body) {
  mj_jac(m, d, jacp, jacr, d->xpos+3*body, body);
}


// compute body-com Jacobian
void mj_jacBodyCom(const mjModel* m, const mjData* d, mjtNum* jacp, mjtNum* jacr, int body) {
  mj_jac(m, d, jacp, jacr, d->xipos+3*body, body);
}


// compute subtree-com Jacobian
void mj_jacSubtreeCom(const mjModel* m, mjData* d, mjtNum* jacp, int body) {
  int nv = m->nv;
  mj_markStack(d);
  mjtNum* jacp_b = mjSTACKALLOC(d, 3*nv, mjtNum);

  // clear output
  mju_zero(jacp, 3*nv);

  // forward pass starting from body
  for (int b=body; b < m->nbody; b++) {
    // end of body subtree, break from the loop
    if (b > body && m->body_parentid[b] < body) {
      break;
    }

    // b is in the body subtree, add mass-weighted Jacobian into jacp
    mj_jac(m, d, jacp_b, NULL, d->xipos+3*b, b);
    mju_addToScl(jacp, jacp_b, m->body_mass[b], 3*nv);
  }

  // normalize by subtree mass
  mju_scl(jacp, jacp, 1/m->body_subtreemass[body], 3*nv);

  mj_freeStack(d);
}


// compute geom Jacobian
void mj_jacGeom(const mjModel* m, const mjData* d, mjtNum* jacp, mjtNum* jacr, int geom) {
  mj_jac(m, d, jacp, jacr, d->geom_xpos + 3*geom, m->geom_bodyid[geom]);
}


// compute site Jacobian
void mj_jacSite(const mjModel* m, const mjData* d, mjtNum* jacp, mjtNum* jacr, int site) {
  mj_jac(m, d, jacp, jacr, d->site_xpos + 3*site, m->site_bodyid[site]);
}


// compute translation Jacobian of point, and rotation Jacobian of axis
void mj_jacPointAxis(const mjModel* m, mjData* d, mjtNum* jacPoint, mjtNum* jacAxis,
                     const mjtNum point[3], const mjtNum axis[3], int body) {
  int nv = m->nv;

  // get full Jacobian of point
  mj_markStack(d);
  mjtNum* jacp = (jacPoint ? jacPoint : mjSTACKALLOC(d, 3*nv, mjtNum));
  mjtNum* jacr = mjSTACKALLOC(d, 3*nv, mjtNum);
  mj_jac(m, d, jacp, jacr, point, body);

  // jacAxis_col = cross(jacr_col, axis)
  if (jacAxis) {
    for (int i=0; i < nv; i++) {
      jacAxis[     i] = jacr[  nv+i]*axis[2] - jacr[2*nv+i]*axis[1];
      jacAxis[  nv+i] = jacr[2*nv+i]*axis[0] - jacr[     i]*axis[2];
      jacAxis[2*nv+i] = jacr[     i]*axis[1] - jacr[  nv+i]*axis[0];
    }
  }

  mj_freeStack(d);
}


// compute 3/6-by-nv sparse Jacobian of global point attached to given body
void mj_jacSparse(const mjModel* m, const mjData* d,
                  mjtNum* jacp, mjtNum* jacr, const mjtNum* point, int body,
                  int NV, const int* chain, int flg_skipcommon) {
  // clear jacobians
  if (jacp) {
    mju_zero(jacp, 3*NV);
  }
  if (jacr) {
    mju_zero(jacr, 3*NV);
  }

  // compute point-com offset
  mjtNum offset[3];
  mju_sub3(offset, point, d->subtree_com+3*m->body_rootid[body]);

  // skip fixed bodies
  body = m->body_weldid[body];

  // weld root has no dofs: nothing to do
  if (m->body_dofnum[body] == 0) {
    return;
  }

  // get last dof that affects this (as well as the original) body
  int da = m->body_dofadr[body] + m->body_dofnum[body] - 1;

  // start at the end of the chain (chain is in increasing order)
  int ci = NV-1;

  // backward pass over dof ancestor chain
  while (da >= 0) {
    // find chain index for this dof
    while (ci >= 0 && chain[ci] > da) {
      ci--;
    }

    // dof not in chain: skip if shared dofs are excluded, otherwise SHOULD NOT OCCUR
    if (ci < 0 || chain[ci] != da) {
      if (flg_skipcommon) {
        da = m->dof_parentid[da];
        continue;
      }
      mjERROR("dof index %d not found in chain", da);
    }

    const mjtNum* cdof = d->cdof + 6*da;

    // construct rotation and translation jacobian column
    writeJacCol(jacp, jacr, cdof, offset, ci, NV);

    // advance to parent dof
    da = m->dof_parentid[da];
  }
}


// sparse Jacobian difference for simple body contacts
//   writes only [start, start + body_dofnum[body]); outputs are not zeroed
static void mj_jacSparseSimple(const mjModel* m, const mjData* d,
                               mjtNum* jacdifp, mjtNum* jacdifr, const mjtNum* point,
                               int body, int flg_second, int NV, int start) {
  // compute point-com offset
  mjtNum offset[3];
  mju_sub3(offset, point, d->subtree_com+3*m->body_rootid[body]);

  // skip fixed body
  if (!m->body_dofnum[body]) {
    return;
  }

  // process dofs
  int ci = start;
  int end = m->body_dofadr[body] + m->body_dofnum[body];
  for (int da=m->body_dofadr[body]; da < end; da++) {
    const mjtNum* cdof = d->cdof+6*da;

    // construct rotation jacobian
    if (jacdifr) {
      // plus sign
      if (flg_second) {
        jacdifr[ci+0*NV] = cdof[0];
        jacdifr[ci+1*NV] = cdof[1];
        jacdifr[ci+2*NV] = cdof[2];
      }

      // minus sign
      else {
        jacdifr[ci+0*NV] = -cdof[0];
        jacdifr[ci+1*NV] = -cdof[1];
        jacdifr[ci+2*NV] = -cdof[2];
      }
    }

    // construct translation jacobian (correct for rotation)
    if (jacdifp) {
      mjtNum tmp[3];
      mji_cross(tmp, cdof, offset);

      // plus sign
      if (flg_second) {
        jacdifp[ci+0*NV] = (cdof[3] + tmp[0]);
        jacdifp[ci+1*NV] = (cdof[4] + tmp[1]);
        jacdifp[ci+2*NV] = (cdof[5] + tmp[2]);
      }

      // minus sign
      else {
        jacdifp[ci+0*NV] = -(cdof[3] + tmp[0]);
        jacdifp[ci+1*NV] = -(cdof[4] + tmp[1]);
        jacdifp[ci+2*NV] = -(cdof[5] + tmp[2]);
      }
    }

    // advance jacdif counter
    ci++;
  }
}


// dense or sparse Jacobian difference for two body points: pos2 - pos1, global
int mj_jacDifPair(const mjModel* m, const mjData* d, int* chain,
                  int b1, int b2, const mjtNum pos1[3], const mjtNum pos2[3],
                  mjtNum* jac1p, mjtNum* jac2p, mjtNum* jacdifp,
                  mjtNum* jac1r, mjtNum* jac2r, mjtNum* jacdifr,
                  int issparse, int flg_skipcommon) {
  // simple path concatenates the dofs of two simple bodies, so they must differ
  int issimple = (b1 != b2 && m->body_simple[b1] && m->body_simple[b2]);
  int NV = m->nv;

  // skip if no DOFs
  if (!NV) {
    return 0;
  }

  // construct merged chain of body dofs
  if (issparse) {
    if (issimple) {
      NV = mj_mergeChainSimple(m, chain, b1, b2);
    } else {
      NV = mj_mergeChain(m, chain, b1, b2, flg_skipcommon);
    }
  }

  // skip if empty chain
  if (!NV) {
    return 0;
  }

  // count-only mode
  if (!jacdifp && !jacdifr && !jac1p && !jac1r) {
    return NV;
  }

  // sparse case
  if (issparse) {
    // simple: fast processing
    if (issimple) {
      // first body
      mj_jacSparseSimple(m, d, jacdifp, jacdifr, pos1, b1, 0, NV,
                         b1 < b2 ? 0 : m->body_dofnum[b2]);

      // second body
      mj_jacSparseSimple(m, d, jacdifp, jacdifr, pos2, b2, 1, NV,
                         b2 < b1 ? 0 : m->body_dofnum[b1]);
    }

    // regular processing
    else {
      // Jacobians
      mj_jacSparse(m, d, jac1p, jac1r, pos1, b1, NV, chain, flg_skipcommon);
      mj_jacSparse(m, d, jac2p, jac2r, pos2, b2, NV, chain, flg_skipcommon);

      // differences
      if (jacdifp) {
        mju_sub(jacdifp, jac2p, jac1p, 3*NV);
      }
      if (jacdifr) {
        mju_sub(jacdifr, jac2r, jac1r, 3*NV);
      }
    }
  }

  // dense case
  else {
    // Jacobians
    mj_jac(m, d, jac1p, jac1r, pos1, b1);
    mj_jac(m, d, jac2p, jac2r, pos2, b2);

    // differences
    if (jacdifp) {
      mju_sub(jacdifp, jac2p, jac1p, 3*NV);
    }
    if (jacdifr) {
      mju_sub(jacdifr, jac2r, jac1r, 3*NV);
    }
  }

  return NV;
}


// sort dynamic welded bodies by treeid (which orders tree_dofadr) and merge duplicates (summing
// weights when non-NULL); return unique count if all distinct welded bodies lie in distinct trees
// and fit in maxn, else -1
int mj_jacDisjointBodies(const mjModel* m, int n, const int* body, const mjtNum* weight,
                         int* out_bw, mjtNum* out_w, int maxn) {
  int u = 0;
  int has_w = (weight != NULL && out_w != NULL);
  const int* treeid = m->body_treeid;
  for (int i=0; i < n; i++) {
    int bw = m->body_weldid[body[i]];
    if (m->body_dofnum[bw] == 0) {
      continue;
    }
    int t = treeid[bw];
    int lo = 0, hi = u;
    if (u && treeid[out_bw[u-1]] < t) {
      lo = u;
    } else {
      while (lo < hi) {
        int mid = (lo + hi) >> 1;
        if (treeid[out_bw[mid]] < t) {
          lo = mid + 1;
        } else {
          hi = mid;
        }
      }
    }
    if (lo < u && treeid[out_bw[lo]] == t) {
      if (out_bw[lo] == bw) {
        if (has_w) {
          out_w[lo] += weight[i];
        }
        continue;
      }
      return -1;
    }
    if (u >= maxn) {
      return -1;
    }
    if (lo < u) {
      int cnt = u - lo;
      memmove(out_bw + lo + 1, out_bw + lo, cnt * sizeof(int));
      if (has_w) {
        memmove(out_w + lo + 1, out_w + lo, cnt * sizeof(mjtNum));
      }
    }
    out_bw[lo] = bw;
    if (has_w) {
      out_w[lo] = weight[i];
    }
    u++;
  }
  return u;
}


// compute packed sparse Jacobian (translational, optionally followed by rotational) for one body
static void jacBodySparse(const mjModel* m, const mjData* d, mjtNum* jac, int flg_rot,
                          const mjtNum point[3], int body, int NV, const int* chain) {
  mjtNum* jr = flg_rot ? jac + 3*NV : NULL;
  if (m->body_simple[body]) {
    mj_jacSparseSimple(m, d, jac, jr, point, body, 1, NV, 0);
  } else {
    mj_jacSparse(m, d, jac, jr, point, body, NV, chain, /*flg_skipcommon=*/0);
  }
}


// dense or sparse weighted sum of multiple body Jacobians at same point
int mj_jacSum(const mjModel* m, mjData* d, int* chain,
              int n, const int* body, const mjtNum* weight,
              const mjtNum point[3], mjtNum* jacp, mjtNum* jacr, int flg_rot) {
  int nv = m->nv, NV;
  flg_rot = flg_rot && jacr;
  if (n <= 0) {
    return 0;
  }

  // dense: accumulate each body's ancestor chain directly without per-body mj_jac / memset
  if (!mj_isSparse(m)) {
    mju_zero(jacp, 3*nv);
    if (flg_rot) {
      mju_zero(jacr, 3*nv);
    }

    for (int k=0; k < n; k++) {
      mjtNum w = weight[k];
      int b = m->body_weldid[body[k]];
      if (!w || !m->body_dofnum[b]) {
        continue;
      }

      mjtNum offset[3];
      mju_sub3(offset, point, d->subtree_com+3*m->body_rootid[b]);
      int j = m->body_dofadr[b] + m->body_dofnum[b] - 1;
      while (j >= 0) {
        const mjtNum* cdof = d->cdof + 6*j;
        if (!cdof[0] && !cdof[1] && !cdof[2]) {
          jacp[j+0*nv] += w * cdof[3];
          jacp[j+1*nv] += w * cdof[4];
          jacp[j+2*nv] += w * cdof[5];
        } else {
          if (flg_rot) {
            jacr[j+0*nv] += w * cdof[0];
            jacr[j+1*nv] += w * cdof[1];
            jacr[j+2*nv] += w * cdof[2];
          }
          mjtNum tmp[3];
          mji_cross(tmp, cdof, offset);
          jacp[j+0*nv] += w * (cdof[3] + tmp[0]);
          jacp[j+1*nv] += w * (cdof[4] + tmp[1]);
          jacp[j+2*nv] += w * (cdof[5] + tmp[2]);
        }
        j = m->dof_parentid[j];
      }
    }
    return nv;
  }

  // sparse disjoint-tree fast path: avoid O(n^2) mju_addToSparseMat merges when all dynamic
  // welded bodies lie in distinct kinematic trees (the common case for flex contacts)
  {
    int dyn_bw[2*mjMAXFLEXINTERPW];
    mjtNum dyn_w[2*mjMAXFLEXINTERPW];
    int u = mj_jacDisjointBodies(m, n, body, weight, dyn_bw, dyn_w, 2*mjMAXFLEXINTERPW);
    if (u >= 0) {
      if (!u) {
        return 0;
      }
      NV = 0;
      int any_nonsimple = 0;
      for (int k=0; k < u; k++) {
        int bw = dyn_bw[k];
        if (m->body_simple[bw]) {
          NV += m->body_dofnum[bw];
        } else {
          NV += mj_bodyChain(m, bw, chain);
          any_nonsimple = 1;
        }
      }
      mjtNum* jtmp = NULL;
      if (any_nonsimple) {
        mj_markStack(d);
        jtmp = mjSTACKALLOC(d, flg_rot ? 6*nv : 3*nv, mjtNum);
      }
      int pos = 0;
      for (int k=0; k < u; k++) {
        int bw = dyn_bw[k];
        mjtNum w = dyn_w[k];
        if (m->body_simple[bw] == 2) {
          int da = m->body_dofadr[bw], bnv = m->body_dofnum[bw];
          for (int r=0; r < bnv; r++) {
            chain[pos+r] = da + r;
            const mjtNum* cdof = d->cdof + 6*(da+r);
            jacp[0*NV+pos+r] = w * cdof[3];
            jacp[1*NV+pos+r] = w * cdof[4];
            jacp[2*NV+pos+r] = w * cdof[5];
            if (flg_rot) {
              jacr[0*NV+pos+r] = 0;
              jacr[1*NV+pos+r] = 0;
              jacr[2*NV+pos+r] = 0;
            }
          }
          pos += bnv;
        } else if (m->body_simple[bw]) {
          int da = m->body_dofadr[bw], bnv = m->body_dofnum[bw];
          for (int r=0; r < bnv; r++) {
            chain[pos+r] = da + r;
          }
          mj_jacSparseSimple(m, d, jacp, flg_rot ? jacr : NULL, point, bw, 1, NV, pos);
          if (w != 1) {
            for (int row=0; row < 3; row++) {
              mju_scl(jacp + row*NV + pos, jacp + row*NV + pos, w, bnv);
              if (flg_rot) {
                mju_scl(jacr + row*NV + pos, jacr + row*NV + pos, w, bnv);
              }
            }
          }
          pos += bnv;
        } else {
          int bnv = mj_bodyChain(m, bw, chain + pos);
          mjtNum* jr = flg_rot ? jtmp + 3*bnv : NULL;
          mj_jacSparse(m, d, jtmp, jr, point, bw, bnv, chain + pos, /*flg_skipcommon=*/0);
          for (int row=0; row < 3; row++) {
            mju_scl(jacp + row*NV + pos, jtmp + row*bnv, w, bnv);
            if (flg_rot) {
              mju_scl(jacr + row*NV + pos, jr + row*bnv, w, bnv);
            }
          }
          pos += bnv;
        }
      }
      if (any_nonsimple) {
        mj_freeStack(d);
      }
      return NV;
    }
  }

  // sparse general merge (shared kinematic trees)
  mj_markStack(d);
  mjtNum* jtmp = mjSTACKALLOC(d, flg_rot ? 6*nv : 3*nv, mjtNum);
  mjtNum* jac = mjSTACKALLOC(d, flg_rot ? 6*nv : 3*nv, mjtNum);
  mjtNum* buf = mjSTACKALLOC(d, flg_rot ? 6*nv : 3*nv, mjtNum);
  int* buf_ind = mjSTACKALLOC(d, nv, int);
  int* bodychain = mjSTACKALLOC(d, nv, int);

  // set first (rotational rows packed right after the translational rows, at offset 3*NV)
  NV = mj_bodyChain(m, body[0], chain);
  if (NV) {
    // get Jacobian
    jacBodySparse(m, d, jac, flg_rot, point, body[0], NV, chain);

    // apply weight
    mju_scl(jac, jac, weight[0], flg_rot ? 6*NV : 3*NV);
  }

  // accumulate remaining
  for (int i=1; i < n; i++) {
    // get body chain and Jacobian
    int bodyNV = mj_bodyChain(m, body[i], bodychain);
    if (!bodyNV) {
      continue;
    }
    jacBodySparse(m, d, jtmp, flg_rot, point, body[i], bodyNV, bodychain);

    // combine sparse matrices
    NV = mju_addToSparseMat(jac, jtmp, nv, flg_rot ? 6 : 3, weight[i],
                            NV, bodyNV, chain, bodychain, buf, buf_ind);
  }

  // split the packed block into the separate output buffers (each NV-packed)
  mju_copy(jacp, jac, 3*NV);
  if (flg_rot) {
    mju_copy(jacr, jac + 3*NV, 3*NV);
  }

  mj_freeStack(d);

  return NV;
}


// compute barycentric weights w of the point closest to p on the simplex with n vertices x
static void simplexWeights(mjtNum w[4], const mjtNum p[3], const mjtNum* x[4], int n) {
  // vertex
  if (n == 1) {
    w[0] = 1;
  }

  // segment
  else if (n == 2) {
    mjtNum ab[3], ap[3];
    mju_sub3(ab, x[1], x[0]);
    mju_sub3(ap, p, x[0]);
    mjtNum len2 = mju_dot3(ab, ab);
    mjtNum t = len2 > mjMINVAL ? mju_clip(mju_dot3(ap, ab) / len2, 0, 1) : 0;
    w[0] = 1 - t;
    w[1] = t;
  }

  // triangle
  else if (n == 3) {
    mjc_triWeights(w, p, x[0], x[1], x[2]);
  }

  // tetrahedron
  else {
    // solve p - x0 = sum_i w_i (x_i - x0) with Cramer's rule, done if p is inside
    mjtNum e1[3], e2[3], e3[3], ep[3], c[3];
    mju_sub3(e1, x[1], x[0]);
    mju_sub3(e2, x[2], x[0]);
    mju_sub3(e3, x[3], x[0]);
    mju_sub3(ep, p, x[0]);
    mji_cross(c, e2, e3);
    mjtNum det = mju_dot3(e1, c);
    if (mju_abs(det) > mjMINVAL) {
      w[1] = mju_dot3(ep, c) / det;
      mji_cross(c, ep, e3);
      w[2] = mju_dot3(e1, c) / det;
      mji_cross(c, e2, ep);
      w[3] = mju_dot3(e1, c) / det;
      w[0] = 1 - w[1] - w[2] - w[3];
      if (w[0] >= 0 && w[1] >= 0 && w[2] >= 0 && w[3] >= 0) {
        return;
      }
    }

    // p is outside: closest point on the faces, face i is opposite vertex i
    static const int face[4][3] = {{1, 2, 3}, {0, 2, 3}, {0, 1, 3}, {0, 1, 2}};
    mjtNum mindist = mjMAXVAL;
    mju_fill(w, 0.25, 4);
    for (int i=0; i < 4; i++) {
      const int* f = face[i];
      mjtNum wf[3], cp[3] = {0, 0, 0};
      mjc_triWeights(wf, p, x[f[0]], x[f[1]], x[f[2]]);
      for (int k=0; k < 3; k++) {
        mju_addToScl3(cp, x[f[k]], wf[k]);
      }
      mjtNum dist = mju_dist3(cp, p);
      if (dist < mindist) {
        mindist = dist;
        w[i] = 0;
        for (int k=0; k < 3; k++) {
          w[f[k]] = wf[k];
        }
      }
    }
  }

  // degenerate simplex: uniform weights
  for (int i=0; i < n; i++) {
    if (mju_isBad(w[i])) {
      mju_fill(w, 1.0/n, n);
      return;
    }
  }
}


// world position of (global) lattice node n of interpolated flex f
void mj_flexNodePos(const mjModel* m, const mjData* d, int f, int n, mjtNum pos[3]) {
  int b = m->flex_nodebodyid[n];
  const mjtNum* off = m->flex_node + 3*n;
  if (m->flex_centered[f] || (off[0] == 0 && off[1] == 0 && off[2] == 0)) {
    mju_copy3(pos, d->xpos + 3*b);
  } else {
    mju_mulMatVec3(pos, d->xmat + 9*b, off);
    mju_addTo3(pos, d->xpos + 3*b);
  }
}


//---------------------------- flex interpolation --------------------------------------------------
// Vertex interpolation of interpolated flexes (flex_interp != 0):
//   flex_interp > 0: Lagrange basis of order flex_interp in the vertex's active cell.
//   flex_interp < 0: 4-node linear barycentric binding onto the shrink-wrapped coarse cage.

// cold error helper so flexPointBasis inlines without allocating mjERROR's stack buffer
static mjNOINLINE void flexOrderError(int order, int f) {
  mjERROR("unsupported interpolation order %d of flex %d", order, f);
}


// Lagrange basis of a point at [0,1]^3 reference coordinates of volumetric interpolated flex f
// in its active cell (or precomputed cell >= 0, e.g. flex_vertcell), return number of nodes
static int flexPointBasis(const mjModel* m, int f, const mjtNum coord[3], int cell,
                          int nodeindices[27], mjtNum basis[27]) {
  int order = m->flex_interp[f];
  if (order < 1 || order > 2) {
    flexOrderError(order, f);
  }
  const int* cellnum = m->flex_cellnum + 3*f;
  if (cell < 0) {
    int adr = m->flex_celladr[f];
    const mjtBool* cellempty = adr < 0 ? NULL : m->flex_cellempty + adr;
    cell = mju_flexActiveCell(coord, cellnum, cellempty);
  }
  mjtNum local[3];
  int npc = mju_cellLookup(coord, cellnum, order, cell, local, nodeindices);
  mju_evalBasisArray(basis, local, order);
  return npc;
}


// complete a lattice node vector in place (no-op: shell cages have no interior nodes)
void mj_flexInterpNodes(const mjModel* m, int f, mjtNum* nodevec) {
  (void)m;
  (void)f;
  (void)nodevec;
}


// compute base lattice node index and 1D basis values p[axis][0..order] for a point in grid
// (cell resolution shared with mju_cellLookup via mju_flexCellLocal)
static mjALWAYS_INLINE int flexPointBase1D(const mjModel* m, int f, const mjtNum coord[3],
                                           const int cellnum[3], int cell, int order,
                                           int nyz_g, int nz_g, mjtNum p[3][3]) {
  if (cell < 0) {
    int adr = m->flex_celladr[f];
    const mjtBool* cellempty = adr < 0 ? NULL : m->flex_cellempty + adr;
    cell = mju_flexActiveCell(coord, cellnum, cellempty);
  }
  int ijk[3];
  mjtNum local[3];
  mju_flexCellLocal(ijk, local, coord, cellnum, cell);
  int ci = ijk[0], cj = ijk[1], ck = ijk[2];

  for (int d=0; d < 3; d++) {
    for (int i=0; i <= order; i++) {
      p[d][i] = mju_flexPhi(local[d], i, order);
    }
  }
  return (ci*order)*nyz_g + (cj*order)*nz_g + ck*order;
}


// interleave 3 vectors of 4 lanes (x, y, z) into 4 contiguous 3D triplets
static inline void flexStore4x3(mjtNum* restrict out, mjtNum4 rx, mjtNum4 ry, mjtNum4 rz) {
  mjtNum4 r3 = v4_splat(0);
  v4_transpose(&rx, &ry, &rz, &r3);
  v4_store3(out+0, rx);
  v4_store3(out+3, ry);
  v4_store3(out+6, rz);
  v4_store3(out+9, r3);
}


// evaluate 1D Lagrange basis functions for 4 vertices in SIMD (bit-exact with mju_flexPhi)
static inline void flexBasis1D(mjtNum4 p[3], mjtNum4 s, int order) {
  mjtNum4 one = v4_splat(1);
  if (order == 1) {
    p[0] = v4_sub(one, s);
    p[1] = s;
  } else {
    // match mju_flexPhi(s, i, 2) evaluation order: 2*s*s - 3*s + 1, 4*(s - s*s), 2*s*s - s
    mjtNum4 two_ss = v4_mul(v4_mul(v4_splat(2), s), s);
    p[0] = v4_add(v4_sub(two_ss, v4_mul(v4_splat(3), s)), one);
    p[1] = v4_mul(v4_splat(4), v4_sub(s, v4_mul(s, s)));
    p[2] = v4_sub(two_ss, s);
  }
}


// deinterleave the (order+1)^3 nodes of one cell into contiguous x/y/z arrays so the
// SoA SIMD inner loop can broadcast each scalar with a single memory load (vbroadcastsd)
static inline void flexLoadCellSoA(mjtNum* nx, mjtNum* ny, mjtNum* nz,
                                   const mjtNum* nvec, int base, int order,
                                   int nyz_g, int nz_g) {
  int n = order + 1;
  int idx = 0;
  for (int li=0; li < n; li++) {
    const mjtNum* row_i = nvec + 3*(base + li*nyz_g);
    for (int lj=0; lj < n; lj++) {
      const mjtNum* row = row_i + 3*(lj*nz_g);
      for (int lk=0; lk < n; lk++, idx++) {
        nx[idx] = row[3*lk+0];
        ny[idx] = row[3*lk+1];
        nz[idx] = row[3*lk+2];
      }
    }
  }
}


// evaluate 4 vertices sharing one cell in SoA SIMD (bit-exact with mju_evalBasisArray)
static inline void flexEvalVert4Same(mjtNum* restrict out,
                                     const mjtNum* nx, const mjtNum* ny, const mjtNum* nz,
                                     int order, mjtNum4 s0, mjtNum4 s1, mjtNum4 s2) {
  int n = order + 1;
  mjtNum4 p0[3], p1[3], p2[3];
  flexBasis1D(p0, s0, order);
  flexBasis1D(p1, s1, order);
  flexBasis1D(p2, s2, order);

  // accumulate in the exact (li, lj, lk) order of mju_evalBasisArray + mju_addToScl3
  mjtNum4 rx = v4_splat(0), ry = v4_splat(0), rz = v4_splat(0);
  int idx = 0;
  for (int li=0; li < n; li++) {
    for (int lj=0; lj < n; lj++) {
      mjtNum4 w01 = v4_mul(p0[li], p1[lj]);
      for (int lk=0; lk < n; lk++, idx++) {
        mjtNum4 w = v4_mul(w01, p2[lk]);
        rx = v4_add(rx, v4_mul(v4_splat(nx[idx]), w));
        ry = v4_add(ry, v4_mul(v4_splat(ny[idx]), w));
        rz = v4_add(rz, v4_mul(v4_splat(nz[idx]), w));
      }
    }
  }
  flexStore4x3(out, rx, ry, rz);
}


// evaluate interpolated vertex vectors for compile-time order 1 (trilinear) or 2 (quadratic)
// in 4-vertex SoA SIMD for same-cell quads (bit-exact with mju_evalBasisArray)
static mjALWAYS_INLINE void flexInterpVertOrder(const mjModel* m, int f, int order,
                                                const mjtNum* restrict nvec,
                                                mjtNum* restrict vvec) {
  int nvert = m->flex_vertnum[f];
  if (!nvert) {
    return;
  }

  const int* cellnum = m->flex_cellnum + 3*f;
  int cx = cellnum[0], cy = cellnum[1], cz = cellnum[2];
  int ncell = cx * cy * cz;
  int nz_g = cz*order + 1;
  int nyz_g = (cy*order + 1) * nz_g;
  int vadr = m->flex_vertadr[f];
  const mjtNum* vert0 = m->flex_vert0 + 3*vadr;
  const int* vertcell = m->flex_vertcell + vadr;

  mjtNum4 vcx = v4_splat((mjtNum)cx);
  mjtNum4 vcy = v4_splat((mjtNum)cy);
  mjtNum4 vcz = v4_splat((mjtNum)cz);
  mjtNum4 zero = v4_splat(0), one = v4_splat(1);

  // cached deinterleaved nodes and SIMD cell origin of the last same-cell quad
  mjtNum nx[27], ny[27], nz[27];
  mjtNum4 vci = zero, vcj = zero, vck = zero;
  int last_cell = -1;

  int v = 0;
  while (v < nvert) {
    if (v+3 < nvert) {
      int c0 = vertcell[v];
      if ((unsigned)c0 < (unsigned)ncell &&
          c0 == vertcell[v+1] && c0 == vertcell[v+2] && c0 == vertcell[v+3]) {
        // same-cell quad fast path: cache cell origin and SoA nodes once per cell run
        if (c0 != last_cell) {
          last_cell = c0;
          int ck = c0 % cz;
          int cj = (c0 / cz) % cy;
          int ci = c0 / (cy*cz);
          vci = v4_splat((mjtNum)ci);
          vcj = v4_splat((mjtNum)cj);
          vck = v4_splat((mjtNum)ck);
          int base = (ci*order)*nyz_g + (cj*order)*nz_g + ck*order;
          flexLoadCellSoA(nx, ny, nz, nvec, base, order, nyz_g, nz_g);
        }

        mjtNum4 u0, u1, u2;
        v4_load4x3(vert0+3*v, &u0, &u1, &u2);
        mjtNum4 s0 = v4_sub(v4_mul(u0, vcx), vci);
        mjtNum4 s1 = v4_sub(v4_mul(u1, vcy), vcj);
        mjtNum4 s2 = v4_sub(v4_mul(u2, vcz), vck);

        // ordered comparisons reject clamped/extrapolated coords and NaN
        mjtMask4 in0 = v4_and(v4_cmpge(s0, zero), v4_cmple(s0, one));
        mjtMask4 in1 = v4_and(v4_cmpge(s1, zero), v4_cmple(s1, one));
        mjtMask4 in2 = v4_and(v4_cmpge(s2, zero), v4_cmple(s2, one));
        if (v4_all(v4_and(in0, v4_and(in1, in2)))) {
          flexEvalVert4Same(vvec+3*v, nx, ny, nz, order, s0, s1, s2);
          v += 4;
          continue;
        }
      }
    }

    // scalar fallback for mixed-cell quads, clamped/uncached coords, and trailing 0..3 vertices
    mjtNum p[3][3];
    int base = flexPointBase1D(m, f, vert0+3*v, cellnum, vertcell[v], order, nyz_g, nz_g, p);
    mjtNum r[3] = {0, 0, 0};
    for (int li=0; li <= order; li++) {
      mjtNum w0 = p[0][li];
      const mjtNum* row_i = nvec + 3*(base + li*nyz_g);
      for (int lj=0; lj <= order; lj++) {
        mjtNum w01 = w0 * p[1][lj];
        const mjtNum* row = row_i + 3*(lj*nz_g);
        for (int lk=0; lk <= order; lk++) {
          mji_addToScl3(r, row+3*lk, w01 * p[2][lk]);
        }
      }
    }
    mju_copy3(vvec+3*v, r);
    v++;
  }
}


// transpose-accumulate vertex vectors onto lattice nodes for compile-time order 1 or 2
static mjALWAYS_INLINE void flexInterpVertTOrder(const mjModel* m, int f, int order,
                                                 const mjtNum* restrict vvec,
                                                 mjtNum* restrict nvec) {
  const int* cellnum = m->flex_cellnum + 3*f;
  int nz_g = cellnum[2]*order + 1;
  int nyz_g = (cellnum[1]*order + 1) * nz_g;
  int vadr = m->flex_vertadr[f];
  int nvert = m->flex_vertnum[f];

  for (int v=0; v < nvert; v++) {
    const mjtNum* x = vvec + 3*v;
    if (!x[0] && !x[1] && !x[2]) {
      continue;
    }
    int g = vadr + v;
    mjtNum p[3][3];
    int base = flexPointBase1D(m, f, m->flex_vert0 + 3*g, cellnum, m->flex_vertcell[g],
                               order, nyz_g, nz_g, p);
    for (int li=0; li <= order; li++) {
      mjtNum w0 = p[0][li];
      mjtNum* row_i = nvec + 3*(base + li*nyz_g);
      for (int lj=0; lj <= order; lj++) {
        mjtNum w01 = w0 * p[1][lj];
        mjtNum* row = row_i + 3*(lj*nz_g);
        for (int lk=0; lk <= order; lk++) {
          mji_addToScl3(row + 3*lk, x, w01 * p[2][lk]);
        }
      }
    }
  }
}


// vertex vectors of interpolated flex f from its node vector
void mj_flexInterpVert(const mjModel* m, int f, const mjtNum* nodevec, mjtNum* vertvec) {
  int interp = m->flex_interp[f];
  if (interp < 0) {
    int nvert = m->flex_vertnum[f];
    int cvadr = m->flex_cagevertadr[f];
    const int* vn = m->flex_vertnode + 4*cvadr;
    const mjtNum* vw = m->flex_vertweight + 4*cvadr;
    for (int v=0; v < nvert; v++) {
      const int* ni = vn + 4*v;
      const mjtNum* wi = vw + 4*v;
      const mjtNum* x0 = nodevec + 3*ni[0];
      const mjtNum* x1 = nodevec + 3*ni[1];
      const mjtNum* x2 = nodevec + 3*ni[2];
      const mjtNum* x3 = nodevec + 3*ni[3];
      mjtNum w0 = wi[0], w1 = wi[1], w2 = wi[2], w3 = wi[3];
      mjtNum* dst = vertvec + 3*v;
      dst[0] = w0*x0[0] + w1*x1[0] + w2*x2[0] + w3*x3[0];
      dst[1] = w0*x0[1] + w1*x1[1] + w2*x2[1] + w3*x3[1];
      dst[2] = w0*x0[2] + w1*x1[2] + w2*x2[2] + w3*x3[2];
    }
    return;
  }
  if (interp == 1) {
    flexInterpVertOrder(m, f, 1, nodevec, vertvec);
  } else if (interp == 2) {
    flexInterpVertOrder(m, f, 2, nodevec, vertvec);
  } else {
    flexOrderError(interp, f);
  }
}


// transpose of mj_flexInterpVert: accumulate vertex vectors onto the flex nodes
static void flexInterpVertT(const mjModel* m, int f, const mjtNum* vertvec, mjtNum* nodevec) {
  int interp = m->flex_interp[f];
  if (interp < 0) {
    int nvert = m->flex_vertnum[f];
    int cvadr = m->flex_cagevertadr[f];
    const int* vn = m->flex_vertnode + 4*cvadr;
    const mjtNum* vw = m->flex_vertweight + 4*cvadr;
    for (int v=0; v < nvert; v++) {
      const mjtNum* x = vertvec + 3*v;
      if (!x[0] && !x[1] && !x[2]) {
        continue;
      }
      const int* ni = vn + 4*v;
      const mjtNum* wi = vw + 4*v;
      for (int k=0; k < 4; k++) {
        if (wi[k]) {
          mji_addToScl3(nodevec + 3*ni[k], x, wi[k]);
        }
      }
    }
    return;
  }
  if (interp == 1) {
    flexInterpVertTOrder(m, f, 1, vertvec, nodevec);
  } else if (interp == 2) {
    flexInterpVertTOrder(m, f, 2, vertvec, nodevec);
  } else {
    flexOrderError(interp, f);
  }
}


// append (k, w) or add w to existing key via 256-slot open-addressed index table
_Static_assert(mjMAXFLEXINTERPW <= 127, "mjMAXFLEXINTERPW must fit in signed char hash slot");
static inline int flexAddWeightHash(int* key, mjtNum* weight, signed char slot[256],
                                    int n, int cap, int k, mjtNum w) {
  // Knuth multiplicative hash
  unsigned h = ((unsigned)k * 2654435761u) >> 24;
  for (;; h = (h + 1) & 255) {
    int idx = slot[h];
    if (idx < 0) {
      if (n >= cap) {
        mjERROR("too many interpolation weights (max %d)", cap);
      }
      slot[h] = (signed char)n;
      key[n] = k;
      weight[n] = w;
      return n + 1;
    }
    if (key[idx] == k) {
      weight[idx] += w;
      return n;
    }
  }
}


// lattice node weights of coord in active cell (or precomputed cell >= 0) for volume mode
static int flexInterpWeightsCell(const mjModel* m, int f, const mjtNum coord[3], int cell,
                                 int* node, mjtNum* weight) {
  int cnode[27];
  mjtNum cweight[27];
  int npc = flexPointBasis(m, f, coord, cell, cnode, cweight);
  int nn = 0;
  for (int j=0; j < npc; j++) {
    if (cweight[j]) {
      node[nn] = cnode[j];
      weight[nn] = cweight[j];
      nn++;
    }
  }
  return nn;
}


// lattice node weights of a point at [0,1]^3 reference coordinates coord of volumetric flex f
int mj_flexInterpWeights(const mjModel* m, int f, const mjtNum coord[3],
                         int* node, mjtNum* weight) {
  return flexInterpWeightsCell(m, f, coord, -1, node, weight);
}


// node weights of local vertex v of interpolated flex f (both volume and shell cage modes)
int mj_flexVertWeights(const mjModel* m, int f, int v, int* node, mjtNum* weight) {
  if (m->flex_interp[f] < 0) {
    int cv = m->flex_cagevertadr[f] + v;
    const int* ni = m->flex_vertnode + 4*cv;
    const mjtNum* wi = m->flex_vertweight + 4*cv;
    int nn = 0;
    for (int k=0; k < 4; k++) {
      if (!wi[k]) {
        continue;
      }
      int found = 0;
      for (int j=0; j < nn; j++) {
        if (node[j] == ni[k]) {
          weight[j] += wi[k];
          found = 1;
          break;
        }
      }
      if (!found) {
        node[nn] = ni[k];
        weight[nn] = wi[k];
        nn++;
      }
    }
    return nn;
  }
  int gv = m->flex_vertadr[f] + v;
  return flexInterpWeightsCell(m, f, m->flex_vert0 + 3*gv, m->flex_vertcell[gv], node, weight);
}


// compute element vertices and weights for given contact point, return #vertices
//   weights are the barycentric coordinates of the point on the element closest to the contact
//   if v is one of the element vertices, reduce element to fragment
int mj_elemVertWeight(const mjModel* m, const mjData* d, int f, int e, int v,
                      const mjtNum point[3], int* vertid, mjtNum* weight) {
  // get flex info
  int dim = m->flex_dim[f];
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + e*(dim+1);
  const mjtNum* vert = d->flexvert_xpos + 3*m->flex_vertadr[f];

  // save vertex ids and positions, skip vertex v
  int n = 0;
  const mjtNum* x[4];
  for (int i=0; i <= dim; i++) {
    if (edata[i] != v) {
      vertid[n] = m->flex_vertadr[f] + edata[i];
      x[n++] = vert + 3*edata[i];
    }
  }

  // barycentric weights of the closest point on the element or fragment
  simplexWeights(weight, point, x, n);
  return n;
}


// compute bodies and weights of one side of a contact, return number of bodies
//   the weights interpolate the side at the contact point; weight can be NULL
int mj_contactBodyWeight(const mjModel* m, const mjData* d, const mjContact* con, int side,
                         int* body, mjtNum* weight) {
  // geom
  if (con->geom[side] >= 0) {
    body[0] = m->geom_bodyid[con->geom[side]];
    if (weight) {
      weight[0] = 1;
    }
    return 1;
  }

  // flex vertex or element
  int f = con->flex[side];
  int nw;
  int vid[4];
  mjtNum vweight[4];
  if (con->vert[side] >= 0) {
    vid[0] = m->flex_vertadr[f] + con->vert[side];
    vweight[0] = 1;
    nw = 1;
  } else {
    int v = (con->flex[1-side] == f ? con->vert[1-side] : -1);

    // vertex flex without weights: element vertex bodies, skipping v
    if (!weight && !m->flex_interp[f] && !mj_rodHasTwist(m, f)) {
      int dim = m->flex_dim[f];
      const int* edata = m->flex_elem + m->flex_elemdataadr[f] + con->elem[side]*(dim+1);
      int nb = 0;
      for (int k=0; k <= dim; k++) {
        if (edata[k] != v) {
          body[nb++] = m->flex_vertbodyid[m->flex_vertadr[f] + edata[k]];
        }
      }
      return nb;
    }

    nw = mj_elemVertWeight(m, d, f, con->elem[side], v, con->pos, vid, vweight);
  }

  // interpolated flex: node bodies weighted at the contact point
  if (m->flex_interp[f]) {
    if (!m->flex_nodebodyid) {
      return 0;
    }
    int nstart = m->flex_nodeadr[f];
    mjtNum wtmp[mjMAXFLEXINTERPW];
    mjtNum* bw = weight ? weight : wtmp;
    signed char slot[256];
    memset(slot, -1, sizeof(slot));
    int nb = 0;

    if (m->flex_interp[f] < 0) {
      // shell cage mode: blend each vertex's 4 linear cage weights by vweight
      int vadr = m->flex_vertadr[f];
      for (int i=0; i < nw; i++) {
        int node[4];
        mjtNum nweight[4];
        int nn = mj_flexVertWeights(m, f, vid[i] - vadr, node, nweight);
        for (int q=0; q < nn; q++) {
          mjtNum wq = vweight[i] * nweight[q];
          if (wq) {
            nb = flexAddWeightHash(body, bw, slot, nb, mjMAXFLEXINTERPW,
                                   m->flex_nodebodyid[nstart + node[q]], wq);
          }
        }
      }
      return nb;
    }

    mjtNum coord[3];
    int cell = -1;
    if (nw == 1) {
      mju_copy3(coord, m->flex_vert0+3*vid[0]);
      cell = m->flex_vertcell[vid[0]];
    } else {
      mju_zero3(coord);
      for (int i=0; i < nw; i++) {
        mju_addToScl3(coord, m->flex_vert0+3*vid[i], vweight[i]);
      }

      // clip to the box of the blended vertices: rounding can carry the convex blend past a cell
      // face the vertices lie on, adding roundoff weights on nodes of a cell the element misses
      for (int k=0; k < 3; k++) {
        mjtNum lo = m->flex_vert0[3*vid[0]+k], hi = lo;
        for (int i=1; i < nw; i++) {
          lo = mju_min(lo, m->flex_vert0[3*vid[i]+k]);
          hi = mju_max(hi, m->flex_vert0[3*vid[i]+k]);
        }
        coord[k] = mju_clip(coord[k], lo, hi);
      }
    }
    int node[mjMAXFLEXINTERPW];
    mjtNum nweight[mjMAXFLEXINTERPW];
    int nn = flexInterpWeightsCell(m, f, coord, cell, node, nweight);

    // map lattice nodes to their bodies, merging nodes that share a body
    for (int q=0; q < nn; q++) {
      if (nweight[q]) {
        nb = flexAddWeightHash(body, bw, slot, nb, mjMAXFLEXINTERPW,
                               m->flex_nodebodyid[nstart+node[q]], nweight[q]);
      }
    }
    return nb;
  }

  // vertex bodies
  int nb = nw;
  for (int k=0; k < nw; k++) {
    body[k] = m->flex_vertbodyid[vid[k]];
    if (weight) {
      weight[k] = vweight[k];
    }
  }

  // 1D DER rod: append edge twist body and endpoint vertex bodies with 0 translational weight so
  // island discovery, sparse nnz counting, and mj_jacSum include the dofs of mj_rodContactJac
  if (mj_rodHasTwist(m, f) && m->flex_elemnum[f] > 0) {
    int elem = con->elem[side] >= 0 ? con->elem[side] : mj_rodVertElem(m, f, con->vert[side]);
    int v_other = (con->flex[1-side] == f ? con->vert[1-side] : -1);
    const int* edata = m->flex_elem + m->flex_elemdataadr[f] + 2*mjMAX(0, elem);
    if (elem >= 0 && edata[0] != v_other && edata[1] != v_other) {
      int b_extra[3], n_extra = 0;
      b_extra[n_extra++] = m->flex_vertbodyid[m->flex_vertadr[f] + edata[0]];
      b_extra[n_extra++] = m->flex_vertbodyid[m->flex_vertadr[f] + edata[1]];
      int jnt_e = mj_rodEdgeTwistJnt(m, f, elem, NULL);
      if (jnt_e >= 0) {
        b_extra[n_extra++] = m->jnt_bodyid[jnt_e];
      }
      for (int i = 0; i < n_extra; i++) {
        int b = b_extra[i], found = 0;
        for (int k = 0; k < nb; k++) {
          if (body[k] == b) {
            found = 1;
            break;
          }
        }
        if (!found) {
          if (weight) {
            weight[nb] = 0;
          }
          body[nb++] = b;
        }
      }
    }
  }
  return nb;
}


// accumulate one column of point Jacobian time derivative into row-major jacp and jacr
static inline void addJacDotCol(mjtNum* jacp, mjtNum* jacr, const mjtNum* cdof,
                                const mjtNum cdof_dot[6], const mjtNum offset[3],
                                const mjtNum pvel[6], int col, int stride) {
  if (jacr) {
    jacr[col+0*stride] += cdof_dot[0];
    jacr[col+1*stride] += cdof_dot[1];
    jacr[col+2*stride] += cdof_dot[2];
  }
  if (jacp) {
    // first correction term, account for varying cdof
    mjtNum tmp1[3];
    mji_cross(tmp1, cdof_dot, offset);

    // second correction term, account for point translational velocity
    mjtNum tmp2[3];
    mji_cross(tmp2, cdof, pvel + 3);

    jacp[col+0*stride] += cdof_dot[3] + tmp1[0] + tmp2[0];
    jacp[col+1*stride] += cdof_dot[4] + tmp1[1] + tmp2[1];
    jacp[col+2*stride] += cdof_dot[5] + tmp1[2] + tmp2[2];
  }
}


// compute 3/6-by-nv Jacobian time derivative of global point attached to given body
void mj_jacDot(const mjModel* m, const mjData* d,
               mjtNum* jacp, mjtNum* jacr, const mjtNum point[3], int body) {
  int nv = m->nv;
  mjtNum offset[3];
  mjtNum pvel[6];  // point velocity (rot:lin order)

  // clear jacobians, compute offset and pvel if required
  if (jacp) {
    mju_zero(jacp, 3*nv);
    const mjtNum* com = d->subtree_com+3*m->body_rootid[body];
    mju_sub3(offset, point, com);
    mju_transformSpatial(pvel, d->cvel+6*body, 0, point, com, 0);
  }
  if (jacr) {
    mju_zero(jacr, 3*nv);
  }

  // skip fixed bodies
  body = m->body_weldid[body];

  // weld root has no dofs: nothing to do
  if (m->body_dofnum[body] == 0) {
    return;
  }

  // get last dof that affects this (as well as the original) body
  int i = m->body_dofadr[body] + m->body_dofnum[body] - 1;

  // backward pass over dof ancestor chain
  while (i >= 0) {
    mjtNum cdof_dot[6];
    mju_copy(cdof_dot, d->cdof_dot+6*i, 6);
    const mjtNum* cdof = d->cdof+6*i;

    // check for quaternion
    mjtJoint type = m->jnt_type[m->dof_jntid[i]];
    int dofadr = m->jnt_dofadr[m->dof_jntid[i]];
    int is_quat = type == mjJNT_BALL || (type == mjJNT_FREE && i >= dofadr + 3);

    // compute cdof_dot for quaternion (use current body cvel)
    if (is_quat) {
      mju_crossMotion(cdof_dot, d->cvel+6*m->dof_bodyid[i], cdof);
    }

    // accumulate rotation and translation jacobian column
    addJacDotCol(jacp, jacr, cdof, cdof_dot, offset, pvel, i, nv);

    // advance to parent dof
    i = m->dof_parentid[i];
  }
}


// compute 3/6-by-NV sparse Jacobian time derivative of global point attached to given body
void mj_jacDotSparse(const mjModel* m, const mjData* d,
                     mjtNum* jacp, mjtNum* jacr, const mjtNum* point, int body,
                     int NV, const int* chain, int flg_skipcommon) {
  mjtNum offset[3];
  mjtNum pvel[6];

  // clear jacobians, compute offset and pvel if required
  if (jacp) {
    mju_zero(jacp, 3*NV);
    const mjtNum* com = d->subtree_com+3*m->body_rootid[body];
    mju_sub3(offset, point, com);
    mju_transformSpatial(pvel, d->cvel+6*body, 0, point, com, 0);
  }
  if (jacr) {
    mju_zero(jacr, 3*NV);
  }

  // skip fixed bodies
  body = m->body_weldid[body];

  // weld root has no dofs: nothing to do
  if (m->body_dofnum[body] == 0) {
    return;
  }

  // get last dof that affects this body
  int da = m->body_dofadr[body] + m->body_dofnum[body] - 1;

  // start at end of chain (chain is in increasing order)
  int ci = NV-1;

  // backward pass over dof ancestor chain
  while (da >= 0) {
    // find chain index for this dof
    while (ci >= 0 && chain[ci] > da) {
      ci--;
    }

    // dof not in chain: skip if shared dofs are excluded, otherwise SHOULD NOT OCCUR
    if (ci < 0 || chain[ci] != da) {
      if (flg_skipcommon) {
        da = m->dof_parentid[da];
        continue;
      }
      mjERROR("dof index %d not found in chain", da);
    }

    mjtNum cdof_dot[6];
    mju_copy(cdof_dot, d->cdof_dot+6*da, 6);
    const mjtNum* cdof = d->cdof+6*da;

    // check for quaternion
    mjtJoint type = m->jnt_type[m->dof_jntid[da]];
    int dofadr = m->jnt_dofadr[m->dof_jntid[da]];
    int is_quat = type == mjJNT_BALL || (type == mjJNT_FREE && da >= dofadr + 3);

    // compute cdof_dot for quaternion (use current body cvel)
    if (is_quat) {
      mju_crossMotion(cdof_dot, d->cvel+6*m->dof_bodyid[da], cdof);
    }

    // accumulate rotation and translation jacobian column
    addJacDotCol(jacp, jacr, cdof, cdof_dot, offset, pvel, ci, NV);

    // advance to parent dof
    da = m->dof_parentid[da];
  }
}


// compute subtree angular momentum matrix
void mj_angmomMat(const mjModel* m, mjData* d, mjtNum* mat, int body) {
  int nv = m->nv;
  mj_markStack(d);

  // stack allocations
  mjtNum* jacp = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* jacr = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* term1 = mjSTACKALLOC(d, 3*nv, mjtNum);
  mjtNum* term2 = mjSTACKALLOC(d, 3*nv, mjtNum);

  // clear output
  mju_zero(mat, 3*nv);

  // save the location of the subtree COM
  mjtNum subtree_com[3];
  mju_copy3(subtree_com, d->subtree_com+3*body);

  for (int b=body; b < m->nbody; b++) {
    // end of body subtree, break from the loop
    if (b > body && m->body_parentid[b] < body) {
      break;
    }

    // linear and angular velocity Jacobian of the body COM (inertial frame)
    mj_jacBodyCom(m, d, jacp, jacr, b);

    // orientation of the COM (inertial) frame of b-th body
    mjtNum ximat[9];
    mju_copy9(ximat, d->ximat+9*b);

    // save the inertia matrix of b-th body
    mjtNum inertia[9] = {0};
    inertia[0] = m->body_inertia[3*b+0];  // inertia(1,1)
    inertia[4] = m->body_inertia[3*b+1];  // inertia(2,2)
    inertia[8] = m->body_inertia[3*b+2];  // inertia(3,3)

    // term1 = body angular momentum about self COM in world frame
    mjtNum tmp1[9], tmp2[9];
    mji_mulMatMat3(tmp1, ximat, inertia);          // tmp1  = ximat * inertia
    mji_mulMatMatT3(tmp2, tmp1, ximat);            // tmp2  = ximat * inertia * ximat^T
    mju_mulMatMat(term1, tmp2, jacr, 3, 3, nv);    // term1 = ximat * inertia * ximat^T * jacr

    // location of body COM w.r.t subtree COM
    mjtNum com[3];
    mju_sub3(com, d->xipos+3*b, subtree_com);

    // skew symmetric matrix representing body_com vector
    mjtNum com_mat[9] = {0};
    com_mat[1] = -com[2];
    com_mat[2] = com[1];
    com_mat[3] = com[2];
    com_mat[5] = -com[0];
    com_mat[6] = -com[1];
    com_mat[7] = com[0];

    // term2 = moment of linear momentum
    mju_mulMatMat(term2, com_mat, jacp, 3, 3, nv);   // term2 = com_mat * jacp
    mju_scl(term2, term2, m->body_mass[b], 3 * nv);  // term2 = com_mat * jacp * mass

    // mat += term1 + term2
    mju_addTo(mat, term1, 3*nv);
    mju_addTo(mat, term2, 3*nv);
  }

  mj_freeStack(d);
}


//-------------------------- spatial frame utilities -----------------------------------------------

// resolve body id (or -1 if invalid), global position, and optional rotation matrix
static int objectFrame(const mjModel* m, const mjData* d, int objtype, int objid, int flg_local,
                       const mjtNum** pos, const mjtNum** rot) {
  switch ((mjtObj) objtype) {
  case mjOBJ_BODY:
    *pos = d->xipos+3*objid;
    *rot = flg_local ? d->ximat+9*objid : NULL;
    return objid;

  case mjOBJ_XBODY:
    *pos = d->xpos+3*objid;
    *rot = flg_local ? d->xmat+9*objid : NULL;
    return objid;

  case mjOBJ_GEOM:
    *pos = d->geom_xpos+3*objid;
    *rot = flg_local ? d->geom_xmat+9*objid : NULL;
    return m->geom_bodyid[objid];

  case mjOBJ_SITE:
    *pos = d->site_xpos+3*objid;
    *rot = flg_local ? d->site_xmat+9*objid : NULL;
    return m->site_bodyid[objid];

  case mjOBJ_CAMERA:
    *pos = d->cam_xpos+3*objid;
    *rot = flg_local ? d->cam_xmat+9*objid : NULL;
    return m->cam_bodyid[objid];

  default:
    return -1;
  }
}


// return 1 if the pose of a camera is adjusted by mj_camlight, 0 if it is fixed to its body
static int isTrackingCamera(const mjModel* m, int camid) {
  switch ((mjtCamLight) m->cam_mode[camid]) {
  case mjCAMLIGHT_FIXED:
    return 0;
  case mjCAMLIGHT_TRACK:
  case mjCAMLIGHT_TRACKCOM:
    return 1;
  case mjCAMLIGHT_TARGETBODY:
  case mjCAMLIGHT_TARGETBODYCOM:
    return m->cam_targetbodyid[camid] >= 0;
  }
  return 0;
}


// compute global linear velocity of the center of mass of the subtree starting at given body
static void subtreeComVelocity(const mjModel* m, const mjData* d, mjtNum res[3], int bodyid) {
  mjtNum vel[6];

  // massless subtree: subtree_com is the body's own center of mass
  if (m->body_subtreemass[bodyid] < mjMINVAL) {
    mj_objectVelocity(m, d, mjOBJ_BODY, bodyid, vel, 0);
    mju_copy3(res, vel+3);
    return;
  }

  // sum linear momentum; bodies are in depth-first order: the subtree is contiguous after bodyid
  mju_zero3(res);
  for (int i=bodyid; i < m->nbody; i++) {
    if (i > bodyid && m->body_parentid[i] < bodyid) {
      break;
    }
    mj_objectVelocity(m, d, mjOBJ_BODY, i, vel, 0);
    mju_addToScl3(res, vel+3, m->body_mass[i]);
  }
  mju_scl3(res, res, 1/m->body_subtreemass[bodyid]);
}


// compute global 6D velocity of a camera whose pose is adjusted by mj_camlight
static void trackingCameraVelocity(const mjModel* m, const mjData* d, int camid, mjtNum res[6]) {
  int bodyid = m->cam_bodyid[camid];
  int targetid = m->cam_targetbodyid[camid];
  mjtCamLight mode = (mjtCamLight) m->cam_mode[camid];

  // track: fixed global orientation, constant offset from body
  if (mode == mjCAMLIGHT_TRACK) {
    mj_objectVelocity(m, d, mjOBJ_XBODY, bodyid, res, 0);
    mju_zero3(res);
    return;
  }

  // trackcom: fixed global orientation, constant offset from subtree com
  if (mode == mjCAMLIGHT_TRACKCOM) {
    mju_zero3(res);
    subtreeComVelocity(m, d, res+3, bodyid);
    return;
  }

  // targetbody, targetbodycom: camera position is fixed in the body frame
  mju_transformSpatial(res, d->cvel+6*bodyid, 0, d->cam_xpos+3*camid,
                       d->subtree_com+3*m->body_rootid[bodyid], NULL);

  // get position and linear velocity of target
  const mjtNum* target;
  mjtNum target_vel[3];
  if (mode == mjCAMLIGHT_TARGETBODY) {
    mjtNum vel[6];
    target = d->xpos+3*targetid;
    mj_objectVelocity(m, d, mjOBJ_XBODY, targetid, vel, 0);
    mju_copy3(target_vel, vel+3);
  } else {
    target = d->subtree_com+3*targetid;
    subtreeComVelocity(m, d, target_vel, targetid);
  }

  // camera z-axis points from target to camera
  mjtNum zaxis[3], dvel[3];
  mju_sub3(zaxis, d->cam_xpos+3*camid, target);
  mju_sub3(dvel, res+3, target_vel);
  mjtNum dist = mju_normalize3(zaxis);

  // camera at target: orientation is undefined
  mju_zero3(res);
  if (dist < mjMINVAL) {
    return;
  }

  // rotation of z-axis: z x dz/dt, the component of dvel along z cancels
  mji_cross(res, zaxis, dvel);
  mju_scl3(res, res, 1/dist);

  // rotation about z-axis: x-axis stays horizontal, so it turns with the heading of the z-axis
  mjtNum horizontal = zaxis[0]*zaxis[0] + zaxis[1]*zaxis[1];
  if (horizontal > mjMINVAL*mjMINVAL) {
    mjtNum heading_vel = (zaxis[0]*dvel[1] - zaxis[1]*dvel[0]) / (dist*horizontal);
    mju_addToScl3(res, zaxis, heading_vel*zaxis[2]);
  }
}


// compute object 6D velocity in object-centered frame, world/local orientation
void mj_objectVelocity(const mjModel* m, const mjData* d,
                       int objtype, int objid, mjtNum res[6], int flg_local) {
  const mjtNum *pos = NULL, *rot = NULL;
  int bodyid = objectFrame(m, d, objtype, objid, flg_local, &pos, &rot);
  if (bodyid < 0) {
    mjERROR("invalid object type %d", objtype);
  }

  // tracking or targeting camera: not rigidly attached to its body
  if (objtype == mjOBJ_CAMERA && isTrackingCamera(m, objid)) {
    trackingCameraVelocity(m, d, objid, res);
    if (rot) {
      mjtNum vel[6];
      mju_copy(vel, res, 6);
      mji_mulMatTVec3(res, rot, vel);
      mji_mulMatTVec3(res+3, rot, vel+3);
    }
    return;
  }

  // dof-less body (static or mocap): quick return
  if (m->body_dofnum[m->body_weldid[bodyid]] == 0) {
    mju_zero(res, 6);
    return;
  }

  // transform velocity
  mju_transformSpatial(res, d->cvel+6*bodyid, 0, pos, d->subtree_com+3*m->body_rootid[bodyid], rot);
}


// compute material surface velocity of a geom at a point, in the world frame
void mj_geomSurfaceVelocity(const mjModel* m, const mjData* d, int geomid,
                            const mjtNum point[3], mjtNum linear[3], mjtNum angular[3]) {
  const mjtNum* sv = m->geom_surfacevel + 6*geomid;

  // rotate local linear and angular surface velocities to the world frame
  mji_mulMatVec3(linear, d->geom_xmat + 9*geomid, sv);
  mji_mulMatVec3(angular, d->geom_xmat + 9*geomid, sv + 3);

  // add angular velocity contribution (w x r) at the query point
  mjtNum arm[3], wxr[3];
  mju_sub3(arm, point, d->geom_xpos + 3*geomid);
  mji_cross(wxr, angular, arm);
  mju_addTo3(linear, wxr);
}


// compute object 6D acceleration in object-centered frame, world/local orientation
void mj_objectAcceleration(const mjModel* m, const mjData* d,
                           int objtype, int objid, mjtNum res[6], int flg_local) {
  const mjtNum *pos = NULL, *rot = NULL;
  int bodyid = objectFrame(m, d, objtype, objid, flg_local, &pos, &rot);
  if (bodyid < 0) {
    mjERROR("invalid object type %d", objtype);
  }

  // transform com-based acceleration to local frame
  mju_transformSpatial(res, d->cacc+6*bodyid, 0, pos, d->subtree_com+3*m->body_rootid[bodyid], rot);

  // dof-less body (static or mocap): zero velocity, quick return
  if (m->body_dofnum[m->body_weldid[bodyid]] == 0) {
    return;
  }

  // transform com-based velocity to local frame
  mjtNum vel[6];
  mju_transformSpatial(vel, d->cvel+6*bodyid, 0, pos, d->subtree_com+3*m->body_rootid[bodyid], rot);

  // add Coriolis correction due to rotating frame:  acc_tran += vel_rot x vel_tran
  mjtNum correction[3];
  mji_cross(correction, vel, vel+3);
  mju_addTo3(res+3, correction);
}


// map from body local to global Cartesian coordinates
void mj_local2Global(mjData* d, mjtNum xpos[3], mjtNum xmat[9],
                     const mjtNum pos[3], const mjtNum quat[4],
                     int body, mjtByte sameframe) {
  mjtSameFrame sf = sameframe;

  // position
  if (xpos && pos) {
    switch (sf) {
    case mjSAMEFRAME_NONE:
    case mjSAMEFRAME_BODYROT:
    case mjSAMEFRAME_INERTIAROT:
      mji_mulMatVec3(xpos, d->xmat+9*body, pos);
      mju_addTo3(xpos, d->xpos+3*body);
      break;
    case mjSAMEFRAME_BODY:
      mju_copy3(xpos, d->xpos+3*body);
      break;
    case mjSAMEFRAME_INERTIA:
      mju_copy3(xpos, d->xipos+3*body);
      break;
    }
  }

  // orientation
  if (xmat && quat) {
    mjtNum tmp[4];
    switch (sf) {
    case mjSAMEFRAME_NONE:
      mji_mulQuat(tmp, d->xquat+4*body, quat);
      mji_quat2Mat(xmat, tmp);
      break;
    case mjSAMEFRAME_BODY:
    case mjSAMEFRAME_BODYROT:
      mju_copy9(xmat, d->xmat+9*body);
      break;
    case mjSAMEFRAME_INERTIA:
    case mjSAMEFRAME_INERTIAROT:
      mju_copy9(xmat, d->ximat+9*body);
      break;
    }
  }
}


//-------------------------- miscellaneous utilities -----------------------------------------------

// check weld parent for independent ordered XYZ slides; used only to select fast paths
// (general attachments use the point Jacobian; same test sizes the constant factor in mjCFlex)
int mj_flexBodySimple(const mjModel* m, int body) {
  body = m->body_weldid[body];
  if (m->body_dofnum[body] != 3 || m->body_jntnum[body] != 3 ||
      m->body_dofnum[m->body_weldid[m->body_parentid[body]]] != 0) {
    return 0;
  }
  int jadr = m->body_jntadr[body];
  for (int j=0; j < 3; j++) {
    if (m->jnt_type[jadr+j] != mjJNT_SLIDE) return 0;
    for (int k=0; k < 3; k++) {
      if (mju_abs(m->jnt_axis[3*(jadr+j)+k] - (j == k)) > mjMINVAL) return 0;
    }
  }
  return 1;
}


// check for standard fixed-frame three-DOF assembly flex and compatibility with cached factor
int mj_flexSimple(const mjModel* m, int f) {
  if (m->flex_interp[f] > 0) {
    return 0;
  }
  if (m->flex_interp[f] < 0) {
    for (int n=m->flex_nodeadr[f]; n < m->flex_nodeadr[f]+m->flex_nodenum[f]; n++) {
      int body = m->body_weldid[m->flex_nodebodyid[n]];
      if (m->body_dofnum[body] && !mj_flexBodySimple(m, body)) return 0;
    }
    return 1;
  }
  for (int v=m->flex_vertadr[f]; v < m->flex_vertadr[f]+m->flex_vertnum[f]; v++) {
    int body = m->body_weldid[m->flex_vertbodyid[v]];
    if (m->body_dofnum[body] && !mj_flexBodySimple(m, body)) return 0;
  }
  return 1;
}


// map a single world point attached to body
// (gather: res += J_p * vec; scatter: res += scale * J_p^T * vec;
//  if dof2idof is non-NULL, maps global DOF i to island-local index dof2idof[i] - idofadr)
static void flexPointMap(const mjModel* m, const mjData* d, int body, const mjtNum point[3],
                         mjtNum* res, const mjtNum* vec, mjtNum scale, int transpose,
                         const int* dof2idof, int idofadr) {
  body = m->body_weldid[body];
  if (!m->body_dofnum[body]) {
    return;
  }
  int da = m->body_dofadr[body];
  if (m->body_simple[body] == 2) {
    // The world-space slide axes are already in cdof, including axis order and signs.
    for (int j=0; j < m->body_dofnum[body]; j++) {
      int idx = dof2idof ? dof2idof[da+j] - idofadr : da+j;
      const mjtNum* axis = d->cdof + 6*(da+j)+3;
      if (transpose) {
        res[idx] += scale*mju_dot3(axis, vec);
      } else {
        mji_addToScl3(res, axis, vec[idx]);
      }
    }
    return;
  }
  mjtNum offset[3];
  mju_sub3(offset, point, d->subtree_com + 3*m->body_rootid[body]);
  for (int i=da + m->body_dofnum[body]-1; i >= 0; i=m->dof_parentid[i]) {
    int idx = dof2idof ? dof2idof[i] - idofadr : i;
    mjtNum column[3];
    mji_cross(column, d->cdof + 6*i, offset);
    mju_addTo3(column, d->cdof + 6*i+3);
    if (transpose) {
      res[idx] += scale*mju_dot3(column, vec);
    } else {
      mji_addToScl3(res, column, vec[idx]);
    }
  }
}


// apply the point Jacobian or its transpose without constructing a matrix; the general path walks
// the same motion axes as mj_jac, including every ancestor and the vertex offset. Gather overwrites
// 3*nvert world components; scatter adds to nv generalized components. For an interpolated flex
// (flex_interp != 0), the map factors through the lattice nodes via mj_flexInterpVert and
// flexInterpVertT (mj_flexInterpNodes is a no-op)
static void flexMap(const mjModel* m, mjData* d, int f, mjtNum* res,
                    const mjtNum* vec, mjtNum scale, int transpose) {
  int vadr = m->flex_vertadr[f];
  int vertnum = m->flex_vertnum[f];
  int interp = m->flex_interp[f];
  if (!interp) {
    for (int v=0; v < vertnum; v++) {
      if (!transpose) mju_zero3(res + 3*v);
      flexPointMap(m, d, m->flex_vertbodyid[vadr+v], d->flexvert_xpos + 3*(vadr+v),
                   transpose ? res : res + 3*v, transpose ? vec + 3*v : vec, scale, transpose,
                   NULL, 0);
    }
    return;
  }

  int nodenum = m->flex_nodenum[f];
  mj_markStack(d);
  mjtNum* node_vec = mjSTACKALLOC(d, 3*nodenum, mjtNum);

  // gather: DOFs -> lattice nodes -> vertices
  if (!transpose) {
    mj_flexNodeGather(m, d, f, node_vec, vec);
    mj_flexInterpNodes(m, f, node_vec);
    mj_flexInterpVert(m, f, node_vec, res);
  }

  // scatter: vertices -> lattice nodes -> DOFs
  else {
    mju_zero(node_vec, 3*nodenum);
    flexInterpVertT(m, f, vec, node_vec);
    mj_flexNodeScatter(m, d, f, res, node_vec, scale);
  }

  mj_freeStack(d);
}


// gather an arbitrary generalized vector (including qvel) in world vertex coordinates
void mj_flexGather(const mjModel* m, mjData* d, int f, mjtNum* res, const mjtNum* vec) {
  flexMap(m, d, f, res, vec, 1, 0);
}


// accumulate world vertex forces in generalized coordinates, including pin reactions
void mj_flexScatter(const mjModel* m, mjData* d, int f, mjtNum* res,
                    const mjtNum* vec, mjtNum scale) {
  flexMap(m, d, f, res, vec, scale, 1);
}


// island-local gather for non-interpolated flexes (island < 0 uses global DOF indexing)
void mj_flexGatherIsland(const mjModel* m, const mjData* d, int f, int island,
                         mjtNum* res, const mjtNum* vec) {
  int vadr = m->flex_vertadr[f];
  int vertnum = m->flex_vertnum[f];
  int use_map = island >= 0 && !(d->nisland == 1 && d->nidof == m->nv);
  const int* dof2idof = use_map ? d->map_dof2idof : NULL;
  int idofadr = use_map ? d->island_idofadr[island] : 0;
  for (int v = 0; v < vertnum; v++) {
    mju_zero3(res + 3*v);
    flexPointMap(m, d, m->flex_vertbodyid[vadr + v], d->flexvert_xpos + 3*(vadr + v),
                 res + 3*v, vec, 1, 0, dof2idof, idofadr);
  }
}


// island-local scatter for non-interpolated flexes (island < 0 uses global DOF indexing)
void mj_flexScatterIsland(const mjModel* m, const mjData* d, int f, int island,
                          mjtNum* res, const mjtNum* vec, mjtNum scale) {
  int vadr = m->flex_vertadr[f];
  int vertnum = m->flex_vertnum[f];
  int use_map = island >= 0 && !(d->nisland == 1 && d->nidof == m->nv);
  const int* dof2idof = use_map ? d->map_dof2idof : NULL;
  int idofadr = use_map ? d->island_idofadr[island] : 0;
  for (int v = 0; v < vertnum; v++) {
    if (!vec[3*v + 0] && !vec[3*v + 1] && !vec[3*v + 2]) {
      continue;
    }
    flexPointMap(m, d, m->flex_vertbodyid[vadr + v], d->flexvert_xpos + 3*(vadr + v),
                 res, vec + 3*v, scale, 1, dof2idof, idofadr);
  }
}


// gather generalized vector directly in world coordinates of flex_node bodies
void mj_flexNodeGather(const mjModel* m, const mjData* d, int f, mjtNum* res, const mjtNum* vec) {
  int nadr = m->flex_nodeadr[f];
  int nodenum = m->flex_nodenum[f];
  for (int i=0; i < nodenum; i++) {
    mjtNum point[3];
    mj_flexNodePos(m, d, f, nadr + i, point);
    mju_zero3(res + 3*i);
    flexPointMap(m, d, m->flex_nodebodyid[nadr+i], point, res + 3*i, vec, 1, 0, NULL, 0);
  }
}


// scatter world forces on flex_node bodies directly into generalized coordinates
void mj_flexNodeScatter(const mjModel* m, const mjData* d, int f, mjtNum* res,
                        const mjtNum* vec, mjtNum scale) {
  int nadr = m->flex_nodeadr[f];
  int nodenum = m->flex_nodenum[f];
  for (int i=0; i < nodenum; i++) {
    if (!vec[3*i+0] && !vec[3*i+1] && !vec[3*i+2]) {
      continue;
    }
    mjtNum point[3];
    mj_flexNodePos(m, d, f, nadr + i, point);
    flexPointMap(m, d, m->flex_nodebodyid[nadr+i], point, res, vec + 3*i, scale, 1, NULL, 0);
  }
}


// gather global node positions and velocities
void mju_flexGatherState(const mjModel* m, const mjData* d, int f, mjtNum* xpos, mjtNum* vel) {
  int nodenum = m->flex_nodenum[f];
  int nstart = m->flex_nodeadr[f];

  // compute positions and velocities
  for (int i=0; i < nodenum; i++) {
    int bid = m->flex_nodebodyid[nstart+i];
    mj_flexNodePos(m, d, f, nstart + i, xpos + 3*i);

    if (vel) {
      mjtNum body_vel[6];
      // returns [omega, v_CoM] in world frame
      mj_objectVelocity(m, d, mjOBJ_BODY, bid, body_vel, 0);

      // linear velocity at CoM
      mju_copy3(vel + 3*i, body_vel + 3);

      // add omega x (xpos - xipos)
      mjtNum r[3], cross[3];
      mju_sub3(r, xpos + 3*i, d->xipos + 3*bid);
      mju_cross(cross, body_vel, r);
      mju_addTo3(vel + 3*i, cross);
    }
  }

  // no-op (shell cages have no interior nodes)
  mj_flexInterpNodes(m, f, xpos);
  if (vel) {
    mj_flexInterpNodes(m, f, vel);
  }
}


// extract 6D force:torque for one contact, in contact frame
void mj_contactForce(const mjModel* m, const mjData* d, int id, mjtNum result[6]) {
  const mjContact* con;

  // clear result
  mju_zero(result, 6);

  // make sure contact is valid
  if (id >= 0 && id < d->ncon && d->contact[id].efc_address >= 0) {
    // get contact pointer
    con = d->contact + id;

    if (mj_isPyramidal(m)) {
      mju_decodePyramid(result, d->efc_force + con->efc_address, con->friction, con->dim);
    } else {
      mju_copy(result, d->efc_force + con->efc_address, con->dim);
    }

    // report the net interface force: the solver's cone force minus the adhesive pull
    result[0] -= con->adhesion;
  }
}


// get a representative body from a flex contact side
int mj_flexBody(const mjModel* m, const mjContact* con, int side) {
  int f = con->flex[side];

  // flex vertex contact (non-interpolated)
  if (con->vert[side] >= 0 && m->flex_interp[f] == 0) {
    return m->flex_vertbodyid[m->flex_vertadr[f] + con->vert[side]];
  }

  // flex element contact (non-interpolated): return first dynamic vertex body if any
  if (con->elem[side] >= 0 && m->flex_interp[f] == 0) {
    int dim = m->flex_dim[f];
    const int* edata = m->flex_elem + m->flex_elemdataadr[f] + con->elem[side]*(dim+1);
    const int* vertbodyid = m->flex_vertbodyid + m->flex_vertadr[f];
    for (int j = 0; j <= dim; j++) {
      int b = vertbodyid[edata[j]];
      if (m->body_treeid[b] >= 0) {
        return b;
      }
    }
    return vertbodyid[edata[0]];
  }

  // interpolated flex: return the first dynamic node body if any, else first node body
  int nodenum = m->flex_nodenum[f];
  const int* nodebodyid = m->flex_nodebodyid + m->flex_nodeadr[f];
  for (int j = 0; j < nodenum; j++) {
    int b = nodebodyid[j];
    if (m->body_treeid[b] >= 0) {
      return b;
    }
  }
  return nodebodyid[0];
}


// count the number of length limit violations for tendon i (0, 1 or 2)
int mj_tendonLimit(const mjModel* m, const mjtNum* ten_length, int i) {
  if (!m->tendon_limited[i]) {
    return 0;
  }

  int nl = 0;
  mjtNum value = ten_length[i];
  mjtNum margin = m->tendon_margin[i];

  // tendon limits can be bilateral, check both sides
  for (int side = -1; side <= 1; side += 2) {
    mjtNum dist = side * (m->tendon_range[2 * i + (side + 1) / 2] - value);
    if (dist < margin) nl++;
  }

  return nl;
}


// return active spring resting-length pair [lower, upper] for tendon i (plastic state if present)
static const mjtNum* tendonLengthSpring(const mjModel* m, const mjData* d, int i) {
  return m->tendon_plasticadr[i] >= 0 ?
         d->plastic + m->tendon_plasticadr[i] :
         m->tendon_lengthspring + 2*i;
}


// evaluate tendon i damper magnitude D = v*poly(v) and optional derivative dD; return 1 if nonzero
static int tendonDamperForce(const mjModel* m, const mjData* d, int i, mjtNum* D, mjtNum* dD) {
  if (mjDISABLED(mjDSBL_DAMPER)) {
    return 0;
  }
  mjtNum dpoly[mjNPOLY];
  mju_copy(dpoly, m->tendon_dampingpoly + mjNPOLY*i, mjNPOLY);
  mjtNum damping = m->tendon_damping[i] + mj_actuatorDamping(m, mjOBJ_TENDON, i, dpoly);
  if (!damping && mju_isZero(dpoly, mjNPOLY)) {
    return 0;
  }
  mjtNum v = d->ten_velocity[i];
  *D = v * mju_polyForce(damping, dpoly, v, mjNPOLY, 1);
  if (dD) {
    *dD = mjd_xPolyForce(damping, dpoly, v, mjNPOLY, 1);
  }
  return 1;
}


// pull-only spring-damper of a cable: spatial tendon i with spring range [0, L], L > 0
//   spring S = x*poly(x) at stretch x > 0, damper D = v*poly(v), tension T >= 0:
//   T = S*(1 + g*phi(D/(g*S))), phi(z) = z/sqrt(1+z^2), g = 1 if D <= 0, g = 2 if D > 0
//   T = 0 if x <= 0 or S <= 0; frc = -T, frc_spring = -S, frc_damper = -(T - S) (cancellation-free)
//   optional outputs: frc, frc_spring, frc_damper, dTdx, dTdv; return 0 if not a cable
int mj_tendonCable(const mjModel* m, const mjData* d, int i, mjtNum* frc,
                   mjtNum* frc_spring, mjtNum* frc_damper, mjtNum* dTdx, mjtNum* dTdv) {
  if (m->tendon_type[i] != mjTENDON_SPATIAL) {
    return 0;
  }
  const mjtNum* lengthspring = tendonLengthSpring(m, d, i);
  if (lengthspring[0] != 0 || !(lengthspring[1] > 0)) {
    return 0;
  }

  if (frc) *frc = 0;
  if (frc_spring) *frc_spring = 0;
  if (frc_damper) *frc_damper = 0;
  if (dTdx) *dTdx = 0;
  if (dTdv) *dTdv = 0;

  // slack or spring disabled: no force
  mjtNum x = d->ten_length[i] - lengthspring[1];
  if (x <= 0 || mjDISABLED(mjDSBL_SPRING)) {
    return 1;
  }

  // spring force magnitude, no force if not positive
  mjtNum stiffness = m->tendon_stiffness[i];
  const mjtNum* spoly = m->tendon_stiffnesspoly + mjNPOLY*i;
  mjtNum S = x * mju_polyForce(stiffness, spoly, x, mjNPOLY, 0);
  if (!(S > 0)) {
    return 1;
  }

  // damper force, damping includes the contribution of actuators
  mjtNum D = 0, dD = 0;
  tendonDamperForce(m, d, i, &D, dTdv ? &dD : NULL);

  // tension T and its partials T_S, T_D, saturated outside the band |z| < zmax
#ifdef mjUSESINGLE
  const mjtNum zmax = 4096;
#else
  const mjtNum zmax = 1e8;
#endif
  mjtNum g = D > 0 ? 2 : 1;
  mjtNum ds = D / S;
  mjtNum T, T_S, T_D, fd;
  int in_band = mju_abs(ds) < zmax*g;
  if (in_band) {
    mjtNum z = ds / g;
    mjtNum r2 = 1 / (1 + z*z);
    mjtNum r = mju_sqrt(r2);
    mjtNum u = z*r;
    if (D > 0) {
      T_S = 1 + 2*u*u*u;
      T = S * (1 + 2*u);
      fd = mju_max(-D*r, -2*S);
    } else {
      mjtNum a = r2 / (1 - u);  // 1 + u, without cancellation
      T_S = a * (1 - u + u*u);  // 1 + u^3
      T = S * a;
      fd = D < 0 ? mju_min(-D*r, S) : 0;
    }
    T_D = r2*r;
  } else {
    T_S = D > 0 ? 3 : 0;
    T = T_S ? T_S * S : 0;
    T_D = 0;
    fd = D > 0 ? -2*S : S;
  }

  if (frc) *frc = -T;
  if (frc_spring) *frc_spring = -S;
  if (frc_damper) *frc_damper = fd;
  if (dTdx) *dTdx = T_S ? T_S * mjd_xPolyForce(stiffness, spoly, x, mjNPOLY, 0) : 0;
  if (dTdv) *dTdv = T_D ? T_D * dD : 0;
  return 1;
}


// compute spring and damper forces along tendon i, zero when disabled
void mj_tendonSpringDamper(const mjModel* m, const mjData* d, int i,
                           mjtNum* frc_spring, mjtNum* frc_damper) {
  *frc_spring = 0;
  *frc_damper = 0;

  // cable: pull-only spring-damper
  if (mj_tendonCable(m, d, i, NULL, frc_spring, frc_damper, NULL, NULL)) {
    return;
  }

  // spring force: displacement outside the spring range
  if (!mjDISABLED(mjDSBL_SPRING)) {
    mjtNum stiffness = m->tendon_stiffness[i];
    const mjtNum* spoly = m->tendon_stiffnesspoly + mjNPOLY*i;
    if (stiffness || !mju_isZero(spoly, mjNPOLY)) {
      mjtNum length = d->ten_length[i];
      const mjtNum* lengthspring = tendonLengthSpring(m, d, i);
      mjtNum lower = lengthspring[0];
      mjtNum upper = lengthspring[1];
      mjtNum x = (length > upper) ? length - upper : (length < lower) ? length - lower : 0;
      *frc_spring = -x * mju_polyForce(stiffness, spoly, x, mjNPOLY, 0);
    }
  }

  // damper force: velocity, damping includes the contribution of actuators
  mjtNum D;
  if (tendonDamperForce(m, d, i, &D, NULL)) {
    *frc_damper = -D;
  }
}


// sum gear^2-scaled actuator scalar (and optional polynomial) contributions onto a joint or tendon
static mjtNum actuatorGearSum(const mjModel* m, mjtObj type, int id, const mjtNum* val,
                              const mjtNum* valpoly, mjtNum poly[mjNPOLY]) {
  int actuatorid = type == mjOBJ_JOINT ? m->jnt_actuatorid[id] : m->tendon_actuatorid[id];
  if (actuatorid == -1) {
    return 0;
  }

  // single actuator contributes
  if (actuatorid >= 0) {
    mjtNum gear = m->actuator_gear[6*m->actuator_outadr[actuatorid]];
    mjtNum gear2 = gear * gear;
    if (valpoly) {
      for (int j=0; j < mjNPOLY; j++) {
        poly[j] += valpoly[mjNPOLY*actuatorid+j] * gear2;
      }
    }
    return val[actuatorid] * gear2;
  }

  // actuatorid < -1: scan all actuators for contributions
  mjtNum total = 0;
  for (int k=0; k < m->nactuator; k++) {
    if (m->actuator_trnid[2*k] != id) {
      continue;
    }
    if (type == mjOBJ_JOINT &&
        m->actuator_trntype[k] != mjTRN_JOINT &&
        m->actuator_trntype[k] != mjTRN_JOINTINPARENT) {
      continue;
    }
    if (type == mjOBJ_TENDON && m->actuator_trntype[k] != mjTRN_TENDON) {
      continue;
    }
    mjtNum gear = m->actuator_gear[6*m->actuator_outadr[k]];
    mjtNum gear2 = gear * gear;
    total += val[k] * gear2;
    if (valpoly) {
      for (int j=0; j < mjNPOLY; j++) {
        poly[j] += valpoly[mjNPOLY*k+j] * gear2;
      }
    }
  }
  return total;
}


// return actuator damping contribution to joint or tendon
mjtNum mj_actuatorDamping(const mjModel* m, mjtObj type, int id, mjtNum poly[mjNPOLY]) {
  if (type != mjOBJ_TENDON && type != mjOBJ_JOINT) {
    mjERROR("only joint and tendon objects can inherit damping from actuators");
    return 0;
  }
  return actuatorGearSum(m, type, id, m->actuator_damping, m->actuator_dampingpoly, poly);
}


// return actuator armature contribution to joint or tendon
mjtNum mj_actuatorArmature(const mjModel* m, mjtObj type, int id) {
  if (type != mjOBJ_TENDON && type != mjOBJ_JOINT) {
    mjERROR("only joint and tendon objects can inherit armature from actuators");
    return 0;
  }
  return actuatorGearSum(m, type, id, m->actuator_armature, NULL, NULL);
}


// return 1 if an actuator attached to joint id applies its gravity compensation
int mj_jointHasActuatorGravcomp(const mjModel* m, int id) {
  int actuatorid = m->jnt_actuatorid[id];
  if (actuatorid == -1) {
    return 0;
  }
  if (actuatorid >= 0) {
    return m->actuator_gravcomp[actuatorid] != 0;
  }

  // actuatorid < -1: scan all actuators attached to this joint
  for (int k=0; k < m->nactuator; k++) {
    if (m->actuator_gravcomp[k] && m->actuator_trnid[2*k] == id &&
        (m->actuator_trntype[k] == mjTRN_JOINT ||
         m->actuator_trntype[k] == mjTRN_JOINTINPARENT)) {
      return 1;
    }
  }
  return 0;
}


// return gravity compensation force in actuator space for actuator i, 0 if inactive
mjtNum mj_actuatorGravcomp(const mjModel* m, const mjData* d, int i) {
  if (!m->actuator_gravcomp[i] || !m->flg_gravcomp ||
      mjDISABLED(mjDSBL_GRAVITY) || mju_norm3(m->opt.gravity) == 0) {
    return 0;
  }
  int dofadr = m->jnt_dofadr[m->actuator_trnid[2*i]];
  mjtNum gear = m->actuator_gear[6*m->actuator_outadr[i]];
  return gear != 0 ? d->qfrc_gravcomp[dofadr] / gear : 0;
}


// return 1 if actuator k targets joint or tendon (type, id)
static int actuatorTargets(const mjModel* m, int k, mjtObj type, int id) {
  if (m->actuator_trnid[2*k] != id) {
    return 0;
  }
  if (type == mjOBJ_JOINT) {
    return m->actuator_trntype[k] == mjTRN_JOINT ||
           m->actuator_trntype[k] == mjTRN_JOINTINPARENT;
  }
  return m->actuator_trntype[k] == mjTRN_TENDON;
}


// return 1 if actuator k has nonzero linear or polynomial damping
static int hasActuatorDamping(const mjModel* m, int k) {
  return m->actuator_damping[k] != 0 ||
         !mju_isZero(m->actuator_dampingpoly + mjNPOLY*k, mjNPOLY);
}


// return 1 if any actuator attached to joint or tendon has nonzero damping
int mj_actuatorHasDamping(const mjModel* m, mjtObj type, int id) {
  int actuatorid = type == mjOBJ_JOINT ? m->jnt_actuatorid[id] : m->tendon_actuatorid[id];
  if (actuatorid == -1) {
    return 0;
  }
  if (actuatorid >= 0) {
    return hasActuatorDamping(m, actuatorid);
  }
  for (int k=0; k < m->nactuator; k++) {
    if (actuatorTargets(m, k, type, id) && hasActuatorDamping(m, k)) {
      return 1;
    }
  }
  return 0;
}


// return 1 if any actuator attached to joint or tendon has efficiency < 1
int mj_actuatorHasEfficiency(const mjModel* m, mjtObj type, int id) {
  if (!m->flg_efficiency) {
    return 0;
  }
  int actuatorid = type == mjOBJ_JOINT ? m->jnt_actuatorid[id] : m->tendon_actuatorid[id];
  if (actuatorid == -1) {
    return 0;
  }
  if (actuatorid >= 0) {
    return m->actuator_efficiency[2*actuatorid] < 1 ||
           m->actuator_efficiency[2*actuatorid+1] < 1;
  }
  for (int k=0; k < m->nactuator; k++) {
    if (actuatorTargets(m, k, type, id) &&
        (m->actuator_efficiency[2*k] < 1 || m->actuator_efficiency[2*k+1] < 1)) {
      return 1;
    }
  }
  return 0;
}


// compute symmetric and asymmetric loss coefficients from (eta_f, eta_b) in (0, 1]
void mj_actuatorEfficiencyMu(const mjtNum eta[2], mjtNum* mu_avg, mjtNum* mu_dif) {
  mjtNum mu_f = 1 - eta[0];
  mjtNum mu_b = 1 / eta[1] - 1;
  if (mu_avg) *mu_avg = (mu_f + mu_b) / 2;
  if (mu_dif) *mu_dif = (mu_f - mu_b) / 2;
}


// return DC motor winding resistance at the current temperature
mjtNum mj_dcmotorResistance(const mjModel* m, const mjData* d, int id) {
  const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*id;
  const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*id;
  mjtNum R = gainprm[0];
  mjDCMotorSlots slots = mj_dcmotorSlots(dynprm, gainprm);

  // account for temperature if thermal model is enabled
  if (slots.temperature >= 0) {
    mjtNum T = d->act[m->actuator_actadr[id]+slots.temperature];
    mjtNum alpha = gainprm[2];  // temperature coefficient
    mjtNum T0 = gainprm[3];     // reference temperature
    mjtNum Ta = dynprm[4];      // ambient temperature
    R *= 1 + alpha * (T + Ta - T0);
  }

  return mju_max(mjMINVAL, R);
}


// read the geom_fluid_coefs array into its constituent parts
void mj_readFluidGeomInteraction(const mjtNum* geom_fluid_coefs,
                                 mjtNum* geom_fluid_coef,
                                 mjtNum* blunt_drag_coef,
                                 mjtNum* slender_drag_coef,
                                 mjtNum* ang_drag_coef,
                                 mjtNum* kutta_lift_coef,
                                 mjtNum* magnus_lift_coef,
                                 mjtNum virtual_mass[3],
                                 mjtNum virtual_inertia[3]) {
  int i = 0;
  geom_fluid_coef[0]   = geom_fluid_coefs[i++];
  blunt_drag_coef[0]   = geom_fluid_coefs[i++];
  slender_drag_coef[0] = geom_fluid_coefs[i++];
  ang_drag_coef[0]     = geom_fluid_coefs[i++];
  kutta_lift_coef[0]   = geom_fluid_coefs[i++];
  magnus_lift_coef[0]  = geom_fluid_coefs[i++];
  virtual_mass[0]      = geom_fluid_coefs[i++];
  virtual_mass[1]      = geom_fluid_coefs[i++];
  virtual_mass[2]      = geom_fluid_coefs[i++];
  virtual_inertia[0]   = geom_fluid_coefs[i++];
  virtual_inertia[1]   = geom_fluid_coefs[i++];
  virtual_inertia[2]   = geom_fluid_coefs[i++];
  if (i != mjNFLUID) {
    mjERROR("wrong number of entries.");
  }
}


// count warnings, print only the first time
void mj_warning(mjData* d, int warning, int info) {
  // check type
  if (warning < 0 || warning >= mjNWARNING) {
    mjERROR("invalid warning type %d", warning);
  }

  // save info (override previous)
  d->warning[warning].lastinfo = info;

  // print message only the first time this warning is encountered
  if (!d->warning[warning].number) {
    mju_warning("%s Time = %.4f.", mju_warningText(warning, info), d->time);
  }

  // increase counter
  d->warning[warning].number++;
}


//-------------------------- effective-metric predicates -------------------------------------------

// the selected integrator performs the constraint solve in the effective metric.
// The option-level gate decision; d->efm_active reports whether the per-step build ran
int mj_isMetric(const mjModel* m) {
  return m->opt.integrator == mjINT_DISCRETE;
}


// does the active metric step populate the qH backbone factor (efm_diag or nefmK)
int mj_effUseQH(const mjData* d) {
  return d->efm_active && (d->efm_diag != NULL || d->nefmK > 0);
}


// do the tendon and actuator classes enter the metric. Under solver=PGS -- and only
// there -- they are excluded and their forces integrate explicitly: the dual assembles
// its constraint-space AR from the backbone factor, which cannot carry their couplings,
// and a consistent backbone metric beats a solve whose forces and accelerations disagree.
// Noslip atop a primal solver keeps the couplings: the main solve runs in the full
// metric and the post-pass consumes the backbone AR as an approximation. Flex, which is
// too stiff to exclude, is rejected by mj_checkDiscrete instead
int mj_effCouplings(const mjModel* m) {
  return mj_isMetric(m) && m->opt.solver != mjSOL_PGS;
}


// tendon i has a spring: nonzero stiffness or stiffness polynomial
int mj_tendonHasStiffness(const mjModel* m, int i) {
  return m->tendon_stiffness[i] != 0 ||
         !mju_isZero(m->tendon_stiffnesspoly + mjNPOLY*i, mjNPOLY);
}


// tendon i has a damper: nonzero damping, damping polynomial, or a damped attached actuator
int mj_tendonHasDamping(const mjModel* m, int i) {
  return m->tendon_damping[i] != 0 ||
         !mju_isZero(m->tendon_dampingpoly + mjNPOLY*i, mjNPOLY) ||
         mj_actuatorHasDamping(m, mjOBJ_TENDON, i);
}


// flex f has a nonzero stretch stiffness record (raw stiffness, or the strain equality
// eigenmodes). Volume-mode interpolated flexes store one dense block per cell and empty cells
// (no mesh content) keep an all-zero block, so the first block alone is not representative
int mj_flexHasStiffness(const mjModel* m, int f) {
  int adr = m->flex_stiffnessadr[f];
  if (adr < 0) {
    return 0;
  }
  const mjtNum* k = m->flex_stiffness + adr;

  // standard flex: element 0 has stiffness if any does
  int order = m->flex_interp[f];
  if (order == 0) {
    return k[0] != 0;
  }

  // shrink-wrapped shell cage: any non-degenerate cage triangle counts (stride 21)
  if (order < 0) {
    int nelem = mj_flexCageElemNum(m, f);
    for (int t=0; t < nelem; t++) {
      if (k[21*t] != 0) {
        return 1;
      }
    }
    return 0;
  }

  // volume-mode interpolated flex: any 3D cell counts
  int cx = m->flex_cellnum[3*f+0];
  int cy = m->flex_cellnum[3*f+1];
  int cz = m->flex_cellnum[3*f+2];
  int npe = (order+1)*(order+1)*(order+1);
  int nelem = cx*cy*cz;
  int stride = 9*npe*npe;
  for (int e=0; e < nelem; e++) {
    if (k[(size_t)e*stride] != 0) {
      return 1;
    }
  }
  return 0;
}


// does flex f contribute elastic stiffness to the metric. Unlike the assembler gate
// mjd_flexStiff_active (engine_derivative.c), interpolated flexes are included: their
// stiffness is carried matrix-free
int mj_effFlexStiffPossible(const mjModel* m, int f) {
  // rigid flexes do not contribute stiffness
  if (m->flex_rigid[f]) {
    return 0;
  }

  // 1D flexes: rod bending
  if (m->flex_dim[f] == 1) {
    return m->flex_bendingadr[f] >= 0;
  }

  // stretch stiffness present (the strain equality mode stores its constraint
  // eigenmodes in this block instead)
  if (m->flex_edgeequality[f] != 3 && mj_flexHasStiffness(m, f)) {
    return 1;
  }

  // bending: an allocated block does not imply stiffness
  // (strain-constrained and zero-elasticity flexes carry an all-zero block)
  int badr = m->flex_bendingadr[f];
  if (badr < 0) {
    return 0;
  }
  if (m->flex_interp[f] < 0) {
    return !mju_isZero(m->flex_bending + badr + mj_flexCageEdgeNum(m, f),
                       mjSHELL_BEND_SIZE * mj_flexCageElemNum(m, f));
  }
  if (m->flex_dim[f] == 2 && !m->flex_interp[f]) {
    return !mju_isZero(m->flex_bending + badr + m->flex_edgenum[f],
                       mjSHELL_BEND_SIZE * m->flex_elemnum[f]);
  }
  int end = m->nflexbending;
  for (int g=f+1; g < m->nflex; g++) {
    if (m->flex_bendingadr[g] >= 0) {
      end = m->flex_bendingadr[g];
      break;
    }
  }
  return !mju_isZero(m->flex_bending + badr, end - badr);
}


// does flex f contribute 0D SPH viscosity to the metric
int mj_effFlexViscPossible(const mjModel* m, int f) {
  return !m->flex_rigid[f] && m->flex_dim[f] == 0 && m->flex_viscosity[f] > 0;
}


// does flex f have 0D SPH pressure enabled
int mj_flexHasPressure(const mjModel* m, int f) {
  return !m->flex_rigid[f] && m->flex_dim[f] == 0 && m->flex_restdensity[f] > 0;
}


// does any flex have 0D SPH pressure enabled
int mj_hasFlexPressure(const mjModel* m) {
  for (int f = 0; f < m->nflex; f++) {
    if (mj_flexHasPressure(m, f)) {
      return 1;
    }
  }
  return 0;
}


// does flex f need the implicit metric treatment: elastic stiffness or 0D SPH viscosity
int mj_effFlexPossible(const mjModel* m, int f) {
  return mj_effFlexStiffPossible(m, f) || mj_effFlexViscPossible(m, f);
}


// does any flex need the implicit metric treatment: elastic stiffness or 0D SPH viscosity
int mj_effFlexAny(const mjModel* m) {
  for (int f=0; f < m->nflex; f++) {
    if (mj_effFlexPossible(m, f)) {
      return 1;
    }
  }
  return 0;
}


// damping of flex f in the metric, clamped PSD-safe like the joint and tendon damping
// derivatives: the force of a negative damping integrates explicitly
mjtNum mj_effFlexDamping(const mjModel* m, int f) {
  return mju_max(0, m->flex_damping[f]);
}


// can this tendon contribute to the metric (model-level; mirrored by island discovery
// and the sleep wake rule)
int mj_effTendonPossible(const mjModel* m, int i) {
  return (!mjDISABLED(mjDSBL_SPRING) && mj_tendonHasStiffness(m, i)) ||
         (!mjDISABLED(mjDSBL_DAMPER) && mj_tendonHasDamping(m, i));
}


// can this actuator contribute to the metric (model-level type check; mirrored by island discovery)
int mj_effActuatorPossible(const mjModel* m, int i) {
  if (mjDISABLED(mjDSBL_ACTUATION)) {
    return 0;
  }
  return m->actuator_biastype[i] == mjBIAS_AFFINE  ||
         m->actuator_biastype[i] == mjBIAS_SO3     ||
         m->actuator_biastype[i] == mjBIAS_DCMOTOR ||
         m->actuator_biastype[i] == mjBIAS_MUSCLE  ||
         m->actuator_gaintype[i] == mjGAIN_AFFINE  ||
         m->actuator_gaintype[i] == mjGAIN_SO3     ||
         m->actuator_gaintype[i] == mjGAIN_MUSCLE  ||
         m->actuator_gaintype[i] == mjGAIN_DCMOTOR;
}


// return 1 if IPC flex contact mode is active (per-flex ipc="true" or deprecated flag ipc)
int mj_isIPC(const mjModel* m) {
  if (mjENABLED(mjENBL_IPC)) {
    return 1;
  }
  for (int f = 0; f < m->nflex; f++) {
    if (m->flex_ipc[f]) {
      return 1;
    }
  }
  return 0;
}


// runtime option validation for the discrete integrator
void mj_checkDiscrete(const mjModel* m) {
  int ipc = mj_isIPC(m);

  // the IPC contact mode is a mode of the discrete integrator: its inner solves are the
  // discrete solve, so no other integrator can host it
  if (ipc && m->opt.integrator != mjINT_DISCRETE) {
    mjERROR("IPC flex contact requires integrator='discrete'");
  }

  // the inner solves use a primal solver (Newton or CG) over the monolithic problem
  if (ipc && m->opt.solver != mjSOL_NEWTON && m->opt.solver != mjSOL_CG) {
    mjERROR("IPC flex contact requires solver='Newton' or 'CG'");
  }

  // inverse dynamics is not supported under IPC (discreteAcc), and this option runs it
  // on every step
  if (ipc && mjENABLED(mjENBL_FWDINV)) {
    mjERROR("IPC flex contact does not support flag fwdinv: inverse dynamics is not available");
  }

  // the IPC step appends every articulated tree to its solve and writes the result back, with no
  // notion of a sleeping tree; sleeping bodies are also invisible to its flex broad phase
  if (ipc && mjENABLED(mjENBL_SLEEP)) {
    mjERROR("IPC flex contact does not support flag sleep");
  }

  // SNH elasticity requires the discrete integrator's effective metric
  if (!mj_isMetric(m)) {
    for (int f=0; f < m->nflex; f++) {
      int stiffnessadr = m->flex_stiffnessadr[f];
      if (!m->flex_interp[f] && m->flex_dim[f] == 3 && stiffnessadr >= 0 &&
          m->flex_stiffness[stiffnessadr+21] != 0) {
        mjERROR("stable Neo-Hookean elasticity requires integrator='discrete'");
      }
    }

    // until the discrete integrator, flex elasticity was integrated implicitly under
    // implicit and implicitfast; those models need the metric. Euler and RK4 always
    // integrated it explicitly and still do
    if (m->opt.integrator == mjINT_IMPLICIT || m->opt.integrator == mjINT_IMPLICITFAST) {
      for (int f=0; f < m->nflex; f++) {
        if (mj_effFlexStiffPossible(m, f)) {
          mjERROR("flex elasticity is no longer integrated implicitly under "
                  "integrator='implicit' and 'implicitfast': set "
                  "integrator='discrete', or 'Euler' with a small timestep");
        }
      }
    }
    return;
  }
  for (int f=0; f < m->nflex; f++) {
    if (!m->flex_rigid[f] && (m->flex_edgestiffness[f] != 0 || m->flex_edgedamping[f] != 0)) {
      mjERROR("discrete integrator: flex edge stiffness and damping are not supported; "
              "use <elasticity> or <edge equality> instead");
    }
  }
  if (mj_isDual(m)) {
    // the dual solvers assemble the constraint-space AR from an explicit factorization of
    // the metric, and the only factor is the qH backbone. Under PGS the tendon and
    // actuator classes are therefore excluded from the metric and integrate explicitly
    // (mj_effCouplings), and the backbone IS the metric; under a primal solver without
    // mjENBL_PRIMALNOSLIP, the noslip post-pass consumes the backbone AR as an approximation.
    // Flex cannot be excluded: explicit flex elasticity is the divergence the metric exists
    // to prevent
    if (mj_effFlexAny(m)) {
      mjERROR("discrete integrator: PGS and noslip not yet supported with flex");
    }
  }
  if (mjENABLED(mjENBL_SLEEP) && mjDISABLED(mjDSBL_ISLAND)) {
    mjERROR("discrete integrator: sleep without islands not yet supported");
  }
}


//-------------------------- flex elasticity -------------------------------------------------------

// temporary spectral representation of one projected material Hessian in the
// signed SVD frame F = U diag(sigma) V'; only the assembled Cartesian blocks are cached
typedef struct {
  mjtNum rotation[9];       // U
  mjtNum gradient[4][3];    // V' grad(N_i)
  mjtNum stretch[9];        // projected 3x3 block coupling diagonal variations of F
  mjtNum symmetric[3];      // projected symmetric off-diagonal modes: (01, 02, 12)
  mjtNum skew[3];           // projected skew off-diagonal modes: (01, 02, 12)
} mjSnhHessian;

// project the SNH material Hessian, using existing normalized reference vertices and half sizes
static void snhProject(mjSnhHessian* hessian, const mjtNum k[24], mjtNum edgevec[6][3],
                       const mjtNum elongation[6], const mjtNum* vert0, const int vert[4],
                       const mjtNum size[3]);

// pull the projected material Hessian back to a world-space vertex-pair block
static void snhProjectedBlock(mjtNum block[9], const mjSnhHessian* hessian, int i, int j);


// accumulate off += u0*v0^T + u1*v1^T + u2*v2^T - tension*I (transposed when flip != 0)
static mjALWAYS_INLINE void stretchEdgeBlock3(mjtNum* restrict off, int flip, mjtNum tension,
                                              mjtNum4 u0, mjtNum4 v0, mjtNum4 u1, mjtNum4 v1,
                                              mjtNum4 u2, mjtNum4 v2) {
  mjtNum q0[4], q1[4], q2[4];
  v4_store(q0, v0);
  v4_store(q1, v1);
  v4_store(q2, v2);
  mjtNum4 c0 = v4_add(v4_add(v4_mul(u0, v4_splat(q0[0])), v4_mul(u1, v4_splat(q1[0]))),
                      v4_mul(u2, v4_splat(q2[0])));
  mjtNum4 c1 = v4_add(v4_add(v4_mul(u0, v4_splat(q0[1])), v4_mul(u1, v4_splat(q1[1]))),
                      v4_mul(u2, v4_splat(q2[1])));
  mjtNum4 c2 = v4_add(v4_add(v4_mul(u0, v4_splat(q0[2])), v4_mul(u1, v4_splat(q1[2]))),
                      v4_mul(u2, v4_splat(q2[2])));
  mjtNum col0[4], col1[4], col2[4];
  v4_store(col0, c0);
  v4_store(col1, c1);
  v4_store(col2, c2);
  mjtNum geo = -tension;
  if (!flip) {
    off[0] += col0[0] + geo; off[1] += col1[0];       off[2] += col2[0];
    off[3] += col0[1];       off[4] += col1[1] + geo; off[5] += col2[1];
    off[6] += col0[2];       off[7] += col1[2];       off[8] += col2[2] + geo;
  } else {
    off[0] += col0[0] + geo; off[1] += col0[1];       off[2] += col0[2];
    off[3] += col1[0];       off[4] += col1[1] + geo; off[5] += col1[2];
    off[6] += col2[0];       off[7] += col2[1];       off[8] += col2[2] + geo;
  }
}


// accumulate 3D StVK tetrahedron stretch Hessian blocks directly from packed[0..20]:
// H_ij = sum_{a in inc(i)} (2*s_{i,a}*e_a) * q_{j,a}^T - tension_e*I, where
// q_{j,a} = sum_{b in inc(j)} s_{j,b}*M_{a,b}*e_b (18 outer products instead of 54,
// no metric[36] unpack, compile-time edge incidence)
static mjALWAYS_INLINE void stretchElemHessian3D(mjtNum* restrict offdiag,
                                                 const int* restrict fedge, int ea,
                                                 const int* restrict eelem_t,
                                                 const int* restrict vert,
                                                 mjtNum edges[6][3],
                                                 const mjtNum* restrict p,
                                                 const mjtNum tension[6]) {
  mjtNum4 e0 = v4_load3(edges[0]), e1 = v4_load3(edges[1]), e2 = v4_load3(edges[2]);
  mjtNum4 e3 = v4_load3(edges[3]), e4 = v4_load3(edges[4]), e5 = v4_load3(edges[5]);
  mjtNum4 two = v4_splat(2), neg2 = v4_splat(-2);
  mjtNum4 p2e0 = v4_mul(two, e0), n2e0 = v4_mul(neg2, e0);
  mjtNum4 p2e1 = v4_mul(two, e1), n2e1 = v4_mul(neg2, e1);
  mjtNum4 p2e2 = v4_mul(two, e2), n2e2 = v4_mul(neg2, e2);
  mjtNum4 p2e3 = v4_mul(two, e3), n2e3 = v4_mul(neg2, e3);
  mjtNum4 p2e4 = v4_mul(two, e4), n2e4 = v4_mul(neg2, e4);
  mjtNum4 p2e5 = v4_mul(two, e5), n2e5 = v4_mul(neg2, e5);

  // edge 0: (0, 1), i=0 {+0,-2,+4}, j=1 {-0,+1,+5}
  mjtNum4 q1_0 = v4_add(v4_sub(v4_mul(v4_splat(p[1]), e1), v4_mul(v4_splat(p[0]), e0)),
                        v4_mul(v4_splat(p[5]), e5));
  mjtNum4 q1_2 = v4_add(v4_sub(v4_mul(v4_splat(p[7]), e1), v4_mul(v4_splat(p[2]), e0)),
                        v4_mul(v4_splat(p[14]), e5));
  mjtNum4 q1_4 = v4_add(v4_sub(v4_mul(v4_splat(p[9]), e1), v4_mul(v4_splat(p[4]), e0)),
                        v4_mul(v4_splat(p[19]), e5));
  int id0 = eelem_t[0];
  stretchEdgeBlock3(offdiag + 9*id0, fedge[2*(ea+id0)] != vert[0], tension[0],
                    p2e0, q1_0, n2e2, q1_2, p2e4, q1_4);

  // edge 1: (1, 2), i=1 {-0,+1,+5}, j=2 {-1,+2,+3}
  mjtNum4 q2_0 = v4_add(v4_sub(v4_mul(v4_splat(p[2]), e2), v4_mul(v4_splat(p[1]), e1)),
                        v4_mul(v4_splat(p[3]), e3));
  mjtNum4 q2_1 = v4_add(v4_sub(v4_mul(v4_splat(p[7]), e2), v4_mul(v4_splat(p[6]), e1)),
                        v4_mul(v4_splat(p[8]), e3));
  mjtNum4 q2_5 = v4_add(v4_sub(v4_mul(v4_splat(p[14]), e2), v4_mul(v4_splat(p[10]), e1)),
                        v4_mul(v4_splat(p[17]), e3));
  int id1 = eelem_t[1];
  stretchEdgeBlock3(offdiag + 9*id1, fedge[2*(ea+id1)] != vert[1], tension[1],
                    n2e0, q2_0, p2e1, q2_1, p2e5, q2_5);

  // edge 2: (2, 0), i=2 {-1,+2,+3}, j=0 {+0,-2,+4}
  mjtNum4 q0_1 = v4_add(v4_sub(v4_mul(v4_splat(p[1]), e0), v4_mul(v4_splat(p[7]), e2)),
                        v4_mul(v4_splat(p[9]), e4));
  mjtNum4 q0_2 = v4_add(v4_sub(v4_mul(v4_splat(p[2]), e0), v4_mul(v4_splat(p[11]), e2)),
                        v4_mul(v4_splat(p[13]), e4));
  mjtNum4 q0_3 = v4_add(v4_sub(v4_mul(v4_splat(p[3]), e0), v4_mul(v4_splat(p[12]), e2)),
                        v4_mul(v4_splat(p[16]), e4));
  int id2 = eelem_t[2];
  stretchEdgeBlock3(offdiag + 9*id2, fedge[2*(ea+id2)] != vert[2], tension[2],
                    n2e1, q0_1, p2e2, q0_2, p2e3, q0_3);

  // shared vertex j=3: inc(3) = {-3,-4,-5}; r3_a = -q_{3,a} = M_{a,3}*e3 + M_{a,4}*e4 + M_{a,5}*e5
  mjtNum4 r3_0 = v4_add(v4_add(v4_mul(v4_splat(p[3]), e3), v4_mul(v4_splat(p[4]), e4)),
                        v4_mul(v4_splat(p[5]), e5));
  mjtNum4 r3_1 = v4_add(v4_add(v4_mul(v4_splat(p[8]), e3), v4_mul(v4_splat(p[9]), e4)),
                        v4_mul(v4_splat(p[10]), e5));
  mjtNum4 r3_2 = v4_add(v4_add(v4_mul(v4_splat(p[12]), e3), v4_mul(v4_splat(p[13]), e4)),
                        v4_mul(v4_splat(p[14]), e5));
  mjtNum4 r3_3 = v4_add(v4_add(v4_mul(v4_splat(p[15]), e3), v4_mul(v4_splat(p[16]), e4)),
                        v4_mul(v4_splat(p[17]), e5));
  mjtNum4 r3_4 = v4_add(v4_add(v4_mul(v4_splat(p[16]), e3), v4_mul(v4_splat(p[18]), e4)),
                        v4_mul(v4_splat(p[19]), e5));
  mjtNum4 r3_5 = v4_add(v4_add(v4_mul(v4_splat(p[17]), e3), v4_mul(v4_splat(p[19]), e4)),
                        v4_mul(v4_splat(p[20]), e5));

  // edge 3: (2, 3), i=2 {-1,+2,+3}, q3 = -r3 => signs {+1,-2,-3}
  int id3 = eelem_t[3];
  stretchEdgeBlock3(offdiag + 9*id3, fedge[2*(ea+id3)] != vert[2], tension[3],
                    p2e1, r3_1, n2e2, r3_2, n2e3, r3_3);

  // edge 4: (0, 3), i=0 {+0,-2,+4}, q3 = -r3 => signs {-0,+2,-4}
  int id4 = eelem_t[4];
  stretchEdgeBlock3(offdiag + 9*id4, fedge[2*(ea+id4)] != vert[0], tension[4],
                    n2e0, r3_0, p2e2, r3_2, n2e4, r3_4);

  // edge 5: (1, 3), i=1 {-0,+1,+5}, q3 = -r3 => signs {+0,-1,-5}
  int id5 = eelem_t[5];
  stretchEdgeBlock3(offdiag + 9*id5, fedge[2*(ea+id5)] != vert[1], tension[5],
                    p2e0, r3_0, n2e1, r3_1, n2e5, r3_5);
}


// accumulate 2D StVK element stretch Hessian blocks into offdiag
static mjALWAYS_INLINE void stretchElemHessian2D(mjtNum* restrict offdiag,
                                                 const int* restrict fedge, int ea,
                                                 const int* restrict eelem_t,
                                                 const int* restrict vert, mjtNum edges[3][3],
                                                 const mjtNum metric[9], const mjtNum tension[3]) {
  // vertex -> incident edge indices (ascending) in mj_stretchEdges[0], with sign +1 when
  // the vertex is edge[a][0] and -1 when edge[a][1]
  static const int inc2_e[3][2] = {{1, 2}, {0, 2}, {0, 1}};
  static const mjtNum inc2_s[3][2] = {{-1, 1}, {1, -1}, {-1, 1}};
  const int (*edge)[2] = mj_stretchEdges[0];
  mjtNum4 e4[3];
  for (int e=0; e < 3; e++) {
    e4[e] = v4_load3(edges[e]);
  }
  for (int e=0; e < 3; e++) {
    int i = edge[e][0], j = edge[e][1];
    int id = eelem_t[e];
    if (fedge[2*(ea+id)] != vert[i]) {
      int swap = i;
      i = j;
      j = swap;
    }
    const int* ie = inc2_e[i];
    const mjtNum* is = inc2_s[i];
    const int* je = inc2_e[j];
    const mjtNum* js = inc2_s[j];
    mjtNum4 c0 = v4_splat(0), c1 = v4_splat(0), c2 = v4_splat(0);
    for (int ia=0; ia < 2; ia++) {
      int a = ie[ia];
      mjtNum sa2 = 2 * is[ia];
      mjtNum4 ea4 = e4[a];
      const mjtNum* ma = metric + 3*a;
      for (int ib=0; ib < 2; ib++) {
        int b = je[ib];
        mjtNum w = (sa2 * js[ib]) * ma[b];
        mjtNum4 wea = v4_mul(v4_splat(w), ea4);
        const mjtNum* eb = edges[b];
        c0 = v4_add(c0, v4_mul(wea, v4_splat(eb[0])));
        c1 = v4_add(c1, v4_mul(wea, v4_splat(eb[1])));
        c2 = v4_add(c2, v4_mul(wea, v4_splat(eb[2])));
      }
    }
    mjtNum col0[4], col1[4], col2[4];
    v4_store(col0, c0);
    v4_store(col1, c1);
    v4_store(col2, c2);
    mjtNum geo = -tension[e];
    mjtNum* restrict off = offdiag + 9*id;
    off[0] += col0[0] + geo; off[1] += col1[0];       off[2] += col2[0];
    off[3] += col0[1];       off[4] += col1[1] + geo; off[5] += col2[1];
    off[6] += col0[2];       off[7] += col1[2];       off[8] += col2[2] + geo;
  }
}


// cache the unscaled Cartesian stretch Hessian of a standard 2D or 3D flex
// StVK retains its tensile geometric term; SNH projects each element's material Hessian to PSD
void mj_flexHessian(const mjModel* m, mjData* d, int f) {
  if (d->flex_hessian_valid[f]) {
    return;
  }

  int va = m->flex_vertadr[f], ea = m->flex_edgeadr[f];
  mjtNum* diagonal = d->flexvert_hessian + 6*va;
  mjtNum* offdiag = d->flexedge_hessian + 9*ea;

  mju_zero(diagonal, 6*m->flex_vertnum[f]);
  mju_zero(offdiag, 9*m->flex_edgenum[f]);

  const mjtNum* k = m->flex_stiffness + m->flex_stiffnessadr[f];
  int dim = m->flex_dim[f];
  int snh = dim == 3 && k[21] != 0;

  const int (*edge)[2] = mj_stretchEdges[dim-2];
  const int* elem = m->flex_elem + m->flex_elemdataadr[f];
  const int* eelem = m->flex_elemedge + m->flex_elemedgeadr[f];

  const mjtNum* xpos = d->flexvert_xpos + 3*va;
  const mjtNum* length = d->flexedge_length + ea;
  const mjtNum* rest = m->flexedge_length0 + ea;
  const mjtNum* plastic = m->flex_plasticadr[f] >= 0 && (m->flex_plasticmode[f] & 2) ?
                          d->plastic + m->flex_plasticadr[f] : NULL;

  int nelem = m->flex_elemnum[f];
  int nedgenum = m->flex_edgenum[f];

  // precompute L^2 - L0^2 once per unique edge (shared by ~5 elements in 3D tet meshes)
  mj_markStack(d);
  mjtNum* edge_dsq = nedgenum > 0 ? mjSTACKALLOC(d, nedgenum, mjtNum) : NULL;
  for (int e=0; e < nedgenum; e++) {
    edge_dsq[e] = length[e]*length[e] - rest[e]*rest[e];
  }

  if (snh) {
    for (int t=0; t < nelem; t++) {
      const int* vert = elem + 4*t;
      const mjtNum* packed = k + 24*t;
      const mjtNum* eplastic = plastic ? plastic + 6*t : NULL;
      const int* te = eelem + 6*t;
      mjtNum edges[6][3], elongation[6];
      mjSnhHessian projected;
      mj_stretchEdgeVectors(edges, xpos, vert, 3);
      if (eplastic) {
        for (int e=0; e < 6; e++) elongation[e] = edge_dsq[te[e]] - eplastic[e];
      } else {
        for (int e=0; e < 6; e++) elongation[e] = edge_dsq[te[e]];
      }
      snhProject(&projected, packed, edges, elongation, m->flex_vert0 + 3*va, vert,
                 m->flex_size + 3*f);
      // assemble one block per edge, oriented from its first endpoint to its second
      // the opposite block is its transpose by Hessian symmetry
      for (int e=0; e < 6; e++) {
        int i = edge[e][0], j = edge[e][1];
        int id = te[e];
        const int* endpoints = m->flex_edge + 2*(ea+id);
        if (endpoints[0] != vert[i]) {
          int swap = i;
          i = j;
          j = swap;
        }
        mjtNum block[9];
        snhProjectedBlock(block, &projected, i, j);
        mju_addTo(offdiag + 9*id, block, 9);
      }
    }
  } else if (dim == 3) {
    for (int t=0; t < nelem; t++) {
      const int* vert = elem + 4*t;
      const mjtNum* packed = k + 24*t;
      const mjtNum* eplastic = plastic ? plastic + 6*t : NULL;
      const int* te = eelem + 6*t;
      mjtNum edges[6][3], elongation[6], tension[6];
      mj_stretchEdgeVectors(edges, xpos, vert, 3);
      if (eplastic) {
        for (int e=0; e < 6; e++) elongation[e] = edge_dsq[te[e]] - eplastic[e];
      } else {
        for (int e=0; e < 6; e++) elongation[e] = edge_dsq[te[e]];
      }
      mj_stretchTension6(tension, packed, elongation);
      for (int e=0; e < 6; e++) {
        tension[e] = mju_max(tension[e], 0);
      }
      stretchElemHessian3D(offdiag, m->flex_edge, ea, te, vert, edges, packed, tension);
    }
  } else {
    for (int t=0; t < nelem; t++) {
      const int* vert = elem + 3*t;
      const mjtNum* packed = k + 21*t;
      const mjtNum* eplastic = plastic ? plastic + 3*t : NULL;
      const int* te = eelem + 3*t;
      mjtNum edges[6][3], elongation[3], metric[36], tension[6];
      mj_stretchEdgeVectors(edges, xpos, vert, 2);
      if (eplastic) {
        for (int e=0; e < 3; e++) elongation[e] = edge_dsq[te[e]] - eplastic[e];
      } else {
        for (int e=0; e < 3; e++) elongation[e] = edge_dsq[te[e]];
      }
      mj_stretchMetric(metric, packed, 3);
      mj_stretchTension3(tension, packed, elongation);
      for (int e=0; e < 3; e++) {
        tension[e] = mju_max(tension[e], 0);
      }
      stretchElemHessian2D(offdiag, m->flex_edge, ea, te, vert, edges, metric, tension);
    }
  }

  mj_freeStack(d);

  // translation invariance gives H_ii = -sum_{j != i} H_ij
  // pack each symmetric diagonal block as (00, 01, 02, 11, 12, 22)
  for (int e=0; e < m->flex_edgenum[f]; e++) {
    const int* vert = m->flex_edge + 2*(ea+e);
    const mjtNum* block = offdiag + 9*e;
    int id = 0;
    for (int r=0; r < 3; r++) {
      for (int c=r; c < 3; c++) {
        diagonal[6*vert[0]+id] -= block[3*r+c];
        diagonal[6*vert[1]+id] -= block[3*c+r];
        id++;
      }
    }
  }
  d->flex_hessian_valid[f] = 1;
}


// add scale * cached Cartesian Hessian * vec to res
void mj_flexHessianMul(const mjModel* m, const mjData* d, int f, mjtNum* res,
                       const mjtNum* vec, mjtNum scale) {
  const mjtNum* diagonal = d->flexvert_hessian + 6*m->flex_vertadr[f];
  int ea = m->flex_edgeadr[f];
  const mjtNum* offdiag = d->flexedge_hessian + 9*ea;
  for (int v=0; v < m->flex_vertnum[f]; v++) {
    const mjtNum* a = diagonal + 6*v;
    const mjtNum* x = vec + 3*v;
    res[3*v]   += scale*(a[0]*x[0] + a[1]*x[1] + a[2]*x[2]);
    res[3*v+1] += scale*(a[1]*x[0] + a[3]*x[1] + a[4]*x[2]);
    res[3*v+2] += scale*(a[2]*x[0] + a[4]*x[1] + a[5]*x[2]);
  }
  for (int e=0; e < m->flex_edgenum[f]; e++) {
    const int* v = m->flex_edge + 2*(ea+e);
    const mjtNum* a = offdiag + 9*e;
    const mjtNum* x = vec + 3*v[0];
    const mjtNum* y = vec + 3*v[1];
    for (int r=0; r < 3; r++) {
      res[3*v[0]+r] += scale*(a[3*r]*y[0] + a[3*r+1]*y[1] + a[3*r+2]*y[2]);
      res[3*v[1]+r] += scale*(a[r]*x[0] + a[3+r]*x[1] + a[6+r]*x[2]);
    }
  }
}


// number of coarse surface quads on a shell cage flex (flex_interp < 0)
int mj_flexCageQuadNum(const mjModel* m, int f) {
  if (m->flex_interp[f] >= 0) {
    return 0;
  }
  int cx = m->flex_cellnum[3*f+0];
  int cy = m->flex_cellnum[3*f+1];
  int cz = m->flex_cellnum[3*f+2];
  return 2 * (cx*cy + cy*cz + cx*cz);
}


// number of coarse triangles on a shell cage flex (2*Q)
int mj_flexCageElemNum(const mjModel* m, int f) {
  return 2 * mj_flexCageQuadNum(m, f);
}


// number of coarse edges on a shell cage flex (3*Q)
int mj_flexCageEdgeNum(const mjModel* m, int f) {
  return 3 * mj_flexCageQuadNum(m, f);
}


// canonical boundary node index on an (nx, ny, nz) box surface (matches BuildBoxSurfaceQuads)
static int boxSurfaceNodeId(int nx, int ny, int nz, int gi, int gj, int gk) {
  int slice0 = ny * nz;
  if (gi == 0) {
    return gj * nz + gk;
  }
  int mid_slice = 2 * (ny + nz - 2);
  if (gi == nx - 1) {
    return slice0 + (nx - 2) * mid_slice + gj * nz + gk;
  }
  int base = slice0 + (gi - 1) * mid_slice;
  if (gj == 0) {
    return base + gk;
  }
  if (gj == ny - 1) {
    return base + nz + 2 * (ny - 2) + gk;
  }
  return base + nz + 2 * (gj - 1) + (gk == nz - 1 ? 1 : 0);
}


// add one cage triangle (v0, v1, v2) to output arrays and edge adjacency table
static void cageEmitTri(int t, int v0, int v1, int v2,
                        int* elem, int* elemedge, int* edge, int* edgeflap,
                        int* adj_cnt, int* adj_to, int* adj_id, int* nedge) {
  const int (*local_edge)[2] = mj_stretchEdges[0];
  int v[3] = {v0, v1, v2};
  if (elem) {
    elem[3*t+0] = v0;
    elem[3*t+1] = v1;
    elem[3*t+2] = v2;
  }
  if (!elemedge && !edge && !edgeflap) {
    return;
  }
  for (int e=0; e < 3; e++) {
    int a = v[local_edge[e][0]];
    int b = v[local_edge[e][1]];
    int u = a < b ? a : b;
    int w = a < b ? b : a;
    int opp = v[e];
    int cnt = adj_cnt[u];
    int eid = -1;
    for (int k=0; k < cnt; k++) {
      if (adj_to[8*u+k] == w) {
        eid = adj_id[8*u+k];
        break;
      }
    }
    if (eid < 0) {
      eid = (*nedge)++;
      adj_to[8*u+cnt] = w;
      adj_id[8*u+cnt] = eid;
      adj_cnt[u] = cnt + 1;
      if (edge) {
        edge[2*eid+0] = u;
        edge[2*eid+1] = w;
      }
      if (edgeflap) {
        edgeflap[2*eid+0] = opp;
        edgeflap[2*eid+1] = -1;
      }
    } else if (edgeflap) {
      edgeflap[2*eid+1] = opp;
    }
    if (elemedge) {
      elemedge[3*t+e] = eid;
    }
  }
}


// emit 2 triangles for quad qi = (q0, q1, q2, q3) using per-quad diagonal split flag
static void cageEmitQuad(int qi, int q0, int q1, int q2, int q3, const mjtBool* diag,
                         int* elem, int* elemedge, int* edge, int* edgeflap,
                         int* adj_cnt, int* adj_to, int* adj_id, int* nedge) {
  if (!diag || !diag[qi]) {
    cageEmitTri(2*qi+0, q0, q1, q2, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, nedge);
    cageEmitTri(2*qi+1, q0, q2, q3, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, nedge);
  } else {
    cageEmitTri(2*qi+0, q0, q1, q3, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, nedge);
    cageEmitTri(2*qi+1, q1, q2, q3, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, nedge);
  }
}


// reconstruct coarse shell cage topology from cellnum (cx, cy, cz) and per-quad diagonal flags
void mj_flexCageTopo(const int cellnum[3], const mjtBool* diag,
                     int* elem, int* elemedge, int* edge, int* edgeflap,
                     int* scratch) {
  int cx = cellnum[0], cy = cellnum[1], cz = cellnum[2];
  if (cx < 1 || cy < 1 || cz < 1) {
    return;
  }
  int nx = cx + 1, ny = cy + 1, nz = cz + 1;
  int nq = 2 * (cx*cy + cy*cz + cx*cz);
  int nn = nq + 2;
  int* adj_cnt = NULL;
  int* adj_to = NULL;
  int* adj_id = NULL;
  if (elemedge || edge || edgeflap) {
    adj_cnt = scratch;
    adj_to = scratch + nn;
    adj_id = scratch + 9*nn;
    memset(adj_cnt, 0, nn*sizeof(int));
  }
  int qi = 0, nedge = 0;
  // x = 0 (-x outward) and x = nx - 1 (+x outward)
  for (int j=0; j < cy; j++) {
    for (int k=0; k < cz; k++) {
      cageEmitQuad(qi++,
                   boxSurfaceNodeId(nx, ny, nz, 0, j, k),
                   boxSurfaceNodeId(nx, ny, nz, 0, j, k+1),
                   boxSurfaceNodeId(nx, ny, nz, 0, j+1, k+1),
                   boxSurfaceNodeId(nx, ny, nz, 0, j+1, k),
                   diag, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, &nedge);
      cageEmitQuad(qi++,
                   boxSurfaceNodeId(nx, ny, nz, nx-1, j, k),
                   boxSurfaceNodeId(nx, ny, nz, nx-1, j+1, k),
                   boxSurfaceNodeId(nx, ny, nz, nx-1, j+1, k+1),
                   boxSurfaceNodeId(nx, ny, nz, nx-1, j, k+1),
                   diag, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, &nedge);
    }
  }
  // y = 0 (-y outward) and y = ny - 1 (+y outward)
  for (int i=0; i < cx; i++) {
    for (int k=0; k < cz; k++) {
      cageEmitQuad(qi++,
                   boxSurfaceNodeId(nx, ny, nz, i, 0, k),
                   boxSurfaceNodeId(nx, ny, nz, i+1, 0, k),
                   boxSurfaceNodeId(nx, ny, nz, i+1, 0, k+1),
                   boxSurfaceNodeId(nx, ny, nz, i, 0, k+1),
                   diag, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, &nedge);
      cageEmitQuad(qi++,
                   boxSurfaceNodeId(nx, ny, nz, i, ny-1, k),
                   boxSurfaceNodeId(nx, ny, nz, i, ny-1, k+1),
                   boxSurfaceNodeId(nx, ny, nz, i+1, ny-1, k+1),
                   boxSurfaceNodeId(nx, ny, nz, i+1, ny-1, k),
                   diag, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, &nedge);
    }
  }
  // z = 0 (-z outward) and z = nz - 1 (+z outward)
  for (int i=0; i < cx; i++) {
    for (int j=0; j < cy; j++) {
      cageEmitQuad(qi++,
                   boxSurfaceNodeId(nx, ny, nz, i, j, 0),
                   boxSurfaceNodeId(nx, ny, nz, i, j+1, 0),
                   boxSurfaceNodeId(nx, ny, nz, i+1, j+1, 0),
                   boxSurfaceNodeId(nx, ny, nz, i+1, j, 0),
                   diag, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, &nedge);
      cageEmitQuad(qi++,
                   boxSurfaceNodeId(nx, ny, nz, i, j, nz-1),
                   boxSurfaceNodeId(nx, ny, nz, i+1, j, nz-1),
                   boxSurfaceNodeId(nx, ny, nz, i+1, j+1, nz-1),
                   boxSurfaceNodeId(nx, ny, nz, i, j+1, nz-1),
                   diag, elem, elemedge, edge, edgeflap, adj_cnt, adj_to, adj_id, &nedge);
    }
  }
}


// stack-allocate and reconstruct requested shell cage topology arrays for flex f on d's stack
void mj_flexCageTopoStack(const mjModel* m, mjData* d, int f,
                          int** elem, int** elemedge, int** edge, int** edgeflap) {
  int nce = mj_flexCageElemNum(m, f);
  int ncg = mj_flexCageEdgeNum(m, f);
  int nn = m->flex_nodenum[f];
  int* el = elem ? mjSTACKALLOC(d, 3*nce, int) : NULL;
  int* ee = elemedge ? mjSTACKALLOC(d, 3*nce, int) : NULL;
  int* eg = edge ? mjSTACKALLOC(d, 2*ncg, int) : NULL;
  int* ef = edgeflap ? mjSTACKALLOC(d, 2*ncg, int) : NULL;
  if (elem) *elem = el;
  if (elemedge) *elemedge = ee;
  if (edge) *edge = eg;
  if (edgeflap) *edgeflap = ef;
  const mjtBool* diag = m->flex_cagediag + m->flex_celladr[f];
  if (ee || eg || ef) {
    mj_markStack(d);
    int* scratch = mjSTACKALLOC(d, 17*nn, int);
    mj_flexCageTopo(m->flex_cellnum + 3*f, diag, el, ee, eg, ef, scratch);
    mj_freeStack(d);
  } else {
    mj_flexCageTopo(m->flex_cellnum + 3*f, diag, el, NULL, NULL, NULL, NULL);
  }
}


// compute rest edge lengths of a shell cage flex from m->flex_node0 (length: nedge)
void mj_flexCageEdgeLen0(const mjModel* m, int f, const int* edge, int nedge, mjtNum* len0) {
  const mjtNum* node0 = m->flex_node0 + 3*m->flex_nodeadr[f];
  for (int e=0; e < nedge; e++) {
    len0[e] = mju_dist3(node0 + 3*edge[2*e+0], node0 + 3*edge[2*e+1]);
  }
}


// assemble the unscaled Cartesian stretch Hessian of a shrink-wrapped shell cage (flex_interp < 0);
// d may be NULL to ignore plastic strain (e.g. rest-state evaluation)
void mj_flexCageHessian(const mjModel* m, const mjData* d, int f, const mjtNum* xpos,
                        const int* elem, const int* elemedge, const int* edge,
                        const mjtNum* rest, mjtNum* diagonal, mjtNum* offdiag) {
  int nnode = m->flex_nodenum[f];
  int nce = mj_flexCageElemNum(m, f);
  int ncg = mj_flexCageEdgeNum(m, f);

  mju_zero(diagonal, 6*nnode);
  mju_zero(offdiag, 9*ncg);

  const mjtNum* k = m->flex_stiffness + m->flex_stiffnessadr[f];
  const mjtNum* plastic = d && m->flex_plasticadr[f] >= 0 && (m->flex_plasticmode[f] & 2) ?
                          d->plastic + m->flex_plasticadr[f] : NULL;

  // compute current edge lengths on the fly per triangle (no mjData array needed)
  for (int t=0; t < nce; t++) {
    const int* vert = elem + 3*t;
    const int* te = elemedge + 3*t;
    const mjtNum* packed = k + 21*t;
    const mjtNum* eplastic = plastic ? plastic + 3*t : NULL;
    mjtNum edges[6][3], elongation[3], metric[36], tension[6];
    mj_stretchEdgeVectors(edges, xpos, vert, 2);
    for (int e=0; e < 3; e++) {
      mjtNum l0 = rest[te[e]];
      elongation[e] = mju_dot3(edges[e], edges[e]) - l0*l0;
      if (eplastic) {
        elongation[e] -= eplastic[e];
      }
    }
    mj_stretchMetric(metric, packed, 3);
    mj_stretchTension3(tension, packed, elongation);
    for (int e=0; e < 3; e++) {
      tension[e] = mju_max(tension[e], 0);
    }
    stretchElemHessian2D(offdiag, edge, 0, te, vert, edges, metric, tension);
  }

  for (int e=0; e < ncg; e++) {
    const int* vert = edge + 2*e;
    const mjtNum* block = offdiag + 9*e;
    int id = 0;
    for (int r=0; r < 3; r++) {
      for (int c=r; c < 3; c++) {
        diagonal[6*vert[0]+id] -= block[3*r+c];
        diagonal[6*vert[1]+id] -= block[3*c+r];
        id++;
      }
    }
  }
}


// add scale * cage Hessian * vec to res (flex-local Cartesian node order)
void mj_flexCageHessianMul(const mjModel* m, int f, const int* edge, int nedge,
                           const mjtNum* diagonal, const mjtNum* offdiag,
                           mjtNum* res, const mjtNum* vec, mjtNum scale) {
  int nnode = m->flex_nodenum[f];
  for (int v=0; v < nnode; v++) {
    const mjtNum* a = diagonal + 6*v;
    const mjtNum* x = vec + 3*v;
    res[3*v]   += scale*(a[0]*x[0] + a[1]*x[1] + a[2]*x[2]);
    res[3*v+1] += scale*(a[1]*x[0] + a[3]*x[1] + a[4]*x[2]);
    res[3*v+2] += scale*(a[2]*x[0] + a[4]*x[1] + a[5]*x[2]);
  }
  for (int e=0; e < nedge; e++) {
    const int* v = edge + 2*e;
    const mjtNum* a = offdiag + 9*e;
    const mjtNum* x = vec + 3*v[0];
    const mjtNum* y = vec + 3*v[1];
    for (int r=0; r < 3; r++) {
      res[3*v[0]+r] += scale*(a[3*r]*y[0] + a[3*r+1]*y[1] + a[3*r+2]*y[2]);
      res[3*v[1]+r] += scale*(a[r]*x[0] + a[3+r]*x[1] + a[6+r]*x[2]);
    }
  }
}


//-------------------------- 1D rod bending --------------------------------------------------------

// smoothing of curved rod references at zero curvature, relative to the reference curvature
#define mjROD_SMOOTH ((mjtNum)1e-4)


// orthonormal axes (u, v) orthogonal to the edge (x1, x2); returns 0 if the edge is degenerate
static int rodEdgeFrame(const mjtNum x1[3], const mjtNum x2[3], mjtNum u[3], mjtNum v[3]) {
  mjtNum frame[9] = {0};
  mju_sub3(frame, x2, x1);
  if (mju_normalize3(frame) < mjMINVAL) {
    return 0;
  }
  mju_makeFrame(frame);
  mju_copy3(u, frame+3);
  mju_copy3(v, frame+6);
  return 1;
}


// curvature binormal of a rod hinge and its Jacobian, see Bergou et al., "Discrete Elastic Rods"
int mj_rodHinge(const mjtNum xa[3], const mjtNum xv[3], const mjtNum xb[3],
                mjtNum kb[3], mjtNum J[27]) {
  mjtNum e0[3], e1[3];
  mju_sub3(e0, xv, xa);
  mju_sub3(e1, xb, xv);
  mjtNum l0 = mju_norm3(e0), l1 = mju_norm3(e1);
  mjtNum denom = l0*l1 + mju_dot3(e0, e1);
  if (l0 < mjMINVAL || l1 < mjMINVAL || denom < mjMINVAL) {
    return 0;
  }
  mjtNum cross[3];
  mji_cross(cross, e0, e1);
  mju_scl3(kb, cross, 2/denom);
  if (!J) {
    return 1;
  }

  // gradients of denom with respect to e0 and e1
  mjtNum g0[3], g1[3];
  mju_scl3(g0, e0, l1/l0);
  mju_addTo3(g0, e1);
  mju_scl3(g1, e1, l0/l1);
  mju_addTo3(g1, e0);

  // A0 = d(kb)/d(e0) = (-2[e1]x - kb g0') / denom,  A1 = d(kb)/d(e1) = (2[e0]x - kb g1') / denom
  mjtNum A0[9] = {0, e1[2], -e1[1], -e1[2], 0, e1[0], e1[1], -e1[0], 0};
  mjtNum A1[9] = {0, -e0[2], e0[1], e0[2], 0, -e0[0], -e0[1], e0[0], 0};
  for (int r=0; r < 3; r++) {
    for (int c=0; c < 3; c++) {
      A0[3*r+c] = (2*A0[3*r+c] - kb[r]*g0[c]) / denom;
      A1[3*r+c] = (2*A1[3*r+c] - kb[r]*g1[c]) / denom;
    }
  }

  // J = [-A0, A0 - A1, A1]
  for (int r=0; r < 3; r++) {
    for (int c=0; c < 3; c++) {
      J[9*r+c]   = -A0[3*r+c];
      J[9*r+3+c] = A0[3*r+c] - A1[3*r+c];
      J[9*r+6+c] = A1[3*r+c];
    }
  }
  return 1;
}


// signed dihedral angle theta in [-pi, pi] between triangles (x0, x1, x2) and (x1, x0, x3) across
// shared edge (x0, x1), and its exact gradient grad[0..3] with respect to (x0, x1, x2, x3);
// regularizes nearly collapsed flaps (altitude/edge < 1e-3); returns 0 if completely degenerate
int mj_dihedralAngleGrad(const mjtNum x0[3], const mjtNum x1[3],
                         const mjtNum x2[3], const mjtNum x3[3],
                         mjtNum* theta_out, mjtNum grad[4][3]) {
  mjtNum e0[3], e1[3], e2[3], e3[3], e4[3];
  mju_sub3(e0, x1, x0);
  mju_sub3(e1, x2, x0);
  mju_sub3(e2, x3, x0);
  mju_sub3(e3, x2, x1);
  mju_sub3(e4, x3, x1);

  mjtNum n1[3], n2[3];
  mji_cross(n1, e0, e1);
  mji_cross(n2, e2, e0);

  mjtNum L2 = mju_dot3(e0, e0);
  mjtNum n1_sq = mju_dot3(n1, n1);
  mjtNum n2_sq = mju_dot3(n2, n2);
  if (L2 <= mjMINVAL*mjMINVAL || n1_sq <= mjMINVAL*mjMINVAL || n2_sq <= mjMINVAL*mjMINVAL) {
    return 0;
  }
  mjtNum L = mju_sqrt(L2);

  if (theta_out) {
    mjtNum n1xn2[3];
    mji_cross(n1xn2, n1, n2);
    mjtNum s = mju_dot3(n1xn2, e0) / L;
    mjtNum c = mju_dot3(n1, n2);
    *theta_out = mju_atan2(s, c);
  }

  if (grad) {
    // shared aspect-ratio floor (altitude/edge >= 1e-3) bounds 1/|n|^2 on collapsed flaps while
    // scaling both flaps equally so exact torque cancellation (rigid-rotation invariance) holds
    mjtNum floor = (mjtNum)1e-6 * L2 * L2;
    mjtNum inv1, inv2;
    if (n1_sq < floor && n1_sq <= n2_sq) {
      inv1 = 1 / (L * floor);
      inv2 = (n1_sq / n2_sq) / (L * floor);
    } else if (n2_sq < floor) {
      inv1 = (n2_sq / n1_sq) / (L * floor);
      inv2 = 1 / (L * floor);
    } else {
      inv1 = 1 / (L * n1_sq);
      inv2 = 1 / (L * n2_sq);
    }
    mjtNum u1[3], u2[3];
    mju_scl3(u1, n1, inv1);
    mju_scl3(u2, n2, inv2);

    mjtNum c01 = -mju_dot3(e0, e3);
    mjtNum c02 = -mju_dot3(e0, e4);
    mjtNum c11 =  mju_dot3(e0, e1);
    mjtNum c12 =  mju_dot3(e0, e2);

    for (int j = 0; j < 3; j++) {
      grad[0][j] = c01 * u1[j] + c02 * u2[j];
      grad[1][j] = c11 * u1[j] + c12 * u2[j];
      grad[2][j] = -L2 * u1[j];
      grad[3][j] = -L2 * u2[j];
    }
  }
  return 1;
}


// gradient, Hessian, and damping weights of a single rod hinge in kb space
void mj_rodHingeWeights(mjtNum g[3], mjtNum Wk[9], mjtNum Wd[9],
                        const mjtNum kb[3], mjtNum k, mjtNum kb0) {
  mjtNum r = mju_norm3(kb);
  mjtNum n[3] = {0, 0, 0};
  if (r >= mjMINVAL) {
    mju_scl3(n, kb, 1/r);
  }

  // straight reference: energy k |kb|^2, gradient 2k kb, Hessian 2k I
  if (kb0 == 0) {
    if (g) mju_scl3(g, kb, 2*k);
    for (int i=0; i < 3; i++) {
      for (int j=0; j < 3; j++) {
        mjtNum w = (i == j) ? 2*k : 0;
        if (Wk) Wk[3*i+j] = w;
        if (Wd) Wd[3*i+j] = r < mjMINVAL ? w : 2*k*n[i]*n[j];
      }
    }
    return;
  }

  // curved reference: energy k (rho - gam)^2 kb0^2, with rho = sqrt((|kb|/kb0)^2 + e^2) the
  // smoothed relative curvature and gam = sqrt(1 + e^2) its reference value
  mjtNum e2 = mjROD_SMOOTH*mjROD_SMOOTH;
  mjtNum gam = mju_sqrt(1 + e2);
  mjtNum c = r/kb0;
  mjtNum rho2 = c*c + e2;
  mjtNum rho = mju_sqrt(rho2);
  mjtNum s = 1 - gam/rho;
  if (g) mju_scl3(g, kb, 2*k*s);

  // Hessian: tangential 2k s and radial 2k (1 - gam e^2 / rho^3), clamped to PSD
  mjtNum tang = mju_max(0, s);
  mjtNum rad = mju_max(0, 1 - gam*e2/(rho*rho2));
  for (int i=0; i < 3; i++) {
    for (int j=0; j < 3; j++) {
      mjtNum delta = (i == j) ? 1 : 0;
      if (Wk) {
        Wk[3*i+j] = r < mjMINVAL ? 0 : 2*k*(tang*(delta - n[i]*n[j]) + rad*n[i]*n[j]);
      }
      if (Wd) {
        Wd[3*i+j] = r < mjMINVAL ? 2*k*delta : 2*k*n[i]*n[j];
      }
    }
  }
}


// curvature binormals of a rod hinge pair in a frame orthogonal to their shared edge
int mj_rodPair(const mjtNum x0[3], const mjtNum x1[3], const mjtNum x2[3], const mjtNum x3[3],
               mjtNum om[4], mjtNum J[48]) {
  mjtNum kba[3], kbb[3], Ja[27], Jb[27], u[3], v[3];
  if (!mj_rodHinge(x0, x1, x2, kba, J ? Ja : NULL) ||
      !mj_rodHinge(x1, x2, x3, kbb, J ? Jb : NULL) ||
      !rodEdgeFrame(x1, x2, u, v)) {
    return 0;
  }

  om[0] = mju_dot3(kba, u);
  om[1] = mju_dot3(kba, v);
  om[2] = mju_dot3(kbb, u);
  om[3] = mju_dot3(kbb, v);
  if (!J) {
    return 1;
  }

  // rows of J: u'Ja and v'Ja on columns x0..x2, u'Jb and v'Jb on columns x1..x3
  mju_zero(J, 48);
  for (int k=0; k < 9; k++) {
    J[k]      = u[0]*Ja[k] + u[1]*Ja[9+k] + u[2]*Ja[18+k];
    J[12+k]   = v[0]*Ja[k] + v[1]*Ja[9+k] + v[2]*Ja[18+k];
    J[27+k]   = u[0]*Jb[k] + u[1]*Jb[9+k] + u[2]*Jb[18+k];
    J[39+k]   = v[0]*Jb[k] + v[1]*Jb[9+k] + v[2]*Jb[18+k];
  }
  return 1;
}


// gradient, Hessian, and damping weights of a rod hinge pair in om space
void mj_rodPairWeights(mjtNum g[4], mjtNum Wk[16], mjtNum Wd[16],
                       const mjtNum om[4], mjtNum w0, mjtNum w1, const mjtNum prm[4]) {
  mjtNum r0a = prm[0], r0b = prm[1], tc = prm[2], ts = prm[3];
  mjtNum kt = mju_sqrt(tc*tc + ts*ts);
  if (w0 <= 0 && w1 <= 0 && kt <= 0) {
    if (g) mju_zero(g, 4);
    if (Wk) mju_zero(Wk, 16);
    if (Wd) mju_zero(Wd, 16);
    return;
  }

  mjtNum e2 = mjROD_SMOOTH*mjROD_SMOOTH;
  mjtNum gam = mju_sqrt(1 + e2);

  // hinge a: smoothed curvature magnitude and unit binormal
  mjtNum ra = mju_sqrt(om[0]*om[0] + om[1]*om[1]);
  mjtNum na[2] = {0, 0};
  if (ra >= mjMINVAL) {
    na[0] = om[0] / ra;
    na[1] = om[1] / ra;
  }
  mjtNum ca = r0a > 0 ? ra / r0a : 0;
  mjtNum rho2a = ca*ca + e2;
  mjtNum rhoa = mju_sqrt(rho2a);
  mjtNum sa = r0a > 0 ? 1 - gam / rhoa : 1;

  // hinge b: smoothed curvature magnitude and unit binormal
  mjtNum rb = mju_sqrt(om[2]*om[2] + om[3]*om[3]);
  mjtNum nb[2] = {0, 0};
  if (rb >= mjMINVAL) {
    nb[0] = om[2] / rb;
    nb[1] = om[3] / rb;
  }
  mjtNum cb = r0b > 0 ? rb / r0b : 0;
  mjtNum rho2b = cb*cb + e2;
  mjtNum rhob = mju_sqrt(rho2b);
  mjtNum sb = r0b > 0 ? 1 - gam / rhob : 1;

  // smoothed unit binormals nta = alpa * oma, ntb = alpb * omb and their 2x2 Jacobians Ma, Mb
  mjtNum alpa = r0a > 0 ? gam / (rhoa * r0a) : 0;
  mjtNum alpb = r0b > 0 ? gam / (rhob * r0b) : 0;
  mjtNum nta[2] = {alpa * om[0], alpa * om[1]};
  mjtNum ntb[2] = {alpb * om[2], alpb * om[3]};
  mjtNum scla = ca * ca / rho2a;
  mjtNum Ma[4] = {
    alpa * (1 - scla * na[0] * na[0]),
    -alpa * scla * na[0] * na[1],
    -alpa * scla * na[1] * na[0],
    alpa * (1 - scla * na[1] * na[1])
  };
  mjtNum sclb = cb * cb / rho2b;
  mjtNum Mb[4] = {
    alpb * (1 - sclb * nb[0] * nb[0]),
    -alpb * sclb * nb[0] * nb[1],
    -alpb * sclb * nb[1] * nb[0],
    alpb * (1 - sclb * nb[1] * nb[1])
  };

  // gradient: radial bending + dihedral torsion kt |R(dphi0) nta - ntb|^2
  if (g) {
    mjtNum da[2] = {
      kt * nta[0] - (tc * ntb[0] + ts * ntb[1]),
      kt * nta[1] - (-ts * ntb[0] + tc * ntb[1])
    };
    mjtNum db[2] = {
      kt * ntb[0] - (tc * nta[0] - ts * nta[1]),
      kt * ntb[1] - (ts * nta[0] + tc * nta[1])
    };
    g[0] = 2 * w0 * sa * om[0] + 2 * (Ma[0] * da[0] + Ma[1] * da[1]);
    g[1] = 2 * w0 * sa * om[1] + 2 * (Ma[2] * da[0] + Ma[3] * da[1]);
    g[2] = 2 * w1 * sb * om[2] + 2 * (Mb[0] * db[0] + Mb[1] * db[1]);
    g[3] = 2 * w1 * sb * om[3] + 2 * (Mb[2] * db[0] + Mb[3] * db[1]);
  }

  // Hessian: clamped radial bending + Gauss-Newton torsion 2 kt Jr' Jr (PSD, exact at reference)
  if (Wk) {
    mjtNum tanga = r0a > 0 ? mju_max(0, sa) : 1;
    mjtNum rada = r0a > 0 ? mju_max(0, 1 - gam * e2 / (rhoa * rho2a)) : 1;
    mjtNum tangb = r0b > 0 ? mju_max(0, sb) : 1;
    mjtNum radb = r0b > 0 ? mju_max(0, 1 - gam * e2 / (rhob * rho2b)) : 1;

    // Ma * T' where T = [tc, -ts; ts, tc]
    mjtNum MaTt[4] = {
      Ma[0] * tc - Ma[1] * ts,  Ma[0] * ts + Ma[1] * tc,
      Ma[2] * tc - Ma[3] * ts,  Ma[2] * ts + Ma[3] * tc
    };

    mju_zero(Wk, 16);
    for (int i=0; i < 2; i++) {
      for (int j=0; j < 2; j++) {
        mjtNum delta = (i == j) ? 1 : 0;
        mjtNum Wka = (r0a > 0 && ra < mjMINVAL) ? 0 :
                     2 * w0 * (tanga * (delta - na[i]*na[j]) + rada * na[i]*na[j]);
        mjtNum Wkb = (r0b > 0 && rb < mjMINVAL) ? 0 :
                     2 * w1 * (tangb * (delta - nb[i]*nb[j]) + radb * nb[i]*nb[j]);
        mjtNum Ma2 = Ma[2*i+0] * Ma[0+j] + Ma[2*i+1] * Ma[2+j];
        mjtNum Mb2 = Mb[2*i+0] * Mb[0+j] + Mb[2*i+1] * Mb[2+j];
        mjtNum Kab = -2 * (MaTt[2*i+0] * Mb[0+j] + MaTt[2*i+1] * Mb[2+j]);

        Wk[4*i + j]         = Wka + 2 * kt * Ma2;
        Wk[4*(i+2) + (j+2)] = Wkb + 2 * kt * Mb2;
        Wk[4*i + (j+2)]     = Kab;
        Wk[4*(j+2) + i]     = Kab;
      }
    }
  }

  // damping: radial curvature rates + dihedral twist rate, orthogonal to edge rotations
  if (Wd) {
    mjtNum qd[4] = {0, 0, 0, 0};
    if (ra >= mjMINVAL && rb >= mjMINVAL && r0a > 0 && r0b > 0) {
      mjtNum scla_d = alpa * (cb / rhob);
      mjtNum sclb_d = alpb * (ca / rhoa);
      qd[0] = scla_d * na[1];
      qd[1] = -scla_d * na[0];
      qd[2] = -sclb_d * nb[1];
      qd[3] = sclb_d * nb[0];
    }
    mju_zero(Wd, 16);
    for (int i=0; i < 2; i++) {
      for (int j=0; j < 2; j++) {
        mjtNum delta = (i == j) ? 1 : 0;
        Wd[4*i + j]         = ra < mjMINVAL ? 2*w0*delta : 2*w0*na[i]*na[j];
        Wd[4*(i+2) + (j+2)] = rb < mjMINVAL ? 2*w1*delta : 2*w1*nb[i]*nb[j];
      }
    }
    for (int i=0; i < 4; i++) {
      for (int j=0; j < 4; j++) {
        Wd[4*i + j] += 2 * kt * qd[i] * qd[j];
      }
    }
  }
}


// nominal pose of body b at qpos0 (slide/hinge joints at 0)
static void rodBodyPose0(const mjModel* m, int b, mjtNum pos[3], mjtNum quat[4]) {
  if (b <= 0) {
    mju_zero3(pos);
    mju_unit4(quat);
    return;
  }
  mju_copy3(pos, m->body_pos + 3*b);
  mju_copy4(quat, m->body_quat + 4*b);
  for (int cur = m->body_parentid[b]; cur > 0; cur = m->body_parentid[cur]) {
    mjtNum p[3], q[4];
    mju_rotVecQuat(p, pos, m->body_quat + 4*cur);
    mju_add3(pos, p, m->body_pos + 3*cur);
    mju_mulQuat(q, m->body_quat + 4*cur, quat);
    mju_copy4(quat, q);
  }
}


// nominal world position of flex vertex gv at qpos0
static void rodVertPos0(const mjModel* m, int gv, mjtNum xpos0[3], mjtNum xquat0[4]) {
  int b = m->flex_vertbodyid[gv];
  rodBodyPose0(m, b, xpos0, xquat0);
  const mjtNum* v = m->flex_vert + 3*gv;
  if (v[0] || v[1] || v[2]) {
    mjtNum off[3];
    mju_rotVecQuat(off, v, xquat0);
    mju_addTo3(xpos0, off);
  }
}


// parallel-transport unit vector u_in (orthogonal to t_from) to t_to; returns 0 if antipodal
static int rodParallelTransport(const mjtNum t_from[3], const mjtNum t_to[3],
                                const mjtNum u_in[3], mjtNum u_out[3], mjtNum v_out[3]) {
  mjtNum denom = 1 + mju_dot3(t_from, t_to);
  if (denom < mjMINVAL) {
    return 0;
  }
  mjtNum sum[3];
  mju_add3(sum, t_from, t_to);
  mjtNum scale = mju_dot3(t_to, u_in) / denom;
  mju_addScl3(u_out, u_in, sum, -scale);
  mju_normalize3(u_out);
  mji_cross(v_out, t_to, u_out);
  return 1;
}


// twist hinge joint ID of chain edge e (0 <= e <= nhinge), or -1 if none; edge 0's joint (free
// root) is the joint of edge 1 minus one, which the compiler validates
static int rodEdgeTwistJnt(const mjtNum* b, int nhinge, int root_clamped, int e) {
  if (e < 0 || e > nhinge) {
    return -1;
  }
  if (e == 0) {
    const mjtNum* h0 = b + 1;
    if (h0[3] >= 0) {
      return -1;
    }
    int jnt1 = (int)h0[7];
    return (!root_clamped && jnt1 >= 1) ? (jnt1 - 1) : -1;
  }
  const mjtNum* h = b + 1 + mjROD_HINGE_SIZE*(e - 1);
  if (h[3] >= 0) {
    return -1;
  }
  return (int)h[7];
}


// 1 if the first edge of the 1D rod chain with bending data b is clamped (both vertices on one
// body)
static int rodRootClamped(const mjModel* m, int f, const mjtNum* b) {
  int va = m->flex_vertadr[f];
  return m->flex_vertbodyid[va + (int)b[1 + 0]] == m->flex_vertbodyid[va + (int)b[1 + 1]];
}


// 1 if the last edge of the 1D rod chain with bending data b is clamped (both vertices on one
// body), with at least two hinges so that the first edge's joint convention still holds
static int rodTailClamped(const mjModel* m, int f, const mjtNum* b) {
  int nhinge = (int)b[0];
  if (nhinge < 2) {
    return 0;
  }
  const mjtNum* last = b + 1 + mjROD_HINGE_SIZE*(nhinge - 1);
  int va = m->flex_vertadr[f];
  return m->flex_vertbodyid[va + (int)last[1]] == m->flex_vertbodyid[va + (int)last[2]];
}


// clamped first (root) and last (tail) edges of the 1D DER rod chain of flex f
void mj_rodClampedEnds(const mjModel* m, int f, int* root, int* tail) {
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  *root = rodRootClamped(m, f, b);
  *tail = rodTailClamped(m, f, b);
}


// twist hinge joint ID of chain edge c (0 <= c <= nhinge) of a 1D rod, or -1 if none
int mj_rodChainTwistJnt(const mjModel* m, int f, int c) {
  if (m->flex_dim[f] != 1 || m->flex_bendingadr[f] < 0) {
    return -1;
  }
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  if (nhinge <= 0 || b[1 + 3] >= 0) {
    return -1;
  }
  int jnt = rodEdgeTwistJnt(b, nhinge, rodRootClamped(m, f, b), c);
  return (jnt >= 0 && jnt < m->njnt) ? jnt : -1;
}


// dof address of the twist hinge of chain edge c of a 1D rod, or -1 if none
int mj_rodChainTwistDof(const mjModel* m, int f, int c) {
  int jnt = mj_rodChainTwistJnt(m, f, c);
  return jnt >= 0 ? m->jnt_dofadr[jnt] : -1;
}


// time-parallel state (t_old, u_old) of chain edge e of 1D rod f in d->plastic, NULL if none (zero
// after mj_resetData, or a keyframe without plastic)
static const mjtNum* rodEdgeState(const mjModel* m, const mjData* d, int f, int e) {
  if (m->flex_plasticadr[f] < 0 || !d->plastic) {
    return NULL;
  }
  const mjtNum* s = d->plastic + m->flex_plasticadr[f] + 6*e;
  return (mju_dot3(s, s) > 0.25f && mju_dot3(s + 3, s + 3) > 0.25f) ? s : NULL;
}


// some unit normal u of unit vector t, and v = t x u
static void rodAnyNormal(const mjtNum t[3], mjtNum u[3], mjtNum v[3]) {
  mjtNum frame[9] = {t[0], t[1], t[2], 0, 0, 0, 0, 0, 0};
  mju_makeFrame(frame);
  mju_copy3(u, frame + 3);
  mji_cross(v, t, u);
}


// propagate qpos0 reference Bishop frame along a 1D DER rod chain: computes edge-0 local frame
// (frame_loc, u_loc, v_loc), optional per-edge qpos0 frames (t_ref, u_ref, 3*nedge each), and
// optional reference curvatures om0 (2*nhinge); returns 0 if any reference edge is degenerate
static int rodChainRefFrame(const mjModel* m, int f, const mjtNum* b, const int* v_chain,
                            int nhinge, int propagate, int compute_om0, mjtNum* xpos0,
                            mjtNum frame_loc[9], mjtNum u_loc[3], mjtNum v_loc[3],
                            mjtNum* t_ref, mjtNum* u_ref, mjtNum* om0) {
  int va = m->flex_vertadr[f];
  int b0 = m->flex_vertbodyid[va + v_chain[0]];
  int nvert_ref = propagate ? (nhinge + 2) : 2;
  mjtNum p0_b0[3], q0_b0[4], R0_0[9];
  rodBodyPose0(m, b0, p0_b0, q0_b0);
  mji_quat2Mat(R0_0, q0_b0);
  for (int k = 0; k < nvert_ref; k++) {
    mjtNum qk[4];
    rodVertPos0(m, va + v_chain[k], xpos0 + 3*k, qk);
  }

  mjtNum e0_ref[3];
  mju_zero(frame_loc, 9);
  mju_sub3(e0_ref, xpos0 + 3, xpos0);
  mji_mulMatTVec3(frame_loc, R0_0, e0_ref);
  if (mju_normalize3(frame_loc) < mjMINVAL) {
    return 0;
  }
  mju_makeFrame(frame_loc);
  mjtNum psi0 = (b[1 + 9] < 0) ? 0.5*mjPI : 0;
  mjtNum c0 = mju_cos(psi0), s0 = mju_sin(psi0);
  for (int c = 0; c < 3; c++) {
    u_loc[c] = c0*frame_loc[3 + c] + s0*frame_loc[6 + c];
    v_loc[c] = -s0*frame_loc[3 + c] + c0*frame_loc[6 + c];
  }

  mjtNum t_cur[3], u_cur[3], v_cur[3];
  mji_mulMatVec3(t_cur, R0_0, frame_loc);
  mji_mulMatVec3(u_cur, R0_0, u_loc);
  mji_mulMatVec3(v_cur, R0_0, v_loc);
  if (t_ref) mju_copy3(t_ref, t_cur);
  if (u_ref) mju_copy3(u_ref, u_cur);
  if (om0) mju_zero(om0, 2*nhinge);

  for (int h = 0; propagate && h < nhinge; h++) {
    if (compute_om0 && om0 && b[1 + mjROD_HINGE_SIZE*h + 6] > 0) {
      mjtNum kb_ref[3];
      if (mj_rodHinge(xpos0 + 3*h, xpos0 + 3*(h+1), xpos0 + 3*(h+2), kb_ref, NULL)) {
        om0[2*h + 0] = mju_dot3(kb_ref, u_cur);
        om0[2*h + 1] = mju_dot3(kb_ref, v_cur);
      }
    }
    mjtNum t_nxt[3], u_nxt[3];
    mju_sub3(t_nxt, xpos0 + 3*(h+2), xpos0 + 3*(h+1));
    if (mju_normalize3(t_nxt) < mjMINVAL ||
        !rodParallelTransport(t_cur, t_nxt, u_cur, u_nxt, v_cur)) {
      return 0;
    }
    mju_copy3(t_cur, t_nxt);
    mju_copy3(u_cur, u_nxt);
    if (t_ref) mju_copy3(t_ref + 3*(h+1), t_cur);
    if (u_ref) mju_copy3(u_ref + 3*(h+1), u_cur);
  }
  return 1;
}


// evaluate a 1D DER rod chain of single hinges with time-parallel reference directors and per-edge
// twist hinge DOFs; returns 1 if handled
//   d_stack == NULL allocates scratch via mju_malloc/mju_free (used by mj_rodBoxEdge)
static int rodChain(const mjModel* m, const mjData* d, mjData* d_stack, int f, mjtNum* energy_out,
                    mjtNum* frc, mjtNum* qfrc_out,
                    mjtNum* Wk_out, mjtNum* Wd_out, mjtNum* state_out,
                    mjtNum* elem_mat_out, mjtNum* ktheta_out) {
  int bendingadr = m->flex_bendingadr[f];
  if (bendingadr < 0) {
    return 0;
  }
  const mjtNum* b = m->flex_bending + bendingadr;
  int nhinge = (int)b[0];
  if (nhinge <= 0) {
    return 0;
  }

  int any_aniso = 0;
  int any_kb0 = 0;
  int any_twist_jnt = 0;
  for (int h = 0; h < nhinge; h++) {
    const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
    if (hinge[3] >= 0) {
      return 0;
    }
    if (h > 0) {
      const mjtNum* prev = b + 1 + mjROD_HINGE_SIZE*(h - 1);
      if ((int)hinge[0] != (int)prev[1] || (int)hinge[1] != (int)prev[2]) {
        return 0;
      }
    }
    if (hinge[5] != 0 || hinge[9] != 0) {
      any_aniso = 1;
    }
    if (hinge[6] > 0) {
      any_kb0 = 1;
    }
    if (hinge[7] >= 0) {
      any_twist_jnt = 1;
    }
  }

  // closed-loop chains are not handled by the open-chain DER solver
  const mjtNum* last_hinge = b + 1 + mjROD_HINGE_SIZE*(nhinge - 1);
  if ((int)last_hinge[1] == (int)b[1 + 0] || (int)last_hinge[2] == (int)b[1 + 0]) {
    return 0;
  }
  int has_twist = mj_rodHasTwist(m, f);
  if (!has_twist && !elem_mat_out) {
    return 0;
  }
  if (!any_aniso && !any_twist_jnt && !elem_mat_out) {
    return 0;
  }

  int nedge = nhinge + 1;
  int nvert_chain = nhinge + 2;
  int va = m->flex_vertadr[f];
  const mjtNum* xpos = d->flexvert_xpos + 3*va;
  int b0 = m->flex_vertbodyid[va + (int)b[1 + 0]];
  int b1 = m->flex_vertbodyid[va + (int)b[1 + 1]];
  int root_clamped = (b0 == b1);
  int tail_clamped = rodTailClamped(m, f, b);
  int bT = m->flex_vertbodyid[va + (int)last_hinge[2]];

  int need_J = (frc || Wk_out || Wd_out) ? 1 : 0;
  int need_eval = (energy_out || frc || qfrc_out || Wk_out || Wd_out || ktheta_out) ? 1 : 0;
  int need_dpsi = (energy_out || frc || qfrc_out || state_out) ? 1 : 0;
  int need_ref_chain = (need_eval && any_kb0) || tail_clamped;
  int nvert_ref = need_ref_chain ? nvert_chain : 2;
  size_t nnums = (size_t)(3*nvert_ref + 6*nhinge + 27*need_J*nhinge + 25*nedge);
  if (d_stack) {
    mj_markStack(d_stack);
  }
  mjtNum* buf = d_stack ? mjSTACKALLOC(d_stack, nnums, mjtNum)
                        : (mjtNum*)mju_malloc(nnums * sizeof(mjtNum));
  int* v_chain = d_stack ? mjSTACKALLOC(d_stack, nvert_chain, int)
                         : (int*)mju_malloc((size_t)nvert_chain * sizeof(int));
#define mjROD_FREE()          \
  do {                        \
    if (d_stack) {            \
      mj_freeStack(d_stack);  \
    } else {                  \
      mju_free(v_chain);      \
      mju_free(buf);          \
    }                         \
  } while (0)

  mjtNum* ptr = buf;
  for (int h = 0; h < nhinge; h++) {
    v_chain[h] = (int)b[1 + mjROD_HINGE_SIZE*h + 0];
  }
  v_chain[nhinge]     = (int)b[1 + mjROD_HINGE_SIZE*(nhinge - 1) + 1];
  v_chain[nhinge + 1] = (int)b[1 + mjROD_HINGE_SIZE*(nhinge - 1) + 2];

  // reference Bishop frame and curvatures om0 along reference edges in qpos0 coordinates
  mjtNum* xpos0 = ptr; ptr += 3*nvert_ref;
  mjtNum* om0 = ptr; ptr += 2*nhinge;
  mjtNum* t_ref = ptr; ptr += 3*nedge;
  mjtNum* u_ref = ptr; ptr += 3*nedge;
  mjtNum frame_loc[9], u_loc[3], v_loc[3], t0_ref[3], u0_ref[3], v0_ref[3];
  if (!rodChainRefFrame(m, f, b, v_chain, nhinge, need_ref_chain, need_eval,
                        xpos0, frame_loc, u_loc, v_loc, t_ref, u_ref, om0)) {
    mjROD_FREE();
    return 0;
  }
  mji_mulMatVec3(t0_ref, d->xmat + 9*b0, frame_loc);
  mji_mulMatVec3(u0_ref, d->xmat + 9*b0, u_loc);
  mji_mulMatVec3(v0_ref, d->xmat + 9*b0, v_loc);

  // clamped tail: the reference frame of the last edge rotates with its body, like the root's
  mjtNum tT_ref[3] = {0, 0, 0}, uT_ref[3] = {0, 0, 0};
  if (tail_clamped) {
    mjtNum pT[3], qT[4], R0_T[9], loc[3], R_rel[9];
    rodBodyPose0(m, bT, pT, qT);
    mji_quat2Mat(R0_T, qT);
    mji_mulMatMatT3(R_rel, d->xmat + 9*bT, R0_T);
    mji_mulMatVec3(loc, R_rel, t_ref + 3*nhinge);
    mju_copy3(tT_ref, loc);
    mji_mulMatVec3(loc, R_rel, u_ref + 3*nhinge);
    mju_copy3(uT_ref, loc);
  }

  // deformed edges and exact 6-mjtNum time-parallel reference directors in d->plastic (6*nedge)
  mjtNum* t_prev = ptr; ptr += 3*nedge;
  mjtNum* t_edge = ptr; ptr += 3*nedge;
  mjtNum* u_edge = ptr; ptr += 3*nedge;
  mjtNum* v_edge = ptr; ptr += 3*nedge;
  mjtNum* l_edge = ptr; ptr += nedge;
  for (int e = 0; e < nedge; e++) {
    mju_sub3(t_edge + 3*e, xpos + 3*v_chain[e+1], xpos + 3*v_chain[e]);
    l_edge[e] = mju_normalize3(t_edge + 3*e);
    if (l_edge[e] < mjMINVAL) {
      mjROD_FREE();
      return 0;
    }
  }

  const mjtNum* state = (has_twist && m->flex_plasticadr[f] >= 0 && d->plastic)
                        ? (d->plastic + m->flex_plasticadr[f]) : NULL;
  // reference director of each edge: the time-parallel transport of its state (t_old, u_old) to
  // the current tangent, the clamped first and last edges following their bodies. An edge without
  // state (after mj_resetData, or a keyframe without plastic) or whose transport fails takes the
  // spatial parallel transport of the previous edge's director, and a free first edge its qpos0
  // reference transported to the current tangent; a rod without state thus starts twist-free from
  // edge 0's current frame, and its state always initializes. Such directors are frozen like a
  // state (t_prev = t_edge): the vertex forces do not differentiate through the propagation
  mjtNum* anchored = ptr; ptr += nedge;
  for (int e = 0; e < nedge; e++) {
    mjtNum* te = t_edge + 3*e;
    if ((e == 0 && root_clamped) || (e == nhinge && tail_clamped)) {
      const mjtNum* tc = e ? tT_ref : t0_ref;
      const mjtNum* uc = e ? uT_ref : u0_ref;
      mju_copy3(t_prev + 3*e, tc);
      anchored[e] = 1;
      if (!rodParallelTransport(tc, te, uc, u_edge + 3*e, v_edge + 3*e)) {
        mjROD_FREE();
        return 0;
      }
      continue;
    }
    const mjtNum* state_e = state ? rodEdgeState(m, d, f, e) : NULL;
    if (state_e && rodParallelTransport(state_e, te, state_e + 3, u_edge + 3*e, v_edge + 3*e)) {
      mju_copy3(t_prev + 3*e, state_e);
      anchored[e] = 1;
      continue;
    }
    anchored[e] = 0;
    mju_copy3(t_prev + 3*e, te);
    mjtNum* ue = u_edge + 3*e;
    int ok = (e > 0) ? rodParallelTransport(te - 3, te, ue - 3, ue, v_edge + 3*e)
                     : rodParallelTransport(t_ref, te, u_ref, u_edge, v_edge);
    if (!ok) {
      rodAnyNormal(te, u_edge + 3*e, v_edge + 3*e);
    }
  }

  // reference twist dpsi_h of each hinge: the roll of edge h+1's reference director relative to
  // edge h's transported along the hinge. atan2 gives it modulo 2pi only; when both edges carry
  // time-parallel state, the unwrapped value of the previous step (stored after the frames)
  // selects the branch, so dpsi stays continuous on writhing or tumbling rods and the joint
  // difference theta[h+1] - theta[h] is never wrapped (twist beyond pi per hinge keeps its energy)
  const mjtNum* psi_state = state ? (state + 6*nedge) : NULL;
  mjtNum* dpsi = ptr; ptr += nhinge;
  for (int h = 0; need_dpsi && h < nhinge; h++) {
    mjtNum u_trans[3], v_trans[3];
    if (!rodParallelTransport(t_edge + 3*h, t_edge + 3*(h+1), u_edge + 3*h, u_trans, v_trans)) {
      mjROD_FREE();
      return 0;
    }
    dpsi[h] = mju_atan2(mju_dot3(u_edge + 3*(h+1), v_trans), mju_dot3(u_edge + 3*(h+1), u_trans));
    if (psi_state && anchored[h] && anchored[h+1]) {
      const mjtNum pi = mjPI;
      mjtNum jump = dpsi[h] - psi_state[h];
      dpsi[h] -= 2*pi * mju_round(jump / (2*pi));
    }
  }
  if (state_out) {
    for (int e = 0; e < nedge; e++) {
      mju_copy3(state_out + 6*e, t_edge + 3*e);
      mju_copy3(state_out + 6*e + 3, u_edge + 3*e);
    }
    mju_copy(state_out + 6*nedge, dpsi, nhinge);
  }
  if (!need_eval && !elem_mat_out) {
    mjROD_FREE();
    return 1;
  }

  mjtNum* theta = ptr; ptr += nedge;
  for (int e = 0; e < nedge; e++) {
    int jnt = rodEdgeTwistJnt(b, nhinge, root_clamped, e);
    theta[e] = (jnt >= 0) ? (d->qpos[m->jnt_qposadr[jnt]] - m->qpos0[m->jnt_qposadr[jnt]]) : 0;
  }

  mjtNum energy = 0;
  if (need_eval) {
    // evaluate hinge curvature binormals and Jacobians; this is the last failure exit, so a rod
    // that falls back to the isotropic path never leaves partial forces in frc or qfrc_out
    mjtNum* kb_all = ptr; ptr += 3*nhinge;
    mjtNum* J_all  = need_J ? (ptr += 27*nhinge, ptr - 27*nhinge) : NULL;
    for (int h = 0; h < nhinge; h++) {
      if (!mj_rodHinge(xpos + 3*v_chain[h], xpos + 3*v_chain[h+1], xpos + 3*v_chain[h+2],
                       kb_all + 3*h, J_all ? J_all + 27*h : NULL)) {
        mjROD_FREE();
        return 0;
      }
    }

    // dE/dtheta_e: also the energy's sensitivity to a roll of edge e's reference director
    mjtNum* grad_theta = ptr; ptr += nedge;
    mju_zero(grad_theta, nedge);
    mjtNum* g_edge = frc ? (ptr += 3*nedge, ptr - 3*nedge) : NULL;
    if (g_edge) {
      mju_zero(g_edge, 3*nedge);
    }
    if (ktheta_out) {
      mju_zero(ktheta_out, nedge);
    }

    // evaluate energy, kb-space weights/forces, and local reference director derivatives
    const mjtNum* bend_plastic = (state && (m->flex_plasticmode[f] & 1))
                                 ? (state + 6*nedge + nhinge) : NULL;
    for (int h = 0; h < nhinge; h++) {
      const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
      mjtNum k1 = hinge[4], k2 = k1 + hinge[5], kt = hinge[8];
      mjtNum kd1 = Wd_out ? mju_sqrt(k1 * k2) : 0;
      mjtNum w1_0 = om0[2*h + 0] + (bend_plastic ? bend_plastic[3*h + 0] : 0);
      mjtNum w2_0 = om0[2*h + 1] + (bend_plastic ? bend_plastic[3*h + 1] : 0);

      mjtNum g_kb[3] = {0, 0, 0};
      mjtNum Wk_h[9] = {0};
      mjtNum Wd_h[9] = {0};
      for (int side = 0; side < 2; side++) {
        int e = h + side;
        const mjtNum* ue = u_edge + 3*e;
        const mjtNum* ve = v_edge + 3*e;
        mjtNum om_e0 = mju_dot3(kb_all + 3*h, ue);
        mjtNum om_e1 = mju_dot3(kb_all + 3*h, ve);
        mjtNum ce = mju_cos(theta[e]), se = mju_sin(theta[e]);
        mjtNum m1[3], m2[3];
        for (int c = 0; c < 3; c++) {
          m1[c] = ce*ue[c] + se*ve[c];
          m2[c] = -se*ue[c] + ce*ve[c];
        }
        mjtNum w1 = ce*om_e0 + se*om_e1;
        mjtNum w2 = -se*om_e0 + ce*om_e1;
        mjtNum dw1 = w1 - w1_0, dw2 = w2 - w2_0;

        energy += (k1*dw1*dw1 + k2*dw2*dw2)/2;
        if (frc) {
          for (int c = 0; c < 3; c++) {
            g_kb[c] += k1*dw1*m1[c] + k2*dw2*m2[c];
          }
        }
        if (Wk_out) {
          for (int c = 0; c < 3; c++) {
            for (int d_idx = 0; d_idx < 3; d_idx++) {
              Wk_h[3*c + d_idx] += k1*m1[c]*m1[d_idx] + k2*m2[c]*m2[d_idx];
            }
          }
        }
        if (Wd_out) {
          for (int c = 0; c < 3; c++) {
            for (int d_idx = 0; d_idx < 3; d_idx++) {
              Wd_h[3*c + d_idx] += kd1*m1[c]*m1[d_idx] + k2*m2[c]*m2[d_idx];
            }
          }
        }
        mjtNum dE_dtheta = k1*dw1*w2 - k2*dw2*w1;
        grad_theta[e] += dE_dtheta;

        // bending stiffness of theta_e (dw1/dtheta = w2, dw2/dtheta = -w1): the exact second
        // derivative, clamped PSD per side. It equals the Gauss-Newton k1 w2^2 + k2 w1^2 at the
        // reference but, unlike it, vanishes for circular sections with a straight reference,
        // whose energy does not depend on theta: a Gauss-Newton k |w|^2 there would be a twist
        // stiffness absent from the force, i.e. artificial damping of rolling under discrete
        if (ktheta_out && (any_aniso || any_kb0 || bend_plastic)) {
          mjtNum kth = k1*(w2*w2 - dw1*w1) + k2*(w1*w1 - dw2*w2);
          ktheta_out[e] += mju_max(0, kth);
        }
      }

      if (need_dpsi) {
        mjtNum dtheta_p = bend_plastic ? bend_plastic[3*h + 2] : 0;
        mjtNum dtheta = theta[h+1] - theta[h] + dpsi[h] - dtheta_p;
        energy += kt * dtheta * dtheta;
        mjtNum tau_h = 2 * kt * dtheta;
        grad_theta[h]     -= tau_h;
        grad_theta[h + 1] += tau_h;
        if (frc) {
          mji_addToScl3(g_edge + 3*h,     kb_all + 3*h, tau_h / (2*l_edge[h]));
          mji_addToScl3(g_edge + 3*(h+1), kb_all + 3*h, tau_h / (2*l_edge[h+1]));
        }
      }

      if (Wk_out) {
        mju_copy(Wk_out + 9*h, Wk_h, 9);
      }
      if (Wd_out) {
        mjtNum r = mju_norm3(kb_all + 3*h);
        if (r < mjMINVAL) {
          mju_copy(Wd_out + 9*h, Wd_h, 9);
        } else {
          mjtNum n[3] = {kb_all[3*h+0]/r, kb_all[3*h+1]/r, kb_all[3*h+2]/r};
          mjtNum Wn[3];
          mji_mulMatVec3(Wn, Wd_h, n);
          mjtNum keff2 = mju_dot3(n, Wn);
          for (int r_i = 0; r_i < 3; r_i++) {
            for (int c_i = 0; c_i < 3; c_i++) {
              Wd_out[9*h + 3*r_i + c_i] = keff2 * n[r_i] * n[c_i];
            }
          }
        }
      }
      if (frc) {
        const mjtNum* J = J_all + 27*h;
        for (int i = 0; i < 3; i++) {
          for (int c = 0; c < 3; c++) {
            for (int r = 0; r < 3; r++) {
              frc[3*v_chain[h+i] + c] -= J[9*r + 3*i + c] * g_kb[r];
            }
          }
        }
      }
    }

    if (qfrc_out) {
      for (int e = 0; e < nedge; e++) {
        int jnt = rodEdgeTwistJnt(b, nhinge, root_clamped, e);
        if (jnt >= 0) {
          qfrc_out[m->jnt_dofadr[jnt]] -= grad_theta[e];
        }
      }
    }

    if (frc) {
      for (int e = 0; e < nedge; e++) {
        if (grad_theta[e] != 0) {
          mjtNum cross_e[3];
          mji_cross(cross_e, t_prev + 3*e, t_edge + 3*e);
          mjtNum denom_e = l_edge[e] * (1 + mju_dot3(t_prev + 3*e, t_edge + 3*e));
          if (denom_e >= mjMINVAL) {
            mji_addToScl3(g_edge + 3*e, cross_e, -grad_theta[e] / denom_e);
          }
        }
        mju_addTo3(frc + 3*v_chain[e],     g_edge + 3*e);
        mju_subFrom3(frc + 3*v_chain[e+1], g_edge + 3*e);
      }
    }

    // reaction torque on the bodies of clamped ends: their rotation rolls the end frame by
    // (t_ref + t_edge) / (1 + t_ref.t_edge) per unit rotation vector, at fixed edge tangent
    for (int end = 0; end < 2 && qfrc_out; end++) {
      int e = end ? nhinge : 0;
      if (!(end ? tail_clamped : root_clamped) || grad_theta[e] == 0) {
        continue;
      }
      const mjtNum* tc = end ? tT_ref : t0_ref;
      mjtNum d0 = 1 + mju_dot3(tc, t_edge + 3*e);
      if (d0 >= mjMINVAL) {
        mjtNum sum0[3], tau_b[3];
        mju_add3(sum0, tc, t_edge + 3*e);
        mju_scl3(tau_b, sum0, -grad_theta[e] / d0);
        int bw = m->body_weldid[end ? bT : b0];
        for (int i = m->body_dofadr[bw] + m->body_dofnum[bw] - 1; i >= 0; i = m->dof_parentid[i]) {
          qfrc_out[i] += mju_dot3(d->cdof + 6*i, tau_b);
        }
      }
    }
  }

  // populate per-element 3x3 rotation matrices [m1, m2, t] when requested
  if (elem_mat_out) {
    int elemnum = m->flex_elemnum[f];
    const int* edata = m->flex_elem + m->flex_elemdataadr[f];
    for (int e = 0; e < elemnum; e++) {
      int v0 = edata[2*e + 0], v1 = edata[2*e + 1];
      int c = (e < nedge && v_chain[e] == v0 && v_chain[e+1] == v1) ? e : -1;
      mjtNum sgn = 1;
      if (c < 0) {
        for (int k = 0; k < nedge; k++) {
          if (v_chain[k] == v0 && v_chain[k+1] == v1) {
            c = k;
            sgn = 1;
            break;
          } else if (v_chain[k] == v1 && v_chain[k+1] == v0) {
            c = k;
            sgn = -1;
            break;
          }
        }
      }
      if (c >= 0) {
        mjtNum ce = mju_cos(theta[c]), se = mju_sin(theta[c]);
        const mjtNum* uc = u_edge + 3*c;
        const mjtNum* vc = v_edge + 3*c;
        const mjtNum* tc = t_edge + 3*c;
        for (int r = 0; r < 3; r++) {
          elem_mat_out[9*e + 3*r + 0] = ce*uc[r] + se*vc[r];
          elem_mat_out[9*e + 3*r + 1] = sgn*(-se*uc[r] + ce*vc[r]);
          elem_mat_out[9*e + 3*r + 2] = sgn*tc[r];
        }
      } else {
        mju_zero(elem_mat_out + 9*e, 9);
        elem_mat_out[9*e + 0] = elem_mat_out[9*e + 4] = elem_mat_out[9*e + 8] = 1;
      }
    }
  }

  if (energy_out) {
    *energy_out = energy;
  }
  mjROD_FREE();
#undef mjROD_FREE
  return 1;
}


// evaluate a 1D DER rod chain using d's scratch stack; returns 1 if handled
int mj_rodChain(const mjModel* m, mjData* d, int f, mjtNum* energy_out,
                mjtNum* frc, mjtNum* qfrc_out,
                mjtNum* Wk_out, mjtNum* Wd_out, mjtNum* ktheta_out,
                mjtNum* state_out) {
  return rodChain(m, d, d, f, energy_out, frc, qfrc_out, Wk_out, Wd_out, state_out, NULL,
                  ktheta_out);
}


// bending energy of a single rod hinge: k |kb|^2 (straight) or smoothed k (|kb| - kb0)^2 (curved)
static mjtNum rodHingeEnergy(const mjtNum kb[3], mjtNum k, mjtNum kb0) {
  if (kb0 == 0) {
    return k * mju_dot3(kb, kb);
  }
  mjtNum e2 = mjROD_SMOOTH * mjROD_SMOOTH;
  mjtNum gam = mju_sqrt(1 + e2);
  mjtNum c = mju_norm3(kb) / kb0;
  mjtNum rho = mju_sqrt(c*c + e2);
  mjtNum diff = (rho - gam) * kb0;
  return k * diff * diff;
}


// bending and dihedral torsion energy of a rod hinge pair in om space
static mjtNum rodPairEnergy(const mjtNum om[4], mjtNum w0, mjtNum w1, const mjtNum prm[4]) {
  mjtNum r0a = prm[0], r0b = prm[1], tc = prm[2], ts = prm[3];
  mjtNum kt = mju_sqrt(tc*tc + ts*ts);
  if (w0 <= 0 && w1 <= 0 && kt <= 0) {
    return 0;
  }

  mjtNum e2 = mjROD_SMOOTH * mjROD_SMOOTH;
  mjtNum gam = mju_sqrt(1 + e2);
  mjtNum energy = 0;

  mjtNum ra2 = om[0]*om[0] + om[1]*om[1];
  mjtNum rhoa = 0;
  if (r0a > 0) {
    mjtNum ca = mju_sqrt(ra2) / r0a;
    rhoa = mju_sqrt(ca*ca + e2);
    mjtNum diff = (rhoa - gam) * r0a;
    energy += w0 * diff * diff;
  } else {
    energy += w0 * ra2;
  }

  mjtNum rb2 = om[2]*om[2] + om[3]*om[3];
  mjtNum rhob = 0;
  if (r0b > 0) {
    mjtNum cb = mju_sqrt(rb2) / r0b;
    rhob = mju_sqrt(cb*cb + e2);
    mjtNum diff = (rhob - gam) * r0b;
    energy += w1 * diff * diff;
  } else {
    energy += w1 * rb2;
  }

  if (kt > 0) {
    mjtNum alpa = r0a > 0 ? gam / (rhoa * r0a) : 0;
    mjtNum alpb = r0b > 0 ? gam / (rhob * r0b) : 0;
    mjtNum nta[2] = {alpa * om[0], alpa * om[1]};
    mjtNum ntb[2] = {alpb * om[2], alpb * om[3]};
    mjtNum rna[2] = {(tc*nta[0] - ts*nta[1]) / kt, (ts*nta[0] + tc*nta[1]) / kt};
    mjtNum dx = rna[0] - ntb[0];
    mjtNum dy = rna[1] - ntb[1];
    energy += kt * (dx*dx + dy*dy);
  }
  return energy;
}


// effective rest curvature kb0 of a non-DER single rod hinge (including plastic offset if active)
mjtNum mj_rodSingleKb0(const mjModel* m, const mjData* d, int f, const mjtNum* hinge,
                       int has_twist) {
  mjtNum kb0 = hinge[6];
  if (m->flex_plasticadr[f] >= 0 && (m->flex_plasticmode[f] & 1) && d->plastic && !has_twist) {
    int v1 = (int)hinge[1];
    kb0 = mju_max(0, kb0 + d->plastic[m->flex_plasticadr[f] + v1]);
  }
  return kb0;
}


// effective rest parameters prm[4] of a non-DER rod hinge pair (including plastic offsets)
void mj_rodPairPrm(const mjModel* m, const mjData* d, int f, int h, const mjtNum* hinge,
                   int has_twist, mjtNum prm[4]) {
  prm[0] = hinge[6];
  prm[1] = hinge[7];
  prm[2] = hinge[8];
  prm[3] = hinge[9];
  if (m->flex_plasticadr[f] >= 0 && (m->flex_plasticmode[f] & 1) && d->plastic && !has_twist) {
    const mjtNum* bp = d->plastic + m->flex_plasticadr[f];
    int v1 = (int)hinge[1];
    int v2 = (int)hinge[2];
    prm[0] = mju_max(0, prm[0] + bp[v1]);
    prm[1] = mju_max(0, prm[1] + bp[v2]);
    if (h < m->flex_edgenum[f]) {
      mjtNum dphi_p = bp[m->flex_vertnum[f] + h];
      if (dphi_p != 0) {
        mjtNum cp = mju_cos(dphi_p), sp = mju_sin(dphi_p);
        mjtNum tc = prm[2], ts = prm[3];
        prm[2] = tc*cp - ts*sp;
        prm[3] = ts*cp + tc*sp;
      }
    }
  }
}


// advance plastic bending and twist state of a 1D flex rod via return mapping
void mj_rodPlasticReturn(const mjModel* m, mjData* d, int f, const mjtNum* qvel) {
  int bendingadr = m->flex_bendingadr[f];
  if (m->flex_dim[f] != 1 || m->flex_plasticadr[f] < 0 || !(m->flex_plasticmode[f] & 1) ||
      bendingadr < 0 || !d->plastic) {
    return;
  }
  const mjtNum* b = m->flex_bending + bendingadr;
  int nhinge = (int)b[0];
  if (nhinge <= 0) {
    return;
  }

  mjtNum yield_bend = mju_max(0, m->flex_yield[2*f + 1]);
  int vertnum = m->flex_vertnum[f];
  int va = m->flex_vertadr[f];

  mj_markStack(d);
  mjtNum* xpos = mjSTACKALLOC(d, 3*vertnum, mjtNum);
  mj_flexGather(m, d, f, xpos, qvel);
  mju_addScl(xpos, d->flexvert_xpos + 3*va, xpos, m->opt.timestep, 3*vertnum);

  // open DER rod chain: combined bending + torsion von Mises radial return mapping
  if (mj_rodHasTwist(m, f)) {
    mjtNum box_size[2];
    mjtNum c1, c2, ct;
    if (mj_rodBoxSize(m, f, box_size)) {
      mjtNum a = box_size[0], bh = box_size[1];
      if (bh <= mjMINVAL) {
        mj_freeStack(d);
        return;
      }
      c1 = bh;
      c2 = a;
      mjtNum arg = 0.5 * mjPI * a / bh;
      mjtNum ex = mju_exp(-arg);
      mjtNum sech = 2 * ex / (1 + ex*ex);
      ct = 2 * bh * (1 - (8 / (mjPI * mjPI)) * sech);
    } else {
      c1 = c2 = ct = m->flex_radius[f];
    }
    if (c1 <= mjMINVAL) {
      mj_freeStack(d);
      return;
    }

    int nedge = nhinge + 1;
    int nvert_chain = nhinge + 2;
    int* v_chain = mjSTACKALLOC(d, nvert_chain, int);
    for (int h = 0; h < nhinge; h++) {
      v_chain[h] = (int)b[1 + mjROD_HINGE_SIZE*h + 0];
    }
    v_chain[nhinge]     = (int)b[1 + mjROD_HINGE_SIZE*(nhinge - 1) + 1];
    v_chain[nhinge + 1] = (int)b[1 + mjROD_HINGE_SIZE*(nhinge - 1) + 2];

    mjtNum* t_next = mjSTACKALLOC(d, 3*nedge, mjtNum);
    mjtNum* u_next = mjSTACKALLOC(d, 3*nedge, mjtNum);
    mjtNum* v_next = mjSTACKALLOC(d, 3*nedge, mjtNum);
    mjtNum* l_next = mjSTACKALLOC(d, nedge, mjtNum);
    mjtNum* theta_next = mjSTACKALLOC(d, nedge, mjtNum);

    int root_clamped = rodRootClamped(m, f, b);
    int tail_clamped = rodTailClamped(m, f, b);
    int b0 = m->flex_vertbodyid[va + v_chain[0]];
    int bT = m->flex_vertbodyid[va + v_chain[nhinge + 1]];

    int ok = 1;
    for (int e = 0; e < nedge; e++) {
      mju_sub3(t_next + 3*e, xpos + 3*v_chain[e+1], xpos + 3*v_chain[e]);
      l_next[e] = mju_normalize3(t_next + 3*e);
      if (l_next[e] < mjMINVAL) {
        ok = 0;
        break;
      }
      const mjtNum* state_e = rodEdgeState(m, d, f, e);
      if (!state_e || !rodParallelTransport(state_e, t_next + 3*e, state_e + 3,
                                            u_next + 3*e, v_next + 3*e)) {
        ok = 0;
        break;
      }
      int jnt = rodEdgeTwistJnt(b, nhinge, root_clamped, e);
      if (jnt >= 0) {
        theta_next[e] = d->qpos[m->jnt_qposadr[jnt]] - m->qpos0[m->jnt_qposadr[jnt]];
      } else if ((e == 0 && root_clamped) || (e == nhinge && tail_clamped)) {
        int bw = m->body_weldid[e ? bT : b0];
        mjtNum omega[3] = {0, 0, 0};
        for (int i = m->body_dofadr[bw] + m->body_dofnum[bw] - 1;
             i >= 0; i = m->dof_parentid[i]) {
          mji_addToScl3(omega, d->cdof + 6*i, qvel[i]);
        }
        theta_next[e] = m->opt.timestep * mju_dot3(omega, state_e);
      } else {
        theta_next[e] = 0;
      }
    }
    if (!ok) {
      mj_freeStack(d);
      return;
    }

    // reference curvatures om0 when any hinge has curved qpos0 reference
    mjtNum* om0 = mjSTACKALLOC(d, 2*nhinge, mjtNum);
    mju_zero(om0, 2*nhinge);
    int any_kb0 = 0;
    for (int h = 0; h < nhinge; h++) {
      if (b[1 + mjROD_HINGE_SIZE*h + 6] > 0) {
        any_kb0 = 1;
        break;
      }
    }
    if (any_kb0) {
      mjtNum* xpos0 = mjSTACKALLOC(d, 3*nvert_chain, mjtNum);
      mjtNum frame_loc[9], u_loc[3], v_loc[3];
      if (!rodChainRefFrame(m, f, b, v_chain, nhinge, 1, 1, xpos0,
                            frame_loc, u_loc, v_loc, NULL, NULL, om0)) {
        mj_freeStack(d);
        return;
      }
    }

    const mjtNum* psi_state = d->plastic + m->flex_plasticadr[f] + 6*nedge;
    mjtNum* bend_plastic = d->plastic + m->flex_plasticadr[f] + 6*nedge + nhinge;
    mjtNum inv_sqrt3 = 1 / mju_sqrt(3);

    for (int h = 0; h < nhinge; h++) {
      mjtNum kb_h[3];
      if (!mj_rodHinge(xpos + 3*v_chain[h], xpos + 3*v_chain[h+1], xpos + 3*v_chain[h+2],
                       kb_h, NULL)) {
        continue;
      }
      mjtNum u_trans[3], v_trans[3];
      if (!rodParallelTransport(t_next + 3*h, t_next + 3*(h+1), u_next + 3*h, u_trans, v_trans)) {
        continue;
      }
      mjtNum dpsi_h = mju_atan2(mju_dot3(u_next + 3*(h+1), v_trans),
                                mju_dot3(u_next + 3*(h+1), u_trans));
      dpsi_h -= 2*mjPI * mju_round((dpsi_h - psi_state[h]) / (2*mjPI));

      mjtNum w1_sum = 0, w2_sum = 0;
      for (int side = 0; side < 2; side++) {
        int e = h + side;
        mjtNum om_e0 = mju_dot3(kb_h, u_next + 3*e);
        mjtNum om_e1 = mju_dot3(kb_h, v_next + 3*e);
        mjtNum ce = mju_cos(theta_next[e]), se = mju_sin(theta_next[e]);
        w1_sum += ce*om_e0 + se*om_e1;
        w2_sum += -se*om_e0 + ce*om_e1;
      }
      mjtNum* bp = bend_plastic + 3*h;
      mjtNum dw1 = 0.5*w1_sum - (om0[2*h + 0] + bp[0]);
      mjtNum dw2 = 0.5*w2_sum - (om0[2*h + 1] + bp[1]);
      mjtNum kt = b[1 + mjROD_HINGE_SIZE*h + 8];
      mjtNum dtheta = (kt > 0) ? ((theta_next[h+1] - theta_next[h] + dpsi_h) - bp[2]) : 0;

      mjtNum lbar = 0.5 * (l_next[h] + l_next[h+1]);
      mjtNum e1 = c1 * dw1 / lbar;
      mjtNum e2 = c2 * dw2 / lbar;
      mjtNum et = (kt > 0) ? (ct * dtheta / lbar) * inv_sqrt3 : 0;
      mjtNum eps_eq = mju_sqrt(e1*e1 + e2*e2 + et*et);
      if (eps_eq > yield_bend) {
        mjtNum scale = 1 - yield_bend / eps_eq;
        bp[0] += scale * dw1;
        bp[1] += scale * dw2;
        if (kt > 0) {
          bp[2] += scale * dtheta;
        }
      }
    }
    mj_freeStack(d);
    return;
  }

  // non-DER 1D rod: single-hinge curvature magnitude and hinge-pair curvature/dihedral torsion
  mjtNum r = m->flex_radius[f];
  if (r <= mjMINVAL) {
    mj_freeStack(d);
    return;
  }
  mjtNum* bp = d->plastic + m->flex_plasticadr[f];
  int edgenum = m->flex_edgenum[f];
  mjtNum sqrt3 = mju_sqrt(3);

  for (int h = 0; h < nhinge; h++) {
    const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
    int v[4] = {(int)hinge[0], (int)hinge[1], (int)hinge[2], (int)hinge[3]};
    if (mj_rodHingeVert(hinge) == 3) {
      mjtNum kb[3];
      if (!mj_rodHinge(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], kb, NULL)) {
        continue;
      }
      mjtNum lbar = 0.5 * (mju_dist3(xpos + 3*v[1], xpos + 3*v[0]) +
                           mju_dist3(xpos + 3*v[2], xpos + 3*v[1]));
      if (lbar <= mjMINVAL) {
        continue;
      }
      mjtNum kb_mag = mju_norm3(kb);
      mjtNum kb0_eff = mju_max(0, hinge[6] + bp[v[1]]);
      mjtNum dkb = kb_mag - kb0_eff;
      mjtNum dkb_y = yield_bend * lbar / r;
      if (dkb > dkb_y) {
        bp[v[1]] = (kb_mag - dkb_y) - hinge[6];
      } else if (dkb < -dkb_y) {
        bp[v[1]] = mju_max(0, kb_mag + dkb_y) - hinge[6];
      }
    } else {
      mjtNum om[4];
      if (!mj_rodPair(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], xpos + 3*v[3], om, NULL)) {
        continue;
      }
      mjtNum l0 = mju_dist3(xpos + 3*v[1], xpos + 3*v[0]);
      mjtNum l1 = mju_dist3(xpos + 3*v[2], xpos + 3*v[1]);
      mjtNum l2 = mju_dist3(xpos + 3*v[3], xpos + 3*v[2]);
      mjtNum ra = mju_sqrt(om[0]*om[0] + om[1]*om[1]);
      mjtNum rb = mju_sqrt(om[2]*om[2] + om[3]*om[3]);

      mjtNum lbar_a = 0.5 * (l0 + l1);
      if (lbar_a > mjMINVAL) {
        mjtNum r0a_eff = mju_max(0, hinge[6] + bp[v[1]]);
        mjtNum dkb_a = ra - r0a_eff;
        mjtNum dkb_ya = yield_bend * lbar_a / r;
        if (dkb_a > dkb_ya) {
          bp[v[1]] = (ra - dkb_ya) - hinge[6];
        } else if (dkb_a < -dkb_ya) {
          bp[v[1]] = mju_max(0, ra + dkb_ya) - hinge[6];
        }
      }
      mjtNum lbar_b = 0.5 * (l1 + l2);
      if (lbar_b > mjMINVAL) {
        mjtNum r0b_eff = mju_max(0, hinge[7] + bp[v[2]]);
        mjtNum dkb_b = rb - r0b_eff;
        mjtNum dkb_yb = yield_bend * lbar_b / r;
        if (dkb_b > dkb_yb) {
          bp[v[2]] = (rb - dkb_yb) - hinge[7];
        } else if (dkb_b < -dkb_yb) {
          bp[v[2]] = mju_max(0, rb + dkb_yb) - hinge[7];
        }
      }
      mjtNum tc = hinge[8], ts = hinge[9];
      mjtNum kt = mju_sqrt(tc*tc + ts*ts);
      if (kt > mjMINVAL && l1 > mjMINVAL && ra > mjMINVAL && rb > mjMINVAL && h < edgenum) {
        mjtNum dphi = mju_atan2(om[0]*om[3] - om[1]*om[2], om[0]*om[2] + om[1]*om[3]);
        mjtNum dphi0_eff = mju_atan2(ts, tc) + bp[vertnum + h];
        mjtNum ddphi = mj_wrapAngle(dphi - dphi0_eff);
        mjtNum ddphi_y = yield_bend * l1 * sqrt3 / r;
        if (ddphi > ddphi_y) {
          bp[vertnum + h] = mj_wrapAngle(bp[vertnum + h] + ddphi - ddphi_y);
        } else if (ddphi < -ddphi_y) {
          bp[vertnum + h] = mj_wrapAngle(bp[vertnum + h] + ddphi + ddphi_y);
        }
      }
    }
  }
  mj_freeStack(d);
}


// potential energy (bending and twist) of a 1D flex rod
mjtNum mj_rodEnergy(const mjModel* m, mjData* d, int f) {
  int bendingadr = m->flex_bendingadr[f];
  if (bendingadr < 0) {
    return 0;
  }

  mjtNum energy = 0;
  if (mj_rodChain(m, d, f, &energy, NULL, NULL, NULL, NULL, NULL, NULL)) {
    return energy;
  }

  const mjtNum* b = m->flex_bending + bendingadr;
  int nhinge = (int)b[0];
  int has_twist = mj_rodHasTwist(m, f);
  const mjtNum* xpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
  for (int h=0; h < nhinge; h++) {
    const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
    int v[4] = {(int)hinge[0], (int)hinge[1], (int)hinge[2], (int)hinge[3]};
    if (mj_rodHingeVert(hinge) == 3) {
      mjtNum kb[3];
      if (!mj_rodHinge(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], kb, NULL)) {
        continue;
      }
      energy += rodHingeEnergy(kb, hinge[4], mj_rodSingleKb0(m, d, f, hinge, has_twist));
    } else {
      mjtNum om[4], prm[4];
      if (!mj_rodPair(xpos + 3*v[0], xpos + 3*v[1], xpos + 3*v[2], xpos + 3*v[3], om, NULL)) {
        continue;
      }
      mj_rodPairPrm(m, d, f, h, hinge, has_twist, prm);
      energy += rodPairEnergy(om, hinge[4], hinge[5], prm);
    }
  }
  return energy;
}


// return 1 if 1D flex f is an open DER rod chain with per-edge twist DOFs or box section, 0 else
int mj_rodHasTwist(const mjModel* m, int f) {
  if (m->flex_dim[f] != 1 || m->flex_interp[f] || m->flex_elemnum[f] <= 0 ||
      m->flex_bendingadr[f] < 0) {
    return 0;
  }
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  if (nhinge <= 0) {
    return 0;
  }
  const mjtNum* hinge0 = b + 1;
  const mjtNum* last_hinge = b + 1 + mjROD_HINGE_SIZE*(nhinge - 1);
  for (int h = 0; h < nhinge; h++) {
    const mjtNum* hinge = b + 1 + mjROD_HINGE_SIZE*h;
    if (hinge[3] >= 0) {
      return 0;
    }
    if (h > 0) {
      const mjtNum* prev = b + 1 + mjROD_HINGE_SIZE*(h - 1);
      if ((int)hinge[0] != (int)prev[1] || (int)hinge[1] != (int)prev[2]) {
        return 0;
      }
    }
  }
  if ((int)last_hinge[1] == (int)hinge0[0] || (int)last_hinge[2] == (int)hinge0[0]) {
    return 0;
  }
  return (hinge0[7] >= 0 || last_hinge[7] >= 0 || hinge0[9] != 0) ? 1 : 0;
}


// cross-section half-sizes (a >= b) of a 1D DER rod with a box section (size may be NULL);
// returns 1 if box, 0 else
int mj_rodBoxSize(const mjModel* m, int f, mjtNum size[2]) {
  if (m->flex_dim[f] != 1 || m->flex_bendingadr[f] < 0) {
    return 0;
  }
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  if (nhinge <= 0) {
    return 0;
  }
  const mjtNum* hinge = b + 1;
  if (hinge[3] >= 0 || hinge[4] <= 0 || hinge[9] == 0) {
    return 0;
  }
  mjtNum b_half = mju_abs(hinge[9]);
  mjtNum a_half = b_half * mju_sqrt(mju_max(1, 1 + hinge[5] / hinge[4]));
  if (size) {
    size[0] = a_half;
    size[1] = b_half;
  }
  return 1;
}


// per-element 3x3 rotation matrices [m1, m2, t] and half-sizes (a >= b) of a 1D box-section rod;
// returns 1 if handled, 0 otherwise
int mj_rodBoxEdge(const mjModel* m, const mjData* d, int f, mjtNum* elem_mat, mjtNum size[2]) {
  if (!mj_rodBoxSize(m, f, size)) {
    return 0;
  }
  if (!elem_mat) {
    return 1;
  }
  return rodChain(m, d, NULL, f, NULL, NULL, NULL, NULL, NULL, NULL, elem_mat, NULL);
}


// reference frame (t, u) of the first edge of 1D rod f: rotated with the current pose of its
// first vertex body if use_current_b0 (the clamped root), else at qpos0
static int rodRootDirector(const mjModel* m, const mjData* d, int f, int use_current_b0,
                           mjtNum t_out[3], mjtNum u_out[3]) {
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int va = m->flex_vertadr[f];
  int b0 = m->flex_vertbodyid[va + (int)b[1 + 0]];
  mjtNum p0_b0[3], q0_b0[4], R0_0[9];
  rodBodyPose0(m, b0, p0_b0, q0_b0);
  mji_quat2Mat(R0_0, q0_b0);

  mjtNum x0[3], x1[3], qk[4];
  rodVertPos0(m, va + (int)b[1 + 0], x0, qk);
  rodVertPos0(m, va + (int)b[1 + 1], x1, qk);

  mjtNum e0_ref[3], frame_loc[9] = {0};
  mju_sub3(e0_ref, x1, x0);
  mju_mulMatTVec3(frame_loc, R0_0, e0_ref);
  if (mju_normalize3(frame_loc) < mjMINVAL) {
    return 0;
  }
  mju_makeFrame(frame_loc);
  mjtNum psi0 = (b[1 + 9] < 0) ? 0.5*mjPI : 0;
  mjtNum c0 = mju_cos(psi0), s0 = mju_sin(psi0);
  mjtNum u_loc[3];
  for (int c = 0; c < 3; c++) {
    u_loc[c] = c0*frame_loc[3 + c] + s0*frame_loc[6 + c];
  }
  const mjtNum* R_base = use_current_b0 ? (d->xmat + 9*b0) : R0_0;
  mju_mulMatVec3(t_out, R_base, frame_loc);
  mju_mulMatVec3(u_out, R_base, u_loc);
  return 1;
}


// flex-local vertex k (0 <= k <= nhinge + 1) of the 1D rod chain with bending data b
static inline int rodChainVert(const mjtNum* b, int nhinge, int k) {
  if (k < nhinge) {
    return (int)b[1 + mjROD_HINGE_SIZE*k + 0];
  }
  return (int)b[1 + mjROD_HINGE_SIZE*(nhinge - 1) + 1 + (k - nhinge)];
}


// reference frame (t, u) of the clamped last edge of 1D rod f, rotated with the current pose of
// its body: the qpos0 reference frame propagated along the qpos0 chain, as in rodChain
static int rodTailDirector(const mjModel* m, const mjData* d, int f,
                           mjtNum t_out[3], mjtNum u_out[3]) {
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  int va = m->flex_vertadr[f];
  mjtNum t_cur[3], u_cur[3], v_cur[3], x1[3], qk[4];
  if (!rodRootDirector(m, d, f, 0, t_cur, u_cur)) {
    return 0;
  }
  rodVertPos0(m, va + rodChainVert(b, nhinge, 1), x1, qk);
  for (int k = 1; k <= nhinge; k++) {
    mjtNum x2[3], t_next[3], u_next[3];
    rodVertPos0(m, va + rodChainVert(b, nhinge, k + 1), x2, qk);
    mju_sub3(t_next, x2, x1);
    if (mju_normalize3(t_next) < mjMINVAL ||
        !rodParallelTransport(t_cur, t_next, u_cur, u_next, v_cur)) {
      return 0;
    }
    mju_copy3(t_cur, t_next);
    mju_copy3(u_cur, u_next);
    mju_copy3(x1, x2);
  }
  int bT = m->flex_vertbodyid[va + rodChainVert(b, nhinge, nhinge + 1)];
  mjtNum pT[3], qT[4], R0_T[9], R_rel[9];
  rodBodyPose0(m, bT, pT, qT);
  mju_quat2Mat(R0_T, qT);
  mji_mulMatMatT3(R_rel, d->xmat + 9*bT, R0_T);
  mju_mulMatVec3(t_out, R_rel, t_cur);
  mju_mulMatVec3(u_out, R_rel, u_cur);
  return 1;
}


// current tangent t and reference director (u, v) of chain edge c of 1D rod f, by the rule of
// rodChain: walk back to the nearest edge whose director does not depend on its predecessor (the
// clamped root, an edge with a transportable state, or edge 0), then transport spatially to c;
// O(1) when edge c has a state. Returns 0 if an edge is degenerate
static int rodEdgeDirector(const mjModel* m, const mjData* d, int f, int c,
                           mjtNum t_out[3], mjtNum u_out[3], mjtNum v_out[3]) {
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  const mjtNum* xpos = d->flexvert_xpos + 3*m->flex_vertadr[f];
  int root_clamped = rodRootClamped(m, f, b);
  int tail_clamped = rodTailClamped(m, f, b);

  int k = c;
  for (; k >= 0; k--) {
    mju_sub3(t_out, xpos + 3*rodChainVert(b, nhinge, k + 1), xpos + 3*rodChainVert(b, nhinge, k));
    if (mju_normalize3(t_out) < mjMINVAL) {
      return 0;
    }
    if ((k == 0 && root_clamped) || (k == nhinge && tail_clamped)) {
      mjtNum t0[3], u0[3];
      int ok = k ? rodTailDirector(m, d, f, t0, u0) : rodRootDirector(m, d, f, 1, t0, u0);
      if (!ok || !rodParallelTransport(t0, t_out, u0, u_out, v_out)) {
        return 0;
      }
      break;
    }
    const mjtNum* state_k = rodEdgeState(m, d, f, k);
    if (state_k && rodParallelTransport(state_k, t_out, state_k + 3, u_out, v_out)) {
      break;
    }
    if (k == 0) {
      mjtNum t0[3], u0[3];
      if (!rodRootDirector(m, d, f, 0, t0, u0) ||
          !rodParallelTransport(t0, t_out, u0, u_out, v_out)) {
        rodAnyNormal(t_out, u_out, v_out);
      }
      break;
    }
  }
  for (int e = k + 1; e <= c; e++) {
    mjtNum t_e[3], u_e[3];
    mju_sub3(t_e, xpos + 3*rodChainVert(b, nhinge, e + 1), xpos + 3*rodChainVert(b, nhinge, e));
    if (mju_normalize3(t_e) < mjMINVAL) {
      return 0;
    }
    if (!rodParallelTransport(t_out, t_e, u_out, u_e, v_out)) {
      rodAnyNormal(t_e, u_e, v_out);
    }
    mju_copy3(t_out, t_e);
    mju_copy3(u_out, u_e);
  }
  return 1;
}


// center, 3x3 rotation matrix [m1, m2, t], and half-sizes (a, b, L/2) of element e of a 1D
// box-section rod; returns 1 if handled, 0 otherwise
int mj_rodBoxElem(const mjModel* m, const mjData* d, int f, int e,
                  mjtNum pos[3], mjtNum mat[9], mjtNum size[3]) {
  if (!mj_rodBoxSize(m, f, size)) {
    return 0;
  }
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  const mjtNum* last_hinge = b + 1 + mjROD_HINGE_SIZE*(nhinge - 1);
  if ((int)last_hinge[1] == (int)b[1 + 0] || (int)last_hinge[2] == (int)b[1 + 0]) {
    return 0;
  }

  int nedge = nhinge + 1;
  int va = m->flex_vertadr[f];
  const mjtNum* xpos = d->flexvert_xpos + 3*va;
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + 2*e;
  int v0 = edata[0], v1 = edata[1];
  mju_add3(pos, xpos + 3*v0, xpos + 3*v1);
  mju_scl3(pos, pos, 0.5);
  size[2] = mju_dist3(xpos + 3*v0, xpos + 3*v1)/2;

  int c_target = -1;
  mjtNum sgn = 1;
  for (int step = 0; step <= nedge; step++) {
    int k = (step == 0) ? e : (step - 1);
    if (k < 0 || k >= nedge) {
      continue;
    }
    int cv0 = (k < nhinge) ? (int)b[1 + mjROD_HINGE_SIZE*k + 0] : (int)last_hinge[1];
    int cv1 = (k < nhinge) ? (int)b[1 + mjROD_HINGE_SIZE*k + 1] : (int)last_hinge[2];
    if (cv0 == v0 && cv1 == v1) {
      c_target = k;
      sgn = 1;
      break;
    } else if (cv0 == v1 && cv1 == v0) {
      c_target = k;
      sgn = -1;
      break;
    }
  }
  if (c_target < 0) {
    return 0;
  }

  int root_clamped = rodRootClamped(m, f, b);
  mjtNum t_curr[3], u_curr[3], v_curr[3];
  if (!rodEdgeDirector(m, d, f, c_target, t_curr, u_curr, v_curr)) {
    return 0;
  }

  int jnt = rodEdgeTwistJnt(b, nhinge, root_clamped, c_target);
  mjtNum theta_c = (jnt >= 0) ? (d->qpos[m->jnt_qposadr[jnt]] - m->qpos0[m->jnt_qposadr[jnt]]) : 0;
  mjtNum ce = mju_cos(theta_c), se = mju_sin(theta_c);
  for (int r = 0; r < 3; r++) {
    mat[3*r + 0] = ce*u_curr[r] + se*v_curr[r];
    mat[3*r + 1] = sgn*(-se*u_curr[r] + ce*v_curr[r]);
    mat[3*r + 2] = sgn*t_curr[r];
  }
  return 1;
}


// twist hinge joint ID of element e of a 1D rod (-1 if none), and optional orientation sign (+-1)
int mj_rodEdgeTwistJnt(const mjModel* m, int f, int e, int* sgn_out) {
  if (sgn_out) {
    *sgn_out = 1;
  }
  if (m->flex_dim[f] != 1 || m->flex_bendingadr[f] < 0 || e < 0 || e >= m->flex_elemnum[f]) {
    return -1;
  }
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  if (nhinge <= 0 || b[1 + 3] >= 0) {
    return -1;
  }
  const mjtNum* last_hinge = b + 1 + mjROD_HINGE_SIZE*(nhinge - 1);
  int nedge = nhinge + 1;
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + 2*e;
  int v0 = edata[0], v1 = edata[1];
  int c_target = -1;
  for (int step = 0; step <= nedge; step++) {
    int k = (step == 0) ? e : (step - 1);
    if (k < 0 || k >= nedge) {
      continue;
    }
    int cv0 = (k < nhinge) ? (int)b[1 + mjROD_HINGE_SIZE*k + 0] : (int)last_hinge[1];
    int cv1 = (k < nhinge) ? (int)b[1 + mjROD_HINGE_SIZE*k + 1] : (int)last_hinge[2];
    if (cv0 == v0 && cv1 == v1) {
      c_target = k;
      if (sgn_out) {
        *sgn_out = 1;
      }
      break;
    } else if (cv0 == v1 && cv1 == v0) {
      c_target = k;
      if (sgn_out) {
        *sgn_out = -1;
      }
      break;
    }
  }
  if (c_target < 0) {
    return -1;
  }
  int jnt = rodEdgeTwistJnt(b, nhinge, rodRootClamped(m, f, b), c_target);
  return (jnt >= 0 && jnt < m->njnt) ? jnt : -1;
}


// element of 1D flex f incident to its flex-local vertex v, -1 if none: for a DER rod chain the
// element of the chain edge leaving v (the last edge for the far end vertex), found through the
// chain order in flex_bending; the vertex and element orders of flexcomp grids make this O(1)
int mj_rodVertElem(const mjModel* m, int f, int v) {
  int elemnum = m->flex_elemnum[f];
  const int* elem = m->flex_elem + m->flex_elemdataadr[f];
  if (m->flex_dim[f] != 1 || v < 0) {
    return -1;
  }
  if (m->flex_bendingadr[f] >= 0) {
    const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
    int nhinge = (int)b[0];
    if (nhinge > 0 && b[1 + 3] < 0) {
      int nvert = nhinge + 2, k = -1;
      if (v < nvert && rodChainVert(b, nhinge, v) == v) {
        k = v;
      } else {
        for (int j = 0; j < nvert; j++) {
          if (rodChainVert(b, nhinge, j) == v) {
            k = j;
            break;
          }
        }
      }
      if (k >= 0) {
        int c = mjMIN(k, nhinge);
        int c0 = rodChainVert(b, nhinge, c), c1 = rodChainVert(b, nhinge, c + 1);
        for (int step = 0; step <= elemnum; step++) {
          int e = (step == 0) ? c : (step - 1);
          if (e >= elemnum) {
            continue;
          }
          const int* ed = elem + 2*e;
          if ((ed[0] == c0 && ed[1] == c1) || (ed[0] == c1 && ed[1] == c0)) {
            return e;
          }
        }
      }
    }
  }
  for (int e = 0; e < elemnum; e++) {
    if (elem[2*e] == v || elem[2*e + 1] == v) {
      return e;
    }
  }
  return -1;
}


// add rotational lever-arm Jacobian terms (axial twist roll, and the pitch/yaw vertex couple of the
// cross-section) for a 1D DER rod on side (0 or 1) of a contact
void mj_rodContactJac(const mjModel* m, const mjData* d, const mjContact* con, int side,
                      int NV, const int* chain, mjtNum* jacdifp, mjtNum* jacdifr) {
  int f = con->flex[side];
  if (f < 0 || !mj_rodHasTwist(m, f)) {
    return;
  }
  int elem = con->elem[side] >= 0 ? con->elem[side] : mj_rodVertElem(m, f, con->vert[side]);
  if (elem < 0) {
    return;
  }
  int v_other = (con->flex[1-side] == f ? con->vert[1-side] : -1);
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + 2*elem;
  if (edata[0] == v_other || edata[1] == v_other) {
    return;
  }

  int va = m->flex_vertadr[f];
  const mjtNum* x0 = d->flexvert_xpos + 3*(va + edata[0]);
  const mjtNum* x1 = d->flexvert_xpos + 3*(va + edata[1]);
  mjtNum t[3];
  mju_sub3(t, x1, x0);
  mjtNum le = mju_normalize3(t);
  if (le < mjMINVAL) {
    return;
  }

  mjtNum w0, w1;
  mjtNum dvec[3], r_perp[3];
  if (con->vert[side] >= 0) {
    w1 = (con->vert[side] == edata[1]) ? 1 : 0;
    w0 = 1 - w1;
    const mjtNum* x_vert = w1 ? x1 : x0;
    mju_sub3(dvec, con->pos, x_vert);
    if (con->geom[1-side] >= 0 && m->geom_type[con->geom[1-side]] == mjGEOM_PLANE) {
      mjtNum nsign = side ? 1 : -1;
      mju_addToScl3(dvec, con->frame, nsign * con->dist/2);
    }
  } else {
    mjtNum ap[3], p_axis[3];
    mju_sub3(ap, con->pos, x0);
    w1 = mju_clip(mju_dot3(ap, t) / le, 0, 1);
    w0 = 1 - w1;
    for (int c = 0; c < 3; c++) {
      p_axis[c] = w0*x0[c] + w1*x1[c];
    }
    mju_sub3(dvec, con->pos, p_axis);
  }
  mjtNum a = mju_dot3(dvec, t);
  mju_addScl3(r_perp, dvec, t, -a);

  mjtNum sgn = side ? 1 : -1;
  mjtNum t_cross_r[3];
  mji_cross(t_cross_r, t, r_perp);

  // 1. axial twist roll about edge tangent t from explicit twist DOF
  int sgn_chain = 1;
  int jnt_e = mj_rodEdgeTwistJnt(m, f, elem, &sgn_chain);
  if (jnt_e >= 0) {
    int dof_e = m->jnt_dofadr[jnt_e];
    int col_e = -1;
    if (!chain) {
      col_e = dof_e;
    } else {
      for (int c = 0; c < NV; c++) {
        if (chain[c] == dof_e) {
          col_e = c;
          break;
        }
      }
    }
    if (col_e >= 0) {
      mjtNum scl = sgn * sgn_chain;
      if (jacdifp) {
        jacdifp[0*NV + col_e] += scl * t_cross_r[0];
        jacdifp[1*NV + col_e] += scl * t_cross_r[1];
        jacdifp[2*NV + col_e] += scl * t_cross_r[2];
      }
      if (jacdifr) {
        jacdifr[0*NV + col_e] += scl * t[0];
        jacdifr[1*NV + col_e] += scl * t[1];
        jacdifr[2*NV + col_e] += scl * t[2];
      }
    }
  }

  // 2. pitch/yaw tangent rotation and local reference director parallel-transport sensitivity on
  // (x0, x1): the surface point at dvec = r_perp + a t from the axis moves with the element frame,
  // including (t x tdot) x dvec = -(dvec.tdot) t + a tdot (the axial arm a != 0 on spherical caps)
  int b0 = m->flex_vertbodyid[va + edata[0]];
  int b1 = m->flex_vertbodyid[va + edata[1]];
  if (b0 == b1) {
    return;
  }

  mjtNum g_psi[3] = {0, 0, 0};
  const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
  int nhinge = (int)b[0];
  const mjtNum* last_hinge = b + 1 + mjROD_HINGE_SIZE*(nhinge - 1);
  int nedge = nhinge + 1;
  int c_target = -1;
  for (int step = 0; step <= nedge; step++) {
    int k = (step == 0) ? elem : (step - 1);
    if (k < 0 || k >= nedge) {
      continue;
    }
    int cv0 = (k < nhinge) ? (int)b[1 + mjROD_HINGE_SIZE*k + 0] : (int)last_hinge[1];
    int cv1 = (k < nhinge) ? (int)b[1 + mjROD_HINGE_SIZE*k + 1] : (int)last_hinge[2];
    if ((cv0 == edata[0] && cv1 == edata[1]) || (cv0 == edata[1] && cv1 == edata[0])) {
      c_target = k;
      break;
    }
  }
  if (c_target >= 0) {
    // directors without a state are frozen at the current tangent (see rodChain): no sensitivity
    const mjtNum* t_s = rodEdgeState(m, d, f, c_target);
    if (t_s) {
      mjtNum t_chain[3] = {sgn_chain * t[0], sgn_chain * t[1], sgn_chain * t[2]};
      mjtNum cross_st[3];
      mji_cross(cross_st, t_s, t_chain);
      mjtNum denom = le * (1 + mju_dot3(t_s, t_chain));
      if (denom >= mjMINVAL) {
        mju_scl3(g_psi, cross_st, -1 / denom);
      }
    }
  }

  for (int k = 0; k < 2; k++) {
    mjtNum esgn = k ? 1 : -1;
    // mj_jacSum weighted the endpoint bodies by (w0, w1): vertex contacts lie on an endpoint of
    // their incident element (mj_rodVertElem), element contacts use the same barycentric weights
    mjtNum wk = k ? w1 : w0;
    int bk = k ? b1 : b0;
    const mjtNum* xk = k ? x1 : x0;
    mjtNum offset[3], arm_k[3];
    mju_sub3(offset, xk, d->subtree_com + 3*m->body_rootid[bk]);
    mju_sub3(arm_k, con->pos, xk);

    int bw = m->body_weldid[bk];
    int da = m->body_dofadr[bw] + m->body_dofnum[bw] - 1;
    int ci = NV - 1;
    while (da >= 0) {
      if (chain) {
        while (ci >= 0 && chain[ci] > da) {
          ci--;
        }
        if (ci < 0 || chain[ci] != da) {
          da = m->dof_parentid[da];
          continue;
        }
      } else {
        ci = da;
      }

      const mjtNum* cdof = d->cdof + 6*da;
      mjtNum tmp[3], jv[3];
      mji_cross(tmp, cdof, offset);
      mju_add3(jv, cdof + 3, tmp);
      mjtNum dpsi = sgn * esgn * mju_dot3(g_psi, jv);

      if (jacdifp) {
        // remove individual-vertex body rotation around xk added by mj_jacSum at con->pos
        if (wk != 0 && (cdof[0] != 0 || cdof[1] != 0 || cdof[2] != 0)) {
          mjtNum rot_arm[3];
          mji_cross(rot_arm, cdof, arm_k);
          jacdifp[0*NV + ci] -= sgn * wk * rot_arm[0];
          jacdifp[1*NV + ci] -= sgn * wk * rot_arm[1];
          jacdifp[2*NV + ci] -= sgn * wk * rot_arm[2];
        }
        mjtNum coeff_t = -sgn * esgn * (mju_dot3(dvec, jv) / le);
        mjtNum coeff_j = sgn * esgn * (a / le);
        jacdifp[0*NV + ci] += coeff_t * t[0] + coeff_j * jv[0] + dpsi * t_cross_r[0];
        jacdifp[1*NV + ci] += coeff_t * t[1] + coeff_j * jv[1] + dpsi * t_cross_r[1];
        jacdifp[2*NV + ci] += coeff_t * t[2] + coeff_j * jv[2] + dpsi * t_cross_r[2];
      }
      if (jacdifr) {
        if (wk != 0) {
          jacdifr[0*NV + ci] -= sgn * wk * cdof[0];
          jacdifr[1*NV + ci] -= sgn * wk * cdof[1];
          jacdifr[2*NV + ci] -= sgn * wk * cdof[2];
        }
        mjtNum t_cross_jv[3];
        mji_cross(t_cross_jv, t, jv);
        mjtNum scl = sgn * esgn / le;
        jacdifr[0*NV + ci] += scl * t_cross_jv[0] + dpsi * t[0];
        jacdifr[1*NV + ci] += scl * t_cross_jv[1] + dpsi * t[1];
        jacdifr[2*NV + ci] += scl * t_cross_jv[2] + dpsi * t[2];
      }

      da = m->dof_parentid[da];
    }
  }
}


// size of the state of a 1D rod in d->plastic: for DER chains, 6*nedge director frames followed
// by nhinge unwrapped reference twists (plus 3*nhinge plastic offsets if plastic); for non-DER
// rods, vertnum + edgenum if plastic; or 0 if none
int mj_rodStateSize(const mjModel* m, int f) {
  if (m->flex_dim[f] != 1 || m->flex_plasticadr[f] < 0 || m->flex_bendingadr[f] < 0) {
    return 0;
  }
  if (mj_rodHasTwist(m, f)) {
    int nhinge = (int)m->flex_bending[m->flex_bendingadr[f]];
    int size = 6 * (nhinge + 1) + nhinge;
    if (m->flex_plasticmode[f] & 1) {
      size += 3 * nhinge;
    }
    return size;
  }
  if (m->flex_plasticmode[f] & 1) {
    return m->flex_vertnum[f] + m->flex_edgenum[f];
  }
  return 0;
}


//-------------------------- Stable Neo-Hookean tetrahedra -----------------------------------------

// noniterative symmetric eigensystem: an isolated cubic root, followed by a 2x2 solve
// selecting the isolated root avoids an ill-conditioned cross product at a repeated pair
// see Eberly, A Robust Eigensolver for 3x3 Symmetric Matrices, section 5
static void snhEigen3(mjtNum value[3], mjtNum Q[9], const mjtNum A[9]) {
  mjtNum scale = 0, D[9];
  for (int i=0; i < 9; i++) {
    scale = mju_max(scale, mju_abs(A[i]));
  }
  mju_zero(Q, 9);
  Q[0] = Q[4] = Q[8] = 1;
  if (!scale) {
    mju_zero3(value);
    return;
  }
  for (int i=0; i < 9; i++) {
    D[i] = A[i]/scale;
  }
  if (!D[1] && !D[2] && !D[5]) {
    for (int i=0; i < 3; i++) {
      value[i] = A[4*i];
    }
    return;
  }

  // shift by trace mean to reduce the cubic to depressed form: det(B - lambda I) = 0
  mjtNum mean = (D[0]+D[4]+D[8])/3;
  mjtNum B[9];
  mju_copy(B, D, 9);
  for (int i=0; i < 3; i++) {
    B[4*i] -= mean;
  }
  mjtNum bscale = 0;
  for (int i=0; i < 9; i++) {
    bscale = mju_max(bscale, mju_abs(B[i]));
  }
  for (int i=0; i < 9; i++) {
    B[i] /= bscale;
  }
  mjtNum p = mju_sqrt((B[0]*B[0]+B[4]*B[4]+B[8]*B[8]
                       +2*(B[1]*B[1]+B[2]*B[2]+B[5]*B[5]))/6);
  for (int i=0; i < 9; i++) {
    B[i] /= p;
  }
  mjtNum determinant = B[0]*(B[4]*B[8]-B[5]*B[5])
                       - B[1]*(B[1]*B[8]-B[2]*B[5])
                       + B[2]*(B[1]*B[5]-B[2]*B[4]);
  mjtNum r = determinant/2;

  // solve depressed cubic via trigonometric formula; choose isolated root (extreme eigenvalue)
  mjtNum root = 2*mju_cos(mju_acos(mju_min(1, mju_abs(r)))/3);
  if (r < 0) {
    root = -root;
  }
  for (int i=0; i < 3; i++) {
    B[4*i] -= root;
  }

  // rows of (B - root*I) are perpendicular to the isolated eigenvector;
  // the longest row cross product gives the most numerically stable eigenvector
  mjtNum cross[3][3], norm[3];
  mju_cross(cross[0], B, B+3);
  mju_cross(cross[1], B, B+6);
  mju_cross(cross[2], B+3, B+6);
  int best = 0;
  for (int i=0; i < 3; i++) {
    norm[i] = mju_dot3(cross[i], cross[i]);
    if (norm[i] > norm[best]) {
      best = i;
    }
  }
  mjtNum q[3], u[3], v[3];
  mju_scl3(q, cross[best], 1/mju_sqrt(norm[best]));

  // construct an orthonormal basis {u, v} for the complementary 2D plane
  if (mju_abs(q[0]) > mju_abs(q[1])) {
    mjtNum inv = 1/mju_sqrt(q[0]*q[0]+q[2]*q[2]);
    u[0] = -q[2]*inv;
    u[1] = 0;
    u[2] = q[0]*inv;
  } else {
    mjtNum inv = 1/mju_sqrt(q[1]*q[1]+q[2]*q[2]);
    u[0] = 0;
    u[1] = q[2]*inv;
    u[2] = -q[1]*inv;
  }
  mju_cross(v, q, u);
  mjtNum Du[3], Dv[3], Dq[3];
  mji_mulMatVec3(Du, D, u);
  mji_mulMatVec3(Dv, D, v);
  mji_mulMatVec3(Dq, D, q);

  // diagonalize the remaining 2x2 symmetric system via a 2D Jacobi rotation
  mjtNum a = mju_dot3(u, Du), b = mju_dot3(u, Dv), c = mju_dot3(v, Dv);
  mjtNum cosine = 1, sine = 0, t = 0;
  if (b) {
    mjtNum delta = (c-a)/2;
    mjtNum wscale = mju_max(mju_abs(delta), mju_abs(b));
    mjtNum x = delta/wscale, y = b/wscale;
    t = (x >= 0 ? y : -y)/(mju_abs(x)+mju_sqrt(x*x+y*y));
    cosine = 1/mju_sqrt(1+t*t);
    sine = t*cosine;
  }
  value[0] = mju_dot3(q, Dq)*scale;
  value[1] = (a-t*b)*scale;
  value[2] = (c+t*b)*scale;
  for (int i=0; i < 3; i++) {
    Q[3*i] = q[i];
    Q[3*i+1] = cosine*u[i]-sine*v[i];
    Q[3*i+2] = sine*u[i]+cosine*v[i];
  }
}


// signed SVD F = U diag(sigma) V', with proper U,V even at collapse or inversion
static void snhSVD(mjtNum U[9], mjtNum sigma[3], mjtNum V[9], const mjtNum F[9]) {
  mjtNum scale = 0;
  for (int i=0; i < 9; i++) {
    scale = mju_max(scale, mju_abs(F[i]));
  }

  // one-sided Jacobi rotations on F diagonalize F'F without squaring condition number
  mjtNum A[9];
  for (int i=0; i < 9; i++) {
    A[i] = scale ? F[i]/scale : 0;
  }
  mju_zero(V, 9);
  V[0] = V[4] = V[8] = 1;
#ifdef mjUSESINGLE
  const mjtNum reltol = 2e-6f;
#else
  const mjtNum reltol = 4e-15;
#endif
  for (int sweep=0; sweep < 24; sweep++) {
    int converged = 1;
    for (int p=0; p < 2; p++) {
      for (int q=p+1; q < 3; q++) {
        mjtNum pp = 0, qq = 0, pq = 0;
        for (int r=0; r < 3; r++) {
          pp += A[3*r+p]*A[3*r+p];
          qq += A[3*r+q]*A[3*r+q];
          pq += A[3*r+p]*A[3*r+q];
        }
        if (mju_abs(pq) <= reltol*mju_sqrt(pp)*mju_sqrt(qq)) {
          continue;
        }
        converged = 0;
        mjtNum delta = (qq-pp)/2;
        mjtNum t = (delta >= 0 ? pq : -pq)/(mju_abs(delta)+mju_sqrt(delta*delta+pq*pq));
        mjtNum c = 1/mju_sqrt(1+t*t), s = t*c;
        for (int r=0; r < 3; r++) {
          mjtNum x = A[3*r+p], y = A[3*r+q];
          A[3*r+p] = c*x-s*y;
          A[3*r+q] = s*x+c*y;
          x = V[3*r+p];
          y = V[3*r+q];
          V[3*r+p] = c*x-s*y;
          V[3*r+q] = s*x+c*y;
        }
      }
    }
    if (converged) {
      break;
    }
  }
  for (int i=0; i < 3; i++) {
    sigma[i] = A[i]*A[i]+A[3+i]*A[3+i]+A[6+i]*A[6+i];
  }

  // sort singular values in descending order
  for (int i=0; i < 2; i++) {
    for (int j=i+1; j < 3; j++) {
      if (sigma[j] > sigma[i]) {
        mjtNum tmp = sigma[i];
        sigma[i] = sigma[j];
        sigma[j] = tmp;
        for (int r=0; r < 3; r++) {
          tmp = A[3*r+i];
          A[3*r+i] = A[3*r+j];
          A[3*r+j] = tmp;
          tmp = V[3*r+i];
          V[3*r+i] = V[3*r+j];
          V[3*r+j] = tmp;
        }
      }
    }
  }

  // ensure V is a proper rotation (det(V) = +1); flip third column if reflected
  mjtNum cross[3], a[3] = {V[0], V[3], V[6]}, b[3] = {V[1], V[4], V[7]};
  mju_cross(cross, a, b);
  if (cross[0]*V[2]+cross[1]*V[5]+cross[2]*V[8] < 0) {
    for (int r=0; r < 3; r++) {
      V[3*r+2] = -V[3*r+2];
      A[3*r+2] = -A[3*r+2];
    }
  }

  // normalize columns of A to construct left singular vectors U
  mjtNum u[3][3];
  for (int i=0; i < 3; i++) {
    for (int x=0; x < 3; x++) {
      u[i][x] = A[3*x+i];
    }
  }
  sigma[0] = mju_norm3(u[0]);
  if (!sigma[0]) {
    mju_zero(U, 9);
    U[0] = U[4] = U[8] = 1;
    mju_zero3(sigma);
    return;
  }
  mju_scl3(u[0], u[0], 1/sigma[0]);
  mju_addToScl3(u[1], u[0], -mju_dot3(u[0], u[1]));
  mjtNum norm = mju_norm3(u[1]);
#ifdef mjUSESINGLE
  const mjtNum tol = 1e-6f;
#else
  const mjtNum tol = 1e-12;
#endif
  if (norm > tol*sigma[0]) {
    mju_scl3(u[1], u[1], 1/norm);
  } else {
    // rank one: choose any orthonormal completion of the nonzero column
    int axis = 0;
    for (int x=1; x < 3; x++) {
      if (mju_abs(u[0][x]) < mju_abs(u[0][axis])) {
        axis = x;
      }
    }
    for (int x=0; x < 3; x++) {
      u[1][x] = (x == axis)-u[0][axis]*u[0][x];
    }
    mju_scl3(u[1], u[1], 1/mju_norm3(u[1]));
  }
  mju_cross(u[2], u[0], u[1]);
  sigma[1] = sigma[2] = 0;
  for (int x=0; x < 3; x++) {
    sigma[1] += u[1][x]*A[3*x+1];
    sigma[2] += u[2][x]*A[3*x+2];
    for (int i=0; i < 3; i++) {
      U[3*x+i] = u[i][x];
    }
  }
  mju_scl3(sigma, sigma, scale);
}


// conservative Cholesky check: uncertain pivots fall back to eigendecomposition
static int snhPositive3(const mjtNum A[9]) {
  mjtNum scale = 0;
  for (int i=0; i < 9; i++) {
    scale = mju_max(scale, mju_abs(A[i]));
  }
#ifdef mjUSESINGLE
  mjtNum tol = 1e-5f*scale;
#else
  mjtNum tol = 1e-12*scale;
#endif
  if (A[0] <= tol) {
    return 0;
  }
  mjtNum pivot = A[4]-A[1]*(A[1]/A[0]);
  if (pivot <= tol) {
    return 0;
  }
  mjtNum cross = A[5]-A[1]*(A[2]/A[0]);
  return A[8]-A[2]*(A[2]/A[0])-cross*(cross/pivot) > tol;
}


// add twice the Hessian of gamma*P(s) to the edge metric; its gradient is evaluated
// by mj_snhCubic, shared with the force calculation
static void snhCubicMetric(mjtNum metric[36], const mjtNum s[6], mjtNum gamma) {
  mjtNum a = s[0], b = s[2], c = s[4];
  mjtNum d = (s[0]+s[2]-s[1])/2;
  mjtNum e = (s[0]+s[4]-s[5])/2;
  mjtNum f = (s[2]+s[4]-s[3])/2;

  // columns of the constant map s -> (a,b,c,d,e,f)
  static const mjtNum basis[6][6] = {
    {1, 0, 0, .5, .5, 0}, {0, 0, 0, -.5, 0, 0},
    {0, 1, 0, .5, 0, .5}, {0, 0, 0, 0, 0, -.5},
    {0, 0, 1, 0, .5, .5}, {0, 0, 0, 0, -.5, 0}
  };
  for (int j=0; j < 6; j++) {
    const mjtNum* h = basis[j];
    mjtNum dc[6] = {
      h[1]*c+b*h[2]-2*f*h[5], h[0]*c+a*h[2]-2*e*h[4],
      h[0]*b+a*h[1]-2*d*h[3], h[4]*f+e*h[5]-h[2]*d-c*h[3],
      h[3]*f+d*h[5]-h[1]*e-b*h[4], h[3]*e+d*h[4]-h[0]*f-a*h[5]
    };
    mjtNum dg[6] = {dc[0]+dc[3]+dc[4], -dc[3], dc[1]+dc[3]+dc[5],
                    -dc[5], dc[2]+dc[4]+dc[5], -dc[4]};
    for (int i=0; i <= j; i++) {
      mjtNum value = 2*gamma*dg[i];
      metric[6*i+j] += value;
      if (i != j) metric[6*j+i] += value;
    }
  }
}


// project d2E/dF2, not the vertex Hessian: PSD projection and pullback do not commute
// the signed SVD supplies the principal stretches and frame; contract the edge
// energy's derivatives into one 3x3 stretch block and six scalar off-diagonal modes
// (Smith et al., Stable Neo-Hookean Flesh Simulation, Sec. 4)
static void snhProject(mjSnhHessian* hessian, const mjtNum k[24], mjtNum edgevec[6][3],
                       const mjtNum elongation[6], const mjtNum* vert0, const int vert[4],
                       const mjtNum size[3]) {
  // recover reference shape gradients dN/dX from normalized rest coordinates
  mjtNum rest[3][3], gradient[3][3];
  for (int v=0; v < 3; v++) {
    for (int x=0; x < 3; x++) {
      rest[v][x] = 2*size[x]*(vert0[3*vert[v+1]+x]-vert0[3*vert[0]+x]);
    }
  }
  mju_cross(gradient[0], rest[1], rest[2]);
  mju_cross(gradient[1], rest[2], rest[0]);
  mju_cross(gradient[2], rest[0], rest[1]);
  for (int v=0; v < 3; v++) {
    mju_scl3(gradient[v], gradient[v], k[23]);
  }

  // compute deformation gradient F = sum_e x_e * dN_e' and its signed SVD: F = U * diag(sigma) * V'
  mjtNum F[9], sigma[3], V[9];
  for (int x=0; x < 3; x++) {
    for (int y=0; y < 3; y++) {
      F[3*x+y] = -edgevec[0][x]*gradient[0][y]+edgevec[2][x]*gradient[1][y]
                -edgevec[4][x]*gradient[2][y];
    }
  }
  snhSVD(hessian->rotation, sigma, V, F);
  mju_zero3(hessian->gradient[0]);
  for (int v=1; v < 4; v++) {
    mji_mulMatTVec3(hessian->gradient[v], V, gradient[v-1]);
    mju_subFrom3(hessian->gradient[0], hessian->gradient[v]);
  }

  // compute 1D edge tension (2*dU/ds) and metric (2*d2U/ds2) for quadratic and cubic energy
  mjtNum metric[36], tension[6];
  mj_stretchElasticity(metric, tension, k, elongation, 6);
  mj_snhCubic(tension, elongation, k[21]);
  snhCubicMetric(metric, elongation, k[21]);

  // reference edges r_e in the principal frame; a variation D in that frame
  // changes s_e by 2*(diag(sigma)*r_e)'*D*r_e; its second variation is 2*|D*r_e|^2
  mjtNum vertex[4][3] = {{0}}, reference[6][3], square[3][6], product[3][6], geo[3];
  for (int v=1; v < 4; v++) {
    mji_mulMatTVec3(vertex[v], V, rest[v-1]);
  }
  for (int e=0; e < 6; e++) {
    const int* endpoints = mj_stretchEdges[1][e];
    mju_sub3(reference[e], vertex[endpoints[0]], vertex[endpoints[1]]);
    for (int i=0; i < 3; i++) {
      square[i][e] = reference[e][i]*reference[e][i];
    }
  }
  for (int i=0; i < 3; i++) {
    mj_stretchTension(product[i], metric, square[i], 6);
    geo[i] = mju_dot(tension, square[i], 6);
  }

  // assemble 3x3 stretch block coupling diagonal variations of F, adding volume penalty
  mjtNum J = sigma[0]*sigma[1]*sigma[2];
  mjtNum volume_stiffness = 2*k[22], pressure = volume_stiffness*(J-1);
  mjtNum cof[3] = {sigma[1]*sigma[2], sigma[0]*sigma[2], sigma[0]*sigma[1]};
  mjtNum A[9];
  for (int i=0; i < 3; i++) {
    for (int j=i; j < 3; j++) {
      mjtNum value = 2*sigma[i]*sigma[j]*mju_dot(square[i], product[j], 6)
                     + volume_stiffness*cof[i]*cof[j]
                     + (i == j ? geo[i] : pressure*sigma[3-i-j]);
      A[3*i+j] = A[3*j+i] = value;
    }
  }

  // project 3x3 stretch block to positive semi-definite (PSD) by clamping negative eigenvalues
  if (snhPositive3(A)) {
    mju_copy(hessian->stretch, A, 9);
  } else {
    mjtNum value[3], Q[9];
    snhEigen3(value, Q, A);
    mju_zero(hessian->stretch, 9);
    for (int e=0; e < 3; e++) {
      mjtNum weight = mju_max(0, value[e]);
      for (int i=0; i < 3; i++) {
        for (int j=0; j < 3; j++) {
          hessian->stretch[3*i+j] += weight*Q[3*i+e]*Q[3*j+e];
        }
      }
    }
  }

  // compute and clamp symmetric (shear) and skew (flip) off-diagonal modes to non-negative
  int mode = 0;
  for (int i=0; i < 3; i++) {
    for (int j=i+1; j < 3; j++) {
      mjtNum direction[6], response[6];
      for (int e=0; e < 6; e++) {
        direction[e] = reference[e][i]*reference[e][j];
      }
      mj_stretchTension(response, metric, direction, 6);
      mjtNum material = mju_dot(direction, response, 6);
      mjtNum geometric = (geo[i]+geo[j])/2;
      mjtNum sum = sigma[i]+sigma[j], diff = sigma[i]-sigma[j];
      mjtNum cross = pressure*sigma[3-i-j];
      hessian->symmetric[mode] = mju_max(0, sum*sum*material+geometric-cross);
      hessian->skew[mode] = mju_max(0, diff*diff*material+geometric+cross);
      mode++;
    }
  }
}


// contract in the SVD frame, then rotate the 3x3 block back to Cartesian coordinates
static void snhProjectedBlock(mjtNum block[9], const mjSnhHessian* hessian, int i, int j) {
  const mjtNum* a = hessian->gradient[i];
  const mjtNum* b = hessian->gradient[j];
  mjtNum local[9], tmp[9];
  for (int r=0; r < 3; r++) {
    for (int c=0; c < 3; c++) {
      local[3*r+c] = hessian->stretch[3*r+c]*a[r]*b[c];
    }
  }
  int mode = 0;
  for (int r=0; r < 3; r++) {
    for (int c=r+1; c < 3; c++) {
      mjtNum sum = (hessian->symmetric[mode]+hessian->skew[mode])/2;
      mjtNum diff = (hessian->symmetric[mode]-hessian->skew[mode])/2;
      mode++;
      local[4*r] += sum*a[c]*b[c];
      local[4*c] += sum*a[r]*b[r];
      local[3*r+c] += diff*a[c]*b[r];
      local[3*c+r] += diff*a[r]*b[c];
    }
  }
  mji_mulMatMat3(tmp, hessian->rotation, local);
  mji_mulMatMatT3(block, tmp, hessian->rotation);
}


// cubic Gram determinant P(s) = a*b*c + 2*d*e*f - a*f*f - b*e*e - c*d*d,
// where D(s) = [[a,d,e], [d,b,f], [e,f,c]] is the Gram difference at vertex 0.
// add its gradient to the same edge tension used for the quadratic energy
void mj_snhCubic(mjtNum tension[6], const mjtNum s[6], mjtNum gamma) {
  mjtNum a = s[0], b = s[2], c = s[4];
  mjtNum d = (s[0] + s[2] - s[1])/2;
  mjtNum e = (s[0] + s[4] - s[5])/2;
  mjtNum f = (s[2] + s[4] - s[3])/2;
  mjtNum cof[6] = {b*c-f*f, a*c-e*e, a*b-d*d, e*f-c*d, d*f-b*e, d*e-a*f};
  mjtNum g[6] = {cof[0]+cof[3]+cof[4], -cof[3], cof[1]+cof[3]+cof[5],
                 -cof[5], cof[2]+cof[4]+cof[5], -cof[4]};
  mju_addToScl(tension, g, 2*gamma, 6);
}


//-------------------------- uniform spatial hash --------------------------------------------------

// hash integer 3D cell coordinate to power-of-two bucket index
static inline int spatialHashBucket(int64_t cx, int64_t cy, int64_t cz, int mask) {
  uint64_t h = ((uint64_t)cx * 73856093ULL) ^
               ((uint64_t)cy * 19349663ULL) ^
               ((uint64_t)cz * 83492791ULL);
  h ^= h >> 32;
  h *= 0x9e3779b97f4a7c15ULL;
  h ^= h >> 29;
  return (int)(h & (uint64_t)mask);
}


// map coordinate to integer cell index; return 0 on out-of-range or non-finite input
static inline int spatialCellCoord(double x, double origin, double inv_cell, int64_t* out) {
  double s = (x - origin) * inv_cell;
  if (!(s >= -1e15 && s <= 1e15)) {
    return 0;
  }
  *out = (int64_t)floor(s);
  return 1;
}


// build uniform spatial hash on mjData's arena stack (caller owns mj_markStack / mj_freeStack)
void mj_spatialHashBuild(mjData* d, mjSpatialHash* hash, const mjtNum* pos,
                         int npoint, mjtNum cell_size) {
  memset(hash, 0, sizeof(*hash));
  if (npoint <= 0 || !(cell_size > 0)) {
    return;
  }

  // inflate cell_size slightly so pairs at exact distance <= cell_size always lie within +-1 cell
  double h = (double)cell_size * (1.0 + 1e-4);
  if (!(h > (double)mjMINVAL)) {
    h = (double)mjMINVAL;
  }

  // power-of-two bucket count >= 2 * npoint (min 64)
  int nbuckets = 64;
  while (nbuckets < 2 * npoint && nbuckets < (1 << 24)) {
    nbuckets <<= 1;
  }

  hash->npoint = npoint;
  hash->nbuckets = nbuckets;
  hash->mask = nbuckets - 1;
  hash->cell_size = cell_size;
  hash->inv_cell = 1.0 / h;
  for (int i = 0; i < npoint; i++) {
    double x = (double)pos[3*i+0];
    double y = (double)pos[3*i+1];
    double z = (double)pos[3*i+2];
    if (isfinite(x) && isfinite(y) && isfinite(z)) {
      hash->origin[0] = x;
      hash->origin[1] = y;
      hash->origin[2] = z;
      break;
    }
  }

  hash->cell_start = mjSTACKALLOC(d, nbuckets + 1, int);
  hash->order = mjSTACKALLOC(d, npoint, int);
  hash->sorted_coord = mjSTACKALLOC(d, 3 * npoint, int64_t);
  hash->sorted_pos = mjSTACKALLOC(d, 3 * npoint, mjtNum);

  mj_markStack(d);
  int64_t* cell_coord = mjSTACKALLOC(d, 3 * npoint, int64_t);
  int* cursor = mjSTACKALLOC(d, nbuckets, int);
  int* bucket = mjSTACKALLOC(d, npoint, int);
  mju_zeroInt(cursor, nbuckets);

  // pass 1: compute integer cell coords and bucket histograms
  for (int i = 0; i < npoint; i++) {
    int64_t cx, cy, cz;
    if (spatialCellCoord((double)pos[3*i+0], hash->origin[0], hash->inv_cell, &cx) &&
        spatialCellCoord((double)pos[3*i+1], hash->origin[1], hash->inv_cell, &cy) &&
        spatialCellCoord((double)pos[3*i+2], hash->origin[2], hash->inv_cell, &cz)) {
      cell_coord[3*i+0] = cx;
      cell_coord[3*i+1] = cy;
      cell_coord[3*i+2] = cz;
      int b = spatialHashBucket(cx, cy, cz, hash->mask);
      bucket[i] = b;
      cursor[b]++;
    } else {
      bucket[i] = -1;
    }
  }

  // exclusive prefix sum into cell_start[0..nbuckets] and running write cursor
  int sum = 0;
  for (int b = 0; b < nbuckets; b++) {
    hash->cell_start[b] = sum;
    int cnt = cursor[b];
    cursor[b] = sum;
    sum += cnt;
  }
  hash->cell_start[nbuckets] = sum;

  // pass 2: scatter point indices, coords, and positions into bucket-contiguous arrays
  for (int i = 0; i < npoint; i++) {
    int b = bucket[i];
    if (b >= 0) {
      int dst = cursor[b]++;
      hash->order[dst] = i;
      hash->sorted_coord[3*dst+0] = cell_coord[3*i+0];
      hash->sorted_coord[3*dst+1] = cell_coord[3*i+1];
      hash->sorted_coord[3*dst+2] = cell_coord[3*i+2];
      hash->sorted_pos[3*dst+0] = pos[3*i+0];
      hash->sorted_pos[3*dst+1] = pos[3*i+1];
      hash->sorted_pos[3*dst+2] = pos[3*i+2];
    }
  }
  mj_freeStack(d);
}


// visit every unordered pair (i < j) in hash with Euclidean distance <= radius (<= hash->cell_size)
void mj_spatialHashPairs(const mjSpatialHash* hash, mjtNum radius,
                         mjfSpatialPair cb, void* ctx) {
  if (hash->npoint < 2 || !(radius >= 0)) {
    return;
  }

  // 13 strictly forward neighbor cell offsets (same cell handled separately with k2 > k1)
  static const int kFwdOffset[13][3] = {
    { 0,  0,  1},
    { 0,  1, -1}, { 0,  1,  0}, { 0,  1,  1},
    { 1, -1, -1}, { 1, -1,  0}, { 1, -1,  1},
    { 1,  0, -1}, { 1,  0,  0}, { 1,  0,  1},
    { 1,  1, -1}, { 1,  1,  0}, { 1,  1,  1},
  };

  const int* cell_start = hash->cell_start;
  const int* order = hash->order;
  const int64_t* scoord = hash->sorted_coord;
  const mjtNum* spos = hash->sorted_pos;
  const int mask = hash->mask;
  const int nbuckets = hash->nbuckets;
  const mjtNum r2 = radius * radius;

  // iterate non-empty buckets in contiguous order for L1 cache locality
  for (int b = 0; b < nbuckets; b++) {
    int start = cell_start[b];
    int end = cell_start[b + 1];
    if (start == end) {
      continue;
    }

    for (int k1 = start; k1 < end; k1++) {
      int i1 = order[k1];
      const int64_t* c1 = scoord + 3 * k1;
      const mjtNum* p1 = spos + 3 * k1;

      // 1. same-cell pairs within bucket b
      for (int k2 = k1 + 1; k2 < end; k2++) {
        const int64_t* c2 = scoord + 3 * k2;
        if (c2[0] != c1[0] || c2[1] != c1[1] || c2[2] != c1[2]) {
          continue;
        }
        const mjtNum* p2 = spos + 3 * k2;
        mjtNum d0 = p2[0] - p1[0], d1 = p2[1] - p1[1], d2 = p2[2] - p1[2];
        mjtNum dist2 = d0*d0 + d1*d1 + d2*d2;
        if (dist2 <= r2) {
          int i2 = order[k2];
          cb(i1 < i2 ? i1 : i2, i1 < i2 ? i2 : i1, dist2, ctx);
        }
      }

      // 2. 13 forward neighbor cells
      for (int o = 0; o < 13; o++) {
        int64_t nx = c1[0] + kFwdOffset[o][0];
        int64_t ny = c1[1] + kFwdOffset[o][1];
        int64_t nz = c1[2] + kFwdOffset[o][2];
        int nb = spatialHashBucket(nx, ny, nz, mask);
        int nstart = cell_start[nb];
        int nend = cell_start[nb + 1];
        for (int k2 = nstart; k2 < nend; k2++) {
          const int64_t* c2 = scoord + 3 * k2;
          if (c2[0] != nx || c2[1] != ny || c2[2] != nz) {
            continue;
          }
          const mjtNum* p2 = spos + 3 * k2;
          mjtNum d0 = p2[0] - p1[0], d1 = p2[1] - p1[1], d2 = p2[2] - p1[2];
          mjtNum dist2 = d0*d0 + d1*d1 + d2*d2;
          if (dist2 <= r2) {
            int i2 = order[k2];
            cb(i1 < i2 ? i1 : i2, i1 < i2 ? i2 : i1, dist2, ctx);
          }
        }
      }
    }
  }
}


// visit every cross-pair (i in query_pos, j in hash) with Euclidean distance <= radius
// (<= hash->cell_size)
void mj_spatialHashQueryPairs(const mjSpatialHash* hash, const mjtNum* query_pos,
                              int nquery, mjtNum radius, mjfSpatialPair cb, void* ctx) {
  if (hash->npoint <= 0 || nquery <= 0 || !(radius >= 0)) {
    return;
  }

  const int* cell_start = hash->cell_start;
  const int* order = hash->order;
  const int64_t* scoord = hash->sorted_coord;
  const mjtNum* spos = hash->sorted_pos;
  const int mask = hash->mask;
  const mjtNum r2 = radius * radius;

  for (int i = 0; i < nquery; i++) {
    mjtNum qx = query_pos[3*i+0], qy = query_pos[3*i+1], qz = query_pos[3*i+2];
    int64_t cx, cy, cz;
    if (!spatialCellCoord((double)qx, hash->origin[0], hash->inv_cell, &cx) ||
        !spatialCellCoord((double)qy, hash->origin[1], hash->inv_cell, &cy) ||
        !spatialCellCoord((double)qz, hash->origin[2], hash->inv_cell, &cz)) {
      continue;
    }

    for (int64_t dx = -1; dx <= 1; dx++) {
      int64_t nx = cx + dx;
      for (int64_t dy = -1; dy <= 1; dy++) {
        int64_t ny = cy + dy;
        for (int64_t dz = -1; dz <= 1; dz++) {
          int64_t nz = cz + dz;
          int b = spatialHashBucket(nx, ny, nz, mask);
          int start = cell_start[b];
          int end = cell_start[b + 1];
          for (int k = start; k < end; k++) {
            const int64_t* jc = scoord + 3 * k;
            if (jc[0] != nx || jc[1] != ny || jc[2] != nz) {
              continue;
            }
            const mjtNum* pj = spos + 3 * k;
            mjtNum d0 = pj[0] - qx, d1 = pj[1] - qy, d2 = pj[2] - qz;
            mjtNum dist2 = d0*d0 + d1*d1 + d2*d2;
            if (dist2 <= r2) {
              cb(i, order[k], dist2, ctx);
            }
          }
        }
      }
    }
  }
}
