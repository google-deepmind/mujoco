// Copyright 2026 DeepMind Technologies Limited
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

#include "engine/engine_metric.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_core_smooth.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_derivative.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_sleep.h"
#include "engine/engine_sph.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_solve.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"



//------------------- implicit effective metric Mtilde = M + h*D + h^2*K ---------------------------
// The flex part is K = (h^2 + h*damping) * (K_bend + K_stretch), the PSD implicit flex stiffness,
// whose h^2 and h*damping parts enter only when the spring and damper forces are enabled;
// the diagonal part holds joint damping and stiffness (h*D + h^2*K per dof, clamped PSD). Built
// once per step on the arena by mj_effBuild (under integrator=discrete), then consumed
// uniformly: the smooth acceleration, the constraint solver and inverse dynamics all see the
// same metric.

// arena allocation with hard failure (mirrors stack overflow semantics)
static void* effAlloc(mjData* d, size_t bytes, size_t align) {
  void* p = mj_arenaAllocByte(d, bytes, align);
  if (!p) {
    mjERROR("arena overflow in implicit effective metric");
  }
  return p;
}
#define EFMALLOC(type, n) (type*) effAlloc(d, sizeof(type)*(size_t)(n), _Alignof(type))

// torsion term of hinge h of 1D DER rod f: scale * (v[dof1] - v[dof0])^2 on the twist dofs of the
// hinge's two edges (-1: clamped edge), scale = (s1 + s2*damping) * 2*kt; returns scale, 0 if none.
// The one definition of the twist chain's off-diagonals for the operator (class 3), the shift and
// effTwistSolve
static mjtNum effTwistHinge(const mjModel* m, int f, int h, mjtNum s1, mjtNum s2,
                            int* dof0, int* dof1) {
  const mjtNum* hinge = m->flex_bending + m->flex_bendingadr[f] + 1 + mjROD_HINGE_SIZE*h;
  mjtNum scale = (s1 + s2*mj_effFlexDamping(m, f)) * 2 * hinge[8];
  *dof0 = mj_rodChainTwistDof(m, f, h);
  *dof1 = mj_rodChainTwistDof(m, f, h + 1);
  if (scale <= 0 || (*dof0 < 0 && *dof1 < 0)) {
    return 0;
  }
  return scale;
}


// yield the next live rank-1 term of the metric; see the declaration for the contract
int mj_effRank1Next(const mjModel* m, const mjData* d, mjEffRank1Iter* it,
                    mjEffRank1* e, int flg_contact) {
  // class 0: one entry per tendon with metric terms
  while (it->cls == 0) {
    if (it->i >= d->nefmT) {
      it->cls = 1;
      it->i = 0;
      break;
    }
    int t = it->i++;
    mjtNum s = d->efm_ts[t];
    int id = d->efm_tid[t];
    int nnz = m->ten_J_rownnz[id];
    if (!s || !nnz) {
      continue;
    }
    e->val = d->ten_J + m->ten_J_rowadr[id];
    e->colind = m->ten_J_colind + m->ten_J_rowadr[id];
    e->nnz = nnz;
    e->scale = s;
    return 1;
  }

  // class 1: one entry per output row of each actuator with metric terms
  while (it->cls == 1) {
    if (it->i >= d->nefmA) {
      it->cls = 2;
      it->i = 0;
      it->k = 0;  // class 2 walks the packed rows by offset
      break;
    }
    int id = d->efm_aid[it->i];
    if (it->k >= m->actuator_outnum[id]) {
      it->i++;
      it->k = 0;
      continue;
    }
    mjtNum s = d->efm_as[it->i];
    int r = m->actuator_outadr[id] + it->k++;
    int nnz = d->moment_rownnz[r];
    if (!s || !nnz) {
      continue;
    }
    e->val = d->actuator_moment + d->moment_rowadr[r];
    e->colind = d->moment_colind + d->moment_rowadr[r];
    e->nnz = nnz;
    e->scale = s;
    return 1;
  }

  // class 2: packed contact rows (e.g. IPC lagged friction). Skipped
  // wholesale when the caller accounts for contact separately
  while (it->cls == 2) {
    if (!flg_contact || it->k >= d->nefmcon) {
      it->cls = 3;
      it->i = 0;
      it->k = 0;
      break;
    }
    int adr = it->k, nnz = d->efm_con_ind[adr];   // packed row: header then entries
    mjtNum s = d->efm_con_val[adr];
    it->k = adr + 2 + nnz;
    if (!s || !nnz) {
      continue;
    }
    e->nnz = nnz;
    e->scale = s;
    e->colind = d->efm_con_ind + adr + 2;
    e->val = d->efm_con_val + adr + 2;
    return 1;
  }

  // class 3: one entry per torsion hinge of 1D DER rods (tridiagonal coupling on per-edge twist
  // DOFs). The metric keeps the diagonal blocks of the rod's Gauss-Newton torsion term
  // 2kt (v; j_psi)(v; j_psi)': the twist-twist block 2kt v v' here (plus the bending stiffness of
  // each twist angle, a per-dof diagonal in efm_diag, see effDiagStiff) and the vertex-vertex
  // block 2kt j_psi' j_psi in the flex stiffness (rodHingeTorsionRow), omitting the cross blocks
  // 2kt v j_psi'. The result stays PSD, keeps every twist chain tridiagonal and in its own trees
  // (exact O(nedge) effTwistSolve), and over-stiffens only the zero-energy mode where the twist
  // angles cancel a change of reference twist (twist/writhe exchange), which is thus damped more
  // under discrete than the exact Hessian would
  if (it->cls == 3) {
    int passive = !(mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER));
    if (!passive || !mj_effCouplings(m)) {
      it->cls = 4;
      it->k = 0;
    } else {
      mjtNum h_dt = m->opt.timestep;
      mjtNum s1 = mjDISABLED(mjDSBL_SPRING) ? 0 : h_dt*h_dt;
      mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h_dt;
      int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
      while (it->i < m->nflex) {
        int f = it->i;
        if (it->k == 0 &&
            (m->flex_rigid[f] || !mj_rodHasTwist(m, f) ||
             (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE))) {
          it->i++;
          continue;
        }
        int nhinge = (int)m->flex_bending[m->flex_bendingadr[f]];
        if (it->k >= nhinge) {
          it->i++;
          it->k = 0;
          continue;
        }
        int h = it->k++, dof0, dof1;
        mjtNum scale = effTwistHinge(m, f, h, s1, s2, &dof0, &dof1);
        if (!scale) {
          continue;
        }
        if (dof0 >= 0 && dof1 >= 0) {
          if (dof0 < dof1) {
            it->colind[0] = dof0;
            it->val[0] = -1;
            it->colind[1] = dof1;
            it->val[1] = 1;
          } else {
            it->colind[0] = dof1;
            it->val[0] = 1;
            it->colind[1] = dof0;
            it->val[1] = -1;
          }
          e->nnz = 2;
        } else if (dof1 >= 0) {
          it->colind[0] = dof1;
          it->val[0] = 1;
          e->nnz = 1;
        } else {
          it->colind[0] = dof0;
          it->val[0] = -1;
          e->nnz = 1;
        }
        e->colind = it->colind;
        e->val = it->val;
        e->scale = scale;
        return 1;
      }
      it->cls = 4;
      it->k = 0;
    }
  }

  // class 4: packed 0D SPH viscosity rows (pure damping, scale = h_dt * coeff)
  while (it->cls == 4) {
    if (it->k >= d->nefmvisc) {
      it->cls = 5;
      return 0;
    }
    int adr = it->k, nnz = d->efm_visc_ind[adr];
    mjtNum c = d->efm_visc_val[adr];
    it->k = adr + 1 + nnz;
    mjtNum s = m->opt.timestep > 0 ? m->opt.timestep * c : 0;
    if (!s || !nnz) {
      continue;
    }
    e->nnz = nnz;
    e->scale = s;
    e->colind = d->efm_visc_ind + adr + 1;
    e->val = d->efm_visc_val + adr + 1;
    return 1;
  }
  return 0;
}


// return 1 if i starts a 3-dof world-translation root body (its 3 dofs share one welded body at
// the root of its kinematic tree)
static int effSimpleTriple(const mjModel* m, int i) {
  if (i < 0 || i + 3 > m->nv) {
    return 0;
  }
  int b = m->body_weldid[m->dof_bodyid[i]];
  return m->body_dofadr[b] == i && m->body_dofnum[b] == 3 &&
         (m->body_simple[b] == 2 || mj_flexBodySimple(m, b));
}


// return 1 if every active flex can be assembled by the simple 3x3 vertex fast path
static int efmAllSimple(const mjModel* m) {
  if (!mjd_flexInterpAssemblable(m)) {
    return 0;
  }
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_interp[f] <= 0 &&
        mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, /*flg_general=*/1) &&
        !mj_flexSimple(m, f)) {
      return 0;
    }
  }
  return 1;
}


// values of d->efm_active: the metric is active, and its stiffness CSR d->efm_K is either the
// simple assembly (3x3 vertex blocks of simple flexes; the other flexes use the matrix-free
// operators) or the general one (every active flex pulled back through its attachment Jacobians,
// so no matrix-free operator applies). mj_effBuild records the choice, so that consumers need not
// rescan the flexes per product, and a CG solve on a copy of a Newton step (the solver fallback)
// still sees the matrix as it was built.
#define EFM_ACTIVE 1
#define EFM_ACTIVE_GENERAL 2

// return 1 if d->efm_K was assembled in general articulated mode
static inline int efmGeneralCSR(const mjData* d) {
  return d->efm_active == EFM_ACTIVE_GENERAL;
}


static int effConKMulAdd(mjData* d, mjtNum* res, const mjtNum* vec, int island);


// rank-1 terms (tendon, actuator, 1D rod twist) and metric contacts: res += sum scale*r'*r*vec
static inline void effMulAddRank1(const mjModel* m, mjData* d, mjtNum* res,
                                  const mjtNum* vec, int flg_contact) {
  mjEffRank1Iter it = {0};
  mjEffRank1 e;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/0)) {
    mjtNum dot = 0;
    for (int j=0; j < e.nnz; j++) {
      dot += e.val[j] * vec[e.colind[j]];
    }
    dot *= e.scale;
    for (int j=0; j < e.nnz; j++) {
      res[e.colind[j]] += dot * e.val[j];
    }
  }

  // contact class: apply the aggregated lower-triangle CSR when smaller than the raw rows,
  // otherwise walk the packed rank-1 rows inline
  if (flg_contact && d->nefmcon) {
    if (effConKMulAdd(d, res, vec, /*island=*/-1)) {
      return;
    }
    const int* restrict ind = d->efm_con_ind;
    const mjtNum* restrict val = d->efm_con_val;
    for (int adr=0; adr < d->nefmcon; ) {
      int nnz = ind[adr];
      mjtNum s = val[adr];
      const int* ci = ind + adr + 2;
      const mjtNum* rv = val + adr + 2;
      adr += 2 + nnz;
      if (!s || !nnz) {
        continue;
      }
      mjtNum dot = 0;
      for (int j=0; j < nnz; j++) {
        dot += rv[j] * vec[ci[j]];
      }
      dot *= s;
      for (int j=0; j < nnz; j++) {
        res[ci[j]] += dot * rv[j];
      }
    }
  }
}


// fill flex_awake[f] = 1 for awake non-rigid flexes; returns 1 if mixed awake/asleep,
// 0 if all non-rigid flexes are awake, or -1 if none are awake
static int effMarkAwakeFlex(const mjModel* m, const mjData* d, mjtByte* flex_awake) {
  int any_awake = 0, any_sleep = 0;
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_rigid[f]) {
      flex_awake[f] = 0;
      continue;
    }
    mjtByte awake = (mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE);
    flex_awake[f] = awake;
    any_awake |= awake;
    any_sleep |= !awake;
  }
  return any_awake ? any_sleep : -1;
}


// matrix-free flex stiffness fallback for flexes not assembled into d->efm_K; when sleep_filter
// is set, skips non-awake flexes using flex_awake if non-NULL (else mj_sleepState)
static void effMulAddMatrixFree(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                                int sleep_filter, const mjtByte* flex_awake) {
  mjtNum h = m->opt.timestep;
  mjtNum s1 = mjDISABLED(mjDSBL_SPRING) ? 0 : h*h;
  mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h;

  // standard and shell-cage flexes
  for (int f=0; f < m->nflex; f++) {
    // skip volumetric interpolated, rigid, and (when masked) sleeping flexes
    if (m->flex_interp[f] > 0 || m->flex_rigid[f] || (flex_awake && !flex_awake[f])) {
      continue;
    }

    // skip 1D flexes without bending stiffness (no elastic matrix-free term)
    if (m->flex_interp[f] == 0 && m->flex_dim[f] == 1 && m->flex_bendingadr[f] < 0) {
      continue;
    }

    // apply bending and stretch operators if not assembled into efm_K (and awake when filtering)
    if ((!d->nefmK || !mj_flexSimple(m, f)) &&
        (!sleep_filter || flex_awake || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE)) {
      mjd_flexBend_mulRange(m, d, res, vec, s1, s2, f, f+1);
      mjd_flexStretch_mulRange(m, d, res, vec, s1, s2, f, f+1);
    }
  }

  // volumetric interpolated flexes (single range call shares flexInterpBounds and stack setup)
  if (!d->nefmK || !mjd_flexInterpAssemblable(m)) {
    mjd_flexInterp_mulRange(m, d, res, vec, -s1, -s2, d->flexelem_krot,
                            0, m->nflex, sleep_filter, flex_awake);
  }
}


// accumulate symmetric lower-triangle row i of fluid drag F (in M's sparsity) into res
static inline void effFluidMulAddRow(const mjModel* m, const mjtNum* fluid, mjtNum* res,
                                     const mjtNum* vec, int i) {
  int start = m->M_rowadr[i];
  int diag = start + m->M_rownnz[i] - 1;
  mjtNum xi = vec[i];
  mjtNum acc = fluid[diag] * xi;
  for (int a=start; a < diag; a++) {
    int c = m->M_colind[a];
    mjtNum F = fluid[a];
    acc += F * vec[c];
    res[c] += F * xi;
  }
  res[i] += acc;
}


static int effCholReserved(const mjData* d);
static int effCholNoMF(const mjData* d);
static int effNoMatrixFree(const mjData* d);


// internal implementation of mj_effMulAdd; flex_sleep is 0 (unfiltered), 1 (filter via flex_awake
// or mj_sleepState), or -1 (all non-rigid flexes asleep, skip matrix-free flexes)
static void effMulAdd(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                      int flg_contact, int flex_sleep, const mjtByte* flex_awake) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int nv = m->nv;
  int nv_awake = d->nv_awake;
  const int* dof_ind = d->dof_awake_ind;

  if (d->efm_diag) {
    const mjtNum* diag = d->efm_diag;
    if (!sleep_filter) {
      for (int i=0; i < nv; i++) {
        res[i] += diag[i] * vec[i];
      }
    } else {
      for (int v=0; v < nv_awake; v++) {
        int i = dof_ind[v];
        res[i] += diag[i] * vec[i];
      }
    }
  }

  // fluid drag blocks: res += F*vec, F symmetric in M's lower-triangle pattern
  if (d->efm_fluid) {
    const mjtNum* fluid = d->efm_fluid;
    if (!sleep_filter) {
      for (int i=0; i < nv; i++) {
        effFluidMulAddRow(m, fluid, res, vec, i);
      }
    } else {
      for (int v=0; v < nv_awake; v++) {
        effFluidMulAddRow(m, fluid, res, vec, dof_ind[v]);
      }
    }
  }

  // rank-1 terms (tendon, actuator, 1D rod twist) and metric contacts
  effMulAddRank1(m, d, res, vec, flg_contact);

  int gen_csr = efmGeneralCSR(d);
  if (d->nefmK && d->nefmdof && !gen_csr) {
    // the stiffness rows come in vertex triples with 3x3 blocks per neighbor (the assembly
    // writes the three dofs of each neighbor in turn), so one column index per block and the
    // three rows share the vector loads
    const int* dofid = d->efm_dofid;
    const int* rowadr = d->efm_K_rowadr;
    const int* rownnz = d->efm_K_rownnz;
    const int* colind = d->efm_K_colind;
    const mjtNum* val = d->efm_K_val;
    int nb = d->nefmdof;
    for (int k=0; k < nb; k++) {
      int i = dofid[k];
      int ra0 = rowadr[i];
      const mjtNum* v0 = val + ra0;
      const mjtNum* v1 = val + rowadr[i+1];
      const mjtNum* v2 = val + rowadr[i+2];
      const int* ci = colind + ra0;
      int nnz = rownnz[i];
      mjtNum r0 = 0, r1 = 0, r2 = 0;
      for (int j=0; j < nnz; j += 3) {
        int c = ci[j];
        mjtNum x0 = vec[c], x1 = vec[c+1], x2 = vec[c+2];
        r0 += v0[j]*x0 + v0[j+1]*x1 + v0[j+2]*x2;
        r1 += v1[j]*x0 + v1[j+1]*x1 + v1[j+2]*x2;
        r2 += v2[j]*x0 + v2[j+1]*x1 + v2[j+2]*x2;
      }
      res[i]   += r0;
      res[i+1] += r1;
      res[i+2] += r2;
    }
  } else if (d->nefmK) {
    if (!sleep_filter) {
      for (int i=0; i < nv; i++) {
        int nnz = d->efm_K_rownnz[i];
        if (!nnz) {
          continue;
        }
        res[i] += mju_dotSparse(d->efm_K_val + d->efm_K_rowadr[i], vec, nnz,
                                d->efm_K_colind + d->efm_K_rowadr[i]);
      }
    } else {
      for (int v=0; v < nv_awake; v++) {
        int i = dof_ind[v];
        int nnz = d->efm_K_rownnz[i];
        if (!nnz) {
          continue;
        }
        res[i] += mju_dotSparse(d->efm_K_val + d->efm_K_rowadr[i], vec, nnz,
                                d->efm_K_colind + d->efm_K_rowadr[i]);
      }
    }
  }

  // Under CG, a standard flex is assembled only when all its attachments have fixed-frame XYZ
  // mappings; under Newton, general articulated flexes are assembled into efm_K too. Dispatch
  // un-assembled flexes individually: another flex's CSR must not suppress their operators.
  if (flex_sleep >= 0 && !gen_csr && !effNoMatrixFree(d)) {
    effMulAddMatrixFree(m, d, res, vec, flex_sleep, flex_awake);
  }
}


// res += B*vec, the stiffness part of the metric. The per-dof diagonal classes are applied
// from efm_diag (scales pre-folded); the stretch (and, when assemblable, bending and interp)
// part from the per-step CSR; terms not in the CSR fall back to the matrix-free operators.
void mj_effMulAdd(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec, int flg_contact) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  effMulAdd(m, d, res, vec, flg_contact, sleep_filter, NULL);
}


//------------------ sparse Cholesky metric preconditioner -----------------------------------------
// When every covered flex is a 1D rod or a 2D flex (effChol12D), the covered block of M + K is
// factored by a reverse-order sparse Cholesky, blocked by vertex (effCholApplies); 3D flexes and
// fallback flex dofs use the qH diagonal preconditioner.
// The ordering is the model's: mj_setConst orders the vertices of the model's efm_K pattern by
// minimum degree (mj_effCholSetConst, into efmC_perm). Under IPC the step's vertex graph is
// analysed eagerly in mj_effBuild (before mj_ipc manages the arena tail); otherwise both the
// symbolic analysis (effCholReserve) and the numeric factorization (effCholFill) run lazily on
// first demand (effCholEnsure), packing the analysis into d->efm_L next to the factor:
//   [status][the analysis (effPackLayout)][nL factor values]
// so the qH diagonal remains the fallback whenever the factor is unusable.

// d->efm_L[0] status/tag values (valid in both float32 and float64):
//   1                   factored 3x3 sparse Cholesky ready (nefmL > EFF_HDR)
//   EFF_CHOL_PENDING    symbolic factor reserved, numeric values pending (nefmL > EFF_HDR)
//   0                   symbolic factor reserved, numeric factorization failed (nefmL > EFF_HDR)
//   EFF_ISLAND_TAG      per-island lists (nefmL > EFF_HDR); A[2] carries MF/NOCHOL bits
//   EFF_CHOL_FAILED     1-word sentinel: lazy effCholReserve failed, matrix-free flex may exist
//   EFF_NOMF_TAG        1-word sentinel: effChol unreserved, no matrix-free flex active
//   EFF_CHOL_FAILED_NOMF  1-word sentinel: lazy reserve failed, no matrix-free flex active
#define EFF_HDR 1
#define EFF_CHOL_PENDING 2
#define EFF_ISLAND_TAG -1
#define EFF_CHOL_FAILED -2
#define EFF_NOMF_TAG -3
#define EFF_CHOL_FAILED_NOMF -4
#define EFF_CHOL_MAXVERT 8192
#define EFF_CHOL_PIVOT ((mjtNum)1e-12)
#define EFF_CHOL_MF_BIT (1 << 30)
#define EFF_ISLAND_NOCHOL_BIT (1 << 29)
#define EFF_TREE_BLK_MAX 36
#define EFF_TREE_BLK_CAP 16384

typedef struct {
  int nb, n, nL;
  const int* dofid;
  int *perm, *L_rownnz, *L_rowadr, *L_colind, *BT_adr, *BT_row, *BT_off;
} mjEffChol;

// stack bytes for n ints (minimum 1)
static size_t effIntBytes(size_t n) {
  return mj_stackBytes(sizeof(int)*(n > 0 ? n : 1), _Alignof(int));
}


// stack bytes for n mjtNums
static size_t effNumBytes(size_t n) {
  return mj_stackBytes(sizeof(mjtNum)*n, _Alignof(mjtNum));
}


// stack bytes for n uint64_t words (minimum 1)
static size_t effBitBytes(size_t n) {
  return mj_stackBytes(sizeof(uint64_t)*(n > 0 ? n : 1), _Alignof(uint64_t));
}


// stack-allocate n ints (minimum 1)
static int* effInts(mjData* d, size_t n) {
  return mjSTACKALLOC(d, n > 0 ? n : 1, int);
}


// stack-allocate n uint64_t words (minimum 1)
static uint64_t* effBits(mjData* d, size_t n) {
  return mjSTACKALLOC(d, n > 0 ? n : 1, uint64_t);
}


// off-diagonal 3x3 blocks of a blocked factor with nL values: row r of vertex p holds 3 values per
// block of the vertex and r - 3*p + 1 in the diagonal block
static int effCholBlocks(int nb, int nL) {
  return (nL - 6*nb) / 9;
}


// the step's analysis, packed into efm_L before the factor values: nL (with EFF_CHOL_MF_BIT
// recording whether any matrix-free flex exists), then perm (nb), L_rownnz, L_rowadr (n),
// L_colind (nL), BT_adr (nb+1), BT_row, BT_off (effCholBlocks).
// Holds no pointer, so mj_copyData carries it with efm_L
static void effPackLayout(int* A, int nb, const int* dofid, mjEffChol* c) {
  int n = 3*nb;
  c->nb = nb;
  c->n = n;
  c->nL = A[0] & ~EFF_CHOL_MF_BIT;
  c->dofid = dofid;
  int* p = A + 1;
  c->perm = p;       p += nb;
  c->L_rownnz = p;   p += n;
  c->L_rowadr = p;   p += n;
  c->L_colind = p;   p += c->nL;
  c->BT_adr = p;     p += nb + 1;
  c->BT_row = p;     p += effCholBlocks(nb, c->nL);
  c->BT_off = p;
}


// number of mjtNum slots holding packed mjEffChol metadata
static size_t effPackNums(int nb, int nL) {
  size_t ints = 2 + 8*(size_t)nb + (size_t)nL + 2*(size_t)effCholBlocks(nb, nL);
  return (sizeof(int)*ints + sizeof(mjtNum) - 1) / sizeof(mjtNum);
}


// unpack the step's mjEffChol metadata from d->efm_L
static void effCholStep(const mjData* d, mjEffChol* c) {
  int nb = d->nefmdof;
  effPackLayout((int*)(d->efm_L + EFF_HDR), nb, d->efm_dofid, c);
}

static int effCholReserved(const mjData* d) {
  int nb = d->nefmdof;
  return nb && d->nefmL > EFF_HDR && d->efm_L[0] >= 0;
}

static int effCholNoMF(const mjData* d) {
  if (!effCholReserved(d)) {
    return 0;
  }
  const int* A = (const int*)(d->efm_L + EFF_HDR);
  return (A[0] & EFF_CHOL_MF_BIT) == 0;
}


// per-island flex/triple lists, packed into efm_L when islands are active, IPC is disabled and no
// sparse factor is reserved (effCholReserve):
//   [EFF_ISLAND_TAG][nisland, nb, nflex, cov_adr, cov_ind, flex_adr, flex_ind]
typedef struct {
  int nisland, nb, nflex;
  int *cov_adr, *cov_ind;    // covered block indices k in [0, nefmdof) per island
  int *flex_adr, *flex_ind;  // matrix-free flex indices f in [0, nflex) per island
} mjEffIsland;

static int effIslandTail(const mjModel* m, const mjData* d, int nb) {
  int nisland = d->nisland;
  int nflex = m->nflex;
  size_t ints = 3 + 2*(size_t)(nisland + 1) + (size_t)nb + (size_t)nflex;
  size_t npack = (sizeof(int)*ints + sizeof(mjtNum) - 1) / sizeof(mjtNum);
  return EFF_HDR + (int)npack;
}


static void effIslandPackLayout(int* A, mjEffIsland* isl) {
  isl->nisland = A[0];
  isl->nb = A[1];
  isl->nflex = A[2] & ~(EFF_CHOL_MF_BIT | EFF_ISLAND_NOCHOL_BIT);
  int* p = A + 3;
  isl->cov_adr = p;   p += isl->nisland + 1;
  isl->cov_ind = p;   p += isl->nb;
  isl->flex_adr = p;  p += isl->nisland + 1;
  isl->flex_ind = p;
}

static int effIslandStep(const mjData* d, mjEffIsland* isl) {
  if (d->nefmL <= EFF_HDR || d->efm_L[0] != EFF_ISLAND_TAG) {
    return 0;
  }
  int* A = (int*)(d->efm_L + EFF_HDR);
  if (A[0] != d->nisland) {
    return 0;
  }
  effIslandPackLayout(A, isl);
  return 1;
}

static int effCholFailed(const mjData* d) {
  if (d->nefmL <= 0) {
    return 0;
  }
  if (d->efm_L[0] == EFF_CHOL_FAILED || d->efm_L[0] == EFF_CHOL_FAILED_NOMF) {
    return 1;
  }
  if (d->nefmL > EFF_HDR && d->efm_L[0] == EFF_ISLAND_TAG) {
    const int* A = (const int*)(d->efm_L + EFF_HDR);
    return (A[2] & EFF_ISLAND_NOCHOL_BIT) != 0;
  }
  return 0;
}

static int effNoMatrixFree(const mjData* d) {
  if (effCholNoMF(d)) {
    return 1;
  }
  if (d->nefmL == EFF_HDR &&
      (d->efm_L[0] == EFF_NOMF_TAG || d->efm_L[0] == EFF_CHOL_FAILED_NOMF)) {
    return 1;
  }
  if (d->nefmL > EFF_HDR && d->efm_L[0] == EFF_ISLAND_TAG) {
    const int* A = (const int*)(d->efm_L + EFF_HDR);
    return (A[2] & EFF_CHOL_MF_BIT) == 0;
  }
  return 0;
}

static mjtNum* effCholStepValues(const mjData* d, const mjEffChol* c) {
  return d->efm_L + EFF_HDR + effPackNums(c->nb, c->nL);
}


//------------------ aggregated metric-contact lower-triangle CSR ---------------------------------
// Sums the symmetric outer products sum scale * r' * r of packed metric contact rows into a single
// lower-triangular + diagonal CSR matrix packed into d->efm_conK:
//   [status][nv, nnz, nR_max, nR_con, ngroup, nbundle, rownnz(nv), rowadr(nv), colind(nnz),
//    grp_adr(ngroup+1), grp_con(2*nbundle)][nnz mjtNum values]
// Holds no pointer, so mj_copyData carries it with efm_conK. The sparsity pattern and contact
// support groups are built by mj_effConKReserveStack; the numeric values are filled lazily
// (effConKEnsure).

#define EFF_CONK_READY   1
#define EFF_CONK_PENDING 2
#define EFF_CONK_HDRINTS 6
#define EFF_HT_INIT      16
#define EFF_HT_MAX       ((size_t)1 << 24)

typedef struct {
  int nv, nnz, nR_max, nR_con, ngroup, nbundle;
  int *rownnz, *rowadr, *colind, *grp_adr, *grp_con;
  mjtNum* val;
} mjEffConK;

// number of mjtNum slots holding packed mjEffConK metadata
static uint64_t effConKPackNums(int nv, int nnz, int ngroup, int nbundle) {
  uint64_t ints = EFF_CONK_HDRINTS + 2*(uint64_t)nv + (uint64_t)nnz +
                  ((uint64_t)ngroup + 1) + 2*(uint64_t)nbundle;
  return (sizeof(int)*ints + sizeof(mjtNum) - 1) / sizeof(mjtNum);
}


// unpack aggregated contact CSR metadata and value pointer from d->efm_conK
static void effConKUnpack(const mjData* d, mjEffConK* ck) {
  int* A = (int*)(d->efm_conK + EFF_HDR);
  ck->nv      = A[0];
  ck->nnz     = A[1];
  ck->nR_max  = A[2];
  ck->nR_con  = A[3];
  ck->ngroup  = A[4];
  ck->nbundle = A[5];
  int* p = A + EFF_CONK_HDRINTS;
  ck->rownnz  = p;  p += ck->nv;
  ck->rowadr  = p;  p += ck->nv;
  ck->colind  = p;  p += ck->nnz;
  ck->grp_adr = p;  p += ck->ngroup + 1;
  ck->grp_con = p;
  ck->val = d->efm_conK + EFF_HDR +
            (size_t)effConKPackNums(ck->nv, ck->nnz, ck->ngroup, ck->nbundle);
}


// return 1 if d->efm_conK holds a reserved contact CSR layout
static int effConKReserved(const mjData* d) {
  return d->nefmconK > 0 && d->efm_conK && d->efm_conK[0] > 0;
}


// advance past one contact bundle (a row plus up to 2 immediately-following tangent rows sharing
// the exact same column indices); writes row count into *nrows_out and returns next adr
static int effConKNextBundle(const int* ind, int nefmcon, int adr, int* nrows_out) {
  int nnz = ind[adr];
  int tag = ind[adr+1];
  const int* col = ind + adr + 2;
  int nrows = 1, next = adr + 2 + nnz;
  if (tag >= 0) {
    while (next < nefmcon && ind[next+1] == ~tag && nrows < 3 &&
           ind[next] == nnz && mju_compare(ind + next + 2, col, nnz)) {
      nrows++;
      next += 2 + nnz;
    }
  } else if (next < nefmcon && ind[next+1] == tag &&
             ind[next] == nnz && mju_compare(ind + next + 2, col, nnz)) {
    nrows++;
    next += 2 + nnz;
  }
  *nrows_out = nrows;
  return next;
}


// FNV-1a hash of a sorted column-index list, with an avalanche finalizer
static uint32_t effConKHash(const int* col, int nnz) {
  uint32_t h = 2166136261u ^ (uint32_t)nnz;
  for (int a=0; a < nnz; a++) {
    h ^= (uint32_t)col[a];
    h *= 16777619u;
  }
  h ^= h >> 15;
  h *= 0x2c1b3c6du;
  h ^= h >> 12;
  return h;
}


// group contacts with identical DOF supports, build the lower-triangular + diagonal CSR pattern
// from the unique groups, and allocate d->efm_conK on the arena (values filled lazily)
static void effConKReserveArena(const mjModel* m, mjData* d) {
  int nv = m->nv;
  if (!d->nefmcon || nv <= 0) {
    return;
  }
  const int* ind = d->efm_con_ind;
  int nbundle = 0, nR_max = 0;
  for (int adr=0; adr < d->nefmcon; ) {
    int nnz = ind[adr], nrows;
    int next = effConKNextBundle(ind, d->nefmcon, adr, &nrows);
    if (nnz > 0) {
      nbundle++;
      nR_max = (nR_max <= INT_MAX - nrows*nnz) ? nR_max + nrows*nnz : INT_MAX;
    }
    adr = next;
  }
  if (!nbundle) {
    return;
  }

  size_t htsize = EFF_HT_INIT;
  while (htsize < 2*(size_t)nbundle && htsize <= EFF_HT_MAX) {
    htsize <<= 1;
  }
  size_t hash_bytes = mj_stackFrameBytes() + 5*effIntBytes(nbundle) + effIntBytes(htsize);
  if (htsize < 2*(size_t)nbundle || mj_stackBytesAvailable(d) < hash_bytes) {
    return;
  }

  mj_markStack(d);
  int* b_adr   = effInts(d, nbundle);
  int* b_nrows = effInts(d, nbundle);
  int* b_gid   = effInts(d, nbundle);
  int* grp_rep = effInts(d, nbundle);
  int* grp_cnt = effInts(d, nbundle);
  int* ht_grp  = effInts(d, htsize);
  for (size_t i=0; i < htsize; i++) {
    ht_grp[i] = -1;
  }

  size_t htmask = htsize - 1;
  int ngroup = 0, bi = 0;
  size_t nG_nnz = 0;
  for (int adr=0; adr < d->nefmcon; ) {
    int nnz = ind[adr], nrows;
    int next = effConKNextBundle(ind, d->nefmcon, adr, &nrows);
    if (nnz > 0) {
      const int* col = ind + adr + 2;
      size_t slot = effConKHash(col, nnz) & htmask;
      int g = -1;
      while (ht_grp[slot] >= 0) {
        int cand = ht_grp[slot];
        int radr = b_adr[grp_rep[cand]];
        if (ind[radr] == nnz && mju_compare(ind + radr + 2, col, nnz)) {
          g = cand;
          break;
        }
        slot = (slot + 1) & htmask;
      }
      if (g < 0) {
        g = ngroup++;
        ht_grp[slot] = g;
        grp_rep[g] = bi;
        grp_cnt[g] = 0;
        nG_nnz += (size_t)nnz;
      }
      b_adr[bi] = adr;
      b_nrows[bi] = nrows;
      b_gid[bi] = g;
      grp_cnt[g]++;
      bi++;
    }
    adr = next;
  }

  size_t phase2 = effIntBytes((size_t)ngroup + 1) + effIntBytes(2*(size_t)nbundle) +
                  3*effIntBytes(nv) + effIntBytes((size_t)nv + 1) + effIntBytes(nG_nnz);
  if (mj_stackBytesAvailable(d) < phase2) {
    mj_freeStack(d);
    return;
  }

  int* g_adr     = effInts(d, (size_t)ngroup + 1);
  int* g_con     = effInts(d, 2*(size_t)nbundle);
  int* GT_rownnz = effInts(d, nv);
  int* GT_rowadr = effInts(d, (size_t)nv + 1);
  int* GT_gid    = effInts(d, nG_nnz);
  int* rownnz    = effInts(d, nv);
  int* marker    = effInts(d, nv);

  // group bundles into g_adr / g_con
  g_adr[0] = 0;
  for (int g=0; g < ngroup; g++) {
    g_adr[g+1] = g_adr[g] + grp_cnt[g];
    grp_cnt[g] = g_adr[g];
  }
  for (int b=0; b < nbundle; b++) {
    int dst = grp_cnt[b_gid[b]]++;
    g_con[2*dst] = b_adr[b];
    g_con[2*dst+1] = b_nrows[b];
  }

  // transpose the ngroup unique DOF supports into GT
  mju_zeroInt(GT_rownnz, nv);
  for (int g=0; g < ngroup; g++) {
    int radr = g_con[2*g_adr[g]];
    int glen = ind[radr];
    const int* gcol = ind + radr + 2;
    for (int a=0; a < glen; a++) {
      GT_rownnz[gcol[a]]++;
    }
  }
  int tadr = 0;
  for (int i=0; i < nv; i++) {
    GT_rowadr[i] = tadr;
    tadr += GT_rownnz[i];
    GT_rownnz[i] = 0;
    marker[i] = -1;
  }
  GT_rowadr[nv] = tadr;
  for (int g=0; g < ngroup; g++) {
    int radr = g_con[2*g_adr[g]];
    int glen = ind[radr];
    const int* gcol = ind + radr + 2;
    for (int a=0; a < glen; a++) {
      int r = gcol[a];
      GT_gid[GT_rowadr[r] + GT_rownnz[r]++] = g;
    }
  }

  // count exact lower-triangular + diagonal nonzeros per row from the unique groups
  uint64_t nnz_tot = 0;
  for (int i=0; i < nv; i++) {
    int cnt = 0;
    for (int k=GT_rowadr[i]; k < GT_rowadr[i+1]; k++) {
      int radr = g_con[2*g_adr[GT_gid[k]]];
      int glen = ind[radr];
      const int* gcol = ind + radr + 2;
      for (int a=0; a < glen; a++) {
        int lc = gcol[a];
        if (lc > i) {
          break;
        }
        if (marker[lc] != i) {
          marker[lc] = i;
          cnt++;
        }
      }
    }
    rownnz[i] = cnt;
    nnz_tot += (uint64_t)cnt;
  }
  // leave at least 3/4 of the remaining arena/stack free so optional efm_conK
  // cannot starve downstream allocations or wrap 32-bit size_t multiplications
  size_t budget = mj_stackBytesAvailable(d) >> 2;
  if (!nnz_tot || nnz_tot > (uint64_t)INT_MAX ||
      nnz_tot > (uint64_t)(budget / sizeof(mjtNum))) {
    mj_freeStack(d);
    return;
  }
  int nnz = (int)nnz_tot;

  uint64_t npack_u = effConKPackNums(nv, nnz, ngroup, nbundle);
  uint64_t tail_u = (uint64_t)EFF_HDR + npack_u + (uint64_t)nnz;
  if (tail_u > (uint64_t)INT_MAX ||
      tail_u > (uint64_t)(budget / sizeof(mjtNum)) ||
      effNumBytes((size_t)tail_u) > budget) {
    mj_freeStack(d);
    return;
  }
  size_t npack = (size_t)npack_u;
  size_t tail = (size_t)tail_u;

  mjtNum* B = (mjtNum*)effAlloc(d, sizeof(mjtNum)*tail, _Alignof(mjtNum));
  B[0] = EFF_CONK_PENDING;
  if (npack > 0) {
    B[EFF_HDR + npack - 1] = 0;  // zero potential trailing int->mjtNum padding for MSAN
  }
  int* A = (int*)(B + EFF_HDR);
  A[0] = nv;
  A[1] = nnz;
  A[2] = nR_max;
  A[3] = 0;
  A[4] = ngroup;
  A[5] = nbundle;
  d->efm_conK = B;
  d->nefmconK = (int)tail;

  mjEffConK ck;
  effConKUnpack(d, &ck);
  mju_copyInt(ck.rownnz, rownnz, nv);
  for (int i=0, a=0; i < nv; i++) {
    ck.rowadr[i] = a;
    a += ck.rownnz[i];
    marker[i] = -1;
  }
  mju_copyInt(ck.grp_adr, g_adr, ngroup + 1);
  mju_copyInt(ck.grp_con, g_con, 2*nbundle);

  // fill sorted lower-triangular + diagonal column indices
  for (int i=0; i < nv; i++) {
    int start = ck.rowadr[i], pos = start;
    for (int k=GT_rowadr[i]; k < GT_rowadr[i+1]; k++) {
      int radr = g_con[2*g_adr[GT_gid[k]]];
      int glen = ind[radr];
      const int* gcol = ind + radr + 2;
      for (int a=0; a < glen; a++) {
        int lc = gcol[a];
        if (lc > i) {
          break;
        }
        if (marker[lc] != i) {
          marker[lc] = i;
          ck.colind[pos++] = lc;
        }
      }
    }
    mju_insertionSortInt(ck.colind + start, pos - start);
  }
  mj_freeStack(d);
}

// build aggregated contact CSR (d->efm_conK) on the caller's stack frame so d->parena is restored
void mj_effConKReserveStack(const mjModel* m, mjData* d) {
  d->efm_conK = NULL;
  d->nefmconK = 0;
  if (!d->nefmcon || m->nv <= 0) {
    return;
  }
  size_t saved_parena = d->parena;
  effConKReserveArena(m, d);
  if (!effConKReserved(d)) {
    return;
  }
  size_t tail = (size_t)d->nefmconK;
  const int* A = (const int*)(d->efm_conK + EFF_HDR);
  size_t prefix = EFF_HDR + (size_t)effConKPackNums(A[0], A[1], A[4], A[5]);
  size_t budget = mj_stackBytesAvailable(d) >> 1;
  if (tail > budget / sizeof(mjtNum) || effNumBytes(tail) > budget) {
    d->efm_conK = NULL;
    d->nefmconK = 0;
    d->parena = saved_parena;
    return;
  }
  mjtNum* sB = mjSTACKALLOC(d, tail, mjtNum);
  memcpy(sB, d->efm_conK, sizeof(mjtNum) * prefix);
  d->efm_conK = sB;
  d->parena = saved_parena;
}


// collect active rows (scale > 0) of one contact bundle into s[0..na-1] / r[0..na-1]
static int effConKActiveRows(const mjtNum* val, int adr, int nrows, int len,
                             mjtNum s[3], const mjtNum* r[3], int* nR_con) {
  int na = 0, off = adr;
  for (int k=0; k < nrows; k++) {
    if (val[off] > 0) {
      s[na] = val[off];
      r[na] = val + off + 2;
      na++;
      *nR_con += len;
    }
    off += 2 + len;
  }
  return na;
}


// scatter one contact bundle directly into ck->val without stack allocation
static void effConKScatterBundle(mjEffConK* ck, const int* gcol, int len,
                                 const mjtNum* val, int adr, int nrows, int* nR_con) {
  mjtNum s[3];
  const mjtNum* r[3];
  int na = effConKActiveRows(val, adr, nrows, len, s, r, nR_con);
  if (!na) {
    return;
  }
  for (int p=0; p < len; p++) {
    int row = gcol[p];
    const int* kcol = ck->colind + ck->rowadr[row];
    mjtNum* kval = ck->val + ck->rowadr[row];
    mjtNum a0 = s[0]*r[0][p];
    mjtNum a1 = na > 1 ? s[1]*r[1][p] : 0;
    mjtNum a2 = na > 2 ? s[2]*r[2][p] : 0;
    int k = 0;
    for (int q=0; q <= p; q++) {
      int target = gcol[q];
      while (kcol[k] < target) {
        k++;
      }
      mjtNum sum = a0*r[0][q];
      if (na > 1) {
        sum += a1*r[1][q];
      }
      if (na > 2) {
        sum += a2*r[2][q];
      }
      kval[k++] += sum;
    }
  }
}


// fill ck->val from the current scales in d->efm_con_val
static void effConKFill(mjData* d, mjEffConK* ck) {
  const int* ind = d->efm_con_ind;
  const mjtNum* val = d->efm_con_val;
  mju_zero(ck->val, ck->nnz);
  int nR_con = 0;

  for (int g=0; g < ck->ngroup; g++) {
    int b0 = ck->grp_adr[g], b1 = ck->grp_adr[g+1], G = b1 - b0;
    int rep_adr = ck->grp_con[2*b0];
    int len = ind[rep_adr];
    const int* gcol = ind + rep_adr + 2;
    size_t ntri = (size_t)len*(len + 1)/2;

    if (G == 1 || ntri > (size_t)INT_MAX ||
        mj_stackBytesAvailable(d) < mj_stackFrameBytes() + effNumBytes(ntri)) {
      for (int b=b0; b < b1; b++) {
        effConKScatterBundle(ck, gcol, len, val, ck->grp_con[2*b], ck->grp_con[2*b+1], &nR_con);
      }
      continue;
    }

    // accumulate the group's dense lower triangle once in L1, then scatter into sorted CSR
    mj_markStack(d);
    mjtNum* B = mjSTACKALLOC(d, ntri, mjtNum);
    mju_zero(B, (int)ntri);
    for (int b=b0; b < b1; b++) {
      mjtNum s[3];
      const mjtNum* r[3];
      int na = effConKActiveRows(val, ck->grp_con[2*b], ck->grp_con[2*b+1], len, s, r, &nR_con);
      if (!na) {
        continue;
      }
      for (int p=0; p < len; p++) {
        mjtNum a0 = s[0]*r[0][p];
        mjtNum* brow = B + (size_t)p*(p + 1)/2;
        if (na == 3) {
          mjtNum a1 = s[1]*r[1][p], a2 = s[2]*r[2][p];
          const mjtNum *r0 = r[0], *r1 = r[1], *r2 = r[2];
          for (int q=0; q <= p; q++) {
            brow[q] += a0*r0[q] + a1*r1[q] + a2*r2[q];
          }
        } else if (na == 2) {
          mjtNum a1 = s[1]*r[1][p];
          const mjtNum *r0 = r[0], *r1 = r[1];
          for (int q=0; q <= p; q++) {
            brow[q] += a0*r0[q] + a1*r1[q];
          }
        } else {
          const mjtNum* r0 = r[0];
          for (int q=0; q <= p; q++) {
            brow[q] += a0*r0[q];
          }
        }
      }
    }
    for (int p=0; p < len; p++) {
      int row = gcol[p];
      const int* kcol = ck->colind + ck->rowadr[row];
      mjtNum* kval = ck->val + ck->rowadr[row];
      const mjtNum* brow = B + (size_t)p*(p + 1)/2;
      int k = 0;
      for (int q=0; q <= p; q++) {
        int target = gcol[q];
        while (kcol[k] < target) {
          k++;
        }
        kval[k++] += brow[q];
      }
    }
    mj_freeStack(d);
  }

  ((int*)(d->efm_conK + EFF_HDR))[3] = nR_con;
  ck->nR_con = nR_con;
  d->efm_conK[0] = EFF_CONK_READY;
}


// populate d->efm_conK values if currently pending
static void effConKEnsure(mjData* d) {
  if (!effConKReserved(d) || d->efm_conK[0] != EFF_CONK_PENDING) {
    return;
  }
  mjEffConK ck;
  effConKUnpack(d, &ck);
  effConKFill(d, &ck);
}


// ensure d->efm_conK is populated (skipping lazy fill on locked island threads) and unpack it
static int effConKReady(mjData* d, int is_island, mjEffConK* ck) {
  if (!effConKReserved(d)) {
    return 0;
  }
  if (is_island && d->efm_conK[0] == EFF_CONK_PENDING && d->threadlock) {
    return 0;
  }
  effConKEnsure(d);
  if (d->efm_conK[0] != EFF_CONK_READY) {
    return 0;
  }
  effConKUnpack(d, ck);
  return 1;
}


// return 1 if island has no metric-contact DOFs in ck
static int effConKIslandEmpty(const mjData* d, const mjEffConK* ck, int island) {
  int nv = d->island_nv[island];
  const int* idof2dof = d->map_idof2dof + d->island_idofadr[island];
  for (int k=0; k < nv; k++) {
    if (ck->rownnz[idof2dof[k]]) {
      return 0;
    }
  }
  return 1;
}


// apply aggregated contact CSR res += K_con * vec (global or single island) when beneficial;
// returns 1 if applied, 0 to fall back to raw rank-1 contact rows
static int effConKMulAdd(mjData* d, mjtNum* res, const mjtNum* vec, int island) {
  if (!effConKReserved(d)) {
    return 0;
  }
  mjEffConK ck;
  effConKUnpack(d, &ck);
  if (d->efm_conK[0] == EFF_CONK_PENDING) {
    if (island >= 0 && effConKIslandEmpty(d, &ck, island)) {
      return 1;
    }
    if ((island >= 0 && d->threadlock) || ck.nnz >= ck.nR_max) {
      return 0;
    }
    effConKFill(d, &ck);
  }
  if (d->efm_conK[0] != EFF_CONK_READY || ck.nnz >= ck.nR_con) {
    return island >= 0 && effConKIslandEmpty(d, &ck, island);
  }
  if (island >= 0) {
    int nv = d->island_nv[island];
    int idofadr = d->island_idofadr[island];
    const int* idof2dof = d->map_idof2dof + idofadr;
    for (int k=0; k < nv; k++) {
      int i = idof2dof[k], nnz = ck.rownnz[i];
      if (!nnz) {
        continue;
      }
      int start = ck.rowadr[i], last = start + nnz - 1;
      mjtNum vk = vec[k], acc = ck.val[last] * vk;
      for (int a=start; a < last; a++) {
        int kc = d->map_dof2idof[ck.colind[a]] - idofadr;
        mjtNum K = ck.val[a];
        acc += K * vec[kc];
        res[kc] += K * vk;
      }
      res[k] += acc;
    }
  } else {
    int nv = ck.nv;
    for (int i=0; i < nv; i++) {
      int nnz = ck.rownnz[i];
      if (!nnz) {
        continue;
      }
      int start = ck.rowadr[i], last = start + nnz - 1;
      mjtNum vi = vec[i], acc = ck.val[last] * vi;
      for (int a=start; a < last; a++) {
        int c = ck.colind[a];
        mjtNum K = ck.val[a];
        acc += K * vec[c];
        res[c] += K * vi;
      }
      res[i] += acc;
    }
  }
  return 1;
}


// the covered blocks of a K pattern with row sizes rownnz (nv rows): each nonzero row on a
// standalone 3-dof slider tree starts a vertex triple, its 3 consecutive dofs
static int effCoveredBlocks(const mjModel* m, int nv, const int* rownnz, int* dofid) {
  int nb = 0;
  for (int i=0; i < nv; ) {
    if (rownnz[i] && effSimpleTriple(m, i)) {
      if (dofid) dofid[nb] = i;
      nb++;
      i += 3;
    } else {
      i++;
    }
  }
  return nb;
}


// map each dof to its covered triple index in [0, nb), or -1 if uncovered
static void effCovered(int nv, int nb, const int* dofid, int* cov) {
  for (int i=0; i < nv; i++) cov[i] = -1;
  for (int k=0; k < nb; k++) {
    for (int a=0; a < 3; a++) cov[dofid[k]+a] = k;
  }
}


// greedy minimum-degree elimination on either the full vertex graph (kadr/knbr + eadr/enbr) or
// the merged step graph (madr/mcnt/mnbr), with dense bitset adjacency; first eliminated goes last
static void effCholMinDegree(mjData* d, int nb, const int* kadr, const int* knbr,
                             const int* eadr, const int* enbr,
                             const int* madr, const int* mcnt, const int* mnbr, int* perm) {
  int words = (nb + 63) / 64;
  uint64_t* adj = effBits(d, (size_t)nb*words);
  uint64_t* nz_bits = effBits(d, words);
  int* scratch = effInts(d, 5*(size_t)nb + words);
  memset(adj, 0, sizeof(uint64_t)*(size_t)nb*words);
  for (int k=0; k < nb; k++) {
    if (kadr) {
      for (int j=kadr[k]; j < kadr[k+1]; j++) {
        int q = knbr[j];
        adj[(size_t)k*words+(q>>6)] |= 1ULL << (q&63);
        adj[(size_t)q*words+(k>>6)] |= 1ULL << (k&63);
      }
      for (int j=eadr[k]; j < eadr[k+1]; j++) {
        int q = enbr[j];
        adj[(size_t)k*words+(q>>6)] |= 1ULL << (q&63);
        adj[(size_t)q*words+(k>>6)] |= 1ULL << (k&63);
      }
    } else {
      for (int j=madr[k]; j < madr[k] + mcnt[k]; j++) {
        int q = mnbr[j];
        adj[(size_t)k*words+(q>>6)] |= 1ULL << (q&63);
        adj[(size_t)q*words+(k>>6)] |= 1ULL << (k&63);
      }
    }
  }
  mju_minDegree(perm, adj, nb, NULL, NULL, NULL, 0, scratch, nz_bits);
}


// count or collect unordered covered-vertex block pairs coupled by metric contacts whose
// participating dofs are all covered (skipping mixed covered/uncovered contacts avoids a
// one-sided preconditioner term that squares the contact condition number)
static int effCholContactPairs(const mjModel* m, const mjData* d, const int* blk, int nb,
                               int* vmark, int* vlist, int* cpair) {
  int np = 0, last_conid = -1;
  int is_sparse = mj_isSparse(m);
  for (int k=0; k < nb; k++) vmark[k] = -1;
  for (int adr=0, cid=0; adr < d->nefmcon; cid++) {
    int nnz = d->efm_con_ind[adr];
    int tag = d->efm_con_ind[adr + 1];
    mjtNum scale = d->efm_con_val[adr];
    const int* ci = d->efm_con_ind + adr + 2;
    adr += 2 + nnz;
    if (scale <= 0) {
      continue;
    }
    // in sparse mode tangent friction rows (~conid) share their preceding normal row's vertex
    // support when all participating dofs are covered; in dense mode rows are compacted
    // individually, so inspect each tangent row directly
    if (is_sparse && tag < 0 && last_conid >= 0 && tag == ~last_conid) {
      continue;
    }
    int mvert = 0, all_cov = 1;
    for (int a=0; a < nnz; a++) {
      int k = blk[ci[a]];
      if (k < 0) {
        all_cov = 0;
        break;
      }
      if (vmark[k] != cid) {
        vmark[k] = cid;
        vlist[mvert++] = k;
      }
    }
    if (!all_cov) {
      if (tag >= 0) {
        last_conid = -1;
      }
      continue;
    }
    if (tag >= 0) {
      last_conid = tag;
    }
    if (cpair) {
      for (int u=0; u < mvert; u++) {
        for (int v=u+1; v < mvert; v++) {
          cpair[2*np] = vlist[u];
          cpair[2*np+1] = vlist[v];
          np++;
        }
      }
    } else {
      np += mvert * (mvert - 1) / 2;
    }
  }
  return np;
}


// mark allowed neighbors of vertex block k in amark
static void effAllow(int* amark, const int* eadr, const int* enbr, int k) {
  for (int j=eadr[k]; j < eadr[k+1]; j++) {
    amark[enbr[j]] = k;
  }
}


// return 1 if edge (k, q) is permitted by amark (or if no edge filter is active)
static int effAllowed(const int* amark, int ne, int k, int q) {
  return !ne || amark[q] == k;
}


#define EFF_BEND_FLAP_RATIO ((mjtNum)0.05)

// stack bytes needed by effCholBendFlaps for shrink-wrapped shell cage flex f
static size_t effCholCageFlapBytes(const mjModel* m, int f) {
  size_t nce = mj_flexCageElemNum(m, f);
  size_t ncg = mj_flexCageEdgeNum(m, f);
  size_t nn = m->flex_nodenum[f];
  size_t frame = mj_stackFrameBytes();
  size_t topo = frame + effIntBytes(3*nce) + 2*effIntBytes(2*ncg);
  size_t tail = mjMAX(frame + effIntBytes(17*nn), effNumBytes(ncg));
  return topo + tail;
}


// return 1 if 2D flex f needs its 2-hop bending flap pairs in the sparse factor: true when
// the flap term is non-negligible relative to vertex mass.
// Dropping a flap block q and lumping |q| onto both diagonals shifts P^-1 A eigenvalues by at most
// 2*deg*q/mmin, so 0.05*mmin keeps cond(P^-1 A) <= ~1.6 on a 6-neighbor mesh without adding 2-hop
// fill-in to thin stretch+bend cloth.
static int effCholBendFlaps(const mjModel* m, mjData* d, int f) {
  int is_cage = m->flex_interp[f] < 0;
  if ((!is_cage && m->flex_dim[f] != 2) || m->flex_rigid[f] || m->flex_interp[f] > 0 ||
      m->flex_bendingadr[f] < 0) {
    return 0;
  }
  mjtNum h = m->opt.timestep;
  mjtNum s1 = mjDISABLED(mjDSBL_SPRING) ? 0 : h*h;
  mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h;
  mjtNum scale = s1 + s2*mj_effFlexDamping(m, f);
  if (scale <= 0) {
    return 0;
  }
  int ne = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
  int nt = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
  const mjtNum* M_base = m->flex_bending + m->flex_bendingadr[f] + ne;
  int *cage_ee = NULL, *cage_edge = NULL, *cage_flap = NULL;
  mjtNum* cage_rest = NULL;
  const int* eedges = m->flex_elemedge + m->flex_elemedgeadr[f];
  const int* fflap = m->flex_edgeflap + 2*m->flex_edgeadr[f];
  const mjtNum* rest = m->flexedge_length0 + m->flex_edgeadr[f];
  if (is_cage) {
    // conservatively assume flaps are needed so effCholAnalysisBytes exceeds avail
    if (mj_stackBytesAvailable(d) < effCholCageFlapBytes(m, f)) {
      return 1;
    }
    mj_markStack(d);
    mj_flexCageTopoStack(m, d, f, NULL, &cage_ee, &cage_edge, &cage_flap);
    cage_rest = mjSTACKALLOC(d, ne, mjtNum);
    mj_flexCageEdgeLen0(m, f, cage_edge, ne, cage_rest);
    eedges = cage_ee;
    fflap = cage_flap;
    rest = cage_rest;
  }
  int vadr = is_cage ? m->flex_nodeadr[f] : m->flex_vertadr[f];
  const int* bodyid = is_cage ? m->flex_nodebodyid : m->flex_vertbodyid;
  static const int diag_idx[3] = {0, 3, 5};
  int found = 0;
  for (int t=0; t < nt && !found; t++) {
    const mjtNum* Mt = M_base + mjSHELL_BEND_SIZE*t;
    mjtNum L0 = rest[eedges[3*t + 0]];
    mjtNum L1 = rest[eedges[3*t + 1]];
    mjtNum L2 = rest[eedges[3*t + 2]];
    mjtNum two_A_sq = ((L0 + L1 + L2)/4) * (-L0 + L1 + L2) *
                      (L0 - L1 + L2) * (L0 + L1 - L2);
    if (two_A_sq <= mjMINVAL*mjMINVAL) {
      continue;
    }
    mjtNum Ls[3] = {L0, L1, L2};
    for (int k=0; k < 3; k++) {
      int e = eedges[3*t+k];
      const int* flap = fflap + 2*e;
      if (flap[1] == -1) {
        continue;
      }
      mjtNum q = scale * 2 * mju_abs(Mt[diag_idx[k]]) * (Ls[k] * Ls[k]) / two_A_sq;
      int b0 = bodyid[vadr + flap[0]];
      int b1 = bodyid[vadr + flap[1]];
      mjtNum m0 = (b0 >= 0 && m->body_dofnum[b0] == 3) ? m->dof_M0[m->body_dofadr[b0]] : 0;
      mjtNum m1 = (b1 >= 0 && m->body_dofnum[b1] == 3) ? m->dof_M0[m->body_dofadr[b1]] : 0;
      mjtNum mmin = (m0 > 0 && m1 > 0) ? mju_min(m0, m1) : mju_max(m0, m1);
      if (mmin > 0 && q > EFF_BEND_FLAP_RATIO * mmin) {
        found = 1;
        break;
      }
    }
  }
  if (is_cage) {
    mj_freeStack(d);
  }
  return found;
}


// upper bound on the number of allowed flex vertex pairs (flex edges, 1D rod hinge spans, and
// 2D bending flap pairs where significant); if non-NULL, need_flaps[f] records per-flex flap flags
static size_t effCholFlexPairs(const mjModel* m, mjData* d, int* need_flaps) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  size_t np = sleep_filter ? 0 : (size_t)m->nflexedge;
  for (int f=0; f < m->nflex; f++) {
    if (need_flaps) {
      need_flaps[f] = 0;
    }
    if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
      continue;
    }
    if (sleep_filter && m->flex_interp[f] >= 0) {
      np += (size_t)m->flex_edgenum[f];
    }
    if (m->flex_interp[f] < 0) {
      np += (size_t)mj_flexCageEdgeNum(m, f);
    }
    if (m->flex_interp[f] == 0 && m->flex_dim[f] == 1 && !m->flex_rigid[f] &&
        m->flex_bendingadr[f] >= 0) {
      const mjtNum* bend = m->flex_bending + m->flex_bendingadr[f];
      for (int h=0; h < (int)bend[0]; h++) {
        np += mj_rodHingeVert(bend + 1 + mjROD_HINGE_SIZE*h) == 3 ? 1 : 3;
      }
    } else if (effCholBendFlaps(m, d, f)) {
      if (need_flaps) {
        need_flaps[f] = 1;
      }
      // up to 15 vertex pairs per 6-vertex triangle bending patch
      np += 15 * (size_t)(m->flex_interp[f] < 0 ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f]);
    }
  }
  return np;
}


// the sorted, deduplicated symmetric CSR (eadr/enbr) of the np vertex pairs apair, on the stack
static void effPairCSR(mjData* d, int nb, const int* apair, int np, int** eadr, int** enbr) {
  int* ea = *eadr = effInts(d, nb + 1);
  int* en = *enbr = effInts(d, 2*(size_t)np);
  int* cur = effInts(d, nb);
  for (int k=0; k <= nb; k++) ea[k] = 0;
  for (int x=0; x < 2*np; x++) ea[apair[x]+1]++;
  for (int k=0; k < nb; k++) {
    ea[k+1] += ea[k];
    cur[k] = ea[k];
  }
  for (int x=0; x < np; x++) {
    en[cur[apair[2*x]]++] = apair[2*x+1];
    en[cur[apair[2*x+1]]++] = apair[2*x];
  }
  int ne = 0, start = 0;
  for (int k=0; k < nb; k++) {
    int end = ea[k+1];
    for (int x=start+1; x < end; x++) {
      int v = en[x], y = x;
      for (; y > start && en[y-1] > v; y--) en[y] = en[y-1];
      en[y] = v;
    }
    ea[k] = ne;
    for (int x=start; x < end; x++) {
      if (x == start || en[x] != en[x-1]) en[ne++] = en[x];
    }
    start = end;
  }
  ea[nb] = ne;
}


// build the allowed edge CSR (eadr/enbr: flex edges, 1D rod hinge spans, and significant 2D
// bending flap pairs between covered vertices, both ways, sorted and deduplicated) and, when
// kadr != NULL, the K vertex graph (kadr/knbr)
static int effCholGraph(mjData* d, const mjModel* m, int nb, const int* dofid, const int* blk,
                        const int* K_rownnz, const int* K_rowadr, const int* K_colind,
                        int** kadr, int** knbr, int** eadr, int** enbr) {
  if (kadr) {
    size_t kcap = 0;
    for (int k=0; k < nb; k++) kcap += K_rownnz[dofid[k]];
    int* ka = *kadr = effInts(d, nb + 1);
    int* kn = *knbr = effInts(d, kcap);
    ka[0] = 0;
    for (int k=0; k < nb; k++) {
      int i = dofid[k];
      ka[k+1] = ka[k];
      for (int j=K_rowadr[i]; j < K_rowadr[i] + K_rownnz[i]; j++) {
        int col = K_colind[j], q = blk[col];
        if (q >= 0 && q != k && col == dofid[q]) kn[ka[k+1]++] = q;
      }
    }
  }
  int np = 0;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int* flex_flaps = effInts(d, m->nflex);
  int* apair = effInts(d, 2*effCholFlexPairs(m, d, flex_flaps));
  for (int f=0; f < m->nflex; f++) {
    if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
      continue;
    }
    int is_cage = m->flex_interp[f] < 0;
    int ne = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
    int f_eadr = is_cage ? 0 : m->flex_edgeadr[f];
    int vadr = is_cage ? m->flex_nodeadr[f] : m->flex_vertadr[f];
    const int* bodyid = is_cage ? m->flex_nodebodyid : m->flex_vertbodyid;
    int need_flaps = flex_flaps[f];
    const int* edgebase = m->flex_edge;
    const int* flapbase = m->flex_edgeflap;
    const int* cage_elems = NULL;
    const int* cage_eedges = NULL;
    if (is_cage) {
      mj_markStack(d);
      int *cel = NULL, *cee = NULL, *ceg = NULL, *cef = NULL;
      mj_flexCageTopoStack(m, d, f,
                           need_flaps ? &cel : NULL,
                           need_flaps ? &cee : NULL,
                           &ceg,
                           need_flaps ? &cef : NULL);
      edgebase = ceg;
      flapbase = cef;
      cage_elems = cel;
      cage_eedges = cee;
    }
    for (int e=0; e < ne; e++) {
      int ke[2];
      for (int s=0; s < 2; s++) {
        int v = edgebase[2*(f_eadr+e)+s];
        int b = bodyid[vadr+v];
        int da = (b >= 0 && m->body_dofnum[b] == 3) ? m->body_dofadr[b] : -1;
        ke[s] = (da >= 0 && blk[da] >= 0 && dofid[blk[da]] == da) ? blk[da] : -1;
      }
      if (ke[0] >= 0 && ke[1] >= 0 && ke[0] != ke[1]) {
        apair[2*np] = ke[0];
        apair[2*np+1] = ke[1];
        np++;
      }
    }
    if (!is_cage && m->flex_dim[f] == 1 && !m->flex_rigid[f] && m->flex_bendingadr[f] >= 0) {
      const mjtNum* bend = m->flex_bending + m->flex_bendingadr[f];
      // vertex spans not covered by flex edges: (0, 2), plus (1, 3) and (0, 3) for a hinge pair
      static const int span[3][2] = {{0, 2}, {1, 3}, {0, 3}};
      for (int h=0; h < (int)bend[0]; h++) {
        const mjtNum* hinge = bend + 1 + mjROD_HINGE_SIZE*h;
        int nr = mj_rodHingeVert(hinge);
        int kv[4];
        for (int s=0; s < nr; s++) {
          int v = (int)hinge[s];
          int b = m->flex_vertbodyid[m->flex_vertadr[f]+v];
          int da = (b >= 0 && m->body_dofnum[b] == 3) ? m->body_dofadr[b] : -1;
          kv[s] = (da >= 0 && blk[da] >= 0 && dofid[blk[da]] == da) ? blk[da] : -1;
        }
        int nspan = (nr == 3) ? 1 : 3;
        for (int p=0; p < nspan; p++) {
          int k0 = kv[span[p][0]], k1 = kv[span[p][1]];
          if (k0 >= 0 && k1 >= 0 && k0 != k1) {
            apair[2*np] = k0;
            apair[2*np+1] = k1;
            np++;
          }
        }
      }
    } else if (need_flaps) {
      int nt = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];
      const int* fflap = flapbase + 2*f_eadr;
      const int* eedges = is_cage ? cage_eedges : (m->flex_elemedge + m->flex_elemedgeadr[f]);
      const int* elems = is_cage ? cage_elems : (m->flex_elem + m->flex_elemdataadr[f]);
      for (int t=0; t < nt; t++) {
        int patch[6];
        int npatch = mj_shellBendPatch(elems + 3*t, eedges + 3*t, fflap, patch);
        int kp[6];
        for (int s=0; s < npatch; s++) {
          int b = bodyid[vadr + patch[s]];
          int da = (b >= 0 && m->body_dofnum[b] == 3) ? m->body_dofadr[b] : -1;
          kp[s] = (da >= 0 && blk[da] >= 0 && dofid[blk[da]] == da) ? blk[da] : -1;
        }
        for (int i=0; i < npatch; i++) {
          if (kp[i] < 0) continue;
          for (int j=i+1; j < npatch; j++) {
            if (kp[j] >= 0 && kp[i] != kp[j]) {
              apair[2*np] = kp[i];
              apair[2*np+1] = kp[j];
              np++;
            }
          }
        }
      }
    }
    if (is_cage) {
      mj_freeStack(d);
    }
  }
  effPairCSR(d, nb, apair, np, eadr, enbr);
  return 2*np;
}


// single-pass symbolic analysis on the stack: builds the vertex graph, runs minimum-degree
// ordering if order is nonzero (else perm is the caller's), and computes the blocked symbolic
// Cholesky counts
typedef struct {
  int nb, nL, ne, nfe;
  int *eadr, *enbr, *rownnz, *rowadr, *colind, *scratch;
  int *L_rownnz, *L_rowadr, *BT_adr;
} mjEffCholPass;

static int effCholBegin(const mjModel* m, mjData* d, int nb, const int* dofid, const int* blk,
                        const int* K_rownnz, const int* K_rowadr, const int* K_colind,
                        int np_con, int order, int* perm, mjEffCholPass* p) {
  if (nb <= 0 || nb > EFF_CHOL_MAXVERT) {
    return 0;
  }
  int n = 3*nb, *kadr = NULL, *knbr = NULL;
  p->nb = nb;
  // when !order (per-step reserve), effCholReserve requires p->nfe > 0 (hence p->ne > 0), so
  // every K edge accepted by effAllowed is already in enbr and the K graph is unnecessary
  p->nfe = effCholGraph(d, m, nb, dofid, blk, K_rownnz, K_rowadr, K_colind,
                        order ? &kadr : NULL, order ? &knbr : NULL, &p->eadr, &p->enbr);
  p->ne = p->eadr[nb];
  if (!order && !p->nfe) {
    return 0;
  }

  const int* g_adr = NULL;
  const int* g_cnt = NULL;
  const int* g_nbr = NULL;
  size_t nnbr_cap = 0;

  if (!order && np_con == 0) {
    // allowed flex edge CSR is already deduplicated: permute directly into p->colind
    nnbr_cap = (size_t)p->ne;
    g_adr = p->eadr;
    g_nbr = p->enbr;
  } else {
    int* mark = effInts(d, nb);
    int* adr = effInts(d, nb);
    int* cnt = effInts(d, nb);
    int* amark = order ? effInts(d, nb) : NULL;
    int *cadr = NULL, *cnbr = NULL, nc = 0;
    if (np_con > 0) {
      int* cpair = effInts(d, 2*(size_t)np_con);
      effCholContactPairs(m, d, blk, nb, mark, adr, cpair);
      effPairCSR(d, nb, cpair, np_con, &cadr, &cnbr);
      nc = cadr[nb];
    }
    nnbr_cap = (size_t)(kadr ? kadr[nb] : 0) + p->ne + nc;
    int* nbr = effInts(d, nnbr_cap);
    for (int k=0; k < nb; k++) mark[k] = -1;
    if (amark) {
      for (int k=0; k < nb; k++) amark[k] = -1;
    }
    int tot = 0, has_new_con = 0;
    for (int k=0; k < nb; k++) {
      adr[k] = tot;
      mark[k] = k;
      if (order) {
        effAllow(amark, p->eadr, p->enbr, k);
        for (int j=kadr[k]; j < kadr[k+1]; j++) {
          int q = knbr[j];
          if (effAllowed(amark, p->ne, k, q) && mark[q] != k) {
            mark[q] = k;
            nbr[tot++] = q;
          }
        }
      }
      for (int j=p->eadr[k]; j < p->eadr[k+1]; j++) {
        int q = p->enbr[j];
        if (mark[q] != k) {
          mark[q] = k;
          nbr[tot++] = q;
        }
      }
      if (cadr) {
        for (int j=cadr[k]; j < cadr[k+1]; j++) {
          int q = cnbr[j];
          if (mark[q] != k) {
            has_new_con = 1;
            mark[q] = k;
            nbr[tot++] = q;
          }
        }
      }
      cnt[k] = tot - adr[k];
    }
    if (order) {
      // model-level ordering (mj_effCholSetConst) includes the full K stencil (used by Newton too)
      effCholMinDegree(d, nb, kadr, knbr, p->eadr, p->enbr, NULL, NULL, NULL, perm);
    } else if (has_new_con) {
      effCholMinDegree(d, nb, NULL, NULL, NULL, NULL, adr, cnt, nbr, perm);
    }
    g_adr = adr;
    g_cnt = cnt;
    g_nbr = nbr;
  }

  p->rownnz = effInts(d, nb);
  p->rowadr = effInts(d, nb);
  p->colind = effInts(d, nnbr_cap);
  p->scratch = effInts(d, 3*(size_t)nb);
  for (int k=0; k < nb; k++) {
    p->rownnz[perm[k]] = g_cnt ? g_cnt[k] : (g_adr[k+1] - g_adr[k]);
  }
  for (int pos=0, a=0; pos < nb; pos++) {
    p->rowadr[pos] = a;
    a += p->rownnz[pos];
  }
  for (int k=0; k < nb; k++) {
    int* row = p->colind + p->rowadr[perm[k]];
    int start = g_adr[k];
    int ck = g_cnt ? g_cnt[k] : (g_adr[k+1] - start);
    for (int j=0; j < ck; j++) {
      int v = perm[g_nbr[start+j]], y = j;
      for (; y > 0 && row[y-1] > v; y--) row[y] = row[y-1];
      row[y] = v;
    }
  }
  p->L_rownnz = effInts(d, n);
  p->L_rowadr = effInts(d, n);
  p->BT_adr = effInts(d, nb + 1);
  p->nL = mju_cholFactorSymbolicBlocked(NULL, p->L_rownnz, p->L_rowadr, p->BT_adr, NULL, NULL,
                                        p->rownnz, p->rowadr, p->colind, nb, 3, p->scratch);
  return 1;
}


// copy symbolic counts into c and populate blocked Cholesky column indices
static void effCholFinish(const mjEffCholPass* p, mjEffChol* c) {
  int nb = p->nb, n = 3*nb;
  memcpy(c->L_rownnz, p->L_rownnz, sizeof(int)*n);
  memcpy(c->L_rowadr, p->L_rowadr, sizeof(int)*n);
  memcpy(c->BT_adr, p->BT_adr, sizeof(int)*(nb + 1));
  mju_cholFactorSymbolicBlocked(c->L_colind, c->L_rownnz, c->L_rowadr, c->BT_adr, c->BT_row,
                                c->BT_off, p->rownnz, p->rowadr, p->colind, nb, 3, p->scratch);
}


// return 1 if every covered flex qualifies for the sparse Cholesky factor or ordering: 1D rods,
// 2D flexes if allow2d, and 3D flexes if allow3d, not interpolated (currently all-or-nothing
// across covered flexes since efm_dofid and nefmCvert index all covered triples together).
// Flexes with articulated attachments are covered only by the general assembly (flg_general):
// otherwise they stay matrix-free and do not restrict the factor of the simple ones.
static int effCholDimOk(const mjModel* m, int allow2d, int allow3d, int flg_general) {
  for (int f=0; f < m->nflex; f++) {
    int covered = mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, flg_general) ||
                  mjd_flexInterp_processed(m, f);
    if (!covered) {
      continue;
    }
    if (m->flex_interp[f] > 0) {
      return 0;
    }
    int dim = m->flex_interp[f] < 0 ? 2 : m->flex_dim[f];
    if (dim != 1 && !(allow2d && dim == 2) && !(allow3d && dim == 3)) {
      return 0;
    }
  }
  return 1;
}


// the step uses the sparse factor: 1D rods and 2D flexes, whatever the solver. It serves
// qacc_smooth (mj_effSolve) and Newton; the CG constraint solve preconditions with the folded
// per-dof diagonal (mj_effPrecFold) instead, and falls back to the factor only when it cannot fold
static int effCholApplies(const mjModel* m, const mjData* d, int nb, const int* dofid) {
  if (!nb || nb > EFF_CHOL_MAXVERT || !m->nefmCvert || m->efmC_perm[0] < 0 ||
      !effCholDimOk(m, /*allow2d=*/1, /*allow3d=*/0, efmGeneralCSR(d))) {
    return 0;
  }
  for (int f=0; f < m->nflex; f++) {
    if (mjd_flexInterp_processed(m, f)) {
      return 0;
    }
  }
  return dofid[nb-1] + 3 <= m->nv;
}


// total efm_K nonzeros across the first row of each covered vertex triple
static size_t effCholKcap(const mjData* d, int nb, const int* dofid) {
  size_t cap = 0;
  for (int k=0; k < nb; k++) cap += d->efm_K_rownnz[dofid[k]];
  return cap;
}


// upper bound on stack bytes required by effCholBegin
static size_t effCholAnalysisBytes(const mjModel* m, mjData* d, size_t nb, size_t kcap,
                                   size_t np_con) {
  size_t ne = effCholFlexPairs(m, d, NULL);
  size_t nnbr = kcap + 2*ne + 2*np_con;
  size_t words = (nb + 63) / 64;
  size_t con_bytes = np_con ? (effIntBytes(nb + 1) + 2*effIntBytes(2*np_con) + effIntBytes(nb)) : 0;
  size_t cage_bytes = 0;
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_interp[f] < 0) {
      size_t nce = mj_flexCageElemNum(m, f);
      size_t ncg = mj_flexCageEdgeNum(m, f);
      size_t nn = m->flex_nodenum[f];
      size_t cb = 2*mj_stackFrameBytes() + 2*effIntBytes(3*nce) + 2*effIntBytes(2*ncg) +
                  effIntBytes(17*nn);
      // effCholBendFlaps uses a disjoint stack frame before effCholGraph's mj_flexCageTopoStack,
      // so taking the max ensures its availability guard has room whenever analysis passes
      cage_bytes = mjMAX(cage_bytes, mjMAX(cb, effCholCageFlapBytes(m, f)));
    }
  }
  return mj_stackFrameBytes() + 2*effIntBytes(nb + 1) + effIntBytes(kcap) + effIntBytes(m->nflex) +
         2*effIntBytes(2*ne) +
         effIntBytes(nb) + 4*effIntBytes(nb) + con_bytes + effIntBytes(nnbr) +
         effBitBytes(nb*words) + effBitBytes(words) + effIntBytes(5*nb + words) +
         2*effIntBytes(nb) + effIntBytes(nnbr) + effIntBytes(3*nb) + 2*effIntBytes(3*nb) +
         effIntBytes(nb + 1) + cage_bytes;
}


// stack bytes required by effCholFill for nb covered blocks and nv dofs
static size_t effFillBytes(size_t nb, size_t nv) {
  return mj_stackFrameBytes() + effNumBytes(12*nb) + effIntBytes(nv) + 4*effIntBytes(nb);
}


// stack bytes required by effCholFill for mjEffChol c
static size_t effCholFillBytes(const mjEffChol* c, int nv) {
  return effFillBytes(c->nb, nv);
}


// minimum available arena/stack headroom required before committing d->efm_L
static size_t effCholReserveBytes(int nb, int nv, int nL, size_t npack) {
  return effNumBytes(EFF_HDR + npack + (size_t)nL) + effNumBytes(EFF_HDR + (size_t)nL) +
         2*effIntBytes(nb) + effNumBytes(3*(size_t)nb) + effFillBytes(nb, nv);
}


// compute the model's minimum-degree vertex ordering for 1D rod and 2D/3D flex stencils
void mj_effCholSetConst(mjModel* m, mjData* d) {
  int ncap = m->nefmCvert, nv = m->nv;
  if (!ncap) {
    return;
  }
  for (int t=0; t < ncap; t++) m->efmC_perm[t] = -1;
  // the ordering is structural: computed for every model with non-interpolated flexes, whatever
  // the solver options (effCholApplies decides per step whether the metric factor is used).
  // Articulated flexes enter the stiffness pattern only under Newton (the general assembly of
  // mj_effBuild), so only then do they shape the ordering
  int gen = 0;
  for (int f=0; m->opt.solver == mjSOL_NEWTON && f < m->nflex; f++) {
    if (m->flex_interp[f] <= 0 &&
        mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, /*flg_general=*/1) &&
        !mj_flexSimple(m, f)) {
      gen = 1;
      break;
    }
  }
  if (!effCholDimOk(m, /*allow2d=*/1, /*allow3d=*/1, gen)) {
    return;
  }
  mj_markStack(d);
  size_t avail = mj_stackBytesAvailable(d);
  size_t need = mj_stackFrameBytes() + 3*effIntBytes(nv) + effIntBytes(ncap + 1);

  // the general pattern passes need stack for the attachment chains; when it does not fit,
  // order the simple pattern instead, whose covered vertices the ordering also serves
  if (gen && avail < need + mjd_flexStiff_assembleGenStack(m, 1, 1, /*flg_interp=*/0)) {
    gen = 0;
  }
  int nb = 0, nK = 0, *K_rownnz = NULL, *K_rowadr = NULL, *blk = NULL, *dofid = NULL;
  size_t kcap = 0;
  if (avail >= need) {
    K_rownnz = effInts(d, nv);
    K_rowadr = effInts(d, nv);
    blk = effInts(d, nv);
    dofid = effInts(d, ncap + 1);
    nK = mjd_flexStiff_assembleGen(m, d, K_rownnz, K_rowadr, NULL, NULL, 0, 0, 1, 1, NULL, gen);
    for (int i=0; i < nv; i++) blk[i] = K_rownnz[i];
    for (int f=0; f < m->nflex; f++) {
      // edge equality (mjEQ_FLEX) on a non-interpolated 2D/3D flex
      if (m->flex_edgeequality[f] != 1 || m->flex_interp[f] || m->flex_rigid[f] ||
          m->flex_dim[f] < 2) {
        continue;
      }
      for (int v=0; v < m->flex_vertnum[f]; v++) {
        int b = m->flex_vertbodyid[m->flex_vertadr[f]+v];
        if (b >= 0 && m->body_dofnum[b] == 3) {
          int da = m->body_dofadr[b];
          blk[da] = blk[da+1] = blk[da+2] = 1;
        }
      }
    }
    nb = effCoveredBlocks(m, nv, blk, NULL);
    if (!nb || nb > ncap || nb > EFF_CHOL_MAXVERT) {
      mj_freeStack(d);
      return;
    }
    effCoveredBlocks(m, nv, blk, dofid);
    if (dofid[nb-1] + 3 > nv) {
      mj_freeStack(d);
      return;
    }
    for (int k=0; k < nb; k++) kcap += K_rownnz[dofid[k]];
    need += effIntBytes(nK) + effIntBytes(nb) + effCholAnalysisBytes(m, d, nb, kcap, /*np_con=*/0);
  }
  if (avail < need) {
    mj_freeStack(d);
    mj_warning(d, mjWARN_CNSTRFULL, d->narena);
    return;
  }
  int* K_colind = effInts(d, nK);
  int* perm = effInts(d, nb);
  mjd_flexStiff_assembleGen(m, d, K_rownnz, K_rowadr, K_colind, NULL, 0, 0, 1, 1, NULL, gen);
  effCovered(nv, nb, dofid, blk);
  mjEffCholPass pass;
  if (effCholBegin(m, d, nb, dofid, blk, K_rownnz, K_rowadr, K_colind, /*np_con=*/0, 1, perm,
                   &pass)) {
    for (int k=0; k < nb; k++) m->efmC_perm[perm[k]] = dofid[k];
  }
  mj_freeStack(d);
}


// numeric factorization by 3x3 vertex blocks: H = L'L backward elimination in place in L (the
// rows of a vertex are read before they are written, and only rows already factored are read)
static int effCholNumericBlocked(const mjEffChol* c, mjtNum* restrict L, mjtNum mindiag,
                                 mjtNum* restrict dense) {
  int nb = c->nb, n = c->n, rank = n;
  const int *restrict rowadr = c->L_rowadr, *restrict rownnz = c->L_rownnz;
  const int* restrict colind = c->L_colind;
  mjtNum* restrict d4 = dense;
  for (int p=nb-1; p >= 0; p--) {
    int r0 = 3*p, nob = rownnz[r0] - 1, used_dense = 0;
    const int* restrict ci = colind + rowadr[r0];
    mjtNum* restrict L0 = L + rowadr[r0];
    mjtNum* restrict L1 = L + rowadr[r0+1];
    mjtNum* restrict L2 = L + rowadr[r0+2];
    mjtNum* restrict La[3] = {L0, L1, L2};
    mjtNum d00 = L0[nob], d10 = L1[nob], d11 = L1[nob+1];
    mjtNum d20 = L2[nob], d21 = L2[nob+1], d22 = L2[nob+2];
    for (int k=c->BT_adr[p]; k < c->BT_adr[p+1]; k++) {
      int qrow = 3*c->BT_row[k], off = c->BT_off[k];
      const mjtNum* restrict Q0 = L + rowadr[qrow];
      const mjtNum* restrict Q1 = L + rowadr[qrow+1];
      const mjtNum* restrict Q2 = L + rowadr[qrow+2];
      const int* restrict qci = colind + rowadr[qrow];
      mjtNum l00 = Q0[off], l01 = Q0[off+1], l02 = Q0[off+2];
      mjtNum l10 = Q1[off], l11 = Q1[off+1], l12 = Q1[off+2];
      mjtNum l20 = Q2[off], l21 = Q2[off+1], l22 = Q2[off+2];
      if (!used_dense && (!off || qci[0] == ci[nob-off])) {
        mjtNum4 v00 = v4_splat(l00), v10 = v4_splat(l10), v20 = v4_splat(l20);
        mjtNum4 v01 = v4_splat(l01), v11 = v4_splat(l11), v21 = v4_splat(l21);
        mjtNum4 v02 = v4_splat(l02), v12 = v4_splat(l12), v22 = v4_splat(l22);
        int dst_off = nob - off;
        mjtNum* restrict D0 = L0 + dst_off;
        mjtNum* restrict D1 = L1 + dst_off;
        mjtNum* restrict D2 = L2 + dst_off;
        int i = 0;
        for (; i + 4 <= off; i += 4) {
          mjtNum4 y0 = v4_load(Q0 + i), y1 = v4_load(Q1 + i), y2 = v4_load(Q2 + i);
          mjtNum4 s0 = v4_add(v4_add(v4_mul(v00, y0), v4_mul(v10, y1)), v4_mul(v20, y2));
          mjtNum4 s1 = v4_add(v4_add(v4_mul(v01, y0), v4_mul(v11, y1)), v4_mul(v21, y2));
          mjtNum4 s2 = v4_add(v4_add(v4_mul(v02, y0), v4_mul(v12, y1)), v4_mul(v22, y2));
          v4_store(D0 + i, v4_sub(v4_load(D0 + i), s0));
          v4_store(D1 + i, v4_sub(v4_load(D1 + i), s1));
          v4_store(D2 + i, v4_sub(v4_load(D2 + i), s2));
        }
        for (; i < off; i++) {
          mjtNum y0 = Q0[i], y1 = Q1[i], y2 = Q2[i];
          D0[i] -= l00*y0 + l10*y1 + l20*y2;
          D1[i] -= l01*y0 + l11*y1 + l21*y2;
          D2[i] -= l02*y0 + l12*y1 + l22*y2;
        }
      } else {
        if (!used_dense) {
          used_dense = 1;
          for (int i=0; i < nob; i += 3) {
            mjtNum* restrict dd = d4 + 4*ci[i];
            v4_store(dd + 0, v4_set(L0[i],   L1[i],   L2[i],   0));
            v4_store(dd + 4, v4_set(L0[i+1], L1[i+1], L2[i+1], 0));
            v4_store(dd + 8, v4_set(L0[i+2], L1[i+2], L2[i+2], 0));
          }
        }
        mjtNum4 lc0 = v4_set(l00, l01, l02, 0);
        mjtNum4 lc1 = v4_set(l10, l11, l12, 0);
        mjtNum4 lc2 = v4_set(l20, l21, l22, 0);
        for (int i=0; i < off; i += 3) {
          mjtNum* restrict dd = d4 + 4*qci[i];
          mjtNum4 s0 = v4_add(v4_add(v4_mul(lc0, v4_splat(Q0[i])),
                                     v4_mul(lc1, v4_splat(Q1[i]))),
                              v4_mul(lc2, v4_splat(Q2[i])));
          mjtNum4 s1 = v4_add(v4_add(v4_mul(lc0, v4_splat(Q0[i+1])),
                                     v4_mul(lc1, v4_splat(Q1[i+1]))),
                              v4_mul(lc2, v4_splat(Q2[i+1])));
          mjtNum4 s2 = v4_add(v4_add(v4_mul(lc0, v4_splat(Q0[i+2])),
                                     v4_mul(lc1, v4_splat(Q1[i+2]))),
                              v4_mul(lc2, v4_splat(Q2[i+2])));
          v4_store(dd + 0, v4_sub(v4_load(dd + 0), s0));
          v4_store(dd + 4, v4_sub(v4_load(dd + 4), s1));
          v4_store(dd + 8, v4_sub(v4_load(dd + 8), s2));
        }
      }
      d00 -= l00*l00 + l10*l10 + l20*l20;
      d10 -= l01*l00 + l11*l10 + l21*l20;
      d20 -= l02*l00 + l12*l10 + l22*l20;
      d11 -= l01*l01 + l11*l11 + l21*l21;
      d21 -= l02*l01 + l12*l11 + l22*l21;
      d22 -= l02*l02 + l12*l12 + l22*l22;
    }
    if (used_dense) {
      mjtNum4 z = v4_splat(0);
      for (int i=0; i < nob; i += 3) {
        mjtNum* restrict dd = d4 + 4*ci[i];
        L0[i]   = dd[0]; L1[i]   = dd[1]; L2[i]   = dd[2];
        L0[i+1] = dd[4]; L1[i+1] = dd[5]; L2[i+1] = dd[6];
        L0[i+2] = dd[8]; L1[i+2] = dd[9]; L2[i+2] = dd[10];
        v4_store(dd + 0, z);
        v4_store(dd + 4, z);
        v4_store(dd + 8, z);
      }
    }
    L0[nob] = d00;
    L1[nob] = d10;
    L1[nob+1] = d11;
    L2[nob] = d20;
    L2[nob+1] = d21;
    L2[nob+2] = d22;
    for (int a=2; a >= 0; a--) {
      mjtNum* restrict Ra = La[a];
      mjtNum diag = Ra[nob+a];
      int deficient = diag < mindiag;
      if (deficient) {
        diag = mindiag;
        rank--;
      }
      mjtNum Lrr = mju_sqrt(diag), inv = 1 / Lrr;
      int len = nob + a;
      if (deficient) {
        mju_zero(Ra, len);
      } else {
        mjtNum4 vinv = v4_splat(inv);
        int i = 0;
        for (; i + 4 <= len; i += 4) {
          v4_store(Ra + i, v4_mul(v4_load(Ra + i), vinv));
        }
        for (; i < len; i++) Ra[i] *= inv;
      }
      Ra[nob+a] = Lrr;
      for (int e=0; e < a; e++) {
        mjtNum le = Ra[nob+e];
        if (!le) continue;
        mjtNum* restrict Re = La[e];
        mjtNum4 vle = v4_splat(le);
        int elen = nob + e + 1;
        int i = 0;
        for (; i + 4 <= elen; i += 4) {
          v4_store(Re + i, v4_sub(v4_load(Re + i), v4_mul(vle, v4_load(Ra + i))));
        }
        for (; i < elen; i++) Re[i] -= le * Ra[i];
      }
    }
  }
  return rank;
}


// assemble the covered block of M + K into values, in the factor's pattern, and factor it in
// place. A K block B_kq is exact where the factor has a block for the pair (an allowed pair or
// fill); where it has none, B_kq is dropped and replaced by its absolute row sums on the diagonal
// of k and its absolute column sums on that of q, which keeps the dropped part [D_r, -B; -B', D_c]
// diagonally dominant, so the assembled matrix stays positive definite and at least M + K
static void effCholFill(const mjModel* m, mjData* d, const mjEffChol* c, mjtNum* status,
                        mjtNum* values) {
  int nb = c->nb, n = c->n, nL = c->nL, nv = m->nv;
  mjtNum* H = values;
  *status = 0;
  mj_markStack(d);
  mju_zero(H, nL);
  mjtNum* scratch = mjSTACKALLOC(d, 4*n, mjtNum);
  mju_zero(scratch, 4*n);
  int* blk = effInts(d, nv);
  int* sc = effInts(d, 4*(size_t)nb);
  int *slot = sc, *qmark = sc + nb, *qlist = sc + 2*nb, *qpos = sc + 3*nb;
  effCovered(nv, nb, c->dofid, blk);
  for (int k=0; k < nb; k++) slot[k] = qmark[k] = -1;

  // the three rows of a covered triple share their column pattern, with a 3x3 block per
  // neighbor (mj_effMulAdd)
  const int* K_rowadr = d->efm_K_rowadr;
  for (int k=0; k < nb; k++) {
    int p = c->perm[k], i0 = c->dofid[k];
    const int* vc = c->L_colind + c->L_rowadr[3*p];
    int nvc = (c->L_rownnz[3*p] - 1) / 3, nq = 0;
    for (int i=0; i < nvc; i++) slot[vc[3*i]/3] = i;
    int ra[3], da[3];
    const mjtNum* Kv[3];
    for (int a=0; a < 3; a++) {
      ra[a] = c->L_rowadr[3*p+a];
      da[a] = ra[a] + 3*nvc;
      Kv[a] = d->efm_K_val + K_rowadr[i0+a];
    }
    const int* ci = d->efm_K_colind + K_rowadr[i0];
    int rownnz = d->efm_K_rownnz[i0];
    for (int j=0; j < rownnz; ) {
      int q = blk[ci[j]];
      if (q < 0) {
        j++;
        continue;
      }
      if (q == k) {
        for (int a=0; a < 3; a++) {
          for (int b=0; b <= a; b++) H[da[a]+b] += Kv[a][j+b];
        }
        j += 3;
        continue;
      }

      // each pair is taken from the row of the vertex eliminated first (the larger perm)
      int pq = c->perm[q];
      if (pq > p) {
        j += 3;
        continue;
      }
      int s = slot[pq];
      if (s >= 0) {
        for (int a=0; a < 3; a++) {
          mjtNum* h = H + ra[a] + 3*s;
          h[0] += Kv[a][j];
          h[1] += Kv[a][j+1];
          h[2] += Kv[a][j+2];
        }
      } else {
        if (qmark[q] != k) {
          qmark[q] = k;
          qlist[nq] = q;
          qpos[q] = nq++;
        }
        mjtNum* acc = scratch + 6*qpos[q];
        for (int a=0; a < 3; a++) {
          for (int b=0; b < 3; b++) {
            mjtNum av = mju_abs(Kv[a][j+b]);
            acc[a] += av;
            acc[3+b] += av;
          }
        }
      }
      j += 3;
    }
    for (int a=0; a < 3; a++) {
      int i = i0 + a;
      for (int j=m->M_rowadr[i]; j < m->M_rowadr[i] + m->M_rownnz[i]; j++) {
        int col = m->M_colind[j];
        if (col >= i0) {
          H[da[a]+col-i0] += d->M[j] + (d->efm_fluid ? d->efm_fluid[j] : 0);
        }
      }
      if (d->efm_diag) {
        H[da[a]+a] += d->efm_diag[i];
      }
    }
    for (int i=0; i < nvc; i++) slot[vc[3*i]/3] = -1;
    for (int idx=0; idx < nq; idx++) {
      int pk = 3*p, pq = 3*c->perm[qlist[idx]];
      mjtNum* acc = scratch + 6*idx;
      for (int a=0; a < 3; a++) {
        H[c->L_rowadr[pk+a] + c->L_rownnz[pk+a] - 1] += acc[a];
        H[c->L_rowadr[pq+a] + c->L_rownnz[pq+a] - 1] += acc[3+a];
      }
    }
    mju_zero(scratch, 6*nq);
  }

  // scatter single-dof tendon and actuator diagonal stiffness onto covered triples
  for (int t=0; t < d->nefmT; t++) {
    mjtNum s = d->efm_ts[t];
    int i = d->efm_tid[t];
    if (!s || m->ten_J_rownnz[i] != 1) {
      continue;
    }
    int j = m->ten_J_rowadr[i];
    int dof = m->ten_J_colind[j], k = blk[dof];
    if (k >= 0) {
      int row = 3*c->perm[k] + (dof - c->dofid[k]);
      H[c->L_rowadr[row] + c->L_rownnz[row] - 1] += s * d->ten_J[j] * d->ten_J[j];
    }
  }
  for (int t=0; t < d->nefmA; t++) {
    mjtNum s = d->efm_as[t];
    if (!s) {
      continue;
    }
    int i = d->efm_aid[t];
    int oadr = m->actuator_outadr[i];
    for (int m_out=0; m_out < m->actuator_outnum[i]; m_out++) {
      int r = oadr + m_out;
      if (d->moment_rownnz[r] != 1) {
        continue;
      }
      int j = d->moment_rowadr[r];
      int dof = d->moment_colind[j], k = blk[dof];
      if (k >= 0) {
        int row = 3*c->perm[k] + (dof - c->dofid[k]);
        H[c->L_rowadr[row] + c->L_rownnz[row] - 1] +=
            s * d->actuator_moment[j] * d->actuator_moment[j];
      }
    }
  }

  // scatter metric contact rank-1 terms (scale * row' * row) on covered triples
  if (d->nefmcon) {
    for (int k=0; k < nb; k++) qmark[k] = -1;
    for (int adr=0, cid=0; adr < d->nefmcon; cid++) {
      int nnz = d->efm_con_ind[adr];
      mjtNum scale = d->efm_con_val[adr];
      const int* ci = d->efm_con_ind + adr + 2;
      const mjtNum* rv = d->efm_con_val + adr + 2;
      adr += 2 + nnz;
      if (scale <= 0) {
        continue;
      }
      int mvert = 0, all_cov = 1;
      for (int a=0; a < nnz; a++) {
        int dof = ci[a], k = blk[dof];
        if (k < 0) {
          all_cov = 0;
          break;
        }
        int u;
        if (qmark[k] != cid) {
          qmark[k] = cid;
          qpos[k] = u = mvert++;
          qlist[u] = k;
          scratch[3*u] = scratch[3*u+1] = scratch[3*u+2] = 0;
        } else {
          u = qpos[k];
        }
        scratch[3*u+(dof-c->dofid[k])] += rv[a];
      }
      if (!all_cov) {
        mju_zero(scratch, 3*mvert);
        continue;
      }
      for (int u=0; u < mvert; u++) {
        int ku = qlist[u], pu = c->perm[ku];
        const mjtNum* wu = scratch + 3*u;
        mjtNum su0 = scale*wu[0], su1 = scale*wu[1], su2 = scale*wu[2];
        int nob = c->L_rownnz[3*pu] - 1;
        H[c->L_rowadr[3*pu]+nob]     += su0 * wu[0];
        H[c->L_rowadr[3*pu+1]+nob]   += su1 * wu[0];
        H[c->L_rowadr[3*pu+1]+nob+1] += su1 * wu[1];
        H[c->L_rowadr[3*pu+2]+nob]   += su2 * wu[0];
        H[c->L_rowadr[3*pu+2]+nob+1] += su2 * wu[1];
        H[c->L_rowadr[3*pu+2]+nob+2] += su2 * wu[2];
        for (int v=0; v < u; v++) {
          int kv = qlist[v], pv = c->perm[kv];
          int ph, pl;
          const mjtNum *wh, *wl;
          if (pu > pv) {
            ph = pu; pl = pv; wh = wu; wl = scratch + 3*v;
          } else {
            ph = pv; pl = pu; wh = scratch + 3*v; wl = wu;
          }
          const int* vc = c->L_colind + c->L_rowadr[3*ph];
          int nvc = (c->L_rownnz[3*ph] - 1) / 3;
          int lo = 0, hi = nvc;
          while (lo < hi) {
            int mid = (lo + hi) >> 1;
            if (vc[3*mid] < 3*pl) lo = mid + 1;
            else hi = mid;
          }
          if (lo < nvc && vc[3*lo] == 3*pl) {
            mjtNum* h0 = H + c->L_rowadr[3*ph] + 3*lo;
            mjtNum* h1 = H + c->L_rowadr[3*ph+1] + 3*lo;
            mjtNum* h2 = H + c->L_rowadr[3*ph+2] + 3*lo;
            mjtNum sh0 = scale*wh[0], sh1 = scale*wh[1], sh2 = scale*wh[2];
            h0[0] += sh0*wl[0]; h0[1] += sh0*wl[1]; h0[2] += sh0*wl[2];
            h1[0] += sh1*wl[0]; h1[1] += sh1*wl[1]; h1[2] += sh1*wl[2];
            h2[0] += sh2*wl[0]; h2[1] += sh2*wl[1]; h2[2] += sh2*wl[2];
          }
        }
      }
      mju_zero(scratch, 3*mvert);
    }
  }
  mjtNum maxdiag = 0;
  for (int r=0; r < n; r++) {
    maxdiag = mju_max(maxdiag, H[c->L_rowadr[r]+c->L_rownnz[r]-1]);
  }
  if (effCholNumericBlocked(c, H, mju_max(mjMINVAL, EFF_CHOL_PIVOT*maxdiag), scratch) == n) {
    *status = 1;
  }
  mj_freeStack(d);
}

static int effCholCanReserve(const mjModel* m, const mjData* d) {
  return d->nefmK > 0 && d->nefmdof > 0 && d->efm_dofid != NULL && m->nflexedge > 0 &&
         !effCholReserved(d) && !effCholFailed(d) && !mj_isIPC(m) &&
         effCholApplies(m, d, d->nefmdof, d->efm_dofid);
}

static void effCholMarkFailed(mjData* d) {
  if (d->nefmL > EFF_HDR && d->efm_L[0] == EFF_ISLAND_TAG) {
    int* A = (int*)(d->efm_L + EFF_HDR);
    A[2] |= EFF_ISLAND_NOCHOL_BIT;
    return;
  }
  if (d->nefmL == EFF_HDR && d->efm_L[0] == EFF_NOMF_TAG) {
    d->efm_L[0] = EFF_CHOL_FAILED_NOMF;
    return;
  }
  if (d->nefmL == 0 && mj_stackBytesAvailable(d) >= effNumBytes(EFF_HDR)) {
    mjtNum* p = (mjtNum*)mj_arenaAllocByte(d, sizeof(mjtNum)*EFF_HDR, _Alignof(mjtNum));
    if (p) {
      p[0] = EFF_CHOL_FAILED;
      d->efm_L = p;
      d->nefmL = EFF_HDR;
    }
  }
}

static mjtNum* effCholReserve(const mjModel* m, mjData* d, int nb, const int* dofid,
                              size_t extra_headroom, int* ntail);

static void effCholEnsure(const mjModel* m, mjData* d) {
  if (d->threadlock) {
    return;
  }
  if (!effCholReserved(d)) {
    if (!effCholCanReserve(m, d)) {
      return;
    }
    int nb = d->nefmdof, nv = m->nv, ntail = 0;
    size_t extra = mj_stackFrameBytes() + 4*effNumBytes((size_t)nv) +
                   mjMAX(mj_stackFrameBytes() + 2*effNumBytes(3*(size_t)nb),
                         mj_effMulAddScratch(m, d));
    mjtNum* B = effCholReserve(m, d, nb, d->efm_dofid, extra, &ntail);
    if (!B) {
      effCholMarkFailed(d);
      return;
    }
    d->efm_L = B;
    d->nefmL = ntail;
  }
  if (d->efm_L[0] != EFF_CHOL_PENDING) {
    return;
  }
  d->efm_L[0] = 0;
  mjEffChol c;
  effCholStep(d, &c);
  if (mj_stackBytesAvailable(d) >= effCholFillBytes(&c, m->nv)) {
    effCholFill(m, d, &c, d->efm_L, effCholStepValues(d, &c));
  }
}


// solve (L'*L)*res = vec using the 3x3-blocked sparse factor L
static void effCholSolveBlocked(mjtNum* restrict res, const mjtNum* restrict L,
                                const mjtNum* restrict vec, const mjEffChol* restrict c) {
  int nb = c->nb;
  const int* restrict rowadr = c->L_rowadr;
  const int* restrict rownnz = c->L_rownnz;
  const int* restrict colind = c->L_colind;
  mju_copy(res, vec, 3*nb);
  for (int p=nb-1; p >= 0; p--) {
    int nob = rownnz[3*p] - 1;
    const mjtNum* restrict L0 = L + rowadr[3*p];
    const mjtNum* restrict L1 = L + rowadr[3*p+1];
    const mjtNum* restrict L2 = L + rowadr[3*p+2];
    mjtNum* r = res + 3*p;
    mjtNum x2 = r[2] / L2[nob+2];
    mjtNum x1 = (r[1] - L2[nob+1]*x2) / L1[nob+1];
    mjtNum x0 = (r[0] - L2[nob]*x2 - L1[nob]*x1) / L0[nob];
    r[0] = x0;
    r[1] = x1;
    r[2] = x2;
    const int* restrict ci = colind + rowadr[3*p];
    for (int j=0; j < nob; j += 3) {
      mjtNum* rq = res + ci[j];
      rq[0] -= L0[j]*x0 + L1[j]*x1 + L2[j]*x2;
      rq[1] -= L0[j+1]*x0 + L1[j+1]*x1 + L2[j+1]*x2;
      rq[2] -= L0[j+2]*x0 + L1[j+2]*x1 + L2[j+2]*x2;
    }
  }
  for (int p=0; p < nb; p++) {
    int nob = rownnz[3*p] - 1;
    const mjtNum* restrict L0 = L + rowadr[3*p];
    const mjtNum* restrict L1 = L + rowadr[3*p+1];
    const mjtNum* restrict L2 = L + rowadr[3*p+2];
    const int* restrict ci = colind + rowadr[3*p];
    mjtNum s0 = 0, s1 = 0, s2 = 0;
    for (int j=0; j < nob; j += 3) {
      const mjtNum* rq = res + ci[j];
      mjtNum y0 = rq[0], y1 = rq[1], y2 = rq[2];
      s0 += L0[j]*y0 + L0[j+1]*y1 + L0[j+2]*y2;
      s1 += L1[j]*y0 + L1[j+1]*y1 + L1[j+2]*y2;
      s2 += L2[j]*y0 + L2[j+1]*y1 + L2[j+2]*y2;
    }
    mjtNum* r = res + 3*p;
    mjtNum x0 = (r[0] - s0) / L0[nob];
    mjtNum x1 = (r[1] - s1 - L1[nob]*x0) / L1[nob+1];
    mjtNum x2 = (r[2] - s2 - L2[nob]*x0 - L2[nob+1]*x1) / L2[nob+2];
    r[0] = x0;
    r[1] = x1;
    r[2] = x2;
  }
}


// gather rhs onto permuted covered triples, apply effCholSolveBlocked, and scatter into x
static void effCholApply(mjData* d, const mjEffChol* c, mjtNum* x, const mjtNum* rhs,
                         const mjtNum* Ls) {
  int nb = c->nb, n = c->n;
  mj_markStack(d);
  mjtNum* bc = mjSTACKALLOC(d, n, mjtNum);
  mjtNum* xc = mjSTACKALLOC(d, n, mjtNum);
  for (int k=0; k < nb; k++) {
    int i = c->dofid[k], p = 3*c->perm[k];
    bc[p] = rhs[i];
    bc[p+1] = rhs[i+1];
    bc[p+2] = rhs[i+2];
  }
  effCholSolveBlocked(xc, Ls, bc, c);
  for (int k=0; k < nb; k++) {
    int i = c->dofid[k], p = 3*c->perm[k];
    x[i] = xc[p];
    x[i+1] = xc[p+1];
    x[i+2] = xc[p+2];
  }
  mj_freeStack(d);
}


static int effMatrixFree(const mjModel* m, const mjData* d);

// analyse the step's efm_K (+ metric contact) pattern and allocate d->efm_L with the analysis
// and the factor; extra_headroom bytes are kept free after reservation for downstream stack frames
static mjtNum* effCholReserve(const mjModel* m, mjData* d, int nb, const int* dofid,
                              size_t extra_headroom, int* ntail) {
  *ntail = 0;
  if (!effCholApplies(m, d, nb, dofid)) {
    return NULL;
  }
  int nv = m->nv;
  size_t kcap = effCholKcap(d, nb, dofid);
  size_t avail = mj_stackBytesAvailable(d);
  size_t base_bytes = mj_stackFrameBytes() + effIntBytes(nv) + effIntBytes(nb);
  size_t count_bytes = d->nefmcon ? (mj_stackFrameBytes() + 2*effIntBytes(nb)) : 0;
  size_t sym_bytes = base_bytes + effCholAnalysisBytes(m, d, nb, kcap, /*np_con=*/0);
  if (avail < mjMAX(sym_bytes, base_bytes + count_bytes)) {
    mj_warning(d, mjWARN_CNSTRFULL, d->narena);
    return NULL;
  }
  mj_markStack(d);
  int* blk = effInts(d, nv);
  int* perm = effInts(d, nb);
  effCovered(nv, nb, dofid, blk);
  int np_con = 0;
  if (d->nefmcon) {
    mj_markStack(d);
    int* vmark = effInts(d, nb);
    int* vlist = effInts(d, nb);
    np_con = effCholContactPairs(m, d, blk, nb, vmark, vlist, NULL);
    mj_freeStack(d);
    if (np_con > 0) {
      size_t con_sym = base_bytes + effCholAnalysisBytes(m, d, nb, kcap, (size_t)np_con);
      if (avail < con_sym) {
        mj_freeStack(d);
        mj_warning(d, mjWARN_CNSTRFULL, d->narena);
        return NULL;
      }
    }
  }
  int pos = 0;
  for (int t=0; t < m->nefmCvert && m->efmC_perm[t] >= 0; t++) {
    int k = m->efmC_perm[t] < nv ? blk[m->efmC_perm[t]] : -1;
    if (k >= 0 && dofid[k] == m->efmC_perm[t]) {
      perm[k] = pos++;
    }
  }
  mjEffCholPass pass;
  int ok = (pos == nb) &&
           effCholBegin(m, d, nb, dofid, blk, d->efm_K_rownnz, d->efm_K_rowadr, d->efm_K_colind,
                        np_con, /*order=*/0, perm, &pass) &&
           pass.nfe;
  if (!ok) {
    mj_freeStack(d);
    return NULL;
  }
  size_t npack = effPackNums(nb, pass.nL);
  int tail = EFF_HDR + (int)npack + pass.nL;
  size_t tail_bytes = effNumBytes((size_t)tail);
  size_t need_res = effCholReserveBytes(nb, nv, pass.nL, npack);
  if (extra_headroom && tail_bytes + extra_headroom > need_res) {
    need_res = tail_bytes + extra_headroom;
  }
  if (avail < need_res || mj_stackBytesAvailable(d) < tail_bytes) {
    mj_freeStack(d);
    mj_warning(d, mjWARN_CNSTRFULL, d->narena);
    return NULL;
  }
  mjtNum* B = (mjtNum*)mj_arenaAllocByte(d, sizeof(mjtNum)*(size_t)tail, _Alignof(mjtNum));
  if (!B) {
    mj_freeStack(d);
    mj_warning(d, mjWARN_CNSTRFULL, d->narena);
    return NULL;
  }
  B[0] = EFF_CHOL_PENDING;
  int* A = (int*)(B + EFF_HDR);
  A[0] = pass.nL | (effMatrixFree(m, d) ? EFF_CHOL_MF_BIT : 0);
  mjEffChol c;
  effPackLayout(A, nb, dofid, &c);
  memcpy(c.perm, perm, sizeof(int)*nb);
  effCholFinish(&pass, &c);
  mj_freeStack(d);
  *ntail = tail;
  return B;
}

static int effCholReady(const mjModel* m, mjData* d, mjEffChol* cs) {
  if (d->threadlock) {
    if (!effCholReserved(d) || d->efm_L[0] != 1) {
      return 0;
    }
  } else {
    effCholEnsure(m, d);
    if (!effCholReserved(d) || d->efm_L[0] != 1) {
      return 0;
    }
  }
  effCholStep(d, cs);
  if (mj_stackBytesAvailable(d) < mj_stackFrameBytes() + 2*effNumBytes(cs->n)) {
    return 0;
  }
  return 1;
}

static int effCholSolve(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b, int flg_chol) {
  mjEffChol cs;
  if (!flg_chol || !effCholReady(m, d, &cs)) {
    return 0;
  }
  effCholApply(d, &cs, x, b, effCholStepValues(d, &cs));
  return 1;
}


// Record the covered vertex triples (d->efm_dofid, d->nefmdof) of the flex part of (M + K).
// Under IPC, eagerly reserve the sparse Cholesky factor before mj_ipc takes ownership of the arena
// tail; otherwise defer effCholReserve lazily until effCholEnsure is first invoked.
static void effBlocks(const mjModel* m, mjData* d) {
  int nv = m->nv;

  // covered dofs come in contiguous triples (the 3 slide dofs of one flex point), but the first
  // one need not be at a multiple of 3: any joint declared before the flex shifts them. Walk the
  // covered rows rather than striding the dof index, which would straddle point boundaries.
  int nb = effCoveredBlocks(m, nv, d->efm_K_rownnz, NULL);
  d->nefmdof = 0;
  int* adr = (int*) effAlloc(d, sizeof(int)*(nb > 0 ? nb : 1), _Alignof(int));
  effCoveredBlocks(m, nv, d->efm_K_rownnz, adr);
  int ntail = 0;
  mjtNum* B = NULL;
  if (mj_isIPC(m)) {
    B = effCholReserve(m, d, nb, adr, /*extra_headroom=*/0, &ntail);
  }
  d->efm_L = B;
  d->efm_dofid = adr;
  d->nefmdof = nb;
  d->nefmL = ntail;
}


static int flexIsland(const mjModel* m, const mjData* d, int f);

// find k in sorted dofid[*lo..nb) with dofid[k] == dof, advancing *lo; returns -1 if absent
static int effFindDof(const int* dofid, int nb, int dof, int* lo) {
  int l = *lo, h = nb;
  while (l < h) {
    int mid = (l + h) >> 1;
    if (dofid[mid] < dof) {
      l = mid + 1;
    } else {
      h = mid;
    }
  }
  *lo = l;
  return (l < nb && dofid[l] == dof) ? l : -1;
}


// size in mjtNum of packed dense Cholesky blocks for uncovered awake trees in scope
static int effTreeBlockSize(const mjModel* m, const mjData* d, int island) {
  int sleep_filter = (island < 0) && mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int ntree = (island >= 0) ? d->island_ntree[island] : m->ntree;
  const int* itree2tree = (island >= 0) ? d->map_itree2tree + d->island_itreeadr[island] : NULL;
  int cov_lo = 0, used = 0;
  for (int ti = 0; ti < ntree; ti++) {
    int t = itree2tree ? itree2tree[ti] : ti;
    int bn = m->tree_dofnum[t];
    if (bn <= 0 || bn > EFF_TREE_BLK_MAX) {
      continue;
    }
    if (sleep_filter && d->tree_awake[t] == 0) {
      continue;
    }
    int g0 = m->tree_dofadr[t];
    while (cov_lo < d->nefmdof && d->efm_dofid[cov_lo] < g0) {
      cov_lo++;
    }
    if (cov_lo < d->nefmdof && d->efm_dofid[cov_lo] < g0 + bn) {
      continue;
    }
    int need = 2 + bn*bn;
    if (used + need > EFF_TREE_BLK_CAP) {
      continue;
    }
    used += need;
  }
  return used;
}


// zero uncovered tree blocks stored in L[nv+1..] before the backbone mj_solveLD sweep
static void effTreeBlocksZero(mjtNum* x, const mjtNum* L, int nv) {
  int nblk = (int)L[nv];
  if (nblk <= 0) {
    return;
  }
  const mjtNum* p = L + nv + 1;
  for (int bi = 0; bi < nblk; bi++) {
    int loc0 = (int)p[0], bn = (int)p[1];
    mju_zero(x + loc0, bn);
    p += 2 + bn*bn;
  }
}


// apply factored dense tree blocks stored in L[nv+1..]
static void effTreeBlocksSolve(mjtNum* x, const mjtNum* rhs, const mjtNum* L, int nv) {
  int nblk = (int)L[nv];
  if (nblk <= 0) {
    return;
  }
  const mjtNum* p = L + nv + 1;
  for (int bi = 0; bi < nblk; bi++) {
    int loc0 = (int)p[0], bn = (int)p[1];
    mju_cholSolve(x + loc0, p + 2, rhs + loc0, bn);
    p += 2 + bn*bn;
  }
}


// length of the folded CG preconditioner buffer (per-dof diagonal for covered flex triples and
// 1D DER rod twist chains, plus packed Cholesky blocks for uncovered awake trees), 0 if none
int mj_effFoldDiagSize(const mjModel* m, const mjData* d, int island) {
  if (!d->efm_active) {
    return 0;
  }
  int has_cov = 0;
  if (d->nefmdof > 0) {
    if (island < 0) {
      has_cov = 1;
    } else {
      mjEffIsland isl;
      if (effIslandStep(d, &isl)) {
        has_cov = (isl.cov_adr[island] < isl.cov_adr[island+1]);
      } else {
        const int* idof2dof = d->map_idof2dof + d->island_idofadr[island];
        int inv = d->island_nv[island];
        for (int c = 0, lo = 0; c + 2 < inv; c++) {
          int i = idof2dof[c];
          if (d->efm_K_rownnz[i] > 0 && effFindDof(d->efm_dofid, d->nefmdof, i, &lo) >= 0) {
            has_cov = 1;
            break;
          }
        }
      }
    }
  }
  if (has_cov) {
    int ncol = (island >= 0) ? d->island_nv[island] : m->nv;
    return ncol + 1 + effTreeBlockSize(m, d, island);
  }
  int passive = !(mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER));
  if (!passive || !mj_effCouplings(m)) {
    return 0;
  }
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  for (int f = 0; f < m->nflex; f++) {
    if (m->flex_rigid[f] || !mj_rodHasTwist(m, f)) {
      continue;
    }
    if (island >= 0) {
      if (flexIsland(m, d, f) == island) {
        return d->island_nv[island] + 1;
      }
    } else if (!sleep_filter || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE) {
      return m->nv + 1;
    }
  }
  return 0;
}


// the twist dofs of 1D DER rod f lie on chain edges [*e0, *e1] (the clamped ends have none);
// returns 1 if each is a single-dof tree, so that effTwistSolve can solve the chain exactly
static int effTwistChain(const mjModel* m, int f, int* e0, int* e1) {
  int nhinge = (int)m->flex_bending[m->flex_bendingadr[f]];
  *e0 = -1;
  *e1 = -2;
  for (int e = 0; e <= nhinge; e++) {
    int dof = mj_rodChainTwistDof(m, f, e);
    if (dof < 0) {
      if (*e0 >= 0 && *e1 < *e0) {
        *e1 = e - 1;
      }
      continue;
    }
    if (*e1 >= *e0 && *e0 >= 0) {
      return 0;   // a gap in the chain
    }
    if (*e0 < 0) {
      *e0 = e;
    }
    if (m->M_rownnz[dof] != 1 || m->tree_dofnum[m->dof_treeid[dof]] != 1) {
      return 0;
    }
  }
  if (*e0 < 0) {
    return 0;
  }
  if (*e1 < *e0) {
    *e1 = nhinge;
  }
  return 1;
}


// exact O(nedge) symmetric tridiagonal LDL^T solve on 1D DER rod twist chains (island < 0: global)
static void effTwistSolve(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* rhs, int island,
                          const mjtNum* tw_diag) {
  int passive = !(mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER));
  if (!passive || !mj_effCouplings(m) || !d->efm_sdiag) {
    return;
  }
  mjtNum h_dt = m->opt.timestep;
  mjtNum s1 = mjDISABLED(mjDSBL_SPRING) ? 0 : h_dt*h_dt;
  mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h_dt;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int idofadr = (island >= 0) ? d->island_idofadr[island] : 0;

  for (int f = 0; f < m->nflex; f++) {
    if (m->flex_rigid[f] || !mj_rodHasTwist(m, f)) {
      continue;
    }
    if (island >= 0) {
      if (flexIsland(m, d, f) != island) {
        continue;
      }
    } else if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
      continue;
    }

    mjtNum scale_f = s1 + s2 * mj_effFlexDamping(m, f);
    const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
    int nhinge = (int)b[0];
    if (scale_f <= 0 || nhinge <= 0) {
      continue;
    }
    int e_start, e_end;
    if (!effTwistChain(m, f, &e_start, &e_end)) {
      continue;
    }
    int ntw = e_end - e_start + 1;

    size_t req = mj_stackFrameBytes() + mj_stackBytes(sizeof(int)*(size_t)ntw, _Alignof(int)) +
                 2*mj_stackBytes(sizeof(mjtNum)*(size_t)ntw, _Alignof(mjtNum)) +
                 (ntw > 1 ? mj_stackBytes(sizeof(mjtNum)*(size_t)(ntw - 1), _Alignof(mjtNum)) : 0);
    if (mj_stackBytesAvailable(d) < req) {
      continue;
    }
    mj_markStack(d);
    int* dofs = mjSTACKALLOC(d, ntw, int);
    mjtNum* diag = mjSTACKALLOC(d, ntw, mjtNum);
    mjtNum* off = (ntw > 1) ? mjSTACKALLOC(d, ntw - 1, mjtNum) : NULL;
    mjtNum* z = mjSTACKALLOC(d, ntw, mjtNum);
    int valid = 1;
    for (int k = 0; k < ntw; k++) {
      int dof = mj_rodChainTwistDof(m, f, e_start + k);
      if (island >= 0) {
        int lidof = d->map_dof2idof[dof] - idofadr;
        if (lidof < 0 || lidof >= d->island_nv[island]) {
          valid = 0;
          break;
        }
        dofs[k] = lidof;
        z[k] = rhs[lidof];
      } else {
        dofs[k] = dof;
        z[k] = rhs[dof];
      }
      int mdiag = m->M_rowadr[dof];
      mjtNum d_extra = tw_diag ? tw_diag[dofs[k]] : 0;
      diag[k] = mju_max(mjMINVAL, d->M[mdiag] + d->efm_sdiag[dof] + d_extra);
    }
    if (valid) {
      for (int k = 0; k < ntw - 1; k++) {
        int dof0, dof1;
        off[k] = -effTwistHinge(m, f, e_start + k, s1, s2, &dof0, &dof1);
      }
      for (int k = 0; k < ntw - 1; k++) {
        mjtNum lk = off[k] / diag[k];
        off[k] = lk;
        diag[k+1] = mju_max(mjMINVAL, diag[k+1] - lk * lk * diag[k]);
        z[k+1] -= lk * z[k];
      }
      z[ntw-1] /= diag[ntw-1];
      for (int k = ntw - 2; k >= 0; k--) {
        z[k] = z[k] / diag[k] - off[k] * z[k+1];
      }
      for (int k = 0; k < ntw; k++) {
        x[dofs[k]] = z[k];
      }
    }
    mj_freeStack(d);
  }
}


// L: folded per-dof diagonal (mj_effPrecFold), or NULL; flg_chol=0 suppresses lazy effChol lookup
static void effBlockApply(const mjModel* m, mjData* d, const mjtNum* L, mjtNum* x,
                          const mjtNum* b, int flg_chol) {
  int nv = m->nv;

  // every dof a covered triple: folded diagonal (CG) or sparse factor (1D/2D) is the whole
  // preconditioner
  if (3*d->nefmdof == nv) {
    if (L) {
      int sleep_dof = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
      if (sleep_dof) {
        for (int k = 0; k < d->nefmdof; k++) {
          int i = d->efm_dofid[k];
          if (d->tree_awake[m->dof_treeid[i]] == 0) {
            mju_zero3(x + i);
          } else {
            x[i]   = b[i]   * L[i];
            x[i+1] = b[i+1] * L[i+1];
            x[i+2] = b[i+2] * L[i+2];
          }
        }
      } else {
        for (int r = 0; r < nv; r++) {
          x[r] = b[r] * L[r];
        }
      }
      return;
    }
    if (effCholSolve(m, d, x, b, flg_chol)) {
      return;
    }
  }
  int need_stack = (x == b);
  if (need_stack) {
    mj_markStack(d);
  }
  const mjtNum* rhs = b;
  if (x == b) {
    mjtNum* buf = mjSTACKALLOC(d, nv, mjtNum);
    mju_copy(buf, b, nv);   // b aliases x, which the sweep below overwrites
    rhs = buf;
  }
  mjEffChol cs;
  int use_chol = !L && flg_chol && effCholReady(m, d, &cs);
  int use_fold = (L != NULL) && (d->nefmdof > 0);

  // dofs no factor covers: backbone solve, using the qH backbone factor when diagonal
  // terms exist, else qLD. PCG requires symmetry, so dofs covered by L or effChol are
  // zeroed before the sweep
  mju_copy(x, rhs, nv);
  if (use_chol || use_fold) {
    for (int k = 0; k < d->nefmdof; k++) {
      mju_zero(x + d->efm_dofid[k], 3);
    }
    if (use_fold) {
      effTreeBlocksZero(x, L, nv);
    }
  }
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < nv;
  if (mj_effUseQH(d)) {
    mj_solveLD(x, d->qH, d->qHDiagInv, sleep_filter ? d->nv_awake : nv, 1,
               m->M_rownnz, m->M_rowadr, m->M_colind, sleep_filter ? d->dof_awake_ind : NULL);
    if (d->efm_sdiag) {
      effTwistSolve(m, d, x, rhs, -1, L);
    }
  } else {
    mj_solveLD(x, d->qLD, d->qLDiagInv, sleep_filter ? d->nv_awake : nv, 1,
               m->M_rownnz, m->M_rowadr, m->M_colind, sleep_filter ? d->dof_awake_ind : NULL);
  }

  // folded per-dof diagonal (CG) or per-step sparse factor (1D rods and 2D flexes)
  if (use_fold) {
    int sleep_dof = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
    for (int k = 0; k < d->nefmdof; k++) {
      int i = d->efm_dofid[k];
      if (sleep_dof && d->tree_awake[m->dof_treeid[i]] == 0) {
        mju_zero3(x + i);
      } else {
        x[i]   = rhs[i]   * L[i];
        x[i+1] = rhs[i+1] * L[i+1];
        x[i+2] = rhs[i+2] * L[i+2];
      }
    }
    effTreeBlocksSolve(x, rhs, L, nv);
  } else if (use_chol) {
    effCholApply(d, &cs, x, rhs, effCholStepValues(d, &cs));
  }
  if (need_stack) {
    mj_freeStack(d);
  }
}


// forward 3x3-blocked scalar SGS sweep on covered triples: u = (D + L)^-1 * rhs
static void effBlk3Fwd(const mjData* d, int nb, const int* restrict dofid,
                       const int* restrict kdiag, const mjtNum* restrict invD,
                       mjtNum* restrict u, const mjtNum* restrict rhs) {
  const int *rowadr = d->efm_K_rowadr, *colind = d->efm_K_colind;
  const mjtNum* val = d->efm_K_val;
  for (int k=0; k < nb; k++) {
    int i = dofid[k], ra0 = rowadr[i], pos = kdiag[k];
    const int* ci = colind + ra0;
    const mjtNum *v0 = val + ra0, *v1 = val + rowadr[i+1], *v2 = val + rowadr[i+2];
    mjtNum s0 = 0, s1 = 0, s2 = 0;
    for (int j=0; j < pos; j += 3) {
      const mjtNum* uc = u + ci[j];
      mjtNum u0 = uc[0], u1 = uc[1], u2 = uc[2];
      s0 += v0[j]*u0 + v0[j+1]*u1 + v0[j+2]*u2;
      s1 += v1[j]*u0 + v1[j+1]*u1 + v1[j+2]*u2;
      s2 += v2[j]*u0 + v2[j+1]*u1 + v2[j+2]*u2;
    }
    mjtNum u0 = (rhs[i] - s0) * invD[i];
    mjtNum u1 = (rhs[i+1] - s1 - v1[pos]*u0) * invD[i+1];
    mjtNum u2 = (rhs[i+2] - s2 - v2[pos]*u0 - v2[pos+1]*u1) * invD[i+2];
    u[i]   = u0;
    u[i+1] = u1;
    u[i+2] = u2;
  }
}


// true residual r = (D + L)*rt on covered triples
static void effBlk3Ert(const mjData* d, int nb, const int* restrict dofid,
                       const int* restrict kdiag, const mjtNum* restrict D,
                       mjtNum* restrict r, const mjtNum* restrict rt) {
  const int *rowadr = d->efm_K_rowadr, *colind = d->efm_K_colind;
  const mjtNum* val = d->efm_K_val;
  for (int k=0; k < nb; k++) {
    int i = dofid[k], ra0 = rowadr[i], pos = kdiag[k];
    const int* ci = colind + ra0;
    const mjtNum *v0 = val + ra0, *v1 = val + rowadr[i+1], *v2 = val + rowadr[i+2];
    mjtNum s0 = 0, s1 = 0, s2 = 0;
    for (int j=0; j < pos; j += 3) {
      const mjtNum* rc = rt + ci[j];
      mjtNum r0 = rc[0], r1 = rc[1], r2 = rc[2];
      s0 += v0[j]*r0 + v0[j+1]*r1 + v0[j+2]*r2;
      s1 += v1[j]*r0 + v1[j+1]*r1 + v1[j+2]*r2;
      s2 += v2[j]*r0 + v2[j+1]*r1 + v2[j+2]*r2;
    }
    mjtNum r0 = rt[i], r1 = rt[i+1], r2 = rt[i+2];
    r[i]   = s0 + D[i]*r0;
    r[i+1] = s1 + v1[pos]*r0 + D[i+1]*r1;
    r[i+2] = s2 + v2[pos]*r0 + v2[pos+1]*r1 + D[i+2]*r2;
  }
}


// backward 3x3-blocked scalar SGS sweep on covered triples: t = (D + L^T)^-1 * p, w = p - Dsub*t
static void effBlk3Bwd(const mjData* d, int nb, const int* restrict dofid,
                       const int* restrict kdiag, const mjtNum* restrict invD,
                       const mjtNum* restrict Dsub, mjtNum* restrict t,
                       mjtNum* restrict w, const mjtNum* restrict p) {
  const int *rowadr = d->efm_K_rowadr, *rownnz = d->efm_K_rownnz, *colind = d->efm_K_colind;
  const mjtNum* val = d->efm_K_val;
  for (int k=nb-1; k >= 0; k--) {
    int i = dofid[k], ra0 = rowadr[i], nnz = rownnz[i], pos = kdiag[k];
    const int* ci = colind + ra0;
    const mjtNum *v0 = val + ra0, *v1 = val + rowadr[i+1], *v2 = val + rowadr[i+2];
    mjtNum s0 = 0, s1 = 0, s2 = 0;
    for (int j=nnz-3; j >= pos + 3; j -= 3) {
      const mjtNum* tc = t + ci[j];
      mjtNum t0 = tc[0], t1 = tc[1], t2 = tc[2];
      s0 += v0[j]*t0 + v0[j+1]*t1 + v0[j+2]*t2;
      s1 += v1[j]*t0 + v1[j+1]*t1 + v1[j+2]*t2;
      s2 += v2[j]*t0 + v2[j+1]*t1 + v2[j+2]*t2;
    }
    mjtNum p0 = p[i], p1 = p[i+1], p2 = p[i+2];
    mjtNum t2 = (p2 - s2) * invD[i+2];
    mjtNum t1 = (p1 - s1 - v1[pos+2]*t2) * invD[i+1];
    mjtNum t0 = (p0 - s0 - v0[pos+1]*t1 - v0[pos+2]*t2) * invD[i];
    t[i]   = t0;
    t[i+1] = t1;
    t[i+2] = t2;
    w[i]   = p0 - Dsub[i]*t0;
    w[i+1] = p1 - Dsub[i+1]*t1;
    w[i+2] = p2 - Dsub[i+2]*t2;
  }
}


// half-solve dst = L_U^-T * D_U^-1 * src on uncovered trees U (dst may alias src)
static void effUncovFwd(const mjModel* m, const mjData* d, int nU, const int* restrict u_dofs,
                        const mjtNum* restrict invD, int sleep_filter, mjtNum* dst,
                        const mjtNum* src) {
  for (int idx=0; idx < nU; idx++) {
    int i = u_dofs[idx];
    dst[i] = src[i];
  }
  for (int idx=nU-1; idx >= 0; idx--) {
    int i = u_dofs[idx];
    if (sleep_filter && d->tree_awake[m->dof_treeid[i]] == 0) {
      continue;
    }
    int mstart = m->M_rowadr[i], mdiag = mstart + m->M_rownnz[i] - 1;
    mjtNum vi = dst[i];
    if (mstart < mdiag && vi) {
      for (int a=mstart; a < mdiag; a++) {
        dst[m->M_colind[a]] -= d->qH[a] * vi;
      }
    }
  }
  for (int idx=0; idx < nU; idx++) {
    int i = u_dofs[idx];
    dst[i] *= invD[i];
  }
}


// solve (M + B) x = r_io by split-preconditioned CG using symmetric Gauss-Seidel (w=1) with
// Eisenstat's trick on standalone 3-dof flex triples (d->efm_dofid) and exact qH LDL^T on
// remaining trees (set U). Reuses d->efm_K in place with zero extra factor memory; non-CSR
// couplings (rank-1 tendons/actuators/contacts/twist, matrix-free flexes) are applied outside the
// split. On entry r_io holds b and x is zero; on return 1, x holds the solution, *capped is
// cleared on convergence or breakdown, and r_io holds the true residual b - A*x whenever *capped
// remains set or convergence was checked (not recomputed on early breakdown). flex_sleep and
// flex_awake match effMulAdd. Returns 0 if not applicable or stack is insufficient (caller falls
// back to standard PCG).
static int effSolveSGS(const mjModel* m, mjData* d, mjtNum* x, mjtNum* r_io, mjtNum bn,
                       mjtNum tol, int* capped, int flex_sleep, const mjtByte* flex_awake) {
  int nv = m->nv, nb = d->nefmdof;
  if (!nb || efmGeneralCSR(d)) {
    return 0;
  }
  mjEffRank1Iter it_ext = {0};
  mjEffRank1 e_ext;
  size_t mf_scratch = mj_effMulAddScratch(m, d);
  int has_rank1 = mj_effRank1Next(m, d, &it_ext, &e_ext, /*flg_contact=*/1);
  int has_mf = flex_sleep >= 0 && mf_scratch > 0;
  int nU_max = nv - 3*nb;
  size_t need = mj_stackFrameBytes() + 8*effNumBytes(nv) + effIntBytes(nb) + effIntBytes(nU_max) +
                mj_stackBytes(sizeof(mjtByte)*(size_t)nv, _Alignof(mjtByte)) + mf_scratch;
  if (mj_stackBytesAvailable(d) < need) {
    return 0;
  }

  mj_markStack(d);
  const int* dofid = d->efm_dofid;
  const int *K_rowadr = d->efm_K_rowadr, *K_rownnz = d->efm_K_rownnz;
  const int* K_colind = d->efm_K_colind;
  const mjtNum* K_val = d->efm_K_val;
  mjtByte* in_C = mjSTACKALLOC(d, nv, mjtByte);
  memset(in_C, 0, sizeof(mjtByte)*(size_t)nv);
  int* kdiag = effInts(d, nb);

  // verify standalone 3-dof triples (decoupled from U, diagonal M + efm_fluid) and locate diagonal
  for (int k=0; k < nb; k++) {
    int i = dofid[k];
    if (m->tree_dofnum[m->dof_treeid[i]] != 3) {
      mj_freeStack(d);
      return 0;
    }
    for (int r=0; r < 3; r++) {
      int mstart = m->M_rowadr[i+r], mdiag = mstart + m->M_rownnz[i+r] - 1;
      for (int a=mstart; a < mdiag; a++) {
        if (d->M[a] != 0 || (d->efm_fluid && d->efm_fluid[a] != 0)) {
          mj_freeStack(d);
          return 0;
        }
      }
    }
    int nnz = K_rownnz[i];
    const int* ci = K_colind + K_rowadr[i];
    int lo = 0, hi = nnz / 3;
    while (lo < hi) {
      int mid = (lo + hi) >> 1;
      if (ci[3*mid] < i) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    int pos = 3*lo;
    if (pos + 2 >= nnz || ci[pos] != i) {
      mj_freeStack(d);
      return 0;
    }
    kdiag[k] = pos;
    in_C[i] = in_C[i+1] = in_C[i+2] = 1;
  }
  int nU = 0;
  int* u_dofs = effInts(d, nU_max);
  if (nU_max > 0) {
    for (int i=0; i < nv; i++) {
      if (!in_C[i]) {
        u_dofs[nU++] = i;
      }
    }
  }
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < nv;

  mjtNum* rt   = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* p    = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* t    = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* w    = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* q    = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* D    = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* invD = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* Dsub = mjSTACKALLOC(d, nv, mjtNum);

  // fold non-contact rank-1 diagonals into D, invD, Dsub = 2*D - D0 on covered triples
  // (metric contacts stay outside the split, matching qH in mj_effActuation: folding their
  // rank-1 outer-product diagonals without off-diagonals crushes orthogonal-mode eigenvalues)
  for (int k=0; k < nb; k++) {
    int i = dofid[k], pos = kdiag[k];
    for (int r=0; r < 3; r++) {
      int row = i + r, mdiag = m->M_rowadr[row] + m->M_rownnz[row] - 1;
      mjtNum diag_df = (d->efm_diag ? d->efm_diag[row] : 0) +
                       (d->efm_fluid ? d->efm_fluid[mdiag] : 0);
      mjtNum d0 = d->M[mdiag] + diag_df + K_val[K_rowadr[row] + pos + r];
      mjtNum extra = d->efm_sdiag ? mju_max(0, d->efm_sdiag[row] - diag_df) : 0;
      mjtNum di = mju_max(mjMINVAL, d0 + extra);
      D[row] = di;
      invD[row] = 1 / di;
      Dsub[row] = 2*di - d0;
    }
  }

  // uncovered trees U use exact qH factor L_U^T * D_U * L_U (E_U = L_U^T * D_U, E_U^T = D_U * L_U)
  for (int idx=0; idx < nU; idx++) {
    int i = u_dofs[idx];
    if (sleep_filter && d->tree_awake[m->dof_treeid[i]] == 0) {
      D[i] = 1;
      invD[i] = 1;
    } else {
      mjtNum inv = mju_max(mjMINVAL, d->qHDiagInv[i]);
      invD[i] = inv;
      D[i] = 1 / inv;
    }
  }

  // initial transformed residual rt = E^-1 * b
  effBlk3Fwd(d, nb, dofid, kdiag, invD, rt, r_io);
  if (nU > 0) {
    effUncovFwd(m, d, nU, u_dofs, invD, sleep_filter, rt, r_io);
  }

  // initial p = tilde_D * rt, rho = rt' * p
  mjtNum rho = 0;
  for (int i=0; i < nv; i++) {
    p[i] = D[i] * rt[i];
    rho += rt[i] * p[i];
  }
  mjtNum ratio = (rho > 0) ? (bn / rho) : 1;
  mjtNum rho_check = rho;

  for (int it=0; it < m->opt.iterations; it++) {
    // backward solve t = E^-T * p and Eisenstat RHS w = p - Dsub*t on C
    effBlk3Bwd(d, nb, dofid, kdiag, invD, Dsub, t, w, p);

    // uncovered trees U: t_U = L_U^-1 * D_U^-1 * p_U
    for (int idx=0; idx < nU; idx++) {
      int i = u_dofs[idx];
      w[i] = 0;
      if (sleep_filter && d->tree_awake[m->dof_treeid[i]] == 0) {
        t[i] = p[i];
        continue;
      }
      mjtNum ti = p[i] * invD[i];
      int mstart = m->M_rowadr[i], mdiag = mstart + m->M_rownnz[i] - 1;
      for (int a=mstart; a < mdiag; a++) {
        ti -= d->qH[a] * t[m->M_colind[a]];
      }
      t[i] = ti;
    }

    // non-CSR couplings on all dofs and (M + efm_fluid + efm_diag)*t on U
    if (has_rank1) {
      effMulAddRank1(m, d, w, t, /*flg_contact=*/1);
    }
    if (has_mf) {
      effMulAddMatrixFree(m, d, w, t, flex_sleep, flex_awake);
    }
    for (int idx=0; idx < nU; idx++) {
      int i = u_dofs[idx];
      int mstart = m->M_rowadr[i], mdiag = mstart + m->M_rownnz[i] - 1;
      mjtNum ti = t[i];
      mjtNum acc = (d->M[mdiag] + (d->efm_diag ? d->efm_diag[i] : 0) +
                    (d->efm_fluid ? d->efm_fluid[mdiag] : 0)) * ti;
      for (int a=mstart; a < mdiag; a++) {
        int c = m->M_colind[a];
        mjtNum mv = d->efm_fluid ? (d->M[a] + d->efm_fluid[a]) : d->M[a];
        acc += mv * t[c];
        w[c] += mv * ti;
      }
      w[i] += acc;
    }

    // forward solve u = E^-1 * w on C, and q_U = E_U^-1 * (A*t)_U on U
    effBlk3Fwd(d, nb, dofid, kdiag, invD, q, w);
    if (nU > 0) {
      effUncovFwd(m, d, nU, u_dofs, invD, sleep_filter, q, w);
    }

    // q = t + u on C, inner product pq = p'*q = t'*A*t
    for (int k=0; k < nb; k++) {
      int i = dofid[k];
      q[i]   += t[i];
      q[i+1] += t[i+1];
      q[i+2] += t[i+2];
    }
    mjtNum pq = mju_dot(p, q, nv);
    if (pq <= 0) {
      *capped = 0;
      break;
    }
    mjtNum alpha = rho / pq;
    mjtNum rho_new = 0;
    for (int i=0; i < nv; i++) {
      x[i] += alpha * t[i];
      mjtNum rti = rt[i] - alpha * q[i];
      rt[i] = rti;
      rho_new += D[i] * rti * rti;
    }
    if (rho_new <= 0) {
      *capped = 0;
      break;
    }

    // adaptive true-residual check: r = E*rt when rho_new nears tol or drops 100x in norm
    if (ratio * rho_new < 4 * tol || rho_new < (mjtNum)1e-4 * rho_check ||
        it + 1 == m->opt.iterations) {
      effBlk3Ert(d, nb, dofid, kdiag, D, r_io, rt);
      for (int idx=0; idx < nU; idx++) {
        int i = u_dofs[idx];
        mjtNum ri = D[i] * rt[i];
        r_io[i] = ri;
        if (sleep_filter && d->tree_awake[m->dof_treeid[i]] == 0) {
          continue;
        }
        int mstart = m->M_rowadr[i], mdiag = mstart + m->M_rownnz[i] - 1;
        if (mstart < mdiag && ri) {
          for (int a=mstart; a < mdiag; a++) {
            r_io[m->M_colind[a]] += d->qH[a] * ri;
          }
        }
      }
      mjtNum rr = mju_dot(r_io, r_io, nv);
      if (rr < tol) {
        *capped = 0;
        break;
      }
      ratio = rr / rho_new;
      rho_check = rho_new;
    }
    mjtNum beta = rho_new / rho;
    for (int i=0; i < nv; i++) {
      p[i] = D[i]*rt[i] + beta*p[i];
    }
    rho = rho_new;
  }

  mj_freeStack(d);
  return 1;
}


// stack bytes mj_effLower takes on an island of size nv with (nr1, nR) from mj_effLowerCap:
// nr1 counts multi-dof (nnz >= 2) rank-1 rows; when nr1 == 0, nR counts single-dof diagonal rows
size_t mj_effLowerScratch(int nv, int nr1, int nR) {
  if (nv <= 0 || !nR) {
    return 0;
  }
  if (!nr1) {
    return mj_stackFrameBytes() + effNumBytes((size_t)nv);
  }
  size_t n_int = 2*(size_t)nv + (size_t)(nr1 + 2) + 2*(size_t)nR;
  size_t n_num = 2*(size_t)nR + (size_t)nv;
  return mj_stackFrameBytes() + effIntBytes(n_int) + effNumBytes(n_num);
}


// upper bound on nonzeros in lower-triangular CSR of S (or M + S if flg_addM); writes multi-dof
// rank-1 row count, nonzero count (or single-dof count when nr1 == 0), and whether aggregated
// contact CSR is used into *nr1_out, *nR_out, and *flg_conK_out
int mj_effLowerCap(const mjModel* m, mjData* d, int island, int flg_addM,
                   int* nr1_out, int* nR_out, int* flg_conK_out) {
  int nv = island >= 0 ? d->island_nv[island] : m->nv;
  if (nv <= 0) {
    *nr1_out = 0;
    *nR_out = 0;
    *flg_conK_out = 0;
    return 0;
  }
  int idofadr = island >= 0 ? d->island_idofadr[island] : 0;
  const int* idof2dof = island >= 0 ? d->map_idof2dof + idofadr : NULL;
  mjEffConK ck;
  int use_conK = effConKReady(d, /*is_island=*/island >= 0, &ck);
  *flg_conK_out = use_conK;
  uint64_t max_tri = (uint64_t)nv * ((uint64_t)nv + 1) / 2;
  int nr1 = 0, nR = 0, n1 = 0;
  uint64_t tlow = 0;
  mjEffRank1Iter it = {0};
  mjEffRank1 e;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/!use_conK)) {
    if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
      continue;
    }
    if (e.nnz == 1) {
      n1++;
      continue;
    }
    nr1++;
    nR += e.nnz;
    uint64_t nnz = (uint64_t)e.nnz;
    tlow += nnz * (nnz - 1) / 2;  // strictly lower-triangular; diagonals counted in nv
  }
  if (tlow > max_tri) {
    tlow = max_tri;
  }
  *nr1_out = nr1;
  *nR_out = nr1 ? nR : n1;

  int kcap = d->nefmK / 2;
  if (island >= 0 && d->nefmK) {
    int ksum = 0;
    for (int i=0; i < nv; i++) {
      ksum += d->efm_K_rownnz[idof2dof[i]];
    }
    kcap = ksum / 2;
  }
  int m_offdiag = 0;
  if (flg_addM || d->efm_fluid) {
    if (island >= 0) {
      for (int i=0; i < nv; i++) {
        m_offdiag += m->M_rownnz[idof2dof[i]] - 1;
      }
    } else {
      m_offdiag = m->nC - nv;
    }
  }
  int conK_cap = 0;
  if (use_conK) {
    if (island >= 0) {
      for (int i=0; i < nv; i++) {
        conK_cap += ck.rownnz[idof2dof[i]];
      }
    } else {
      conK_cap = ck.nnz;
    }
  }
  uint64_t loose = (uint64_t)kcap + (uint64_t)conK_cap + tlow + (uint64_t)nv + (uint64_t)m_offdiag;
  if (loose > max_tri) {
    loose = max_tri;
  }
  int loose_int = loose > (uint64_t)INT_MAX ? INT_MAX : (int)loose;
  if (!nr1 || nR <= 0) {
    return loose_int;
  }

  // skip exact deduplication when the rank-1 off-diagonal slack costs no more stack than the
  // deduplication scratch itself (e.g. 2-dof rod torsion hinges); like the nr1 == 0 path above,
  // this intentionally leaves K/M/conK overlap undeduplicated
  uint64_t count_u = 3*(uint64_t)nv + ((uint64_t)nr1 + 1) + 2*(uint64_t)nR;
  if (tlow <= (count_u * sizeof(int)) / (sizeof(mjtNum) + sizeof(int))) {
    return loose_int;
  }

  // exact deduplicated lower-triangle count via sparse marker array when stack permits
  size_t avail = mj_stackBytesAvailable(d);
  size_t frame = mj_stackFrameBytes();
  if (avail <= frame || count_u > (uint64_t)((avail - frame) / sizeof(int)) ||
      effIntBytes((size_t)count_u) > avail - frame) {
    return loose_int;
  }
  size_t count_ints = (size_t)count_u;

  mj_markStack(d);
  int* cint      = effInts(d, count_ints);
  int* R_rowadr  = cint;
  int* R_colind  = R_rowadr + nr1 + 1;
  int* RT_rownnz = R_colind + nR;
  int* RT_rowadr = RT_rownnz + nv;
  int* RT_rowid  = RT_rowadr + nv;
  int* marker    = RT_rowid + nR;
  mju_zeroInt(RT_rownnz, nv);

  int radr = 0, rid = 0;
  it = (mjEffRank1Iter){0};
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/!use_conK)) {
    if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
      continue;
    }
    if (e.nnz == 1) {
      continue;
    }
    R_rowadr[rid++] = radr;
    for (int j=0; j < e.nnz; j++) {
      int r = e.colind[j];
      int lr = island >= 0 ? d->map_dof2idof[r] - idofadr : r;
      if (lr < 0 || lr >= nv) {
        mjERROR("metric rank-1 term spans islands on dof %d", r);  // SHOULD NOT OCCUR
      }
      R_colind[radr++] = lr;
      RT_rownnz[lr]++;
    }
  }
  R_rowadr[nr1] = radr;

  int tadr = 0;
  for (int i=0; i < nv; i++) {
    RT_rowadr[i] = tadr;
    tadr += RT_rownnz[i];
    RT_rownnz[i] = 0;
    marker[i] = -1;
  }
  for (int r=0; r < nr1; r++) {
    for (int a=R_rowadr[r]; a < R_rowadr[r+1]; a++) {
      int lr = R_colind[a];
      RT_rowid[RT_rowadr[lr] + RT_rownnz[lr]++] = r;
    }
  }

  int cap = 0;
  for (int i=0; i < nv; i++) {
    int gdof = island >= 0 ? idof2dof[i] : i;
    if (d->nefmK) {
      int fa = d->efm_K_rowadr[gdof], fe = fa + d->efm_K_rownnz[gdof];
      for (int a=fa; a < fe; a++) {
        int lc = island >= 0 ? d->map_dof2idof[d->efm_K_colind[a]] - idofadr : d->efm_K_colind[a];
        if (lc >= i) {
          break;
        }
        if (marker[lc] != i) {
          marker[lc] = i;
          cap++;
        }
      }
    }
    if (flg_addM || d->efm_fluid) {
      int ga = m->M_rowadr[gdof], ge = ga + m->M_rownnz[gdof];
      for (int a=ga; a < ge; a++) {
        int lc = island >= 0 ? d->map_dof2idof[m->M_colind[a]] - idofadr : m->M_colind[a];
        if (lc >= i) {
          break;
        }
        if (marker[lc] != i) {
          marker[lc] = i;
          cap++;
        }
      }
    }
    if (use_conK) {
      int ca = ck.rowadr[gdof], ce = ca + ck.rownnz[gdof];
      for (int a=ca; a < ce; a++) {
        int lc = island >= 0 ? d->map_dof2idof[ck.colind[a]] - idofadr : ck.colind[a];
        if (lc >= i) {
          break;
        }
        if (marker[lc] != i) {
          marker[lc] = i;
          cap++;
        }
      }
    }
    int te = RT_rowadr[i] + RT_rownnz[i];
    for (int k=RT_rowadr[i]; k < te; k++) {
      int r = RT_rowid[k];
      for (int a=R_rowadr[r]; a < R_rowadr[r+1]; a++) {
        int lc = R_colind[a];
        if (lc < i && marker[lc] != i) {
          marker[lc] = i;
          cap++;
        }
      }
    }
    cap++;  // diagonal slot
  }

  mj_freeStack(d);
  return cap;
}


// build lower-triangular + diagonal CSR of discrete metric S (or M + S if flg_addM), returning nnz;
// nr1, nR, and flg_conK must come from the matching mj_effLowerCap call
int mj_effLower(const mjModel* m, mjData* d, int island, int flg_addM,
                int nr1, int nR, int flg_conK,
                int* S_rownnz, int* S_rowadr, int* S_colind, mjtNum* S_val) {
  int nv = island >= 0 ? d->island_nv[island] : m->nv;
  if (nv <= 0) {
    return 0;
  }
  int idofadr = island >= 0 ? d->island_idofadr[island] : 0;
  const int* idof2dof = island >= 0 ? d->map_idof2dof + idofadr : NULL;
  mjEffConK ck;
  int use_conK = flg_conK;
  if (use_conK) {
    if (!effConKReserved(d) || d->efm_conK[0] != EFF_CONK_READY) {
      mjERROR("mj_effLower flg_conK set without ready efm_conK");  // SHOULD NOT OCCUR
    }
    effConKUnpack(d, &ck);
  }

  // sorted merge when no multi-dof (nnz >= 2) rank-1 terms exist
  if (!nr1) {
    mjtNum* d1_diag = NULL;
    if (nR > 0) {
      mj_markStack(d);
      d1_diag = mjSTACKALLOC(d, nv, mjtNum);
      mju_zero(d1_diag, nv);
      mjEffRank1Iter it = {0};
      mjEffRank1 e;
      while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/!use_conK)) {
        if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
          continue;
        }
        int r0 = e.colind[0];
        int lr = island >= 0 ? d->map_dof2idof[r0] - idofadr : r0;
        if (e.nnz != 1 || lr < 0 || lr >= nv) {
          mjERROR("metric rank-1 mismatch in mj_effLower");  // SHOULD NOT OCCUR
        }
        mjtNum v = e.val[0];
        d1_diag[lr] += (e.scale * v) * v;
      }
    }
    int adr = 0;
    for (int i=0; i < nv; i++) {
      S_rowadr[i] = adr;
      int gdof = island >= 0 ? idof2dof[i] : i;
      mjtNum diag = (d->efm_diag ? d->efm_diag[gdof] : 0) + (d1_diag ? d1_diag[i] : 0);
      int fa = d->nefmK ? d->efm_K_rowadr[gdof] : 0;
      int fe = fa + (d->nefmK ? d->efm_K_rownnz[gdof] : 0);
      int ga = (flg_addM || d->efm_fluid) ? m->M_rowadr[gdof] : 0;
      int ge = ga + ((flg_addM || d->efm_fluid) ? m->M_rownnz[gdof] : 0);
      int ca = use_conK ? ck.rowadr[gdof] : 0;
      int ce = ca + (use_conK ? ck.rownnz[gdof] : 0);
      while (fa < fe || ga < ge || ca < ce) {
        int cf = fa < fe ?
                 (island >= 0 ? d->map_dof2idof[d->efm_K_colind[fa]] - idofadr
                              : d->efm_K_colind[fa]) : nv;
        int cg = ga < ge ?
                 (island >= 0 ? d->map_dof2idof[m->M_colind[ga]] - idofadr
                              : m->M_colind[ga]) : nv;
        int cc = ca < ce ?
                 (island >= 0 ? d->map_dof2idof[ck.colind[ca]] - idofadr
                              : ck.colind[ca]) : nv;
        int col = cf < cg ? cf : cg;
        if (cc < col) {
          col = cc;
        }
        mjtNum val = 0;
        if (cf == col) {
          val += d->efm_K_val[fa++];
        }
        if (cg == col) {
          if (flg_addM) {
            val += d->M[ga];
          }
          if (d->efm_fluid) {
            val += d->efm_fluid[ga];
          }
          ga++;
        }
        if (cc == col) {
          val += ck.val[ca++];
        }
        if (col < i) {
          S_colind[adr] = col;
          S_val[adr] = val;
          adr++;
        } else {
          if (col == i) {
            diag += val;
          }
          break;
        }
      }
      if (diag || flg_addM) {
        S_colind[adr] = i;
        S_val[adr] = diag;
        adr++;
      }
      S_rownnz[i] = adr - S_rowadr[i];
    }
    if (d1_diag) {
      mj_freeStack(d);
    }
    return adr;
  }

  size_t n_int = 2*(size_t)nv + (size_t)(nr1 + 2) + 2*(size_t)nR;
  size_t n_num = 2*(size_t)nR + (size_t)nv;

  mj_markStack(d);
  int* sint = effInts(d, n_int);
  mjtNum* snum = mjSTACKALLOC(d, n_num, mjtNum);

  int* RT_rownnz = sint;
  int* RT_rowadr = RT_rownnz + nv;
  int* R_rowadr  = RT_rowadr + nv + 1;
  int* R_colind  = R_rowadr + nr1 + 1;
  int* RT_rowid  = R_colind + nR;
  mjtNum* R_val  = snum;
  mjtNum* RT_sval = R_val + nR;
  mjtNum* d1_diag = RT_sval + nR;
  mju_zeroInt(RT_rownnz, nv);

  int has_d1 = 0, radr = 0, rid = 0;
  mjEffRank1Iter it = {0};
  mjEffRank1 e;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/!use_conK)) {
    if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
      continue;
    }
    if (e.nnz == 1) {
      int r0 = e.colind[0];
      int lr = island >= 0 ? d->map_dof2idof[r0] - idofadr : r0;
      if (lr < 0 || lr >= nv) {
        mjERROR("metric rank-1 term spans islands on dof %d", r0);  // SHOULD NOT OCCUR
      }
      if (!has_d1) {
        mju_zero(d1_diag, nv);
        has_d1 = 1;
      }
      mjtNum v = e.val[0];
      d1_diag[lr] += (e.scale * v) * v;
      continue;
    }
    if (rid >= nr1 || radr + e.nnz > nR) {
      mjERROR("metric rank-1 count exceeded mj_effLowerCap (%d/%d rows, %d/%d nnz)",
              rid + 1, nr1, radr + e.nnz, nR);  // SHOULD NOT OCCUR
    }
    R_rowadr[rid++] = radr;
    for (int j=0; j < e.nnz; j++) {
      int r = e.colind[j];
      int lr = island >= 0 ? d->map_dof2idof[r] - idofadr : r;
      if (lr < 0 || lr >= nv) {
        mjERROR("metric rank-1 term spans islands on dof %d", r);  // SHOULD NOT OCCUR
      }
      R_colind[radr] = lr;
      R_val[radr] = e.val[j];
      radr++;
      RT_rownnz[lr]++;
    }
  }
  R_rowadr[rid] = radr;

  int tadr = 0;
  for (int i=0; i < nv; i++) {
    RT_rowadr[i] = tadr;
    tadr += RT_rownnz[i];
    RT_rownnz[i] = 0;
  }
  RT_rowadr[nv] = tadr;
  it = (mjEffRank1Iter){0};
  rid = 0;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/!use_conK)) {
    if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
      continue;
    }
    if (e.nnz == 1) {
      continue;
    }
    int r = rid++;
    for (int j=0; j < e.nnz; j++) {
      int lr = R_colind[R_rowadr[r] + j];
      int w = RT_rowadr[lr] + RT_rownnz[lr]++;
      RT_rowid[w] = r;
      RT_sval[w] = e.scale * e.val[j];
    }
  }

  // reuse RT_rownnz as per-column slot marker into S_val (-1: absent from current row)
  int* marker = RT_rownnz;
  for (int i=0; i < nv; i++) {
    marker[i] = -1;
  }

  // accumulate each row directly into S_colind/S_val, sorting only unique column indices
  int adr = 0;
  for (int i=0; i < nv; i++) {
    int start = adr;
    S_rowadr[i] = start;
    int gdof = island >= 0 ? idof2dof[i] : i;
    mjtNum diag = (d->efm_diag ? d->efm_diag[gdof] : 0) + (has_d1 ? d1_diag[i] : 0);

    if (d->nefmK) {
      int fa = d->efm_K_rowadr[gdof], fe = fa + d->efm_K_rownnz[gdof];
      for (int a=fa; a < fe; a++) {
        int lc = island >= 0 ? d->map_dof2idof[d->efm_K_colind[a]] - idofadr : d->efm_K_colind[a];
        mjtNum v = d->efm_K_val[a];
        if (lc < i) {
          int slot = adr++;
          marker[lc] = slot;
          S_colind[slot] = lc;
          S_val[slot] = v;
        } else {
          if (lc == i) {
            diag += v;
          }
          break;
        }
      }
    }

    if (flg_addM || d->efm_fluid) {
      int ga = m->M_rowadr[gdof], ge = ga + m->M_rownnz[gdof];
      for (int a=ga; a < ge; a++) {
        int lc = island >= 0 ? d->map_dof2idof[m->M_colind[a]] - idofadr : m->M_colind[a];
        mjtNum v = (flg_addM ? d->M[a] : 0) + (d->efm_fluid ? d->efm_fluid[a] : 0);
        if (lc < i) {
          int slot = marker[lc];
          if (slot < 0) {
            slot = adr++;
            marker[lc] = slot;
            S_colind[slot] = lc;
            S_val[slot] = v;
          } else {
            S_val[slot] += v;
          }
        } else {
          if (lc == i) {
            diag += v;
          }
          break;
        }
      }
    }

    if (use_conK) {
      int ca = ck.rowadr[gdof], ce = ca + ck.rownnz[gdof];
      for (int a=ca; a < ce; a++) {
        int lc = island >= 0 ? d->map_dof2idof[ck.colind[a]] - idofadr : ck.colind[a];
        mjtNum v = ck.val[a];
        if (lc < i) {
          int slot = marker[lc];
          if (slot < 0) {
            slot = adr++;
            marker[lc] = slot;
            S_colind[slot] = lc;
            S_val[slot] = v;
          } else {
            S_val[slot] += v;
          }
        } else {
          if (lc == i) {
            diag += v;
          }
          break;
        }
      }
    }

    int te = RT_rowadr[i+1];
    for (int k=RT_rowadr[i]; k < te; k++) {
      int r = RT_rowid[k];
      mjtNum sJr = RT_sval[k];
      for (int a=R_rowadr[r]; a < R_rowadr[r+1]; a++) {
        int lc = R_colind[a];
        if (lc < i) {
          mjtNum v = sJr * R_val[a];
          int slot = marker[lc];
          if (slot < 0) {
            slot = adr++;
            marker[lc] = slot;
            S_colind[slot] = lc;
            S_val[slot] = v;
          } else {
            S_val[slot] += v;
          }
        } else if (lc == i) {
          diag += sJr * R_val[a];
        }
      }
    }

    for (int a=start; a < adr; a++) {
      marker[S_colind[a]] = -1;
    }
    mju_sortSparseRow(adr - start, S_colind + start, S_val + start);

    if (diag || flg_addM) {
      S_colind[adr] = i;
      S_val[adr] = diag;
      adr++;
    }
    S_rownnz[i] = adr - S_rowadr[i];
  }

  mj_freeStack(d);
  return adr;
}


static int flexMatrixFree(const mjModel* m, const mjData* d, int f, int interp_asm, int gen_csr);


// return 1 if mj_effMulAdd applies any matrix-free flex operator not assembled into d->efm_K
static int effMatrixFree(const mjModel* m, const mjData* d) {
  int gen_csr = efmGeneralCSR(d);
  if (gen_csr || (mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER))) {
    return 0;
  }
  int interp_asm = d->nefmK && mjd_flexInterpAssemblable(m);
  for (int f=0; f < m->nflex; f++) {
    if (flexMatrixFree(m, d, f, interp_asm, gen_csr)) {
      return 1;
    }
  }
  return 0;
}


// return 1 if dof falls inside any 3-dof block covered by d->efm_dofid
static int effCholHasDof(const int* dofid, int nb, int dof) {
  int lo = 0, hi = nb - 1;
  while (lo <= hi) {
    int mid = lo + (hi - lo)/2;
    int start = dofid[mid];
    if (dof < start) {
      hi = mid - 1;
    } else if (dof >= start + 3) {
      lo = mid + 1;
    } else {
      return 1;
    }
  }
  return 0;
}


// return 1 if effChol + qH cover all covered-tree inertia blocks and active metric contacts,
// tendon, and actuator rank-1 terms without omitting off-diagonals or covered-block diagonals
static int effCholCoversMetric(const mjModel* m, const mjData* d) {
  // under IPC, effBlocks reserves effChol before ipc_friction appends efm_con, so contact
  // off-diagonals may be absent from L_colind and an already-factored effChol is not refilled
  if (d->nefmcon > 0 && mj_isIPC(m)) {
    return 0;
  }

  int nb = d->nefmdof;
  const int* dofid = d->efm_dofid;

  // covered vertex bodies with child joints have M couplings outside their 3x3 block
  for (int k=0; k < nb; k++) {
    if (m->tree_dofnum[m->dof_treeid[dofid[k]]] != 3) {
      return 0;
    }
  }

  // metric contacts: every dof of an active contact must lie in a covered block
  if (d->nefmcon && 3*nb < m->nv) {
    for (int adr=0; adr < d->nefmcon; ) {
      int nnz = d->efm_con_ind[adr];
      mjtNum scale = d->efm_con_val[adr];
      const int* ci = d->efm_con_ind + adr + 2;
      adr += 2 + nnz;
      if (scale <= 0) {
        continue;
      }
      for (int a=0; a < nnz; a++) {
        if (!effCholHasDof(dofid, nb, ci[a])) {
          return 0;
        }
      }
    }
  }

  // tendons: single-dof terms are exact in effChol/qH; multi-dof couplings need effSolveNewton
  for (int t=0; t < d->nefmT; t++) {
    if (d->efm_ts[t] && m->ten_J_rownnz[d->efm_tid[t]] > 1) {
      return 0;
    }
  }

  // actuators: single-dof terms are exact in effChol/qH; multi-dof couplings need effSolveNewton
  for (int t=0; t < d->nefmA; t++) {
    if (!d->efm_as[t]) {
      continue;
    }
    int i = d->efm_aid[t];
    int oadr = m->actuator_outadr[i];
    for (int k=0; k < m->actuator_outnum[i]; k++) {
      if (d->moment_rownnz[oadr+k] > 1) {
        return 0;
      }
    }
  }

  // 0D SPH viscosity couplings are not covered by effChol's static efm_K factor
  if (d->nefmvisc) {
    return 0;
  }

  return 1;
}


// solve (M + S) x = b directly by sparse or dense Cholesky; returns 0 if stack space is exhausted
static int effSolveNewton(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b) {
  int nv = m->nv;
  int nr1 = 0, nR = 0, use_conK = 0;
  int nHcap = mj_effLowerCap(m, d, /*island=*/-1, /*flg_addM=*/1, &nr1, &nR, &use_conK);
  size_t lower_scratch = mj_effLowerScratch(nv, nr1, nR);
  size_t h_int_cnt = 2*(size_t)nv + (size_t)nHcap;
  size_t need = mj_stackFrameBytes() + effIntBytes(h_int_cnt) + effNumBytes((size_t)nHcap) +
                lower_scratch;
  if (mj_stackBytesAvailable(d) < need) {
    return 0;
  }

  mj_markStack(d);
  int* H_ints = effInts(d, h_int_cnt);
  mjtNum* H_val = mjSTACKALLOC(d, nHcap > 0 ? nHcap : 1, mjtNum);
  int* H_rownnz = H_ints;
  int* H_rowadr = H_ints + nv;
  int* H_colind = H_ints + 2*nv;
  int nH = mj_effLower(m, d, /*island=*/-1, /*flg_addM=*/1, nr1, nR, use_conK,
                       H_rownnz, H_rowadr, H_colind, H_val);

  // dense Cholesky
  if (!mj_isSparse(m)) {
    size_t dense_nums = (size_t)nv * (size_t)nv + (x == b ? (size_t)nv : 0);
    if (mj_stackBytesAvailable(d) < effNumBytes(dense_nums)) {
      mj_freeStack(d);
      return 0;
    }
    mjtNum* dense_buf = mjSTACKALLOC(d, dense_nums > 0 ? dense_nums : 1, mjtNum);
    mjtNum* L = dense_buf;
    mju_zero(L, nv*nv);
    mju_addToSymSparse(L, H_val, nv, H_rownnz, H_rowadr, H_colind, /*flg_upper=*/0);
    mju_cholFactor(L, nv, mjMINVAL);
    const mjtNum* rhs = b;
    if (x == b) {
      mjtNum* rhs_buf = dense_buf + (size_t)nv*nv;
      mju_copy(rhs_buf, b, nv);
      rhs = rhs_buf;
    }
    mju_cholSolve(x, L, rhs, nv);
    mj_freeStack(d);
    return 1;
  }

  // transpose lower-triangle H to upper-triangle HT and run symbolic Cholesky counting
  size_t sym_int_cnt = 6*(size_t)nv + (size_t)nH;
  size_t chol_count_bytes = mj_stackFrameBytes() + 2*effIntBytes((size_t)nv);
  if (mj_stackBytesAvailable(d) < effIntBytes(sym_int_cnt) + chol_count_bytes) {
    mj_freeStack(d);
    return 0;
  }
  int* sym_ints  = effInts(d, sym_int_cnt);
  int* HT_rownnz = sym_ints;
  int* HT_rowadr = sym_ints + nv;
  int* L_rownnz  = sym_ints + 2*nv;
  int* L_rowadr  = sym_ints + 3*nv;
  int* LT_rownnz = sym_ints + 4*nv;
  int* LT_rowadr = sym_ints + 5*nv;
  int* HT_colind = sym_ints + 6*nv;
  mju_transposeSparse(NULL, NULL, nv, nv, HT_rownnz, HT_rowadr, HT_colind, NULL,
                      H_rownnz, H_rowadr, H_colind, NULL);
  int nL = mju_cholFactorSymbolic(NULL, L_rownnz, L_rowadr, NULL, LT_rownnz, LT_rowadr, NULL, NULL,
                                  HT_rownnz, HT_rowadr, HT_colind, nv, d);

  // allocate L structures, run symbolic fill, numeric Cholesky, and solve
  size_t nL_int = 3*(size_t)nL + 2*(size_t)nv;
  size_t nL_num = (size_t)nL + (x == b ? (size_t)nv : 0);
  size_t chol_fill_bytes = mj_stackFrameBytes() + 3*effIntBytes((size_t)nv);
  if (mj_stackBytesAvailable(d) < effIntBytes(nL_int) + effNumBytes(nL_num) + chol_fill_bytes) {
    mj_freeStack(d);
    return 0;
  }
  int* L_ints     = effInts(d, nL_int);
  mjtNum* L_nums  = mjSTACKALLOC(d, nL_num > 0 ? nL_num : 1, mjtNum);
  int* L_colind   = L_ints;
  int* LT_colind  = L_ints + nL;
  int* LT_map     = L_ints + 2*nL;
  int* L_super    = L_ints + 3*nL;
  int* cholscratch = L_ints + 3*nL + nv;
  mjtNum* L       = L_nums;

  mju_cholFactorSymbolic(L_colind, L_rownnz, L_rowadr, LT_colind, LT_rownnz, LT_rowadr, LT_map,
                         L_super, HT_rownnz, HT_rowadr, HT_colind, nv, d);
  mju_cholFactorNumeric(L, nv, mjMINVAL, L_rownnz, L_rowadr, L_colind,
                        LT_rownnz, LT_rowadr, LT_colind, LT_map, L_super,
                        H_val, H_rownnz, H_rowadr, H_colind, cholscratch);

  const mjtNum* rhs = b;
  if (x == b) {
    mjtNum* rhs_buf = L_nums + nL;
    mju_copy(rhs_buf, b, nv);
    rhs = rhs_buf;
  }
  mju_cholSolveSparse(x, L, rhs, nv, L_rownnz, L_rowadr, L_colind);

  mj_freeStack(d);
  return 1;
}


// return 1 if any awake (or any, when not sleep-filtering) flex has implicit metric terms
static int effFlexAnyAwake(const mjModel* m, const mjData* d) {
  if (!mjENABLED(mjENBL_SLEEP) || d->ntree_awake == m->ntree) {
    return mj_effFlexAny(m);
  }
  for (int f=0; f < m->nflex; f++) {
    if (mj_effFlexPossible(m, f) && mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE) {
      return 1;
    }
  }
  return 0;
}


// accurate solve of (M + K) x = b: directly by Cholesky under solver=Newton (3x3-block effChol
// when it covers the metric, else general sparse or dense Cholesky via effSolveNewton), or by PCG
// with the metric preconditioner (with block-SGS under CG) converging the relative residual to
// opt.tolerance; used for qacc_smooth. Reaching opt.iterations means the metric is too
// ill-conditioned for the preconditioner: warn (mjWARN_INERTIA, worst-residual dof) and return x
// under-converged.
void mj_effSolve(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b) {
  if (!d->efm_active) {
    mj_effPrec(m, d, x, b);
    return;
  }

  // pre-fill aggregated contact CSR single-threaded before parallel island solves read it
  if (d->threadpool) {
    mj_effEnsureConK(d);
  }

  // backbone-only metric (no tendon, actuator, contact or flex couplings): the qH solve inside the
  // block-apply is the exact metric solve, skip the iteration. Beyond the saved iterations,
  // the direct solve is block-decoupled across trees, which sleeping trees rely on
  if (!d->nefmT && !d->nefmA && !d->nefmcon && !d->nefmvisc && !effFlexAnyAwake(m, d)) {
    effBlockApply(m, d, NULL, x, b, /*flg_chol=*/0);
    return;
  }

  int nv = m->nv;
  mjtNum bn = mju_dot(b, b, nv);
  if (bn <= mjMINVAL) {
    mju_zero(x, nv);
    if (d->threadpool) {
      effCholEnsure(m, d);
    }
    return;
  }

  // Newton: solve (M + S) directly by Cholesky unless 3x3-block effChol already covers the metric
  // (falls through to PCG only if a flex remains matrix-free or stack space is exhausted);
  // defer effCholReady so d->efm_L stays unreserved when effSolveNewton solves from scratch
  int chol_ready = -1;
  if (m->opt.solver == mjSOL_NEWTON && !effMatrixFree(m, d)) {
    int chol_covers = m->opt.iterations > 0 &&
                      (effCholReserved(d) || effCholCanReserve(m, d)) &&
                      !efmGeneralCSR(d) && effCholCoversMetric(m, d);
    if (chol_covers) {
      mjEffChol cs;
      chol_ready = effCholReady(m, d, &cs);
      chol_covers = chol_ready;
    }
    if (!chol_covers && effSolveNewton(m, d, x, b)) {
      return;
    }
  }
  if (chol_ready < 0) {
    mjEffChol cs;
    chol_ready = effCholReady(m, d, &cs);
  }

  mj_markStack(d);
  mjtNum* r = mjSTACKALLOC(d, nv, mjtNum);
  mju_copy(r, b, nv);   // before zeroing x: b may alias x
  mju_zero(x, nv);

  // converge the relative residual to opt.tolerance; both sides are squared norms
#ifdef mjUSESINGLE
  // float cannot reach a 1e-8 relative residual (eps ~1.2e-7): without a floor every step of
  // every covered model would run to opt.iterations and then warn.
  mjtNum tolerance = mju_max(m->opt.tolerance, 1e-5);
#else
  // double cannot resolve a relative residual below ~1e-16: without a floor tolerance=0 would
  // run every solve to opt.iterations and warn
  mjtNum tolerance = mju_max(m->opt.tolerance, 1e-15);
#endif
  mjtNum tol = tolerance*tolerance*bn;
  int capped = 1;   // cleared by either exit below; still set means the cap was reached

  // cache awake non-rigid flexes once across PCG iterations when matrix-free flexes may run
  // (avoids calling effMatrixFree first, which would scan leading sleeping flexes twice under CG);
  // flex_sleep: 0 unfiltered, 1 filter (flex_awake or mj_sleepState), -1 skip (all asleep)
  mjtByte* flex_awake = NULL;
  int flex_sleep = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  if (flex_sleep && m->nflex > 0 && !efmGeneralCSR(d) && !effNoMatrixFree(d)) {
    mj_markStack(d);
    flex_awake = mjSTACKALLOC(d, m->nflex, mjtByte);
    flex_sleep = effMarkAwakeFlex(m, d, flex_awake);
    if (flex_sleep <= 0) {
      mj_freeStack(d);
      flex_awake = NULL;
    }
  }

  int use_sgs = d->nefmK && !chol_ready;
  if (!use_sgs || !effSolveSGS(m, d, x, r, bn, tol, &capped, flex_sleep, flex_awake)) {
    mjtNum* z = mjSTACKALLOC(d, nv, mjtNum);
    mjtNum* p = mjSTACKALLOC(d, nv, mjtNum);
    mjtNum* Ap = mjSTACKALLOC(d, nv, mjtNum);
    effBlockApply(m, d, NULL, z, r, chol_ready);
    mju_copy(p, z, nv);
    mjtNum rz = mju_dot(r, z, nv);
    for (int it = 0; it < m->opt.iterations; it++) {
      mju_mulSymVecSparse(Ap, d->M, p, nv, m->M_rownnz, m->M_rowadr, m->M_colind);
      effMulAdd(m, d, Ap, p, /*flg_contact=*/1, flex_sleep, flex_awake);
      mjtNum pAp = mju_dot(p, Ap, nv);
      // curvature breakdown: the metric has no curvature along p, so no further progress is
      // possible and x is the best available. Not a budget failure, so it does not warn.
      if (pAp <= 0) { capped = 0; break; }
      mjtNum alpha = rz/pAp;
      mju_addToScl(x, p, alpha, nv);
      mju_addToScl(r, Ap, -alpha, nv);
      if (mju_dot(r, r, nv) < tol) { capped = 0; break; }
      effBlockApply(m, d, NULL, z, r, chol_ready);
      mjtNum rznew = mju_dot(r, z, nv);
      // residual exhausted: r'z underflowed to zero, next direction would be 0/0
      if (rznew <= 0) { capped = 0; break; }
      mju_addScl(p, z, p, rznew/rz, nv);
      rz = rznew;
    }
  }

  // Ran out of iterations with the residual still above tolerance: the metric is too
  // ill-conditioned for the blocks to solve within the budget. Blame the dof carrying the
  // largest residual.
  // mjWARN_INERTIA is the closest existing warning (reusing it avoids an ABI addition), but on
  // its own it points the user at their inertia when the cause is the flex stiffness, so say so
  // first. Gate on the same first-time condition mj_warning uses, or a model that fails every
  // step would print this thousands of times a second.
  if (capped && mju_dot(r, r, nv) >= tol) {
    int worst = 0;
    for (int i = 1; i < nv; i++) {
      if (mju_abs(r[i]) > mju_abs(r[worst])) worst = i;
    }
    if (!d->warning[mjWARN_INERTIA].number) {
      mju_warning("Flex stiffness is too ill-conditioned for the effective-metric block "
                  "preconditioner: the M+K solve ran out of iterations at a relative residual "
                  "of %.2e and qacc_smooth is under-converged. Reported as a singular inertia "
                  "below, because M+K is the effective inertia.",
                  mju_sqrt(mju_dot(r, r, nv)/bn));
    }
    mj_warning(d, mjWARN_INERTIA, worst);
  }
  if (flex_awake) {
    mj_freeStack(d);
  }
  mj_freeStack(d);
}


// apply the metric preconditioner, or solve M*x = b when the metric is inactive
void mj_effPrec(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b) {
  int nv = m->nv;

  // active metric: apply the step's metric preconditioner
  if (d->efm_active) {
    effBlockApply(m, d, NULL, x, b, /*flg_chol=*/1);
    return;
  }

  // inactive metric: x = M \ b, which is exact
  if (x != b) {
    mju_copy(x, b, nv);
  }
  mj_solveLD(x, d->qLD, d->qLDiagInv, nv, 1, m->M_rownnz, m->M_rowadr, m->M_colind, NULL);
}


//------------------ folded per-dof diagonal of the CG preconditioner ------------------------------
// The CG constraint solve iterates on M + K + rank-1 classes + J'*D*J. mj_effPrecFold folds the
// metric-contact and efc row diagonals (for every row with D > 0, active or not) into a
// solver-owned per-dof diagonal L (mj_effFoldDiagSize): covered flex triples store the inverted
// total diagonal 1 / (M_diag + efm_sdiag + K_diag + K_con_diag + J'DJ_diag), while 1D DER rod
// twist chains read the additive contact/efc diagonal in effTwistSolve.

// store inverted total diagonal for covered flex triple starting at dof i (local li)
static void effInvertTripleDiag(const mjModel* m, const mjData* d, int i, int li, mjtNum* L) {
  for (int r = 0; r < 3; r++) {
    int row = i + r, lr = li + r;
    mjtNum diag = d->M[m->M_rowadr[row] + m->M_rownnz[row] - 1] +
                  (d->efm_sdiag ? d->efm_sdiag[row] : 0) + L[lr];
    int adr = d->efm_K_rowadr[row], nnz = d->efm_K_rownnz[row];
    for (int j = adr; j < adr + nnz; j++) {
      if (d->efm_K_colind[j] == row) {
        diag += d->efm_K_val[j];
        break;
      }
    }
    L[lr] = 1 / mju_max(mjMINVAL, diag);
  }
}


#define EFF_ROW_STACK_CAP 64

// accumulate scale * row' * row into the lower triangles of matching uncovered tree blocks
static void effAccumRowToBlocks(mjtNum* L, const int* dof2blk, const int* blk_loc0,
                                const int* blk_bn, const int* blk_off, int ncol,
                                const int* dof2idof, int idofadr,
                                const int* colind, const mjtNum* val, int nnz, mjtNum scale) {
  int r_blk[EFF_ROW_STACK_CAP], r_loc[EFF_ROW_STACK_CAP];
  mjtNum r_val[EFF_ROW_STACK_CAP];
  int nact = 0, overflow = 0;

  for (int a = 0; a < nnz; a++) {
    int la = dof2idof ? (dof2idof[colind[a]] - idofadr) : colind[a];
    if ((unsigned)la >= (unsigned)ncol) {
      continue;
    }
    int bi = dof2blk[la];
    if (bi >= 0) {
      if (nact < EFF_ROW_STACK_CAP) {
        r_blk[nact] = bi;
        r_loc[nact] = la - blk_loc0[bi];
        r_val[nact] = val[a];
        nact++;
      } else {
        overflow = 1;
        break;
      }
    }
  }
  if (!nact) {
    return;
  }

  if (!overflow) {
    for (int a = 0; a < nact; a++) {
      int bi = r_blk[a], ra = r_loc[a], bn = blk_bn[bi];
      mjtNum* B = L + blk_off[bi];
      mjtNum sva = scale * r_val[a];
      for (int b = 0; b <= a; b++) {
        if (r_blk[b] != bi) {
          continue;
        }
        int rb = r_loc[b];
        int i = ra >= rb ? ra : rb;
        int j = ra >= rb ? rb : ra;
        B[i*bn+j] += sva * r_val[b];
      }
    }
    return;
  }

  // fallback for rows touching > 64 tree-block DOFs
  for (int a = 0; a < nnz; a++) {
    int la = dof2idof ? (dof2idof[colind[a]] - idofadr) : colind[a];
    if ((unsigned)la >= (unsigned)ncol) {
      continue;
    }
    int bi = dof2blk[la];
    if (bi < 0) {
      continue;
    }
    int ra = la - blk_loc0[bi], bn = blk_bn[bi];
    mjtNum* B = L + blk_off[bi];
    mjtNum sva = scale * val[a];
    for (int b = 0; b <= a; b++) {
      int lb = dof2idof ? (dof2idof[colind[b]] - idofadr) : colind[b];
      if ((unsigned)lb >= (unsigned)ncol || dof2blk[lb] != bi) {
        continue;
      }
      int rb = lb - blk_loc0[bi];
      int i = ra >= rb ? ra : rb;
      int j = ra >= rb ? rb : ra;
      B[i*bn+j] += sva * val[b];
    }
  }
}


// build and Cholesky-factor dense per-tree blocks M_t + S_t + J_t'*D*J_t into L[ncol+1..] for
// touched uncovered awake trees; L[ncol] receives the number of factored blocks
static void effPrecFoldTreeBlocks(const mjModel* m, mjData* d, mjtNum* L, int island, int ncol,
                                  int cap, int use_conK, const mjEffConK* ck, int nefc,
                                  const mjtNum* efc_D, int is_sparse, const mjtNum* J,
                                  const int* J_rownnz, const int* J_rowadr, const int* J_colind) {
  int ntree = (island >= 0) ? d->island_ntree[island] : m->ntree;
  int max_blk = mjMIN(ntree, cap / 3);
  if (max_blk <= 0) {
    return;
  }
  size_t need = mj_stackFrameBytes() + effIntBytes(ncol) + 4*effIntBytes(max_blk);
  if (mj_stackBytesAvailable(d) < need) {
    return;
  }

  mj_markStack(d);
  int* dof2blk  = effInts(d, ncol);
  int* blk_loc0 = effInts(d, max_blk);
  int* blk_bn   = effInts(d, max_blk);
  int* blk_off  = effInts(d, max_blk);
  int* blk_g0   = effInts(d, max_blk);
  for (int i = 0; i < ncol; i++) {
    dof2blk[i] = -1;
  }

  int idofadr = (island >= 0) ? d->island_idofadr[island] : 0;
  int sleep_filter = (island < 0) && mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  // exclude 1-dof trees handled by effTwistSolve
  if (d->efm_sdiag) {
    for (int f = 0; f < m->nflex; f++) {
      if (m->flex_rigid[f] || !mj_rodHasTwist(m, f)) {
        continue;
      }
      if (island >= 0) {
        if (flexIsland(m, d, f) != island) {
          continue;
        }
      } else if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
        continue;
      }
      int e0, e1;
      if (!effTwistChain(m, f, &e0, &e1)) {
        continue;
      }
      for (int e = e0; e <= e1; e++) {
        int dof = mj_rodChainTwistDof(m, f, e);
        int loc = (island >= 0) ? (d->map_dof2idof[dof] - idofadr) : dof;
        if ((unsigned)loc < (unsigned)ncol) {
          dof2blk[loc] = -2;
        }
      }
    }
  }

  // select touched, awake, uncovered eligible trees
  const int* itree2tree = (island >= 0) ? d->map_itree2tree + d->island_itreeadr[island] : NULL;
  int nblk = 0, used = 0, cov_lo = 0;
  for (int ti = 0; ti < ntree; ti++) {
    int t = itree2tree ? itree2tree[ti] : ti;
    int bn = m->tree_dofnum[t];
    if (bn <= 0 || bn > EFF_TREE_BLK_MAX) {
      continue;
    }
    if (sleep_filter && d->tree_awake[t] == 0) {
      continue;
    }
    int g0 = m->tree_dofadr[t];
    while (cov_lo < d->nefmdof && d->efm_dofid[cov_lo] < g0) {
      cov_lo++;
    }
    if (cov_lo < d->nefmdof && d->efm_dofid[cov_lo] < g0 + bn) {
      continue;
    }
    int loc0 = (island >= 0) ? (d->map_dof2idof[g0] - idofadr) : g0;
    if (bn == 1 && dof2blk[loc0] == -2) {
      continue;
    }
    int touched = 0;
    for (int r = 0; r < bn; r++) {
      if (L[loc0+r] > 0) {
        touched = 1;
        break;
      }
    }
    if (!touched) {
      continue;
    }
    int need_slot = 2 + bn*bn;
    if (nblk >= max_blk) {
      break;
    }
    if (used + need_slot > cap) {
      continue;
    }
    blk_loc0[nblk] = loc0;
    blk_bn[nblk]   = bn;
    blk_off[nblk]  = ncol + 1 + used + 2;
    blk_g0[nblk]   = g0;
    for (int r = 0; r < bn; r++) {
      dof2blk[loc0+r] = nblk;
    }
    used += need_slot;
    nblk++;
  }

  if (!nblk) {
    mj_freeStack(d);
    return;
  }

  // assemble M + efm_diag + efm_fluid + efm_K (+ aggregated metric contacts) per block
  for (int bi = 0; bi < nblk; bi++) {
    int g0 = blk_g0[bi], bn = blk_bn[bi];
    mjtNum* B = L + blk_off[bi];

    for (int r = 0; r < bn; r++) {
      int g = g0 + r;
      int start = m->M_rowadr[g], end = start + m->M_rownnz[g];
      for (int a = start; a < end; a++) {
        int c = m->M_colind[a] - g0;
        B[r*bn+c] += d->M[a] + (d->efm_fluid ? d->efm_fluid[a] : 0);
      }
      if (d->efm_diag) {
        B[r*bn+r] += d->efm_diag[g];
      }
    }

    if (d->nefmK) {
      for (int r = 0; r < bn; r++) {
        int g = g0 + r;
        int start = d->efm_K_rowadr[g], end = start + d->efm_K_rownnz[g];
        for (int a = start; a < end; a++) {
          int col = d->efm_K_colind[a];
          if (col > g) {
            break;
          }
          if (col >= g0) {
            B[r*bn + (col - g0)] += d->efm_K_val[a];
          }
        }
      }
    }

    if (use_conK) {
      for (int r = 0; r < bn; r++) {
        int g = g0 + r;
        int start = ck->rowadr[g], end = start + ck->rownnz[g];
        for (int a = start; a < end; a++) {
          int col = ck->colind[a];
          if (col >= g0) {
            B[r*bn + (col - g0)] += ck->val[a];
          }
        }
      }
    }
  }

  // accumulate within-tree rank-1 terms (tendons, actuators, raw metric contacts, rod twist)
  const int* dof2idof = (island >= 0) ? d->map_dof2idof : NULL;
  mjEffRank1Iter it = {0};
  mjEffRank1 e;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/!use_conK)) {
    if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
      continue;
    }
    effAccumRowToBlocks(L, dof2blk, blk_loc0, blk_bn, blk_off, ncol, dof2idof, idofadr,
                        e.colind, e.val, e.nnz, e.scale);
  }

  // accumulate within-tree J'*D*J from efc rows (D > 0)
  for (int r = 0; r < nefc; r++) {
    mjtNum D = efc_D[r];
    if (D <= 0) {
      continue;
    }
    if (is_sparse) {
      int adr = J_rowadr[r], nnz = J_rownnz[r];
      effAccumRowToBlocks(L, dof2blk, blk_loc0, blk_bn, blk_off, ncol, NULL, 0,
                          J_colind + adr, J + adr, nnz, D);
    } else {
      const mjtNum* Jr = J + (size_t)r*ncol;
      for (int bi = 0; bi < nblk; bi++) {
        const mjtNum* Jb = Jr + blk_loc0[bi];
        int bn = blk_bn[bi];
        mjtNum* B = L + blk_off[bi];
        for (int i = 0; i < bn; i++) {
          mjtNum ji = Jb[i];
          if (ji) {
            mjtNum dji = D * ji;
            mjtNum* Bi = B + i*bn;
            for (int j = 0; j <= i; j++) {
              Bi[j] += dji * Jb[j];
            }
          }
        }
      }
    }
  }

  // factor each block in place; drop any rank-deficient block (falls back to qH)
  int nout = 0, write_off = ncol + 1;
  for (int bi = 0; bi < nblk; bi++) {
    int loc0 = blk_loc0[bi], bn = blk_bn[bi], off = blk_off[bi];
    mjtNum* B = L + off;
    if (mju_cholFactor(B, bn, mjMINVAL) == bn) {
      L[write_off]   = (mjtNum)loc0;
      L[write_off+1] = (mjtNum)bn;
      if (write_off + 2 != off) {
        memmove(L + write_off + 2, B, sizeof(mjtNum)*(size_t)(bn*bn));
      }
      write_off += 2 + bn*bn;
      nout++;
    }
  }
  L[ncol] = (mjtNum)nout;
  if (nout < nblk && write_off < ncol + 1 + cap) {
    mju_zero(L + write_off, ncol + 1 + cap - write_off);
  }
  mj_freeStack(d);
}


// fold metric-contact and efc row curvature into L of length nL (up to mj_effFoldDiagSize) for
// covered flex triples, 1D DER rod twist chains, and touched uncovered awake trees; returns 1 when
// folded
int mj_effPrecFold(const mjModel* m, mjData* d, mjtNum* L, int nL, int island, int nefc,
                   const mjtNum* efc_D, int is_sparse, const mjtNum* J,
                   const int* J_rownnz, const int* J_rowadr, const int* J_colind) {
  int nfold = mj_effFoldDiagSize(m, d, island);
  int ncol = island >= 0 ? d->island_nv[island] : m->nv;
  if (!nfold || !d->efm_active || ncol <= 0 || nL < ncol + 1) {
    return 0;
  }
  if (nL < nfold) {
    nfold = nL;
  }
  int idofadr = island >= 0 ? d->island_idofadr[island] : 0;
  mju_zero(L, nfold);

  // metric-contact diagonal
  mjEffConK ck;
  int use_conK = effConKReady(d, /*is_island=*/island >= 0, &ck);
  if (use_conK) {
    for (int k=0; k < ncol; k++) {
      int i = island >= 0 ? d->map_idof2dof[idofadr+k] : k;
      int nnz = ck.rownnz[i];
      if (nnz) {
        L[k] += ck.val[ck.rowadr[i] + nnz - 1];   // diagonal is always last in every nonzero row
      }
    }
  } else {
    mjEffRank1Iter it = {.cls = 2};
    mjEffRank1 e;
    while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/1)) {
      if (it.cls != 2) {
        break;
      }
      if (island >= 0 && d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
        continue;
      }
      for (int a=0; a < e.nnz; a++) {
        int la = island >= 0 ? d->map_dof2idof[e.colind[a]] - idofadr : e.colind[a];
        L[la] += e.scale * e.val[a] * e.val[a];
      }
    }
  }

  // efc rows: fold diag(J'*D*J) for every row with D > 0, active or satisfied
  for (int r=0; r < nefc; r++) {
    mjtNum D = efc_D[r];
    if (!D) {
      continue;
    }
    if (is_sparse) {
      int adr = J_rowadr[r], nnz = J_rownnz[r];
      for (int a=0; a < nnz; a++) {
        int la = J_colind[adr+a];
        L[la] += D * J[adr+a] * J[adr+a];
      }
    } else {
      const mjtNum* Jr = J + (size_t)r*ncol;
      for (int c=0; c < ncol; c++) {
        if (Jr[c]) {
          L[c] += D * Jr[c] * Jr[c];
        }
      }
    }
  }

  // convert covered flex triples (disjoint from 1-dof twist chains) to 1 / total_diag
  if (d->nefmdof > 0) {
    if (island < 0) {
      for (int k = 0; k < d->nefmdof; k++) {
        int i = d->efm_dofid[k];
        effInvertTripleDiag(m, d, i, i, L);
      }
    } else {
      mjEffIsland isl;
      if (effIslandStep(d, &isl)) {
        int q_end = isl.cov_adr[island+1];
        for (int q = isl.cov_adr[island]; q < q_end; q++) {
          int i = d->efm_dofid[isl.cov_ind[q]];
          effInvertTripleDiag(m, d, i, d->map_dof2idof[i] - idofadr, L);
        }
      } else {
        const int* idof2dof = d->map_idof2dof + idofadr;
        for (int c = 0, lo = 0; c + 2 < ncol; ) {
          int i = idof2dof[c];
          if (d->efm_K_rownnz[i] > 0 && effFindDof(d->efm_dofid, d->nefmdof, i, &lo) >= 0) {
            effInvertTripleDiag(m, d, i, c, L);
            c += 3;
          } else {
            c++;
          }
        }
      }
    }

    // dense per-tree blocks for touched uncovered awake trees
    if (nfold > ncol + 1) {
      effPrecFoldTreeBlocks(m, d, L, island, ncol, nfold - ncol - 1, use_conK, &ck, nefc,
                            efc_D, is_sparse, J, J_rownnz, J_rowadr, J_colind);
    }
  }
  return 1;
}


// mj_effPrec with the folded blocks L (mj_effPrecFold) in place of the step's factor
void mj_effPrecBlocks(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b, const mjtNum* L) {
  if (d->efm_active) {
    effBlockApply(m, d, L, x, b, /*flg_chol=*/1);
    return;
  }
  mj_effPrec(m, d, x, b);
}


// CG runs monolithically when 1D/2D flexes qualify for (or already hold) the sparse factor and
// sleep is off: avoids per-island gather/scatter and keeps qacc_smooth skipped when unconstrained
// DOFs coexist with a constrained flex
int mj_effCGMonolithic(const mjModel* m, const mjData* d, int solver) {
  return solver == mjSOL_CG && d->efm_active && !mjENABLED(mjENBL_SLEEP) &&
         (effCholReserved(d) || effCholCanReserve(m, d));
}


// return 1 if the model may add metric terms beyond M/joint diag/fluid (flex elasticity,
// tendon spring/damper, or actuator gain/bias, including 1-DOF entries folded into qH);
// model-level so sleep-invariant
static int effHasCoupling(const mjModel* m) {
  if (mj_effFlexAny(m)) {
    return 1;
  }
  if (mj_effCouplings(m)) {
    for (int i=0; i < m->ntendon; i++) {
      if (mj_effTendonPossible(m, i)) {
        return 1;
      }
    }
    for (int i=0; i < m->nactuator; i++) {
      if (mj_effActuatorPossible(m, i)) {
        return 1;
      }
    }
  }
  return 0;
}


// return 1 if every awake unconstrained DOF (tree_island < 0 or island_nefc == 0) is strictly
// governed by the factored qH/qLD backbone (no flex stiffness CSR, no matrix-free flex, no
// metric contact, and no multi-DOF rank-1 tendon/actuator/twist coupling touching it)
static int effSkipUnconstrainedOK(const mjModel* m, const mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  if (d->nefmK) {
    for (int i=0; i < d->nisland; i++) {
      if (d->island_nefc[i] > 0) {
        continue;
      }
      int inv = d->island_nv[i];
      const int* idof2dof = d->map_idof2dof + d->island_idofadr[i];
      for (int k=0; k < inv; k++) {
        if (d->efm_K_rownnz[idof2dof[k]] > 0) {
          return 0;
        }
      }
    }
    for (int i=d->nidof; i < m->nv; i++) {
      int dof = d->map_idof2dof[i];
      if (d->efm_K_rownnz[dof] > 0 && (!sleep_filter || d->tree_awake[m->dof_treeid[dof]])) {
        return 0;
      }
    }
  }
  if (!efmGeneralCSR(d) && m->nflex && !effNoMatrixFree(d)) {
    int interp_asm = d->nefmK && mjd_flexInterpAssemblable(m);
    for (int f=0; f < m->nflex; f++) {
      if (!flexMatrixFree(m, d, f, interp_asm, /*gen_csr=*/0)) {
        continue;
      }
      int fi = flexIsland(m, d, f);
      if (fi < 0 ? (!sleep_filter || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE)
                 : d->island_nefc[fi] == 0) {
        return 0;
      }
    }
  }
  mjEffRank1Iter it = {0};
  mjEffRank1 e;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/1)) {
    if (it.cls != 2 && e.nnz <= 1) {
      continue;
    }
    for (int a=0; a < e.nnz; a++) {
      int dof = e.colind[a];
      int isl = d->dof_island[dof];
      if (isl >= 0 ? d->island_nefc[isl] == 0
                   : (!sleep_filter || d->tree_awake[m->dof_treeid[dof]])) {
        return 0;
      }
    }
  }
  return 1;
}


// return 1 if solver options and flex topology allow skipping qacc_smooth (shared by
// mj_effSkipQaccSmooth and mj_ipc's deferred post-friction solve)
int mj_effCanSkipQaccSmooth(const mjModel* m, const mjData* d) {
  if (!d->efm_active || (m->opt.solver != mjSOL_NEWTON && m->opt.solver != mjSOL_CG) ||
      mjDISABLED(mjDSBL_WARMSTART) || m->opt.iterations <= 0 ||
      (m->opt.noslip_iterations > 0 && !mjENABLED(mjENBL_PRIMALNOSLIP))) {
    return 0;
  }
  // 1D bending rods have O(N^4) conditioning under CG's diagonal preconditioner, whereas their
  // O(N) sparse Cholesky qacc_smooth solve is cheap and avoids CG stagnation
  if (m->opt.solver == mjSOL_CG) {
    int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
    for (int f=0; f < m->nflex; f++) {
      if (m->flex_dim[f] == 1 && m->flex_bendingadr[f] >= 0 && !m->flex_rigid[f] &&
          (!sleep_filter || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE)) {
        return 0;
      }
    }
  }
  return 1;
}


// return smooth-solve skip mode for constrained discrete primal solvers (Newton and CG):
//   0: compute full qacc_smooth and efc_b (normal warmstart)
//   1: skip all awake DOFs (every awake DOF in a constrained island, or monolithic solve)
//   2: skip constrained islands (island_nefc > 0) and solve remaining awake unconstrained
//      backbone-only DOFs via the already-factored qH/qLD backbone
int mj_effSkipQaccSmooth(const mjModel* m, const mjData* d) {
  if (!mj_effCanSkipQaccSmooth(m, d) || mj_isIPC(m) || d->nefc == 0 || !effHasCoupling(m)) {
    return 0;
  }
  if (!mjDISABLED(mjDSBL_ISLAND) && d->nisland > 0 && !mj_effCGMonolithic(m, d, m->opt.solver)) {
    int nv_expected = mjENABLED(mjENBL_SLEEP) ? d->nv_awake : m->nv;
    int all_constrained = (d->nidof == nv_expected);
    for (int i=0; all_constrained && i < d->nisland; i++) {
      if (d->island_nefc[i] == 0) {
        all_constrained = 0;
      }
    }
    return all_constrained ? 1 : (effSkipUnconstrainedOK(m, d) ? 2 : 0);
  } else if (mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv) {
    return 0;
  }
  return 1;
}


// zero x on constrained islands (island_nefc > 0) and solve awake unconstrained DOFs via the
// pre-factored qH/qLD backbone (leaving sleeping DOFs untouched)
void mj_effSolveUnconstrained(const mjModel* m, mjData* d, mjtNum* x) {
  if (d->threadpool) {
    mj_effEnsureConK(d);
  }
  int use_qH = mj_effUseQH(d);
  const mjtNum* qLD = use_qH ? d->qH : d->qLD;
  const mjtNum* qLDiagInv = use_qH ? d->qHDiagInv : d->qLDiagInv;
  int nisland = d->nisland;
  for (int i=0; i < nisland; i++) {
    int inv = d->island_nv[i];
    const int* idof2dof = d->map_idof2dof + d->island_idofadr[i];
    if (d->island_nefc[i] > 0) {
      for (int k=0; k < inv; k++) {
        x[idof2dof[k]] = 0;
      }
    } else if (inv > 0) {
      for (int k=0; k < inv; k++) {
        int g = idof2dof[k];
        mjtNum v = d->qfrc_smooth[g] + d->efm_c[g];
        x[g] = d->efm_ca ? (v + d->efm_ca[g]) : v;
      }
      mj_solveLD(x, qLD, qLDiagInv, inv, 1, m->M_rownnz, m->M_rowadr, m->M_colind, idof2dof);
    }
  }
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int last_tree = d->island_itreeadr[nisland - 1] + d->island_ntree[nisland - 1];
  for (int ti=last_tree; ti < m->ntree; ti++) {
    int t = d->map_itree2tree[ti];
    int tnv = m->tree_dofnum[t];
    if (tnv <= 0 || (sleep_filter && !d->tree_awake[t])) {
      continue;
    }
    int g0 = m->tree_dofadr[t];
    for (int r=0; r < tnv; r++) {
      int g = g0 + r;
      mjtNum v = d->qfrc_smooth[g] + d->efm_c[g];
      x[g] = d->efm_ca ? (v + d->efm_ca[g]) : v;
    }
    mj_solveLD(x, qLD, qLDiagInv, tnv, 1, m->M_rownnz, m->M_rowadr, m->M_colind,
               d->map_idof2dof + d->map_dof2idof[g0]);
  }
}


// pre-fill aggregated contact CSR single-threaded before parallel island solves read it
void mj_effEnsureConK(mjData* d) {
  if (d->nefc > 0 && effConKReserved(d) && d->efm_conK[0] == EFF_CONK_PENDING) {
    effConKEnsure(d);
  }
}


// stack bytes of mj_effMulAdd and mj_effMulAddIsland, at most: the frames of the matrix-free
// flex operators they fall back to, one at a time, plus the island scatter/gather frame
size_t mj_effMulAddScratch(const mjModel* m, const mjData* d) {
  if (efmGeneralCSR(d) || effNoMatrixFree(d)) {
    return 0;
  }
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  int check_interp = !d->nefmK || !mjd_flexInterpAssemblable(m);
  int any_interp_mf = check_interp && !sleep_filter;
  size_t frame = mj_stackFrameBytes(), bytes = 0;
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_rigid[f]) continue;
    if (m->flex_interp[f] > 0) {
      if (check_interp && !any_interp_mf && mjd_flexInterp_processed(m, f) &&
          mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE) {
        any_interp_mf = 1;
      }
      continue;
    }
    if (m->flex_interp[f] == 0 && m->flex_dim[f] == 1 && m->flex_bendingadr[f] < 0) continue;
    if ((!d->nefmK || !mj_flexSimple(m, f)) &&
        (!sleep_filter || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE)) {
      size_t b = 0;
      if (m->flex_interp[f] < 0) {
        size_t nn = m->flex_nodenum[f];
        size_t nce = mj_flexCageElemNum(m, f);
        size_t ne = mj_flexCageEdgeNum(m, f);
        size_t topo_scratch = frame + mj_stackBytes(sizeof(int)*17*nn, _Alignof(int));
        // stretch: topo (el, ee, eg) + rest + xpos, diag, offdiag, wvec, wres
        size_t b_stretch_topo = 2*mj_stackBytes(sizeof(int)*3*nce, _Alignof(int)) +
                                mj_stackBytes(sizeof(int)*2*ne, _Alignof(int));
        size_t b_stretch_work = mj_stackBytes(sizeof(mjtNum)*ne, _Alignof(mjtNum)) +
                                3*mj_stackBytes(sizeof(mjtNum)*3*nn, _Alignof(mjtNum)) +
                                mj_stackBytes(sizeof(mjtNum)*6*nn, _Alignof(mjtNum)) +
                                mj_stackBytes(sizeof(mjtNum)*9*ne, _Alignof(mjtNum));
        size_t b_stretch = frame + b_stretch_topo + mjMAX(topo_scratch, b_stretch_work);
        // bending: topo (ee, eg, ef) + xpos, wvec, wres, dtheta, tau
        size_t b_bend_topo = mj_stackBytes(sizeof(int)*3*nce, _Alignof(int)) +
                             2*mj_stackBytes(sizeof(int)*2*ne, _Alignof(int));
        size_t b_bend_work = 3*mj_stackBytes(sizeof(mjtNum)*3*nn, _Alignof(mjtNum)) +
                             2*mj_stackBytes(sizeof(mjtNum)*ne, _Alignof(mjtNum));
        size_t b_bend = frame + b_bend_topo + mjMAX(topo_scratch, b_bend_work);
        b = mjMAX(b_stretch, b_bend);
      } else {
        // bending and stretch: gathered vector and result, plus per-edge gdotv/tau for 2D bend
        // or per-edge squared elongations inside mj_flexHessian for stretch
        b = frame + 2*mj_stackBytes(sizeof(mjtNum)*3*m->flex_vertnum[f], _Alignof(mjtNum));
        size_t extra = 0;
        if (m->flex_dim[f] == 2 && m->flex_bendingadr[f] >= 0) {
          extra = mjMAX(extra,
                        2*mj_stackBytes(sizeof(mjtNum)*m->flex_edgenum[f], _Alignof(mjtNum)));
        }
        if (m->flex_dim[f] >= 2 && m->flex_stiffnessadr[f] >= 0 && m->flex_edgenum[f] > 0) {
          extra = mjMAX(extra,
                        frame + mj_stackBytes(sizeof(mjtNum)*m->flex_edgenum[f], _Alignof(mjtNum)));
        }
        b += extra;
      }
      bytes = mjMAX(bytes, b);
    }
  }
  if (any_interp_mf) {
    size_t b = mjd_flexInterp_mulBytes(m);
    bytes = mjMAX(bytes, b);
  }
  if (bytes && !mjDISABLED(mjDSBL_ISLAND) && !mj_isIPC(m)) {
    bytes += frame + 2*mj_stackBytes(sizeof(mjtNum)*m->nv, _Alignof(mjtNum));
  }
  return bytes;
}


static size_t effCholApplyScratch(const mjModel* m, const mjData* d) {
  if (effCholReserved(d)) {
    mjEffChol c;
    effCholStep(d, &c);
    return mjMAX(mj_stackFrameBytes() + 2*effNumBytes(c.n), effCholFillBytes(&c, m->nv));
  }
  if (effCholCanReserve(m, d)) {
    size_t n = 3*(size_t)d->nefmdof;
    return mjMAX(mj_stackFrameBytes() + 2*effNumBytes(n), effFillBytes(d->nefmdof, m->nv));
  }
  return 0;
}


// stack bytes of mj_effPrec and mj_effPrecIsland, at most
size_t mj_effPrecScratch(const mjModel* m, const mjData* d) {
  size_t sn = sizeof(mjtNum), an = _Alignof(mjtNum);
  size_t twist_apply = 0;
  for (int f = 0; f < m->nflex; f++) {
    if (!m->flex_rigid[f] && mj_rodHasTwist(m, f)) {
      int ntw = (int)m->flex_bending[m->flex_bendingadr[f]] + 1;
      if (ntw >= 1) {
        size_t req = mj_stackFrameBytes() + effIntBytes(ntw) + 2*effNumBytes(ntw) +
                     (ntw > 1 ? effNumBytes(ntw - 1) : 0);
        twist_apply = mjMAX(twist_apply, req);
      }
    }
  }
  size_t apply = mj_stackFrameBytes() + mj_stackBytes(sn*m->nv, an) +
                 mjMAX(effCholApplyScratch(m, d), twist_apply);
  return apply;
}


// can this dof contribute a damping term to the metric diagonal (model-level check;
// values are velocity-dependent and computed in mj_effShift)
static int dofDampPossible(const mjModel* m, int i) {
  if (mjDISABLED(mjDSBL_DAMPER)) {
    return 0;
  }
  return m->dof_damping[i] > 0 ||
         !mju_isZero(m->dof_dampingpoly + mjNPOLY*i, mjNPOLY) ||
         mj_actuatorHasDamping(m, mjOBJ_JOINT, m->dof_jntid[i]);
}


// fill efm_ck with h * d(spring force)/d(displacement) per joint dof, clamped PSD-safe,
// mirroring the joint-spring structure of mj_springdamper (1D DER rod twist bending stiffness
// is filled by mj_flexPassiveBend1D in the passive pass before mj_effShift); returns any-nonzero
static int effDiagStiff(const mjModel* m, mjData* d, int sleep_filter) {
  int any = 0;
  mjtNum h = m->opt.timestep;
  // zero full array: efm_ck is an unzeroed arena field exposed in mjData
  mju_zero(d->efm_ck, m->nv);
  if (mjDISABLED(mjDSBL_SPRING)) {
    return 0;
  }

  // visit each joint once; when filtering, scan awake dofs and trigger on each joint's first dof
  int count = sleep_filter ? d->nv_awake : m->njnt;
  for (int idx=0; idx < count; idx++) {
    int j = idx;
    if (sleep_filter) {
      int dof = d->dof_awake_ind[idx];
      j = m->dof_jntid[dof];
      if (dof != m->jnt_dofadr[j]) {
        continue;
      }
    }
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
    mjtNum k;

    switch ((mjtJoint) m->jnt_type[j]) {
    case mjJNT_FREE:
      // translation: radial derivative of the spring, isotropic on the 3 slide dofs
      {
        mjtNum dif[3];
        mju_sub3(dif, d->qpos+padr, qspring);
        k = mju_max(0, mjd_xPolyForce(stiffness, spoly, mju_norm3(dif), mjNPOLY, 0));
        d->efm_ck[dadr] = d->efm_ck[dadr+1] = d->efm_ck[dadr+2] = h*k;
        any = any || k > 0;
      }

      // continue with rotations
      dadr += 3;
      padr += 3;
      qspring += 3;
      mjFALLTHROUGH;

    case mjJNT_BALL:
      // rotation: small-angle isotropic treatment of the quaternion spring
      {
        mjtNum dif[3], quat[4];
        mju_copy4(quat, d->qpos+padr);
        mju_normalize4(quat);
        mju_subQuat(dif, quat, qspring);
        k = mju_max(0, mjd_xPolyForce(stiffness, spoly, mju_norm3(dif), mjNPOLY, 0));
        d->efm_ck[dadr] = d->efm_ck[dadr+1] = d->efm_ck[dadr+2] = h*k;
        any = any || k > 0;
      }
      break;

    case mjJNT_SLIDE:
    case mjJNT_HINGE:
      {
        mjtNum x = d->qpos[padr] - qspring[0];
        k = mju_max(0, mjd_xPolyForce(stiffness, spoly, x, mjNPOLY, 0));
        d->efm_ck[dadr] = h*k;
        any = any || k > 0;
      }
      break;
    }
  }

  return any;
}


// compute efm_diag[i] = h*D + h^2*K for a single dof
static inline void effDiagDampDof(const mjModel* m, mjData* d, int i, mjtNum h, int damper) {
  mjtNum damp_deriv = 0;
  if (damper) {
    mjtNum poly[mjNPOLY];
    mju_copy(poly, m->dof_dampingpoly + mjNPOLY*i, mjNPOLY);
    mjtNum damping = m->dof_damping[i]
                     + mj_actuatorDamping(m, mjOBJ_JOINT, m->dof_jntid[i], poly);
    damp_deriv = mju_max(0, mjd_xPolyForce(damping, poly, d->qvel[i], mjNPOLY, 1));
  }
  d->efm_diag[i] = h*damp_deriv + h*d->efm_ck[i];
}


// finalize efm_diag = h*D + h^2*K: the damping derivative is velocity-dependent,
// evaluated here at the velocity stage, matching mj_EulerSkip's coverage but clamped
static void effDiagDamp(const mjModel* m, mjData* d, int sleep_filter) {
  mjtNum h = m->opt.timestep;
  int damper = !mjDISABLED(mjDSBL_DAMPER);

  if (!sleep_filter) {
    int nv = m->nv;
    for (int i=0; i < nv; i++) {
      effDiagDampDof(m, d, i, h, damper);
    }
  } else {
    int nv_awake = d->nv_awake;
    const int* dof_ind = d->dof_awake_ind;
    for (int v=0; v < nv_awake; v++) {
      effDiagDampDof(m, d, dof_ind[v], h, damper);
    }
  }
}


// accumulate sc * efm_K[i..i+2, :] * vec into res[i..i+2] for a 3x3-blocked CSR row triple
static inline void effAddRowTripleMul(mjtNum* res, int i, mjtNum sc, const int* rowadr,
                                      const int* rownnz, const int* colind, const mjtNum* val,
                                      const mjtNum* vec) {
  int ra0 = rowadr[i];
  const mjtNum* v0 = val + ra0;
  const mjtNum* v1 = val + rowadr[i+1];
  const mjtNum* v2 = val + rowadr[i+2];
  const int* ci = colind + ra0;
  int nnz = rownnz[i];
  mjtNum r0 = 0, r1 = 0, r2 = 0;
  for (int j = 0; j < nnz; j += 3) {
    int c = ci[j];
    mjtNum x0 = vec[c], x1 = vec[c+1], x2 = vec[c+2];
    r0 += v0[j]*x0 + v0[j+1]*x1 + v0[j+2]*x2;
    r1 += v1[j]*x0 + v1[j+1]*x1 + v1[j+2]*x2;
    r2 += v2[j]*x0 + v2[j+1]*x1 + v2[j+2]*x2;
  }
  res[i]   += sc * r0;
  res[i+1] += sc * r1;
  res[i+2] += sc * r2;
}


// compute the flex stiffness shift efm_c += -h * K_flex * qvel from the already-assembled
// simple CSR d->efm_K when every assembled flex has K_CSR = (s1 + s2*damp) * K_spring and no
// body triple is shared by flexes with different dampings; flex_awake (if non-NULL) marks awake
// non-rigid flexes; returns 1 if applied, 0 for fallback
static int effShiftFlexCSR(const mjModel* m, mjData* d, mjtNum h, const mjtByte* flex_awake) {
  if (!d->nefmK || !d->nefmdof || efmGeneralCSR(d) || h <= 0) {
    return 0;
  }
  mjtNum s1 = h * h;
  mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h;
  int interp_asm = mjd_flexInterpAssemblable(m);

  // check every flex assembled into d->efm_K: 1D rods mix distinct Wk/Wd when damped and include
  // torsion blocks in d->efm_K that the matrix-free shift drops for negative scale, so bail out
  // for all assembled 1D rods; also detect uniform vs per-flex damping
  int any_asm = 0, uniform = 1;
  mjtNum damp0 = -1;
  for (int f=0; f < m->nflex; f++) {
    if (flex_awake && !flex_awake[f]) {
      continue;
    }
    int is_interp = interp_asm && mjd_flexInterp_processed(m, f);
    int is_std = m->flex_interp[f] <= 0 &&
                 mjd_flexStiff_active(m, f, /*flg_bend=*/1, /*flg_stretch=*/1);
    if (!is_interp && !is_std) {
      continue;
    }
    if (is_std && m->flex_interp[f] == 0 && m->flex_dim[f] == 1) {
      return 0;
    }
    mjtNum df = mj_effFlexDamping(m, f);
    if (!any_asm) {
      damp0 = df;
      any_asm = 1;
    } else if (df != damp0) {
      uniform = 0;
    }
  }
  if (!any_asm) {
    return 0;
  }

  const int* dofid = d->efm_dofid;
  const int* rowadr = d->efm_K_rowadr;
  const int* rownnz = d->efm_K_rownnz;
  const int* colind = d->efm_K_colind;
  const mjtNum* val = d->efm_K_val;
  const mjtNum* vec = d->qvel;
  mjtNum* res = d->efm_c;
  int nb = d->nefmdof;

  if (uniform) {
    mjtNum sc = -h / (s1 + s2 * damp0);
    for (int k = 0; k < nb; k++) {
      effAddRowTripleMul(res, dofid[k], sc, rowadr, rownnz, colind, val, vec);
    }
  } else {
    // distinct dampings across flexes: map each dof triple to its unique flex damping; bail out
    // if two differently-damped flexes share a body
    mj_markStack(d);
    mjtNum* dof_damp = mjSTACKALLOC(d, m->nv, mjtNum);
    for (int i = 0; i < m->nv; i++) {
      dof_damp[i] = -1;
    }
    int conflict = 0;
    for (int f=0; f < m->nflex && !conflict; f++) {
      if (flex_awake && !flex_awake[f]) {
        continue;
      }
      int is_interp = interp_asm && mjd_flexInterp_processed(m, f);
      int is_std = m->flex_interp[f] <= 0 &&
                   mjd_flexStiff_active(m, f, /*flg_bend=*/1, /*flg_stretch=*/1);
      if (!is_interp && !is_std) {
        continue;
      }
      mjtNum df = mj_effFlexDamping(m, f);
      int use_nodes = is_interp || m->flex_interp[f] < 0;
      int count = use_nodes ? m->flex_nodenum[f] : m->flex_vertnum[f];
      const int* bid = use_nodes ? (m->flex_nodebodyid + m->flex_nodeadr[f])
                                 : (m->flex_vertbodyid + m->flex_vertadr[f]);
      for (int p = 0; p < count; p++) {
        int b = bid[p];
        if (b < 0) continue;
        b = m->body_weldid[b];
        if (m->body_dofnum[b] != 3) continue;
        int da = m->body_dofadr[b];
        if (dof_damp[da] >= 0 && dof_damp[da] != df) {
          conflict = 1;
          break;
        }
        dof_damp[da] = df;
      }
    }
    if (conflict) {
      mj_freeStack(d);
      return 0;
    }
    for (int k = 0; k < nb; k++) {
      int i = dofid[k];
      mjtNum df = dof_damp[i];
      if (df < 0) continue;
      effAddRowTripleMul(res, i, -h / (s1 + s2 * df), rowadr, rownnz, colind, val, vec);
    }
    mj_freeStack(d);
  }

  // apply any remaining matrix-free (non-assembled) flexes individually
  if (!effNoMatrixFree(d)) {
    for (int f=0; f < m->nflex; f++) {
      // skip rigid and sleeping flexes
      if (m->flex_rigid[f] || (flex_awake && !flex_awake[f])) {
        continue;
      }

      // volumetric interpolated flexes when not assembled into efm_K
      if (m->flex_interp[f] > 0) {
        if (!interp_asm && mjd_flexInterp_processed(m, f)) {
          mjd_flexInterp_mulRange(m, d, d->efm_c, d->qvel, h, 0, d->flexelem_krot,
                                  f, f+1, /*sleep_filter=*/0, NULL);
        }
      }

      // standard and cage flexes not assembled into efm_K
      else if (!mjd_flexStiff_active(m, f, /*flg_bend=*/1, /*flg_stretch=*/1)) {
        mjd_flexBend_mulRange(m, d, d->efm_c, d->qvel, -h, 0, f, f+1);
        mjd_flexStretch_mulRange(m, d, d->efm_c, d->qvel, -h, 0, f, f+1);
      }
    }
  }
  return 1;
}


// refresh the velocity-stage values of the active metric: the smooth-force shift
// c = -h*K*qvel and the diagonal (its damping part is velocity-dependent). No allocation
// here, mirroring the efc value refresh pattern. Called from the velocity stage only,
// after the derived velocities (ten_velocity, body velocities) it reads are computed;
// every consumer of the values runs at the actuation stage or later
void mj_effShift(const mjModel* m, mjData* d) {
  if (!d->efm_active) {
    return;
  }
  mjtNum h = m->opt.timestep;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  mju_zero(d->efm_c, m->nv);

  // flex stiffness shift, absent when the spring force is disabled
  if (!mjDISABLED(mjDSBL_SPRING) && m->nflex > 0) {
    // cache awake non-rigid flexes once across effShiftFlexCSR, fallback, and twist loops
    int flex_sleep = 0;
    mjtByte* flex_awake = NULL;
    if (sleep_filter) {
      mj_markStack(d);
      flex_awake = mjSTACKALLOC(d, m->nflex, mjtByte);
      flex_sleep = effMarkAwakeFlex(m, d, flex_awake);
      if (flex_sleep <= 0) {
        mj_freeStack(d);
        flex_awake = NULL;
      }
    }

    if (flex_sleep >= 0) {
      if (!effShiftFlexCSR(m, d, h, flex_awake)) {
        mjd_flexInterp_mulRange(m, d, d->efm_c, d->qvel, h, 0, d->flexelem_krot,
                                0, m->nflex, flex_awake != NULL, flex_awake);
        if (!flex_awake) {
          mjd_flexBend_mul(m, d, d->efm_c, d->qvel, -h, 0);
          mjd_flexStretch_mul(m, d, d->efm_c, d->qvel, -h, 0);
        } else {
          for (int f=0; f < m->nflex; f++) {
            if (flex_awake[f] && m->flex_interp[f] <= 0) {
              mjd_flexBend_mulRange(m, d, d->efm_c, d->qvel, -h, 0, f, f+1);
              mjd_flexStretch_mulRange(m, d, d->efm_c, d->qvel, -h, 0, f, f+1);
            }
          }
        }
      }

      // 1D DER rod torsional coupling shift: -h * 2*kt * (qvel[dof1] - qvel[dof0]); the bending
      // stiffness of the twist angles is diagonal, in efm_ck
      if (mj_effCouplings(m)) {
        for (int f=0; f < m->nflex; f++) {
          if (m->flex_rigid[f] || !mj_rodHasTwist(m, f) || (flex_awake && !flex_awake[f])) {
            continue;
          }
          const mjtNum* b = m->flex_bending + m->flex_bendingadr[f];
          int nhinge = (int)b[0];
          for (int hi = 0; hi < nhinge; hi++) {
            int dof0, dof1;
            mjtNum hk = effTwistHinge(m, f, hi, h, 0, &dof0, &dof1);
            if (!hk) {
              continue;
            }
            mjtNum w0 = (dof0 >= 0) ? d->qvel[dof0] : 0;
            mjtNum w1 = (dof1 >= 0) ? d->qvel[dof1] : 0;
            mjtNum ckv = hk * (w1 - w0);
            if (dof1 >= 0) {
              d->efm_c[dof1] -= ckv;
            }
            if (dof0 >= 0) {
              d->efm_c[dof0] += ckv;
            }
          }
        }
      }
    }

    if (flex_awake) {
      mj_freeStack(d);
    }
  }

  // contact: -h*K_contact*v from any packed normal rows (conid >= 0); tangent friction rows
  // (conid < 0) are pure dampers; each normal row's scale carries h^2*k, so the shift's
  // -h*K*v is -(1/h)*scale*row'(row.v)
  for (int adr=0; adr < d->nefmcon; ) {
    int nnz = d->efm_con_ind[adr];
    if (d->efm_con_ind[adr+1] >= 0) {
      const int* colind = d->efm_con_ind + adr + 2;
      const mjtNum* val = d->efm_con_val + adr + 2;
      mjtNum dot = 0;
      for (int a=0; a < nnz; a++) {
        dot += val[a] * d->qvel[colind[a]];
      }
      dot *= -d->efm_con_val[adr] / h;
      for (int a=0; a < nnz; a++) {
        d->efm_c[colind[a]] += dot * val[a];
      }
    }
    adr += 2 + nnz;
  }

  // per-dof diagonal classes
  if (d->efm_diag) {
    effDiagDamp(m, d, sleep_filter);

    // stiffness shift
    if (!sleep_filter) {
      int nv = m->nv;
      for (int i=0; i < nv; i++) {
        d->efm_c[i] -= d->efm_ck[i] * d->qvel[i];
      }
    } else {
      int nv_awake = d->nv_awake;
      const int* dof_ind = d->dof_awake_ind;
      for (int v=0; v < nv_awake; v++) {
        int i = dof_ind[v];
        d->efm_c[i] -= d->efm_ck[i] * d->qvel[i];
      }
    }
  }

  // tendon values: stiffness at the current deadband displacement, damping at the current
  // tendon velocity, both clamped PSD-safe, mirroring the passive-force expressions
  for (int t=0; t < d->nefmT; t++) {
    int i = d->efm_tid[t];

    mjtNum k = 0, b = 0, dTdx, dTdv;
    if (mj_tendonCable(m, d, i, NULL, NULL, NULL, &dTdx, &dTdv)) {
      k = mju_max(0, dTdx);
      b = mju_max(0, dTdv);
    } else {
      if (!mjDISABLED(mjDSBL_SPRING)) {
        mjtNum length = d->ten_length[i];
        const mjtNum* lengthspring = m->tendon_plasticadr[i] >= 0 ?
                                     d->plastic + m->tendon_plasticadr[i] :
                                     m->tendon_lengthspring + 2*i;
        mjtNum lower = lengthspring[0];
        mjtNum upper = lengthspring[1];
        mjtNum x = (length > upper) ? length - upper : (length < lower) ? length - lower : 0;
        if (x) {
          k = mju_max(0, mjd_xPolyForce(m->tendon_stiffness[i],
                                        m->tendon_stiffnesspoly + mjNPOLY*i, x, mjNPOLY, 0));
        }
      }

      if (!mjDISABLED(mjDSBL_DAMPER)) {
        mjtNum dpoly[mjNPOLY];
        mju_copy(dpoly, m->tendon_dampingpoly + mjNPOLY*i, mjNPOLY);
        mjtNum damping = m->tendon_damping[i] + mj_actuatorDamping(m, mjOBJ_TENDON, i, dpoly);
        b = mju_max(0, mjd_xPolyForce(damping, dpoly, d->ten_velocity[i], mjNPOLY, 1));
      }
    }

    d->efm_ts[t] = h*h*k + h*b;
    d->efm_tk[t] = h*k;

    // stiffness shift: c -= h*k * ten_velocity * J'
    if (k) {
      mjtNum ckv = d->efm_tk[t] * d->ten_velocity[i];
      int end = m->ten_J_rowadr[i] + m->ten_J_rownnz[i];
      for (int j=m->ten_J_rowadr[i]; j < end; j++) {
        d->efm_c[m->ten_J_colind[j]] -= ckv * d->ten_J[j];
      }
    }
  }


  // fluid drag blocks: assemble the drag-only passive-fluid velocity derivative into stack
  // scratch in qDeriv's shape (qDeriv itself is user-facing), gather into M's sparsity
  // pattern, scale by -h. The inertia-box drag derivative is negative semidefinite term by
  // term; the ellipsoid one is not (its symmetric part is indefinite for slender shapes) and
  // is projected per geom (mjd_ellipsoidFluid). Lift and added-mass terms are excluded and
  // integrate explicitly
  if (d->efm_fluid) {
    mj_markStack(d);
    mjtNum* scratch = mjSTACKALLOC(d, m->nD, mjtNum);
    if (!sleep_filter) {
      mju_zero(scratch, m->nD);
    } else {
      mju_zeroSparse(scratch, m->D_rownnz, m->D_rowadr, d->dof_awake_ind, d->nv_awake);
    }
    int nbody = sleep_filter ? d->nbody_awake : m->nbody;
    for (int b=0; b < nbody; b++) {
      int i = sleep_filter ? d->body_awake_ind[b] : b;
      if (m->body_mass[i] < mjMINVAL) {
        continue;
      }
      int use_ellipsoid_model = 0;
      for (int j=0; j < m->body_geomnum[i] && use_ellipsoid_model == 0; j++) {
        use_ellipsoid_model += (m->geom_fluid[mjNFLUID*(m->body_geomadr[i] + j)] > 0);
      }
      if (use_ellipsoid_model) {
        mjd_ellipsoidFluid(m, d, scratch, i, /*flg_dragonly=*/1);
      } else {
        mjd_inertiaBoxFluid(m, d, scratch, i);
      }
    }
    if (!sleep_filter) {
      mju_gather(d->efm_fluid, scratch, m->mapD2M, m->nC);
      mju_scl(d->efm_fluid, d->efm_fluid, -h, m->nC);
    } else {
      for (int v=0; v < d->nv_awake; v++) {
        int i = d->dof_awake_ind[v];
        int adr = m->M_rowadr[i], nnz = m->M_rownnz[i];
        if (nnz > 0) {
          mju_gather(d->efm_fluid + adr, scratch, m->mapD2M + adr, nnz);
          mju_scl(d->efm_fluid + adr, d->efm_fluid + adr, -h, nnz);
        }
      }
    }
    mj_freeStack(d);
  }

  // velocity-dependent diagonal/fluid updates invalidate a previously factored effChol
  // (e.g. mj_forwardSkip re-running the velocity stage without mj_effBuild)
  if ((d->efm_diag || d->efm_fluid) && effCholReserved(d) && d->efm_L[0] == 1) {
    d->efm_L[0] = EFF_CHOL_PENDING;
  }
}


// actuation-stage refresh of the metric: actuator gain scalars (ctrl- and state-dependent,
// so evaluated after mj_fwdActuation), their smooth-force shift, and the backbone factor
// qH = M + diag(h*D + h^2*K) + tendon and actuator diagonals. The backbone is the part of
// the metric inside M's kinematic-tree sparsity -- every class's diagonal projection plus
// the fluid blocks -- so mj_factorI factors it with no fill-in; it is the exact metric
// when no coupling terms exist, the preconditioner otherwise, and the only metric the dual
// solvers ever see (mj_makeY). Idempotent: actuation-stage objects are rebuilt from
// scratch, so re-running the stage (mj_forwardSkip) is safe. Under sleep, rows of sleeping
// trees may hold stale M values: harmless, M and its factor are block-diagonal by tree and
// only awake rows are ever gathered or solved. If flg_factor is 0 the backbone is assembled
// (efm_sdiag reads its diagonal) but not factored, leaving qH unfactored: inverse dynamics
// only multiplies by the metric, and needs the factor only for the exact constraint diagonal
void mj_effActuation(const mjModel* m, mjData* d, int flg_factor) {
  if (!d->efm_active) {
    return;
  }
  int nv = m->nv;
  mjtNum h = m->opt.timestep;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

  // actuator gains, clamped to the stabilizing sign
  d->nefmA = 0;
  if (d->efm_aid) {
    // zero full array: half-awake multi-tree actuators (explicit sleep="allowed") accumulate
    // into sleeping columns, keeping mj_effActuation idempotent across skip calls
    mju_zero(d->efm_ca, nv);
    for (int i=0; i < m->nactuator; i++) {
      if (!mj_effActuatorPossible(m, i) || mjd_actuatorDerivSkip(m, d, i, sleep_filter)) {
        continue;
      }
      mjtNum gv = mju_max(0, -mjd_actuatorVelDeriv(m, d, i));
      mjtNum gp = mju_max(0, -mjd_actuatorLenDeriv(m, d, i));
      if (m->flg_efficiency && !mjDISABLED(mjDSBL_FRICTIONLOSS) && !mjDISABLED(mjDSBL_CONSTRAINT)) {
        const mjtNum* eta = m->actuator_efficiency + 2*i;
        if (eta[0] < 1 || eta[1] < 1) {
          mjtNum mu_dif;
          mj_actuatorEfficiencyMu(eta, NULL, &mu_dif);
          mjtNum scale = 1 - mu_dif;
          gv *= scale;
          gp *= scale;
        }
      }
      if (!gv && !gp) {
        continue;
      }
      int t = d->nefmA++;
      d->efm_aid[t] = i;
      d->efm_as[t] = h*h*gp + h*gv;
      d->efm_ak[t] = h*gp;

      // stiffness shift: ca -= h*gp * actuator_velocity * moment'
      if (gp) {
        int oadr = m->actuator_outadr[i];
        for (int k=0; k < m->actuator_outnum[i]; k++) {
          int r = oadr + k;
          mjtNum ckv = d->efm_ak[t] * d->actuator_velocity[r];
          int end = d->moment_rowadr[r] + d->moment_rownnz[r];
          for (int j=d->moment_rowadr[r]; j < end; j++) {
            d->efm_ca[d->moment_colind[j]] -= ckv * d->actuator_moment[j];
          }
        }
      }
    }
  }

  // factor the backbone qH = M + all metric diagonals
  if (mj_effUseQH(d)) {
    int nv_loop = sleep_filter ? d->nv_awake : nv;
    const int* dof_ind = sleep_filter ? d->dof_awake_ind : NULL;
    if (!sleep_filter) {
      mju_copy(d->qH, d->M, m->nC);
    } else {
      mju_copySparse(d->qH, d->M, m->M_rownnz, m->M_rowadr, dof_ind, nv_loop);
    }
    if (d->efm_diag) {
      if (!sleep_filter) {
        for (int i=0; i < nv; i++) {
          d->qH[m->M_rowadr[i] + m->M_rownnz[i] - 1] += d->efm_diag[i];
        }
      } else {
        for (int v=0; v < nv_loop; v++) {
          int i = dof_ind[v];
          d->qH[m->M_rowadr[i] + m->M_rownnz[i] - 1] += d->efm_diag[i];
        }
      }
      for (int t=0; t < d->nefmT; t++) {
        mjtNum s = d->efm_ts[t];
        if (!s) {
          continue;
        }
        int i = d->efm_tid[t];
        int end = m->ten_J_rowadr[i] + m->ten_J_rownnz[i];
        for (int j=m->ten_J_rowadr[i]; j < end; j++) {
          int c = m->ten_J_colind[j];
          d->qH[m->M_rowadr[c] + m->M_rownnz[c] - 1] += s * d->ten_J[j] * d->ten_J[j];
        }
      }
      for (int t=0; t < d->nefmA; t++) {
        mjtNum s = d->efm_as[t];
        int i = d->efm_aid[t];
        int oadr = m->actuator_outadr[i];
        for (int k=0; k < m->actuator_outnum[i]; k++) {
          int r = oadr + k;
          int end = d->moment_rowadr[r] + d->moment_rownnz[r];
          for (int j=d->moment_rowadr[r]; j < end; j++) {
            int c = d->moment_colind[j];
            if (sleep_filter && !d->tree_awake[m->dof_treeid[c]]) {
              continue;
            }
            d->qH[m->M_rowadr[c] + m->M_rownnz[c] - 1] +=
                s * d->actuator_moment[j] * d->actuator_moment[j];
          }
        }
      }
      // 1D DER rod torsional coupling diagonal
      mjEffRank1Iter it_tw = {.cls = 3};
      mjEffRank1 e_tw;
      while (mj_effRank1Next(m, d, &it_tw, &e_tw, /*flg_contact=*/0)) {
        for (int j=0; j < e_tw.nnz; j++) {
          int c = e_tw.colind[j];
          d->qH[m->M_rowadr[c] + m->M_rownnz[c] - 1] += e_tw.scale * e_tw.val[j] * e_tw.val[j];
        }
      }
      // fluid drag blocks share M's sparsity: add the full pattern
      if (d->efm_fluid) {
        if (!sleep_filter) {
          mju_addTo(d->qH, d->efm_fluid, m->nC);
        } else {
          for (int v=0; v < nv_loop; v++) {
            int i = dof_ind[v];
            int adr = m->M_rowadr[i], nnz = m->M_rownnz[i];
            if (nnz > 0) {
              mju_addTo(d->qH + adr, d->efm_fluid + adr, nnz);
            }
          }
        }
      }

      // record the diagonal additions for metric-consistent regularization
      if (!sleep_filter) {
        for (int i=0; i < nv; i++) {
          int diag = m->M_rowadr[i] + m->M_rownnz[i] - 1;
          d->efm_sdiag[i] = d->qH[diag] - d->M[diag];
        }
      } else {
        for (int v=0; v < nv_loop; v++) {
          int i = dof_ind[v];
          int diag = m->M_rowadr[i] + m->M_rownnz[i] - 1;
          d->efm_sdiag[i] = d->qH[diag] - d->M[diag];
        }
      }
    }

    // flex stiffness CSR diagonal on standalone 3-dof slider trees joins the qH backbone factor
    // (articulated trees keep M + efm_sdiag so parent-child inertia couplings are not distorted by
    // adding diag(efm_K) without efm_K's off-diagonals; added after recording efm_sdiag so
    // diagapprox efc_diagA/efc_R/efc_D are unchanged, while mj_makeYNumeric whitens against d->qH
    // so diagexact and dual AR include this diagonal)
    if (d->nefmK) {
      // when sleep_filter is set, dof_awake_ind is ascending and effSimpleTriple + tree_dofnum==3
      // keeps all 3 dofs of an awake tree consecutive, so v += 3 skips only the triple just added
      for (int v=0; v < nv_loop; ) {
        int i = sleep_filter ? dof_ind[v] : v;
        if (effSimpleTriple(m, i) && m->tree_dofnum[m->dof_treeid[i]] == 3) {
          for (int r=0; r < 3; r++) {
            int row = i + r;
            int adr = d->efm_K_rowadr[row], nnz = d->efm_K_rownnz[row];
            for (int j=adr; j < adr + nnz; j++) {
              if (d->efm_K_colind[j] == row) {
                d->qH[m->M_rowadr[row]+m->M_rownnz[row]-1] += d->efm_K_val[j];
                break;
              }
            }
          }
          v += 3;
        } else {
          v++;
        }
      }
    }

    if (flg_factor) {
      mj_factorI(d->qH, d->qHDiagInv, nv_loop,
                 m->M_rownnz, m->M_rowadr, m->M_colind, dof_ind);
    }
  }

  // actuation-stage diagonal updates invalidate a previously factored effChol
  // (e.g. mj_forwardSkip re-running only the actuation stage)
  if (d->nefmA && effCholReserved(d) && d->efm_L[0] == 1) {
    d->efm_L[0] = EFF_CHOL_PENDING;
  }
}


// island of flex f, or -1 if none of its bodies belong to an island. All awake trees of a
// metric-coupled flex share one island (unionConstraintTrees), so the first dynamic body in an
// island decides membership
static int flexIsland(const mjModel* m, const mjData* d, int f) {
  int num = m->flex_interp[f] ? m->flex_nodenum[f] : m->flex_vertnum[f];
  int adr = m->flex_interp[f] ? m->flex_nodeadr[f] : m->flex_vertadr[f];
  const int* bodyid = m->flex_interp[f] ? m->flex_nodebodyid : m->flex_vertbodyid;
  for (int j=0; j < num; j++) {
    int tree = m->body_treeid[bodyid[adr+j]];
    if (tree >= 0 && d->tree_island[tree] >= 0) {
      return d->tree_island[tree];
    }
  }
  if (mj_rodHasTwist(m, f)) {
    int nedge = (int)m->flex_bending[m->flex_bendingadr[f]] + 1;
    for (int e = 0; e < nedge; e++) {
      int jnt = mj_rodChainTwistJnt(m, f, e);
      if (jnt >= 0) {
        int tree = m->body_treeid[m->jnt_bodyid[jnt]];
        if (tree >= 0 && d->tree_island[tree] >= 0) {
          return d->tree_island[tree];
        }
      }
    }
  }
  return -1;
}


// does flex f require the matrix-free stiffness path (not covered by the CSR)?
static int flexMatrixFree(const mjModel* m, const mjData* d, int f, int interp_asm, int gen_csr) {
  if (gen_csr) {
    return 0;
  }
  int mf;
  if (m->flex_interp[f] > 0) {
    mf = !interp_asm && mjd_flexInterp_processed(m, f);
  } else {
    mf = mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, /*flg_general=*/1) &&
         (!d->nefmK || !mj_flexSimple(m, f));
  }
  if (!mf) {
    return 0;
  }
  if (mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree &&
      mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
    return 0;
  }
  return 1;
}


// build CSR-style per-island lists of covered triples and matrix-free flexes
// in the tail of d->efm_L once per step, avoiding O(nefmdof + nflex) scans per island
// per CG iteration
static void effIslandBuild(const mjModel* m, mjData* d) {
  int nisland = d->nisland;
  int nb = d->nefmdof;
  int ntail = effIslandTail(m, d, nb);
  mjtNum* tail = (mjtNum*)mj_arenaAllocByte(d, sizeof(mjtNum)*(size_t)ntail, _Alignof(mjtNum));
  if (!tail) {
    return;
  }
  d->efm_L = tail;
  d->nefmL = ntail;

  mju_zero(tail, ntail);
  tail[0] = EFF_ISLAND_TAG;
  int* A = (int*)(tail + EFF_HDR);
  A[0] = nisland;
  A[1] = nb;
  A[2] = m->nflex;
  mjEffIsland isl;
  effIslandPackLayout(A, &isl);

  mju_zeroInt(isl.cov_adr, nisland + 1);
  for (int k=0; k < nb; k++) {
    int island = d->dof_island[d->efm_dofid[k]];
    if (island >= 0 && island < nisland) {
      isl.cov_adr[island+1]++;
    }
  }
  for (int c=0; c < nisland; c++) {
    isl.cov_adr[c+1] += isl.cov_adr[c];
  }
  for (int k=0; k < nb; k++) {
    int island = d->dof_island[d->efm_dofid[k]];
    if (island >= 0 && island < nisland) {
      isl.cov_ind[isl.cov_adr[island]++] = k;
    }
  }
  for (int c=nisland; c > 0; c--) {
    isl.cov_adr[c] = isl.cov_adr[c-1];
  }
  isl.cov_adr[0] = 0;

  mju_zeroInt(isl.flex_adr, nisland + 1);
  int gen_csr = efmGeneralCSR(d);
  int interp_asm = d->nefmK && (gen_csr || mjd_flexInterpAssemblable(m));
  int any_mf = 0;
  for (int f=0; f < m->nflex; f++) {
    if (!flexMatrixFree(m, d, f, interp_asm, gen_csr)) {
      continue;
    }
    any_mf = 1;
    int island = flexIsland(m, d, f);
    if (island >= 0 && island < nisland) {
      isl.flex_adr[island + 1]++;
    }
  }
  if (any_mf) {
    A[2] |= EFF_CHOL_MF_BIT;
    for (int c=0; c < nisland; c++) {
      isl.flex_adr[c + 1] += isl.flex_adr[c];
    }
    for (int f=0; f < m->nflex; f++) {
      if (!flexMatrixFree(m, d, f, interp_asm, gen_csr)) {
        continue;
      }
      int island = flexIsland(m, d, f);
      if (island >= 0 && island < nisland) {
        isl.flex_ind[isl.flex_adr[island]++] = f;
      }
    }
    for (int c=nisland; c > 0; c--) {
      isl.flex_adr[c] = isl.flex_adr[c - 1];
    }
    isl.flex_adr[0] = 0;
  }
}


// island-local 3-row blocked CSR row product; returns 1 if a column falls outside the island
static inline int effMulAddRow3Island(mjtNum* restrict r, const mjtNum* restrict x,
                                      const int* restrict dof2idof, int idofadr, int nv,
                                      int li, const mjtNum* restrict v0,
                                      const mjtNum* restrict v1, const mjtNum* restrict v2,
                                      const int* restrict ci, int nnz) {
  mjtNum r0 = 0, r1 = 0, r2 = 0;
  for (int j=0; j < nnz; j += 3) {
    int lc = dof2idof[ci[j]] - idofadr;
    if ((unsigned)lc > (unsigned)(nv - 3)) {
      return 1;
    }
    mjtNum x0 = x[lc], x1 = x[lc+1], x2 = x[lc+2];
    r0 += v0[j]*x0 + v0[j+1]*x1 + v0[j+2]*x2;
    r1 += v1[j]*x0 + v1[j+1]*x1 + v1[j+2]*x2;
    r2 += v2[j]*x0 + v2[j+1]*x1 + v2[j+2]*x2;
  }
  r[li]   += r0;
  r[li+1] += r1;
  r[li+2] += r2;
  return 0;
}


// island-local scalar CSR row product; returns 1 if a column falls outside the island
static inline int effMulAddRowIsland(mjtNum* restrict r, const mjtNum* restrict x,
                                     const int* restrict dof2idof, int idofadr, int nv,
                                     int li, const mjtNum* restrict v,
                                     const int* restrict ci, int nnz) {
  mjtNum acc = 0;
  for (int j=0; j < nnz; j++) {
    int lc = dof2idof[ci[j]] - idofadr;
    if ((unsigned)lc >= (unsigned)nv) {
      return 1;
    }
    acc += v[j] * x[lc];
  }
  r[li] += acc;
  return 0;
}


// island-local metric product res += S*vec: the diagonal classes, fluid blocks, rank-1 terms,
// and flex stiffness of the island, with vectors in island-local dof coordinates
void mj_effMulAddIsland(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                        int island) {
  // single island covering all dofs with no matrix-free flexes: maps are identity
  if (d->nisland == 1 && d->nidof == m->nv &&
      (efmGeneralCSR(d) || effNoMatrixFree(d))) {
    mj_effMulAdd(m, d, res, vec, /*flg_contact=*/1);
    return;
  }

  int nv = d->island_nv[island];
  int idofadr = d->island_idofadr[island];
  const int* idof2dof = d->map_idof2dof + idofadr;
  const int* dof2idof = d->map_dof2idof;

  if (d->efm_diag) {
    const mjtNum* diag = d->efm_diag;
    for (int k=0; k < nv; k++) {
      res[k] += diag[idof2dof[k]] * vec[k];
    }
  }

  // fluid drag blocks: M-row columns are ancestor dofs, guaranteed in the same island
  if (d->efm_fluid) {
    const mjtNum* fluid = d->efm_fluid;
    for (int k=0; k < nv; k++) {
      int i = idof2dof[k];
      int start = m->M_rowadr[i];
      int diag = start + m->M_rownnz[i] - 1;
      mjtNum xk = vec[k];
      mjtNum acc = fluid[diag] * xk;
      for (int a=start; a < diag; a++) {
        int kc = dof2idof[m->M_colind[a]] - idofadr;
        mjtNum F = fluid[a];
        acc += F * vec[kc];
        res[kc] += F * xk;
      }
      res[k] += acc;
    }
  }

  // the island's non-contact rank-1 terms: every tree an entry touches shares the island
  // (union-find merges the support), so the first column decides membership
  mjEffRank1Iter it = {0};
  mjEffRank1 e;
  while (mj_effRank1Next(m, d, &it, &e, /*flg_contact=*/0)) {
    if (d->tree_island[m->dof_treeid[e.colind[0]]] != island) {
      continue;
    }
    mjtNum dot = 0;
    for (int j=0; j < e.nnz; j++) {
      dot += e.val[j] * vec[dof2idof[e.colind[j]] - idofadr];
    }
    dot *= e.scale;
    for (int j=0; j < e.nnz; j++) {
      res[dof2idof[e.colind[j]] - idofadr] += dot * e.val[j];
    }
  }

  // metric contacts: use aggregated lower-triangle CSR (O(island_nv + island_nnz), no
  // cross-island scans) when beneficial, otherwise walk the packed rows
  if (d->nefmcon && !effConKMulAdd(d, res, vec, island)) {
    const int* ind = d->efm_con_ind;
    const mjtNum* val = d->efm_con_val;
    for (int adr=0; adr < d->nefmcon; ) {
      int nnz = ind[adr];
      mjtNum s = val[adr];
      const int* ci = ind + adr + 2;
      const mjtNum* rv = val + adr + 2;
      adr += 2 + nnz;
      if (!s || !nnz || d->tree_island[m->dof_treeid[ci[0]]] != island) {
        continue;
      }
      mjtNum dot = 0;
      for (int j=0; j < nnz; j++) {
        dot += rv[j] * vec[dof2idof[ci[j]] - idofadr];
      }
      dot *= s;
      for (int j=0; j < nnz; j++) {
        res[dof2idof[ci[j]] - idofadr] += dot * rv[j];
      }
    }
  }

  mjEffIsland isl;
  int has_isl = effIslandStep(d, &isl);
  int gen_csr = efmGeneralCSR(d);

  // flex stiffness CSR restricted to the island's covered triples.
  // Invariant: all dynamic trees of a metric-coupled flex are awake or asleep together (sleeping
  // acts on whole islands in mj_sleep and wakes whole cycles in mj_wakeIsland, and
  // unionConstraintTrees unions all awake trees of a metric-coupled flex into one island), so
  // every column in row i belongs to the same island as i.
  if (d->nefmK) {
    const int* rowadr = d->efm_K_rowadr;
    const int* rownnz = d->efm_K_rownnz;
    const int* colind = d->efm_K_colind;
    const mjtNum* val = d->efm_K_val;
    int col_err = 0;
    if (d->nefmdof && !gen_csr && has_isl) {
      const int* dofid = d->efm_dofid;
      const int* cov_ind = isl.cov_ind;
      int p_end = isl.cov_adr[island+1];
      for (int p=isl.cov_adr[island]; p < p_end; p++) {
        int i = dofid[cov_ind[p]];
        int ra0 = rowadr[i];
        col_err = effMulAddRow3Island(res, vec, dof2idof, idofadr, nv, dof2idof[i] - idofadr,
                                      val + ra0, val + rowadr[i+1], val + rowadr[i+2],
                                      colind + ra0, rownnz[i]);
        if (col_err) {
          break;
        }
      }
    } else if (d->nefmdof && !gen_csr) {
      for (int k=0; k < nv; ) {
        int i = idof2dof[k];
        int nnz = rownnz[i];
        if (!nnz) {
          k++;
          continue;
        }
        int ra0 = rowadr[i];
        if (k + 2 < nv && idof2dof[k+1] == i+1 && idof2dof[k+2] == i+2 &&
            rownnz[i+1] == nnz && rownnz[i+2] == nnz && (nnz % 3) == 0) {
          col_err = effMulAddRow3Island(res, vec, dof2idof, idofadr, nv, k,
                                        val + ra0, val + rowadr[i+1], val + rowadr[i+2],
                                        colind + ra0, nnz);
          k += 3;
        } else {
          col_err = effMulAddRowIsland(res, vec, dof2idof, idofadr, nv, k,
                                       val + ra0, colind + ra0, nnz);
          k++;
        }
        if (col_err) {
          break;
        }
      }
    } else {
      for (int k=0; k < nv; k++) {
        int i = idof2dof[k];
        int nnz = rownnz[i];
        if (!nnz) {
          continue;
        }
        int ra0 = rowadr[i];
        col_err = effMulAddRowIsland(res, vec, dof2idof, idofadr, nv, k,
                                     val + ra0, colind + ra0, nnz);
        if (col_err) {
          break;
        }
      }
    }
    if (col_err) {
      mjERROR("flex stiffness column outside island %d", island);  // SHOULD NOT OCCUR
    }
  }

  // matrix-free fallback for flexes in this island not covered by the CSR
  int has_mf = (!gen_csr && has_isl) ? (isl.flex_adr[island] < isl.flex_adr[island+1]) : 0;
  int interp_asm = d->nefmK && (gen_csr || mjd_flexInterpAssemblable(m));
  if (!gen_csr && !has_isl && !effNoMatrixFree(d)) {
    for (int f=0; f < m->nflex; f++) {
      if (flexMatrixFree(m, d, f, interp_asm, gen_csr) && flexIsland(m, d, f) == island) {
        has_mf = 1;
        break;
      }
    }
  }
  if (has_mf) {
    mjtNum h = m->opt.timestep;
    mjtNum s1 = mjDISABLED(mjDSBL_SPRING) ? 0 : h*h;
    mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h;
    mj_markStack(d);
    mjtNum* gvec = mjSTACKALLOC(d, m->nv, mjtNum);
    mjtNum* gres = mjSTACKALLOC(d, m->nv, mjtNum);
    mju_zero(gvec, m->nv);
    mju_zero(gres, m->nv);
    for (int k=0; k < nv; k++) {
      gvec[idof2dof[k]] = vec[k];
    }
    int n = has_isl ? (isl.flex_adr[island+1] - isl.flex_adr[island]) : m->nflex;
    for (int p=0; p < n; p++) {
      int f = has_isl ? isl.flex_ind[isl.flex_adr[island] + p] : p;
      if (!has_isl && (!flexMatrixFree(m, d, f, interp_asm, gen_csr) ||
                       flexIsland(m, d, f) != island)) {
        continue;
      }
      if (m->flex_interp[f] > 0) {
        mjd_flexInterp_mulRange(m, d, gres, gvec, -s1, -s2, d->flexelem_krot,
                                f, f+1, /*sleep_filter=*/0, NULL);
      } else {
        mjd_flexBend_mulRange(m, d, gres, gvec, s1, s2, f, f+1);
        mjd_flexStretch_mulRange(m, d, gres, gvec, s1, s2, f, f+1);
      }
    }
    for (int k=0; k < nv; k++) {
      res[k] += gres[idof2dof[k]];
    }
    mj_freeStack(d);
  }
}


// apply the step's sparse factor on the covered triples of island (vectors in island-local dof
// coordinates)
static void effCholApplyIsland(mjData* d, const mjEffChol* cs, int island, mjtNum* x,
                               const mjtNum* rhs) {
  int nb = d->nefmdof;
  const mjtNum* Ls = effCholStepValues(d, cs);
  int idofadr = d->island_idofadr[island];
  mj_markStack(d);
  mjtNum* bc = mjSTACKALLOC(d, cs->n, mjtNum);
  mjtNum* xc = mjSTACKALLOC(d, cs->n, mjtNum);
  for (int k=0; k < nb; k++) {
    int i = cs->dofid[k];
    if (d->dof_island[i] == island) {
      mju_copy3(bc + 3*cs->perm[k], rhs + (d->map_dof2idof[i] - idofadr));
    } else {
      mju_zero3(bc + 3*cs->perm[k]);
    }
  }
  effCholSolveBlocked(xc, Ls, bc, cs);
  for (int k=0; k < nb; k++) {
    int i = cs->dofid[k];
    if (d->dof_island[i] == island) {
      mju_copy3(x + (d->map_dof2idof[i] - idofadr), xc + 3*cs->perm[k]);
    }
  }
  mj_freeStack(d);
}


// island-local metric preconditioner x ~= (M + B)_island^-1 b, vectors in island-local dof
// coordinates; L: folded per-dof diagonal (mj_effPrecFold) or NULL;
// qLD/qLDiagInv/M_* are the island's gathered backbone factor
void mj_effPrecIsland(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b, int island,
                      const mjtNum* L, const mjtNum* qLD, const mjtNum* qLDiagInv,
                      const int* M_rownnz, const int* M_rowadr, const int* M_colind) {
  int nv = d->island_nv[island];
  int idofadr = d->island_idofadr[island];
  const int* idof2dof = d->map_idof2dof + idofadr;

  mjEffIsland isl;
  int has_isl = effIslandStep(d, &isl);
  int has_cov = has_isl && (isl.cov_adr[island] < isl.cov_adr[island + 1]);
  if (!has_isl && d->nefmdof &&
      (L || effCholReserved(d) || (!d->threadlock && effCholCanReserve(m, d)))) {
    for (int c=0, lo=0; c + 2 < nv; c++) {
      int i = idof2dof[c];
      if (d->efm_K_rownnz[i] > 0 && effFindDof(d->efm_dofid, d->nefmdof, i, &lo) >= 0) {
        has_cov = 1;
        break;
      }
    }
  }
  mjEffChol cs;
  int use_chol = !L && has_cov && effCholReady(m, d, &cs);
  if (use_chol) {
    has_isl = effIslandStep(d, &isl);
  }
  int use_fold = (L != NULL) && has_cov;
  int has_twist = 0;
  if (d->efm_sdiag) {
    for (int f = 0; f < m->nflex; f++) {
      if (!m->flex_rigid[f] && mj_rodHasTwist(m, f) && flexIsland(m, d, f) == island) {
        has_twist = 1;
        break;
      }
    }
  }

  // no folded diagonal, sparse-factor, or rod-twist blocks in this island: the
  // gathered backbone factor is all
  if (!use_chol && !use_fold && !has_twist) {
    if (x != b) {
      mju_copy(x, b, nv);
    }
    mj_solveLD(x, qLD, qLDiagInv, nv, 1, M_rownnz, M_rowadr, M_colind, NULL);
    return;
  }

  mj_markStack(d);
  mjtNum* rhs = mjSTACKALLOC(d, nv, mjtNum);
  mju_copy(rhs, b, nv);   // b may alias x

  // backbone solve on uncovered island dofs
  mju_copy(x, rhs, nv);
  if (use_chol || use_fold) {
    if (has_isl) {
      int q_end = isl.cov_adr[island+1];
      for (int q=isl.cov_adr[island]; q < q_end; q++) {
        int i = d->efm_dofid[isl.cov_ind[q]];
        mju_zero(x + (d->map_dof2idof[i] - idofadr), 3);
      }
    } else {
      for (int c=0, lo=0; c + 2 < nv; ) {
        int i = idof2dof[c];
        if (d->efm_K_rownnz[i] > 0 && effFindDof(d->efm_dofid, d->nefmdof, i, &lo) >= 0) {
          mju_zero(x + c, 3);
          c += 3;
        } else {
          c++;
        }
      }
    }
    if (use_fold) {
      effTreeBlocksZero(x, L, nv);
    }
  }
  mj_solveLD(x, qLD, qLDiagInv, nv, 1, M_rownnz, M_rowadr, M_colind, NULL);
  if (has_twist) {
    effTwistSolve(m, d, x, rhs, island, L);
  }

  // folded per-dof diagonal (CG) or sparse factor on the island's covered triples
  if (use_fold) {
    if (has_isl) {
      int q_end = isl.cov_adr[island+1];
      for (int q=isl.cov_adr[island]; q < q_end; q++) {
        int c = d->map_dof2idof[d->efm_dofid[isl.cov_ind[q]]] - idofadr;
        x[c]   = rhs[c]   * L[c];
        x[c+1] = rhs[c+1] * L[c+1];
        x[c+2] = rhs[c+2] * L[c+2];
      }
    } else {
      for (int c=0, lo=0; c + 2 < nv; ) {
        int i = idof2dof[c];
        if (d->efm_K_rownnz[i] > 0 && effFindDof(d->efm_dofid, d->nefmdof, i, &lo) >= 0) {
          x[c]   = rhs[c]   * L[c];
          x[c+1] = rhs[c+1] * L[c+1];
          x[c+2] = rhs[c+2] * L[c+2];
          c += 3;
        } else {
          c++;
        }
      }
    }
    effTreeBlocksSolve(x, rhs, L, nv);
  } else if (use_chol) {
    effCholApplyIsland(d, &cs, island, x, rhs);
  }
  mj_freeStack(d);
}


// build the per-step implicit effective metric on the arena, or deactivate it. The activation gate
// (integrator=discrete) belongs to the caller; internal assembly and factor selection still consult
// m->opt.solver (e.g. general CSR under Newton).
void mj_effBuild(const mjModel* m, mjData* d, int active, int flg_factor) {
  int nv = m->nv;
  d->efm_active = 0;
  d->nefmK = 0;
  d->nefmcon = 0;
  d->nefmconK = 0;
  d->nefmvisc = 0;
  d->nefmT = 0;
  d->nefmdof = 0;
  d->nefmL = 0;
  d->nefmA = 0;
  d->efm_diag = NULL;
  d->efm_ck = NULL;
  d->efm_sdiag = NULL;
  d->efm_fluid = NULL;
  d->efm_tid = NULL;
  d->efm_ts = NULL;
  d->efm_tk = NULL;
  d->efm_aid = NULL;
  d->efm_as = NULL;
  d->efm_ak = NULL;
  d->efm_ca = NULL;
  d->efm_K_colind = NULL;
  d->efm_K_val = NULL;
  d->efm_dofid = NULL;
  d->efm_con_ind = NULL;
  d->efm_con_val = NULL;
  d->efm_conK = NULL;
  d->efm_visc_ind = NULL;
  d->efm_visc_val = NULL;
  d->efm_L = NULL;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  if (!active || (sleep_filter && !d->ntree_awake)) {
    return;
  }
  mjtNum h = m->opt.timestep;

  // corotated element stiffness cache (used by the shift and the matrix-free fallback;
  // mjd_flexInterp_cacheKrotSleep returns immediately when no awake interpolated flex is processed
  // and zeroes empty cells inline, avoiding a full nflexstiffness memset on non-interp models)
  mjd_flexInterp_cacheKrotSleep(m, d, d->flexelem_krot, sleep_filter);

  // smooth-force shift c = h*K*qvel (values refreshed by mj_effShift in the velocity stage)
  d->efm_c = EFMALLOC(mjtNum, nv);

  // per-dof diagonal classes (joint damping/stiffness, joint-transmission actuator damping):
  // position-dependent stiffness assembled here; the velocity-dependent damping part and the
  // qH backbone factor are refreshed by mj_effShift in the velocity stage
  d->efm_ck = EFMALLOC(mjtNum, nv);
  int any_diag = effDiagStiff(m, d, sleep_filter);
  if (!any_diag) {
    if (!sleep_filter) {
      for (int i=0; !any_diag && i < nv; i++) {
        any_diag = dofDampPossible(m, i);
      }
    } else {
      for (int v=0; !any_diag && v < d->nv_awake; v++) {
        any_diag = dofDampPossible(m, d->dof_awake_ind[v]);
      }
    }
  }

  // tendons with metric terms: id list here, values (velocity-dependent) in mj_effShift.
  // Sleeping tendons are excluded, matching the passive-force filter; the wake rule
  // (mj_wakeTendon) keeps metric-coupled tendon pairs awake or asleep together. Under the
  // dual solver the class is excluded (mj_effCouplings): an empty list removes its metric
  // terms and its shift together, so the tendon forces integrate explicitly
  if (m->ntendon && mj_effCouplings(m)) {
    d->efm_tid = EFMALLOC(int, m->ntendon);
    d->efm_ts  = EFMALLOC(mjtNum, m->ntendon);
    d->efm_tk  = EFMALLOC(mjtNum, m->ntendon);
    for (int i=0; i < m->ntendon; i++) {
      if (!mj_effTendonPossible(m, i)) {
        continue;
      }
      if (sleep_filter && mj_sleepState(m, d, mjOBJ_TENDON, i) != mjS_AWAKE) {
        continue;
      }
      d->efm_ts[d->nefmT] = 0;
      d->efm_tid[d->nefmT++] = i;
    }
  }

  // metric-possible actuators: allocation here, values (ctrl- and state-dependent) in
  // mj_effActuation at the actuation stage. Under the dual solver the class is excluded
  // (mj_effCouplings, as for tendons): no allocation, so mj_effActuation adds nothing
  int any_act = 0;
  if (mj_effCouplings(m)) {
    for (int i=0; i < m->nactuator; i++) {
      if (mj_effActuatorPossible(m, i) &&
          (!sleep_filter || mj_actuatorSleepState(m, d, i) != mjS_ASLEEP)) {
        any_act = 1;
        break;
      }
    }
  }
  if (any_act) {
    d->efm_aid = EFMALLOC(int, m->nactuator);
    d->efm_as  = EFMALLOC(mjtNum, m->nactuator);
    d->efm_ak  = EFMALLOC(mjtNum, m->nactuator);
    d->efm_ca  = EFMALLOC(mjtNum, nv);
    mju_zero(d->efm_ca, nv);
  }

  // the tendon and actuator diagonals join the qH backbone: force the diagonal machinery on.
  // Fluid drag enters only while its forces are applied: mj_passive skips it,
  // like every passive force, when both the spring and damper forces are disabled
  int passive = !(mjDISABLED(mjDSBL_SPRING) && mjDISABLED(mjDSBL_DAMPER));
  int any_fluid = passive && (m->opt.viscosity > 0 || m->opt.density > 0);
  int any_twist = 0;
  if (passive && mj_effCouplings(m)) {
    for (int f=0; f < m->nflex; f++) {
      if (!m->flex_rigid[f] && mj_rodHasTwist(m, f) &&
          (!sleep_filter || mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE)) {
        any_twist = 1;
        break;
      }
    }
  }
  // 0D SPH viscosity rank-1 rows: position-dependent neighbor graph built once here, reused by
  // mj_passive (-D * qvel) and mj_effRank1Next class 4 (h * D)
  if (!mjDISABLED(mjDSBL_DAMPER) && mj_effCouplings(m)) {
    mj_effBuildFlexVisc(m, d);
  }

  d->efm_diag = (any_diag || d->nefmT || any_act || any_fluid || any_twist || d->nefmvisc)
                ? EFMALLOC(mjtNum, nv) : NULL;
  d->efm_sdiag = d->efm_diag ? EFMALLOC(mjtNum, nv) : NULL;
  d->efm_fluid = any_fluid ? EFMALLOC(mjtNum, m->nC) : NULL;
  // keep full arrays zeroed: scaleDiagApproxMetric reads all nv entries of efm_sdiag, and
  // mj_effLower (island < 0) reads all nv rows of efm_diag and efm_fluid
  if (d->efm_diag) {
    mju_zero(d->efm_diag, nv);
    mju_zero(d->efm_sdiag, nv);
  }
  if (d->efm_fluid) {
    mju_zero(d->efm_fluid, m->nC);
  }

  // assemble the standard-flex part of B into CSR (constant during the step). The stiffness (s1)
  // and damping (s2) parts enter only when their forces are enabled; the structure does not depend
  // on the flags
  mjtNum s1 = mjDISABLED(mjDSBL_SPRING) ? 0 : h*h;
  mjtNum s2 = mjDISABLED(mjDSBL_DAMPER) ? 0 : h;

  // Newton needs every flex in its explicit Hessian: once any active flex is not simple, the
  // whole stiffness goes through the general (Jacobian pull-back) assembly, including the simple
  // flexes of the same model. Recorded now: the factor and island builds below read it.
  int gen_csr = (m->opt.solver == mjSOL_NEWTON) && !efmAllSimple(m);
  d->efm_active = gen_csr ? EFM_ACTIVE_GENERAL : EFM_ACTIVE;
  const mjtNum* krot = (gen_csr || mjd_flexInterpAssemblable(m)) ? d->flexelem_krot : NULL;
  d->efm_K_rownnz = EFMALLOC(int, nv);
  d->efm_K_rowadr = EFMALLOC(int, nv);

  // assemble flex stiffness CSR (simple flexes for all solvers; general articulated attachments
  // under Newton)
  int assemble_any = 0;
  if (!sleep_filter) {
    assemble_any = mjd_flexStiff_any(m, krot != NULL);
    if (gen_csr) {
      for (int f=0; !assemble_any && f < m->nflex; f++) {
        assemble_any = mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, 1) ||
                       mjd_flexInterp_processed(m, f);
      }
    }
  } else {
    for (int f=0; !assemble_any && f < m->nflex; f++) {
      if ((mjd_flexStiff_activeGen(m, f, /*flg_bend=*/1, /*flg_stretch=*/1, gen_csr) ||
           ((gen_csr || krot != NULL) && mjd_flexInterp_processed(m, f))) &&
          mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_AWAKE) {
        assemble_any = 1;
      }
    }
  }
  if (assemble_any) {
    // pattern is built once, with the CSR arrays allocated from the arena as soon as it is known
    d->nefmK = mjd_flexStiff_assembleGenArena(m, d, d->efm_K_rownnz, d->efm_K_rowadr,
                                              &d->efm_K_colind, &d->efm_K_val, s1, s2,
                                              /*bend*/ 1, /*stretch*/ 1, krot, gen_csr,
                                              sleep_filter);
  }

  if (d->nefmK) {
    // per-step factor of the flex block of (M + K): the stiffness is constant during the
    // step, so one factorization here turns every preconditioner application into a direct
    // solve (the stiff flex block stops being iterated on). Consumers that only multiply
    // (inverse dynamics) skip it.
    if (flg_factor) {
      effBlocks(m, d);
    }

  } else {
    mju_zeroInt(d->efm_K_rownnz, nv);
    mju_zeroInt(d->efm_K_rowadr, nv);
  }

  // per-island flex/triple lists for mj_effMulAddIsland and mj_effPrecIsland; skip on
  // monolithic CG steps, which never index per-island lists
  if (d->nisland > 0 && (d->nefc > 0 || mj_hasFlexPressure(m)) && m->nflex > 0 &&
      !mj_isIPC(m) && !effCholReserved(d) &&
      !mj_effCGMonolithic(m, d, m->opt.solver)) {
    effIslandBuild(m, d);
  }

  // cache the no-matrix-free state via a 1-word sentinel whenever no factor or island list was
  // allocated (e.g., islands disabled or monolithic CG), avoiding per-iteration flex scans; also
  // emit it when sleep filtering leaves nefmK == 0 while constraints, tendons, or actuators remain
  int check_nomf = d->nefmK > 0 ||
                   (sleep_filter && m->nflex > 0 && (d->nefc > 0 || d->nefmT || any_act));
  if (flg_factor && !gen_csr && d->nefmL == 0 && check_nomf &&
      !mj_isIPC(m) && !effMatrixFree(m, d)) {
    mjtNum* p = (mjtNum*)mj_arenaAllocByte(d, sizeof(mjtNum)*EFF_HDR, _Alignof(mjtNum));
    if (p) {
      p[0] = EFF_NOMF_TAG;
      d->efm_L = p;
      d->nefmL = EFF_HDR;
    }
  }
}
