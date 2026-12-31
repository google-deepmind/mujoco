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

#include "engine/engine_solver.h"

#include <float.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_core_constraint.h"
#include "engine/engine_core_smooth.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_metric.h"
#include "engine/engine_simd.h"
#include "engine/engine_sph.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_solve.h"
#include "engine/engine_util_sparse.h"


//---------------------------------- utility functions ---------------------------------------------

// zero 2D vector
static inline void zero2(mjtNum* restrict res) {
  res[0] = 0;
  res[1] = 0;
}


// copy 2D vector
static inline void copy2(mjtNum* restrict res, const mjtNum* vec) {
  res[0] = vec[0];
  res[1] = vec[1];
}


// 2D vector dot-product
static inline mjtNum dot2(const mjtNum vec1[2], const mjtNum vec2[2]) {
  return vec1[0]*vec2[0] + vec1[1]*vec2[1];
}


// save solver statistics
static void saveStats(mjData* d, int island, int iter,
                      mjtNum improvement, mjtNum gradient, mjtNum lineslope,
                      int nactive, int nchange, int neval, int nupdate) {
  // if island out of range, return
  if (island >= mjNISLAND) {
    return;
  }

  // if no islands, use first island
  island = mjMAX(0, island);

  // if iter out of range, return
  if (iter >= mjNSOLVER) {
    return;
  }

  // get mjSolverStat pointer
  mjSolverStat* stat = d->solver + island*mjNSOLVER + iter;

  // save stats
  stat->improvement = improvement;
  stat->gradient = gradient;
  stat->lineslope = lineslope;
  stat->nactive = nactive;
  stat->nchange = nchange;
  stat->neval = neval;
  stat->nupdate = nupdate;
}


// finalize dual solver: map efc_force to joint space
void mj_dualFinish(const mjModel* m, mjData* d) {
  // map constraint force to joint space
  mj_mulJacTVec(m, d, d->qfrc_constraint, d->efc_force);

  // compute constrained acceleration in joint space, in the solve metric: under the
  // effective metric, qacc_smooth and the constraint response both live in Mtilde
  // (mj_effSolve is the plain M solve when the metric is inactive)
  mj_effSolve(m, d, d->qacc, d->qfrc_constraint);
  mju_addTo(d->qacc, d->qacc_smooth, m->nv);
}


// write 1/diag (or interleaved 1/diag, 1/(1/diag) for bit-exact costChange parity) at slot c
static inline void storeARdiag(mjtNum* restrict res, int c, int interleaved,
                               mjtNum diag_raw, mjtNum R_i, int flg_subR) {
  mjtNum diag = flg_subR ? mju_max(mjMINVAL, diag_raw - R_i) : diag_raw;
  mjtNum inv = 1 / diag;
  if (interleaved) {
    res[2*c+0] = inv;
    res[2*c+1] = 1 / inv;  // 1/inv matches 1/ARinv[c] in costChange for bit-exactness
  } else {
    res[c] = inv;
  }
}


// compute 1/diag(AR), optionally interleaved (1/diag, diag) and sparse diagonal column offset
//   res[c] = 1 / AR[efclist[c], efclist[c]] for c = 0..nefc-1
//   if interleaved is non-zero: writes inv at res[2*c] and 1/inv at res[2*c+1]
//   efclist is NULL for monolithic (sequential) iteration
static void ARdiaginv(const mjModel* m, const mjData* d,
                      mjtNum* restrict res, int interleaved, int* restrict diagoff,
                      int nefc, const int* restrict efclist, int flg_subR) {
  const mjtNum* restrict AR = d->efc_AR;
  const mjtNum* restrict R = d->efc_R;

  // sparse
  if (mj_isSparse(m)) {
    const int* restrict rowadr = d->efc_AR_rowadr;
    const int* restrict rownnz = d->efc_AR_rownnz;
    const int* restrict colind = d->efc_AR_colind;

    for (int c=0; c < nefc; c++) {
      int i = efclist ? efclist[c] : c;
      int nnz = rownnz[i];
      int adr0 = rowadr[i];
      for (int j=0; j < nnz; j++) {
        int adr = adr0 + j;
        if (i == colind[adr]) {
          storeARdiag(res, c, interleaved, AR[adr], R[i], flg_subR);

          // record diagonal column offset for O(1) elliptic block extraction
          if (diagoff) {
            diagoff[c] = j;
          }
          break;
        }
      }
    }
  }

  // dense
  else {
    int d_nefc = d->nefc;  // global nefc
    for (int c=0; c < nefc; c++) {
      int i = efclist ? efclist[c] : c;
      int adr = i * (d_nefc + 1);
      storeARdiag(res, c, interleaved, AR[adr], R[i], flg_subR);
    }
  }
}


// extract diagonal block from AR, clamp diag to 1e-10 if flg_subR
static void extractBlock(const mjModel* m, const mjData* d, mjtNum* Ac,
                         int start, int n, int flg_subR) {
  int nefc = d->nefc;
  const mjtNum* AR = d->efc_AR;

  // sparse
  if (mj_isSparse(m)) {
    const int* rownnz = d->efc_AR_rownnz;
    const int* rowadr = d->efc_AR_rowadr;
    const int* colind = d->efc_AR_colind;

    // assume full sub-matrix, find starting k: same for all rows
    int k;
    for (k=0; k < rownnz[start]; k++) {
      if (colind[rowadr[start]+k] == start) {
        break;
      }
    }

    // SHOULD NOT OCCUR
    if (k >= rownnz[start]) {
      mjERROR("internal error");
    }

    // copy rows
    for (int j=0; j < n; j++) {
      mju_copy(Ac+j*n, AR+rowadr[start+j]+k, n);
    }
  }

  // dense
  else {
    for (int j=0; j < n; j++) {
      mju_copy(Ac+j*n, AR+start+(start+j)*nefc, n);
    }
  }

  // subtract R from diagonal, clamp to 1e-10 from below
  if (flg_subR) {
    const mjtNum* R = d->efc_R;
    for (int j=0; j < n; j++) {
      Ac[j*(n+1)] -= R[start+j];
      Ac[j*(n+1)] = mju_max(1e-10, Ac[j*(n+1)]);
    }
  }
}


// compute residual for one block
static void residual(const mjModel* m, const mjData* d, const mjtNum* restrict force,
                     mjtNum* restrict res, int i, int dim, int flg_subR) {
  int nefc = d->nefc;

  // sparse
  if (mj_isSparse(m)) {
    const mjtNum* restrict AR = d->efc_AR;
    const mjtNum* restrict b = d->efc_b;
    const int* restrict rowadr = d->efc_AR_rowadr;
    const int* restrict rownnz = d->efc_AR_rownnz;
    const int* restrict colind = d->efc_AR_colind;
    const int* restrict rowsuper = d->efc_J_rowsuper;

    // process 3-row supernodes
    int j = 0;
    while (j + 3 <= dim && rowsuper && rowsuper[i+j] >= 2) {
      int a0 = rowadr[i+j], a1 = rowadr[i+j+1], a2 = rowadr[i+j+2];
      mjtNum d0, d1, d2;
      mju_dotSparseX3(&d0, &d1, &d2, AR+a0, AR+a1, AR+a2, force, rownnz[i+j], colind+a0);
      res[j+0] = b[i+j+0] + d0;
      res[j+1] = b[i+j+1] + d1;
      res[j+2] = b[i+j+2] + d2;
      j += 3;
    }

    // remaining rows
    for (; j < dim; j++) {
      int adr = rowadr[i+j];
      res[j] = b[i+j] + mju_dotSparse(AR+adr, force, rownnz[i+j], colind+adr);
    }
  }

  // dense
  else {
    const mjtNum* restrict AR = d->efc_AR;
    const mjtNum* restrict b = d->efc_b;

    // process 3 rows at a time
    int j = 0;
    while (j + 3 <= dim) {
      const mjtNum* row = AR + (i+j)*nefc;
      mjtNum d0, d1, d2;
      mju_dotX3(&d0, &d1, &d2, row, row + nefc, row + 2*nefc, force, nefc);
      res[j+0] = b[i+j+0] + d0;
      res[j+1] = b[i+j+1] + d1;
      res[j+2] = b[i+j+2] + d2;
      j += 3;
    }

    // remaining rows
    for (; j < dim; j++) {
      res[j] = b[i+j] + mju_dot(AR+(i+j)*nefc, force, nefc);
    }
  }

  // subtract R*force (NoSlip)
  if (flg_subR) {
    for (int j=0; j < dim; j++) {
      res[j] -= d->efc_R[i+j]*force[i+j];
    }
  }
}


// compute cost change for dim == 3 block
static inline mjtNum costChange3(const mjtNum A[9], mjtNum* force,
                                 const mjtNum oldforce[3], const mjtNum res[3]) {
  mjtNum delta[3] = {force[0] - oldforce[0], force[1] - oldforce[1], force[2] - oldforce[2]};
  mjtNum vmv = 0;
  vmv += delta[0] * mju_dot3(A, delta);
  vmv += delta[1] * mju_dot3(A+3, delta);
  vmv += delta[2] * mju_dot3(A+6, delta);
  mjtNum change = vmv/2 + mju_dot3(delta, res);

  // positive change: restore force
  if (change > (mjtNum)1e-10) {
    mju_copy3(force, oldforce);
    change = 0;
  }

  return change;
}


// compute cost change
static mjtNum costChange(const mjtNum* A, mjtNum* force, const mjtNum* oldforce,
                         const mjtNum* res, int dim) {
  mjtNum change;

  // compute change
  if (dim == 1) {
    mjtNum delta = force[0] - oldforce[0];
    change = delta*delta*A[0]/2 + delta*res[0];
  } else if (dim == 2) {
    mjtNum delta[2] = {force[0] - oldforce[0], force[1] - oldforce[1]};
    mjtNum vmv = 0;
    vmv += delta[0] * dot2(A, delta);
    vmv += delta[1] * dot2(A+2, delta);
    change = vmv/2 + dot2(delta, res);
  } else if (dim == 3) {
    return costChange3(A, force, oldforce, res);
  } else {
    mjtNum delta[6];
    mju_sub(delta, force, oldforce, dim);
    change = mju_mulVecMatVec(delta, A, delta, dim)/2 + mju_dot(delta, res, dim);
  }

  // positive change: restore force
  if (change > (mjtNum)1e-10) {
    if (dim == 1) {
      force[0] = oldforce[0];
    } else if (dim == 2) {
      copy2(force, oldforce);
    } else {
      mju_copy(force, oldforce, dim);
    }
    change = 0;
  }

  return change;
}


// PCG32 random number generator state
typedef struct {
  uint64_t state;
  uint64_t inc;
} pcg32State;


// generate next 32-bit pseudorandom integer
static uint32_t pcg32Next(pcg32State* rng) {
  uint64_t oldstate = rng->state;
  rng->state = oldstate * 6364136223846793005ULL + (rng->inc | 1);
  uint32_t xorshifted = ((oldstate >> 18u) ^ oldstate) >> 27u;
  uint32_t rot = oldstate >> 59u;
  return (xorshifted >> rot) | (xorshifted << ((-rot) & 31));
}


// Fisher-Yates shuffle of integer array
static void shuffleInt(int* array, int n, pcg32State* rng) {
  for (int i = n - 1; i > 0; i--) {
    uint32_t j = pcg32Next(rng) % (i + 1);
    int temp = array[i];
    array[i] = array[j];
    array[j] = temp;
  }
}


// classify dim == 3 elliptic contact force into cone zone (matches dualState bit-for-bit)
static inline int ellipticState3(const mjtNum f[3], const mjContact* con) {
  mjtNum fn = f[0], f1 = f[1], f2 = f[2];

  // zero force (inactive contact): N = 0, T = 0 => top zone
  if (fn == 0 && f1 == 0 && f2 == 0) {
    return mjCNSTRSTATE_SATISFIED;
  }

  mjtNum mu = con->mu;
  mjtNum fric0 = con->friction[0];
  mjtNum fric1 = con->friction[1];

  // unit friction fast path (x / 1 == x in IEEE-754): avoids three divisions
  if (mu == 1 && fric0 == 1 && fric1 == 1) {
    mjtNum T = mju_sqrt(f1*f1 + f2*f2);

    // top zone
    if (fn >= T) {
      return mjCNSTRSTATE_SATISFIED;
    }

    // bottom zone
    if (fn + T <= 0) {
      return mjCNSTRSTATE_QUADRATIC;
    }

    // middle zone
    return mjCNSTRSTATE_CONE;
  }

  // map force to regular-cone space
  mjtNum N = fn/mu;
  f1 /= fric0;
  f2 /= fric1;
  mjtNum T = mju_sqrt(f1*f1 + f2*f2);

  // top zone
  if (mu*N >= T) {
    return mjCNSTRSTATE_SATISFIED;
  }

  // bottom zone
  if (N + mu*T <= 0) {
    return mjCNSTRSTATE_QUADRATIC;
  }

  // middle zone
  return mjCNSTRSTATE_CONE;
}


// classify limit and contact rows [start, nefc); return active count added, updating *nchange_io
static inline int dualStateContacts(const mjData* d, const mjtNum* restrict force,
                                    int* restrict state, int start, int nefc,
                                    const int* restrict efclist, int has_elliptic,
                                    int count_change, int* nchange_io) {
  int nactive = 0;
  int nchange = *nchange_io;
  const int* restrict efc_type = d->efc_type;
  const int* restrict efc_id = d->efc_id;
  if (!has_elliptic) {
    // non-negative constraints only (no elliptic contacts)
    for (int c=start; c < nefc; c++) {
      int i = efclist ? efclist[c] : c;
      int active = (force[i] > 0);
      int result = active ? mjCNSTRSTATE_QUADRATIC : mjCNSTRSTATE_SATISFIED;
      nactive += active;
      if (count_change) {
        nchange += (state[i] != result);
      }
      state[i] = result;
    }
  } else {
    // mixed non-negative and elliptic constraints
    for (int c=start; c < nefc; c++) {
      int i = efclist ? efclist[c] : c;

      // non-negative
      if (efc_type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
        int active = (force[i] > 0);
        int result = active ? mjCNSTRSTATE_QUADRATIC : mjCNSTRSTATE_SATISFIED;
        nactive += active;
        if (count_change) {
          nchange += (state[i] != result);
        }
        state[i] = result;
      }

      // elliptic
      else {
        // get contact dimensionality, friction, mu
        const mjContact* con = d->contact + efc_id[i];
        int dim = con->dim;
        const mjtNum* fblk = force + i;
        int result;

        // fast path for dim == 3
        if (dim == 3) {
          result = ellipticState3(fblk, con);
          if (result != mjCNSTRSTATE_SATISFIED) {
            nactive += 3;
          }

          // replicate state in all cone dimensions
          if (count_change) {
            nchange += (state[i+0] != result) + (state[i+1] != result) + (state[i+2] != result);
          }
          state[i+0] = state[i+1] = state[i+2] = result;

          // skip remaining rows of this cone
          c += 2;
        } else {
          mjtNum mu = con->mu, f[6];

          // f = map force to regular-cone space
          f[0] = fblk[0]/mu;
          for (int j=1; j < dim; j++) {
            f[j] = fblk[j]/con->friction[j-1];
          }

          // N = normal, T = norm of tangent vector
          mjtNum N = f[0];
          mjtNum T = (dim == 4) ? mju_norm3(f+1) : mju_norm(f+1, dim-1);

          // top zone
          if (mu*N >= T) {
            result = mjCNSTRSTATE_SATISFIED;
          }

          // bottom zone
          else if (N+mu*T <= 0) {
            result = mjCNSTRSTATE_QUADRATIC;
            nactive += dim;
          }

          // middle zone
          else {
            result = mjCNSTRSTATE_CONE;
            nactive += dim;
          }

          // replicate state in all cone dimensions
          for (int j=0; j < dim; j++) {
            if (count_change) {
              nchange += (state[i+j] != result);
            }
            state[i+j] = result;
          }

          // advance
          c += (dim-1);
        }
      }
    }
  }
  *nchange_io = nchange;
  return nactive;
}


// set efc_state to dual constraint state; if count_change != 0, count changes into *nchange_out
//   iterates over efclist (or sequentially if NULL), classifies by ne/nf ranges
//   when count_change == 0, state[] is write-only (safe on uninitialized efc_state)
static inline int dualStateImpl(const mjModel* m, const mjData* d,
                                const mjtNum* restrict force, int* restrict state,
                                int ne, int nf, int nefc, const int* restrict efclist,
                                int has_elliptic, int has_capstan,
                                int count_change, int* nchange_out) {
  const mjtNum* restrict floss = d->efc_frictionloss;
  int nchange = 0;

  // equality and friction always active (minus slack capstan rows below)
  int nactive = ne + nf;

  // equality
  for (int c=0; c < ne; c++) {
    int i = efclist ? efclist[c] : c;
    if (count_change) {
      nchange += (state[i] != mjCNSTRSTATE_QUADRATIC);
    }
    state[i] = mjCNSTRSTATE_QUADRATIC;
  }

  // friction
  for (int c=ne; c < ne+nf; c++) {
    int i = efclist ? efclist[c] : c;
    int result;
    if (has_capstan && d->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN) {
      mjtNum Tref = mj_capstanTref(m->cap_tendonid, d->ten_tref, d->efc_id[i]);
      if (Tref > 0) {
        result = mjCNSTRSTATE_CONE;
      } else {
        result = mjCNSTRSTATE_SATISFIED;
        nactive--;
      }
    } else if (floss[i] == 0) {
      result = mjCNSTRSTATE_SATISFIED;
      nactive--;
    } else {
      mjtNum fi = force[i];
      if (fi <= -floss[i]) {
        result = mjCNSTRSTATE_LINEARPOS;  // opposite of primal
      } else if (fi >= floss[i]) {
        result = mjCNSTRSTATE_LINEARNEG;
      } else {
        result = mjCNSTRSTATE_QUADRATIC;
      }
    }
    if (count_change) {
      nchange += (state[i] != result);
    }
    state[i] = result;
  }

  // limit and contact
  nactive += dualStateContacts(d, force, state, ne+nf, nefc, efclist, has_elliptic,
                               count_change, &nchange);

  // write state change count if requested
  if (count_change) {
    *nchange_out = nchange;
  }
  return nactive;
}


// set efc_state to dual constraint state (write-only, safe on uninitialized state); return nactive
static int dualStateSet(const mjModel* m, const mjData* d, const mjtNum* restrict force,
                        int* restrict state, int ne, int nf, int nefc,
                        const int* restrict efclist, int has_elliptic, int has_capstan) {
  return dualStateImpl(m, d, force, state, ne, nf, nefc, efclist, has_elliptic, has_capstan,
                       /*count_change=*/0, NULL);
}


// update efc_state and count changes from prior state in one pass; return nactive
static int dualStateUpdate(const mjModel* m, const mjData* d, const mjtNum* restrict force,
                           int* restrict state, int ne, int nf, int nefc,
                           const int* restrict efclist, int has_elliptic, int has_capstan,
                           int* nchange_out) {
  return dualStateImpl(m, d, force, state, ne, nf, nefc, efclist, has_elliptic, has_capstan,
                       /*count_change=*/1, nchange_out);
}


// set efc_state to dual constraint state; return nactive
//   iterates over efclist (or sequentially if NULL), classifies by ne/nf ranges
static int dualState(const mjModel* m, const mjData* d, int* state,
                     int ne, int nf, int nefc, const int* efclist) {
  return dualStateSet(m, d, d->efc_force, state, ne, nf, nefc, efclist,
                      /*has_elliptic=*/1, m->ncap > 0);
}


// update constraint state, return nactive and nchange
static int dualStateChange(const mjModel* m, const mjData* d, int* state,
                           int ne, int nf, int nefc,
                           const int* efclist, int* nchange) {
  return dualStateUpdate(m, d, d->efc_force, state, ne, nf, nefc, efclist,
                         /*has_elliptic=*/1, m->ncap > 0, nchange);
}


// project tangential force onto friction ellipsoid: sum(f_t[j]^2/mu[j]^2) <= f_n^2
// if feasible is true, only scale down if outside the ellipsoid
// if feasible is false, always scale to the boundary
static void projectEllipsoid(mjtNum* friction, mjtNum normal, const mjtNum* mu,
                             int dim, int feasible) {
  // dim == 3 fast path: unrolled, avoids divisions when mu == {1, 1} (x/1 == x in IEEE-754)
  if (dim == 3) {
    mjtNum f0 = friction[0], f1 = friction[1];
    mjtNum m0 = mu[0], m1 = mu[1];
    mjtNum s = (m0 == 1 && m1 == 1) ? (f0*f0 + f1*f1)
                                    : (f0*f0/(m0*m0) + f1*f1/(m1*m1));
    mjtNum normal2 = normal*normal;

    // project onto ellipsoid boundary
    if (!feasible || s > normal2) {
      mjtNum scl = mju_sqrt(normal2 / mju_max(mjMINVAL, s));
      friction[0] = f0*scl;
      friction[1] = f1*scl;
    }
    return;
  }

  mjtNum s = 0;
  for (int j=0; j < dim-1; j++) {
    s += friction[j]*friction[j] / (mu[j]*mu[j]);
  }

  mjtNum normal2 = normal*normal;
  if (!feasible || s > normal2) {
    mjtNum scl = mju_sqrt(normal2 / mju_max(mjMINVAL, s));
    for (int j=0; j < dim-1; j++) {
      friction[j] *= scl;
    }
  }
}


// solve QCQP and project onto friction ellipsoid, write to force[i+1..i+dim-1]
static void solveQCQP(mjtNum* force, int i, int dim,
                      const mjtNum* Ac, const mjtNum* bc, const mjtNum* mu) {
  int flg_active;
  mjtNum v[6];

  // solve
  if (dim == 3) {
    flg_active = mju_QCQP2(v, Ac, bc, mu, force[i]);
  } else if (dim == 4) {
    flg_active = mju_QCQP3(v, Ac, bc, mu, force[i]);
  } else {  // dim == 6
    flg_active = mju_QCQP(v, Ac, bc, mu, force[i], dim-1);
  }

  // on constraint: put v on ellipsoid, in case QCQP is approximate
  if (flg_active) {
    projectEllipsoid(v, force[i], mu, dim, /*feasible=*/0);
  }

  // assign
  if (dim == 3) {
    copy2(force+i+1, v);
  } else {
    mju_copy(force+i+1, v, dim-1);
  }
}


// project contact force block onto friction cone (pyramidal or elliptic)
static void projectCone(mjtNum* force, const mjtNum* mu, int dim, int type) {
  // elliptic cone: project onto friction ellipsoid
  if (type == mjCNSTR_CONTACT_ELLIPTIC) {
    // clamp normal force
    if (force[0] < 0) {
      if (dim == 3) {
        mju_zero3(force);
      } else {
        mju_zero(force, dim);
      }
    } else {
      projectEllipsoid(force+1, force[0], mu, dim, /*feasible=*/1);
    }
  }

  // pyramidal or scalar: clamp to non-negative
  else {
    if (force[0] < 0) {
      force[0] = 0;
    }
  }
}


// global variable to toggle Nesterov momentum (for benchmarks/tests)
mjTHREADLOCAL int mj_nesterov_momentum = 1;


// inverse trace of the inertia matrix, over all dofs (island < 0) or over those of an island
static mjtNum inertiaScale(const mjModel* m, const mjData* d, int island) {
  int nv = island < 0 ? m->nv : d->island_nv[island];
  const int* dofs = island < 0 ? NULL : d->map_idof2dof + d->island_idofadr[island];
  mjtNum trace = 0;
  for (int i=0; i < nv; i++) {
    int dof = dofs ? dofs[i] : i;
    trace += d->M[m->M_rowadr[dof] + m->M_rownnz[dof] - 1];
  }
  return 1 / mju_max(mjMINVAL, trace);
}


//---------------------------- PGS solver ----------------------------------------------------------


// finalize scalar update with costChange check; return negative costChange (improvement)
static inline mjtNum pgsScalarCostChange(mjtNum* f_slot, mjtNum oldf, mjtNum newf,
                                         mjtNum res0, mjtNum diag) {
  // store newf immediately so subsequent rows do not stall on costChange
  *f_slot = newf;
  mjtNum delta = newf - oldf;
  mjtNum change = delta*delta*diag/2 + delta*res0;

  // positive change: restore force
  if (mjUNLIKELY(change > (mjtNum)1e-10)) {
    *f_slot = oldf;
    return 0;
  }
  return -change;
}


// single scalar constraint update + costChange; return negative costChange (improvement)
static inline mjtNum pgsScalarStep(mjtNum* f_slot, mjtNum res0, mjtNum inv, mjtNum diag,
                                   int c, int ne, int nenf, const mjtNum* floss, int i) {
  // unconstrained minimum
  mjtNum oldf = *f_slot;
  mjtNum newf = oldf - res0*inv;

  // impose interval and inequality constraints
  if (c >= nenf) {
    if (newf < 0) {
      newf = 0;
    }
  } else if (c >= ne) {
    mjtNum fl = floss[i];
    if (newf < -fl) {
      newf = -fl;
    } else if (newf > fl) {
      newf = fl;
    }
  }

  return pgsScalarCostChange(f_slot, oldf, newf, res0, diag);
}


// single inequality-only scalar constraint update + costChange (ne == 0 && nf == 0)
static inline mjtNum pgsIneqStep(mjtNum* f_slot, mjtNum res0, mjtNum inv, mjtNum diag) {
  // unconstrained minimum
  mjtNum oldf = *f_slot;
  mjtNum newf = oldf - res0*inv;

  // impose inequality constraint
  if (newf < 0) {
    newf = 0;
  }

  return pgsScalarCostChange(f_slot, oldf, newf, res0, diag);
}


// scalar-only PGS sweep: sparse AR
static mjtNum pgsSweepScalarSparse(const mjData* d, mjtNum* restrict force,
                                   const mjtNum* restrict ARdiag,
                                   const int* restrict blockstart, const int* restrict efclist,
                                   int ne, int nf, int nblocks) {
  const mjtNum* restrict AR = d->efc_AR;
  const mjtNum* restrict b = d->efc_b;
  const mjtNum* restrict floss = d->efc_frictionloss;
  const int* restrict rowadr = d->efc_AR_rowadr;
  const int* restrict rownnz = d->efc_AR_rownnz;
  const int* restrict colind = d->efc_AR_colind;
  int nenf = ne + nf;
  mjtNum improvement = 0;

  // inequality-only fast path (no equality or friction-loss constraints)
  if (nenf == 0) {
    for (int bi=0; bi < nblocks; bi++) {
      int c = blockstart[bi];
      int i = efclist ? efclist[c] : c;
      int adr = rowadr[i];
      mjtNum res0 = b[i] + mju_dotSparse(AR+adr, force, rownnz[i], colind+adr);
      improvement += pgsIneqStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1]);
    }
  }

  // general scalar sweep (equality, friction-loss, and inequality constraints)
  else {
    for (int bi=0; bi < nblocks; bi++) {
      int c = blockstart[bi];
      int i = efclist ? efclist[c] : c;
      int adr = rowadr[i];
      mjtNum res0 = b[i] + mju_dotSparse(AR+adr, force, rownnz[i], colind+adr);
      improvement += pgsScalarStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1],
                                   c, ne, nenf, floss, i);
    }
  }
  return improvement;
}


// scalar-only PGS sweep: dense AR
static mjtNum pgsSweepScalarDense(const mjData* d, mjtNum* restrict force,
                                  const mjtNum* restrict ARdiag,
                                  const int* restrict blockstart, const int* restrict efclist,
                                  int ne, int nf, int nblocks) {
  const mjtNum* restrict AR = d->efc_AR;
  const mjtNum* restrict b = d->efc_b;
  const mjtNum* restrict floss = d->efc_frictionloss;
  int d_nefc = d->nefc;
  int nenf = ne + nf;
  mjtNum improvement = 0;

  // inequality-only fast path (no equality or friction-loss constraints)
  if (nenf == 0) {
    for (int bi=0; bi < nblocks; bi++) {
      int c = blockstart[bi];
      int i = efclist ? efclist[c] : c;
      mjtNum res0 = b[i] + mju_dot(AR+i*d_nefc, force, d_nefc);
      improvement += pgsIneqStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1]);
    }
  }

  // general scalar sweep (equality, friction-loss, and inequality constraints)
  else {
    for (int bi=0; bi < nblocks; bi++) {
      int c = blockstart[bi];
      int i = efclist ? efclist[c] : c;
      mjtNum res0 = b[i] + mju_dot(AR+i*d_nefc, force, d_nefc);
      improvement += pgsScalarStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1],
                                   c, ne, nenf, floss, i);
    }
  }
  return improvement;
}


// elliptic dim == 3 block update + costChange; return negative costChange (improvement)
static inline mjtNum pgsUpdateElliptic3(mjtNum* restrict fblk, const mjtNum res[3],
                                        const mjtNum Athis[9], mjtNum arinv, const mjtNum* mu) {
  // save old force
  mjtNum oldforce[3] = {fblk[0], fblk[1], fblk[2]};

  //-------------------- perform normal or ray update

  // normal force too small: normal update
  if (fblk[0] < mjMINVAL) {
    // unconstrained minimum
    fblk[0] -= res[0]*arinv;

    // clamp
    if (fblk[0] < 0) {
      fblk[0] = 0;
    }

    // clear friction (just in case)
    zero2(fblk+1);
  }

  // ray update
  else {
    // v = ray, denom = v' * AR(this,this) * v
    mjtNum v[3] = {fblk[0], fblk[1], fblk[2]};
    mjtNum v1[3];
    mji_mulMatVec3(v1, Athis, v);
    mjtNum denom = mju_dot3(v, v1);

    // avoid division by 0
    if (denom >= mjMINVAL) {
      // x = -v' * res / denom
      mjtNum x = -mju_dot3(v, res) / denom;

      // make sure normal is non-negative
      if (fblk[0] + x*v[0] < 0) {
        x = -1;  // -v[0]/fblk[0], since v[0] == fblk[0]
      }

      // add x*v to f
      fblk[0] += x*v[0];
      fblk[1] += x*v[1];
      fblk[2] += x*v[2];
    }
  }

  //-------------------- perform friction update, keep normal fixed

  // Ac = AR-submatrix; bc = b-subvector + Ac,rest * f_rest
  mjtNum df0 = fblk[0] - oldforce[0];
  mjtNum Ac[4] = {Athis[4], Athis[5], Athis[7], Athis[8]};
  mjtNum bc[2];
  bc[0] = (res[1] - dot2(Ac, oldforce+1)) + Athis[3]*df0;
  bc[1] = (res[2] - dot2(Ac+2, oldforce+1)) + Athis[6]*df0;

  // guard for f_normal==0
  if (fblk[0] < mjMINVAL) {
    zero2(fblk+1);
  }

  // QCQP
  else {
    mjtNum v[2];
    if (mju_QCQP2(v, Ac, bc, mu, fblk[0])) {
      projectEllipsoid(v, fblk[0], mu, 3, /*feasible=*/0);
    }
    copy2(fblk+1, v);
  }

  // compute cost change and return improvement
  return -costChange3(Athis, fblk, oldforce, res);
}


// general elliptic cone block update (dim == 4 or dim == 6); return improvement
static mjtNum pgsUpdateEllipticGeneral(const mjModel* m, const mjData* d, mjtNum* restrict force,
                                       int i, int dim, int diagoff, mjtNum arinv,
                                       const mjtNum* mu) {
  const mjtNum* restrict AR = d->efc_AR;
  const int* restrict rowadr = d->efc_AR_rowadr;
  int d_nefc = d->nefc;
  mjtNum* fblk = force + i;
  mjtNum res[6], oldforce[6], Athis[36];

  // compute residual and save old force
  residual(m, d, force, res, i, dim, 0);
  mju_copy(oldforce, fblk, dim);

  //-------------------- perform normal or ray update

  // Athis = AR(this,this)
  if (mj_isSparse(m)) {
    for (int j=0; j < dim; j++) {
      mju_copy(Athis+j*dim, AR+rowadr[i+j]+diagoff, dim);
    }
  } else {
    for (int j=0; j < dim; j++) {
      mju_copy(Athis+j*dim, AR+i+(i+j)*d_nefc, dim);
    }
  }

  // normal force too small: normal update
  if (fblk[0] < mjMINVAL) {
    // unconstrained minimum
    fblk[0] -= res[0]*arinv;

    // clamp
    if (fblk[0] < 0) {
      fblk[0] = 0;
    }

    // clear friction (just in case)
    mju_zero(fblk+1, dim-1);
  }

  // ray update
  else {
    // v = ray, denom = v' * AR(this,this) * v
    mjtNum v[6], v1[6];
    mju_copy(v, fblk, dim);
    mju_mulMatVec(v1, Athis, v, dim, dim);
    mjtNum denom = mju_dot(v, v1, dim);

    // avoid division by 0
    if (denom >= mjMINVAL) {
      // x = -v' * res / denom
      mjtNum x = -mju_dot(v, res, dim) / denom;

      // make sure normal is non-negative
      if (fblk[0]+x*v[0] < 0) {
        x = -1;  // -v[0]/fblk[0], since v[0] == fblk[0]
      }

      // add x*v to f
      for (int j=0; j < dim; j++) {
        fblk[j] += x*v[j];
      }
    }
  }

  //-------------------- perform friction update, keep normal fixed

  // Ac = AR-submatrix; bc = b-subvector + Ac,rest * f_rest
  mjtNum bc[5], Ac[25];
  mju_copy(bc, res+1, dim-1);
  for (int j=0; j < dim-1; j++) {
    mju_copy(Ac+j*(dim-1), Athis+(j+1)*dim+1, dim-1);
    bc[j] -= (dim == 4) ? mju_dot3(Ac+j*3, oldforce+1)
                        : mju_dot(Ac+j*(dim-1), oldforce+1, dim-1);
    bc[j] += Athis[(j+1)*dim]*(fblk[0]-oldforce[0]);
  }

  // guard for f_normal==0
  if (fblk[0] < mjMINVAL) {
    mju_zero(fblk+1, dim-1);
  }

  // QCQP
  else {
    solveQCQP(fblk, 0, dim, Ac, bc, mu);
  }

  // compute cost change and return improvement
  return -costChange(Athis, fblk, oldforce, res, dim);
}


// elliptic-enabled PGS sweep: dense AR
static mjtNum pgsSweepEllipticDense(const mjModel* m, const mjData* d, mjtNum* restrict force,
                                    const mjtNum* restrict ARdiag,
                                    const int* restrict blockstart, const int* restrict efclist,
                                    int ne, int nf, int nblocks) {
  const mjtNum* restrict AR = d->efc_AR;
  const mjtNum* restrict b = d->efc_b;
  const mjtNum* restrict floss = d->efc_frictionloss;
  const int* restrict efc_type = d->efc_type;
  const int* restrict efc_id = d->efc_id;
  int d_nefc = d->nefc;
  int nenf = ne + nf;
  mjtNum improvement = 0;

  for (int bi=0; bi < nblocks; bi++) {
    int c = blockstart[bi];
    int i = efclist ? efclist[c] : c;

    // simple constraint (dim == 1)
    if (efc_type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
      mjtNum res0 = b[i] + mju_dot(AR+i*d_nefc, force, d_nefc);
      improvement += pgsScalarStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1],
                                   c, ne, nenf, floss, i);
      continue;
    }

    // elliptic cone constraint: get dimensionality and friction
    const mjContact* con = d->contact + efc_id[i];
    int dim = con->dim;
    const mjtNum* mu = con->friction;

    // fast path for dim == 3 elliptic contact
    if (dim == 3) {
      // compute residual for 3-row dense block
      const mjtNum* row0 = AR + i*d_nefc;
      const mjtNum* row1 = row0 + d_nefc;
      const mjtNum* row2 = row1 + d_nefc;
      mjtNum d0, d1, d2, res[3], Athis[9];
      mju_dotX3(&d0, &d1, &d2, row0, row1, row2, force, d_nefc);
      res[0] = b[i+0] + d0;
      res[1] = b[i+1] + d1;
      res[2] = b[i+2] + d2;

      // Athis = AR(this,this)
      mju_copy3(Athis+0, row0+i);
      mju_copy3(Athis+3, row1+i);
      mju_copy3(Athis+6, row2+i);

      // update block and accumulate improvement
      improvement += pgsUpdateElliptic3(force+i, res, Athis, ARdiag[2*c], mu);
    }

    // general elliptic contact (dim == 4 or dim == 6)
    else {
      improvement += pgsUpdateEllipticGeneral(m, d, force, i, dim, 0, ARdiag[2*c], mu);
    }
  }
  return improvement;
}


// elliptic-enabled PGS sweep: sparse AR
static mjtNum pgsSweepEllipticSparse(const mjModel* m, const mjData* d, mjtNum* restrict force,
                                     const mjtNum* restrict ARdiag, const int* restrict ARdiagoff,
                                     const int* restrict blockstart, const int* restrict efclist,
                                     int ne, int nf, int nblocks) {
  const mjtNum* restrict AR = d->efc_AR;
  const mjtNum* restrict b = d->efc_b;
  const mjtNum* restrict floss = d->efc_frictionloss;
  const int* restrict rowadr = d->efc_AR_rowadr;
  const int* restrict rownnz = d->efc_AR_rownnz;
  const int* restrict colind = d->efc_AR_colind;
  const int* restrict rowsuper = d->efc_J_rowsuper;
  const int* restrict efc_type = d->efc_type;
  const int* restrict efc_id = d->efc_id;
  int nenf = ne + nf;
  mjtNum improvement = 0;

  for (int bi=0; bi < nblocks; bi++) {
    int c = blockstart[bi];
    int i = efclist ? efclist[c] : c;

    // simple constraint (dim == 1)
    if (efc_type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
      int adr = rowadr[i];
      mjtNum res0 = b[i] + mju_dotSparse(AR+adr, force, rownnz[i], colind+adr);
      improvement += pgsScalarStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1],
                                   c, ne, nenf, floss, i);
      continue;
    }

    // elliptic cone constraint: get dimensionality, friction, and diagonal offset
    const mjContact* con = d->contact + efc_id[i];
    int dim = con->dim;
    const mjtNum* mu = con->friction;
    int diagoff = ARdiagoff[c];

    // fast path for dim == 3 elliptic contact
    if (dim == 3) {
      int a0 = rowadr[i+0], a1 = rowadr[i+1], a2 = rowadr[i+2];
      mjtNum res[3], Athis[9];

      // compute residual using 3-row supernode if available, else per-row sparse dot
      if (rowsuper && rowsuper[i] >= 2) {
        mjtNum d0, d1, d2;
        mju_dotSparseX3(&d0, &d1, &d2, AR+a0, AR+a1, AR+a2, force, rownnz[i], colind+a0);
        res[0] = b[i+0] + d0;
        res[1] = b[i+1] + d1;
        res[2] = b[i+2] + d2;
      } else {
        res[0] = b[i+0] + mju_dotSparse(AR+a0, force, rownnz[i+0], colind+a0);
        res[1] = b[i+1] + mju_dotSparse(AR+a1, force, rownnz[i+1], colind+a1);
        res[2] = b[i+2] + mju_dotSparse(AR+a2, force, rownnz[i+2], colind+a2);
      }

      // Athis = AR(this,this)
      mju_copy3(Athis+0, AR+a0+diagoff);
      mju_copy3(Athis+3, AR+a1+diagoff);
      mju_copy3(Athis+6, AR+a2+diagoff);

      // update block and accumulate improvement
      improvement += pgsUpdateElliptic3(force+i, res, Athis, ARdiag[2*c], mu);
    }

    // general elliptic contact (dim == 4 or dim == 6)
    else {
      improvement += pgsUpdateEllipticGeneral(m, d, force, i, dim, diagoff, ARdiag[2*c], mu);
    }
  }
  return improvement;
}


// extrapolate equality constraint forces with Nesterov momentum;
// fmom preserves the extrapolated force for the restart check since the sweep overwrites force
static inline void pgsNesterovEq(mjtNum* restrict force, mjtNum* restrict fprev,
                                 mjtNum* restrict fmom, const int* restrict efclist,
                                 mjtNum beta, int ne) {
  if (!efclist) {
    for (int c=0; c < ne; c++) {
      mjtNum fs = force[c];
      mjtNum fn = fs + beta*(fs - fprev[c]);
      fprev[c] = fs;
      force[c] = fn;
      fmom[c] = fn;
    }
  } else {
    for (int c=0; c < ne; c++) {
      int i = efclist[c];
      mjtNum fs = force[i];
      mjtNum fn = fs + beta*(fs - fprev[c]);
      fprev[c] = fs;
      force[i] = fn;
      fmom[c] = fn;
    }
  }
}


// extrapolate and project friction loss constraint forces with Nesterov momentum;
// fmom preserves the extrapolated force across the sweep (which overwrites force)
static inline void pgsNesterovFloss(mjtNum* restrict force, mjtNum* restrict fprev,
                                    mjtNum* restrict fmom, const mjtNum* restrict floss,
                                    const int* restrict efclist, mjtNum beta,
                                    int ne, int nenf) {
  if (!efclist) {
    for (int c=ne; c < nenf; c++) {
      mjtNum fs = force[c];
      mjtNum fn = mju_clip(fs + beta*(fs - fprev[c]), -floss[c], floss[c]);
      fprev[c] = fs;
      force[c] = fn;
      fmom[c] = fn;
    }
  } else {
    for (int c=ne; c < nenf; c++) {
      int i = efclist[c];
      mjtNum fs = force[i];
      mjtNum fn = mju_clip(fs + beta*(fs - fprev[c]), -floss[i], floss[i]);
      fprev[c] = fs;
      force[i] = fn;
      fmom[c] = fn;
    }
  }
}


// extrapolate and clamp inequality constraint forces with Nesterov momentum;
// fmom preserves the extrapolated force across the sweep (which overwrites force)
static inline void pgsNesterovIneq(mjtNum* restrict force, mjtNum* restrict fprev,
                                   mjtNum* restrict fmom, const int* restrict efclist,
                                   mjtNum beta, int nenf, int nefc) {
  if (!efclist) {
    for (int c=nenf; c < nefc; c++) {
      mjtNum fs = force[c];
      mjtNum fn = fs + beta*(fs - fprev[c]);
      if (fn < 0) {
        fn = 0;
      }
      fprev[c] = fs;
      force[c] = fn;
      fmom[c] = fn;
    }
  } else {
    for (int c=nenf; c < nefc; c++) {
      int i = efclist[c];
      mjtNum fs = force[i];
      mjtNum fn = fs + beta*(fs - fprev[c]);
      if (fn < 0) {
        fn = 0;
      }
      fprev[c] = fs;
      force[i] = fn;
      fmom[c] = fn;
    }
  }
}


// extrapolate constraint forces with Nesterov momentum (elliptic case, projected separately)
static inline void pgsNesterovEll(mjtNum* restrict force, mjtNum* restrict fprev,
                                  const int* restrict efclist, mjtNum beta, int nefc) {
  if (!efclist) {
    for (int c=0; c < nefc; c++) {
      mjtNum fs = force[c];
      force[c] = fs + beta*(fs - fprev[c]);
      fprev[c] = fs;
    }
  } else {
    for (int c=0; c < nefc; c++) {
      int i = efclist[c];
      mjtNum fs = force[i];
      force[i] = fs + beta*(fs - fprev[c]);
      fprev[c] = fs;
    }
  }
}


// capstan friction block update (one majorised chain projection step); return improvement
static mjtNum pgsUpdateCapstan(const mjModel* m, const mjData* d, mjtNum* restrict force, int i) {
#ifdef mjUSESINGLE
  const mjtNum pad = 1e-5f, steptol = 4*FLT_EPSILON;
#else
  const mjtNum pad = 1e-12, steptol = 4*DBL_EPSILON;
#endif
  int M = mj_capstanBlockLen(d->efc_type, d->efc_id, m->cap_tendonid, i, d->ne + d->nf);
  mjtNum res_c[mjMAXCAPBEND], old_c[mjMAXCAPBEND], shift[mjMAXCAPBEND];
  mjtNum A_c[mjMAXCAPBEND*mjMAXCAPBEND], sq[mjMAXCAPBEND], rsum[mjMAXCAPBEND], D[mjMAXCAPBEND];
  mjtNum beta_b[mjMAXCAPBEND], weight_b[mjMAXCAPBEND];
  residual(m, d, force, res_c, i, M, 0);
  mju_copy(old_c, force+i, M);

  // extract dense M x M AR submatrix
  extractBlock(m, d, A_c, i, M, /*flg_subR=*/0);

  // diagonal majoriser D_r = A_rr*(1 + sum_{j!=r} |A_rj|/sqrt(A_rr*A_jj)) >= A_c in Loewner order
  // (padded against IEEE rounding; exact for M == 1 and uncoupled diagonal blocks)
  for (int r=0; r < M; r++) {
    sq[r] = mju_sqrt(A_c[r*(M+1)]);
    rsum[r] = 0;
  }
  for (int r=0; r < M; r++) {
    for (int j=0; j < r; j++) {
      mjtNum sym = A_c[r*M+j]/2 + A_c[j*M+r]/2;
      mjtNum s_lo = mju_min(sq[r], sq[j]), s_hi = mju_max(sq[r], sq[j]);
      mjtNum ac = (mju_abs(sym) / s_lo) / s_hi;
      rsum[r] += ac;
      rsum[j] += ac;
    }
  }
  for (int r=0; r < M; r++) {
    mjtNum aii = A_c[r*(M+1)];
    D[r] = rsum[r] > 0 ? aii*(1 + pad)*(1 + rsum[r]) : aii;
    shift[r] = res_c[r] - D[r]*old_c[r];
  }

  mj_capstanGather(beta_b, weight_b, d->efc_id + i, d->cap_beta, d->cap_weight, M);
  mjtNum Tref = mj_capstanTref(m->cap_tendonid, d->ten_tref, d->efc_id[i]);
  mjtNum fnew[mjMAXCAPBEND], Tnew[mjMAXCAPBEND+1];
  if (mj_capstanProjectStrict(fnew, Tnew, M, beta_b, weight_b, Tref, shift, D) < 0) {
    return 0;
  }

  // treat rounding-level moves as a no-op only if every row is within 4*eps of its own local
  // adjacent segment tensions max(|T_r|, |T_{r+1}|) (exact T from capstanFace avoids subtraction
  // cancellation across exp(-sum beta) attenuation and equal-tension bends where f_r ~ 0)
  mjtNum df[mjMAXCAPBEND];
  int moved = 0;
  for (int r=0; r < M; r++) {
    df[r] = fnew[r] - old_c[r];
    mjtNum tloc = mju_max(mju_abs(Tnew[r]), mju_abs(Tnew[r+1]));
    if (mju_abs(df[r]) > steptol*tloc) {
      moved = 1;
    }
  }
  if (!moved) {
    return 0;
  }
  mju_copy(force+i, fnew, M);

  // exact face descent / lower bound from projection optimality (res_c'*df <= -df'*D*df,
  // equality on a constant active face): df'*(D - 0.5*A_c)*df >= 0.5*df'*D*df >= 0
  mjtNum qd = 0;
  for (int r=0; r < M; r++) {
    qd += D[r]*df[r]*df[r];
  }
  return mju_max(qd - mju_mulVecMatVec(df, A_c, df, M)/2, qd/2);
}


// capstan-enabled PGS sweep (handles capstan blocks, scalar rows, and elliptic contacts)
static mjNOINLINE mjtNum pgsSweepCapstan(
    const mjModel* m, const mjData* d, mjtNum* restrict force,
    const mjtNum* restrict ARdiag, const int* restrict ARdiagoff,
    const int* restrict blockstart, const int* restrict efclist,
    int ne, int nf, int nblocks, int is_sparse) {
  const mjtNum* restrict AR = d->efc_AR;
  const mjtNum* restrict b = d->efc_b;
  const mjtNum* restrict floss = d->efc_frictionloss;
  const int* restrict efc_type = d->efc_type;
  const int* restrict efc_id = d->efc_id;
  const int* restrict rowadr = d->efc_AR_rowadr;
  const int* restrict rownnz = d->efc_AR_rownnz;
  const int* restrict colind = d->efc_AR_colind;
  int d_nefc = d->nefc;
  int nenf = ne + nf;
  mjtNum improvement = 0;

  for (int bi=0; bi < nblocks; bi++) {
    int c = blockstart[bi];
    int i = efclist ? efclist[c] : c;
    int type = efc_type[i];

    // capstan friction block: one majorised chain projection step over Euler-Eytelwein polytope
    if (type == mjCNSTR_FRICTION_CAPSTAN) {
      improvement += pgsUpdateCapstan(m, d, force, i);
    }

    // elliptic cone contact
    else if (type == mjCNSTR_CONTACT_ELLIPTIC) {
      const mjContact* con = d->contact + efc_id[i];
      int diagoff = is_sparse ? ARdiagoff[c] : 0;
      improvement += pgsUpdateEllipticGeneral(m, d, force, i, con->dim, diagoff, ARdiag[2*c],
                                              con->friction);
    }

    // simple constraint (dim == 1)
    else {
      mjtNum res0;
      if (is_sparse) {
        int adr = rowadr[i];
        res0 = b[i] + mju_dotSparse(AR+adr, force, rownnz[i], colind+adr);
      } else {
        res0 = b[i] + mju_dot(AR+i*d_nefc, force, d_nefc);
      }
      improvement += pgsScalarStep(force+i, res0, ARdiag[2*c], ARdiag[2*c+1],
                                   c, ne, nenf, floss, i);
    }
  }
  return improvement;
}


// project momentum of one capstan block onto its friction cone; returns block length
static mjNOINLINE int pgsProjectCapstan(const mjModel* m, const mjData* d,
                                        mjtNum* restrict force, const mjtNum* restrict force_prev,
                                        int c, int i) {
  int M = mj_capstanBlockLen(d->efc_type, d->efc_id, m->cap_tendonid, i, d->ne + d->nf);
  mjtNum beta_b[mjMAXCAPBEND], weight_b[mjMAXCAPBEND];
  mjtNum neg_f[mjMAXCAPBEND], ones[mjMAXCAPBEND];
  mj_capstanGather(beta_b, weight_b, d->efc_id + i, d->cap_beta, d->cap_weight, M);
  for (int k=0; k < M; k++) {
    neg_f[k] = -force[i+k];
    ones[k] = 1;
  }
  mjtNum Tref = mj_capstanTref(m->cap_tendonid, d->ten_tref, d->efc_id[i]);
  mjtNum fproj[mjMAXCAPBEND];
  if (mj_capstanProjectStrict(fproj, NULL, M, beta_b, weight_b, Tref, neg_f, ones) >= 0) {
    mju_copy(force+i, fproj, M);
  } else {
    mju_copy(force+i, force_prev+c, M);
  }
  return M;
}


// core PGS solver: iterates over constraints specified by efclist
//   island: island index for stats (use -1 for monolithic, mapped to 0)
//   ne, nf, nefc: constraint type counts
//   efclist: maps list position c to monolithic efc index (NULL for sequential)
static void solPGS(const mjModel* m, mjData* d, int island,
                   int ne, int nf, int nefc,
                   const int* efclist, int maxiter) {
  const mjtNum* restrict floss = d->efc_frictionloss;
  mjtNum* restrict force = d->efc_force;
  int is_sparse = mj_isSparse(m);

  // detect identity efclist once to avoid indirect indexing in hot loops
  if (efclist) {
    int is_identity = 1;
    for (int c=0; c < nefc; c++) {
      if (efclist[c] != c) {
        is_identity = 0;
        break;
      }
    }
    if (is_identity) {
      efclist = NULL;
    }
  }

  mj_markStack(d);
  mjtNum* ARdiag = mjSTACKALLOC(d, 2*nefc, mjtNum);  // interleaved (inv, 1/inv)
  int* blockstart = mjSTACKALLOC(d, nefc, int);

  // build block-index array: one entry per constraint block; detect elliptic and capstan blocks
  int nblocks = 0;
  int has_elliptic = 0;
  int has_capstan = 0;
  int has_ncap = (m->ncap > 0 && nf > 0);
  for (int c=0; c < nefc; ) {
    blockstart[nblocks++] = c;
    int i = efclist ? efclist[c] : c;
    if (d->efc_type[i] == mjCNSTR_CONTACT_ELLIPTIC) {
      has_elliptic = 1;
      c += d->contact[d->efc_id[i]].dim;
    } else if (has_ncap && d->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN) {
      has_capstan = 1;
      c += mj_capstanBlockLen(d->efc_type, d->efc_id, m->cap_tendonid, i, d->ne + d->nf);
    } else {
      c++;
    }
  }

  // sparse diagonal offsets for O(1) elliptic block extraction
  int* ARdiagoff = (is_sparse && has_elliptic) ? mjSTACKALLOC(d, nefc, int) : NULL;

  // Nesterov momentum
  mjtBool nesterov = (mj_nesterov_momentum != 0);
  mjtNum* force_prev = NULL;
  mjtNum* force_momentum = NULL;
  if (nesterov) {
    force_prev = mjSTACKALLOC(d, nefc, mjtNum);
    force_momentum = mjSTACKALLOC(d, nefc, mjtNum);
    mju_gather(force_prev, force, efclist, nefc);
  }

  int island_stat = mjMAX(0, island);  // island index for diagnostic stats
  int record_stats = (island < mjNISLAND);
  mjtNum scale = inertiaScale(m, d, island);

  // precompute interleaved (1/diag, diag) of AR (and sparse diagonal offsets)
  ARdiaginv(m, d, ARdiag, /*interleaved=*/1, ARdiagoff, nefc, efclist, 0);

  // initial constraint state (only needed before loop when recording per-iter nchange stats)
  if (record_stats) {
    dualStateSet(m, d, force, d->efc_state, ne, nf, nefc, efclist, has_elliptic, has_capstan);
  }

  // seed PCG32 RNG with a fixed seed
  pcg32State rng;
  rng.state = 0;
  rng.inc = 1;
  pcg32Next(&rng);

  // main iteration
  int iter = 0;
  int nesterov_k = 0;  // Nesterov counter (resets on adaptive restart)
  int nenf = ne + nf;
  while (iter < maxiter) {
    // Nesterov momentum extrapolation
    if (nesterov) {
      mjtNum beta = 0;
      if (iter > 0) {
        beta = (mjtNum)(nesterov_k - 1) / (mjtNum)(nesterov_k + 2);
      }

      // update with momentum, save pre-extrapolation and extrapolated values
      if (beta > 0) {
        // fused extrapolate, project, and save for scalar-only constraints
        if (!has_elliptic && !has_capstan) {
          // equality: extrapolate without projection
          pgsNesterovEq(force, force_prev, force_momentum, efclist, beta, ne);

          // friction loss: extrapolate and project onto bounds
          pgsNesterovFloss(force, force_prev, force_momentum, floss, efclist, beta, ne, nenf);

          // limit and contact: extrapolate and clamp to non-negative
          pgsNesterovIneq(force, force_prev, force_momentum, efclist, beta, nenf, nefc);
        }

        // general case with elliptic contacts or capstan blocks
        else {
          // extrapolate force and save pre-extrapolation value
          pgsNesterovEll(force, force_prev, efclist, beta, nefc);

          // friction loss and capstan: project onto bounds / cone
          for (int c=ne; c < nenf; c++) {
            int i = efclist ? efclist[c] : c;
            if (has_capstan && d->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN) {
              c += pgsProjectCapstan(m, d, force, force_prev, c, i) - 1;
              continue;
            }
            force[i] = mju_clip(force[i], -floss[i], floss[i]);
          }

          // contact force: project onto friction cone
          for (int c=nenf; c < nefc; ) {
            int i = efclist ? efclist[c] : c;
            int type = d->efc_type[i];
            int dim = 1;
            const mjtNum* mu = NULL;
            if (type == mjCNSTR_CONTACT_ELLIPTIC) {
              const mjContact* con = d->contact + d->efc_id[i];
              dim = con->dim;
              mu = con->friction;
            }
            projectCone(force+i, mu, dim, type);
            c += dim;
          }

          // save extrapolated point for gradient restart check
          mju_gather(force_momentum, force, efclist, nefc);
        }
      }

      // iter == 0 or beta <= 0 (nesterov_k <= 1): just save current force
      else {
        mju_gather(force_prev, force, efclist, nefc);

        // no extrapolation: momentum point is the current force
        mju_copy(force_momentum, force_prev, nefc);
      }
    }

    // shuffle constraint visitation order
    shuffleInt(blockstart, nblocks, &rng);

    // perform one sweep over constraint blocks
    mjtNum improvement = 0;
    if (has_capstan) {
      improvement = pgsSweepCapstan(m, d, force, ARdiag, ARdiagoff, blockstart, efclist,
                                    ne, nf, nblocks, is_sparse);
    } else if (!has_elliptic) {
      // scalar-only constraints
      if (!is_sparse) {
        improvement = pgsSweepScalarDense(d, force, ARdiag, blockstart, efclist, ne, nf, nblocks);
      } else {
        improvement = pgsSweepScalarSparse(d, force, ARdiag, blockstart, efclist, ne, nf, nblocks);
      }
    } else if (!is_sparse) {
      // dense AR with elliptic contacts
      improvement = pgsSweepEllipticDense(m, d, force, ARdiag, blockstart, efclist,
                                          ne, nf, nblocks);
    } else {
      // sparse AR with elliptic contacts
      improvement = pgsSweepEllipticSparse(m, d, force, ARdiag, ARdiagoff, blockstart,
                                           efclist, ne, nf, nblocks);
    }

    // scale improvement; update constraint state and save stats when recorded
    improvement *= scale;
    if (record_stats && iter < mjNSOLVER) {
      int nchange = 0;
      int nactive = dualStateUpdate(m, d, force, d->efc_state, ne, nf, nefc,
                                    efclist, has_elliptic, has_capstan, &nchange);
      saveStats(d, island_stat, iter, improvement, 0, 0, nactive, nchange, 0, 0);
    }

    // Nesterov gradient restart (O'Donoghue-Candès): reset when correction opposes extrapolation
    if (nesterov) {
      mjtBool restart = false;
      if (iter > 0) {
        mjtNum dot_corr_extr = 0;
        for (int c=0; c < nefc; c++) {
          int i = efclist ? efclist[c] : c;
          mjtNum correction = force[i] - force_momentum[c];
          mjtNum extrapolation = force_momentum[c] - force_prev[c];
          dot_corr_extr += correction * extrapolation;
        }
        restart = (dot_corr_extr < 0);
      }

      if (restart) {
        nesterov_k = 1;  // one plain sweep (beta = 0) before extrapolating again
      } else {
        nesterov_k++;
      }
    }

    // increment iteration count
    iter++;

    // terminate
    if (improvement < m->opt.tolerance) {
      break;
    }
  }

  // finalize constraint state when per-iter state tracking was skipped
  if (!record_stats || iter > mjNSOLVER) {
    dualStateSet(m, d, force, d->efc_state, ne, nf, nefc, efclist, has_elliptic, has_capstan);
  }

  // finalize statistics
  if (island_stat < mjNISLAND) {
    // update solver iterations
    d->solver_niter[island_stat] += iter;

    // set nnz
    if (is_sparse) {
      int nnz = 0;
      for (int c=0; c < nefc; c++) {
        nnz += d->efc_AR_rownnz[efclist ? efclist[c] : c];
      }
      d->solver_nnz[island_stat] = nnz;
    } else {
      d->solver_nnz[island_stat] = nefc*nefc;
    }
  }

  mj_freeStack(d);
}


// PGS entry point (monolithic, no dualFinish — caller handles it)
void mj_solPGS(const mjModel* m, mjData* d, int maxiter) {
  solPGS(m, d, /*island=*/-1, d->ne, d->nf, d->nefc, /*efclist=*/NULL, maxiter);
}


// PGS entry point (one island)
void mj_solPGS_island(const mjModel* m, mjData* d, int island, int maxiter) {
  int ne = d->island_ne[island];
  int nf = d->island_nf[island];
  int nefc = d->island_nefc[island];
  int iefcadr = d->island_iefcadr[island];
  const int* efclist = d->map_iefc2efc + iefcadr;
  solPGS(m, d, island, ne, nf, nefc, efclist, maxiter);
}


//---------------------------- NoSlip solver -------------------------------------------------------

// core NoSlip solver: iterates over constraints specified by efclist
//   island: island index for stats (use -1 for monolithic, mapped to 0)
//   ne, nf, nefc: constraint type counts
//   efclist: maps list position c to monolithic efc index (NULL for sequential)
static void solNoSlip(const mjModel* m, mjData* d, int island,
                      int ne, int nf, int nefc,
                      const int* efclist, int maxiter) {
  int dim, iter = 0;
  const mjtNum* floss = d->efc_frictionloss;
  mjtNum* force = d->efc_force;
  mjtNum* mu;
  mjtNum improvement;
  mjtNum Ac[25], bc[5], res[5], oldforce[5], delta[5], mid, y, K0, K1;
  mjContact* con;
  mj_markStack(d);
  mjtNum* ARinv = mjSTACKALLOC(d, nefc, mjtNum);

  int island_stat = mjMAX(0, island);
  mjtNum scale = inertiaScale(m, d, island);

  // precompute inverse diagonal of A
  ARdiaginv(m, d, ARinv, /*interleaved=*/0, NULL, nefc, efclist, 1);

  // initial constraint state
  dualState(m, d, d->efc_state, ne, nf, nefc, efclist);

  // main iteration
  while (iter < maxiter) {
    // clear improvement
    improvement = 0;

    // correct for cost change at iter 0
    if (iter == 0) {
      for (int c=0; c < nefc; c++) {
        int i = efclist ? efclist[c] : c;
        mjtNum fi = force[i];
        if (m->flg_efficiency && c >= ne && c < ne+nf) {
          mjtNum s;
          mj_efficiencyRow(m, d, d->efc_type[i], d->efc_id[i], NULL, &s);
          fi -= s;
        }
        improvement += fi*fi*d->efc_R[i]/2;
      }
    }

    // perform one sweep: dry friction
    for (int c=ne; c < ne+nf; c++) {
      int i = efclist ? efclist[c] : c;

      // leave coupled capstan friction rows untouched
      if (m->ncap > 0 && d->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN) {
        continue;
      }

      // compute residual, save old
      residual(m, d, force, res, i, 1, 1);
      oldforce[0] = force[i];

      // unconstrained minimum
      force[i] -= res[0]*ARinv[c];

      // impose interval constraints
      if (force[i] < -floss[i]) {
        force[i] = -floss[i];
      } else if (force[i] > floss[i]) {
        force[i] = floss[i];
      }

      // add to improvement
      delta[0] = force[i] - oldforce[0];
      improvement -= delta[0]*delta[0]/(2*ARinv[c]) + delta[0]*res[0];
    }

    // perform one sweep: contact friction
    for (int c=ne+nf; c < nefc; c++) {
      int i = efclist ? efclist[c] : c;

      // pyramidal contact
      if (d->efc_type[i] == mjCNSTR_CONTACT_PYRAMIDAL) {
        // get contact info
        con = d->contact + d->efc_id[i];
        dim = con->dim;
        mu = con->friction;

        // loop over pairs of opposing pyramid edges
        for (int j=i; j < i+2*(dim-1); j+=2) {
          // compute residual, save old
          residual(m, d, force, res, j, 2, 1);
          copy2(oldforce, force+j);

          // Ac = AR-submatrix
          extractBlock(m, d, Ac, j, 2, 1);

          // bc = b-subvector + Ac,rest * f_rest
          bc[0] = res[0] - dot2(Ac, oldforce);
          bc[1] = res[1] - dot2(Ac+2, oldforce);

          // f0 = mid+y, f1 = mid-y
          mid = (force[j]+force[j+1])/2;
          y = (force[j]-force[j+1])/2;

          // K1 = A00 + A11 - 2*A01,  K0 = mid*A00 - mid*A11 + b0 - b1
          K1 = Ac[0] + Ac[3] - Ac[1] - Ac[2];
          K0 = mid*(Ac[0] - Ac[3]) + bc[0] - bc[1];

          // guard against Ac==0
          if (K1 < mjMINVAL) {
            force[j] = force[j+1] = mid;
          }

          // otherwise minimize over y \in [-mid, mid]
          else {
            // unconstrained minimum
            y = -K0/K1;

            // clamp and assign
            if (y < -mid) {
              force[j] = 0;
              force[j+1] = 2*mid;
            } else if (y > mid) {
              force[j] = 2*mid;
              force[j+1] = 0;
            } else {
              force[j] = mid+y;
              force[j+1] = mid-y;
            }
          }

          // accumulate improvement
          improvement -= costChange(Ac, force+j, oldforce, res, 2);
        }

        // skip the rest of this contact
        c += 2*(dim-1)-1;
      }

      // elliptic contact
      else if (d->efc_type[i] == mjCNSTR_CONTACT_ELLIPTIC) {
        // get contact info
        con = d->contact + d->efc_id[i];
        dim = con->dim;
        mu = con->friction;

        // compute residual, save old
        residual(m, d, force, res, i+1, dim-1, 1);
        if (dim == 3) {
          copy2(oldforce, force+i+1);
        } else {
          mju_copy(oldforce, force+i+1, dim-1);
        }

        // Ac = AR-submatrix
        extractBlock(m, d, Ac, i+1, dim-1, 1);

        // bc = b-subvector + Ac,rest * f_rest
        if (dim == 3) {
          bc[0] = res[0] - dot2(Ac, oldforce);
          bc[1] = res[1] - dot2(Ac+2, oldforce);
        } else {
          mju_copy(bc, res, dim-1);
          for (int j=0; j < dim-1; j++) {
            bc[j] -= (dim == 4) ? mju_dot3(Ac+j*3, oldforce)
                                : mju_dot(Ac+j*(dim-1), oldforce, dim-1);
          }
        }

        // guard for f_normal==0
        if (force[i] < mjMINVAL) {
          if (dim == 3) {
            zero2(force+i+1);
          } else {
            mju_zero(force+i+1, dim-1);
          }
        }

        // QCQP
        else {
          solveQCQP(force, i, dim, Ac, bc, mu);
        }

        // accumulate improvement
        improvement -= costChange(Ac, force+i+1, oldforce, res, dim-1);

        // skip the rest of this contact
        c += (dim-1);
      }
    }

    // update constraint state
    int nchange;
    int nactive = dualStateChange(m, d, d->efc_state, ne, nf, nefc, efclist, &nchange);

    // scale improvement, save stats
    improvement *= scale;

    // save noslip stats after all the entries from regular solver
    if (island_stat < mjNISLAND) {
      int stats_iter = iter + d->solver_niter[island_stat];
      saveStats(d, island_stat, stats_iter, improvement, 0, 0, nactive, nchange, 0, 0);
    }

    // increment iteration count
    iter++;

    // terminate
    if (improvement < m->opt.noslip_tolerance) {
      break;
    }
  }

  // update solver iterations
  if (island_stat < mjNISLAND) {
    d->solver_niter[island_stat] += iter;
  }

  mj_freeStack(d);
}


// NoSlip entry point (monolithic, no dualFinish — caller handles it)
void mj_solNoSlip(const mjModel* m, mjData* d, int maxiter) {
  solNoSlip(m, d, /*island=*/-1, d->ne, d->nf, d->nefc, /*efclist=*/NULL, maxiter);
}


// NoSlip entry point (one island)
void mj_solNoSlip_island(const mjModel* m, mjData* d, int island, int maxiter) {
  int ne = d->island_ne[island];
  int nf = d->island_nf[island];
  int nefc = d->island_nefc[island];
  int iefcadr = d->island_iefcadr[island];

  solNoSlip(m, d, island, ne, nf, nefc, d->map_iefc2efc + iefcadr, maxiter);
}


//------------------------- Primal solvers ---------------------------------------------------------

// max number of pre-scanned elliptic/scalar runs in mjPrimalContext
#define mjMAXCONERUNS 64

// contiguous run in [efc_cone_start, nefc): dim is 3/4/6 for 4-wide elliptic, 0 for scalar
typedef struct {
  int start;
  int end;
  int dim;
} mjConeRun;

// Primal context
typedef struct {
  int is_sparse;          // 1: sparse, 0: dense
  int is_elliptic;        // 1: elliptic, 0: pyramidal
  int island;             // current island index, -1 if monolithic

  // sizes
  int nv;                 // number of dofs
  int ne;                 // number of equalities
  int nf;                 // number of friction constraints
  int nefc;               // number of all constraints
  int nJ;                 // number of nonzeros in Jacobian

  // contact array
  mjContact* contact;

  // dof arrays
  const mjtNum* qfrc_smooth;
  const mjtNum* qacc_smooth;
  mjtNum* qfrc_constraint;
  mjtNum* qacc;

  // inertia
  int* M_rownnz;
  int* M_rowadr;
  int* M_colind;
  mjtNum* M;
  mjtNum* qLD;
  mjtNum* qLDiagInv;

  // efc arrays
  const mjtNum* efc_D;
  const mjtNum* efc_R;
  const mjtNum* efc_frictionloss;
  const mjtNum* efc_aref;
  const int* efc_id;
  const int* efc_type;
  mjtNum* efc_force;
  int* efc_state;

  // Jacobians
  int* J_rownnz;
  int* J_rowadr;
  int* J_rowsuper;
  int* J_colind;
  mjtNum* J;
  int* JT_rownnz;
  int* JT_rowadr;
  int* JT_rowsuper;
  int* JT_colind;
  mjtNum* JT;

  // common arrays (PrimalAllocate)
  mjtNum* Jaref;          // Jac*qacc - aref                              (nefc x 1)
  mjtNum* Jv;             // Jac*search                                   (nefc x 1)
  mjtNum* Ma;             // M*qacc                                       (nv x 1)
  mjtNum* Mv;             // M*search                                     (nv x 1)
  mjtNum* grad;           // gradient of master cost                      (nv x 1)
  mjtNum* Mgrad;          // M\grad or H\grad                             (nv x 1)
  mjtNum* search;         // linesearch vector                            (nv x 1)
  mjtNum* quad;           // quadratic polynomials for constraint costs   (nefc x 3)
  int* oldstate;          // previous constraint state                    (nefc x 1)
  int efc_cone_start;                  // first elliptic contact row, or nefc if none
  int ncone_runs;                      // number of runs in [efc_cone_start, nefc)
  mjConeRun cone_runs[mjMAXCONERUNS];  // pre-scanned 4-wide elliptic and scalar runs

  // CG arrays (PrimalAllocate, CG only)
  mjtNum* gradold;        // previous gradient                            (nv x 1)
  mjtNum* Mgradold;       // previous preconditioned gradient             (nv x 1)
#ifdef mjCG_PRP
  mjtNum* Mgraddif;       // M\(grad - gradold)                           (nv x 1)
#endif

  // Newton arrays, known-size (PrimalAllocate)
  mjtNum* D;              // constraint inertia                           (nefc x 1)
  mjtNum* cholupd;        // scratch for rank-1 Cholesky updates          (nv x 1)
  mjtNum* cholscratch;    // dense accumulator for the sparse kernels     (nv x 1)
  mjtNum* LTJ;            // V*J for cone Cholesky updates                (5 x nv)
  int* H_rowadr;          // Hessian row addresses                        (nv x 1)
  int* H_rownnz;          // Hessian row nonzeros                         (nv x 1)
  int* HT_rownnz;         // Hessian transpose row nonzeros               (nv x 1)
  int* HT_rowadr;         // Hessian transpose row addresses              (nv x 1)
  int* L_rownnz;          // Hessian factor row nonzeros                  (nv x 1)
  int* L_rowadr;          // Hessian factor row addresses                 (nv x 1)
  int* LT_rownnz;         // Hessian factor transpose row nonzeros        (nv x 1)
  int* LT_rowadr;         // Hessian factor transpose row addresses       (nv x 1)

  // Newton arrays, computed-size (MakeHessian)
  int nH;                 // number of nonzeros in Hessian H
  int* H_colind;          // Hessian column indices                       (nH x 1)
  int* HT_colind;         // Hessian transpose column indices             (nH x 1)
  mjtNum* H;              // Hessian                                      (nH x 1)
  int nL;                 // number of nonzeros in Cholesky factor L
  int* L_colind;          // Cholesky factor column indices               (nL x 1)
  int* LT_colind;         // Cholesky factor transpose column indices     (nL x 1)
  int* LT_map;            // CSC-to-CSR index mapping                     (nL x 1)
  int* L_super;           // Cholesky factor supernode sizes              (nv x 1)
  mjtNum* L;              // Cholesky factor                              (nL x 1)
  mjtNum* Lcone;          // Cholesky factor with cone contributions      (nL x 1)

  // Newton sparse fill-reducing ordering (MakeHessian): NULL when natural order is kept
  int* perm;              // DOF permutation old -> new                   (nv x 1)
  int* HJ_colind;         // J column indices in Hessian order            (nJ x 1)
  mjtNum* HJ;             // J values in Hessian order                    (nJ x 1)
  int* HJT_rownnz;        // J' row nonzeros in Hessian order             (nv x 1)
  int* HJT_rowadr;        // J' row addresses in Hessian order            (nv x 1)
  int* HJT_rowsuper;      // J' supernodes in Hessian order               (nv x 1)
  int* HJT_colind;        // J' column indices in Hessian order           (nJ x 1)
  mjtNum* HJT;            // J' values in Hessian order                   (nJ x 1)
  int* HM_rownnz;         // M lower-triangle row nonzeros, Hessian order (nv x 1)
  int* HM_rowadr;         // M lower-triangle row addresses, Hessian ord  (nv x 1)
  int* HM_colind;         // M lower-triangle column indices              (nM x 1)
  mjtNum* HM;             // M lower-triangle values                      (nM x 1)

  // implicit effective metric (built per step in mj_fwdPosition): when active, ctx.qfrc_smooth
  // is pre-shifted by +c and Ma/Mv carry the metric terms, so the stock objective/gradient/
  // linesearch formulas below operate in the Mtilde = M + h*D + h^2*K metric unchanged
  int flg_metric;         // effective metric active for this solve
  const mjModel* fm;      // model, for the metric calls
  mjData* fd;             // data, for the metric calls
  mjtNum* epL;            // CG: per-dof diagonal with efc and contact rows folded in
                          // (mj_effPrecFold), length nep (up to mj_effFoldDiagSize), or NULL
  int nep;                // allocated length of epL in mjtNum, 0 when epL is NULL

  // Newton: lower-triangle view of the metric matrix S = diag(h*D+h^2*K) + K_csr, built by
  // mj_effLower on the solver stack, merged into the Hessian alongside M
  int nS;                 // total nonzeros of the view
  int S_nr1;              // rank-1 row count, set by PrimalAllocate
  int S_nR;               // rank-1 total nonzeros, set by PrimalAllocate
  int S_conK;             // whether mj_effLower uses efm_conK, set by PrimalAllocate
  int* S_rownnz;          // view row nonzeros                            (nv x 1)
  int* S_rowadr;          // view row addresses                           (nv x 1)
  int* S_colind;          // view column indices                          (nS x 1)
  mjtNum* S_val;          // view values                                  (nS x 1)

  // globals
  mjtNum cost;            // constraint + Gauss cost
  mjtNum quadGauss[3];    // quadratic polynomial for Gauss cost
  mjtNum scale;           // scaling factor for improvement and gradient
  int nactive;            // number of active constraints
  int ncone;              // number of contacts in cone state
  int nupdate;            // number of Cholesky updates

  // cone fold gate (sparse and dense)
  int* pathcost;          // reverse-etree path costs of L rows               (nv x 1)
  int* dense_cols;        // nonzero column scratch for dense outer products  (nv x 1)
  mjtSize Lflops;         // sum of squared L row nonzeros (2x factorization MACs)
  int cone_fold;          // cached fold decision (-1: recompute)
  int flg_Lvalid;         // 1 if L holds chol(H), 0 if deferred while folding
  int flg_Hdirty;         // 1 if H has incremental downdates since full build
  int ndowndate;          // accumulated H downdates since full build

  // cone fold workspace, allocated on the first fold (elliptic sparse)
  mjtNum* Hcone;          // cone-inclusive Hessian                           (nH x 1)

  // linesearch diagnostics
  int LSiter;             // number of linesearch iterations
  int LSresult;           // linesearch result
  mjtNum LSslope;         // linesearch slope at solution
  mjtNum snorm;           // search vector length from PrimalSearch

  // capstan friction arrays (kept at end so earlier hot fields preserve compact offsets)
  int has_capstan;        // 1: capstan friction blocks present, 0: none
  int max_cap_bends;      // max bend count in any capstan block of this solve
  const int* cap_tendonid;
  const mjtNum* cap_beta;
  const mjtNum* cap_weight;
  const mjtNum* ten_tref;

  // matrix-free 0D SPH pressure rows (stateless unilateral soft penalty, CG only)
  int npressure;
  const mjSphGrid* pressure_grids;
  mjtNum** pressure_Jaref;
  mjtNum** pressure_Jp;
  mjtNum* pressure_force;
  mjtNum* pressure_x3;
} mjPrimalContext;

// forward declarations for matrix-free SPH pressure hooks in mj_solPrimal
static void primalMulPressureJ(mjPrimalContext* ctx, const mjtNum* qvec, int to_Jp);
static void primalUpdatePressure(mjPrimalContext* ctx);


// return dim (3, 4, or 6) if 4 contiguous elliptic contacts of that dim start at pos, else 0
static inline int matchConeBatch4(const mjPrimalContext* ctx, int pos) {
  if (ctx->efc_type[pos] != mjCNSTR_CONTACT_ELLIPTIC) {
    return 0;
  }
  int dim = ctx->contact[ctx->efc_id[pos]].dim;
  if ((dim != 3 && dim != 4 && dim != 6) || pos + 4*dim > ctx->nefc) {
    return 0;
  }
  if (ctx->efc_type[pos+1*dim] == mjCNSTR_CONTACT_ELLIPTIC &&
      ctx->contact[ctx->efc_id[pos+1*dim]].dim == dim &&
      ctx->efc_type[pos+2*dim] == mjCNSTR_CONTACT_ELLIPTIC &&
      ctx->contact[ctx->efc_id[pos+2*dim]].dim == dim &&
      ctx->efc_type[pos+3*dim] == mjCNSTR_CONTACT_ELLIPTIC &&
      ctx->contact[ctx->efc_id[pos+3*dim]].dim == dim) {
    return dim;
  }
  return 0;
}


// partition [efc_cone_start, nefc) into 4-wide dim=3/4/6 elliptic runs and scalar runs
static void scanConeRuns(mjPrimalContext* ctx) {
  int nruns = 0, pos = ctx->efc_cone_start, nefc = ctx->nefc;
  while (pos < nefc) {
    // last slot absorbs any remaining rows as a scalar run
    if (nruns == mjMAXCONERUNS - 1) {
      ctx->cone_runs[nruns++] = (mjConeRun){pos, nefc, 0};
      break;
    }

    // 4-wide batched elliptic run (dim 3, 4, or 6)
    int dim = matchConeBatch4(ctx, pos);
    if (dim) {
      int start = pos;
      do {
        pos += 4*dim;
      } while (pos < nefc && matchConeBatch4(ctx, pos) == dim);
      ctx->cone_runs[nruns++] = (mjConeRun){start, pos, dim};
    }

    // scalar run: merge non-batched rows until the next 4-wide batch
    else {
      int start = pos;
      do {
        pos += (ctx->efc_type[pos] == mjCNSTR_CONTACT_ELLIPTIC)
                   ? ctx->contact[ctx->efc_id[pos]].dim : 1;
      } while (pos < nefc && !matchConeBatch4(ctx, pos));
      ctx->cone_runs[nruns++] = (mjConeRun){start, pos, 0};
    }
  }
  ctx->ncone_runs = nruns;
}


// number of consecutive capstan rows of one tendon starting at row i in ctx
static int capstanBlockLen(const mjPrimalContext* ctx, int i) {
  return mj_capstanBlockLen(ctx->efc_type, ctx->efc_id, ctx->cap_tendonid, i, ctx->ne + ctx->nf);
}


// gather bend coefficients and tail weights of the M capstan rows starting at row i in ctx
static void capstanGather(mjtNum* beta, mjtNum* weight, const mjPrimalContext* ctx, int i, int M) {
  mj_capstanGather(beta, weight, ctx->efc_id + i, ctx->cap_beta, ctx->cap_weight, M);
}


// scan friction rows in ctx for capstan blocks and wire capstan array pointers if present
static mjNOINLINE void primalScanCapstan(const mjModel* m, const mjData* d, mjPrimalContext* ctx) {
  int max_M = 0;
  for (int i = ctx->ne; i < ctx->ne + ctx->nf; i++) {
    if (ctx->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN) {
      int M = mj_capstanBlockLen(ctx->efc_type, ctx->efc_id, m->cap_tendonid, i,
                                 ctx->ne + ctx->nf);
      if (M > max_M) {
        max_M = M;
      }
      i += M - 1;
    }
  }
  if (max_M > 0) {
    ctx->has_capstan = 1;
    ctx->max_cap_bends = max_M;
    ctx->cap_tendonid = m->cap_tendonid;
    ctx->cap_beta = d->cap_beta;
    ctx->cap_weight = d->cap_weight;
    ctx->ten_tref = d->ten_tref;
  }
}


// set sizes and pointers to mjData arrays in mjPrimalContext
static void PrimalPointers(const mjModel* m, const mjData* d, mjPrimalContext* ctx,
                           int island, int flg_skip_smooth) {
  // clear everything
  memset(ctx, 0, sizeof(mjPrimalContext));

  // globals
  ctx->is_sparse = mj_isSparse(m);
  ctx->is_elliptic = (m->opt.cone == mjCONE_ELLIPTIC);
  ctx->contact = d->contact;
  ctx->island = island;
  ctx->cone_fold = -1;

  // set sizes and pointers (monolithic)
  if (island < 0) {
    // sizes
    ctx->nv               = m->nv;
    ctx->ne               = d->ne;
    ctx->nf               = d->nf;
    ctx->nefc             = d->nefc;
    ctx->nJ               = d->nJ;

    // dof arrays
    ctx->qfrc_smooth      = d->qfrc_smooth;
    ctx->qfrc_constraint  = d->qfrc_constraint;
    ctx->qacc_smooth      = flg_skip_smooth ? NULL : d->qacc_smooth;
    ctx->qacc             = d->qacc;

    // inertia
    ctx->M_rownnz         = m->M_rownnz;
    ctx->M_rowadr         = m->M_rowadr;
    ctx->M_colind         = m->M_colind;
    ctx->M                = d->M;
    ctx->qLD              = d->qLD;
    ctx->qLDiagInv        = d->qLDiagInv;

    // efc arrays
    ctx->efc_D            = d->efc_D;
    ctx->efc_R            = d->efc_R;
    ctx->efc_frictionloss = d->efc_frictionloss;
    ctx->efc_aref         = d->efc_aref;
    ctx->efc_id           = d->efc_id;
    ctx->efc_type         = d->efc_type;
    ctx->efc_force        = d->efc_force;
    ctx->efc_state        = d->efc_state;

    // Jacobians
    ctx->J                = d->efc_J;
    if (ctx->is_sparse) {
      ctx->J_rownnz       = d->efc_J_rownnz;
      ctx->J_rowadr       = d->efc_J_rowadr;
      ctx->J_rowsuper     = d->efc_J_rowsuper;
      ctx->J_colind       = d->efc_J_colind;
    }
  }

  // set sizes and pointers (per-island)
  else {
    // sizes
    ctx->nv               = d->island_nv[island];
    ctx->ne               = d->island_ne[island];
    ctx->nf               = d->island_nf[island];
    ctx->nefc             = d->island_nefc[island];

    // dof arrays
    int idofadr           = d->island_idofadr[island];
    ctx->qfrc_smooth      = d->ifrc_smooth       + idofadr;
    ctx->qfrc_constraint  = d->ifrc_constraint   + idofadr;
    ctx->qacc_smooth      = (flg_skip_smooth && ctx->nefc > 0) ? NULL : d->iacc_smooth + idofadr;
    ctx->qacc             = d->iacc              + idofadr;

    // efc arrays
    int iefcadr           = d->island_iefcadr[island];
    ctx->efc_D            = d->iefc_D            + iefcadr;
    ctx->efc_R            = d->iefc_R            + iefcadr;
    ctx->efc_frictionloss = d->iefc_frictionloss + iefcadr;
    ctx->efc_aref         = d->iefc_aref         + iefcadr;
    ctx->efc_id           = d->iefc_id           + iefcadr;
    ctx->efc_type         = d->iefc_type         + iefcadr;
    ctx->efc_force        = d->iefc_force        + iefcadr;
    ctx->efc_state        = d->iefc_state        + iefcadr;

    // single island covering all DOFs: mj_island fills map_dof2idof and map_efc2iefc in
    // ascending order per island, so both maps are the identity and monolithic M, qLD, and J
    // can be reused directly without copying
    if (d->nisland == 1 && d->nidof == m->nv) {
      int use_qH = mj_effUseQH(d);
      ctx->nJ               = d->nJ;
      ctx->M_rownnz         = m->M_rownnz;
      ctx->M_rowadr         = m->M_rowadr;
      ctx->M_colind         = m->M_colind;
      ctx->M                = d->M;
      ctx->qLD              = use_qH ? d->qH : d->qLD;
      ctx->qLDiagInv        = use_qH ? d->qHDiagInv : d->qLDiagInv;
      ctx->J                = d->efc_J;
      if (ctx->is_sparse) {
        ctx->J_rownnz       = d->efc_J_rownnz;
        ctx->J_rowadr       = d->efc_J_rowadr;
        ctx->J_rowsuper     = d->efc_J_rowsuper;
        ctx->J_colind       = d->efc_J_colind;
      }
    }
  }

  // check whether any elliptic contact constraint is actually present and partition cone runs
  ctx->efc_cone_start = ctx->nefc;
  ctx->ncone_runs = 0;
  if (ctx->is_elliptic) {
    int has_elliptic = 0;
    if (d->ncon > 0) {
      for (int i = ctx->ne + ctx->nf; i < ctx->nefc; i++) {
        if (ctx->efc_type[i] == mjCNSTR_CONTACT_ELLIPTIC) {
          ctx->efc_cone_start = i;
          has_elliptic = 1;
          break;
        }
      }
    }
    ctx->is_elliptic = has_elliptic;
    if (has_elliptic) {
      scanConeRuns(ctx);
    }
  }

  // check whether any capstan friction block is present in this solve
  if (m->ncap > 0 && ctx->nf > 0) {
    primalScanCapstan(m, d, ctx);
  }
}


// extract island M, qLD (or qH), and qLDiagInv using contiguous tree-DOF runs
static void primalExtractIslandM(const mjModel* m, const mjData* d, mjPrimalContext* ctx,
                                 const mjtNum* gLD, const mjtNum* gLDiagInv) {
  int nv = ctx->nv;
  int idofadr = d->island_idofadr[ctx->island];
  const int* restrict idof2dof = d->map_idof2dof + idofadr;

  // M and qLD are block-diagonal by tree, and each tree's DOFs are contiguous in both global and
  // island order, so every column in a contiguous run shifts by the constant delta = k0 - r
  int adr = 0;
  for (int r=0; r < nv; ) {
    int k0 = idof2dof[r];
    int delta = k0 - r;
    int len = 1;
    while (r + len < nv && idof2dof[r+len] == k0 + len) {
      len++;
    }

    int src0 = m->M_rowadr[k0];
    int run_nnz = (m->M_rowadr[k0+len-1] + m->M_rownnz[k0+len-1]) - src0;
    mju_copyInt(ctx->M_rownnz + r, m->M_rownnz + k0, len);
    int row_shift = src0 - adr;
    for (int i=0; i < len; i++) {
      ctx->M_rowadr[r+i] = m->M_rowadr[k0+i] - row_shift;
    }
    if (delta == 0) {
      mju_copyInt(ctx->M_colind + adr, m->M_colind + src0, run_nnz);
    } else {
      const int* restrict src_col = m->M_colind + src0;
      int* restrict dst_col = ctx->M_colind + adr;
      for (int j=0; j < run_nnz; j++) {
        dst_col[j] = src_col[j] - delta;
      }
    }
    mju_copy(ctx->qLD + adr, gLD + src0, run_nnz);
    mju_copy(ctx->M + adr, d->M + src0, run_nnz);
    mju_copy(ctx->qLDiagInv + r, gLDiagInv + k0, len);

    adr += run_nnz;
    r += len;
  }
}


// fused island sparse J extraction, J_rowsuper construction, and JT transpose
static void primalExtractIslandJAndTranspose(const mjData* d, mjPrimalContext* ctx) {
  int nv = ctx->nv;
  int nefc = ctx->nefc;
  int island = ctx->island;
  int idofadr = d->island_idofadr[island];
  int iefcadr = d->island_iefcadr[island];
  const int* restrict idof2dof = d->map_idof2dof + idofadr;
  const int* restrict dof2idof = d->map_dof2idof;
  const int* restrict iefc2efc = d->map_iefc2efc + iefcadr;

  int* restrict J_rownnz = ctx->J_rownnz;
  int* restrict J_rowadr = ctx->J_rowadr;
  int* restrict J_rowsuper = ctx->J_rowsuper;
  int* restrict J_colind = ctx->J_colind;
  mjtNum* restrict J = ctx->J;

  int* restrict JT_rownnz = ctx->JT_rownnz;
  int* restrict JT_rowadr = ctx->JT_rowadr;
  int* restrict JT_rowsuper = ctx->JT_rowsuper;

  // initialize JT counts and supernode flags
  mju_zeroInt(JT_rownnz, nv);
  for (int i=0; i < nv-1; i++) {
    JT_rowsuper[i] = 1;
  }
  JT_rowsuper[nv-1] = 0;

  // contiguous island DOF slice allows constant subtraction instead of dof2idof gather
  int contiguous_dof = (idof2dof[nv-1] - idof2dof[0] == nv - 1);
  int dof0 = idof2dof[0];

  // pass 1: extract J using d->efc_J_rowsuper runs, detect J_rowsuper boundaries, count JT
  int j_adr = 0;
  int prev_nnz = -1;
  const int* prev_col = NULL;
  for (int r=0; r < nefc; ) {
    int k = iefc2efc[r];
    int nnz = d->efc_J_rownnz[k];

    // reuse maximal contiguous prefix of global J supernode present in this island
    int s = d->efc_J_rowsuper[k];
    int ns = 1;
    if (s > 0) {
      if (r + s < nefc && iefc2efc[r+s] == k + s) {
        ns = s + 1;
      } else {
        while (ns <= s && r + ns < nefc && iefc2efc[r+ns] == k + ns) {
          ns++;
        }
      }
    }

    for (int t=0; t < ns; t++) {
      J_rownnz[r+t] = nnz;
      J_rowadr[r+t] = j_adr + t*nnz;
      J_rowsuper[r+t] = 1;
    }

    int* restrict dst_col = J_colind + j_adr;
    if (nnz > 0) {
      int src_adr0 = d->efc_J_rowadr[k];
      const int* restrict src_col = d->efc_J_colind + src_adr0;

      // remap colind once for the supernode
      if (contiguous_dof) {
        for (int j=0; j < nnz; j++) {
          dst_col[j] = src_col[j] - dof0;
        }
      } else {
        for (int j=0; j < nnz; j++) {
          dst_col[j] = dof2idof[src_col[j]] - idofadr;
        }
      }

      // count JT_rownnz and mark non-supernode boundaries in JT
      int c_prev = dst_col[0];
      JT_rownnz[c_prev] += ns;
      if (c_prev > 0) {
        JT_rowsuper[c_prev-1] = 0;
      }
      for (int j=1; j < nnz; j++) {
        int c = dst_col[j];
        JT_rownnz[c] += ns;
        if (c != c_prev + 1) {
          JT_rowsuper[c-1] = 0;
        }
        c_prev = c;
      }

      // replicate remapped column indices across remaining rows in the supernode
      for (int t=1; t < ns; t++) {
        mju_copyInt(dst_col + t*nnz, dst_col, nnz);
      }

      // copy J values (bulk copy when contiguous in d->efc_J)
      if (ns == 1 || d->efc_J_rowadr[k+ns-1] == src_adr0 + (ns-1)*nnz) {
        mju_copy(J + j_adr, d->efc_J + src_adr0, ns*nnz);
      } else {
        for (int t=0; t < ns; t++) {
          mju_copy(J + j_adr + t*nnz, d->efc_J + d->efc_J_rowadr[k+t], nnz);
        }
      }
    }

    // check supernode boundary with previous run
    if (r > 0) {
      J_rowsuper[r-1] = (nnz == prev_nnz && (nnz == 0 || mju_compare(prev_col, dst_col, nnz)));
    }
    prev_nnz = nnz;
    prev_col = dst_col;
    j_adr += ns * nnz;
    r += ns;
  }

  // finalize J_rowsuper
  J_rowsuper[nefc-1] = 0;
  for (int i=nefc-2; i >= 0; i--) {
    if (J_rowsuper[i]) {
      J_rowsuper[i] += J_rowsuper[i+1];
    }
  }

  // finalize JT_rowsuper and compute JT_rowadr
  for (int i=0; i < nv-1; i++) {
    JT_rowsuper[i] &= (JT_rownnz[i] == JT_rownnz[i+1]);
  }
  for (int i=nv-2; i >= 0; i--) {
    if (JT_rowsuper[i]) {
      JT_rowsuper[i] += JT_rowsuper[i+1];
    }
  }
  JT_rowadr[0] = 0;
  for (int i=1; i < nv; i++) {
    JT_rowadr[i] = JT_rowadr[i-1] + JT_rownnz[i-1];
  }

  // pass 2: fill JT_colind and JT using precomputed JT_rowadr and finalized J_rowsuper
  mju_transposeSparse(ctx->JT, ctx->J, nefc, nv,
                      NULL, ctx->JT_rowadr, ctx->JT_colind, NULL,
                      ctx->J_rownnz, ctx->J_rowadr, ctx->J_colind, ctx->J_rowsuper);
}


// allocate fixed-size arrays in mjPrimalContext
//  mj_{mark/free}Stack in calling function!
static void PrimalAllocate(const mjModel* m, mjData* d, mjPrimalContext* ctx, int flg_Newton) {
  // local sizes and flags
  int nv = ctx->nv;
  int nefc = ctx->nefc;
  int is_sparse = ctx->is_sparse;
  int is_elliptic = ctx->is_elliptic;
  int nJ = is_sparse ? d->nJ : 0;
  int copy_island = (ctx->island >= 0 && !ctx->M);

  // pressure workspace sizes (CG only)
  size_t pressure_nvert_total = 0;
  int pressure_nvert_max = 0;
  for (int g = 0; g < ctx->npressure; g++) {
    int nvg = ctx->pressure_grids[g].nvert;
    pressure_nvert_total += (size_t)nvg;
    if (nvg > pressure_nvert_max) {
      pressure_nvert_max = nvg;
    }
  }

  // compute island matrix sizes if needed
  int nC = 0;
  if (copy_island) {
    // count nC: number of nonzeros in M block of island (always sparse)
    int island = ctx->island;
    int idofadr = d->island_idofadr[island];
    for (int i = 0; i < nv; i++) {
      int dof = d->map_idof2dof[idofadr+i];
      nC += m->M_rownnz[dof];
    }

    // count nJ: number of nonzeros in J block of island (sparse or dense)
    if (is_sparse) {
      nJ = 0;
      int iefcadr = d->island_iefcadr[island];
      for (int i = 0; i < nefc; i++) {
        int efc = d->map_iefc2efc[iefcadr+i];
        nJ += d->efc_J_rownnz[efc];
      }
    } else {
      nJ = nefc * nv;
    }
    ctx->nJ = nJ;
  }

  // discrete metric: size the lower-triangle view S_* (filled by mj_effLower)
  int nScap = 0;
  if (d->efm_active && flg_Newton) {
    nScap = mj_effLowerCap(m, d, ctx->island, /*flg_addM=*/0,
                           &ctx->S_nr1, &ctx->S_nR, &ctx->S_conK);
  }

  // carve the mjtNum and int blocks: pass 0 totals the sizes, pass 1 hands out the
  // pointers, so a new array cannot be carved without also being counted
  size_t nNum = 0, nInt = 0;
  mjtNum* numblock = NULL;
  int* intblock = NULL;
  mjtNum* qfrc_eff = NULL;
  mjtNum* pressure_Jaref_block = NULL;
  mjtNum* pressure_Jp_block = NULL;

#define CARVE_NUM(lval, count) \
  do {                         \
    if (pass) {                \
      (lval) = numblock;       \
      numblock += (count);     \
    } else                     \
      nNum += (count);         \
  } while (0)

#define CARVE_INT(lval, count) \
  do {                         \
    if (pass) {                \
      (lval) = intblock;       \
      intblock += (count);     \
    } else                     \
      nInt += (count);         \
  } while (0)

  // CG: per-dof folded diagonal, for mj_effPrecFold
  int nep = !flg_Newton ? mj_effFoldDiagSize(m, d, ctx->island) : 0;

  for (int pass = 0; pass < 2; pass++) {
    if (pass) {
      // keep the folded diagonal only if the stack holds it with the other arrays and the
      // deepest frame the solve takes on top: the preconditioner or the metric product
      if (nep) {
        size_t scratch = mjMAX(mj_effPrecScratch(m, d), mj_effMulAddScratch(m, d));
        size_t need = mj_stackBytes(sizeof(mjtNum)*nNum, _Alignof(mjtNum)) +
                      mj_stackBytes(sizeof(int)*nInt, _Alignof(int)) + scratch;
        // on tight arenas, drop the optional rigid-tree block tail before giving up on epL
        if (need > mj_stackBytesAvailable(d) && nep > nv + 1) {
          nNum -= nep - (nv + 1);
          nep = nv + 1;
          need = mj_stackBytes(sizeof(mjtNum)*nNum, _Alignof(mjtNum)) +
                 mj_stackBytes(sizeof(int)*nInt, _Alignof(int)) + scratch;
        }
        if (need > mj_stackBytesAvailable(d)) {
          nNum -= nep;
          nep = 0;
          mj_warning(d, mjWARN_CNSTRFULL, d->narena);
        }
      }
      numblock = mjSTACKALLOC(d, nNum, mjtNum);
      intblock = mjSTACKALLOC(d, nInt, int);
    }

    // island matrices
    if (copy_island) {
      // inertia
      CARVE_INT(ctx->M_rownnz,  nv);
      CARVE_INT(ctx->M_rowadr,  nv);
      CARVE_INT(ctx->M_colind,  nC);
      CARVE_NUM(ctx->M,         nC);
      CARVE_NUM(ctx->qLD,       nC);
      CARVE_NUM(ctx->qLDiagInv, nv);

      // Jacobians
      CARVE_NUM(ctx->J, nJ);
      if (is_sparse) {
        CARVE_INT(ctx->J_rownnz,   nefc);
        CARVE_INT(ctx->J_rowadr,   nefc);
        CARVE_INT(ctx->J_rowsuper, nefc);
        CARVE_INT(ctx->J_colind,   nJ);
      }
    }

    // common arrays
    CARVE_NUM(ctx->Jaref,  nefc);
    CARVE_NUM(ctx->Jv,     nefc);
    CARVE_NUM(ctx->Ma,     nv);
    CARVE_NUM(ctx->Mv,     nv);
    CARVE_NUM(ctx->grad,   nv);
    CARVE_NUM(ctx->Mgrad,  nv);
    CARVE_NUM(ctx->search, nv);
    if (is_elliptic || ctx->has_capstan) {
      CARVE_NUM(ctx->quad, 3*nefc);
    }
    if (is_sparse) {
      CARVE_NUM(ctx->JT, nJ);
    }

    // solver-specific arrays
    if (flg_Newton) {
      int has_cone = is_elliptic || ctx->has_capstan;
      CARVE_NUM(ctx->D,       nefc);
      CARVE_NUM(ctx->cholupd, nv);
      if (has_cone) {
        int max_cone_rows = mjMAX(is_elliptic ? 5 : 0, ctx->max_cap_bends);
        CARVE_NUM(ctx->LTJ, (size_t)max_cone_rows*nv);
      }
      if (is_sparse) {
        _Static_assert(sizeof(mjtNum) >= sizeof(int), "cholscratch must hold nv ints");
        CARVE_NUM(ctx->cholscratch, nv);
      } else {
        ctx->nL = nv*nv;
        CARVE_NUM(ctx->L, ctx->nL);
        if (has_cone) {
          ctx->nH = nv*nv;
          CARVE_NUM(ctx->H, ctx->nH);
          CARVE_NUM(ctx->Lcone, ctx->nL);
          CARVE_INT(ctx->dense_cols, nv);
        }
      }
    } else {
      CARVE_NUM(ctx->gradold,  nv);
      CARVE_NUM(ctx->Mgradold, nv);
#ifdef mjCG_PRP
      CARVE_NUM(ctx->Mgraddif, nv);
#endif
    }

    // constraint state and Jacobian transpose (sparse)
    CARVE_INT(ctx->oldstate, nefc);
    if (is_sparse) {
      CARVE_INT(ctx->JT_rownnz,   nv);
      CARVE_INT(ctx->JT_rowadr,   nv);
      CARVE_INT(ctx->JT_rowsuper, nv);
      CARVE_INT(ctx->JT_colind,   nJ);
    }

    // Newton sparse Hessian and factor sparsity
    if (flg_Newton && is_sparse) {
      CARVE_INT(ctx->H_rowadr,  nv);
      CARVE_INT(ctx->H_rownnz,  nv);
      CARVE_INT(ctx->HT_rownnz, nv);
      CARVE_INT(ctx->HT_rowadr, nv);
      CARVE_INT(ctx->L_rownnz,  nv);
      CARVE_INT(ctx->L_rowadr,  nv);
      CARVE_INT(ctx->LT_rownnz, nv);
      CARVE_INT(ctx->LT_rowadr, nv);
    }

    // discrete metric arrays
    if (d->efm_active) {
      if (flg_Newton) {
        CARVE_INT(ctx->S_rownnz, nv);
        CARVE_INT(ctx->S_rowadr, nv);
        CARVE_INT(ctx->S_colind, nScap);
        CARVE_NUM(ctx->S_val,    nScap);
      }
      CARVE_NUM(qfrc_eff, nv);
      ctx->epL = NULL;
      ctx->nep = 0;
      if (nep) {
        CARVE_NUM(ctx->epL, nep);
        ctx->nep = nep;
      }
    }

    // matrix-free pressure workspace (CG only)
    if (ctx->npressure) {
      CARVE_NUM(pressure_Jaref_block, pressure_nvert_total);
      CARVE_NUM(pressure_Jp_block, pressure_nvert_total);
      CARVE_NUM(ctx->pressure_force, pressure_nvert_max);
      CARVE_NUM(ctx->pressure_x3, (size_t)3 * pressure_nvert_max);
    }
  }

#undef CARVE_NUM
#undef CARVE_INT

  // wire per-grid pressure pointers
  if (ctx->npressure) {
    ctx->fm = m;
    ctx->fd = d;
    ctx->pressure_Jaref = mjSTACKALLOC(d, ctx->npressure, mjtNum*);
    ctx->pressure_Jp = mjSTACKALLOC(d, ctx->npressure, mjtNum*);
    size_t off = 0;
    for (int g = 0; g < ctx->npressure; g++) {
      ctx->pressure_Jaref[g] = pressure_Jaref_block + off;
      ctx->pressure_Jp[g] = pressure_Jp_block + off;
      off += (size_t)ctx->pressure_grids[g].nvert;
    }
  }

  // populate island matrices if needed
  if (copy_island) {
    int island = ctx->island;
    int idofadr = d->island_idofadr[island];
    int iefcadr = d->island_iefcadr[island];

    // under the discrete metric, gather the qH backbone factor of M + diag in place of
    // qLD: both are block-diagonal by tree, so the island block of the global factor is
    // the factor of the island block
    int use_qH = mj_effUseQH(d);
    const mjtNum* gLD = use_qH ? d->qH : d->qLD;
    const mjtNum* gLDiagInv = use_qH ? d->qHDiagInv : d->qLDiagInv;
    primalExtractIslandM(m, d, ctx, gLD, gLDiagInv);

    if (!is_sparse) {
      mju_block(ctx->J, d->efc_J, m->nv, nv, nefc,
                d->map_iefc2efc + iefcadr, d->map_idof2dof + idofadr);
    } else if (nefc) {
      primalExtractIslandJAndTranspose(d, ctx);
    } else {
      // no constraints: valid empty transpose structures
      mju_zeroInt(ctx->JT_rownnz, nv);
      mju_zeroInt(ctx->JT_rowadr, nv);
      mju_zeroInt(ctx->JT_rowsuper, nv);
    }
  }

  // sparse without island copy: compute Jacobian transpose using J supernodes
  else if (is_sparse) {
    if (nefc) {
      int offset = ctx->J_rowadr[0];
      mju_transposeSparse(ctx->JT, ctx->J + offset, nefc, nv,
                          ctx->JT_rownnz, ctx->JT_rowadr, ctx->JT_colind, ctx->JT_rowsuper,
                          ctx->J_rownnz, ctx->J_rowadr, ctx->J_colind + offset, ctx->J_rowsuper);
    } else {
      // no constraints (reachable via the flex CG dispatch): valid empty transpose structures
      mju_zeroInt(ctx->JT_rownnz, nv);
      mju_zeroInt(ctx->JT_rowadr, nv);
      mju_zeroInt(ctx->JT_rowsuper, nv);
    }
  }

  // implicit effective metric (built in mj_fwdPosition): route Ma/Mv/Mgrad through the
  // metric operators and shift the smooth force, so the stock objective/gradient/linesearch
  // formulas operate in the Mtilde = M + h*D + h^2*K metric; Newton additionally merges the
  // metric matrix into its Hessian (MakeHessian/FactorizeHessian). Island contexts see the
  // island-local view: gathered shift, island-mapped products, and the backbone factor of
  // M + diag gathered in place of qLD; flex never reaches the island path (monolithic solve
  // is forced for flex with metric terms)
  if (d->efm_active) {
    ctx->flg_metric = 1;
    ctx->fm = m;
    ctx->fd = d;
    if (ctx->island < 0) {
      mju_add(qfrc_eff, ctx->qfrc_smooth, d->efm_c, nv);
      if (d->efm_ca) {
        mju_addTo(qfrc_eff, d->efm_ca, nv);
      }
    } else {
      const int* idof2dof = d->map_idof2dof + d->island_idofadr[ctx->island];
      for (int k=0; k < nv; k++) {
        qfrc_eff[k] = ctx->qfrc_smooth[k] + d->efm_c[idof2dof[k]] +
                      (d->efm_ca ? d->efm_ca[idof2dof[k]] : 0);
      }
    }
    ctx->qfrc_smooth = qfrc_eff;
  }
}


// update constraints with capstan friction, outlined to keep caller call frame compact
static mjNOINLINE void primalUpdateConstraintCapstan(mjPrimalContext* ctx) {
  mj_constraintUpdateCapstan(ctx->ne, ctx->nf, ctx->nefc, ctx->efc_D, ctx->efc_R,
                             ctx->efc_frictionloss, ctx->Jaref, ctx->efc_type, ctx->efc_id,
                             ctx->is_elliptic ? ctx->contact : NULL,
                             ctx->cap_tendonid, ctx->cap_beta, ctx->cap_weight,
                             ctx->ten_tref, ctx->efc_state, ctx->efc_force, &(ctx->cost));
}


// update efc_force, qfrc_constraint, cost-related
static void PrimalUpdateConstraint(mjPrimalContext* ctx) {
  int nefc = ctx->nefc, nv = ctx->nv;

  // update efc constraints and compute qfrc_constraint (dense or sparse)
  if (nefc) {
    if (ctx->has_capstan) {
      primalUpdateConstraintCapstan(ctx);
    } else {
      mj_constraintUpdate_impl(ctx->ne, ctx->nf, ctx->nefc, ctx->efc_D, ctx->efc_R,
                               ctx->efc_frictionloss, ctx->Jaref, ctx->efc_type, ctx->efc_id,
                               ctx->is_elliptic ? ctx->contact : NULL,
                               ctx->efc_state, ctx->efc_force,
                               &(ctx->cost));
    }
    if (!ctx->is_sparse) {
      mju_mulMatTVec(ctx->qfrc_constraint, ctx->J, ctx->efc_force, nefc, nv);
    } else {
      mju_mulMatVecSparse(ctx->qfrc_constraint, ctx->JT, ctx->efc_force, nv,
                          ctx->JT_rownnz, ctx->JT_rowadr, ctx->JT_colind, ctx->JT_rowsuper);
    }
  } else {
    ctx->cost = 0;
    mju_zero(ctx->qfrc_constraint, nv);
  }

  // count active and cone
  ctx->nactive = 0;
  ctx->ncone = 0;
  if (!ctx->is_elliptic && !ctx->has_capstan) {
    for (int i=0; i < nefc; i++) {
      ctx->nactive += (ctx->efc_state[i] != mjCNSTRSTATE_SATISFIED);
    }
  } else {
    for (int i=0; i < nefc; i++) {
      ctx->nactive += (ctx->efc_state[i] != mjCNSTRSTATE_SATISFIED);
      ctx->ncone += (ctx->efc_state[i] == mjCNSTRSTATE_CONE);
    }
  }

  // matrix-free pressure cost and constraint force (J_p^T f_p)
  if (ctx->npressure) {
    primalUpdatePressure(ctx);
  }

  // add Gauss cost, set in quadratic[0]
  mjtNum Gauss = 0;
  if (ctx->qacc_smooth) {
    for (int i=0; i < nv; i++) {
      Gauss += (ctx->Ma[i] - ctx->qfrc_smooth[i]) * (ctx->qacc[i] - ctx->qacc_smooth[i])/2;
    }
  }

  ctx->quadGauss[0] = Gauss;
  ctx->cost += Gauss;
}


// update grad = M*qacc - qfrc_smooth - qfrc_constraint
static void PrimalUpdateGrad(mjPrimalContext* ctx) {
  int nv = ctx->nv;
  mjtNum* restrict grad = ctx->grad;
  const mjtNum* restrict Ma = ctx->Ma;
  const mjtNum* restrict smooth = ctx->qfrc_smooth;
  const mjtNum* restrict constraint = ctx->qfrc_constraint;
  int i = 0;
  for (; i+4 <= nv; i += 4) {
    v4_store(grad+i, v4_sub(v4_sub(v4_load(Ma+i), v4_load(smooth+i)), v4_load(constraint+i)));
  }

  // scalar tail
  for (; i < nv; i++) {
    grad[i] = Ma[i] - smooth[i] - constraint[i];
  }
}


// update Mgrad;  Newton: Mgrad = H \ grad,  CG: Mgrad = M \ grad
static void PrimalUpdateMgrad(mjPrimalContext* ctx, int flg_Newton) {
  int nv = ctx->nv;

  // Newton: Mgrad = H \ grad
  if (flg_Newton) {
    const mjtNum* L = ctx->ncone ? ctx->Lcone : ctx->L;
    if (ctx->is_sparse) {
      if (ctx->perm) {
        mjtNum* buf = ctx->cholscratch;
        for (int i=0; i < nv; i++) {
          buf[ctx->perm[i]] = ctx->grad[i];
        }
        mju_cholSolveSparse(buf, L, buf, nv, ctx->L_rownnz, ctx->L_rowadr, ctx->L_colind);
        for (int i=0; i < nv; i++) {
          ctx->Mgrad[i] = buf[ctx->perm[i]];
        }
      } else {
        mju_cholSolveSparse(ctx->Mgrad, L, ctx->grad, nv,
                            ctx->L_rownnz, ctx->L_rowadr, ctx->L_colind);
      }
    } else {
      mju_cholSolve(ctx->Mgrad, L, ctx->grad, nv);
    }
  }

  // CG monolithic: Mgrad = Mtilde \ grad (approximate metric preconditioner)
  else if (ctx->flg_metric && ctx->island < 0) {
    if (ctx->epL) {
      mj_effPrecBlocks(ctx->fm, ctx->fd, ctx->Mgrad, ctx->grad, ctx->epL);
    } else {
      mj_effPrec(ctx->fm, ctx->fd, ctx->Mgrad, ctx->grad);
    }
  }

  // CG island with metric: island-local metric preconditioner
  else if (ctx->flg_metric) {
    mj_effPrecIsland(ctx->fm, ctx->fd, ctx->Mgrad, ctx->grad, ctx->island, ctx->epL,
                     ctx->qLD, ctx->qLDiagInv, ctx->M_rownnz, ctx->M_rowadr, ctx->M_colind);
  }

  // CG without metric: Mgrad = M \ grad
  else {
    mju_copy(ctx->Mgrad, ctx->grad, nv);
    mj_solveLD(ctx->Mgrad, ctx->qLD, ctx->qLDiagInv, nv, 1,
               ctx->M_rownnz, ctx->M_rowadr, ctx->M_colind, NULL);
  }
}


// update grad, Mgrad
static void PrimalUpdateGradient(mjPrimalContext* ctx, int flg_Newton) {
  PrimalUpdateGrad(ctx);
  PrimalUpdateMgrad(ctx, flg_Newton);
}


// SoA layout in ctx->quad + 3*i for 4 contiguous dim=3/4/6 elliptic contacts
//  (dim=3 uses 36/36, dim=4 uses 40/48, dim=6 uses 48/72 mjtNums)
enum {
  CONE4_Q0 = 0,  CONE4_Q1 = 4,  CONE4_Q2 = 8,
  CONE4_U0 = 12, CONE4_T0 = 16, CONE4_DM = 20,
  CONE4_MU = 24, CONE4_F0 = 28, CONE4_F1 = 32,
  CONE4_F2 = 36, CONE4_F3 = 40, CONE4_F4 = 44
};


// load and deinterleave 4 contiguous 4-row contacts into 4 vectors
static inline void load4x4(mjtNum4 dst[4], const mjtNum* src) {
  dst[0] = v4_load(src+0);
  dst[1] = v4_load(src+4);
  dst[2] = v4_load(src+8);
  dst[3] = v4_load(src+12);
  v4_transpose(&dst[0], &dst[1], &dst[2], &dst[3]);
}


// load and deinterleave 4 contiguous 6-row contacts into 6 vectors
static inline void load4x6(mjtNum4 dst[6], const mjtNum* src) {
  dst[0] = v4_load(src+0);
  dst[1] = v4_load(src+6);
  dst[2] = v4_load(src+12);
  dst[3] = v4_load(src+18);
  v4_transpose(&dst[0], &dst[1], &dst[2], &dst[3]);
  dst[4] = v4_set(src[4], src[10], src[16], src[22]);
  dst[5] = v4_set(src[5], src[11], src[17], src[23]);
}


// compute and store shared cone4 header fields (Q0..Q2, U0, T0, Dm, mu)
static inline void storeCone4Header(mjtNum* w, mjtNum4 vq0, mjtNum4 vq1, mjtNum4 vq2,
                                    mjtNum4 J0, mjtNum4 D0, mjtNum4 vUU, mjtNum4 vmu) {
  mjtNum4 vhalf = v4_splat(0.5);
  mjtNum4 vone  = v4_splat(1);
  mjtNum4 vU0   = v4_mul(J0, vmu);
  mjtNum4 vT0   = v4_sqrt(vUU);
  mjtNum4 mu2   = v4_mul(vmu, vmu);
  mjtNum4 vDm   = v4_div(D0, v4_mul(mu2, v4_add(vone, mu2)));
  v4_store(w+CONE4_Q0, v4_mul(vhalf, vq0));
  v4_store(w+CONE4_Q1, vq1);
  v4_store(w+CONE4_Q2, v4_mul(vhalf, vq2));
  v4_store(w+CONE4_U0, vU0);
  v4_store(w+CONE4_T0, vT0);
  v4_store(w+CONE4_DM, vDm);
  v4_store(w+CONE4_MU, vmu);
}


// 4-wide batched preparation for contiguous dim=3 elliptic contacts [start, end)
static void PrimalPrepareElliptic3(mjPrimalContext* ctx, int start, int end) {
  for (int i = start; i < end; i += 12) {
    mjtNum4 J0, J1, J2, K0, K1, K2, D0, D1, D2;
    v4_load4x3(ctx->Jaref+i, &J0, &J1, &J2);
    v4_load4x3(ctx->Jv+i, &K0, &K1, &K2);
    v4_load4x3(ctx->efc_D+i, &D0, &D1, &D2);

    const mjContact* c0 = ctx->contact + ctx->efc_id[i+0];
    const mjContact* c1 = ctx->contact + ctx->efc_id[i+3];
    const mjContact* c2 = ctx->contact + ctx->efc_id[i+6];
    const mjContact* c3 = ctx->contact + ctx->efc_id[i+9];

    mjtNum4 vmu = v4_set(c0->mu, c1->mu, c2->mu, c3->mu);
    mjtNum4 vf0 = v4_set(c0->friction[0], c1->friction[0], c2->friction[0], c3->friction[0]);
    mjtNum4 vf1 = v4_set(c0->friction[1], c1->friction[1], c2->friction[1], c3->friction[1]);

    // bottom-zone quadratic coefficients (q0, q1, q2)
    mjtNum4 DJ0 = v4_mul(D0, J0);
    mjtNum4 DJ1 = v4_mul(D1, J1);
    mjtNum4 DJ2 = v4_mul(D2, J2);
    mjtNum4 vq0 = v4_add(v4_add(v4_mul(J0, DJ0), v4_mul(J1, DJ1)), v4_mul(J2, DJ2));
    mjtNum4 vq1 = v4_add(v4_add(v4_mul(K0, DJ0), v4_mul(K1, DJ1)), v4_mul(K2, DJ2));
    mjtNum4 vq2 = v4_add(v4_add(v4_mul(v4_mul(K0, D0), K0), v4_mul(v4_mul(K1, D1), K1)),
                         v4_mul(v4_mul(K2, D2), K2));

    // cone quantities at alpha=0 (normal U0, tangential norm T0, middle-zone metric Dm)
    mjtNum4 vU1 = v4_mul(J1, vf0);
    mjtNum4 vU2 = v4_mul(J2, vf1);
    mjtNum4 vUU = v4_add(v4_mul(vU1, vU1), v4_mul(vU2, vU2));

    mjtNum* w = ctx->quad + 3*i;
    storeCone4Header(w, vq0, vq1, vq2, J0, D0, vUU, vmu);
    v4_store(w+CONE4_F0, vf0);
    v4_store(w+CONE4_F1, vf1);
  }
}


// compute bottom-zone quadratic and tangential norm for 4 contiguous dim-row contacts, store header
static mjALWAYS_INLINE void prepareConeQuad4(mjtNum* w, const mjtNum4* J, const mjtNum4* K,
                                             const mjtNum4* D, const mjtNum4* vf,
                                             mjtNum4 vmu, int dim) {
  // scalar equivalent: q0 = sum(J*D*J), q1 = sum(K*D*J), q2 = sum(K*D*K), UU = sum((J*f)^2)
  mjtNum4 DJ0 = v4_mul(D[0], J[0]);
  mjtNum4 vq0 = v4_mul(J[0], DJ0);
  mjtNum4 vq1 = v4_mul(K[0], DJ0);
  mjtNum4 vq2 = v4_mul(v4_mul(K[0], D[0]), K[0]);
  mjtNum4 vUU = v4_splat(0);
  for (int j=1; j < dim; j++) {
    mjtNum4 DJj = v4_mul(D[j], J[j]);
    vq0 = v4_add(vq0, v4_mul(J[j], DJj));
    vq1 = v4_add(vq1, v4_mul(K[j], DJj));
    vq2 = v4_add(vq2, v4_mul(v4_mul(K[j], D[j]), K[j]));
    mjtNum4 vUj = v4_mul(J[j], vf[j-1]);
    vUU = v4_add(vUU, v4_mul(vUj, vUj));
  }
  storeCone4Header(w, vq0, vq1, vq2, J[0], D[0], vUU, vmu);
  for (int j=0; j < dim-1; j++) {
    v4_store(w + CONE4_F0 + 4*j, vf[j]);
  }
}


// 4-wide batched preparation for contiguous dim=4 elliptic contacts [start, end)
//  outlined to keep PrimalPrepare's stack frame small when dim=4 contacts are absent
static mjNOINLINE void PrimalPrepareElliptic4(mjPrimalContext* ctx, int start, int end) {
  for (int i = start; i < end; i += 16) {
    mjtNum4 J[4], K[4], D[4];
    load4x4(J, ctx->Jaref+i);
    load4x4(K, ctx->Jv+i);
    load4x4(D, ctx->efc_D+i);

    const mjContact* c0 = ctx->contact + ctx->efc_id[i+0];
    const mjContact* c1 = ctx->contact + ctx->efc_id[i+4];
    const mjContact* c2 = ctx->contact + ctx->efc_id[i+8];
    const mjContact* c3 = ctx->contact + ctx->efc_id[i+12];

    mjtNum4 vmu = v4_set(c0->mu, c1->mu, c2->mu, c3->mu);
    mjtNum4 vf[4] = {v4_load3(c0->friction), v4_load3(c1->friction),
                     v4_load3(c2->friction), v4_load3(c3->friction)};
    v4_transpose(&vf[0], &vf[1], &vf[2], &vf[3]);
    prepareConeQuad4(ctx->quad + 3*i, J, K, D, vf, vmu, 4);
  }
}


// 4-wide batched preparation for contiguous dim=6 elliptic contacts [start, end)
//  outlined to keep PrimalPrepare's stack frame small when dim=6 contacts are absent
static mjNOINLINE void PrimalPrepareElliptic6(mjPrimalContext* ctx, int start, int end) {
  for (int i = start; i < end; i += 24) {
    mjtNum4 J[6], K[6], D[6];
    load4x6(J, ctx->Jaref+i);
    load4x6(K, ctx->Jv+i);
    load4x6(D, ctx->efc_D+i);

    const mjContact* c0 = ctx->contact + ctx->efc_id[i+0];
    const mjContact* c1 = ctx->contact + ctx->efc_id[i+6];
    const mjContact* c2 = ctx->contact + ctx->efc_id[i+12];
    const mjContact* c3 = ctx->contact + ctx->efc_id[i+18];

    mjtNum4 vmu = v4_set(c0->mu, c1->mu, c2->mu, c3->mu);
    mjtNum4 vf[5];
    vf[0] = v4_load(c0->friction);
    vf[1] = v4_load(c1->friction);
    vf[2] = v4_load(c2->friction);
    vf[3] = v4_load(c3->friction);
    v4_transpose(&vf[0], &vf[1], &vf[2], &vf[3]);
    vf[4] = v4_set(c0->friction[4], c1->friction[4], c2->friction[4], c3->friction[4]);
    prepareConeQuad4(ctx->quad + 3*i, J, K, D, vf, vmu, 6);
  }
}


// scalar preparation for non-batched elliptic contacts in [start, end)
static void PrimalPrepareEllipticScalar(mjPrimalContext* ctx, int start, int end) {
  for (int i = start; i < end; i++) {
    if (ctx->efc_type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
      continue;
    }

    // pointers to numeric data
    const mjtNum* Jv = ctx->Jv + i;
    const mjtNum* Jaref = ctx->Jaref + i;
    const mjtNum* D = ctx->efc_D + i;
    mjtNum* quad = ctx->quad + 3*i;

    // init with normal row quadratic
    mjtNum DJ0 = D[0]*Jaref[0];
    quad[0] = Jaref[0]*DJ0;
    quad[1] = Jv[0]*DJ0;
    quad[2] = Jv[0]*D[0]*Jv[0];

    // extract contact info
    const mjContact* con = ctx->contact + ctx->efc_id[i];
    int dim = con->dim;
    mjtNum UU = 0, mu = con->mu;
    const mjtNum* friction = con->friction;

    // complete vector quadratic (for bottom zone) and tangential norm at alpha=0
    for (int j=1; j < dim; j++) {
      mjtNum DJj = D[j]*Jaref[j];
      quad[0] += Jaref[j]*DJj;
      quad[1] += Jv[j]*DJj;
      quad[2] += Jv[j]*D[j]*Jv[j];
      mjtNum Uj = Jaref[j]*friction[j-1];
      UU += Uj*Uj;
    }

    // store cone quantities in quad[3-6], using the fact that dim>=3
    quad[3] = Jaref[0]*mu;
    quad[4] = Jv[0]*mu;
    quad[5] = mju_sqrt(UU);
    quad[6] = D[0] / ((mu*mu) * (1 + (mu*mu)));

    // apply scaling and advance to next constraint
    quad[0] /= 2;
    quad[2] /= 2;
    i += (dim-1);
  }
}


// cache per-capstan block quantities at alpha=0 for exact linesearch cost increments
static mjNOINLINE void PrimalPrepareCapstan(mjPrimalContext* ctx) {
  int ne = ctx->ne, nf = ctx->nf;
  for (int i=ne; i < ne + nf; i++) {
    if (ctx->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN) {
      int M = capstanBlockLen(ctx, i);
      mjtNum Tref = mj_capstanTref(ctx->cap_tendonid, ctx->ten_tref, ctx->efc_id[i]);
      mjtNum f0[mjMAXCAPBEND] = {0}, Hv[mjMAXCAPBEND] = {0};
      int sig0 = -1;
      if (Tref > 0) {
        mjtNum beta_b[mjMAXCAPBEND], weight_b[mjMAXCAPBEND];
        capstanGather(beta_b, weight_b, ctx, i, M);
        mj_capstanSolveBlockDir(f0, Hv, &sig0, M, beta_b, weight_b, Tref,
                                ctx->Jaref + i, ctx->efc_R + i, ctx->Jv + i);
      }
      ctx->quad[3*i] = (mjtNum)sig0;
      for (int k=0; k < M; k++) {
        ctx->quad[3*(i+k)+1] = f0[k];
        ctx->quad[3*(i+k)+2] = Hv[k];
      }
      i += M - 1;
    }
  }
}


// prepare quadratic polynomials and contact cone quantities
static void PrimalPrepare(mjPrimalContext* ctx) {
  int nv = ctx->nv, ne = ctx->ne;
  const mjtNum* v = ctx->search;

  // Gauss: alpha^2*0.5*v'*M*v + alpha*v'*(Ma-qfrc_smooth) + 0.5*(a-qacc_smooth)'*(Ma-qfrc_smooth)
  //  quadGauss[0] already computed in PrimalUpdateConstraint
  mjtNum qg1 = mju_dot(v, ctx->Ma, nv) - mju_dot(ctx->qfrc_smooth, v, nv);
  mjtNum qg2 = mju_dot(v, ctx->Mv, nv)/2;

  // fold alpha-invariant equality rows directly into quadGauss[1..2] once per linesearch
  if (ne > 0) {
    mjtNum4 vhalf = v4_splat(0.5);
    mjtNum4 eq1_v = v4_splat(0), eq2_v = v4_splat(0);
    int i = 0;
    for (; i + 4 <= ne; i += 4) {
      mjtNum4 vj0 = v4_load(ctx->Jaref + i);
      mjtNum4 vjv = v4_load(ctx->Jv + i);
      mjtNum4 vd  = v4_load(ctx->efc_D + i);
      eq1_v = v4_add(eq1_v, v4_mul(vjv, v4_mul(vd, vj0)));
      eq2_v = v4_add(eq2_v, v4_mul(vhalf, v4_mul(v4_mul(vjv, vd), vjv)));
    }
    qg1 += v4_sum(eq1_v);
    qg2 += v4_sum(eq2_v);
    for (; i < ne; i++) {
      mjtNum Jv = ctx->Jv[i];
      mjtNum D = ctx->efc_D[i];
      qg1 += Jv*(D*ctx->Jaref[i]);
      qg2 += (Jv*D*Jv)/2;
    }
  }
  ctx->quadGauss[1] = qg1;
  ctx->quadGauss[2] = qg2;

  // cache per capstan block at alpha=0: packed active set in quad[3*i], force f0 in
  //  quad[3*(i+k)+1], and the face direction H0*Jv in quad[3*(i+k)+2], for exact cost increments
  if (ctx->has_capstan) {
    PrimalPrepareCapstan(ctx);
  }

  // fast path: no elliptic cones (unilateral rows are evaluated directly from Jaref, Jv, efc_D)
  if (!ctx->is_elliptic) {
    return;
  }

  // process pre-scanned 4-wide batched and scalar runs
  for (int r=0; r < ctx->ncone_runs; r++) {
    const mjConeRun* run = ctx->cone_runs + r;
    if (run->dim == 3) {
      PrimalPrepareElliptic3(ctx, run->start, run->end);
    } else if (run->dim == 4) {
      PrimalPrepareElliptic4(ctx, run->start, run->end);
    } else if (run->dim == 6) {
      PrimalPrepareElliptic6(ctx, run->start, run->end);
    } else {
      PrimalPrepareEllipticScalar(ctx, run->start, run->end);
    }
  }
}


// cost increment s(alpha) - s(0) of the capstan block at row i with force f_a at alpha, from the
//  values cached at alpha=0 by PrimalPrepare; when both alpha=0 and alpha settle on the same
//  active set, the convex normal cone ensures s is quadratic in alpha along [0, alpha] and the
//  increment is formed without differencing costs or tolerance heuristics
static mjtNum capstanCostDif(const mjPrimalContext* ctx, int i, int M, mjtNum alpha,
                             const mjtNum* f_a, int sig_a) {
  const mjtNum* v = ctx->Jv + i;
  if (sig_a >= 0 && ctx->quad[3*i] == (mjtNum)sig_a) {
    mjtNum slope = 0, curv = 0;
    for (int k=0; k < M; k++) {
      slope -= v[k]*ctx->quad[3*(i+k)+1];
      curv += v[k]*ctx->quad[3*(i+k)+2];
    }
    return alpha*(slope + alpha*curv/2);
  }

  // face changed: s(alpha) - s(0) = -alpha v.f_a - (x0 + R f0).d - d.R.d/2, d = f_a - f0
  mjtNum dif = 0;
  for (int k=0; k < M; k++) {
    mjtNum f0 = ctx->quad[3*(i+k)+1], R = ctx->efc_R[i+k], d = f_a[k] - f0;
    dif -= alpha*v[k]*f_a[k] + d*(ctx->Jaref[i+k] + R*f0) + R*d*d/2;
  }
  return dif;
}


// linesearch evaluation point
struct _mjPrimalPnt {
  mjtNum alpha;
  mjtNum cost;
  mjtNum deriv[2];
};
typedef struct _mjPrimalPnt mjPrimalPnt;


// Huber cost of a single friction constraint at a given point x
static mjtNum frictionCost(mjtNum x, mjtNum f, mjtNum Rf, mjtNum D) {
  // -bound < x < bound : quadratic
  if (-Rf < x && x < Rf) return D*x*x/2;

  // x < -bound : linear negative
  else if (x <= -Rf) return f*(-Rf/2 - x);

  // bound < x : linear positive
  else return f*(-Rf/2 + x);
}


// Huber cost difference of a single friction constraint: cost(x) - cost(start)
static mjtNum frictionCostDif(mjtNum start, mjtNum x, mjtNum f, mjtNum Rf, mjtNum D) {
  int state_start = (-Rf < start && start < Rf) ? 0 : (start <= -Rf ? -1 : 1);
  int state_x = (-Rf < x && x < Rf) ? 0 : (x <= -Rf ? -1 : 1);

  // both quadratic
  if (state_start == 0 && state_x == 0) {
    return D*(x - start)*(x + start)/2;
  }

  // both linear negative
  if (state_start == -1 && state_x == -1) {
    return f*(start - x);
  }

  // both linear positive
  if (state_start == 1 && state_x == 1) {
    return f*(x - start);
  }

  // otherwise different zones: compute absolute costs and subtract
  return frictionCost(x, f, Rf, D) - frictionCost(start, f, Rf, D);
}


// classify elliptic cone ray coordinates (N, T) into top (1), bottom (2), or middle (3) zone
static inline int ellipticZone(mjtNum N, mjtNum T, mjtNum mu) {
  if (T <= 0) {
    return (N < 0) ? 2 : 1;
  }
  if (N >= mu*T) {
    return 1;  // top zone
  }
  if (mu*N + T <= 0) {
    return 2;  // bottom zone
  }
  return 3;  // middle zone
}


// compute cost difference of an elliptic cone at a given alpha: cost(alpha) - cost(0)
static mjtNum ellipticCostDif(const mjtNum* quad, mjtNum alpha, mjtNum mu,
                              mjtNum N, mjtNum T, mjtNum Tsqr_delta) {
  mjtNum U0 = quad[3], V0 = quad[4], T0 = quad[5], Dm = quad[6];

  // determine zones at alpha=0 and alpha
  int zone0 = ellipticZone(U0, T0, mu);
  int zone_alpha = ellipticZone(N, T, mu);

  // both top zone
  if (zone0 == 1 && zone_alpha == 1) {
    return 0;
  }

  // both bottom zone
  if (zone0 == 2 && zone_alpha == 2) {
    return alpha*alpha*quad[2] + alpha*quad[1];
  }

  // both middle zone: apply rationalized formula to avoid cancellation
  if (zone0 == 3 && zone_alpha == 3) {
    mjtNum T_delta = Tsqr_delta / (T + T0);
    mjtNum r_delta = alpha*V0 - mu*T_delta;
    mjtNum r0 = U0 - mu*T0;
    return Dm*r_delta*(2*r0 + r_delta)/2;
  }

  // CONE -> QUADRATIC (3 -> 2)
  if (zone0 == 3 && zone_alpha == 2) {
    mjtNum dq = alpha*(alpha*quad[2] + quad[1]);
    mjtNum boundary0 = mu*U0 + T0;
    mjtNum gap0 = Dm*boundary0*boundary0/2;
    return dq + gap0;
  }

  // QUADRATIC -> CONE (2 -> 3)
  if (zone0 == 2 && zone_alpha == 3) {
    mjtNum dq = alpha*(alpha*quad[2] + quad[1]);
    mjtNum boundary = mu*N + T;
    mjtNum gap = Dm*boundary*boundary/2;
    return dq - gap;
  }

  // SATISFIED -> QUADRATIC (1 -> 2)
  if (zone0 == 1 && zone_alpha == 2) {
    return alpha*alpha*quad[2] + alpha*quad[1] + quad[0];
  }

  // SATISFIED -> CONE (1 -> 3)
  if (zone0 == 1 && zone_alpha == 3) {
    mjtNum r = N - mu*T;
    return Dm*r*r/2;
  }

  // CONE -> SATISFIED (3 -> 1)
  if (zone0 == 3 && zone_alpha == 1) {
    mjtNum r0 = U0 - mu*T0;
    return -Dm*r0*r0/2;
  }

  // QUADRATIC -> SATISFIED (2 -> 1)
  if (zone0 == 2 && zone_alpha == 1) {
    return -quad[0];
  }

  return 0;
}


// 4-wide Huber cost at point vx given zone masks (m_q: quadratic, m_n: linear negative)
static inline mjtNum4 frictionCost4(mjtNum4 vx, mjtMask4 m_q, mjtMask4 m_n,
                                    mjtNum4 vf, mjtNum4 vhD, mjtNum4 vhRf) {
  mjtNum4 vlin = v4_mul(vf, v4_select(m_n, v4_sub(vhRf, vx), v4_add(vhRf, vx)));
  return v4_select(m_q, v4_mul(v4_mul(vhD, vx), vx), vlin);
}


// branchless 4-wide evaluation for non-capstan friction rows [lo, hi)
//  outlined to keep PrimalEval's stack frame small when nf == 0
static mjNOINLINE void PrimalEvalFriction(const mjPrimalContext* ctx, int lo, int hi,
                                          mjtNum alpha, mjtNum* cost, mjtNum deriv[2]) {
  int n = hi - lo;
  const mjtNum* Jaref_f = ctx->Jaref + lo;
  const mjtNum* Jv_f    = ctx->Jv + lo;
  const mjtNum* floss_f = ctx->efc_frictionloss + lo;
  const mjtNum* D_f     = ctx->efc_D + lo;
  const mjtNum* R_f     = ctx->efc_R + lo;
  mjtNum c_acc = *cost, d0_acc = deriv[0], d1_acc = deriv[1];
  int k = 0;

  // 4-wide SIMD Huber cost delta and derivatives
  // scalar equivalent: cost += frictionCostDif(start, x, f, Rf, D); update deriv[0..1]
  if (n >= 4) {
    mjtNum4 valpha = v4_splat(alpha);
    mjtNum4 vhalf  = v4_splat(0.5);
    mjtNum4 vnhalf = v4_splat(-0.5);
    mjtNum4 vzero  = v4_splat(0);

    for (; k+4 <= n; k += 4) {
      // search point, friction loss, bound (Rf)
      mjtNum4 vstart = v4_load(Jaref_f+k);
      mjtNum4 vdir   = v4_load(Jv_f+k);
      mjtNum4 vx     = v4_add(vstart, v4_mul(valpha, vdir));
      mjtNum4 vf     = v4_load(floss_f+k);
      mjtNum4 vD     = v4_load(D_f+k);
      mjtNum4 vRf    = v4_mul(v4_load(R_f+k), vf);
      mjtNum4 vnRf   = v4_xorsign(vRf, 1, 1, 1, 1);

      // zone masks at start and x: quadratic (-Rf < v < Rf), linear neg (v <= -Rf), linear pos
      mjtMask4 ms_q = v4_and(v4_cmplt(vnRf, vstart), v4_cmplt(vstart, vRf));
      mjtMask4 ms_n = v4_cmple(vstart, vnRf);
      mjtMask4 ms_p = v4_not(v4_or(ms_q, ms_n));

      mjtMask4 mx_q = v4_and(v4_cmplt(vnRf, vx), v4_cmplt(vx, vRf));
      mjtMask4 mx_n = v4_cmple(vx, vnRf);
      mjtMask4 mx_p = v4_not(v4_or(mx_q, mx_n));

      // derivatives at x: quadratic (D*x*dir, D*dir*dir), linear neg (-f*dir), linear pos (f*dir)
      mjtNum4 vfdir  = v4_mul(vf, vdir);
      mjtNum4 vnfdir = v4_xorsign(vfdir, 1, 1, 1, 1);
      mjtNum4 vd0 = v4_select(mx_q, v4_mul(v4_mul(vD, vx), vdir),
                              v4_select(mx_n, vnfdir, vfdir));
      mjtNum4 vd1 = v4_select(mx_q, v4_mul(v4_mul(vD, vdir), vdir), vzero);

      // same-zone cost delta: 0.5*D*(x-s)*(x+s) if both quad, +/-f*(x-s) if both linear
      mjtMask4 m_qq = v4_and(ms_q, mx_q);
      mjtMask4 m_nn = v4_and(ms_n, mx_n);
      mjtMask4 m_pp = v4_and(ms_p, mx_p);
      mjtNum4 vdx   = v4_sub(vx, vstart);
      mjtNum4 vc_qq = v4_mul(v4_mul(v4_mul(vhalf, vD), vdx), v4_add(vx, vstart));
      mjtNum4 vc_ln = v4_mul(vf, v4_select(mx_n, v4_sub(vstart, vx), vdx));
      mjtNum4 vc    = v4_select(m_qq, vc_qq, vc_ln);

      // zone crossing: frictionCost(x) - frictionCost(start)
      mjtMask4 m_diff = v4_not(v4_or(m_qq, v4_or(m_nn, m_pp)));
      if (v4_any(m_diff)) {
        mjtNum4 vhD  = v4_mul(vhalf, vD);
        mjtNum4 vhRf = v4_mul(vnhalf, vRf);
        mjtNum4 vcx  = frictionCost4(vx, mx_q, mx_n, vf, vhD, vhRf);
        mjtNum4 vcs  = frictionCost4(vstart, ms_q, ms_n, vf, vhD, vhRf);
        vc = v4_select(m_diff, v4_sub(vcx, vcs), vc);
      }

      // sum lanes sequentially to match scalar addition order
      c_acc  = v4_addseq(c_acc, vc);
      d0_acc = v4_addseq(d0_acc, vd0);
      d1_acc = v4_addseq(d1_acc, vd1);
    }
  }

  // scalar remainder
  for (; k < n; k++) {
    // search point, friction loss, bound (Rf)
    mjtNum start = Jaref_f[k];
    mjtNum dir   = Jv_f[k];
    mjtNum x     = start + alpha*dir;
    mjtNum f     = floss_f[k];
    mjtNum D     = D_f[k];
    mjtNum Rf    = R_f[k]*f;

    // cost delta
    c_acc += frictionCostDif(start, x, f, Rf, D);

    // -bound < x < bound : quadratic
    if (-Rf < x && x < Rf) {
      d0_acc += D*x*dir;
      d1_acc += D*dir*dir;
    }

    // x < -bound : linear negative
    else if (x <= -Rf) {
      d0_acc += -f*dir;
    }

    // bound < x : linear positive
    else {
      d0_acc += f*dir;
    }
  }

  *cost    = c_acc;
  deriv[0] = d0_acc;
  deriv[1] = d1_acc;
}


// branchless 4-wide evaluation for a contiguous span of unilateral rows 0.5*D*min(0, Jaref+a*Jv)^2
//  uses factored difference-of-squares cost to avoid cancellation on active-set crossings
static void PrimalEvalUnilateralSpan(int nuni, const mjtNum* Jaref_u, const mjtNum* Jv_u,
                                     const mjtNum* D_u, mjtNum alpha,
                                     mjtNum* qg1, mjtNum* qg2, mjtNum* cost, mjtNum deriv[2]) {
  if (nuni <= 0) {
    return;
  }

  int k = 0;

  if (nuni >= 4) {
    mjtNum qg_d0 = (2*alpha*(*qg2) + (*qg1))/4;
    mjtNum4 valpha = v4_splat(alpha);
    mjtNum4 vhalf = v4_splat(0.5);
    mjtNum4 vzero = v4_splat(0);
    mjtNum4 acc_c = vzero;
    mjtNum4 acc_d0 = v4_splat(qg_d0);
    mjtNum4 acc_d1 = vzero;

    for (; k + 4 <= nuni; k += 4) {
      mjtNum4 vstart = v4_load(Jaref_u + k);
      mjtNum4 vjv    = v4_load(Jv_u + k);
      mjtNum4 vd     = v4_load(D_u + k);
      mjtNum4 vstep  = v4_mul(valpha, vjv);
      mjtNum4 vx     = v4_add(vstart, vstep);
      mjtMask4 m_s   = v4_cmplt(vstart, vzero);
      mjtMask4 m_x   = v4_cmplt(vx, vzero);

      mjtNum4 vdjv = v4_mul(vd, vjv);
      acc_d0 = v4_add(acc_d0, v4_select(m_x, v4_mul(vx, vdjv), vzero));
      acc_d1 = v4_add(acc_d1, v4_select(m_x, v4_mul(vjv, vdjv), vzero));

      // cost delta = 0.5*d*va*vb: step*(start+x) if both active, x^2 entering, -start^2 leaving
      mjtNum4 va = v4_select(m_x, v4_select(m_s, vstep, vx), v4_sub(vzero, vstart));
      mjtNum4 vb = v4_select(m_x, v4_select(m_s, v4_add(vstart, vx), vx), vstart);
      mjtMask4 m_any = v4_or(m_s, m_x);
      acc_c = v4_add(acc_c, v4_select(m_any, v4_mul(vhalf, v4_mul(vd, v4_mul(va, vb))), vzero));
    }

    *cost += v4_sum(acc_c) + alpha*(alpha*(*qg2) + (*qg1));
    deriv[0] += v4_sum(acc_d0);
    deriv[1] += v4_sum(acc_d1) + 2*(*qg2);
    *qg1 = 0;
    *qg2 = 0;
  }

  for (; k < nuni; k++) {
    mjtNum start = Jaref_u[k];
    mjtNum jv = Jv_u[k];
    mjtNum d = D_u[k];
    mjtNum step = alpha*jv;
    mjtNum x = start + step;
    if (x < 0) {
      mjtNum djv = d*jv;
      deriv[0] += x*djv;
      deriv[1] += jv*djv;
      *cost += (start < 0) ? d*step*(start + x)/2 : d*x*x/2;
    } else if (start < 0) {
      *cost -= d*start*start/2;
    }
  }
}


// branchless 4-wide evaluation for unilateral prefix [ne+nf, efc_cone_start)
static void PrimalEvalUnilateral(const mjPrimalContext* ctx, mjtNum alpha,
                                 mjtNum* qg1, mjtNum* qg2, mjtNum* cost, mjtNum deriv[2]) {
  int u0 = ctx->ne + ctx->nf;
  PrimalEvalUnilateralSpan(ctx->efc_cone_start - u0, ctx->Jaref + u0, ctx->Jv + u0,
                           ctx->efc_D + u0, alpha, qg1, qg2, cost, deriv);
}


// 4-wide elliptic cone coordinates and metric at alpha=0 and alpha
typedef struct {
  mjtNum4 mu, Dm, U0, V0, T0, N, T;
} mjConeState4;

// 4-wide elliptic zone masks at alpha=0 and alpha
typedef struct {
  mjtMask4 top0, bot0, mid0, top, bot, mid;
} mjConeZones4;


// load 4-wide elliptic cone coordinates at alpha=0 and alpha from precomputed SoA header
static inline mjConeState4 loadConeState4(const mjtNum* w, mjtNum4 K0,
                                          mjtNum4 valpha, mjtNum4 vTsqr) {
  mjConeState4 s;
  s.mu = v4_load(w+CONE4_MU);
  s.Dm = v4_load(w+CONE4_DM);
  s.U0 = v4_load(w+CONE4_U0);
  s.V0 = v4_mul(K0, s.mu);
  s.T0 = v4_load(w+CONE4_T0);
  s.N  = v4_add(s.U0, v4_mul(valpha, s.V0));
  s.T  = v4_sqrt(vTsqr);
  return s;
}


// squared 2D determinant (a0*b1 - a1*b0)^2 for Lagrange identity in middle-zone Hessian
static inline mjtNum4 crossSq4(mjtNum4 a0, mjtNum4 a1, mjtNum4 b0, mjtNum4 b1) {
  mjtNum4 d = v4_sub(v4_mul(a0, b1), v4_mul(a1, b0));
  return v4_mul(d, d);
}


// 0.5*Dm*x*x matching scalar left-associativity (exact_scalar=1) or dim=3 right-associativity (0)
static inline mjtNum4 halfDmSq4(mjtNum4 vDm, mjtNum4 vx, int exact_scalar) {
  mjtNum4 vhalf = v4_splat(0.5);
  return exact_scalar ? v4_mul(v4_mul(v4_mul(vhalf, vDm), vx), vx)
                      : v4_mul(vhalf, v4_mul(vDm, v4_mul(vx, vx)));
}


// classify 4 elliptic contacts into top, bottom, and middle zones at alpha=0 and alpha
static inline mjConeZones4 ellipticZones4(const mjConeState4* s, mjtNum4 vTsqr) {
  mjtNum4 vzero = v4_splat(0);
  mjConeZones4 z;

  // zone masks at alpha=0 (for T >= 0 and mu >= 0, U >= mu*T covers T == 0)
  z.top0 = v4_cmpge(s->U0, v4_mul(s->mu, s->T0));
  z.bot0 = v4_andnot(z.top0, v4_or(v4_cmple(s->T0, vzero),
                                   v4_cmple(v4_add(v4_mul(s->mu, s->U0), s->T0), vzero)));
  z.mid0 = v4_not(v4_or(z.top0, z.bot0));

  // zone masks at alpha
  z.top = v4_cmpge(s->N, v4_mul(s->mu, s->T));
  z.bot = v4_andnot(z.top, v4_or(v4_cmple(vTsqr, vzero),
                                 v4_cmple(v4_add(v4_mul(s->mu, s->N), s->T), vzero)));
  z.mid = v4_not(v4_or(z.top, z.bot));
  return z;
}


// bottom-zone and zone-crossing cost delta plus bottom-zone derivatives for 4 elliptic contacts
//  exact_scalar=1 matches scalar ellipticCostDif for dim=4/6; exact_scalar=0 preserves dim=3 parity
static inline void ellipticBaseAndCross4(mjtNum4* vc, mjtNum4* vd0, mjtNum4* vd1,
                                         const mjtNum* w, mjtNum4 valpha,
                                         const mjConeState4* s, const mjConeZones4* z,
                                         int exact_scalar) {
  mjtNum4 vzero = v4_splat(0);

  // bottom-zone quadratic cost delta and derivatives
  mjtNum4 vq1   = v4_load(w+CONE4_Q1);
  mjtNum4 vq2   = v4_load(w+CONE4_Q2);
  mjtNum4 vdq   = v4_mul(valpha, v4_add(v4_mul(valpha, vq2), vq1));
  mjtNum4 vdqbb = exact_scalar
                      ? v4_add(v4_mul(v4_mul(valpha, valpha), vq2), v4_mul(valpha, vq1))
                      : vdq;
  mjtNum4 c     = v4_select(v4_and(z->bot0, z->bot), vdqbb, vzero);
  mjtNum4 v2q2  = v4_add(vq2, vq2);
  *vd0 = v4_select(z->bot, exact_scalar
                               ? v4_add(v4_mul(v4_mul(v4_splat(2), valpha), vq2), vq1)
                               : v4_add(v4_mul(valpha, v2q2), vq1),
                   vzero);
  *vd1 = v4_select(z->bot, v2q2, vzero);

  // zone crossing: exact cost delta for all 6 transitions between {top, mid, bot}
  mjtMask4 m_cross = v4_or(v4_xor(z->top0, z->top), v4_xor(z->bot0, z->bot));
  if (v4_any(m_cross)) {
    mjtNum4 vq0  = v4_load(w+CONE4_Q0);
    mjtNum4 gap0 = halfDmSq4(s->Dm, v4_add(v4_mul(s->mu, s->U0), s->T0), exact_scalar);
    mjtNum4 gap  = halfDmSq4(s->Dm, v4_add(v4_mul(s->mu, s->N), s->T), exact_scalar);
    mjtNum4 cm0  = halfDmSq4(s->Dm, v4_sub(s->U0, v4_mul(s->mu, s->T0)), exact_scalar);
    mjtNum4 cm   = halfDmSq4(s->Dm, v4_sub(s->N, v4_mul(s->mu, s->T)), exact_scalar);

    c = v4_add(c, v4_select(v4_and(z->mid0, z->bot), v4_add(vdq, gap0), vzero));
    c = v4_add(c, v4_select(v4_and(z->bot0, z->mid), v4_sub(vdq, gap), vzero));
    c = v4_add(c, v4_select(v4_and(z->top0, z->bot), v4_add(vdqbb, vq0), vzero));
    c = v4_add(c, v4_select(v4_and(z->top0, z->mid), cm, vzero));
    c = v4_sub(c, v4_select(v4_and(z->mid0, z->top), cm0, vzero));
    c = v4_sub(c, v4_select(v4_and(z->bot0, z->top), vq0, vzero));
  }
  *vc = c;
}


// middle -> middle rationalized cost delta for 4 elliptic contacts
static inline mjtNum4 ellipticMidCost4(const mjConeState4* s, mjtNum4 valpha,
                                       mjtNum4 vTsqr_delta, mjtMask4 m_mid0_mid,
                                       int exact_scalar) {
  mjtNum4 vzero    = v4_splat(0);
  mjtNum4 safe_sum = v4_select(m_mid0_mid, v4_add(s->T, s->T0), v4_splat(1));
  mjtNum4 vT_delta = v4_div(v4_select(m_mid0_mid, vTsqr_delta, vzero), safe_sum);
  mjtNum4 vr_delta = v4_sub(v4_mul(valpha, s->V0), v4_mul(s->mu, vT_delta));
  mjtNum4 vr0      = v4_sub(s->U0, v4_mul(s->mu, s->T0));
  mjtNum4 v2r0p    = v4_add(v4_add(vr0, vr0), vr_delta);
  mjtNum4 vc_mid   = exact_scalar
                         ? v4_mul(v4_mul(v4_mul(v4_splat(0.5), s->Dm), vr_delta), v2r0p)
                         : v4_mul(v4_splat(0.5), v4_mul(s->Dm, v4_mul(vr_delta, v2r0p)));
  return v4_select(m_mid0_mid, vc_mid, vzero);
}


// middle-zone derivatives for 4 elliptic contacts
static inline void ellipticMidDeriv4(mjtNum4* vd0, mjtNum4* vd1, const mjConeState4* s,
                                     mjtNum4 vT1, mjtNum4 vNT, mjtNum4 vdet,
                                     mjtMask4 m_mid, int exact_scalar) {
  mjtNum4 vzero  = v4_splat(0);
  mjtNum4 dNmT   = v4_sub(s->V0, v4_mul(s->mu, vT1));
  mjtNum4 vNmT   = v4_sub(s->N, v4_mul(s->mu, s->T));
  mjtNum4 mid_d0 = exact_scalar ? v4_mul(v4_mul(s->Dm, vNmT), dNmT)
                                : v4_mul(s->Dm, v4_mul(vNmT, dNmT));
  mjtNum4 mid_d1 = v4_mul(s->Dm, v4_sub(v4_mul(dNmT, dNmT),
                                        v4_mul(v4_sub(vNT, s->mu), v4_mul(s->mu, vdet))));
  *vd0 = v4_add(*vd0, v4_select(m_mid, mid_d0, vzero));
  *vd1 = v4_add(*vd1, v4_select(m_mid, mid_d1, vzero));
}


// 4-wide batched evaluation for contiguous dim=3 elliptic cones [start, end)
static void PrimalEvalElliptic3(const mjPrimalContext* ctx, int start, int end, mjtNum alpha,
                                mjtNum* cost, mjtNum deriv[2]) {
  mjtNum4 valpha = v4_splat(alpha);
  mjtNum4 vzero  = v4_splat(0);
  mjtNum4 acc_cost = vzero, acc_d0 = vzero, acc_d1 = vzero;

  for (int i = start; i < end; i += 12) {
    const mjtNum* w = ctx->quad + 3*i;

    mjtNum4 J0, J1, J2, K0, K1, K2;
    v4_load4x3(ctx->Jaref+i, &J0, &J1, &J2);
    v4_load4x3(ctx->Jv+i, &K0, &K1, &K2);
    (void)J0;  // J0 already scaled into CONE4_U0

    // normal (N) and tangential (W1, W2, T) cone coordinates at alpha
    mjtNum4 vf0 = v4_load(w+CONE4_F0);
    mjtNum4 vf1 = v4_load(w+CONE4_F1);
    mjtNum4 vU1 = v4_mul(J1, vf0);
    mjtNum4 vV1 = v4_mul(K1, vf0);
    mjtNum4 vW1 = v4_add(vU1, v4_mul(valpha, vV1));

    mjtNum4 vU2 = v4_mul(J2, vf1);
    mjtNum4 vV2 = v4_mul(K2, vf1);
    mjtNum4 vW2 = v4_add(vU2, v4_mul(valpha, vV2));

    mjtNum4 vTsqr = v4_add(v4_mul(vW1, vW1), v4_mul(vW2, vW2));
    mjConeState4 s = loadConeState4(w, K0, valpha, vTsqr);

    // classify zones and evaluate bottom + crossing cost and bottom derivatives
    mjConeZones4 z = ellipticZones4(&s, vTsqr);
    mjtNum4 vc, vd0, vd1;
    ellipticBaseAndCross4(&vc, &vd0, &vd1, w, valpha, &s, &z, /*exact_scalar=*/0);

    // middle -> middle: factored cost delta avoiding sqrt cancellation
    mjtMask4 m_mid0_mid = v4_and(z.mid0, z.mid);
    if (v4_any(m_mid0_mid)) {
      mjtNum4 vTsqr_delta = v4_add(v4_mul(v4_mul(valpha, vV1), v4_add(vU1, vW1)),
                                   v4_mul(v4_mul(valpha, vV2), v4_add(vU2, vW2)));
      vc = v4_add(vc, ellipticMidCost4(&s, valpha, vTsqr_delta, m_mid0_mid,
                                       /*exact_scalar=*/0));
    }
    acc_cost = v4_add(acc_cost, vc);

    // middle-zone derivatives (skip division if no lane is in middle zone)
    if (v4_any(z.mid)) {
      mjtNum4 safe_T = v4_select(z.mid, s.T, v4_splat(1));
      mjtNum4 vTinv  = v4_select(z.mid, v4_div(v4_splat(1), safe_T), vzero);
      mjtNum4 vWV    = v4_add(v4_mul(vW1, vV1), v4_mul(vW2, vV2));
      mjtNum4 vdet   = crossSq4(v4_mul(vW1, vTinv), v4_mul(vW2, vTinv), vV1, vV2);
      ellipticMidDeriv4(&vd0, &vd1, &s, v4_mul(vWV, vTinv), v4_mul(s.N, vTinv),
                        vdet, z.mid, /*exact_scalar=*/0);
    }
    acc_d0 = v4_add(acc_d0, vd0);
    acc_d1 = v4_add(acc_d1, vd1);
  }

  *cost    += v4_sum(acc_cost);
  deriv[0] += v4_sum(acc_d0);
  deriv[1] += v4_sum(acc_d1);
}


// 4-wide batched evaluation body for contiguous dim=4 or dim=6 elliptic cones [start, end)
static mjALWAYS_INLINE void evalEllipticDim4(const mjPrimalContext* ctx, int start, int end,
                                             mjtNum alpha, mjtNum* cost, mjtNum deriv[2],
                                             int dim) {
  int nd = dim - 1;
  mjtNum4 valpha = v4_splat(alpha);
  mjtNum4 vzero  = v4_splat(0);
  mjtNum c_acc = *cost, d0_acc = deriv[0], d1_acc = deriv[1];

  // scalar equivalent: evaluate ellipticCostDif and zone derivatives for each dim-row contact
  for (int i = start; i < end; i += 4*dim) {
    const mjtNum* w = ctx->quad + 3*i;

    mjtNum4 J[6], K[6];
    if (dim == 4) {
      load4x4(J, ctx->Jaref+i);
      load4x4(K, ctx->Jv+i);
    } else {
      load4x6(J, ctx->Jaref+i);
      load4x6(K, ctx->Jv+i);
    }

    // normal (N) and nd tangential (W[0..nd-1], T) cone coordinates at alpha
    mjtNum4 U[5], V[5], W[5];
    mjtNum4 vTsqr = vzero;
    for (int j=0; j < nd; j++) {
      mjtNum4 vfj = v4_load(w + CONE4_F0 + 4*j);
      U[j] = v4_mul(J[j+1], vfj);
      V[j] = v4_mul(K[j+1], vfj);
      W[j] = v4_add(U[j], v4_mul(valpha, V[j]));
      vTsqr = v4_add(vTsqr, v4_mul(W[j], W[j]));
    }
    mjConeState4 s = loadConeState4(w, K[0], valpha, vTsqr);

    // classify zones and evaluate bottom + crossing cost and bottom derivatives
    mjConeZones4 z = ellipticZones4(&s, vTsqr);
    mjtNum4 vc, vd0, vd1;
    ellipticBaseAndCross4(&vc, &vd0, &vd1, w, valpha, &s, &z, /*exact_scalar=*/1);

    // middle -> middle: factored cost delta avoiding sqrt cancellation
    mjtMask4 m_mid0_mid = v4_and(z.mid0, z.mid);
    if (v4_any(m_mid0_mid)) {
      mjtNum4 vTsqr_delta = vzero;
      for (int j=0; j < nd; j++) {
        vTsqr_delta = v4_add(vTsqr_delta, v4_mul(v4_mul(valpha, V[j]), v4_add(U[j], W[j])));
      }
      vc = v4_add(vc, ellipticMidCost4(&s, valpha, vTsqr_delta, m_mid0_mid,
                                       /*exact_scalar=*/1));
    }

    // middle-zone derivatives (skip division if no lane is in middle zone)
    if (v4_any(z.mid)) {
      mjtNum4 safe_T = v4_select(z.mid, s.T, v4_splat(1));
      mjtNum4 vWV    = vzero;
      mjtNum4 What[5];
      for (int j=0; j < nd; j++) {
        vWV = v4_add(vWV, v4_mul(W[j], V[j]));
        What[j] = v4_div(W[j], safe_T);
      }

      // cross-product norm squared ||What ^ V||^2 via Lagrange identity to avoid cancellation
      mjtNum4 vdet = vzero;
      for (int j=0; j < nd; j++) {
        for (int k=j+1; k < nd; k++) {
          vdet = v4_add(vdet, crossSq4(What[j], What[k], V[j], V[k]));
        }
      }
      ellipticMidDeriv4(&vd0, &vd1, &s, v4_div(vWV, safe_T), v4_div(s.N, safe_T),
                        vdet, z.mid, /*exact_scalar=*/1);
    }

    // sum lanes sequentially to match scalar addition order
    c_acc  = v4_addseq(c_acc, vc);
    d0_acc = v4_addseq(d0_acc, vd0);
    d1_acc = v4_addseq(d1_acc, vd1);
  }

  *cost    = c_acc;
  deriv[0] = d0_acc;
  deriv[1] = d1_acc;
}


// 4-wide batched evaluation for contiguous dim=4 elliptic cones [start, end)
//  outlined to keep PrimalEval's stack frame small when dim=4 contacts are absent
static mjNOINLINE void PrimalEvalElliptic4(const mjPrimalContext* ctx, int start, int end,
                                           mjtNum alpha, mjtNum* cost, mjtNum deriv[2]) {
  evalEllipticDim4(ctx, start, end, alpha, cost, deriv, 4);
}


// 4-wide batched evaluation for contiguous dim=6 elliptic cones [start, end)
//  outlined to keep PrimalEval's stack frame small when dim=6 contacts are absent
static mjNOINLINE void PrimalEvalElliptic6(const mjPrimalContext* ctx, int start, int end,
                                           mjtNum alpha, mjtNum* cost, mjtNum deriv[2]) {
  evalEllipticDim4(ctx, start, end, alpha, cost, deriv, 6);
}


// scalar evaluation for non-batched elliptic and inequality rows [start, end)
static void PrimalEvalEllipticScalar(const mjPrimalContext* ctx, int start, int end,
                                     mjtNum alpha, mjtNum* cost, mjtNum deriv[2]) {
  for (int i = start; i < end; i++) {
    if (ctx->efc_type[i] == mjCNSTR_CONTACT_ELLIPTIC) {         // elliptic cone
      // extract contact info
      const mjContact* con = ctx->contact + ctx->efc_id[i];
      const mjtNum* Jaref = ctx->Jaref + i;
      const mjtNum* Jv = ctx->Jv + i;
      const mjtNum* friction = con->friction;
      const mjtNum* quad = ctx->quad + 3*i;
      int dim = con->dim;
      mjtNum mu = con->mu;

      // unpack quad
      mjtNum U0 = quad[3];
      mjtNum V0 = quad[4];
      mjtNum Dm = quad[6];

      // normal and tangential components at alpha (formed componentwise before squaring)
      mjtNum N = U0 + alpha*V0;
      mjtNum V[5], W[5];
      mjtNum Tsqr = 0, WV = 0, Tsqr_delta = 0;
      for (int j=0; j < dim-1; j++) {
        mjtNum Uj = Jaref[j+1]*friction[j];
        mjtNum Vj = Jv[j+1]*friction[j];
        mjtNum Wj = Uj + alpha*Vj;
        V[j] = Vj;
        W[j] = Wj;
        Tsqr += Wj*Wj;
        WV += Wj*Vj;
        Tsqr_delta += alpha*Vj*(Uj + Wj);
      }
      mjtNum T = mju_sqrt(Tsqr);

      // shifted cost
      *cost += ellipticCostDif(quad, alpha, mu, N, T, Tsqr_delta);

      // no tangential force : top or bottom zone
      if (Tsqr <= 0) {
        // bottom zone: quadratic derivatives
        if (N < 0) {
          deriv[0] += 2*alpha*quad[2] + quad[1];
          deriv[1] += 2*quad[2];
        }

        // top zone: nothing to do
      }

      // otherwise regular processing
      else {
        // N>=mu*T : top zone
        if (N >= mu*T) {
          // nothing to do
        }

        // mu*N+T<=0 : bottom zone
        else if (mu*N+T <= 0) {
          deriv[0] += 2*alpha*quad[2] + quad[1];
          deriv[1] += 2*quad[2];
        }

        // otherwise middle zone
        else {
          // unit tangent What = W / T
          mjtNum What[5];
          for (int j=0; j < dim-1; j++) {
            What[j] = W[j] / T;
          }

          // cross-product norm squared ||What ^ V||^2 via Lagrange identity to avoid cancellation
          mjtNum det = 0;
          for (int j=0; j < dim-1; j++) {
            for (int k=j+1; k < dim-1; k++) {
              mjtNum djk = What[j]*V[k] - What[k]*V[j];
              det += djk*djk;
            }
          }

          // derivatives
          mjtNum N1 = V0;
          mjtNum T1 = WV / T;
          deriv[0] += Dm*(N-mu*T)*(N1-mu*T1);
          deriv[1] += Dm*((N1-mu*T1)*(N1-mu*T1) + (N/T - mu)*(-mu*det));
        }
      }

      // advance to next constraint
      i += (dim-1);
    } else {                                                    // inequality
      // search point
      mjtNum start_j = ctx->Jaref[i];
      mjtNum jv = ctx->Jv[i];
      mjtNum d = ctx->efc_D[i];
      mjtNum step = alpha*jv;
      mjtNum x = start_j + step;

      // active
      if (x < 0) {
        mjtNum djv = d*jv;
        deriv[0] += x*djv;
        deriv[1] += jv*djv;
        *cost += (start_j < 0) ? d*step*(start_j + x)/2 : d*x*x/2;
      } else if (start_j < 0) {
        *cost -= d*start_j*start_j/2;
      }
    }
  }
}


// evaluate shifted linesearch friction cost and derivatives with capstan blocks
static mjNOINLINE void PrimalEvalCapstan(const mjPrimalContext* ctx, mjtNum alpha,
                                         mjtNum* cost, mjtNum deriv[2]) {
  int ne = ctx->ne, end = ne + ctx->nf;
  int end_scalar = end;
  while (end_scalar > ne && ctx->efc_type[end_scalar-1] == mjCNSTR_FRICTION_CAPSTAN) {
    end_scalar--;
  }
  if (end_scalar > ne) {
    PrimalEvalFriction(ctx, ne, end_scalar, alpha, cost, deriv);
  }

  for (int i=end_scalar; i < end; ) {
    // capstan friction block
    int M = capstanBlockLen(ctx, i);
    mjtNum Tref = mj_capstanTref(ctx->cap_tendonid, ctx->ten_tref, ctx->efc_id[i]);
    if (Tref > 0) {
      mjtNum beta_b[mjMAXCAPBEND], weight_b[mjMAXCAPBEND];
      mjtNum x_a[mjMAXCAPBEND], f_a[mjMAXCAPBEND], Hv[mjMAXCAPBEND];
      capstanGather(beta_b, weight_b, ctx, i, M);
      for (int k=0; k < M; k++) {
        x_a[k] = ctx->Jaref[i+k] + alpha*ctx->Jv[i+k];
      }
      int sig_a = -1;
      mj_capstanSolveBlockDir(f_a, Hv, &sig_a, M, beta_b, weight_b, Tref,
                              x_a, ctx->efc_R + i, ctx->Jv + i);
      *cost += capstanCostDif(ctx, i, M, alpha, f_a, sig_a);
      deriv[0] -= mju_dot(f_a, ctx->Jv + i, M);
      deriv[1] += mju_max(0, mju_dot(Hv, ctx->Jv + i, M));
    }
    i += M;
  }
}


// evaluate shifted linesearch cost: cost(alpha) - cost(0), and derivatives
static void PrimalEval(mjPrimalContext* ctx, mjPrimalPnt* p) {
  // clear result
  mjtNum cost = 0, alpha = p->alpha;
  mjtNum deriv[2] = {0, 0};

  // init quad with Gauss + equality (already folded in PrimalPrepare), shifted: drop quadGauss[0]
  mjtNum qg1 = ctx->quadGauss[1], qg2 = ctx->quadGauss[2];

  // friction: compute cost(alpha) - cost(0) directly
  if (ctx->nf > 0) {
    int ne = ctx->ne, end = ne + ctx->nf;
    if (!ctx->has_capstan) {
      PrimalEvalFriction(ctx, ne, end, alpha, &cost, deriv);
    } else {
      PrimalEvalCapstan(ctx, alpha, &cost, deriv);
    }
  }

  // unilateral prefix [ne+nf, efc_cone_start)
  PrimalEvalUnilateral(ctx, alpha, &qg1, &qg2, &cost, deriv);

  // elliptic cones
  if (ctx->is_elliptic) {
    for (int r=0; r < ctx->ncone_runs; r++) {
      const mjConeRun* run = ctx->cone_runs + r;
      if (run->dim == 3) {
        PrimalEvalElliptic3(ctx, run->start, run->end, alpha, &cost, deriv);
      } else if (run->dim == 4) {
        PrimalEvalElliptic4(ctx, run->start, run->end, alpha, &cost, deriv);
      } else if (run->dim == 6) {
        PrimalEvalElliptic6(ctx, run->start, run->end, alpha, &cost, deriv);
      } else {
        PrimalEvalEllipticScalar(ctx, run->start, run->end, alpha, &cost, deriv);
      }
    }
  }

  // matrix-free pressure rows: reuse the same SIMD unilateral span evaluator
  for (int g = 0; g < ctx->npressure; g++) {
    const mjSphGrid* gr = ctx->pressure_grids + g;
    PrimalEvalUnilateralSpan(gr->nvert, ctx->pressure_Jaref[g], ctx->pressure_Jp[g], gr->D,
                             alpha, &qg1, &qg2, &cost, deriv);
  }

  // add remaining Gauss + equality quadratic
  cost += alpha*alpha*qg2 + alpha*qg1;
  deriv[0] += 2*alpha*qg2 + qg1;
  deriv[1] += 2*qg2;

  // check for convexity; SHOULD NOT OCCUR
  if (deriv[1] <= 0) {
    mju_warning("Linesearch objective is not convex");
    deriv[1] = mjMINVAL;
  }

  // assign and count
  p->cost = cost;
  p->deriv[0] = deriv[0];
  p->deriv[1] = deriv[1];
  ctx->LSiter++;
}


// return the point with lower cost, breaking ties by smaller |deriv[0]|
static inline mjPrimalPnt primalBetterPnt(mjPrimalPnt a, mjPrimalPnt b) {
  if (a.cost < b.cost || (a.cost == b.cost && mju_abs(a.deriv[0]) <= mju_abs(b.deriv[0]))) {
    return a;
  }
  return b;
}


// relative tolerance for line-search ties: on pieces with equal curvature (e.g. frictionloss in
// its linear zone) Newton steps can land exactly on an evaluated point and secant steps on the
// midpoint, up to rounding that the Newton direction's conditioning amplifies
#ifdef mjUSESINGLE
  #define PRIMAL_LS_TIETOL 3.4526698e-4f           // sqrt(FLT_EPSILON)
#else
  #define PRIMAL_LS_TIETOL 1.4901161193847656e-8   // sqrt(DBL_EPSILON)
#endif


// safeguarded Illinois-damped secant point strictly inside (pl->alpha, pr->alpha)
// sets *used_mid = 1 if degenerate, rounded to an endpoint or tied with the midpoint, and falls
// back to midpoint
static mjtNum primalSecantAlpha(const mjPrimalPnt* pl, const mjPrimalPnt* pr,
                                mjtNum wl, mjtNum wr, int* used_mid) {
  mjtNum lo = pl->alpha;
  mjtNum hi = pr->alpha;

  // weighted slopes at bracket endpoints (gl < 0, gr > 0)
  mjtNum gl = wl * pl->deriv[0];
  mjtNum gr = wr * pr->deriv[0];
  mjtNum denom = gr - gl;

  // secant fraction clipped away from endpoints to guarantee bracket shrinkage;
  // a fraction within PRIMAL_LS_TIETOL of 1/2 (|gl + gr| small) is a tie with the midpoint
  if (denom > mjMINVAL && mju_abs(gl + gr) >= 2*PRIMAL_LS_TIETOL*denom) {
    mjtNum t = mju_clip(-gl / denom, 0.1, 0.9);
    mjtNum cand = lo + t*(hi - lo);

    // use secant point if strictly inside (lo, hi)
    if (cand > lo && cand < hi) {
      *used_mid = 0;
      return cand;
    }
  }

  // fallback to midpoint
  *used_mid = 1;
  return (lo + hi)/2;
}


// bracketed 1-eval/iter 3-tier search (Newton -> Illinois secant -> midpoint)
// kept out-of-line so mj_solPrimal stays compact for the common 1-step exit
static mjNOINLINE mjtNum primalSearchBracket(mjPrimalContext* ctx, const mjPrimalPnt* p1,
                                             const mjPrimalPnt* p2, mjtNum gtol, mjtNum slopescl,
                                             mjtNum ls_iterations, mjtNum* improvement) {
  // non-opposite-sign exit from one-sided search (e.g. |deriv| < gtol with cost >= 0)
  int opposite_sign = (p1->deriv[0] < 0 && p2->deriv[0] > 0) ||
                      (p1->deriv[0] > 0 && p2->deriv[0] < 0);
  if (!opposite_sign) {
    // return endpoint with lowest negative cost, or reject step
    mjPrimalPnt best = primalBetterPnt(*p1, *p2);
    if (best.cost < 0) {
      ctx->LSresult = 4;                        // improvement but no convergence
      ctx->LSslope = mju_abs(best.deriv[0])*slopescl;
      *improvement = -best.cost;
      return best.alpha;
    }
    ctx->LSresult = 5;                          // no improvement
    return 0;
  }

  // order bracket so pl.alpha < pr.alpha (pl.deriv[0] < 0, pr.deriv[0] > 0)
  // p1 came from p2's Newton step (or p2 = p0 whose step overshot), so p2's side is tried
  mjPrimalPnt pl, pr;
  int tried_l, tried_r;                         // whether each endpoint's Newton step was tried
  if (p1->alpha < p2->alpha) {
    // p1 is left endpoint (untried), p2 is right endpoint (already tried)
    pl = *p1;  pr = *p2;
    tried_l = 0;  tried_r = 1;
  } else {
    // p2 is left endpoint (already tried), p1 is right endpoint (untried)
    pl = *p2;  pr = *p1;
    tried_l = 1;  tried_r = 0;
  }

  // local step-selection tier enum for readability
  enum {
    TIER_NEWTON   = 0,  // untried in-bracket Newton step from either endpoint
    TIER_SECANT   = 1,  // Illinois-damped safeguarded secant step
    TIER_MIDPOINT = 2,  // bisection fallback guaranteeing 2x bracket shrinkage
  };

  // bracketed search: 1 eval/iter, escalating Newton -> Illinois secant -> midpoint
  mjtNum weight_l = 1, weight_r = 1;  // Illinois damping weights (halved when endpoint stalls)
  int tier = TIER_NEWTON;             // current step-selection tier
  int newton_streak = 0;              // consecutive non-halving Newton steps
  mjtNum init_width = pr.alpha - pl.alpha;  // initial bracket width, sets the tier 0 tie range
  while (ctx->LSiter < ls_iterations) {
    mjtNum lo = pl.alpha, hi = pr.alpha;
    mjtNum width = hi - lo;
    mjtNum mid = (lo + hi)/2;

    // bracket collapsed to floating-point precision: pick lowest cost, tie-break by |deriv[0]|
    if (width <= 0 || mid <= lo || mid >= hi) {
      mjPrimalPnt best = primalBetterPnt(pl, pr);

      // accept best endpoint if it improves cost
      if (best.cost < 0) {
        ctx->LSresult = 0;                      // SUCCESS (numerical precision reached)
        ctx->LSslope = mju_abs(best.deriv[0])*slopescl;
        *improvement = -best.cost;
        return best.alpha;
      }

      // neither endpoint improves cost at precision floor
      ctx->LSresult = 7;                        // no improvement, numerical accuracy reached
      return 0;
    }

    // select next evaluation point strictly inside (lo, hi)
    mjtNum alpha = mid;
    int used_mid = 0;
    int used_newton = 0;
    int newton_from_left = 0;
    mjtNum prev_slope = 0;                      // |deriv[0]| of the Newton origin endpoint

    // tier 0: try untried in-bracket Newton step from the shallower-slope endpoint
    if (tier == TIER_NEWTON) {
      // keep steps out of tie range of the far endpoint, which is already evaluated,
      // unless its own Newton step is shorter (it is at the minimum); rounding does not
      // shrink with the bracket, so the range follows the initial width, up to a quarter
      // of the current width so that Newton steps stay possible
      mjtNum margin = mju_min(width/4, PRIMAL_LS_TIETOL*init_width);

      // compute Newton candidate from left endpoint if not yet tried
      mjtNum alpha_l = 0;
      int valid_l = 0;
      if (!tried_l) {
        alpha_l = pl.alpha - pl.deriv[0]/pl.deriv[1];
        valid_l = (alpha_l > lo && alpha_l < hi - mju_min(margin, pr.deriv[0]/pr.deriv[1]));
      }

      // compute Newton candidate from right endpoint if not yet tried
      mjtNum alpha_r = 0;
      int valid_r = 0;
      if (!tried_r) {
        alpha_r = pr.alpha - pr.deriv[0]/pr.deriv[1];
        valid_r = (alpha_r > lo + mju_min(margin, -pl.deriv[0]/pl.deriv[1]) && alpha_r < hi);
      }

      // pick the valid candidate with smaller |deriv[0]| (closer to the minimum)
      if (valid_l && (!valid_r || -pl.deriv[0] <= pr.deriv[0])) {
        alpha = alpha_l;
        tried_l = 1;
        used_newton = 1;
        newton_from_left = 1;
        prev_slope = -pl.deriv[0];
      } else if (valid_r) {
        alpha = alpha_r;
        tried_r = 1;
        used_newton = 1;
        newton_from_left = 0;
        prev_slope = pr.deriv[0];
      } else {
        // neither endpoint produces an in-bracket Newton step: fall through to secant
        tier = TIER_SECANT;
      }
    }

    // tier 1: Illinois-damped safeguarded secant step
    if (tier == TIER_SECANT) {
      alpha = primalSecantAlpha(&pl, &pr, weight_l, weight_r, &used_mid);
    }

    // tier 2: midpoint bisection
    else if (tier == TIER_MIDPOINT) {
      alpha = mid;
      used_mid = 1;
    }

    // evaluate
    mjPrimalPnt pnew;
    pnew.alpha = alpha;
    PrimalEval(ctx, &pnew);

    // check for convergence
    if (mju_abs(pnew.deriv[0]) < gtol || pnew.deriv[0] == 0) {
      if (pnew.cost < 0) {
        ctx->LSslope = mju_abs(pnew.deriv[0])*slopescl;
        *improvement = -pnew.cost;
        return pnew.alpha;                      // SUCCESS
      }
      ctx->LSresult = 7;                        // no improvement, numerical accuracy reached
      return 0;
    }

    // non-monotonic derivative: precision floor reached (convex slope is strictly increasing)
    if (pnew.deriv[0] <= pl.deriv[0] || pnew.deriv[0] >= pr.deriv[0]) {
      // midpoint also failed to improve slope: stop and check pnew.cost only (not endpoints)
      // because near a stationary start in float32 an endpoint can flicker to -1 ULP noise
      if (used_mid || alpha == mid) {
        if (pnew.cost < 0) {
          ctx->LSresult = 0;                    // SUCCESS (numerical precision reached)
          ctx->LSslope = mju_abs(pnew.deriv[0])*slopescl;
          *improvement = -pnew.cost;
          return pnew.alpha;
        }
        ctx->LSresult = 7;                      // no improvement, numerical accuracy reached
        return 0;
      }

      // non-midpoint hit local roundoff: retry once at midpoint before stopping
      tier = TIER_MIDPOINT;
      continue;
    }

    // update bracket and halve opposite Illinois weight to prevent one-sided stalls
    if (pnew.deriv[0] < 0) {
      pl = pnew;
      tried_l = 0;
      weight_l = 1;
      if (weight_r > mjMINVAL) {
        weight_r /= 2;
      }
    } else {
      pr = pnew;
      tried_r = 0;
      weight_r = 1;
      if (weight_l > mjMINVAL) {
        weight_l /= 2;
      }
    }

    // update tier based on progress
    mjtNum new_width = pr.alpha - pl.alpha;
    if (used_mid || new_width <= width/2) {
      // bracket shrank by at least 2x (or bisected): return to Newton
      tier = TIER_NEWTON;
      newton_streak = 0;
    } else if (used_newton) {
      // keep Newton only if slope crossed zero or halved, and cap consecutive non-halving steps
      newton_streak++;
      int flipped = newton_from_left ? (pnew.deriv[0] > 0) : (pnew.deriv[0] < 0);
      int fast_drop = flipped || (mju_abs(pnew.deriv[0]) <= prev_slope/2);
      if (!fast_drop || newton_streak >= 3) {
        tier = TIER_SECANT;
      }
    } else {
      // secant failed to halve bracket: escalate to midpoint bisection
      tier = TIER_MIDPOINT;
    }
  }

  // budget exhausted: return endpoint with lowest negative cost, or reject step
  mjPrimalPnt best = primalBetterPnt(pl, pr);
  if (best.cost < 0) {
    ctx->LSresult = 4;                          // improvement but no convergence
    ctx->LSslope = mju_abs(best.deriv[0])*slopescl;
    *improvement = -best.cost;
    return best.alpha;
  }
  ctx->LSresult = 5;                            // no improvement
  return 0;
}


// compute res = Mtilde * vec (M plus active effective metric terms)
static void primalMulMtilde(const mjPrimalContext* ctx, mjtNum* res, const mjtNum* vec) {
  mju_mulSymVecSparse(res, ctx->M, vec, ctx->nv, ctx->M_rownnz, ctx->M_rowadr, ctx->M_colind);
  if (ctx->flg_metric) {
    if (ctx->island < 0) {
      mj_effMulAdd(ctx->fm, ctx->fd, res, vec, /*flg_contact=*/1);
    } else {
      mj_effMulAddIsland(ctx->fm, ctx->fd, res, vec, ctx->island);
    }
  }
}


// compute res = J * vec (dense or sparse)
static void primalMulJ(const mjPrimalContext* ctx, mjtNum* res, const mjtNum* vec) {
  if (!ctx->nefc) {
    return;
  }
  if (!ctx->is_sparse) {
    mju_mulMatVec(res, ctx->J, vec, ctx->nefc, ctx->nv);
  } else {
    mju_mulMatVecSparse(res, ctx->J, vec, ctx->nefc,
                        ctx->J_rownnz, ctx->J_rowadr, ctx->J_colind, ctx->J_rowsuper);
  }
}


// line search
static mjtNum PrimalSearch(mjPrimalContext* ctx, mjtNum tolerance, mjtNum ls_iterations,
                           mjtNum* improvement) {
  int nv = ctx->nv;
  mjPrimalPnt p0, p1, p2;

  // clear results
  ctx->LSiter = 0;
  ctx->LSresult = 0;
  ctx->LSslope = 1;       // means not computed
  *improvement = 0;

  // save search vector length, check
  mjtNum snorm = mju_norm(ctx->search, nv);
  ctx->snorm = snorm;
  if (snorm < mjMINVAL) {
    ctx->LSresult = 1;                          // search vector too small
    return 0;
  }

  // compute scaled gradtol and slope scaling
  mjtNum gtol = tolerance * snorm / ctx->scale;
  mjtNum slopescl = ctx->scale / snorm;

  // compute Mv = Mtilde * v, Jv = J * search, and pressure Jp = J_p * search
  primalMulMtilde(ctx, ctx->Mv, ctx->search);
  primalMulJ(ctx, ctx->Jv, ctx->search);
  if (ctx->npressure) {
    primalMulPressureJ(ctx, ctx->search, /*to_Jp=*/1);
  }

  // prepare quadratics and cones
  PrimalPrepare(ctx);

  // init at alpha = 0, save
  p0.alpha = 0;
  PrimalEval(ctx, &p0);

  // always attempt one Newton step
  p1.alpha = p0.alpha - p0.deriv[0]/p0.deriv[1];
  PrimalEval(ctx, &p1);

  // check for initial convergence
  if (mju_abs(p1.deriv[0]) < gtol && (p1.alpha == 0 || p1.cost < 0)) {
    if (p1.alpha == 0) {
      ctx->LSresult = 2;  // no improvement, initial convergence
    } else {
      ctx->LSresult = 0;  // SUCCESS
    }
    ctx->LSslope = mju_abs(p1.deriv[0])*slopescl;
    *improvement = -p1.cost;
    return p1.alpha;
  }

  // save direction
  int dir = (p1.deriv[0] < 0 ? +1 : -1);

  // check if [p0, p1] already brackets the minimizer (initial Newton step overshot)
  int bracketed = (p0.deriv[0] < 0 && p1.deriv[0] > 0) ||
                  (p0.deriv[0] > 0 && p1.deriv[0] < 0);

  // one-sided search: unbounded on undershoot; on overshoot allow up to 2 in-bracket Newton steps
  // to keep smooth overshoots in this hot loop and avoid cold bracket-loop entry in mj_solPrimal
  p2 = p0;
  int nstep = 0;
  while (p1.deriv[0]*dir <= -gtol && ctx->LSiter < ls_iterations) {
    // compute Newton point w.r.t current
    mjtNum next = p1.alpha - p1.deriv[0]/p1.deriv[1];

    // on overshoot, stay inside (0, p1.alpha) and hand off to bracket search after 2 steps
    if (bracketed) {
      // a step back onto alpha = 0 (p0, already evaluated) can land just inside
      mjtNum margin = PRIMAL_LS_TIETOL*mju_abs(p1.alpha);
      int in_bracket = (p1.alpha > 0) ? (next > margin && next < p1.alpha)
                                      : (next < -margin && next > p1.alpha);
      if (!in_bracket || nstep >= 2) {
        break;
      }
    }

    // save current and advance
    p2 = p1;
    nstep++;
    p1.alpha = next;
    PrimalEval(ctx, &p1);

    // check for convergence
    if (mju_abs(p1.deriv[0]) < gtol && p1.cost < 0) {
      ctx->LSslope = mju_abs(p1.deriv[0])*slopescl;
      *improvement = -p1.cost;
      return p1.alpha;                          // SUCCESS
    }
  }

  // if overshoot exited with p1 still on the same side, keep p0 as the opposite endpoint
  if (bracketed && p1.deriv[0]*dir < 0) {
    p2 = p0;
  }

  // check for failure to bracket
  if (!bracketed && p1.deriv[0]*dir < 0 && ctx->LSiter >= ls_iterations) {
    ctx->LSresult = 3;                          // could not bracket
    ctx->LSslope = mju_abs(p1.deriv[0])*slopescl;
    *improvement = -p1.cost;
    return p1.alpha;
  }

  // bracketed search (out-of-line to keep mj_solPrimal hot path compact)
  return primalSearchBracket(ctx, &p1, &p2, gtol, slopescl, ls_iterations, improvement);
}


// scratch stack bytes needed by primalSqrSymbolic + mju_sqrMatTDSparseNumeric
static size_t primalSqrScratchBytes(int nv, int nefc) {
  size_t sym_bytes = mj_stackFrameBytes() +
                     2 * mj_stackBytes((size_t)nv * sizeof(int), _Alignof(int)) +
                     mj_stackBytes((size_t)nefc * sizeof(int), _Alignof(int));
  size_t num_bytes = mj_stackFrameBytes() +
                     mj_stackBytes(8 * (size_t)nv * sizeof(mjtNum), _Alignof(mjtNum));
  return mjMAX(sym_bytes, num_bytes);
}


// per-iteration scratch stack bytes needed by the primal solver main loop
static size_t primalLoopScratchBytes(const mjPrimalContext* ctx, const mjData* d) {
  size_t sqr_bytes = ctx->is_sparse ? primalSqrScratchBytes(ctx->nv, ctx->nefc) : 0;
  size_t mul_bytes = ctx->flg_metric ? mj_effMulAddScratch(ctx->fm, d) : 0;
  size_t prec_bytes = ctx->flg_metric ? mj_effPrecScratch(ctx->fm, d) : 0;
  return mjMAX(sqr_bytes, mjMAX(mul_bytes, prec_bytes));
}


// minimum-degree reordering thresholds:
//   MINNV:   skip small systems where natural-order Cholesky overhead is negligible
//   MAXBLK:  cap nb so the nb x words bitset stays bounded (<= 8 MB)
//   MINFLOP: skip nearly tree-structured graphs where natural Cholesky is already cheap
//   MINSAVE: minimum Cholesky flop reduction to amortize ordering and (J, M, S) permutation
#define PRIMAL_MD_MINNV   64
#define PRIMAL_MD_MAXBLK  8192
#define PRIMAL_MD_MINFLOP 50000
#define PRIMAL_MD_MINSAVE 25000


// group contiguous DOFs of the same body into supernode blocks of size <= 3;
// if bstart is NULL, only count and return nb
static int primalDofBlocks(const mjModel* m, const mjData* d, const mjPrimalContext* ctx,
                           int* bstart, int* bsz, int* dof2blk) {
  int nv = ctx->nv;
  const int* idof2dof = ctx->island >= 0 ? d->map_idof2dof+d->island_idofadr[ctx->island] : NULL;
  int nb = 0;
  for (int i=0; i < nv; ) {
    int gdof = idof2dof ? idof2dof[i] : i;
    int body = m->dof_bodyid[gdof];
    int s = 1;
    while (s < 3 && i + s < nv) {
      int gdof_s = idof2dof ? idof2dof[i+s] : i + s;
      if (m->dof_bodyid[gdof_s] != body) {
        break;
      }
      s++;
    }
    if (bstart) {
      bstart[nb] = i;
      bsz[nb] = s;
      for (int a=0; a < s; a++) {
        dof2blk[i+a] = nb;
      }
    }
    nb++;
    i += s;
  }
  return nb;
}


// count reverse-Cholesky nL and flops on block graph adj under block permutation bperm
// (or natural order if bperm is NULL) via the block elimination tree in O(nL_blk)
static mjtSize primalBlockElimFlops(int nb, int words, const uint64_t* restrict adj,
                                    const int* restrict bsz, const int* restrict bperm,
                                    int* restrict order, int* restrict parent,
                                    int* restrict flag, int* restrict wsum,
                                    size_t* nH_upper_out, size_t* nL_out, int* fill_out) {
  if (bperm) {
    for (int b=0; b < nb; b++) {
      order[bperm[b]] = b;
    }
  }
  size_t nH_upper = 0, nL = 0;
  int fill_blks = 0;
  for (int q=nb-1; q >= 0; q--) {
    int bq = bperm ? order[q] : q;
    parent[q] = -1;
    flag[q] = q;
    wsum[q] = 0;
    int sq = bsz[bq];
    nH_upper += (size_t)(sq * (sq + 1) / 2);
    const uint64_t* aq = adj + (size_t)bq*words;
    int w0 = bperm ? 0 : (q >> 6);
    for (int w=w0; w < words; w++) {
      uint64_t bits = aq[w];
      if (!bperm && w == w0) {
        bits &= (~0ULL << (q & 63)) << 1;
      }
      while (bits) {
        int bu = (w << 6) + mju_ctz64(bits);
        bits &= bits - 1;
        int p = bperm ? bperm[bu] : bu;
        if (p <= q) {
          continue;
        }
        nH_upper += (size_t)(sq * bsz[bu]);
        int hop = 0;
        while (flag[p] != q) {
          flag[p] = q;
          wsum[p] += sq;
          fill_blks += hop;
          hop = 1;
          int par = parent[p];
          if (par == -1) {
            parent[p] = q;
            break;
          }
          p = par;
        }
      }
    }
  }
  mjtSize flops = 0;
  for (int p=0; p < nb; p++) {
    int bp = bperm ? order[p] : p;
    int w = wsum[p], s = bsz[bp];
    for (int a=1; a <= s; a++) {
      mjtSize lnnz = w + a;
      nL += (size_t)lnnz;
      flops += lnnz * lnnz;
    }
  }
  if (nH_upper_out) *nH_upper_out = nH_upper;
  if (nL_out) *nL_out = nL;
  if (fill_out) *fill_out = fill_blks;
  return flops;
}


// try seeding block permutation from model-level static ordering m->efmC_perm
static int primalSeedModelPerm(const mjModel* m, const mjData* d, const mjPrimalContext* ctx,
                               int nb, const int* bstart, const int* bsz, const int* dof2blk,
                               int* bperm) {
  if (!m->nefmCvert || m->efmC_perm[0] < 0) {
    return 0;
  }
  int nv = ctx->nv, island = ctx->island;
  int idofadr = island >= 0 ? d->island_idofadr[island] : 0;
  for (int b=0; b < nb; b++) {
    bperm[b] = -1;
  }
  int nseeded = 0;
  for (int t=0; t < m->nefmCvert && m->efmC_perm[t] >= 0; t++) {
    int gdof = m->efmC_perm[t];
    if (gdof >= m->nv) {
      continue;
    }
    if (island >= 0 && d->tree_island[m->dof_treeid[gdof]] != island) {
      continue;
    }
    int ldof = island >= 0 ? d->map_dof2idof[gdof] - idofadr : gdof;
    if (ldof >= 0 && ldof < nv) {
      int b = dof2blk[ldof];
      if (bstart[b] == ldof && bsz[b] == 3 && bperm[b] < 0) {
        bperm[b] = nseeded++;
      }
    }
  }
  if (nseeded < 4) {
    return 0;
  }
  int unseeded = nb - nseeded;
  if (unseeded > 0) {
    int u = 0;
    for (int b=0; b < nb; b++) {
      if (bperm[b] >= 0) {
        bperm[b] += unseeded;
      } else {
        bperm[b] = u++;
      }
    }
  }
  return 1;
}


// set symmetric block adjacency bits for strict lower-triangle entries of a CSR matrix
static void addLowerBlockEdges(uint64_t* restrict adj, int words, int nv,
                               const int* restrict dof2blk, const int* restrict rowadr,
                               const int* restrict rownnz, const int* restrict colind) {
  for (int r=0; r < nv; r++) {
    int br = dof2blk[r];
    int end = rowadr[r] + rownnz[r];
    for (int j=rowadr[r]; j < end; j++) {
      int c = colind[j];
      if (c >= r) {
        break;
      }
      int bc = dof2blk[c];
      if (bc != br) {
        adj[(size_t)br*words+(bc>>6)] |= 1ULL << (bc & 63);
        adj[(size_t)bc*words+(br>>6)] |= 1ULL << (br & 63);
      }
    }
  }
}


// compute minimum-degree DOF ordering on supernode blocks and adopt it if Cholesky flops drop
static void primalTryReorder(const mjModel* m, mjData* d, mjPrimalContext* ctx,
                             size_t cg_bytes, size_t loop_bytes) {
  int nv = ctx->nv, nefc = ctx->nefc;
  if (!m->nflex || nv < PRIMAL_MD_MINNV || nv > 3*PRIMAL_MD_MAXBLK || (!ctx->nS && nefc < 16)) {
    return;
  }
  int nb = primalDofBlocks(m, d, ctx, NULL, NULL, NULL);
  if (nb <= 4 || nb > PRIMAL_MD_MAXBLK) {
    return;
  }

  int words = (nb + 63) / 64;
  size_t perm_bytes = mj_stackBytes((size_t)nv * sizeof(int), _Alignof(int));
  size_t md_int_cnt = 10*(size_t)nb + (size_t)words + (size_t)nv;
  size_t md_bit_cnt = (size_t)(nb + 2) * (size_t)words;
  size_t md_scratch =
      mj_stackFrameBytes() +
      mj_stackBytes(md_int_cnt * sizeof(int), _Alignof(int)) +
      mj_stackBytes(md_bit_cnt * sizeof(uint64_t), _Alignof(uint64_t));
  if (mj_stackBytesAvailable(d) < perm_bytes + mjMAX(md_scratch, cg_bytes + loop_bytes)) {
    return;
  }

  int* perm = mjSTACKALLOC(d, nv, int);
  size_t nH_blk_upper = 0;
  size_t nL_perm = 0;
  mjtSize Lflops_nat = 0;
  mjtSize Lflops_perm = 0;
  int md_ok = 0;

  // build supernode block graph, count natural Cholesky flops, and compute block ordering
  mj_markStack(d);
  {
    int* md_ints       = mjSTACKALLOC(d, md_int_cnt, int);
    uint64_t* adj      = mjSTACKALLOC(d, md_bit_cnt, uint64_t);
    uint64_t* row_bits = adj + (size_t)nb*words;
    uint64_t* nz_bits  = row_bits + words;
    int* bstart        = md_ints;
    int* bsz           = bstart + nb;
    int* bperm         = bsz + nb;
    int* order         = bperm + nb;
    int* row_blks      = order + nb;
    int* deg_scratch   = row_blks + nb;
    int* dof2blk       = deg_scratch + 5*nb + words;

    primalDofBlocks(m, d, ctx, bstart, bsz, dof2blk);
    memset(adj, 0, md_bit_cnt * sizeof(uint64_t));

    // add undirected block edges from M, discrete metric S, and unique supernode rows of J
    addLowerBlockEdges(adj, words, nv, dof2blk, ctx->M_rowadr, ctx->M_rownnz, ctx->M_colind);
    if (ctx->nS) {
      addLowerBlockEdges(adj, words, nv, dof2blk, ctx->S_rowadr, ctx->S_rownnz, ctx->S_colind);
    }
    int has_dyn_edges = 0;
    for (int i=0; i < nefc; i++) {
      int adr = ctx->J_rowadr[i], nnz = ctx->J_rownnz[i];
      int k = 0, prev = -1;
      for (int j=0; j < nnz; j++) {
        int b = dof2blk[ctx->J_colind[adr+j]];
        if (b != prev) {
          row_blks[k++] = b;
          prev = b;
        }
      }
      if (k > 1) {
        int check_new = (i >= ctx->ne || k > 2);
        if (k <= 16) {
          for (int a=0; a < k; a++) {
            int ba = row_blks[a];
            uint64_t* aa = adj + (size_t)ba*words;
            for (int c=a+1; c < k; c++) {
              int bc = row_blks[c];
              uint64_t mask = 1ULL << (bc & 63);
              if (check_new && !(aa[bc>>6] & mask)) {
                has_dyn_edges = 1;
              }
              aa[bc>>6] |= mask;
              adj[(size_t)bc*words+(ba>>6)] |= 1ULL << (ba & 63);
            }
          }
        } else {
          if (check_new) {
            has_dyn_edges = 1;
          }
          memset(row_bits, 0, words * sizeof(uint64_t));
          for (int a=0; a < k; a++) {
            int ba = row_blks[a];
            row_bits[ba>>6] |= 1ULL << (ba & 63);
          }
          for (int a=0; a < k; a++) {
            int ba = row_blks[a];
            uint64_t* aa = adj + (size_t)ba*words;
            for (int w=0; w < words; w++) {
              aa[w] |= row_bits[w];
            }
            aa[ba>>6] &= ~(1ULL << (ba & 63));
          }
        }
      }
      if (ctx->J_rowsuper) {
        i += ctx->J_rowsuper[i];
      }
    }

    // count natural-order reverse-Cholesky flops via block elimination tree in O(nL_blk)
    int* parent = deg_scratch;
    int* flag   = parent + nb;
    int* wsum   = flag + nb;
    int fill_blks = 0;
    Lflops_nat = primalBlockElimFlops(nb, words, adj, bsz, NULL, NULL, parent, flag, wsum,
                                      &nH_blk_upper, NULL, &fill_blks);

    // reuse model-level efmC_perm when no dynamic inter-block constraint edges exist, else run MD
    if (fill_blks && Lflops_nat >= PRIMAL_MD_MINFLOP) {
      if (!has_dyn_edges && primalSeedModelPerm(m, d, ctx, nb, bstart, bsz, dof2blk, bperm)) {
        Lflops_perm = primalBlockElimFlops(nb, words, adj, bsz, bperm, order, parent, flag, wsum,
                                           NULL, &nL_perm, NULL);
        md_ok = (5 * Lflops_perm < 4 * Lflops_nat);
      }
      if (!md_ok) {
        md_ok = mju_minDegree(bperm, adj, nb, bsz, &nL_perm, &Lflops_perm, Lflops_nat,
                              deg_scratch, nz_bits);
      }
      if (md_ok) {
        for (int b=0; b < nb; b++) {
          order[bperm[b]] = b;
        }
        int cursor = 0;
        for (int pos=0; pos < nb; pos++) {
          int b = order[pos];
          int s0 = bstart[b], sv = bsz[b];
          for (int a=0; a < sv; a++) {
            perm[s0+a] = cursor++;
          }
        }
      }
    }
  }
  mj_freeStack(d);

  // require >= 20% flop reduction and absolute savings covering permutation overhead
  int nM = ctx->M_rowadr[nv-1] + ctx->M_rownnz[nv-1];
  int nJ = ctx->nJ;
  mjtSize saved = Lflops_nat - Lflops_perm;
  if (!md_ok || saved < PRIMAL_MD_MINSAVE || saved <= 16 * (mjtSize)(nJ + nM + ctx->nS)) {
    return;
  }

  // check stack space for permuted (HJ, HJT, HM), S scratch, H upper bound, and permuted L
  size_t nP_int = 2*(size_t)nJ + 5*(size_t)nv + (size_t)nM;
  size_t nP_num = 2*(size_t)nJ + (size_t)nM;
  size_t P_bytes =
      mj_stackBytes(nP_int * sizeof(int), _Alignof(int)) +
      mj_stackBytes(nP_num * sizeof(mjtNum), _Alignof(mjtNum));
  size_t S_scratch = ctx->nS ?
      (mj_stackFrameBytes() +
       mj_stackBytes((3*(size_t)nv + 1 + (size_t)ctx->nS) * sizeof(int), _Alignof(int)) +
       mj_stackBytes((size_t)ctx->nS * sizeof(mjtNum), _Alignof(mjtNum))) : 0;
  size_t J_scratch = nefc ?
      (mj_stackFrameBytes() +
       mj_stackBytes(((size_t)nv + (size_t)nefc) * sizeof(int), _Alignof(int))) : 0;
  size_t nH_cap = nH_blk_upper + (size_t)nM + (size_t)ctx->nS;
  size_t H_cap_bytes =
      mj_stackBytes(nH_cap * sizeof(mjtNum), _Alignof(mjtNum)) +
      mj_stackBytes(2 * nH_cap * sizeof(int), _Alignof(int));
  size_t nLp_int = 3*nL_perm + 2*(size_t)nv;
  size_t nLp_num = (ctx->is_elliptic || ctx->has_capstan) ? 2*nL_perm : nL_perm;
  size_t Lp_bytes =
      mj_stackBytes(nLp_int * sizeof(int), _Alignof(int)) +
      mj_stackBytes(nLp_num * sizeof(mjtNum), _Alignof(mjtNum));
  size_t chol_count_bytes =
      mj_stackFrameBytes() + 2 * mj_stackBytes((size_t)nv * sizeof(int), _Alignof(int));
  size_t chol_fill_bytes =
      mj_stackFrameBytes() + 3 * mj_stackBytes((size_t)nv * sizeof(int), _Alignof(int));
  size_t after_H = mjMAX(cg_bytes + mjMAX(chol_count_bytes, loop_bytes),
                         Lp_bytes + mjMAX(chol_fill_bytes, loop_bytes));
  size_t after_P = mjMAX(mjMAX(S_scratch, J_scratch), H_cap_bytes + after_H);
  if (mj_stackBytesAvailable(d) < P_bytes + mjMAX(after_P, cg_bytes + loop_bytes)) {
    return;
  }

  int* P_int = mjSTACKALLOC(d, nP_int, int);
  mjtNum* P_num = mjSTACKALLOC(d, nP_num, mjtNum);
  ctx->perm         = perm;
  ctx->HJ_colind    = P_int;  P_int += nJ;
  ctx->HJT_rownnz   = P_int;  P_int += nv;
  ctx->HJT_rowadr   = P_int;  P_int += nv;
  ctx->HJT_rowsuper = P_int;  P_int += nv;
  ctx->HJT_colind   = P_int;  P_int += nJ;
  ctx->HM_rownnz    = P_int;  P_int += nv;
  ctx->HM_rowadr    = P_int;  P_int += nv;
  ctx->HM_colind    = P_int;
  ctx->HJ           = P_num;  P_num += nJ;
  ctx->HJT          = P_num;  P_num += nJ;
  ctx->HM           = P_num;

  // permute rows of JT into HJT and scatter into sorted HJ in a single pass
  if (nefc) {
    mj_markStack(d);
    int* scratch = mjSTACKALLOC(d, nv + nefc, int);
    int* invperm = scratch;
    int* hj_pos = scratch + nv;
    for (int r=0; r < nv; r++) {
      invperm[perm[r]] = r;
    }
    mju_copyInt(hj_pos, ctx->J_rowadr, nefc);

    int hjt_adr = 0;
    for (int r=0; r < nv; r++) {
      int r_old = invperm[r];
      int nnz = ctx->JT_rownnz[r_old];
      int src_adr = ctx->JT_rowadr[r_old];
      ctx->HJT_rownnz[r] = nnz;
      ctx->HJT_rowadr[r] = hjt_adr;
      const int* restrict src_col = ctx->JT_colind + src_adr;
      const mjtNum* restrict src_val = ctx->JT + src_adr;
      int* restrict dst_col = ctx->HJT_colind + hjt_adr;
      mjtNum* restrict dst_val = ctx->HJT + hjt_adr;
      for (int k=0; k < nnz; k++) {
        int i = src_col[k];
        mjtNum v = src_val[k];
        dst_col[k] = i;
        dst_val[k] = v;
        int w = hj_pos[i]++;
        ctx->HJ_colind[w] = r;
        ctx->HJ[w] = v;
      }
      hjt_adr += nnz;
    }

    ctx->HJT_rowsuper[nv-1] = 0;
    for (int r=nv-2; r >= 0; r--) {
      int match = 0;
      int r_old = invperm[r];
      if (invperm[r+1] == r_old + 1) {
        match = (ctx->JT_rowsuper[r_old] > 0);
      } else if (ctx->HJT_rownnz[r] == ctx->HJT_rownnz[r+1]) {
        int nnz = ctx->HJT_rownnz[r];
        const int* c0 = ctx->HJT_colind + ctx->HJT_rowadr[r];
        const int* c1 = ctx->HJT_colind + ctx->HJT_rowadr[r+1];
        match = (nnz == 0 || mju_compare(c0, c1, nnz));
      }
      ctx->HJT_rowsuper[r] = match ? ctx->HJT_rowsuper[r+1] + 1 : 0;
    }
    mj_freeStack(d);
  } else {
    mju_zeroInt(ctx->HJT_rownnz, nv);
    mju_zeroInt(ctx->HJT_rowadr, nv);
    mju_zeroInt(ctx->HJT_rowsuper, nv);
  }

  // permute lower-triangular M and discrete metric S
  mju_permuteLowerCSR(nv, perm, ctx->HM_rownnz, ctx->HM_rowadr, ctx->HM_colind, ctx->HM,
                      ctx->M_rownnz, ctx->M_rowadr, ctx->M_colind, ctx->M);
  if (ctx->nS) {
    // O(nv + nS) zero-sort in-place permutation: bucket (w, val) by u = min(pr, pc) into
    // tmp, then traverse u ascending so each row w receives strictly sorted column indices
    mj_markStack(d);
    size_t nSp_int = 3*(size_t)nv + 1 + (size_t)ctx->nS;
    int* Sp_int = mjSTACKALLOC(d, nSp_int, int);
    mjtNum* restrict tmp_val = mjSTACKALLOC(d, ctx->nS, mjtNum);
    int* restrict col_adr = Sp_int;
    int* restrict col_pos = col_adr + nv + 1;
    int* restrict row_cnt = col_pos + nv;
    int* restrict tmp_row = row_cnt + nv;
    int* restrict S_rownnz = ctx->S_rownnz;
    int* restrict S_rowadr = ctx->S_rowadr;
    int* restrict S_colind = ctx->S_colind;
    mjtNum* restrict S_val = ctx->S_val;
    mju_zeroInt(col_pos, nv);
    mju_zeroInt(row_cnt, nv);
    for (int r=0; r < nv; r++) {
      int pr = perm[r];
      int start = S_rowadr[r], end = start + S_rownnz[r];
      for (int j=start; j < end; j++) {
        int pc = perm[S_colind[j]];
        int u = pr < pc ? pr : pc;
        int w = pr < pc ? pc : pr;
        col_pos[u]++;
        row_cnt[w]++;
      }
    }
    int cadr = 0;
    for (int u=0; u < nv; u++) {
      col_adr[u] = cadr;
      int cn = col_pos[u];
      col_pos[u] = cadr;
      cadr += cn;
    }
    col_adr[nv] = cadr;
    for (int r=0; r < nv; r++) {
      int pr = perm[r];
      int start = S_rowadr[r], end = start + S_rownnz[r];
      for (int j=start; j < end; j++) {
        int pc = perm[S_colind[j]];
        int u = pr < pc ? pr : pc;
        int w = pr < pc ? pc : pr;
        int slot = col_pos[u]++;
        tmp_row[slot] = w;
        tmp_val[slot] = S_val[j];
      }
    }
    int* row_pos = col_pos;
    int radr = 0;
    for (int w=0; w < nv; w++) {
      int rn = row_cnt[w];
      S_rownnz[w] = rn;
      S_rowadr[w] = radr;
      row_pos[w] = radr;
      radr += rn;
    }
    for (int u=0; u < nv; u++) {
      int start = col_adr[u], end = col_adr[u+1];
      for (int j=start; j < end; j++) {
        int w = tmp_row[j];
        int slot = row_pos[w]++;
        S_colind[slot] = u;
        S_val[slot] = tmp_val[j];
      }
    }
    mj_freeStack(d);
  }
}


// allocate and compute Hessian given efc_state; return 1 on success, 0 if arena is exhausted
//  mj_{mark/free}Stack in caller function!
static int MakeHessian(const mjModel* m, mjData* d, mjPrimalContext* ctx) {
  int nv = ctx->nv, nefc = ctx->nefc;

  // default Hessian inputs to natural DOF order
  ctx->perm         = NULL;
  ctx->HJ_colind    = ctx->J_colind;
  ctx->HJ           = ctx->J;
  ctx->HJT_rownnz   = ctx->JT_rownnz;
  ctx->HJT_rowadr   = ctx->JT_rowadr;
  ctx->HJT_rowsuper = ctx->JT_rowsuper;
  ctx->HJT_colind   = ctx->JT_colind;
  ctx->HJT          = ctx->JT;
  ctx->HM_rownnz    = ctx->M_rownnz;
  ctx->HM_rowadr    = ctx->M_rowadr;
  ctx->HM_colind    = ctx->M_colind;
  ctx->HM           = ctx->M;

  // per-iteration scratch needed by the solver main loop after MakeHessian returns
  size_t cg_bytes =
      ctx->LTJ ? 0 : mj_stackBytes(2 * (size_t)nv * sizeof(mjtNum), _Alignof(mjtNum));
  size_t loop_bytes = primalLoopScratchBytes(ctx, d);

  // compute constraint inertia
  for (int i=0; i < nefc; i++) {
    ctx->D[i] = ctx->efc_state[i] == mjCNSTRSTATE_QUADRATIC ? ctx->efc_D[i] : 0;
  }

  // discrete metric: build the lower-triangle view of S for merging into H
  ctx->nS = 0;
  if (ctx->flg_metric) {
    size_t metric_bytes = mj_effLowerScratch(nv, ctx->S_nr1, ctx->S_nR);
    if (mj_stackBytesAvailable(d) < mjMAX(metric_bytes, cg_bytes + loop_bytes)) {
      mj_warning(d, mjWARN_CNSTRFULL, d->narena);
      return 0;
    }
    ctx->nS = mj_effLower(ctx->fm, d, ctx->island, /*flg_addM=*/0,
                          ctx->S_nr1, ctx->S_nR, ctx->S_conK,
                          ctx->S_rownnz, ctx->S_rowadr, ctx->S_colind, ctx->S_val);
  }

  // sparse
  if (ctx->is_sparse) {
    if (mj_stackBytesAvailable(d) < cg_bytes + loop_bytes) {
      mj_warning(d, mjWARN_CNSTRFULL, d->narena);
      return 0;
    }

    // adopt supernode minimum-degree ordering when it substantially reduces Cholesky flops
    primalTryReorder(m, d, ctx, cg_bytes, loop_bytes);

    // count Hessian nonzeros, initialize rowadr, rownnz
    ctx->nH = mju_sqrMatTDSparseSymbolic(
        ctx->H_rownnz, ctx->H_rowadr, NULL, NULL,
        nefc, nv, ctx->J_rownnz, ctx->J_rowadr, ctx->HJ_colind, ctx->J_rowsuper,
        ctx->HJT_rownnz, ctx->HJT_rowadr, ctx->HJT_colind, ctx->HJT_rowsuper, d);

    // add M nonzeros to Hessian total (unavoidable overcounting since H_colind is still unknown)
    ctx->nH += ctx->HM_rowadr[nv-1] + ctx->HM_rownnz[nv-1];

    // add discrete-metric nonzeros
    ctx->nH += ctx->nS;

    // check stack space for H, H_colind, HT_colind plus symbolic Cholesky counting scratch
    size_t H_bytes =
        mj_stackBytes((size_t)ctx->nH * sizeof(mjtNum), _Alignof(mjtNum)) +
        mj_stackBytes(2 * (size_t)ctx->nH * sizeof(int), _Alignof(int));
    size_t chol_count_bytes =
        mj_stackFrameBytes() + 2 * mj_stackBytes((size_t)nv * sizeof(int), _Alignof(int));
    if (mj_stackBytesAvailable(d) < H_bytes + cg_bytes + mjMAX(chol_count_bytes, loop_bytes)) {
      mj_warning(d, mjWARN_CNSTRFULL, d->narena);
      return 0;
    }

    // nH is known: allocate H, H_colind, HT_colind
    ctx->H          = mjSTACKALLOC(d, ctx->nH, mjtNum);
    int* H_intblock = mjSTACKALLOC(d, 2*ctx->nH, int);
    ctx->H_colind   = H_intblock;
    ctx->HT_colind  = H_intblock + ctx->nH;

    // shift H row addresses to make room for M and the discrete metric
    int shift = 0;
    for (int r=0; r < nv-1; r++) {
      shift += ctx->HM_rownnz[r] + (ctx->nS ? ctx->S_rownnz[r] : 0);
      ctx->H_rowadr[r+1] += shift;
    }

    // compute H = J'*D*J: symbolic phase
    mju_sqrMatTDSparseSymbolic(
        ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, NULL,
        nefc, nv, ctx->J_rownnz, ctx->J_rowadr, ctx->HJ_colind, ctx->J_rowsuper,
        ctx->HJT_rownnz, ctx->HJT_rowadr, ctx->HJT_colind, ctx->HJT_rowsuper, d);

    // compute H = J'*D*J: numeric phase
    mju_sqrMatTDSparseNumeric(
        ctx->H, nv, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, NULL,
        ctx->HJ, ctx->J_rownnz, ctx->J_rowadr, ctx->HJ_colind,
        ctx->HJT, ctx->HJT_rownnz, ctx->HJT_rowadr, ctx->HJT_colind,
        ctx->HJT_rowsuper, ctx->D, d);

    // add mass matrix: H = J'*D*J + M
    mju_addToMatSparse(ctx->H, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, nv,
                       ctx->HM, ctx->HM_rownnz, ctx->HM_rowadr, ctx->HM_colind);

    // add discrete metric: H = J'*D*J + Mtilde
    if (ctx->nS) {
      mju_addToMatSparse(ctx->H, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, nv,
                         ctx->S_val, ctx->S_rownnz, ctx->S_rowadr, ctx->S_colind);
    }

    // compute H' sparse structure (upper triangle, required for symbolic Cholesky)
    mju_transposeSparse(NULL, NULL, nv, nv, ctx->HT_rownnz, ctx->HT_rowadr, ctx->HT_colind, NULL,
                        ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, NULL);

    // count total and row non-zeros of reverse-Cholesky factors L and LT
    ctx->nL = mju_cholFactorSymbolic(NULL, ctx->L_rownnz, ctx->L_rowadr, NULL,
                                     ctx->LT_rownnz, ctx->LT_rowadr, NULL, NULL,
                                     ctx->HT_rownnz, ctx->HT_rowadr, ctx->HT_colind,
                                     nv, d);

    // nL is known: check stack space, then allocate L_colind, LT_colind, LT_map, L, Lcone
    // L_colind + LT_colind + LT_map + pathcost + L_super
    int has_cone = ctx->is_elliptic || ctx->has_capstan;
    size_t nL_int = 3*(size_t)ctx->nL + 2*(size_t)nv;
    size_t nL_num = has_cone ? 2*(size_t)ctx->nL : (size_t)ctx->nL;  // L + Lcone
    size_t L_bytes =
        mj_stackBytes(nL_int * sizeof(int), _Alignof(int)) +
        mj_stackBytes(nL_num * sizeof(mjtNum), _Alignof(mjtNum));
    size_t chol_fill_bytes =
        mj_stackFrameBytes() + 3 * mj_stackBytes((size_t)nv * sizeof(int), _Alignof(int));
    if (mj_stackBytesAvailable(d) < L_bytes + mjMAX(chol_fill_bytes, loop_bytes)) {
      mj_warning(d, mjWARN_CNSTRFULL, d->narena);
      return 0;
    }
    int* L_intblock    = mjSTACKALLOC(d, nL_int, int);
    mjtNum* L_numblock = mjSTACKALLOC(d, nL_num, mjtNum);
    ctx->L_colind      = L_intblock;
    ctx->LT_colind     = L_intblock + ctx->nL;
    ctx->LT_map        = L_intblock + 2*ctx->nL;
    ctx->pathcost      = L_intblock + 3*ctx->nL;
    ctx->L_super       = L_intblock + 3*ctx->nL + nv;
    ctx->L             = L_numblock;
    ctx->Lcone         = has_cone ? L_numblock + ctx->nL : NULL;

    // symbolic Cholesky: populate L_colind and LT structures
    mju_cholFactorSymbolic(ctx->L_colind, ctx->L_rownnz, ctx->L_rowadr,
                           ctx->LT_colind, ctx->LT_rownnz, ctx->LT_rowadr, ctx->LT_map,
                           ctx->L_super, ctx->HT_rownnz, ctx->HT_rowadr, ctx->HT_colind,
                           nv, d);

    // fold gate inputs, fixed for the solve since the L pattern is fixed:
    // pathcost[r] totals the L row nonzeros along the reverse-etree path from
    // row r (parent(r) = largest off-diagonal column of L row r), the cost of
    // a rank-1 update starting at column r; Lflops totals squared row nonzeros
    ctx->Lflops = 0;
    for (int r=0; r < nv; r++) {
      int nnz = ctx->L_rownnz[r];
      int parent = nnz >= 2 ? ctx->L_colind[ctx->L_rowadr[r]+nnz-2] : -1;
      ctx->pathcost[r] = nnz + (parent >= 0 ? ctx->pathcost[parent] : 0);
      ctx->Lflops += (mjtSize)nnz * nnz;
    }
  }

  // dense
  else {
    // compute H = M + J'*D*J (into H for elliptic cones, directly into L otherwise)
    mjtNum* target = ctx->H ? ctx->H : ctx->L;
    mju_sqrMatTD_impl(target, ctx->J, ctx->D, nefc, nv, /*flg_upper=*/ 0);
    mju_addToSymSparse(target, ctx->M, ctx->nv,
                       ctx->M_rownnz, ctx->M_rowadr, ctx->M_colind,
                       /*flg_upper=*/ 0);

    // add discrete metric (the view is lower+diagonal by construction)
    if (ctx->nS) {
      mju_addToSymSparse(target, ctx->S_val, nv,
                         ctx->S_rownnz, ctx->S_rowadr, ctx->S_colind,
                         /*flg_upper=*/ 0);
    }

    // sum_{r=0}^{nv-1} (r+1)^2 = 2x dense Cholesky MAC count (matches sparse Lflops)
    ctx->Lflops = (mjtSize)nv * (nv + 1) * (2*nv + 1) / 6;
  }

  return 1;
}


// forward declarations (for readability)
static void HessianCone(mjData* d, mjPrimalContext* ctx);
static void HessianConeUpdate(mjData* d, mjPrimalContext* ctx);
static int HessianConeFold(mjData* d, mjPrimalContext* ctx, mjtSize cost_L);


// compute rank-(dim-1) factor V of elliptic cone Hessian H = V'*V; return number of rows
static int primalConeFactor(mjtNum V[30], const mjContact* con, mjtNum D0, const mjtNum* jar) {
  int dim = con->dim;
  int m = dim - 1;
  mjtNum mu = con->mu;
  const mjtNum* friction = con->friction;

  // ray coordinates u = diag(mu, friction) * jar
  mjtNum N = jar[0] * mu;
  mjtNum u[5];
  for (int j=0; j < m; j++) {
    u[j] = jar[j+1] * friction[j];
  }

  // tangential norm and cone scaling
  mjtNum T = mju_norm(u, m);
  mjtNum Dm = D0 / (mu*mu * (1 + mu*mu));
  if (T <= 0 || Dm <= 0) {
    return 0;
  }
  mjtNum sqrtDm = mju_sqrt(Dm);
  for (int j=0; j < m; j++) {
    u[j] /= T;
  }

  // row 0: sqrt(Dm) * mu * (1, -u .* friction)
  mjtNum w0 = sqrtDm * mu;
  V[0] = w0;
  for (int j=0; j < m; j++) {
    V[j+1] = -w0 * u[j] * friction[j];
  }

  // rows 1..m-1: tangential curvature
  mjtNum s = mu*mu - mu*(N/T);
  if (s <= 0) {
    return 1;
  }
  mjtNum wt = sqrtDm * mju_sqrt(s);
  if (m == 2) {
    V[3] = 0;
    V[4] = -wt * u[1] * friction[0];
    V[5] =  wt * u[0] * friction[1];
    return 2;
  }

  // dim == 4 or 6: Householder reflector I - 2*(u*u')/(u'*u)
  u[0] += (u[0] >= 0 ? 1 : -1);
  mjtNum inv_uu = 2 / mju_dot(u, u, m);
  for (int k=1; k < m; k++) {
    mjtNum scale = inv_uu * u[k];
    mjtNum* row = V + k*dim;
    row[0] = 0;
    for (int j=0; j < m; j++) {
      row[j+1] = wt * ((j == k) - scale*u[j]) * friction[j];
    }
  }
  return m;
}


// compute res (nrow x nc) = V (nrow x dim) * J (dim x nc, stride jstride),
// indexing J at cols[k] when cols != NULL (otherwise k); when !full, uses V[r*dim] == 0 for r > 0;
// mjALWAYS_INLINE constant-folds cols and fuses condim=3,6; full selects general V at runtime
static mjALWAYS_INLINE void primalConeMulJ(mjtNum* restrict res, const mjtNum* restrict V,
                                           const mjtNum* restrict J, int nrow, int dim,
                                           int nc, int jstride, const int* restrict cols,
                                           int full) {
  if (!full && dim == 3 && nrow == 2) {
    const mjtNum* restrict j0 = J, * restrict j1 = J + jstride, * restrict j2 = J + 2*jstride;
    mjtNum* restrict l0 = res, * restrict l1 = res + nc;
    mjtNum v00 = V[0], v01 = V[1], v02 = V[2], v11 = V[4], v12 = V[5];
    for (int k=0; k < nc; k++) {
      int col = cols ? cols[k] : k;
      mjtNum x1 = j1[col], x2 = j2[col];
      l0[k] = v00*j0[col] + v01*x1 + v02*x2;
      l1[k] =               v11*x1 + v12*x2;
    }
  } else if (!full && dim == 6 && nrow == 5) {
    const mjtNum* restrict j0 = J,             * restrict j1 = J + jstride;
    const mjtNum* restrict j2 = J + 2*jstride, * restrict j3 = J + 3*jstride;
    const mjtNum* restrict j4 = J + 4*jstride, * restrict j5 = J + 5*jstride;
    mjtNum* restrict l0 = res,        * restrict l1 = res + nc;
    mjtNum* restrict l2 = res + 2*nc, * restrict l3 = res + 3*nc;
    mjtNum* restrict l4 = res + 4*nc;
    for (int k=0; k < nc; k++) {
      int col = cols ? cols[k] : k;
      mjtNum x0 = j0[col], x1 = j1[col], x2 = j2[col],
             x3 = j3[col], x4 = j4[col], x5 = j5[col];
      l0[k] = V[0]*x0 + V[1]*x1  + V[2]*x2  + V[3]*x3  + V[4]*x4  + V[5]*x5;
      l1[k] =           V[7]*x1  + V[8]*x2  + V[9]*x3  + V[10]*x4 + V[11]*x5;
      l2[k] =           V[13]*x1 + V[14]*x2 + V[15]*x3 + V[16]*x4 + V[17]*x5;
      l3[k] =           V[19]*x1 + V[20]*x2 + V[21]*x3 + V[22]*x4 + V[23]*x5;
      l4[k] =           V[25]*x1 + V[26]*x2 + V[27]*x3 + V[28]*x4 + V[29]*x5;
    }
  } else if (!cols) {
    for (int r=0; r < nrow; r++) {
      const mjtNum* v = V + r*dim;
      int c0 = full ? 0 : (r > 0);
      mju_scl(res + r*nc, J + c0*jstride, v[c0], nc);
      for (int c=c0+1; c < dim; c++) {
        mju_addToScl(res + r*nc, J + c*jstride, v[c], nc);
      }
    }
  } else {
    for (int k=0; k < nc; k++) {
      int col = cols[k];
      for (int r=0; r < nrow; r++) {
        const mjtNum* v = V + r*dim;
        int c0 = full ? 0 : (r > 0);
        mjtNum s = v[c0] * J[c0*jstride+col];
        for (int c=c0+1; c < dim; c++) {
          s += v[c] * J[c*jstride+col];
        }
        res[r*nc+k] = s;
      }
    }
  }
}


// add scl * val' * val (lower triangle) into sparse symmetric matrix H
static void primalAddRowOuterSparse(mjtNum* restrict H, const int* restrict H_rownnz,
                                    const int* restrict H_rowadr, const int* restrict H_colind,
                                    int nnz, const int* restrict cols, const mjtNum* restrict val,
                                    mjtNum scl) {
  for (int a=0; a < nnz; a++) {
    mjtNum va = scl * val[a];
    if (!va) {
      continue;
    }
    int r = cols[a], adr = H_rowadr[r], hnnz = H_rownnz[r];
    const int* restrict hcol = H_colind + adr;
    mjtNum* restrict hval = H + adr;
    mjtNum4 vva = v4_splat(va);
    int k = 0, b = 0;
    while (b <= a) {
      // suffix pigeonhole: H is lower-triangular with full diagonal (hcol[hnnz-1] == cols[a]),
      // so hcol[hnnz-1-(a-b)] == cols[b] implies cols[b..a] is a contiguous suffix of hcol
      int suf = hnnz - 1 - (a - b);
      if (hcol[suf] == cols[b]) {
        mjtNum* restrict dst = hval + suf;
        for (; b+4 <= a+1; b += 4, dst += 4) {
          v4_store(dst, v4_add(v4_load(dst), v4_mul(vva, v4_load(val+b))));
        }
        for (; b <= a; b++, dst++) {
          *dst += va * val[b];
        }
        break;
      }

      // advance k in hcol to match cols[b]
      int cb = cols[b];
      while (hcol[k] < cb) {
        k++;
      }

      // 4-wide pigeonhole: hcol[k]==cols[b] and hcol[k+3]==cols[b+3] => 4 contiguous matches
      if (b+3 <= a && hcol[k+3] == cols[b+3]) {
        do {
          v4_store(hval+k, v4_add(v4_load(hval+k), v4_mul(vva, v4_load(val+b))));
          b += 4;
          k += 4;
        } while (b+3 <= a && hcol[k] == cols[b] && hcol[k+3] == cols[b+3]);
      } else {
        hval[k] += va * val[b];
        b++;
        k++;
      }
    }
  }
}


// 4-wide dot product of column block b..b+3 of LTJ (nrow x nnz) with splatted vla[0..nrow-1]
// scalar equivalent: sum_{c=0}^{nrow-1} la[c] * LTJ[c*nnz+b+lane]
static mjALWAYS_INLINE mjtNum4 primalConeDot4(const mjtNum4* vla, const mjtNum* restrict LTJ,
                                              int nrow, int nnz, int b) {
  mjtNum4 vs = v4_mul(vla[0], v4_load(LTJ+b));
  for (int c=1; c < nrow; c++) {
    vs = v4_add(vs, v4_mul(vla[c], v4_load(LTJ+c*nnz+b)));
  }
  return vs;
}


// scalar dot product of column b of LTJ (nrow x nnz) with la[0..nrow-1]
static mjALWAYS_INLINE mjtNum primalConeDot1(const mjtNum* la, const mjtNum* restrict LTJ,
                                             int nrow, int nnz, int b) {
  mjtNum s = la[0]*LTJ[b];
  for (int c=1; c < nrow; c++) {
    s += la[c]*LTJ[c*nnz+b];
  }
  return s;
}


// mjMAXCAPBEND also sizes scratch for elliptic cones (condim <= 6, factor nrow <= 5, 30 entries)
_Static_assert(mjMAXCAPBEND >= 5 && mjMAXCAPBEND*mjMAXCAPBEND >= 30,
               "mjMAXCAPBEND-sized scratch must hold elliptic cone factor");


// add LTJ' * LTJ (nrow x nnz, nrow in 1..mjMAXCAPBEND, lower triangle) into sparse symmetric H
static mjALWAYS_INLINE void primalAddConeOuterSparseN(
    mjtNum* restrict H, const int* restrict H_rownnz, const int* restrict H_rowadr,
    const int* restrict H_colind, int nnz, const int* restrict cols,
    const mjtNum* restrict LTJ, int nrow) {
  for (int a=0; a < nnz; a++) {
    int r = cols[a], adr = H_rowadr[r], hnnz = H_rownnz[r];
    const int* restrict hcol = H_colind + adr;
    mjtNum* restrict hval = H + adr;
    mjtNum la[mjMAXCAPBEND];
    mjtNum4 vla[mjMAXCAPBEND];
    for (int c=0; c < nrow; c++) {
      la[c] = LTJ[c*nnz+a];
      vla[c] = v4_splat(la[c]);
    }
    int k = 0, b = 0;
    while (b <= a) {
      // suffix pigeonhole: if hcol[hnnz-1-(a-b)] == cols[b], cols[b..a] is contiguous suffix
      int suf = hnnz - 1 - (a - b);
      if (hcol[suf] == cols[b]) {
        mjtNum* restrict dst = hval + suf;
        for (; b+4 <= a+1; b += 4, dst += 4) {
          v4_store(dst, v4_add(v4_load(dst), primalConeDot4(vla, LTJ, nrow, nnz, b)));
        }
        for (; b <= a; b++, dst++) {
          *dst += primalConeDot1(la, LTJ, nrow, nnz, b);
        }
        break;
      }

      // advance k in hcol to match cols[b]
      int cb = cols[b];
      while (hcol[k] < cb) {
        k++;
      }

      // 4-wide pigeonhole: hcol[k]==cols[b] and hcol[k+3]==cols[b+3] => 4 contiguous matches
      if (b+3 <= a && hcol[k+3] == cols[b+3]) {
        do {
          v4_store(hval+k, v4_add(v4_load(hval+k), primalConeDot4(vla, LTJ, nrow, nnz, b)));
          b += 4;
          k += 4;
        } while (b+3 <= a && hcol[k] == cols[b] && hcol[k+3] == cols[b+3]);
      } else {
        hval[k] += primalConeDot1(la, LTJ, nrow, nnz, b);
        b++;
        k++;
      }
    }
  }
}


// add LTJ' * LTJ (nrow x nnz, lower triangle) into sparse symmetric matrix H
static void primalAddConeOuterSparse(mjtNum* restrict H, const int* restrict H_rownnz,
                                     const int* restrict H_rowadr, const int* restrict H_colind,
                                     int nrow, int nnz, const int* restrict cols,
                                     const mjtNum* restrict LTJ) {
  // specialize compile-time nrow for condim = 3, 6, 4 elliptic cones
  if (nrow == 2) {
    primalAddConeOuterSparseN(H, H_rownnz, H_rowadr, H_colind, nnz, cols, LTJ, 2);
  } else if (nrow == 5) {
    primalAddConeOuterSparseN(H, H_rownnz, H_rowadr, H_colind, nnz, cols, LTJ, 5);
  } else if (nrow == 3) {
    primalAddConeOuterSparseN(H, H_rownnz, H_rowadr, H_colind, nnz, cols, LTJ, 3);
  } else {
    primalAddConeOuterSparseN(H, H_rownnz, H_rowadr, H_colind, nnz, cols, LTJ, nrow);
  }
}


// add scl * row' * row (lower triangle) into dense symmetric matrix H (nv x nv)
static void primalAddRowOuterDense(mjtNum* restrict H, const mjtNum* restrict row,
                                   mjtNum scl, int nv) {
  int lo = -1;
  for (int r=0; r < nv; r++) {
    if (row[r]) {
      if (lo < 0) {
        lo = r;
      }
      mju_addToScl(H + r*nv + lo, row + lo, scl*row[r], r - lo + 1);
    }
  }
}


// add lower triangle of LTJ'*LTJ (nrow x nnz, nrow in 1..mjMAXCAPBEND) into dense H (nv x nv)
//  when cols != NULL, scatter through cols[0..nnz-1] using 4-wide SIMD on contiguous runs
static mjALWAYS_INLINE void primalAddConeOuterDenseN(
    mjtNum* restrict H, const mjtNum* restrict LTJ, int nnz, int nv,
    int lo, const int* restrict cols, int nrow) {
  for (int a=0; a < nnz; a++) {
    mjtNum la[mjMAXCAPBEND];
    mjtNum4 vla[mjMAXCAPBEND];
    for (int c=0; c < nrow; c++) {
      la[c] = LTJ[c*nnz+a];
      vla[c] = v4_splat(la[c]);
    }
    if (!cols) {
      // contiguous columns [lo..lo+nnz-1]
      mjtNum* restrict dst = H + (lo+a)*nv + lo;
      int b = 0;
      for (; b+4 <= a+1; b += 4, dst += 4) {
        v4_store(dst, v4_add(v4_load(dst), primalConeDot4(vla, LTJ, nrow, nnz, b)));
      }
      for (; b <= a; b++, dst++) {
        *dst += primalConeDot1(la, LTJ, nrow, nnz, b);
      }
    } else {
      // non-contiguous columns: 4-wide SIMD on contiguous runs
      mjtNum* restrict dst = H + cols[a]*nv;
      int b = 0;
      while (b <= a) {
        int cb = cols[b];
        if (b+3 <= a && cols[b+3] == cb+3) {
          do {
            v4_store(dst+cb, v4_add(v4_load(dst+cb), primalConeDot4(vla, LTJ, nrow, nnz, b)));
            b += 4;
            cb += 4;
          } while (b+3 <= a && cols[b] == cb && cols[b+3] == cb+3);
        } else {
          dst[cb] += primalConeDot1(la, LTJ, nrow, nnz, b);
          b++;
        }
      }
    }
  }
}


// add (V*J)' * (V*J) (lower triangle) into dense symmetric matrix H (nv x nv)
static void primalAddConeOuterDense(mjtNum* restrict H, const mjtNum* restrict J,
                                    const mjtNum* restrict V, int nrow, int dim, int nv,
                                    mjtNum* restrict LTJ, int* restrict cols, int full) {
  // collect nonzero columns across the contact's dim Jacobian rows
  int nnz = 0;
  if (dim == 3) {
    // common dim=3 contact fast path
    const mjtNum* restrict j0 = J, * restrict j1 = J + nv, * restrict j2 = J + 2*nv;
    for (int k=0; k < nv; k++) {
      if (j0[k] || j1[k] || j2[k]) {
        cols[nnz++] = k;
      }
    }
  } else {
    for (int k=0; k < nv; k++) {
      for (int c=0; c < dim; c++) {
        if (J[c*nv+k]) {
          cols[nnz++] = k;
          break;
        }
      }
    }
  }
  if (!nnz) {
    return;
  }

  // compute compact LTJ (nrow x nnz) = V * J[:, cols] and add lower triangle of LTJ' * LTJ into H
  int lo = cols[0];
  int contiguous = (cols[nnz-1] - lo + 1 == nnz);
  const int* scols = contiguous ? NULL : cols;
  if (contiguous) {
    primalConeMulJ(LTJ, V, J + lo, nrow, dim, nnz, nv, NULL, full);
  } else {
    primalConeMulJ(LTJ, V, J, nrow, dim, nnz, nv, cols, full);
  }
  // specialize compile-time nrow for condim = 3, 6, 4 elliptic cones
  if (nrow == 2) {
    primalAddConeOuterDenseN(H, LTJ, nnz, nv, lo, scols, 2);
  } else if (nrow == 5) {
    primalAddConeOuterDenseN(H, LTJ, nnz, nv, lo, scols, 5);
  } else if (nrow == 3) {
    primalAddConeOuterDenseN(H, LTJ, nnz, nv, lo, scols, 3);
  } else {
    primalAddConeOuterDenseN(H, LTJ, nnz, nv, lo, scols, nrow);
  }
}


// factorize Hessian H into L (dense allows H == L for in-place); return rank
static int primalFactorH(const mjPrimalContext* ctx, mjtNum* L, const mjtNum* H) {
  if (ctx->is_sparse) {
    int* scratch = (int*)ctx->cholscratch;
    return mju_cholFactorNumeric(
        L, ctx->nv, mjMINVAL,
        ctx->L_rownnz, ctx->L_rowadr, ctx->L_colind,
        ctx->LT_rownnz, ctx->LT_rowadr, ctx->LT_colind, ctx->LT_map, ctx->L_super,
        H, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, scratch);
  } else {
    if (H != L) {
      mju_copy(L, H, ctx->nH);
    }
    return mju_cholFactor(L, ctx->nv, mjMINVAL);
  }
}


// rank-1 Cholesky update flop estimate for row i (or nrows consecutive rows in dense mode)
static mjtSize primalRowUpdateCost(const mjPrimalContext* ctx, int i, int nrows) {
  if (ctx->is_sparse) {
    int nnz = ctx->J_rownnz[i];
    return nnz > 0 ? ctx->pathcost[ctx->HJ_colind[ctx->J_rowadr[i]+nnz-1]] : 0;
  }
  int nv = ctx->nv;
  const mjtNum* J = ctx->J + i*nv;
  for (int k=0; k < nv; k++) {
    for (int r=0; r < nrows; r++) {
      if (J[r*nv+k]) {
        mjtSize rem = nv - k;
        return rem * (rem + 1) / 2;
      }
    }
  }
  return 0;
}


// factorize Hessian: L = chol(H), maybe (re)compute H given efc_state
static void FactorizeHessian(mjData* d, mjPrimalContext* ctx, int flg_recompute) {
  int nv = ctx->nv, nefc = ctx->nefc;

  // maybe recompute H = Mtilde + J'*D*J
  if (flg_recompute) {
    for (int i=0; i < nefc; i++) {
      ctx->D[i] = ctx->efc_state[i] == mjCNSTRSTATE_QUADRATIC ? ctx->efc_D[i] : 0;
    }

    // sparse (sparsity pattern already in H_rownnz, H_rowadr, H_colind)
    if (ctx->is_sparse) {
      // compute H = J'*D*J: numeric phase
      mju_sqrMatTDSparseNumeric(
          ctx->H, nv, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, NULL,
          ctx->HJ, ctx->J_rownnz, ctx->J_rowadr, ctx->HJ_colind,
          ctx->HJT, ctx->HJT_rownnz, ctx->HJT_rowadr, ctx->HJT_colind,
          ctx->HJT_rowsuper, ctx->D, d);

      // add mass matrix: H = J'*D*J + M
      mju_addToMatSparse(ctx->H, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, nv,
                         ctx->HM, ctx->HM_rownnz, ctx->HM_rowadr, ctx->HM_colind);

      // add discrete metric: H = J'*D*J + Mtilde
      if (ctx->nS) {
        mju_addToMatSparse(ctx->H, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, nv,
                           ctx->S_val, ctx->S_rownnz, ctx->S_rowadr, ctx->S_colind);
      }
    }

    // dense
    else {
      mjtNum* target = ctx->H ? ctx->H : ctx->L;
      mju_sqrMatTD_impl(target, ctx->J, ctx->D, nefc, nv, /*flg_upper=*/ 0);
      mju_addToSymSparse(target, ctx->M, ctx->nv,
                         ctx->M_rownnz, ctx->M_rowadr, ctx->M_colind,
                         /*flg_upper=*/ 0);
      if (ctx->nS) {
        mju_addToSymSparse(target, ctx->S_val, nv,
                           ctx->S_rownnz, ctx->S_rowadr, ctx->S_colind,
                           /*flg_upper=*/ 0);
      }
    }
    ctx->flg_Hdirty = 0;
    ctx->ndowndate = 0;
  }

  // factorize H unless cone folding will factor Hcone directly.
  // Pass cost_L = 0 so L is deferred only when cone rank-1 updates alone exceed a full
  // factorization; passing cost_L = Lflops would fold even a single cone contact, leaving
  // flg_Lvalid = 0 and forcing a full refactor_L + re-fold on the next iteration
  ctx->cone_fold = -1;
  ctx->flg_Lvalid = 0;
  if (!HessianConeFold(d, ctx, 0)) {
    primalFactorH(ctx, ctx->L, ctx->H ? ctx->H : ctx->L);
    ctx->flg_Lvalid = 1;
  }

  // add cones to factor if present
  if (ctx->ncone) {
    HessianCone(d, ctx);
  }

  // mark full update
  ctx->nupdate = nefc;
}


// compute rank-r factor Hfac (r x M) of capstan block Hessian H = Hfac'*Hfac; return rank
static int capstanConeFactor(mjtNum* Hfac, const mjPrimalContext* ctx, int i, int M) {
  mjtNum Tref = mj_capstanTref(ctx->cap_tendonid, ctx->ten_tref, ctx->efc_id[i]);
  if (!(Tref > 0)) {
    return 0;
  }
  mjtNum beta_b[mjMAXCAPBEND], weight_b[mjMAXCAPBEND];
  capstanGather(beta_b, weight_b, ctx, i, M);
  return mj_capstanSolveBlock(NULL, NULL, Hfac, M, beta_b, weight_b, Tref,
                              ctx->Jaref + i, ctx->efc_R + i);
}


// elliptic case with many cones: rebuild Lcone with one factorization
static void HessianConeFolded(mjData* d, mjPrimalContext* ctx) {
  int nv = ctx->nv, nefc = ctx->nefc;
  mjtNum* Hcone = ctx->is_sparse ? ctx->Hcone : ctx->Lcone;

  // start from quadratic Hessian H = M + S + J_quad'*D_quad*J_quad
  mju_copy(Hcone, ctx->H, ctx->nH);

  // scatter cone contact and capstan block Hessians Jc'*Hc*Jc into Hcone, where Hc = V'*V
  for (int i=0; i < nefc; i++) {
    if (ctx->efc_state[i] == mjCNSTRSTATE_CONE) {
      int is_cap = ctx->has_capstan && ctx->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN;
      int dim, nrow;
      mjtNum V[mjMAXCAPBEND*mjMAXCAPBEND];
      if (is_cap) {
        dim = capstanBlockLen(ctx, i);
        nrow = capstanConeFactor(V, ctx, i, dim);
      } else {
        const mjContact* con = ctx->contact + ctx->efc_id[i];
        dim = con->dim;
        nrow = primalConeFactor(V, con, ctx->efc_D[i], ctx->Jaref+i);
      }
      if (nrow > 0) {
        if (ctx->is_sparse) {
          int nnz = ctx->J_rownnz[i];
          if (nnz > 0) {
            primalConeMulJ(ctx->LTJ, V, ctx->HJ+ctx->J_rowadr[i], nrow, dim, nnz, nnz,
                           NULL, is_cap);
            primalAddConeOuterSparse(Hcone, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, nrow, nnz,
                                     ctx->HJ_colind+ctx->J_rowadr[i], ctx->LTJ);
            ctx->nupdate += nrow;
          }
        } else {
          primalAddConeOuterDense(Hcone, ctx->J+i*nv, V, nrow, dim, nv,
                                  ctx->LTJ, ctx->dense_cols, is_cap);
          ctx->nupdate += nrow;
        }
      }
      i += (dim-1);
    }
  }

  // Lcone = chol(Hcone)
  int rank = primalFactorH(ctx, ctx->Lcone, Hcone);
  if (rank < nv && ctx->flg_Hdirty) {
    FactorizeHessian(d, ctx, /*flg_recompute=*/1);
  }
}


// elliptic case, update path: Lcone = L, then (dim-1) rank-1 updates per cone contact
static void HessianConeUpdate(mjData* d, mjPrimalContext* ctx) {
  int nv = ctx->nv, nefc = ctx->nefc;
  mjtNum* LTJ = ctx->LTJ;

  // start with Lcone = L
  mju_copy(ctx->Lcone, ctx->L, ctx->nL);

  // add contributions
  for (int i=0; i < nefc; i++) {
    if (ctx->efc_state[i] == mjCNSTRSTATE_CONE) {
      int is_cap = ctx->has_capstan && ctx->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN;
      int dim, nrow;
      mjtNum V[mjMAXCAPBEND*mjMAXCAPBEND];
      if (is_cap) {
        dim = capstanBlockLen(ctx, i);
        nrow = capstanConeFactor(V, ctx, i, dim);
      } else {
        const mjContact* con = ctx->contact + ctx->efc_id[i];
        dim = con->dim;
        nrow = primalConeFactor(V, con, ctx->efc_D[i], ctx->Jaref+i);
      }

      // sparse
      if (ctx->is_sparse) {
        // get nnz for row i (same for all rows in contact)
        const int nnz = ctx->J_rownnz[i];
        if (nrow > 0 && nnz > 0) {
          primalConeMulJ(LTJ, V, ctx->HJ+ctx->J_rowadr[i], nrow, dim, nnz, nnz, NULL, is_cap);
          for (int r=0; r < nrow; r++) {
            mju_cholUpdateSparse(ctx->Lcone, LTJ+r*nnz, nv, 1,
                                 ctx->L_rownnz, ctx->L_rowadr, ctx->L_colind, nnz,
                                 ctx->HJ_colind+ctx->J_rowadr[i], ctx->cholscratch);
          }
          ctx->nupdate += nrow;
        }
      }

      // dense
      else if (nrow > 0) {
        primalConeMulJ(LTJ, V, ctx->J+i*nv, nrow, dim, nv, nv, NULL, is_cap);
        for (int r=0; r < nrow; r++) {
          mju_cholUpdate(ctx->Lcone, LTJ+r*nv, nv, 1);
        }
        ctx->nupdate += nrow;
      }

      // advance to next constraint
      i += (dim-1);
    }
  }
}


// predict whether folding is faster than rank-1 updates for the current set, comparing flop counts:
// sparse update path: cost_L + 10*U where U sums (dim-1)*pathcost[lastcol] over cone contacts
// sparse folded path: Lflops for supernodal factorization plus 2*S for cone outer products on H
// dense update path:  10*U where U sums (dim-1)*(nv-firstcol)*(nv-firstcol+1)/2
//                     (mju_cholUpdate skips leading zeros k < firstcol and fills in above it)
// dense folded path:  Lflops for panel-blocked mju_cholFactor (cost_L is ignored for dense so
//                     factor_cost == fold_cost cannot latch cone_fold = 1 on a single cone)
static int HessianConeFoldFaster(const mjPrimalContext* ctx, mjtSize cost_L) {
  int nefc = ctx->nefc;
  mjtSize U = 0, S = 0;

  for (int i=0; i < nefc; i++) {
    if (ctx->efc_state[i] == mjCNSTRSTATE_CONE) {
      int is_cap = ctx->has_capstan && ctx->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN;
      int dim = is_cap ? capstanBlockLen(ctx, i) : ctx->contact[ctx->efc_id[i]].dim;
      int nupd = is_cap ? dim : dim - 1;
      if (ctx->is_sparse) {
        int nnz = ctx->J_rownnz[i];
        U += (mjtSize)nupd * primalRowUpdateCost(ctx, i, 1);
        S += (mjtSize)nupd * nnz * nnz;
      } else {
        U += (mjtSize)nupd * primalRowUpdateCost(ctx, i, dim);
      }
      i += dim - 1;
    }
  }

  // compare update cost against folded refactorization
  if (ctx->is_sparse) {
    return cost_L + 10*U > ctx->Lflops + 2*S;
  }
  return 10*U > ctx->Lflops;
}


// evaluate and cache whether cone folding is faster and fits on the solver stack
static int HessianConeFold(mjData* d, mjPrimalContext* ctx, mjtSize cost_L) {
  if (!ctx->ncone) {
    return 0;
  }
  if (ctx->cone_fold < 0) {
    ctx->cone_fold = HessianConeFoldFaster(ctx, cost_L);
    if (ctx->cone_fold && ctx->is_sparse && !ctx->Hcone) {
      size_t fold_bytes = mj_stackBytes((size_t)ctx->nH * sizeof(mjtNum), _Alignof(mjtNum));
      size_t loop_bytes = primalLoopScratchBytes(ctx, d);
      if (mj_stackBytesAvailable(d) < fold_bytes + loop_bytes) {
        mj_warning(d, mjWARN_CNSTRFULL, d->narena);
        ctx->cone_fold = 0;
      } else {
        ctx->Hcone = mjSTACKALLOC(d, ctx->nH, mjtNum);
      }
    }
  }
  return ctx->cone_fold;
}


// elliptic case: compute factor Lcone with cone contributions
static void HessianCone(mjData* d, mjPrimalContext* ctx) {
  // many sliding contacts: one refactorization can beat sum(dim-1) rank-1
  // updates per cone contact. The decision depends only on sparsity patterns
  // and efc_state, so it is cached until a state change.
  if (HessianConeFold(d, ctx, 0)) {
    HessianConeFolded(d, ctx);
    return;
  }

  HessianConeUpdate(d, ctx);
}


// maximum accumulated Hessian downdates before rebuilding H from M + S + J'*D*J
#ifdef mjUSESINGLE
  #define PRIMAL_MAX_DOWNDATE 8
#else
  #define PRIMAL_MAX_DOWNDATE 32
#endif


// incremental update to Hessian factor due to changes in efc_state
static void HessianIncremental(mjData* d, mjPrimalContext* ctx, const int* oldstate) {
  int rank, nv = ctx->nv, nefc = ctx->nefc;
  mjtNum* cholupd = ctx->cholupd;

  // clear update counter
  ctx->nupdate = 0;

  // scan state changes: invalidate cached cone fold decision and accumulate quadratic update cost
  mjtSize U_quad = 0;
  int ndowndate_step = 0;
  for (int i=0; i < nefc; i++) {
    if (oldstate[i] != ctx->efc_state[i]) {
      ctx->cone_fold = -1;
      if (ctx->H &&
          ((oldstate[i] == mjCNSTRSTATE_QUADRATIC) !=
           (ctx->efc_state[i] == mjCNSTRSTATE_QUADRATIC))) {
        if (oldstate[i] == mjCNSTRSTATE_QUADRATIC) {
          ndowndate_step++;
        }
        U_quad += primalRowUpdateCost(ctx, i, 1);
      }
    }
  }

  // bound accumulated H downdates to prevent cancellation drift across iterations
  if (ndowndate_step > 0 && ctx->ndowndate + ndowndate_step >= PRIMAL_MAX_DOWNDATE) {
    FactorizeHessian(d, ctx, /*flg_recompute=*/1);
    return;
  }

  // decide whether L is cheaper to refactorize from H than to rank-1 update, and whether cone
  // folding beats updating L plus rank-1 updating Lcone
  mjtSize factor_cost = ctx->Lflops;
  int refactor_L = ctx->H && (!ctx->flg_Lvalid || 10*U_quad > factor_cost);
  mjtSize cost_L = refactor_L ? factor_cost : 10*U_quad;
  int use_fold = HessianConeFold(d, ctx, cost_L);
  if (refactor_L || use_fold) {
    ctx->flg_Lvalid = 0;
  }

  // update H factorization
  for (int i=0; i < nefc; i++) {
    int flag_update = -1;

    // add quad
    if (oldstate[i] != mjCNSTRSTATE_QUADRATIC && ctx->efc_state[i] == mjCNSTRSTATE_QUADRATIC) {
      flag_update = 1;
    }

    // subtract quad
    else if (oldstate[i] == mjCNSTRSTATE_QUADRATIC && ctx->efc_state[i] != mjCNSTRSTATE_QUADRATIC) {
      flag_update = 0;
    }

    // perform update if flagged
    if (flag_update != -1) {
      // keep H synchronized with quadratic constraints (sparse or dense elliptic)
      if (ctx->H) {
        mjtNum scl = flag_update ? ctx->efc_D[i] : -ctx->efc_D[i];
        if (ctx->is_sparse) {
          int nnz = ctx->J_rownnz[i], adr = ctx->J_rowadr[i];
          primalAddRowOuterSparse(ctx->H, ctx->H_rownnz, ctx->H_rowadr, ctx->H_colind, nnz,
                                  ctx->HJ_colind+adr, ctx->HJ+adr, scl);
        } else {
          primalAddRowOuterDense(ctx->H, ctx->J+i*nv, scl, nv);
        }
        if (!flag_update) {
          ctx->flg_Hdirty = 1;
          ctx->ndowndate++;
        }

        // skip L rank-1 update when L will be refactorized or cone folding is active
        if (!ctx->flg_Lvalid) {
          ctx->nupdate++;
          continue;
        }
      }

      // update with cholupd = J(i,:)*sqrt(D[i]))
      if (ctx->is_sparse) {
        // get nnz and adr of row i
        const int nnz = ctx->J_rownnz[i], adr = ctx->J_rowadr[i];

        // scale cholupd
        mju_scl(cholupd, ctx->HJ+adr, mju_sqrt(ctx->efc_D[i]), nnz);

        // sparse update or downdate
        rank = mju_cholUpdateSparse(ctx->L, cholupd, nv, flag_update,
                                    ctx->L_rownnz, ctx->L_rowadr, ctx->L_colind, nnz,
                                    ctx->HJ_colind+adr, ctx->cholscratch);
      } else {
        mju_scl(cholupd, ctx->J+i*nv, mju_sqrt(ctx->efc_D[i]), nv);
        rank = mju_cholUpdate(ctx->L, cholupd, nv, flag_update);
      }
      ctx->nupdate++;

      // recompute H directly if accuracy lost
      if (rank < nv) {
        FactorizeHessian(d, ctx, /*flg_recompute=*/1);

        // nothing else to do
        return;
      }
    }
  }

  // factor L from H when L was deferred or quadratic updates exceeded refactorization cost
  if (!use_fold && !ctx->flg_Lvalid) {
    rank = primalFactorH(ctx, ctx->L, ctx->H);
    ctx->flg_Lvalid = 1;
    if (rank < nv && ctx->flg_Hdirty) {
      FactorizeHessian(d, ctx, /*flg_recompute=*/1);
      return;
    }
  }

  // add cones if present
  if (ctx->ncone) {
    HessianCone(d, ctx);
  }
}


#ifndef mjCG_PRP
// compute Hager-Zhang conjugate gradient beta from ctx->{grad,gradold,Mgrad,Mgradold,search,snorm}
// and grad_norm = ||grad||
static mjtNum primalHagerZhangBeta(const mjPrimalContext* ctx, mjtNum grad_norm) {
  int nv = ctx->nv;
  const mjtNum* restrict g   = ctx->grad;
  const mjtNum* restrict go  = ctx->gradold;
  const mjtNum* restrict Mg  = ctx->Mgrad;
  const mjtNum* restrict Mgo = ctx->Mgradold;
  const mjtNum* restrict sr  = ctx->search;

  // fuse y = grad - gradold, My = Mgrad - Mgradold, and 4 inner products in mju_dot order
  mjtNum d_dot_y = 0, y_dot_My = 0, y_dot_Mgrad = 0, d_dot_grad = 0;
  int k = 0;
  if (nv >= 4) {
    mjtNum4 vg  = v4_load(g);
    mjtNum4 vMg = v4_load(Mg);
    mjtNum4 vs  = v4_load(sr);
    mjtNum4 vy  = v4_sub(vg, v4_load(go));
    mjtNum4 vMy = v4_sub(vMg, v4_load(Mgo));
    mjtNum4 s_dy  = v4_mul(vs, vy);
    mjtNum4 s_yMy = v4_mul(vy, vMy);
    mjtNum4 s_yMg = v4_mul(vy, vMg);
    mjtNum4 s_dg  = v4_mul(vs, vg);
    for (k = 4; k+4 <= nv; k += 4) {
      vg  = v4_load(g+k);
      vMg = v4_load(Mg+k);
      vs  = v4_load(sr+k);
      vy  = v4_sub(vg, v4_load(go+k));
      vMy = v4_sub(vMg, v4_load(Mgo+k));
      s_dy  = v4_add(s_dy,  v4_mul(vs, vy));
      s_yMy = v4_add(s_yMy, v4_mul(vy, vMy));
      s_yMg = v4_add(s_yMg, v4_mul(vy, vMg));
      s_dg  = v4_add(s_dg,  v4_mul(vs, vg));
    }
    d_dot_y     = v4_sum(s_dy);
    y_dot_My    = v4_sum(s_yMy);
    y_dot_Mgrad = v4_sum(s_yMg);
    d_dot_grad  = v4_sum(s_dg);
  }

  // scalar remainder accumulated separately to match mju_dot's tail association
  if (k < nv) {
    mjtNum y = g[k] - go[k];
    mjtNum my = Mg[k] - Mgo[k];
    mjtNum t_dy = sr[k]*y, t_yMy = y*my, t_yMg = y*Mg[k], t_dg = sr[k]*g[k];
    for (k++; k < nv; k++) {
      y = g[k] - go[k];
      my = Mg[k] - Mgo[k];
      t_dy  += sr[k]*y;
      t_yMy += y*my;
      t_yMg += y*Mg[k];
      t_dg  += sr[k]*g[k];
    }
    d_dot_y     += t_dy;
    y_dot_My    += t_yMy;
    y_dot_Mgrad += t_yMg;
    d_dot_grad  += t_dg;
  }

  // restart to steepest descent if conjugacy is lost
  if (d_dot_y < mjMINVAL) {
    return 0;
  }

  // primary Hager-Zhang beta coefficient
  const mjtNum eta = 0.01;
  mjtNum beta_hz = (y_dot_Mgrad - 2*(y_dot_My/d_dot_y)*d_dot_grad) / d_dot_y;

  // dynamic truncation threshold to ensure d is not orthogonal to grad
  mjtNum eta_k = -1 / mju_max(mjMINVAL, ctx->snorm * mju_min(eta, grad_norm));

  // apply lower bound
  return mju_max(eta_k, beta_hz);
}
#endif


// return 1 if primal context has any friction rows (frictionloss or frictional contacts)
static int primalHasFriction(const mjPrimalContext* ctx) {
  if (ctx->nf > 0) {
    return 1;
  }
  for (int i=ctx->ne; i < ctx->nefc; i++) {
    int tp = ctx->efc_type[i];
    if (tp == mjCNSTR_CONTACT_ELLIPTIC || tp == mjCNSTR_CONTACT_PYRAMIDAL) {
      return 1;
    }
  }
  return 0;
}


// compute next proximal reference shift on friction rows; return active-row shift energy
// 0.5*scale*sum(D*ds^2) and maximum active-row |ds| for outer stopping
static mjtNum primalProxShift(const mjPrimalContext* ctx, const mjtNum* prox_shift,
                              mjtNum* new_shift, mjtNum* max_dshift) {
  int ne = ctx->ne, nf = ctx->nf, nefc = ctx->nefc;
  const mjtNum* R = ctx->efc_R;
  const mjtNum* D = ctx->efc_D;
  const mjtNum* f = ctx->efc_force;
  const int* state = ctx->efc_state;
  mjtNum imp = 0, md = 0;

  mju_zero(new_shift, nefc);

  // frictionloss rows: shift aref by +R*f; measure progress on sticking (QUADRATIC) rows
  // (saturated LINEAR rows have constant force +-floss, so shifting them does not alter the solve)
  // and on every row of an active capstan block (CONE), whose forces stay coupled when sliding
  for (int i=ne; i < ne+nf; i++) {
    new_shift[i] = R[i]*f[i];
    if (state[i] == mjCNSTRSTATE_QUADRATIC || state[i] == mjCNSTRSTATE_CONE) {
      mjtNum ds = new_shift[i] - prox_shift[i];
      if (ds) {
        md = mju_max(md, mju_abs(ds));
        imp += D[i]*ds*ds;
      }
    }
  }

  // contact rows: shift tangential directions and measure progress on every active friction row
  for (int i=ne+nf; i < nefc; i++) {
    int tp = ctx->efc_type[i];
    if (tp == mjCNSTR_CONTACT_ELLIPTIC) {
      int dim = ctx->contact[ctx->efc_id[i]].dim;
      int active = (state[i] == mjCNSTRSTATE_QUADRATIC || state[i] == mjCNSTRSTATE_CONE);
      for (int j=1; j < dim; j++) {
        new_shift[i+j] = R[i+j]*f[i+j];
        if (active) {
          mjtNum ds = new_shift[i+j] - prox_shift[i+j];
          if (ds) {
            md = mju_max(md, mju_abs(ds));
            imp += D[i+j]*ds*ds;
          }
        }
      }
      i += dim - 1;
    } else if (tp == mjCNSTR_CONTACT_PYRAMIDAL) {
      int dim = ctx->contact[ctx->efc_id[i]].dim;
      // orthogonal projection onto antisymmetric (tangential) subspace of each pyramid pair:
      // removes tangential compliance while preserving symmetric normal compliance
      for (int k=0; k < dim-1; k++) {
        int r = i + 2*k;
        mjtNum diff = R[r]*(f[r] - f[r+1])/2;
        new_shift[r]   =  diff;
        new_shift[r+1] = -diff;
        if (state[r] == mjCNSTRSTATE_QUADRATIC || state[r+1] == mjCNSTRSTATE_QUADRATIC) {
          for (int j=0; j < 2; j++) {
            mjtNum ds = new_shift[r+j] - prox_shift[r+j];
            if (ds) {
              md = mju_max(md, mju_abs(ds));
              imp += D[r+j]*ds*ds;
            }
          }
        }
      }
      i += 2*(dim-1) - 1;
    }
  }

  *max_dshift = md;
  return ctx->scale * imp/2;
}


// initialize Newton Hessian (or fall back to CG if arena exhausted)
static void primalInitNewton(const mjModel* m, mjData* d, mjPrimalContext* ctx,
                             int* flg_Newton, int* flg_hessian_ready, int* flg_done,
                             int flg_gap, int flg_gradient, int flg_mgrad_ready, mjtNum tol) {
  int nv = ctx->nv;
  if (MakeHessian(m, d, ctx)) {
    FactorizeHessian(d, ctx, /*flg_recompute=*/0);
    *flg_hessian_ready = 1;
    PrimalUpdateMgrad(ctx, /*flg_Newton=*/1);

    // Newton decrement already below tolerance: converged, skip the first line search
    // (gradient-gated like the certificate: H^-1 suppresses stiff-direction force errors)
    *flg_done = flg_gradient &&
                mju_max(0, ctx->scale*mju_dot(ctx->grad, ctx->Mgrad, nv)/2) < tol;
  } else {
    // arena exhausted during Hessian/Cholesky setup: fall back to CG
    // (conservative discrete metric gate: P != Mtilde with off-diagonal coupling)
    *flg_Newton = 0;
    if (!flg_mgrad_ready) {
      PrimalUpdateMgrad(ctx, /*flg_Newton=*/0);
      flg_gap = mju_max(0, ctx->scale*mju_dot(ctx->grad, ctx->Mgrad, nv)/2) < tol;
    }
    *flg_done = flg_gap && (!ctx->flg_metric || flg_gradient);
  }
}


// linearized Newton predictor after shifting Jaref when sticking rows flip out of QUADRATIC:
// solves H_pre \ grad_lin using the pre-shift factor L/Lcone and checks descent on true grad;
// returns 1 if ctx->search holds an accepted descent direction, 0 to fall back to standard update
static int primalProxPredict(mjPrimalContext* ctx, const int* oldstate, int old_ncone) {
  int nv = ctx->nv, nefc = ctx->nefc;
  mjtNum* df_corr = ctx->Jv;  // scratch (length nefc)
  int n_flip_out = 0;

  // on rows that flipped out of QUADRATIC at frozen qacc, restore their linearized quadratic
  // force -D*Jaref; already-CONE and SATISFIED rows keep their exact post-shift forces
  for (int i=0; i < nefc; i++) {
    if (oldstate[i] == mjCNSTRSTATE_QUADRATIC && ctx->efc_state[i] != mjCNSTRSTATE_QUADRATIC) {
      df_corr[i] = -ctx->efc_D[i]*ctx->Jaref[i] - ctx->efc_force[i];
      n_flip_out++;
    } else {
      df_corr[i] = 0;
    }
  }
  if (!n_flip_out) {
    return 0;
  }

  // rhs = J^T * df_corr; temporarily form grad_lin = grad - rhs and back-solve with pre-shift L
  mjtNum* rhs = ctx->Mv;  // scratch (length nv)
  if (!ctx->is_sparse) {
    mju_mulMatTVec(rhs, ctx->J, df_corr, nefc, nv);
  } else {
    mju_mulMatVecSparse(rhs, ctx->JT, df_corr, nv,
                        ctx->JT_rownnz, ctx->JT_rowadr, ctx->JT_colind, ctx->JT_rowsuper);
  }
  for (int i=0; i < nv; i++) {
    ctx->grad[i] -= rhs[i];
  }
  int new_ncone = ctx->ncone;
  ctx->ncone = old_ncone;
  PrimalUpdateMgrad(ctx, /*flg_Newton=*/1);
  ctx->ncone = new_ncone;
  for (int i=0; i < nv; i++) {
    ctx->grad[i] += rhs[i];
  }
  mju_scl(ctx->search, ctx->Mgrad, -1, nv);

  // accept only if strict descent on the true post-shift convex cost
  return mju_dot(ctx->search, ctx->grad, nv) < 0;
}


// run one inner primal solve pass (Newton or CG); return number of accepted iterations
static int primalSolvePass(const mjModel* m, mjData* d, mjPrimalContext* ctx,
                           int island, int maxiter, int flg_Newton, mjtNum tol,
                           int* total_iter, int* flg_done, int* used_pred) {
  int nv = ctx->nv, nefc = ctx->nefc;
  int* oldstate = ctx->oldstate;
  mjtNum scale = ctx->scale;
  mjtNum alpha, beta;
  int inner_iter = 0;

  // if Newton fell back to CG while converged on an earlier pass, bind CG vectors before stepping
  if (!flg_Newton && !*flg_done && *total_iter < maxiter && !ctx->gradold) {
    // PrimalAllocate unconditionally carves cholupd[nv], cholscratch[nv] (sparse) /
    // L[nv*nv] (dense), and LTJ[5*nv] (elliptic) when flg_Newton is set; reuse them
    // for the CG vectors now that Newton is disabled
    ctx->gradold  = ctx->cholupd;
    ctx->Mgradold = ctx->is_sparse ? ctx->cholscratch : ctx->L;
#ifdef mjCG_PRP
    ctx->Mgraddif = ctx->LTJ ? ctx->LTJ : mjSTACKALLOC(d, nv, mjtNum);
#endif
  }

  // main loop
  while (!*flg_done && *total_iter < maxiter) {
    // perform linesearch
    mjtNum ls_improvement;
    alpha = PrimalSearch(ctx, tol * m->opt.ls_tolerance, m->opt.ls_iterations,
                         &ls_improvement);

    // no improvement: if on a deferred predictor step, sync Hessian and retry once
    if (alpha == 0) {
      if (*used_pred) {
        *used_pred = 0;
        HessianIncremental(d, ctx, oldstate);
        PrimalUpdateMgrad(ctx, /*flg_Newton=*/1);
        mju_scl(ctx->search, ctx->Mgrad, -1, nv);
        continue;
      }
      break;
    }

    // move to new solution
    mju_addToScl(ctx->qacc, ctx->search, alpha, nv);
    mju_addToScl(ctx->Ma, ctx->Mv, alpha, nv);
    if (nefc) {
      mju_addToScl(ctx->Jaref, ctx->Jv, alpha, nefc);
    }
    if (ctx->npressure) {
      for (int g = 0; g < ctx->npressure; g++) {
        mju_addToScl(ctx->pressure_Jaref[g], ctx->pressure_Jp[g], alpha,
                     ctx->pressure_grids[g].nvert);
      }
    }

    // save old (pointer-swap in CG since PrimalUpdateGradient overwrites grad and Mgrad;
    // when used_pred is set, oldstate already holds the pre-shift state matching L)
    if (!flg_Newton) {
      mjtNum* tmp = ctx->gradold;
      ctx->gradold = ctx->grad;
      ctx->grad = tmp;
      tmp = ctx->Mgradold;
      ctx->Mgradold = ctx->Mgrad;
      ctx->Mgrad = tmp;
    }
    int was_pred = *used_pred;
    if (!was_pred) {
      mju_copyInt(oldstate, ctx->efc_state, nefc);
    }
    *used_pred = 0;

    // update
    PrimalUpdateConstraint(ctx);
    if (flg_Newton) {
      HessianIncremental(d, ctx, oldstate);
    }
    PrimalUpdateGradient(ctx, flg_Newton);

    // count state changes
    int nchange = 0;
    for (int i=0; i < nefc; i++) {
      nchange += (ctx->efc_state[i] != oldstate[i]);
    }

    // scale improvement, gradient, save stats
    mjtNum improvement = scale * ls_improvement;
    mjtNum grad_norm = mju_norm(ctx->grad, nv);
    mjtNum gradient = scale * grad_norm;
    saveStats(d, island, *total_iter, improvement, gradient, ctx->LSslope,
              ctx->nactive, nchange, ctx->LSiter, ctx->nupdate);

    // Newton decrement: 0.5*grad'*H^-1*grad, the model's predicted improvement of the
    // next step; clamp to 0 so that tolerance == 0 keeps early termination disabled
    mjtNum decrement = flg_Newton ? mju_max(0, scale/2*mju_dot(ctx->grad, ctx->Mgrad, nv)) : 0;

    // increment iteration counts
    inner_iter++;
    (*total_iter)++;

    // termination (skip improvement exit on approximate predictor step; gradient and exact
    // post-sync Newton decrement remain valid early exits)
    if ((!was_pred && improvement > 0 && improvement < tol) ||
         gradient < tol ||
         (flg_Newton && decrement < tol)) {
      break;
    }

    // update direction
    if (flg_Newton) {
      mju_scl(ctx->search, ctx->Mgrad, -1, nv);
    } else {
#ifndef mjCG_PRP
      // Hager-Zhang conjugate direction update
      beta = primalHagerZhangBeta(ctx, grad_norm);
#else
      // Polak-Ribiere-Plus conjugate direction update
      mju_sub(ctx->Mgraddif, ctx->Mgrad, ctx->Mgradold, nv);
      beta = mju_dot(ctx->grad, ctx->Mgraddif, nv) /
             mju_max(mjMINVAL, mju_dot(ctx->gradold, ctx->Mgradold, nv));

      // reset if negative
      if (beta < 0) {
        beta = 0;
      }
#endif

      // update search = -Mgrad + beta*search
      mjtNum* restrict search = ctx->search;
      const mjtNum* restrict Mgrad = ctx->Mgrad;
      int i = 0;
      if (nv >= 4) {
        mjtNum4 vbeta = v4_splat(beta);
        for (; i+4 <= nv; i += 4) {
          // flip sign bit on all 4 lanes to negate Mgrad, matching -Mgrad[i]
          mjtNum4 vnMg = v4_xorsign(v4_load(Mgrad+i), 1, 1, 1, 1);
          v4_store(search+i, v4_add(vnMg, v4_mul(vbeta, v4_load(search+i))));
        }
      }
      for (; i < nv; i++) {
        search[i] = -Mgrad[i] + beta*search[i];
      }
    }
  }

  return inner_iter;
}


// driver
static void mj_solPrimal(const mjModel* m, mjData* d, int island, int maxiter, int flg_Newton,
                         int flg_skip_smooth, const mjSphGrid* pressure_grids, int npressure) {
  int total_iter = 0;
  int flg_hessian_ready = 0;
  mjPrimalContext ctx;
  mj_markStack(d);

  // make context
  PrimalPointers(m, d, &ctx, island, flg_skip_smooth);
  ctx.pressure_grids = pressure_grids;
  ctx.npressure = pressure_grids ? npressure : 0;

  // unconstrained metric island: mj_fwdAcceleration already solved
  // (M + S)*qacc_smooth = qfrc_smooth - qfrc_bias via mj_effSolve (which includes all metric
  // terms S), so with nefc == 0 and no pressure the primal cost is minimized at qacc_smooth
  if (island >= 0 && ctx.nefc == 0 && !ctx.npressure) {
    mju_copy(ctx.qacc, ctx.qacc_smooth, ctx.nv);
    mju_zero(ctx.qfrc_constraint, ctx.nv);
    if (island < mjNISLAND) {
      d->solver_niter[island] = 0;
    }
    mj_freeStack(d);
    return;
  }

  // proximal friction outer loop (opt-in via mjENBL_PRIMALNOSLIP when noslip_iterations > 0);
  // allocate before PrimalAllocate so its stack-budget check for CG folded diagonal epL is exact
  int prox_maxiter = (mjENABLED(mjENBL_PRIMALNOSLIP) && m->opt.noslip_iterations > 0 &&
                      primalHasFriction(&ctx)) ? m->opt.noslip_iterations : 0;
  mjtNum* prox_shift = NULL;
  mjtNum* prox_new = NULL;
  if (prox_maxiter > 0) {
    prox_shift = mjSTACKALLOC(d, 2*ctx.nefc, mjtNum);
    prox_new = prox_shift + ctx.nefc;
    mju_zero(prox_shift, ctx.nefc);

    // ctx.efc_aref already includes +R*shift from actuator efficiency; seed prox_shift with it
    // so the proximal fixed point cancels that offset and enforces J*qacc = aref_0
    if (m->flg_efficiency && ctx.nf > 0) {
      for (int i=ctx.ne; i < ctx.ne + ctx.nf; i++) {
        mjtNum s;
        mj_efficiencyRow(m, d, ctx.efc_type[i], ctx.efc_id[i], NULL, &s);
        if (s) {
          prox_shift[i] = ctx.efc_R[i] * s;
        }
      }
    }
  }

  PrimalAllocate(m, d, &ctx, flg_Newton);

  // local copies
  int nv   = ctx.nv;
  int nefc = ctx.nefc;
  int* oldstate = ctx.oldstate;

  // compute Ma = Mtilde * qacc, Jaref = J * qacc - aref, and pressure Jaref = J_p * qacc - aref
  primalMulMtilde(&ctx, ctx.Ma, ctx.qacc);
  if (nefc) {
    primalMulJ(&ctx, ctx.Jaref, ctx.qacc);
    mju_subFrom(ctx.Jaref, ctx.efc_aref, nefc);
  }
  if (ctx.npressure) {
    primalMulPressureJ(&ctx, ctx.qacc, /*to_Jp=*/0);
  }

  // first update
  PrimalUpdateConstraint(&ctx);
  PrimalUpdateGrad(&ctx);

  // compute and save scaling factor: inverse trace of the inertia matrix
  mjtNum scale = inertiaScale(m, d, island);
  ctx.scale = scale;

  // CG: fold the efc rows and the rank-1 classes into the solver's copy of the metric blocks, so
  // the preconditioner sees the curvature the operator carries on the flex dofs
  if (ctx.epL && !mj_effPrecFold(m, d, ctx.epL, ctx.nep, island, nefc, ctx.efc_D, ctx.is_sparse,
                                 ctx.J, ctx.J_rownnz, ctx.J_rowadr, ctx.J_colind)) {
    ctx.epL = NULL;
  }

  // the gap bounds the *cost* suboptimality; on stiff constraints this permits force
  // errors of order sqrt(2*gap*stiffness). Newton solutions are characteristically
  // force-accurate, so Newton zero-iteration exits also require the gradient criterion;
  // CG solutions are characteristically cost-accurate and exit on the gap alone;
  // under discrete metric, gating on ctx.flg_metric is deliberately conservative:
  // preconditioner P != Mtilde when off-diagonal terms couple, so zero-iteration exits
  // also require the gradient criterion (remaining sound when P is diagonal)
  int flg_gradient = scale*mju_norm(ctx.grad, nv) < m->opt.tolerance;

  // Mgrad = M \ grad: the CG preconditioned gradient, also the convergence certificate.
  // under Newton, the certificate requires flg_gradient, so skip the CG preconditioner solve
  // when flg_gradient is false (Newton computes H \ grad below; only the arena-exhaustion CG
  // fallback needs M \ grad in that case)
  int flg_gap = 0;
  int skip_newton_mgrad = flg_Newton && flg_skip_smooth;
  int flg_mgrad_ready = !flg_Newton || flg_gradient;
  if (flg_mgrad_ready) {
    // when qacc_smooth was skipped under constrained discrete Newton, check the zero-iteration
    // certificate with the already-factored backbone qLD/qH instead of triggering a
    // lazy effCholFill; defer full PrimalUpdateMgrad to the CG fallback if needed
    if (skip_newton_mgrad) {
      mju_copy(ctx.Mgrad, ctx.grad, nv);
      mj_solveLD(ctx.Mgrad, ctx.qLD, ctx.qLDiagInv, nv, 1,
                 ctx.M_rownnz, ctx.M_rowadr, ctx.M_colind, NULL);
      flg_mgrad_ready = 0;
    } else {
      PrimalUpdateMgrad(&ctx, /*flg_Newton=*/0);
    }

    // convergence certificate: when !ctx.flg_metric the cost is strongly convex in the M-norm,
    // bounding suboptimality by duality gap at current constraint forces:
    //   cost(qacc) - cost* <= 0.5 * grad'*M^-1*grad
    // under discrete metric Mgrad = P^-1 grad where P does not bound Hessian, so gap bound
    // only holds when !ctx.flg_metric. if below tolerance (e.g. good warmstart), skip main loop
    flg_gap = mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < m->opt.tolerance;
  }
  int flg_certificate = flg_gap && (!(flg_Newton || ctx.flg_metric) || flg_gradient);
  int flg_done = flg_certificate;

  // Newton: compute and factorize Hessian, Mgrad = H \ grad
  if (!flg_done && flg_Newton) {
    primalInitNewton(m, d, &ctx, &flg_Newton, &flg_hessian_ready, &flg_done,
                     flg_gap, flg_gradient, flg_mgrad_ready, m->opt.tolerance);
  }

  // start both with preconditioned gradient
  if (!flg_done) {
    mju_scl(ctx.search, ctx.Mgrad, -1, nv);
  }

  // outer proximal loop (runs once with exact tolerance when prox_maxiter == 0)
  int used_pred = 0;
  int shift_pending = 0;
  mjtNum inner_tol = prox_maxiter > 0
      ? mju_max(m->opt.tolerance, (mjtNum)1e-3)
      : m->opt.tolerance;
  for (int outer = 0; ; outer++) {
    int inner_iter = primalSolvePass(m, d, &ctx, island, maxiter, flg_Newton, inner_tol,
                                     &total_iter, &flg_done, &used_pred);

    // commit accepted shift, or restore consistent state if pass took no steps
    if (shift_pending) {
      if (inner_iter == 0) {
        for (int i=0; i < nefc; i++) {
          ctx.Jaref[i] += prox_new[i] - prox_shift[i];
        }
        PrimalUpdateConstraint(&ctx);
        break;
      }
      mju_copy(prox_shift, prox_new, nefc);
      shift_pending = 0;
    }

    if (outer >= prox_maxiter || total_iter >= maxiter) {
      break;
    }

    // compute next proximal shift on friction rows (active rows drive outer stopping)
    mjtNum max_dshift = 0;
    mjtNum prox_imp = primalProxShift(&ctx, prox_shift, prox_new, &max_dshift);
    int outer_converged = (max_dshift == 0 ||
                           (m->opt.noslip_tolerance >= 0 && prox_imp < m->opt.noslip_tolerance));
    if (outer_converged) {
      // if the last pass used a relaxed inner tolerance, polish to full opt.tolerance first
      if (inner_tol > m->opt.tolerance) {
        inner_tol = m->opt.tolerance;
        flg_gradient = scale*mju_norm(ctx.grad, nv) < inner_tol;
        if (flg_Newton && flg_hessian_ready) {
          flg_done = flg_gradient &&
                     mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < inner_tol;
        } else {
          flg_gap = mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < inner_tol;
          flg_done = flg_gap && (!(flg_Newton || ctx.flg_metric) || flg_gradient);
        }
        if (!flg_done) {
          if (flg_Newton && !flg_hessian_ready) {
            primalInitNewton(m, d, &ctx, &flg_Newton, &flg_hessian_ready, &flg_done,
                             flg_gap, flg_gradient, /*flg_mgrad_ready=*/!skip_newton_mgrad,
                             inner_tol);
          }
          if (!flg_done) {
            mju_scl(ctx.search, ctx.Mgrad, -1, nv);
            outer--;
            continue;
          }
        }
      }
      break;
    }

    // set forcing tolerance for next inner pass (exact on the final pass)
    if (outer + 1 >= prox_maxiter ||
        (m->opt.noslip_tolerance > 0 && prox_imp < 10*m->opt.noslip_tolerance)) {
      inner_tol = m->opt.tolerance;
    } else {
      inner_tol = mju_max(m->opt.tolerance, mju_min((mjtNum)0.1*prox_imp, (mjtNum)1e-3));
    }

    // save pre-shift state (matches ctx.L / ctx.Lcone), then shift Jaref in-place
    mju_copyInt(oldstate, ctx.efc_state, nefc);
    int old_ncone = ctx.ncone;
    for (int i=0; i < nefc; i++) {
      mjtNum ds = prox_new[i] - prox_shift[i];
      if (ds) {
        ctx.Jaref[i] -= ds;
      }
    }
    shift_pending = 1;

    // update forces and gradient; use linearized predictor when sticking rows leave QUADRATIC
    PrimalUpdateConstraint(&ctx);
    PrimalUpdateGrad(&ctx);
    flg_gradient = scale*mju_norm(ctx.grad, nv) < inner_tol;
    used_pred = 0;

    if (flg_Newton && flg_hessian_ready && !flg_gradient &&
        primalProxPredict(&ctx, oldstate, old_ncone)) {
      flg_done = 0;
      used_pred = 1;
    } else if (flg_Newton) {
      if (!flg_hessian_ready) {
        primalInitNewton(m, d, &ctx, &flg_Newton, &flg_hessian_ready, &flg_done,
                         /*flg_gap=*/0, flg_gradient, /*flg_mgrad_ready=*/0, inner_tol);
      } else {
        HessianIncremental(d, &ctx, oldstate);
        PrimalUpdateMgrad(&ctx, /*flg_Newton=*/1);
        flg_done = flg_gradient &&
                   mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < inner_tol;
      }
      if (!flg_done) {
        mju_scl(ctx.search, ctx.Mgrad, -1, nv);
      }
    } else {
      PrimalUpdateMgrad(&ctx, /*flg_Newton=*/0);
      flg_gap = mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < inner_tol;
      flg_done = flg_gap && (!ctx.flg_metric || flg_gradient);
      if (!flg_done) {
        mju_scl(ctx.search, ctx.Mgrad, -1, nv);
      }
    }

    // if shifted state already satisfies a relaxed inner_tol, re-check at full opt.tolerance
    if (flg_done && inner_tol > m->opt.tolerance) {
      inner_tol = m->opt.tolerance;
      flg_gradient = scale*mju_norm(ctx.grad, nv) < inner_tol;
      if (flg_Newton && flg_hessian_ready) {
        flg_done = flg_gradient &&
                   mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < inner_tol;
      } else {
        flg_gap = mju_max(0, scale*mju_dot(ctx.grad, ctx.Mgrad, nv)/2) < inner_tol;
        flg_done = flg_gap && (!(flg_Newton || ctx.flg_metric) || flg_gradient);
        if (!flg_done && flg_Newton && !flg_hessian_ready) {
          primalInitNewton(m, d, &ctx, &flg_Newton, &flg_hessian_ready, &flg_done,
                           flg_gap, flg_gradient, /*flg_mgrad_ready=*/1, inner_tol);
        }
      }
      if (!flg_done) {
        mju_scl(ctx.search, ctx.Mgrad, -1, nv);
      }
    }
  }

  // finalize statistics
  if (island < mjNISLAND) {
    // if island is -1 (monolithic), clamp to 0
    int island_stat = island < 0 ? 0 : island;

    // update solver iterations
    d->solver_niter[island_stat] += total_iter;

    // set solver_nnz; if Hessian was never built, report Jacobian nnz
    if (flg_Newton && flg_hessian_ready) {
      if (mj_isSparse(m)) {
        // two L factors if Lcone is present
        int num_factors = 1 + (ctx.Lcone != NULL);
        d->solver_nnz[island_stat] = num_factors * ctx.nL + ctx.nH;
      } else {
        d->solver_nnz[island_stat] = nv*nv;
      }
    } else {
      d->solver_nnz[island_stat] = ctx.nJ;
    }
  }

  mj_freeStack(d);
}


// CG entry point (optional matrix-free pressure grids[0..npressure-1])
void mj_solCG(const mjModel* m, mjData* d, int maxiter, int flg_skip_smooth,
              const mjSphGrid* pressure_grids, int npressure) {
  mj_solPrimal(m, d, /*island=*/-1, maxiter, /*flg_Newton=*/0, flg_skip_smooth,
               pressure_grids, npressure);
}


// CG entry point (one island; optional pressure grids[0..npressure-1] belonging to this island)
void mj_solCG_island(const mjModel* m, mjData* d, int island, int maxiter, int flg_skip_smooth,
                     const mjSphGrid* pressure_grids, int npressure) {
  mj_solPrimal(m, d, island, maxiter, /*flg_Newton=*/0, flg_skip_smooth,
               pressure_grids, npressure);
}


// Newton entry point
void mj_solNewton(const mjModel* m, mjData* d, int maxiter, int flg_skip_smooth) {
  mj_solPrimal(m, d, /*island=*/-1, maxiter, /*flg_Newton=*/1, flg_skip_smooth, NULL, 0);
}


// Newton entry point (one island)
void mj_solNewton_island(const mjModel* m, mjData* d, int island, int maxiter,
                         int flg_skip_smooth) {
  mj_solPrimal(m, d, island, maxiter, /*flg_Newton=*/1, flg_skip_smooth, NULL, 0);
}


//------------------------- matrix-free 0D SPH pressure solver helpers -----------------------------

// evaluate unilateral pressure rows 0.5*D*min(0, Jaref)^2 and optional force (-D*Jaref) / nactive
static mjtNum pressureEvalUnilateral(int n, const mjtNum* Jaref, const mjtNum* D,
                                     mjtNum* force, int* nactive) {
  mjtNum cost = 0;
  int active = 0;
  for (int i = 0; i < n; i++) {
    mjtNum x = Jaref[i];
    mjtNum d = D[i];
    if (d > 0 && x < 0) {
      if (force) {
        force[i] = -d * x;
      }
      cost += (mjtNum)0.5 * d * x * x;
      active++;
    } else if (force) {
      force[i] = 0;
    }
  }
  if (nactive) {
    *nactive = active;
  }
  return cost;
}


// evaluate stateless unilateral pressure cost at global qacc over grids[0..ngrid-1]
mjtNum mj_solPressureCost(const mjModel* m, mjData* d, const mjSphGrid* grids, int ngrid,
                          const mjtNum* qacc) {
  if (!grids || ngrid <= 0) {
    return 0;
  }
  mjtNum cost = 0;

  mj_markStack(d);
  for (int g = 0; g < ngrid; g++) {
    const mjSphGrid* gr = grids + g;
    mjtNum* x3 = mjSTACKALLOC(d, (size_t)3 * gr->nvert, mjtNum);
    mjtNum* Jaref = mjSTACKALLOC(d, gr->nvert, mjtNum);
    mj_sphMulJ(m, d, gr, /*island=*/-1, Jaref, qacc, x3);
    mju_subFrom(Jaref, gr->aref, gr->nvert);
    cost += pressureEvalUnilateral(gr->nvert, Jaref, gr->D, /*force=*/NULL, /*nactive=*/NULL);
  }
  mj_freeStack(d);
  return cost;
}


// compute Jaref = J_p * qvec - aref (to_Jp == 0) or Jp = J_p * qvec (to_Jp == 1) for all grids
static void primalMulPressureJ(mjPrimalContext* ctx, const mjtNum* qvec, int to_Jp) {
  for (int g = 0; g < ctx->npressure; g++) {
    const mjSphGrid* gr = ctx->pressure_grids + g;
    mjtNum* out = to_Jp ? ctx->pressure_Jp[g] : ctx->pressure_Jaref[g];
    mj_sphMulJ(ctx->fm, ctx->fd, gr, ctx->island, out, qvec, ctx->pressure_x3);
    if (!to_Jp) {
      mju_subFrom(out, gr->aref, gr->nvert);
    }
  }
}


// update stateless unilateral pressure cost, active count, and constraint force (J_p^T f_p)
static void primalUpdatePressure(mjPrimalContext* ctx) {
  mjtNum pressure_cost = 0;
  for (int g = 0; g < ctx->npressure; g++) {
    const mjSphGrid* gr = ctx->pressure_grids + g;
    mjtNum* force = ctx->pressure_force;
    int active = 0;
    pressure_cost += pressureEvalUnilateral(gr->nvert, ctx->pressure_Jaref[g], gr->D,
                                            force, &active);
    ctx->nactive += active;
    if (active) {
      mj_sphMulJTAdd(ctx->fm, ctx->fd, gr, ctx->island,
                     ctx->qfrc_constraint, force, ctx->pressure_x3);
    }
  }
  ctx->cost += pressure_cost;
}


// accumulate stateless SPH pressure constraint forces (J_p^T f_p(d->qacc)) into d->qfrc_constraint
void mj_pressureInvConstraint(const mjModel* m, mjData* d) {
  if (!mj_hasFlexPressure(m) || mjDISABLED(mjDSBL_CONSTRAINT) || m->opt.timestep <= mjMINVAL ||
      !m->nv) {
    return;
  }

  mj_markStack(d);
  mjSphSet sph;
  if (!mj_sphPrepare(m, d, &sph)) {
    mj_freeStack(d);
    return;
  }

  for (int g = 0; g < sph.ngrid; g++) {
    const mjSphGrid* gr = sph.grids + g;
    mjtNum* x3 = mjSTACKALLOC(d, (size_t)3 * gr->nvert, mjtNum);
    mjtNum* Jaref = mjSTACKALLOC(d, gr->nvert, mjtNum);
    mjtNum* force = mjSTACKALLOC(d, gr->nvert, mjtNum);
    mj_sphMulJ(m, d, gr, /*island=*/-1, Jaref, d->qacc, x3);
    mju_subFrom(Jaref, gr->aref, gr->nvert);
    int active = 0;
    pressureEvalUnilateral(gr->nvert, Jaref, gr->D, force, &active);
    if (active) {
      mj_sphMulJTAdd(m, d, gr, /*island=*/-1, d->qfrc_constraint, force, x3);
    }
  }
  mj_freeStack(d);
}
