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

#include "engine/engine_sph.h"

#include <limits.h>
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include "engine/engine_core_util.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_sleep.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"


//------------------------- 3D cubic-spline SPH kernels and density --------------------------------

// 3D cubic-spline SPH kernel W_tilde(q) (unnormalized by 8 / (pi * h^3))
static inline mjtNum sphCubicW(mjtNum q) {
  if (q <= (mjtNum)0.5) {
    return 6 * (q * q * q - q * q) + 1;
  }
  mjtNum u = 1 - q;
  return 2 * u * u * u;
}


// 3D cubic-spline SPH negative radial derivative G_tilde(q) (unnormalized by 48 / (pi * h^4))
static inline mjtNum sphCubicNegDW(mjtNum q) {
  if (q <= (mjtNum)0.5) {
    return q * (2 - 3 * q);
  }
  mjtNum u = 1 - q;
  return u * u;
}


typedef struct {
  const mjtNum* mass;
  const int* weld;
  const int* chain_len;
  mjtNum inv_h;
  mjtNum h2;
  mjtNum* rho;
  int* nbr_cnt;
  int has_pair;
  size_t upper_len;
} sphFlexDensityCtx;


static void sphFlexDensityCb(int i, int j, mjtNum r2, void* ctx) {
  sphFlexDensityCtx* c = (sphFlexDensityCtx*)ctx;
  if (r2 >= c->h2) {
    return;
  }
  mjtNum w = sphCubicW(mju_sqrt(r2) * c->inv_h);
  c->rho[i] += c->mass[j] * w;
  c->rho[j] += c->mass[i] * w;
  c->has_pair = 1;
  if (r2 > mjMINVAL) {
    if (c->nbr_cnt) {
      c->nbr_cnt[i]++;
      c->nbr_cnt[j]++;
    }
    if (c->chain_len && c->weld[i] != c->weld[j]) {
      int pnnz = c->chain_len[i] + c->chain_len[j];
      if (pnnz > 0) {
        c->upper_len += (size_t)(1 + pnnz);
      }
    }
  }
}


// build spatial hash for dim="0" flex f and accumulate dimensionless SPH density rho[i]
// (self term W_tilde(0)=1 plus sum_{j!=i} mass[j] * W_tilde(r_ij / h));
// optionally counts neighbors with 0 < r < h (nbr_cnt) and viscosity metric upper bound
// (upper_len, using weld and chain_len); returns 1 if at least one pair exists
static int sphFlexDensity(const mjModel* m, mjData* d, int f, const mjtNum* mass,
                          const int* weld, const int* chain_len,
                          mjSpatialHash* hash, mjtNum* rho, int* nbr_cnt, size_t* upper_len) {
  int nvert = m->flex_vertnum[f];
  mjtNum h = mjSPH_SUPPORT_RATIO * m->flex_radius[f];
  if (nvert < 2 || h <= mjMINVAL) {
    return 0;
  }

  const mjtNum* xpos = d->flexvert_xpos + 3 * m->flex_vertadr[f];
  mj_spatialHashBuild(d, hash, xpos, nvert, h);
  if (!hash->nbuckets || hash->cell_start[hash->nbuckets] < 2) {
    return 0;
  }

  for (int i = 0; i < nvert; i++) {
    rho[i] = mass[i];
  }
  if (nbr_cnt) {
    mju_zeroInt(nbr_cnt, nvert);
  }

  sphFlexDensityCtx dctx = {mass, weld, chain_len, 1 / h, h * h, rho, nbr_cnt, 0, 0};
  mj_spatialHashPairs(hash, h, sphFlexDensityCb, &dctx);
  if (upper_len) {
    *upper_len = dctx.upper_len;
  }
  return dctx.has_pair;
}


//------------------------- 0D SPH viscosity (Monaghan 2005) ---------------------------------------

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

  // Pass 1: build spatial hash and accumulate dimensionless SPH density
  mjSpatialHash hash;
  mjtNum* rho = mjSTACKALLOC(d, nvert, mjtNum);
  size_t ulen = 0;
  if (!sphFlexDensity(m, d, f, mass, weld, chain_len, &hash, rho, NULL,
                      upper_len ? &ulen : NULL) ||
      (upper_len && !ulen)) {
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
    *upper_len = ulen;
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
void mj_sphPassiveViscosity(const mjModel* m, mjData* d, int f, int clip) {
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


//------------------------- matrix-free 0D SPH pressure grids and operators ------------------------

// context for populating CSR neighbor indices and negated kernel gradients -grad_{x_i} W_ij
typedef struct {
  const mjtNum* xpos;
  mjtNum inv_h;
  mjtNum h2;
  mjtNum dw_norm;
  int* cursor;
  int* nbr_j;
  mjtNum* nbr_grad;  // -grad_{x_i} W_ij = +|W'(r_ij)| * n_ij (signed Jacobian J = -G)
} sphFillCtx;


static void sphFillCb(int i, int j, mjtNum r2, void* ctx) {
  sphFillCtx* c = (sphFillCtx*)ctx;
  if (r2 >= c->h2 || r2 <= mjMINVAL) {
    return;
  }
  mjtNum r = mju_sqrt(r2);
  mjtNum dw = c->dw_norm * sphCubicNegDW(r * c->inv_h) / r;
  mjtNum gx = dw * (c->xpos[3*i + 0] - c->xpos[3*j + 0]);
  mjtNum gy = dw * (c->xpos[3*i + 1] - c->xpos[3*j + 1]);
  mjtNum gz = dw * (c->xpos[3*i + 2] - c->xpos[3*j + 2]);
  int ki = c->cursor[i]++;
  c->nbr_j[ki] = j;
  c->nbr_grad[3*ki + 0] = gx;
  c->nbr_grad[3*ki + 1] = gy;
  c->nbr_grad[3*ki + 2] = gz;
  int kj = c->cursor[j]++;
  c->nbr_j[kj] = i;
  c->nbr_grad[3*kj + 0] = -gx;
  c->nbr_grad[3*kj + 1] = -gy;
  c->nbr_grad[3*kj + 2] = -gz;
}


// compute J_p * x3 -> out[nvert]
static void sphMulJ(const mjSphGrid* gr, const mjtNum* x3, mjtNum* out) {
  for (int i = 0; i < gr->nvert; i++) {
    if (gr->D[i] <= 0) {
      out[i] = 0;
      continue;
    }
    int start = gr->nbr_adr[i], end = gr->nbr_adr[i + 1];
    const mjtNum* xi = x3 + 3*i;
    mjtNum s = 0;
    for (int k = start; k < end; k++) {
      int j = gr->nbr_j[k];
      const mjtNum* xj = x3 + 3*j;
      const mjtNum* gw = gr->nbr_grad + 3*k;
      s += gr->mass[j] * ((xi[0] - xj[0])*gw[0] +
                          (xi[1] - xj[1])*gw[1] +
                          (xi[2] - xj[2])*gw[2]);
    }
    out[i] = s;
  }
}


// compute vertex world forces out3 = J_p^T * force (3*nvert)
static void sphMulJTWorld(const mjSphGrid* gr, const mjtNum* force, mjtNum* out3) {
  for (int i = 0; i < gr->nvert; i++) {
    int start = gr->nbr_adr[i], end = gr->nbr_adr[i + 1];
    mjtNum fi = force[i], mi = gr->mass[i];
    mjtNum fx = 0, fy = 0, fz = 0;
    for (int k = start; k < end; k++) {
      int j = gr->nbr_j[k];
      mjtNum c = fi * gr->mass[j] + force[j] * mi;
      if (c == 0) {
        continue;
      }
      fx += c * gr->nbr_grad[3*k + 0];
      fy += c * gr->nbr_grad[3*k + 1];
      fz += c * gr->nbr_grad[3*k + 2];
    }
    out3[3*i + 0] = fx;
    out3[3*i + 1] = fy;
    out3[3*i + 2] = fz;
  }
}


// compute res[nvert] = J_p * qvec (island < 0 uses global DOF coordinates; x3_scratch has 3*nvert)
void mj_sphMulJ(const mjModel* m, const mjData* d, const mjSphGrid* gr, int island,
                mjtNum* res, const mjtNum* qvec, mjtNum* x3_scratch) {
  mj_flexGatherIsland(m, d, gr->f, island, x3_scratch, qvec);
  sphMulJ(gr, x3_scratch, res);
}


// accumulate res += J_p^T * force (island < 0 uses global DOF coordinates; x3_scratch has 3*nvert)
void mj_sphMulJTAdd(const mjModel* m, const mjData* d, const mjSphGrid* gr, int island,
                    mjtNum* res, const mjtNum* force, mjtNum* x3_scratch) {
  sphMulJTWorld(gr, force, x3_scratch);
  mj_flexScatterIsland(m, d, gr->f, island, res, x3_scratch, 1);
}


// build read-only CSR SPH pressure grid for flex f on d's stack; returns 1 if active pairs exist
static int sphBuildGrid(const mjModel* m, mjData* d, int f, mjSphGrid* gr) {
  int nvert = m->flex_vertnum[f];
  mjtNum rho0 = m->flex_restdensity[f];
  mjtNum h = mjSPH_SUPPORT_RATIO * m->flex_radius[f];
  mjtNum dt = m->opt.timestep;
  if (nvert < 2 || rho0 <= 0 || h <= mjMINVAL || dt <= mjMINVAL) {
    return 0;
  }

  int vadr = m->flex_vertadr[f];
  const mjtNum* xpos = d->flexvert_xpos + 3*vadr;
  const int* bodyid = m->flex_vertbodyid + vadr;

  mjtNum* mass = mjSTACKALLOC(d, nvert, mjtNum);
  mjtNum* inv_m = mjSTACKALLOC(d, nvert, mjtNum);
  mjtNum* rho = mjSTACKALLOC(d, nvert, mjtNum);
  int* nbr_cnt = mjSTACKALLOC(d, nvert, int);

  mjtNum mass_ref = 0;
  int has_dyn = 0;
  int island = -1;
  for (int i = 0; i < nvert; i++) {
    int w = m->body_weldid[bodyid[i]];
    mass[i] = m->body_mass[w];
    if (mass[i] > mass_ref) {
      mass_ref = mass[i];
    }
    int dn = m->body_dofnum[w];
    if (dn > 0) {
      has_dyn = 1;
      if (d->nisland > 0 && island < 0) {
        island = d->dof_island[m->body_dofadr[w]];
      }
      if (m->body_simple[w] == 2 && dn == 3) {
        inv_m[i] = mass[i] > mjMINVAL ? 1 / mass[i] : 0;
      } else {
        inv_m[i] = m->body_invweight0[2*w];
      }
    } else {
      inv_m[i] = 0;
    }
  }
  if (!has_dyn || mass_ref <= mjMINVAL) {
    return 0;
  }

  mjSpatialHash hash;
  if (!sphFlexDensity(m, d, f, mass, NULL, NULL, &hash, rho, nbr_cnt, NULL)) {
    return 0;
  }

  int* nbr_adr = mjSTACKALLOC(d, nvert + 1, int);
  int* cursor = mjSTACKALLOC(d, nvert, int);
  int total_nbr = 0;
  for (int i = 0; i < nvert; i++) {
    nbr_adr[i] = total_nbr;
    cursor[i] = total_nbr;
    total_nbr += nbr_cnt[i];
  }
  nbr_adr[nvert] = total_nbr;
  if (total_nbr == 0) {
    return 0;
  }

  mjtNum* nbr_grad = mjSTACKALLOC(d, (size_t)3 * total_nbr, mjtNum);
  int* nbr_j = mjSTACKALLOC(d, total_nbr, int);
  mjtNum w_norm = (mjtNum)8 / ((mjtNum)mjPI * h * h * h);
  mjtNum dw_norm = (mjtNum)48 / ((mjtNum)mjPI * h * h * h * h);
  sphFillCtx fctx = {xpos, 1 / h, h*h, dw_norm, cursor, nbr_j, nbr_grad};
  mj_spatialHashPairs(&hash, h, sphFillCb, &fctx);

  // precompute unilateral row weights D_i = gamma / A_i (0 if degenerate), where A_i approximates
  // diag(J_i * M^{-1} * J_i^T) (exact for independent point masses, diagonal scaling approx for
  // articulated bodies)
  mjtNum* D = mjSTACKALLOC(d, nvert, mjtNum);
  mjtNum h2 = h*h;
  mjtNum h8 = (h2*h2) * (h2*h2);
  mjtNum A_floor = (mjtNum)1e-5 * mass_ref / h8;
  int has_active_weight = 0;
  for (int i = 0; i < nvert; i++) {
    mjtNum gx = 0, gy = 0, gz = 0, sum_j = 0;
    int start = nbr_adr[i], end = nbr_adr[i + 1];
    for (int k = start; k < end; k++) {
      int j = nbr_j[k];
      mjtNum mj = mass[j];
      mjtNum gw0 = nbr_grad[3*k + 0];
      mjtNum gw1 = nbr_grad[3*k + 1];
      mjtNum gw2 = nbr_grad[3*k + 2];
      gx += mj * gw0;
      gy += mj * gw1;
      gz += mj * gw2;
      sum_j += inv_m[j] * (mj*mj) * (gw0*gw0 + gw1*gw1 + gw2*gw2);
    }
    mjtNum Ai = inv_m[i] * (gx*gx + gy*gy + gz*gz) + sum_j;
    if (Ai > A_floor) {
      D[i] = mjSPH_PRESSURE_GAMMA / Ai;
      has_active_weight = 1;
    } else {
      D[i] = 0;
    }
  }
  if (!has_active_weight) {
    return 0;
  }

  gr->f = f;
  gr->island = island;
  gr->nvert = nvert;
  gr->xpos = xpos;
  gr->mass = mass;
  gr->nbr_adr = nbr_adr;
  gr->nbr_j = nbr_j;
  gr->nbr_grad = nbr_grad;
  gr->D = D;

  // precompute reference acceleration aref[i] = (rho_i - rho0)/dt^2 - (J_i * v)/dt so the
  // unilateral row J_i * a - aref[i] < 0 activates iff linearized next-step density exceeds rho0
  mjtNum* aref = mjSTACKALLOC(d, nvert, mjtNum);
  mjtNum* v3 = mjSTACKALLOC(d, (size_t)3 * nvert, mjtNum);
  mj_sphMulJ(m, d, gr, /*island=*/-1, aref, d->qvel, v3);
  mjtNum inv_dt = 1 / dt;
  mjtNum inv_dt2 = inv_dt * inv_dt;
  for (int i = 0; i < nvert; i++) {
    if (D[i] > 0) {
      mjtNum rho_phys = rho[i] * w_norm;
      aref[i] = (rho_phys - rho0) * inv_dt2 - aref[i] * inv_dt;
    } else {
      aref[i] = 0;
    }
  }
  gr->aref = aref;
  return 1;
}


// prepare read-only SPH pressure grids on d's stack for all awake pressure flexes;
// groups grids by island when d->nisland > 0 and all grids belong to valid islands; returns ngrid > 0
int mj_sphPrepare(const mjModel* m, mjData* d, mjSphSet* sph) {
  sph->ngrid = 0;
  sph->grids = NULL;
  sph->island_adr = NULL;
  sph->island_num = NULL;
  if (!mj_hasFlexPressure(m) || mjDISABLED(mjDSBL_CONSTRAINT) || m->opt.timestep <= mjMINVAL ||
      !m->nv) {
    return 0;
  }

  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  mjSphGrid* raw = mjSTACKALLOC(d, m->nflex, mjSphGrid);
  int ngrid = 0;
  int all_in_islands = (d->nisland > 0);
  for (int f = 0; f < m->nflex; f++) {
    if (!mj_flexHasPressure(m, f)) {
      continue;
    }
    if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
      continue;
    }
    if (sphBuildGrid(m, d, f, raw + ngrid)) {
      if (raw[ngrid].island < 0 || raw[ngrid].island >= d->nisland) {
        all_in_islands = 0;
      }
      ngrid++;
    }
  }
  if (!ngrid) {
    return 0;
  }

  sph->ngrid = ngrid;
  if (all_in_islands) {
    int nisland = d->nisland;
    int* island_num = mjSTACKALLOC(d, nisland, int);
    int* island_adr = mjSTACKALLOC(d, nisland, int);
    int* cursor = mjSTACKALLOC(d, nisland, int);
    mjSphGrid* sorted = mjSTACKALLOC(d, ngrid, mjSphGrid);
    mju_zeroInt(island_num, nisland);
    for (int g = 0; g < ngrid; g++) {
      island_num[raw[g].island]++;
    }
    int off = 0;
    for (int isl = 0; isl < nisland; isl++) {
      island_adr[isl] = off;
      cursor[isl] = off;
      off += island_num[isl];
    }
    for (int g = 0; g < ngrid; g++) {
      sorted[cursor[raw[g].island]++] = raw[g];
    }
    sph->grids = sorted;
    sph->island_adr = island_adr;
    sph->island_num = island_num;
  } else {
    sph->grids = raw;
  }
  return 1;
}
