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

// The IPC contact mode of the discrete integrator: barrier-free augmented-Lagrangian contact for
// 2D flexes (Li et al., arXiv:2512.12151). A per-pair multiplier and a persistent active set
// replace the log barrier, and a CCD-bounded committed position keeps the configuration
// intersection-free. Elasticity is not solved here: elastic2d rides the effective metric and
// edge-equality rides the native constraint rows.

#include "engine/engine_ipc.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_callback.h"
#include "engine/engine_collision_continuous.h"
#include "engine/engine_core_constraint.h"
#include "engine/engine_core_smooth.h"
#include "engine/engine_core_util.h"
#include "engine/engine_crossplatform.h"
#include "engine/engine_derivative.h"
#include "engine/engine_forward.h"
#include "engine/engine_memory.h"
#include "engine/engine_metric.h"
#include "engine/engine_name.h"
#include "engine/engine_sensor.h"
#include "engine/engine_support.h"
#include "engine/engine_thread.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_spatial.h"

#define IPC_NPT 8                    // max vertices in one pair: point-triangle 1+3, edge-edge 2+2
#define IPC_ASET_AGE 25              // drop a never-engaged pair after this many quiet updates
#define IPC_EVICT 44                 // drop an engaged pair after this many quiet updates
#define IPC_DECAY ((mjtNum)0.9)      // stiffness decay per quiet update: scale = IPC_DECAY^age * mu
#define IPC_ALPHA_LB ((mjtNum)1e-6)  // advance xfree only when the CCD fraction exceeds this
#define IPC_STALL_MAX 64             // outer iterations without a feasible advance: the step froze
#define IPC_HOLD_MAX 16              // max consecutive 1D admission holds before advancing anyway
#define IPC_WS_TOL ((mjtNum)1e-8)    // round-off guard on the working set's residual test (m)
#define IPC_FRIC_REST ((mjtNum)0.1)  // friction: a pair rests while its gap exceeds its standoff
                                     // by no more than this fraction of the standoff
#define IPC_ADH_PEAK 0.25            // adhesion: RCC peak-force separation d_p = 0.25 * d_a
#define IPC_ADH_SIDE_COS_LO 0.0      // adhesion: lower cos bound of one-sided C^1 taper (0 weight)
#define IPC_ADH_SIDE_COS_HI 0.4      // adhesion: upper cos bound of one-sided C^1 taper (full weight)
#define IPC_ADH_SELF_COS 0.5         // adhesion: min |normal dot| for face-to-face self-adhesion
#define IPC_ADH_OUTER_CAP 64         // adhesion: outer iteration cap after beta==1
#define IPC_ELASTIC_MU_SCALE 20      // elastic stiffness floor for IPC flex nodes/vertices:
                                     // mu_eff >= IPC_ELASTIC_MU_SCALE * K_diag (timestep-invariant)

// The three constants below are absolute lengths and speeds, tuned on metre-scale models with
// millimetre-thick flexes at 1-2 ms steps; a model at another scale needs them rescaled.
// TODO(quaglino): compute the standoff per flex pair from the radii, as the engine's flex contact
// does with their sum, instead of a hard-coded cap, with a floor for a zero radius; the band then
// follows from it.
#define IPC_DELTACAP ((mjtNum)1e-3)  // rest gap between midsurfaces (m): for dim-2 flexes, the
                                     // standoff is the thinner radius of the pair, capped at this
#define IPC_GHAT (3 * IPC_DELTACAP)  // detection band (m), narrowed per pair to the thinner radius
#define IPC_VEL_TOL ((mjtNum)0.05)   // step convergence (m/s): |dx|_inf <= IPC_VEL_TOL*h; a safety
                                     // criterion, the loop normally ends on a full line-search step

// whether vertex v belongs to a dim-1 flex
static inline int ipc_vertIs1d(const mjModel* m, const int* pt2flex, const int* flist, int v) {
  return m->flex_dim[flist[pt2flex[v]]] == 1;
}

// whether any flex participant of pair belongs to a dim-1 flex
static inline int ipc_pairHas1d(const mjModel* m, const int* pt2flex, const int* flist,
                                const mjcFlexPair* pair) {
  int vv[4], nvv = mjc_pairVerts(vv, pair);
  for (int q=0; q < nvv; q++) {
    if (ipc_vertIs1d(m, pt2flex, flist, vv[q])) return 1;
  }
  return 0;
}

// per-pair rest standoff for a pair already known to involve a dim-1 flex: physical radii
// (r1 + r2 for flex-flex, r for flex-geom; dim-1 flexes entering IPC always have flex_radius > 0)
static mjtNum ipc_pairStandoff1d(const mjModel* m, const int* pt2flex, const int* flist,
                                 const mjcFlexPair* pair, const mjtNum* rad) {
  if (pair->type == mjcFLEX_EDGE_EDGE || pair->type == mjcFLEX_VERT_TRI) {
    int v1 = pair->idx[0];
    int v2 = (pair->type == mjcFLEX_VERT_TRI) ? pair->idx[1] : pair->idx[2];
    mjtNum r1 = ipc_vertIs1d(m, pt2flex, flist, v1) ? rad[v1]
                                                    : mjc_standoff(rad[v1], IPC_DELTACAP);
    mjtNum r2 = ipc_vertIs1d(m, pt2flex, flist, v2) ? rad[v2]
                                                    : mjc_standoff(rad[v2], IPC_DELTACAP);
    return r1 + r2;
  }
  int vv[4];
  mjc_pairVerts(vv, pair);
  return rad[vv[0]];
}

// per-pair rest standoff between midsurfaces/centerlines: dim-2 pairs keep the existing capped
// standoff; pairs involving a dim-1 flex use physical radii (pass flist == NULL when the model
// has no dim-1 IPC flexes to skip the per-pair dim check)
static inline mjtNum ipc_pairStandoff(const mjModel* m, const int* pt2flex, const int* flist,
                                      const mjcFlexPair* pair, const mjtNum* rad, mjtNum ghat) {
  if (!flist || !ipc_pairHas1d(m, pt2flex, flist, pair)) {
    return mjc_standoff(mjc_pairBand(pair, rad, ghat), IPC_DELTACAP);
  }
  return ipc_pairStandoff1d(m, pt2flex, flist, pair, rad);
}

// Solver-side contact pair: the multiplier, the linearization at xfree, the active-set age and the
// slack. Its leading members mirror mjcFlexPair, so a pair is passed to the mjc_* API by cast.
typedef struct {
  mjcFlexPairType type;        // == mjcFlexPair.type
  int idx[4];                  // == mjcFlexPair.idx
  int gi;                      // == mjcFlexPair.g
  mjtNum lam;                  // AL multiplier
  mjtNum mu, delta;            // cached AL stiffness and rest standoff
  mjtNum ld0, ln[3], lcw[4];   // per-outer linearization at xfree
  int lniv;
  int cnt;                     // active-set state machine
  int dup_rep;                 // -1 if live, else canonical representative index in aset
} ipcCon;
#define IPC_PAIR(con) ((const mjcFlexPair*)(con))

// involved flex vertex indices of a pair (alias of idx[0..] or idx[1..] per pair type)
static inline const int* ipc_conVerts(const ipcCon* con) {
  return con->idx + (con->type >= mjcGEOM_CORNER_TRI);
}
// IPC_PAIR is a layout pun, so the shared prefix must stay put: a reorder of either struct
// would otherwise compile clean and silently mis-address every pair handed to the mjc_* API
_Static_assert(offsetof(ipcCon, type) == offsetof(mjcFlexPair, type), "ipcCon prefix: type");
_Static_assert(offsetof(ipcCon, idx) == offsetof(mjcFlexPair, idx), "ipcCon prefix: idx");
_Static_assert(offsetof(ipcCon, gi) == offsetof(mjcFlexPair, g), "ipcCon prefix: g");
_Static_assert(sizeof(((ipcCon*)0)->idx) == sizeof(((mjcFlexPair*)0)->idx), "ipcCon prefix: idx[]");

// per-pair AL stiffness, in force form: mjFLEXCONTACT_OMEGA2 times the smallest nonzero mass
// among the pair's vertices. A vertex pinned to a body carries mass 0 (its inertia is in the
// body), and a zero mu would put 0/0 in lam/mu; an all-pinned pair gets a tiny mu instead.
static mjtNum ipc_muPair(const ipcCon* con, const mjtNum* mass) {
  int vv[4], nvv;
  nvv = mjc_pairVerts(vv, IPC_PAIR(con));
  mjtNum mmin = 1e30;
  for (int q=0; q < nvv; q++) {
    mjtNum mv = mass[vv[q]];
    if (mv > 0 && mv < mmin) mmin = mv;
  }
  if (mmin >= (mjtNum)1e29) mmin = (mjtNum)1e-9;
  return mjFLEXCONTACT_OMEGA2 * mmin;
}


// populate cached standoff (delta) and AL stiffness (mu) on newly inserted pairs (mu == 0)
static void ipc_initPairParams(const mjModel* m, ipcCon* aset, int naset, const mjtNum* mass,
                               const mjtNum* rad, mjtNum ghat, const int* pt2flex,
                               const int* flist1d) {
  for (int c=0; c < naset; c++) {
    if (aset[c].mu == 0) {
      aset[c].delta = ipc_pairStandoff(m, pt2flex, flist1d, IPC_PAIR(&aset[c]), rad, ghat);
      aset[c].mu = ipc_muPair(&aset[c], mass);
    }
  }
}


#define IPC_CNT_CAP 610              // saturate |age|/|cnt| (0.9^600 < 4e-28, below force noise)


// cnt -> decay exponent c (AL normal-contact aging): c = cnt>=0 ? cnt : max(-cnt-6, 0).
static inline int ipc_cntExp(int cnt) {
  int c = cnt >= 0 ? cnt : (cnt < -IPC_CNT_CAP ? IPC_CNT_CAP : (-cnt - 6 > 0 ? -cnt - 6 : 0));
  return c > IPC_CNT_CAP ? IPC_CNT_CAP : c;
}


// decayed stiffness scale*IPC_DECAY^cexp in O(1), bounded so long-idle pairs never stall
static inline mjtNum ipc_decayScale(mjtNum scale, int cexp) {
  if (cexp <= 0) {
    return scale;
  }
  if (cexp >= 600) {
    return 0;
  }
  return scale * mju_pow(IPC_DECAY, (mjtNum)cexp);
}


// advance a signed age/cnt one quiet tick, saturating to avoid overflow/runaway decay work
static inline int ipc_ageQuiet(int a) {
  if (a >= 0) {
    return a >= IPC_CNT_CAP ? IPC_CNT_CAP : a + 1;
  }
  return a <= -IPC_CNT_CAP ? -IPC_CNT_CAP : a - 1;
}

// sort two ints ascending in place
static inline void ipc_sort2(int* a, int* b) {
  if (*a > *b) {
    int t = *a;
    *a = *b;
    *b = t;
  }
}


// canonical pair indices: order-independent only within each role, as the roles differ per type
// (a lone vertex or geom feature vs. the flex points of a triangle or edge), so that permutations
// of one pair agree while distinct pairs sharing an index multiset do not
static void ipc_canonIdx(int id[4], const mjcFlexPair* con) {
  for (int k=0; k < 4; k++)
    id[k] = con->idx[k];
  switch (con->type) {
  case mjcFLEX_VERT_TRI:    // {vertex, triangle}
  case mjcGEOM_CORNER_TRI:  // {geom corner, triangle}
    ipc_sort2(id+1, id+2);
    ipc_sort2(id+2, id+3);
    ipc_sort2(id+1, id+2);
    break;
  case mjcFLEX_EDGE_EDGE:   // {edge, edge}, unordered edges of unordered endpoints
    ipc_sort2(id+0, id+1);
    ipc_sort2(id+2, id+3);
    if (id[0] > id[2] || (id[0] == id[2] && id[1] > id[3])) {
      int t0 = id[0], t1 = id[1];
      id[0] = id[2];
      id[1] = id[3];
      id[2] = t0;
      id[3] = t1;
    }
    break;
  case mjcFLEX_VERT_GEOM:   // {vertex}
    id[1] = id[2] = id[3] = 0;
    break;
  case mjcGEOM_EDGE_EDGE:   // {geom edge, flex edge}
  case mjcGEOM_CORNER_EDGE: // {geom corner/sphere, 1D flex edge}
    ipc_sort2(id+1, id+2);
    id[3] = 0;
    break;
  }
}


// per-pair hash for the active-set merge: contact type, geom and canonical indices
static uint64_t ipc_pairHash(const mjcFlexPair* con) {
  int id[4];
  ipc_canonIdx(id, con);
  uint64_t hh = (uint64_t)con->type * 1000003ull + (uint64_t)(con->g + 1);
  for (int k=0; k < 4; k++)
    hh = hh * 1000003ull + (uint64_t)(id[k] + 1);
  return hh;
}


// pair identity: same type, geom and canonical indices
static int ipc_pairEqual(const mjcFlexPair* a, const mjcFlexPair* b) {
  if (a->type != b->type || a->g != b->g) {
    return 0;
  }
  int ia[4], ib[4];
  ipc_canonIdx(ia, a);
  ipc_canonIdx(ib, b);
  return ia[0] == ib[0] && ia[1] == ib[1] && ia[2] == ib[2] && ia[3] == ib[3];
}


// Cross-step state lives per flex vertex: the normal load (d->flexvert_lambda, the weighted sum
// of the multipliers of the pairs touching the vertex) and the contact age (d->flexvert_conage:
// < 0 loaded recently, > 0 quiet updates since). A pair reads the min age over its vertices. The
// age drives the stiffness decay; eviction is decided in ipc_mergeActiveSet. Both key on the same
// signal, load at a vertex, so a pair is dropped at the bottom of its decay ramp rather than part
// way down, and mirror-image contacts stay symmetric (a pair's identity is an arbitrary
// closest-feature label; load is not).

// pair age: the min over its vertices, 0 when none carries one
static int ipc_conAge(const ipcCon* con, const int* age, const int* pt2vg) {
  int vv[4], nvv, a = INT_MAX;
  nvv = mjc_pairVerts(vv, IPC_PAIR(con));
  for (int q=0; q < nvv; q++) {
    int g = age[pt2vg[vv[q]]];
    if (g < a) a = g;
  }
  return a == INT_MAX ? 0 : a;
}


// advance the per-vertex age one update: loaded iff some active pair touches the vertex
static void ipc_ageStep(int* age, const ipcCon* aset, int naset, const int* pt2vg, int npt,
                        char* loaded) {
  for (int i=0; i < npt; i++) loaded[i] = 0;
  for (int c=0; c < naset; c++) {
    if (aset[c].lam <= 0) continue;
    int vv[4], nvv;
    nvv = mjc_pairVerts(vv, IPC_PAIR(&aset[c]));
    for (int q=0; q < nvv; q++) loaded[vv[q]] = 1;
  }
  for (int i=0; i < npt; i++) {
    int g = pt2vg[i];
    if (loaded[i]) age[g] = (age[g] == 0 || age[g] > 5) ? 0 : -1;
    else           age[g] = ipc_ageQuiet(age[g]);
  }
}


// Multiplier and age update at the iterate x, reading the multiplier from before the update:
//   inactive (c_raw - lam/mu > 0): lam = 0, the quiet counter advances
//   active:                        lam -= c_raw*mu, the counter marks the pair loaded
// with no clamp on lam. Then sink lam into the per-vertex store for the next step's warm start.
static void ipc_flexLamUpdate(mjData* d, const mjtNum* x, const mjtNum* xfree, ipcCon* cand,
                              int ncand, mjtNum* pal, const int* pt2vg, int npt,
                              const mjtNum* adh_fmax, const mjtNum* adh_da) {
  int has_dup = 0;
  for (int c=0; c < ncand; c++) {
    ipcCon* con = &cand[c];
    if (con->dup_rep >= 0) {
      con->lam = 0;
      has_dup = 1;
      continue;
    }
    mjtNum lam0 = con->lam;
    mjtNum craw = con->ld0 - con->delta;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      for (int k=0; k < 3; k++)
        craw += con->lcw[p] * con->ln[k] * (x[3 * v + k] - xfree[3 * v + k]);
    }
    if (lam0 == 0 && craw > 0) {  // inactive, zero-lambda fast path (skip div)
      if (adh_fmax && adh_fmax[c] > 0 && craw < adh_da[c]) {
        con->cnt = 0;  // keep adhesively engaged pair from aging out
      } else {
        con->cnt = ipc_ageQuiet(con->cnt);
      }
      continue;
    }
    mjtNum mu = con->mu;
    if (craw - (lam0 ? lam0 / mu : 0) > 0) {  // inactive
      con->lam = 0;
      con->cnt = ipc_ageQuiet(con->cnt);
    } else {  // active
      con->lam = lam0 - craw * mu;
      con->cnt = (con->cnt == 0 || con->cnt > 5) ? 0 : -1;
    }
  }
  for (int p=0; p < npt; p++)
    pal[pt2vg[p]] = 0;
  for (int c=0; c < ncand; c++) {
    if (cand[c].lam <= 0) continue;
    const ipcCon* con = &cand[c];
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++)
      pal[pt2vg[liv[p]]] += con->lam * mju_abs(con->lcw[p]);
  }
  // record active tensile adhesive traction as a negative per-vertex multiplier when not under
  // compression; detached pairs (s >= d_a) leave pal == 0 so approaching pairs never snap over air
  if (adh_fmax) {
    for (int c=0; c < ncand; c++) {
      if (adh_fmax[c] <= 0 || adh_da[c] <= 0) continue;
      const ipcCon* con = &cand[c];
      if (con->dup_rep >= 0 || con->lam > 0) continue;
      mjtNum s = con->ld0 - con->delta;
      const int* liv = ipc_conVerts(con);
      for (int p=0; p < con->lniv; p++) {
        int v = liv[p];
        for (int k=0; k < 3; k++)
          s += con->lcw[p] * con->ln[k] * (x[3 * v + k] - xfree[3 * v + k]);
      }
      if (s >= adh_da[c]) continue;
      mjtNum dp = IPC_ADH_PEAK * adh_da[c];
      if (dp <= mjMINVAL || adh_da[c] - dp <= mjMINVAL) continue;
      mjtNum fadh;
      if (s <= 0) {
        fadh = mjMINVAL;
      } else if (s <= dp) {
        fadh = adh_fmax[c] * (s / dp);
      } else {
        fadh = adh_fmax[c] * (adh_da[c] - s) / (adh_da[c] - dp);
      }
      if (fadh <= 0) continue;
      for (int p=0; p < con->lniv; p++) {
        int vg = pt2vg[liv[p]];
        if (pal[vg] <= 0) {
          pal[vg] -= fadh * mju_abs(con->lcw[p]);
        }
      }
    }
  }
  // sync age counters and split each active representative's multiplier equally across its
  // coincident seam group in O(ncand) so inactive duplicates age/evict in lockstep and separating
  // pairs stay warm-started; if they stay coincident, ipc_seamDedup re-sums them
  if (has_dup) {
    mj_markStack(d);
    int* gcnt = mjSTACKALLOC(d, ncand, int);
    for (int c=0; c < ncand; c++) gcnt[c] = 1;
    for (int c=0; c < ncand; c++) {
      int r = cand[c].dup_rep;
      if (r >= 0) gcnt[r]++;
    }
    for (int c=0; c < ncand; c++) {
      if (gcnt[c] > 1 && cand[c].lam > 0) cand[c].lam /= gcnt[c];
    }
    for (int c=0; c < ncand; c++) {
      int r = cand[c].dup_rep;
      if (r >= 0) {
        cand[c].lam = cand[r].lam > 0 ? cand[r].lam : 0;
        cand[c].cnt = cand[r].cnt;
        cand[c].dup_rep = -1;
      }
    }
    mj_freeStack(d);
  }
}


// Merge the fresh candidates into the persistent active set: an existing pair is kept while it
// carries load or has not yet aged out (see below), and a candidate is added iff it was admitted
// (cadmit) and is not already present. New entries warm-start lam from any vertex load not already
// carried by the kept pairs, and the age from the per-vertex stores; the linearization fields are
// refreshed by the next outer iteration. On exit, bit 2 (4) is set on cadmit[c] for admitted
// candidates that were not in the previous active set (neither kept nor evicted in pass 1).
static void ipc_mergeActiveSet(mjData* d, ipcCon** aset, int* naset, const mjcFlexPair* cand,
                               int ncand, int* cadmit, const mjtNum* pal, const int* conage,
                               const int* pt2vg, int npt) {
  // the merged set goes to a fresh arena block that replaces *aset, the old block being left to
  // the arena's next reset; its size is bounded by the old set plus the admitted candidates, both
  // known here, so the block never overflows
  int bound = *naset;
  for (int c=0; c < ncand; c++) bound += cadmit[c] ? 1 : 0;
  if (!bound) return;
  size_t cap = 1;
  while (cap < 2 * (size_t)bound + 16)
    cap <<= 1;
  ipcCon* amerge = NULL;
  size_t npt_sz = (size_t)(npt > 0 ? npt : 1);
  size_t merge_need = (size_t)bound * sizeof(ipcCon) + (_Alignof(ipcCon) - 1) +
                      mj_stackFrameBytes() +
                      mj_stackBytes((size_t)cap * sizeof(uint64_t), _Alignof(uint64_t)) +
                      mj_stackBytes((size_t)cap * sizeof(int), _Alignof(int)) +
                      mj_stackBytes(npt_sz * sizeof(mjtNum), _Alignof(mjtNum)) +
                      mj_stackBytes(npt_sz * sizeof(int), _Alignof(int));
  if (merge_need <= mj_stackBytesAvailable(d)) {
    amerge = (ipcCon*)mj_arenaAllocByte(d, bound * sizeof(ipcCon), _Alignof(ipcCon));
  }
  if (!amerge) {
    ipcCon* old = *aset;
    int nm = 0;
    for (int c=0; c < *naset; c++) {
      if ((old[c].lam <= 0 && old[c].cnt < -IPC_EVICT) || old[c].cnt > IPC_ASET_AGE) continue;
      old[nm++] = old[c];
    }
    *naset = nm;
    mj_warning(d, mjWARN_CONTACTFULL, bound);
    return;
  }
  const ipcCon* old = *aset;
  // presence hash over the merged set, open addressing keyed by pairHash and verified by
  // pairEqual (mtab: >0 is 1-based index into amerge, <0 is -(c+1) for an old pair evicted in
  // pass 1, 0 = empty), per-call scratch on the mjData stack sized by the merged-set bound
  mj_markStack(d);
  uint64_t* mkey = mjSTACKALLOC(d, cap, uint64_t);
  int* mtab = mjSTACKALLOC(d, cap, int);
  mjtNum* rem = mjSTACKALLOC(d, (npt > 0 ? npt : 1), mjtNum);
  int* nnew = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);
  for (int v=0; v < npt; v++) {
    mjtNum lv = pal[pt2vg[v]];
    rem[v] = lv > 0 ? lv : 0;
    nnew[v] = 0;
  }
  uint64_t mask = (uint64_t)(cap - 1);
  for (size_t i=0; i < cap; i++)
    mtab[i] = 0;
  int nm = 0;
  // 1) keep existing pairs that still carry load
  for (int c=0; c < *naset; c++) {
    // A pair that has never carried load (cnt >= 0) is still raising its multiplier from zero, so
    // lam <= 0 cannot tell it from a finished pair: an engaged pair (cnt < 0) is kept for IPC_EVICT
    // quiet updates with its stiffness decaying (the paper removes by decay, not on the multiplier
    // reaching zero), and never-engaged pairs age out on their own counter.
    int evict = (old[c].lam <= 0 && old[c].cnt < -IPC_EVICT) || old[c].cnt > IPC_ASET_AGE;
    uint64_t key = ipc_pairHash(IPC_PAIR(&old[c])), h = key & mask;
    while (mtab[h] != 0) {
      const mjcFlexPair* p = mtab[h] > 0 ? IPC_PAIR(&amerge[mtab[h]-1])
                                         : IPC_PAIR(&old[-mtab[h]-1]);
      if (mkey[h] == key && ipc_pairEqual(p, IPC_PAIR(&old[c]))) break;
      h = (h + 1) & mask;
    }
    if (mtab[h] > 0) continue;
    if (evict) {
      if (mtab[h] == 0) {
        mkey[h] = key;
        mtab[h] = -(c + 1);
      }
      continue;
    }
    mkey[h] = key;
    amerge[nm++] = old[c];
    mtab[h] = nm;
    if (old[c].lam > 0) {
      const int* liv = ipc_conVerts(&old[c]);
      for (int p=0; p < old[c].lniv; p++) {
        int v = liv[p];
        rem[v] = mju_max(0, rem[v] - old[c].lam * mju_abs(old[c].lcw[p]));
      }
    }
  }
  int nkeep = nm;
  // 2) add new admitted broad-phase candidates not already present
  for (int c=0; c < ncand; c++) {
    if (!cadmit[c]) continue;
    uint64_t key = ipc_pairHash(IPC_PAIR(&cand[c])), h = key & mask;
    while (mtab[h] != 0) {
      const mjcFlexPair* p = mtab[h] > 0 ? IPC_PAIR(&amerge[mtab[h]-1])
                                         : IPC_PAIR(&old[-mtab[h]-1]);
      if (mkey[h] == key && ipc_pairEqual(p, &cand[c])) break;
      h = (h + 1) & mask;
    }
    if (mtab[h] > 0) continue;  // dedup: pair already kept in the merged set
    int was_evicted = (mtab[h] < 0);
    ipcCon con = {0};
    con.type = cand[c].type;
    for (int q=0; q < 4; q++) con.idx[q] = cand[c].idx[q];
    con.gi = cand[c].g;
    int vv[4], nvv = mjc_pairVerts(vv, IPC_PAIR(&con));
    for (int q=0; q < nvv; q++) nnew[vv[q]]++;
    con.cnt = ipc_conAge(&con, conage, pt2vg);
    mkey[h] = key;
    amerge[nm++] = con;
    mtab[h] = nm;
    if (!was_evicted) cadmit[c] |= 4;
  }
  for (int c=nkeep; c < nm; c++) {
    int vv[4], nvv = mjc_pairVerts(vv, IPC_PAIR(&amerge[c]));
    mjtNum s = 0;
    for (int q=0; q < nvv; q++) {
      int v = vv[q];
      mjtNum sv = nnew[v] > 0 ? rem[v] / nnew[v] : 0;
      if (sv > s) s = sv;
    }
    amerge[c].lam = s;
  }
  *aset = amerge;
  *naset = nm;
  mj_freeStack(d);
}


// number of distinct pairs among cand and an optional old set, as deduplicated by the active-set
// merge; allocates from the arena, which is not released until the next reset (for testing only)
int mj_ipcCountDistinct(mjData* d, const mjcFlexPair* cand, int ncand, const mjcFlexPair* old,
                        int nold) {
  int npt = 1;
  for (int c=0; c < ncand; c++) {
    int vv[4], nvv = mjc_pairVerts(vv, &cand[c]);
    for (int q=0; q < nvv; q++)
      if (vv[q] >= npt) npt = vv[q] + 1;
  }
  for (int c=0; c < nold; c++) {
    int vv[4], nvv = mjc_pairVerts(vv, &old[c]);
    for (int q=0; q < nvv; q++)
      if (vv[q] >= npt) npt = vv[q] + 1;
  }
  mj_markStack(d);
  int* cadmit = mjSTACKALLOC(d, ncand, int);
  mjtNum* pal = mjSTACKALLOC(d, npt, mjtNum);
  int* conage = mjSTACKALLOC(d, npt, int);
  int* pt2vg = mjSTACKALLOC(d, npt, int);
  for (int c=0; c < ncand; c++) cadmit[c] = 1;
  for (int p=0; p < npt; p++) {
    pal[p] = 0;
    conage[p] = 0;
    pt2vg[p] = p;
  }
  ipcCon* aset = NULL;
  int naset = 0;
  if (old && nold > 0) {
    aset = mjSTACKALLOC(d, nold, ipcCon);
    naset = nold;
    for (int c=0; c < nold; c++) {
      ipcCon con = {0};
      con.type = old[c].type;
      for (int q=0; q < 4; q++) con.idx[q] = old[c].idx[q];
      con.gi = old[c].g;
      con.lam = 0;
      con.cnt = 0;
      aset[c] = con;
    }
  }
  ipc_mergeActiveSet(d, &aset, &naset, cand, ncand, cadmit, pal, conage, pt2vg, npt);
  mj_freeStack(d);
  return naset;
}


// The merit is the inner solve's own objective at a trial state, in position units: the Gauss
// term 0.5*h^2*(a - a*)' M^ (a - a*) over every dof, with M^ the effective metric the solve
// minimizes in (mass, implicit damping and stiffness, its rank-1 classes) and a* = qacc_smooth,
// plus the native rows' cost and the contact cost below. One definition, shared with the solver
// through the metric and constraint-cost machinery, so the line search prices exactly the
// problem the solve was handed, the articulated trees included.
static mjtNum ipc_gaussCost(const mjModel* m, mjData* d, const mjtNum* qacc, mjtNum h) {
  int nv = m->nv;
  mj_markStack(d);
  mjtNum* da = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* Mda = mjSTACKALLOC(d, nv, mjtNum);
  mju_sub(da, qacc, d->qacc_smooth, nv);
  mj_mulM(m, d, Mda, da);  // M at q_n, as the solve's
  mj_effMulAdd(m, d, Mda, da, /*flg_contact=*/1);
  mjtNum E = h * h * mju_dot(da, Mda, nv)/2;
  mj_freeStack(d);
  return E;
}


// contact cost of the active set at x, what its rows cost the solve: the one-sided AL quadratic
// of every pair over its linearized gap less the wall
static mjtNum ipc_contactCost(const mjtNum* x, const mjtNum* xfree, const ipcCon* acon,
                              int nacon) {
  mjtNum E = 0;
  for (int c=0; c < nacon; c++) {
    const ipcCon* con = &acon[c];
    if (con->dup_rep >= 0) continue;
    mjtNum craw = con->ld0 - con->delta;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      for (int k=0; k < 3; k++)
        craw += con->lcw[p] * con->ln[k] * (x[3 * v + k] - xfree[3 * v + k]);
    }
    if (con->lam == 0 && craw >= 0) continue;  // inactive zero-lambda pair: zero cost
    mjtNum mu = con->mu;
    mjtNum dd = mjd_flexContactResidual(mu, craw, 0, con->lam);  // the wall at lam/mu
    if (dd < 0) {  // one-sided, as the pair's row: no cost outside the wall
      mjtNum scale = ipc_decayScale(mu, ipc_cntExp(con->cnt));
      E += scale * dd * dd/2;
    }
  }
  return E;
}


// residual of a pair's row at x, in displacement units: the linearized gap less the wall.
// Negative means the row costs at x; the working set is seeded and rechecked on this
static mjtNum ipc_pairResidual(const ipcCon* con, const mjtNum* x, const mjtNum* xfree) {
  mjtNum r = con->ld0 - con->delta;
  if (con->lam != 0) r -= con->lam / con->mu;
  const int* liv = ipc_conVerts(con);
  for (int p=0; p < con->lniv; p++) {
    int v = liv[p];
    for (int k=0; k < 3; k++)
      r += con->lcw[p] * con->ln[k] * (x[3 * v + k] - xfree[3 * v + k]);
  }
  return r;
}


// The step's state is one generalized tangent over the model's dofs, carried as the velocity it
// ends the step with, w = v_n + h*a, so that the displacement over the step is h*w: nonzero on
// the dofs the step owns (the slide dofs of the free flex vertices and the dofs of the appended
// articulated trees), 0 elsewhere. Every other representation derives from it: the QP variable
// (ipc_tangentQacc) and the world points the contact geometry and the CCD work on (ipc_points);
// the accepted tangent is what the step commits, through the integrator's own two operations,
// qvel = w and qpos = q_n (+) h*w on the owned dofs (the rest keep v_n and are not displaced), so
// a step without contact reproduces the discrete integrator to the bit.

// the QP variable of a tangent: qacc = (w - v_n)/h on the owned dofs, qacc_smooth on the rest.
// Shared so every merit term prices one point.
static void ipc_tangentQacc(const mjModel* m, const mjData* d, const mjtNum* w, const char* own,
                            mjtNum h, mjtNum* qacc) {
  mju_copy(qacc, d->qacc_smooth, m->nv);
  for (int i=0; i < m->nv; i++)
    if (own[i]) qacc[i] = (w[i] - d->qvel[i]) / h;
}


// insertion-sort parallel (idx, val) arrays ascending by idx
static void ipc_sortColVal(int* idx, mjtNum* val, int n) {
  for (int i=1; i < n; i++) {
    int ci = idx[i], j = i - 1;
    mjtNum vi = val[i];
    while (j >= 0 && idx[j] > ci) {
      idx[j+1] = idx[j];
      val[j+1] = val[j];
      j--;
    }
    idx[j+1] = ci;
    val[j+1] = vi;
  }
}


// Suppress exact coincident-support same-type duplicates after ipc_gapLoop (e.g., two
// mjcFLEX_VERT_TRI, two mjcFLEX_EDGE_EDGE, or two mjcGEOM_CORNER_TRI pairs sharing a seam edge or
// vertex). All pairs remain in aset for CCD; suppressed duplicates transfer their multiplier lam
// to their canonical representative and are skipped by the inner solve, merit, multiplier update,
// and friction, eliminating seam stiffness spikes without negative weights.
static void ipc_seamDedup(mjData* d, ipcCon* aset, int naset) {
  int nnonvg = 0;
  for (int c=0; c < naset; c++) {
    aset[c].dup_rep = -1;
    if (aset[c].type != mjcFLEX_VERT_GEOM) nnonvg++;
  }
  if (nnonvg <= 1) return;

  int cap = 16;
  while (cap < 2 * nnonvg) cap <<= 1;
  size_t dedup_need =
      mj_stackFrameBytes() +
      mj_stackBytes(4 * (size_t)naset * sizeof(int), _Alignof(int)) +
      mj_stackBytes(4 * (size_t)naset * sizeof(mjtNum), _Alignof(mjtNum)) +
      4 * mj_stackBytes((size_t)naset * sizeof(int), _Alignof(int)) +
      mj_stackBytes((size_t)naset * sizeof(mjtNum), _Alignof(mjtNum)) +
      mj_stackBytes((size_t)cap * sizeof(int), _Alignof(int));
  if (dedup_need > mj_stackBytesAvailable(d)) {
    mj_warning(d, mjWARN_CONTACTFULL, naset);
    return;
  }

  mj_markStack(d);
  int* key_v = mjSTACKALLOC(d, 4 * naset, int);
  mjtNum* key_w = mjSTACKALLOC(d, 4 * naset, mjtNum);
  int* key_n = mjSTACKALLOC(d, naset, int);
  int* key_g = mjSTACKALLOC(d, naset, int);
  int* key_f = mjSTACKALLOC(d, naset, int);
  mjtNum* key_sgn = mjSTACKALLOC(d, naset, mjtNum);

  int mask = cap - 1;
  int* htab = mjSTACKALLOC(d, cap, int);
  for (int i=0; i < cap; i++) htab[i] = -1;
  int* next = mjSTACKALLOC(d, naset, int);

  for (int c=0; c < naset; c++) {
    ipcCon* con = &aset[c];
    // mjcFLEX_VERT_GEOM pairs are already unique per (vertex, geom) in aset
    if (con->type == mjcFLEX_VERT_GEOM) continue;
    int* kv = key_v + 4 * c;
    mjtNum* kw = key_w + 4 * c;
    int kn = 0;
    for (int p=0; p < con->lniv; p++) {
      if (mju_abs(con->lcw[p]) > (mjtNum)1e-6) {
        kv[kn] = ipc_conVerts(con)[p];
        kw[kn] = con->lcw[p];
        kn++;
      }
    }
    if (!kn) continue;
    // sort active vertices ascending together with their weights
    ipc_sortColVal(kv, kw, kn);
    // normalize sign by the smallest active vertex so swapped edge-edge / vert-tri sides match
    mjtNum sgn = kw[0] >= 0 ? 1.0 : -1.0;
    if (sgn < 0) {
      for (int i=0; i < kn; i++) kw[i] = -kw[i];
    }
    key_n[c] = kn;
    key_sgn[c] = sgn;
    if (con->type <= mjcFLEX_EDGE_EDGE) {
      key_g[c] = -(int)con->type - 1;
      key_f[c] = -1;
    } else {
      key_g[c] = (con->gi << 3) | (int)con->type;
      key_f[c] = con->idx[0];
    }

    uint32_t h = (uint32_t)(kn * 2654435761u) ^ (uint32_t)(key_g[c] * 2246822519u) ^
                 (uint32_t)(key_f[c] * 3266489917u);
    for (int i=0; i < kn; i++) h = h * 31u + (uint32_t)kv[i];
    int slot = (int)(h & (uint32_t)mask);

    int found = -1;
    for (int cur = htab[slot]; cur >= 0; cur = next[cur]) {
      if (key_n[cur] != kn || key_g[cur] != key_g[c] || key_f[cur] != key_f[c]) continue;
      int eq = 1;
      for (int i=0; i < kn; i++) {
        if (key_v[4 * cur + i] != kv[i] || mju_abs(key_w[4 * cur + i] - kw[i]) > (mjtNum)1e-5) {
          eq = 0;
          break;
        }
      }
      if (!eq) continue;
      mjtNum gtol = (mjtNum)1e-6 * mju_max(1, mju_abs(aset[cur].ld0));
      if (mju_abs(aset[cur].ld0 - con->ld0) > gtol) continue;
      mjtNum dot = mju_dot3(aset[cur].ln, con->ln) * (key_sgn[cur] * sgn);
      if (dot < (mjtNum)0.999) continue;
      found = cur;
      break;
    }
    if (found < 0) {
      next[c] = htab[slot];
      htab[slot] = c;
    } else {
      int ec = ipc_cntExp(con->cnt), ef = ipc_cntExp(aset[found].cnt);
      mjtNum muc = con->mu, muf = aset[found].mu;
      if (ec < ef || (ec == ef && (muc > muf * (1 + (mjtNum)1e-6) ||
                                   (mju_abs(muc - muf) <= (mjtNum)1e-6 * muf &&
                                    con->lam > aset[found].lam)))) {
        con->lam += aset[found].lam;
        aset[found].lam = 0;
        aset[found].dup_rep = c;
        if (htab[slot] == found) {
          htab[slot] = c;
        } else {
          for (int p = htab[slot]; p >= 0; p = next[p]) {
            if (next[p] == found) {
              next[p] = c;
              break;
            }
          }
        }
        next[c] = next[found];
      } else {
        aset[found].lam += con->lam;
        con->lam = 0;
        con->dup_rep = found;
      }
    }
  }
  // flatten dup_rep chains (when a representative was promoted mid-loop)
  for (int c=0; c < naset; c++) {
    int r = aset[c].dup_rep;
    if (r >= 0) {
      while (aset[r].dup_rep >= 0) r = aset[r].dup_rep;
      aset[c].dup_rep = r;
    }
  }
  mj_freeStack(d);
}


// per-step lattice-node descriptors for interpolated IPC flexes (NULL when no IPC flex is
// interpolated); vertices of interpolated flex k (fnadr[k] >= 0) are exact linear combinations of
// these nodes through mj_flexInterpNodes + mj_flexInterpVert / mj_flexInterpWeights
typedef struct {
  int nfd;             // number of IPC flexes
  int maxnode;         // largest flex_nodenum among interpolated IPC flexes
  int maxw;            // max mj_flexInterpWeights count across interpolated IPC flexes
  const int* flist;    // IPC flex ids                                                 (nfd)
  const int* fxadr;    // free-point offset of each IPC flex                           (nfd)
  const int* fnadr;    // node offset of each IPC flex (-1 if not interpolated)        (nfd)
  const mjtNum* nxold; // lattice node world positions at q_n                          (3*nfn)
  const int* nbody;    // body id of each lattice node                                 (nfn)
  const int* ndofadr;  // slide dof address of a simple free node, -1 otherwise        (nfn)
  const int* npjnv;    // slide-chain length of a non-simple dynamic node, 0 if static (nfn)
  const int* npjadr;   // offset into npjdof/npjac                                     (nfn)
  const int* npjdof;   // chain dof indices                                            (nnpj)
  const mjtNum* npjac; // 3 x npjnv constant world Jacobian per chain node             (3*nnpj)
  const mjtNum* nmass; // per-node effective mass (0 for static/interior nodes)        (nfn)
  mjtNum* narea;       // per-node active-patch weighted dual area                     (nfn)
  mjtNum* varea;       // per-point rest boundary dual area (lazy per flex)            (npt)
  char* fareadone;     // per-flex flag: rest dual areas computed                      (nfd)
  int* vxdof;          // per-point dynamic node dof bound (-1 = not yet computed)     (npt)
  mjtNum* nxbuf;       // scratch buffer for one flex's node positions                 (3*maxnode)
} ipcInterp;


// accumulate rest-state 2D CR1 shell bending stiffness trace floor into emass
static void ipc_shellBendElasticMass(const mjModel* m, mjData* d, int fi, int nelem, int nedge,
                                     const int* elem, const int* eedge, const int* edge,
                                     const int* edgeflap, const mjtNum* xpos0, mjtNum scale,
                                     mjtNum* emass) {
  if (nelem <= 0 || nedge <= 0) {
    return;
  }
  const mjtNum* M_base = m->flex_bending + m->flex_bendingadr[fi] + nedge;
  mj_markStack(d);
  mjtNum* grads = mjSTACKALLOC(d, 12*nedge, mjtNum);
  mjtByte* valid = mjSTACKALLOC(d, nedge, mjtByte);
  for (int e=0; e < nedge; e++) {
    valid[e] = 0;
    if (edgeflap[2*e] < 0 || edgeflap[2*e+1] < 0) continue;
    mjtNum grad[4][3];
    if (!mj_dihedralAngleGrad(xpos0 + 3*edge[2*e], xpos0 + 3*edge[2*e+1],
                              xpos0 + 3*edgeflap[2*e], xpos0 + 3*edgeflap[2*e+1],
                              NULL, grad)) {
      continue;
    }
    valid[e] = 1;
    mju_copy(grads + 12*e, &grad[0][0], 12);
  }
  for (int t=0; t < nelem; t++) {
    const mjtNum* Mt = M_base + mjSHELL_BEND_SIZE*t;
    if (mju_isZero(Mt, 6)) continue;
    int patch[6];
    int np = mj_shellBendPatch(elem + 3*t, eedge + 3*t, edgeflap, patch);
    mjtNum G[3][6][3];
    mju_zero(&G[0][0][0], 3*6*3);
    for (int k=0; k < 3; k++) {
      int ei = eedge[3*t+k];
      if (!valid[ei]) continue;
      if (edgeflap[2*ei] != elem[3*t+k] && edgeflap[2*ei+1] != elem[3*t+k]) continue;
      int ev[4] = {edge[2*ei], edge[2*ei+1], edgeflap[2*ei], edgeflap[2*ei+1]};
      const mjtNum* g = grads + 12*ei;
      for (int a=0; a < 4; a++) {
        for (int p=0; p < np; p++) {
          if (patch[p] == ev[a]) {
            mju_addTo3(G[k][p], g + 3*a);
            break;
          }
        }
      }
    }
    for (int p=0; p < np; p++) {
      mjtNum tr = 0;
      for (int c=0; c < 3; c++) {
        mjtNum g0 = G[0][p][c], g1 = G[1][p][c], g2 = G[2][p][c];
        tr += g0 * (Mt[0]*g0 + Mt[1]*g1 + Mt[2]*g2) +
              g1 * (Mt[1]*g0 + Mt[3]*g1 + Mt[4]*g2) +
              g2 * (Mt[2]*g0 + Mt[4]*g1 + Mt[5]*g2);
      }
      if (tr > 0 && patch[p] >= 0) emass[patch[p]] += scale * tr;
    }
  }
  mj_freeStack(d);
}


// compute rest-state elastic stiffness floor in mass units for a direct dim=2 flex from its StVK
// stretch metric and CR1 bending stencil; returns 1 if emass was written, 0 when skipped
static int ipc_flexVertElasticMass(const mjModel* m, mjData* d, int fi, mjtNum* emass) {
  int nv = m->flex_vertnum[fi];
  int nelem = m->flex_elemnum[fi];
  int nedge = m->flex_edgenum[fi];
  if (nv <= 0 || nelem <= 0 || m->flex_rigid[fi] || mjDISABLED(mjDSBL_SPRING)) {
    return 0;
  }
  int has_stretch = m->flex_edgeequality[fi] != 3 && mj_flexHasStiffness(m, fi);
  int has_bend = 0;
  if (m->flex_bendingadr[fi] >= 0 && nedge > 0) {
    const mjtNum* M_base = m->flex_bending + m->flex_bendingadr[fi] + nedge;
    has_bend = !mju_isZero(M_base, mjSHELL_BEND_SIZE * nelem);
  }
  if (!has_stretch && !has_bend) {
    return 0;
  }
  for (int lv=0; lv < nv; lv++) emass[lv] = 0;
  mjtNum scale = IPC_ELASTIC_MU_SCALE / (3 * mjFLEXCONTACT_OMEGA2);
  const int* elem = m->flex_elem + m->flex_elemdataadr[fi];
  const int* eedge = m->flex_elemedge + m->flex_elemedgeadr[fi];
  int ea = m->flex_edgeadr[fi];

  if (has_stretch) {
    const mjtNum* k = m->flex_stiffness + m->flex_stiffnessadr[fi];
    const mjtNum* rest = m->flexedge_length0 + ea;
    for (int t=0; t < nelem; t++) {
      const int* vert = elem + 3*t;
      const int* te = eedge + 3*t;
      const mjtNum* p = k + 21*t;
      mjtNum l0 = rest[te[0]], l1 = rest[te[1]], l2 = rest[te[2]];
      mjtNum q0 = l0*l0, q1 = l1*l1, q2 = l2*l2;

      // at rest (tension = 0), H_ii = 2 * sum_{a,b} s_ia*s_ib * M_ab * (e_a*e_b^T);
      // with e0 + e1 + e2 = 0 and s_ia*s_ib = -1 for a != b, -2*dot(e_a, e_b) = q_a + q_b - q_c
      mjtNum tr0 = 2 * (p[3]*q1 + p[4]*(q1 + q2 - q0) + p[5]*q2);
      mjtNum tr1 = 2 * (p[0]*q0 + p[2]*(q0 + q2 - q1) + p[5]*q2);
      mjtNum tr2 = 2 * (p[0]*q0 + p[1]*(q0 + q1 - q2) + p[3]*q1);
      if (tr0 > 0) emass[vert[0]] += scale * tr0;
      if (tr1 > 0) emass[vert[1]] += scale * tr1;
      if (tr2 > 0) emass[vert[2]] += scale * tr2;
    }
  }
  if (has_bend) {
    mj_markStack(d);
    mjtNum* xpos0 = mjSTACKALLOC(d, 3*nv, mjtNum);
    const mjtNum* vert0 = m->flex_vert0 + 3*m->flex_vertadr[fi];
    const mjtNum* fsize = m->flex_size + 3*fi;
    mjtNum sx = fsize[0] > mjMINVAL ? 2*fsize[0] : 0;
    mjtNum sy = fsize[1] > mjMINVAL ? 2*fsize[1] : 0;
    mjtNum sz = fsize[2] > mjMINVAL ? 2*fsize[2] : 0;
    for (int lv=0; lv < nv; lv++) {
      xpos0[3*lv+0] = sx * vert0[3*lv+0];
      xpos0[3*lv+1] = sy * vert0[3*lv+1];
      xpos0[3*lv+2] = sz * vert0[3*lv+2];
    }
    ipc_shellBendElasticMass(m, d, fi, nelem, nedge, elem, eedge,
                             m->flex_edge + 2*ea, m->flex_edgeflap + 2*ea,
                             xpos0, scale, emass);
    mj_freeStack(d);
  }
  return 1;
}


// Compute timestep- and solver-independent elastic stiffness floor in mass units for every node
// of interpolated flex fi directly from m->flex_stiffness (stored as -K, negative restoring-force
// convention):
//   emass[ln] = (IPC_ELASTIC_MU_SCALE / mjFLEXCONTACT_OMEGA2) * sum_fe (-tr(K_fe[ln, ln])) / 3.
// Reading the unscaled rest element stiffness avoids h*damping inflation and Newton-vs-CG CSR
// assembly differences, and tr(R K_aa R^T) = tr(K_aa) is exact under corotation.
static void ipc_flexNodeElasticMass(const mjModel* m, mjData* d, int fi, mjtNum* emass) {
  int nn = m->flex_nodenum[fi];
  for (int ln=0; ln < nn; ln++) emass[ln] = 0;
  if (mjDISABLED(mjDSBL_SPRING)) return;

  mjtNum scale = IPC_ELASTIC_MU_SCALE / (3 * mjFLEXCONTACT_OMEGA2);
  int order = m->flex_interp[fi];

  if (order < 0) {
    // shell cage mode: read rest stretch Hessian diagonal + bending stencil diagonal
    int nce = mj_flexCageElemNum(m, fi);
    int ncg = mj_flexCageEdgeNum(m, fi);
    int has_stretch = m->flex_edgeequality[fi] != 3 && mj_flexHasStiffness(m, fi);
    int has_bend = m->flex_bendingadr[fi] >= 0;
    if (has_stretch || has_bend) {
      mj_markStack(d);
      int *elems = NULL, *eedges = NULL, *ce = NULL, *cf = NULL;
      mj_flexCageTopoStack(m, d, fi, &elems, &eedges, &ce, has_bend ? &cf : NULL);
      if (has_stretch) {
        mjtNum* rest = mjSTACKALLOC(d, ncg, mjtNum);
        mjtNum* diag = mjSTACKALLOC(d, 6 * nn, mjtNum);
        mjtNum* off = mjSTACKALLOC(d, 9 * ncg, mjtNum);
        mj_flexCageEdgeLen0(m, fi, ce, ncg, rest);
        mj_flexCageHessian(m, NULL, fi, m->flex_node0 + 3 * m->flex_nodeadr[fi],
                           elems, eedges, ce, rest, diag, off);
        for (int ln=0; ln < nn; ln++) {
          mjtNum tr = diag[6 * ln + 0] + diag[6 * ln + 3] + diag[6 * ln + 5];
          if (tr > 0) emass[ln] += scale * tr;
        }
      }
      if (has_bend) {
        ipc_shellBendElasticMass(m, d, fi, nce, ncg, elems, eedges, ce, cf,
                                 m->flex_node0 + 3*m->flex_nodeadr[fi], scale, emass);
      }
      mj_freeStack(d);
    }
    return;
  }

  if (!mjd_flexInterp_processed(m, fi)) return;

  int cx = m->flex_cellnum[3 * fi + 0];
  int cy = m->flex_cellnum[3 * fi + 1];
  int cz = m->flex_cellnum[3 * fi + 2];
  int ny_g = cy * order + 1;
  int nz_g = cz * order + 1;
  int npe = (order + 1) * (order + 1) * (order + 1);
  int nelem = cx * cy * cz;
  int dim_e = 3 * npe;
  const mjtNum* K = m->flex_stiffness + m->flex_stiffnessadr[fi];

  int gindices[27];  // max npe = (2+1)^3 for quadratic 3D
  for (int fe=0; fe < nelem; fe++) {
    const mjtNum* k_elem = K + (size_t)fe * dim_e * dim_e;
    if (k_elem[0] == 0) continue;  // empty cell in volume mode
    int ci = fe / (cy * cz);
    int cj = (fe / cz) % cy;
    int ck = fe % cz;
    int local = 0;
    for (int li=0; li <= order; li++) {
      int gi_off = (ci * order + li) * ny_g * nz_g;
      for (int lj=0; lj <= order; lj++) {
        int gj_off = gi_off + (cj * order + lj) * nz_g + ck * order;
        for (int lk=0; lk <= order; lk++) {
          gindices[local++] = gj_off + lk;
        }
      }
    }
    for (int a=0; a < npe; a++) {
      int i0 = 3 * a;
      mjtNum tr = -(k_elem[(i0 + 0) * dim_e + (i0 + 0)] +
                    k_elem[(i0 + 1) * dim_e + (i0 + 1)] +
                    k_elem[(i0 + 2) * dim_e + (i0 + 2)]);
      if (tr > 0) emass[gindices[a]] += scale * tr;
    }
  }
}


// compute rest boundary dual area per vertex of a dim=2 or dim=3 flex; when physical is nonzero,
// scale normalized [0,1]^3 coordinates flex_vert0 by 2*flex_size to obtain physical area (m^2)
static void ipc_flexVertArea(const mjModel* m, int fk, mjtNum* varea, int physical) {
  int nv = m->flex_vertnum[fk], v0 = m->flex_vertadr[fk];
  for (int lv=0; lv < nv; lv++) varea[lv] = 0;
  int ntri = 0;
  const int* tri = NULL;
  if (m->flex_dim[fk] == 2) {
    ntri = m->flex_elemnum[fk];
    tri = m->flex_elem + m->flex_elemdataadr[fk];
  } else if (m->flex_dim[fk] == 3 && m->flex_shellnum[fk] > 0 && m->flex_shelldataadr[fk] >= 0) {
    ntri = m->flex_shellnum[fk];
    tri = m->flex_shell + m->flex_shelldataadr[fk];
  }
  const mjtNum* fsize = m->flex_size + 3 * fk;
  for (int t=0; t < ntri; t++) {
    int a = tri[3 * t + 0], b = tri[3 * t + 1], c = tri[3 * t + 2];
    const mjtNum* xa = m->flex_vert0 + 3 * (v0 + a);
    const mjtNum* xb = m->flex_vert0 + 3 * (v0 + b);
    const mjtNum* xc = m->flex_vert0 + 3 * (v0 + c);
    mjtNum ab[3], ac[3], cr[3];
    mju_sub3(ab, xb, xa);
    mju_sub3(ac, xc, xa);
    if (physical) {
      for (int k=0; k < 3; k++) {
        mjtNum s = 2 * fsize[k];
        ab[k] *= s;
        ac[k] *= s;
      }
    }
    mju_cross(cr, ab, ac);
    mjtNum a3 = ((mjtNum)1/6) * mju_norm3(cr);  // triangle area / 3
    varea[a] += a3;
    varea[b] += a3;
    varea[c] += a3;
  }
}


// effective interpolated vertex mass capped relative to max incident node mass
static mjtNum ipc_capInterpMass(mjtNum numer, mjtNum denom, mjtNum m_dyn_max) {
  mjtNum mv = numer / denom;
  mjtNum mcap = 10000 * m_dyn_max;
  return mv < mcap ? mv : mcap;
}


// lazily compute effective mass (1 / sum_j w_j^2 / m_j), rest dual areas (once per flex), and
// dynamic-dof count vxdof[v] for any interpolated-flex vertex touched by the active set aset
static void ipc_ensureInterpVerts(const mjModel* m, const ipcInterp* inp, const ipcCon* aset,
                                  int naset, const int* pt2flex, const int* pt2vg, mjtNum* mass) {
  if (!inp || !naset) return;
  for (int c=0; c < naset; c++) {
    int vv[4], nvv = mjc_pairVerts(vv, IPC_PAIR(&aset[c]));
    for (int p=0; p < nvv; p++) {
      int v = vv[p];
      if (inp->vxdof[v] >= 0) continue;
      int k = pt2flex[v], n0 = inp->fnadr[k];
      if (n0 < 0) {
        inp->vxdof[v] = 0;
        continue;
      }
      int fk = inp->flist[k];
      if (!inp->fareadone[k]) {
        inp->fareadone[k] = 1;
        ipc_flexVertArea(m, fk, inp->varea + inp->fxadr[k], /*physical=*/0);
      }
      int cnode[mjMAXFLEXINTERPW];
      mjtNum cweight[mjMAXFLEXINTERPW];
      int nn = mj_flexVertWeights(m, fk, pt2vg[v] - m->flex_vertadr[fk], cnode, cweight);
      mjtNum inv_m = 0, m_dyn_max = 0;
      int nd = 0;
      for (int q=0; q < nn; q++) {
        mjtNum wq = cweight[q];
        if (wq == 0) continue;
        int ni = n0 + cnode[q];
        if (inp->ndofadr[ni] >= 0) {
          nd += 3;
        } else if (inp->npjnv[ni] > 0) {
          nd += inp->npjnv[ni];
        } else {
          continue;
        }
        if (inp->nmass[ni] > 0) {
          inv_m += (wq * wq) / inp->nmass[ni];
          if (inp->nmass[ni] > m_dyn_max) m_dyn_max = inp->nmass[ni];
        }
      }
      inp->vxdof[v] = nd;
      if (inv_m > 0) {
        mass[v] = ipc_capInterpMass(1, inv_m, m_dyn_max);
      } else {
        mass[v] = 0;
      }
    }
  }
}


// Active-area effective mass for interpolated IPC flexes:
//   S_j^act = sum_{u active} |w_{u,j}| A_u,   m_v = A_v / sum_{j dyn} (|w_{v,j}| S_j^act / m_j).
// Reduces identically to 1 / sum(w_j^2 / m_j) for an isolated point contact (preserving stiffness
// on sharp bumps/ridges), while giving uniform surface-density stiffness m_v / A_v = m / S^act on
// flat, refined, or non-uniformly triangulated contact patches.
static void ipc_updateActiveAreaMass(const mjModel* m, mjData* d, const ipcInterp* inp,
                                     ipcCon* aset, int naset, const int* pt2flex,
                                     const int* pt2vg, int npt, int nfn, mjtNum* mass) {
  if (!inp || !naset) return;
  mj_markStack(d);
  char* vact = mjSTACKALLOC(d, npt > 0 ? npt : 1, char);
  char* vseen = mjSTACKALLOC(d, npt > 0 ? npt : 1, char);
  int* seenlist = mjSTACKALLOC(d, npt > 0 ? npt : 1, int);
  int nseen = 0;
  for (int i=0; i < npt; i++) {
    vact[i] = 0;
    vseen[i] = 0;
  }
  for (int i=0; i < nfn; i++) inp->narea[i] = 0;

  for (int c=0; c < naset; c++) {
    const ipcCon* con = &aset[c];
    if (con->dup_rep >= 0) continue;
    int vv[4], nvv = mjc_pairVerts(vv, IPC_PAIR(con));
    for (int p=0; p < nvv; p++) {
      int v = vv[p];
      if (inp->fnadr[pt2flex[v]] < 0) continue;
      if (!vseen[v]) {
        vseen[v] = 1;
        seenlist[nseen++] = v;
      }
    }
    mjtNum delta = con->delta;
    if (con->lam > 0 || con->ld0 - delta <= 3 * delta) {
      // mark only vertices with nonzero linearized contact weight so corner/edge hits do not
      // inflate S_j^act with uninvolved triangle vertices
      const int* liv = ipc_conVerts(con);
      for (int p=0; p < con->lniv; p++) {
        if (mju_abs(con->lcw[p]) <= (mjtNum)1e-6) continue;
        int v = liv[p];
        if (inp->fnadr[pt2flex[v]] < 0) continue;
        vact[v] = 1;
      }
    }
  }
  if (!nseen) {
    mj_freeStack(d);
    return;
  }

  // cache mj_flexVertWeights once per seen vertex across the area-accumulation and mass passes
  int maxw = inp->maxw;
  int* wnn = mjSTACKALLOC(d, nseen, int);
  int* wnode = mjSTACKALLOC(d, nseen * maxw, int);
  mjtNum* wval = mjSTACKALLOC(d, nseen * maxw, mjtNum);

  for (int i=0; i < nseen; i++) {
    int v = seenlist[i];
    int k = pt2flex[v], fk = inp->flist[k], n0 = inp->fnadr[k];
    int* cn = wnode + i * maxw;
    mjtNum* cw = wval + i * maxw;
    int nn = mj_flexVertWeights(m, fk, pt2vg[v] - m->flex_vertadr[fk], cn, cw);
    wnn[i] = nn;
    if (vact[v] && inp->varea[v] > 0) {
      mjtNum av = inp->varea[v];
      for (int q=0; q < nn; q++) {
        inp->narea[n0 + cn[q]] += mju_abs(cw[q]) * av;
      }
    }
  }

  for (int i=0; i < nseen; i++) {
    int v = seenlist[i];
    int k = pt2flex[v], n0 = inp->fnadr[k];
    int nn = wnn[i];
    const int* cn = wnode + i * maxw;
    const mjtNum* cw = wval + i * maxw;
    mjtNum inv_m = 0, inv_m_act = 0, m_dyn_max = 0;
    for (int q=0; q < nn; q++) {
      mjtNum wq = cw[q];
      if (wq == 0) continue;
      int ni = n0 + cn[q];
      if (inp->ndofadr[ni] < 0 && inp->npjnv[ni] <= 0) continue;
      if (inp->nmass[ni] > 0) {
        inv_m += (wq * wq) / inp->nmass[ni];
        if (inp->nmass[ni] > m_dyn_max) m_dyn_max = inp->nmass[ni];
        if (vact[v] && inp->narea[ni] > 0) {
          inv_m_act += mju_abs(wq) * inp->narea[ni] / inp->nmass[ni];
        }
      }
    }
    if (vact[v] && inv_m_act > 0 && inp->varea[v] > 0) {
      mass[v] = ipc_capInterpMass(inp->varea[v], inv_m_act, m_dyn_max);
    } else if (inv_m > 0) {
      mass[v] = ipc_capInterpMass(1, inv_m, m_dyn_max);
    } else {
      mass[v] = 0;
    }
  }
  // refresh cached AL stiffness on every active-set pair after updating interpolated vertex masses
  for (int c=0; c < naset; c++) {
    aset[c].mu = ipc_muPair(&aset[c], mass);
  }
  mj_freeStack(d);
}


// world points of a tangent: a free vertex from its slide dofs through its body frame, a point
// pinned to an articulated body from its constant all-slide point Jacobian at q_n, a point pinned
// to a static body where it is, and an interpolated flex by linear node advance followed by
// mj_flexInterpNodes + mj_flexInterpVert
static void ipc_points(const mjModel* m, const mjData* d, const mjtNum* w, const mjtNum* xold,
                       mjtNum h, int npt, const int* dofadr, const int* pbody, const int* pjnv,
                       const int* pjadr, const int* pjdof, const mjtNum* pjac, int npa,
                       const ipcInterp* inp, mjtNum* x) {
  for (int v=0; v < npt; v++) {
    if (dofadr[v] >= 0) {
      const mjtNum* R = d->xmat + 9 * pbody[v];  // slide dofs are in the body frame
      mjtNum dw[3];
      mju_mulMatVec3(dw, R, w + dofadr[v]);
      for (int c=0; c < 3; c++) x[3*v+c] = xold[3*v+c] + h * dw[c];
    } else if (npa && pjnv[v] > 0) {
      int NV = pjnv[v], a0 = pjadr[v];
      for (int c=0; c < 3; c++) {
        mjtNum s = 0;
        for (int j=0; j < NV; j++) s += pjac[3*a0+c*NV+j] * w[pjdof[a0+j]];
        x[3*v+c] = xold[3*v+c] + h * s;
      }
    } else {
      for (int c=0; c < 3; c++) x[3*v+c] = xold[3*v+c];
    }
  }
  if (inp) {
    for (int k=0; k < inp->nfd; k++) {
      int n0 = inp->fnadr[k];
      if (n0 < 0) continue;
      int fk = inp->flist[k];
      int nn = m->flex_nodenum[fk];
      mjtNum* nb = inp->nxbuf;
      for (int ln=0; ln < nn; ln++) {
        int ni = n0 + ln;
        int da = inp->ndofadr[ni];
        if (da >= 0) {
          mjtNum dw[3];
          mju_mulMatVec3(dw, d->xmat + 9 * inp->nbody[ni], w + da);
          for (int c=0; c < 3; c++) nb[3 * ln + c] = inp->nxold[3 * ni + c] + h * dw[c];
        } else if (inp->npjnv[ni] > 0) {
          int NV = inp->npjnv[ni], a0 = inp->npjadr[ni];
          for (int c=0; c < 3; c++) {
            mjtNum s = 0;
            for (int j=0; j < NV; j++) {
              s += inp->npjac[3 * a0 + c * NV + j] * w[inp->npjdof[a0 + j]];
            }
            nb[3 * ln + c] = inp->nxold[3 * ni + c] + h * s;
          }
        } else {
          for (int c=0; c < 3; c++) nb[3 * ln + c] = inp->nxold[3 * ni + c];
        }
      }
      mj_flexInterpNodes(m, fk, nb);
      mj_flexInterpVert(m, fk, nb, x + 3 * inp->fxadr[k]);
    }
  }
}


// return an owned dof driving IPC point v, falling back to the first owned dof (-1 if none)
static int ipc_pointOwnedDof(const mjModel* m, int v, const int* dofadr, const int* pjnv,
                             const int* pjadr, const int* pjdof, const int* pt2flex,
                             const ipcInterp* inp, const char* own) {
  if (dofadr[v] >= 0 && own[dofadr[v]]) {
    return dofadr[v];
  }
  if (pjnv[v] > 0 && own[pjdof[pjadr[v]]]) {
    return pjdof[pjadr[v]];
  }
  if (inp) {
    int k = pt2flex[v];
    int n0 = inp->fnadr[k];
    if (n0 >= 0) {
      int nn = m->flex_nodenum[inp->flist[k]];
      for (int ln=0; ln < nn; ln++) {
        int ni = n0 + ln;
        if (inp->ndofadr[ni] >= 0 && own[inp->ndofadr[ni]]) {
          return inp->ndofadr[ni];
        }
        if (inp->npjnv[ni] > 0 && own[inp->npjdof[inp->npjadr[ni]]]) {
          return inp->npjdof[inp->npjadr[ni]];
        }
      }
    }
  }
  for (int i=0; i < m->nv; i++) {
    if (own[i]) {
      return i;
    }
  }
  return -1;
}


// restore pre-friction smooth fields and detach temporary stack-backed contact metric rows
static void ipc_restoreFriction(mjData* d, const mjtNum* efm_c_saved,
                                const mjtNum* qacc_smooth_saved, int nv) {
  if (efm_c_saved) {
    mju_copy(d->efm_c, efm_c_saved, nv);
    mju_copy(d->qacc_smooth, qacc_smooth_saved, nv);
  }
  d->nefmcon = 0;
  d->efm_con_ind = NULL;
  d->efm_con_val = NULL;
  d->nefmconK = 0;
  d->efm_conK = NULL;
}


// The active pairs as contact rows of the constraint solver, appended after the native
// rows for one solve. A row's Jacobian is the pair's gap gradient over its vertex dofs, in the
// h^2-scaled units of the reference; its stiffness is the AL penalty; its reference puts the wall
// at lam/mu, so the solver's state test (J*qacc < aref) is the AL activity test.
// The arrays live on the caller's stack frame and the mjData pointers are swapped in and restored
// around the solve; the arrays the solver does not read (position, margin, impedance) are not built.
typedef struct {
  int nefc, nJ;
  int *type, *id, *rownnz, *rowadr, *rowsuper, *colind, *state;
  mjtNum *J, *D, *R, *floss, *aref, *force, *b;
} ipcEfcRows;

// append active pairs as frictionless efc rows on the caller's stack frame
//  mj_{mark/free}Stack in calling function
static void ipc_efcPublish(const mjModel* m, mjData* d, ipcEfcRows* saved, int npair,
                           const int* esnpt, const int* esbase, const mjtNum* esw,
                           const mjtNum* esD, const mjtNum* esref, const int* esxadr,
                           const int* esxnum, const int* esxdof, const mjtNum* esxval) {
  int nv = m->nv, sparse = mj_isSparse(m);
  int nefc0 = d->nefc, nJ0 = d->nJ;
  uint64_t max_num = ((uint64_t)INT_MAX < (uint64_t)(SIZE_MAX / sizeof(mjtNum)))
                         ? (uint64_t)INT_MAX
                         : (uint64_t)(SIZE_MAX / sizeof(mjtNum));
  uint64_t nefc1_u64 = (uint64_t)nefc0 + (uint64_t)npair;
  if (nefc1_u64 > max_num) {
    mjERROR("IPC constraint row count overflow (%llu rows)", (unsigned long long)nefc1_u64);
  }
  uint64_t nJ1_u64 = sparse ? (uint64_t)nJ0 : nefc1_u64 * (uint64_t)nv;
  if (sparse) {
    for (int c=0; c < npair; c++) {
      uint64_t add = (uint64_t)(3 * esnpt[c]) + (uint64_t)esxnum[c];
      if (add > max_num - nJ1_u64) {
        mjERROR("IPC constraint Jacobian nnz overflow");
      }
      nJ1_u64 += add;
    }
  } else if (nJ1_u64 > max_num) {
    mjERROR("IPC dense constraint Jacobian overflow (%llu entries)", (unsigned long long)nJ1_u64);
  }
  int nefc1 = (int)nefc1_u64;
  int nJ1 = (int)nJ1_u64;
  saved->nefc = nefc0;          saved->nJ = nJ0;
  saved->type = d->efc_type;    saved->id = d->efc_id;
  saved->rownnz = d->efc_J_rownnz;  saved->rowadr = d->efc_J_rowadr;
  saved->rowsuper = d->efc_J_rowsuper;  saved->colind = d->efc_J_colind;
  saved->state = d->efc_state;  saved->J = d->efc_J;
  saved->D = d->efc_D;          saved->R = d->efc_R;
  saved->floss = d->efc_frictionloss;  saved->aref = d->efc_aref;
  saved->force = d->efc_force;  saved->b = d->efc_b;
  int n1 = nefc1 > 0 ? nefc1 : 1, nJa = nJ1 > 0 ? nJ1 : 1;
  int* type = mjSTACKALLOC(d, n1, int);
  int* id = mjSTACKALLOC(d, n1, int);
  int* rownnz = mjSTACKALLOC(d, n1, int);
  int* rowadr = mjSTACKALLOC(d, n1, int);
  int* rowsuper = mjSTACKALLOC(d, n1, int);
  int* colind = mjSTACKALLOC(d, sparse ? nJa : 1, int);
  int* state = mjSTACKALLOC(d, n1, int);
  mjtNum* J = mjSTACKALLOC(d, nJa, mjtNum);
  mjtNum* D = mjSTACKALLOC(d, n1, mjtNum);
  mjtNum* R = mjSTACKALLOC(d, n1, mjtNum);
  mjtNum* floss = mjSTACKALLOC(d, n1, mjtNum);
  mjtNum* aref = mjSTACKALLOC(d, n1, mjtNum);
  mjtNum* force = mjSTACKALLOC(d, n1, mjtNum);
  mjtNum* b = mjSTACKALLOC(d, n1, mjtNum);
  // the native rows, as they are
  if (nefc0) {
    memcpy(type, d->efc_type, nefc0 * sizeof(int));
    memcpy(id, d->efc_id, nefc0 * sizeof(int));
    memcpy(state, d->efc_state, nefc0 * sizeof(int));
    memcpy(D, d->efc_D, nefc0 * sizeof(mjtNum));
    memcpy(R, d->efc_R, nefc0 * sizeof(mjtNum));
    memcpy(floss, d->efc_frictionloss, nefc0 * sizeof(mjtNum));
    memcpy(aref, d->efc_aref, nefc0 * sizeof(mjtNum));
    memcpy(force, d->efc_force, nefc0 * sizeof(mjtNum));
    if (sparse) {
      memcpy(rownnz, d->efc_J_rownnz, nefc0 * sizeof(int));
      memcpy(rowadr, d->efc_J_rowadr, nefc0 * sizeof(int));
      memcpy(rowsuper, d->efc_J_rowsuper, nefc0 * sizeof(int));
      if (nJ0) {
        memcpy(colind, d->efc_J_colind, nJ0 * sizeof(int));
        memcpy(J, d->efc_J, nJ0 * sizeof(mjtNum));
      }
    } else {
      memcpy(J, d->efc_J, (size_t)nefc0 * nv * sizeof(mjtNum));
    }
  }
  // the pairs: one row each, column indices ascending within the row
  int adr = nJ0;
  for (int c=0; c < npair; c++) {
    int r = nefc0 + c, n = 3 * esnpt[c] + esxnum[c];
    type[r] = mjCNSTR_CONTACT_FRICTIONLESS;
    id[r] = -1;  // no mjContact behind an AL pair
    state[r] = mjCNSTRSTATE_SATISFIED;
    force[r] = 0;
    D[r] = esD[c];
    R[r] = 1 / esD[c];
    floss[r] = 0;
    aref[r] = esref[c];
    if (sparse) {
      rowadr[r] = adr;
      rowsuper[r] = 0;
      for (int q=0; q < esnpt[c]; q++)
        for (int k=0; k < 3; k++) {
          colind[adr + 3*q + k] = esbase[IPC_NPT*c + q] + k;
          J[adr + 3*q + k] = esw[3*IPC_NPT*c + 3*q + k];
        }
      for (int i=0; i < esxnum[c]; i++) {  // the body-chain columns of pinned corners
        colind[adr + 3*esnpt[c] + i] = esxdof[esxadr[c] + i];
        J[adr + 3*esnpt[c] + i] = esxval[esxadr[c] + i];
      }
      // insertion sort of (colind, J); n is a few dozen at most
      ipc_sortColVal(colind + adr, J + adr, n);
      // merge repeated columns: the chains of two pinned corners on one body overlap
      int w = 0;
      for (int i=0; i < n; i++) {
        if (w > 0 && colind[adr + w - 1] == colind[adr + i]) {
          J[adr + w - 1] += J[adr + i];
        } else {
          colind[adr + w] = colind[adr + i];
          J[adr + w] = J[adr + i];
          w++;
        }
      }
      rownnz[r] = w;
      adr += w;
    } else {
      mjtNum* Jr = J + (size_t)r * nv;
      mju_zero(Jr, nv);
      for (int q=0; q < esnpt[c]; q++)
        for (int k=0; k < 3; k++)
          Jr[esbase[IPC_NPT*c + q] + k] = esw[3*IPC_NPT*c + 3*q + k];
      for (int i=0; i < esxnum[c]; i++)
        Jr[esxdof[esxadr[c] + i]] += esxval[esxadr[c] + i];
    }
  }
  d->efc_type = type;         d->efc_id = id;
  d->efc_J_rownnz = rownnz;   d->efc_J_rowadr = rowadr;
  d->efc_J_rowsuper = rowsuper;  d->efc_J_colind = colind;
  d->efc_state = state;       d->efc_J = J;
  d->efc_D = D;               d->efc_R = R;
  d->efc_frictionloss = floss;  d->efc_aref = aref;
  d->efc_force = force;       d->efc_b = b;
  d->nefc = nefc1;
  d->nJ = sparse ? adr : nJ1;
}


// generalized force of the published rows, J'*f over the rows appended after the native nefc0
static void ipc_efcRowForce(const mjModel* m, const mjData* d, int nefc0, mjtNum* res) {
  int nv = m->nv;
  mju_zero(res, nv);
  if (mj_isSparse(m)) {
    for (int r=nefc0; r < d->nefc; r++) {
      mjtNum f = d->efc_force[r];
      if (!f) continue;
      int adr = d->efc_J_rowadr[r], nnz = d->efc_J_rownnz[r];
      for (int a=0; a < nnz; a++)
        res[d->efc_J_colind[adr + a]] += d->efc_J[adr + a] * f;
    }
  } else {
    for (int r=nefc0; r < d->nefc; r++) {
      mjtNum f = d->efc_force[r];
      if (f) mju_addToScl(res, d->efc_J + (size_t)r * nv, f, nv);
    }
  }
}


// restore native mjData efc pointers saved by ipc_efcPublish
static void ipc_efcRestore(mjData* d, const ipcEfcRows* saved) {
  d->efc_type = saved->type;         d->efc_id = saved->id;
  d->efc_J_rownnz = saved->rownnz;   d->efc_J_rowadr = saved->rowadr;
  d->efc_J_rowsuper = saved->rowsuper;  d->efc_J_colind = saved->colind;
  d->efc_state = saved->state;       d->efc_J = saved->J;
  d->efc_D = saved->D;               d->efc_R = saved->R;
  d->efc_frictionloss = saved->floss;  d->efc_aref = saved->aref;
  d->efc_force = saved->force;       d->efc_b = saved->b;
  d->nefc = saved->nefc;
  d->nJ = saved->nJ;
}


// merit cost of the efc rows: exactly what the QP minimizes over them, evaluated at the trial
// acceleration by mj_constraintUpdate and put in position units like every other merit term;
// mutates d->efc_state, d->efc_force, and d->qfrc_constraint as a side effect
static mjtNum ipc_efcCost(const mjModel* m, mjData* d, const mjtNum* qacc, mjtNum h,
                          int nefc_qp) {
  int nefc = nefc_qp;  // the rows the QP minimized
  if (!nefc) return 0;
  mj_markStack(d);
  mjtNum* jar = mjSTACKALLOC(d, nefc, mjtNum);
  int savednefc = d->nefc;
  d->nefc = nefc;  // mj_mulJacVec/mj_constraintUpdate read d->nefc internally
  mj_mulJacVec(m, d, jar, qacc);
  mju_subFrom(jar, d->efc_aref, nefc);
  mjtNum cost = 0;
  mj_constraintUpdate(m, d, jar, &cost);
  d->nefc = savednefc;
  mj_freeStack(d);
  return h * h * cost;
}


// per-step adhesion descriptors (NULL when no IPC flex has flex_adhesion > 0)
typedef struct {
  int nfd;                     // number of IPC flexes
  int npt;                     // total IPC flex points
  const int* flist;            // IPC flex ids                                    (nfd)
  const int* flist1d;          // IPC flex ids when any 1D flex present, else NULL
  const int* fxadr;            // free-point offset of each IPC flex              (nfd)
  const int* pt2flex;          // point -> IPC flex slot                          (npt)
  const int* pt2vg;            // point -> global flex vertex                     (npt)
  const mjtNum* rad;           // per-point contact radius                        (npt)
  mjtNum ghat;                 // IPC detection band
  const mjtNum* da_flex;       // detachment range per IPC flex                   (nfd)
  mjtNum da_geom_max;          // max detachment range over sticky static geoms
  const mjtNum* varea;         // rest boundary dual area per point               (npt)
  mjtNum* vnrm;                // unit surface normal per point at xfree        (3*npt)
} ipcAdh;


// validate a detachment range (falling back to 2*ghat when gap <= 0); returns 0 if invalid
static inline mjtNum ipc_adhValidRange(mjtNum gap, mjtNum ghat) {
  mjtNum da = (isfinite(gap) && gap > 0) ? gap : 2 * ghat;
  if (!isfinite(da) || da <= mjMINVAL || IPC_ADH_PEAK * da <= mjMINVAL ||
      (1.0 - IPC_ADH_PEAK) * da <= mjMINVAL) {
    return 0;
  }
  return da;
}


// whether a pair is bonded via the existing AL multipliers (d->flexvert_lambda != 0) or physically
// touching (s0 <= touch tolerance): gates adhesion off for unbonded approaching pairs so they exert
// zero force at a distance until actual contact
static inline int ipc_adhPairBonded(const mjcFlexPair* pair, mjtNum lam, mjtNum s0, mjtNum delta,
                                    const int* pt2vg, const mjtNum* pal) {
  if (lam > 0 || s0 <= 1e-6 * delta) return 1;
  if (pair->type == mjcFLEX_VERT_GEOM) {
    return pal[pt2vg[pair->idx[0]]] != 0;
  }
  if (pair->type == mjcFLEX_VERT_TRI) {
    if (pal[pt2vg[pair->idx[0]]] == 0) return 0;
    return pal[pt2vg[pair->idx[1]]] != 0 || pal[pt2vg[pair->idx[2]]] != 0 ||
           pal[pt2vg[pair->idx[3]]] != 0;
  }
  return 0;
}


// update per-vertex adhesive midsurface reach from currently bonded vertices (0 when unbonded)
static void ipc_adhUpdateReach(const mjModel* m, const ipcAdh* adh, const mjtNum* pal,
                               mjtNum* adh_reach) {
  for (int k=0; k < adh->nfd; k++) {
    int fi = adh->flist[k], nv_k = m->flex_vertnum[fi], off = adh->fxadr[k];
    int va_k = m->flex_vertadr[fi];
    int dim_i = m->flex_dim[fi];
    mjtNum ri = m->flex_radius[fi];
    mjtNum da_f = adh->da_flex[k];
    mjtNum da_g = adh->da_geom_max;
    mjtNum da_v = da_f > da_g ? da_f : da_g;
    // adh->rad is uniform per flex (m->flex_radius) and adh->ghat matches mjc_candidatesTopo
    mjtNum st_g = dim_i == 1 ? ri : mjc_standoff(ri, IPC_DELTACAP);
    mjtNum st_f = st_g;
    if (da_f > 0 && ((dim_i >= 2 && ri <= 0) || adh->flist1d)) {
      for (int j=0; j < adh->nfd; j++) {
        if (j == k) continue;
        int fj = adh->flist[j];
        if (!(m->flex_contype[fi] & m->flex_conaffinity[fj]) &&
            !(m->flex_contype[fj] & m->flex_conaffinity[fi])) {
          continue;
        }
        int dim_j = m->flex_dim[fj];
        mjtNum rj = m->flex_radius[fj];
        mjtNum cand_st = 0;
        if (dim_i >= 2 && dim_j >= 2 && ri <= 0 && rj > 0) {
          // mjc_pairBand ignores zero radii when paired with a positive-radius flex
          cand_st = mjc_standoff(mju_min(rj, adh->ghat), IPC_DELTACAP);
        } else if (dim_i == 1 && dim_j >= 2) {
          // ipc_pairStandoff1d uses r_1d + mjc_standoff(r_2d3d, IPC_DELTACAP) (uncapped by ghat)
          cand_st = ri + mjc_standoff(rj, IPC_DELTACAP);
        } else if (dim_i >= 2 && dim_j == 1) {
          cand_st = st_g + rj;
        }
        if (cand_st > st_f) st_f = cand_st;
      }
    }
    mjtNum reach_g = da_g > 0 ? st_g + da_g : 0;
    mjtNum reach_f = da_f > 0 ? st_f + da_f : 0;
    mjtNum reach_v = reach_f > reach_g ? reach_f : reach_g;
    int any_bonded = 0;
    for (int lv=0; lv < nv_k; lv++) {
      int bonded = (da_v > 0 && pal[va_k + lv] != 0);
      adh_reach[off + lv] = bonded ? reach_v : 0;
      if (bonded) any_bonded = 1;
    }
    if (any_bonded && da_f > 0) {
      // propagate adhesive reach across each triangle's 3 vertices so unbonded corners of a
      // bonded sticky triangle still gather intervening VERT_TRI occlusion candidates
      int ntri = 0;
      const int* tri = NULL;
      if (dim_i == 2) {
        ntri = m->flex_elemnum[fi];
        tri = m->flex_elem + m->flex_elemdataadr[fi];
      } else if (dim_i == 3 && m->flex_shellnum[fi] > 0 &&
                 m->flex_shelldataadr[fi] >= 0) {
        ntri = m->flex_shellnum[fi];
        tri = m->flex_shell + m->flex_shelldataadr[fi];
      }
      for (int t=0; t < ntri; t++) {
        int a = tri[3 * t + 0], b = tri[3 * t + 1], c = tri[3 * t + 2];
        if (pal[va_k + a] != 0 || pal[va_k + b] != 0 || pal[va_k + c] != 0) {
          if (reach_f > adh_reach[off + a]) adh_reach[off + a] = reach_f;
          if (reach_f > adh_reach[off + b]) adh_reach[off + b] = reach_f;
          if (reach_f > adh_reach[off + c]) adh_reach[off + c] = reach_f;
        }
      }
    }
  }
}


// C^1 piecewise-quadratic RCC adhesive potential (Fang et al., TVCG 2024):
//   s = d - delta, d_p = 0.25 * d_a, G_pair = 0.5 * F_max * d_a
static inline mjtNum ipc_adhesionEnergy(mjtNum s, mjtNum fmax, mjtNum da) {
  if (s <= 0 || fmax <= 0 || da <= mjMINVAL) return 0;
  if (s >= da) return 0.5 * fmax * da;
  mjtNum dp = IPC_ADH_PEAK * da;
  if (dp <= mjMINVAL || da - dp <= mjMINVAL) return 0;
  if (s <= dp) {
    return 0.5 * (fmax / dp) * s * s;
  }
  mjtNum rem = da - s;
  return 0.5 * fmax * da - 0.5 * (fmax / (da - dp)) * rem * rem;
}


// exact nonlinear RCC adhesive energy of the active set evaluated at linearized gaps d_lin(x)
static mjtNum ipc_adhesionCost(const mjtNum* x, const mjtNum* xfree, const ipcCon* acon, int nacon,
                               const mjtNum* adh_fmax, const mjtNum* adh_da) {
  if (!adh_fmax) return 0;
  mjtNum E = 0;
  for (int c=0; c < nacon; c++) {
    if (adh_fmax[c] <= 0) continue;
    const ipcCon* con = &acon[c];
    if (con->dup_rep >= 0) continue;
    mjtNum s = con->ld0 - con->delta;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      for (int k=0; k < 3; k++)
        s += con->lcw[p] * con->ln[k] * (x[3 * v + k] - xfree[3 * v + k]);
    }
    E += ipc_adhesionEnergy(s, adh_fmax[c], adh_da[c]);
  }
  return E;
}


// area-weighted unit vertex normals at configuration x for sticky dim-2 IPC flexes
static void ipc_vertNormals(const mjModel* m, const ipcAdh* adh, const mjtNum* x) {
  for (int i=0; i < 3 * adh->npt; i++) adh->vnrm[i] = 0;
  for (int k=0; k < adh->nfd; k++) {
    int fk = adh->flist[k];
    if (m->flex_dim[fk] != 2 || m->flex_adhesion[fk] <= 0) continue;
    int off = adh->fxadr[k], ntri = m->flex_elemnum[fk];
    const int* tri = m->flex_elem + m->flex_elemdataadr[fk];
    for (int t=0; t < ntri; t++) {
      int a = off + tri[3 * t + 0], b = off + tri[3 * t + 1], c = off + tri[3 * t + 2];
      mjtNum ab[3], ac[3], cr[3];
      mju_sub3(ab, x + 3 * b, x + 3 * a);
      mju_sub3(ac, x + 3 * c, x + 3 * a);
      mju_cross(cr, ab, ac);
      mju_addTo3(adh->vnrm + 3 * a, cr);
      mju_addTo3(adh->vnrm + 3 * b, cr);
      mju_addTo3(adh->vnrm + 3 * c, cr);
    }
    int nv = m->flex_vertnum[fk];
    for (int lv=0; lv < nv; lv++)
      mju_normalize3(adh->vnrm + 3 * (off + lv));
  }
}


// return 1 if open segment orig + t*dir, t in (t_eps, d_c - t_eps), pierces triangle (A, B, C)
// using Moller-Trumbore with a small barycentric guard so shared interior diagonals cannot leak
static int ipc_segHitsTri(const mjtNum orig[3], const mjtNum dir[3], mjtNum d_c,
                          const mjtNum A[3], const mjtNum B[3], const mjtNum C[3]) {
#ifdef mjUSESINGLE
  const mjtNum det_eps2 = 1e-10f;  // (~84 * FLT_EPSILON)^2: reject grazing or degenerate hits
  const mjtNum bary_eps = 1e-4f;   // matches mjRAY_BOUNDEPS for float32 rounding on shared edges
#else
  const mjtNum det_eps2 = 1e-16;   // (1e-8)^2: reject grazing or degenerate hits
  const mjtNum bary_eps = 1e-6;    // guard shared interior diagonals against rounding
#endif
  mjtNum e1[3], e2[3], pvec[3], tvec[3], qvec[3];
  mju_sub3(e1, B, A);
  mju_sub3(e2, C, A);
  mju_cross(pvec, dir, e2);
  mjtNum det = mju_dot3(e1, pvec);
  mjtNum scale2 = mju_dot3(e1, e1) * mju_dot3(e2, e2);
  if (!(mju_abs(det) > mjMINVAL) || !(det*det > det_eps2*scale2)) {
    return 0;
  }
  mjtNum inv = 1 / det;
  mju_sub3(tvec, orig, A);
  mjtNum u = mju_dot3(tvec, pvec) * inv;
  if (!(u >= -bary_eps && u <= 1 + bary_eps)) {
    return 0;
  }
  mju_cross(qvec, tvec, e1);
  mjtNum w = mju_dot3(dir, qvec) * inv;
  if (!(w >= -bary_eps && u + w <= 1 + bary_eps)) {
    return 0;
  }
  mjtNum t = mju_dot3(e2, qvec) * inv;
  mjtNum t_eps = (mjtNum)1e-4 * d_c;
  return t > t_eps && t < d_c - t_eps;
}


// smooth C^1 angular weight for one-sided sticky faces (0 at LO, 1 at HI)
static inline mjtNum ipc_adhSideWeight(mjtNum cos_align) {
  const mjtNum lo = (mjtNum)IPC_ADH_SIDE_COS_LO;
  const mjtNum hi = (mjtNum)IPC_ADH_SIDE_COS_HI;
  if (cos_align <= lo) {
    return 0;
  }
  if (cos_align >= hi) {
    return 1;
  }
  mjtNum t = (cos_align - lo) / (hi - lo);
  return t * t * (3 - 2 * t);
}


// compute per-pair adhesive peak force F_max and detachment range d_a at xfree; for flex-flex
// vertex-triangle pairs, keep only the closest valid triangle per (vertex, target flex), halve the
// vertex dual area so both opposing vertex->triangle directions sum to the true area, and suppress
// pairs whose segment to the witness is occluded by a closer colliding triangle in aset
static void ipc_buildAdhParams(const mjModel* m, mjData* d, const ipcAdh* adh,
                               const ipcCon* aset, int naset, const mjtNum* xfree,
                               mjtNum* adh_fmax, mjtNum* adh_da) {
  if (!adh || naset <= 0) {
    return;
  }
  ipc_vertNormals(m, adh, xfree);
  for (int c=0; c < naset; c++) {
    adh_fmax[c] = 0;
    adh_da[c] = 0;
  }
  int use_2d = (adh->nfd > 0 && adh->npt <= 65536 / adh->nfd);
  int nbest = use_2d ? adh->npt * adh->nfd : adh->npt;
  mj_markStack(d);
  int* best_c = mjSTACKALLOC(d, nbest > 0 ? nbest : 1, int);
  for (int i=0; i < nbest; i++) best_c[i] = -1;

  int any_adh = 0, any_vt = 0;
  for (int c=0; c < naset; c++) {
    const ipcCon* con = &aset[c];
    if (con->type == mjcFLEX_VERT_TRI) any_vt = 1;
    if (con->dup_rep >= 0 || mju_dot3(con->ln, con->ln) < 0.25) continue;

    if (con->type == mjcFLEX_VERT_GEOM) {
      int v = con->idx[0], k = adh->pt2flex[v], f = adh->flist[k], g = con->gi;
      if (g < 0 || g >= m->ngeom) continue;
      int p_f = m->flex_priority[f], p_g = m->geom_priority[g];

      mjtNum delta = ipc_pairStandoff(m, adh->pt2flex, adh->flist1d, IPC_PAIR(con), adh->rad,
                                      adh->ghat);
      mjtNum s0 = con->ld0 - delta;

      mjtNum f_flex = 0, da_f = adh->da_flex[k];
      mjtNum sigma = m->flex_adhesion[f];
      if (p_f >= p_g && isfinite(sigma) && sigma > 0 && da_f > mjMINVAL) {
        mjtNum area = adh->varea[v];
        if (area > 0) {
          int side = m->flex_adhesionside[f];
          mjtNum side_w = 1;
          if (side != 0 && m->flex_dim[f] == 2) {
            // con->ln points from geom toward vertex v; -con->ln points from v toward geom
            mjtNum sgn = (side == 1) ? 1 : -1;
            mjtNum dot = -mju_dot3(con->ln, adh->vnrm + 3 * v);
            side_w = ipc_adhSideWeight(sgn * dot);
          }
          if (side_w > 0) f_flex = sigma * area * side_w;
        }
      }

      mjtNum f_geom = 0, da_g = 0;
      mjtNum g_adh = m->geom_adhesion[g];
      if (p_g >= p_f && isfinite(g_adh) && g_adh > 0) {
        da_g = ipc_adhValidRange(m->geom_gap[g], adh->ghat);
        if (da_g > mjMINVAL) f_geom = g_adh;
      }

      // mix in force space respecting priority, matching mj_contactParam
      mjtNum fmax = 0, da = 0;
      if (p_g > p_f) {
        fmax = f_geom;
        da = da_g;
      } else if (p_f > p_g) {
        fmax = f_flex;
        da = da_f;
      } else {
        fmax = f_flex + f_geom;
        if (f_flex > 0 && da_f > da) da = da_f;
        if (f_geom > 0 && da_g > da) da = da_g;
      }
      if (!isfinite(fmax) || fmax <= 0 || da <= mjMINVAL || s0 >= da) continue;
      if (!ipc_adhPairBonded(IPC_PAIR(con), con->lam, s0, delta, adh->pt2vg, d->flexvert_lambda)) {
        continue;
      }
      mjtNum dp = IPC_ADH_PEAK * da;
      if (dp <= mjMINVAL || da - dp <= mjMINVAL || !(fmax / dp > mjMINVAL) ||
          !isfinite(fmax / dp) || !isfinite(fmax / (da - dp))) {
        continue;
      }
      adh_fmax[c] = fmax;
      adh_da[c] = da;
      any_adh = 1;
    } else if (con->type == mjcFLEX_VERT_TRI) {
      int v = con->idx[0], A = con->idx[1], B = con->idx[2], C = con->idx[3];
      int k1 = adh->pt2flex[v], f1 = adh->flist[k1];
      int k2 = adh->pt2flex[A], f2 = adh->flist[k2];
      int p1 = m->flex_priority[f1], p2 = m->flex_priority[f2];
      mjtNum s1 = (p1 >= p2 && isfinite(m->flex_adhesion[f1]) && adh->da_flex[k1] > mjMINVAL)
                      ? m->flex_adhesion[f1]
                      : 0;
      mjtNum s2 = (p2 >= p1 && isfinite(m->flex_adhesion[f2]) && adh->da_flex[k2] > mjMINVAL)
                      ? m->flex_adhesion[f2]
                      : 0;
      if (s1 <= 0 && s2 <= 0) continue;
      mjtNum delta = ipc_pairStandoff(m, adh->pt2flex, adh->flist1d, IPC_PAIR(con), adh->rad,
                                      adh->ghat);
      mjtNum s0 = con->ld0 - delta;
      mjtNum da_max = 0;
      if (s1 > 0 && adh->da_flex[k1] > da_max) da_max = adh->da_flex[k1];
      if (s2 > 0 && adh->da_flex[k2] > da_max) da_max = adh->da_flex[k2];
      if (da_max <= mjMINVAL || s0 >= da_max ||
          !ipc_adhPairBonded(IPC_PAIR(con), con->lam, s0, delta, adh->pt2vg,
                             d->flexvert_lambda)) {
        continue;
      }

      mjtNum ab[3], ac[3], nt[3];
      mju_sub3(ab, xfree + 3 * B, xfree + 3 * A);
      mju_sub3(ac, xfree + 3 * C, xfree + 3 * A);
      mju_cross(nt, ab, ac);
      mjtNum nnorm = mju_normalize3(nt);
      if (nnorm < mjMINVAL) continue;
      // cap by target triangle area so a coarse 3D vertex cannot inflate adhesion on a narrow strip
      mjtNum area = mju_min(0.5 * adh->varea[v], 0.5 * nnorm);
      if (area <= 0) continue;

      // self-adhesion face-alignment filter: reject in-plane second-ring neighbors
      if (f1 == f2 && m->flex_dim[f1] == 2) {
        if (mju_abs(mju_dot3(con->ln, nt)) <= IPC_ADH_SELF_COS ||
            mju_abs(mju_dot3(con->ln, adh->vnrm + 3 * v)) <= IPC_ADH_SELF_COS) {
          continue;
        }
      }

      // one-sided gates: con->ln points from triangle (f2) toward vertex v (f1)
      if (s1 > 0 && m->flex_adhesionside[f1] != 0 && m->flex_dim[f1] == 2) {
        mjtNum sgn1 = (m->flex_adhesionside[f1] == 1) ? 1 : -1;
        mjtNum dot1 = -mju_dot3(con->ln, adh->vnrm + 3 * v);
        s1 *= ipc_adhSideWeight(sgn1 * dot1);
      }
      if (s2 > 0 && m->flex_adhesionside[f2] != 0 && m->flex_dim[f2] == 2) {
        mjtNum sgn2 = (m->flex_adhesionside[f2] == 1) ? 1 : -1;
        mjtNum dot2 = mju_dot3(con->ln, nt);
        s2 *= ipc_adhSideWeight(sgn2 * dot2);
      }
      mjtNum sigma, da;
      if (s1 > s2 || (s1 == s2 && adh->da_flex[k1] >= adh->da_flex[k2])) {
        sigma = s1;
        da = adh->da_flex[k1];
      } else {
        sigma = s2;
        da = adh->da_flex[k2];
      }
      if (!isfinite(sigma) || sigma <= 0 || da <= mjMINVAL || s0 >= da) continue;
      mjtNum fmax = sigma * area;
      mjtNum dp = IPC_ADH_PEAK * da;
      if (!isfinite(fmax) || fmax <= 0 || dp <= mjMINVAL || da - dp <= mjMINVAL ||
          !(fmax / dp > mjMINVAL) || !isfinite(fmax / dp) || !isfinite(fmax / (da - dp))) {
        continue;
      }

      int slot = use_2d ? (v * adh->nfd + k2) : v;
      int prev = best_c[slot];
      if (prev >= 0) {
        if (con->ld0 < aset[prev].ld0) {
          adh_fmax[prev] = 0;
          adh_da[prev] = 0;
          best_c[slot] = c;
          adh_fmax[c] = fmax;
          adh_da[c] = da;
        }
      } else {
        best_c[slot] = c;
        adh_fmax[c] = fmax;
        adh_da[c] = da;
        any_adh = 1;
      }
    }
  }
  mj_freeStack(d);

  // early-out when no pair is adhesively active or no VERT_TRI occluders exist
  if (!any_adh || !any_vt || adh->npt <= 0) {
    return;
  }

  // index all VERT_TRI pairs per vertex, keeping seam-deduped entries and non-adhesive liners;
  // intentionally O(naset): only triangles in aset can occlude, so a non-adhesive liner beyond
  // its repulsion band will not occlude a longer-range adhesive bond
  mj_markStack(d);
  int* vhead = mjSTACKALLOC(d, adh->npt, int);
  int* vnext = mjSTACKALLOC(d, naset, int);
  for (int i=0; i < adh->npt; i++) vhead[i] = -1;
  for (int o=0; o < naset; o++) {
    if (aset[o].type != mjcFLEX_VERT_TRI) continue;
    int v = aset[o].idx[0];
    vnext[o] = vhead[v];
    vhead[v] = o;
  }

  // suppress adhesive pairs whose segment x_v -> x_v - ld0*ln pierces an intervening triangle
  for (int c=0; c < naset; c++) {
    if (adh_fmax[c] <= 0) continue;
    const ipcCon* con = &aset[c];
    if (con->type != mjcFLEX_VERT_TRI && con->type != mjcFLEX_VERT_GEOM) continue;
    mjtNum d_c = con->ld0;
    if (!(d_c > mjMINVAL) || mju_dot3(con->ln, con->ln) < 0.25) continue;
    int v = con->idx[0];
    int kv = adh->pt2flex[v], fv = adh->flist[kv];
    int kc = (con->type == mjcFLEX_VERT_TRI) ? adh->pt2flex[con->idx[1]] : -1;
    const mjtNum* orig = xfree + 3*v;
    mjtNum dir[3] = {-con->ln[0], -con->ln[1], -con->ln[2]};

    // also scan target-triangle vertex lists for a third flex skipped against v (e.g. static liner
    // on static substrate, or shorter non-sticky reach) when v's collision mask accepts it
    int nq = (con->type == mjcFLEX_VERT_TRI && adh->nfd >= 3) ? 4 : 1;
    int occluded = 0;
    for (int q=0; q < nq && !occluded; q++) {
      for (int o=vhead[con->idx[q]]; o >= 0; o = vnext[o]) {
        if (o == c) continue;
        const ipcCon* occ = &aset[o];
        if (q == 0 && occ->ld0 >= d_c) continue;
        int ia = occ->idx[1], ib = occ->idx[2], ic = occ->idx[3];
        if (ia == v || ib == v || ic == v) continue;
        int ko = adh->pt2flex[ia];
        // skip target flex; self-occlusion of self-adhesion (kv == kc) is intentionally omitted
        if (ko == kc) continue;
        if (q > 0) {
          if (ko == kv) continue;
          int fo = adh->flist[ko];
          if (!(m->flex_contype[fv] & m->flex_conaffinity[fo]) &&
              !(m->flex_contype[fo] & m->flex_conaffinity[fv])) {
            continue;
          }
        }
        if (ipc_segHitsTri(orig, dir, d_c, xfree + 3*ia, xfree + 3*ib, xfree + 3*ic)) {
          adh_fmax[c] = 0;
          adh_da[c] = 0;
          occluded = 1;
          break;
        }
      }
    }
  }
  mj_freeStack(d);
}


// detachment range of a candidate pair if currently bonded and adhesive, 0 otherwise
static inline mjtNum ipc_candAdhRange(const mjModel* m, const ipcAdh* adh, const mjtNum* pal,
                                      const mjcFlexPair* pair) {
  if (!adh) return 0;
  if (pair->type == mjcFLEX_VERT_GEOM) {
    int v = pair->idx[0], k = adh->pt2flex[v], f = adh->flist[k], g = pair->g;
    if (pal[adh->pt2vg[v]] == 0 || g < 0 || g >= m->ngeom) return 0;
    int p_f = m->flex_priority[f], p_g = m->geom_priority[g];
    mjtNum da_f = (p_f >= p_g && isfinite(m->flex_adhesion[f]) && m->flex_adhesion[f] > 0)
                      ? adh->da_flex[k]
                      : 0;
    mjtNum da_g = (p_g >= p_f && isfinite(m->geom_adhesion[g]) && m->geom_adhesion[g] > 0)
                      ? ipc_adhValidRange(m->geom_gap[g], adh->ghat)
                      : 0;
    return da_f > da_g ? da_f : da_g;
  }
  if (pair->type == mjcFLEX_VERT_TRI) {
    int v = pair->idx[0];
    if (pal[adh->pt2vg[v]] == 0) return 0;
    if (pal[adh->pt2vg[pair->idx[1]]] == 0 && pal[adh->pt2vg[pair->idx[2]]] == 0 &&
        pal[adh->pt2vg[pair->idx[3]]] == 0) {
      return 0;
    }
    int k1 = adh->pt2flex[v], f1 = adh->flist[k1];
    int k2 = adh->pt2flex[pair->idx[1]], f2 = adh->flist[k2];
    int p1 = m->flex_priority[f1], p2 = m->flex_priority[f2];
    mjtNum da = 0;
    if (p1 >= p2 && isfinite(m->flex_adhesion[f1]) && m->flex_adhesion[f1] > 0 &&
        adh->da_flex[k1] > da) {
      da = adh->da_flex[k1];
    }
    if (p2 >= p1 && isfinite(m->flex_adhesion[f2]) && m->flex_adhesion[f2] > 0 &&
        adh->da_flex[k2] > da) {
      da = adh->da_flex[k2];
    }
    return da;
  }
  return 0;
}


// solve effective-metric smooth acceleration: (M + S)*qacc_smooth = qfrc_smooth + efm_c + efm_ca
static void ipc_solveSmooth(const mjModel* m, mjData* d) {
  mj_markStack(d);
  mjtNum* qfrc_eff = mjSTACKALLOC(d, m->nv, mjtNum);
  mju_add(qfrc_eff, d->qfrc_smooth, d->efm_c, m->nv);
  if (d->efm_ca) mju_addTo(qfrc_eff, d->efm_ca, m->nv);
  mj_effSolve(m, d, d->qacc_smooth, qfrc_eff);
  mj_freeStack(d);
}


// non-Gauss terms of the merit at (xt, qacc): native constraints, contact, and adhesion
static mjtNum ipc_nonGaussMerit(const mjModel* m, mjData* d, const mjtNum* xt, const mjtNum* qacc,
                                const mjtNum* xfree, mjtNum h, int nefc_qp, const ipcCon* acon,
                                int nacon, const mjtNum* adh_fmax, const mjtNum* adh_da) {
  return ipc_efcCost(m, d, qacc, h, nefc_qp) +
         ipc_contactCost(xt, xfree, acon, nacon) +
         ipc_adhesionCost(xt, xfree, acon, nacon, adh_fmax, adh_da);
}


// the merit at a trial state (tangent wt, its world points xt): the solve's objective
static mjtNum ipc_merit(const mjModel* m, mjData* d, const mjtNum* xt, const mjtNum* wt,
                        const char* own, const mjtNum* xfree, mjtNum h, int nefc_qp,
                        const ipcCon* acon, int nacon, const mjtNum* adh_fmax,
                        const mjtNum* adh_da) {
  mj_markStack(d);
  mjtNum* qacc = mjSTACKALLOC(d, m->nv, mjtNum);
  ipc_tangentQacc(m, d, wt, own, h, qacc);
  mjtNum E = ipc_gaussCost(m, d, qacc, h) +
             ipc_nonGaussMerit(m, d, xt, qacc, xfree, h, nefc_qp, acon, nacon, adh_fmax, adh_da);
  mj_freeStack(d);
  return E;
}


// friction coefficient of a pair, by the engine's rule for mixing two surfaces' parameters
// (mj_contactParam); 0 for a pair whose contact dimension leaves it frictionless
static mjtNum ipc_pairFriction(const mjModel* m, const ipcCon* con, const int* pt2flex,
                               const int* flist) {
  int vv[4], nvv = mjc_pairVerts(vv, IPC_PAIR(con));
  int f1 = flist[pt2flex[vv[0]]], f2 = flist[pt2flex[vv[nvv - 1]]];
  int condim;
  mjtNum solref[mjNREF], solimp[mjNIMP], friction[5], adhesion;
  if (con->type == mjcFLEX_VERT_TRI || con->type == mjcFLEX_EDGE_EDGE) {
    mj_contactParam(m, &condim, solref, solimp, friction, &adhesion, -1, -1, f1, f2);
  } else {
    mj_contactParam(m, &condim, solref, solimp, friction, &adhesion, con->gi, -1, -1, f1);
  }
  return condim >= 3 ? friction[0] : 0;
}


// add x at column c of a sparse row kept ascending and unique; returns the row's new length
static int ipc_rowAdd(int* colind, mjtNum* val, int n, int c, mjtNum x) {
  int i = 0;
  while (i < n && colind[i] < c) i++;
  if (i < n && colind[i] == c) {
    val[i] += x;
    return n;
  }
  for (int j=n; j > i; j--) {
    colind[j] = colind[j - 1];
    val[j] = val[j - 1];
  }
  colind[i] = c;
  val[i] = x;
  return n + 1;
}


// find the 1D chain element of flex f matching flex-local vertices (la, lb), -1 if none
// (mj_rodEdgeTwistJnt only maps chain edges, for which mj_rodVertElem on the two endpoints hits)
static int ipc_rodEdgeElem(const mjModel* m, int f, int la, int lb) {
  const int* elem = m->flex_elem + m->flex_elemdataadr[f];
  int elemnum = m->flex_elemnum[f];
  int tries[2] = {mj_rodVertElem(m, f, la), mj_rodVertElem(m, f, lb)};
  for (int k=0; k < 2; k++) {
    int e = tries[k];
    if (e >= 0 && e < elemnum) {
      int v0 = elem[2 * e], v1 = elem[2 * e + 1];
      if ((v0 == la && v1 == lb) || (v0 == lb && v1 == la)) {
        return e;
      }
    }
  }
  return -1;
}


// add the DER axial-twist lever-arm entry of element elem of circular 1D flex f to a tangent row
// along world direction t with gap normal nrm: on both sides of a pair (side +1 has lever -r*nrm,
// side -1 has lever +r*nrm) the relative surface slip along t is -sgn_chain * r * ((e x nrm).t)
static int ipc_addRodTwist(const mjModel* m, const mjData* d, int f, int elem,
                           const mjtNum nrm[3], const mjtNum t[3],
                           int* colind, mjtNum* val, int n) {
  if (elem < 0) return n;
  int sgn_chain = 1;
  int jnt = mj_rodEdgeTwistJnt(m, f, elem, &sgn_chain);
  if (jnt < 0) return n;
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + 2 * elem;
  int va = m->flex_vertadr[f];
  mjtNum evec[3];
  mju_sub3(evec, d->flexvert_xpos + 3 * (va + edata[1]),
           d->flexvert_xpos + 3 * (va + edata[0]));
  if (mju_normalize3(evec) < mjMINVAL) return n;
  mjtNum e_cross_n[3];
  mju_cross(e_cross_n, evec, nrm);
  mjtNum w = -sgn_chain * m->flex_radius[f] * mju_dot3(e_cross_n, t);
  if (w == 0) return n;
  return ipc_rowAdd(colind, val, n, m->jnt_dofadr[jnt], w);
}


// accumulate interpolated-flex vertex weights of a pair onto global IPC node indices (fnadr + ln)
// and scatter scale * (J_node^T * dir) into a sorted unique sparse DOF row (colind, val)
static int ipc_addInterpRow(const mjModel* m, const mjData* d, const ipcCon* con,
                            const mjtNum dir[3], mjtNum scale, const int* pt2flex,
                            const int* pt2vg, const ipcInterp* inp, int* colind, mjtNum* val,
                            int n) {
  int pnode[4 * mjMAXFLEXINTERPW];
  mjtNum pnw[4 * mjMAXFLEXINTERPW];
  int npn = 0;
  const int* liv = ipc_conVerts(con);
  for (int p=0; p < con->lniv; p++) {
    int v = liv[p];
    int k = pt2flex[v];
    int n0 = inp->fnadr[k];
    if (n0 < 0) continue;
    int fk = inp->flist[k];
    int cnode[mjMAXFLEXINTERPW];
    mjtNum cweight[mjMAXFLEXINTERPW];
    int nn = mj_flexVertWeights(m, fk, pt2vg[v] - m->flex_vertadr[fk], cnode, cweight);
    mjtNum lcw = con->lcw[p];
    for (int q=0; q < nn; q++) {
      mjtNum w = lcw * cweight[q];
      if (w == 0) continue;
      int ni = n0 + cnode[q];
      if (inp->ndofadr[ni] < 0 && inp->npjnv[ni] <= 0) continue;  // static node
      npn = ipc_rowAdd(pnode, pnw, npn, ni, w);
    }
  }
  for (int i=0; i < npn; i++) {
    mjtNum w = pnw[i] * scale;
    if (w == 0) continue;
    int ni = pnode[i];
    if (inp->ndofadr[ni] >= 0) {
      mjtNum Rtd[3];
      mju_mulMatTVec3(Rtd, d->xmat + 9 * inp->nbody[ni], dir);
      for (int c=0; c < 3; c++) {
        n = ipc_rowAdd(colind, val, n, inp->ndofadr[ni] + c, w * Rtd[c]);
      }
    } else if (inp->npjnv[ni] > 0) {
      int NV = inp->npjnv[ni], a0 = inp->npjadr[ni];
      for (int j=0; j < NV; j++) {
        mjtNum dj = 0;
        for (int c=0; c < 3; c++) dj += dir[c] * inp->npjac[3 * a0 + c * NV + j];
        n = ipc_rowAdd(colind, val, n, inp->npjdof[a0 + j], w * dj);
      }
    }
  }
  return n;
}


// one tangent row of a pair over the model's dofs: the pair's gap-gradient weights along the
// world direction t, a free vertex through its slide dofs, a point pinned to an articulated body
// through its chain (a point pinned to a static body has no dofs), interpolated flex vertices
// through their lattice node weights, and for circular 1D DER rods the explicit axial-twist DOF
// lever arm. Returns its length
static int ipc_tangentRow(const mjModel* m, const mjData* d, const ipcCon* con, const mjtNum* t,
                          const int* dofadr, const int* pbody, const int* pjnv, const int* pjadr,
                          const int* pjdof, const mjtNum* pjac, const int* pt2flex,
                          const int* flist1d, const int* pt2vg, const ipcInterp* inp,
                          int* colind, mjtNum* val) {
  int n = 0;
  const int* liv = ipc_conVerts(con);
  for (int p=0; p < con->lniv; p++) {
    int v = liv[p];
    if (dofadr[v] >= 0) {
      mjtNum Rtt[3];
      mju_mulMatTVec3(Rtt, d->xmat + 9 * pbody[v], t);  // slide dofs are in the body frame
      for (int k=0; k < 3; k++)
        n = ipc_rowAdd(colind, val, n, dofadr[v] + k, con->lcw[p] * Rtt[k]);
    } else if (pjnv[v] > 0) {
      int NV = pjnv[v], a0 = pjadr[v];
      for (int j=0; j < NV; j++) {
        mjtNum tj = 0;
        for (int k=0; k < 3; k++) tj += t[k] * pjac[3 * a0 + k * NV + j];
        n = ipc_rowAdd(colind, val, n, pjdof[a0 + j], con->lcw[p] * tj);
      }
    }
  }
  if (inp) {
    n = ipc_addInterpRow(m, d, con, t, 1.0, pt2flex, pt2vg, inp, colind, val, n);
  }
  if (flist1d) {
    if (con->type == mjcFLEX_VERT_TRI || con->type == mjcFLEX_VERT_GEOM) {
      int v = con->idx[0];
      int f = flist1d[pt2flex[v]];
      if (m->flex_dim[f] == 1 && mj_rodHasTwist(m, f)) {
        int elem = mj_rodVertElem(m, f, pt2vg[v] - m->flex_vertadr[f]);
        n = ipc_addRodTwist(m, d, f, elem, con->ln, t, colind, val, n);
      }
    } else if (con->type == mjcFLEX_EDGE_EDGE) {
      for (int s=0; s < 2; s++) {
        int a = con->idx[2 * s], b = con->idx[2 * s + 1];
        int f = flist1d[pt2flex[a]];
        if (m->flex_dim[f] == 1 && mj_rodHasTwist(m, f)) {
          int va = m->flex_vertadr[f];
          int elem = ipc_rodEdgeElem(m, f, pt2vg[a] - va, pt2vg[b] - va);
          n = ipc_addRodTwist(m, d, f, elem, con->ln, t, colind, val, n);
        }
      }
    } else if (con->type == mjcGEOM_EDGE_EDGE || con->type == mjcGEOM_CORNER_EDGE) {
      int a = con->idx[1], b = con->idx[2];
      int f = flist1d[pt2flex[a]];
      if (m->flex_dim[f] == 1 && mj_rodHasTwist(m, f)) {
        int va = m->flex_vertadr[f];
        int elem = ipc_rodEdgeElem(m, f, pt2vg[a] - va, pt2vg[b] - va);
        n = ipc_addRodTwist(m, d, f, elem, con->ln, t, colind, val, n);
      }
    }
  }
  return n;
}


// Warm-start pair multipliers from the per-vertex normal load (d->flexvert_lambda) after aset has
// been linearized at xfree: partition each vertex's load across the resting pairs touching it in
// proportion to |lcw[p]| (two-sided flex-flex interfaces first, bounded by the lighter side, then
// one-sided flex-geom interfaces from the remaining load), so the total normal force is conserved
// regardless of mesh tessellation or shared sharp-feature pairs.
static void ipc_seedLambda(mjData* d, ipcCon* aset, int naset, const mjtNum* pal,
                           const int* pt2vg, int npt) {
  if (!naset || !npt) {
    return;
  }
  mj_markStack(d);
  char* eng = mjSTACKALLOC(d, naset, char);
  mjtNum* rem = mjSTACKALLOC(d, npt, mjtNum);
  mjtNum* wsum = mjSTACKALLOC(d, npt, mjtNum);
  for (int v=0; v < npt; v++) {
    mjtNum lv = pal[pt2vg[v]];
    rem[v] = lv > 0 ? lv : 0;
    wsum[v] = 0;
  }

  // engage resting pairs; accumulate weights of two-sided flex-flex pairs first
  for (int c=0; c < naset; c++) {
    ipcCon* con = &aset[c];
    con->lam = 0;
    eng[c] = 0;
    if (con->dup_rep >= 0) continue;
    if (mju_dot3(con->ln, con->ln) < 0.25f) continue;
    mjtNum smax = 0;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      mjtNum lv = rem[liv[p]];
      if (lv > smax) smax = lv;
    }
    if (smax <= 0) continue;
    mjtNum delta = con->delta;
    if (con->ld0 - delta > mju_max((mjtNum)1e-3 * delta, smax / con->mu)) continue;
    eng[c] = 1;
    if (con->type == mjcFLEX_VERT_TRI || con->type == mjcFLEX_EDGE_EDGE) {
      for (int p=0; p < con->lniv; p++)
        wsum[liv[p]] += mju_abs(con->lcw[p]);
    }
  }

  // partition two-sided flex-flex pairs, bounded by the lighter fully engaged side, and subtract
  // claimed load
  for (int c=0; c < naset; c++) {
    ipcCon* con = &aset[c];
    if (!eng[c] || (con->type != mjcFLEX_VERT_TRI && con->type != mjcFLEX_EDGE_EDGE)) continue;
    mjtNum fpos = 0, fneg = 0;
    int all_pos = 1, all_neg = 1;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      mjtNum w = con->lcw[p];
      if (w > (mjtNum)1e-6) {
        if (rem[v] <= 0) all_pos = 0;
        if (wsum[v] > 0) fpos += rem[v] * (w / wsum[v]);
      } else if (w < -(mjtNum)1e-6) {
        if (rem[v] <= 0) all_neg = 0;
        if (wsum[v] > 0) fneg += rem[v] * (-w / wsum[v]);
      }
    }
    con->lam = (all_pos && all_neg) ? mju_min(fpos, fneg) :
               (all_pos ? fpos : (all_neg ? fneg : mju_max(fpos, fneg)));
  }
  for (int c=0; c < naset; c++) {
    const ipcCon* con = &aset[c];
    if (!eng[c] || con->lam <= 0 ||
        (con->type != mjcFLEX_VERT_TRI && con->type != mjcFLEX_EDGE_EDGE)) {
      continue;
    }
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      rem[v] = mju_max(0, rem[v] - con->lam * mju_abs(con->lcw[p]));
    }
  }

  // partition remaining vertex load across one-sided flex-geom pairs
  for (int v=0; v < npt; v++) wsum[v] = 0;
  for (int c=0; c < naset; c++) {
    const ipcCon* con = &aset[c];
    if (!eng[c] || con->type == mjcFLEX_VERT_TRI || con->type == mjcFLEX_EDGE_EDGE) continue;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++)
      wsum[liv[p]] += mju_abs(con->lcw[p]);
  }
  for (int c=0; c < naset; c++) {
    ipcCon* con = &aset[c];
    if (!eng[c] || con->type == mjcFLEX_VERT_TRI || con->type == mjcFLEX_EDGE_EDGE) continue;
    mjtNum fn = 0;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      mjtNum w = mju_abs(con->lcw[p]);
      if (w > 0 && wsum[v] > 0) fn += rem[v] * (w / wsum[v]);
    }
    con->lam = fn;
  }
  mj_freeStack(d);
}


// Lagged Coulomb friction of the pairs the step starts with (aset, linearized at the committed
// position), published as the metric's contact class for the step; a pair's two tangent rows
// carry the damping of mjd_flexContactFriction, here from
//   the tangential speed  of the pair's gap-gradient weights over its points' velocities;
//   the normal force      of a pair resting at its standoff (IPC_FRIC_REST): the multiplier it
//                         was seeded with by ipc_seedLambda.
// The rows live on the caller's stack frame. Their forces at the current velocity temporarily join
// d->efm_c during the step's solves (restored before exit), and the delivered friction force at
// the committed end velocity joins d->qfrc_constraint. Returns the number of rows.
static int ipc_friction(const mjModel* m, mjData* d, const ipcCon* aset, int naset,
                        const int* dofadr, const int* pbody, const int* pjnv, const int* pjadr,
                        const int* pjdof, const mjtNum* pjac, const int* pt2flex, const int* flist,
                        const int* flist1d, const int* pt2vg, const ipcInterp* inp,
                        const mjtNum* adh_fmax, const mjtNum* adh_da) {
  mjtNum h = m->opt.timestep;
  d->nefmcon = 0;
  d->nefmconK = 0;
  d->efm_conK = NULL;
  if (!naset || !d->efm_active) {
    return 0;
  }

  // the resting or adhesively engaged pairs with friction and the packed length of their rows
  char* rest = mjSTACKALLOC(d, naset, char);
  mjtNum* mu = mjSTACKALLOC(d, naset, mjtNum);
  mjtNum* fn_eff = adh_fmax ? mjSTACKALLOC(d, naset, mjtNum) : NULL;
  int len = 0;
  for (int c=0; c < naset; c++) {
    const ipcCon* con = &aset[c];
    rest[c] = 0;
    if (fn_eff) fn_eff[c] = 0;
    if (con->dup_rep >= 0) continue;
    if (mju_dot3(con->ln, con->ln) < 0.25f) continue;
    mjtNum delta = con->delta;
    mjtNum s0 = con->ld0 - delta;
    mjtNum fn = (con->lam > 0 && s0 <= IPC_FRIC_REST * delta) ? con->lam : 0;
    if (adh_fmax && adh_fmax[c] > 0 && adh_da[c] > mjMINVAL && s0 < adh_da[c]) {
      mjtNum dp = IPC_ADH_PEAK * adh_da[c];
      if (dp > mjMINVAL && adh_da[c] - dp > mjMINVAL) {
        mjtNum wadh = (s0 <= dp) ? 1.0 : (adh_da[c] - s0) / (adh_da[c] - dp);
        fn += adh_fmax[c] * wadh;
      }
    }
    if (fn <= 0) continue;
    mu[c] = ipc_pairFriction(m, con, pt2flex, flist);
    if (mu[c] <= 0) continue;
    rest[c] = 1;
    if (fn_eff) fn_eff[c] = fn;
    int n = 0;
    const int* liv = ipc_conVerts(con);
    for (int p=0; p < con->lniv; p++) {
      int v = liv[p];
      n += dofadr[v] >= 0 ? 3 : (pjnv[v] > 0 ? pjnv[v] : (inp ? inp->vxdof[v] : 0));
    }
    if (flist1d) n += 2;  // up to two DER rod twist DOFs (one per side)
    if (n > m->nv) n = m->nv;
    len += 2 * (2 + n);
  }
  if (!len) {
    return 0;
  }
  int* ind = mjSTACKALLOC(d, len, int);
  mjtNum* val = mjSTACKALLOC(d, len, mjtNum);

  // the rows, packed as the contact class is (engine_metric.h): scale h*c and conid -1
  int adr = 0, nrow = 0;
  for (int c=0; c < naset; c++) {
    if (!rest[c]) continue;
    const ipcCon* con = &aset[c];
    mjtNum fn = fn_eff ? fn_eff[c] : con->lam;

    // the two tangents of the pair's normal, their rows and the pair's speed along them
    mjtNum frame[9] = {con->ln[0], con->ln[1], con->ln[2], 0, 0, 0, 0, 0, 0};
    mju_makeFrame(frame);
    int radr[2], rn[2];
    mjtNum vt[2] = {0, 0};
    for (int r=0; r < 2; r++) {
      radr[r] = adr;
      rn[r] = ipc_tangentRow(m, d, con, frame + 3 * (r + 1), dofadr, pbody, pjnv, pjadr, pjdof,
                             pjac, pt2flex, flist1d, pt2vg, inp, ind + adr + 2, val + adr + 2);
      for (int a=0; a < rn[r]; a++)
        vt[r] += val[adr + 2 + a] * d->qvel[ind[adr + 2 + a]];
      if (rn[r]) adr += 2 + rn[r];
    }
    mjtNum cf = mjd_flexContactFriction(mu[c], fn, mju_sqrt(vt[0] * vt[0] + vt[1] * vt[1]),
                                        h * con->mu);
    for (int r=0; r < 2; r++) {
      if (!rn[r]) continue;
      ind[radr[r]] = rn[r];
      ind[radr[r] + 1] = -1;
      val[radr[r]] = h * cf;
      val[radr[r] + 1] = 0;

      // the row's force at the current velocity, -c*row'(row.qvel), joins the step's smooth shift
      for (int a=0; a < rn[r]; a++)
        d->efm_c[ind[radr[r] + 2 + a]] -= cf * vt[r] * val[radr[r] + 2 + a];
      nrow++;
    }
  }
  d->efm_con_ind = ind;
  d->efm_con_val = val;
  d->nefmcon = adr;
  if (nrow) {
    mj_effConKReserveStack(m, d);
  }
  return nrow;
}


// The step: minimize the incremental potential over the flex vertices and the appended
// articulated trees with penetration-free contact. Each outer iteration linearizes the active
// pairs at the committed position xfree, runs one discrete solve with the pairs published as
// frictionless efc rows, line-searches the result on the merit, updates the multipliers, and
// advances xfree along the iterate as far as conservative CCD allows. Covers flex self-contact
// (vertex-triangle and edge-edge) and flex-vs-static-geom; rigid contact stays on the native
// constraint rows.


// per-pair gap loops on the engine thread pool: either the active set's linearization (con != NULL:
// ld0, ln, lcw, lniv of each pair) or the candidates' gaps (cand != NULL: gap[c]); each task
// covers a disjoint range of pairs, so the result is identical to the serial run
typedef struct {
  ipcCon* con;
  const mjcFlexPair* cand;
  mjtNum* gap;
  int n, chunk;
  const mjtNum* x;
  const mjtNum* gv;
  const mjtNum* ge;
  const mjtNum* rad;
} ipcGapArg;

// thread-pool worker evaluating gaps for one slice of active or candidate pairs
static void ipc_gapTask(const mjModel* m, mjData* d, void* arg, int thread_id, int task_id) {
  (void)thread_id;
  const ipcGapArg* a = (const ipcGapArg*)arg;
  int c0 = task_id * a->chunk, c1 = c0 + a->chunk < a->n ? c0 + a->chunk : a->n;
  for (int c=c0; c < c1; c++) {
    if (a->con) {
      ipcCon* w = a->con + c;
      int idv[4];
      w->ld0 = mjc_pairGap(IPC_PAIR(w), m, d, a->x, a->gv, a->ge, a->rad, w->ln, idv, w->lcw,
                           &w->lniv, 1e30);
    } else {
      mjtNum nn[3], cw[4];
      int idv[4], ni;
      a->gap[c] = mjc_pairGap(a->cand + c, m, d, a->x, a->gv, a->ge, a->rad, nn, idv, cw, &ni,
                              1e30);
    }
  }
}

// run the gap loop described by a (chunk is set here) on d's thread pool
static void ipc_gapLoop(const mjModel* m, mjData* d, ipcGapArg* a) {
  int nthread = mju_numThread(d);
  if (nthread < 2 || a->n <= 0) {
    a->chunk = a->n;
    if (a->n > 0) ipc_gapTask(m, d, a, 0, 0);
    return;
  }
  int ntask = 8 * nthread;
  a->chunk = (a->n + ntask - 1) / ntask;
  if (a->chunk < 256) a->chunk = 256;
  mju_dispatch(m, d, ipc_gapTask, a, (a->n + a->chunk - 1) / a->chunk);
}


// attribute elapsed IPC time to a single timer and return the current timestamp
static mjtNum ipc_tick(mjData* d, mjtNum t0, int timer) {
  if (!mjcb_time) return 0;
  mjtNum t1 = mj_callTime();
  d->timer[timer].duration += t1 - t0;
  return t1;
}


// attribute elapsed IPC collision time to position, collision, and broad/narrow sub-timer
static mjtNum ipc_tickCol(mjData* d, mjtNum t0, int sub) {
  if (!mjcb_time) return 0;
  mjtNum t1 = mj_callTime();
  mjtNum dt = t1 - t0;
  d->timer[mjTIMER_POSITION].duration += dt;
  d->timer[mjTIMER_POS_COLLISION].duration += dt;
  d->timer[sub].duration += dt;
  return t1;
}


// thread-local count of outer == 0 broadphase reuses on this thread (for testing only)
static mjTHREADLOCAL int ipc_cand0_reuse_count = 0;


// return and reset the calling thread's outer == 0 candidate reuse counter (for testing only)
int _mjPRIVATE_ipcResetCand0ReuseCount(void) {
  int count = ipc_cand0_reuse_count;
  ipc_cand0_reuse_count = 0;
  return count;
}


// check whether outer == 0 can reuse Call 1's candidate set (currently in aset) without
// re-running mjc_candidatesTopo: Call 1 captured every pair with gap < m0 = bo + pb at xold, so
// any omitted pair has g0 >= m0 and cannot trigger mjc_advance's l > mjcADVANCE_GAP_FRAC*g0 or 1D
// standoff tests when per-flex displacements stay strictly below those margins
static int ipc_canReuseCand0(const mjModel* m, mjData* d, const mjcCandTopo* ctopo,
                             const int* flist, const int* fxadr, int nfd, const mjtNum* rad,
                             const mjtNum* dxp, mjtNum ghat) {
  if (nfd <= 0) {
    return 0;
  }
  size_t need = mj_stackFrameBytes() +
                2 * mj_stackBytes((size_t)nfd * sizeof(mjtNum), _Alignof(mjtNum));
  if (mj_stackBytesAvailable(d) < need) {
    return 0;
  }

  int skip = 1;
  mj_markStack(d);
  mjtNum* frmin = mjSTACKALLOC(d, nfd, mjtNum);
  mjtNum* fdisp_max = mjSTACKALLOC(d, nfd, mjtNum);

  // per-flex minimum radius (0 if any vertex has zero radius) and maximum displacement
  for (int k=0; k < nfd && skip; k++) {
    int off_k = fxadr[k], nv_k = m->flex_vertnum[flist[k]];
    mjtNum d2max = 0;
    mjtNum rlo = nv_k > 0 ? rad[off_k] : 0;
    for (int lv=0; lv < nv_k; lv++) {
      int v = off_k + lv;
      mjtNum rv = rad[v];
      if (!isfinite(rv) || rv < 0) {
        skip = 0;
        break;
      }
      if (rv < rlo) rlo = rv;
      mjtNum d0 = dxp[3 * v + 0], d1 = dxp[3 * v + 1], d2 = dxp[3 * v + 2];
      mjtNum s2 = d0 * d0 + d1 * d1 + d2 * d2;
      if (!isfinite(s2)) {
        skip = 0;
        break;
      }
      if (s2 > d2max) d2max = s2;
    }
    frmin[k] = rlo;
    fdisp_max[k] = d2max > 0 ? mju_sqrt(d2max) : 0;
  }

  // flex vs static-geom margin check (zero-radius flexes yield pb = 0 -> lim = 0)
  if (skip && ctopo->nsg > 0) {
    mjtNum sdf_mul = ctopo->has_sdf ? mjcADVANCE_SDF_LIPSCHITZ : (mjtNum)1.0;
    for (int k=0; k < nfd; k++) {
      if (!ctopo->fdyn[k]) continue;
      mjtNum dk = sdf_mul * fdisp_max[k];
      if (dk <= 0) continue;
      mjtNum pb = frmin[k] < ghat ? frmin[k] : ghat;
      mjtNum lim = mjcCAND0_MARGIN_FRAC * (frmin[k] + pb);
      if (m->flex_dim[flist[k]] == 1) {
        mjtNum lim1d = (mjtNum)0.98 * pb;
        if (lim1d < lim) lim = lim1d;
      }
      if (dk > lim) {
        skip = 0;
        break;
      }
    }
  }

  // flex-flex and self-collision margin check
  if (skip) {
    for (int k=0; k < nfd && skip; k++) {
      for (int kj=0; kj <= k; kj++) {
        if (!ctopo->fok[k * nfd + kj]) continue;
        // mjc_advance's mean-removed self bound can reach (4/sqrt(3))*D ~= 2.3094*D in 3D
        mjtNum dpair = (k == kj) ? mjcADVANCE_SELF_BOUND * fdisp_max[k]
                                 : fdisp_max[k] + fdisp_max[kj];
        if (dpair <= 0) continue;
        mjtNum rp = frmin[k] < frmin[kj] ? frmin[k] : frmin[kj];
        mjtNum pb = rp < ghat ? rp : ghat;
        mjtNum lim = mjcCAND0_MARGIN_FRAC * (frmin[k] + frmin[kj] + pb);
        if (m->flex_dim[flist[k]] == 1 || m->flex_dim[flist[kj]] == 1) {
          mjtNum lim1d = (mjtNum)0.98 * pb;
          if (lim1d < lim) lim = lim1d;
        }
        if (dpair > lim) {
          skip = 0;
          break;
        }
      }
    }
  }
  mj_freeStack(d);
  return skip;
}


// step forward with barrier-free augmented-Lagrangian IPC contact
void mj_ipc(const mjModel* m, mjData* d) {
  if (mj_hasFlexPressure(m) && !mjDISABLED(mjDSBL_CONSTRAINT)) {
    mjERROR("fluid restdensity is not supported with IPC");
  }
  mjtNum ipc_tm = mjcb_time ? mj_callTime() : 0;
  int con_num = d->timer[mjTIMER_CONSTRAINT].number;
  mjtNum h = m->opt.timestep;
  if (m->flg_efficiency) {
    mj_efficiencyRefresh(m, d, NULL);
  }
  // every IPC-owned flex (dim-1 circular, dim-2, and interpolated dim-2/3) takes part; their
  // vertices are concatenated in flex order and fxadr[k] is the offset of flex flist[k]. A model
  // with no such flex takes the same path with an empty flex block: the appended articulated trees
  // carry it, on the native efc rows.
  int nfd = 0;
  int has_interp = 0;                                      // whether any IPC flex is interpolated
  for (int i=0; i < m->nflex; i++)
    if (mjc_ipcOwnsFlexFlex(m, i, i)) {
      nfd++;
      if (m->flex_interp[i]) has_interp = 1;
    }

  // all per-step scratch lives on the mjData stack from here to the mj_freeStack at the end
  mj_markStack(d);
  int* flist = mjSTACKALLOC(d, (nfd > 0 ? nfd : 1), int);  // the IPC flex ids
  int* fxadr = mjSTACKALLOC(d, (nfd > 0 ? nfd : 1), int);  // free-point offset of each IPC flex
  int* fnadr = has_interp ? mjSTACKALLOC(d, nfd, int) : NULL;  // node offset (-1 if non-interp)
  int nfv = 0;                                             // total IPC flex verts (all flexes)
  int nfn = 0;                                             // total lattice nodes (interpolated)
  int maxnode = 0;                                         // largest nodenum among interp flexes
  int has1d = 0;                                           // whether any IPC flex has dim == 1
  for (int i=0, k = 0; i < m->nflex; i++)
    if (mjc_ipcOwnsFlexFlex(m, i, i)) {
      flist[k] = i;
      fxadr[k] = nfv;
      nfv += m->flex_vertnum[i];
      if (m->flex_dim[i] == 1) has1d = 1;
      if (fnadr) {
        if (m->flex_interp[i]) {
          fnadr[k] = nfn;
          nfn += m->flex_nodenum[i];
          if (m->flex_nodenum[i] > maxnode) maxnode = m->flex_nodenum[i];
        } else {
          fnadr[k] = -1;
        }
      }
      k++;
    }
  const int* flist1d = has1d ? flist : NULL;
  // detection band; per-pair narrowing happens in mjc_pairBand and mjc_candidates
  mjtNum ghat = IPC_GHAT;
  // free point -> global flex vertex, and -> IPC flex slot
  int* pt2vg = mjSTACKALLOC(d, (nfv > 0 ? nfv : 1), int);
  int* pt2flex = mjSTACKALLOC(d, (nfv > 0 ? nfv : 1), int);
  for (int k=0; k < nfd; k++) {
    int va_k = m->flex_vertadr[flist[k]], nv_k = m->flex_vertnum[flist[k]];
    for (int lv=0; lv < nv_k; lv++) {
      pt2vg[fxadr[k] + lv] = va_k + lv;
      pt2flex[fxadr[k] + lv] = k;
    }
  }

  // the point array holds flex vertices only; every other body with dofs is an appended
  // articulated tree (below), a body carrying pinned vertices or non-simple interpolated nodes
  // included: those follow it
  char* isflexvert = mjSTACKALLOC(d, (m->nbody > 0 ? m->nbody : 1), char);
  for (int b=0; b < m->nbody; b++)
    isflexvert[b] = 0;
  int npt = nfv;
  int* dofadr = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);
  int* fidx = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);   // moving-point index, -1 when static
  mjtNum* mass = mjSTACKALLOC(d, (npt > 0 ? npt : 1), mjtNum);
  mjtNum* rad = mjSTACKALLOC(d, (npt > 0 ? npt : 1), mjtNum);
  int* pbody = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);  // body, for the slide-frame rotation
  // vertices/nodes per body over every flex: a body that carries more than one is a pinned
  // attachment whatever its joints, and its dofs are shared by the points it carries
  int* nvertbody = mjSTACKALLOC(d, (m->nbody > 0 ? m->nbody : 1), int);
  for (int b=0; b < m->nbody; b++)
    nvertbody[b] = 0;
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_interp[f]) continue;
    int va = m->flex_vertadr[f], nv_f = m->flex_vertnum[f];
    for (int lv=0; lv < nv_f; lv++) {
      int vb = m->flex_vertbodyid[va + lv];
      if (vb >= 0) nvertbody[m->body_weldid[vb]]++;
    }
  }
  int* nnodebody = NULL;
  mjtNum* nxold = NULL;
  int* nbody = NULL;
  int* ndofadr = NULL;
  mjtNum* nmass = NULL;
  mjtNum* nemass = NULL;
  int* vxdof = NULL;
  if (has_interp) {
    nnodebody = mjSTACKALLOC(d, (m->nbody > 0 ? m->nbody : 1), int);
    for (int b=0; b < m->nbody; b++) nnodebody[b] = 0;
    for (int f=0; f < m->nflex; f++) {
      if (!m->flex_interp[f] || !m->flex_nodebodyid) continue;
      int na = m->flex_nodeadr[f], nn = m->flex_nodenum[f];
      for (int ln=0; ln < nn; ln++) {
        int nb = m->flex_nodebodyid[na + ln];
        if (nb >= 0) nnodebody[m->body_weldid[nb]]++;
      }
    }
    int nfn_a = nfn > 0 ? nfn : 1;
    nxold = mjSTACKALLOC(d, 3 * nfn_a, mjtNum);
    nbody = mjSTACKALLOC(d, nfn_a, int);
    ndofadr = mjSTACKALLOC(d, nfn_a, int);
    nmass = mjSTACKALLOC(d, nfn_a, mjtNum);
    nemass = mjSTACKALLOC(d, nfn_a, mjtNum);
    vxdof = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);
    for (int v=0; v < npt; v++) vxdof[v] = 0;
  }
  int nfree = 0;
  for (int k=0; k < nfd; k++) {
    int fi = flist[k];
    mjtNum rk = m->flex_radius[fi];
    int va_k = m->flex_vertadr[fi], nv_k = m->flex_vertnum[fi];
    if (m->flex_interp[fi]) {
      for (int lv=0; lv < nv_k; lv++) {
        int v = fxadr[k] + lv;
        dofadr[v] = -1;
        fidx[v] = -1;
        mass[v] = 0;
        rad[v] = rk;
        pbody[v] = -1;
      }
      int na_k = m->flex_nodeadr[fi], nn_k = m->flex_nodenum[fi], n0 = fnadr[k];
      ipc_flexNodeElasticMass(m, d, fi, nemass + n0);
      for (int ln=0; ln < nn_k; ln++) {
        int ni = n0 + ln, ng = na_k + ln;
        int nbid = m->flex_nodebodyid[ng];
        nbody[ni] = nbid;
        ndofadr[ni] = -1;
        nmass[ni] = 0;
        mj_flexNodePos(m, d, fi, ng, nxold + 3 * ni);
        // simple free lattice node: isolated 3-slide body under a static parent, sitting at its
        // own origin; any node under a moving parent or sharing a body takes the slide-chain path
        const mjtNum* off = m->flex_node + 3 * ng;
        int t = m->body_treeid[nbid];
        int slides = mj_flexBodySimple(m, nbid) && m->body_weldid[nbid] == nbid &&
                     t >= 0 && m->tree_dofnum[t] == 3 &&
                     nnodebody[nbid] == 1 && nvertbody[nbid] == 0 &&
                     (m->flex_centered[fi] || (off[0] == 0 && off[1] == 0 && off[2] == 0));
        if (slides) {
          int da = m->body_dofadr[nbid];
          ndofadr[ni] = da;
          nmass[ni] = d->M[m->M_rowadr[da] + m->M_rownnz[da] - 1] + nemass[ni];
          isflexvert[nbid] = 1;
        }
      }
      continue;
    }
    int nfree_k = 0;
    for (int lv=0; lv < nv_k; lv++) {
      int v = fxadr[k] + lv, bid = m->flex_vertbodyid[va_k + lv];
      dofadr[v] = -1;
      fidx[v] = -1;
      mass[v] = 0;
      rad[v] = rk;
      pbody[v] = bid;
      // a free vertex is one whose body IS the vertex: the three slide joints a flex vertex body
      // carries, exactly one vertex on it, sitting at its origin. Any other body holding a vertex
      // is a pinned attachment and takes the articulated path once for all the points it carries
      // (a ball joint has three dofs too; a cloth pinned to a body on slides shares that body's
      // dofs among its vertices)
      int ja = m->body_jntadr[bid];
      const mjtNum* lp = m->flex_vert + 3 * (va_k + lv);
      int slides = m->body_jntnum[bid] == 3 && m->jnt_type[ja] == mjJNT_SLIDE &&
                   m->jnt_type[ja + 1] == mjJNT_SLIDE && m->jnt_type[ja + 2] == mjJNT_SLIDE &&
                   nvertbody[bid] == 1 && (!nnodebody || nnodebody[bid] == 0) &&
                   lp[0] == 0 && lp[1] == 0 && lp[2] == 0;
      if (slides) {
        int da = m->body_dofadr[bid];
        dofadr[v] = da;
        fidx[v] = nfree++;
        mass[v] = mjd_flexVertMass(m, d, va_k + lv);
        isflexvert[bid] = 1;
        nfree_k++;
      }
    }

    // add elastic stiffness floor to free direct dim=2 vertices (contact mu/cmax only, not inertia)
    if (nfree_k > 0 && m->flex_dim[fi] == 2 && !m->flex_rigid[fi] && !mjDISABLED(mjDSBL_SPRING)) {
      mj_markStack(d);
      mjtNum* emass = mjSTACKALLOC(d, nv_k, mjtNum);
      if (ipc_flexVertElasticMass(m, d, fi, emass)) {
        for (int lv=0; lv < nv_k; lv++) {
          int v = fxadr[k] + lv;
          if (dofadr[v] >= 0) mass[v] += emass[lv];
        }
      }
      mj_freeStack(d);
    }
  }
  // articulated trees: every tree with dofs that is not a flex vertex/node, integrated with the
  // flex block through the same tangent
  int ntree = m->ntree, na_artic = 0;
  char* isartictree = mjSTACKALLOC(d, (ntree > 0 ? ntree : 1), char);
  for (int t=0; t < ntree; t++)
    isartictree[t] = 0;
  for (int b=1; b < m->nbody; b++) {
    if (m->body_dofnum[b] == 0 || isflexvert[b]) continue;
    isartictree[m->dof_treeid[m->body_dofadr[b]]] = 1;
  }
  int* atid = mjSTACKALLOC(d, (ntree > 0 ? ntree : 1), int);  // articulated tree ids
  for (int t=0; t < ntree; t++)
    if (isartictree[t]) atid[na_artic++] = t;
  // the dofs the step owns: the free vertices'/nodes' slides (the flex block) and the trees' dofs
  int nvv = (m->nv > 0 ? m->nv : 1), nown = 0;
  char* own = mjSTACKALLOC(d, nvv, char);
  char* isflexdof = mjSTACKALLOC(d, nvv, char);
  for (int i=0; i < m->nv; i++)
    own[i] = isflexdof[i] = 0;
  for (int v=0; v < npt; v++)
    if (dofadr[v] >= 0)
      for (int c=0; c < 3; c++)
        own[dofadr[v] + c] = isflexdof[dofadr[v] + c] = 1;
  if (has_interp) {
    for (int ni=0; ni < nfn; ni++)
      if (ndofadr[ni] >= 0)
        for (int c=0; c < 3; c++)
          own[ndofadr[ni] + c] = isflexdof[ndofadr[ni] + c] = 1;
  }
  for (int a=0; a < na_artic; a++)
    for (int i=0; i < m->tree_dofnum[atid[a]]; i++)
      own[m->tree_dofadr[atid[a]] + i] = 1;
  for (int i=0; i < m->nv; i++)
    nown += own[i];
  int nstate = nfv;
  // Pinned points on articulated bodies ride them: their positions and pair Jacobians come from
  // the point Jacobian taken at q_n (exact along the all-slide chains enforced below). Per point:
  // the dof chain (pjdof, pjnv entries from pjadr), the 3 x chain Jacobian (pjac) and the point's
  // velocity (pvel). A tree that carries such points advances with the cloth's CCD fraction
  // (apinned).
  int* pjnv = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);
  int* pjadr = mjSTACKALLOC(d, (npt > 0 ? npt : 1), int);
  char* apinned = mjSTACKALLOC(d, (ntree > 0 ? ntree : 1), char);
  for (int t=0; t < ntree; t++)
    apinned[t] = 0;
  int* chain = mjSTACKALLOC(d, (m->nv > 0 ? m->nv : 1), int);
  int npj = 0, npa = 0, pjmax = 0;
  for (int v=0; v < npt; v++) {
    pjnv[v] = 0;
    pjadr[v] = -1;
    if (has_interp && fnadr[pt2flex[v]] >= 0) continue;  // interpolated flexes ride lattice nodes
    int t = m->body_treeid[pbody[v]];
    if (dofadr[v] >= 0) {
      // a free vertex whose slide frame moves with a jointed tree is not supported: the flex
      // block integrates it in world coordinates with its frame fixed
      if (t >= 0 && isartictree[t]) {
        const char* fn = mj_id2name(m, mjOBJ_FLEX, flist[pt2flex[v]]);
        mj_freeStack(d);
        mjERROR("IPC mode: flex '%s' has free vertices under a jointed body; pin them or attach "
                "the flex to a static body", fn ? fn : "");
      }
      continue;
    }
    if (t < 0 || !isartictree[t]) continue;  // pinned to a static body: fixed
    pjnv[v] = mj_bodyChain(m, pbody[v], chain);
    if (pjnv[v] <= 0) continue;
    // the CCD sweeps straight segments, which a translating chain moves its points on; a
    // rotation moves them on arcs, so a hinge, ball or free joint on the chain is refused
    for (int j=0; j < pjnv[v]; j++) {
      int jid = m->dof_jntid[chain[j]];
      if (m->jnt_type[jid] != mjJNT_SLIDE) {
        const char* jn = mj_id2name(m, mjOBJ_JOINT, jid);
        const char* fn = mj_id2name(m, mjOBJ_FLEX, flist[pt2flex[v]]);
        const char* bn = mj_id2name(m, mjOBJ_BODY, pbody[v]);
        mj_freeStack(d);
        mjERROR("IPC mode: flex '%s' is pinned to body '%s', whose chain moves on joint '%s' (id "
                "%d), not a slide; pin flexes to static bodies or to bodies on slide joints only",
                fn ? fn : "", bn ? bn : "", jn ? jn : "", jid);
      }
    }
    apinned[t] = 1;
    npj += pjnv[v];
    npa++;
    if (pjnv[v] > pjmax) pjmax = pjnv[v];
  }
  // non-simple lattice nodes of interpolated flexes (e.g. pinned to or parented under a sliding
  // articulated tree): require all-slide chains so node motion is exact linear in w
  int* npjnv = NULL;
  int* npjadr = NULL;
  int nnpj = 0, nnpa = 0;
  if (has_interp) {
    int nfn_a = nfn > 0 ? nfn : 1;
    npjnv = mjSTACKALLOC(d, nfn_a, int);
    npjadr = mjSTACKALLOC(d, nfn_a, int);
    for (int k=0; k < nfd; k++) {
      if (fnadr[k] < 0) continue;
      int fi = flist[k], nn_k = m->flex_nodenum[fi], n0 = fnadr[k];
      for (int ln=0; ln < nn_k; ln++) {
        int ni = n0 + ln;
        npjnv[ni] = 0;
        npjadr[ni] = -1;
        if (ndofadr[ni] >= 0) continue;
        int nbid = nbody[ni], t = m->body_treeid[nbid];
        if (t < 0 || !isartictree[t]) continue;  // static node
        npjnv[ni] = mj_bodyChain(m, nbid, chain);
        if (npjnv[ni] <= 0) continue;
        for (int j=0; j < npjnv[ni]; j++) {
          int jid = m->dof_jntid[chain[j]];
          if (m->jnt_type[jid] != mjJNT_SLIDE) {
            const char* jn = mj_id2name(m, mjOBJ_JOINT, jid);
            const char* fn = mj_id2name(m, mjOBJ_FLEX, fi);
            const char* bn = mj_id2name(m, mjOBJ_BODY, nbid);
            mj_freeStack(d);
            mjERROR("IPC mode: flex '%s' has node on body '%s', whose chain moves on joint '%s' "
                    "(id %d), not a slide; attach interpolated flexes to static bodies or to "
                    "bodies on slide joints only",
                    fn ? fn : "", bn ? bn : "", jn ? jn : "", jid);
          }
        }
        apinned[t] = 1;
        nnpj += npjnv[ni];
        nnpa++;
      }
    }
  }
  // a point or node riding a moving body has no standalone vertex mass, so its pairs' stiffness
  // scales with the body's subtree mass shared among the pinned points/nodes it carries
  if (npa || nnpa) {
    int* npin = mjSTACKALLOC(d, m->nbody, int);
    for (int b=0; b < m->nbody; b++) npin[b] = 0;
    for (int v=0; v < npt; v++)
      if (pjnv[v] > 0) npin[m->body_weldid[pbody[v]]]++;
    if (has_interp) {
      for (int ni=0; ni < nfn; ni++)
        if (npjnv[ni] > 0) npin[m->body_weldid[nbody[ni]]]++;
    }
    for (int v=0; v < npt; v++) {
      if (pjnv[v] > 0) {
        int wb = m->body_weldid[pbody[v]];
        mass[v] = m->body_subtreemass[wb] / npin[wb];
      }
    }
    if (has_interp) {
      for (int ni=0; ni < nfn; ni++) {
        if (npjnv[ni] > 0) {
          int nbid = nbody[ni];
          int wb = m->body_weldid[nbid];
          nmass[ni] = m->body_subtreemass[wb] / npin[wb];
          int ja = m->body_jntadr[nbid];
          if (wb == nbid && m->body_dofnum[nbid] == 3 && m->body_jntnum[nbid] == 3 &&
              m->jnt_type[ja] == mjJNT_SLIDE && m->jnt_type[ja + 1] == mjJNT_SLIDE &&
              m->jnt_type[ja + 2] == mjJNT_SLIDE && npin[wb] == 1) {
            nmass[ni] += nemass[ni];
          }
        }
      }
    }
  }
  int* pjdof = mjSTACKALLOC(d, (npj > 0 ? npj : 1), int);
  mjtNum* pjac = mjSTACKALLOC(d, (npj > 0 ? 3 * npj : 1), mjtNum);
  mjtNum* pvel = mjSTACKALLOC(d, (npt > 0 ? 3 * npt : 1), mjtNum);
  for (int v=0, adr = 0; v < npt; v++) {
    if (pjnv[v] <= 0) continue;
    int NV = mj_bodyChain(m, pbody[v], chain);
    pjadr[v] = adr;
    for (int j=0; j < NV; j++) pjdof[adr + j] = chain[j];
    mj_jacSparse(m, d, pjac + 3 * adr, NULL, d->flexvert_xpos + 3 * pt2vg[v], pbody[v], NV,
                 chain, 0);
    for (int k=0; k < 3; k++) {
      mjtNum s = 0;
      for (int j=0; j < NV; j++) s += pjac[3 * adr + k * NV + j] * d->qvel[chain[j]];
      pvel[3 * v + k] = s;
    }
    adr += NV;
  }
  // lattice node Jacobians (for slide-chain nodes), initial interpolated surface velocities (pvel),
  // and moving flags (fidx) for interpolated IPC flexes; effective vertex masses and per-vertex
  // dof bounds (vxdof) are populated lazily in ipc_ensureInterpVerts
  ipcInterp inp_storage;
  const ipcInterp* inp = NULL;
  if (has_interp) {
    int* npjdof = mjSTACKALLOC(d, (nnpj > 0 ? nnpj : 1), int);
    mjtNum* npjac = mjSTACKALLOC(d, (nnpj > 0 ? 3 * nnpj : 1), mjtNum);
    mjtNum* nxbuf = mjSTACKALLOC(d, (maxnode > 0 ? 3 * maxnode : 1), mjtNum);
    mjtNum* narea = mjSTACKALLOC(d, (nfn > 0 ? nfn : 1), mjtNum);
    mjtNum* varea = mjSTACKALLOC(d, (npt > 0 ? npt : 1), mjtNum);
    char* fareadone = mjSTACKALLOC(d, (nfd > 0 ? nfd : 1), char);
    for (int k=0; k < nfd; k++) fareadone[k] = 0;
    for (int ni=0, adr = 0; ni < nfn; ni++) {
      if (npjnv[ni] <= 0) continue;
      int NV = mj_bodyChain(m, nbody[ni], chain);
      npjadr[ni] = adr;
      for (int j=0; j < NV; j++) npjdof[adr + j] = chain[j];
      mj_jacSparse(m, d, npjac + 3 * adr, NULL, nxold + 3 * ni, nbody[ni], NV, chain, 0);
      adr += NV;
    }
    for (int k=0; k < nfd; k++) {
      int n0 = fnadr[k];
      if (n0 < 0) continue;
      int fk = flist[k], nn_k = m->flex_nodenum[fk];
      for (int ln=0; ln < nn_k; ln++) {
        int ni = n0 + ln;
        if (ndofadr[ni] >= 0) {
          mju_mulMatVec3(nxbuf + 3 * ln, d->xmat + 9 * nbody[ni], d->qvel + ndofadr[ni]);
        } else if (npjnv[ni] > 0) {
          int NV = npjnv[ni], a0 = npjadr[ni];
          for (int c=0; c < 3; c++) {
            mjtNum s = 0;
            for (int j=0; j < NV; j++)
              s += npjac[3 * a0 + c * NV + j] * d->qvel[npjdof[a0 + j]];
            nxbuf[3 * ln + c] = s;
          }
        } else {
          mju_zero3(nxbuf + 3 * ln);
        }
      }
      mj_flexInterpNodes(m, fk, nxbuf);
      mj_flexInterpVert(m, fk, nxbuf, pvel + 3 * fxadr[k]);
      // mark vertices moving if any lattice node of this flex is dynamic; effective vertex masses
      // and dof bounds are computed lazily by ipc_ensureInterpVerts only for vertices in aset
      int flex_dyn = 0;
      for (int ln=0; ln < nn_k; ln++) {
        int ni = n0 + ln;
        if (ndofadr[ni] >= 0 || npjnv[ni] > 0) {
          flex_dyn = 1;
          break;
        }
      }
      int nv_k = m->flex_vertnum[fk];
      for (int lv=0; lv < nv_k; lv++) {
        int v = fxadr[k] + lv;
        vxdof[v] = -1;
        if (flex_dyn) fidx[v] = nfree++;
      }
    }
    int maxw = 8;
    for (int k=0; k < nfd; k++) {
      if (fnadr[k] < 0) continue;
      int o = m->flex_interp[flist[k]];
      int w = (o < 0) ? 4 : (o + 1) * (o + 1) * (o + 1);
      if (w > mjMAXFLEXINTERPW) w = mjMAXFLEXINTERPW;
      if (w > maxw) maxw = w;
    }
    inp_storage.nfd = nfd;
    inp_storage.maxnode = maxnode;
    inp_storage.maxw = maxw;
    inp_storage.flist = flist;
    inp_storage.fxadr = fxadr;
    inp_storage.fnadr = fnadr;
    inp_storage.nxold = nxold;
    inp_storage.nbody = nbody;
    inp_storage.ndofadr = ndofadr;
    inp_storage.npjnv = npjnv;
    inp_storage.npjadr = npjadr;
    inp_storage.npjdof = npjdof;
    inp_storage.npjac = npjac;
    inp_storage.nmass = nmass;
    inp_storage.narea = narea;
    inp_storage.varea = varea;
    inp_storage.fareadone = fareadone;
    inp_storage.vxdof = vxdof;
    inp_storage.nxbuf = nxbuf;
    inp = &inp_storage;
  }
  // the persistent active set, maintained across outer iterations by ipc_mergeActiveSet; the
  // injected rows and the merit are both built from it. It lives on the arena, sized exactly:
  // seeded from the first broad phase below, then replaced by each merge
  ipcCon* aset = NULL;
  int naset = 0;
  // the tangents over the model's dofs, as end velocities: the iterate w, the committed wfree,
  // the free-flight predictor wtil = v + h*qacc_smooth, the line-search trial wn, the proposal
  // wprop, and the direction ddw. The step starts at rest, w = 0 (no displacement); the dofs it
  // does not own carry v_n and are never moved
  mjtNum* w = mjSTACKALLOC(d, nvv, mjtNum);
  mjtNum* wfree = mjSTACKALLOC(d, nvv, mjtNum);
  mjtNum* wtil = mjSTACKALLOC(d, nvv, mjtNum);
  mjtNum* wn = mjSTACKALLOC(d, nvv, mjtNum);
  mjtNum* wprop = mjSTACKALLOC(d, nvv, mjtNum);
  mjtNum* ddw = mjSTACKALLOC(d, nvv, mjtNum);
  for (int i=0; i < m->nv; i++) {
    w[i] = wfree[i] = 0;
    wtil[i] = own[i] ? d->qvel[i] + h * d->qacc_smooth[i] : 0;
  }
  // their world images, sized 3*nstate (flex points 0..nfv-1) and indexed by state slot: the
  // iterate x, the committed intersection-free xfree, the predictor xtil, the trial xn and the
  // proposal xprop, all from xold (the points at q_n) through ipc_points
  mjtNum* x = mjSTACKALLOC(d, 3 * nstate, mjtNum);
  mjtNum* xfree = mjSTACKALLOC(d, 3 * nstate, mjtNum);
  mjtNum* xtil = mjSTACKALLOC(d, 3 * nstate, mjtNum);
  mjtNum* xold = mjSTACKALLOC(d, 3 * nstate, mjtNum);
  mjtNum* xn = mjSTACKALLOC(d, 3 * nstate, mjtNum);
  mjtNum* xprop = mjSTACKALLOC(d, 3 * nstate, mjtNum);
  mjtNum* dxp = mjSTACKALLOC(d, 3 * nstate, mjtNum);    // per-point sweep x - xfree for the CCD
  mjtNum* qfrc_rows = mjSTACKALLOC(d, m->nv, mjtNum);   // the contact rows' force of the last solve
  mju_zero(qfrc_rows, m->nv);
  const mjtNum* vx = d->flexvert_xpos;
  for (int v=0; v < npt; v++)
    for (int c=0; c < 3; c++)
      xold[3 * v + c] = vx[3 * pt2vg[v] + c];
  ipc_points(m, d, wtil, xold, h, npt, dofadr, pbody, pjnv, pjadr, pjdof, pjac, npa, inp, xtil);
  // abort cleanly before broadphase if the free-flight predictor is already unstable/non-finite
  // so post-IPC mj_checkAcc emits mjWARN_BADQACC instead of sweeping garbage displacements
  {
    int init_bad = -1;
    for (int i=0; i < m->nv; i++) {
      if (own[i] && (mju_isBad(d->qacc_smooth[i]) || mju_isBad(wtil[i]))) {
        init_bad = i;
        break;
      }
    }
    for (int v=0; v < npt && init_bad < 0; v++) {
      if (fidx[v] < 0 && pjnv[v] <= 0) continue;
      for (int c=0; c < 3; c++) {
        if (!isfinite(xtil[3 * v + c])) {
          init_bad = ipc_pointOwnedDof(m, v, dofadr, pjnv, pjadr, pjdof, pt2flex, inp, own);
          if (init_bad >= 0 && !mju_isBad(d->qacc[init_bad])) {
            d->qacc[init_bad] = xtil[3 * v + c];
          }
          break;
        }
      }
    }
    if (init_bad >= 0) {
      if (!mju_isBad(d->qacc[init_bad])) {
        d->qacc[init_bad] =
            mju_isBad(d->qacc_smooth[init_bad]) ? d->qacc_smooth[init_bad] : wtil[init_bad];
      }
      mju_zero(d->flexvert_lambda, m->nflexvert);
      mj_freeStack(d);
      (void)ipc_tick(d, ipc_tm, mjTIMER_ADVANCE);
      d->timer[mjTIMER_ADVANCE].number++;
      return;
    }
  }
  // start from the committed, collision-free state (w == 0, kinematics remain at q_n)
  if (nstate > 0) mju_copy(x, xold, 3 * nstate);

  mjtNum ih2 = 1 / (h * h);
  char* ageload = mjSTACKALLOC(d, (npt > 0 ? npt : 1), char);  // ipc_ageStep temp
  // per-step adhesion state (NULL when no IPC flex or static geom has adhesion > 0: zero overhead)
  int has_adh = 0;
  for (int k=0; k < nfd; k++) {
    mjtNum sigma = m->flex_adhesion[flist[k]];
    if (isfinite(sigma) && sigma > 0) {
      has_adh = 1;
      break;
    }
  }
  mjtNum da_geom_max = 0;
  mjtNum min_adh_da = 0;
  if (nfd > 0 && m->flg_adhesion) {
    for (int gi=0; gi < m->ngeom; gi++) {
      if (m->geom_contype[gi] == 0 && m->geom_conaffinity[gi] == 0) continue;
      if (m->body_weldid[m->geom_bodyid[gi]] != 0) continue;
      mjtNum g_adh = m->geom_adhesion[gi];
      if (isfinite(g_adh) && g_adh > 0) {
        mjtNum da_g = ipc_adhValidRange(m->geom_gap[gi], ghat);
        if (da_g > 0) {
          has_adh = 1;
          if (da_g > da_geom_max) da_geom_max = da_g;
          if (min_adh_da == 0 || da_g < min_adh_da) min_adh_da = da_g;
        }
      }
    }
  }
  ipcAdh adh_storage;
  const ipcAdh* adh = NULL;
  mjtNum* adh_reach = NULL;
  const mjtNum thresh = 3 * ghat;
  const mjtNum threshGeom = ghat;
  if (has_adh) {
    mjtNum* da_flex = mjSTACKALLOC(d, (nfd > 0 ? nfd : 1), mjtNum);
    mjtNum* varea_adh = mjSTACKALLOC(d, (npt > 0 ? npt : 1), mjtNum);
    mjtNum* vnrm_adh = mjSTACKALLOC(d, (npt > 0 ? 3 * npt : 1), mjtNum);
    adh_reach = mjSTACKALLOC(d, (nfv > 0 ? nfv : 1), mjtNum);
    for (int k=0; k < nfd; k++) {
      int fi = flist[k], nv_k = m->flex_vertnum[fi], off = fxadr[k];
      if (m->flex_dim[fi] >= 2) {
        ipc_flexVertArea(m, fi, varea_adh + off, /*physical=*/1);
      } else {
        for (int lv=0; lv < nv_k; lv++) varea_adh[off + lv] = 0;
      }
      mjtNum da = 0;
      mjtNum sigma = m->flex_adhesion[fi];
      if (isfinite(sigma) && sigma > 0) {
        da = ipc_adhValidRange(m->flex_gap[fi], ghat);
        if (da > 0 && (min_adh_da == 0 || da < min_adh_da)) min_adh_da = da;
      }
      da_flex[k] = da;
    }
    adh_storage.nfd = nfd;
    adh_storage.npt = npt;
    adh_storage.flist = flist;
    adh_storage.flist1d = flist1d;
    adh_storage.fxadr = fxadr;
    adh_storage.pt2flex = pt2flex;
    adh_storage.pt2vg = pt2vg;
    adh_storage.rad = rad;
    adh_storage.ghat = ghat;
    adh_storage.da_flex = da_flex;
    adh_storage.da_geom_max = da_geom_max;
    adh_storage.varea = varea_adh;
    adh_storage.vnrm = vnrm_adh;
    adh = &adh_storage;
    ipc_adhUpdateReach(m, adh, d->flexvert_lambda, adh_reach);
  }
  // the candidates live on the arena, pushed one at a time by the broad phase (mjc_candidates),
  // so every query yields an exactly sized array with nothing reserved up front; per-step static
  // topology (dim-3 surface tables, ownership masks, filters) is hoisted once across the step
  ipc_tm = ipc_tick(d, ipc_tm, mjTIMER_ADVANCE);
  mjcCandTopo ctopo;
  mjc_candTopoInit(m, d, &ctopo, nfv, fidx, pjnv, flist, fxadr, nfd);
  if (adh_reach) {
    mjc_candTopoBindAdhReach(&ctopo, adh_reach);
  }
  // reserve static-geom sharp-feature buffers on the outer stack frame; mjc_candidatesTopo
  // populates them lazily and append-only on overlap so feature indices in aset stay immutable
  int gvcap = 1, gecap = 1;
  if (!mjc_candTopoGeomCap(m, &ctopo, &gvcap, &gecap)) {
    mj_freeStack(d);
    mjERROR("IPC static-geom feature buffer size overflow");
  }
  mjtNum* gv = mjSTACKALLOC(d, (size_t)3 * (size_t)gvcap, mjtNum);
  mjtNum* ge = mjSTACKALLOC(d, (size_t)6 * (size_t)gecap, mjtNum);
  mjc_candTopoBindGeomBuf(&ctopo, gv, ge, NULL, NULL, gvcap, gecap);
  int has_plugin_sdf = 0;
  if (ctopo.has_sdf) {
    for (int si=0; si < ctopo.nsg; si++) {
      int gi = ctopo.sg_id[si];
      if (m->geom_type[gi] == mjGEOM_SDF && m->geom_plugin[gi] >= 0) {
        has_plugin_sdf = 1;
        break;
      }
    }
  }
  int warn_cf0 = d->warning[mjWARN_CONTACTFULL].number;
  size_t cand_off = d->parena;
  mjcFlexPair* cand;
  int ncand = mjc_candidatesTopo(m, d, x, gv, ge, NULL, NULL, 0, 0, rad, thresh, threshGeom, xold,
                                 xtil, ghat, nfv, npt, fidx, pjnv, flist, fxadr, nfd, pt2flex,
                                 &ctopo, &cand);
  ipc_tm = ipc_tickCol(d, ipc_tm, mjTIMER_COL_BROAD);
  // with no candidate within the margin the predictor is collision-free and a better start
  // than xold
  if (ncand == 0) {
    for (int i=0; i < m->nv; i++)
      if (isflexdof[i]) w[i] = wtil[i];  // the trees keep their zero tangent
    if (!na_artic) {
      for (int i=0; i < 3 * nstate; i++) x[i] = xtil[i];
    } else {
      ipc_points(m, d, w, xold, h, npt, dofadr, pbody, pjnv, pjadr, pjdof, pjac, npa, inp, x);
    }
  }
  // reserve stack for PrimalAllocate's fixed solver workspace and native-EFC publish copy so
  // initial active-set seeding and working-set assembly cannot starve the inner solver
  int sparse = mj_isSparse(m);
  int flg_newton = (m->opt.solver == mjSOL_NEWTON);
  int has_prox = mjENABLED(mjENBL_PRIMALNOSLIP) && m->opt.noslip_iterations > 0;
  size_t prox_num = has_prox ? 2 : 0;
  size_t fixed_es =
      3 * mj_stackFrameBytes() +
      (10 + (size_t)has_prox) * mj_stackBytes(sizeof(mjtNum), _Alignof(mjtNum)) +
      11 * mj_stackBytes(sizeof(int), _Alignof(int)) +
      mj_stackBytes(IPC_NPT * sizeof(int), _Alignof(int)) +
      mj_stackBytes(3 * IPC_NPT * sizeof(mjtNum), _Alignof(mjtNum));
  size_t per_row_es =
      (10 + IPC_NPT) * sizeof(int) + (14 + prox_num + 3 * IPC_NPT) * sizeof(mjtNum) +
      (sparse ? 2 * (size_t)(3 * IPC_NPT) * (sizeof(int) + sizeof(mjtNum))
              : (size_t)m->nv * sizeof(mjtNum));
  size_t per_x_es = (sparse ? 3 : 1) * (sizeof(int) + sizeof(mjtNum));
  size_t native_efc =
      (size_t)d->nefc * (7 * sizeof(int) + (12 + prox_num) * sizeof(mjtNum)) +
      (sparse ? 2 * (size_t)d->nJ * (sizeof(int) + sizeof(mjtNum))
              : (size_t)d->nefc * (size_t)m->nv * sizeof(mjtNum));
  size_t solver_fixed =
      mj_stackBytes((size_t)(24 * m->nv + 1) * sizeof(mjtNum), _Alignof(mjtNum)) +
      mj_stackBytes((size_t)(16 * m->nv + 1) * sizeof(int), _Alignof(int));
  if (flg_newton) {
    int has_cone = (m->opt.cone == mjCONE_ELLIPTIC || m->ncap > 0);
    if (!sparse) {
      size_t mat_cnt = has_cone ? 3 : 1;
      solver_fixed += mat_cnt * (size_t)m->nv * (size_t)m->nv * sizeof(mjtNum);
    }
    if (m->ncap > 0) {
      solver_fixed += (size_t)m->ncap * (size_t)m->nv * sizeof(mjtNum);
    }
  }
  size_t solver_base = solver_fixed;
  if (d->efm_active) {
    if (flg_newton) {
      int s_nr1 = 0, s_nR = 0, s_conK = 0;
      int nScap = mj_effLowerCap(m, d, -1, 0, &s_nr1, &s_nR, &s_conK);
      solver_fixed +=
          2 * (size_t)nScap * (sizeof(mjtNum) + sizeof(int)) +
          mj_effLowerScratch(m->nv, s_nr1, s_nR);
    }
    size_t prec = mj_effPrecScratch(m, d);
    size_t mul = mj_effMulAddScratch(m, d);
    solver_fixed += mjMAX(prec, mul);
  }
  // seed the persistent active set from the first broad phase, warm-starting lam and the age
  // from the per-vertex stores; cap gracefully if candidates would starve the remaining stack
  naset = ncand;
  if (naset > 0) {
    size_t total_avail = d->narena - d->pstack - cand_off;
    size_t reserve = solver_fixed + fixed_es + native_efc;
    size_t usable = total_avail > reserve ? total_avail - reserve : 0;
    size_t max_aset = (usable / 2) / (sizeof(mjcFlexPair) + sizeof(ipcCon));
    if ((size_t)naset > max_aset) {
      mj_warning(d, mjWARN_CONTACTFULL, naset);
      naset = (int)max_aset;
      d->parena = naset > 0 ? (size_t)((char*)(cand + naset) - (char*)d->arena) : cand_off;
#ifdef mjUSEASAN
      ASAN_POISON_MEMORY_REGION((char*)d->arena + d->parena, d->narena - d->pstack - d->parena);
#endif
    }
  }
  aset = (ipcCon*)mj_arenaAllocByte(d, (naset ? naset : 1) * sizeof(ipcCon), _Alignof(ipcCon));
  if (!aset) {
    mj_freeStack(d);
    mjERROR("arena too small for the IPC active set (%d pairs): increase the model's memory",
            naset);
  }
  for (int c=0; c < naset; c++) {
    ipcCon* a0 = &aset[c];
    memset(a0, 0, sizeof(ipcCon));
    a0->type = cand[c].type;
    for (int q=0; q < 4; q++) a0->idx[q] = cand[c].idx[q];
    a0->gi = cand[c].g;
    a0->cnt = ipc_conAge(a0, d->flexvert_conage, pt2vg);
  }
  // Call 1 seeded aset with every pair whose gap at xold is below m0 = bo + pb; when none were
  // dropped and neither adhesion nor plugin SDFs are active, outer == 0 can reuse aset directly
  // whenever x - xold stays strictly below mjc_advance's 0.8*m0 (and 1D standoff) margin
  int cand0_valid = (!adh && !has_plugin_sdf &&
                     d->warning[mjWARN_CONTACTFULL].number == warn_cf0);
  // reclaim the dead initial candidate list immediately: slide aset down to an aligned home
  // offset at cand_off so outer == 0 does not hold both cand and aset on the arena
  size_t aset_align = _Alignof(ipcCon);
  uintptr_t base_addr = (uintptr_t)d->arena + cand_off;
  size_t pad = (aset_align - (base_addr % aset_align)) % aset_align;
  size_t aset_off = cand_off + pad;
  size_t aset_bytes = (naset ? naset : 1) * sizeof(ipcCon);
#ifdef mjUSEASAN
  ASAN_UNPOISON_MEMORY_REGION((char*)d->arena + aset_off, aset_bytes);
#endif
  if (naset) {
    memmove((char*)d->arena + aset_off, aset, naset * sizeof(ipcCon));
  }
  aset = (ipcCon*)((char*)d->arena + aset_off);
  d->parena = aset_off + aset_bytes;
#ifdef mjUSEASAN
  ASAN_POISON_MEMORY_REGION((char*)d->arena + d->parena, d->narena - d->pstack - d->parena);
#endif
  for (int i=0; i < 3 * nstate; i++)
    xfree[i] = xold[i];
  // linearize the seeded pairs at the committed position, partition the per-vertex normal load
  // across the resting pairs (ipc_seedLambda), and publish their lagged friction rows in the
  // metric (ipc_friction), saving efm_c and qacc_smooth to restore at commit
  mjtNum* efm_c_saved = NULL;
  mjtNum* qacc_smooth_saved = NULL;
  mjtNum* adh_fmax0 = NULL;
  mjtNum* adh_da0 = NULL;
  int can_skip_smooth = d->efm_active && mj_effCanSkipQaccSmooth(m, d) && nown == m->nv &&
                        !(mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv);
  int fric_skipped = 0;
  ipc_tm = ipc_tick(d, ipc_tm, mjTIMER_ADVANCE);
  if (naset) {
    ipc_ensureInterpVerts(m, inp, aset, naset, pt2flex, pt2vg, mass);
    ipc_initPairParams(m, aset, naset, mass, rad, ghat, pt2flex, flist1d);
    ipcGapArg ga = {aset, NULL, NULL, naset, 0, xfree, gv, ge, rad};
    ipc_gapLoop(m, d, &ga);
    ipc_seamDedup(d, aset, naset);
    ipc_updateActiveAreaMass(m, d, inp, aset, naset, pt2flex, pt2vg, npt, nfn, mass);
    ipc_seedLambda(d, aset, naset, d->flexvert_lambda, pt2vg, npt);
    ipc_tm = ipc_tickCol(d, ipc_tm, mjTIMER_COL_NARROW);
    if (d->efm_active && m->nv > 0) {
      efm_c_saved = mjSTACKALLOC(d, m->nv, mjtNum);
      qacc_smooth_saved = mjSTACKALLOC(d, m->nv, mjtNum);
      mju_copy(efm_c_saved, d->efm_c, m->nv);
      mju_copy(qacc_smooth_saved, d->qacc_smooth, m->nv);
    }
    if (adh) {
      adh_fmax0 = mjSTACKALLOC(d, naset, mjtNum);
      adh_da0 = mjSTACKALLOC(d, naset, mjtNum);
      ipc_buildAdhParams(m, d, adh, aset, naset, xfree, adh_fmax0, adh_da0);
    }
    if (ipc_friction(m, d, aset, naset, dofadr, pbody, pjnv, pjadr, pjdof, pjac, pt2flex, flist,
                     flist1d, pt2vg, inp, adh_fmax0, adh_da0)) {
      // Defer the post-friction mj_effSolve when the primal solver starts from qacc_warmstart:
      // working-set seeding uses the pre-friction xtil (omitted violated pairs are re-admitted
      // after each solve), the merit line search uses exact force-form Gauss differences without
      // a*, and any nefc == 0 inner solve triggers ipc_solveSmooth lazily. Requiring nown == m->nv
      // keeps qacc_smooth unread on tangent and commit projections; mj_effCanSkipQaccSmooth shares
      // the solver-option and CG 1D-bending-rod guards with mj_effSkipQaccSmooth.
      if (can_skip_smooth) {
        fric_skipped = 1;
      } else {
        ipc_solveSmooth(m, d);
        for (int i=0; i < m->nv; i++)
          wtil[i] = own[i] ? d->qvel[i] + h * d->qacc_smooth[i] : 0;
        ipc_points(m, d, wtil, xold, h, npt, dofadr, pbody, pjnv, pjadr, pjdof, pjac, npa, inp,
                   xtil);
        // w is still 0 (naset > 0 -> ncand > 0), x is still xold, and kinematics stay at q_n
      }
      // refresh metric lower-triangle/scratch reserve after lagged friction rows joined efm_con
      if (d->efm_active) {
        solver_fixed = solver_base;
        if (flg_newton) {
          int s_nr1 = 0, s_nR = 0, s_conK = 0;
          int nScap = mj_effLowerCap(m, d, -1, 0, &s_nr1, &s_nR, &s_conK);
          solver_fixed +=
              2 * (size_t)nScap * (sizeof(mjtNum) + sizeof(int)) +
              mj_effLowerScratch(m->nv, s_nr1, s_nR);
        }
        size_t prec = mj_effPrecScratch(m, d);
        size_t mul = mj_effMulAddScratch(m, d);
        solver_fixed += mjMAX(prec, mul);
      }
    } else {
      efm_c_saved = NULL;
      qacc_smooth_saved = NULL;
    }
    ipc_tm = ipc_tick(d, ipc_tm, mjTIMER_CONSTRAINT);
  }
  // post-friction base smooth shift and free-flight acceleration, saved so per-outer softening
  // adhesion forces can be injected for the inner solve and restored before ipc_merit
  mjtNum* efm_c_base = NULL;
  mjtNum* qfrc_smooth_base = NULL;
  mjtNum* qacc_smooth_base = NULL;
  if (adh && m->nv > 0) {
    qacc_smooth_base = mjSTACKALLOC(d, m->nv, mjtNum);
    mju_copy(qacc_smooth_base, d->qacc_smooth, m->nv);
    if (d->efm_active) {
      efm_c_base = mjSTACKALLOC(d, m->nv, mjtNum);
      mju_copy(efm_c_base, d->efm_c, m->nv);
    } else {
      qfrc_smooth_base = mjSTACKALLOC(d, m->nv, mjtNum);
      mju_copy(qfrc_smooth_base, d->qfrc_smooth, m->nv);
    }
  }
  // outer loop (the paper's Alg. 1): one discrete solve per iteration; beta accumulates the
  // fraction of the motion the committed position has absorbed
  mjtNum beta = 0.0;
  int inner_cap = 1;           // one solve per outer iteration
  int outer_cap = 1024;
  int stall = 0, stalled = 0;       // consecutive iterations without a feasible advance
  int hold_1d = 0, hold_1d_cap = 0; // consecutive 1D admission holds
  mjtNum last_ls_alpha = 1.0;  // accepted line-search step of the last iteration
  int nefc_qp = 0;             // nefc as the QP saw it; the merit scores exactly these rows
  int bad_dof = -1;            // set when an inner solve yields a bad qacc or non-finite x
  for (int outer=0; outer < outer_cap && nown > 0; outer++) {  // nown: rigid-only runs too
    ipcCon* wcon = aset;  // the working set is the persistent active set
    int wncon = naset;
    // linearize the pairs at xfree (Eq. 10): c(x) is linear in x for this iteration.
    // On outer == 0, aset was already linearized at xfree (= xold) above before ipc_seedLambda.
    if (outer > 0) {
      ipcGapArg ga = {wcon, NULL, NULL, wncon, 0, xfree, gv, ge, rad};
      ipc_gapLoop(m, d, &ga);
      ipc_seamDedup(d, wcon, wncon);
      ipc_updateActiveAreaMass(m, d, inp, wcon, wncon, pt2flex, pt2vg, npt, nfn, mass);
      ipc_tm = ipc_tickCol(d, ipc_tm, mjTIMER_COL_NARROW);
    }
    // x persists across outer iterations (the paper's warm start)
    // per-outer adhesion parameters (local stack frame freed before mjc_candidatesTopo so lazy
    // dim-3 surface tables in ctopo keep living on mj_ipc's outer stack frame)
    int has_active_adh = 0;
    if (adh) mj_markStack(d);
    mjtNum* adh_fmax = NULL;
    mjtNum* adh_da = NULL;
    mjtNum* qfrc_soft = NULL;
    int nsoft = 0;
    if (adh && wncon > 0) {
      if (outer == 0 && adh_fmax0) {
        adh_fmax = adh_fmax0;
        adh_da = adh_da0;
      } else {
        adh_fmax = mjSTACKALLOC(d, wncon, mjtNum);
        adh_da = mjSTACKALLOC(d, wncon, mjtNum);
        ipc_buildAdhParams(m, d, adh, wcon, wncon, xfree, adh_fmax, adh_da);
      }
      mj_markStack(d);
      int* tcol = mjSTACKALLOC(d, m->nv > 0 ? m->nv : 1, int);
      mjtNum* tval = mjSTACKALLOC(d, m->nv > 0 ? m->nv : 1, mjtNum);
      for (int c=0; c < wncon; c++) {
        if (adh_fmax[c] <= 0 || adh_da[c] <= mjMINVAL) continue;
        const ipcCon* con = &wcon[c];
        mjtNum delta = ipc_pairStandoff(m, pt2flex, flist1d, IPC_PAIR(con), rad, ghat);
        mjtNum s0 = con->ld0 - delta;
        if (s0 < adh_da[c]) has_active_adh = 1;
        mjtNum dp = IPC_ADH_PEAK * adh_da[c];
        if (dp > mjMINVAL && adh_da[c] - dp > mjMINVAL && s0 > dp && s0 < adh_da[c]) {
          if (!qfrc_soft) {
            mj_freeStack(d);
            qfrc_soft = mjSTACKALLOC(d, m->nv > 0 ? m->nv : 1, mjtNum);
            mju_zero(qfrc_soft, m->nv);
            mj_markStack(d);
            tcol = mjSTACKALLOC(d, m->nv > 0 ? m->nv : 1, int);
            tval = mjSTACKALLOC(d, m->nv > 0 ? m->nv : 1, mjtNum);
          }
          mjtNum f0 = adh_fmax[c] * (adh_da[c] - s0) / (adh_da[c] - dp);
          int rn = ipc_tangentRow(m, d, con, con->ln, dofadr, pbody, pjnv, pjadr, pjdof, pjac,
                                  pt2flex, NULL, pt2vg, inp, tcol, tval);
          for (int a=0; a < rn; a++)
            qfrc_soft[tcol[a]] -= f0 * tval[a];
          nsoft++;
        }
      }
      mj_freeStack(d);
    }
    int flex_converged_out = 0, artic_converged_out = 0, newton_converged_out = 0;
    for (int it=0; it < inner_cap && nown > 0; it++) {
      // one set: the injected rows and the merit are built from the same active set, which is
      // already the CCD-admitted one, so no proximity test decides membership
      // (IpcTest.SelfContactConservesMomentum guards the agreement)
      int nacon = wncon;
      // Inner solve: one discrete constraint solve with every active pair published as a
      // frictionless contact row of the constraint solver, whether or not the model also has
      // rigid bodies. In a pure-flex model the native contact rows are dropped, since the pairs
      // replace them; with rigid bodies they stay (rigid contact with friction). A pair's row is
      // unilateral: it costs nothing while the linearized gap is outside the wall and is the AL
      // quadratic inside it, and the solver decides which at every iteration and line-search
      // trial from the row's state, so a pair that is not touching cannot hold or pull. The
      // converged qacc is the search direction for the merit line search below.
      {
        mjtNum h2 = 1 / ih2;
        mj_markStack(d);
        // inject softening adhesion pull into the smooth force for the inner solve only; defer
        // ipc_solveSmooth under the same guard as fric_skipped (mj_solPrimal reads d->efm_c
        // directly, and an unconstrained nefc == 0 solve triggers ipc_solveSmooth lazily below)
        int soft_skipped = 0;
        if (nsoft > 0 && m->nv > 0) {
          if (d->efm_active) {
            mju_addTo(d->efm_c, qfrc_soft, m->nv);
            if (can_skip_smooth) {
              soft_skipped = 1;
            } else {
              ipc_solveSmooth(m, d);
            }
          } else {
            mju_addTo(d->qfrc_smooth, qfrc_soft, m->nv);
            mj_solveM(m, d, d->qacc_smooth, d->qfrc_smooth, 1);
          }
        }
        // The working set: only the pairs that can push are published. A pair starts in it when
        // its row is violated at the predictor or at the iterate, on the residual of
        // ipc_pairResidual: the linearized gap inside the wall (a pair that carried load sits
        // inside its wall by its force over mu; the multiplier alone does not qualify, since the
        // per-vertex warm start hands it to every pair of a loaded vertex); after each solve
        // every omitted pair is tested at the proposal with the same residual, the violated ones
        // join and the subproblem is solved again, warm-started from the proposal; every round
        // admits at least one pair, so the rounds end. With the linearization and the
        // multipliers fixed, an omitted pair the proposal does not violate has zero energy and
        // gradient there, so the restricted minimizer is the full one; the omitted pairs are
        // then checked once per solve instead of on every CG iteration.
        int x_at_xfree = (outer == 0 && naset > 0);
        char* inws = mjSTACKALLOC(d, nacon + 1, char);
        char* inws_adh = adh ? mjSTACKALLOC(d, nacon + 1, char) : NULL;
        for (int c=0; c < nacon; c++) {
          const ipcCon* con = &wcon[c];
          if (inws_adh) inws_adh[c] = 0;
          if (con->dup_rep >= 0) {
            inws[c] = 0;
            continue;
          }
          mjtNum s0 = con->ld0 - con->delta;
          mjtNum rbase = s0;
          if (con->lam != 0) rbase -= con->lam / con->mu;
          mjtNum dtil = 0;
          const int* liv = ipc_conVerts(con);
          for (int p=0; p < con->lniv; p++) {
            int v = liv[p];
            for (int k=0; k < 3; k++)
              dtil += con->lcw[p] * con->ln[k] * (xtil[3 * v + k] - xfree[3 * v + k]);
          }
          mjtNum dx_cur = 0;
          if (!x_at_xfree) {
            for (int p=0; p < con->lniv; p++) {
              int v = liv[p];
              for (int k=0; k < 3; k++)
                dx_cur += con->lcw[p] * con->ln[k] * (x[3 * v + k] - xfree[3 * v + k]);
            }
          }
          if (rbase + dtil < 0) {
            inws[c] = 1;
          } else {
            inws[c] = (rbase + dx_cur < 0);
          }
          if (inws_adh && adh_fmax[c] > 0 && adh_da[c] > 0) {
            mjtNum dp = IPC_ADH_PEAK * adh_da[c];
            if (s0 <= dp && (s0 > 0 || s0 + dtil > 0 || s0 + dx_cur > 0)) {
              inws_adh[c] = 1;
              has_active_adh = 1;
            }
          }
        }
        mjtNum* ws_entry = mjSTACKALLOC(d, m->nv, mjtNum);
        mju_copy(ws_entry, d->qacc_warmstart, m->nv);
        uint64_t max_num = ((uint64_t)INT_MAX < (uint64_t)(SIZE_MAX / sizeof(mjtNum)))
                               ? (uint64_t)INT_MAX
                               : (uint64_t)(SIZE_MAX / sizeof(mjtNum));
        uint64_t max_cap = max_num / (3 * IPC_NPT);
        for (;;) {
          // size the row-assembly scratch by the active working set (not nacon), and budget for
          // es* + ipc_efcPublish + PrimalAllocate together (capping with mjWARN_CONTACTFULL
          // instead of overflowing mj_stackAlloc on extreme candidate spikes)
          int nws = 0, nws_total = 0, ws_capped = 0;
          uint64_t xcap_u64 = 1;
          size_t avail = mj_stackBytesAvailable(d);
          size_t es_budget = avail > solver_fixed ? ((avail - solver_fixed) / 4) * 3 : 0;
          size_t used_es = fixed_es + native_efc;
          for (int c=0; c < nacon; c++) {
            int rmult = (inws[c] ? 1 : 0) + (inws_adh && inws_adh[c] ? 1 : 0);
            if (!rmult) continue;
            nws_total += rmult;
            int pn = 0;
            if (pjmax > 0 || has_interp) {
              const int* liv = ipc_conVerts(&wcon[c]);
              for (int p=0; p < wcon[c].lniv; p++) {
                int v = liv[p];
                pn += pjnv[v] + (vxdof ? vxdof[v] : 0);
              }
              if (pn > m->nv) pn = m->nv;
            }
            uint64_t add_x = (uint64_t)rmult * (uint64_t)pn;
            size_t add_bytes = (size_t)rmult * per_row_es + (size_t)add_x * per_x_es;
            if (ws_capped || (uint64_t)nws + (uint64_t)rmult >= max_cap ||
                add_x > max_num - xcap_u64 ||
                add_bytes > es_budget || used_es > es_budget - add_bytes) {
              inws[c] = 0;
              if (inws_adh) inws_adh[c] = 0;
              ws_capped = 1;
              continue;
            }
            nws += rmult;
            xcap_u64 += add_x;
            used_es += add_bytes;
          }
          if (ws_capped) {
            mj_warning(d, mjWARN_CONTACTFULL, nws_total);
          }
          int cap = nws + 1;
          int xcap = (int)xcap_u64;
          mj_markStack(d);
          // per working-set row: dof triples and weights (esbase, esw), stiffness (esD), reference
          int* esnpt = mjSTACKALLOC(d, cap, int);
          int* esbase = mjSTACKALLOC(d, IPC_NPT * cap, int);
          mjtNum* esw = mjSTACKALLOC(d, 3 * IPC_NPT * cap, mjtNum);
          mjtNum* esD = mjSTACKALLOC(d, cap, mjtNum);
          mjtNum* esref = mjSTACKALLOC(d, cap, mjtNum);
          // and, for pinned corners on articulated bodies and interpolated flex nodes, the extra
          // columns (esxdof, esxval; esxnum entries from esxadr)
          int* esxadr = mjSTACKALLOC(d, cap, int);
          int* esxnum = mjSTACKALLOC(d, cap, int);
          int* esxdof = mjSTACKALLOC(d, xcap, int);
          mjtNum* esxval = mjSTACKALLOC(d, xcap, mjtNum);
        int npair = 0, nx = 0;
        for (int pass=0; pass < (adh ? 2 : 1); pass++) {
          mjtNum sgn = (pass == 0) ? 1.0 : -1.0;
          for (int c=0; c < nacon; c++) {
            if (pass == 0 ? !inws[c] : !inws_adh[c]) continue;
            ipcCon* con = &wcon[c];
            mjtNum delta = con->delta;
            mjtNum D, refc;
            if (pass == 0) {
              mjtNum mu = con->mu;
              D = ipc_decayScale(mu, ipc_cntExp(con->cnt));
              refc = -mjd_flexContactResidual(mu, con->ld0 - delta, 0, con->lam);
            } else {
              mjtNum dp = IPC_ADH_PEAK * adh_da[c];
              if (dp <= mjMINVAL) continue;
              D = adh_fmax[c] / dp;
              refc = con->ld0 - delta;  // flipped unilateral row: J*qacc - refc = -(d_lin - delta)
            }
            // D = mu/h^2: the inertia is in acceleration units, 1/h^2 heavier than in position form
            mjtNum Dih2 = D * ih2;
            if (!(Dih2 > mjMINVAL) || !isfinite(Dih2)) continue;
            int np = 0, nx_pair = 0, has_interp_pair = 0;
            esxadr[npair] = nx;
            // the reference is exact: the h*Rqv terms cancel per vertex against J*qacc
            const int* liv = ipc_conVerts(con);
            for (int p=0; p < con->lniv; p++) {
              int v = liv[p];
              if (dofadr[v] < 0) {
                if (pjnv[v] > 0) {  // pinned to an articulated body: its chain's columns
                  int NV = pjnv[v], a0 = pjadr[v];
                  for (int j=0; j < NV; j++) {
                    mjtNum nj = 0;
                    for (int k=0; k < 3; k++) nj += con->ln[k] * pjac[3 * a0 + k * NV + j];
                    nx_pair = ipc_rowAdd(esxdof + nx, esxval + nx, nx_pair, pjdof[a0 + j],
                                         sgn * con->lcw[p] * nj * h2);
                  }
                  for (int k=0; k < 3; k++)
                    refc -= sgn * con->lcw[p] * con->ln[k] *
                            (xold[3 * v + k] + h * pvel[3 * v + k] - xfree[3 * v + k]);
                } else if (has_interp && fnadr[pt2flex[v]] >= 0) {
                  has_interp_pair = 1;
                  if (fidx[v] >= 0) {
                    for (int k=0; k < 3; k++)
                      refc -= sgn * con->lcw[p] * con->ln[k] *
                              (xold[3 * v + k] + h * pvel[3 * v + k] - xfree[3 * v + k]);
                  }
                }
                continue;  // static body or interpolated flex (assembled below)
              }
              const mjtNum* R = d->xmat + 9 * pbody[v];
              const mjtNum* qv = d->qvel + dofadr[v];
              mjtNum Rtn[3], Rqv[3];
              mju_mulMatTVec3(Rtn, R, con->ln);
              mju_mulMatVec3(Rqv, R, qv);
              esbase[IPC_NPT*npair + np] = dofadr[v];
              for (int k=0; k < 3; k++) {
                esw[3*IPC_NPT*npair + 3*np + k] = sgn * con->lcw[p] * Rtn[k] * h2;
                refc -= sgn * con->lcw[p] * con->ln[k] *
                        (xold[3 * v + k] + h * Rqv[k] - xfree[3 * v + k]);
              }
              np++;
            }
            if (has_interp_pair) {
              nx_pair = ipc_addInterpRow(m, d, con, con->ln, sgn * h2, pt2flex, pt2vg, inp,
                                         esxdof + nx, esxval + nx, nx_pair);
            }
            if (np == 0 && nx_pair == 0) continue;
            if (!isfinite(refc)) continue;
            esnpt[npair] = np;
            esD[npair] = Dih2;
            esref[npair] = refc;
            esxnum[npair] = nx_pair;
            nx += nx_pair;
            npair++;
          }
        }
        int savednefc = d->nefc;
        nefc_qp = d->nefc;
        // The subproblem is solved on the shared primal path (Newton or CG) over the monolithic
        // problem. A loosely solved subproblem suffices per outer AL iteration; the iteration cap
        // is the model's opt.iterations.
        // solver_niter is zeroed per solve; accumulate it so the step reports its total
        int niter[mjNISLAND];
        for (int i=0; i < mjNISLAND; i++) niter[i] = d->solver_niter[i];
        // publish the pairs as contact rows for the duration of the solve
        ipcEfcRows saved;
        mj_markStack(d);
        ipc_efcPublish(m, d, &saved, npair, esnpt, esbase, esw, esD, esref, esxadr, esxnum, esxdof,
                       esxval);
        ipc_tm = ipc_tick(d, ipc_tm, mjTIMER_CONSTRAINT);
        int smooth_skipped = nsoft > 0 ? soft_skipped : fric_skipped;
        if (smooth_skipped && d->nefc == 0) {
          ipc_solveSmooth(m, d);
          if (nsoft == 0) {
            if (qacc_smooth_base) mju_copy(qacc_smooth_base, d->qacc_smooth, m->nv);
            fric_skipped = 0;
          } else {
            soft_skipped = 0;
          }
          smooth_skipped = 0;
        }
        // monolithic primal solve (islands disabled under IPC)
        mj_fwdConstraintSkip(m, d, smooth_skipped && d->nefc > 0);
        ipc_tm = mjcb_time ? mj_callTime() : 0;
        ipc_efcRowForce(m, d, saved.nefc, qfrc_rows);  // the pairs' share of the solve's force
        if (nsoft > 0 && m->nv > 0) mju_addTo(qfrc_rows, qfrc_soft, m->nv);
        ipc_efcRestore(d, &saved);
        mj_freeStack(d);  // frees ipc_efcPublish frame
        mj_freeStack(d);  // frees per-round es* frame
        for (int i=0; i < mjNISLAND; i++) d->solver_niter[i] += niter[i];
        d->nefc = savednefc;
        // the proposal: the solve's acceleration as a tangent on the owned dofs, and its points
        for (int i=0; i < m->nv; i++) {
          if (own[i]) {
            if (mju_isBad(d->qacc[i])) {
              bad_dof = i;
              break;
            }
            wprop[i] = d->qvel[i] + h * d->qacc[i];
          } else {
            wprop[i] = 0;
          }
        }
        if (bad_dof >= 0) {
          break;
        }
        ipc_points(m, d, wprop, xold, h, npt, dofadr, pbody, pjnv, pjadr, pjdof, pjac, npa, inp,
                   xprop);
        if (ws_capped) {
          break;
        }
        // the omitted pairs' most violated row at the proposal
        int nadd = 0;
        for (int c=0; c < nacon; c++) {
          if (wcon[c].dup_rep >= 0) continue;
          const ipcCon* con = &wcon[c];
          if (!inws[c]) {
            mjtNum r = ipc_pairResidual(con, xprop, xfree);
            if (r < -IPC_WS_TOL) {
              inws[c] = 1;
              nadd++;
            }
          }
          if (inws_adh && !inws_adh[c] && adh_fmax[c] > 0 && adh_da[c] > 0) {
            mjtNum s0 = con->ld0 - con->delta;
            mjtNum dp = IPC_ADH_PEAK * adh_da[c];
            if (s0 <= dp) {
              mjtNum sprop = s0;
              const int* liv = ipc_conVerts(con);
              for (int p=0; p < con->lniv; p++) {
                int v = liv[p];
                for (int k=0; k < 3; k++)
                  sprop += con->lcw[p] * con->ln[k] * (xprop[3 * v + k] - xfree[3 * v + k]);
              }
              if (sprop > IPC_WS_TOL) {
                inws_adh[c] = 1;
                has_active_adh = 1;
                nadd++;
              }
            }
          }
        }
        if (nadd == 0) break;
        mju_copy(d->qacc_warmstart, d->qacc, m->nv);  // the next round starts from this proposal
        }
        mju_copy(d->qacc_warmstart, ws_entry, m->nv);
        // restore post-friction base smooth force/acceleration before merit evaluation so
        // ipc_gaussCost does not double-count the linearized softening pull
        if (nsoft > 0 && m->nv > 0) {
          if (d->efm_active) {
            mju_copy(d->efm_c, efm_c_base, m->nv);
          } else {
            mju_copy(d->qfrc_smooth, qfrc_smooth_base, m->nv);
          }
          mju_copy(d->qacc_smooth, qacc_smooth_base, m->nv);
        }
        // the converged solution is a search direction, not a commit: the AL energy is finite,
        // so a converged step is large and must be line-searched
        if (bad_dof < 0) {
          for (int i=0; i < m->nv; i++)
            ddw[i] = own[i] ? wprop[i] - w[i] : 0;
        }
        mj_freeStack(d);
      }
      if (bad_dof >= 0) {
        break;
      }
      // convergence per block on the solved direction: the articulated block must converge before
      // the outer loop may end (an unconverged rigid step injects energy through the explicit
      // contact reference), while the flex block may take the full-step bail (AL contact is
      // stable unconverged, and forcing it under load costs many outer iterations)
      int newton_converged = 0;
      {
        mjtNum maxf = 0, maxa = 0;
        for (int i=0; i < m->nv; i++) {
          if (!own[i]) continue;
          mjtNum a = ddw[i] < 0 ? -ddw[i] : ddw[i];
          if (isflexdof[i]) {
            if (a > maxf) maxf = a;
          } else if (a > maxa) {
            maxa = a;
          }
        }
        mjtNum vel_tol_f = IPC_VEL_TOL;
        if (has_active_adh && min_adh_da > 0) {
          mjtNum t = 0.02 * min_adh_da / h;
          if (t < 1e-4) t = 1e-4;
          if (t < vel_tol_f) vel_tol_f = t;
        }
        flex_converged_out = (maxf <= vel_tol_f);     // vacuously 1 with no flex dofs
        artic_converged_out = (maxa <= IPC_VEL_TOL);  // vacuously 1 with no articulated dofs
        newton_converged = flex_converged_out && artic_converged_out;
        newton_converged_out = newton_converged;
      }
      // line search on the merit, the solve's own objective at the trial state (ipc_merit). The
      // full linearized step overshoots into penetration and the CCD advance then collapses.
      // When newton_converged is set, alpha = 1.0 (wprop / xprop) is accepted unconditionally.
      if (newton_converged) {
        mju_copy(w, wprop, m->nv);
        for (int i=0; i < 3 * nstate; i++)
          x[i] = xprop[i];
        last_ls_alpha = 1.0;
      } else {
        mjtNum *qacc0 = NULL, *g0 = NULL, *qacc_tr = NULL, *da = NULL, *Mda = NULL;
        mjtNum E0 = 0, lin = 0, quad = 0;
        if (fric_skipped) {
          mj_markStack(d);
          qacc0 = mjSTACKALLOC(d, m->nv, mjtNum);
          g0 = mjSTACKALLOC(d, m->nv, mjtNum);
          qacc_tr = mjSTACKALLOC(d, m->nv, mjtNum);
          da = mjSTACKALLOC(d, m->nv, mjtNum);
          Mda = mjSTACKALLOC(d, m->nv, mjtNum);
          ipc_tangentQacc(m, d, w, own, h, qacc0);
          mj_mulM(m, d, g0, qacc0);
          mj_effMulAdd(m, d, g0, qacc0, /*flg_contact=*/1);
          for (int i=0; i < m->nv; i++) {
            g0[i] -= d->qfrc_smooth[i] + d->efm_c[i] + (d->efm_ca ? d->efm_ca[i] : 0);
          }
          E0 = ipc_nonGaussMerit(m, d, x, qacc0, xfree, h, nefc_qp, wcon, wncon, adh_fmax, adh_da);
        } else {
          E0 = ipc_merit(m, d, x, w, own, xfree, h, nefc_qp, wcon, wncon, adh_fmax, adh_da);
        }
        mjtNum alpha = 1.0;
        // monotone decrease with slop, up to 8 halvings, always accepting the final trial
        for (int ls=0; ls < 8; ls++) {
          if (ls == 0) {
            mju_copy(wn, wprop, m->nv);
            for (int i=0; i < 3 * nstate; i++)
              xn[i] = xprop[i];
          } else {
            for (int i=0; i < m->nv; i++)
              wn[i] = own[i] ? w[i] + alpha * ddw[i] : 0;
            ipc_points(m, d, wn, xold, h, npt, dofadr, pbody, pjnv, pjadr, pjdof, pjac, npa, inp,
                       xn);
          }
          mjtNum dE;
          if (fric_skipped) {
            ipc_tangentQacc(m, d, wn, own, h, qacc_tr);
            if (ls == 0) {
              // wn = w + alpha*ddw on all owned DOFs (nown == m->nv), so da scales linearly
              // with alpha and backtracking halvings reuse lin and quad without re-multiplying
              mju_sub(da, qacc_tr, qacc0, m->nv);
              mj_mulM(m, d, Mda, da);
              mj_effMulAdd(m, d, Mda, da, /*flg_contact=*/1);
              lin = mju_dot(da, g0, m->nv);
              quad = mju_dot(da, Mda, m->nv) / 2;
            }
            mjtNum dEg = h * h * alpha * (lin + alpha * quad);
            mjtNum Etr_c = ipc_nonGaussMerit(m, d, xn, qacc_tr, xfree, h, nefc_qp, wcon, wncon,
                                             adh_fmax, adh_da);
            dE = dEg + (Etr_c - E0);
          } else {
            dE = ipc_merit(m, d, xn, wn, own, xfree, h, nefc_qp, wcon, wncon, adh_fmax, adh_da) -
                 E0;
          }
          if (dE <= (mjtNum)1e-12) break;
          alpha /= 2;
        }
        if (fric_skipped) {
          mj_freeStack(d);
        }
        mju_copy(w, wn, m->nv);  // always accept the final trial
        for (int i=0; i < 3 * nstate; i++)
          x[i] = xn[i];
        last_ls_alpha = alpha;
      }
    }
    if (bad_dof >= 0) {
      if (adh) {
        mj_freeStack(d);
      }
      break;
    }
    // abort before multiplier update and swept broadphase if any moving point became non-finite
    for (int v=0; v < npt && bad_dof < 0; v++) {
      if (fidx[v] < 0 && pjnv[v] <= 0) {
        continue;
      }
      for (int c=0; c < 3; c++) {
        mjtNum dv = x[3 * v + c] - xfree[3 * v + c];
        if (!isfinite(dv)) {
          bad_dof = ipc_pointOwnedDof(m, v, dofadr, pjnv, pjadr, pjdof, pt2flex, inp, own);
          if (bad_dof >= 0 && !mju_isBad(d->qacc[bad_dof])) {
            d->qacc[bad_dof] = dv;
          }
          break;
        }
      }
    }
    if (bad_dof >= 0) {
      if (adh) {
        mj_freeStack(d);
      }
      break;
    }
    // non-penetration advance, in this order: multiplier update on the persistent set, re-query
    // the candidates at xfree over the swept segment xfree -> x, CCD fraction, merge the admitted
    // candidates, advance xfree by that fraction
    ipc_flexLamUpdate(d, x, xfree, aset, naset, d->flexvert_lambda, pt2vg, npt, adh_fmax, adh_da);
    if (adh) mj_freeStack(d);
    ipc_ageStep(d->flexvert_conage, aset, naset, pt2vg, npt, ageload);
    ipc_tm = ipc_tick(d, ipc_tm, mjTIMER_CONSTRAINT);
    // the sweep x - xfree per point, the pinned points on articulated bodies included; a point
    // pinned to a static body does not move (its xfree can differ from x by round-off)
    for (int v=0; v < npt; v++)
      for (int c=0; c < 3; c++)
        dxp[3 * v + c] = (fidx[v] >= 0 || pjnv[v] > 0) ? x[3 * v + c] - xfree[3 * v + c] : 0;
    // re-query over the swept segment xfree -> x: the base reach is the band, extended per point by
    // its travel, so a pair the proposal crosses is a candidate however far it flings the point
    if (adh) {
      ipc_adhUpdateReach(m, adh, d->flexvert_lambda, adh_reach);
    }
    size_t loop_cand_off = d->parena;
    size_t ccd_total = d->narena - d->pstack - loop_cand_off;
    size_t ccd_fixed = 2 * mj_stackFrameBytes() +
                       mj_stackBytes((size_t)(npt > 0 ? npt : 1) * sizeof(mjtNum),
                                     _Alignof(mjtNum)) +
                       2 * mj_stackBytes(sizeof(mjtNum), _Alignof(mjtNum)) +
                       2 * mj_stackBytes(sizeof(int), _Alignof(int));
    size_t ccd_per = sizeof(mjcFlexPair) + 2 * sizeof(mjtNum) + 2 * sizeof(int);
    size_t max_ccd = ccd_total > ccd_fixed ? (ccd_total - ccd_fixed) / ccd_per : 0;
    int reused_cand0 = 0;
    if (outer == 0 && cand0_valid && (naset == 0 || (size_t)naset <= max_ccd) &&
        ipc_canReuseCand0(m, d, &ctopo, flist, fxadr, nfd, rad, dxp, ghat)) {
      if (naset == 0) {
        cand = NULL;
        ncand = 0;
        reused_cand0 = 1;
      } else {
        mjcFlexPair* cp = (mjcFlexPair*)mj_arenaAllocByte(
            d, (size_t)naset * sizeof(mjcFlexPair), _Alignof(mjcFlexPair));
        if (cp) {
          for (int c=0; c < naset; c++) {
            cp[c].type = aset[c].type;
            for (int q=0; q < 4; q++) cp[c].idx[q] = aset[c].idx[q];
            cp[c].g = aset[c].gi;
          }
          cand = cp;
          ncand = naset;
          reused_cand0 = 1;
        }
      }
    }
    if (reused_cand0) {
      ipc_cand0_reuse_count++;
    } else {
      ncand = mjc_candidatesTopo(m, d, xfree, gv, ge, NULL, NULL, 0, 0, rad, thresh, threshGeom,
                                 xfree, x, ghat, nfv, npt, fidx, pjnv, flist, fxadr, nfd, pt2flex,
                                 &ctopo, &cand);
    }
    ipc_tm = ipc_tickCol(d, ipc_tm, mjTIMER_COL_BROAD);
    // per-query scratch: the gap at xfree, the closing flag from mjc_advance and the admission
    // mask handed to the merge; cap gracefully if candidates would exhaust the remaining stack
    if (ncand > 0 && (size_t)ncand > max_ccd) {
      mj_warning(d, mjWARN_CONTACTFULL, ncand);
      ncand = (int)max_ccd;
      d->parena = ncand > 0 ? (size_t)((char*)(cand + ncand) - (char*)d->arena) : loop_cand_off;
#ifdef mjUSEASAN
      ASAN_POISON_MEMORY_REGION((char*)d->arena + d->parena, d->narena - d->pstack - d->parena);
#endif
    }
    mjtNum ac = 1.0;
    int new_1d_viol = 0;
    if (ncand == 0) {
      ipc_mergeActiveSet(d, &aset, &naset, cand, 0, NULL, d->flexvert_lambda,
                         d->flexvert_conage, pt2vg, npt);
      ipc_ensureInterpVerts(m, inp, aset, naset, pt2flex, pt2vg, mass);
      ipc_initPairParams(m, aset, naset, mass, rad, ghat, pt2flex, flist1d);
      hold_1d = 0;
    } else {
      mj_markStack(d);
      mjtNum* cgap = mjSTACKALLOC(d, ncand, mjtNum);
      mjtNum* toi = mjSTACKALLOC(d, ncand, mjtNum);
      int* appr = mjSTACKALLOC(d, ncand, int);
      int* actc = mjSTACKALLOC(d, ncand, int);
      if (reused_cand0) {
        for (int c=0; c < ncand; c++) cgap[c] = aset[c].ld0;
      } else {
        ipcGapArg ga = {NULL, cand, cgap, ncand, 0, xfree, gv, ge, rad};
        ipc_gapLoop(m, d, &ga);
      }
      // conservative-advancement CCD (mjc_advance): the largest fraction of xfree -> x that keeps
      // every gap above a fraction of its current value; appr flags the pairs that close this step
      // and toi is each pair's collision time along xfree -> x
      ac = mjc_advance(m, d, xfree, dxp, gv, ge, rad, nfv, cand, ncand, cgap, pt2flex, appr, toi);
      // admit a candidate iff it is already distance-active or closes this step, and among the
      // closing ones only the earliest collision of at least one of its vertices (the paper's
      // filter): a primitive sweeping several layers admits the layer it meets first, not all. For
      // 1D pairs, also admit candidates whose proposal x enters the physical standoff even when the
      // centerline sweep stayed above the 20% CCD floor (encoded as actc[c] == 2 to avoid re-running
      // mjc_pairGap after the merge).
      for (int c=0; c < ncand; c++) {
        if (!has1d && !adh) {
          actc[c] = (appr[c] || cgap[c] <= 0) ? 1 : 0;
          continue;
        }
        int pair1d = has1d && ipc_pairHas1d(m, pt2flex, flist, &cand[c]);
        mjtNum act_lim = pair1d ? ipc_pairStandoff1d(m, pt2flex, flist, &cand[c], rad) : 0.0;
        if (adh) {
          mjtNum da_c = ipc_candAdhRange(m, adh, d->flexvert_lambda, &cand[c]);
          if (da_c > 0) {
            mjtNum adh_lim = ipc_pairStandoff(m, pt2flex, flist1d, &cand[c], rad, ghat) + da_c;
            if (adh_lim > act_lim) act_lim = adh_lim;
          }
        }
        if (appr[c] || cgap[c] <= act_lim) {
          actc[c] = 1;
        } else if (pair1d) {
          mjtNum nn[3], cw[4];
          int idv[4], ni;
          mjtNum g = mjc_pairGap(&cand[c], m, d, x, gv, ge, rad, nn, idv, cw, &ni, act_lim);
          actc[c] = (g <= act_lim) ? 2 : 0;
        } else {
          actc[c] = 0;
        }
      }
      mjtNum* vmin = mjSTACKALLOC(d, npt > 0 ? npt : 1, mjtNum);
      for (int i=0; i < npt; i++) vmin[i] = 2.0;
      for (int c=0; c < ncand; c++) {
        if (!appr[c]) continue;
        int vv[4], npv = mjc_pairVerts(vv, IPC_PAIR(&cand[c]));
        for (int q=0; q < npv; q++)
          if (toi[c] < vmin[vv[q]]) vmin[vv[q]] = toi[c];
      }
      for (int c=0; c < ncand; c++) {
        if (!appr[c]) continue;
        mjtNum act_lim = (has1d && ipc_pairHas1d(m, pt2flex, flist, &cand[c]))
                             ? ipc_pairStandoff1d(m, pt2flex, flist, &cand[c], rad)
                             : 0.0;
        if (adh) {
          mjtNum da_c = ipc_candAdhRange(m, adh, d->flexvert_lambda, &cand[c]);
          if (da_c > 0) {
            mjtNum adh_lim = ipc_pairStandoff(m, pt2flex, flist1d, &cand[c], rad, ghat) + da_c;
            if (adh_lim > act_lim) act_lim = adh_lim;
          }
        }
        if (cgap[c] <= act_lim) continue;  // distance-active pairs stay admitted
        int vv[4], npv = mjc_pairVerts(vv, IPC_PAIR(&cand[c])), keep = 0;
        for (int q=0; q < npv; q++)
          if (toi[c] <= vmin[vv[q]] + (mjtNum)1e-12) keep = 1;
        actc[c] = keep;
      }
      ipc_mergeActiveSet(d, &aset, &naset, cand, ncand, actc, d->flexvert_lambda,
                         d->flexvert_conage, pt2vg, npt);
      ipc_ensureInterpVerts(m, inp, aset, naset, pt2flex, pt2vg, mass);
      ipc_initPairParams(m, aset, naset, mass, rad, ghat, pt2flex, flist1d);
      if (has1d) {
        for (int c=0; c < ncand; c++) {
          if (!(actc[c] & 4)) continue;
          if (actc[c] & 2) {  // already verified g(x) <= act_lim above
            new_1d_viol = 1;
            break;
          }
          if (!ipc_pairHas1d(m, pt2flex, flist, &cand[c])) continue;
          mjtNum nn[3], cw[4];
          int idv[4], ni;
          mjtNum act_lim = ipc_pairStandoff1d(m, pt2flex, flist, &cand[c], rad);
          if (mjc_pairGap(&cand[c], m, d, x, gv, ge, rad, nn, idv, cw, &ni, act_lim) <= act_lim) {
            new_1d_viol = 1;
            break;
          }
        }
      }
      if (new_1d_viol) {
        if (++hold_1d > IPC_HOLD_MAX) {
          new_1d_viol = 0;  // cap consecutive holds so they cannot cause a false CCD stall
          hold_1d = 0;
          hold_1d_cap = 1;
        }
      } else {
        hold_1d = 0;
      }
      mj_freeStack(d);
    }
    // reclaim this iteration's candidates and the old set (both dead now): move the merged set
    // down to the set's home offset and release everything above it
    aset_bytes = naset * sizeof(ipcCon);
#ifdef mjUSEASAN
    if (aset_bytes) {
      ASAN_UNPOISON_MEMORY_REGION((char*)d->arena + aset_off, aset_bytes);
    }
#endif
    if (naset) {
      memmove((char*)d->arena + aset_off, aset, aset_bytes);
    }
    aset = (ipcCon*)((char*)d->arena + aset_off);
    d->parena = aset_off + aset_bytes;
#ifdef mjUSEASAN
    ASAN_POISON_MEMORY_REGION((char*)d->arena + d->parena, d->narena - d->pstack - d->parena);
#endif
    ipc_tm = ipc_tickCol(d, ipc_tm, mjTIMER_COL_NARROW);
    // advance the committed tangent by the CCD fraction on the flex dofs and on a tree carrying
    // pinned points; the other trees take their iterate, as their contacts are native rows with
    // no CCD. When a newly added 1D pair is violated at x, hold xfree outside the standoff so the
    // next outer iteration solves against it without committing unopposed overlap.
    if (!new_1d_viol) {
      int full_advance = 1;
      for (int i=0; i < m->nv; i++) {
        if (!own[i]) continue;
        if (!isflexdof[i] && !apinned[m->dof_treeid[i]]) {
          wfree[i] = w[i];
        } else if (ac > IPC_ALPHA_LB) {
          if (ac >= 1) {
            wfree[i] = w[i];
          } else {
            wfree[i] += ac * (w[i] - wfree[i]);
            full_advance = 0;
          }
        } else {
          full_advance = 0;
        }
      }
      beta = beta + (1 - beta) * ac;
      int step_done = has_active_adh
                          ? (newton_converged_out || outer + 1 >= IPC_ADH_OUTER_CAP)
                          : (last_ls_alpha >= 1 - (mjtNum)1e-9 || newton_converged_out);
      if (beta >= 1 - (mjtNum)1e-6 && step_done) {
        break;  // step complete: xfree is not read again
      }
      if (full_advance) {
        for (int i=0; i < 3 * nstate; i++) xfree[i] = x[i];
      } else {
        ipc_points(m, d, wfree, xold, h, npt, dofadr, pbody, pjnv, pjadr, pjdof, pjac, npa, inp,
                   xfree);
      }
    }
    // terminate once the advance is complete and the full step was accepted or both blocks
    // converged. A partial advance commits only part of the motion while time still advances by h,
    // which reads as slow motion; partial advances are fine within the loop, and a frozen CCD
    // leaves through the stall path below
    if (new_1d_viol) {
      // holding xfree to re-solve against newly admitted 1D pairs is not a CCD stall
    } else if (ac > IPC_ALPHA_LB) {
      stall = 0;
    } else if (++stall >= IPC_STALL_MAX) {
      stalled = 1;
      break;
    }  // CCD froze: warn below
    ipc_tm = ipc_tick(d, ipc_tm, mjTIMER_ADVANCE);
  }
  if (bad_dof >= 0) {
    ipc_restoreFriction(d, efm_c_saved, qacc_smooth_saved, m->nv);
    // skip commit so post-IPC mj_checkAcc sees the real bad qacc at pre-step qpos/qvel/time
    mju_zero(d->flexvert_lambda, m->nflexvert);
    mj_freeStack(d);
    (void)ipc_tick(d, ipc_tm, mjTIMER_ADVANCE);
    d->timer[mjTIMER_ADVANCE].number++;
    d->timer[mjTIMER_CONSTRAINT].number = con_num;
    return;
  }
  // the accepted tangent's endpoint q_n (+) h*wfree over every owned dof, slides and joints alike,
  // its velocity wfree, and the effective acceleration (v_new - v_old)/h matching ipc_tangentQacc;
  // a dof the step does not own keeps its velocity and qacc_smooth
  mjtNum* qend = mjSTACKALLOC(d, (m->nq > 0 ? m->nq : 1), mjtNum);
  mjtNum* vend = mjSTACKALLOC(d, m->nv, mjtNum);
  mjtNum* aeff = mjSTACKALLOC(d, m->nv, mjtNum);
  mju_copy(qend, d->qpos, m->nq);
  mju_copy(vend, d->qvel, m->nv);
  mju_copy(aeff, d->qacc_smooth, m->nv);
  for (int i=0; i < m->nv; i++)
    if (own[i]) {
      vend[i] = wfree[i];
      aeff[i] = (wfree[i] - d->qvel[i]) / h;
    } else {
      wfree[i] = 0;  // no displacement on a dof the step does not own
    }
  mj_integratePos(m, qend, wfree, h);
  // the constraint force behind it: the native rows evaluated at the effective acceleration and
  // the contact rows of the last solve (the committed step is that solve's proposal whenever the
  // line search and the CCD accepted it in full, which is every complete step)
  if (d->nefc) {
    mjtNum* jar = mjSTACKALLOC(d, d->nefc, mjtNum);
    mj_mulJacVec(m, d, jar, aeff);
    mju_subFrom(jar, d->efc_aref, d->nefc);
    mj_constraintUpdate(m, d, jar, NULL);
  } else {
    mju_zero(d->qfrc_constraint, m->nv);
  }
  mju_addTo(d->qfrc_constraint, qfrc_rows, m->nv);
  // include the delivered tangential friction force -c*row'(row.vend) in qfrc_constraint and
  // restore the pre-step smooth fields and empty contact metric class before sensor evaluation
  for (int adr=0; adr < d->nefmcon; ) {
    int nnz = d->efm_con_ind[adr];
    mjtNum cf = d->efm_con_val[adr] / h;
    const int* colind = d->efm_con_ind + adr + 2;
    const mjtNum* val = d->efm_con_val + adr + 2;
    mjtNum vt = 0;
    for (int a=0; a < nnz; a++)
      vt += val[a] * vend[colind[a]];
    for (int a=0; a < nnz; a++)
      d->qfrc_constraint[colind[a]] -= cf * vt * val[a];
    adr += 2 + nnz;
  }
  ipc_restoreFriction(d, efm_c_saved, qacc_smooth_saved, m->nv);
  // the acceleration-stage sensors: with an IPC-owned flex in the model, the forward pass skipped
  // the constraint stage (engine_forward.c) and computed them at the free-flight acceleration.
  // Recompute them at the pre-step state from the step's acceleration and constraint force, so a
  // step leaves them as the discrete integrator's forward pass would; a user or plugin sensor at
  // this stage is evaluated twice per step
  if (nfd) {
    mju_copy(d->qacc, aeff, m->nv);
    d->flg_rnepost = 0;  // cacc, if computed, was computed at the free-flight acceleration
    mj_sensorAcc(m, d);
  }
  // the shared commit: the acceleration, history and activations at the pre-step state, the
  // endpoint, time and plugins. The warm start stays as the rounds left it: every inner solve is
  // a different subproblem, so the step's acceleration is no guess for the next one
  mj_commit(m, d, d->act_dot, qend, vend, aeff);
  mj_freeStack(d);
  // an incomplete advance commits only part of the motion while time advances by h, which reads
  // as slow motion rather than as a failure: say so on either exit, the symptom is otherwise
  // silent
  if (beta < 1 - (mjtNum)1e-6) {
    if (stalled) {
      mju_warning("IPC: CCD stalled after %d iterations without a feasible advance; the step is "
                  "incomplete (advanced %.3f of the motion). Time = %.4f",
                  IPC_STALL_MAX, beta, d->time);
    } else {
      mju_warning("IPC: outer iteration limit reached; the step is incomplete (advanced %.3f of "
                  "the motion). Time = %.4f", beta, d->time);
    }
  }
  if (hold_1d_cap) {
    mju_warning("IPC: 1D standoff hold cap (%d) reached; step advanced with residual 1D overlap. "
                "Time = %.4f", IPC_HOLD_MAX, d->time);
  }
  (void)ipc_tick(d, ipc_tm, mjTIMER_ADVANCE);
  d->timer[mjTIMER_ADVANCE].number++;
  d->timer[mjTIMER_CONSTRAINT].number = con_num;
}
