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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_METRIC_H_
#define MUJOCO_SRC_ENGINE_ENGINE_METRIC_H_

#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif

// A published contact row in mjData.efm_con_ind / efm_con_val is a two-slot header and the entries:
//
//   ind = [nnz, conid, colind...]      val = [scale, force, val...]
//
// scale is the curvature the metric applies, force the pair's force along the row. For a normal
// row conid >= 0 is its index in d->contact; a pair with friction under load is followed by its
// two tangent rows with conid = ~i (< 0), whose velocity-dependent damping scale h*c and force
// -c*(row.qvel) are refreshed at the velocity stage by mj_effContactPassive (and skipped by the
// positional shift in mj_effShift).
void mj_effContactPassive(const mjModel* m, mjData* d);

// actuation-stage refresh of the metric: actuator gains, their shift, the backbone (factored
// if flg_factor)
void mj_effActuation(const mjModel* m, mjData* d, int flg_factor);

// one rank-1 term of the metric: term = scale * val' * val over the sparse row
typedef struct {
  const mjtNum* val;   // sparse row values
  const int* colind;   // sparse row column indices
  int nnz;             // row nonzeros
  mjtNum scale;        // rank-1 scale
} mjEffRank1;

// iteration cursor over the metric's rank-1 producers (internal layout)
typedef struct {
  int cls;             // producer class
  int i;               // index within class
  int k;               // sub-row within index (multi-output actuators, rod hinges)
  int colind[2];       // inline column indices for 2-dof coupling rows
  mjtNum val[2];       // inline values for 2-dof coupling rows
} mjEffRank1Iter;

// yield the next live rank-1 term of the metric; init the cursor to {0}, returns 0 when
// exhausted. Producers: tendons, actuator output rows, passive flex contacts, and 1D rod twist
// hinges; zero entries are skipped.
// A new metric class becomes a new case here, invisible to every consumer.
// flg_contact selects the passive-contact class, for callers that account for contact separately
int mj_effRank1Next(const mjModel* m, const mjData* d, mjEffRank1Iter* it,
                    mjEffRank1* e, int flg_contact);

// island-local metric product res += S*vec, vectors in island-local dof coordinates
MJAPI void mj_effMulAddIsland(const mjModel* m, mjData* d, mjtNum* res,
                              const mjtNum* vec, int island);

// implicit effective metric Mtilde = M + (h^2+h*d)*K: per-step arena object (see mjdata.h efm_*)
// build (or deactivate, active==0); the gate decision belongs to the caller
void mj_effBuild(const mjModel* m, mjData* d, int active, int flg_factor);

// refresh the metric's smooth-force shift c = h*K*qvel (values only, velocity stage)
MJAPI void mj_effShift(const mjModel* m, mjData* d);

// res += B*vec (the stiffness part of the metric; caller supplies the M part).
// flg_contact selects the passive-contact class, for callers that account for contact
// energy separately
MJAPI void mj_effMulAdd(const mjModel* m, mjData* d, mjtNum* res, const mjtNum* vec,
                        int flg_contact);

// solve (M + B) x = b: directly by Cholesky under solver=Newton (3x3-block effChol when covered,
// else general sparse or dense Cholesky), or by PCG preconditioned with mj_effPrec to
// opt.tolerance on the relative residual; x = M^-1 b when the metric is inactive. Warns
// (mjWARN_INERTIA) if the PCG iteration cap is reached before convergence, in which case x is
// returned under-converged.
MJAPI void mj_effSolve(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b);

// stack bytes mj_effLower takes on an island of size nv with (nr1, nR) from mj_effLowerCap:
// nr1 counts multi-dof (nnz >= 2) rank-1 rows; when nr1 == 0, nR counts single-dof diagonal rows
size_t mj_effLowerScratch(int nv, int nr1, int nR);

// upper bound on nonzeros in lower-triangular CSR of S (or M + S if flg_addM); writes multi-dof
// rank-1 row count, nonzero count (or single-dof count when nr1 == 0), and whether aggregated
// contact CSR is used into *nr1_out, *nR_out, and *flg_conK_out
MJAPI int mj_effLowerCap(const mjModel* m, mjData* d, int island, int flg_addM,
                         int* nr1_out, int* nR_out, int* flg_conK_out);

// build lower-triangular + diagonal CSR of discrete metric S (or M + S if flg_addM), returning nnz;
// nr1, nR, and flg_conK must come from the matching mj_effLowerCap call
MJAPI int mj_effLower(const mjModel* m, mjData* d, int island, int flg_addM,
                      int nr1, int nR, int flg_conK,
                      int* S_rownnz, int* S_rowadr, int* S_colind, mjtNum* S_val);

// apply the metric preconditioner: x ~= (M + B)^-1 b, a cheap fixed linear operator, NOT a solve.
// Exact only when the metric is inactive (x = M^-1 b); otherwise approximate by construction.
MJAPI void mj_effPrec(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b);

// island-local metric preconditioner x ~= (M + B)_island^-1 b, vectors in
// island-local dof coordinates; L: folded preconditioner buffer (mj_effPrecFold) or
// NULL; qLD/qLDiagInv/M_* are the island's gathered backbone factor
MJAPI void mj_effPrecIsland(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b,
                            int island, const mjtNum* L, const mjtNum* qLD,
                            const mjtNum* qLDiagInv,
                            const int* M_rownnz, const int* M_rowadr,
                            const int* M_colind);

// the model's vertex ordering of the sparse factor, into efmC_perm (from mj_setConst)
MJAPI void mj_effCholSetConst(mjModel* m, mjData* d);

// stack bytes mj_effMulAdd takes, at most (the matrix-free flex operators)
MJAPI size_t mj_effMulAddScratch(const mjModel* m, const mjData* d);

// stack bytes mj_effPrec and mj_effPrecIsland take, at most
size_t mj_effPrecScratch(const mjModel* m, const mjData* d);

// length of the folded CG preconditioner buffer (per-dof diagonal for covered flex triples and
// 1D DER rod twist chains, plus packed Cholesky blocks for uncovered awake trees), 0 if none
MJAPI int mj_effFoldDiagSize(const mjModel* m, const mjData* d, int island);

// fold passive-contact and efc row curvature (D > 0, active or not) into a solver-owned buffer L
// of length nL (up to mj_effFoldDiagSize; if trimmed to nv+1, tree blocks are omitted): inverted
// per-dof diagonal on covered flex triples, additive diagonal on 1D DER rod twist chains, and
// factored dense blocks M_t + S_t + J_t'*D*J_t on touched uncovered awake trees; returns 1 when
// folded, 0 if none
MJAPI int mj_effPrecFold(const mjModel* m, mjData* d, mjtNum* L, int nL, int island, int nefc,
                         const mjtNum* efc_D, int is_sparse, const mjtNum* J,
                         const int* J_rownnz, const int* J_rowadr, const int* J_colind);

// mj_effPrec with the folded preconditioner buffer L (mj_effPrecFold)
MJAPI void mj_effPrecBlocks(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* b,
                            const mjtNum* L);

// a constraint solve with this solver runs monolithically: CG when the step qualifies for or
// holds the sparse flex factor, and sleep is off
int mj_effCGMonolithic(const mjModel* m, const mjData* d, int solver);

// return smooth-solve skip mode for constrained discrete primal solvers (Newton and CG):
//   0: compute full qacc_smooth and efc_b (normal warmstart)
//   1: skip all awake DOFs (every awake DOF in a constrained island, or monolithic solve)
//   2: skip constrained islands (island_nefc > 0) and solve remaining awake unconstrained
//      backbone-only DOFs via the already-factored qH/qLD backbone
int mj_effSkipQaccSmooth(const mjModel* m, const mjData* d);

// zero x on constrained islands (island_nefc > 0) and solve awake unconstrained DOFs via the
// pre-factored qH/qLD backbone (leaving sleeping DOFs untouched); requires mode 2 above
void mj_effSolveUnconstrained(const mjModel* m, mjData* d, mjtNum* x);

// pre-fill aggregated contact CSR single-threaded before parallel island solves read it
void mj_effEnsureConK(mjData* d);

// build aggregated contact CSR (d->efm_conK) for the current packed d->efm_con_ind/val rows,
// storing the buffer on the caller's stack frame (no retained arena growth)
MJAPI void mj_effConKReserveStack(const mjModel* m, mjData* d);


#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_METRIC_H_
