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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_CORE_CONSTRAINT_H_
#define MUJOCO_SRC_ENGINE_ENGINE_CORE_CONSTRAINT_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif


//-------------------------- Jacobian-related ------------------------------------------------------

// subtract Jdot*v correction from result vector
MJAPI void mj_Jdotv(const mjModel* m, mjData* d, mjtNum* result);


//-------------------------- utility functions -----------------------------------------------------

// assign/override solver reference parameters
void mj_assignRef(const mjModel* m, mjtNum* target, const mjtNum* source);

// assign/override solver impedance parameters
void mj_assignImp(const mjModel* m, mjtNum* target, const mjtNum* source);

// assign/clamp contact friction parameters
void mj_assignFriction(const mjModel* m, mjtNum* target, const mjtNum* source);

// assign/override geom margin
mjtNum mj_assignMargin(const mjModel* m, mjtNum source);

// mix 3D contact friction according to fricmix rule
void mj_mixFriction(mjtNum fri[3], const mjtNum friction1[3], const mjtNum friction2[3],
                    int fricmix);

// mix contact solver reference parameters according to solmix rule
void mj_mixSolRef(mjtNum solref[mjNREF], const mjtNum solref1[mjNREF],
                  const mjtNum solref2[mjNREF], int solmix);

// mix contact solver impedance parameters according to solmix rule
void mj_mixSolImp(mjtNum solimp[mjNIMP], const mjtNum solimp1[mjNIMP],
                  const mjtNum solimp2[mjNIMP], int solmix);

// compute contact condim, solref, solimp, friction, adhesion
MJAPI void mj_contactParam(const mjModel* m, int* condim, mjtNum* solref,
                           mjtNum* solimp, mjtNum* friction, mjtNum* adhesion,
                           int g1, int g2, int f1, int f2);

// add contact to d->contact list; return 0 if success; 1 if buffer full
MJAPI int mj_addContact(const mjModel* m, mjData* d, const mjContact* con);


//-------------------------- constraint instantiation ----------------------------------------------

// compute Jacobian for contact, return number of DOFs affected
//
// Arguments:
//   m:       model structure (mjModel)
//   d:       data structure (mjData)
//   con:     contact information
//   dim:     contact dimension (1 to 6)
//   jacdifp: translational Jacobian difference [3 * (NV or nv)]
//   jacdifr: rotational Jacobian difference    [3 * (NV or nv)], nullable, unused if dim <= 3
//   jac1p:   translational Jacobian for body 1 [3 * (NV or nv)], nullable
//   jac2p:   translational Jacobian for body 2 [3 * (NV or nv)], nullable
//   jac1r:   rotational Jacobian for body 1    [3 * (NV or nv)], nullable, unused if dim <= 3
//   jac2r:   rotational Jacobian for body 2    [3 * (NV or nv)], nullable, unused if dim <= 3
//   chain:   list of DOF indices affecting contact [NV], unused if dense
//
// Returns:
//   number of DOFs affected (NV for sparse, nv for dense), 0 if contact affects no DOFs
MJAPI int mj_contactJacobian(const mjModel* m, mjData* d, const mjContact* con, int dim,
                             mjtNum* jacdifp, mjtNum* jacdifr,
                             mjtNum* jac1p, mjtNum* jac2p,
                             mjtNum* jac1r, mjtNum* jac2r, int* chain);

// compute contact Jacobian (or count NV only when jacdifp == NULL) from precomputed bodies/weights
// (negative weights for side 0, positive for side 1)
int mj_contactJacobianBodies(const mjModel* m, mjData* d, const mjContact* con, int dim,
                             int nb, const int* bid, const mjtNum* bweight,
                             mjtNum* jacdifp, mjtNum* jacdifr, int* chain);


//---------------------------- top-level API for constraint construction ---------------------------

// main driver: precount, allocate, instantiate constraints, compute diagApprox and,
// if non-metric, impedance
MJAPI void mj_makeConstraint(const mjModel* m, mjData* d);

// compute efc_AR
MJAPI void mj_projectConstraint(const mjModel* m, mjData* d);

// compute efc_vel
void mj_velocityConstraint(const mjModel* m, mjData* d);

// compute efc_vel, efc_aref
MJAPI void mj_referenceConstraint(const mjModel* m, mjData* d);

// compute efc_diagA (approximate or exact), efc_R, efc_D, efc_KBIP in the solve metric
void mj_regularizeConstraint(const mjModel* m, mjData* d, int flg_AR, int flg_diag);

// Solve the capstan-friction block subproblem for one tendon with M bends and diagonal metric R:
//
//   f* = argmin_{f in P(Tref)} ( 1/2 f^T diag(R) f + f^T x )
//
// where P(Tref) is the Euler-Eytelwein tension-ratio polytope:
//
//   P(Tref) = { f in R^M : f_m = T_{m+1} - T_m,
//                          exp(-beta_m) T_m <= T_{m+1} <= exp(beta_m) T_m  (m = 0..M-1),
//                          sum_{g=0}^M w_g T_g = Tref,  T_g >= 0 }
//
// with group weights w_0 = 1 - weight[0], w_g = weight[g-1] - weight[g] (0 < g < M),
// and w_M = weight[M-1] from monotone tail weights 1 >= weight[0] >= ... >= weight[M-1] >= 0.
//
// The primal block cost s(x) = max_{f in P(Tref)} (-f^T x - 1/2 f^T diag(R) f) is convex and
// C^{1,1} with gradient -f* and generalized Hessian H = F^T F = -df*/dx on the active face, where
// F (rank x M, row-major) is written to Hfac. Each active face is solved in O(M) by dynamic
// programming along the chain of tensions.
//
// Outputs (each optional; pass NULL if not needed):
//   force[M]     : optimal friction force f*
//   cost         : primal cost s(x)
//   Hfac[rank*M] : factor F (at most M x M) with H = F^T F
// Returns the rank r in [0, M] of H (0 if M is out of range or Tref <= 0).
MJAPI int mj_capstanSolveBlock(mjtNum* force, mjtNum* cost, mjtNum* Hfac,
                               int M, const mjtNum* beta, const mjtNum* weight, mjtNum Tref,
                               const mjtNum* x, const mjtNum* R);

// strict-primal projection for iterative dual solvers (no primal deadband skipping of
// barely-violated ratio bounds, preventing hysteresis 2-cycles across PGS sweeps);
// if tension != NULL, writes the M+1 segment tensions T[0..M] directly (no sum cancellation);
// returns face rank in [0, M] on success (0 when Tref <= 0), or -1 if the projection did not
// settle or M is out of range (force/tension still hold the fallback iterate or zero)
MJAPI int mj_capstanProjectStrict(mjtNum* force, mjtNum* tension, int M, const mjtNum* beta,
                                  const mjtNum* weight, mjtNum Tref, const mjtNum* x,
                                  const mjtNum* R);

// solve the capstan-friction block QP, compute H*dir and write the packed active set (-1 if
// unsettled or directional solve failed), for exact same-face detection in primal line search
int mj_capstanSolveBlockDir(mjtNum* force, mjtNum* Hdir, int* sig_out,
                            int M, const mjtNum* beta, const mjtNum* weight, mjtNum Tref,
                            const mjtNum* x, const mjtNum* R, const mjtNum* dir);

// number of consecutive capstan rows of the tendon of capstan row i, among rows i..end-1
int mj_capstanBlockLen(const int* type, const int* id, const int* cap_tendonid, int i, int end);

// gather bend coefficients and tail weights of the M capstan rows with ids id[0..M-1]
void mj_capstanGather(mjtNum* beta, mjtNum* weight, const int* id, const mjtNum* cap_beta,
                      const mjtNum* cap_weight, int M);

// reference tension for capstan bend id
static inline mjtNum mj_capstanTref(const int* cap_tendonid, const mjtNum* ten_tref,
                                    int capid) {
  return ten_tref[cap_tendonid[capid]];
}

// compute efc_state, efc_force; contact may be NULL if no elliptic contact constraints exist
//  optional: cost(qacc) = s_hat(jar)
MJAPI void mj_constraintUpdate_impl(int ne, int nf, int nefc,
                                    const mjtNum* D, const mjtNum* R, const mjtNum* floss,
                                    const mjtNum* jar, const int* type, const int* id,
                                    const mjContact* contact, int* state, mjtNum* force,
                                    mjtNum cost[1]);

// compute efc_state, efc_force when trailing capstan friction rows may be present
void mj_constraintUpdateCapstan(int ne, int nf, int nefc,
                                const mjtNum* D, const mjtNum* R, const mjtNum* floss,
                                const mjtNum* jar, const int* type, const int* id,
                                const mjContact* contact, const int* cap_tendonid,
                                const mjtNum* cap_beta, const mjtNum* cap_weight,
                                const mjtNum* ten_tref, int* state, mjtNum* force,
                                mjtNum cost[1]);

// compute efc_state, efc_force, qfrc_constraint
// optional: cost(qacc) = s_hat(jar) where jar = Jac*qacc-aref
MJAPI void mj_constraintUpdate(const mjModel* m, mjData* d, const mjtNum* jar, mjtNum cost[1]);

// sum actuator-efficiency friction bound increment and midpoint shift for one friction row
void mj_efficiencyRow(const mjModel* m, const mjData* d, int efc_type, int efc_id,
                      mjtNum* floss_add, mjtNum* shift);

// overwrite scalar friction-row efc_frictionloss with base + load-dependent loss; optionally fill
// shift[0..d->nf-1] and return 1 if any shift is nonzero
int mj_efficiencyRefresh(const mjModel* m, mjData* d, mjtNum* shift);

// add scale * J_f' * shift to res (length nv) for scalar friction rows
void mj_efficiencyAddJacT(const mjModel* m, const mjData* d, mjtNum* res,
                          const mjtNum* shift, mjtNum scale);


#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_CORE_CONSTRAINT_H_
