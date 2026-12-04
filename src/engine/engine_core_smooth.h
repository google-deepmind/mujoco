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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_CORE_SMOOTH_H_
#define MUJOCO_SRC_ENGINE_ENGINE_CORE_SMOOTH_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif
//-------------------------- position --------------------------------------------------------------

// forward kinematics part 1: bodies
void mj_kinematics1(const mjModel* m, mjData* d);

// forward kinematics part 2: body inertias, geoms and sites
void mj_kinematics2(const mjModel* m, mjData* d);

// forward kinematics
MJAPI void mj_kinematics(const mjModel* m, mjData* d);

// map inertias and motion dofs to global frame centered at CoM
MJAPI void mj_comPos(const mjModel* m, mjData* d);

// compute camera and light positions and orientations
MJAPI void mj_camlight(const mjModel* m, mjData* d);

// compute flex-related quantities
MJAPI void mj_flex(const mjModel* m, mjData* d);

// compute flex-related quantities, optionally skipping rigid flexes
void mj_flexSkip(const mjModel* m, mjData* d, int skiprigid);

// compute tendon lengths, velocities and moment arms
MJAPI void mj_tendon(const mjModel* m, mjData* d);

// predicted winding angle of the spool wrap at address adr in the wrap arrays
MJAPI mjtNum mj_spoolWind(const mjModel* m, const mjData* d, int adr);

// winding angle of the spool wrap at address adr, from the anchor to the reference point ref; 2D
// points in the frame of the cylinder
MJAPI mjtNum mj_spoolChainWind(const mjModel* m, const mjData* d, int adr, const mjtNum anchor[2],
                               const mjtNum ref[2]);

// arc angle of a spool wrap from the entry point to the exit point, given the winding angle to
// the reference point ref; 2D points in the frame of the cylinder
MJAPI mjtNum mj_spoolChainArc(mjtNum wind, const mjtNum anchor[2], const mjtNum entry[2],
                              const mjtNum exit[2], const mjtNum ref[2]);

// return dot product of tendon Jacobian time derivative with vector
MJAPI mjtNum mj_tendonDot(const mjModel* m, mjData* d, int id, const mjtNum* vec);

// compute actuator transmission lengths and moments
MJAPI void mj_transmission(const mjModel* m, mjData* d);


//-------------------------- inertia ---------------------------------------------------------------

// composite rigid body inertia algorithm
MJAPI void mj_crb(const mjModel* m, mjData* d);

// add tendon armature to M
MJAPI void mj_tendonArmature(const mjModel* m, mjData* d);

// make inertia matrix
MJAPI void mj_makeM(const mjModel* m, mjData* d);

// sparse L'*D*L factorization of inertia-like matrix (only dofs in index, if given);
// clamp non-positive pivots up to mjMINVAL, return first clamped dof index or -1 if none
MJAPI int mj_factorI(mjtNum* mat, mjtNum* diaginv, int nv,
                     const int* rownnz, const int* rowadr, const int* colind, const int* index);

// sparse L'*D*L factorization of the inertia matrix M, assumed spd
MJAPI void mj_factorM(const mjModel* m, mjData* d);

// in-place sparse backsubstitution (only dofs in index, if given):  x = inv(L'*D*L)*x
//  handle n vectors at once
MJAPI void mj_solveLD(mjtNum* x, const mjtNum* qLD, const mjtNum* qLDiagInv, int nv, int n,
                      const int* rownnz, const int* rowadr, const int* colind, const int* index);

// sparse backsubstitution:  x = inv(L'*D*L)*y, use factorization in d
MJAPI void mj_solveM(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* y, int n);

// half of sparse backsubstitution:  x = sqrt(inv(D))*inv(L')*y
MJAPI void mj_solveM2(const mjModel* m, mjData* d, mjtNum* x, const mjtNum* y,
                      const mjtNum* sqrtInvD, int n);

// implementation of mj_solveM2: backsubstitute against a caller-selected factor (qLD or qH)
void mj_solveM2_impl(mjtNum* x, const mjtNum* y, const mjtNum* sqrtInvD, const mjtNum* factor,
                     int nv, int n, const int* rownnz, const int* rowadr, const int* colind,
                     const int* diagnum);


//-------------------------- velocity --------------------------------------------------------------

// compute cvel, cdof_dot
MJAPI void mj_comVel(const mjModel* m, mjData* d);

// subtree linear velocity and angular momentum
MJAPI void mj_subtreeVel(const mjModel* m, mjData* d);


//-------------------------- RNE -------------------------------------------------------------------

// RNE: compute M(qpos)*qacc + C(qpos,qvel); flg_acc=0 removes inertial term
MJAPI void mj_rne(const mjModel* m, mjData* d, int flg_acc, mjtNum* result);

// RNE with complete data: compute cacc, cfrc_ext, cfrc_int
MJAPI void mj_rnePostConstraint(const mjModel* m, mjData* d);


//-------------------------- tendon bias -----------------------------------------------------------

// add bias force due to tendon armature
MJAPI void mj_tendonBias(const mjModel* m, mjData* d, mjtNum* qfrc);

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_CORE_SMOOTH_H_
