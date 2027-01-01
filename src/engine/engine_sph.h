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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_SPH_H_
#define MUJOCO_SRC_ENGINE_ENGINE_SPH_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif

// ratio of 3D cubic-spline SPH support radius h to dim="0" flex particle radius (h = 4 * radius)
#define mjSPH_SUPPORT_RATIO 4

// dimensionless unilateral soft-penalty stiffness gamma = d / (1 - d) for SPH pressure
// (equivalent to MuJoCo constraint impedance d = gamma / (1 + gamma), weight D_i = gamma / A_i)
#define mjSPH_PRESSURE_GAMMA ((mjtNum)10.0)

// read-only per-flex CSR SPH pressure rows (stack-allocated by mj_sphPrepare, shared across islands)
// uses signed Jacobian J_i = -G_i so each row has standard unilateral limit cost
// 0.5 * D_i * min(0, J_i * a - aref_i)^2 with D_i = 0 for degenerate rows
typedef struct {
  int f;               // flex index
  int island;          // island index when islands active, -1 otherwise
  int nvert;           // number of vertices in flex f
  const mjtNum* xpos;  // flex vertex positions (3*nvert)
  mjtNum* mass;        // particle masses (nvert)
  int* nbr_adr;        // CSR neighbor row addresses (nvert + 1)
  int* nbr_j;          // CSR neighbor vertex indices
  mjtNum* nbr_grad;    // CSR negated kernel gradients -grad_{x_i} W_ij (3*nnz)
  mjtNum* D;           // unilateral constraint weights gamma / A_i, 0 if degenerate (nvert)
  mjtNum* aref;        // reference acceleration (rho_i - rho0)/dt^2 - (J_i*v)/dt (nvert)
} mjSphGrid;

// collection of active SPH pressure grids for one solve (grouped by island when island_adr != NULL)
typedef struct {
  int ngrid;           // number of active pressure grids
  mjSphGrid* grids;    // contiguous grids (sorted by island when island_adr != NULL)
  int* island_adr;     // per-island start index in grids (nisland), or NULL if ungrouped
  int* island_num;     // per-island grid count (nisland), or NULL if ungrouped
} mjSphSet;

// build packed 0D SPH viscosity rank-1 metric rows (d->efm_visc_ind / efm_visc_val) on the arena
void mj_effBuildFlexVisc(const mjModel* m, mjData* d);

// accumulate meshless SPH viscosity forces for 0D particle flex f into d->qfrc_damper
// (applies symmetric Gershgorin explicit stability guard when clip != 0)
void mj_sphPassiveViscosity(const mjModel* m, mjData* d, int f, int clip);

// prepare read-only SPH pressure grids on d's stack for all awake pressure flexes;
// groups grids by island when d->nisland > 0 and all grids belong to valid islands; returns ngrid > 0
int mj_sphPrepare(const mjModel* m, mjData* d, mjSphSet* sph);

// compute res[nvert] = J_p * qvec (island < 0 uses global DOF coordinates; x3_scratch has 3*nvert)
void mj_sphMulJ(const mjModel* m, const mjData* d, const mjSphGrid* gr, int island,
                mjtNum* res, const mjtNum* qvec, mjtNum* x3_scratch);

// accumulate res += J_p^T * force (island < 0 uses global DOF coordinates; x3_scratch has 3*nvert)
void mj_sphMulJTAdd(const mjModel* m, const mjData* d, const mjSphGrid* gr, int island,
                    mjtNum* res, const mjtNum* force, mjtNum* x3_scratch);

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_SPH_H_
