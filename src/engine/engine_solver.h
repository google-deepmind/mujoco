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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_SOLVER_H_
#define MUJOCO_SRC_ENGINE_ENGINE_SOLVER_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include "engine/engine_sph.h"

#ifdef __cplusplus
extern "C" {
#endif

//------------------------------ matrix-free SPH pressure solver -----------------------------------

// evaluate stateless unilateral pressure cost at qacc over grids[0..ngrid-1]
mjtNum mj_solPressureCost(const mjModel* m, mjData* d, const mjSphGrid* grids, int ngrid,
                          const mjtNum* qacc);

// accumulate stateless SPH pressure constraint forces (J_p^T f_p(d->qacc)) into d->qfrc_constraint
void mj_pressureInvConstraint(const mjModel* m, mjData* d);


//------------------------------ monolithic solvers ------------------------------------------------

// PGS solver
void mj_solPGS(const mjModel* m, mjData* d, int maxiter);

// No Slip solver (modified PGS)
void mj_solNoSlip(const mjModel* m, mjData* d, int maxiter);

// CG solver (flg_skip_smooth: qacc_smooth skipped; optional pressure grids[0..npressure-1])
void mj_solCG(const mjModel* m, mjData* d, int maxiter, int flg_skip_smooth,
              const mjSphGrid* pressure_grids, int npressure);

// Newton solver (flg_skip_smooth: qacc_smooth was skipped by the forward pipeline)
void mj_solNewton(const mjModel* m, mjData* d, int maxiter, int flg_skip_smooth);


//------------------------------ per-island solvers ------------------------------------------------

// PGS solver (one island, no dualFinish — caller handles it)
void mj_solPGS_island(const mjModel* m, mjData* d, int island, int maxiter);

// NoSlip solver (one island, no dualFinish — caller handles it)
void mj_solNoSlip_island(const mjModel* m, mjData* d, int island, int maxiter);

// CG solver (one island; optional pressure grids[0..npressure-1] belonging to this island)
void mj_solCG_island(const mjModel* m, mjData* d, int island, int maxiter, int flg_skip_smooth,
                     const mjSphGrid* pressure_grids, int npressure);

// Newton entry point (flg_skip_smooth: qacc_smooth was skipped by the forward pipeline)
void mj_solNewton_island(const mjModel* m, mjData* d, int island, int maxiter, int flg_skip_smooth);

// map efc_force to joint space (used after dual island dispatch)
void mj_dualFinish(const mjModel* m, mjData* d);

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_SOLVER_H_
