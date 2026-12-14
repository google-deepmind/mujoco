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

#include "engine/engine_step.h"

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include "engine/engine_callback.h"
#include "engine/engine_core_util.h"
#include "engine/engine_forward.h"
#include "engine/engine_inverse.h"
#include "engine/engine_io.h"
#include "engine/engine_ipc.h"
#include "engine/engine_macro.h"
#include "engine/engine_sensor.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"


//--------------------------- check values ---------------------------------------------------------

// emit warning for a bad state value and auto-reset mjData unless disabled; return 1 if reset
static int warnAndReset(const mjModel* m, mjData* d, int warn, int idx) {
  mj_warning(d, warn, idx);
  if (!mjDISABLED(mjDSBL_AUTORESET)) {
    mj_resetData(m, d);
    d->warning[warn].number++;
    d->warning[warn].lastinfo = idx;
    return 1;
  }
  return 0;
}


// check positions, reset if bad
void mj_checkPos(const mjModel* m, mjData* d) {
  int nq = m->nq;
  const mjtNum* qpos = d->qpos;
  for (int i=0; i < nq; i++) {
    if (mju_isBad(qpos[i])) {
      warnAndReset(m, d, mjWARN_BADQPOS, i);
      return;
    }
  }
}


// check velocities, reset if bad
void mj_checkVel(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nv = sleep_filter ? d->nv_awake : m->nv;

  for (int j=0; j < nv; j++) {
    int i = sleep_filter ? d->dof_awake_ind[j] : j;

    if (mju_isBad(d->qvel[i])) {
      warnAndReset(m, d, mjWARN_BADQVEL, i);
      return;
    }
  }
}


// check accelerations, reset if bad; return 1 if bad and left unreset
static int checkAcc(const mjModel* m, mjData* d) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nv = sleep_filter ? d->nv_awake : m->nv;

  for (int j=0; j < nv; j++) {
    int i = sleep_filter ? d->dof_awake_ind[j] : j;

    if (mju_isBad(d->qacc[i])) {
      if (warnAndReset(m, d, mjWARN_BADQACC, i)) {
        mj_forward(m, d);
        return 0;
      }
      return 1;
    }
  }
  return 0;
}


// check accelerations, reset if bad; wrapper around checkAcc
void mj_checkAcc(const mjModel* m, mjData* d) {
  checkAcc(m, d);
}


// advance simulation using control callback
void mj_step(const mjModel* m, mjData* d) {
  TM_START;

  // common to all integrators
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  // under the ipc flag with a flex the constraint stage is skipped (ipcSkipConstraint): qacc_smooth
  // is the free-flight acceleration mj_ipc linearizes about, and mj_ipc runs the solves itself and
  // recomputes the acceleration-stage sensors from its result
  mj_forward(m, d);
  int badacc = checkAcc(m, d);

  // compare forward and inverse solutions if enabled
  if (mjENABLED(mjENBL_FWDINV)) {
    mj_compareFwdInv(m, d);
  }

  // use selected integrator
  switch ((mjtIntegrator) m->opt.integrator) {
  case mjINT_EULER:
    mj_Euler(m, d);
    break;

  case mjINT_RK4:
    mj_RungeKutta(m, d, 4);
    break;

  case mjINT_IMPLICIT:
  case mjINT_IMPLICITFAST:
    mj_implicit(m, d);
    break;

  case mjINT_DISCRETE:
    if (mjENABLED(mjENBL_IPC)) {
      mj_ipc(m, d);
      if (!badacc) {
        mj_checkAcc(m, d);
      }
    } else {
      mj_discrete(m, d);
    }
    break;

  default:
    mjERROR("invalid integrator");
  }

  TM_END(mjTIMER_STEP);
}


// advance simulation in two phases: before input is set by user
void mj_step1(const mjModel* m, mjData* d) {
  TM_START;
  mj_checkDiscrete(m);
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  mj_fwdPosition(m, d);
  mj_sensorPos(m, d);

  if (!d->flg_energypos) {
    if (mjENABLED(mjENBL_ENERGY)) {
      mj_energyPos(m, d);
    } else {
      d->energy[0] = d->energy[1] = 0;
    }
  }

  mj_fwdVelocity(m, d);
  mj_sensorVel(m, d);
  if (mjENABLED(mjENBL_ENERGY) && !d->flg_energyvel) {
    mj_energyVel(m, d);
  }

  if (mjcb_control && !mjDISABLED(mjDSBL_ACTUATION)) {
    mj_callControl(m, d);
  }
  TM_END(mjTIMER_STEP);
}


//   >>>>   user can modify ctrl and q/xfrc_applied between step1 and step2   <<<<


// advance simulation in two phases: after input is set by user
void mj_step2(const mjModel* m, mjData* d) {
  TM_START;
  mj_fwdActuation(m, d);
  int skip_smooth = mj_fwdMetricAcc(m, d, /*flg_diag=*/1);
  mj_fwdConstraintStage(m, d, skip_smooth);
  d->flg_rnepost = 0;  // clear flag for lazy evaluation
  mj_sensorAcc(m, d);
  int badacc = checkAcc(m, d);

  // compare forward and inverse solutions if enabled
  if (mjENABLED(mjENBL_FWDINV)) {
    mj_compareFwdInv(m, d);
  }

  // integrate with Euler, implicit or discrete; RK4 defaults to Euler
  if (m->opt.integrator == mjINT_DISCRETE) {
    if (mjENABLED(mjENBL_IPC)) {
      mj_ipc(m, d);
      if (!badacc) {
        mj_checkAcc(m, d);
      }
    } else {
      mj_discrete(m, d);
    }
  } else if (m->opt.integrator == mjINT_IMPLICIT || m->opt.integrator == mjINT_IMPLICITFAST) {
    mj_implicit(m, d);
  } else {
    mj_Euler(m, d);
  }

  d->timer[mjTIMER_STEP].number--;  // step was already counted in mj_step1
  TM_END(mjTIMER_STEP);
}


// return 1 if Euler damping matrix depends on qvel (nonlinear polynomial damping)
static int eulerDampDependsOnVel(const mjModel* m) {
  if (mjDISABLED(mjDSBL_EULERDAMP) || mjDISABLED(mjDSBL_DAMPER)) {
    return 0;
  }

  // check DOF damping polynomial
  for (int i=0; i < m->nv; i++) {
    if (!mju_isZero(m->dof_dampingpoly + mjNPOLY*i, mjNPOLY)) {
      return 1;
    }
  }

  // check joint actuator damping polynomial
  for (int i=0; i < m->nactuator; i++) {
    mjtTrn trntype = m->actuator_trntype[i];
    if (trntype == mjTRN_JOINT || trntype == mjTRN_JOINTINPARENT) {
      mjtNum gear = m->actuator_gear[6*m->actuator_outadr[i]];
      if (gear && !mju_isZero(m->actuator_dampingpoly + mjNPOLY*i, mjNPOLY)) {
        return 1;
      }
    }
  }

  return 0;
}


// advance simulation using control callback, skipstage is mjtStage
void mj_stepSkip(const mjModel* m, mjData* d, int skipstage, int skipsensor) {
  TM_START;

  // common to all integrators
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  mj_forwardSkip(m, d, skipstage, skipsensor);
  int badacc = checkAcc(m, d);

  // compare forward and inverse solutions if enabled
  if (mjENABLED(mjENBL_FWDINV)) {
    mj_compareFwdInv(m, d);
  }

  // use selected integrator
  switch ((mjtIntegrator) m->opt.integrator) {
  case mjINT_EULER: {
    int skipfactor = (skipstage > mjSTAGE_POS) ||
                     (skipstage == mjSTAGE_POS && !eulerDampDependsOnVel(m));
    mj_EulerSkip(m, d, skipfactor);
    break;
  }

  case mjINT_RK4:
    // ignore skipstage
    mj_RungeKutta(m, d, 4);
    break;

  case mjINT_IMPLICIT:
  case mjINT_IMPLICITFAST: {
    int skipfactor = (skipstage > mjSTAGE_VEL) ||
                     (skipstage == mjSTAGE_VEL &&
                      (mjDISABLED(mjDSBL_ACTUATION) || !m->nactuator));
    mj_implicitSkip(m, d, skipfactor);
    break;
  }

  case mjINT_DISCRETE:
    // the solve already performed the velocity update: no skip-dependent work
    if (mjENABLED(mjENBL_IPC)) {
      mj_ipc(m, d);
      if (!badacc) {
        mj_checkAcc(m, d);
      }
    } else {
      mj_discrete(m, d);
    }
    break;

  default:
    mjERROR("invalid integrator");
  }

  TM_END(mjTIMER_STEP);
}
