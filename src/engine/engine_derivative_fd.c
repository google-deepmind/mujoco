// Copyright 2022 DeepMind Technologies Limited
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

#include "engine/engine_derivative_fd.h"

#include <float.h>
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include "engine/engine_core_util.h"
#include "engine/engine_forward.h"
#include "engine/engine_inverse.h"
#include "engine/engine_memory.h"
#include "engine/engine_sensor.h"
#include "engine/engine_step.h"
#include "engine/engine_support.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"



//--------------------------- finite-differencing utility functions --------------------------------

// get state=[qpos; qvel; act] and optionally sensordata
static void getState(const mjModel* m, const mjData* d, mjtNum* state, mjtNum* sensordata) {
  mj_getState(m, d, state, mjSTATE_QPOS | mjSTATE_QVEL | mjSTATE_ACT);
  if (sensordata) {
    mju_copy(sensordata, d->sensordata, m->nsensordata);
  }
}


// restore state and optional IPC continuation arrays
static void restoreState(const mjModel* m, mjData* d, const mjtNum* fullstate,
                         unsigned int restore_spec, const mjtNum* ipc_lambda,
                         const int* ipc_conage, int nflexvert) {
  mj_setState(m, d, fullstate, restore_spec);
  if (nflexvert > 0) {
    mju_copy(d->flexvert_lambda, ipc_lambda, nflexvert);
    mju_copyInt(d->flexvert_conage, ipc_conage, nflexvert);
  }
}


// dx = (x2 - x1) / h
static void diff(mjtNum* restrict dx, const mjtNum* x1, const mjtNum* x2, mjtNum h, int n) {
  mjtNum inv_h = 1/h;
  for (int i=0; i < n; i++) {
    dx[i] = inv_h * (x2[i] - x1[i]);
  }
}


// finite-difference two state vectors ds = (s2 - s1) / h
static void stateDiff(const mjModel* m, mjtNum* ds, const mjtNum* s1, const mjtNum* s2, mjtNum h) {
  int nq = m->nq, nv = m->nv, na = m->na;

  if (nq == nv) {
    diff(ds, s1, s2, h, nq+nv+na);
  } else {
    mj_differentiatePos(m, ds, h, s1, s2);
    diff(ds+nv, s1+nq, s2+nq, h, nv+na);
  }
}


// finite-difference two vectors, forward, backward or centered
static void clampedDiff(mjtNum* dx, const mjtNum* x, const mjtNum* x_plus, const mjtNum* x_minus,
                        mjtNum h, int nx) {
  if (x_plus && !x_minus) {
    // forward differencing
    diff(dx, x, x_plus, h, nx);
  } else if (!x_plus && x_minus) {
    // backward differencing
    diff(dx, x_minus, x, h, nx);
  } else if (x_plus && x_minus) {
    // centered differencing
    diff(dx, x_minus, x_plus, 2*h, nx);
  } else {
    // differencing failed, write zeros
    mju_zero(dx, nx);
  }
}


// finite-difference two state vectors, forward, backward or centered
static void clampedStateDiff(const mjModel* m, mjtNum* ds, const mjtNum* s, const mjtNum* s_plus,
                             const mjtNum* s_minus, mjtNum h) {
  if (s_plus && !s_minus) {
    // forward differencing
    stateDiff(m, ds, s, s_plus, h);
  } else if (!s_plus && s_minus) {
    // backward differencing
    stateDiff(m, ds, s_minus, s, h);
  } else if (s_plus && s_minus) {
    // centered differencing
    stateDiff(m, ds, s_minus, s_plus, 2*h);
  } else {
    // differencing failed, write zeros
    mju_zero(ds, 2*m->nv + m->na);
  }
}


// check if two numbers are inside a given range
static int inRange(const mjtNum x1, const mjtNum x2, const mjtNum* range) {
  return x1 >= range[0] && x1 <= range[1] &&
         x2 >= range[0] && x2 <= range[1];
}


// compute effective active control ranges by intersecting ctrlrange with stateless SISO forcerange
static void effectiveCtrlRanges(const mjModel* m, const mjData* d, mjtNum eps,
                                mjtBool* limited, mjtNum* range) {
#ifdef mjUSESINGLE
  const mjtNum kMachEps = FLT_EPSILON;
#else
  const mjtNum kMachEps = DBL_EPSILON;
#endif

  int nu = m->nu;
  int clampctrl = !mjDISABLED(mjDSBL_CLAMPCTRL);
  for (int u=0; u < nu; u++) {
    if (clampctrl && m->actuator_ctrllimited[u]) {
      limited[u] = 1;
      range[2*u] = m->actuator_ctrlrange[2*u];
      range[2*u+1] = m->actuator_ctrlrange[2*u+1];
    } else {
      limited[u] = 0;
      range[2*u] = -mjMAXVAL;
      range[2*u+1] = mjMAXVAL;
    }
  }

  if (mjDISABLED(mjDSBL_ACTUATION)) {
    return;
  }

  for (int i=0; i < m->nactuator; i++) {
    // restrict to enabled, non-plugin, stateless SISO actuators with per-actuator force limits
    if (!m->actuator_forcelimited[i] || mj_actuatorDisabled(m, i) || m->actuator_plugin[i] >= 0 ||
        m->actuator_dyntype[i] != mjDYN_NONE || m->actuator_actnum[i] != 0 ||
        m->actuator_ctrlnum[i] != 1 || m->actuator_outnum[i] != 1) {
      continue;
    }

    // skip periodic wrap-eligible rotational transmissions (ball joints and refsite transmissions)
    mjtTrn trntype = (mjtTrn)m->actuator_trntype[i];
    if (trntype == mjTRN_SITE && m->actuator_trnid[2*i+1] >= 0) {
      continue;
    }
    if ((trntype == mjTRN_JOINT || trntype == mjTRN_JOINTINPARENT) &&
        m->jnt_type[m->actuator_trnid[2*i]] == mjJNT_BALL) {
      continue;
    }

    // skip tendons with a total actuator force limit: forces are scaled before the forcerange
    // clamp, so a saturated actuator can still change the other actuators on its tendon
    if (trntype == mjTRN_TENDON && m->tendon_actfrclimited[m->actuator_trnid[2*i]]) {
      continue;
    }

    int uadr = m->actuator_ctrladr[i];
    int oadr = m->actuator_outadr[i];
    mjtNum length = d->actuator_length[oadr];
    mjtNum velocity = d->actuator_velocity[oadr];
    const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
    const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*i;
    int gain_vel_dep = 0;
    int bias_vel_dep = 0;

    mjtNum gain;
    switch ((mjtGain)m->actuator_gaintype[i]) {
    case mjGAIN_FIXED:
      gain = gainprm[0];
      break;
    case mjGAIN_AFFINE:
      gain = gainprm[0] + gainprm[1]*length + gainprm[2]*velocity;
      gain_vel_dep = (gainprm[2] != 0);
      break;
    case mjGAIN_MUSCLE:
      gain = mju_muscleGain(length, velocity, m->actuator_lengthrange + 2*oadr,
                            m->actuator_acc0[oadr], gainprm);
      gain_vel_dep = 1;
      break;
    case mjGAIN_PID:
      if (m->actuator_ctrlspec[i] == mjINPUT_POS) {
        gain = -biasprm[1];
      } else if (m->actuator_ctrlspec[i] == mjINPUT_VEL) {
        gain = -biasprm[2];
      } else if (m->actuator_ctrlspec[i] == mjINPUT_FF) {
        gain = 1;
      } else {
        continue;
      }
      break;
    case mjGAIN_DCMOTOR:
      // raw-voltage motors only, skip magnetic saturation and gravity compensation voltage
      if (m->actuator_ctrlspec[i] == mjINPUT_VOLTAGE && m->actuator_dynprm[mjNDYN*i] <= 0 &&
          gainprm[8] <= 0 && mj_actuatorGravcomp(m, d, i) == 0) {
        gain = gainprm[1] / mj_dcmotorResistance(m, d, i);
      } else {
        continue;
      }
      break;
    default:
      continue;
    }

    mjtNum bias;
    switch ((mjtBias)m->actuator_biastype[i]) {
    case mjBIAS_NONE:
      bias = 0;
      break;
    case mjBIAS_AFFINE:
      bias = biasprm[0] + biasprm[1]*length + biasprm[2]*velocity;
      bias_vel_dep = (biasprm[2] != 0);
      break;
    case mjBIAS_MUSCLE:
      bias = mju_muscleBias(length, m->actuator_lengthrange + 2*oadr,
                            m->actuator_acc0[oadr], biasprm);
      break;
    case mjBIAS_DCMOTOR:
      if (m->actuator_dynprm[mjNDYN*i] <= 0) {
        bias = -gain * gainprm[1] * velocity;
        bias_vel_dep = (gainprm[1] != 0);
      } else {
        bias = 0;
      }
      break;
    default:
      continue;
    }

    // actuator-level gravity compensation is added before the forcerange clamp
    if (m->actuator_gaintype[i] != mjGAIN_DCMOTOR) {
      bias += mj_actuatorGravcomp(m, d, i);
    }

    if (mju_abs(gain) > mjMINVAL) {
      const mjtNum* frange = m->actuator_forcerange + 2*i;
      mjtNum u0 = (frange[0] - bias) / gain;
      mjtNum u1 = (frange[1] - bias) / gain;
      mjtNum ulo = mju_min(u0, u1);
      mjtNum uhi = mju_max(u0, u1);
      mjtNum fmax = mju_max(mju_abs(frange[0]), mju_abs(frange[1]));
      mjtNum tol = 8 * kMachEps * (1 + (fmax + mju_abs(bias)) / mju_abs(gain));

      // mjd_actuatorDerivSkip drops the derivatives of a saturated actuator, so the transition
      // jumps at ulo/uhi: velocity derivatives under the implicit integrators, position and
      // velocity derivatives under the discrete integrator; keep the active interval open
      // there, and closed where the transition is continuous
      int integrator = m->opt.integrator;
      int jump = integrator == mjINT_DISCRETE ||
                 ((integrator == mjINT_IMPLICIT || integrator == mjINT_IMPLICITFAST) &&
                  (gain_vel_dep || bias_vel_dep));
      mjtNum signed_slack = jump ? -tol : mju_min((mjtNum)0.25 * eps, tol);
      limited[uadr] = 1;
      range[2*uadr] = mju_max(range[2*uadr], ulo - signed_slack);
      range[2*uadr+1] = mju_min(range[2*uadr+1], uhi + signed_slack);
    }
  }
}


// compute qfrc_inverse, optionally subtracting qfrc_actuator
static void inverseSkip(const mjModel* m, mjData* d, mjtStage stage, int skipsensor,
                        int flg_actuation, mjtNum* force) {
  // mirror mj_inverseSkip position and velocity stages before actuation
  if (flg_actuation) {
    if (stage < mjSTAGE_POS) {
      mj_invPosition(m, d);
      if (!skipsensor) {
        mj_sensorPos(m, d);
      }
      if (mjENABLED(mjENBL_ENERGY) && !d->flg_energypos) {
        mj_energyPos(m, d);
      }
    }
    if (stage < mjSTAGE_VEL) {
      mj_invVelocity(m, d);
      if (!skipsensor) {
        mj_sensorVel(m, d);
      }
      if (mjENABLED(mjENBL_ENERGY) && !d->flg_energyvel) {
        mj_energyVel(m, d);
      }
    }
    mj_fwdActuation(m, d);
    mj_inverseSkip(m, d, mjSTAGE_VEL, skipsensor);
    mju_sub(force, d->qfrc_inverse, d->qfrc_actuator, m->nv);
  } else {
    mj_inverseSkip(m, d, stage, skipsensor);
    mju_copy(force, d->qfrc_inverse, m->nv);
  }
}


// scatter finite-differenced column into sparse qDeriv using per-row cursors
static void scatterDerivCol(const mjModel* m, mjData* d, const mjtNum* fd, int* cnt, int col) {
  int nv = m->nv;
  for (int j=0; j < nv; j++) {
    int adr = m->D_rowadr[j] + cnt[j];
    if (cnt[j] < m->D_rownnz[j] && m->D_colind[adr] == col) {
      d->qDeriv[adr] = fd[j];
      cnt[j]++;
    }
  }
}


//------------------------- derivatives of passive forces ------------------------------------------

// write forward fin-diff approximation of (d qfrc_passive / d qvel) into qDeriv
void mjd_passive_velFD(const mjModel* m, mjData* d, mjtNum eps) {
  int nv = m->nv;

  mj_markStack(d);
  mjtNum* qfrc_passive = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* fd = mjSTACKALLOC(d, nv, mjtNum);
  int* cnt = mjSTACKALLOC(d, nv, int);

  // clear row counters
  mju_zeroInt(cnt, nv);

  // save qfrc_passive, assume mj_fwdVelocity was called
  mju_copy(qfrc_passive, d->qfrc_passive, nv);

  // loop over dofs
  for (int i=0; i < nv; i++) {
    // save qvel[i]
    mjtNum saveqvel = d->qvel[i];

    // eval at qvel[i]+eps
    d->qvel[i] = saveqvel + eps;
    mj_fwdVelocity(m, d);

    // restore qvel[i]
    d->qvel[i] = saveqvel;

    // finite difference result in fd
    mju_sub(fd, d->qfrc_passive, qfrc_passive, nv);
    mju_scl(fd, fd, 1/eps, nv);

    // copy to i-th column of qDeriv
    scatterDerivCol(m, d, fd, cnt, i);
  }

  // restore
  mj_fwdVelocity(m, d);

  mj_freeStack(d);
}


//-------------------- derivatives of all smooth (unconstrained) forces ----------------------------

// centered finite difference approximation to mjd_smooth_vel
void mjd_smooth_velFD(const mjModel* m, mjData* d, mjtNum eps) {
  int nv = m->nv;

  mj_markStack(d);
  mjtNum* plus = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* minus = mjSTACKALLOC(d, nv, mjtNum);
  mjtNum* fd = mjSTACKALLOC(d, nv, mjtNum);
  int* cnt = mjSTACKALLOC(d, nv, int);

  // clear row counters
  mju_zeroInt(cnt, nv);

  // loop over dofs
  for (int i=0; i < nv; i++) {
    // save qvel[i]
    mjtNum saveqvel = d->qvel[i];

    // eval at qvel[i]+eps
    d->qvel[i] = saveqvel + eps;
    mj_fwdVelocity(m, d);
    mj_fwdActuation(m, d);
    mju_add(plus, d->qfrc_actuator, d->qfrc_passive, nv);
    mju_subFrom(plus, d->qfrc_bias, nv);

    // eval at qvel[i]-eps
    d->qvel[i] = saveqvel - eps;
    mj_fwdVelocity(m, d);
    mj_fwdActuation(m, d);
    mju_add(minus, d->qfrc_actuator, d->qfrc_passive, nv);
    mju_subFrom(minus, d->qfrc_bias, nv);

    // restore qvel[i]
    d->qvel[i] = saveqvel;

    // finite difference result in fd
    mju_sub(fd, plus, minus, nv);
    mju_scl(fd, fd, 0.5f/eps, nv);

    // copy to sparse qDeriv
    scatterDerivCol(m, d, fd, cnt, i);
  }

  // make sure final row counters equal rownnz
  for (int i=0; i < nv; i++) {
    if (cnt[i] != m->D_rownnz[i]) {
      mjERROR("error in constructing FD sparse derivative");
    }
  }

  // restore
  mj_fwdVelocity(m, d);
  mj_fwdActuation(m, d);

  mj_freeStack(d);
}


//------------------------- main entry points ------------------------------------------------------


// saved baseline state and scratch buffers shared across mjd_stepFD loops
typedef struct {
  unsigned int restore_spec;
  int skipsensor;
  int nflexvert;
  mjtNum eps;
  mjtBool flg_centered;
  const mjtNum* fullstate;
  const mjtNum* ipc_lambda;
  const int* ipc_conage;
  const mjtNum* next;
  const mjtNum* sensor;
  mjtNum* next_plus;
  mjtNum* next_minus;
  mjtNum* sensor_plus;
  mjtNum* sensor_minus;
} mjStepFDCtx;


// step, capture next state and optional sensors, and restore baseline state
static void stepAndCapture(const mjModel* m, mjData* d, const mjStepFDCtx* ctx,
                           int skipstage, mjtNum* out_state, mjtNum* out_sensor) {
  mj_stepSkip(m, d, skipstage, ctx->skipsensor);
  getState(m, d, out_state, out_sensor);
  restoreState(m, d, ctx->fullstate, ctx->restore_spec,
               ctx->ipc_lambda, ctx->ipc_conage, ctx->nflexvert);
}


// write row i of state and sensor finite-difference Jacobians
static void diffStepRow(const mjModel* m, const mjStepFDCtx* ctx, mjtNum* Dy, mjtNum* Ds,
                        int i, int has_plus, int has_minus) {
  if (Dy) {
    int ndx = 2*m->nv + m->na;
    clampedStateDiff(m, Dy + i*ndx, ctx->next, has_plus ? ctx->next_plus : NULL,
                     has_minus ? ctx->next_minus : NULL, ctx->eps);
  }
  if (Ds) {
    int ns = m->nsensordata;
    clampedDiff(Ds + i*ns, ctx->sensor, has_plus ? ctx->sensor_plus : NULL,
                has_minus ? ctx->sensor_minus : NULL, ctx->eps, ns);
  }
}


// finite-difference mjd_stepFD with respect to an unconstrained vector input (act or qvel)
static void stepFDVector(const mjModel* m, mjData* d, const mjStepFDCtx* ctx,
                         mjtNum* var, int n, int skipstage, mjtNum* Dy, mjtNum* Ds) {
  for (int i=0; i < n; i++) {
    var[i] += ctx->eps;
    stepAndCapture(m, d, ctx, skipstage, ctx->next_plus, ctx->sensor_plus);
    if (ctx->flg_centered) {
      var[i] -= ctx->eps;
      stepAndCapture(m, d, ctx, skipstage, ctx->next_minus, ctx->sensor_minus);
    }
    diffStepRow(m, ctx, Dy, Ds, i, 1, ctx->flg_centered);
  }
}


// finite differenced Jacobian of  (next_state, sensors) = mj_step(state, control)
//   all outputs are optional
//   output dimensions (transposed w.r.t Control Theory convention):
//     DyDq: (nv x 2*nv+na)
//     DyDv: (nv x 2*nv+na)
//     DyDa: (na x 2*nv+na)
//     DyDu: (nu x 2*nv+na)
//     DsDq: (nv x nsensordata)
//     DsDv: (nv x nsensordata)
//     DsDa: (na x nsensordata)
//     DsDu: (nu x nsensordata)
//   single-letter shortcuts:
//     inputs: q=qpos, v=qvel, a=act, u=ctrl
//     outputs: y=next_state (concatenated next qpos, qvel, act), s=sensordata
static void mjd_stepFD(const mjModel* m, mjData* d, mjtNum eps, mjtBool flg_centered,
                       mjtNum* DyDq, mjtNum* DyDv, mjtNum* DyDa, mjtNum* DyDu,
                       mjtNum* DsDq, mjtNum* DsDv, mjtNum* DsDa, mjtNum* DsDu) {
  if (m->nhistory) {
    mjERROR("delays are not supported");
  }

  int nq = m->nq, nv = m->nv, na = m->na, nu = m->nu, ns = m->nsensordata;
  mj_markStack(d);

  // state to restore after finite differencing
  unsigned int restore_spec = mjSTATE_FULLPHYSICS | mjSTATE_CTRL;
  restore_spec |= mjDISABLED(mjDSBL_WARMSTART) ? 0 : mjSTATE_WARMSTART;

  mjtNum* fullstate  = mjSTACKALLOC(d, mj_stateSize(m, restore_spec), mjtNum);
  mjtNum* next       = mjSTACKALLOC(d, nq+nv+na, mjtNum);  // next state
  mjtNum* next_plus  = mjSTACKALLOC(d, nq+nv+na, mjtNum);  // forward-nudged next state
  mjtNum* next_minus = mjSTACKALLOC(d, nq+nv+na, mjtNum);  // backward-nudged next state

  // sensors
  int skipsensor = !DsDq && !DsDv && !DsDa && !DsDu;
  mjtNum* sensor       = skipsensor ? NULL : mjSTACKALLOC(d, ns, mjtNum);  // sensor values
  mjtNum* sensor_plus  = skipsensor ? NULL : mjSTACKALLOC(d, ns, mjtNum);  // forward-nudged
  mjtNum* sensor_minus = skipsensor ? NULL : mjSTACKALLOC(d, ns, mjtNum);  // backward-nudged

  // controls
  mjtNum* ctrl = mjSTACKALLOC(d, nu, mjtNum);

  // IPC continuation state
  int nflexvert = mj_isIPC(m) ? m->nflexvert : 0;
  mjtNum* ipc_lambda = mjSTACKALLOC(d, nflexvert, mjtNum);
  int* ipc_conage    = mjSTACKALLOC(d, nflexvert, int);

  // save current inputs
  mj_getState(m, d, fullstate, restore_spec);
  if (nflexvert > 0) {
    mju_copy(ipc_lambda, d->flexvert_lambda, nflexvert);
    mju_copyInt(ipc_conage, d->flexvert_conage, nflexvert);
  }
  mju_copy(ctrl, d->ctrl, nu);

  mjStepFDCtx ctx = {
    .restore_spec = restore_spec,
    .skipsensor = skipsensor,
    .nflexvert = nflexvert,
    .eps = eps,
    .flg_centered = flg_centered,
    .fullstate = fullstate,
    .ipc_lambda = ipc_lambda,
    .ipc_conage = ipc_conage,
    .next = next,
    .sensor = sensor,
    .next_plus = next_plus,
    .next_minus = next_minus,
    .sensor_plus = sensor_plus,
    .sensor_minus = sensor_minus,
  };

  // step input, save output, and restore baseline
  stepAndCapture(m, d, &ctx, mjSTAGE_NONE, next, sensor);

  // finite-difference controls: skip=mjSTAGE_VEL, handle ctrl at range limits
  if (DyDu || DsDu) {
    mjtBool* ctrl_limited = mjSTACKALLOC(d, nu, mjtBool);
    mjtNum* ctrl_range = mjSTACKALLOC(d, 2*nu, mjtNum);
    effectiveCtrlRanges(m, d, eps, ctrl_limited, ctrl_range);

    for (int i=0; i < nu; i++) {
      int limited = ctrl_limited[i];
      // nudge forward, if possible given effective control range
      int nudge_fwd = !limited || inRange(ctrl[i], ctrl[i]+eps, ctrl_range+2*i);
      if (nudge_fwd) {
        d->ctrl[i] += eps;
        stepAndCapture(m, d, &ctx, mjSTAGE_VEL, next_plus, sensor_plus);
      }

      // nudge backward, if possible given effective control range
      int nudge_back = (flg_centered || !nudge_fwd) &&
                       (!limited || inRange(ctrl[i]-eps, ctrl[i], ctrl_range+2*i));
      if (nudge_back) {
        d->ctrl[i] -= eps;
        stepAndCapture(m, d, &ctx, mjSTAGE_VEL, next_minus, sensor_minus);
      }

      diffStepRow(m, &ctx, DyDu, DsDu, i, nudge_fwd, nudge_back);
    }
  }

  // finite-difference activations: skip=mjSTAGE_VEL
  if (DyDa || DsDa) {
    stepFDVector(m, d, &ctx, d->act, na, mjSTAGE_VEL, DyDa, DsDa);
  }

  // finite-difference velocities: skip=mjSTAGE_POS
  if (DyDv || DsDv) {
    stepFDVector(m, d, &ctx, d->qvel, nv, mjSTAGE_POS, DyDv, DsDv);
  }

  // finite-difference positions: skip=mjSTAGE_NONE
  if (DyDq || DsDq) {
    mjtNum* dpos  = mjSTACKALLOC(d, nv, mjtNum);  // allocate position perturbation
    for (int i=0; i < nv; i++) {
      // nudge forward
      mju_zero(dpos, nv);
      dpos[i] = 1;
      mj_integratePos(m, d->qpos, dpos, eps);
      stepAndCapture(m, d, &ctx, mjSTAGE_NONE, next_plus, sensor_plus);

      // nudge backward
      if (flg_centered) {
        // dpos still holds the unit vector for dof i
        mj_integratePos(m, d->qpos, dpos, -eps);
        stepAndCapture(m, d, &ctx, mjSTAGE_NONE, next_minus, sensor_minus);
      }

      diffStepRow(m, &ctx, DyDq, DsDq, i, 1, flg_centered);
    }
  }

  mj_freeStack(d);
}


// finite differenced transition matrices (control theory notation)
//   d(x_next) = A*dx + B*du
//   d(sensor) = C*dx + D*du
//   required output matrix dimensions:
//      A: (2*nv+na x 2*nv+na)
//      B: (2*nv+na x nu)
//      C: (nsensordata x 2*nv+na)
//      D: (nsensordata x nu)
void mjd_transitionFD(const mjModel* m, mjData* d, mjtNum eps, mjtBool flg_centered,
                      mjtNum* A, mjtNum* B, mjtNum* C, mjtNum* D) {
  if (m->opt.integrator == mjINT_RK4) {
    mjERROR("RK4 integrator is not supported");
  }
  if (m->nhistory) {
    mjERROR("delays are not supported");
  }
  if (mjENABLED(mjENBL_SLEEP)) {
    mjERROR("sleeping is not supported");
  }

  int nv = m->nv, na = m->na, nu = m->nu, ns = m->nsensordata;
  int ndx = 2*nv+na;  // row length of state Jacobians

  // stepFD() offset pointers, initialized to NULL
  mjtNum *DyDq, *DyDv, *DyDa, *DsDq, *DsDv, *DsDa;
  DyDq = DyDv = DyDa = DsDq = DsDv = DsDa = NULL;

  mj_markStack(d);

  // allocate transposed matrices
  mjtNum* AT = A ? mjSTACKALLOC(d, ndx*ndx, mjtNum) : NULL;  // state-transition     (transposed)
  mjtNum* BT = B ? mjSTACKALLOC(d, nu*ndx, mjtNum) : NULL;   // control-transition   (transposed)
  mjtNum* CT = C ? mjSTACKALLOC(d, ndx*ns, mjtNum) : NULL;   // state-observation    (transposed)
  mjtNum* DT = D ? mjSTACKALLOC(d, nu*ns, mjtNum) : NULL;    // control-observation  (transposed)

  // set offset pointers
  if (A) {
    DyDq = AT;
    DyDv = AT+ndx*nv;
    DyDa = AT+ndx*2*nv;
  }

  if (C) {
    DsDq = CT;
    DsDv = CT + ns*nv;
    DsDa = CT + ns*2*nv;
  }

  // get Jacobians
  mjd_stepFD(m, d, eps, flg_centered, DyDq, DyDv, DyDa, BT, DsDq, DsDv, DsDa, DT);


  // transpose
  if (A) mju_transpose(A, AT, ndx, ndx);
  if (B) mju_transpose(B, BT, nu, ndx);
  if (C) mju_transpose(C, CT, ndx, ns);
  if (D) mju_transpose(D, DT, nu, ns);

  mj_freeStack(d);
}


// finite-difference mjd_inverseFD with respect to a vector input (qacc or qvel)
static void inverseFDVector(const mjModel* m, mjData* d, mjtNum* var, mjtStage skipstage,
                            int skipsensor, int flg_actuation, mjtNum eps,
                            const mjtNum* force, const mjtNum* sensor, mjtNum* force_plus,
                            mjtNum* Df, mjtNum* Ds) {
  int nv = m->nv, ns = m->nsensordata;
  for (int i=0; i < nv; i++) {
    mjtNum tmp = var[i];
    var[i] += eps;
    inverseSkip(m, d, skipstage, skipsensor, flg_actuation, force_plus);
    var[i] = tmp;

    if (Df) diff(Df + i*nv, force, force_plus, eps, nv);
    if (Ds) diff(Ds + i*ns, sensor, d->sensordata, eps, ns);
  }
}


// finite differenced Jacobians of (force, sensors) = mj_inverse(state, acceleration)
//   all outputs are optional
//   output dimensions (transposed w.r.t Control Theory convention):
//     DfDq: (nv x nv)
//     DfDv: (nv x nv)
//     DfDa: (nv x nv)
//     DsDq: (nv x nsensordata)
//     DsDv: (nv x nsensordata)
//     DsDa: (nv x nsensordata)
//     DmDq: (nv x nC)
//   single-letter shortcuts:
//     inputs: q=qpos, v=qvel, a=qacc
//     outputs: f=qfrc_inverse, s=sensordata, m=M
//   notes:
//     optionally compute mass matrix Jacobian DmDq
//     flg_actuation specifies whether to subtract qfrc_actuator from qfrc_inverse
void mjd_inverseFD(const mjModel* m, mjData* d, mjtNum eps, mjtBool flg_actuation,
                   mjtNum* DfDq, mjtNum* DfDv, mjtNum* DfDa,
                   mjtNum* DsDq, mjtNum* DsDv, mjtNum* DsDa,
                   mjtNum* DmDq) {
  int nq = m->nq, nv = m->nv, nC = m->nC, ns = m->nsensordata;

  if (m->opt.integrator == mjINT_RK4) {
    mjERROR("RK4 integrator is not supported");
  }

  if (m->opt.noslip_iterations) {
    mjERROR("noslip solver is not supported");
  }

  if (mjENABLED(mjENBL_SLEEP)) {
    mjERROR("sleeping is not supported");
  }

  // skip sensor computations if no sensor Jacobians requested
  int skipsensor = !DsDq && !DsDv && !DsDa;

  // local vectors
  mj_markStack(d);
  mjtNum* pos        = mjSTACKALLOC(d, nq, mjtNum);                      // position
  mjtNum* force      = mjSTACKALLOC(d, nv, mjtNum);                      // force
  mjtNum* force_plus = mjSTACKALLOC(d, nv, mjtNum);                      // nudged force
  mjtNum* sensor     = skipsensor ? NULL : mjSTACKALLOC(d, ns, mjtNum);  // sensor values
  mjtNum* mass       = DmDq ? mjSTACKALLOC(d, nC, mjtNum) : NULL;        // mass matrix

  // save current positions
  mju_copy(pos, d->qpos, nq);

  // center point outputs
  inverseSkip(m, d, mjSTAGE_NONE, skipsensor, flg_actuation, force);
  if (sensor) mju_copy(sensor, d->sensordata, ns);
  if (mass) mju_copy(mass, d->M, nC);

  // acceleration: skip = mjSTAGE_VEL
  if (DfDa || DsDa) {
    inverseFDVector(m, d, d->qacc, mjSTAGE_VEL, skipsensor, flg_actuation, eps,
                    force, sensor, force_plus, DfDa, DsDa);
  }

  // velocity: skip = mjSTAGE_POS
  if (DfDv || DsDv) {
    inverseFDVector(m, d, d->qvel, mjSTAGE_POS, skipsensor, flg_actuation, eps,
                    force, sensor, force_plus, DfDv, DsDv);
  }

  // position: skip = mjSTAGE_NONE
  if (DfDq || DsDq || DmDq) {
    mjtNum* dpos  = mjSTACKALLOC(d, nv, mjtNum);  // allocate position perturbation
    for (int i=0; i < nv; i++) {
      // nudge
      mju_zero(dpos, nv);
      dpos[i] = 1.0;
      mj_integratePos(m, d->qpos, dpos, eps);

      // inverse dynamics, get force output
      inverseSkip(m, d, mjSTAGE_NONE, skipsensor, flg_actuation, force_plus);

      // restore
      mju_copy(d->qpos, pos, nq);

      // row of force Jacobian
      if (DfDq) diff(DfDq + i*nv, force, force_plus, eps, nv);

      // row of sensor Jacobian
      if (DsDq) diff(DsDq + i*ns, sensor, d->sensordata, eps, ns);

      // row of inertia Jacobian
      if (DmDq) diff(DmDq + i*nC, mass, d->M, eps, nC);
    }
  }

  mj_freeStack(d);
}
