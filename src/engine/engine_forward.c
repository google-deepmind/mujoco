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

#include "engine/engine_forward.h"

#include <math.h>
#include <stddef.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include "engine/engine_callback.h"
#include "engine/engine_collision_continuous.h"
#include "engine/engine_collision_driver.h"
#include "engine/engine_core_constraint.h"
#include "engine/engine_core_smooth.h"
#include "engine/engine_core_util.h"
#include "engine/engine_derivative.h"
#include "engine/engine_inline.h"
#include "engine/engine_island.h"
#include "engine/engine_macro.h"
#include "engine/engine_memory.h"
#include "engine/engine_metric.h"
#include "engine/engine_passive.h"
#include "engine/engine_plugin.h"
#include "engine/engine_sensor.h"
#include "engine/engine_sleep.h"
#include "engine/engine_solver.h"
#include "engine/engine_sph.h"
#include "engine/engine_support.h"
#include "engine/engine_thread.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"
#include "engine/engine_util_misc.h"
#include "engine/engine_util_solve.h"
#include "engine/engine_util_sparse.h"
#include "engine/engine_util_spatial.h"


//-------------------------- solver components -----------------------------------------------------

// kinematics-related computations
void mj_fwdKinematics(const mjModel* m, mjData* d) {
  mj_kinematics(m, d);
  mj_comPos(m, d);
  mj_camlight(m, d);
  mj_flex(m, d);
  mj_tendon(m, d);
  if (mj_wakeTendon(m, d)) {
    mj_updateSleep(m, d);
  }
}


// position-dependent computations
void mj_fwdPosition(const mjModel* m, mjData* d) {
  TM_START1;

  // clear position-dependent flags for lazy evaluation
  d->flg_energypos = 0;
  d->flg_energyvel = 0;  // kinetic energy depends on M, e_kinetic is a position-stage sensor

  TM_START;
  mj_fwdKinematics(m, d);

  TM_END(mjTIMER_POS_KINEMATICS);

  // inertia, timed internally (POS_INERTIA)
  mj_makeM(m, d);
  mj_factorM(m, d);

  // collision, timed internally (POS_COLLISION)
  mj_collision(m, d);

  if (mj_wakeCollision(m, d)) {
    mj_updateSleep(m, d);
    mj_collision(m, d);
  }

  if (mj_wakeEquality(m, d)) {
    mj_updateSleep(m, d);
  }

  TM_RESTART;
  mj_makeConstraint(m, d);
  mj_island(m, d);
  TM_END(mjTIMER_POS_MAKE);

  TM_RESTART;
  mj_projectConstraint(m, d);
  TM_END(mjTIMER_POS_PROJECT);

  TM_RESTART;
  mj_transmission(m, d);
  TM_ADD(mjTIMER_POS_KINEMATICS);

  // implicit effective metric Mtilde = M + K: build (or deactivate) for this step. Arena
  // lifetime and skip semantics mirror the constraint data: built once per position stage,
  // value-refreshed in the velocity stage, consumed downstream.
  TM_RESTART;
  mj_effBuild(m, d, mj_isMetric(m), /*flg_factor=*/1);
  TM_ADD(mjTIMER_POS_INERTIA);

  TM_END1(mjTIMER_POSITION);
}


// velocity-dependent computations
void mj_fwdVelocity(const mjModel* m, mjData* d) {
  TM_START;

  // clear velocity-dependent flags for lazy evaluation
  d->flg_subtreevel = 0;
  d->flg_energyvel = 0;

  // flexedge velocity: skip interp and rigid flexes (edge Jacobians are zero)
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  mju_zero(d->flexedge_velocity, m->nflexedge);
  for (int f=0; f < m->nflex; f++) {
    if (m->flex_rigid[f] || m->flex_interp[f] ||
        (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) == mjS_ASLEEP)) {
      continue;
    }
    int adr = m->flex_edgeadr[f];
    int num = m->flex_edgenum[f];
    mju_mulMatVecSparse(d->flexedge_velocity + adr, d->flexedge_J, d->qvel, num,
                        m->flexedge_J_rownnz + adr, m->flexedge_J_rowadr + adr,
                        m->flexedge_J_colind, NULL);
  }

  // tendon velocity: always sparse
  if (!sleep_filter) {
    mju_mulMatVecSparse(d->ten_velocity, d->ten_J, d->qvel, m->ntendon,
                        m->ten_J_rownnz, m->ten_J_rowadr, m->ten_J_colind, NULL);
  } else {
    for (int i=0; i < m->ntendon; i++) {
      d->ten_velocity[i] = (mj_tendonSleepState(m, d, i) == mjS_ASLEEP) ? 0 :
          mju_dotSparse(d->ten_J + m->ten_J_rowadr[i], d->qvel,
                        m->ten_J_rownnz[i], m->ten_J_colind + m->ten_J_rowadr[i]);
    }
  }

  // actuator velocity: always sparse
  if (!mjDISABLED(mjDSBL_ACTUATION)) {
    mju_mulMatVecSparse(d->actuator_velocity, d->actuator_moment, d->qvel, m->nout,
                        d->moment_rownnz, d->moment_rowadr, d->moment_colind, NULL);
  } else {
    mju_zero(d->actuator_velocity, m->nout);
  }

  // com-based velocities, passive forces, constraint references
  mj_comVel(m, d);
  mj_passive(m, d);

  // under discrete, constraint references are computed at the actuation stage where the
  // metric is final (regularization, then references, which consume R via adhesion);
  // constraint velocities are needed now for velocity sensors
  if (mj_isMetric(m)) {
    mj_velocityConstraint(m, d);
  } else {
    mj_referenceConstraint(m, d);
  }

  // compute qfrc_bias with abbreviated RNE (without acceleration)
  mj_rne(m, d, 0, d->qfrc_bias);

  // add bias force due to tendon armature
  mj_tendonBias(m, d, d->qfrc_bias);

  // refresh the metric's velocity-stage values
  mj_effShift(m, d);

  TM_END(mjTIMER_VELOCITY);
}


// unpack servo-family inputs from control block in canonical order [pos, vel, ff, voltage]
// absent input: setpoint 0
static void unpackServoInputs(const mjtNum* u, int spec, mjtNum out[4]) {
  int adr = 0;
  out[0] = (spec & mjINPUT_POS)     ? u[adr++] : 0;
  out[1] = (spec & mjINPUT_VEL)     ? u[adr++] : 0;
  out[2] = (spec & mjINPUT_FF)      ? u[adr++] : 0;
  out[3] = (spec & mjINPUT_VOLTAGE) ? u[adr]   : 0;
}


// helper for DC motor: computes control voltage from PID state and optional gravcomp torque
static mjtNum dcmotorVoltage(const mjtNum* u, int spec, mjtNum length, mjtNum velocity,
                             mjtNum x_I, mjtNum tau_gc, const mjtNum* gainprm) {
  mjtNum voltage = 0;

  // unpack present inputs in canonical order [pos, vel, ff, voltage]; absent input: 0
  mjtNum u4[4];
  unpackServoInputs(u, spec, u4);

  // on-board controller: torque-space PID + torque feedforward
  if (spec & (mjINPUT_POS | mjINPUT_VEL | mjINPUT_FF)) {
    mjtNum kp = gainprm[4];  // proportional gain
    mjtNum ki = gainprm[5];  // integral gain
    mjtNum kd = gainprm[6];  // derivative gain
    mjtNum torque = kp*(u4[0] - length) + kd*(u4[1] - velocity) + ki*x_I + u4[2];
    if (tau_gc != 0) torque += tau_gc;

    // torque mode is current control: V = R/K * torque + K * velocity, the second
    // term compensating back-EMF; the compiler requires K > 0 on this path
    mjtNum R = gainprm[0];
    mjtNum K = gainprm[1];
    voltage = R/K * torque + K*velocity;

    // driver supply limit
    mjtNum Vmax = gainprm[7];
    if (Vmax > 0) voltage = mju_clip(voltage, -Vmax, Vmax);
  }

  // pure voltage input: add nameplate-resistance gravcomp feedforward (K > 0 enforced at compile)
  else if (tau_gc != 0) {
    voltage = gainprm[0]/gainprm[1] * tau_gc;
  }

  // raw terminal voltage input: downstream of the controller, unclamped
  return voltage + u4[3];
}


// precision-matched inverse hyperbolic tangent for |u| < 1
static mjtNum dcmotorAtanh(mjtNum u) {
#ifdef mjUSESINGLE
  return atanhf(u);
#else
  return atanh(u);
#endif
}


// clamp DC motor current to the preimage of forcerange (K > 0)
static mjtNum clampDCMotorCurrent(mjtNum current, const mjtNum range[2],
                                  mjtNum K, mjtNum tau_sat) {
  if (tau_sat <= 0) {
    return mju_clip(current, range[0] / K, range[1] / K);
  }

  // invert tau = tau_sat * tanh(K * i / tau_sat); bounds outside (-tau_sat, tau_sat) are
  // unreachable by any finite current and are skipped (also guards degenerate ranges)
  mjtNum u0 = range[0] / tau_sat;
  mjtNum u1 = range[1] / tau_sat;
  if (u0 > -1 && u0 < 1) {
    current = mju_max(current, (tau_sat / K) * dcmotorAtanh(u0));
  }
  if (u1 > -1 && u1 < 1) {
    current = mju_min(current, (tau_sat / K) * dcmotorAtanh(u1));
  }
  return current;
}


// clamp vector to range
static void clampVec(mjtNum* vec, const mjtNum* range, const mjtBool* limited, int n,
                      const int* index) {
  for (int i=0; i < n; i++) {
    int j = index ? index[i] : i;
    if (limited[i]) {
      vec[j] = mju_clip(vec[j], range[2*i], range[2*i+1]);
    }
  }
}


// expmap (axis-angle) vector to quaternion
static void expmap2Quat(mjtNum quat[4], const mjtNum v[3]) {
  mjtNum angle = mju_norm3(v);
  if (angle < mjMINVAL) {
    quat[0] = 1;
    quat[1] = quat[2] = quat[3] = 0;
  } else {
    mjtNum axis[3] = {v[0]/angle, v[1]/angle, v[2]/angle};
    mju_axisAngle2Quat(quat, axis, angle);
  }
}


// period of the rotational transmission for wrap-eligible servo actuators, 0 otherwise
static mjtNum wrapPeriod(const mjModel* m, int i) {
  // servo shape: fixed gain, affine bias, matching kp, setpoint input
  mjtDyn dyntype = m->actuator_dyntype[i];
  int servo = m->actuator_gaintype[i] == mjGAIN_FIXED  &&
              m->actuator_biastype[i] == mjBIAS_AFFINE &&
              m->actuator_gainprm[mjNGAIN*i] == -m->actuator_biasprm[mjNBIAS*i+1] &&
              (dyntype == mjDYN_NONE || dyntype == mjDYN_INTEGRATOR ||
               dyntype == mjDYN_FILTER || dyntype == mjDYN_FILTEREXACT);

  // PID shape: kp and kv are single-sourced in the affine bias
  int pid = m->actuator_gaintype[i] == mjGAIN_PID;

  if (!servo && !pid) {
    return 0;
  }

  const mjtNum* gear = m->actuator_gear+6*m->actuator_outadr[i];
  mjtTrn trntype = m->actuator_trntype[i];

  // site transmission with refsite and purely rotational gear
  if (trntype == mjTRN_SITE && m->actuator_trnid[2*i+1] >= 0 &&
      !gear[0] && !gear[1] && !gear[2]) {
    return 2*(mjtNum)mjPI * mju_norm3(gear+3);
  }

  // joint transmission on a ball joint
  if ((trntype == mjTRN_JOINT || trntype == mjTRN_JOINTINPARENT) &&
      m->jnt_type[m->actuator_trnid[2*i]] == mjJNT_BALL) {
    return 2*(mjtNum)mjPI * mju_norm3(gear);
  }

  return 0;
}


// representative of setpoint u nearest to length, given period
static mjtNum wrapSetpoint(mjtNum u, mjtNum length, mjtNum period) {
  mjtNum err = u - length;
  return u - period * mju_round(err / period);
}


// wrap rotational servo setpoint val nearest to length, leaving other actuators unchanged
static mjtNum wrapActSetpoint(const mjModel* m, int i, mjtNum val, mjtNum length) {
  mjtNum period = wrapPeriod(m, i);
  return period > 0 ? wrapSetpoint(val, length, period) : val;
}


// anti-windup clamp on integral-state derivative when |z| reaches imax
static mjtNum clampIntegralDot(mjtNum err, mjtNum z, mjtNum imax) {
  if (imax > 0) {
    if (z >= imax) {
      return mju_min(err, 0);
    } else if (z <= -imax) {
      return mju_max(err, 0);
    }
  }
  return err;
}


// slew-rate-limit setpoint u given previous effective setpoint u_prev, write act_dot
// period > 0: wrap u to the representative nearest u_prev before limiting
static mjtNum slewLimit(mjtNum u, mjtNum u_prev, mjtNum slew_s, mjtNum dt,
                        mjtNum period, mjtNum* act_dot) {
  if (period > 0) {
    u = wrapSetpoint(u, u_prev, period);
  }
  mjtNum slew = slew_s * dt;
  mjtNum u_eff = mju_clip(u, u_prev - slew, u_prev + slew);
  *act_dot = (u_eff - u_prev) / dt;
  return u_eff;
}


// add actuator-level gravity compensation to qfrc_actuator, clamp to joint-level limits
static void actGravcomp(const mjModel* m, mjData* d) {
  // actuator-level gravity compensation
  if (m->flg_gravcomp && !mjDISABLED(mjDSBL_GRAVITY) && mju_norm3(m->opt.gravity)) {
    // number of dofs for each joint type: {mjJNT_FREE, mjJNT_BALL, mjJNT_SLIDE, mjJNT_HINGE}
    static const int jnt_dofnum[4] = {6, 3, 1, 1};
    int njnt = m->njnt;
    for (int i=0; i < njnt; i++) {
      // skip if gravcomp added as passive force
      if (!m->jnt_actgravcomp[i]) {
        continue;
      }

      // add gravcomp force
      int dofnum = jnt_dofnum[m->jnt_type[i]];
      int dofadr = m->jnt_dofadr[i];
      mju_addTo(d->qfrc_actuator + dofadr, d->qfrc_gravcomp + dofadr, dofnum);
    }
  }

  // clamp qfrc_actuator to joint-level actuator force limits
  clampVec(d->qfrc_actuator, m->jnt_actfrcrange, m->jnt_actfrclimited, m->njnt, m->jnt_dofadr);
}


// compute act_dot for stateful actuators (may slew-rate-limit entries of ctrl in place)
static void actDynamics(const mjModel* m, mjData* d, mjtNum* ctrl, int sleep_filter) {
  int nactuator = m->nactuator;
  for (int i=0; i < nactuator; i++) {
    int act_first = m->actuator_actadr[i];
    if (act_first < 0) {
      continue;
    }

    if (sleep_filter && mj_actuatorSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    // addresses of the actuator's input and output blocks
    int uadr = m->actuator_ctrladr[i];
    int oadr = m->actuator_outadr[i];

    // zero act_dot for actuator plugins
    int actnum = m->actuator_actnum[i];
    if (actnum) {
      mju_zero(d->act_dot + act_first, actnum);
    }

    // extract info
    const mjtNum* dynprm = m->actuator_dynprm + i*mjNDYN;
    mjtDyn dyntype = m->actuator_dyntype[i];

    // index into the last element in act. For most actuators it's also the
    // first element, but actuator plugins might store their own state in act
    int act_last = act_first + actnum - 1;

    // compute act_dot according to dynamics type
    switch (dyntype) {
    case mjDYN_INTEGRATOR: {        // simple integrator, one per control
      int num = m->actuator_ctrlnum[i];
      for (int j=0; j < num; j++) {
        d->act_dot[act_last-num+1+j] = ctrl[uadr+j];
      }
      break;
    }

    case mjDYN_FILTER:              // linear filter: dynprm = tau
    case mjDYN_FILTEREXACT: {
      // rotational setpoint: filter toward the representative nearest the current act
      mjtNum u = wrapActSetpoint(m, i, ctrl[uadr], d->act[act_last]);
      mjtNum tau = mju_max(mjMINVAL, dynprm[0]);
      d->act_dot[act_last] = (u - d->act[act_last]) / tau;
      break;
    }

    case mjDYN_MUSCLE:              // muscle model: dynprm = (tau_act, tau_deact)
      d->act_dot[act_last] = mju_muscleDynamics(ctrl[uadr], d->act[act_last], dynprm);
      break;

    case mjDYN_PID: {               // PID controller states, slot order: slew, integral
      int adr = act_first;
      mjtNum period = wrapPeriod(m, i);

      // slew rate limiting of the position setpoint
      mjtNum slew_s = dynprm[1];
      if (slew_s > 0) {
        ctrl[uadr] = slewLimit(ctrl[uadr], d->act[adr], slew_s, m->opt.timestep,
                               period, d->act_dot + adr);
        adr++;
      }

      // integral of the position error
      if (m->actuator_gainprm[mjNGAIN*i] > 0) {
        mjtNum err = ctrl[uadr] - d->actuator_length[oadr];

        // rotational transmission: error on the circle
        if (period > 0) {
          err -= period*mju_round(err/period);
        }

        // anti-windup: stop accumulating beyond imax
        d->act_dot[adr] = clampIntegralDot(err, d->act[adr], dynprm[0]);
      }
      break;
    }

    case mjDYN_DCMOTOR: {           // DC motor: up to 5 optional states
      const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;

      // verify allocated state size matches parameters; SHOULD NOT OCCUR
      if (mj_dcmotorSlots(dynprm, gainprm).num_slots != actnum) {
        mjERROR("inconsistent state array dimension in DC motor (actuator %d)", i);
      }

      int adr = act_first;
      mjtNum velocity = d->actuator_velocity[oadr];
      mjtNum R = gainprm[0];   // resistance
      mjtNum K = gainprm[1];   // motor constant
      mjtNum ki = gainprm[5];  // integral gain
      mjtNum te = dynprm[0];   // electrical time constant

      // slot order: slew, integral, temperature, bristle, current

      // controller state: slew rate limiting
      mjtNum slew_s = dynprm[7];  // slew rate limit
      if (slew_s > 0) {
        ctrl[uadr] = slewLimit(ctrl[uadr], d->act[adr], slew_s, m->opt.timestep,
                               0, d->act_dot + adr);
        adr++;
      }

      // controller state: integral of the position error (setpoint mode only)
      mjtNum x_I = 0;
      if (ki > 0) {
        x_I = d->act[adr];
        // clamp act_dot based on integral state
        mjtNum err = ctrl[uadr] - d->actuator_length[oadr];
        d->act_dot[adr] = clampIntegralDot(err, x_I, dynprm[8]);
        adr++;
      }

      // compute physical voltage to feed into current and temperature equations
      mjtNum tau_gc = (m->actuator_gaintype[i] == mjGAIN_DCMOTOR && m->actuator_plugin[i] < 0)
                      ? mj_actuatorGravcomp(m, d, i) : 0;
      mjtNum V = dcmotorVoltage(ctrl + uadr, m->actuator_ctrlspec[i],
                                d->actuator_length[oadr], velocity, x_I, tau_gc, gainprm);

      // temperature: dT/dt = (R*i^2 - T/RT) / C, where T = delta above ambient
      mjtNum RT = dynprm[2];  // thermal resistance
      if (RT > 0) {
        mjtNum C = dynprm[3];       // thermal capacitance
        mjtNum Ta = dynprm[4];      // ambient temperature
        mjtNum alpha = gainprm[2];  // temperature coefficient
        mjtNum T0 = gainprm[3];     // reference temperature
        mjtNum T = d->act[adr];     // temperature rise above ambient
        R = mju_max(mjMINVAL, R * (1 + alpha * (T + Ta - T0)));  // reused by current state below

        // get current: from act_last if stateful, from (V - K*omega)/R if stateless
        mjtNum current = (te > 0) ? d->act[act_last] : (V - K * velocity) / R;
        if (m->actuator_forcelimited[i] && K > 0) {
          mjtNum tau_sat = (m->actuator_gaintype[i] == mjGAIN_DCMOTOR) ? gainprm[8] : 0;
          current = clampDCMotorCurrent(current, m->actuator_forcerange + 2*i, K, tau_sat);
        }
        d->act_dot[adr] = (R*current*current - T / RT) / C;
        adr++;
      } else {
        R = mju_max(mjMINVAL, R);
      }

      // LuGre bristle state: dz/dt = v - sigma0 * |v| / g(v) * z
      mjtNum sigma0 = dynprm[5];  // bristle stiffness
      if (sigma0 > 0) {
        const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*i;
        mjtNum F_C = biasprm[3];  // Coulomb friction
        mjtNum F_S = biasprm[4];  // static friction
        mjtNum v_S = biasprm[5];  // Stribeck velocity
        mjtNum z = d->act[adr];   // bristle state
        mjtNum g = mj_lugreStribeck(velocity, F_C, F_S, v_S);
        mjtNum a = -sigma0 * mju_abs(velocity) / mju_max(mjMINVAL, g);
        d->act_dot[adr] = a * z + velocity;
        adr++;
      }

      // current state: di/dt = (V/R - K/R*omega - i) / te
      if (te > 0) {
        mjtNum dimax = dynprm[1];  // current rate limit (di/dt)_max
        mjtNum i_dot = (V/R - K/R*velocity - d->act[act_last]) / te;
        if (dimax > 0) {
          i_dot = mju_clip(i_dot, -dimax, dimax);
        }
        d->act_dot[act_last] = i_dot;
      }
      break;
    }

    default:                        // user dynamics
      if (mjcb_act_dyn) {
        // scalar activation dynamics, get act_dot
        if (actnum == 1) {
          d->act_dot[act_last] = mj_callActDyn(m, d, i);
        }

        // higher-order dynamics, mjcb_act_dyn writes into act_dot directly
        else {
          mj_callActDyn(m, d, i);
        }
      }
    }
  }
}


// scale per-actuator forces so each limited tendon's total actuator force stays in range
// mj_{mark/free}Stack in calling function
static void clampTendonActForce(const mjModel* m, mjData* d, mjtNum* force) {
  int nactuator = m->nactuator, ntendon = m->ntendon;

  // compute total force for each tendon
  mjtNum* tendon_total_force = mjSTACKALLOC(d, ntendon, mjtNum);
  mju_zero(tendon_total_force, ntendon);
  for (int i=0; i < nactuator; i++) {
    if (m->actuator_trntype[i] == mjTRN_TENDON) {
      int tendon_id = m->actuator_trnid[2*i];
      if (m->tendon_actfrclimited[tendon_id]) {
        tendon_total_force[tendon_id] += force[m->actuator_outadr[i]];
      }
    }
  }

  // scale tendon actuator forces if limited and outside range
  for (int i=0; i < nactuator; i++) {
    if (m->actuator_trntype[i] != mjTRN_TENDON) {
      continue;
    }
    int tendon_id = m->actuator_trnid[2*i];
    mjtNum tendon_force = tendon_total_force[tendon_id];
    if (m->tendon_actfrclimited[tendon_id] && tendon_force) {
      const mjtNum* range = m->tendon_actfrcrange + 2*tendon_id;
      if (tendon_force < range[0]) {
        force[m->actuator_outadr[i]] *= range[0] / tendon_force;
      } else if (tendon_force > range[1]) {
        force[m->actuator_outadr[i]] *= range[1] / tendon_force;
      }
    }
  }
}


// clamp actuator_force to per-actuator force ranges (norm clamp for mjGAIN_SO3)
static void clampActForce(const mjModel* m, mjtNum* force) {
  int nactuator = m->nactuator;
  for (int i=0; i < nactuator; i++) {
    if (!m->actuator_forcelimited[i] || mj_actuatorDisabled(m, i)) {
      continue;
    }
    const mjtNum* range = m->actuator_forcerange + 2*i;
    mjtNum* f = force + m->actuator_outadr[i];

    // SO3: clamp the norm of the output torque, preserving its direction
    if (m->actuator_gaintype[i] == mjGAIN_SO3) {
      mjtNum norm = mju_norm3(f);
      if (norm > range[1]) {
        mju_scl3(f, f, range[1]/norm);
      }
    }

    // otherwise: clamp each output
    else {
      int outnum = m->actuator_outnum[i];
      for (int j=0; j < outnum; j++) {
        f[j] = mju_clip(f[j], range[0], range[1]);
      }
    }
  }
}


// add DC motor mechanical forces (cogging torque and LuGre friction, outside current limits)
static void actForceDCMotorMech(const mjModel* m, const mjData* d, mjtNum* force,
                                int sleep_filter) {
  int nactuator = m->nactuator;
  for (int i=0; i < nactuator; i++) {
    if (m->actuator_biastype[i] != mjBIAS_DCMOTOR) {
      continue;
    }
    if (sleep_filter && mj_actuatorSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }
    if (mj_actuatorDisabled(m, i) || m->actuator_plugin[i] >= 0) {
      continue;
    }

    const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*i;
    const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
    int oadr = m->actuator_outadr[i];

    // cogging torque
    mjtNum A = biasprm[0];
    if (A != 0) {
      mjtNum Np = biasprm[1];
      mjtNum phi = biasprm[2];
      force[oadr] += A * mju_sin(Np*d->actuator_length[oadr] + phi);
    }

    // LuGre friction
    mjtNum sigma0 = dynprm[5];
    if (sigma0 > 0) {
      mjtNum sigma1 = dynprm[6];
      mjDCMotorSlots slots = mj_dcmotorSlots(dynprm, m->actuator_gainprm + mjNGAIN*i);
      int adr = m->actuator_actadr[i] + slots.bristle;
      mjtNum z = d->act[adr];
      mjtNum z_dot = d->act_dot[adr];
      force[oadr] -= sigma0 * z + sigma1 * z_dot;
    }
  }
}


// (qpos, qvel, ctrl, act) => (qfrc_actuator, actuator_force, act_dot)
void mj_fwdActuation(const mjModel* m, mjData* d) {
  TM_START;
  int nv = m->nv, nu = m->nu, nactuator = m->nactuator, nout = m->nout, ntendon = m->ntendon;
  mjtNum* force = d->actuator_force;

  // clear actuator_force
  mju_zero(force, nout);

  int sleep_filter = mjENABLED(mjENBL_SLEEP);

  // disabled or no actuation: return
  if (nactuator == 0 || mjDISABLED(mjDSBL_ACTUATION)) {
    mju_zero(d->qfrc_actuator, nv);

    // actuator-level gravity compensation applies without actuators
    if (!mjDISABLED(mjDSBL_ACTUATION)) {
      actGravcomp(m, d);
    }
    TM_END(mjTIMER_ACTUATION);
    return;
  }

  // any tendon transmission targets with force limits
  int tendon_frclimited = 0;

  // whether gravity compensation is active for this call
  int has_gravcomp = m->flg_gravcomp && !mjDISABLED(mjDSBL_GRAVITY) &&
                     mju_norm3(m->opt.gravity) != 0;

  // local copy of ctrl
  mj_markStack(d);
  mjtNum* ctrl = mjSTACKALLOC(d, nu, mjtNum);

  // copy controls, overwrite delayed actuators from history buffer
  mju_copy(ctrl, d->ctrl, nu);
  for (int i = 0; i < nactuator; i++) {
    if (m->actuator_delay[i]) {
      int adr = m->actuator_ctrladr[i];
      const mjtNum* ptr = mj_readCtrl(m, d, i, d->time, ctrl + adr, -1);
      if (ptr) mju_copy(ctrl + adr, ptr, m->actuator_ctrlnum[i]);
    }
  }

  // clamp local copy
  if (!mjDISABLED(mjDSBL_CLAMPCTRL)) {
    clampVec(ctrl, m->actuator_ctrlrange, m->actuator_ctrllimited, nu, NULL);
  }

  // check controls, set all to 0 if any are bad
  for (int i=0; i < nu; i++) {
    if (mju_isBad(ctrl[i])) {
      mj_warning(d, mjWARN_BADCTRL, i);
      mju_zero(ctrl, nu);
      break;
    }
  }

  // act_dot for stateful actuators
  if (m->na) {
    actDynamics(m, d, ctrl, sleep_filter);
  }

  // get act_dot from actuator plugins
  if (m->nplugin) {
    const int nslot = mjp_pluginCount();
    for (int i=0; i < m->nplugin; i++) {
      const int slot = m->plugin[i];
      const mjpPlugin* plugin = mjp_getPluginAtSlotUnsafe(slot, nslot);
      if (!plugin) {
        mjERROR("invalid plugin slot: %d", slot);
      }
      if (plugin->capabilityflags & mjPLUGIN_ACTUATOR) {
        if (plugin->actuator_act_dot) {
          plugin->actuator_act_dot(m, d, i);
        }
      }
    }
  }

  // force = gain .* [ctrl/act] + bias
  for (int i=0; i < nactuator; i++) {
    // skip if sleeping
    if (sleep_filter && mj_actuatorSleepState(m, d, i) == mjS_ASLEEP) {
      continue;
    }

    // skip if disabled
    if (mj_actuatorDisabled(m, i)) {
      continue;
    }

    // skip actuator plugins -- these are handled after builtin actuator types
    if (m->actuator_plugin[i] >= 0) {
      continue;
    }

    // addresses of the actuator's input and output blocks
    int uadr = m->actuator_ctrladr[i];
    int oadr = m->actuator_outadr[i];

    // SO(3) geodesic servo: 3 or 4 inputs and 3 outputs on an SO3 transmission
    if (m->actuator_gaintype[i] == mjGAIN_SO3) {
      mjtNum q_tgt[4];

      // quat input: normalize ctrl directly (zero maps to the identity)
      if (m->actuator_ctrlspec[i] == mjCHART_QUAT) {
        mju_copy4(q_tgt, ctrl + uadr);
        mju_normalize4(q_tgt);
      }

      // expmap input: ctrl block (position) or act block (integrator)
      else {
        mjtNum u[3];
        if (m->actuator_dyntype[i] == mjDYN_NONE) {
          mju_copy3(u, ctrl + uadr);
        } else {
          int act_adr = m->actuator_actadr[i];
          if (m->actuator_actearly[i]) {
            for (int k=0; k < 3; k++) {
              u[k] = mj_nextActivation(m, d, i, act_adr+k, d->act_dot[act_adr+k]);
            }
          } else {
            mju_copy3(u, d->act + act_adr);
          }
        }
        expmap2Quat(q_tgt, u);
      }

      // error rotation from current to target: e = log(q_cur^-1 * q_tgt), in the local frame
      // of the transmission, matching the frame of the moment rows and of actuator_velocity
      // note: the force is invariant to the setpoint representative (exp is ray-periodic),
      // so no wrapping is required; act is re-anchored at integration time in mj_advance
      mjtNum q_cur[4], e[3];
      expmap2Quat(q_cur, d->actuator_length + oadr);
      mju_subQuat(e, q_tgt, q_cur);

      // output force: kp * error + constant - kv * velocity
      mjtNum kp = m->actuator_gainprm[mjNGAIN*i];
      const mjtNum* prm = m->actuator_biasprm + mjNBIAS*i;
      for (int k=0; k < 3; k++) {
        force[oadr+k] = kp*e[k] + prm[0] + prm[2]*d->actuator_velocity[oadr+k];
      }
      continue;
    }

    // check for tendon transmission with force limits
    if (ntendon && !tendon_frclimited && m->actuator_trntype[i] == mjTRN_TENDON) {
      tendon_frclimited = m->tendon_actfrclimited[m->actuator_trnid[2*i]];
    }

    // extract info
    const mjtNum* dynprm = m->actuator_dynprm + mjNDYN*i;
    const mjtNum* gainprm = m->actuator_gainprm + mjNGAIN*i;
    mjtGain gaintype = m->actuator_gaintype[i];
    int actnum = m->actuator_actnum[i];

    // handle SISO actuators according to gain type
    mjtNum gain;
    switch (gaintype) {
    case mjGAIN_FIXED:              // fixed gain: prm = gain
      gain = gainprm[0];
      break;

    case mjGAIN_PID:                // PID servo: input side handled below, state side in bias
      gain = 0;
      break;

    case mjGAIN_AFFINE:             // affine: prm = [const, kp, kv]
      gain = gainprm[0] + gainprm[1]*d->actuator_length[oadr] +
             gainprm[2]*d->actuator_velocity[oadr];
      break;

    case mjGAIN_MUSCLE:             // muscle gain
      gain = mju_muscleGain(d->actuator_length[oadr],
                            d->actuator_velocity[oadr],
                            m->actuator_lengthrange+2*oadr,
                            m->actuator_acc0[oadr],
                            gainprm);
      break;

    case mjGAIN_DCMOTOR: {          // DC motor: gain = K or K/R
      mjtNum R = mj_dcmotorResistance(m, d, i);  // motor resistance
      mjtNum K = gainprm[1];                     // motor constant
      mjDCMotorSlots slots = mj_dcmotorSlots(dynprm, gainprm);

      // verify allocated state size matches parameters; SHOULD NOT OCCUR
      if (slots.num_slots != actnum) {
        mjERROR("inconsistent state array dimension in DC motor (actuator %d)", i);
      }

      // stateful current: gain = K, force = K * act[last] (generic path)
      // stateless: gain = K/R, force = K/R * ctrl (condition below)
      gain = (dynprm[0] > 0) ? K : K / R;

      // controller: compute voltage, override ctrl[uadr] for force computation
      // (pure raw-voltage motor without gravcomp reads ctrl directly; empty block reads as 0 below)
      mjtNum tau_gc = has_gravcomp ? mj_actuatorGravcomp(m, d, i) : 0;
      if ((m->actuator_ctrlspec[i] != mjINPUT_VOLTAGE || tau_gc != 0) &&
          m->actuator_ctrlnum[i] > 0) {
        mjtNum x_I = (slots.integral >= 0) ? d->act[m->actuator_actadr[i]+slots.integral] : 0;
        ctrl[uadr] = dcmotorVoltage(ctrl + uadr, m->actuator_ctrlspec[i],
                                    d->actuator_length[oadr],
                                    d->actuator_velocity[oadr], x_I, tau_gc, gainprm);
      }
      break;
    }

    case mjGAIN_SO3:                // handled above via early continue
      mjERROR("mjGAIN_SO3 reached SISO switch (actuator %d)", i);
      break;

    default:                        // user gain
      if (mjcb_act_gain) {
        gain = mj_callActGain(m, d, i);
      } else {
        gain = 1;
      }
    }

    // set force = gain .* [ctrl/act]

    // DC motor without current state: use ctrl even if other activations exist
    int dcmotor_no_current = (gaintype == mjGAIN_DCMOTOR && dynprm[0] <= 0);

    // PID servo: force = kp*(qref - l) + kv*(vref - l_dot) [+ ff] [+ ki*z]
    // input-side terms computed here; state-side terms added by the affine bias below
    if (gaintype == mjGAIN_PID) {
      const mjtNum* prm = m->actuator_biasprm + mjNBIAS*i;

      // unpack present inputs in canonical order [pos, vel, ff]; absent input: setpoint 0
      mjtNum u4[4];
      unpackServoInputs(ctrl + uadr, m->actuator_ctrlspec[i], u4);
      mjtNum qref = u4[0], vref = u4[1], ff = u4[2];

      // position setpoint: representative nearest the length on rotational transmissions
      qref = wrapActSetpoint(m, i, qref, d->actuator_length[oadr]);

      // kp and kv are single-sourced in the affine bias parameters
      force[oadr] = -prm[1]*qref - prm[2]*vref + ff;

      // integral state (last slot): force += ki * z
      if (actnum && gainprm[0] > 0) {
        int act_adr = m->actuator_actadr[i] + actnum - 1;
        mjtNum z = m->actuator_actearly[i]
                       ? mj_nextActivation(m, d, i, act_adr, d->act_dot[act_adr])
                       : d->act[act_adr];
        force[oadr] += gainprm[0]*z;
      }
    }

    // direct control input (stateless or DC motor without current state) or last activation
    else {
      mjtNum input;
      if (actnum == 0 || dcmotor_no_current) {
        // empty input block (passive dcmotor): input is 0
        input = m->actuator_ctrlnum[i] ? ctrl[uadr] : 0;
      } else {
        int act_adr = m->actuator_actadr[i] + actnum - 1;
        input = m->actuator_actearly[i]
                ? mj_nextActivation(m, d, i, act_adr, d->act_dot[act_adr])
                : d->act[act_adr];
      }

      // rotational setpoint: use representative nearest the length (local, no state change)
      input = wrapActSetpoint(m, i, input, d->actuator_length[oadr]);
      force[oadr] = gain * input;
    }

    // extract bias info
    const mjtNum* biasprm = m->actuator_biasprm + mjNBIAS*i;
    mjtBias biastype = m->actuator_biastype[i];

    // handle according to bias type
    mjtNum bias;
    switch (biastype) {
    case mjBIAS_NONE:               // none
      bias = 0.0;
      break;

    case mjBIAS_AFFINE:             // affine: biasprm = [const, kp, kv]
      bias = biasprm[0] + biasprm[1]*d->actuator_length[oadr] +
             biasprm[2]*d->actuator_velocity[oadr];
      break;

    case mjBIAS_MUSCLE:             // muscle passive force
      bias = mju_muscleBias(d->actuator_length[oadr],
                            m->actuator_lengthrange+2*oadr,
                            m->actuator_acc0[oadr],
                            biasprm);
      break;

    case mjBIAS_DCMOTOR: {          // DC motor: back-EMF only (current-limited)
      bias = 0;

      // back-EMF (stateless only; for stateful current it's in the ODE)
      mjtNum te = m->actuator_dynprm[mjNDYN*i];  // electrical time constant
      if (te <= 0) {
        mjtNum K = gainprm[1];   // motor constant
        bias -= gain * K * d->actuator_velocity[oadr];
      }
      break;
    }

    default:                        // user bias
      if (mjcb_act_bias) {
        bias = mj_callActBias(m, d, i);
      } else {
        bias = 0;
      }
    }

    // add bias
    force[oadr] += bias;

    // add actuator-level gravity compensation (DC motors inject it into voltage above)
    if (has_gravcomp && m->actuator_gravcomp[i] && gaintype != mjGAIN_DCMOTOR) {
      force[oadr] += mj_actuatorGravcomp(m, d, i);
    }

    // DC motor magnetic saturation (before force clamping and mechanical forces)
    if (gaintype == mjGAIN_DCMOTOR && gainprm[8] > 0) {
      mjtNum tau_sat = gainprm[8];
      force[oadr] = tau_sat * mju_tanh(force[oadr] / tau_sat);
    }
  }

  // handle actuator plugins
  if (m->nplugin) {
    const int nslot = mjp_pluginCount();
    for (int i=0; i < m->nplugin; i++) {
      const int slot = m->plugin[i];
      const mjpPlugin* plugin = mjp_getPluginAtSlotUnsafe(slot, nslot);
      if (!plugin) {
        mjERROR("invalid plugin slot: %d", slot);
      }
      if (plugin->capabilityflags & mjPLUGIN_ACTUATOR) {
        if (!plugin->compute) {
          mjERROR("`compute` is a null function pointer for plugin at slot %d", slot);
        }
        plugin->compute(m, d, i, mjPLUGIN_ACTUATOR);
      }
    }

    // add actuator-level gravity compensation to plugin actuators before force clamping
    if (has_gravcomp) {
      for (int i=0; i < nactuator; i++) {
        if (m->actuator_plugin[i] < 0 || !m->actuator_gravcomp[i]) {
          continue;
        }
        if (mj_actuatorDisabled(m, i) ||
            (sleep_filter && mj_actuatorSleepState(m, d, i) == mjS_ASLEEP)) {
          continue;
        }
        force[m->actuator_outadr[i]] += mj_actuatorGravcomp(m, d, i);
      }
    }
  }

  // Plugins may share one instance between enabled and disabled actuators.
  // Clear disabled outputs before applying limits to their combined forces.
  if (m->opt.disableactuator) {
    for (int i=0; i < nactuator; i++) {
      if (mj_actuatorDisabled(m, i)) {
        mju_zero(force + m->actuator_outadr[i], m->actuator_outnum[i]);
      }
    }
  }

  // clamp tendon total actuator force
  if (tendon_frclimited) {
    clampTendonActForce(m, d, force);
  }

  // clamp actuator_force
  clampActForce(m, force);

  // add DC motor mechanical forces (not subject to current limits)
  actForceDCMotorMech(m, d, force, sleep_filter);

  // qfrc_actuator = moment' * force
  mju_mulMatTVecSparse(d->qfrc_actuator, d->actuator_moment, force, nout, nv,
                       d->moment_rownnz, d->moment_rowadr, d->moment_colind);

  // actuator-level gravity compensation, clamp to joint-level actuator force limits
  actGravcomp(m, d);

  mj_freeStack(d);
  TM_END(mjTIMER_ACTUATION);
}


// solve for d->qacc_smooth from d->qfrc_smooth (in the effective metric when active)
static void solveSmoothAcc(const mjModel* m, mjData* d, int sleep_filter,
                           const int* index, int nv) {
  if (d->efm_active) {
    mj_markStack(d);
    mjtNum* qfrc_eff = mjSTACKALLOC(d, m->nv, mjtNum);
    if (!sleep_filter) {
      mju_add(qfrc_eff, d->qfrc_smooth, d->efm_c, nv);
      if (d->efm_ca) {
        mju_addTo(qfrc_eff, d->efm_ca, nv);
      }
      mj_effSolve(m, d, d->qacc_smooth, qfrc_eff);
    } else {
      // awake dofs only: sleep islands follow the metric couplings, so the metric has no
      // terms across the awake/asleep boundary and zeroed asleep entries remain exactly
      // zero under the solve; scatter back only the awake results, asleep stay frozen
      mju_zero(qfrc_eff, m->nv);
      mju_addInd(qfrc_eff, d->qfrc_smooth, d->efm_c, index, nv);
      if (d->efm_ca) {
        mju_addToInd(qfrc_eff, d->efm_ca, index, nv);
      }
      mjtNum* qacc_eff = mjSTACKALLOC(d, m->nv, mjtNum);
      mj_effSolve(m, d, qacc_eff, qfrc_eff);
      mju_copyInd(d->qacc_smooth, qacc_eff, index, nv);
    }
    mj_freeStack(d);
    return;
  }

  // copy for in-place solve: qacc_smooth = qfrc_smooth
  if (!sleep_filter) {
    mju_copy(d->qacc_smooth, d->qfrc_smooth, nv);
  } else {
    mju_copyInd(d->qacc_smooth, d->qfrc_smooth, index, nv);
  }

  // qacc_smooth = M \ qfrc_smooth
  mj_solveLD(d->qacc_smooth, d->qLD, d->qLDiagInv, nv, 1,
             m->M_rownnz, m->M_rowadr, m->M_colind, index);
}


// add up all non-constraint forces, compute qacc_smooth (0: all, 1: skip, 2: unconstrained)
static void fwdAcceleration(const mjModel* m, mjData* d, int skip_smooth) {
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nv;
  const int* index;

  // qfrc_smooth = qfrc_passive - qfrc_bias + qfrc_applied + qfrc_actuator
  if (!sleep_filter) {
    nv = m->nv;
    index = NULL;
    mju_sub(d->qfrc_smooth, d->qfrc_passive, d->qfrc_bias, nv);
    mju_addTo(d->qfrc_smooth, d->qfrc_applied, nv);
    mju_addTo(d->qfrc_smooth, d->qfrc_actuator, nv);
  } else {
    nv = d->nv_awake;
    index = d->dof_awake_ind;
    mju_subInd(d->qfrc_smooth, d->qfrc_passive, d->qfrc_bias, index, nv);
    mju_addToInd(d->qfrc_smooth, d->qfrc_applied, index, nv);
    mju_addToInd(d->qfrc_smooth, d->qfrc_actuator, index, nv);
  }

  // qfrc_smooth += project(xfrc_applied)
  mj_xfrcAccumulate(m, d, d->qfrc_smooth);

  // implicit effective metric (built in mj_fwdPosition): the smooth acceleration is that of
  // the linearly-implicit dynamics, (M + K)*qacc_smooth = qfrc_smooth + c, so the constraint
  // solver, the no-constraint shortcut and the warmstart all see one consistent metric.
  if (d->efm_active) {
    if (skip_smooth == 1) {
      if (!sleep_filter) {
        mju_zero(d->qacc_smooth, nv);
      } else {
        for (int i=0; i < nv; i++) {
          d->qacc_smooth[index[i]] = 0;
        }
      }
      if (d->threadpool) {
        mj_effEnsureConK(d);
      }
      return;
    }
    if (skip_smooth == 2) {
      mj_effSolveUnconstrained(m, d, d->qacc_smooth);
      return;
    }
  }

  solveSmoothAcc(m, d, sleep_filter, index, nv);
}


// add up all non-constraint forces, compute qacc_smooth
void mj_fwdAcceleration(const mjModel* m, mjData* d) {
  fwdAcceleration(m, d, /*skip_smooth=*/0);
}


// update efc_state, efc_force, and cost for warmstart evaluation (island < 0: global efc arrays)
static void warmstartConstraintUpdate(const mjModel* m, mjData* d, int island, const mjtNum* jar,
                                      mjtNum cost[1]) {
  int ne, nf, nefc;
  const mjtNum *D, *R, *floss;
  const int *type, *id;
  int* state;
  mjtNum* force;
  if (island < 0) {
    ne    = d->ne;
    nf    = d->nf;
    nefc  = d->nefc;
    D     = d->efc_D;
    R     = d->efc_R;
    floss = d->efc_frictionloss;
    type  = d->efc_type;
    id    = d->efc_id;
    state = d->efc_state;
    force = d->efc_force;
  } else {
    int adr = d->island_iefcadr[island];
    ne    = d->island_ne[island];
    nf    = d->island_nf[island];
    nefc  = d->island_nefc[island];
    D     = d->iefc_D + adr;
    R     = d->iefc_R + adr;
    floss = d->iefc_frictionloss + adr;
    type  = d->iefc_type + adr;
    id    = d->iefc_id + adr;
    state = d->iefc_state + adr;
    force = d->iefc_force + adr;
  }
  if (m->ncap) {
    mj_constraintUpdateCapstan(ne, nf, nefc, D, R, floss, jar, type, id, d->contact,
                               m->cap_tendonid, d->cap_beta, d->cap_weight, d->ten_tref,
                               state, force, cost);
  } else {
    mj_constraintUpdate_impl(ne, nf, nefc, D, R, floss, jar, type, id, d->contact,
                             state, force, cost);
  }
}


// warmstart/init solver; flg_island selects per-island cost comparison when islands are active
static void warmstart(const mjModel* m, mjData* d, int flg_island, mjtSolver solver,
                      const mjSphSet* sph) {
  int nv = m->nv, nefc = d->nefc, nisland = d->nisland;

  // warmstart with best of (qacc_warmstart, qacc_smooth)
  if (!mjDISABLED(mjDSBL_WARMSTART)) {
    // use per-island path when nisland > 1 or unconstrained/sleeping dofs exist, so a single
    // awake island matches its multi-island cost and excludes unconstrained/sleeping dofs
    int per_island = flg_island && (nisland > 1 || d->nidof < nv);

    mj_markStack(d);
    mjtNum* jar = nefc ? mjSTACKALLOC(d, nefc, mjtNum) : NULL;

    // start with qacc = qacc_warmstart
    mju_copy(d->qacc, d->qacc_warmstart, nv);

    // compute jar(qacc_warmstart)
    if (nefc) {
      mj_mulJacVec(m, d, jar, d->qacc_warmstart);
      mju_subFrom(jar, d->efc_aref, nefc);
    }

    // update constraints and (for non-PGS) cost(qacc_warmstart);
    // qfrc_constraint is set by solver/dualFinish

    // PGS
    if (solver == mjSOL_PGS) {
      warmstartConstraintUpdate(m, d, /*island=*/-1, jar, NULL);

      // cost(force_warmstart)
      mjtNum* ARf = mjSTACKALLOC(d, nefc, mjtNum);
      if (mj_isSparse(m))
        mju_mulMatVecSparse(ARf, d->efc_AR, d->efc_force, nefc,
                            d->efc_AR_rownnz, d->efc_AR_rowadr,
                            d->efc_AR_colind, NULL);
      else {
        mju_mulMatVec(ARf, d->efc_AR, d->efc_force, nefc, nefc);
      }

      // use zero if better
      if (per_island) {
        for (int isl=0; isl < nisland; isl++) {
          int inefc = d->island_nefc[isl];
          if (!inefc) {
            continue;
          }
          const int* efclist = d->map_iefc2efc + d->island_iefcadr[isl];
          mjtNum fb = 0, fARf = 0;
          for (int k=0; k < inefc; k++) {
            int e = efclist[k];
            fb += d->efc_force[e] * d->efc_b[e];
            fARf += d->efc_force[e] * ARf[e];
          }
          if (fb + fARf/2 > 0) {
            mju_zeroInd(d->efc_force, efclist, inefc);
          }
        }
      } else {
        mjtNum PGS_warmstart = mju_dot(d->efc_force, d->efc_b, nefc);
        PGS_warmstart += mju_dot(d->efc_force, ARf, nefc)/2;
        if (PGS_warmstart > 0) {
          mju_zero(d->efc_force, nefc);
        }
      }
    }

    // non-PGS
    else {
      // add Gauss to cost(qacc_warmstart)
      mjtNum* da = mjSTACKALLOC(d, nv, mjtNum);
      mjtNum* Mda = mjSTACKALLOC(d, nv, mjtNum);
      mju_sub(da, d->qacc_warmstart, d->qacc_smooth, nv);
      if (per_island && d->efm_active && d->nidof < nv) {
        // keep unconstrained and sleeping dofs out of awake-island metric products
        mju_zeroInd(da, d->map_idof2dof + d->nidof, nv - d->nidof);
      }
      mj_mulM(m, d, Mda, da);
      if (d->efm_active) {
        mj_effMulAdd(m, d, Mda, da, /*flg_contact=*/1);
      }

      if (per_island) {
        // allocate after mj_effMulAdd so ijar does not stack on matrix-free metric scratch
        mjtNum* ijar = (nisland > 1 && nefc) ? mjSTACKALLOC(d, nefc, mjtNum) : NULL;
        for (int isl=0; isl < nisland; isl++) {
          int inefc = d->island_nefc[isl];
          int inv = d->island_nv[isl];
          const int* idof = d->map_idof2dof + d->island_idofadr[isl];
          int ingrid = (sph && sph->island_adr) ? sph->island_num[isl] : 0;
          int use_smooth = 1;
          if (inefc > 0 || ingrid) {
            mjtNum cost_warmstart = 0, cost_smooth = 0;
            if (inefc > 0) {
              if (nisland > 1) {
                const int* iefc = d->map_iefc2efc + d->island_iefcadr[isl];
                mju_gather(ijar, jar, iefc, inefc);
                warmstartConstraintUpdate(m, d, isl, ijar, &cost_warmstart);
                mju_gather(ijar, d->efc_b, iefc, inefc);
                warmstartConstraintUpdate(m, d, isl, ijar, &cost_smooth);
              } else {
                warmstartConstraintUpdate(m, d, /*island=*/-1, jar, &cost_warmstart);
                warmstartConstraintUpdate(m, d, /*island=*/-1, d->efc_b, &cost_smooth);
              }
            }
            if (ingrid) {
              const mjSphGrid* igrids = sph->grids + sph->island_adr[isl];
              cost_warmstart += mj_solPressureCost(m, d, igrids, ingrid, d->qacc_warmstart);
              cost_smooth += mj_solPressureCost(m, d, igrids, ingrid, d->qacc_smooth);
            }
            mjtNum gauss = 0;
            for (int k=0; k < inv; k++) {
              int dof = idof[k];
              gauss += da[dof] * Mda[dof];
            }
            cost_warmstart += gauss/2;
            use_smooth = (cost_warmstart > cost_smooth);
          }

          // use qacc_smooth if better (or for unconstrained non-fluid islands)
          if (use_smooth) {
            mju_copyInd(d->qacc, d->qacc_smooth, idof, inv);
          }
        }

        // keep efc_state populated; fwdConstraint only gathers it back under skip_smooth
        if (nefc && nisland > 1 && d->efc_state != d->iefc_state) {
          mju_gatherInt(d->efc_state, d->iefc_state, d->map_efc2iefc, nefc);
        }
      } else {
        mjtNum cost_warmstart = 0, cost_smooth = 0;
        if (nefc) {
          warmstartConstraintUpdate(m, d, /*island=*/-1, jar, &cost_warmstart);
          warmstartConstraintUpdate(m, d, /*island=*/-1, d->efc_b, &cost_smooth);
        }
        cost_warmstart += mju_dot(da, Mda, nv)/2;
        if (sph && sph->ngrid) {
          cost_warmstart += mj_solPressureCost(m, d, sph->grids, sph->ngrid, d->qacc_warmstart);
          cost_smooth += mj_solPressureCost(m, d, sph->grids, sph->ngrid, d->qacc_smooth);
        }

        // use qacc_smooth if better
        if (cost_warmstart > cost_smooth) {
          mju_copy(d->qacc, d->qacc_smooth, nv);
        }
      }
    }

    // have island structure: unconstrained qacc = qacc_smooth
    if (d->nisland > 0) {
      // loop over unconstrained dofs in map_idof2dof[nidof, nv)
      for (int i=d->nidof; i < nv; i++) {
        int dof = d->map_idof2dof[i];
        d->qacc[dof] = d->qacc_smooth[dof];
      }
    }

    mj_freeStack(d);
  }

  // coldstart with qacc = qacc_smooth, efc_force = 0
  else {
    mju_copy(d->qacc, d->qacc_smooth, nv);
    if (nefc) {
      mju_zero(d->efc_force, nefc);
    }
  }
}


// per-island solver dispatch arguments
typedef struct {
  int skip_smooth;
  mjtSolver solver;
  const mjSphSet* sph;
} solveIslandArg;


// mju_dispatch callback: solve one island
static void solveIslandTask(const mjModel* m, mjData* d, void* arg, int thread_id, int island) {
  const solveIslandArg* a = (const solveIslandArg*)arg;
  int flg_skip = a->skip_smooth && d->island_nefc[island] > 0;
  int ingrid = (a->sph && a->sph->island_adr) ? a->sph->island_num[island] : 0;
  if (ingrid) {
    mj_solCG_island(m, d, island, m->opt.iterations, flg_skip,
                    a->sph->grids + a->sph->island_adr[island], ingrid);
  } else if (a->solver == mjSOL_NEWTON) {
    mj_solNewton_island(m, d, island, m->opt.iterations, flg_skip);
  } else if (a->solver == mjSOL_CG) {
    mj_solCG_island(m, d, island, m->opt.iterations, flg_skip, NULL, 0);
  } else {
    mj_solPGS_island(m, d, island, m->opt.iterations);
  }
}


// discrete: reinstate the free-body gyroscopic derivative for decoupled standalone free
// bodies, re-solving their rows of qacc against the local unsymmetric metric. Guarded by
// mjd_freeGyroJoints: no constraint Jacobian support and no off-diagonal metric coupling
// on the 6 dofs, so the overwrite leaves all other rows and the constraint solution intact
static void discreteGyro(const mjModel* m, mjData* d) {
  if (m->opt.integrator != mjINT_DISCRETE || !d->efm_active || !m->ntree) {
    return;
  }

  mj_markStack(d);
  int* jnts = mjSTACKALLOC(d, m->ntree, int);
  int njnt = mjd_freeGyroJoints(m, d, jnts);
  for (int k=0; k < njnt; k++) {
    int j = jnts[k];
    mjtNum A[36], rhs[6], x[6];

    // skip if the joint cannot take the decoupled local treatment
    if (!mjd_freeMhat(m, d, j, m->opt.timestep, A, /*flg_discrete=*/1)) {
      continue;
    }

    // rhs = qfrc_smooth + smooth-force shifts
    int adr = m->jnt_dofadr[j];
    mju_add(rhs, d->qfrc_smooth + adr, d->efm_c + adr, 6);
    if (d->efm_ca) {
      mju_addTo(rhs, d->efm_ca + adr, 6);
    }

    // overwrite the joint's rows of qacc with the local solve
    int pivot[6];
    if (mju_factorLU6(A, pivot)) {
      mju_solveLU6(x, A, rhs, pivot);
      mju_copy(d->qacc + adr, x, 6);
    }
  }
  mj_freeStack(d);
}


// minimum residual constraints (nefc - max_island_efc) to dispatch island solves in parallel
enum { mjMIN_PARALLEL_ISLAND_EFC = 128 };


// return 1 if island solves have enough balanced work to dispatch across threads
static int shouldParallelSolve(const mjData* d, int nisland, int nefc) {
  if (!d->threadpool || nisland < 2) {
    return 0;
  }

  int max_efc = 0;
  const int* island_nefc = d->island_nefc;
  for (int i=0; i < nisland; i++) {
    if (island_nefc[i] > max_efc) {
      max_efc = island_nefc[i];
    }
  }

  // skip dispatch if work outside the largest island is small, or if one island dominates (> 75%)
  int rem_efc = nefc - max_efc;
  return rem_efc >= mjMIN_PARALLEL_ISLAND_EFC && 4*(size_t)rem_efc >= (size_t)nefc;
}


// dispatch island constraint solves across threads or run serially on the main thread
static void dispatchIslands(const mjModel* m, mjData* d, int nisland, int nefc,
                            solveIslandArg* arg) {
  if (shouldParallelSolve(d, nisland, nefc)) {
    mju_dispatch(m, d, solveIslandTask, arg, nisland);
  } else {
    for (int island=0; island < nisland; island++) {
      solveIslandTask(m, d, arg, 0, island);
    }
  }
}


// refresh start-of-step capstan reference tension in d->ten_tref
void mj_capstanRefreshTref(const mjModel* m, mjData* d) {
  if (!m->ncap) {
    return;
  }

  int ntendon = m->ntendon;
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  mjtNum* ten_f = d->ten_tref;
  mju_zero(ten_f, ntendon);

  // accumulate tendon-transmission actuator forces (signed, negative = pulling)
  if (!mjDISABLED(mjDSBL_ACTUATION)) {
    for (int a=0; a < m->nactuator; a++) {
      if (m->actuator_trntype[a] == mjTRN_TENDON) {
        if (mj_actuatorDisabled(m, a)) {
          continue;
        }
        int t = m->actuator_trnid[2*a];
        if (m->tendon_capnum[t] > 0) {
          if (sleep_filter && mj_tendonSleepState(m, d, t) == mjS_ASLEEP) {
            continue;
          }
          int out = m->actuator_outadr[a];
          ten_f[t] += d->actuator_force[out] * m->actuator_gear[6*out];
        }
      }
    }
  }

  // add smooth spring + damper (direct -T for cables avoids -S + (S - T) cancellation), gate at 0
  for (int t=0; t < ntendon; t++) {
    if (m->tendon_capnum[t] > 0) {
      if (sleep_filter && mj_tendonSleepState(m, d, t) == mjS_ASLEEP) {
        ten_f[t] = 0;
        continue;
      }
      mjtNum val;
      if (mj_tendonCable(m, d, t, &val, NULL, NULL, NULL, NULL)) {
        val = -(ten_f[t] + val);
      } else {
        mjtNum frc_spring, frc_damper;
        mj_tendonSpringDamper(m, d, t, &frc_spring, &frc_damper);
        val = -(ten_f[t] + frc_spring + frc_damper);
      }
      ten_f[t] = (val > 0 && isfinite(val)) ? val : 0;
    }
  }
}


// compute efc_b, efc_force, qfrc_constraint; update qacc
static void fwdConstraint(const mjModel* m, mjData* d, mjtSolver solver, int flg_island,
                          int skip_smooth) {
  TM_START;
  int nv = m->nv, nefc = d->nefc, nisland = d->nisland, nidof;

  // always clear qfrc_constraint and refresh capstan reference tension
  mju_zero(d->qfrc_constraint, nv);
  mj_capstanRefreshTref(m, d);

  // prepare read-only matrix-free SPH pressure grids on stack when active
  int pressure_active = 0;
  mjSphSet sph = {0, NULL, NULL, NULL};
  if (mj_hasFlexPressure(m) && !mjDISABLED(mjDSBL_CONSTRAINT) && m->opt.timestep > mjMINVAL) {
    mj_markStack(d);
    pressure_active = mj_sphPrepare(m, d, &sph);
    if (!pressure_active) {
      mj_freeStack(d);
    }
  }

  // no constraints (and no active pressure pairs): copy unconstrained acc, clear forces, return
  // (with the effective metric active, qacc_smooth is already the implicit answer)
  if (!nefc && !pressure_active) {
    mju_copy(d->qacc, d->qacc_smooth, nv);
    mju_zeroInt(d->solver_niter, mjNISLAND);
    discreteGyro(m, d);
    TM_END(mjTIMER_CONSTRAINT);
    return;
  }

  // check for invalid solver type
  if (solver != mjSOL_PGS && solver != mjSOL_CG && solver != mjSOL_NEWTON) {
    if (pressure_active) {
      mj_freeStack(d);
    }
    mju_error("mj_fwdConstraint: unknown solver type %d", (int)solver);
  }

  // reject unsupported solver options at runtime if opt was mutated after compile
  if (pressure_active) {
    if (solver == mjSOL_PGS) {
      mj_freeStack(d);
      mjERROR("fluid restdensity is not supported with PGS solver (use CG or Newton)");
    }
    if (m->opt.noslip_iterations > 0 && !mjENABLED(mjENBL_PRIMALNOSLIP)) {
      mj_freeStack(d);
      mjERROR("fluid restdensity is not supported with dual noslip (enable primalnoslip)");
    }
    if (mj_isIPC(m)) {
      mj_freeStack(d);
      mjERROR("fluid restdensity is not supported with IPC");
    }
  }

  // check if islands are supported: IPC solves its subproblem monolithically, and so does CG
  // when the step holds the sparse flex factor (mj_effCGMonolithic)
  int islands_supported = flg_island && nisland > 0 && !mj_isIPC(m) &&
                          !mj_effCGMonolithic(m, d, solver);
  if (pressure_active && islands_supported && !sph.island_adr) {
    islands_supported = 0;
  }
  if (pressure_active && !islands_supported && solver == mjSOL_NEWTON) {
    mj_freeStack(d);
    mjERROR("fluid restdensity requires islands when using Newton solver (use CG or enable islands)");
  }

  // refresh load-dependent actuator-efficiency friction bounds and apply translated-box shift
  int ne = d->ne, nf = d->nf;
  int has_eff = m->flg_efficiency && nf > 0 && !mjDISABLED(mjDSBL_FRICTIONLOSS);
  int has_shift = 0;
  mjtNum *eff_shift = NULL, *qfrc_shift = NULL;
  mjtNum *save_qfrc_smooth = NULL, *save_qacc_smooth = NULL, *save_aref = NULL;
  if (has_eff) {
    mj_markStack(d);
    eff_shift = mjSTACKALLOC(d, nf, mjtNum);
    has_shift = mj_efficiencyRefresh(m, d, eff_shift);

    // gather refreshed efc_frictionloss before primal warmstart unless the buffers alias
    if (islands_supported && solver != mjSOL_PGS && d->iefc_frictionloss != d->efc_frictionloss) {
      mju_gather(d->iefc_frictionloss, d->efc_frictionloss, d->map_iefc2efc, nefc);
    }

    if (has_shift) {
      qfrc_shift = mjSTACKALLOC(d, nv, mjtNum);
      save_qfrc_smooth = mjSTACKALLOC(d, nv, mjtNum);
      save_aref = mjSTACKALLOC(d, nf, mjtNum);
      mju_copy(save_qfrc_smooth, d->qfrc_smooth, nv);
      mju_copy(save_aref, d->efc_aref + ne, nf);

      // shift smooth force by -J'*shift and aref by +R*shift (keeps zero-force point at r = 0)
      mju_zero(qfrc_shift, nv);
      mj_efficiencyAddJacT(m, d, qfrc_shift, eff_shift, 1);
      mju_subFrom(d->qfrc_smooth, qfrc_shift, nv);
      for (int k=0; k < nf; k++) {
        d->efc_aref[ne+k] += d->efc_R[ne+k] * eff_shift[k];
      }

      // recompute shifted qacc_smooth when consumed (skip_smooth only reads unconstrained DOFs,
      // which carry no friction rows and therefore zero shift)
      if (!skip_smooth) {
        int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < nv;
        int nv_solve = sleep_filter ? d->nv_awake : nv;
        const int* index = sleep_filter ? d->dof_awake_ind : NULL;
        save_qacc_smooth = mjSTACKALLOC(d, nv, mjtNum);
        mju_copy(save_qacc_smooth, d->qacc_smooth, nv);
        solveSmoothAcc(m, d, sleep_filter, index, nv_solve);
      }
    }
  }

  // when qacc_smooth was skipped (constrained discrete Newton/CG), zero efc_b and start
  // constrained DOFs from qacc_warmstart; under mode 2, copy solved qacc_smooth onto awake
  // unconstrained tail DOFs (sleeping DOFs stay at zero)
  if (skip_smooth) {
    if (nefc) {
      mju_zero(d->efc_b, nefc);
    }
    mju_copy(d->qacc, d->qacc_warmstart, nv);
    if (d->nisland > 0 && d->nidof < nv) {
      if (skip_smooth == 2) {
        int sleep_on = mjENABLED(mjENBL_SLEEP);
        for (int i=d->nidof; i < nv; i++) {
          int dof = d->map_idof2dof[i];
          d->qacc[dof] = (sleep_on && !d->tree_awake[m->dof_treeid[dof]])
                         ? 0 : d->qacc_smooth[dof];
        }
      } else if (mjENABLED(mjENBL_SLEEP)) {
        for (int i=d->nidof; i < nv; i++) {
          d->qacc[d->map_idof2dof[i]] = 0;
        }
      }
    }
  } else {
    // compute efc_b = J*qacc_smooth - aref
    if (nefc) {
      mj_mulJacVec(m, d, d->efc_b, d->qacc_smooth);
      mju_subFrom(d->efc_b, d->efc_aref, nefc);
    }

    // warmstart solver
    warmstart(m, d, islands_supported, solver, pressure_active ? &sph : NULL);
  }
  mju_zeroInt(d->solver_niter, mjNISLAND);

  // run solver over constraint islands
  if (islands_supported) {
    solveIslandArg iarg = {skip_smooth, solver, pressure_active ? &sph : NULL};
    switch ((mjtSolver) solver) {
    case mjSOL_PGS:
      dispatchIslands(m, d, nisland, nefc, &iarg);
      break;

    case mjSOL_CG:
    case mjSOL_NEWTON:
      // copy inputs to islands (vel+acc deps, pos-dependent already copied in mj_island)
      nidof = d->nidof;
      if (nisland == 1 && nidof == nv) {
        mju_copy(d->ifrc_smooth,     d->qfrc_smooth,     nv);
        if (skip_smooth == 1) {
          mju_zero(d->iacc_smooth,   nv);
        } else {
          mju_copy(d->iacc_smooth,   d->qacc_smooth,     nv);
        }
        mju_copy(d->iacc,            d->qacc,            nv);
      } else {
        mju_gather(d->ifrc_smooth,     d->qfrc_smooth,     d->map_idof2dof, nidof);
        if (skip_smooth == 1) {
          mju_zero(d->iacc_smooth,   nidof);
        } else {
          mju_gather(d->iacc_smooth,   d->qacc_smooth,     d->map_idof2dof, nidof);
        }
        mju_gather(d->iacc,            d->qacc,            d->map_idof2dof, nidof);
      }

      // gather efc_aref unless single-island aliasing shares the buffer
      if (nefc && d->iefc_aref != d->efc_aref) {
        mju_gather(d->iefc_aref,       d->efc_aref,        d->map_iefc2efc, nefc);
      }

      dispatchIslands(m, d, nisland, nefc, &iarg);

      // copy back solver outputs (scatter dofs since ni <= nv)
      if (nisland == 1 && nidof == nv) {
        mju_copy(d->qacc,            d->iacc,            nv);
        mju_copy(d->qfrc_constraint, d->ifrc_constraint, nv);
      } else {
        mju_scatter(d->qacc,            d->iacc,            d->map_idof2dof, nidof);
        mju_scatter(d->qfrc_constraint, d->ifrc_constraint, d->map_idof2dof, nidof);
      }

      // gather efc_force unless single-island aliasing shares the buffer
      if (nefc && d->efc_force != d->iefc_force) {
        mju_gather(d->efc_force, d->iefc_force, d->map_efc2iefc, nefc);
      }
      if (nefc && skip_smooth && d->efc_state != d->iefc_state) {
        mju_gatherInt(d->efc_state, d->iefc_state, d->map_efc2iefc, nefc);
      }
      break;
    }

    // run dual noslip solver per island if enabled (with mjENBL_PRIMALNOSLIP, Newton/CG handle
    // noslip inside mj_solPrimal)
    if (m->opt.noslip_iterations > 0 && (solver == mjSOL_PGS || !mjENABLED(mjENBL_PRIMALNOSLIP))) {
      // exclude the R*shift aref offset because noslip sets R = 0
      if (has_shift) {
        for (int k=0; k < nf; k++) {
          d->efc_b[ne+k] += d->efc_R[ne+k] * eff_shift[k];
        }
      }
      for (int island=0; island < nisland; island++) {
        mj_solNoSlip_island(m, d, island, m->opt.noslip_iterations);
      }
    }
  }

  // run solver over all constraints (monolithic)
  else {
    if (pressure_active) {
      mj_solCG(m, d, m->opt.iterations, skip_smooth, sph.grids, sph.ngrid);
    } else {
      switch ((mjtSolver) solver) {
      case mjSOL_PGS:                     // PGS
        mj_solPGS(m, d, m->opt.iterations);
        break;

      case mjSOL_CG:                      // CG
        mj_solCG(m, d, m->opt.iterations, skip_smooth, NULL, 0);
        break;

      case mjSOL_NEWTON:                  // Newton
        mj_solNewton(m, d, m->opt.iterations, skip_smooth);
        break;
      }
    }

    // run dual noslip solver if enabled (with mjENBL_PRIMALNOSLIP, Newton/CG handle noslip inside
    // mj_solPrimal)
    if (m->opt.noslip_iterations > 0 && (solver == mjSOL_PGS || !mjENABLED(mjENBL_PRIMALNOSLIP))) {
      // exclude the R*shift aref offset because noslip sets R = 0
      if (has_shift) {
        for (int k=0; k < nf; k++) {
          d->efc_b[ne+k] += d->efc_R[ne+k] * eff_shift[k];
        }
      }
      mj_solNoSlip(m, d, m->opt.noslip_iterations);
    }
  }

  // restore unshifted smooth/reference fields and map efc_force back to physical friction force
  if (has_shift) {
    mju_copy(d->qfrc_smooth, save_qfrc_smooth, nv);
    mju_copy(d->efc_aref + ne, save_aref, nf);
    if (!skip_smooth) {
      mju_copy(d->qacc_smooth, save_qacc_smooth, nv);
      mj_mulJacVec(m, d, d->efc_b, d->qacc_smooth);
      mju_subFrom(d->efc_b, d->efc_aref, nefc);
    }
    mju_subFrom(d->efc_force + ne, eff_shift, nf);
    if (!mj_isDual(m)) {
      mju_subFrom(d->qfrc_constraint, qfrc_shift, nv);
    }
  }
  if (has_eff) {
    mj_freeStack(d);
  }

  // dual solvers: map efc_force to joint space (always monolithic)
  if (!pressure_active && mj_isDual(m)) {
    mj_dualFinish(m, d);
  }

  if (pressure_active) {
    mj_freeStack(d);
  }

  discreteGyro(m, d);
  TM_END(mjTIMER_CONSTRAINT);
}


// forward constraint solve, using the model's own solver and island policy
static void fwdConstraintChecked(const mjModel* m, mjData* d, int skip_smooth) {
  fwdConstraint(m, d, (mjtSolver)m->opt.solver, !mjDISABLED(mjDSBL_ISLAND), skip_smooth);
}


// forward constraint
void mj_fwdConstraint(const mjModel* m, mjData* d) {
  fwdConstraintChecked(m, d, /*skip_smooth=*/0);
}


// forward constraint with explicit skip_smooth policy
void mj_fwdConstraintSkip(const mjModel* m, mjData* d, int skip_smooth) {
  fwdConstraintChecked(m, d, skip_smooth);
}


//-------------------------- state advancement and integration -------------------------------------

// return 1 if sensor i is due for delayed history insertion at d->time
static int isDelayedSensorDue(const mjModel* m, const mjData* d, int i) {
  if (m->sensor_history[2*i] == 0 || m->sensor_delay[i] <= 0) {
    return 0;
  }
  mjtNum interval = m->sensor_interval[2*i];
  return interval <= 0 || d->history[m->sensor_historyadr[i]] + interval <= d->time;
}


// the work every integrator does at the pre-step state before it writes the new one: history
// buffers, activations, sleep
//   act_dot: activation derivatives
//   sensordata_delay: optional pre-evaluated values for due delayed sensors (NULL to compute here)
static void advanceStart(const mjModel* m, mjData* d, const mjtNum* act_dot,
                         const mjtNum* sensordata_delay) {
  int nactuator = m->nactuator, nsensor = m->nsensor;

  // advance history buffers
  if (m->nhistory > 0) {
    // advance ctrl history buffers
    for (int i = 0; i < nactuator; i++) {
      int nsample = m->actuator_history[2*i];
      if (nsample == 0) continue;

      // get history buffer pointer and insert ctrl at current time
      int dim = m->actuator_ctrlnum[i];
      mjtNum* buf = d->history + m->actuator_historyadr[i];
      mjtNum* slot = mju_historyInsert(buf, nsample, dim, d->time);
      mju_copy(slot, d->ctrl + m->actuator_ctrladr[i], dim);
    }

    // advance sensor history buffers
    const mjtNum* delay_ptr = sensordata_delay;
    for (int i = 0; i < nsensor; i++) {
      int nsample = m->sensor_history[2*i];
      if (nsample == 0) continue;

      // get history buffer parameters
      int dim = m->sensor_dim[i];
      mjtNum* buf = d->history + m->sensor_historyadr[i];
      mjtNum delay = m->sensor_delay[i];
      mjtNum interval = m->sensor_interval[2*i];

      // interval mode: skip until the next scheduled tick (negated <= preserves NaN skip)
      if (interval > 0) {
        if (!(buf[0] + interval <= d->time)) {
          continue;
        }
        buf[0] += interval;  // advance by exact interval (continuous time)
      }

      mjtNum* slot = mju_historyInsert(buf, nsample, dim, d->time);

      // delayed sensor: copy pre-evaluated value (matches isDelayedSensorDue) or compute now
      if (delay > 0) {
        if (delay_ptr) {
          mju_copy(slot, delay_ptr, dim);
          delay_ptr += dim;
        } else {
          mj_computeSensor(m, d, i, slot);
        }
      }

      // undelayed sensor: copy from sensordata (already computed)
      else {
        mju_copy(slot, d->sensordata + m->sensor_adr[i], dim);
      }
    }
  }

  // advance activations
  if (m->na && !mjDISABLED(mjDSBL_ACTUATION)) {
    for (int i=0; i < nactuator; i++) {
      int actadr = m->actuator_actadr[i];
      int actadr_end = actadr + m->actuator_actnum[i];
      for (int j=actadr; j < actadr_end; j++) {
        // if disabled, set act_dot to 0
        d->act[j] = mj_nextActivation(m, d, i, j, mj_actuatorDisabled(m, i) ? 0 : act_dot[j]);
      }
    }

    // rotational setpoints stored in act: replace with an equivalent bounded representative,
    // like the actrange clamp in mj_nextActivation above, a projection applied at integration time
    for (int i=0; i < nactuator; i++) {
      mjtDyn dyntype = m->actuator_dyntype[i];
      if (dyntype != mjDYN_INTEGRATOR && dyntype != mjDYN_FILTER &&
          dyntype != mjDYN_FILTEREXACT) {
        continue;
      }

      // per-axis servo: wrap act to the representative nearest the length
      mjtNum period = wrapPeriod(m, i);
      if (period > 0) {
        int adr = m->actuator_actadr[i] + m->actuator_actnum[i] - 1;
        d->act[adr] = wrapSetpoint(d->act[adr], d->actuator_length[m->actuator_outadr[i]], period);
      }

      // SO3 servo: re-anchor the act setpoint to the canonical representative
      else if (m->actuator_gaintype[i] == mjGAIN_SO3) {
        int adr = m->actuator_actadr[i];
        const mjtNum pi = mjPI;
        mjtNum angle = mju_norm3(d->act + adr);
        if (angle > pi) {
          mjtNum scale = (angle - 2*pi*mju_round(angle/(2*pi))) / angle;
          for (int k=0; k < 3; k++) {
            d->act[adr+k] *= scale;
          }
        }
      }
    }
  }

  // put islands to sleep according to velocity tolerance
  if (mj_sleep(m, d)) {
    // if any trees put to sleep (qvel set to 0), recompute all velocity-dependent quantities
    mj_forwardSkip(m, d, mjSTAGE_POS, 0);

    // clear accelerations after mj_forwardSkip (keep sensors at the no-sleep mj_forward reading)
    for (int i=0; i < m->ntree; i++) {
      if (d->tree_asleep[i] >= 0 && d->tree_awake[i]) {
        int adr = m->tree_dofadr[i];
        int num = m->tree_dofnum[i];
        mju_zero(d->qacc+adr, num);
        mju_zero(d->qacc_smooth+adr, num);
      }
    }
    d->flg_rnepost = 0;

    // update sleep indices
    mj_updateSleep(m, d);
  }
}


// Gram determinant and optional gradient for 6 squared edge lengths in mj_stretchEdges[1] order
static mjtNum gramDet3D(mjtNum grad[6], const mjtNum q[6]) {
  mjtNum a = q[0], b = q[2], c = q[4];
  mjtNum d = (q[0] + q[2] - q[1])/2;
  mjtNum e = (q[0] + q[4] - q[5])/2;
  mjtNum f = (q[2] + q[4] - q[3])/2;
  mjtNum c0 = b*c - f*f, c1 = a*c - e*e, c2 = a*b - d*d;
  mjtNum c3 = e*f - c*d, c4 = d*f - b*e, c5 = d*e - a*f;
  if (grad) {
    grad[0] = c0 + c3 + c4;
    grad[1] = -c3;
    grad[2] = c1 + c3 + c5;
    grad[3] = -c5;
    grad[4] = c2 + c4 + c5;
    grad[5] = -c4;
  }
  return a*c0 + d*c3 + e*c4;
}


// the work every integrator does after it wrote the new state: time, plugin states, plastic springs
static void advanceFinish(const mjModel* m, mjData* d, const mjtNum* qvel) {
  // advance time
  d->time += m->opt.timestep;

  // advance plugin states
  if (m->nplugin) {
    const int nslot = mjp_pluginCount();
    for (int i = 0; i < m->nplugin; ++i) {
      const int slot = m->plugin[i];
      const mjpPlugin* plugin = mjp_getPluginAtSlotUnsafe(slot, nslot);
      if (!plugin) {
        mjERROR("invalid plugin slot: %d", slot);
      }
      if (plugin->advance) {
        plugin->advance(m, d, i);
      }
    }
  }

  // carry the twist reference of 1D rods to the configuration of this step
  if (m->nplastic) {
    int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
    for (int f = 0; f < m->nflex; f++) {
      if (m->flex_dim[f] != 1 || m->flex_plasticadr[f] < 0 || !mj_rodHasTwist(m, f)) {
        continue;
      }
      if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
        continue;
      }
      mj_rodChain(m, d, f, NULL, NULL, NULL, NULL, NULL, NULL, d->plastic + m->flex_plasticadr[f]);
    }
  }

  // advance plastic spring references (return mapping)
  if (m->nplastic && !mjDISABLED(mjDSBL_SPRING)) {
    int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;

    // joints
    for (int j = 0; j < m->njnt; j++) {
      if (m->jnt_plasticadr[j] < 0) {
        continue;
      }
      if (sleep_filter && d->body_awake[m->jnt_bodyid[j]] != mjS_AWAKE) {
        continue;
      }
      mjtNum* qspring = d->plastic + m->jnt_plasticadr[j];
      int padr = m->jnt_qposadr[j];
      mjtNum yield = mju_max(0, m->jnt_springyield[j]);

      mjtJoint type = (mjtJoint) m->jnt_type[j];
      if (type == mjJNT_SLIDE || type == mjJNT_HINGE) {
        mjtNum x = d->qpos[padr] - qspring[0];
        if (x > yield) {
          qspring[0] = d->qpos[padr] - yield;
        } else if (x < -yield) {
          qspring[0] = d->qpos[padr] + yield;
        }
      } else if (type == mjJNT_BALL) {
        mjtNum dif[3], quat[4];
        mju_copy4(quat, d->qpos + padr);
        mju_normalize4(quat);
        mju_subQuat(dif, quat, qspring);
        mjtNum r = mju_norm3(dif);
        if (r > yield) {
          mju_quatIntegrate(qspring, dif, (r - yield) / r);
          mju_normalize4(qspring);
        }
      }
    }

    // tendons
    for (int i = 0; i < m->ntendon; i++) {
      if (m->tendon_plasticadr[i] < 0) {
        continue;
      }
      if (sleep_filter && mj_tendonSleepState(m, d, i) != mjS_AWAKE) {
        continue;
      }
      mjtNum* lengthspring = d->plastic + m->tendon_plasticadr[i];
      mjtNum yield = mju_max(0, m->tendon_springyield[i]);
      mjtNum L_next = 0;

      int adr = m->tendon_adr[i];
      if (m->wrap_type[adr] == mjWRAP_JOINT) {
        int num = m->tendon_num[i];
        for (int j = 0; j < num; j++) {
          int jntid = m->wrap_objid[adr+j];
          L_next += m->wrap_prm[adr+j] * d->qpos[m->jnt_qposadr[jntid]];
        }
      } else {
        int rownnz = m->ten_J_rownnz[i];
        int rowadr = m->ten_J_rowadr[i];
        L_next = d->ten_length[i] + m->opt.timestep *
                 mju_dotSparse(d->ten_J + rowadr, qvel, rownnz, m->ten_J_colind + rowadr);
      }

      mjtNum lower = lengthspring[0];
      mjtNum upper = lengthspring[1];
      mjtNum x = (L_next > upper) ? L_next - upper : (L_next < lower) ? L_next - lower : 0;
      if (x > yield) {
        mjtNum delta = x - yield;
        if (lower != 0 || upper <= 0) {
          lengthspring[0] += delta;
        }
        lengthspring[1] += delta;
      } else if (x < -yield) {
        mjtNum delta = x + yield;
        lengthspring[0] += delta;
        lengthspring[1] += delta;
      }
    }

    // flexes
    for (int f = 0; f < m->nflex; f++) {
      if (m->flex_plasticadr[f] < 0) {
        continue;
      }
      if (sleep_filter && mj_sleepState(m, d, mjOBJ_FLEX, f) != mjS_AWAKE) {
        continue;
      }

      mjtNum yield = mju_max(0, m->flex_yield[2*f]);
      mjtNum yield_bend = mju_max(0, m->flex_yield[2*f + 1]);
      int mode = m->flex_plasticmode[f];  // 1: bending, 2: stretching
      mjtNum* plastic = d->plastic + m->flex_plasticadr[f];

      // volumetric interpolated flex: cell-center corotational strain return mapping
      if (m->flex_interp[f] > 0) {
        if (m->flex_edgeequality[f] == 3 || !mj_flexHasStiffness(m, f)) {
          continue;
        }
        int order = m->flex_interp[f];
        int cx = m->flex_cellnum[3*f + 0];
        int cy = m->flex_cellnum[3*f + 1];
        int cz = m->flex_cellnum[3*f + 2];
        int npe = (order + 1) * (order + 1) * (order + 1);
        int nelem_fe = cx * cy * cz;
        int nodenum = m->flex_nodenum[f];
        int nstart = m->flex_nodeadr[f];
        const int* bodyid = m->flex_nodebodyid + nstart;
        const mjtNum* xpos0 = m->flex_node0 + 3 * nstart;
        const mjtNum* k = m->flex_stiffness + m->flex_stiffnessadr[f];

        mj_markStack(d);
        mjtNum* xpos_g = mjSTACKALLOC(d, 3 * nodenum, mjtNum);
        mjtNum* xpos_e = mjSTACKALLOC(d, 3 * npe, mjtNum);
        mjtNum* xpos0_e = mjSTACKALLOC(d, 3 * npe, mjtNum);
        mjtNum* displ_e = mjSTACKALLOC(d, 3 * npe, mjtNum);

        for (int i = 0; i < nodenum; i++) {
          int bid = bodyid[i];
          if (bid < 0) {
            mju_zero3(xpos_g + 3*i);
            continue;
          }
          if (m->flex_centered[f] ||
              (m->flex_node[3*(i + nstart) + 0] == 0 &&
               m->flex_node[3*(i + nstart) + 1] == 0 &&
               m->flex_node[3*(i + nstart) + 2] == 0)) {
            mju_copy3(xpos_g + 3*i, d->xpos + 3*bid);
          } else {
            mju_mulMatVec3(xpos_g + 3*i, d->xmat + 9*bid, m->flex_node + 3*(i + nstart));
            mju_addTo3(xpos_g + 3*i, d->xpos + 3*bid);
          }
          int body = m->body_weldid[bid];
          if (!m->body_dofnum[body]) {
            continue;
          }
          int da = m->body_dofadr[body];
          mjtNum vnode[3] = {0, 0, 0};
          if (m->body_simple[body] == 2) {
            for (int j = 0; j < m->body_dofnum[body]; j++) {
              mju_addToScl3(vnode, d->cdof + 6*(da + j) + 3, qvel[da + j]);
            }
          } else {
            mjtNum offset[3];
            mju_sub3(offset, xpos_g + 3*i, d->subtree_com + 3*m->body_rootid[body]);
            for (int j = da + m->body_dofnum[body] - 1; j >= 0; j = m->dof_parentid[j]) {
              mjtNum column[3];
              mji_cross(column, d->cdof + 6*j, offset);
              mju_addTo3(column, d->cdof + 6*j + 3);
              mju_addToScl3(vnode, column, qvel[j]);
            }
          }
          mju_addToScl3(xpos_g + 3*i, vnode, m->opt.timestep);
        }

        for (int fe = 0; fe < nelem_fe; fe++) {
          const mjtNum* k_elem = k + fe * 3*npe * 3*npe;
          if (k_elem[0] == 0) {
            continue;
          }

          mjtNum quat[4];
          int ci = fe / (cy * cz);
          int cj = (fe / cz) % cy;
          int ck = fe % cz;
          mju_flexGatherCellState(order, cy, cz, ci, cj, ck, xpos_g, NULL,
                                  xpos0, xpos_e, NULL, xpos0_e, NULL, quat);

          for (int n = 0; n < npe; n++) {
            mju_rotVecQuat(xpos_e + 3*n, xpos_e + 3*n, quat);
            mju_sub3(displ_e + 3*n, xpos_e + 3*n, xpos0_e + 3*n);
          }

          mjtNum dx = xpos0_e[3*(npe - 1) + 0] - xpos0_e[0];
          mjtNum dy = xpos0_e[3*(npe - 1) + 1] - xpos0_e[1];
          mjtNum dz = xpos0_e[3*(npe - 1) + 2] - xpos0_e[2];
          if (dx <= mjMINVAL || dy <= mjMINVAL || dz <= mjMINVAL) {
            continue;
          }
          mjtNum p_center[3] = {0.5, 0.5, 0.5};
          mjtNum grad_d[9];
          mju_defGradient(grad_d, p_center, displ_e, order);
          mjtNum* sp = plastic + 6 * fe;
          mjtNum e_el[6] = {
            grad_d[0] / dx - sp[0],
            grad_d[4] / dy - sp[1],
            grad_d[8] / dz - sp[2],
            (grad_d[1] / dy + grad_d[3] / dx) - sp[3],
            (grad_d[2] / dz + grad_d[6] / dx) - sp[4],
            (grad_d[5] / dz + grad_d[7] / dy) - sp[5]
          };
          mjtNum mean = (e_el[0] + e_el[1] + e_el[2]) / 3;
          mjtNum dev[6] = {
            e_el[0] - mean,
            e_el[1] - mean,
            e_el[2] - mean,
            e_el[3],
            e_el[4],
            e_el[5]
          };
          mjtNum dev_norm_sq = dev[0]*dev[0] + dev[1]*dev[1] + dev[2]*dev[2] +
                               (dev[3]*dev[3] + dev[4]*dev[4] + dev[5]*dev[5])/2;
          mjtNum eps_eq = mju_sqrt((2 * dev_norm_sq) / 3);
          if (eps_eq > yield) {
            mjtNum scale = 1 - yield / eps_eq;
            for (int c = 0; c < 6; c++) {
              sp[c] += scale * dev[c];
            }
            mjtNum fnorm_sq = sp[0]*sp[0] + sp[1]*sp[1] + sp[2]*sp[2] +
                              (sp[3]*sp[3] + sp[4]*sp[4] + sp[5]*sp[5])/2;
            if (fnorm_sq > (mjtNum)0.1225) {
              mjtNum clamp_scale = (mjtNum)0.35 / mju_sqrt(fnorm_sq);
              for (int c = 0; c < 6; c++) {
                sp[c] *= clamp_scale;
              }
            }
          }
        }
        mj_freeStack(d);
        continue;
      }

      int is_cage = m->flex_interp[f] < 0;
      if (!is_cage && m->flex_dim[f] == 1) {
        if (mode & 1) {
          mj_rodPlasticReturn(m, d, f, qvel);
        }
        continue;
      }

      if (!is_cage && m->flex_dim[f] < 2) {
        continue;
      }

      int dim = is_cage ? 2 : m->flex_dim[f];
      int nedge = (dim == 2) ? 3 : 6;
      int vertnum = is_cage ? m->flex_nodenum[f] : m->flex_vertnum[f];
      int edgenum = is_cage ? mj_flexCageEdgeNum(m, f) : m->flex_edgenum[f];
      int elemnum = is_cage ? mj_flexCageElemNum(m, f) : m->flex_elemnum[f];

      mj_markStack(d);
      int *cage_ee = NULL, *cage_edge = NULL, *cage_flap = NULL;
      mjtNum* cage_rest = NULL;
      if (is_cage) {
        mj_flexCageTopoStack(m, d, f, NULL,
                             (mode & 2) ? &cage_ee : NULL,
                             &cage_edge,
                             (mode & 1) ? &cage_flap : NULL);
        cage_rest = mjSTACKALLOC(d, edgenum, mjtNum);
        mj_flexCageEdgeLen0(m, f, cage_edge, edgenum, cage_rest);
      }
      mjtNum* xpos = mjSTACKALLOC(d, 3 * vertnum, mjtNum);
      if (is_cage) {
        mjtNum* npos0 = mjSTACKALLOC(d, 3 * vertnum, mjtNum);
        mju_flexGatherState(m, d, f, npos0, NULL);
        mj_flexNodeGather(m, d, f, xpos, qvel);
        mju_addScl(xpos, npos0, xpos, m->opt.timestep, 3 * vertnum);
      } else {
        mj_flexGather(m, d, f, xpos, qvel);
        mju_addScl(xpos, d->flexvert_xpos + 3 * m->flex_vertadr[f], xpos,
                   m->opt.timestep, 3 * vertnum);
      }

      // element stretch return mapping (von Mises / J2 deviatoric strain)
      int stiffnessadr = m->flex_stiffnessadr[f];
      int stretch_pnum = (mode & 2) ? nedge * elemnum : 0;
      if (stretch_pnum > 0) {
        const mjtNum* k = m->flex_stiffness + stiffnessadr;
        const int* eelem = is_cage ? cage_ee : (m->flex_elemedge + m->flex_elemedgeadr[f]);
        const int* edges = is_cage ? cage_edge : (m->flex_edge + 2 * m->flex_edgeadr[f]);
        const mjtNum* rest = is_cage ? cage_rest : (m->flexedge_length0 + m->flex_edgeadr[f]);
        int stride = (dim == 2) ? 21 : 24;

        mjtNum* deformed_sq = mjSTACKALLOC(d, edgenum, mjtNum);
        mjtNum* rest_sq = mjSTACKALLOC(d, edgenum, mjtNum);
        for (int e = 0; e < edgenum; e++) {
          mjtNum diff[3];
          mju_sub3(diff, xpos + 3 * edges[2*e + 1], xpos + 3 * edges[2*e]);
          deformed_sq[e] = mju_dot3(diff, diff);
          rest_sq[e] = rest[e] * rest[e];
        }

        for (int t = 0; t < elemnum; t++) {
          const mjtNum* packed = k + stride * t;
          const int* te = eelem + nedge * t;
          mjtNum* splastic = plastic + nedge * t;

          mjtNum g[6], s_el[6], f_vec[6], h_vec[6], trPK = 0;
          if (dim == 3) {
            for (int e = 0; e < 6; e++) {
              int idx = te[e];
              g[e] = rest_sq[idx];
              s_el[e] = deformed_sq[idx] - g[e] - splastic[e];
            }
            mj_stretchTension6(f_vec, packed, s_el);
            mj_stretchTension6(h_vec, packed, g);

            // compute tr(P * K_t) directly from packed[0..20] without unpacking metric[36]
            trPK = g[0]*g[0]*packed[0]  + g[1]*g[1]*packed[6]  + g[2]*g[2]*packed[11] +
                   g[3]*g[3]*packed[15] + g[4]*g[4]*packed[18] + g[5]*g[5]*packed[20];
            mjtNum d01 = g[0]+g[1]-g[2], d02 = g[0]+g[2]-g[1], d12 = g[1]+g[2]-g[0];
            mjtNum d04 = g[0]+g[4]-g[5], d05 = g[0]+g[5]-g[4], d45 = g[4]+g[5]-g[0];
            mjtNum d13 = g[1]+g[3]-g[5], d15 = g[1]+g[5]-g[3], d35 = g[3]+g[5]-g[1];
            mjtNum d23 = g[2]+g[3]-g[4], d24 = g[2]+g[4]-g[3], d34 = g[3]+g[4]-g[2];
            mjtNum s0 = g[0]+g[3], s1 = g[1]+g[4], s2 = g[2]+g[5];
            mjtNum d03 = s1-s2, d14 = s2-s0, d25 = s0-s1;
            trPK += 0.5 * (d01*d01*packed[1]  + d02*d02*packed[2]  + d12*d12*packed[7]  +
                           d04*d04*packed[4]  + d05*d05*packed[5]  + d45*d45*packed[19] +
                           d13*d13*packed[8]  + d15*d15*packed[10] + d35*d35*packed[17] +
                           d23*d23*packed[12] + d24*d24*packed[13] + d34*d34*packed[16] +
                           d03*d03*packed[3]  + d14*d14*packed[9]  + d25*d25*packed[14]);
          } else {
            for (int e = 0; e < 3; e++) {
              int idx = te[e];
              g[e] = rest_sq[idx];
              s_el[e] = deformed_sq[idx] - g[e] - splastic[e];
            }
            mj_stretchTension3(f_vec, packed, s_el);
            mj_stretchTension3(h_vec, packed, g);

            mjtNum d01 = g[0] + g[1] - g[2];
            mjtNum d02 = g[0] + g[2] - g[1];
            mjtNum d12 = g[1] + g[2] - g[0];
            trPK = g[0]*g[0]*packed[0] + g[1]*g[1]*packed[3] + g[2]*g[2]*packed[5] +
                   0.5 * (d01*d01*packed[1] + d02*d02*packed[2] + d12*d12*packed[4]);
          }

          mjtNum g_h = mju_dot(g, h_vec, nedge);
          if (mju_abs(g_h) <= mjMINVAL) {
            continue;
          }
          mjtNum alpha = mju_dot(g, f_vec, nedge) / g_h;

          mjtNum s_dev[6], f_dev[6];
          for (int e = 0; e < nedge; e++) {
            s_dev[e] = s_el[e] - alpha * g[e];
            f_dev[e] = f_vec[e] - alpha * h_vec[e];
          }

          mjtNum mu_t = (trPK - g_h / dim) / (nedge - 1);
          if (mu_t <= mjMINVAL) {
            continue;
          }

          mjtNum dev_norm_sq = mju_max(0, mju_dot(s_dev, f_dev, nedge) / (4 * mu_t));
          mjtNum alpha_pos = (dim == 2) ? mju_max(0, alpha) : 0;
          mjtNum eps_eq = mju_sqrt((2 * dev_norm_sq) / 3 + alpha_pos * alpha_pos);
          if (eps_eq > yield) {
            mjtNum scale = 1 - yield / eps_eq;
            if (dim == 2) {
              for (int e = 0; e < 3; e++) {
                splastic[e] += scale * (s_dev[e] + alpha_pos * g[e]);
                splastic[e] = mju_max(splastic[e], -(mjtNum)0.99 * g[e]);
              }
            } else {
              mjtNum sp_dev[6], grad[6];
              for (int e = 0; e < 6; e++) {
                sp_dev[e] = splastic[e] + scale * s_dev[e];
              }
              mjtNum beta = mju_dot(h_vec, sp_dev, 6) / g_h;
              for (int e = 0; e < 6; e++) {
                sp_dev[e] -= beta * g[e];
              }

              // solve det(G(u*g + sp_dev)) = det(G(g)) via depressed cubic u^3 - 3*m2*u - 2*q = 0;
              // normalize by max(g) so gramDet3D is scale-invariant, and use
              // w = cbrt(q + sqrt(q^2 - m2^3)) to avoid R^2 overflow in float32 near yield onset
              mjtNum g_max = 0;
              for (int e = 0; e < 6; e++) {
                g_max = mju_max(g_max, g[e]);
              }
              mjtNum u = 1;
              if (g_max > mjMINVAL) {
                mjtNum inv_g = 1 / g_max;
                mjtNum g_hat[6], sp_hat[6];
                for (int e = 0; e < 6; e++) {
                  g_hat[e] = g[e] * inv_g;
                  sp_hat[e] = sp_dev[e] * inv_g;
                }
                mjtNum c3 = gramDet3D(NULL, g_hat);
                mjtNum c0 = gramDet3D(grad, sp_hat);
                mjtNum c1 = mju_dot(grad, g_hat, 6);
                if (c3 > mjMINVAL) {
                  mjtNum m2 = mju_max(0, -c1 / (3 * c3));
                  mjtNum q = (c3 - c0) / (2 * c3);
                  mjtNum m2_cubed = m2 * m2 * m2;
                  mjtNum q2 = q * q;
                  if (q >= 0 && q2 >= m2_cubed) {
                    mjtNum w = mju_pow(q + mju_sqrt(mju_max(0, q2 - m2_cubed)), 1.0 / 3.0);
                    u = w > mjMINVAL ? w + m2 / w : 0;
                  } else if (m2 > mjMINVAL) {
                    mjtNum m_val = mju_sqrt(m2);
                    mjtNum R = q / (m_val * m2);
                    u = 2 * m_val * mju_cos(mju_acos(mju_max(-1, mju_min(1, R))) / 3);
                  }
                }
              }
              for (int e = 0; e < 6; e++) {
                splastic[e] = mju_max(sp_dev[e] + (u - 1) * g[e], -(mjtNum)0.99 * g[e]);
              }
            }
            d->flex_hessian_valid[f] = 0;
          }
        }
      }

      // 2D shell bending return mapping in dihedral angle space
      int bendingadr = m->flex_bendingadr[f];
      if ((mode & 1) && (is_cage || dim == 2) && bendingadr >= 0 && stiffnessadr >= 0) {
        // 2D shell thickness is stored in stiffness[6] (stiffness[0:6] holds the 2D stretch metric)
        mjtNum thickness = m->flex_stiffness[stiffnessadr + 6];
        if (thickness > mjMINVAL) {
          mjtNum* bend_plastic = plastic + stretch_pnum;
          const mjtNum* b = m->flex_bending + bendingadr;
          const int* bedgebase = is_cage ? cage_edge : (m->flex_edge + 2 * m->flex_edgeadr[f]);
          const int* bflapbase = is_cage ? cage_flap : (m->flex_edgeflap + 2 * m->flex_edgeadr[f]);
          const mjtNum* rest = is_cage ? cage_rest : (m->flexedge_length0 + m->flex_edgeadr[f]);
          mjtNum kappa_yield = 2 * yield_bend / thickness;

          for (int e = 0; e < edgenum; e++) {
            const int* edge = bedgebase + 2 * e;
            const int* flap = bflapbase + 2 * e;
            int v[4] = {edge[0], edge[1], flap[0], flap[1]};
            if (v[3] == -1) {
              continue;
            }

            mjtNum theta = 0;
            if (!mj_dihedralAngleGrad(xpos + 3*v[0], xpos + 3*v[1],
                                      xpos + 3*v[2], xpos + 3*v[3],
                                      &theta, NULL)) {
              continue;
            }

            mjtNum ed[3][3], n1[3], n2[3];
            mju_sub3(ed[0], xpos + 3*v[1], xpos + 3*v[0]);
            mju_sub3(ed[1], xpos + 3*v[2], xpos + 3*v[0]);
            mju_sub3(ed[2], xpos + 3*v[3], xpos + 3*v[0]);
            mji_cross(n1, ed[0], ed[1]);
            mji_cross(n2, ed[2], ed[0]);
            mjtNum l0 = rest[e];
            if (l0 <= mjMINVAL) {
              continue;
            }

            mjtNum theta_yield = (mju_norm3(n1) + mju_norm3(n2)) / (2*l0) * kappa_yield;
            mjtNum theta_el = mj_wrapAngle(theta - (b[e] + bend_plastic[e]));
            if (theta_el > theta_yield) {
              bend_plastic[e] = mj_wrapAngle(bend_plastic[e] + theta_el - theta_yield);
            } else if (theta_el < -theta_yield) {
              bend_plastic[e] = mj_wrapAngle(bend_plastic[e] + theta_el + theta_yield);
            }
          }
        }
      }

      mj_freeStack(d);
    }
  }
}


// advance state and time, with optional pre-evaluated values for due delayed sensors
static void advance(const mjModel* m, mjData* d,
                    const mjtNum* act_dot, const mjtNum* qacc, const mjtNum* qvel,
                    const mjtNum* sensordata_delay) {
  advanceStart(m, d, act_dot, sensordata_delay);

  // advance velocities
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->ntree_awake < m->ntree;
  if (sleep_filter) {
    mju_addToSclInd(d->qvel, qacc, d->dof_awake_ind, m->opt.timestep, d->nv_awake);
  } else {
    mju_addToScl(d->qvel, qacc, m->opt.timestep, m->nv);
  }

  // advance positions with qvel if given, d->qvel otherwise (semi-implicit)
  const int* index = sleep_filter ? d->body_awake_ind : NULL;
  int nbody = sleep_filter ? d->nbody_awake : m->nbody;
  const mjtNum* v = qvel ? qvel : d->qvel;
  mj_integratePosInd(m, d->qpos, v, m->opt.timestep, index, nbody);

  advanceFinish(m, d, v);

  // save qacc for next step warmstart
  mju_copy(d->qacc_warmstart, d->qacc, m->nv);
}


// advance state and time
//   act_dot: activation derivatives
//   qacc:    acceleration used to update d->qvel (d->qvel += h*qacc)
//   qvel:    optional velocity used for position integration; if NULL, use d->qvel
void mj_advance(const mjModel* m, mjData* d,
                const mjtNum* act_dot, const mjtNum* qacc, const mjtNum* qvel) {
  advance(m, d, act_dot, qacc, qvel, NULL);
}


// advance state and time to a verified endpoint, for an integrator that solved the step at the
// position level: the effective acceleration is published first, as it is the step's acceleration
// at the pre-step state (a delayed acceleration sensor reads it there); then the pre-step work,
// then the endpoint and its velocity replace the state in full, then time and plugins. The
// warm start is left to the caller
//   act_dot: activation derivatives
//   qpos:    the endpoint
//   qvel:    the velocity at the endpoint
//   qacc:    the effective acceleration of the step, (qvel - d->qvel)/h on the dofs it moved
void mj_commit(const mjModel* m, mjData* d, const mjtNum* act_dot,
               const mjtNum* qpos, const mjtNum* qvel, const mjtNum* qacc) {
  mju_copy(d->qacc, qacc, m->nv);
  advanceStart(m, d, act_dot, NULL);
  mju_copy(d->qpos, qpos, m->nq);
  mju_copy(d->qvel, qvel, m->nv);
  advanceFinish(m, d, d->qvel);
}


// return 1 if Euler implicit damping is enabled and applies to any indexed (or all) dofs
int mj_hasEulerDamping(const mjModel* m, const int* index, int nv) {
  if (mjDISABLED(mjDSBL_EULERDAMP) || mjDISABLED(mjDSBL_DAMPER)) {
    return 0;
  }
  for (int v=0; v < nv; v++) {
    int i = index ? index[v] : v;
    if (m->dof_damping[i] > 0 ||
        !mju_isZero(m->dof_dampingpoly + mjNPOLY*i, mjNPOLY) ||
        mj_actuatorHasDamping(m, mjOBJ_JOINT, m->dof_jntid[i])) {
      return 1;
    }
  }
  return 0;
}


// velocity derivative of joint and actuator damping force for one dof
mjtNum mj_dofDampingDeriv(const mjModel* m, const mjData* d, int dof) {
  mjtNum poly[mjNPOLY];
  mju_copy(poly, m->dof_dampingpoly + mjNPOLY*dof, mjNPOLY);
  mjtNum damping = m->dof_damping[dof] +
                   mj_actuatorDamping(m, mjOBJ_JOINT, m->dof_jntid[dof], poly);
  return mjd_xPolyForce(damping, poly, d->qvel[dof], mjNPOLY, 1);
}


// Euler integrator, semi-implicit in velocity, possibly skipping factorization
void mj_EulerSkip(const mjModel* m, mjData* d, int skipfactor) {
  TM_START;
  mj_markStack(d);
  mjtNum* qfrc = mjSTACKALLOC(d, m->nv, mjtNum);
  mjtNum* qacc = mjSTACKALLOC(d, m->nv, mjtNum);

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nv = sleep_filter ? d->nv_awake : m->nv;
  const int* dof_awake_ind = sleep_filter ? d->dof_awake_ind : NULL;

  // check for dof damping if disable flag is not set
  int dof_damping = mj_hasEulerDamping(m, dof_awake_ind, nv);

  // no damping or disabled: explicit velocity integration
  if (!dof_damping) {
    if (sleep_filter) {
      mju_copyInd(qacc, d->qacc, dof_awake_ind, nv);
    } else {
      mju_copy(qacc, d->qacc, nv);
    }
  }

  // damping: integrate implicitly
  else {
    if (!skipfactor) {
      // qH = M
      if (sleep_filter) {
        mju_copySparse(d->qH, d->M, m->M_rownnz, m->M_rowadr, dof_awake_ind, d->nv_awake);
      } else {
        mju_copy(d->qH, d->M, m->nC);
      }

      // qH += h*diag(B)
      for (int v=0; v < nv; v++) {
        int i = sleep_filter ? dof_awake_ind[v] : v;
        d->qH[m->M_rowadr[i]+m->M_rownnz[i]-1] += m->opt.timestep * mj_dofDampingDeriv(m, d, i);
      }

      // factorize in-place; warn if a near-singular pivot was clamped
      int clamped = mj_factorI(d->qH, d->qHDiagInv, nv,
                               m->M_rownnz, m->M_rowadr, m->M_colind, dof_awake_ind);
      if (clamped >= 0) {
        mj_warning(d, mjWARN_INERTIA, clamped);
      }
    }

    // solve
    if (sleep_filter) {
      mju_addInd(qfrc, d->qfrc_smooth, d->qfrc_constraint, dof_awake_ind, nv);
      mju_copyInd(qacc, qfrc, dof_awake_ind, nv);
    } else {
      mju_add(qfrc, d->qfrc_smooth, d->qfrc_constraint, nv);
      mju_copy(qacc, qfrc, nv);
    }
    mj_solveLD(qacc, d->qH, d->qHDiagInv, nv, 1,
               m->M_rownnz, m->M_rowadr, m->M_colind, dof_awake_ind);
  }

  // advance state and time
  mj_advance(m, d, d->act_dot, qacc, NULL);

  mj_freeStack(d);

  TM_END(mjTIMER_ADVANCE);
}


// Euler integrator, semi-implicit in velocity
void mj_Euler(const mjModel* m, mjData* d) {
  mj_EulerSkip(m, d, 0);
}


// discrete integrator: the solver's qacc is the step map, advance directly
void mj_discrete(const mjModel* m, mjData* d) {
  TM_START;
  mj_advance(m, d, d->act_dot, d->qacc, NULL);
  TM_END(mjTIMER_ADVANCE);
}


// RK4 tableau
static const mjtNum RK4_A[9] = {
  0.5,    0,      0,
  0,      0.5,    0,
  0,      0,      1
};

static const mjtNum RK4_B[4] = {
  1.0/6.0, 1.0/3.0, 1.0/3.0, 1.0/6.0
};


// Runge-Kutta-Munthe-Kaas (RKMK) correction: orientations are written as q = q0 * exp(rot) and
//  RK integrates the rotation vector rot, an ODE on a vector space, so the order of the tableau is
//  kept; the rate of rot is not the angular velocity but dexp^{-1}_{-rot} of it, and summing the
//  uncorrected stage angular velocities makes orientations only second-order accurate;
//  map the rotational dofs of ball and free joints in vel to rotation vector rates, given the stage
//  position increment velocity dqvel (rotation vector = h*dqvel); other dofs are unchanged
static void rkCorrectVel(const mjModel* m, mjtNum* vel, const mjtNum* dqvel, mjtNum h) {
  for (int j=0; j < m->njnt; j++) {
    int vadr = m->jnt_dofadr[j];
    int type = m->jnt_type[j];
    if (type == mjJNT_FREE) {
      vadr += 3;
    } else if (type != mjJNT_BALL) {
      continue;
    }
    mjtNum rot[3] = {h*dqvel[vadr], h*dqvel[vadr+1], h*dqvel[vadr+2]};
    mju_derivExpmap(vel+vadr, rot, vel+vadr);
  }
}


// Runge Kutta explicit order-N integrator
//  (A,B) is the tableau, C is set to row_sum(A); only N=4 is supported
void mj_RungeKutta(const mjModel* m, mjData* d, int N) {
  int nv = m->nv, nq = m->nq, na = m->na;
  mjtNum h = m->opt.timestep, time = d->time;
  const mjtNum* A = (N == 4 ? RK4_A : 0);
  const mjtNum* B = (N == 4 ? RK4_B : 0);

  // check order
  if (!A) {
    mjERROR("supported RK orders: N=4");
  }

  // allocate space for intermediate solutions
  mj_markStack(d);
  mjtNum* dX = mjSTACKALLOC(d, 2*nv+na, mjtNum);
  mjtNum *X[10], *F[10];
  for (int i=0; i < N; i++) {
    X[i] = mjSTACKALLOC(d, nq+nv+na, mjtNum);
    F[i] = mjSTACKALLOC(d, nv+na, mjtNum);
  }

  // precompute C and T;  C,T,A have size (N-1)
  mjtNum C[9], T[9];
  for (int i=1; i < N; i++) {
    // C(i) = sum_j A(i,j)
    C[i-1] = 0;
    for (int j=0; j < i; j++) {
      C[i-1] += A[(i-1)*(N-1)+j];
    }

    // compute T
    T[i-1] = d->time + C[i-1]*h;
  }

  // init X[0], F[0]; mj_forward() was already called
  mju_copy(X[0], d->qpos, nq);
  mju_copy(X[0]+nq, d->qvel, nv);  // rotation vector is 0: no RKMK correction
  mju_copy(F[0], d->qacc, nv);
  if (na) {
    mju_copy(X[0]+nq+nv, d->act, na);
    mju_copy(F[0]+nv, d->act_dot, na);
  }

  // save stage-0 derived fields read by advanceStart/advanceFinish before stages overwrite d
  mjtNum *actuator_length0 = NULL, *actuator_velocity0 = NULL;
  if (na && m->nout && !mjDISABLED(mjDSBL_ACTUATION)) {
    int save_len = 0, save_vel = 0;
    for (int i=0; i < m->nactuator; i++) {
      mjtDyn dyntype = m->actuator_dyntype[i];
      if ((dyntype == mjDYN_INTEGRATOR || dyntype == mjDYN_FILTER ||
           dyntype == mjDYN_FILTEREXACT) && wrapPeriod(m, i) > 0) {
        save_len = 1;
      } else if (dyntype == mjDYN_DCMOTOR) {
        save_vel = 1;
      }
    }
    if (save_len) {
      actuator_length0 = mjSTACKALLOC(d, m->nout, mjtNum);
      mju_copy(actuator_length0, d->actuator_length, m->nout);
    }
    if (save_vel) {
      actuator_velocity0 = mjSTACKALLOC(d, m->nout, mjtNum);
      mju_copy(actuator_velocity0, d->actuator_velocity, m->nout);
    }
  }
  mjtNum *ten_length0 = NULL, *ten_J0 = NULL;
  if (m->nplastic && m->ntendon) {
    ten_length0 = mjSTACKALLOC(d, m->ntendon, mjtNum);
    mju_copy(ten_length0, d->ten_length, m->ntendon);
    if (m->nJten) {
      ten_J0 = mjSTACKALLOC(d, m->nJten, mjtNum);
      mju_copy(ten_J0, d->ten_J, m->nJten);
    }
  }
  mjtNum *flexvert_xpos0 = NULL, *cdof0 = NULL, *subtree_com0 = NULL;
  mjtNum *xpos0 = NULL, *xquat0 = NULL, *xmat0 = NULL;
  if (m->nplastic && m->nflexvert) {
    flexvert_xpos0 = mjSTACKALLOC(d, 3 * m->nflexvert, mjtNum);
    mju_copy(flexvert_xpos0, d->flexvert_xpos, 3 * m->nflexvert);
    if (m->nv) {
      cdof0 = mjSTACKALLOC(d, 6 * m->nv, mjtNum);
      mju_copy(cdof0, d->cdof, 6 * m->nv);
    }
    if (m->nbody) {
      subtree_com0 = mjSTACKALLOC(d, 3 * m->nbody, mjtNum);
      mju_copy(subtree_com0, d->subtree_com, 3 * m->nbody);
      xpos0 = mjSTACKALLOC(d, 3 * m->nbody, mjtNum);
      mju_copy(xpos0, d->xpos, 3 * m->nbody);
      xquat0 = mjSTACKALLOC(d, 4 * m->nbody, mjtNum);
      mju_copy(xquat0, d->xquat, 4 * m->nbody);
      xmat0 = mjSTACKALLOC(d, 9 * m->nbody, mjtNum);
      mju_copy(xmat0, d->xmat, 9 * m->nbody);
    }
  }

  // pre-evaluate due delayed sensors at stage 0 before stages 1..N-1 overwrite d
  mjtNum* sensordata_delay0 = NULL;
  if (m->nhistory > 0) {
    int ndelaydata = 0;
    for (int i=0; i < m->nsensor; i++) {
      if (isDelayedSensorDue(m, d, i)) {
        ndelaydata += m->sensor_dim[i];
      }
    }
    if (ndelaydata > 0) {
      sensordata_delay0 = mjSTACKALLOC(d, ndelaydata, mjtNum);
      mjtNum* ptr = sensordata_delay0;
      for (int i=0; i < m->nsensor; i++) {
        if (isDelayedSensorDue(m, d, i)) {
          mj_computeSensor(m, d, i, ptr);
          ptr += m->sensor_dim[i];
        }
      }
    }
  }

  // compute the remaining X[i], F[i]
  for (int i=1; i < N; i++) {
    // compute dX
    mju_zero(dX, 2*nv+na);
    for (int j=0; j < i; j++) {
      mju_addToScl(dX, X[j]+nq, A[(i-1)*(N-1)+j], nv);
      mju_addToScl(dX+nv, F[j], A[(i-1)*(N-1)+j], nv+na);
    }

    // compute X[i] = X[0] '+' dX
    mju_copy(X[i], X[0], nq+nv+na);
    mj_integratePos(m, X[i], dX, h);
    mju_addToScl(X[i]+nq, dX+nv, h, nv+na);

    // set X[i], T[i-1] in mjData
    mju_copy(d->qpos, X[i], nq);
    mju_copy(d->qvel, X[i]+nq, nv);
    if (na) {
      mju_copy(d->act, X[i]+nq+nv, na);
    }
    d->time = T[i-1];

    // RKMK: d->qvel keeps the stage velocity; X[i]+nq is only read below as a position rate,
    //  map its angular velocities through dexp^{-1}_{-h*dX} in place
    rkCorrectVel(m, X[i]+nq, dX, h);

    // evaluate F[i]
    mj_forwardSkip(m, d, mjSTAGE_NONE, 1);  // 1: do not recompute sensors and energy
    mju_copy(F[i], d->qacc, nv);
    if (na) {
      mju_copy(F[i]+nv, d->act_dot, na);
    }
  }

  // compute dX for final update (using B instead of A)
  mju_zero(dX, 2*nv+na);
  for (int j=0; j < N; j++) {
    mju_addToScl(dX, X[j]+nq, B[j], nv);
    mju_addToScl(dX+nv, F[j], B[j], nv+na);
  }

  // reset state and time
  d->time = time;
  mju_copy(d->qpos, X[0], nq);
  mju_copy(d->qvel, X[0]+nq, nv);
  if (na) {
    mju_copy(d->act, X[0]+nq+nv, na);
  }
  if (actuator_length0) {
    mju_copy(d->actuator_length, actuator_length0, m->nout);
  }
  if (actuator_velocity0) {
    mju_copy(d->actuator_velocity, actuator_velocity0, m->nout);
  }
  if (ten_length0) {
    mju_copy(d->ten_length, ten_length0, m->ntendon);
    if (ten_J0) {
      mju_copy(d->ten_J, ten_J0, m->nJten);
    }
  }
  if (flexvert_xpos0) {
    mju_copy(d->flexvert_xpos, flexvert_xpos0, 3 * m->nflexvert);
    if (cdof0) {
      mju_copy(d->cdof, cdof0, 6 * m->nv);
    }
    if (subtree_com0) {
      mju_copy(d->subtree_com, subtree_com0, 3 * m->nbody);
      mju_copy(d->xpos, xpos0, 3 * m->nbody);
      mju_copy(d->xquat, xquat0, 4 * m->nbody);
      mju_copy(d->xmat, xmat0, 9 * m->nbody);
    }
  }

  // advance state and time
  advance(m, d, dX+2*nv, dX+nv, dX, sensordata_delay0);

  // effective acceleration of the step (RK weighted combination)
  mju_copy(d->qacc, dX+nv, nv);

  // warm start the next step from the last stage's acceleration, the most recent solve
  mju_copy(d->qacc_warmstart, F[N-1], nv);

  mj_freeStack(d);
}


// assemble M - dt*qDeriv into mat (flg_full=1: full D with rne deriv, 0: lower M without)
void mj_implicitMatrix(const mjModel* m, mjData* d, mjtNum* mat, int flg_full) {
  // compute analytical derivative qDeriv (skip rne derivative when symmetric)
  mjd_smooth_vel(m, d, flg_full);

  // include asymmetric actuator-efficiency midpoint damping for implicit stability
  if (m->flg_efficiency) {
    mjd_actuatorEfficiency_vel(m, d);
  }

  // full sparsity: gather M (lower to full) and subtract dt*qDeriv
  if (flg_full) {
    mju_gatherMasked(mat, d->M, m->mapM2D, m->nD);
    mju_addToScl(mat, d->qDeriv, -m->opt.timestep, m->nD);
  }

  // symmetric lower sparsity: gather qDeriv (full to lower) and compute M - dt*qDeriv
  else {
    mju_gather(mat, d->qDeriv, m->mapD2M, m->nC);
    mju_addScl(mat, d->M, mat, -m->opt.timestep, m->nC);
  }
}


// fully implicit in velocity, possibly skipping factorization
void mj_implicitSkip(const mjModel* m, mjData* d, int skipfactor) {
  TM_START;
  int njnt = m->njnt;

  mj_markStack(d);
  mjtNum* qfrc = mjSTACKALLOC(d, m->nv, mjtNum);
  mjtNum* qacc = mjSTACKALLOC(d, m->nv, mjtNum);

  // sleep filtering
  int sleep_filter = mjENABLED(mjENBL_SLEEP) && d->nv_awake < m->nv;
  int nv = sleep_filter ? d->nv_awake : m->nv;
  const int* dof_awake_ind = sleep_filter ? d->dof_awake_ind : NULL;

  // set qfrc = qfrc_smooth + qfrc_constraint
  if (sleep_filter) {
    mju_addInd(qfrc, d->qfrc_smooth, d->qfrc_constraint, dof_awake_ind, nv);
  } else {
    mju_add(qfrc, d->qfrc_smooth, d->qfrc_constraint, nv);
  }

  // factorization
  if (!skipfactor) {
    // implicit
    if (m->opt.integrator == mjINT_IMPLICIT) {
      mj_implicitMatrix(m, d, d->qLU, /*flg_full=*/1);
    }

    // implicitfast
    else if (m->opt.integrator == mjINT_IMPLICITFAST) {
      mj_implicitMatrix(m, d, d->qH, /*flg_full=*/0);

      // standalone free bodies: reset qH block rows to M; their qDeriv rows may be asymmetric and
      // are handled by the local LU solve; we reset to keep LTL well-defined
      for (int j=0; j < njnt; j++) {
        if (m->jnt_type[j] != mjJNT_FREE || !mj_isFreeBody(m, m->jnt_bodyid[j])) {
          continue;
        }
        int adr = m->jnt_dofadr[j];
        for (int r=0; r < 6; r++) {
          mju_copy(d->qH + m->M_rowadr[adr+r], d->M + m->M_rowadr[adr+r], m->M_rownnz[adr+r]);
        }
      }
    }

    // unsupported integrator
    else {
      mjERROR("integrator must be implicit or implicitfast");
    }

    // standard factorization (implicit / implicitfast)
    int clamped;
    if (m->opt.integrator == mjINT_IMPLICIT) {
      // scratch is indexed by dof id, so size it to m->nv rather than nv
      int* scratch = mjSTACKALLOC(d, m->nv, int);
      clamped = mju_factorLUSparse(d->qLU, nv, scratch,
                                   m->D_rownnz, m->D_rowadr, m->D_colind, dof_awake_ind);
    } else {
      clamped = mj_factorI(d->qH, d->qHDiagInv, nv,
                           m->M_rownnz, m->M_rowadr, m->M_colind, dof_awake_ind);
    }

    // warn if a near-singular pivot was clamped
    if (clamped >= 0) {
      mj_warning(d, mjWARN_INERTIA, clamped);
    }
  }

  // standard sparse solve
  if (m->opt.integrator == mjINT_IMPLICIT) {
    mju_solveLUSparse(qacc, d->qLU, qfrc, nv, m->D_rownnz, m->D_rowadr, m->D_diag, m->D_colind,
                      dof_awake_ind);
  }

  // implicitfast
  else {
    if (sleep_filter) {
      mju_copyInd(qacc, qfrc, dof_awake_ind, nv);
    } else {
      mju_copy(qacc, qfrc, nv);
    }
    mj_solveLD(qacc, d->qH, d->qHDiagInv, nv, 1,
               m->M_rownnz, m->M_rowadr, m->M_colind, dof_awake_ind);
  }

  // implicitfast: local unsymmetric solve for standalone free bodies
  // adds the bias (gyroscopic) derivative, dropped from the global symmetric solve; the
  // 6x6 block of M - h*D is decoupled from the rest of the system (D sparsity is tree-local),
  // so overwriting these rows of qacc leaves all other DOFs unaffected
  if (m->opt.integrator == mjINT_IMPLICITFAST) {
    for (int j=0; j < njnt; j++) {
      mjtNum A[36];
      if (!mjd_freeMhat(m, d, j, m->opt.timestep, A, /*flg_discrete=*/0)) {
        continue;
      }

      // solve A * qacc_block = qfrc_block
      int adr = m->jnt_dofadr[j];
      int pivot[6];
      if (mju_factorLU6(A, pivot)) {
        mjtNum x[6];  // local vector for guaranteed memory alignment
        mju_solveLU6(x, A, qfrc+adr, pivot);
        mju_copy(qacc+adr, x, 6);
      }
    }
  }

  // advance state and time
  mj_advance(m, d, d->act_dot, qacc, NULL);

  mj_freeStack(d);

  TM_END(mjTIMER_ADVANCE);
}


// fully implicit in velocity
void mj_implicit(const mjModel* m, mjData* d) {
  mj_implicitSkip(m, d, 0);
}


//-------------------------- top-level API ---------------------------------------------------------

// under the ipc flag a model with an IPC-owned flex takes its constraint solves inside mj_ipc, so
// the forward pipeline skips its own (mj_ipc would discard it); a rigid-only model keeps it
static int ipcSkipConstraint(const mjModel* m) {
  if (!mj_isIPC(m)) {
    return 0;
  }
  for (int i = 0; i < m->nflex; i++) {
    if (mjc_ipcOwnsFlexFlex(m, i, i)) {
      return 1;
    }
  }
  return 0;
}


// the constraint stage, unless the IPC mode owns it (ipcSkipConstraint): then qacc stays at the
// free-flight acceleration, the integrator computes the step and recomputes the acceleration-stage
// sensors from it (mj_ipc)
void mj_fwdConstraintStage(const mjModel* m, mjData* d, int skip_smooth) {
  if (ipcSkipConstraint(m)) {
    mju_copy(d->qacc, d->qacc_smooth, m->nv);
    mju_zero(d->qfrc_constraint, m->nv);
    mju_zeroInt(d->solver_niter, mjNISLAND);
    if (d->nefc) {
      // mj_ipc solves on a stack copy of efc_* and only refreshes efc_state/efc_force on commit;
      // zero arena solver outputs so neither mj_forward nor post-step efc_b holds stale arena bytes
      mju_zero(d->efc_b, d->nefc);
      mju_zero(d->efc_force, d->nefc);
      mju_zeroInt(d->efc_state, d->nefc);
    }
    if (m->ncap) {
      // mj_ipc refreshes ten_tref in mj_fwdConstraint if it solves; clear stale values otherwise
      mju_zero(d->ten_tref, m->ntendon);
    }
    if (m->flg_efficiency) {
      mj_efficiencyRefresh(m, d, NULL);
    }
    d->timer[mjTIMER_CONSTRAINT].number++;
  } else {
    fwdConstraintChecked(m, d, skip_smooth);
  }
}


// effective actuation, deferred discrete constraint prep, and smooth acceleration;
// returns skip mode (0/1/2, see mj_effSkipQaccSmooth; threaded into mj_fwdConstraintStage)
int mj_fwdMetricAcc(const mjModel* m, mjData* d, int flg_diag) {
  TM_START;
  mj_effActuation(m, d, /*flg_factor=*/1);
  TM_ADD(mjTIMER_ACTUATION);

  // timed with the constraint stage, whose count is incremented by every caller
  TM_RESTART;
  if (mj_isMetric(m)) {
    mj_regularizeConstraint(m, d, /*flg_AR=*/1, flg_diag);
    mj_referenceConstraint(m, d);
  }
  int skip_smooth = mj_effSkipQaccSmooth(m, d);
  fwdAcceleration(m, d, skip_smooth);
  TM_ADD(mjTIMER_CONSTRAINT);
  return skip_smooth;
}


// forward dynamics with skip; skipstage is mjtStage
void mj_forwardSkip(const mjModel* m, mjData* d, int skipstage, int skipsensor) {
  TM_START;

  // validate option combinations for the discrete integrator
  mj_checkDiscrete(m);

  // position-dependent
  if (skipstage < mjSTAGE_POS) {
    mj_fwdPosition(m, d);

    if (!skipsensor) {
      mj_sensorPos(m, d);
    }

    if (!d->flg_energypos) {
      if (mjENABLED(mjENBL_ENERGY)) {
        mj_energyPos(m, d);
      } else {
        d->energy[0] = d->energy[1] = 0;
      }
    }
  }

  // velocity-dependent
  if (skipstage < mjSTAGE_VEL) {
    mj_fwdVelocity(m, d);

    if (!skipsensor) {
      mj_sensorVel(m, d);
    }

    if (mjENABLED(mjENBL_ENERGY) && !d->flg_energyvel) {
      mj_energyVel(m, d);
    }
  }

  // acceleration-dependent
  if (mjcb_control && !mjDISABLED(mjDSBL_ACTUATION)) {
    mj_callControl(m, d);
  }

  mj_fwdActuation(m, d);
  int skip_smooth = mj_fwdMetricAcc(m, d, /*flg_diag=*/skipstage >= mjSTAGE_POS);
  mj_fwdConstraintStage(m, d, skip_smooth);
  if (!skipsensor) {
    d->flg_rnepost = 0;  // clear flag for lazy evaluation
    mj_sensorAcc(m, d);
  }

  TM_END(mjTIMER_FORWARD);
}


// forward dynamics
void mj_forward(const mjModel* m, mjData* d) {
  mj_forwardSkip(m, d, mjSTAGE_NONE, 0);
}
