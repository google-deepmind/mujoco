# Copyright 2025 The Newton Developers
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================

from typing import Optional, Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import collision_driver
from mujoco.mjx.third_party.mujoco_warp._src import constraint
from mujoco.mjx.third_party.mujoco_warp._src import derivative
from mujoco.mjx.third_party.mujoco_warp._src import history
from mujoco.mjx.third_party.mujoco_warp._src import ipc
from mujoco.mjx.third_party.mujoco_warp._src import island
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import passive
from mujoco.mjx.third_party.mujoco_warp._src import sensor
from mujoco.mjx.third_party.mujoco_warp._src import sleep
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import solver
from mujoco.mjx.third_party.mujoco_warp._src import sort
from mujoco.mjx.third_party.mujoco_warp._src import sph
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import util_misc
from mujoco.mjx.third_party.mujoco_warp._src.support import mat33_to_quat_polar
from mujoco.mjx.third_party.mujoco_warp._src.support import next_act
from mujoco.mjx.third_party.mujoco_warp._src.support import xfrc_accumulate
from mujoco.mjx.third_party.mujoco_warp._src.types import IPC_FLEX_ERRORS
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import ROD_HINGE_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import BiasType
from mujoco.mjx.third_party.mujoco_warp._src.types import BroadphaseType
from mujoco.mjx.third_party.mujoco_warp._src.types import CtrlInput
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import DynType
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GainType
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import JointType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepState
from mujoco.mjx.third_party.mujoco_warp._src.types import SolverType
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import WrapType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat66
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6
from mujoco.mjx.third_party.mujoco_warp._src.types import vec10
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False})


@wp.func
def next_position(
  # Data in:
  qpos_in: wp.array2d[float],
  # In:
  jnttype: int,
  qpos_adr: int,
  timestep: float,
  worldid: int,
  qvel_lin: wp.vec3,
  qvel_ang: wp.vec3,
  # Data out:
  qpos_out: wp.array2d[float],
):
  if jnttype == JointType.FREE:
    qpos_pos = wp.vec3(qpos_in[worldid, qpos_adr], qpos_in[worldid, qpos_adr + 1], qpos_in[worldid, qpos_adr + 2])
    qpos_new = qpos_pos + timestep * qvel_lin

    qpos_quat = wp.quat(
      qpos_in[worldid, qpos_adr + 3],
      qpos_in[worldid, qpos_adr + 4],
      qpos_in[worldid, qpos_adr + 5],
      qpos_in[worldid, qpos_adr + 6],
    )
    qpos_quat_new = math.quat_integrate(qpos_quat, qvel_ang, timestep)

    qpos_out[worldid, qpos_adr + 0] = qpos_new[0]
    qpos_out[worldid, qpos_adr + 1] = qpos_new[1]
    qpos_out[worldid, qpos_adr + 2] = qpos_new[2]
    qpos_out[worldid, qpos_adr + 3] = qpos_quat_new[0]
    qpos_out[worldid, qpos_adr + 4] = qpos_quat_new[1]
    qpos_out[worldid, qpos_adr + 5] = qpos_quat_new[2]
    qpos_out[worldid, qpos_adr + 6] = qpos_quat_new[3]

  elif jnttype == JointType.BALL:
    qpos_quat = wp.quat(
      qpos_in[worldid, qpos_adr + 0],
      qpos_in[worldid, qpos_adr + 1],
      qpos_in[worldid, qpos_adr + 2],
      qpos_in[worldid, qpos_adr + 3],
    )
    qpos_quat_new = math.quat_integrate(qpos_quat, qvel_ang, timestep)

    qpos_out[worldid, qpos_adr + 0] = qpos_quat_new[0]
    qpos_out[worldid, qpos_adr + 1] = qpos_quat_new[1]
    qpos_out[worldid, qpos_adr + 2] = qpos_quat_new[2]
    qpos_out[worldid, qpos_adr + 3] = qpos_quat_new[3]

  else:  # HINGE / SLIDE
    qpos_out[worldid, qpos_adr] = qpos_in[worldid, qpos_adr] + timestep * qvel_lin[0]


@wp.func
def next_velocity(
  # Data in:
  qvel_in: wp.array2d[float],
  # In:
  worldid: int,
  dofid: int,
  timestep: float,
  qacc_val: float,
  qacc_scale: float,
  # Data out:
  qvel_out: wp.array2d[float],
) -> float:
  qvel = qvel_in[worldid, dofid] + qacc_scale * qacc_val * timestep
  qvel_out[worldid, dofid] = qvel
  # Return the value for position integration without reading it back from qvel_out.
  return qvel


def check_discrete(m: Model):
  """Validate model configuration for discrete integrator."""
  is_ipc_global = bool(m.opt.enableflags & EnableBit.IPC)
  if is_ipc_global or m.has_flex_ipc:
    if m.opt.integrator != IntegratorType.DISCRETE:
      raise ValueError("flag ipc requires integrator='discrete'")
    if m.opt.solver not in (SolverType.CG, SolverType.NEWTON):
      raise ValueError("flag ipc requires solver='Newton' or 'CG'")
    if m.opt.enableflags & EnableBit.SLEEP:
      raise ValueError("flag ipc does not support flag sleep")
    if m.ncap > 0:
      raise NotImplementedError("IPC is not supported with capstan friction.")
    if is_ipc_global and m.ipc_flex_error:
      exc = NotImplementedError if m.ipc_flex_error >= 3 else ValueError
      raise exc(IPC_FLEX_ERRORS[m.ipc_flex_error])
  if m.opt.integrator != IntegratorType.DISCRETE:
    if m.has_flex_snh:
      raise ValueError("stable Neo-Hookean elasticity requires integrator='discrete'")
    if m.opt.integrator in (IntegratorType.IMPLICIT, IntegratorType.IMPLICITFAST) and m.has_flex_stiff:
      raise ValueError(
        "flex elasticity is no longer integrated implicitly under integrator='implicit' and 'implicitfast': "
        "set integrator='discrete', or 'Euler' with a small timestep"
      )
    return
  if m.has_flex_edge_stiff_damp:
    raise ValueError(
      "discrete integrator: flex edge stiffness and damping are not supported; use <elasticity> or <edge equality> instead"
    )
  if m.has_unsupported_flex_interp:
    raise NotImplementedError("Discrete integrator: quadratic (abs(flex_interp) >= 2) interpolated flexes are not supported")
  if m.opt.solver == SolverType.NEWTON and (m.has_non_simple_flex or not m.flex_interp_assemblable) and not m.efm_general_csr:
    raise ValueError(
      "discrete integrator: switching solver to 'Newton' with articulated flex "
      "attachments requires re-running put_model and make_data"
    )
  if m.opt.enableflags & EnableBit.SLEEP:
    if m.opt.disableflags & DisableBit.ISLAND:
      raise ValueError("Discrete integrator: sleep without islands not yet supported")
    if m.nefmK > 0 or m.nflexrodhinge > 0 or m.has_non_simple_flex or not m.flex_interp_assemblable or m.has_flex_viscosity:
      raise ValueError("Discrete integrator: sleep with flex not yet supported")


@wp.func
def _dcmotor_atanh(u: float) -> float:
  # polynomial avoids cancellation of log((1 + u) / (1 - u)) near zero
  if wp.abs(u) < 0.2:
    u2 = u * u
    return u * (1.0 + u2 * (1.0 / 3.0 + u2 * (0.2 + u2 * (1.0 / 7.0 + u2 / 9.0))))
  return 0.5 * wp.log((1.0 + u) / (1.0 - u))


@wp.func
def _clamp_dcmotor_current(
  # In:
  current: float,
  forcerange: wp.vec2,
  K: float,
  tau_sat: float,
) -> float:
  if tau_sat <= 0.0:
    return wp.clamp(current, forcerange[0] / K, forcerange[1] / K)

  # invert tau = tau_sat * tanh(K * i / tau_sat); bounds outside (-tau_sat, tau_sat) are
  # unreachable by any finite current and are skipped (also guards degenerate ranges)
  u0 = forcerange[0] / tau_sat
  u1 = forcerange[1] / tau_sat
  if u0 > -1.0 and u0 < 1.0:
    current = wp.max(current, (tau_sat / K) * _dcmotor_atanh(u0))
  if u1 > -1.0 and u1 < 1.0:
    current = wp.min(current, (tau_sat / K) * _dcmotor_atanh(u1))
  return current


@cache_kernel
def _next_position(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_treeid: wp.array[int],
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    qvel_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    qvel_scale_in: float,
    # Data out:
    qpos_out: wp.array2d[float],
  ):
    worldid, jntid = wp.tid()
    if wp.static(enable_sleep):
      treeid = body_treeid[jnt_bodyid[jntid]]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    jnttype = jnt_type[jntid]
    qpos_adr = jnt_qposadr[jntid]
    dof_adr = jnt_dofadr[jntid]
    qvel = qvel_in[worldid]
    qvel_lin, qvel_ang = wp.vec3(), wp.vec3()
    if jnttype == JointType.FREE:
      qvel_lin = wp.vec3(qvel[dof_adr], qvel[dof_adr + 1], qvel[dof_adr + 2]) * qvel_scale_in
      qvel_ang = wp.vec3(qvel[dof_adr + 3], qvel[dof_adr + 4], qvel[dof_adr + 5]) * qvel_scale_in
      next_position(qpos_in, jnttype, qpos_adr, timestep, worldid, qvel_lin, qvel_ang, qpos_out)
    elif jnttype == JointType.BALL:
      qvel_ang = wp.vec3(qvel[dof_adr], qvel[dof_adr + 1], qvel[dof_adr + 2]) * qvel_scale_in
      next_position(qpos_in, jnttype, qpos_adr, timestep, worldid, qvel_lin, qvel_ang, qpos_out)
    else:
      qvel_lin = wp.vec3(qvel[dof_adr] * qvel_scale_in, 0.0, 0.0)
      next_position(qpos_in, jnttype, qpos_adr, timestep, worldid, qvel_lin, qvel_ang, qpos_out)

  return kernel


@cache_kernel
def _next_velocity(
  enable_sleep: bool = False,
  check_badqacc: bool = False,
  warn_badqacc: bool = False,
  separate_qacc: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    dof_treeid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    qacc_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    qacc_step_in: wp.array2d[float],
    qacc_scale_in: float,
    # Data out:
    qvel_out: wp.array2d[float],
    overflow_out: wp.array[int],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      treeid = dof_treeid[dofid]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    qacc = qacc_step_in[worldid, dofid] if wp.static(separate_qacc) else qacc_in[worldid, dofid]
    if wp.static(check_badqacc):
      # check pre-integration d.qacc for bad values (NaN, Inf, or > MJ_MAXVAL)
      qacc_check = qacc_in[worldid, dofid] if wp.static(separate_qacc) else qacc
      if not wp.isfinite(qacc_check) or wp.abs(qacc_check) > MJ_MAXVAL:
        prev = wp.atomic_or(overflow_out, worldid, OverflowType.BADQACC)  # kernel_analyzer: ignore[atomic]
        if wp.static(warn_badqacc) and not (prev & OverflowType.BADQACC):
          wp.printf(
            "Nan, Inf or huge value in QACC at world %u DOF %u. The simulation is unstable.\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BADQACC (or = 0 for all)\n",
            worldid,
            dofid,
          )
    next_velocity(qvel_in, worldid, dofid, timestep, qacc, qacc_scale_in, qvel_out)

  return kernel


@wp.func
def _wrap_period(
  # Model:
  jnt_type: wp.array[int],
  # In:
  trntype: int,
  dyntype: int,
  gaintype: int,
  biastype: int,
  trnid: wp.vec2i,
  gainprm: vec10,
  biasprm: vec10,
  gear: wp.spatial_vector,
) -> float:
  # servo shape: fixed gain, affine bias, matching kp, setpoint input
  is_servo = (
    gaintype == GainType.FIXED
    and biastype == BiasType.AFFINE
    and gainprm[0] == -biasprm[1]
    and (
      dyntype == DynType.NONE or dyntype == DynType.INTEGRATOR or dyntype == DynType.FILTER or dyntype == DynType.FILTEREXACT
    )
  )
  if not is_servo and gaintype != GainType.PID:
    return 0.0

  # site transmission with refsite and purely rotational gear
  if trntype == TrnType.SITE and trnid[1] >= 0 and gear[0] == 0.0 and gear[1] == 0.0 and gear[2] == 0.0:
    rot_gear = wp.vec3(gear[3], gear[4], gear[5])
    return wp.static(2.0 * wp.pi) * wp.length(rot_gear)

  # joint transmission on a ball joint
  if trntype == TrnType.JOINT or trntype == TrnType.JOINTINPARENT:
    if jnt_type[trnid[0]] == JointType.BALL:
      lin_gear = wp.vec3(gear[0], gear[1], gear[2])
      return wp.static(2.0 * wp.pi) * wp.length(lin_gear)

  return 0.0


@wp.func
def _slew_limit(
  # In:
  u: float,
  u_prev: float,
  slew_s: float,
  dt: float,
  period: float,
) -> Tuple[float, float]:
  # wrap setpoint nearest previous state before clamping rate
  if period > 0.0:
    u -= period * wp.round((u - u_prev) / period)
  slew = slew_s * dt
  u_eff = wp.clamp(u, u_prev - slew, u_prev + slew)
  return u_eff, (u_eff - u_prev) / dt


@cache_kernel
def _next_activation(disable_actuator: bool = False):
  @wp.kernel(module="unique", module_options={"enable_backward": False})
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableactuator: int,
    jnt_type: wp.array[int],
    actuator_trntype: wp.array[int],
    actuator_dyntype: wp.array[int],
    actuator_gaintype: wp.array[int],
    actuator_biastype: wp.array[int],
    actuator_actadr: wp.array[int],
    actuator_actnum: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_dynprm: wp.array2d[vec10],
    actuator_gainprm: wp.array2d[vec10],
    actuator_biasprm: wp.array2d[vec10],
    actuator_actlimited: wp.array[bool],
    actuator_actrange: wp.array2d[wp.vec2],
    actuator_group: wp.array[int],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    act_in: wp.array2d[float],
    act_dot_in: wp.array2d[float],
    actuator_length_in: wp.array2d[float],
    actuator_velocity_in: wp.array2d[float],
    # In:
    act_dot_scale: float,
    limit: bool,
    # Data out:
    act_out: wp.array2d[float],
  ):
    worldid, uid = wp.tid()
    opt_timestep_id = worldid % opt_timestep.shape[0]
    actuator_dynprm_id = worldid % actuator_dynprm.shape[0]
    actuator_actrange_id = worldid % actuator_actrange.shape[0]
    actuator_gainprm_id = worldid % actuator_gainprm.shape[0]
    actuator_biasprm_id = worldid % actuator_biasprm.shape[0]

    actadr = actuator_actadr[uid]
    actnum = actuator_actnum[uid]
    dyntype = actuator_dyntype[uid]

    act_dot_mask = 1.0
    if wp.static(disable_actuator):
      if util_misc.actuator_disabled(opt_disableactuator, actuator_group[uid]):
        act_dot_mask = 0.0

    if not limit:
      # rk4 stage: explicit euler with the stage-scaled timestep, as in mj_RungeKutta; the exact
      # integration of filterexact and dcmotor states only applies to the final advance
      h = act_dot_scale * opt_timestep[opt_timestep_id]
      for j in range(actadr, actadr + actnum):
        act_out[worldid, j] = act_in[worldid, j] + act_dot_mask * act_dot_in[worldid, j] * h
      return

    if dyntype == DynType.DCMOTOR:
      dynprm = actuator_dynprm[actuator_dynprm_id, uid]
      gainprm = actuator_gainprm[actuator_gainprm_id, uid]
      biasprm = actuator_biasprm[actuator_biasprm_id, uid]
      slots = util_misc.dcmotor_slots(dynprm, gainprm)

      for j in range(actadr, actadr + actnum):
        offset = j - actadr
        act = act_in[worldid, j]
        act_dot = act_dot_mask * act_dot_in[worldid, j]

        if offset == slots[4]:  # current
          R = gainprm[0]
          te = wp.max(MJ_MINVAL, dynprm[0])
          act = act + act_dot * te * (1.0 - wp.exp(-opt_timestep[opt_timestep_id] / te))
        elif offset == slots[3]:  # bristle
          # bristle ZOH ignores act_dot, so skip explicitly when disabled
          if act_dot_mask != 0.0:
            F_C = biasprm[3]
            F_S = biasprm[4]
            v_S = biasprm[5]
            sigma0 = dynprm[5]
            velocity = actuator_velocity_in[worldid, uid]
            g = util_misc.lugre_stribeck(velocity, F_C, F_S, v_S)

            a = -sigma0 * wp.abs(velocity) / wp.max(MJ_MINVAL, g)
            h = opt_timestep[opt_timestep_id]
            exp_ah = wp.exp(a * h)
            int_h = h
            if wp.abs(a) > MJ_MINVAL:
              int_h = (exp_ah - 1.0) / a
            act = exp_ah * act + int_h * velocity
        elif offset == slots[1]:  # integral
          act = act + act_dot * opt_timestep[opt_timestep_id]
          Imax = dynprm[8]
          if Imax > 0.0:
            act = wp.clamp(act, -Imax, Imax)
        else:  # temperature and slew
          act = act + act_dot * opt_timestep[opt_timestep_id]

        act_out[worldid, j] = act
    else:
      for j in range(actadr, actadr + actnum):
        act = next_act(
          opt_timestep[opt_timestep_id],
          dyntype,
          actuator_dynprm[actuator_dynprm_id, uid],
          actuator_actrange[actuator_actrange_id, uid],
          act_in[worldid, j],
          act_dot_mask * act_dot_in[worldid, j],
          act_dot_scale,
          limit and actuator_actlimited[uid],
        )
        if limit and (dyntype == DynType.INTEGRATOR or dyntype == DynType.FILTER or dyntype == DynType.FILTEREXACT):
          gaintype = actuator_gaintype[uid]
          biastype = actuator_biastype[uid]
          gainprm = actuator_gainprm[actuator_gainprm_id, uid]
          biasprm = actuator_biasprm[actuator_biasprm_id, uid]
          trntype = actuator_trntype[uid]
          trnid = actuator_trnid[uid]
          gear = actuator_gear[worldid % actuator_gear.shape[0], uid]
          period = _wrap_period(
            jnt_type,
            trntype,
            dyntype,
            gaintype,
            biastype,
            trnid,
            gainprm,
            biasprm,
            gear,
          )
          if period > 0.0:
            length = actuator_length_in[worldid, uid]
            err = act - length
            act -= period * wp.round(err / period)

        act_out[worldid, j] = act

  return kernel


@wp.kernel
def _next_time(
  # Model:
  opt_timestep: wp.array[float],
  # Data in:
  time_in: wp.array[float],
  # Data out:
  time_out: wp.array[float],
):
  worldid = wp.tid()
  time_out[worldid] = time_in[worldid] + opt_timestep[worldid % opt_timestep.shape[0]]


@cache_kernel
def _check_overflow_builder(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def _check_overflow(
    # Data in:
    nefc_in: wp.array[int],
    nworld_in: int,
    naconmax_in: int,
    njmax_in: int,
    nacon_in: wp.array[int],
    ncollision_in: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
  ):
    worldid = wp.tid()
    nefc = nefc_in[worldid]

    if nefc > njmax_in:
      if wp.static(bool(warn_overflow & OverflowType.NEFC)):
        wp.printf(
          "nefc overflow - please increase njmax beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NEFC (or = 0 for all)\n",
          njmax_in,
        )
      overflow_out[worldid] = overflow_out[worldid] | OverflowType.NEFC

    ncollision = ncollision_in[0]
    if ncollision > naconmax_in:
      if worldid == 0 and wp.static(bool(warn_overflow & OverflowType.BROADPHASE)):
        wp.printf(
          "broadphase overflow - please increase nconmax beyond %u or naconmax beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
          naconmax_in // nworld_in,
          naconmax_in,
        )
      overflow_out[worldid] = overflow_out[worldid] | OverflowType.BROADPHASE

    nacon = nacon_in[0]
    if nacon > naconmax_in:
      if worldid == 0 and wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)):
        wp.printf(
          "narrowphase overflow - please increase nconmax beyond %u or naconmax beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
          naconmax_in // nworld_in,
          naconmax_in,
        )
      overflow_out[worldid] = overflow_out[worldid] | OverflowType.NARROWPHASE

  return _check_overflow


@wp.kernel
def _compute_flex_awake(
  # Model:
  ntree: int,
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_plasticadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  ntree_awake_in: wp.array[int],
  body_awake_in: wp.array2d[int],
  # Out:
  flex_awake_out: wp.array2d[bool],
):
  """Computes whole-flex awake mask matching mj_sleepState(mjOBJ_FLEX)."""
  worldid, f = wp.tid()
  if flex_plasticadr[f] < 0:
    flex_awake_out[worldid, f] = False
    return
  if ntree_awake_in[worldid] >= ntree:
    flex_awake_out[worldid, f] = True
    return

  if flex_interp[f] != 0:
    adr = flex_nodeadr[f]
    num = flex_nodenum[f]
    for i in range(num):
      b = flex_nodebodyid[adr + i]
      if b >= 0 and body_treeid[b] >= 0 and body_awake_in[worldid, b] == SleepState.AWAKE:
        flex_awake_out[worldid, f] = True
        return
  else:
    adr = flex_vertadr[f]
    num = flex_vertnum[f]
    for i in range(num):
      b = flex_vertbodyid[adr + i]
      if b >= 0 and body_treeid[b] >= 0 and body_awake_in[worldid, b] == SleepState.AWAKE:
        flex_awake_out[worldid, f] = True
        return

  if flex_rod_has_twist[f]:
    eadr = flex_rod_edgeadr[f]
    nedge = flex_rod_edgenum[f]
    for e in range(nedge):
      j = flex_rodedge_jnt[eadr + e]
      if j >= 0:
        b = jnt_bodyid[j]
        if b >= 0 and body_treeid[b] >= 0 and body_awake_in[worldid, b] == SleepState.AWAKE:
          flex_awake_out[worldid, f] = True
          return

  flex_awake_out[worldid, f] = False


@cache_kernel
def _next_rod_twist(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    flex_vertadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_rod_is_chain: wp.array[bool],
    flex_rod_root_clamped: wp.array[bool],
    flex_rod_tail_clamped: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_vert: wp.array[wp.vec2i],
    # Data in:
    plastic_in: wp.array2d[float],
    xquat_in: wp.array2d[wp.quat],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_rod_ref_ok_in: wp.array2d[bool],
    flex_rod_frame0_loc_in: wp.array3d[wp.vec3],
    flex_rod_frame0_ref_in: wp.array3d[wp.vec3],
    flex_rod_tail_loc_in: wp.array3d[wp.vec3],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    """Carries per-edge (t_e, u_e) reference directors and unwrapped dpsi_h of 1D DER rods."""
    worldid, flexid = wp.tid()
    if not flex_rod_is_chain[flexid] or not flex_rod_ref_ok_in[worldid, flexid]:
      return
    padr = flex_plasticadr[flexid]
    eadr = flex_rod_edgeadr[flexid]
    nedge = flex_rod_edgenum[flexid]
    nhinge = nedge - 1
    if padr < 0 or eadr < 0 or nhinge <= 0:
      return

    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, flexid]:
        return

    # Validate all edges and hinge parallel transports before mutating plastic_out.
    z3 = wp.vec3(0.0)
    ok0, _anc0, _tp0, t_prev, u_prev, _vp0, _l0 = support.rod_chain_edge_director(
      flex_vertadr,
      flex_plasticadr,
      flex_vertbodyid,
      flex_rod_root_clamped,
      flex_rod_tail_clamped,
      flex_rod_edgeadr,
      flex_rod_edgenum,
      flex_rodedge_vert,
      plastic_in,
      xquat_in,
      flexvert_xpos_in,
      flex_rod_frame0_loc_in,
      flex_rod_frame0_ref_in,
      flex_rod_tail_loc_in,
      worldid,
      flexid,
      0,
      z3,
      z3,
    )
    if not ok0:
      return
    for h in range(nhinge):
      ok1, _anc1, _tp1, t_cur, u_cur, _vp1, _l1 = support.rod_chain_edge_director(
        flex_vertadr,
        flex_plasticadr,
        flex_vertbodyid,
        flex_rod_root_clamped,
        flex_rod_tail_clamped,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_vert,
        plastic_in,
        xquat_in,
        flexvert_xpos_in,
        flex_rod_frame0_loc_in,
        flex_rod_frame0_ref_in,
        flex_rod_tail_loc_in,
        worldid,
        flexid,
        h + 1,
        t_prev,
        u_prev,
      )
      if not ok1:
        return
      ok_pth, _ut, _vt = support.rod_parallel_transport(t_prev, t_cur, u_prev)
      if not ok_pth:
        return
      t_prev = t_cur
      u_prev = u_cur

    # Write [6*nedge (t_e, u_e) | nhinge unwrapped dpsi_h]; read-before-write keeps in-place safe.
    anc_prev = bool(False)
    t_prev = z3
    u_prev = z3
    for e in range(nedge):
      _ok_e, anc_cur, _tp_e, t_cur, u_cur, _v_cur, _l_e = support.rod_chain_edge_director(
        flex_vertadr,
        flex_plasticadr,
        flex_vertbodyid,
        flex_rod_root_clamped,
        flex_rod_tail_clamped,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_vert,
        plastic_in,
        xquat_in,
        flexvert_xpos_in,
        flex_rod_frame0_loc_in,
        flex_rod_frame0_ref_in,
        flex_rod_tail_loc_in,
        worldid,
        flexid,
        e,
        t_prev,
        u_prev,
      )
      if e > 0:
        h = e - 1
        _ok_pth, u_trans, v_trans = support.rod_parallel_transport(t_prev, t_cur, u_prev)
        dpsi_h = wp.atan2(wp.dot(u_cur, v_trans), wp.dot(u_cur, u_trans))
        if anc_prev and anc_cur:
          psi_prev = plastic_in[worldid, padr + 6 * nedge + h]
          jump = dpsi_h - psi_prev
          dpsi_h -= 2.0 * wp.pi * wp.round(jump / (2.0 * wp.pi))
        plastic_out[worldid, padr + 6 * nedge + h] = dpsi_h
      plastic_out[worldid, padr + 6 * e + 0] = t_cur[0]
      plastic_out[worldid, padr + 6 * e + 1] = t_cur[1]
      plastic_out[worldid, padr + 6 * e + 2] = t_cur[2]
      plastic_out[worldid, padr + 6 * e + 3] = u_cur[0]
      plastic_out[worldid, padr + 6 * e + 4] = u_cur[1]
      plastic_out[worldid, padr + 6 * e + 5] = u_cur[2]
      anc_prev = anc_cur
      t_prev = t_cur
      u_prev = u_cur

  return kernel


@cache_kernel
def _next_plastic_joint(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    ntree: int,
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    jnt_plasticadr: wp.array[int],
    jnt_springyield: wp.array2d[float],
    # Data in:
    ntree_awake_in: wp.array[int],
    qpos_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    body_awake_in: wp.array2d[int],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    worldid, jntid = wp.tid()
    padr = jnt_plasticadr[jntid]
    if padr < 0:
      return
    if wp.static(enable_sleep):
      if ntree_awake_in[worldid] < ntree and body_awake_in[worldid, jnt_bodyid[jntid]] != SleepState.AWAKE:
        return
    yield_ = wp.max(0.0, jnt_springyield[worldid % jnt_springyield.shape[0], jntid])

    qadr = jnt_qposadr[jntid]
    jnttype = jnt_type[jntid]

    if jnttype == JointType.SLIDE or jnttype == JointType.HINGE:
      q = qpos_in[worldid, qadr]
      x = q - plastic_in[worldid, padr]
      if x > yield_:
        plastic_out[worldid, padr] = q - yield_
      elif x < -yield_:
        plastic_out[worldid, padr] = q + yield_
    elif jnttype == JointType.BALL:
      quat = wp.normalize(
        wp.quat(
          qpos_in[worldid, qadr + 0],
          qpos_in[worldid, qadr + 1],
          qpos_in[worldid, qadr + 2],
          qpos_in[worldid, qadr + 3],
        )
      )
      qspring = wp.quat(
        plastic_in[worldid, padr + 0],
        plastic_in[worldid, padr + 1],
        plastic_in[worldid, padr + 2],
        plastic_in[worldid, padr + 3],
      )
      dif_rot = math.quat_sub(quat, qspring)
      r_rot = wp.length(dif_rot)
      if r_rot > yield_:
        qspring_new = math.quat_integrate(qspring, dif_rot, math.safe_div(r_rot - yield_, r_rot))
        plastic_out[worldid, padr + 0] = qspring_new[0]
        plastic_out[worldid, padr + 1] = qspring_new[1]
        plastic_out[worldid, padr + 2] = qspring_new[2]
        plastic_out[worldid, padr + 3] = qspring_new[3]

  return kernel


@cache_kernel
def _next_plastic_tendon(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    ntree: int,
    opt_timestep: wp.array[float],
    jnt_qposadr: wp.array[int],
    tendon_adr: wp.array[int],
    tendon_num: wp.array[int],
    tendon_plasticadr: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_springyield: wp.array2d[float],
    wrap_type: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    # Data in:
    ntree_awake_in: wp.array[int],
    qpos_in: wp.array2d[float],
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    worldid, tenid = wp.tid()
    padr = tendon_plasticadr[tenid]
    if padr < 0:
      return
    if wp.static(enable_sleep):
      if ntree_awake_in[worldid] < ntree:
        treenum = tendon_treenum[tenid]
        if treenum == 0:
          return
        if treenum <= 2:
          tid = tendon_treeid[tenid]
          if treenum == 1:
            if tree_awake_in[worldid, tid[0]] == 0:
              return
          elif tree_awake_in[worldid, tid[0]] == 0 and tree_awake_in[worldid, tid[1]] == 0:
            return
    yield_ = wp.max(0.0, tendon_springyield[worldid % tendon_springyield.shape[0], tenid])

    adr = tendon_adr[tenid]
    L_next = float(0.0)
    if wrap_type[adr] == WrapType.JOINT:
      num = tendon_num[tenid]
      for j in range(num):
        L_next += wrap_prm[worldid % wrap_prm.shape[0], adr + j] * qpos_in[worldid, jnt_qposadr[wrap_objid[adr + j]]]
    else:
      rownnz = ten_J_rownnz[tenid]
      rowadr = ten_J_rowadr[tenid]
      timestep = opt_timestep[worldid % opt_timestep.shape[0]]
      dL_dt = float(0.0)
      for k in range(rownnz):
        sparseid = rowadr + k
        dL_dt += ten_J_in[worldid, sparseid] * qvel_in[worldid, ten_J_colind[sparseid]]
      L_next = ten_length_in[worldid, tenid] + timestep * dL_dt

    lower = plastic_in[worldid, padr + 0]
    upper = plastic_in[worldid, padr + 1]
    x = wp.where(L_next > upper, L_next - upper, wp.where(L_next < lower, L_next - lower, 0.0))
    if x > yield_:
      delta = x - yield_
      if lower != 0.0 or upper <= 0.0:
        plastic_out[worldid, padr + 0] = lower + delta
      plastic_out[worldid, padr + 1] = upper + delta
    elif x < -yield_:
      delta = x + yield_
      plastic_out[worldid, padr + 0] = lower + delta
      plastic_out[worldid, padr + 1] = upper + delta

  return kernel


@wp.func
def _face_trpk(g: vec6, metric: passive.mat66, a: int, b: int, c: int) -> float:
  dab = g[a] + g[b] - g[c]
  dac = g[a] + g[c] - g[b]
  dbc = g[b] + g[c] - g[a]
  return 0.5 * (dab * dab * metric[a, b] + dac * dac * metric[a, c] + dbc * dbc * metric[b, c])


@wp.func
def _gram_det_3d(q: vec6) -> Tuple[float, vec6]:
  a = q[0]
  b = q[2]
  c = q[4]
  d = 0.5 * (q[0] + q[2] - q[1])
  e = 0.5 * (q[0] + q[4] - q[5])
  f = 0.5 * (q[2] + q[4] - q[3])
  c0 = b * c - f * f
  c1 = a * c - e * e
  c2 = a * b - d * d
  c3 = e * f - c * d
  c4 = d * f - b * e
  c5 = d * e - a * f
  grad = vec6(c0 + c3 + c4, -c3, c1 + c3 + c5, -c5, c2 + c4 + c5, -c4)
  return a * c0 + d * c3 + e * c4, grad


@cache_kernel
def _next_plastic_flex_stretch(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flexedge_length0: wp.array[float],
    flex_stiffness: wp.array[float],
    flex_yield: wp.array[wp.vec2],
    flex_elemflexid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
    flex_hessian_valid_out: wp.array2d[bool],
  ):
    worldid, elemid = wp.tid()
    f = flex_elemflexid[elemid]
    padr_base = flex_plasticadr[f]
    if padr_base < 0:
      return
    dim = flex_dim[f]
    if (dim != 2 and dim != 3) or flex_interp[f] != 0 or (flex_plasticmode[f] & 2) == 0:
      return
    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, f]:
        return

    yield_ = wp.max(0.0, flex_yield[f][0])
    local_elemid = elemid - flex_elemadr[f]
    nedge = 3 if dim == 2 else 6
    stride = 21 if dim == 2 else 24
    padr = padr_base + local_elemid * nedge
    vbase = flex_vertadr[f]
    ebase = flex_edgeadr[f]
    elem_data_adr = flex_elemdataadr[f] + local_elemid * (dim + 1)
    ee_base = flex_elemedgeadr[f] + local_elemid * nedge
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    xpos_next = passive.mat43()
    for v in range(dim + 1):
      vi = flex_elem[elem_data_adr + v]
      gvert = vbase + vi
      vel = passive.flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        qvel_in,
        worldid,
        gvert,
      )
      xpos_next[v] = flexvert_xpos_in[worldid, gvert] + timestep * vel

    edges = passive.stretch_edge_endpoints(dim)
    g = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sp = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    s_el = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    for e in range(nedge):
      dx = xpos_next[edges[e, 0]] - xpos_next[edges[e, 1]]
      L_sq = wp.dot(dx, dx)
      L0 = flexedge_length0[ebase + flex_elemedge[ee_base + e]]
      g_e = L0 * L0
      sp_e = plastic_in[worldid, padr + e]
      g[e] = g_e
      sp[e] = sp_e
      s_el[e] = L_sq - g_e - sp_e

    stiff_adr = stiffness_adr_base + stride * local_elemid
    metric, f_vec = passive.stretch_elasticity(flex_stiffness, stiff_adr, s_el, nedge)
    h_vec = passive.stretch_tension(metric, g, nedge)

    g_h = wp.dot(g, h_vec)
    if wp.abs(g_h) <= MJ_MINVAL:
      return
    alpha = wp.dot(g, f_vec) / g_h

    s_dev = s_el - alpha * g
    f_dev = f_vec - alpha * h_vec

    trPK = float(0.0)
    for a in range(nedge):
      trPK += g[a] * g[a] * metric[a, a]
    if dim == 2:
      trPK += _face_trpk(g, metric, 0, 1, 2)
    else:
      trPK += _face_trpk(g, metric, 0, 1, 2)
      trPK += _face_trpk(g, metric, 0, 4, 5)
      trPK += _face_trpk(g, metric, 1, 3, 5)
      trPK += _face_trpk(g, metric, 2, 3, 4)
      s0 = g[0] + g[3]
      s1 = g[1] + g[4]
      s2 = g[2] + g[5]
      d03 = s1 - s2
      d14 = s2 - s0
      d25 = s0 - s1
      trPK += 0.5 * (d03 * d03 * metric[0, 3] + d14 * d14 * metric[1, 4] + d25 * d25 * metric[2, 5])

    mu_t = (trPK - g_h / float(dim)) / float(nedge - 1)
    if mu_t <= MJ_MINVAL:
      return

    dev_norm_sq = wp.max(0.0, wp.dot(s_dev, f_dev) / (4.0 * mu_t))
    alpha_pos = wp.max(0.0, alpha) if dim == 2 else 0.0
    eps_eq = wp.sqrt((2.0 * dev_norm_sq) / 3.0 + alpha_pos * alpha_pos)
    if eps_eq > yield_:
      scale = 1.0 - math.safe_div(yield_, eps_eq)
      if dim == 2:
        for e in range(3):
          s_p = sp[e] + scale * (s_dev[e] + alpha_pos * g[e])
          plastic_out[worldid, padr + e] = wp.max(s_p, -0.99 * g[e])
      else:
        sp_dev = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        for e in range(6):
          sp_dev[e] = sp[e] + scale * s_dev[e]
        beta = wp.dot(h_vec, sp_dev) / g_h
        sp_dev = sp_dev - beta * g

        # Normalize by max(g) for scale invariance and use w = cbrt(q + sqrt(q^2 - m2^3))
        # to avoid R^2 overflow in float32 near yield onset (tiny m2).
        g_max = wp.max(wp.max(wp.max(g[0], g[1]), wp.max(g[2], g[3])), wp.max(g[4], g[5]))
        u = float(1.0)
        if g_max > MJ_MINVAL:
          inv_g = 1.0 / g_max
          g_hat = g * inv_g
          sp_hat = sp_dev * inv_g
          c3, _ = _gram_det_3d(g_hat)
          c0, grad = _gram_det_3d(sp_hat)
          c1 = wp.dot(grad, g_hat)
          if c3 > MJ_MINVAL:
            m2 = wp.max(0.0, -c1 / (3.0 * c3))
            q = (c3 - c0) / (2.0 * c3)
            m2_cubed = m2 * m2 * m2
            q2 = q * q
            if q >= 0.0 and q2 >= m2_cubed:
              w = wp.pow(q + wp.sqrt(wp.max(0.0, q2 - m2_cubed)), 1.0 / 3.0)
              u = w + (m2 / w if w > MJ_MINVAL else 0.0)
            elif m2 > MJ_MINVAL:
              m_val = wp.sqrt(m2)
              R = q / (m_val * m2)
              u = 2.0 * m_val * wp.cos(wp.acos(wp.clamp(R, -1.0, 1.0)) / 3.0)
        for e in range(6):
          plastic_out[worldid, padr + e] = wp.max(sp_dev[e] + (u - 1.0) * g[e], -0.99 * g[e])
      flex_hessian_valid_out[worldid, f] = False

  return kernel


@cache_kernel
def _next_plastic_flex_bend(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_edgeflap: wp.array[wp.vec2i],
    flexedge_length0: wp.array[float],
    flex_stiffness: wp.array[float],
    flex_bending: wp.array[float],
    flex_yield: wp.array[wp.vec2],
    flex_edgeflexid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    worldid, edgeid = wp.tid()
    f = flex_edgeflexid[edgeid]
    padr_base = flex_plasticadr[f]
    if padr_base < 0:
      return
    mode = flex_plasticmode[f]
    if flex_dim[f] != 2 or flex_interp[f] != 0 or (mode & 1) == 0:
      return
    bending_adr_base = flex_bendingadr[f]
    stiffness_adr_base = flex_stiffnessadr[f]
    if bending_adr_base < 0 or stiffness_adr_base < 0:
      return
    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, f]:
        return
    thickness = flex_stiffness[stiffness_adr_base + 6]
    if thickness <= MJ_MINVAL:
      return
    flap = flex_edgeflap[edgeid]
    if flap[1] == -1:
      return

    eid = edgeid - flex_edgeadr[f]

    edge = flex_edge[edgeid]
    vbase = flex_vertadr[f]
    v = wp.vec4i(vbase + edge[0], vbase + edge[1], vbase + flap[0], vbase + flap[1])

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    vpos = passive.mat43()
    for j in range(4):
      vel = passive.flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        qvel_in,
        worldid,
        v[j],
      )
      vpos[j] = flexvert_xpos_in[worldid, v[j]] + timestep * vel

    ok, theta, _grad = passive.dihedral_angle_grad(vpos[0], vpos[1], vpos[2], vpos[3])
    if not ok:
      return

    ed0 = vpos[1] - vpos[0]
    ed1 = vpos[2] - vpos[0]
    ed2 = vpos[3] - vpos[0]
    n1 = wp.cross(ed0, ed1)
    n2 = wp.cross(ed2, ed0)
    l0 = flexedge_length0[edgeid]
    if l0 <= MJ_MINVAL:
      return

    yield_ = wp.max(0.0, flex_yield[f][1])
    kappa_yield = 2.0 * yield_ / thickness
    theta_yield = 0.5 * (wp.length(n1) + wp.length(n2)) / l0 * kappa_yield

    stretch_pnum = 3 * flex_elemnum[f] if (mode & 2) != 0 else 0
    padr = padr_base + stretch_pnum + eid
    b_p = plastic_in[worldid, padr]
    theta_el = passive.wrap_angle(theta - (flex_bending[bending_adr_base + eid] + b_p))
    if theta_el > theta_yield:
      plastic_out[worldid, padr] = passive.wrap_angle(b_p + theta_el - theta_yield)
    elif theta_el < -theta_yield:
      plastic_out[worldid, padr] = passive.wrap_angle(b_p + theta_el + theta_yield)

  return kernel


@cache_kernel
def _next_plastic_flex_cage_stretch(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_yield: wp.array[wp.vec2],
    flex_cageelemadr: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedgelen0: wp.array[float],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
    flex_hessian_valid_out: wp.array2d[bool],
  ):
    worldid, cageelemid = wp.tid()
    f = flex_cageelemflexid[cageelemid]
    if f < 0:
      return
    padr_base = flex_plasticadr[f]
    if padr_base < 0:
      return
    if flex_interp[f] >= 0 or (flex_plasticmode[f] & 2) == 0:
      return
    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, f]:
        return
    local_t = cageelemid - flex_cageelemadr[f]
    stiff_adr = stiffness_adr_base + 21 * local_t
    if flex_stiffness[stiff_adr] == 0.0:
      return

    yield_ = wp.max(0.0, flex_yield[f][0])
    padr = padr_base + 3 * local_t
    nbase = flex_nodeadr[f]
    ebase = flex_cageedgeadr[f]
    elem = flex_cageelem[cageelemid]
    te = flex_cageelemedge[cageelemid]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    xpos_next = passive.mat43()
    for v in range(3):
      gnode = nbase + elem[v]
      vel = passive.flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_nodebodyid,
        subtree_com_in,
        cdof_in,
        flexnode_xpos_in,
        qvel_in,
        worldid,
        gnode,
      )
      xpos_next[v] = flexnode_xpos_in[worldid, gnode] + timestep * vel

    edges = passive.stretch_edge_endpoints(2)
    g = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    s_el = vec6(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    for e in range(3):
      dx = xpos_next[edges[e, 0]] - xpos_next[edges[e, 1]]
      L_sq = wp.dot(dx, dx)
      L0 = flex_cageedgelen0[ebase + te[e]]
      g_e = L0 * L0
      g[e] = g_e
      s_el[e] = L_sq - g_e - plastic_in[worldid, padr + e]

    metric, f_vec = passive.stretch_elasticity(flex_stiffness, stiff_adr, s_el, 3)
    h_vec = passive.stretch_tension(metric, g, 3)

    g_h = wp.dot(g, h_vec)
    if wp.abs(g_h) <= MJ_MINVAL:
      return
    alpha = wp.dot(g, f_vec) / g_h

    s_dev = s_el - alpha * g
    f_dev = f_vec - alpha * h_vec

    trPK = float(0.0)
    for a in range(3):
      trPK += g[a] * g[a] * metric[a, a]
    trPK += _face_trpk(g, metric, 0, 1, 2)

    mu_t = (trPK - g_h / 2.0) / 2.0
    if mu_t <= MJ_MINVAL:
      return

    dev_norm_sq = wp.max(0.0, wp.dot(s_dev, f_dev) / (4.0 * mu_t))
    alpha_pos = wp.max(0.0, alpha)
    eps_eq = wp.sqrt((2.0 * dev_norm_sq) / 3.0 + alpha_pos * alpha_pos)
    if eps_eq > yield_:
      scale = 1.0 - math.safe_div(yield_, eps_eq)
      for e in range(3):
        s_p = plastic_in[worldid, padr + e] + scale * (s_dev[e] + alpha_pos * g[e])
        plastic_out[worldid, padr + e] = wp.max(s_p, -0.99 * g[e])
      flex_hessian_valid_out[worldid, f] = False

  return kernel


@cache_kernel
def _next_plastic_flex_cage_bend(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_bending: wp.array[float],
    flex_yield: wp.array[wp.vec2],
    flex_cageelemnum: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageedge: wp.array[wp.vec2i],
    flex_cageedgeflap: wp.array[wp.vec2i],
    flex_cageedgelen0: wp.array[float],
    flex_cageedgeflexid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    worldid, cageedgeid = wp.tid()
    f = flex_cageedgeflexid[cageedgeid]
    if f < 0:
      return
    padr_base = flex_plasticadr[f]
    if padr_base < 0:
      return
    mode = flex_plasticmode[f]
    if flex_interp[f] >= 0 or (mode & 1) == 0:
      return
    bending_adr_base = flex_bendingadr[f]
    stiffness_adr_base = flex_stiffnessadr[f]
    if bending_adr_base < 0 or stiffness_adr_base < 0:
      return
    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, f]:
        return
    thickness = flex_stiffness[stiffness_adr_base + 6]
    if thickness <= MJ_MINVAL:
      return
    flap = flex_cageedgeflap[cageedgeid]
    if flap[1] == -1:
      return

    eid = cageedgeid - flex_cageedgeadr[f]
    edge = flex_cageedge[cageedgeid]
    nbase = flex_nodeadr[f]
    v = wp.vec4i(nbase + edge[0], nbase + edge[1], nbase + flap[0], nbase + flap[1])

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    vpos = passive.mat43()
    for j in range(4):
      vel = passive.flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_nodebodyid,
        subtree_com_in,
        cdof_in,
        flexnode_xpos_in,
        qvel_in,
        worldid,
        v[j],
      )
      vpos[j] = flexnode_xpos_in[worldid, v[j]] + timestep * vel

    ok, theta, _grad = passive.dihedral_angle_grad(vpos[0], vpos[1], vpos[2], vpos[3])
    if not ok:
      return

    ed0 = vpos[1] - vpos[0]
    ed1 = vpos[2] - vpos[0]
    ed2 = vpos[3] - vpos[0]
    n1 = wp.cross(ed0, ed1)
    n2 = wp.cross(ed2, ed0)
    l0 = flex_cageedgelen0[cageedgeid]
    if l0 <= MJ_MINVAL:
      return

    yield_ = wp.max(0.0, flex_yield[f][1])
    kappa_yield = 2.0 * yield_ / thickness
    theta_yield = 0.5 * (wp.length(n1) + wp.length(n2)) / l0 * kappa_yield

    stretch_pnum = 3 * flex_cageelemnum[f] if (mode & 2) != 0 else 0
    padr = padr_base + stretch_pnum + eid
    b_p = plastic_in[worldid, padr]
    theta_el = passive.wrap_angle(theta - (flex_bending[bending_adr_base + eid] + b_p))
    if theta_el > theta_yield:
      plastic_out[worldid, padr] = passive.wrap_angle(b_p + theta_el - theta_yield)
    elif theta_el < -theta_yield:
      plastic_out[worldid, padr] = passive.wrap_angle(b_p + theta_el + theta_yield)

  return kernel


@wp.func
def _rod_vert_pos_next(
  # Model:
  body_rootid: wp.array[int],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  dof_parentid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  gvert: int,
  timestep: float,
) -> wp.vec3:
  vel = passive.flex_gather_vert(
    body_rootid,
    body_weldid,
    body_dofnum,
    body_dofadr,
    body_simple,
    dof_parentid,
    flex_vertbodyid,
    subtree_com_in,
    cdof_in,
    flexvert_xpos_in,
    qvel_in,
    worldid,
    gvert,
  )
  return flexvert_xpos_in[worldid, gvert] + timestep * vel


@wp.func
def _rod_edge_next(
  # Model:
  qpos0: wp.array2d[float],
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  jnt_qposadr: wp.array[int],
  dof_parentid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_rodedge_vert: wp.array[wp.vec2i],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  qpos_in: wp.array2d[float],
  qvel_in: wp.array2d[float],
  plastic_in: wp.array2d[float],
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  va: int,
  padr: int,
  eadr: int,
  nhinge: int,
  root_clamped: bool,
  tail_clamped: bool,
  e: int,
  x0: wp.vec3,
  x1: wp.vec3,
  timestep: float,
) -> Tuple[bool, wp.vec3, wp.vec3, wp.vec3, float, float]:
  """Predicted edge tangent, transported Bishop director, length, and twist angle at t_{n+1}."""
  z3 = wp.vec3(0.0)
  de = x1 - x0
  le = wp.length(de)
  if le < MJ_MINVAL:
    return False, z3, z3, z3, 0.0, 0.0
  te = de / le
  has_st, t_s, u_s = support.rod_edge_state(plastic_in, worldid, padr, e)
  if not has_st:
    return False, z3, z3, z3, 0.0, 0.0
  ok_pt, ue, ve = support.rod_parallel_transport(t_s, te, u_s)
  if not ok_pt:
    return False, z3, z3, z3, 0.0, 0.0

  jnt = flex_rodedge_jnt[eadr + e]
  theta_e = float(0.0)
  if jnt >= 0:
    qadr = jnt_qposadr[jnt]
    theta_e = qpos_in[worldid, qadr] - qpos0[worldid % qpos0.shape[0], qadr]
  elif (e == 0 and root_clamped) or (e == nhinge and tail_clamped):
    verts_e = flex_rodedge_vert[eadr + e]
    end_v = verts_e[1] if e == nhinge else verts_e[0]
    bw = body_weldid[flex_vertbodyid[va + end_v]]
    if body_dofnum[bw] > 0:
      omega = wp.vec3(0.0)
      dof_i = body_dofadr[bw] + body_dofnum[bw] - 1
      while dof_i >= 0:
        omega += wp.spatial_top(cdof_in[worldid, dof_i]) * qvel_in[worldid, dof_i]
        dof_i = dof_parentid[dof_i]
      theta_e = timestep * wp.dot(omega, t_s)
  return True, te, ue, ve, le, theta_e


@wp.func
def _rod_edge_valid_next(
  # Data in:
  plastic_in: wp.array2d[float],
  # In:
  worldid: int,
  padr: int,
  e: int,
  x0: wp.vec3,
  x1: wp.vec3,
) -> bool:
  """Returns whether edge e has non-degenerate length and valid parallel transport at t_{n+1}."""
  de = x1 - x0
  le = wp.length(de)
  if le < MJ_MINVAL:
    return False
  te = de / le
  has_st, t_s, u_s = support.rod_edge_state(plastic_in, worldid, padr, e)
  if not has_st:
    return False
  ok_pt, _ue, _ve = support.rod_parallel_transport(t_s, te, u_s)
  return ok_pt


@cache_kernel
def _next_plastic_flex_rod(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    qpos0: wp.array2d[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    jnt_qposadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_bending: wp.array[float],
    flex_yield: wp.array[wp.vec2],
    flex_rigid: wp.array[bool],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_is_box: wp.array[bool],
    flex_rod_root_clamped: wp.array[bool],
    flex_rod_tail_clamped: wp.array[bool],
    flex_rod_box_size: wp.array[wp.vec2],
    flex_rod_hingeadr: wp.array[int],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_vert: wp.array[wp.vec2i],
    flex_rodedge_jnt: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_rod_ref_ok_in: wp.array2d[bool],
    flex_rodhinge_om0_in: wp.array2d[wp.vec2],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    """Advances plastic bending and twist state of 1D flex rods (mj_rodPlasticReturn)."""
    worldid, f = wp.tid()
    if flex_dim[f] != 1 or flex_interp[f] != 0 or flex_rigid[f]:
      return
    padr = flex_plasticadr[f]
    bendingadr = flex_bendingadr[f]
    if padr < 0 or (flex_plasticmode[f] & 1) == 0 or bendingadr < 0:
      return
    nhinge = int(flex_bending[bendingadr])
    if nhinge <= 0:
      return

    va = flex_vertadr[f]
    vertnum = flex_vertnum[f]
    eadr = flex_rod_edgeadr[f]
    nedge = flex_rod_edgenum[f]

    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, f]:
        return

    yield_bend = wp.max(0.0, flex_yield[f][1])
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    # open DER rod chain: combined bending + torsion von Mises radial return mapping
    if flex_rod_has_twist[f]:
      hadr = flex_rod_hingeadr[f]
      if not flex_rod_ref_ok_in[worldid, f] or hadr < 0 or eadr < 0 or nedge != nhinge + 1:
        return

      is_box, box_2d = support.rod_box_size(flex_rod_is_box, flex_rod_box_size, f)
      # TODO(team): remove wp.static once minimum warp-lang fixes NVIDIA/warp#2505.
      if is_box:
        a_box = box_2d[0]
        b_box = box_2d[1]
        if b_box <= wp.static(MJ_MINVAL):
          return
        c1_sec = b_box
        c2_sec = a_box
        arg = 0.5 * wp.pi * a_box / b_box
        ex = wp.exp(-arg)
        sech = 2.0 * ex / (1.0 + ex * ex)
        ct_sec = 2.0 * b_box * (1.0 - (8.0 / (wp.pi * wp.pi)) * sech)
      else:
        r_sec = flex_radius[f]
        if r_sec <= wp.static(MJ_MINVAL):
          return
        c1_sec = r_sec
        c2_sec = r_sec
        ct_sec = r_sec

      # Pass 1: validate edge lengths and parallel transport before mutating plastic_out.
      x_prev = _rod_vert_pos_next(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        qvel_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        va + flex_rodedge_vert[eadr + 0][0],
        timestep,
      )
      for e in range(nedge):
        x_cur = _rod_vert_pos_next(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          qvel_in,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          va + flex_rodedge_vert[eadr + e][1],
          timestep,
        )
        if not _rod_edge_valid_next(plastic_in, worldid, padr, e, x_prev, x_cur):
          return
        x_prev = x_cur

      # Pass 2: stream hinges and apply radial return mapping.
      root_clamped = flex_rod_root_clamped[f]
      tail_clamped = flex_rod_tail_clamped[f]
      x_h0 = _rod_vert_pos_next(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        qvel_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        va + flex_rodedge_vert[eadr + 0][0],
        timestep,
      )
      x_h1 = _rod_vert_pos_next(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        qvel_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        va + flex_rodedge_vert[eadr + 0][1],
        timestep,
      )
      _ok0, t0, u0, v0, l0, theta0 = _rod_edge_next(
        qpos0,
        body_weldid,
        body_dofnum,
        body_dofadr,
        jnt_qposadr,
        dof_parentid,
        flex_vertbodyid,
        flex_rodedge_vert,
        flex_rodedge_jnt,
        qpos_in,
        qvel_in,
        plastic_in,
        cdof_in,
        worldid,
        va,
        padr,
        eadr,
        nhinge,
        root_clamped,
        tail_clamped,
        0,
        x_h0,
        x_h1,
        timestep,
      )

      bp_base = padr + 6 * nedge + nhinge
      inv_sqrt3 = wp.static(1.0 / (3.0**0.5))

      for h in range(nhinge):
        x_h2 = _rod_vert_pos_next(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          qvel_in,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          va + flex_rodedge_vert[eadr + h + 1][1],
          timestep,
        )
        _ok1, t1, u1, v1, l1, theta1 = _rod_edge_next(
          qpos0,
          body_weldid,
          body_dofnum,
          body_dofadr,
          jnt_qposadr,
          dof_parentid,
          flex_vertbodyid,
          flex_rodedge_vert,
          flex_rodedge_jnt,
          qpos_in,
          qvel_in,
          plastic_in,
          cdof_in,
          worldid,
          va,
          padr,
          eadr,
          nhinge,
          root_clamped,
          tail_clamped,
          h + 1,
          x_h1,
          x_h2,
          timestep,
        )
        ok_kb, kb_h = support.rod_hinge_kb(x_h0, x_h1, x_h2)
        if ok_kb:
          ok_pth, u_trans, v_trans = support.rod_parallel_transport(t0, t1, u0)
          if ok_pth:
            dpsi_h = wp.atan2(wp.dot(u1, v_trans), wp.dot(u1, u_trans))
            psi_prev = plastic_in[worldid, padr + 6 * nedge + h]
            dpsi_h -= 2.0 * wp.pi * wp.round((dpsi_h - psi_prev) / (2.0 * wp.pi))

            c0 = wp.cos(theta0)
            s0 = wp.sin(theta0)
            c1 = wp.cos(theta1)
            s1 = wp.sin(theta1)
            om0_0 = wp.dot(kb_h, u0)
            om0_1 = wp.dot(kb_h, v0)
            om1_0 = wp.dot(kb_h, u1)
            om1_1 = wp.dot(kb_h, v1)
            w1_avg = 0.5 * ((c0 * om0_0 + s0 * om0_1) + (c1 * om1_0 + s1 * om1_1))
            w2_avg = 0.5 * ((-s0 * om0_0 + c0 * om0_1) + (-s1 * om1_0 + c1 * om1_1))

            om0_h = flex_rodhinge_om0_in[worldid, hadr + h]
            bp_idx = bp_base + 3 * h
            bp0 = plastic_in[worldid, bp_idx + 0]
            bp1 = plastic_in[worldid, bp_idx + 1]
            bp2 = plastic_in[worldid, bp_idx + 2]
            dw1 = w1_avg - (om0_h[0] + bp0)
            dw2 = w2_avg - (om0_h[1] + bp1)
            kt = flex_bending[bendingadr + 1 + ROD_HINGE_SIZE * h + 8]
            dtheta = ((theta1 - theta0 + dpsi_h) - bp2) if kt > 0.0 else 0.0

            inv_lbar = 2.0 / (l0 + l1)
            e1 = c1_sec * dw1 * inv_lbar
            e2 = c2_sec * dw2 * inv_lbar
            et = (ct_sec * dtheta * inv_lbar) * inv_sqrt3 if kt > 0.0 else 0.0
            eps_eq = wp.sqrt(e1 * e1 + e2 * e2 + et * et)
            if eps_eq > yield_bend:
              scale = 1.0 - yield_bend / eps_eq
              plastic_out[worldid, bp_idx + 0] = bp0 + scale * dw1
              plastic_out[worldid, bp_idx + 1] = bp1 + scale * dw2
              if kt > 0.0:
                plastic_out[worldid, bp_idx + 2] = bp2 + scale * dtheta

        x_h0 = x_h1
        x_h1 = x_h2
        t0 = t1
        u0 = u1
        v0 = v1
        l0 = l1
        theta0 = theta1
      return

    # non-DER 1D rod: single-hinge curvature magnitude and hinge-pair curvature/dihedral torsion
    r = flex_radius[f]
    if r <= MJ_MINVAL:
      return
    edgenum = flex_edgenum[f]
    sqrt3 = wp.static(3.0**0.5)

    for h in range(nhinge):
      adr = bendingadr + 1 + ROD_HINGE_SIZE * h
      iv0 = int(flex_bending[adr + 0])
      iv1 = int(flex_bending[adr + 1])
      iv2 = int(flex_bending[adr + 2])
      iv3 = int(flex_bending[adr + 3])
      x0 = _rod_vert_pos_next(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        qvel_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        va + iv0,
        timestep,
      )
      x1 = _rod_vert_pos_next(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        qvel_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        va + iv1,
        timestep,
      )
      x2 = _rod_vert_pos_next(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_vertbodyid,
        qvel_in,
        subtree_com_in,
        cdof_in,
        flexvert_xpos_in,
        worldid,
        va + iv2,
        timestep,
      )
      if iv3 < 0:
        ok_kb, kb = support.rod_hinge_kb(x0, x1, x2)
        if not ok_kb:
          continue
        lbar = 0.5 * (wp.length(x1 - x0) + wp.length(x2 - x1))
        if lbar <= MJ_MINVAL:
          continue
        kb_mag = wp.length(kb)
        kb0_rest = flex_bending[adr + 6]
        bp_v1 = plastic_in[worldid, padr + iv1]
        kb0_eff = wp.max(0.0, kb0_rest + bp_v1)
        dkb = kb_mag - kb0_eff
        dkb_y = yield_bend * lbar / r
        if dkb > dkb_y:
          plastic_out[worldid, padr + iv1] = (kb_mag - dkb_y) - kb0_rest
        elif dkb < -dkb_y:
          plastic_out[worldid, padr + iv1] = wp.max(0.0, kb_mag + dkb_y) - kb0_rest
      else:
        x3 = _rod_vert_pos_next(
          body_rootid,
          body_weldid,
          body_dofnum,
          body_dofadr,
          body_simple,
          dof_parentid,
          flex_vertbodyid,
          qvel_in,
          subtree_com_in,
          cdof_in,
          flexvert_xpos_in,
          worldid,
          va + iv3,
          timestep,
        )
        oka, kba = support.rod_hinge_kb(x0, x1, x2)
        okb, kbb = support.rod_hinge_kb(x1, x2, x3)
        edge = x2 - x1
        l1 = wp.length(edge)
        if not oka or not okb or l1 < MJ_MINVAL:
          continue
        u_pair, v_pair = math.orthogonals(edge / l1)
        om_0 = wp.dot(kba, u_pair)
        om_1 = wp.dot(kba, v_pair)
        om_2 = wp.dot(kbb, u_pair)
        om_3 = wp.dot(kbb, v_pair)
        l0 = wp.length(x1 - x0)
        l2 = wp.length(x3 - x2)
        ra = wp.sqrt(om_0 * om_0 + om_1 * om_1)
        rb = wp.sqrt(om_2 * om_2 + om_3 * om_3)

        lbar_a = 0.5 * (l0 + l1)
        if lbar_a > MJ_MINVAL:
          r0a_rest = flex_bending[adr + 6]
          bp_v1 = plastic_in[worldid, padr + iv1]
          r0a_eff = wp.max(0.0, r0a_rest + bp_v1)
          dkb_a = ra - r0a_eff
          dkb_ya = yield_bend * lbar_a / r
          if dkb_a > dkb_ya:
            plastic_out[worldid, padr + iv1] = (ra - dkb_ya) - r0a_rest
          elif dkb_a < -dkb_ya:
            plastic_out[worldid, padr + iv1] = wp.max(0.0, ra + dkb_ya) - r0a_rest

        lbar_b = 0.5 * (l1 + l2)
        if lbar_b > MJ_MINVAL:
          r0b_rest = flex_bending[adr + 7]
          bp_v2 = plastic_in[worldid, padr + iv2]
          r0b_eff = wp.max(0.0, r0b_rest + bp_v2)
          dkb_b = rb - r0b_eff
          dkb_yb = yield_bend * lbar_b / r
          if dkb_b > dkb_yb:
            plastic_out[worldid, padr + iv2] = (rb - dkb_yb) - r0b_rest
          elif dkb_b < -dkb_yb:
            plastic_out[worldid, padr + iv2] = wp.max(0.0, rb + dkb_yb) - r0b_rest

        tc = flex_bending[adr + 8]
        ts = flex_bending[adr + 9]
        kt = wp.sqrt(tc * tc + ts * ts)
        if kt > MJ_MINVAL and l1 > MJ_MINVAL and ra > MJ_MINVAL and rb > MJ_MINVAL and h < edgenum:
          dphi = wp.atan2(om_0 * om_3 - om_1 * om_2, om_0 * om_2 + om_1 * om_3)
          bp_h = plastic_in[worldid, padr + vertnum + h]
          dphi0_eff = wp.atan2(ts, tc) + bp_h
          ddphi = passive.wrap_angle(dphi - dphi0_eff)
          ddphi_y = yield_bend * l1 * sqrt3 / r
          if ddphi > ddphi_y:
            plastic_out[worldid, padr + vertnum + h] = passive.wrap_angle(bp_h + ddphi - ddphi_y)
          elif ddphi < -ddphi_y:
            plastic_out[worldid, padr + vertnum + h] = passive.wrap_angle(bp_h + ddphi + ddphi_y)

  return kernel


@cache_kernel
def _next_plastic_flex_interp(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_node0: wp.array[wp.vec3],
    flex_stiffness: wp.array[float],
    flex_yield: wp.array[wp.vec2],
    flex_cell_map: wp.array[wp.vec4i],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    flex_awake_in: wp.array2d[bool],
    # Data out:
    plastic_out: wp.array2d[float],
  ):
    worldid, cellid = wp.tid()
    mapping = flex_cell_map[cellid]
    f = mapping[0]
    ci = mapping[1]
    cj = mapping[2]
    ck = mapping[3]

    padr_base = flex_plasticadr[f]
    if padr_base < 0:
      return
    order = flex_interp[f]
    if order <= 0:
      return
    if wp.static(enable_sleep):
      if not flex_awake_in[worldid, f]:
        return
    npc = (order + 1) * (order + 1) * (order + 1)
    ndof_cell = 3 * npc

    cellnum = flex_cellnum[f]
    cy = cellnum[1]
    cz = cellnum[2]
    nstart = flex_nodeadr[f]
    ny_g = cy * order + 1
    nz_g = cz * order + 1

    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    cell_idx = ci * cy * cz + cj * cz + ck
    k_base = stiffness_adr_base + cell_idx * ndof_cell * ndof_cell
    if flex_stiffness[k_base] == 0.0:
      return

    op1 = order + 1
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    f0 = wp.vec3(0.0)
    f1 = wp.vec3(0.0)
    f2 = wp.vec3(0.0)
    for idx_j in range(npc):
      li_j = idx_j // (op1 * op1)
      lj_j = (idx_j // op1) % op1
      lk_j = idx_j % op1
      gidx_j = (ci * order + li_j) * ny_g * nz_g + (cj * order + lj_j) * nz_g + (ck * order + lk_j)
      node_j = nstart + gidx_j
      vel_j = passive.flex_gather_vert(
        body_rootid,
        body_weldid,
        body_dofnum,
        body_dofadr,
        body_simple,
        dof_parentid,
        flex_nodebodyid,
        subtree_com_in,
        cdof_in,
        flexnode_xpos_in,
        qvel_in,
        worldid,
        node_j,
      )
      xpos_j = flexnode_xpos_in[worldid, node_j] + timestep * vel_j
      dphi_x = float(li_j - 1) if order == 2 else (-1.0 + 2.0 * float(li_j))
      dphi_y = float(lj_j - 1) if order == 2 else (-1.0 + 2.0 * float(lj_j))
      dphi_z = float(lk_j - 1) if order == 2 else (-1.0 + 2.0 * float(lk_j))
      phi_x = wp.where(li_j == 1, 1.0, 0.0) if order == 2 else 0.5
      phi_y = wp.where(lj_j == 1, 1.0, 0.0) if order == 2 else 0.5
      phi_z = wp.where(lk_j == 1, 1.0, 0.0) if order == 2 else 0.5
      f0 += xpos_j * (dphi_x * phi_y * phi_z)
      f1 += xpos_j * (phi_x * dphi_y * phi_z)
      f2 += xpos_j * (phi_x * phi_y * dphi_z)

    yield_ = wp.max(0.0, flex_yield[f][0])
    node_0 = nstart + (ci * order) * ny_g * nz_g + (cj * order) * nz_g + (ck * order)
    node_last = nstart + ((ci + 1) * order) * ny_g * nz_g + ((cj + 1) * order) * nz_g + ((ck + 1) * order)
    dref = flex_node0[node_last] - flex_node0[node_0]
    dx = dref[0]
    dy = dref[1]
    dz = dref[2]
    if dx <= MJ_MINVAL or dy <= MJ_MINVAL or dz <= MJ_MINVAL:
      return
    f0_phys = f0 / dx
    f1_phys = f1 / dy
    f2_phys = f2 / dz
    F = wp.matrix_from_cols(f0_phys, f1_phys, f2_phys)
    cell_quat = mat33_to_quat_polar(F)
    cell_quat_inv = wp.quat(-cell_quat[0], -cell_quat[1], -cell_quat[2], cell_quat[3])
    f0_rot = wp.quat_rotate(cell_quat_inv, f0_phys)
    f1_rot = wp.quat_rotate(cell_quat_inv, f1_phys)
    f2_rot = wp.quat_rotate(cell_quat_inv, f2_phys)
    padr = padr_base + 6 * cell_idx
    sp0 = plastic_in[worldid, padr + 0]
    sp1 = plastic_in[worldid, padr + 1]
    sp2 = plastic_in[worldid, padr + 2]
    sp3 = plastic_in[worldid, padr + 3]
    sp4 = plastic_in[worldid, padr + 4]
    sp5 = plastic_in[worldid, padr + 5]
    e0 = (f0_rot[0] - 1.0) - sp0
    e1 = (f1_rot[1] - 1.0) - sp1
    e2 = (f2_rot[2] - 1.0) - sp2
    g01 = (f1_rot[0] + f0_rot[1]) - sp3
    g02 = (f2_rot[0] + f0_rot[2]) - sp4
    g12 = (f2_rot[1] + f1_rot[2]) - sp5
    mean = (e0 + e1 + e2) / 3.0
    dev0 = e0 - mean
    dev1 = e1 - mean
    dev2 = e2 - mean
    dev_norm_sq = dev0 * dev0 + dev1 * dev1 + dev2 * dev2 + 0.5 * (g01 * g01 + g02 * g02 + g12 * g12)
    eps_eq = wp.sqrt((2.0 * dev_norm_sq) / 3.0)
    if eps_eq > yield_:
      scale = 1.0 - math.safe_div(yield_, eps_eq)
      sp0 += scale * dev0
      sp1 += scale * dev1
      sp2 += scale * dev2
      sp3 += scale * g01
      sp4 += scale * g02
      sp5 += scale * g12
      fnorm_sq = sp0 * sp0 + sp1 * sp1 + sp2 * sp2 + 0.5 * (sp3 * sp3 + sp4 * sp4 + sp5 * sp5)
      if fnorm_sq > 0.1225:
        clamp_scale = math.safe_div(0.35, wp.sqrt(fnorm_sq))
        sp0 *= clamp_scale
        sp1 *= clamp_scale
        sp2 *= clamp_scale
        sp3 *= clamp_scale
        sp4 *= clamp_scale
        sp5 *= clamp_scale
      plastic_out[worldid, padr + 0] = sp0
      plastic_out[worldid, padr + 1] = sp1
      plastic_out[worldid, padr + 2] = sp2
      plastic_out[worldid, padr + 3] = sp3
      plastic_out[worldid, padr + 4] = sp4
      plastic_out[worldid, padr + 5] = sp5

  return kernel


def advance(
  m: Model,
  d: Data,
  qacc: wp.array,
  qvel: Optional[wp.array] = None,
  act_dot: Optional[wp.array] = None,
  check_badqacc: bool = True,
  qvel_end: Optional[wp.array] = None,
  sensordata_delay: Optional[wp.array] = None,
):
  """Advance state and time given activation derivatives and acceleration."""
  # TODO(team): can we assume static timesteps?

  # advance history buffers at pre-step state before integration
  history.insert_ctrl_history(m, d)
  sensor.advance_sensor_history(m, d, sensordata_delay=sensordata_delay)

  # advance activations
  if m.na:
    wp.launch(
      _next_activation(bool(m.opt.disableactuator)),
      dim=(d.nworld, m.nactuator),
      inputs=[
        m.opt.timestep,
        m.opt.disableactuator,
        m.jnt_type,
        m.actuator_trntype,
        m.actuator_dyntype,
        m.actuator_gaintype,
        m.actuator_biastype,
        m.actuator_actadr,
        m.actuator_actnum,
        m.actuator_trnid,
        m.actuator_dynprm,
        m.actuator_gainprm,
        m.actuator_biasprm,
        m.actuator_actlimited,
        m.actuator_actrange,
        m.actuator_group,
        m.actuator_gear,
        d.act,
        d.act_dot if act_dot is None else act_dot,
        d.actuator_length,
        d.actuator_velocity,
        1.0,
        True,
      ],
      outputs=[d.act],
    )

  sleep_enabled = bool(m.opt.enableflags & EnableBit.SLEEP)

  wp.launch(
    _next_velocity(
      sleep_enabled,
      check_badqacc,
      check_badqacc and bool(int(m.opt.warn_overflow) & OverflowType.BADQACC),
      qacc is not d.qacc,
    ),
    dim=(d.nworld, m.nv),
    inputs=[m.opt.timestep, m.dof_treeid, d.qvel, d.qacc, d.tree_awake, qacc, 1.0],
    outputs=[d.qvel, d.overflow],
  )

  # advance positions with qvel if given, d.qvel otherwise (semi-implicit)
  qvel_in = qvel or d.qvel

  wp.launch(
    _next_position(sleep_enabled),
    dim=(d.nworld, m.njnt),
    inputs=[
      m.opt.timestep,
      m.body_treeid,
      m.jnt_type,
      m.jnt_qposadr,
      m.jnt_dofadr,
      m.jnt_bodyid,
      d.qpos,
      qvel_in,
      d.tree_awake,
      1.0,
    ],
    outputs=[d.qpos],
  )
  if qvel_end is not None:
    wp.copy(d.qvel, qvel_end)
    qvel_in = qvel_end

  # compute whole-flex awake mask once for rod twist transport and flex plasticity
  spring_enabled = not (m.opt.disableflags & DisableBit.SPRING)
  if sleep_enabled and m.nplastic > 0 and (m.nflexrodedge > 0 or spring_enabled):
    flex_awake = wp.empty((d.nworld, m.nflex), dtype=bool)
    wp.launch(
      _compute_flex_awake,
      dim=(d.nworld, m.nflex),
      inputs=[
        m.ntree,
        m.body_treeid,
        m.jnt_bodyid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_nodenum,
        m.flex_vertadr,
        m.flex_vertnum,
        m.flex_plasticadr,
        m.flex_nodebodyid,
        m.flex_vertbodyid,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        d.ntree_awake,
        d.body_awake,
      ],
      outputs=[flex_awake],
    )
  else:
    flex_awake = wp.empty((0, 0), dtype=bool)

  # carry the twist reference of 1D rods to the configuration of this step (flexvert_xpos)
  if m.nplastic > 0 and m.nflexrodedge > 0:
    wp.launch(
      _next_rod_twist(sleep_enabled),
      dim=(d.nworld, m.nflex),
      inputs=[
        m.flex_vertadr,
        m.flex_plasticadr,
        m.flex_vertbodyid,
        m.flex_rod_is_chain,
        m.flex_rod_root_clamped,
        m.flex_rod_tail_clamped,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_vert,
        d.plastic,
        d.xquat,
        d.flexvert_xpos,
        d.flex_rod_ref_ok,
        d.flex_rod_frame0_loc,
        d.flex_rod_frame0_ref,
        d.flex_rod_tail_loc,
        flex_awake,
      ],
      outputs=[d.plastic],
    )

  # update plastic spring references via return mapping
  if m.nplastic > 0 and spring_enabled:
    wp.launch(
      _next_plastic_joint(sleep_enabled),
      dim=(d.nworld, m.njnt),
      inputs=[
        m.ntree,
        m.jnt_type,
        m.jnt_qposadr,
        m.jnt_bodyid,
        m.jnt_plasticadr,
        m.jnt_springyield,
        d.ntree_awake,
        d.qpos,
        d.plastic,
        d.body_awake,
      ],
      outputs=[d.plastic],
    )
    wp.launch(
      _next_plastic_tendon(sleep_enabled),
      dim=(d.nworld, m.ntendon),
      inputs=[
        m.ntree,
        m.opt.timestep,
        m.jnt_qposadr,
        m.tendon_adr,
        m.tendon_num,
        m.tendon_plasticadr,
        m.tendon_treenum,
        m.tendon_treeid,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.tendon_springyield,
        m.wrap_type,
        m.wrap_objid,
        m.wrap_prm,
        d.ntree_awake,
        d.qpos,
        qvel_in,
        d.plastic,
        d.ten_J,
        d.ten_length,
        d.tree_awake,
      ],
      outputs=[d.plastic],
    )
    wp.launch(
      _next_plastic_flex_stretch(sleep_enabled),
      dim=(d.nworld, m.nflexelem),
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_edgeadr,
        m.flex_elemadr,
        m.flex_elemdataadr,
        m.flex_stiffnessadr,
        m.flex_elemedgeadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_vertbodyid,
        m.flex_elem,
        m.flex_elemedge,
        m.flexedge_length0,
        m.flex_stiffness,
        m.flex_yield,
        m.flex_elemflexid,
        qvel_in,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexvert_xpos,
        flex_awake,
      ],
      outputs=[d.plastic, d.flex_hessian_valid],
    )
    wp.launch(
      _next_plastic_flex_bend(sleep_enabled),
      dim=(d.nworld, m.nflexedge),
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_dim,
        m.flex_interp,
        m.flex_vertadr,
        m.flex_edgeadr,
        m.flex_elemnum,
        m.flex_stiffnessadr,
        m.flex_bendingadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_vertbodyid,
        m.flex_edge,
        m.flex_edgeflap,
        m.flexedge_length0,
        m.flex_stiffness,
        m.flex_bending,
        m.flex_yield,
        m.flex_edgeflexid,
        qvel_in,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexvert_xpos,
        flex_awake,
      ],
      outputs=[d.plastic],
    )
    if m.nflexrodhinge > 0:
      wp.launch(
        _next_plastic_flex_rod(sleep_enabled),
        dim=(d.nworld, m.nflex),
        inputs=[
          m.opt.timestep,
          m.qpos0,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.body_simple,
          m.jnt_qposadr,
          m.dof_parentid,
          m.flex_dim,
          m.flex_interp,
          m.flex_vertadr,
          m.flex_vertnum,
          m.flex_edgenum,
          m.flex_bendingadr,
          m.flex_plasticadr,
          m.flex_plasticmode,
          m.flex_vertbodyid,
          m.flex_radius,
          m.flex_bending,
          m.flex_yield,
          m.flex_rigid,
          m.flex_rod_has_twist,
          m.flex_rod_is_box,
          m.flex_rod_root_clamped,
          m.flex_rod_tail_clamped,
          m.flex_rod_box_size,
          m.flex_rod_hingeadr,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_vert,
          m.flex_rodedge_jnt,
          d.qpos,
          qvel_in,
          d.plastic,
          d.subtree_com,
          d.cdof,
          d.flexvert_xpos,
          d.flex_rod_ref_ok,
          d.flex_rodhinge_om0,
          flex_awake,
        ],
        outputs=[d.plastic],
      )
    wp.launch(
      _next_plastic_flex_cage_stretch(sleep_enabled),
      dim=(d.nworld, m.nflexcageelem),
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_nodebodyid,
        m.flex_stiffness,
        m.flex_yield,
        m.flex_cageelemadr,
        m.flex_cageedgeadr,
        m.flex_cageelem,
        m.flex_cageelemedge,
        m.flex_cageedgelen0,
        m.flex_cageelemflexid,
        qvel_in,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
        flex_awake,
      ],
      outputs=[d.plastic, d.flex_hessian_valid],
    )
    wp.launch(
      _next_plastic_flex_cage_bend(sleep_enabled),
      dim=(d.nworld, m.nflexcageedge),
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_bendingadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_nodebodyid,
        m.flex_stiffness,
        m.flex_bending,
        m.flex_yield,
        m.flex_cageelemnum,
        m.flex_cageedgeadr,
        m.flex_cageedge,
        m.flex_cageedgeflap,
        m.flex_cageedgelen0,
        m.flex_cageedgeflexid,
        qvel_in,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
        flex_awake,
      ],
      outputs=[d.plastic],
    )
    wp.launch(
      _next_plastic_flex_interp(sleep_enabled),
      dim=(d.nworld, m.nflexintcell),
      inputs=[
        m.opt.timestep,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.dof_parentid,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_plasticadr,
        m.flex_nodebodyid,
        m.flex_node0,
        m.flex_stiffness,
        m.flex_yield,
        m.flex_cell_map,
        qvel_in,
        d.plastic,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
        flex_awake,
      ],
      outputs=[d.plastic],
    )

  wp.launch(_next_time, dim=d.nworld, inputs=[m.opt.timestep, d.time], outputs=[d.time])

  if sleep_enabled:
    nslept = sleep.sleep(m, d)
    refresh_sensors, can_capture_sensors = sensor.prepare_slept_sensor_refresh(m, d)
    can_capture_on_slept = m.opt.graph_conditional and m.nflex == 0 and not m.has_fluid and can_capture_sensors
    cfrc_int_in = wp.empty_like(d.cfrc_int) if can_capture_on_slept else None

    def _on_slept():
      fwd_velocity(m, d, cfrc_int_in=cfrc_int_in)
      if refresh_sensors is not None:
        refresh_sensors()
      sleep.update_sleep(m, d)

    if can_capture_on_slept:
      wp.capture_if(nslept, on_true=_on_slept)
    elif refresh_sensors is not None and m.opt.graph_conditional and can_capture_sensors:
      fwd_velocity(m, d, cfrc_int_in=cfrc_int_in)
      wp.capture_if(nslept, on_true=refresh_sensors)
      sleep.update_sleep(m, d)
    else:
      _on_slept()

  wp.copy(d.qacc_warmstart, d.qacc)


@cache_kernel
def _euler_damp_qfrc(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    jnt_actuatorid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_treeid: wp.array[int],
    dof_damping: wp.array2d[float],
    dof_dampingpoly: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_gear: wp.array2d[wp.spatial_vector],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Out:
    M_integration_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    if wp.static(enable_sleep):
      treeid = dof_treeid[tid]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return
    damping, dpoly = util_misc.dof_damping_total(
      jnt_actuatorid,
      dof_jntid,
      dof_damping,
      dof_dampingpoly,
      actuator_trntype,
      actuator_trnid,
      actuator_damping,
      actuator_dampingpoly,
      actuator_gear,
      worldid,
      tid,
    )
    if damping == 0.0 and dpoly[0] == 0.0 and dpoly[1] == 0.0:
      return
    deriv = util_misc._poly_force_deriv(damping, dpoly, qvel_in[worldid, tid], 1)
    if deriv == 0.0:
      return
    adr = M_rowadr[tid] + M_rownnz[tid] - 1
    M_integration_out[worldid, adr] += opt_timestep[worldid % opt_timestep.shape[0]] * deriv

  return kernel


@wp.kernel
def _has_euler_damping(
  # Model:
  jnt_actuatorid: wp.array[int],
  dof_jntid: wp.array[int],
  dof_damping: wp.array2d[float],
  dof_dampingpoly: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_damping: wp.array2d[float],
  actuator_dampingpoly: wp.array2d[wp.vec2],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # Out:
  has_damp_out: wp.array[int],
):
  worldid, tid = wp.tid()
  damping, dpoly = util_misc.dof_damping_total(
    jnt_actuatorid,
    dof_jntid,
    dof_damping,
    dof_dampingpoly,
    actuator_trntype,
    actuator_trnid,
    actuator_damping,
    actuator_dampingpoly,
    actuator_gear,
    worldid,
    tid,
  )
  if damping != 0.0 or dpoly[0] != 0.0 or dpoly[1] != 0.0:
    has_damp_out[0] = 1


@event_scope
def euler(m: Model, d: Data):
  """Euler integrator, semi-implicit in velocity."""
  if not (m.opt.disableflags & (DisableBit.EULERDAMP | DisableBit.DAMPER)):
    enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
    qacc = wp.empty((d.nworld, m.nv), dtype=float)
    M = wp.empty_like(d.M)
    qLD = wp.empty_like(d.qLD)
    qLDiagInv = wp.empty((d.nworld, m.nv), dtype=float)
    x_scratch = wp.empty_like(qacc) if (m.opt.deterministic & DeterminismType.ATOMICS) else None

    def _solve_damping():
      if enable_sleep:
        smooth.copy_M_awake(m, d, M)
      else:
        wp.copy(M, d.M)
      wp.launch(
        _euler_damp_qfrc(enable_sleep),
        dim=(d.nworld, m.nv),
        inputs=[
          m.opt.timestep,
          m.jnt_actuatorid,
          m.dof_jntid,
          m.dof_treeid,
          m.dof_damping,
          m.dof_dampingpoly,
          m.actuator_trntype,
          m.actuator_trnid,
          m.actuator_damping,
          m.actuator_dampingpoly,
          m.actuator_gear,
          m.M_rownnz,
          m.M_rowadr,
          d.qvel,
          d.tree_awake,
        ],
        outputs=[M],
      )
      smooth.factor_solve_i(m, d, M, qLD, qLDiagInv, qacc, d.efc.Ma, store_factor=False, x_scratch=x_scratch)

    if m.opt.graph_conditional:
      has_damp = wp.zeros(1, dtype=int)
      is_batched = (
        m.dof_damping.shape[0] > 1
        or m.dof_dampingpoly.shape[0] > 1
        or m.actuator_damping.shape[0] > 1
        or m.actuator_dampingpoly.shape[0] > 1
        or m.actuator_gear.shape[0] > 1
      )
      wp.launch(
        _has_euler_damping,
        dim=(d.nworld if is_batched else 1, m.nv),
        inputs=[
          m.jnt_actuatorid,
          m.dof_jntid,
          m.dof_damping,
          m.dof_dampingpoly,
          m.actuator_trntype,
          m.actuator_trnid,
          m.actuator_damping,
          m.actuator_dampingpoly,
          m.actuator_gear,
        ],
        outputs=[has_damp],
      )
      wp.capture_if(has_damp, on_true=_solve_damping, on_false=lambda: wp.copy(qacc, d.qacc))
    else:
      _solve_damping()
    advance(m, d, qacc)
  else:
    advance(m, d, d.qacc)


@wp.kernel
def _rk_stage_time(
  # Model:
  opt_timestep: wp.array[float],
  # In:
  time_t0: wp.array[float],
  scale: float,
  # Data out:
  time_out: wp.array[float],
):
  worldid = wp.tid()
  time_out[worldid] = time_t0[worldid] + scale * opt_timestep[worldid % opt_timestep.shape[0]]


def _rk_perturb_state(
  m: Model,
  d: Data,
  scale: float,
  qpos_t0: wp.array2d[float],
  qvel_t0: wp.array2d[float],
  qvel_pos: wp.array2d[float],
  act_t0: Optional[wp.array] = None,
  time_t0: Optional[wp.array] = None,
  check_badqacc: bool = False,
):
  # time
  if time_t0 is not None:
    wp.launch(_rk_stage_time, dim=d.nworld, inputs=[m.opt.timestep, time_t0, scale], outputs=[d.time])
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)

  # position, integrated with the (corrected) previous stage velocity
  wp.launch(
    _next_position(enable_sleep),
    dim=(d.nworld, m.njnt),
    inputs=[
      m.opt.timestep,
      m.body_treeid,
      m.jnt_type,
      m.jnt_qposadr,
      m.jnt_dofadr,
      m.jnt_bodyid,
      qpos_t0,
      qvel_pos,
      d.tree_awake,
      scale,
    ],
    outputs=[d.qpos],
  )

  # velocity
  wp.launch(
    _next_velocity(
      enable_sleep,
      check_badqacc,
      check_badqacc and bool(int(m.opt.warn_overflow) & OverflowType.BADQACC),
    ),
    dim=(d.nworld, m.nv),
    inputs=[m.opt.timestep, m.dof_treeid, qvel_t0, d.qacc, d.tree_awake, d.qacc, scale],
    outputs=[d.qvel, d.overflow],
  )

  # activation
  if m.na and act_t0 is not None:
    wp.launch(
      _next_activation(False),
      dim=(d.nworld, m.nactuator),
      inputs=[
        m.opt.timestep,
        m.opt.disableactuator,
        m.jnt_type,
        m.actuator_trntype,
        m.actuator_dyntype,
        m.actuator_gaintype,
        m.actuator_biastype,
        m.actuator_actadr,
        m.actuator_actnum,
        m.actuator_trnid,
        m.actuator_dynprm,
        m.actuator_gainprm,
        m.actuator_biasprm,
        m.actuator_actlimited,
        m.actuator_actrange,
        m.actuator_group,
        m.actuator_gear,
        act_t0,
        d.act_dot,
        d.actuator_length,
        d.actuator_velocity,
        scale,
        False,
      ],
      outputs=[d.act],
    )


@wp.kernel
def _rk_correct_velocity(
  # Model:
  opt_timestep: wp.array[float],
  jnt_type: wp.array[int],
  jnt_dofadr: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  # In:
  qvel_stage_in: wp.array2d[float],
  scale: float,
  # Out:
  qvel_stage_out: wp.array2d[float],
):
  # Runge-Kutta-Munthe-Kaas (RKMK) correction: maps the stage angular velocities of ball and
  # free joints to the rates of their rotation vectors rot = timestep * scale * (previous
  # corrected stage velocity), in place
  worldid, jntid = wp.tid()
  timestep = opt_timestep[worldid % opt_timestep.shape[0]]
  jnttype = jnt_type[jntid]
  dofadr = jnt_dofadr[jntid]

  if jnttype == JointType.HINGE or jnttype == JointType.SLIDE:
    qvel_stage_out[worldid, dofadr] = qvel_in[worldid, dofadr]
    return

  rotadr = dofadr
  if jnttype == JointType.FREE:
    rotadr = dofadr + 3

  qvel_prev = wp.vec3(qvel_stage_in[worldid, rotadr], qvel_stage_in[worldid, rotadr + 1], qvel_stage_in[worldid, rotadr + 2])
  rot = timestep * scale * qvel_prev
  vel = wp.vec3(qvel_in[worldid, rotadr], qvel_in[worldid, rotadr + 1], qvel_in[worldid, rotadr + 2])
  res = math.deriv_expmap(rot, vel)

  if jnttype == JointType.FREE:
    for i in range(3):
      qvel_stage_out[worldid, dofadr + i] = qvel_in[worldid, dofadr + i]
  for i in range(3):
    qvel_stage_out[worldid, rotadr + i] = res[i]


@wp.kernel
def _rk_accumulate_velocity_acceleration(
  # Data in:
  qvel_in: wp.array2d[float],
  qacc_in: wp.array2d[float],
  # In:
  scale: float,
  # Data out:
  qvel_out: wp.array2d[float],
  qacc_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  qvel_out[worldid, dofid] += scale * qvel_in[worldid, dofid]
  qacc_out[worldid, dofid] += scale * qacc_in[worldid, dofid]


@wp.kernel
def _rk_accumulate_activation_velocity(
  # Data in:
  act_dot_in: wp.array2d[float],
  # In:
  scale: float,
  # Data out:
  act_dot_out: wp.array2d[float],
):
  worldid, actid = wp.tid()
  act_dot_out[worldid, actid] += scale * act_dot_in[worldid, actid]


def _rk_accumulate(
  m: Model,
  d: Data,
  scale: float,
  qvel_stage: wp.array2d[float],
  qvel_rk: wp.array2d[float],
  qacc_rk: wp.array2d[float],
  act_dot_rk: Optional[wp.array] = None,
):
  """Computes one term of 1/6 k_1 + 1/3 k_2 + 1/3 k_3 + 1/6 k_4."""
  wp.launch(
    _rk_accumulate_velocity_acceleration,
    dim=(d.nworld, m.nv),
    inputs=[qvel_stage, d.qacc, scale],
    outputs=[qvel_rk, qacc_rk],
  )

  if m.na and act_dot_rk is not None:
    wp.launch(
      _rk_accumulate_activation_velocity,
      dim=(d.nworld, m.na),
      inputs=[d.act_dot, scale],
      outputs=[act_dot_rk],
    )


@event_scope
def rungekutta4(m: Model, d: Data):
  """Runge-Kutta explicit order 4 integrator."""
  # RK4 tableau
  A = [0.5, 0.5, 1.0]  # diagonal only
  B = [1.0 / 6.0, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 6.0]

  qpos_t0 = wp.clone(d.qpos)
  qvel_t0 = wp.clone(d.qvel)
  time_t0 = wp.clone(d.time)
  qvel_rk = wp.zeros((d.nworld, m.nv), dtype=float)
  qacc_rk = wp.zeros((d.nworld, m.nv), dtype=float)

  if m.na:
    act_t0 = wp.clone(d.act)
    act_dot_rk = wp.zeros((d.nworld, m.na), dtype=float)
  else:
    act_t0 = None
    act_dot_rk = None

  save_len = bool(m.na and not (m.opt.disableflags & DisableBit.ACTUATION) and m.has_actuator_wrap)
  save_vel = bool(m.na and not (m.opt.disableflags & DisableBit.ACTUATION) and m.has_actuator_dcmotor)
  actuator_length_t0 = wp.clone(d.actuator_length) if save_len else None
  actuator_velocity_t0 = wp.clone(d.actuator_velocity) if save_vel else None

  if m.nplastic > 0 and m.ntendon > 0:
    ten_length_t0 = wp.clone(d.ten_length)
    ten_J_t0 = wp.clone(d.ten_J)
  else:
    ten_length_t0 = None
    ten_J_t0 = None

  if m.nplastic > 0 and m.nflexvert > 0:
    flexvert_xpos_t0 = wp.clone(d.flexvert_xpos)
    flexnode_xpos_t0 = wp.clone(d.flexnode_xpos) if m.nflexnode > 0 else None
    cdof_t0 = wp.clone(d.cdof)
    subtree_com_t0 = wp.clone(d.subtree_com)
    xquat_t0 = wp.clone(d.xquat) if m.nflexrodedge > 0 else None
  else:
    flexvert_xpos_t0 = None
    flexnode_xpos_t0 = None
    cdof_t0 = None
    subtree_com_t0 = None
    xquat_t0 = None

  # pre-evaluate due delayed sensors at stage 0 before sub-stages overwrite d
  sensordata_delay = sensor.eval_delayed_sensors(m, d)

  # stage velocities with the RKMK correction (rates of the rotation vectors of ball and
  # free joints); the first stage has a zero rotation vector, so it needs no correction
  qvel_stage = wp.clone(d.qvel)

  _rk_accumulate(m, d, B[0], qvel_stage, qvel_rk, qacc_rk, act_dot_rk)

  for i in range(3):
    a, b = float(A[i]), B[i + 1]
    _rk_perturb_state(m, d, a, qpos_t0, qvel_t0, qvel_stage, act_t0, time_t0, check_badqacc=(i == 0))
    # sensors keep their values from the start of the step, as in mj_RungeKutta
    _forward(m, d, skip_sensor=True)
    wp.launch(
      _rk_correct_velocity,
      dim=(d.nworld, m.njnt),
      inputs=[m.opt.timestep, m.jnt_type, m.jnt_dofadr, d.qvel, qvel_stage, a],
      outputs=[qvel_stage],
    )
    _rk_accumulate(m, d, b, qvel_stage, qvel_rk, qacc_rk, act_dot_rk)

  wp.copy(d.qpos, qpos_t0)
  wp.copy(d.qvel, qvel_t0)
  wp.copy(d.time, time_t0)

  # last stage's acceleration, the most recent solve: warm start for the next step
  qacc_last = wp.clone(d.qacc)

  # d.act_dot keeps the last stage's value, as in mj_RungeKutta
  if m.na:
    wp.copy(d.act, act_t0)

  if actuator_length_t0 is not None:
    wp.copy(d.actuator_length, actuator_length_t0)
  if actuator_velocity_t0 is not None:
    wp.copy(d.actuator_velocity, actuator_velocity_t0)

  if ten_length_t0 is not None:
    wp.copy(d.ten_length, ten_length_t0)
    wp.copy(d.ten_J, ten_J_t0)

  if flexvert_xpos_t0 is not None:
    wp.copy(d.flexvert_xpos, flexvert_xpos_t0)
    if flexnode_xpos_t0 is not None:
      wp.copy(d.flexnode_xpos, flexnode_xpos_t0)
    wp.copy(d.cdof, cdof_t0)
    wp.copy(d.subtree_com, subtree_com_t0)
    if xquat_t0 is not None:
      wp.copy(d.xquat, xquat_t0)

  advance(m, d, qacc_rk, qvel_rk, act_dot_rk, check_badqacc=False, sensordata_delay=sensordata_delay)

  # effective acceleration of the step (RK weighted combination)
  wp.copy(d.qacc, qacc_rk)
  wp.copy(d.qacc_warmstart, qacc_last)


@cache_kernel
def _map_m2d(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    mapM2D: wp.array[int],
    qD_fullm_i: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    qH_M: wp.array2d[float],
    # Data out:
    qLU_out: wp.array2d[float],
  ):
    # Scatter qH_M (M-structure) into the D-structure qLU via mapM2D.
    worldid, elemid = wp.tid()
    if wp.static(enable_sleep):
      treeid = dof_treeid[qD_fullm_i[elemid]]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return
    m_idx = mapM2D[elemid]
    if m_idx >= 0:
      qLU_out[worldid, elemid] = qH_M[worldid, m_idx]
    else:
      qLU_out[worldid, elemid] = 0.0

  return kernel


@cache_kernel
def _implicit_free_body_reset_m(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    body_freeadr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Data out:
    qH_out: wp.array2d[float],
  ):
    worldid, freeid = wp.tid()
    bodyid = body_freeadr[freeid]
    if wp.static(enable_sleep):
      treeid = body_treeid[bodyid]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return

    dof_adr = body_dofadr[bodyid]
    for r in range(6):
      row = dof_adr + r
      start = M_rowadr[row]
      nnz = M_rownnz[row]
      for k in range(nnz):
        qH_out[worldid, start + k] = M_in[worldid, start + k]

  return kernel


@wp.func
def _project_spatial_B(
  # Data in:
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  dof_adr: int,
  geom_rotT: wp.mat33,
  offset: wp.vec3,
  B00: wp.mat33,
  B01: wp.mat33,
  B10: wp.mat33,
  B11: wp.mat33,
) -> mat66:
  c0 = cdof_in[worldid, dof_adr + 0]
  c1 = cdof_in[worldid, dof_adr + 1]
  c2 = cdof_in[worldid, dof_adr + 2]
  c3 = cdof_in[worldid, dof_adr + 3]
  c4 = cdof_in[worldid, dof_adr + 4]
  c5 = cdof_in[worldid, dof_adr + 5]

  ll0 = geom_rotT @ wp.vec3(c0[3], c0[4], c0[5])
  ll1 = geom_rotT @ wp.vec3(c1[3], c1[4], c1[5])
  ll2 = geom_rotT @ wp.vec3(c2[3], c2[4], c2[5])

  a3 = wp.vec3(c3[0], c3[1], c3[2])
  a4 = wp.vec3(c4[0], c4[1], c4[2])
  a5 = wp.vec3(c5[0], c5[1], c5[2])

  p3 = wp.vec3(c3[3], c3[4], c3[5]) + wp.cross(a3, offset)
  p4 = wp.vec3(c4[3], c4[4], c4[5]) + wp.cross(a4, offset)
  p5 = wp.vec3(c5[3], c5[4], c5[5]) + wp.cross(a5, offset)

  la3 = geom_rotT @ a3
  la4 = geom_rotT @ a4
  la5 = geom_rotT @ a5

  ll3 = geom_rotT @ p3
  ll4 = geom_rotT @ p4
  ll5 = geom_rotT @ p5

  ll_trans = wp.mat33(
    ll0[0],
    ll1[0],
    ll2[0],
    ll0[1],
    ll1[1],
    ll2[1],
    ll0[2],
    ll1[2],
    ll2[2],
  )
  la_rot = wp.mat33(
    la3[0],
    la4[0],
    la5[0],
    la3[1],
    la4[1],
    la5[1],
    la3[2],
    la4[2],
    la5[2],
  )
  ll_rot = wp.mat33(
    ll3[0],
    ll4[0],
    ll5[0],
    ll3[1],
    ll4[1],
    ll5[1],
    ll3[2],
    ll4[2],
    ll5[2],
  )

  ll_trans_T = wp.transpose(ll_trans)
  la_rot_T = wp.transpose(la_rot)
  ll_rot_T = wp.transpose(ll_rot)

  T_lin = B11 @ ll_trans
  T_rot = B10 @ la_rot + B11 @ ll_rot

  top_left = ll_trans_T @ T_lin
  top_right = ll_trans_T @ T_rot

  bot_left = la_rot_T @ (B01 @ ll_trans) + ll_rot_T @ T_lin
  bot_right = la_rot_T @ (B00 @ la_rot + B01 @ ll_rot) + ll_rot_T @ T_rot

  out = mat66(0.0)
  for r in range(3):
    for c in range(3):
      out[r, c] = top_left[r, c]
      out[r, 3 + c] = top_right[r, c]
      out[3 + r, c] = bot_left[r, c]
      out[3 + r, 3 + c] = bot_right[r, c]
  return out


@wp.kernel
def _implicit_free_body(
  # Model:
  nbody: int,
  opt_timestep: wp.array[float],
  opt_wind: wp.array[wp.vec3],
  opt_density: wp.array[float],
  opt_viscosity: wp.array[float],
  opt_integrator: int,
  opt_enableflags: int,
  body_rootid: wp.array[int],
  body_dofadr: wp.array[int],
  body_geomnum: wp.array[int],
  body_geomadr: wp.array[int],
  body_mass: wp.array2d[float],
  body_inertia: wp.array2d[wp.vec3],
  dof_treeid: wp.array[int],
  geom_type: wp.array[int],
  geom_size: wp.array2d[wp.vec3],
  geom_fluid: wp.array3d[float],
  body_fluid_ellipsoid: wp.array[bool],
  body_freeadr: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  crb_in: wp.array2d[vec10],
  tree_awake_in: wp.array2d[int],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  block_in: wp.array2d[mat66],
  solve: bool,
  vec_in: wp.array2d[float],
  # Out:
  vec_out: wp.array2d[float],
):
  worldid, freeid = wp.tid()
  bodyid = body_freeadr[freeid]

  dof_adr = body_dofadr[bodyid]

  # Sleep guard matching mjd_freeMhat: skip if sleeping
  treeid = dof_treeid[dof_adr]
  if (opt_enableflags & EnableBit.SLEEP) and (tree_awake_in[worldid, treeid] == 0):
    return

  timestep = opt_timestep[worldid % opt_timestep.shape[0]]

  # 1. A = block of M - h * (joint, actuator and tendon damping derivatives) from deriv_smooth_vel,
  # i.e. the qDeriv block of MuJoCo's mjd_freeMhat without the fluid terms added below
  A = block_in[worldid, freeid]

  # 2. Add gyroscopic bias velocity derivative
  crb = crb_in[worldid, bodyid]
  subtree_mass = crb[9]
  R = math.quat_to_mat(xquat_in[worldid, bodyid])
  Iw = wp.mat33(
    crb[0],
    crb[3],
    crb[4],
    crb[3],
    crb[1],
    crb[5],
    crb[4],
    crb[5],
    crb[2],
  )
  s = subtree_com_in[worldid, bodyid] - xpos_in[worldid, bodyid]
  qvel_rot = wp.vec3(
    qvel_in[worldid, dof_adr + 3],
    qvel_in[worldid, dof_adr + 4],
    qvel_in[worldid, dof_adr + 5],
  )
  lin, rot = math.free_bias_vel_blocks(subtree_mass, R, Iw, s, qvel_rot)
  h_mass = -timestep * subtree_mass
  for r in range(3):
    for c in range(3):
      A[r, 3 + c] += h_mass * lin[r, c]
      A[3 + r, 3 + c] += timestep * rot[r, c]

  # 3. Fluid force derivatives (unsymmetrized; deriv_smooth_vel's block excludes them)
  density = opt_density[worldid % opt_density.shape[0]]
  viscosity = opt_viscosity[worldid % opt_viscosity.shape[0]]
  wind = opt_wind[worldid % opt_wind.shape[0]]

  if density > 0.0 or viscosity > 0.0:
    subtree_root = subtree_com_in[worldid, bodyid]

    for b in range(bodyid, nbody):
      if body_rootid[b] != bodyid:
        break

      if body_fluid_ellipsoid[b]:
        xipos = xipos_in[worldid, b]
        cvel = cvel_in[worldid, b]
        ang_global = wp.spatial_top(cvel)
        lin_global = wp.spatial_bottom(cvel)
        lin_com = lin_global - wp.cross(xipos - subtree_root, ang_global)

        geomadr = body_geomadr[b]
        geomnum = body_geomnum[b]
        geom_fluid_id = worldid % geom_fluid.shape[0]

        for g in range(geomnum):
          geomid = geomadr + g
          coef = geom_fluid[geom_fluid_id, geomid, 0]
          if coef <= 0.0:
            continue

          size = geom_size[worldid % geom_size.shape[0], geomid]
          semiaxes = passive.geom_semiaxes(size, geom_type[geomid])
          geom_rot = math.quat_to_mat(geom_xquat_in[worldid, geomid])
          geom_rotT = wp.transpose(geom_rot)
          geom_pos = geom_xpos_in[worldid, geomid]

          # compute local velocity
          lin_point = lin_com + wp.cross(ang_global, geom_pos - xipos)
          l_ang = geom_rotT @ ang_global
          l_lin = geom_rotT @ lin_point

          if wind[0] != 0.0 or wind[1] != 0.0 or wind[2] != 0.0:
            l_lin -= geom_rotT @ wind

          ang_vel = l_ang
          lin_vel = l_lin

          blunt_drag_coef = geom_fluid[geom_fluid_id, geomid, 1]
          slender_drag_coef = geom_fluid[geom_fluid_id, geomid, 2]
          ang_drag_coef = geom_fluid[geom_fluid_id, geomid, 3]
          kutta_lift_coef = geom_fluid[geom_fluid_id, geomid, 4]
          magnus_lift_coef = geom_fluid[geom_fluid_id, geomid, 5]
          virtual_mass = wp.vec3(
            geom_fluid[geom_fluid_id, geomid, 6],
            geom_fluid[geom_fluid_id, geomid, 7],
            geom_fluid[geom_fluid_id, geomid, 8],
          )
          virtual_inertia = wp.vec3(
            geom_fluid[geom_fluid_id, geomid, 9],
            geom_fluid[geom_fluid_id, geomid, 10],
            geom_fluid[geom_fluid_id, geomid, 11],
          )

          # Compute 6x6 spatial B matrix once per geom (unsymmetrized for free body)
          B00, B01, B10, B11 = derivative._geom_ellipsoid_fluid_B(
            semiaxes,
            blunt_drag_coef,
            slender_drag_coef,
            ang_drag_coef,
            kutta_lift_coef,
            magnus_lift_coef,
            virtual_mass,
            virtual_inertia,
            ang_vel,
            lin_vel,
            density,
            viscosity,
            False,
          )

          # 3x3 block projection of J^T @ B @ J
          offset = geom_pos - subtree_root
          J_T_B_J = _project_spatial_B(cdof_in, worldid, dof_adr, geom_rotT, offset, B00, B01, B10, B11)
          dt_coef = timestep * coef
          for r in range(6):
            for c in range(6):
              A[r, c] -= dt_coef * J_T_B_J[r, c]

      elif body_mass[worldid % body_mass.shape[0], b] >= MJ_MINVAL:
        b_ipos = xipos_in[worldid, b]
        b_imat = math.quat_to_mat(xiquat_in[worldid, b])

        cvel = cvel_in[worldid, b]
        v_subtree_ang = wp.vec3(cvel[0], cvel[1], cvel[2])
        v_subtree_lin = wp.vec3(cvel[3], cvel[4], cvel[5])

        lin_com = v_subtree_lin - wp.cross(b_ipos - subtree_root, v_subtree_ang)
        b_imat_T = wp.transpose(b_imat)
        v_local_ang = b_imat_T @ v_subtree_ang
        v_local_lin = b_imat_T @ (lin_com - wind)

        lvel = wp.spatial_vector(
          v_local_ang[0],
          v_local_ang[1],
          v_local_ang[2],
          v_local_lin[0],
          v_local_lin[1],
          v_local_lin[2],
        )

        B_box = derivative._deriv_box_fluid(
          opt_integrator,
          body_mass,
          body_inertia,
          worldid,
          b,
          lvel,
          density,
          viscosity,
        )
        B00 = wp.diag(wp.vec3(B_box[0, 0], B_box[1, 1], B_box[2, 2]))
        B11 = wp.diag(wp.vec3(B_box[3, 3], B_box[4, 4], B_box[5, 5]))
        zero33 = wp.mat33(0.0)
        offset_box = b_ipos - subtree_root
        J_T_B_J = _project_spatial_B(cdof_in, worldid, dof_adr, b_imat_T, offset_box, B00, zero33, zero33, B11)
        for r in range(6):
          for c in range(6):
            A[r, c] -= timestep * J_T_B_J[r, c]

  # Solve A * vec_out = vec_in
  if solve:
    A_fact, pivot, ok = math.lu_factor_6x6(A)
    if ok:
      b_vec = vec6(0.0)
      for r in range(6):
        b_vec[r] = vec_in[worldid, dof_adr + r]
      x = math.lu_solve_6x6(A_fact, pivot, b_vec)
      for r in range(6):
        vec_out[worldid, dof_adr + r] = x[r]
    return

  # or multiply vec_out = A * vec_in
  b_vec = vec6(0.0)
  for r in range(6):
    b_vec[r] = vec_in[worldid, dof_adr + r]
  for r in range(6):
    Ax = float(0.0)
    for c in range(6):
      Ax += A[r, c] * b_vec[c]
    vec_out[worldid, dof_adr + r] = Ax


def implicit_free_body(
  m: Model,
  d: Data,
  block: wp.array2d[mat66],
  vec_in: wp.array2d[float],
  vec_out: wp.array2d[float],
  solve: bool,
):
  """Solves or multiplies by the implicit mass matrix of standalone free bodies.

  Overwrites the free-body rows of vec_out with A^-1 * vec_in (solve) or A * vec_in, where A is
  the free-body block of M - h * D (MuJoCo's mjd_freeMhat): block is deriv_smooth_vel's free_block
  (joint, actuator and tendon damping derivatives); the gyroscopic and unsymmetrized fluid
  derivatives are added here.
  """
  wp.launch(
    _implicit_free_body,
    dim=(d.nworld, m.body_freeadr.size),
    inputs=[
      m.nbody,
      m.opt.timestep,
      m.opt.wind,
      m.opt.density,
      m.opt.viscosity,
      m.opt.integrator,
      m.opt.enableflags,
      m.body_rootid,
      m.body_dofadr,
      m.body_geomnum,
      m.body_geomadr,
      m.body_mass,
      m.body_inertia,
      m.dof_treeid,
      m.geom_type,
      m.geom_size,
      m.geom_fluid,
      m.body_fluid_ellipsoid,
      m.body_freeadr,
      d.qvel,
      d.xpos,
      d.xquat,
      d.xipos,
      d.xiquat,
      d.geom_xpos,
      d.geom_xquat,
      d.subtree_com,
      d.cdof,
      d.crb,
      d.tree_awake,
      d.cvel,
      block,
      solve,
      vec_in,
    ],
    outputs=[vec_out],
  )


@cache_kernel
def _discrete_free_gyro_kernel(
  has_fluid: bool,
  has_flex_eff: bool,
  is_inverse: bool,
  is_sparse: bool,
  has_skip: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False)
  def _discrete_free_gyro(
    # Model:
    nactuator: int,
    nflex: int,
    ntendon: int,
    opt_timestep: wp.array[float],
    opt_enableflags: int,
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    dof_treeid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    M_colind: wp.array[int],
    efm_K_rownnz: wp.array[int],
    body_freeadr: wp.array[int],
    flex_eff_possible: wp.array[bool],
    # Data in:
    nefc_in: wp.array[int],
    qvel_in: wp.array2d[float],
    qacc_in: wp.array2d[float],
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    crb_in: wp.array2d[vec10],
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    qfrc_smooth_in: wp.array2d[float],
    efm_c_in: wp.array2d[float],
    efm_diag_in: wp.array2d[float],
    efm_fluid_in: wp.array2d[float],
    efm_ca_in: wp.array2d[float],
    efm_ts_in: wp.array2d[float],
    efm_as_in: wp.array2d[float],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # In:
    skip_in: wp.array[int],
    # Out:
    out: wp.array2d[float],
  ):
    """One block per free body: the threads scan the couplings, then one thread solves."""
    worldid, freeid, tid = wp.tid()
    nthread = wp.block_dim()
    if wp.static(has_skip):
      if skip_in[worldid] != 0:
        return
    bodyid = body_freeadr[freeid]
    dof_adr = body_dofadr[bodyid]

    # Sleep guard matching mjd_freeMhat: skip if sleeping
    treeid = dof_treeid[dof_adr]
    if (opt_enableflags & EnableBit.SLEEP) and (tree_awake_in[worldid, treeid] == 0):
      return

    # Decoupling guards (mjd_freeGyroJoints): skip if K, flex, constraints, or
    # rank-1 terms touch DOFs.
    for r in range(6):
      if efm_K_rownnz[dof_adr + r] != 0:
        return
    coupled = int(0)
    if wp.static(has_flex_eff):
      for f in range(nflex):
        if flex_eff_possible[f]:
          is_interp = flex_interp[f] != 0
          vadr = flex_nodeadr[f] if is_interp else flex_vertadr[f]
          vnum = flex_nodenum[f] if is_interp else flex_vertnum[f]
          for v in range(vadr + tid, vadr + vnum, nthread):
            b = flex_nodebodyid[v] if is_interp else flex_vertbodyid[v]
            if b >= 0 and body_treeid[b] == treeid:
              coupled = 1
    nefc = wp.min(nefc_in[worldid], efc_J_rownnz_in.shape[1] if wp.static(is_sparse) else efc_J_in.shape[1])
    for i in range(tid, nefc, nthread):
      if wp.static(is_sparse):
        radr = efc_J_rowadr_in[worldid, i]
        rnnz = efc_J_rownnz_in[worldid, i]
        for j in range(rnnz):
          c = efc_J_colind_in[worldid, 0, radr + j]
          if c >= dof_adr and c < dof_adr + 6:
            if efc_J_in[worldid, 0, radr + j] != 0.0:
              coupled = 1
      else:
        for r in range(6):
          if efc_J_in[worldid, i, dof_adr + r] != 0.0:
            coupled = 1
    for t in range(tid, ntendon, nthread):
      if efm_ts_in[worldid, t] != 0.0:
        radr = ten_J_rowadr[t]
        for j in range(ten_J_rownnz[t]):
          c = ten_J_colind[radr + j]
          if c >= dof_adr and c < dof_adr + 6:
            coupled = 1
    for a in range(tid, nactuator, nthread):
      if efm_as_in[worldid, a] != 0.0:
        radr = moment_rowadr_in[worldid, a]
        for j in range(moment_rownnz_in[worldid, a]):
          c = moment_colind_in[worldid, radr + j]
          if c >= dof_adr and c < dof_adr + 6:
            coupled = 1
    if wp.tile_max(wp.tile(coupled))[0] != 0 or tid != 0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    crb = crb_in[worldid, bodyid]
    subtree_mass = crb[9]
    Iw = wp.mat33(
      crb[0],
      crb[3],
      crb[4],
      crb[3],
      crb[1],
      crb[5],
      crb[4],
      crb[5],
      crb[2],
    )
    qvel_rot = wp.vec3(
      qvel_in[worldid, dof_adr + 3],
      qvel_in[worldid, dof_adr + 4],
      qvel_in[worldid, dof_adr + 5],
    )

    A = mat66(0.0)
    for r in range(6):
      row = dof_adr + r
      start = M_rowadr[row]
      nnz = M_rownnz[row]
      for k in range(nnz):
        c = M_colind[start + k] - dof_adr
        val = M_in[worldid, start + k]
        A[r, c] = val
        A[c, r] = val
      A[r, r] += efm_diag_in[worldid, row]

    if wp.static(has_fluid):
      for r in range(6):
        row = dof_adr + r
        start = M_rowadr[row]
        nnz = M_rownnz[row]
        for k in range(nnz):
          c = M_colind[start + k] - dof_adr
          val = efm_fluid_in[worldid, start + k]
          A[r, c] += val
          if c != r:
            A[c, r] += val

    s = subtree_com_in[worldid, bodyid] - xpos_in[worldid, bodyid]
    lin, rot = math.free_bias_vel_blocks(subtree_mass, math.quat_to_mat(xquat_in[worldid, bodyid]), Iw, s, qvel_rot)
    h_mass = -timestep * subtree_mass
    for r in range(3):
      for c in range(3):
        A[r, 3 + c] += h_mass * lin[r, c]
        A[3 + r, 3 + c] += timestep * rot[r, c]

    if wp.static(is_inverse):
      for r in range(6):
        row_sum = float(0.0)
        for c in range(6):
          row_sum += A[r, c] * qacc_in[worldid, dof_adr + c]
        out[worldid, dof_adr + r] = row_sum
    else:
      A_fact, pivot, ok = math.lu_factor_6x6(A)
      if ok:
        b_vec = vec6(0.0)
        for r in range(6):
          dof = dof_adr + r
          b_vec[r] = qfrc_smooth_in[worldid, dof] + efm_c_in[worldid, dof] + efm_ca_in[worldid, dof]
        x_vec = math.lu_solve_6x6(A_fact, pivot, b_vec)
        for r in range(6):
          out[worldid, dof_adr + r] = x_vec[r]

  return _discrete_free_gyro


def launch_discrete_free_gyro(
  m: Model,
  d: Data,
  out: wp.array2d[float],
  qacc: wp.array2d[float],
  is_inverse: bool,
  skip: Optional[wp.array] = None,
):
  if m.opt.integrator != IntegratorType.DISCRETE:
    return
  has_fluid = m.has_fluid and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER))
  has_skip = skip is not None
  skip_arr = skip if has_skip else d.nefc
  wp.launch_tiled(
    _discrete_free_gyro_kernel(
      has_fluid, m.has_flex_stiff or m.has_flex_viscosity or m.has_flex_pressure, is_inverse, m.is_sparse, has_skip
    ),
    dim=(d.nworld, m.body_freeadr.size),
    block_dim=m.block_dim.discrete_free_gyro,
    inputs=[
      m.nactuator,
      m.nflex,
      m.ntendon,
      m.opt.timestep,
      m.opt.enableflags,
      m.body_dofadr,
      m.body_treeid,
      m.dof_treeid,
      m.flex_interp,
      m.flex_nodeadr,
      m.flex_nodenum,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_nodebodyid,
      m.flex_vertbodyid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.M_rownnz,
      m.M_rowadr,
      m.M_colind,
      m.efm_K_rownnz,
      m.body_freeadr,
      m.flex_eff_possible,
      d.nefc,
      d.qvel,
      qacc,
      d.xpos,
      d.xquat,
      d.subtree_com,
      d.moment_rownnz,
      d.moment_rowadr,
      d.moment_colind,
      d.crb,
      d.M,
      d.tree_awake,
      d.qfrc_smooth,
      d.efm_c,
      d.efm_diag,
      d.efm_fluid,
      d.efm_ca,
      d.efm_ts,
      d.efm_as,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      skip_arr,
    ],
    outputs=[out],
  )


def implicit_qlu(m: Model, d: Data, qLU: Optional[wp.array2d[float]] = None, free_block: Optional[wp.array2d[mat66]] = None):
  """Sets qLU (d.qLU if None) = M - dt * qDeriv in D-structure, including RNE derivatives.

  free_block: optional (nworld, nfree) output of deriv_smooth_vel's standalone free-body blocks.
  """
  qLU = d.qLU if qLU is None else qLU
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  # Smooth velocity derivatives into M-structure
  qH_M = wp.empty((d.nworld, m.nC), dtype=float)
  derivative.deriv_implicit_vel(m, d, qH_M, free_block)

  # Map qH_M (M-structure) to qLU (D-structure) via mapM2D.
  wp.launch(
    _map_m2d(enable_sleep),
    dim=(d.nworld, m.nD),
    inputs=[m.dof_treeid, m.mapM2D, m.qD_fullm_i, d.tree_awake, qH_M],
    outputs=[qLU],
  )

  # Compute RNE derivatives, scale by timestep, and add in-place to qLU.
  # Note: inverse dynamics Coriolis enters equations of motion as -qfrc_bias,
  # so M - dt * df/dv = M + dt * d(qfrc_bias)/dv.
  derivative.deriv_rne_vel(m, d, qLU)


@event_scope
def implicit(m: Model, d: Data):
  """Integrates fully implicit in velocity."""
  if m.opt.integrator == IntegratorType.IMPLICIT:
    free_block = wp.empty((d.nworld, m.body_freeadr.size), dtype=mat66)
    implicit_qlu(m, d, free_block=free_block)

    # Factorize and solve: qacc = qLU \ Ma
    qacc = wp.empty((d.nworld, m.nv), dtype=float)
    smooth.factor_solve_lu(m, d, d.qLU, qacc, d.efc.Ma)
    implicit_free_body(m, d, free_block, d.efc.Ma, qacc, solve=True)
    advance(m, d, qacc)
  elif (m.opt.disableflags & (DisableBit.ACTUATION | DisableBit.SPRING | DisableBit.DAMPER)) != (
    DisableBit.ACTUATION | DisableBit.SPRING | DisableBit.DAMPER
  ):
    enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
    # qDeriv is in M-structure; the scratch qLD matches d.qLD (per-block).
    qDeriv = wp.empty((d.nworld, m.nC), dtype=float)
    qLD = wp.empty_like(d.qLD)
    qLDiagInv = wp.empty((d.nworld, m.nv), dtype=float)
    # free-body blocks keep their damping derivatives; their rows of qDeriv are reset to M below
    free_block = wp.empty((d.nworld, m.body_freeadr.size), dtype=mat66)
    derivative.deriv_implicit_vel(m, d, qDeriv, free_block)
    wp.launch(
      _implicit_free_body_reset_m(enable_sleep),
      dim=(d.nworld, m.body_freeadr.size),
      inputs=[
        m.body_dofadr,
        m.body_treeid,
        m.M_rownnz,
        m.M_rowadr,
        m.body_freeadr,
        d.M,
        d.tree_awake,
      ],
      outputs=[qDeriv],
    )
    qacc = wp.empty((d.nworld, m.nv), dtype=float)
    smooth.factor_solve_i(m, d, qDeriv, qLD, qLDiagInv, qacc, d.efc.Ma, store_factor=False)
    implicit_free_body(m, d, free_block, d.efc.Ma, qacc, solve=True)
    advance(m, d, qacc)
  else:
    advance(m, d, d.qacc)


@event_scope
def fwd_kinematics(m: Model, d: Data):
  """Kinematics-dependent computations.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
  """
  sleep_enabled = bool(m.opt.enableflags & EnableBit.SLEEP)
  if sleep_enabled:
    woke = wp.zeros(1, dtype=int) if m.opt.graph_conditional else None
    sleep.wake(m, d, woke=woke)
    if woke is not None:
      wp.capture_if(woke, on_true=sleep.update_sleep, m=m, d=d)
    else:
      sleep.update_sleep(m, d)

  smooth.kinematics(m, d)
  smooth.com_pos(m, d)
  smooth.camlight(m, d)
  smooth.flex(m, d)
  smooth.tendon(m, d)

  if sleep_enabled and m.ntendon > 0:
    woke_ten = wp.zeros(1, dtype=int) if m.opt.graph_conditional else None
    sleep.wake_tendon(m, d, woke=woke_ten)
    if woke_ten is not None:
      wp.capture_if(woke_ten, on_true=sleep.update_sleep, m=m, d=d)
    else:
      sleep.update_sleep(m, d)


def needs_eq_com_vel(m: Model) -> bool:
  """Whether connect/weld targets need velocity kinematics during constraint assembly."""
  return bool(m.eq_connect_adr.size or m.eq_wld_adr.size) and not bool(
    m.opt.disableflags & (DisableBit.CONSTRAINT | DisableBit.EQUALITY)
  )


@event_scope
def fwd_position(m: Model, d: Data, factorize: bool = True):
  """Position-dependent computations.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    factorize: Flag to factorize inertia matrix.
  """
  fwd_position_rows(m, d, factorize, True)


def fwd_position_rows(m: Model, d: Data, factorize: bool, island_rows: bool):
  """fwd_position; island_rows: see constraint.make_constraint_rows."""
  fwd_kinematics(m, d)

  sleep_enabled = bool(m.opt.enableflags & EnableBit.SLEEP)

  if m.opt.run_collision_detection:
    if sleep_enabled:
      ctx = collision_driver.prepare_collision_context(m, d)
      # Contact callbacks may change geometry between passes; only the internal
      # callback-free path guarantees identical SAP projections.
      sap_reuse = m.callback.contactfilter is None and m.opt.broadphase != BroadphaseType.NXN
      collision_driver.collision(m, d, ctx=ctx, sort_contacts=False, update_awake_treepairs=False, sap_reuse=sap_reuse)

      ctx.woke.zero_()
      sleep.wake_collision(m, d, woke=ctx.woke)

      if m.opt.graph_conditional and (m.opt.broadphase == BroadphaseType.NXN or sap_reuse):

        def finish_wake():
          wp.copy(ctx.awake_prev, d.body_awake)
          sleep.update_sleep(m, d)
          collision_driver.collision(m, d, ctx=ctx, awake_prev=ctx.awake_prev, sort_contacts=False, sap_reuse=sap_reuse)

        wp.capture_if(ctx.woke, on_true=finish_wake)
      else:
        collision_driver.copy_body_awake_if_woke(m, d, ctx.woke, ctx.awake_prev)
        sleep.update_sleep(m, d, woke=ctx.woke)
        collision_driver.collision(
          m, d, ctx=ctx, awake_prev=ctx.awake_prev, woke=ctx.woke, sort_contacts=False, sap_reuse=sap_reuse
        )

      # Sort once after both passes. The second pass only appends contacts, and sorting allocates
      # scratch buffers, which CUDA conditional bodies do not support.
      if (
        d.naconmax > 0
        and not (m.opt.disableflags & (DisableBit.CONSTRAINT | DisableBit.CONTACT))
        and (m.opt.deterministic & DeterminismType.CONTACTS)
      ):
        sort.contacts(d)
    else:
      collision_driver.collision(m, d)

  if sleep_enabled:
    if m.neq > 0 or ((m.has_flex_stiff or m.has_flex_viscosity) and m.opt.integrator == IntegratorType.DISCRETE):
      woke_eq = wp.zeros(1, dtype=int)
      sleep.wake_equality(m, d, woke=woke_eq)
      if m.opt.graph_conditional:
        wp.capture_if(woke_eq, on_true=sleep.update_sleep, m=m, d=d)
      else:
        sleep.update_sleep(m, d, woke=woke_eq)

  # Connect/weld Jdot*v reads cvel and cdof_dot while constructing acceleration targets.
  if needs_eq_com_vel(m):
    smooth.com_vel(m, d)
  if island_rows:
    constraint.make_constraint(m, d)
  else:
    constraint.make_constraint_rows(m, d, False)

  # flag contacts and rows dropped by this pass: forward and the RK4 stages never reach _advance
  wp.launch(
    _check_overflow_builder(int(m.opt.warn_overflow)),
    dim=d.nworld,
    inputs=[d.nefc, d.nworld, d.naconmax, d.njmax, d.nacon, d.ncollision],
    outputs=[d.overflow],
  )

  smooth.crb(m, d)
  smooth.tendon_armature(m, d)
  if factorize:
    smooth.factor_m(m, d)

  if sleep_enabled and not (m.opt.disableflags & DisableBit.ISLAND):
    island.island(m, d, skip_no_sleep=True)
  smooth.transmission(m, d)
  if m.opt.integrator == IntegratorType.DISCRETE:
    derivative.eff_build(m, d)


@wp.kernel
def _actuator_velocity(
  # Data in:
  qvel_in: wp.array2d[float],
  moment_rownnz_in: wp.array2d[int],
  moment_rowadr_in: wp.array2d[int],
  moment_colind_in: wp.array2d[int],
  actuator_moment_in: wp.array2d[float],
  # Data out:
  actuator_velocity_out: wp.array2d[float],
):
  worldid, actid = wp.tid()

  rownnz = moment_rownnz_in[worldid, actid]
  rowadr = moment_rowadr_in[worldid, actid]

  vel = float(0.0)
  for i in range(rownnz):
    sparseid = rowadr + i
    colind = moment_colind_in[worldid, sparseid]
    vel += actuator_moment_in[worldid, sparseid] * qvel_in[worldid, colind]

  actuator_velocity_out[worldid, actid] = vel


@wp.kernel
def _tendon_velocity(
  # Model:
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  ten_J_in: wp.array2d[float],
  # Data out:
  ten_velocity_out: wp.array2d[float],
):
  worldid, tenid = wp.tid()

  velocity = float(0.0)
  rownnz = ten_J_rownnz[tenid]
  rowadr = ten_J_rowadr[tenid]
  for i in range(rownnz):
    sparseid = rowadr + i
    J = ten_J_in[worldid, sparseid]
    if J != 0.0:
      colind = ten_J_colind[sparseid]
      velocity += J * qvel_in[worldid, colind]

  ten_velocity_out[worldid, tenid] = velocity


@event_scope
def fwd_velocity(
  m: Model,
  d: Data,
  cfrc_int_in: Optional[wp.array] = None,
  skip_com_vel: bool = False,
  sph_state: Optional[sph.SphState] = None,
):
  """Velocity-dependent computations.

  ``skip_com_vel`` reuses velocity kinematics prepared for connect/weld targets by
  ``fwd_position``. Keep it false when equality waking may have changed the active trees.
  """
  if m.opt.disableflags & DisableBit.ACTUATION:
    d.actuator_velocity.zero_()
  else:
    wp.launch(
      _actuator_velocity,
      dim=(d.nworld, m.nactuator),
      inputs=[d.qvel, d.moment_rownnz, d.moment_rowadr, d.moment_colind, d.actuator_moment],
      outputs=[d.actuator_velocity],
    )

  wp.launch(
    _tendon_velocity,
    dim=(d.nworld, m.ntendon),
    inputs=[m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind, d.qvel, d.ten_J],
    outputs=[d.ten_velocity],
  )

  if not skip_com_vel:
    smooth.com_vel(m, d)
  passive.passive(m, d, sph_state=sph_state)
  smooth.rne(m, d, cfrc_int_in=cfrc_int_in)
  smooth.tendon_bias(m, d, d.qfrc_bias)
  if m.opt.integrator == IntegratorType.DISCRETE:
    derivative.eff_shift(m, d)


@wp.func
def scalar_act_dot(dyntype: int, dynprm: vec10, control: float, activation: float, period: float) -> float:
  """Returns the activation rate for integrator, filter, and muscle dynamics."""
  if dyntype == DynType.INTEGRATOR:
    return control
  if dyntype == DynType.FILTER or dyntype == DynType.FILTEREXACT:
    # rotational setpoint: filter toward the representative nearest the current act
    if period > 0.0:
      control -= period * wp.round((control - activation) / period)
    return (control - activation) / wp.max(dynprm[0], MJ_MINVAL)
  if dyntype == DynType.MUSCLE:
    return util_misc.muscle_dynamics(control, activation, dynprm)
  return 0.0


@cache_kernel
def _actuator_force(disable_actuator: bool = False, has_act_dyn: bool = False, gravity_enabled: bool = True):
  @wp.kernel(module="unique", module_options={"enable_backward": False})
  def kernel(
    # Model:
    na: int,
    ntendon: int,
    opt_timestep: wp.array[float],
    opt_gravity: wp.array[wp.vec3],
    opt_disableactuator: int,
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    actuator_trntype: wp.array[int],
    actuator_dyntype: wp.array[int],
    actuator_gaintype: wp.array[int],
    actuator_biastype: wp.array[int],
    actuator_ctrladr: wp.array[int],
    actuator_ctrlnum: wp.array[int],
    actuator_ctrlspec: wp.array[int],
    actuator_actadr: wp.array[int],
    actuator_actnum: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_dynprm: wp.array2d[vec10],
    actuator_gainprm: wp.array2d[vec10],
    actuator_biasprm: wp.array2d[vec10],
    actuator_actlimited: wp.array[bool],
    actuator_actrange: wp.array2d[wp.vec2],
    actuator_actearly: wp.array[bool],
    actuator_gravcomp: wp.array[bool],
    actuator_group: wp.array[int],
    actuator_forcelimited: wp.array[bool],
    actuator_forcerange: wp.array2d[wp.vec2],
    actuator_ctrllimited: wp.array[bool],
    actuator_ctrlrange: wp.array2d[wp.vec2],
    actuator_gear: wp.array2d[wp.spatial_vector],
    actuator_acc0: wp.array2d[float],
    actuator_lengthrange: wp.array2d[wp.vec2],
    flg_gravcomp: wp.array[int],
    # Data in:
    act_in: wp.array2d[float],
    ctrl_in: wp.array2d[float],
    actuator_length_in: wp.array2d[float],
    actuator_velocity_in: wp.array2d[float],
    qfrc_gravcomp_in: wp.array2d[float],
    # In:
    dsbl_clampctrl: int,
    # Data out:
    act_dot_out: wp.array2d[float],
    actuator_force_out: wp.array2d[float],
  ):
    worldid, uid = wp.tid()

    uadr = actuator_ctrladr[uid]
    ctrlnum = actuator_ctrlnum[uid]
    ctrl = 0.0
    if ctrlnum > 0:
      ctrl = util_misc.clamp_ctrl(actuator_ctrllimited, actuator_ctrlrange, ctrl_in, worldid, uadr, dsbl_clampctrl)
    ctrl_act = ctrl
    u_first = ctrl

    dyntype = actuator_dyntype[uid]
    gaintype = actuator_gaintype[uid]
    biastype = actuator_biastype[uid]
    trntype = actuator_trntype[uid]
    trnid = actuator_trnid[uid]
    gainprm = actuator_gainprm[worldid % actuator_gainprm.shape[0], uid]
    biasprm = actuator_biasprm[worldid % actuator_biasprm.shape[0], uid]
    gear = actuator_gear[worldid % actuator_gear.shape[0], uid]
    period = _wrap_period(
      jnt_type,
      trntype,
      dyntype,
      gaintype,
      biastype,
      trnid,
      gainprm,
      biasprm,
      gear,
    )

    tau_gc = float(0.0)
    if wp.static(gravity_enabled):
      tau_gc = util_misc.actuator_gravcomp_force(
        opt_gravity,
        jnt_dofadr,
        actuator_trnid,
        actuator_gravcomp,
        actuator_gear,
        flg_gravcomp,
        qfrc_gravcomp_in,
        worldid,
        uid,
      )

    act_first = actuator_actadr[uid]
    if na and act_first >= 0:
      act_last = act_first + actuator_actnum[uid] - 1
      dynprm = actuator_dynprm[worldid % actuator_dynprm.shape[0], uid]

      if dyntype == DynType.INTEGRATOR:
        act_dot = scalar_act_dot(dyntype, dynprm, ctrl, 0.0, 0.0)
      elif dyntype == DynType.FILTER or dyntype == DynType.FILTEREXACT:
        act = act_in[worldid, act_last]
        act_dot = scalar_act_dot(dyntype, dynprm, ctrl, act, period)
      elif dyntype == DynType.MUSCLE:
        act = act_in[worldid, act_last]
        act_dot = scalar_act_dot(dyntype, dynprm, ctrl, act, 0.0)
      elif dyntype == DynType.DCMOTOR:
        slots = util_misc.dcmotor_slots(dynprm, gainprm)
        adr = act_first

        act_dot = 0.0

        # slew rate
        if slots[0] >= 0:
          if ctrlnum > 0:
            u_first, act_dot = _slew_limit(
              u_first,
              act_in[worldid, adr],
              dynprm[7],
              opt_timestep[worldid % opt_timestep.shape[0]],
              0.0,
            )
          else:
            u_first = 0.0
            act_dot = 0.0
          act_dot_out[worldid, adr] = act_dot
          adr += 1

        # integral
        x_I = 0.0
        if slots[1] >= 0:
          x_I = act_in[worldid, adr]
          Imax = dynprm[8]
          act_dot = u_first - actuator_length_in[worldid, uid]

          if Imax > 0.0:
            if x_I >= Imax:
              act_dot = wp.min(act_dot, 0.0)
            elif x_I <= -Imax:
              act_dot = wp.max(act_dot, 0.0)

          act_dot_out[worldid, adr] = act_dot
          adr += 1

        # voltage
        V = 0.0
        if ctrlnum > 0:
          tau_gc_dc = tau_gc if gaintype == GainType.DCMOTOR else 0.0
          V = util_misc.dcmotor_voltage(
            actuator_ctrllimited,
            actuator_ctrlrange,
            ctrl_in,
            worldid,
            uadr,
            actuator_ctrlspec[uid],
            u_first,
            actuator_length_in[worldid, uid],
            actuator_velocity_in[worldid, uid],
            x_I,
            tau_gc_dc,
            gainprm,
            dsbl_clampctrl,
          )

        # temperature
        R = gainprm[0]
        K = gainprm[1]
        te = wp.max(MJ_MINVAL, dynprm[0])

        if slots[2] >= 0:
          RT = dynprm[2]
          C = dynprm[3]
          Ta = dynprm[4]
          alpha = gainprm[2]
          T0 = gainprm[3]
          T = act_in[worldid, adr]
          R_eff = wp.max(MJ_MINVAL, R * (1.0 + alpha * (T + Ta - T0)))

          if slots[4] >= 0:
            current = act_in[worldid, act_last]
          else:
            current = (V - K * actuator_velocity_in[worldid, uid]) / R_eff
          if actuator_forcelimited[uid] and K > 0.0:
            tau_sat = gainprm[8] if gaintype == GainType.DCMOTOR else 0.0
            forcerange = actuator_forcerange[worldid % actuator_forcerange.shape[0], uid]
            current = _clamp_dcmotor_current(current, forcerange, K, tau_sat)

          act_dot = (R_eff * current * current - T / RT) / C
          act_dot_out[worldid, adr] = act_dot
          adr += 1
          R = R_eff
        else:
          R = wp.max(MJ_MINVAL, R)

        # bristle
        if slots[3] >= 0:
          sigma0 = dynprm[5]
          biasprm = actuator_biasprm[worldid % actuator_biasprm.shape[0], uid]
          F_C = biasprm[3]
          F_S = biasprm[4]
          v_S = biasprm[5]
          z = act_in[worldid, adr]
          g = util_misc.lugre_stribeck(actuator_velocity_in[worldid, uid], F_C, F_S, v_S)
          a = -sigma0 * wp.abs(actuator_velocity_in[worldid, uid]) / wp.max(MJ_MINVAL, g)
          act_dot = a * z + actuator_velocity_in[worldid, uid]
          act_dot_out[worldid, adr] = act_dot
          adr += 1

        # current
        if slots[4] >= 0:
          dimax = dynprm[1]
          act_dot = (V / R - K / R * actuator_velocity_in[worldid, uid] - act_in[worldid, act_last]) / te
          if dimax > 0.0:
            act_dot = wp.clamp(act_dot, -dimax, dimax)
          act_dot_out[worldid, act_last] = act_dot

      elif dyntype == DynType.PID:
        actnum = actuator_actnum[uid]
        act_dot = 0.0

        # slew rate limit on position setpoint (slot 0 when actnum == 2)
        if actnum == 2 or dynprm[1] > 0.0:
          slew_dot = 0.0
          if dynprm[1] > 0.0:
            if ctrlnum > 0:
              u_first, slew_dot = _slew_limit(
                u_first,
                act_in[worldid, act_first],
                dynprm[1],
                opt_timestep[worldid % opt_timestep.shape[0]],
                period,
              )
            else:
              u_first = 0.0
          if actnum == 2:
            act_dot_out[worldid, act_first] = slew_dot
          else:
            act_dot = slew_dot

        # integral of position error (kept in act_last even if slewmax == 0 in batch)
        if gainprm[0] > 0.0 and (actnum == 2 or dynprm[1] <= 0.0):
          err = u_first - actuator_length_in[worldid, uid]
          if period > 0.0:
            err -= period * wp.round(err / period)
          imax = dynprm[0]
          if imax > 0.0:
            z = act_in[worldid, act_last]
            if z >= imax:
              err = wp.min(err, 0.0)
            elif z <= -imax:
              err = wp.max(err, 0.0)
          act_dot = err

      elif dyntype == DynType.USER:
        if wp.static(not has_act_dyn):
          # zero earlier slots; act_last is cleared below
          for j in range(act_first, act_last):
            act_dot_out[worldid, j] = 0.0
        act_dot = 0.0
      else:  # DynType.NONE
        act_dot = 0.0

      if wp.static(has_act_dyn):
        if dyntype != DynType.USER:
          act_dot_out[worldid, act_last] = act_dot
      else:
        act_dot_out[worldid, act_last] = act_dot

      if actuator_actearly[uid]:
        if (
          dyntype == DynType.INTEGRATOR
          or dyntype == DynType.NONE
          or dyntype == DynType.USER
          or dyntype == DynType.DCMOTOR
          or dyntype == DynType.PID
        ):
          act = act_in[worldid, act_last]
        if wp.static(has_act_dyn):
          if dyntype == DynType.USER:
            act_dot = act_dot_out[worldid, act_last]

        if dyntype == DynType.DCMOTOR:
          gainprm = actuator_gainprm[worldid % actuator_gainprm.shape[0], uid]
          slots = util_misc.dcmotor_slots(dynprm, gainprm)
          offset = actuator_actnum[uid] - 1

          if offset == slots[4]:  # current
            te = wp.max(MJ_MINVAL, dynprm[0])
            ctrl_act = act + act_dot * te * (1.0 - wp.exp(-opt_timestep[worldid % opt_timestep.shape[0]] / te))
          elif offset == slots[3]:  # bristle
            sigma0 = dynprm[5]
            biasprm = actuator_biasprm[worldid % actuator_biasprm.shape[0], uid]
            F_C = biasprm[3]
            F_S = biasprm[4]
            v_S = biasprm[5]
            velocity = actuator_velocity_in[worldid, uid]
            g = util_misc.lugre_stribeck(velocity, F_C, F_S, v_S)
            a = -sigma0 * wp.abs(velocity) / wp.max(MJ_MINVAL, g)
            h = opt_timestep[worldid % opt_timestep.shape[0]]
            exp_ah = wp.exp(a * h)
            int_h = h
            if wp.abs(a) > MJ_MINVAL:
              int_h = (exp_ah - 1.0) / a
            ctrl_act = exp_ah * act + int_h * velocity
          elif offset == slots[1]:  # integral
            ctrl_act = act + act_dot * opt_timestep[worldid % opt_timestep.shape[0]]
            Imax = dynprm[8]
            if Imax > 0.0:
              ctrl_act = wp.clamp(ctrl_act, -Imax, Imax)
          else:  # temperature or slew or default
            ctrl_act = act + act_dot * opt_timestep[worldid % opt_timestep.shape[0]]
        else:
          ctrl_act = next_act(
            opt_timestep[worldid % opt_timestep.shape[0]],
            dyntype,
            dynprm,
            actuator_actrange[worldid % actuator_actrange.shape[0], uid],
            act,
            act_dot,
            1.0,
            actuator_actlimited[uid],
          )
      else:
        ctrl_act = act_in[worldid, act_last]

    if wp.static(disable_actuator):
      if util_misc.actuator_disabled(opt_disableactuator, actuator_group[uid]):
        actuator_force_out[worldid, uid] = 0.0
        return

    length = actuator_length_in[worldid, uid]
    velocity = actuator_velocity_in[worldid, uid]

    # gain
    dynprm = actuator_dynprm[worldid % actuator_dynprm.shape[0], uid]

    gain = 0.0
    if gaintype == GainType.FIXED:
      gain = gainprm[0]
    elif gaintype == GainType.AFFINE:
      gain = gainprm[0] + gainprm[1] * length + gainprm[2] * velocity
    elif gaintype == GainType.MUSCLE:
      acc0 = actuator_acc0[worldid % actuator_acc0.shape[0], uid]
      lengthrange = actuator_lengthrange[worldid % actuator_lengthrange.shape[0], uid]
      gain = util_misc.muscle_gain(length, velocity, lengthrange, acc0, gainprm)
    elif gaintype == GainType.DCMOTOR:
      K = gainprm[1]
      te = dynprm[0]
      R = util_misc.dcmotor_resistance(act_in, worldid, act_first, dynprm, gainprm)

      gain = K if te > 0.0 else K / R

      if te <= 0.0:
        if ctrlnum == 0:
          ctrl_act = 0.0
        elif (actuator_ctrlspec[uid] & (CtrlInput.POS | CtrlInput.VEL | CtrlInput.FF)) != 0 or tau_gc != 0.0:
          x_I = 0.0
          if na and act_first >= 0:
            slots = util_misc.dcmotor_slots(dynprm, gainprm)
            if slots[1] >= 0:
              x_I = act_in[worldid, act_first + slots[1]]
          ctrl_act = util_misc.dcmotor_voltage(
            actuator_ctrllimited,
            actuator_ctrlrange,
            ctrl_in,
            worldid,
            uadr,
            actuator_ctrlspec[uid],
            u_first,
            length,
            velocity,
            x_I,
            tau_gc,
            gainprm,
            dsbl_clampctrl,
          )
        else:
          ctrl_act = u_first
    # GainType.USER: gain stays 0, modified by act_gain_callback

    # bias
    bias = 0.0  # BiasType.NONE or BiasType.USER (modified by act_bias_callback)
    if biastype == BiasType.AFFINE:
      bias = biasprm[0] + biasprm[1] * length + biasprm[2] * velocity
    elif biastype == BiasType.MUSCLE:
      acc0 = actuator_acc0[worldid % actuator_acc0.shape[0], uid]
      lengthrange = actuator_lengthrange[worldid % actuator_lengthrange.shape[0], uid]
      bias = util_misc.muscle_bias(length, lengthrange, acc0, biasprm)
    elif biastype == BiasType.DCMOTOR:
      if dynprm[0] <= 0.0:
        K = gainprm[1]
        bias -= gain * K * velocity

    if gaintype == GainType.PID:
      u4 = util_misc.unpack_servo_inputs(
        actuator_ctrllimited,
        actuator_ctrlrange,
        ctrl_in,
        worldid,
        uadr,
        actuator_ctrlspec[uid],
        u_first,
        dsbl_clampctrl,
      )
      qref = u4[0]
      if period > 0.0:
        qref -= period * wp.round((qref - length) / period)
      force = -biasprm[1] * qref - biasprm[2] * u4[1] + u4[2]
      if na and act_first >= 0 and gainprm[0] > 0.0 and (actuator_actnum[uid] == 2 or dynprm[1] <= 0.0):
        force += gainprm[0] * ctrl_act
      force += bias
    else:
      if period > 0.0:
        err = ctrl_act - length
        ctrl_act -= period * wp.round(err / period)

      force = gain * ctrl_act + bias

    # add actuator-level gravity compensation (DC motors inject it into voltage above)
    if tau_gc != 0.0 and gaintype != GainType.DCMOTOR:
      force += tau_gc

    # DC motor magnetic saturation (before force clamping and mechanical forces)
    if gaintype == GainType.DCMOTOR and gainprm[8] > 0.0:
      tau_sat = gainprm[8]
      force = tau_sat * wp.tanh(force / tau_sat)

    if not (ntendon > 0 and trntype == TrnType.TENDON):
      if actuator_forcelimited[uid]:
        forcerange = actuator_forcerange[worldid % actuator_forcerange.shape[0], uid]
        force = wp.clamp(force, forcerange[0], forcerange[1])

      # add DC motor mechanical forces (not subject to current limits)
      if biastype == BiasType.DCMOTOR:
        # cogging torque
        A = biasprm[0]
        if A != 0.0:
          Np = biasprm[1]
          phi = biasprm[2]
          force += A * wp.sin(Np * length + phi)

        # LuGre friction
        sigma0 = dynprm[5]
        if na and act_first >= 0 and sigma0 > 0.0:
          sigma1 = dynprm[6]
          slots = util_misc.dcmotor_slots(dynprm, gainprm)
          adr = act_first + slots[3]  # slots[3] is bristle
          z = act_in[worldid, adr]
          z_dot = act_dot_out[worldid, adr]
          force -= sigma0 * z + sigma1 * z_dot

    actuator_force_out[worldid, uid] = force

  return kernel


@cache_kernel
def _tendon_actuator_force(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    # Data in:
    actuator_force_in: wp.array2d[float],
    # Out:
    ten_actfrc_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()

    if actuator_trntype[actid] == TrnType.TENDON:
      tenid = actuator_trnid[actid][0]
      # TODO(team): only compute for tendons with force limits?
      wp.atomic_add(ten_actfrc_out[worldid], tenid, actuator_force_in[worldid, actid])

  return kernel


@cache_kernel
def _tendon_actuator_force_clamp(disable_actuator: bool = False):
  @wp.kernel(module="unique", module_options={"enable_backward": False})
  def kernel(
    # Model:
    opt_disableactuator: int,
    tendon_actfrclimited: wp.array[bool],
    tendon_actfrcrange: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_biastype: wp.array[int],
    actuator_actadr: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_dynprm: wp.array2d[vec10],
    actuator_gainprm: wp.array2d[vec10],
    actuator_biasprm: wp.array2d[vec10],
    actuator_group: wp.array[int],
    actuator_forcelimited: wp.array[bool],
    actuator_forcerange: wp.array2d[wp.vec2],
    # Data in:
    act_in: wp.array2d[float],
    act_dot_in: wp.array2d[float],
    actuator_length_in: wp.array2d[float],
    actuator_force_in: wp.array2d[float],
    # In:
    ten_actfrc_in: wp.array2d[float],
    # Data out:
    actuator_force_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()

    if actuator_trntype[actid] != TrnType.TENDON:
      return

    if wp.static(disable_actuator):
      if util_misc.actuator_disabled(opt_disableactuator, actuator_group[actid]):
        return

    tenid = actuator_trnid[actid][0]
    ten_limited = tendon_actfrclimited[tenid]
    frc_limited = actuator_forcelimited[actid]
    is_dcmotor = actuator_biastype[actid] == BiasType.DCMOTOR
    if not ten_limited and not frc_limited and not is_dcmotor:
      return

    force = actuator_force_in[worldid, actid]
    if ten_limited:
      ten_actfrc = ten_actfrc_in[worldid, tenid]
      if ten_actfrc != 0.0:
        actfrcrange = tendon_actfrcrange[worldid % tendon_actfrcrange.shape[0], tenid]
        if ten_actfrc < actfrcrange[0]:
          force *= actfrcrange[0] / ten_actfrc
        elif ten_actfrc > actfrcrange[1]:
          force *= actfrcrange[1] / ten_actfrc

    if frc_limited:
      forcerange = actuator_forcerange[worldid % actuator_forcerange.shape[0], actid]
      force = wp.clamp(force, forcerange[0], forcerange[1])

    # add DC motor mechanical forces (not subject to current or tendon force limits)
    if is_dcmotor:
      force += util_misc.dcmotor_mech_force(
        act_in,
        act_dot_in,
        worldid,
        actuator_actadr[actid],
        actuator_length_in[worldid, actid],
        actuator_dynprm[worldid % actuator_dynprm.shape[0], actid],
        actuator_gainprm[worldid % actuator_gainprm.shape[0], actid],
        actuator_biasprm[worldid % actuator_biasprm.shape[0], actid],
      )

    actuator_force_out[worldid, actid] = force

  return kernel


@cache_kernel
def _qfrc_actuator(nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    actuator_force_in: wp.array2d[float],
    # Data out:
    qfrc_actuator_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()

    rownnz = moment_rownnz_in[worldid, actid]
    rowadr = moment_rowadr_in[worldid, actid]
    act_force = actuator_force_in[worldid, actid]

    for i in range(rownnz):
      sparseid = rowadr + i
      colind = moment_colind_in[worldid, sparseid]
      qfrc = actuator_moment_in[worldid, sparseid] * act_force
      wp.atomic_add(qfrc_actuator_out[worldid], colind, qfrc)

  return kernel


@cache_kernel
def _qfrc_actuator_gravcomp_limits(gravity_enabled: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    jnt_actfrclimited: wp.array[bool],
    jnt_actgravcomp: wp.array[int],
    jnt_actfrcrange: wp.array2d[wp.vec2],
    dof_jntid: wp.array[int],
    flg_gravcomp: wp.array[int],
    # Data in:
    qfrc_gravcomp_in: wp.array2d[float],
    qfrc_actuator_in: wp.array2d[float],
    # Data out:
    qfrc_actuator_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    jntid = dof_jntid[dofid]

    qfrc = qfrc_actuator_in[worldid, dofid]

    # actuator-level gravity compensation, skip if added as passive force
    if wp.static(gravity_enabled):
      if flg_gravcomp[0] != 0 and jnt_actgravcomp[jntid]:
        qfrc += qfrc_gravcomp_in[worldid, dofid]

    # limits
    if jnt_actfrclimited[jntid]:
      frcrange = jnt_actfrcrange[worldid % jnt_actfrcrange.shape[0], jntid]
      qfrc = wp.clamp(qfrc, frcrange[0], frcrange[1])

    qfrc_actuator_out[worldid, dofid] = qfrc

  return kernel


@event_scope
def fwd_actuation(m: Model, d: Data, sph_state: Optional[sph.SphState] = None):
  """Actuation-dependent computations."""
  if not m.nactuator or (m.opt.disableflags & DisableBit.ACTUATION):
    d.act_dot.zero_()
    d.qfrc_actuator.zero_()
    d.actuator_force.zero_()
  else:
    # read delayed ctrl (or direct copy if no delay)
    if m.nhistory > 0:
      ctrl = wp.empty((d.nworld, m.nu), dtype=float)
      history.read_ctrl_delayed(m, d, ctrl)
    else:
      ctrl = d.ctrl

    has_act_dyn = bool(m.na and m.callback.act_dyn)
    if has_act_dyn:
      # clear act_dot and run user dynamics before force evaluation so actearly reads act_dot
      d.act_dot.zero_()
      m.callback.act_dyn(m, d)

    gravity_enabled = not (m.opt.disableflags & DisableBit.GRAVITY)
    wp.launch(
      _actuator_force(bool(m.opt.disableactuator), has_act_dyn, gravity_enabled),
      dim=(d.nworld, m.nactuator),
      inputs=[
        m.na,
        m.ntendon,
        m.opt.timestep,
        m.opt.gravity,
        m.opt.disableactuator,
        m.jnt_type,
        m.jnt_dofadr,
        m.actuator_trntype,
        m.actuator_dyntype,
        m.actuator_gaintype,
        m.actuator_biastype,
        m.actuator_ctrladr,
        m.actuator_ctrlnum,
        m.actuator_ctrlspec,
        m.actuator_actadr,
        m.actuator_actnum,
        m.actuator_trnid,
        m.actuator_dynprm,
        m.actuator_gainprm,
        m.actuator_biasprm,
        m.actuator_actlimited,
        m.actuator_actrange,
        m.actuator_actearly,
        m.actuator_gravcomp,
        m.actuator_group,
        m.actuator_forcelimited,
        m.actuator_forcerange,
        m.actuator_ctrllimited,
        m.actuator_ctrlrange,
        m.actuator_gear,
        m.actuator_acc0,
        m.actuator_lengthrange,
        m.flg_gravcomp,
        d.act,
        ctrl,
        d.actuator_length,
        d.actuator_velocity,
        d.qfrc_gravcomp,
        m.opt.disableflags & DisableBit.CLAMPCTRL,
      ],
      outputs=[d.act_dot, d.actuator_force],
    )

    if m.callback.act_gain:
      m.callback.act_gain(m, d)
    if m.callback.act_bias:
      m.callback.act_bias(m, d)

    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    if m.ntendon:
      # total actuator force at tendon
      ten_actfrc = wp.zeros((d.nworld, m.ntendon), dtype=float)
      wp.launch(
        _tendon_actuator_force(det_atomics),
        dim=(d.nworld, m.nactuator),
        inputs=[m.actuator_trntype, m.actuator_trnid, d.actuator_force],
        outputs=[ten_actfrc],
      )

      wp.launch(
        _tendon_actuator_force_clamp(bool(m.opt.disableactuator)),
        dim=(d.nworld, m.nactuator),
        inputs=[
          m.opt.disableactuator,
          m.tendon_actfrclimited,
          m.tendon_actfrcrange,
          m.actuator_trntype,
          m.actuator_biastype,
          m.actuator_actadr,
          m.actuator_trnid,
          m.actuator_dynprm,
          m.actuator_gainprm,
          m.actuator_biasprm,
          m.actuator_group,
          m.actuator_forcelimited,
          m.actuator_forcerange,
          d.act,
          d.act_dot,
          d.actuator_length,
          d.actuator_force,
          ten_actfrc,
        ],
        outputs=[d.actuator_force],
      )

    # TODO(team): optimize performance
    d.qfrc_actuator.zero_()
    wp.launch(
      _qfrc_actuator(m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nactuator),
      inputs=[
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
        d.actuator_moment,
        d.actuator_force,
      ],
      outputs=[d.qfrc_actuator],
    )

  # actuator-level gravity compensation and limits, applies without actuators
  if not (m.opt.disableflags & DisableBit.ACTUATION):
    gravity_enabled = not (m.opt.disableflags & DisableBit.GRAVITY)
    wp.launch(
      _qfrc_actuator_gravcomp_limits(gravity_enabled),
      dim=(d.nworld, m.nv),
      inputs=[
        m.jnt_actfrclimited,
        m.jnt_actgravcomp,
        m.jnt_actfrcrange,
        m.dof_jntid,
        m.flg_gravcomp,
        d.qfrc_gravcomp,
        d.qfrc_actuator,
      ],
      outputs=[d.qfrc_actuator],
    )

  if m.opt.integrator == IntegratorType.DISCRETE:
    derivative.eff_actuation(m, d, sph_state=sph_state)
    constraint.regularize_constraint(m, d)


@cache_kernel
def _qfrc_smooth(enable_sleep: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    dof_bodyid: wp.array[int],
    # Data in:
    qfrc_applied_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    qfrc_bias_in: wp.array2d[float],
    qfrc_passive_in: wp.array2d[float],
    qfrc_actuator_in: wp.array2d[float],
    # Data out:
    qfrc_smooth_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()

    if wp.static(enable_sleep):
      bodyid = dof_bodyid[dofid]
      tree = body_treeid[bodyid]
      if tree >= 0 and tree_awake_in[worldid, tree] == 0:
        qfrc_smooth_out[worldid, dofid] = 0.0
        return

    qfrc_smooth_out[worldid, dofid] = (
      qfrc_passive_in[worldid, dofid]
      - qfrc_bias_in[worldid, dofid]
      + qfrc_actuator_in[worldid, dofid]
      + qfrc_applied_in[worldid, dofid]
    )

  return kernel


@event_scope
def fwd_acceleration(
  m: Model,
  d: Data,
  factorize: bool = False,
  sph_state: Optional[sph.SphState] = None,
):
  """Add up all non-constraint forces, compute qacc_smooth.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    factorize: Flag to factorize inertia matrix.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _qfrc_smooth(enable_sleep),
    dim=(d.nworld, m.nv),
    inputs=[
      m.body_treeid,
      m.dof_bodyid,
      d.qfrc_applied,
      d.tree_awake,
      d.qfrc_bias,
      d.qfrc_passive,
      d.qfrc_actuator,
    ],
    outputs=[d.qfrc_smooth],
  )
  xfrc_accumulate(m, d, d.qfrc_smooth)

  if smooth.skip_qacc_smooth(m, d):
    return
  if m.opt.integrator == IntegratorType.DISCRETE:
    if solver.use_eff_solve_newton(m, d):
      solver.eff_solve_newton(m, d, d.qacc_smooth, sph_state=sph_state)
    else:
      derivative.eff_solve(m, d, d.qacc_smooth, sph_state=sph_state)
  elif factorize:
    # the CG solver (solve_m for Mgrad, including SPH pressure), noslip (M^-1 J'), and actuator
    # efficiency read the factor
    eff_active = bool(
      m.flg_efficiency and not (m.opt.disableflags & (DisableBit.FRICTIONLOSS | DisableBit.ACTUATION | DisableBit.CONSTRAINT))
    )
    use_pressure = m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT)
    store_factor = (m.opt.solver == SolverType.CG) or use_pressure or (m.opt.noslip_iterations > 0) or eff_active
    smooth.factor_solve_i(m, d, d.M, d.qLD, d.qLDiagInv, d.qacc_smooth, d.qfrc_smooth, store_factor=store_factor)
  else:
    smooth.solve_m(m, d, d.qacc_smooth, d.qfrc_smooth)


def _fwd_pos_energy_and_sensors(m: Model, d: Data, factorize: bool, skip_sensor: bool = False) -> Tuple[bool, bool]:
  """Run fwd_position, energy prerequisites, and sensor_pos; return (energy, e_kinetic_in_pos)."""
  energy = bool(m.opt.enableflags & EnableBit.ENERGY)
  run_sensor = not skip_sensor and not (m.opt.disableflags & DisableBit.SENSOR)
  e_kinetic_in_pos = energy and run_sensor and m.sensor_e_kinetic

  fwd_position(m, d, factorize=factorize)
  if energy:
    sensor.energy_pos(m, d)
    if e_kinetic_in_pos:
      sensor.energy_vel(m, d)
  if run_sensor:
    sensor.sensor_pos(m, d, skip_energy_pos=energy, skip_energy_vel=e_kinetic_in_pos, clear_energy_if_unused=not energy)
  elif not energy:
    d.energy.zero_()
  return energy, e_kinetic_in_pos


def _forward(m: Model, d: Data, skip_sensor: bool = False) -> Optional[sph.SphState]:
  check_discrete(m)
  energy, e_kinetic_in_pos = _fwd_pos_energy_and_sensors(m, d, factorize=False, skip_sensor=skip_sensor)
  sph_state = (
    sph.sph_build_state(m, d)
    if (
      (m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER))
      or (m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT))
    )
    else None
  )

  fwd_velocity(
    m,
    d,
    skip_com_vel=needs_eq_com_vel(m) and not bool(m.opt.enableflags & EnableBit.SLEEP),
    sph_state=sph_state,
  )
  if not skip_sensor:
    sensor.sensor_vel(m, d)
  if energy and not e_kinetic_in_pos:
    sensor.energy_vel(m, d)

  if not (m.opt.disableflags & DisableBit.ACTUATION):
    if m.callback.control:
      m.callback.control(m, d)
  fwd_actuation(m, d, sph_state=sph_state)
  fwd_acceleration(m, d, factorize=True, sph_state=sph_state)

  if not ipc.ipc_skip_constraint(m):
    solver.solve(m, d, sph_state=sph_state)
    if m.opt.integrator == IntegratorType.DISCRETE:
      launch_discrete_free_gyro(m, d, d.qacc, d.qacc, False)
  else:
    wp.copy(d.qacc, d.qacc_smooth)
    d.solver_niter.zero_()
    if m.flg_efficiency:
      constraint.efficiency_refresh(m, d)
  if m.opt.run_rne_postconstraint:
    smooth.rne_postconstraint(m, d)
  if not skip_sensor:
    sensor.sensor_acc(m, d, skip_rne_postconstraint=m.opt.run_rne_postconstraint)
  return sph_state


@event_scope
def forward(m: Model, d: Data):
  """Forward dynamics."""
  _forward(m, d)


@event_scope
def discrete(m: Model, d: Data, sph_state: Optional[sph.SphState] = None):
  """Advance simulation using discrete integrator."""
  if ipc.is_ipc(m):
    ipc.ipc(m, d, sph_state=sph_state)
  else:
    advance(m, d, d.qacc)


@event_scope
def step(m: Model, d: Data):
  """Advance simulation."""
  sph_state = _forward(m, d)

  if m.opt.integrator == IntegratorType.EULER:
    euler(m, d)
  elif m.opt.integrator == IntegratorType.RK4:
    rungekutta4(m, d)
  elif m.opt.integrator in (IntegratorType.IMPLICITFAST, IntegratorType.IMPLICIT):
    implicit(m, d)
  elif m.opt.integrator == IntegratorType.DISCRETE:
    discrete(m, d, sph_state=sph_state)
  else:
    raise NotImplementedError(f"integrator {m.opt.integrator} not implemented.")


@event_scope
def step1(m: Model, d: Data):
  """Advance simulation in two phases: before input is set by user."""
  check_discrete(m)
  energy, e_kinetic_in_pos = _fwd_pos_energy_and_sensors(m, d, factorize=not smooth.skip_qacc_smooth(m, d))

  fwd_velocity(m, d, skip_com_vel=needs_eq_com_vel(m) and not bool(m.opt.enableflags & EnableBit.SLEEP))
  sensor.sensor_vel(m, d)
  if energy and not e_kinetic_in_pos:
    sensor.energy_vel(m, d)

  if not (m.opt.disableflags & DisableBit.ACTUATION):
    if m.callback.control:
      m.callback.control(m, d)


@event_scope
def step2(m: Model, d: Data):
  """Advance simulation in two phases: after input is set by user."""
  sph_state = (
    sph.sph_build_state(m, d)
    if (
      (m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER))
      or (m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT))
    )
    else None
  )
  fwd_actuation(m, d, sph_state=sph_state)
  fwd_acceleration(m, d, sph_state=sph_state)
  if not ipc.ipc_skip_constraint(m):
    solver.solve(m, d, sph_state=sph_state)
    if m.opt.integrator == IntegratorType.DISCRETE:
      launch_discrete_free_gyro(m, d, d.qacc, d.qacc, False)
  else:
    wp.copy(d.qacc, d.qacc_smooth)
    d.solver_niter.zero_()
    if m.flg_efficiency:
      constraint.efficiency_refresh(m, d)
  if m.opt.run_rne_postconstraint:
    smooth.rne_postconstraint(m, d)
  sensor.sensor_acc(m, d, skip_rne_postconstraint=m.opt.run_rne_postconstraint)

  # integrate with Euler, implicitfast, or discrete
  if m.opt.integrator in (IntegratorType.IMPLICITFAST, IntegratorType.IMPLICIT):
    implicit(m, d)
  elif m.opt.integrator == IntegratorType.DISCRETE:
    discrete(m, d, sph_state=sph_state)
  else:
    # note: RK4 defaults to Euler
    euler(m, d)
