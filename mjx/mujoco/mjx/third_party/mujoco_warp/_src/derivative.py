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

from mujoco.mjx.third_party.mujoco_warp._src import history
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import passive
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import sph
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import util_misc
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import _tile_sync
from mujoco.mjx.third_party.mujoco_warp._src.passive import _rod_hinge
from mujoco.mjx.third_party.mujoco_warp._src.passive import _rod_pad44
from mujoco.mjx.third_party.mujoco_warp._src.passive import ellipsoid_max_moment
from mujoco.mjx.third_party.mujoco_warp._src.passive import geom_semiaxes
from mujoco.mjx.third_party.mujoco_warp._src.passive import rod_stencil
from mujoco.mjx.third_party.mujoco_warp._src.passive import rod_stencil_jacobian
from mujoco.mjx.third_party.mujoco_warp._src.support import next_act
from mujoco.mjx.third_party.mujoco_warp._src.types import FLEX_INTERP_MAX_NODES
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import ROD_HINGE_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import SHELL_BEND_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import BiasType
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
from mujoco.mjx.third_party.mujoco_warp._src.types import SolverType
from mujoco.mjx.third_party.mujoco_warp._src.types import TendonType
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat43
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import mat66
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6i
from mujoco.mjx.third_party.mujoco_warp._src.types import vec10
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})


@wp.func
def _jnt_actfrc_clamped(
  # Model:
  jnt_dofadr: wp.array[int],
  jnt_actfrclimited: wp.array[bool],
  jnt_actfrcrange: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  # Data in:
  qfrc_actuator_in: wp.array2d[float],
  # In:
  worldid: int,
  actid: int,
) -> bool:
  trntype = actuator_trntype[actid]
  if trntype == TrnType.JOINT or trntype == TrnType.JOINTINPARENT:
    jntid = actuator_trnid[actid][0]
    if jnt_actfrclimited[jntid]:
      jnt_force = qfrc_actuator_in[worldid, jnt_dofadr[jntid]]
      actfrcrange = jnt_actfrcrange[worldid % jnt_actfrcrange.shape[0], jntid]
      if jnt_force <= actfrcrange[0] or jnt_force >= actfrcrange[1]:
        return True
  return False


@wp.func
def _tendon_actfrc_clamped(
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
  # Data in:
  act_in: wp.array2d[float],
  act_dot_in: wp.array2d[float],
  actuator_length_in: wp.array2d[float],
  actuator_force_in: wp.array2d[float],
  # In:
  worldid: int,
  actid: int,
) -> bool:
  if actuator_trntype[actid] == TrnType.TENDON:
    tenid = actuator_trnid[actid][0]
    if tendon_actfrclimited[tenid]:
      ten_force = float(0.0)
      for j in range(actuator_force_in.shape[1]):
        if actuator_trntype[j] == TrnType.TENDON and actuator_trnid[j][0] == tenid:
          if opt_disableactuator != 0:
            if util_misc.actuator_disabled(opt_disableactuator, actuator_group[j]):
              continue
          f = actuator_force_in[worldid, j]
          if actuator_biastype[j] == BiasType.DCMOTOR:
            f -= util_misc.dcmotor_mech_force(
              act_in,
              act_dot_in,
              worldid,
              actuator_actadr[j],
              actuator_length_in[worldid, j],
              actuator_dynprm[worldid % actuator_dynprm.shape[0], j],
              actuator_gainprm[worldid % actuator_gainprm.shape[0], j],
              actuator_biasprm[worldid % actuator_biasprm.shape[0], j],
            )
          ten_force += f
      actfrcrange = tendon_actfrcrange[worldid % tendon_actfrcrange.shape[0], tenid]
      tol = 1.0e-5
      if ten_force <= actfrcrange[0] + tol * wp.abs(actfrcrange[0]) or ten_force >= actfrcrange[1] - tol * wp.abs(
        actfrcrange[1]
      ):
        return True
  return False


@wp.func
def _dcmotor_saturation(
  # Model:
  opt_timestep: wp.array[float],
  opt_disableflags: int,
  opt_disableactuator: int,
  tendon_actfrclimited: wp.array[bool],
  tendon_actfrcrange: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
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
  actuator_group: wp.array[int],
  actuator_forcelimited: wp.array[bool],
  actuator_forcerange: wp.array2d[wp.vec2],
  actuator_ctrllimited: wp.array[bool],
  actuator_ctrlrange: wp.array2d[wp.vec2],
  # Data in:
  act_in: wp.array2d[float],
  ctrl_in: wp.array2d[float],
  act_dot_in: wp.array2d[float],
  actuator_length_in: wp.array2d[float],
  actuator_velocity_in: wp.array2d[float],
  actuator_force_in: wp.array2d[float],
  # In:
  worldid: int,
  actid: int,
  gaintype: int,
  R: float,
  tau_gc: float,
) -> Tuple[int, float]:
  """DC motor saturation flags (1 force, 2 Vmax, 4 dimax) and magnetic-saturation slope."""
  h = opt_timestep[worldid % opt_timestep.shape[0]]
  dynprm = actuator_dynprm[worldid % actuator_dynprm.shape[0], actid]
  gainprm = actuator_gainprm[worldid % actuator_gainprm.shape[0], actid]
  K = gainprm[1]
  te = dynprm[0]
  actadr = actuator_actadr[actid]
  velocity = actuator_velocity_in[worldid, actid]
  slots = util_misc.dcmotor_slots(dynprm, gainprm)
  flags = int(0)

  # effective first control: clamped, then slew-limited (matching forward)
  uadr = actuator_ctrladr[actid]
  ctrlnum = actuator_ctrlnum[actid]
  spec = actuator_ctrlspec[actid]
  u_first = float(0.0)
  if ctrlnum > 0:
    u_first = util_misc.clamp_ctrl(
      actuator_ctrllimited,
      actuator_ctrlrange,
      ctrl_in,
      worldid,
      uadr,
      opt_disableflags & DisableBit.CLAMPCTRL,
    )
    if actadr >= 0 and slots[0] >= 0:
      u_prev = act_in[worldid, actadr + slots[0]]
      slew = dynprm[7] * h
      u_first = wp.clamp(u_first, u_prev - slew, u_prev + slew)

  # terminal voltage, with controller Vmax saturation
  V = float(0.0)
  if ctrlnum > 0:
    if (spec & (CtrlInput.POS | CtrlInput.VEL | CtrlInput.FF)) != 0:
      x_I = float(0.0)
      if actadr >= 0 and slots[1] >= 0:
        x_I = act_in[worldid, actadr + slots[1]]
      u4 = util_misc.unpack_servo_inputs(
        actuator_ctrllimited,
        actuator_ctrlrange,
        ctrl_in,
        worldid,
        uadr,
        spec,
        u_first,
        opt_disableflags & DisableBit.CLAMPCTRL,
      )
      length = actuator_length_in[worldid, actid]
      torque = gainprm[4] * (u4[0] - length) + gainprm[6] * (u4[1] - velocity) + gainprm[5] * x_I + u4[2]
      if tau_gc != 0.0:
        torque += tau_gc
      V = gainprm[0] / K * torque + K * velocity
      Vmax = gainprm[7]
      if Vmax > 0.0 and wp.abs(V) >= Vmax:
        flags = flags | 2
        V = wp.clamp(V, -Vmax, Vmax)
      V += u4[3]
    else:
      if tau_gc != 0.0:
        V = gainprm[0] / K * tau_gc
      V += u_first

  # pre-mechanical electrical force, current-rate saturation
  f_elec = float(0.0)
  if te > 0.0:
    act_last = actadr + actuator_actnum[actid] - 1
    current = act_in[worldid, act_last]
    current_dot = act_dot_in[worldid, act_last]
    if actuator_actearly[actid]:
      current += current_dot * te * (1.0 - wp.exp(-h / te))
      if actuator_actlimited[actid]:
        actrange = actuator_actrange[worldid % actuator_actrange.shape[0], actid]
        current = wp.clamp(current, actrange[0], actrange[1])
    f_elec = K * current
    dimax = dynprm[1]
    if dimax > 0.0 and wp.abs(current_dot) >= dimax:
      flags = flags | 4
  else:
    f_elec = K / R * (V - K * velocity)

  # apply magnetic saturation before checking force limits
  sech2 = float(1.0)
  if gaintype == GainType.DCMOTOR and gainprm[8] > 0.0:
    tau_sat = gainprm[8]
    t = wp.tanh(f_elec / tau_sat)
    f_elec = tau_sat * t
    sech2 = 1.0 - t * t

  if actuator_forcelimited[actid]:
    forcerange = actuator_forcerange[worldid % actuator_forcerange.shape[0], actid]
    if f_elec <= forcerange[0] or f_elec >= forcerange[1]:
      flags = flags | 1

  if (flags & 1) == 0 and _tendon_actfrc_clamped(
    opt_disableactuator,
    tendon_actfrclimited,
    tendon_actfrcrange,
    actuator_trntype,
    actuator_biastype,
    actuator_actadr,
    actuator_trnid,
    actuator_dynprm,
    actuator_gainprm,
    actuator_biasprm,
    actuator_group,
    act_in,
    act_dot_in,
    actuator_length_in,
    actuator_force_in,
    worldid,
    actid,
  ):
    flags = flags | 1

  return flags, sech2


@wp.func
def _scatter_flex_block_gen(
  # Model:
  body_rootid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  dof_parentid: wp.array[int],
  efm_K_rownnz: wp.array[int],
  efm_K_rowadr: wp.array[int],
  efm_K_colind: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  bi: int,
  bj: int,
  pt_i: wp.vec3,
  pt_j: wp.vec3,
  world_blk: wp.mat33,
  # Data out:
  efm_K_val_out: wp.array2d[float],
):
  dofnum_i = body_dofnum[bi]
  dofnum_j = body_dofnum[bj]
  if dofnum_i == 0 or dofnum_j == 0:
    return
  offset_i = pt_i - subtree_com_in[worldid, body_rootid[bi]]
  offset_j = pt_j - subtree_com_in[worldid, body_rootid[bj]]
  dj_start = body_dofadr[bj] + dofnum_j - 1
  di = body_dofadr[bi] + dofnum_i - 1
  while di >= 0:
    rownnz = efm_K_rownnz[di]
    if rownnz > 0:
      rowadr = efm_K_rowadr[di]
      cdof_i = cdof_in[worldid, di]
      ji = wp.spatial_bottom(cdof_i) + wp.cross(wp.spatial_top(cdof_i), offset_i)
      gt = wp.transpose(world_blk) * ji
      hi = rowadr + rownnz
      dj = dj_start
      while dj >= 0 and hi > rowadr:
        lo = rowadr
        end = hi
        while lo < end:
          mid = (lo + end) // 2
          if efm_K_colind[mid] < dj:
            lo = mid + 1
          else:
            end = mid
        if lo < hi and efm_K_colind[lo] == dj:
          cdof_j = cdof_in[worldid, dj]
          jj = wp.spatial_bottom(cdof_j) + wp.cross(wp.spatial_top(cdof_j), offset_j)
          wp.atomic_add(efm_K_val_out, worldid, lo, wp.dot(gt, jj))
        hi = lo
        dj = dof_parentid[dj]
    di = dof_parentid[di]


@wp.func
def _is_single_chain(
  # Model:
  dof_parentid: wp.array[int],
  # In:
  colind: wp.array[int],
  rowadr: int,
  rownnz: int,
) -> bool:
  """Returns True if sorted DOF indices colind[rowadr:rowadr+rownnz] lie on one ancestor chain."""
  if rownnz <= 1:
    return True
  dof = colind[rowadr + rownnz - 1]
  for i in range(rownnz - 2, -1, -1):
    ck = colind[rowadr + i]
    while dof > ck:
      dof = dof_parentid[dof]
    if dof < ck:
      return False
  return True


@wp.func
def _is_single_chain_nz(
  # Model:
  dof_parentid: wp.array[int],
  # In:
  colind: wp.array[int],
  vals: wp.array[float],
  rowadr: int,
  rownnz: int,
) -> bool:
  """Returns True if sorted DOF indices with nonzero vals lie on one ancestor chain."""
  dof = int(-1)
  for i in range(rownnz - 1, -1, -1):
    if vals[rowadr + i] == 0.0:
      continue
    ck = colind[rowadr + i]
    if dof < 0:
      dof = ck
    else:
      while dof > ck:
        dof = dof_parentid[dof]
      if dof < ck:
        return False
  return True


@wp.func
def _rne_dof_terms(
  # In:
  inert: vec10,
  bc_a: wp.mat33,
  bc_q: wp.vec3,
  s: wp.spatial_vector,
  spdot: wp.spatial_vector,
) -> tuple[wp.spatial_vector, wp.spatial_vector, wp.vec3]:
  """Returns per-DOF IDSVA factors (I^C s, I^C spdot + 2 B^C s, (2 B^C)^T s)."""
  s_ang = wp.spatial_top(s)
  s_lin = wp.spatial_bottom(s)
  t1 = math.inert_vec(inert, s)
  t2 = math.inert_vec(inert, spdot) + wp.spatial_vector(bc_a @ s_ang, wp.cross(s_ang, bc_q))
  t3 = wp.transpose(bc_a) @ s_ang + wp.cross(bc_q, s_lin)
  return t1, t2, t3


@cache_kernel
def _qderiv_actuator_passive_vel(disable_actuator: bool = False, flg_efficiency: bool = False):
  @wp.kernel(module="unique", module_options={"enable_backward": False})
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_gravity: wp.array[wp.vec3],
    opt_disableflags: int,
    opt_disableactuator: int,
    jnt_dofadr: wp.array[int],
    jnt_actfrclimited: wp.array[bool],
    jnt_actfrcrange: wp.array2d[wp.vec2],
    tendon_actfrclimited: wp.array[bool],
    tendon_actfrcrange: wp.array2d[wp.vec2],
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
    actuator_efficiency: wp.array2d[wp.vec2],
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
    act_dot_in: wp.array2d[float],
    actuator_length_in: wp.array2d[float],
    actuator_velocity_in: wp.array2d[float],
    qfrc_gravcomp_in: wp.array2d[float],
    actuator_force_in: wp.array2d[float],
    qfrc_actuator_in: wp.array2d[float],
    # Out:
    vel_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()

    if wp.static(disable_actuator):
      if util_misc.actuator_disabled(opt_disableactuator, actuator_group[actid]):
        vel_out[worldid, actid] = 0.0
        return

    actuator_gainprm_id = worldid % actuator_gainprm.shape[0]
    actuator_biasprm_id = worldid % actuator_biasprm.shape[0]
    actuator_dynprm_id = worldid % actuator_dynprm.shape[0]
    opt_timestep_id = worldid % opt_timestep.shape[0]

    bias = float(0.0)
    gaintype = actuator_gaintype[actid]
    biastype = actuator_biastype[actid]
    R_dcmotor = float(0.0)
    sat_dcmotor = int(0)
    sech2_dcmotor = float(1.0)
    if gaintype == GainType.DCMOTOR or biastype == BiasType.DCMOTOR:
      dynprm_dc = actuator_dynprm[actuator_dynprm_id, actid]
      gainprm_dc = actuator_gainprm[actuator_gainprm_id, actid]
      R_dcmotor = util_misc.dcmotor_resistance(act_in, worldid, actuator_actadr[actid], dynprm_dc, gainprm_dc)
      tau_gc_dc = float(0.0)
      if gaintype == GainType.DCMOTOR and (opt_disableflags & DisableBit.GRAVITY) == 0:
        tau_gc_dc = util_misc.actuator_gravcomp_force(
          opt_gravity,
          jnt_dofadr,
          actuator_trnid,
          actuator_gravcomp,
          actuator_gear,
          flg_gravcomp,
          qfrc_gravcomp_in,
          worldid,
          actid,
        )
      sat_dcmotor, sech2_dcmotor = _dcmotor_saturation(
        opt_timestep,
        opt_disableflags,
        opt_disableactuator,
        tendon_actfrclimited,
        tendon_actfrcrange,
        actuator_trntype,
        actuator_biastype,
        actuator_ctrladr,
        actuator_ctrlnum,
        actuator_ctrlspec,
        actuator_actadr,
        actuator_actnum,
        actuator_trnid,
        actuator_dynprm,
        actuator_gainprm,
        actuator_biasprm,
        actuator_actlimited,
        actuator_actrange,
        actuator_actearly,
        actuator_group,
        actuator_forcelimited,
        actuator_forcerange,
        actuator_ctrllimited,
        actuator_ctrlrange,
        act_in,
        ctrl_in,
        act_dot_in,
        actuator_length_in,
        actuator_velocity_in,
        actuator_force_in,
        worldid,
        actid,
        gaintype,
        R_dcmotor,
        tau_gc_dc,
      )

    if gaintype == GainType.AFFINE:
      gain = actuator_gainprm[actuator_gainprm_id, actid][2]
    elif gaintype == GainType.MUSCLE:
      gain = util_misc.muscle_gain_vel_deriv(
        actuator_length_in[worldid, actid],
        actuator_velocity_in[worldid, actid],
        actuator_lengthrange[worldid % actuator_lengthrange.shape[0], actid],
        actuator_acc0[worldid % actuator_acc0.shape[0], actid],
        actuator_gainprm[actuator_gainprm_id, actid],
      )
    elif gaintype == GainType.DCMOTOR:
      gain = 0.0
      dynprm = actuator_dynprm[actuator_dynprm_id, actid]
      gainprm = actuator_gainprm[actuator_gainprm_id, actid]
      te = dynprm[0]
      K = gainprm[1]

      # electrical terms vanish when electrical force is clamped by forcerange or tendon actfrcrange
      if (sat_dcmotor & 1) == 0:
        # controller velocity derivative dV/dω using nameplate resistance, zero under Vmax
        dVdw = 0.0
        if (actuator_ctrlspec[actid] & (CtrlInput.POS | CtrlInput.VEL | CtrlInput.FF)) != 0 and (sat_dcmotor & 2) == 0:
          R0 = wp.max(MJ_MINVAL, gainprm[0])
          dVdw = -gainprm[6] * R0 / K + K

        if te > 0.0:
          # stateful current with actearly: d(K*next_act)/dω, zero under dimax
          # includes both back-EMF (-K) and controller (dVdw) through act_dot
          if actuator_actearly[actid] and (sat_dcmotor & 4) == 0:
            s = 1.0 - wp.exp(-opt_timestep[opt_timestep_id] / te)
            bias += (K * (dVdw - K) * s / R_dcmotor) * sech2_dcmotor
        elif dVdw != 0.0:
          # stateless: controller terms only (back-EMF handled in bias block)
          bias += (K * dVdw / R_dcmotor) * sech2_dcmotor

      # LuGre: force includes -sigma1*z_dot, z_dot = a*z + v
      # d(sigma1*z_dot)/dv = sigma1*(da/dv*z + 1), ignoring higher-order da/dv*z
      sigma1 = dynprm[6]
      if sigma1 > 0.0:
        bias -= sigma1
    else:
      gain = 0.0

    if biastype == BiasType.AFFINE:
      bias += actuator_biasprm[actuator_biasprm_id, actid][2]
    elif biastype == BiasType.DCMOTOR:
      if actuator_dynprm[actuator_dynprm_id, actid][0] <= 0.0 and (sat_dcmotor & 1) == 0:
        K = actuator_gainprm[actuator_gainprm_id, actid][1]
        bias -= (K * K / R_dcmotor) * sech2_dcmotor

    if bias == 0.0 and gain == 0.0:
      vel_out[worldid, actid] = 0.0
      return

    # skip if force is clamped by forcerange (DC motor: electrical force, handled above)
    if actuator_forcelimited[actid] and gaintype != GainType.DCMOTOR and biastype != BiasType.DCMOTOR:
      force = actuator_force_in[worldid, actid]
      forcerange = actuator_forcerange[worldid % actuator_forcerange.shape[0], actid]
      if force <= forcerange[0] or force >= forcerange[1]:
        vel_out[worldid, actid] = 0.0
        return

    # skip if tendon total actuator force is clamped by actfrcrange
    if (
      gaintype != GainType.DCMOTOR
      and biastype != BiasType.DCMOTOR
      and _tendon_actfrc_clamped(
        opt_disableactuator,
        tendon_actfrclimited,
        tendon_actfrcrange,
        actuator_trntype,
        actuator_biastype,
        actuator_actadr,
        actuator_trnid,
        actuator_dynprm,
        actuator_gainprm,
        actuator_biasprm,
        actuator_group,
        act_in,
        act_dot_in,
        actuator_length_in,
        actuator_force_in,
        worldid,
        actid,
      )
    ):
      vel_out[worldid, actid] = 0.0
      return

    # skip if joint total actuator force is clamped by actfrcrange
    # (keeping tendon/site actuator contributions on this dof is an approximation)
    if _jnt_actfrc_clamped(
      jnt_dofadr,
      jnt_actfrclimited,
      jnt_actfrcrange,
      actuator_trntype,
      actuator_trnid,
      qfrc_actuator_in,
      worldid,
      actid,
    ):
      vel_out[worldid, actid] = 0.0
      return

    vel = float(bias)
    if actuator_dyntype[actid] != DynType.NONE:
      if gain != 0.0:
        act_adr = actuator_actadr[actid] + actuator_actnum[actid] - 1

        # use next activation if actearly is set (matching forward pass)
        if actuator_actearly[actid]:
          act = next_act(
            opt_timestep[opt_timestep_id],
            actuator_dyntype[actid],
            actuator_dynprm[actuator_dynprm_id, actid],
            actuator_actrange[worldid % actuator_actrange.shape[0], actid],
            act_in[worldid, act_adr],
            act_dot_in[worldid, act_adr],
            1.0,
            actuator_actlimited[actid],
          )
        else:
          act = act_in[worldid, act_adr]

        vel += gain * act
    else:
      if gain != 0.0 and actuator_ctrlnum[actid] > 0:
        u_val = util_misc.clamp_ctrl(
          actuator_ctrllimited,
          actuator_ctrlrange,
          ctrl_in,
          worldid,
          actuator_ctrladr[actid],
          opt_disableflags & DisableBit.CLAMPCTRL,
        )
        vel += gain * u_val

    if wp.static(flg_efficiency):
      if vel != 0.0:
        eta = actuator_efficiency[worldid % actuator_efficiency.shape[0], actid]
        if eta[0] < 1.0 or eta[1] < 1.0:
          vel *= 1.0 - support.actuator_efficiency_mu(eta)[1]

    vel_out[worldid, actid] = vel

  return kernel


@wp.func
def _nonzero_mask(x: float) -> float:
  """Returns 1.0 for non-zero input, 0.0 otherwise."""
  if x != 0.0:
    return 1.0
  return 0.0


@cache_kernel
def _qderiv_actuator_passive_actuation_sparse(nM: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nM

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    dof_parentid: wp.array[int],
    actuator_trntype: wp.array[int],
    M_elemid: wp.array2d[int],
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    # In:
    vel_in: wp.array2d[float],
    # Out:
    qDeriv_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()

    vel = vel_in[worldid, actid]
    if vel == 0.0:
      return

    rownnz = moment_rownnz_in[worldid, actid]
    rowadr = moment_rowadr_in[worldid, actid]

    trntype = actuator_trntype[actid]
    if trntype == TrnType.BODY:
      if not _is_single_chain_nz(dof_parentid, moment_colind_in[worldid], actuator_moment_in[worldid], rowadr, rownnz):
        return
    elif trntype != TrnType.JOINT and trntype != TrnType.JOINTINPARENT:
      if not _is_single_chain(dof_parentid, moment_colind_in[worldid], rowadr, rownnz):
        return

    for i in range(rownnz):
      rowadri = rowadr + i
      moment_i = actuator_moment_in[worldid, rowadri]
      if moment_i == 0.0:
        continue
      dofi = moment_colind_in[worldid, rowadri]

      for j in range(i + 1):
        rowadrj = rowadr + j
        moment_j = actuator_moment_in[worldid, rowadrj]
        if moment_j == 0.0:
          continue
        dofj = moment_colind_in[worldid, rowadrj]

        elemid = M_elemid[dofi, dofj]
        if elemid >= 0:
          contrib = moment_i * moment_j * vel
          wp.atomic_add(qDeriv_out[worldid], elemid, contrib)

  return kernel


@cache_kernel
def _qderiv_actuator_passive(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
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
    M_colind: wp.array[int],
    M_hinit_i: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    qDeriv_in: wp.array2d[float],
    # Out:
    qDeriv_out: wp.array2d[float],
  ):
    worldid, madr = wp.tid()

    dofiid = M_hinit_i[madr]
    if wp.static(enable_sleep):
      treeid = dof_treeid[dofiid]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return

    qderiv = qDeriv_in[worldid, madr]

    if not (opt_disableflags & DisableBit.DAMPER) and dofiid == M_colind[madr]:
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
        dofiid,
      )
      v = qvel_in[worldid, dofiid]
      qderiv -= util_misc._poly_force_deriv(damping, dpoly, v, 1)

    qderiv *= opt_timestep[worldid % opt_timestep.shape[0]]

    qDeriv_out[worldid, madr] = M_in[worldid, madr] - qderiv

  return kernel


@cache_kernel
def _qderiv_tendon_damping(nM: int, enable_sleep: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nM

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    dof_parentid: wp.array[int],
    dof_treeid: wp.array[int],
    tendon_type: wp.array[int],
    tendon_actuatorid: wp.array[int],
    tendon_plasticadr: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    tendon_lengthspring: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_gear: wp.array2d[wp.spatial_vector],
    M_elemid: wp.array2d[int],
    # Data in:
    plastic_in: wp.array2d[float],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    ten_velocity_in: wp.array2d[float],
    # Out:
    qDeriv_out: wp.array2d[float],
  ):
    worldid, tenid = wp.tid()

    dsbl_spring = bool(opt_disableflags & DisableBit.SPRING)
    rownnz = ten_J_rownnz[tenid]
    rowadr = ten_J_rowadr[tenid]
    if not _is_single_chain(dof_parentid, ten_J_colind, rowadr, rownnz):
      return

    damping, dpoly = util_misc.tendon_damping_total(
      tendon_actuatorid,
      tendon_damping,
      tendon_dampingpoly,
      actuator_trntype,
      actuator_trnid,
      actuator_damping,
      actuator_dampingpoly,
      actuator_gear,
      worldid,
      tenid,
    )
    if damping == 0.0 and dpoly[0] == 0.0 and dpoly[1] == 0.0:
      return

    v = ten_velocity_in[worldid, tenid]

    # spring range, needed only to detect a cable
    ttype = tendon_type[tenid]
    lower = float(0.0)
    upper = float(0.0)
    if ttype == TendonType.SPATIAL:
      padr = tendon_plasticadr[tenid]
      if padr >= 0:
        lower = plastic_in[worldid, padr + 0]
        upper = plastic_in[worldid, padr + 1]
      else:
        lengthspring = tendon_lengthspring[worldid % tendon_lengthspring.shape[0], tenid]
        lower = lengthspring[0]
        upper = lengthspring[1]

    dfdv = float(0.0)
    if lower == 0.0 and upper > 0.0:
      # cable: derivative of the pull-only tension
      stiffness = tendon_stiffness[worldid % tendon_stiffness.shape[0], tenid]
      spoly = tendon_stiffnesspoly[worldid % tendon_stiffnesspoly.shape[0], tenid]
      _is_cable, _, _, _, _, dTdv = util_misc.tendon_cable(
        ttype,
        lower,
        upper,
        ten_length_in[worldid, tenid],
        v,
        stiffness,
        spoly,
        damping,
        dpoly,
        dsbl_spring,
        False,
      )
      dfdv = dTdv
    else:
      dfdv = util_misc._poly_force_deriv(damping, dpoly, v, 1)

    scale = opt_timestep[worldid % opt_timestep.shape[0]] * dfdv
    if scale == 0.0:
      return

    # scatter h * b * J' * J into lower-triangular M-structure qDeriv
    for i in range(rownnz):
      sparseid_i = rowadr + i
      Ji = ten_J_in[worldid, sparseid_i]
      if Ji == 0.0:
        continue
      dofi = ten_J_colind[sparseid_i]
      if wp.static(enable_sleep):
        treeid = dof_treeid[dofi]
        if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
          continue
      scale_Ji = scale * Ji

      for j in range(i + 1):
        sparseid_j = rowadr + j
        Jj = ten_J_in[worldid, sparseid_j]
        if Jj == 0.0:
          continue
        dofj = ten_J_colind[sparseid_j]
        elemid = M_elemid[dofi, dofj]
        if elemid >= 0:
          wp.atomic_add(qDeriv_out[worldid], elemid, scale_Ji * Jj)

  return kernel


@cache_kernel
def _deriv_rne_coriolis(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    body_jntnum: wp.array[int],
    body_treeid: wp.array[int],
    body_subtreenum: wp.array[int],
    # Data in:
    cinert_in: wp.array2d[vec10],
    tree_awake_in: wp.array2d[int],
    cvel_in: wp.array2d[wp.spatial_vector],
    # Out:
    BC_A_out: wp.array2d[wp.mat33],
    BC_q_out: wp.array2d[wp.vec3],
  ):
    """Computes composite spatial Coriolis factor 2*B^C = [[A, 0], [-q_x, 0]] per jointed body."""
    worldid, bodyid = wp.tid()
    if body_jntnum[bodyid] == 0:
      return
    if wp.static(enable_sleep):
      treeid = body_treeid[bodyid]
      if treeid < 0 or tree_awake_in[worldid, treeid] == 0:
        return

    bc_a = wp.mat33(0.0)
    bc_p = wp.vec3(0.0)
    # Every descendant of a dynamic body is dynamic and lies in the same tree.
    for j in range(bodyid, bodyid + body_subtreenum[bodyid]):
      ci = cinert_in[worldid, j]
      v = cvel_in[worldid, j]
      w = wp.spatial_top(v)
      u = wp.spatial_bottom(v)
      # fmt: off
      J = wp.mat33(
        ci[0], ci[3], ci[4],
        ci[3], ci[1], ci[5],
        ci[4], ci[5], ci[2],
      )
      # fmt: on
      h = wp.vec3(ci[6], ci[7], ci[8])
      W = wp.skew(w) @ J
      uh0 = u[0] * h[0]
      uh1 = u[1] * h[1]
      uh2 = u[2] * h[2]
      # fmt: off
      U = wp.mat33(
        uh1 + uh2, -u[0] * h[1], -u[0] * h[2],
        -u[1] * h[0], uh0 + uh2, -u[1] * h[2],
        -u[2] * h[0], -u[2] * h[1], uh0 + uh1,
      )
      # fmt: on
      bc_a += W + wp.transpose(W) - wp.skew(J @ w) + 2.0 * U
      bc_p += ci[9] * u + wp.cross(w, h)

    BC_A_out[worldid, bodyid] = bc_a
    BC_q_out[worldid, bodyid] = 2.0 * bc_p

  return kernel


@cache_kernel
def _deriv_rne_dof(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    dof_treeid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    cdof_in: wp.array2d[wp.spatial_vector],
    crb_in: wp.array2d[vec10],
    tree_awake_in: wp.array2d[int],
    cdof_dot_in: wp.array2d[wp.spatial_vector],
    # In:
    BC_A_in: wp.array2d[wp.mat33],
    BC_q_in: wp.array2d[wp.vec3],
    # Out:
    spdot_out: wp.array2d[wp.spatial_vector],
    t1_out: wp.array2d[wp.spatial_vector],
    t2_out: wp.array2d[wp.spatial_vector],
    t3_out: wp.array2d[wp.vec3],
  ):
    """Computes per-DOF spdot = psidot + sdot and cached composite-body products."""
    worldid, jntid = wp.tid()
    dofadr = jnt_dofadr[jntid]
    if wp.static(enable_sleep):
      treeid = dof_treeid[dofadr]
      if treeid < 0 or tree_awake_in[worldid, treeid] == 0:
        return

    bodyid = jnt_bodyid[jntid]
    inert = crb_in[worldid, bodyid]
    bc_a = BC_A_in[worldid, bodyid]
    bc_q = BC_q_in[worldid, bodyid]
    jnttype = jnt_type[jntid]

    if jnttype == int(JointType.FREE.value) or jnttype == int(JointType.BALL.value):
      base = dofadr
      if jnttype == int(JointType.FREE.value):
        zero6 = wp.spatial_vector()
        zero3 = wp.vec3()
        # Free-joint translation DOFs have fixed world-frame axes and no ancestor joints.
        for k in range(3):
          j = dofadr + k
          spdot_out[worldid, j] = zero6
          t1_out[worldid, j] = zero6
          t2_out[worldid, j] = zero6
          t3_out[worldid, j] = zero3
        base = dofadr + 3

      s0 = cdof_in[worldid, base + 0]
      s1 = cdof_in[worldid, base + 1]
      s2 = cdof_in[worldid, base + 2]
      v_j = s0 * qvel_in[worldid, base + 0] + s1 * qvel_in[worldid, base + 1] + s2 * qvel_in[worldid, base + 2]

      sp0 = 2.0 * cdof_dot_in[worldid, base + 0] + math.motion_cross(v_j, s0)
      t1, t2, t3 = _rne_dof_terms(inert, bc_a, bc_q, s0, sp0)
      spdot_out[worldid, base + 0] = sp0
      t1_out[worldid, base + 0] = t1
      t2_out[worldid, base + 0] = t2
      t3_out[worldid, base + 0] = t3

      sp1 = 2.0 * cdof_dot_in[worldid, base + 1] + math.motion_cross(v_j, s1)
      t1, t2, t3 = _rne_dof_terms(inert, bc_a, bc_q, s1, sp1)
      spdot_out[worldid, base + 1] = sp1
      t1_out[worldid, base + 1] = t1
      t2_out[worldid, base + 1] = t2
      t3_out[worldid, base + 1] = t3

      sp2 = 2.0 * cdof_dot_in[worldid, base + 2] + math.motion_cross(v_j, s2)
      t1, t2, t3 = _rne_dof_terms(inert, bc_a, bc_q, s2, sp2)
      spdot_out[worldid, base + 2] = sp2
      t1_out[worldid, base + 2] = t1
      t2_out[worldid, base + 2] = t2
      t3_out[worldid, base + 2] = t3
    else:
      s = cdof_in[worldid, dofadr]
      sp = 2.0 * cdof_dot_in[worldid, dofadr]
      t1, t2, t3 = _rne_dof_terms(inert, bc_a, bc_q, s, sp)
      spdot_out[worldid, dofadr] = sp
      t1_out[worldid, dofadr] = t1
      t2_out[worldid, dofadr] = t2
      t3_out[worldid, dofadr] = t3

  return kernel


@cache_kernel
def _deriv_rne_project(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    dof_treeid: wp.array[int],
    qD_fullm_i: wp.array[int],
    qD_fullm_j: wp.array[int],
    # Data in:
    cdof_in: wp.array2d[wp.spatial_vector],
    tree_awake_in: wp.array2d[int],
    # In:
    spdot_in: wp.array2d[wp.spatial_vector],
    t1_in: wp.array2d[wp.spatial_vector],
    t2_in: wp.array2d[wp.spatial_vector],
    t3_in: wp.array2d[wp.vec3],
    # Out:
    qDeriv_out: wp.array2d[float],
  ):
    """Projects IDSVA per-DOF factors into sparse D-structure qDeriv."""
    worldid, elemid = wp.tid()
    i = qD_fullm_i[elemid]
    if wp.static(enable_sleep):
      treeid = dof_treeid[i]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return
    j = qD_fullm_j[elemid]
    term = float(0.0)
    if j < i:
      term = wp.dot(wp.spatial_top(cdof_in[worldid, j]), t3_in[worldid, i]) + wp.dot(t1_in[worldid, i], spdot_in[worldid, j])
    else:
      term = wp.dot(cdof_in[worldid, i], t2_in[worldid, j])
    dt = opt_timestep[worldid % opt_timestep.shape[0]]
    # qD_fullm entries are unique CSR indices of D, so each thread owns its output slot.
    qDeriv_out[worldid, elemid] += dt * term

  return kernel


def deriv_rne_vel(m: Model, d: Data, out: wp.array2d[float]):
  """Compute RNE velocity derivatives and add to the output.

  Implements IDSVA (Singh, Russell, & Wensing, 2022) for the analytical derivative
  of inverse-dynamics Coriolis/centrifugal forces with respect to joint velocities,
  scaled by timestep.

  Args:
    m: The model (device).
    d: The data (device). Requires up-to-date ``cinert``, ``crb``, ``cdof``, ``cvel``,
      and ``cdof_dot``.
    out: D-structure output array (nworld, nD) to accumulate RNE terms into.
  """
  if m.nv == 0:
    return
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  BC_A = wp.empty((d.nworld, m.nbody), dtype=wp.mat33)
  BC_q = wp.empty((d.nworld, m.nbody), dtype=wp.vec3)
  spdot = wp.empty((d.nworld, m.nv), dtype=wp.spatial_vector)
  t1 = wp.empty((d.nworld, m.nv), dtype=wp.spatial_vector)
  t2 = wp.empty((d.nworld, m.nv), dtype=wp.spatial_vector)
  t3 = wp.empty((d.nworld, m.nv), dtype=wp.vec3)

  wp.launch(
    _deriv_rne_coriolis(enable_sleep),
    dim=(d.nworld, m.nbody),
    inputs=[m.body_jntnum, m.body_treeid, m.body_subtreenum, d.cinert, d.tree_awake, d.cvel],
    outputs=[BC_A, BC_q],
  )
  wp.launch(
    _deriv_rne_dof(enable_sleep),
    dim=(d.nworld, m.njnt),
    inputs=[m.jnt_type, m.jnt_dofadr, m.jnt_bodyid, m.dof_treeid, d.qvel, d.cdof, d.crb, d.tree_awake, d.cdof_dot, BC_A, BC_q],
    outputs=[spdot, t1, t2, t3],
  )
  wp.launch(
    _deriv_rne_project(enable_sleep),
    dim=(d.nworld, m.qD_fullm_i.size),
    inputs=[m.opt.timestep, m.dof_treeid, m.qD_fullm_i, m.qD_fullm_j, d.cdof, d.tree_awake, spdot, t1, t2, t3],
    outputs=[out],
  )


@wp.func
def _drag_dissipative(deriv: wp.mat33) -> wp.mat33:
  """Projects a drag derivative to symmetric negative semidefinite.

  The symmetric part of the ellipsoid drag derivative is indefinite for slender
  shapes; the discrete metric keeps its dissipative part.
  """
  sym = 0.5 * (deriv + wp.transpose(deriv))

  # fast path: LDL^T on (-sym - tol*I); strict positivity means sym is already NSD
  a = -sym
  trace = wp.trace(a)
  if trace > 0.0:
    # safety margin for float32 rounding and Jacobi tolerance
    tol = trace * 1.0e-4

    # Sylvester criterion via 3x3 LDL^T Schur pivots b00, p1, p2 on (-sym - tol*I)
    b00 = a[0, 0] - tol
    if b00 > 0.0:
      inv_b00 = 1.0 / b00
      l10 = a[0, 1] * inv_b00
      p1 = (a[1, 1] - tol) - l10 * a[0, 1]
      if p1 > 0.0:
        l20 = a[0, 2] * inv_b00
        s21 = a[1, 2] - l20 * a[0, 1]
        p2 = (a[2, 2] - tol) - l20 * a[0, 2] - (s21 / p1) * s21
        if p2 > 0.0:
          return sym

  eigvec, eigval = wp.eig3(sym)
  if eigval[0] <= 0.0 and eigval[1] <= 0.0 and eigval[2] <= 0.0:
    return sym
  clamped = wp.vec3(wp.min(eigval[0], 0.0), wp.min(eigval[1], 0.0), wp.min(eigval[2], 0.0))
  return eigvec @ wp.diag(clamped) @ wp.transpose(eigvec)


@wp.func
def _geom_ellipsoid_fluid_B(
  # In:
  semiaxes: wp.vec3,
  blunt_drag_coef: float,
  slender_drag_coef: float,
  ang_drag_coef: float,
  kutta_lift_coef: float,
  magnus_lift_coef: float,
  virtual_mass: wp.vec3,
  virtual_inertia: wp.vec3,
  ang_vel: wp.vec3,
  lin_vel: wp.vec3,
  density: float,
  viscosity: float,
  flg_dragonly: bool,
) -> tuple[wp.mat33, wp.mat33, wp.mat33, wp.mat33]:
  # B = [[B00, B01], [B10, B11]] where rows are [ang; lin], cols are [ang; lin]
  B00 = wp.mat33(0.0)  # torque wrt ang_vel
  B01 = wp.mat33(0.0)  # torque wrt lin_vel
  B10 = wp.mat33(0.0)  # force wrt ang_vel
  B11 = wp.mat33(0.0)  # force wrt lin_vel

  d_max = wp.max(wp.max(semiaxes[0], semiaxes[1]), semiaxes[2])
  d_min = wp.min(wp.min(semiaxes[0], semiaxes[1]), semiaxes[2])
  d_mid = semiaxes[0] + semiaxes[1] + semiaxes[2] - d_max - d_min
  inv_dmax = wp.where(d_max > MJ_MINVAL, 1.0 / d_max, 0.0)
  s0 = semiaxes[0] * inv_dmax
  s1 = semiaxes[1] * inv_dmax
  s2 = semiaxes[2] * inv_dmax

  norm = wp.length(lin_vel)
  inv_norm = wp.where(norm > MJ_MINVAL, 1.0 / norm, 0.0)
  v = lin_vel * inv_norm
  x = v[0]
  y = v[1]
  z = v[2]
  xx = x * x
  yy = y * y
  zz = z * z

  s12_sq = (s1 * s2) * (s1 * s2)
  s20_sq = (s2 * s0) * (s2 * s0)
  s01_sq = (s0 * s1) * (s0 * s1)

  proj_num = s12_sq * xx + s20_sq * yy + s01_sq * zz
  inv_proj_num = wp.where(proj_num > MJ_MINVAL, 1.0 / proj_num, 0.0)
  a = s12_sq * inv_proj_num
  b = s20_sq * inv_proj_num
  c = s01_sq * inv_proj_num
  aa = a * a
  bb = b * b
  cc = c * c

  proj_denom = aa * xx + bb * yy + cc * zz
  area_scale = d_max * d_max * wp.sqrt(proj_num)

  if not flg_dragonly:
    skew_lin_vel = wp.skew(lin_vel)
    skew_ang_vel = wp.skew(ang_vel)
    if density > 0.0:
      # --- added mass forces ---
      density_vm = density * virtual_mass
      density_vi = density * virtual_inertia
      virtual_lin_mom = wp.cw_mul(density_vm, lin_vel)
      virtual_ang_mom = wp.cw_mul(density_vi, ang_vel)
      skew_virtual_lin_mom = wp.skew(virtual_lin_mom)

      # torque += cross(virtual_ang_mom, ang_vel) -> B00
      B00 += wp.skew(virtual_ang_mom) - skew_ang_vel @ wp.diag(density_vi)

      # torque += cross(virtual_lin_mom, lin_vel) -> B01
      B01 += skew_virtual_lin_mom - skew_lin_vel @ wp.diag(density_vm)

      # force += cross(virtual_lin_mom, ang_vel) -> B10
      B10 += skew_virtual_lin_mom
      # Da = d/d(vlm via lin) = _skew_neg(ang), scaled by density*vm -> B11
      B11 += -skew_ang_vel @ wp.diag(density_vm)

    # --- Magnus force: force += magnus_coef * cross(ang_vel, lin_vel) ---
    volume = wp.static(4.0 / 3.0 * wp.pi) * semiaxes[0] * semiaxes[1] * semiaxes[2]
    magnus_coef = magnus_lift_coef * density * volume
    B10 -= skew_lin_vel * magnus_coef
    B11 += skew_ang_vel * magnus_coef

    # --- Kutta lift (3x3 -> B11) ---
    df_denom = wp.where(
      proj_denom > MJ_MINVAL,
      wp.pi * kutta_lift_coef * density * area_scale * norm / wp.sqrt(proj_denom),
      0.0,
    )

    dfx_coef = yy * (a - b) + zz * (a - c)
    dfy_coef = xx * (b - a) + zz * (b - c)
    dfz_coef = xx * (c - a) + yy * (c - b)
    proj_term = wp.where(proj_denom > MJ_MINVAL, 1.0 / proj_denom, 0.0)
    cos_term = 1.0

    D = wp.skew(wp.vec3(b - c, c - a, a - b)) * 2.0

    df_coef = wp.vec3(dfx_coef, dfy_coef, dfz_coef)
    inner_term = wp.vec3(
      aa * proj_term - a + cos_term,
      bb * proj_term - b + cos_term,
      cc * proj_term - c + cos_term,
    )

    D += wp.outer(df_coef, inner_term)

    V = wp.diag(v)
    D = V @ D @ V - wp.diag(df_coef)

    D *= df_denom
    B11 += D

  # --- viscous drag (3x3 -> B11) ---
  eq_sphere_D = wp.static(2.0 / 3.0) * (semiaxes[0] + semiaxes[1] + semiaxes[2])
  A_max = wp.pi * d_max * d_mid

  A_proj = wp.pi * area_scale * wp.sqrt(proj_denom)

  lin_coef = viscosity * wp.static(3.0 * wp.pi) * eq_sphere_D
  quad_coef = density * (A_proj * blunt_drag_coef + slender_drag_coef * (A_max - A_proj))
  Aproj_coef = density * norm * (blunt_drag_coef - slender_drag_coef)
  dA_coef = wp.where(proj_denom > MJ_MINVAL, wp.pi * area_scale / wp.sqrt(proj_denom), 0.0)

  dAproj_dv = wp.vec3(
    Aproj_coef * dA_coef * a * x * (b * yy * (a - b) + c * zz * (a - c)),
    Aproj_coef * dA_coef * b * y * (a * xx * (b - a) + c * zz * (b - c)),
    Aproj_coef * dA_coef * c * z * (a * xx * (c - a) + b * yy * (c - b)),
  )

  inner = xx + yy + zz
  D = (wp.outer(v, v) + wp.diag(wp.vec3(inner))) * (-quad_coef * norm)
  D -= wp.outer(v, dAproj_dv)
  D -= wp.diag(wp.vec3(lin_coef))

  B11 += D

  # --- viscous torque (3x3 -> B00) ---
  lin_visc_torq_coef = wp.pi * eq_sphere_D * eq_sphere_D * eq_sphere_D
  I_max = wp.static(8.0 / 15.0 * wp.pi) * d_mid * d_max * d_max * d_max * d_max
  II = wp.vec3(
    ellipsoid_max_moment(semiaxes, 0),
    ellipsoid_max_moment(semiaxes, 1),
    ellipsoid_max_moment(semiaxes, 2),
  )

  mom_coef = wp.vec3(
    ang_drag_coef * II[0] + slender_drag_coef * (I_max - II[0]),
    ang_drag_coef * II[1] + slender_drag_coef * (I_max - II[1]),
    ang_drag_coef * II[2] + slender_drag_coef * (I_max - II[2]),
  )

  mom_visc = wp.cw_mul(ang_vel, mom_coef)
  norm_mom = wp.length(mom_visc)
  density_scaled = math.safe_div(density, norm_mom)

  mom_sq = -density_scaled * wp.cw_mul(wp.cw_mul(ang_vel, mom_coef), mom_coef)

  torq_lin_coef = viscosity * lin_visc_torq_coef
  diag_val = wp.dot(ang_vel, mom_sq) - torq_lin_coef

  D = wp.outer(ang_vel, mom_sq) + wp.diag(wp.vec3(diag_val))
  B00 += D

  # discrete metric: drag-only B is block-diagonal, keep the dissipative part
  # of each block
  if flg_dragonly:
    return _drag_dissipative(B00), B01, B10, _drag_dissipative(B11)

  return B00, B01, B10, B11


@wp.func
def _deriv_ellipsoid_fluid(
  # Model:
  opt_integrator: int,
  geom_type: wp.array[int],
  geom_size: wp.array2d[wp.vec3],
  geom_fluid: wp.array3d[float],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  bodyid: int,
  rootid: int,
  geomadr: int,
  geomnum: int,
  cdof_i: wp.spatial_vector,
  cdof_j: wp.spatial_vector,
  wind: wp.vec3,
  density: float,
  viscosity: float,
) -> float:
  """Compute one body's ellipsoid fluid derivative contribution for a DOF pair.

  Returns the scalar J_i^T @ B @ J_j contribution accumulated across geoms.
  """
  flg_dragonly = opt_integrator == IntegratorType.DISCRETE
  is_symmetrize = flg_dragonly or opt_integrator == IntegratorType.IMPLICITFAST

  # Body kinematics
  xipos = xipos_in[worldid, bodyid]
  cvel = cvel_in[worldid, bodyid]
  ang_global = wp.spatial_top(cvel)
  lin_global = wp.spatial_bottom(cvel)
  subtree_root = subtree_com_in[worldid, rootid]
  lin_com = lin_global - wp.cross(xipos - subtree_root, ang_global)

  qderiv_contrib = float(0.0)

  cdof_ang_i = wp.vec3(cdof_i[0], cdof_i[1], cdof_i[2])
  cdof_lin_i = wp.vec3(cdof_i[3], cdof_i[4], cdof_i[5])
  cdof_ang_j = wp.vec3(cdof_j[0], cdof_j[1], cdof_j[2])
  cdof_lin_j = wp.vec3(cdof_j[3], cdof_j[4], cdof_j[5])

  geom_fluid_id = worldid % geom_fluid.shape[0]
  for g in range(geomnum):
    geomid = geomadr + g
    coef = geom_fluid[geom_fluid_id, geomid, 0]
    if coef <= 0.0:
      continue

    size = geom_size[worldid % geom_size.shape[0], geomid]
    semiaxes = geom_semiaxes(size, geom_type[geomid])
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

    # read fluid coefficients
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

    B00, B01, B10, B11 = _geom_ellipsoid_fluid_B(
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
      flg_dragonly=flg_dragonly,
    )

    # symmetrize for implicitfast or discrete
    if is_symmetrize:
      B00 = 0.5 * (B00 + wp.transpose(B00))
      B11 = 0.5 * (B11 + wp.transpose(B11))
      B01_sym = 0.5 * (B01 + wp.transpose(B10))
      B01 = B01_sym
      B10 = wp.transpose(B01_sym)

    # --- Jacobian transformation: J_i^T @ B @ J_j ---
    offset = geom_pos - subtree_root

    jac_p_i = cdof_lin_i + wp.cross(cdof_ang_i, offset)
    la_i = geom_rotT @ cdof_ang_i
    ll_i = geom_rotT @ jac_p_i

    jac_p_j = cdof_lin_j + wp.cross(cdof_ang_j, offset)
    la_j = geom_rotT @ cdof_ang_j
    ll_j = geom_rotT @ jac_p_j

    # B @ J_j = [B00 @ la_j + B01 @ ll_j; B10 @ la_j + B11 @ ll_j]
    Bj_ang = B00 @ la_j + B01 @ ll_j
    Bj_lin = B10 @ la_j + B11 @ ll_j

    # J_i^T @ (B @ J_j) = la_i . Bj_ang + ll_i . Bj_lin
    qderiv_contrib += coef * (wp.dot(la_i, Bj_ang) + wp.dot(ll_i, Bj_lin))

  return qderiv_contrib


@cache_kernel
def _qderiv_ellipsoid_fluid(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_wind: wp.array[wp.vec3],
    opt_density: wp.array[float],
    opt_viscosity: wp.array[float],
    opt_integrator: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_geomnum: wp.array[int],
    body_geomadr: wp.array[int],
    dof_bodyid: wp.array[int],
    geom_type: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    geom_fluid: wp.array3d[float],
    M_colind: wp.array[int],
    body_fluid_ellipsoid_adr: wp.array[int],
    body_isdofancestor: wp.array2d[int],
    M_hinit_i: wp.array[int],
    # Data in:
    xipos_in: wp.array2d[wp.vec3],
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    cvel_in: wp.array2d[wp.spatial_vector],
    # Out:
    qDeriv_out: wp.array2d[float],
  ):
    """Compute ellipsoid fluid force derivative contribution to qDeriv.

    Accumulates J_i^T @ B @ J_j per fluid body and stored M entry, with B in the local geom frame.
    """
    worldid, fluid_idx, madr = wp.tid()

    bodyid = body_fluid_ellipsoid_adr[fluid_idx]

    dofiid = M_hinit_i[madr]

    # dofiid is the "deeper" DOF.
    # Any body that has dofiid in its chain also has dofjid.
    bodyid_i = dof_bodyid[dofiid]

    if bodyid_i == 0:
      return

    if body_isdofancestor[bodyid, dofiid] == 0:
      return

    wind = opt_wind[worldid % opt_wind.shape[0]]
    density = opt_density[worldid % opt_density.shape[0]]
    viscosity = opt_viscosity[worldid % opt_viscosity.shape[0]]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    if density <= 0.0 and viscosity <= 0.0:
      return

    cdof_i = cdof_in[worldid, dofiid]
    cdof_j = cdof_in[worldid, M_colind[madr]]

    contrib = _deriv_ellipsoid_fluid(
      opt_integrator,
      geom_type,
      geom_size,
      geom_fluid,
      xipos_in,
      geom_xpos_in,
      geom_xquat_in,
      subtree_com_in,
      cvel_in,
      worldid,
      bodyid,
      body_rootid[bodyid],
      body_geomadr[bodyid],
      body_geomnum[bodyid],
      cdof_i,
      cdof_j,
      wind,
      density,
      viscosity,
    )

    contrib *= timestep

    if contrib != 0.0:
      wp.atomic_add(qDeriv_out[worldid], madr, -contrib)

  return kernel


@wp.func
def _deriv_box_fluid(
  # Model:
  opt_integrator: int,
  body_mass: wp.array2d[float],
  body_inertia: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  bodyid: int,
  lvel: wp.spatial_vector,
  density: float,
  viscosity: float,
) -> wp.spatial_matrix:
  B = wp.spatial_matrix(0.0)

  mass = body_mass[worldid % body_mass.shape[0], bodyid]
  inertia = body_inertia[worldid % body_inertia.shape[0], bodyid]
  scl = 6.0 / mass

  # Equivalent inertia box
  box = wp.vec3(
    wp.sqrt(wp.max(MJ_MINVAL, inertia[1] + inertia[2] - inertia[0]) * scl),
    wp.sqrt(wp.max(MJ_MINVAL, inertia[0] + inertia[2] - inertia[1]) * scl),
    wp.sqrt(wp.max(MJ_MINVAL, inertia[0] + inertia[1] - inertia[2]) * scl),
  )

  # Viscous force and torque
  if viscosity > 0.0:
    diam = (box[0] + box[1] + box[2]) * wp.static(1.0 / 3.0)

    # Rotational viscosity
    visc_rot = -wp.pi * diam * diam * diam * viscosity
    B[0, 0] += visc_rot
    B[1, 1] += visc_rot
    B[2, 2] += visc_rot

    # Translational viscosity
    visc_lin = wp.static(-3.0 * wp.pi) * diam * viscosity
    B[3, 3] += visc_lin
    B[4, 4] += visc_lin
    B[5, 5] += visc_lin

  # Lift and drag force and torque
  if density > 0.0:
    term0 = box[1] * box[1] * box[1] * box[1] + box[2] * box[2] * box[2] * box[2]
    term1 = box[0] * box[0] * box[0] * box[0] + box[2] * box[2] * box[2] * box[2]
    term2 = box[0] * box[0] * box[0] * box[0] + box[1] * box[1] * box[1] * box[1]

    inv_32 = wp.static(1.0 / 32.0)
    B[0, 0] -= density * box[0] * term0 * wp.abs(lvel[0]) * inv_32
    B[1, 1] -= density * box[1] * term1 * wp.abs(lvel[1]) * inv_32
    B[2, 2] -= density * box[2] * term2 * wp.abs(lvel[2]) * inv_32

    B[3, 3] -= density * box[1] * box[2] * wp.abs(lvel[3])
    B[4, 4] -= density * box[0] * box[2] * wp.abs(lvel[4])
    B[5, 5] -= density * box[0] * box[1] * wp.abs(lvel[5])

  if opt_integrator == IntegratorType.IMPLICITFAST or opt_integrator == IntegratorType.DISCRETE:
    B = 0.5 * (B + wp.transpose(B))

  return B


@wp.func
def _get_jac_column_local(
  # Model:
  body_parentid: wp.array[int],
  body_rootid: wp.array[int],
  dof_bodyid: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  point_global: wp.vec3,
  bodyid: int,
  dofid: int,
  worldid: int,
  b_imat: wp.mat33,
) -> wp.spatial_vector:
  offset = point_global - subtree_com_in[worldid, body_rootid[bodyid]]
  cdof_val = cdof_in[worldid, dofid]
  cdof_ang = wp.spatial_top(cdof_val)
  cdof_lin = wp.spatial_bottom(cdof_val)

  jacp = cdof_lin + wp.cross(cdof_ang, offset)
  jacr = cdof_ang

  b_imat_T = wp.transpose(b_imat)
  jacp_loc = b_imat_T @ jacp
  jacr_loc = b_imat_T @ jacr
  return wp.spatial_vector(jacr_loc, jacp_loc)


@cache_kernel
def _qderiv_box_fluid(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_wind: wp.array[wp.vec3],
    opt_density: wp.array[float],
    opt_viscosity: wp.array[float],
    opt_integrator: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_mass: wp.array2d[float],
    body_inertia: wp.array2d[wp.vec3],
    dof_bodyid: wp.array[int],
    M_colind: wp.array[int],
    body_fluid_box_adr: wp.array[int],
    body_isdofancestor: wp.array2d[int],
    M_hinit_i: wp.array[int],
    # Data in:
    xipos_in: wp.array2d[wp.vec3],
    xiquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    cvel_in: wp.array2d[wp.spatial_vector],
    # Out:
    qDeriv_out: wp.array2d[float],
  ):
    worldid, fluid_idx, madr = wp.tid()

    bodyid = body_fluid_box_adr[fluid_idx]

    dofiid = M_hinit_i[madr]

    bodyid_i = dof_bodyid[dofiid]

    if bodyid_i == 0:
      return

    if body_isdofancestor[bodyid, dofiid] == 0:
      return

    wind = opt_wind[worldid % opt_wind.shape[0]]
    density = opt_density[worldid % opt_density.shape[0]]
    viscosity = opt_viscosity[worldid % opt_viscosity.shape[0]]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    if density <= 0.0 and viscosity <= 0.0:
      return

    # Body velocity and kinematics
    b_ipos = xipos_in[worldid, bodyid]
    b_imat = math.quat_to_mat(xiquat_in[worldid, bodyid])
    subtree_root = subtree_com_in[worldid, body_rootid[bodyid]]

    vel_subtree = cvel_in[worldid, bodyid]
    v_subtree_ang = wp.vec3(vel_subtree[0], vel_subtree[1], vel_subtree[2])
    v_subtree_lin = wp.vec3(vel_subtree[3], vel_subtree[4], vel_subtree[5])

    lin_com = v_subtree_lin - wp.cross(b_ipos - subtree_root, v_subtree_ang)
    b_imat_T = wp.transpose(b_imat)
    v_local_ang = b_imat_T @ v_subtree_ang
    v_local_lin = b_imat_T @ lin_com
    wind_local = b_imat_T @ wind

    lvel = wp.spatial_vector(v_local_ang, v_local_lin - wind_local)

    B = _deriv_box_fluid(
      opt_integrator,
      body_mass,
      body_inertia,
      worldid,
      bodyid,
      lvel,
      density,
      viscosity,
    )

    # Jacobian transformation: J_i^T @ B @ J_j
    J_i = _get_jac_column_local(
      body_parentid, body_rootid, dof_bodyid, subtree_com_in, cdof_in, b_ipos, bodyid, dofiid, worldid, b_imat
    )
    J_j = _get_jac_column_local(
      body_parentid, body_rootid, dof_bodyid, subtree_com_in, cdof_in, b_ipos, bodyid, M_colind[madr], worldid, b_imat
    )

    contrib = wp.dot(J_i, B @ J_j) * timestep

    if contrib != 0.0:
      wp.atomic_add(qDeriv_out[worldid], madr, -contrib)

  return kernel


@cache_kernel
def _free_body_block(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    tendon_actuatorid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_gear: wp.array2d[wp.spatial_vector],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    M_colind: wp.array[int],
    body_freeadr: wp.array[int],
    # Data in:
    ten_J_in: wp.array2d[float],
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    ten_velocity_in: wp.array2d[float],
    # In:
    qDeriv_in: wp.array2d[float],
    ntendon_damped: int,
    actuator_vel_in: wp.array2d[float],
    # Out:
    block_out: wp.array2d[mat66],
  ):
    """Gather M - dt * damping derivatives, restoring pairs omitted from diagonal M."""
    worldid, freeid = wp.tid()
    bodyid = body_freeadr[freeid]
    if wp.static(enable_sleep):
      treeid = body_treeid[bodyid]
      if treeid >= 0 and tree_awake_in[worldid, treeid] == 0:
        return
    dof_adr = body_dofadr[bodyid]
    dof_end = dof_adr + 6

    A = mat66(0.0)
    if M_rownnz[dof_adr + 5] == 6:
      for r in range(6):
        row = dof_adr + r
        start = M_rowadr[row]
        for k in range(M_rownnz[row]):
          c = M_colind[start + k] - dof_adr
          val = qDeriv_in[worldid, start + k]
          A[r, c] = val
          A[c, r] = val
      block_out[worldid, freeid] = A
      return

    for r in range(6):
      A[r, r] = qDeriv_in[worldid, M_rowadr[dof_adr + r]]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    # Restore actuator off-diagonal pairs dropped by diagonal-only M.
    for actid in range(actuator_vel_in.shape[1]):
      vel = actuator_vel_in[worldid, actid]
      if vel == 0.0:
        continue
      rowadr = moment_rowadr_in[worldid, actid]
      local = vec6(0.0)
      nnz = int(0)
      for i in range(moment_rownnz_in[worldid, actid]):
        dofi = moment_colind_in[worldid, rowadr + i]
        if dofi >= dof_end:
          break
        if dofi < dof_adr:
          continue
        value = actuator_moment_in[worldid, rowadr + i]
        if value != 0.0:
          local[dofi - dof_adr] = value
          nnz += 1
      if nnz < 2:
        continue
      scale = timestep * vel
      for r in range(6):
        mr = local[r]
        if mr == 0.0:
          continue
        for c in range(r):
          if local[c] == 0.0:
            continue
          val = scale * mr * local[c]
          A[r, c] -= val
          A[c, r] -= val

    # Restore tendon off-diagonal pairs dropped by diagonal-only M.
    for tenid in range(ntendon_damped):
      rowadr = ten_J_rowadr[tenid]
      local = vec6(0.0)
      nnz = int(0)
      for i in range(ten_J_rownnz[tenid]):
        dofi = ten_J_colind[rowadr + i]
        if dofi >= dof_end:
          break
        if dofi < dof_adr:
          continue
        value = ten_J_in[worldid, rowadr + i]
        if value != 0.0:
          local[dofi - dof_adr] = value
          nnz += 1
      if nnz < 2:
        continue
      damping, dpoly = util_misc.tendon_damping_total(
        tendon_actuatorid,
        tendon_damping,
        tendon_dampingpoly,
        actuator_trntype,
        actuator_trnid,
        actuator_damping,
        actuator_dampingpoly,
        actuator_gear,
        worldid,
        tenid,
      )
      if damping == 0.0 and dpoly[0] == 0.0 and dpoly[1] == 0.0:
        continue
      deriv = timestep * util_misc._poly_force_deriv(damping, dpoly, ten_velocity_in[worldid, tenid], 1)
      if deriv == 0.0:
        continue
      for r in range(6):
        jr = local[r]
        if jr == 0.0:
          continue
        for c in range(r):
          if local[c] == 0.0:
            continue
          val = deriv * jr * local[c]
          A[r, c] += val
          A[c, r] += val
    block_out[worldid, freeid] = A

  return kernel


def _deriv_smooth_vel(
  m: Model,
  d: Data,
  out: wp.array2d[float],
  free_block: Optional[wp.array2d[mat66]] = None,
  include_efficiency: bool = False,
):
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)

  # actuator and passive damping derivatives are independent, as in MuJoCo's mjd_smooth_vel
  actuation = m.nactuator > 0 and not (m.opt.disableflags & DisableBit.ACTUATION)
  vel = None
  if actuation or not (m.opt.disableflags & DisableBit.DAMPER):
    # TODO(team): only clear elements not set by _qderiv_actuator_passive
    out.zero_()
    if actuation:
      if m.nhistory > 0:
        ctrl = wp.empty((d.nworld, m.nu), dtype=float)
        history.read_ctrl_delayed(m, d, ctrl)
      else:
        ctrl = d.ctrl
      vel = wp.empty((d.nworld, m.nactuator), dtype=float)
      use_eff = bool(
        include_efficiency and m.flg_efficiency and not (m.opt.disableflags & (DisableBit.FRICTIONLOSS | DisableBit.CONSTRAINT))
      )
      wp.launch(
        _qderiv_actuator_passive_vel(bool(m.opt.disableactuator), use_eff),
        dim=(d.nworld, m.nactuator),
        inputs=[
          m.opt.timestep,
          m.opt.gravity,
          m.opt.disableflags,
          m.opt.disableactuator,
          m.jnt_dofadr,
          m.jnt_actfrclimited,
          m.jnt_actfrcrange,
          m.tendon_actfrclimited,
          m.tendon_actfrcrange,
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
          m.actuator_efficiency,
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
          d.act_dot,
          d.actuator_length,
          d.actuator_velocity,
          d.qfrc_gravcomp,
          d.actuator_force,
          d.qfrc_actuator,
        ],
        outputs=[vel],
      )
      # out (qDeriv) is in M-structure.
      wp.launch(
        _qderiv_actuator_passive_actuation_sparse(m.nM if det_atomics else 0, det_atomics),
        dim=(d.nworld, m.nactuator),
        inputs=[
          m.dof_parentid,
          m.actuator_trntype,
          m.M_elemid,
          d.moment_rownnz,
          d.moment_rowadr,
          d.moment_colind,
          d.actuator_moment,
          vel,
        ],
        outputs=[out],
      )
    wp.launch(
      _qderiv_actuator_passive(enable_sleep),
      dim=(d.nworld, m.nC),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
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
        m.M_colind,
        m.M_hinit_i,
        d.qvel,
        d.M,
        d.tree_awake,
        out,
      ],
      outputs=[out],
    )
  else:
    # TODO(team): directly utilize M for these settings
    if enable_sleep:
      smooth.copy_M_awake(m, d, out)
    else:
      wp.copy(out, d.M)

  tendon_damper = m.ntendon > 0 and not (m.opt.disableflags & DisableBit.DAMPER)
  if tendon_damper:
    # flex_edgedamping is omitted: tree-only M sparsity drops inter-tree flexcomp blocks
    wp.launch(
      _qderiv_tendon_damping(m.nM if det_atomics else 0, enable_sleep, det_atomics),
      dim=(d.nworld, m.ntendon),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.dof_parentid,
        m.dof_treeid,
        m.tendon_type,
        m.tendon_actuatorid,
        m.tendon_plasticadr,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.tendon_stiffness,
        m.tendon_stiffnesspoly,
        m.tendon_damping,
        m.tendon_dampingpoly,
        m.tendon_lengthspring,
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_damping,
        m.actuator_dampingpoly,
        m.actuator_gear,
        m.M_elemid,
        d.plastic,
        d.ten_J,
        d.ten_length,
        d.tree_awake,
        d.ten_velocity,
      ],
      outputs=[out],
    )
  if free_block is not None:
    wp.launch(
      _free_body_block(enable_sleep),
      dim=(d.nworld, m.body_freeadr.size),
      inputs=[
        m.opt.timestep,
        m.body_dofadr,
        m.body_treeid,
        m.tendon_actuatorid,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.tendon_damping,
        m.tendon_dampingpoly,
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_damping,
        m.actuator_dampingpoly,
        m.actuator_gear,
        m.M_rownnz,
        m.M_rowadr,
        m.M_colind,
        m.body_freeadr,
        d.ten_J,
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
        d.actuator_moment,
        d.tree_awake,
        d.ten_velocity,
        out,
        m.ntendon if tendon_damper else 0,
        vel if vel is not None else wp.empty((d.nworld, 0), dtype=float),
      ],
      outputs=[free_block],
    )
  if m.has_fluid:
    wp.launch(
      _qderiv_ellipsoid_fluid(det_atomics),
      dim=(d.nworld, m.body_fluid_ellipsoid_adr.size, m.nC),
      inputs=[
        m.opt.timestep,
        m.opt.wind,
        m.opt.density,
        m.opt.viscosity,
        m.opt.integrator,
        m.body_parentid,
        m.body_rootid,
        m.body_geomnum,
        m.body_geomadr,
        m.dof_bodyid,
        m.geom_type,
        m.geom_size,
        m.geom_fluid,
        m.M_colind,
        m.body_fluid_ellipsoid_adr,
        m.body_isdofancestor,
        m.M_hinit_i,
        d.xipos,
        d.geom_xpos,
        d.geom_xquat,
        d.subtree_com,
        d.cdof,
        d.cvel,
      ],
      outputs=[out],
    )
    wp.launch(
      _qderiv_box_fluid(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, m.body_fluid_box_adr.size, m.nC),
      inputs=[
        m.opt.timestep,
        m.opt.wind,
        m.opt.density,
        m.opt.viscosity,
        m.opt.integrator,
        m.body_parentid,
        m.body_rootid,
        m.body_mass,
        m.body_inertia,
        m.dof_bodyid,
        m.M_colind,
        m.body_fluid_box_adr,
        m.body_isdofancestor,
        m.M_hinit_i,
        d.xipos,
        d.xiquat,
        d.subtree_com,
        d.cdof,
        d.cvel,
      ],
      outputs=[out],
    )


@event_scope
def deriv_smooth_vel(
  m: Model,
  d: Data,
  out: wp.array2d[float],
  free_block: Optional[wp.array2d[mat66]] = None,
):
  """Analytical derivative of smooth forces w.r.t. velocities.

  Args:
    m: The model containing kinematic and dynamic information (device).
    d: The data object containing the current state and output arrays (device).
    out: M - dt * qDeriv (derivatives of smooth forces w.r.t velocities).
    free_block: Optional (nworld, nfree) output: each standalone free body's 6x6 block of out
      before the fluid derivatives, i.e. M - dt * (joint, actuator and tendon damping derivatives).
      implicit_free_body completes it with the gyroscopic and unsymmetrized fluid derivatives.
  """
  _deriv_smooth_vel(m, d, out, free_block, False)


@event_scope
def deriv_implicit_vel(
  m: Model,
  d: Data,
  out: wp.array2d[float],
  free_block: Optional[wp.array2d[mat66]] = None,
):
  """Analytical velocity derivative for implicit integration, including efficiency shift damping."""
  _deriv_smooth_vel(m, d, out, free_block, True)


@wp.kernel
def _eff_diag_stiff(
  # Model:
  opt_timestep: wp.array[float],
  opt_disableflags: int,
  qpos_spring: wp.array2d[float],
  jnt_type: wp.array[int],
  jnt_qposadr: wp.array[int],
  jnt_dofadr: wp.array[int],
  jnt_plasticadr: wp.array[int],
  jnt_stiffness: wp.array2d[float],
  jnt_stiffnesspoly: wp.array2d[wp.vec2],
  # Data in:
  qpos_in: wp.array2d[float],
  plastic_in: wp.array2d[float],
  # Data out:
  efm_diag_out: wp.array2d[float],
):
  worldid, jntid = wp.tid()
  dofid = jnt_dofadr[jntid]
  jnttype = jnt_type[jntid]
  h = opt_timestep[worldid % opt_timestep.shape[0]]

  if opt_disableflags & DisableBit.SPRING:
    return

  stiffness = jnt_stiffness[worldid % jnt_stiffness.shape[0], jntid]
  spoly = jnt_stiffnesspoly[worldid % jnt_stiffnesspoly.shape[0], jntid]
  if stiffness == 0.0 and spoly[0] == 0.0 and spoly[1] == 0.0:
    return

  qposid = jnt_qposadr[jntid]
  qpos_spring_id = worldid % qpos_spring.shape[0]
  padr = jnt_plasticadr[jntid]

  if jnttype == JointType.FREE:
    if padr >= 0:
      ref_pos = wp.vec3(plastic_in[worldid, padr + 0], plastic_in[worldid, padr + 1], plastic_in[worldid, padr + 2])
      ref = wp.quat(
        plastic_in[worldid, padr + 3],
        plastic_in[worldid, padr + 4],
        plastic_in[worldid, padr + 5],
        plastic_in[worldid, padr + 6],
      )
    else:
      ref_pos = wp.vec3(
        qpos_spring[qpos_spring_id, qposid + 0],
        qpos_spring[qpos_spring_id, qposid + 1],
        qpos_spring[qpos_spring_id, qposid + 2],
      )
      ref = wp.quat(
        qpos_spring[qpos_spring_id, qposid + 3],
        qpos_spring[qpos_spring_id, qposid + 4],
        qpos_spring[qpos_spring_id, qposid + 5],
        qpos_spring[qpos_spring_id, qposid + 6],
      )
    dif = wp.vec3(
      qpos_in[worldid, qposid + 0] - ref_pos[0],
      qpos_in[worldid, qposid + 1] - ref_pos[1],
      qpos_in[worldid, qposid + 2] - ref_pos[2],
    )
    r = wp.length(dif)
    k = wp.max(0.0, util_misc._poly_force_deriv(stiffness, spoly, r, 0))
    for i in range(3):
      efm_diag_out[worldid, dofid + i] = h * k

    rot = wp.normalize(
      wp.quat(
        qpos_in[worldid, qposid + 3],
        qpos_in[worldid, qposid + 4],
        qpos_in[worldid, qposid + 5],
        qpos_in[worldid, qposid + 6],
      )
    )
    dif_rot = math.quat_sub(rot, ref)
    r_rot = wp.length(dif_rot)
    k_rot = wp.max(0.0, util_misc._poly_force_deriv(stiffness, spoly, r_rot, 0))
    for i in range(3):
      efm_diag_out[worldid, dofid + 3 + i] = h * k_rot

  elif jnttype == JointType.BALL:
    rot = wp.normalize(
      wp.quat(
        qpos_in[worldid, qposid + 0],
        qpos_in[worldid, qposid + 1],
        qpos_in[worldid, qposid + 2],
        qpos_in[worldid, qposid + 3],
      )
    )
    if padr >= 0:
      ref = wp.quat(
        plastic_in[worldid, padr + 0],
        plastic_in[worldid, padr + 1],
        plastic_in[worldid, padr + 2],
        plastic_in[worldid, padr + 3],
      )
    else:
      ref = wp.quat(
        qpos_spring[qpos_spring_id, qposid + 0],
        qpos_spring[qpos_spring_id, qposid + 1],
        qpos_spring[qpos_spring_id, qposid + 2],
        qpos_spring[qpos_spring_id, qposid + 3],
      )
    dif_rot = math.quat_sub(rot, ref)
    r_rot = wp.length(dif_rot)
    k_rot = wp.max(0.0, util_misc._poly_force_deriv(stiffness, spoly, r_rot, 0))
    for i in range(3):
      efm_diag_out[worldid, dofid + i] = h * k_rot

  else:
    ref_scalar = plastic_in[worldid, padr] if padr >= 0 else qpos_spring[qpos_spring_id, qposid]
    x = qpos_in[worldid, qposid] - ref_scalar
    k = wp.max(0.0, util_misc._poly_force_deriv(stiffness, spoly, x, 0))
    efm_diag_out[worldid, dofid] = h * k


@wp.kernel
def _eff_rod_ktheta_stiff(
  # Model:
  opt_timestep: wp.array[float],
  jnt_dofadr: wp.array[int],
  flex_rigid: wp.array[bool],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  flex_rod_chain_ok_in: wp.array2d[bool],
  flex_rodedge_ktheta_in: wp.array2d[float],
  # Data out:
  efm_diag_out: wp.array2d[float],
):
  """Adds 1D DER rod twist-angle bending stiffness h*ktheta to efm_diag."""
  worldid, flexid = wp.tid()
  if flex_rigid[flexid] or not flex_rod_has_twist[flexid] or not flex_rod_chain_ok_in[worldid, flexid]:
    return
  h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
  eadr = flex_rod_edgeadr[flexid]
  nedge = flex_rod_edgenum[flexid]
  for e in range(nedge):
    jnt = flex_rodedge_jnt[eadr + e]
    if jnt >= 0:
      efm_diag_out[worldid, jnt_dofadr[jnt]] += h_dt * flex_rodedge_ktheta_in[worldid, eadr + e]


@wp.kernel
def _eff_rod_twist_shift(
  # Model:
  opt_timestep: wp.array[float],
  opt_disableflags: int,
  jnt_dofadr: wp.array[int],
  flex_bendingadr: wp.array[int],
  flex_bending: wp.array[float],
  flex_rigid: wp.array[bool],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  # Data out:
  efm_c_out: wp.array2d[float],
):
  """Applies 1D DER rod torsional coupling velocity shift -h*2*kt*(qvel[dof1] - qvel[dof0])."""
  worldid, flexid = wp.tid()
  if (opt_disableflags & DisableBit.SPRING) != 0:
    return
  if flex_rigid[flexid] or not support.rod_has_twist(flex_rod_has_twist, flexid):
    return
  h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
  b_adr = flex_bendingadr[flexid]
  nhinge = int(flex_bending[b_adr])
  eadr = flex_rod_edgeadr[flexid]
  for hi in range(nhinge):
    kt = flex_bending[b_adr + 1 + ROD_HINGE_SIZE * hi + 8]
    if kt <= 0.0:
      continue
    jnt0 = flex_rodedge_jnt[eadr + hi]
    jnt1 = flex_rodedge_jnt[eadr + hi + 1]
    dof0 = jnt_dofadr[jnt0] if jnt0 >= 0 else -1
    dof1 = jnt_dofadr[jnt1] if jnt1 >= 0 else -1
    if dof0 < 0 and dof1 < 0:
      continue
    w0 = qvel_in[worldid, dof0] if dof0 >= 0 else 0.0
    w1 = qvel_in[worldid, dof1] if dof1 >= 0 else 0.0
    ckv = h_dt * 2.0 * kt * (w1 - w0)
    if dof1 >= 0:
      efm_c_out[worldid, dof1] -= ckv
    if dof0 >= 0:
      efm_c_out[worldid, dof0] += ckv


@wp.kernel
def _eff_add_rod_twist_qH_diag(
  # Model:
  opt_timestep: wp.array[float],
  opt_disableflags: int,
  jnt_dofadr: wp.array[int],
  flex_bendingadr: wp.array[int],
  flex_bending: wp.array[float],
  flex_damping: wp.array[float],
  flex_rigid: wp.array[bool],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data out:
  qH_out: wp.array2d[float],
):
  """Adds 1D DER rod torsional coupling diagonals to qH."""
  worldid, flexid = wp.tid()
  if flex_rigid[flexid] or not support.rod_has_twist(flex_rod_has_twist, flexid):
    return
  h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
  s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else h_dt * h_dt
  s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else h_dt
  scale_f = s1 + s2 * wp.max(0.0, flex_damping[flexid])
  b_adr = flex_bendingadr[flexid]
  nhinge = int(flex_bending[b_adr])
  if scale_f <= 0.0 or nhinge <= 0:
    return
  eadr = flex_rod_edgeadr[flexid]
  for hi in range(nhinge):
    kt = flex_bending[b_adr + 1 + ROD_HINGE_SIZE * hi + 8]
    if kt <= 0.0:
      continue
    jnt0 = flex_rodedge_jnt[eadr + hi]
    jnt1 = flex_rodedge_jnt[eadr + hi + 1]
    dof0 = jnt_dofadr[jnt0] if jnt0 >= 0 else -1
    dof1 = jnt_dofadr[jnt1] if jnt1 >= 0 else -1
    if dof0 < 0 and dof1 < 0:
      continue
    scale = scale_f * 2.0 * kt
    if dof0 >= 0:
      qH_out[worldid, M_rowadr[dof0] + M_rownnz[dof0] - 1] += scale
    if dof1 >= 0:
      qH_out[worldid, M_rowadr[dof1] + M_rownnz[dof1] - 1] += scale


@cache_kernel
def _eff_mul_add_rod_twist(check_skip: bool):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_dofadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    # In:
    vec_in: wp.array2d[float],
    skip_in: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, flexid = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return
    if flex_rigid[flexid] or not support.rod_has_twist(flex_rod_has_twist, flexid):
      return
    h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else h_dt * h_dt
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else h_dt
    scale_f = s1 + s2 * wp.max(0.0, flex_damping[flexid])
    b_adr = flex_bendingadr[flexid]
    nhinge = int(flex_bending[b_adr])
    if scale_f <= 0.0 or nhinge <= 0:
      return
    eadr = flex_rod_edgeadr[flexid]
    for hi in range(nhinge):
      kt = flex_bending[b_adr + 1 + ROD_HINGE_SIZE * hi + 8]
      if kt <= 0.0:
        continue
      jnt0 = flex_rodedge_jnt[eadr + hi]
      jnt1 = flex_rodedge_jnt[eadr + hi + 1]
      dof0 = jnt_dofadr[jnt0] if jnt0 >= 0 else -1
      dof1 = jnt_dofadr[jnt1] if jnt1 >= 0 else -1
      if dof0 < 0 and dof1 < 0:
        continue
      v0 = vec_in[worldid, dof0] if dof0 >= 0 else 0.0
      v1 = vec_in[worldid, dof1] if dof1 >= 0 else 0.0
      dv = scale_f * 2.0 * kt * (v1 - v0)
      if dof1 >= 0:
        res_out[worldid, dof1] += dv
      if dof0 >= 0:
        res_out[worldid, dof0] -= dv

  return kernel


@cache_kernel
def _eff_twist_solve(has_tw_diag: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_dofadr: wp.array[int],
    dof_treeid: wp.array[int],
    tree_dofnum: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    # Data in:
    qH_in: wp.array2d[float],
    # In:
    rhs_in: wp.array2d[float],
    tw_diag_in: wp.array2d[float],
    # Data out:
    flex_rodedge_tridiag_out: wp.array2d[wp.vec2],
    # Out:
    res_out: wp.array2d[float],
  ):
    """Exact O(nedge) symmetric tridiagonal LDL^T solve on 1D DER rod twist chains."""
    worldid, flexid = wp.tid()
    if flex_rigid[flexid] or not support.rod_has_twist(flex_rod_has_twist, flexid):
      return
    h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else h_dt * h_dt
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else h_dt
    scale_f = s1 + s2 * wp.max(0.0, flex_damping[flexid])
    b_adr = flex_bendingadr[flexid]
    nhinge = int(flex_bending[b_adr])
    if nhinge <= 0:
      return

    eadr = flex_rod_edgeadr[flexid]
    nedge = flex_rod_edgenum[flexid]
    e0 = int(-1)
    e1 = int(-2)
    for e in range(nedge):
      jnt = flex_rodedge_jnt[eadr + e]
      dof = jnt_dofadr[jnt] if jnt >= 0 else -1
      if dof < 0:
        if e0 >= 0 and e1 < e0:
          e1 = e - 1
        continue
      if e1 >= e0 and e0 >= 0:
        return
      if e0 < 0:
        e0 = e
      if M_rownnz[dof] != 1 or tree_dofnum[dof_treeid[dof]] != 1:
        return
    if e0 < 0:
      return
    if e1 < e0:
      e1 = nedge - 1

    for e in range(e0, e1 + 1):
      dof = jnt_dofadr[flex_rodedge_jnt[eadr + e]]
      res_out[worldid, dof] = rhs_in[worldid, dof]
      d_extra = tw_diag_in[worldid, dof] if wp.static(has_tw_diag) else 0.0
      diag_e = wp.max(MJ_MINVAL, qH_in[worldid, M_rowadr[dof]] + d_extra)
      off_e = float(0.0)
      if e < e1:
        kt = flex_bending[b_adr + 1 + ROD_HINGE_SIZE * e + 8]
        if kt > 0.0:
          off_e = -scale_f * 2.0 * kt
      flex_rodedge_tridiag_out[worldid, eadr + e] = wp.vec2(diag_e, off_e)

    for e in range(e0, e1):
      td = flex_rodedge_tridiag_out[worldid, eadr + e]
      diag_k = td[0]
      lk = td[1] / diag_k
      flex_rodedge_tridiag_out[worldid, eadr + e] = wp.vec2(diag_k, lk)
      td_next = flex_rodedge_tridiag_out[worldid, eadr + e + 1]
      diag_next = wp.max(MJ_MINVAL, td_next[0] - lk * lk * diag_k)
      flex_rodedge_tridiag_out[worldid, eadr + e + 1] = wp.vec2(diag_next, td_next[1])
      dof_k = jnt_dofadr[flex_rodedge_jnt[eadr + e]]
      dof_next = jnt_dofadr[flex_rodedge_jnt[eadr + e + 1]]
      res_out[worldid, dof_next] = res_out[worldid, dof_next] - lk * res_out[worldid, dof_k]

    dof_last = jnt_dofadr[flex_rodedge_jnt[eadr + e1]]
    res_out[worldid, dof_last] = res_out[worldid, dof_last] / flex_rodedge_tridiag_out[worldid, eadr + e1][0]
    e_back = int(e1 - 1)
    while e_back >= e0:
      td = flex_rodedge_tridiag_out[worldid, eadr + e_back]
      dof_b = jnt_dofadr[flex_rodedge_jnt[eadr + e_back]]
      dof_b1 = jnt_dofadr[flex_rodedge_jnt[eadr + e_back + 1]]
      res_out[worldid, dof_b] = res_out[worldid, dof_b] / td[0] - td[1] * res_out[worldid, dof_b1]
      e_back -= 1

  return kernel


@wp.kernel
def _eff_diag_damp_shift(
  # Model:
  opt_timestep: wp.array[float],
  opt_disableflags: int,
  jnt_actuatorid: wp.array[int],
  dof_jntid: wp.array[int],
  dof_damping: wp.array2d[float],
  dof_dampingpoly: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_damping: wp.array2d[float],
  actuator_dampingpoly: wp.array2d[wp.vec2],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # Data in:
  qvel_in: wp.array2d[float],
  # Data out:
  efm_c_out: wp.array2d[float],
  efm_diag_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  h = opt_timestep[worldid % opt_timestep.shape[0]]

  damp_deriv = float(0.0)
  if not (opt_disableflags & DisableBit.DAMPER):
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
      dofid,
    )
    v = qvel_in[worldid, dofid]
    damp_deriv = wp.max(0.0, util_misc._poly_force_deriv(damping, dpoly, v, 1))

  ck = efm_diag_out[worldid, dofid]
  efm_diag_out[worldid, dofid] = h * damp_deriv + h * ck
  efm_c_out[worldid, dofid] = -ck * qvel_in[worldid, dofid]


@cache_kernel
def _eff_tendon_shift(
  max_ten_J_rownnz: int,
  dsbl_spring: bool = False,
  dsbl_damper: bool = False,
  deterministic: bool = False,
):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    tendon_type: wp.array[int],
    tendon_actuatorid: wp.array[int],
    tendon_plasticadr: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    tendon_lengthspring: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    plastic_in: wp.array2d[float],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    ten_velocity_in: wp.array2d[float],
    # Data out:
    efm_c_out: wp.array2d[float],
    efm_ts_out: wp.array2d[float],
  ):
    worldid, tenid = wp.tid()
    h = opt_timestep[worldid % opt_timestep.shape[0]]

    length = ten_length_in[worldid, tenid]
    v = ten_velocity_in[worldid, tenid]
    ttype = tendon_type[tenid]
    lower = float(0.0)
    upper = float(0.0)
    if ttype == TendonType.SPATIAL or not wp.static(dsbl_spring):
      padr = tendon_plasticadr[tenid]
      if padr >= 0:
        lower = plastic_in[worldid, padr + 0]
        upper = plastic_in[worldid, padr + 1]
      else:
        range_spring = tendon_lengthspring[worldid % tendon_lengthspring.shape[0], tenid]
        lower = range_spring[0]
        upper = range_spring[1]

    stiff = float(0.0)
    spoly = wp.vec2(0.0, 0.0)
    if not wp.static(dsbl_spring):
      stiff = tendon_stiffness[worldid % tendon_stiffness.shape[0], tenid]
      spoly = tendon_stiffnesspoly[worldid % tendon_stiffnesspoly.shape[0], tenid]

    damping = float(0.0)
    dpoly = wp.vec2(0.0, 0.0)
    if not wp.static(dsbl_damper):
      damping, dpoly = util_misc.tendon_damping_total(
        tendon_actuatorid,
        tendon_damping,
        tendon_dampingpoly,
        actuator_trntype,
        actuator_trnid,
        actuator_damping,
        actuator_dampingpoly,
        actuator_gear,
        worldid,
        tenid,
      )

    # cable: derivatives of the pull-only tension
    is_cable, _, _, _, dTdx, dTdv = util_misc.tendon_cable(
      ttype,
      lower,
      upper,
      length,
      v,
      stiff,
      spoly,
      damping,
      dpoly,
      wp.static(dsbl_spring),
      wp.static(dsbl_damper),
    )
    k = float(0.0)
    b = float(0.0)
    if is_cable:
      k = wp.max(0.0, dTdx)
      b = wp.max(0.0, dTdv)
    else:
      if not wp.static(dsbl_spring):
        x = wp.where(length > upper, length - upper, wp.where(length < lower, length - lower, 0.0))
        if x != 0.0:
          k = wp.max(0.0, util_misc._poly_force_deriv(stiff, spoly, x, 0))

      if not wp.static(dsbl_damper):
        b = wp.max(0.0, util_misc._poly_force_deriv(damping, dpoly, v, 1))

    ts = h * h * k + h * b
    tk = h * k
    efm_ts_out[worldid, tenid] = ts

    if k > 0.0:
      ckv = tk * v
      rowadr = ten_J_rowadr[tenid]
      rownnz = ten_J_rownnz[tenid]
      for j in range(rownnz):
        sparseid = rowadr + j
        col = ten_J_colind[sparseid]
        val = ten_J_in[worldid, sparseid]
        wp.atomic_sub(efm_c_out, worldid, col, ckv * val)

  return kernel


@cache_kernel
def _eff_actuator_actuation(nv: int, disable_actuator: bool = False, flg_efficiency: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_gravity: wp.array[wp.vec3],
    opt_disableflags: int,
    opt_disableactuator: int,
    jnt_dofadr: wp.array[int],
    jnt_actfrclimited: wp.array[bool],
    jnt_actfrcrange: wp.array2d[wp.vec2],
    tendon_actfrclimited: wp.array[bool],
    tendon_actfrcrange: wp.array2d[wp.vec2],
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
    actuator_efficiency: wp.array2d[wp.vec2],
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
    act_dot_in: wp.array2d[float],
    actuator_length_in: wp.array2d[float],
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    actuator_velocity_in: wp.array2d[float],
    qfrc_gravcomp_in: wp.array2d[float],
    actuator_force_in: wp.array2d[float],
    qfrc_actuator_in: wp.array2d[float],
    # Data out:
    efm_ca_out: wp.array2d[float],
    efm_as_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()
    h = opt_timestep[worldid % opt_timestep.shape[0]]

    if opt_disableflags & DisableBit.ACTUATION:
      return

    if wp.static(disable_actuator):
      if util_misc.actuator_disabled(opt_disableactuator, actuator_group[actid]):
        efm_as_out[worldid, actid] = 0.0
        return

    gainprm = actuator_gainprm[worldid % actuator_gainprm.shape[0], actid]
    biasprm = actuator_biasprm[worldid % actuator_biasprm.shape[0], actid]
    dynprm = actuator_dynprm[worldid % actuator_dynprm.shape[0], actid]

    bias_len = float(0.0)
    gain_len = float(0.0)
    bias_vel = float(0.0)
    gain_vel = float(0.0)

    # DC motor: hot resistance and saturation flags (1 force, 2 Vmax, 4 dimax)
    gaintype = actuator_gaintype[actid]
    biastype = actuator_biastype[actid]
    R_dc = float(0.0)
    sat_dc = int(0)
    sech2_dc = float(1.0)
    if gaintype == GainType.DCMOTOR or biastype == BiasType.DCMOTOR:
      R_dc = util_misc.dcmotor_resistance(act_in, worldid, actuator_actadr[actid], dynprm, gainprm)
      tau_gc_dc = float(0.0)
      if gaintype == GainType.DCMOTOR and (opt_disableflags & DisableBit.GRAVITY) == 0:
        tau_gc_dc = util_misc.actuator_gravcomp_force(
          opt_gravity,
          jnt_dofadr,
          actuator_trnid,
          actuator_gravcomp,
          actuator_gear,
          flg_gravcomp,
          qfrc_gravcomp_in,
          worldid,
          actid,
        )
      sat_dc, sech2_dc = _dcmotor_saturation(
        opt_timestep,
        opt_disableflags,
        opt_disableactuator,
        tendon_actfrclimited,
        tendon_actfrcrange,
        actuator_trntype,
        actuator_biastype,
        actuator_ctrladr,
        actuator_ctrlnum,
        actuator_ctrlspec,
        actuator_actadr,
        actuator_actnum,
        actuator_trnid,
        actuator_dynprm,
        actuator_gainprm,
        actuator_biasprm,
        actuator_actlimited,
        actuator_actrange,
        actuator_actearly,
        actuator_group,
        actuator_forcelimited,
        actuator_forcerange,
        actuator_ctrllimited,
        actuator_ctrlrange,
        act_in,
        ctrl_in,
        act_dot_in,
        actuator_length_in,
        actuator_velocity_in,
        actuator_force_in,
        worldid,
        actid,
        gaintype,
        R_dc,
        tau_gc_dc,
      )

    if biastype == BiasType.AFFINE:
      bias_len += biasprm[1]
      bias_vel += biasprm[2]
    elif biastype == BiasType.MUSCLE:
      bias_len += util_misc.muscle_bias_len_deriv(
        actuator_length_in[worldid, actid],
        actuator_lengthrange[worldid % actuator_lengthrange.shape[0], actid],
        actuator_acc0[worldid % actuator_acc0.shape[0], actid],
        biasprm,
      )
    elif biastype == BiasType.DCMOTOR:
      # cogging torque (mechanical, added after force clamping)
      A = biasprm[0]
      if A != 0.0:
        Np = biasprm[1]
        bias_len += A * Np * wp.cos(Np * actuator_length_in[worldid, actid] + biasprm[2])
      if dynprm[0] <= 0.0 and (sat_dc & 1) == 0:
        K = gainprm[1]
        bias_vel -= math.safe_div(K * K, R_dc) * sech2_dc

    if gaintype == GainType.AFFINE:
      gain_len = gainprm[1]
      gain_vel = gainprm[2]
    elif gaintype == GainType.MUSCLE:
      lenrange = actuator_lengthrange[worldid % actuator_lengthrange.shape[0], actid]
      acc0 = actuator_acc0[worldid % actuator_acc0.shape[0], actid]
      gain_len = util_misc.muscle_gain_len_deriv(
        actuator_length_in[worldid, actid],
        actuator_velocity_in[worldid, actid],
        lenrange,
        acc0,
        gainprm,
      )
      gain_vel = util_misc.muscle_gain_vel_deriv(
        actuator_length_in[worldid, actid],
        actuator_velocity_in[worldid, actid],
        lenrange,
        acc0,
        gainprm,
      )
    elif gaintype == GainType.DCMOTOR:
      te = dynprm[0]
      R0 = gainprm[0]
      K = gainprm[1]

      # electrical terms vanish when electrical force is clamped by forcerange or tendon actfrcrange
      if (sat_dc & 1) == 0:
        # controller derivatives through the tau->V map, zero under Vmax
        dVdl = float(0.0)
        dVdw = float(0.0)
        if (actuator_ctrlspec[actid] & (CtrlInput.POS | CtrlInput.VEL | CtrlInput.FF)) != 0 and (sat_dc & 2) == 0:
          dVdl = math.safe_div(-gainprm[4] * R0, K)
          dVdw = math.safe_div(-gainprm[6] * R0, K) + K

        if te > 0.0:
          # stateful current with actearly, zero under dimax
          if actuator_actearly[actid] and (sat_dc & 4) == 0:
            s = 1.0 - wp.exp(-h / te)
            bias_len += math.safe_div(K * dVdl * s, R_dc) * sech2_dc
            bias_vel += math.safe_div(K * (dVdw - K) * s, R_dc) * sech2_dc
        else:
          if dVdl != 0.0:
            bias_len += math.safe_div(K * dVdl, R_dc) * sech2_dc
          if dVdw != 0.0:
            bias_vel += math.safe_div(K * dVdw, R_dc) * sech2_dc

      sigma1 = dynprm[6]
      if sigma1 > 0.0:
        bias_vel -= sigma1

    if gain_len != 0.0 or gain_vel != 0.0:
      u_val = float(0.0)
      if actuator_dyntype[actid] != DynType.NONE:
        act_adr = actuator_actadr[actid] + actuator_actnum[actid] - 1
        if actuator_actearly[actid]:
          u_val = next_act(
            h,
            actuator_dyntype[actid],
            dynprm,
            actuator_actrange[worldid % actuator_actrange.shape[0], actid],
            act_in[worldid, act_adr],
            act_dot_in[worldid, act_adr],
            1.0,
            actuator_actlimited[actid],
          )
        else:
          u_val = act_in[worldid, act_adr]
      else:
        cadr = actuator_ctrladr[actid]
        if cadr >= 0:
          u_val = util_misc.clamp_ctrl(
            actuator_ctrllimited,
            actuator_ctrlrange,
            ctrl_in,
            worldid,
            cadr,
            opt_disableflags & DisableBit.CLAMPCTRL,
          )
      bias_len += gain_len * u_val
      bias_vel += gain_vel * u_val

    gp = wp.max(0.0, -bias_len)
    gv = wp.max(0.0, -bias_vel)
    if gp == 0.0 and gv == 0.0:
      efm_as_out[worldid, actid] = 0.0
      return

    # DC motor: electrical force clamping handled above, mechanical terms are unclamped
    if actuator_forcelimited[actid] and gaintype != GainType.DCMOTOR and biastype != BiasType.DCMOTOR:
      force = actuator_force_in[worldid, actid]
      forcerange = actuator_forcerange[worldid % actuator_forcerange.shape[0], actid]
      if force <= forcerange[0] or force >= forcerange[1]:
        efm_as_out[worldid, actid] = 0.0
        return

    if (
      gaintype != GainType.DCMOTOR
      and biastype != BiasType.DCMOTOR
      and _tendon_actfrc_clamped(
        opt_disableactuator,
        tendon_actfrclimited,
        tendon_actfrcrange,
        actuator_trntype,
        actuator_biastype,
        actuator_actadr,
        actuator_trnid,
        actuator_dynprm,
        actuator_gainprm,
        actuator_biasprm,
        actuator_group,
        act_in,
        act_dot_in,
        actuator_length_in,
        actuator_force_in,
        worldid,
        actid,
      )
    ):
      efm_as_out[worldid, actid] = 0.0
      return

    # skip if joint total actuator force is clamped by actfrcrange
    # (keeping tendon/site actuator contributions on this dof is an approximation)
    if _jnt_actfrc_clamped(
      jnt_dofadr,
      jnt_actfrclimited,
      jnt_actfrcrange,
      actuator_trntype,
      actuator_trnid,
      qfrc_actuator_in,
      worldid,
      actid,
    ):
      efm_as_out[worldid, actid] = 0.0
      return

    if wp.static(flg_efficiency):
      eta = actuator_efficiency[worldid % actuator_efficiency.shape[0], actid]
      if eta[0] < 1.0 or eta[1] < 1.0:
        scale = 1.0 - support.actuator_efficiency_mu(eta)[1]
        gp *= scale
        gv *= scale

    as_val = h * h * gp + h * gv
    ak_val = h * gp
    efm_as_out[worldid, actid] = as_val

    if gp > 0.0:
      ckv = ak_val * actuator_velocity_in[worldid, actid]
      rowadr = moment_rowadr_in[worldid, actid]
      rownnz = moment_rownnz_in[worldid, actid]
      for j in range(rownnz):
        sparseid = rowadr + j
        col = moment_colind_in[worldid, sparseid]
        val = actuator_moment_in[worldid, sparseid]
        wp.atomic_sub(efm_ca_out, worldid, col, ckv * val)

  return kernel


@wp.kernel
def _eff_init_sdiag(
  # Model:
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  efm_diag_in: wp.array2d[float],
  # Data out:
  qH_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  diag_elem = M_rowadr[dofid] + M_rownnz[dofid] - 1
  qH_out[worldid, diag_elem] += efm_diag_in[worldid, dofid]


@cache_kernel
def _eff_add_tendon_qH_diag(max_ten_J_rownnz: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    ten_J_in: wp.array2d[float],
    efm_ts_in: wp.array2d[float],
    # Data out:
    qH_out: wp.array2d[float],
  ):
    worldid, t = wp.tid()
    ts = efm_ts_in[worldid, t]
    if ts == 0.0:
      return
    rowadr = ten_J_rowadr[t]
    rownnz = ten_J_rownnz[t]
    for j in range(rownnz):
      sparseid = rowadr + j
      dof = ten_J_colind[sparseid]
      val = ten_J_in[worldid, sparseid]
      term = ts * val * val
      diag_elem = M_rowadr[dof] + M_rownnz[dof] - 1
      wp.atomic_add(qH_out, worldid, diag_elem, term)

  return kernel


@cache_kernel
def _eff_add_actuator_qH_diag(nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    efm_as_in: wp.array2d[float],
    # Data out:
    qH_out: wp.array2d[float],
  ):
    worldid, a = wp.tid()
    as_val = efm_as_in[worldid, a]
    if as_val == 0.0:
      return
    rowadr = moment_rowadr_in[worldid, a]
    rownnz = moment_rownnz_in[worldid, a]
    for j in range(rownnz):
      sparseid = rowadr + j
      dof = moment_colind_in[worldid, sparseid]
      val = actuator_moment_in[worldid, sparseid]
      term = as_val * val * val
      diag_elem = M_rowadr[dof] + M_rownnz[dof] - 1
      wp.atomic_add(qH_out, worldid, diag_elem, term)

  return kernel


@wp.kernel
def _eff_add_fluid_qH(
  # Data in:
  efm_fluid_in: wp.array2d[float],
  # Data out:
  qH_out: wp.array2d[float],
):
  worldid, madr = wp.tid()
  qH_out[worldid, madr] += efm_fluid_in[worldid, madr]


@cache_kernel
def _eff_mul_fluid(check_skip: bool):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    M_mulm_rowadr: wp.array[int],
    M_mulm_entry: wp.array[wp.uint64],
    # Data in:
    efm_fluid_in: wp.array2d[float],
    # In:
    vec_in: wp.array2d[float],
    skip_in: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return

    acc = float(0.0)
    start = M_mulm_rowadr[dofid]
    end = M_mulm_rowadr[dofid + 1]
    for k in range(start, end):
      col, madr = support.mul_m_indices(M_mulm_entry[k])
      acc += efm_fluid_in[worldid, madr] * vec_in[worldid, col]

    res_out[worldid, dofid] += acc

  return kernel


@cache_kernel
def _eff_mul_m(check_skip: bool, has_csr: bool):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    M_mulm_rowadr: wp.array[int],
    M_mulm_entry: wp.array[wp.uint64],
    # Data in:
    M_in: wp.array2d[float],
    efm_diag_in: wp.array2d[float],
    efm_K_val_in: wp.array2d[float],
    # In:
    vec_in: wp.array2d[float],
    skip_in: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return
    acc = float(0.0)
    start = M_mulm_rowadr[dofid]
    end = M_mulm_rowadr[dofid + 1]
    for k in range(start, end):
      col, madr = support.mul_m_indices(M_mulm_entry[k])
      acc += M_in[worldid, madr] * vec_in[worldid, col]
    # Accumulate efm_diag + efm_K separately before adding to M * vec to preserve float32 accuracy.
    s = efm_diag_in[worldid, dofid] * vec_in[worldid, dofid]
    if wp.static(has_csr):
      rownnz = efm_K_rownnz[dofid]
      if rownnz > 0:
        rowadr = efm_K_rowadr[dofid]
        for j in range(rownnz):
          adr = rowadr + j
          col = efm_K_colind[adr]
          s += efm_K_val_in[worldid, adr] * vec_in[worldid, col]
    res_out[worldid, dofid] = acc + s

  return kernel


@cache_kernel
def _eff_mul_add_tendon(check_skip: bool, max_ten_J_rownnz: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    # Data in:
    ten_J_in: wp.array2d[float],
    efm_ts_in: wp.array2d[float],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, t = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return

    s = efm_ts_in[worldid, t]
    if s == 0.0:
      return

    rowadr = ten_J_rowadr[t]
    rownnz = ten_J_rownnz[t]
    dot = float(0.0)
    for j in range(rownnz):
      sparseid = rowadr + j
      dot += ten_J_in[worldid, sparseid] * vec_in[worldid, ten_J_colind[sparseid]]
    dot *= s
    for j in range(rownnz):
      sparseid = rowadr + j
      wp.atomic_add(res_out, worldid, ten_J_colind[sparseid], dot * ten_J_in[worldid, sparseid])

  return kernel


@cache_kernel
def _eff_mul_add_actuator(check_skip: bool, nv: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    efm_as_in: wp.array2d[float],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, a = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return

    s = efm_as_in[worldid, a]
    if s == 0.0:
      return

    rowadr = moment_rowadr_in[worldid, a]
    rownnz = moment_rownnz_in[worldid, a]
    dot = float(0.0)
    for j in range(rownnz):
      sparseid = rowadr + j
      dot += actuator_moment_in[worldid, sparseid] * vec_in[worldid, moment_colind_in[worldid, sparseid]]
    dot *= s
    for j in range(rownnz):
      sparseid = rowadr + j
      wp.atomic_add(res_out, worldid, moment_colind_in[worldid, sparseid], dot * actuator_moment_in[worldid, sparseid])

  return kernel


@wp.kernel
def _eff_rhs(
  # Model:
  opt_enableflags: int,
  dof_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  qfrc_smooth_in: wp.array2d[float],
  efm_c_in: wp.array2d[float],
  efm_ca_in: wp.array2d[float],
  # Out:
  rhs_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if (opt_enableflags & EnableBit.SLEEP) and tree_awake_in[worldid, dof_treeid[dofid]] == 0:
    rhs_out[worldid, dofid] = 0.0
    return
  rhs_out[worldid, dofid] = qfrc_smooth_in[worldid, dofid] + efm_c_in[worldid, dofid] + efm_ca_in[worldid, dofid]


@wp.func
def _find_csr_col(rowadr: int, rownnz: int, target_col: int, colind: wp.array[int]) -> int:
  lo = rowadr
  hi = rowadr + rownnz - 1
  while lo <= hi:
    mid = (lo + hi) // 2
    c = colind[mid]
    if c == target_col:
      return mid
    elif c < target_col:
      lo = mid + 1
    else:
      hi = mid - 1
  return -1


@cache_kernel
def _eff_flex_stretch_stiff_vert(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_vertflexid: wp.array[int],
    flex_simple: wp.array[bool],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flexvert_hessian_in: wp.array2d[vec6],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    worldid, vertid = wp.tid()

    f = flex_vertflexid[vertid]
    if f < 0 or flex_interp[f] != 0 or flex_rigid[f] or flex_dim[f] < 2:
      return
    if not wp.static(general_csr) and not flex_simple[f]:
      return

    stiffness_adr = flex_stiffnessadr[f]
    if stiffness_adr < 0 or flex_stiffness[stiffness_adr] == 0.0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    if scale == 0.0:
      return

    raw_bi = flex_vertbodyid[vertid]
    if raw_bi < 0:
      return
    bi = body_weldid[raw_bi]

    if wp.static(general_csr):
      if body_dofnum[bi] == 0:
        return
      h = flexvert_hessian_in[worldid, vertid]
      world_blk = scale * wp.mat33(h[0], h[1], h[2], h[1], h[3], h[4], h[2], h[4], h[5])
      pt_i = flexvert_xpos_in[worldid, vertid]
      _scatter_flex_block_gen(
        body_rootid,
        body_dofnum,
        body_dofadr,
        dof_parentid,
        efm_K_rownnz,
        efm_K_rowadr,
        efm_K_colind,
        subtree_com_in,
        cdof_in,
        worldid,
        bi,
        bi,
        pt_i,
        pt_i,
        world_blk,
        efm_K_val_out,
      )
    else:
      if body_dofnum[bi] != 3:
        return
      dof_i = body_dofadr[bi]
      if efm_K_rownnz[dof_i] == 0:
        return

      h = flexvert_hessian_in[worldid, vertid]
      block = wp.mat33(h[0], h[1], h[2], h[1], h[3], h[4], h[2], h[4], h[5])
      R_bi = math.quat_to_mat(xquat_in[worldid, bi])
      blkd = scale * (wp.transpose(R_bi) * block * R_bi)

      for r in range(3):
        row = dof_i + r
        idx = _find_csr_col(efm_K_rowadr[row], efm_K_rownnz[row], dof_i, efm_K_colind)
        if idx >= 0:
          for c in range(3):
            wp.atomic_add(efm_K_val_out, worldid, idx + c, blkd[r, c])

  return kernel


@cache_kernel
def _eff_flex_stretch_stiff_edge(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_edgeflexid: wp.array[int],
    flex_simple: wp.array[bool],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flexedge_hessian_in: wp.array2d[wp.mat33],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    worldid, edgeid, side = wp.tid()

    f = flex_edgeflexid[edgeid]
    if f < 0 or flex_interp[f] != 0 or flex_rigid[f] or flex_dim[f] < 2:
      return
    if not wp.static(general_csr) and not flex_simple[f]:
      return

    stiffness_adr = flex_stiffnessadr[f]
    if stiffness_adr < 0 or flex_stiffness[stiffness_adr] == 0.0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    if scale == 0.0:
      return

    va = flex_vertadr[f]
    edge = flex_edge[edgeid]
    gvi = va + edge[side]
    gvj = va + edge[1 - side]

    raw_bi = flex_vertbodyid[gvi]
    raw_bj = flex_vertbodyid[gvj]
    if raw_bi < 0 or raw_bj < 0:
      return
    bi = body_weldid[raw_bi]
    bj = body_weldid[raw_bj]

    if wp.static(general_csr):
      if body_dofnum[bi] == 0 or body_dofnum[bj] == 0:
        return
      h = flexedge_hessian_in[worldid, edgeid]
      world_blk = scale * (wp.transpose(h) if side == 1 else h)
      _scatter_flex_block_gen(
        body_rootid,
        body_dofnum,
        body_dofadr,
        dof_parentid,
        efm_K_rownnz,
        efm_K_rowadr,
        efm_K_colind,
        subtree_com_in,
        cdof_in,
        worldid,
        bi,
        bj,
        flexvert_xpos_in[worldid, gvi],
        flexvert_xpos_in[worldid, gvj],
        world_blk,
        efm_K_val_out,
      )
    else:
      if body_dofnum[bi] != 3 or body_dofnum[bj] != 3:
        return

      dof_i = body_dofadr[bi]
      dof_j = body_dofadr[bj]
      if efm_K_rownnz[dof_i] == 0:
        return

      h = flexedge_hessian_in[worldid, edgeid]
      block = wp.transpose(h) if side == 1 else h
      blkd = scale * (wp.transpose(math.quat_to_mat(xquat_in[worldid, bi])) * block * math.quat_to_mat(xquat_in[worldid, bj]))

      for r in range(3):
        row = dof_i + r
        idx = _find_csr_col(efm_K_rowadr[row], efm_K_rownnz[row], dof_j, efm_K_colind)
        if idx >= 0:
          for c in range(3):
            wp.atomic_add(efm_K_val_out, worldid, idx + c, blkd[r, c])

  return kernel


@cache_kernel
def _eff_flex_bend_stiff(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edge: wp.array[wp.vec2i],
    flex_edgeflap: wp.array[wp.vec2i],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_elemflexid: wp.array[int],
    flex_simple: wp.array[bool],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    worldid, elemid = wp.tid()

    f = flex_elemflexid[elemid]
    if f < 0 or flex_interp[f] != 0 or flex_rigid[f] or flex_dim[f] != 2:
      return
    if not wp.static(general_csr) and not flex_simple[f]:
      return

    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    if scale == 0.0:
      return

    local_t = elemid - flex_elemadr[f]
    m_off = bendingadr + flex_edgenum[f] + SHELL_BEND_SIZE * local_t
    M0 = flex_bending[m_off + 0]
    M1 = flex_bending[m_off + 1]
    M2 = flex_bending[m_off + 2]
    M3 = flex_bending[m_off + 3]
    M4 = flex_bending[m_off + 4]
    M5 = flex_bending[m_off + 5]
    if M0 == 0.0 and M1 == 0.0 and M2 == 0.0 and M3 == 0.0 and M4 == 0.0 and M5 == 0.0:
      return

    ed_base = flex_elemdataadr[f] + 3 * local_t
    ee_base = flex_elemedgeadr[f] + 3 * local_t
    elem = wp.vec3i(flex_elem[ed_base + 0], flex_elem[ed_base + 1], flex_elem[ed_base + 2])
    eedge = wp.vec3i(
      flex_elemedge[ee_base + 0],
      flex_elemedge[ee_base + 1],
      flex_elemedge[ee_base + 2],
    )
    edgeadr = flex_edgeadr[f]
    np_, patch = passive.shell_bend_patch(flex_edgeflap, elem, eedge, edgeadr)

    vbase = flex_vertadr[f]
    vpos = mat63()
    for p in range(6):
      if p < np_:
        vpos[p] = flexvert_xpos_in[worldid, vbase + patch[p]]

    ei0 = edgeadr + eedge[0]
    ei1 = edgeadr + eedge[1]
    ei2 = edgeadr + eedge[2]
    ok0, _th0, G0 = passive.shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei0], flex_edgeflap[ei0], elem[0])
    ok1, _th1, G1 = passive.shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei1], flex_edgeflap[ei1], elem[1])
    ok2, _th2, G2 = passive.shell_bend_edge_grad(vpos, np_, patch, flex_edge[ei2], flex_edgeflap[ei2], elem[2])
    if not ok0 and not ok1 and not ok2:
      return

    MG0 = mat63()
    MG1 = mat63()
    MG2 = mat63()
    for p in range(6):
      if p < np_:
        g0 = G0[p]
        g1 = G1[p]
        g2 = G2[p]
        MG0[p] = M0 * g0 + M1 * g1 + M2 * g2
        MG1[p] = M1 * g0 + M3 * g1 + M4 * g2
        MG2[p] = M2 * g0 + M4 * g1 + M5 * g2

    if wp.static(general_csr):
      bodies = vec6i(0, 0, 0, 0, 0, 0)
      for p in range(6):
        if p < np_:
          raw_bp = flex_vertbodyid[vbase + patch[p]]
          if raw_bp >= 0:
            bp = body_weldid[raw_bp]
            if body_dofnum[bp] > 0:
              bodies[p] = bp
      for i in range(6):
        if i < np_:
          bi = bodies[i]
          if bi > 0:
            pt_i = vpos[i]
            for j in range(6):
              if j < np_:
                bj = bodies[j]
                if bj > 0:
                  world_blk = scale * (wp.outer(G0[i], MG0[j]) + wp.outer(G1[i], MG1[j]) + wp.outer(G2[i], MG2[j]))
                  _scatter_flex_block_gen(
                    body_rootid,
                    body_dofnum,
                    body_dofadr,
                    dof_parentid,
                    efm_K_rownnz,
                    efm_K_rowadr,
                    efm_K_colind,
                    subtree_com_in,
                    cdof_in,
                    worldid,
                    bi,
                    bj,
                    pt_i,
                    vpos[j],
                    world_blk,
                    efm_K_val_out,
                  )
    else:
      dofs = vec6i(-1, -1, -1, -1, -1, -1)
      bodies = vec6i(-1, -1, -1, -1, -1, -1)
      for p in range(6):
        if p < np_:
          raw_bp = flex_vertbodyid[vbase + patch[p]]
          if raw_bp >= 0:
            bp = body_weldid[raw_bp]
            bodies[p] = bp
            if body_dofnum[bp] == 3:
              dofs[p] = body_dofadr[bp]

      for i in range(6):
        if i < np_:
          dof_i = dofs[i]
          if dof_i >= 0 and efm_K_rownnz[dof_i] > 0:
            bi = bodies[i]
            R_bi_T = wp.transpose(math.quat_to_mat(xquat_in[worldid, bi]))
            for j in range(6):
              if j < np_:
                dof_j = dofs[j]
                if dof_j >= 0:
                  block = scale * (wp.outer(G0[i], MG0[j]) + wp.outer(G1[i], MG1[j]) + wp.outer(G2[i], MG2[j]))
                  blkd = R_bi_T * block * math.quat_to_mat(xquat_in[worldid, bodies[j]])
                  for r in range(3):
                    row = dof_i + r
                    idx = _find_csr_col(efm_K_rowadr[row], efm_K_rownnz[row], dof_j, efm_K_colind)
                    if idx >= 0:
                      for c in range(3):
                        wp.atomic_add(efm_K_val_out, worldid, idx + c, blkd[r, c])

  return kernel


@cache_kernel
def _eff_flex_cage_stretch_stiff(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_edgeequality: wp.array[int],
    flex_rigid: wp.array[bool],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_simple: wp.array[bool],
    flex_cageelemadr: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedgelen0: wp.array[float],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    worldid, cageelemid = wp.tid()

    f = flex_cageelemflexid[cageelemid]
    if f < 0 or flex_interp[f] >= 0 or flex_rigid[f] or flex_edgeequality[f] == 3:
      return
    if not wp.static(general_csr) and not flex_simple[f]:
      return

    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return
    local_t = cageelemid - flex_cageelemadr[f]
    stiffness_adr = stiffness_adr_base + 21 * local_t
    if flex_stiffness[stiffness_adr] == 0.0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    if scale == 0.0:
      return

    elem = flex_cageelem[cageelemid]
    te = flex_cageelemedge[cageelemid]
    nbase = flex_nodeadr[f]
    padr = flex_plasticadr[f] + 3 * local_t if (flex_plasticadr[f] >= 0 and (flex_plasticmode[f] & 2) != 0) else -1

    vert_xpos = mat43()
    for v in range(3):
      vert_xpos[v] = flexnode_xpos_in[worldid, nbase + elem[v]]

    edgevec, metric, tension = passive.cage_stretch_stiffness(
      flex_stiffness,
      flex_cageedgelen0,
      plastic_in,
      vert_xpos,
      te,
      worldid,
      stiffness_adr,
      flex_cageedgeadr[f],
      padr,
    )

    if wp.static(general_csr):
      bodies = wp.vec3i(0, 0, 0)
      for p in range(3):
        raw_bp = flex_nodebodyid[nbase + elem[p]]
        if raw_bp >= 0:
          bp = body_weldid[raw_bp]
          if body_dofnum[bp] > 0:
            bodies[p] = bp
      for i in range(3):
        bi = bodies[i]
        if bi > 0:
          pt_i = vert_xpos[i]
          for j in range(3):
            bj = bodies[j]
            if bj > 0:
              world_blk = passive.stretch_stiffness_block(metric, tension, edgevec, 2, i, j, scale)
              _scatter_flex_block_gen(
                body_rootid,
                body_dofnum,
                body_dofadr,
                dof_parentid,
                efm_K_rownnz,
                efm_K_rowadr,
                efm_K_colind,
                subtree_com_in,
                cdof_in,
                worldid,
                bi,
                bj,
                pt_i,
                vert_xpos[j],
                world_blk,
                efm_K_val_out,
              )
    else:
      dofs = wp.vec3i(-1, -1, -1)
      bodies = wp.vec3i(-1, -1, -1)
      for p in range(3):
        raw_bp = flex_nodebodyid[nbase + elem[p]]
        if raw_bp >= 0:
          bp = body_weldid[raw_bp]
          bodies[p] = bp
          if body_dofnum[bp] == 3:
            dofs[p] = body_dofadr[bp]

      for i in range(3):
        dof_i = dofs[i]
        if dof_i >= 0 and efm_K_rownnz[dof_i] > 0:
          bi = bodies[i]
          R_bi_T = wp.transpose(math.quat_to_mat(xquat_in[worldid, bi]))
          for j in range(3):
            dof_j = dofs[j]
            if dof_j >= 0:
              block = passive.stretch_stiffness_block(metric, tension, edgevec, 2, i, j, scale)
              blkd = R_bi_T * block * math.quat_to_mat(xquat_in[worldid, bodies[j]])
              for r in range(3):
                row = dof_i + r
                idx = _find_csr_col(efm_K_rowadr[row], efm_K_rownnz[row], dof_j, efm_K_colind)
                if idx >= 0:
                  for c in range(3):
                    wp.atomic_add(efm_K_val_out, worldid, idx + c, blkd[r, c])

  return kernel


@cache_kernel
def _eff_flex_cage_bend_stiff(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_simple: wp.array[bool],
    flex_cageelemadr: wp.array[int],
    flex_cageedgeadr: wp.array[int],
    flex_cageedgenum: wp.array[int],
    flex_cageelem: wp.array[wp.vec3i],
    flex_cageelemedge: wp.array[wp.vec3i],
    flex_cageedge: wp.array[wp.vec2i],
    flex_cageedgeflap: wp.array[wp.vec2i],
    flex_cageelemflexid: wp.array[int],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    worldid, cageelemid = wp.tid()

    f = flex_cageelemflexid[cageelemid]
    if f < 0 or flex_interp[f] >= 0 or flex_rigid[f]:
      return
    if not wp.static(general_csr) and not flex_simple[f]:
      return

    bendingadr = flex_bendingadr[f]
    if bendingadr < 0:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    scale = s1 + s2 * wp.max(0.0, flex_damping[f])
    if scale == 0.0:
      return

    local_t = cageelemid - flex_cageelemadr[f]
    m_off = bendingadr + flex_cageedgenum[f] + SHELL_BEND_SIZE * local_t
    M0 = flex_bending[m_off + 0]
    M1 = flex_bending[m_off + 1]
    M2 = flex_bending[m_off + 2]
    M3 = flex_bending[m_off + 3]
    M4 = flex_bending[m_off + 4]
    M5 = flex_bending[m_off + 5]
    if M0 == 0.0 and M1 == 0.0 and M2 == 0.0 and M3 == 0.0 and M4 == 0.0 and M5 == 0.0:
      return

    elem = flex_cageelem[cageelemid]
    eedge = flex_cageelemedge[cageelemid]
    edgeadr = flex_cageedgeadr[f]
    np_, patch = passive.shell_bend_patch(flex_cageedgeflap, elem, eedge, edgeadr)

    nbase = flex_nodeadr[f]
    vpos = mat63()
    for p in range(6):
      if p < np_:
        vpos[p] = flexnode_xpos_in[worldid, nbase + patch[p]]

    ei0 = edgeadr + eedge[0]
    ei1 = edgeadr + eedge[1]
    ei2 = edgeadr + eedge[2]
    ok0, _th0, G0 = passive.shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei0], flex_cageedgeflap[ei0], elem[0])
    ok1, _th1, G1 = passive.shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei1], flex_cageedgeflap[ei1], elem[1])
    ok2, _th2, G2 = passive.shell_bend_edge_grad(vpos, np_, patch, flex_cageedge[ei2], flex_cageedgeflap[ei2], elem[2])
    if not ok0 and not ok1 and not ok2:
      return

    MG0 = mat63()
    MG1 = mat63()
    MG2 = mat63()
    for p in range(6):
      if p < np_:
        g0 = G0[p]
        g1 = G1[p]
        g2 = G2[p]
        MG0[p] = M0 * g0 + M1 * g1 + M2 * g2
        MG1[p] = M1 * g0 + M3 * g1 + M4 * g2
        MG2[p] = M2 * g0 + M4 * g1 + M5 * g2

    if wp.static(general_csr):
      bodies = vec6i(0, 0, 0, 0, 0, 0)
      for p in range(6):
        if p < np_:
          raw_bp = flex_nodebodyid[nbase + patch[p]]
          if raw_bp >= 0:
            bp = body_weldid[raw_bp]
            if body_dofnum[bp] > 0:
              bodies[p] = bp
      for i in range(6):
        if i < np_:
          bi = bodies[i]
          if bi > 0:
            pt_i = vpos[i]
            for j in range(6):
              if j < np_:
                bj = bodies[j]
                if bj > 0:
                  world_blk = scale * (wp.outer(G0[i], MG0[j]) + wp.outer(G1[i], MG1[j]) + wp.outer(G2[i], MG2[j]))
                  _scatter_flex_block_gen(
                    body_rootid,
                    body_dofnum,
                    body_dofadr,
                    dof_parentid,
                    efm_K_rownnz,
                    efm_K_rowadr,
                    efm_K_colind,
                    subtree_com_in,
                    cdof_in,
                    worldid,
                    bi,
                    bj,
                    pt_i,
                    vpos[j],
                    world_blk,
                    efm_K_val_out,
                  )
    else:
      dofs = vec6i(-1, -1, -1, -1, -1, -1)
      bodies = vec6i(-1, -1, -1, -1, -1, -1)
      for p in range(6):
        if p < np_:
          raw_bp = flex_nodebodyid[nbase + patch[p]]
          if raw_bp >= 0:
            bp = body_weldid[raw_bp]
            bodies[p] = bp
            if body_dofnum[bp] == 3:
              dofs[p] = body_dofadr[bp]

      for i in range(6):
        if i < np_:
          dof_i = dofs[i]
          if dof_i >= 0 and efm_K_rownnz[dof_i] > 0:
            bi = bodies[i]
            R_bi_T = wp.transpose(math.quat_to_mat(xquat_in[worldid, bi]))
            for j in range(6):
              if j < np_:
                dof_j = dofs[j]
                if dof_j >= 0:
                  block = scale * (wp.outer(G0[i], MG0[j]) + wp.outer(G1[i], MG1[j]) + wp.outer(G2[i], MG2[j]))
                  blkd = R_bi_T * block * math.quat_to_mat(xquat_in[worldid, bodies[j]])
                  for r in range(3):
                    row = dof_i + r
                    idx = _find_csr_col(efm_K_rowadr[row], efm_K_rownnz[row], dof_j, efm_K_colind)
                    if idx >= 0:
                      for c in range(3):
                        wp.atomic_add(efm_K_val_out, worldid, idx + c, blkd[r, c])

  return kernel


@cache_kernel
def _eff_flex_rod_stiff(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_plasticmode: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_simple: wp.array[bool],
    flex_rodhinge_map: wp.array[wp.vec2i],
    flex_rod_is_chain: wp.array[bool],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_hingeadr: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_rod_chain_ok_in: wp.array2d[bool],
    flex_rodhinge_Wk_in: wp.array2d[wp.mat33],
    flex_rodhinge_Wd_in: wp.array2d[wp.mat33],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    """Adds the rod hinge stiffness J'(h^2 Wk + h damping Wd)J into efm_K_val."""
    worldid, hingeid = wp.tid()
    mapping = flex_rodhinge_map[hingeid]
    f = mapping[0]
    adr = mapping[1]
    if not wp.static(general_csr) and not flex_simple[f]:
      return

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    sd = s2 * wp.max(0.0, flex_damping[f])
    if s1 == 0.0 and sd == 0.0:
      return

    h_idx = hingeid - flex_rod_hingeadr[f]
    ok, verts, J0, J1, J2, J3, _, Wk, Wd = rod_stencil(
      flex_vertnum,
      flex_edgenum,
      flex_plasticadr,
      flex_plasticmode,
      flex_bending,
      flex_rod_has_twist,
      plastic_in,
      flexvert_xpos_in,
      worldid,
      f,
      h_idx,
      flex_vertadr[f],
      adr,
    )
    if not ok:
      return
    ok_chain = bool(False)
    if verts[3] < 0 and flex_rod_is_chain[f] and flex_rod_chain_ok_in[worldid, f]:
      ok_chain = bool(True)
      hidx = flex_rod_hingeadr[f] + (adr - flex_bendingadr[f] - 1) // ROD_HINGE_SIZE
      Wk = _rod_pad44(flex_rodhinge_Wk_in[worldid, hidx])
      Wd = _rod_pad44(flex_rodhinge_Wd_in[worldid, hidx])
    W = s1 * Wk + sd * Wd
    nvert = 3 if verts[3] < 0 else 4

    j_psi = mat43()
    wt = float(0.0)
    if verts[3] < 0 and ok_chain:
      wt_cand = (s1 + sd) * 2.0 * flex_bending[adr + 8]
      if wt_cand > 0.0:
        x0 = flexvert_xpos_in[worldid, verts[0]]
        x1 = flexvert_xpos_in[worldid, verts[1]]
        x2 = flexvert_xpos_in[worldid, verts[2]]
        ok_kb, kb_t, _A0_t, _A1_t = _rod_hinge(x0, x1, x2)
        l0 = wp.length(x1 - x0)
        l1 = wp.length(x2 - x1)
        if ok_kb and l0 >= MJ_MINVAL and l1 >= MJ_MINVAL:
          inv0 = 0.5 / l0
          inv1 = 0.5 / l1
          j_psi[0] = -inv0 * kb_t
          j_psi[1] = (inv0 - inv1) * kb_t
          j_psi[2] = inv1 * kb_t
          wt = wt_cand

    if wp.static(general_csr):
      bodies = wp.vec4i(0, 0, 0, 0)
      for i in range(nvert):
        bodyid = flex_vertbodyid[verts[i]]
        if bodyid >= 0:
          bi = body_weldid[bodyid]
          if body_dofnum[bi] > 0:
            bodies[i] = bi
      for i in range(nvert):
        bi = bodies[i]
        if bi > 0:
          JiT_W = wp.transpose(rod_stencil_jacobian(J0, J1, J2, J3, i)) * W
          pt_i = flexvert_xpos_in[worldid, verts[i]]
          for j in range(nvert):
            bj = bodies[j]
            if bj > 0:
              world_blk = JiT_W * rod_stencil_jacobian(J0, J1, J2, J3, j)
              if wt > 0.0:
                world_blk += wt * wp.outer(j_psi[i], j_psi[j])
              _scatter_flex_block_gen(
                body_rootid,
                body_dofnum,
                body_dofadr,
                dof_parentid,
                efm_K_rownnz,
                efm_K_rowadr,
                efm_K_colind,
                subtree_com_in,
                cdof_in,
                worldid,
                bi,
                bj,
                pt_i,
                flexvert_xpos_in[worldid, verts[j]],
                world_blk,
                efm_K_val_out,
              )
    else:
      dofs = wp.vec4i(-1)
      bodies = wp.vec4i(-1)
      for i in range(nvert):
        bodyid = flex_vertbodyid[verts[i]]
        if bodyid >= 0:
          bi = body_weldid[bodyid]
          bodies[i] = bi
          if body_dofnum[bi] == 3:
            dofs[i] = body_dofadr[bi]

      for i in range(4):
        dof_i = dofs[i]
        if dof_i >= 0 and efm_K_rownnz[dof_i] > 0:
          JiT_W = wp.transpose(rod_stencil_jacobian(J0, J1, J2, J3, i)) * W
          R_bi_T = wp.transpose(math.quat_to_mat(xquat_in[worldid, bodies[i]]))
          for j in range(4):
            dof_j = dofs[j]
            if dof_j >= 0:
              world_blk = JiT_W * rod_stencil_jacobian(J0, J1, J2, J3, j)
              if wt > 0.0:
                world_blk += wt * wp.outer(j_psi[i], j_psi[j])
              blkd = R_bi_T * world_blk * math.quat_to_mat(xquat_in[worldid, bodies[j]])
              for r in range(3):
                row = dof_i + r
                idx = _find_csr_col(efm_K_rowadr[row], efm_K_rownnz[row], dof_j, efm_K_colind)
                if idx >= 0:
                  for c in range(3):
                    wp.atomic_add(efm_K_val_out, worldid, idx + c, blkd[r, c])

  return kernel


@wp.func
def _unpack_interp_cell(
  # Model:
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_stiffnessadr: wp.array[int],
  flex_stiffness: wp.array[float],
  # In:
  mapping: wp.vec4i,
) -> tuple[int, int, int, int, int]:
  """Unpacks volumetric interpolated flex cell metadata; returns k_base = -1 when inactive."""
  f = mapping[0]
  order = flex_interp[f]
  if order <= 0:
    return 0, 0, 0, 0, -1
  stiffness_adr_base = flex_stiffnessadr[f]
  if stiffness_adr_base < 0:
    return 0, 0, 0, 0, -1
  npc = (order + 1) * (order + 1) * (order + 1)
  ndof_cell = 3 * npc
  cellnum = flex_cellnum[f]
  cy = cellnum[1]
  cz = cellnum[2]
  cell_idx = mapping[1] * cy * cz + mapping[2] * cz + mapping[3]
  k_base = stiffness_adr_base + cell_idx * ndof_cell * ndof_cell
  if flex_stiffness[k_base] == 0.0:
    return 0, 0, 0, 0, -1
  return order, npc, cy, cz, k_base


@wp.kernel
def _eff_flex_interp_cell_quat(
  # Model:
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_stiffnessadr: wp.array[int],
  flex_node0: wp.array[wp.vec3],
  flex_stiffness: wp.array[float],
  flex_cell_map: wp.array[wp.vec4i],
  # Data in:
  flexnode_xpos_in: wp.array2d[wp.vec3],
  # Out:
  cell_quat_out: wp.array2d[wp.quat],
):
  """Precomputes corotational cell quaternions once per interpolated flex cell."""
  worldid, cellid = wp.tid()
  mapping = flex_cell_map[cellid]
  order, _, cy, cz, k_base = _unpack_interp_cell(flex_interp, flex_cellnum, flex_stiffnessadr, flex_stiffness, mapping)
  if k_base < 0:
    return

  f = mapping[0]
  nstart = flex_nodeadr[f]
  ny_g = cy * order + 1
  nz_g = cz * order + 1
  cell_quat_out[worldid, cellid] = support.compute_interp_cell_quat(
    flex_node0, flexnode_xpos_in, order, mapping[1], mapping[2], mapping[3], cy, cz, ny_g, nz_g, nstart, worldid
  )


@cache_kernel
def _eff_flex_interp_stiff(general_csr: bool, max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    flex_cell_map: wp.array[wp.vec4i],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    cell_quat_in: wp.array2d[wp.quat],
    # Data out:
    efm_K_val_out: wp.array2d[float],
  ):
    worldid, cellid, pairid = wp.tid()

    mapping = flex_cell_map[cellid]
    order, npc, cy, cz, k_base = _unpack_interp_cell(flex_interp, flex_cellnum, flex_stiffnessadr, flex_stiffness, mapping)
    if k_base < 0 or pairid >= npc * npc:
      return

    f = mapping[0]
    ci = mapping[1]
    cj = mapping[2]
    ck = mapping[3]

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else timestep * timestep
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else timestep
    iscale = -(s1 + s2 * wp.max(0.0, flex_damping[f]))
    if iscale == 0.0:
      return

    ndof_cell = 3 * npc
    nstart = flex_nodeadr[f]
    ny_g = cy * order + 1
    nz_g = cz * order + 1

    idx_i = pairid // npc
    idx_j = pairid - idx_i * npc
    op1 = order + 1
    li_i = idx_i // (op1 * op1)
    lj_i = (idx_i // op1) % op1
    lk_i = idx_i % op1
    node_i = nstart + (ci * order + li_i) * ny_g * nz_g + (cj * order + lj_i) * nz_g + (ck * order + lk_i)
    li_j = idx_j // (op1 * op1)
    lj_j = (idx_j // op1) % op1
    lk_j = idx_j % op1
    node_j = nstart + (ci * order + li_j) * ny_g * nz_g + (cj * order + lj_j) * nz_g + (ck * order + lk_j)

    raw_bi = flex_nodebodyid[node_i]
    raw_bj = flex_nodebodyid[node_j]
    if raw_bi < 0 or raw_bj < 0:
      return
    bi = body_weldid[raw_bi]
    bj = body_weldid[raw_bj]

    if wp.static(general_csr):
      if body_dofnum[bi] == 0 or body_dofnum[bj] == 0:
        return
    else:
      if body_dofnum[bi] != 3 or body_dofnum[bj] != 3:
        return

    R = wp.quat_to_matrix(cell_quat_in[worldid, cellid])
    RT = wp.transpose(R)

    K_ij = wp.mat33(0.0)
    for r in range(3):
      row_k = k_base + (3 * idx_i + r) * ndof_cell + 3 * idx_j
      K_ij[r, 0] = flex_stiffness[row_k]
      K_ij[r, 1] = flex_stiffness[row_k + 1]
      K_ij[r, 2] = flex_stiffness[row_k + 2]

    if wp.static(general_csr):
      world_blk = iscale * (R * K_ij * RT)
      _scatter_flex_block_gen(
        body_rootid,
        body_dofnum,
        body_dofadr,
        dof_parentid,
        efm_K_rownnz,
        efm_K_rowadr,
        efm_K_colind,
        subtree_com_in,
        cdof_in,
        worldid,
        bi,
        bj,
        flexnode_xpos_in[worldid, node_i],
        flexnode_xpos_in[worldid, node_j],
        world_blk,
        efm_K_val_out,
      )
    else:
      dof_i = body_dofadr[bi]
      dof_j = body_dofadr[bj]
      T_i_T = wp.transpose(math.quat_to_mat(xquat_in[worldid, bi])) * R
      T_j = RT * math.quat_to_mat(xquat_in[worldid, bj])
      blkd = iscale * (T_i_T * K_ij * T_j)
      for r in range(3):
        row = dof_i + r
        rowadr = efm_K_rowadr[row]
        rownnz = efm_K_rownnz[row]
        idx0 = _find_csr_col(rowadr, rownnz, dof_j, efm_K_colind)
        # Strictly increasing columns: dof_j at idx0 and dof_j+2 at idx0+2 implies contiguous.
        if idx0 >= 0 and idx0 + 2 < rowadr + rownnz and efm_K_colind[idx0 + 2] == dof_j + 2:
          for c in range(3):
            wp.atomic_add(efm_K_val_out, worldid, idx0 + c, blkd[r, c])
        else:
          for c in range(3):
            idx = idx0 if c == 0 else _find_csr_col(rowadr, rownnz, dof_j + c, efm_K_colind)
            if idx >= 0:
              wp.atomic_add(efm_K_val_out, worldid, idx, blkd[r, c])

  return kernel


@wp.kernel
def _eff_add_efmK_qH_diag(
  # Model:
  body_parentid: wp.array[int],
  body_weldid: wp.array[int],
  body_jntnum: wp.array[int],
  body_jntadr: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_simple: wp.array[int],
  jnt_type: wp.array[int],
  jnt_axis: wp.array2d[wp.vec3],
  dof_bodyid: wp.array[int],
  dof_treeid: wp.array[int],
  tree_dofnum: wp.array[int],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  efm_K_rownnz: wp.array[int],
  efm_K_rowadr: wp.array[int],
  efm_K_colind: wp.array[int],
  # Data in:
  efm_K_val_in: wp.array2d[float],
  # In:
  qH_eff_in: wp.array2d[float],
  # Out:
  qH_eff_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  rownnz = efm_K_rownnz[dofid]
  if rownnz <= 0 or tree_dofnum[dof_treeid[dofid]] != 3:
    return
  b = body_weldid[dof_bodyid[dofid]]
  b_dofadr = body_dofadr[b]
  if body_dofnum[b] != 3 or dofid < b_dofadr or dofid >= b_dofadr + 3:
    return
  is_simple = body_simple[b] == 2
  if not is_simple:
    if body_jntnum[b] == 3 and body_dofnum[body_weldid[body_parentid[b]]] == 0:
      jadr = body_jntadr[b]
      ax_w = worldid % jnt_axis.shape[0]
      is_simple = True
      for j in range(3):
        if jnt_type[jadr + j] != int(JointType.SLIDE):
          is_simple = False
        ax = jnt_axis[ax_w, jadr + j]
        for k in range(3):
          target = 1.0 if j == k else 0.0
          if wp.abs(ax[k] - target) > MJ_MINVAL:
            is_simple = False
  if not is_simple:
    return
  idx = _find_csr_col(efm_K_rowadr[dofid], rownnz, dofid, efm_K_colind)
  if idx >= 0:
    diag = M_rowadr[dofid] + M_rownnz[dofid] - 1
    qH_eff_out[worldid, diag] = qH_eff_in[worldid, diag] + efm_K_val_in[worldid, idx]


@wp.kernel
def _eff_chol_fill(
  # Model:
  efm_L_M_src: wp.array[int],
  efm_L_K_src: wp.array[int],
  # Data in:
  qH_in: wp.array2d[float],
  efm_K_val_in: wp.array2d[float],
  # Data out:
  efm_L_val_out: wp.array2d[float],
):
  worldid, idx = wp.tid()
  val = float(0.0)
  m_src = efm_L_M_src[idx]
  if m_src >= 0:
    val += qH_in[worldid, m_src]
  k_src = efm_L_K_src[idx]
  if k_src >= 0:
    val += efm_K_val_in[worldid, k_src]
  efm_L_val_out[worldid, idx] = val


@wp.kernel
def _eff_chol_factor(
  # Model:
  efm_L_rownnz: wp.array[int],
  efm_L_rowadr: wp.array[int],
  efm_L_colind: wp.array[int],
  efm_BT_adr: wp.array[int],
  efm_BT_row: wp.array[int],
  efm_BT_off: wp.array[int],
  efm_L_comp_adr: wp.array[int],
  # Data out:
  efm_L_val_out: wp.array2d[float],
):
  worldid, compid = wp.tid()
  c_start = efm_L_comp_adr[compid]
  c_end = efm_L_comp_adr[compid + 1]

  # Per-component maxdiag (differs from MuJoCo C global maxdiag) enables independent parallel
  # component factorization with scale-local pivot clamping.
  maxdiag = float(0.0)
  for r in range(3 * c_start, 3 * c_end):
    diag_r = efm_L_val_out[worldid, efm_L_rowadr[r] + efm_L_rownnz[r] - 1]
    maxdiag = wp.max(maxdiag, diag_r)
  mindiag = wp.max(MJ_MINVAL, 1.0e-12 * maxdiag)

  for p in range(c_end - 1, c_start - 1, -1):
    r0 = 3 * p
    ra0 = efm_L_rowadr[r0]
    ra1 = efm_L_rowadr[r0 + 1]
    ra2 = efm_L_rowadr[r0 + 2]
    nob = efm_L_rownnz[r0] - 1
    d00 = efm_L_val_out[worldid, ra0 + nob]
    d10 = efm_L_val_out[worldid, ra1 + nob]
    d11 = efm_L_val_out[worldid, ra1 + nob + 1]
    d20 = efm_L_val_out[worldid, ra2 + nob]
    d21 = efm_L_val_out[worldid, ra2 + nob + 1]
    d22 = efm_L_val_out[worldid, ra2 + nob + 2]
    for k in range(efm_BT_adr[p], efm_BT_adr[p + 1]):
      qrow = 3 * efm_BT_row[k]
      off = efm_BT_off[k]
      qa0 = efm_L_rowadr[qrow]
      qa1 = efm_L_rowadr[qrow + 1]
      qa2 = efm_L_rowadr[qrow + 2]
      l00 = efm_L_val_out[worldid, qa0 + off]
      l01 = efm_L_val_out[worldid, qa0 + off + 1]
      l02 = efm_L_val_out[worldid, qa0 + off + 2]
      l10 = efm_L_val_out[worldid, qa1 + off]
      l11 = efm_L_val_out[worldid, qa1 + off + 1]
      l12 = efm_L_val_out[worldid, qa1 + off + 2]
      l20 = efm_L_val_out[worldid, qa2 + off]
      l21 = efm_L_val_out[worldid, qa2 + off + 1]
      l22 = efm_L_val_out[worldid, qa2 + off + 2]
      if off > 0:
        if efm_L_colind[qa0] == efm_L_colind[ra0 + nob - off]:
          d = nob - off
          for i in range(off):
            y0 = efm_L_val_out[worldid, qa0 + i]
            y1 = efm_L_val_out[worldid, qa1 + i]
            y2 = efm_L_val_out[worldid, qa2 + i]
            efm_L_val_out[worldid, ra0 + d + i] -= l00 * y0 + l10 * y1 + l20 * y2
            efm_L_val_out[worldid, ra1 + d + i] -= l01 * y0 + l11 * y1 + l21 * y2
            efm_L_val_out[worldid, ra2 + d + i] -= l02 * y0 + l12 * y1 + l22 * y2
        else:
          # Both column lists are sorted with q's columns a subset of p's columns.
          ir = int(0)
          for ib in range(0, off, 3):
            col_q = efm_L_colind[qa0 + ib]
            while ir < nob and efm_L_colind[ra0 + ir] < col_q:
              ir += 3
            for s in range(3):
              y0 = efm_L_val_out[worldid, qa0 + ib + s]
              y1 = efm_L_val_out[worldid, qa1 + ib + s]
              y2 = efm_L_val_out[worldid, qa2 + ib + s]
              efm_L_val_out[worldid, ra0 + ir + s] -= l00 * y0 + l10 * y1 + l20 * y2
              efm_L_val_out[worldid, ra1 + ir + s] -= l01 * y0 + l11 * y1 + l21 * y2
              efm_L_val_out[worldid, ra2 + ir + s] -= l02 * y0 + l12 * y1 + l22 * y2
            ir += 3
      d00 -= l00 * l00 + l10 * l10 + l20 * l20
      d10 -= l01 * l00 + l11 * l10 + l21 * l20
      d20 -= l02 * l00 + l12 * l10 + l22 * l20
      d11 -= l01 * l01 + l11 * l11 + l21 * l21
      d21 -= l02 * l01 + l12 * l11 + l22 * l21
      d22 -= l02 * l02 + l12 * l12 + l22 * l22

    # Reverse 3x3 diagonal Cholesky in registers (a = 2, 1, 0).
    def2 = d22 < mindiag
    l22 = wp.sqrt(mindiag if def2 else d22)
    inv2 = 0.0 if def2 else 1.0 / l22
    l21 = 0.0 if def2 else d21 * inv2
    l20 = 0.0 if def2 else d20 * inv2

    d11 -= l21 * l21
    d10 -= l21 * l20
    def1 = d11 < mindiag
    l11 = wp.sqrt(mindiag if def1 else d11)
    inv1 = 0.0 if def1 else 1.0 / l11
    l10 = 0.0 if def1 else d10 * inv1

    d00 -= l20 * l20 + l10 * l10
    def0 = d00 < mindiag
    l00 = wp.sqrt(mindiag if def0 else d00)
    inv0 = 0.0 if def0 else 1.0 / l00

    efm_L_val_out[worldid, ra0 + nob] = l00
    efm_L_val_out[worldid, ra1 + nob] = l10
    efm_L_val_out[worldid, ra1 + nob + 1] = l11
    efm_L_val_out[worldid, ra2 + nob] = l20
    efm_L_val_out[worldid, ra2 + nob + 1] = l21
    efm_L_val_out[worldid, ra2 + nob + 2] = l22

    # Single-pass off-diagonal triangular solve across all nob columns.
    for i in range(nob):
      a0 = efm_L_val_out[worldid, ra0 + i]
      a1 = efm_L_val_out[worldid, ra1 + i]
      a2 = efm_L_val_out[worldid, ra2 + i]
      v2 = 0.0 if def2 else a2 * inv2
      v1 = 0.0 if def1 else (a1 - l21 * v2) * inv1
      v0 = 0.0 if def0 else (a0 - l20 * v2 - l10 * v1) * inv0
      efm_L_val_out[worldid, ra0 + i] = v0
      efm_L_val_out[worldid, ra1 + i] = v1
      efm_L_val_out[worldid, ra2 + i] = v2


@cache_kernel
def _eff_chol_solve(check_skip: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    efm_L_dofid: wp.array[int],
    efm_L_rownnz: wp.array[int],
    efm_L_rowadr: wp.array[int],
    efm_L_colind: wp.array[int],
    efm_L_comp_adr: wp.array[int],
    # Data in:
    efm_L_val_in: wp.array2d[float],
    # In:
    vec_in: wp.array2d[float],
    skip_in: wp.array[bool],
    # Out:
    chol_scratch_out: wp.array2d[float],
    res_out: wp.array2d[float],
  ):
    worldid, compid = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return
    c_start = efm_L_comp_adr[compid]
    c_end = efm_L_comp_adr[compid + 1]
    r_start = 3 * c_start
    r_end = 3 * c_end
    for r in range(r_start, r_end):
      chol_scratch_out[worldid, r] = vec_in[worldid, efm_L_dofid[r]]

    for p in range(c_end - 1, c_start - 1, -1):
      r0 = 3 * p
      nob = efm_L_rownnz[r0] - 1
      ra0 = efm_L_rowadr[r0]
      ra1 = efm_L_rowadr[r0 + 1]
      ra2 = efm_L_rowadr[r0 + 2]
      x2 = chol_scratch_out[worldid, r0 + 2] / efm_L_val_in[worldid, ra2 + nob + 2]
      x1 = (chol_scratch_out[worldid, r0 + 1] - efm_L_val_in[worldid, ra2 + nob + 1] * x2) / efm_L_val_in[
        worldid, ra1 + nob + 1
      ]
      x0 = (
        chol_scratch_out[worldid, r0] - efm_L_val_in[worldid, ra2 + nob] * x2 - efm_L_val_in[worldid, ra1 + nob] * x1
      ) / efm_L_val_in[worldid, ra0 + nob]
      chol_scratch_out[worldid, r0] = x0
      chol_scratch_out[worldid, r0 + 1] = x1
      chol_scratch_out[worldid, r0 + 2] = x2
      for j in range(0, nob, 3):
        c = efm_L_colind[ra0 + j]
        chol_scratch_out[worldid, c] -= (
          efm_L_val_in[worldid, ra0 + j] * x0 + efm_L_val_in[worldid, ra1 + j] * x1 + efm_L_val_in[worldid, ra2 + j] * x2
        )
        chol_scratch_out[worldid, c + 1] -= (
          efm_L_val_in[worldid, ra0 + j + 1] * x0
          + efm_L_val_in[worldid, ra1 + j + 1] * x1
          + efm_L_val_in[worldid, ra2 + j + 1] * x2
        )
        chol_scratch_out[worldid, c + 2] -= (
          efm_L_val_in[worldid, ra0 + j + 2] * x0
          + efm_L_val_in[worldid, ra1 + j + 2] * x1
          + efm_L_val_in[worldid, ra2 + j + 2] * x2
        )

    for p in range(c_start, c_end):
      r0 = 3 * p
      nob = efm_L_rownnz[r0] - 1
      ra0 = efm_L_rowadr[r0]
      ra1 = efm_L_rowadr[r0 + 1]
      ra2 = efm_L_rowadr[r0 + 2]
      s0 = float(0.0)
      s1 = float(0.0)
      s2 = float(0.0)
      for j in range(0, nob, 3):
        c = efm_L_colind[ra0 + j]
        y0 = chol_scratch_out[worldid, c]
        y1 = chol_scratch_out[worldid, c + 1]
        y2 = chol_scratch_out[worldid, c + 2]
        s0 += (
          efm_L_val_in[worldid, ra0 + j] * y0
          + efm_L_val_in[worldid, ra0 + j + 1] * y1
          + efm_L_val_in[worldid, ra0 + j + 2] * y2
        )
        s1 += (
          efm_L_val_in[worldid, ra1 + j] * y0
          + efm_L_val_in[worldid, ra1 + j + 1] * y1
          + efm_L_val_in[worldid, ra1 + j + 2] * y2
        )
        s2 += (
          efm_L_val_in[worldid, ra2 + j] * y0
          + efm_L_val_in[worldid, ra2 + j + 1] * y1
          + efm_L_val_in[worldid, ra2 + j + 2] * y2
        )
      x0 = (chol_scratch_out[worldid, r0] - s0) / efm_L_val_in[worldid, ra0 + nob]
      x1 = (chol_scratch_out[worldid, r0 + 1] - s1 - efm_L_val_in[worldid, ra1 + nob] * x0) / efm_L_val_in[
        worldid, ra1 + nob + 1
      ]
      x2 = (
        chol_scratch_out[worldid, r0 + 2]
        - s2
        - efm_L_val_in[worldid, ra2 + nob] * x0
        - efm_L_val_in[worldid, ra2 + nob + 1] * x1
      ) / efm_L_val_in[worldid, ra2 + nob + 2]
      chol_scratch_out[worldid, r0] = x0
      chol_scratch_out[worldid, r0 + 1] = x1
      chol_scratch_out[worldid, r0 + 2] = x2

    for r in range(r_start, r_end):
      res_out[worldid, efm_L_dofid[r]] = chol_scratch_out[worldid, r]

  return kernel


@wp.kernel
def zero_sleeping_dofs(
  # Model:
  dof_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # Out:
  vec_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
    vec_out[worldid, dofid] = 0.0


@cache_kernel
def _eff_flex_interp_mul(check_skip: bool, is_shift: bool, nv: int, deterministic: bool = False):
  """Applies corotated interpolated flex stiffness/damping operator to a DOF vector."""
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = FLEX_INTERP_MAX_NODES * nv

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_simple: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_node0: wp.array[wp.vec3],
    flex_stiffness: wp.array[float],
    flex_damping: wp.array[float],
    flex_cell_map: wp.array[wp.vec4i],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # In:
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid, cellid = wp.tid()
    if wp.static(check_skip):
      if skip[worldid]:
        return
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    if timestep == 0.0:
      return

    mapping = flex_cell_map[cellid]
    f = mapping[0]
    ci = mapping[1]
    cj = mapping[2]
    ck = mapping[3]

    order = flex_interp[f]
    if order <= 0:
      return

    stiffness_adr_base = flex_stiffnessadr[f]
    if stiffness_adr_base < 0:
      return

    if wp.static(is_shift):
      if opt_disableflags & DisableBit.SPRING:
        return
      scale = timestep
    else:
      s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else -timestep * timestep
      s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else -timestep
      scale = s1 + s2 * wp.max(0.0, flex_damping[f])
      if scale == 0.0:
        return

    npc = (order + 1) * (order + 1) * (order + 1)
    ndof_cell = 3 * npc
    cellnum = flex_cellnum[f]
    cy = cellnum[1]
    cz = cellnum[2]
    nstart = flex_nodeadr[f]
    ny_g = cy * order + 1
    nz_g = cz * order + 1

    cell_idx = ci * cy * cz + cj * cz + ck
    k_base = stiffness_adr_base + cell_idx * ndof_cell * ndof_cell
    if flex_stiffness[k_base] == 0.0:
      return

    cell_quat = support.compute_interp_cell_quat(
      flex_node0, flexnode_xpos_in, order, ci, cj, ck, cy, cz, ny_g, nz_g, nstart, worldid
    )
    cell_quat_inv = wp.quat(-cell_quat[0], -cell_quat[1], -cell_quat[2], cell_quat[3])

    op1 = order + 1
    for idx_i in range(npc):
      li_i = idx_i // (op1 * op1)
      lj_i = (idx_i // op1) % op1
      lk_i = idx_i % op1
      gidx_i = (ci * order + li_i) * ny_g * nz_g + (cj * order + lj_i) * nz_g + (ck * order + lk_i)
      node_i = nstart + gidx_i
      raw_bi = flex_nodebodyid[node_i]
      if raw_bi < 0:
        continue
      bi = body_weldid[raw_bi]
      if bi == 0:
        continue

      frc_corot = wp.vec3(0.0, 0.0, 0.0)
      for idx_j in range(npc):
        li_j = idx_j // (op1 * op1)
        lj_j = (idx_j // op1) % op1
        lk_j = idx_j % op1
        gidx_j = (ci * order + li_j) * ny_g * nz_g + (cj * order + lj_j) * nz_g + (ck * order + lk_j)
        node_j = nstart + gidx_j
        raw_bj = flex_nodebodyid[node_j]
        if raw_bj < 0:
          continue
        bj = body_weldid[raw_bj]
        if bj == 0:
          continue

        v_world_j = wp.vec3(0.0, 0.0, 0.0)
        if body_simple[bj] == 2 and body_dofnum[bj] == 3:
          dof_j = body_dofadr[bj]
          v_loc_j = wp.vec3(vec_in[worldid, dof_j], vec_in[worldid, dof_j + 1], vec_in[worldid, dof_j + 2])
          v_world_j = math.quat_to_mat(xquat_in[worldid, bj]) * v_loc_j
        else:
          pt_j = flexnode_xpos_in[worldid, node_j]
          offset_j = pt_j - subtree_com_in[worldid, body_rootid[bj]]
          cur_b = bj
          while cur_b > 0:
            d_adr = body_dofadr[cur_b]
            d_num = body_dofnum[cur_b]
            for d_idx in range(d_adr, d_adr + d_num):
              cdof = cdof_in[worldid, d_idx]
              jacp = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset_j)
              v_world_j += jacp * vec_in[worldid, d_idx]
            cur_b = body_parentid[cur_b]

        v_corot_j = wp.quat_rotate(cell_quat_inv, v_world_j)

        for r in range(3):
          row = 3 * idx_i + r
          acc = float(0.0)
          for c in range(3):
            col = 3 * idx_j + c
            acc += flex_stiffness[k_base + row * ndof_cell + col] * v_corot_j[c]
          frc_corot[r] += acc

      frc_world = wp.quat_rotate(cell_quat, frc_corot)
      if body_simple[bi] == 2 and body_dofnum[bi] == 3:
        dof_i = body_dofadr[bi]
        frc_loc = wp.transpose(math.quat_to_mat(xquat_in[worldid, bi])) * frc_world
        for r in range(3):
          wp.atomic_add(res_out, worldid, dof_i + r, scale * frc_loc[r])
      else:
        pt_i = flexnode_xpos_in[worldid, node_i]
        offset_i = pt_i - subtree_com_in[worldid, body_rootid[bi]]
        cur_b = bi
        while cur_b > 0:
          d_adr = body_dofadr[cur_b]
          d_num = body_dofnum[cur_b]
          for d_idx in range(d_adr, d_adr + d_num):
            cdof = cdof_in[worldid, d_idx]
            jacp = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset_i)
            wp.atomic_add(res_out, worldid, d_idx, scale * wp.dot(jacp, frc_world))
          cur_b = body_parentid[cur_b]

  return kernel


@cache_kernel
def _pcg_init_tiled(check_skip: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    nactuator: int,
    ntendon: int,
    opt_enableflags: int,
    dof_treeid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    efm_ts_in: wp.array2d[float],
    efm_as_in: wp.array2d[float],
    # In:
    rhs_in: wp.array2d[float],
    z0_in: wp.array2d[float],
    flex_any: bool,
    tendon_any: bool,
    actuator_any: bool,
    skip_in: wp.array[bool],
    # Data out:
    qacc_out: wp.array2d[float],
    # Out:
    efm_r_out: wp.array2d[float],
    efm_p_out: wp.array2d[float],
    efm_rz_out: wp.array[float],
    efm_bn_out: wp.array[float],
    efm_done_out: wp.array[bool],
    efm_nsolving_out: wp.array[int],
  ):
    worldid, tid = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        if tid == 0:
          efm_done_out[worldid] = True
          wp.atomic_sub(efm_nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]
        return

    BLOCK_DIM = wp.block_dim()
    sleep_enabled = (opt_enableflags & EnableBit.SLEEP) != 0

    active = flex_any
    if not active and tendon_any:
      for t in range(ntendon):
        if efm_ts_in[worldid, t] != 0.0:
          active = True
          break
    if not active and actuator_any:
      for a in range(nactuator):
        if efm_as_in[worldid, a] != 0.0:
          active = True
          break

    if not active:
      for dofid in range(tid, nv, BLOCK_DIM):
        z = z0_in[worldid, dofid]
        if sleep_enabled and tree_awake_in[worldid, dof_treeid[dofid]] == 0:
          z = 0.0
        qacc_out[worldid, dofid] = z
        efm_r_out[worldid, dofid] = 0.0
        efm_p_out[worldid, dofid] = 0.0
      if tid == 0:
        efm_bn_out[worldid] = 0.0
        efm_rz_out[worldid] = 0.0
        efm_done_out[worldid] = True
        wp.atomic_sub(efm_nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]
      return

    local_bn = float(0.0)
    local_rz = float(0.0)
    for dofid in range(tid, nv, BLOCK_DIM):
      b = rhs_in[worldid, dofid]
      z = z0_in[worldid, dofid]
      if sleep_enabled and tree_awake_in[worldid, dof_treeid[dofid]] == 0:
        b = 0.0
        z = 0.0
      efm_r_out[worldid, dofid] = b
      efm_p_out[worldid, dofid] = z
      qacc_out[worldid, dofid] = 0.0
      local_bn += b * b
      local_rz += b * z

    bn_tile = wp.tile(local_bn, preserve_type=True)
    bn_sum = wp.tile_reduce(wp.add, bn_tile)
    rz_tile = wp.tile(local_rz, preserve_type=True)
    rz_sum = wp.tile_reduce(wp.add, rz_tile)
    if tid == 0:
      bn = bn_sum[0]
      efm_bn_out[worldid] = bn
      efm_rz_out[worldid] = rz_sum[0]
      done = bn <= MJ_MINVAL
      efm_done_out[worldid] = done
      if done:
        wp.atomic_sub(efm_nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]

  return kernel


@wp.kernel(module="unique")
def _pcg_pAp_step_and_check_tiled(
  # Model:
  nv: int,
  opt_tolerance: wp.array[float],
  # In:
  efm_p_in: wp.array2d[float],
  efm_Ap_in: wp.array2d[float],
  efm_rz_in: wp.array[float],
  efm_bn_in: wp.array[float],
  efm_done_in: wp.array[bool],
  tol_floor: float,
  # Data out:
  qacc_out: wp.array2d[float],
  # Out:
  efm_r_out: wp.array2d[float],
  efm_done_out: wp.array[bool],
  efm_nsolving_out: wp.array[int],
):
  worldid, tid = wp.tid()
  if efm_done_in[worldid]:
    return

  local_pAp = float(0.0)
  BLOCK_DIM = wp.block_dim()
  for dofid in range(tid, nv, BLOCK_DIM):
    local_pAp += efm_p_in[worldid, dofid] * efm_Ap_in[worldid, dofid]

  pAp_tile = wp.tile(local_pAp, preserve_type=True)
  pAp_sum = wp.tile_reduce(wp.add, pAp_tile)
  pAp = pAp_sum[0]
  if pAp <= 0.0:
    if tid == 0:
      efm_done_out[worldid] = True
      wp.atomic_sub(efm_nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]
    return

  alpha = efm_rz_in[worldid] / pAp

  local_rr = float(0.0)
  for dofid in range(tid, nv, BLOCK_DIM):
    p = efm_p_in[worldid, dofid]
    ap = efm_Ap_in[worldid, dofid]
    qacc_out[worldid, dofid] += alpha * p
    r = efm_r_out[worldid, dofid] - alpha * ap
    efm_r_out[worldid, dofid] = r
    local_rr += r * r

  rr_tile = wp.tile(local_rr, preserve_type=True)
  rr_sum = wp.tile_reduce(wp.add, rr_tile)
  if tid == 0:
    tol_user = opt_tolerance[worldid % opt_tolerance.shape[0]]
    tol_base = wp.max(tol_user, tol_floor)
    tol = tol_base * tol_base * efm_bn_in[worldid]
    if rr_sum[0] < tol:
      efm_done_out[worldid] = True
      wp.atomic_sub(efm_nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel(module="unique")
def _pcg_beta_and_p_update_tiled(
  # Model:
  nv: int,
  # In:
  efm_r_in: wp.array2d[float],
  efm_z_in: wp.array2d[float],
  efm_rz_in: wp.array[float],
  efm_done_in: wp.array[bool],
  max_iter: int,
  # Out:
  efm_p_out: wp.array2d[float],
  efm_rz_out: wp.array[float],
  efm_nsolving_out: wp.array[int],
  efm_iter_out: wp.array[int],
):
  worldid, tid = wp.tid()
  if worldid == 0 and tid == 0:
    it = efm_iter_out[0] + 1
    efm_iter_out[0] = it
    if it >= max_iter:
      efm_nsolving_out[0] = 0

  if efm_done_in[worldid]:
    return

  local_rznew = float(0.0)
  BLOCK_DIM = wp.block_dim()
  for dofid in range(tid, nv, BLOCK_DIM):
    local_rznew += efm_r_in[worldid, dofid] * efm_z_in[worldid, dofid]

  rz_tile = wp.tile(local_rznew, preserve_type=True)
  rz_sum = wp.tile_reduce(wp.add, rz_tile)
  rznew = rz_sum[0]
  rz = efm_rz_in[worldid]
  beta = math.safe_div(rznew, rz)
  if tid == 0:
    efm_rz_out[worldid] = rznew

  for dofid in range(tid, nv, BLOCK_DIM):
    efm_p_out[worldid, dofid] = efm_z_in[worldid, dofid] + beta * efm_p_out[worldid, dofid]


@cache_kernel
def _pcg_check_convergence_warning(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # In:
    efm_done_in: wp.array[bool],
    # Data out:
    overflow_out: wp.array[int],
  ):
    worldid = wp.tid()
    if not efm_done_in[worldid]:
      if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
        wp.printf(
          "eff_solve PCG did not converge (world %d)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
          worldid,
        )
      overflow_out[worldid] = overflow_out[worldid] | wp.static(OverflowType.ITERATIONS)

  return kernel


@cache_kernel
def _eff_pcg_fused_tiled(
  check_skip: bool,
  use_smooth_rhs: bool,
  has_efm_actuator: bool,
  enable_sleep: bool,
  warn_overflow: int,
):
  """Fused per-world PCG solve for diagonal-qH CSR effective metric systems."""

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    nactuator: int,
    opt_tolerance: wp.array[float],
    dof_treeid: wp.array[int],
    M_rowadr: wp.array[int],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    qHDiagInv_in: wp.array2d[float],
    qfrc_smooth_in: wp.array2d[float],
    efm_c_in: wp.array2d[float],
    efm_diag_in: wp.array2d[float],
    efm_ca_in: wp.array2d[float],
    efm_K_val_in: wp.array2d[float],
    efm_as_in: wp.array2d[float],
    # In:
    rhs_in: wp.array2d[float],
    skip_in: wp.array[bool],
    max_iter: int,
    tol_floor: float,
    # Data out:
    qacc_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    efm_r_out: wp.array2d[float],
    efm_p_out: wp.array2d[float],
    efm_Ap_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    if wp.static(check_skip):
      if skip_in[worldid]:
        return

    BLOCK_DIM = wp.block_dim()

    # Initialize r = b, p = D^{-1} * b, qacc = 0, and compute bn = b' * b, rz = b' * p.
    local_bn = float(0.0)
    local_rz = float(0.0)
    for dofid in range(tid, nv, BLOCK_DIM):
      if wp.static(use_smooth_rhs):
        b = qfrc_smooth_in[worldid, dofid] + efm_c_in[worldid, dofid] + efm_ca_in[worldid, dofid]
      else:
        b = rhs_in[worldid, dofid]
      if wp.static(enable_sleep):
        if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
          b = 0.0
      z = qHDiagInv_in[worldid, dofid] * b
      efm_r_out[worldid, dofid] = b
      efm_p_out[worldid, dofid] = z
      qacc_out[worldid, dofid] = 0.0
      local_bn += b * b
      local_rz += b * z

    init_sums = wp.tile_reduce(wp.add, wp.tile(wp.vec2(local_bn, local_rz), preserve_type=True))[0]
    bn = init_sums[0]
    rz = init_sums[1]
    if bn <= MJ_MINVAL:
      return

    tol_user = opt_tolerance[worldid % opt_tolerance.shape[0]]
    tol_base = wp.max(tol_user, tol_floor)
    tol = tol_base * tol_base * bn

    # Synchronize before reading efm_p across threads in the first SpMV.
    _tile_sync()

    done = int(0)
    for _ in range(max_iter):
      # Compute Ap = (M + efm_diag + efm_K) * p.
      local_pAp = float(0.0)
      for dofid in range(tid, nv, BLOCK_DIM):
        p_i = efm_p_out[worldid, dofid]
        # Accumulate efm_diag + efm_K separately before adding M * p for float32 accuracy.
        s = efm_diag_in[worldid, dofid] * p_i
        rownnz = efm_K_rownnz[dofid]
        if rownnz > 0:
          rowadr = efm_K_rowadr[dofid]
          for j in range(rownnz):
            adr = rowadr + j
            s += efm_K_val_in[worldid, adr] * efm_p_out[worldid, efm_K_colind[adr]]
        # d.qHLD.shape[1] == 0 guarantees diagonal M, so M_rowadr[dofid] is the diagonal entry.
        ap = M_in[worldid, M_rowadr[dofid]] * p_i + s
        if wp.static(enable_sleep):
          if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
            ap = 0.0
        efm_Ap_out[worldid, dofid] = ap
        if wp.static(not has_efm_actuator):
          local_pAp += p_i * ap

      if wp.static(has_efm_actuator):
        _tile_sync()
        if tid == 0:
          for a in range(nactuator):
            s = efm_as_in[worldid, a]
            if s != 0.0:
              rowadr = moment_rowadr_in[worldid, a]
              rownnz = moment_rownnz_in[worldid, a]
              dot = float(0.0)
              for j in range(rownnz):
                sparseid = rowadr + j
                dot += actuator_moment_in[worldid, sparseid] * efm_p_out[worldid, moment_colind_in[worldid, sparseid]]
              dot *= s
              for j in range(rownnz):
                sparseid = rowadr + j
                col = moment_colind_in[worldid, sparseid]
                efm_Ap_out[worldid, col] += dot * actuator_moment_in[worldid, sparseid]
        _tile_sync()
        for dofid in range(tid, nv, BLOCK_DIM):
          ap = efm_Ap_out[worldid, dofid]
          if wp.static(enable_sleep):
            if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
              ap = 0.0
              efm_Ap_out[worldid, dofid] = 0.0
          local_pAp += efm_p_out[worldid, dofid] * ap

      pAp = wp.tile_reduce(wp.add, wp.tile(local_pAp, preserve_type=True))[0]
      if pAp <= 0.0:
        done = 1
        break

      alpha = rz / pAp
      local_rr = float(0.0)
      local_rznew = float(0.0)
      for dofid in range(tid, nv, BLOCK_DIM):
        p_i = efm_p_out[worldid, dofid]
        ap = efm_Ap_out[worldid, dofid]
        qacc_out[worldid, dofid] += alpha * p_i
        r = efm_r_out[worldid, dofid] - alpha * ap
        efm_r_out[worldid, dofid] = r
        z = qHDiagInv_in[worldid, dofid] * r
        local_rr += r * r
        local_rznew += r * z

      step_sums = wp.tile_reduce(wp.add, wp.tile(wp.vec2(local_rr, local_rznew), preserve_type=True))[0]
      rr = step_sums[0]
      rznew = step_sums[1]
      if rr < tol:
        done = 1
        break

      beta = math.safe_div(rznew, rz)
      rz = rznew
      for dofid in range(tid, nv, BLOCK_DIM):
        efm_p_out[worldid, dofid] = qHDiagInv_in[worldid, dofid] * efm_r_out[worldid, dofid] + beta * efm_p_out[worldid, dofid]
      _tile_sync()

    if done == 0 and tid == 0:
      if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
        wp.printf(
          "eff_solve PCG did not converge (world %d)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
          worldid,
        )
      overflow_out[worldid] = overflow_out[worldid] | wp.static(OverflowType.ITERATIONS)

  return kernel


@cache_kernel
def _eff_mul_add_contact(check_skip: bool, max_records: int, deterministic: bool = False):
  """Multiplies vector by external contact (IPC friction) rank-1 metric curvature."""
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Data in:
    contact_worldid_in: wp.array[int],
    # In:
    efm_con_stride: int,
    efm_con_dof_in: wp.array2d[int],
    efm_con_val_in: wp.array2d[float],
    efm_con_scale_in: wp.array[float],
    efm_con_nnz_in: wp.array[int],
    vec_in: wp.array2d[float],
    skip: wp.array[bool],
    # Out:
    res_out: wp.array2d[float],
  ):
    rowid = wp.tid()
    nnz = efm_con_nnz_in[rowid]
    if nnz == 0:
      return
    worldid = contact_worldid_in[rowid // efm_con_stride]
    if wp.static(check_skip):
      if skip[worldid]:
        return
    scale = efm_con_scale_in[rowid]
    if scale == float(0.0):
      return
    dot = float(0.0)
    for a in range(nnz):
      dof = efm_con_dof_in[rowid, a]
      dot += efm_con_val_in[rowid, a] * vec_in[worldid, dof]
    dot *= scale
    for a in range(nnz):
      dof = efm_con_dof_in[rowid, a]
      wp.atomic_add(res_out, worldid, dof, dot * efm_con_val_in[rowid, a])

  return kernel


@event_scope
def eff_build(m: Model, d: Data):
  """Builds the implicit effective metric for the current position state."""
  if m.opt.integrator != IntegratorType.DISCRETE:
    return

  d.efm_c.zero_()
  d.efm_ca.zero_()
  d.efm_diag.zero_()
  d.efm_ts.zero_()
  d.efm_as.zero_()

  if m.nflex > 0 and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
    if m.has_flex_elasticity:
      passive.flex_hessian(m, d)
    if m.nflexrodedge > 0:
      passive.eval_rod_chains(m, d)

  if m.nefmK > 0:
    d.efm_K_val.zero_()

    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    gen_csr = m.efm_general_csr
    c2 = m.efm_max_chain * m.efm_max_chain
    if m.has_flex_elasticity:
      wp.launch(
        _eff_flex_stretch_stiff_vert(gen_csr, (c2 if gen_csr else 9) if det_atomics else 0, det_atomics),
        dim=(d.nworld, m.nflexvert),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.dof_parentid,
          m.flex_dim,
          m.flex_interp,
          m.flex_stiffnessadr,
          m.flex_vertbodyid,
          m.flex_stiffness,
          m.flex_damping,
          m.flex_rigid,
          m.efm_K_rownnz,
          m.efm_K_rowadr,
          m.efm_K_colind,
          m.flex_vertflexid,
          m.flex_simple,
          d.xquat,
          d.subtree_com,
          d.cdof,
          d.flexvert_xpos,
          d.flexvert_hessian,
        ],
        outputs=[d.efm_K_val],
      )

      wp.launch(
        _eff_flex_stretch_stiff_edge(gen_csr, (c2 if gen_csr else 9) if det_atomics else 0, det_atomics),
        dim=(d.nworld, m.nflexedge, 2),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.dof_parentid,
          m.flex_dim,
          m.flex_interp,
          m.flex_vertadr,
          m.flex_stiffnessadr,
          m.flex_vertbodyid,
          m.flex_edge,
          m.flex_stiffness,
          m.flex_damping,
          m.flex_rigid,
          m.efm_K_rownnz,
          m.efm_K_rowadr,
          m.efm_K_colind,
          m.flex_edgeflexid,
          m.flex_simple,
          d.xquat,
          d.subtree_com,
          d.cdof,
          d.flexvert_xpos,
          d.flexedge_hessian,
        ],
        outputs=[d.efm_K_val],
      )

    if m.has_flex_2d_bending:
      wp.launch(
        _eff_flex_bend_stiff(
          gen_csr,
          (36 * c2 if gen_csr else 324) if det_atomics else 0,
          det_atomics,
        ),
        dim=(d.nworld, m.nflexelem),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.dof_parentid,
          m.flex_dim,
          m.flex_interp,
          m.flex_vertadr,
          m.flex_edgeadr,
          m.flex_edgenum,
          m.flex_elemadr,
          m.flex_elemdataadr,
          m.flex_elemedgeadr,
          m.flex_bendingadr,
          m.flex_vertbodyid,
          m.flex_edge,
          m.flex_edgeflap,
          m.flex_elem,
          m.flex_elemedge,
          m.flex_bending,
          m.flex_damping,
          m.flex_rigid,
          m.efm_K_rownnz,
          m.efm_K_rowadr,
          m.efm_K_colind,
          m.flex_elemflexid,
          m.flex_simple,
          d.xquat,
          d.subtree_com,
          d.cdof,
          d.flexvert_xpos,
        ],
        outputs=[d.efm_K_val],
      )

    wp.launch(
      _eff_flex_rod_stiff(gen_csr, (16 * c2 if gen_csr else 144) if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexrodhinge),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.dof_parentid,
        m.flex_vertadr,
        m.flex_vertnum,
        m.flex_edgenum,
        m.flex_bendingadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_vertbodyid,
        m.flex_bending,
        m.flex_damping,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        m.flex_simple,
        m.flex_rodhinge_map,
        m.flex_rod_is_chain,
        m.flex_rod_has_twist,
        m.flex_rod_hingeadr,
        d.plastic,
        d.xquat,
        d.subtree_com,
        d.cdof,
        d.flexvert_xpos,
        d.flex_rod_chain_ok,
        d.flex_rodhinge_Wk,
        d.flex_rodhinge_Wd,
      ],
      outputs=[d.efm_K_val],
    )

    wp.launch(
      _eff_flex_cage_stretch_stiff(gen_csr, (9 * c2 if gen_csr else 81) if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexcageelem),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.dof_parentid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_plasticadr,
        m.flex_plasticmode,
        m.flex_nodebodyid,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_edgeequality,
        m.flex_rigid,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        m.flex_simple,
        m.flex_cageelemadr,
        m.flex_cageedgeadr,
        m.flex_cageelem,
        m.flex_cageelemedge,
        m.flex_cageedgelen0,
        m.flex_cageelemflexid,
        d.plastic,
        d.xquat,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
      ],
      outputs=[d.efm_K_val],
    )

    wp.launch(
      _eff_flex_cage_bend_stiff(
        gen_csr,
        (36 * c2 if gen_csr else 324) if det_atomics else 0,
        det_atomics,
      ),
      dim=(d.nworld, m.nflexcageelem),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.dof_parentid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_bendingadr,
        m.flex_nodebodyid,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        m.flex_simple,
        m.flex_cageelemadr,
        m.flex_cageedgeadr,
        m.flex_cageedgenum,
        m.flex_cageelem,
        m.flex_cageelemedge,
        m.flex_cageedge,
        m.flex_cageedgeflap,
        m.flex_cageelemflexid,
        d.xquat,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
      ],
      outputs=[d.efm_K_val],
    )

    if (m.flex_interp_assemblable or gen_csr) and m.nflexintcell > 0 and m.max_flex_interp_npc > 0:
      cell_quat = wp.empty((d.nworld, m.nflexintcell), dtype=wp.quat)
      wp.launch(
        _eff_flex_interp_cell_quat,
        dim=(d.nworld, m.nflexintcell),
        inputs=[
          m.flex_interp,
          m.flex_cellnum,
          m.flex_nodeadr,
          m.flex_stiffnessadr,
          m.flex_node0,
          m.flex_stiffness,
          m.flex_cell_map,
          d.flexnode_xpos,
        ],
        outputs=[cell_quat],
      )
      interp_rec = (c2 if gen_csr else 9) if det_atomics else 0
      wp.launch(
        _eff_flex_interp_stiff(gen_csr, interp_rec, det_atomics),
        dim=(d.nworld, m.nflexintcell, m.max_flex_interp_npc * m.max_flex_interp_npc),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.dof_parentid,
          m.flex_interp,
          m.flex_cellnum,
          m.flex_nodeadr,
          m.flex_stiffnessadr,
          m.flex_nodebodyid,
          m.flex_stiffness,
          m.flex_damping,
          m.efm_K_rownnz,
          m.efm_K_rowadr,
          m.efm_K_colind,
          m.flex_cell_map,
          d.xquat,
          d.subtree_com,
          d.cdof,
          d.flexnode_xpos,
          cell_quat,
        ],
        outputs=[d.efm_K_val],
      )


@event_scope
def eff_shift(m: Model, d: Data):
  """Refreshes velocity-stage terms and computes the smooth force shift c = -h*K*v."""
  if m.opt.integrator != IntegratorType.DISCRETE:
    return

  d.efm_diag.zero_()

  wp.launch(
    _eff_diag_stiff,
    dim=(d.nworld, m.njnt),
    inputs=[
      m.opt.timestep,
      m.opt.disableflags,
      m.qpos_spring,
      m.jnt_type,
      m.jnt_qposadr,
      m.jnt_dofadr,
      m.jnt_plasticadr,
      m.jnt_stiffness,
      m.jnt_stiffnesspoly,
      d.qpos,
      d.plastic,
    ],
    outputs=[d.efm_diag],
  )

  # ktheta was cached by passive.eval_rod_chains, which passive() runs before this in fwd_velocity
  if m.nflexrodedge > 0 and not (m.opt.disableflags & DisableBit.SPRING):
    wp.launch(
      _eff_rod_ktheta_stiff,
      dim=(d.nworld, m.nflex),
      inputs=[
        m.opt.timestep,
        m.jnt_dofadr,
        m.flex_rigid,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        d.flex_rod_chain_ok,
        d.flex_rodedge_ktheta,
      ],
      outputs=[d.efm_diag],
    )

  wp.launch(
    _eff_diag_damp_shift,
    dim=(d.nworld, m.nv),
    inputs=[
      m.opt.timestep,
      m.opt.disableflags,
      m.jnt_actuatorid,
      m.dof_jntid,
      m.dof_damping,
      m.dof_dampingpoly,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_damping,
      m.actuator_dampingpoly,
      m.actuator_gear,
      d.qvel,
    ],
    outputs=[d.efm_c, d.efm_diag],
  )

  dsbl_spring = bool(m.opt.disableflags & DisableBit.SPRING)
  dsbl_damper = bool(m.opt.disableflags & DisableBit.DAMPER)
  if dsbl_spring and dsbl_damper:
    d.efm_ts.zero_()
  else:
    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    wp.launch(
      _eff_tendon_shift(m.max_ten_J_rownnz if det_atomics else 0, dsbl_spring, dsbl_damper, det_atomics),
      dim=(d.nworld, m.ntendon),
      inputs=[
        m.opt.timestep,
        m.tendon_type,
        m.tendon_actuatorid,
        m.tendon_plasticadr,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.tendon_stiffness,
        m.tendon_stiffnesspoly,
        m.tendon_damping,
        m.tendon_dampingpoly,
        m.tendon_lengthspring,
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_damping,
        m.actuator_dampingpoly,
        m.actuator_gear,
        d.plastic,
        d.ten_J,
        d.ten_length,
        d.ten_velocity,
      ],
      outputs=[d.efm_c, d.efm_ts],
    )

  if not (m.opt.disableflags & DisableBit.SPRING):
    passive.flex_hessian(m, d)
    passive.flex_bend_mul(m, d, d.efm_c, d.qvel, s1_in=-1.0, s2_in=0.0, use_timestep=True, non_simple_only=False)
    passive.flex_rod_mul(m, d, d.efm_c, d.qvel, s1_in=-1.0, s2_in=0.0, use_timestep=True, non_simple_only=False)
    passive.flex_stretch_mul(m, d, d.efm_c, d.qvel, s1_in=-1.0, s2_in=0.0, use_timestep=True, non_simple_only=False)
    if m.nflexrodedge > 0:
      wp.launch(
        _eff_rod_twist_shift,
        dim=(d.nworld, m.nflex),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_dofadr,
          m.flex_bendingadr,
          m.flex_bending,
          m.flex_rigid,
          m.flex_rod_has_twist,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_jnt,
          d.qvel,
        ],
        outputs=[d.efm_c],
      )

    wp.launch(
      _eff_flex_interp_mul(False, True, m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexintcell),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_parentid,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_nodebodyid,
        m.flex_node0,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_cell_map,
        d.xquat,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
        d.qvel,
        m.body_is_free,
      ],
      outputs=[d.efm_c],
    )

  d.efm_fluid.zero_()
  if m.has_fluid and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
    wp.launch(
      _qderiv_ellipsoid_fluid(det_atomics),
      dim=(d.nworld, m.body_fluid_ellipsoid_adr.size, m.nC),
      inputs=[
        m.opt.timestep,
        m.opt.wind,
        m.opt.density,
        m.opt.viscosity,
        m.opt.integrator,
        m.body_parentid,
        m.body_rootid,
        m.body_geomnum,
        m.body_geomadr,
        m.dof_bodyid,
        m.geom_type,
        m.geom_size,
        m.geom_fluid,
        m.M_colind,
        m.body_fluid_ellipsoid_adr,
        m.body_isdofancestor,
        m.M_hinit_i,
        d.xipos,
        d.geom_xpos,
        d.geom_xquat,
        d.subtree_com,
        d.cdof,
        d.cvel,
      ],
      outputs=[d.efm_fluid],
    )
    wp.launch(
      _qderiv_box_fluid(det_atomics),
      dim=(d.nworld, m.body_fluid_box_adr.size, m.nC),
      inputs=[
        m.opt.timestep,
        m.opt.wind,
        m.opt.density,
        m.opt.viscosity,
        m.opt.integrator,
        m.body_parentid,
        m.body_rootid,
        m.body_mass,
        m.body_inertia,
        m.dof_bodyid,
        m.M_colind,
        m.body_fluid_box_adr,
        m.body_isdofancestor,
        m.M_hinit_i,
        d.xipos,
        d.xiquat,
        d.subtree_com,
        d.cdof,
        d.cvel,
      ],
      outputs=[d.efm_fluid],
    )


@event_scope
def eff_actuation(m: Model, d: Data, sph_state: Optional[sph.SphState] = None):
  """Evaluates actuation-stage metric terms and factors the backbone qH."""
  if m.opt.integrator != IntegratorType.DISCRETE:
    return

  if m.nhistory > 0:
    ctrl = wp.empty((d.nworld, m.nu), dtype=float)
    history.read_ctrl_delayed(m, d, ctrl)
  else:
    ctrl = d.ctrl

  d.efm_ca.zero_()
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  use_eff = bool(m.flg_efficiency and not (m.opt.disableflags & (DisableBit.FRICTIONLOSS | DisableBit.CONSTRAINT)))
  wp.launch(
    _eff_actuator_actuation(m.nv if det_atomics else 0, bool(m.opt.disableactuator), use_eff, det_atomics),
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.opt.timestep,
      m.opt.gravity,
      m.opt.disableflags,
      m.opt.disableactuator,
      m.jnt_dofadr,
      m.jnt_actfrclimited,
      m.jnt_actfrcrange,
      m.tendon_actfrclimited,
      m.tendon_actfrcrange,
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
      m.actuator_efficiency,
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
      d.act_dot,
      d.actuator_length,
      d.moment_rownnz,
      d.moment_rowadr,
      d.moment_colind,
      d.actuator_moment,
      d.actuator_velocity,
      d.qfrc_gravcomp,
      d.actuator_force,
      d.qfrc_actuator,
    ],
    outputs=[d.efm_ca, d.efm_as],
  )

  wp.copy(d.qH, d.M)
  wp.launch(
    _eff_init_sdiag,
    dim=(d.nworld, m.nv),
    inputs=[
      m.M_rownnz,
      m.M_rowadr,
      d.efm_diag,
    ],
    outputs=[d.qH],
  )
  wp.launch(
    _eff_add_tendon_qH_diag(m.max_ten_J_rownnz if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.ntendon),
    inputs=[
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.M_rownnz,
      m.M_rowadr,
      d.ten_J,
      d.efm_ts,
    ],
    outputs=[d.qH],
  )
  wp.launch(
    _eff_add_actuator_qH_diag(m.nv if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.M_rownnz,
      m.M_rowadr,
      d.moment_rownnz,
      d.moment_rowadr,
      d.moment_colind,
      d.actuator_moment,
      d.efm_as,
    ],
    outputs=[d.qH],
  )

  if m.has_fluid and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
    wp.launch(
      _eff_add_fluid_qH,
      dim=(d.nworld, m.nC),
      inputs=[d.efm_fluid],
      outputs=[d.qH],
    )

  if m.nflexrodedge > 0 and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
    wp.launch(
      _eff_add_rod_twist_qH_diag,
      dim=(d.nworld, m.nflex),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.jnt_dofadr,
        m.flex_bendingadr,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.M_rownnz,
        m.M_rowadr,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
      ],
      outputs=[d.qH],
    )

  if m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER):
    sph.flex_visc_add_qH_diag(m, d, d.qH, det_atomics=det_atomics, sph_state=sph_state)

  if smooth.skip_qacc_smooth(m, d):
    if m.opt.solver == SolverType.NEWTON and not m.has_flex_pressure:
      return
    # CG uses folded tw_diag instead of efm_L_val, so skip the sparse Cholesky factor.
    # Also skip qHLD when tw_diag covers every DOF without rod twist and solver._update_mgrad_cg
    # takes the eff_prec path (nefmK > 0 or SLEEP); otherwise _update_mgrad_cg falls back to
    # solve_LD(qHLD, qHDiagInv).
    has_rod_twist = m.nflexrodedge > 0 and not (
      (m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)
    )
    if (
      not m.has_flex_pressure
      and m.nefmdof > 0
      and 3 * m.nefmdof == m.nv
      and not has_rod_twist
      and (m.nefmK > 0 or bool(m.opt.enableflags & EnableBit.SLEEP))
    ):
      return
  elif m.efm_chol_active:
    wp.launch(
      _eff_chol_fill,
      dim=(d.nworld, m.nefmL),
      inputs=[
        m.efm_L_M_src,
        m.efm_L_K_src,
        d.qH,
        d.efm_K_val,
      ],
      outputs=[d.efm_L_val],
    )
    wp.launch(
      _eff_chol_factor,
      dim=(d.nworld, max(0, m.efm_L_comp_adr.size - 1)),
      inputs=[
        m.efm_L_rownnz,
        m.efm_L_rowadr,
        m.efm_L_colind,
        m.efm_BT_adr,
        m.efm_BT_row,
        m.efm_BT_off,
        m.efm_L_comp_adr,
      ],
      outputs=[d.efm_L_val],
    )

  # Factor qH into qHLD and qHDiagInv (adding efm_K diagonal into the factor only,
  # keeping d.qH = M + efm_sdiag so regularize_constraint and Newton Hessian assembly
  # do not double-count efm_K).
  if m.nefmK > 0:
    qH_eff = wp.clone(d.qH)
    wp.launch(
      _eff_add_efmK_qH_diag,
      dim=(d.nworld, m.nv),
      inputs=[
        m.body_parentid,
        m.body_weldid,
        m.body_jntnum,
        m.body_jntadr,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.jnt_type,
        m.jnt_axis,
        m.dof_bodyid,
        m.dof_treeid,
        m.tree_dofnum,
        m.M_rownnz,
        m.M_rowadr,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        d.efm_K_val,
        qH_eff,
      ],
      outputs=[qH_eff],
    )
  else:
    qH_eff = d.qH
  if m.M_tiles:
    smooth._factor_blocks(m, d, qH_eff, d.qHLD, d.qHDiagInv)
  if d.qHLD.shape[1] > m.qLD_block_total:
    smooth._factor_i_sparse(m, d, qH_eff, d.qHLD[:, m.qLD_block_total :], d.qHDiagInv)


def has_efm_con(m: Model, efm_con: Optional[tuple] = None) -> bool:
  """Returns True if external (IPC friction) metric rows are active."""
  return efm_con is not None and len(efm_con) == 9


def unpack_efm_con(m: Model, d: Data, efm_con: tuple):
  """Unpacks external (IPC friction) rank-1 metric rows."""
  efm_con_dof, efm_con_val, efm_con_scale, _, efm_con_nnz, stride, max_dof, worldid_arr, count_arr = efm_con
  return (
    efm_con_dof,
    efm_con_val,
    efm_con_scale,
    efm_con_nnz,
    stride,
    max_dof,
    worldid_arr,
    count_arr,
    efm_con_dof.shape[0],
  )


def eff_mul_m_scratch(m: Model, d: Data) -> Optional[tuple]:
  """Builds the eff_mul_m flex_scratch argument.

  eff_mul_m allocates it on each call if it is not passed, which is not allowed inside
  wp.capture_while: build it before the loop instead.
  """
  return passive.flex_stretch_scratch(m, d) if m.nflex and m.nflexvert else None


@event_scope
def eff_mul_m(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[float],
  skip: Optional[wp.array] = None,
  efm_con: Optional[tuple] = None,
  flex_scratch: Optional[tuple] = None,
  sph_state: Optional[sph.SphState] = None,
):
  """Multiplies vector by effective metric M_hat = M + h*D + h^2*K.

  Inside wp.capture_while, where memory cannot be allocated, pass flex_scratch
  from eff_mul_m_scratch, built before the loop.
  """
  if m.opt.integrator != IntegratorType.DISCRETE:
    support.mul_m(m, d, res, vec, skip=skip)
    return

  check_skip = skip is not None
  skip_arr = skip if check_skip else m.body_is_free
  wp.launch(
    _eff_mul_m(check_skip, m.nefmK > 0),
    dim=(d.nworld, m.nv),
    inputs=[
      m.efm_K_rownnz,
      m.efm_K_rowadr,
      m.efm_K_colind,
      m.M_mulm_rowadr,
      m.M_mulm_entry,
      d.M,
      d.efm_diag,
      d.efm_K_val,
      vec,
      skip_arr,
    ],
    outputs=[res],
  )
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _eff_mul_add_tendon(check_skip, m.max_ten_J_rownnz if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.ntendon),
    inputs=[
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      d.ten_J,
      d.efm_ts,
      vec,
      skip_arr,
    ],
    outputs=[res],
  )
  if m.has_efm_actuator:
    wp.launch(
      _eff_mul_add_actuator(check_skip, m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nactuator),
      inputs=[
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
        d.actuator_moment,
        d.efm_as,
        vec,
        skip_arr,
      ],
      outputs=[res],
    )
  if m.nflexrodedge > 0 and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
    wp.launch(
      _eff_mul_add_rod_twist(check_skip),
      dim=(d.nworld, m.nflex),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.jnt_dofadr,
        m.flex_bendingadr,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        vec,
        skip_arr,
      ],
      outputs=[res],
    )
  if has_efm_con(m, efm_con):
    efm_con_dof, efm_con_val, efm_con_scale, efm_con_nnz, con_stride, con_max_dof, con_worldid, _, con_dim = unpack_efm_con(
      m, d, efm_con
    )
    wp.launch(
      _eff_mul_add_contact(check_skip, con_max_dof if det_atomics else 0, det_atomics),
      dim=con_dim,
      inputs=[
        con_worldid,
        con_stride,
        efm_con_dof,
        efm_con_val,
        efm_con_scale,
        efm_con_nnz,
        vec,
        skip_arr,
      ],
      outputs=[res],
    )
  if m.has_fluid and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
    wp.launch(
      _eff_mul_fluid(check_skip),
      dim=(d.nworld, m.nv),
      inputs=[
        m.M_mulm_rowadr,
        m.M_mulm_entry,
        d.efm_fluid,
        vec,
        skip_arr,
      ],
      outputs=[res],
    )
  if (
    not m.efm_general_csr
    and (m.nefmK == 0 or m.has_non_simple_flex)
    and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER))
  ):
    passive.flex_bend_mul(m, d, res, vec, s1_in=1.0, s2_in=1.0, use_timestep=True, non_simple_only=(m.nefmK > 0), skip=skip)
    passive.flex_rod_mul(m, d, res, vec, s1_in=1.0, s2_in=1.0, use_timestep=True, non_simple_only=(m.nefmK > 0), skip=skip)
    passive.flex_stretch_mul(
      m,
      d,
      res,
      vec,
      s1_in=1.0,
      s2_in=1.0,
      use_timestep=True,
      non_simple_only=(m.nefmK > 0),
      skip=skip,
      scratch=flex_scratch,
    )
  if m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER):
    sph.flex_visc_mul_add(m, d, res, vec, skip=skip, det_atomics=det_atomics, sph_state=sph_state)
  if (
    not m.efm_general_csr
    and not m.flex_interp_assemblable
    and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER))
  ):
    wp.launch(
      _eff_flex_interp_mul(check_skip, False, m.nv if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nflexintcell),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.body_parentid,
        m.body_rootid,
        m.body_weldid,
        m.body_dofnum,
        m.body_dofadr,
        m.body_simple,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_stiffnessadr,
        m.flex_nodebodyid,
        m.flex_node0,
        m.flex_stiffness,
        m.flex_damping,
        m.flex_cell_map,
        d.xquat,
        d.subtree_com,
        d.cdof,
        d.flexnode_xpos,
        vec,
        skip_arr,
      ],
      outputs=[res],
    )
  if m.opt.enableflags & EnableBit.SLEEP:
    wp.launch(
      zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[res],
    )


@cache_kernel
def _eff_fold_efc_sparse(max_records: int, fold_tree_blk: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    efm_dof2blk: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    # Out:
    tw_diag_out: wp.array2d[float],
    tree_blk_val_out: wp.array2d[float],
  ):
    worldid, r = wp.tid()
    if r >= wp.min(nefc_in[worldid], efc_D_in.shape[1]):
      return
    D = efc_D_in[worldid, r]
    if D <= 0.0:
      return
    adr = efc_J_rowadr_in[worldid, r]
    nnz = efc_J_rownnz_in[worldid, r]
    for a in range(nnz):
      ia = efc_J_colind_in[worldid, 0, adr + a]
      ja = efc_J_in[worldid, 0, adr + a]
      if ja == 0.0:
        continue
      dja = D * ja
      wp.atomic_add(tw_diag_out, worldid, ia, dja * ja)
      if wp.static(fold_tree_blk):
        bia = efm_dof2blk[ia]
        if bia >= 0:
          t = efm_tree_id[bia]
          if tree_dofnum[t] > 1:
            g0 = tree_dofadr[t]
            off = efm_tree_off[bia]
            ra = ia - g0
            for b in range(a):
              ib = efc_J_colind_in[worldid, 0, adr + b]
              if efm_dof2blk[ib] == bia:
                rb = ib - g0
                row = wp.max(ra, rb)
                col = wp.min(ra, rb)
                wp.atomic_add(
                  tree_blk_val_out,
                  worldid,
                  off + (row * (row + 1)) // 2 + col,
                  dja * efc_J_in[worldid, 0, adr + b],
                )

  return kernel


@wp.kernel
def _eff_fold_tw_diag_efc_dense(
  # Data in:
  nefc_in: wp.array[int],
  efc_J_in: wp.array3d[float],
  efc_D_in: wp.array2d[float],
  # Out:
  tw_diag_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  nefc = wp.min(nefc_in[worldid], efc_D_in.shape[1])
  acc = float(0.0)
  for r in range(nefc):
    D = efc_D_in[worldid, r]
    if D > 0.0:
      j = efc_J_in[worldid, r, dofid]
      if j != 0.0:
        acc += D * j * j
  tw_diag_out[worldid, dofid] += acc


@cache_kernel
def _eff_fold_tree_blk_efc_dense(enable_sleep: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    tree_awake_in: wp.array2d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    # In:
    tw_diag_in: wp.array2d[float],
    # Out:
    tree_blk_val_out: wp.array2d[float],
  ):
    worldid, bi = wp.tid()
    t = efm_tree_id[bi]
    if wp.static(enable_sleep):
      if tree_awake_in[worldid, t] == 0:
        return
    bn = tree_dofnum[t]
    if bn <= 1:
      return
    g0 = tree_dofadr[t]
    touched = bool(False)
    for r in range(bn):
      if tw_diag_in[worldid, g0 + r] > 0.0:
        touched = True
        break
    if not touched:
      return
    off = efm_tree_off[bi]
    nefc = wp.min(nefc_in[worldid], efc_D_in.shape[1])
    for row in range(nefc):
      D = efc_D_in[worldid, row]
      if D > 0.0:
        for i in range(1, bn):
          ji = efc_J_in[worldid, row, g0 + i]
          if ji != 0.0:
            dji = D * ji
            i_off = off + (i * (i + 1)) // 2
            for j in range(i):
              jj = efc_J_in[worldid, row, g0 + j]
              if jj != 0.0:
                tree_blk_val_out[worldid, i_off + j] += dji * jj

  return kernel


@cache_kernel
def _eff_fold_contact_rank1(max_records: int, fold_tree_blk: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    efm_dof2blk: wp.array[int],
    # Data in:
    contact_worldid_in: wp.array[int],
    nacon_in: wp.array[int],
    # In:
    efm_con_stride: int,
    efm_con_dof_in: wp.array2d[int],
    efm_con_val_in: wp.array2d[float],
    efm_con_scale_in: wp.array[float],
    efm_con_nnz_in: wp.array[int],
    # Out:
    tw_diag_out: wp.array2d[float],
    tree_blk_val_out: wp.array2d[float],
  ):
    rowid = wp.tid()
    cid = rowid // efm_con_stride
    nacon = wp.min(nacon_in[0], contact_worldid_in.shape[0])
    if cid >= nacon:
      return
    scale = efm_con_scale_in[rowid]
    if scale == 0.0:
      return
    worldid = contact_worldid_in[cid]
    nnz = efm_con_nnz_in[rowid]
    for a in range(nnz):
      ia = efm_con_dof_in[rowid, a]
      va = efm_con_val_in[rowid, a]
      sva = scale * va
      wp.atomic_add(tw_diag_out, worldid, ia, sva * va)
      if wp.static(fold_tree_blk):
        ba = efm_dof2blk[ia]
        if ba >= 0:
          t = efm_tree_id[ba]
          if tree_dofnum[t] > 1:
            g0 = tree_dofadr[t]
            off = efm_tree_off[ba]
            ra = ia - g0
            for b in range(a):
              ib = efm_con_dof_in[rowid, b]
              if efm_dof2blk[ib] == ba:
                rb = ib - g0
                row = wp.max(ra, rb)
                col = wp.min(ra, rb)
                wp.atomic_add(
                  tree_blk_val_out,
                  worldid,
                  off + (row * (row + 1)) // 2 + col,
                  sva * efm_con_val_in[rowid, b],
                )

  return kernel


@cache_kernel
def _eff_tree_blk_init(has_efmK: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    M_colind: wp.array[int],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    # Data in:
    qH_in: wp.array2d[float],
    efm_K_val_in: wp.array2d[float],
    # Out:
    tree_blk_val_out: wp.array2d[float],
  ):
    worldid, bi = wp.tid()
    t = efm_tree_id[bi]
    g0 = tree_dofadr[t]
    bn = tree_dofnum[t]
    off = efm_tree_off[bi]
    ntri = (bn * (bn + 1)) // 2
    for k in range(ntri):
      tree_blk_val_out[worldid, off + k] = 0.0
    for r in range(bn):
      g = g0 + r
      r_off = off + (r * (r + 1)) // 2
      start = M_rowadr[g]
      nnz = M_rownnz[g]
      for a in range(nnz):
        c = M_colind[start + a] - g0
        tree_blk_val_out[worldid, r_off + c] = qH_in[worldid, start + a]
    if wp.static(has_efmK):
      for r in range(bn):
        g = g0 + r
        r_off = off + (r * (r + 1)) // 2
        start = efm_K_rowadr[g]
        nnz = efm_K_rownnz[g]
        for a in range(nnz):
          col = efm_K_colind[start + a]
          if col > g:
            break
          if col >= g0:
            tree_blk_val_out[worldid, r_off + (col - g0)] += efm_K_val_in[worldid, start + a]

  return kernel


@cache_kernel
def _eff_fold_tree_blk_tendon(max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    efm_dof2blk: wp.array[int],
    # Data in:
    ten_J_in: wp.array2d[float],
    efm_ts_in: wp.array2d[float],
    # Out:
    tree_blk_val_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    s = efm_ts_in[worldid, tid]
    if s == 0.0:
      return
    adr = ten_J_rowadr[tid]
    nnz = ten_J_rownnz[tid]
    for a in range(1, nnz):
      ia = ten_J_colind[adr + a]
      ba = efm_dof2blk[ia]
      if ba < 0:
        continue
      t = efm_tree_id[ba]
      if tree_dofnum[t] <= 1:
        continue
      g0 = tree_dofadr[t]
      off = efm_tree_off[ba]
      ra = ia - g0
      sva = s * ten_J_in[worldid, adr + a]
      for b in range(a):
        ib = ten_J_colind[adr + b]
        if efm_dof2blk[ib] == ba:
          rb = ib - g0
          row = wp.max(ra, rb)
          col = wp.min(ra, rb)
          wp.atomic_add(tree_blk_val_out, worldid, off + (row * (row + 1)) // 2 + col, sva * ten_J_in[worldid, adr + b])

  return kernel


@cache_kernel
def _eff_fold_tree_blk_actuator(max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    efm_dof2blk: wp.array[int],
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    efm_as_in: wp.array2d[float],
    # Out:
    tree_blk_val_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()
    s = efm_as_in[worldid, actid]
    if s == 0.0:
      return
    adr = moment_rowadr_in[worldid, actid]
    nnz = moment_rownnz_in[worldid, actid]
    for a in range(1, nnz):
      ia = moment_colind_in[worldid, adr + a]
      ba = efm_dof2blk[ia]
      if ba < 0:
        continue
      t = efm_tree_id[ba]
      if tree_dofnum[t] <= 1:
        continue
      g0 = tree_dofadr[t]
      off = efm_tree_off[ba]
      ra = ia - g0
      sva = s * actuator_moment_in[worldid, adr + a]
      for b in range(a):
        ib = moment_colind_in[worldid, adr + b]
        if efm_dof2blk[ib] == ba:
          rb = ib - g0
          row = wp.max(ra, rb)
          col = wp.min(ra, rb)
          wp.atomic_add(
            tree_blk_val_out,
            worldid,
            off + (row * (row + 1)) // 2 + col,
            sva * actuator_moment_in[worldid, adr + b],
          )

  return kernel


@cache_kernel
def _eff_fold_tree_blk_rod_twist(max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_dofadr: wp.array[int],
    tree_dofadr: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    efm_dof2blk: wp.array[int],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    # Out:
    tree_blk_val_out: wp.array2d[float],
  ):
    worldid, flexid = wp.tid()
    if flex_rigid[flexid] or not support.rod_has_twist(flex_rod_has_twist, flexid):
      return
    h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & DisableBit.SPRING) else h_dt * h_dt
    s2 = 0.0 if (opt_disableflags & DisableBit.DAMPER) else h_dt
    scale_f = s1 + s2 * wp.max(0.0, flex_damping[flexid])
    b_adr = flex_bendingadr[flexid]
    nhinge = int(flex_bending[b_adr])
    if scale_f <= 0.0 or nhinge <= 0:
      return
    eadr = flex_rod_edgeadr[flexid]
    for hi in range(nhinge):
      kt = flex_bending[b_adr + 1 + ROD_HINGE_SIZE * hi + 8]
      if kt <= 0.0:
        continue
      jnt0 = flex_rodedge_jnt[eadr + hi]
      jnt1 = flex_rodedge_jnt[eadr + hi + 1]
      dof0 = jnt_dofadr[jnt0] if jnt0 >= 0 else -1
      dof1 = jnt_dofadr[jnt1] if jnt1 >= 0 else -1
      if dof0 < 0 or dof1 < 0 or dof0 == dof1:
        continue
      bi = efm_dof2blk[dof0]
      if bi >= 0 and efm_dof2blk[dof1] == bi:
        g0 = tree_dofadr[efm_tree_id[bi]]
        r0 = dof0 - g0
        r1 = dof1 - g0
        row = wp.max(r0, r1)
        col = wp.min(r0, r1)
        wp.atomic_add(tree_blk_val_out, worldid, efm_tree_off[bi] + (row * (row + 1)) // 2 + col, -scale_f * 2.0 * kt)

  return kernel


@cache_kernel
def _eff_tree_blk_factor(enable_sleep: bool, init_diag: bool, has_efmK: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    efm_tree_id: wp.array[int],
    efm_tree_off: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    qH_in: wp.array2d[float],
    efm_K_val_in: wp.array2d[float],
    # In:
    tw_diag_in: wp.array2d[float],
    # Out:
    tree_blk_val_out: wp.array2d[float],
    tree_blk_active_out: wp.array2d[bool],
  ):
    """Factors touched awake uncovered tree blocks in-place; diagonal stores 1 / L[i, i]."""
    worldid, bi = wp.tid()
    t = efm_tree_id[bi]
    if wp.static(enable_sleep):
      if tree_awake_in[worldid, t] == 0:
        tree_blk_active_out[worldid, bi] = False
        return
    g0 = tree_dofadr[t]
    off = efm_tree_off[bi]
    if wp.static(init_diag):
      d_fold = tw_diag_in[worldid, g0]
      if not (d_fold > 0.0):
        tree_blk_active_out[worldid, bi] = False
        return
      diag = qH_in[worldid, M_rowadr[g0] + M_rownnz[g0] - 1] + d_fold
      if wp.static(has_efmK):
        rownnz = efm_K_rownnz[g0]
        if rownnz > 0:
          idx = _find_csr_col(efm_K_rowadr[g0], rownnz, g0, efm_K_colind)
          if idx >= 0:
            diag += efm_K_val_in[worldid, idx]
      if not (diag > MJ_MINVAL):
        tree_blk_active_out[worldid, bi] = False
        return
      tree_blk_val_out[worldid, off] = 1.0 / wp.sqrt(diag)
      tree_blk_active_out[worldid, bi] = True
      return

    bn = tree_dofnum[t]
    touched = bool(False)
    for r in range(bn):
      if tw_diag_in[worldid, g0 + r] > 0.0:
        touched = True
        break
    if not touched:
      tree_blk_active_out[worldid, bi] = False
      return
    for r in range(bn):
      d_fold = tw_diag_in[worldid, g0 + r]
      if d_fold != 0.0:
        tree_blk_val_out[worldid, off + (r * (r + 1)) // 2 + r] += d_fold
    for i in range(bn):
      i_off = off + (i * (i + 1)) // 2
      for j in range(i):
        j_off = off + (j * (j + 1)) // 2
        s = tree_blk_val_out[worldid, i_off + j]
        for k in range(j):
          s -= tree_blk_val_out[worldid, i_off + k] * tree_blk_val_out[worldid, j_off + k]
        tree_blk_val_out[worldid, i_off + j] = s * tree_blk_val_out[worldid, j_off + j]
      s = tree_blk_val_out[worldid, i_off + i]
      for k in range(i):
        lik = tree_blk_val_out[worldid, i_off + k]
        s -= lik * lik
      if not (s > MJ_MINVAL):
        tree_blk_active_out[worldid, bi] = False
        return
      tree_blk_val_out[worldid, i_off + i] = 1.0 / wp.sqrt(s)
    tree_blk_active_out[worldid, bi] = True

  return kernel


@wp.kernel
def _eff_zero_covered_dofs(
  # Model:
  efm_dofid: wp.array[int],
  # Out:
  vec_out: wp.array2d[float],
):
  worldid, k = wp.tid()
  i = efm_dofid[k]
  vec_out[worldid, i] = 0.0
  vec_out[worldid, i + 1] = 0.0
  vec_out[worldid, i + 2] = 0.0


@wp.kernel
def _eff_invert_covered_fold_diag(
  # Model:
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  efm_K_rownnz: wp.array[int],
  efm_K_rowadr: wp.array[int],
  efm_K_colind: wp.array[int],
  efm_dofid: wp.array[int],
  # Data in:
  qH_in: wp.array2d[float],
  efm_K_val_in: wp.array2d[float],
  # In:
  tw_diag_in: wp.array2d[float],
  # Out:
  tw_diag_out: wp.array2d[float],
):
  worldid, k = wp.tid()
  i = efm_dofid[k]
  for r in range(3):
    row = i + r
    diag = qH_in[worldid, M_rowadr[row] + M_rownnz[row] - 1] + tw_diag_in[worldid, row]
    rownnz = efm_K_rownnz[row]
    if rownnz > 0:
      idx = _find_csr_col(efm_K_rowadr[row], rownnz, row, efm_K_colind)
      if idx >= 0:
        diag += efm_K_val_in[worldid, idx]
    tw_diag_out[worldid, row] = 1.0 / wp.max(MJ_MINVAL, diag)


@wp.kernel
def _eff_apply_covered_fold_diag(
  # Model:
  efm_dofid: wp.array[int],
  # In:
  vec_in: wp.array2d[float],
  tw_diag_in: wp.array2d[float],
  # Out:
  res_out: wp.array2d[float],
):
  worldid, k = wp.tid()
  i = efm_dofid[k]
  res_out[worldid, i] = vec_in[worldid, i] * tw_diag_in[worldid, i]
  res_out[worldid, i + 1] = vec_in[worldid, i + 1] * tw_diag_in[worldid, i + 1]
  res_out[worldid, i + 2] = vec_in[worldid, i + 2] * tw_diag_in[worldid, i + 2]


@wp.kernel
def _eff_apply_covered_and_tree_blks(
  # Model:
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  nefmdof: int,
  efm_dofid: wp.array[int],
  efm_tree_id: wp.array[int],
  efm_tree_off: wp.array[int],
  # In:
  vec_in: wp.array2d[float],
  tw_diag_in: wp.array2d[float],
  tree_blk_val_in: wp.array2d[float],
  tree_blk_active_in: wp.array2d[bool],
  # Out:
  res_out: wp.array2d[float],
):
  """Applies inverted covered-triple diagonals and factored uncovered tree Cholesky solves."""
  worldid, tid = wp.tid()
  if tid < nefmdof:
    i = efm_dofid[tid]
    res_out[worldid, i] = vec_in[worldid, i] * tw_diag_in[worldid, i]
    res_out[worldid, i + 1] = vec_in[worldid, i + 1] * tw_diag_in[worldid, i + 1]
    res_out[worldid, i + 2] = vec_in[worldid, i + 2] * tw_diag_in[worldid, i + 2]
    return
  bi = tid - nefmdof
  if not tree_blk_active_in[worldid, bi]:
    return
  t = efm_tree_id[bi]
  g0 = tree_dofadr[t]
  bn = tree_dofnum[t]
  off = efm_tree_off[bi]
  for i in range(bn):
    i_off = off + (i * (i + 1)) // 2
    s = vec_in[worldid, g0 + i]
    for j in range(i):
      s -= tree_blk_val_in[worldid, i_off + j] * res_out[worldid, g0 + j]
    res_out[worldid, g0 + i] = s * tree_blk_val_in[worldid, i_off + i]
  for _i in range(bn):
    i = bn - 1 - _i
    i_off = off + (i * (i + 1)) // 2
    s = res_out[worldid, g0 + i]
    for j in range(i + 1, bn):
      j_off = off + (j * (j + 1)) // 2
      s -= tree_blk_val_in[worldid, j_off + i] * res_out[worldid, g0 + j]
    res_out[worldid, g0 + i] = s * tree_blk_val_in[worldid, i_off + i]


@event_scope
def eff_prec_fold(
  m: Model,
  d: Data,
  tw_diag: Optional[wp.array] = None,
  tree_blk_val: Optional[wp.array] = None,
  tree_blk_active: Optional[wp.array] = None,
  efm_con: Optional[tuple] = None,
):
  """Folds efc curvature into tw_diag and uncovered tree Cholesky blocks."""
  if tw_diag is None:
    return
  tw_diag.zero_()
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  use_tree_blk = tree_blk_val is not None and tree_blk_active is not None and m.nefmdof > 0 and m.nefm_tree_blk > 0
  has_offdiag = use_tree_blk and m.nefm_tree_val > m.nefm_tree_blk
  off_cap = m.nefm_tree_val - m.nefm_tree_blk
  blk_out = tree_blk_val if has_offdiag else tw_diag

  if has_offdiag:
    wp.launch(
      _eff_tree_blk_init(m.nefmK > 0),
      dim=(d.nworld, m.nefm_tree_blk),
      inputs=[
        m.tree_dofadr,
        m.tree_dofnum,
        m.M_rownnz,
        m.M_rowadr,
        m.M_colind,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        m.efm_tree_id,
        m.efm_tree_off,
        d.qH,
        d.efm_K_val,
      ],
      outputs=[tree_blk_val],
    )
    if m.max_ten_J_rownnz > 1:
      ten_rec = min(m.max_ten_J_rownnz * (m.max_ten_J_rownnz - 1) // 2, off_cap) if det_atomics else 0
      wp.launch(
        _eff_fold_tree_blk_tendon(ten_rec, det_atomics),
        dim=(d.nworld, m.ntendon),
        inputs=[
          m.tree_dofadr,
          m.tree_dofnum,
          m.ten_J_rownnz,
          m.ten_J_rowadr,
          m.ten_J_colind,
          m.efm_tree_id,
          m.efm_tree_off,
          m.efm_dof2blk,
          d.ten_J,
          d.efm_ts,
        ],
        outputs=[tree_blk_val],
      )
    wp.launch(
      _eff_fold_tree_blk_actuator(off_cap if det_atomics else 0, det_atomics),
      dim=(d.nworld, m.nactuator),
      inputs=[
        m.tree_dofadr,
        m.tree_dofnum,
        m.efm_tree_id,
        m.efm_tree_off,
        m.efm_dof2blk,
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
        d.actuator_moment,
        d.efm_as,
      ],
      outputs=[tree_blk_val],
    )
    if m.nflexrodedge > 0 and not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)):
      wp.launch(
        _eff_fold_tree_blk_rod_twist(m.nflexrodedge if det_atomics else 0, det_atomics),
        dim=(d.nworld, m.nflex),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_dofadr,
          m.tree_dofadr,
          m.flex_bendingadr,
          m.flex_bending,
          m.flex_damping,
          m.flex_rigid,
          m.efm_tree_id,
          m.efm_tree_off,
          m.efm_dof2blk,
          m.flex_rod_has_twist,
          m.flex_rod_edgeadr,
          m.flex_rodedge_jnt,
        ],
        outputs=[tree_blk_val],
      )

  if m.is_sparse:
    # Per-row off-diagonal write bound (m.efm_tree_row_off <= off_cap) avoids sizing
    # DeterminismType.ATOMICS scatter buffers by the whole-model tree-block budget.
    efc_rec = (m.nv + (m.efm_tree_row_off if has_offdiag else 0)) if det_atomics else 0
    wp.launch(
      _eff_fold_efc_sparse(efc_rec, has_offdiag, det_atomics),
      dim=(d.nworld, d.njmax),
      inputs=[
        m.tree_dofadr,
        m.tree_dofnum,
        m.efm_tree_id,
        m.efm_tree_off,
        m.efm_dof2blk,
        d.nefc,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        d.efc.J_colind,
        d.efc.J,
        d.efc.D,
      ],
      outputs=[tw_diag, blk_out],
    )
  else:
    wp.launch(
      _eff_fold_tw_diag_efc_dense,
      dim=(d.nworld, m.nv),
      inputs=[d.nefc, d.efc.J, d.efc.D],
      outputs=[tw_diag],
    )
    if has_offdiag:
      wp.launch(
        _eff_fold_tree_blk_efc_dense(enable_sleep),
        dim=(d.nworld, m.nefm_tree_blk),
        inputs=[
          m.tree_dofadr,
          m.tree_dofnum,
          m.efm_tree_id,
          m.efm_tree_off,
          d.nefc,
          d.tree_awake,
          d.efc.J,
          d.efc.D,
          tw_diag,
        ],
        outputs=[tree_blk_val],
      )

  if has_efm_con(m, efm_con):
    efm_con_dof, efm_con_val, efm_con_scale, efm_con_nnz, con_stride, con_max_dof, con_worldid, con_count, con_dim = (
      unpack_efm_con(m, d, efm_con)
    )
    con_row_rec = con_max_dof
    if has_offdiag:
      con_row_rec += min(con_max_dof * (con_max_dof - 1) // 2, off_cap)
    wp.launch(
      _eff_fold_contact_rank1(con_row_rec if det_atomics else 0, has_offdiag, det_atomics),
      dim=con_dim,
      inputs=[
        m.tree_dofadr,
        m.tree_dofnum,
        m.efm_tree_id,
        m.efm_tree_off,
        m.efm_dof2blk,
        con_worldid,
        con_count,
        con_stride,
        efm_con_dof,
        efm_con_val,
        efm_con_scale,
        efm_con_nnz,
      ],
      outputs=[tw_diag, blk_out],
    )
  if m.nefmdof > 0:
    wp.launch(
      _eff_invert_covered_fold_diag,
      dim=(d.nworld, m.nefmdof),
      inputs=[
        m.M_rownnz,
        m.M_rowadr,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        m.efm_dofid,
        d.qH,
        d.efm_K_val,
        tw_diag,
      ],
      outputs=[tw_diag],
    )
    if use_tree_blk:
      wp.launch(
        _eff_tree_blk_factor(enable_sleep, not has_offdiag, m.nefmK > 0),
        dim=(d.nworld, m.nefm_tree_blk),
        inputs=[
          m.tree_dofadr,
          m.tree_dofnum,
          m.M_rownnz,
          m.M_rowadr,
          m.efm_K_rownnz,
          m.efm_K_rowadr,
          m.efm_K_colind,
          m.efm_tree_id,
          m.efm_tree_off,
          d.tree_awake,
          d.qH,
          d.efm_K_val,
          tw_diag,
        ],
        outputs=[tree_blk_val, tree_blk_active],
      )


@event_scope
def eff_prec(
  m: Model,
  d: Data,
  res: wp.array2d[float],
  vec: wp.array2d[float],
  x_scratch: Optional[wp.array] = None,
  tw_diag: Optional[wp.array] = None,
  skip: Optional[wp.array] = None,
  chol_scratch: Optional[wp.array] = None,
  tree_blk_val: Optional[wp.array] = None,
  tree_blk_active: Optional[wp.array] = None,
):
  """Preconditions residual using backbone qHLD, folded diagonal, efm_L, or 1D rod twist."""
  has_rod_twist = m.nflexrodedge > 0 and not (
    (m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER)
  )
  has_tw_diag = tw_diag is not None
  tw_in = tw_diag if has_tw_diag else d.qH

  if m.efm_chol_active and not has_tw_diag:
    if chol_scratch is None:
      chol_scratch = wp.empty((d.nworld, 3 * m.nefmdof), dtype=float)
    check_skip = skip is not None
    skip_arr = skip if check_skip else m.body_is_free
    if 3 * m.nefmdof == m.nv and not has_rod_twist:
      wp.launch(
        _eff_chol_solve(check_skip),
        dim=(d.nworld, max(0, m.efm_L_comp_adr.size - 1)),
        inputs=[
          m.efm_L_dofid,
          m.efm_L_rownnz,
          m.efm_L_rowadr,
          m.efm_L_colind,
          m.efm_L_comp_adr,
          d.efm_L_val,
          vec,
          skip_arr,
        ],
        outputs=[chol_scratch, res],
      )
      if m.opt.enableflags & EnableBit.SLEEP:
        wp.launch(
          zero_sleeping_dofs,
          dim=(d.nworld, m.nv),
          inputs=[m.dof_treeid, d.tree_awake],
          outputs=[res],
        )
      return

    # res must not alias vec: the twist and covered solves below read vec after res is written
    if not (m.efm_all_covered_or_twist and has_rod_twist):
      wp.copy(res, vec)
      wp.launch(
        _eff_zero_covered_dofs,
        dim=(d.nworld, m.nefmdof),
        inputs=[m.efm_dofid],
        outputs=[res],
      )
      smooth.solve_LD(m, d, d.qHLD, d.qHDiagInv, res, res, x_scratch=x_scratch)
    if has_rod_twist:
      wp.launch(
        _eff_twist_solve(has_tw_diag),
        dim=(d.nworld, m.nflex),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_dofadr,
          m.dof_treeid,
          m.tree_dofnum,
          m.flex_bendingadr,
          m.flex_bending,
          m.flex_damping,
          m.flex_rigid,
          m.M_rownnz,
          m.M_rowadr,
          m.flex_rod_has_twist,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_jnt,
          d.qH,
          vec,
          tw_in,
        ],
        outputs=[d.flex_rodedge_tridiag, res],
      )
    wp.launch(
      _eff_chol_solve(check_skip),
      dim=(d.nworld, max(0, m.efm_L_comp_adr.size - 1)),
      inputs=[
        m.efm_L_dofid,
        m.efm_L_rownnz,
        m.efm_L_rowadr,
        m.efm_L_colind,
        m.efm_L_comp_adr,
        d.efm_L_val,
        vec,
        skip_arr,
      ],
      outputs=[chol_scratch, res],
    )
    if m.opt.enableflags & EnableBit.SLEEP:
      wp.launch(
        zero_sleeping_dofs,
        dim=(d.nworld, m.nv),
        inputs=[m.dof_treeid, d.tree_awake],
        outputs=[res],
      )
    return

  if has_tw_diag and m.nefmdof > 0:
    if m.nflexrodedge == 0 and 3 * m.nefmdof == m.nv:
      smooth.solve_LD_diag(m, d, tw_diag, res, vec)
      return

    rhs = wp.clone(vec) if res.ptr == vec.ptr else vec
    if res.ptr != rhs.ptr:
      wp.copy(res, rhs)
    wp.launch(
      _eff_zero_covered_dofs,
      dim=(d.nworld, m.nefmdof),
      inputs=[m.efm_dofid],
      outputs=[res],
    )
    smooth.solve_LD(m, d, d.qHLD, d.qHDiagInv, res, res, x_scratch=x_scratch)
    if has_rod_twist:
      wp.launch(
        _eff_twist_solve(has_tw_diag),
        dim=(d.nworld, m.nflex),
        inputs=[
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_dofadr,
          m.dof_treeid,
          m.tree_dofnum,
          m.flex_bendingadr,
          m.flex_bending,
          m.flex_damping,
          m.flex_rigid,
          m.M_rownnz,
          m.M_rowadr,
          m.flex_rod_has_twist,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_jnt,
          d.qH,
          rhs,
          tw_in,
        ],
        outputs=[d.flex_rodedge_tridiag, res],
      )
    if tree_blk_val is not None and tree_blk_active is not None and m.nefm_tree_blk > 0:
      wp.launch(
        _eff_apply_covered_and_tree_blks,
        dim=(d.nworld, m.nefmdof + m.nefm_tree_blk),
        inputs=[
          m.tree_dofadr,
          m.tree_dofnum,
          m.nefmdof,
          m.efm_dofid,
          m.efm_tree_id,
          m.efm_tree_off,
          rhs,
          tw_diag,
          tree_blk_val,
          tree_blk_active,
        ],
        outputs=[res],
      )
    else:
      wp.launch(
        _eff_apply_covered_fold_diag,
        dim=(d.nworld, m.nefmdof),
        inputs=[m.efm_dofid, rhs, tw_diag],
        outputs=[res],
      )
    if m.opt.enableflags & EnableBit.SLEEP:
      wp.launch(
        zero_sleeping_dofs,
        dim=(d.nworld, m.nv),
        inputs=[m.dof_treeid, d.tree_awake],
        outputs=[res],
      )
    return

  smooth.solve_LD(m, d, d.qHLD, d.qHDiagInv, res, vec, x_scratch=x_scratch)
  if has_rod_twist:
    wp.launch(
      _eff_twist_solve(has_tw_diag),
      dim=(d.nworld, m.nflex),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.jnt_dofadr,
        m.dof_treeid,
        m.tree_dofnum,
        m.flex_bendingadr,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.M_rownnz,
        m.M_rowadr,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        d.qH,
        vec,
        tw_in,
      ],
      outputs=[d.flex_rodedge_tridiag, res],
    )
  if m.opt.enableflags & EnableBit.SLEEP:
    wp.launch(
      zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[res],
    )


@event_scope
def eff_solve(
  m: Model,
  d: Data,
  qacc: wp.array2d[float],
  qfrc: Optional[wp.array] = None,
  efm_con: Optional[tuple] = None,
  skip: Optional[wp.array] = None,
  tol_floor: float = 1e-5,
  sph_state: Optional[sph.SphState] = None,
):
  """Solves the effective metric system M_hat * qacc = qfrc_eff."""
  has_spring_or_damper = not ((m.opt.disableflags & DisableBit.SPRING) and (m.opt.disableflags & DisableBit.DAMPER))
  has_efm_tendon = (m.has_tendon_stiffness and not (m.opt.disableflags & DisableBit.SPRING)) or (
    m.has_tendon_damping and not (m.opt.disableflags & DisableBit.DAMPER)
  )
  has_efm_actuator = m.has_efm_actuator and not (m.opt.disableflags & DisableBit.ACTUATION)
  has_ext_efm_con = has_efm_con(m, efm_con)
  has_flex_visc = m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER)
  has_flex_any = (
    has_ext_efm_con
    or has_flex_visc
    or (
      has_spring_or_damper
      and (m.nefmK > 0 or m.nflexrodhinge > 0 or m.has_non_simple_flex or not m.flex_interp_assemblable)
    )
  )

  # Fused per-world PCG kernel for diagonal-qH CSR systems (low actuator count avoids serial
  # tid==0 bottleneck; large nv with small nworld stays on multi-CTA launches for SM occupancy).
  if (
    m.opt.iterations > 0
    and has_flex_any
    and not has_flex_visc
    and d.qHLD.shape[1] == 0
    and m.nefmK > 0
    and not m.efm_chol_active
    and not has_efm_tendon
    and (not has_efm_actuator or m.nactuator <= 4)
    and not m.has_fluid
    and m.nflexrodedge == 0
    and not has_efm_con(m, efm_con)
    and (m.efm_general_csr or (not m.has_non_simple_flex and m.flex_interp_assemblable))
    and not (m.efm_prec_exact and not has_ext_efm_con and skip is None)
    and (m.nv <= 512 or d.nworld >= 32)
  ):
    efm_r = wp.empty((d.nworld, m.nv), dtype=float)
    efm_p = wp.empty((d.nworld, m.nv), dtype=float)
    efm_Ap = wp.empty((d.nworld, m.nv), dtype=float)
    # Wider CTAs for large nv when few worlds cannot fill SMs; cap at 256 for high-nworld occupancy.
    fused_block_dim = (512 if d.nworld < 32 else 256) if m.nv > 256 else m.block_dim.eff_pcg
    wp.launch_tiled(
      _eff_pcg_fused_tiled(
        skip is not None,
        qfrc is None,
        has_efm_actuator,
        bool(m.opt.enableflags & EnableBit.SLEEP),
        int(m.opt.warn_overflow),
      ),
      dim=d.nworld,
      inputs=[
        m.nv,
        m.nactuator,
        m.opt.tolerance,
        m.dof_treeid,
        m.M_rowadr,
        m.efm_K_rownnz,
        m.efm_K_rowadr,
        m.efm_K_colind,
        d.moment_rownnz,
        d.moment_rowadr,
        d.moment_colind,
        d.actuator_moment,
        d.M,
        d.tree_awake,
        d.qHDiagInv,
        d.qfrc_smooth,
        d.efm_c,
        d.efm_diag,
        d.efm_ca,
        d.efm_K_val,
        d.efm_as,
        d.qfrc_smooth if qfrc is None else qfrc,
        m.body_is_free if skip is None else skip,
        m.opt.iterations,
        tol_floor,
      ],
      outputs=[qacc, d.overflow, efm_r, efm_p, efm_Ap],
      block_dim=fused_block_dim,
    )
    return

  efm_r = wp.empty((d.nworld, m.nv), dtype=float) if qfrc is None else None
  if qfrc is None:
    rhs = efm_r
    wp.launch(
      _eff_rhs,
      dim=(d.nworld, m.nv),
      inputs=[
        m.opt.enableflags,
        m.dof_treeid,
        d.tree_awake,
        d.qfrc_smooth,
        d.efm_c,
        d.efm_ca,
      ],
      outputs=[rhs],
    )
  else:
    rhs = qfrc

  if not has_flex_any and not has_efm_tendon and not has_efm_actuator:
    smooth.solve_LD(m, d, d.qHLD, d.qHDiagInv, qacc, rhs)
    if m.opt.enableflags & EnableBit.SLEEP:
      wp.launch(
        zero_sleeping_dofs,
        dim=(d.nworld, m.nv),
        inputs=[m.dof_treeid, d.tree_awake],
        outputs=[qacc],
      )
    return

  solve_ld_scratch = (
    wp.empty((d.nworld, m.nv), dtype=float)
    if (m.opt.deterministic & DeterminismType.ATOMICS) and d.qHLD.shape[1] > m.qLD_block_total
    else None
  )
  if m.efm_prec_exact and not has_ext_efm_con and skip is None and m.opt.iterations > 0:
    eff_prec(m, d, qacc, rhs, x_scratch=solve_ld_scratch)
    return

  if efm_r is None:
    efm_r = wp.empty((d.nworld, m.nv), dtype=float)
  efm_z = wp.empty((d.nworld, m.nv), dtype=float)
  efm_p = wp.empty((d.nworld, m.nv), dtype=float)
  efm_Ap = wp.empty((d.nworld, m.nv), dtype=float)
  efm_rz = wp.empty(d.nworld, dtype=float)
  efm_bn = wp.empty(d.nworld, dtype=float)
  efm_done = wp.empty(d.nworld, dtype=bool)
  efm_nsolving = wp.empty(1, dtype=int)
  efm_iter = wp.empty(1, dtype=int)

  efm_nsolving.fill_(d.nworld)
  efm_iter.zero_()
  # allocated here since _pcg_iteration may run inside wp.capture_while
  flex_scratch = eff_mul_m_scratch(m, d)
  if has_flex_visc and sph_state is None:
    sph_state = sph.sph_build_state(m, d)
  chol_scratch = wp.empty((d.nworld, 3 * m.nefmdof), dtype=float) if m.efm_chol_active else None

  eff_prec(m, d, efm_z, rhs, x_scratch=solve_ld_scratch, skip=skip, chol_scratch=chol_scratch)
  check_skip = skip is not None
  skip_arr = skip if check_skip else efm_done
  wp.launch_tiled(
    _pcg_init_tiled(check_skip),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.nactuator,
      m.ntendon,
      m.opt.enableflags,
      m.dof_treeid,
      d.tree_awake,
      d.efm_ts,
      d.efm_as,
      rhs,
      efm_z,
      has_flex_any,
      has_efm_tendon,
      has_efm_actuator,
      skip_arr,
    ],
    outputs=[qacc, efm_r, efm_p, efm_rz, efm_bn, efm_done, efm_nsolving],
    block_dim=m.block_dim.eff_pcg,
  )

  max_it = m.opt.iterations

  def _pcg_iteration():
    eff_mul_m(m, d, efm_Ap, efm_p, skip=efm_done, efm_con=efm_con, flex_scratch=flex_scratch, sph_state=sph_state)
    wp.launch_tiled(
      _pcg_pAp_step_and_check_tiled,
      dim=d.nworld,
      inputs=[
        m.nv,
        m.opt.tolerance,
        efm_p,
        efm_Ap,
        efm_rz,
        efm_bn,
        efm_done,
        tol_floor,
      ],
      outputs=[
        qacc,
        efm_r,
        efm_done,
        efm_nsolving,
      ],
      block_dim=m.block_dim.eff_pcg,
    )
    eff_prec(
      m,
      d,
      efm_z,
      efm_r,
      x_scratch=solve_ld_scratch,
      skip=efm_done,
      chol_scratch=chol_scratch,
    )
    wp.launch_tiled(
      _pcg_beta_and_p_update_tiled,
      dim=d.nworld,
      inputs=[
        m.nv,
        efm_r,
        efm_z,
        efm_rz,
        efm_done,
        max_it,
      ],
      outputs=[
        efm_p,
        efm_rz,
        efm_nsolving,
        efm_iter,
      ],
      block_dim=m.block_dim.eff_pcg,
    )

  if max_it > 0:
    if m.opt.graph_conditional:
      wp.capture_while(efm_nsolving, while_body=_pcg_iteration)
    else:
      for _ in range(max_it):
        _pcg_iteration()

    wp.launch(
      _pcg_check_convergence_warning(int(m.opt.warn_overflow)),
      dim=d.nworld,
      inputs=[efm_done],
      outputs=[d.overflow],
    )
