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

import dataclasses
import functools
from typing import Optional, Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import island
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import sort
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src import util_misc
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import speculative_enabled
from mujoco.mjx.third_party.mujoco_warp._src.island import ROW_CLASSES
from mujoco.mjx.third_party.mujoco_warp._src.island import ROW_CONTACT
from mujoco.mjx.third_party.mujoco_warp._src.island import ROW_OTHER
from mujoco.mjx.third_party.mujoco_warp._src.island import dense_set
from mujoco.mjx.third_party.mujoco_warp._src.island import dense_stride
from mujoco.mjx.third_party.mujoco_warp._src.island import dsu_union
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_awake_tree
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_discover
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_discover_tendon
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_island
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_island_counted
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_reserve
from mujoco.mjx.third_party.mujoco_warp._src.island import rows_tendon_tree
from mujoco.mjx.third_party.mujoco_warp._src.types import ConstraintType
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepState
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat83f
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8i
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import efc_threads_per_world
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import side_stream
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import tile_sync

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})


@wp.func
def _tendon_awake(
  # Model:
  dof_treeid: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  rowadr: int,
  rownnz: int,
) -> bool:
  for i in range(rownnz):
    t = dof_treeid[ten_J_colind[rowadr + i]]
    if t >= 0 and tree_awake_in[worldid, t] == 1:
      return True
  return False


@wp.func
def _body_pair_awake(
  # Model:
  body_treeid: wp.array[int],
  # Data in:
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  body1: int,
  body2: int,
) -> bool:
  awake1 = body_treeid[body1] >= 0 and body_awake_in[worldid, body1] == SleepState.AWAKE
  awake2 = body_treeid[body2] >= 0 and body_awake_in[worldid, body2] == SleepState.AWAKE
  return awake1 or awake2


@wp.func
def _flex_nodes_awake(
  # Model:
  body_treeid: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  # Data in:
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  flexid: int,
) -> bool:
  nadr = flex_nodeadr[flexid]
  for j in range(flex_nodenum[flexid]):
    b = flex_nodebodyid[nadr + j]
    if body_treeid[b] >= 0 and body_awake_in[worldid, b] == SleepState.AWAKE:
      return True
  return False


@wp.func
def _flex_awake(
  # Model:
  body_treeid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  # Data in:
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  flexid: int,
) -> bool:
  if flex_interp[flexid] != 0:
    return _flex_nodes_awake(body_treeid, flex_nodeadr, flex_nodenum, flex_nodebodyid, body_awake_in, worldid, flexid)
  vadr = flex_vertadr[flexid]
  for j in range(flex_vertnum[flexid]):
    b = flex_vertbodyid[vadr + j]
    if body_treeid[b] >= 0 and body_awake_in[worldid, b] == SleepState.AWAKE:
      return True
  return False


@wp.func
def _add_actuator_efficiency(
  # Model:
  opt_disableactuator: int,
  actuator_efficiency: wp.array2d[wp.vec2],
  actuator_group: wp.array[int],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # Data in:
  actuator_force_in: wp.array2d[float],
  # In:
  worldid: int,
  actid: int,
  disable_actuator: bool,
) -> wp.vec2:
  eta = actuator_efficiency[worldid % actuator_efficiency.shape[0], actid]
  if eta[0] >= 1.0 and eta[1] >= 1.0:
    return wp.vec2(0.0, 0.0)
  if disable_actuator and util_misc.actuator_disabled(opt_disableactuator, actuator_group[actid]):
    return wp.vec2(0.0, 0.0)
  tau_m = actuator_force_in[worldid, actid] * actuator_gear[worldid % actuator_gear.shape[0], actid][0]
  if tau_m == 0.0:
    return wp.vec2(0.0, 0.0)
  mu = support.actuator_efficiency_mu(eta)
  return wp.vec2(mu[0] * wp.abs(tau_m), mu[1] * tau_m)


@wp.kernel
def _zero_constraint_counts(
  # Data out:
  ne_out: wp.array[int],
  nf_out: wp.array[int],
  nl_out: wp.array[int],
  nefc_out: wp.array[int],
  efc_jtdaj_nblock_out: wp.array[int],
  # Out:
  efc_nnz_out: wp.array[int],
):
  worldid = wp.tid()

  # Zero all constraint counters
  ne_out[worldid] = 0
  nf_out[worldid] = 0
  nl_out[worldid] = 0
  nefc_out[worldid] = 0
  efc_jtdaj_nblock_out[worldid] = 0
  efc_nnz_out[worldid] = 0


@wp.func
def _reserve_efc_nnz(
  # Data in:
  nefc_in: wp.array[int],
  njmax_in: int,
  njmax_nnz_in: int,
  # In:
  worldid: int,
  nrow: int,
  rownnz: int,
  # Out:
  efc_nnz_out: wp.array[int],
) -> int:
  """Reserves sparse Jacobian storage for a block of rows that is not yet allocated.

  Storage must be reserved before rows are allocated: a row counted in nefc without storage would
  keep a stale sparse layout from a previous step.

  Returns:
    Address of the reserved storage, or -1 if it does not fit and the rows must be dropped.
  """
  # nefc only grows, so at most this many rows of the block will be allocated below njmax
  nrow = wp.min(nrow, njmax_in - nefc_in[worldid])
  if nrow <= 0:
    return 0

  return _reserve_nnz(njmax_nnz_in, worldid, nrow * rownnz, efc_nnz_out)


@wp.func
def _reserve_nnz(
  # Data in:
  njmax_nnz_in: int,
  # In:
  worldid: int,
  nnz: int,
  # Out:
  efc_nnz_out: wp.array[int],
) -> int:
  """Reserves nnz sparse Jacobian entries, returns their address or -1 if they do not fit."""
  rowadr = wp.atomic_add(efc_nnz_out, worldid, nnz)  # kernel_analyzer: ignore[atomic]
  if rowadr + nnz > njmax_nnz_in:
    return -1
  return rowadr


@cache_kernel
def _efc_nnz_overflow(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    njmax_nnz_in: int,
    # In:
    efc_nnz_in: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
  ):
    worldid = wp.tid()

    # the counter only exceeds njmax_nnz once a reservation failed and its rows were dropped
    if efc_nnz_in[worldid] > njmax_nnz_in:
      if wp.static(bool(warn_overflow & OverflowType.NJMAX_NNZ)):
        wp.printf(
          "njmax_nnz overflow - please increase njmax_nnz beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NJMAX_NNZ (or = 0 for all)\n",
          njmax_nnz_in,
        )
      overflow_out[worldid] = overflow_out[worldid] | OverflowType.NJMAX_NNZ

  return kernel


@wp.func
def _clear_contact_efc_address(
  # In:
  conid: int,
  start: int,
  # Data out:
  contact_efc_address_out: wp.array2d[int],
):
  """Clear the row addresses of a contact from component start on."""
  for dim in range(start, contact_efc_address_out.shape[1]):
    contact_efc_address_out[conid, dim] = -1


@wp.func
def _contact_kbimp(
  # Model:
  opt_disableflags: int,
  # In:
  timestep: float,
  solref: wp.vec2,
  solimp: vec5,
  pos_imp: float,
  is_discrete: bool,
) -> wp.vec3:
  """Computes the constraint (k, b, impedance) from solref/solimp at impedance position pos_imp."""
  timeconst = solref[0]
  dampratio = solref[1]
  dmin = solimp[0]
  dmax = solimp[1]
  width_raw = solimp[2]
  width = width_raw
  mid = solimp[3]
  power = solimp[4]

  if not (opt_disableflags & DisableBit.REFSAFE) and not is_discrete:
    timeconst = wp.max(timeconst, 2.0 * timestep)

  dmin = wp.clamp(dmin, types.MJ_MINIMP, types.MJ_MAXIMP)
  dmax = wp.clamp(dmax, types.MJ_MINIMP, types.MJ_MAXIMP)
  width = wp.max(types.MJ_MINVAL, width)
  mid = wp.clamp(mid, types.MJ_MINIMP, types.MJ_MAXIMP)
  power = wp.max(1.0, power)

  # see https://mujoco.readthedocs.io/en/latest/modeling.html#solver-parameters
  dmax_sq = dmax * dmax
  # use a branch because Warp differentiates both wp.where operands; the unused time-constant
  # formula for direct-format solref can divide by zero or produce NaN gradients
  if solref[0] <= 0.0:
    k = -solref[0] / wp.max(types.MJ_MINVAL, dmax_sq)
  else:
    k = 1.0 / wp.max(types.MJ_MINVAL, dmax_sq * timeconst * timeconst * dampratio * dampratio)
  if solref[1] <= 0.0:
    b = -solref[1] / wp.max(types.MJ_MINVAL, dmax)
  else:
    b = 2.0 / wp.max(types.MJ_MINVAL, dmax * timeconst)

  imp_x = wp.abs(pos_imp) / width
  # evaluate only the active polynomial because the unused branch can raise FE_INVALID or produce
  # NaN gradients; the constant branch gives zero gradient at and beyond the transition endpoints
  if dmin == dmax or width_raw <= types.MJ_MINVAL:
    imp = 0.5 * (dmin + dmax)
  elif imp_x <= 0.0:
    imp = dmin
  elif imp_x >= 1.0:
    imp = dmax
  elif power == 1.0:
    imp = dmin + imp_x * (dmax - dmin)
  elif imp_x <= mid:
    imp_y = (1.0 / wp.pow(mid, power - 1.0)) * wp.pow(imp_x, power)
    imp = wp.clamp(dmin + imp_y * (dmax - dmin), dmin, dmax)
  else:
    imp_y = 1.0 - (1.0 / wp.pow(1.0 - mid, power - 1.0)) * wp.pow(1.0 - imp_x, power)
    imp = wp.clamp(dmin + imp_y * (dmax - dmin), dmin, dmax)

  return wp.vec3(k, b, imp)


@wp.func
def _efc_D(invweight: float, imp: float) -> float:
  return 1.0 / wp.max(invweight * (1.0 - imp) / imp, types.MJ_MINVAL)


@wp.func
def _efc_row(
  # Model:
  opt_disableflags: int,
  # In:
  worldid: int,
  timestep: float,
  efcid: int,
  pos_aref: float,
  pos_imp: float,
  invweight: float,
  solref: wp.vec2,
  solimp: vec5,
  margin: float,
  vel: float,
  frictionloss: float,
  type: int,
  id: int,
  is_discrete: bool,
  aref_shift: float,
  # Out:
  type_out: wp.array2d[int],
  id_out: wp.array2d[int],
  pos_out: wp.array2d[float],
  margin_out: wp.array2d[float],
  D_out: wp.array2d[float],
  vel_out: wp.array2d[float],
  aref_out: wp.array2d[float],
  frictionloss_out: wp.array2d[float],
):
  # calculate kbi
  kbimp = _contact_kbimp(opt_disableflags, timestep, solref, solimp, pos_imp, is_discrete)
  is_friction = type == ConstraintType.FRICTION_DOF or type == ConstraintType.FRICTION_TENDON
  is_friction = is_friction or type == ConstraintType.FRICTION_CAPSTAN
  k = 0.0 if is_friction else kbimp[0]
  b = kbimp[1]
  imp = kbimp[2]

  if is_discrete:
    timestep_sq = timestep * timestep
    # discrete refsafe: a contact or limit row whose spring the step cannot resolve (h^2*K*I > 1)
    if (
      not (opt_disableflags & DisableBit.REFSAFE)
      and solref[0] > 0.0
      and k > 0.0
      and (
        type == ConstraintType.LIMIT_JOINT
        or type == ConstraintType.LIMIT_TENDON
        or type == ConstraintType.CONTACT_FRICTIONLESS
        or type == ConstraintType.CONTACT_PYRAMIDAL
        or type == ConstraintType.CONTACT_ELLIPTIC
      )
    ):
      excess = timestep_sq * k * imp
      if excess > 1.0:
        fmax = math.safe_div(types.MJ_MAXIMP * (1.0 - imp), imp * (1.0 - types.MJ_MAXIMP))
        k = 1.0 / (timestep_sq * imp)
        b = wp.min(b / wp.sqrt(excess), wp.max(0.0, fmax - 2.0) / timestep)

    f = 1.0 + timestep * b + timestep_sq * k * imp
    R0 = wp.max(types.MJ_MINVAL, (1.0 - imp) * invweight / imp)
    Rmin = wp.max(types.MJ_MINVAL, (1.0 - types.MJ_MAXIMP) * invweight / types.MJ_MAXIMP)
    R = wp.max(R0 / f, Rmin)
    D_out[worldid, efcid] = 1.0 / R
    aref = (-k * imp * pos_aref - (b + timestep * k * imp) * vel) / f
    if aref_shift != 0.0:
      # chord-consistent midpoint factor for Jdot*v (avoids f * aref_shift overflow)
      aref -= 0.5 * (1.0 + 1.0 / f) * aref_shift
    aref_out[worldid, efcid] = aref
  else:
    D_out[worldid, efcid] = _efc_D(invweight, imp)
    aref_out[worldid, efcid] = -k * imp * pos_aref - b * vel - aref_shift

  vel_out[worldid, efcid] = vel
  pos_out[worldid, efcid] = pos_aref + margin
  margin_out[worldid, efcid] = margin
  frictionloss_out[worldid, efcid] = frictionloss
  type_out[worldid, efcid] = type
  id_out[worldid, efcid] = id


@wp.func
def _reject_contact_efc(
  # Model:
  is_sparse: bool,
  # Data in:
  njmax_in: int,
  njmax_nnz_in: int,
  # In:
  worldid: int,
  conid: int,
  base_efcid: int,
  ndim: int,
  # Data out:
  contact_efc_address_out: wp.array2d[int],
  efc_type_out: wp.array2d[int],
  efc_id_out: wp.array2d[int],
  efc_J_rownnz_out: wp.array2d[int],
  efc_J_rowadr_out: wp.array2d[int],
  efc_D_out: wp.array2d[float],
  efc_aref_out: wp.array2d[float],
):
  """Reject a contact and clear any efc rows reserved below njmax."""
  for dim in range(ndim):
    contact_efc_address_out[conid, dim] = -1
  for efcid in range(base_efcid, wp.min(base_efcid + ndim, njmax_in)):
    if is_sparse:
      efc_J_rownnz_out[worldid, efcid] = 0
      # place empty rows at the end of CSR storage so row ranges stay non-overlapping
      efc_J_rowadr_out[worldid, efcid] = njmax_nnz_in
    efc_D_out[worldid, efcid] = 0.0
    efc_aref_out[worldid, efcid] = 0.0
    efc_type_out[worldid, efcid] = -1
    efc_id_out[worldid, efcid] = -1


@cache_kernel
def _equality_connect(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    nsite: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    body_invweight0: wp.array2d[wp.vec2],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_parentid: wp.array[int],
    site_bodyid: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_objtype: wp.array[int],
    eq_solref: wp.array2d[wp.vec2],
    eq_solimp: wp.array2d[vec5],
    eq_data: wp.array2d[vec12],
    body_isdofancestor: wp.array2d[int],
    eq_connect_adr: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    eq_active_in: wp.array2d[bool],
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    site_xpos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    body_awake_in: wp.array2d[int],
    cvel_in: wp.array2d[wp.spatial_vector],
    cdof_dot_in: wp.array2d[wp.spatial_vector],
    subtree_linvel_in: wp.array2d[wp.vec3],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    ne_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
  ):
    """Calculates constraint rows for connect equality constraints."""
    worldid, eqconnectid = wp.tid()
    eqid = eq_connect_adr[eqconnectid]

    if not eq_active_in[worldid, eqid]:
      return

    obj1id = eq_obj1id[eqid]
    obj2id = eq_obj2id[eqid]
    is_site = nsite > 0 and eq_objtype[eqid] == types.ObjType.SITE
    body1 = site_bodyid[obj1id] if is_site else obj1id
    body2 = site_bodyid[obj2id] if is_site else obj2id

    if wp.static(enable_sleep):
      if not _body_pair_awake(body_treeid, body_awake_in, worldid, body1, body2):
        return

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    if island_cursor_out:
      rows_tree0 = body_treeid[body1]
      rows_tree1 = body_treeid[body2]
      # bodies without a tree are in no island: MuJoCo makes no rows of such a constraint
      if rows_tree0 < 0 and rows_tree1 < 0:
        return

    data = eq_data[worldid % eq_data.shape[0], eqid]
    anchor1 = wp.vec3f(data[0], data[1], data[2])
    anchor2 = wp.vec3f(data[3], data[4], data[5])

    if is_site:
      pos1 = site_xpos_in[worldid, obj1id]
      pos2 = site_xpos_in[worldid, obj2id]
    else:
      pos1 = xpos_in[worldid, body1] + math.quat_to_mat(xquat_in[worldid, body1]) @ anchor1
      pos2 = xpos_in[worldid, body2] + math.quat_to_mat(xquat_in[worldid, body2]) @ anchor2

    # error is difference in global positions
    pos = pos1 - pos2

    rownnz = int(0)
    rowadr = int(0)
    da1 = int(-1)
    da2 = int(-1)
    if wp.static(is_sparse):
      # TODO(team): pre-compute number of non-zeros
      # keep body1 and body2 for body_invweight0 lookup
      weld1 = body_weldid[body1]
      weld2 = body_weldid[body2]
      da1 = int(body_dofadr[weld1] + body_dofnum[weld1] - 1)
      da2 = int(body_dofadr[weld2] + body_dofnum[weld2] - 1)

      # count non-zeros
      pda1 = da1
      pda2 = da2
      while pda1 >= 0 or pda2 >= 0:
        da = wp.max(pda1, pda2)
        if pda1 == da:
          pda1 = dof_parentid[pda1]
        if pda2 == da:
          pda2 = dof_parentid[pda2]
        rownnz += 1

      if not island_cursor_out:
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 3, rownnz, efc_nnz_out)
        if rowadr < 0:
          return

    wp.atomic_add(ne_out, worldid, 3)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows = rows_island_counted(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        3,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
        island_count_out,
      )
      efcid = rows[0]
      srow = rows[1]
    else:
      efcid = wp.atomic_add(nefc_out, worldid, 3)  # kernel_analyzer: ignore[atomic]

    if efcid >= njmax_in:
      return

    # rows past njmax are dropped
    nrow = wp.min(3, njmax_in - efcid)

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr = rows_reserve(worldid, efcid, 3, wp.where(empty, 0, rownnz), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcid
        efc_jtdaj_nrow_out[worldid, jgid] = nrow

    # compute Jacobian difference (opposite of contact: 0 - 1)
    Jqvel = wp.vec3f(0.0, 0.0, 0.0)
    Jdotv = wp.vec3f(0.0, 0.0, 0.0)

    if wp.static(is_sparse):
      for i in range(3):
        if i < nrow:
          # a row without storage keeps the address the layout gave it
          efc_J_rowadr_out[worldid, efcid + i] = wp.where(empty, rowadr, rowadr + i * rownnz)
          efc_J_rownnz_out[worldid, efcid + i] = wp.where(empty, 0, rownnz)

      # compute J and colind
      nnz = int(0)
      while da1 >= 0 or da2 >= 0:
        da = wp.max(da1, da2)
        if da1 == da:
          da1 = dof_parentid[da1]
        if da2 == da:
          da2 = dof_parentid[da2]

        jacp1, _ = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos1,
          body1,
          da,
          worldid,
        )
        jacp2, _ = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos2,
          body2,
          da,
          worldid,
        )
        j1mj2 = jacp1 - jacp2

        jacp1_dot, _ = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos1,
          body1,
          da,
          worldid,
        )
        jacp2_dot, _ = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos2,
          body2,
          da,
          worldid,
        )
        j1mj2_dot = jacp1_dot - jacp2_dot

        # constant indices keep j1mj2 in registers
        for i in range(3):
          if i < nrow:
            if not empty:
              sparseid = rowadr + i * rownnz + nnz
              efc_J_colind_out[worldid, 0, sparseid] = da
              efc_J_out[worldid, 0, sparseid] = j1mj2[i]
            dense_set(worldid, srow, i, da, j1mj2[i], dof_densecol_in, efc_J_out)

        qvel = qvel_in[worldid, da]
        Jqvel += j1mj2 * qvel
        Jdotv += j1mj2_dot * qvel

        nnz += 1
    else:
      # TODO(team): dof tree traversal
      for dofid in range(nv):
        jacp1, _ = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos1,
          body1,
          dofid,
          worldid,
        )
        jacp2, _ = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos2,
          body2,
          dofid,
          worldid,
        )
        j1mj2 = jacp1 - jacp2

        jacp1_dot, _ = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos1,
          body1,
          dofid,
          worldid,
        )
        jacp2_dot, _ = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos2,
          body2,
          dofid,
          worldid,
        )
        j1mj2_dot = jacp1_dot - jacp2_dot

        for i in range(3):
          if i < nrow:
            efc_J_out[worldid, efcid + i, dofid] = j1mj2[i]

        qvel = qvel_in[worldid, dofid]
        Jqvel += j1mj2 * qvel
        Jdotv += j1mj2_dot * qvel
      for dofid in range(nv, efc_J_out.shape[2]):
        for i in range(nrow):
          efc_J_out[worldid, efcid + i, dofid] = 0.0

    body_invweight0_id = worldid % body_invweight0.shape[0]
    invweight = body_invweight0[body_invweight0_id, body1][0] + body_invweight0[body_invweight0_id, body2][0]
    pos_imp = wp.length(pos)

    solref = eq_solref[worldid % eq_solref.shape[0], eqid]
    solimp = eq_solimp[worldid % eq_solimp.shape[0], eqid]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    for i in range(nrow):
      efcidi = efcid + i

      _efc_row(
        opt_disableflags,
        worldid,
        timestep,
        efcidi,
        pos[i],
        pos_imp,
        invweight,
        solref,
        solimp,
        0.0,
        Jqvel[i],
        0.0,
        ConstraintType.EQUALITY,
        eqid,
        is_discrete,
        Jdotv[i],
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )

  return kernel


@cache_kernel
def _equality_joint(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    qpos0: wp.array2d[float],
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    dof_treeid: wp.array[int],
    dof_invweight0: wp.array2d[float],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_solref: wp.array2d[wp.vec2],
    eq_solimp: wp.array2d[vec5],
    eq_data: wp.array2d[vec12],
    eq_jnt_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    qvel_in: wp.array2d[float],
    eq_active_in: wp.array2d[bool],
    body_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    ne_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
  ):
    worldid, eqjntid = wp.tid()
    eqid = eq_jnt_adr[eqjntid]

    if not eq_active_in[worldid, eqid]:
      return

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    jntid_1 = eq_obj1id[eqid]
    jntid_2 = eq_obj2id[eqid]

    if wp.static(enable_sleep):
      s1 = body_awake_in[worldid, jnt_bodyid[jntid_1]]
      s2 = body_awake_in[worldid, jnt_bodyid[jntid_2]] if jntid_2 >= 0 else SleepState.STATIC
      if s1 != SleepState.AWAKE and s2 != SleepState.AWAKE:
        return

    rownnz = int(0)
    rowadr = int(0)
    if wp.static(is_sparse):
      rownnz = wp.where(jntid_2 > -1, 2, 1)
      if not island_cursor_out:
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 1, rownnz, efc_nnz_out)
        if rowadr < 0:
          return

    wp.atomic_add(ne_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows_tree0 = dof_treeid[jnt_dofadr[jntid_1]]
      if jntid_2 >= 0:
        rows_tree1 = dof_treeid[jnt_dofadr[jntid_2]]
      rows = rows_island_counted(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        1,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
        island_count_out,
      )
      efcid = rows[0]
      srow = rows[1]
    else:
      efcid = wp.atomic_add(nefc_out, worldid, 1)  # kernel_analyzer: ignore[atomic]

    if efcid >= njmax_in:
      return

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr = rows_reserve(worldid, efcid, 1, wp.where(empty, 0, rownnz), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcid
        efc_jtdaj_nrow_out[worldid, jgid] = 1

    data = eq_data[worldid % eq_data.shape[0], eqid]
    dofadr1 = jnt_dofadr[jntid_1]
    qposadr1 = jnt_qposadr[jntid_1]
    qpos0_id = worldid % qpos0.shape[0]
    dof_invweight0_id = worldid % dof_invweight0.shape[0]

    if wp.static(is_sparse):
      efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, rownnz)
      efc_J_rowadr_out[worldid, efcid] = rowadr
      if not empty:
        efc_J_colind_out[worldid, 0, rowadr] = dofadr1
        efc_J_out[worldid, 0, rowadr] = 1.0
      dense_set(worldid, srow, 0, dofadr1, 1.0, dof_densecol_in, efc_J_out)
    else:
      for i in range(efc_J_out.shape[2]):
        efc_J_out[worldid, efcid, i] = 0.0
      efc_J_out[worldid, efcid, dofadr1] = 1.0

    if jntid_2 > -1:
      # Two joint constraint
      qposadr2 = jnt_qposadr[jntid_2]
      dofadr2 = jnt_dofadr[jntid_2]
      dif = qpos_in[worldid, qposadr2] - qpos0[qpos0_id, qposadr2]

      rhs, deriv_2 = util_misc.equality_polynomial(data, dif)

      pos = qpos_in[worldid, qposadr1] - qpos0[qpos0_id, qposadr1] - rhs
      Jqvel = qvel_in[worldid, dofadr1] - qvel_in[worldid, dofadr2] * deriv_2
      invweight = dof_invweight0[dof_invweight0_id, dofadr1] + dof_invweight0[dof_invweight0_id, dofadr2]

      if wp.static(is_sparse):
        sparseid = rowadr + 1
        if not empty:
          efc_J_colind_out[worldid, 0, sparseid] = dofadr2
          efc_J_out[worldid, 0, sparseid] = -deriv_2
        dense_set(worldid, srow, 0, dofadr2, -deriv_2, dof_densecol_in, efc_J_out)
      else:
        efc_J_out[worldid, efcid, dofadr2] = -deriv_2
    else:
      # Single joint constraint
      pos = qpos_in[worldid, qposadr1] - qpos0[qpos0_id, qposadr1] - data[0]
      Jqvel = qvel_in[worldid, dofadr1]
      invweight = dof_invweight0[dof_invweight0_id, dofadr1]

    # Update constraint parameters
    _efc_row(
      opt_disableflags,
      worldid,
      opt_timestep[worldid % opt_timestep.shape[0]],
      efcid,
      pos,
      pos,
      invweight,
      eq_solref[worldid % eq_solref.shape[0], eqid],
      eq_solimp[worldid % eq_solimp.shape[0], eqid],
      0.0,
      Jqvel,
      0.0,
      ConstraintType.EQUALITY,
      eqid,
      is_discrete,
      0.0,
      efc_type_out,
      efc_id_out,
      efc_pos_out,
      efc_margin_out,
      efc_D_out,
      efc_vel_out,
      efc_aref_out,
      efc_frictionloss_out,
    )

  return kernel


@cache_kernel
def _equality_tendon(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    dof_treeid: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_solref: wp.array2d[wp.vec2],
    eq_solimp: wp.array2d[vec5],
    eq_data: wp.array2d[vec12],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_length0: wp.array2d[float],
    tendon_invweight0: wp.array2d[float],
    eq_ten_adr: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    eq_active_in: wp.array2d[bool],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    ne_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
  ):
    worldid, eqtenid = wp.tid()
    eqid = eq_ten_adr[eqtenid]

    if not eq_active_in[worldid, eqid]:
      return

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    obj1id = eq_obj1id[eqid]
    obj2id = eq_obj2id[eqid]
    rownnz1 = ten_J_rownnz[obj1id]
    rownnz2 = int(0)
    if obj2id > -1:
      rownnz2 = ten_J_rownnz[obj2id]

    # skip constraints with an empty Jacobian, as MuJoCo does in mj_addConstraint; tendon2's
    # dofs count even when deriv is 0, since MuJoCo's sparse merge keeps them
    if rownnz1 == 0 and rownnz2 == 0:
      return

    rowadr1 = ten_J_rowadr[obj1id]
    rowadr2 = int(0)
    if rownnz2 > 0:
      rowadr2 = ten_J_rowadr[obj2id]

    if wp.static(enable_sleep):
      awake = _tendon_awake(dof_treeid, ten_J_colind, tree_awake_in, worldid, rowadr1, rownnz1)
      if not awake and rownnz2 > 0:
        awake = _tendon_awake(dof_treeid, ten_J_colind, tree_awake_in, worldid, rowadr2, rownnz2)
      if not awake:
        return

    # tendon2's columns are reserved even if deriv is 0, so the row is allocated before the
    # equality parameters are loaded; efc_J_rownnz is set from the nonzeros actually written
    rownnz = int(0)
    rowadr = int(0)
    if wp.static(is_sparse):
      # TODO(team): pre-compute rownnz
      # count unique dofs
      p1, p2 = int(0), int(0)
      while p1 < rownnz1 or p2 < rownnz2:
        col1 = nv
        col2 = nv
        if p1 < rownnz1:
          col1 = ten_J_colind[rowadr1 + p1]
        if p2 < rownnz2:
          col2 = ten_J_colind[rowadr2 + p2]
        if col1 <= col2:
          p1 += 1
        if col2 <= col1:
          p2 += 1
        rownnz += 1

      if not island_cursor_out:
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 1, rownnz, efc_nnz_out)
        if rowadr < 0:
          return

    wp.atomic_add(ne_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows_tree0 = rows_tendon_tree(
        dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_island_in, -1, worldid, eq_obj1id[eqid]
      )
      if rows_tree0 < 0:
        rows_tree0 = rows_tendon_tree(
          dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_island_in, -1, worldid, eq_obj2id[eqid]
        )
      rows = rows_island_counted(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        1,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
        island_count_out,
      )
      efcid = rows[0]
      srow = rows[1]
    else:
      efcid = wp.atomic_add(nefc_out, worldid, 1)  # kernel_analyzer: ignore[atomic]

    if efcid >= njmax_in:
      return

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr = rows_reserve(worldid, efcid, 1, wp.where(empty, 0, rownnz), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcid
        efc_jtdaj_nrow_out[worldid, jgid] = 1

    if wp.static(is_sparse):
      efc_J_rowadr_out[worldid, efcid] = rowadr

    data = eq_data[worldid % eq_data.shape[0], eqid]
    solref = eq_solref[worldid % eq_solref.shape[0], eqid]
    solimp = eq_solimp[worldid % eq_solimp.shape[0], eqid]
    tendon_length0_id = worldid % tendon_length0.shape[0]
    tendon_invweight0_id = worldid % tendon_invweight0.shape[0]
    pos1 = ten_length_in[worldid, obj1id] - tendon_length0[tendon_length0_id, obj1id]

    if obj2id > -1:
      invweight = tendon_invweight0[tendon_invweight0_id, obj1id] + tendon_invweight0[tendon_invweight0_id, obj2id]

      pos2 = ten_length_in[worldid, obj2id] - tendon_length0[tendon_length0_id, obj2id]

      rhs, deriv = util_misc.equality_polynomial(data, pos2)
      pos = pos1 - rhs
    else:
      invweight = tendon_invweight0[tendon_invweight0_id, obj1id]
      pos = pos1 - data[0]
      deriv = 0.0

    ptr1 = int(0)
    ptr2 = int(0)

    Jqvel = float(0.0)

    nnz = int(0)
    for i in range(nv):
      J = float(0.0)
      if ptr1 < rownnz1:
        sparseid1 = rowadr1 + ptr1
        if ten_J_colind[sparseid1] == i:
          J = ten_J_in[worldid, sparseid1]
          ptr1 += 1

      if deriv != 0.0 and ptr2 < rownnz2:
        sparseid2 = rowadr2 + ptr2
        if ten_J_colind[sparseid2] == i:
          J += ten_J_in[worldid, sparseid2] * -deriv
          ptr2 += 1

      if wp.static(is_sparse):
        if J != 0.0:
          sparseid = rowadr + nnz
          if not empty:
            efc_J_colind_out[worldid, 0, sparseid] = i
            efc_J_out[worldid, 0, sparseid] = J
          dense_set(worldid, srow, 0, i, J, dof_densecol_in, efc_J_out)
          nnz += 1
      else:
        efc_J_out[worldid, efcid, i] = J

      Jqvel += J * qvel_in[worldid, i]

    if wp.static(is_sparse):
      efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, nnz)
    else:
      for i in range(nv, efc_J_out.shape[2]):
        efc_J_out[worldid, efcid, i] = 0.0

    _efc_row(
      opt_disableflags,
      worldid,
      opt_timestep[worldid % opt_timestep.shape[0]],
      efcid,
      pos,
      pos,
      invweight,
      solref,
      solimp,
      0.0,
      Jqvel,
      0.0,
      ConstraintType.EQUALITY,
      eqid,
      is_discrete,
      0.0,
      efc_type_out,
      efc_id_out,
      efc_pos_out,
      efc_margin_out,
      efc_D_out,
      efc_vel_out,
      efc_aref_out,
      efc_frictionloss_out,
    )

  return kernel


@cache_kernel
def _equality_flex_alloc(is_sparse: bool, newton: bool, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_edgenum: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flexedge_J_rownnz: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_flex_adr: wp.array[int],
    flex_efcnum: wp.array[int],
    flex_efcnnz: wp.array[int],
    flexedge_efcadr: wp.array[int],
    # Data in:
    eq_active_in: wp.array2d[bool],
    body_awake_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # Data out:
    ne_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_jtdaj_nblock_out: wp.array[int],
    # Out:
    block_out: wp.array2d[wp.vec3i],
    efc_nnz_out: wp.array[int],
  ):
    """Allocates the edge equality rows of a flex as one block.

    block_out holds the first efc row, sparse Jacobian address, and jtdaj block of the rows, or -1
    as first efc row if no rows were allocated.
    """
    worldid, eqflexid = wp.tid()
    block_out[worldid, eqflexid] = wp.vec3i(-1, 0, 0)

    eqid = eq_flex_adr[eqflexid]
    if not eq_active_in[worldid, eqid]:
      return

    flexid = eq_obj1id[eqid]
    if wp.static(enable_sleep):
      if not _flex_awake(
        body_treeid,
        flex_interp,
        flex_nodeadr,
        flex_nodenum,
        flex_vertadr,
        flex_vertnum,
        flex_nodebodyid,
        flex_vertbodyid,
        body_awake_in,
        worldid,
        flexid,
      ):
        return
    nrow = flex_efcnum[flexid]
    if nrow == 0:
      return

    rowadr = int(0)
    if wp.static(is_sparse):
      # nefc only grows, so at most this many rows of the block will be allocated below njmax
      nfit = wp.min(nrow, njmax_in - nefc_out[worldid])
      if nfit > 0:
        nnz = int(0)
        if nfit < nrow:
          edgeadr = flex_edgeadr[flexid]
          for edgeid in range(edgeadr, edgeadr + flex_edgenum[flexid]):
            row = flexedge_efcadr[edgeid]
            if row >= 0 and row < nfit:
              nnz += flexedge_J_rownnz[edgeid]
        else:
          nnz = flex_efcnnz[flexid]
        rowadr = _reserve_nnz(njmax_nnz_in, worldid, nnz, efc_nnz_out)
        if rowadr < 0:
          return

    wp.atomic_add(ne_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]
    efcid = wp.atomic_add(nefc_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]
    if efcid >= njmax_in:
      return

    jtdajadr = int(0)
    if wp.static(is_sparse and newton):
      jtdajadr = wp.atomic_add(efc_jtdaj_nblock_out, worldid, wp.min(nrow, njmax_in - efcid))  # kernel_analyzer: ignore[atomic]

    block_out[worldid, eqflexid] = wp.vec3i(efcid, rowadr, jtdajadr)

  return kernel


@cache_kernel
def _equality_flex(is_sparse: bool, newton: bool, is_discrete: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    flex_edgeadr: wp.array[int],
    flex_edgenum: wp.array[int],
    flexedge_length0: wp.array[float],
    flexedge_invweight0: wp.array[float],
    flexedge_J_rownnz: wp.array[int],
    flexedge_J_rowadr: wp.array[int],
    flexedge_J_colind: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_solref: wp.array2d[wp.vec2],
    eq_solimp: wp.array2d[vec5],
    eq_flex_adr: wp.array[int],
    flexedge_efcadr: wp.array[int],
    flexedge_efcnnzadr: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    flexedge_J_in: wp.array2d[float],
    flexedge_length_in: wp.array2d[float],
    njmax_in: int,
    # In:
    block_in: wp.array2d[wp.vec3i],
    # Data out:
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
  ):
    worldid, eqflexid, edgeid = wp.tid()

    # rows were allocated by _equality_flex_alloc
    block = block_in[worldid, eqflexid]
    if block[0] < 0:
      return

    eqid = eq_flex_adr[eqflexid]
    flexid = eq_obj1id[eqid]
    edgeadr = flex_edgeadr[flexid]
    if edgeid < edgeadr or edgeid >= edgeadr + flex_edgenum[flexid]:
      return

    # rigid edges, edges without DOFs and interpolated flexes have no rows
    row = flexedge_efcadr[edgeid]
    if row < 0:
      return

    efcid = block[0] + row
    if efcid >= njmax_in:
      return

    if wp.static(is_sparse and newton):
      jgid = block[2] + row
      efc_jtdaj_adr_out[worldid, jgid] = efcid
      efc_jtdaj_nrow_out[worldid, jgid] = 1

    rownnz = flexedge_J_rownnz[edgeid]
    efc_rowadr = int(0)
    if wp.static(is_sparse):
      efc_rowadr = block[1] + flexedge_efcnnzadr[edgeid]

    pos = flexedge_length_in[worldid, edgeid] - flexedge_length0[edgeid]
    solref = eq_solref[worldid % eq_solref.shape[0], eqid]
    solimp = eq_solimp[worldid % eq_solimp.shape[0], eqid]

    Jqvel = float(0.0)

    flex_rowadr = flexedge_J_rowadr[edgeid]

    if wp.static(is_sparse):
      efc_J_rownnz_out[worldid, efcid] = rownnz
      efc_J_rowadr_out[worldid, efcid] = efc_rowadr
      for i in range(rownnz):
        flex_sparseid = flex_rowadr + i
        efc_sparseid = efc_rowadr + i
        colind = flexedge_J_colind[flex_sparseid]
        J = flexedge_J_in[worldid, flex_sparseid]
        efc_J_colind_out[worldid, 0, efc_sparseid] = colind
        efc_J_out[worldid, 0, efc_sparseid] = J
        Jqvel += J * qvel_in[worldid, colind]
    else:
      for i in range(efc_J_out.shape[2]):
        efc_J_out[worldid, efcid, i] = 0.0
      for i in range(rownnz):
        flex_sparseid = flex_rowadr + i
        colind = flexedge_J_colind[flex_sparseid]
        J = flexedge_J_in[worldid, flex_sparseid]
        efc_J_out[worldid, efcid, colind] = J
        Jqvel += J * qvel_in[worldid, colind]

    _efc_row(
      opt_disableflags,
      worldid,
      opt_timestep[worldid % opt_timestep.shape[0]],
      efcid,
      pos,
      pos,
      flexedge_invweight0[edgeid],
      solref,
      solimp,
      0.0,
      Jqvel,
      0.0,
      ConstraintType.EQUALITY,
      eqid,
      is_discrete,
      0.0,
      efc_type_out,
      efc_id_out,
      efc_pos_out,
      efc_margin_out,
      efc_D_out,
      efc_vel_out,
      efc_aref_out,
      efc_frictionloss_out,
    )

  return kernel


@cache_kernel
def _equality_weld(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    nsite: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    body_invweight0: wp.array2d[wp.vec2],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_parentid: wp.array[int],
    site_bodyid: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_objtype: wp.array[int],
    eq_solref: wp.array2d[wp.vec2],
    eq_solimp: wp.array2d[vec5],
    eq_data: wp.array2d[vec12],
    body_isdofancestor: wp.array2d[int],
    eq_wld_adr: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    eq_active_in: wp.array2d[bool],
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    site_xpos_in: wp.array2d[wp.vec3],
    site_xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    body_awake_in: wp.array2d[int],
    cvel_in: wp.array2d[wp.spatial_vector],
    cdof_dot_in: wp.array2d[wp.spatial_vector],
    subtree_linvel_in: wp.array2d[wp.vec3],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    ne_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
  ):
    worldid, eqweldid = wp.tid()
    eqid = eq_wld_adr[eqweldid]

    if not eq_active_in[worldid, eqid]:
      return

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    is_site = eq_objtype[eqid] == types.ObjType.SITE and nsite > 0

    obj1id = eq_obj1id[eqid]
    obj2id = eq_obj2id[eqid]
    body1 = site_bodyid[obj1id] if is_site else obj1id
    body2 = site_bodyid[obj2id] if is_site else obj2id

    if wp.static(enable_sleep):
      if not _body_pair_awake(body_treeid, body_awake_in, worldid, body1, body2):
        return

    if island_cursor_out:
      rows_tree0 = body_treeid[body1]
      rows_tree1 = body_treeid[body2]
      # bodies without a tree are in no island: MuJoCo makes no rows of such a constraint
      if rows_tree0 < 0 and rows_tree1 < 0:
        return

    data = eq_data[worldid % eq_data.shape[0], eqid]
    anchor1 = wp.vec3(data[0], data[1], data[2])
    anchor2 = wp.vec3(data[3], data[4], data[5])
    relpose = wp.quat(data[6], data[7], data[8], data[9])
    torquescale = data[10]

    if is_site:
      pos1 = site_xpos_in[worldid, obj1id]
      pos2 = site_xpos_in[worldid, obj2id]

      quat = site_xquat_in[worldid, obj1id]
      qfull1 = site_xquat_in[worldid, obj2id]
      quat1 = math.quat_inv(qfull1)

    else:
      xquat1 = xquat_in[worldid, body1]
      xquat2 = xquat_in[worldid, body2]
      pos1 = xpos_in[worldid, body1] + math.quat_to_mat(xquat1) @ anchor2
      pos2 = xpos_in[worldid, body2] + math.quat_to_mat(xquat2) @ anchor1

      quat = math.mul_quat(xquat1, relpose)
      quat1 = math.quat_inv(xquat2)

    # compute rotational Jdotv helper quaternions
    omega1 = wp.spatial_top(cvel_in[worldid, body1])
    omega2 = wp.spatial_top(cvel_in[worldid, body2])
    domega = omega1 - omega2

    omega1_q = wp.quat(0.0, omega1[0], omega1[1], omega1[2])
    omega2_q = wp.quat(0.0, omega2[0], omega2[1], omega2[2])
    domega_q = wp.quat(0.0, domega[0], domega[1], domega[2])

    if is_site:
      qdot0r = math.mul_quat(omega1_q, quat) * 0.5
      qdot1 = math.mul_quat(omega2_q, qfull1) * 0.5

      negqdot1 = math.quat_inv(qdot1)
      negq1 = wp.quat(qfull1[0], -qfull1[1], -qfull1[2], -qfull1[3])

    else:
      qdot0 = math.mul_quat(omega1_q, xquat1) * 0.5
      qdot0r = math.mul_quat(qdot0, relpose)
      qdot1 = math.mul_quat(omega2_q, xquat2) * 0.5

      negqdot1 = math.quat_inv(qdot1)
      negq1 = wp.quat(xquat2[0], -xquat2[1], -xquat2[2], -xquat2[3])

    rownnz = int(0)
    rowadr = int(0)
    da1 = int(-1)
    da2 = int(-1)
    if wp.static(is_sparse):
      # TODO(team): pre-compute number of non-zeros
      # keep body1 and body2 for body_invweight0 lookup
      weld1 = body_weldid[body1]
      weld2 = body_weldid[body2]
      da1 = int(body_dofadr[weld1] + body_dofnum[weld1] - 1)
      da2 = int(body_dofadr[weld2] + body_dofnum[weld2] - 1)

      # count non-zeros
      pda1 = da1
      pda2 = da2
      while pda1 >= 0 or pda2 >= 0:
        da = wp.max(pda1, pda2)
        if pda1 == da:
          pda1 = dof_parentid[da]
        if pda2 == da:
          pda2 = dof_parentid[da]
        rownnz += 1

      if not island_cursor_out:
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 6, rownnz, efc_nnz_out)
        if rowadr < 0:
          return

    wp.atomic_add(ne_out, worldid, 6)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows = rows_island_counted(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        6,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
        island_count_out,
      )
      efcid = rows[0]
      srow = rows[1]
    else:
      efcid = wp.atomic_add(nefc_out, worldid, 6)  # kernel_analyzer: ignore[atomic]

    if efcid >= njmax_in:
      return

    # rows past njmax are dropped
    nrow = wp.min(6, njmax_in - efcid)

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr = rows_reserve(worldid, efcid, 6, wp.where(empty, 0, rownnz), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcid
        efc_jtdaj_nrow_out[worldid, jgid] = nrow

    # compute Jacobian difference (opposite of contact: 0 - 1)
    Jqvelp = wp.vec3f(0.0, 0.0, 0.0)
    Jqvelr = wp.vec3f(0.0, 0.0, 0.0)
    Jdotv_p = wp.vec3f(0.0, 0.0, 0.0)
    Jdotv_r0 = wp.vec3f(0.0, 0.0, 0.0)

    if wp.static(is_sparse):
      for i in range(6):
        if i < nrow:
          # a row without storage keeps the address the layout gave it
          efc_J_rowadr_out[worldid, efcid + i] = wp.where(empty, rowadr, rowadr + i * rownnz)
          efc_J_rownnz_out[worldid, efcid + i] = wp.where(empty, 0, rownnz)

      # compute J and colind
      nnz = int(0)
      while da1 >= 0 or da2 >= 0:
        da = wp.max(da1, da2)
        if da1 == da:
          da1 = dof_parentid[da]
        if da2 == da:
          da2 = dof_parentid[da]

        jacp1, jacr1 = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos1,
          body1,
          da,
          worldid,
        )
        jacp2, jacr2 = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos2,
          body2,
          da,
          worldid,
        )

        jacdifp = jacp1 - jacp2

        jacdifr = (jacr1 - jacr2) * torquescale
        jacdifrq = math.mul_quat(math.quat_mul_axis(quat1, jacdifr), quat)
        jacdifr = 0.5 * wp.vec3(jacdifrq[1], jacdifrq[2], jacdifrq[3])

        jacp1_dot, jacr1_dot = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos1,
          body1,
          da,
          worldid,
        )
        jacp2_dot, jacr2_dot = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos2,
          body2,
          da,
          worldid,
        )

        jacdifp_dot = jacp1_dot - jacp2_dot
        jacdifr_dot = jacr1_dot - jacr2_dot

        # constant indices keep jacdifp and jacdifr in registers
        for i in range(3):
          if i < nrow:
            if not empty:
              sparseid = rowadr + i * rownnz + nnz
              efc_J_colind_out[worldid, 0, sparseid] = da
              efc_J_out[worldid, 0, sparseid] = jacdifp[i]
            dense_set(worldid, srow, i, da, jacdifp[i], dof_densecol_in, efc_J_out)
          if 3 + i < nrow:
            if not empty:
              sparseid = rowadr + (3 + i) * rownnz + nnz
              efc_J_colind_out[worldid, 0, sparseid] = da
              efc_J_out[worldid, 0, sparseid] = jacdifr[i]
            dense_set(worldid, srow, 3 + i, da, jacdifr[i], dof_densecol_in, efc_J_out)

        Jqvelp += jacdifp * qvel_in[worldid, da]
        Jqvelr += jacdifr * qvel_in[worldid, da]
        Jdotv_p += jacdifp_dot * qvel_in[worldid, da]
        Jdotv_r0 += jacdifr_dot * qvel_in[worldid, da]

        nnz += 1
    else:
      for dofid in range(nv):
        jacp1, jacr1 = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos1,
          body1,
          dofid,
          worldid,
        )
        jacp2, jacr2 = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          pos2,
          body2,
          dofid,
          worldid,
        )

        jacdifp = jacp1 - jacp2

        for i in range(3):
          if i < nrow:
            efc_J_out[worldid, efcid + i, dofid] = jacdifp[i]

        jacdifr = (jacr1 - jacr2) * torquescale
        jacdifrq = math.mul_quat(math.quat_mul_axis(quat1, jacdifr), quat)
        jacdifr = 0.5 * wp.vec3(jacdifrq[1], jacdifrq[2], jacdifrq[3])

        jacp1_dot, jacr1_dot = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos1,
          body1,
          dofid,
          worldid,
        )
        jacp2_dot, jacr2_dot = support.jac_dot_dof(
          body_parentid,
          body_rootid,
          jnt_type,
          jnt_dofadr,
          dof_bodyid,
          dof_jntid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          pos2,
          body2,
          dofid,
          worldid,
        )

        jacdifp_dot = jacp1_dot - jacp2_dot
        jacdifr_dot = jacr1_dot - jacr2_dot

        for i in range(3):
          if 3 + i < nrow:
            efc_J_out[worldid, efcid + 3 + i, dofid] = jacdifr[i]

        Jqvelp += jacdifp * qvel_in[worldid, dofid]
        Jqvelr += jacdifr * qvel_in[worldid, dofid]
        Jdotv_p += jacdifp_dot * qvel_in[worldid, dofid]
        Jdotv_r0 += jacdifr_dot * qvel_in[worldid, dofid]
      for dofid in range(nv, efc_J_out.shape[2]):
        for i in range(nrow):
          efc_J_out[worldid, efcid + i, dofid] = 0.0

    # error is difference in global position and orientation
    cpos = pos1 - pos2

    crotq = math.mul_quat(quat1, quat)  # copy axis components
    crot = wp.vec3(crotq[1], crotq[2], crotq[3]) * torquescale

    body_invweight0_id = worldid % body_invweight0.shape[0]
    invweight_t = body_invweight0[body_invweight0_id, body1][0] + body_invweight0[body_invweight0_id, body2][0]

    pos_imp = wp.sqrt(wp.length_sq(cpos) + wp.length_sq(crot))

    solref = eq_solref[worldid % eq_solref.shape[0], eqid]
    solimp = eq_solimp[worldid % eq_solimp.shape[0], eqid]

    timestep = opt_timestep[worldid % opt_timestep.shape[0]]

    djrdv_q = wp.quat(0.0, Jdotv_r0[0], Jdotv_r0[1], Jdotv_r0[2])

    # Term 1: negqdot1 * domega * q0r
    t1a = math.mul_quat(negqdot1, domega_q)
    t1 = math.mul_quat(t1a, quat)

    # Term 2: negq1 * djrdv * q0r
    t2a = math.mul_quat(negq1, djrdv_q)
    t2 = math.mul_quat(t2a, quat)

    # Term 3: negq1 * domega * qdot0r
    t3a = math.mul_quat(negq1, domega_q)
    t3 = math.mul_quat(t3a, qdot0r)

    Jdotv_r = wp.vec3(t1[1] + t2[1] + t3[1], t1[2] + t2[2] + t3[2], t1[3] + t2[3] + t3[3]) * 0.5 * torquescale

    for i in range(3):
      if i < nrow:
        _efc_row(
          opt_disableflags,
          worldid,
          timestep,
          efcid + i,
          cpos[i],
          pos_imp,
          invweight_t,
          solref,
          solimp,
          0.0,
          Jqvelp[i],
          0.0,
          ConstraintType.EQUALITY,
          eqid,
          is_discrete,
          Jdotv_p[i],
          efc_type_out,
          efc_id_out,
          efc_pos_out,
          efc_margin_out,
          efc_D_out,
          efc_vel_out,
          efc_aref_out,
          efc_frictionloss_out,
        )

    invweight_r = body_invweight0[body_invweight0_id, body1][1] + body_invweight0[body_invweight0_id, body2][1]

    for i in range(3):
      if 3 + i < nrow:
        _efc_row(
          opt_disableflags,
          worldid,
          timestep,
          efcid + 3 + i,
          crot[i],
          pos_imp,
          invweight_r,
          solref,
          solimp,
          0.0,
          Jqvelr[i],
          0.0,
          ConstraintType.EQUALITY,
          eqid,
          is_discrete,
          Jdotv_r[i],
          efc_type_out,
          efc_id_out,
          efc_pos_out,
          efc_margin_out,
          efc_D_out,
          efc_vel_out,
          efc_aref_out,
          efc_frictionloss_out,
        )

  return kernel


@cache_kernel
def _equality_flexstrain(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    body_invweight0: wp.array2d[wp.vec2],
    dof_bodyid: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_stiffnessadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_node: wp.array[wp.vec3],
    flex_node0: wp.array[wp.vec3],
    flex_stiffness: wp.array[float],
    flex_centered: wp.array[bool],
    eq_obj1id: wp.array[int],
    eq_solref: wp.array2d[wp.vec2],
    eq_solimp: wp.array2d[vec5],
    eq_data: wp.array2d[vec12],
    body_isdofancestor: wp.array2d[int],
    eq_flexstrain_adr: wp.array[int],
    flexstrain_J_rownnz: wp.array[int],
    flexstrain_J_rowadr: wp.array[int],
    flexstrain_J_colind: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    eq_active_in: wp.array2d[bool],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    body_awake_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    flexnode_xpos_in: wp.array2d[wp.vec3],
    # Data out:
    ne_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
  ):
    worldid, eqstrainid = wp.tid()
    eqid = eq_flexstrain_adr[eqstrainid]

    if not eq_active_in[worldid, eqid]:
      return

    f = eq_obj1id[eqid]
    order = flex_interp[f]
    if order <= 0:
      return

    nstart = flex_nodeadr[f]
    if wp.static(enable_sleep):
      if not _flex_nodes_awake(body_treeid, flex_nodeadr, flex_nodenum, flex_nodebodyid, body_awake_in, worldid, f):
        return

    # nodes per cell (trilinear volume: 8)
    npc = int(8)

    # cell indices from eq_data
    data = eq_data[worldid % eq_data.shape[0], eqid]
    ci = int(data[0])
    cj = int(data[1])
    ck = int(data[2])

    cellnum = flex_cellnum[f]
    cy = cellnum[1]
    cz = cellnum[2]
    ny_g = cy + 1
    nz_g = cz + 1

    ndof_cell = 3 * npc

    # read eigenmode data from flex_stiffness
    cell_idx = ci * cy * cz + cj * cz + ck
    k_base = flex_stiffnessadr[f] + cell_idx * ndof_cell * ndof_cell
    neig = int(flex_stiffness[k_base])

    if neig == 0:
      return

    solref = eq_solref[worldid % eq_solref.shape[0], eqid]
    solimp = eq_solimp[worldid % eq_solimp.shape[0], eqid]

    # Compute the corotational quaternion from the deformation gradient at the cell center.
    cell_quat = support.compute_interp_cell_quat(
      flex_node0,
      flexnode_xpos_in,
      1,
      ci,
      cj,
      ck,
      cy,
      cz,
      ny_g,
      nz_g,
      nstart,
      worldid,
    )
    cell_rot = wp.quat_to_matrix(cell_quat)
    cell_rot_inv = wp.transpose(cell_rot)

    # Precompute per-node body metadata, offsets, corotational displacements, and invweight once.
    bodyids = vec8i()
    parentids = vec8i()
    offsets = mat83f()
    displs = mat83f()
    avg_invweight = float(0.0)
    iw_wid = worldid % body_invweight0.shape[0]
    idx_n = int(0)
    for li_n in range(2):
      for lj_n in range(2):
        for lk_n in range(2):
          gidx_n = (ci + li_n) * ny_g * nz_g + (cj + lj_n) * nz_g + (ck + lk_n)
          node_idx = nstart + gidx_n
          bodyid_n = flex_nodebodyid[node_idx]
          bodyids[idx_n] = bodyid_n
          parentids[idx_n] = body_parentid[bodyid_n]
          avg_invweight += body_invweight0[iw_wid, bodyid_n][0]
          xpos_n = flexnode_xpos_in[worldid, node_idx]
          refpos_n = flex_node0[node_idx]
          displ_n = cell_rot_inv * xpos_n - refpos_n
          displs[idx_n] = displ_n
          off_n = xpos_n - subtree_com_in[worldid, body_rootid[bodyid_n]]
          offsets[idx_n] = off_n
          idx_n += 1
    avg_invweight /= float(npc)

    rownnz = flexstrain_J_rownnz[eqstrainid]
    fs_rowadr = flexstrain_J_rowadr[eqstrainid]

    # the eigenmode rows of a cell share their columns: allocate them as one block
    efc_rowadr0 = int(0)
    if wp.static(is_sparse):
      efc_rowadr0 = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, neig, rownnz, efc_nnz_out)
      if efc_rowadr0 < 0:
        return

    wp.atomic_add(ne_out, worldid, neig)  # kernel_analyzer: ignore[atomic]
    efcid0 = wp.atomic_add(nefc_out, worldid, neig)  # kernel_analyzer: ignore[atomic]

    if efcid0 >= njmax_in:
      return

    # rows past njmax are dropped
    nrow = wp.min(neig, njmax_in - efcid0)

    if wp.static(is_sparse and newton):
      jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
      efc_jtdaj_adr_out[worldid, jgid] = efcid0
      efc_jtdaj_nrow_out[worldid, jgid] = nrow

    # Loop over eigenmodes
    eig_world = mat83f()
    for eig in range(nrow):
      efcid = efcid0 + eig
      efc_rowadr = efc_rowadr0 + eig * rownnz

      # Compute residual and world-frame eigenvector components once per eigenmode.
      eigvec_base = k_base + 1 + eig * ndof_cell
      residual = float(0.0)
      for k in range(npc):
        e_vec = wp.vec3(
          flex_stiffness[eigvec_base + 3 * k + 0],
          flex_stiffness[eigvec_base + 3 * k + 1],
          flex_stiffness[eigvec_base + 3 * k + 2],
        )
        residual += wp.dot(e_vec, displs[k])
        eig_world[k] = cell_rot * e_vec

      efc_pos_out[worldid, efcid] = residual

      Jqvel = float(0.0)
      invweight = float(0.0)

      if wp.static(is_sparse):
        efc_J_rownnz_out[worldid, efcid] = rownnz
        efc_J_rowadr_out[worldid, efcid] = efc_rowadr
      else:
        for q in range(efc_J_out.shape[2]):
          efc_J_out[worldid, efcid, q] = 0.0

      for sparseid in range(rownnz):
        q = flexstrain_J_colind[fs_rowadr + sparseid]
        q_body = dof_bodyid[q]
        cdof_q = cdof_in[worldid, q]
        cdof_ang = wp.spatial_top(cdof_q)
        cdof_lin = wp.spatial_bottom(cdof_q)
        J_val = float(0.0)
        for k in range(npc):
          b = bodyids[k]
          is_anc = (q_body == b) if parentids[k] == 0 else (body_isdofancestor[b, q] != 0)
          if is_anc:
            jacp = cdof_lin + wp.cross(cdof_ang, offsets[k])
            J_val += wp.dot(eig_world[k], jacp)

        if wp.static(is_sparse):
          efc_J_colind_out[worldid, 0, efc_rowadr + sparseid] = q
          efc_J_out[worldid, 0, efc_rowadr + sparseid] = J_val
        else:
          efc_J_out[worldid, efcid, q] = J_val
        Jqvel += J_val * qvel_in[worldid, q]

      invweight = avg_invweight

      _efc_row(
        opt_disableflags,
        worldid,
        opt_timestep[worldid % opt_timestep.shape[0]],
        efcid,
        residual,
        residual,
        invweight,
        solref,
        solimp,
        0.0,
        Jqvel,
        0.0,
        ConstraintType.EQUALITY,
        eqid,
        is_discrete,
        0.0,
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )

  return kernel


@cache_kernel
def _friction_dof(is_sparse: bool, is_discrete: bool = False, enable_sleep: bool = False, flg_efficiency: bool = False):
  # sparse Newton adds these rows to the Hessian diagonal directly, so they get no JTDAJ block

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_actuatorid: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_treeid: wp.array[int],
    dof_solref: wp.array2d[wp.vec2],
    dof_solimp: wp.array2d[vec5],
    dof_frictionloss: wp.array2d[float],
    dof_invweight0: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_efficiency: wp.array2d[wp.vec2],
    # Data in:
    qvel_in: wp.array2d[float],
    body_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    nf_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    dof_frictionadr_out: wp.array2d[int],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
  ):
    worldid, dofid = wp.tid()

    dof_frictionloss_id = worldid % dof_frictionloss.shape[0]

    # as island discovery tests it (a NaN makes no row)
    has_fric = dof_frictionloss[dof_frictionloss_id, dofid] > 0.0
    if wp.static(flg_efficiency):
      if not has_fric:
        jntid = dof_jntid[dofid]
        has_fric = support.actuator_has_efficiency(
          actuator_trntype,
          actuator_trnid,
          actuator_efficiency,
          worldid,
          int(ObjType.JOINT.value),
          jntid,
          jnt_actuatorid[jntid],
        )
    if not has_fric:
      dof_frictionadr_out[worldid, dofid] = -1
      return

    if wp.static(enable_sleep):
      if body_awake_in[worldid, dof_bodyid[dofid]] == SleepState.ASLEEP:
        dof_frictionadr_out[worldid, dofid] = -1
        return

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    rowadr = int(0)
    if wp.static(is_sparse):
      if not island_cursor_out:
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 1, 1, efc_nnz_out)
        if rowadr < 0:
          dof_frictionadr_out[worldid, dofid] = -1
          return

    wp.atomic_add(nf_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows_tree0 = dof_treeid[dofid]
      rows = rows_island_counted(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        1,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
        island_count_out,
      )
      efcid = rows[0]
      srow = rows[1]
    else:
      efcid = wp.atomic_add(nefc_out, worldid, 1)  # kernel_analyzer: ignore[atomic]

    if efcid >= njmax_in:
      dof_frictionadr_out[worldid, dofid] = -1
      return

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr = rows_reserve(worldid, efcid, 1, wp.where(empty, 0, 1), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse):
      efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, 1)
      efc_J_rowadr_out[worldid, efcid] = rowadr
      if not empty:
        efc_J_colind_out[worldid, 0, rowadr] = dofid
        efc_J_out[worldid, 0, rowadr] = 1.0
      dense_set(worldid, srow, 0, dofid, 1.0, dof_densecol_in, efc_J_out)
    else:
      for i in range(efc_J_out.shape[2]):
        efc_J_out[worldid, efcid, i] = 0.0
      efc_J_out[worldid, efcid, dofid] = 1.0

    # a sparse row without storage (njmax_nnz overflow) acts on no DOF
    dof_frictionadr_out[worldid, dofid] = wp.where(empty and srow < 0, -1, efcid)

    Jqvel = qvel_in[worldid, dofid]

    dof_invweight0_id = worldid % dof_invweight0.shape[0]
    dof_solref_id = worldid % dof_solref.shape[0]
    dof_solimp_id = worldid % dof_solimp.shape[0]
    _efc_row(
      opt_disableflags,
      worldid,
      opt_timestep[worldid % opt_timestep.shape[0]],
      efcid,
      0.0,
      0.0,
      dof_invweight0[dof_invweight0_id, dofid],
      dof_solref[dof_solref_id, dofid],
      dof_solimp[dof_solimp_id, dofid],
      0.0,
      Jqvel,
      dof_frictionloss[dof_frictionloss_id, dofid],
      ConstraintType.FRICTION_DOF,
      dofid,
      is_discrete,
      0.0,
      efc_type_out,
      efc_id_out,
      efc_pos_out,
      efc_margin_out,
      efc_D_out,
      efc_vel_out,
      efc_aref_out,
      efc_frictionloss_out,
    )

  return kernel


@cache_kernel
def _friction_tendon(
  is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False, flg_efficiency: bool = False
):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    dof_treeid: wp.array[int],
    tendon_actuatorid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_solref_fri: wp.array2d[wp.vec2],
    tendon_solimp_fri: wp.array2d[vec5],
    tendon_frictionloss: wp.array2d[float],
    tendon_invweight0: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_efficiency: wp.array2d[wp.vec2],
    # Data in:
    qvel_in: wp.array2d[float],
    ten_J_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    nf_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
  ):
    worldid, tenid = wp.tid()

    tendon_frictionloss_id = worldid % tendon_frictionloss.shape[0]

    frictionloss = tendon_frictionloss[tendon_frictionloss_id, tenid]
    has_fric = frictionloss > 0.0
    if wp.static(flg_efficiency):
      if not has_fric:
        has_fric = support.actuator_has_efficiency(
          actuator_trntype,
          actuator_trnid,
          actuator_efficiency,
          worldid,
          int(ObjType.TENDON.value),
          tenid,
          tendon_actuatorid[tenid],
        )
    if not has_fric:
      return

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    # skip tendons with an empty Jacobian, as MuJoCo does in mj_addConstraint
    rownnz_tenJ = ten_J_rownnz[tenid]
    if rownnz_tenJ == 0:
      return

    rowadr_tenJ = ten_J_rowadr[tenid]
    if wp.static(enable_sleep):
      if not _tendon_awake(dof_treeid, ten_J_colind, tree_awake_in, worldid, rowadr_tenJ, rownnz_tenJ):
        return
    rowadr_efc = int(0)
    if wp.static(is_sparse):
      if not island_cursor_out:
        rowadr_efc = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 1, rownnz_tenJ, efc_nnz_out)
        if rowadr_efc < 0:
          return

    wp.atomic_add(nf_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows_tree0 = rows_tendon_tree(dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_island_in, -1, worldid, tenid)
      rows = rows_island_counted(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        1,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
        island_count_out,
      )
      efcid = rows[0]
      srow = rows[1]
    else:
      efcid = wp.atomic_add(nefc_out, worldid, 1)  # kernel_analyzer: ignore[atomic]

    if efcid >= njmax_in:
      return

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr_efc = rows_reserve(worldid, efcid, 1, wp.where(empty, 0, rownnz_tenJ), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr_efc < 0
        rowadr_efc = wp.max(rowadr_efc, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcid
        efc_jtdaj_nrow_out[worldid, jgid] = 1

    Jqvel = float(0.0)

    if wp.static(is_sparse):
      efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, rownnz_tenJ)
      efc_J_rowadr_out[worldid, efcid] = rowadr_efc

      for i in range(rownnz_tenJ):
        sparseid_ten = rowadr_tenJ + i
        sparseid_efc = rowadr_efc + i
        colind = ten_J_colind[sparseid_ten]
        J = ten_J_in[worldid, sparseid_ten]
        if not empty:
          efc_J_colind_out[worldid, 0, sparseid_efc] = colind
          efc_J_out[worldid, 0, sparseid_efc] = J
        dense_set(worldid, srow, 0, colind, J, dof_densecol_in, efc_J_out)
        Jqvel += J * qvel_in[worldid, colind]
    else:
      nnz = int(0)
      colind = ten_J_colind[rowadr_tenJ]
      for i in range(nv):
        if nnz < rownnz_tenJ and i == colind:
          J = ten_J_in[worldid, rowadr_tenJ + nnz]
          efc_J_out[worldid, efcid, i] = J
          Jqvel += J * qvel_in[worldid, i]
          nnz += 1
          if nnz < rownnz_tenJ:
            colind = ten_J_colind[rowadr_tenJ + nnz]
        else:
          efc_J_out[worldid, efcid, i] = 0.0
      for i in range(nv, efc_J_out.shape[2]):
        efc_J_out[worldid, efcid, i] = 0.0

    tendon_invweight0_id = worldid % tendon_invweight0.shape[0]
    tendon_solref_fri_id = worldid % tendon_solref_fri.shape[0]
    tendon_solimp_fri_id = worldid % tendon_solimp_fri.shape[0]
    _efc_row(
      opt_disableflags,
      worldid,
      opt_timestep[worldid % opt_timestep.shape[0]],
      efcid,
      0.0,
      0.0,
      tendon_invweight0[tendon_invweight0_id, tenid],
      tendon_solref_fri[tendon_solref_fri_id, tenid],
      tendon_solimp_fri[tendon_solimp_fri_id, tenid],
      0.0,
      Jqvel,
      frictionloss,
      ConstraintType.FRICTION_TENDON,
      tenid,
      is_discrete,
      0.0,
      efc_type_out,
      efc_id_out,
      efc_pos_out,
      efc_margin_out,
      efc_D_out,
      efc_vel_out,
      efc_aref_out,
      efc_frictionloss_out,
    )

  return kernel


@wp.func
def _limit_rows(dist_min: float, dist_max: float, margin: float) -> int:
  """A two-sided limit's rows: one per side within the margin."""
  return int(dist_min < margin) + int(dist_max < margin)


@wp.func
def _limit_ball_dist(quat: wp.quat, limit_range: wp.vec2, margin: float):
  """A ball joint limit's axis and distance less its margin (active below zero)."""
  axis, angle = math.normalize_with_norm(math.quat_to_vel(wp.normalize(quat)))
  return axis, wp.max(limit_range[0], limit_range[1]) - angle - margin


@cache_kernel
def _contact_ndim(cone_type: types.ConeType, flg_adhesion: bool, flg_speculative: bool):
  """A contact's number of rows, 0 if it is no constraint or inactive."""
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC

  @wp.func
  def func(
    # In:
    type_in: wp.array[int],
    condim_in: wp.array[int],
    dist_in: wp.array[float],
    includemargin_in: wp.array[float],
    adhesion_in: wp.array[float],
    conid: int,
  ) -> int:
    ctype = type_in[conid]
    if not (ctype & ContactType.CONSTRAINT):
      return 0
    pos = dist_in[conid] - includemargin_in[conid]
    active = pos < 0.0
    if wp.static(flg_speculative):
      active = active or bool(ctype & ContactType.SPECULATIVE)
    if wp.static(flg_adhesion):
      active = active or (adhesion_in[conid] != 0.0)
    if not active:
      return 0
    condim = condim_in[conid]
    if wp.static(IS_ELLIPTIC):
      return condim
    return wp.where(condim == 1, 1, 2 * (condim - 1))

  return func


@cache_kernel
def _friction_capstan(is_sparse: bool, is_discrete: bool = False, enable_sleep: bool = False):
  # the solver adds the Hessian of the whole block, so these rows get no JTDAJ block
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    dof_invweight0: wp.array2d[float],
    tendon_capadr: wp.array[int],
    tendon_capnum: wp.array[int],
    tendon_slipadr: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_solref_fri: wp.array2d[wp.vec2],
    tendon_solimp_fri: wp.array2d[vec5],
    capblock_tendonid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    ten_Jslip_in: wp.array2d[float],
    cap_beta_in: wp.array2d[float],
    cap_weight_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # Data out:
    nf_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    capblock_efcadr_out: wp.array2d[int],
    capblock_num_out: wp.array2d[int],
    capblock_beta_out: wp.array2d[types.vec8],
    capblock_weight_out: wp.array2d[types.vec9],
    # Out:
    efc_nnz_out: wp.array[int],
  ):
    worldid, blockid = wp.tid()
    tenid = capblock_tendonid[blockid]
    capadr = tendon_capadr[tenid]
    capnum = wp.min(tendon_capnum[tenid], types.MAX_CAPBEND)
    slipadr = tendon_slipadr[tenid]
    rownnz_tenJ = ten_J_rownnz[tenid]

    # skip sleeping tendons, matching C mj_instantiateFriction
    asleep = bool(False)
    if wp.static(enable_sleep):
      treenum = tendon_treenum[tenid]
      if treenum == 1:
        asleep = tree_awake_in[worldid, tendon_treeid[tenid][0]] == 0
      elif treenum == 2:
        tid = tendon_treeid[tenid]
        asleep = tree_awake_in[worldid, tid[0]] == 0 and tree_awake_in[worldid, tid[1]] == 0

    # emit cap_beta > 0 bends only when at least one slips, matching C instantiateCapstanTendon
    nbend = int(0)
    any_slip = bool(False)
    if rownnz_tenJ > 0 and not asleep:
      for k in range(capnum):
        if cap_beta_in[worldid, capadr + k] > 0.0:
          nbend += 1
          if not any_slip and support.capstan_bend_active(ten_Jslip_in, cap_beta_in, worldid, capadr, slipadr, rownnz_tenJ, k):
            any_slip = True

    if nbend == 0 or not any_slip:
      capblock_efcadr_out[worldid, blockid] = -1
      capblock_num_out[worldid, blockid] = 0
      capblock_beta_out[worldid, blockid] = types.vec8(0.0)
      capblock_weight_out[worldid, blockid] = types.vec9(0.0)
      return

    rowadr_efc = int(0)
    if wp.static(is_sparse):
      rowadr_efc = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, nbend, rownnz_tenJ, efc_nnz_out)
      if rowadr_efc < 0:
        capblock_efcadr_out[worldid, blockid] = -1
        capblock_num_out[worldid, blockid] = 0
        capblock_beta_out[worldid, blockid] = types.vec8(0.0)
        capblock_weight_out[worldid, blockid] = types.vec9(0.0)
        return

    # reject the whole block if it straddles njmax
    wp.atomic_add(nf_out, worldid, nbend)  # kernel_analyzer: ignore[atomic]
    efcadr = wp.atomic_add(nefc_out, worldid, nbend)  # kernel_analyzer: ignore[atomic]
    if efcadr + nbend > njmax_in:
      capblock_efcadr_out[worldid, blockid] = -1
      capblock_num_out[worldid, blockid] = 0
      capblock_beta_out[worldid, blockid] = types.vec8(0.0)
      capblock_weight_out[worldid, blockid] = types.vec9(0.0)
      for efcid in range(efcadr, wp.min(efcadr + nbend, njmax_in)):
        if wp.static(is_sparse):
          efc_J_rownnz_out[worldid, efcid] = 0
          # place empty rows at the end of CSR storage so row ranges stay non-overlapping
          efc_J_rowadr_out[worldid, efcid] = njmax_nnz_in
        else:
          for i in range(efc_J_out.shape[2]):
            efc_J_out[worldid, efcid, i] = 0.0
        efc_pos_out[worldid, efcid] = 0.0
        efc_margin_out[worldid, efcid] = 0.0
        efc_D_out[worldid, efcid] = 0.0
        efc_vel_out[worldid, efcid] = 0.0
        efc_aref_out[worldid, efcid] = 0.0
        efc_frictionloss_out[worldid, efcid] = 0.0
        efc_type_out[worldid, efcid] = -1
        efc_id_out[worldid, efcid] = -1
      return

    capblock_efcadr_out[worldid, blockid] = efcadr
    capblock_num_out[worldid, blockid] = nbend

    rowadr_tenJ = ten_J_rowadr[tenid]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    dof_invweight0_id = worldid % dof_invweight0.shape[0]
    solref = tendon_solref_fri[worldid % tendon_solref_fri.shape[0], tenid]
    solimp = tendon_solimp_fri[worldid % tendon_solimp_fri.shape[0], tenid]

    # pack beta and telescoping group weights over the emitted bends, as mj_capstanSolveBlock
    beta = types.vec8(0.0)
    weight = types.vec9(0.0)
    wprev = float(1.0)
    wsum = float(0.0)
    out_k = int(0)
    for k in range(capnum):
      bk = cap_beta_in[worldid, capadr + k]
      if not (bk > 0.0):
        continue
      efcid = efcadr + out_k
      beta[out_k] = bk
      wk = cap_weight_in[worldid, capadr + k]
      wg = wp.max(0.0, wprev - wk)
      weight[out_k] = wg
      wsum += wg
      wprev = wk

      # slip Jacobian row, J*qvel and diagonal approximation
      Jqvel = float(0.0)
      invweight = float(0.0)
      sliprow = slipadr + k * rownnz_tenJ
      if wp.static(is_sparse):
        rowadr = rowadr_efc + out_k * rownnz_tenJ
        efc_J_rownnz_out[worldid, efcid] = rownnz_tenJ
        efc_J_rowadr_out[worldid, efcid] = rowadr
        for i in range(rownnz_tenJ):
          colind = ten_J_colind[rowadr_tenJ + i]
          J = ten_Jslip_in[worldid, sliprow + i]
          efc_J_colind_out[worldid, 0, rowadr + i] = colind
          efc_J_out[worldid, 0, rowadr + i] = J
          Jqvel += J * qvel_in[worldid, colind]
          invweight += J * J * dof_invweight0[dof_invweight0_id, colind]
      else:
        for i in range(efc_J_out.shape[2]):
          efc_J_out[worldid, efcid, i] = 0.0
        for i in range(rownnz_tenJ):
          colind = ten_J_colind[rowadr_tenJ + i]
          J = ten_Jslip_in[worldid, sliprow + i]
          efc_J_out[worldid, efcid, colind] = J
          Jqvel += J * qvel_in[worldid, colind]
          invweight += J * J * dof_invweight0[dof_invweight0_id, colind]

      # frictionloss is 0: the reference tension is in ten_tref, set by capstan_tref_refresh
      _efc_row(
        opt_disableflags,
        worldid,
        timestep,
        efcid,
        0.0,
        0.0,
        wp.max(types.MJ_MINVAL, invweight),
        solref,
        solimp,
        0.0,
        Jqvel,
        0.0,
        ConstraintType.FRICTION_CAPSTAN,
        capadr + k,
        is_discrete,
        0.0,
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )
      out_k += 1

    weight[nbend] = wp.max(0.0, wprev)
    wsum += weight[nbend]
    inv_wsum = math.safe_div(1.0, wsum)
    inv_ng = 1.0 / float(nbend + 1)
    for g in range(nbend + 1):
      weight[g] = wp.where(wsum > types.MJ_MINVAL, weight[g] * inv_wsum, inv_ng)
    capblock_beta_out[worldid, blockid] = beta
    capblock_weight_out[worldid, blockid] = weight

  return kernel


@cache_kernel
def _capstan_tref(enable_sleep: bool = False, disable_actuator: bool = False):
  """Reference tension of a frictional tendon from smooth tendon forces (mj_capstanRefreshTref)."""

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nactuator: int,
    opt_disableactuator: int,
    tendon_type: wp.array[int],
    tendon_actuatorid: wp.array[int],
    tendon_plasticadr: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    tendon_lengthspring: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_group: wp.array[int],
    actuator_gear: wp.array2d[wp.spatial_vector],
    capblock_tendonid: wp.array[int],
    # Data in:
    plastic_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    ten_velocity_in: wp.array2d[float],
    actuator_force_in: wp.array2d[float],
    # In:
    dsbl_actuation: bool,
    dsbl_spring: bool,
    dsbl_damper: bool,
    # Data out:
    ten_tref_out: wp.array2d[float],
  ):
    worldid, blockid = wp.tid()
    tenid = capblock_tendonid[blockid]

    if wp.static(enable_sleep):
      treenum = tendon_treenum[tenid]
      if treenum == 1:
        if tree_awake_in[worldid, tendon_treeid[tenid][0]] == 0:
          ten_tref_out[worldid, tenid] = 0.0
          return
      elif treenum == 2:
        tid = tendon_treeid[tenid]
        if tree_awake_in[worldid, tid[0]] == 0 and tree_awake_in[worldid, tid[1]] == 0:
          ten_tref_out[worldid, tenid] = 0.0
          return

    # tendon-transmission actuator forces (signed, negative = pulling)
    frc = float(0.0)
    if not dsbl_actuation:
      for actid in range(nactuator):
        if actuator_trntype[actid] == TrnType.TENDON and actuator_trnid[actid][0] == tenid:
          if wp.static(disable_actuator):
            if util_misc.actuator_disabled(opt_disableactuator, actuator_group[actid]):
              continue
          gear = actuator_gear[worldid % actuator_gear.shape[0], actid][0]
          frc += actuator_force_in[worldid, actid] * gear

    # smooth spring and damper (direct -T for cables avoids -S + (S - T) cancellation)
    frc = util_misc.tendon_spring_damper(
      tendon_actuatorid,
      tendon_plasticadr,
      tendon_stiffness,
      tendon_stiffnesspoly,
      tendon_damping,
      tendon_dampingpoly,
      tendon_lengthspring,
      actuator_trntype,
      actuator_trnid,
      actuator_damping,
      actuator_dampingpoly,
      actuator_gear,
      plastic_in,
      ten_length_in,
      ten_velocity_in,
      worldid,
      tenid,
      tendon_type[tenid],
      dsbl_spring,
      dsbl_damper,
      frc,
    )

    # gate at 0 and clear non-finite smooth tendon forces
    tref = -frc
    ten_tref_out[worldid, tenid] = wp.where(tref > 0.0 and wp.isfinite(tref), tref, 0.0)

  return kernel


@cache_kernel
def _limit_slide_hinge(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    jnt_solref: wp.array2d[wp.vec2],
    jnt_solimp: wp.array2d[vec5],
    jnt_range: wp.array2d[wp.vec2],
    jnt_margin: wp.array2d[float],
    dof_treeid: wp.array[int],
    dof_invweight0: wp.array2d[float],
    jnt_limited_slide_hinge_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    qvel_in: wp.array2d[float],
    body_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    nl_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
  ):
    worldid, jntlimitedid = wp.tid()
    jntid = jnt_limited_slide_hinge_adr[jntlimitedid]
    if wp.static(enable_sleep):
      if body_awake_in[worldid, jnt_bodyid[jntid]] == SleepState.ASLEEP:
        return
    jnt_range_id = worldid % jnt_range.shape[0]
    jntrange = jnt_range[jnt_range_id, jntid]

    qpos = qpos_in[worldid, jnt_qposadr[jntid]]
    jnt_margin_id = worldid % jnt_margin.shape[0]
    jntmargin = jnt_margin[jnt_margin_id, jntid]
    dist_min, dist_max = qpos - jntrange[0], jntrange[1] - qpos

    # one row per side within the margin, lower side first: both sides when the range is narrower
    # than twice the margin
    lower = dist_min < jntmargin
    nrow = _limit_rows(dist_min, dist_max, jntmargin)
    if nrow == 0:
      return

    rowadr = int(0)
    if wp.static(is_sparse):
      if not island_cursor_out:
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, nrow, 1, efc_nnz_out)
        if rowadr < 0:
          return

    wp.atomic_add(nl_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]
    # shared by both rows, so read once
    dofadr = jnt_dofadr[jntid]
    srow = int(-1)
    if island_cursor_out:
      rows = rows_island(
        tree_island_in,
        worldid,
        dof_treeid[dofadr],
        -1,
        nrow,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
      )
      efcadr = rows[0]
      srow = rows[1]
    else:
      efcadr = wp.atomic_add(nefc_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]

    if efcadr >= njmax_in:
      return

    # rows past njmax are dropped
    nrow = wp.min(nrow, njmax_in - efcadr)

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        rowadr = rows_reserve(worldid, efcadr, nrow, wp.where(empty, 0, 1), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcadr
        efc_jtdaj_nrow_out[worldid, jgid] = nrow

    qvel = qvel_in[worldid, dofadr]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    invweight0 = dof_invweight0[worldid % dof_invweight0.shape[0], dofadr]
    solref = jnt_solref[worldid % jnt_solref.shape[0], jntid]
    solimp = jnt_solimp[worldid % jnt_solimp.shape[0], jntid]

    for k in range(nrow):
      efcid = efcadr + k
      J = wp.where(lower and k == 0, 1.0, -1.0)
      pos = wp.where(lower and k == 0, dist_min, dist_max) - jntmargin

      if wp.static(is_sparse):
        efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, 1)
        efc_J_rowadr_out[worldid, efcid] = wp.where(empty, rowadr, rowadr + k)
        if not empty:
          efc_J_colind_out[worldid, 0, rowadr + k] = dofadr
          efc_J_out[worldid, 0, rowadr + k] = J
        dense_set(worldid, srow, k, dofadr, J, dof_densecol_in, efc_J_out)
      else:
        for i in range(efc_J_out.shape[2]):
          efc_J_out[worldid, efcid, i] = 0.0
        efc_J_out[worldid, efcid, dofadr] = J

      Jqvel = J * qvel

      _efc_row(
        opt_disableflags,
        worldid,
        timestep,
        efcid,
        pos,
        pos,
        invweight0,
        solref,
        solimp,
        jntmargin,
        Jqvel,
        0.0,
        ConstraintType.LIMIT_JOINT,
        jntid,
        is_discrete,
        0.0,
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )

  return kernel


@cache_kernel
def _limit_ball(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    jnt_solref: wp.array2d[wp.vec2],
    jnt_solimp: wp.array2d[vec5],
    jnt_range: wp.array2d[wp.vec2],
    jnt_margin: wp.array2d[float],
    dof_treeid: wp.array[int],
    dof_invweight0: wp.array2d[float],
    jnt_limited_ball_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    qvel_in: wp.array2d[float],
    body_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    nl_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
  ):
    worldid, jntlimitedid = wp.tid()
    jntid = jnt_limited_ball_adr[jntlimitedid]
    if wp.static(enable_sleep):
      if body_awake_in[worldid, jnt_bodyid[jntid]] == SleepState.ASLEEP:
        return
    qposadr = jnt_qposadr[jntid]

    qpos = qpos_in[worldid]
    jnt_quat = wp.quat(qpos[qposadr + 0], qpos[qposadr + 1], qpos[qposadr + 2], qpos[qposadr + 3])
    jnt_range_id = worldid % jnt_range.shape[0]
    jntrange = jnt_range[jnt_range_id, jntid]
    jnt_margin_id = worldid % jnt_margin.shape[0]
    jntmargin = jnt_margin[jnt_margin_id, jntid]

    axis, pos = _limit_ball_dist(jnt_quat, jntrange, jntmargin)
    active = pos < 0

    if active:
      rows_tree0 = int(-1)
      rows_tree1 = int(-1)
      rowadr = int(0)
      if wp.static(is_sparse):
        if not island_cursor_out:
          rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, 1, 3, efc_nnz_out)
          if rowadr < 0:
            return

      wp.atomic_add(nl_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
      dofadr = jnt_dofadr[jntid]
      srow = int(-1)
      if island_cursor_out:
        rows_tree0 = dof_treeid[dofadr]
        rows = rows_island(
          tree_island_in,
          worldid,
          rows_tree0,
          rows_tree1,
          1,
          ROW_OTHER,
          njmax_in,
          nefc_out,
          island_cursor_out,
        )
        efcid = rows[0]
        srow = rows[1]
      else:
        efcid = wp.atomic_add(nefc_out, worldid, 1)  # kernel_analyzer: ignore[atomic]

      if efcid >= njmax_in:
        return

      # rows of dense row groups have no sparse entries; in island order, rows without storage stay
      # empty (their force acts on no DOF)
      empty = srow >= 0
      if wp.static(is_sparse):
        if island_cursor_out:
          rowadr = rows_reserve(worldid, efcid, 1, wp.where(empty, 0, 3), njmax_in, njmax_nnz_in, efc_nnz_out)
          empty = empty or rowadr < 0
          rowadr = wp.max(rowadr, 0)

      if wp.static(is_sparse and newton):
        if not empty:
          jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
          efc_jtdaj_adr_out[worldid, jgid] = efcid
          efc_jtdaj_nrow_out[worldid, jgid] = 1

      dof0 = dofadr + 0
      dof1 = dofadr + 1
      dof2 = dofadr + 2

      if wp.static(is_sparse):
        efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, 3)
        efc_J_rowadr_out[worldid, efcid] = rowadr

        sparseid0 = rowadr + 0
        sparseid1 = rowadr + 1
        sparseid2 = rowadr + 2

        if not empty:
          efc_J_colind_out[worldid, 0, sparseid0] = dof0
        if not empty:
          efc_J_colind_out[worldid, 0, sparseid1] = dof1
        if not empty:
          efc_J_colind_out[worldid, 0, sparseid2] = dof2

        if not empty:
          efc_J_out[worldid, 0, sparseid0] = -axis[0]
        dense_set(worldid, srow, 0, dof0, -axis[0], dof_densecol_in, efc_J_out)
        if not empty:
          efc_J_out[worldid, 0, sparseid1] = -axis[1]
        dense_set(worldid, srow, 0, dof1, -axis[1], dof_densecol_in, efc_J_out)
        if not empty:
          efc_J_out[worldid, 0, sparseid2] = -axis[2]
        dense_set(worldid, srow, 0, dof2, -axis[2], dof_densecol_in, efc_J_out)
      else:
        for i in range(efc_J_out.shape[2]):
          efc_J_out[worldid, efcid, i] = 0.0
        efc_J_out[worldid, efcid, dof0] = -axis[0]
        efc_J_out[worldid, efcid, dof1] = -axis[1]
        efc_J_out[worldid, efcid, dof2] = -axis[2]

      Jqvel = -axis[0] * qvel_in[worldid, dof0]
      Jqvel -= axis[1] * qvel_in[worldid, dof1]
      Jqvel -= axis[2] * qvel_in[worldid, dof2]

      dof_invweight0_id = worldid % dof_invweight0.shape[0]
      jnt_solref_id = worldid % jnt_solref.shape[0]
      jnt_solimp_id = worldid % jnt_solimp.shape[0]
      _efc_row(
        opt_disableflags,
        worldid,
        opt_timestep[worldid % opt_timestep.shape[0]],
        efcid,
        pos,
        pos,
        dof_invweight0[dof_invweight0_id, dofadr],
        jnt_solref[jnt_solref_id, jntid],
        jnt_solimp[jnt_solimp_id, jntid],
        jntmargin,
        Jqvel,
        0.0,
        ConstraintType.LIMIT_JOINT,
        jntid,
        is_discrete,
        0.0,
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )

  return kernel


@cache_kernel
def _limit_tendon(is_sparse: bool, newton: bool, is_discrete: bool = False, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    dof_treeid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_solref_lim: wp.array2d[wp.vec2],
    tendon_solimp_lim: wp.array2d[vec5],
    tendon_range: wp.array2d[wp.vec2],
    tendon_margin: wp.array2d[float],
    tendon_invweight0: wp.array2d[float],
    tendon_limited_adr: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    dof_densecol_in: wp.array2d[int],
    # Data out:
    nl_out: wp.array[int],
    nefc_out: wp.array[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
  ):
    worldid, tenlimitedid = wp.tid()
    tenid = tendon_limited_adr[tenlimitedid]

    tendon_range_id = worldid % tendon_range.shape[0]
    tenrange = tendon_range[tendon_range_id, tenid]
    length = ten_length_in[worldid, tenid]
    dist_min, dist_max = length - tenrange[0], tenrange[1] - length
    tendon_margin_id = worldid % tendon_margin.shape[0]
    tenmargin = tendon_margin[tendon_margin_id, tenid]

    # one row per side within the margin, lower side first: both sides when the range is narrower
    # than twice the margin
    lower = dist_min < tenmargin
    nrow = _limit_rows(dist_min, dist_max, tenmargin)
    if nrow == 0:
      return

    # skip tendons with an empty Jacobian, as MuJoCo does in mj_addConstraint
    rownnz_tenJ = ten_J_rownnz[tenid]
    if rownnz_tenJ == 0:
      return

    if wp.static(enable_sleep):
      if not _tendon_awake(dof_treeid, ten_J_colind, tree_awake_in, worldid, ten_J_rowadr[tenid], rownnz_tenJ):
        return

    blkadr_efc = int(0)
    if wp.static(is_sparse):
      if not island_cursor_out:
        blkadr_efc = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, nrow, rownnz_tenJ, efc_nnz_out)
        if blkadr_efc < 0:
          return

    wp.atomic_add(nl_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]
    srow = int(-1)
    if island_cursor_out:
      rows = rows_island(
        tree_island_in,
        worldid,
        rows_tendon_tree(dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_island_in, -1, worldid, tenid),
        -1,
        nrow,
        ROW_OTHER,
        njmax_in,
        nefc_out,
        island_cursor_out,
      )
      efcadr = rows[0]
      srow = rows[1]
    else:
      efcadr = wp.atomic_add(nefc_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]

    if efcadr >= njmax_in:
      return

    # rows past njmax are dropped
    nrow = wp.min(nrow, njmax_in - efcadr)

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(is_sparse):
      if island_cursor_out:
        blkadr_efc = rows_reserve(worldid, efcadr, nrow, wp.where(empty, 0, rownnz_tenJ), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or blkadr_efc < 0
        blkadr_efc = wp.max(blkadr_efc, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = efcadr
        efc_jtdaj_nrow_out[worldid, jgid] = nrow

    # shared by both rows, so read once
    rowadr_tenJ = ten_J_rowadr[tenid]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    invweight0 = tendon_invweight0[worldid % tendon_invweight0.shape[0], tenid]
    solref_lim = tendon_solref_lim[worldid % tendon_solref_lim.shape[0], tenid]
    solimp_lim = tendon_solimp_lim[worldid % tendon_solimp_lim.shape[0], tenid]

    for k in range(nrow):
      efcid = efcadr + k
      Jqvel = float(0.0)
      scl = wp.where(lower and k == 0, 1.0, -1.0)
      pos = wp.where(lower and k == 0, dist_min, dist_max) - tenmargin

      if wp.static(is_sparse):
        rowadr_efc = wp.where(empty, blkadr_efc, blkadr_efc + k * rownnz_tenJ)
        efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, rownnz_tenJ)
        efc_J_rowadr_out[worldid, efcid] = rowadr_efc

        for i in range(rownnz_tenJ):
          sparseid_ten = rowadr_tenJ + i
          sparseid_efc = rowadr_efc + i
          colind = ten_J_colind[sparseid_ten]
          J = scl * ten_J_in[worldid, sparseid_ten]
          if not empty:
            efc_J_colind_out[worldid, 0, sparseid_efc] = colind
            efc_J_out[worldid, 0, sparseid_efc] = J
          dense_set(worldid, srow, k, colind, J, dof_densecol_in, efc_J_out)
          Jqvel += J * qvel_in[worldid, colind]
      else:
        nnz = int(0)
        colind = ten_J_colind[rowadr_tenJ]
        for i in range(nv):
          if nnz < rownnz_tenJ and i == colind:
            J = scl * ten_J_in[worldid, rowadr_tenJ + nnz]
            efc_J_out[worldid, efcid, i] = J
            Jqvel += J * qvel_in[worldid, i]
            nnz += 1
            if nnz < rownnz_tenJ:
              colind = ten_J_colind[rowadr_tenJ + nnz]
          else:
            efc_J_out[worldid, efcid, i] = 0.0
        for i in range(nv, efc_J_out.shape[2]):
          efc_J_out[worldid, efcid, i] = 0.0

      _efc_row(
        opt_disableflags,
        worldid,
        timestep,
        efcid,
        pos,
        pos,
        invweight0,
        solref_lim,
        solimp_lim,
        tenmargin,
        Jqvel,
        0.0,
        ConstraintType.LIMIT_TENDON,
        tenid,
        is_discrete,
        0.0,
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )

  return kernel


@wp.func
def _contact_rownnz(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  dof_parentid: wp.array[int],
  geom_bodyid: wp.array[int],
  # In:
  geom: wp.vec2i,
) -> int:
  """Nonzeros of a contact's Jacobian rows: the DOFs of either body's chain but not of both."""
  body1 = body_weldid[geom_bodyid[geom[0]]]
  body2 = body_weldid[geom_bodyid[geom[1]]]

  da1 = int(body_dofadr[body1] + body_dofnum[body1] - 1)
  da2 = int(body_dofadr[body2] + body_dofnum[body2] - 1)

  rownnz = int(0)
  while da1 >= 0 or da2 >= 0:
    da = wp.max(da1, da2)
    # skip common dofs
    if da1 == da and da2 == da:
      break
    if da1 == da:
      da1 = dof_parentid[da1]
    if da2 == da:
      da2 = dof_parentid[da2]
    rownnz += 1
  return rownnz


@cache_kernel
def _efc_contact_init(cone_type: types.ConeType, is_sparse: bool, newton: bool, flg_adhesion: bool, flg_speculative: bool):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  IS_SPARSE = is_sparse

  @wp.kernel(module="unique", enable_backward=False, grid_stride=True)
  def kernel(
    # Model:
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    dof_parentid: wp.array[int],
    geom_bodyid: wp.array[int],
    # Data in:
    tree_island_in: wp.array2d[int],
    njmax_in: int,
    njmax_nnz_in: int,
    nacon_in: wp.array[int],
    # In:
    dist_in: wp.array[float],
    condim_in: wp.array[int],
    includemargin_in: wp.array[float],
    adhesion_in: wp.array[float],
    worldid_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    type_in: wp.array[int],
    # Data out:
    nefc_out: wp.array[int],
    contact_efc_address_out: wp.array2d[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_D_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_Jqvel_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
    island_cursor_out: wp.array2d[int],
  ):
    conid = wp.tid()

    if conid >= nacon_in[0]:
      return

    # Reused contact slots may contain addresses from a different contact dimension.
    ndim = wp.static(_contact_ndim(cone_type, flg_adhesion, flg_speculative))(
      type_in, condim_in, dist_in, includemargin_in, adhesion_in, conid
    )
    _clear_contact_efc_address(conid, ndim, contact_efc_address_out)
    if ndim == 0:
      return

    worldid = worldid_in[conid]

    rows_tree0 = int(-1)
    rows_tree1 = int(-1)
    rows_geom = wp.vec2i(-1)
    rownnz = int(0)
    rowadr = int(0)
    if wp.static(IS_SPARSE):
      if not island_cursor_out:
        rownnz = _contact_rownnz(body_weldid, body_dofnum, body_dofadr, dof_parentid, geom_bodyid, geom_in[conid])
        rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, ndim, rownnz, efc_nnz_out)
        if rowadr < 0:
          for dim in range(ndim):
            contact_efc_address_out[conid, dim] = -1
          return

    # Allocate contiguous block of efcids; reject the contact as a whole if it straddles njmax
    srow = int(-1)
    if island_cursor_out:
      rows_geom = geom_in[conid]
      rows_tree0 = body_treeid[geom_bodyid[rows_geom[0]]]
      rows_tree1 = body_treeid[geom_bodyid[rows_geom[1]]]
      rows = rows_island(
        tree_island_in,
        worldid,
        rows_tree0,
        rows_tree1,
        ndim,
        ROW_CONTACT,
        njmax_in,
        nefc_out,
        island_cursor_out,
      )
      base_efcid = rows[0]
      srow = rows[1]
    else:
      base_efcid = wp.atomic_add(nefc_out, worldid, ndim)  # kernel_analyzer: ignore[atomic]
    if base_efcid + ndim > njmax_in:
      _reject_contact_efc(
        IS_SPARSE,
        njmax_in,
        njmax_nnz_in,
        worldid,
        conid,
        base_efcid,
        ndim,
        contact_efc_address_out,
        efc_type_out,
        efc_id_out,
        efc_J_rownnz_out,
        efc_J_rowadr_out,
        efc_D_out,
        efc_aref_out,
      )
      return

    for dim in range(ndim):
      efcid = base_efcid + dim
      contact_efc_address_out[conid, dim] = efcid
      # This is redundant with the _efc_row call later but needed for the jac calculation
      efc_id_out[worldid, efcid] = conid
      if wp.static(IS_SPARSE):
        # the sparse Jacobian kernel accumulates into this (the dense one writes dense rows')
        if srow < 0:
          efc_Jqvel_out[worldid, efcid] = 0.0

    # rows of dense row groups have no sparse entries; in island order, rows without storage stay
    # empty (their force acts on no DOF)
    empty = srow >= 0
    if wp.static(IS_SPARSE):
      if island_cursor_out:
        # only sparse rows need their nonzeros (counting them walks the DOF tree)
        if not empty:
          rownnz = _contact_rownnz(body_weldid, body_dofnum, body_dofadr, dof_parentid, geom_bodyid, rows_geom)
        rowadr = rows_reserve(worldid, base_efcid, ndim, wp.where(empty, 0, rownnz), njmax_in, njmax_nnz_in, efc_nnz_out)
        empty = empty or rowadr < 0
        rowadr = wp.max(rowadr, 0)

    if wp.static(is_sparse and newton):
      if not empty:
        jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        efc_jtdaj_adr_out[worldid, jgid] = base_efcid
        efc_jtdaj_nrow_out[worldid, jgid] = ndim

    # _island_world writes dense rows' (no sparse entries)
    if wp.static(IS_SPARSE):
      if srow < 0:
        for dim in range(ndim):
          efcid = base_efcid + dim
          efc_J_rowadr_out[worldid, efcid] = wp.where(empty, rowadr, rowadr + dim * rownnz)
          efc_J_rownnz_out[worldid, efcid] = wp.where(empty, 0, rownnz)

  return kernel


@wp.func
def _flex_interp_rownnz(
  # Model:
  body_weldid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  jnt_bodyid: wp.array[int],
  dof_parentid: wp.array[int],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_celladr: wp.array[int],
  flex_cagevertadr: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemnum: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_cellempty: wp.array[bool],
  flex_vertnode: wp.array[wp.vec4i],
  flex_vertweight: wp.array[wp.vec4],
  flex_elem: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  flex_elem_rodedge: wp.array[wp.vec2i],
  flex_vert_rodelem: wp.array[int],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  conid: int,
  geom: wp.vec2i,
  flex: wp.vec2i,
  elem: wp.vec2i,
  vert: wp.vec2i,
  con_pos: wp.vec3,
) -> int:
  local_bodies = support.vec_interp_body(-1)
  local_weights = support.vec_interp_weight(0.0)
  local_nb = int(0)

  for side in range(2):
    if geom[side] >= 0:
      b = body_weldid[geom_bodyid[geom[side]]]
      local_nb, local_bodies, local_weights = support.add_interp_weight(local_nb, local_bodies, local_weights, b, 1.0)
    elif flex[side] >= 0:
      f = flex[side]
      if flex_interp[f] != 0:
        local_nb, local_bodies, local_weights = support.add_flex_interp_weights(
          body_weldid,
          flex_dim,
          flex_interp,
          flex_cellnum,
          flex_celladr,
          flex_cagevertadr,
          flex_nodeadr,
          flex_vertadr,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_cellempty,
          flex_vertnode,
          flex_vertweight,
          flex_elem,
          flex_vert0,
          flexvert_xpos_in,
          f,
          elem[side],
          vert[side],
          con_pos,
          worldid,
          1.0,
          True,
          local_nb,
          local_bodies,
          local_weights,
        )
      else:
        body_ids, _weights = support.contact_bodies_and_weights(
          jnt_bodyid,
          geom_bodyid,
          flex_dim,
          flex_interp,
          flex_cellnum,
          flex_celladr,
          flex_cagevertadr,
          flex_nodeadr,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_vertbodyid,
          flex_cellempty,
          flex_vertnode,
          flex_vertweight,
          flex_elem,
          flex_vert0,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          flexvert_xpos_in,
          conid,
          side,
          geom,
          flex,
          elem,
          vert,
          con_pos,
          worldid,
        )
        for vi in range(4):
          if body_ids[vi] >= 0:
            b = body_weldid[body_ids[vi]]
            local_nb, local_bodies, local_weights = support.add_interp_weight(local_nb, local_bodies, local_weights, b, 1.0)

  # count unique DOFs across the kinematic tree union of contributing bodies
  cur_dof = support.vec_interp_body(-1)
  for i in range(local_nb):
    b = local_bodies[i]
    if b > 0:
      dofnum = body_dofnum[b]
      if dofnum > 0:
        cur_dof[i] = body_dofadr[b] + dofnum - 1

  rownnz = int(0)
  while True:
    da = int(-1)
    for i in range(local_nb):
      cd = cur_dof[i]
      if cd > da:
        da = cd
    if da < 0:
      break
    for i in range(local_nb):
      if cur_dof[i] == da:
        cur_dof[i] = dof_parentid[da]
    rownnz += 1
  return rownnz


@cache_kernel
def _efc_contact_init_flex(
  cone_type: types.ConeType,
  is_sparse: bool,
  newton: bool,
  flg_adhesion: bool,
  flg_speculative: bool,
  has_flex_interp: bool = True,
):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  IS_SPARSE = is_sparse

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    dof_parentid: wp.array[int],
    geom_bodyid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_celladr: wp.array[int],
    flex_cagevertadr: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_cellempty: wp.array[bool],
    flex_vertnode: wp.array[wp.vec4i],
    flex_vertweight: wp.array[wp.vec4],
    flex_elem: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    njmax_in: int,
    njmax_nnz_in: int,
    nacon_in: wp.array[int],
    # In:
    dist_in: wp.array[float],
    condim_in: wp.array[int],
    includemargin_in: wp.array[float],
    adhesion_in: wp.array[float],
    worldid_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    flex_in: wp.array[wp.vec2i],
    elem_in: wp.array[wp.vec2i],
    vert_in: wp.array[wp.vec2i],
    pos_in: wp.array[wp.vec3],
    type_in: wp.array[int],
    # Data out:
    nefc_out: wp.array[int],
    contact_efc_address_out: wp.array2d[int],
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_out: wp.array3d[float],
    efc_D_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    # Out:
    efc_nnz_out: wp.array[int],
  ):
    conid = wp.tid()

    if conid >= nacon_in[0]:
      return

    # Reused contact slots may contain addresses from a different contact dimension.
    ndim = wp.static(_contact_ndim(cone_type, flg_adhesion, flg_speculative))(
      type_in, condim_in, dist_in, includemargin_in, adhesion_in, conid
    )
    _clear_contact_efc_address(conid, ndim, contact_efc_address_out)
    if ndim == 0:
      return

    geom = geom_in[conid]

    worldid = worldid_in[conid]

    rownnz = int(0)
    rowadr = int(0)
    if wp.static(IS_SPARSE):
      geom = geom_in[conid]
      flex = flex_in[conid]
      elem = elem_in[conid]
      vert = vert_in[conid]
      con_pos = pos_in[conid]

      is_interp = False
      if wp.static(has_flex_interp):
        if geom[0] < 0 and flex[0] >= 0 and (vert[0] >= 0 or elem[0] >= 0):
          if flex_interp[flex[0]] != 0:
            is_interp = True
        if geom[1] < 0 and flex[1] >= 0 and (vert[1] >= 0 or elem[1] >= 0):
          if flex_interp[flex[1]] != 0:
            is_interp = True
        if is_interp:
          rownnz = _flex_interp_rownnz(
            body_weldid,
            body_dofnum,
            body_dofadr,
            jnt_bodyid,
            dof_parentid,
            geom_bodyid,
            flex_dim,
            flex_interp,
            flex_cellnum,
            flex_celladr,
            flex_cagevertadr,
            flex_nodeadr,
            flex_vertadr,
            flex_elemadr,
            flex_elemnum,
            flex_elemdataadr,
            flex_nodebodyid,
            flex_vertbodyid,
            flex_cellempty,
            flex_vertnode,
            flex_vertweight,
            flex_elem,
            flex_vert0,
            flex_rod_has_twist,
            flex_rod_edgeadr,
            flex_rod_edgenum,
            flex_rodedge_jnt,
            flex_elem_rodedge,
            flex_vert_rodelem,
            flexvert_xpos_in,
            worldid,
            conid,
            geom,
            flex,
            elem,
            vert,
            con_pos,
          )
      if not is_interp:
        # Standard path (including elements up to 4 bodies)
        body_ids1, weights1 = support.contact_bodies_and_weights(
          jnt_bodyid,
          geom_bodyid,
          flex_dim,
          flex_interp,
          flex_cellnum,
          flex_celladr,
          flex_cagevertadr,
          flex_nodeadr,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_vertbodyid,
          flex_cellempty,
          flex_vertnode,
          flex_vertweight,
          flex_elem,
          flex_vert0,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          flexvert_xpos_in,
          conid,
          0,
          geom,
          flex,
          elem,
          vert,
          con_pos,
          worldid,
        )
        body_ids2, weights2 = support.contact_bodies_and_weights(
          jnt_bodyid,
          geom_bodyid,
          flex_dim,
          flex_interp,
          flex_cellnum,
          flex_celladr,
          flex_cagevertadr,
          flex_nodeadr,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_nodebodyid,
          flex_vertbodyid,
          flex_cellempty,
          flex_vertnode,
          flex_vertweight,
          flex_elem,
          flex_vert0,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          flexvert_xpos_in,
          conid,
          1,
          geom,
          flex,
          elem,
          vert,
          con_pos,
          worldid,
        )

        b1_0 = body_weldid[body_ids1[0]]
        b1_1 = body_weldid[body_ids1[1]] if body_ids1[1] >= 0 else -1
        b1_2 = body_weldid[body_ids1[2]] if body_ids1[2] >= 0 else -1
        b1_3 = body_weldid[body_ids1[3]] if body_ids1[3] >= 0 else -1

        b2_0 = body_weldid[body_ids2[0]]
        b2_1 = body_weldid[body_ids2[1]] if body_ids2[1] >= 0 else -1
        b2_2 = body_weldid[body_ids2[2]] if body_ids2[2] >= 0 else -1
        b2_3 = body_weldid[body_ids2[3]] if body_ids2[3] >= 0 else -1

        dof1_0 = int(body_dofadr[b1_0] + body_dofnum[b1_0] - 1) if b1_0 >= 0 else -1
        dof1_1 = int(body_dofadr[b1_1] + body_dofnum[b1_1] - 1) if b1_1 >= 0 else -1
        dof1_2 = int(body_dofadr[b1_2] + body_dofnum[b1_2] - 1) if b1_2 >= 0 else -1
        dof1_3 = int(body_dofadr[b1_3] + body_dofnum[b1_3] - 1) if b1_3 >= 0 else -1

        dof2_0 = int(body_dofadr[b2_0] + body_dofnum[b2_0] - 1) if b2_0 >= 0 else -1
        dof2_1 = int(body_dofadr[b2_1] + body_dofnum[b2_1] - 1) if b2_1 >= 0 else -1
        dof2_2 = int(body_dofadr[b2_2] + body_dofnum[b2_2] - 1) if b2_2 >= 0 else -1
        dof2_3 = int(body_dofadr[b2_3] + body_dofnum[b2_3] - 1) if b2_3 >= 0 else -1

        # count non-zeros
        rownnz = int(0)
        while (
          dof1_0 >= 0 or dof1_1 >= 0 or dof1_2 >= 0 or dof1_3 >= 0 or dof2_0 >= 0 or dof2_1 >= 0 or dof2_2 >= 0 or dof2_3 >= 0
        ):
          da1_max = wp.max(dof1_0, wp.max(dof1_1, wp.max(dof1_2, dof1_3)))
          da2_max = wp.max(dof2_0, wp.max(dof2_1, wp.max(dof2_2, dof2_3)))
          da = wp.max(da1_max, da2_max)

          if dof1_0 == da:
            dof1_0 = dof_parentid[dof1_0]
          if dof1_1 == da:
            dof1_1 = dof_parentid[dof1_1]
          if dof1_2 == da:
            dof1_2 = dof_parentid[dof1_2]
          if dof1_3 == da:
            dof1_3 = dof_parentid[dof1_3]

          if dof2_0 == da:
            dof2_0 = dof_parentid[dof2_0]
          if dof2_1 == da:
            dof2_1 = dof_parentid[dof2_1]
          if dof2_2 == da:
            dof2_2 = dof_parentid[dof2_2]
          if dof2_3 == da:
            dof2_3 = dof_parentid[dof2_3]

          rownnz += 1

      rowadr = _reserve_efc_nnz(nefc_out, njmax_in, njmax_nnz_in, worldid, ndim, rownnz, efc_nnz_out)
      if rowadr < 0:
        for dim in range(ndim):
          contact_efc_address_out[conid, dim] = -1
        return

    # Allocate contiguous block of efcids; reject the contact as a whole if it straddles njmax
    base_efcid = wp.atomic_add(nefc_out, worldid, ndim)  # kernel_analyzer: ignore[atomic]
    if base_efcid + ndim > njmax_in:
      _reject_contact_efc(
        IS_SPARSE,
        njmax_in,
        njmax_nnz_in,
        worldid,
        conid,
        base_efcid,
        ndim,
        contact_efc_address_out,
        efc_type_out,
        efc_id_out,
        efc_J_rownnz_out,
        efc_J_rowadr_out,
        efc_D_out,
        efc_aref_out,
      )
      if wp.static(not IS_SPARSE):
        # Clear rejected dense Jacobian rows so tiled Hessian products see zeros.
        for efcid in range(base_efcid, wp.min(base_efcid + ndim, njmax_in)):
          for dof in range(efc_J_out.shape[2]):
            efc_J_out[worldid, efcid, dof] = 0.0
      return

    for dim in range(ndim):
      efcid = base_efcid + dim
      contact_efc_address_out[conid, dim] = efcid
      # This is redundant with the _efc_row call later but needed for the jac calculation
      efc_id_out[worldid, efcid] = conid
      if wp.static(IS_SPARSE):
        efc_J_rowadr_out[worldid, efcid] = rowadr + dim * rownnz
        efc_J_rownnz_out[worldid, efcid] = rownnz

    if wp.static(is_sparse and newton):
      jgid = wp.atomic_add(efc_jtdaj_nblock_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
      efc_jtdaj_adr_out[worldid, jgid] = base_efcid
      efc_jtdaj_nrow_out[worldid, jgid] = ndim

  return kernel


# lanes per contact in _efc_contact_jac_sparse
_CONTACT_JAC_LANES = 8


@wp.func
def _dof_chain_advance(dof_parentid: wp.array[int], da1: int, da2: int, n: int) -> Tuple[int, int]:
  """Advance the merged DOF chains of two bodies by n nonzeros."""
  for _ in range(n):
    da = wp.max(da1, da2)
    # common dofs and the ends of the chains are not nonzeros
    if da < 0 or da1 == da2:
      break
    if da1 == da:
      da1 = dof_parentid[da1]
    if da2 == da:
      da2 = dof_parentid[da2]
  return da1, da2


@cache_kernel
def _efc_contact_jac_sparse(cone_type: types.ConeType, nmaxdim: int, max_records: int = 0, deterministic: bool = False):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  vecdim = wp.types.vector(length=nmaxdim, dtype=float)
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  # Lane k of a contact computes the k-th nonzero for all of the contact's rows, so lanes write
  # consecutive addresses; one thread per row would scatter every store across sectors.
  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    dof_parentid: wp.array[int],
    geom_bodyid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    contact_efc_address_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    naconmax_in: int,
    nacon_in: wp.array[int],
    # In:
    condim_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    pos_in: wp.array[wp.vec3],
    frame_in: wp.array2d[wp.vec3],
    friction_in: wp.array2d[float],
    worldid_in: wp.array[int],
    ncontact_per_pass: int,
    # Data out:
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_Jqvel_out: wp.array2d[float],
  ):
    tid = wp.tid()
    lane = tid % _CONTACT_JAC_LANES

    for conid in range(tid / _CONTACT_JAC_LANES, wp.min(nacon_in[0], naconmax_in), ncontact_per_pass):
      efcid0 = contact_efc_address_in[conid, 0]
      if efcid0 < 0:
        continue

      worldid = worldid_in[conid]

      # all rows of a contact share the same nonzeros
      rownnz = efc_J_rownnz_in[worldid, efcid0]
      if lane >= rownnz:
        continue

      condim = condim_in[conid]

      geom = geom_in[conid]
      body1 = body_weldid[geom_bodyid[geom[0]]]
      body2 = body_weldid[geom_bodyid[geom[1]]]

      con_pos = pos_in[conid]
      offset1 = con_pos - subtree_com_in[worldid, body_rootid[body1]]
      offset2 = con_pos - subtree_com_in[worldid, body_rootid[body2]]
      if not wp.static(IS_ELLIPTIC):
        frame_0 = frame_in[conid, 0]

      da1 = int(body_dofadr[body1] + body_dofnum[body1] - 1)
      da2 = int(body_dofadr[body2] + body_dofnum[body2] - 1)
      da1, da2 = _dof_chain_advance(dof_parentid, da1, da2, lane)

      # per-lane partial sums, so a lane issues one atomic per row rather than one per nonzero
      Jqvel = vecdim()
      for nnz in range(lane, rownnz, _CONTACT_JAC_LANES):
        dofid = wp.max(da1, da2)
        # Common ancestors are excluded by the merged DOF traversal.
        offset = wp.where(da1 == dofid, offset1, offset2)
        cdof = cdof_in[worldid, dofid]
        jacp = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset)
        jacr = wp.spatial_top(cdof)
        if da1 == dofid:
          jacp_dif = -jacp
          jacr_dif = -jacr
        else:
          jacp_dif = jacp
          jacr_dif = jacr
        qvel = qvel_in[worldid, dofid]

        for dimid in range(nmaxdim):
          efcid = contact_efc_address_in[conid, dimid]
          if efcid < 0:
            continue

          if wp.static(IS_ELLIPTIC):
            J = float(0.0)
            if dimid < 3:
              frame_row = frame_in[conid, dimid]
              for xyz in range(3):
                J += frame_row[xyz] * jacp_dif[xyz]
            else:
              frame_row = frame_in[conid, dimid - 3]
              for xyz in range(3):
                J += frame_row[xyz] * jacr_dif[xyz]
          else:
            J = float(0.0)
            Ji = float(0.0)
            dimid2 = dimid / 2 + 1

            for xyz in range(3):
              J += frame_0[xyz] * jacp_dif[xyz]

              if condim > 1:
                if dimid2 < 3:
                  Ji += frame_in[conid, dimid2][xyz] * jacp_dif[xyz]
                else:
                  Ji += frame_in[conid, dimid2 - 3][xyz] * jacr_dif[xyz]

            if condim > 1:
              frii = friction_in[conid, dimid2 - 1]
              if dimid % 2 == 0:
                J += Ji * frii
              else:
                J -= Ji * frii

          sparseid = efc_J_rowadr_in[worldid, efcid] + nnz
          efc_J_colind_out[worldid, 0, sparseid] = dofid
          efc_J_out[worldid, 0, sparseid] = J
          Jqvel[dimid] += J * qvel

        if nnz + _CONTACT_JAC_LANES < rownnz:
          da1, da2 = _dof_chain_advance(dof_parentid, da1, da2, _CONTACT_JAC_LANES)

      for dimid in range(nmaxdim):
        efcid = contact_efc_address_in[conid, dimid]
        if efcid >= 0:
          # rows are zeroed by _efc_contact_init
          wp.atomic_add(efc_Jqvel_out, worldid, efcid, Jqvel[dimid])

  return kernel


@wp.func
def _rod_side_dof_jac_delta(
  # Model:
  body_rootid: wp.array[int],
  body_isdofancestor: wp.array2d[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  dofid: int,
  sgn: float,
  con_pos: wp.vec3,
  dof_twist: int,
  dp_twist: wp.vec3,
  dr_twist: wp.vec3,
  active_rod: bool,
  b0: int,
  b1: int,
  x0: wp.vec3,
  x1: wp.vec3,
  w0: float,
  w1: float,
  inv_le: float,
  t: wp.vec3,
  dvec: wp.vec3,
  t_cross_r: wp.vec3,
  g_psi: wp.vec3,
) -> Tuple[wp.vec3, wp.vec3]:
  dp = wp.vec3(0.0)
  dr = wp.vec3(0.0)
  if dofid == dof_twist:
    dp += dp_twist
    dr += dr_twist
  if active_rod:
    cdof = cdof_in[worldid, dofid]
    if b0 >= 0 and body_isdofancestor[b0, dofid] != 0:
      dp0, dr0 = support.rod_contact_dof_delta(
        cdof,
        x0 - subtree_com_in[worldid, body_rootid[b0]],
        con_pos - x0,
        t,
        dvec,
        t_cross_r,
        g_psi,
        sgn * w0,
        -sgn,
        inv_le,
      )
      dp += dp0
      dr += dr0
    if b1 >= 0 and body_isdofancestor[b1, dofid] != 0:
      dp1, dr1 = support.rod_contact_dof_delta(
        cdof,
        x1 - subtree_com_in[worldid, body_rootid[b1]],
        con_pos - x1,
        t,
        dvec,
        t_cross_r,
        g_psi,
        sgn * w1,
        sgn,
        inv_le,
      )
      dp += dp1
      dr += dr1
  return dp, dr


@wp.func
def _tile_rod_twist_jac(tid_idx: int, local_twist: int, d_twist: wp.vec3) -> wp.vec3:
  if tid_idx == local_twist:
    return d_twist
  return wp.vec3(0.0)


@wp.func
def _tile_rod_jacp(jv: wp.vec3, cdof_ang: wp.vec3, M_p: wp.mat33, arm_s: wp.vec3) -> wp.vec3:
  return M_p @ jv - wp.cross(cdof_ang, arm_s)


@wp.func
def _tile_rod_jacr(
  # In:
  jv: wp.vec3,
  cdof_ang: wp.vec3,
  t_s: wp.vec3,
  M_psi: wp.mat33,
  sgn_wk: float,
) -> wp.vec3:
  return wp.cross(t_s, jv) + M_psi @ jv - sgn_wk * cdof_ang


@cache_kernel
def _efc_contact_jac_sparse_flex(
  cone_type: types.ConeType,
  nmaxcondim: int,
  has_1d_flex: bool,
  has_flex_interp: bool,
):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  nmaxdim = nmaxcondim if IS_ELLIPTIC else max(1, 2 * (nmaxcondim - 1))
  vecdim = wp.types.vector(length=nmaxdim, dtype=float)

  @wp.func
  def _scatter_row(
    # In:
    worldid: int,
    sid: int,
    da: int,
    val: float,
    qvel_da: float,
    # Data out:
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
  ) -> float:
    efc_J_colind_out[worldid, 0, sid] = da
    efc_J_out[worldid, 0, sid] = val
    return val * qvel_da

  @wp.func
  def _scatter_pyr_pair(
    # In:
    worldid: int,
    base: int,
    rownnz: int,
    da: int,
    Jp0: float,
    Jt: float,
    qvel_da: float,
    # Data out:
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
  ) -> wp.vec2:
    Jp = Jp0 + Jt
    Jm = Jp0 - Jt
    return wp.vec2(
      _scatter_row(worldid, base, da, Jp, qvel_da, efc_J_colind_out, efc_J_out),
      _scatter_row(worldid, base + rownnz, da, Jm, qvel_da, efc_J_colind_out, efc_J_out),
    )

  @wp.func
  def _scatter_sparse_col(
    # In:
    worldid: int,
    condim: int,
    rowadr0: int,
    rownnz: int,
    nnz: int,
    da: int,
    qvel_da: float,
    jacp_dif: wp.vec3,
    jacr_dif: wp.vec3,
    frame_0: wp.vec3,
    frame_1: wp.vec3,
    frame_2: wp.vec3,
    fri: types.vec5,
    Jqvel: vecdim,
    # Data out:
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
  ) -> vecdim:
    """Projects contact Jacobian difference onto contact frame and scatters one CSR column."""
    Jp0 = wp.dot(frame_0, jacp_dif)
    base = rowadr0 + nnz
    if wp.static(IS_ELLIPTIC):
      Jqvel[0] += _scatter_row(worldid, base, da, Jp0, qvel_da, efc_J_colind_out, efc_J_out)
      if wp.static(nmaxcondim > 1):
        if condim > 1:
          Jqvel[1] += _scatter_row(worldid, base + rownnz, da, wp.dot(frame_1, jacp_dif), qvel_da, efc_J_colind_out, efc_J_out)
      if wp.static(nmaxcondim > 2):
        if condim > 2:
          Jqvel[2] += _scatter_row(
            worldid, base + 2 * rownnz, da, wp.dot(frame_2, jacp_dif), qvel_da, efc_J_colind_out, efc_J_out
          )
      if wp.static(nmaxcondim > 3):
        if condim > 3:
          Jqvel[3] += _scatter_row(
            worldid, base + 3 * rownnz, da, wp.dot(frame_0, jacr_dif), qvel_da, efc_J_colind_out, efc_J_out
          )
      if wp.static(nmaxcondim > 4):
        if condim > 4:
          Jqvel[4] += _scatter_row(
            worldid, base + 4 * rownnz, da, wp.dot(frame_1, jacr_dif), qvel_da, efc_J_colind_out, efc_J_out
          )
      if wp.static(nmaxcondim > 5):
        if condim > 5:
          Jqvel[5] += _scatter_row(
            worldid, base + 5 * rownnz, da, wp.dot(frame_2, jacr_dif), qvel_da, efc_J_colind_out, efc_J_out
          )
    else:
      if condim == 1:
        Jqvel[0] += _scatter_row(worldid, base, da, Jp0, qvel_da, efc_J_colind_out, efc_J_out)
      if wp.static(nmaxcondim > 1):
        if condim > 1:
          p = _scatter_pyr_pair(
            worldid, base, rownnz, da, Jp0, wp.dot(frame_1, jacp_dif) * fri[0], qvel_da, efc_J_colind_out, efc_J_out
          )
          Jqvel[0] += p[0]
          Jqvel[1] += p[1]
      if wp.static(nmaxcondim > 2):
        if condim > 2:
          p = _scatter_pyr_pair(
            worldid,
            base + 2 * rownnz,
            rownnz,
            da,
            Jp0,
            wp.dot(frame_2, jacp_dif) * fri[1],
            qvel_da,
            efc_J_colind_out,
            efc_J_out,
          )
          Jqvel[2] += p[0]
          Jqvel[3] += p[1]
      if wp.static(nmaxcondim > 3):
        if condim > 3:
          p = _scatter_pyr_pair(
            worldid,
            base + 4 * rownnz,
            rownnz,
            da,
            Jp0,
            wp.dot(frame_0, jacr_dif) * fri[2],
            qvel_da,
            efc_J_colind_out,
            efc_J_out,
          )
          Jqvel[4] += p[0]
          Jqvel[5] += p[1]
      if wp.static(nmaxcondim > 4):
        if condim > 4:
          p = _scatter_pyr_pair(
            worldid,
            base + 6 * rownnz,
            rownnz,
            da,
            Jp0,
            wp.dot(frame_1, jacr_dif) * fri[3],
            qvel_da,
            efc_J_colind_out,
            efc_J_out,
          )
          Jqvel[6] += p[0]
          Jqvel[7] += p[1]
      if wp.static(nmaxcondim > 5):
        if condim > 5:
          p = _scatter_pyr_pair(
            worldid,
            base + 8 * rownnz,
            rownnz,
            da,
            Jp0,
            wp.dot(frame_2, jacr_dif) * fri[4],
            qvel_da,
            efc_J_colind_out,
            efc_J_out,
          )
          Jqvel[8] += p[0]
          Jqvel[9] += p[1]
    return Jqvel

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_parentid: wp.array[int],
    geom_type: wp.array[int],
    geom_bodyid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_celladr: wp.array[int],
    flex_cagevertadr: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_cellempty: wp.array[bool],
    flex_vertnode: wp.array[wp.vec4i],
    flex_vertweight: wp.array[wp.vec4],
    flex_elem: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    body_isdofancestor: wp.array2d[int],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    contact_efc_address_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    nacon_in: wp.array[int],
    # In:
    dist_in: wp.array[float],
    condim_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    flex_in: wp.array[wp.vec2i],
    elem_in: wp.array[wp.vec2i],
    vert_in: wp.array[wp.vec2i],
    pos_in: wp.array[wp.vec3],
    frame_in: wp.array2d[wp.vec3],
    friction_in: wp.array2d[float],
    worldid_in: wp.array[int],
    # Data out:
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_Jqvel_out: wp.array2d[float],
  ):
    conid = wp.tid()

    if conid >= nacon_in[0]:
      return

    efcid0 = contact_efc_address_in[conid, 0]
    if efcid0 < 0:
      return

    worldid = worldid_in[conid]
    condim = condim_in[conid]

    geom = geom_in[conid]
    flex = flex_in[conid]
    elem = elem_in[conid]
    vert = vert_in[conid]
    con_pos = pos_in[conid]

    rowadr0 = efc_J_rowadr_in[worldid, efcid0]
    rownnz = efc_J_rownnz_in[worldid, efcid0]

    # Preload contact frame and friction coefficients once per contact.
    frame_0 = frame_in[conid, 0]
    frame_1 = wp.vec3(0.0)
    frame_2 = wp.vec3(0.0)
    if wp.static(nmaxcondim > 1):
      frame_1 = frame_in[conid, 1]
    if wp.static(nmaxcondim > 2):
      frame_2 = frame_in[conid, 2]
    fri = types.vec5(0.0)
    if wp.static(not IS_ELLIPTIC):
      if wp.static(nmaxcondim > 1):
        fri[0] = friction_in[conid, 0]
      if wp.static(nmaxcondim > 2):
        fri[1] = friction_in[conid, 1]
      if wp.static(nmaxcondim > 3):
        fri[2] = friction_in[conid, 2]
      if wp.static(nmaxcondim > 4):
        fri[3] = friction_in[conid, 3]
      if wp.static(nmaxcondim > 5):
        fri[4] = friction_in[conid, 4]

    Jqvel = vecdim(0.0)

    is_interp = False
    if wp.static(has_flex_interp):
      if geom[0] < 0 and flex[0] >= 0 and (vert[0] >= 0 or elem[0] >= 0):
        if flex_interp[flex[0]] != 0:
          is_interp = True
      if geom[1] < 0 and flex[1] >= 0 and (vert[1] >= 0 or elem[1] >= 0):
        if flex_interp[flex[1]] != 0:
          is_interp = True
      if is_interp:
        local_bodies = support.vec_interp_body(-1)
        local_weights = support.vec_interp_weight(0.0)
        local_nb = int(0)

        for side in range(2):
          sign = float(-1.0) if side == 0 else float(1.0)
          if geom[side] >= 0:
            b = body_weldid[geom_bodyid[geom[side]]]
            local_nb, local_bodies, local_weights = support.add_interp_weight(local_nb, local_bodies, local_weights, b, sign)
          elif flex[side] >= 0:
            f = flex[side]
            if flex_interp[f] != 0:
              local_nb, local_bodies, local_weights = support.add_flex_interp_weights(
                body_weldid,
                flex_dim,
                flex_interp,
                flex_cellnum,
                flex_celladr,
                flex_cagevertadr,
                flex_nodeadr,
                flex_vertadr,
                flex_elemdataadr,
                flex_nodebodyid,
                flex_cellempty,
                flex_vertnode,
                flex_vertweight,
                flex_elem,
                flex_vert0,
                flexvert_xpos_in,
                f,
                elem[side],
                vert[side],
                con_pos,
                worldid,
                sign,
                True,
                local_nb,
                local_bodies,
                local_weights,
              )
            else:
              body_ids, weights = support.contact_bodies_and_weights(
                jnt_bodyid,
                geom_bodyid,
                flex_dim,
                flex_interp,
                flex_cellnum,
                flex_celladr,
                flex_cagevertadr,
                flex_nodeadr,
                flex_vertadr,
                flex_elemadr,
                flex_elemnum,
                flex_elemdataadr,
                flex_nodebodyid,
                flex_vertbodyid,
                flex_cellempty,
                flex_vertnode,
                flex_vertweight,
                flex_elem,
                flex_vert0,
                flex_rod_has_twist,
                flex_rod_edgeadr,
                flex_rod_edgenum,
                flex_rodedge_jnt,
                flex_elem_rodedge,
                flex_vert_rodelem,
                flexvert_xpos_in,
                conid,
                side,
                geom,
                flex,
                elem,
                vert,
                con_pos,
                worldid,
              )
              for vi in range(4):
                if body_ids[vi] >= 0:
                  b = body_weldid[body_ids[vi]]
                  local_nb, local_bodies, local_weights = support.add_interp_weight(
                    local_nb, local_bodies, local_weights, b, weights[vi] * sign
                  )

        cur_dof = support.vec_interp_body(-1)
        for i in range(local_nb):
          b = local_bodies[i]
          if b > 0:
            dofnum = body_dofnum[b]
            if dofnum > 0:
              cur_dof[i] = body_dofadr[b] + dofnum - 1

        nnz = int(0)
        while nnz < rownnz:
          da = int(-1)
          for i in range(local_nb):
            cd = cur_dof[i]
            if cd > da:
              da = cd
          if da < 0:
            break

          jacp_dif = wp.vec3(0.0)
          jacr_dif = wp.vec3(0.0)
          for i in range(local_nb):
            if cur_dof[i] == da:
              w_sign = local_weights[i]
              if w_sign != 0.0:
                b = local_bodies[i]
                jp, jr = support.jac_dof(
                  body_parentid,
                  body_rootid,
                  dof_bodyid,
                  body_isdofancestor,
                  subtree_com_in,
                  cdof_in,
                  con_pos,
                  b,
                  da,
                  worldid,
                )
                jacp_dif += jp * w_sign
                if wp.static(nmaxcondim > 3):
                  jacr_dif += jr * w_sign
              cur_dof[i] = dof_parentid[da]

          Jqvel = _scatter_sparse_col(
            worldid,
            condim,
            rowadr0,
            rownnz,
            nnz,
            da,
            qvel_in[worldid, da],
            jacp_dif,
            jacr_dif,
            frame_0,
            frame_1,
            frame_2,
            fri,
            Jqvel,
            efc_J_colind_out,
            efc_J_out,
          )
          nnz += 1

    if not is_interp:
      # Non-interpolated flex path: use the 4-body lockstep tree-walk once per contact.
      body_ids1, weights1 = support.contact_bodies_and_weights(
        jnt_bodyid,
        geom_bodyid,
        flex_dim,
        flex_interp,
        flex_cellnum,
        flex_celladr,
        flex_cagevertadr,
        flex_nodeadr,
        flex_vertadr,
        flex_elemadr,
        flex_elemnum,
        flex_elemdataadr,
        flex_nodebodyid,
        flex_vertbodyid,
        flex_cellempty,
        flex_vertnode,
        flex_vertweight,
        flex_elem,
        flex_vert0,
        flex_rod_has_twist,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_jnt,
        flex_elem_rodedge,
        flex_vert_rodelem,
        flexvert_xpos_in,
        conid,
        0,
        geom,
        flex,
        elem,
        vert,
        con_pos,
        worldid,
      )
      body_ids2, weights2 = support.contact_bodies_and_weights(
        jnt_bodyid,
        geom_bodyid,
        flex_dim,
        flex_interp,
        flex_cellnum,
        flex_celladr,
        flex_cagevertadr,
        flex_nodeadr,
        flex_vertadr,
        flex_elemadr,
        flex_elemnum,
        flex_elemdataadr,
        flex_nodebodyid,
        flex_vertbodyid,
        flex_cellempty,
        flex_vertnode,
        flex_vertweight,
        flex_elem,
        flex_vert0,
        flex_rod_has_twist,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_jnt,
        flex_elem_rodedge,
        flex_vert_rodelem,
        flexvert_xpos_in,
        conid,
        1,
        geom,
        flex,
        elem,
        vert,
        con_pos,
        worldid,
      )

      if wp.static(has_1d_flex):
        con_dist = dist_in[conid]
        (
          dof_tw0,
          dp_tw0,
          dr_tw0,
          active_rod0,
          rb0_0,
          rb1_0,
          rx0_0,
          rx1_0,
          rw0_0,
          rw1_0,
          rinv_le0,
          rt0,
          rdvec0,
          rt_cross_r0,
          rg_psi0,
        ) = support.rod_contact_side_params(
          jnt_dofadr,
          geom_type,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_plasticadr,
          flex_vertbodyid,
          flex_elem,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          plastic_in,
          flexvert_xpos_in,
          worldid,
          0,
          geom,
          flex,
          elem,
          vert,
          con_dist,
          con_pos,
          frame_0,
        )
        (
          dof_tw1,
          dp_tw1,
          dr_tw1,
          active_rod1,
          rb0_1,
          rb1_1,
          rx0_1,
          rx1_1,
          rw0_1,
          rw1_1,
          rinv_le1,
          rt1,
          rdvec1,
          rt_cross_r1,
          rg_psi1,
        ) = support.rod_contact_side_params(
          jnt_dofadr,
          geom_type,
          flex_vertadr,
          flex_elemadr,
          flex_elemnum,
          flex_elemdataadr,
          flex_plasticadr,
          flex_vertbodyid,
          flex_elem,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          flex_elem_rodedge,
          flex_vert_rodelem,
          plastic_in,
          flexvert_xpos_in,
          worldid,
          1,
          geom,
          flex,
          elem,
          vert,
          con_dist,
          con_pos,
          frame_0,
        )

      # Skip fixed bodies.
      b1_0 = body_weldid[body_ids1[0]]
      b1_1 = body_weldid[body_ids1[1]] if body_ids1[1] >= 0 else -1
      b1_2 = body_weldid[body_ids1[2]] if body_ids1[2] >= 0 else -1
      b1_3 = body_weldid[body_ids1[3]] if body_ids1[3] >= 0 else -1

      b2_0 = body_weldid[body_ids2[0]]
      b2_1 = body_weldid[body_ids2[1]] if body_ids2[1] >= 0 else -1
      b2_2 = body_weldid[body_ids2[2]] if body_ids2[2] >= 0 else -1
      b2_3 = body_weldid[body_ids2[3]] if body_ids2[3] >= 0 else -1

      dof1_0 = int(body_dofadr[b1_0] + body_dofnum[b1_0] - 1) if b1_0 >= 0 else -1
      dof1_1 = int(body_dofadr[b1_1] + body_dofnum[b1_1] - 1) if b1_1 >= 0 else -1
      dof1_2 = int(body_dofadr[b1_2] + body_dofnum[b1_2] - 1) if b1_2 >= 0 else -1
      dof1_3 = int(body_dofadr[b1_3] + body_dofnum[b1_3] - 1) if b1_3 >= 0 else -1
      da1 = wp.max(dof1_0, wp.max(dof1_1, wp.max(dof1_2, dof1_3)))

      dof2_0 = int(body_dofadr[b2_0] + body_dofnum[b2_0] - 1) if b2_0 >= 0 else -1
      dof2_1 = int(body_dofadr[b2_1] + body_dofnum[b2_1] - 1) if b2_1 >= 0 else -1
      dof2_2 = int(body_dofadr[b2_2] + body_dofnum[b2_2] - 1) if b2_2 >= 0 else -1
      dof2_3 = int(body_dofadr[b2_3] + body_dofnum[b2_3] - 1) if b2_3 >= 0 else -1
      da2 = wp.max(dof2_0, wp.max(dof2_1, wp.max(dof2_2, dof2_3)))

      da = wp.max(da1, da2)
      nnz = int(0)

      while nnz < rownnz:
        jac1p = wp.vec3(0.0)
        if wp.static(nmaxcondim > 3):
          jac1r = wp.vec3(0.0)
        if dof1_0 == da and weights1[0] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b1_0, da, worldid
          )
          jac1p += jp * weights1[0]
          if wp.static(nmaxcondim > 3):
            jac1r += jr * weights1[0]
        if dof1_1 == da and weights1[1] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b1_1, da, worldid
          )
          jac1p += jp * weights1[1]
          if wp.static(nmaxcondim > 3):
            jac1r += jr * weights1[1]
        if dof1_2 == da and weights1[2] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b1_2, da, worldid
          )
          jac1p += jp * weights1[2]
          if wp.static(nmaxcondim > 3):
            jac1r += jr * weights1[2]
        if dof1_3 == da and weights1[3] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b1_3, da, worldid
          )
          jac1p += jp * weights1[3]
          if wp.static(nmaxcondim > 3):
            jac1r += jr * weights1[3]

        jac2p = wp.vec3(0.0)
        if wp.static(nmaxcondim > 3):
          jac2r = wp.vec3(0.0)
        if dof2_0 == da and weights2[0] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b2_0, da, worldid
          )
          jac2p += jp * weights2[0]
          if wp.static(nmaxcondim > 3):
            jac2r += jr * weights2[0]
        if dof2_1 == da and weights2[1] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b2_1, da, worldid
          )
          jac2p += jp * weights2[1]
          if wp.static(nmaxcondim > 3):
            jac2r += jr * weights2[1]
        if dof2_2 == da and weights2[2] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b2_2, da, worldid
          )
          jac2p += jp * weights2[2]
          if wp.static(nmaxcondim > 3):
            jac2r += jr * weights2[2]
        if dof2_3 == da and weights2[3] != 0.0:
          jp, jr = support.jac_dof(
            body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, con_pos, b2_3, da, worldid
          )
          jac2p += jp * weights2[3]
          if wp.static(nmaxcondim > 3):
            jac2r += jr * weights2[3]

        jacp_dif = jac2p - jac1p
        jacr_dif = wp.vec3(0.0)
        if wp.static(nmaxcondim > 3):
          jacr_dif = jac2r - jac1r

        if wp.static(has_1d_flex):
          dp_r0, dr_r0 = _rod_side_dof_jac_delta(
            body_rootid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            worldid,
            da,
            -1.0,
            con_pos,
            dof_tw0,
            dp_tw0,
            dr_tw0,
            active_rod0,
            rb0_0,
            rb1_0,
            rx0_0,
            rx1_0,
            rw0_0,
            rw1_0,
            rinv_le0,
            rt0,
            rdvec0,
            rt_cross_r0,
            rg_psi0,
          )
          dp_r1, dr_r1 = _rod_side_dof_jac_delta(
            body_rootid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            worldid,
            da,
            1.0,
            con_pos,
            dof_tw1,
            dp_tw1,
            dr_tw1,
            active_rod1,
            rb0_1,
            rb1_1,
            rx0_1,
            rx1_1,
            rw0_1,
            rw1_1,
            rinv_le1,
            rt1,
            rdvec1,
            rt_cross_r1,
            rg_psi1,
          )
          jacp_dif += dp_r0 + dp_r1
          if wp.static(nmaxcondim > 3):
            jacr_dif += dr_r0 + dr_r1

        Jqvel = _scatter_sparse_col(
          worldid,
          condim,
          rowadr0,
          rownnz,
          nnz,
          da,
          qvel_in[worldid, da],
          jacp_dif,
          jacr_dif,
          frame_0,
          frame_1,
          frame_2,
          fri,
          Jqvel,
          efc_J_colind_out,
          efc_J_out,
        )
        nnz += 1

        # Advance tree pointers.
        if dof1_0 == da:
          dof1_0 = dof_parentid[dof1_0]
        if dof1_1 == da:
          dof1_1 = dof_parentid[dof1_1]
        if dof1_2 == da:
          dof1_2 = dof_parentid[dof1_2]
        if dof1_3 == da:
          dof1_3 = dof_parentid[dof1_3]
        da1 = wp.max(dof1_0, wp.max(dof1_1, wp.max(dof1_2, dof1_3)))

        if dof2_0 == da:
          dof2_0 = dof_parentid[dof2_0]
        if dof2_1 == da:
          dof2_1 = dof_parentid[dof2_1]
        if dof2_2 == da:
          dof2_2 = dof_parentid[dof2_2]
        if dof2_3 == da:
          dof2_3 = dof_parentid[dof2_3]
        da2 = wp.max(dof2_0, wp.max(dof2_1, wp.max(dof2_2, dof2_3)))

        da = wp.max(da1, da2)

    if wp.static(IS_ELLIPTIC):
      ndim = condim
    else:
      ndim = 1 if condim == 1 else 2 * (condim - 1)
    for dimid in range(ndim):
      efc_Jqvel_out[worldid, efcid0 + dimid] = Jqvel[dimid]

  return kernel


@wp.func
def _group_dof(dof: int, col: int, ndof: int) -> int:
  """A group column's DOF, -1 past the group's DOFs (gathered loads read zero there)."""
  return wp.where(col < ndof, dof, -1)


@cache_kernel
def _efc_contact_jac_dense(tile_size: int, cone_type: types.ConeType, nmaxcondim: int, island: bool = False):
  # one tile spans a world's DOFs (dense Jacobians have at most 60) or an island group's (its dense
  # rows); without DOFs it still writes Jqvel
  TILE_SIZE = max(tile_size, 1)
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  ISLAND = island

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    geom_bodyid: wp.array[int],
    body_isdofancestor: wp.array2d[int],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nl_in: wp.array[int],
    nefc_in: wp.array[int],
    qvel_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    contact_efc_address_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    island_nefc_in: wp.array2d[int],
    island_iefcadr_in: wp.array2d[int],
    map_idof2dof_in: wp.array2d[int],
    njmax_in: int,
    # In:
    condim_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    pos_in: wp.array[wp.vec3],
    frame_in: wp.array2d[wp.vec3],
    friction_in: wp.array2d[float],
    island_rowadr_in: wp.array2d[int],
    group_dense_in: wp.array2d[wp.vec4i],
    group_idofadr_in: wp.array2d[int],
    group_nv_in: wp.array2d[int],
    group_island0_in: wp.array2d[int],
    group_nisland_in: wp.array2d[int],
    # Data out:
    efc_J_out: wp.array3d[float],
    efc_Jqvel_out: wp.array2d[float],
  ):
    """Dense contact rows of a world, or (island) of an island group with dense rows.

    Island: efc_J_out is efc.J, whose block of the group holds its dense rows, a row of its DOFs in
    group order each (see island._island_world). Only the contact rows of the group's islands are
    written.
    """
    worldid, groupid = wp.tid()

    efcid_start = int(0)
    efcid_end = int(0)
    island0 = int(0)
    nisland = int(1)
    dense = wp.vec4i(0)
    if wp.static(ISLAND):
      dense = group_dense_in[worldid, groupid]
      if dense[0] == 0:
        return
      island0 = group_island0_in[worldid, groupid]
      nisland = group_nisland_in[worldid, groupid]
      dofs = wp.tile_map(
        _group_dof,
        wp.tile_load(map_idof2dof_in[worldid], shape=TILE_SIZE, offset=group_idofadr_in[worldid, groupid], bounds_check=True),
        wp.tile_arange(TILE_SIZE, dtype=int),
        wp.tile_full(TILE_SIZE, group_nv_in[worldid, groupid], dtype=int),
      )
      cdof_tile = wp.tile_load_indexed(cdof_in[worldid], dofs, shape=(TILE_SIZE,))
      qvel_tile = wp.tile_load_indexed(qvel_in[worldid], dofs, shape=(TILE_SIZE,))
    else:
      efcid_start = ne_in[worldid] + nf_in[worldid] + nl_in[worldid]
      efcid_end = wp.min(nefc_in[worldid], njmax_in)
      cdof_tile = wp.tile_load(cdof_in[worldid], shape=TILE_SIZE, offset=0, bounds_check=True)
      qvel_tile = wp.tile_load(qvel_in[worldid], shape=TILE_SIZE, offset=0, bounds_check=True)

    prev_conid = int(-1)
    condim = int(0)

    for k in range(nisland):
      if wp.static(ISLAND):
        islandid = island0 + k
        efcid_start = island_rowadr_in[worldid, islandid * ROW_CLASSES + ROW_CONTACT]
        efcid_end = wp.min(island_iefcadr_in[worldid, islandid] + island_nefc_in[worldid, islandid], njmax_in)
      for efcid in range(efcid_start, efcid_end):
        conid = efc_id_in[worldid, efcid]
        if conid < 0:
          zeros = wp.tile_zeros(shape=TILE_SIZE, dtype=float)
          if wp.static(ISLAND):
            stride = dense_stride(dense[0])
            adr = dense[1] + (efcid - dense[3]) * stride
            row = wp.array(ptr=efc_J_out[worldid, 0].ptr + wp.uint64(adr) * wp.uint64(4), shape=(stride,), dtype=float)
            wp.tile_store(row, zeros, bounds_check=True)
          else:
            wp.tile_store(efc_J_out[worldid, efcid], zeros, bounds_check=True)
          continue

        # Recompute per-contact data only when contact changes
        if conid != prev_conid:
          prev_conid = conid
          condim = condim_in[conid]
          first_efcid = contact_efc_address_in[conid, 0]

          geom = geom_in[conid]
          body1 = geom_bodyid[geom[0]]
          body2 = geom_bodyid[geom[1]]

          con_pos = pos_in[conid]
          offset1 = con_pos - subtree_com_in[worldid, body_rootid[body1]]
          if wp.static(ISLAND):
            affects1_tile = wp.tile_load_indexed(body_isdofancestor[body1], dofs, shape=(TILE_SIZE,))
          else:
            affects1_tile = wp.tile_load(body_isdofancestor[body1], shape=TILE_SIZE, offset=0, bounds_check=True)
          jacp1_tile = wp.tile_map(support._compute_jacp, cdof_tile, offset1, affects1_tile)
          jacr1_tile = wp.tile_map(support._compute_jacr, cdof_tile, affects1_tile)

          offset2 = con_pos - subtree_com_in[worldid, body_rootid[body2]]
          if wp.static(ISLAND):
            affects2_tile = wp.tile_load_indexed(body_isdofancestor[body2], dofs, shape=(TILE_SIZE,))
          else:
            affects2_tile = wp.tile_load(body_isdofancestor[body2], shape=TILE_SIZE, offset=0, bounds_check=True)
          jacp2_tile = wp.tile_map(support._compute_jacp, cdof_tile, offset2, affects2_tile)
          jacr2_tile = wp.tile_map(support._compute_jacr, cdof_tile, affects2_tile)

          jacp_dif_tile = wp.tile_map(wp.sub, jacp2_tile, jacp1_tile)
          jacr_dif_tile = wp.tile_map(wp.sub, jacr2_tile, jacr1_tile)

          if not wp.static(IS_ELLIPTIC):
            frame_0 = frame_in[conid, 0]
            Ji_0p_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_0)

            if condim > 1:
              Ji_0r_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_0)
              frame_1 = frame_in[conid, 1]
              Ji_1p_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_1)
              Ji_1r_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_1)
              frame_2 = frame_in[conid, 2]
              Ji_2p_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_2)
              Ji_2r_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_2)

        if wp.static(IS_ELLIPTIC):
          dimid = efcid - first_efcid
          if wp.static(nmaxcondim <= 3) or dimid < 3:
            frame_idx = dimid
          else:
            frame_idx = dimid - 3

          frame_row = frame_in[conid, frame_idx]

          if wp.static(nmaxcondim <= 3) or dimid < 3:
            J_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_row)
          else:
            J_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_row)
        else:
          J_tile = Ji_0p_tile
          if wp.static(nmaxcondim > 1) and condim > 1:
            dimid = efcid - first_efcid
            dimid2 = dimid / 2 + 1
            frii = friction_in[conid, dimid2 - 1]
            frii_sign = frii * (1.0 - 2.0 * float(dimid & 1))

            if dimid2 == 1:
              J_tile = wp.tile_map(wp.add, J_tile, wp.tile_map(wp.mul, Ji_1p_tile, frii_sign))
            elif dimid2 == 2:
              J_tile = wp.tile_map(wp.add, J_tile, wp.tile_map(wp.mul, Ji_2p_tile, frii_sign))
            elif wp.static(nmaxcondim > 3) and dimid2 == 3:
              J_tile = wp.tile_map(wp.add, J_tile, wp.tile_map(wp.mul, Ji_0r_tile, frii_sign))
            elif wp.static(nmaxcondim > 4) and dimid2 == 4:
              J_tile = wp.tile_map(wp.add, J_tile, wp.tile_map(wp.mul, Ji_1r_tile, frii_sign))
            elif wp.static(nmaxcondim > 4):
              J_tile = wp.tile_map(wp.add, J_tile, wp.tile_map(wp.mul, Ji_2r_tile, frii_sign))

        if wp.static(ISLAND):
          # the group's block in efc.J: rows of its n DOFs (see island._island_world)
          stride = dense_stride(dense[0])
          adr = dense[1] + (efcid - dense[3]) * stride
          row = wp.array(ptr=efc_J_out[worldid, 0].ptr + wp.uint64(adr) * wp.uint64(4), shape=(stride,), dtype=float)
          wp.tile_store(row, J_tile, bounds_check=True)
        else:
          wp.tile_store(efc_J_out[worldid, efcid], J_tile, bounds_check=True)

        Jqvel_tile = wp.tile_map(wp.mul, J_tile, qvel_tile)
        Jqvel_sum = wp.tile_reduce(wp.add, Jqvel_tile)
        wp.tile_store(efc_Jqvel_out[worldid], Jqvel_sum, offset=efcid)

  return kernel


@cache_kernel
def _efc_contact_jac_dense_flex(nv_pad: int, cone_type: types.ConeType, nmaxcondim: int, has_1d_flex: bool):
  # one tile spans the DOFs (dense Jacobians have at most 60); without DOFs it still writes Jqvel
  TILE_SIZE = max(nv_pad, 1)
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    geom_type: wp.array[int],
    geom_bodyid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_celladr: wp.array[int],
    flex_cagevertadr: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_cellempty: wp.array[bool],
    flex_vertnode: wp.array[wp.vec4i],
    flex_vertweight: wp.array[wp.vec4],
    flex_elem: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    body_isdofancestor: wp.array2d[int],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    contact_efc_address_in: wp.array2d[int],
    naconmax_in: int,
    nacon_in: wp.array[int],
    # In:
    dist_in: wp.array[float],
    condim_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    flex_in: wp.array[wp.vec2i],
    elem_in: wp.array[wp.vec2i],
    vert_in: wp.array[wp.vec2i],
    pos_in: wp.array[wp.vec3],
    frame_in: wp.array2d[wp.vec3],
    friction_in: wp.array2d[float],
    worldid_in: wp.array[int],
    ncontact_per_pass: int,
    # Data out:
    efc_J_out: wp.array3d[float],
    efc_Jqvel_out: wp.array2d[float],
  ):
    tid = wp.tid()
    tid_tile = wp.tile_arange(TILE_SIZE, dtype=int)
    nacon = wp.min(nacon_in[0], naconmax_in)

    for conid in range(tid, nacon, ncontact_per_pass):
      first_efcid = contact_efc_address_in[conid, 0]
      if first_efcid < 0:
        continue

      worldid = worldid_in[conid]
      condim = condim_in[conid]
      cdof_tile = wp.tile_load(cdof_in[worldid], shape=TILE_SIZE, bounds_check=True)
      qvel_tile = wp.tile_load(qvel_in[worldid], shape=TILE_SIZE, bounds_check=True)

      geom = geom_in[conid]
      flex = flex_in[conid]
      elem = elem_in[conid]
      vert = vert_in[conid]
      con_pos = pos_in[conid]

      body_ids1, weights1 = support.contact_bodies_and_weights(
        jnt_bodyid,
        geom_bodyid,
        flex_dim,
        flex_interp,
        flex_cellnum,
        flex_celladr,
        flex_cagevertadr,
        flex_nodeadr,
        flex_vertadr,
        flex_elemadr,
        flex_elemnum,
        flex_elemdataadr,
        flex_nodebodyid,
        flex_vertbodyid,
        flex_cellempty,
        flex_vertnode,
        flex_vertweight,
        flex_elem,
        flex_vert0,
        flex_rod_has_twist,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_jnt,
        flex_elem_rodedge,
        flex_vert_rodelem,
        flexvert_xpos_in,
        conid,
        0,
        geom,
        flex,
        elem,
        vert,
        con_pos,
        worldid,
      )
      body_ids2, weights2 = support.contact_bodies_and_weights(
        jnt_bodyid,
        geom_bodyid,
        flex_dim,
        flex_interp,
        flex_cellnum,
        flex_celladr,
        flex_cagevertadr,
        flex_nodeadr,
        flex_vertadr,
        flex_elemadr,
        flex_elemnum,
        flex_elemdataadr,
        flex_nodebodyid,
        flex_vertbodyid,
        flex_cellempty,
        flex_vertnode,
        flex_vertweight,
        flex_elem,
        flex_vert0,
        flex_rod_has_twist,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_jnt,
        flex_elem_rodedge,
        flex_vert_rodelem,
        flexvert_xpos_in,
        conid,
        1,
        geom,
        flex,
        elem,
        vert,
        con_pos,
        worldid,
      )

      b1_0 = body_ids1[0]
      b1_1 = body_ids1[1]
      b1_2 = body_ids1[2]
      b1_3 = body_ids1[3]

      b2_0 = body_ids2[0]
      b2_1 = body_ids2[1]
      b2_2 = body_ids2[2]
      b2_3 = body_ids2[3]

      # Weighted jacp for side 1
      jacp1_tile = wp.tile_map(
        support._compute_jacp,
        cdof_tile,
        con_pos - subtree_com_in[worldid, body_rootid[b1_0]],
        wp.tile_load(body_isdofancestor[b1_0], shape=TILE_SIZE, bounds_check=True),
      )
      jacp1_tile = wp.tile_map(wp.mul, jacp1_tile, weights1[0])
      if b1_1 >= 0 and weights1[1] != 0.0:
        t_jacp = wp.tile_map(
          support._compute_jacp,
          cdof_tile,
          con_pos - subtree_com_in[worldid, body_rootid[b1_1]],
          wp.tile_load(body_isdofancestor[b1_1], shape=TILE_SIZE, bounds_check=True),
        )
        jacp1_tile = wp.tile_map(wp.add, jacp1_tile, wp.tile_map(wp.mul, t_jacp, weights1[1]))
      if b1_2 >= 0 and weights1[2] != 0.0:
        t_jacp = wp.tile_map(
          support._compute_jacp,
          cdof_tile,
          con_pos - subtree_com_in[worldid, body_rootid[b1_2]],
          wp.tile_load(body_isdofancestor[b1_2], shape=TILE_SIZE, bounds_check=True),
        )
        jacp1_tile = wp.tile_map(wp.add, jacp1_tile, wp.tile_map(wp.mul, t_jacp, weights1[2]))
      if b1_3 >= 0 and weights1[3] != 0.0:
        t_jacp = wp.tile_map(
          support._compute_jacp,
          cdof_tile,
          con_pos - subtree_com_in[worldid, body_rootid[b1_3]],
          wp.tile_load(body_isdofancestor[b1_3], shape=TILE_SIZE, bounds_check=True),
        )
        jacp1_tile = wp.tile_map(wp.add, jacp1_tile, wp.tile_map(wp.mul, t_jacp, weights1[3]))

      # Weighted jacp for side 2
      jacp2_tile = wp.tile_map(
        support._compute_jacp,
        cdof_tile,
        con_pos - subtree_com_in[worldid, body_rootid[b2_0]],
        wp.tile_load(body_isdofancestor[b2_0], shape=TILE_SIZE, bounds_check=True),
      )
      jacp2_tile = wp.tile_map(wp.mul, jacp2_tile, weights2[0])
      if b2_1 >= 0 and weights2[1] != 0.0:
        t_jacp = wp.tile_map(
          support._compute_jacp,
          cdof_tile,
          con_pos - subtree_com_in[worldid, body_rootid[b2_1]],
          wp.tile_load(body_isdofancestor[b2_1], shape=TILE_SIZE, bounds_check=True),
        )
        jacp2_tile = wp.tile_map(wp.add, jacp2_tile, wp.tile_map(wp.mul, t_jacp, weights2[1]))
      if b2_2 >= 0 and weights2[2] != 0.0:
        t_jacp = wp.tile_map(
          support._compute_jacp,
          cdof_tile,
          con_pos - subtree_com_in[worldid, body_rootid[b2_2]],
          wp.tile_load(body_isdofancestor[b2_2], shape=TILE_SIZE, bounds_check=True),
        )
        jacp2_tile = wp.tile_map(wp.add, jacp2_tile, wp.tile_map(wp.mul, t_jacp, weights2[2]))
      if b2_3 >= 0 and weights2[3] != 0.0:
        t_jacp = wp.tile_map(
          support._compute_jacp,
          cdof_tile,
          con_pos - subtree_com_in[worldid, body_rootid[b2_3]],
          wp.tile_load(body_isdofancestor[b2_3], shape=TILE_SIZE, bounds_check=True),
        )
        jacp2_tile = wp.tile_map(wp.add, jacp2_tile, wp.tile_map(wp.mul, t_jacp, weights2[3]))

      jacp_dif_tile = wp.tile_map(wp.sub, jacp2_tile, jacp1_tile)

      if wp.static(nmaxcondim > 3):
        # Weighted jacr for side 1
        jacr1_tile = wp.tile_map(
          support._compute_jacr,
          cdof_tile,
          wp.tile_load(body_isdofancestor[b1_0], shape=TILE_SIZE, bounds_check=True),
        )
        jacr1_tile = wp.tile_map(wp.mul, jacr1_tile, weights1[0])
        if b1_1 >= 0 and weights1[1] != 0.0:
          t_jacr = wp.tile_map(
            support._compute_jacr,
            cdof_tile,
            wp.tile_load(body_isdofancestor[b1_1], shape=TILE_SIZE, bounds_check=True),
          )
          jacr1_tile = wp.tile_map(wp.add, jacr1_tile, wp.tile_map(wp.mul, t_jacr, weights1[1]))
        if b1_2 >= 0 and weights1[2] != 0.0:
          t_jacr = wp.tile_map(
            support._compute_jacr,
            cdof_tile,
            wp.tile_load(body_isdofancestor[b1_2], shape=TILE_SIZE, bounds_check=True),
          )
          jacr1_tile = wp.tile_map(wp.add, jacr1_tile, wp.tile_map(wp.mul, t_jacr, weights1[2]))
        if b1_3 >= 0 and weights1[3] != 0.0:
          t_jacr = wp.tile_map(
            support._compute_jacr,
            cdof_tile,
            wp.tile_load(body_isdofancestor[b1_3], shape=TILE_SIZE, bounds_check=True),
          )
          jacr1_tile = wp.tile_map(wp.add, jacr1_tile, wp.tile_map(wp.mul, t_jacr, weights1[3]))

        # Weighted jacr for side 2
        jacr2_tile = wp.tile_map(
          support._compute_jacr,
          cdof_tile,
          wp.tile_load(body_isdofancestor[b2_0], shape=TILE_SIZE, bounds_check=True),
        )
        jacr2_tile = wp.tile_map(wp.mul, jacr2_tile, weights2[0])
        if b2_1 >= 0 and weights2[1] != 0.0:
          t_jacr = wp.tile_map(
            support._compute_jacr,
            cdof_tile,
            wp.tile_load(body_isdofancestor[b2_1], shape=TILE_SIZE, bounds_check=True),
          )
          jacr2_tile = wp.tile_map(wp.add, jacr2_tile, wp.tile_map(wp.mul, t_jacr, weights2[1]))
        if b2_2 >= 0 and weights2[2] != 0.0:
          t_jacr = wp.tile_map(
            support._compute_jacr,
            cdof_tile,
            wp.tile_load(body_isdofancestor[b2_2], shape=TILE_SIZE, bounds_check=True),
          )
          jacr2_tile = wp.tile_map(wp.add, jacr2_tile, wp.tile_map(wp.mul, t_jacr, weights2[2]))
        if b2_3 >= 0 and weights2[3] != 0.0:
          t_jacr = wp.tile_map(
            support._compute_jacr,
            cdof_tile,
            wp.tile_load(body_isdofancestor[b2_3], shape=TILE_SIZE, bounds_check=True),
          )
          jacr2_tile = wp.tile_map(wp.add, jacr2_tile, wp.tile_map(wp.mul, t_jacr, weights2[3]))

        jacr_dif_tile = wp.tile_map(wp.sub, jacr2_tile, jacr1_tile)

      if wp.static(has_1d_flex):
        con_dist = dist_in[conid]
        con_normal = frame_in[conid, 0]
        for side_rod in range(2):
          (
            dof_tw,
            dp_tw,
            dr_tw,
            active_rod,
            rb0,
            rb1,
            rx0,
            rx1,
            rw0,
            rw1,
            rinv_le,
            rt,
            rdvec,
            rt_cross_r,
            rg_psi,
          ) = support.rod_contact_side_params(
            jnt_dofadr,
            geom_type,
            flex_vertadr,
            flex_elemadr,
            flex_elemnum,
            flex_elemdataadr,
            flex_plasticadr,
            flex_vertbodyid,
            flex_elem,
            flex_rod_has_twist,
            flex_rod_edgeadr,
            flex_rod_edgenum,
            flex_rodedge_jnt,
            flex_elem_rodedge,
            flex_vert_rodelem,
            plastic_in,
            flexvert_xpos_in,
            worldid,
            side_rod,
            geom,
            flex,
            elem,
            vert,
            con_dist,
            con_pos,
            con_normal,
          )
          if dof_tw >= 0:
            jacp_dif_tile = wp.tile_map(
              wp.add,
              jacp_dif_tile,
              wp.tile_map(_tile_rod_twist_jac, tid_tile, dof_tw, dp_tw),
            )
            if wp.static(nmaxcondim > 3):
              jacr_dif_tile = wp.tile_map(
                wp.add,
                jacr_dif_tile,
                wp.tile_map(_tile_rod_twist_jac, tid_tile, dof_tw, dr_tw),
              )
          if active_rod:
            rsgn = 1.0 if side_rod == 1 else -1.0
            for k_end in range(2):
              rbk = rb0 if k_end == 0 else rb1
              rxk = rx0 if k_end == 0 else rx1
              rwk = rw0 if k_end == 0 else rw1
              resgn = -1.0 if k_end == 0 else 1.0
              if rbk >= 0:
                aff_tile = wp.tile_load(
                  body_isdofancestor[rbk],
                  shape=TILE_SIZE,
                  bounds_check=True,
                )
                jv_tile = wp.tile_map(
                  support._compute_jacp,
                  cdof_tile,
                  rxk - subtree_com_in[worldid, body_rootid[rbk]],
                  aff_tile,
                )
                ang_tile = wp.tile_map(support._compute_jacr, cdof_tile, aff_tile)
                sgn_esgn = rsgn * resgn
                sgn_wk = rsgn * rwk
                ra = sgn_esgn * rinv_le * wp.dot(rdvec, rt)
                M_p = (
                  wp.outer(rt, (-sgn_esgn * rinv_le) * rdvec) + wp.diag(wp.vec3(ra)) + wp.outer(rt_cross_r, sgn_esgn * rg_psi)
                )
                arm_s = sgn_wk * (con_pos - rxk)
                jacp_dif_tile = wp.tile_map(
                  wp.add,
                  jacp_dif_tile,
                  wp.tile_map(_tile_rod_jacp, jv_tile, ang_tile, M_p, arm_s),
                )
                if wp.static(nmaxcondim > 3):
                  t_s = (sgn_esgn * rinv_le) * rt
                  M_psi = wp.outer(rt, sgn_esgn * rg_psi)
                  jacr_dif_tile = wp.tile_map(
                    wp.add,
                    jacr_dif_tile,
                    wp.tile_map(
                      _tile_rod_jacr,
                      jv_tile,
                      ang_tile,
                      t_s,
                      M_psi,
                      sgn_wk,
                    ),
                  )

      if wp.static(IS_ELLIPTIC):
        for dimid in range(condim):
          efcid = first_efcid + dimid
          if wp.static(nmaxcondim <= 3):
            frame_row = frame_in[conid, dimid]
            J_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_row)
          elif dimid < 3:
            frame_row = frame_in[conid, dimid]
            J_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_row)
          else:
            frame_row = frame_in[conid, dimid - 3]
            J_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_row)
          wp.tile_store(efc_J_out[worldid, efcid], J_tile, bounds_check=True)
          Jqvel_sum = wp.tile_reduce(wp.add, wp.tile_map(wp.mul, J_tile, qvel_tile))
          wp.tile_store(efc_Jqvel_out[worldid], Jqvel_sum, offset=efcid)
      else:
        frame_0 = frame_in[conid, 0]
        Ji_0p_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_0)
        if condim == 1:
          wp.tile_store(efc_J_out[worldid, first_efcid], Ji_0p_tile, bounds_check=True)
          Jqvel_sum = wp.tile_reduce(wp.add, wp.tile_map(wp.mul, Ji_0p_tile, qvel_tile))
          wp.tile_store(efc_Jqvel_out[worldid], Jqvel_sum, offset=first_efcid)
        elif wp.static(nmaxcondim > 1):
          frame_1 = frame_in[conid, 1]
          Ji_1p_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_1)
          frame_2 = frame_in[conid, 2]
          Ji_2p_tile = wp.tile_map(wp.dot, jacp_dif_tile, frame_2)
          if wp.static(nmaxcondim > 3):
            Ji_0r_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_0)
          if wp.static(nmaxcondim > 4):
            Ji_1r_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_1)
            Ji_2r_tile = wp.tile_map(wp.dot, jacr_dif_tile, frame_2)
          ndim = 2 * (condim - 1)
          for dimid in range(ndim):
            efcid = first_efcid + dimid
            dimid2 = dimid / 2 + 1
            frii = friction_in[conid, dimid2 - 1]
            frii_sign = frii * (1.0 - 2.0 * float(dimid & 1))
            if dimid2 == 1:
              J_tile = wp.tile_map(wp.add, Ji_0p_tile, wp.tile_map(wp.mul, Ji_1p_tile, frii_sign))
            elif dimid2 == 2:
              J_tile = wp.tile_map(wp.add, Ji_0p_tile, wp.tile_map(wp.mul, Ji_2p_tile, frii_sign))
            else:
              J_tile = Ji_0p_tile
              if wp.static(nmaxcondim > 3):
                if dimid2 == 3:
                  J_tile = wp.tile_map(wp.add, Ji_0p_tile, wp.tile_map(wp.mul, Ji_0r_tile, frii_sign))
              if wp.static(nmaxcondim > 4):
                if dimid2 == 4:
                  J_tile = wp.tile_map(wp.add, Ji_0p_tile, wp.tile_map(wp.mul, Ji_1r_tile, frii_sign))
                elif dimid2 == 5:
                  J_tile = wp.tile_map(wp.add, Ji_0p_tile, wp.tile_map(wp.mul, Ji_2r_tile, frii_sign))
            wp.tile_store(efc_J_out[worldid, efcid], J_tile, bounds_check=True)
            Jqvel_sum = wp.tile_reduce(wp.add, wp.tile_map(wp.mul, J_tile, qvel_tile))
            wp.tile_store(efc_Jqvel_out[worldid], Jqvel_sum, offset=efcid)

  return kernel


@cache_kernel
def _efc_contact_update(cone_type: types.ConeType, flg_adhesion: bool, is_discrete: bool = False):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    opt_impratio_invsqrt: wp.array[float],
    body_invweight0: wp.array2d[wp.vec2],
    geom_bodyid: wp.array[int],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nl_in: wp.array[int],
    nefc_in: wp.array[int],
    nisland_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_Jqvel_in: wp.array2d[float],
    island_nefc_in: wp.array2d[int],
    island_iefcadr_in: wp.array2d[int],
    njmax_in: int,
    # In:
    dist_in: wp.array[float],
    condim_in: wp.array[int],
    includemargin_in: wp.array[float],
    geom_in: wp.array[wp.vec2i],
    friction_in: wp.array[vec5],
    solref_in: wp.array[wp.vec2],
    solreffriction_in: wp.array[wp.vec2],
    solimp_in: wp.array[vec5],
    adhesion_in: wp.array[float],
    efc_stride_in: int,
    island_rowadr_in: wp.array2d[int],
    # Data out:
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    impratio_invsqrt = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
    body_invweight0_id = worldid % body_invweight0.shape[0]

    # island order (island_rowadr_in): an island's contact rows end its rows; the world's counts
    # are still being added to beside this kernel
    efcid_start = int(0)
    efcid_end = int(0)
    nseg = int(1)
    if island_rowadr_in:
      nseg = nisland_in[worldid]
    else:
      efcid_start = ne_in[worldid] + nf_in[worldid] + nl_in[worldid] + tid
      efcid_end = wp.min(nefc_in[worldid], njmax_in)
    for seg in range(nseg):
      if island_rowadr_in:
        efcid_start = island_rowadr_in[worldid, seg * ROW_CLASSES + ROW_CONTACT] + tid
        efcid_end = wp.min(island_iefcadr_in[worldid, seg] + island_nefc_in[worldid, seg], njmax_in)
      for efcid in range(efcid_start, efcid_end, efc_stride_in):
        conid = efc_id_out[worldid, efcid]
        if conid < 0:
          continue
        dimid = efcid - contact_efc_address_in[conid, 0]
        condim = condim_in[conid]

        includemargin = includemargin_in[conid]
        pos = dist_in[conid] - includemargin

        geom = geom_in[conid]
        Jqvel = efc_Jqvel_in[worldid, efcid]

        body1 = geom_bodyid[geom[0]]
        body2 = geom_bodyid[geom[1]]

        invweight = body_invweight0[body_invweight0_id, body1][0] + body_invweight0[body_invweight0_id, body2][0]

        invweight_scale = 1.0
        solref = solref_in[conid]
        solimp = solimp_in[conid]
        ref = solref
        pos_aref = pos
        row_margin = includemargin

        if wp.static(IS_ELLIPTIC):
          if dimid > 0:
            solreffriction = solreffriction_in[conid]

            # non-normal directions use solreffriction (if non-zero)
            if solreffriction[0] or solreffriction[1]:
              ref = solreffriction

            invweight_scale = impratio_invsqrt * impratio_invsqrt
            if dimid > 1:
              friction = friction_in[conid]
              fri0 = friction[0]
              frii = friction[dimid - 1]
              fri = fri0 * fri0 / (frii * frii)
              invweight_scale *= fri

            # MuJoCo C stores zero position and margin in the friction rows of an elliptic cone
            pos_aref = 0.0
            row_margin = 0.0
        else:
          if condim > 1:
            friction = friction_in[conid]
            fri0 = friction[0]
            invweight = invweight + fri0 * fri0 * invweight
            invweight = invweight * 2.0 * fri0 * fri0 * impratio_invsqrt * impratio_invsqrt

        if condim == 1:
          efc_type = ConstraintType.CONTACT_FRICTIONLESS
        elif wp.static(IS_ELLIPTIC):
          efc_type = ConstraintType.CONTACT_ELLIPTIC
        else:
          efc_type = ConstraintType.CONTACT_PYRAMIDAL

        row_disableflags = opt_disableflags
        if wp.static(IS_ELLIPTIC and is_discrete):
          if dimid > 0:
            row_disableflags = opt_disableflags | DisableBit.REFSAFE

        _efc_row(
          row_disableflags,
          worldid,
          timestep,
          efcid,
          pos_aref,
          pos,
          invweight,
          solref,
          solimp,
          row_margin,
          Jqvel,
          0.0,
          efc_type,
          conid,
          is_discrete,
          0.0,
          efc_type_out,
          efc_id_out,
          efc_pos_out,
          efc_margin_out,
          efc_D_out,
          efc_vel_out,
          efc_aref_out,
          efc_frictionloss_out,
        )

        if wp.static(IS_ELLIPTIC):
          if dimid > 0:
            # Preserve elliptic friction ratios after _efc_row floors normal regularization.
            efc_D_out[worldid, efcid] /= invweight_scale

            b_fri = _contact_kbimp(opt_disableflags, timestep, ref, solimp, pos, is_discrete)[1]
            f_fri = 1.0 + timestep * b_fri if is_discrete else 1.0
            efc_aref_out[worldid, efcid] = -b_fri * Jqvel / f_fri

        if wp.static(flg_adhesion):
          adhesion = adhesion_in[conid]
          if adhesion != 0.0 and (dimid == 0 or not wp.static(IS_ELLIPTIC)):
            efc_D = efc_D_out[worldid, efcid]
            if efc_D > 0.0:
              if not wp.static(IS_ELLIPTIC) and condim > 1:
                adhesion = adhesion / float(2 * (condim - 1))
              efc_aref_out[worldid, efcid] += (1.0 / efc_D) * adhesion

  return kernel


@wp.func
def _flex_interp_invweight(
  # Model:
  body_invweight0: wp.array2d[wp.vec2],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_celladr: wp.array[int],
  flex_cagevertadr: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_cellempty: wp.array[bool],
  flex_vertnode: wp.array[wp.vec4i],
  flex_vertweight: wp.array[wp.vec4],
  flex_elem: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  flexid: int,
  elemid: int,
  vertid: int,
  con_pos: wp.vec3,
) -> wp.vec2:
  local_bodies = support.vec_interp_body(-1)
  local_weights = support.vec_interp_weight(0.0)
  local_nb = int(0)
  local_nb, local_bodies, local_weights = support.add_flex_interp_weights(
    flex_nodebodyid,
    flex_dim,
    flex_interp,
    flex_cellnum,
    flex_celladr,
    flex_cagevertadr,
    flex_nodeadr,
    flex_vertadr,
    flex_elemdataadr,
    flex_nodebodyid,
    flex_cellempty,
    flex_vertnode,
    flex_vertweight,
    flex_elem,
    flex_vert0,
    flexvert_xpos_in,
    flexid,
    elemid,
    vertid,
    con_pos,
    worldid,
    1.0,
    False,
    local_nb,
    local_bodies,
    local_weights,
  )

  # Square weights for flexes with negative shape weights (flex_interp >= 2 or < 0);
  # also return the squared sum for invweight <= 0 fallback (e.g. extrapolated flex_interp == 1).
  interp = flex_interp[flexid]
  body_invweight0_id = worldid % body_invweight0.shape[0]
  invweight = float(0.0)
  invweight_sq = float(0.0)
  for i in range(local_nb):
    b = local_bodies[i]
    w = local_weights[i]
    ww = w * w
    wk = w
    if interp >= 2 or interp < 0:
      wk = ww
    iw = body_invweight0[body_invweight0_id, b][0]
    invweight += iw * wk
    invweight_sq += iw * ww
  return wp.vec2(invweight, invweight_sq)


@cache_kernel
def _efc_contact_update_flex(
  cone_type: types.ConeType,
  flg_adhesion: bool = False,
  is_discrete: bool = False,
  has_flex_interp: bool = True,
):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    opt_impratio_invsqrt: wp.array[float],
    body_invweight0: wp.array2d[wp.vec2],
    jnt_bodyid: wp.array[int],
    geom_bodyid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_celladr: wp.array[int],
    flex_cagevertadr: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_cellempty: wp.array[bool],
    flex_vertnode: wp.array[wp.vec4i],
    flex_vertweight: wp.array[wp.vec4],
    flex_elem: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    contact_efc_address_in: wp.array2d[int],
    efc_Jqvel_in: wp.array2d[float],
    nacon_in: wp.array[int],
    # In:
    dist_in: wp.array[float],
    pos_in: wp.array[wp.vec3],
    condim_in: wp.array[int],
    includemargin_in: wp.array[float],
    worldid_in: wp.array[int],
    geom_in: wp.array[wp.vec2i],
    flex_in: wp.array[wp.vec2i],
    elem_in: wp.array[wp.vec2i],
    vert_in: wp.array[wp.vec2i],
    friction_in: wp.array[vec5],
    solref_in: wp.array[wp.vec2],
    solreffriction_in: wp.array[wp.vec2],
    solimp_in: wp.array[vec5],
    adhesion_in: wp.array[float],
    type_in: wp.array[int],
    # Data out:
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_pos_out: wp.array2d[float],
    efc_margin_out: wp.array2d[float],
    efc_D_out: wp.array2d[float],
    efc_vel_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
  ):
    conid = wp.tid()

    if conid >= nacon_in[0]:
      return

    if not (type_in[conid] & ContactType.CONSTRAINT):
      return

    efcid0 = contact_efc_address_in[conid, 0]
    if efcid0 < 0:
      return

    condim = condim_in[conid]
    worldid = worldid_in[conid]
    timestep = opt_timestep[worldid % opt_timestep.shape[0]]
    impratio_invsqrt = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]

    includemargin = includemargin_in[conid]
    pos = dist_in[conid] - includemargin

    geom = geom_in[conid]
    flex = flex_in[conid]
    elem = elem_in[conid]
    vert = vert_in[conid]
    con_pos = pos_in[conid]

    body_invweight0_id = worldid % body_invweight0.shape[0]
    invweight = float(0.0)
    invweight_sq = float(0.0)
    for side in range(2):
      if geom[side] >= 0:
        iw = body_invweight0[body_invweight0_id, geom_bodyid[geom[side]]][0]
        invweight += iw
        invweight_sq += iw
      elif flex[side] >= 0:
        f_side = flex[side]
        is_interp_side = False
        if wp.static(has_flex_interp):
          if flex_interp[f_side] != 0:
            is_interp_side = True
            iw_pair = _flex_interp_invweight(
              body_invweight0,
              flex_dim,
              flex_interp,
              flex_cellnum,
              flex_celladr,
              flex_cagevertadr,
              flex_nodeadr,
              flex_vertadr,
              flex_elemdataadr,
              flex_nodebodyid,
              flex_cellempty,
              flex_vertnode,
              flex_vertweight,
              flex_elem,
              flex_vert0,
              flexvert_xpos_in,
              worldid,
              f_side,
              elem[side],
              vert[side],
              con_pos,
            )
            invweight += iw_pair[0]
            invweight_sq += iw_pair[1]
        if not is_interp_side:
          body_ids, weights = support.contact_bodies_and_weights(
            jnt_bodyid,
            geom_bodyid,
            flex_dim,
            flex_interp,
            flex_cellnum,
            flex_celladr,
            flex_cagevertadr,
            flex_nodeadr,
            flex_vertadr,
            flex_elemadr,
            flex_elemnum,
            flex_elemdataadr,
            flex_nodebodyid,
            flex_vertbodyid,
            flex_cellempty,
            flex_vertnode,
            flex_vertweight,
            flex_elem,
            flex_vert0,
            flex_rod_has_twist,
            flex_rod_edgeadr,
            flex_rod_edgenum,
            flex_rodedge_jnt,
            flex_elem_rodedge,
            flex_vert_rodelem,
            flexvert_xpos_in,
            conid,
            side,
            geom,
            flex,
            elem,
            vert,
            con_pos,
            worldid,
          )
          iw0 = body_invweight0[body_invweight0_id, body_ids[0]][0]
          invweight += weights[0] * iw0
          invweight_sq += weights[0] * weights[0] * iw0
          if body_ids[1] >= 0:
            iw1 = body_invweight0[body_invweight0_id, body_ids[1]][0]
            invweight += weights[1] * iw1
            invweight_sq += weights[1] * weights[1] * iw1
          if body_ids[2] >= 0:
            iw2 = body_invweight0[body_invweight0_id, body_ids[2]][0]
            invweight += weights[2] * iw2
            invweight_sq += weights[2] * weights[2] * iw2
          if body_ids[3] >= 0:
            iw3 = body_invweight0[body_invweight0_id, body_ids[3]][0]
            invweight += weights[3] * iw3
            invweight_sq += weights[3] * weights[3] * iw3

    if invweight <= 0.0:
      invweight = invweight_sq

    solref = solref_in[conid]
    solimp = solimp_in[conid]

    friction = vec5(0.0)
    fri0 = float(0.0)
    b_fri = float(0.0)
    f_fri = float(1.0)
    impratio_inv = float(0.0)
    if wp.static(IS_ELLIPTIC):
      ndim = condim
      efc_type = ConstraintType.CONTACT_FRICTIONLESS if condim == 1 else ConstraintType.CONTACT_ELLIPTIC
      if condim > 1:
        solreffriction = solreffriction_in[conid]
        friction = friction_in[conid]
        fri0 = friction[0]
        ref_fri = solreffriction if (solreffriction[0] or solreffriction[1]) else solref
        b_fri = _contact_kbimp(opt_disableflags, timestep, ref_fri, solimp, pos, is_discrete)[1]
        f_fri = 1.0 + timestep * b_fri if wp.static(is_discrete) else 1.0
        impratio_inv = impratio_invsqrt * impratio_invsqrt
    else:
      if condim == 1:
        ndim = 1
        efc_type = ConstraintType.CONTACT_FRICTIONLESS
      else:
        ndim = 2 * (condim - 1)
        efc_type = ConstraintType.CONTACT_PYRAMIDAL
        fri0 = friction_in[conid][0]
        invweight = invweight + fri0 * fri0 * invweight
        invweight = invweight * 2.0 * fri0 * fri0 * impratio_invsqrt * impratio_invsqrt

    adhesion = float(0.0)
    if wp.static(flg_adhesion):
      adhesion = adhesion_in[conid]
      if wp.static(not IS_ELLIPTIC):
        if condim > 1:
          adhesion = adhesion / float(ndim)

    for dimid in range(ndim):
      efcid = efcid0 + dimid
      Jqvel = efc_Jqvel_in[worldid, efcid]
      pos_aref = pos
      row_margin = includemargin
      row_disableflags = opt_disableflags
      if wp.static(IS_ELLIPTIC):
        if dimid > 0:
          # MuJoCo C stores zero position and margin in the friction rows of an elliptic cone
          pos_aref = 0.0
          row_margin = 0.0
          if wp.static(is_discrete):
            row_disableflags = opt_disableflags | DisableBit.REFSAFE

      _efc_row(
        row_disableflags,
        worldid,
        timestep,
        efcid,
        pos_aref,
        pos,
        invweight,
        solref,
        solimp,
        row_margin,
        Jqvel,
        0.0,
        efc_type,
        conid,
        is_discrete,
        0.0,
        efc_type_out,
        efc_id_out,
        efc_pos_out,
        efc_margin_out,
        efc_D_out,
        efc_vel_out,
        efc_aref_out,
        efc_frictionloss_out,
      )

      if wp.static(IS_ELLIPTIC):
        if dimid > 0:
          invweight_scale = impratio_inv
          if dimid > 1:
            frii = friction[dimid - 1]
            invweight_scale *= (fri0 * fri0) / (frii * frii)
          # Preserve elliptic friction ratios after _efc_row floors normal regularization.
          efc_D_out[worldid, efcid] /= invweight_scale
          efc_aref_out[worldid, efcid] = -b_fri * Jqvel / f_fri
      if wp.static(flg_adhesion):
        if adhesion != 0.0:
          efc_D = efc_D_out[worldid, efcid]
          if efc_D > 0.0:
            if wp.static(IS_ELLIPTIC):
              if dimid == 0:
                efc_aref_out[worldid, efcid] += (1.0 / efc_D) * adhesion
            else:
              efc_aref_out[worldid, efcid] += (1.0 / efc_D) * adhesion

  return kernel


@cache_kernel
def _add_surface_vel(is_pyramidal: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    contact_friction_in: wp.array[vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    contact_worldid_in: wp.array[int],
    contact_type_in: wp.array[int],
    contact_surfacevel_in: wp.array[wp.vec3],
    naconmax_in: int,
    nacon_in: wp.array[int],
    # Data out:
    efc_Jqvel_out: wp.array2d[float],
  ):
    conid = wp.tid()

    if conid >= wp.min(nacon_in[0], naconmax_in):
      return

    if not (contact_type_in[conid] & ContactType.CONSTRAINT):
      return

    dim = contact_dim_in[conid]
    if dim <= 1:
      return

    if contact_efc_address_in[conid, 0] < 0:
      return

    sv = contact_surfacevel_in[conid]
    if sv[0] == 0.0 and sv[1] == 0.0 and sv[2] == 0.0:
      return

    worldid = contact_worldid_in[conid]
    ndim = wp.min(dim, 4)

    if not wp.static(is_pyramidal):
      for j in range(1, ndim):
        cs = sv[j - 1]
        if cs != 0.0:
          efcid = contact_efc_address_in[conid, j]
          if efcid >= 0:
            efc_Jqvel_out[worldid, efcid] += cs
    else:
      friction = contact_friction_in[conid]
      for k in range(1, ndim):
        cs = sv[k - 1]
        if cs != 0.0:
          mu_cs = friction[k - 1] * cs
          efcid_pos = contact_efc_address_in[conid, 2 * (k - 1)]
          if efcid_pos >= 0:
            efc_Jqvel_out[worldid, efcid_pos] += mu_cs
          efcid_neg = contact_efc_address_in[conid, 2 * (k - 1) + 1]
          if efcid_neg >= 0:
            efc_Jqvel_out[worldid, efcid_neg] -= mu_cs

  return kernel


def _make_rows(
  m: types.Model,
  d: types.Data,
  efc_nnz: wp.array,
  island_rowadr: Optional[wp.array] = None,
  island_cursor: Optional[wp.array] = None,
  tree_island: Optional[wp.array] = None,
  dof_densecol: Optional[wp.array] = None,
  contacts: Optional[bool] = None,
):
  """make_constraint's row kernels in one row mode (island.ROWS_*).

  Without island arrays, rows are in class order per world; ROWS_DISCOVER has no dense arrays.
  contacts: only the contact rows (True) or only the others (False); None: all.
  """
  newton = m.opt.solver == types.SolverType.NEWTON
  is_discrete = m.opt.integrator == types.IntegratorType.DISCRETE
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  # island order: the equality and friction rows' counts per island (MuJoCo's island_ne, island_nf)
  island_ne = d.island_ne if island_cursor is not None else None
  island_nf = d.island_nf if island_cursor is not None else None
  if not (m.opt.disableflags & types.DisableBit.CONSTRAINT):
    if contacts is not True and not (m.opt.disableflags & types.DisableBit.EQUALITY):
      wp.launch(
        _equality_connect(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.eq_connect_adr.size),
        inputs=[
          m.nv,
          m.nsite,
          m.opt.timestep,
          m.opt.disableflags,
          m.body_parentid,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.body_treeid,
          m.body_invweight0,
          m.jnt_type,
          m.jnt_dofadr,
          m.dof_bodyid,
          m.dof_jntid,
          m.dof_parentid,
          m.site_bodyid,
          m.eq_obj1id,
          m.eq_obj2id,
          m.eq_objtype,
          m.eq_solref,
          m.eq_solimp,
          m.eq_data,
          m.body_isdofancestor,
          m.eq_connect_adr,
          d.qvel,
          d.eq_active,
          d.xpos,
          d.xquat,
          d.site_xpos,
          d.subtree_com,
          d.cdof,
          d.body_awake,
          d.cvel,
          d.cdof_dot,
          d.subtree_linvel,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.ne,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
          island_ne,
        ],
      )
      wp.launch(
        _equality_weld(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.eq_wld_adr.size),
        inputs=[
          m.nv,
          m.nsite,
          m.opt.timestep,
          m.opt.disableflags,
          m.body_parentid,
          m.body_rootid,
          m.body_weldid,
          m.body_dofnum,
          m.body_dofadr,
          m.body_treeid,
          m.body_invweight0,
          m.jnt_type,
          m.jnt_dofadr,
          m.dof_bodyid,
          m.dof_jntid,
          m.dof_parentid,
          m.site_bodyid,
          m.eq_obj1id,
          m.eq_obj2id,
          m.eq_objtype,
          m.eq_solref,
          m.eq_solimp,
          m.eq_data,
          m.body_isdofancestor,
          m.eq_wld_adr,
          d.qvel,
          d.eq_active,
          d.xpos,
          d.xquat,
          d.site_xpos,
          d.site_xquat,
          d.subtree_com,
          d.cdof,
          d.body_awake,
          d.cvel,
          d.cdof_dot,
          d.subtree_linvel,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.ne,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
          island_ne,
        ],
      )
      wp.launch(
        _equality_joint(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.eq_jnt_adr.size),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.qpos0,
          m.jnt_qposadr,
          m.jnt_dofadr,
          m.jnt_bodyid,
          m.dof_treeid,
          m.dof_invweight0,
          m.eq_obj1id,
          m.eq_obj2id,
          m.eq_solref,
          m.eq_solimp,
          m.eq_data,
          m.eq_jnt_adr,
          d.qpos,
          d.qvel,
          d.eq_active,
          d.body_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.ne,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
          island_ne,
        ],
      )
      wp.launch(
        _equality_tendon(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.eq_ten_adr.size),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.dof_treeid,
          m.eq_obj1id,
          m.eq_obj2id,
          m.eq_solref,
          m.eq_solimp,
          m.eq_data,
          m.ten_J_rownnz,
          m.ten_J_rowadr,
          m.ten_J_colind,
          m.tendon_length0,
          m.tendon_invweight0,
          m.eq_ten_adr,
          d.qvel,
          d.eq_active,
          d.ten_J,
          d.ten_length,
          d.tree_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.ne,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
          island_ne,
        ],
      )

      if m.nflex > 0:
        flex_block = wp.empty((d.nworld, m.eq_flex_adr.size), dtype=wp.vec3i)
        wp.launch(
          _equality_flex_alloc(m.is_sparse, newton, enable_sleep),
          dim=(d.nworld, m.eq_flex_adr.size),
          inputs=[
            m.body_treeid,
            m.flex_interp,
            m.flex_nodeadr,
            m.flex_nodenum,
            m.flex_vertadr,
            m.flex_vertnum,
            m.flex_edgeadr,
            m.flex_edgenum,
            m.flex_nodebodyid,
            m.flex_vertbodyid,
            m.flexedge_J_rownnz,
            m.eq_obj1id,
            m.eq_flex_adr,
            m.flex_efcnum,
            m.flex_efcnnz,
            m.flexedge_efcadr,
            d.eq_active,
            d.body_awake,
            d.njmax,
            d.njmax_nnz,
          ],
          outputs=[d.ne, d.nefc, d.efc.jtdaj_nblock, flex_block, efc_nnz],
        )
        wp.launch(
          _equality_flex(m.is_sparse, newton, is_discrete),
          dim=(d.nworld, m.eq_flex_adr.size, m.nflexedge),
          inputs=[
            m.nv,
            m.opt.timestep,
            m.opt.disableflags,
            m.flex_edgeadr,
            m.flex_edgenum,
            m.flexedge_length0,
            m.flexedge_invweight0,
            m.flexedge_J_rownnz,
            m.flexedge_J_rowadr,
            m.flexedge_J_colind,
            m.eq_obj1id,
            m.eq_solref,
            m.eq_solimp,
            m.eq_flex_adr,
            m.flexedge_efcadr,
            m.flexedge_efcnnzadr,
            d.qvel,
            d.flexedge_J,
            d.flexedge_length,
            d.njmax,
            flex_block,
          ],
          outputs=[
            d.efc.type,
            d.efc.id,
            d.efc.jtdaj_adr,
            d.efc.jtdaj_nrow,
            d.efc.J_rownnz,
            d.efc.J_rowadr,
            d.efc.J_colind,
            d.efc.J,
            d.efc.pos,
            d.efc.margin,
            d.efc.D,
            d.efc.vel,
            d.efc.aref,
            d.efc.frictionloss,
          ],
        )

        if m.eq_flexstrain_adr.size:
          wp.launch(
            _equality_flexstrain(m.is_sparse, newton, is_discrete, enable_sleep),
            dim=(d.nworld, m.eq_flexstrain_adr.size),
            inputs=[
              m.nv,
              m.opt.timestep,
              m.opt.disableflags,
              m.body_parentid,
              m.body_rootid,
              m.body_dofnum,
              m.body_dofadr,
              m.body_treeid,
              m.body_invweight0,
              m.dof_bodyid,
              m.flex_interp,
              m.flex_cellnum,
              m.flex_nodeadr,
              m.flex_nodenum,
              m.flex_stiffnessadr,
              m.flex_nodebodyid,
              m.flex_node,
              m.flex_node0,
              m.flex_stiffness,
              m.flex_centered,
              m.eq_obj1id,
              m.eq_solref,
              m.eq_solimp,
              m.eq_data,
              m.body_isdofancestor,
              m.eq_flexstrain_adr,
              m.flexstrain_J_rownnz,
              m.flexstrain_J_rowadr,
              m.flexstrain_J_colind,
              d.qvel,
              d.eq_active,
              d.subtree_com,
              d.cdof,
              d.body_awake,
              d.njmax,
              d.njmax_nnz,
              d.flexnode_xpos,
            ],
            outputs=[
              d.ne,
              d.nefc,
              d.efc.type,
              d.efc.id,
              d.efc.jtdaj_adr,
              d.efc.jtdaj_nrow,
              d.efc.jtdaj_nblock,
              d.efc.J_rownnz,
              d.efc.J_rowadr,
              d.efc.J_colind,
              d.efc.J,
              d.efc.pos,
              d.efc.margin,
              d.efc.D,
              d.efc.vel,
              d.efc.aref,
              d.efc.frictionloss,
              efc_nnz,
            ],
          )

    if contacts is not True and not (m.opt.disableflags & types.DisableBit.FRICTIONLOSS):
      wp.launch(
        _friction_dof(m.is_sparse, is_discrete, enable_sleep, bool(m.flg_efficiency)),
        dim=(d.nworld, m.nv),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_actuatorid,
          m.dof_bodyid,
          m.dof_jntid,
          m.dof_treeid,
          m.dof_solref,
          m.dof_solimp,
          m.dof_frictionloss,
          m.dof_invweight0,
          m.actuator_trntype,
          m.actuator_trnid,
          m.actuator_efficiency,
          d.qvel,
          d.body_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.nf,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          d.dof_frictionadr,
          efc_nnz,
          island_cursor,
          island_nf,
        ],
      )

      wp.launch(
        _friction_tendon(m.is_sparse, newton, is_discrete, enable_sleep, bool(m.flg_efficiency)),
        dim=(d.nworld, m.ntendon),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.dof_treeid,
          m.tendon_actuatorid,
          m.ten_J_rownnz,
          m.ten_J_rowadr,
          m.ten_J_colind,
          m.tendon_solref_fri,
          m.tendon_solimp_fri,
          m.tendon_frictionloss,
          m.tendon_invweight0,
          m.actuator_trntype,
          m.actuator_trnid,
          m.actuator_efficiency,
          d.qvel,
          d.ten_J,
          d.tree_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.nf,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
          island_nf,
        ],
      )

      # capstan friction: one block of rows per frictional tendon
      if m.ncap:
        wp.launch(
          _friction_capstan(m.is_sparse, is_discrete, bool(m.opt.enableflags & types.EnableBit.SLEEP)),
          dim=(d.nworld, m.ncapblock),
          inputs=[
            m.opt.timestep,
            m.opt.disableflags,
            m.dof_invweight0,
            m.tendon_capadr,
            m.tendon_capnum,
            m.tendon_slipadr,
            m.tendon_treenum,
            m.tendon_treeid,
            m.ten_J_rownnz,
            m.ten_J_rowadr,
            m.ten_J_colind,
            m.tendon_solref_fri,
            m.tendon_solimp_fri,
            m.capblock_tendonid,
            d.qvel,
            d.ten_Jslip,
            d.cap_beta,
            d.cap_weight,
            d.tree_awake,
            d.njmax,
            d.njmax_nnz,
          ],
          outputs=[
            d.nf,
            d.nefc,
            d.efc.type,
            d.efc.id,
            d.efc.J_rownnz,
            d.efc.J_rowadr,
            d.efc.J_colind,
            d.efc.J,
            d.efc.pos,
            d.efc.margin,
            d.efc.D,
            d.efc.vel,
            d.efc.aref,
            d.efc.frictionloss,
            d.capblock_efcadr,
            d.capblock_num,
            d.capblock_beta,
            d.capblock_weight,
            efc_nnz,
          ],
        )

    # limit
    if contacts is not True and not (m.opt.disableflags & types.DisableBit.LIMIT):
      wp.launch(
        _limit_ball(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.jnt_limited_ball_adr.size),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_qposadr,
          m.jnt_dofadr,
          m.jnt_bodyid,
          m.jnt_solref,
          m.jnt_solimp,
          m.jnt_range,
          m.jnt_margin,
          m.dof_treeid,
          m.dof_invweight0,
          m.jnt_limited_ball_adr,
          d.qpos,
          d.qvel,
          d.body_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.nl,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
        ],
      )

      wp.launch(
        _limit_slide_hinge(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.jnt_limited_slide_hinge_adr.size),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.jnt_qposadr,
          m.jnt_dofadr,
          m.jnt_bodyid,
          m.jnt_solref,
          m.jnt_solimp,
          m.jnt_range,
          m.jnt_margin,
          m.dof_treeid,
          m.dof_invweight0,
          m.jnt_limited_slide_hinge_adr,
          d.qpos,
          d.qvel,
          d.body_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.nl,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
        ],
      )

      wp.launch(
        _limit_tendon(m.is_sparse, newton, is_discrete, enable_sleep),
        dim=(d.nworld, m.tendon_limited_adr.size),
        inputs=[
          m.nv,
          m.opt.timestep,
          m.opt.disableflags,
          m.dof_treeid,
          m.ten_J_rownnz,
          m.ten_J_rowadr,
          m.ten_J_colind,
          m.tendon_solref_lim,
          m.tendon_solimp_lim,
          m.tendon_range,
          m.tendon_margin,
          m.tendon_invweight0,
          m.tendon_limited_adr,
          d.qvel,
          d.ten_J,
          d.ten_length,
          d.tree_awake,
          tree_island,
          d.njmax,
          d.njmax_nnz,
          dof_densecol,
        ],
        outputs=[
          d.nl,
          d.nefc,
          d.efc.type,
          d.efc.id,
          d.efc.jtdaj_adr,
          d.efc.jtdaj_nrow,
          d.efc.jtdaj_nblock,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.pos,
          d.efc.margin,
          d.efc.D,
          d.efc.vel,
          d.efc.aref,
          d.efc.frictionloss,
          efc_nnz,
          island_cursor,
        ],
      )

    # contact
    if m.opt.enableflags & types.EnableBit.IPC:
      has_flex = m.has_flex_geom_contact_ipc or m.has_flex_selfcollide_ipc or m.has_flex_flex_contact_ipc
    else:
      has_flex = m.has_flex_geom_contact or m.has_flex_selfcollide_native or m.has_flex_flex_contact
    if contacts is not False and not (m.opt.disableflags & types.DisableBit.CONTACT) and (m.ngeom > 0 or has_flex):
      nmaxdim = int(m.nmaxpyramid) if m.opt.cone == types.ConeType.PYRAMIDAL else int(m.nmaxcondim)

      # Reinterpret to avoid unnecessary loads
      contact_frame_2d = wp.array(
        ptr=d.contact.frame.ptr,
        dtype=wp.vec3,
        shape=(d.naconmax, 3),
        device=d.contact.frame.device,
        copy=False,
      )
      contact_friction_2d = wp.array(
        ptr=d.contact.friction.ptr,
        dtype=float,
        shape=(d.naconmax, 5),
        device=d.contact.friction.device,
        copy=False,
      )

      flg_speculative = speculative_enabled(m)
      if has_flex:
        wp.launch(
          _efc_contact_init_flex(m.opt.cone, m.is_sparse, newton, m.flg_adhesion, flg_speculative, m.nflexnode > 0),
          dim=d.naconmax,
          inputs=[
            m.body_parentid,
            m.body_weldid,
            m.body_dofnum,
            m.body_dofadr,
            m.jnt_bodyid,
            m.dof_parentid,
            m.geom_bodyid,
            m.flex_dim,
            m.flex_interp,
            m.flex_cellnum,
            m.flex_celladr,
            m.flex_cagevertadr,
            m.flex_nodeadr,
            m.flex_vertadr,
            m.flex_elemadr,
            m.flex_elemnum,
            m.flex_elemdataadr,
            m.flex_nodebodyid,
            m.flex_vertbodyid,
            m.flex_cellempty,
            m.flex_vertnode,
            m.flex_vertweight,
            m.flex_elem,
            m.flex_vert0,
            m.flex_rod_has_twist,
            m.flex_rod_edgeadr,
            m.flex_rod_edgenum,
            m.flex_rodedge_jnt,
            m.flex_elem_rodedge,
            m.flex_vert_rodelem,
            d.flexvert_xpos,
            d.njmax,
            d.njmax_nnz,
            d.nacon,
            d.contact.dist,
            d.contact.dim,
            d.contact.includemargin,
            d.contact.adhesion,
            d.contact.worldid,
            d.contact.geom,
            d.contact.flex,
            d.contact.elem,
            d.contact.vert,
            d.contact.pos,
            d.contact.type,
          ],
          outputs=[
            d.nefc,
            d.contact.efc_address,
            d.efc.type,
            d.efc.id,
            d.efc.jtdaj_adr,
            d.efc.jtdaj_nrow,
            d.efc.jtdaj_nblock,
            d.efc.J_rownnz,
            d.efc.J_rowadr,
            d.efc.J,
            d.efc.D,
            d.efc.aref,
            efc_nnz,
          ],
        )
      else:
        wp.launch(
          _efc_contact_init(m.opt.cone, m.is_sparse, newton, m.flg_adhesion, flg_speculative),
          dim=d.naconmax,
          inputs=[
            m.body_weldid,
            m.body_dofnum,
            m.body_dofadr,
            m.body_treeid,
            m.dof_parentid,
            m.geom_bodyid,
            tree_island,
            d.njmax,
            d.njmax_nnz,
            d.nacon,
            d.contact.dist,
            d.contact.dim,
            d.contact.includemargin,
            d.contact.adhesion,
            d.contact.worldid,
            d.contact.geom,
            d.contact.type,
          ],
          outputs=[
            d.nefc,
            d.contact.efc_address,
            d.efc.type,
            d.efc.id,
            d.efc.jtdaj_adr,
            d.efc.jtdaj_nrow,
            d.efc.jtdaj_nblock,
            d.efc.J_rownnz,
            d.efc.J_rowadr,
            d.efc.D,
            d.efc.aref,
            d.efc.Jqvel,
            efc_nnz,
            island_cursor,
          ],
        )

      det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
      # Grid-stride contact pass sizing shared by sparse rigid and dense flex Jacobian kernels.
      ncontact_per_pass = min(d.naconmax, 1024 * d.nacon.device.sm_count) if d.nacon.device.is_cuda else d.naconmax
      ncontact_stride = max(ncontact_per_pass, 1)
      if m.is_sparse:
        if has_flex:
          wp.launch(
            _efc_contact_jac_sparse_flex(m.opt.cone, int(m.nmaxcondim), bool(m.has_1d_flex), m.nflexnode > 0),
            dim=d.naconmax,
            inputs=[
              m.body_parentid,
              m.body_rootid,
              m.body_weldid,
              m.body_dofnum,
              m.body_dofadr,
              m.jnt_dofadr,
              m.jnt_bodyid,
              m.dof_bodyid,
              m.dof_parentid,
              m.geom_type,
              m.geom_bodyid,
              m.flex_dim,
              m.flex_interp,
              m.flex_cellnum,
              m.flex_celladr,
              m.flex_cagevertadr,
              m.flex_nodeadr,
              m.flex_vertadr,
              m.flex_elemadr,
              m.flex_elemnum,
              m.flex_elemdataadr,
              m.flex_plasticadr,
              m.flex_nodebodyid,
              m.flex_vertbodyid,
              m.flex_cellempty,
              m.flex_vertnode,
              m.flex_vertweight,
              m.flex_elem,
              m.flex_vert0,
              m.body_isdofancestor,
              m.flex_rod_has_twist,
              m.flex_rod_edgeadr,
              m.flex_rod_edgenum,
              m.flex_rodedge_jnt,
              m.flex_elem_rodedge,
              m.flex_vert_rodelem,
              d.qvel,
              d.plastic,
              d.subtree_com,
              d.cdof,
              d.flexvert_xpos,
              d.contact.efc_address,
              d.efc.J_rownnz,
              d.efc.J_rowadr,
              d.nacon,
              d.contact.dist,
              d.contact.dim,
              d.contact.geom,
              d.contact.flex,
              d.contact.elem,
              d.contact.vert,
              d.contact.pos,
              contact_frame_2d,
              contact_friction_2d,
              d.contact.worldid,
            ],
            outputs=[
              d.efc.J_colind,
              d.efc.J,
              d.efc.Jqvel,
            ],
          )
        else:
          max_records = ((d.naconmax + ncontact_stride - 1) // ncontact_stride) * nmaxdim if det_atomics else 0
          wp.launch(
            _efc_contact_jac_sparse(m.opt.cone, nmaxdim, max_records, det_atomics),
            dim=ncontact_stride * _CONTACT_JAC_LANES,
            block_dim=m.block_dim.contact_jac_sparse,
            inputs=[
              m.body_rootid,
              m.body_weldid,
              m.body_dofnum,
              m.body_dofadr,
              m.dof_parentid,
              m.geom_bodyid,
              d.qvel,
              d.subtree_com,
              d.cdof,
              d.contact.efc_address,
              d.efc.J_rownnz,
              d.efc.J_rowadr,
              d.naconmax,
              d.nacon,
              d.contact.dim,
              d.contact.geom,
              d.contact.pos,
              contact_frame_2d,
              contact_friction_2d,
              d.contact.worldid,
              ncontact_stride,
            ],
            outputs=[
              d.efc.J_colind,
              d.efc.J,
              d.efc.Jqvel,
            ],
          )
          if island_cursor is not None:
            g = island.group_buffers(m, d)
            wp.launch_tiled(
              _efc_contact_jac_dense(island.dense_width(m), m.opt.cone, int(m.nmaxcondim), True),
              dim=(d.nworld, m.ntree),
              inputs=[
                m.body_rootid,
                m.geom_bodyid,
                m.body_isdofancestor,
                d.ne,
                d.nf,
                d.nl,
                d.nefc,
                d.qvel,
                d.subtree_com,
                d.cdof,
                d.contact.efc_address,
                d.efc.id,
                d.island_nefc,
                d.island_iefcadr,
                d.map_idof2dof,
                d.njmax,
                d.contact.dim,
                d.contact.geom,
                d.contact.pos,
                contact_frame_2d,
                contact_friction_2d,
                island_rowadr,
                g.group_dense,
                g.group_idofadr,
                g.group_nv,
                g.group_island0,
                g.group_nisland,
              ],
              outputs=[d.efc.J, d.efc.Jqvel],
              block_dim=m.block_dim.contact_jac_tiled,
            )
      else:
        if has_flex:
          wp.launch_tiled(
            _efc_contact_jac_dense_flex(m.nv_pad, m.opt.cone, int(m.nmaxcondim), bool(m.has_1d_flex)),
            dim=ncontact_per_pass,
            inputs=[
              m.body_rootid,
              m.jnt_dofadr,
              m.jnt_bodyid,
              m.geom_type,
              m.geom_bodyid,
              m.flex_dim,
              m.flex_interp,
              m.flex_cellnum,
              m.flex_celladr,
              m.flex_cagevertadr,
              m.flex_nodeadr,
              m.flex_vertadr,
              m.flex_elemadr,
              m.flex_elemnum,
              m.flex_elemdataadr,
              m.flex_plasticadr,
              m.flex_nodebodyid,
              m.flex_vertbodyid,
              m.flex_cellempty,
              m.flex_vertnode,
              m.flex_vertweight,
              m.flex_elem,
              m.flex_vert0,
              m.body_isdofancestor,
              m.flex_rod_has_twist,
              m.flex_rod_edgeadr,
              m.flex_rod_edgenum,
              m.flex_rodedge_jnt,
              m.flex_elem_rodedge,
              m.flex_vert_rodelem,
              d.qvel,
              d.plastic,
              d.subtree_com,
              d.cdof,
              d.flexvert_xpos,
              d.contact.efc_address,
              d.naconmax,
              d.nacon,
              d.contact.dist,
              d.contact.dim,
              d.contact.geom,
              d.contact.flex,
              d.contact.elem,
              d.contact.vert,
              d.contact.pos,
              contact_frame_2d,
              contact_friction_2d,
              d.contact.worldid,
              ncontact_stride,
            ],
            outputs=[
              d.efc.J,
              d.efc.Jqvel,
            ],
            block_dim=m.block_dim.contact_jac_tiled,
          )
        else:
          wp.launch_tiled(
            _efc_contact_jac_dense(m.nv_pad, m.opt.cone, int(m.nmaxcondim)),
            dim=(d.nworld, 1),
            inputs=[
              m.body_rootid,
              m.geom_bodyid,
              m.body_isdofancestor,
              d.ne,
              d.nf,
              d.nl,
              d.nefc,
              d.qvel,
              d.subtree_com,
              d.cdof,
              d.contact.efc_address,
              d.efc.id,
              None,
              None,
              None,
              d.njmax,
              d.contact.dim,
              d.contact.geom,
              d.contact.pos,
              contact_frame_2d,
              contact_friction_2d,
              None,
              None,
              None,
              None,
              None,
              None,
            ],
            outputs=[
              d.efc.J,
              d.efc.Jqvel,
            ],
            block_dim=m.block_dim.contact_jac_tiled,
          )

      if m.flg_surfacevel:
        wp.launch(
          _add_surface_vel(m.opt.cone == types.ConeType.PYRAMIDAL),
          dim=d.naconmax,
          inputs=[
            d.contact.friction,
            d.contact.dim,
            d.contact.efc_address,
            d.contact.worldid,
            d.contact.type,
            d.contact.surfacevel,
            d.naconmax,
            d.nacon,
          ],
          outputs=[
            d.efc.Jqvel,
          ],
        )

      if has_flex:
        wp.launch(
          _efc_contact_update_flex(m.opt.cone, m.flg_adhesion, is_discrete, m.nflexnode > 0),
          dim=d.naconmax,
          inputs=[
            m.opt.timestep,
            m.opt.disableflags,
            m.opt.impratio_invsqrt,
            m.body_invweight0,
            m.jnt_bodyid,
            m.geom_bodyid,
            m.flex_dim,
            m.flex_interp,
            m.flex_cellnum,
            m.flex_celladr,
            m.flex_cagevertadr,
            m.flex_nodeadr,
            m.flex_vertadr,
            m.flex_elemadr,
            m.flex_elemnum,
            m.flex_elemdataadr,
            m.flex_nodebodyid,
            m.flex_vertbodyid,
            m.flex_cellempty,
            m.flex_vertnode,
            m.flex_vertweight,
            m.flex_elem,
            m.flex_vert0,
            m.flex_rod_has_twist,
            m.flex_rod_edgeadr,
            m.flex_rod_edgenum,
            m.flex_rodedge_jnt,
            m.flex_elem_rodedge,
            m.flex_vert_rodelem,
            d.flexvert_xpos,
            d.contact.efc_address,
            d.efc.Jqvel,
            d.nacon,
            d.contact.dist,
            d.contact.pos,
            d.contact.dim,
            d.contact.includemargin,
            d.contact.worldid,
            d.contact.geom,
            d.contact.flex,
            d.contact.elem,
            d.contact.vert,
            d.contact.friction,
            d.contact.solref,
            d.contact.solreffriction,
            d.contact.solimp,
            d.contact.adhesion,
            d.contact.type,
          ],
          outputs=[
            d.efc.type,
            d.efc.id,
            d.efc.pos,
            d.efc.margin,
            d.efc.D,
            d.efc.vel,
            d.efc.aref,
            d.efc.frictionloss,
          ],
        )
      else:
        kernel = _efc_contact_update(m.opt.cone, m.flg_adhesion, is_discrete)
        efc_threads = efc_threads_per_world(d.nworld, d.njmax, d.qvel.device, kernel, num_waves=1)
        isl = island_cursor is not None
        wp.launch(
          kernel,
          dim=(d.nworld, efc_threads),
          inputs=[
            m.opt.timestep,
            m.opt.disableflags,
            m.opt.impratio_invsqrt,
            m.body_invweight0,
            m.geom_bodyid,
            d.ne,
            d.nf,
            d.nl,
            d.nefc,
            d.nisland if isl else None,
            d.contact.efc_address,
            d.efc.Jqvel,
            d.island_nefc if isl else None,
            d.island_iefcadr if isl else None,
            d.njmax,
            d.contact.dist,
            d.contact.dim,
            d.contact.includemargin,
            d.contact.geom,
            d.contact.friction,
            d.contact.solref,
            d.contact.solreffriction,
            d.contact.solimp,
            d.contact.adhesion,
            efc_threads,
            island_rowadr if isl else None,
          ],
          outputs=[
            d.efc.type,
            d.efc.id,
            d.efc.pos,
            d.efc.margin,
            d.efc.D,
            d.efc.vel,
            d.efc.aref,
            d.efc.frictionloss,
          ],
        )


# constraint sources per world: equalities (4 types), friction (2), limits (3)
_vec9i = wp.types.vector(length=9, dtype=int)


@cache_kernel
def _island_discover_contacts(cone_type: types.ConeType, flg_adhesion: bool, flg_speculative: bool):
  """The contacts' trees and rows for island discovery (_island_discover_sources: the others)."""
  NDIM = _contact_ndim(cone_type, flg_adhesion, flg_speculative)

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    geom_bodyid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    nacon_in: wp.array[int],
    # In:
    dist_in: wp.array[float],
    condim_in: wp.array[int],
    includemargin_in: wp.array[float],
    adhesion_in: wp.array[float],
    geom_in: wp.array[wp.vec2i],
    type_in: wp.array[int],
    worldid_in: wp.array[int],
    # Data out:
    tree_island_out: wp.array2d[int],
    # Out:
    island_parent_out: wp.array2d[int],
    tree_nrow_out: wp.array2d[int],
  ):
    conid = wp.tid()
    if conid >= nacon_in[0]:
      return
    ndim = wp.static(NDIM)(type_in, condim_in, dist_in, includemargin_in, adhesion_in, conid)
    if ndim > 0:
      geom = geom_in[conid]
      worldid = worldid_in[conid]
      tree0 = body_treeid[geom_bodyid[geom[0]]]
      tree1 = body_treeid[geom_bodyid[geom[1]]]
      # sleeping trees are in no island (as mj_island)
      if tree_awake_in:
        tree0 = rows_awake_tree(tree_awake_in, worldid, tree0)
        tree1 = rows_awake_tree(tree_awake_in, worldid, tree1)
      rows_discover(worldid, tree0, tree1, ndim, ROW_CONTACT, tree_island_out, island_parent_out, tree_nrow_out)

  return kernel


@cache_kernel
def _island_discover_sources(ntree: int, chunk: int, enable_sleep: bool, flg_efficiency: bool = False):
  """Islands from a world's active non-contact constraints, a block per world, without their rows.

  As mj_island reads the constraints: each active source's trees are merged and its rows counted
  on a tree, with the row kernels' activity tests. Single-tree sources (most friction and limit
  rows) count in shared memory, added once per tree: the trees of the first chunk (the trees past it
  add theirs at once).
  """
  K = min(ntree, chunk)
  NCOUNT = K * ROW_CLASSES

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    jnt_actuatorid: wp.array[int],
    jnt_range: wp.array2d[wp.vec2],
    jnt_margin: wp.array2d[float],
    dof_bodyid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_treeid: wp.array[int],
    dof_frictionloss: wp.array2d[float],
    site_bodyid: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_objtype: wp.array[int],
    tendon_actuatorid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_range: wp.array2d[wp.vec2],
    tendon_margin: wp.array2d[float],
    tendon_frictionloss: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_efficiency: wp.array2d[wp.vec2],
    jnt_limited_slide_hinge_adr: wp.array[int],
    jnt_limited_ball_adr: wp.array[int],
    eq_connect_adr: wp.array[int],
    eq_wld_adr: wp.array[int],
    eq_jnt_adr: wp.array[int],
    eq_ten_adr: wp.array[int],
    tendon_limited_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    eq_active_in: wp.array2d[bool],
    ten_length_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    body_awake_in: wp.array2d[int],
    # In:
    sources: _vec9i,
    # Data out:
    tree_island_out: wp.array2d[int],
    # Out:
    island_parent_out: wp.array2d[int],
    tree_nrow_out: wp.array2d[int],
  ):
    worldid, lane = wp.tid()
    lanes = wp.block_dim()
    count = wp.tile_zeros(shape=(NCOUNT,), dtype=int, storage="shared")
    nsource = int(0)
    for k in range(9):
      nsource += sources[k]
    # uniform trip counts: the shared scatter is collective
    for it in range((nsource + lanes - 1) // lanes):
      i = it * lanes + lane
      tree0 = int(-1)
      tree1 = int(-1)
      nrow = int(1)
      rowclass = int(ROW_OTHER)
      active = i < nsource
      kind = int(0)
      if active:
        while i >= sources[kind]:
          i -= sources[kind]
          kind += 1
      if active and kind <= 1:
        eqid = int(0)
        if kind == 0:
          eqid = eq_connect_adr[i]
        else:
          eqid = eq_wld_adr[i]
        active = eq_active_in[worldid, eqid]
        body0 = eq_obj1id[eqid]
        body1 = eq_obj2id[eqid]
        if eq_objtype[eqid] == ObjType.SITE:
          body0 = site_bodyid[body0]
          body1 = site_bodyid[body1]
        tree0 = body_treeid[body0]
        tree1 = body_treeid[body1]
        nrow = wp.where(kind == 0, 3, 6)
        # the row kernels' tests: MuJoCo makes no rows of constraints whose trees all sleep
        if wp.static(enable_sleep):
          active = active and _body_pair_awake(body_treeid, body_awake_in, worldid, body0, body1)
      elif active and kind == 2:
        eqid = eq_jnt_adr[i]
        active = eq_active_in[worldid, eqid]
        tree0 = dof_treeid[jnt_dofadr[eq_obj1id[eqid]]]
        if eq_obj2id[eqid] >= 0:
          tree1 = dof_treeid[jnt_dofadr[eq_obj2id[eqid]]]
        if wp.static(enable_sleep):
          s1 = body_awake_in[worldid, jnt_bodyid[eq_obj1id[eqid]]]
          s2 = body_awake_in[worldid, jnt_bodyid[eq_obj2id[eqid]]] if eq_obj2id[eqid] >= 0 else SleepState.STATIC
          active = active and (s1 == SleepState.AWAKE or s2 == SleepState.AWAKE)
      elif active and kind == 3:
        eqid = eq_ten_adr[i]
        active = eq_active_in[worldid, eqid]
        if wp.static(enable_sleep):
          ten1 = eq_obj1id[eqid]
          ten2 = eq_obj2id[eqid]
          awake = _tendon_awake(dof_treeid, ten_J_colind, tree_awake_in, worldid, ten_J_rowadr[ten1], ten_J_rownnz[ten1])
          if ten2 >= 0:
            awake = awake or _tendon_awake(
              dof_treeid, ten_J_colind, tree_awake_in, worldid, ten_J_rowadr[ten2], ten_J_rownnz[ten2]
            )
          active = active and awake
        if active:
          # as _equality_tendon: the second tendon's tree if the first spans no DOF
          tree0 = rows_tendon_tree(
            dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_awake_in, 0, worldid, eq_obj1id[eqid]
          )
          if tree0 < 0:
            tree0 = rows_tendon_tree(
              dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_awake_in, 0, worldid, eq_obj2id[eqid]
            )
          rows_discover_tendon(
            dof_treeid,
            ten_J_rownnz,
            ten_J_rowadr,
            ten_J_colind,
            tree_awake_in,
            worldid,
            tree0,
            eq_obj1id[eqid],
            tree_island_out,
            island_parent_out,
          )
          rows_discover_tendon(
            dof_treeid,
            ten_J_rownnz,
            ten_J_rowadr,
            ten_J_colind,
            tree_awake_in,
            worldid,
            tree0,
            eq_obj2id[eqid],
            tree_island_out,
            island_parent_out,
          )
      elif active and kind == 4:
        active = dof_frictionloss[worldid % dof_frictionloss.shape[0], i] > 0.0
        if wp.static(flg_efficiency):
          if not active:
            jntid = dof_jntid[i]
            active = support.actuator_has_efficiency(
              actuator_trntype,
              actuator_trnid,
              actuator_efficiency,
              worldid,
              int(ObjType.JOINT.value),
              jntid,
              jnt_actuatorid[jntid],
            )
        if wp.static(enable_sleep):
          active = active and body_awake_in[worldid, dof_bodyid[i]] != SleepState.ASLEEP
        tree0 = dof_treeid[i]
        rowclass = ROW_OTHER
      elif active and kind == 5:
        active = tendon_frictionloss[worldid % tendon_frictionloss.shape[0], i] > 0.0
        if wp.static(flg_efficiency):
          if not active:
            active = support.actuator_has_efficiency(
              actuator_trntype,
              actuator_trnid,
              actuator_efficiency,
              worldid,
              int(ObjType.TENDON.value),
              i,
              tendon_actuatorid[i],
            )
        if wp.static(enable_sleep):
          active = active and _tendon_awake(dof_treeid, ten_J_colind, tree_awake_in, worldid, ten_J_rowadr[i], ten_J_rownnz[i])
        if active:
          tree0 = rows_tendon_tree(dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_awake_in, 0, worldid, i)
          rows_discover_tendon(
            dof_treeid,
            ten_J_rownnz,
            ten_J_rowadr,
            ten_J_colind,
            tree_awake_in,
            worldid,
            tree0,
            i,
            tree_island_out,
            island_parent_out,
          )
        rowclass = ROW_OTHER
      elif active and kind == 6:
        jntid = jnt_limited_slide_hinge_adr[i]
        if wp.static(enable_sleep):
          active = body_awake_in[worldid, jnt_bodyid[jntid]] != SleepState.ASLEEP
        qpos = qpos_in[worldid, jnt_qposadr[jntid]]
        jntrange = jnt_range[worldid % jnt_range.shape[0], jntid]
        nrow = _limit_rows(qpos - jntrange[0], jntrange[1] - qpos, jnt_margin[worldid % jnt_margin.shape[0], jntid])
        active = active and nrow > 0
        tree0 = dof_treeid[jnt_dofadr[jntid]]
        rowclass = ROW_OTHER
      elif active and kind == 7:
        jntid = jnt_limited_ball_adr[i]
        if wp.static(enable_sleep):
          active = body_awake_in[worldid, jnt_bodyid[jntid]] != SleepState.ASLEEP
        qposadr = jnt_qposadr[jntid]
        quat = wp.quat(
          qpos_in[worldid, qposadr], qpos_in[worldid, qposadr + 1], qpos_in[worldid, qposadr + 2], qpos_in[worldid, qposadr + 3]
        )
        _, pos = _limit_ball_dist(
          quat, jnt_range[worldid % jnt_range.shape[0], jntid], jnt_margin[worldid % jnt_margin.shape[0], jntid]
        )
        active = active and pos < 0.0
        tree0 = dof_treeid[jnt_dofadr[jntid]]
        rowclass = ROW_OTHER
      elif active:
        tenid = tendon_limited_adr[i]
        length = ten_length_in[worldid, tenid]
        tenrange = tendon_range[worldid % tendon_range.shape[0], tenid]
        nrow = _limit_rows(length - tenrange[0], tenrange[1] - length, tendon_margin[worldid % tendon_margin.shape[0], tenid])
        active = nrow > 0
        if wp.static(enable_sleep):
          active = active and _tendon_awake(
            dof_treeid, ten_J_colind, tree_awake_in, worldid, ten_J_rowadr[tenid], ten_J_rownnz[tenid]
          )
        if active:
          tree0 = rows_tendon_tree(dof_treeid, ten_J_rownnz, ten_J_rowadr, ten_J_colind, tree_awake_in, 0, worldid, tenid)
          rows_discover_tendon(
            dof_treeid,
            ten_J_rownnz,
            ten_J_rowadr,
            ten_J_colind,
            tree_awake_in,
            worldid,
            tree0,
            tenid,
            tree_island_out,
            island_parent_out,
          )
        rowclass = ROW_OTHER
      # sleeping trees are in no island (as mj_island): a constraint counts on an awake tree
      if wp.static(enable_sleep):
        tree0 = rows_awake_tree(tree_awake_in, worldid, tree0)
        tree1 = rows_awake_tree(tree_awake_in, worldid, tree1)
      if tree0 < 0:
        tree0 = tree1
        tree1 = -1
      active = active and tree0 >= 0
      # a second tree is merged in global memory; rows count on the first tree in shared memory
      if active and tree1 >= 0:
        dsu_union(island_parent_out, worldid, tree0, tree1, tree_island_out)
      shared = active and tree0 < K
      if active and not shared:
        wp.atomic_add(tree_nrow_out, worldid, tree0 * ROW_CLASSES + rowclass, nrow)  # kernel_analyzer: ignore[atomic]
        dsu_union(island_parent_out, worldid, tree0, -1, tree_island_out)
      wp.tile_scatter_add(count, wp.where(shared, tree0 * ROW_CLASSES + rowclass, 0), nrow, shared)
    tile_sync()
    # each tree with rows: its counts, and activated (as rows_discover)
    for tree in range(lane, K, lanes):
      rows = int(0)
      for c in range(ROW_CLASSES):
        n = count[tree * ROW_CLASSES + c]
        if n > 0:
          wp.atomic_add(tree_nrow_out, worldid, tree * ROW_CLASSES + c, n)  # kernel_analyzer: ignore[atomic]
          rows += n
      if rows > 0:
        dsu_union(island_parent_out, worldid, tree, -1, tree_island_out)

  return kernel


def _launch_island_discover(m: types.Model, d: types.Data, island_parent: wp.array, tree_nrow: wp.array):
  """Discover the islands of make_constraint's rows before they are written.

  The contacts (_island_discover_contacts) beside the other sources (_island_discover_sources), on
  a second stream while capturing.
  """
  flags = m.opt.disableflags
  on = not (flags & DisableBit.CONSTRAINT)
  eq = on and not (flags & DisableBit.EQUALITY)
  fric = on and not (flags & DisableBit.FRICTIONLOSS)
  lim = on and not (flags & DisableBit.LIMIT)
  sources = _vec9i(
    m.eq_connect_adr.size if eq else 0,
    m.eq_wld_adr.size if eq else 0,
    m.eq_jnt_adr.size if eq else 0,
    m.eq_ten_adr.size if eq else 0,
    m.nv if fric else 0,
    m.ntendon if fric else 0,
    m.jnt_limited_slide_hinge_adr.size if lim else 0,
    m.jnt_limited_ball_adr.size if lim else 0,
    m.tendon_limited_adr.size if lim else 0,
  )
  outputs = [d.tree_island, island_parent, tree_nrow]
  contacts = on and not (flags & DisableBit.CONTACT)
  contact_stream = side_stream(d.qacc.device) if contacts else None
  if contacts:
    with wp.ScopedStream(contact_stream):
      wp.launch(
        _island_discover_contacts(m.opt.cone, m.flg_adhesion, speculative_enabled(m)),
        dim=d.naconmax,
        inputs=[
          m.body_treeid,
          m.geom_bodyid,
          d.tree_awake if m.opt.enableflags & types.EnableBit.SLEEP else None,
          d.nacon,
          d.contact.dist,
          d.contact.dim,
          d.contact.includemargin,
          d.contact.adhesion,
          d.contact.geom,
          d.contact.type,
          d.contact.worldid,
        ],
        outputs=outputs,
      )
  if sum(int(x) for x in sources):
    wp.launch_tiled(
      _island_discover_sources(m.ntree, island.SCAN_CHUNK, bool(m.opt.enableflags & EnableBit.SLEEP), bool(m.flg_efficiency)),
      dim=d.nworld,
      inputs=[
        m.body_treeid,
        m.jnt_qposadr,
        m.jnt_dofadr,
        m.jnt_bodyid,
        m.jnt_actuatorid,
        m.jnt_range,
        m.jnt_margin,
        m.dof_bodyid,
        m.dof_jntid,
        m.dof_treeid,
        m.dof_frictionloss,
        m.site_bodyid,
        m.eq_obj1id,
        m.eq_obj2id,
        m.eq_objtype,
        m.tendon_actuatorid,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.tendon_range,
        m.tendon_margin,
        m.tendon_frictionloss,
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_efficiency,
        m.jnt_limited_slide_hinge_adr,
        m.jnt_limited_ball_adr,
        m.eq_connect_adr,
        m.eq_wld_adr,
        m.eq_jnt_adr,
        m.eq_ten_adr,
        m.tendon_limited_adr,
        d.qpos,
        d.eq_active,
        d.ten_length,
        d.tree_awake if m.opt.enableflags & types.EnableBit.SLEEP else None,
        d.body_awake,
        sources,
      ],
      outputs=outputs,
      block_dim=64,
    )
  if contact_stream is not None:
    wp.wait_stream(contact_stream)


def make_constraint(m: types.Model, d: types.Data):
  """Creates constraint jacobians and other supporting data."""
  make_constraint_rows(m, d, True)


@functools.partial(event_scope, name="make_constraint")
def make_constraint_rows(m: types.Model, d: types.Data, island_rows: bool):
  """make_constraint; island_rows: the rows may be in island order, for the island solver.

  Inverse dynamics evaluates the rows with the world solver's kernels and takes them in world
  order.
  """
  efc_nnz = wp.empty((d.nworld,), dtype=int)

  wp.launch(
    _zero_constraint_counts,
    dim=d.nworld,
    inputs=[d.ne, d.nf, d.nl, d.nefc, d.efc.jtdaj_nblock, efc_nnz],
  )

  island_order = island_rows and d.njmax > 0 and island.island_rows(m)
  d.island_order = island_order
  if island_order:
    # islands from the active constraints' trees, then rows written in island order
    g = island.group_buffers(m, d)
    island_parent, tree_nrow, island_rowadr, island_cursor = g.island_parent, g.tree_nrow, g.island_rowadr, g.island_cursor
    wp.launch(island.island_reset, dim=(d.nworld, m.ntree), outputs=[d.nisland, d.tree_island, island_parent, tree_nrow])
    rows = (island_rowadr, island_cursor, d.tree_island)
    _launch_island_discover(m, d, island_parent, tree_nrow)
    groups = island.island_layout(m, d, island_parent, tree_nrow, island_rowadr, island_cursor, efc_nnz)
    # dense rows go to their groups' blocks of efc.J (see island._island_world)
    dense = (groups.dof_densecol,)
    # an island's rows of each class take places from its cursor: any launch order; contact rows
    # beside the others (a second stream while capturing)
    discover_stream = None if m.opt.disableflags & types.DisableBit.CONTACT else side_stream(d.qacc.device)
    with wp.ScopedStream(discover_stream):
      _make_rows(m, d, efc_nnz, *rows, *dense, contacts=True)
    _make_rows(m, d, efc_nnz, *rows, *dense, contacts=False)
    if discover_stream is not None:
      wp.wait_stream(discover_stream)
  else:
    _make_rows(m, d, efc_nnz)

  if m.is_sparse:
    wp.launch(
      _efc_nnz_overflow(int(m.opt.warn_overflow)),
      dim=d.nworld,
      inputs=[d.njmax_nnz, efc_nnz],
      outputs=[d.overflow],
    )

  # capstan blocks without rows
  if m.ncap and (m.opt.disableflags & (types.DisableBit.CONSTRAINT | types.DisableBit.FRICTIONLOSS)):
    d.capblock_efcadr.fill_(-1)
    d.capblock_num.zero_()

  if m.opt.deterministic & types.DeterminismType.CONSTRAINT:
    sort.constraints(m, d, efc_nnz)


@event_scope
def capstan_tref_refresh(m: types.Model, d: types.Data):
  """Sets the capstan reference tension from start-of-step smooth tendon forces.

  Writes ten_tref of every frictional tendon and zeros it for the other tendons, after the
  actuation and before the constraint solver, as mj_capstanRefreshTref.
  """
  if not m.ncap:
    return

  d.ten_tref.zero_()
  wp.launch(
    _capstan_tref(bool(m.opt.enableflags & types.EnableBit.SLEEP), bool(m.opt.disableactuator)),
    dim=(d.nworld, m.ncapblock),
    inputs=[
      m.nactuator,
      m.opt.disableactuator,
      m.tendon_type,
      m.tendon_actuatorid,
      m.tendon_plasticadr,
      m.tendon_treenum,
      m.tendon_treeid,
      m.tendon_stiffness,
      m.tendon_stiffnesspoly,
      m.tendon_damping,
      m.tendon_dampingpoly,
      m.tendon_lengthspring,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_damping,
      m.actuator_dampingpoly,
      m.actuator_group,
      m.actuator_gear,
      m.capblock_tendonid,
      d.plastic,
      d.ten_length,
      d.tree_awake,
      d.ten_velocity,
      d.actuator_force,
      bool(m.opt.disableflags & types.DisableBit.ACTUATION),
      bool(m.opt.disableflags & types.DisableBit.SPRING),
      bool(m.opt.disableflags & types.DisableBit.DAMPER),
    ],
    outputs=[d.ten_tref],
  )


@dataclasses.dataclass
class EfficiencyState:
  """Saved buffers and shifts for translated-box actuator efficiency."""

  shift: wp.array2d[float]
  qfrc_shift: wp.array2d[float]
  save_aref: Optional[wp.array2d[float]] = None
  save_qfrc_smooth: Optional[wp.array2d[float]] = None
  save_qacc_smooth: Optional[wp.array2d[float]] = None


@cache_kernel
def _efficiency_refresh_kernel(
  enable_sleep: bool,
  disable_actuator: bool,
  dsbl_actuation: bool,
  compute_shift: bool,
  shift_aref: bool,
  shift_force: bool,
  max_records: int = 0,
  deterministic: bool = False,
):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    nactuator: int,
    opt_disableactuator: int,
    jnt_actuatorid: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_frictionloss: wp.array2d[float],
    tendon_actuatorid: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_frictionloss: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_efficiency: wp.array2d[wp.vec2],
    actuator_group: wp.array[int],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    nefc_in: wp.array[int],
    ten_J_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    body_awake_in: wp.array2d[int],
    actuator_force_in: wp.array2d[float],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_aref_in: wp.array2d[float],
    efc_force_in: wp.array2d[float],
    njmax_in: int,
    # Data out:
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    # Out:
    shift_out: wp.array2d[float],
    qfrc_shift_out: wp.array2d[float],
  ):
    worldid, efcid = wp.tid()
    if efcid >= wp.min(nefc_in[worldid], njmax_in):
      return

    tp = efc_type_in[worldid, efcid]
    is_dof = tp == int(ConstraintType.FRICTION_DOF.value)
    is_ten = tp == int(ConstraintType.FRICTION_TENDON.value)
    if not is_dof and not is_ten:
      return

    rowid = efc_id_in[worldid, efcid]
    if is_dof:
      base = dof_frictionloss[worldid % dof_frictionloss.shape[0], rowid]
      objid = dof_jntid[rowid]
      actuatorid = jnt_actuatorid[objid]
    else:
      base = tendon_frictionloss[worldid % tendon_frictionloss.shape[0], rowid]
      objid = rowid
      actuatorid = tendon_actuatorid[objid]

    acc = wp.vec2(0.0, 0.0)
    if wp.static(not dsbl_actuation):
      asleep = bool(False)
      if wp.static(enable_sleep):
        if is_dof:
          asleep = body_awake_in[worldid, dof_bodyid[rowid]] == int(SleepState.ASLEEP.value)
        else:
          treenum = tendon_treenum[rowid]
          if treenum == 1:
            asleep = tree_awake_in[worldid, tendon_treeid[rowid][0]] == 0
          elif treenum == 2:
            tid = tendon_treeid[rowid]
            asleep = tree_awake_in[worldid, tid[0]] == 0 and tree_awake_in[worldid, tid[1]] == 0
      if not asleep and actuatorid != -1:
        if actuatorid >= 0:
          acc = _add_actuator_efficiency(
            opt_disableactuator,
            actuator_efficiency,
            actuator_group,
            actuator_gear,
            actuator_force_in,
            worldid,
            actuatorid,
            wp.static(disable_actuator),
          )
        else:
          for k in range(nactuator):
            if actuator_trnid[k][0] != objid:
              continue
            trn = actuator_trntype[k]
            if is_dof:
              if trn != int(TrnType.JOINT.value) and trn != int(TrnType.JOINTINPARENT.value):
                continue
            elif trn != int(TrnType.TENDON.value):
              continue
            acc += _add_actuator_efficiency(
              opt_disableactuator,
              actuator_efficiency,
              actuator_group,
              actuator_gear,
              actuator_force_in,
              worldid,
              k,
              wp.static(disable_actuator),
            )

    efc_frictionloss_out[worldid, efcid] = base + acc[0]

    if wp.static(compute_shift):
      s = acc[1]
      if s != 0.0:
        shift_out[worldid, efcid] = s
        if wp.static(shift_aref):
          D = efc_D_in[worldid, efcid]
          if D > 0.0:
            efc_aref_out[worldid, efcid] = efc_aref_in[worldid, efcid] + math.safe_div(s, D)
        if wp.static(shift_force):
          efc_force_out[worldid, efcid] = efc_force_in[worldid, efcid] + s
        if is_dof:
          wp.atomic_add(qfrc_shift_out, worldid, rowid, s)
        else:
          rowadr = ten_J_rowadr[rowid]
          end = rowadr + ten_J_rownnz[rowid]
          for j in range(rowadr, end):
            wp.atomic_add(qfrc_shift_out, worldid, ten_J_colind[j], s * ten_J_in[worldid, j])

  return kernel


@wp.kernel
def _efficiency_sub_dof(
  # In:
  vec: wp.array2d[float],
  delta: wp.array2d[float],
  # Out:
  vec_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  dval = delta[worldid, dofid]
  if dval != 0.0:
    vec_out[worldid, dofid] = vec[worldid, dofid] - dval


@wp.kernel
def _efficiency_sub_efc(
  # Data in:
  nefc_in: wp.array[int],
  efc_force_in: wp.array2d[float],
  njmax_in: int,
  # In:
  shift: wp.array2d[float],
  # Data out:
  efc_force_out: wp.array2d[float],
):
  worldid, efcid = wp.tid()
  if efcid >= wp.min(nefc_in[worldid], njmax_in):
    return
  s = shift[worldid, efcid]
  if s != 0.0:
    efc_force_out[worldid, efcid] = efc_force_in[worldid, efcid] - s


def _launch_efficiency_refresh(
  m: types.Model,
  d: types.Data,
  shift: Optional[wp.array2d[float]],
  qfrc_shift: Optional[wp.array2d[float]],
  shift_aref: bool,
  shift_force: bool,
):
  compute_shift = shift is not None
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  max_records = max(1, m.max_ten_J_rownnz) if det_atomics else 0
  wp.launch(
    _efficiency_refresh_kernel(
      bool(m.opt.enableflags & EnableBit.SLEEP),
      bool(m.opt.disableactuator),
      bool(m.opt.disableflags & DisableBit.ACTUATION),
      compute_shift,
      shift_aref,
      shift_force,
      max_records,
      det_atomics,
    ),
    dim=(d.nworld, d.njmax),
    inputs=[
      m.nactuator,
      m.opt.disableactuator,
      m.jnt_actuatorid,
      m.dof_bodyid,
      m.dof_jntid,
      m.dof_frictionloss,
      m.tendon_actuatorid,
      m.tendon_treenum,
      m.tendon_treeid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.tendon_frictionloss,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_efficiency,
      m.actuator_group,
      m.actuator_gear,
      d.nefc,
      d.ten_J,
      d.tree_awake,
      d.body_awake,
      d.actuator_force,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.aref,
      d.efc.force,
      d.njmax,
    ],
    outputs=[
      d.efc.aref if shift_aref else None,
      d.efc.frictionloss,
      d.efc.force if shift_force else None,
      shift,
      qfrc_shift,
    ],
  )


@event_scope
def efficiency_refresh(m: types.Model, d: types.Data):
  """Overwrites scalar friction-row efc.frictionloss with base + load-dependent loss."""
  if not m.flg_efficiency or d.njmax == 0 or (m.opt.disableflags & DisableBit.FRICTIONLOSS):
    return
  _launch_efficiency_refresh(m, d, None, None, False, False)


@event_scope
def efficiency_shift(
  m: types.Model,
  d: types.Data,
  *,
  shift_qfrc: bool = True,
  shift_aref: bool = True,
  shift_force: bool = False,
) -> Optional[EfficiencyState]:
  """Refreshes actuator-efficiency friction bounds and applies the translated-box shift."""
  if not m.flg_efficiency or d.njmax == 0 or (m.opt.disableflags & DisableBit.FRICTIONLOSS):
    return None
  if m.opt.disableflags & (DisableBit.ACTUATION | DisableBit.CONSTRAINT):
    if not (m.opt.disableflags & DisableBit.CONSTRAINT):
      _launch_efficiency_refresh(m, d, None, None, False, False)
    return None

  shift = wp.zeros((d.nworld, d.njmax), dtype=float, device=d.qacc.device)
  qfrc_shift = wp.zeros((d.nworld, m.nv), dtype=float, device=d.qacc.device)
  save_aref = wp.clone(d.efc.aref) if shift_aref else None
  _launch_efficiency_refresh(m, d, shift, qfrc_shift, shift_aref, shift_force)

  save_qfrc_smooth = None
  if shift_qfrc:
    save_qfrc_smooth = wp.clone(d.qfrc_smooth)
    wp.launch(
      _efficiency_sub_dof,
      dim=(d.nworld, m.nv),
      inputs=[d.qfrc_smooth, qfrc_shift],
      outputs=[d.qfrc_smooth],
    )
  return EfficiencyState(
    shift=shift,
    qfrc_shift=qfrc_shift,
    save_aref=save_aref,
    save_qfrc_smooth=save_qfrc_smooth,
  )


@event_scope
def efficiency_restore(
  m: types.Model,
  d: types.Data,
  state: EfficiencyState,
  *,
  restore_aref: bool = True,
  restore_qacc_smooth: bool = True,
):
  """Restores unshifted smooth/reference fields and maps friction forces back to physical space."""
  if state.save_qfrc_smooth is not None:
    wp.copy(d.qfrc_smooth, state.save_qfrc_smooth)
  if restore_aref and state.save_aref is not None:
    wp.copy(d.efc.aref, state.save_aref)
  if restore_qacc_smooth and state.save_qacc_smooth is not None:
    wp.copy(d.qacc_smooth, state.save_qacc_smooth)
  wp.launch(
    _efficiency_sub_efc,
    dim=(d.nworld, d.njmax),
    inputs=[d.nefc, d.efc.force, d.njmax, state.shift],
    outputs=[d.efc.force],
  )
  wp.launch(
    _efficiency_sub_dof,
    dim=(d.nworld, m.nv),
    inputs=[d.qfrc_constraint, state.qfrc_shift],
    outputs=[d.qfrc_constraint],
  )


@cache_kernel
def _regularize_constraint(is_sparse: bool, flg_adhesion: bool, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    qH_in: wp.array2d[float],
    # In:
    type_in: wp.array2d[int],
    id_in: wp.array2d[int],
    J_rownnz_in: wp.array2d[int],
    J_rowadr_in: wp.array2d[int],
    J_colind_in: wp.array3d[int],
    J_in: wp.array3d[float],
    condim_in: wp.array[int],
    efc_address_in: wp.array2d[int],
    adhesion_in: wp.array[float],
    # Out:
    D_out: wp.array2d[float],
    aref_out: wp.array2d[float],
  ):
    worldid, r = wp.tid()
    if r >= nefc_in[worldid]:
      return

    etype = type_in[worldid, r]
    conid = -1
    r_jac = r
    if (
      etype == types.ConstraintType.CONTACT_FRICTIONLESS
      or etype == types.ConstraintType.CONTACT_PYRAMIDAL
      or etype == types.ConstraintType.CONTACT_ELLIPTIC
    ):
      conid = id_in[worldid, r]
      r_jac = efc_address_in[conid, 0]

    num = float(0.0)
    den = float(0.0)
    rownnz = J_rownnz_in[worldid, r_jac] if wp.static(is_sparse) else nv
    rowadr = J_rowadr_in[worldid, r_jac] if wp.static(is_sparse) else 0
    for a in range(rownnz):
      J = J_in[worldid, 0, rowadr + a] if wp.static(is_sparse) else J_in[worldid, r_jac, a]
      if J == 0.0:
        continue
      c = J_colind_in[worldid, 0, rowadr + a] if wp.static(is_sparse) else a
      if wp.static(enable_sleep):
        if tree_awake_in[worldid, dof_treeid[c]] == 0:
          continue
      diag_adr = M_rowadr[c] + M_rownnz[c] - 1
      Mdiag = M_in[worldid, diag_adr]
      qHdiag = qH_in[worldid, diag_adr]
      J2 = J * J
      num += math.safe_div(J2, qHdiag)
      den += math.safe_div(J2, Mdiag)

    if den > types.MJ_MINVAL:
      scale = num / den
      D_old = D_out[worldid, r]
      D_new = wp.min(math.safe_div(D_old, scale), 1.0 / types.MJ_MINVAL)
      D_out[worldid, r] = D_new

      if wp.static(flg_adhesion) and conid >= 0 and D_old > types.MJ_MINVAL and D_new > types.MJ_MINVAL:
        adhesion = adhesion_in[conid]
        if adhesion != 0.0:
          if etype == types.ConstraintType.CONTACT_FRICTIONLESS or (
            etype == types.ConstraintType.CONTACT_ELLIPTIC and r == r_jac
          ):
            aref_out[worldid, r] += (1.0 / D_new - 1.0 / D_old) * adhesion
          elif etype == types.ConstraintType.CONTACT_PYRAMIDAL:
            condim = condim_in[conid]
            if condim > 1:
              aref_out[worldid, r] += (1.0 / D_new - 1.0 / D_old) * (adhesion / float(2 * (condim - 1)))

  return kernel


@event_scope
def regularize_constraint(m: types.Model, d: types.Data):
  """Regularizes constraints against effective metric (discrete integrator)."""
  wp.launch(
    _regularize_constraint(m.is_sparse, m.flg_adhesion, bool(m.opt.enableflags & types.EnableBit.SLEEP)),
    dim=(d.nworld, d.njmax),
    inputs=[
      m.nv,
      m.dof_treeid,
      m.M_rownnz,
      m.M_rowadr,
      d.nefc,
      d.M,
      d.tree_awake,
      d.qH,
      d.efc.type,
      d.efc.id,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.contact.dim,
      d.contact.efc_address,
      d.contact.adhesion,
    ],
    outputs=[d.efc.D, d.efc.aref],
  )
