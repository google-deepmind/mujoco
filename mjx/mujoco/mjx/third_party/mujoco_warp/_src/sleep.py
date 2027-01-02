# Copyright 2026 The Newton Developers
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

from typing import Optional

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import CamLightType
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EqType
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import SensorType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepPolicy
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepState
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import WrapType
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

# tree_asleep value for fully awake tree
K_AWAKE_VAL = -(1 + types.MJ_MINAWAKE)


@wp.func
def _sleep_cycle(tree_asleep: wp.array2d[int], ntree: int, worldid: int, treeid: int) -> int:  # kernel_analyzer: ignore
  if treeid < 0 or treeid >= ntree:
    return -1

  smallest = int(treeid)
  current = int(treeid)
  count = int(0)

  for step in range(ntree + 1):  # safe upper bound
    next_tree = tree_asleep[worldid, current]
    if next_tree < 0 or next_tree >= ntree:
      return -1

    if next_tree < smallest:
      smallest = next_tree

    current = next_tree
    count += 1
    if current == treeid:
      break

  return smallest


@wp.func
def _tendon_limit_active(
  tendon_limited: wp.array[int],  # kernel_analyzer: ignore
  tendon_range: wp.array2d[wp.vec2],  # kernel_analyzer: ignore
  tendon_margin: wp.array2d[float],  # kernel_analyzer: ignore
  ten_length: wp.array2d[float],  # kernel_analyzer: ignore
  worldid: int,  # kernel_analyzer: ignore
  tenid: int,
) -> bool:
  if tendon_limited[tenid] == 0:
    return False

  length = ten_length[worldid, tenid]
  margin = tendon_margin[worldid % tendon_margin.shape[0], tenid]
  r = tendon_range[worldid % tendon_range.shape[0], tenid]

  # low limit
  dist_low = length - r[0]
  if dist_low < margin:
    return True

  # high limit
  dist_high = r[1] - length
  if dist_high < margin:
    return True

  return False


@cache_kernel
def _zero_sleep_counters(has_woke: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # In:
    woke_in: wp.array[int],
    # Data out:
    ntree_awake_out: wp.array[int],
    nbody_awake_out: wp.array[int],
    nv_awake_out: wp.array[int],
  ):
    worldid = wp.tid()
    if wp.static(has_woke):
      if woke_in[0] == 0:
        return
    ntree_awake_out[worldid] = 0
    nbody_awake_out[worldid] = 0
    nv_awake_out[worldid] = 0

  return kernel


@cache_kernel
def _update_sleep_trees(has_woke: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    tree_asleep_in: wp.array2d[int],
    # In:
    woke_in: wp.array[int],
    # Data out:
    ntree_awake_out: wp.array[int],
    tree_awake_out: wp.array2d[int],
  ):
    worldid, treeid = wp.tid()
    if wp.static(has_woke):
      if woke_in[0] == 0:
        return
    is_awake = int(tree_asleep_in[worldid, treeid] < 0)
    tree_awake_out[worldid, treeid] = is_awake
    if is_awake == 1:
      wp.atomic_add(ntree_awake_out, worldid, 1)  # kernel_analyzer: ignore[atomic]

  return kernel


@cache_kernel
def _update_sleep_bodies(has_woke: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_mocapid: wp.array[int],
    body_treeid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    flg_staticawake: int,
    woke_in: wp.array[int],
    # Data out:
    nbody_awake_out: wp.array[int],
    body_awake_out: wp.array2d[int],
    body_awake_ind_out: wp.array2d[int],
  ):
    worldid, bodyid = wp.tid()
    if wp.static(has_woke):
      if woke_in[0] == 0:
        return

    tree = body_treeid[bodyid]

    # check static
    if tree < 0:
      root = body_rootid[bodyid]
      mocap = body_mocapid[root]
      if mocap >= 0:
        state = SleepState.AWAKE
      else:
        state = SleepState.AWAKE if flg_staticawake != 0 else SleepState.STATIC
    else:
      state = SleepState.AWAKE if tree_awake_in[worldid, tree] == 1 else SleepState.ASLEEP

    body_awake_out[worldid, bodyid] = state

    if state != SleepState.ASLEEP:
      idx = wp.atomic_add(nbody_awake_out, worldid, 1)
      body_awake_ind_out[worldid, idx] = bodyid

  return kernel


@cache_kernel
def _update_sleep_dofs(has_woke: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    dof_bodyid: wp.array[int],
    # Data in:
    body_awake_in: wp.array2d[int],
    # In:
    woke_in: wp.array[int],
    # Data out:
    nv_awake_out: wp.array[int],
    dof_awake_ind_out: wp.array2d[int],
  ):
    worldid, dofid = wp.tid()
    if wp.static(has_woke):
      if woke_in[0] == 0:
        return
    bodyid = dof_bodyid[dofid]
    if body_treeid[bodyid] >= 0 and body_awake_in[worldid, bodyid] == SleepState.AWAKE:
      idx = wp.atomic_add(nv_awake_out, worldid, 1)
      dof_awake_ind_out[worldid, idx] = dofid

  return kernel


@cache_kernel
def _update_awake_treepairs(has_woke: bool = False, if_uninitialized: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nxn_treepair_body: wp.array[wp.vec2i],
    nxn_treepair_adr: wp.array[int],
    # Data in:
    body_awake_in: wp.array2d[int],
    # In:
    woke_in: wp.array[int],
    # Data out:
    nxn_awake_tp_count_out: wp.array[int],
    nxn_awake_tp_id_out: wp.array2d[int],
    nxn_awake_tp_prefix_out: wp.array2d[int],
  ):
    worldid = wp.tid()
    if wp.static(has_woke):
      if woke_in[0] == 0:
        return
    if wp.static(if_uninitialized):
      if nxn_awake_tp_count_out[worldid] >= 0:
        return
    ntreepair = nxn_treepair_body.shape[0]
    count = int(0)
    total = int(0)
    nxn_awake_tp_prefix_out[worldid, 0] = 0
    for tp in range(ntreepair):
      bodies = nxn_treepair_body[tp]
      if body_awake_in[worldid, bodies[0]] == SleepState.AWAKE or body_awake_in[worldid, bodies[1]] == SleepState.AWAKE:
        nxn_awake_tp_id_out[worldid, count] = tp
        total += nxn_treepair_adr[tp + 1] - nxn_treepair_adr[tp]
        count += 1
        nxn_awake_tp_prefix_out[worldid, count] = total
    nxn_awake_tp_count_out[worldid] = count

  return kernel


@event_scope
def update_awake_treepairs(
  m: types.Model,
  d: types.Data,
  woke: Optional[wp.array] = None,
  if_uninitialized: bool = False,
):
  """Compacts awake NxN tree-pair slices into per-world prefix sums."""
  if d.nxn_awake_tp_id.shape[1] == 0 or m.nxn_treepair_body.shape[0] == 0:
    return
  if m.nxn_treepair_body.shape[0] > d.nxn_awake_tp_id.shape[1]:
    return
  has_woke = woke is not None
  woke_arr = woke if woke is not None else d.nacon
  wp.launch(
    _update_awake_treepairs(has_woke, if_uninitialized),
    dim=d.nworld,
    inputs=[m.nxn_treepair_body, m.nxn_treepair_adr, d.body_awake, woke_arr],
    outputs=[d.nxn_awake_tp_count, d.nxn_awake_tp_id, d.nxn_awake_tp_prefix],
  )


@event_scope
def update_sleep(
  m: types.Model,
  d: types.Data,
  flg_staticawake: int = 0,
  woke: Optional[wp.array] = None,
):
  """Computes sleeping arrays from tree_asleep."""
  has_woke = woke is not None
  woke_arr = woke if woke is not None else d.nacon
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)

  wp.launch(
    _zero_sleep_counters(has_woke),
    dim=d.nworld,
    inputs=[woke_arr],
    outputs=[d.ntree_awake, d.nbody_awake, d.nv_awake],
  )

  wp.launch(
    _update_sleep_trees(has_woke),
    dim=(d.nworld, m.ntree),
    inputs=[d.tree_asleep, woke_arr],
    outputs=[d.ntree_awake, d.tree_awake],
  )

  wp.launch(
    _update_sleep_bodies(has_woke, det_atomics),
    dim=(d.nworld, m.nbody),
    inputs=[
      m.body_parentid,
      m.body_rootid,
      m.body_mocapid,
      m.body_treeid,
      d.tree_awake,
      flg_staticawake,
      woke_arr,
    ],
    outputs=[
      d.nbody_awake,
      d.body_awake,
      d.body_awake_ind,
    ],
  )

  wp.launch(
    _update_sleep_dofs(has_woke, det_atomics),
    dim=(d.nworld, m.nv),
    inputs=[
      m.body_treeid,
      m.dof_bodyid,
      d.body_awake,
      woke_arr,
    ],
    outputs=[d.nv_awake, d.dof_awake_ind],
  )

  update_awake_treepairs(m, d, woke=woke)


@wp.func
def _wake_tree(
  # Model:
  ntree: int,
  # In:
  worldid: int,
  treeid: int,
  wakeval: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],
) -> int:
  """Wakes tree treeid and its associated cycle, returning number of woke trees."""
  if treeid < 0 or treeid >= ntree:
    return 0

  asleep_val = tree_asleep_out[worldid, treeid]
  if asleep_val < 0:
    if wakeval < asleep_val:
      tree_asleep_out[worldid, treeid] = wakeval
    return 0

  nwoke = int(0)
  current = int(treeid)
  for step in range(ntree + 1):  # safe upper bound
    next_tree = tree_asleep_out[worldid, current]
    if next_tree < 0 or next_tree >= ntree:
      break

    tree_asleep_out[worldid, current] = wakeval
    nwoke += 1
    if next_tree == current:
      break
    current = next_tree
    if current == treeid:
      break

  return nwoke


@wp.func
def _tree_can_sleep(
  # Model:
  nbody: int,
  body_treeid: wp.array[int],
  dof_length: wp.array2d[float],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  tree_sleep_policy: wp.array2d[int],
  # Data in:
  qvel_in: wp.array2d[float],
  qfrc_applied_in: wp.array2d[float],
  xfrc_applied_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  treeid: int,
  sleep_tolerance: float,
) -> bool:
  policy = tree_sleep_policy[worldid % tree_sleep_policy.shape[0], treeid]
  if policy == SleepPolicy.AUTO_NEVER:
    return False

  # check xfrc_applied
  for b in range(nbody):
    if body_treeid[b] == treeid:
      xfrc = xfrc_applied_in[worldid, b]
      for i in range(6):
        if xfrc[i] != 0.0:
          return False

  # check qfrc_applied
  dofadr = tree_dofadr[treeid]
  dofnum = tree_dofnum[treeid]
  for d in range(dofnum):
    if qfrc_applied_in[worldid, dofadr + d] != 0.0:
      return False

  # check qvel
  dof_length_id = worldid % dof_length.shape[0]
  for d in range(dofnum):
    dof_idx = dofadr + d
    v = qvel_in[worldid, dof_idx]
    weight = dof_length[dof_length_id, dof_idx]
    if sleep_tolerance > 0.0:
      if wp.abs(weight * v) >= sleep_tolerance:
        return False
    else:
      if v != 0.0:
        return False

  return True


@wp.kernel
def _wake_kernel(
  # Model:
  nbody: int,
  ntree: int,
  body_treeid: wp.array[int],
  dof_length: wp.array2d[float],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  tree_sleep_policy: wp.array2d[int],
  # Data in:
  qvel_in: wp.array2d[float],
  qfrc_applied_in: wp.array2d[float],
  xfrc_applied_in: wp.array2d[wp.spatial_vector],
  tree_awake_in: wp.array2d[int],
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  # Out:
  woke_out: wp.array[int],
):
  worldid, treeid = wp.tid()

  asleep = int(tree_asleep_out[worldid, treeid] >= 0)
  if asleep == 0:
    if tree_awake_in[worldid, treeid] == 0:
      woke_out[0] = 1
    return

  # if tree_awake mismatch or cannot sleep: wake up
  if tree_awake_in[worldid, treeid] == 1 or not _tree_can_sleep(
    nbody,
    body_treeid,
    dof_length,
    tree_dofadr,
    tree_dofnum,
    tree_sleep_policy,
    qvel_in,
    qfrc_applied_in,
    xfrc_applied_in,
    worldid,
    treeid,
    0.0,  # zero tolerance
  ):
    if _wake_tree(ntree, worldid, treeid, K_AWAKE_VAL, tree_asleep_out) > 0:
      woke_out[0] = 1


@wp.kernel
def _wake_non_metric_flex(
  # Model:
  ntree: int,
  nflex: int,
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_edgeequality: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_eff_possible: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  ntree_awake_in: wp.array[int],
  # In:
  flg_wake: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  # Out:
  woke_out: wp.array[int],
):
  worldid = wp.tid()
  if flg_wake != 0 and ntree_awake_in[worldid] >= ntree:
    return
  for f in range(nflex):
    if flex_edgeequality[f] != 0 or not flex_eff_possible[f]:
      continue
    if flex_interp[f] != 0:
      num = flex_nodenum[f]
      adr = flex_nodeadr[f]
      for j in range(num):
        t = body_treeid[flex_nodebodyid[adr + j]]
        if t >= 0:
          if tree_asleep_out[worldid, t] >= 0:
            if flg_wake != 0:
              if _wake_tree(ntree, worldid, t, K_AWAKE_VAL, tree_asleep_out) > 0:
                woke_out[0] = 1
          else:
            tree_asleep_out[worldid, t] = K_AWAKE_VAL
    else:
      num = flex_vertnum[f]
      adr = flex_vertadr[f]
      for j in range(num):
        t = body_treeid[flex_vertbodyid[adr + j]]
        if t >= 0:
          if tree_asleep_out[worldid, t] >= 0:
            if flg_wake != 0:
              if _wake_tree(ntree, worldid, t, K_AWAKE_VAL, tree_asleep_out) > 0:
                woke_out[0] = 1
          else:
            tree_asleep_out[worldid, t] = K_AWAKE_VAL
    if flex_rod_has_twist[f]:
      eadr = flex_rod_edgeadr[f]
      nedge = flex_rod_edgenum[f]
      for e in range(nedge):
        jnt = flex_rodedge_jnt[eadr + e]
        if jnt < 0:
          continue
        t = body_treeid[jnt_bodyid[jnt]]
        if t < 0:
          continue
        if tree_asleep_out[worldid, t] >= 0:
          if flg_wake != 0:
            if _wake_tree(ntree, worldid, t, K_AWAKE_VAL, tree_asleep_out) > 0:
              woke_out[0] = 1
        else:
          tree_asleep_out[worldid, t] = K_AWAKE_VAL


@wp.func
def _wake_flex_trees(
  # Model:
  ntree: int,
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # In:
  worldid: int,
  f: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],
) -> int:
  """Wakes sleeping trees of flex f if any is awake; returns nwoke, 0 if awake, -1 if asleep."""
  any_awake = int(0)
  wakeval = int(0)
  first_asleep = int(-1)
  use_interp = flex_interp[f] != 0
  if use_interp:
    num = flex_nodenum[f]
    adr = flex_nodeadr[f]
    for j in range(num):
      treeid = body_treeid[flex_nodebodyid[adr + j]]
      if treeid >= 0:
        asleep = tree_asleep_out[worldid, treeid]
        if asleep < 0:
          any_awake = 1
          wakeval = wp.min(wakeval, asleep)
        elif first_asleep < 0:
          first_asleep = j
  else:
    num = flex_vertnum[f]
    adr = flex_vertadr[f]
    for j in range(num):
      treeid = body_treeid[flex_vertbodyid[adr + j]]
      if treeid >= 0:
        asleep = tree_asleep_out[worldid, treeid]
        if asleep < 0:
          any_awake = 1
          wakeval = wp.min(wakeval, asleep)
        elif first_asleep < 0:
          first_asleep = j

  nedge = int(0)
  eadr = int(0)
  first_asleep_e = int(-1)
  if flex_rod_has_twist[f]:
    nedge = flex_rod_edgenum[f]
    eadr = flex_rod_edgeadr[f]
    for e in range(nedge):
      jnt = flex_rodedge_jnt[eadr + e]
      treeid = body_treeid[jnt_bodyid[jnt]] if jnt >= 0 else -1
      if treeid >= 0:
        asleep = tree_asleep_out[worldid, treeid]
        if asleep < 0:
          any_awake = 1
          wakeval = wp.min(wakeval, asleep)
        elif first_asleep_e < 0:
          first_asleep_e = e

  if any_awake == 0:
    if first_asleep >= 0 or first_asleep_e >= 0:
      return -1
    return 0

  nwoke = int(0)
  if first_asleep >= 0:
    if use_interp:
      for j in range(first_asleep, num):
        treeid = body_treeid[flex_nodebodyid[adr + j]]
        if treeid >= 0 and tree_asleep_out[worldid, treeid] >= 0:
          nwoke += _wake_tree(ntree, worldid, treeid, wakeval, tree_asleep_out)
    else:
      for j in range(first_asleep, num):
        treeid = body_treeid[flex_vertbodyid[adr + j]]
        if treeid >= 0 and tree_asleep_out[worldid, treeid] >= 0:
          nwoke += _wake_tree(ntree, worldid, treeid, wakeval, tree_asleep_out)
  if first_asleep_e >= 0:
    for e in range(first_asleep_e, nedge):
      jnt = flex_rodedge_jnt[eadr + e]
      treeid = body_treeid[jnt_bodyid[jnt]] if jnt >= 0 else -1
      if treeid >= 0 and tree_asleep_out[worldid, treeid] >= 0:
        nwoke += _wake_tree(ntree, worldid, treeid, wakeval, tree_asleep_out)
  return nwoke


@wp.kernel
def _wake_metric_flex(
  # Model:
  ntree: int,
  nflex: int,
  neq: int,
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  eq_type: wp.array[int],
  eq_obj1id: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_eff_possible: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  ntree_awake_in: wp.array[int],
  eq_active_in: wp.array2d[bool],  # kernel_analyzer: ignore
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  # Out:
  woke_out: wp.array[int],
):
  worldid = wp.tid()
  if ntree_awake_in[worldid] >= ntree:
    return
  woke_any = int(0)
  for _ in range(nflex):
    woke_pass = int(0)
    any_asleep = int(0)
    for f in range(nflex):
      if flex_eff_possible[f]:
        res = _wake_flex_trees(
          ntree,
          body_treeid,
          jnt_bodyid,
          flex_interp,
          flex_nodeadr,
          flex_nodenum,
          flex_vertadr,
          flex_vertnum,
          flex_nodebodyid,
          flex_vertbodyid,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          worldid,
          f,
          tree_asleep_out,
        )
        if res > 0:
          woke_pass += res
        elif res < 0:
          any_asleep = 1
    for eqid in range(neq):
      if eq_active_in[worldid, eqid]:
        eqtype = eq_type[eqid]
        if eqtype == EqType.FLEX or eqtype == EqType.FLEXSTRAIN:
          res = _wake_flex_trees(
            ntree,
            body_treeid,
            jnt_bodyid,
            flex_interp,
            flex_nodeadr,
            flex_nodenum,
            flex_vertadr,
            flex_vertnum,
            flex_nodebodyid,
            flex_vertbodyid,
            flex_rod_has_twist,
            flex_rod_edgeadr,
            flex_rod_edgenum,
            flex_rodedge_jnt,
            worldid,
            eq_obj1id[eqid],
            tree_asleep_out,
          )
          if res > 0:
            woke_pass += res
          elif res < 0:
            any_asleep = 1
    if woke_pass > 0:
      woke_any = 1
    if woke_pass == 0 or any_asleep == 0:
      break
  if woke_any != 0:
    woke_out[0] = 1


@wp.func
def _body_wakeval(
  # Model:
  body_treeid: wp.array[int],
  # Data in:
  tree_asleep_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  bodyid: int,
) -> int:
  """Returns negative wakeval if bodyid is awake, else 0."""
  if body_awake_in[worldid, bodyid] == SleepState.AWAKE:
    t = body_treeid[bodyid]
    return tree_asleep_in[worldid, t] if t >= 0 else K_AWAKE_VAL
  return 0


@wp.func
def _wake_body_tree(
  # Model:
  ntree: int,
  body_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  bodyid: int,
  wakeval: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],
) -> bool:
  """Wakes bodyid's dynamic tree if currently asleep."""
  t = body_treeid[bodyid]
  if t >= 0 and tree_awake_in[worldid, t] == 0:
    return _wake_tree(ntree, worldid, t, wakeval, tree_asleep_out) > 0
  return False


@wp.func
def _contact_side_wakeval(
  # Model:
  body_treeid: wp.array[int],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  # Data in:
  tree_asleep_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  g: int,
  f: int,
  elem: int,
  vert: int,
) -> int:
  """Returns negative wakeval if any body on one contact side is awake, else 0."""
  if g >= 0:
    return _body_wakeval(body_treeid, tree_asleep_in, body_awake_in, worldid, geom_bodyid[g])
  if flex_interp[f] == 0 and vert >= 0:
    b = flex_vertbodyid[flex_vertadr[f] + vert]
    return _body_wakeval(body_treeid, tree_asleep_in, body_awake_in, worldid, b)
  wakeval = int(0)
  if flex_interp[f] == 0 and elem >= 0:
    dim = flex_dim[f]
    edata = flex_elemdataadr[f] + elem * (dim + 1)
    vadr = flex_vertadr[f]
    for j in range(dim + 1):
      b = flex_vertbodyid[vadr + flex_elem[edata + j]]
      wakeval = wp.min(wakeval, _body_wakeval(body_treeid, tree_asleep_in, body_awake_in, worldid, b))
    return wakeval
  nadr = flex_nodeadr[f]
  for j in range(flex_nodenum[f]):
    b = flex_nodebodyid[nadr + j]
    wakeval = wp.min(wakeval, _body_wakeval(body_treeid, tree_asleep_in, body_awake_in, worldid, b))
  return wakeval


@wp.func
def _wake_contact_side(
  # Model:
  ntree: int,
  body_treeid: wp.array[int],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  g: int,
  f: int,
  elem: int,
  vert: int,
  wakeval: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],
) -> bool:
  """Wakes all sleeping trees on one side of a contact."""
  if g >= 0:
    b = geom_bodyid[g]
    return _wake_body_tree(ntree, body_treeid, tree_awake_in, worldid, b, wakeval, tree_asleep_out)
  if flex_interp[f] == 0 and vert >= 0:
    b = flex_vertbodyid[flex_vertadr[f] + vert]
    return _wake_body_tree(ntree, body_treeid, tree_awake_in, worldid, b, wakeval, tree_asleep_out)
  woke = bool(False)
  if flex_interp[f] == 0 and elem >= 0:
    dim = flex_dim[f]
    edata = flex_elemdataadr[f] + elem * (dim + 1)
    vadr = flex_vertadr[f]
    for j in range(dim + 1):
      b = flex_vertbodyid[vadr + flex_elem[edata + j]]
      if _wake_body_tree(ntree, body_treeid, tree_awake_in, worldid, b, wakeval, tree_asleep_out):
        woke = True
    return woke
  nadr = flex_nodeadr[f]
  for j in range(flex_nodenum[f]):
    b = flex_nodebodyid[nadr + j]
    if _wake_body_tree(ntree, body_treeid, tree_awake_in, worldid, b, wakeval, tree_asleep_out):
      woke = True
  return woke


@wp.kernel
def _wake_collision_kernel(
  # Model:
  ntree: int,
  body_treeid: wp.array[int],
  geom_bodyid: wp.array[int],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  contact_geom_in: wp.array[wp.vec2i],
  contact_flex_in: wp.array[wp.vec2i],
  contact_elem_in: wp.array[wp.vec2i],
  contact_vert_in: wp.array[wp.vec2i],
  contact_worldid_in: wp.array[int],
  contact_type_in: wp.array[int],
  nacon_in: wp.array[int],
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  # Out:
  woke_out: wp.array[int],
):
  conid = wp.tid()
  if conid >= nacon_in[0]:
    return
  ctype = contact_type_in[conid]
  if not (ctype & ContactType.CONSTRAINT):
    return

  geom_pair = contact_geom_in[conid]
  g1 = geom_pair[0]
  g2 = geom_pair[1]
  worldid = contact_worldid_in[conid]

  if g1 >= 0 and g2 >= 0:
    b1 = geom_bodyid[g1]
    b2 = geom_bodyid[g2]
    tree1 = body_treeid[b1]
    tree2 = body_treeid[b2]

    if tree1 < 0 or tree2 < 0:
      tree = tree2 if tree1 < 0 else tree1
      b = b1 if tree1 < 0 else b2
      if tree >= 0 and tree_awake_in[worldid, tree] == 0 and body_awake_in[worldid, b] == SleepState.AWAKE:
        if _wake_tree(ntree, worldid, tree, K_AWAKE_VAL, tree_asleep_out) > 0:
          woke_out[0] = 1
      return

    awake1 = tree_awake_in[worldid, tree1]
    awake2 = tree_awake_in[worldid, tree2]

    if awake1 == 1 and awake2 == 1:
      return

    if awake1 == 0 and awake2 == 0:
      return

    # wake sleeping tree
    sleeping_tree = tree2 if awake1 == 1 else tree1
    wakeval = tree_asleep_out[worldid, tree1] if awake1 == 1 else tree_asleep_out[worldid, tree2]

    if _wake_tree(ntree, worldid, sleeping_tree, wakeval, tree_asleep_out) > 0:
      woke_out[0] = 1
    return

  if contact_flex_in.shape[0] == 0:
    return
  flex_pair = contact_flex_in[conid]
  elem_pair = contact_elem_in[conid]
  vert_pair = contact_vert_in[conid]
  if (g1 < 0 and flex_pair[0] < 0) or (g2 < 0 and flex_pair[1] < 0):
    return

  wakevals = wp.vec2i(0, 0)
  for side in range(2):
    wakevals[side] = _contact_side_wakeval(
      body_treeid,
      geom_bodyid,
      flex_dim,
      flex_interp,
      flex_nodeadr,
      flex_nodenum,
      flex_vertadr,
      flex_elemdataadr,
      flex_nodebodyid,
      flex_vertbodyid,
      flex_elem,
      tree_asleep_out,
      body_awake_in,
      worldid,
      geom_pair[side],
      flex_pair[side],
      elem_pair[side],
      vert_pair[side],
    )

  # wake all sleeping trees on the side contacting an awake body or flex
  for side in range(2):
    other = 1 - side
    if wakevals[side] < 0:
      if _wake_contact_side(
        ntree,
        body_treeid,
        geom_bodyid,
        flex_dim,
        flex_interp,
        flex_nodeadr,
        flex_nodenum,
        flex_vertadr,
        flex_elemdataadr,
        flex_nodebodyid,
        flex_vertbodyid,
        flex_elem,
        tree_awake_in,
        worldid,
        geom_pair[other],
        flex_pair[other],
        elem_pair[other],
        vert_pair[other],
        wakevals[side],
        tree_asleep_out,
      ):
        woke_out[0] = 1


@cache_kernel
def _wake_tendon_kernel(has_capstan: bool = False, flg_efficiency: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    ntree: int,
    opt_integrator: int,
    opt_disableflags: int,
    body_treeid: wp.array[int],
    jnt_bodyid: wp.array[int],
    geom_bodyid: wp.array[int],
    site_bodyid: wp.array[int],
    tendon_adr: wp.array[int],
    tendon_num: wp.array[int],
    tendon_capadr: wp.array[int],
    tendon_capnum: wp.array[int],
    tendon_slipadr: wp.array[int],
    tendon_actuatorid: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    ten_J_rownnz: wp.array[int],
    tendon_limited: wp.array[int],
    tendon_range: wp.array2d[wp.vec2],
    tendon_margin: wp.array2d[float],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    tendon_frictionloss: wp.array2d[float],
    wrap_type: wp.array[int],
    wrap_objid: wp.array[int],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_efficiency: wp.array2d[wp.vec2],
    # Data in:
    ten_Jslip_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    cap_beta_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Data out:
    tree_asleep_out: wp.array2d[int],
    # Out:
    woke_out: wp.array[int],
  ):
    worldid, tenid = wp.tid()

    adr = tendon_adr[tenid]
    num = tendon_num[tenid]

    # Pass 1: Check if any tree involved in the tendon is awake
    any_awake = int(0)
    wakeval = int(K_AWAKE_VAL)

    for i in range(num):
      idx = adr + i
      t_type = wrap_type[idx]
      t_objid = wrap_objid[idx]
      t = int(-1)
      if t_type == WrapType.JOINT:
        t = body_treeid[jnt_bodyid[t_objid]]
      elif t_type == WrapType.SITE:
        t = body_treeid[site_bodyid[t_objid]]
      elif t_type == WrapType.SPHERE or t_type == WrapType.CYLINDER or t_type == WrapType.SPOOL:
        t = body_treeid[geom_bodyid[t_objid]]

      if t >= 0:
        if tree_awake_in[worldid, t] == 1:
          any_awake = 1
          val = tree_asleep_out[worldid, t]
          if val < wakeval:
            wakeval = val

    # Pass 2: Wake sleeping trees if limit, frictionloss, capstan, or discrete metric is active
    if any_awake == 1:
      has_limit = (
        not (opt_disableflags & DisableBit.CONSTRAINT)
        and not (opt_disableflags & DisableBit.LIMIT)
        and _tendon_limit_active(tendon_limited, tendon_range, tendon_margin, ten_length_in, worldid, tenid)
      )
      has_capstan_active = bool(False)
      if wp.static(has_capstan):
        # Match C mj_wakeTendon (engine_sleep.c): gate capstan wake on two-tree tendons with
        # opposite awake states (models with treenum > 2 mark all trees AUTO_NEVER in mj_setConst).
        if (
          tendon_treenum[tenid] == 2
          and not (opt_disableflags & DisableBit.CONSTRAINT)
          and not (opt_disableflags & DisableBit.FRICTIONLOSS)
          and tendon_capnum[tenid] > 0
        ):
          tid = tendon_treeid[tenid]
          if tree_awake_in[worldid, tid[0]] != tree_awake_in[worldid, tid[1]]:
            capadr = tendon_capadr[tenid]
            capnum = tendon_capnum[tenid]
            slipadr = tendon_slipadr[tenid]
            nnz = ten_J_rownnz[tenid]
            for b in range(capnum):
              if support.capstan_bend_active(ten_Jslip_in, cap_beta_in, worldid, capadr, slipadr, nnz, b):
                has_capstan_active = True
                break
      has_eff = bool(False)
      if wp.static(flg_efficiency):
        if tendon_treenum[tenid] == 2:
          has_eff = support.actuator_has_efficiency(
            actuator_trntype,
            actuator_trnid,
            actuator_efficiency,
            worldid,
            int(ObjType.TENDON.value),
            tenid,
            tendon_actuatorid[tenid],
          )
      has_friction = (
        not (opt_disableflags & DisableBit.CONSTRAINT)
        and not (opt_disableflags & DisableBit.FRICTIONLOSS)
        and (tendon_frictionloss[worldid % tendon_frictionloss.shape[0], tenid] > 0.0 or has_capstan_active or has_eff)
      )
      is_metric = opt_integrator == IntegratorType.DISCRETE and support.eff_tendon_possible(
        opt_disableflags,
        tendon_actuatorid,
        tendon_stiffness,
        tendon_stiffnesspoly,
        tendon_damping,
        tendon_dampingpoly,
        actuator_trntype,
        actuator_trnid,
        actuator_damping,
        actuator_dampingpoly,
        worldid,
        tenid,
      )
      if has_limit or has_friction or is_metric:
        for i in range(num):
          idx = adr + i
          t_type = wrap_type[idx]
          t_objid = wrap_objid[idx]
          t = int(-1)
          if t_type == WrapType.JOINT:
            t = body_treeid[jnt_bodyid[t_objid]]
          elif t_type == WrapType.SITE:
            t = body_treeid[site_bodyid[t_objid]]
          elif t_type == WrapType.SPHERE or t_type == WrapType.CYLINDER or t_type == WrapType.SPOOL:
            t = body_treeid[geom_bodyid[t_objid]]

          if t >= 0:
            if tree_awake_in[worldid, t] == 0:
              if _wake_tree(ntree, worldid, t, wakeval, tree_asleep_out) > 0:
                woke_out[0] = 1

  return kernel


@wp.func
def _tendon_wake_val(
  # Model:
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  wrap_type: wp.array[int],
  wrap_objid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  tenid: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],
) -> int:
  """Returns the minimum (most-awake) tree_asleep value if any tree in tendon is awake, else 0."""
  if tenid < 0:
    return 0

  adr = tendon_adr[tenid]
  num = tendon_num[tenid]
  wakeval = int(0)

  for i in range(num):
    idx = adr + i
    t_type = wrap_type[idx]
    t_objid = wrap_objid[idx]
    t = int(-1)
    if t_type == WrapType.JOINT:
      t = body_treeid[jnt_bodyid[t_objid]]
    elif t_type == WrapType.SITE:
      t = body_treeid[site_bodyid[t_objid]]
    elif t_type == WrapType.SPHERE or t_type == WrapType.CYLINDER or t_type == WrapType.SPOOL:
      t = body_treeid[geom_bodyid[t_objid]]

    if t >= 0:
      if tree_awake_in[worldid, t] == 1:
        val = tree_asleep_out[worldid, t]
        if wakeval == 0 or val < wakeval:
          wakeval = val

  return wakeval


@wp.func
def _wake_tendon_trees(
  # Model:
  ntree: int,
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  wrap_type: wp.array[int],
  wrap_objid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  tenid: int,
  wakeval: int,
  # Data out:
  tree_asleep_out: wp.array2d[int],
) -> int:
  """Wakes up all sleeping trees associated with a tendon."""
  if tenid < 0:
    return 0

  nwoke = int(0)
  adr = tendon_adr[tenid]
  num = tendon_num[tenid]
  for i in range(num):
    idx = adr + i
    t_type = wrap_type[idx]
    t_objid = wrap_objid[idx]
    t = int(-1)
    if t_type == WrapType.JOINT:
      t = body_treeid[jnt_bodyid[t_objid]]
    elif t_type == WrapType.SITE:
      t = body_treeid[site_bodyid[t_objid]]
    elif t_type == WrapType.SPHERE or t_type == WrapType.CYLINDER or t_type == WrapType.SPOOL:
      t = body_treeid[geom_bodyid[t_objid]]

    if t >= 0:
      if tree_awake_in[worldid, t] == 0:
        nwoke += _wake_tree(ntree, worldid, t, wakeval, tree_asleep_out)

  return nwoke


@wp.kernel
def _wake_equality_kernel(
  # Model:
  ntree: int,
  neq: int,
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  eq_type: wp.array[int],
  eq_obj1id: wp.array[int],
  eq_obj2id: wp.array[int],
  eq_objtype: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  wrap_type: wp.array[int],
  wrap_objid: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # Data in:
  eq_active_in: wp.array2d[bool],  # kernel_analyzer: ignore
  tree_awake_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  # Out:
  woke_out: wp.array[int],
):
  worldid, eqid = wp.tid()

  if not eq_active_in[worldid, eqid]:
    return

  eqtype = eq_type[eqid]
  id1 = eq_obj1id[eqid]
  id2 = eq_obj2id[eqid]

  if eqtype == EqType.CONNECT or eqtype == EqType.WELD or eqtype == EqType.JOINT:
    body1 = int(-1)
    body2 = int(-1)

    if eqtype == EqType.CONNECT or eqtype == EqType.WELD:
      if eq_objtype[eqid] == ObjType.BODY:
        body1 = id1
        body2 = id2
      else:
        body1 = site_bodyid[id1]
        body2 = site_bodyid[id2]
    elif eqtype == EqType.JOINT:
      body1 = jnt_bodyid[id1] if id1 >= 0 else -1
      body2 = jnt_bodyid[id2] if id2 >= 0 else -1

    tree1 = body_treeid[body1] if body1 >= 0 else -1
    tree2 = body_treeid[body2] if body2 >= 0 else -1

    s1 = tree_awake_in[worldid, tree1] if tree1 >= 0 else (body_awake_in[worldid, body1] if body1 >= 0 else SleepState.STATIC)
    s2 = tree_awake_in[worldid, tree2] if tree2 >= 0 else (body_awake_in[worldid, body2] if body2 >= 0 else SleepState.STATIC)

    if s1 != SleepState.ASLEEP and s2 != SleepState.ASLEEP:
      return
    if s1 == SleepState.STATIC or s2 == SleepState.STATIC:
      return
    if tree1 == tree2:
      return

    if s1 == SleepState.ASLEEP and s2 == SleepState.ASLEEP:
      cycle1 = _sleep_cycle(tree_asleep_out, ntree, worldid, tree1)
      cycle2 = _sleep_cycle(tree_asleep_out, ntree, worldid, tree2)
      if cycle1 != cycle2:
        w1 = _wake_tree(ntree, worldid, tree1, K_AWAKE_VAL, tree_asleep_out)
        w2 = _wake_tree(ntree, worldid, tree2, K_AWAKE_VAL, tree_asleep_out)
        if w1 + w2 > 0:
          woke_out[0] = 1
    else:
      sleeping_tree = tree1 if s1 == SleepState.ASLEEP else tree2
      if _wake_tree(ntree, worldid, sleeping_tree, K_AWAKE_VAL, tree_asleep_out) > 0:
        woke_out[0] = 1

  elif eqtype == EqType.TENDON:
    ten1 = id1
    ten2 = id2
    w1 = _tendon_wake_val(
      body_treeid,
      jnt_bodyid,
      geom_bodyid,
      site_bodyid,
      tendon_adr,
      tendon_num,
      wrap_type,
      wrap_objid,
      tree_awake_in,
      worldid,
      ten1,
      tree_asleep_out,
    )
    w2 = _tendon_wake_val(
      body_treeid,
      jnt_bodyid,
      geom_bodyid,
      site_bodyid,
      tendon_adr,
      tendon_num,
      wrap_type,
      wrap_objid,
      tree_awake_in,
      worldid,
      ten2,
      tree_asleep_out,
    )

    if w1 < 0 or w2 < 0:
      wakeval = int(K_AWAKE_VAL)
      if w1 < 0 and w1 < wakeval:
        wakeval = w1
      if w2 < 0 and w2 < wakeval:
        wakeval = w2

      nw1 = _wake_tendon_trees(
        ntree,
        body_treeid,
        jnt_bodyid,
        geom_bodyid,
        site_bodyid,
        tendon_adr,
        tendon_num,
        wrap_type,
        wrap_objid,
        tree_awake_in,
        worldid,
        ten1,
        wakeval,
        tree_asleep_out,
      )
      nw2 = _wake_tendon_trees(
        ntree,
        body_treeid,
        jnt_bodyid,
        geom_bodyid,
        site_bodyid,
        tendon_adr,
        tendon_num,
        wrap_type,
        wrap_objid,
        tree_awake_in,
        worldid,
        ten2,
        wakeval,
        tree_asleep_out,
      )
      if nw1 + nw2 > 0:
        woke_out[0] = 1

  elif eqtype == EqType.FLEX or eqtype == EqType.FLEXSTRAIN:
    f = id1
    any_awake = int(0)
    wakeval = int(0)
    first_asleep = int(-1)
    use_interp = flex_interp[f] != 0
    if use_interp:
      num = flex_nodenum[f]
      adr = flex_nodeadr[f]
      for j in range(num):
        treeid = body_treeid[flex_nodebodyid[adr + j]]
        if treeid >= 0:
          if tree_awake_in[worldid, treeid] != 0:
            any_awake = 1
            wakeval = wp.min(wakeval, tree_asleep_out[worldid, treeid])
          elif first_asleep < 0:
            first_asleep = j
    else:
      num = flex_vertnum[f]
      adr = flex_vertadr[f]
      for j in range(num):
        treeid = body_treeid[flex_vertbodyid[adr + j]]
        if treeid >= 0:
          if tree_awake_in[worldid, treeid] != 0:
            any_awake = 1
            wakeval = wp.min(wakeval, tree_asleep_out[worldid, treeid])
          elif first_asleep < 0:
            first_asleep = j

    nedge = int(0)
    eadr = int(0)
    first_asleep_e = int(-1)
    if flex_rod_has_twist[f]:
      nedge = flex_rod_edgenum[f]
      eadr = flex_rod_edgeadr[f]
      for e in range(nedge):
        jnt = flex_rodedge_jnt[eadr + e]
        treeid = body_treeid[jnt_bodyid[jnt]] if jnt >= 0 else -1
        if treeid >= 0:
          if tree_awake_in[worldid, treeid] != 0:
            any_awake = 1
            wakeval = wp.min(wakeval, tree_asleep_out[worldid, treeid])
          elif first_asleep_e < 0:
            first_asleep_e = e

    if any_awake != 0:
      woke_any = int(0)
      if first_asleep >= 0:
        if use_interp:
          for j in range(first_asleep, num):
            treeid = body_treeid[flex_nodebodyid[adr + j]]
            if treeid >= 0 and tree_asleep_out[worldid, treeid] >= 0:
              if _wake_tree(ntree, worldid, treeid, wakeval, tree_asleep_out) > 0:
                woke_any = 1
        else:
          for j in range(first_asleep, num):
            treeid = body_treeid[flex_vertbodyid[adr + j]]
            if treeid >= 0 and tree_asleep_out[worldid, treeid] >= 0:
              if _wake_tree(ntree, worldid, treeid, wakeval, tree_asleep_out) > 0:
                woke_any = 1
      if first_asleep_e >= 0:
        for e in range(first_asleep_e, nedge):
          jnt = flex_rodedge_jnt[eadr + e]
          treeid = body_treeid[jnt_bodyid[jnt]] if jnt >= 0 else -1
          if treeid >= 0 and tree_asleep_out[worldid, treeid] >= 0:
            if _wake_tree(ntree, worldid, treeid, wakeval, tree_asleep_out) > 0:
              woke_any = 1
      if woke_any != 0:
        woke_out[0] = 1


def _launch_wake_metric_flex(m: types.Model, d: types.Data, woke: wp.array, flg_eq: bool = False):
  wp.launch(
    _wake_metric_flex,
    dim=d.nworld,
    inputs=[
      m.ntree,
      m.nflex,
      m.neq if flg_eq else 0,
      m.body_treeid,
      m.jnt_bodyid,
      m.flex_interp,
      m.flex_nodeadr,
      m.flex_nodenum,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_nodebodyid,
      m.flex_vertbodyid,
      m.eq_type,
      m.eq_obj1id,
      m.flex_rod_has_twist,
      m.flex_eff_possible,
      m.flex_rod_edgeadr,
      m.flex_rod_edgenum,
      m.flex_rodedge_jnt,
      d.ntree_awake,
      d.eq_active,
    ],
    outputs=[d.tree_asleep, woke],
  )


@event_scope
def wake(m: types.Model, d: types.Data, woke: Optional[wp.array] = None):
  """Wakes sleeping trees due to user changes/perturbations."""
  if woke is None:
    woke = wp.empty(1, dtype=int)
  wp.launch(
    _wake_kernel,
    dim=(d.nworld, m.ntree),
    inputs=[
      m.nbody,
      m.ntree,
      m.body_treeid,
      m.dof_length,
      m.tree_dofadr,
      m.tree_dofnum,
      m.tree_sleep_policy,
      d.qvel,
      d.qfrc_applied,
      d.xfrc_applied,
      d.tree_awake,
    ],
    outputs=[d.tree_asleep, woke],
  )
  if m.has_flex_stiff or m.has_flex_viscosity or m.has_flex_pressure:
    if m.opt.integrator != IntegratorType.DISCRETE:
      wp.launch(
        _wake_non_metric_flex,
        dim=d.nworld,
        inputs=[
          m.ntree,
          m.nflex,
          m.body_treeid,
          m.jnt_bodyid,
          m.flex_interp,
          m.flex_nodeadr,
          m.flex_nodenum,
          m.flex_vertadr,
          m.flex_vertnum,
          m.flex_nodebodyid,
          m.flex_vertbodyid,
          m.flex_edgeequality,
          m.flex_rod_has_twist,
          m.flex_eff_possible,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_jnt,
          d.ntree_awake,
          1,
        ],
        outputs=[d.tree_asleep, woke],
      )
    else:
      _launch_wake_metric_flex(m, d, woke)


@event_scope
def wake_collision(m: types.Model, d: types.Data, woke: Optional[wp.array] = None):
  """Wakes sleeping trees that touch awake trees."""
  if woke is None:
    woke = wp.empty(1, dtype=int)
  wp.launch(
    _wake_collision_kernel,
    dim=d.naconmax,
    inputs=[
      m.ntree,
      m.body_treeid,
      m.geom_bodyid,
      m.flex_dim,
      m.flex_interp,
      m.flex_nodeadr,
      m.flex_nodenum,
      m.flex_vertadr,
      m.flex_elemdataadr,
      m.flex_nodebodyid,
      m.flex_vertbodyid,
      m.flex_elem,
      d.tree_awake,
      d.body_awake,
      d.contact.geom,
      d.contact.flex,
      d.contact.elem,
      d.contact.vert,
      d.contact.worldid,
      d.contact.type,
      d.nacon,
    ],
    outputs=[d.tree_asleep, woke],
  )
  if (m.has_flex_stiff or m.has_flex_viscosity or m.has_flex_pressure) and m.opt.integrator == IntegratorType.DISCRETE:
    _launch_wake_metric_flex(m, d, woke)


@event_scope
def wake_tendon(m: types.Model, d: types.Data, woke: Optional[wp.array] = None):
  """Wakes sleeping trees with constrained or metric tendons."""
  is_metric = m.opt.integrator == IntegratorType.DISCRETE
  if m.ntendon == 0 or ((m.opt.disableflags & DisableBit.CONSTRAINT) and not is_metric):
    return

  if woke is None:
    woke = wp.empty(1, dtype=int)
  wp.launch(
    _wake_tendon_kernel(bool(m.ncap), bool(m.flg_efficiency)),
    dim=(d.nworld, m.ntendon),
    inputs=[
      m.ntree,
      m.opt.integrator,
      m.opt.disableflags,
      m.body_treeid,
      m.jnt_bodyid,
      m.geom_bodyid,
      m.site_bodyid,
      m.tendon_adr,
      m.tendon_num,
      m.tendon_capadr,
      m.tendon_capnum,
      m.tendon_slipadr,
      m.tendon_actuatorid,
      m.tendon_treenum,
      m.tendon_treeid,
      m.ten_J_rownnz,
      m.tendon_limited,
      m.tendon_range,
      m.tendon_margin,
      m.tendon_stiffness,
      m.tendon_stiffnesspoly,
      m.tendon_damping,
      m.tendon_dampingpoly,
      m.tendon_frictionloss,
      m.wrap_type,
      m.wrap_objid,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_damping,
      m.actuator_dampingpoly,
      m.actuator_efficiency,
      d.ten_Jslip,
      d.ten_length,
      d.cap_beta,
      d.tree_awake,
    ],
    outputs=[d.tree_asleep, woke],
  )
  if (m.has_flex_stiff or m.has_flex_viscosity or m.has_flex_pressure) and is_metric:
    _launch_wake_metric_flex(m, d, woke)


@event_scope
def wake_equality(m: types.Model, d: types.Data, woke: Optional[wp.array] = None):
  """Wakes sleeping trees connected by equality constraints or metric-coupled flexes."""
  has_metric_flex = (m.has_flex_stiff or m.has_flex_viscosity or m.has_flex_pressure) and m.opt.integrator == IntegratorType.DISCRETE
  has_flex_eq = m.nflex > 0 and m.neq > 0 and m.opt.integrator == IntegratorType.DISCRETE
  if m.neq == 0 and not has_metric_flex:
    return

  if woke is None:
    woke = wp.empty(1, dtype=int)
  wp.launch(
    _wake_equality_kernel,
    dim=(d.nworld, m.neq),
    inputs=[
      m.ntree,
      m.neq,
      m.body_treeid,
      m.jnt_bodyid,
      m.geom_bodyid,
      m.site_bodyid,
      m.flex_interp,
      m.flex_nodeadr,
      m.flex_nodenum,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_nodebodyid,
      m.flex_vertbodyid,
      m.eq_type,
      m.eq_obj1id,
      m.eq_obj2id,
      m.eq_objtype,
      m.tendon_adr,
      m.tendon_num,
      m.wrap_type,
      m.wrap_objid,
      m.flex_rod_has_twist,
      m.flex_rod_edgeadr,
      m.flex_rod_edgenum,
      m.flex_rodedge_jnt,
      d.eq_active,
      d.tree_awake,
      d.body_awake,
    ],
    outputs=[d.tree_asleep, woke],
  )
  if has_metric_flex or has_flex_eq:
    _launch_wake_metric_flex(m, d, woke, flg_eq=True)


@wp.kernel
def _sweep_awake_trees(  # kernel_analyzer: ignore
  # Model:
  nbody: int,
  body_treeid: wp.array[int],
  dof_length: wp.array2d[float],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  tree_sleep_policy: wp.array2d[int],
  # Data in:
  nefc_in: wp.array[int],
  nisland_in: wp.array[int],
  qvel_in: wp.array2d[float],
  qfrc_applied_in: wp.array2d[float],
  xfrc_applied_in: wp.array2d[wp.spatial_vector],
  # In:
  opt_sleep_tolerance: wp.array[float],
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  # Out:
  has_sleep_candidate_out: wp.array[int],
):
  worldid, treeid = wp.tid()
  # Constrained worlds without island discovery cannot sleep
  if nefc_in[worldid] > 0 and nisland_in[worldid] == 0:
    return
  sleep_tolerance = opt_sleep_tolerance[worldid % opt_sleep_tolerance.shape[0]]
  as_val = tree_asleep_out[worldid, treeid]
  if as_val >= 0:
    return

  if _tree_can_sleep(
    nbody,
    body_treeid,
    dof_length,
    tree_dofadr,
    tree_dofnum,
    tree_sleep_policy,
    qvel_in,
    qfrc_applied_in,
    xfrc_applied_in,
    worldid,
    treeid,
    sleep_tolerance,
  ):
    next_asleep = as_val + 1 if as_val < -1 else as_val
    if as_val < -1:
      tree_asleep_out[worldid, treeid] = next_asleep
    if next_asleep == -1:
      has_sleep_candidate_out[0] = 1
  else:
    tree_asleep_out[worldid, treeid] = K_AWAKE_VAL


@wp.kernel
def _check_island_can_sleep(
  # Model:
  ntree: int,
  # Data in:
  nisland_in: wp.array[int],
  tree_asleep_in: wp.array2d[int],
  tree_island_in: wp.array2d[int],
  # Out:
  island_can_sleep_out: wp.array2d[int],
):
  worldid, treeid = wp.tid()
  nisland = nisland_in[worldid]
  island_id = tree_island_in[worldid, treeid]
  if island_id >= 0 and island_id < nisland:
    as_val = tree_asleep_in[worldid, treeid]
    if as_val < -1:
      # Not ready to sleep yet
      wp.atomic_min(island_can_sleep_out, worldid, island_id, 0)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _build_cycles(  # kernel_analyzer: ignore
  # Model:
  ntree: int,
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  nisland_in: wp.array[int],
  tree_island_in: wp.array2d[int],
  # In:
  island_can_sleep_in: wp.array2d[int],
  has_sleep_candidate_in: wp.array[int],
  # Data out:
  tree_asleep_out: wp.array2d[int],  # kernel_analyzer: ignore
  qvel_out: wp.array2d[float],  # kernel_analyzer: ignore
  qacc_out: wp.array2d[float],  # kernel_analyzer: ignore
  qacc_smooth_out: wp.array2d[float],  # kernel_analyzer: ignore
  # Out:
  nslept_out: wp.array[int],
):
  worldid = wp.tid()

  if has_sleep_candidate_in[0] == 0:
    return
  if nefc_in[worldid] > 0 and nisland_in[worldid] == 0:
    return

  asleep_any = int(0)
  num_islands = nisland_in[worldid]
  for island_id in range(num_islands):
    if island_can_sleep_in[worldid, island_id] == 1:
      first_tree = int(-1)
      prev_tree = int(-1)
      for t in range(ntree):
        if tree_island_in[worldid, t] == island_id:
          if first_tree == -1:
            first_tree = t
          if prev_tree != -1:
            tree_asleep_out[worldid, prev_tree] = t
          prev_tree = t

          # Zero velocities and accelerations
          dofadr = tree_dofadr[t]
          dofnum = tree_dofnum[t]
          for d in range(dofnum):
            qvel_out[worldid, dofadr + d] = 0.0
            qacc_out[worldid, dofadr + d] = 0.0
            qacc_smooth_out[worldid, dofadr + d] = 0.0

      if first_tree != -1:
        tree_asleep_out[worldid, prev_tree] = first_tree
        asleep_any = 1

  # Sleep unconstrained trees
  for t in range(ntree):
    island_id = tree_island_in[worldid, t]
    if island_id < 0 or island_id >= num_islands:
      if tree_asleep_out[worldid, t] == -1:
        tree_asleep_out[worldid, t] = t  # self-cycle
        asleep_any = 1
        dofadr = tree_dofadr[t]
        dofnum = tree_dofnum[t]
        for d in range(dofnum):
          qvel_out[worldid, dofadr + d] = 0.0
          qacc_out[worldid, dofadr + d] = 0.0
          qacc_smooth_out[worldid, dofadr + d] = 0.0

  if asleep_any != 0:
    nslept_out[0] = 1


@event_scope
def sleep(m: types.Model, d: types.Data) -> wp.array:
  """Puts trees to sleep according to velocity tolerance."""
  if m.ntree == 0:
    return wp.zeros(1, dtype=int)

  has_sleep_candidate = wp.zeros(1, dtype=int)
  nslept = wp.zeros(1, dtype=int)

  # Sweep over awake trees and increment counter if they can sleep
  wp.launch(
    _sweep_awake_trees,
    dim=(d.nworld, m.ntree),
    inputs=[
      m.nbody,
      m.body_treeid,
      m.dof_length,
      m.tree_dofadr,
      m.tree_dofnum,
      m.tree_sleep_policy,
      d.nefc,
      d.nisland,
      d.qvel,
      d.qfrc_applied,
      d.xfrc_applied,
      m.opt.sleep_tolerance,
    ],
    outputs=[d.tree_asleep, has_sleep_candidate],
  )

  if m.nflex > 0 and m.opt.integrator != IntegratorType.DISCRETE:
    wp.launch(
      _wake_non_metric_flex,
      dim=d.nworld,
      inputs=[
        m.ntree,
        m.nflex,
        m.body_treeid,
        m.jnt_bodyid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_nodenum,
        m.flex_vertadr,
        m.flex_vertnum,
        m.flex_nodebodyid,
        m.flex_vertbodyid,
        m.flex_edgeequality,
        m.flex_rod_has_twist,
        m.flex_eff_possible,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        d.ntree_awake,
        0,
      ],
      outputs=[d.tree_asleep, has_sleep_candidate],
    )

  # Check which constraint islands can sleep (all trees in island must be asleep)
  island_can_sleep = wp.ones((d.nworld, m.ntree), dtype=int)
  wp.launch(
    _check_island_can_sleep,
    dim=(d.nworld, m.ntree),
    inputs=[
      m.ntree,
      d.nisland,
      d.tree_asleep,
      d.tree_island,
    ],
    outputs=[island_can_sleep],
  )

  # Build sleep cycles for sleeping islands and sleep unconstrained trees
  wp.launch(
    _build_cycles,
    dim=d.nworld,
    inputs=[
      m.ntree,
      m.tree_dofadr,
      m.tree_dofnum,
      d.nefc,
      d.nisland,
      d.tree_island,
      island_can_sleep,
      has_sleep_candidate,
    ],
    outputs=[
      d.tree_asleep,
      d.qvel,
      d.qacc,
      d.qacc_smooth,
      nslept,
    ],
  )
  return nslept


@wp.func
def _tendon_sleep_state(
  # Model:
  tendon_treenum: wp.array[int],
  tendon_treeid: wp.array[wp.vec2i],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  tenid: int,
) -> int:
  treenum = tendon_treenum[tenid]
  if treenum == 1:
    return int(SleepState.AWAKE) if tree_awake_in[worldid, tendon_treeid[tenid][0]] != 0 else int(SleepState.ASLEEP)
  if treenum == 2:
    tid = tendon_treeid[tenid]
    if tree_awake_in[worldid, tid[0]] != 0 or tree_awake_in[worldid, tid[1]] != 0:
      return int(SleepState.AWAKE)
    return int(SleepState.ASLEEP)
  return int(SleepState.STATIC) if treenum == 0 else int(SleepState.AWAKE)


@wp.func
def _subtree_sleep_state(
  # Model:
  body_subtreenum: wp.array[int],
  # Data in:
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  bodyid: int,
) -> int:
  state = body_awake_in[worldid, bodyid]
  if state != int(SleepState.STATIC):
    return state

  has_asleep = bool(False)
  for b in range(bodyid + 1, bodyid + body_subtreenum[bodyid]):
    b_state = body_awake_in[worldid, b]
    if b_state == int(SleepState.AWAKE):
      return int(SleepState.AWAKE)
    if b_state == int(SleepState.ASLEEP):
      has_asleep = True
  return int(SleepState.ASLEEP) if has_asleep else int(SleepState.STATIC)


@wp.func
def _camlight_sleep_state(
  # Model:
  body_subtreenum: wp.array[int],
  # Data in:
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  bodyid: int,
  targetid: int,
  mode: int,
) -> int:
  if mode == int(CamLightType.TRACKCOM):
    s = _subtree_sleep_state(body_subtreenum, body_awake_in, worldid, bodyid)
  else:
    s = body_awake_in[worldid, bodyid]
  if s == int(SleepState.AWAKE):
    return int(SleepState.AWAKE)
  if targetid >= 0 and (mode == int(CamLightType.TARGETBODY) or mode == int(CamLightType.TARGETBODYCOM)):
    if mode == int(CamLightType.TARGETBODYCOM):
      s1 = _subtree_sleep_state(body_subtreenum, body_awake_in, worldid, targetid)
    else:
      s1 = body_awake_in[worldid, targetid]
    if s1 == int(SleepState.AWAKE):
      return int(SleepState.AWAKE)
    if s1 == int(SleepState.ASLEEP):
      return int(SleepState.ASLEEP)
  return s


@wp.func
def _obj_sleep_state(
  # Model:
  jnt_bodyid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_mode: wp.array[int],
  cam_bodyid: wp.array[int],
  cam_targetbodyid: wp.array[int],
  light_mode: wp.array[int],
  light_bodyid: wp.array[int],
  light_targetbodyid: wp.array[int],
  tendon_treenum: wp.array[int],
  tendon_treeid: wp.array[wp.vec2i],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  body_subtreenum: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
) -> int:
  if objtype == int(ObjType.BODY) or objtype == int(ObjType.XBODY):
    return body_awake_in[worldid, objid]
  if objtype == int(ObjType.JOINT):
    return body_awake_in[worldid, jnt_bodyid[objid]]
  if objtype == int(ObjType.SITE):
    return body_awake_in[worldid, site_bodyid[objid]]
  if objtype == int(ObjType.GEOM):
    return body_awake_in[worldid, geom_bodyid[objid]]
  if objtype == int(ObjType.CAMERA):
    return _camlight_sleep_state(
      body_subtreenum, body_awake_in, worldid, cam_bodyid[objid], cam_targetbodyid[objid], cam_mode[objid]
    )
  if objtype == int(ObjType.LIGHT):
    return _camlight_sleep_state(
      body_subtreenum, body_awake_in, worldid, light_bodyid[objid], light_targetbodyid[objid], light_mode[objid]
    )
  if objtype == int(ObjType.MESH):
    return int(SleepState.STATIC)
  if objtype == int(ObjType.TENDON):
    return _tendon_sleep_state(tendon_treenum, tendon_treeid, tree_awake_in, worldid, objid)
  if objtype == int(ObjType.ACTUATOR):
    trntype = actuator_trntype[objid]
    trnid = actuator_trnid[objid]
    if trntype == int(TrnType.JOINT) or trntype == int(TrnType.JOINTINPARENT):
      return body_awake_in[worldid, jnt_bodyid[trnid[0]]]
    if trntype == int(TrnType.TENDON):
      return _tendon_sleep_state(tendon_treenum, tendon_treeid, tree_awake_in, worldid, trnid[0])
    if trntype == int(TrnType.SLIDERCRANK):
      s1 = body_awake_in[worldid, site_bodyid[trnid[0]]]
      s2 = body_awake_in[worldid, site_bodyid[trnid[1]]]
      return int(SleepState.AWAKE) if (s1 == int(SleepState.AWAKE) or s2 == int(SleepState.AWAKE)) else int(SleepState.ASLEEP)
    if trntype == int(TrnType.SITE):
      s1 = body_awake_in[worldid, site_bodyid[trnid[0]]]
      if trnid[1] == -1:
        return s1
      s2 = body_awake_in[worldid, site_bodyid[trnid[1]]]
      if s1 == int(SleepState.AWAKE) or s2 == int(SleepState.AWAKE):
        return int(SleepState.AWAKE)
      return (
        int(SleepState.ASLEEP) if (s1 == int(SleepState.ASLEEP) or s2 == int(SleepState.ASLEEP)) else int(SleepState.STATIC)
      )
    if trntype == int(TrnType.BODY):
      return body_awake_in[worldid, trnid[0]]
  # ObjType.FLEX and unwrapped TrnType variants (e.g. mjTRN_SO3) default to AWAKE.
  return int(SleepState.AWAKE)


@wp.func
def sensor_sleep_state(
  # Model:
  body_mass: wp.array2d[float],
  body_subtreemass: wp.array2d[float],
  jnt_bodyid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  cam_mode: wp.array[int],
  cam_bodyid: wp.array[int],
  cam_targetbodyid: wp.array[int],
  light_mode: wp.array[int],
  light_bodyid: wp.array[int],
  light_targetbodyid: wp.array[int],
  tendon_treenum: wp.array[int],
  tendon_treeid: wp.array[wp.vec2i],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  sensor_type: wp.array[int],
  sensor_objtype: wp.array[int],
  sensor_objid: wp.array[int],
  sensor_reftype: wp.array[int],
  sensor_refid: wp.array[int],
  body_subtreenum: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  body_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  sensorid: int,
) -> int:
  """Return sensor sleep state (AWAKE or ASLEEP), matching MuJoCo C sensorSleepState."""
  st = sensor_type[sensorid]
  objtype = sensor_objtype[sensorid]
  reftype = sensor_reftype[sensorid]
  objid = sensor_objid[sensorid]
  refid = sensor_refid[sensorid]

  if st == int(SensorType.USER) or st == int(SensorType.RANGEFINDER):
    return int(SleepState.AWAKE)
  if st == int(SensorType.CONTACT) and (objtype == int(ObjType.SITE) or reftype == int(ObjType.SITE)):
    return int(SleepState.AWAKE)
  if st == int(SensorType.TACTILE):
    s_ref = _obj_sleep_state(
      jnt_bodyid,
      geom_bodyid,
      site_bodyid,
      cam_mode,
      cam_bodyid,
      cam_targetbodyid,
      light_mode,
      light_bodyid,
      light_targetbodyid,
      tendon_treenum,
      tendon_treeid,
      actuator_trntype,
      actuator_trnid,
      body_subtreenum,
      tree_awake_in,
      body_awake_in,
      worldid,
      reftype,
      refid,
    )
    return int(SleepState.ASLEEP) if s_ref == int(SleepState.ASLEEP) else int(SleepState.AWAKE)

  use_obj_subtree = (st == int(SensorType.CONTACT) and objtype == int(ObjType.XBODY)) or (
    st == int(SensorType.INSIDESITE) and objtype == int(ObjType.XBODY)
  )
  if (
    not use_obj_subtree
    and st == int(SensorType.INSIDESITE)
    and objtype == int(ObjType.BODY)
    and objid > 0
    and body_mass[worldid % body_mass.shape[0], objid] < MJ_MINVAL
    and body_subtreemass[worldid % body_subtreemass.shape[0], objid] >= MJ_MINVAL
  ):
    use_obj_subtree = True

  if use_obj_subtree:
    s_obj = _subtree_sleep_state(body_subtreenum, body_awake_in, worldid, objid)
  else:
    s_obj = _obj_sleep_state(
      jnt_bodyid,
      geom_bodyid,
      site_bodyid,
      cam_mode,
      cam_bodyid,
      cam_targetbodyid,
      light_mode,
      light_bodyid,
      light_targetbodyid,
      tendon_treenum,
      tendon_treeid,
      actuator_trntype,
      actuator_trnid,
      body_subtreenum,
      tree_awake_in,
      body_awake_in,
      worldid,
      objtype,
      objid,
    )

  if st == int(SensorType.CONTACT) and reftype == int(ObjType.XBODY):
    s_ref = _subtree_sleep_state(body_subtreenum, body_awake_in, worldid, refid)
  else:
    s_ref = _obj_sleep_state(
      jnt_bodyid,
      geom_bodyid,
      site_bodyid,
      cam_mode,
      cam_bodyid,
      cam_targetbodyid,
      light_mode,
      light_bodyid,
      light_targetbodyid,
      tendon_treenum,
      tendon_treeid,
      actuator_trntype,
      actuator_trnid,
      body_subtreenum,
      tree_awake_in,
      body_awake_in,
      worldid,
      reftype,
      refid,
    )

  if objtype == int(ObjType.UNKNOWN) and reftype == int(ObjType.UNKNOWN):
    return int(SleepState.AWAKE)
  if objtype == int(ObjType.UNKNOWN):
    return int(SleepState.ASLEEP) if s_ref == int(SleepState.ASLEEP) else int(SleepState.AWAKE)
  if reftype == int(ObjType.UNKNOWN):
    return int(SleepState.ASLEEP) if s_obj == int(SleepState.ASLEEP) else int(SleepState.AWAKE)
  if s_obj == int(SleepState.AWAKE) or s_ref == int(SleepState.AWAKE):
    return int(SleepState.AWAKE)
  return int(SleepState.ASLEEP)
