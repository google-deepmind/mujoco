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

from typing import Any, Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src.types import ConstraintType
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EqType
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepPolicy
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import tile_sync

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})


@wp.func
def _dsu_find(parent: wp.array2d[int], worldid: int, tree: int):
  """Find a root while shortening its strictly decreasing parent path."""
  current = tree
  while True:
    parent_current = parent[worldid, current]
    if parent_current == current:
      return current
    grandparent = parent[worldid, parent_current]
    if grandparent < parent_current:
      wp.atomic_min(parent, worldid, current, grandparent)  # kernel_analyzer: ignore[atomic]
    current = parent_current
  return current


@wp.func
def _dsu_activate(worldid: int, tree: int, tree_island_out: wp.array2d[int]):
  if tree >= 0:
    wp.atomic_max(tree_island_out, worldid, tree, 0)  # kernel_analyzer: ignore[atomic]


@wp.func
def dsu_union(parent: wp.array2d[int], worldid: int, tree0: int, tree1: int, tree_island_out: wp.array2d[int]):
  """Activate endpoints and atomically hook the higher root to the lower root."""
  if tree0 < 0:
    tree0 = tree1
    tree1 = -1
  if tree0 < 0:
    return
  _dsu_activate(worldid, tree0, tree_island_out)
  if tree1 < 0:
    return
  _dsu_activate(worldid, tree1, tree_island_out)

  while True:
    root0 = _dsu_find(parent, worldid, tree0)
    root1 = _dsu_find(parent, worldid, tree1)
    if root0 == root1:
      return
    low_root = wp.min(root0, root1)
    high_root = wp.max(root0, root1)
    previous = wp.atomic_cas(parent, worldid, high_root, high_root, low_root)  # kernel_analyzer: ignore[atomic]
    if previous == high_root:
      return


@wp.func
def _union_tendon_trees(
  # Model:
  opt_enableflags: int,
  dof_treeid: wp.array[int],
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  tenid: int,
  activate: bool,
  # Data out:
  tree_island_out: wp.array2d[int],
  # Out:
  island_parent_out: wp.array2d[int],
):
  start = ten_J_rowadr[tenid]
  end = start + ten_J_rownnz[tenid]
  sleep_enabled = bool(opt_enableflags & EnableBit.SLEEP)
  tree1 = int(-1)
  for j in range(start, end):
    tree2 = dof_treeid[ten_J_colind[j]]
    if tree2 < 0:
      continue
    if sleep_enabled and tree_awake_in[worldid, tree2] == 0:
      continue
    if tree1 < 0:
      tree1 = tree2
      if activate:
        dsu_union(island_parent_out, worldid, tree1, -1, tree_island_out)
    elif tree1 != tree2:
      dsu_union(island_parent_out, worldid, tree1, tree2, tree_island_out)


@wp.kernel
def _world_can_sleep(
  # Model:
  ntree: int,
  tree_sleep_policy: wp.array2d[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # Data out:
  nisland_out: wp.array[int],
  tree_island_out: wp.array2d[int],
  # Out:
  world_can_sleep_out: wp.array[int],
  any_can_sleep_out: wp.array[int],
):
  """Mark worlds that have at least one awake tree allowed to transition to sleep."""
  worldid = wp.tid()
  policy_id = worldid % tree_sleep_policy.shape[0]
  can_sleep = int(0)
  for t in range(ntree):
    if tree_awake_in[worldid, t] == 1:
      policy = tree_sleep_policy[policy_id, t]
      if policy == SleepPolicy.AUTO or policy == SleepPolicy.AUTO_ALLOWED:
        can_sleep = 1
        break
  world_can_sleep_out[worldid] = can_sleep
  if can_sleep != 0:
    any_can_sleep_out[0] = 1
  elif nisland_out[worldid] != 0:
    nisland_out[worldid] = 0
    for t in range(ntree):
      tree_island_out[worldid, t] = -1


@wp.kernel
def _any_island(
  # Data in:
  nisland_in: wp.array[int],
  # Data out:
  nidof_out: wp.array[int],
  # Out:
  any_island_out: wp.array[int],
):
  """Set any_island_out[0] = 1 if any world has active islands; clear nidof otherwise."""
  worldid = wp.tid()
  if nisland_in[worldid] != 0:
    any_island_out[0] = 1
  else:
    nidof_out[worldid] = 0


@wp.kernel
def _reset_dsu(
  # Data out:
  nisland_out: wp.array[int],
  tree_island_out: wp.array2d[int],
  # Out:
  island_parent_out: wp.array2d[int],
):
  """Reset identity parents and active/output markers in parallel."""
  worldid, treeid = wp.tid()
  island_parent_out[worldid, treeid] = treeid
  tree_island_out[worldid, treeid] = -1
  if treeid == 0:
    nisland_out[worldid] = 0


@wp.func
def is_repeated_fixed_support_efc(
  # Data in:
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  # In:
  worldid: int,
  efcid: int,
) -> bool:
  """Return whether the preceding scalar row has the same fixed tree support."""
  if efcid == 0:
    return False
  return (
    efc_type_in[worldid, efcid - 1] == efc_type_in[worldid, efcid]
    and efc_id_in[worldid, efcid - 1] == efc_id_in[worldid, efcid]
  )


@wp.func
def _flex_contact_bodies(
  # Model:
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
  contact_pos_in: wp.array[wp.vec3],
  contact_geom_in: wp.array[wp.vec2i],
  contact_flex_in: wp.array[wp.vec2i],
  contact_elem_in: wp.array[wp.vec2i],
  contact_vert_in: wp.array[wp.vec2i],
  # In:
  worldid: int,
  conid: int,
) -> Tuple[wp.vec4i, wp.vec4i]:
  """Return the bodies of both sides of a flex contact, -1 padded.

  The rows of a flex contact can vanish (e.g. contact point on a hinge axis), so its trees
  are taken from its bodies, as for its Jacobian, rather than from the values of its rows.
  """
  geom = contact_geom_in[conid]
  flex = contact_flex_in[conid]
  elem = contact_elem_in[conid]
  vert = contact_vert_in[conid]
  pos = contact_pos_in[conid]
  bodies0, _weights0 = support.contact_bodies_and_weights(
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
    pos,
    worldid,
  )
  bodies1, _weights1 = support.contact_bodies_and_weights(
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
    pos,
    worldid,
  )
  return bodies0, bodies1


@cache_kernel
def _flex_island_dsu(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    body_treeid: wp.array[int],
    jnt_bodyid: wp.array[int],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_rod_has_twist: wp.array[bool],
    flex_eff_possible: wp.array[bool],
    flex_restdensity: wp.array[float],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    tree_awake_in: wp.array2d[int],
    # In:
    is_metric: bool,
    sleep_metric_flex: bool,
    world_can_sleep_in: wp.array[int],
    # Data out:
    tree_island_out: wp.array2d[int],
    # Out:
    island_parent_out: wp.array2d[int],
  ):
    """Unions awake dynamic trees of each metric-coupled flex (vertices, nodes, twist joints)."""
    worldid, f = wp.tid()
    if wp.static(enable_sleep):
      if world_can_sleep_in[worldid] == 0:
        return
    if not flex_eff_possible[f] or (flex_dim[f] == 0 and not is_metric and flex_restdensity[f] <= 0.0):
      return
    if nefc_in[worldid] == 0 and not sleep_metric_flex:
      return
    sleep_enabled = (opt_enableflags & types.EnableBit.SLEEP) != 0
    use_interp = flex_interp[f] != 0
    num = flex_nodenum[f] if use_interp else flex_vertnum[f]
    adr = flex_nodeadr[f] if use_interp else flex_vertadr[f]
    tree1 = int(-1)
    for j in range(num):
      b = flex_nodebodyid[adr + j] if use_interp else flex_vertbodyid[adr + j]
      tree2 = body_treeid[b]
      if tree2 < 0 or tree2 == tree1 or (sleep_enabled and tree_awake_in[worldid, tree2] == 0):
        continue
      if tree1 < 0:
        tree1 = tree2
      else:
        dsu_union(island_parent_out, worldid, tree1, tree2, tree_island_out)
    if flex_rod_has_twist[f]:
      eadr = flex_rod_edgeadr[f]
      for e in range(flex_rod_edgenum[f]):
        jnt = flex_rodedge_jnt[eadr + e]
        if jnt < 0:
          continue
        tree2 = body_treeid[jnt_bodyid[jnt]]
        if tree2 < 0 or tree2 == tree1 or (sleep_enabled and tree_awake_in[worldid, tree2] == 0):
          continue
        if tree1 < 0:
          tree1 = tree2
        else:
          dsu_union(island_parent_out, worldid, tree1, tree2, tree_island_out)

  return kernel


@cache_kernel
def _island_dsu_metric_couplings(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nactuator: int,
    ntendon: int,
    opt_disableflags: int,
    opt_enableflags: int,
    body_treeid: wp.array[int],
    dof_treeid: wp.array[int],
    site_bodyid: wp.array[int],
    tendon_actuatorid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    actuator_trntype: wp.array[int],
    actuator_gaintype: wp.array[int],
    actuator_biastype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    # Data in:
    nefc_in: wp.array[int],
    tree_awake_in: wp.array2d[int],
    # In:
    world_can_sleep_in: wp.array[int],
    # Data out:
    tree_island_out: wp.array2d[int],
    # Out:
    island_parent_out: wp.array2d[int],
  ):
    worldid, idx = wp.tid()
    if wp.static(enable_sleep):
      if world_can_sleep_in[worldid] == 0:
        return
    if nefc_in[worldid] == 0:
      return

    if idx < ntendon:
      if support.eff_tendon_possible(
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
        idx,
      ):
        _union_tendon_trees(
          opt_enableflags,
          dof_treeid,
          ten_J_rownnz,
          ten_J_rowadr,
          ten_J_colind,
          tree_awake_in,
          worldid,
          idx,
          False,
          tree_island_out,
          island_parent_out,
        )

    if idx < nactuator:
      if support.eff_actuator_possible(opt_disableflags, actuator_gaintype, actuator_biastype, idx):
        trntype = actuator_trntype[idx]
        trnid = actuator_trnid[idx]
        if trntype == TrnType.TENDON:
          _union_tendon_trees(
            opt_enableflags,
            dof_treeid,
            ten_J_rownnz,
            ten_J_rowadr,
            ten_J_colind,
            tree_awake_in,
            worldid,
            trnid[0],
            False,
            tree_island_out,
            island_parent_out,
          )
        elif trntype == TrnType.SITE or trntype == TrnType.SLIDERCRANK:
          if trnid[1] >= 0:
            tree1 = body_treeid[site_bodyid[trnid[0]]]
            tree2 = body_treeid[site_bodyid[trnid[1]]]
            if tree1 >= 0 and tree2 >= 0 and tree1 != tree2:
              sleep_enabled = bool(opt_enableflags & EnableBit.SLEEP)
              if not sleep_enabled or (tree_awake_in[worldid, tree1] != 0 and tree_awake_in[worldid, tree2] != 0):
                dsu_union(island_parent_out, worldid, tree1, tree2, tree_island_out)

  return kernel


@cache_kernel
def _island_dsu(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    opt_enableflags: int,
    body_treeid: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    dof_treeid: wp.array[int],
    geom_bodyid: wp.array[int],
    site_bodyid: wp.array[int],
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
    eq_type: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_objtype: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    cap_tendonid: wp.array[int],
    is_sparse: bool,
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    tree_awake_in: wp.array2d[int],
    contact_pos_in: wp.array[wp.vec3],
    contact_geom_in: wp.array[wp.vec2i],
    contact_flex_in: wp.array[wp.vec2i],
    contact_elem_in: wp.array[wp.vec2i],
    contact_vert_in: wp.array[wp.vec2i],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    njmax_in: int,
    # In:
    chunk_size: int,
    world_can_sleep_in: wp.array[int],
    # Data out:
    tree_island_out: wp.array2d[int],
    # Out:
    island_parent_out: wp.array2d[int],
  ):
    """Process one chunk of one world's active EFC prefix with one strided CUDA warp.

    Blocks are laid out over (world, chunk) rather than world alone, so resident
    parallelism tracks total constraint capacity instead of batch size. A single world
    with a long prefix fills the device the same way a large batch of short ones does.
    """
    worldid, chunkid, lane = wp.tid()
    if wp.static(enable_sleep):
      if world_can_sleep_in[worldid] == 0:
        return
    sleep_enabled = (opt_enableflags & types.EnableBit.SLEEP) != 0
    chunk_beg = chunkid * chunk_size
    chunk_end = wp.min(chunk_beg + chunk_size, wp.min(njmax_in, nefc_in[worldid]))
    for efcid in range(chunk_beg + lane, chunk_end, wp.block_dim()):
      efc_type = efc_type_in[worldid, efcid]
      efc_id = efc_id_in[worldid, efcid]
      repeated = is_repeated_fixed_support_efc(efc_type_in, efc_id_in, worldid, efcid)
      tree0 = int(-1)
      tree1 = int(-1)
      use_generic = int(0)

      if efc_type == ConstraintType.EQUALITY:
        eq_t = eq_type[efc_id]
        if eq_t == EqType.CONNECT or eq_t == EqType.WELD:
          if repeated:
            continue
          body0 = eq_obj1id[efc_id]
          body1 = eq_obj2id[efc_id]
          if eq_objtype[efc_id] == ObjType.SITE:
            body0 = site_bodyid[body0]
            body1 = site_bodyid[body1]
          tree0 = body_treeid[body0]
          tree1 = body_treeid[body1]
        else:
          use_generic = 1
      elif efc_type == ConstraintType.FRICTION_DOF:
        if repeated:
          continue
        tree0 = dof_treeid[efc_id]
      elif efc_type == ConstraintType.FRICTION_CAPSTAN:
        tenid = cap_tendonid[efc_id]
        if (
          efcid > 0
          and efc_type_in[worldid, efcid - 1] == ConstraintType.FRICTION_CAPSTAN
          and cap_tendonid[efc_id_in[worldid, efcid - 1]] == tenid
        ):
          continue
        _union_tendon_trees(
          opt_enableflags,
          dof_treeid,
          ten_J_rownnz,
          ten_J_rowadr,
          ten_J_colind,
          tree_awake_in,
          worldid,
          tenid,
          True,
          tree_island_out,
          island_parent_out,
        )
        continue
      elif efc_type == ConstraintType.LIMIT_JOINT:
        if repeated:
          continue
        tree0 = dof_treeid[jnt_dofadr[efc_id]]
      elif (
        efc_type == ConstraintType.CONTACT_FRICTIONLESS
        or efc_type == ConstraintType.CONTACT_PYRAMIDAL
        or efc_type == ConstraintType.CONTACT_ELLIPTIC
      ):
        if repeated:
          continue
        geom_pair = contact_geom_in[efc_id]
        if geom_pair[0] >= 0 and geom_pair[1] >= 0:
          tree0 = body_treeid[geom_bodyid[geom_pair[0]]]
          tree1 = body_treeid[geom_bodyid[geom_pair[1]]]
        else:
          # flex: union the trees of the bodies of both sides
          bodies0, bodies1 = _flex_contact_bodies(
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
            contact_pos_in,
            contact_geom_in,
            contact_flex_in,
            contact_elem_in,
            contact_vert_in,
            worldid,
            efc_id,
          )
          first_tree = int(-1)
          for k in range(8):
            body = bodies0[k % 4]
            if k >= 4:
              body = bodies1[k % 4]
            if body < 0:
              continue
            tree = body_treeid[body]
            if tree < 0 or (sleep_enabled and tree_awake_in[worldid, tree] == 0):
              continue
            if first_tree < 0:
              first_tree = tree
              dsu_union(island_parent_out, worldid, tree, -1, tree_island_out)
            elif tree != first_tree:
              dsu_union(island_parent_out, worldid, first_tree, tree, tree_island_out)
          continue
      else:
        use_generic = 1

      if use_generic == 0:
        if sleep_enabled:
          if tree0 >= 0 and tree_awake_in[worldid, tree0] == 0:
            tree0 = -1
          if tree1 >= 0 and tree_awake_in[worldid, tree1] == 0:
            tree1 = -1
        dsu_union(island_parent_out, worldid, tree0, tree1, tree_island_out)
        continue

      first_tree = int(-1)
      count = nv
      rowadr = int(0)
      if is_sparse:
        count = efc_J_rownnz_in[worldid, efcid]
        rowadr = efc_J_rowadr_in[worldid, efcid]

      for index in range(count):
        dof = index
        if is_sparse:
          dof = efc_J_colind_in[worldid, 0, rowadr + index]
        elif efc_J_in[worldid, efcid, dof] == 0.0:
          continue
        tree = dof_treeid[dof]
        if tree < 0 or (sleep_enabled and tree_awake_in[worldid, tree] == 0):
          continue
        if first_tree < 0:
          first_tree = tree
          dsu_union(island_parent_out, worldid, tree, -1, tree_island_out)
        else:
          dsu_union(island_parent_out, worldid, first_tree, tree, tree_island_out)

  return kernel


@cache_kernel
def _finalize_dsu(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    ntree: int,
    # In:
    island_parent_in: wp.array2d[int],
    world_can_sleep_in: wp.array[int],
    # Data out:
    nisland_out: wp.array[int],
    tree_island_out: wp.array2d[int],
  ):
    """Number islands in ascending tree order and propagate labels in one pass.

    Because dsu_union hooks higher roots to lower roots, parent(treeid) <= treeid. Therefore
    by the time the loop visits treeid, its parent has already been visited and assigned its
    final island label in tree_island_out[worldid, parent].
    """
    worldid = wp.tid()
    if wp.static(enable_sleep):
      if world_can_sleep_in[worldid] == 0:
        return
    nisland = int(0)
    for treeid in range(ntree):
      if tree_island_out[worldid, treeid] >= 0:
        parent = island_parent_in[worldid, treeid]
        if parent == treeid:
          tree_island_out[worldid, treeid] = nisland
          nisland += 1
        else:
          tree_island_out[worldid, treeid] = tree_island_out[worldid, parent]
    nisland_out[worldid] = nisland

  return kernel


# Smallest EFC chunk worth its own block, and the resident-block count worth reaching for.
_DSU_MIN_CHUNK = 256
_DSU_TARGET_BLOCKS = 2048


@event_scope
def direct_dsu(m: types.Model, d: types.Data, island_parent: wp.array2d[int], skip_no_sleep: bool = False):
  """Discover islands with EFC-parallel atomic minimum-root hooks.

  `island_parent` is the (nworld, ntree) disjoint-set workspace, owned by the caller.
  """
  # Discovery blocks are laid out over (world, chunk). A batch large enough to occupy the
  # device keeps one block per world, since extra chunks would mostly launch past the
  # active prefix; a small batch with a long prefix is split until there is resident work.
  max_chunks = max(1, -(-d.njmax // _DSU_MIN_CHUNK))
  nchunk = min(max(1, -(-_DSU_TARGET_BLOCKS // d.nworld)), max_chunks)
  chunk_size = -(-d.njmax // nchunk)
  skip_worlds = skip_no_sleep and bool(m.opt.enableflags & EnableBit.SLEEP)
  if skip_worlds:
    world_can_sleep = wp.empty(d.nworld, dtype=int)
    any_can_sleep = wp.zeros(1, dtype=int)
    wp.launch(
      _world_can_sleep,
      dim=d.nworld,
      inputs=[m.ntree, m.tree_sleep_policy, d.tree_awake],
      outputs=[d.nisland, d.tree_island, world_can_sleep, any_can_sleep],
    )
  else:
    world_can_sleep = d.nisland
    any_can_sleep = None

  def _run_dsu():
    wp.launch(
      _reset_dsu,
      dim=(d.nworld, m.ntree),
      inputs=[d.nisland, d.tree_island, island_parent],
    )
    if m.nflex > 0:
      is_metric = m.opt.integrator == types.IntegratorType.DISCRETE
      has_passive = not ((m.opt.disableflags & types.DisableBit.SPRING) and (m.opt.disableflags & types.DisableBit.DAMPER))
      use_pressure = m.has_flex_pressure and not (m.opt.disableflags & types.DisableBit.CONSTRAINT)
      sleep_metric_flex = bool(m.opt.enableflags & types.EnableBit.SLEEP) and ((is_metric and has_passive) or use_pressure)
      wp.launch(
        _flex_island_dsu(skip_worlds),
        dim=(d.nworld, m.nflex),
        inputs=[
          m.opt.enableflags,
          m.body_treeid,
          m.jnt_bodyid,
          m.flex_dim,
          m.flex_interp,
          m.flex_nodeadr,
          m.flex_nodenum,
          m.flex_vertadr,
          m.flex_vertnum,
          m.flex_nodebodyid,
          m.flex_vertbodyid,
          m.flex_rod_has_twist,
          m.flex_eff_possible,
          m.flex_restdensity,
          m.flex_rod_edgeadr,
          m.flex_rod_edgenum,
          m.flex_rodedge_jnt,
          d.nefc,
          d.tree_awake,
          is_metric,
          sleep_metric_flex,
          world_can_sleep,
        ],
        outputs=[d.tree_island, island_parent],
      )

    wp.launch_tiled(
      _island_dsu(skip_worlds),
      dim=(d.nworld, nchunk),
      inputs=[
        m.nv,
        m.opt.enableflags,
        m.body_treeid,
        m.jnt_dofadr,
        m.jnt_bodyid,
        m.dof_treeid,
        m.geom_bodyid,
        m.site_bodyid,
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
        m.eq_type,
        m.eq_obj1id,
        m.eq_obj2id,
        m.eq_objtype,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.cap_tendonid,
        m.is_sparse,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        m.flex_elem_rodedge,
        m.flex_vert_rodelem,
        d.nefc,
        d.flexvert_xpos,
        d.tree_awake,
        d.contact.pos,
        d.contact.geom,
        d.contact.flex,
        d.contact.elem,
        d.contact.vert,
        d.efc.type,
        d.efc.id,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        d.efc.J_colind,
        d.efc.J,
        d.njmax,
        chunk_size,
        world_can_sleep,
        d.tree_island,
        island_parent,
      ],
      block_dim=types.BlockDim.island_dsu,
    )
    if m.opt.integrator == IntegratorType.DISCRETE and (m.has_tendon_stiffness or m.has_tendon_damping or m.has_efm_actuator):
      wp.launch(
        _island_dsu_metric_couplings(skip_worlds),
        dim=(d.nworld, max(m.ntendon, m.nactuator)),
        inputs=[
          m.nactuator,
          m.ntendon,
          m.opt.disableflags,
          m.opt.enableflags,
          m.body_treeid,
          m.dof_treeid,
          m.site_bodyid,
          m.tendon_actuatorid,
          m.ten_J_rownnz,
          m.ten_J_rowadr,
          m.ten_J_colind,
          m.tendon_stiffness,
          m.tendon_stiffnesspoly,
          m.tendon_damping,
          m.tendon_dampingpoly,
          m.actuator_trntype,
          m.actuator_gaintype,
          m.actuator_biastype,
          m.actuator_trnid,
          m.actuator_damping,
          m.actuator_dampingpoly,
          d.nefc,
          d.tree_awake,
          world_can_sleep,
        ],
        outputs=[d.tree_island, island_parent],
      )
    wp.launch(
      _finalize_dsu(skip_worlds),
      dim=d.nworld,
      inputs=[m.ntree, island_parent, world_can_sleep],
      outputs=[d.nisland, d.tree_island],
    )

  if any_can_sleep is not None and m.opt.graph_conditional and wp.get_device().is_cuda:
    wp.capture_if(any_can_sleep, on_true=_run_dsu)
  else:
    _run_dsu()


@wp.kernel
def _zero_island_counts(
  # Data out:
  nisland_out: wp.array[int],
  nidof_out: wp.array[int],
):
  worldid = wp.tid()
  nisland_out[worldid] = 0
  nidof_out[worldid] = 0


@event_scope
def island(m: types.Model, d: types.Data, skip_no_sleep: bool = False):
  """Discover constraint islands."""
  if rows_in_island_order(d):
    # make_constraint found them from the constraints' trees (dense rows have no sparse entries)
    return

  if m.ntree == 0:
    wp.launch(
      _zero_island_counts,
      dim=d.nworld,
      outputs=[d.nisland, d.nidof],
    )
    return

  direct_dsu(m, d, wp.empty((d.nworld, m.ntree), dtype=int), skip_no_sleep=skip_no_sleep)


@wp.kernel
def _island_count_dofs(
  # Model:
  dof_treeid: wp.array[int],
  # Data in:
  nisland_in: wp.array[int],
  tree_island_in: wp.array2d[int],
  # Data out:
  dof_island_out: wp.array2d[int],
  island_nv_out: wp.array2d[int],
):
  worldid, dofid = wp.tid()
  if nisland_in[worldid] == 0:
    return

  island_id = tree_island_in[worldid, dof_treeid[dofid]]
  dof_island_out[worldid, dofid] = island_id
  if island_id >= 0:
    wp.atomic_add(island_nv_out, worldid, island_id, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _island_scan_sizes(
  # Data in:
  nisland_in: wp.array[int],
  island_nv_in: wp.array2d[int],
  # Data out:
  nidof_out: wp.array[int],
  island_idofadr_out: wp.array2d[int],
  island_nefc_out: wp.array2d[int],
  island_iefcadr_out: wp.array2d[int],
):
  worldid = wp.tid()

  nisland = nisland_in[worldid]
  if nisland == 0:
    nidof_out[worldid] = 0
    return

  # Scan DOFs and Constraints
  island_idofadr_out[worldid, 0] = 0
  island_iefcadr_out[worldid, 0] = 0
  for i in range(1, nisland):
    island_idofadr_out[worldid, i] = island_idofadr_out[worldid, i - 1] + island_nv_in[worldid, i - 1]
    island_iefcadr_out[worldid, i] = island_iefcadr_out[worldid, i - 1] + island_nefc_out[worldid, i - 1]

  nidof = island_idofadr_out[worldid, nisland - 1] + island_nv_in[worldid, nisland - 1]
  nidof_out[worldid] = nidof

  # Reset for recount ( island_nv is final after _island_count_dofs and stays put )
  for i in range(nisland):
    island_nefc_out[worldid, i] = 0


@wp.kernel
def _island_map_dofs(
  # Model:
  dof_treeid: wp.array[int],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  # Data in:
  nisland_in: wp.array[int],
  nidof_in: wp.array[int],
  tree_island_in: wp.array2d[int],
  island_idofadr_in: wp.array2d[int],
  # Data out:
  island_dofadr_out: wp.array2d[int],
  map_dof2idof_out: wp.array2d[int],
  map_idof2dof_out: wp.array2d[int],
  # Out:
  idof_islandid_out: wp.array2d[int],
):
  """Map DOFs in ascending global order for deterministic solver inputs.

  A DOF's rank inside its island is fixed by the tree layout: DOFs are contiguous per
  tree and trees are ordered, so the rank is the DOF count of every preceding tree
  carrying the same label. That closed form makes the ascending order reproducible
  without a serial per-world scan.
  """
  worldid, dofid = wp.tid()

  if nisland_in[worldid] == 0:
    map_dof2idof_out[worldid, dofid] = dofid
    map_idof2dof_out[worldid, dofid] = dofid
    return

  tree = dof_treeid[dofid]
  island_id = tree_island_in[worldid, tree]

  local_idx = dofid - tree_dofadr[tree]
  for t in range(tree):
    if tree_island_in[worldid, t] == island_id:
      local_idx += tree_dofnum[t]

  if island_id >= 0:
    idof = island_idofadr_in[worldid, island_id] + local_idx
    idof_islandid_out[worldid, idof] = island_id
    if local_idx == 0:
      island_dofadr_out[worldid, island_id] = dofid
  else:
    idof = nidof_in[worldid] + local_idx

  map_dof2idof_out[worldid, dofid] = idof
  map_idof2dof_out[worldid, idof] = dofid


@wp.kernel
def _island_map_constraints(
  # Data in:
  nefc_in: wp.array[int],
  nisland_in: wp.array[int],
  efc_type_in: wp.array2d[int],
  efc_island_in: wp.array2d[int],
  island_ne_in: wp.array2d[int],
  island_nf_in: wp.array2d[int],
  island_iefcadr_in: wp.array2d[int],
  # In:
  njmax_in: int,
  # Data out:
  island_nefc_out: wp.array2d[int],
  map_efc2iefc_out: wp.array2d[int],
  map_iefc2efc_out: wp.array2d[int],
  # Out:
  iefc_islandid_out: wp.array2d[int],
):
  """Map constraints in ascending EFC order within each MuJoCo category.

  One thread owns one island and keeps its three category counters in registers, so the
  ascending scan stays serial per island (and therefore reproducible) while different
  islands and worlds advance in parallel.
  """
  worldid, islandid = wp.tid()
  if islandid >= nisland_in[worldid]:
    return

  iefcadr = island_iefcadr_in[worldid, islandid]
  fadr = iefcadr + island_ne_in[worldid, islandid]
  oadr = fadr + island_nf_in[worldid, islandid]
  ne_mapped = int(0)
  nf_mapped = int(0)
  nother_mapped = int(0)

  nefc = wp.min(njmax_in, nefc_in[worldid])
  for efcid in range(nefc):
    if efc_island_in[worldid, efcid] == islandid:
      efc_type = efc_type_in[worldid, efcid]

      # 1. Determine absolute index ic based on category
      if efc_type == ConstraintType.EQUALITY:
        ic = iefcadr + ne_mapped
        ne_mapped += 1
      elif (
        efc_type == ConstraintType.FRICTION_DOF
        or efc_type == ConstraintType.FRICTION_TENDON
        or efc_type == ConstraintType.FRICTION_CAPSTAN
      ):
        ic = fadr + nf_mapped
        nf_mapped += 1
      else:
        ic = oadr + nother_mapped
        nother_mapped += 1

      # 2. Store mappings
      map_efc2iefc_out[worldid, efcid] = ic
      map_iefc2efc_out[worldid, ic] = efcid
      iefc_islandid_out[worldid, ic] = islandid

  # 3. Reconstruct d.island_nefc from the three category counts
  island_nefc_out[worldid, islandid] = ne_mapped + nf_mapped + nother_mapped


@wp.kernel
def _island_count_constraints(
  # Model:
  nv: int,
  body_treeid: wp.array[int],
  jnt_dofadr: wp.array[int],
  jnt_bodyid: wp.array[int],
  dof_treeid: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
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
  eq_type: wp.array[int],
  eq_obj1id: wp.array[int],
  eq_obj2id: wp.array[int],
  eq_objtype: wp.array[int],
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  cap_tendonid: wp.array[int],
  is_sparse: bool,
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  flex_elem_rodedge: wp.array[wp.vec2i],
  flex_vert_rodelem: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  nisland_in: wp.array[int],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  contact_pos_in: wp.array[wp.vec3],
  contact_geom_in: wp.array[wp.vec2i],
  contact_flex_in: wp.array[wp.vec2i],
  contact_elem_in: wp.array[wp.vec2i],
  contact_vert_in: wp.array[wp.vec2i],
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  tree_island_in: wp.array2d[int],
  njmax_in: int,
  # Data out:
  efc_island_out: wp.array2d[int],
  island_nefc_out: wp.array2d[int],
  island_ne_out: wp.array2d[int],
  island_nf_out: wp.array2d[int],
):
  """Compute the first non-negative tree for each constraint and count constraints per island."""
  worldid, efcid = wp.tid()

  if nisland_in[worldid] == 0 or efcid >= wp.min(njmax_in, nefc_in[worldid]):
    return

  efc_type = efc_type_in[worldid, efcid]
  efc_id = efc_id_in[worldid, efcid]

  tree = int(-1)
  use_generic = int(0)

  # equality (connect/weld)
  if efc_type == ConstraintType.EQUALITY:
    eq_t = eq_type[efc_id]

    if eq_t == EqType.CONNECT or eq_t == EqType.WELD:
      b1 = eq_obj1id[efc_id]
      b2 = eq_obj2id[efc_id]

      if eq_objtype[efc_id] == ObjType.SITE:
        b1 = site_bodyid[b1]
        b2 = site_bodyid[b2]

      t1 = body_treeid[b1]
      t2 = body_treeid[b2]
      if t1 >= 0:
        tree = t1
      else:
        tree = t2
    else:
      # JOINT, TENDON, FLEX: generic scan
      use_generic = 1

  # joint friction
  elif efc_type == ConstraintType.FRICTION_DOF:
    tree = dof_treeid[efc_id]

  # capstan friction: first awake tree
  elif efc_type == ConstraintType.FRICTION_CAPSTAN:
    tenid = cap_tendonid[efc_id]
    start = ten_J_rowadr[tenid]
    end = start + ten_J_rownnz[tenid]
    for j in range(start, end):
      t = dof_treeid[ten_J_colind[j]]
      if t >= 0:
        if tree_island_in[worldid, t] >= 0:
          tree = t
          break

  # joint limit
  elif efc_type == ConstraintType.LIMIT_JOINT:
    tree = dof_treeid[jnt_dofadr[efc_id]]

  # contact
  elif (
    efc_type == ConstraintType.CONTACT_FRICTIONLESS
    or efc_type == ConstraintType.CONTACT_PYRAMIDAL
    or efc_type == ConstraintType.CONTACT_ELLIPTIC
  ):
    geom_pair = contact_geom_in[efc_id]
    g1 = geom_pair[0]
    g2 = geom_pair[1]

    if g1 >= 0 and g2 >= 0:
      t1 = body_treeid[geom_bodyid[g1]]
      t2 = body_treeid[geom_bodyid[g2]]
      if t1 >= 0:
        tree = t1
      else:
        tree = t2
    else:
      # flex: first tree of the bodies of both sides
      bodies0, bodies1 = _flex_contact_bodies(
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
        contact_pos_in,
        contact_geom_in,
        contact_flex_in,
        contact_elem_in,
        contact_vert_in,
        worldid,
        efc_id,
      )
      for k in range(8):
        body = bodies0[k % 4]
        if k >= 4:
          body = bodies1[k % 4]
        if body >= 0:
          t = body_treeid[body]
          if t >= 0:
            tree = t
            break

  else:
    # generic: scan Jacobian row
    use_generic = 1

  if use_generic:
    count = nv
    rowadr = 0
    if is_sparse:
      count = efc_J_rownnz_in[worldid, efcid]
      rowadr = efc_J_rowadr_in[worldid, efcid]

    for i in range(count):
      dof = i
      if is_sparse:
        sparseid = rowadr + i
        dof = efc_J_colind_in[worldid, 0, sparseid]
      else:
        J_val = efc_J_in[worldid, efcid, dof]
        if J_val == 0.0:
          continue

      t = dof_treeid[dof]
      if t >= 0:
        tree = t
        break

  if tree < 0:
    efc_island_out[worldid, efcid] = -1
    return
  island_id = tree_island_in[worldid, tree]
  efc_island_out[worldid, efcid] = island_id

  if island_id >= 0:
    wp.atomic_add(island_nefc_out, worldid, island_id, 1)  # kernel_analyzer: ignore[atomic]

    if efc_type == ConstraintType.EQUALITY:
      wp.atomic_add(island_ne_out, worldid, island_id, 1)  # kernel_analyzer: ignore[atomic]
    elif (
      efc_type == ConstraintType.FRICTION_DOF
      or efc_type == ConstraintType.FRICTION_TENDON
      or efc_type == ConstraintType.FRICTION_CAPSTAN
    ):
      wp.atomic_add(island_nf_out, worldid, island_id, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _init_island_arrays(
  # Model:
  nv: int,
  # Data out:
  nidof_out: wp.array[int],
  island_dofadr_out: wp.array2d[int],
  island_idofadr_out: wp.array2d[int],
  island_nv_out: wp.array2d[int],
  island_nefc_out: wp.array2d[int],
  island_ne_out: wp.array2d[int],
  island_nf_out: wp.array2d[int],
  island_iefcadr_out: wp.array2d[int],
):
  worldid, islandid = wp.tid()
  island_dofadr_out[worldid, islandid] = nv
  island_nv_out[worldid, islandid] = 0
  island_nefc_out[worldid, islandid] = 0
  island_ne_out[worldid, islandid] = 0
  island_nf_out[worldid, islandid] = 0
  island_idofadr_out[worldid, islandid] = 0
  island_iefcadr_out[worldid, islandid] = 0
  if islandid == 0:
    nidof_out[worldid] = 0


@wp.kernel
def _init_dof_arrays(
  # Data out:
  dof_island_out: wp.array2d[int],
  map_dof2idof_out: wp.array2d[int],
  map_idof2dof_out: wp.array2d[int],
  # Out:
  idof_islandid_out: wp.array2d[int],
):
  worldid, dofid = wp.tid()
  dof_island_out[worldid, dofid] = -1
  map_dof2idof_out[worldid, dofid] = 0
  map_idof2dof_out[worldid, dofid] = 0
  idof_islandid_out[worldid, dofid] = -1


@wp.kernel
def _init_efc_arrays(
  # Data out:
  efc_island_out: wp.array2d[int],
  map_efc2iefc_out: wp.array2d[int],
  map_iefc2efc_out: wp.array2d[int],
  # Out:
  iefc_islandid_out: wp.array2d[int],
):
  worldid, efcid = wp.tid()
  efc_island_out[worldid, efcid] = -1
  map_efc2iefc_out[worldid, efcid] = 0
  map_iefc2efc_out[worldid, efcid] = 0
  iefc_islandid_out[worldid, efcid] = -1


def _compute_island_mapping_body(m: types.Model, d: types.Data):
  wp.launch(
    _init_island_arrays,
    dim=(d.nworld, m.ntree),
    inputs=[m.nv],
    outputs=[
      d.nidof,
      d.island_dofadr,
      d.island_idofadr,
      d.island_nv,
      d.island_nefc,
      d.island_ne,
      d.island_nf,
      d.island_iefcadr,
    ],
  )
  wp.launch(
    _init_dof_arrays,
    dim=(d.nworld, m.nv),
    inputs=[],
    outputs=[d.dof_island, d.map_dof2idof, d.map_idof2dof, d.dof_islandid],
  )
  wp.launch(
    _init_efc_arrays,
    dim=(d.nworld, d.njmax),
    inputs=[],
    outputs=[d.efc.island, d.map_efc2iefc, d.map_iefc2efc, d.efc_islandid],
  )

  # Count DOFs per island
  wp.launch(
    _island_count_dofs,
    dim=(d.nworld, m.nv),
    inputs=[m.dof_treeid, d.nisland, d.tree_island],
    outputs=[d.dof_island, d.island_nv],
  )

  # Count Constraints per island
  wp.launch(
    _island_count_constraints,
    dim=(d.nworld, d.njmax),
    inputs=[
      m.nv,
      m.body_treeid,
      m.jnt_dofadr,
      m.jnt_bodyid,
      m.dof_treeid,
      m.geom_bodyid,
      m.site_bodyid,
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
      m.eq_type,
      m.eq_obj1id,
      m.eq_obj2id,
      m.eq_objtype,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.cap_tendonid,
      m.is_sparse,
      m.flex_rod_has_twist,
      m.flex_rod_edgeadr,
      m.flex_rod_edgenum,
      m.flex_rodedge_jnt,
      m.flex_elem_rodedge,
      m.flex_vert_rodelem,
      d.nefc,
      d.nisland,
      d.flexvert_xpos,
      d.contact.pos,
      d.contact.geom,
      d.contact.flex,
      d.contact.elem,
      d.contact.vert,
      d.efc.type,
      d.efc.id,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.tree_island,
      d.njmax,
    ],
    outputs=[d.efc.island, d.island_nefc, d.island_ne, d.island_nf],
  )

  # 3. Scan sizes and reset counters for mapping
  wp.launch(
    _island_scan_sizes,
    dim=d.nworld,
    inputs=[d.nisland, d.island_nv],
    outputs=[d.nidof, d.island_idofadr, d.island_nefc, d.island_iefcadr],
  )

  # 4. Map DOFs
  wp.launch(
    _island_map_dofs,
    dim=(d.nworld, m.nv),
    inputs=[m.dof_treeid, m.tree_dofadr, m.tree_dofnum, d.nisland, d.nidof, d.tree_island, d.island_idofadr],
    outputs=[d.island_dofadr, d.map_dof2idof, d.map_idof2dof, d.dof_islandid],
  )

  # 5. Map Constraints
  wp.launch(
    _island_map_constraints,
    dim=(d.nworld, m.ntree),
    inputs=[d.nefc, d.nisland, d.efc.type, d.efc.island, d.island_ne, d.island_nf, d.island_iefcadr, d.njmax],
    outputs=[d.island_nefc, d.map_efc2iefc, d.map_iefc2efc, d.efc_islandid],
  )


@event_scope
def compute_island_mapping(m: types.Model, d: types.Data):
  """Compute DOF/constraint island mappings after island discovery.

  Populates d.dof_island, d.efc.island, d.island_idofadr, d.island_dofadr,
  d.island_nv, d.island_nefc, d.island_ne, d.island_nf, d.island_iefcadr,
  d.nidof, d.map_dof2idof, d.map_idof2dof, d.dof_islandid, d.map_efc2iefc,
  d.map_iefc2efc, d.efc_islandid.

  Args:
    m: Model.
    d: Data.
  """
  # make_constraint's island layout wrote the mappings with the rows
  if rows_in_island_order(d):
    return

  # Ensure dof_islandid / efc_islandid are allocated at the right shape
  if d.dof_islandid.shape[1] != m.nv:
    d.dof_islandid = wp.empty((d.nworld, m.nv), dtype=int)
  if d.efc_islandid.shape[1] != d.njmax:
    d.efc_islandid = wp.empty((d.nworld, d.njmax), dtype=int)
  if d.island_idofadr.shape[1] != m.ntree:
    d.island_idofadr = wp.empty((d.nworld, m.ntree), dtype=int)

  if m.opt.graph_conditional and wp.get_device().is_cuda:
    any_island = wp.zeros(1, dtype=int)
    wp.launch(
      _any_island,
      dim=d.nworld,
      inputs=[d.nisland],
      outputs=[d.nidof, any_island],
    )
    wp.capture_if(any_island, on_true=_compute_island_mapping_body, m=m, d=d)
    return

  _compute_island_mapping_body(m, d)


# island order: an island's rows are contiguous, other rows then contacts (the solver classifies
# rows by type)
# trees, islands or groups a block of the layout kernels holds in shared memory at a time
SCAN_CHUNK = 1024
# threads of a block of the layout kernels, which serves a world
LAYOUT_BLOCK_DIM = 64


def layout_block_dim(m: types.Model) -> int:
  """Whole warps of trees, up to LAYOUT_BLOCK_DIM: the layout's passes are bound by its barriers."""
  return min(LAYOUT_BLOCK_DIM, -(-m.ntree // 32) * 32)


ROW_CLASSES = 2
ROW_OTHER = 0
ROW_CONTACT = 1
# an island's record in island_cursor (a 32-byte sector): the next row of each class, its dense
# width, and its group's dense block
ROW_RECORD = 8
ROW_DENSE = ROW_CLASSES
ROW_DENSE_BASE = ROW_CLASSES + 1
ROW_DENSE_ROW0 = ROW_CLASSES + 2

# groups of up to dense_width(m) DOFs keep their rows as a dense block of efc.J, without sparse
# row fields (io._island_dense_rows reads them); a test switch
_DENSE = True
# groups: runs of consecutive islands of up to MERGE_NV DOFs; a test switch
_MERGE = True
MERGE_NV = 32
# models of up to MIN_NV DOFs are the world solver's problem: it factors their Hessian as one tile
MIN_NV = types.H_ONE_TILE_MAX
# models of more DOFs keep the world solver: an island of hundreds of DOFs is solved by one block,
# far slower than the world solver's factorization over many blocks
MAX_NV = 256
# models with a tree wider than one tile keep the world solver: that tree always takes the
# single-block blocked Cholesky path in the island megakernel
MAX_TREE_NV = types.H_ONE_TILE_MAX


@wp.func
def dense_stride(n: int) -> int:
  """Entries a dense row of n DOFs takes in its block: n padded to 4 (aligned vector loads)."""
  return (n + 3) // 4 * 4


@wp.func
def dense_set(
  # In:
  worldid: int,
  srow: int,
  k: int,
  dofid: int,
  value: float,
  dof_densecol_in: wp.array2d[int],
  # Out:
  dense_J_out: wp.array3d[float],
):
  """Value of row k of a constraint's dense rows at a DOF's column (srow < 0: sparse).

  srow packs the rows' address in efc.J and their length n (address * 64 + n, see rows_island).
  """
  if srow >= 0:
    n = srow & 63  # the rows' stride
    col = dof_densecol_in[worldid, dofid]
    # a sleeping tree's DOFs are in no island: they have no column
    if col >= 0:
      dense_J_out[worldid, 0, (srow >> 6) + k * n + col] = value


def create_groups(nworld: int, ntree: int, nv: int, njmax: int, width: int) -> types.IslandGroups:
  """Group buffers for these sizes (width: of the dense rows, see dense_width)."""
  shape = (nworld, ntree)
  return types.IslandGroups(
    nworld=nworld,
    ntree=ntree,
    nv=nv,
    njmax=njmax,
    width=width,
    ngroup=wp.empty(nworld, dtype=int),
    island_group=wp.empty(shape, dtype=int),
    group_idofadr=wp.empty(shape, dtype=int),
    group_nv=wp.empty(shape, dtype=int),
    group_nefc=wp.empty(shape, dtype=int),
    group_iefcadr=wp.empty(shape, dtype=int),
    group_island0=wp.empty(shape, dtype=int),
    group_nisland=wp.empty(shape, dtype=int),
    group_dense=wp.empty(shape, dtype=wp.vec4i),
    group_asleep=wp.empty(shape, dtype=bool),
    dof_group=wp.empty((nworld, nv), dtype=int),
    dof_densecol=wp.empty((nworld, nv), dtype=int),
    efc_group=wp.empty((nworld, njmax), dtype=int),
    # per world scratch of _island_world
    tree_iofs=wp.empty(shape, dtype=int),
    # make_constraint's discovery and island layout (allocated once: in a graph capture,
    # allocations and frees are nodes)
    island_parent=wp.empty(shape, dtype=int),
    tree_nrow=wp.empty((nworld, ntree * ROW_CLASSES), dtype=int),
    island_rowadr=wp.empty((nworld, ntree * ROW_CLASSES), dtype=int),
    island_count=wp.empty((nworld, ntree * ROW_CLASSES), dtype=int),
    island_cursor=wp.empty((nworld, ntree * ROW_RECORD), dtype=int),
    tree_group=wp.empty(shape, dtype=int),
    island_acc=wp.empty(shape, dtype=int),
  )


def dense_width(m: types.Model) -> int:
  """Width of the dense rows: the model's largest tree of 17 to 32 DOFs, or 16."""
  return m.island_tree_nv


def rows_in_island_order(d: types.Data) -> bool:
  """Whether make_constraint last wrote d's rows in island order (put_data loads MuJoCo's).

  A host flag: a graph captured from solve alone keeps the solver chosen at capture time.
  """
  return d.island_order


def group_buffers(m: types.Model, d: types.Data) -> types.IslandGroups:
  """D's group buffers (allocated by make_data; again if the model's sizes changed since)."""
  key = (d.nworld, m.ntree, m.nv, d.njmax, dense_width(m))
  buf = d.island_groups
  if (buf.nworld, buf.ntree, buf.nv, buf.njmax, buf.width) != key:
    buf = create_groups(*key)
    d.island_groups = buf
  return buf


# a shared tile's element, without the barrier that tile element assignment ends with
@wp.func_native(snippet="t.data(wp::tile_coord(i)) = v;")
def _tile_set(t: Any, i: int, v: int): ...


@wp.kernel
def island_reset(
  # Data out:
  nisland_out: wp.array[int],
  tree_island_out: wp.array2d[int],
  # Out:
  island_parent_out: wp.array2d[int],
  tree_nrow_out: wp.array2d[int],
):
  """Union-find and row counts before the constraints discover the islands."""
  worldid, treeid = wp.tid()
  island_parent_out[worldid, treeid] = treeid
  tree_island_out[worldid, treeid] = -1
  for c in range(ROW_CLASSES):
    tree_nrow_out[worldid, treeid * ROW_CLASSES + c] = 0
  if treeid == 0:
    nisland_out[worldid] = 0


@wp.func
def _is_root(active: int, parent: int, tree: int) -> int:
  return wp.where(active >= 0 and parent == tree, 1, 0)


@wp.func
def _granted(size: int, need: int, cap: int) -> int:
  return wp.where(need <= cap, size, 0)


@wp.func
def _island_rows_fit(nrow: int, rowadr: int, rowmax: int) -> int:
  """An island's rows below rowmax: nefc overflow drops the rest (its last contacts first)."""
  return wp.min(nrow, wp.max(rowmax - rowadr, 0))


@wp.struct
class _GroupRun:
  """The open group of _island_world's grouping pass."""

  g: int
  nv: int
  nvmax: int
  nefc: int
  nisland: int
  asleep: bool
  idofadr: int
  iefcadr: int


@wp.func
def _group_close(
  # In:
  worldid: int,
  run: _GroupRun,
  # Out:
  group_nv_out: wp.array2d[int],
  group_nefc_out: wp.array2d[int],
  group_nisland_out: wp.array2d[int],
):
  if run.g >= 0:
    group_nv_out[worldid, run.g] = run.nv
    group_nefc_out[worldid, run.g] = run.nefc
    group_nisland_out[worldid, run.g] = run.nisland


@wp.func
def _group_add(
  # In:
  worldid: int,
  run: _GroupRun,
  island: bool,
  islandid: int,
  n: int,
  nrow: int,
  nrow_kept: int,
  asleep: bool,
  merge: bool,
  merge_nv: int,
  wide: int,
  nisland_world: int,
  # Out:
  group_idofadr_out: wp.array2d[int],
  group_nv_out: wp.array2d[int],
  group_nefc_out: wp.array2d[int],
  group_iefcadr_out: wp.array2d[int],
  group_island0_out: wp.array2d[int],
  group_nisland_out: wp.array2d[int],
  group_asleep_out: wp.array2d[bool],
) -> _GroupRun:
  """An island (or a free tree) joins the open group or opens the next one."""
  cap = wp.where(wide > 0 and wp.max(run.nvmax, n) <= wide, wide, merge_nv)
  if run.g >= 0 and merge and run.nv + n <= cap and asleep == run.asleep:
    run.nv += n
    run.nvmax = wp.max(run.nvmax, n)
    run.nefc += nrow_kept
    run.nisland += int(island)
  else:
    _group_close(worldid, run, group_nv_out, group_nefc_out, group_nisland_out)
    run.g += 1
    run.nv = n
    run.nvmax = n
    run.nefc = nrow_kept
    run.nisland = int(island)
    run.asleep = asleep
    group_asleep_out[worldid, run.g] = asleep
    group_idofadr_out[worldid, run.g] = run.idofadr
    group_iefcadr_out[worldid, run.g] = run.iefcadr
    group_island0_out[worldid, run.g] = wp.where(island, islandid, nisland_world)
  run.idofadr += n
  run.iefcadr += nrow
  return run


@cache_kernel
def _island_world(ntree: int, chunk: int):
  # a chunk of trees, islands or groups at a time in shared memory: larger models take more passes
  K = min(ntree, chunk)
  NCH = (ntree + K - 1) // K
  NT = ntree * ROW_CLASSES
  KC = K * ROW_CLASSES

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    max_efc_J_rownnz: int,
    # Data in:
    tree_awake_in: wp.array2d[int],
    njmax_in: int,
    # In:
    tree_nrow_in: wp.array2d[int],
    merge: bool,
    merge_nv: int,
    wide: int,
    free_groups: bool,
    # Data out:
    nisland_out: wp.array[int],
    nidof_out: wp.array[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_rowadr_out: wp.array2d[int],
    efc_J_out: wp.array3d[float],
    efc_island_out: wp.array2d[int],
    tree_island_out: wp.array2d[int],
    dof_island_out: wp.array2d[int],
    island_dofadr_out: wp.array2d[int],
    island_idofadr_out: wp.array2d[int],
    island_nv_out: wp.array2d[int],
    island_nefc_out: wp.array2d[int],
    island_ne_out: wp.array2d[int],
    island_nf_out: wp.array2d[int],
    island_iefcadr_out: wp.array2d[int],
    map_dof2idof_out: wp.array2d[int],
    map_idof2dof_out: wp.array2d[int],
    map_efc2iefc_out: wp.array2d[int],
    map_iefc2efc_out: wp.array2d[int],
    # Out:
    island_parent_out: wp.array2d[int],
    island_rowadr_out: wp.array2d[int],
    island_count_out: wp.array2d[int],
    island_cursor_out: wp.array2d[int],
    tree_iofs_out: wp.array2d[int],
    tree_group_out: wp.array2d[int],
    island_acc_out: wp.array2d[int],
    ngroup_out: wp.array[int],
    island_group_out: wp.array2d[int],
    group_idofadr_out: wp.array2d[int],
    group_nv_out: wp.array2d[int],
    group_nefc_out: wp.array2d[int],
    group_iefcadr_out: wp.array2d[int],
    group_island0_out: wp.array2d[int],
    group_nisland_out: wp.array2d[int],
    group_dense_out: wp.array2d[wp.vec4i],
    group_asleep_out: wp.array2d[bool],
    idof_islandid_out: wp.array2d[int],
    iefc_islandid_out: wp.array2d[int],
    dof_group_out: wp.array2d[int],
    dof_densecol_out: wp.array2d[int],
    efc_group_out: wp.array2d[int],
    efc_nnz_out: wp.array[int],
  ):
    """A world's islands, rows, DOFs and groups (free_groups: also of the trees outside islands)."""
    worldid, lane = wp.tid()
    lanes = wp.block_dim()

    # roots: point every active tree at its component's minimum tree
    for t in range(lane, ntree, lanes):
      if tree_island_out[worldid, t] >= 0:
        # the root is the lowest tree: other lanes compress the same paths
        wp.atomic_min(
          island_parent_out[worldid], t, _dsu_find(island_parent_out, worldid, t)
        )  # kernel_analyzer: ignore[atomic]
    tile_sync()

    # labels: roots numbered in tree order (past the trees, loads are zero: no roots)
    nisland = int(0)
    for c in range(NCH):
      c0 = c * K
      roots = wp.tile_map(
        _is_root,
        wp.tile_load(tree_island_out[worldid], shape=K, offset=c0),
        wp.tile_load(island_parent_out[worldid], shape=K, offset=c0),
        wp.tile_map(wp.add, wp.tile_arange(K, dtype=int), wp.tile_full(K, c0, dtype=int)),
      )
      labels = wp.tile_map(wp.add, wp.tile_scan_exclusive(roots), wp.tile_full(K, nisland, dtype=int))
      wp.tile_store(island_acc_out[worldid], labels, offset=c0)
      nisland += wp.tile_sum(roots)[0]
    tile_sync()
    for t in range(lane, ntree, lanes):
      if tree_island_out[worldid, t] >= 0:
        root = island_parent_out[worldid, t]
        label = island_acc_out[worldid, root]
        tree_island_out[worldid, t] = label
    tile_sync()
    # nefc overflow: one island, whose rows in class order lose the last contacts past njmax as the
    # world solver's do (cutting at an island boundary drops whole islands, limits included)
    nrow_all = int(0)
    for c in range(NCH):
      nrow_all += wp.tile_sum(wp.tile_load(tree_nrow_in[worldid], shape=KC, offset=c * KC))[0]
    if nrow_all > njmax_in and nisland > 1:
      nisland = 1
      for t in range(lane, ntree, lanes):
        if tree_island_out[worldid, t] >= 0:
          tree_island_out[worldid, t] = 0
    if lane == 0:
      nisland_out[worldid] = nisland
    tile_sync()

    # a chunk of islands at a time: their rows and DOFs, their trees' DOF offsets and their groups
    # (consecutive islands of up to merge_nv DOFs that sleep together; up to wide if dense)
    counts = wp.tile_zeros(shape=KC, dtype=int, storage="shared")
    ndof = wp.tile_zeros(shape=K, dtype=int, storage="shared")
    acc = wp.tile_zeros(shape=K, dtype=int, storage="shared")
    tisland = wp.tile_zeros(shape=K, dtype=int, storage="shared")
    tdofnum = wp.tile_zeros(shape=K, dtype=int, storage="shared")
    rowadr = int(0)
    nidof = int(0)
    free = int(0)
    run = _GroupRun()
    run.g = -1
    for lc in range(NCH):
      l0 = lc * K
      wp.tile_assign(counts, wp.tile_zeros(shape=KC, dtype=int))
      wp.tile_assign(ndof, wp.tile_zeros(shape=K, dtype=int))
      wp.tile_assign(acc, wp.tile_zeros(shape=K, dtype=int))
      # every lane takes part in each scatter
      for it in range((NT + lanes - 1) // lanes):
        e = it * lanes + lane
        valid = e < NT
        ec = wp.where(valid, e, 0)
        k = tree_island_out[worldid, ec // ROW_CLASSES] - l0
        valid = valid and k >= 0 and k < K
        pos = wp.where(valid, k * ROW_CLASSES + ec % ROW_CLASSES, 0)
        wp.tile_scatter_add(counts, pos, wp.where(valid, tree_nrow_in[worldid, ec], 0), valid)
      for it in range((ntree + lanes - 1) // lanes):
        t = it * lanes + lane
        valid = t < ntree
        tc = wp.where(valid, t, 0)
        k = tree_island_out[worldid, tc] - l0
        valid = valid and k >= 0 and k < K
        wp.tile_scatter_add(ndof, wp.where(valid, k, 0), wp.where(valid, tree_dofnum[tc], 0), valid)
      wp.tile_store(island_count_out[worldid], counts, offset=l0 * ROW_CLASSES)
      rowscan = wp.tile_map(wp.add, wp.tile_scan_exclusive(counts), wp.tile_full(KC, rowadr, dtype=int))
      wp.tile_store(island_rowadr_out[worldid], rowscan, offset=l0 * ROW_CLASSES)
      wp.tile_store(island_nv_out[worldid], ndof, offset=l0)
      dofscan = wp.tile_map(wp.add, wp.tile_scan_exclusive(ndof), wp.tile_full(K, nidof, dtype=int))
      wp.tile_store(island_idofadr_out[worldid], dofscan, offset=l0)
      rowadr += wp.tile_sum(counts)[0]
      nidof += wp.tile_sum(ndof)[0]
      tile_sync()
      for k in range(lane, wp.min(K, ntree - l0), lanes):
        i = l0 + k
        nefc = counts[k * ROW_CLASSES + ROW_OTHER] + counts[k * ROW_CLASSES + ROW_CONTACT]
        iefcadr = island_rowadr_out[worldid, i * ROW_CLASSES]
        # the equality and friction rows' row kernels count them (rows_island_counted)
        island_ne_out[worldid, i] = 0
        island_nf_out[worldid, i] = 0
        island_nefc_out[worldid, i] = _island_rows_fit(nefc, iefcadr, njmax_in)
        island_iefcadr_out[worldid, i] = iefcadr
        # each class's rows start where the class before ends
        cursor = iefcadr
        for c in range(ROW_CLASSES):
          island_cursor_out[worldid, i * ROW_RECORD + c] = cursor
          cursor += counts[k * ROW_CLASSES + c]
        # the first DOF of each island is set per DOF
        island_dofadr_out[worldid, i] = nv
      # the serial passes read and write shared memory and registers: global writes followed by
      # reads would each wait for a round trip
      for tc in range(NCH):
        t0 = tc * K
        wp.tile_assign(tisland, wp.tile_load(tree_island_out[worldid], shape=K, offset=t0))
        wp.tile_assign(tdofnum, wp.tile_load(tree_dofnum, shape=K, offset=t0))
        if lane == 0:
          # each tree's DOF offset in its island, or among the free trees
          for kt in range(wp.min(K, ntree - t0)):
            k = tisland[kt] - l0
            n = tdofnum[kt]
            if k >= 0 and k < K:
              a = acc[k]
              tree_iofs_out[worldid, t0 + kt] = a
              _tile_set(acc, k, a + n)
            elif lc == 0 and tisland[kt] < 0:
              tree_iofs_out[worldid, t0 + kt] = free
              tree_group_out[worldid, t0 + kt] = -1
              free += n
        tile_sync()
      if lane == 0:
        for k in range(wp.min(K, nisland - l0)):
          i = l0 + k
          nrow = counts[k * ROW_CLASSES + ROW_OTHER] + counts[k * ROW_CLASSES + ROW_CONTACT]
          # an island is awake: sleeping trees are in none
          run = _group_add(
            worldid,
            run,
            True,
            i,
            ndof[k],
            nrow,
            _island_rows_fit(nrow, run.iefcadr, njmax_in),
            False,
            merge,
            merge_nv,
            wide,
            nisland,
            group_idofadr_out,
            group_nv_out,
            group_nefc_out,
            group_iefcadr_out,
            group_island0_out,
            group_nisland_out,
            group_asleep_out,
          )
          island_group_out[worldid, i] = run.g
      tile_sync()
    nrows = wp.min(rowadr, njmax_in)
    if lane == 0:
      nidof_out[worldid] = nidof
    # then the free trees
    if free_groups:
      for tc in range(NCH):
        t0 = tc * K
        wp.tile_assign(tisland, wp.tile_load(tree_island_out[worldid], shape=K, offset=t0))
        wp.tile_assign(tdofnum, wp.tile_load(tree_dofnum, shape=K, offset=t0))
        if lane == 0:
          for kt in range(wp.min(K, ntree - t0)):
            if tisland[kt] < 0:
              t = t0 + kt
              asleep = bool(False)
              if tree_awake_in:
                asleep = tree_awake_in[worldid, t] == 0
              run = _group_add(
                worldid,
                run,
                False,
                0,
                tdofnum[kt],
                0,
                0,
                asleep,
                merge,
                merge_nv,
                wide,
                nisland,
                group_idofadr_out,
                group_nv_out,
                group_nefc_out,
                group_iefcadr_out,
                group_island0_out,
                group_nisland_out,
                group_asleep_out,
              )
              tree_group_out[worldid, t] = run.g
        tile_sync()
    if lane == 0:
      _group_close(worldid, run, group_nv_out, group_nefc_out, group_nisland_out)
      ngroup_out[worldid] = run.g + 1
    tile_sync()
    ngroup = ngroup_out[worldid]
    # the tiled kernels read all ntree entries
    for k in range(ngroup + lane, ntree, lanes):
      group_nv_out[worldid, k] = 0
      group_nefc_out[worldid, k] = 0
      group_idofadr_out[worldid, k] = 0
      group_iefcadr_out[worldid, k] = 0
      group_asleep_out[worldid, k] = False
    for i in range(nisland + lane, ntree, lanes):
      island_group_out[worldid, i] = -1

    # dense row blocks, ahead of the sparse rows from the world's first 16-byte boundary in efc.J. A
    # group's sparse rows take at most nrow * min(nv + the sleeping DOFs, max_efc_J_rownnz)
    # nonzeros: blocks are granted while they fit beside that bound for the rows that stay sparse,
    # so a world whose rows fit sparse fits; the granted blocks are the first candidates
    dsize = acc
    dbase = tdofnum
    dgrow = ndof
    dext = tisland
    # a dense row's address and stride are packed into an int (rows_island)
    cap = wp.min(efc_J_out.shape[2], wp.static(1 << 25))
    # a row's nonzeros are on its group's DOFs and the sleeping trees' (which are in no island)
    nv_asleep = int(0)
    if tree_awake_in:
      for t in range(lane, ntree, lanes):
        if tree_awake_in[worldid, t] == 0:
          nv_asleep += tree_dofnum[t]
      nv_asleep = wp.tile_reduce(wp.add, wp.tile(nv_asleep))[0]
    # summed wide and saturated: rows times nonzeros can pass the int range in large worlds
    bound = wp.int64(0)
    for i in range(lane, ngroup, lanes):
      rownnz = wp.min(group_nv_out[worldid, i] + nv_asleep, max_efc_J_rownnz)
      bound += wp.int64(group_nefc_out[worldid, i]) * wp.int64(rownnz)
    bound = wp.tile_reduce(wp.add, wp.tile(bound))[0]
    sparse = int(wp.min(bound, wp.int64(cap) + wp.int64(1)))
    dadr0 = (4 - (worldid % 4) * (efc_J_out.shape[2] % 4) % 4) % 4
    dadr = dadr0
    need = dadr + sparse
    for gc in range(NCH):
      g0 = gc * K
      wp.tile_assign(dsize, wp.tile_zeros(shape=K, dtype=int))
      wp.tile_assign(dext, wp.tile_zeros(shape=K, dtype=int))
      for k in range(lane, wp.min(K, ngroup - g0), lanes):
        i = g0 + k
        n = group_nv_out[worldid, i]
        if n <= wide and group_nisland_out[worldid, i] > 0:
          nrow = group_nefc_out[worldid, i]
          _tile_set(dsize, k, nrow * dense_stride(n))
          rownnz = wp.min(n + nv_asleep, max_efc_J_rownnz)
          _tile_set(dext, k, nrow * wp.max(0, dense_stride(n) - rownnz))
      tile_sync()
      wp.tile_assign(dbase, wp.tile_map(wp.add, wp.tile_scan_exclusive(dsize), wp.tile_full(K, dadr, dtype=int)))
      wp.tile_assign(dgrow, wp.tile_map(wp.add, wp.tile_scan_inclusive(dext), wp.tile_full(K, need, dtype=int)))
      tile_sync()
      for k in range(lane, wp.min(K, ntree - g0), lanes):
        i = g0 + k
        block = wp.vec4i(0)
        if i < ngroup and dsize[k] > 0 and dgrow[k] <= cap:
          block = wp.vec4i(group_nv_out[worldid, i], dbase[k], group_nefc_out[worldid, i], group_iefcadr_out[worldid, i])
        group_dense_out[worldid, i] = block
      dadr += wp.tile_sum(wp.tile_map(_granted, dsize, dgrow, wp.tile_full(K, cap, dtype=int)))[0]
      need += wp.tile_sum(dext)[0]
      tile_sync()
    if lane == 0:
      # the sparse rows' nonzeros follow the dense blocks (from 0 without any)
      efc_nnz_out[worldid] = wp.where(dadr > dadr0, wp.min(dadr, efc_J_out.shape[2]), 0)
    for i in range(lane, nisland, lanes):
      block = group_dense_out[worldid, island_group_out[worldid, i]]
      island_cursor_out[worldid, i * ROW_RECORD + ROW_DENSE] = block[0]
      island_cursor_out[worldid, i * ROW_RECORD + ROW_DENSE_BASE] = block[1]
      island_cursor_out[worldid, i * ROW_RECORD + ROW_DENSE_ROW0] = block[3]
    tile_sync()

    # zero dense rows but contacts' (written whole), here rather than a row a thread: coalesced
    for i in range(nisland):
      blk = group_dense_out[worldid, island_group_out[worldid, i]]
      if blk[0] > 0:
        r0 = island_iefcadr_out[worldid, i]
        base = i * ROW_CLASSES
        rc = r0 + island_count_out[worldid, base + ROW_OTHER]
        stride = dense_stride(blk[0])
        start = blk[1] + (r0 - blk[3]) * stride
        for k in range(start + lane, start + (wp.min(rc, njmax_in) - r0) * stride, lanes):
          efc_J_out[worldid, 0, k] = 0.0
        # dense rows have no sparse entries (the row kernels leave them to this)
        re = wp.min(rc + island_count_out[worldid, base + ROW_CONTACT], njmax_in)
        for r in range(r0 + lane, re, lanes):
          efc_J_rownnz_out[worldid, r] = 0
          efc_J_rowadr_out[worldid, r] = 0

    # a DOF's island, island-ordered index (islands in order, DOFs ascending), group and column
    nidof = nidof_out[worldid]
    for dofid in range(lane, nv, lanes):
      tree = dof_treeid[dofid]
      islandid = tree_island_out[worldid, tree]
      local = tree_iofs_out[worldid, tree] + dofid - tree_dofadr[tree]
      g = int(-1)
      col = int(-1)
      if islandid >= 0:
        idof = island_idofadr_out[worldid, islandid] + local
        if local == 0:
          island_dofadr_out[worldid, islandid] = dofid
        g = island_group_out[worldid, islandid]
        col = idof - group_idofadr_out[worldid, g]
      else:
        idof = nidof + local
        g = tree_group_out[worldid, tree]
      dof_island_out[worldid, dofid] = islandid
      map_dof2idof_out[worldid, dofid] = idof
      map_idof2dof_out[worldid, idof] = dofid
      idof_islandid_out[worldid, idof] = islandid
      dof_group_out[worldid, dofid] = g
      dof_densecol_out[worldid, dofid] = col

    # rows in island order, a chunk of islands at a time: identity maps, each row's island and
    # group
    # acc is free again
    iefc = acc
    for lc in range(NCH):
      l0 = lc * K
      if l0 < nisland:
        wp.tile_assign(iefc, wp.tile_load(island_iefcadr_out[worldid], shape=K, offset=l0))
        tile_sync()
        nk = wp.min(K, nisland - l0)
        rend = nrows
        if l0 + K < nisland:
          rend = wp.min(island_iefcadr_out[worldid, l0 + K], nrows)
        for r in range(wp.min(iefc[0], nrows) + lane, rend, lanes):
          lo = int(0)
          hi = nk
          while hi - lo > 1:
            mid = (lo + hi) // 2
            if iefc[mid] <= r:
              lo = mid
            else:
              hi = mid
          i = l0 + lo
          g = island_group_out[worldid, i]
          efc_island_out[worldid, r] = i
          map_efc2iefc_out[worldid, r] = r
          map_iefc2efc_out[worldid, r] = r
          iefc_islandid_out[worldid, r] = i
          efc_group_out[worldid, r] = g
        tile_sync()

  return kernel


def island_layout(
  m: types.Model,
  d: types.Data,
  island_parent: wp.array2d[int],
  tree_nrow: wp.array2d[int],
  island_rowadr: wp.array2d[int],
  island_cursor: wp.array2d[int],
  efc_nnz: wp.array[int],
) -> types.IslandGroups:
  """Islands, their row layout, DOF maps and groups, after the constraints discovered them."""
  # smooth imports this module
  from mujoco.mjx.third_party.mujoco_warp._src import smooth

  buf = group_buffers(m, d)
  wp.launch_tiled(
    _island_world(m.ntree, SCAN_CHUNK),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.dof_treeid,
      m.tree_dofadr,
      m.tree_dofnum,
      m.max_efc_J_rownnz,
      d.tree_awake if m.opt.enableflags & types.EnableBit.SLEEP else None,
      d.njmax,
      tree_nrow,
      _MERGE,
      MERGE_NV,
      dense_width(m) if _DENSE else 0,
      # without qacc_smooth, the island solver solves the free trees
      smooth.skip_qacc_smooth(m, d),
    ],
    outputs=[
      d.nisland,
      d.nidof,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J,
      d.efc.island,
      d.tree_island,
      d.dof_island,
      d.island_dofadr,
      d.island_idofadr,
      d.island_nv,
      d.island_nefc,
      d.island_ne,
      d.island_nf,
      d.island_iefcadr,
      d.map_dof2idof,
      d.map_idof2dof,
      d.map_efc2iefc,
      d.map_iefc2efc,
      island_parent,
      island_rowadr,
      buf.island_count,
      island_cursor,
      buf.tree_iofs,
      buf.tree_group,
      buf.island_acc,
      buf.ngroup,
      buf.island_group,
      buf.group_idofadr,
      buf.group_nv,
      buf.group_nefc,
      buf.group_iefcadr,
      buf.group_island0,
      buf.group_nisland,
      buf.group_dense,
      buf.group_asleep,
      d.dof_islandid,
      d.efc_islandid,
      buf.dof_group,
      buf.dof_densecol,
      buf.efc_group,
      efc_nnz,
    ],
    block_dim=layout_block_dim(m),
  )
  return buf


def island_rows(m: types.Model) -> bool:
  """Whether rows are built in island order for the island solver (unless mjDSBL_ISLAND).

  Sleep solves the awake islands of models of up to MAX_NV DOFs with trees of up to MAX_TREE_NV
  DOFs; otherwise the world solver holds the sleeping DOFs.
  """
  if (
    m.opt.disableflags & types.DisableBit.ISLAND
    or m.ntree == 0
    or m.nv > MAX_NV
    or m.Minv_block_dofmax > MAX_TREE_NV
    or m.has_flex_pressure
  ):
    return False
  sleep = bool(m.opt.enableflags & types.EnableBit.SLEEP)
  if not sleep and (m.nv <= MIN_NV or m.ntree <= 1):
    return False
  # the world solver takes the models the island solver does not support
  return not (
    m.opt.solver != types.SolverType.NEWTON
    or not m.is_sparse
    or m.nflex > 0
    or m.ncap > 0
    or m.opt.integrator == types.IntegratorType.DISCRETE
    # these read the sparse Jacobian, which groups with dense rows leave empty
    or m.actuator_trntype_body_adr.shape[0] > 0
    or m.opt.noslip_iterations > 0
    # the island solver's atomic sums are not ordered, and sorted rows lose island order
    or m.opt.deterministic
  )


@wp.func
def rows_discover(
  # In:
  worldid: int,
  tree0: int,
  tree1: int,
  nrow: int,
  rowclass: int,
  # Data out:
  tree_island_out: wp.array2d[int],
  # Out:
  island_parent_out: wp.array2d[int],
  tree_nrow_out: wp.array2d[int],
):
  """Merge a constraint's trees and count its rows on one of them."""
  dsu_union(island_parent_out, worldid, tree0, tree1, tree_island_out)
  tree = wp.where(tree0 >= 0, tree0, tree1)
  if tree >= 0:
    wp.atomic_add(tree_nrow_out, worldid, tree * ROW_CLASSES + rowclass, nrow)  # kernel_analyzer: ignore[atomic]


@wp.func
def rows_awake_tree(
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  tree: int,
) -> int:
  """The tree, or -1 if it sleeps: sleeping trees are in no island (as mj_island).

  tree_awake_in is null without sleep.
  """
  if tree_awake_in:
    if tree >= 0:
      if tree_awake_in[worldid, tree] == 0:
        return -1
  return tree


@wp.func
def rows_tendon_tree(
  # Model:
  dof_treeid: wp.array[int],
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  # In:
  tree_ok_in: wp.array2d[int],
  ok_min: int,
  worldid: int,
  tenid: int,
) -> int:
  """The first tree the tendon spans that can hold its rows.

  tree_ok_in > ok_min marks those trees: the awake ones in discovery (tree_awake > 0; null
  without sleep, when every tree can), the ones in an island when the rows are written
  (tree_island > -1).
  """
  if tenid < 0:
    return -1
  rowadr = ten_J_rowadr[tenid]
  for k in range(ten_J_rownnz[tenid]):
    tree = dof_treeid[ten_J_colind[rowadr + k]]
    if not tree_ok_in:
      return tree
    if tree_ok_in[worldid, tree] > ok_min:
      return tree
  return -1


@wp.func
def rows_discover_tendon(
  # Model:
  dof_treeid: wp.array[int],
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  tree: int,
  tenid: int,
  # Data out:
  tree_island_out: wp.array2d[int],
  # Out:
  island_parent_out: wp.array2d[int],
):
  """Merge every awake tree a tendon spans with tree."""
  if tenid < 0:
    return
  rowadr = ten_J_rowadr[tenid]
  for k in range(ten_J_rownnz[tenid]):
    other = rows_awake_tree(tree_awake_in, worldid, dof_treeid[ten_J_colind[rowadr + k]])
    if other >= 0:
      dsu_union(island_parent_out, worldid, tree, other, tree_island_out)


@wp.func
def _rows_tree(
  # Data in:
  tree_island_in: wp.array2d[int],
  # In:
  worldid: int,
  tree0: int,
  tree1: int,
) -> int:
  """The tree of a constraint that is in an island (its sleeping trees are in none), or -1."""
  if tree0 >= 0:
    if tree_island_in[worldid, tree0] >= 0:
      return tree0
  if tree1 >= 0:
    if tree_island_in[worldid, tree1] >= 0:
      return tree1
  return -1


@wp.func
def rows_island(
  # Data in:
  tree_island_in: wp.array2d[int],
  # In:
  worldid: int,
  tree0: int,
  tree1: int,
  nrow: int,
  rowclass: int,
  nrow_max: int,
  # Data out:
  nefc_out: wp.array[int],
  # Out:
  island_cursor_out: wp.array2d[int],
) -> wp.vec2i:
  """A constraint's rows in island order (counted in nefc): its first row and first dense row.

  Without a tree, nrow_max and no rows; the first dense row is -1 for sparse rows.
  """
  tree = _rows_tree(tree_island_in, worldid, tree0, tree1)
  if tree < 0:
    return wp.vec2i(nrow_max, -1)
  wp.atomic_add(nefc_out, worldid, nrow)  # kernel_analyzer: ignore[atomic]
  island = tree_island_in[worldid, tree]
  # the island's cursors start at the rows of each class
  efcid = wp.atomic_add(island_cursor_out, worldid, island * ROW_RECORD + rowclass, nrow)  # kernel_analyzer: ignore[atomic]
  rec = island * ROW_RECORD
  n = island_cursor_out[worldid, rec + ROW_DENSE]
  srow = int(-1)
  if n > 0:
    adr = island_cursor_out[worldid, rec + ROW_DENSE_BASE] + (
      efcid - island_cursor_out[worldid, rec + ROW_DENSE_ROW0]
    ) * dense_stride(n)
    srow = adr * 64 + dense_stride(n)
  return wp.vec2i(efcid, srow)


@wp.func
def rows_island_counted(
  # Data in:
  tree_island_in: wp.array2d[int],
  # In:
  worldid: int,
  tree0: int,
  tree1: int,
  nrow: int,
  rowclass: int,
  nrow_max: int,
  # Data out:
  nefc_out: wp.array[int],
  # Out:
  island_cursor_out: wp.array2d[int],
  island_count_out: wp.array2d[int],
) -> wp.vec2i:
  """rows_island, its stored rows added to the island's count (island_ne or island_nf: MuJoCo's)."""
  rows = rows_island(tree_island_in, worldid, tree0, tree1, nrow, rowclass, nrow_max, nefc_out, island_cursor_out)
  tree = _rows_tree(tree_island_in, worldid, tree0, tree1)
  if tree >= 0 and rows[0] < nrow_max:
    wp.atomic_add(
      island_count_out, worldid, tree_island_in[worldid, tree], wp.min(nrow, nrow_max - rows[0])
    )  # kernel_analyzer: ignore[atomic]
  return rows


@wp.func
def rows_reserve(
  # In:
  worldid: int,
  efcid: int,
  nrow: int,
  rownnz: int,
  nrow_max: int,
  nnz_max: int,
  # Out:
  efc_nnz_out: wp.array[int],
) -> int:
  """Sparse storage of a block of rows, as constraint._reserve_efc_nnz (-1: does not fit)."""
  nrow = wp.min(nrow, nrow_max - efcid)
  if nrow <= 0 or rownnz == 0:
    return 0
  nnz = nrow * rownnz
  rowadr = wp.atomic_add(efc_nnz_out, worldid, nnz)  # kernel_analyzer: ignore[atomic]
  if rowadr + nnz > nnz_max:
    return -1
  return rowadr
