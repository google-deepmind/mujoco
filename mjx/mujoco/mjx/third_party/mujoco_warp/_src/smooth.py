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

from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import util_misc
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import speculative_enabled
from mujoco.mjx.third_party.mujoco_warp._src.island import is_repeated_fixed_support_efc
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Q_LD_BLOCK_COMPACT
from mujoco.mjx.third_party.mujoco_warp._src.types import Q_LD_BLOCK_SPARSE
from mujoco.mjx.third_party.mujoco_warp._src.types import ROD_HINGE_SIZE
from mujoco.mjx.third_party.mujoco_warp._src.types import CamLightType
from mujoco.mjx.third_party.mujoco_warp._src.types import ConeType
from mujoco.mjx.third_party.mujoco_warp._src.types import ConstraintType
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EqType
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import JointType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import SolverType
from mujoco.mjx.third_party.mujoco_warp._src.types import TendonRef
from mujoco.mjx.third_party.mujoco_warp._src.types import TendonType
from mujoco.mjx.third_party.mujoco_warp._src.types import TileSet
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import WrapType
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8
from mujoco.mjx.third_party.mujoco_warp._src.types import vec9
from mujoco.mjx.third_party.mujoco_warp._src.types import vec10
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False})


# Long per-world sums (e.g. over the tree roots of flex vertex bodies) are loaded into shared memory
# in chunks and added in the original order; short ones keep one thread per world.
WORLD_SUM_CHUNK = 512
WORLD_SUM_BLOCK = 128


@wp.func
def _tree_asleep(
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  worldid: int,
  treeid: int,
) -> bool:
  return treeid >= 0 and tree_awake_in[worldid, treeid] == 0


@wp.func
def _joint_pose(
  # Model:
  qpos0: wp.array2d[float],
  jnt_type: wp.array[int],
  jnt_qposadr: wp.array[int],
  jnt_pos: wp.array2d[wp.vec3],
  jnt_axis: wp.array2d[wp.vec3],
  # Data in:
  qpos_in: wp.array2d[float],
  # In:
  worldid: int,
  jntid: int,
  pos: wp.vec3,
  quat: wp.quat,
) -> Tuple[wp.vec3, wp.quat, wp.vec3, wp.vec3]:
  """Applies a ball, slide or hinge joint to a pose; also returns the joint's anchor and axis."""
  qadr = jnt_qposadr[jntid]
  jnt_type_ = jnt_type[jntid]
  jnt_pos_ = jnt_pos[worldid % jnt_pos.shape[0], jntid]
  jnt_axis_ = jnt_axis[worldid % jnt_axis.shape[0], jntid]
  xanchor = math.rot_vec_quat(jnt_pos_, quat) + pos
  xaxis = math.rot_vec_quat(jnt_axis_, quat)

  if jnt_type_ == JointType.BALL:
    qloc = wp.quat(
      qpos_in[worldid, qadr + 0], qpos_in[worldid, qadr + 1], qpos_in[worldid, qadr + 2], qpos_in[worldid, qadr + 3]
    )
    qloc = math.normalize_quat(qloc)
    quat = math.mul_quat(quat, qloc)
    # correct for off-center rotation
    pos = xanchor - math.rot_vec_quat(jnt_pos_, quat)
  elif jnt_type_ == JointType.SLIDE:
    pos += xaxis * (qpos_in[worldid, qadr] - qpos0[worldid % qpos0.shape[0], qadr])
  elif jnt_type_ == JointType.HINGE:
    qpos0_ = qpos0[worldid % qpos0.shape[0], qadr]
    qloc_ = math.axis_angle_to_quat(jnt_axis_, qpos_in[worldid, qadr] - qpos0_)
    quat = math.mul_quat(quat, qloc_)
    # correct for off-center rotation
    pos = xanchor - math.rot_vec_quat(jnt_pos_, quat)

  return pos, quat, xanchor, xaxis


@cache_kernel
def _kinematics_branch(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    qpos0: wp.array2d[float],
    body_parentid: wp.array[int],
    body_mocapid: wp.array[int],
    body_jntnum: wp.array[int],
    body_jntadr: wp.array[int],
    body_treeid: wp.array[int],
    body_pos: wp.array2d[wp.vec3],
    body_quat: wp.array2d[wp.quat],
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_pos: wp.array2d[wp.vec3],
    jnt_axis: wp.array2d[wp.vec3],
    body_branches: wp.array[int],
    body_branch_start: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    mocap_pos_in: wp.array2d[wp.vec3],
    mocap_quat_in: wp.array2d[wp.quat],
    tree_awake_in: wp.array2d[int],
    # Data out:
    xpos_out: wp.array2d[wp.vec3],
    xquat_out: wp.array2d[wp.quat],
    xanchor_out: wp.array2d[wp.vec3],
    xaxis_out: wp.array2d[wp.vec3],
  ):
    worldid, branchid = wp.tid()

    start = body_branch_start[branchid]
    end = body_branch_start[branchid + 1]

    if wp.static(enable_sleep):
      if body_mocapid[body_branches[start]] < 0 and _tree_asleep(tree_awake_in, worldid, body_treeid[body_branches[end - 1]]):
        return

    qpos = qpos_in[worldid]

    for i in range(start, end):
      bodyid = body_branches[i]
      pid = body_parentid[bodyid]
      jntadr = body_jntadr[bodyid]
      jntnum = body_jntnum[bodyid]

      if jntnum == 1:
        jnt_type_ = jnt_type[jntadr]
        if jnt_type_ == JointType.FREE:
          qadr = jnt_qposadr[jntadr]
          xpos = wp.vec3(qpos[qadr], qpos[qadr + 1], qpos[qadr + 2])
          xquat = wp.quat(qpos[qadr + 3], qpos[qadr + 4], qpos[qadr + 5], qpos[qadr + 6])
          xquat = math.normalize_quat(xquat)

          xpos_out[worldid, bodyid] = xpos
          xquat_out[worldid, bodyid] = xquat
          xanchor_out[worldid, jntadr] = xpos
          xaxis_out[worldid, jntadr] = jnt_axis[worldid % jnt_axis.shape[0], jntadr]
          continue

      # regular or no joints
      # apply fixed translation and rotation relative to parent
      pid = body_parentid[bodyid]

      # mocap bodies have world body as parent
      mocapid = body_mocapid[bodyid]
      if mocapid >= 0:
        xpos = mocap_pos_in[worldid, mocapid]
        xquat = mocap_quat_in[worldid, mocapid]
      else:
        xpos = body_pos[worldid % body_pos.shape[0], bodyid]
        xquat = body_quat[worldid % body_quat.shape[0], bodyid]

      if pid >= 0:
        xpos = math.rot_vec_quat(xpos, xquat_out[worldid, pid]) + xpos_out[worldid, pid]
        xquat = math.mul_quat(xquat_out[worldid, pid], xquat)

      for _ in range(jntnum):
        xpos, xquat, xanchor, xaxis = _joint_pose(
          qpos0, jnt_type, jnt_qposadr, jnt_pos, jnt_axis, qpos_in, worldid, jntadr, xpos, xquat
        )
        xanchor_out[worldid, jntadr] = xanchor
        xaxis_out[worldid, jntadr] = xaxis
        jntadr += 1

      xquat = math.normalize_quat(xquat)
      xpos_out[worldid, bodyid] = xpos
      xquat_out[worldid, bodyid] = xquat

  return kernel


@wp.func
def _lane_pose(
  # In:
  pos: wp.vec3,
  quat: wp.quat,
  laneid: int,
) -> Tuple[wp.vec3, wp.quat]:
  """Returns the pos and quat that lane laneid of the thread block passes to this call."""
  # the poses go through shared memory, which is released when this function returns
  pose = wp.tile_extract(wp.tile(wp.transform(pos, quat), preserve_type=True), laneid)
  return wp.transform_get_translation(pose), wp.transform_get_rotation(pose)


@cache_kernel
def _kinematics_lanes(group: int, nblockgroup: int, nround: int, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    qpos0: wp.array2d[float],
    body_rootid: wp.array[int],
    body_mocapid: wp.array[int],
    body_treeid: wp.array[int],
    body_pos: wp.array2d[wp.vec3],
    body_quat: wp.array2d[wp.quat],
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_pos: wp.array2d[wp.vec3],
    jnt_axis: wp.array2d[wp.vec3],
    # Data in:
    qpos_in: wp.array2d[float],
    mocap_pos_in: wp.array2d[wp.vec3],
    mocap_quat_in: wp.array2d[wp.quat],
    tree_awake_in: wp.array2d[int],
    # In:
    lane_in: wp.array[wp.vec4i],
    lane_ancestorid_in: wp.array2d[int],
    # Data out:
    xpos_out: wp.array2d[wp.vec3],
    xquat_out: wp.array2d[wp.quat],
    xanchor_out: wp.array2d[wp.vec3],
    xaxis_out: wp.array2d[wp.vec3],
  ):
    blockid, selfid = wp.tid()

    # a thread block holds whole groups of lanes, and a lane reads the other lanes of its group
    ngroup = lane_in.shape[0] // wp.static(group)
    groupadr = selfid - selfid % wp.static(group)
    groupid = blockid * wp.static(nblockgroup) + selfid // wp.static(group)
    worldid = groupid // ngroup
    laneid = (groupid % ngroup) * wp.static(group) + selfid % wp.static(group)

    lane = lane_in[laneid]
    bodyid = lane[0]
    jntid = lane[1]

    # lanes that pad a group or the last block, or whose tree is asleep, only exchange poses
    active = bodyid >= 0 and worldid < qpos_in.shape[0]
    if wp.static(enable_sleep):
      if active:
        if body_mocapid[body_rootid[bodyid]] < 0 and _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
          active = False

    # pose of the lane, and its joint anchor and axis, relative to the parent lane
    pos = wp.vec3(0.0, 0.0, 0.0)
    quat = wp.quat(1.0, 0.0, 0.0, 0.0)
    xanchor = wp.vec3(0.0, 0.0, 0.0)
    xaxis = wp.vec3(0.0, 0.0, 0.0)
    if active:
      if lane[2] & 4:
        # free joint
        qadr = jnt_qposadr[jntid]
        pos = wp.vec3(qpos_in[worldid, qadr], qpos_in[worldid, qadr + 1], qpos_in[worldid, qadr + 2])
        quat = wp.quat(
          qpos_in[worldid, qadr + 3], qpos_in[worldid, qadr + 4], qpos_in[worldid, qadr + 5], qpos_in[worldid, qadr + 6]
        )
        xanchor = pos
        xaxis = jnt_axis[worldid % jnt_axis.shape[0], jntid]
      else:
        if lane[2] & 1:
          # the lane starts its body: apply fixed translation and rotation relative to parent
          # mocap bodies have world body as parent
          mocapid = body_mocapid[bodyid]
          if mocapid >= 0:
            pos = mocap_pos_in[worldid, mocapid]
            quat = mocap_quat_in[worldid, mocapid]
          else:
            pos = body_pos[worldid % body_pos.shape[0], bodyid]
            quat = body_quat[worldid % body_quat.shape[0], bodyid]

          pid = lane[3]
          if pid >= 0:
            # the parent body was computed by an earlier launch
            xquat_parent = xquat_out[worldid, pid]
            pos = math.rot_vec_quat(pos, xquat_parent) + xpos_out[worldid, pid]
            quat = math.mul_quat(xquat_parent, quat)

        if jntid >= 0:
          pos, quat, xanchor, xaxis = _joint_pose(
            qpos0, jnt_type, jnt_qposadr, jnt_pos, jnt_axis, qpos_in, worldid, jntid, pos, quat
          )

    # the lanes below use the pose as that of their parent
    quat = math.normalize_quat(quat)

    # pointer jumping: each round composes the pose with that of the ancestor 2**i lanes up,
    # which by then is relative to its own ancestor 2**i lanes up
    parentid = int(-1)
    for i in range(wp.static(nround)):
      ancestorid = lane_ancestorid_in[i, laneid]
      if i == 0:
        parentid = ancestorid
      srcid = selfid
      if ancestorid >= 0:
        srcid = groupadr + ancestorid
      pos_ancestor, quat_ancestor = _lane_pose(pos, quat, srcid)
      if ancestorid >= 0:
        pos = math.rot_vec_quat(pos, quat_ancestor) + pos_ancestor
        quat = math.mul_quat(quat_ancestor, quat)

    if wp.static(nround > 0):
      quat = math.normalize_quat(quat)
      # the joint anchor and axis are relative to the parent lane
      srcid = selfid
      if parentid >= 0:
        srcid = groupadr + parentid
      pos_parent, quat_parent = _lane_pose(pos, quat, srcid)
      if parentid >= 0 and jntid >= 0:
        xanchor = math.rot_vec_quat(xanchor, quat_parent) + pos_parent
        xaxis = math.rot_vec_quat(xaxis, quat_parent)

    if active:
      if jntid >= 0:
        xanchor_out[worldid, jntid] = xanchor
        xaxis_out[worldid, jntid] = xaxis

      if lane[2] & 2:
        # the lane ends its body
        xpos_out[worldid, bodyid] = pos
        xquat_out[worldid, bodyid] = quat

  return kernel


@cache_kernel
def _compute_body_inertial_frames(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    body_ipos: wp.array2d[wp.vec3],
    body_iquat: wp.array2d[wp.quat],
    # Data in:
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    tree_awake_in: wp.array2d[int],
    # Data out:
    xipos_out: wp.array2d[wp.vec3],
    xiquat_out: wp.array2d[wp.quat],
  ):
    worldid, bodyid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    xipos_out[worldid, bodyid] = xpos + math.rot_vec_quat(body_ipos[worldid % body_ipos.shape[0], bodyid], xquat)
    xiquat_out[worldid, bodyid] = math.mul_quat(xquat, body_iquat[worldid % body_iquat.shape[0], bodyid])

  return kernel


@cache_kernel
def _geom_local_to_global(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_mocapid: wp.array[int],
    body_treeid: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_pos: wp.array2d[wp.vec3],
    geom_quat: wp.array2d[wp.quat],
    # Data in:
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    tree_awake_in: wp.array2d[int],
    # Data out:
    geom_xpos_out: wp.array2d[wp.vec3],
    geom_xquat_out: wp.array2d[wp.quat],
  ):
    worldid, geomid = wp.tid()
    bodyid = geom_bodyid[geomid]

    if body_weldid[bodyid] == 0 and body_mocapid[body_rootid[bodyid]] == -1:
      # geoms attached to the world are static (unless they are descended from mcocap bodies)
      # for such static geoms, geom_xpos and geom_xquat are computed only once during make_data
      return

    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return

    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    geom_xpos_out[worldid, geomid] = xpos + math.rot_vec_quat(geom_pos[worldid % geom_pos.shape[0], geomid], xquat)
    geom_xquat_out[worldid, geomid] = math.mul_quat(xquat, geom_quat[worldid % geom_quat.shape[0], geomid])

  return kernel


@cache_kernel
def _site_local_to_global(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    site_bodyid: wp.array[int],
    site_pos: wp.array2d[wp.vec3],
    site_quat: wp.array2d[wp.quat],
    # Data in:
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    tree_awake_in: wp.array2d[int],
    # Data out:
    site_xpos_out: wp.array2d[wp.vec3],
    site_xquat_out: wp.array2d[wp.quat],
  ):
    worldid, siteid = wp.tid()
    bodyid = site_bodyid[siteid]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    site_xpos_out[worldid, siteid] = xpos + math.rot_vec_quat(site_pos[worldid % site_pos.shape[0], siteid], xquat)
    site_xquat_out[worldid, siteid] = math.mul_quat(xquat, site_quat[worldid % site_quat.shape[0], siteid])

  return kernel


@wp.kernel
def _flex_vertices(
  # Model:
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_cagevertadr: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vertnode: wp.array[wp.vec4i],
  flex_vertweight: wp.array[wp.vec4],
  flex_vert: wp.array[wp.vec3],
  flex_vert0: wp.array[wp.vec3],
  flex_centered: wp.array[bool],
  flex_vertflexid: wp.array[int],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  flexnode_xpos_in: wp.array2d[wp.vec3],
  # Data out:
  flexvert_xpos_out: wp.array2d[wp.vec3],
):
  worldid, vertid = wp.tid()
  f = flex_vertflexid[vertid]

  order = flex_interp[f]
  if order < 0:
    # Shell cage mode: 4-node linear barycentric binding onto coarse cage nodes
    cv = flex_cagevertadr[f] + (vertid - flex_vertadr[f])
    vn = flex_vertnode[cv]
    vw = flex_vertweight[cv]
    nstart = flex_nodeadr[f]
    result = wp.vec3(0.0, 0.0, 0.0)
    for k in range(4):
      w = vw[k]
      if w != 0.0:
        result += w * flexnode_xpos_in[worldid, nstart + vn[k]]
    flexvert_xpos_out[worldid, vertid] = result
  elif order > 0:
    # Volumetric interpolated flex: vertex position = trilinear sum of cell node positions
    coord = flex_vert0[vertid]
    cn = flex_cellnum[f]
    cx = cn[0]
    cy = cn[1]
    cz = cn[2]

    ux = coord[0] * float(cx)
    uy = coord[1] * float(cy)
    uz = coord[2] * float(cz)

    # Cell lookup: find containing cell
    ci = wp.clamp(int(wp.floor(ux)), 0, cx - 1)
    cj = wp.clamp(int(wp.floor(uy)), 0, cy - 1)
    ck = wp.clamp(int(wp.floor(uz)), 0, cz - 1)

    # If precomputed active cell differs from natural cell, redirect and extrapolate
    cell = flex_vertcell[vertid]
    if cell >= 0 and cell != ci * cy * cz + cj * cz + ck:
      ck = cell % cz
      cj = (cell // cz) % cy
      ci = cell // (cy * cz)
      local_x = wp.clamp(ux - float(ci), -0.02, 1.02)
      local_y = wp.clamp(uy - float(cj), -0.02, 1.02)
      local_z = wp.clamp(uz - float(ck), -0.02, 1.02)
    else:
      local_x = wp.clamp(ux - float(ci), 0.0, 1.0)
      local_y = wp.clamp(uy - float(cj), 0.0, 1.0)
      local_z = wp.clamp(uz - float(ck), 0.0, 1.0)

    # Node grid dimensions
    ny_g = cy + 1
    nz_g = cz + 1
    nstart = flex_nodeadr[f]

    # Direct 8-corner trilinear interpolation.
    wx0 = 1.0 - local_x
    wy0 = 1.0 - local_y
    wz0 = 1.0 - local_z
    base = nstart + (ci * ny_g + cj) * nz_g + ck
    sy = nz_g
    sx = ny_g * nz_g
    result = (
      (wx0 * wy0 * wz0) * flexnode_xpos_in[worldid, base]
      + (wx0 * wy0 * local_z) * flexnode_xpos_in[worldid, base + 1]
      + (wx0 * local_y * wz0) * flexnode_xpos_in[worldid, base + sy]
      + (wx0 * local_y * local_z) * flexnode_xpos_in[worldid, base + sy + 1]
      + (local_x * wy0 * wz0) * flexnode_xpos_in[worldid, base + sx]
      + (local_x * wy0 * local_z) * flexnode_xpos_in[worldid, base + sx + 1]
      + (local_x * local_y * wz0) * flexnode_xpos_in[worldid, base + sx + sy]
      + (local_x * local_y * local_z) * flexnode_xpos_in[worldid, base + sx + sy + 1]
    )

    flexvert_xpos_out[worldid, vertid] = result
  else:
    # Non-interpolated flex: vertex position from single body
    bodyid = flex_vertbodyid[vertid]
    xpos = xpos_in[worldid, bodyid]

    if flex_centered[f]:
      flexvert_xpos_out[worldid, vertid] = xpos
    else:
      xmat = math.quat_to_mat(xquat_in[worldid, bodyid])
      local_pos = flex_vert[vertid]
      flexvert_xpos_out[worldid, vertid] = xmat @ local_pos + xpos


@wp.kernel
def _flex_nodes(
  # Model:
  nflex: int,
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_node: wp.array[wp.vec3],
  flex_centered: wp.array[bool],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  # Data out:
  flexnode_xpos_out: wp.array2d[wp.vec3],
):
  worldid, nodeid = wp.tid()

  for f in range(nflex):
    locid = nodeid - flex_nodeadr[f]
    if locid >= 0 and locid < flex_nodenum[f]:
      break

  bodyid = flex_nodebodyid[nodeid]
  xpos = xpos_in[worldid, bodyid]

  if flex_centered[f]:
    flexnode_xpos_out[worldid, nodeid] = xpos
  else:
    local_pos = flex_node[nodeid]
    if local_pos[0] == 0.0 and local_pos[1] == 0.0 and local_pos[2] == 0.0:
      flexnode_xpos_out[worldid, nodeid] = xpos
    else:
      xmat = math.quat_to_mat(xquat_in[worldid, bodyid])
      flexnode_xpos_out[worldid, nodeid] = xmat @ local_pos + xpos


@wp.kernel
def _flex_edges(
  # Model:
  body_parentid: wp.array[int],
  body_rootid: wp.array[int],
  dof_bodyid: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_edge: wp.array[wp.vec2i],
  flexedge_J_rownnz: wp.array[int],
  flexedge_J_rowadr: wp.array[int],
  flexedge_J_colind: wp.array[int],
  body_isdofancestor: wp.array2d[int],
  flex_edgeflexid: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # Data out:
  flexedge_J_out: wp.array2d[float],
  flexedge_length_out: wp.array2d[float],
  flexedge_velocity_out: wp.array2d[float],
):
  worldid, edgeid = wp.tid()
  f = flex_edgeflexid[edgeid]

  vbase = flex_vertadr[f]
  v = flex_edge[edgeid]
  vbase0 = vbase + v[0]
  vbase1 = vbase + v[1]

  pos1 = flexvert_xpos_in[worldid, vbase0]
  pos2 = flexvert_xpos_in[worldid, vbase1]
  vec = pos2 - pos1
  edge, edge_length = math.normalize_with_norm(vec)
  flexedge_length_out[worldid, edgeid] = edge_length

  rownnz = flexedge_J_rownnz[edgeid]
  if rownnz == 0:
    flexedge_velocity_out[worldid, edgeid] = 0.0
    return

  b1 = flex_vertbodyid[vbase0]
  b2 = flex_vertbodyid[vbase1]
  if b1 < 0 or b2 < 0:
    flexedge_velocity_out[worldid, edgeid] = 0.0
    return

  rowadr = flexedge_J_rowadr[edgeid]
  top_level = body_parentid[b1] == 0 and body_parentid[b2] == 0
  root1 = body_rootid[b1]
  root2 = body_rootid[b2]
  com1 = subtree_com_in[worldid, root1]
  com2 = com1 if root2 == root1 else subtree_com_in[worldid, root2]
  offset1 = pos1 - com1
  offset2 = pos2 - com2
  vel = float(0.0)

  for i in range(rownnz):
    dofid = flexedge_J_colind[rowadr + i]
    cdof = cdof_in[worldid, dofid]
    cdof_ang = wp.spatial_top(cdof)
    cdof_lin = wp.spatial_bottom(cdof)
    if top_level:
      db = dof_bodyid[dofid]
      a1 = db == b1
      a2 = db == b2
    else:
      a1 = body_isdofancestor[b1, dofid] != 0
      a2 = body_isdofancestor[b2, dofid] != 0
    J_val = float(0.0)
    if a1:
      J_val -= wp.dot(cdof_lin + wp.cross(cdof_ang, offset1), edge)
    if a2:
      J_val += wp.dot(cdof_lin + wp.cross(cdof_ang, offset2), edge)
    flexedge_J_out[worldid, rowadr + i] = J_val
    vel += J_val * qvel_in[worldid, dofid]

  flexedge_velocity_out[worldid, edgeid] = vel


def _kinematics_lanes_launch(m: Model, d: Data):
  """Computes body poses and joint anchors and axes with one thread per joint."""
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  for lanes in m.kinematics_lanes:
    # a thread block holds whole groups
    ngroup = d.nworld * lanes.lane.shape[0] // lanes.group
    nblockgroup = max(m.block_dim.kinematics_lanes // lanes.group, 1)
    wp.launch_tiled(
      _kinematics_lanes(lanes.group, nblockgroup, lanes.ancestorid.shape[0], enable_sleep),
      dim=(ngroup + nblockgroup - 1) // nblockgroup,
      inputs=[
        m.qpos0,
        m.body_rootid,
        m.body_mocapid,
        m.body_treeid,
        m.body_pos,
        m.body_quat,
        m.jnt_type,
        m.jnt_qposadr,
        m.jnt_pos,
        m.jnt_axis,
        d.qpos,
        d.mocap_pos,
        d.mocap_quat,
        d.tree_awake,
        lanes.lane,
        lanes.ancestorid,
      ],
      outputs=[d.xpos, d.xquat, d.xanchor, d.xaxis],
      block_dim=nblockgroup * lanes.group,
    )


@event_scope
def kinematics1(m: Model, d: Data):
  """Computes body poses and joint anchors and axes."""
  if m.kinematics_lanes and d.qpos.device.is_cuda:
    _kinematics_lanes_launch(m, d)
    return

  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _kinematics_branch(enable_sleep),
    dim=(d.nworld, m.nbranch),
    block_dim=m.block_dim.kinematics_branch,
    inputs=[
      m.qpos0,
      m.body_parentid,
      m.body_mocapid,
      m.body_jntnum,
      m.body_jntadr,
      m.body_treeid,
      m.body_pos,
      m.body_quat,
      m.jnt_type,
      m.jnt_qposadr,
      m.jnt_pos,
      m.jnt_axis,
      m.body_branches,
      m.body_branch_start,
      d.qpos,
      d.mocap_pos,
      d.mocap_quat,
      d.tree_awake,
    ],
    outputs=[d.xpos, d.xquat, d.xanchor, d.xaxis],
  )


@event_scope
def kinematics2(m: Model, d: Data):
  """Computes global body inertial frames, geoms, and sites from body poses."""
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _compute_body_inertial_frames(enable_sleep),
    dim=(d.nworld, m.nbody),
    inputs=[m.body_treeid, m.body_ipos, m.body_iquat, d.xpos, d.xquat, d.tree_awake],
    outputs=[d.xipos, d.xiquat],
  )

  wp.launch(
    _geom_local_to_global(enable_sleep),
    dim=(d.nworld, m.ngeom),
    inputs=[
      m.body_rootid,
      m.body_weldid,
      m.body_mocapid,
      m.body_treeid,
      m.geom_bodyid,
      m.geom_pos,
      m.geom_quat,
      d.xpos,
      d.xquat,
      d.tree_awake,
    ],
    outputs=[d.geom_xpos, d.geom_xquat],
  )

  wp.launch(
    _site_local_to_global(enable_sleep),
    dim=(d.nworld, m.nsite),
    inputs=[m.body_treeid, m.site_bodyid, m.site_pos, m.site_quat, d.xpos, d.xquat, d.tree_awake],
    outputs=[d.site_xpos, d.site_xquat],
  )


@event_scope
def kinematics(m: Model, d: Data):
  """Computes forward kinematics for bodies, inertial frames, geoms, and sites."""
  kinematics1(m, d)
  kinematics2(m, d)


@wp.func
def _rod_body_pose0(
  # Model:
  body_parentid: wp.array[int],
  body_pos: wp.array2d[wp.vec3],
  body_quat: wp.array2d[wp.quat],
  # In:
  worldid: int,
  bodyid: int,
) -> Tuple[wp.vec3, wp.quat]:
  """Nominal pose of a body with all joints at zero (rodBodyPose0)."""
  pos_id = worldid % body_pos.shape[0]
  quat_id = worldid % body_quat.shape[0]
  pos = wp.vec3(0.0)
  quat = wp.quat(1.0, 0.0, 0.0, 0.0)
  cur = bodyid
  while cur > 0:
    q = body_quat[quat_id, cur]
    pos = math.rot_vec_quat(pos, q) + body_pos[pos_id, cur]
    quat = math.mul_quat(q, quat)
    cur = body_parentid[cur]
  return pos, quat


@wp.func
def _rod_vert_pos0(
  # Model:
  body_parentid: wp.array[int],
  body_pos: wp.array2d[wp.vec3],
  body_quat: wp.array2d[wp.quat],
  flex_vertbodyid: wp.array[int],
  flex_vert: wp.array[wp.vec3],
  # In:
  worldid: int,
  vertid: int,
) -> wp.vec3:
  """Nominal world position of a flex vertex with all joints at zero (rodVertPos0)."""
  pos, quat = _rod_body_pose0(body_parentid, body_pos, body_quat, worldid, flex_vertbodyid[vertid])
  return pos + math.rot_vec_quat(flex_vert[vertid], quat)


@wp.kernel
def _flex_rod_ref(
  # Model:
  body_parentid: wp.array[int],
  body_pos: wp.array2d[wp.vec3],
  body_quat: wp.array2d[wp.quat],
  flex_vertadr: wp.array[int],
  flex_bendingadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_vert: wp.array[wp.vec3],
  flex_bending: wp.array[float],
  flex_rod_tail_clamped: wp.array[bool],
  flex_rod_hingeadr: wp.array[int],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_vert: wp.array[wp.vec2i],
  # Data out:
  flex_rod_chain_valid_out: wp.array2d[bool],
  flex_rod_ref_ok_out: wp.array2d[bool],
  flex_rod_frame0_loc_out: wp.array3d[wp.vec3],
  flex_rod_frame0_ref_out: wp.array3d[wp.vec3],
  flex_rod_tail_loc_out: wp.array3d[wp.vec3],
  flex_rodhinge_om0_out: wp.array2d[wp.vec2],
):
  """Reference frames and curvatures of open 1D DER rods at the nominal body poses of this world.

  Mirrors rodChain, rodRootDirector and rodTailDirector, which recompute them from body_pos and
  body_quat; also invalidates the cached rod chain evaluation (passive.eval_rod_chains).
  """
  worldid, f = wp.tid()
  z3 = wp.vec3(0.0)
  flex_rod_chain_valid_out[worldid, f] = False
  flex_rod_ref_ok_out[worldid, f] = False
  for i in range(2):
    flex_rod_frame0_loc_out[worldid, f, i] = z3
    flex_rod_frame0_ref_out[worldid, f, i] = z3
    flex_rod_tail_loc_out[worldid, f, i] = z3

  nedge = flex_rod_edgenum[f]
  nhinge = nedge - 1
  if nhinge <= 0:
    return

  hadr = flex_rod_hingeadr[f]
  if hadr >= 0:
    for h in range(nhinge):
      flex_rodhinge_om0_out[worldid, hadr + h] = wp.vec2(0.0)

  va = flex_vertadr[f]
  eadr = flex_rod_edgeadr[f]
  bendingadr = flex_bendingadr[f]

  # first edge: qpos0 frame in the frame of its first body (rodRootDirector)
  verts0 = flex_rodedge_vert[eadr]
  _p0, q0 = _rod_body_pose0(body_parentid, body_pos, body_quat, worldid, flex_vertbodyid[va + verts0[0]])
  R0 = math.quat_to_mat(q0)
  xa = _rod_vert_pos0(body_parentid, body_pos, body_quat, flex_vertbodyid, flex_vert, worldid, va + verts0[0])
  xv = _rod_vert_pos0(body_parentid, body_pos, body_quat, flex_vertbodyid, flex_vert, worldid, va + verts0[1])
  t0_loc = wp.transpose(R0) @ (xv - xa)
  n_t0 = wp.length(t0_loc)
  if n_t0 < MJ_MINVAL:
    return
  t0_loc = t0_loc / n_t0
  frame_u, frame_v = math.orthogonals(t0_loc)
  psi0 = float(0.0)
  if flex_bending[bendingadr + 1 + 9] < 0.0:
    psi0 = 0.5 * wp.pi
  c0 = wp.cos(psi0)
  s0 = wp.sin(psi0)
  u0_loc = c0 * frame_u + s0 * frame_v
  v0_loc = -s0 * frame_u + c0 * frame_v
  t_ref = R0 @ t0_loc
  u_ref = R0 @ u0_loc
  v_prev = R0 @ v0_loc
  flex_rod_frame0_loc_out[worldid, f, 0] = t0_loc
  flex_rod_frame0_loc_out[worldid, f, 1] = u0_loc
  flex_rod_frame0_ref_out[worldid, f, 0] = t_ref
  flex_rod_frame0_ref_out[worldid, f, 1] = u_ref

  # reference Bishop frame along the qpos0 chain, for curved references or a clamped tail (rodChain)
  tail_clamped = flex_rod_tail_clamped[f]
  need_ref_chain = tail_clamped
  for h in range(nhinge):
    if flex_bending[bendingadr + 1 + ROD_HINGE_SIZE * h + 6] > 0.0:
      need_ref_chain = True
  if need_ref_chain:
    for h in range(nhinge):
      xb = _rod_vert_pos0(
        body_parentid, body_pos, body_quat, flex_vertbodyid, flex_vert, worldid, va + flex_rodedge_vert[eadr + h + 1][1]
      )
      if hadr >= 0 and flex_bending[bendingadr + 1 + ROD_HINGE_SIZE * h + 6] > 0.0:
        e0 = xv - xa
        e1 = xb - xv
        l0 = wp.length(e0)
        l1 = wp.length(e1)
        denom = l0 * l1 + wp.dot(e0, e1)
        if l0 >= MJ_MINVAL and l1 >= MJ_MINVAL and denom >= MJ_MINVAL:
          kb = (2.0 / denom) * wp.cross(e0, e1)
          flex_rodhinge_om0_out[worldid, hadr + h] = wp.vec2(wp.dot(kb, u_ref), wp.dot(kb, v_prev))
      t_next = xb - xv
      n_next = wp.length(t_next)
      if n_next < MJ_MINVAL:
        return
      t_next = t_next / n_next
      ok_pt, u_next, v_next = support.rod_parallel_transport(t_ref, t_next, u_ref)
      if not ok_pt:
        return
      t_ref = t_next
      u_ref = u_next
      v_prev = v_next
      xa = xv
      xv = xb

    # clamped last edge: qpos0 frame in the frame of its body (rodTailDirector)
    if tail_clamped:
      _pT, qT = _rod_body_pose0(
        body_parentid, body_pos, body_quat, worldid, flex_vertbodyid[va + flex_rodedge_vert[eadr + nhinge][1]]
      )
      RT = math.quat_to_mat(qT)
      flex_rod_tail_loc_out[worldid, f, 0] = wp.transpose(RT) @ t_ref
      flex_rod_tail_loc_out[worldid, f, 1] = wp.transpose(RT) @ u_ref

  flex_rod_ref_ok_out[worldid, f] = True


@event_scope
def flex(m: Model, d: Data):
  if m.nflex == 0:
    return
  d.flex_hessian_valid.zero_()
  # Compute node positions first (needed for interpolated vertex positions)
  wp.launch(
    _flex_nodes,
    dim=(d.nworld, m.nflexnode),
    inputs=[
      m.nflex,
      m.flex_nodeadr,
      m.flex_nodenum,
      m.flex_nodebodyid,
      m.flex_node,
      m.flex_centered,
      d.xpos,
      d.xquat,
    ],
    outputs=[d.flexnode_xpos],
  )

  wp.launch(
    _flex_vertices,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.flex_interp,
      m.flex_cellnum,
      m.flex_cagevertadr,
      m.flex_nodeadr,
      m.flex_vertadr,
      m.flex_vertbodyid,
      m.flex_vertcell,
      m.flex_vertnode,
      m.flex_vertweight,
      m.flex_vert,
      m.flex_vert0,
      m.flex_centered,
      m.flex_vertflexid,
      d.xpos,
      d.xquat,
      d.flexnode_xpos,
    ],
    outputs=[d.flexvert_xpos],
  )
  wp.launch(
    _flex_edges,
    dim=(d.nworld, m.nflexedge),
    inputs=[
      m.body_parentid,
      m.body_rootid,
      m.dof_bodyid,
      m.flex_vertadr,
      m.flex_vertbodyid,
      m.flex_edge,
      m.flexedge_J_rownnz,
      m.flexedge_J_rowadr,
      m.flexedge_J_colind,
      m.body_isdofancestor,
      m.flex_edgeflexid,
      d.qvel,
      d.subtree_com,
      d.cdof,
      d.flexvert_xpos,
    ],
    outputs=[
      d.flexedge_J,
      d.flexedge_length,
      d.flexedge_velocity,
    ],
  )

  if m.nflexrodedge > 0:
    wp.launch(
      _flex_rod_ref,
      dim=(d.nworld, m.nflex),
      inputs=[
        m.body_parentid,
        m.body_pos,
        m.body_quat,
        m.flex_vertadr,
        m.flex_bendingadr,
        m.flex_vertbodyid,
        m.flex_vert,
        m.flex_bending,
        m.flex_rod_tail_clamped,
        m.flex_rod_hingeadr,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_vert,
      ],
      outputs=[
        d.flex_rod_chain_valid,
        d.flex_rod_ref_ok,
        d.flex_rod_frame0_loc,
        d.flex_rod_frame0_ref,
        d.flex_rod_tail_loc,
        d.flex_rodhinge_om0,
      ],
    )


@cache_kernel
def _subtree_com(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    body_mass: wp.array2d[float],
    body_subtreemass: wp.array2d[float],
    body_subtreenum: wp.array[int],
    # Data in:
    xipos_in: wp.array2d[wp.vec3],
    tree_awake_in: wp.array2d[int],
    # Data out:
    subtree_com_out: wp.array2d[wp.vec3],
  ):
    """Mass-weighted com of the subtree, the contiguous body range [b, b + body_subtreenum[b])."""
    worldid, bodyid = wp.tid()
    if bodyid == 0:  # summed from the tree roots in _subtree_com_world
      return
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    mass_id = worldid % body_mass.shape[0]

    com = wp.vec3(0.0)
    for j in range(bodyid, bodyid + body_subtreenum[bodyid]):
      com += xipos_in[worldid, j] * body_mass[mass_id, j]

    mass = body_subtreemass[worldid % body_subtreemass.shape[0], bodyid]
    # massless subtree: use the body inertial frame, as in mj_comPos
    if mass < MJ_MINVAL:
      com = xipos_in[worldid, bodyid]
    else:
      com /= mass
    subtree_com_out[worldid, bodyid] = com

  return kernel


@wp.kernel
def _subtree_com_world(
  # Model:
  nbody: int,
  body_mass: wp.array2d[float],
  body_subtreemass: wp.array2d[float],
  body_subtreenum: wp.array[int],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  # Data out:
  subtree_com_out: wp.array2d[wp.vec3],
):
  worldid = wp.tid()
  subtreemass_id = worldid % body_subtreemass.shape[0]

  com = xipos_in[worldid, 0] * body_mass[worldid % body_mass.shape[0], 0]
  rootid = int(1)
  while rootid < nbody:
    com += subtree_com_in[worldid, rootid] * body_subtreemass[subtreemass_id, rootid]
    rootid += body_subtreenum[rootid]

  mass = body_subtreemass[subtreemass_id, 0]
  if mass < MJ_MINVAL:
    com = xipos_in[worldid, 0]
  else:
    com /= mass
  subtree_com_out[worldid, 0] = com


@wp.kernel(module="unique", enable_backward=False)
def _subtree_com_world_tiled(
  # Model:
  body_mass: wp.array2d[float],
  body_subtreemass: wp.array2d[float],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  # In:
  rootid_in: wp.array[int],
  # Data out:
  subtree_com_out: wp.array2d[wp.vec3],
):
  worldid, lane = wp.tid()
  subtreemass_id = worldid % body_subtreemass.shape[0]

  mass = body_subtreemass[subtreemass_id, 0]
  if mass < MJ_MINVAL:
    if lane == 0:
      subtree_com_out[worldid, 0] = xipos_in[worldid, 0]
    return

  com = wp.vec3()
  if lane == 0:
    com = xipos_in[worldid, 0] * body_mass[worldid % body_mass.shape[0], 0]
  nroot = rootid_in.shape[0]
  for start in range(0, nroot, WORLD_SUM_CHUNK):
    rootid = wp.tile_load(rootid_in, shape=(WORLD_SUM_CHUNK,), offset=(start,), storage="shared")
    root_com = wp.tile_load_indexed(subtree_com_in[worldid], rootid, shape=(WORLD_SUM_CHUNK,), storage="shared")
    root_mass = wp.tile_load_indexed(body_subtreemass[subtreemass_id], rootid, shape=(WORLD_SUM_CHUNK,), storage="shared")
    if lane == 0:
      for i in range(wp.min(WORLD_SUM_CHUNK, nroot - start)):
        com += root_com[i] * root_mass[i]

  if lane == 0:
    subtree_com_out[worldid, 0] = com / mass


@wp.func
def inert_com(
  # In:
  mass: float,
  inertia: wp.vec3,
  rotation: wp.mat33,
  offset: wp.vec3,
) -> vec10:
  """Express principal inertia in a rotated, translated COM frame (mju_inertCom)."""
  row0 = wp.cw_mul(rotation[0], inertia)
  row1 = wp.cw_mul(rotation[1], inertia)
  row2 = wp.cw_mul(rotation[2], inertia)
  x, y, z = offset[0], offset[1], offset[2]
  return vec10(
    wp.dot(row0, rotation[0]) + mass * (y * y + z * z),
    wp.dot(row1, rotation[1]) + mass * (x * x + z * z),
    wp.dot(row2, rotation[2]) + mass * (x * x + y * y),
    wp.dot(row0, rotation[1]) - mass * x * y,
    wp.dot(row0, rotation[2]) - mass * x * z,
    wp.dot(row1, rotation[2]) - mass * y * z,
    mass * x,
    mass * y,
    mass * z,
    mass,
  )


@cache_kernel
def _cinert(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_treeid: wp.array[int],
    body_mass: wp.array2d[float],
    body_inertia: wp.array2d[wp.vec3],
    # Data in:
    xipos_in: wp.array2d[wp.vec3],
    xiquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    tree_awake_in: wp.array2d[int],
    # Data out:
    cinert_out: wp.array2d[vec10],
  ):
    worldid, bodyid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    mat = math.quat_to_mat(xiquat_in[worldid, bodyid])
    inert = body_inertia[worldid % body_inertia.shape[0], bodyid]
    mass = body_mass[worldid % body_mass.shape[0], bodyid]
    dif = xipos_in[worldid, bodyid] - subtree_com_in[worldid, body_rootid[bodyid]]
    cinert_out[worldid, bodyid] = inert_com(mass, inert, mat, dif)

  return kernel


@cache_kernel
def _cdof(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    body_treeid: wp.array[int],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    jnt_bodyid: wp.array[int],
    # Data in:
    xquat_in: wp.array2d[wp.quat],
    xanchor_in: wp.array2d[wp.vec3],
    xaxis_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    tree_awake_in: wp.array2d[int],
    # Data out:
    cdof_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, jntid = wp.tid()
    bodyid = jnt_bodyid[jntid]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    dofid = jnt_dofadr[jntid]
    jnt_type_ = jnt_type[jntid]
    xaxis = xaxis_in[worldid, jntid]
    xmat = wp.transpose(math.quat_to_mat(xquat_in[worldid, bodyid]))

    # compute com-anchor vector
    offset = subtree_com_in[worldid, body_rootid[bodyid]] - xanchor_in[worldid, jntid]

    res = cdof_out[worldid]
    if jnt_type_ == JointType.FREE:
      res[dofid + 0] = wp.spatial_vector(0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
      res[dofid + 1] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
      res[dofid + 2] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
      # I_3 rotation in child frame (assume no subsequent rotations)
      res[dofid + 3] = wp.spatial_vector(xmat[0], wp.cross(xmat[0], offset))
      res[dofid + 4] = wp.spatial_vector(xmat[1], wp.cross(xmat[1], offset))
      res[dofid + 5] = wp.spatial_vector(xmat[2], wp.cross(xmat[2], offset))
    elif jnt_type_ == JointType.BALL:  # ball
      # I_3 rotation in child frame (assume no subsequent rotations)
      res[dofid + 0] = wp.spatial_vector(xmat[0], wp.cross(xmat[0], offset))
      res[dofid + 1] = wp.spatial_vector(xmat[1], wp.cross(xmat[1], offset))
      res[dofid + 2] = wp.spatial_vector(xmat[2], wp.cross(xmat[2], offset))
    elif jnt_type_ == JointType.SLIDE:
      res[dofid] = wp.spatial_vector(wp.vec3(0.0), xaxis)
    elif jnt_type_ == JointType.HINGE:  # hinge
      res[dofid] = wp.spatial_vector(xaxis, wp.cross(xaxis, offset))

  return kernel


@event_scope
def com_pos(m: Model, d: Data):
  """Computes subtree center of mass positions.

  Transforms inertia and motion to global frame centered at subtree CoM. Sums the mass-weighted
  positions over each subtree, divides by total mass, and computes composite inertias and motion
  degrees of freedom in the subtree CoM frame.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _subtree_com(enable_sleep),
    dim=(d.nworld, m.nbody),
    inputs=[m.body_subtree_treeid, m.body_mass, m.body_subtreemass, m.body_subtreenum, d.xipos, d.tree_awake],
    outputs=[d.subtree_com],
  )
  if m.nbody > 1 and m.body_tree[1].shape[0] > WORLD_SUM_BLOCK:
    wp.launch_tiled(
      _subtree_com_world_tiled,
      dim=d.nworld,
      inputs=[m.body_mass, m.body_subtreemass, d.xipos, d.subtree_com, m.body_tree[1]],
      outputs=[d.subtree_com],
      block_dim=WORLD_SUM_BLOCK,
    )
  else:
    wp.launch(
      _subtree_com_world,
      dim=d.nworld,
      inputs=[m.nbody, m.body_mass, m.body_subtreemass, m.body_subtreenum, d.xipos, d.subtree_com],
      outputs=[d.subtree_com],
    )
  wp.launch(
    _cinert(enable_sleep),
    dim=(d.nworld, m.nbody),
    inputs=[m.body_rootid, m.body_treeid, m.body_mass, m.body_inertia, d.xipos, d.xiquat, d.subtree_com, d.tree_awake],
    outputs=[d.cinert],
  )
  wp.launch(
    _cdof(enable_sleep),
    dim=(d.nworld, m.njnt),
    inputs=[
      m.body_rootid,
      m.body_treeid,
      m.jnt_type,
      m.jnt_dofadr,
      m.jnt_bodyid,
      d.xquat,
      d.xanchor,
      d.xaxis,
      d.subtree_com,
      d.tree_awake,
    ],
    outputs=[d.cdof],
  )


@wp.func
def _normalize3(vec: wp.vec3) -> wp.vec3:
  length = wp.length(vec)
  if length < MJ_MINVAL:
    vec = wp.vec3(1.0, 0.0, 0.0)
  else:
    vec /= length
  return vec


@wp.kernel
def _cam_local_to_global(
  # Model:
  cam_mode: wp.array[int],
  cam_bodyid: wp.array[int],
  cam_targetbodyid: wp.array[int],
  cam_pos: wp.array2d[wp.vec3],
  cam_quat: wp.array2d[wp.quat],
  cam_poscom0: wp.array2d[wp.vec3],
  cam_pos0: wp.array2d[wp.vec3],
  cam_mat0: wp.array2d[wp.mat33],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  # Data out:
  cam_xpos_out: wp.array2d[wp.vec3],
  cam_xmat_out: wp.array2d[wp.mat33],
):
  worldid, camid = wp.tid()
  cam_pos_id = worldid % cam_pos.shape[0]
  cam_quat_id = worldid % cam_quat.shape[0]
  is_target_cam = (cam_mode[camid] == CamLightType.TARGETBODY) or (cam_mode[camid] == CamLightType.TARGETBODYCOM)
  invalid_target = is_target_cam and (cam_targetbodyid[camid] < 0)
  if invalid_target:
    bodyid = cam_bodyid[camid]
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    cam_xpos_out[worldid, camid] = xpos + math.rot_vec_quat(cam_pos[cam_pos_id, camid], xquat)
    cam_xmat_out[worldid, camid] = math.quat_to_mat(math.mul_quat(xquat, cam_quat[cam_quat_id, camid]))
  elif cam_mode[camid] == CamLightType.TRACK:
    cam_xmat_out[worldid, camid] = cam_mat0[worldid % cam_mat0.shape[0], camid]
    body_xpos = xpos_in[worldid, cam_bodyid[camid]]
    cam_xpos_out[worldid, camid] = body_xpos + cam_pos0[worldid % cam_pos0.shape[0], camid]
  elif cam_mode[camid] == CamLightType.TRACKCOM:
    cam_xmat_out[worldid, camid] = cam_mat0[worldid % cam_mat0.shape[0], camid]
    cam_xpos_out[worldid, camid] = (
      subtree_com_in[worldid, cam_bodyid[camid]] + cam_poscom0[worldid % cam_poscom0.shape[0], camid]
    )
  elif cam_mode[camid] == CamLightType.TARGETBODY or cam_mode[camid] == CamLightType.TARGETBODYCOM:
    bodyid = cam_bodyid[camid]
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    cam_xpos_out[worldid, camid] = xpos + math.rot_vec_quat(cam_pos[cam_pos_id, camid], xquat)
    pos = xpos_in[worldid, cam_targetbodyid[camid]]
    if cam_mode[camid] == CamLightType.TARGETBODYCOM:
      pos = subtree_com_in[worldid, cam_targetbodyid[camid]]
    # zaxis = -desired camera direction, in global frame
    mat_3 = _normalize3(cam_xpos_out[worldid, camid] - pos)
    # xaxis: orthogonal to zaxis and to (0,0,1)
    mat_1 = _normalize3(wp.cross(wp.vec3(0.0, 0.0, 1.0), mat_3))
    mat_2 = _normalize3(wp.cross(mat_3, mat_1))
    # fmt: off
    cam_xmat_out[worldid, camid] = wp.mat33(
      mat_1[0], mat_2[0], mat_3[0],
      mat_1[1], mat_2[1], mat_3[1],
      mat_1[2], mat_2[2], mat_3[2]
    )
    # fmt: on
  else:
    bodyid = cam_bodyid[camid]
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    cam_xpos_out[worldid, camid] = xpos + math.rot_vec_quat(cam_pos[cam_pos_id, camid], xquat)
    cam_xmat_out[worldid, camid] = math.quat_to_mat(math.mul_quat(xquat, cam_quat[cam_quat_id, camid]))


@wp.kernel
def _light_local_to_global(
  # Model:
  light_mode: wp.array[int],
  light_bodyid: wp.array[int],
  light_targetbodyid: wp.array[int],
  light_pos: wp.array2d[wp.vec3],
  light_dir: wp.array2d[wp.vec3],
  light_poscom0: wp.array2d[wp.vec3],
  light_pos0: wp.array2d[wp.vec3],
  light_dir0: wp.array2d[wp.vec3],
  # Data in:
  xpos_in: wp.array2d[wp.vec3],
  xquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  # Data out:
  light_xpos_out: wp.array2d[wp.vec3],
  light_xdir_out: wp.array2d[wp.vec3],
):
  worldid, lightid = wp.tid()
  light_pos_id = worldid % light_pos.shape[0]
  light_dir_id = worldid % light_dir.shape[0]
  is_target_light = (light_mode[lightid] == CamLightType.TARGETBODY) or (light_mode[lightid] == CamLightType.TARGETBODYCOM)
  invalid_target = is_target_light and (light_targetbodyid[lightid] < 0)
  if invalid_target:
    bodyid = light_bodyid[lightid]
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    light_xpos_out[worldid, lightid] = xpos + math.rot_vec_quat(light_pos[light_pos_id, lightid], xquat)
    light_xdir_out[worldid, lightid] = math.rot_vec_quat(light_dir[light_dir_id, lightid], xquat)
    return
  elif light_mode[lightid] == CamLightType.TRACK:
    light_xdir_out[worldid, lightid] = light_dir0[worldid % light_dir0.shape[0], lightid]
    body_xpos = xpos_in[worldid, light_bodyid[lightid]]
    light_xpos_out[worldid, lightid] = body_xpos + light_pos0[worldid % light_pos0.shape[0], lightid]
  elif light_mode[lightid] == CamLightType.TRACKCOM:
    light_xdir_out[worldid, lightid] = light_dir0[worldid % light_dir0.shape[0], lightid]
    light_xpos_out[worldid, lightid] = (
      subtree_com_in[worldid, light_bodyid[lightid]] + light_poscom0[worldid % light_poscom0.shape[0], lightid]
    )
  elif light_mode[lightid] == CamLightType.TARGETBODY or light_mode[lightid] == CamLightType.TARGETBODYCOM:
    bodyid = light_bodyid[lightid]
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    light_xpos_out[worldid, lightid] = xpos + math.rot_vec_quat(light_pos[light_pos_id, lightid], xquat)
    pos = xpos_in[worldid, light_targetbodyid[lightid]]
    if light_mode[lightid] == CamLightType.TARGETBODYCOM:
      pos = subtree_com_in[worldid, light_targetbodyid[lightid]]
    light_xdir_out[worldid, lightid] = pos - light_xpos_out[worldid, lightid]
  else:
    bodyid = light_bodyid[lightid]
    xpos = xpos_in[worldid, bodyid]
    xquat = xquat_in[worldid, bodyid]
    light_xpos_out[worldid, lightid] = xpos + math.rot_vec_quat(light_pos[light_pos_id, lightid], xquat)
    light_xdir_out[worldid, lightid] = math.rot_vec_quat(light_dir[light_dir_id, lightid], xquat)

  light_xdir_out[worldid, lightid] = _normalize3(light_xdir_out[worldid, lightid])


@event_scope
def camlight(m: Model, d: Data):
  """Computes camera and light positions and orientations.

  Updates the global positions and orientations for all cameras and lights in the model,
  including special handling for tracking and target modes.
  """
  wp.launch(
    _cam_local_to_global,
    dim=(d.nworld, m.ncam),
    inputs=[
      m.cam_mode,
      m.cam_bodyid,
      m.cam_targetbodyid,
      m.cam_pos,
      m.cam_quat,
      m.cam_poscom0,
      m.cam_pos0,
      m.cam_mat0,
      d.xpos,
      d.xquat,
      d.subtree_com,
    ],
    outputs=[d.cam_xpos, d.cam_xmat],
  )
  wp.launch(
    _light_local_to_global,
    dim=(d.nworld, m.nlight),
    inputs=[
      m.light_mode,
      m.light_bodyid,
      m.light_targetbodyid,
      m.light_pos,
      m.light_dir,
      m.light_poscom0,
      m.light_pos0,
      m.light_dir0,
      d.xpos,
      d.xquat,
      d.subtree_com,
    ],
    outputs=[d.light_xpos, d.light_xdir],
  )


@cache_kernel
def _crb_subtree(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    body_subtreenum: wp.array[int],
    # Data in:
    cinert_in: wp.array2d[vec10],
    tree_awake_in: wp.array2d[int],
    # Data out:
    crb_out: wp.array2d[vec10],
  ):
    """Sums cinert over the subtree, the contiguous body range [b, b + body_subtreenum[b])."""
    worldid, bodyid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    crb = cinert_in[worldid, bodyid]
    if bodyid != 0:  # crb does not accumulate into the world body
      for j in range(bodyid + 1, bodyid + body_subtreenum[bodyid]):
        crb += cinert_in[worldid, j]
    crb_out[worldid, bodyid] = crb

  return kernel


@cache_kernel
def _M(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    jnt_actuatorid: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_jntid: wp.array[int],
    dof_parentid: wp.array[int],
    dof_treeid: wp.array[int],
    dof_armature: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_armature: wp.array2d[float],
    actuator_gear: wp.array2d[wp.spatial_vector],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    cdof_in: wp.array2d[wp.spatial_vector],
    crb_in: wp.array2d[vec10],
    tree_awake_in: wp.array2d[int],
    # Data out:
    M_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
        return
    bodyid = dof_bodyid[dofid]
    rowadr = M_rowadr[dofid]
    madr_ij = rowadr + M_rownnz[dofid] - 1

    # precompute buf = crb_body_i * cdof_i
    cdof = cdof_in[worldid, dofid]
    buf = math.inert_vec(crb_in[worldid, bodyid], cdof)

    # M(i,i): armature inertia plus the dof's own term
    M_out[worldid, madr_ij] = util_misc.dof_armature_total(
      jnt_actuatorid,
      dof_jntid,
      dof_armature,
      actuator_trntype,
      actuator_trnid,
      actuator_armature,
      actuator_gear,
      worldid,
      dofid,
    ) + wp.dot(cdof, buf)

    # sparse backward pass over the ancestors stored in this row; rows of simple dofs are
    # diagonal-only, so stop at the row start instead of walking into the previous row
    madr_ij -= 1
    dofid = dof_parentid[dofid]
    while dofid >= 0 and madr_ij >= rowadr:
      M_out[worldid, madr_ij] = wp.dot(cdof_in[worldid, dofid], buf)
      madr_ij -= 1
      dofid = dof_parentid[dofid]

  return kernel


@event_scope
def crb(m: Model, d: Data):
  """Computes composite rigid body inertias for each body and the joint-space inertia matrix.

  Sums each body's com-based inertia over its subtree and computes the joint-space inertia matrix
  in either sparse or dense format, depending on model options.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _crb_subtree(enable_sleep),
    dim=(d.nworld, m.nbody),
    inputs=[m.body_subtree_treeid, m.body_subtreenum, d.cinert, d.tree_awake],
    outputs=[d.crb],
  )

  wp.launch(
    _M(enable_sleep),
    dim=(d.nworld, m.nv),
    inputs=[
      m.jnt_actuatorid,
      m.dof_bodyid,
      m.dof_jntid,
      m.dof_parentid,
      m.dof_treeid,
      m.dof_armature,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_armature,
      m.actuator_gear,
      m.M_rownnz,
      m.M_rowadr,
      d.cdof,
      d.crb,
      d.tree_awake,
    ],
    outputs=[d.M],
  )


@cache_kernel
def _tendon_armature(nM: int, enable_sleep: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nM

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    dof_parentid: wp.array[int],
    dof_treeid: wp.array[int],
    tendon_actuatorid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_armature: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_armature: wp.array2d[float],
    actuator_gear: wp.array2d[wp.spatial_vector],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    ten_J_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Data out:
    M_out: wp.array2d[float],
  ):
    worldid, tenid = wp.tid()

    armature = util_misc.tendon_armature_total(
      tendon_actuatorid, tendon_armature, actuator_trntype, actuator_trnid, actuator_armature, actuator_gear, worldid, tenid
    )
    if armature == 0.0:
      return

    rownnz = ten_J_rownnz[tenid]
    rowadr = ten_J_rowadr[tenid]

    for dofid_sparse in range(rownnz):
      sparseid = rowadr + dofid_sparse
      dofid = ten_J_colind[sparseid]
      if wp.static(enable_sleep):
        if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
          continue

      ten_Ji = ten_J_in[worldid, sparseid]
      if ten_Ji == 0.0:
        continue

      # walk the row's entries from the diagonal backward over ancestors
      armature_Ji = armature * ten_Ji
      madr_ij = M_rowadr[dofid] + M_rownnz[dofid] - 1

      # sparse backward pass over ancestors
      dofidi = dofid
      ptr = dofid_sparse
      while dofid >= 0 and ptr >= 0:
        if dofid == dofidi:
          ten_Jj = ten_Ji
        else:
          # scan pointer backward to find matching colind entry
          while ptr >= 0:
            sparseid = rowadr + ptr
            if ten_J_colind[sparseid] <= dofid:
              break
            ptr -= 1
          if ptr >= 0 and ten_J_colind[sparseid] == dofid:
            ten_Jj = ten_J_in[worldid, sparseid]
          else:
            ten_Jj = float(0.0)

        if ten_Jj != 0.0:
          wp.atomic_add(M_out[worldid], madr_ij, armature_Ji * ten_Jj)
        madr_ij -= 1
        dofid = dof_parentid[dofid]

  return kernel


@event_scope
def tendon_armature(m: Model, d: Data):
  """Add tendon armature to M."""
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _tendon_armature(m.nM if det_atomics else 0, enable_sleep, det_atomics),
    dim=(d.nworld, m.ntendon),
    inputs=[
      m.dof_parentid,
      m.dof_treeid,
      m.tendon_actuatorid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.tendon_armature,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_armature,
      m.actuator_gear,
      m.M_rownnz,
      m.M_rowadr,
      d.ten_J,
      d.tree_awake,
    ],
    outputs=[d.M],
  )


@wp.kernel
def _copy_M_sparse_awake(
  # Model:
  dof_treeid: wp.array[int],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  tree_awake_in: wp.array2d[int],
  # Out:
  L_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
    return
  rowadr = M_rowadr[dofid]
  for j in range(M_rownnz[dofid]):
    L_out[worldid, rowadr + j] = M_in[worldid, rowadr + j]


def copy_M_awake(m: Model, d: Data, M_out: wp.array2d[float], M_in: Optional[wp.array2d[float]] = None):
  """Copies awake rows of M into M_out, leaving sleeping rows untouched."""
  wp.launch(
    _copy_M_sparse_awake,
    dim=(d.nworld, m.nv),
    inputs=[m.dof_treeid, m.M_rownnz, m.M_rowadr, d.M if M_in is None else M_in, d.tree_awake],
    outputs=[M_out],
  )


@cache_kernel
def _factor_LD_sparse_fused(enable_sleep: bool = False):
  """Gather descendant contributions; requires contiguous subtrees and full ancestor-chain rows."""

  @wp.func_native(snippet="WP_TILE_SYNC();")
  def _syncthreads():
    pass

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    dof_subtreenum: wp.array[int],
    qLD_fused_level_adr: wp.array[int],
    qLD_fused_pair_adr: wp.array[int],
    qLD_fused_pairs: wp.array[wp.vec2i],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Out:
    L_out: wp.array2d[float],
    D_out: wp.array2d[float],
  ):
    worldid, blockid, tid = wp.tid()
    BLOCK_DIM = wp.block_dim()
    level_beg = qLD_fused_level_adr[blockid]
    level_end = qLD_fused_level_adr[blockid + 1] - 1
    if wp.static(enable_sleep):
      root = qLD_fused_pairs[qLD_fused_pair_adr[level_beg]][0]
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[root]):
        return
    matrix = M_in[worldid]
    factor = L_out[worldid]
    diagonal = D_out[worldid]

    # Keep R = D*L until normalization: R[i,j] = M[i,j] - sum_k R[k,i]*Dinv[k]*R[k,j].
    for adr in range(level_end - 1, level_beg - 1, -1):
      level = adr - level_beg
      pair_beg = qLD_fused_pair_adr[adr]
      npair = qLD_fused_pair_adr[adr + 1] - pair_beg
      if npair <= 6:
        # Narrow levels need cooperation across the long descendant gathers.
        for p in range(npair):
          pair = qLD_fused_pairs[pair_beg + p]
          row, entry = pair[0], pair[1]
          rowadr = M_rowadr[row]
          end = row + dof_subtreenum[row]
          partial = float(0.0)
          for k in range(row + 1 + tid, end, BLOCK_DIM):
            kadr = M_rowadr[k]
            partial -= factor[kadr + level] * diagonal[k] * factor[kadr + entry]
          total = wp.tile_sum(wp.tile(partial))[0]
          if tid == 0:
            value = matrix[rowadr + entry] + total
            factor[rowadr + entry] = value
            if entry == level:
              diagonal[row] = 1.0 / value
      else:
        for p in range(tid, npair, BLOCK_DIM):
          pair = qLD_fused_pairs[pair_beg + p]
          row, entry = pair[0], pair[1]
          rowadr = M_rowadr[row]
          value = matrix[rowadr + entry]
          end = row + dof_subtreenum[row]
          if row + 1 < end:
            kadr = M_rowadr[row + 1]
            ki = factor[kadr + level]
            inv_diag = diagonal[row + 1]
            kj = factor[kadr + entry]
            # Issue the next loads before extending the dependent sum.
            for k in range(row + 2, end):
              kadr = M_rowadr[k]
              next_ki = factor[kadr + level]
              next_inv_diag = diagonal[k]
              next_kj = factor[kadr + entry]
              value -= ki * inv_diag * kj
              ki, inv_diag, kj = next_ki, next_inv_diag, next_kj
            value -= ki * inv_diag * kj
          factor[rowadr + entry] = value
          if entry == level:
            diagonal[row] = 1.0 / value
      _syncthreads()

    # Gathers read D[k] * L[k,j]; normalize only after all levels finish.
    for p in range(qLD_fused_pair_adr[level_beg] + tid, qLD_fused_pair_adr[level_end], BLOCK_DIM):
      pair = qLD_fused_pairs[p]
      row, entry = pair[0], pair[1]
      if entry < M_rownnz[row] - 1:
        adr = M_rowadr[row] + entry
        factor[adr] = factor[adr] * diagonal[row]

  return kernel


def _factor_i_sparse(m: Model, d: Data, M: wp.array2d[float], L: wp.array2d[float], D: wp.array2d[float]):
  """Sparse L'*D*L factorization of inertia-like matrix M, assumed spd."""
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  block_dim = m.block_dim.factor_LD_sparse_fused if L.device.is_cuda else 1
  wp.launch(
    _factor_LD_sparse_fused(enable_sleep),
    dim=(d.nworld, m.qLD_fused_level_adr.size - 1, block_dim),
    inputs=[
      m.dof_treeid,
      m.M_rownnz,
      m.M_rowadr,
      m.dof_subtreenum,
      m.qLD_fused_level_adr,
      m.qLD_fused_pair_adr,
      m.qLD_fused_pairs,
      M,
      d.tree_awake,
    ],
    outputs=[L, D],
    block_dim=block_dim,
  )


@cache_kernel
def _small_cholesky_factorize_block(block_size: int, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    M_rowadr: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    block_dof: wp.array[int],
    # Out:
    D_out: wp.array2d[float],
    L_out: wp.array2d[float],
  ):
    worldid, blk = wp.tid()
    start = block_dof[blk]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[start]):
        return
    size = wp.static(block_size)
    matrix_adr = M_rowadr[start]

    factor_adr = qLD_block_adr[start]
    if factor_adr == Q_LD_BLOCK_COMPACT:
      for i in range(wp.static(block_size)):
        D_out[worldid, start + i] = 1.0 / M_in[worldid, matrix_adr + i]
    else:
      for i in range(wp.static(block_size)):
        value = M_in[worldid, matrix_adr + i * (i + 1) // 2 + i]
        for k in range(i):
          factor = L_out[worldid, factor_adr + k * size + i]
          value -= factor * factor

        diagonal_value = wp.sqrt(value)
        L_out[worldid, factor_adr + i * size + i] = diagonal_value
        diagonal_inv = 1.0 / diagonal_value

        for j in range(i + 1, size):
          value = M_in[worldid, matrix_adr + j * (j + 1) // 2 + i]
          for k in range(i):
            value -= L_out[worldid, factor_adr + k * size + i] * L_out[worldid, factor_adr + k * size + j]
          L_out[worldid, factor_adr + i * size + j] = value * diagonal_inv

  return kernel


@cache_kernel
def _tile_cholesky_factorize_block(tile: TileSet, enable_sleep: bool = False):
  # One diagonal block of `block_size` dofs per (world, block) tile group. tile_load_indexed gathers
  # the block's dense slots from CSR via a precomputed per-slot index tile (block_elemid, laid out
  # [block, slot]); structurally absent pairs carry an out-of-bounds index that reads as 0.
  # Tile shapes must be compile-time constants, so the densify is inlined per kernel (sharing via a
  # wp.func is not possible) -- keep it in sync with _tile_cholesky_factorize_solve_block.
  block_size = tile.size
  block_area = block_size * block_size

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    block_elemid: wp.array[int],
    block_dof: wp.array[int],
    # Out:
    L_out: wp.array2d[float],
  ):
    worldid, blk = wp.tid()
    start = block_dof[blk]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[start]):
        return

    idx = wp.tile_load(block_elemid, shape=(block_area,), offset=(blk * block_area,), storage="shared", bounds_check=False)
    block = wp.tile_load_indexed(M_in[worldid], idx, shape=(block_area,), storage="shared")

    L = wp.tile_reshape(block, (block_size, block_size))
    wp.tile_cholesky_inplace(L, fill_mode="upper", zero_opposite=False)
    wp.tile_store(L_out[worldid], wp.tile_reshape(L, (block_area,)), offset=(qLD_block_adr[start],))

  return kernel


def _factor_blocks(
  m: Model,
  d: Data,
  M: wp.array2d[float],
  L: wp.array2d[float],
  D: wp.array2d[float],
):
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  for tile in m.M_tiles:
    if tile.elemid.size == 0:
      wp.launch(
        _small_cholesky_factorize_block(tile.size, enable_sleep),
        dim=(d.nworld, tile.adr.size),
        inputs=[m.dof_treeid, m.M_rowadr, m.qLD_block_adr, M, d.tree_awake, tile.adr],
        outputs=[D, L],
        block_dim=m.block_dim.small_cholesky,
      )
    else:
      wp.launch_tiled(
        _tile_cholesky_factorize_block(tile, enable_sleep),
        dim=(d.nworld, tile.adr.size),
        inputs=[m.dof_treeid, m.qLD_block_adr, M, d.tree_awake, tile.elemid, tile.adr],
        outputs=[L],
        block_dim=m.block_dim.cholesky_factorize,
      )


@event_scope
def factor_m(m: Model, d: Data):
  """Factorization of inertia-like matrix M, assumed spd.

  Compact blocks use reciprocal diagonals, full small blocks use scalar Cholesky, larger dense
  blocks use tile Cholesky, and oversized blocks use sparse LDL.
  """
  if m.M_tiles:
    _factor_blocks(m, d, d.M, d.qLD, d.qLDiagInv)
  if d.qLD.shape[1] > m.qLD_block_total:
    _factor_i_sparse(m, d, d.M, d.qLD[:, m.qLD_block_total :], d.qLDiagInv)


@wp.kernel
def _cacc_world(
  # In:
  gravity: wp.array[wp.vec3],
  # Data out:
  cacc_out: wp.array2d[wp.spatial_vector],
):
  worldid = wp.tid()
  cacc_out[worldid, 0] = wp.spatial_vector(wp.vec3(0.0), -gravity[worldid % gravity.shape[0]])


def _rne_cacc_world(m: Model, d: Data):
  if m.opt.disableflags & DisableBit.GRAVITY:
    d.cacc.zero_()
  else:
    wp.launch(_cacc_world, dim=[d.nworld], inputs=[m.opt.gravity], outputs=[d.cacc])


@cache_kernel
def _cacc_branch(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    body_branches: wp.array[int],
    body_branch_start: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    qacc_in: wp.array2d[float],
    cdof_in: wp.array2d[wp.spatial_vector],
    tree_awake_in: wp.array2d[int],
    cdof_dot_in: wp.array2d[wp.spatial_vector],
    # In:
    flg_acc: bool,
    # Data out:
    cacc_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, branchid = wp.tid()

    start = body_branch_start[branchid]
    end = body_branch_start[branchid + 1]

    bodyid = body_branches[start]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[body_branches[end - 1]]):
        return

    pid = body_parentid[bodyid]
    local_cacc = cacc_out[worldid, pid]
    for i in range(start, end):
      bodyid = body_branches[i]
      dofnum = body_dofnum[bodyid]
      dofadr = body_dofadr[bodyid]
      for j in range(dofnum):
        local_cacc += cdof_dot_in[worldid, dofadr + j] * qvel_in[worldid, dofadr + j]
        if flg_acc:
          local_cacc += cdof_in[worldid, dofadr + j] * qacc_in[worldid, dofadr + j]
      cacc_out[worldid, bodyid] = local_cacc

  return kernel


def _rne_cacc_forward(m: Model, d: Data, flg_acc: bool = False, enable_sleep: bool = False):
  wp.launch(
    _cacc_branch(enable_sleep),
    dim=(d.nworld, m.nbranch),
    block_dim=m.block_dim.cacc_branch,
    inputs=[
      m.body_parentid,
      m.body_dofnum,
      m.body_dofadr,
      m.body_treeid,
      m.body_branches,
      m.body_branch_start,
      d.qvel,
      d.qacc,
      d.cdof,
      d.tree_awake,
      d.cdof_dot,
      flg_acc,
    ],
    outputs=[d.cacc],
  )


@cache_kernel
def _cfrc(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    # Data in:
    cinert_in: wp.array2d[vec10],
    tree_awake_in: wp.array2d[int],
    cvel_in: wp.array2d[wp.spatial_vector],
    cacc_in: wp.array2d[wp.spatial_vector],
    cfrc_ext_in: wp.array2d[wp.spatial_vector],
    # In:
    flg_cfrc_ext: bool,
    # Out:
    cfrc_body_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, bodyid = wp.tid()
    if bodyid == 0:
      cfrc_body_out[worldid, 0] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
      return
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[bodyid]):
        return
    cacc = cacc_in[worldid, bodyid]
    cinert = cinert_in[worldid, bodyid]
    cvel = cvel_in[worldid, bodyid]
    frc = math.inert_vec(cinert, cacc)
    frc += math.motion_cross_force(cvel, math.inert_vec(cinert, cvel))
    if flg_cfrc_ext:
      frc -= cfrc_ext_in[worldid, bodyid]

    cfrc_body_out[worldid, bodyid] = frc

  return kernel


@cache_kernel
def _cfrc_subtree(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_treeid: wp.array[int],
    body_subtreenum: wp.array[int],
    body_subtree_treeid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    cfrc_body_in: wp.array2d[wp.spatial_vector],
    # Data out:
    cfrc_int_out: wp.array2d[wp.spatial_vector],
  ):
    """Sums cfrc_body over the subtree, the contiguous body range [b, b + body_subtreenum[b])."""
    worldid, bodyid = wp.tid()
    if bodyid == 0:  # summed from the tree roots in _cfrc_world
      return
    if wp.static(enable_sleep):
      subtree_treeid = body_subtree_treeid[bodyid]
      if _tree_asleep(tree_awake_in, worldid, subtree_treeid):
        return

    frc = cfrc_body_in[worldid, bodyid]
    for j in range(bodyid + 1, bodyid + body_subtreenum[bodyid]):
      if wp.static(enable_sleep):
        # Skip sleeping descendants under static bodies spanning multiple trees, matching mj_rne.
        if subtree_treeid < 0 and _tree_asleep(tree_awake_in, worldid, body_treeid[j]):
          continue
      frc += cfrc_body_in[worldid, j]
    cfrc_int_out[worldid, bodyid] = frc

  return kernel


@wp.kernel
def _cfrc_world(
  # Model:
  nbody: int,
  body_subtreenum: wp.array[int],
  # Data in:
  cfrc_int_in: wp.array2d[wp.spatial_vector],
  # Data out:
  cfrc_int_out: wp.array2d[wp.spatial_vector],
):
  worldid = wp.tid()
  frc = wp.spatial_vector()
  rootid = int(1)
  while rootid < nbody:
    frc += cfrc_int_in[worldid, rootid]
    rootid += body_subtreenum[rootid]
  cfrc_int_out[worldid, 0] = frc


@wp.kernel(module="unique", enable_backward=False)
def _cfrc_world_tiled(
  # Data in:
  cfrc_int_in: wp.array2d[wp.spatial_vector],
  # In:
  rootid_in: wp.array[int],
  # Data out:
  cfrc_int_out: wp.array2d[wp.spatial_vector],
):
  worldid, lane = wp.tid()
  frc = wp.spatial_vector()
  nroot = rootid_in.shape[0]
  for start in range(0, nroot, WORLD_SUM_CHUNK):
    rootid = wp.tile_load(rootid_in, shape=(WORLD_SUM_CHUNK,), offset=(start,), storage="shared")
    root_frc = wp.tile_load_indexed(cfrc_int_in[worldid], rootid, shape=(WORLD_SUM_CHUNK,), storage="shared")
    if lane == 0:
      for i in range(wp.min(WORLD_SUM_CHUNK, nroot - start)):
        frc += root_frc[i]
  if lane == 0:
    cfrc_int_out[worldid, 0] = frc


def _rne_cfrc(m: Model, d: Data, flg_cfrc_ext: bool = False, cfrc_body: Optional[wp.array] = None, enable_sleep: bool = False):
  """Computes cfrc_int: each body's force plus the forces of its subtree."""
  cfrc_body = cfrc_body if cfrc_body is not None else wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector)
  wp.launch(
    _cfrc(enable_sleep),
    dim=[d.nworld, m.nbody],
    inputs=[m.body_treeid, d.cinert, d.tree_awake, d.cvel, d.cacc, d.cfrc_ext, flg_cfrc_ext],
    outputs=[cfrc_body],
  )
  wp.launch(
    _cfrc_subtree(enable_sleep),
    dim=(d.nworld, m.nbody),
    inputs=[m.body_treeid, m.body_subtreenum, m.body_subtree_treeid, d.tree_awake, cfrc_body],
    outputs=[d.cfrc_int],
  )
  if m.nbody > 1 and m.body_tree[1].shape[0] > WORLD_SUM_BLOCK:
    wp.launch_tiled(
      _cfrc_world_tiled, dim=d.nworld, inputs=[d.cfrc_int, m.body_tree[1]], outputs=[d.cfrc_int], block_dim=WORLD_SUM_BLOCK
    )
  else:
    wp.launch(_cfrc_world, dim=d.nworld, inputs=[m.nbody, m.body_subtreenum, d.cfrc_int], outputs=[d.cfrc_int])


@cache_kernel
def _qfrc_bias(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_bodyid: wp.array[int],
    dof_treeid: wp.array[int],
    # Data in:
    cdof_in: wp.array2d[wp.spatial_vector],
    tree_awake_in: wp.array2d[int],
    cfrc_int_in: wp.array2d[wp.spatial_vector],
    # Data out:
    qfrc_bias_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
        return
    bodyid = dof_bodyid[dofid]
    qfrc_bias_out[worldid, dofid] = wp.dot(cdof_in[worldid, dofid], cfrc_int_in[worldid, bodyid])

  return kernel


@event_scope
def rne(m: Model, d: Data, flg_acc: bool = False, cfrc_int_in: Optional[wp.array] = None):
  """Computes inverse dynamics using the recursive Newton-Euler algorithm.

  Computes the bias forces (`qfrc_bias`) and internal forces (`cfrc_int`) for the current state,
  including the effects of gravity and optionally joint accelerations.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    flg_acc: If True, includes joint accelerations in the computation.
    cfrc_int_in: Optional pre-allocated scratch buffer for body forces.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  _rne_cacc_world(m, d)
  _rne_cacc_forward(m, d, flg_acc=flg_acc, enable_sleep=enable_sleep)
  _rne_cfrc(m, d, cfrc_body=cfrc_int_in, enable_sleep=enable_sleep)
  wp.launch(
    _qfrc_bias(enable_sleep),
    dim=[d.nworld, m.nv],
    inputs=[m.dof_bodyid, m.dof_treeid, d.cdof, d.tree_awake, d.cfrc_int],
    outputs=[d.qfrc_bias],
  )


@wp.kernel
def _cfrc_ext(
  # Model:
  body_rootid: wp.array[int],
  # Data in:
  xfrc_applied_in: wp.array2d[wp.spatial_vector],
  xipos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  # Data out:
  cfrc_ext_out: wp.array2d[wp.spatial_vector],
):
  worldid, bodyid = wp.tid()
  if bodyid == 0:
    cfrc_ext_out[worldid, 0] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  else:
    xfrc_applied = xfrc_applied_in[worldid, bodyid]
    subtree_com = subtree_com_in[worldid, body_rootid[bodyid]]
    xipos = xipos_in[worldid, bodyid]
    cfrc_ext_out[worldid, bodyid] = support.transform_force(xfrc_applied, subtree_com - xipos)


@cache_kernel
def _cfrc_ext_equality(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_rootid: wp.array[int],
    site_bodyid: wp.array[int],
    eq_type: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_objtype: wp.array[int],
    eq_data: wp.array2d[vec12],
    # Data in:
    nefc_in: wp.array[int],
    xpos_in: wp.array2d[wp.vec3],
    xquat_in: wp.array2d[wp.quat],
    site_xpos_in: wp.array2d[wp.vec3],
    site_xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_force_in: wp.array2d[float],
    # Data out:
    cfrc_ext_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, efcid = wp.tid()

    # connects and welds are found by their first row: rows may be in island order, not by type
    nefc = wp.min(nefc_in[worldid], efc_force_in.shape[1])
    if efcid >= nefc or efc_type_in[worldid, efcid] != ConstraintType.EQUALITY:
      return
    id = efc_id_in[worldid, efcid]
    if efcid > 0:
      if efc_type_in[worldid, efcid - 1] == ConstraintType.EQUALITY and efc_id_in[worldid, efcid - 1] == id:
        return
    is_connect = eq_type[id] == EqType.CONNECT
    if not is_connect and eq_type[id] != EqType.WELD:
      return
    # rows past njmax are dropped
    if efcid + wp.where(is_connect, 3, 6) > nefc:
      return

    cfrc_force = wp.vec3(
      efc_force_in[worldid, efcid + 0],
      efc_force_in[worldid, efcid + 1],
      efc_force_in[worldid, efcid + 2],
    )

    eq_data_ = eq_data[worldid % eq_data.shape[0], id]
    body_semantic = eq_objtype[id] == ObjType.BODY

    obj1 = eq_obj1id[id]
    obj2 = eq_obj2id[id]

    if body_semantic:
      bodyid1 = obj1
      bodyid2 = obj2
    else:
      bodyid1 = site_bodyid[obj1]
      bodyid2 = site_bodyid[obj2]

    if is_connect:
      cfrc_torque = wp.vec3(0.0, 0.0, 0.0)  # no torque from connect
    else:
      force_torque = wp.vec3(
        efc_force_in[worldid, efcid + 3],
        efc_force_in[worldid, efcid + 4],
        efc_force_in[worldid, efcid + 5],
      )
      if body_semantic:
        relpose = wp.quat(eq_data_[6], eq_data_[7], eq_data_[8], eq_data_[9])
        q0 = math.mul_quat(xquat_in[worldid, bodyid1], relpose)
        q1 = xquat_in[worldid, bodyid2]
      else:
        q0 = site_xquat_in[worldid, obj1]
        q1 = site_xquat_in[worldid, obj2]

      quat = math.mul_quat(math.quat_mul_axis(q1, force_torque), math.quat_inv(q0))
      cfrc_torque = (0.5 * eq_data_[10]) * wp.vec3(quat[1], quat[2], quat[3])

    # body 1
    if bodyid1:
      if body_semantic:
        if is_connect:
          offset = wp.vec3(eq_data_[0], eq_data_[1], eq_data_[2])
        else:
          offset = wp.vec3(eq_data_[3], eq_data_[4], eq_data_[5])

        # transform point on body1: local -> global
        pos = math.quat_to_mat(xquat_in[worldid, bodyid1]) @ offset + xpos_in[worldid, bodyid1]
      else:
        pos = site_xpos_in[worldid, obj1]

      # subtree CoM-based torque_force vector
      newpos = subtree_com_in[worldid, body_rootid[bodyid1]]

      dif = newpos - pos
      cfrc_com = wp.spatial_vector(cfrc_torque - wp.cross(dif, cfrc_force), cfrc_force)

      # apply (opposite for body 1)
      wp.atomic_add(cfrc_ext_out[worldid], bodyid1, cfrc_com)

    # body 2
    if bodyid2:
      if body_semantic:
        if is_connect:
          offset = wp.vec3(eq_data_[3], eq_data_[4], eq_data_[5])
        else:
          offset = wp.vec3(eq_data_[0], eq_data_[1], eq_data_[2])

        # transform point on body2: local -> global
        pos = math.quat_to_mat(xquat_in[worldid, bodyid2]) @ offset + xpos_in[worldid, bodyid2]
      else:
        pos = site_xpos_in[worldid, obj2]

      # subtree CoM-based torque_force vector
      newpos = subtree_com_in[worldid, body_rootid[bodyid2]]

      dif = newpos - pos
      cfrc_com = wp.spatial_vector(cfrc_torque - wp.cross(dif, cfrc_force), cfrc_force)

      # apply
      wp.atomic_sub(cfrc_ext_out[worldid], bodyid2, cfrc_com)

  return kernel


@wp.func
def transform_force(force: wp.vec3, torque: wp.vec3, offset: wp.vec3) -> wp.spatial_vector:
  torque -= wp.cross(offset, force)
  return wp.spatial_vector(torque, force)


@cache_kernel
def _cfrc_ext_contact(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_cone: int,
    body_rootid: wp.array[int],
    geom_bodyid: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    contact_pos_in: wp.array[wp.vec3],
    contact_frame_in: wp.array[wp.mat33],
    contact_friction_in: wp.array[vec5],
    contact_dim_in: wp.array[int],
    contact_geom_in: wp.array[wp.vec2i],
    contact_efc_address_in: wp.array2d[int],
    contact_worldid_in: wp.array[int],
    contact_adhesion_in: wp.array[float],
    efc_force_in: wp.array2d[float],
    nacon_in: wp.array[int],
    # Data out:
    cfrc_ext_out: wp.array2d[wp.spatial_vector],
  ):
    contactid = wp.tid()

    if contactid >= nacon_in[0]:
      return

    # skip excluded contacts
    if contact_efc_address_in[contactid, 0] < 0:
      return

    # skip contact involving flex
    geom = contact_geom_in[contactid]
    if geom[0] < 0 or geom[1] < 0:
      return

    id1 = geom_bodyid[geom[0]]
    id2 = geom_bodyid[geom[1]]

    if id1 == 0 and id2 == 0:
      return

    worldid = contact_worldid_in[contactid]

    # contact force in world frame
    force = support.contact_force_fn(
      opt_cone,
      contact_frame_in,
      contact_friction_in,
      contact_dim_in,
      contact_efc_address_in,
      contact_adhesion_in,
      efc_force_in,
      nacon_in,
      worldid,
      contactid,
      to_world_frame=True,
    )

    pos = contact_pos_in[contactid]

    # contact force on bodies
    if id1:
      com1 = subtree_com_in[worldid, body_rootid[id1]]
      wp.atomic_sub(cfrc_ext_out[worldid], id1, support.transform_force(force, com1 - pos))

    if id2:
      com2 = subtree_com_in[worldid, body_rootid[id2]]
      wp.atomic_add(cfrc_ext_out[worldid], id2, support.transform_force(force, com2 - pos))

  return kernel


@cache_kernel
def _cfrc_ext_tendon_constraint(capstan: bool, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    eq_type: wp.array[int],
    eq_obj1id: wp.array[int],
    eq_obj2id: wp.array[int],
    eq_data: wp.array2d[vec12],
    tendon_range: wp.array2d[wp.vec2],
    tendon_margin: wp.array2d[float],
    tendon_length0: wp.array2d[float],
    # Data in:
    nefc_in: wp.array[int],
    ten_length_in: wp.array2d[float],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_force_in: wp.array2d[float],
    # Out:
    ten_frc_out: wp.array2d[float],
    cap_f_out: wp.array2d[float],
  ):
    worldid, efcid = wp.tid()
    if efcid >= nefc_in[worldid]:
      return

    efc_force = efc_force_in[worldid, efcid]
    if efc_force == 0.0:
      return

    efc_type = efc_type_in[worldid, efcid]

    if wp.static(capstan):
      if efc_type == ConstraintType.FRICTION_CAPSTAN:
        cap_f_out[worldid, efc_id_in[worldid, efcid]] = efc_force
        return

    if efc_type == ConstraintType.EQUALITY:
      eqid = efc_id_in[worldid, efcid]
      if eq_type[eqid] != EqType.TENDON:
        return
      obj1 = eq_obj1id[eqid]
      obj2 = eq_obj2id[eqid]
      wp.atomic_add(ten_frc_out[worldid], obj1, efc_force)
      if obj2 >= 0:
        dif = ten_length_in[worldid, obj2] - tendon_length0[worldid % tendon_length0.shape[0], obj2]
        eq_data_ = eq_data[worldid % eq_data.shape[0], eqid]
        _, deriv = util_misc.equality_polynomial(eq_data_, dif)
        wp.atomic_sub(ten_frc_out[worldid], obj2, deriv * efc_force)
      return

    if efc_type == ConstraintType.FRICTION_TENDON:
      tenid = efc_id_in[worldid, efcid]
      wp.atomic_add(ten_frc_out[worldid], tenid, efc_force)
      return

    if efc_type == ConstraintType.LIMIT_TENDON:
      tenid = efc_id_in[worldid, efcid]
      tenrange = tendon_range[worldid % tendon_range.shape[0], tenid]
      tenmargin = tendon_margin[worldid % tendon_margin.shape[0], tenid]
      length = ten_length_in[worldid, tenid]
      # the lower limit row, if active, precedes the upper limit row
      lower = length - tenrange[0] < tenmargin and not is_repeated_fixed_support_efc(efc_type_in, efc_id_in, worldid, efcid)
      scl = wp.where(lower, 1.0, -1.0)
      wp.atomic_add(ten_frc_out[worldid], tenid, scl * efc_force)

  return kernel


@cache_kernel
def _cfrc_ext_tendon_actuator(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    actuator_force_in: wp.array2d[float],
    # Out:
    ten_frc_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()
    if actuator_trntype[actid] != TrnType.TENDON:
      return

    force = actuator_force_in[worldid, actid]
    if force == 0.0:
      return
    tenid = actuator_trnid[actid][0]
    gear = actuator_gear[worldid % actuator_gear.shape[0], actid][0]
    wp.atomic_add(ten_frc_out[worldid], tenid, force * gear)

  return kernel


@wp.func
def _capstan_group_force(
  # Data in:
  cap_weight_in: wp.array2d[float],
  # In:
  cap_f_in: wp.array2d[float],
  worldid: int,
  base: float,
  capadr: int,
  capnum: int,
  grp: int,
) -> float:
  """Computes tendon force in group grp without shifting through segment 0."""
  for b in range(grp):
    coeff = cap_weight_in[worldid, capadr + b] - 1.0
    if coeff != 0.0:
      base += coeff * cap_f_in[worldid, capadr + b]
  for k in range(capnum - grp):
    b = capnum - 1 - k
    weight = cap_weight_in[worldid, capadr + b]
    if weight != 0.0:
      base += weight * cap_f_in[worldid, capadr + b]
  return base


@cache_kernel
def _cfrc_ext_spatial_tendon(nwrap: int, enable_sleep: bool = False, capstan: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4 * nwrap

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    ntree: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    dof_jntid: wp.array[int],
    geom_bodyid: wp.array[int],
    site_bodyid: wp.array[int],
    tendon_type: wp.array[int],
    tendon_adr: wp.array[int],
    tendon_num: wp.array[int],
    tendon_capadr: wp.array[int],
    tendon_capnum: wp.array[int],
    tendon_actuatorid: wp.array[int],
    tendon_plasticadr: wp.array[int],
    tendon_treenum: wp.array[int],
    tendon_treeid: wp.array[wp.vec2i],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_stiffness: wp.array2d[float],
    tendon_stiffnesspoly: wp.array2d[wp.vec2],
    tendon_damping: wp.array2d[float],
    tendon_dampingpoly: wp.array2d[wp.vec2],
    tendon_armature: wp.array2d[float],
    tendon_lengthspring: wp.array2d[wp.vec2],
    wrap_type: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    wrap_capstan: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_damping: wp.array2d[float],
    actuator_dampingpoly: wp.array2d[wp.vec2],
    actuator_armature: wp.array2d[float],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    ntree_awake_in: wp.array[int],
    qvel_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    qacc_in: wp.array2d[float],
    site_xpos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    ten_wrapadr_in: wp.array2d[int],
    ten_wrapnum_in: wp.array2d[int],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    wrap_obj_in: wp.array2d[wp.vec2i],
    wrap_xpos_in: wp.array2d[wp.spatial_vector],
    cap_weight_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    ten_velocity_in: wp.array2d[float],
    cvel_in: wp.array2d[wp.spatial_vector],
    cdof_dot_in: wp.array2d[wp.spatial_vector],
    # In:
    dsbl_spring: bool,
    dsbl_damper: bool,
    ten_frc_in: wp.array2d[float],
    cap_f_in: wp.array2d[float],
    # Data out:
    cfrc_ext_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, tenid = wp.tid()

    # fixed tendon: acts through the joints
    if tendon_type[tenid] == TendonType.FIXED:
      return

    # Match MuJoCo C mj_rnePostConstraint: skip sleeping spatial tendons (no active path).
    if wp.static(enable_sleep):
      if ntree_awake_in[worldid] < ntree:
        treenum = tendon_treenum[tenid]
        if treenum == 1:
          if _tree_asleep(tree_awake_in, worldid, tendon_treeid[tenid][0]):
            return
        elif treenum == 2:
          tid = tendon_treeid[tenid]
          if _tree_asleep(tree_awake_in, worldid, tid[0]) and _tree_asleep(tree_awake_in, worldid, tid[1]):
            return

    frc = ten_frc_in[worldid, tenid]

    # ten_frc += spring and damper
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
      TendonType.SPATIAL,
      dsbl_spring,
      dsbl_damper,
      frc,
    )

    # ten_frc -= armature * tendon acceleration: reaction of the armature inertia
    armature = util_misc.tendon_armature_total(
      tendon_actuatorid, tendon_armature, actuator_trntype, actuator_trnid, actuator_armature, actuator_gear, worldid, tenid
    )
    if armature != 0.0:
      # tendon acceleration: Jdot' * qvel + J' * qacc
      acc = _tendon_dot(
        body_parentid,
        body_rootid,
        body_dofnum,
        body_dofadr,
        jnt_type,
        jnt_dofadr,
        dof_jntid,
        site_bodyid,
        tendon_type,
        tendon_adr,
        tendon_num,
        ten_J_rownnz,
        ten_J_rowadr,
        ten_J_colind,
        wrap_type,
        wrap_objid,
        wrap_prm,
        qvel_in,
        site_xpos_in,
        subtree_com_in,
        cdof_in,
        cvel_in,
        cdof_dot_in,
        worldid,
        tenid,
      )
      rownnz = ten_J_rownnz[tenid]
      rowadr = ten_J_rowadr[tenid]
      for i in range(rownnz):
        sparseid = rowadr + i
        acc += ten_J_in[worldid, sparseid] * qacc_in[worldid, ten_J_colind[sparseid]]
      frc -= armature * acc

    # capstan friction: compute group 0 force directly without shifting through segment 0
    base_frc = frc
    capadr = int(0)
    capnum = int(0)
    if wp.static(capstan):
      capadr = tendon_capadr[tenid]
      capnum = tendon_capnum[tenid]
      if capnum > 0:
        frc = _capstan_group_force(cap_weight_in, cap_f_in, worldid, base_frc, capadr, capnum, 0)

    if base_frc == 0.0 and capnum == 0:
      return

    adr = tendon_adr[tenid]
    num = tendon_num[tenid]
    p = ten_wrapadr_in[worldid, tenid]
    pend = p + ten_wrapnum_in[worldid, tenid]
    scaled_frc = frc
    prevbody = int(-1)
    prevpnt = wp.vec3(0.0)
    prevcom = wp.vec3(0.0)
    grp = int(0)

    for j_offset in range(num):
      j = adr + j_offset
      wtype = wrap_type[j]
      objid = wrap_objid[j]

      # pulley: divides the force in the next branch, skip its marker in the path
      if wtype == WrapType.PULLEY:
        scaled_frc = math.safe_div(frc, wrap_prm[worldid % wrap_prm.shape[0], j])
        prevbody = -1
        p += 1
        continue

      # site: one point; geom: two points if the tendon wraps around it
      npnt = int(0)
      body = int(0)
      if wtype == WrapType.SITE:
        npnt = 1
        body = site_bodyid[objid]
      else:
        body = geom_bodyid[objid]
        if p < pend and wrap_obj_in[worldid, p // 2][p % 2] == objid:
          npnt = 2

      com = wp.vec3(0.0)
      if npnt > 0 and body != 0:
        com = subtree_com_in[worldid, body_rootid[body]]

      for k in range(2):
        if k >= npnt:
          continue

        wrap_pos = wrap_xpos_in[worldid, p // 2]
        pnt = wp.where(p % 2 == 0, wp.spatial_top(wrap_pos), wp.spatial_bottom(wrap_pos))
        if prevbody >= 0 and body != prevbody and scaled_frc != 0.0:
          diff = pnt - prevpnt
          vec, norm = math.normalize_with_norm(diff)
          if norm > 0.0:
            force = vec * scaled_frc
            if body != 0:
              wp.atomic_add(cfrc_ext_out[worldid], body, wp.spatial_vector(-wp.cross(com - pnt, force), force))
            if prevbody != 0:
              wp.atomic_sub(
                cfrc_ext_out[worldid],
                prevbody,
                wp.spatial_vector(-wp.cross(prevcom - prevpnt, force), force),
              )
        prevbody = body
        prevpnt = pnt
        prevcom = com
        p += 1

      # step the force across a frictional bend (site or wrapping geom)
      if wp.static(capstan):
        if grp < capnum and wtype != WrapType.SPOOL and j_offset > 0 and j_offset < num - 1:
          if wrap_capstan[worldid % wrap_capstan.shape[0], j] > 0.0:
            grp += 1
            scaled_frc = _capstan_group_force(cap_weight_in, cap_f_in, worldid, base_frc, capadr, capnum, grp)

  return kernel


@event_scope
def rne_postconstraint(
  m: Model,
  d: Data,
  ten_frc: Optional[wp.array] = None,
  cfrc_body: Optional[wp.array] = None,
  cap_f: Optional[wp.array] = None,
):
  """Computes the recursive Newton-Euler algorithm after constraints are applied.

  Computes `cacc`, `cfrc_ext`, and `cfrc_int`, including the effects of applied forces, equality
  constraints, contacts, and spatial tendons.
  """
  # cfrc_ext = perturb
  wp.launch(
    _cfrc_ext,
    dim=(d.nworld, m.nbody),
    inputs=[m.body_rootid, d.xfrc_applied, d.xipos, d.subtree_com],
    outputs=[d.cfrc_ext],
  )

  # Equality constraint forces - only if model has equality constraints
  if m.neq > 0:
    wp.launch(
      _cfrc_ext_equality(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, d.njmax),  # TODO(team): launch over max equality constraints
      inputs=[
        m.body_rootid,
        m.site_bodyid,
        m.eq_type,
        m.eq_obj1id,
        m.eq_obj2id,
        m.eq_objtype,
        m.eq_data,
        d.nefc,
        d.xpos,
        d.xquat,
        d.site_xpos,
        d.site_xquat,
        d.subtree_com,
        d.efc.type,
        d.efc.id,
        d.efc.force,
      ],
      outputs=[d.cfrc_ext],
    )

  # cfrc_ext += contacts
  wp.launch(
    _cfrc_ext_contact(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
    dim=(d.naconmax,),
    inputs=[
      m.opt.cone,
      m.body_rootid,
      m.geom_bodyid,
      d.subtree_com,
      d.contact.pos,
      d.contact.frame,
      d.contact.friction,
      d.contact.dim,
      d.contact.geom,
      d.contact.efc_address,
      d.contact.worldid,
      d.contact.adhesion,
      d.efc.force,
      d.nacon,
    ],
    outputs=[d.cfrc_ext],
  )

  # cfrc_ext += spatial tendons
  if m.ntendon > 0:
    if ten_frc is None:
      ten_frc = wp.zeros((d.nworld, m.ntendon), dtype=float)
    else:
      ten_frc.zero_()
    if cap_f is None:
      cap_f = wp.zeros((d.nworld, m.ncap), dtype=float) if m.ncap else wp.empty((d.nworld, 0), dtype=float)
    elif m.ncap:
      cap_f.zero_()

    wp.launch(
      _cfrc_ext_tendon_constraint(bool(m.ncap), bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, d.njmax),
      inputs=[
        m.eq_type,
        m.eq_obj1id,
        m.eq_obj2id,
        m.eq_data,
        m.tendon_range,
        m.tendon_margin,
        m.tendon_length0,
        d.nefc,
        d.ten_length,
        d.efc.type,
        d.efc.id,
        d.efc.force,
      ],
      outputs=[ten_frc, cap_f],
    )

    wp.launch(
      _cfrc_ext_tendon_actuator(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
      dim=(d.nworld, m.nactuator),
      inputs=[
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_gear,
        d.actuator_force,
      ],
      outputs=[ten_frc],
    )

    dsbl_spring = bool(m.opt.disableflags & DisableBit.SPRING)
    dsbl_damper = bool(m.opt.disableflags & DisableBit.DAMPER)

    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    wp.launch(
      _cfrc_ext_spatial_tendon(
        m.nwrap if det_atomics else 0, bool(m.opt.enableflags & EnableBit.SLEEP), bool(m.ncap), det_atomics
      ),
      dim=(d.nworld, m.ntendon),
      inputs=[
        m.ntree,
        m.body_parentid,
        m.body_rootid,
        m.body_dofnum,
        m.body_dofadr,
        m.jnt_type,
        m.jnt_dofadr,
        m.dof_jntid,
        m.geom_bodyid,
        m.site_bodyid,
        m.tendon_type,
        m.tendon_adr,
        m.tendon_num,
        m.tendon_capadr,
        m.tendon_capnum,
        m.tendon_actuatorid,
        m.tendon_plasticadr,
        m.tendon_treenum,
        m.tendon_treeid,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.tendon_stiffness,
        m.tendon_stiffnesspoly,
        m.tendon_damping,
        m.tendon_dampingpoly,
        m.tendon_armature,
        m.tendon_lengthspring,
        m.wrap_type,
        m.wrap_objid,
        m.wrap_prm,
        m.wrap_capstan,
        m.actuator_trntype,
        m.actuator_trnid,
        m.actuator_damping,
        m.actuator_dampingpoly,
        m.actuator_armature,
        m.actuator_gear,
        d.ntree_awake,
        d.qvel,
        d.plastic,
        d.qacc,
        d.site_xpos,
        d.subtree_com,
        d.cdof,
        d.ten_wrapadr,
        d.ten_wrapnum,
        d.ten_J,
        d.ten_length,
        d.wrap_obj,
        d.wrap_xpos,
        d.cap_weight,
        d.tree_awake,
        d.ten_velocity,
        d.cvel,
        d.cdof_dot,
        dsbl_spring,
        dsbl_damper,
        ten_frc,
        cap_f,
      ],
      outputs=[d.cfrc_ext],
    )

  # forward pass over bodies: compute cacc, cfrc_int
  _rne_cacc_world(m, d)
  _rne_cacc_forward(m, d, flg_acc=True)

  # cfrc_body = cinert * cacc + cvel x (cinert * cvel)
  _rne_cfrc(m, d, flg_cfrc_ext=True, cfrc_body=cfrc_body)


@wp.func
def _accumulate_jac_dot_chain(
  # Model:
  body_parentid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  jnt_type: wp.array[int],
  jnt_dofadr: wp.array[int],
  dof_jntid: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  cdof_in: wp.array2d[wp.spatial_vector],
  cvel_in: wp.array2d[wp.spatial_vector],
  cdof_dot_in: wp.array2d[wp.spatial_vector],
  # In:
  offset: wp.vec3,
  pvel_lin: wp.vec3,
  dpnt: wp.vec3,
  dvel: wp.vec3,
  bodyid: int,
  stop_bodyid: int,
  rowadr: int,
  rownnz: int,
  scale: float,
  worldid: int,
) -> float:
  """Walk body chain from bodyid up to stop_bodyid (exclusive), accumulate Jdot' * qvel."""
  dot = float(0.0)
  ptr = rownnz - 1
  bid = bodyid
  while bid > 0 and bid != stop_bodyid:
    bdofadr = body_dofadr[bid]
    bdofnum = body_dofnum[bid]
    # iterate DOFs in this body in descending order
    for k_rev in range(bdofnum):
      dof = bdofadr + bdofnum - 1 - k_rev
      # scan pointer backward to find matching colind entry
      while ptr >= 0:
        sparseid = rowadr + ptr
        if ten_J_colind[sparseid] <= dof:
          break
        ptr -= 1
      if ptr >= 0 and ten_J_colind[sparseid] == dof:
        cdof = cdof_in[worldid, dof]
        cdof_ang = wp.spatial_top(cdof)
        cdof_lin = wp.spatial_bottom(cdof)
        cdof_dot = cdof_dot_in[worldid, dof]

        # quaternion override: use cvel of DOF's body (which is bid)
        dofjntid = dof_jntid[dof]
        jnttype = jnt_type[dofjntid]
        jntdofadr = jnt_dofadr[dofjntid]
        if (jnttype == JointType.BALL) or ((jnttype == JointType.FREE) and dof >= jntdofadr + 3):
          cdof_dot = math.motion_cross(cvel_in[worldid, bid], cdof)

        # jacp_dot (from jac_dot_dof) and jacp (from jac_dof)
        jacp_dot = wp.spatial_bottom(cdof_dot) + wp.cross(wp.spatial_top(cdof_dot), offset) + wp.cross(cdof_ang, pvel_lin)
        jacp = cdof_lin + wp.cross(cdof_ang, offset)

        # combined: dot(jacdot, dpnt) + dot(jac, dvel)
        Jdot = (wp.dot(jacp_dot, dpnt) + wp.dot(jacp, dvel)) * scale
        dot += Jdot * qvel_in[worldid, dof]
    bid = body_parentid[bid]
  return dot


@wp.func
def _body_lca(body_parentid: wp.array[int], b0: int, b1: int) -> int:
  while b0 != b1:
    if b0 > b1:
      b0 = body_parentid[b0]
    else:
      b1 = body_parentid[b1]
  return b0


@wp.func
def _tendon_dot(
  # Model:
  body_parentid: wp.array[int],
  body_rootid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  jnt_type: wp.array[int],
  jnt_dofadr: wp.array[int],
  dof_jntid: wp.array[int],
  site_bodyid: wp.array[int],
  tendon_type: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  wrap_type: wp.array[int],
  wrap_objid: wp.array[int],
  wrap_prm: wp.array2d[float],
  # Data in:
  qvel_in: wp.array2d[float],
  site_xpos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  cvel_in: wp.array2d[wp.spatial_vector],
  cdof_dot_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  tenid: int,
) -> float:
  """Returns Jdot' * qvel for tendon tenid, as in mj_tendonDot."""
  # fixed tendon has zero Jdot
  if tendon_type[tenid] == TendonType.FIXED:
    return 0.0

  # process spatial tendon
  adr = tendon_adr[tenid]
  dot_total = float(0.0)
  divisor = float(1.0)
  num = tendon_num[tenid]
  rownnz = ten_J_rownnz[tenid]
  rowadr = ten_J_rowadr[tenid]
  j = int(0)
  while j < num - 1:
    # get 1st and 2nd object
    type0 = wrap_type[adr + j + 0]
    type1 = wrap_type[adr + j + 1]
    id0 = wrap_objid[adr + j + 0]
    id1 = wrap_objid[adr + j + 1]

    # pulley
    if (type0 == WrapType.PULLEY) or (type1 == WrapType.PULLEY):
      # get divisor
      if type0 == WrapType.PULLEY:
        divisor = wrap_prm[worldid % wrap_prm.shape[0], adr + j]
      j += 1
      continue

    # second object is geom: process site-geom-site
    if (type1 == WrapType.SPHERE) or (type1 == WrapType.CYLINDER) or (type1 == WrapType.SPOOL):
      # TODO(team): derivatives of util_misc.wrap
      return dot_total

    # accumulate moments if consecutive points are in different bodies
    wbody0 = site_bodyid[id0]
    wbody1 = site_bodyid[id1]
    if wbody0 != wbody1:
      wpnt0 = site_xpos_in[worldid, id0]
      cvel0 = cvel_in[worldid, wbody0]
      offset0 = wpnt0 - subtree_com_in[worldid, body_rootid[wbody0]]
      pvel_lin0 = wp.spatial_bottom(cvel0) - wp.cross(offset0, wp.spatial_top(cvel0))

      wpnt1 = site_xpos_in[worldid, id1]
      cvel1 = cvel_in[worldid, wbody1]
      offset1 = wpnt1 - subtree_com_in[worldid, body_rootid[wbody1]]
      pvel_lin1 = wp.spatial_bottom(cvel1) - wp.cross(offset1, wp.spatial_top(cvel1))

      # dpnt = 3D position difference, normalize; dvel = d / dt (dpnt)
      dpnt, norm = math.normalize_with_norm(wpnt1 - wpnt0)
      if norm < MJ_MINVAL:
        dpnt = wp.vec3(1.0, 0.0, 0.0)
      dvel = pvel_lin1 - pvel_lin0
      dvel += dpnt * (-wp.dot(dpnt, dvel))
      if norm > MJ_MINVAL:
        dvel /= norm
      else:
        dvel = wp.vec3(0.0)

      # lowest common ancestor body (shared ancestor dofs cancel in J and Jdot)
      ancestor = _body_lca(body_parentid, wbody0, wbody1)

      # body0 contributes with negative sign, body1 with positive
      inv_divisor = math.safe_div(float(1.0), divisor)
      if wbody0 != ancestor:
        dot_total += _accumulate_jac_dot_chain(
          body_parentid,
          body_dofnum,
          body_dofadr,
          jnt_type,
          jnt_dofadr,
          dof_jntid,
          ten_J_colind,
          qvel_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          offset0,
          pvel_lin0,
          dpnt,
          dvel,
          wbody0,
          ancestor,
          rowadr,
          rownnz,
          -inv_divisor,
          worldid,
        )
      if wbody1 != ancestor:
        dot_total += _accumulate_jac_dot_chain(
          body_parentid,
          body_dofnum,
          body_dofadr,
          jnt_type,
          jnt_dofadr,
          dof_jntid,
          ten_J_colind,
          qvel_in,
          cdof_in,
          cvel_in,
          cdof_dot_in,
          offset1,
          pvel_lin1,
          dpnt,
          dvel,
          wbody1,
          ancestor,
          rowadr,
          rownnz,
          inv_divisor,
          worldid,
        )

    # TODO(team): j += 2 if geom wrapping
    j += 1

  return dot_total


@cache_kernel
def _tendon_bias(max_ten_J_rownnz: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    dof_jntid: wp.array[int],
    site_bodyid: wp.array[int],
    tendon_type: wp.array[int],
    tendon_adr: wp.array[int],
    tendon_num: wp.array[int],
    tendon_actuatorid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    tendon_armature: wp.array2d[float],
    wrap_type: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_armature: wp.array2d[float],
    actuator_gear: wp.array2d[wp.spatial_vector],
    # Data in:
    qvel_in: wp.array2d[float],
    site_xpos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    ten_J_in: wp.array2d[float],
    cvel_in: wp.array2d[wp.spatial_vector],
    cdof_dot_in: wp.array2d[wp.spatial_vector],
    # Out:
    qfrc_out: wp.array2d[float],
  ):
    worldid, tenid = wp.tid()

    armature = util_misc.tendon_armature_total(
      tendon_actuatorid, tendon_armature, actuator_trntype, actuator_trnid, actuator_armature, actuator_gear, worldid, tenid
    )
    if armature == 0.0:
      return

    # qfrc += J' * armature * (Jdot' * qvel)
    coef = armature * _tendon_dot(
      body_parentid,
      body_rootid,
      body_dofnum,
      body_dofadr,
      jnt_type,
      jnt_dofadr,
      dof_jntid,
      site_bodyid,
      tendon_type,
      tendon_adr,
      tendon_num,
      ten_J_rownnz,
      ten_J_rowadr,
      ten_J_colind,
      wrap_type,
      wrap_objid,
      wrap_prm,
      qvel_in,
      site_xpos_in,
      subtree_com_in,
      cdof_in,
      cvel_in,
      cdof_dot_in,
      worldid,
      tenid,
    )
    if coef == 0.0:
      return

    rownnz = ten_J_rownnz[tenid]
    rowadr = ten_J_rowadr[tenid]
    for i in range(rownnz):
      sparseid = rowadr + i
      ten_J = ten_J_in[worldid, sparseid]
      if ten_J != 0.0:
        wp.atomic_add(qfrc_out[worldid], ten_J_colind[sparseid], ten_J * coef)

  return kernel


@event_scope
def tendon_bias(m: Model, d: Data, qfrc: wp.array2d[float]):
  """Add bias force due to tendon armature.

  Args:
    m: The model containing kinematic and dynamic information.
    d: The data object containing the current state and output arrays.
    qfrc: Force.
  """
  if m.ntendon == 0 or m.nJten == 0:
    return

  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _tendon_bias(m.max_ten_J_rownnz if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.ntendon),
    inputs=[
      m.body_parentid,
      m.body_rootid,
      m.body_dofnum,
      m.body_dofadr,
      m.jnt_type,
      m.jnt_dofadr,
      m.dof_jntid,
      m.site_bodyid,
      m.tendon_type,
      m.tendon_adr,
      m.tendon_num,
      m.tendon_actuatorid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.tendon_armature,
      m.wrap_type,
      m.wrap_objid,
      m.wrap_prm,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_armature,
      m.actuator_gear,
      d.qvel,
      d.site_xpos,
      d.subtree_com,
      d.cdof,
      d.ten_J,
      d.cvel,
      d.cdof_dot,
    ],
    outputs=[qfrc],
  )


@wp.kernel
def _comvel_root(cvel_out: wp.array2d[wp.spatial_vector]):
  worldid, elementid = wp.tid()
  cvel_out[worldid, 0][elementid] = 0.0


@cache_kernel
def _comvel_branch(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    body_jntnum: wp.array[int],
    body_jntadr: wp.array[int],
    body_dofadr: wp.array[int],
    body_treeid: wp.array[int],
    jnt_type: wp.array[int],
    body_branches: wp.array[int],
    body_branch_start: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    cdof_in: wp.array2d[wp.spatial_vector],
    tree_awake_in: wp.array2d[int],
    # Data out:
    cvel_out: wp.array2d[wp.spatial_vector],
    cdof_dot_out: wp.array2d[wp.spatial_vector],
  ):
    worldid, branchid = wp.tid()

    start = body_branch_start[branchid]
    end = body_branch_start[branchid + 1]

    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, body_treeid[body_branches[end - 1]]):
        return

    qvel = qvel_in[worldid]
    cdof = cdof_in[worldid]

    cvel = wp.spatial_vector()
    for i in range(start, end):
      bodyid = body_branches[i]
      dofid = body_dofadr[bodyid]
      jntid = body_jntadr[bodyid]
      jntnum = body_jntnum[bodyid]

      if jntnum == 0:
        cvel_out[worldid, bodyid] = cvel
        continue

      for j in range(jntid, jntid + jntnum):
        jnttype = jnt_type[j]

        if jnttype == JointType.FREE:
          cvel += cdof[dofid + 0] * qvel[dofid + 0]
          cvel += cdof[dofid + 1] * qvel[dofid + 1]
          cvel += cdof[dofid + 2] * qvel[dofid + 2]

          cdof_dot_out[worldid, dofid + 0] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          cdof_dot_out[worldid, dofid + 1] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          cdof_dot_out[worldid, dofid + 2] = wp.spatial_vector(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          cdof_dot_out[worldid, dofid + 3] = math.motion_cross(cvel, cdof[dofid + 3])
          cdof_dot_out[worldid, dofid + 4] = math.motion_cross(cvel, cdof[dofid + 4])
          cdof_dot_out[worldid, dofid + 5] = math.motion_cross(cvel, cdof[dofid + 5])

          cvel += cdof[dofid + 3] * qvel[dofid + 3]
          cvel += cdof[dofid + 4] * qvel[dofid + 4]
          cvel += cdof[dofid + 5] * qvel[dofid + 5]

          dofid += 6
        elif jnttype == JointType.BALL:
          cdof_dot_out[worldid, dofid + 0] = math.motion_cross(cvel, cdof[dofid + 0])
          cdof_dot_out[worldid, dofid + 1] = math.motion_cross(cvel, cdof[dofid + 1])
          cdof_dot_out[worldid, dofid + 2] = math.motion_cross(cvel, cdof[dofid + 2])

          cvel += cdof[dofid + 0] * qvel[dofid + 0]
          cvel += cdof[dofid + 1] * qvel[dofid + 1]
          cvel += cdof[dofid + 2] * qvel[dofid + 2]

          dofid += 3
        else:
          cdof_dot_out[worldid, dofid] = math.motion_cross(cvel, cdof[dofid])
          cvel += cdof[dofid] * qvel[dofid]

          dofid += 1

      cvel_out[worldid, bodyid] = cvel

  return kernel


@event_scope
def com_vel(m: Model, d: Data):
  """Computes the spatial velocities (cvel) and the derivative `cdof_dot` for all bodies.

  Propagates velocities down the kinematic tree, updating the spatial velocity and
  derivative for each body.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(_comvel_root, dim=(d.nworld, 6), inputs=[], outputs=[d.cvel])

  wp.launch(
    _comvel_branch(enable_sleep),
    dim=(d.nworld, m.nbranch),
    block_dim=m.block_dim.comvel_branch,
    inputs=[
      m.body_jntnum,
      m.body_jntadr,
      m.body_dofadr,
      m.body_treeid,
      m.jnt_type,
      m.body_branches,
      m.body_branch_start,
      d.qvel,
      d.cdof,
      d.tree_awake,
    ],
    outputs=[d.cvel, d.cdof_dot],
  )


@cache_kernel
def _transmission(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    nv: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_weldid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_type: wp.array[int],
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    dof_bodyid: wp.array[int],
    dof_parentid: wp.array[int],
    site_bodyid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    actuator_trntype: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    actuator_cranklength: wp.array2d[float],
    actuator_gear: wp.array2d[wp.spatial_vector],
    body_isdofancestor: wp.array2d[int],
    # Data in:
    qpos_in: wp.array2d[float],
    site_xpos_in: wp.array2d[wp.vec3],
    site_xquat_in: wp.array2d[wp.quat],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    ten_J_in: wp.array2d[float],
    ten_length_in: wp.array2d[float],
    # In:
    moment_nnz: wp.array[int],
    # Data out:
    actuator_length_out: wp.array2d[float],
    moment_rownnz_out: wp.array2d[int],
    moment_rowadr_out: wp.array2d[int],
    moment_colind_out: wp.array2d[int],
    actuator_moment_out: wp.array2d[float],
  ):
    worldid, actid = wp.tid()
    trntype = actuator_trntype[actid]
    actuator_gear_id = worldid % actuator_gear.shape[0]
    gear = actuator_gear[actuator_gear_id, actid]
    if trntype == TrnType.JOINT or trntype == TrnType.JOINTINPARENT:
      qpos = qpos_in[worldid]
      jntid = actuator_trnid[actid][0]
      jnt_typ = jnt_type[jntid]
      qadr = jnt_qposadr[jntid]
      vadr = jnt_dofadr[jntid]
      if jnt_typ == JointType.FREE:
        moment_rownnz_out[worldid, actid] = 6
        rowadr = wp.atomic_add(moment_nnz, worldid, 6)
        moment_rowadr_out[worldid, actid] = rowadr
        moment_colind_out[worldid, rowadr + 0] = vadr + 0
        moment_colind_out[worldid, rowadr + 1] = vadr + 1
        moment_colind_out[worldid, rowadr + 2] = vadr + 2
        moment_colind_out[worldid, rowadr + 3] = vadr + 3
        moment_colind_out[worldid, rowadr + 4] = vadr + 4
        moment_colind_out[worldid, rowadr + 5] = vadr + 5
        actuator_length_out[worldid, actid] = 0.0
        if trntype == TrnType.JOINTINPARENT:
          quat = math.normalize_quat(wp.quat(qpos[qadr + 3], qpos[qadr + 4], qpos[qadr + 5], qpos[qadr + 6]))
          quat_neg = math.quat_inv(quat)
          gearaxis = math.rot_vec_quat(wp.spatial_bottom(gear), quat_neg)
          actuator_moment_out[worldid, rowadr + 0] = gear[0]
          actuator_moment_out[worldid, rowadr + 1] = gear[1]
          actuator_moment_out[worldid, rowadr + 2] = gear[2]
          actuator_moment_out[worldid, rowadr + 3] = gearaxis[0]
          actuator_moment_out[worldid, rowadr + 4] = gearaxis[1]
          actuator_moment_out[worldid, rowadr + 5] = gearaxis[2]
        else:
          actuator_moment_out[worldid, rowadr + 0] = gear[0]
          actuator_moment_out[worldid, rowadr + 1] = gear[1]
          actuator_moment_out[worldid, rowadr + 2] = gear[2]
          actuator_moment_out[worldid, rowadr + 3] = gear[3]
          actuator_moment_out[worldid, rowadr + 4] = gear[4]
          actuator_moment_out[worldid, rowadr + 5] = gear[5]
      elif jnt_typ == JointType.BALL:
        q = wp.quat(qpos[qadr + 0], qpos[qadr + 1], qpos[qadr + 2], qpos[qadr + 3])
        q = math.normalize_quat(q)
        axis_angle = math.quat_to_vel(q)
        gearaxis = wp.spatial_top(gear)  # [:3]
        if trntype == TrnType.JOINTINPARENT:
          quat_neg = math.quat_inv(q)
          gearaxis = math.rot_vec_quat(gearaxis, quat_neg)
        actuator_length_out[worldid, actid] = wp.dot(axis_angle, gearaxis)

        nnz = 3
        moment_rownnz_out[worldid, actid] = nnz
        rowadr = wp.atomic_add(moment_nnz, worldid, nnz)
        moment_rowadr_out[worldid, actid] = rowadr

        for i in range(3):
          sparseid = rowadr + i
          moment_colind_out[worldid, sparseid] = vadr + i
          actuator_moment_out[worldid, sparseid] = gearaxis[i]
      elif jnt_typ == JointType.SLIDE or jnt_typ == JointType.HINGE:
        actuator_length_out[worldid, actid] = qpos[qadr] * gear[0]

        nnz = 1
        moment_rownnz_out[worldid, actid] = nnz
        rowadr = wp.atomic_add(moment_nnz, worldid, nnz)
        moment_rowadr_out[worldid, actid] = rowadr
        moment_colind_out[worldid, rowadr] = vadr
        actuator_moment_out[worldid, rowadr] = gear[0]
      else:
        wp.printf("unrecognized joint type")
    elif trntype == TrnType.SLIDERCRANK:
      # get data
      trnid = actuator_trnid[actid]
      id = trnid[0]
      idslider = trnid[1]
      gear0 = gear[0]
      rod = actuator_cranklength[worldid % actuator_cranklength.shape[0], actid]
      site_xmat = math.quat_to_mat(site_xquat_in[worldid, idslider])
      axis = wp.vec3(site_xmat[0, 2], site_xmat[1, 2], site_xmat[2, 2])
      site_xpos_id = site_xpos_in[worldid, id]
      site_xpos_idslider = site_xpos_in[worldid, idslider]
      vec = site_xpos_id - site_xpos_idslider

      # compute length and determinant
      #  length = a' * v - sqrt(det);  det = (a' * v)^2 + r^2 - v' * v
      av = wp.dot(vec, axis)
      det = av * av + rod * rod - wp.dot(vec, vec)
      ok = 1
      if det <= 0.0:
        ok = 0
        sdet = 0.0
        length = av
      else:
        sdet = wp.sqrt(det)
        length = av - sdet

      actuator_length_out[worldid, actid] = length * gear0

      # compute derivatives of length w.r.t. vec and axis
      if ok == 1:
        scale = 1.0 - math.safe_div(av, sdet)
        dldv = axis * scale + math.safe_div(vec, sdet)
        dlda = vec * scale
      else:
        dldv = axis
        dlda = vec

      # count dofs
      b1 = body_weldid[site_bodyid[id]]
      b2 = body_weldid[site_bodyid[idslider]]
      da1_init = int(-1)
      da2_init = int(-1)
      if b1 > 0:
        da1_init = body_dofadr[b1] + body_dofnum[b1] - 1
      if b2 > 0:
        da2_init = body_dofadr[b2] + body_dofnum[b2] - 1

      da1 = da1_init
      da2 = da2_init
      ndof = int(0)
      while da1 >= 0 or da2 >= 0:
        da = wp.max(da1, da2)
        ndof += 1
        if da1 == da:
          da1 = dof_parentid[da1]
        if da2 == da:
          da2 = dof_parentid[da2]

      moment_rownnz_out[worldid, actid] = ndof
      rowadr = wp.atomic_add(moment_nnz, worldid, ndof)
      moment_rowadr_out[worldid, actid] = rowadr

      # traverse dofs
      da1 = da1_init
      da2 = da2_init

      ptr = ndof - 1
      while da1 >= 0 or da2 >= 0:
        da = wp.max(da1, da2)

        # get Jacobians of axis(jacA) and vec(jac)
        jacp, jacr = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          site_xpos_idslider,
          site_bodyid[idslider],
          da,
          worldid,
        )
        jacS = jacp
        jacA = wp.cross(jacr, axis)
        jac, _ = support.jac_dof(
          body_parentid,
          body_rootid,
          dof_bodyid,
          body_isdofancestor,
          subtree_com_in,
          cdof_in,
          site_xpos_id,
          site_bodyid[id],
          da,
          worldid,
        )
        jac -= jacS

        # apply the chain rule
        moment = wp.dot(dlda, jacA) + wp.dot(dldv, jac)
        sparseid = rowadr + ptr
        moment_colind_out[worldid, sparseid] = da
        actuator_moment_out[worldid, sparseid] = moment * gear0
        ptr -= 1

        if da1 == da:
          da1 = dof_parentid[da1]
        if da2 == da:
          da2 = dof_parentid[da2]
    elif trntype == TrnType.TENDON:
      tenid = actuator_trnid[actid][0]

      gear0 = gear[0]
      actuator_length_out[worldid, actid] = ten_length_in[worldid, tenid] * gear0

      rownnz_ten = ten_J_rownnz[tenid]
      rowadr_ten = ten_J_rowadr[tenid]

      rowadr_mom = wp.atomic_add(moment_nnz, worldid, rownnz_ten)
      moment_rownnz_out[worldid, actid] = rownnz_ten
      moment_rowadr_out[worldid, actid] = rowadr_mom

      for k in range(rownnz_ten):
        sparseid_ten = rowadr_ten + k
        sparseid_mom = rowadr_mom + k
        moment_colind_out[worldid, sparseid_mom] = ten_J_colind[sparseid_ten]
        actuator_moment_out[worldid, sparseid_mom] = ten_J_in[worldid, sparseid_ten] * gear0
    elif trntype == TrnType.BODY:
      # cannot compute meaningful length, set to zero
      actuator_length_out[worldid, actid] = 0.0

      # initialize moment
      rowadr = wp.atomic_add(moment_nnz, worldid, nv)
      moment_rownnz_out[worldid, actid] = nv
      moment_rowadr_out[worldid, actid] = rowadr
      for i in range(nv):
        sparseid = rowadr + i
        moment_colind_out[worldid, sparseid] = i
        actuator_moment_out[worldid, sparseid] = 0.0

      # moment computed by _transmission_body_moment and _transmission_body_moment_scale
    elif trntype == TrnType.SITE:
      trnid = actuator_trnid[actid]
      siteid = trnid[0]
      refid = trnid[1]

      gear = actuator_gear[actuator_gear_id, actid]
      gear_translation = wp.spatial_top(gear)
      gear_rotational = wp.spatial_bottom(gear)

      # reference site undefined
      if refid == -1:
        # wrench: gear expressed in global frame
        site_xmat = math.quat_to_mat(site_xquat_in[worldid, siteid])
        wrench_translation = site_xmat @ gear_translation
        wrench_rotation = site_xmat @ gear_rotational

        # count dofs
        b1 = body_weldid[site_bodyid[siteid]]
        da_init = int(-1)
        if b1 > 0:
          da_init = body_dofadr[b1] + body_dofnum[b1] - 1

        da = da_init
        ndof = int(0)
        while da >= 0:
          ndof += 1
          da = dof_parentid[da]

        moment_rownnz_out[worldid, actid] = ndof
        rowadr = wp.atomic_add(moment_nnz, worldid, ndof)
        moment_rowadr_out[worldid, actid] = rowadr
        actuator_length_out[worldid, actid] = 0.0

        # traverse dofs
        da = da_init
        ptr = ndof - 1
        while da >= 0:
          jacp, jacr = support.jac_dof(
            body_parentid,
            body_rootid,
            dof_bodyid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            site_xpos_in[worldid, siteid],
            site_bodyid[siteid],
            da,
            worldid,
          )
          moment = wp.dot(jacp, wrench_translation) + wp.dot(jacr, wrench_rotation)
          sparseid = rowadr + ptr
          moment_colind_out[worldid, sparseid] = da
          actuator_moment_out[worldid, sparseid] = moment
          ptr -= 1
          da = dof_parentid[da]
      # reference site defined
      else:
        # initialize last dof address for each body
        bodyid = site_bodyid[siteid]
        bodyrefid = site_bodyid[refid]
        b0 = body_weldid[bodyid]
        b1 = body_weldid[bodyrefid]
        dofadr0 = body_dofadr[b0] + body_dofnum[b0] - 1
        dofadr1 = body_dofadr[b1] + body_dofnum[b1] - 1

        # find common ancestral dof, if any
        dofadr_common = -1
        if dofadr0 >= 0 and dofadr1 >= 0:
          # traverse up the tree until common ancestral dof is found
          while dofadr0 != dofadr1:
            if dofadr0 < dofadr1:
              dofadr1 = dof_parentid[dofadr1]
            else:
              dofadr0 = dof_parentid[dofadr0]

            if dofadr0 == -1 or dofadr1 == -1:
              # reached tree root, no common ancestral dof
              break

          # found common ancestral dof
          if dofadr0 == dofadr1:
            dofadr_common = dofadr0

        translational_transmission = not (gear[0] == 0.0 and gear[1] == 0.0 and gear[2] == 0.0)
        rotational_transmission = not (gear[3] == 0.0 and gear[4] == 0.0 and gear[5] == 0.0)

        site_xpos = site_xpos_in[worldid, siteid]
        ref_xpos = site_xpos_in[worldid, refid]
        ref_xquat = site_xquat_in[worldid, refid]
        ref_xmat = math.quat_to_mat(ref_xquat)

        length = float(0.0)

        if translational_transmission:
          # vec: site position in reference site frame
          vec = wp.transpose(ref_xmat) @ (site_xpos - ref_xpos)
          length += wp.dot(vec, gear_translation)

          wrench_translation = ref_xmat @ gear_translation

        if rotational_transmission:
          # convert difference to expmap (axis-angle)
          vec = math.quat_sub(site_xquat_in[worldid, siteid], ref_xquat)
          length += wp.dot(vec, gear_rotational)

          wrench_rotation = ref_xmat @ gear_rotational

        actuator_length_out[worldid, actid] = length

        # count dofs
        da1_init = int(-1)
        da2_init = int(-1)
        if b0 > 0:
          da1_init = body_dofadr[b0] + body_dofnum[b0] - 1
        if b1 > 0:
          da2_init = body_dofadr[b1] + body_dofnum[b1] - 1

        da1 = da1_init
        da2 = da2_init
        ndof = int(0)
        while da1 >= 0 or da2 >= 0:
          da = wp.max(da1, da2)
          if da1 == da and da2 == da:
            break
          ndof += 1
          if da1 == da:
            da1 = dof_parentid[da1]
          if da2 == da:
            da2 = dof_parentid[da2]

        moment_rownnz_out[worldid, actid] = ndof
        rowadr = wp.atomic_add(moment_nnz, worldid, ndof)
        moment_rowadr_out[worldid, actid] = rowadr

        # traverse dofs
        da1 = da1_init
        da2 = da2_init

        ptr = ndof - 1
        while da1 >= 0 or da2 >= 0:
          da = wp.max(da1, da2)
          if da1 == da and da2 == da:
            break

          jacp, jacr = support.jac_dof(
            body_parentid,
            body_rootid,
            dof_bodyid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            site_xpos,
            site_bodyid[siteid],
            da,
            worldid,
          )
          jacpref, jacrref = support.jac_dof(
            body_parentid,
            body_rootid,
            dof_bodyid,
            body_isdofancestor,
            subtree_com_in,
            cdof_in,
            ref_xpos,
            site_bodyid[refid],
            da,
            worldid,
          )

          moment = float(0.0)
          if translational_transmission:
            moment += wp.dot(jacp - jacpref, wrench_translation)
          if rotational_transmission:
            moment += wp.dot(jacr - jacrref, wrench_rotation)

          sparseid = rowadr + ptr
          moment_colind_out[worldid, sparseid] = da
          actuator_moment_out[worldid, sparseid] = moment
          ptr -= 1

          if da1 == da:
            da1 = dof_parentid[da1]
          if da2 == da:
            da2 = dof_parentid[da2]
    else:
      wp.printf("unhandled transmission type %d\n", trntype)

  return kernel


@cache_kernel
def _transmission_body_moment(
  nmaxpyramid: int,
  flg_adhesion: bool = False,
  flg_speculative: bool = False,
  deterministic: bool = False,
):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 2 * nmaxpyramid

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_cone: int,
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    dof_bodyid: wp.array[int],
    geom_bodyid: wp.array[int],
    actuator_trnid: wp.array[wp.vec2i],
    body_isdofancestor: wp.array2d[int],
    actuator_trntype_body_adr: wp.array[int],
    # Data in:
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    moment_rowadr_in: wp.array2d[int],
    contact_dist_in: wp.array[float],
    contact_pos_in: wp.array[wp.vec3],
    contact_frame_in: wp.array[wp.mat33],
    contact_includemargin_in: wp.array[float],
    contact_dim_in: wp.array[int],
    contact_geom_in: wp.array[wp.vec2i],
    contact_efc_address_in: wp.array2d[int],
    contact_worldid_in: wp.array[int],
    contact_type_in: wp.array[int],
    contact_adhesion_in: wp.array[float],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    nacon_in: wp.array[int],
    # In:
    efc_is_sparse: bool,
    # Data out:
    actuator_moment_out: wp.array2d[float],
    # Out:
    actuator_trntype_body_ncon_out: wp.array2d[int],
  ):
    trnbodyid, conid, dofid = wp.tid()
    actid = actuator_trntype_body_adr[trnbodyid]
    bodyid = actuator_trnid[actid][0]

    if conid >= nacon_in[0]:
      return

    ctype = contact_type_in[conid]
    if not (ctype & ContactType.CONSTRAINT):
      return

    worldid = contact_worldid_in[conid]

    # get geom ids
    geom = contact_geom_in[conid]
    g1 = geom[0]
    g2 = geom[1]

    # contact involving flex, continue
    if g1 < 0 or g2 < 0:
      return

    # get body ids
    b1 = geom_bodyid[g1]
    b2 = geom_bodyid[g2]

    # irrelevant contact, continue
    if b1 != bodyid and b2 != bodyid:
      return

    exclude = contact_dist_in[conid] >= contact_includemargin_in[conid]
    if wp.static(flg_adhesion):
      exclude = exclude and (contact_adhesion_in[conid] == 0.0)
    if wp.static(flg_speculative):
      exclude = exclude and not (ctype & ContactType.SPECULATIVE)
    contact_exclude = int(exclude)
    if contact_exclude == 0 and contact_efc_address_in[conid, 0] < 0:
      return

    if dofid == 0:
      wp.atomic_add(actuator_trntype_body_ncon_out[worldid], trnbodyid, 1)

    rowadr = moment_rowadr_in[worldid, actid]

    # mark contact normals in efc_force
    if contact_exclude == 0:
      contact_dim = contact_dim_in[conid]
      contact_efc_address = contact_efc_address_in[conid]

      if contact_dim == 1 or opt_cone == ConeType.ELLIPTIC:
        efcid0 = contact_efc_address[0]
        if efc_is_sparse:
          rownnz = efc_J_rownnz_in[worldid, efcid0]
          if dofid < rownnz:
            efc_rowadr = efc_J_rowadr_in[worldid, efcid0]
            efc_sparseid = efc_rowadr + dofid
            colind = efc_J_colind_in[worldid, 0, efc_sparseid]
            wp.atomic_add(actuator_moment_out[worldid], rowadr + colind, efc_J_in[worldid, 0, efc_sparseid])
          else:
            return
        else:
          colind = dofid
          wp.atomic_add(actuator_moment_out[worldid], rowadr + colind, efc_J_in[worldid, efcid0, dofid])
      else:
        npyramid = contact_dim - 1  # number of frictional directions
        efc_force = 0.5 / float(npyramid)

        for j in range(2 * npyramid):
          efcid = contact_efc_address[j]
          if efc_is_sparse:
            rownnz = efc_J_rownnz_in[worldid, efcid]
            if dofid < rownnz:
              efc_rowadr = efc_J_rowadr_in[worldid, efcid]
              efc_sparseid = efc_rowadr + dofid
              colind = efc_J_colind_in[worldid, 0, efc_sparseid]
              wp.atomic_add(actuator_moment_out[worldid], rowadr + colind, efc_J_in[worldid, 0, efc_sparseid] * efc_force)
            else:
              return
          else:
            colind = dofid
            wp.atomic_add(actuator_moment_out[worldid], rowadr + colind, efc_J_in[worldid, efcid, dofid] * efc_force)

    # excluded contact in gap: get Jacobian, accumulate
    elif contact_exclude == 1:
      contact_pos = contact_pos_in[conid]
      contact_frame = contact_frame_in[conid]
      normal = wp.vec3(contact_frame[0, 0], contact_frame[0, 1], contact_frame[0, 2])

      # get Jacobian difference
      efcid0 = contact_efc_address_in[conid][0]
      if efc_is_sparse and efcid0 >= 0:
        # contact has valid efc row: use sparse pattern
        if dofid >= efc_J_rownnz_in[worldid, efcid0]:
          return
        sparseid = efc_J_rowadr_in[worldid, efcid0] + dofid
        colind = efc_J_colind_in[worldid, 0, sparseid]
      else:
        # excluded contact with no efc row or dense: use dofid directly
        colind = dofid

      jacp1, _ = support.jac_dof(
        body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, contact_pos, b1, colind, worldid
      )
      jacp2, _ = support.jac_dof(
        body_parentid, body_rootid, dof_bodyid, body_isdofancestor, subtree_com_in, cdof_in, contact_pos, b2, colind, worldid
      )

      jacdif = jacp2 - jacp1

      # project Jacobian along the normal of the contact frame
      wp.atomic_add(actuator_moment_out[worldid], rowadr + colind, wp.dot(normal, jacdif))

  return kernel


@wp.kernel
def _transmission_body_moment_scale(
  # Model:
  actuator_trntype_body_adr: wp.array[int],
  # Data in:
  moment_rowadr_in: wp.array2d[int],
  # In:
  actuator_trntype_body_ncon_in: wp.array2d[int],
  # Data out:
  actuator_moment_out: wp.array2d[float],
):
  worldid, trnbodyid, dofid = wp.tid()

  ncon = actuator_trntype_body_ncon_in[worldid, trnbodyid]

  if ncon > 0:
    actid = actuator_trntype_body_adr[trnbodyid]
    rowadr = moment_rowadr_in[worldid, actid]
    actuator_moment_out[worldid, rowadr + dofid] /= -float(ncon)


@event_scope
def transmission(m: Model, d: Data):
  """Computes actuator/transmission lengths and moments.

  Updates the actuator length and moments for all actuators in the model, including joint
  and tendon transmissions.
  """
  # TODO(team): investigate pre-computing moment_rownnz, moment_rowadr, moment_colind
  moment_nnz = wp.zeros((d.nworld,), dtype=int)

  wp.launch(
    _transmission(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.nv,
      m.body_parentid,
      m.body_rootid,
      m.body_weldid,
      m.body_dofnum,
      m.body_dofadr,
      m.jnt_type,
      m.jnt_qposadr,
      m.jnt_dofadr,
      m.dof_bodyid,
      m.dof_parentid,
      m.site_bodyid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.actuator_trntype,
      m.actuator_trnid,
      m.actuator_cranklength,
      m.actuator_gear,
      m.body_isdofancestor,
      d.qpos,
      d.site_xpos,
      d.site_xquat,
      d.subtree_com,
      d.cdof,
      d.ten_J,
      d.ten_length,
      moment_nnz,
    ],
    outputs=[d.actuator_length, d.moment_rownnz, d.moment_rowadr, d.moment_colind, d.actuator_moment],
  )

  if m.nacttrnbody:
    # compute moments
    ncon = wp.zeros((d.nworld, m.nacttrnbody), dtype=int)

    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    flg_speculative = speculative_enabled(m)
    wp.launch(
      _transmission_body_moment(
        m.nmaxpyramid if det_atomics else 0,
        m.flg_adhesion,
        flg_speculative,
        det_atomics,
      ),
      dim=(m.nacttrnbody, d.naconmax, m.nv),
      inputs=[
        m.opt.cone,
        m.body_parentid,
        m.body_rootid,
        m.dof_bodyid,
        m.geom_bodyid,
        m.actuator_trnid,
        m.body_isdofancestor,
        m.actuator_trntype_body_adr,
        d.subtree_com,
        d.cdof,
        d.moment_rowadr,
        d.contact.dist,
        d.contact.pos,
        d.contact.frame,
        d.contact.includemargin,
        d.contact.dim,
        d.contact.geom,
        d.contact.efc_address,
        d.contact.worldid,
        d.contact.type,
        d.contact.adhesion,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        d.efc.J_colind,
        d.efc.J,
        d.nacon,
        m.is_sparse,
      ],
      outputs=[d.actuator_moment, ncon],
    )

    # scale moments
    wp.launch(
      _transmission_body_moment_scale,
      dim=(d.nworld, m.nacttrnbody, m.nv),
      inputs=[m.actuator_trntype_body_adr, d.moment_rowadr, ncon],
      outputs=[d.actuator_moment],
    )


@wp.func
def _solve_LD_sparse_copy_fn(
  # Model:
  qLD_block_adr: wp.array[int],
  # In:
  y_in: wp.array2d[float],
  worldid: int,
  dofid: int,
  # Out:
  x_out: wp.array2d[float],
):
  if qLD_block_adr[dofid] == Q_LD_BLOCK_SPARSE:
    x_out[worldid, dofid] = y_in[worldid, dofid]


@wp.func
def _solve_LD_sparse_diag_fn(
  # Model:
  qLD_block_adr: wp.array[int],
  # In:
  D_in: wp.array2d[float],
  x_in: wp.array2d[float],
  worldid: int,
  dofid: int,
  # Out:
  x_out: wp.array2d[float],
):
  if qLD_block_adr[dofid] == Q_LD_BLOCK_SPARSE:
    x_out[worldid, dofid] = x_in[worldid, dofid] * D_in[worldid, dofid]


@wp.func
def _solve_LD_sparse_update_fn(
  # In:
  L_in: wp.array2d[float],
  x_in: wp.array2d[float],
  update: wp.vec3i,
  worldid: int,
  up: bool,
  # Out:
  x_out: wp.array2d[float],
):
  i, k, Madr_ki = update[0], update[1], update[2]
  if up:
    wp.atomic_sub(x_out[worldid], i, L_in[worldid, Madr_ki] * x_in[worldid, k])
  else:
    wp.atomic_sub(x_out[worldid], k, L_in[worldid, Madr_ki] * x_in[worldid, i])


@cache_kernel
def _solve_LD_sparse_copy(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    y_in: wp.array2d[float],
    # Out:
    x_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      if qLD_block_adr[dofid] == Q_LD_BLOCK_SPARSE and _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
        x_out[worldid, dofid] = 0.0
        return
    _solve_LD_sparse_copy_fn(qLD_block_adr, y_in, worldid, dofid, x_out)

  return kernel


@cache_kernel
def _solve_LD_sparse_diag(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    D_in: wp.array2d[float],
    x_in: wp.array2d[float],
    # Out:
    x_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
        return
    _solve_LD_sparse_diag_fn(qLD_block_adr, D_in, x_in, worldid, dofid, x_out)

  return kernel


@cache_kernel
def _solve_LD_sparse_level(up: bool, enable_sleep: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    L_in: wp.array2d[float],
    qLD_updates_: wp.array[wp.vec3i],
    x_in: wp.array2d[float],
    # Out:
    x_out: wp.array2d[float],
  ):
    worldid, nodeid = wp.tid()
    update = qLD_updates_[nodeid]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[update[0]]):
        return
    _solve_LD_sparse_update_fn(L_in, x_in, update, worldid, wp.static(up), x_out)

  return kernel


@cache_kernel
def _solve_LD_sparse_fused(nv: int, nlevels: int, enable_sleep: bool = False):
  """Fused sparse backsubstitution: UP + diag + DOWN in one kernel."""

  @wp.func_native(snippet="WP_TILE_SYNC();")
  def _syncthreads():
    pass

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    L: wp.array2d[float],
    D: wp.array2d[float],
    all_updates: wp.array[wp.vec3i],
    level_offsets: wp.array[int],
    y: wp.array2d[float],
    # Out:
    x_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    NV = wp.static(nv)
    NLEVELS = wp.static(nlevels)
    BLOCK_DIM = wp.block_dim()

    # Copy y to x_out for sparse-block dofs only.
    for dofid in range(tid, NV, BLOCK_DIM):
      if qLD_block_adr[dofid] == Q_LD_BLOCK_SPARSE:
        if wp.static(enable_sleep):
          if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
            x_out[worldid, dofid] = 0.0
          else:
            x_out[worldid, dofid] = y[worldid, dofid]
        else:
          x_out[worldid, dofid] = y[worldid, dofid]
    _syncthreads()

    # Forward substitution (all_updates only references sparse-block dofs)
    for level in range(NLEVELS):
      level_idx = NLEVELS - 1 - level
      level_offset = level_offsets[level_idx]
      level_size = level_offsets[level_idx + 1] - level_offset

      for u in range(tid, level_size, BLOCK_DIM):
        update = all_updates[level_offset + u]
        i, k, Madr_ki = update[0], update[1], update[2]
        if wp.static(enable_sleep):
          if _tree_asleep(tree_awake_in, worldid, dof_treeid[i]):
            continue
        wp.atomic_sub(x_out[worldid], i, L[worldid, Madr_ki] * x_out[worldid, k])  # kernel_analyzer: ignore[atomic]
      _syncthreads()

    # Diagonal multiply (sparse-block dofs only)
    for dofid in range(tid, NV, BLOCK_DIM):
      if qLD_block_adr[dofid] == Q_LD_BLOCK_SPARSE:
        if wp.static(enable_sleep):
          if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
            continue
        x_out[worldid, dofid] *= D[worldid, dofid]
    _syncthreads()

    # Backward substitution
    for level in range(NLEVELS):
      level_idx = level
      level_offset = level_offsets[level_idx]
      level_size = level_offsets[level_idx + 1] - level_offset

      for u in range(tid, level_size, BLOCK_DIM):
        update = all_updates[level_offset + u]
        i, k, Madr_ki = update[0], update[1], update[2]
        if wp.static(enable_sleep):
          if _tree_asleep(tree_awake_in, worldid, dof_treeid[i]):
            continue
        wp.atomic_sub(x_out[worldid], k, L[worldid, Madr_ki] * x_out[worldid, i])  # kernel_analyzer: ignore[atomic]
      _syncthreads()

  return kernel


def _solve_LD_sparse(
  m: Model,
  d: Data,
  L: wp.array2d[float],
  D: wp.array2d[float],
  x: wp.array2d[float],
  y: wp.array2d[float],
  x_scratch: Optional[wp.array] = None,
):
  """Computes sparse backsubstitution: x = inv(L'*D*L)*y."""
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  if m.opt.deterministic & DeterminismType.ATOMICS:
    x_in = x_scratch if x_scratch is not None else wp.empty_like(x)
    wp.launch(
      _solve_LD_sparse_copy(enable_sleep),
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, m.qLD_block_adr, d.tree_awake, y],
      outputs=[x],
    )
    for qLD_updates in reversed(m.qLD_updates):
      wp.copy(x_in, x)
      wp.launch(
        _solve_LD_sparse_level(True, enable_sleep, True),
        dim=(d.nworld, qLD_updates.size),
        inputs=[m.dof_treeid, d.tree_awake, L, qLD_updates, x_in],
        outputs=[x],
      )
    wp.launch(
      _solve_LD_sparse_diag(enable_sleep),
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, m.qLD_block_adr, d.tree_awake, D, x],
      outputs=[x],
    )
    for qLD_updates in m.qLD_updates:
      wp.copy(x_in, x)
      wp.launch(
        _solve_LD_sparse_level(False, enable_sleep, True),
        dim=(d.nworld, qLD_updates.size),
        inputs=[m.dof_treeid, d.tree_awake, L, qLD_updates, x_in],
        outputs=[x],
      )
    return

  nlevels = len(m.qLD_updates)
  if wp.get_device().is_cuda:
    dim_block = m.block_dim.solve_LD_sparse_fused
  else:
    # Fallback for CPU
    dim_block = 1

  wp.launch(
    _solve_LD_sparse_fused(m.nv, nlevels, enable_sleep),
    dim=(d.nworld, dim_block),
    inputs=[m.dof_treeid, m.qLD_block_adr, d.tree_awake, L, D, m.qLD_all_updates, m.qLD_level_offsets, y],
    outputs=[x],
    block_dim=dim_block,
  )


@wp.func
def _small_cholesky_solve(
  # In:
  block_size: int,
  worldid: int,
  factor_adr: int,
  start: int,
  L_in: wp.array2d[float],
  y_in: wp.array2d[float],
  # Out:
  x_out: wp.array2d[float],
):
  for i in range(block_size):
    value = y_in[worldid, start + i]
    for k in range(i):
      value -= L_in[worldid, factor_adr + k * block_size + i] * x_out[worldid, start + k]
    x_out[worldid, start + i] = value / L_in[worldid, factor_adr + i * block_size + i]

  for reverse_i in range(block_size):
    i = block_size - 1 - reverse_i
    value = x_out[worldid, start + i]
    for k in range(i + 1, block_size):
      value -= L_in[worldid, factor_adr + i * block_size + k] * x_out[worldid, start + k]
    x_out[worldid, start + i] = value / L_in[worldid, factor_adr + i * block_size + i]


@cache_kernel
def _small_cholesky_solve_block(block_size: int, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    block_dof: wp.array[int],
    D_in: wp.array2d[float],
    L_in: wp.array2d[float],
    y_in: wp.array2d[float],
    # Out:
    x_out: wp.array2d[float],
  ):
    worldid, blk = wp.tid()
    start = block_dof[blk]
    size = wp.static(block_size)
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[start]):
        for i in range(wp.static(block_size)):
          x_out[worldid, start + i] = 0.0
        return
    factor_adr = qLD_block_adr[start]
    if factor_adr == Q_LD_BLOCK_COMPACT:
      for i in range(wp.static(block_size)):
        x_out[worldid, start + i] = D_in[worldid, start + i] * y_in[worldid, start + i]
    else:
      _small_cholesky_solve(size, worldid, factor_adr, start, L_in, y_in, x_out)

  return kernel


@cache_kernel
def _tile_cholesky_solve_block(tile: TileSet, enable_sleep: bool = False):
  # One diagonal block per (world, block) thread group; no densify, so a 2D grid suffices.
  block_size = tile.size
  block_area = block_size * block_size

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    block_dof: wp.array[int],
    L_in: wp.array2d[float],
    y: wp.array2d[float],
    # Out:
    x: wp.array2d[float],
  ):
    worldid, blk = wp.tid()
    start = block_dof[blk]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[start]):
        wp.tile_store(x[worldid], wp.tile_zeros(shape=(block_size,), dtype=float), offset=(start,))
        return

    L = wp.tile_reshape(
      wp.tile_load(L_in[worldid], shape=(block_area,), offset=(qLD_block_adr[start],)), (block_size, block_size)
    )
    rhs = wp.tile_load(y[worldid], shape=(block_size,), offset=(start,))
    sol = wp.tile_cholesky_solve(L, rhs, fill_mode="upper")
    wp.tile_store(x[worldid], sol, offset=(start,))

  return kernel


def _solve_blocks(
  m: Model,
  d: Data,
  L: wp.array2d[float],
  D: wp.array2d[float],
  x: wp.array2d[float],
  y: wp.array2d[float],
):
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  for tile in m.M_tiles:
    if tile.elemid.size == 0:
      wp.launch(
        _small_cholesky_solve_block(tile.size, enable_sleep),
        dim=(d.nworld, tile.adr.size),
        inputs=[m.dof_treeid, m.qLD_block_adr, d.tree_awake, tile.adr, D, L, y],
        outputs=[x],
        block_dim=m.block_dim.small_cholesky,
      )
    else:
      # The triangular back-substitution is largely sequential, so large blocks prefer fewer threads
      # for better occupancy while moderate blocks still want a couple warps (16/27->64, 60->32).
      block_dim = m.block_dim.cholesky_solve if tile.size <= 40 else 32
      wp.launch_tiled(
        _tile_cholesky_solve_block(tile, enable_sleep),
        dim=(d.nworld, tile.adr.size),
        inputs=[m.dof_treeid, m.qLD_block_adr, d.tree_awake, tile.adr, L, y],
        outputs=[x],
        block_dim=block_dim,
      )


@cache_kernel
def _solve_LD_diag(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    D_in: wp.array2d[float],
    y_in: wp.array2d[float],
    # Out:
    x_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[dofid]):
        x_out[worldid, dofid] = 0.0
        return
    x_out[worldid, dofid] = D_in[worldid, dofid] * y_in[worldid, dofid]

  return kernel


def solve_LD_diag(m: Model, d: Data, D: wp.array2d[float], x: wp.array2d[float], y: wp.array2d[float]):
  """Computes elementwise diagonal solve x = D * y (zeroing sleeping DOFs)."""
  wp.launch(
    _solve_LD_diag(bool(m.opt.enableflags & EnableBit.SLEEP)),
    dim=(d.nworld, m.nv),
    inputs=[m.dof_treeid, d.tree_awake, D, y],
    outputs=[x],
  )


def solve_LD(
  m: Model,
  d: Data,
  L: wp.array2d[float],
  D: wp.array2d[float],
  x: wp.array2d[float],
  y: wp.array2d[float],
  x_scratch: Optional[wp.array] = None,
):
  """Computes backsubstitution for the inertia factorization.

  Compact blocks use reciprocal diagonals, full small blocks use scalar Cholesky, dense blocks use
  tile Cholesky, and sparse blocks use the LDL region.

  Args:
    m: The model containing factorization and sparsity information.
    d: The data object containing workspace and factorization results.
    L: The factor: packed dense region followed by the nC LDL region.
    D: Reciprocal diagonal for compact and sparse blocks.
    x: Output array for the solution.
    y: Input right-hand side array.
    x_scratch: Preallocated scratch array for deterministic sparse backsubstitution.
  """
  if L.shape[1] == 0:
    solve_LD_diag(m, d, D, x, y)
    return
  if m.M_tiles:
    _solve_blocks(m, d, L, D, x, y)
  if L.shape[1] > m.qLD_block_total:
    _solve_LD_sparse(m, d, L[:, m.qLD_block_total :], D, x, y, x_scratch=x_scratch)


def skip_qacc_smooth(m: Model, d: Data, *, allow_ipc: bool = False) -> bool:
  """Whether qacc_smooth and its factorization are skipped (opt.run_qacc_smooth)."""
  use_pressure = m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT)
  use_cg = m.opt.solver == SolverType.CG or use_pressure
  return (
    (not m.opt.run_qacc_smooth)
    and (
      (not use_cg)
      or (use_cg and m.opt.integrator == IntegratorType.DISCRETE and m.nflexrodhinge == 0)
    )
    and (not (m.opt.disableflags & DisableBit.WARMSTART))
    and (allow_ipc or not ((m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc))
    and (m.opt.noslip_iterations == 0 or bool(m.opt.enableflags & EnableBit.PRIMALNOSLIP))
    and (m.opt.iterations > 0)
    and (d.njmax > 0)
  )


@event_scope
def solve_m(m: Model, d: Data, x: wp.array2d[float], y: wp.array2d[float], x_scratch: Optional[wp.array] = None):
  """Computes backsubstitution: x = qLD * y.

  Args:
    m: The model containing inertia and factorization information.
    d: The data object containing factorization results.
    x: Output array for the solution.
    y: Input right-hand side array.
    x_scratch: Preallocated scratch array for deterministic sparse backsubstitution.
  """
  solve_LD(m, d, d.qLD, d.qLDiagInv, x, y, x_scratch=x_scratch)


@wp.kernel
def _store_inv_m_column(
  # Model:
  dof_treeid: wp.array[int],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  Minv_block_adr: wp.array[int],
  # In:
  colid: int,
  col_in: wp.array2d[float],
  # Out:
  Minv_out: wp.array2d[float],
  unit_out: wp.array2d[float],
):
  """Stores column colid of each tree's inverse block and sets the next column's unit vector."""
  worldid, dofid = wp.tid()
  treeid = dof_treeid[dofid]
  start = tree_dofadr[treeid]
  size = tree_dofnum[treeid]
  if (colid >= 0) and (colid < size):
    Minv_out[worldid, Minv_block_adr[dofid] + (dofid - start) * size + colid] = col_in[worldid, dofid]
  unit_out[worldid, dofid] = wp.where((dofid - start) == (colid + 1), 1.0, 0.0)


@event_scope
def inv_m(m: Model, d: Data, Minv: wp.array2d[float]):
  """Computes the inverse of the factorized inertia matrix.

  inv(M) is block diagonal per kinematic tree, so a single solve gives the same column of every
  tree's block. Each block is dense, row-major, and starts at Minv_block_adr.

  Args:
    m: The model containing inertia and factorization information.
    d: The data object containing factorization results.
    Minv: Output inverse blocks, (nworld, Minv_block_total).
  """
  unit = wp.empty((d.nworld, m.nv), dtype=float)
  col = wp.empty((d.nworld, m.nv), dtype=float)
  # colid -1 only sets the unit vector of the first column
  for colid in range(-1, m.Minv_block_dofmax):
    if colid >= 0:
      solve_m(m, d, col, unit)
    wp.launch(
      _store_inv_m_column,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, m.tree_dofadr, m.tree_dofnum, m.Minv_block_adr, colid, col],
      outputs=[Minv, unit],
    )


@cache_kernel
def _tile_cholesky_factorize_solve_block(tile: TileSet, enable_sleep: bool = False, store_factor: bool = True):
  # Fused factor+solve: densify the block, factor it, and back-substitute in one launch (avoids
  # re-loading the factor). Grid/densify structure matches _tile_cholesky_factorize_block.
  block_size = tile.size
  block_area = block_size * block_size

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    block_elemid: wp.array[int],
    block_dof: wp.array[int],
    y: wp.array2d[float],
    x: wp.array2d[float],
    # Out:
    L_out: wp.array2d[float],
  ):
    worldid, blk = wp.tid()
    start = block_dof[blk]
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[start]):
        wp.tile_store(x[worldid], wp.tile_zeros(shape=(block_size,), dtype=float), offset=(start,))
        return

    # Densify the block (see _tile_cholesky_factorize_block for the gather rationale).
    idx = wp.tile_load(block_elemid, shape=(block_area,), offset=(blk * block_area,), storage="shared", bounds_check=False)
    block = wp.tile_load_indexed(M_in[worldid], idx, shape=(block_area,), storage="shared")

    L = wp.tile_reshape(block, (block_size, block_size))
    wp.tile_cholesky_inplace(L, fill_mode="upper", zero_opposite=False)
    if wp.static(store_factor):
      wp.tile_store(L_out[worldid], wp.tile_reshape(L, (block_area,)), offset=(qLD_block_adr[start],))

    rhs = wp.tile_load(y[worldid], shape=(block_size,), offset=(start,))
    sol = wp.tile_cholesky_solve(L, rhs, fill_mode="upper")
    wp.tile_store(x[worldid], sol, offset=(start,))

  return kernel


@cache_kernel
def _small_cholesky_factorize_solve_block(block_size: int, enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    M_rowadr: wp.array[int],
    qLD_block_adr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    block_dof: wp.array[int],
    y: wp.array2d[float],
    # Out:
    D_out: wp.array2d[float],
    x_out: wp.array2d[float],
    L_out: wp.array2d[float],
  ):
    worldid, blk = wp.tid()
    start = block_dof[blk]
    size = wp.static(block_size)
    if wp.static(enable_sleep):
      if _tree_asleep(tree_awake_in, worldid, dof_treeid[start]):
        for i in range(wp.static(block_size)):
          x_out[worldid, start + i] = 0.0
        return
    matrix_adr = M_rowadr[start]

    factor_adr = qLD_block_adr[start]
    if factor_adr == Q_LD_BLOCK_COMPACT:
      for i in range(wp.static(block_size)):
        inverse = 1.0 / M_in[worldid, matrix_adr + i]
        D_out[worldid, start + i] = inverse
        x_out[worldid, start + i] = inverse * y[worldid, start + i]
    else:
      for i in range(wp.static(block_size)):
        diagonal_value = M_in[worldid, matrix_adr + i * (i + 1) // 2 + i]
        rhs_value = y[worldid, start + i]
        for k in range(i):
          factor = L_out[worldid, factor_adr + k * size + i]
          diagonal_value -= factor * factor
          rhs_value -= factor * x_out[worldid, start + k]

        diagonal_factor = wp.sqrt(diagonal_value)
        L_out[worldid, factor_adr + i * size + i] = diagonal_factor
        diagonal_inv = 1.0 / diagonal_factor
        x_out[worldid, start + i] = rhs_value * diagonal_inv

        for j in range(i + 1, size):
          value = M_in[worldid, matrix_adr + j * (j + 1) // 2 + i]
          for k in range(i):
            value -= L_out[worldid, factor_adr + k * size + i] * L_out[worldid, factor_adr + k * size + j]
          L_out[worldid, factor_adr + i * size + j] = value * diagonal_inv

      for reverse_i in range(wp.static(block_size)):
        i = size - 1 - reverse_i
        value = x_out[worldid, start + i]
        for k in range(i + 1, size):
          value -= L_out[worldid, factor_adr + i * size + k] * x_out[worldid, start + k]
        x_out[worldid, start + i] = value / L_out[worldid, factor_adr + i * size + i]

  return kernel


def _factor_solve_blocks(
  m: Model,
  d: Data,
  M: wp.array2d[float],
  L: wp.array2d[float],
  D: wp.array2d[float],
  x: wp.array2d[float],
  y: wp.array2d[float],
  store_factor: bool,
):
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  for tile in m.M_tiles:
    if tile.elemid.size == 0:
      wp.launch(
        _small_cholesky_factorize_solve_block(tile.size, enable_sleep),
        dim=(d.nworld, tile.adr.size),
        inputs=[m.dof_treeid, m.M_rowadr, m.qLD_block_adr, M, d.tree_awake, tile.adr, y],
        outputs=[D, x, L],
        block_dim=m.block_dim.small_cholesky,
      )
    else:
      wp.launch_tiled(
        _tile_cholesky_factorize_solve_block(tile, enable_sleep, store_factor),
        dim=(d.nworld, tile.adr.size),
        inputs=[m.dof_treeid, m.qLD_block_adr, M, d.tree_awake, tile.elemid, tile.adr, y],
        outputs=[x, L],
        block_dim=m.block_dim.cholesky_factorize_solve,
      )


def factor_solve_i(m, d, M, L, D, x, y, store_factor: bool = True, x_scratch: Optional[wp.array] = None):
  """Factorizes and solves the inertia-like linear system.

  Compact blocks use reciprocal diagonals, full small blocks use scalar Cholesky, dense blocks use
  tile Cholesky, and sparse blocks use LDL. Factorizes M and solves for x.

  Args:
    m: The model containing factorization and sparsity information.
    d: The data object containing workspace and factorization results.
    M: The inertia-like matrix to factorize (CSR, length nC).
    L: Output factor: packed dense region followed by the nC LDL region (sized like d.qLD).
    D: Output reciprocal diagonal for compact and sparse blocks.
    x: Output array for the solution.
    y: Input right-hand side array.
    store_factor: Write the factor of dense blocks to L; scalar and sparse blocks always use L.
    x_scratch: Preallocated scratch array for deterministic sparse backsubstitution.
  """
  if m.M_tiles:
    _factor_solve_blocks(m, d, M, L, D, x, y, store_factor)
  if L.shape[1] > m.qLD_block_total:
    L_ldl = L[:, m.qLD_block_total :]
    _factor_i_sparse(m, d, M, L_ldl, D)
    _solve_LD_sparse(m, d, L_ldl, D, x, y, x_scratch=x_scratch)


@cache_kernel
def _factor_solve_lu_sparse_fused(nv: int, enable_sleep: bool = False):
  """Fused sparse LU factorization and solve in a single kernel."""

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    D_rownnz: wp.array[int],
    D_rowadr: wp.array[int],
    D_diag: wp.array[int],
    D_colind: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    qfrc: wp.array2d[float],
    # Data out:
    qacc_out: wp.array2d[float],
    qLU_out: wp.array2d[float],
  ):
    worldid = wp.tid()
    NV = wp.static(nv)

    # Phase 1: LU factorization (in-place on qLU_out)
    for i in range(NV):
      qacc_out[worldid, i] = float(D_rownnz[i])

    # process diagonal elements from n-1 down to 0
    for r_rev in range(NV):
      i = NV - 1 - r_rev
      if wp.static(enable_sleep):
        if _tree_asleep(tree_awake_in, worldid, dof_treeid[i]):
          continue

      rem_i = int(qacc_out[worldid, i])
      rowadr_i = D_rowadr[i]
      ii = rowadr_i + rem_i - 1
      qacc_out[worldid, i] = float(rem_i - 1)

      # cache diagonal element for row i
      LUii = qLU_out[worldid, ii]

      # rows j above i (j < i), processed from i-1 down to 0
      for c in range(i):
        j = i - 1 - c
        if wp.static(enable_sleep):
          if _tree_asleep(tree_awake_in, worldid, dof_treeid[j]):
            continue

        # get address of last remaining element of row j
        rem_j = int(qacc_out[worldid, j])
        rowadr_j = D_rowadr[j]
        ji = rowadr_j + rem_j - 1

        # process row j if (j,i) is non-zero
        if D_colind[ji] == i:
          # adjust remaining counter
          rem_j = rem_j - 1
          qacc_out[worldid, j] = float(rem_j)

          # (j,i) = (j,i) / (i,i)
          LUji = qLU_out[worldid, ji] / LUii
          qLU_out[worldid, ji] = LUji

          # (j,k) = (j,k) - (i,k) * (j,i) for k < i
          icnt = rowadr_i
          jcnt = rowadr_j
          jend = rowadr_j + rem_j
          while jcnt < jend:
            col_i = D_colind[icnt]
            col_j = D_colind[jcnt]
            if col_i == col_j:
              qLU_out[worldid, jcnt] = qLU_out[worldid, jcnt] - qLU_out[worldid, icnt] * LUji
              icnt = icnt + 1
              jcnt = jcnt + 1
            elif col_i > col_j:
              jcnt = jcnt + 1
            else:
              icnt = icnt + 1

    # Phase 2: LU solve (backward + forward substitution)

    # Backward substitution: solve (U+I)*qacc = qfrc
    for k_rev in range(NV):
      i = NV - 1 - k_rev
      if wp.static(enable_sleep):
        if _tree_asleep(tree_awake_in, worldid, dof_treeid[i]):
          qacc_out[worldid, i] = 0.0
          continue

      diag_i = D_diag[i]
      rowadr_i = D_rowadr[i]
      d1 = diag_i + 1
      nnz_upper = D_rownnz[i] - d1

      acc = qfrc[worldid, i]
      for j in range(nnz_upper):
        adr_j = rowadr_i + d1 + j
        col = D_colind[adr_j]
        acc = acc - qLU_out[worldid, adr_j] * qacc_out[worldid, col]
      qacc_out[worldid, i] = acc

    # Forward substitution: solve L*qacc = qacc
    for i in range(NV):
      if wp.static(enable_sleep):
        if _tree_asleep(tree_awake_in, worldid, dof_treeid[i]):
          continue

      diag_i = D_diag[i]
      rowadr_i = D_rowadr[i]

      acc = qacc_out[worldid, i]
      for j in range(diag_i):
        adr_j = rowadr_i + j
        col = D_colind[adr_j]
        acc = acc - qLU_out[worldid, adr_j] * qacc_out[worldid, col]

      qacc_out[worldid, i] = acc / qLU_out[worldid, rowadr_i + diag_i]

  return kernel


@event_scope
def factor_solve_lu(m: Model, d: Data, qLU: wp.array2d[float], qacc: wp.array2d[float], qfrc: wp.array2d[float]):
  r"""Factorize and solve non-symmetric implicit system: qacc = A \\ qfrc.

  qLU is overwritten in-place with the LU factors, then used to solve for qacc.

  Args:
    m: The model containing D-structure sparsity information.
    d: The data object.
    qLU: array containing the system matrix, overwritten with LU factors.
    qacc: output array for the solution.
    qfrc: input right-hand side.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _factor_solve_lu_sparse_fused(m.nv, enable_sleep),
    dim=(d.nworld,),
    inputs=[m.dof_treeid, m.D_rownnz, m.D_rowadr, m.D_diag, m.D_colind, d.tree_awake, qfrc],
    outputs=[qacc, qLU],
  )


@wp.kernel
def _subtree_vel_forward(
  # Model:
  body_rootid: wp.array[int],
  body_mass: wp.array2d[float],
  body_inertia: wp.array2d[wp.vec3],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  xiquat_in: wp.array2d[wp.quat],
  subtree_com_in: wp.array2d[wp.vec3],
  cvel_in: wp.array2d[wp.spatial_vector],
  # Out:
  body_mom_out: wp.array2d[wp.spatial_vector],
):
  """Per-body angular momentum about the body com (top) and linear momentum (bottom)."""
  worldid, bodyid = wp.tid()
  body_mass_id = worldid % body_mass.shape[0]
  body_inertia_id = worldid % body_inertia.shape[0]

  cvel = cvel_in[worldid, bodyid]
  ang = wp.spatial_top(cvel)
  lin = wp.spatial_bottom(cvel)
  xipos = xipos_in[worldid, bodyid]
  ximat = math.quat_to_mat(xiquat_in[worldid, bodyid])
  subtree_com_root = subtree_com_in[worldid, body_rootid[bodyid]]

  lin -= wp.cross(xipos - subtree_com_root, ang)

  dv = wp.transpose(ximat) @ ang
  dv[0] *= body_inertia[body_inertia_id, bodyid][0]
  dv[1] *= body_inertia[body_inertia_id, bodyid][1]
  dv[2] *= body_inertia[body_inertia_id, bodyid][2]
  body_mom_out[worldid, bodyid] = wp.spatial_vector(ximat @ dv, body_mass[body_mass_id, bodyid] * lin)


@wp.kernel
def _subtree_momentum(
  # Model:
  body_subtreemass: wp.array2d[float],
  body_subtreenum: wp.array[int],
  # Data in:
  xipos_in: wp.array2d[wp.vec3],
  subtree_com_in: wp.array2d[wp.vec3],
  # In:
  body_mom_in: wp.array2d[wp.spatial_vector],
  # Data out:
  subtree_linvel_out: wp.array2d[wp.vec3],
  subtree_angmom_out: wp.array2d[wp.vec3],
):
  """Subtree momentum about the subtree com.

  Sums over the contiguous body range [b, b + body_subtreenum[b]). The com velocity term drops out
  of sum_j m_j (x_j - c) x (v_j - v_c) since sum_j m_j (x_j - c) = 0.
  """
  worldid, bodyid = wp.tid()
  if bodyid == 0:  # shifted from the tree roots in _subtree_momentum_world
    return
  com = subtree_com_in[worldid, bodyid]

  linmom = wp.vec3(0.0)
  angmom = wp.vec3(0.0)
  for j in range(bodyid, bodyid + body_subtreenum[bodyid]):
    mom = body_mom_in[worldid, j]
    p = wp.spatial_bottom(mom)
    linmom += p
    angmom += wp.spatial_top(mom) + wp.cross(xipos_in[worldid, j] - com, p)

  subtreemass = body_subtreemass[worldid % body_subtreemass.shape[0], bodyid]
  subtree_linvel_out[worldid, bodyid] = linmom / wp.max(MJ_MINVAL, subtreemass)
  subtree_angmom_out[worldid, bodyid] = angmom


@wp.kernel
def _subtree_momentum_world(
  # Model:
  nbody: int,
  body_subtreemass: wp.array2d[float],
  body_subtreenum: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  subtree_linvel_in: wp.array2d[wp.vec3],
  subtree_angmom_in: wp.array2d[wp.vec3],
  # In:
  body_mom_in: wp.array2d[wp.spatial_vector],
  # Data out:
  subtree_linvel_out: wp.array2d[wp.vec3],
  subtree_angmom_out: wp.array2d[wp.vec3],
):
  """World body: the tree roots' momenta shifted to the world subtree com."""
  worldid = wp.tid()
  subtreemass_id = worldid % body_subtreemass.shape[0]

  linmom = wp.spatial_bottom(body_mom_in[worldid, 0])
  rootid = int(1)
  while rootid < nbody:
    # undo the root's division by its subtree mass
    linmom += subtree_linvel_in[worldid, rootid] * wp.max(MJ_MINVAL, body_subtreemass[subtreemass_id, rootid])
    rootid += body_subtreenum[rootid]
  linvel = linmom / wp.max(MJ_MINVAL, body_subtreemass[subtreemass_id, 0])

  com = subtree_com_in[worldid, 0]
  angmom = wp.spatial_top(body_mom_in[worldid, 0])
  rootid = int(1)
  while rootid < nbody:
    dv = (subtree_linvel_in[worldid, rootid] - linvel) * body_subtreemass[subtreemass_id, rootid]
    angmom += subtree_angmom_in[worldid, rootid] + wp.cross(subtree_com_in[worldid, rootid] - com, dv)
    rootid += body_subtreenum[rootid]

  subtree_linvel_out[worldid, 0] = linvel
  subtree_angmom_out[worldid, 0] = angmom


def subtree_vel(m: Model, d: Data, body_mom: Optional[wp.array] = None):
  """Computes subtree linear velocity and angular momentum.

  Sums each body's linear and angular momentum over its subtree, taking the angular momentum
  about the subtree center of mass.
  """
  if body_mom is None:
    body_mom = wp.empty((d.nworld, m.nbody), dtype=wp.spatial_vector)
  wp.launch(
    _subtree_vel_forward,
    dim=(d.nworld, m.nbody),
    inputs=[m.body_rootid, m.body_mass, m.body_inertia, d.xipos, d.xiquat, d.subtree_com, d.cvel],
    outputs=[body_mom],
  )
  wp.launch(
    _subtree_momentum,
    dim=(d.nworld, m.nbody),
    inputs=[m.body_subtreemass, m.body_subtreenum, d.xipos, d.subtree_com, body_mom],
    outputs=[d.subtree_linvel, d.subtree_angmom],
  )
  wp.launch(
    _subtree_momentum_world,
    dim=d.nworld,
    inputs=[m.nbody, m.body_subtreemass, m.body_subtreenum, d.subtree_com, d.subtree_linvel, d.subtree_angmom, body_mom],
    outputs=[d.subtree_linvel, d.subtree_angmom],
  )


@cache_kernel
def _joint_tendon(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    jnt_qposadr: wp.array[int],
    jnt_dofadr: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    tendon_jnt_adr: wp.array[int],
    wrap_jnt_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    # Data out:
    ten_J_out: wp.array2d[float],
    ten_length_out: wp.array2d[float],
  ):
    worldid, wrapid = wp.tid()

    tenid = tendon_jnt_adr[wrapid]
    wrapjntid = wrap_jnt_adr[wrapid]
    wrapobjid = wrap_objid[wrapjntid]
    prm = wrap_prm[worldid % wrap_prm.shape[0], wrapjntid]

    # add to length
    L = prm * qpos_in[worldid, jnt_qposadr[wrapobjid]]
    wp.atomic_add(ten_length_out[worldid], tenid, L)

    # add to moment
    dofadr = jnt_dofadr[wrapobjid]
    rowadr = ten_J_rowadr[tenid]
    rownnz = ten_J_rownnz[tenid]
    for k in range(rownnz):
      if ten_J_colind[rowadr + k] == dofadr:
        ten_J_out[worldid, rowadr + k] = prm
        break

  return kernel


@wp.func
def _accumulate_jac_chain(
  # Model:
  body_parentid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  offset: wp.vec3,
  vec: wp.vec3,
  bodyid: int,
  stop_bodyid: int,
  rowadr: int,
  rownnz: int,
  scale: float,
  worldid: int,
  # Data out:
  ten_J_out: wp.array2d[float],
):
  """Walk body chain from bodyid up to stop_bodyid (exclusive), accumulate Jacobian entries."""
  ptr = rownnz - 1
  bid = bodyid
  while bid > 0 and bid != stop_bodyid:
    bdofadr = body_dofadr[bid]
    bdofnum = body_dofnum[bid]
    # iterate DOFs in this body in descending order
    for k_rev in range(bdofnum):
      dof = bdofadr + bdofnum - 1 - k_rev
      # scan pointer backward to find matching colind entry
      while ptr >= 0:
        sparseid = rowadr + ptr
        if ten_J_colind[sparseid] <= dof:
          break
        ptr -= 1
      if ptr >= 0 and ten_J_colind[sparseid] == dof:
        cdof = cdof_in[worldid, dof]
        cdof_ang = wp.spatial_top(cdof)
        cdof_lin = wp.spatial_bottom(cdof)
        jacp = cdof_lin + wp.cross(cdof_ang, offset)
        J = wp.dot(jacp, vec) * scale
        if J != 0.0:
          wp.atomic_add(ten_J_out[worldid], sparseid, J)
    bid = body_parentid[bid]


@wp.func
def _capstan_jac_chain(
  # Model:
  body_parentid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  ten_J_colind: wp.array[int],
  # Data in:
  cdof_in: wp.array2d[wp.spatial_vector],
  # In:
  offset: wp.vec3,
  vec: wp.vec3,
  bodyid: int,
  stop_bodyid: int,
  rowadr: int,
  rownnz: int,
  scale: float,
  worldid: int,
  slipadr: int,
  nrow: int,
  grp: int,
  wtail: vec8,
  # Data out:
  ten_Jslip_out: wp.array2d[float],
):
  """Adds the Jacobian of a segment in tension group grp to the slip rows.

  Walks the body chain from bodyid up to stop_bodyid (exclusive):
  J_slip[b] = W_tail[b]*sum_{g<=b} Jgrp[g] - (1 - W_tail[b])*sum_{g>b} Jgrp[g].
  """
  ptr = rownnz - 1
  bid = bodyid
  while bid > 0 and bid != stop_bodyid:
    bdofadr = body_dofadr[bid]
    bdofnum = body_dofnum[bid]
    for k_rev in range(bdofnum):
      dof = bdofadr + bdofnum - 1 - k_rev
      while ptr >= 0:
        if ten_J_colind[rowadr + ptr] <= dof:
          break
        ptr -= 1
      if ptr >= 0 and ten_J_colind[rowadr + ptr] == dof:
        cdof = cdof_in[worldid, dof]
        jacp = wp.spatial_bottom(cdof) + wp.cross(wp.spatial_top(cdof), offset)
        J = wp.dot(jacp, vec) * scale
        if J != 0.0:
          for b in range(nrow):
            coef = wp.where(b < grp, wtail[b] - 1.0, wtail[b])
            if coef != 0.0:
              ten_Jslip_out[worldid, slipadr + b * rownnz + ptr] += coef * J
    bid = body_parentid[bid]


@wp.func
def _capstan_path_point(
  # Model:
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  # Data in:
  wrap_obj_in: wp.array2d[wp.vec2i],
  # In:
  worldid: int,
  wtype: int,
  objid: int,
  p: int,
  pend: int,
) -> Tuple[int, int]:
  """Number of path points of a wrap object (site: 1, geom: 2 if wrapped, else 0) and its body."""
  if wtype == WrapType.SITE:
    return 1, site_bodyid[objid]
  if p < pend and wrap_obj_in[worldid, p // 2][p % 2] == objid:
    return 2, geom_bodyid[objid]
  return 0, geom_bodyid[objid]


@wp.func
def _capstan_point(
  # Data in:
  wrap_xpos_in: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  p: int,
) -> wp.vec3:
  """Point p of the tendon paths."""
  wrap_pos = wrap_xpos_in[worldid, p // 2]
  return wp.where(p % 2 == 0, wp.spatial_top(wrap_pos), wp.spatial_bottom(wrap_pos))


@cache_kernel
def _spatial_site_tendon(max_ten_J_rownnz: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 2 * max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    site_bodyid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    tendon_site_pair_adr: wp.array[int],
    wrap_site_pair_adr: wp.array[int],
    wrap_site_pair_lca: wp.array[int],
    wrap_pulley_adr: wp.array[int],
    # Data in:
    site_xpos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    # Data out:
    ten_J_out: wp.array2d[float],
    ten_length_out: wp.array2d[float],
  ):
    worldid, elementid = wp.tid()

    # site pairs
    site_pair_adr = wrap_site_pair_adr[elementid]
    tenid = tendon_site_pair_adr[elementid]

    # pulley scaling
    pulley_scale = float(1.0)
    padr = wrap_pulley_adr[site_pair_adr]
    if padr >= 0:
      pulley_scale = math.safe_div(1.0, wrap_prm[worldid % wrap_prm.shape[0], padr])

    id0 = wrap_objid[site_pair_adr + 0]
    id1 = wrap_objid[site_pair_adr + 1]

    pnt0 = site_xpos_in[worldid, id0]
    pnt1 = site_xpos_in[worldid, id1]
    dif = pnt1 - pnt0
    vec, length = math.normalize_with_norm(dif)
    wp.atomic_add(ten_length_out[worldid], tenid, length * pulley_scale)

    if length < MJ_MINVAL:
      vec = wp.vec3(1.0, 0.0, 0.0)

    body0 = site_bodyid[id0]
    body1 = site_bodyid[id1]
    if body0 != body1:
      rownnz = ten_J_rownnz[tenid]
      rowadr = ten_J_rowadr[tenid]
      ancestor = wrap_site_pair_lca[elementid]
      if body0 != ancestor:
        offset0 = pnt0 - subtree_com_in[worldid, body_rootid[body0]]
        _accumulate_jac_chain(
          body_parentid,
          body_dofnum,
          body_dofadr,
          ten_J_colind,
          cdof_in,
          offset0,
          vec,
          body0,
          ancestor,
          rowadr,
          rownnz,
          -pulley_scale,
          worldid,
          ten_J_out,
        )
      if body1 != ancestor:
        offset1 = pnt1 - subtree_com_in[worldid, body_rootid[body1]]
        _accumulate_jac_chain(
          body_parentid,
          body_dofnum,
          body_dofadr,
          ten_J_colind,
          cdof_in,
          offset1,
          vec,
          body1,
          ancestor,
          rowadr,
          rownnz,
          pulley_scale,
          worldid,
          ten_J_out,
        )

  return kernel


@cache_kernel
def _spatial_geom_tendon(max_ten_J_rownnz: int, has_capstan: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4 * max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    qpos0: wp.array2d[float],
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_jntnum: wp.array[int],
    body_jntadr: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_qposadr: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    site_bodyid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    wrap_type: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    tendon_geom_adr: wp.array[int],
    wrap_geom_adr: wp.array[int],
    wrap_geom_lca: wp.array[wp.vec3i],
    wrap_pulley_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    xaxis_in: wp.array2d[wp.vec3],
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    site_xpos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    # Data out:
    ten_J_out: wp.array2d[float],
    ten_length_out: wp.array2d[float],
    # Out:
    wrap_geom_xpos_out: wp.array2d[wp.spatial_vector],
    wrap_geom_arc_out: wp.array2d[wp.vec2],
  ):
    worldid, elementid = wp.tid()
    wrap_adr = wrap_geom_adr[elementid]

    # chain of geoms, possibly starting with a spool: handled by _spatial_chain_tendon
    type_prev = wrap_type[wrap_adr - 1]
    type_next = wrap_type[wrap_adr + 1]
    if type_prev == WrapType.SPHERE or type_prev == WrapType.CYLINDER or type_prev == WrapType.SPOOL:
      return
    if type_next == WrapType.SPHERE or type_next == WrapType.CYLINDER:
      return

    tenid = tendon_geom_adr[elementid]
    wrap_prm_id = worldid % wrap_prm.shape[0]

    # pulley scaling
    pulley_scale = float(1.0)
    padr = wrap_pulley_adr[wrap_adr]
    if padr >= 0:
      pulley_scale = math.safe_div(1.0, wrap_prm[wrap_prm_id, padr])

    # site-geom-site
    wrap_objid_site0 = wrap_objid[wrap_adr - 1]
    wrap_objid_geom = wrap_objid[wrap_adr + 0]
    wrap_objid_site1 = wrap_objid[wrap_adr + 1]

    # get site positions before and after geom
    site_pnt0 = site_xpos_in[worldid, wrap_objid_site0]
    site_pnt1 = site_xpos_in[worldid, wrap_objid_site1]

    # get geom information
    geom_xpos = geom_xpos_in[worldid, wrap_objid_geom]
    geom_xmat = math.quat_to_mat(geom_xquat_in[worldid, wrap_objid_geom])
    geomsize = geom_size[worldid % geom_size.shape[0], wrap_objid_geom][0]
    geom_type = wrap_type[wrap_adr]

    # get body ids for site-geom-site instances
    bodyid_site0 = site_bodyid[wrap_objid_site0]
    bodyid_geom = geom_bodyid[wrap_objid_geom]
    bodyid_site1 = site_bodyid[wrap_objid_site1]
    lca = wrap_geom_lca[elementid]

    wrapprm = wrap_prm[wrap_prm_id, wrap_adr]

    geom_theta = float(-1.0)
    if geom_type == WrapType.SPOOL:
      # the hinge of the spool is the last joint of the cylinder's body
      jntid = body_jntadr[bodyid_geom] + body_jntnum[bodyid_geom] - 1

      # hinge axis along or against the cylinder axis
      sgn = wp.where(wp.dot(xaxis_in[worldid, jntid], geom_xmat[:, 2]) < 0.0, -1.0, 1.0)

      # the hinge rotates the anchor around the cylinder axis, relative to the next site; wrap_prm
      # is the winding in qpos0 in the sense of the hinge
      qadr = jnt_qposadr[jntid]
      wind = -sgn * (wrapprm + (qpos_in[worldid, qadr] - qpos0[worldid % qpos0.shape[0], qadr]))

      # wind from the first site, the hinge angle selects the number of turns
      length_geomgeom, geom_pnt0, geom_pnt1 = util_misc.wrap_spool(site_pnt0, site_pnt1, geom_xpos, geom_xmat, geomsize, wind)
    else:
      # find wrap object sidesite (if it exists)
      sideid = int(wp.round(wrapprm))
      if sideid >= 0:
        side = site_xpos_in[worldid, sideid]
      else:
        side = wp.vec3(MJ_MAXVAL)

      # compute geom wrap length and connect points (if wrap occurs)
      length_geomgeom, geom_pnt0, geom_pnt1, geom_theta = util_misc.wrap_geom(
        site_pnt0, site_pnt1, geom_xpos, geom_xmat, geomsize, geom_type, side
      )

    # store geom points (and arc length + turning angle for capstan tendons)
    wrap_geom_xpos_out[worldid, elementid] = wp.spatial_vector(geom_pnt0, geom_pnt1)
    if wp.static(has_capstan):
      wrap_geom_arc_out[worldid, elementid] = wp.vec2(length_geomgeom, geom_theta)

    rownnz = ten_J_rownnz[tenid]
    rowadr = ten_J_rowadr[tenid]

    if length_geomgeom >= 0.0:
      dif_sitegeom = geom_pnt0 - site_pnt0
      dif_geomsite = site_pnt1 - geom_pnt1
      vec_sitegeom, length_sitegeom = math.normalize_with_norm(dif_sitegeom)
      vec_geomsite, length_geomsite = math.normalize_with_norm(dif_geomsite)

      # length
      length_sitegeomsite = length_sitegeom + length_geomgeom + length_geomsite

      if length_sitegeomsite:
        wp.atomic_add(ten_length_out[worldid], tenid, length_sitegeomsite * pulley_scale)

      # moment
      if length_sitegeom < MJ_MINVAL:
        vec_sitegeom = wp.vec3(1.0, 0.0, 0.0)

      if length_geomsite < MJ_MINVAL:
        vec_geomsite = wp.vec3(1.0, 0.0, 0.0)

      dif_body_sitegeom = bodyid_site0 != bodyid_geom
      dif_body_geomsite = bodyid_geom != bodyid_site1

      # site-geom segment
      if dif_body_sitegeom:
        ancestor_sitegeom = lca[0]
        if bodyid_site0 != ancestor_sitegeom:
          offset_site0 = site_pnt0 - subtree_com_in[worldid, body_rootid[bodyid_site0]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset_site0,
            vec_sitegeom,
            bodyid_site0,
            ancestor_sitegeom,
            rowadr,
            rownnz,
            -pulley_scale,
            worldid,
            ten_J_out,
          )
        if bodyid_geom != ancestor_sitegeom:
          offset_geom0 = geom_pnt0 - subtree_com_in[worldid, body_rootid[bodyid_geom]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset_geom0,
            vec_sitegeom,
            bodyid_geom,
            ancestor_sitegeom,
            rowadr,
            rownnz,
            pulley_scale,
            worldid,
            ten_J_out,
          )

      # geom-site segment
      if dif_body_geomsite:
        ancestor_geomsite = lca[1]
        if bodyid_geom != ancestor_geomsite:
          offset_geom1 = geom_pnt1 - subtree_com_in[worldid, body_rootid[bodyid_geom]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset_geom1,
            vec_geomsite,
            bodyid_geom,
            ancestor_geomsite,
            rowadr,
            rownnz,
            -pulley_scale,
            worldid,
            ten_J_out,
          )
        if bodyid_site1 != ancestor_geomsite:
          offset_site1 = site_pnt1 - subtree_com_in[worldid, body_rootid[bodyid_site1]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset_site1,
            vec_geomsite,
            bodyid_site1,
            ancestor_geomsite,
            rowadr,
            rownnz,
            pulley_scale,
            worldid,
            ten_J_out,
          )
    else:
      dif_sitesite = site_pnt1 - site_pnt0
      vec_sitesite, length_sitesite = math.normalize_with_norm(dif_sitesite)

      # length
      if length_sitesite:
        wp.atomic_add(ten_length_out[worldid], tenid, length_sitesite * pulley_scale)

      # moment
      if length_sitesite < MJ_MINVAL:
        vec_sitesite = wp.vec3(1.0, 0.0, 0.0)

      if bodyid_site0 != bodyid_site1:
        ancestor_sitesite = lca[2]
        if bodyid_site0 != ancestor_sitesite:
          offset_site0 = site_pnt0 - subtree_com_in[worldid, body_rootid[bodyid_site0]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset_site0,
            vec_sitesite,
            bodyid_site0,
            ancestor_sitesite,
            rowadr,
            rownnz,
            -pulley_scale,
            worldid,
            ten_J_out,
          )
        if bodyid_site1 != ancestor_sitesite:
          offset_site1 = site_pnt1 - subtree_com_in[worldid, body_rootid[bodyid_site1]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset_site1,
            vec_sitesite,
            bodyid_site1,
            ancestor_sitesite,
            rowadr,
            rownnz,
            pulley_scale,
            worldid,
            ten_J_out,
          )

  return kernel


@cache_kernel
def _spatial_chain_tendon(
  max_ten_J_rownnz: int,
  max_wrap_chain: int,
  has_capstan: bool = False,
  deterministic: bool = False,
):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 2 * (max_wrap_chain + 1) * max_ten_J_rownnz

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    qpos0: wp.array2d[float],
    body_parentid: wp.array[int],
    body_rootid: wp.array[int],
    body_jntnum: wp.array[int],
    body_jntadr: wp.array[int],
    body_dofnum: wp.array[int],
    body_dofadr: wp.array[int],
    jnt_qposadr: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    site_bodyid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    wrap_type: wp.array[int],
    wrap_objid: wp.array[int],
    wrap_prm: wp.array2d[float],
    tendon_geom_adr: wp.array[int],
    wrap_geom_adr: wp.array[int],
    wrap_chain_adr: wp.array[int],
    max_wrap_chain: int,
    wrap_pulley_adr: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    xaxis_in: wp.array2d[wp.vec3],
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    site_xpos_in: wp.array2d[wp.vec3],
    subtree_com_in: wp.array2d[wp.vec3],
    cdof_in: wp.array2d[wp.spatial_vector],
    # Data out:
    ten_J_out: wp.array2d[float],
    ten_length_out: wp.array2d[float],
    # Out:
    circle_out: wp.array3d[wp.vec3],
    poly_out: wp.array3d[wp.vec2],
    pre_out: wp.array3d[float],
    orient_out: wp.array3d[int],
    node_out: wp.array3d[wp.vec2i],
    tan_out: wp.array3d[wp.vec4],
    best_out: wp.array3d[float],
    arg_out: wp.array3d[int],
    path_out: wp.array3d[wp.vec2i],
    wrap_geom_xpos_out: wp.array2d[wp.spatial_vector],
    wrap_geom_arc_out: wp.array2d[wp.vec2],
    wrap_chain_dir_out: wp.array2d[wp.vec3],
  ):
    worldid, chainid = wp.tid()
    elementid = wrap_chain_adr[chainid]
    adr = wrap_geom_adr[elementid]
    tenid = tendon_geom_adr[elementid]

    # pulley scaling
    wrap_prm_id = worldid % wrap_prm.shape[0]
    pulley_scale = float(1.0)
    padr = wrap_pulley_adr[adr]
    if padr >= 0:
      pulley_scale = math.safe_div(1.0, wrap_prm[wrap_prm_id, padr])

    # spool: the drum precedes the idlers
    spool = wrap_type[adr] == WrapType.SPOOL
    nspool = wp.where(spool, 1, 0)

    # number of geoms, and of idlers
    ngeom = int(0)
    for k in range(max_wrap_chain):
      wtype = wrap_type[adr + k]
      if wtype != WrapType.SPHERE and wtype != WrapType.CYLINDER and (k > 0 or wtype != WrapType.SPOOL):
        break
      ngeom += 1
    n = ngeom - nspool

    # sites before and after the chain
    site0 = wrap_objid[adr - 1]
    site1 = wrap_objid[adr + ngeom]
    site_pnt0 = site_xpos_in[worldid, site0]
    site_pnt1 = site_xpos_in[worldid, site1]

    # map to an axis-only frame of the first cylinder, or of the drum of a spool, whose xy plane
    # contains all circles (independent of spin about the cylinder axis)
    geomid0 = wrap_objid[adr]
    xpos = geom_xpos_in[worldid, geomid0]
    xmat = util_misc.axis_frame(math.quat_to_mat(geom_xquat_in[worldid, geomid0])[:, 2])
    xmatT = wp.transpose(xmat)
    p0 = xmatT @ (site_pnt0 - xpos)
    p1 = xmatT @ (site_pnt1 - xpos)
    anchor = wp.vec2(p0[0], p0[1])
    end = wp.vec4(p0[0], p0[1], p1[0], p1[1])

    # the polyline starts at the center of the drum of a spool
    circle = circle_out[worldid, chainid]
    poly = poly_out[worldid, chainid]
    poly[0] = wp.where(spool, wp.vec2(0.0), anchor)
    poly[n + 1] = wp.vec2(p1[0], p1[1])
    for k in range(n):
      geomid = wrap_objid[adr + nspool + k]
      loc = xmatT @ (geom_xpos_in[worldid, geomid] - xpos)
      center = wp.vec2(loc[0], loc[1])
      radius = geom_size[worldid % geom_size.shape[0], geomid][0]
      circle[k] = wp.vec3(loc[0], loc[1], radius)

      # sidesite projected onto the circle
      sideid = int(wp.round(wrap_prm[wrap_prm_id, adr + nspool + k]))
      side = xmatT @ (site_xpos_in[worldid, sideid] - xpos)
      dif = wp.vec2(side[0], side[1]) - center
      nrm = wp.length(dif)
      if nrm < MJ_MINVAL:
        dif = wp.vec2(1.0, 0.0)
      else:
        dif = dif / nrm
      poly[k + 1] = center + radius * dif

    # no wrap points unless the path touches the geom
    for k in range(ngeom):
      wrap_geom_xpos_out[worldid, elementid + k] = wp.spatial_vector(wp.vec3(MJ_MAXVAL), wp.vec3(MJ_MAXVAL))
      if wp.static(has_capstan):
        wrap_geom_arc_out[worldid, elementid + k] = wp.vec2(-1.0, -1.0)

    pre = pre_out[worldid, chainid]
    orient = orient_out[worldid, chainid]
    node = node_out[worldid, chainid]
    tan_scratch = tan_out[worldid, chainid]
    best = best_out[worldid, chainid]
    arg = arg_out[worldid, chainid]
    path = path_out[worldid, chainid]

    # spool: the tendon is wound on the drum if the arc from the entry point, where the tendon from
    # the anchor touches the drum, to the exit point, where it leaves towards the idlers, is
    # positive in the direction of the winding angle; otherwise it is paid out and starts at the
    # anchor
    wound = bool(False)
    o0 = int(0)
    r0 = float(0.0)
    chain_end = end
    dentry = wp.vec2(0.0)
    dexit = wp.vec2(0.0)
    darc = float(0.0)
    len0 = float(0.0)
    npath = int(0)
    if spool:
      rdrum = geom_size[worldid % geom_size.shape[0], geomid0][0]
      sqlen0 = wp.dot(anchor, anchor)
      if sqlen0 >= MJ_MINVAL and rdrum >= MJ_MINVAL:
        # winding angle from the anchor to the center of the first idler listed, the branch
        # nearest to the one predicted by the hinge angle; wrap_prm is the winding in qpos0 in the
        # sense of the hinge
        bodyid = geom_bodyid[geomid0]
        jntid = body_jntadr[bodyid] + body_jntnum[bodyid] - 1
        sgn = wp.where(wp.dot(xaxis_in[worldid, jntid], xmat[:, 2]) < 0.0, -1.0, 1.0)
        qadr = jnt_qposadr[jntid]
        prm = wrap_prm[worldid % wrap_prm.shape[0], adr]
        predicted = -sgn * (prm + (qpos_in[worldid, qadr] - qpos0[worldid % qpos0.shape[0], qadr]))
        ref = wp.vec2(circle[0][0], circle[0][1])
        angle = wp.atan2(anchor[0] * ref[1] - anchor[1] * ref[0], wp.dot(anchor, ref))
        wind = angle + 2.0 * wp.pi * wp.round((predicted - angle) / (2.0 * wp.pi))
        o0 = wp.where(wind > 0.0, 1, -1)

        # wrapping chain that starts on the drum, exit point
        drum_end = wp.vec4(0.0, 0.0, p1[0], p1[1])
        npath = util_misc.wrap_chain(drum_end, n, circle, poly, rdrum, o0, pre, orient, node, tan_scratch, best, arg, path)

        # end site inside the drum with no active idler: skip the drum wrap, as for n == 0
        sqrad = rdrum * rdrum
        sqlen1 = p1[0] * p1[0] + p1[1] * p1[1]
        if npath > 2 or sqlen1 >= sqrad:
          tan0, u0, alpha0 = util_misc.chain_piece(drum_end, n, circle, poly, pre, path, 0, wp.vec4(0.0), rdrum)
          dexit = wp.vec2(tan0[0], tan0[1])

          # entry point: tangent point from an anchor outside the drum, or its projection
          if sqlen0 > sqrad:
            sqrt0 = wp.sqrt(sqlen0 - sqrad)
            so0 = float(o0)
            dentry = (
              wp.vec2(
                anchor[0] * sqrad - so0 * rdrum * anchor[1] * sqrt0,
                anchor[1] * sqrad + so0 * rdrum * anchor[0] * sqrt0,
              )
              / sqlen0
            )
          else:
            dentry = anchor * (rdrum / wp.sqrt(sqlen0))

          # arc on the drum: winding angle less the angles from the anchor to the entry point and
          # from the exit point to the center of the first idler
          a_entry = wp.atan2(anchor[0] * dentry[1] - anchor[1] * dentry[0], wp.dot(anchor, dentry))
          a_exit = wp.atan2(dexit[0] * ref[1] - dexit[1] * ref[0], wp.dot(dexit, ref))
          darc = wind - a_entry - a_exit
          wound = float(o0) * darc > 0.0
          if wound:
            r0 = rdrum
            chain_end = drum_end
            len0 = wp.length(anchor - dentry) + rdrum * wp.abs(darc)

    # planar wrap from the anchor point, unless wound on a drum; a paid out spool keeps the polyline
    # from the center of the drum, so that the sides of the idlers do not change at payout
    if not wound:
      npath = util_misc.wrap_chain(end, n, circle, poly, 0.0, o0, pre, orient, node, tan_scratch, best, arg, path)

    # unroll the axial coordinate: linear in cumulative planar length
    slope = float(0.0)
    if p1[2] != p0[2]:
      length2 = len0
      prev = wp.vec4(0.0)
      for q in range(npath - 1):
        tan1, u1, alpha1 = util_misc.chain_piece(chain_end, n, circle, poly, pre, path, q, prev, r0)
        length2 += wp.length(wp.vec2(tan1[2] - tan1[0], tan1[3] - tan1[1]))
        if q > 0:
          length2 += circle[path[q][0] - 1][2] * wp.abs(alpha1)
        prev = tan1
      if length2 > MJ_MINVAL:
        slope = (p1[2] - p0[2]) / length2
    helix = wp.sqrt(1.0 + slope * slope)

    rownnz = ten_J_rownnz[tenid]
    rowadr = ten_J_rowadr[tenid]

    # straight pieces and arcs, moments if consecutive points are in different bodies
    length = float(0.0)
    cum = float(0.0)
    pnt0 = wp.vec3(site_pnt0)
    body0 = int(site_bodyid[site0])

    # spool wound: straight piece from the anchor to the entry point, helical arc to the exit point
    if wound:
      drumbody = geom_bodyid[geomid0]
      cum += wp.length(anchor - dentry)
      entry0 = xmat @ wp.vec3(dentry[0], dentry[1], p0[2] + slope * cum) + xpos
      arc0 = r0 * wp.abs(darc)
      cum += arc0
      exit0 = xmat @ wp.vec3(dexit[0], dexit[1], p0[2] + slope * cum) + xpos
      wrap_geom_xpos_out[worldid, elementid] = wp.spatial_vector(entry0, exit0)
      if wp.static(has_capstan):
        wrap_geom_arc_out[worldid, elementid] = wp.vec2(arc0 * helix, -1.0)
      vec0, seglen0 = math.normalize_with_norm(entry0 - site_pnt0)
      length += seglen0 + arc0 * helix
      if body0 != drumbody and seglen0 >= MJ_MINVAL:
        ancestor0 = _body_lca(body_parentid, body0, drumbody)
        if body0 != ancestor0:
          offset0 = site_pnt0 - subtree_com_in[worldid, body_rootid[body0]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset0,
            vec0,
            body0,
            ancestor0,
            rowadr,
            rownnz,
            -pulley_scale,
            worldid,
            ten_J_out,
          )
        if drumbody != ancestor0:
          offset1 = entry0 - subtree_com_in[worldid, body_rootid[drumbody]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset1,
            vec0,
            drumbody,
            ancestor0,
            rowadr,
            rownnz,
            pulley_scale,
            worldid,
            ten_J_out,
          )
      pnt0 = exit0
      body0 = drumbody

    entry = wp.vec3(0.0)
    prev = wp.vec4(0.0)
    for q in range(npath - 1):
      tan, u, alpha = util_misc.chain_piece(chain_end, n, circle, poly, pre, path, q, prev, r0)
      prev = tan

      # arc on the idler where the piece starts, ending at its exit point
      if q > 0:
        kgeom = path[q][0] - 1
        arc = circle[kgeom][2] * wp.abs(alpha)
        cum += arc
        pnt0 = xmat @ wp.vec3(tan[0], tan[1], p0[2] + slope * cum) + xpos
        body0 = geom_bodyid[wrap_objid[adr + nspool + kgeom]]
        wrap_geom_xpos_out[worldid, elementid + nspool + kgeom] = wp.spatial_vector(entry, pnt0)
        if wp.static(has_capstan):
          wrap_geom_arc_out[worldid, elementid + nspool + kgeom] = wp.vec2(arc * helix, wp.abs(alpha) / helix)
        length += arc * helix

      # straight piece, ending at the entry point of the next idler or at the last site
      cum += wp.length(wp.vec2(tan[2] - tan[0], tan[3] - tan[1]))
      knext = path[q + 1][0] - 1
      if knext < n:
        pnt1 = xmat @ wp.vec3(tan[2], tan[3], p0[2] + slope * cum) + xpos
        body1 = geom_bodyid[wrap_objid[adr + nspool + knext]]
        entry = pnt1
      else:
        pnt1 = site_pnt1
        body1 = site_bodyid[site1]
      vec, seglen = math.normalize_with_norm(pnt1 - pnt0)
      length += seglen

      if body0 != body1:
        # zero length (touching or pinched circles): direction from the planar wrap
        if seglen < MJ_MINVAL:
          vec, _ = math.normalize_with_norm(wp.vec3(u[0], u[1], slope))
          vec = xmat @ vec
          if wp.static(has_capstan):
            wrap_chain_dir_out[worldid, adr + wp.where(knext < n, nspool + knext, ngeom)] = vec
        ancestor = _body_lca(body_parentid, body0, body1)
        if body0 != ancestor:
          offset0 = pnt0 - subtree_com_in[worldid, body_rootid[body0]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset0,
            vec,
            body0,
            ancestor,
            rowadr,
            rownnz,
            -pulley_scale,
            worldid,
            ten_J_out,
          )
        if body1 != ancestor:
          offset1 = pnt1 - subtree_com_in[worldid, body_rootid[body1]]
          _accumulate_jac_chain(
            body_parentid,
            body_dofnum,
            body_dofadr,
            ten_J_colind,
            cdof_in,
            offset1,
            vec,
            body1,
            ancestor,
            rowadr,
            rownnz,
            pulley_scale,
            worldid,
            ten_J_out,
          )

    wp.atomic_add(ten_length_out[worldid], tenid, length * pulley_scale)

  return kernel


@wp.func
def _write_wrap_point(
  # In:
  worldid: int,
  idx: int,
  pnt: wp.vec3,
  objid: int,
  # Data out:
  wrap_obj_out: wp.array2d[wp.vec2i],
  wrap_xpos_out: wp.array2d[wp.spatial_vector],
):
  row = idx // 2
  col = idx % 2
  wrap_xpos_out[worldid, row][3 * col + 0] = pnt[0]
  wrap_xpos_out[worldid, row][3 * col + 1] = pnt[1]
  wrap_xpos_out[worldid, row][3 * col + 2] = pnt[2]
  wrap_obj_out[worldid, row][col] = objid


@wp.kernel
def _spatial_tendon_wrapnum(
  # Model:
  tendon_type: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  wrap_type: wp.array[int],
  tendon_geom_wrapadr: wp.array[int],
  # In:
  wrap_geom_xpos_in: wp.array2d[wp.spatial_vector],
  # Data out:
  ten_wrapnum_out: wp.array2d[int],
):
  worldid, tenid = wp.tid()

  # fixed tendon has no wrap points
  if tendon_type[tenid] == TendonType.FIXED:
    ten_wrapnum_out[worldid, tenid] = 0
    return

  # site and pulley: one point; geom: two points if the tendon wraps around it
  adr = tendon_adr[tenid]
  wrapgeomid = tendon_geom_wrapadr[tenid]
  wrapnum = int(0)
  for j in range(tendon_num[tenid]):
    wtype = wrap_type[adr + j]
    if wtype == WrapType.SITE or wtype == WrapType.PULLEY:
      wrapnum += 1
    else:
      if wp.norm_l2(wp.spatial_top(wrap_geom_xpos_in[worldid, wrapgeomid])) < MJ_MAXVAL:
        wrapnum += 2
      wrapgeomid += 1

  ten_wrapnum_out[worldid, tenid] = wrapnum


@wp.kernel
def _spatial_tendon_wrapadr(
  # Model:
  ntendon: int,
  # Data in:
  ten_wrapnum_in: wp.array2d[int],
  # Data out:
  ten_wrapadr_out: wp.array2d[int],
):
  worldid = wp.tid()
  wrapcount = int(0)
  for i in range(ntendon):
    ten_wrapadr_out[worldid, i] = wrapcount
    wrapcount += ten_wrapnum_in[worldid, i]


@wp.kernel(module="unique", enable_backward=False)
def _spatial_tendon_wrap(
  # Model:
  tendon_type: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  wrap_type: wp.array[int],
  wrap_objid: wp.array[int],
  tendon_geom_wrapadr: wp.array[int],
  # Data in:
  site_xpos_in: wp.array2d[wp.vec3],
  ten_wrapadr_in: wp.array2d[int],
  ten_wrapnum_in: wp.array2d[int],
  # In:
  wrap_geom_xpos_in: wp.array2d[wp.spatial_vector],
  # Data out:
  wrap_obj_out: wp.array2d[wp.vec2i],
  wrap_xpos_out: wp.array2d[wp.spatial_vector],
):
  worldid, tenid = wp.tid()

  # zero the unused tail of the path, split across the tendon threads of this world
  ntendon = ten_wrapadr_in.shape[1]
  total = ten_wrapadr_in[worldid, ntendon - 1] + ten_wrapnum_in[worldid, ntendon - 1]
  if tenid == 0 and total % 2 == 1:
    _write_wrap_point(worldid, total, wp.vec3(0.0), 0, wrap_obj_out, wrap_xpos_out)
  r = (total + 1) // 2 + tenid
  while r < wrap_obj_out.shape[1]:
    wrap_xpos_out[worldid, r] = wp.spatial_vector()
    wrap_obj_out[worldid, r] = wp.vec2i()
    r += ntendon

  # process fixed tendon
  if tendon_type[tenid] == TendonType.FIXED:
    return

  # process spatial tendon
  adr = tendon_adr[tenid]
  wrapcount = ten_wrapadr_in[worldid, tenid]
  wrapgeomid = tendon_geom_wrapadr[tenid]
  tendonnum = tendon_num[tenid]

  j = int(0)
  while j < tendonnum - 1:
    # get 1st and 2nd object
    type0 = wrap_type[adr + j + 0]
    type1 = wrap_type[adr + j + 1]
    id0 = wrap_objid[adr + j + 0]
    id1 = wrap_objid[adr + j + 1]

    # pulley
    pulley0 = type0 == WrapType.PULLEY
    if pulley0 or type1 == WrapType.PULLEY:
      if pulley0:
        _write_wrap_point(worldid, wrapcount, wp.vec3(0.0), -2, wrap_obj_out, wrap_xpos_out)
        wrapcount += 1

      # move to next
      j += 1
      continue

    # init sequence; assume it starts with site
    wpnt_site0 = site_xpos_in[worldid, id0]

    # second and third objects are geoms: process chain site-geom-...-geom-site, the first geom
    # can be a spool
    geom1 = type1 == WrapType.SPHERE or type1 == WrapType.CYLINDER or type1 == WrapType.SPOOL
    chain = False
    if geom1:
      type2 = wrap_type[adr + j + 2]
      chain = type2 == WrapType.SPHERE or type2 == WrapType.CYLINDER
    if chain:
      _write_wrap_point(worldid, wrapcount, wpnt_site0, -1, wrap_obj_out, wrap_xpos_out)
      wrapcount += 1

      # geoms touched by the path: entry and exit points
      ngeom = int(0)
      for k in range(tendonnum - j - 2):
        wtype = wrap_type[adr + j + 1 + k]
        if wtype != WrapType.SPHERE and wtype != WrapType.CYLINDER and (k > 0 or wtype != WrapType.SPOOL):
          break
        ngeom += 1
        wrap_geom_xpos = wrap_geom_xpos_in[worldid, wrapgeomid]
        wrapgeomid += 1
        wpnt_geom0 = wp.spatial_top(wrap_geom_xpos)
        if wp.norm_l2(wpnt_geom0) < MJ_MAXVAL:
          geomid = wrap_objid[adr + j + 1 + k]
          _write_wrap_point(worldid, wrapcount + 0, wpnt_geom0, geomid, wrap_obj_out, wrap_xpos_out)
          _write_wrap_point(worldid, wrapcount + 1, wp.spatial_bottom(wrap_geom_xpos), geomid, wrap_obj_out, wrap_xpos_out)
          wrapcount += 2

      j += ngeom + 1
      id1 = wrap_objid[adr + j]

    # second object is geom: process site-geom-site
    elif geom1:
      wrap_geom_xpos = wrap_geom_xpos_in[worldid, wrapgeomid]
      wpnt_geom0 = wp.spatial_top(wrap_geom_xpos)
      wrapgeomid += 1

      wrapid = id1
      id1 = wrap_objid[adr + j + 2]
      if wp.norm_l2(wpnt_geom0) < MJ_MAXVAL:
        _write_wrap_point(worldid, wrapcount + 0, wpnt_site0, -1, wrap_obj_out, wrap_xpos_out)
        _write_wrap_point(worldid, wrapcount + 1, wpnt_geom0, wrapid, wrap_obj_out, wrap_xpos_out)
        _write_wrap_point(worldid, wrapcount + 2, wp.spatial_bottom(wrap_geom_xpos), wrapid, wrap_obj_out, wrap_xpos_out)
        wrapcount += 3
      else:
        _write_wrap_point(worldid, wrapcount, wpnt_site0, -1, wrap_obj_out, wrap_xpos_out)
        wrapcount += 1
      j += 2
    else:
      _write_wrap_point(worldid, wrapcount, wpnt_site0, -1, wrap_obj_out, wrap_xpos_out)
      wrapcount += 1
      j += 1

    # assign last site before pulley or tendon end
    if adr + j + 1 < wrap_type.shape[0]:
      last_before_pulley = wrap_type[adr + j + 1] == WrapType.PULLEY
    else:
      last_before_pulley = False

    if j == tendonnum - 1 or last_before_pulley:
      _write_wrap_point(worldid, wrapcount, site_xpos_in[worldid, id1], -1, wrap_obj_out, wrap_xpos_out)
      wrapcount += 1


@wp.kernel
def _capstan_tendon(
  # Model:
  body_parentid: wp.array[int],
  body_rootid: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  geom_bodyid: wp.array[int],
  site_bodyid: wp.array[int],
  tendon_tensionref: wp.array[int],
  tendon_adr: wp.array[int],
  tendon_num: wp.array[int],
  tendon_capadr: wp.array[int],
  tendon_capnum: wp.array[int],
  tendon_slipadr: wp.array[int],
  ten_J_rownnz: wp.array[int],
  ten_J_rowadr: wp.array[int],
  ten_J_colind: wp.array[int],
  wrap_type: wp.array[int],
  wrap_objid: wp.array[int],
  wrap_capstan: wp.array2d[float],
  tendon_geom_wrapadr: wp.array[int],
  capblock_tendonid: wp.array[int],
  # Data in:
  subtree_com_in: wp.array2d[wp.vec3],
  cdof_in: wp.array2d[wp.spatial_vector],
  ten_wrapadr_in: wp.array2d[int],
  ten_wrapnum_in: wp.array2d[int],
  wrap_obj_in: wp.array2d[wp.vec2i],
  wrap_xpos_in: wp.array2d[wp.spatial_vector],
  # In:
  wrap_geom_arc_in: wp.array2d[wp.vec2],
  wrap_chain_dir_in: wp.array2d[wp.vec3],
  # Data out:
  ten_Jslip_out: wp.array2d[float],
  cap_beta_out: wp.array2d[float],
  cap_weight_out: wp.array2d[float],
):
  """Bend angles, tail weights and slip Jacobians of a frictional tendon, along its path points."""
  worldid, blockid = wp.tid()
  tenid = capblock_tendonid[blockid]
  adr = tendon_adr[tenid]
  num = tendon_num[tenid]
  capnum = tendon_capnum[tenid]
  ref = tendon_tensionref[tenid]
  pbeg = ten_wrapadr_in[worldid, tenid]
  pend = pbeg + ten_wrapnum_in[worldid, tenid]
  wrap_capstan_id = worldid % wrap_capstan.shape[0]

  # bend angles from adjacent segment directions or wrapped geom geometry, and group lengths
  beta = vec8(0.0)
  grplen = vec9(0.0)
  grp = int(0)
  nlift = int(0)
  p = pbeg
  wrapgeomid = tendon_geom_wrapadr[tenid]
  prevpnt = wp.vec3(0.0)
  has_prev = bool(False)
  segdir = wp.vec3(0.0)
  seglen = float(0.0)
  has_segdir = bool(False)
  bend = int(-1)
  bend_mu = float(0.0)
  bend_theta = float(-1.0)
  bend_dir0 = wp.vec3(0.0)
  bend_has0 = bool(False)
  for j in range(num):
    wtype = wrap_type[adr + j]
    objid = wrap_objid[adr + j]
    npnt, body = _capstan_path_point(geom_bodyid, site_bodyid, wrap_obj_in, worldid, wtype, objid, p, pend)

    is_geom = wtype == WrapType.SPHERE or wtype == WrapType.CYLINDER or wtype == WrapType.SPOOL
    geom_arc = wp.vec2(0.0, -1.0)
    if is_geom:
      geom_arc = wrap_geom_arc_in[worldid, wrapgeomid]
      wrapgeomid += 1
    arclen = geom_arc[0]

    mu = wrap_capstan[wrap_capstan_id, adr + j]
    geom_bend = (wtype == WrapType.SPHERE or wtype == WrapType.CYLINDER) and mu > 0.0 and j > 0 and j < num - 1
    if is_geom and npnt == 0 and geom_bend and grp + nlift < capnum:
      nlift += 1

    for k in range(npnt):
      pnt = _capstan_point(wrap_xpos_in, worldid, p)
      p += 1
      if k == 0:
        if has_prev:
          segdir, seglen = math.normalize_with_norm(pnt - prevpnt)
          has_segdir = seglen >= MJ_MINVAL
          grplen[grp] += seglen

          # resolve the previous bend once its outgoing straight segment is known
          if bend >= 0:
            if bend_theta >= 0.0:
              beta[bend] = bend_mu * bend_theta
            elif bend_has0 and has_segdir:
              beta[bend] = bend_mu * 2.0 * wp.atan2(wp.length(segdir - bend_dir0), wp.length(segdir + bend_dir0))
            bend = -1

          # advance past any lifted-off frictional geoms spanned by this segment
          if nlift > 0:
            grp = wp.min(grp + nlift, capnum)
            nlift = 0

        # entry of an active frictional geom: split arc 50/50 and start a new tension group
        if geom_bend and grp < capnum:
          grplen[grp] += 0.5 * arclen
          bend = grp
          bend_mu = mu
          bend_theta = geom_arc[1]
          bend_dir0 = segdir
          bend_has0 = has_segdir
          grp += 1
      else:
        # exit of an active geom (k == 1): add arc (or second half if frictional; skip spool drum)
        grplen[grp] += wp.where(geom_bend, 0.5 * arclen, wp.where(wtype == WrapType.SPOOL, 0.0, arclen))

      prevpnt = pnt
      has_prev = True

    # interior frictional site: starts a new tension group
    if wtype == WrapType.SITE and j > 0 and j < num - 1 and grp < capnum:
      if mu > 0.0:
        bend = grp
        bend_mu = mu
        bend_theta = -1.0
        bend_dir0 = segdir
        bend_has0 = has_segdir
        grp += 1

  # group weights of the tension reference
  ngrp = capnum + 1
  wgrp = vec9(0.0)
  if ref == TendonRef.FIRST:
    wgrp[0] = 1.0
  elif ref == TendonRef.LAST:
    wgrp[capnum] = 1.0
  else:
    ltot = float(0.0)
    for g in range(ngrp):
      ltot += grplen[g]
    inv_ltot = math.safe_div(1.0, ltot)
    inv_ngrp = 1.0 / float(ngrp)
    for g in range(ngrp):
      wgrp[g] = wp.where(ltot > MJ_MINVAL, grplen[g] * inv_ltot, inv_ngrp)

  # tail weights
  rownnz = ten_J_rownnz[tenid]
  rowadr = ten_J_rowadr[tenid]
  slipadr = tendon_slipadr[tenid]
  capadr = tendon_capadr[tenid]
  wtail = vec8(0.0)
  wsum = float(0.0)
  for i in range(capnum):
    b = capnum - 1 - i
    wsum += wgrp[b + 1]
    wtail[b] = wsum
    cap_weight_out[worldid, capadr + b] = wsum
    cap_beta_out[worldid, capadr + b] = beta[b]
    for k in range(rownnz):
      ten_Jslip_out[worldid, slipadr + b * rownnz + k] = 0.0

  if rownnz == 0:
    return

  # slip Jacobians J_slip[b] = W_tail[b]*J - sum_{g>b} Jgrp[g], from the segments of each group, so
  # that a bend with zero head or tail Jacobian gets an exactly zero row, as in mj_tendon
  grp = int(0)
  nlift = int(0)
  p = pbeg
  prevbody = int(-1)
  for j in range(num):
    wtype = wrap_type[adr + j]
    objid = wrap_objid[adr + j]
    npnt, body = _capstan_path_point(geom_bodyid, site_bodyid, wrap_obj_in, worldid, wtype, objid, p, pend)
    mu = wrap_capstan[wrap_capstan_id, adr + j]
    geom_bend = (wtype == WrapType.SPHERE or wtype == WrapType.CYLINDER) and mu > 0.0 and j > 0 and j < num - 1
    if npnt == 0 and geom_bend and grp + nlift < capnum:
      nlift += 1
    for k in range(npnt):
      pnt = _capstan_point(wrap_xpos_in, worldid, p)
      p += 1
      if k == 0:
        if prevbody >= 0 and body != prevbody:
          vec, seglen = math.normalize_with_norm(pnt - prevpnt)
          if seglen < MJ_MINVAL:
            if wtype == WrapType.SPOOL:
              vec = wp.vec3(0.0)
            else:
              vec = wp.vec3(1.0, 0.0, 0.0)
              if wrap_chain_dir_in.shape[1] > 0:
                cdir = wrap_chain_dir_in[worldid, adr + j]
                if wp.dot(cdir, cdir) > 0.0:
                  vec = cdir
          ancestor = _body_lca(body_parentid, prevbody, body)
          if prevbody != ancestor:
            offset0 = prevpnt - subtree_com_in[worldid, body_rootid[prevbody]]
            _capstan_jac_chain(
              body_parentid,
              body_dofnum,
              body_dofadr,
              ten_J_colind,
              cdof_in,
              offset0,
              vec,
              prevbody,
              ancestor,
              rowadr,
              rownnz,
              -1.0,
              worldid,
              slipadr,
              capnum,
              grp,
              wtail,
              ten_Jslip_out,
            )
          if body != ancestor:
            offset1 = pnt - subtree_com_in[worldid, body_rootid[body]]
            _capstan_jac_chain(
              body_parentid,
              body_dofnum,
              body_dofadr,
              ten_J_colind,
              cdof_in,
              offset1,
              vec,
              body,
              ancestor,
              rowadr,
              rownnz,
              1.0,
              worldid,
              slipadr,
              capnum,
              grp,
              wtail,
              ten_Jslip_out,
            )
        if nlift > 0:
          grp = wp.min(grp + nlift, capnum)
          nlift = 0
        if geom_bend and grp < capnum:
          grp += 1
      prevpnt = pnt
      prevbody = body

    if wtype == WrapType.SITE and j > 0 and j < num - 1 and grp < capnum:
      if mu > 0.0:
        grp += 1


@event_scope
def tendon(m: Model, d: Data):
  """Computes tendon lengths and moments.

  Updates the tendon length and moment arrays for all tendons in the model, including joint,
  site, and geom tendons.
  """
  if not m.ntendon:
    return

  d.ten_length.zero_()
  d.ten_J.zero_()

  # Cartesian 3D points (and wrap arc length / chain turning angle for capstan tendons)
  has_capstan = bool(m.ncap)
  nchain = m.wrap_chain_adr.size
  wrap_geom_xpos = wp.empty((d.nworld, m.nwrap), dtype=wp.spatial_vector)
  wrap_geom_arc = wp.empty((d.nworld, m.nwrap), dtype=wp.vec2) if has_capstan else wp.empty((0, 0), dtype=wp.vec2)
  wrap_chain_dir = wp.zeros((d.nworld, m.nwrap), dtype=wp.vec3) if has_capstan and nchain else wp.empty((0, 0), dtype=wp.vec3)

  # process joint tendons
  wp.launch(
    _joint_tendon(bool(m.opt.deterministic & DeterminismType.ATOMICS)),
    dim=(d.nworld, m.wrap_jnt_adr.size),
    inputs=[
      m.jnt_qposadr,
      m.jnt_dofadr,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.wrap_objid,
      m.wrap_prm,
      m.tendon_jnt_adr,
      m.wrap_jnt_adr,
      d.qpos,
    ],
    outputs=[d.ten_J, d.ten_length],
  )

  spatial_site = m.wrap_site_pair_adr.size > 0
  spatial_geom = m.wrap_geom_adr.size > 0

  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  # process spatial site tendons
  wp.launch(
    _spatial_site_tendon(m.max_ten_J_rownnz if det_atomics else 0, det_atomics),
    dim=(d.nworld, m.wrap_site_pair_adr.size),
    inputs=[
      m.body_parentid,
      m.body_rootid,
      m.body_dofnum,
      m.body_dofadr,
      m.site_bodyid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.wrap_objid,
      m.wrap_prm,
      m.tendon_site_pair_adr,
      m.wrap_site_pair_adr,
      m.wrap_site_pair_lca,
      m.wrap_pulley_adr,
      d.site_xpos,
      d.subtree_com,
      d.cdof,
    ],
    outputs=[d.ten_J, d.ten_length],
  )

  # process spatial geom tendons
  wp.launch(
    _spatial_geom_tendon(m.max_ten_J_rownnz if det_atomics else 0, has_capstan, det_atomics),
    dim=(d.nworld, m.wrap_geom_adr.size),
    inputs=[
      m.qpos0,
      m.body_parentid,
      m.body_rootid,
      m.body_jntnum,
      m.body_jntadr,
      m.body_dofnum,
      m.body_dofadr,
      m.jnt_qposadr,
      m.geom_bodyid,
      m.geom_size,
      m.site_bodyid,
      m.ten_J_rownnz,
      m.ten_J_rowadr,
      m.ten_J_colind,
      m.wrap_type,
      m.wrap_objid,
      m.wrap_prm,
      m.tendon_geom_adr,
      m.wrap_geom_adr,
      m.wrap_geom_lca,
      m.wrap_pulley_adr,
      d.qpos,
      d.xaxis,
      d.geom_xpos,
      d.geom_xquat,
      d.site_xpos,
      d.subtree_com,
      d.cdof,
    ],
    outputs=[d.ten_J, d.ten_length, wrap_geom_xpos, wrap_geom_arc],
    block_dim=m.block_dim.spatial_geom_tendon,
  )

  # process spatial tendon chains of geoms, with scratch for the planar wrap
  if nchain:
    nmax = m.max_wrap_chain
    nnode = 2 * nmax + 2
    scratch_shape = (d.nworld, nchain)
    wp.launch(
      _spatial_chain_tendon(m.max_ten_J_rownnz if det_atomics else 0, nmax if det_atomics else 0, has_capstan, det_atomics),
      dim=scratch_shape,
      inputs=[
        m.qpos0,
        m.body_parentid,
        m.body_rootid,
        m.body_jntnum,
        m.body_jntadr,
        m.body_dofnum,
        m.body_dofadr,
        m.jnt_qposadr,
        m.geom_bodyid,
        m.geom_size,
        m.site_bodyid,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.wrap_type,
        m.wrap_objid,
        m.wrap_prm,
        m.tendon_geom_adr,
        m.wrap_geom_adr,
        m.wrap_chain_adr,
        m.max_wrap_chain,
        m.wrap_pulley_adr,
        d.qpos,
        d.xaxis,
        d.geom_xpos,
        d.geom_xquat,
        d.site_xpos,
        d.subtree_com,
        d.cdof,
      ],
      outputs=[
        d.ten_J,
        d.ten_length,
        wp.empty(scratch_shape + (nmax,), dtype=wp.vec3),
        wp.empty(scratch_shape + (nmax + 2,), dtype=wp.vec2),
        wp.empty(scratch_shape + (nmax * (nmax + 2),), dtype=float),
        wp.empty(scratch_shape + (nmax,), dtype=int),
        wp.empty(scratch_shape + (nnode,), dtype=wp.vec2i),
        wp.empty(scratch_shape + (nnode * nnode,), dtype=wp.vec4),
        wp.empty(scratch_shape + (nnode * nnode,), dtype=float),
        wp.empty(scratch_shape + (nnode * nnode,), dtype=int),
        wp.empty(scratch_shape + (nmax + 2,), dtype=wp.vec2i),
        wrap_geom_xpos,
        wrap_geom_arc,
        wrap_chain_dir,
      ],
    )

  if spatial_site or spatial_geom:
    # wrap path: count points per (world, tendon), scan per world, then write per (world, tendon)
    wp.launch(
      _spatial_tendon_wrapnum,
      dim=(d.nworld, m.ntendon),
      inputs=[m.tendon_type, m.tendon_adr, m.tendon_num, m.wrap_type, m.tendon_geom_wrapadr, wrap_geom_xpos],
      outputs=[d.ten_wrapnum],
    )
    wp.launch(_spatial_tendon_wrapadr, dim=d.nworld, inputs=[m.ntendon, d.ten_wrapnum], outputs=[d.ten_wrapadr])
    wp.launch(
      _spatial_tendon_wrap,
      dim=(d.nworld, m.ntendon),
      inputs=[
        m.tendon_type,
        m.tendon_adr,
        m.tendon_num,
        m.wrap_type,
        m.wrap_objid,
        m.tendon_geom_wrapadr,
        d.site_xpos,
        d.ten_wrapadr,
        d.ten_wrapnum,
        wrap_geom_xpos,
      ],
      outputs=[d.wrap_obj, d.wrap_xpos],
      block_dim=m.block_dim.spatial_tendon_wrap,
    )

  # capstan friction: bend angles, tail weights and slip Jacobians of frictional tendons
  if m.ncap:
    wp.launch(
      _capstan_tendon,
      dim=(d.nworld, m.ncapblock),
      inputs=[
        m.body_parentid,
        m.body_rootid,
        m.body_dofnum,
        m.body_dofadr,
        m.geom_bodyid,
        m.site_bodyid,
        m.tendon_tensionref,
        m.tendon_adr,
        m.tendon_num,
        m.tendon_capadr,
        m.tendon_capnum,
        m.tendon_slipadr,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.wrap_type,
        m.wrap_objid,
        m.wrap_capstan,
        m.tendon_geom_wrapadr,
        m.capblock_tendonid,
        d.subtree_com,
        d.cdof,
        d.ten_wrapadr,
        d.ten_wrapnum,
        d.wrap_obj,
        d.wrap_xpos,
        wrap_geom_arc,
        wrap_chain_dir,
      ],
      outputs=[d.ten_Jslip, d.cap_beta, d.cap_weight],
    )
