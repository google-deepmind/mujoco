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
from typing import Optional

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import history
from mujoco.mjx.third_party.mujoco_warp._src import sleep
from mujoco.mjx.third_party.mujoco_warp._src import sort
from mujoco.mjx.third_party.mujoco_warp._src.collision_convex import convex_narrowphase
from mujoco.mjx.third_party.mujoco_warp._src.collision_convex import prepare_convex_context
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import CollisionContext
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import create_collision_context
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import sap_binary_search
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import sap_range
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import speculative_enabled
from mujoco.mjx.third_party.mujoco_warp._src.collision_flex import flex_collision
from mujoco.mjx.third_party.mujoco_warp._src.collision_flex import prepare_flex_context
from mujoco.mjx.third_party.mujoco_warp._src.collision_primitive import primitive_narrowphase
from mujoco.mjx.third_party.mujoco_warp._src.collision_sdf import prepare_sdf_context
from mujoco.mjx.third_party.mujoco_warp._src.collision_sdf import sdf_narrowphase
from mujoco.mjx.third_party.mujoco_warp._src.collision_speculative import geom_step_motion
from mujoco.mjx.third_party.mujoco_warp._src.collision_speculative import pair_min_size
from mujoco.mjx.third_party.mujoco_warp._src.collision_speculative import prepare_speculative_context
from mujoco.mjx.third_party.mujoco_warp._src.collision_speculative import speculative_begin_pass
from mujoco.mjx.third_party.mujoco_warp._src.collision_speculative import speculative_narrowphase
from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import upper_tri_index
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import BroadphaseFilter
from mujoco.mjx.third_party.mujoco_warp._src.types import BroadphaseType
from mujoco.mjx.third_party.mujoco_warp._src.types import CollisionType
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import SensorType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepState
from mujoco.mjx.third_party.mujoco_warp._src.types import mat23
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

# Corresponding table to MuJoCo's mjCOLLISIONFUNC table in engine_collision_driver.c
MJ_COLLISION_TABLE = {
  (GeomType.PLANE, GeomType.SPHERE): CollisionType.PRIMITIVE,
  (GeomType.PLANE, GeomType.CAPSULE): CollisionType.PRIMITIVE,
  (GeomType.PLANE, GeomType.ELLIPSOID): CollisionType.PRIMITIVE,
  (GeomType.PLANE, GeomType.CYLINDER): CollisionType.PRIMITIVE,
  (GeomType.PLANE, GeomType.BOX): CollisionType.PRIMITIVE,
  (GeomType.PLANE, GeomType.MESH): CollisionType.PRIMITIVE,
  (GeomType.HFIELD, GeomType.SPHERE): CollisionType.CONVEX,
  (GeomType.HFIELD, GeomType.CAPSULE): CollisionType.CONVEX,
  (GeomType.HFIELD, GeomType.ELLIPSOID): CollisionType.CONVEX,
  (GeomType.HFIELD, GeomType.CYLINDER): CollisionType.CONVEX,
  (GeomType.HFIELD, GeomType.BOX): CollisionType.CONVEX,
  (GeomType.HFIELD, GeomType.MESH): CollisionType.CONVEX,
  (GeomType.SPHERE, GeomType.SPHERE): CollisionType.PRIMITIVE,
  (GeomType.SPHERE, GeomType.CAPSULE): CollisionType.PRIMITIVE,
  (GeomType.SPHERE, GeomType.ELLIPSOID): CollisionType.CONVEX,
  (GeomType.SPHERE, GeomType.CYLINDER): CollisionType.PRIMITIVE,
  (GeomType.SPHERE, GeomType.BOX): CollisionType.PRIMITIVE,
  (GeomType.SPHERE, GeomType.MESH): CollisionType.CONVEX,
  (GeomType.CAPSULE, GeomType.CAPSULE): CollisionType.PRIMITIVE,
  (GeomType.CAPSULE, GeomType.ELLIPSOID): CollisionType.CONVEX,
  (GeomType.CAPSULE, GeomType.CYLINDER): CollisionType.CONVEX,
  (GeomType.CAPSULE, GeomType.BOX): CollisionType.PRIMITIVE,
  (GeomType.CAPSULE, GeomType.MESH): CollisionType.CONVEX,
  (GeomType.ELLIPSOID, GeomType.ELLIPSOID): CollisionType.CONVEX,
  (GeomType.ELLIPSOID, GeomType.CYLINDER): CollisionType.CONVEX,
  (GeomType.ELLIPSOID, GeomType.BOX): CollisionType.CONVEX,
  (GeomType.ELLIPSOID, GeomType.MESH): CollisionType.CONVEX,
  (GeomType.CYLINDER, GeomType.CYLINDER): CollisionType.CONVEX,
  (GeomType.CYLINDER, GeomType.BOX): CollisionType.CONVEX,
  (GeomType.CYLINDER, GeomType.MESH): CollisionType.CONVEX,
  (GeomType.BOX, GeomType.BOX): CollisionType.CONVEX,  # overwritten by NATIVECCD disable flag
  (GeomType.BOX, GeomType.MESH): CollisionType.CONVEX,
  (GeomType.MESH, GeomType.MESH): CollisionType.CONVEX,
}


# TODO(team): Implement narrowphase flex collision support for:
#             - HFIELD
#             - SDF
MJ_FLEX_COLLISION_TABLE = {
  (GeomType.PLANE, GeomType.FLEX): CollisionType.PRIMITIVE,
  (GeomType.SPHERE, GeomType.FLEX): CollisionType.PRIMITIVE,
  (GeomType.CAPSULE, GeomType.FLEX): CollisionType.PRIMITIVE,
  (GeomType.BOX, GeomType.FLEX): CollisionType.PRIMITIVE,
  (GeomType.CYLINDER, GeomType.FLEX): CollisionType.CONVEX,
  (GeomType.MESH, GeomType.FLEX): CollisionType.CONVEX,
  (GeomType.ELLIPSOID, GeomType.FLEX): CollisionType.CONVEX,
}


@wp.func
def _plane_filter(
  # In:
  rbound_other: float,
  margin1: float,
  margin2: float,
  xpos_plane: wp.vec3,
  xpos_other: wp.vec3,
  xmat_plane: wp.mat33,
  dx_other: wp.vec3,
  swept: bool,
) -> bool:
  normal = xmat_plane[:, 2]
  dist = wp.dot(xpos_other - xpos_plane, normal)
  if swept:
    dist = wp.min(dist, dist + wp.dot(normal, dx_other))
  return dist <= rbound_other + margin1 + margin2


@wp.func
def _sphere_filter(
  # In:
  size1: float,
  size2: float,
  margin1: float,
  margin2: float,
  xpos1: wp.vec3,
  xpos2: wp.vec3,
  dx1: wp.vec3,
  dx2: wp.vec3,
  swept: bool,
) -> bool:
  bound = size1 + size2 + margin1 + margin2
  dif = xpos2 - xpos1
  if swept:
    v = dx2 - dx1
    vv = wp.dot(v, v)
    if vv > MJ_MINVAL:
      dif = dif + wp.clamp(-wp.dot(dif, v) / vv, 0.0, 1.0) * v
  return wp.dot(dif, dif) <= bound * bound


# TODO(team): improve performance by precomputing bounding box
@wp.func
def _aabb_filter(
  # In:
  center1: wp.vec3,
  center2: wp.vec3,
  size1: wp.vec3,
  size2: wp.vec3,
  margin1: float,
  margin2: float,
  xpos1: wp.vec3,
  xpos2: wp.vec3,
  xmat1: wp.mat33,
  xmat2: wp.mat33,
) -> bool:
  """Axis aligned boxes collision.

  references: see Ericson, Real-time Collision Detection section 4.2.
              filterBox: filter contact based on global AABBs.
  """
  center1 = xmat1 @ center1 + xpos1
  center2 = xmat2 @ center2 + xpos2

  margin = margin1 + margin2

  max_x1 = -MJ_MAXVAL
  max_y1 = -MJ_MAXVAL
  max_z1 = -MJ_MAXVAL
  min_x1 = MJ_MAXVAL
  min_y1 = MJ_MAXVAL
  min_z1 = MJ_MAXVAL

  max_x2 = -MJ_MAXVAL
  max_y2 = -MJ_MAXVAL
  max_z2 = -MJ_MAXVAL
  min_x2 = MJ_MAXVAL
  min_y2 = MJ_MAXVAL
  min_z2 = MJ_MAXVAL

  sign = wp.vec2(-1.0, 1.0)

  for i in range(2):
    for j in range(2):
      for k in range(2):
        corner1 = wp.vec3(sign[i] * size1[0], sign[j] * size1[1], sign[k] * size1[2])
        pos1 = xmat1 @ corner1

        corner2 = wp.vec3(sign[i] * size2[0], sign[j] * size2[1], sign[k] * size2[2])
        pos2 = xmat2 @ corner2

        if pos1[0] > max_x1:
          max_x1 = pos1[0]

        if pos1[1] > max_y1:
          max_y1 = pos1[1]

        if pos1[2] > max_z1:
          max_z1 = pos1[2]

        if pos1[0] < min_x1:
          min_x1 = pos1[0]

        if pos1[1] < min_y1:
          min_y1 = pos1[1]

        if pos1[2] < min_z1:
          min_z1 = pos1[2]

        if pos2[0] > max_x2:
          max_x2 = pos2[0]

        if pos2[1] > max_y2:
          max_y2 = pos2[1]

        if pos2[2] > max_z2:
          max_z2 = pos2[2]

        if pos2[0] < min_x2:
          min_x2 = pos2[0]

        if pos2[1] < min_y2:
          min_y2 = pos2[1]

        if pos2[2] < min_z2:
          min_z2 = pos2[2]

  if center1[0] + max_x1 + margin < center2[0] + min_x2:
    return False
  if center1[1] + max_y1 + margin < center2[1] + min_y2:
    return False
  if center1[2] + max_z1 + margin < center2[2] + min_z2:
    return False
  if center2[0] + max_x2 + margin < center1[0] + min_x1:
    return False
  if center2[1] + max_y2 + margin < center1[1] + min_y1:
    return False
  if center2[2] + max_z2 + margin < center1[2] + min_z1:
    return False

  return True


# TODO(team): improve performance by precomputing bounding box
@wp.func
def _obb_filter(
  # In:
  center1: wp.vec3,
  center2: wp.vec3,
  size1: wp.vec3,
  size2: wp.vec3,
  margin1: float,
  margin2: float,
  xpos1: wp.vec3,
  xpos2: wp.vec3,
  xmat1: wp.mat33,
  xmat2: wp.mat33,
) -> bool:
  """Oriented bounding boxes collision (see Gottschalk et al.), see mj_collideOBB."""
  margin = margin1 + margin2

  xcenter = mat23()
  normal = mat63()
  proj = wp.vec2()
  radius = wp.vec2()

  # compute centers in local coordinates
  xcenter[0] = xmat1 @ center1 + xpos1
  xcenter[1] = xmat2 @ center2 + xpos2

  # compute normals in global coordinates
  normal[0] = wp.vec3(xmat1[0, 0], xmat1[1, 0], xmat1[2, 0])
  normal[1] = wp.vec3(xmat1[0, 1], xmat1[1, 1], xmat1[2, 1])
  normal[2] = wp.vec3(xmat1[0, 2], xmat1[1, 2], xmat1[2, 2])
  normal[3] = wp.vec3(xmat2[0, 0], xmat2[1, 0], xmat2[2, 0])
  normal[4] = wp.vec3(xmat2[0, 1], xmat2[1, 1], xmat2[2, 1])
  normal[5] = wp.vec3(xmat2[0, 2], xmat2[1, 2], xmat2[2, 2])

  # check intersections
  for j in range(2):
    for k in range(3):
      for i in range(2):
        proj[i] = wp.dot(xcenter[i], normal[3 * j + k])
        if i == 0:
          size = size1
        else:
          size = size2

        # fmt: off
        radius[i] = (
            wp.abs(size[0] * wp.dot(normal[3 * i + 0], normal[3 * j + k]))
          + wp.abs(size[1] * wp.dot(normal[3 * i + 1], normal[3 * j + k]))
          + wp.abs(size[2] * wp.dot(normal[3 * i + 2], normal[3 * j + k]))
        )
        # fmt: on
      if radius[0] + radius[1] + margin < wp.abs(proj[1] - proj[0]):
        return False

  return True


def _broadphase_filter(
  opt_broadphase_filter: int,
  ngeom_aabb: int,
  ngeom_rbound: int,
  ngeom_margin: int,
  ngeom_gap: int,
  npair_margin: int,
  npair_gap: int,
  enable_speculative: bool = False,
):
  @wp.func
  def func(
    # Model:
    geom_aabb: wp.array3d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    # In:
    geom_dx_in: wp.array2d[wp.vec3],
    geom_sweep_in: wp.array2d[float],
    geom1: int,
    geom2: int,
    type1: int,
    type2: int,
    pairid: int,
    worldid: int,
  ) -> bool:
    # 1: plane
    # 2: sphere
    # 4: aabb
    # 8: obb

    rbound_id = worldid % ngeom_rbound if wp.static(ngeom_rbound > 1) else 0
    rbound1, rbound2 = geom_rbound[rbound_id, geom1], geom_rbound[rbound_id, geom2]  # kernel_analyzer: ignore
    effective_margin1 = float(0.0)
    effective_margin2 = float(0.0)
    if pairid >= 0:
      # explicit contact pairs use the pair margin and gap (the filters use the sum of the margins)
      pair_margin_id = worldid % npair_margin if wp.static(npair_margin > 1) else 0
      pair_gap_id = worldid % npair_gap if wp.static(npair_gap > 1) else 0
      effective_margin1 = pair_margin[pair_margin_id, pairid] + pair_gap[pair_gap_id, pairid]  # kernel_analyzer: ignore
    else:
      margin_id = worldid % ngeom_margin if wp.static(ngeom_margin > 1) else 0
      margin1, margin2 = geom_margin[margin_id, geom1], geom_margin[margin_id, geom2]  # kernel_analyzer: ignore
      gap_id = worldid % ngeom_gap if wp.static(ngeom_gap > 1) else 0
      gap1, gap2 = geom_gap[gap_id, geom1], geom_gap[gap_id, geom2]  # kernel_analyzer: ignore
      effective_margin1 = margin1 + gap1
      effective_margin2 = margin2 + gap2
    xpos1, xpos2 = geom_xpos_in[worldid, geom1], geom_xpos_in[worldid, geom2]

    if wp.static(enable_speculative):
      is_fast = False
      aabb_loaded = False
      fast1 = False
      fast2 = False
      dx1 = wp.vec3(0.0)
      dx2 = wp.vec3(0.0)
      size1 = wp.vec3(0.0)
      size2 = wp.vec3(0.0)
      s1_raw = geom_sweep_in[worldid, geom1]
      s2_raw = geom_sweep_in[worldid, geom2]
      if s1_raw > 0.0 or s2_raw > 0.0:
        aabb_id_s = worldid % ngeom_aabb if wp.static(ngeom_aabb > 1) else 0
        size1 = geom_aabb[aabb_id_s, geom1, 1]  # kernel_analyzer: ignore
        size2 = geom_aabb[aabb_id_s, geom2, 1]  # kernel_analyzer: ignore
        aabb_loaded = True
        min_size = pair_min_size(type1, type2, size1, size2)
        if s1_raw > 0.0 and s1_raw >= min_size:
          fast1 = True
          dx1 = geom_dx_in[worldid, geom1]
        if s2_raw > 0.0 and s2_raw >= min_size:
          fast2 = True
          dx2 = geom_dx_in[worldid, geom2]
        is_fast = fast1 or fast2

    # orientations and AABBs are loaded and expanded only where a filter needs them
    if rbound1 == 0.0:
      # geom1 is a plane
      if wp.static(opt_broadphase_filter & BroadphaseFilter.PLANE):
        xmat1 = quat_to_mat(geom_xquat_in[worldid, geom1])
        if wp.static(enable_speculative):
          return _plane_filter(rbound2, effective_margin1, effective_margin2, xpos1, xpos2, xmat1, dx2, fast2)
        return _plane_filter(rbound2, effective_margin1, effective_margin2, xpos1, xpos2, xmat1, wp.vec3(0.0), False)
    elif rbound2 == 0.0:
      # geom2 is a plane
      if wp.static(opt_broadphase_filter & BroadphaseFilter.PLANE):
        xmat2 = quat_to_mat(geom_xquat_in[worldid, geom2])
        if wp.static(enable_speculative):
          return _plane_filter(rbound1, effective_margin1, effective_margin2, xpos2, xpos1, xmat2, dx1, fast1)
        return _plane_filter(rbound1, effective_margin1, effective_margin2, xpos2, xpos1, xmat2, wp.vec3(0.0), False)
    else:
      if wp.static(enable_speculative):
        if is_fast:
          if wp.static(opt_broadphase_filter & BroadphaseFilter.SPHERE):
            return _sphere_filter(rbound1, rbound2, effective_margin1, effective_margin2, xpos1, xpos2, dx1, dx2, True)
          return True
      if wp.static(opt_broadphase_filter & BroadphaseFilter.SPHERE):
        if not _sphere_filter(
          rbound1, rbound2, effective_margin1, effective_margin2, xpos1, xpos2, wp.vec3(0.0), wp.vec3(0.0), False
        ):
          return False
      if wp.static(opt_broadphase_filter & (BroadphaseFilter.AABB | BroadphaseFilter.OBB)):
        aabb_id = worldid % ngeom_aabb if wp.static(ngeom_aabb > 1) else 0
        center1, center2 = geom_aabb[aabb_id, geom1, 0], geom_aabb[aabb_id, geom2, 0]  # kernel_analyzer: ignore
        if wp.static(enable_speculative):
          if not aabb_loaded:
            size1 = geom_aabb[aabb_id, geom1, 1]  # kernel_analyzer: ignore
            size2 = geom_aabb[aabb_id, geom2, 1]  # kernel_analyzer: ignore
        else:
          size1, size2 = geom_aabb[aabb_id, geom1, 1], geom_aabb[aabb_id, geom2, 1]  # kernel_analyzer: ignore
        xmat1, xmat2 = quat_to_mat(geom_xquat_in[worldid, geom1]), quat_to_mat(geom_xquat_in[worldid, geom2])
        if wp.static(opt_broadphase_filter & BroadphaseFilter.AABB):
          if not _aabb_filter(center1, center2, size1, size2, effective_margin1, effective_margin2, xpos1, xpos2, xmat1, xmat2):
            return False
        if wp.static(opt_broadphase_filter & BroadphaseFilter.OBB):
          if not _obb_filter(center1, center2, size1, size2, effective_margin1, effective_margin2, xpos1, xpos2, xmat1, xmat2):
            return False

    return True

  return func


@wp.func
def _mesh_missing(
  # Model:
  geom_dataid: wp.array2d[int],
  # In:
  geom: int,
  geomtype: int,
  dataid_id: int,
) -> bool:
  # with per-world meshes (batched geom_dataid), a mesh geom with dataid -1 is absent from a world
  return (geomtype == GeomType.MESH) and (geom_dataid[dataid_id, geom] < 0)  # kernel_analyzer: ignore


@wp.func
def _add_geom_pair(
  # Data in:
  naconmax_in: int,
  # In:
  geom1: int,
  geom2: int,
  type1: int,
  type2: int,
  worldid: int,
  pairid: wp.vec2i,
  # Data out:
  ncollision_out: wp.array[int],
  # Out:
  collision_pair_out: wp.array[wp.vec2i],
  collision_pairid_out: wp.array[wp.vec2i],
  collision_worldid_out: wp.array[int],
):
  cid = wp.atomic_add(ncollision_out, 0, 1)  # kernel_analyzer: ignore[atomic]

  if cid >= naconmax_in:
    return

  if type1 > type2:
    pair = wp.vec2i(geom2, geom1)
  else:
    pair = wp.vec2i(geom1, geom2)

  collision_pair_out[cid] = pair
  collision_pairid_out[cid] = pairid
  collision_worldid_out[cid] = worldid


@wp.func
def _geom_surface_velocity(
  # In:
  geom_xpos_val: wp.vec3,
  geom_xmat_val: wp.mat33,
  surfacevel_val: vec6,
  point_val: wp.vec3,
) -> tuple[wp.vec3, wp.vec3]:
  lin_local = wp.vec3(surfacevel_val[0], surfacevel_val[1], surfacevel_val[2])
  ang_local = wp.vec3(surfacevel_val[3], surfacevel_val[4], surfacevel_val[5])

  linear = geom_xmat_val * lin_local
  angular = geom_xmat_val * ang_local

  arm = point_val - geom_xpos_val
  linear = linear + wp.cross(angular, arm)

  return linear, angular


@cache_kernel
def _sap_pair_margin(npair_margin: int, npair_gap: int):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def sap_pair_margin(
    # Model:
    pair_geom1: wp.array[int],
    pair_geom2: wp.array[int],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    # Out:
    geom_pair_margin_out: wp.array2d[float],
  ):
    batchid, pairid = wp.tid()
    pair_margin_id = batchid % npair_margin if wp.static(npair_margin > 1) else 0
    pair_gap_id = batchid % npair_gap if wp.static(npair_gap > 1) else 0
    margin = pair_margin[pair_margin_id, pairid] + pair_gap[pair_gap_id, pairid]  # kernel_analyzer: ignore
    wp.atomic_max(geom_pair_margin_out, batchid, pair_geom1[pairid], margin)  # kernel_analyzer: ignore[atomic]
    wp.atomic_max(geom_pair_margin_out, batchid, pair_geom2[pairid], margin)  # kernel_analyzer: ignore[atomic]

  return sap_pair_margin


@cache_kernel
def _sap_project(
  opt_broadphase: int,
  ngeom_dataid: int,
  ngeom_pair_margin: int,
  check_woke: bool = False,
  enable_speculative: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def sap_project(
    # Model:
    ngeom: int,
    geom_type: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    nworld_in: int,
    # In:
    direction_in: wp.vec3,
    geom_pair_margin_in: wp.array2d[float],
    woke_in: wp.array[int],
    geom_dx_in: wp.array2d[wp.vec3],
    geom_sweep_in: wp.array2d[float],
    # Out:
    projection_lower_out: wp.array2d[float],
    projection_upper_out: wp.array2d[float],
    sort_index_out: wp.array2d[int],
    segmented_index_out: wp.array[int],
  ):
    worldid, geomid = wp.tid()

    sort_index_out[worldid, geomid] = geomid
    if wp.static(opt_broadphase == BroadphaseType.SAP_SEGMENTED):
      if geomid == 0:
        segmented_index_out[worldid] = worldid * ngeom
        if worldid == nworld_in - 1:
          segmented_index_out[nworld_in] = nworld_in * ngeom

    if wp.static(check_woke):
      if woke_in[0] == 0:
        projection_lower_out[worldid, geomid] = MJ_MAXVAL
        projection_upper_out[worldid, geomid] = -MJ_MAXVAL
        return

    if wp.static(ngeom_dataid > 1):
      # an inverted interval at the end of the axis: no bounded geom sweeps over a missing mesh
      if _mesh_missing(geom_dataid, geomid, geom_type[geomid], worldid % ngeom_dataid):
        projection_lower_out[worldid, geomid] = MJ_MAXVAL
        projection_upper_out[worldid, geomid] = -MJ_MAXVAL
        return

    xpos = geom_xpos_in[worldid, geomid]
    rbound = geom_rbound[worldid % geom_rbound.shape[0], geomid]

    is_plane = rbound == 0.0
    if is_plane:
      # geom is a plane
      rbound = MJ_MAXVAL

    margin = geom_margin[worldid % geom_margin.shape[0], geomid] + geom_gap[worldid % geom_gap.shape[0], geomid]
    # explicit contact pairs use the pair margin and gap, which can exceed the geom margins
    pair_margin_id = worldid % ngeom_pair_margin if wp.static(ngeom_pair_margin > 1) else 0
    radius = rbound + wp.max(margin, geom_pair_margin_in[pair_margin_id, geomid])
    center = wp.dot(direction_in, xpos)

    if not wp.isnan(center):
      lower = center - radius
      upper = center + radius
      if wp.static(enable_speculative):
        if not is_plane and geom_sweep_in[worldid, geomid] > 0.0:
          dproj = wp.dot(direction_in, geom_dx_in[worldid, geomid])
          lower += wp.min(0.0, dproj)
          upper += wp.max(0.0, dproj)
      projection_lower_out[worldid, geomid] = lower
      projection_upper_out[worldid, geomid] = upper
    else:
      projection_lower_out[worldid, geomid] = MJ_MAXVAL
      projection_upper_out[worldid, geomid] = MJ_MAXVAL

  return sap_project


def _skip_sleep_pair_body(incremental: bool):
  @wp.func
  def func(
    # Data in:
    body_awake_in: wp.array2d[int],
    # In:
    body_awake_prev_in: wp.array2d[int],
    worldid: int,
    b1: int,
    b2: int,
  ) -> bool:
    s1 = body_awake_in[worldid, b1]
    s2 = body_awake_in[worldid, b2]
    if s1 != SleepState.AWAKE and s2 != SleepState.AWAKE:
      return True
    if wp.static(incremental):
      # Only re-emit pairs that pass 1 skipped (both bodies non-awake in pass 1).
      p1 = body_awake_prev_in[worldid, b1]
      p2 = body_awake_prev_in[worldid, b2]
      if p1 == SleepState.AWAKE or p2 == SleepState.AWAKE:
        return True
    return False

  return func


def _skip_sleep_pair(incremental: bool):
  @wp.func
  def func(
    # Model:
    geom_bodyid: wp.array[int],
    # Data in:
    body_awake_in: wp.array2d[int],
    # In:
    body_awake_prev_in: wp.array2d[int],
    worldid: int,
    geom1: int,
    geom2: int,
  ) -> bool:
    return wp.static(_skip_sleep_pair_body(incremental))(
      body_awake_in, body_awake_prev_in, worldid, geom_bodyid[geom1], geom_bodyid[geom2]
    )

  return func


@cache_kernel
def _sap_broadphase(
  opt_broadphase_filter: int,
  ngeom_aabb: int,
  ngeom_rbound: int,
  ngeom_margin: int,
  ngeom_gap: int,
  npair_margin: int,
  npair_gap: int,
  ngeom_dataid: int,
  enable_sleep: bool = False,
  incremental: bool = False,
  check_woke: bool = False,
  enable_speculative: bool = False,
  check_sensor_collision: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    ngeom: int,
    geom_type: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_aabb: wp.array3d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    nxn_pairid: wp.array[wp.vec2i],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    body_awake_in: wp.array2d[int],
    nworld_in: int,
    naconmax_in: int,
    # In:
    sort_index_in: wp.array2d[int],
    cumulative_sum_in: wp.array[int],
    nsweep_in: int,
    body_awake_prev_in: wp.array2d[int],
    woke_in: wp.array[int],
    geom_dx_in: wp.array2d[wp.vec3],
    geom_sweep_in: wp.array2d[float],
    sensor_collision_due_in: wp.array[bool],
    # Data out:
    ncollision_out: wp.array[int],
    # Out:
    collision_pair_out: wp.array[wp.vec2i],
    collision_pairid_out: wp.array[wp.vec2i],
    collision_worldid_out: wp.array[int],
  ):
    worldgeomid = wp.tid()
    if wp.static(check_woke):
      if woke_in[0] == 0:
        return

    nworldgeom = nworld_in * ngeom
    nworkpackages = cumulative_sum_in[nworldgeom - 1]

    while worldgeomid < nworkpackages:
      # binary search to find current and next geom pair indices
      i = sap_binary_search(cumulative_sum_in, worldgeomid, 0, nworldgeom)
      j = i + worldgeomid + 1

      if i > 0:
        j -= cumulative_sum_in[i - 1]

      worldid = i // ngeom
      i = i % ngeom
      j = j % ngeom

      # get geom indices and swap if necessary
      geom1 = sort_index_in[worldid, i]
      geom2 = sort_index_in[worldid, j]

      worldgeomid += nsweep_in
      if wp.static(enable_sleep and incremental):
        if wp.static(_skip_sleep_pair(incremental))(
          geom_bodyid,
          body_awake_in,
          body_awake_prev_in,
          worldid,
          geom1,
          geom2,
        ):
          continue

      # Find the contact and sensor pair indices only for bodies eligible to collide.
      if geom2 < geom1:
        idx = upper_tri_index(ngeom, geom2, geom1)
      else:
        idx = upper_tri_index(ngeom, geom1, geom2)
      pairid = nxn_pairid[idx]
      if wp.static(check_sensor_collision):
        if pairid[1] >= 0 and not sensor_collision_due_in[worldid]:
          pairid = wp.vec2i(pairid[0], -1)
      if pairid[0] < -1 and pairid[1] < 0:
        continue

      type1 = geom_type[geom1]
      type2 = geom_type[geom2]

      if wp.static(ngeom_dataid > 1):
        dataid_id = worldid % ngeom_dataid
        if _mesh_missing(geom_dataid, geom1, type1, dataid_id) or _mesh_missing(geom_dataid, geom2, type2, dataid_id):
          continue

      if wp.static(enable_sleep and not incremental):
        if wp.static(_skip_sleep_pair(incremental))(
          geom_bodyid,
          body_awake_in,
          body_awake_prev_in,
          worldid,
          geom1,
          geom2,
        ):
          continue

      if (
        wp.static(
          _broadphase_filter(
            opt_broadphase_filter,
            ngeom_aabb,
            ngeom_rbound,
            ngeom_margin,
            ngeom_gap,
            npair_margin,
            npair_gap,
            enable_speculative,
          )
        )(
          geom_aabb,
          geom_rbound,
          geom_margin,
          geom_gap,
          pair_margin,
          pair_gap,
          geom_xpos_in,
          geom_xquat_in,
          geom_dx_in,
          geom_sweep_in,
          geom1,
          geom2,
          type1,
          type2,
          pairid[0],
          worldid,
        )
        or pairid[1] >= 0
      ):
        _add_geom_pair(
          naconmax_in,
          geom1,
          geom2,
          type1,
          type2,
          worldid,
          pairid,
          ncollision_out,
          collision_pair_out,
          collision_pairid_out,
          collision_worldid_out,
        )

  return kernel


@cache_kernel
def _segmented_sort(tile_size: int):
  @wp.kernel(module="unique", grid_stride=False)
  def segmented_sort(
    # In:
    projection_lower_in: wp.array2d[float],
    sort_index_in: wp.array2d[int],
    # Out:
    projection_lower_out: wp.array2d[float],
    sort_index_out: wp.array2d[int],
  ):
    worldid = wp.tid()

    # Load input into shared memory
    keys = wp.tile_load(projection_lower_in[worldid], shape=tile_size, storage="shared")
    values = wp.tile_load(sort_index_in[worldid], shape=tile_size, storage="shared")

    # Perform in-place sorting
    wp.tile_sort(keys, values)

    # Store sorted shared memory into output arrays
    wp.tile_store(projection_lower_out[worldid], keys)
    wp.tile_store(sort_index_out[worldid], values)

  return segmented_sort


def _ensure_speculative_motion(m: Model, d: Data, ctx: CollisionContext, incremental: bool) -> tuple[bool, wp.array, wp.array]:
  """Ensure speculative context and step motion exist, returning (enabled, geom_dx, geom_sweep)."""
  if not speculative_enabled(m):
    return False, d.geom_xpos, m.geom_rbound
  initialized = ctx.geom_dx is None
  if initialized:
    prepare_speculative_context(m, d, ctx)
  if not incremental or initialized:
    geom_step_motion(m, d, ctx)
  return True, ctx.geom_dx, ctx.geom_sweep


@event_scope
def sap_broadphase(
  m: Model,
  d: Data,
  ctx: CollisionContext,
  awake_prev: Optional[wp.array] = None,
  woke: Optional[wp.array] = None,
  sap_reuse: bool = False,
):
  """Runs broadphase collision detection using a sweep-and-prune (SAP) algorithm.

  This method is more efficient than the N-squared approach for large numbers of
  objects. It works by projecting the bounding spheres of all geoms onto a
  single axis and sorting them. It then sweeps along the axis, only checking
  for overlaps between geoms whose projections are close to each other.

  For each potentially colliding pair identified by the sweep, a more precise
  bounding sphere check is performed. If this check passes, the pair is added
  to the collision arrays in `d` for the narrowphase stage.

  Two sorting strategies are supported, controlled by `m.opt.broadphase`

  - `SAP_TILE`: Uses a tile-based sort.
  - `SAP_SEGMENTED`: Uses a segmented sort.

  Set `sap_reuse=True` only when projection inputs remain unchanged between the full and
  incremental passes. A full pass without reuse clears any saved sweep.
  """
  nworldgeom = d.nworld * m.ngeom
  incremental = awake_prev is not None
  awake_prev_in = awake_prev if awake_prev is not None else d.body_awake
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  check_woke = incremental and (woke is not None)
  woke_in = woke if woke is not None else d.nacon
  enable_speculative, geom_dx_in, geom_sweep_in = _ensure_speculative_motion(m, d, ctx, incremental)

  if incremental and sap_reuse and ctx.sap_sort_index is not None:
    sort_index_2d = ctx.sap_sort_index
    cumulative_sum_1d = ctx.sap_cumulative_sum
  else:
    # Random fixed direction.
    direction = wp.normalize(wp.vec3(0.5935, 0.7790, 0.1235))

    nrows = 2 * d.nworld if m.opt.broadphase == BroadphaseType.SAP_SEGMENTED else d.nworld
    projection_lower = wp.empty((nrows, m.ngeom), dtype=float)
    projection_upper = wp.empty((d.nworld, m.ngeom), dtype=float)
    sort_index_2d = wp.empty((nrows, m.ngeom), dtype=int)
    range_ = wp.empty((d.nworld, m.ngeom), dtype=int)
    cumulative_sum = wp.empty((d.nworld, m.ngeom), dtype=int)
    segmented_index = wp.empty(d.nworld + 1 if m.opt.broadphase == BroadphaseType.SAP_SEGMENTED else 0, dtype=int)

    # Largest margin + gap of explicit pairs containing each geom.
    npair_margin, npair_gap = m.pair_margin.shape[0], m.pair_gap.shape[0]
    ngeom_pair_margin = d.nworld if max(npair_margin, npair_gap) > 1 else 1
    geom_pair_margin = wp.zeros((ngeom_pair_margin, m.ngeom), dtype=float)
    wp.launch(
      _sap_pair_margin(npair_margin, npair_gap),
      dim=(ngeom_pair_margin, m.npair),
      inputs=[m.pair_geom1, m.pair_geom2, m.pair_margin, m.pair_gap],
      outputs=[geom_pair_margin],
    )

    wp.launch(
      kernel=_sap_project(m.opt.broadphase, m.geom_dataid.shape[0], ngeom_pair_margin, check_woke, enable_speculative),
      dim=(d.nworld, m.ngeom),
      inputs=[
        m.ngeom,
        m.geom_type,
        m.geom_dataid,
        m.geom_rbound,
        m.geom_margin,
        m.geom_gap,
        d.geom_xpos,
        d.nworld,
        direction,
        geom_pair_margin,
        woke_in,
        geom_dx_in,
        geom_sweep_in,
      ],
      outputs=[
        projection_lower,
        projection_upper,
        sort_index_2d,
        segmented_index,
      ],
    )

    if m.opt.broadphase == BroadphaseType.SAP_TILE:
      wp.launch_tiled(
        kernel=_segmented_sort(m.ngeom),
        dim=d.nworld,
        inputs=[projection_lower, sort_index_2d],
        outputs=[projection_lower, sort_index_2d],
        block_dim=m.block_dim.segmented_sort,
      )
    else:
      wp.utils.segmented_sort_pairs(projection_lower, sort_index_2d, nworldgeom, segmented_index)

    wp.launch(
      kernel=sap_range,
      dim=(d.nworld, m.ngeom),
      inputs=[m.ngeom, projection_lower, projection_upper, sort_index_2d],
      outputs=[range_],
    )

    # Scan is used for load balancing among the threads.
    wp.utils.array_scan(range_.reshape(-1), cumulative_sum.reshape(-1), True)
    cumulative_sum_1d = cumulative_sum.reshape(-1)
    if not incremental:
      ctx.sap_sort_index = sort_index_2d if sap_reuse else None
      ctx.sap_cumulative_sum = cumulative_sum_1d if sap_reuse else None

  # estimate number of overlap checks
  # assumes each geom has 5 other geoms (batched over all worlds)
  nsweep = 5 * nworldgeom
  wp.launch(
    kernel=_sap_broadphase(
      m.opt.broadphase_filter,
      m.geom_aabb.shape[0],
      m.geom_rbound.shape[0],
      m.geom_margin.shape[0],
      m.geom_gap.shape[0],
      m.pair_margin.shape[0],
      m.pair_gap.shape[0],
      m.geom_dataid.shape[0],
      enable_sleep,
      incremental,
      check_woke,
      enable_speculative,
      ctx.sensor_collision_due.size > 0,
    ),
    dim=nsweep,
    inputs=[
      m.ngeom,
      m.geom_type,
      m.geom_bodyid,
      m.geom_dataid,
      m.geom_aabb,
      m.geom_rbound,
      m.geom_margin,
      m.geom_gap,
      m.pair_margin,
      m.pair_gap,
      m.nxn_pairid,
      d.geom_xpos,
      d.geom_xquat,
      d.body_awake,
      d.nworld,
      d.naconmax,
      sort_index_2d,
      cumulative_sum_1d,
      nsweep,
      awake_prev_in,
      woke_in,
      geom_dx_in,
      geom_sweep_in,
      ctx.sensor_collision_due,
    ],
    outputs=[
      d.ncollision,
      ctx.collision_pair,
      ctx.collision_pairid,
      ctx.collision_worldid,
    ],
  )


@cache_kernel
def _nxn_broadphase(
  opt_broadphase_filter: int,
  ngeom_aabb: int,
  ngeom_rbound: int,
  ngeom_margin: int,
  ngeom_gap: int,
  npair_margin: int,
  npair_gap: int,
  ngeom_dataid: int,
  enable_sleep: bool = False,
  incremental: bool = False,
  check_woke: bool = False,
  enable_speculative: bool = False,
  check_sensor_collision: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=True)
  def kernel(
    # Model:
    geom_type: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_aabb: wp.array3d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    nxn_geom_pair: wp.array[wp.vec2i],
    nxn_pairid: wp.array[wp.vec2i],
    nxn_geom_pair_body: wp.array[wp.vec2i],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    body_awake_in: wp.array2d[int],
    naconmax_in: int,
    # In:
    body_awake_prev_in: wp.array2d[int],
    woke_in: wp.array[int],
    geom_dx_in: wp.array2d[wp.vec3],
    geom_sweep_in: wp.array2d[float],
    sensor_collision_due_in: wp.array[bool],
    # Data out:
    ncollision_out: wp.array[int],
    # Out:
    collision_pair_out: wp.array[wp.vec2i],
    collision_pairid_out: wp.array[wp.vec2i],
    collision_worldid_out: wp.array[int],
  ):
    worldid, elementid = wp.tid()
    if wp.static(check_woke):
      if woke_in[0] == 0:
        return

    if wp.static(enable_sleep):
      bodies = nxn_geom_pair_body[elementid]
      if wp.static(_skip_sleep_pair_body(incremental))(
        body_awake_in,
        body_awake_prev_in,
        worldid,
        bodies[0],
        bodies[1],
      ):
        return

    pairid = nxn_pairid[elementid]
    if wp.static(check_sensor_collision):
      if pairid[1] >= 0 and not sensor_collision_due_in[worldid]:
        if pairid[0] < -1:
          return
        pairid = wp.vec2i(pairid[0], -1)

    geom = nxn_geom_pair[elementid]
    geom1 = geom[0]
    geom2 = geom[1]

    type1 = geom_type[geom1]
    type2 = geom_type[geom2]

    if wp.static(ngeom_dataid > 1):
      dataid_id = worldid % ngeom_dataid
      if _mesh_missing(geom_dataid, geom1, type1, dataid_id) or _mesh_missing(geom_dataid, geom2, type2, dataid_id):
        return
    if (
      wp.static(
        _broadphase_filter(
          opt_broadphase_filter,
          ngeom_aabb,
          ngeom_rbound,
          ngeom_margin,
          ngeom_gap,
          npair_margin,
          npair_gap,
          enable_speculative,
        )
      )(
        geom_aabb,
        geom_rbound,
        geom_margin,
        geom_gap,
        pair_margin,
        pair_gap,
        geom_xpos_in,
        geom_xquat_in,
        geom_dx_in,
        geom_sweep_in,
        geom1,
        geom2,
        type1,
        type2,
        pairid[0],
        worldid,
      )
      or pairid[1] >= 0
    ):
      _add_geom_pair(
        naconmax_in,
        geom1,
        geom2,
        type1,
        type2,
        worldid,
        pairid,
        ncollision_out,
        collision_pair_out,
        collision_pairid_out,
        collision_worldid_out,
      )

  return kernel


@cache_kernel
def _nxn_broadphase_awake(
  opt_broadphase_filter: int,
  ngeom_aabb: int,
  ngeom_rbound: int,
  ngeom_margin: int,
  ngeom_gap: int,
  npair_margin: int,
  npair_gap: int,
  ngeom_dataid: int,
  enable_speculative: bool = False,
  check_sensor_collision: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    geom_type: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_aabb: wp.array3d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    nxn_geom_pair: wp.array[wp.vec2i],
    nxn_pairid: wp.array[wp.vec2i],
    nxn_treepair_adr: wp.array[int],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    nxn_awake_tp_count_in: wp.array[int],
    nxn_awake_tp_id_in: wp.array2d[int],
    nxn_awake_tp_prefix_in: wp.array2d[int],
    naconmax_in: int,
    # In:
    geom_dx_in: wp.array2d[wp.vec3],
    geom_sweep_in: wp.array2d[float],
    nchunk_in: int,
    sensor_collision_due_in: wp.array[bool],
    # Data out:
    ncollision_out: wp.array[int],
    # Out:
    collision_pair_out: wp.array[wp.vec2i],
    collision_pairid_out: wp.array[wp.vec2i],
    collision_worldid_out: wp.array[int],
  ):
    worldid, chunkid, lane = wp.tid()
    n_tp = nxn_awake_tp_count_in[worldid]
    if n_tp <= 0:
      return
    total = nxn_awake_tp_prefix_in[worldid, n_tp]
    stride = nchunk_in * wp.block_dim()
    offset = chunkid * wp.block_dim() + lane
    for idx in range(offset, total, stride):
      # Binary search per-world awake tree-pair prefix sums to map flat idx -> elementid.
      lo = int(0)
      hi = n_tp - 1
      while lo < hi:
        mid = (lo + hi + 1) >> 1
        if nxn_awake_tp_prefix_in[worldid, mid] <= idx:
          lo = mid
        else:
          hi = mid - 1
      tp = nxn_awake_tp_id_in[worldid, lo]
      elementid = nxn_treepair_adr[tp] + (idx - nxn_awake_tp_prefix_in[worldid, lo])
      pairid = nxn_pairid[elementid]
      if wp.static(check_sensor_collision):
        if pairid[1] >= 0 and not sensor_collision_due_in[worldid]:
          if pairid[0] < -1:
            continue
          pairid = wp.vec2i(pairid[0], -1)
      geom = nxn_geom_pair[elementid]
      geom1 = geom[0]
      geom2 = geom[1]
      type1 = geom_type[geom1]
      type2 = geom_type[geom2]

      if wp.static(ngeom_dataid > 1):
        dataid_id = worldid % ngeom_dataid
        if _mesh_missing(geom_dataid, geom1, type1, dataid_id) or _mesh_missing(geom_dataid, geom2, type2, dataid_id):
          continue
      if (
        wp.static(
          _broadphase_filter(
            opt_broadphase_filter,
            ngeom_aabb,
            ngeom_rbound,
            ngeom_margin,
            ngeom_gap,
            npair_margin,
            npair_gap,
            enable_speculative,
          )
        )(
          geom_aabb,
          geom_rbound,
          geom_margin,
          geom_gap,
          pair_margin,
          pair_gap,
          geom_xpos_in,
          geom_xquat_in,
          geom_dx_in,
          geom_sweep_in,
          geom1,
          geom2,
          type1,
          type2,
          pairid[0],
          worldid,
        )
        or pairid[1] >= 0
      ):
        _add_geom_pair(
          naconmax_in,
          geom1,
          geom2,
          type1,
          type2,
          worldid,
          pairid,
          ncollision_out,
          collision_pair_out,
          collision_pairid_out,
          collision_worldid_out,
        )

  return kernel


@wp.kernel
def _contact_surfacevel(
  # Model:
  geom_surfacevel: wp.array2d[vec6],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  contact_pos_in: wp.array[wp.vec3],
  contact_frame_in: wp.array[wp.mat33],
  contact_geom_in: wp.array[wp.vec2i],
  contact_worldid_in: wp.array[int],
  naconmax_in: int,
  nacon_in: wp.array[int],
  # Data out:
  contact_surfacevel_out: wp.array[wp.vec3],
):
  conid = wp.tid()
  if conid >= wp.min(nacon_in[0], naconmax_in):
    return

  geom = contact_geom_in[conid]
  g0 = geom[0]
  g1 = geom[1]
  if g0 < 0 and g1 < 0:
    contact_surfacevel_out[conid] = wp.vec3(0.0)
    return

  worldid = contact_worldid_in[conid]
  if worldid < 0:
    contact_surfacevel_out[conid] = wp.vec3(0.0)
    return
  sv_id = worldid % geom_surfacevel.shape[0]
  sv0 = geom_surfacevel[sv_id, g0] if g0 >= 0 else vec6(0.0)
  sv1 = geom_surfacevel[sv_id, g1] if g1 >= 0 else vec6(0.0)

  has_sv0 = sv0[0] != 0.0 or sv0[1] != 0.0 or sv0[2] != 0.0 or sv0[3] != 0.0 or sv0[4] != 0.0 or sv0[5] != 0.0
  has_sv1 = sv1[0] != 0.0 or sv1[1] != 0.0 or sv1[2] != 0.0 or sv1[3] != 0.0 or sv1[4] != 0.0 or sv1[5] != 0.0

  if not (has_sv0 or has_sv1):
    contact_surfacevel_out[conid] = wp.vec3(0.0)
    return

  pos = contact_pos_in[conid]
  svel = wp.vec3(0.0)
  sang = wp.vec3(0.0)

  if has_sv0:
    vw0, ww0 = _geom_surface_velocity(
      geom_xpos_in[worldid, g0],
      quat_to_mat(geom_xquat_in[worldid, g0]),
      sv0,
      pos,
    )
    svel -= vw0
    sang -= ww0

  if has_sv1:
    vw1, ww1 = _geom_surface_velocity(
      geom_xpos_in[worldid, g1],
      quat_to_mat(geom_xquat_in[worldid, g1]),
      sv1,
      pos,
    )
    svel += vw1
    sang += ww1

  frame = contact_frame_in[conid]
  contact_surfacevel_out[conid] = wp.vec3(
    wp.dot(frame[1], svel),
    wp.dot(frame[2], svel),
    wp.dot(frame[0], sang),
  )


@event_scope
def nxn_broadphase(
  m: Model,
  d: Data,
  ctx: CollisionContext,
  awake_prev: Optional[wp.array] = None,
  woke: Optional[wp.array] = None,
  update_awake_treepairs: bool = True,
):
  """Runs broadphase collision detection using a brute-force N-squared approach.

  This function iterates through a pre-filtered list of all possible geometry pairs and
  performs a quick bounding sphere check to identify potential collisions.

  For each pair that passes the sphere check, it populates the collision arrays in `d`
  (`d.collision_pair`, `d.collision_pairid`, etc.), which are then consumed by the
  narrowphase.

  The initial list of pairs is filtered at model creation time to exclude pairs based on
  `contype`/`conaffinity`, parent-child relationships, and explicit `<exclude>` tags.

  Passing ``awake_prev`` runs the incremental sleeping pass: only pairs involving a newly-awakened
  body are emitted.
  """
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  incremental = awake_prev is not None
  awake_prev_in = awake_prev if awake_prev is not None else d.body_awake
  check_woke = incremental and (woke is not None)
  woke_in = woke if woke is not None else d.nacon
  enable_speculative, geom_dx_in, geom_sweep_in = _ensure_speculative_motion(m, d, ctx, incremental)

  ntreepair = m.nxn_treepair_body.shape[0]
  npair = m.nxn_geom_pair_filtered.shape[0]
  if enable_sleep and not incremental and ntreepair > 0 and ntreepair <= d.nxn_awake_tp_id.shape[1] and npair > 0:
    sleep.update_awake_treepairs(m, d, if_uninitialized=not update_awake_treepairs)
    nchunk = max(1, min(-(-1024 // d.nworld), -(-npair // m.block_dim.nxn_broadphase)))
    wp.launch_tiled(
      _nxn_broadphase_awake(
        m.opt.broadphase_filter,
        m.geom_aabb.shape[0],
        m.geom_rbound.shape[0],
        m.geom_margin.shape[0],
        m.geom_gap.shape[0],
        m.pair_margin.shape[0],
        m.pair_gap.shape[0],
        m.geom_dataid.shape[0],
        enable_speculative,
        ctx.sensor_collision_due.size > 0,
      ),
      dim=(d.nworld, nchunk),
      block_dim=m.block_dim.nxn_broadphase,
      inputs=[
        m.geom_type,
        m.geom_dataid,
        m.geom_aabb,
        m.geom_rbound,
        m.geom_margin,
        m.geom_gap,
        m.pair_margin,
        m.pair_gap,
        m.nxn_geom_pair_filtered,
        m.nxn_pairid_filtered,
        m.nxn_treepair_adr,
        d.geom_xpos,
        d.geom_xquat,
        d.nxn_awake_tp_count,
        d.nxn_awake_tp_id,
        d.nxn_awake_tp_prefix,
        d.naconmax,
        geom_dx_in,
        geom_sweep_in,
        nchunk,
        ctx.sensor_collision_due,
      ],
      outputs=[
        d.ncollision,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
      ],
    )
    return

  kernel = _nxn_broadphase(
    m.opt.broadphase_filter,
    m.geom_aabb.shape[0],
    m.geom_rbound.shape[0],
    m.geom_margin.shape[0],
    m.geom_gap.shape[0],
    m.pair_margin.shape[0],
    m.pair_gap.shape[0],
    m.geom_dataid.shape[0],
    enable_sleep,
    incremental,
    check_woke,
    enable_speculative,
    ctx.sensor_collision_due.size > 0,
  )
  block_size, min_grid_size = wp.get_suggested_block_size(kernel, d.geom_xpos.device)
  wp.launch(
    kernel,
    dim=(d.nworld, m.nxn_geom_pair_filtered.shape[0]),
    block_dim=m.block_dim.nxn_broadphase,
    max_blocks=8 * block_size * min_grid_size // m.block_dim.nxn_broadphase,
    inputs=[
      m.geom_type,
      m.geom_dataid,
      m.geom_aabb,
      m.geom_rbound,
      m.geom_margin,
      m.geom_gap,
      m.pair_margin,
      m.pair_gap,
      m.nxn_geom_pair_filtered,
      m.nxn_pairid_filtered,
      m.nxn_geom_pair_body,
      d.geom_xpos,
      d.geom_xquat,
      d.body_awake,
      d.naconmax,
      awake_prev_in,
      woke_in,
      geom_dx_in,
      geom_sweep_in,
      ctx.sensor_collision_due,
    ],
    outputs=[
      d.ncollision,
      ctx.collision_pair,
      ctx.collision_pairid,
      ctx.collision_worldid,
    ],
  )


def _collision_table_pairs(m: Model) -> tuple[list[tuple[GeomType, GeomType]], list[tuple[GeomType, GeomType]]]:
  collision_table = MJ_COLLISION_TABLE
  if m.opt.disableflags & DisableBit.NATIVECCD:
    collision_table = collision_table.copy()
    collision_table[(GeomType.BOX, GeomType.BOX)] = CollisionType.PRIMITIVE

  convex_pairs = [key for key, value in collision_table.items() if value == CollisionType.CONVEX]
  primitive_pairs = [key for key, value in collision_table.items() if value == CollisionType.PRIMITIVE]
  return convex_pairs, primitive_pairs


@wp.kernel
def _copy_body_awake_if_woke(
  # Data in:
  body_awake_in: wp.array2d[int],
  # In:
  woke_in: wp.array[int],
  # Out:
  awake_prev_out: wp.array2d[int],
):
  worldid, bodyid = wp.tid()
  if woke_in[0] == 0:
    return
  awake_prev_out[worldid, bodyid] = body_awake_in[worldid, bodyid]


def copy_body_awake_if_woke(m: Model, d: Data, woke: wp.array, awake_prev: wp.array):
  """Snapshots d.body_awake into awake_prev when woke[0] != 0."""
  wp.launch(
    _copy_body_awake_if_woke,
    dim=(d.nworld, m.nbody),
    inputs=[d.body_awake, woke],
    outputs=[awake_prev],
  )


@wp.kernel
def _accum_ncollision(
  # In:
  ncollision_inc_in: wp.array[int],
  # Data out:
  ncollision_out: wp.array[int],
):
  ncollision_out[0] += ncollision_inc_in[0]


@wp.kernel
def _collision_sensor_due_kernel(
  # Model:
  sensor_type: wp.array[int],
  sensor_history: wp.array2d[wp.vec2i],
  sensor_historyadr: wp.array2d[int],
  sensor_interval: wp.array2d[wp.vec2],
  # Data in:
  time_in: wp.array[float],
  history_in: wp.array2d[float],
  # Out:
  sensor_collision_due_out: wp.array[bool],
):
  """Mark worlds where any collision sensor is due at the current time."""
  worldid, sid = wp.tid()
  st = sensor_type[sid]
  if st != SensorType.GEOMDIST and st != SensorType.GEOMNORMAL and st != SensorType.GEOMFROMTO:
    return
  nsample = sensor_history[worldid % sensor_history.shape[0], sid][0]
  if nsample <= 0:
    sensor_collision_due_out[worldid] = True
    return
  period = sensor_interval[worldid % sensor_interval.shape[0], sid][0]
  if period <= 0.0:
    sensor_collision_due_out[worldid] = True
    return
  buf_offset = sensor_historyadr[worldid % sensor_historyadr.shape[0], sid]
  if history.interval_due(history_in[worldid, buf_offset], period, time_in[worldid]):
    sensor_collision_due_out[worldid] = True


def prepare_collision_context(m: Model, d: Data) -> CollisionContext:
  """Creates a CollisionContext with broadphase and narrowphase scratch buffers pre-allocated."""
  ctx = create_collision_context(d.naconmax)
  if m.opt.enableflags & EnableBit.SLEEP:
    ctx.woke = wp.empty(1, dtype=int)
    ctx.awake_prev = wp.empty_like(d.body_awake)
  if m.nsensorcollision > 0 and m.has_sensor_collision_interval:
    ctx.sensor_collision_due = wp.empty(d.nworld, dtype=bool)
  if d.naconmax > 0 and not (m.opt.disableflags & (DisableBit.CONSTRAINT | DisableBit.CONTACT)):
    convex_pairs, _ = _collision_table_pairs(m)
    if speculative_enabled(m):
      prepare_speculative_context(m, d, ctx, convex_pairs)
    prepare_convex_context(m, d, ctx, convex_pairs)
    if m.has_sdf_geom:
      prepare_sdf_context(m, d, ctx)
    if m.nflex > 0 and (m.opt.enableflags & EnableBit.SLEEP):
      prepare_flex_context(m, d, ctx)
  return ctx


def _narrowphase(m: Model, d: Data, ctx: CollisionContext, incremental: bool = False):
  convex_pairs, primitive_pairs = _collision_table_pairs(m)
  use_speculative = speculative_enabled(m)

  if use_speculative and incremental:
    speculative_begin_pass(d, ctx)

  # TODO(team): we should reject far-away contacts in the narrowphase instead of constraint
  #             partitioning because we can move some pressure of the atomics
  convex_narrowphase(m, d, ctx, convex_pairs)
  primitive_narrowphase(m, d, ctx, primitive_pairs)

  if m.has_sdf_geom:
    sdf_narrowphase(m, d, ctx)

  if use_speculative:
    speculative_narrowphase(m, d, ctx, incremental=incremental)


@event_scope
def collision(
  m: Model,
  d: Data,
  ctx: Optional[CollisionContext] = None,
  awake_prev: Optional[wp.array] = None,
  woke: Optional[wp.array] = None,
  sort_contacts: bool = True,
  update_awake_treepairs: bool = True,
  sap_reuse: bool = False,
):
  """Runs the full collision detection pipeline.

  This function orchestrates the broadphase and narrowphase collision detection stages. It
  first identifies potential collision pairs using a broadphase algorithm (either N-squared
  or Sweep-and-Prune, based on `m.opt.broadphase`). Then, for each potential pair, it
  performs narrowphase collision detection to compute detailed contact information like
  distance, position, and frame.

  The results are used to populate the `d.contact` array, and the total number of contacts
  is stored in `d.nacon`.  If `d.nacon` is larger than `d.naconmax` then an overflow has
  occurred and the remaining contacts will be skipped.  If this happens, raise the `nconmax`
  parameter in `io.make_data` or `io.put_data`.

  This function will do nothing except zero out arrays if collision detection is disabled
  via `m.opt.disableflags` or if `d.nacon` is 0.

  Passing `awake_prev` (the awake state snapshotted before the post-collision wake) runs the
  incremental sleeping pass: contacts are appended to the existing buffer and only pairs
  involving a newly-awakened body are emitted.

  Set `sort_contacts=False` to defer deterministic contact sorting to the caller, e.g. to sort
  once after both sleeping passes, outside the graph conditional body where the sorting
  workspace cannot be allocated.

  Set `sap_reuse=True` only when SAP projection inputs remain unchanged between the full and
  incremental passes; otherwise the incremental pass must reproject.
  """
  if ctx is not None and awake_prev is None:
    ctx.sap_sort_index = None
    ctx.sap_cumulative_sum = None

  if d.naconmax == 0 or m.opt.disableflags & (DisableBit.CONSTRAINT | DisableBit.CONTACT):
    d.nacon.zero_()
    return

  ctx_created = ctx is None
  if ctx_created:
    ctx = prepare_collision_context(m, d)

  incremental = awake_prev is not None

  if incremental:
    # Append newly-awakened contacts to d.contact while counting incremental broadphase pairs
    # separately so pass-1 broadphase overflow is preserved.
    ctx.ncollision_inc.zero_()
    d_col = dataclasses.replace(d, ncollision=ctx.ncollision_inc)
  else:
    d.ncollision.zero_()
    d.nacon.zero_()
    d_col = d
    if m.nflex > 0:
      d.contact.flex.fill_(wp.vec2i(-1, -1))
      d.contact.elem.fill_(wp.vec2i(-1, -1))
      d.contact.vert.fill_(wp.vec2i(-1, -1))

  if ctx.sensor_collision_due.size > 0 and (not incremental or ctx_created):
    ctx.sensor_collision_due.zero_()
    wp.launch(
      _collision_sensor_due_kernel,
      dim=(d.nworld, m.nsensor),
      inputs=[m.sensor_type, m.sensor_history, m.sensor_historyadr, m.sensor_interval, d.time, d.history],
      outputs=[ctx.sensor_collision_due],
    )

  if m.opt.broadphase == BroadphaseType.NXN:
    nxn_broadphase(m, d_col, ctx, awake_prev, woke=woke, update_awake_treepairs=update_awake_treepairs)
  else:
    sap_broadphase(m, d_col, ctx, awake_prev, woke=woke, sap_reuse=sap_reuse)

  _narrowphase(m, d_col, ctx, incremental=incremental)

  if incremental:
    wp.launch(_accum_ncollision, dim=1, inputs=[ctx.ncollision_inc], outputs=[d.ncollision])

  # Pass d_col so incremental flex BVH queries use ctx.ncollision_inc, preserving d.ncollision.
  if m.nflex > 0 and (not incremental or (m.opt.enableflags & EnableBit.SLEEP)):
    flex_collision(m, d_col, ctx, awake_prev=awake_prev, woke=woke)

  if m.flg_surfacevel:
    wp.launch(
      _contact_surfacevel,
      dim=d.naconmax,
      inputs=[
        m.geom_surfacevel,
        d.geom_xpos,
        d.geom_xquat,
        d.contact.pos,
        d.contact.frame,
        d.contact.geom,
        d.contact.worldid,
        d.naconmax,
        d.nacon,
      ],
      outputs=[d.contact.surfacevel],
    )

  if m.callback.contactfilter:
    m.callback.contactfilter(m, d)

  if sort_contacts and (m.opt.deterministic & DeterminismType.CONTACTS):
    sort.contacts(d)
