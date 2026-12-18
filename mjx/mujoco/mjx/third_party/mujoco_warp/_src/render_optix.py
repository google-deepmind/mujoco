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
"""OptiX acceleration structures and pipeline for the batch renderer.

Meshes and heightfields share triangle GASes across worlds. Analytic geoms instance a padded
unit cube and reuse the ray intersections in ray.py. Worlds occupy separate grid cells centered
on stat.center; when nworld > 1, the shared cell extent expands on build and refit to enclose
all visible bounded geometry within the float32 grid bound (an extreme outlier in one world
widens the shared spacing and reduces float32 precision in sibling worlds until it returns).
Planes are intersected separately.
The surfaces of 2D and 3D flexes are moved into their world's cell and refit every frame.

1D flexes and splats are unsupported.
"""

import functools
from typing import Tuple

import mujoco
import numpy as np
import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src.ray import RAY_TOL_ABS
from mujoco.mjx.third_party.mujoco_warp._src.ray import RAY_TOL_REL
from mujoco.mjx.third_party.mujoco_warp._src.ray import geom_color
from mujoco.mjx.third_party.mujoco_warp._src.ray import make_ray_primitive
from mujoco.mjx.third_party.mujoco_warp._src.ray import ray_eliminate
from mujoco.mjx.third_party.mujoco_warp._src.ray import ray_plane
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OptixScene
from mujoco.mjx.third_party.mujoco_warp._src.types import RenderContext
from mujoco.mjx.third_party.mujoco_warp._src.types import vec6

wp.set_module_options({"enable_backward": False})


@functools.cache
def get_wo():
  """Import warp_optix on first use, since importing it initializes CUDA and OptiX."""
  try:
    import warp_optix as wo  # noqa: PLC0415

    return wo
  except ImportError:
    return None


_TRIANGLE_SBT_OFFSET = 0
_PRIMITIVE_SBT_OFFSET = 1
# Visibility masks: rays() traces geoms only, renders trace geoms and flexes.
_GEOM_MASK = 0x01
_FLEX_MASK = 0x02
# Capping raygen registers raises occupancy, which outweighs the extra spills.
_MAX_REGISTERS = 72
# Margin above the 1.001 primitive cube pad to absorb float32 rounding at cell boundaries.
_EXTENT_PAD = 1.01


@wp.func
def world_offset(worldid: int, grid: int, spacing: float) -> wp.vec3:
  """Returns the translation of a world's cell in the cubic grid of worlds."""
  center = float(grid - 1) * 0.5
  cell = wp.vec3(float(worldid % grid), float((worldid // grid) % grid), float(worldid // (grid * grid)))
  return (cell - wp.vec3(center)) * spacing


@wp.func
def cell_range(pnt: wp.vec3, vec: wp.vec3, max_dist: float, extent: float) -> Tuple[bool, float, float]:
  """Returns whether a ray intersects its world's cell, and where it enters and leaves it."""
  tmin = float(0.0)
  tmax = max_dist
  intersects_cell = True
  for axis in range(3):
    if vec[axis] != 0.0:
      a = (-extent - pnt[axis]) / vec[axis]
      b = (extent - pnt[axis]) / vec[axis]
      tmin = wp.max(tmin, wp.min(a, b))
      tmax = wp.min(tmax, wp.max(a, b))
    elif wp.abs(pnt[axis]) > extent:
      intersects_cell = False
  return intersects_cell and tmax >= tmin, tmin, wp.max(0.0, tmax)


@wp.kernel
def _expand_geom_extent(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_matid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_rgba: wp.array2d[wp.vec4],
  mat_rgba: wp.array2d[wp.vec4],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  # In:
  enabled_geom_ids: wp.array[int],
  mesh_bounds_size: wp.array[wp.vec3],
  hfield_bounds_size: wp.array[wp.vec3],
  hfield_bounds_zcenter: wp.array[float],
  center: wp.vec3,
  base_extent: float,
  max_extent: float,
  # Out:
  cell_extent_out: wp.array[float],
):
  """Expands the shared cell half-size to enclose all visible bounded geoms."""
  worldid, i = wp.tid()
  gi = enabled_geom_ids[i]
  gtype = geom_type[gi]
  if gtype == GeomType.PLANE:
    return
  radius = float(0.0)
  if gtype == GeomType.HFIELD:
    dataid = geom_dataid[worldid % geom_dataid.shape[0], gi]
    if dataid < 0:
      return
    radius = wp.length(hfield_bounds_size[dataid]) + wp.abs(hfield_bounds_zcenter[dataid])
  elif gtype == GeomType.MESH or gtype == GeomType.SDF:
    dataid = geom_dataid[worldid % geom_dataid.shape[0], gi]
    if dataid < 0:
      return
    radius = wp.length(mesh_bounds_size[dataid])
  else:
    size = geom_size[worldid % geom_size.shape[0], gi]
    if gtype == GeomType.SPHERE:
      radius = size[0]
    elif gtype == GeomType.CAPSULE:
      radius = size[0] + size[1]
    elif gtype == GeomType.CYLINDER:
      radius = wp.sqrt(size[0] * size[0] + size[1] * size[1])
    elif gtype == GeomType.ELLIPSOID:
      if not (wp.isfinite(size[0]) and wp.isfinite(size[1]) and wp.isfinite(size[2])):
        return
      radius = wp.max(size[0], wp.max(size[1], size[2]))
    else:
      radius = wp.length(size)
  rel = geom_xpos_in[worldid, gi] - center
  # Check each component before wp.max because fmax drops NaN when the other operand is finite.
  if not (wp.isfinite(rel[0]) and wp.isfinite(rel[1]) and wp.isfinite(rel[2]) and wp.isfinite(radius)):
    return
  reach = (wp.max(wp.abs(rel[0]), wp.max(wp.abs(rel[1]), wp.abs(rel[2]))) + radius) * _EXTENT_PAD
  # Only read color and issue an atomic when a geom exceeds base_extent within the float32 grid bound.
  if reach > base_extent and reach <= max_extent:
    rgba, _ = geom_color(geom_matid, geom_rgba, mat_rgba, worldid, gi)
    if rgba[3] != 0.0:
      wp.atomic_max(cell_extent_out, 0, reach)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _expand_flex_extent(
  # Model:
  flex_radius: wp.array[float],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  flex_rgba: wp.array[wp.vec4],
  flexid: int,
  point_vert: wp.array[int],
  center: wp.vec3,
  base_extent: float,
  max_extent: float,
  # Out:
  cell_extent_out: wp.array[float],
):
  """Expands the shared cell half-size to enclose a visible flex's surface points."""
  worldid, i = wp.tid()
  rel = flexvert_xpos_in[worldid, point_vert[i]] - center
  radius = flex_radius[flexid]
  if not (wp.isfinite(rel[0]) and wp.isfinite(rel[1]) and wp.isfinite(rel[2]) and wp.isfinite(radius)):
    return
  reach = (wp.max(wp.abs(rel[0]), wp.max(wp.abs(rel[1]), wp.abs(rel[2]))) + radius) * _EXTENT_PAD
  if reach > base_extent and reach <= max_extent:
    if flex_rgba[flexid][3] != 0.0:
      wp.atomic_max(cell_extent_out, 0, reach)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _flex_points(
  # Model:
  flex_radius: wp.array[float],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  flexvert_norm_in: wp.array2d[wp.vec3],
  flexid: int,
  point_vert: wp.array[int],
  point_side: wp.array[float],
  center: wp.vec3,
  grid: int,
  cell_extent: wp.array[float],
  # Out:
  points_out: wp.array[wp.vec3],
):
  """Writes a flex's surface points, offset along the vertex normals, into each world's cell."""
  worldid, i = wp.tid()
  v = point_vert[i]
  side = point_side[i]
  x = flexvert_xpos_in[worldid, v] - center
  # Apply thin shell normal offset before adding the large world-grid translation.
  if side != 0.0:
    x += side * flex_radius[flexid] * wp.normalize(flexvert_norm_in[worldid, v])
  if grid > 1:
    x += world_offset(worldid, grid, 3.0 * cell_extent[0])
  points_out[worldid * point_vert.shape[0] + i] = x


def _flex_surface(mjm: mujoco.MjModel, f: int):
  """Returns a flex's surface triangles over its points, and the vertex and side of each point."""
  dim, nvert = mjm.flex_dim[f], mjm.flex_vertnum[f]
  shell = mjm.flex_shell[mjm.flex_shelldataadr[f] :][: dim * mjm.flex_shellnum[f]].reshape(-1, dim)
  vert = mjm.flex_vertadr[f] + np.arange(nvert)
  if dim == 3:
    return shell, vert, np.zeros(nvert)
  # 2D flexes are slabs: points above and below each vertex, joined along the boundary.
  elem = mjm.flex_elem[mjm.flex_elemdataadr[f] :][: 3 * mjm.flex_elemnum[f]].reshape(-1, 3)
  i0, i1 = shell.T
  tris = np.concatenate(
    [elem, elem[:, [0, 2, 1]] + nvert, np.stack([i0, i1 + nvert, i1], 1), np.stack([i1 + nvert, i0, i0 + nvert], 1)]
  )
  return tris, np.tile(vert, 2), np.repeat([1.0, -1.0], nvert)


def _update_cell_extent(
  rc: RenderContext,
  flexes: tuple,
  center: wp.vec3,
  base_extent: float,
  grid: int,
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_matid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_rgba: wp.array2d[wp.vec4],
  mat_rgba: wp.array2d[wp.vec4],
  geom_xpos: wp.array2d[wp.vec3],
  flex_radius: wp.array[float],
  flexvert_xpos: wp.array2d[wp.vec3],
  cell_extent: wp.array[float],
):
  """Resets and expands `cell_extent` on device to enclose all visible bounded geometry."""
  # Bound extent so 3 * cell_extent and world_offset (up to 1.5 * (grid - 1) * cell_extent) stay finite in float32.
  max_extent = float(np.finfo(np.float32).max) / (3.0 * grid)
  cell_extent.fill_(base_extent)
  wp.launch(
    _expand_geom_extent,
    dim=(geom_xpos.shape[0], rc.bvh_ngeom),
    inputs=[
      geom_type,
      geom_dataid,
      geom_matid,
      geom_size,
      geom_rgba,
      mat_rgba,
      geom_xpos,
      rc.enabled_geom_ids,
      rc.mesh_bounds_size,
      rc.hfield_bounds_size,
      rc.hfield_bounds_zcenter,
      center,
      base_extent,
      max_extent,
    ],
    outputs=[cell_extent],
  )
  for flexid, _, vert, _ in flexes:
    # 2D flexes tile each vertex twice (top and bottom slab surfaces).
    nvert = vert.shape[0] // 2 if rc.flex_dim_np[flexid] == 2 else vert.shape[0]
    wp.launch(
      _expand_flex_extent,
      dim=(flexvert_xpos.shape[0], nvert),
      inputs=[flex_radius, flexvert_xpos, rc.flex_rgba, flexid, vert, center, base_extent, max_extent],
      outputs=[cell_extent],
    )


def _update_flexes(
  flexes: tuple,
  flexvert_norm: wp.array2d[wp.vec3],
  center: wp.vec3,
  grid: int,
  cell_extent: wp.array[float],
  nflexelem: int,
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemnum: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_elem: wp.array[int],
  flex_radius: wp.array[float],
  flexvert_xpos: wp.array2d[wp.vec3],
  deterministic: bool,
):
  """Writes the surface points of `flexes` from the current vertex positions."""
  # bvh imports this module, so import it here.
  from mujoco.mjx.third_party.mujoco_warp._src import bvh  # noqa: PLC0415

  nworld = flexvert_xpos.shape[0]
  # Only 2D flexes offset their points along the vertex normals.
  if flexvert_norm.size:
    flexvert_norm.zero_()
    wp.launch(
      bvh.accumulate_flex_vertex_normals(deterministic),
      dim=(nworld, nflexelem),
      inputs=[
        flex_dim.shape[0],
        flex_dim,
        flex_vertadr,
        flex_elemadr,
        flex_elemnum,
        flex_elemdataadr,
        flex_elem,
        flexvert_xpos,
      ],
      outputs=[flexvert_norm],
    )
  for flexid, points, vert, side in flexes:
    wp.launch(
      _flex_points,
      dim=(nworld, vert.shape[0]),
      inputs=[flex_radius, flexvert_xpos, flexvert_norm, flexid, vert, side, center, grid, cell_extent],
      outputs=[points],
    )


def build_scene_bvh(mjm: mujoco.MjModel, mjd: mujoco.MjData, rc: RenderContext, nworld: int):
  """Build OptiX acceleration structures for all geometries in all worlds."""
  wo = get_wo()
  center = wp.vec3(mjm.stat.center)
  extent = float(max(4.0 * mjm.stat.extent, 1.0))
  grid = max(1, int(np.ceil(nworld ** (1.0 / 3.0))))
  cell_extent = wp.array([extent], dtype=float)

  accels = []
  traversables = []
  for bvh_ids, registry in ((rc.mesh_bvh_id, rc.mesh_registry), (rc.hfield_bvh_id, rc.hfield_registry)):
    ids = []
    for bvh_id in bvh_ids.numpy():
      mesh = registry.get(int(bvh_id))
      if mesh is None:
        ids.append(0)
      else:
        accels.append(wo.Accel([wo.triangles(mesh.points, mesh.indices)], compact=True))
        ids.append(accels[-1].id)
    traversables.append(wp.array(ids, dtype=wp.uint64))
  mesh_traversable, hfield_traversable = traversables

  # Analytic geoms share a padded unit cube, scaled per instance to the current geom size.
  enabled_types = mjm.geom_type[rc.enabled_geom_ids.numpy()]
  primitive_traversable = 0
  if any(t not in (GeomType.PLANE, GeomType.HFIELD, GeomType.MESH, GeomType.SDF) for t in enabled_types):
    bounds = wp.array([[-1.001] * 3 + [1.001] * 3], dtype=float)
    accels.append(wo.Accel([wo.aabbs(bounds=bounds)], compact=True))
    primitive_traversable = accels[-1].id

  # Each 2D and 3D flex has one triangle GAS over its surface in all worlds, and a wp.Mesh over
  # the same points for the hit normals. Measured on draped cloth, refitting the GAS outpaces
  # rebuilding the surface as triangle clusters.
  flexes, surfaces = [], []
  for f in range(mjm.nflex):
    tris, vert, side = _flex_surface(mjm, f)
    points = wp.empty(nworld * len(vert), dtype=wp.vec3)
    flexes.append((f, points, wp.array(vert, dtype=int), wp.array(side, dtype=float)))
    surfaces.append(tris + len(vert) * np.arange(nworld)[:, None, None])
  flexes = tuple(flexes)
  has_2d = np.any(mjm.flex_dim == 2)
  flexvert_norm = wp.zeros((nworld, mjm.nflexvert) if has_2d else (0, 0), dtype=wp.vec3)

  geom_type = wp.array(mjm.geom_type, dtype=int)
  geom_dataid = wp.array(mjm.geom_dataid[None], dtype=int)
  geom_matid = wp.array(mjm.geom_matid[None], dtype=int)
  geom_size = wp.array(mjm.geom_size[None], dtype=wp.vec3)
  geom_rgba = wp.array(mjm.geom_rgba[None], dtype=wp.vec4)
  mat_rgba = wp.array(mjm.mat_rgba[None], dtype=wp.vec4)
  geom_xpos = wp.array(np.tile(mjd.geom_xpos[None], (nworld, 1, 1)), dtype=wp.vec3)
  flex_radius = wp.array(mjm.flex_radius, dtype=float)
  flexvert_xpos = wp.array(np.tile(mjd.flexvert_xpos[None], (nworld, 1, 1)), dtype=wp.vec3)
  if grid > 1:
    _update_cell_extent(
      rc,
      flexes,
      center,
      extent,
      grid,
      geom_type,
      geom_dataid,
      geom_matid,
      geom_size,
      geom_rgba,
      mat_rgba,
      geom_xpos,
      flex_radius,
      flexvert_xpos,
      cell_extent,
    )
  _update_flexes(
    flexes,
    flexvert_norm,
    center,
    grid,
    cell_extent,
    mjm.nflexelem,
    wp.array(mjm.flex_dim, dtype=int),
    wp.array(mjm.flex_vertadr, dtype=int),
    wp.array(mjm.flex_elemadr, dtype=int),
    wp.array(mjm.flex_elemnum, dtype=int),
    wp.array(mjm.flex_elemdataadr, dtype=int),
    wp.array(mjm.flex_elem, dtype=int),
    flex_radius,
    flexvert_xpos,
    False,
  )
  flex_accels = []
  for (f, points, _, _), tris in zip(flexes, surfaces):
    indices = wp.array(tris.ravel(), dtype=wp.int32)
    rc.flex_mesh_registry[f] = wp.Mesh(points=points, indices=indices)
    flex_accels.append(
      wo.Accel(
        [wo.triangles(points, indices, validate=False)], flags=wo.BuildFlags.ALLOW_UPDATE | wo.BuildFlags.PREFER_FAST_BUILD
      )
    )
  rc.flex_bvh_id = wp.array([rc.flex_mesh_registry[f].id for f in range(mjm.nflex)], dtype=wp.uint64)

  @wp.kernel(module="unique", enable_backward=False)
  def write_instances(
    # Model:
    geom_type: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_matid: wp.array2d[int],
    geom_size: wp.array2d[wp.vec3],
    geom_rgba: wp.array2d[wp.vec4],
    mat_rgba: wp.array2d[wp.vec4],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    # In:
    enabled_geom_ids: wp.array[int],
    mesh_bvh_rot: wp.array[wp.mat33],
    mesh_traversable: wp.array[wp.uint64],
    hfield_traversable: wp.array[wp.uint64],
    primitive_traversable: wp.uint64,
    cell_extent: wp.array[float],
    # Out:
    instances_out: wp.array2d[wo.Instance],
  ):
    worldid, i = wp.tid()
    gi = enabled_geom_ids[i]
    gtype = geom_type[gi]
    linear = math.quat_to_mat(geom_xquat_in[worldid, gi])
    traversable = primitive_traversable
    sbt_offset = _PRIMITIVE_SBT_OFFSET
    if gtype == GeomType.PLANE:
      traversable = wp.uint64(0)
    elif gtype == GeomType.HFIELD or gtype == GeomType.MESH or gtype == GeomType.SDF:
      dataid = geom_dataid[worldid % geom_dataid.shape[0], gi]
      if dataid >= 0:
        sbt_offset = _TRIANGLE_SBT_OFFSET
        if gtype == GeomType.HFIELD:
          traversable = hfield_traversable[dataid]
        else:
          traversable = mesh_traversable[dataid]
          # The triangles share the mesh BVH's points, which may be rotated to the authored frame.
          linear = linear @ mesh_bvh_rot[dataid]
      else:
        # Meshless SDF geoms and disabled per-world slots have no acceleration structure.
        traversable = wp.uint64(0)
    else:
      size = geom_size[worldid % geom_size.shape[0], gi]
      if gtype == GeomType.SPHERE:
        half = wp.vec3(size[0], size[0], size[0])
      elif gtype == GeomType.CAPSULE:
        half = wp.vec3(size[0], size[0], size[0] + size[1])
      elif gtype == GeomType.CYLINDER:
        half = wp.vec3(size[0], size[0], size[1])
      else:
        half = size
      linear = linear @ wp.diag(half)

    # Fully transparent geoms are invisible to rays, as in the BVH renderer. Planes and geoms
    # without a traversable (e.g. geom_dataid == -1) have no acceleration structure.
    rgba, _ = geom_color(geom_matid, geom_rgba, mat_rgba, worldid, gi)
    mask = wp.where(rgba[3] == 0.0 or traversable == wp.uint64(0), wp.uint32(0), wp.uint32(_GEOM_MASK))

    pos = geom_xpos_in[worldid, gi] - wp.static(center)
    if wp.static(grid > 1):
      pos += world_offset(worldid, wp.static(grid), 3.0 * cell_extent[0])
    instances_out[worldid, i] = wo.make_instance(
      linear,
      pos,
      traversable,
      wp.uint32(worldid * geom_type.shape[0] + gi),
      wp.uint32(sbt_offset),
      mask,
      wp.uint32(wp.static(int(wo.InstanceFlags.DISABLE_ANYHIT))),
    )

  # Flex instances follow the geom instances, with ids after every world's geoms.
  flex_offset = nworld * rc.bvh_ngeom
  flex_id_offset = nworld * mjm.ngeom
  records = wp.empty(flex_offset + len(flexes), dtype=wo.Instance)

  @wp.kernel(module="unique", enable_backward=False)
  def write_flex_instances(
    # In:
    flexid: wp.array[int],
    traversable: wp.array[wp.uint64],
    mask: wp.array[wp.uint32],
    # Out:
    instances_out: wp.array[wo.Instance],
  ):
    i = wp.tid()
    instances_out[wp.static(flex_offset) + i] = wo.make_instance(
      wp.identity(3, float),
      wp.vec3(0.0),
      traversable[i],
      wp.uint32(wp.static(flex_id_offset) + flexid[i]),
      wp.uint32(_TRIANGLE_SBT_OFFSET),
      mask[i],
      wp.uint32(wp.static(int(wo.InstanceFlags.DISABLE_ANYHIT))),
    )

  if flexes:
    # Fully transparent flexes are invisible to rays, as in the BVH renderer.
    wp.launch(
      write_flex_instances,
      len(flexes),
      inputs=[
        wp.array([flex[0] for flex in flexes], dtype=int),
        wp.array([accel.id for accel in flex_accels], dtype=wp.uint64),
        wp.array([0 if mjm.flex_rgba[flex[0], 3] == 0.0 else _FLEX_MASK for flex in flexes], dtype=wp.uint32),
      ],
      outputs=[records],
    )

  scene = OptixScene(
    mesh_traversable=mesh_traversable,
    hfield_traversable=hfield_traversable,
    primitive_traversable=primitive_traversable,
    instances=records[: nworld * rc.bvh_ngeom].reshape((nworld, rc.bvh_ngeom)),
    ias=None,
    center=center,
    extent=extent,
    cell_extent=cell_extent,
    planes=tuple(int(gi) for gi in rc.enabled_geom_ids.numpy() if mjm.geom_type[gi] == GeomType.PLANE),
    grid=grid,
    write_instances=write_instances,
    flexes=flexes,
    flex_accels=tuple(flex_accels),
    flexvert_norm=flexvert_norm,
  )
  wp.launch(
    write_instances,
    dim=scene.instances.shape,
    inputs=[
      geom_type,
      geom_dataid,
      geom_matid,
      geom_size,
      geom_rgba,
      mat_rgba,
      geom_xpos,
      wp.array(np.tile(mjd.geom_xquat[None], (nworld, 1, 1)), dtype=wp.quat),
      rc.enabled_geom_ids,
      rc.mesh_bvh_rot,
      mesh_traversable,
      hfield_traversable,
      wp.uint64(primitive_traversable),
      cell_extent,
    ],
    outputs=[scene.instances],
  )
  rc.bvh_id = 0
  if records.size:
    scene.ias = wo.Accel(
      [wo.instances(records, accels + flex_accels)],
      flags=wo.BuildFlags.ALLOW_UPDATE | wo.BuildFlags.PREFER_FAST_TRACE,
    )
    rc.bvh_id = scene.ias.id
  rc.optix = scene


def refit_scene_bvh(m: Model, d: Data, rc: RenderContext):
  """Move every instance to its geom's current pose and refit the scene in place."""
  scene = rc.optix
  if scene.grid > 1:
    _update_cell_extent(
      rc,
      scene.flexes,
      scene.center,
      scene.extent,
      scene.grid,
      m.geom_type,
      m.geom_dataid,
      m.geom_matid,
      m.geom_size,
      m.geom_rgba,
      m.mat_rgba,
      d.geom_xpos,
      m.flex_radius,
      d.flexvert_xpos,
      scene.cell_extent,
    )
  wp.launch(
    scene.write_instances,
    dim=scene.instances.shape,
    inputs=[
      m.geom_type,
      m.geom_dataid,
      m.geom_matid,
      m.geom_size,
      m.geom_rgba,
      m.mat_rgba,
      d.geom_xpos,
      d.geom_xquat,
      rc.enabled_geom_ids,
      rc.mesh_bvh_rot,
      scene.mesh_traversable,
      scene.hfield_traversable,
      wp.uint64(scene.primitive_traversable),
      scene.cell_extent,
    ],
    outputs=[scene.instances],
  )
  if scene.flexes:
    _update_flexes(
      scene.flexes,
      scene.flexvert_norm,
      scene.center,
      scene.grid,
      scene.cell_extent,
      m.nflexelem,
      m.flex_dim,
      m.flex_vertadr,
      m.flex_elemadr,
      m.flex_elemnum,
      m.flex_elemdataadr,
      m.flex_elem,
      m.flex_radius,
      d.flexvert_xpos,
      bool(m.opt.deterministic & DeterminismType.ATOMICS),
    )
    for accel in scene.flex_accels:
      accel.refit()
  if scene.ias is not None:
    scene.ias.refit()


def create_pipeline(scene: OptixScene, megakernel: wp.Kernel, geom_ray_types: Tuple[int, ...], cull_backfaces: bool):
  """Compile the render megakernel into an OptiX pipeline over `scene`."""
  wo = get_wo()
  ray_primitive = make_ray_primitive(geom_ray_types)
  grid, center = scene.grid, scene.center

  # Binds the megakernel's arguments of the same names.
  @wp.kernel(module="unique", enable_backward=False)
  def intersect_primitive(
    # Model:
    geom_type: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    # In:
    optix_extent: wp.array[float],
  ):
    ngeom = geom_type.shape[0]
    inst_id = int(wp.optix_get_instance_id())
    worldid = inst_id // ngeom
    gi = inst_id - worldid * ngeom
    pnt = wp.optix_get_world_ray_origin()
    if wp.static(grid > 1):
      pnt -= world_offset(worldid, wp.static(grid), 3.0 * optix_extent[0])
    vec = wp.optix_get_world_ray_direction()
    d, n = ray_primitive(
      geom_xpos_in[worldid, gi] - wp.static(center),
      math.quat_to_mat(geom_xquat_in[worldid, gi]),
      geom_size[worldid % geom_size.shape[0], gi],
      pnt,
      vec,
      geom_type[gi],
    )
    if d < wp.optix_get_ray_tmin():
      return
    if wp.static(cull_backfaces):
      if wp.dot(vec, n) > 0.0:
        return
    wp.optix_report_intersection(
      d, wp.uint32(0), wp.optix_float_as_uint32(n[0]), wp.optix_float_as_uint32(n[1]), wp.optix_float_as_uint32(n[2])
    )

  return wo.Pipeline(
    megakernel,
    sbt=wo.SbtLayout(hit_groups={"triangles": wo.HitGroup(), "primitives": wo.HitGroup(intersection=intersect_primitive)}),
    attribute_words=3,
    max_registers=_MAX_REGISTERS,
    module_options={name: megakernel.module.options[name] for name in ("fast_math", "max_unroll")},
    graph_flags=wo.TraversableGraphFlags.ALLOW_SINGLE_LEVEL_INSTANCING,
  )


def create_ray_pipeline(scene: OptixScene, geom_ray_types: Tuple[int, ...]):
  """Compile ray casts with mj_ray semantics over `scene` into an OptiX pipeline."""
  wo = get_wo()
  grid, center, planes = scene.grid, scene.center, scene.planes

  @wp.kernel(module="unique", enable_backward=False)
  def ray_kernel(
    # Model:
    body_weldid: wp.array[int],
    geom_type: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_matid: wp.array2d[int],
    geom_group: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    geom_rgba: wp.array2d[wp.vec4],
    mat_rgba: wp.array2d[wp.vec4],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    # In:
    pnt: wp.array2d[wp.vec3],
    vec: wp.array2d[wp.vec3],
    geomgroup: vec6,
    flg_static: bool,
    bodyexclude: wp.array[int],
    ias: wp.uint64,
    optix_extent: wp.array[float],
    mesh_bvh_id: wp.array[wp.uint64],
    mesh_bvh_rot: wp.array[wp.mat33],
    hfield_bvh_id: wp.array[wp.uint64],
    mask: wp.array2d[bool],
    mask_id: wp.array[int],
    # Out:
    dist_out: wp.array2d[float],
    geomid_out: wp.array2d[int],
    normal_out: wp.array2d[wp.vec3],
  ):
    worldid, rayid = wp.tid()
    if mask.shape[0] > 0:
      mid = mask_id[rayid] if mask_id.shape[0] > 0 else rayid
      if not mask[worldid, mid]:
        return
    ngeom = geom_type.shape[0]

    ray_origin = pnt[worldid % pnt.shape[0], rayid]
    ray_dir = vec[worldid % vec.shape[0], rayid]
    body_exclude = bodyexclude[rayid]
    geom_matid_w = geom_matid[worldid % geom_matid.shape[0]]
    geom_rgba_w = geom_rgba[worldid % geom_rgba.shape[0]]
    mat_rgba_w = mat_rgba[worldid % mat_rgba.shape[0]]

    min_dist = float(MJ_MAXVAL)
    min_geomid = int(-1)
    min_normal = wp.vec3()

    # planes are unbounded, so they are not in the world cells: intersect them directly
    for i in range(wp.static(len(planes))):
      planeid = wp.static(planes[i])
      if not ray_eliminate(
        body_weldid,
        geom_bodyid,
        geom_matid_w,
        geom_group,
        geom_rgba_w,
        mat_rgba_w,
        planeid,
        geomgroup,
        flg_static,
        body_exclude,
      ):
        d, n = ray_plane(
          geom_xpos_in[worldid, planeid],
          math.quat_to_mat(geom_xquat_in[worldid, planeid]),
          geom_size[worldid % geom_size.shape[0], planeid],
          ray_origin,
          ray_dir,
        )
        if d >= 0.0 and d < min_dist:
          min_dist = d
          min_geomid = planeid
          min_normal = n

    local_origin = ray_origin - wp.static(center)
    if wp.static(grid > 1):
      # clip the ray to its world's cell so it cannot hit geoms of other worlds
      extent = optix_extent[0]
      intersects_cell, tmin, tmax = cell_range(local_origin, ray_dir, min_dist, extent)
      origin = local_origin + world_offset(worldid, wp.static(grid), 3.0 * extent)
    else:
      intersects_cell = bool(True)
      tmin = float(0.0)
      tmax = min_dist
      origin = local_origin

    # the closest hit may be on a geom the ray excludes: continue past it
    while intersects_cell and tmin <= tmax:
      query = wo.accel_query_ray(
        ias, origin, ray_dir, tmax, tmin, _GEOM_MASK, wp.uint32(wp.static(int(wo.RayFlags.CULL_BACK_FACING_TRIANGLES)))
      )
      if not query.result:
        break
      gi = int(query.instance_id) - worldid * ngeom
      gtype = geom_type[gi]
      # like mj_ray, rays do not intersect SDF geoms
      if gtype == GeomType.SDF or ray_eliminate(
        body_weldid, geom_bodyid, geom_matid_w, geom_group, geom_rgba_w, mat_rgba_w, gi, geomgroup, flg_static, body_exclude
      ):
        tmin = query.t * (1.0 + RAY_TOL_REL) + RAY_TOL_ABS
        continue

      if gtype == GeomType.MESH or gtype == GeomType.HFIELD:
        dataid = geom_dataid[worldid % geom_dataid.shape[0], gi]
        mat = math.quat_to_mat(geom_xquat_in[worldid, gi])
        if gtype == GeomType.MESH:
          mesh = mesh_bvh_id[dataid]
          mat = mat @ mesh_bvh_rot[dataid]
        else:
          mesh = hfield_bvh_id[dataid]
        min_normal = wp.normalize(mat @ wp.mesh_eval_face_normal(mesh, int(query.primitive_index)))
      else:
        min_normal = wp.vec3(query.u, query.v, wp.optix_uint32_as_float(wp.optix_hit_object_get_attribute(2)))
      min_dist = query.t
      min_geomid = gi
      break

    if min_geomid < 0:
      dist_out[worldid, rayid] = -1.0
    else:
      dist_out[worldid, rayid] = min_dist
    geomid_out[worldid, rayid] = min_geomid
    normal_out[worldid, rayid] = min_normal

  # mj_ray culls back faces of meshes only
  return create_pipeline(scene, ray_kernel, geom_ray_types, cull_backfaces=False)
