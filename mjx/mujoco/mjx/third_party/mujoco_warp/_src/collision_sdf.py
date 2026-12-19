# Copyright 2025 The Physics-Next Project Developers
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

from typing import Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src.collision_core import CollisionContext
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_margin_gap
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_params
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import write_contact
from mujoco.mjx.third_party.mujoco_warp._src.math import make_frame
from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import upper_trid_index
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXCONPAIR
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8i
from mujoco.mjx.third_party.mujoco_warp._src.types import vec_pluginattr
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

_MAX_SEEDS_PER_SIDE = 96
_MAX_SDF_SEEDS = 2 * _MAX_SEEDS_PER_SIDE
_MAX_SDF_CAND = 64
_MAX_SENSOR_CAND = 12
_MAX_SDF_POLISH = 3
_OCT_STOP_DEPTH = 4
_OCT_COARSE_CUT = 48
_SEED_LANES_PER_SIDE = 32
_SEED_THREADS_PER_PAIR = 2 * _SEED_LANES_PER_SIDE

_BVH_STACK_CAP = 50

_vec_bvh_stack = wp.types.vector(length=_BVH_STACK_CAP, dtype=int)
_vec_cand_idx = wp.types.vector(length=_MAX_SDF_CAND, dtype=int)
_vec_conpair = wp.types.vector(length=MJ_MAXCONPAIR, dtype=int)


@wp.struct
class VolumeData:
  center: wp.vec3
  half_size: wp.vec3
  oct_aabb: wp.array2d[wp.vec3]
  oct_child: wp.array[vec8i]
  oct_coeff: wp.array[vec8]
  root: int = 0
  valid: bool = False


@wp.struct
class MeshData:
  nmeshface: int
  mesh_vertadr: wp.array[int]
  mesh_vert: wp.array[wp.vec3]
  mesh_faceadr: wp.array[int]
  mesh_face: wp.array[wp.vec3i]
  data_id: int
  size: wp.vec3
  valid: bool = False


@wp.struct
class SdfGeom:
  g: int
  geom_type: int
  meshid: int
  plugin_id: int
  octadr: int
  bvhadr: int
  attr: vec_pluginattr
  pos: wp.vec3
  rot: wp.mat33
  aabb_center: wp.vec3
  aabb_half: wp.vec3
  rbound: float


@wp.struct
class BoxCull:
  rot: wp.mat33
  trans: wp.vec3
  smin: wp.vec3
  smax: wp.vec3
  dmin: wp.vec3
  dmax: wp.vec3
  active: int


@wp.func
def get_sdf_params(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  mesh_octadr: wp.array[int],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  # In:
  g_type: int,
  g_size: wp.vec3,
  plugin_id: int,
  mesh_id: int,
) -> Tuple[vec_pluginattr, int, VolumeData, MeshData]:
  # default attributes from geom size, first 3 values copied
  attributes = vec_pluginattr()
  attributes[0] = g_size[0]
  attributes[1] = g_size[1]
  attributes[2] = g_size[2]
  plugin_index = -1
  volume_data = VolumeData()

  if g_type == GeomType.SDF and plugin_id != -1:
    attributes = plugin_attr[plugin_id]
    plugin_index = plugin[plugin_id]

  elif (g_type == GeomType.SDF or g_type == GeomType.MESH) and mesh_id != -1:
    octadr = mesh_octadr[mesh_id]
    if octadr != -1:
      volume_data.center = oct_aabb[octadr, 0]
      volume_data.half_size = oct_aabb[octadr, 1]
      volume_data.root = octadr
      volume_data.oct_aabb = oct_aabb
      volume_data.oct_child = oct_child
      volume_data.oct_coeff = oct_coeff
      volume_data.valid = True

  return attributes, plugin_index, volume_data, MeshData()


@wp.func
def radial_field(a: wp.vec3, x: wp.vec3, size: wp.vec3) -> wp.vec3:
  field = wp.cw_div(-size, a)
  field = wp.normalize(field)
  field[0] *= wp.sign(x[0])
  field[1] *= wp.sign(x[1])
  field[2] *= wp.sign(x[2])
  return field


@wp.func
def sphere(p: wp.vec3, size: wp.vec3) -> float:
  return wp.length(p) - size[0]


@wp.func
def box(p: wp.vec3, size: wp.vec3) -> float:
  a = wp.abs(p) - size
  if a[0] >= 0 or a[1] >= 0 or a[2] >= 0:
    z = wp.vec3(0.0, 0.0, 0.0)
    b = wp.max(a, z)
    return wp.norm_l2(b) + wp.min(wp.max(a), 0.0)
  b = radial_field(a, p, size)
  t = -wp.cw_div(a, wp.abs(b))
  return -wp.min(t) * wp.norm_l2(b)


@wp.func
def ellipsoid(p: wp.vec3, size: wp.vec3) -> float:
  scaled_p = wp.vec3(p[0] / size[0], p[1] / size[1], p[2] / size[2])
  k0 = wp.length(scaled_p)
  k1 = wp.length(wp.vec3(p[0] / (size[0] ** 2.0), p[1] / (size[1] ** 2.0), p[2] / (size[2] ** 2.0)))
  if k1 < MJ_MINVAL:
    return -wp.min(size)
  return k0 * (k0 - 1.0) / k1


@wp.func
def capsule(p: wp.vec3, size: wp.vec3) -> float:
  r = size[0]
  h = size[1]
  pz_clamped = wp.clamp(p[2], -h, h)
  diff = wp.vec3(p[0], p[1], p[2] - pz_clamped)
  return wp.length(diff) - r


@wp.func
def cylinder(p: wp.vec3, size: wp.vec3) -> float:
  r = size[0]
  h = size[1]
  dx = wp.length(wp.vec2(p[0], p[1])) - r
  dy = wp.abs(p[2]) - h
  return wp.min(wp.max(dx, dy), 0.0) + wp.length(wp.vec2(wp.max(dx, 0.0), wp.max(dy, 0.0)))


@wp.func
def grad_sphere(p: wp.vec3) -> wp.vec3:
  c = wp.length(p)
  if c > 1e-9:
    return p / c
  else:
    return wp.vec3(0.0)


@wp.func
def grad_box(p: wp.vec3, size: wp.vec3) -> wp.vec3:
  a = wp.abs(p) - size
  if wp.max(a) < 0.0:
    return radial_field(a, p, size)
  b = wp.max(a, wp.vec3(0.0))
  c = wp.norm_l2(b)
  g = wp.vec3(0.0)
  if c == 0.0:
    for j in range(3):
      if a[j] == 0.0:
        g[j] = -1.0 if p[j] < 0.0 else 1.0
    return wp.normalize(g)
  for j in range(3):
    if a[j] > 0.0:
      g[j] = (b[j] / c) * (-1.0 if p[j] < 0.0 else 1.0)
  return g


@wp.func
def grad_ellipsoid(p: wp.vec3, size: wp.vec3) -> wp.vec3:
  a = wp.vec3(p[0] / size[0], p[1] / size[1], p[2] / size[2])
  b = wp.vec3(a[0] / size[0], a[1] / size[1], a[2] / size[2])
  k0 = wp.length(a)
  k1 = wp.length(b)
  if k0 < MJ_MINVAL or k1 < MJ_MINVAL:
    return wp.vec3(0.0)
  invK0 = 1.0 / k0
  invK1 = 1.0 / k1
  gk0 = b * invK0
  gk1 = wp.vec3(
    b[0] * invK1 / (size[0] * size[0]),
    b[1] * invK1 / (size[1] * size[1]),
    b[2] * invK1 / (size[2] * size[2]),
  )
  df_dk0 = (2.0 * k0 - 1.0) * invK1
  df_dk1 = k0 * (k0 - 1.0) * invK1 * invK1
  raw_grad = gk0 * df_dk0 - gk1 * df_dk1
  norm = wp.length(raw_grad)
  if norm > MJ_MINVAL:
    return raw_grad / norm
  return wp.vec3(0.0)


@wp.func
def grad_capsule(p: wp.vec3, size: wp.vec3) -> wp.vec3:
  h = size[1]
  pz_clamped = wp.clamp(p[2], -h, h)
  diff = wp.vec3(p[0], p[1], p[2] - pz_clamped)
  c = wp.length(diff)
  if c > MJ_MINVAL:
    return diff / c
  else:
    return wp.vec3(0.0)


@wp.func
def grad_cylinder(p: wp.vec3, size: wp.vec3) -> wp.vec3:
  r = size[0]
  h = size[1]

  radial_dist = wp.length(wp.vec2(p[0], p[1]))
  if radial_dist > MJ_MINVAL:
    u = wp.vec3(p[0] / radial_dist, p[1] / radial_dist, 0.0)
  else:
    u = wp.vec3(0.0)

  w = wp.vec3(0.0, 0.0, wp.sign(p[2]))

  dx = radial_dist - r
  dy = wp.abs(p[2]) - h

  if dx > 0.0 and dy > 0.0:
    v = wp.vec2(dx, dy)
    len_v = wp.length(v)
    if len_v > MJ_MINVAL:
      return u * (dx / len_v) + w * (dy / len_v)
    else:
      return wp.vec3(0.0)
  elif dx > 0.0:
    return u
  elif dy > 0.0:
    return w
  else:
    if dx > dy:
      return u
    else:
      return w


@wp.func
def user_sdf(p: wp.vec3, attr: vec_pluginattr, sdf_type: int) -> float:
  """User-defined SDF function.

  Access attributes via attr[i] where i is the attribute index (0 to _NPLUGINATTR-1).
  Unset attributes are stored as 0.0 rather than plugin-specific defaults.
  """
  wp.printf("ERROR: user_sdf function must be implemented by user code\n")
  return 0.0


@wp.func
def user_sdf_grad(p: wp.vec3, attr: vec_pluginattr, sdf_type: int) -> wp.vec3:
  """User-defined SDF gradient function.

  Access attributes via attr[i] where i is the attribute index (0 to _NPLUGINATTR-1).
  Unset attributes are stored as 0.0 rather than plugin-specific defaults.
  """
  wp.printf("ERROR: user_sdf_grad function must be implemented by user code\n")
  return wp.vec3(0.0)


@wp.func
def _find_oct_leaf(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  # In:
  p: wp.vec3,
  root: int,
) -> int:
  """Finds the octree leaf containing p.

  Relies on the invariant (enforced by mj_validateReferences) that every node is either a leaf
  (oct_child[node][0] < 0) or has all 8 children populated.
  """
  if root < 0:
    return -1
  # Match MuJoCo C single-precision (mjUSESINGLE) tolerance.
  eps = 1e-5
  bc = oct_aabb[root, 0]
  bh = oct_aabb[root, 1]
  if (
    p[0] + eps < bc[0] - bh[0]
    or p[0] - eps > bc[0] + bh[0]
    or p[1] + eps < bc[1] - bh[1]
    or p[1] - eps > bc[1] + bh[1]
    or p[2] + eps < bc[2] - bh[2]
    or p[2] - eps > bc[2] + bh[2]
  ):
    return -1

  node = root
  for _ in range(100):
    if oct_child[node][0] < 0:
      return node
    idx = (1 if p[0] >= bc[0] else 0) + (2 if p[1] >= bc[1] else 0) + (4 if p[2] >= bc[2] else 0)
    child = oct_child[node][idx]
    if child < 0:
      return -1
    node = child + root
    bc = oct_aabb[node, 0]

  return -1


@wp.func
def box_project(center: wp.vec3, half_size: wp.vec3, xyz: wp.vec3) -> Tuple[float, wp.vec3]:
  r = xyz - center
  q = wp.abs(r) - half_size

  if q[0] <= 0.0 and q[1] <= 0.0 and q[2] <= 0.0:
    return 0.0, xyz

  dist_sqr = float(0.0)
  point = wp.vec3(xyz)

  # clamp: far from the box the subtraction cancels, error ~ulp(|r|) can exceed eps in float32
  for i in range(3):
    if q[i] >= 0.0:
      dist_sqr += q[i] * q[i]
      # Match MuJoCo C's 1e-6 offset, capped at half the extent to avoid overshooting thin boxes.
      eps = wp.min(1e-6, 0.5 * half_size[i])
      pi = point[i] - (q[i] + eps) if r[i] > 0.0 else point[i] + (q[i] + eps)
      point[i] = wp.clamp(pi, center[i] - half_size[i], center[i] + half_size[i])

  return wp.sqrt(dist_sqr), point


@wp.func
def _oct_dist_box(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  center: wp.vec3,
  half_size: wp.vec3,
  xyz: wp.vec3,
  root: int,
) -> float:
  if root < 0:
    return 0.0
  dist0, point = box_project(center, half_size, xyz)
  node = _find_oct_leaf(oct_child, oct_aabb, point, root)
  if node < 0:
    return 0.0
  bc = oct_aabb[node, 0]
  bh = oct_aabb[node, 1]
  cf = oct_coeff[node]
  inv_cell = wp.cw_div(wp.vec3(0.5), bh)
  u = wp.cw_mul(point - (bc - bh), inv_cell)
  v0 = 1.0 - u[0]
  v1 = 1.0 - u[1]
  v2 = 1.0 - u[2]
  c00 = cf[0] * v0 + cf[1] * u[0]
  c10 = cf[2] * v0 + cf[3] * u[0]
  c01 = cf[4] * v0 + cf[5] * u[0]
  c11 = cf[6] * v0 + cf[7] * u[0]
  c0 = c00 * v1 + c10 * u[1]
  c1 = c01 * v1 + c11 * u[1]
  return dist0 + (c0 * v2 + c1 * u[2])


@wp.func
def _oct_dist_grad_box(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  center: wp.vec3,
  half_size: wp.vec3,
  xyz: wp.vec3,
  root: int,
  max_dist: float,
) -> Tuple[float, wp.vec3]:
  if root < 0:
    return 0.0, wp.vec3(0.0)
  dist0, point = box_project(center, half_size, xyz)
  node = _find_oct_leaf(oct_child, oct_aabb, point, root)
  if node < 0:
    return 0.0, wp.vec3(0.0)
  bc = oct_aabb[node, 0]
  bh = oct_aabb[node, 1]
  cf = oct_coeff[node]
  inv_cell = wp.cw_div(wp.vec3(0.5), bh)
  u = wp.cw_mul(point - (bc - bh), inv_cell)
  v0 = 1.0 - u[0]
  v1 = 1.0 - u[1]
  v2 = 1.0 - u[2]
  c00 = cf[0] * v0 + cf[1] * u[0]
  c10 = cf[2] * v0 + cf[3] * u[0]
  c01 = cf[4] * v0 + cf[5] * u[0]
  c11 = cf[6] * v0 + cf[7] * u[0]
  c0 = c00 * v1 + c10 * u[1]
  c1 = c01 * v1 + c11 * u[1]
  dist = dist0 + (c0 * v2 + c1 * u[2])
  if dist > max_dist:
    return dist, wp.vec3(0.0)
  dx00 = cf[1] - cf[0]
  dx10 = cf[3] - cf[2]
  dx01 = cf[5] - cf[4]
  dx11 = cf[7] - cf[6]
  gx = ((dx00 * v1 + dx10 * u[1]) * v2 + (dx01 * v1 + dx11 * u[1]) * u[2]) * inv_cell[0]
  gy = ((c10 - c00) * v2 + (c11 - c01) * u[2]) * inv_cell[1]
  gz = (c1 - c0) * inv_cell[2]
  grad = wp.vec3(gx, gy, gz)
  if dist0 > 0.0:
    # Exact gradient of dist0 + oct(proj) instead of C's FD; avoids float32 face-crossing errors.
    r = xyz - center
    q = wp.abs(r) - half_size
    inv_dist0 = 1.0 / dist0
    for i in range(3):
      if q[i] > 0.0:
        grad[i] = (q[i] if r[i] > 0.0 else -q[i]) * inv_dist0
  return dist, grad


@wp.func
def _oct_dist_grad(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  xyz: wp.vec3,
  root: int,
  max_dist: float,
) -> Tuple[float, wp.vec3]:
  if root < 0:
    return 0.0, wp.vec3(0.0)
  return _oct_dist_grad_box(oct_child, oct_aabb, oct_coeff, oct_aabb[root, 0], oct_aabb[root, 1], xyz, root, max_dist)


@wp.func
def _oct_distance(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  xyz: wp.vec3,
  root: int,
) -> float:
  if root < 0:
    return 0.0
  return _oct_dist_box(oct_child, oct_aabb, oct_coeff, oct_aabb[root, 0], oct_aabb[root, 1], xyz, root)


@wp.func
def sample_volume_sdf(xyz: wp.vec3, volume_data: VolumeData) -> float:
  return _oct_dist_box(
    volume_data.oct_child,
    volume_data.oct_aabb,
    volume_data.oct_coeff,
    volume_data.center,
    volume_data.half_size,
    xyz,
    volume_data.root,
  )


@wp.func
def sample_volume_grad(xyz: wp.vec3, volume_data: VolumeData) -> wp.vec3:
  _, g = _oct_dist_grad_box(
    volume_data.oct_child,
    volume_data.oct_aabb,
    volume_data.oct_coeff,
    volume_data.center,
    volume_data.half_size,
    xyz,
    volume_data.root,
    MJ_MAXVAL,
  )
  return g


@wp.func
def sdf(type: int, p: wp.vec3, attr: vec_pluginattr, sdf_type: int, volume_data: VolumeData, mesh_data: MeshData) -> float:
  attr_vec3 = wp.vec3(attr[0], attr[1], attr[2])
  if type == GeomType.PLANE:
    return p[2]
  elif type == GeomType.SPHERE:
    return sphere(p, attr_vec3)
  elif type == GeomType.CAPSULE:
    return capsule(p, attr_vec3)
  elif type == GeomType.CYLINDER:
    return cylinder(p, attr_vec3)
  elif type == GeomType.BOX:
    return box(p, attr_vec3)
  elif type == GeomType.ELLIPSOID:
    return ellipsoid(p, attr_vec3)
  elif type == GeomType.SDF:
    if sdf_type == -1:
      if not volume_data.valid:
        wp.printf("ERROR: Octree not found in mesh\n")
        return 0.0
      return sample_volume_sdf(p, volume_data)
    else:
      return user_sdf(p, attr, sdf_type)
  elif type == GeomType.MESH and volume_data.valid:
    return sample_volume_sdf(p, volume_data)
  wp.printf("ERROR: SDF type not implemented\n")
  return 0.0


@wp.func
def sdf_grad(
  type: int, p: wp.vec3, attr: vec_pluginattr, sdf_type: int, volume_data: VolumeData, mesh_data: MeshData
) -> wp.vec3:
  attr_vec3 = wp.vec3(attr[0], attr[1], attr[2])
  if type == GeomType.PLANE:
    return wp.vec3(0.0, 0.0, 1.0)
  elif type == GeomType.SPHERE:
    return grad_sphere(p)
  elif type == GeomType.CAPSULE:
    return grad_capsule(p, attr_vec3)
  elif type == GeomType.CYLINDER:
    return grad_cylinder(p, attr_vec3)
  elif type == GeomType.BOX:
    return grad_box(p, attr_vec3)
  elif type == GeomType.ELLIPSOID:
    return grad_ellipsoid(p, attr_vec3)
  elif type == GeomType.SDF:
    if sdf_type == -1:
      if not volume_data.valid:
        wp.printf("ERROR: Octree not found in mesh\n")
        return wp.vec3(0.0)
      return sample_volume_grad(p, volume_data)
    else:
      return user_sdf_grad(p, attr, sdf_type)
  elif type == GeomType.MESH and volume_data.valid:
    return sample_volume_grad(p, volume_data)
  wp.printf("ERROR: SDF grad type not implemented\n")
  return wp.vec3(0.0)


# ------------------------------------ unified sdf narrowphase -------------------------------------


@wp.func
def _is_valid_num(x: float) -> bool:
  return wp.isfinite(x) and x <= MJ_MAXVAL and x >= -MJ_MAXVAL


@wp.func
def _is_valid_vec3(v: wp.vec3) -> bool:
  return _is_valid_num(v[0]) and _is_valid_num(v[1]) and _is_valid_num(v[2])


@wp.func
def _vec3_less(a: wp.vec3, b: wp.vec3) -> bool:
  if a[0] != b[0]:
    return a[0] < b[0]
  if a[1] != b[1]:
    return a[1] < b[1]
  return a[2] < b[2]


@wp.func
def _contact_tol(r1: float, r2: float) -> float:
  r = wp.min(r1, r2) if (r1 > 0.0 and r2 > 0.0) else wp.max(r1, r2)
  return wp.max(MJ_MINVAL, 1e-3 * r)


@wp.func
def _pair_r_ref(r1: float, r2: float) -> float:
  r = wp.min(r1, r2) if (r1 > 0.0 and r2 > 0.0) else wp.max(r1, r2)
  return r if r >= MJ_MINVAL else 1.0


@wp.func
def _min_tangent_half_width(
  # Model:
  geom_type: wp.array[int],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  # Data in:
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  g: int,
  n_world: wp.vec3,
) -> float:
  """Exact min half-width of geom g's local AABB projected onto the plane orthogonal to n_world."""
  if geom_type[g] == GeomType.PLANE:
    return MJ_MAXVAL
  rot = quat_to_mat(geom_xquat_in[worldid, g])
  n = wp.transpose(rot) * n_world
  h = geom_aabb[worldid % geom_aabb.shape[0], g, 1]
  rb = geom_rbound[worldid % geom_rbound.shape[0], g]
  wmin = rb if rb > MJ_MINVAL else MJ_MAXVAL
  l0 = wp.sqrt(n[1] * n[1] + n[2] * n[2])
  if l0 > 1e-4:
    wmin = wp.min(wmin, (wp.abs(n[2]) * h[1] + wp.abs(n[1]) * h[2]) / l0)
  l1 = wp.sqrt(n[2] * n[2] + n[0] * n[0])
  if l1 > 1e-4:
    wmin = wp.min(wmin, (wp.abs(n[0]) * h[2] + wp.abs(n[2]) * h[0]) / l1)
  l2 = wp.sqrt(n[0] * n[0] + n[1] * n[1])
  if l2 > 1e-4:
    wmin = wp.min(wmin, (wp.abs(n[1]) * h[0] + wp.abs(n[0]) * h[1]) / l2)
  return wmin


@wp.func
def _init_sdf_geom(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  mesh_bvhadr: wp.array[int],
  mesh_octadr: wp.array[int],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  geom_plugin_index: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  g: int,
) -> SdfGeom:
  sg = SdfGeom()
  sg.g = g
  sg.geom_type = geom_type[g]
  sg.pos = geom_xpos_in[worldid, g]
  sg.rot = quat_to_mat(geom_xquat_in[worldid, g])
  aabb_id = worldid % geom_aabb.shape[0]
  sg.aabb_center = geom_aabb[aabb_id, g, 0]
  sg.aabb_half = geom_aabb[aabb_id, g, 1]
  sg.rbound = geom_rbound[worldid % geom_rbound.shape[0], g]

  gsize = geom_size[worldid % geom_size.shape[0], g]
  attr = vec_pluginattr()
  attr[0] = gsize[0]
  attr[1] = gsize[1]
  attr[2] = gsize[2]
  sg.attr = attr
  sg.plugin_id = -1

  if sg.geom_type == GeomType.SDF or sg.geom_type == GeomType.MESH:
    meshid = geom_dataid[worldid % geom_dataid.shape[0], g]
  else:
    meshid = -1
  sg.meshid = meshid
  sg.octadr = mesh_octadr[meshid] if meshid >= 0 else -1
  sg.bvhadr = mesh_bvhadr[meshid] if meshid >= 0 else -1

  if sg.geom_type == GeomType.SDF:
    inst = geom_plugin_index[g]
    if inst != -1:
      sg.plugin_id = plugin[inst]
      sg.attr = plugin_attr[inst]

  return sg


@wp.func
def _sdf_geom_dist_non_oct(sg: SdfGeom, p: wp.vec3) -> float:
  sz = wp.vec3(sg.attr[0], sg.attr[1], sg.attr[2])
  if sg.geom_type == GeomType.SDF:
    return user_sdf(p, sg.attr, sg.plugin_id)
  elif sg.geom_type == GeomType.PLANE:
    return p[2]
  elif sg.geom_type == GeomType.SPHERE:
    return sphere(p, sz)
  elif sg.geom_type == GeomType.CAPSULE:
    return capsule(p, sz)
  elif sg.geom_type == GeomType.CYLINDER:
    return cylinder(p, sz)
  elif sg.geom_type == GeomType.BOX:
    return box(p, sz)
  elif sg.geom_type == GeomType.ELLIPSOID:
    return ellipsoid(p, sz)
  return 0.0


@wp.func
def _sdf_geom_grad_non_oct(sg: SdfGeom, p: wp.vec3) -> wp.vec3:
  sz = wp.vec3(sg.attr[0], sg.attr[1], sg.attr[2])
  if sg.geom_type == GeomType.SDF:
    return user_sdf_grad(p, sg.attr, sg.plugin_id)
  elif sg.geom_type == GeomType.PLANE:
    return wp.vec3(0.0, 0.0, 1.0)
  elif sg.geom_type == GeomType.SPHERE:
    return grad_sphere(p)
  elif sg.geom_type == GeomType.CAPSULE:
    return grad_capsule(p, sz)
  elif sg.geom_type == GeomType.CYLINDER:
    return grad_cylinder(p, sz)
  elif sg.geom_type == GeomType.BOX:
    return grad_box(p, sz)
  elif sg.geom_type == GeomType.ELLIPSOID:
    return grad_ellipsoid(p, sz)
  return wp.vec3(0.0)


@wp.func
def _is_oct_geom(sg: SdfGeom) -> bool:
  return (sg.geom_type == GeomType.SDF and sg.plugin_id == -1) or (sg.geom_type == GeomType.MESH and sg.octadr >= 0)


@wp.func
def _sdf_geom_dist(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  sg: SdfGeom,
  p: wp.vec3,
) -> float:
  if _is_oct_geom(sg):
    return _oct_distance(oct_child, oct_aabb, oct_coeff, p, sg.octadr)
  return _sdf_geom_dist_non_oct(sg, p)


@wp.func
def _init_box_cull(src: SdfGeom, dst: SdfGeom, pad: float, active_override: int) -> BoxCull:
  c = BoxCull()
  c.rot = wp.transpose(dst.rot) * src.rot
  c.trans = wp.transpose(dst.rot) * (src.pos - dst.pos)
  if active_override == 0:
    c.active = 0
    return c
  if dst.geom_type == GeomType.PLANE:
    c.active = 2
    c.dmax = wp.vec3(0.0, 0.0, pad)
    return c
  c.active = 1
  hd = dst.aabb_half + wp.vec3(pad)
  c.dmin = dst.aabb_center - hd
  c.dmax = dst.aabb_center + hd
  cs = wp.transpose(c.rot) * (dst.aabb_center - c.trans)
  hs = wp.vec3(
    wp.abs(c.rot[0, 0]) * hd[0] + wp.abs(c.rot[1, 0]) * hd[1] + wp.abs(c.rot[2, 0]) * hd[2],
    wp.abs(c.rot[0, 1]) * hd[0] + wp.abs(c.rot[1, 1]) * hd[1] + wp.abs(c.rot[2, 1]) * hd[2],
    wp.abs(c.rot[0, 2]) * hd[0] + wp.abs(c.rot[1, 2]) * hd[1] + wp.abs(c.rot[2, 2]) * hd[2],
  )
  c.smin = cs - hs
  c.smax = cs + hs
  return c


@wp.func
def _box_cull_overlaps(c: BoxCull, box_center: wp.vec3, box_half: wp.vec3) -> bool:
  if c.active == 0:
    return True
  if c.active == 2:
    z_min = (c.rot[2, 0] * box_center[0] + c.rot[2, 1] * box_center[1] + c.rot[2, 2] * box_center[2] + c.trans[2]) - (
      wp.abs(c.rot[2, 0]) * box_half[0] + wp.abs(c.rot[2, 1]) * box_half[1] + wp.abs(c.rot[2, 2]) * box_half[2]
    )
    return z_min <= c.dmax[2]
  if (
    box_center[0] + box_half[0] < c.smin[0]
    or box_center[0] - box_half[0] > c.smax[0]
    or box_center[1] + box_half[1] < c.smin[1]
    or box_center[1] - box_half[1] > c.smax[1]
    or box_center[2] + box_half[2] < c.smin[2]
    or box_center[2] - box_half[2] > c.smax[2]
  ):
    return False
  cd = c.rot * box_center + c.trans
  hd = wp.vec3(
    wp.abs(c.rot[0, 0]) * box_half[0] + wp.abs(c.rot[0, 1]) * box_half[1] + wp.abs(c.rot[0, 2]) * box_half[2],
    wp.abs(c.rot[1, 0]) * box_half[0] + wp.abs(c.rot[1, 1]) * box_half[1] + wp.abs(c.rot[1, 2]) * box_half[2],
    wp.abs(c.rot[2, 0]) * box_half[0] + wp.abs(c.rot[2, 1]) * box_half[1] + wp.abs(c.rot[2, 2]) * box_half[2],
  )
  return not (
    cd[0] + hd[0] < c.dmin[0]
    or cd[0] - hd[0] > c.dmax[0]
    or cd[1] + hd[1] < c.dmin[1]
    or cd[1] - hd[1] > c.dmax[1]
    or cd[2] + hd[2] < c.dmin[2]
    or cd[2] - hd[2] > c.dmax[2]
  )


@wp.func
def _closest_point_triangle(p: wp.vec3, a: wp.vec3, b: wp.vec3, c: wp.vec3) -> Tuple[wp.vec3, int]:
  """Closest point on triangle (a, b, c) to p (Ericson RTCD 5.1.5).

  Returns (closest_point, feature) where feature is 0=face, 1..3=edge, 4..6=vertex.
  """
  ab = b - a
  ac = c - a
  ap = p - a
  d1 = wp.dot(ab, ap)
  d2 = wp.dot(ac, ap)
  if d1 <= 0.0 and d2 <= 0.0:
    return a, 4

  bp = p - b
  d3 = wp.dot(ab, bp)
  d4 = wp.dot(ac, bp)
  if d3 >= 0.0 and d4 <= d3:
    return b, 5

  vc = d1 * d4 - d3 * d2
  if vc <= 0.0 and d1 >= 0.0 and d3 < 0.0:
    v = d1 / (d1 - d3)
    return a + ab * v, 1

  cp = p - c
  d5 = wp.dot(ab, cp)
  d6 = wp.dot(ac, cp)
  if d6 >= 0.0 and d5 <= d6:
    return c, 6

  vb = d5 * d2 - d1 * d6
  if vb <= 0.0 and d2 >= 0.0 and d6 < 0.0:
    w = d2 / (d2 - d6)
    return a + ac * w, 3

  va = d3 * d6 - d5 * d4
  denom_bc = (d4 - d3) + (d5 - d6)
  if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0 and denom_bc > 0.0:
    w = (d4 - d3) / denom_bc
    return b + (c - b) * w, 2

  sum_v = va + vb + vc
  if sum_v <= 0.0:
    return a, 4
  denom = 1.0 / sum_v
  v = vb * denom
  w = vc * denom
  return a + ab * v + ac * w, 0


@wp.func
def _point_box_dist2(p: wp.vec3, center: wp.vec3, half: wp.vec3) -> float:
  q = wp.max(wp.abs(p - center) - half, wp.vec3(0.0))
  return wp.dot(q, q)


@wp.func
def _mesh_closest_signed_point(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  bvh_nodeid: wp.array[int],
  bvh_aabb: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_faceadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_face: wp.array[wp.vec3i],
  # In:
  meshid: int,
  bvhadr: int,
  p: wp.vec3,
  max_dist: float,
  r_ref: float,
) -> Tuple[int, float, wp.vec3]:
  """Closest signed point on mesh BVH with on-the-fly angle-weighted pseudonormal."""
  if bvhadr < 0:
    return 0, 0.0, wp.vec3(0.0)

  vadr = mesh_vertadr[meshid]
  fadr = mesh_faceadr[meshid]

  md_clamped = wp.min(max_dist, 1.0e9)
  best_d2 = md_clamped * md_clamped
  eps_q = 1e-5 * r_ref
  eps_q2 = eps_q * eps_q
  eps_d2 = 1e-6 * best_d2 + 2.0 * md_clamped * eps_q + eps_q2
  best_q = wp.vec3(0.0)
  best_n = wp.vec3(0.0)
  best_feat = int(-1)
  best_count = int(0)

  stk = _vec_bvh_stack()
  sp = int(0)
  if _point_box_dist2(p, bvh_aabb[bvhadr, 0], bvh_aabb[bvhadr, 1]) <= best_d2 + eps_d2:
    stk[0] = 0
    sp = 1

  while sp > 0:
    sp -= 1
    u = stk[sp]
    if _point_box_dist2(p, bvh_aabb[bvhadr + u, 0], bvh_aabb[bvhadr + u, 1]) > best_d2 + eps_d2:
      continue

    fid = bvh_nodeid[bvhadr + u]
    if fid >= 0:
      f = mesh_face[fadr + fid]
      va = mesh_vert[vadr + f[0]]
      vb = mesh_vert[vadr + f[1]]
      vc = mesh_vert[vadr + f[2]]
      q, feat = _closest_point_triangle(p, va, vb, vc)
      diff = p - q
      d2 = wp.dot(diff, diff)
      if d2 > best_d2 + eps_d2:
        continue

      fn = wp.cross(vb - va, vc - va)
      fn_len = wp.length(fn)
      if fn_len < MJ_MINVAL:
        continue
      fn = fn / fn_len

      # Baerentzen-Aanaes angle weight (corner angle whenever q lies within eps_q of a vertex)
      w = float(1.0)
      dqa = q - va
      dqb = q - vb
      dqc = q - vc
      da2 = wp.dot(dqa, dqa)
      db2 = wp.dot(dqb, dqb)
      dc2 = wp.dot(dqc, dqc)
      v_corner = int(-1)
      if da2 <= eps_q2 and da2 <= db2 and da2 <= dc2:
        v_corner = 0
      elif db2 <= eps_q2 and db2 <= dc2:
        v_corner = 1
      elif dc2 <= eps_q2:
        v_corner = 2
      if v_corner >= 0:
        if v_corner == 0:
          u1 = vb - va
          u2 = vc - va
        elif v_corner == 1:
          u1 = vc - vb
          u2 = va - vb
        else:
          u1 = va - vc
          u2 = vb - vc
        l1 = wp.length(u1)
        l2 = wp.length(u2)
        if l1 >= MJ_MINVAL and l2 >= MJ_MINVAL:
          w = wp.acos(wp.clamp(wp.dot(u1 / l1, u2 / l2), -1.0, 1.0))

      dq = q - best_q
      if best_count > 0 and d2 >= best_d2 - eps_d2 and wp.dot(dq, dq) <= eps_q2:
        best_n += fn * w
        best_count += 1
        if d2 < best_d2:
          best_d2 = d2
          eps_d2 = 1e-6 * best_d2 + 2.0 * wp.sqrt(best_d2) * eps_q + eps_q2
      elif best_count == 0 or d2 < best_d2:
        best_d2 = d2
        eps_d2 = 1e-6 * best_d2 + 2.0 * wp.sqrt(best_d2) * eps_q + eps_q2
        best_q = q
        best_n = fn * w
        best_feat = feat
        best_count = 1
      continue

    c0 = bvh_child[bvhadr + u][0]
    c1 = bvh_child[bvhadr + u][1]
    d0 = _point_box_dist2(p, bvh_aabb[bvhadr + c0, 0], bvh_aabb[bvhadr + c0, 1]) if c0 >= 0 else MJ_MAXVAL
    d1 = _point_box_dist2(p, bvh_aabb[bvhadr + c1, 0], bvh_aabb[bvhadr + c1, 1]) if c1 >= 0 else MJ_MAXVAL
    far_c = c1 if d0 <= d1 else c0
    near_c = c0 if d0 <= d1 else c1
    far_d = d1 if d0 <= d1 else d0
    near_d = d0 if d0 <= d1 else d1
    if far_c >= 0 and far_d <= best_d2 + eps_d2 and sp < _BVH_STACK_CAP - 1:
      stk[sp] = far_c
      sp += 1
    if near_c >= 0 and near_d <= best_d2 + eps_d2 and sp < _BVH_STACK_CAP:
      stk[sp] = near_c
      sp += 1

  n_len = wp.length(best_n)
  if best_count == 0 or n_len < MJ_MINVAL:
    return 0, 0.0, wp.vec3(0.0)
  best_n = best_n / n_len

  diff = p - best_q
  dot = wp.dot(diff, best_n)
  # reject open-sheet boundary overhang (single incident face on edge/vertex with tangential offset)
  if best_count == 1 and best_feat != 0:
    tang = diff - best_n * dot
    if wp.length(tang) > 1e-5 * r_ref:
      return 0, 0.0, wp.vec3(0.0)

  dabs = wp.sqrt(best_d2)
  return 1, (dabs if dot >= 0.0 else -dabs), best_n


@wp.func
def _project_to_surface(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  sg: SdfGeom,
  x_in: wp.vec3,
  have_phi_in: int,
  phi_in: float,
  have_g_in: int,
  g_in: wp.vec3,
  r_ref: float,
  max_step: float,
  max_it: int,
  surface_tol: float,
) -> Tuple[int, wp.vec3, int, wp.vec3]:
  free_grad = _is_oct_geom(sg)
  x = x_in
  phi = phi_in
  g = g_in
  have_g = have_g_in if have_phi_in != 0 else int(0)
  tol = 1e-5 * r_ref

  for it in range(max_it + 1):
    if it > 0 or have_phi_in == 0 or (free_grad and have_g == 0):
      if free_grad:
        grad_lim = MJ_MAXVAL if it < max_it else surface_tol
        phi, g = _oct_dist_grad(oct_child, oct_aabb, oct_coeff, x, sg.octadr, grad_lim)
        have_g = 1
      else:
        phi = _sdf_geom_dist_non_oct(sg, x)
        have_g = 0
      if not _is_valid_num(phi):
        return 0, x, 0, wp.vec3(0.0)
    if it == max_it or wp.abs(phi) <= tol:
      break
    if have_g == 0:
      g = _sdf_geom_grad_non_oct(sg, x)
    if not _is_valid_vec3(g):
      return 0, x, 0, wp.vec3(0.0)
    g2 = wp.dot(g, g)
    if g2 < 1e-12:
      return 0, x, 0, wp.vec3(0.0)
    x = x - g * wp.clamp(phi / g2, -max_step, max_step)

  if wp.abs(phi) > surface_tol:
    return 0, x, 0, wp.vec3(0.0)
  return 1, x, have_g, g


@wp.func
def _query_target_dist_grad(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  bvh_nodeid: wp.array[int],
  bvh_aabb: wp.array2d[wp.vec3],
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  mesh_vertadr: wp.array[int],
  mesh_faceadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_face: wp.array[wp.vec3i],
  # In:
  dst: SdfGeom,
  p_dst: wp.vec3,
  max_dist: float,
  r_ref: float,
) -> Tuple[int, float, wp.vec3]:
  if dst.geom_type == GeomType.MESH and dst.octadr < 0:
    # Back-face penetration guard for non-octree (potentially open single-sided) meshes.
    t_back = 0.25 * r_ref
    ok, dist, g_out = _mesh_closest_signed_point(
      bvh_child,
      bvh_nodeid,
      bvh_aabb,
      mesh_vertadr,
      mesh_faceadr,
      mesh_vert,
      mesh_face,
      dst.meshid,
      dst.bvhadr,
      p_dst,
      max_dist,
      r_ref,
    )
    if ok == 0 or not _is_valid_num(dist) or dist < -t_back:
      return 0, 0.0, wp.vec3(0.0)
    return 1, dist, g_out

  if _is_oct_geom(dst):
    dist, g_out = _oct_dist_grad(oct_child, oct_aabb, oct_coeff, p_dst, dst.octadr, max_dist)
    if not _is_valid_num(dist) or dist > max_dist:
      return 0, 0.0, wp.vec3(0.0)
  else:
    dist = _sdf_geom_dist_non_oct(dst, p_dst)
    if not _is_valid_num(dist) or dist > max_dist:
      return 0, 0.0, wp.vec3(0.0)
    g_out = _sdf_geom_grad_non_oct(dst, p_dst)
  g_len = wp.length(g_out)
  if not _is_valid_vec3(g_out) or g_len < MJ_MINVAL:
    return 0, 0.0, wp.vec3(0.0)
  return 1, dist, g_out / g_len


@wp.func
def _seed_contact_world(
  # In:
  dst: SdfGeom,
  p_dst: wp.vec3,
  g_dst: wp.vec3,
  dist: float,
  side: int,
) -> Tuple[wp.vec3, wp.vec3]:
  if side == 0:
    n_dst = -g_dst
    shift = 0.5 * dist
  else:
    n_dst = g_dst
    shift = -0.5 * dist
  pos_dst = p_dst + n_dst * shift
  return dst.rot * pos_dst + dst.pos, dst.rot * n_dst


@wp.func
def _sensor_faces_dst(dst: SdfGeom, cull: BoxCull, xs: wp.vec3, ns: wp.vec3) -> int:
  """Returns 1 if surface seed (xs, ns) on src faces dst's AABB (or plane) for sensor queries."""
  n_dst = cull.rot * ns
  if dst.geom_type == GeomType.PLANE:
    return 0 if n_dst[2] > 0.25 else 1
  p_dst = cull.rot * xs + cull.trans
  max_dot = (
    wp.dot(n_dst, dst.aabb_center - p_dst)
    + wp.abs(n_dst[0]) * dst.aabb_half[0]
    + wp.abs(n_dst[1]) * dst.aabb_half[1]
    + wp.abs(n_dst[2]) * dst.aabb_half[2]
  )
  return 0 if max_dot < 0.0 else 1


@wp.func
def _enqueue_raw_seed(
  # In:
  sdfid: int,
  side: int,
  x_src: wp.vec3,
  n_src: wp.vec3,
  h_local: float,
  # Out:
  sdf_nseed_out: wp.array[int],
  sdf_seed_xsrc_out: wp.array[wp.vec3],
  sdf_seed_nsrc_out: wp.array[wp.vec3],
  sdf_seed_h_out: wp.array[float],
):
  """Enqueues a prefiltered raw seed into the pair's per-side slice."""
  side_cnt_idx = 2 * sdfid + side
  if sdf_nseed_out[side_cnt_idx] >= _MAX_SEEDS_PER_SIDE:
    return
  local_idx = wp.atomic_add(sdf_nseed_out, side_cnt_idx, 1)  # kernel_analyzer: ignore[atomic]
  if local_idx >= _MAX_SEEDS_PER_SIDE:
    return
  slot = sdfid * _MAX_SDF_SEEDS + side * _MAX_SEEDS_PER_SIDE + local_idx
  sdf_seed_xsrc_out[slot] = x_src
  sdf_seed_nsrc_out[slot] = n_src
  sdf_seed_h_out[slot] = h_local


@wp.func
def _push_raw_seed(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  # In:
  sdfid: int,
  dst: SdfGeom,
  cull: BoxCull,
  x_src: wp.vec3,
  n_src: wp.vec3,
  h_local: float,
  r_ref: float,
  margin: float,
  n_polish: int,
  side: int,
  # Out:
  sdf_nseed_out: wp.array[int],
  sdf_seed_xsrc_out: wp.array[wp.vec3],
  sdf_seed_nsrc_out: wp.array[wp.vec3],
  sdf_seed_h_out: wp.array[float],
):
  """Fast AABB + scalar-SDF prefilter before enqueuing raw seed into per-side slice."""
  side_cnt_idx = 2 * sdfid + side
  if sdf_nseed_out[side_cnt_idx] >= _MAX_SEEDS_PER_SIDE:
    return
  p_dst = cull.rot * x_src + cull.trans
  pad_cand = wp.min(0.15 * h_local, 0.015 * r_ref) if n_polish > 0 else 0.0
  qm = margin + pad_cand if margin < MJ_MAXVAL else MJ_MAXVAL
  if cull.active == 1:
    pad = wp.max(0.0, qm)
    if (
      wp.abs(p_dst[0] - dst.aabb_center[0]) > dst.aabb_half[0] + pad
      or wp.abs(p_dst[1] - dst.aabb_center[1]) > dst.aabb_half[1] + pad
      or wp.abs(p_dst[2] - dst.aabb_center[2]) > dst.aabb_half[2] + pad
    ):
      return
  if dst.geom_type != GeomType.MESH or dst.octadr >= 0:
    d_est = _sdf_geom_dist(oct_child, oct_aabb, oct_coeff, dst, p_dst)
    if not _is_valid_num(d_est) or (qm < MJ_MAXVAL and not (d_est < qm)):
      return

  _enqueue_raw_seed(
    sdfid,
    side,
    x_src,
    n_src,
    h_local,
    sdf_nseed_out,
    sdf_seed_xsrc_out,
    sdf_seed_nsrc_out,
    sdf_seed_h_out,
  )


@wp.func
def _bvh_subtree_sample(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  bvh_nodeid: wp.array[int],
  mesh_vertadr: wp.array[int],
  mesh_faceadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_face: wp.array[wp.vec3i],
  # In:
  meshid: int,
  bvhadr: int,
  node: int,
) -> Tuple[int, wp.vec3, wp.vec3]:
  u = node
  for _ in range(64):
    if u < 0 or bvh_nodeid[bvhadr + u] >= 0:
      break
    c0 = bvh_child[bvhadr + u][0]
    u = c0 if c0 >= 0 else bvh_child[bvhadr + u][1]
  if u < 0:
    return 0, wp.vec3(0.0), wp.vec3(0.0)
  fid = bvh_nodeid[bvhadr + u]
  if fid < 0:
    return 0, wp.vec3(0.0), wp.vec3(0.0)
  vadr = mesh_vertadr[meshid]
  f = mesh_face[mesh_faceadr[meshid] + fid]
  va = mesh_vert[vadr + f[0]]
  vb = mesh_vert[vadr + f[1]]
  vc = mesh_vert[vadr + f[2]]
  fn = wp.cross(vb - va, vc - va)
  fn_len = wp.length(fn)
  if fn_len < MJ_MINVAL:
    return 0, wp.vec3(0.0), wp.vec3(0.0)
  return 1, va, fn / fn_len


@wp.func
def _oct_node_zero_sample(center: wp.vec3, half: wp.vec3, cf: vec8) -> Tuple[int, wp.vec3, wp.vec3]:
  phi0 = 0.125 * (cf[0] + cf[1] + cf[2] + cf[3] + cf[4] + cf[5] + cf[6] + cf[7])
  inv_dx = 0.125 / wp.max(half[0], MJ_MINVAL)
  inv_dy = 0.125 / wp.max(half[1], MJ_MINVAL)
  inv_dz = 0.125 / wp.max(half[2], MJ_MINVAL)
  g = wp.vec3(
    ((cf[1] - cf[0]) + (cf[3] - cf[2]) + (cf[5] - cf[4]) + (cf[7] - cf[6])) * inv_dx,
    ((cf[2] - cf[0]) + (cf[3] - cf[1]) + (cf[6] - cf[4]) + (cf[7] - cf[5])) * inv_dy,
    ((cf[4] - cf[0]) + (cf[5] - cf[1]) + (cf[6] - cf[2]) + (cf[7] - cf[3])) * inv_dz,
  )
  g2 = wp.dot(g, g)
  if g2 < 1e-12:
    return 0, wp.vec3(0.0), wp.vec3(0.0)
  r_node = wp.length(half)
  step = wp.clamp(phi0 / g2, -r_node, r_node)
  x_out = wp.min(wp.max(center - g * step, center - half), center + half)
  return 1, x_out, g / wp.sqrt(g2)


@wp.func
def _oct_node_minmax(cf: vec8) -> Tuple[float, float]:
  cmin = cf[0]
  cmax = cf[0]
  for j in range(1, 8):
    cmin = wp.min(cmin, cf[j])
    cmax = wp.max(cmax, cf[j])
  return cmin, cmax


@wp.func
def _oct_has_child(ch: vec8i) -> bool:
  return ch[0] >= 0


@wp.func
def _primitive_sample(gtype: int, sz: wp.vec3, idx: int) -> Tuple[wp.vec3, wp.vec3]:
  """Deterministic analytic surface sample (x, n) for primitive gtype at sample idx."""
  if gtype == GeomType.SPHERE or gtype == GeomType.ELLIPSOID:
    rx = sz[0]
    ry = sz[1] if gtype == GeomType.ELLIPSOID else sz[0]
    rz = sz[2] if gtype == GeomType.ELLIPSOID else sz[0]
    ga = 2.39996322972865332  # pi * (3 - sqrt(5))
    z = 1.0 - 2.0 * (float(idx) + 0.5) / 64.0
    rxy = wp.sqrt(wp.max(0.0, 1.0 - z * z))
    ang = ga * float(idx)
    d_dir = wp.vec3(rxy * wp.cos(ang), rxy * wp.sin(ang), z)
    x = wp.vec3(rx * d_dir[0], ry * d_dir[1], rz * d_dir[2])
    n = wp.normalize(
      wp.vec3(
        d_dir[0] / wp.max(rx, MJ_MINVAL),
        d_dir[1] / wp.max(ry, MJ_MINVAL),
        d_dir[2] / wp.max(rz, MJ_MINVAL),
      )
    )
    return x, n

  if gtype == GeomType.BOX:
    face = idx // 16
    rem = idx - face * 16
    ii = rem // 4
    jj = rem - ii * 4
    axis = face // 2
    sgn = -1.0 if (face & 1) == 0 else 1.0
    u = -1.0 + 2.0 * float(ii) / 3.0
    v = -1.0 + 2.0 * float(jj) / 3.0
    if axis == 0:
      return wp.vec3(sgn * sz[0], u * sz[1], v * sz[2]), wp.vec3(sgn, 0.0, 0.0)
    elif axis == 1:
      return wp.vec3(v * sz[0], sgn * sz[1], u * sz[2]), wp.vec3(0.0, sgn, 0.0)
    return wp.vec3(u * sz[0], v * sz[1], sgn * sz[2]), wp.vec3(0.0, 0.0, sgn)

  # CAPSULE or CYLINDER
  r = sz[0]
  hl = sz[1]
  is_cap = gtype == GeomType.CAPSULE
  s45 = 0.7071067811865475
  if idx < 60:
    iz = idx // 12
    k = idx - iz * 12
    z = -hl + 2.0 * hl * float(iz) / 4.0
    th = wp.static(2.0 * wp.pi / 12.0) * float(k)
    n = wp.vec3(wp.cos(th), wp.sin(th), 0.0)
    return wp.vec3(r * n[0], r * n[1], z), n
  cap_i = idx - 60
  sgn = -1.0 if cap_i < 13 else 1.0
  rem = cap_i if cap_i < 13 else cap_i - 13
  if rem == 0:
    return wp.vec3(0.0, 0.0, sgn * (hl + (r if is_cap else 0.0))), wp.vec3(0.0, 0.0, sgn)
  k = rem - 1
  th = wp.static(2.0 * wp.pi / 12.0) * float(k)
  ct = wp.cos(th)
  st = wp.sin(th)
  if is_cap:
    n = wp.vec3(s45 * ct, s45 * st, sgn * s45)
    return wp.vec3(r * n[0], r * n[1], sgn * hl + r * n[2]), n
  return wp.vec3(r * ct, r * st, sgn * hl), wp.vec3(0.0, 0.0, sgn)


@wp.func
def _fps_next_pick(
  # In:
  seed_base: int,
  n0: int,
  n_items: int,
  cand_start: int,
  use_cand: int,
  r_merge2: float,
  first_pick: int,
  sdf_cand_idx_in: wp.array[int],
  sdf_seed_pos_in: wp.array[wp.vec3],
  sdf_seed_normal_in: wp.array[wp.vec3],
  sdf_seed_dist_in: wp.array[float],
  # Out:
  sdf_seed_mind2_out: wp.array[float],
) -> int:
  """Zero-stack greedy FPS pick with deepest-in-cluster promotion and deterministic tie-breaking."""
  best_idx = int(-1)
  best_d = float(MJ_MAXVAL)
  best_md2 = float(-1.0)
  best_p = wp.vec3(MJ_MAXVAL)

  for j in range(n_items):
    if use_cand == 0:
      k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
    else:
      k = sdf_cand_idx_in[cand_start + j]
    md2 = sdf_seed_mind2_out[k]
    if md2 >= 0.0:
      d = sdf_seed_dist_in[k]
      p = sdf_seed_pos_in[k]
      if first_pick != 0:
        if best_idx < 0 or d < best_d or (d == best_d and _vec3_less(p, best_p)):
          best_idx = k
          best_d = d
          best_p = p
      else:
        if best_idx < 0 or md2 > best_md2 or (md2 == best_md2 and (d < best_d or (d == best_d and _vec3_less(p, best_p)))):
          best_idx = k
          best_md2 = md2
          best_d = d
          best_p = p

  if best_idx < 0:
    return -1

  # promote deepest unmerged neighbor within r_merge and aligned normal around fixed anchor
  pick_p = sdf_seed_pos_in[best_idx]
  pick_n = sdf_seed_normal_in[best_idx]
  pick_d = sdf_seed_dist_in[best_idx]
  anchor_p = pick_p
  anchor_n = pick_n
  if first_pick == 0:
    for j in range(n_items):
      if use_cand == 0:
        k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
      else:
        k = sdf_cand_idx_in[cand_start + j]
      if sdf_seed_mind2_out[k] >= 0.0:
        p = sdf_seed_pos_in[k]
        dp = p - anchor_p
        if wp.dot(dp, dp) <= r_merge2 and wp.dot(sdf_seed_normal_in[k], anchor_n) >= 0.90:
          d = sdf_seed_dist_in[k]
          if d < pick_d or (d == pick_d and _vec3_less(p, pick_p)):
            best_idx = k
            pick_p = p
            pick_n = sdf_seed_normal_in[k]
            pick_d = d

  # mark selected slot + merged cluster eliminated, and update min_d2 for survivors
  sdf_seed_mind2_out[best_idx] = -1.0
  for j in range(n_items):
    if use_cand == 0:
      k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
    else:
      k = sdf_cand_idx_in[cand_start + j]
    md2 = sdf_seed_mind2_out[k]
    if md2 >= 0.0:
      dp = sdf_seed_pos_in[k] - pick_p
      d2 = wp.dot(dp, dp)
      if d2 <= r_merge2 and wp.dot(sdf_seed_normal_in[k], pick_n) >= 0.90:
        sdf_seed_mind2_out[k] = -1.0
      elif d2 < md2:
        sdf_seed_mind2_out[k] = d2

  return best_idx


@wp.kernel
def _sdf_candidates(
  # Model:
  geom_type: wp.array[int],
  # Data in:
  naconmax_in: int,
  ncollision_in: wp.array[int],
  # In:
  max_sdf_pairs_in: int,
  collision_pair_in: wp.array[wp.vec2i],
  collision_worldid_in: wp.array[int],
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  nsdf_out: wp.array[int],
  sdf_collisionid_out: wp.array[int],
  sdf_nseed_out: wp.array[int],
  sdf_ncand_out: wp.array[int],
):
  """Lists the collision candidates that involve an SDF geom."""
  collisionid = wp.tid()
  if collisionid >= wp.min(ncollision_in[0], naconmax_in):
    return
  geoms = collision_pair_in[collisionid]
  if geom_type[geoms[1]] == GeomType.SDF and geom_type[geoms[0]] != GeomType.HFIELD:
    sdfid = wp.atomic_add(nsdf_out, 0, 1)  # kernel_analyzer: ignore[atomic]
    if sdfid >= max_sdf_pairs_in:
      if warn_overflow:
        wp.printf(
          "SDF narrowphase pair overflow (%u pair pool exhausted) - please increase naconmax (currently %u)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
          max_sdf_pairs_in,
          naconmax_in,
        )
      wid = collision_worldid_in[collisionid]
      wp.atomic_or(overflow_out, wid, int(OverflowType.NARROWPHASE.value))  # kernel_analyzer: ignore[atomic]
      return
    sdf_collisionid_out[sdfid] = collisionid
    sdf_nseed_out[2 * sdfid] = 0
    sdf_nseed_out[2 * sdfid + 1] = 0
    sdf_ncand_out[sdfid] = 0


@wp.func
def _prim_geom_dist(sg: SdfGeom, p: wp.vec3) -> float:
  sz = wp.vec3(sg.attr[0], sg.attr[1], sg.attr[2])
  if sg.geom_type == GeomType.PLANE:
    return p[2]
  elif sg.geom_type == GeomType.SPHERE:
    return sphere(p, sz)
  elif sg.geom_type == GeomType.CAPSULE:
    return capsule(p, sz)
  elif sg.geom_type == GeomType.CYLINDER:
    return cylinder(p, sz)
  elif sg.geom_type == GeomType.BOX:
    return box(p, sz)
  elif sg.geom_type == GeomType.ELLIPSOID:
    return ellipsoid(p, sz)
  return -MJ_MAXVAL


@wp.kernel
def _sdf_seed_oct_prim(
  # Model:
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  mesh_bvhadr: wp.array[int],
  mesh_octadr: wp.array[int],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  geom_plugin_index: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  collision_pair_in: wp.array[wp.vec2i],
  collision_pairid_in: wp.array[wp.vec2i],
  collision_worldid_in: wp.array[int],
  nsdf_in: wp.array[int],
  sdf_collisionid_in: wp.array[int],
  n_polish: int,
  sensor_pass: int,
  deterministic: int,
  # Out:
  sdf_nseed_out: wp.array[int],
  sdf_seed_xsrc_out: wp.array[wp.vec3],
  sdf_seed_nsrc_out: wp.array[wp.vec3],
  sdf_seed_h_out: wp.array[float],
):
  """Phase 1a (stackless): 64-way parallel octree-SDF and analytic-primitive surface seeding."""
  sdfid, tid = wp.tid()
  if sdfid >= nsdf_in[0]:
    return

  side = tid // _SEED_LANES_PER_SIDE
  lane = tid - side * _SEED_LANES_PER_SIDE

  contact_tid = sdf_collisionid_in[sdfid]
  if contact_tid < 0:
    return
  geoms = collision_pair_in[contact_tid]
  src_g = geoms[0] if side == 0 else geoms[1]
  src_type = geom_type[src_g]
  if src_type == GeomType.MESH or src_type == GeomType.PLANE:
    return
  if src_type == GeomType.SDF and geom_plugin_index[src_g] != -1:
    return

  pairid = collision_pairid_in[contact_tid]
  if sensor_pass == 0:
    if pairid[0] < -1:
      return
  elif pairid[1] < 0:
    return

  worldid = collision_worldid_in[contact_tid]
  detect_margin = float(MJ_MAXVAL)
  if sensor_pass == 0:
    margin, gap = contact_margin_gap(geom_margin, geom_gap, pair_margin, pair_gap, geoms, pairid[0], worldid)
    detect_margin = margin + gap

  sg1 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[0],
  )
  sg2 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[1],
  )

  if sensor_pass == 0:
    pair_cull = _init_box_cull(sg2, sg1, wp.max(0.0, detect_margin), 1)
    if not _box_cull_overlaps(pair_cull, sg2.aabb_center, sg2.aabb_half):
      return

  src = sg1 if side == 0 else sg2
  dst = sg2 if side == 0 else sg1
  r_ref = _pair_r_ref(sg1.rbound, sg2.rbound)
  max_pad = 0.015 * r_ref if n_polish > 0 else 0.0
  aabb_pad = (wp.max(0.0, detect_margin) + max_pad) if sensor_pass == 0 else 0.0
  cull = _init_box_cull(src, dst, aabb_pad, 0 if sensor_pass != 0 else 1)
  side_cnt_idx = 2 * sdfid + side

  # path B: analytic primitive source
  if src.geom_type != GeomType.SDF:
    npts = int(0)
    if src.geom_type == GeomType.SPHERE or src.geom_type == GeomType.ELLIPSOID:
      npts = 64
    elif src.geom_type == GeomType.BOX:
      npts = 96
    elif src.geom_type == GeomType.CAPSULE or src.geom_type == GeomType.CYLINDER:
      npts = 86
    if npts == 0:
      return
    sz = wp.vec3(src.attr[0], src.attr[1], src.attr[2])
    h_est = 0.25 * r_ref
    for idx in range(lane, npts, _SEED_LANES_PER_SIDE):
      xs, ns = _primitive_sample(src.geom_type, sz, idx)
      if sensor_pass != 0 and _sensor_faces_dst(dst, cull, xs, ns) == 0:
        continue
      _push_raw_seed(
        oct_child,
        oct_aabb,
        oct_coeff,
        sdfid,
        dst,
        cull,
        xs,
        ns,
        h_est,
        r_ref,
        detect_margin,
        n_polish,
        side,
        sdf_nseed_out,
        sdf_seed_xsrc_out,
        sdf_seed_nsrc_out,
        sdf_seed_h_out,
      )
    return

  # path C: stackless mesh-octree SDF (2-level split across 32 lanes, nested loops up to depth 4)
  octadr = src.octadr
  if octadr < 0:
    return
  if not _box_cull_overlaps(cull, oct_aabb[octadr, 0], oct_aabb[octadr, 1]):
    return

  ch0 = oct_child[octadr]
  u2_a = int(-1)
  u2_b = int(-1)
  is_leaf_top = int(0)
  if not _oct_has_child(ch0):
    if lane == 0:
      u2_a = 0
      is_leaf_top = 1
  else:
    c1_idx = lane & 7
    g_lane = lane >> 3
    u1 = ch0[c1_idx]
    if u1 >= 0 and _box_cull_overlaps(cull, oct_aabb[octadr + u1, 0], oct_aabb[octadr + u1, 1]):
      ch1 = oct_child[octadr + u1]
      if not _oct_has_child(ch1):
        if g_lane == 0:
          u2_a = u1
          is_leaf_top = 1
      else:
        u2_a = ch1[2 * g_lane]
        u2_b = ch1[2 * g_lane + 1]

  dst_is_prim = int(1) if (dst.geom_type != GeomType.MESH and dst.geom_type != GeomType.SDF) else int(0)
  for g_i in range(2):
    u2 = u2_a if g_i == 0 else u2_b
    if u2 < 0 or sdf_nseed_out[side_cnt_idx] >= _MAX_SEEDS_PER_SIDE:
      continue
    bc2 = oct_aabb[octadr + u2, 0]
    bh2 = oct_aabb[octadr + u2, 1]
    if not _box_cull_overlaps(cull, bc2, bh2):
      continue
    cf2 = oct_coeff[octadr + u2]
    cmin2, cmax2 = _oct_node_minmax(cf2)
    rn2 = wp.length(bh2)
    if cmin2 > rn2 or cmax2 < -rn2:
      continue
    if sensor_pass == 0 and dst_is_prim != 0 and is_leaf_top == 0:
      d_c2 = _prim_geom_dist(dst, cull.rot * bc2 + cull.trans)
      if d_c2 > detect_margin + 1.25 * rn2 + max_pad:
        continue
    ch2 = oct_child[octadr + u2]
    leaf2 = int(1) if (is_leaf_top != 0 or not _oct_has_child(ch2)) else int(0)
    n3 = int(1) if leaf2 != 0 else int(8)
    for j3 in range(n3):
      if sdf_nseed_out[side_cnt_idx] >= _MAX_SEEDS_PER_SIDE:
        break
      u3 = u2 if leaf2 != 0 else ch2[j3]
      if u3 < 0:
        continue
      ch3 = ch2
      leaf3 = int(1)
      if leaf2 == 0:
        bc3 = oct_aabb[octadr + u3, 0]
        bh3 = oct_aabb[octadr + u3, 1]
        if not _box_cull_overlaps(cull, bc3, bh3):
          continue
        cf3 = oct_coeff[octadr + u3]
        cmin3, cmax3 = _oct_node_minmax(cf3)
        rn3 = wp.length(bh3)
        if cmin3 > rn3 or cmax3 < -rn3:
          continue
        if sensor_pass == 0 and dst_is_prim != 0:
          d_c3 = _prim_geom_dist(dst, cull.rot * bc3 + cull.trans)
          if d_c3 > detect_margin + 1.25 * rn3 + max_pad:
            continue
        ch3 = oct_child[octadr + u3]
        coarse_cut = deterministic == 0 and sdf_nseed_out[side_cnt_idx] >= _OCT_COARSE_CUT
        leaf3 = int(1) if (not _oct_has_child(ch3) or coarse_cut) else int(0)
      n4 = int(1) if leaf3 != 0 else int(8)
      for j4 in range(n4):
        if sdf_nseed_out[side_cnt_idx] >= _MAX_SEEDS_PER_SIDE:
          break
        u4 = u3 if leaf3 != 0 else ch3[j4]
        if u4 < 0:
          continue
        bc4 = oct_aabb[octadr + u4, 0]
        bh4 = oct_aabb[octadr + u4, 1]
        if leaf3 == 0 and not _box_cull_overlaps(cull, bc4, bh4):
          continue
        cf4 = oct_coeff[octadr + u4]
        cmin4, cmax4 = _oct_node_minmax(cf4)
        if cmin4 <= 0.0 and cmax4 >= 0.0:
          ok_s, xs, ns = _oct_node_zero_sample(bc4, bh4, cf4)
          if ok_s != 0 and (sensor_pass == 0 or _sensor_faces_dst(dst, cull, xs, ns) != 0):
            h_node = 2.0 * wp.max(bh4)
            _push_raw_seed(
              oct_child,
              oct_aabb,
              oct_coeff,
              sdfid,
              dst,
              cull,
              xs,
              ns,
              h_node,
              r_ref,
              detect_margin,
              n_polish,
              side,
              sdf_nseed_out,
              sdf_seed_xsrc_out,
              sdf_seed_nsrc_out,
              sdf_seed_h_out,
            )


@wp.kernel
def _sdf_seed_bvh(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  bvh_nodeid: wp.array[int],
  bvh_aabb: wp.array2d[wp.vec3],
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  mesh_vertadr: wp.array[int],
  mesh_faceadr: wp.array[int],
  mesh_bvhadr: wp.array[int],
  mesh_octadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_face: wp.array[wp.vec3i],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  geom_plugin_index: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  collision_pair_in: wp.array[wp.vec2i],
  collision_pairid_in: wp.array[wp.vec2i],
  collision_worldid_in: wp.array[int],
  nsdf_in: wp.array[int],
  sdf_collisionid_in: wp.array[int],
  n_polish: int,
  sensor_pass: int,
  # Out:
  sdf_nseed_out: wp.array[int],
  sdf_seed_xsrc_out: wp.array[wp.vec3],
  sdf_seed_nsrc_out: wp.array[wp.vec3],
  sdf_seed_h_out: wp.array[float],
):
  """Phase 1a (BVH): 64-way parallel non-SDF mesh BVH and plugin-SDF MC-mesh BVH seeding."""
  sdfid, tid = wp.tid()
  if sdfid >= nsdf_in[0]:
    return

  side = tid // _SEED_LANES_PER_SIDE
  lane = tid - side * _SEED_LANES_PER_SIDE

  contact_tid = sdf_collisionid_in[sdfid]
  if contact_tid < 0:
    return
  geoms = collision_pair_in[contact_tid]
  src_g = geoms[0] if side == 0 else geoms[1]
  src_type = geom_type[src_g]
  is_mesh = int(1) if src_type == GeomType.MESH else int(0)
  is_plugin_sdf = int(1) if (src_type == GeomType.SDF and geom_plugin_index[src_g] != -1) else int(0)
  if is_mesh == 0 and is_plugin_sdf == 0:
    return

  pairid = collision_pairid_in[contact_tid]
  if sensor_pass == 0:
    if pairid[0] < -1:
      return
  elif pairid[1] < 0:
    return

  worldid = collision_worldid_in[contact_tid]
  detect_margin = float(MJ_MAXVAL)
  if sensor_pass == 0:
    margin, gap = contact_margin_gap(geom_margin, geom_gap, pair_margin, pair_gap, geoms, pairid[0], worldid)
    detect_margin = margin + gap

  sg1 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[0],
  )
  sg2 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[1],
  )

  if sensor_pass == 0:
    pair_cull = _init_box_cull(sg2, sg1, wp.max(0.0, detect_margin), 1)
    if not _box_cull_overlaps(pair_cull, sg2.aabb_center, sg2.aabb_half):
      return

  src = sg1 if side == 0 else sg2
  dst = sg2 if side == 0 else sg1
  bvhadr = src.bvhadr
  if bvhadr < 0:
    return

  r_ref = _pair_r_ref(sg1.rbound, sg2.rbound)
  h_target = r_ref / 12.0
  max_pad = 0.015 * r_ref if n_polish > 0 else 0.0
  aabb_pad = (wp.max(0.0, detect_margin) + (0.0 if is_mesh != 0 else max_pad)) if sensor_pass == 0 else 0.0
  cull = _init_box_cull(src, dst, aabb_pad, 0 if sensor_pass != 0 else 1)
  side_cnt_idx = 2 * sdfid + side

  # 5-level binary BVH split across 32 lanes (shared between mesh BVH and plugin MC-mesh BVH)
  u = int(0)
  active = int(1)
  for lvl in range(5):
    bc = bvh_aabb[bvhadr + u, 0]
    bh = bvh_aabb[bvhadr + u, 1]
    if not _box_cull_overlaps(cull, bc, bh):
      active = 0
      break
    c0 = bvh_child[bvhadr + u][0]
    c1 = bvh_child[bvhadr + u][1]
    stop = bvh_nodeid[bvhadr + u] >= 0 or (is_plugin_sdf != 0 and ((c0 < 0 and c1 < 0) or 2.0 * wp.max(bh) <= h_target))
    if stop:
      if (lane >> lvl) != 0:
        active = 0
      break
    nxt = c0 if ((lane >> lvl) & 1) == 0 else c1
    if nxt < 0:
      active = 0
      break
    u = nxt
  if active == 0:
    return

  vadr = mesh_vertadr[src.meshid]
  fadr = mesh_faceadr[src.meshid]
  stk = _vec_bvh_stack()
  stk[0] = u
  sp = int(1)
  while sp > 0 and sdf_nseed_out[side_cnt_idx] < _MAX_SEEDS_PER_SIDE:
    sp -= 1
    cur = stk[sp]
    bc = bvh_aabb[bvhadr + cur, 0]
    bh = bvh_aabb[bvhadr + cur, 1]
    if not _box_cull_overlaps(cull, bc, bh):
      continue
    fid = bvh_nodeid[bvhadr + cur]
    c0 = bvh_child[bvhadr + cur][0]
    c1 = bvh_child[bvhadr + cur][1]

    if is_mesh != 0 and fid >= 0:
      f = mesh_face[fadr + fid]
      va = mesh_vert[vadr + f[0]]
      vb = mesh_vert[vadr + f[1]]
      vc = mesh_vert[vadr + f[2]]
      fn = wp.cross(vb - va, vc - va)
      fn_len = wp.length(fn)
      if fn_len < MJ_MINVAL:
        continue
      fn = fn / fn_len
      cen = (va + vb + vc) * (1.0 / 3.0)
      if sensor_pass != 0 and _sensor_faces_dst(dst, cull, cen, fn) == 0:
        continue
      # pick deepest of centroid + 3 vertices (centroid first avoids shared-vertex ties)
      best_d = MJ_MAXVAL if sensor_pass != 0 else detect_margin
      best_pt = cen
      found = int(0)
      pad_m = wp.max(0.0, detect_margin) if sensor_pass == 0 else 0.0
      for vi in range(4):
        pt = cen if vi == 0 else (va if vi == 1 else (vb if vi == 2 else vc))
        p_dst = cull.rot * pt + cull.trans
        if cull.active == 1:
          if (
            wp.abs(p_dst[0] - dst.aabb_center[0]) > dst.aabb_half[0] + pad_m
            or wp.abs(p_dst[1] - dst.aabb_center[1]) > dst.aabb_half[1] + pad_m
            or wp.abs(p_dst[2] - dst.aabb_center[2]) > dst.aabb_half[2] + pad_m
          ):
            continue
        d_est = _sdf_geom_dist(oct_child, oct_aabb, oct_coeff, dst, p_dst)
        if _is_valid_num(d_est) and d_est < best_d:
          best_d = d_est
          best_pt = pt
          found = 1
      if found != 0:
        _enqueue_raw_seed(
          sdfid,
          side,
          best_pt,
          fn,
          0.0,
          sdf_nseed_out,
          sdf_seed_xsrc_out,
          sdf_seed_nsrc_out,
          sdf_seed_h_out,
        )
      continue

    if is_plugin_sdf != 0 and (fid >= 0 or (c0 < 0 and c1 < 0) or 2.0 * wp.max(bh) <= h_target):
      ok_b, xs, ns = _bvh_subtree_sample(
        bvh_child,
        bvh_nodeid,
        mesh_vertadr,
        mesh_faceadr,
        mesh_vert,
        mesh_face,
        src.meshid,
        bvhadr,
        cur,
      )
      if ok_b != 0 and (sensor_pass == 0 or _sensor_faces_dst(dst, cull, xs, ns) != 0):
        h_eff = wp.max(2.0 * wp.max(bh), 0.5 * h_target)
        _push_raw_seed(
          oct_child,
          oct_aabb,
          oct_coeff,
          sdfid,
          dst,
          cull,
          xs,
          ns,
          h_eff,
          r_ref,
          detect_margin,
          n_polish,
          side,
          sdf_nseed_out,
          sdf_seed_xsrc_out,
          sdf_seed_nsrc_out,
          sdf_seed_h_out,
        )
      continue

    if c0 >= 0 and sp < _BVH_STACK_CAP:
      stk[sp] = c0
      sp += 1
    if c1 >= 0 and sp < _BVH_STACK_CAP:
      stk[sp] = c1
      sp += 1


@wp.kernel
def _sdf_seed_eval(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  bvh_nodeid: wp.array[int],
  bvh_aabb: wp.array2d[wp.vec3],
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  mesh_vertadr: wp.array[int],
  mesh_faceadr: wp.array[int],
  mesh_bvhadr: wp.array[int],
  mesh_octadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_face: wp.array[wp.vec3i],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  geom_plugin_index: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  collision_pair_in: wp.array[wp.vec2i],
  collision_pairid_in: wp.array[wp.vec2i],
  collision_worldid_in: wp.array[int],
  nsdf_in: wp.array[int],
  sdf_collisionid_in: wp.array[int],
  sdf_nseed_in: wp.array[int],
  sdf_seed_h_in: wp.array[float],
  n_polish: int,
  sensor_pass: int,
  # Out:
  sdf_seed_pos_out: wp.array[wp.vec3],
  sdf_seed_normal_out: wp.array[wp.vec3],
  sdf_seed_dist_out: wp.array[float],
  sdf_seed_xsrc_out: wp.array[wp.vec3],
  sdf_seed_nsrc_out: wp.array[wp.vec3],
):
  """Phase 1b: target query, surface burr snap, and back-face filter (1 thread per seed)."""
  sdfid, local_idx = wp.tid()
  if sdfid >= nsdf_in[0]:
    return
  side = local_idx // _MAX_SEEDS_PER_SIDE
  s_idx = local_idx - side * _MAX_SEEDS_PER_SIDE
  if s_idx >= wp.min(sdf_nseed_in[2 * sdfid + side], _MAX_SEEDS_PER_SIDE):
    return
  slot = sdfid * _MAX_SDF_SEEDS + local_idx

  contact_tid = sdf_collisionid_in[sdfid]
  geoms = collision_pair_in[contact_tid]
  worldid = collision_worldid_in[contact_tid]
  detect_margin = float(MJ_MAXVAL)
  if sensor_pass == 0:
    margin, gap = contact_margin_gap(
      geom_margin, geom_gap, pair_margin, pair_gap, geoms, collision_pairid_in[contact_tid][0], worldid
    )
    detect_margin = margin + gap

  sg1 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[0],
  )
  sg2 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[1],
  )

  src = sg1 if side == 0 else sg2
  dst = sg2 if side == 0 else sg1
  dst_is_bvh_mesh = int(1) if (dst.geom_type == GeomType.MESH and dst.octadr < 0) else int(0)
  r_ref = _pair_r_ref(sg1.rbound, sg2.rbound)
  h_local = sdf_seed_h_in[slot]
  pad_cand = wp.min(0.15 * h_local, 0.015 * r_ref) if (n_polish > 0 and src.geom_type != GeomType.MESH) else 0.0
  qm = MJ_MAXVAL if sensor_pass != 0 else (detect_margin + pad_cand)
  if dst_is_bvh_mesh != 0:
    max_dist = MJ_MAXVAL if sensor_pass != 0 else wp.max(wp.max(0.0, qm), 0.25 * r_ref)
  else:
    max_dist = qm

  rot = wp.transpose(dst.rot) * src.rot
  trans = wp.transpose(dst.rot) * (src.pos - dst.pos)
  x_src = sdf_seed_xsrc_out[slot]
  n_src = sdf_seed_nsrc_out[slot]
  p_dst = rot * x_src + trans
  dist = float(MJ_MAXVAL)
  g_dst = wp.vec3(0.0)

  for snap_pass in range(2):
    ok, dist_q, g_q = _query_target_dist_grad(
      bvh_child,
      bvh_nodeid,
      bvh_aabb,
      oct_child,
      oct_aabb,
      oct_coeff,
      mesh_vertadr,
      mesh_faceadr,
      mesh_vert,
      mesh_face,
      dst,
      p_dst,
      max_dist,
      r_ref,
    )
    if ok == 0 or (sensor_pass == 0 and not (dist_q < qm)):
      sdf_seed_dist_out[slot] = MJ_MAXVAL
      return
    dist = dist_q
    g_dst = g_q
    if snap_pass == 0 and src.geom_type == GeomType.SDF:
      phi_s = float(0.0)
      g_s = wp.vec3(0.0)
      have_gs = int(0)
      if src.plugin_id == -1:
        phi_s, g_s = _oct_dist_grad(oct_child, oct_aabb, oct_coeff, x_src, src.octadr, MJ_MAXVAL)
        have_gs = 1
      else:
        phi_s = _sdf_geom_dist_non_oct(src, x_src)
      if not _is_valid_num(phi_s):
        sdf_seed_dist_out[slot] = MJ_MAXVAL
        return
      if wp.abs(phi_s) > 1e-4 * r_ref:
        max_step = 0.5 * h_local if h_local > MJ_MINVAL else 0.05 * r_ref
        proj_ok, x_proj, have_gp, gs = _project_to_surface(
          oct_child,
          oct_aabb,
          oct_coeff,
          src,
          x_src,
          1,
          phi_s,
          have_gs,
          g_s,
          r_ref,
          max_step,
          3,
          2e-4 * r_ref,
        )
        if proj_ok == 0:
          sdf_seed_dist_out[slot] = MJ_MAXVAL
          return
        x_src = x_proj
        if have_gp == 0:
          gs = _sdf_geom_grad_non_oct(src, x_src)
        gs_len = wp.length(gs)
        if _is_valid_vec3(gs) and gs_len >= MJ_MINVAL:
          n_src = gs / gs_len
        p_dst = rot * x_src + trans
        continue
    break

  # reject back-facing surface pairs (stricter for non-octree meshes to ignore side faces)
  face_lim = -0.25 if dst_is_bvh_mesh != 0 else 0.25
  if wp.dot(rot * n_src, g_dst) >= face_lim:
    sdf_seed_dist_out[slot] = MJ_MAXVAL
    return

  pos_w, normal_w = _seed_contact_world(dst, p_dst, g_dst, dist, side)
  sdf_seed_pos_out[slot] = pos_w
  sdf_seed_normal_out[slot] = normal_w
  sdf_seed_dist_out[slot] = dist
  sdf_seed_xsrc_out[slot] = x_src
  sdf_seed_nsrc_out[slot] = n_src


# TODO(team): evaluate tile-cooperative FPS (for cow.xml GPU perf) and deterministic
# saturated seeding / cand_cap allocation under DeterminismType.CONTACTS.
@wp.kernel
def _sdf_select(
  # Model:
  geom_type: wp.array[int],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  # Data in:
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  collision_pair_in: wp.array[wp.vec2i],
  collision_pairid_in: wp.array[wp.vec2i],
  collision_worldid_in: wp.array[int],
  nsdf_in: wp.array[int],
  sdf_collisionid_in: wp.array[int],
  sdf_nseed_in: wp.array[int],
  sdf_seed_pos_in: wp.array[wp.vec3],
  sdf_seed_normal_in: wp.array[wp.vec3],
  sdf_seed_dist_in: wp.array[float],
  cand_cap: int,
  sensor_pass: int,
  # Out:
  sdf_seed_mind2_out: wp.array[float],
  sdf_total_cand_out: wp.array[int],
  sdf_cand_start_out: wp.array[int],
  sdf_ncand_out: wp.array[int],
  sdf_cand_idx_out: wp.array[int],
  sdf_cand_pair_out: wp.array[int],
):
  """Phase 2a: active-first FPS selection of up to _MAX_SDF_CAND seeds per pair."""
  sdfid = wp.tid()
  if sdfid >= nsdf_in[0]:
    return
  n0 = wp.min(sdf_nseed_in[2 * sdfid], _MAX_SEEDS_PER_SIDE)
  n1 = wp.min(sdf_nseed_in[2 * sdfid + 1], _MAX_SEEDS_PER_SIDE)
  n_total = n0 + n1
  if n_total <= 0:
    sdf_ncand_out[sdfid] = 0
    return
  seed_base = sdfid * _MAX_SDF_SEEDS

  contact_tid = sdf_collisionid_in[sdfid]
  geoms = collision_pair_in[contact_tid]
  worldid = collision_worldid_in[contact_tid]
  detect_margin = float(MJ_MAXVAL)
  if sensor_pass == 0:
    margin, gap = contact_margin_gap(
      geom_margin, geom_gap, pair_margin, pair_gap, geoms, collision_pairid_in[contact_tid][0], worldid
    )
    detect_margin = margin + gap

  rb_id = worldid % geom_rbound.shape[0]
  r1 = geom_rbound[rb_id, geoms[0]]
  r2 = geom_rbound[rb_id, geoms[1]]
  r_ref = _pair_r_ref(r1, r2)
  tol = _contact_tol(r1, r2)
  r_merge = wp.max(tol, 0.03 * r_ref)
  k_max = MJ_MAXCONPAIR

  # pass 1: active seeds (dist < detect_margin) + deepest normal for tangent-width r_merge
  n_act = int(0)
  n_near = int(0)
  best_d = float(MJ_MAXVAL)
  best_p = wp.vec3(MJ_MAXVAL)
  best_n = wp.vec3(0.0)
  has_best = int(0)
  for j in range(n_total):
    k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
    d = sdf_seed_dist_in[k]
    if _is_valid_num(d) and d < MJ_MAXVAL:
      p = sdf_seed_pos_in[k]
      if has_best == 0 or d < best_d or (d == best_d and _vec3_less(p, best_p)):
        best_d = d
        best_p = p
        best_n = sdf_seed_normal_in[k]
        has_best = 1
    if _is_valid_num(d) and d < detect_margin:
      sdf_seed_mind2_out[k] = MJ_MAXVAL
      n_act += 1
    else:
      sdf_seed_mind2_out[k] = -1.0
      if sensor_pass == 0 and _is_valid_num(d) and d < MJ_MAXVAL:
        n_near += 1

  if has_best != 0:
    w_tan = wp.min(
      _min_tangent_half_width(geom_type, geom_aabb, geom_rbound, geom_xquat_in, worldid, geoms[0], best_n),
      _min_tangent_half_width(geom_type, geom_aabb, geom_rbound, geom_xquat_in, worldid, geoms[1], best_n),
    )
    if w_tan < MJ_MAXVAL:
      r_merge = wp.max(tol, wp.min(r_merge, 0.8 * w_tan))
  r_merge2 = r_merge * r_merge

  local_cand = _vec_cand_idx()
  ncand = int(0)
  act_budget = _MAX_SENSOR_CAND if sensor_pass != 0 else wp.min(_MAX_SDF_CAND, k_max + 8)
  if n_act > 0:
    for s in range(act_budget):
      # Sensor pass selects the closest distinct clusters instead of spreading via FPS.
      idx = _fps_next_pick(
        seed_base,
        n0,
        n_total,
        0,
        0,
        r_merge2,
        1 if (s == 0 or sensor_pass != 0) else 0,
        sdf_cand_idx_out,
        sdf_seed_pos_in,
        sdf_seed_normal_in,
        sdf_seed_dist_in,
        sdf_seed_mind2_out,
      )
      if idx < 0:
        break
      local_cand[ncand] = idx
      ncand += 1

  # pass 2: positive-distance near seeds
  near_budget = wp.min(12, wp.min(_MAX_SDF_CAND - ncand, wp.max(0, k_max - ncand + 4)))
  if n_near > 0 and near_budget > 0:
    for j in range(n_total):
      k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
      d = sdf_seed_dist_in[k]
      sdf_seed_mind2_out[k] = MJ_MAXVAL if (_is_valid_num(d) and d >= detect_margin and d < MJ_MAXVAL) else -1.0
    for s in range(near_budget):
      idx = _fps_next_pick(
        seed_base,
        n0,
        n_total,
        0,
        0,
        r_merge2,
        1 if s == 0 else 0,
        sdf_cand_idx_out,
        sdf_seed_pos_in,
        sdf_seed_normal_in,
        sdf_seed_dist_in,
        sdf_seed_mind2_out,
      )
      if idx < 0:
        break
      local_cand[ncand] = idx
      ncand += 1

  if ncand <= 0:
    sdf_ncand_out[sdfid] = 0
    return

  base = wp.atomic_add(sdf_total_cand_out, 0, ncand)  # kernel_analyzer: ignore[atomic]
  n_write = wp.max(0, wp.min(ncand, cand_cap - base))
  sdf_cand_start_out[sdfid] = base
  sdf_ncand_out[sdfid] = ncand if n_write == ncand else -1
  for j in range(n_write):
    sdf_cand_idx_out[base + j] = local_cand[j]
    sdf_cand_pair_out[base + j] = sdfid


@wp.kernel
def _sdf_polish(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  bvh_nodeid: wp.array[int],
  bvh_aabb: wp.array2d[wp.vec3],
  oct_child: wp.array[vec8i],
  oct_aabb: wp.array2d[wp.vec3],
  oct_coeff: wp.array[vec8],
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_aabb: wp.array3d[wp.vec3],
  geom_rbound: wp.array2d[float],
  geom_margin: wp.array2d[float],
  geom_gap: wp.array2d[float],
  mesh_vertadr: wp.array[int],
  mesh_faceadr: wp.array[int],
  mesh_bvhadr: wp.array[int],
  mesh_octadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_face: wp.array[wp.vec3i],
  pair_margin: wp.array2d[float],
  pair_gap: wp.array2d[float],
  plugin: wp.array[int],
  plugin_attr: wp.array[vec_pluginattr],
  geom_plugin_index: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  collision_pair_in: wp.array[wp.vec2i],
  collision_pairid_in: wp.array[wp.vec2i],
  collision_worldid_in: wp.array[int],
  sdf_collisionid_in: wp.array[int],
  sdf_total_cand_in: wp.array[int],
  sdf_cand_idx_in: wp.array[int],
  sdf_cand_pair_in: wp.array[int],
  sdf_seed_xsrc_in: wp.array[wp.vec3],
  sdf_seed_nsrc_in: wp.array[wp.vec3],
  sdf_seed_h_in: wp.array[float],
  n_polish: int,
  cand_cap: int,
  sensor_pass: int,
  # Out:
  sdf_seed_pos_out: wp.array[wp.vec3],
  sdf_seed_normal_out: wp.array[wp.vec3],
  sdf_seed_dist_out: wp.array[float],
):
  """Phase 2b: parallel monotone secant-curvature tangent polish (1 thread per pooled candidate)."""
  cslot = wp.tid()
  if cslot >= wp.min(sdf_total_cand_in[0], cand_cap):
    return

  sdfid = sdf_cand_pair_in[cslot]
  idx = sdf_cand_idx_in[cslot]
  side = (idx - sdfid * _MAX_SDF_SEEDS) // _MAX_SEEDS_PER_SIDE

  contact_tid = sdf_collisionid_in[sdfid]
  geoms = collision_pair_in[contact_tid]
  worldid = collision_worldid_in[contact_tid]
  detect_margin = float(MJ_MAXVAL)
  if sensor_pass == 0:
    margin, gap = contact_margin_gap(
      geom_margin, geom_gap, pair_margin, pair_gap, geoms, collision_pairid_in[contact_tid][0], worldid
    )
    detect_margin = margin + gap

  sg1 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[0],
  )
  sg2 = _init_sdf_geom(
    geom_type,
    geom_dataid,
    geom_size,
    geom_aabb,
    geom_rbound,
    mesh_bvhadr,
    mesh_octadr,
    plugin,
    plugin_attr,
    geom_plugin_index,
    geom_xpos_in,
    geom_xquat_in,
    worldid,
    geoms[1],
  )
  src = sg1 if side == 0 else sg2
  dst = sg2 if side == 0 else sg1
  if src.geom_type == GeomType.MESH:
    return

  dst_is_bvh_mesh = int(1) if (dst.geom_type == GeomType.MESH and dst.octadr < 0) else int(0)
  r_ref = _pair_r_ref(sg1.rbound, sg2.rbound)
  h_local = sdf_seed_h_in[idx]
  h_s = h_local if h_local > MJ_MINVAL else 0.08 * r_ref
  tr_rad = 4.0 * h_s
  tr_rad2 = tr_rad * tr_rad
  if dst_is_bvh_mesh != 0:
    max_dist = MJ_MAXVAL if sensor_pass != 0 else wp.max(wp.max(detect_margin + tr_rad, 0.0), 0.25 * r_ref)
  else:
    max_dist = MJ_MAXVAL
  face_lim = -0.25 if dst_is_bvh_mesh != 0 else 0.25

  rot = wp.transpose(dst.rot) * src.rot
  trans = wp.transpose(dst.rot) * (src.pos - dst.pos)

  x_src0 = sdf_seed_xsrc_in[idx]
  n_src0 = sdf_seed_nsrc_in[idx]
  x_src = x_src0
  n_src = n_src0
  x_dst = rot * x_src + trans

  # reconstruct dst-local unit outward gradient from stored world normal (avoids extra target query)
  dist = sdf_seed_dist_out[idx]
  n_world = sdf_seed_normal_out[idx]
  g_dst = wp.transpose(dst.rot) * (-n_world if side == 0 else n_world)

  have_prev = int(0)
  prev_dir = wp.vec3(0.0)
  prev_slope = float(0.0)
  prev_step = float(0.0)

  for _it in range(n_polish):
    g_dst_src = wp.transpose(rot) * g_dst
    t_src = -(g_dst_src - n_src * wp.dot(g_dst_src, n_src))
    t_norm = wp.length(t_src)
    if t_norm < 1e-3:
      break

    dir_src = t_src / t_norm
    if have_prev != 0 and prev_step > 1e-6 * r_ref:
      curv = (wp.dot(g_dst_src, prev_dir) - prev_slope) / prev_step
      alpha = (t_norm / curv) if curv > 1e-6 / r_ref else wp.min(tr_rad, 1.5 * prev_step)
    else:
      alpha = wp.min(0.4 * h_s, r_ref * t_norm)
    alpha = wp.clamp(alpha, 1e-5 * h_s, tr_rad)

    accepted = int(0)
    for _bt in range(2):
      if accepted != 0:
        break
      xc = x_src + dir_src * alpha
      dx0 = xc - x_src0
      d0_2 = wp.dot(dx0, dx0)
      if d0_2 > tr_rad2:
        xc = x_src0 + dx0 * (tr_rad / wp.sqrt(d0_2))

      proj_ok, xc, have_g_xc, g_xc = _project_to_surface(
        oct_child,
        oct_aabb,
        oct_coeff,
        src,
        xc,
        0,
        0.0,
        0,
        wp.vec3(0.0),
        r_ref,
        0.5 * h_s,
        2,
        2e-4 * r_ref,
      )
      if proj_ok != 0:
        dx0 = xc - x_src0
        if wp.dot(dx0, dx0) <= 1.25 * tr_rad2:
          xdc = rot * xc + trans
          q_max = max_dist if dst_is_bvh_mesh != 0 else dist
          ok_c, dc, gdc = _query_target_dist_grad(
            bvh_child,
            bvh_nodeid,
            bvh_aabb,
            oct_child,
            oct_aabb,
            oct_coeff,
            mesh_vertadr,
            mesh_faceadr,
            mesh_vert,
            mesh_face,
            dst,
            xdc,
            q_max,
            r_ref,
          )
          if ok_c != 0 and dc < dist - 1e-6 * r_ref:
            nsc = g_xc if have_g_xc != 0 else _sdf_geom_grad_non_oct(src, xc)
            nsc_len = wp.length(nsc)
            if _is_valid_vec3(nsc) and nsc_len >= MJ_MINVAL:
              nsc = nsc / nsc_len
              if wp.dot(nsc, n_src0) >= 0.25 and wp.dot(rot * nsc, gdc) < face_lim:
                moved = xc - x_src
                prev_step = wp.length(moved)
                if prev_step > MJ_MINVAL:
                  prev_dir = moved / prev_step
                  prev_slope = wp.dot(g_dst_src, prev_dir)
                  have_prev = 1
                x_src = xc
                n_src = nsc
                x_dst = xdc
                g_dst = gdc
                dist = dc
                accepted = 1
      alpha *= 0.4
    if accepted == 0:
      break

  pos_w, normal_w = _seed_contact_world(dst, x_dst, g_dst, dist, side)
  sdf_seed_pos_out[idx] = pos_w
  sdf_seed_normal_out[idx] = normal_w
  sdf_seed_dist_out[idx] = dist


@cache_kernel
def _sdf_reduce_emit(sensor_pass: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_fricmix: int,
    opt_solmix: int,
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_aabb: wp.array3d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    # Data in:
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    # In:
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    nsdf_in: wp.array[int],
    sdf_nseed_in: wp.array[int],
    sdf_cand_start_in: wp.array[int],
    sdf_ncand_in: wp.array[int],
    sdf_cand_idx_in: wp.array[int],
    sdf_seed_pos_in: wp.array[wp.vec3],
    sdf_seed_normal_in: wp.array[wp.vec3],
    sdf_seed_dist_in: wp.array[float],
    use_cand: int,
    # Data out:
    contact_dist_out: wp.array[float],
    contact_pos_out: wp.array[wp.vec3],
    contact_frame_out: wp.array[wp.mat33],
    contact_includemargin_out: wp.array[float],
    contact_friction_out: wp.array[vec5],
    contact_solref_out: wp.array[wp.vec2],
    contact_solreffriction_out: wp.array[wp.vec2],
    contact_solimp_out: wp.array[vec5],
    contact_dim_out: wp.array[int],
    contact_geom_out: wp.array[wp.vec2i],
    contact_efc_address_out: wp.array2d[int],
    contact_worldid_out: wp.array[int],
    contact_type_out: wp.array[int],
    contact_geomcollisionid_out: wp.array[int],
    contact_adhesion_out: wp.array[float],
    nacon_out: wp.array[int],
    # Out:
    sdf_collisionid_out: wp.array[int],
    sdf_seed_xsrc_out: wp.array[wp.vec3],
    sdf_seed_mind2_out: wp.array[float],
  ):
    """Phase 2c: final FPS reduction, contactTol dedup, and contact emission per SDF pair."""
    sdfid = wp.tid()
    if sdfid >= nsdf_in[0]:
      return

    seed_base = sdfid * _MAX_SDF_SEEDS
    use_cand_pair = int(1) if (use_cand != 0 and sdf_ncand_in[sdfid] >= 0) else int(0)
    n0 = wp.min(sdf_nseed_in[2 * sdfid], _MAX_SEEDS_PER_SIDE)
    n1 = wp.min(sdf_nseed_in[2 * sdfid + 1], _MAX_SEEDS_PER_SIDE)
    n_total = n0 + n1
    start = sdf_cand_start_in[sdfid] if use_cand_pair != 0 else 0
    n_items = sdf_ncand_in[sdfid] if use_cand_pair != 0 else n_total
    if n_items <= 0:
      return

    contact_tid = sdf_collisionid_out[sdfid]
    geoms = collision_pair_in[contact_tid]
    pairid = collision_pairid_in[contact_tid]
    worldid = collision_worldid_in[contact_tid]
    if wp.static(sensor_pass):
      # Emit only the single minimum-distance valid seed as a sensor-only contact.
      best_d = float(MJ_MAXVAL)
      best_p = wp.vec3(MJ_MAXVAL)
      best_n = wp.vec3(0.0)
      has_best = int(0)
      for j in range(n_items):
        if use_cand_pair == 0:
          k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
        else:
          k = sdf_cand_idx_in[start + j]
        d = sdf_seed_dist_in[k]
        if _is_valid_num(d) and d < MJ_MAXVAL and (has_best == 0 or d <= best_d):
          p = sdf_seed_pos_in[k]
          if has_best == 0 or d < best_d or _vec3_less(p, best_p):
            n = sdf_seed_normal_in[k]
            n_len = wp.length(n)
            if _is_valid_vec3(n) and n_len >= MJ_MINVAL:
              best_d = d
              best_p = p
              best_n = n / n_len
              has_best = 1
      if has_best != 0:
        _g, margin, gap, condim, friction, solref, solreffriction, solimp, adhesion = contact_params(
          opt_fricmix,
          opt_solmix,
          geom_condim,
          geom_priority,
          geom_solref,
          geom_solimp,
          geom_friction,
          geom_margin,
          geom_gap,
          geom_adhesion,
          pair_dim,
          pair_solref,
          pair_solreffriction,
          pair_solimp,
          pair_margin,
          pair_gap,
          pair_adhesion,
          pair_friction,
          collision_pair_in,
          collision_pairid_in,
          contact_tid,
          worldid,
        )
        write_contact(
          naconmax_in,
          0,
          best_d,
          best_p,
          make_frame(best_n),
          margin,
          gap,
          condim,
          friction,
          solref,
          solreffriction,
          solimp,
          adhesion,
          geoms,
          wp.vec2i(-2, pairid[1]),
          worldid,
          contact_dist_out,
          contact_pos_out,
          contact_frame_out,
          contact_includemargin_out,
          contact_friction_out,
          contact_solref_out,
          contact_solreffriction_out,
          contact_solimp_out,
          contact_dim_out,
          contact_geom_out,
          contact_efc_address_out,
          contact_worldid_out,
          contact_type_out,
          contact_geomcollisionid_out,
          contact_adhesion_out,
          nacon_out,
        )
    else:
      _g, margin, gap, condim, friction, solref, solreffriction, solimp, adhesion = contact_params(
        opt_fricmix,
        opt_solmix,
        geom_condim,
        geom_priority,
        geom_solref,
        geom_solimp,
        geom_friction,
        geom_margin,
        geom_gap,
        geom_adhesion,
        pair_dim,
        pair_solref,
        pair_solreffriction,
        pair_solimp,
        pair_margin,
        pair_gap,
        pair_adhesion,
        pair_friction,
        collision_pair_in,
        collision_pairid_in,
        contact_tid,
        worldid,
      )

      detect_margin = margin + gap

      rb_id = worldid % geom_rbound.shape[0]
      r1 = geom_rbound[rb_id, geoms[0]]
      r2 = geom_rbound[rb_id, geoms[1]]
      r_ref = _pair_r_ref(r1, r2)
      tol = _contact_tol(r1, r2)
      r_merge = wp.max(tol, 0.03 * r_ref)
      k_max = MJ_MAXCONPAIR

      n_valid = int(0)
      best_d = float(MJ_MAXVAL)
      best_p = wp.vec3(MJ_MAXVAL)
      best_n = wp.vec3(0.0)
      for j in range(n_items):
        if use_cand_pair == 0:
          k = seed_base + (j if j < n0 else _MAX_SEEDS_PER_SIDE + j - n0)
        else:
          k = sdf_cand_idx_in[start + j]
        d = sdf_seed_dist_in[k]
        if _is_valid_num(d) and d < detect_margin:
          sdf_seed_mind2_out[k] = MJ_MAXVAL
          p = sdf_seed_pos_in[k]
          if n_valid == 0 or d < best_d or (d == best_d and _vec3_less(p, best_p)):
            best_d = d
            best_p = p
            best_n = sdf_seed_normal_in[k]
          n_valid += 1
        else:
          sdf_seed_mind2_out[k] = -1.0
      if n_valid == 0:
        return

      w_tan = wp.min(
        _min_tangent_half_width(geom_type, geom_aabb, geom_rbound, geom_xquat_in, worldid, geoms[0], best_n),
        _min_tangent_half_width(geom_type, geom_aabb, geom_rbound, geom_xquat_in, worldid, geoms[1], best_n),
      )
      if w_tan < MJ_MAXVAL:
        r_merge = wp.max(tol, wp.min(r_merge, 0.8 * w_tan))
      r_merge2 = r_merge * r_merge

      emitted = _vec_conpair()
      cnt = int(0)
      for s in range(k_max):
        idx = _fps_next_pick(
          seed_base,
          n0,
          n_items,
          start,
          use_cand_pair,
          r_merge2,
          1 if s == 0 else 0,
          sdf_cand_idx_in,
          sdf_seed_pos_in,
          sdf_seed_normal_in,
          sdf_seed_dist_in,
          sdf_seed_mind2_out,
        )
        if idx < 0:
          break

        dist = sdf_seed_dist_in[idx]
        pos = sdf_seed_pos_in[idx]
        norm = sdf_seed_normal_in[idx]
        n_len = wp.length(norm)
        if not _is_valid_vec3(norm) or n_len < MJ_MINVAL:
          continue
        norm = norm / n_len

        surf = pos - norm * (0.5 * dist)
        dup = int(0)
        for ej in range(cnt):
          if wp.length(surf - sdf_seed_xsrc_out[emitted[ej]]) < tol:
            dup = 1
            break
        if dup != 0:
          continue

        sdf_seed_xsrc_out[idx] = surf
        emitted[cnt] = idx
        cnt += 1
        write_contact(
          naconmax_in,
          0,
          dist,
          pos,
          make_frame(norm),
          margin,
          gap,
          condim,
          friction,
          solref,
          solreffriction,
          solimp,
          adhesion,
          geoms,
          pairid,
          worldid,
          contact_dist_out,
          contact_pos_out,
          contact_frame_out,
          contact_includemargin_out,
          contact_friction_out,
          contact_solref_out,
          contact_solreffriction_out,
          contact_solimp_out,
          contact_dim_out,
          contact_geom_out,
          contact_efc_address_out,
          contact_worldid_out,
          contact_type_out,
          contact_geomcollisionid_out,
          contact_adhesion_out,
          nacon_out,
        )

      if cnt > 0 and pairid[1] >= 0:
        # Mark dual pair satisfied so the sensor fallback pass skips it.
        sdf_collisionid_out[sdfid] = -1

  return kernel


def _nsdf_max(m: Model, d: Data) -> int:
  ntypes = len(GeomType)
  sdf_type = GeomType.SDF.value
  max_sdf_per_world = sum(
    int(m.geom_pair_type_count[upper_trid_index(ntypes, t, sdf_type)]) for t in range(ntypes) if t != GeomType.HFIELD.value
  )
  return int(min(d.naconmax, d.nworld * max_sdf_per_world))


def _sdf_pool_sizes(m: Model, d: Data) -> Tuple[int, int, int]:
  # TODO(team): consider an explicit nsdfmax option for dense multi-SDF-pair scenes.
  nsdf_max = _nsdf_max(m, d)
  max_sdf_pairs = min(nsdf_max, max(d.naconmax // 16, d.nworld, 256))
  seed_cap = max(1, max_sdf_pairs * _MAX_SDF_SEEDS)
  cand_cap = max(1, min(max_sdf_pairs * _MAX_SDF_CAND, max(d.naconmax * 2, _MAX_SDF_CAND)))
  return max_sdf_pairs, seed_cap, cand_cap


def prepare_sdf_context(m: Model, d: Data, ctx: CollisionContext):
  """Allocates SDF candidate and contiguous per-side seed/polish scratch pools."""
  ctx.nsdf = wp.empty(1, dtype=int)
  max_sdf_pairs, seed_cap, cand_cap = _sdf_pool_sizes(m, d)
  pair_cap = max(1, max_sdf_pairs)
  ctx.sdf_collisionid = wp.empty(pair_cap, dtype=int)
  ctx.sdf_nseed = wp.empty(2 * pair_cap, dtype=int)
  ctx.sdf_seed_pos = wp.empty(seed_cap, dtype=wp.vec3)
  ctx.sdf_seed_normal = wp.empty(seed_cap, dtype=wp.vec3)
  ctx.sdf_seed_dist = wp.empty(seed_cap, dtype=float)
  ctx.sdf_seed_xsrc = wp.empty(seed_cap, dtype=wp.vec3)
  ctx.sdf_seed_nsrc = wp.empty(seed_cap, dtype=wp.vec3)
  ctx.sdf_seed_h = wp.empty(seed_cap, dtype=float)
  ctx.sdf_seed_mind2 = wp.empty(seed_cap, dtype=float)
  ctx.sdf_total_cand = wp.empty(1, dtype=int)
  ctx.sdf_cand_start = wp.empty(pair_cap, dtype=int)
  ctx.sdf_ncand = wp.empty(pair_cap, dtype=int)
  ctx.sdf_cand_idx = wp.empty(cand_cap, dtype=int)
  ctx.sdf_cand_pair = wp.empty(cand_cap, dtype=int)


def _run_sdf_pass(
  m: Model,
  d: Data,
  ctx: CollisionContext,
  max_sdf_pairs: int,
  cand_cap: int,
  n_polish: int,
  has_bvh_source: bool,
  sensor_pass: int,
  deterministic: int,
):
  # Phase 1a (stackless): 64-way parallel octree-SDF and analytic-primitive seeding
  wp.launch(
    _sdf_seed_oct_prim,
    dim=(max_sdf_pairs, _SEED_THREADS_PER_PAIR),
    inputs=[
      m.oct_child,
      m.oct_aabb,
      m.oct_coeff,
      m.geom_type,
      m.geom_dataid,
      m.geom_size,
      m.geom_aabb,
      m.geom_rbound,
      m.geom_margin,
      m.geom_gap,
      m.mesh_bvhadr,
      m.mesh_octadr,
      m.pair_margin,
      m.pair_gap,
      m.plugin,
      m.plugin_attr,
      m.geom_plugin_index,
      d.geom_xpos,
      d.geom_xquat,
      ctx.collision_pair,
      ctx.collision_pairid,
      ctx.collision_worldid,
      ctx.nsdf,
      ctx.sdf_collisionid,
      n_polish,
      sensor_pass,
      deterministic,
    ],
    outputs=[
      ctx.sdf_nseed,
      ctx.sdf_seed_xsrc,
      ctx.sdf_seed_nsrc,
      ctx.sdf_seed_h,
    ],
  )

  # Phase 1a (BVH): mesh BVH and plugin-SDF MC-mesh BVH seeding (skipped when absent)
  if has_bvh_source:
    wp.launch(
      _sdf_seed_bvh,
      dim=(max_sdf_pairs, _SEED_THREADS_PER_PAIR),
      inputs=[
        m.bvh_child,
        m.bvh_nodeid,
        m.bvh_aabb,
        m.oct_child,
        m.oct_aabb,
        m.oct_coeff,
        m.geom_type,
        m.geom_dataid,
        m.geom_size,
        m.geom_aabb,
        m.geom_rbound,
        m.geom_margin,
        m.geom_gap,
        m.mesh_vertadr,
        m.mesh_faceadr,
        m.mesh_bvhadr,
        m.mesh_octadr,
        m.mesh_vert,
        m.mesh_face,
        m.pair_margin,
        m.pair_gap,
        m.plugin,
        m.plugin_attr,
        m.geom_plugin_index,
        d.geom_xpos,
        d.geom_xquat,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        ctx.nsdf,
        ctx.sdf_collisionid,
        n_polish,
        sensor_pass,
      ],
      outputs=[
        ctx.sdf_nseed,
        ctx.sdf_seed_xsrc,
        ctx.sdf_seed_nsrc,
        ctx.sdf_seed_h,
      ],
    )

  # Phase 1b: parallel target evaluation, MC/octree burr snap, and back-face filtering
  wp.launch(
    _sdf_seed_eval,
    dim=(max_sdf_pairs, _MAX_SDF_SEEDS),
    inputs=[
      m.bvh_child,
      m.bvh_nodeid,
      m.bvh_aabb,
      m.oct_child,
      m.oct_aabb,
      m.oct_coeff,
      m.geom_type,
      m.geom_dataid,
      m.geom_size,
      m.geom_aabb,
      m.geom_rbound,
      m.geom_margin,
      m.geom_gap,
      m.mesh_vertadr,
      m.mesh_faceadr,
      m.mesh_bvhadr,
      m.mesh_octadr,
      m.mesh_vert,
      m.mesh_face,
      m.pair_margin,
      m.pair_gap,
      m.plugin,
      m.plugin_attr,
      m.geom_plugin_index,
      d.geom_xpos,
      d.geom_xquat,
      ctx.collision_pair,
      ctx.collision_pairid,
      ctx.collision_worldid,
      ctx.nsdf,
      ctx.sdf_collisionid,
      ctx.sdf_nseed,
      ctx.sdf_seed_h,
      n_polish,
      sensor_pass,
    ],
    outputs=[
      ctx.sdf_seed_pos,
      ctx.sdf_seed_normal,
      ctx.sdf_seed_dist,
      ctx.sdf_seed_xsrc,
      ctx.sdf_seed_nsrc,
    ],
  )

  # Phase 2a + 2b: active-first FPS selection and parallel local tangent polish
  if n_polish > 0:
    ctx.sdf_total_cand.zero_()
    wp.launch(
      _sdf_select,
      dim=max_sdf_pairs,
      inputs=[
        m.geom_type,
        m.geom_aabb,
        m.geom_rbound,
        m.geom_margin,
        m.geom_gap,
        m.pair_margin,
        m.pair_gap,
        d.geom_xquat,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        ctx.nsdf,
        ctx.sdf_collisionid,
        ctx.sdf_nseed,
        ctx.sdf_seed_pos,
        ctx.sdf_seed_normal,
        ctx.sdf_seed_dist,
        cand_cap,
        sensor_pass,
      ],
      outputs=[
        ctx.sdf_seed_mind2,
        ctx.sdf_total_cand,
        ctx.sdf_cand_start,
        ctx.sdf_ncand,
        ctx.sdf_cand_idx,
        ctx.sdf_cand_pair,
      ],
    )

    wp.launch(
      _sdf_polish,
      dim=cand_cap,
      inputs=[
        m.bvh_child,
        m.bvh_nodeid,
        m.bvh_aabb,
        m.oct_child,
        m.oct_aabb,
        m.oct_coeff,
        m.geom_type,
        m.geom_dataid,
        m.geom_size,
        m.geom_aabb,
        m.geom_rbound,
        m.geom_margin,
        m.geom_gap,
        m.mesh_vertadr,
        m.mesh_faceadr,
        m.mesh_bvhadr,
        m.mesh_octadr,
        m.mesh_vert,
        m.mesh_face,
        m.pair_margin,
        m.pair_gap,
        m.plugin,
        m.plugin_attr,
        m.geom_plugin_index,
        d.geom_xpos,
        d.geom_xquat,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        ctx.sdf_collisionid,
        ctx.sdf_total_cand,
        ctx.sdf_cand_idx,
        ctx.sdf_cand_pair,
        ctx.sdf_seed_xsrc,
        ctx.sdf_seed_nsrc,
        ctx.sdf_seed_h,
        n_polish,
        cand_cap,
        sensor_pass,
      ],
      outputs=[ctx.sdf_seed_pos, ctx.sdf_seed_normal, ctx.sdf_seed_dist],
    )

  # Phase 2c: final FPS reduction, contactTol deduplication, and contact emission
  wp.launch(
    _sdf_reduce_emit(bool(sensor_pass)),
    dim=max_sdf_pairs,
    inputs=[
      m.opt.fricmix,
      m.opt.solmix,
      m.geom_type,
      m.geom_condim,
      m.geom_priority,
      m.geom_solref,
      m.geom_solimp,
      m.geom_aabb,
      m.geom_rbound,
      m.geom_friction,
      m.geom_margin,
      m.geom_gap,
      m.geom_adhesion,
      m.pair_dim,
      m.pair_solref,
      m.pair_solreffriction,
      m.pair_solimp,
      m.pair_margin,
      m.pair_gap,
      m.pair_adhesion,
      m.pair_friction,
      d.geom_xquat,
      d.naconmax,
      ctx.collision_pair,
      ctx.collision_pairid,
      ctx.collision_worldid,
      ctx.nsdf,
      ctx.sdf_nseed,
      ctx.sdf_cand_start,
      ctx.sdf_ncand,
      ctx.sdf_cand_idx,
      ctx.sdf_seed_pos,
      ctx.sdf_seed_normal,
      ctx.sdf_seed_dist,
      1 if n_polish > 0 else 0,
    ],
    outputs=[
      d.contact.dist,
      d.contact.pos,
      d.contact.frame,
      d.contact.includemargin,
      d.contact.friction,
      d.contact.solref,
      d.contact.solreffriction,
      d.contact.solimp,
      d.contact.dim,
      d.contact.geom,
      d.contact.efc_address,
      d.contact.worldid,
      d.contact.type,
      d.contact.geomcollisionid,
      d.contact.adhesion,
      d.nacon,
      ctx.sdf_collisionid,
      ctx.sdf_seed_xsrc,
      ctx.sdf_seed_mind2,
    ],
  )


@event_scope
def sdf_narrowphase(m: Model, d: Data, ctx: CollisionContext):
  max_sdf_pairs, _, _ = _sdf_pool_sizes(m, d)
  if max_sdf_pairs == 0:
    return

  if ctx.sdf_collisionid is None or ctx.sdf_nseed is None or ctx.sdf_collisionid.shape[0] < max_sdf_pairs:
    prepare_sdf_context(m, d, ctx)

  cand_cap = ctx.sdf_cand_idx.shape[0]
  n_polish = min(m.opt.sdf_iterations, _MAX_SDF_POLISH) if m.opt.sdf_iterations > 0 else 0
  deterministic = 1 if (m.opt.deterministic & DeterminismType.CONTACTS) else 0
  warn_overflow = bool(m.opt.warn_overflow & OverflowType.NARROWPHASE)
  ntypes = len(GeomType)
  has_bvh_source = (
    int(m.geom_pair_type_count[upper_trid_index(ntypes, GeomType.MESH.value, GeomType.SDF.value)]) > 0 or m.nplugin > 0
  )

  # list active SDF candidates and reset per-side seed/candidate counts
  ctx.nsdf.zero_()
  wp.launch(
    _sdf_candidates,
    dim=d.naconmax,
    inputs=[
      m.geom_type,
      d.naconmax,
      d.ncollision,
      max_sdf_pairs,
      ctx.collision_pair,
      ctx.collision_worldid,
      warn_overflow,
    ],
    outputs=[d.overflow, ctx.nsdf, ctx.sdf_collisionid, ctx.sdf_nseed, ctx.sdf_ncand],
  )

  # Run physics contacts first so collision sensors cannot starve or alter active manifolds.
  _run_sdf_pass(m, d, ctx, max_sdf_pairs, cand_cap, n_polish, has_bvh_source, 0, deterministic)
  if m.nsensorcollision > 0:
    # Re-run only sensor-only pairs and dual pairs that emitted no physics contacts.
    ctx.sdf_nseed.zero_()
    sensor_cand_cap = min(cand_cap, max_sdf_pairs * _MAX_SENSOR_CAND, d.nworld * int(m.nsensorcollision) * _MAX_SENSOR_CAND)
    _run_sdf_pass(m, d, ctx, max_sdf_pairs, sensor_cand_cap, n_polish, has_bvh_source, 1, deterministic)
