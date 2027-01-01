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

from typing import Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src.math import normalize_with_norm
from mujoco.mjx.third_party.mujoco_warp._src.math import safe_div
from mujoco.mjx.third_party.mujoco_warp._src.math import safe_sqrt
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import mat23
from mujoco.mjx.third_party.mujoco_warp._src.types import mat43
from mujoco.mjx.third_party.mujoco_warp._src.types import mat83
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8i

wp.set_module_options({"enable_backward": False})

# Plane colliders treat a geom axis as parallel to the normal below this sin^2 (about 1e-6 rad).
# MuJoCo uses MJ_MINVAL, but float32 rounding alone tilts aligned axes by a few 1e-7 rad.
# MuJoCo's kFrameEps likewise treats frames within 1e-6 as equal.
_PLANE_PAREPS = 1e-12


# core
@wp.func
def plane_sphere(plane_normal: wp.vec3, plane_pos: wp.vec3, sphere_pos: wp.vec3, sphere_radius: float) -> Tuple[float, wp.vec3]:
  """Core contact geometry calculation for plane-sphere collision.

  Args:
    plane_normal: Unit normal vector of the plane.
    plane_pos: Position of the plane.
    sphere_pos: Center position of the sphere.
    sphere_radius: Radius of the sphere.

  Returns:
    - Signed contact distance (negative for penetration).
    - Contact position.
  """
  dist = wp.dot(sphere_pos - plane_pos, plane_normal) - sphere_radius
  pos = sphere_pos - plane_normal * (sphere_radius + 0.5 * dist)
  return dist, pos


# center distance, relative to the summed radii, below which two sphere centers coincide; MuJoCo C
# uses mjMINVAL in float64, but float32 rounding of the closest points is far larger than that
_SPHERE_CENTER_EPS = 1e-6


@wp.func
def _sphere_sphere_dir(
  # In:
  dif: wp.vec3,
  pos1: wp.vec3,
  radius1: float,
  radius2: float,
  axis1: wp.vec3,
  axis2: wp.vec3,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Sphere-sphere collision from dif = pos2 - pos1; pos is in the same frame as pos1."""
  dist = wp.length(dif)
  if dist < wp.max(MJ_MINVAL, _SPHERE_CENTER_EPS * (radius1 + radius2)):
    # coincident centers: use the cross product of the geom z-axes, as MuJoCo C does
    n, n_norm = normalize_with_norm(wp.cross(axis1, axis2))
    if n_norm < 1.0e-4:
      n = wp.vec3(1.0, 0.0, 0.0)
  else:
    n = dif / dist
  dist = dist - (radius1 + radius2)
  pos = pos1 + n * (radius1 + 0.5 * dist)
  return dist, pos, n


@wp.func
def sphere_sphere(
  # In:
  pos1: wp.vec3,
  radius1: float,
  pos2: wp.vec3,
  radius2: float,
  axis1: wp.vec3,
  axis2: wp.vec3,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Sphere-sphere collision calculation.

  Args:
    pos1: Center position of the first sphere.
    radius1: Radius of the first sphere.
    pos2: Center position of the second sphere.
    radius2: Radius of the second sphere.
    axis1: z-axis of the first geom, used for the normal when the centers coincide.
    axis2: z-axis of the second geom, used for the normal when the centers coincide.

  Returns:
    - Distance between sphere surfaces (negative if overlapping).
    - Contact position.
    - Contact normal vector.
  """
  return _sphere_sphere_dir(pos2 - pos1, pos1, radius1, radius2, axis1, axis2)


@wp.func
def sphere_capsule(
  # In:
  sphere_pos: wp.vec3,
  sphere_axis: wp.vec3,
  sphere_radius: float,
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_radius: float,
  capsule_half_length: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Core contact geometry calculation for sphere-capsule collision.

  Args:
    sphere_pos: Center position of the sphere.
    sphere_axis: z-axis of the sphere geom.
    sphere_radius: Radius of the sphere.
    capsule_pos: Center position of the capsule.
    capsule_axis: Axis direction of the capsule.
    capsule_radius: Radius of the capsule.
    capsule_half_length: Half length of the capsule.

  Returns:
    - Vector of contact distances.
    - Matrix of contact positions (one per row).
    - Matrix of contact normal vectors (one per row).
  """
  # Project the sphere center onto the capsule centerline in local coordinates.
  offset = sphere_pos - capsule_pos
  projection = wp.clamp(
    wp.dot(capsule_axis, offset),
    -capsule_half_length,
    capsule_half_length,
  )
  return _sphere_sphere_dir(
    capsule_axis * projection - offset, sphere_pos, sphere_radius, capsule_radius, sphere_axis, capsule_axis
  )


@wp.func
def _clamp_segment_weights(s: float, t: float, s_lo: float, s_hi: float, lo: float) -> wp.vec2:
  """Clamps t to [lo, 1] and recomputes s on the first segment (s_lo at t = lo, s_hi at t = 1)."""
  if t < lo:
    return wp.vec2(wp.clamp(s_lo, lo, 1.0), lo)
  if t > 1.0:
    return wp.vec2(wp.clamp(s_hi, lo, 1.0), 1.0)
  return wp.vec2(s, t)


@wp.func
def _segment_weights_dir(d1: wp.vec3, d2: wp.vec3, ca: wp.vec3, centered: bool) -> Tuple[int, wp.vec2, wp.vec2]:
  """Closest-point weights for segments with directions (d1, d2) and offset ca.

  Port of segWeightsCore (MuJoCo engine_util_misc.c). When centered is False, solves in [0, 1]
  for a + s * d1 and c + t * d2 with ca = a - c; when True, solves in [-1, 1] for u * d1 and
  rel + v * d2 with ca = -rel.
  """
  lo = wp.where(centered, -1.0, 0.0)

  dot1 = wp.dot(d1, d1)
  dot2 = wp.dot(d2, d2)
  dot3 = wp.dot(d2, ca)
  dot4 = wp.dot(d1, ca)
  dot5 = wp.dot(d1, d2)

  # degenerate segments (points)
  if dot1 <= MJ_MINVAL and dot2 <= MJ_MINVAL:
    return 1, wp.vec2(0.0, 0.0), wp.vec2(0.0, 0.0)
  if dot1 <= MJ_MINVAL:
    return 1, wp.vec2(0.0, wp.clamp(dot3 / dot2, lo, 1.0)), wp.vec2(0.0, 0.0)
  if dot2 <= MJ_MINVAL:
    return 1, wp.vec2(wp.clamp(-dot4 / dot1, lo, 1.0), 0.0), wp.vec2(0.0, 0.0)

  # projections of t = lo and t = 1 onto d1
  s_lo = wp.where(centered, -dot4 - dot5, -dot4) / dot1
  s_hi = (dot5 - dot4) / dot1

  # determinant via Lagrange's identity to avoid cancellation for parallel segments
  cross = wp.cross(d1, d2)
  det = wp.dot(cross, cross)

  # non-parallel segments (sin^2 of the angle > 1e-8): s via Binet-Cauchy identity
  if det > 1.0e-8 * dot1 * dot2:
    s = wp.clamp(wp.dot(cross, wp.cross(d2, ca)) / det, lo, 1.0)
    return 1, _clamp_segment_weights(s, (dot5 * s + dot3) / dot2, s_lo, s_hi, lo), wp.vec2(0.0, 0.0)

  # parallel segments: closest points at both ends of the overlap
  w0 = _clamp_segment_weights(lo, wp.where(centered, dot3 - dot5, dot3) / dot2, s_lo, s_hi, lo)
  w1 = _clamp_segment_weights(1.0, (dot5 + dot3) / dot2, s_lo, s_hi, lo)
  return 2, w0, w1


@wp.func
def _segment_weights(a: wp.vec3, b: wp.vec3, c: wp.vec3, d: wp.vec3) -> Tuple[int, wp.vec2, wp.vec2]:
  """Barycentric weights (s, t) of the closest points a + s (b - a) and c + t (d - c).

  Port of mjc_segWeights (MuJoCo engine_util_misc.c).
  """
  return _segment_weights_dir(b - a, d - c, a - c, False)


@wp.func
def capsule_capsule(
  # In:
  cap1_pos: wp.vec3,
  cap1_axis: wp.vec3,
  cap1_radius: float,
  cap1_half_length: float,
  cap2_pos: wp.vec3,
  cap2_axis: wp.vec3,
  cap2_radius: float,
  cap2_half_length: float,
) -> Tuple[wp.vec2, mat23, mat23]:
  """Core contact geometry calculation for capsule-capsule collision.

  Args:
    cap1_pos: Center position of the first capsule.
    cap1_axis: Axis direction of the first capsule.
    cap1_radius: Radius of the first capsule.
    cap1_half_length: Half length of the first capsule.
    cap2_pos: Center position of the second capsule.
    cap2_axis: Axis direction of the second capsule.
    cap2_radius: Radius of the second capsule.
    cap2_half_length: Half length of the second capsule.

  Returns:
    - Vector of contact distances (wp.inf for invalid contacts).
    - Matrix of contact positions (one per row).
    - Matrix of contact normal vectors (one per row).
  """
  contact_dist = wp.vec2(wp.inf, wp.inf)
  contact_pos = mat23()
  contact_normal = mat23()

  # scaled capsule axes and relative center offset
  axis1 = cap1_axis * cap1_half_length
  axis2 = cap2_axis * cap2_half_length
  rel = cap2_pos - cap1_pos

  # closest point pairs (2 for parallel axes), sphere-sphere test for each
  n, w0, w1 = _segment_weights_dir(axis1, axis2, -rel, True)

  vec1 = w0[0] * axis1
  dist, pos, normal = _sphere_sphere_dir(
    (rel - vec1) + w0[1] * axis2, vec1, cap1_radius, cap2_radius, cap1_axis, cap2_axis
  )
  contact_dist[0] = dist
  contact_pos[0] = cap1_pos + pos
  contact_normal[0] = normal

  if n == 2:
    vec1 = w1[0] * axis1
    dist, pos, normal = _sphere_sphere_dir(
      (rel - vec1) + w1[1] * axis2, vec1, cap1_radius, cap2_radius, cap1_axis, cap2_axis
    )
    contact_dist[1] = dist
    contact_pos[1] = cap1_pos + pos
    contact_normal[1] = normal

  return contact_dist, contact_pos, contact_normal


@wp.func
def plane_capsule(
  # In:
  plane_normal: wp.vec3,
  plane_pos: wp.vec3,
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_radius: float,
  capsule_half_length: float,
) -> Tuple[wp.vec2, mat23, wp.mat33]:
  """Core contact geometry calculation for plane-capsule collision.

  Args:
    plane_normal: Normal vector of the plane.
    plane_pos: Position point on the plane.
    capsule_pos: Center position of the capsule.
    capsule_axis: Axis direction of the capsule.
    capsule_radius: Radius of the capsule.
    capsule_half_length: Half length of the capsule.

  Returns:
    - Vector of contact distances.
    - Matrix of contact positions (one per row).
    - Contact frame for both contacts.
  """
  n = wp.normalize(plane_normal)
  axis = capsule_axis

  # Match mju_makeFrame: choose the hint before projecting it onto the plane.
  b = axis
  if wp.dot(b, b) < 0.25:
    if -0.5 < n[1] and n[1] < 0.5:
      b = wp.vec3(0.0, 1.0, 0.0)
    else:
      b = wp.vec3(0.0, 0.0, 1.0)
  # A double cross product avoids float32 cancellation along n when b is nearly parallel to n.
  b = wp.cross(n, wp.cross(b, n))
  if wp.dot(b, b) < _PLANE_PAREPS:
    # Unlike mju_makeFrame, project the (1, 0, 0) fallback so the frame stays orthonormal.
    b = wp.cross(n, wp.cross(wp.vec3(1.0, 0.0, 0.0), n))
    if wp.dot(b, b) < _PLANE_PAREPS:
      b = wp.cross(n, wp.cross(wp.vec3(0.0, 1.0, 0.0), n))
  b = wp.normalize(b)

  c = wp.cross(n, b)
  frame = wp.mat33(n[0], n[1], n[2], b[0], b[1], b[2], c[0], c[1], c[2])
  segment = axis * capsule_half_length

  # First contact (positive end of capsule)
  dist1, pos1 = plane_sphere(plane_normal, plane_pos, capsule_pos + segment, capsule_radius)

  # Second contact (negative end of capsule)
  dist2, pos2 = plane_sphere(plane_normal, plane_pos, capsule_pos - segment, capsule_radius)

  dist = wp.vec2(dist1, dist2)
  pos = mat23(pos1[0], pos1[1], pos1[2], pos2[0], pos2[1], pos2[2])

  return dist, pos, frame


@wp.func
def plane_ellipsoid(
  # In:
  plane_normal: wp.vec3,
  plane_pos: wp.vec3,
  ellipsoid_pos: wp.vec3,
  ellipsoid_rot: wp.mat33,
  ellipsoid_size: wp.vec3,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Core contact geometry calculation for plane-ellipsoid collision.

  Args:
    plane_normal: Normal vector of the plane.
    plane_pos: Position point on the plane.
    ellipsoid_pos: Center position of the ellipsoid.
    ellipsoid_rot: Rotation matrix of the ellipsoid.
    ellipsoid_size: Size (radii) of the ellipsoid along each axis.

  Returns:
    - Vector of contact distances.
    - Matrix of contact positions (one per row).
    - Matrix of contact normal vectors (one per row).
  """
  sphere_support = -wp.normalize(wp.cw_mul(wp.transpose(ellipsoid_rot) @ plane_normal, ellipsoid_size))
  pos = ellipsoid_pos + ellipsoid_rot @ wp.cw_mul(sphere_support, ellipsoid_size)
  dist = wp.dot(plane_normal, pos - plane_pos)
  pos = pos - plane_normal * dist * 0.5

  return dist, pos, plane_normal


@wp.func
def plane_box(
  # In:
  plane_normal: wp.vec3,
  plane_pos: wp.vec3,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
) -> Tuple[vec8, mat83, wp.vec3]:
  """Core contact geometry calculation for plane-box collision.

  Args:
    plane_normal: Normal vector of the plane.
    plane_pos: Position point on the plane.
    box_pos: Center position of the box.
    box_rot: Rotation matrix of the box.
    box_size: Half-extents of the box along each axis.
    margin: Collision tolerance.

  Returns:
    - Vector of contact distances (MJ_MAXVAL for unpopulated contacts).
    - Matrix of contact positions (one per row).
    - Contact normal vector.
  """
  center_dist = wp.dot(box_pos - plane_pos, plane_normal)

  dist = vec8(MJ_MAXVAL)
  pos = mat83()

  # test all corners, pick bottom 4
  for i in range(8):
    # get corner in local coordinates
    corner = wp.vec3(
      wp.where(i & 1, box_size[0], -box_size[0]),
      wp.where(i & 2, box_size[1], -box_size[1]),
      wp.where(i & 4, box_size[2], -box_size[2]),
    )

    # get corner in global coordinates relative to box center
    corner = box_rot * corner

    # compute distance to plane
    ldist = wp.dot(plane_normal, corner)
    cdist = center_dist + ldist

    dist[i] = cdist
    pos[i] = corner + box_pos - 0.5 * plane_normal * cdist

  return dist, pos, plane_normal


@wp.func
def sphere_cylinder(
  # In:
  sphere_pos: wp.vec3,
  sphere_axis: wp.vec3,
  sphere_radius: float,
  cylinder_pos: wp.vec3,
  cylinder_axis: wp.vec3,
  cylinder_radius: float,
  cylinder_half_height: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Core contact geometry calculation for sphere-cylinder collision.

  Args:
    sphere_pos: Center position of the sphere.
    sphere_axis: z-axis of the sphere geom.
    sphere_radius: Radius of the sphere.
    cylinder_pos: Center position of the cylinder.
    cylinder_axis: Axis direction of the cylinder.
    cylinder_radius: Radius of the cylinder.
    cylinder_half_height: Half height of the cylinder.

  Returns:
    - Vector of contact distances.
    - Matrix of contact positions (one per row).
    - Matrix of contact normal vectors (one per row).
  """
  vec = sphere_pos - cylinder_pos
  x = wp.dot(vec, cylinder_axis)

  a_proj = cylinder_axis * x
  p_proj = vec - a_proj
  p_proj_sqr = wp.dot(p_proj, p_proj)

  collide_side = wp.abs(x) < cylinder_half_height
  collide_cap = p_proj_sqr < (cylinder_radius * cylinder_radius)

  if collide_side and collide_cap:
    dist_cap = cylinder_half_height - wp.abs(x)
    dist_radius = cylinder_radius - safe_sqrt(p_proj_sqr)

    if dist_cap < dist_radius:
      collide_side = False
    else:
      collide_cap = False

  # side collision
  if collide_side:
    pos_target = cylinder_pos + a_proj
    return sphere_sphere(sphere_pos, sphere_radius, pos_target, cylinder_radius, sphere_axis, cylinder_axis)
  # cap collision
  elif collide_cap:
    if x > 0.0:
      # top cap
      pos_cap = cylinder_pos + cylinder_axis * cylinder_half_height
      plane_normal = cylinder_axis
    else:
      # bottom cap
      pos_cap = cylinder_pos - cylinder_axis * cylinder_half_height
      plane_normal = -cylinder_axis

    dist, pos = plane_sphere(plane_normal, pos_cap, sphere_pos, sphere_radius)
    return dist, pos, -plane_normal  # flip normal after position calculation
  # corner collision
  else:
    inv_len = safe_div(1.0, safe_sqrt(p_proj_sqr))
    p_proj = p_proj * (cylinder_radius * inv_len)

    cap_offset = cylinder_axis * (wp.sign(x) * cylinder_half_height)
    pos_corner = cylinder_pos + cap_offset + p_proj

    return sphere_sphere(sphere_pos, sphere_radius, pos_corner, 0.0, sphere_axis, cylinder_axis)


@wp.func
def plane_cylinder(
  # In:
  plane_normal: wp.vec3,
  plane_pos: wp.vec3,
  cylinder_center: wp.vec3,
  cylinder_mat: wp.mat33,
  cylinder_radius: float,
  cylinder_half_height: float,
) -> Tuple[wp.vec4, mat43, wp.vec3]:
  """Core contact geometry calculation for plane-cylinder collision.

  Args:
    plane_normal: Normal vector of the plane.
    plane_pos: Position point on the plane.
    cylinder_center: Center position of the cylinder.
    cylinder_mat: Orientation matrix of the cylinder.
    cylinder_radius: Radius of the cylinder.
    cylinder_half_height: Half height of the cylinder.

  Returns:
    - Vector of contact distances.
    - Matrix of contact positions (one per row).
    - Matrix of contact normal vectors (one per row).
  """
  # Initialize output matrices
  contact_dist = wp.vec4(MJ_MAXVAL)
  contact_pos = mat43()
  contact_count = 0

  n = plane_normal
  axis = cylinder_mat[:, 2]

  # Project, make sure axis points toward plane
  prjaxis = wp.dot(n, axis)
  if prjaxis > 0:
    axis = -axis
    prjaxis = -prjaxis

  # Compute normal distance from plane to cylinder center
  dist0 = wp.dot(cylinder_center - plane_pos, n)

  # Cross products avoid subtracting nearly equal vectors when the cap faces the plane.
  vec = wp.cross(axis, wp.cross(axis, n))
  len_sqr = wp.dot(vec, vec)

  # If vector is nondegenerate, normalize and scale by radius
  # Otherwise use cylinder's x-axis scaled by radius
  if len_sqr >= _PLANE_PAREPS:
    vec = vec * safe_div(cylinder_radius, safe_sqrt(len_sqr))
  else:
    vec = cylinder_mat[:, 0] * cylinder_radius

  # Project scaled vector on normal
  prjvec = wp.dot(vec, n)

  # Scale cylinder axis by half-length
  axis = axis * cylinder_half_height
  prjaxis = prjaxis * cylinder_half_height

  # First contact point (end cap closer to plane)
  dist1 = dist0 + prjaxis + prjvec
  pos1 = cylinder_center + vec + axis - n * (dist1 * 0.5)
  contact_dist[contact_count] = dist1
  contact_pos[contact_count] = pos1
  contact_count = contact_count + 1

  # Second contact point (end cap farther from plane)
  dist2 = dist0 - prjaxis + prjvec
  pos2 = cylinder_center + vec - axis - n * (dist2 * 0.5)
  contact_dist[contact_count] = dist2
  contact_pos[contact_count] = pos2
  contact_count = contact_count + 1

  # Try triangle contact points on side closer to plane
  prjvec1 = -prjvec * 0.5
  dist3 = dist0 + prjaxis + prjvec1
  # Compute sideways vector scaled by radius*sqrt(3)/2
  vec1 = wp.cross(vec, axis)
  vec1 = wp.normalize(vec1) * (cylinder_radius * wp.sqrt(3.0) * 0.5)

  # Add contact point A - adjust to closest side
  pos3 = cylinder_center + vec1 + axis - vec * 0.5 - n * (dist3 * 0.5)
  contact_dist[contact_count] = dist3
  contact_pos[contact_count] = pos3
  contact_count = contact_count + 1

  # Add contact point B - adjust to closest side
  pos4 = cylinder_center - vec1 + axis - vec * 0.5 - n * (dist3 * 0.5)
  contact_dist[contact_count] = dist3
  contact_pos[contact_count] = pos4
  contact_count = contact_count + 1

  return contact_dist, contact_pos, n


# A box-box contact manifold is computed in two stages, following MuJoCo's mjc_BoxBox
# (engine_collision_box.c).
#
# Stage 1, separating-axis test: find the axis of maximum separation among the 15 candidate
# directions (3 face normals per box, 9 cross products of edge directions). If the boxes are
# separated by more than margin along any candidate axis there is no contact. Face axes are
# preferred over edge axes on near-ties: a face axis yields a multi-point manifold, which the
# solver strongly prefers over a single edge contact of nearly identical depth.
#
# Stage 2, manifold generation, depends on the kind of winning axis:
#  - face axis: the owner of the face is the reference box. The face of the other (incident)
#    box least aligned with the reference normal is clipped against the four side planes of
#    the reference face (Sutherland-Hodgman). Every clipped vertex within the margin band
#    becomes a contact. Depth is the distance between the surfaces along the reference
#    normal; contact position is midway between the surfaces along the normal, so it lies
#    inside the intersection of the margin-inflated boxes.
#  - edge axis: the contact is at the midpoint of the closest-point pair between the two
#    supporting edge segments, with depth measured along the separating axis.
#
# Every surviving clipped vertex becomes a contact, so a face manifold carries at most
# _BOXBOX_MAXVERT points.

# Rounding scales, in units of float32 epsilon (MuJoCo's mjUSESINGLE values). Supports are
# sums of products of box extents with rotation entries, so their absolute error is
# proportional to the extents: _BOXBOX_SEPEPS multiplies the summed half-sizes. The rest are
# dimensionless.
_BOXBOX_SEPEPS = 1e-6  # slack on the separation tests, times the box scale
_BOXBOX_PAREPS = 1e-7  # sin^2 below which an edge-cross axis is noise
_BOXBOX_SGNEPS = 1e-5  # axis component below which a support corner is ambiguous
_BOXBOX_DUPEPS = 1e-10  # squared relative radius for clip-vertex deduplication

# relative penalty applied to edge-axis separation on near-ties with the best face axis
_BOXBOX_EDGEBIAS = 1e-6

# vertex capacity for face clipping: clipping a convex polygon against a half-plane adds at
# most one vertex, so a 4-gon clipped by 4 half-planes has at most 8 vertices, each of which
# may become a contact; the capacity checks in _box_box_clip guard against rounding
_BOXBOX_MAXVERT = 8


@wp.func
def _box_box_clip(
  # In:
  nin: int,
  poly: mat83,
  candidates: vec8i,
  coord: int,
  sign: float,
  limit: float,
) -> Tuple[int, mat83, vec8i]:
  """Clips a polygon against the half-plane sign * v[coord] <= limit.

  Vertices are (x, y, z) with z interpolated as an attribute. When every vertex is
  already inside, the polygon is returned untouched.

  Args:
    nin: Number of input vertices.
    poly: Input polygon vertices (one per row).
    candidates: Boundary masks for each vertex: incident edges 0-3, reference edges 4-7.
    coord: Clipping coordinate (0 or 1).
    sign: Half-plane orientation (+1 or -1).
    limit: Half-plane offset.

  Returns:
    - Number of output vertices.
    - Output polygon vertices (one per row).
    - Boundary masks of the output vertices.
  """
  d = vec8()
  all_inside = bool(True)
  for k in range(nin):
    d[k] = sign * poly[k, coord] - limit
    if not (d[k] <= 0.0):
      all_inside = False
  if all_inside:
    return nin, poly, candidates

  out = mat83()
  out_candidates = vec8i(-1)
  boundary = 1 << (4 + 2 * coord + wp.where(sign > 0.0, 0, 1))
  nout = int(0)
  for k in range(nin):
    k1 = wp.where(k + 1 == nin, 0, k + 1)
    dp = d[k]
    dq = d[k1]

    # emit p if inside, retaining its boundary for subsequent clips
    if dp <= 0.0 and nout < _BOXBOX_MAXVERT:
      out[nout] = poly[k]
      out_candidates[nout] = candidates[k] | wp.where(dp == 0.0, boundary, 0)
      nout += 1

    # emit intersection if the edge strictly crosses the plane
    if ((dp < 0.0 and dq > 0.0) or (dp > 0.0 and dq < 0.0)) and nout < _BOXBOX_MAXVERT:
      out_candidates[nout] = (candidates[k] & candidates[k1]) | boundary
      p = poly[k]
      q = poly[k1]
      t = dp / (dp - dq)
      out[nout] = wp.vec3(
        p[0] + t * (q[0] - p[0]),
        p[1] + t * (q[1] - p[1]),
        p[2] + t * (q[2] - p[2]),
      )
      nout += 1

  return nout, out, out_candidates


@wp.func
def box_box(
  # In:
  box1_pos: wp.vec3,
  box1_rot: wp.mat33,
  box1_size: wp.vec3,
  box2_pos: wp.vec3,
  box2_rot: wp.mat33,
  box2_size: wp.vec3,
  margin: float,
) -> Tuple[int, vec8, mat83, wp.vec3]:
  """Core contact geometry calculation for box-box collision.

  Port of MuJoCo's mjc_BoxBox: separating-axis test with face-axis preference,
  followed by incident-face clipping (face axis) or a closest-point edge-edge contact.

  Args:
    box1_pos: Center position of the first box.
    box1_rot: Rotation matrix of the first box.
    box1_size: Half-extents of the first box along each axis.
    box2_pos: Center position of the second box.
    box2_rot: Rotation matrix of the second box.
    box2_size: Half-extents of the second box along each axis.
    margin: Collision tolerance (margin + gap): contacts with dist <= margin are
      reported.

  Returns:
    - Number of contacts.
    - Vector of contact distances (MJ_MAXVAL for unpopulated contacts).
    - Matrix of contact positions (one per row).
    - Contact normal vector, pointing from box1 to box2 (shared by all contacts).
  """
  count, dist, pos, normal, candidates, feature = box_box_witness(
    box1_pos, box1_rot, box1_size, box2_pos, box2_rot, box2_size, margin
  )
  return count, dist, pos, normal


@wp.func
def box_box_witness(
  # In:
  box1_pos: wp.vec3,
  box1_rot: wp.mat33,
  box1_size: wp.vec3,
  box2_pos: wp.vec3,
  box2_rot: wp.mat33,
  box2_size: wp.vec3,
  margin: float,
) -> Tuple[int, vec8, mat83, wp.vec3, vec8i, wp.vec3i]:
  """Core contact geometry and witness calculation for box-box collision.

  Args:
    box1_pos: Center position of the first box.
    box1_rot: Rotation matrix of the first box.
    box1_size: Half-extents of the first box along each axis.
    box2_pos: Center position of the second box.
    box2_rot: Rotation matrix of the second box.
    box2_size: Half-extents of the second box along each axis.
    margin: Collision tolerance (margin + gap).

  Returns:
    - Number of contacts.
    - Vector of contact distances (MJ_MAXVAL for unpopulated contacts).
    - Matrix of contact positions (one per row).
    - Contact normal vector, pointing from box1 to box2.
    - Vector of per-contact clipping masks or edge orientations.
    - Vector encoding the selected faces or edges.
  """
  contact_dist = vec8(MJ_MAXVAL)
  contact_pos = mat83()
  contact_normal = wp.vec3(0.0)
  candidates = vec8i(-1)
  feature = wp.vec3i(-1, 0, 0)

  # rot: box2 axes in box1 frame (columns); pos21: box2 center in box1 frame;
  # pos12: box1 center in box2 frame
  pos21 = wp.transpose(box1_rot) @ (box2_pos - box1_pos)
  pos12 = wp.transpose(box2_rot) @ (box1_pos - box2_pos)
  rot = wp.transpose(box1_rot) @ box2_rot
  rotabs = wp.matrix_from_rows(wp.abs(rot[0]), wp.abs(rot[1]), wp.abs(rot[2]))

  # ------------------------------ stage 1: separating-axis test

  # the separation tests decide contact against no contact, so they carry rounding slack:
  # without it a box pair that genuinely overlaps by less than the rounding error of its
  # own support evaluation is reported as separated, and the boxes pass through each other
  septol = margin + _BOXBOX_SEPEPS * (box1_size[0] + box1_size[1] + box1_size[2] + box2_size[0] + box2_size[1] + box2_size[2])

  # best separation so far (most positive; negative = penetration), and the winning axis:
  # code 0..2 face of box1, 3..5 face of box2, >= 6 edge pair (i, j) as 6 + 3 * i + j
  sep_best = float(-MJ_MAXVAL)
  code = int(-1)

  # face axes of box1: candidate normal is axis i of box1
  for i in range(3):
    radius2 = rotabs[i, 0] * box2_size[0] + rotabs[i, 1] * box2_size[1] + rotabs[i, 2] * box2_size[2]
    sep = wp.abs(pos21[i]) - box1_size[i] - radius2
    if sep > septol:
      return 0, contact_dist, contact_pos, contact_normal, candidates, feature
    if sep > sep_best:
      sep_best = sep
      code = i

  # face axes of box2: candidate normal is axis j of box2
  for j in range(3):
    radius1 = rotabs[0, j] * box1_size[0] + rotabs[1, j] * box1_size[1] + rotabs[2, j] * box1_size[2]
    sep = wp.abs(pos12[j]) - box2_size[j] - radius1
    if sep > septol:
      return 0, contact_dist, contact_pos, contact_normal, candidates, feature
    if sep > sep_best:
      sep_best = sep
      code = 3 + j

  sep_face = sep_best
  code_face = code

  # edge-cross axes: candidate direction is axis i of box1 crossed with axis j of box2
  for i in range(3):
    for j in range(3):
      # cross product of e_i with column j of rot, in box1 frame; component i is zero
      i1 = (i + 1) % 3
      i2 = (i + 2) % 3
      ax1 = -rot[i2, j]
      ax2 = rot[i1, j]

      # the cross product of two unit vectors has norm sin(angle); for nearly parallel
      # edges the components above are pure cancellation noise and the direction is
      # meaningless, so require sin(angle) well above rounding; the skipped axes are
      # covered by the face normals, which the cross product converges to as the angle
      # vanishes
      norm2 = ax1 * ax1 + ax2 * ax2
      if norm2 < _BOXBOX_PAREPS:
        continue
      inv = 1.0 / safe_sqrt(norm2)
      ax1 = ax1 * inv
      ax2 = ax2 * inv

      # support radius of box1: component i of axis is zero by construction
      radius1 = box1_size[i1] * wp.abs(ax1) + box1_size[i2] * wp.abs(ax2)

      # support radius of box2: transform axis to box2 frame; component j is zero there,
      # and only components i1, i2 of the axis are nonzero here
      j1 = (j + 1) % 3
      j2 = (j + 2) % 3
      a2_1 = ax1 * rot[i1, j1] + ax2 * rot[i2, j1]
      a2_2 = ax1 * rot[i1, j2] + ax2 * rot[i2, j2]
      radius2 = box2_size[j1] * wp.abs(a2_1) + box2_size[j2] * wp.abs(a2_2)

      sep = wp.abs(ax1 * pos21[i1] + ax2 * pos21[i2]) - radius1 - radius2
      if sep > septol:
        return 0, contact_dist, contact_pos, contact_normal, candidates, feature

      # an edge axis must beat the best face axis by a bias-scaled amount: on exact ties
      # the face manifold (multiple points) is strictly better for the solver
      if sep - _BOXBOX_EDGEBIAS * wp.abs(sep) > sep_best and sep > sep_face:
        sep_best = sep
        code = 6 + 3 * i + j

  if code < 0:
    return (
      0,
      contact_dist,
      contact_pos,
      contact_normal,
      candidates,
      feature,
    )  # cannot happen: some face axis always sets code

  # winning edge pair (edge_i, edge_j) and its unit separating axis in box1 frame, set below
  # if an edge axis wins
  edge_i = int(0)
  edge_j = int(0)
  i1 = int(0)
  i2 = int(0)
  axis = wp.vec3(0.0)

  # a winning edge axis nearly parallel to the best face axis (within ~8 degrees)
  # duplicates it: the face manifold covers the same contact with multiple points, and
  # resting stacks flip between the two codes by rounding noise if the near-tie is
  # allowed to alternate. The face is substituted unless the edge is better by five
  # percent of the face depth. Substituting after the search, rather than filtering during
  # it, prevents a worse non-aliasing edge from stealing the contact that the substitution
  # meant to give to the face.
  if code >= 6:
    edge_i = (code - 6) // 3
    edge_j = (code - 6) % 3
    i1 = (edge_i + 1) % 3
    i2 = (edge_i + 2) % 3
    axis[i1] = -rot[i2, edge_j]
    axis[i2] = rot[i1, edge_j]
    # the edge-axis norm is bounded below by sqrt(_BOXBOX_PAREPS)
    axis = wp.normalize(axis)
    face_dot = float(0.0)
    if code_face < 3:
      face_dot = wp.abs(axis[code_face])
    else:
      f = code_face - 3
      face_dot = wp.abs(axis[0] * rot[0, f] + axis[1] * rot[1, f] + axis[2] * rot[2, f])
    if face_dot > 0.99 and sep_best < sep_face + 0.05 * wp.abs(sep_face) + MJ_MINVAL:
      code = code_face
      sep_best = sep_face

  # ------------------------------ stage 2a: edge-edge contact

  if code >= 6:
    j1 = (edge_j + 1) % 3
    j2 = (edge_j + 2) % 3

    # orient the separating axis from box1 toward box2
    orientation = wp.where(wp.dot(axis, pos21) < 0.0, -1, 1)
    if wp.dot(axis, pos21) < 0.0:
      axis = -axis

    # supporting edges: the box1 edge runs along e_i at a corner selected by the axis
    # signs in (i1, i2); the box2 edge runs along column j at a corner selected by the
    # signs of the axis in box2 coordinates. A near-zero component makes the sign choice
    # meaningless -- both edges support the axis -- and rounding can pick the wrong one,
    # producing witness points on the wrong side of the box. Enumerate both signs for any
    # ambiguous component (at most one per box) and keep the closest witness pair.
    a2 = wp.vec3(
      axis[0] * rot[0, 0] + axis[1] * rot[1, 0] + axis[2] * rot[2, 0],
      axis[0] * rot[0, 1] + axis[1] * rot[1, 1] + axis[2] * rot[2, 1],
      axis[0] * rot[0, 2] + axis[1] * rot[1, 2] + axis[2] * rot[2, 2],
    )
    amb1 = int(-1)
    amb2 = int(-1)
    if wp.abs(axis[i1]) < _BOXBOX_SGNEPS:
      amb1 = i1
    elif wp.abs(axis[i2]) < _BOXBOX_SGNEPS:
      amb1 = i2
    if wp.abs(a2[j1]) < _BOXBOX_SGNEPS:
      amb2 = j1
    elif wp.abs(a2[j2]) < _BOXBOX_SGNEPS:
      amb2 = j2

    d2 = wp.vec3(rot[0, edge_j], rot[1, edge_j], rot[2, edge_j])
    b = d2[edge_i]  # d1 . d2, with d1 = e_i
    denom = 1.0 - b * b

    w1 = wp.vec3(0.0)
    w2 = wp.vec3(0.0)
    best_d2 = float(MJ_MAXVAL)
    for v1 in range(wp.where(amb1 >= 0, 2, 1)):
      for v2 in range(wp.where(amb2 >= 0, 2, 1)):
        # corner of the box1 edge: support along +axis, ambiguous component flipped by v1
        c1 = wp.vec3(0.0)
        c1[i1] = wp.where(axis[i1] >= 0.0, box1_size[i1], -box1_size[i1])
        c1[i2] = wp.where(axis[i2] >= 0.0, box1_size[i2], -box1_size[i2])
        if amb1 >= 0 and v1 != 0:
          c1[amb1] = -c1[amb1]

        # corner of the box2 edge: support along -axis in box2 coordinates
        cc = wp.vec3(0.0)
        cc[j1] = wp.where(a2[j1] >= 0.0, -box2_size[j1], box2_size[j1])
        cc[j2] = wp.where(a2[j2] >= 0.0, -box2_size[j2], box2_size[j2])
        if amb2 >= 0 and v2 != 0:
          cc[amb2] = -cc[amb2]
        c2 = rot @ cc + pos21

        # closest points between the two edge segments (directions are unit vectors)
        e = c2 - c1
        d1e = e[edge_i]  # d1 . e
        d2e = wp.dot(d2, e)
        s = float(0.0)
        if denom >= MJ_MINVAL:
          s = (d1e - b * d2e) / denom

        # clamp into the segments, letting each clamp re-solve the other parameter
        s = wp.clamp(s, -box1_size[edge_i], box1_size[edge_i])
        t = wp.clamp(b * s - d2e, -box2_size[edge_j], box2_size[edge_j])
        s = wp.clamp(d1e + b * t, -box1_size[edge_i], box1_size[edge_i])

        # c1[i] is zero, so the box1 witness is c1 with component i set to s
        p1 = c1
        p1[edge_i] = s
        p2 = c2 + d2 * t
        gap = p2 - p1
        gap2 = wp.dot(gap, gap)
        if gap2 < best_d2:
          best_d2 = gap2
          w1 = p1
          w2 = p2
          corner1, corner2 = int(0), int(0)
          for k in range(3):
            if c1[k] > 0.0:
              corner1 |= 1 << k
            if cc[k] > 0.0:
              corner2 |= 1 << k
          # Edge feature: separating-axis code and corner sign masks.
          feature = wp.vec3i(code, corner1, corner2)

    # signed distance along the axis
    dist = wp.dot(w2 - w1, axis)
    if dist > septol:
      return 0, contact_dist, contact_pos, contact_normal, candidates, feature

    # contact at the midpoint of the witness pair: for penetrating edges this is inside both
    # boxes; in the margin band it is midway between the two surfaces
    mid = 0.5 * (w1 + w2)

    contact_dist[0] = dist
    contact_pos[0] = box1_rot @ mid + box1_pos
    contact_normal = box1_rot @ axis
    candidates[0] = orientation
    return 1, contact_dist, contact_pos, contact_normal, candidates, feature

  # ------------------------------ stage 2b: face contact

  # reference box: owner of the winning face; incident box: the other one
  ref1 = code < 3  # is box1 the reference?
  a = wp.where(ref1, code, code - 3)  # face axis of the reference box
  sizeref = wp.where(ref1, box1_size, box2_size)
  sizeinc = wp.where(ref1, box2_size, box1_size)
  posref = wp.where(ref1, box1_pos, box2_pos)
  matref = wp.where(ref1, box1_rot, box2_rot)
  posoi = wp.where(ref1, pos21, pos12)  # incident center in reference frame

  # incident box axes in reference frame: rot maps box2 to box1, transpose maps box1 to box2;
  # rinc[r, c] = component r of incident axis c, in reference frame
  rinc = wp.where(ref1, rot, wp.transpose(rot))

  # face direction: +1 if the incident box lies along +a, else -1
  sgn = wp.where(posoi[a] >= 0.0, 1.0, -1.0)

  # incident face: the face of the incident box most opposed to the reference face normal
  binc = int(0)
  for k in range(1, 3):
    if wp.abs(rinc[a, k]) > wp.abs(rinc[a, binc]):
      binc = k
  tinc = wp.where(sgn * rinc[a, binc] > 0.0, -1.0, 1.0)  # sign making the incident normal oppose

  # Face feature: axis code, reference sign, and incident face (2 * axis + positive_sign).
  feature = wp.vec3i(code, int(sgn), 2 * binc + wp.where(tinc > 0.0, 1, 0))

  # corners of the incident face in reference frame, cyclic winding; the in-plane
  # coordinates are (x, y) = the two non-a reference axes, z is the signed distance
  # above the reference face plane (negative = inside the reference box)
  ax = (a + 1) % 3
  ay = (a + 2) % 3
  bu = (binc + 1) % 3
  bv = (binc + 2) % 3

  # face center and in-face half-edge offsets, in the projected (x, y, z) coordinates
  coords = wp.vec3i(ax, ay, a)
  cx = wp.vec3(0.0)
  du = wp.vec3(0.0)
  dv = wp.vec3(0.0)
  for r in range(3):
    c = coords[r]
    cx[r] = posoi[c] + tinc * sizeinc[binc] * rinc[c, binc]
    du[r] = sizeinc[bu] * rinc[c, bu]
    dv[r] = sizeinc[bv] * rinc[c, bv]
  cx[2] = sgn * cx[2] - sizeref[a]
  du[2] = du[2] * sgn
  dv[2] = dv[2] * sgn

  # corner signs (su, sv): (1, 1), (-1, 1), (-1, -1), (1, -1)
  poly = mat83()
  poly_candidates = vec8i(-1)
  for k in range(4):
    su = wp.where(k == 0 or k == 3, 1.0, -1.0)
    sv = wp.where(k < 2, 1.0, -1.0)
    poly[k] = cx + su * du + sv * dv
    poly_candidates[k] = (1 << k) | (1 << ((k + 3) % 4))

  # clip against the four side planes of the reference face
  nvert = int(4)
  nvert, poly, poly_candidates = _box_box_clip(nvert, poly, poly_candidates, 0, 1.0, sizeref[ax])
  nvert, poly, poly_candidates = _box_box_clip(nvert, poly, poly_candidates, 0, -1.0, sizeref[ax])
  nvert, poly, poly_candidates = _box_box_clip(nvert, poly, poly_candidates, 1, 1.0, sizeref[ay])
  nvert, poly, poly_candidates = _box_box_clip(nvert, poly, poly_candidates, 1, -1.0, sizeref[ay])

  # accept vertices within the margin band, dropping near-duplicates produced by clipping
  # at polygon corners; duplicate radius is relative to the reference face scale; accepted
  # vertices are staged in contact_pos (reference-frame coordinates)
  naccept = int(0)
  dupe2 = _BOXBOX_DUPEPS * (sizeref[ax] * sizeref[ax] + sizeref[ay] * sizeref[ay])
  for k in range(nvert):
    if poly[k, 2] > margin:
      continue
    dupe = bool(False)
    for q in range(naccept):
      dx = contact_pos[q, 0] - poly[k, 0]
      dy = contact_pos[q, 1] - poly[k, 1]
      if dx * dx + dy * dy < dupe2:
        dupe = True
        break
    if not dupe:
      contact_pos[naccept] = poly[k]
      candidates[naccept] = poly_candidates[k]
      naccept += 1

  if naccept == 0:
    return 0, contact_dist, contact_pos, contact_normal, candidates, feature

  # world normal points from geom1 to geom2: along +sgn * a of the reference frame when box1
  # is the reference, opposite when box2 is
  nsign = wp.where(ref1, sgn, -sgn)
  contact_normal = nsign * wp.vec3(matref[0, a], matref[1, a], matref[2, a])

  for k in range(naccept):
    v = contact_pos[k]

    # contact position: on the clipped incident polygon in (x, y), midway between the
    # reference face plane and the incident surface along the face axis
    posc = wp.vec3(0.0)
    posc[ax] = v[0]
    posc[ay] = v[1]
    posc[a] = sgn * (sizeref[a] + 0.5 * v[2])

    contact_dist[k] = v[2]
    contact_pos[k] = matref @ posc + posref

  return naccept, contact_dist, contact_pos, contact_normal, candidates, feature


@wp.func
def sphere_box(
  # In:
  sphere_pos: wp.vec3,
  sphere_radius: float,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Core contact geometry calculation for sphere-box collision.

  Args:
    sphere_pos: Center position of the sphere.
    sphere_radius: Radius of the sphere.
    box_pos: Center position of the box.
    box_rot: Rotation matrix of the box.
    box_size: Half-extents of the box along each axis.

  Returns:
    - Vector of contact distances.
    - Contact positions.
    - Contact normal vectors.
  """
  center = wp.transpose(box_rot) @ (sphere_pos - box_pos)
  dist, pos, normal = _sphere_box_local(center, sphere_radius, box_size)
  return dist, box_pos + box_rot @ pos, box_rot @ normal


@wp.func
def _sphere_box_local(center: wp.vec3, sphere_radius: float, box_size: wp.vec3) -> Tuple[float, wp.vec3, wp.vec3]:
  """Sphere-box contact with the sphere center, position and normal in the box frame."""
  clamped = wp.max(-box_size, wp.min(box_size, center))
  clamped_dir, dist = normalize_with_norm(clamped - center)

  # sphere center inside box
  if dist <= MJ_MINVAL:
    closest = 2.0 * (box_size[0] + box_size[1] + box_size[2])
    k = wp.int32(0)
    for i in range(6):
      face_dist = wp.abs(wp.where(i % 2, 1.0, -1.0) * box_size[i // 2] - center[i // 2])
      if closest > face_dist:
        closest = face_dist
        k = i

    nearest = wp.vec3(0.0)
    nearest[k // 2] = wp.where(k % 2, -1.0, 1.0)
    pos = center + nearest * (sphere_radius - closest) / 2.0
    contact_normal = nearest
    contact_distance = -closest - sphere_radius

  else:
    deepest = center + clamped_dir * sphere_radius
    pos = 0.5 * (clamped + deepest)
    contact_normal = clamped_dir
    contact_distance = dist - sphere_radius

  return contact_distance, pos, contact_normal


@wp.func
def _segment_box_depth(p: wp.vec3, u: wp.vec3, half_length: float, h: wp.vec3) -> Tuple[float, wp.vec3]:
  """Depth of segment p + t*u, |t| <= half_length, inside box [-h, h], and exit direction.

  Nearest plane of the zonotope box - segment (normals e_i, e_i x u); not positive if they do
  not intersect.
  """
  depth = float(MJ_MAXVAL)
  n = wp.vec3()
  for k in range(wp.static(6)):
    c = wp.vec3()
    c[k % 3] = 1.0
    norm = float(1.0)
    if k >= 3:
      c, norm = normalize_with_norm(wp.cross(c, u))
    cp = wp.dot(c, p)
    d = wp.abs(h[0] * c[0]) + wp.abs(h[1] * c[1]) + wp.abs(h[2] * c[2]) + half_length * wp.abs(wp.dot(c, u)) - wp.abs(cp)
    if norm >= MJ_MINVAL and d < depth:
      depth = d
      n = wp.where(cp < 0.0, -c, c)
  return depth, n


@wp.func
def capsule_box_shift(
  # In:
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_radius: float,
  capsule_half_length: float,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
) -> Tuple[wp.vec3, float, wp.vec3]:
  """Shift an intersecting capsule centerline outside the box before finding witnesses."""
  boxmatT = wp.transpose(box_rot)
  pos = boxmatT @ (capsule_pos - box_pos)
  axis = boxmatT @ capsule_axis
  depth, normal = _segment_box_depth(pos, axis, capsule_half_length, box_size)
  shift = wp.where(depth > 0.0, depth + capsule_radius, 0.0)
  offset = box_rot @ normal * shift
  return capsule_pos + offset, shift, 0.5 * offset


@wp.func
def capsule_box_witness(
  # In:
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_half_length: float,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
) -> Tuple[wp.vec2, wp.vec3i]:
  """Core witness calculation for capsule-box collision.

  Args:
    capsule_pos: Center position of the capsule.
    capsule_axis: Axis direction of the capsule.
    capsule_half_length: Half length of the capsule.
    box_pos: Center position of the box.
    box_rot: Rotation matrix of the box.
    box_size: Half-extents of the box along each axis.

  Returns:
    - Primary segment coordinate and second-contact offset (-4 if absent), in half-length units.
    - Collision type, box corner or face axis, and box edge axis.
  """
  # Based on the mjc implementation
  boxmatT = wp.transpose(box_rot)
  pos = boxmatT @ (capsule_pos - box_pos)
  axis = boxmatT @ capsule_axis

  halfaxis = axis * capsule_half_length  # halfaxis is the capsule direction

  # keep track of closest point
  bestdist = wp.float32(1.0e32)
  bestsegmentpos = wp.float32(-12)

  # cltype: encoded collision configuration
  # Negative types select the capsule endpoints (-3/-1); -4 marks no witness.
  # cltype / 3 == 0 : lower corner is closest to the capsule
  #            == 2 : upper corner is closest to the capsule
  #            == 1 : middle of the edge is closest to the capsule
  # cltype % 3 == 0 : lower corner is closest to the box
  #            == 2 : upper corner is closest to the box
  #            == 1 : middle of the capsule is closest to the box
  cltype = wp.int32(-4)

  # clface: index of the closest face of the box to the capsule
  # -1: no face is closest (edge or corner is closest)
  # 0, 1, 2: index of the axis perpendicular to the closest face
  clface = wp.int32(-12)

  # first: consider cases where a face of the box is closest
  for i in range(-1, 2, 2):
    axisTip = pos + wp.float32(i) * halfaxis
    boxPoint = wp.vec3(axisTip)

    n_out = wp.int32(0)
    ax_out = wp.int32(-1)

    for j in range(3):
      if boxPoint[j] < -box_size[j]:
        n_out += 1
        ax_out = j
        boxPoint[j] = -box_size[j]
      elif boxPoint[j] > box_size[j]:
        n_out += 1
        ax_out = j
        boxPoint[j] = box_size[j]

    if n_out > 1:
      continue

    dist = wp.length_sq(boxPoint - axisTip)

    if dist < bestdist:
      bestdist = dist
      bestsegmentpos = wp.float32(i)
      cltype = -2 + i
      clface = ax_out

  # second: consider cases where an edge of the box is closest
  clcorner = wp.int32(-123)  # which corner is the closest
  cledge = wp.int32(-123)  # which axis
  bestboxpos = wp.float32(0.0)

  for i in range(8):
    for j in range(3):
      if (i & (1 << j)) != 0:
        continue

      c2 = wp.int32(-123)

      # box_pt is the starting point (corner) on the box
      box_pt = wp.cw_mul(
        wp.vec3(
          wp.where(i & 1, 1.0, -1.0),
          wp.where(i & 2, 1.0, -1.0),
          wp.where(i & 4, 1.0, -1.0),
        ),
        box_size,
      )
      box_pt[j] = 0.0

      # find closest point between capsule and the edge
      dif = box_pt - pos

      u = -box_size[j] * dif[j]
      v = wp.dot(halfaxis, dif)
      ma = box_size[j] * box_size[j]
      mb = -box_size[j] * halfaxis[j]
      mc = capsule_half_length * capsule_half_length
      det = ma * mc - mb * mb
      if wp.abs(det) < MJ_MINVAL:
        continue

      idet = 1.0 / det
      # sX : X=1 means middle of segment. X=0 or 2 one or the other end

      x1 = wp.float32((mc * u - mb * v) * idet)
      x2 = wp.float32((ma * v - mb * u) * idet)

      s1 = wp.int32(1)
      s2 = wp.int32(1)

      if x1 > 1:
        x1 = 1.0
        s1 = 2
        x2 = safe_div(v - mb, mc)
      elif x1 < -1:
        x1 = -1.0
        s1 = 0
        x2 = safe_div(v + mb, mc)

      x2_over = x2 > 1.0
      if x2_over or x2 < -1.0:
        if x2_over:
          x2 = 1.0
          s2 = 2
          x1 = safe_div(u - mb, ma)
        else:
          x2 = -1.0
          s2 = 0
          x1 = safe_div(u + mb, ma)

        if x1 > 1:
          x1 = 1.0
          s1 = 2
        elif x1 < -1:
          x1 = -1.0
          s1 = 0

      dif -= halfaxis * x2
      dif[j] += box_size[j] * x1

      # encode relative positions of the closest points
      ct = s1 * 3 + s2

      dif_sq = wp.length_sq(dif)
      if dif_sq < bestdist - MJ_MINVAL:
        bestdist = dif_sq
        bestsegmentpos = x2
        bestboxpos = x1
        # ct<6 means closest point on box is at lower end or middle of edge
        c2 = ct // 6

        clcorner = i + (1 << j) * c2  # index of closest box corner
        cledge = j  # axis index of closest box edge
        cltype = ct  # encoded collision configuration

  secondpos = wp.float32(-4.0)
  if cltype == -4:  # invalid type
    return wp.vec2(0.0, secondpos), wp.vec3i(-4, 0, 0)

  feature = wp.vec3i(cltype, wp.where(cltype < 0, clface, clcorner), wp.max(cledge, 0))
  secondpos = _capsule_box_secondary(pos, axis, halfaxis, box_size, bestsegmentpos, bestboxpos, feature)
  return wp.vec2(bestsegmentpos, secondpos), feature


@wp.func
def _capsule_box_secondary(
  # In:
  pos: wp.vec3,
  axis: wp.vec3,
  halfaxis: wp.vec3,
  box_size: wp.vec3,
  bestsegmentpos: float,
  bestboxpos: float,
  feature: wp.vec3i,
) -> float:
  """Computes the second-contact offset for the selected capsule-box feature."""
  cltype, clcorner, cledge = feature[0], feature[1], feature[2]
  clface = clcorner  # For face contacts, feature[1] stores the face axis.
  axisdir = wp.int32(halfaxis[0] > 0.0) + 2 * wp.int32(halfaxis[1] > 0.0) + 4 * wp.int32(halfaxis[2] > 0.0)
  secondpos = wp.float32(-4.0)

  if cltype >= 0 and cltype // 3 != 1:  # closest to a corner of the box
    c1 = axisdir ^ clcorner
    # Calculate relative orientation between capsule and corner
    # There are two possible configurations:
    # 1. Capsule axis points toward/away from corner
    # 2. Capsule axis aligns with a face or edge
    if c1 != 0 and c1 != 7:  # create second contact point
      if c1 == 1 or c1 == 2 or c1 == 4:
        mul = 1
      else:
        mul = -1
        c1 = 7 - c1

      # c1 has one set bit; it identifies the axis relative to this corner.
      if c1 == 1:
        ax = 0
      elif c1 == 2:
        ax = 1
      else:
        ax = 2
      ax1 = (ax + 1) % 3
      ax2 = (ax + 2) % 3

      if axis[ax] * axis[ax] > 0.5:  # second point along the edge of the box
        m = 2.0 * safe_div(box_size[ax], wp.abs(halfaxis[ax]))
        secondpos = min(1.0 - wp.float32(mul) * bestsegmentpos, m)
      else:  # second point along a face of the box
        # check for overshoot again
        m = 2.0 * min(
          safe_div(box_size[ax1], wp.abs(halfaxis[ax1])),
          safe_div(box_size[ax2], wp.abs(halfaxis[ax2])),
        )
        secondpos = -min(1.0 + wp.float32(mul) * bestsegmentpos, m)
      secondpos *= wp.float32(mul)

  elif cltype >= 0:  # we are on box's edge
    # Calculate relative orientation between capsule and edge
    # Two possible configurations:
    # - T configuration: c1 = 2^n (no additional contacts)
    # - X configuration: c1 != 2^n (potential additional contacts)
    c1 = axisdir ^ clcorner
    c1 &= 7 - (1 << cledge)  # mask out edge axis to determine configuration

    if c1 == 1 or c1 == 2 or c1 == 4:  # create second contact point
      ax = cledge
      ax1 = (ax + 1) % 3
      ax2 = (ax + 2) % 3

      # find which face the capsule has a lower angle, and switch the axis
      if wp.abs(axis[ax1]) > wp.abs(axis[ax2]):
        ax1 = ax2
      ax2 = 3 - ax - ax1

      # mul determines direction along capsule axis for second contact point
      if c1 & (1 << ax2):
        mul = 1
        secondpos = 1.0 - bestsegmentpos
      else:
        mul = -1
        secondpos = 1.0 + bestsegmentpos

      # now find out whether we point towards the opposite side or towards one of the sides
      # and also find the farthest point along the capsule that is above the box

      e1 = 2.0 * safe_div(box_size[ax2], wp.abs(halfaxis[ax2]))
      secondpos = min(e1, secondpos)

      if ((axisdir & (1 << ax)) != 0) == ((c1 & (1 << ax2)) != 0):
        e2 = 1.0 - bestboxpos
      else:
        e2 = 1.0 + bestboxpos

      e1 = box_size[ax] * safe_div(e2, wp.abs(halfaxis[ax]))

      secondpos = min(e1, secondpos)
      secondpos *= wp.float32(mul)

  elif cltype < 0:
    # similarly we handle the case when one capsule's end is closest to a face of the box
    # and find where is the other end pointing to and clamping to the farthest point
    # of the capsule that's above the box
    # if the closest point is inside the box there's no need for a second point

    if clface != -1:  # create second contact point
      mul = wp.where(cltype == -3, 1, -1)
      secondpos = 2.0

      tmp1 = pos - halfaxis * wp.float32(mul)

      for i in range(3):
        if i != clface:
          ha_r = safe_div(wp.float32(mul), halfaxis[i])
          e1 = (box_size[i] - tmp1[i]) * ha_r
          if 0 < e1 and e1 < secondpos:
            secondpos = e1

          e1 = (-box_size[i] - tmp1[i]) * ha_r
          if 0 < e1 and e1 < secondpos:
            secondpos = e1

      secondpos *= wp.float32(mul)

  return secondpos


@wp.func
def _capsule_box_contact(
  # In:
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_radius: float,
  capsule_half_length: float,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
  segment: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Evaluates sphere-box contact at one coordinate along the capsule segment."""
  boxmatT = wp.transpose(box_rot)
  pos = boxmatT @ (capsule_pos - box_pos)
  halfaxis = (boxmatT @ capsule_axis) * capsule_half_length
  # Stay in the box frame: a sphere center built in world coordinates rounds at the scale of
  # the world position, so contacts would lose precision away from the origin.
  dist, position, normal = _sphere_box_local(pos + halfaxis * segment, capsule_radius, box_size)
  return dist, box_pos + box_rot @ position, box_rot @ normal


@wp.func
def capsule_box(
  # In:
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_radius: float,
  capsule_half_length: float,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
) -> Tuple[wp.vec2, mat23, mat23]:
  """Core contact geometry calculation for capsule-box collision."""
  capsule_pos, shift, back = capsule_box_shift(
    capsule_pos, capsule_axis, capsule_radius, capsule_half_length, box_pos, box_rot, box_size
  )
  segment, feature = capsule_box_witness(capsule_pos, capsule_axis, capsule_half_length, box_pos, box_rot, box_size)
  if feature[0] == -4:
    return wp.vec2(MJ_MAXVAL), mat23(), mat23()

  dist1, pos1, normal1 = _capsule_box_contact(
    capsule_pos, capsule_axis, capsule_radius, capsule_half_length, box_pos, box_rot, box_size, segment[0]
  )
  dist2 = float(MJ_MAXVAL)
  pos2 = wp.vec3()
  normal2 = wp.vec3()
  if segment[1] > -3.0:
    dist2, pos2, normal2 = _capsule_box_contact(
      capsule_pos,
      capsule_axis,
      capsule_radius,
      capsule_half_length,
      box_pos,
      box_rot,
      box_size,
      segment[0] + segment[1],
    )

  dist1 -= shift
  pos1 -= back
  if segment[1] > -3.0:
    dist2 -= shift
    pos2 -= back

  return (
    wp.vec2(dist1, dist2),
    mat23(pos1[0], pos1[1], pos1[2], pos2[0], pos2[1], pos2[2]),
    mat23(normal1[0], normal1[1], normal1[2], normal2[0], normal2[1], normal2[2]),
  )


@wp.func
def tri_weights(p: wp.vec3, a: wp.vec3, b: wp.vec3, c: wp.vec3) -> wp.vec3:
  """Barycentric weights of the closest point on triangle abc to p.

  Port of mjc_triWeights from engine_collision_primitive.c.

  Args:
    p: Query point.
    a: Triangle vertex positions.
    b: Triangle vertex positions.
    c: Triangle vertex positions.

  Returns:
    Barycentric weights of the closest point, ordered as (a, b, c).
  """
  # compute barycentric coordinates via Voronoi regions (See Ericson 5.1.5)
  ab = b - a
  ac = c - a
  ap = p - a
  bp = p - b
  cp = p - c

  dot1 = wp.dot(ab, ap)
  dot2 = wp.dot(ac, ap)
  dot3 = wp.dot(ab, bp)
  dot4 = wp.dot(ac, bp)
  dot5 = wp.dot(ab, cp)
  dot6 = wp.dot(ac, cp)

  # vertex region outside a
  if dot1 <= 0.0 and dot2 <= 0.0:
    return wp.vec3(1.0, 0.0, 0.0)

  # vertex region outside b
  if dot3 >= 0.0 and dot4 <= dot3:
    return wp.vec3(0.0, 1.0, 0.0)

  # vertex region outside c
  if dot6 >= 0.0 and dot5 <= dot6:
    return wp.vec3(0.0, 0.0, 1.0)

  # signed areas of pbc, pca, pab scaled by 4 * area(abc)
  va = dot3 * dot6 - dot5 * dot4
  vb = dot5 * dot2 - dot1 * dot6
  vc = dot1 * dot4 - dot3 * dot2

  # edge region ab
  if vc <= 0.0 and dot1 >= 0.0 and dot3 <= 0.0 and dot1 > dot3:
    t = dot1 / (dot1 - dot3)
    return wp.vec3(1.0 - t, t, 0.0)

  # edge region ac
  if vb <= 0.0 and dot2 >= 0.0 and dot6 <= 0.0 and dot2 > dot6:
    t = dot2 / (dot2 - dot6)
    return wp.vec3(1.0 - t, 0.0, t)

  # edge region bc
  d43 = dot4 - dot3
  d56 = dot5 - dot6
  if va <= 0.0 and d43 >= 0.0 and d56 >= 0.0 and d43 + d56 > 0.0:
    t = d43 / (d43 + d56)
    return wp.vec3(0.0, 1.0 - t, t)

  # face region abc
  denom = va + vb + vc

  # collapsed or needle triangle: the areas are rounding noise, project onto the longest edge
  nrm = wp.cross(ab, ac)
  bc = c - b
  ab2 = wp.dot(ab, ab)
  ac2 = wp.dot(ac, ac)
  bc2 = wp.dot(bc, bc)
  lmax2 = wp.max(ab2, wp.max(ac2, bc2))
  if denom <= 0.0 or wp.dot(nrm, nrm) <= 1e-5 * lmax2 * lmax2:
    if ab2 >= ac2 and ab2 >= bc2:
      s = wp.clamp(safe_div(dot1, ab2), 0.0, 1.0)
      return wp.vec3(1.0 - s, s, 0.0)
    elif ac2 >= bc2:
      s = wp.clamp(dot2 / ac2, 0.0, 1.0)
      return wp.vec3(1.0 - s, 0.0, s)
    else:
      s = wp.clamp(d43 / bc2, 0.0, 1.0)
      return wp.vec3(0.0, 1.0 - s, s)

  inv = 1.0 / denom
  t = vb * inv
  u = vc * inv
  return wp.vec3(1.0 - t - u, t, u)


@wp.func
def sphere_triangle(
  # In:
  sphere_pos: wp.vec3,
  sphere_radius: float,
  t1: wp.vec3,
  t2: wp.vec3,
  t3: wp.vec3,
  tri_radius: float,
  margin: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Core contact geometry calculation for sphere-triangle collision.

  Port of sphereTriangle from engine_collision_flex.c.

  Args:
    sphere_pos: Center position of the sphere.
    sphere_radius: Radius of the sphere.
    t1: Triangle vertex positions.
    t2: Triangle vertex positions.
    t3: Triangle vertex positions.
    tri_radius: Triangle (flex element) radius.
    margin: Collision margin for filtering contacts.

  Returns:
    - Contact distance (MJ_MAXVAL if no collision).
    - Contact position.
    - Contact normal vector.
  """
  s = sphere_pos - t1
  u1 = t2 - t1
  u2 = t3 - t1
  w = tri_weights(s, wp.vec3(0.0), u1, u2)
  if w[0] > 0.0 and w[1] > 0.0 and w[2] > 0.0:
    n = wp.cross(u1, u2)
    n2 = wp.dot(n, n)
    if n2 > _BOXBOX_PAREPS * wp.dot(u1, u1) * wp.dot(u2, u2):
      nh = n / wp.sqrt(n2)
      q = s - wp.dot(nh, s) * nh
    else:
      q = w[1] * u1 + w[2] * u2
  else:
    q = w[1] * u1 + w[2] * u2

  nrm, dist = normalize_with_norm(q - s)
  if dist < MJ_MINVAL:
    nrm = wp.vec3(1.0, 0.0, 0.0)
  dist -= sphere_radius + tri_radius
  if dist > margin:
    return MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  pos = s + nrm * (sphere_radius + 0.5 * dist)
  return dist, pos + t1, nrm


@wp.func
def box_triangle_sat(
  # In:
  v0: wp.vec3,
  v1: wp.vec3,
  v2: wp.vec3,
  box_size: wp.vec3,
  tri_radius: float,
  margin: float,
  nbr_mask: int,
) -> Tuple[bool, bool, bool, bool, float, float, wp.vec3, int, int]:
  """13-axis box-local SAT for box-triangle collision.

  Args:
    v0: First triangle vertex in box-local coordinates.
    v1: Second triangle vertex in box-local coordinates.
    v2: Third triangle vertex in box-local coordinates.
    box_size: Half-sizes of the box.
    tri_radius: Triangle (flex element) radius.
    margin: Collision margin.
    nbr_mask: 3-bit mask; bit k is 1 if Stencil2D edge k has a neighbour triangle.

  Returns:
    - separated: True if strictly separated beyond tri_radius + margin.
    - regime2: True if core shapes intersect or touch within rounding.
    - valid_tri: True if the triangle has non-degenerate area.
    - plane_straddles: True if the box straddles the triangle plane.
    - touch: Relative touching tolerance in box-local units.
    - best_gap: Signed separation along the winning regime-2 exit axis.
    - best_axis: Unit winning regime-2 exit axis in box-local frame (box to tri).
    - best_kind: 0 = box face, 1 = triangle normal, 2 = box edge x triangle edge.
    - best_idx: Packed feature index (6*imin + 2*j + si for kind 0, 3*a + k for kind 2).
  """
  rbound = tri_radius + margin
  scale = wp.max(box_size[0], wp.max(box_size[1], box_size[2]))
  scale = wp.max(scale, wp.max(wp.abs(v0[0]), wp.max(wp.abs(v0[1]), wp.abs(v0[2]))))
  scale = wp.max(scale, wp.max(wp.abs(v1[0]), wp.max(wp.abs(v1[1]), wp.abs(v1[2]))))
  scale = wp.max(scale, wp.max(wp.abs(v2[0]), wp.max(wp.abs(v2[1]), wp.abs(v2[2]))))
  touch = _BOXBOX_SEPEPS * scale

  maxgap = -MJ_MAXVAL
  best_gap = -MJ_MAXVAL
  best_axis = wp.vec3(-1.0, 0.0, 0.0)
  best_kind = int(0)
  best_idx = int(0)

  # 6 box face axes (- before + on exact ties)
  for j in range(3):
    for si in range(2):
      s = -1.0 if si == 0 else 1.0
      imin = int(0)
      gmin = s * v0[j]
      val1 = s * v1[j]
      if val1 < gmin:
        gmin = val1
        imin = 1
      val2 = s * v2[j]
      if val2 < gmin:
        gmin = val2
        imin = 2
      gap = gmin - box_size[j]
      if gap > rbound:
        return True, False, False, False, touch, best_gap, best_axis, best_kind, best_idx
      if gap > maxgap:
        maxgap = gap
      if gap > best_gap:
        best_gap = gap
        best_axis = wp.vec3(0.0)
        best_axis[j] = s
        best_kind = 0
        best_idx = 6 * imin + 2 * j + si

  # triangle plane normal (+-N) with full 3-vertex projection
  e1 = v1 - v0
  e2 = v2 - v0
  tn = wp.cross(e1, e2)
  tn2 = wp.dot(tn, tn)
  valid_tri = tn2 > _BOXBOX_PAREPS * wp.dot(e1, e1) * wp.dot(e2, e2)
  plane_straddles = bool(False)
  if valid_tri:
    nh = tn / wp.sqrt(tn2)
    rho = box_size[0] * wp.abs(nh[0]) + box_size[1] * wp.abs(nh[1]) + box_size[2] * wp.abs(nh[2])
    p0 = wp.dot(nh, v0)
    p1 = wp.dot(nh, v1)
    p2 = wp.dot(nh, v2)
    pmin = wp.min(p0, wp.min(p1, p2))
    pmax = wp.max(p0, wp.max(p1, p2))
    plane_straddles = pmin <= rho and pmax >= -rho
    for si in range(2):
      s = -1.0 if si == 0 else 1.0
      gap = (-pmax - rho) if si == 0 else (pmin - rho)
      if gap > rbound:
        return True, False, valid_tri, plane_straddles, touch, best_gap, best_axis, best_kind, best_idx
      if gap > maxgap:
        maxgap = gap
      if gap > best_gap:
        best_gap = gap
        best_axis = nh * s
        best_kind = 1
        best_idx = 0

  best_face_gap = best_gap
  best_face_axis = best_axis
  best_face_kind = best_kind
  best_face_idx = best_idx

  # 9 edge-cross axes: box axis a x Stencil2D triangle edge k
  ak = int(0)
  while ak < 9:
    a = ak // 3
    k = ak % 3
    ak += 1
    b = (a + 1) % 3
    c = (a + 2) % 3
    te0 = v1 if k == 0 else (v2 if k == 1 else v0)
    te1 = v2 if k == 0 else (v0 if k == 1 else v1)
    opp = v0 if k == 0 else (v1 if k == 1 else v2)
    f = te1 - te0
    ax = wp.vec3(0.0)
    ax[b] = -f[c]
    ax[c] = f[b]
    ax2 = ax[b] * ax[b] + ax[c] * ax[c]
    if ax2 <= _BOXBOX_PAREPS * wp.dot(f, f):
      continue
    inv = 1.0 / wp.sqrt(ax2)
    ax[b] *= inv
    ax[c] *= inv
    rho = box_size[b] * wp.abs(ax[b]) + box_size[c] * wp.abs(ax[c])
    pe0 = wp.dot(ax, te0)
    pe1 = wp.dot(ax, te1)
    peo = wp.dot(ax, opp)
    pmin = wp.min(peo, wp.min(pe0, pe1))
    pmax = wp.max(peo, wp.max(pe0, pe1))
    is_boundary = (nbr_mask & (1 << k)) == 0
    for si in range(2):
      s = -1.0 if si == 0 else 1.0
      gap = (-pmax - rho) if si == 0 else (pmin - rho)
      if gap > rbound:
        return True, False, valid_tri, plane_straddles, touch, best_gap, best_axis, best_kind, best_idx
      if gap > maxgap:
        maxgap = gap
      # only edges whose edge (not opposite vertex) is supporting can win regime 2; an interior
      # edge is not an exit, it can only win by separating the cores
      if (is_boundary or gap > 0.0) and s * (peo - pe0) >= -touch:
        thresh = best_gap + _BOXBOX_EDGEBIAS * (-best_face_gap) if (best_kind != 2 and best_face_gap < 0.0) else best_gap
        if gap > thresh:
          best_gap = gap
          best_axis = ax * s
          best_kind = 2
          best_idx = 3 * a + k

  # substitute the best face axis when a winning edge axis is nearly parallel to it
  # (within ~8 degrees) unless the edge is better by 5% of face depth, matching box_box;
  # the axes are signed exit directions: a face axis pointing the opposite way is no substitute
  if (
    best_kind == 2
    and wp.dot(best_axis, best_face_axis) > 0.99
    and best_gap < best_face_gap + 0.05 * wp.abs(best_face_gap) + MJ_MINVAL
  ):
    best_kind = best_face_kind
    best_gap = best_face_gap
    best_axis = best_face_axis
    best_idx = best_face_idx

  return False, maxgap <= touch, valid_tri, plane_straddles, touch, best_gap, best_axis, best_kind, best_idx


@wp.func
def box_triangle_vertex(
  # In:
  v: wp.vec3,
  vert_world: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
  tri_radius: float,
  rbound: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Regime-1 exact clamped Euclidean distance from triangle vertex v to box."""
  p = wp.vec3(
    wp.clamp(v[0], -box_size[0], box_size[0]),
    wp.clamp(v[1], -box_size[1], box_size[1]),
    wp.clamp(v[2], -box_size[2], box_size[2]),
  )
  vec = v - p
  dst = wp.length(vec)
  if dst <= MJ_MINVAL or dst > rbound:
    return MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
  nrm = box_rot @ (vec / dst)
  dist = dst - tri_radius
  cpos = vert_world - nrm * (tri_radius + 0.5 * dist)
  return dist, cpos, nrm


@wp.func
def box_triangle_corner(
  # In:
  corner_idx: int,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
  v0: wp.vec3,
  v1: wp.vec3,
  v2: wp.vec3,
  tri_radius: float,
  rbound: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Regime-1 box corner vs. triangle in box-local coordinates."""
  corner = wp.vec3(
    box_size[0] if (corner_idx & 1) != 0 else -box_size[0],
    box_size[1] if (corner_idx & 2) != 0 else -box_size[1],
    box_size[2] if (corner_idx & 4) != 0 else -box_size[2],
  )
  w = tri_weights(corner, v0, v1, v2)
  q = w[0] * v0 + w[1] * v1 + w[2] * v2
  dif = q - corner
  dst = wp.length(dif)
  if dst > rbound:
    return MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
  nloc = wp.vec3(1.0, 0.0, 0.0) if dst < MJ_MINVAL else dif / dst
  dist = dst - tri_radius
  nrm = box_rot @ nloc
  cpos = box_pos + box_rot @ (corner + nloc * (0.5 * dist))
  return dist, cpos, nrm


@wp.func
def box_triangle_edge_pair(
  # In:
  a: int,
  k: int,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_rotT: wp.mat33,
  box_size: wp.vec3,
  v0: wp.vec3,
  v1: wp.vec3,
  v2: wp.vec3,
  tri_radius: float,
  rbound: float,
  touch: float,
  valid_tri: bool,
  plane_straddles: bool,
  has_nbr: bool,
  nbr_world: wp.vec3,
) -> Tuple[int, wp.vec2, mat23, mat23]:
  """Regime-1 support box-edge (axis a) x Stencil2D triangle edge k with normal-cone test."""
  dists = wp.vec2(MJ_MAXVAL, MJ_MAXVAL)
  poss = mat23()
  nrms = mat23()

  b = (a + 1) % 3
  c = (a + 2) % 3
  te0 = v1 if k == 0 else (v2 if k == 1 else v0)
  te1 = v2 if k == 0 else (v0 if k == 1 else v1)
  f = te1 - te0
  ax = wp.vec3(0.0)
  ax[b] = -f[c]
  ax[c] = f[b]
  ax2 = ax[b] * ax[b] + ax[c] * ax[c]
  if ax2 <= _BOXBOX_PAREPS * wp.dot(f, f):
    return 0, dists, poss, nrms
  inv = 1.0 / wp.sqrt(ax2)
  ax[b] *= inv
  ax[c] *= inv
  if wp.dot(ax, te0) < 0.0:
    ax[b] = -ax[b]
    ax[c] = -ax[c]

  # ax is unit in the (b, c) plane, so at most one component can be <= _BOXBOX_SGNEPS
  amb_b = wp.abs(ax[b]) <= _BOXBOX_SGNEPS
  amb_c = wp.abs(ax[c]) <= _BOXBOX_SGNEPS
  ncand = 2 if (amb_b or amb_c) else 1
  sb0 = -1.0 if amb_b else (1.0 if ax[b] > 0.0 else -1.0)
  sc0 = -1.0 if amb_c else (1.0 if ax[c] > 0.0 else -1.0)

  cnt = int(0)
  ci = int(0)
  while ci < ncand:
    sb = (1.0 if ci == 1 else -1.0) if amb_b else sb0
    sc = (1.0 if ci == 1 else -1.0) if amb_c else sc0
    ci += 1

    be0 = wp.vec3(0.0)
    be1 = wp.vec3(0.0)
    be0[a] = -box_size[a]
    be1[a] = box_size[a]
    be0[b] = sb * box_size[b]
    be1[b] = sb * box_size[b]
    be0[c] = sc * box_size[c]
    be1[c] = sc * box_size[c]

    nseg, w0, _w1 = _segment_weights(be0, be1, te0, te1)
    if nseg != 1 or w0[0] <= MJ_MINVAL or w0[0] >= 1.0 - MJ_MINVAL or w0[1] <= MJ_MINVAL or w0[1] >= 1.0 - MJ_MINVAL:
      continue
    p = be0 + w0[0] * (be1 - be0)
    q = te0 + w0[1] * (te1 - te0)
    vec = q - p
    # normal-cone check: vec must point outward from the box edge
    if vec[b] * sb < -touch or vec[c] * sc < -touch:
      continue
    dst = wp.length(vec)
    if dst <= MJ_MINVAL or dst > rbound:
      continue
    nloc = vec / dst
    # skip interior edge pushed from the neighbour triangle's side when straddling plane
    if has_nbr and valid_tri and plane_straddles:
      nloc_nbr = box_rotT @ (nbr_world - box_pos)
      if wp.dot(nloc, nloc_nbr - q) < 0.0:
        continue
    dist = dst - tri_radius
    nrm = box_rot @ nloc
    cpos = box_pos + box_rot @ (q - nloc * (tri_radius + 0.5 * dist))
    dists[cnt] = dist
    poss[cnt] = cpos
    nrms[cnt] = nrm
    cnt += 1

  return cnt, dists, poss, nrms


@wp.func
def _clip_plane_slack(
  # In:
  nin: int,
  poly: mat83,
  normal: wp.vec3,
  point: wp.vec3,
  slack: float,
) -> Tuple[int, mat83]:
  """Clips a convex polygon against the half-space dot(normal, v - point) <= slack."""
  d = vec8()
  for k in range(nin):
    d[k] = wp.dot(normal, poly[k] - point) - slack

  out = mat83()
  nout = int(0)
  for k in range(nin):
    k1 = wp.where(k + 1 == nin, 0, k + 1)
    dp = d[k]
    dq = d[k1]

    # emit the vertex if inside
    if dp <= 0.0 and nout < _BOXBOX_MAXVERT:
      out[nout] = poly[k]
      nout += 1

    # emit the intersection if the edge strictly crosses the plane
    if ((dp < 0.0 and dq > 0.0) or (dp > 0.0 and dq < 0.0)) and nout < _BOXBOX_MAXVERT:
      out[nout] = poly[k] + (poly[k1] - poly[k]) * (dp / (dp - dq))
      nout += 1
  return nout, out


@wp.func
def _box_triangle_clip(
  # In:
  nin: int,
  poly: mat83,
  normal: wp.vec3,
  point: wp.vec3,
) -> Tuple[int, mat83]:
  """Clips a convex polygon against the half-space dot(normal, v - point) <= 0.

  Args:
    nin: Number of input vertices.
    poly: Input polygon vertices (one per row).
    normal: Outward normal of the half-space.
    point: Point on the boundary of the half-space.

  Returns:
    - Number of output vertices.
    - Output polygon vertices (one per row).
  """
  return _clip_plane_slack(nin, poly, normal, point, 0.0)


@wp.func
def box_triangle_regime2(
  # In:
  v0: wp.vec3,
  v1: wp.vec3,
  v2: wp.vec3,
  t1: wp.vec3,
  t2: wp.vec3,
  t3: wp.vec3,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
  tri_radius: float,
  margin: float,
  touch: float,
  best_gap: float,
  best_axis: wp.vec3,
  best_kind: int,
  best_idx: int,
) -> Tuple[int, vec8, mat83, wp.vec3]:
  """Regime-2 manifold for intersecting/touching box and triangle along best_axis."""
  dists = vec8(MJ_MAXVAL)
  poss = mat83()
  cnt = int(0)

  # winning box face of the SAT, if any
  best_imin = best_idx // 6
  best_j = (best_idx % 6) // 2
  best_s = 1.0 if (best_idx % 2) == 1 else -1.0

  # refine the box face depths: only the part of the triangle inside the lateral prism of a face
  # has to clear that face, the rest slides past the box (the SAT vertex projections overestimate
  # the depth); clip against the 4 side planes only, never against the face and its opposite
  face_poly = mat83()
  nface = int(0)

  # exit of the SAT: every refined face is compared with it, not with a face preferred to it
  # earlier, so that the result does not depend on the order of the faces
  sat_gap = best_gap
  sat_axis = best_axis
  sat_kind = best_kind
  j = int(0)
  while j < 3:
    ax0 = (j + 1) % 3
    ay0 = (j + 2) % 3
    poly = mat83()
    poly[0] = v0
    poly[1] = v1
    poly[2] = v2
    npoly = int(3)
    clip_candidates = vec8i(0)
    npoly, poly, _ = _box_box_clip(npoly, poly, clip_candidates, ax0, 1.0, box_size[ax0])
    npoly, poly, _ = _box_box_clip(npoly, poly, clip_candidates, ax0, -1.0, box_size[ax0])
    npoly, poly, _ = _box_box_clip(npoly, poly, clip_candidates, ay0, 1.0, box_size[ay0])
    npoly, poly, _ = _box_box_clip(npoly, poly, clip_candidates, ay0, -1.0, box_size[ay0])
    if npoly > 0:
      si = int(0)
      while si < 2:
        s = -1.0 if si == 0 else 1.0
        gmin = s * poly[0, j]
        m = int(1)
        while m < npoly:
          gmin = wp.min(gmin, s * poly[m, j])
          m += 1
        gap = gmin - box_size[j]

        # grazing cores: a prism part clear of its face is not an exit
        if gap <= touch:
          # the shallowest refined face wins if it is shallower than the exit of the SAT; if none
          # is, a refined face is preferred over a nearly parallel winning edge axis, as in the SAT
          prefer = sat_kind == 2 and s * sat_axis[j] > 0.99 and sat_gap < gap + 0.05 * wp.abs(gap) + MJ_MINVAL
          if gap > wp.max(best_gap, sat_gap) or (prefer and best_gap <= sat_gap):
            best_gap = gap
            best_axis = wp.vec3(0.0)
            best_axis[j] = s
            best_kind = 0
            best_j = j
            best_s = s
        si += 1

    # keep the clipped polygon of the winning face for the manifold
    if best_kind == 0 and best_j == j:
      face_poly = poly
      nface = npoly
    j += 1

  nrm = box_rot @ best_axis

  if best_kind == 0:
    # box face axis best_j with sign best_s: vertices of the triangle clipped to the face prism
    ax0 = (best_j + 1) % 3
    ay0 = (best_j + 2) % 3
    accepted = mat83()
    naccept = int(0)
    # clipped vertices are rounded relative to the size of the triangle, not of the box
    dupe2 = _BOXBOX_DUPEPS * (box_size[ax0] * box_size[ax0] + box_size[ay0] * box_size[ay0]) + touch * touch
    m = int(0)
    while m < nface and cnt < 8:
      q_loc = face_poly[m]
      dist = best_s * q_loc[best_j] - box_size[best_j] - tri_radius
      if dist <= margin:
        # vertices above each other along the face axis are one contact: keep the deepest
        idx = int(cnt)
        qa = int(0)
        while qa < naccept:
          dx = q_loc[ax0] - accepted[qa, ax0]
          dy = q_loc[ay0] - accepted[qa, ay0]
          if dx * dx + dy * dy <= dupe2:
            idx = qa
            break
          qa += 1
        if idx == cnt or dist < dists[idx]:
          if idx == cnt:
            accepted[naccept] = q_loc
            naccept += 1
            cnt += 1
          dists[idx] = dist
          poss[idx] = box_pos + box_rot @ q_loc - nrm * (tri_radius + 0.5 * dist)
      m += 1

    # fallback if the triangle misses the face prism: closest vertex found by the SAT
    if cnt == 0 and best_gap - tri_radius <= margin:
      dist = best_gap - tri_radius
      t_min = t1 if best_imin == 0 else (t2 if best_imin == 1 else t3)
      dists[0] = dist
      poss[0] = t_min - nrm * (tri_radius + 0.5 * dist)
      cnt = 1

  elif best_kind == 1:
    # triangle plane normal axis: emit box corners projecting inside triangle
    plane_d = wp.min(wp.dot(best_axis, v0), wp.min(wp.dot(best_axis, v1), wp.dot(best_axis, v2)))
    hmin = float(MJ_MAXVAL)
    i = int(0)
    while i < 8 and cnt < 8:
      corner = wp.vec3(
        box_size[0] if (i & 1) != 0 else -box_size[0],
        box_size[1] if (i & 2) != 0 else -box_size[1],
        box_size[2] if (i & 4) != 0 else -box_size[2],
      )
      i += 1
      h = plane_d - wp.dot(best_axis, corner)
      dist = h - tri_radius
      if dist > margin:
        continue
      q_proj = corner + best_axis * h
      w = tri_weights(q_proj, v0, v1, v2)
      q = w[0] * v0 + w[1] * v1 + w[2] * v2
      dif = q_proj - q
      if wp.dot(dif, dif) <= touch * touch:
        hmin = wp.min(hmin, h)
        dists[cnt] = dist
        poss[cnt] = box_pos + box_rot @ (corner + best_axis * (0.5 * dist))
        cnt += 1

    # the deepest box corner is not under the triangle: a box edge or face crosses the triangle
    # deeper than the corners above; add the deepest box point under the triangle
    if cnt < 8 and (cnt == 0 or hmin > best_gap + touch):
      # outward side planes of the prism that the triangle sweeps along the normal
      side = wp.mat33()
      k = int(0)
      while k < 3:
        e0 = v1 if k == 0 else (v2 if k == 1 else v0)
        e1 = v2 if k == 0 else (v0 if k == 1 else v1)
        opp = v0 if k == 0 else (v1 if k == 1 else v2)
        side_k = wp.cross(e1 - e0, best_axis)
        if wp.dot(side_k, opp - e0) > 0.0:
          side_k = -side_k
        side[k] = side_k
        k += 1

      # the point is on a box face that the normal points out of: clip each of them to the
      # prism, starting with the most aligned one, which keeps a point as deep as on the others
      fj = int(0)
      if wp.abs(best_axis[1]) > wp.abs(best_axis[0]) + _BOXBOX_SGNEPS:
        fj = 1
      if wp.abs(best_axis[2]) > wp.abs(best_axis[fj]) + _BOXBOX_SGNEPS:
        fj = 2
      hdeep = float(MJ_MAXVAL)
      xdeep = wp.vec3(0.0)
      ndeep = int(0)
      jj = int(0)
      while jj < 3:
        j = (fj + jj) % 3
        jj += 1
        if wp.abs(best_axis[j]) <= _BOXBOX_SGNEPS:
          continue
        ja = (j + 1) % 3
        jb = (j + 2) % 3
        ic = int(0)
        while ic < 4:
          p = wp.vec3(0.0)
          p[j] = box_size[j] if best_axis[j] > 0.0 else -box_size[j]
          p[ja] = box_size[ja] if (ic == 1 or ic == 2) else -box_size[ja]
          p[jb] = box_size[jb] if ic >= 2 else -box_size[jb]
          face_poly[ic] = p
          ic += 1
        nface = int(4)
        k = int(0)
        while k < 3:
          e0 = v1 if k == 0 else (v2 if k == 1 else v0)
          nface, face_poly = _box_triangle_clip(nface, face_poly, side[k], e0)
          k += 1

        # deepest vertices of the clipped face, averaged if several are equally deep
        hface = float(MJ_MAXVAL)
        m = int(0)
        while m < nface:
          hface = wp.min(hface, plane_d - wp.dot(best_axis, face_poly[m]))
          m += 1
        if hface >= hdeep - touch:
          continue
        hdeep = hface
        ndeep = int(0)
        xdeep = wp.vec3(0.0)
        m = int(0)
        while m < nface:
          if plane_d - wp.dot(best_axis, face_poly[m]) <= hdeep + touch:
            xdeep += face_poly[m]
            ndeep += 1
          m += 1

      if ndeep > 0 and hdeep < hmin - touch and hdeep - tri_radius <= margin:
        dist = hdeep - tri_radius
        dists[cnt] = dist
        poss[cnt] = box_pos + box_rot @ (xdeep / float(ndeep) + best_axis * (0.5 * dist))
        cnt += 1
      elif cnt == 0 and best_gap - tri_radius <= margin:
        # fallback if no box face is under the triangle: point of the triangle closest to the
        # deepest box corner
        deep = wp.vec3(
          box_size[0] if best_axis[0] >= 0.0 else -box_size[0],
          box_size[1] if best_axis[1] >= 0.0 else -box_size[1],
          box_size[2] if best_axis[2] >= 0.0 else -box_size[2],
        )
        w = tri_weights(deep, v0, v1, v2)
        q_loc = w[0] * v0 + w[1] * v1 + w[2] * v2
        dist = best_gap - tri_radius
        dists[0] = dist
        poss[0] = box_pos + box_rot @ q_loc - nrm * (tri_radius + 0.5 * dist)
        cnt = 1

  else:
    # edge axis: box edge along best_a x triangle edge best_k
    dist = best_gap - tri_radius
    if dist <= margin:
      a = best_idx // 3
      k = best_idx % 3
      b = (a + 1) % 3
      c = (a + 2) % 3
      sb = 1.0 if best_axis[b] >= 0.0 else -1.0
      sc = 1.0 if best_axis[c] >= 0.0 else -1.0
      be0 = wp.vec3(0.0)
      be1 = wp.vec3(0.0)
      be0[a] = -box_size[a]
      be1[a] = box_size[a]
      be0[b] = sb * box_size[b]
      be1[b] = sb * box_size[b]
      be0[c] = sc * box_size[c]
      be1[c] = sc * box_size[c]
      te0 = v1 if k == 0 else (v2 if k == 1 else v0)
      te1 = v2 if k == 0 else (v0 if k == 1 else v1)
      nseg, w0, w1 = _segment_weights(be0, be1, te0, te1)
      ts = 0.5 * (w0[1] + w1[1]) if nseg == 2 else w0[1]
      q_loc = te0 + ts * (te1 - te0)
      dists[0] = dist
      poss[0] = box_pos + box_rot @ q_loc - nrm * (tri_radius + 0.5 * dist)
      cnt = 1

  return cnt, dists, poss, nrm


@wp.func
def _seg_touches_triangle(
  # In:
  a: wp.vec3,
  b: wp.vec3,
  ab: wp.vec3,
  c: wp.vec3,
  e: wp.vec3,
  v: wp.vec3,
  edge_dst: float,
) -> bool:
  """Returns whether segment (a, b) touches or pierces triangle (c, e, v).

  Port of segTouchesTri from engine_collision_flex.c.
  """
  u0 = wp.vec3(0.0)
  u1 = e - c
  u2 = v - c
  la = a - c
  lb = b - c

  uu1 = wp.dot(u1, u1)
  uu2 = wp.dot(u2, u2)
  nh = wp.cross(u1, u2)
  n2 = wp.dot(nh, nh)
  if n2 <= _BOXBOX_PAREPS * uu1 * uu2:
    return False

  scale2 = wp.max(wp.max(uu1, uu2), wp.max(wp.dot(la, la), wp.dot(lb, lb)))
  touch = _BOXBOX_SEPEPS * wp.sqrt(scale2)
  if edge_dst <= touch:
    return True

  nh = nh / wp.sqrt(n2)
  d1 = wp.dot(nh, la)
  d2 = wp.dot(nh, lb)
  if wp.min(d1, d2) > touch or wp.max(d1, d2) < -touch:
    return False

  touch2 = touch * touch

  # interior plane crossing
  if d1 * d2 < 0.0:
    x = la + ab * (d1 / (d1 - d2))
    w = tri_weights(x, u0, u1, u2)
    qx = w[1] * u1 + w[2] * u2
    dx = x - qx
    if wp.dot(dx, dx) <= touch2:
      return True

  # segment endpoints near the triangle plane
  for i in range(2):
    di = d1 if i == 0 else d2
    if wp.abs(di) <= touch:
      end = la if i == 0 else lb
      w = tri_weights(end, u0, u1, u2)
      q = w[1] * u1 + w[2] * u2
      dif = q - end
      if wp.dot(dif, dif) <= touch2:
        return True

  # other two neighbor edges against segment (covers opposite vertex v and coplanar crossings)
  for i in range(2):
    ec = u0 if i == 0 else u1
    n_seg, w0, w1 = _segment_weights(la, lb, ec, u2)
    for r in range(n_seg):
      wr = w0 if r == 0 else w1
      p = la + ab * wr[0]
      q = ec + (u2 - ec) * wr[1]
      dif = q - p
      if wp.dot(dif, dif) <= touch2:
        return True

  return False


@wp.func
def capsule_triangle(
  # In:
  capsule_pos: wp.vec3,
  capsule_axis: wp.vec3,
  capsule_radius: float,
  capsule_half_length: float,
  t1: wp.vec3,
  t2: wp.vec3,
  t3: wp.vec3,
  tri_radius: float,
  margin: float,
  nbr_mask: int,
  edge_own: int,
  nbr_active: int,
  nbr0: wp.vec3,
  nbr1: wp.vec3,
  nbr2: wp.vec3,
) -> Tuple[int, vec8, mat83, mat83]:
  """Core contact geometry calculation for capsule-triangle collision.

  Port of capsuleTriangle from engine_collision_flex.c.

  Args:
    capsule_pos: Center position of the capsule.
    capsule_axis: Unit axis direction of the capsule.
    capsule_radius: Radius of the capsule.
    capsule_half_length: Half-length of the capsule cylinder.
    t1: Triangle vertex positions.
    t2: Triangle vertex positions.
    t3: Triangle vertex positions.
    tri_radius: Triangle (flex element) radius.
    margin: Collision margin for filtering contacts.
    nbr_mask: 3-bit mask; bit k is 1 if Stencil2D edge k has a neighbour triangle.
    edge_own: 3-bit mask; bit k is 1 if this triangle owns interior edge k.
    nbr_active: 3-bit mask; bit k is 1 if the neighbour across edge k is active for this geom.
    nbr0: Opposite vertex of neighbour across Stencil2D edge 0 (t2, t3).
    nbr1: Opposite vertex of neighbour across Stencil2D edge 1 (t3, t1).
    nbr2: Opposite vertex of neighbour across Stencil2D edge 2 (t1, t2).

  Returns:
    - Number of active contacts (0 to 8).
    - Vector of contact distances (first ncon entries valid).
    - Matrix of contact positions (one per row).
    - Matrix of contact normal vectors (one per row).
  """
  contact_dist = vec8(MJ_MAXVAL)
  contact_pos = mat83()
  contact_normal = mat83()

  # work relative to t1 to preserve precision far from the origin
  rbound = capsule_radius + tri_radius + margin
  rel = capsule_pos - t1
  a = rel - capsule_axis * capsule_half_length
  b = rel + capsule_axis * capsule_half_length
  ab = b - a

  u0 = wp.vec3(0.0)
  u1 = t2 - t1
  u2 = t3 - t1

  # coordinate scale and relative touching tolerance
  uu1 = wp.dot(u1, u1)
  uu2 = wp.dot(u2, u2)
  scale2 = wp.max(wp.max(uu1, uu2), wp.max(wp.dot(a, a), wp.dot(b, b)))
  touch = _BOXBOX_SEPEPS * wp.sqrt(scale2)

  # triangle plane normal and slab early-out
  nh = wp.cross(u1, u2)
  n2 = wp.dot(nh, nh)
  valid_tri = n2 > _BOXBOX_PAREPS * uu1 * uu2
  d1 = float(0.0)
  d2 = float(0.0)
  if valid_tri:
    nh = nh / wp.sqrt(n2)
    d1 = wp.dot(nh, a)
    d2 = wp.dot(nh, b)
    if wp.min(d1, d2) > rbound or wp.max(d1, d2) < -rbound:
      return 0, contact_dist, contact_pos, contact_normal

  ab2 = wp.dot(ab, ab)
  is_seg = ab2 > MJ_MINVAL

  # a zero-length capsule has a single end cap
  ncap = 2 if is_seg else 1

  # check whether the capsule axis crosses the triangle interior
  regime2 = bool(False)
  p_touch = a
  if valid_tri and is_seg and d1 * d2 < 0.0:
    x = a + ab * (d1 / (d1 - d2))
    w = tri_weights(x, u0, u1, u2)
    qx = w[1] * u1 + w[2] * u2
    dx = x - qx
    if wp.dot(dx, dx) <= touch * touch:
      regime2 = True
      p_touch = x

  # regime 1: closest-feature contacts when core shapes are separated; the first feature
  # touching within rounding is the regime 2 witness p_touch (avoid noise normals)
  cnt = int(0)
  if not regime2:
    # squared distance beyond which a feature neither touches nor makes contact
    range2 = wp.max(rbound, touch) * wp.max(rbound, touch)

    # capsule endpoints against triangle
    for i in range(ncap):
      end = a if i == 0 else b
      w = tri_weights(end, u0, u1, u2)
      q = w[1] * u1 + w[2] * u2
      dif = q - end
      if wp.dot(dif, dif) > range2:
        continue
      dst = wp.length(dif)
      if dst <= touch and valid_tri:
        regime2 = True
        p_touch = end
        break
      nrm_i = wp.vec3(1.0, 0.0, 0.0) if dst < MJ_MINVAL else dif / dst
      if dst <= rbound and cnt < 8:
        d_con = dst - capsule_radius - tri_radius
        contact_dist[cnt] = d_con
        contact_pos[cnt] = end + nrm_i * (capsule_radius + 0.5 * d_con) + t1
        contact_normal[cnt] = nrm_i
        cnt += 1

    # triangle vertices and edges against open capsule shaft
    if is_seg and not regime2:
      for i in range(3):
        v = u0 if i == 0 else (u1 if i == 1 else u2)
        t_param = wp.dot(v - a, ab) / ab2
        if t_param > MJ_MINVAL and t_param < 1.0 - MJ_MINVAL:
          closest = a + ab * t_param
          dif = v - closest
          if wp.dot(dif, dif) > range2:
            continue
          dst = wp.length(dif)
          if dst <= touch and valid_tri:
            regime2 = True
            p_touch = closest
            break
          nrm_i = wp.vec3(1.0, 0.0, 0.0) if dst < MJ_MINVAL else dif / dst
          if dst <= rbound and cnt < 8:
            d_con = dst - capsule_radius - tri_radius
            contact_dist[cnt] = d_con
            contact_pos[cnt] = 0.5 * (closest + v + nrm_i * (capsule_radius - tri_radius)) + t1
            contact_normal[cnt] = nrm_i
            cnt += 1

      # Stencil2D edge k connects vert[(k+1)%3] and vert[(k+2)%3], opposite vert[k]
      for k in range(3):
        if regime2:
          break
        c = u1 if k == 0 else (u2 if k == 1 else u0)
        e = u2 if k == 0 else (u0 if k == 1 else u1)
        n_seg, w0, _w1 = _segment_weights(a, b, c, e)
        if n_seg == 1 and w0[0] > MJ_MINVAL and w0[0] < 1.0 - MJ_MINVAL and w0[1] > MJ_MINVAL and w0[1] < 1.0 - MJ_MINVAL:
          p_seg = a + ab * w0[0]
          q_seg = c + (e - c) * w0[1]
          dif = q_seg - p_seg
          if wp.dot(dif, dif) > range2:
            continue
          dst = wp.length(dif)
          nrm_i = wp.vec3(1.0, 0.0, 0.0) if dst < MJ_MINVAL else dif / dst

          # touching edge has no reliable direction and must reach regime 2 on both triangles
          if dst <= touch and valid_tri:
            regime2 = True
            p_touch = p_seg
            break
          if dst > rbound or cnt >= 8:
            continue

          # emit each active interior edge at most once: skip on the non-owner triangle, and on
          # the owner skip if the capsule axis crosses or touches the neighbor triangle so piercing
          # near an interior edge yields only the neighbor's normal exit regardless of element order
          if (nbr_mask & (1 << k)) != 0 and (nbr_active & (1 << k)) != 0:
            if (edge_own & (1 << k)) == 0:
              continue
            nbr_k = nbr0 if k == 0 else (nbr1 if k == 1 else nbr2)
            if _seg_touches_triangle(a, b, ab, c, e, nbr_k - t1, dst):
              continue

          d_con = dst - capsule_radius - tri_radius
          contact_dist[cnt] = d_con
          contact_pos[cnt] = 0.5 * (p_seg + q_seg + nrm_i * (capsule_radius - tri_radius)) + t1
          contact_normal[cnt] = nrm_i
          cnt += 1

    # contacts of separated features are discarded when the core shapes touch
    if not regime2:
      return cnt, contact_dist, contact_pos, contact_normal
    cnt = 0

  # regime 2: minimum translation over the triangle normal and boundary edge axes
  depth_pos = wp.max(d1, d2)
  depth_neg = -wp.min(d1, d2)
  if depth_neg <= depth_pos:
    best_depth = depth_neg
    nrm = -nh
    near_end = 0 if d1 <= d2 else 1
  else:
    best_depth = depth_pos
    nrm = nh
    near_end = 0 if d1 >= d2 else 1

  # boundary edge axes: ab x edge_k (only boundary edges are valid exits of a cloth mesh)
  # an edge axis must beat the triangle normal by a bias, since the normal exit keeps both end
  # caps; an edge axis nearly parallel to the normal (within ~8 degrees) must be better by 5% of
  # the normal depth, matching box_box
  win_edge = int(-1)
  face_depth = best_depth
  if is_seg:
    for k in range(3):
      if (nbr_mask & (1 << k)) != 0:
        continue
      c = u1 if k == 0 else (u2 if k == 1 else u0)
      e = u2 if k == 0 else (u0 if k == 1 else u1)
      opp = u0 if k == 0 else (u1 if k == 1 else u2)
      ed = e - c
      ax = wp.cross(ab, ed)
      ax2 = wp.dot(ax, ax)
      if ax2 <= _BOXBOX_PAREPS * ab2 * wp.dot(ed, ed):
        continue
      ax = ax / wp.sqrt(ax2)
      if wp.dot(ax, opp - c) < 0.0:
        ax = -ax
      s_max = wp.max(wp.dot(ax, a), wp.dot(ax, b))
      t_min = wp.min(wp.dot(ax, u0), wp.min(wp.dot(ax, u1), wp.dot(ax, u2)))
      dk = s_max - t_min
      bias = 0.05 if wp.abs(wp.dot(ax, nh)) > 0.99 else _BOXBOX_EDGEBIAS
      if dk < face_depth - wp.max(bias * wp.abs(face_depth), touch) and dk < best_depth:
        best_depth = dk
        nrm = ax
        win_edge = k

  # coplanar regime-2 exit along +-N: emit end caps that project onto the triangle, or p_touch
  # if neither does
  dist = -best_depth - capsule_radius - tri_radius
  if win_edge < 0 and wp.abs(d1 - d2) <= touch:
    if dist <= margin:
      nend = int(0)
      for i in range(ncap):
        end = a if i == 0 else b
        w = tri_weights(end, u0, u1, u2)
        q = w[1] * u1 + w[2] * u2
        dif = q - end
        dif = dif - nh * wp.dot(dif, nh)
        if wp.dot(dif, dif) <= touch * touch and cnt < 8:
          contact_dist[cnt] = dist
          contact_pos[cnt] = end + nrm * (capsule_radius + 0.5 * dist) + t1
          contact_normal[cnt] = nrm
          cnt += 1
          nend += 1
      if nend == 0 and cnt < 8:
        contact_dist[cnt] = dist
        contact_pos[cnt] = p_touch + nrm * (capsule_radius + 0.5 * dist) + t1
        contact_normal[cnt] = nrm
        cnt += 1
    return cnt, contact_dist, contact_pos, contact_normal

  # compute regime-2 witness on capsule axis
  if win_edge >= 0:
    c = u1 if win_edge == 0 else (u2 if win_edge == 1 else u0)
    e = u2 if win_edge == 0 else (u0 if win_edge == 1 else u1)
    n_seg, w0, w1 = _segment_weights(a, b, c, e)
    s_w = 0.5 * (w0[0] + w1[0]) if n_seg == 2 else w0[0]
    p = a + ab * s_w
  else:
    p = a if near_end == 0 else b

  if dist <= margin:
    contact_dist[cnt] = dist
    contact_pos[cnt] = p + nrm * (capsule_radius + 0.5 * dist) + t1
    contact_normal[cnt] = nrm
    cnt += 1

  # when exiting along +-N, keep the other end cap if it lies on the valid side
  if win_edge < 0 and is_seg and cnt < 8:
    other = b if near_end == 0 else a
    w = tri_weights(other, u0, u1, u2)
    q = w[1] * u1 + w[2] * u2
    dif = q - other
    dst = wp.length(dif)
    if dst <= rbound:
      # an end cap touching the triangle has no reliable direction: use the exit normal
      nrm_o = dif / dst if dst > touch else nrm
      if wp.dot(nrm_o, nrm) > 0.0:
        d_con = dst - capsule_radius - tri_radius
        contact_dist[cnt] = d_con
        contact_pos[cnt] = other + nrm_o * (capsule_radius + 0.5 * d_con) + t1
        contact_normal[cnt] = nrm_o
        cnt += 1

  return cnt, contact_dist, contact_pos, contact_normal


@wp.func
def _segment_triangle(a: wp.vec3, b: wp.vec3, t1: wp.vec3, t2: wp.vec3, t3: wp.vec3) -> Tuple[float, wp.vec3, wp.vec3, int]:
  """Closest points between segment ab and triangle t1 t2 t3, which it does not cross.

  Port of segTriangle from engine_collision_flex.c.

  Args:
    a: First endpoint of the segment.
    b: Second endpoint of the segment.
    t1: First triangle vertex.
    t2: Second triangle vertex.
    t3: Third triangle vertex.

  Returns:
    - Squared distance.
    - Closest point on the segment.
    - Closest point on the triangle.
    - Feature of the triangle containing its closest point whose normal is exact: 1 for the
      interior, 2 + i for the interior of edge i (from vertex i to vertex i + 1, from 0) with the
      closest points along the cross product of the segment and the edge, 0 otherwise.
  """
  best = float(-1.0)
  p = a
  q = a
  feature = int(0)

  # segment endpoints : triangle, a single point for a sphere
  point = a[0] == b[0] and a[1] == b[1] and a[2] == b[2]
  for i in range(wp.where(point, 1, 2)):
    end = a if i == 0 else b
    w = tri_weights(end, t1, t2, t3)
    y = w[0] * t1 + w[1] * t2 + w[2] * t3
    dist2 = wp.length_sq(y - end)
    if i == 0 or dist2 < best:
      best = dist2
      p = end
      q = y
      feature = 0
      if w[0] > 0.0 and w[1] > 0.0 and w[2] > 0.0:
        feature = 1

  # segment : triangle edges, which the triangle query covers for a point
  if point:
    return best, p, q, feature
  for i in range(3):
    c = t1 if i == 0 else (t2 if i == 1 else t3)
    e = t2 if i == 0 else (t3 if i == 1 else t1)
    n, w0, w1 = _segment_weights(a, b, c, e)
    for j in range(n):
      ws = w0 if j == 0 else w1
      x = a + ws[0] * (b - a)
      y = c + ws[1] * (e - c)
      dist2 = wp.length_sq(y - x)
      if dist2 < best:
        best = dist2
        p = x
        q = y
        feature = 0
        if n == 1 and ws[0] > 0.0 and ws[0] < 1.0 and ws[1] > 0.0 and ws[1] < 1.0:
          feature = 2 + i

  return best, p, q, feature


@wp.func
def _tet_edge(k: int) -> Tuple[int, int]:
  """Vertex indices of edge k of a tetrahedron: (0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)."""
  j0 = wp.where(k < 3, 0, wp.where(k < 5, 1, 2))
  j1 = wp.where(k < 3, k + 1, wp.where(k < 5, k - 1, 3))
  return j0, j1


@wp.func
def _tet_sep_axis(a: wp.vec3, b: wp.vec3, tet: mat43, fnrm: mat43, sa: wp.vec4, sb: wp.vec4) -> Tuple[float, wp.vec3, int]:
  """Minimum translation of segment ab out of a tetrahedron over the separating axes.

  Port of tetSepAxis from engine_collision_flex.c. The separating axes are the face normals and the
  cross products of the segment with the edges.

  Args:
    a: First endpoint of the segment.
    b: Second endpoint of the segment.
    tet: Tetrahedron vertices (one per row).
    fnrm: Outward face normals (one per row), face i is opposite vertex i.
    sa: Signed distances of a to the faces.
    sb: Signed distances of b to the faces.

  Returns:
    - Depth, negative if separated (then the axis is the one of maximum separation).
    - Axis from the segment to the tetrahedron.
    - Edge of a cross product axis, or -1 for a face normal.
  """
  ab = b - a
  depth = float(MJ_MAXVAL)
  nrm = wp.vec3(0.0)
  edge = int(-1)

  # face normals, translating out through face i
  for i in range(4):
    depth_i = -wp.min(sa[i], sb[i])
    if depth_i < depth:
      depth = depth_i
      nrm = -fnrm[i]

  # segment x edges, skipping (near) parallel pairs which are covered by the face normals
  for k in range(6):
    j0, j1 = _tet_edge(k)
    e = tet[j1] - tet[j0]
    axis = wp.cross(ab, e)
    norm2 = wp.dot(axis, axis)
    if norm2 <= MJ_MINVAL * wp.dot(ab, ab) * wp.dot(e, e):
      continue
    axis = axis / wp.sqrt(norm2)

    # overlap of the segment and tetrahedron projections, translating along +axis or -axis
    proja = wp.dot(axis, a)
    projb = wp.dot(axis, b)
    smin = wp.min(proja, projb)
    smax = wp.max(proja, projb)
    tmin = float(MJ_MAXVAL)
    tmax = float(-MJ_MAXVAL)
    for i in range(4):
      proj = wp.dot(axis, tet[i])
      tmin = wp.min(tmin, proj)
      tmax = wp.max(tmax, proj)
    if tmax - smin < depth:
      depth = tmax - smin
      nrm = -axis
      edge = k
    if smax - tmin < depth:
      depth = smax - tmin
      nrm = axis
      edge = k

  return depth, nrm, edge


@wp.func
def capsule_tetrahedron(
  # In:
  pa: wp.vec3,
  pb: wp.vec3,
  radius: float,
  v0: wp.vec3,
  v1: wp.vec3,
  v2: wp.vec3,
  v3: wp.vec3,
  tet_radius: float,
) -> Tuple[bool, float, wp.vec3, wp.vec3]:
  """Contact between a capsule (segment pa pb with radius, a sphere if pa = pb) and a tetrahedron.

  Port of capsuleTetrahedron from engine_collision_flex.c, the analytic counterpart of GJK/EPA:
  the closest points if the segment is outside the tetrahedron, otherwise the minimum translation
  over the separating axes (face normals and segment x edge cross products).

  Args:
    pa: First endpoint of the capsule segment.
    pb: Second endpoint of the capsule segment.
    radius: Capsule radius.
    v0: First tetrahedron vertex.
    v1: Second tetrahedron vertex.
    v2: Third tetrahedron vertex.
    v3: Fourth tetrahedron vertex.
    tet_radius: Tetrahedron (flex element) radius.

  Returns:
    - Whether the tetrahedron is nondegenerate (otherwise the distance is MJ_MAXVAL and the
      position and normal are zero).
    - Contact distance.
    - Contact position.
    - Contact normal, from the capsule to the tetrahedron.
  """
  # volume relative to the edge lengths at v0, below which the face orientations are
  # ill-conditioned in single precision; both sides scale as length^3, which does not underflow
  # for small elements
  e1 = v1 - v0
  e2 = v2 - v0
  e3 = v3 - v0
  vol6 = wp.dot(wp.cross(e1, e2), e3)
  if wp.abs(vol6) <= 1.0e-6 * wp.length(e1) * wp.length(e2) * wp.length(e3):
    return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  # work relative to v0, limiting rounding at large coordinates
  a = pa - v0
  b = pb - v0
  tet = mat43()
  tet[0] = wp.vec3(0.0)
  tet[1] = e1
  tet[2] = e2
  tet[3] = e3

  # outward face normals and offsets, face i is opposite vertex i
  fnrm = mat43()
  foff = wp.vec4()
  for i in range(4):
    va = tet[(i + 1) % 4]
    fn = wp.normalize(wp.cross(tet[(i + 2) % 4] - va, tet[(i + 3) % 4] - va))
    if wp.dot(fn, tet[i] - va) > 0.0:
      fn = -fn
    fnrm[i] = fn
    foff[i] = wp.dot(fn, va)

  # signed distances of a and b to the faces, clip ab to the tetrahedron
  sa = wp.vec4()
  sb = wp.vec4()
  t0 = float(0.0)
  t1 = float(1.0)
  for i in range(4):
    sa[i] = wp.dot(fnrm[i], a) - foff[i]
    sb[i] = wp.dot(fnrm[i], b) - foff[i]
    if sa[i] > 0.0 and sb[i] > 0.0:
      t0 = 1.0
      t1 = 0.0
    elif sa[i] > 0.0:
      t0 = wp.max(t0, sa[i] / (sa[i] - sb[i]))
    elif sb[i] > 0.0:
      t1 = wp.min(t1, sa[i] / (sa[i] - sb[i]))

  ab = b - a
  dist = float(0.0)
  nrm = wp.vec3(0.0)
  p = a

  # separated: closest points between segment and tetrahedron faces, skipping the faces with the
  # segment on their inner side, since the closest point on the tetrahedron lies on a face with p on
  # its outer side (at least one, as the segment is outside)
  if t0 > t1:
    dist2 = float(-1.0)
    q = a
    face = int(0)
    feature = int(0)
    for i in range(4):
      if sa[i] <= 0.0 and sb[i] <= 0.0:
        continue
      di2, pi, qi, fi = _segment_triangle(a, b, tet[(i + 1) % 4], tet[(i + 2) % 4], tet[(i + 3) % 4])
      if dist2 < 0.0 or di2 < dist2:
        dist2 = di2
        p = pi
        q = qi
        face = i
        feature = fi
    if dist2 < 0.0:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    dist = wp.sqrt(dist2)

    if feature == 1:
      # q inside the face: face normal
      nrm = -fnrm[face]
    elif feature > 1:
      # q inside an edge and p inside the segment: cross product, toward the centroid
      j = feature - 2
      c = tet[(face + 1 + j) % 4]
      e = tet[(face + 1 + (j + 1) % 3) % 4]
      nrm = wp.normalize(wp.cross(ab, e - c))
      if wp.dot(nrm, 0.25 * (tet[0] + tet[1] + tet[2] + tet[3]) - q) < 0.0:
        nrm = -nrm
    else:
      # vertex or edge end: direction between the closest points, or the separating axis of
      # maximum separation if they are within rounding (1e-6 of the coordinates) of each other
      scale2 = wp.max(
        wp.max(wp.length_sq(e1), wp.length_sq(e2)), wp.max(wp.length_sq(e3), wp.max(wp.length_sq(a), wp.length_sq(b)))
      )
      if dist2 > 1.0e-12 * scale2:
        nrm = (q - p) / dist
      else:
        unused_depth, nrm, unused_edge = _tet_sep_axis(a, b, tet, fnrm, sa, sb)

  # intersecting: minimum translation over the separating axes
  else:
    depth, nrm, edge = _tet_sep_axis(a, b, tet, fnrm, sa, sb)
    dist = -depth

    # edge axis: closest point on segment to the edge
    if edge >= 0:
      j0, j1 = _tet_edge(edge)
      nseg, wseg0, wseg1 = _segment_weights(a, b, tet[j0], tet[j1])
      p = a + wp.where(nseg == 2, 0.5 * (wseg0[0] + wseg1[0]), wseg0[0]) * ab

    # face axis: deepest endpoint, or the middle of the clipped segment if parallel
    else:
      da = wp.dot(nrm, a)
      db = wp.dot(nrm, b)
      if da > db:
        p = a
      elif db > da:
        p = b
      else:
        p = a + 0.5 * (t0 + t1) * ab

  dist = dist - radius - tet_radius
  return True, dist, v0 + p + nrm * (radius + 0.5 * dist), nrm


@wp.func
def box_tetrahedron(
  # In:
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
  v0: wp.vec3,
  v1: wp.vec3,
  v2: wp.vec3,
  v3: wp.vec3,
  tet_radius: float,
  margin: float,
) -> Tuple[bool, float, wp.vec3, wp.vec3]:
  """Contact between a box and a tetrahedron with radius.

  Port of boxTetrahedron from engine_collision_flex.c, the exact analytic counterpart of GJK/EPA:
  slab reject + KKT-certified separated closest pair + 25-axis SAT for intersecting cores.

  Args:
    box_pos: Center of the box in world coordinates.
    box_rot: Rotation matrix of the box (columns are box local axes in world frame).
    box_size: Half-extents of the box.
    v0: First tetrahedron vertex.
    v1: Second tetrahedron vertex.
    v2: Third tetrahedron vertex.
    v3: Fourth tetrahedron vertex.
    tet_radius: Tetrahedron (flex element) radius.
    margin: Collision margin (used for early rejection).

  Returns:
    - Whether the tetrahedron is nondegenerate (otherwise distance is MJ_MAXVAL and pos/normal are
      zero, signalling the caller to fall back to CCD).
    - Contact distance (MJ_MAXVAL if rejected beyond margin).
    - Contact position in world coordinates.
    - Contact normal in world coordinates, from the box to the tetrahedron.
  """
  pad = margin + tet_radius

  # transform tetrahedron vertices to box-local frame
  rot_t = wp.transpose(box_rot)
  tet = mat43()
  tet[0] = rot_t @ (v0 - box_pos)
  tet[1] = rot_t @ (v1 - box_pos)
  tet[2] = rot_t @ (v2 - box_pos)
  tet[3] = rot_t @ (v3 - box_pos)

  # 1. box face axes: quick slab reject and initial SAT best axis
  best_gap = float(-MJ_MAXVAL)
  best_nrm = wp.vec3(0.0)
  best_kind = int(0)
  best_vi = int(0)
  best_fi = int(0)
  best_j = int(0)
  best_k = int(0)
  tmin_ax = wp.vec3(0.0)
  tmax_ax = wp.vec3(0.0)
  for j in range(3):
    imin = int(0)
    imax = int(0)
    vmin = tet[0, j]
    vmax = tet[0, j]
    for i in range(1, 4):
      val = tet[i, j]
      if val < vmin:
        vmin = val
        imin = i
      if val > vmax:
        vmax = val
        imax = i
    tmin_ax[j] = vmin
    tmax_ax[j] = vmax
    gpos = vmin - box_size[j]
    gneg = -vmax - box_size[j]
    if gpos >= pad or gneg >= pad:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    if gpos > best_gap:
      best_gap = gpos
      best_nrm = wp.vec3(0.0)
      best_nrm[j] = 1.0
      best_kind = 0
      best_j = j
      best_vi = imin
    if gneg > best_gap:
      best_gap = gneg
      best_nrm = wp.vec3(0.0)
      best_nrm[j] = -1.0
      best_kind = 0
      best_j = j
      best_vi = imax

  scale2 = wp.dot(box_size, box_size)
  for i in range(4):
    scale2 = wp.max(scale2, wp.length_sq(tet[i]))
  touch = _BOXBOX_SEPEPS * wp.sqrt(scale2)

  # 2. separated KKT vertex certificate
  vert_bi = int(-1)
  vert_bd2 = float(-1.0)
  vert_bp = wp.vec3(0.0)
  vd2 = wp.vec4(0.0)
  any_inside = bool(False)
  for i in range(4):
    vi = tet[i]
    p = wp.vec3(
      wp.clamp(vi[0], -box_size[0], box_size[0]),
      wp.clamp(vi[1], -box_size[1], box_size[1]),
      wp.clamp(vi[2], -box_size[2], box_size[2]),
    )
    dist2 = wp.length_sq(vi - p)
    vd2[i] = dist2
    if dist2 <= touch * touch:
      any_inside = True
    if vert_bi < 0 or dist2 < vert_bd2:
      vert_bd2 = dist2
      vert_bi = i
      vert_bp = p

  if not any_inside and vert_bi >= 0:
    dif = tet[vert_bi] - vert_bp
    d = wp.sqrt(vert_bd2)
    eps = touch * d
    kkt = bool(True)
    for i in range(4):
      if i == vert_bi:
        continue
      if wp.dot(tet[i] - tet[vert_bi], dif) < -eps:
        kkt = False
        break
    if kkt:
      dist = d - tet_radius
      if dist >= margin:
        return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
      nloc = dif / d
      pavg = vert_bp
      tie_d2 = touch * (2.0 * d + touch)
      ntie = int(1)
      for i in range(4):
        if i == vert_bi or vd2[i] - vert_bd2 > tie_d2:
          continue
        vi = tet[i]
        pi = wp.vec3(
          wp.clamp(vi[0], -box_size[0], box_size[0]),
          wp.clamp(vi[1], -box_size[1], box_size[1]),
          wp.clamp(vi[2], -box_size[2], box_size[2]),
        )
        pavg = pavg + pi
        ntie += 1
      if ntie > 1:
        pavg = pavg / float(ntie)
      ploc = pavg + nloc * (0.5 * dist)
      return True, dist, box_pos + box_rot @ ploc, box_rot @ nloc

  # 3. full exact SAT: 4 outward tet face normals (defer degeneracy check until needed)
  e1 = tet[1] - tet[0]
  e2 = tet[2] - tet[0]
  e3 = tet[3] - tet[0]
  vol6 = wp.dot(wp.cross(e1, e2), e3)
  if wp.abs(vol6) <= 1.0e-6 * wp.length(e1) * wp.length(e2) * wp.length(e3):
    return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
  fnrm = mat43()
  foff = wp.vec4()
  rbox = wp.vec4()
  for i in range(4):
    va = tet[(i + 1) % 4]
    fn = wp.normalize(wp.cross(tet[(i + 2) % 4] - va, tet[(i + 3) % 4] - va))
    if wp.dot(fn, tet[i] - va) > 0.0:
      fn = -fn
    fnrm[i] = fn
    fo = wp.dot(fn, va)
    foff[i] = fo
    rb = wp.abs(fn[0]) * box_size[0] + wp.abs(fn[1]) * box_size[1] + wp.abs(fn[2]) * box_size[2]
    rbox[i] = rb
    gap = -fo - rb
    if gap >= pad:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    if gap > best_gap:
      best_gap = gap
      best_nrm = -fn
      best_kind = 1
      best_fi = i

  # save best face gap (6 box faces + 4 tet faces) for edgebias tie-breaking
  best_face_gap = best_gap

  # 4. full exact SAT: 18 box-axis x tet-edge axes
  for k in range(6):
    j0, j1 = _tet_edge(k)
    e = tet[j1] - tet[j0]
    elen2 = wp.dot(e, e)
    for j in range(3):
      a = (j + 1) % 3
      b = (j + 2) % 3
      axa = -e[b]
      axb = e[a]
      n2 = axa * axa + axb * axb
      if n2 <= _BOXBOX_PAREPS * elen2:
        continue
      rb_raw = wp.abs(axa) * box_size[a] + wp.abs(axb) * box_size[b]
      tmin = axa * tet[0, a] + axb * tet[0, b]
      tmax = tmin
      for i in range(1, 4):
        proj = axa * tet[i, a] + axb * tet[i, b]
        tmin = wp.min(tmin, proj)
        tmax = wp.max(tmax, proj)
      gpos_raw = tmin - rb_raw
      gneg_raw = -tmax - rb_raw
      gmax_raw = wp.max(gpos_raw, gneg_raw)
      thresh = best_gap + _BOXBOX_EDGEBIAS * (-best_face_gap) if (best_kind != 2 and best_face_gap < 0.0) else best_gap
      check = wp.min(thresh, pad)
      if check > 0.0:
        if gmax_raw <= 0.0 or gmax_raw * gmax_raw < check * check * n2:
          continue
      elif gmax_raw < 0.0 and gmax_raw * gmax_raw > check * check * n2:
        continue
      inv = 1.0 / wp.sqrt(n2)
      gpos = gpos_raw * inv
      gneg = gneg_raw * inv
      if gpos >= pad or gneg >= pad:
        return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
      if gpos > thresh:
        best_gap = gpos
        best_nrm = wp.vec3(0.0)
        best_nrm[a] = axa * inv
        best_nrm[b] = axb * inv
        best_kind = 2
        best_j = j
        best_k = k
        thresh = best_gap
      if gneg > thresh:
        best_gap = gneg
        best_nrm = wp.vec3(0.0)
        best_nrm[a] = -axa * inv
        best_nrm[b] = -axb * inv
        best_kind = 2
        best_j = j
        best_k = k

  # 5. separated cores within pad: exact global closest pair
  if best_gap > 0.0:
    # 5.0. if winning SAT axis is a box face and supporting tet feature overlaps the box face
    #      rectangle, its clipped centroid achieves exact lower bound best_gap symmetrically
    if best_kind == 0:
      a = (best_j + 1) % 3
      b = (best_j + 2) % 3
      s = best_nrm[best_j]
      minval = s * tet[best_vi, best_j]
      poly = mat83()
      ntie = int(0)
      for i in range(4):
        if s * tet[i, best_j] <= minval + touch:
          poly[ntie] = tet[i]
          ntie += 1
      overlaps = bool(False)
      cen_a = float(0.0)
      cen_b = float(0.0)
      if ntie == 1 or ntie == 4:
        if wp.abs(tet[best_vi, a]) <= box_size[a] and wp.abs(tet[best_vi, b]) <= box_size[b]:
          cen_a = tet[best_vi, a]
          cen_b = tet[best_vi, b]
          overlaps = True
      elif ntie == 2:
        e0 = poly[0]
        ed = poly[1] - poly[0]
        s0 = float(0.0)
        s1 = float(1.0)
        for cidx in range(4):
          cax = a if (cidx < 2) else b
          sg = -1.0 if ((cidx & 1) == 0) else 1.0
          num = box_size[cax] - sg * e0[cax]
          den = sg * ed[cax]
          if wp.abs(den) <= MJ_MINVAL:
            if num < 0.0:
              s0 = 1.0
              s1 = 0.0
          elif den > 0.0:
            s1 = wp.min(s1, num / den)
          else:
            s0 = wp.max(s0, num / den)
        if s0 <= s1:
          tm = 0.5 * (s0 + s1)
          cen_a = e0[a] + tm * ed[a]
          cen_b = e0[b] + tm * ed[b]
          overlaps = True
      elif ntie == 3:
        npoly = ntie
        for cidx in range(4):
          if npoly <= 0:
            break
          cax = a if (cidx < 2) else b
          sg = -1.0 if ((cidx & 1) == 0) else 1.0
          cn = wp.vec3(0.0)
          cn[cax] = sg
          cp = wp.vec3(0.0)
          cp[cax] = sg * box_size[cax]
          npoly, poly = _box_triangle_clip(npoly, poly, cn, cp)
        if npoly > 0:
          cen = wp.vec3(0.0)
          for i in range(npoly):
            cen = cen + poly[i]
          cen = cen / float(npoly)
          cen_a = cen[a]
          cen_b = cen[b]
          overlaps = True
      if overlaps:
        dist = best_gap - tet_radius
        if dist >= margin:
          return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
        pb = wp.vec3(0.0)
        pb[best_j] = s * box_size[best_j]
        pb[a] = cen_a
        pb[b] = cen_b
        ploc = pb + best_nrm * (0.5 * dist)
        return True, dist, box_pos + box_rot @ ploc, box_rot @ best_nrm

    pad2 = pad * pad
    have_cand = vert_bi >= 0 and vert_bd2 < pad2
    best_d2 = wp.where(have_cand, vert_bd2, pad2)
    p_best = vert_bp
    q_best = tet[vert_bi] if have_cand else wp.vec3(0.0)

    # 5a. fast KKT check: deepest box corner against each outer tet face
    kkt_found = bool(False)
    for i in range(4):
      if kkt_found or rbox[i] <= foff[i] - touch:
        continue
      fn = fnrm[i]
      corner = wp.vec3(
        wp.where(fn[0] >= 0.0, -box_size[0], box_size[0]),
        wp.where(fn[1] >= 0.0, -box_size[1], box_size[1]),
        wp.where(fn[2] >= 0.0, -box_size[2], box_size[2]),
      )
      t0 = tet[(i + 1) % 4]
      t1 = tet[(i + 2) % 4]
      t2 = tet[(i + 3) % 4]
      w = tri_weights(corner, t0, t1, t2)
      q = w[0] * t0 + w[1] * t1 + w[2] * t2
      dif = q - corner
      d2 = wp.length_sq(dif)
      if d2 < best_d2:
        best_d2 = d2
        have_cand = True
        p_best = corner
        q_best = q
      if d2 > touch * touch:
        d = wp.sqrt(d2)
        eps = touch * d
        ceps = _BOXBOX_SEPEPS * d
        ok = (
          dif[0] * corner[0] >= -ceps * box_size[0]
          and dif[1] * corner[1] >= -ceps * box_size[1]
          and dif[2] * corner[2] >= -ceps * box_size[2]
        )
        for m in range(4):
          if ok and wp.dot(tet[m] - q, dif) < -eps:
            ok = False
        if ok:
          if d2 >= pad2:
            return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
          best_d2 = d2
          have_cand = True
          p_best = corner
          q_best = q
          kkt_found = True

    # 5b. general exact separated fallback: AABB-culled box edges against outer tet faces
    if not kkt_found:
      for i in range(4):
        if rbox[i] <= foff[i] - touch:
          continue
        fn = fnrm[i]
        fo = foff[i]
        t0 = tet[(i + 1) % 4]
        t1 = tet[(i + 2) % 4]
        t2 = tet[(i + 3) % 4]
        for ax in range(3):
          a = (ax + 1) % 3
          b = (ax + 2) % 3
          for sidx in range(4):
            sa = -1.0 if (sidx & 1) == 0 else 1.0
            sb = -1.0 if (sidx & 2) == 0 else 1.0
            ea = sa * box_size[a]
            eb = sb * box_size[b]
            da_gap = wp.max(0.0, wp.max(tmin_ax[a] - ea, ea - tmax_ax[a]))
            db_gap = wp.max(0.0, wp.max(tmin_ax[b] - eb, eb - tmax_ax[b]))
            if da_gap * da_gap + db_gap * db_gap >= best_d2:
              continue
            e0 = wp.vec3(0.0)
            e1 = wp.vec3(0.0)
            e0[a] = ea
            e1[a] = ea
            e0[b] = eb
            e1[b] = eb
            e0[ax] = -box_size[ax]
            e1[ax] = box_size[ax]
            d0 = wp.dot(fn, e0) - fo
            d1 = wp.dot(fn, e1) - fo
            if d0 <= 0.0 and d1 <= 0.0:
              continue
            dmin = wp.min(d0, d1)
            if dmin > 0.0 and dmin * dmin >= best_d2:
              continue
            di2, pi, qi, unused_feat = _segment_triangle(e0, e1, t0, t1, t2)
            if di2 < best_d2:
              best_d2 = di2
              have_cand = True
              p_best = pi
              q_best = qi

    if not have_cand:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    d = wp.sqrt(best_d2)
    dist = d - tet_radius
    if dist >= margin:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    nloc = (q_best - p_best) / d if d > touch else best_nrm
    ploc = p_best + nloc * (0.5 * dist)
    return True, dist, box_pos + box_rot @ ploc, box_rot @ nloc

  # 6. intersecting cores: exact EPA depth, normal, and clipped witness midpoint
  dist = best_gap - tet_radius
  if dist >= margin:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  ploc = wp.vec3(0.0)
  if best_kind == 0:
    a = (best_j + 1) % 3
    b = (best_j + 2) % 3
    s = best_nrm[best_j]
    minval = s * tet[best_vi, best_j]
    poly = mat83()
    ntie = int(0)
    for i in range(4):
      if s * tet[i, best_j] <= minval + touch:
        poly[ntie] = tet[i]
        ntie += 1
    p_ref = tet[best_vi]
    p_ref[a] = wp.clamp(p_ref[a], -box_size[a], box_size[a])
    p_ref[b] = wp.clamp(p_ref[b], -box_size[b], box_size[b])
    if ntie == 2:
      e0 = poly[0]
      ed = poly[1] - poly[0]
      s0 = float(0.0)
      s1 = float(1.0)
      for cidx in range(4):
        cax = a if (cidx < 2) else b
        sg = -1.0 if ((cidx & 1) == 0) else 1.0
        num = box_size[cax] - sg * e0[cax]
        den = sg * ed[cax]
        if wp.abs(den) <= MJ_MINVAL:
          if num < 0.0:
            s0 = 1.0
            s1 = 0.0
        elif den > 0.0:
          s1 = wp.min(s1, num / den)
        else:
          s0 = wp.max(s0, num / den)
      tm = 0.5 * (s0 + s1) if s0 <= s1 else 0.5
      p_ref[best_j] = s * minval
      p_ref[a] = wp.clamp(e0[a] + tm * ed[a], -box_size[a], box_size[a])
      p_ref[b] = wp.clamp(e0[b] + tm * ed[b], -box_size[b], box_size[b])
    elif ntie == 3:
      npoly = ntie
      for cidx in range(4):
        if npoly <= 0:
          break
        cax = a if (cidx < 2) else b
        sg = -1.0 if ((cidx & 1) == 0) else 1.0
        cn = wp.vec3(0.0)
        cn[cax] = sg
        cp = wp.vec3(0.0)
        cp[cax] = sg * box_size[cax]
        npoly, poly = _box_triangle_clip(npoly, poly, cn, cp)
      if npoly > 0:
        cen = wp.vec3(0.0)
        for i in range(npoly):
          cen = cen + poly[i]
        cen = cen / float(npoly)
        p_ref[best_j] = s * minval
        p_ref[a] = cen[a]
        p_ref[b] = cen[b]
    ploc = p_ref - best_nrm * (tet_radius + 0.5 * dist)
  elif best_kind == 1:
    nzero = int(0)
    for m in range(3):
      if wp.abs(best_nrm[m]) <= _BOXBOX_SEPEPS:
        nzero += 1
    p_box = wp.vec3(
      wp.where(best_nrm[0] >= 0.0, box_size[0], -box_size[0]),
      wp.where(best_nrm[1] >= 0.0, box_size[1], -box_size[1]),
      wp.where(best_nrm[2] >= 0.0, box_size[2], -box_size[2]),
    )
    if nzero == 1:
      zax = 0 if wp.abs(best_nrm[0]) <= _BOXBOX_SEPEPS else (1 if wp.abs(best_nrm[1]) <= _BOXBOX_SEPEPS else 2)
      a = (zax + 1) % 3
      b = (zax + 2) % 3
      e0 = wp.vec3(0.0)
      e1 = wp.vec3(0.0)
      e0[a] = wp.where(best_nrm[a] >= 0.0, box_size[a], -box_size[a])
      e1[a] = e0[a]
      e0[b] = wp.where(best_nrm[b] >= 0.0, box_size[b], -box_size[b])
      e1[b] = e0[b]
      e0[zax] = -box_size[zax]
      e1[zax] = box_size[zax]
      ed = e1 - e0
      t0 = tet[(best_fi + 1) % 4]
      t1 = tet[(best_fi + 2) % 4]
      t2 = tet[(best_fi + 3) % 4]
      s0 = float(0.0)
      s1 = float(1.0)
      for k in range(3):
        if s0 > s1:
          break
        tk = t0 if k == 0 else (t1 if k == 1 else t2)
        tk1 = t1 if k == 0 else (t2 if k == 1 else t0)
        tk2 = t2 if k == 0 else (t0 if k == 1 else t1)
        side = wp.cross(tk2 - tk1, best_nrm)
        if wp.dot(side, tk - tk1) > 0.0:
          side = -side
        num = -wp.dot(side, e0 - tk1)
        den = wp.dot(side, ed)
        if wp.abs(den) <= MJ_MINVAL:
          if num < 0.0:
            s0 = 1.0
            s1 = 0.0
        elif den > 0.0:
          s1 = wp.min(s1, num / den)
        else:
          s0 = wp.max(s0, num / den)
      tm = 0.5 * (s0 + s1) if s0 <= s1 else 0.5
      p_box = e0 + tm * ed
    elif nzero >= 2:
      fax = 0 if wp.abs(best_nrm[0]) > _BOXBOX_SEPEPS else (1 if wp.abs(best_nrm[1]) > _BOXBOX_SEPEPS else 2)
      a = (fax + 1) % 3
      b = (fax + 2) % 3
      fval = wp.where(best_nrm[fax] >= 0.0, box_size[fax], -box_size[fax])
      poly = mat83()
      for i in range(4):
        sa = -1.0 if (i == 0 or i == 3) else 1.0
        sb = -1.0 if (i < 2) else 1.0
        pt = wp.vec3(0.0)
        pt[fax] = fval
        pt[a] = sa * box_size[a]
        pt[b] = sb * box_size[b]
        poly[i] = pt
      t0 = tet[(best_fi + 1) % 4]
      t1 = tet[(best_fi + 2) % 4]
      t2 = tet[(best_fi + 3) % 4]
      npoly = int(4)
      for k in range(3):
        if npoly <= 0:
          break
        tk = t0 if k == 0 else (t1 if k == 1 else t2)
        tk1 = t1 if k == 0 else (t2 if k == 1 else t0)
        tk2 = t2 if k == 0 else (t0 if k == 1 else t1)
        side = wp.cross(tk2 - tk1, best_nrm)
        if wp.dot(side, tk - tk1) > 0.0:
          side = -side
        npoly, poly = _box_triangle_clip(npoly, poly, side, tk1)
      if npoly > 0:
        cen = wp.vec3(0.0)
        for i in range(npoly):
          cen = cen + poly[i]
        p_box = cen / float(npoly)
    ploc = p_box + best_nrm * (0.5 * dist)
  else:
    a = (best_j + 1) % 3
    b = (best_j + 2) % 3
    be0 = wp.vec3(0.0)
    be1 = wp.vec3(0.0)
    be0[a] = wp.where(best_nrm[a] >= 0.0, box_size[a], -box_size[a])
    be1[a] = be0[a]
    be0[b] = wp.where(best_nrm[b] >= 0.0, box_size[b], -box_size[b])
    be1[b] = be0[b]
    be0[best_j] = -box_size[best_j]
    be1[best_j] = box_size[best_j]
    k0, k1 = _tet_edge(best_k)
    nseg, wseg0, wseg1 = _segment_weights(be0, be1, tet[k0], tet[k1])
    t = 0.5 * (wseg0[0] + wseg1[0]) if nseg == 2 else wseg0[0]
    pb = be0 + t * (be1 - be0)
    ploc = pb + best_nrm * (0.5 * dist)

  return True, dist, box_pos + box_rot @ ploc, box_rot @ best_nrm


@wp.func
def _tri_less(
  # In:
  a0: wp.vec3,
  a1: wp.vec3,
  a2: wp.vec3,
  r1: float,
  b0: wp.vec3,
  b1: wp.vec3,
  b2: wp.vec3,
  r2: float,
) -> bool:
  """Lexicographic ordering of (triangle, radius) for bit-exact symmetry under swap."""
  for j in range(3):
    if a0[j] != b0[j]:
      return a0[j] < b0[j]
  for j in range(3):
    if a1[j] != b1[j]:
      return a1[j] < b1[j]
  for j in range(3):
    if a2[j] != b2[j]:
      return a2[j] < b2[j]
  return r1 < r2


_TRITRI_CROSS_EPS = 1e-12  # sin^2 floor for edge-edge cross axes in float32


@wp.func
def _clip_seg_tri_prism(
  # In:
  u: wp.vec3,
  v: wp.vec3,
  tv: wp.mat33,
  te: wp.mat33,
  nunit: wp.vec3,
  touch: float,
) -> Tuple[bool, wp.vec3]:
  """Clips segment (u, v) against the 3 outward edge planes of triangle tv."""
  direction = v - u
  dir2 = wp.dot(direction, direction)
  t0 = float(0.0)
  t1 = float(1.0)
  for k in range(3):
    if t0 > t1:
      break
    en = wp.cross(te[k], nunit)
    en2 = wp.dot(en, en)
    num = touch * wp.sqrt(en2) - wp.dot(en, u - tv[k])
    den = wp.dot(en, direction)
    if den * den <= _BOXBOX_PAREPS * en2 * dir2:
      if num < 0.0:
        return False, wp.vec3(0.0)
    elif den > 0.0:
      t1 = wp.min(t1, num / den)
    else:
      t0 = wp.max(t0, num / den)
  if t0 > t1:
    return False, wp.vec3(0.0)
  return True, u + 0.5 * (t0 + t1) * direction


@wp.func
def _clip_tri_tri_prism(
  # In:
  sv: wp.mat33,
  tv: wp.mat33,
  te: wp.mat33,
  nunit: wp.vec3,
  touch: float,
  scale: float,
) -> Tuple[bool, wp.vec3]:
  """Clips triangle sv against tv's edge planes; returns area-weighted centroid."""
  poly = mat83()
  poly[0] = sv[0]
  poly[1] = sv[1]
  poly[2] = sv[2]
  npoly = int(3)
  for k in range(3):
    if npoly <= 0:
      break
    en = wp.cross(te[k], nunit)
    en_len = wp.sqrt(wp.dot(en, en))
    npoly, poly = _clip_plane_slack(npoly, poly, en, tv[k], touch * en_len)
  if npoly <= 0:
    return False, wp.vec3(0.0)
  if npoly == 1:
    return True, poly[0]
  if npoly == 2:
    return True, 0.5 * (poly[0] + poly[1])

  ref = wp.vec3(0.0)
  for i in range(npoly):
    ref = ref + poly[i]
  ref = ref / float(npoly)

  area_sum = float(0.0)
  cen = wp.vec3(0.0)
  for i in range(npoly):
    i1 = wp.where(i + 1 == npoly, 0, i + 1)
    pi = poly[i]
    pj = poly[i1]
    w = wp.abs(wp.dot(wp.cross(pi - ref, pj - ref), nunit))
    area_sum += w
    cen = cen + w * (ref + pi + pj)
  if area_sum > 16.0 * scale * touch:
    return True, cen / (3.0 * area_sum)

  # degenerate zero-area overlap: midpoint of farthest pair of clipped vertices
  best_d2 = float(-1.0)
  ia = int(0)
  ib = int(0)
  for i in range(npoly):
    for j in range(i + 1, npoly):
      dif = poly[j] - poly[i]
      d2 = wp.dot(dif, dif)
      if d2 > best_d2:
        best_d2 = d2
        ia = i
        ib = j
  return True, 0.5 * (poly[ia] + poly[ib])


@wp.func
def _face_support_witness(
  # In:
  nrm: wp.vec3,
  want_max: bool,
  iv: wp.mat33,
  rv: wp.mat33,
  re: wp.mat33,
  rnunit: wp.vec3,
  touch: float,
  scale: float,
) -> Tuple[int, wp.vec3]:
  """Finds supporting vertices of iv along nrm and clips onto rv.

  Returns (status, witness) where status is 1 if overlapping, 0 if outside, -1 if non-finite.
  """
  d = wp.vec3(wp.dot(iv[0], nrm), wp.dot(iv[1], nrm), wp.dot(iv[2], nrm))
  tie = wp.vec3i(0, 0, 0)
  ntie = int(0)
  if want_max:
    dmax = wp.max(d[0], wp.max(d[1], d[2]))
    for i in range(3):
      if d[i] >= dmax - touch:
        tie[ntie] = i
        ntie += 1
  else:
    dmin = wp.min(d[0], wp.min(d[1], d[2]))
    for i in range(3):
      if d[i] <= dmin + touch:
        tie[ntie] = i
        ntie += 1
  if ntie == 0:
    return -1, wp.vec3(0.0)
  if ntie == 1:
    v0 = iv[tie[0]]
    touch2 = touch * touch
    for k in range(3):
      en = wp.cross(re[k], rnunit)
      val = wp.dot(en, v0 - rv[k])
      if val > 0.0 and val * val > touch2 * wp.dot(en, en):
        return 0, wp.vec3(0.0)
    return 1, v0
  if ntie == 2:
    ok, wit = _clip_seg_tri_prism(iv[tie[0]], iv[tie[1]], rv, re, rnunit, touch)
    return wp.where(ok, 1, 0), wit
  ok, wit = _clip_tri_tri_prism(iv, rv, re, rnunit, touch, scale)
  return wp.where(ok, 1, 0), wit


@wp.func
def _seg_seg_closest(
  # In:
  pa: wp.vec3,
  ea: wp.vec3,
  a: float,
  qc: wp.vec3,
  ec: wp.vec3,
  c: float,
) -> Tuple[wp.vec3, wp.vec3]:
  """Closest points on segments (pa, pa + ea) and (qc, qc + ec) via Lagrange + Binet-Cauchy."""
  w0 = pa - qc
  cr = wp.cross(ea, ec)
  det = wp.dot(cr, cr)
  b = wp.dot(ea, ec)
  dd = wp.dot(ea, w0)
  ee = wp.dot(ec, w0)
  s = float(0.0)
  t = float(0.0)
  if det > _TRITRI_CROSS_EPS * a * c:
    s = wp.clamp(wp.dot(cr, wp.cross(ec, w0)) / det, 0.0, 1.0)
    t_unc = (b * s + ee) / c
    if t_unc < 0.0:
      t = 0.0
      s = wp.clamp(-dd / a, 0.0, 1.0)
    elif t_unc > 1.0:
      t = 1.0
      s = wp.clamp((b - dd) / a, 0.0, 1.0)
    else:
      t = t_unc
  else:
    s0 = -dd / a
    s1 = (b - dd) / a
    slo = wp.max(0.0, wp.min(s0, s1))
    shi = wp.min(1.0, wp.max(s0, s1))
    if slo <= shi:
      s = 0.5 * (slo + shi)
    else:
      s = 0.0 if (s0 < 0.0 and s1 < 0.0) else 1.0
    t = wp.clamp((b * s + ee) / c, 0.0, 1.0)
  return pa + s * ea, qc + t * ec


@wp.func
def _tri_closest_with_normal(
  # In:
  x: wp.vec3,
  v: wp.mat33,
  e: wp.mat33,
  e2: wp.vec3,
  nu: wp.vec3,
  h: float,
) -> wp.vec3:
  """Closest point on triangle v to x using validated unit normal nu and plane height h."""
  xp = x - h * nu
  inside = bool(True)
  best_d2 = float(0.0)
  best_pt = xp
  for k in range(3):
    en = wp.cross(e[k], nu)
    rel = xp - v[k]
    if wp.dot(en, rel) > 0.0:
      s = wp.clamp(wp.dot(e[k], rel) / e2[k], 0.0, 1.0)
      cand = v[k] + s * e[k]
      dif = xp - cand
      d2 = wp.dot(dif, dif)
      if inside or d2 < best_d2:
        best_d2 = d2
        best_pt = cand
        inside = False
  return best_pt


@wp.func
def _tri_tri_closest_pair(
  # In:
  p: wp.mat33,
  e1: wp.mat33,
  e1_2: wp.vec3,
  d_n1: wp.vec3,
  n1_2: float,
  n1u: wp.vec3,
  inv_n1: float,
  q: wp.mat33,
  e2: wp.mat33,
  e2_2: wp.vec3,
  g_n2: wp.vec3,
  n2_2: float,
  n2u: wp.vec3,
  inv_n2: float,
  use_bound: bool,
  max_d2: float,
) -> Tuple[bool, float, wp.vec3, wp.vec3]:
  """Exact closest point pair (p1 in T1, p2 in T2) via 6 VF + 9 interior EE tests."""
  best_d2 = max_d2
  have_cand = bool(False)
  p1_best = wp.vec3(0.0)
  p2_best = wp.vec3(0.0)

  for j in range(3):
    if (use_bound or have_cand) and d_n1[j] * d_n1[j] >= best_d2 * n1_2:
      continue
    pt = _tri_closest_with_normal(q[j], p, e1, e1_2, n1u, d_n1[j] * inv_n1)
    dif = q[j] - pt
    d2 = wp.dot(dif, dif)
    if (not use_bound and not have_cand) or d2 < best_d2:
      best_d2 = d2
      p1_best = pt
      p2_best = q[j]
      have_cand = True

  for i in range(3):
    if (use_bound or have_cand) and g_n2[i] * g_n2[i] >= best_d2 * n2_2:
      continue
    qt = _tri_closest_with_normal(p[i], q, e2, e2_2, n2u, g_n2[i] * inv_n2)
    dif = qt - p[i]
    d2 = wp.dot(dif, dif)
    if (not use_bound and not have_cand) or d2 < best_d2:
      best_d2 = d2
      p1_best = p[i]
      p2_best = qt
      have_cand = True

  for i in range(3):
    a = e1_2[i]
    for j in range(3):
      c = e2_2[j]
      cr = wp.cross(e1[i], e2[j])
      det = wp.dot(cr, cr)
      if det <= _TRITRI_CROSS_EPS * a * c:
        continue
      w0 = p[i] - q[j]
      snum = wp.dot(cr, wp.cross(e2[j], w0))
      if snum > 0.0 and snum < det:
        s = snum / det
        b = wp.dot(e1[i], e2[j])
        ee = wp.dot(e2[j], w0)
        t = (b * s + ee) / c
        if t > 0.0 and t < 1.0:
          pt = p[i] + s * e1[i]
          qt = q[j] + t * e2[j]
          dif = qt - pt
          d2 = wp.dot(dif, dif)
          if (not use_bound and not have_cand) or d2 < best_d2:
            best_d2 = d2
            p1_best = pt
            p2_best = qt
            have_cand = True

  return have_cand, best_d2, p1_best, p2_best


@wp.func
def triangle_triangle(
  # In:
  a0_in: wp.vec3,
  a1_in: wp.vec3,
  a2_in: wp.vec3,
  r1_in: float,
  b0_in: wp.vec3,
  b1_in: wp.vec3,
  b2_in: wp.vec3,
  r2_in: float,
  margin_in: float,
) -> Tuple[bool, float, wp.vec3, wp.vec3]:
  """Exact analytic triangle-triangle narrowphase with radii (port of triangleTriangle).

  Returns (handled, dist, pos, normal). handled=False requests CCD fallback for
  degenerate triangles; handled=True with dist >= margin means no contact.
  """
  if not (r1_in >= 0.0 and r2_in >= 0.0 and wp.isfinite(r1_in) and wp.isfinite(r2_in) and wp.isfinite(margin_in)):
    return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  swapped = _tri_less(b0_in, b1_in, b2_in, r2_in, a0_in, a1_in, a2_in, r1_in)
  a0 = b0_in if swapped else a0_in
  a1 = b1_in if swapped else a1_in
  a2 = b2_in if swapped else a2_in
  r1 = r2_in if swapped else r1_in
  b0 = a0_in if swapped else b0_in
  b1 = a1_in if swapped else b1_in
  b2 = a2_in if swapped else b2_in
  r2 = r1_in if swapped else r2_in
  margin = margin_in

  rsum = r1 + r2
  pad = rsum + margin

  # shift origin to a0 for translation invariance
  p = wp.mat33()
  p[0] = wp.vec3(0.0)
  p[1] = a1 - a0
  p[2] = a2 - a0
  q = wp.mat33()
  q[0] = b0 - a0
  q[1] = b1 - a0
  q[2] = b2 - a0

  # coordinate scale and exact power-of-2 rescaling outside [1e-2, 1e2] to prevent O(L^6)
  # underflow/overflow (including subnormal/FTZ loss on touch2 * ax2) in float32
  scale = wp.max(pad, 0.0)
  for i in range(1, 3):
    for j in range(3):
      v = wp.abs(p[i, j])
      if not wp.isfinite(v):
        return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
      scale = wp.max(scale, v)
  for i in range(3):
    for j in range(3):
      v = wp.abs(q[i, j])
      if not wp.isfinite(v):
        return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
      scale = wp.max(scale, v)
  if not (scale > 0.0 and wp.isfinite(scale)):
    return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  s_back = float(1.0)
  if scale > 1e2 or scale < 1e-2:
    exp = wp.clamp(wp.floor(wp.log2(scale)), -120.0, 120.0)
    inv_s = wp.pow(2.0, -exp)
    s_back = wp.pow(2.0, exp)
    p[1] = p[1] * inv_s
    p[2] = p[2] * inv_s
    q[0] = q[0] * inv_s
    q[1] = q[1] * inv_s
    q[2] = q[2] * inv_s
    r1 = r1 * inv_s
    r2 = r2 * inv_s
    margin = margin * inv_s
    rsum = r1 + r2
    pad = rsum + margin
    scale = scale * inv_s
  pad2 = pad * pad if pad > 0.0 else 0.0

  # fast centroid-difference separating axis (zero sqrt)
  cd = q[0] + q[1] + q[2] - p[1] - p[2]
  cd2 = wp.dot(cd, cd)
  if cd2 > 0.0:
    p1_max = wp.max(0.0, wp.max(wp.dot(p[1], cd), wp.dot(p[2], cd)))
    p2_min = wp.min(wp.dot(q[0], cd), wp.min(wp.dot(q[1], cd), wp.dot(q[2], cd)))
    g_cd = p2_min - p1_max
    if g_cd > 0.0 and g_cd * g_cd >= pad2 * cd2:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  e1 = wp.mat33()
  e2 = wp.mat33()
  e1_2 = wp.vec3(0.0)
  e2_2 = wp.vec3(0.0)
  for i in range(3):
    i1 = (i + 1) % 3
    e1i = p[i1] - p[i]
    e2i = q[i1] - q[i]
    e1[i] = e1i
    e2[i] = e2i
    e1_2[i] = wp.dot(e1i, e1i)
    e2_2[i] = wp.dot(e2i, e2i)

  # face normals from the two edges excluding the longest edge, checked against lmax^2
  if e1_2[0] >= e1_2[1] and e1_2[0] >= e1_2[2]:
    n1 = wp.cross(e1[1], e1[2])
    l1_max2 = e1_2[0]
  elif e1_2[1] >= e1_2[2]:
    n1 = wp.cross(e1[2], e1[0])
    l1_max2 = e1_2[1]
  else:
    n1 = wp.cross(e1[0], e1[1])
    l1_max2 = e1_2[2]
  n1_2 = wp.dot(n1, n1)
  if not (n1_2 > _BOXBOX_PAREPS * l1_max2 * l1_max2):
    return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  if e2_2[0] >= e2_2[1] and e2_2[0] >= e2_2[2]:
    n2 = wp.cross(e2[1], e2[2])
    l2_max2 = e2_2[0]
  elif e2_2[1] >= e2_2[2]:
    n2 = wp.cross(e2[2], e2[0])
    l2_max2 = e2_2[1]
  else:
    n2 = wp.cross(e2[0], e2[1])
    l2_max2 = e2_2[2]
  n2_2 = wp.dot(n2, n2)
  if not (n2_2 > _BOXBOX_PAREPS * l2_max2 * l2_max2):
    return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  # fast plane reject along +-n1 (zero sqrt on miss)
  d_n1 = wp.vec3(wp.dot(q[0], n1), wp.dot(q[1], n1), wp.dot(q[2], n1))
  d1_min = wp.min(d_n1[0], wp.min(d_n1[1], d_n1[2]))
  d1_max = wp.max(d_n1[0], wp.max(d_n1[1], d_n1[2]))
  if d1_min > 0.0 and d1_min * d1_min >= pad2 * n1_2:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
  if d1_max < 0.0 and d1_max * d1_max >= pad2 * n1_2:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  # fast plane reject along +-n2 (zero sqrt on miss)
  c2_raw = wp.dot(q[0], n2)
  g_n2 = wp.vec3(-c2_raw, wp.dot(p[1], n2) - c2_raw, wp.dot(p[2], n2) - c2_raw)
  g2_min = wp.min(g_n2[0], wp.min(g_n2[1], g_n2[2]))
  g2_max = wp.max(g_n2[0], wp.max(g_n2[1], g_n2[2]))
  if g2_max < 0.0 and g2_max * g2_max >= pad2 * n2_2:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
  if g2_min > 0.0 and g2_min * g2_min >= pad2 * n2_2:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  touch = _BOXBOX_SEPEPS * scale
  touch2 = touch * touch

  inv_n1 = 1.0 / wp.sqrt(n1_2)
  inv_n2 = 1.0 / wp.sqrt(n2_2)
  n1u = n1 * inv_n1
  n2u = n2 * inv_n2

  best_gap = d1_min * inv_n1
  best_nrm = n1u
  best_kind = int(0)
  best_p1 = wp.vec3(0.0)
  best_p2 = wp.vec3(0.0)

  gap_n1neg = -d1_max * inv_n1
  if gap_n1neg > best_gap:
    best_gap = gap_n1neg
    best_nrm = -n1u
  gap_n2pos = -g2_max * inv_n2
  if gap_n2pos > best_gap:
    best_gap = gap_n2pos
    best_nrm = n2u
    best_kind = 1
  gap_n2neg = g2_min * inv_n2
  if gap_n2neg > best_gap:
    best_gap = gap_n2neg
    best_nrm = -n2u
    best_kind = 1
  if best_gap >= pad:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  best_face_gap = best_gap
  ee_gap = best_face_gap - touch
  ee_nrm = wp.vec3(0.0)
  ee_p1 = wp.vec3(0.0)
  ee_p2 = wp.vec3(0.0)
  have_ee = bool(False)
  separated = best_gap > touch
  sep_gap = best_gap
  sep_nrm = best_nrm

  # fast face-overlap certificate when separated along +-n1 or +-n2
  if separated:
    if best_kind == 0:
      ov, wit = _face_support_witness(best_nrm, False, q, p, e1, n1u, touch, scale)
    else:
      ov, wit = _face_support_witness(best_nrm, True, p, q, e2, n2u, touch, scale)
    if ov > 0:
      if best_kind == 0:
        p2_cert = wit
        h = wp.dot(p2_cert, best_nrm)
        p1_cert = p2_cert - h * best_nrm
      else:
        p1_cert = wit
        h = wp.dot(q[0], best_nrm) - wp.dot(p1_cert, best_nrm)
        p2_cert = p1_cert + h * best_nrm
      dist = h - rsum
      if dist >= margin:
        return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
      pos = a0 + 0.5 * s_back * (p1_cert + p2_cert + (r1 - r2) * best_nrm)
      return True, dist * s_back, pos, -best_nrm if swapped else best_nrm

  # coplanar / nearly-coplanar separation test along 6 in-plane edge normals (zero sqrt)
  if not separated:
    for k in range(3):
      if separated:
        break
      en = wp.cross(e1[k], n1u)
      pmax = wp.dot(en, p[k])
      qmin = wp.min(wp.dot(en, q[0]), wp.min(wp.dot(en, q[1]), wp.dot(en, q[2])))
      g_raw = qmin - pmax
      if g_raw > 0.0:
        if g_raw * g_raw >= pad2 * e1_2[k]:
          return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
        if g_raw * g_raw > touch2 * e1_2[k]:
          inv_e = 1.0 / wp.sqrt(e1_2[k])
          separated = True
          sep_gap = g_raw * inv_e
          sep_nrm = en * inv_e
    for k in range(3):
      if separated:
        break
      en = wp.cross(e2[k], n2u)
      qmax = wp.dot(en, q[k])
      pmin = wp.min(wp.dot(en, p[0]), wp.min(wp.dot(en, p[1]), wp.dot(en, p[2])))
      g_raw = pmin - qmax
      if g_raw > 0.0:
        if g_raw * g_raw >= pad2 * e2_2[k]:
          return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
        if g_raw * g_raw > touch2 * e2_2[k]:
          inv_e = 1.0 / wp.sqrt(e2_2[k])
          separated = True
          sep_gap = g_raw * inv_e
          sep_nrm = -en * inv_e

  # 9 edge-cross SAT axes (e1[i] x e2[j]); project all 3 vertices of both triangles
  face_bias = best_face_gap + _BOXBOX_EDGEBIAS * wp.max(-best_face_gap, 0.0) + touch
  for i in range(3):
    i1 = (i + 1) % 3
    iopp = (i + 2) % 3
    for j in range(3):
      j1 = (j + 1) % 3
      jopp = (j + 2) % 3
      ax = wp.cross(e1[i], e2[j])
      ax2 = wp.dot(ax, ax)
      if ax2 <= _TRITRI_CROSS_EPS * e1_2[i] * e2_2[j]:
        if not separated and e1_2[i] > 0.0:
          diff = q[j] - p[i]
          off = diff - (wp.dot(diff, e1[i]) / e1_2[i]) * e1[i]
          off2 = wp.dot(off, off)
          if off2 > touch2:
            a1_0 = wp.dot(off, p[i])
            a1_1 = wp.dot(off, p[i1])
            a1_o = wp.dot(off, p[iopp])
            a2_0 = wp.dot(off, q[j])
            a2_1 = wp.dot(off, q[j1])
            a2_o = wp.dot(off, q[jopp])
            p1_min = wp.min(a1_o, wp.min(a1_0, a1_1))
            p1_max = wp.max(a1_o, wp.max(a1_0, a1_1))
            p2_min = wp.min(a2_o, wp.min(a2_0, a2_1))
            p2_max = wp.max(a2_o, wp.max(a2_0, a2_1))
            gpos_o = p2_min - p1_max
            gneg_o = p1_min - p2_max
            g_raw = wp.max(gpos_o, gneg_o)
            if g_raw > 0.0:
              if g_raw * g_raw >= pad2 * off2:
                return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
              if g_raw * g_raw > touch2 * off2:
                inv_o = 1.0 / wp.sqrt(off2)
                separated = True
                sep_gap = g_raw * inv_o
                sep_nrm = (off if gpos_o >= gneg_o else -off) * inv_o
        continue

      a0_p = wp.dot(ax, p[i])
      a1_p = wp.dot(ax, p[i1])
      ao_p = wp.dot(ax, p[iopp])
      b0_p = wp.dot(ax, q[j])
      b1_p = wp.dot(ax, q[j1])
      bo_p = wp.dot(ax, q[jopp])
      ae_min = wp.min(a0_p, a1_p)
      ae_max = wp.max(a0_p, a1_p)
      be_min = wp.min(b0_p, b1_p)
      be_max = wp.max(b0_p, b1_p)
      p1_min = wp.min(ao_p, ae_min)
      p1_max = wp.max(ao_p, ae_max)
      p2_min = wp.min(bo_p, be_min)
      p2_max = wp.max(bo_p, be_max)
      gpos_raw = p2_min - p1_max
      gneg_raw = p1_min - p2_max
      gmax_raw = wp.max(gpos_raw, gneg_raw)

      if gmax_raw > 0.0:
        if gmax_raw * gmax_raw >= pad2 * ax2:
          return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
        if gmax_raw * gmax_raw > touch2 * ax2:
          if not separated or gmax_raw * gmax_raw > sep_gap * sep_gap * ax2:
            inv_ax = 1.0 / wp.sqrt(ax2)
            separated = True
            sep_gap = gmax_raw * inv_ax
            sep_nrm = (ax if gpos_raw >= gneg_raw else -ax) * inv_ax
      if separated:
        continue

      thresh = face_bias if best_kind != 2 else best_gap
      gate = wp.min(thresh, ee_gap)
      if gate > 0.0:
        if gmax_raw <= 0.0 or gmax_raw * gmax_raw <= gate * gate * ax2:
          continue
      elif gmax_raw < 0.0 and gmax_raw * gmax_raw >= gate * gate * ax2:
        continue

      inv = 1.0 / wp.sqrt(ax2)
      gpos = gpos_raw * inv
      gneg = gneg_raw * inv
      if gpos >= pad or gneg >= pad:
        return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

      ext1_pos = (ae_min - ao_p) * inv
      ext2_pos = (bo_p - be_max) * inv
      cand_pos_ee = ext1_pos >= -touch and ext2_pos >= -touch and gpos > ee_gap
      cand_pos_best = ext1_pos > touch and ext2_pos > touch and gpos > thresh

      ext1_neg = (ao_p - ae_max) * inv
      ext2_neg = (be_min - bo_p) * inv
      cand_neg_ee = ext1_neg >= -touch and ext2_neg >= -touch and gneg > ee_gap
      cand_neg_best = ext1_neg > touch and ext2_neg > touch and gneg > thresh

      if cand_pos_ee or cand_pos_best or cand_neg_ee or cand_neg_best:
        ep1, ep2 = _seg_seg_closest(p[i], e1[i], e1_2[i], q[j], e2[j], e2_2[j])
        n_u = ax * inv
        ed = ep2 - ep1
        et = ed - wp.dot(ed, n_u) * n_u
        if wp.dot(et, et) <= 16.0 * touch2:
          if cand_pos_ee:
            ee_gap = gpos
            ee_nrm = n_u
            ee_p1 = ep1
            ee_p2 = ep2
            have_ee = True
          if cand_pos_best:
            best_gap = gpos
            best_nrm = n_u
            best_p1 = ep1
            best_p2 = ep2
            best_kind = 2
            thresh = best_gap
          if cand_neg_ee and gneg > ee_gap:
            ee_gap = gneg
            ee_nrm = -n_u
            ee_p1 = ep1
            ee_p2 = ep2
            have_ee = True
          if cand_neg_best and gneg > thresh:
            best_gap = gneg
            best_nrm = -n_u
            best_p1 = ep1
            best_p2 = ep2
            best_kind = 2

  # Regime 1: strictly separated core triangles -> exact closest pair (always returns here)
  if separated:
    have_cand, best_d2, p1_best, p2_best = _tri_tri_closest_pair(
      p, e1, e1_2, d_n1, n1_2, n1u, inv_n1, q, e2, e2_2, g_n2, n2_2, n2u, inv_n2, True, pad2
    )
    if not have_cand:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    dst = wp.sqrt(best_d2)
    dist = dst - rsum
    if dist >= margin:
      return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    use_sep = dst <= touch or (dst <= 10.0 * touch and dst - sep_gap <= 1e-2 * dst + 0.25 * touch)
    nrm = sep_nrm if use_sep else (p2_best - p1_best) / dst
    pos = a0 + 0.5 * s_back * (p1_best + p2_best + (r1 - r2) * nrm)
    return True, dist * s_back, pos, -nrm if swapped else nrm

  # Regime 2: intersecting or touching core triangles along winning SAT axis
  dist = best_gap - rsum
  if dist >= margin:
    return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)

  p1_r2 = wp.vec3(0.0)
  p2_r2 = wp.vec3(0.0)
  if best_kind == 0 or best_kind == 1:
    if best_kind == 0:
      ov, wit = _face_support_witness(best_nrm, False, q, p, e1, n1u, touch, scale)
    else:
      ov, wit = _face_support_witness(best_nrm, True, p, q, e2, n2u, touch, scale)
    if ov < 0:
      return False, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
    if ov > 0:
      if best_kind == 0:
        p2_r2 = wit
        h = wp.dot(p2_r2, best_nrm)
        p1_r2 = p2_r2 - h * best_nrm
      else:
        p1_r2 = wit
        h = wp.dot(q[0], best_nrm) - wp.dot(p1_r2, best_nrm)
        p2_r2 = p1_r2 + h * best_nrm
    elif have_ee:
      best_gap = ee_gap
      dist = best_gap - rsum
      if dist >= margin:
        return True, MJ_MAXVAL, wp.vec3(0.0), wp.vec3(0.0)
      best_nrm = ee_nrm
      p1_r2 = ee_p1
      p2_r2 = ee_p2
    else:
      _have_gr, _d2_gr, p1_r2, p2_r2 = _tri_tri_closest_pair(
        p, e1, e1_2, d_n1, n1_2, n1u, inv_n1, q, e2, e2_2, g_n2, n2_2, n2u, inv_n2, False, 0.0
      )
  else:
    p1_r2 = best_p1
    p2_r2 = best_p2

  pos = a0 + 0.5 * s_back * (p1_r2 + p2_r2 + (r1 - r2) * best_nrm)
  return True, dist * s_back, pos, -best_nrm if swapped else best_nrm
