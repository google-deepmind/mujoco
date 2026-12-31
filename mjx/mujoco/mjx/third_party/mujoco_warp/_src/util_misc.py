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

"""Miscellaneous utilities."""

from typing import Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import CtrlInput
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import ObjType
from mujoco.mjx.third_party.mujoco_warp._src.types import TendonType
from mujoco.mjx.third_party.mujoco_warp._src.types import TrnType
from mujoco.mjx.third_party.mujoco_warp._src.types import WrapType
from mujoco.mjx.third_party.mujoco_warp._src.types import vec10
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12


@wp.func
def is_intersect(p1: wp.vec2, p2: wp.vec2, p3: wp.vec2, p4: wp.vec2) -> bool:
  """Check for intersection of two 2D line segments.

  Args:
    p1: 2D point from segment 1
    p2: 2D point from segment 1
    p3: 2D point from segment 2
    p4: 2D point from segment 2

  Returns:
    Intersection status of line segments.
  """
  u = p2 - p1
  v = p4 - p3

  # compute determinant, check
  det = v[1] * u[0] - v[0] * u[1]
  if wp.abs(det) < MJ_MINVAL:
    return False

  # check intersection parameter bounds [0, 1] on each segment without subtracting det
  s = wp.where(det > 0.0, 1.0, -1.0)
  w = p1 - p3
  d = p2 - p4
  a0 = (v[0] * w[1] - v[1] * w[0]) * s
  a1 = (v[0] * d[1] - v[1] * d[0]) * s
  b0 = (u[0] * w[1] - u[1] * w[0]) * s
  b1 = (u[0] * d[1] - u[1] * d[0]) * s

  return a0 >= 0.0 and a1 < 0.0 and b0 >= 0.0 and b1 < 0.0


@wp.func
def halton(index: int, base: int) -> float:
  n0 = index
  b = float(base)
  f = float(1.0) / b
  hn = float(0.0)

  while n0 > 0:
    n1 = n0 // base
    r = n0 - n1 * base
    hn += f * float(r)
    f /= b
    n0 = n1

  return hn


@wp.func
def length_circle(p0: wp.vec2, p1: wp.vec2, ind: int, radius: float) -> float:
  """Curve length along circle.

  Args:
    p0: 2D point.
    p1: 2D point.
    ind: input for flip.
    radius: circle radius.

  Returns:
    Curve length.
  """
  # compute angle between 0 and pi
  cross = p0[1] * p1[0] - p0[0] * p1[1]
  angle = wp.atan2(wp.abs(cross), wp.dot(p0, p1))

  # flip if necessary; avoid a full-circle arc at float32 wrap onset
  if angle > 1.0e-6 and ((cross > 0.0 and ind != 0) or (cross < 0.0 and ind == 0)):
    angle = 2.0 * wp.pi - angle

  return radius * angle


@wp.func
def _winding_angle(p: wp.vec2, q: wp.vec2) -> float:
  """Signed angle swept from p to q around the origin, in (-pi, pi]."""
  return wp.atan2(p[0] * q[1] - p[1] * q[0], wp.dot(p, q))


@wp.func
def wrap_circle(end: wp.vec4, side: wp.vec2, radius: float) -> Tuple[float, wp.vec2, wp.vec2]:
  """2D circle wrap.

  Args:
    end: Two 2D points.
    side: Optional 2D side point, no side point: wp.vec2(MJ_MAXVAL).
    radius: Circle radius.

  Returns:
    Length of circular wrap or -1.0 if no wrap, pair of 2D wrap points.
  """
  valid_side = wp.norm_l2(side) < MJ_MAXVAL

  end0 = wp.vec2(end[0], end[1])
  end1 = wp.vec2(end[2], end[3])

  sqlen0 = wp.dot(end0, end0)
  sqlen1 = wp.dot(end1, end1)
  sqrad = radius * radius

  # either point inside circle or circle too small: no wrap
  if (sqlen0 < sqrad) or (sqlen1 < sqrad) or (radius < MJ_MINVAL):
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # points too close: no wrap
  dif = end1 - end0
  dd = wp.dot(dif, dif)
  if dd < MJ_MINVAL:
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # find nearest point on line segment to origin: a * dif + d0
  a = -wp.dot(dif, end0) / dd
  a = wp.clamp(a, 0.0, 1.0)

  # check for intersection
  tmp = a * dif + end0
  clear = wp.dot(tmp, tmp) > sqrad

  # side: the path is homotopic to the polyline end0 -> side -> end1, whose winding angle around
  # the center determines the wrap orientation; the segment end0 -> end1 is in the same homotopy
  # class iff its winding angle is the same (they differ by multiples of 2 * pi)
  wside = float(0.0)
  if valid_side:
    wside = _winding_angle(end0, side) + _winding_angle(side, end1)
    if clear and wp.abs(wside - _winding_angle(end0, end1)) < wp.pi:
      return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)
  elif clear:
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  sqrt0 = wp.sqrt(sqlen0 - sqrad)
  sqrt1 = wp.sqrt(sqlen1 - sqrad)

  # construct the two solutions, compute goodness
  sol00 = wp.vec2(
    math.safe_div(end[0] * sqrad + radius * end[1] * sqrt0, sqlen0),
    math.safe_div(end[1] * sqrad - radius * end[0] * sqrt0, sqlen0),
  )
  sol01 = wp.vec2(
    math.safe_div(end[2] * sqrad - radius * end[3] * sqrt1, sqlen1),
    math.safe_div(end[3] * sqrad + radius * end[2] * sqrt1, sqlen1),
  )

  sol10 = wp.vec2(
    math.safe_div(end[0] * sqrad - radius * end[1] * sqrt0, sqlen0),
    math.safe_div(end[1] * sqrad + radius * end[0] * sqrt0, sqlen0),
  )
  sol11 = wp.vec2(
    math.safe_div(end[2] * sqrad + radius * end[3] * sqrt1, sqlen1),
    math.safe_div(end[3] * sqrad - radius * end[2] * sqrt1, sqlen1),
  )

  # goodness: shorter path
  tmp0 = sol00 - sol01
  good0 = -wp.dot(tmp0, tmp0)
  tmp1 = sol10 - sol11
  good1 = -wp.dot(tmp1, tmp1)

  # penalize for intersection
  intersect0 = is_intersect(end0, sol00, end1, sol01)
  if intersect0:
    good0 = -10000.0
  intersect1 = is_intersect(end0, sol10, end1, sol11)
  if intersect1:
    good1 = -10000.0

  # select the solution: with side, by orientation (ind=1 is counterclockwise), otherwise the better
  if valid_side:
    ind = wp.where(wside > 0.0, 1, 0)
  else:
    ind = wp.where(good0 > good1, 0, 1)

  if ind == 0:
    intersect = intersect0
    pnt0 = sol00
    pnt1 = sol01
  else:
    intersect = intersect1
    pnt0 = sol10
    pnt1 = sol11

  # check for intersection
  if intersect:
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # side: the path winds like the polyline, so the arc angle is its winding minus that of the
  # tangent segments; unlike length_circle, this is accurate for wraps close to 2 * pi
  if valid_side:
    arc = wside - _winding_angle(end0, pnt0) - _winding_angle(pnt1, end1)
    return radius * wp.abs(arc), pnt0, pnt1

  # return curve length
  return length_circle(pnt0, pnt1, ind, radius), pnt0, pnt1


@wp.func
def _wrap_spool_circle(
  # In:
  end: wp.vec4,
  wind: float,
  radius: float,
) -> Tuple[float, wp.vec2, wp.vec2]:
  """2D winding wrap: the path starts at the first point, fixed to the circle, and winds around it.

  Args:
    end: Two 2D points.
    wind: Predicted winding angle from the first point to the second around the origin; the
          winding angle is the branch of the angle between the points that is nearest to it.
    radius: Circle radius.

  Returns:
    Length of circular wrap or -1.0 if no wrap, pair of 2D wrap points.
  """
  end0 = wp.vec2(end[0], end[1])
  end1 = wp.vec2(end[2], end[3])

  sqlen0 = wp.dot(end0, end0)
  sqlen1 = wp.dot(end1, end1)
  sqrad = radius * radius

  # first point at origin, second point inside circle, or circle too small: no wrap
  if (sqlen0 < MJ_MINVAL) or (sqlen1 < sqrad) or (radius < MJ_MINVAL):
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # winding angle: the branch of the angle between the endpoints that is nearest to the prediction
  winding = _winding_angle(end0, end1)
  winding += 2.0 * wp.pi * wp.round((wind - winding) / (2.0 * wp.pi))

  # lengths of the tangent segments; a first point inside the circle is treated as on the circle
  sqrt0 = wp.sqrt(wp.max(0.0, sqlen0 - sqrad))
  sqrt1 = wp.sqrt(sqlen1 - sqrad)

  # wrap angle: winding angle minus the angles of the tangent segments; not positive: no wrap
  angle = wp.abs(winding) - wp.atan2(sqrt0, radius) - wp.atan2(sqrt1, radius)
  if angle <= 0.0:
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # tangent points in the orientation of the winding, or projection of a first point inside
  sgn = wp.where(winding > 0.0, -1.0, 1.0)
  if sqlen0 > sqrad:
    pnt0 = wp.vec2(
      (end[0] * sqrad + sgn * radius * end[1] * sqrt0) / sqlen0,
      (end[1] * sqrad - sgn * radius * end[0] * sqrt0) / sqlen0,
    )
  else:
    pnt0 = end0 * (radius / wp.sqrt(sqlen0))

  pnt1 = wp.vec2(
    (end[2] * sqrad - sgn * radius * end[3] * sqrt1) / sqlen1,
    (end[3] * sqrad + sgn * radius * end[2] * sqrt1) / sqlen1,
  )

  return radius * angle, pnt0, pnt1


@wp.func
def wrap_inside(
  # In:
  end: wp.vec4,
  radius: float,
) -> Tuple[float, wp.vec2, wp.vec2]:
  """2D inside wrap.

  Args:
    end: Two 2D points.
    radius: Circle radius.

  Returns:
    0.0 if wrap else -1.0, pair of 2D wrap points.
  """
  # algorithm parameters
  maxiter = int(20)
  tolerance = float(1.0e-6)

  end0 = wp.vec2(end[0], end[1])
  end1 = wp.vec2(end[2], end[3])

  # constants
  len0 = wp.norm_l2(end0)
  len1 = wp.norm_l2(end1)
  dif = end1 - end0
  dd = wp.dot(dif, dif)

  # either point inside circle or circle too small: no wrap
  if (len0 <= radius) or (len1 <= radius) or (radius < MJ_MINVAL) or (len0 < MJ_MINVAL) or (len1 < MJ_MINVAL):
    return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # segment-circle intersection: no wrap
  if dd > MJ_MINVAL:
    # find nearest point on line segment to origin: d0 + a * dif
    a = -wp.dot(dif, end0) / dd

    # in segment
    if (a > 0.0) and (a < 1.0):
      tmp = end0 + a * dif
      if wp.norm_l2(tmp) <= radius:
        return -1.0, wp.vec2(MJ_MAXVAL), wp.vec2(MJ_MAXVAL)

  # prepare default in case of numerical failure: average
  pnt = 0.5 * (end0 + end1)
  pnt, _ = math.normalize_with_norm(pnt)
  pnt *= radius

  # compute function parameters: asin(A * z) + asin(B * z) - 2 * asin(z) + G = 0
  A = math.safe_div(radius, len0)
  B = math.safe_div(radius, len1)
  sq_A = A * A
  sq_B = B * B
  cosG = math.safe_div(len0 * len0 + len1 * len1 - dd, 2.0 * len0 * len1)
  if cosG < -1.0 + MJ_MINVAL:
    return -1.0, pnt, pnt
  elif cosG > 1.0 - MJ_MINVAL:
    return 0.0, pnt, pnt
  G = wp.acos(cosG)

  # init: Newton on phi = asin(z) instead of z
  phi = float(wp.static(0.5 * wp.pi))
  z = float(1.0)
  asin_Az = wp.asin(A)
  asin_Bz = wp.asin(B)
  f = asin_Az + asin_Bz - wp.pi + G

  # make sure init is not on the other side
  if f > 0.0:
    return 0.0, pnt, pnt

  # Newton method
  iter = int(0)

  while (iter < maxiter) and (wp.abs(f) > tolerance):
    # derivative with respect to phi
    sq_z = z * z
    df = (
      wp.cos(phi) * (A / wp.max(MJ_MINVAL, wp.sqrt(1.0 - sq_z * sq_A)) + B / wp.max(MJ_MINVAL, wp.sqrt(1.0 - sq_z * sq_B)))
      - 2.0
    )

    # check sign; SHOULD NOT OCCUR
    if df > -MJ_MINVAL:
      return 0.0, pnt, pnt

    # new point
    phi1 = phi - math.safe_div(f, df)

    # make sure we are moving to the left; SHOULD NOT OCCUR
    if phi1 > phi:
      return 0.0, pnt, pnt

    # update solution
    phi = phi1
    z = wp.sin(phi)
    asin_Az = wp.asin(A * z)
    asin_Bz = wp.asin(B * z)
    f = asin_Az + asin_Bz - 2.0 * phi + G

    # exit if positive: SHOULD NOT OCCUR
    if f > tolerance:
      return 0.0, pnt, pnt

    iter += 1

  # check convergence
  if iter >= maxiter:
    return 0.0, pnt, pnt

  # finalize: rotation by ang from vec = a or b, depending on cross(a, b) sign
  if end[0] * end[3] - end[1] * end[2] > 0.0:
    vec = end0
    ang = phi - asin_Az
  else:
    vec = end1
    ang = phi - asin_Bz

  vec, _ = math.normalize_with_norm(vec)
  pnt = wp.vec2(
    radius * (wp.cos(ang) * vec[0] - wp.sin(ang) * vec[1]),
    radius * (wp.sin(ang) * vec[0] + wp.cos(ang) * vec[1]),
  )

  return 0.0, pnt, pnt


@wp.func
def wrap_geom(
  x0: wp.vec3, x1: wp.vec3, pos: wp.vec3, mat: wp.mat33, radius: float, geomtype: int, side: wp.vec3
) -> Tuple[float, wp.vec3, wp.vec3, float]:
  """Wrap tendons around spheres and cylinders, also returning the geodesic turning angle.

  Args:
    x0: 3D endpoint.
    x1: 3D endpoint.
    pos: Position of geom.
    mat: Orientation of geom.
    radius: Geom radius.
    geomtype: Wrap type (mjtWrap).
    side: 3D position for sidesite, no side point: wp.vec3(MJ_MAXVAL).

  Returns:
    Length of wrap (-1.0 if no wrap), pair of 3D wrap points, and turning angle
    (-1.0 if none/zero wrap).
  """
  # check object type
  if geomtype != WrapType.SPHERE and geomtype != WrapType.CYLINDER:
    return MJ_MAXVAL, wp.vec3(MJ_MAXVAL), wp.vec3(MJ_MAXVAL), -1.0

  # map sites to wrap object's local frame
  matT = wp.transpose(mat)
  p0 = matT @ (x0 - pos)
  p1 = matT @ (x1 - pos)

  # too close to origin: return
  if (wp.norm_l2(p0) < MJ_MINVAL) or (wp.norm_l2(p1) < MJ_MINVAL):
    return -1.0, wp.vec3(MJ_MAXVAL), wp.vec3(MJ_MAXVAL), -1.0

  # construct 2D frame for circle wrap
  if geomtype == WrapType.SPHERE:
    # 1st axis = p0
    axis0, _ = math.normalize_with_norm(p0)

    # normal to p0-0-p1 plane = cross(p0, p1)
    normal = wp.cross(p0, p1)
    normal, nrm = math.normalize_with_norm(normal)

    # if (p0, p1) parallel: different normal
    if nrm < MJ_MINVAL:
      # find max component of axis0
      axis0_abs = wp.abs(axis0)
      i = int(0)
      if (axis0_abs[1] > axis0_abs[0]) and (axis0_abs[1] > axis0_abs[2]):
        i = 1
      if (axis0_abs[2] > axis0_abs[0]) and (axis0_abs[2] > axis0_abs[1]):
        i = 2

      # init second axis: 0 at i; 1 elsewhere
      axis1 = wp.vec3(1.0)
      axis1[i] = 0.0

      # recompute normal
      normal = wp.cross(axis0, axis1)
      normal, _ = math.normalize_with_norm(normal)

    # 2nd axis = cross(normal, p0)
    axis1 = wp.cross(normal, axis0)
    axis1, _ = math.normalize_with_norm(axis1)
  else:  # WrapType.CYLINDER
    # 1st axis = x
    axis0 = wp.vec3(1.0, 0.0, 0.0)

    # 2nd axis = y
    axis1 = wp.vec3(0.0, 1.0, 0.0)

  # project points in 2D frame: p => end
  end = wp.vec4(
    wp.dot(p0, axis0),
    wp.dot(p0, axis1),
    wp.dot(p1, axis0),
    wp.dot(p1, axis1),
  )

  # handle sidesite
  valid_side = wp.norm_l2(side) < MJ_MAXVAL

  if valid_side:
    # side point: apply same projection as x0, x1
    sidepnt = matT @ (side - pos)

    # side point: project and rescale
    sidepnt_proj = wp.vec2(
      wp.dot(sidepnt, axis0),
      wp.dot(sidepnt, axis1),
    )

    sidepnt_proj, sidenrm = math.normalize_with_norm(sidepnt_proj)
    if sidenrm < MJ_MINVAL:
      sidepnt_proj = wp.vec2(1.0, 0.0)
    sidepnt_proj *= radius
  else:
    sidepnt_proj = wp.vec2(MJ_MAXVAL)

  # apply inside wrap
  if valid_side and wp.norm_l2(sidepnt) < radius:
    wlen, pnt0, pnt1 = wrap_inside(end, radius)
  else:  # apply circle wrap
    wlen, pnt0, pnt1 = wrap_circle(end, sidepnt_proj, radius)

  # no wrap: return
  if wlen < 0.0:
    return -1.0, wp.vec3(MJ_MAXVAL), wp.vec3(MJ_MAXVAL), -1.0

  # reconstruct 3D points in local frame: res
  res0 = axis0 * pnt0[0] + axis1 * pnt0[1]
  res1 = axis0 * pnt1[0] + axis1 * pnt1[1]

  # cylinder: correct along z
  theta = float(-1.0)
  if geomtype == WrapType.CYLINDER:
    # set vertical coordinates
    L0 = wp.sqrt((p0[0] - res0[0]) * (p0[0] - res0[0]) + (p0[1] - res0[1]) * (p0[1] - res0[1]))
    L1 = wp.sqrt((p1[0] - res1[0]) * (p1[0] - res1[0]) + (p1[1] - res1[1]) * (p1[1] - res1[1]))
    res0[2] = p0[2] + (p1[2] - p0[2]) * math.safe_div(L0, L0 + wlen + L1)
    res1[2] = p0[2] + (p1[2] - p0[2]) * math.safe_div(L0 + wlen, L0 + wlen + L1)

    # geodesic turning angle delta_phi * cos(pitch) from local planar lengths
    if wlen > 0.0:
      if radius > MJ_MINVAL:
        tot = L0 + wlen + L1
        dz = p1[2] - p0[2]
        adz = wp.abs(dz)
        if adz <= tot:
          s = dz / tot
          cosg = 1.0 / wp.sqrt(1.0 + s * s)
        else:
          s = tot / adz
          cosg = s / wp.sqrt(1.0 + s * s)
        theta = (wlen / radius) * cosg
      else:
        theta = 0.0

    # correct wlen for height
    height = wp.abs(res1[2] - res0[2])
    wlen = wp.sqrt(wlen * wlen + height * height)
  elif wlen > 0.0:
    if radius > MJ_MINVAL:
      theta = wlen / radius
    else:
      theta = 0.0

  # map back to global frame: wpnt
  wpnt0 = mat @ res0 + pos
  wpnt1 = mat @ res1 + pos

  return wlen, wpnt0, wpnt1, theta


@wp.func
def wrap(
  x0: wp.vec3, x1: wp.vec3, pos: wp.vec3, mat: wp.mat33, radius: float, geomtype: int, side: wp.vec3
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Wrap tendons around spheres and cylinders."""
  wlen, wpnt0, wpnt1, _ = wrap_geom(x0, x1, pos, mat, radius, geomtype, side)
  return wlen, wpnt0, wpnt1


# planar chain: element 0 is the start point, or a start circle that the path leaves with a given
# orientation, elements 1..m are the circles, element m + 1 is the end point; the polyline passes
# through the start point (or center), the sidesites projected onto their circles and the end point


@wp.func
def _chain_circle(end: wp.vec4, circle: wp.array[wp.vec3], m: int, i: int, r0: float) -> wp.vec3:
  """Center and radius of chain element i, radius r0 for the start, 0 for the end point."""
  if i == 0:
    return wp.vec3(end[0], end[1], r0)
  if i > m:
    return wp.vec3(end[2], end[3], 0.0)
  return circle[i - 1]


@wp.func
def _sweep(c: wp.vec2, a: wp.vec2, b: wp.vec2) -> float:
  """Signed angle swept by the segment a -> b around c, in (-pi, pi]."""
  return _winding_angle(a - c, b - c)


@wp.func
def axis_frame(z: wp.vec3) -> wp.mat33:
  """Builds an SO(3) frame whose z-axis is normalized z, spin-independent."""
  z = wp.normalize(z)
  b, c = math.orthogonals(z)
  return wp.matrix_from_cols(b, c, z)


@wp.func
def _sweep_spool(c: wp.vec2, a: wp.vec2, b: wp.vec2, o0: int) -> float:
  """Signed angle swept by a -> b around c, breaking antiparallel ties to side o0*pi."""
  p = a - c
  q = b - c
  cross = p[0] * q[1] - p[1] * q[0]
  dot = wp.dot(p, q)
  ang = wp.atan2(cross, dot)
  # 128 * FLT_EPSILON = 2^-16
  if dot < 0.0 and wp.abs(cross) <= 1.52587890625e-5 * (-dot):
    if o0 > 0 and ang < 0.0:
      ang += 2.0 * wp.pi
    elif o0 < 0 and ang > 0.0:
      ang -= 2.0 * wp.pi
  return ang


@wp.func
def _chain_winding(pre: wp.array[float], m: int, k: int, i: int, j: int) -> float:
  """Winding angle of the polyline from element i to element j around the center of circle k."""
  adr = (k - 1) * (m + 2)
  return pre[adr + j] - pre[adr + i]


@wp.func
def _seg_dist2(p: wp.vec2, a: wp.vec2, b: wp.vec2) -> float:
  """Squared distance from point p to segment a-b."""
  ab = b - a
  ap = p - a
  dd = wp.dot(ab, ab)
  t = float(0.0)
  if dd > 0.0:
    t = wp.clamp(wp.dot(ap, ab) / dd, 0.0, 1.0)
  e = ap - t * ab
  return wp.dot(e, e)


@wp.func
def _chain_tangent(
  # In:
  end: wp.vec4,
  circle: wp.array[wp.vec3],
  m: int,
  i: int,
  oi: int,
  j: int,
  oj: int,
  r0: float,
) -> Tuple[wp.vec4, wp.vec2]:
  """Common tangent from element i to element j.

  Args:
    end: Endpoints.
    circle: Circle centers and radii.
    m: Number of circles.
    i: Element where the tangent leaves.
    oi: Orientation at i (1: counterclockwise, -1: clockwise, ignored for endpoints).
    j: Element where the tangent arrives.
    oj: Orientation at j.
    r0: Radius of the start circle, 0 for a start point.

  Returns:
    Tangent points (ti, tj) and unit direction; overlapping circles on opposite sides are pinched at
    a common point.
  """
  ci3 = _chain_circle(end, circle, m, i, r0)
  cj3 = _chain_circle(end, circle, m, j, r0)
  ci = wp.vec2(ci3[0], ci3[1])
  cj = wp.vec2(cj3[0], cj3[1])
  ri = ci3[2]
  rj = cj3[2]
  dif = cj - ci
  dist = wp.sqrt(wp.dot(dif, dif))

  # tangent line: dif . w = oi * ri - oj * rj, with w the right perpendicular of u
  rho = float(oi) * ri - float(oj) * rj
  x = wp.where(rho < 0.0, -2.0, 2.0)
  if dist > MJ_MINVAL:
    x = rho / dist
  phi = wp.atan2(dif[1], dif[0]) + wp.asin(wp.clamp(x, -1.0, 1.0))
  u = wp.vec2(wp.cos(phi), wp.sin(phi))

  # tangent points: the outward normal is o * w at both ends
  sri = float(oi) * ri
  srj = float(oj) * rj
  tan = wp.vec4(ci[0] + sri * u[1], ci[1] - sri * u[0], cj[0] + srj * u[1], cj[1] - srj * u[0])

  # no cross tangent (overlapping circles, opposite sides): pinch at the radius-weighted point
  if wp.abs(x) >= 1.0 and oi * oj < 0 and ri > 0.0 and rj > 0.0:
    pinch = (rj * ci + ri * cj) / (ri + rj)
    tan = wp.vec4(pinch[0], pinch[1], pinch[0], pinch[1])

  return tan, u


@wp.func
def _chain_check(
  # In:
  circle: wp.array[wp.vec3],
  poly: wp.array[wp.vec2],
  pre: wp.array[float],
  m: int,
  k: int,
  i: int,
  ti: wp.vec2,
  j: int,
  tj: wp.vec2,
) -> bool:
  """Checks the straight piece from element i (point ti) to element j (point tj) against circle k.

  The piece must clear k, and when closed onto the polyline points of i and j, it must have the same
  winding angle around the center of k as the polyline.
  """
  ck3 = circle[k - 1]
  ck = wp.vec2(ck3[0], ck3[1])
  rk = ck3[2]
  if _seg_dist2(ck, ti, tj) < rk * rk:
    return False
  w = _sweep(ck, poly[i], ti) + _sweep(ck, ti, tj) + _sweep(ck, tj, poly[j])
  return wp.abs(w - _chain_winding(pre, m, k, i, j)) < wp.pi


@wp.func
def _chain_valid(
  # In:
  circle: wp.array[wp.vec3],
  poly: wp.array[wp.vec2],
  pre: wp.array[float],
  orient: wp.array[int],
  m: int,
  i: int,
  ti: wp.vec2,
  j: int,
  tj: wp.vec2,
  check_all: bool,
) -> bool:
  """Checks a straight piece against the touchable circles other than its ends: all, or between."""
  for k in range(1, m + 1):
    if orient[k - 1] == 0 or k == i or k == j or (not check_all and (k < i or k > j)):
      continue
    if not _chain_check(circle, poly, pre, m, k, i, ti, j, tj):
      return False
  return True


@wp.func
def _chain_angle(
  # In:
  circle: wp.array[wp.vec3],
  poly: wp.array[wp.vec2],
  pre: wp.array[float],
  m: int,
  h: int,
  tha: wp.vec4,
  a: int,
  tab: wp.vec4,
  b: int,
) -> float:
  """Signed arc angle on circle a, entered by the piece tha from element h, left by the piece tab.

  The winding angle of the polyline from h to b around the center of a, minus that of the rest of
  the path closed onto the polyline (tangent pieces h -> a and a -> b, arcs on h and b).
  """
  ca3 = circle[a - 1]
  ca = wp.vec2(ca3[0], ca3[1])
  th = wp.vec2(tha[0], tha[1])
  tin = wp.vec2(tha[2], tha[3])
  tout = wp.vec2(tab[0], tab[1])
  tb = wp.vec2(tab[2], tab[3])
  rest = _sweep(ca, poly[h], th) + _sweep(ca, th, tin) + _sweep(ca, tout, tb) + _sweep(ca, tb, poly[b])
  return _chain_winding(pre, m, a, h, b) - rest


@wp.func
def _chain_dp(
  # In:
  end: wp.vec4,
  circle: wp.array[wp.vec3],
  poly: wp.array[wp.vec2],
  pre: wp.array[float],
  orient: wp.array[int],
  m: int,
  r0: float,
  o0: int,
  check_all: bool,
  # Out:
  node_out: wp.array[wp.vec2i],
  tan_out: wp.array[wp.vec4],
  best_out: wp.array[float],
  arg_out: wp.array[int],
  path_out: wp.array[wp.vec2i],
) -> int:
  """Shortest path through the DAG of valid tangent pieces.

  The nodes are start, (circle, orientation) for both orientations of each touchable circle, and
  end; arc angles must agree with their orientations.

  Returns:
    Number of path elements (0 if none), written to path_out as (element, orientation).
  """
  # nodes
  node_out[0] = wp.vec2i(0, o0)
  n = int(1)
  for k in range(1, m + 1):
    if orient[k - 1] != 0:
      node_out[n] = wp.vec2i(k, 1)
      node_out[n + 1] = wp.vec2i(k, -1)
      n += 2
  node_out[n] = wp.vec2i(m + 1, 0)
  n += 1

  # tangent pieces and their validity: arg is -2 for invalid pieces
  for a in range(n - 1):
    na = node_out[a]
    for b in range(a + 1, n):
      ab = a * n + b
      best_out[ab] = MJ_MAXVAL
      arg_out[ab] = -2
      nb = node_out[b]
      if na[0] < nb[0]:
        tan, u = _chain_tangent(end, circle, m, na[0], na[1], nb[0], nb[1], r0)
        tan_out[ab] = tan
        ti = wp.vec2(tan[0], tan[1])
        tj = wp.vec2(tan[2], tan[3])
        if _chain_valid(circle, poly, pre, orient, m, na[0], ti, nb[0], tj, check_all):
          arg_out[ab] = -1

  # first piece from the start point
  for b in range(1, n):
    if arg_out[b] != -2:
      t0b = tan_out[b]
      best_out[b] = wp.length(wp.vec2(t0b[2] - t0b[0], t0b[3] - t0b[1]))

  # shortest path ending with piece a -> b, over the previous element h
  for a in range(1, n - 1):
    na = node_out[a]
    ra = circle[na[0] - 1][2]
    for b in range(a + 1, n):
      ab = a * n + b
      if arg_out[ab] == -2:
        continue
      tab = tan_out[ab]
      length = wp.length(wp.vec2(tab[2] - tab[0], tab[3] - tab[1]))
      nb = node_out[b]
      for h in range(a):
        ha = h * n + a
        nh = node_out[h]
        best_ha = best_out[ha]
        if nh[0] >= na[0] or best_ha >= MJ_MAXVAL:
          continue
        alpha = _chain_angle(circle, poly, pre, m, nh[0], tan_out[ha], na[0], tab, nb[0])
        if float(na[1]) * alpha < -MJ_MINVAL:
          continue
        cand = best_ha + ra * wp.abs(alpha) + length
        if cand < best_out[ab]:
          best_out[ab] = cand
          arg_out[ab] = h

  # shortest last piece
  last = int(-1)
  bestlen = float(MJ_MAXVAL)
  for a in range(n - 1):
    best_a = best_out[a * n + n - 1]
    if best_a < bestlen:
      bestlen = best_a
      last = a
  if last < 0:
    return 0

  # path length
  npath = int(1)
  ia = int(last)
  ib = int(n - 1)
  for _step in range(n):
    if ia < 0:
      break
    npath += 1
    ih = arg_out[ia * n + ib]
    ib = ia
    ia = ih

  # backtrack, writing from the end
  path_out[npath - 1] = wp.vec2i(m + 1, 0)
  q = int(npath - 2)
  ia = int(last)
  ib = int(n - 1)
  for _step in range(n):
    if ia < 0:
      break
    path_out[q] = node_out[ia]
    q -= 1
    ih = arg_out[ia * n + ib]
    ib = ia
    ia = ih

  return npath


@wp.func
def wrap_chain(
  # In:
  end: wp.vec4,
  m: int,
  circle: wp.array[wp.vec3],
  poly: wp.array[wp.vec2],
  r0: float,
  o0: int,
  # Out:
  pre_out: wp.array[float],
  orient_out: wp.array[int],
  node_out: wp.array[wp.vec2i],
  tan_out: wp.array[wp.vec4],
  best_out: wp.array[float],
  arg_out: wp.array[int],
  path_out: wp.array[wp.vec2i],
) -> int:
  """Planar wrap over a chain of circles.

  The shortest path from the start to the end point that is homotopic, in the plane minus the
  circles, to the polyline through the sidesites projected onto their circles; circles are visited
  in order, and lifted off when the path does not touch them. Unlike MuJoCo, the path is always
  computed with the dynamic program (MuJoCo first tries a funnel, verified against the same
  conditions).

  Args:
    end: Start and end points, the start is the center of the start circle if r0 > 0.
    m: Number of circles.
    circle: Circle centers and radii (m,).
    poly: Polyline: start point, sidesites projected onto their circles, end point (m + 2,).
    r0: Radius of the start circle that the path leaves, 0 for a start point.
    o0: Orientation leaving the start circle (1: CCW, -1: CW); if r0 == 0, resolves initial ties.
    pre_out: Prefix sums of polyline winding angles around each center (m * (m + 2),).
    orient_out: Local turn sign of the polyline at each sidesite, 0 if not touchable (m,).
    node_out: Scratch for the path nodes (2 * m + 2,).
    tan_out: Scratch for the tangent pieces ((2 * m + 2)^2,).
    best_out: Scratch for the shortest path lengths ((2 * m + 2)^2,).
    arg_out: Scratch for the shortest path predecessors ((2 * m + 2)^2,).
    path_out: Path elements and orientations (m + 2,).

  Returns:
    Number of path elements.
  """
  # prefix windings, local turn signs
  for k in range(m):
    ck3 = circle[k]
    ck = wp.vec2(ck3[0], ck3[1])
    adr = k * (m + 2)
    w = float(0.0)
    pre_out[adr] = 0.0
    for q in range(m + 1):
      if q == 0 and o0 != 0:
        w += _sweep_spool(ck, poly[0], poly[1], o0)
      else:
        w += _sweep(ck, poly[q], poly[q + 1])
      pre_out[adr + q + 1] = w

  # touchable circles: positive radius, no endpoint inside, not contained in another circle
  end0 = wp.vec2(end[0], end[1])
  end1 = wp.vec2(end[2], end[3])
  for k in range(m):
    ck3 = circle[k]
    ck = wp.vec2(ck3[0], ck3[1])
    rk = ck3[2]
    keep = bool(rk >= MJ_MINVAL and wp.length(end0 - ck) >= rk and wp.length(end1 - ck) >= rk)
    if keep:
      for j in range(m):
        cj3 = circle[j]
        rj = cj3[2]
        if j != k and wp.length(ck - wp.vec2(cj3[0], cj3[1])) + rk <= rj and (rk < rj or j < k):
          keep = False
          break
    adr = k * (m + 2)
    turn = pre_out[adr + k + 2] - pre_out[adr + k]
    orient_out[k] = wp.where(keep, wp.where(turn > 0.0, 1, -1), 0)

  # shortest valid path, checked against all circles or only those it passes
  o0_start = wp.where(r0 > 0.0, o0, 0)
  npath = _chain_dp(
    end, circle, poly, pre_out, orient_out, m, r0, o0_start, True, node_out, tan_out, best_out, arg_out, path_out
  )
  if npath == 0:
    npath = _chain_dp(
      end, circle, poly, pre_out, orient_out, m, r0, o0_start, False, node_out, tan_out, best_out, arg_out, path_out
    )
  if npath > 0:
    return npath

  # no valid path (out-of-order geodesic or overlapping circles): touch all circles
  path_out[0] = wp.vec2i(0, o0_start)
  nall = int(1)
  for k in range(1, m + 1):
    o = orient_out[k - 1]
    if o != 0:
      path_out[nall] = wp.vec2i(k, o)
      nall += 1
  path_out[nall] = wp.vec2i(m + 1, 0)
  return nall + 1


@wp.func
def chain_piece(
  # In:
  end: wp.vec4,
  m: int,
  circle: wp.array[wp.vec3],
  poly: wp.array[wp.vec2],
  pre: wp.array[float],
  path: wp.array[wp.vec2i],
  q: int,
  prev: wp.vec4,
  r0: float,
) -> Tuple[wp.vec4, wp.vec2, float]:
  """Straight piece q of a chain path, see wrap_chain.

  Args:
    end: Start and end points.
    m: Number of circles.
    circle: Circle centers and radii (m,).
    poly: Polyline (m + 2,).
    pre: Prefix sums of polyline winding angles (m * (m + 2),).
    path: Path elements and orientations.
    q: Piece index.
    prev: Tangent points of piece q - 1 (ignored for q = 0).
    r0: Radius of the start circle, 0 for a start point.

  Returns:
    Tangent points of the piece, its unit direction, and the signed arc angle on the circle where
    the piece starts (counterclockwise is positive, 0 for q = 0).
  """
  e0 = path[q]
  e1 = path[q + 1]
  tan, u = _chain_tangent(end, circle, m, e0[0], e0[1], e1[0], e1[1], r0)
  alpha = float(0.0)
  if q > 0:
    alpha = _chain_angle(circle, poly, pre, m, path[q - 1][0], prev, e0[0], tan, e1[0])
  return tan, u, alpha


@wp.func
def wrap_spool(
  # In:
  x0: wp.vec3,
  x1: wp.vec3,
  pos: wp.vec3,
  mat: wp.mat33,
  radius: float,
  wind: float,
) -> Tuple[float, wp.vec3, wp.vec3]:
  """Wind tendon around a cylinder, starting at a point fixed to it, by any number of turns.

  Args:
    x0: 3D endpoint, fixed to the cylinder.
    x1: 3D endpoint.
    pos: Position of geom.
    mat: Orientation of geom.
    radius: Geom radius.
    wind: Predicted winding angle from x0 to x1 around the cylinder axis; the winding angle is the
          branch of the angle between the endpoints that is nearest to it.

  Returns:
    Length of wrap else -1.0 if no wrap, pair of 3D wrap points.
  """
  # map sites to an axis-only frame, independent of spin around the cylinder axis
  mat = axis_frame(mat[:, 2])
  matT = wp.transpose(mat)
  p0 = matT @ (x0 - pos)
  p1 = matT @ (x1 - pos)

  # too close to origin: return
  if (wp.norm_l2(p0) < MJ_MINVAL) or (wp.norm_l2(p1) < MJ_MINVAL):
    return -1.0, wp.vec3(MJ_MAXVAL), wp.vec3(MJ_MAXVAL)

  # wind in the plane of the cylinder
  wlen, pnt0, pnt1 = _wrap_spool_circle(wp.vec4(p0[0], p0[1], p1[0], p1[1]), wind, radius)

  # no wrap: return
  if wlen < 0.0:
    return -1.0, wp.vec3(MJ_MAXVAL), wp.vec3(MJ_MAXVAL)

  # correct along z: the height is linear in the length of the path
  L0 = wp.length(wp.vec2(p0[0], p0[1]) - pnt0)
  L1 = wp.length(wp.vec2(p1[0], p1[1]) - pnt1)
  inv_length = math.safe_div(1.0, L0 + wlen + L1)
  res0 = wp.vec3(pnt0[0], pnt0[1], p0[2] + (p1[2] - p0[2]) * L0 * inv_length)
  res1 = wp.vec3(pnt1[0], pnt1[1], p0[2] + (p1[2] - p0[2]) * (L0 + wlen) * inv_length)

  # correct wlen for height
  height = res1[2] - res0[2]
  wlen = wp.sqrt(wlen * wlen + height * height)

  # map back to global frame: wpnt
  wpnt0 = mat @ res0 + pos
  wpnt1 = mat @ res1 + pos

  return wlen, wpnt0, wpnt1


@wp.func
def muscle_gain_length(length: float, lmin: float, lmax: float) -> float:
  """Normalized muscle length-gain curve."""
  if (lmin > length) or (length > lmax):
    return 0.0

  # mid-ranges (maximum is at 1.0)
  a = 0.5 * (lmin + 1.0)
  b = 0.5 * (1.0 + lmax)

  if length <= a:
    x = (length - lmin) / wp.max(MJ_MINVAL, a - lmin)
    return 0.5 * x * x
  elif length <= 1.0:
    x = (1.0 - length) / wp.max(MJ_MINVAL, 1.0 - a)
    return 1.0 - 0.5 * x * x
  elif length <= b:
    x = (length - 1.0) / wp.max(MJ_MINVAL, b - 1.0)
    return 1.0 - 0.5 * x * x
  else:
    x = (lmax - length) / wp.max(MJ_MINVAL, lmax - b)
    return 0.5 * x * x


@wp.func
def muscle_gain(len: float, vel: float, lengthrange: wp.vec2, acc0: float, prm: vec10) -> float:
  """Muscle active force, prm = (range[2], force, scale, lmin, lmax, vmax, fpmax, fvmax)."""
  # unpack parameters
  range_ = wp.vec2(prm[0], prm[1])
  force = prm[2]
  scale = prm[3]
  lmin = prm[4]
  lmax = prm[5]
  vmax = prm[6]
  fvmax = prm[8]

  # scale force if negative
  if force < 0.0:
    force = scale / wp.max(MJ_MINVAL, acc0)

  # optimum length
  L0 = (lengthrange[1] - lengthrange[0]) / wp.max(MJ_MINVAL, range_[1] - range_[0])

  # normalized length and velocity
  L = range_[0] + (len - lengthrange[0]) / wp.max(MJ_MINVAL, L0)
  V = vel / wp.max(MJ_MINVAL, L0 * vmax)

  # length curve
  FL = muscle_gain_length(L, lmin, lmax)

  # velocity curve
  y = fvmax - 1.0
  if V <= -1.0:
    FV = 0.0
  elif V <= 0.0:
    FV = (V + 1.0) * (V + 1.0)
  elif V <= y:
    FV = fvmax - (y - V) * (y - V) / wp.max(MJ_MINVAL, y)
  else:
    FV = fvmax

  # compute FVL and scale, make it negative
  return -force * FL * FV


@wp.func
def muscle_bias(len: float, lengthrange: wp.vec2, acc0: float, prm: vec10) -> float:
  """Calculates muscle passive force.

  prm = (range[2], force, scale, lmin, lmax, vmax, fpmax, fvmax).
  """
  # unpack parameters
  range_ = wp.vec2(prm[0], prm[1])
  force = prm[2]
  scale = prm[3]
  lmax = prm[5]
  fpmax = prm[7]

  # scale force if negative
  if force < 0.0:
    force = scale / wp.max(MJ_MINVAL, acc0)

  # optimum length
  L0 = (lengthrange[1] - lengthrange[0]) / wp.max(MJ_MINVAL, range_[1] - range_[0])

  # normalized length
  L = range_[0] + (len - lengthrange[0]) / wp.max(MJ_MINVAL, L0)

  # half-quadratic to (L0 + lmax) / 2, linear beyond
  b = 0.5 * (1.0 + lmax)
  if L <= 1.0:
    return 0.0
  elif L <= b:
    x = (L - 1.0) / wp.max(MJ_MINVAL, b - 1.0)
    return -force * fpmax * 0.5 * x * x
  else:
    x = (L - b) / wp.max(MJ_MINVAL, b - 1.0)
    return -force * fpmax * (0.5 + x)


@wp.func
def muscle_gain_length_deriv(length: float, lmin: float, lmax: float) -> float:
  """Derivative of muscle_gain_length w.r.t length."""
  if (lmin > length) or (length > lmax):
    return 0.0

  a = 0.5 * (lmin + 1.0)
  b = 0.5 * (1.0 + lmax)

  if length <= a:
    x = (length - lmin) / wp.max(MJ_MINVAL, a - lmin)
    return x / wp.max(MJ_MINVAL, a - lmin)
  elif length <= 1.0:
    x = (1.0 - length) / wp.max(MJ_MINVAL, 1.0 - a)
    return x / wp.max(MJ_MINVAL, 1.0 - a)
  elif length <= b:
    x = (length - 1.0) / wp.max(MJ_MINVAL, b - 1.0)
    return -x / wp.max(MJ_MINVAL, b - 1.0)
  else:
    x = (lmax - length) / wp.max(MJ_MINVAL, lmax - b)
    return -x / wp.max(MJ_MINVAL, lmax - b)


@wp.func
def muscle_gain_len_deriv(len: float, vel: float, lengthrange: wp.vec2, acc0: float, prm: vec10) -> float:
  """Derivative of muscle_gain w.r.t length."""
  range_ = wp.vec2(prm[0], prm[1])
  force = prm[2]
  scale = prm[3]
  lmin = prm[4]
  lmax = prm[5]
  vmax = prm[6]
  fvmax = prm[8]

  if force < 0.0:
    force = scale / wp.max(MJ_MINVAL, acc0)

  L0 = (lengthrange[1] - lengthrange[0]) / wp.max(MJ_MINVAL, range_[1] - range_[0])
  L = range_[0] + (len - lengthrange[0]) / wp.max(MJ_MINVAL, L0)
  V = vel / wp.max(MJ_MINVAL, L0 * vmax)

  dFL = muscle_gain_length_deriv(L, lmin, lmax)

  y = fvmax - 1.0
  if V <= -1.0:
    FV = 0.0
  elif V <= 0.0:
    FV = (V + 1.0) * (V + 1.0)
  elif V <= y:
    FV = fvmax - (y - V) * (y - V) / wp.max(MJ_MINVAL, y)
  else:
    FV = fvmax

  return -force * dFL * FV / wp.max(MJ_MINVAL, L0)


@wp.func
def muscle_bias_len_deriv(len: float, lengthrange: wp.vec2, acc0: float, prm: vec10) -> float:
  """Derivative of muscle_bias w.r.t length."""
  range_ = wp.vec2(prm[0], prm[1])
  force = prm[2]
  scale = prm[3]
  lmax = prm[5]
  fpmax = prm[7]

  if force < 0.0:
    force = scale / wp.max(MJ_MINVAL, acc0)

  L0 = (lengthrange[1] - lengthrange[0]) / wp.max(MJ_MINVAL, range_[1] - range_[0])
  L = range_[0] + (len - lengthrange[0]) / wp.max(MJ_MINVAL, L0)

  b = 0.5 * (1.0 + lmax)
  if L <= 1.0:
    dFP = 0.0
  elif L <= b:
    x = (L - 1.0) / wp.max(MJ_MINVAL, b - 1.0)
    dFP = x / wp.max(MJ_MINVAL, b - 1.0)
  else:
    dFP = 1.0 / wp.max(MJ_MINVAL, b - 1.0)

  return -force * fpmax * dFP / wp.max(MJ_MINVAL, L0)


@wp.func
def muscle_gain_vel_deriv(len: float, vel: float, lengthrange: wp.vec2, acc0: float, prm: vec10) -> float:
  """Derivative of muscle_gain w.r.t velocity."""
  range_ = wp.vec2(prm[0], prm[1])
  force = prm[2]
  scale = prm[3]
  lmin = prm[4]
  lmax = prm[5]
  vmax = prm[6]
  fvmax = prm[8]

  if force < 0.0:
    force = scale / wp.max(MJ_MINVAL, acc0)

  L0 = (lengthrange[1] - lengthrange[0]) / wp.max(MJ_MINVAL, range_[1] - range_[0])
  L = range_[0] + (len - lengthrange[0]) / wp.max(MJ_MINVAL, L0)
  V = vel / wp.max(MJ_MINVAL, L0 * vmax)

  FL = muscle_gain_length(L, lmin, lmax)

  y = fvmax - 1.0
  if V <= -1.0:
    dFV = 0.0
  elif V <= 0.0:
    dFV = 2.0 * V + 2.0
  elif V <= y:
    dFV = (-2.0 * V + 2.0 * y) / wp.max(MJ_MINVAL, y)
  else:
    dFV = 0.0

  return -force * FL * dFV / wp.max(MJ_MINVAL, L0 * vmax)


@wp.func
def _sigmoid(x: float) -> float:
  """Sigmoid function over 0 <= x <= 1 using quintic polynomial."""
  if x <= 0.0:
    return 0.0

  if x >= 1.0:
    return 1.0

  # sigmoid f(x) = 6 * x^5 - 15 * x^4 + 10 * x^3
  # solution of f(0) = f'(0) = f''(0) = 0, f(1) = 1, f'(1) = f''(1) = 0
  return x * x * x * (3.0 * x * (2.0 * x - 5.0) + 10.0)


@wp.func
def actuator_disabled(disableactuator: int, group: int) -> bool:
  """Returns True if the actuator group is disabled, matching mj_actuatorDisabled."""
  if group < 0 or group > 30:
    return False
  return (disableactuator & (1 << group)) != 0


@wp.func
def muscle_dynamics_timescale(dctrl: float, tau_act: float, tau_deact: float, smooth_width: float) -> float:
  """Muscle time constant with optional smoothing."""
  # hard switching
  if smooth_width < MJ_MINVAL:
    if dctrl > 0.0:
      return tau_act
    else:
      return tau_deact
  else:  # smooth switching
    # scale by width, center around 0.5 midpoint, rescale to bounds
    return tau_deact + (tau_act - tau_deact) * _sigmoid(dctrl / smooth_width + 0.5)


@wp.func
def muscle_dynamics(control: float, activation: float, prm: vec10) -> float:
  """Muscle activation dynamics, prm = (tau_act, tau_deact, smooth_width)."""
  # clamp control
  ctrlclamp = wp.clamp(control, 0.0, 1.0)

  # clamp activation
  actclamp = wp.clamp(activation, 0.0, 1.0)

  # compute timescales as in Millard et al. (2013) https://doi.org/10.1115/1.4023390
  tau_act = prm[0] * (0.5 + 1.5 * actclamp)  # activation timescale
  tau_deact = prm[1] / (0.5 + 1.5 * actclamp)  # deactivation timescale
  smooth_width = prm[2]  # width of smoothing sigmoid
  dctrl = ctrlclamp - activation  # excess excitation

  tau = muscle_dynamics_timescale(dctrl, tau_act, tau_deact, smooth_width)

  # filter output
  return dctrl / wp.max(MJ_MINVAL, tau)


@wp.func
def dcmotor_slots(dynprm: types.vec10, gainprm: types.vec10) -> types.vec6i:
  """Compute activation slot layout for a DC motor actuator.

  Each DC motor can have up to 5 optional activation states. This function
  determines which states are enabled (based on nonzero parameters) and
  assigns each a contiguous slot offset in the activation array.

  Returns a vec6i where:
    s[0]: slew rate     — enabled when dynprm[7] > 0  (slew rate limit)
    s[1]: integral      — enabled when gainprm[5] > 0 (integral gain ki)
    s[2]: temperature   — enabled when dynprm[2] > 0  (thermal resistance RT)
    s[3]: bristle       — enabled when dynprm[5] > 0  (LuGre stiffness sigma0)
    s[4]: current       — enabled when dynprm[0] > 0  (electrical time const te)
    s[5]: total number of active slots (num_slots)

  Enabled slots hold a contiguous offset (0, 1, 2, ...); disabled slots
  are set to -1.
  """
  s = types.vec6i(-1, -1, -1, -1, -1, 0)
  num_slots = 0
  if dynprm[7] > 0.0:
    s[0] = num_slots
    num_slots += 1
  if gainprm[5] > 0.0:
    s[1] = num_slots
    num_slots += 1
  if dynprm[2] > 0.0:
    s[2] = num_slots
    num_slots += 1
  if dynprm[5] > 0.0:
    s[3] = num_slots
    num_slots += 1
  if dynprm[0] > 0.0:
    s[4] = num_slots
    num_slots += 1
  s[5] = num_slots
  return s


@wp.func
def dcmotor_resistance(
  # Data in:
  act_in: wp.array2d[float],
  # In:
  worldid: int,
  actadr: int,
  dynprm: types.vec10,
  gainprm: types.vec10,
) -> float:
  """Compute DC motor winding resistance at operating temperature."""
  R = gainprm[0]
  if actadr >= 0 and dynprm[2] > 0.0:
    slots = dcmotor_slots(dynprm, gainprm)
    T = act_in[worldid, actadr + slots[2]]
    alpha = gainprm[2]
    T0 = gainprm[3]
    Ta = dynprm[4]
    R *= 1.0 + alpha * (T + Ta - T0)
  return wp.max(MJ_MINVAL, R)


@wp.func
def dcmotor_mech_force(
  # Data in:
  act_in: wp.array2d[float],
  act_dot_in: wp.array2d[float],
  # In:
  worldid: int,
  actadr: int,
  length: float,
  dynprm: types.vec10,
  gainprm: types.vec10,
  biasprm: types.vec10,
) -> float:
  """Compute DC motor mechanical force (cogging torque and LuGre friction)."""
  mech = 0.0

  # cogging torque
  A = biasprm[0]
  if A != 0.0:
    mech += A * wp.sin(biasprm[1] * length + biasprm[2])

  # LuGre friction
  sigma0 = dynprm[5]
  if actadr >= 0 and sigma0 > 0.0:
    sigma1 = dynprm[6]
    slots = dcmotor_slots(dynprm, gainprm)
    adr = actadr + slots[3]
    mech -= sigma0 * act_in[worldid, adr] + sigma1 * act_dot_in[worldid, adr]

  return mech


@wp.func
def lugre_stribeck(velocity: float, F_C: float, F_S: float, v_S: float) -> float:
  ratio = velocity / wp.max(MJ_MINVAL, v_S)
  return F_C + (F_S - F_C) * wp.exp(-ratio * ratio)


@wp.func
def clamp_ctrl(
  # Model:
  actuator_ctrllimited: wp.array[bool],
  actuator_ctrlrange: wp.array2d[wp.vec2],
  # Data in:
  ctrl_in: wp.array2d[float],
  # In:
  worldid: int,
  adr: int,
  dsbl_clampctrl: int,
) -> float:
  u = ctrl_in[worldid, adr]
  if actuator_ctrllimited[adr] and not dsbl_clampctrl:
    ctrlrange = actuator_ctrlrange[worldid % actuator_ctrlrange.shape[0], adr]
    u = wp.clamp(u, ctrlrange[0], ctrlrange[1])
  return u


@wp.func
def unpack_servo_inputs(
  # Model:
  actuator_ctrllimited: wp.array[bool],
  actuator_ctrlrange: wp.array2d[wp.vec2],
  # Data in:
  ctrl_in: wp.array2d[float],
  # In:
  worldid: int,
  uadr: int,
  spec: int,
  u_first: float,
  dsbl_clampctrl: int,
) -> wp.vec4:
  out = wp.vec4(0.0, 0.0, 0.0, 0.0)
  adr = uadr
  first_set = False
  if (spec & CtrlInput.POS) != 0:
    out[0] = u_first
    first_set = True
    adr += 1
  if (spec & CtrlInput.VEL) != 0:
    out[1] = (
      u_first if not first_set else clamp_ctrl(actuator_ctrllimited, actuator_ctrlrange, ctrl_in, worldid, adr, dsbl_clampctrl)
    )
    first_set = True
    adr += 1
  if (spec & CtrlInput.FF) != 0:
    out[2] = (
      u_first if not first_set else clamp_ctrl(actuator_ctrllimited, actuator_ctrlrange, ctrl_in, worldid, adr, dsbl_clampctrl)
    )
    first_set = True
    adr += 1
  if (spec & CtrlInput.VOLTAGE) != 0:
    out[3] = (
      u_first if not first_set else clamp_ctrl(actuator_ctrllimited, actuator_ctrlrange, ctrl_in, worldid, adr, dsbl_clampctrl)
    )
  return out


@wp.func
def dcmotor_voltage(
  # Model:
  actuator_ctrllimited: wp.array[bool],
  actuator_ctrlrange: wp.array2d[wp.vec2],
  # Data in:
  ctrl_in: wp.array2d[float],
  # In:
  worldid: int,
  uadr: int,
  spec: int,
  u_first: float,
  length: float,
  velocity: float,
  x_I: float,
  tau_gc: float,
  gainprm: types.vec10,
  dsbl_clampctrl: int,
) -> float:
  voltage = 0.0
  u4 = unpack_servo_inputs(
    actuator_ctrllimited,
    actuator_ctrlrange,
    ctrl_in,
    worldid,
    uadr,
    spec,
    u_first,
    dsbl_clampctrl,
  )

  if (spec & (CtrlInput.POS | CtrlInput.VEL | CtrlInput.FF)) != 0:
    kp = gainprm[4]
    ki = gainprm[5]
    kd = gainprm[6]
    torque = kp * (u4[0] - length) + kd * (u4[1] - velocity) + ki * x_I + u4[2]
    if tau_gc != 0.0:
      torque += tau_gc

    R = gainprm[0]
    K = gainprm[1]
    voltage = (R / K) * torque + K * velocity

    Vmax = gainprm[7]
    if Vmax > 0.0:
      voltage = wp.clamp(voltage, -Vmax, Vmax)

    return voltage + u4[3]
  else:
    if tau_gc != 0.0:
      voltage = (gainprm[0] / gainprm[1]) * tau_gc
    return voltage + u_first


@wp.func
def inside_geom(pos: wp.vec3, mat: wp.mat33, size: wp.vec3, geomtype: int, point: wp.vec3) -> bool:
  """Return True if point is inside primitive geom, False otherwise."""
  # vector from geom to point
  vec = point - pos

  # quick return for spheres, frame rotation not required
  if geomtype == GeomType.SPHERE:
    return wp.dot(vec, vec) < size[0] * size[0]

  # rotate into local frame
  plocal = wp.transpose(mat) @ vec

  # handle other geom types
  if geomtype == GeomType.CAPSULE:
    z = plocal[2]
    z_clamped = wp.clamp(z, -size[1], size[1])
    z_dif = z - z_clamped
    z_dist_sq = z_dif * z_dif
    return plocal[0] * plocal[0] + plocal[1] * plocal[1] + z_dist_sq < size[0] * size[0]
  elif geomtype == GeomType.ELLIPSOID:
    plocalsize = wp.cw_div(plocal, size)
    return wp.dot(plocalsize, plocalsize) < 1.0
  elif geomtype == GeomType.CYLINDER:
    return (wp.abs(plocal[2]) < size[1]) and (plocal[0] * plocal[0] + plocal[1] * plocal[1] < size[0] * size[0])
  elif geomtype == GeomType.BOX:
    return wp.abs(plocal[0]) < size[0] and wp.abs(plocal[1]) < size[1] and wp.abs(plocal[2]) < size[2]
  elif geomtype == GeomType.PLANE:
    return plocal[2] < 0.0

  return False


@wp.func
def equality_polynomial(data: vec12, x: float) -> tuple[float, float]:
  """Returns a joint or tendon equality's polynomial value and slope."""
  # Horner's method for polynomials
  value = data[0] + x * (data[1] + x * (data[2] + x * (data[3] + x * data[4])))
  slope = data[1] + x * (2.0 * data[2] + x * (3.0 * data[3] + x * 4.0 * data[4]))
  return value, slope


@wp.func
def _poly_force(linear: float, poly: wp.vec2, x: float, flg_odd: int) -> float:
  x_val = wp.where(flg_odd == 1, wp.abs(x), x)
  res = linear
  res += poly[0] * x_val
  res += poly[1] * x_val * x_val
  return res


@wp.func
def _poly_force_deriv(linear: float, poly: wp.vec2, x: float, flg_odd: int) -> float:
  x_val = wp.where(flg_odd == 1, wp.abs(x), x)
  res = linear
  res += 2.0 * poly[0] * x_val
  res += 3.0 * poly[1] * x_val * x_val
  return res


@wp.func
def poly_potential(linear: float, poly: wp.vec2, x: float, flg_odd: int) -> float:
  x_val = wp.where(flg_odd == 1, wp.abs(x), x)
  x_val2 = x_val * x_val
  x_val3 = x_val2 * x_val
  x_val4 = x_val3 * x_val

  res = 0.5 * linear * x_val2
  res += poly[0] * wp.static(1.0 / 3.0) * x_val3
  res += poly[1] * 0.25 * x_val4
  return res


@wp.func
def _actuator_target(
  # Model:
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  # In:
  objtype: int,
  objid: int,
  actuatorid: int,
) -> bool:
  """Returns whether an actuator's transmission target is a given joint or tendon."""
  if actuator_trnid[actuatorid][0] != objid:
    return False
  trntype = actuator_trntype[actuatorid]
  if objtype == ObjType.JOINT:
    return trntype == TrnType.JOINT or trntype == TrnType.JOINTINPARENT
  return trntype == TrnType.TENDON


@wp.func
def actuator_target_damping(
  # Model:
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_damping: wp.array2d[float],
  actuator_dampingpoly: wp.array2d[wp.vec2],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
  actuatorid: int,
) -> Tuple[float, wp.vec2]:
  """Returns actuator damping and high-order damping contributions to a joint or tendon.

  Contributions are scaled by gear^2. actuatorid is jnt_actuatorid or tendon_actuatorid of objid:
  -1: no actuator, >= 0: single actuator, < -1: scan all actuators.
  """
  damping = float(0.0)
  dpoly = wp.vec2(0.0)

  # single actuator contributes damping
  if actuatorid >= 0:
    gear = actuator_gear[worldid % actuator_gear.shape[0], actuatorid][0]
    damping = actuator_damping[worldid % actuator_damping.shape[0], actuatorid] * gear * gear
    dpoly = actuator_dampingpoly[worldid % actuator_dampingpoly.shape[0], actuatorid] * gear * gear

  # scan all actuators for contributions
  elif actuatorid < -1:
    for k in range(actuator_trntype.shape[0]):
      if not _actuator_target(actuator_trntype, actuator_trnid, objtype, objid, k):
        continue
      gear = actuator_gear[worldid % actuator_gear.shape[0], k][0]
      damping += actuator_damping[worldid % actuator_damping.shape[0], k] * gear * gear
      dpoly += actuator_dampingpoly[worldid % actuator_dampingpoly.shape[0], k] * gear * gear

  return damping, dpoly


@wp.func
def actuator_target_armature(
  # Model:
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_armature: wp.array2d[float],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  objtype: int,
  objid: int,
  actuatorid: int,
) -> float:
  """Returns actuator armature contribution to a joint or tendon.

  Contributions are scaled by gear^2. actuatorid is jnt_actuatorid or tendon_actuatorid of objid:
  -1: no actuator, >= 0: single actuator, < -1: scan all actuators.
  """
  armature = float(0.0)

  # single actuator contributes armature
  if actuatorid >= 0:
    gear = actuator_gear[worldid % actuator_gear.shape[0], actuatorid][0]
    armature = actuator_armature[worldid % actuator_armature.shape[0], actuatorid] * gear * gear

  # scan all actuators for contributions
  elif actuatorid < -1:
    for k in range(actuator_trntype.shape[0]):
      if not _actuator_target(actuator_trntype, actuator_trnid, objtype, objid, k):
        continue
      gear = actuator_gear[worldid % actuator_gear.shape[0], k][0]
      armature += actuator_armature[worldid % actuator_armature.shape[0], k] * gear * gear

  return armature


@wp.func
def dof_damping_total(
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
  # In:
  worldid: int,
  dofid: int,
) -> Tuple[float, wp.vec2]:
  """Returns dof damping and high-order damping, including actuator contributions."""
  jntid = dof_jntid[dofid]
  damping, dpoly = actuator_target_damping(
    actuator_trntype,
    actuator_trnid,
    actuator_damping,
    actuator_dampingpoly,
    actuator_gear,
    worldid,
    ObjType.JOINT,
    jntid,
    jnt_actuatorid[jntid],
  )
  damping += dof_damping[worldid % dof_damping.shape[0], dofid]
  dpoly += dof_dampingpoly[worldid % dof_dampingpoly.shape[0], dofid]
  return damping, dpoly


@wp.func
def tendon_damping_total(
  # Model:
  tendon_actuatorid: wp.array[int],
  tendon_damping: wp.array2d[float],
  tendon_dampingpoly: wp.array2d[wp.vec2],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_damping: wp.array2d[float],
  actuator_dampingpoly: wp.array2d[wp.vec2],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  tenid: int,
) -> Tuple[float, wp.vec2]:
  """Returns tendon damping and high-order damping, including actuator contributions."""
  damping, dpoly = actuator_target_damping(
    actuator_trntype,
    actuator_trnid,
    actuator_damping,
    actuator_dampingpoly,
    actuator_gear,
    worldid,
    ObjType.TENDON,
    tenid,
    tendon_actuatorid[tenid],
  )
  damping += tendon_damping[worldid % tendon_damping.shape[0], tenid]
  dpoly += tendon_dampingpoly[worldid % tendon_dampingpoly.shape[0], tenid]
  return damping, dpoly


@wp.func
def tendon_cable(
  # In:
  ttype: int,
  lower: float,
  upper: float,
  length: float,
  velocity: float,
  stiffness: float,
  spoly: wp.vec2,
  damping: float,
  dpoly: wp.vec2,
  dsbl_spring: bool,
  dsbl_damper: bool,
) -> Tuple[bool, float, float, float, float, float]:
  """Returns the pull-only spring-damper of a cable: spatial tendon with spring range [0, L], L > 0.

  With spring S = x * poly(x) at stretch x > 0 and damper D = v * poly(v), the tension is
  T = S * (1 + g * phi(D / (g * S))), phi(z) = z / sqrt(1 + z^2), g = 1 if D <= 0, g = 2 if D > 0,
  and T = 0 if x <= 0 or S <= 0.

  Returns:
    is_cable: whether the tendon is a cable, other outputs are zero if not
    frc: -T
    frc_spring: -S
    frc_damper: -(T - S)
    dTdx: derivative of T w.r.t. tendon length
    dTdv: derivative of T w.r.t. tendon velocity
  """
  is_cable = ttype == TendonType.SPATIAL and lower == 0.0 and upper > 0.0
  frc = float(0.0)
  frc_spring = float(0.0)
  frc_damper = float(0.0)
  dTdx = float(0.0)
  dTdv = float(0.0)

  x = length - upper
  S = float(0.0)
  if is_cable and x > 0.0 and not dsbl_spring:
    S = x * _poly_force(stiffness, spoly, x, 0)

  if S > 0.0:
    has_damper = not dsbl_damper and (damping != 0.0 or dpoly[0] != 0.0 or dpoly[1] != 0.0)
    D = float(0.0)
    if has_damper:
      D = velocity * _poly_force(damping, dpoly, velocity, 1)

    # tension T and its partials T_S, T_D, saturated outside the band |z| < 4096
    g = wp.where(D > 0.0, 2.0, 1.0)
    T_S = wp.where(D > 0.0, 3.0, 0.0)
    T_D = float(0.0)
    T = wp.where(D > 0.0, 3.0 * S, 0.0)
    frc_damper = wp.where(D > 0.0, -2.0 * S, S)
    ds = D / S
    in_band = wp.abs(ds) < 4096.0 * g
    if in_band:
      z = ds / g
      r2 = 1.0 / (1.0 + z * z)
      r = wp.sqrt(r2)
      u = z * r
      if D > 0.0:
        T_S = 1.0 + 2.0 * u * u * u
        T = S * (1.0 + 2.0 * u)
        frc_damper = wp.max(-D * r, -2.0 * S)
      else:
        a = r2 / (1.0 - u)  # 1 + u, without cancellation
        T_S = a * (1.0 - u + u * u)  # 1 + u^3
        T = S * a
        frc_damper = wp.where(D < 0.0, wp.min(-D * r, S), 0.0)
      T_D = r2 * r

    frc = -T
    frc_spring = -S
    if T_S != 0.0:
      dTdx = T_S * _poly_force_deriv(stiffness, spoly, x, 0)
    if T_D != 0.0 and has_damper:
      dTdv = T_D * _poly_force_deriv(damping, dpoly, velocity, 1)

  return is_cable, frc, frc_spring, frc_damper, dTdx, dTdv


@wp.func
def tendon_spring_damper(
  # Model:
  tendon_actuatorid: wp.array[int],
  tendon_plasticadr: wp.array[int],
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
  ten_length_in: wp.array2d[float],
  ten_velocity_in: wp.array2d[float],
  # In:
  worldid: int,
  tenid: int,
  ten_type: int,
  dsbl_spring: bool,
  dsbl_damper: bool,
  frc: float,
) -> float:
  """Adds smooth tendon spring and damper forces (including cables) to frc."""
  stiffness = tendon_stiffness[worldid % tendon_stiffness.shape[0], tenid]
  spoly = tendon_stiffnesspoly[worldid % tendon_stiffnesspoly.shape[0], tenid]
  damping, dpoly = tendon_damping_total(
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
  length = ten_length_in[worldid, tenid]
  v = ten_velocity_in[worldid, tenid]
  padr = tendon_plasticadr[tenid]
  if padr >= 0:
    lower = plastic_in[worldid, padr + 0]
    upper = plastic_in[worldid, padr + 1]
  else:
    lengthspring = tendon_lengthspring[worldid % tendon_lengthspring.shape[0], tenid]
    lower = lengthspring[0]
    upper = lengthspring[1]

  # cable: pull-only spring-damper (direct -T avoids -S + (S - T) cancellation)
  is_cable, frc_cable, _, _, _, _ = tendon_cable(
    ten_type, lower, upper, length, v, stiffness, spoly, damping, dpoly, dsbl_spring, dsbl_damper
  )
  if is_cable:
    frc += frc_cable
  else:
    if not dsbl_spring:
      if stiffness != 0.0 or spoly[0] != 0.0 or spoly[1] != 0.0:
        x = wp.where(length > upper, length - upper, wp.where(length < lower, length - lower, 0.0))
        frc += -x * _poly_force(stiffness, spoly, x, 0)
    if not dsbl_damper:
      if damping != 0.0 or dpoly[0] != 0.0 or dpoly[1] != 0.0:
        frc += -v * _poly_force(damping, dpoly, v, 1)
  return frc


@wp.func
def dof_armature_total(
  # Model:
  jnt_actuatorid: wp.array[int],
  dof_jntid: wp.array[int],
  dof_armature: wp.array2d[float],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_armature: wp.array2d[float],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  dofid: int,
) -> float:
  """Returns dof armature, including actuator contributions."""
  jntid = dof_jntid[dofid]
  armature = actuator_target_armature(
    actuator_trntype, actuator_trnid, actuator_armature, actuator_gear, worldid, ObjType.JOINT, jntid, jnt_actuatorid[jntid]
  )
  return dof_armature[worldid % dof_armature.shape[0], dofid] + armature


@wp.func
def tendon_armature_total(
  # Model:
  tendon_actuatorid: wp.array[int],
  tendon_armature: wp.array2d[float],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_armature: wp.array2d[float],
  actuator_gear: wp.array2d[wp.spatial_vector],
  # In:
  worldid: int,
  tenid: int,
) -> float:
  """Returns tendon armature, including actuator contributions."""
  armature = actuator_target_armature(
    actuator_trntype, actuator_trnid, actuator_armature, actuator_gear, worldid, ObjType.TENDON, tenid, tendon_actuatorid[tenid]
  )
  return tendon_armature[worldid % tendon_armature.shape[0], tenid] + armature


@wp.func
def joint_has_actuator_gravcomp(
  # Model:
  jnt_actuatorid: wp.array[int],
  actuator_trntype: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_gravcomp: wp.array[bool],
  # In:
  jntid: int,
) -> bool:
  """Returns True if an actuator attached to jntid applies its gravity compensation."""
  actuatorid = jnt_actuatorid[jntid]
  if actuatorid == -1:
    return False
  if actuatorid >= 0:
    return actuator_gravcomp[actuatorid]
  for k in range(actuator_trntype.shape[0]):
    if actuator_gravcomp[k]:
      if _actuator_target(actuator_trntype, actuator_trnid, ObjType.JOINT, jntid, k):
        return True
  return False


@wp.func
def actuator_gravcomp_force(
  # Model:
  opt_gravity: wp.array[wp.vec3],
  jnt_dofadr: wp.array[int],
  actuator_trnid: wp.array[wp.vec2i],
  actuator_gravcomp: wp.array[bool],
  actuator_gear: wp.array2d[wp.spatial_vector],
  flg_gravcomp: wp.array[int],
  # Data in:
  qfrc_gravcomp_in: wp.array2d[float],
  # In:
  worldid: int,
  actid: int,
) -> float:
  """Returns gravity compensation force in actuator space, or 0 if inactive.

  Callers must gate on DisableBit.GRAVITY being clear.
  """
  if flg_gravcomp[0] == 0:
    return 0.0
  if not actuator_gravcomp[actid]:
    return 0.0
  gravity = opt_gravity[worldid % opt_gravity.shape[0]]
  if wp.length(gravity) == 0.0:
    return 0.0
  gear0 = actuator_gear[worldid % actuator_gear.shape[0], actid][0]
  if gear0 == 0.0:
    return 0.0
  dofadr = jnt_dofadr[actuator_trnid[actid][0]]
  return qfrc_gravcomp_in[worldid, dofadr] / gear0
