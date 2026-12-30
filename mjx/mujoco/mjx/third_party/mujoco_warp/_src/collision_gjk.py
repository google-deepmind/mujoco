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

import math
from typing import Tuple

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src.collision_core import Geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import hillclimb_hull
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import mesh_extrema_index
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import mesh_outline_support
from mujoco.mjx.third_party.mujoco_warp._src.math import safe_div
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat43
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63

# TODO(team): improve compile time to enable backward pass
wp.set_module_options({"enable_backward": False})

FLOAT_MIN = -1e30
FLOAT_MAX = 1e30
EPA_WITNESS_TOL = 1e-3

MINVAL = 1e-15
MINVAL2 = 1e-30
MAXVAL = 1e15
MAXVAL2 = 1e30

# polytope minimal interior distance to origin
MIN_DIST2 = 1e-10
MIN_DIST3 = 1e-10
MIN_DIST4 = 1e-17

# minimal tolerance for EPA
MIN_EPATOL = 1e-7

# squared sine tolerance and safe edge-product bounds for _project_origin_plane
PLANE_TOL2 = 1e-12
PLANE_MIN2 = 1e-24
PLANE_MAX2 = 1e36

FACE_TOL = wp.static(math.cos(0.0889))
EDGE_TOL = wp.static(math.sin(0.0889))

# tolarance used by multicontact for intersecting a plane and a line segment
INTERSECT_TOL = 0.0000003

# Bit flags for face status in EPA polytope.
# Defined at module scope to avoid Warp's intermediate type issues with literals.
# See: https://github.com/NVIDIA/warp/issues/485
_FACE_DELETED_BIT = wp.constant(wp.uint32(0x80000000))
_FACE_INVALID_BIT = wp.constant(wp.uint32(0x40000000))
_FACE_INVALID_OR_DELETED_MASK = wp.constant(wp.uint32(0xC0000000))

# Precomputed circle coordinates for 16-gon cylinder face approximation
_CYLINDER_COS_16 = tuple(math.cos(i * math.pi / 8.0) for i in range(16))
_CYLINDER_SIN_16 = tuple(math.sin(i * math.pi / 8.0) for i in range(16))


@wp.struct
class GJKResult:
  separated: bool
  dist: float
  x1: wp.vec3
  x2: wp.vec3
  dim: int
  simplex: mat43
  simplex1: mat43
  simplex2: mat43
  simplex_index1: wp.vec4i
  simplex_index2: wp.vec4i
  index1: int
  index2: int


@wp.struct
class Polytope:
  status: int

  # vertices in polytope (packed geom1 followed by geom2)
  vert: wp.array[wp.vec3]
  vert_index: wp.array[int]
  nvert: int

  # center point of polytope
  center: wp.vec3

  # faces in polytope
  # 10 bits per each vertex index, while the last significant bits are for
  # invalid and deleted face
  face: wp.array[int]
  face_pr: wp.array[wp.vec3]
  face_norm2: wp.array[float]
  nface: int

  # edges that make up the horizon when adding new vertices to polytope
  horizon: wp.array[int]
  nhorizon: int


@wp.struct
class SupportPoint:
  point: wp.vec3
  cached_index: int
  vertex_index: int


@wp.func
def _discrete_geoms(g1: int, g2: int) -> bool:
  return (g1 == GeomType.MESH or g1 == GeomType.BOX or g1 == GeomType.HFIELD) and (
    g2 == GeomType.MESH or g2 == GeomType.BOX or g2 == GeomType.HFIELD
  )


@wp.func
def _support(geom: Geom, geomtype: int, dir: wp.vec3, use_extrema: bool) -> SupportPoint:
  sp = SupportPoint()
  sp.cached_index = -1
  sp.vertex_index = -1
  if geomtype == GeomType.SPHERE:
    sp.point = geom.pos + (geom.size[0] + 0.5 * geom.margin) * dir
    return sp

  local_dir = wp.transpose(geom.rot) @ dir
  if geomtype == GeomType.BOX:
    tmp = wp.sign(local_dir)
    res = wp.cw_mul(tmp, geom.size)
    sp.point = geom.rot @ res + geom.pos
    sp.vertex_index = wp.where(tmp[0] > 0.0, 1, 0)
    sp.vertex_index += wp.where(tmp[1] > 0.0, 2, 0)
    sp.vertex_index += wp.where(tmp[2] > 0.0, 4, 0)
  elif geomtype == GeomType.CAPSULE:
    res = local_dir * geom.size[0]
    # add cylinder contribution
    res[2] += wp.sign(local_dir[2]) * geom.size[1]
    sp.point = geom.rot @ res + geom.pos
  elif geomtype == GeomType.ELLIPSOID:
    res = wp.cw_mul(local_dir, geom.size)
    res = wp.normalize(res)
    # transform to ellipsoid
    res = wp.cw_mul(res, geom.size)
    sp.point = geom.rot @ res + geom.pos
  elif geomtype == GeomType.CYLINDER:
    res = wp.vec3(0.0, 0.0, 0.0)
    # set result in XY plane: support on circle
    d = wp.sqrt(local_dir[0] * local_dir[0] + local_dir[1] * local_dir[1])
    if d > MINVAL:
      scl = geom.size[0] / d
      res[0] = local_dir[0] * scl
      res[1] = local_dir[1] * scl
    # set result in Z direction
    res[2] = wp.where(local_dir[2] >= 0.0, geom.size[1], -geom.size[1])
    sp.vertex_index = wp.where(local_dir[2] >= 0.0, 0, 1)
    sp.point = geom.rot @ res + geom.pos
  elif geomtype == GeomType.MESH:
    max_dist = float(FLOAT_MIN)
    orig_vertid = int(-1)
    if geom.graphadr == -1 or geom.hullvertadr == -1:
      if geom.index > -1:
        sp.cached_index = geom.index
        max_dist = wp.dot(geom.vert[geom.index], local_dir)
        sp.point = geom.vert[geom.index]
      # exhaustive search over all vertices
      for i in range(geom.vertnum):
        vert = geom.vert[geom.vertadr + i]
        dist = wp.dot(vert, local_dir)
        if dist > max_dist:
          max_dist = dist
          sp.point = vert
          sp.cached_index = geom.vertadr + i
      sp.vertex_index = sp.cached_index - geom.vertadr
      if sp.cached_index >= 0:
        orig_vertid = sp.vertex_index
    else:
      numvert = geom.graph[geom.graphadr]
      vert_globalid = geom.graphadr + 2 + numvert
      if use_extrema:
        # warm start: pick the better of cached vertex vs grid seed; cold start: grid seed
        grid_idx = geom.extrema[geom.dataid, mesh_extrema_index(local_dir)]
        imax = wp.where(geom.index >= 0, geom.index, grid_idx)
        if grid_idx != imax:
          max_dist = wp.dot(local_dir, geom.graphvert[geom.vertadr + imax])
          seed_dist = wp.dot(local_dir, geom.graphvert[geom.vertadr + grid_idx])
          if seed_dist > max_dist:
            imax = grid_idx
      else:
        imax = wp.where(geom.index > -1, geom.index, 0)

      # hillclimb until no change
      imax = hillclimb_hull(geom, local_dir, imax)

      sp.cached_index = imax
      orig_vertid = geom.graph[vert_globalid + imax]
      sp.point = geom.graphvert[geom.vertadr + imax]

    # adjust interior vertices of merged coplanar polygons once for both mesh paths
    if orig_vertid >= 0:
      sp.vertex_index = mesh_outline_support(geom, local_dir, orig_vertid)
      if sp.vertex_index != orig_vertid:
        sp.point = geom.vert[geom.vertadr + sp.vertex_index]

    sp.point = geom.rot @ sp.point + geom.pos
  elif geomtype == GeomType.HFIELD:
    # break dir[2] == 0 ties toward top vertices (3..5), matching MuJoCo mjc_prism_support;
    # static indices keep the prism in registers
    bottom = dir[2] < 0.0
    max_dist = float(FLOAT_MIN)
    for i in range(3):
      vert = wp.where(bottom, geom.polyvert[i], geom.polyvert[3 + i])
      dist = wp.dot(vert, dir)
      if dist > max_dist:
        max_dist = dist
        sp.point = vert
        sp.vertex_index = wp.where(bottom, i, 3 + i)
  elif geomtype == GeomType.TRIANGLE:
    t1 = geom.rot[0, :]
    t2 = geom.rot[1, :]
    t3 = geom.rot[2, :]
    d1 = wp.dot(t1, dir)
    d2 = wp.dot(t2, dir)
    d3 = wp.dot(t3, dir)
    if d1 > d2 and d1 > d3:
      sp.point = t1
    elif d2 > d3:
      sp.point = t2
    else:
      sp.point = t3
  elif geomtype == GeomType.FLEX:
    p0 = geom.polyvert[0]
    p1 = geom.polyvert[1]
    p2 = geom.polyvert[2]
    p3 = geom.polyvert[3]
    d0 = wp.dot(p0, dir)
    d1 = wp.dot(p1, dir)
    d2 = wp.dot(p2, dir)
    d3 = wp.dot(p3, dir)
    if d0 > d1 and d0 > d2 and d0 > d3:
      sp.point = p0
    elif d1 > d2 and d1 > d3:
      sp.point = p1
    elif d2 > d3:
      sp.point = p2
    else:
      sp.point = p3

  if geom.margin > 0.0:
    sp.point += dir * (0.5 * geom.margin)
  return sp


@wp.func
def support(geom: Geom, geomtype: int, dir: wp.vec3) -> SupportPoint:
  return _support(geom, geomtype, dir, True)


@wp.func
def _attach_face(pt: Polytope, idx: int, v1: int, v2: int, v3: int) -> float:
  # out of memory, returning 0 will force EPA to return early without contact
  if pt.nface == pt.face.shape[0]:
    return 0.0

  # compute witness point v
  p1 = pt.vert[2 * v1] - pt.vert[2 * v1 + 1]
  p2 = pt.vert[2 * v2] - pt.vert[2 * v2 + 1]
  p3 = pt.vert[2 * v3] - pt.vert[2 * v3 + 1]
  r, ret = _project_origin_plane(p3, p2, p1)
  if ret:
    return 0.0

  # ensure projection points outward from the polytope
  if wp.dot(r, p1 - pt.center) < 0.0:
    r = -r

  face = v1 + (v2 << 10) + (v3 << 20)
  pt.face[idx] = face
  pt.face_pr[idx] = r

  pt.face_norm2[idx] = wp.dot(r, r)
  return pt.face_norm2[idx]


@wp.func
def _epa_support(
  # In:
  pt: Polytope,
  idx: int,
  geom1: Geom,
  geom2: Geom,
  geom1_type: int,
  geom2_type: int,
  dir: wp.vec3,
  use_extrema: bool,
) -> Tuple[int, int]:
  sp = _support(geom1, geom1_type, dir, use_extrema)
  pt.vert[2 * idx] = sp.point
  pt.vert_index[2 * idx] = sp.vertex_index
  index1 = sp.cached_index

  sp = _support(geom2, geom2_type, -dir, use_extrema)
  pt.vert[2 * idx + 1] = sp.point
  pt.vert_index[2 * idx + 1] = sp.vertex_index
  index2 = sp.cached_index

  return index1, index2


@wp.func
def _linear_combine(n: int, scl: wp.vec4, mat: mat43) -> wp.vec3:
  if n == 1:
    return scl[0] * mat[0]
  if n == 2:
    return scl[0] * mat[0] + scl[1] * mat[1]
  if n == 3:
    return scl[0] * mat[0] + scl[1] * mat[1] + scl[2] * mat[2]
  return scl[0] * mat[0] + scl[1] * mat[1] + scl[2] * mat[2] + scl[3] * mat[3]


@wp.func
def _subdistance(n: int, simplex: mat43) -> wp.vec4:
  if n == 4:
    return _S3D(simplex[0], simplex[1], simplex[2], simplex[3])
  if n == 3:
    lmbda3 = _S2D(simplex[0], simplex[1], simplex[2])
    return wp.vec4(lmbda3[0], lmbda3[1], lmbda3[2], 0.0)
  if n == 2:
    lmbda2 = _S1D(simplex[0], simplex[1])
    return wp.vec4(lmbda2[0], lmbda2[1], 0.0, 0.0)
  return wp.vec4(1.0, 0.0, 0.0, 0.0)


@wp.func
def _det3(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3) -> float:
  return wp.dot(v1, wp.cross(v2, v3))


@wp.func
def _same_sign(a: float, b: float) -> int:
  if a > 0.0 and b > 0.0:
    return 1
  if a < 0.0 and b < 0.0:
    return -1
  return 0


@wp.func
def _project_origin_line(v1: wp.vec3, v2: wp.vec3) -> Tuple[wp.vec3, int]:
  # res = diff x ((vmin x diff) / <diff, diff>)
  diff = v2 - v1
  dd = wp.dot(diff, diff)
  if not (dd >= MINVAL2):  # also rejects NaN
    return wp.vec3(0.0), 1
  vmin = wp.where(wp.dot(v1, v1) <= wp.dot(v2, v2), v1, v2)
  temp = wp.cross(vmin, diff) / dd
  return wp.cross(diff, temp), 0


@wp.func
def _shortest_edges(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3) -> Tuple[wp.vec3, wp.vec3, float, float]:
  # two shortest edges of triangle (v1, v2, v3) oriented like (v2 - v1) x (v3 - v1)
  d21 = v2 - v1
  d31 = v3 - v1
  d32 = v3 - v2
  l21 = wp.dot(d21, d21)
  l31 = wp.dot(d31, d31)
  l32 = wp.dot(d32, d32)
  if l32 >= l21 and l32 >= l31:
    return d21, d31, l21, l31
  if l31 >= l21:
    return d21, d32, l21, l32
  return d31, d32, l31, l32


@wp.func
def _project_origin_plane(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3) -> Tuple[wp.vec3, int]:
  # cross the two shortest edges to avoid needle-triangle cancellation
  ea, eb, la, lb = _shortest_edges(v1, v2, v3)
  if not (la > 0.0 and lb > 0.0):  # also rejects NaN
    return wp.vec3(0.0), 1

  lalb = la * lb
  tol2 = float(PLANE_TOL2)
  if lalb > PLANE_MIN2 and lalb < PLANE_MAX2:
    tol2 = PLANE_TOL2 * lalb
  else:
    # rescale to unit edges when edge product leaves safe single-precision range
    ea = ea / wp.sqrt(la)
    eb = eb / wp.sqrt(lb)

  n = wp.cross(ea, eb)
  nn = wp.dot(n, n)
  if not (nn > tol2):  # also rejects NaN
    return wp.vec3(0.0), 1

  # pick vertex closest to the origin to minimize cancellation in dot(n, v)
  d1 = wp.dot(v1, v1)
  d2 = wp.dot(v2, v2)
  d3 = wp.dot(v3, v3)
  vmin = wp.where(d1 <= d2 and d1 <= d3, v1, wp.where(d2 <= d3, v2, v3))
  return (wp.dot(n, vmin) / nn) * n, 0


@wp.func
def _tri_area2d(a: wp.vec2, b: wp.vec2, edge: wp.vec2) -> float:
  # signed 2*area(0, a, b) where edge = b - a; unlike C, float32 needs the two shortest sides
  # to avoid O(R^2) cancellation when p is far outside (e.g. _tri_affine_coord)
  la = wp.abs(a[0]) + wp.abs(a[1])
  lb = wp.abs(b[0]) + wp.abs(b[1])
  le = wp.abs(edge[0]) + wp.abs(edge[1])
  if le >= la and le >= lb:
    return a[0] * b[1] - a[1] * b[0]
  p = wp.where(la <= lb, a, b)
  return p[0] * edge[1] - p[1] * edge[0]


@wp.func
def _tri_areas(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3, p: wp.vec3) -> Tuple[float, float, float, float]:
  # Below are the minors M_i4 of the matrix M given by
  # [[ v1_x, v2_x, v3_x, v4_x ],
  #  [ v1_y, v2_y, v3_y, v4_y ],
  #  [ v1_z, v2_z, v3_z, v4_z ],
  #  [ 1,    1,    1,    1    ]]
  ea, eb, _la, _lb = _shortest_edges(v1, v2, v3)
  M_14 = ea[1] * eb[2] - ea[2] * eb[1]
  M_24 = ea[0] * eb[2] - ea[2] * eb[0]
  M_34 = ea[0] * eb[1] - ea[1] * eb[0]

  # exclude the axis with the largest projection of the simplex using the computed minors
  mu1 = wp.abs(M_14)
  mu2 = wp.abs(M_24)
  mu3 = wp.abs(M_34)

  d21 = v2 - v1
  d32 = v3 - v2
  d13 = v1 - v3
  r1 = v1 - p
  r2 = v2 - p
  r3 = v3 - p
  M_max = float(0.0)
  d1 = wp.vec2(0.0)
  d2 = wp.vec2(0.0)
  d3 = wp.vec2(0.0)
  e12 = wp.vec2(0.0)
  e23 = wp.vec2(0.0)
  e31 = wp.vec2(0.0)
  if mu1 >= mu2 and mu1 >= mu3:
    M_max = M_14
    d1 = wp.vec2(r1[1], r1[2])
    d2 = wp.vec2(r2[1], r2[2])
    d3 = wp.vec2(r3[1], r3[2])
    e12 = wp.vec2(d21[1], d21[2])
    e23 = wp.vec2(d32[1], d32[2])
    e31 = wp.vec2(d13[1], d13[2])
  elif mu2 >= mu3:
    M_max = M_24
    d1 = wp.vec2(r1[0], r1[2])
    d2 = wp.vec2(r2[0], r2[2])
    d3 = wp.vec2(r3[0], r3[2])
    e12 = wp.vec2(d21[0], d21[2])
    e23 = wp.vec2(d32[0], d32[2])
    e31 = wp.vec2(d13[0], d13[2])
  else:
    M_max = M_34
    d1 = wp.vec2(r1[0], r1[1])
    d2 = wp.vec2(r2[0], r2[1])
    d3 = wp.vec2(r3[0], r3[1])
    e12 = wp.vec2(d21[0], d21[1])
    e23 = wp.vec2(d32[0], d32[1])
    e31 = wp.vec2(d13[0], d13[1])

  # compute the cofactors C3i of the following matrix:
  # [[ v1_2D[0] - p_2D[0], v2_2D[0] - p_2D[0], v3_2D[0] - p_2D[0] ],
  #  [ v1_2D[1] - p_2D[1], v2_2D[1] - p_2D[1], v3_2D[1] - p_2D[1] ],
  #  [ 1,                  1,                  1                  ]]

  # C31 corresponds to the signed area of 2-simplex: (p_2D, v2_2D, v3_2D)
  C31 = _tri_area2d(d2, d3, e23)

  # C32 corresponds to the signed area of 2-simplex: (p_2D, v3_2D, v1_2D)
  C32 = _tri_area2d(d3, d1, e31)

  # C33 corresponds to the signed area of 2-simplex: (p_2D, v1_2D, v2_2D)
  C33 = _tri_area2d(d1, d2, e12)
  return M_max, C31, C32, C33


@wp.func
def _S3D(s1: wp.vec3, s2: wp.vec3, s3: wp.vec3, s4: wp.vec3) -> wp.vec4:
  #  [[ s1_x, s2_x, s3_x, s4_x ],
  #   [ s1_y, s2_y, s3_y, s4_y ],
  #   [ s1_z, s2_z, s3_z, s4_z ],
  #   [ 1,    1,    1,    1    ]]
  # we want to solve M*lambda = P, where P = [p_x, p_y, p_z, 1] with [p_x, p_y, p_z] is the
  # origin projected onto the simplex

  # compute cofactors to find det(M)
  C41 = -_det3(s2, s3, s4)
  C42 = _det3(s1, s3, s4)
  C43 = -_det3(s1, s2, s4)
  C44 = _det3(s1, s2, s3)

  # NOTE: m_det = 6*SignVol(simplex) with C4i corresponding to the volume of the 3-simplex
  # with vertices {s1, s2, s3, 0} - si
  m_det = C41 + C42 + C43 + C44

  comp1 = _same_sign(m_det, C41)
  comp2 = _same_sign(m_det, C42)
  comp3 = _same_sign(m_det, C43)
  comp4 = _same_sign(m_det, C44)

  # if all signs are the same then the origin is inside the simplex
  if comp1 and comp2 and comp3 and comp4:
    return wp.vec4(C41 / m_det, C42 / m_det, C43 / m_det, C44 / m_det)

  # find the smallest distance, and use the corresponding barycentric coordinates
  # use a while loop so _S2D is inlined once instead of four times
  lmbda = wp.vec4(0.0, 0.0, 0.0, 0.0)
  dmin = FLOAT_MAX
  face_i = int(0)
  while face_i < 4:
    skip = (
      (face_i == 0 and comp1 != 0)
      or (face_i == 1 and comp2 != 0)
      or (face_i == 2 and comp3 != 0)
      or (face_i == 3 and comp4 != 0)
    )
    if not skip:
      a = wp.where(face_i == 0, s2, s1)
      b = wp.where(face_i <= 1, s3, s2)
      c = wp.where(face_i == 3, s3, s4)
      sublmbda = _S2D(a, b, c)
      x = sublmbda[0] * a + sublmbda[1] * b + sublmbda[2] * c
      d = wp.dot(x, x)
      if d < dmin:
        if face_i == 0:
          lmbda = wp.vec4(0.0, sublmbda[0], sublmbda[1], sublmbda[2])
        elif face_i == 1:
          lmbda = wp.vec4(sublmbda[0], 0.0, sublmbda[1], sublmbda[2])
        elif face_i == 2:
          lmbda = wp.vec4(sublmbda[0], sublmbda[1], 0.0, sublmbda[2])
        else:
          lmbda = wp.vec4(sublmbda[0], sublmbda[1], sublmbda[2], 0.0)
        dmin = d
    face_i += 1
  return lmbda


@wp.func
def _S2D(s1: wp.vec3, s2: wp.vec3, s3: wp.vec3) -> wp.vec3:
  comp1 = int(0)
  comp2 = int(0)
  comp3 = int(0)

  # project origin onto affine hull of the simplex (plane)
  p_o, proj_err = _project_origin_plane(s1, s2, s3)
  if proj_err == 0:
    M_max, C31, C32, C33 = _tri_areas(s1, s2, s3, p_o)
    comp1 = _same_sign(M_max, C31)
    comp2 = _same_sign(M_max, C32)
    comp3 = _same_sign(M_max, C33)

    # all the same sign, p_o is inside the 2-simplex
    if comp1 and comp2 and comp3:
      m_det = C31 + C32 + C33
      return wp.vec3(C31 / m_det, C32 / m_det, C33 / m_det)

  # find the smallest distance, and use the corresponding barycentric coordinates
  dmin = FLOAT_MAX
  lmbda = wp.vec3(0.0, 0.0, 0.0)

  if not comp1:
    sublmbda = _S1D(s2, s3)
    x = sublmbda[0] * s2 + sublmbda[1] * s3
    d = wp.dot(x, x)
    lmbda[0] = 0.0
    lmbda[1] = sublmbda[0]
    lmbda[2] = sublmbda[1]
    dmin = d

  if not comp2:
    sublmbda = _S1D(s1, s3)
    x = sublmbda[0] * s1 + sublmbda[1] * s3
    d = wp.dot(x, x)
    if d < dmin:
      lmbda[0] = sublmbda[0]
      lmbda[1] = 0.0
      lmbda[2] = sublmbda[1]
      dmin = d

  if not comp3:
    sublmbda = _S1D(s1, s2)
    x = sublmbda[0] * s1 + sublmbda[1] * s2
    d = wp.dot(x, x)
    if d < dmin:
      lmbda[0] = sublmbda[0]
      lmbda[1] = sublmbda[1]
      lmbda[2] = 0.0
  return lmbda


@wp.func
def _S1D(s1: wp.vec3, s2: wp.vec3) -> wp.vec2:
  # find projection of origin onto the 1-simplex:
  p_o, ret = _project_origin_line(s1, s2)
  if ret:
    return wp.vec2(0.0, 1.0)

  # find the axis with the largest projection "shadow" of the simplex
  mu_max = s1[0] - s2[0]
  index = 0

  mu = s1[1] - s2[1]
  if wp.abs(mu) >= wp.abs(mu_max):
    mu_max = mu
    index = 1

  mu = s1[2] - s2[2]
  if wp.abs(mu) >= wp.abs(mu_max):
    mu_max = mu
    index = 2

  C1 = p_o[index] - s2[index]
  C2 = s1[index] - p_o[index]

  # determine if projection of origin lies inside 1-simplex
  comp1 = _same_sign(mu_max, C1)
  comp2 = _same_sign(mu_max, C2)
  if comp1 and comp2:
    return wp.vec2(C1 / mu_max, C2 / mu_max)
  if comp1:
    return wp.vec2(1.0, 0.0)
  return wp.vec2(0.0, 1.0)


@wp.func
def gjk_direction(x_k: wp.vec3, x_norm: float, simplex: mat43, n: int) -> wp.vec3:
  """Returns x_k's direction from the simplex's edges, which don't cancel as a short x_k does."""
  dir = x_k / x_norm
  if n == 2:
    edge = simplex[1] - simplex[0]
    edge_norm2 = wp.dot(edge, edge)
    if edge_norm2 > MINVAL2:
      proj = wp.dot(dir, edge) / edge_norm2
      dir_edge = dir - proj * edge
      dir_norm = wp.length(dir_edge)
      if dir_norm > MINVAL:
        return dir_edge / dir_norm
  elif n == 3:
    e1 = simplex[1] - simplex[0]
    e2 = simplex[2] - simplex[0]
    normal = wp.cross(e1, e2)
    normal_norm = wp.length(normal)
    if normal_norm > MINVAL:
      return wp.sign(wp.dot(dir, normal)) * normal / normal_norm
  return dir


@wp.func
def _gjk_support(
  # In:
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  x_k: wp.vec3,
  x_norm: float,
  simplex: mat43,
  n: int,
  is_discrete: bool,
  use_extrema: bool,
) -> Tuple[SupportPoint, SupportPoint, wp.vec3]:
  """Returns the support points along -x_k, its direction tuned, and x_k along that direction."""
  dir_neg = x_k / x_norm
  x_dir = x_k

  # tuning for discrete geoms when direction is noisy
  if is_discrete and x_norm < 1e-4 and (n == 2 or n == 3):
    dir_neg = gjk_direction(x_k, x_norm, simplex, n)
    x_dir = x_norm * dir_neg

  sp1 = _support(geom1, geomtype1, -dir_neg, use_extrema)
  sp2 = _support(geom2, geomtype2, dir_neg, use_extrema)
  return sp1, sp2, x_dir


@wp.func
def gjk(
  # In:
  tolerance: float,
  gjk_iterations: int,
  geom1: Geom,
  geom2: Geom,
  x1_0: wp.vec3,
  x2_0: wp.vec3,
  geomtype1: int,
  geomtype2: int,
  cutoff: float,
  is_discrete: bool,
  use_extrema: bool,
) -> GJKResult:
  """Find distance within a tolerance between two geoms."""
  if gjk_iterations <= 0:
    result = GJKResult()
    result.separated = False
    result.dist = FLOAT_MAX
    result.dim = 0
    result.index1 = geom1.index
    result.index2 = geom2.index
    return result
  simplex = mat43()
  simplex1 = mat43()
  simplex2 = mat43()
  simplex_index1 = wp.vec4i()
  simplex_index2 = wp.vec4i()
  n = int(0)
  lmbda = wp.vec4(1.0, 0.0, 0.0, 0.0)  # barycentric coordinates

  # for discrete geoms GJK is guaranteed to converge in a finite number of iterations
  # so we can ignore tolerance
  # TODO(kbayes): look into relative tolerances based off of xnorm
  epsilon = wp.where(is_discrete, 0.0, 0.5 * tolerance * tolerance)
  # Diverges from MuJoCo C (which uses MINVAL when cutoff > 0): in float32, iterating smooth/margin
  # geoms below tolerance collapses overlapping simplices into rounding noise and breaks EPAfaces.
  min_norm = wp.where(is_discrete, MINVAL, tolerance)

  # set initial guess
  x_k = x1_0 - x2_0
  xnorm = wp.sqrt(wp.dot(x_k, x_k))
  if xnorm < MINVAL:
    x_k = wp.vec3(1.0, 0.0, 0.0)
    xnorm = 1.0
  xnorm_prev = float(0.0)

  # share one _gjk_support call site between the main loop and final separation check
  final_check = bool(False)
  separated = bool(False)
  k = int(0)
  while k <= gjk_iterations:
    if not final_check and (
      k == gjk_iterations or xnorm < wp.where(n > 1, min_norm, MINVAL) or wp.abs(xnorm_prev - xnorm) < MINVAL
    ):
      final_check = True
    if final_check and not (xnorm > 0.0):
      break

    # compute the support point with direction tuning (skipped on final separation check); the
    # tests below read x_dir, x_k along the searched direction since x_k can be noisy in float32
    sp1, sp2, x_dir = _gjk_support(
      geom1, geom2, geomtype1, geomtype2, x_k, xnorm, simplex, n, is_discrete and not final_check, use_extrema
    )
    if final_check:
      separated = wp.dot(x_k, sp1.point - sp2.point) > 0.0
      break

    simplex1[n] = sp1.point
    geom1.index = sp1.cached_index
    simplex_index1[n] = sp1.vertex_index

    simplex2[n] = sp2.point
    geom2.index = sp2.cached_index
    simplex_index2[n] = sp2.vertex_index

    # compute the kth support point
    simplex[n] = simplex1[n] - simplex2[n]

    # stopping criteria using the Frank-Wolfe duality gap given by
    #  |f(x_k) - f(x_min)|^2 <= < grad f(x_k), (x_k - simplex[n]) >
    if k > 0 and wp.dot(x_dir, x_dir - simplex[n]) < epsilon:
      final_check = True
      continue

    # the lower bound on distance between the two geoms is (lower / x_norm)
    # if lower > 0, then the geoms are separated
    lower = wp.dot(x_dir, simplex[n])
    if cutoff == 0.0:
      if lower > 0.0:
        result = GJKResult()
        result.separated = True
        result.dim = 0
        result.dist = FLOAT_MAX
        result.index1 = geom1.index
        result.index2 = geom2.index
        return result
    elif cutoff < FLOAT_MAX:
      if lower > 0.0 and lower >= cutoff * xnorm:
        result = GJKResult()
        result.separated = True
        result.dim = 0
        result.dist = FLOAT_MAX
        result.index1 = geom1.index
        result.index2 = geom2.index
        return result

    # run the distance subalgorithm to compute the barycentric coordinates
    # of the closest point to the origin in the simplex
    lmbda = _subdistance(n + 1, simplex)

    # remove vertices from the simplex no longer needed
    n = int(0)
    for i in range(4):
      if lmbda[i] == 0.0:
        continue

      simplex[n] = simplex[i]
      simplex1[n] = simplex1[i]
      simplex2[n] = simplex2[i]
      simplex_index1[n] = simplex_index1[i]
      simplex_index2[n] = simplex_index2[i]
      lmbda[n] = lmbda[i]
      n += int(1)

    # SHOULD NOT OCCUR
    if n < 1:
      final_check = True
      continue

    # get the next iteration of x_k
    x_k = _linear_combine(n, lmbda, simplex)
    # the initial guess is not a simplex point, so matching its norm is not a stall
    xnorm_prev = wp.where(k == 0, 0.0, xnorm)
    xnorm = wp.sqrt(wp.dot(x_k, x_k))

    # we have a tetrahedron containing the origin so return early
    if n == 4:
      final_check = True
      continue

    k += 1

  result = GJKResult()
  result.separated = separated

  # compute the approximate witness points
  # if n is zero, then there was an immediate return meaning the initial points
  # are the witness points
  result.x1 = wp.where(n == 0, x1_0, _linear_combine(n, lmbda, simplex1))
  result.x2 = wp.where(n == 0, x2_0, _linear_combine(n, lmbda, simplex2))

  # if 3-simplex and not separated, then the origin is contained in the simplex
  result.dist = wp.where(n == 4 and not result.separated, 0.0, xnorm)

  result.dim = n
  result.simplex1 = simplex1
  result.simplex2 = simplex2
  result.simplex_index1 = simplex_index1
  result.simplex_index2 = simplex_index2
  result.simplex = simplex
  result.index1 = geom1.index
  result.index2 = geom2.index
  return result


@wp.func
def _same_side(p0: wp.vec3, p1: wp.vec3, p2: wp.vec3, p3: wp.vec3) -> bool:
  n = wp.cross(p1 - p0, p2 - p0)
  dot1 = wp.dot(n, p3 - p0)
  dot2 = wp.dot(n, -p0)
  return (dot1 > 0.0 and dot2 > 0.0) or (dot1 < 0.0 and dot2 < 0.0)


@wp.func
def _test_tetra(p0: wp.vec3, p1: wp.vec3, p2: wp.vec3, p3: wp.vec3) -> bool:
  return _same_side(p0, p1, p2, p3) and _same_side(p1, p2, p3, p0) and _same_side(p2, p3, p0, p1) and _same_side(p3, p0, p1, p2)


@wp.func
def _tri_affine_coord(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3, p: wp.vec3) -> wp.vec3:
  M_max, C31, C32, C33 = _tri_areas(v1, v2, v3, p)
  if not (wp.abs(M_max) > 0.0):  # also rejects NaN
    return wp.vec3(1.0, 0.0, 0.0)

  # normalize by C31 + C32 + C33 inside the triangle so weights sum to 1
  interior = (M_max > 0.0 and C31 >= 0.0 and C32 >= 0.0 and C33 >= 0.0) or (
    M_max < 0.0 and C31 <= 0.0 and C32 <= 0.0 and C33 <= 0.0
  )
  m_det = C31 + C32 + C33
  det = wp.where(interior and m_det != 0.0, m_det, M_max)
  return wp.vec3(C31 / det, C32 / det, C33 / det)


@wp.func
def _tri_point_intersect(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3, p: wp.vec3) -> bool:
  coordinates = _tri_affine_coord(v1, v2, v3, p)
  l1 = coordinates[0]
  l2 = coordinates[1]
  l3 = coordinates[2]

  if l1 < 0.0 or l2 < 0.0 or l3 < 0.0:
    return False

  pr = wp.vec3()
  pr[0] = v1[0] * l1 + v2[0] * l2 + v3[0] * l3
  pr[1] = v1[1] * l1 + v2[1] * l2 + v3[1] * l3
  pr[2] = v1[2] * l1 + v2[2] * l2 + v3[2] * l3
  return wp.norm_l2(pr - p) < MINVAL


@wp.func
def _replace_simplex3(pt: Polytope, v1: int, v2: int, v3: int) -> GJKResult:
  result = GJKResult()

  # reset GJK simplex
  simplex1 = mat43()
  simplex1[0] = pt.vert[2 * v1]
  simplex1[1] = pt.vert[2 * v2]
  simplex1[2] = pt.vert[2 * v3]

  simplex2 = mat43()
  simplex2[0] = pt.vert[2 * v1 + 1]
  simplex2[1] = pt.vert[2 * v2 + 1]
  simplex2[2] = pt.vert[2 * v3 + 1]

  simplex = mat43()
  simplex[0] = simplex1[0] - simplex2[0]
  simplex[1] = simplex1[1] - simplex2[1]
  simplex[2] = simplex1[2] - simplex2[2]

  simplex_index1 = wp.vec4i()
  simplex_index1[0] = pt.vert_index[2 * v1]
  simplex_index1[1] = pt.vert_index[2 * v2]
  simplex_index1[2] = pt.vert_index[2 * v3]

  simplex_index2 = wp.vec4i()
  simplex_index2[0] = pt.vert_index[2 * v1 + 1]
  simplex_index2[1] = pt.vert_index[2 * v2 + 1]
  simplex_index2[2] = pt.vert_index[2 * v3 + 1]

  result.simplex = simplex
  result.simplex1 = simplex1
  result.simplex2 = simplex2
  result.simplex_index1 = simplex_index1
  result.simplex_index2 = simplex_index2

  return result


@wp.func
def _rotmat(axis: wp.vec3) -> wp.mat33:
  n = wp.norm_l2(axis)
  u1 = axis[0] / n
  u2 = axis[1] / n
  u3 = axis[2] / n

  sin = 0.86602540378  # sin(120 deg)
  cos = -0.5  # cos(120 deg)
  R = wp.mat33()
  R[0, 0] = cos + u1 * u1 * (1.0 - cos)
  R[0, 1] = u1 * u2 * (1.0 - cos) - u3 * sin
  R[0, 2] = u1 * u3 * (1.0 - cos) + u2 * sin
  R[1, 0] = u2 * u1 * (1.0 - cos) + u3 * sin
  R[1, 1] = cos + u2 * u2 * (1.0 - cos)
  R[1, 2] = u2 * u3 * (1.0 - cos) - u1 * sin
  R[2, 0] = u1 * u3 * (1.0 - cos) - u2 * sin
  R[2, 1] = u2 * u3 * (1.0 - cos) + u1 * sin
  R[2, 2] = cos + u3 * u3 * (1.0 - cos)
  return R


@wp.func
def _ray_triangle(v1: wp.vec3, v2: wp.vec3, v3: wp.vec3, v4: wp.vec3, v5: wp.vec3) -> int:
  vol1 = _det3(v3 - v1, v4 - v1, v2 - v1)
  vol2 = _det3(v4 - v1, v5 - v1, v2 - v1)
  vol3 = _det3(v5 - v1, v3 - v1, v2 - v1)

  if vol1 >= 0.0 and vol2 >= 0.0 and vol3 >= 0.0:
    return 1
  if vol1 <= 0.0 and vol2 <= 0.0 and vol3 <= 0.0:
    return -1
  return 0


@wp.func
def _get_edge(edge: int) -> wp.vec2i:
  return wp.vec2i(edge & 0x3FF, (edge >> 10) & 0x3FF)


@wp.func
def _add_edge(pt: Polytope, e1: int, e2: int) -> int:
  n = pt.nhorizon

  if n < 0:
    return -1

  edge = (wp.min(e1, e2) << 10) | wp.max(e1, e2)

  for i in range(n):
    if edge == pt.horizon[i]:
      pt.horizon[i] = pt.horizon[n - 1]
      return n - 1

  # out of memory, force EPA to return early without contact
  if n == pt.horizon.shape[0]:
    return -1

  pt.horizon[n] = edge
  return n + 1


@wp.func
def _epa_witness(pt: Polytope, face_idx: int) -> Tuple[wp.vec3, wp.vec3, float, int]:
  face = _get_face_verts(pt.face[face_idx])
  # compute affine coordinates for witness points on plane defined by face
  v1 = pt.vert[2 * face[0]] - pt.vert[2 * face[0] + 1]
  v2 = pt.vert[2 * face[1]] - pt.vert[2 * face[1] + 1]
  v3 = pt.vert[2 * face[2]] - pt.vert[2 * face[2] + 1]

  n = pt.face_pr[face_idx]
  coordinates = _tri_affine_coord(v1, v2, v3, n)
  out_idx = face_idx

  # coplanar faces tie for closest, so the selected face may not contain the witness; extrapolating
  # outside it is inaccurate and unbounded for sliver faces, so use the face the ray along n exits
  if wp.min(coordinates) < -EPA_WITNESS_TOL:
    for i in range(pt.nface):
      if i == face_idx:
        continue
      fi = pt.face[i]
      if _is_face_deleted(fi):
        continue
      face_i = _get_face_verts(fi)
      u1 = pt.vert[2 * face_i[0]] - pt.vert[2 * face_i[0] + 1]
      u2 = pt.vert[2 * face_i[1]] - pt.vert[2 * face_i[1] + 1]
      u3 = pt.vert[2 * face_i[2]] - pt.vert[2 * face_i[2] + 1]
      u2_x_u3 = wp.cross(u2, u3)
      c = wp.vec3(wp.dot(u2_x_u3, n), wp.dot(wp.cross(u3, u1), n), wp.dot(wp.cross(u1, u2), n))
      s = c[0] + c[1] + c[2]
      # skip faces parallel to n or hit behind the origin
      if not _same_sign(wp.dot(u1, u2_x_u3), s):
        continue
      coord_i = c / s
      if wp.min(coord_i) >= -EPA_WITNESS_TOL:
        face = face_i
        coordinates = coord_i
        out_idx = i
        break

  l1 = coordinates[0]
  l2 = coordinates[1]
  l3 = coordinates[2]

  # face on geom 2
  v1 = pt.vert[2 * face[0] + 1]
  v2 = pt.vert[2 * face[1] + 1]
  v3 = pt.vert[2 * face[2] + 1]
  x2 = wp.vec3()
  x2[0] = v1[0] * l1 + v2[0] * l2 + v3[0] * l3
  x2[1] = v1[1] * l1 + v2[1] * l2 + v3[1] * l3
  x2[2] = v1[2] * l1 + v2[2] * l2 + v3[2] * l3

  # face on geom 1
  v1 = pt.vert[2 * face[0]]
  v2 = pt.vert[2 * face[1]]
  v3 = pt.vert[2 * face[2]]
  x1 = wp.vec3()
  x1[0] = v1[0] * l1 + v2[0] * l2 + v3[0] * l3
  x1[1] = v1[1] * l1 + v2[1] * l2 + v3[1] * l3
  x1[2] = v1[2] * l1 + v2[2] * l2 + v3[2] * l3

  return x1, x2, -wp.sqrt(pt.face_norm2[face_idx]), out_idx


@wp.func
def _polytope2(
  # In:
  pt: Polytope,
  simplex: mat43,
  simplex1: mat43,
  simplex2: mat43,
  simplex_index1: wp.vec4i,
  simplex_index2: wp.vec4i,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  use_extrema: bool,
) -> Tuple[Polytope, GJKResult]:
  """Create polytope for EPA given a 1-simplex from GJK."""
  diff = simplex[1] - simplex[0]

  # set the polytope center
  pt.center = 0.5 * (simplex[0] + simplex[1])

  # find component with smallest magnitude (so cross product is largest)
  value = FLOAT_MAX
  index = 0
  for i in range(3):
    if wp.abs(diff[i]) < value:
      value = wp.abs(diff[i])
      index = i

  # cross product with best coordinate axis
  e = wp.vec3(0.0, 0.0, 0.0)
  e[index] = 1.0
  d1 = wp.cross(e, diff)

  # rotate around the line segment to get three more points spaced 120 degrees apart
  R = _rotmat(diff)

  # save vertices and get indices for each one
  pt.vert[0] = simplex1[0]
  pt.vert[1] = simplex2[0]
  pt.vert[2] = simplex1[1]
  pt.vert[3] = simplex2[1]

  pt.vert_index[0] = simplex_index1[0]
  pt.vert_index[1] = simplex_index2[0]
  pt.vert_index[2] = simplex_index1[1]
  pt.vert_index[3] = simplex_index2[1]

  # use while loops so _epa_support, _attach_face, and _replace_simplex3 are inlined once
  d_cur = d1
  k = int(0)
  while k < 3:
    _epa_support(pt, 2 + k, geom1, geom2, geomtype1, geomtype2, d_cur / wp.norm_l2(d_cur), use_extrema)
    d_cur = R @ d_cur
    k += 1

  # build hexahedron: (0,2,3), (0,4,2), (0,3,4), (1,3,2), (1,2,4), (1,4,3)
  f = int(0)
  while f < 6:
    top = f < 3
    i0 = wp.where(top, 0, 1)
    r = wp.where(top, f, f - 3)
    a = wp.where(r == 0, 2, wp.where(r == 1, 4, 3))
    b = wp.where(r == 0, 3, wp.where(r == 1, 2, 4))
    i1 = wp.where(top, a, b)
    i2 = wp.where(top, b, a)
    if _attach_face(pt, f, i0, i1, i2) < MIN_DIST2:
      pt.status = -1
      return pt, _replace_simplex3(pt, i0, i1, i2)
    f += 1

  # check hexahedron is convex
  v2 = pt.vert[4] - pt.vert[5]
  v3 = pt.vert[6] - pt.vert[7]
  v4 = pt.vert[8] - pt.vert[9]
  if not _ray_triangle(simplex[0], simplex[1], v2, v3, v4):
    pt.status = 1
    return pt, GJKResult()

  # set polytope counts
  pt.nvert = 5
  pt.nface = 6
  pt.status = 0
  return pt, GJKResult()


@wp.func
def _polytope3(
  # In:
  pt: Polytope,
  dist: float,
  simplex: mat43,
  simplex1: mat43,
  simplex2: mat43,
  simplex_index1: wp.vec4i,
  simplex_index2: wp.vec4i,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  use_extrema: bool,
) -> Polytope:
  """Create polytope for EPA given a 2-simplex from GJK."""
  # set the polytope center
  pt.center = (simplex[0] + simplex[1] + simplex[2]) * wp.static(1.0 / 3.0)

  # get normals in both directions
  n = wp.cross(simplex[1] - simplex[0], simplex[2] - simplex[0])
  norm = wp.norm_l2(n)
  if norm < MINVAL:
    pt.status = 2
    return pt
  n = n / norm

  pt.vert[0] = simplex1[0]
  pt.vert[1] = simplex2[0]
  pt.vert[2] = simplex1[1]
  pt.vert[3] = simplex2[1]
  pt.vert[4] = simplex1[2]
  pt.vert[5] = simplex2[2]

  pt.vert_index[0] = simplex_index1[0]
  pt.vert_index[1] = simplex_index2[0]
  pt.vert_index[2] = simplex_index1[1]
  pt.vert_index[3] = simplex_index2[1]
  pt.vert_index[4] = simplex_index1[2]
  pt.vert_index[5] = simplex_index2[2]

  # use while loops so _epa_support and _attach_face are inlined once
  k = int(0)
  while k < 2:
    d_cur = wp.where(k == 0, -n, n)
    _epa_support(pt, 3 + k, geom1, geom2, geomtype1, geomtype2, d_cur, use_extrema)
    k += 1

  v1 = simplex[0]
  v2 = simplex[1]
  v3 = simplex[2]
  v4 = pt.vert[6] - pt.vert[7]
  v5 = pt.vert[8] - pt.vert[9]

  # check that v4 is not contained in the 2-simplex
  if _tri_point_intersect(v1, v2, v3, v4):
    pt.status = 3
    return pt

  # check that v5 is not contained in the 2-simplex
  if _tri_point_intersect(v1, v2, v3, v5):
    pt.status = 4
    return pt

  # if origin does not lie on simplex then we need to check that the hexahedron contains the
  # origin
  if dist > 1e-5 and not _test_tetra(v1, v2, v3, v4) and not _test_tetra(v1, v2, v3, v5):
    pt.status = 5
    return pt

  # create hexahedron for EPA: (4,0,1), (4,2,0), (4,1,2), (3,1,0), (3,0,2), (3,2,1)
  f = int(0)
  while f < 6:
    top = f < 3
    r = wp.where(top, f, f - 3)
    v0 = wp.where(top, 4, 3)
    a = wp.where(r == 0, 0, wp.where(r == 1, 2, 1))
    b = wp.where(r == 0, 1, wp.where(r == 1, 0, 2))
    va = wp.where(top, a, b)
    vb = wp.where(top, b, a)
    if _attach_face(pt, f, v0, va, vb) < MIN_DIST3:
      pt.status = 6 + f
      return pt
    f += 1

  # set polytope counts
  pt.nvert = 5
  pt.nface = 6
  pt.status = 0
  return pt


@wp.func
def _polytope4(
  # In:
  pt: Polytope,
  simplex: mat43,
  simplex1: mat43,
  simplex2: mat43,
  simplex_index1: wp.vec4i,
  simplex_index2: wp.vec4i,
) -> Tuple[Polytope, GJKResult]:
  """Create polytope for EPA given a 3-simplex from GJK."""
  # set the polytope center
  pt.center = 0.25 * (simplex[0] + simplex[1] + simplex[2] + simplex[3])

  pt.vert[0] = simplex1[0]
  pt.vert[1] = simplex2[0]
  pt.vert[2] = simplex1[1]
  pt.vert[3] = simplex2[1]
  pt.vert[4] = simplex1[2]
  pt.vert[5] = simplex2[2]
  pt.vert[6] = simplex1[3]
  pt.vert[7] = simplex2[3]

  pt.vert_index[0] = simplex_index1[0]
  pt.vert_index[1] = simplex_index2[0]
  pt.vert_index[2] = simplex_index1[1]
  pt.vert_index[3] = simplex_index2[1]
  pt.vert_index[4] = simplex_index1[2]
  pt.vert_index[5] = simplex_index2[2]
  pt.vert_index[6] = simplex_index1[3]
  pt.vert_index[7] = simplex_index2[3]

  best_dist = FLOAT_MAX
  best_v0 = int(0)
  best_v1 = int(1)
  best_v2 = int(2)

  # if the origin is on a face, replace the 3-simplex with a 2-simplex
  # use a while loop so _attach_face and _replace_simplex3 are inlined once
  # face triples: (0,1,2), (0,3,1), (0,2,3), (3,2,1)
  f = int(0)
  while f < 4:
    v0 = wp.where(f < 3, 0, 3)
    v1 = wp.where(f == 0, 1, wp.where(f == 1, 3, 2))
    v2 = wp.where(f == 0, 2, wp.where(f == 1, 1, wp.where(f == 2, 3, 1)))
    df = _attach_face(pt, f, v0, v1, v2)
    if df < MIN_DIST4:
      pt.status = -1
      return pt, _replace_simplex3(pt, v0, v1, v2)
    if df < best_dist:
      best_dist = df
      best_v0 = v0
      best_v1 = v1
      best_v2 = v2
    f += 1

  if not _test_tetra(simplex[0], simplex[1], simplex[2], simplex[3]):
    if best_dist > MINVAL:
      pt.status = 12
      return pt, GJKResult()

    # fallback to closest face
    pt.status = -1
    return pt, _replace_simplex3(pt, best_v0, best_v1, best_v2)

  # set polytope counts
  pt.nvert = 4
  pt.nface = 4
  pt.status = 0
  return pt, GJKResult()


@wp.func
def _get_face_verts(face: int) -> wp.vec3i:
  """Return the three vertices of the face given by indices into the polytope vertex array."""
  return wp.vec3i(face & 0x3FF, (face >> 10) & 0x3FF, (face >> 20) & 0x3FF)


@wp.func
def _delete_face(face: int) -> int:
  """Return the face with the deleted bit enabled."""
  return int(wp.uint32(face) | _FACE_DELETED_BIT)


@wp.func
def _is_face_deleted(face: int) -> bool:
  """Return true if face is deleted."""
  return bool(wp.uint32(face) & _FACE_DELETED_BIT)


@wp.func
def _invalidate_face(face: int) -> int:
  """Return the face with the invalid bit enabled."""
  return int(wp.uint32(face) | _FACE_INVALID_BIT)


@wp.func
def _is_invalid_face(face: int) -> bool:
  """Return true if face is invalid or deleted."""
  return bool(wp.uint32(face) & _FACE_INVALID_OR_DELETED_MASK)


@wp.func
def _epa(
  # In:
  tolerance: float,
  epa_iterations: int,
  pt: Polytope,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  is_discrete: bool,
  warn_overflow: bool,
  use_extrema: bool,
  worldid: int,
  # Data out:
  overflow_out: wp.array[int],
) -> Tuple[float, wp.vec3, wp.vec3, int]:
  """Recover penetration data from two geoms in contact given an initial polytope."""
  upper = FLOAT_MAX
  upper2 = FLOAT_MAX
  idx = int(-1)
  pidx = int(-1)
  epsilon = wp.where(is_discrete, MIN_EPATOL, tolerance)
  nvalid = pt.nface  # number of potential faces for expanding the polytope

  # the face vertices are encoded in 10-bits that index the vertex array,
  # so iterations must be cap to limit the number of generated vertices
  # (one new vertex per iteration)
  epa_iterations = wp.min(epa_iterations, 1000)
  for _ in range(epa_iterations):
    pidx = idx
    idx = int(-1)
    lower2 = float(FLOAT_MAX)

    # find the face closest to the origin (lower bound for penetration depth)
    for i in range(pt.nface):
      if not _is_invalid_face(pt.face[i]) and pt.face_norm2[i] < lower2:
        idx = i
        lower2 = pt.face_norm2[i]

    # face not valid, return previous face
    if lower2 > upper2 or idx < 0:
      idx = pidx
      break

    # check if lower bound is 0
    if lower2 <= 0.0:
      break

    # compute support point w from the closest face's normal
    lower = wp.sqrt(lower2)
    wi = pt.nvert
    face_pr = pt.face_pr[idx]
    i1, i2 = _epa_support(pt, wi, geom1, geom2, geomtype1, geomtype2, face_pr / lower, use_extrema)
    w = pt.vert[2 * wi] - pt.vert[2 * wi + 1]
    geom1.index = i1
    geom2.index = i2
    pt.nvert += 1

    # upper bound for kth iteration (dot product before normalizing for better precision)
    upper_k = wp.dot(face_pr, w) / lower
    if upper_k < upper:
      upper = upper_k
      upper2 = upper * upper

    if upper - lower < epsilon:
      break

    # check if vertex wi is a repeated support point
    if is_discrete:
      found_repeated = bool(False)
      for i in range(pt.nvert - 1):
        if pt.vert_index[2 * i] == pt.vert_index[2 * wi] and pt.vert_index[2 * i + 1] == pt.vert_index[2 * wi + 1]:
          found_repeated = True
          break
      if found_repeated:
        break

    nvalid -= 1
    pt.face[idx] = _delete_face(pt.face[idx])
    face = _get_face_verts(pt.face[idx])
    pt.nhorizon = _add_edge(pt, face[0], face[1])
    pt.nhorizon = _add_edge(pt, face[1], face[2])
    pt.nhorizon = _add_edge(pt, face[2], face[0])
    if pt.nhorizon == -1:
      if warn_overflow:
        wp.printf(
          "Warning: EPA horizon = %d isn't large enough.\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.EPA_HORIZON (or = 0 for all)\n",
          pt.horizon.shape[0],
        )
      wp.atomic_or(overflow_out, worldid, OverflowType.EPA_HORIZON)
      idx = -1
      break

    # compute horizon for w
    for i in range(pt.nface):
      fi = pt.face[i]
      if _is_face_deleted(fi):
        continue

      # scale visibility tolerance with face distance so float32 dot noise does not split coplanar faces
      fnorm2 = pt.face_norm2[i]
      diff = wp.dot(pt.face_pr[i], w) - fnorm2
      if diff > 1e-10 and diff > MIN_EPATOL * wp.sqrt(fnorm2):
        nvalid = wp.where(_is_invalid_face(fi), nvalid, nvalid - 1)
        pt.face[i] = _delete_face(fi)
        face = _get_face_verts(fi)
        pt.nhorizon = _add_edge(pt, face[0], face[1])
        pt.nhorizon = _add_edge(pt, face[1], face[2])
        pt.nhorizon = _add_edge(pt, face[2], face[0])
        if pt.nhorizon == -1:
          if warn_overflow:
            wp.printf(
              "Warning: EPA horizon = %d isn't large enough.\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.EPA_HORIZON (or = 0 for all)\n",
              pt.horizon.shape[0],
            )
          wp.atomic_or(overflow_out, worldid, OverflowType.EPA_HORIZON)
          idx = -1
          break

    # insert w as new vertex and attach faces along the horizon
    for i in range(pt.nhorizon):
      edge = _get_edge(pt.horizon[i])
      dist2 = _attach_face(pt, pt.nface, wi, edge[0], edge[1])
      if dist2 == 0.0:
        idx = -1
        break

      pt.nface += 1

      if dist2 >= lower2 and dist2 <= upper2:
        nvalid += 1
      else:
        pt.face[pt.nface - 1] = _invalidate_face(pt.face[pt.nface - 1])

    # no face candidates left
    if nvalid == 0 or idx == -1:
      break

    # clear horizon
    pt.nhorizon = 0

  # return from valid face
  if idx > -1:
    x1, x2, dist, idx = _epa_witness(pt, idx)
    return dist, x1, x2, idx
  return 0.0, wp.vec3(), wp.vec3(), -1


@wp.func
def _area4(a: wp.vec3, b: wp.vec3, c: wp.vec3, d: wp.vec3) -> float:
  """Computes area of a quadrilateral embedded in 3D space."""
  return 0.5 * wp.norm_l2(wp.cross(a - c, b - d))


@wp.func
def _polygon_quad(polygon: wp.array[wp.vec3], npolygon: int) -> wp.vec4i:
  """Returns the indices of a quadrilateral of maximum area in a convex polygon (npolygon > 4)."""
  b = int(1)
  c = int(2)
  d = int(3)
  res = wp.vec4i(0, b, c, d)
  m = _area4(polygon[0], polygon[b], polygon[c], polygon[d])
  for a in range(npolygon):
    # keep a, b, c, d distinct and in cyclic order
    if b == a:
      b = (b + 1) % npolygon
      if c == b:
        c = (c + 1) % npolygon
        if d == c:
          d = (d + 1) % npolygon
    while True:
      d_next = (d + 1) % npolygon
      if d_next == a:
        break
      m_next = _area4(polygon[a], polygon[b], polygon[c], polygon[d_next])
      if m_next <= m:
        break
      m = m_next
      d = d_next
      res = wp.vec4i(a, b, c, d)
      while True:
        c_next = (c + 1) % npolygon
        if c_next == d:
          break
        m_next = _area4(polygon[a], polygon[b], polygon[c_next], polygon[d])
        if m_next <= m:
          break
        m = m_next
        c = c_next
        res = wp.vec4i(a, b, c, d)
      while True:
        b_next = (b + 1) % npolygon
        if b_next == c:
          break
        m_next = _area4(polygon[a], polygon[b_next], polygon[c], polygon[d])
        if m_next <= m:
          break
        m = m_next
        b = b_next
        res = wp.vec4i(a, b, c, d)
  return res


@wp.func
def _dedup_feature_indices(v1i: int, v2i: int, v3i: int) -> Tuple[int, wp.vec3i]:
  """Deduplicate three simplex vertex indices into feature dimension and reordered indices."""
  feature_index = wp.vec3i(v1i, v2i, v3i)
  if v1i != v2i:
    dim = wp.where(v3i == v1i or v3i == v2i, 2, 3)
    return dim, feature_index
  feature_index[1] = v3i
  dim = wp.where(v1i != v3i, 2, 1)
  return dim, feature_index


# return number (1, 2 or 3) of dimensions of a simplex; reorder vertices if necessary
@wp.func
def _feature_dim(face: wp.vec3i, vert_index: wp.array[int], offset: int) -> Tuple[int, wp.vec3i]:
  return _dedup_feature_indices(
    vert_index[2 * face[0] + offset],
    vert_index[2 * face[1] + offset],
    vert_index[2 * face[2] + offset],
  )


@wp.func
def gjk_simplex_features(result: GJKResult, offset: int) -> Tuple[int, wp.vec3i]:
  """Extract deduplicated feature dimension and vertex indices from a GJK simplex."""
  if result.dim < 1:
    return 0, wp.vec3i(0, 0, 0)

  i2 = wp.where(result.dim > 1, 1, 0)
  i3 = wp.where(result.dim > 2, 2, 0)

  if offset == 0:
    return _dedup_feature_indices(result.simplex_index1[0], result.simplex_index1[i2], result.simplex_index1[i3])
  return _dedup_feature_indices(result.simplex_index2[0], result.simplex_index2[i2], result.simplex_index2[i3])


# find two normals that are facing each other within a tolerance, return 1 if found
@wp.func
def _aligned_faces(
  # In:
  vert1: wp.array[wp.vec3],
  len1: int,
  vert2: wp.array[wp.vec3],
  len2: int,
  dir: wp.vec3,
  face_tol: float,
) -> Tuple[int, wp.vec2i]:
  res = wp.vec2i()
  dir_tol = EDGE_TOL * wp.norm_l2(dir)
  best = float(-face_tol)
  found = int(0)
  for i in range(len1):
    if wp.dot(vert1[i], dir) >= -dir_tol:
      continue
    for j in range(len2):
      if wp.dot(vert2[j], dir) <= dir_tol:
        continue
      d = wp.dot(vert1[i], vert2[j])
      if d < best:
        best = d
        res[0] = i
        res[1] = j
        found = 1
  return found, res


# find a face normal aligned with dir (within FACE_TOL) and an edge perpendicular to it
@wp.func
def _aligned_face_edge(
  # In:
  edge: wp.array[wp.vec3],
  nedge: int,
  face: wp.array[wp.vec3],
  nface: int,
  dir: wp.vec3,
) -> Tuple[int, wp.vec2i]:
  res = wp.vec2i()
  best = wp.max(FACE_TOL * wp.norm_l2(dir), MINVAL)
  found = int(0)
  for i in range(nface):
    # ignore faces not aligned with the collision direction
    face_i = face[i]
    d = wp.dot(face_i, dir)
    if d <= best:
      continue

    for j in range(nedge):
      if wp.abs(wp.dot(edge[j], face_i)) < EDGE_TOL:
        best = d
        res[0] = j
        res[1] = i
        found = 1
        break
  return found, res


# find up to n <= 2 common integers of two arrays, return n
@wp.func
def _intersect1(a1: wp.array[int], a2: wp.array[int], start1: int, start2: int, len1: int, len2: int) -> Tuple[int, wp.vec2i]:
  count = int(0)
  res = wp.vec2i()
  for i in range(start1, start1 + len1):
    for j in range(start2, start2 + len2):
      if a1[i] == a2[j]:
        res[count] = a1[i]
        count += 1
        if count == 2:
          return 2, res
  return count, res


@wp.func
def _intersect2(a1: wp.vec2i, a2: wp.array[int], start2: int, len1: int, len2: int) -> Tuple[int, wp.vec2i]:
  count = int(0)
  res = wp.vec2i()
  for i in range(len1):
    for j in range(start2, start2 + len2):
      if a1[i] == a2[j]:
        res[count] = a1[i]
        count += 1
        if count == 2:
          return 2, res
  return count, res


# compute possible polygon normals of a mesh given up to 3 vertices
@wp.func
def _mesh_normals(
  # In:
  feature_dim: int,
  feature_index: wp.vec3i,
  mat: wp.mat33,
  vertadr: int,
  polyadr: int,
  polynormal: wp.array[wp.vec3],
  polymapadr: wp.array[int],
  polymapnum: wp.array[int],
  polymap: wp.array[int],
  # Out:
  normals_out: wp.array[wp.vec3],
  indices_out: wp.array[int],
) -> int:
  v1 = feature_index[0]
  v2 = feature_index[1]
  v3 = feature_index[2]
  if feature_dim == 3:
    v1_adr = polymapadr[vertadr + v1]
    v1_num = polymapnum[vertadr + v1]

    v2_adr = polymapadr[vertadr + v2]
    v2_num = polymapnum[vertadr + v2]

    v3_adr = polymapadr[vertadr + v3]
    v3_num = polymapnum[vertadr + v3]

    faceset = wp.vec2i()
    n, edgeset = _intersect1(polymap, polymap, v1_adr, v2_adr, v1_num, v2_num)
    if n == 0:
      return 0
    n, faceset = _intersect2(edgeset, polymap, v3_adr, n, v3_num)
    if n == 0:
      return 0

    # three vertices on mesh define a unique face
    normals_out[0] = mat @ polynormal[polyadr + faceset[0]]
    indices_out[0] = faceset[0]
    return 1

  if feature_dim == 2:
    v1_adr = polymapadr[vertadr + v1]
    v1_num = polymapnum[vertadr + v1]

    v2_adr = polymapadr[vertadr + v2]
    v2_num = polymapnum[vertadr + v2]

    # up to two faces as two vertices define an edge
    n, edgeset = _intersect1(polymap, polymap, v1_adr, v2_adr, v1_num, v2_num)
    if n == 0:
      return 0
    for i in range(n):
      normals_out[i] = mat @ polynormal[polyadr + edgeset[i]]
      indices_out[i] = edgeset[i]
    return n

  if feature_dim == 1:
    v1_adr = polymapadr[vertadr + v1]
    v1_num = polymapnum[vertadr + v1]
    for i in range(v1_num):
      index = polymap[v1_adr + i]
      normals_out[i] = mat @ polynormal[polyadr + index]
      indices_out[i] = index
    return v1_num
  return 0


# compute normal directional vectors along possible edges given by up to two vertices
@wp.func
def _mesh_edge_normals(
  # In:
  dim: int,
  mat: wp.mat33,
  pos: wp.vec3,
  vertadr: int,
  polyadr: int,
  vert: wp.array[wp.vec3],
  polyvertadr: wp.array[int],
  polyvertnum: wp.array[int],
  polyvert: wp.array[int],
  polymapadr: wp.array[int],
  polymapnum: wp.array[int],
  polymap: wp.array[int],
  v1i: int,
  v2i: int,
  # Out:
  normals_out: wp.array[wp.vec3],
  endverts_out: wp.array[wp.vec3],
) -> Tuple[int, wp.vec3]:
  v1 = mat @ vert[vertadr + v1i] + pos

  # only one edge
  if dim == 2:
    v2 = mat @ vert[vertadr + v2i] + pos
    endverts_out[0] = v2
    normals_out[0] = wp.normalize(v2 - v1)
    return 1, v1

  if dim == 1:
    v1_adr = polymapadr[vertadr + v1i]
    v1_num = polymapnum[vertadr + v1i]

    # loop through all faces with vertex v1
    for i in range(v1_num):
      idx = polymap[v1_adr + i]
      adr = polyvertadr[polyadr + idx]
      nvert = polyvertnum[polyadr + idx]
      # find previous vertex in polygon to form edge
      for j in range(nvert):
        if polyvert[adr + j] == v1i:
          k = wp.where(j == 0, nvert - 1, j - 1)
          endverts_out[i] = mat @ vert[vertadr + polyvert[adr + k]] + pos
          normals_out[i] = wp.normalize(endverts_out[i] - v1)
    return v1_num, v1
  return 0, v1


# try recovering box normal from collision normal
@wp.func
def _box_normals2(
  # In:
  mat: wp.mat33,
  n: wp.vec3,
  # Out:
  normal_out: wp.array[wp.vec3],
  index_out: wp.array[int],
) -> int:
  # get local coordinates of the normal
  local_n = wp.normalize(wp.transpose(mat) @ n)

  # determine if there is a side close to the normal
  if wp.abs(local_n[0]) > FACE_TOL:
    sgn = wp.where(local_n[0] > 0.0, 1.0, -1.0)
    normal_out[0] = sgn * mat[:, 0]
    index_out[0] = wp.where(local_n[0] > 0.0, 0, 1)
    return 1
  if wp.abs(local_n[1]) > FACE_TOL:
    sgn = wp.where(local_n[1] > 0.0, 1.0, -1.0)
    normal_out[0] = sgn * mat[:, 1]
    index_out[0] = wp.where(local_n[1] > 0.0, 2, 3)
    return 1
  if wp.abs(local_n[2]) > FACE_TOL:
    sgn = wp.where(local_n[2] > 0.0, 1.0, -1.0)
    normal_out[0] = sgn * mat[:, 2]
    index_out[0] = wp.where(local_n[2] > 0.0, 4, 5)
    return 1

  return 0


# compute possible face normals of a box given up to 3 vertices
@wp.func
def _box_normals(
  # In:
  feature_dim: int,
  feature_index: wp.vec3i,
  mat: wp.mat33,
  dir: wp.vec3,
  # Out:
  normal_out: wp.array[wp.vec3],
  index_out: wp.array[int],
) -> int:
  v1 = feature_index[0]
  v2 = feature_index[1]
  v3 = feature_index[2]

  if feature_dim == 3:
    c = 0
    x = float((v1 & 1) and (v2 & 1) and (v3 & 1)) - float(not (v1 & 1) and not (v2 & 1) and not (v3 & 1))
    y = float((v1 & 2) and (v2 & 2) and (v3 & 2)) - float(not (v1 & 2) and not (v2 & 2) and not (v3 & 2))
    z = float((v1 & 4) and (v2 & 4) and (v3 & 4)) - float(not (v1 & 4) and not (v2 & 4) and not (v3 & 4))
    normal_out[0] = mat @ wp.vec3(x, y, z)
    sgn = x + y + z
    if x != 0.0:
      index_out[c] = 0
      c += 1
    if y != 0.0:
      index_out[c] = 2
      c += 1
    if z != 0.0:
      index_out[c] = 4
      c += 1
    if sgn == -1.0:
      index_out[0] = index_out[0] + 1
    if c == 1:
      return 1
    return _box_normals2(mat, dir, normal_out, index_out)
  if feature_dim == 2:
    c = 0
    x = float((v1 & 1) and (v2 & 1)) - float(not (v1 & 1) and not (v2 & 1))
    y = float((v1 & 2) and (v2 & 2)) - float(not (v1 & 2) and not (v2 & 2))
    z = float((v1 & 4) and (v2 & 4)) - float(not (v1 & 4) and not (v2 & 4))
    if x != 0.0:
      normal_out[c] = mat @ wp.vec3(x, 0.0, 0.0)
      index_out[c] = wp.where(x > 0.0, 0, 1)
      c += 1
    if y != 0.0:
      normal_out[c] = mat @ wp.vec3(0.0, y, 0.0)
      index_out[c] = wp.where(y > 0.0, 2, 3)
      c += 1
    if z != 0.0:
      normal_out[c] = mat @ wp.vec3(0.0, 0.0, z)
      index_out[c] = wp.where(z > 0.0, 4, 5)
      c += 1
    # c is 1 if edge is diagonal of a box face
    # c is 2 if edge is an external edge of box
    if c == 1 or c == 2:
      return c
    return _box_normals2(mat, dir, normal_out, index_out)

  if feature_dim == 1:
    x = wp.where(v1 & 1, 1.0, -1.0)
    y = wp.where(v1 & 2, 1.0, -1.0)
    z = wp.where(v1 & 4, 1.0, -1.0)
    normal_out[0] = mat @ wp.vec3(x, 0.0, 0.0)
    normal_out[1] = mat @ wp.vec3(0.0, y, 0.0)
    normal_out[2] = mat @ wp.vec3(0.0, 0.0, z)
    index_out[0] = wp.where(x > 0.0, 0, 1)
    index_out[1] = wp.where(y > 0.0, 2, 3)
    index_out[2] = wp.where(z > 0.0, 4, 5)
    return 3
  return 0


# compute possible edge normals for box for edge collisions
@wp.func
def _box_edge_normals(
  # In:
  dim: int,
  mat: wp.mat33,
  pos: wp.vec3,
  size: wp.vec3,
  v1i: int,
  v2i: int,
  # Out:
  normal_out: wp.array[wp.vec3],
  endvert_out: wp.array[wp.vec3],
) -> Tuple[int, wp.vec3]:
  x = wp.where(v1i & 1, size[0], -size[0])
  y = wp.where(v1i & 2, size[1], -size[1])
  z = wp.where(v1i & 4, size[2], -size[2])
  v1 = mat @ wp.vec3(x, y, z) + pos

  if dim == 2:
    x2 = wp.where(v2i & 1, size[0], -size[0])
    y2 = wp.where(v2i & 2, size[1], -size[1])
    z2 = wp.where(v2i & 4, size[2], -size[2])
    v2 = mat @ wp.vec3(x2, y2, z2) + pos
    endvert_out[0] = v2
    normal_out[0] = wp.normalize(v2 - v1)
    return 1, v1

  # return 3 adjacent vertices
  if dim == 1:
    endvert_out[0] = mat @ wp.vec3(-x, y, z) + pos
    normal_out[0] = wp.normalize(endvert_out[0] - v1)

    endvert_out[1] = mat @ wp.vec3(x, -y, z) + pos
    normal_out[1] = wp.normalize(endvert_out[1] - v1)

    endvert_out[2] = mat @ wp.vec3(x, y, -z) + pos
    normal_out[2] = wp.normalize(endvert_out[2] - v1)
    return 3, v1
  return 0, v1


# recover face of a box from its index
@wp.func
def _box_face(mat: wp.mat33, pos: wp.vec3, size: wp.vec3, idx: int, face_out: wp.array[wp.vec3]) -> int:
  # compute global box face corners from scaled basis columns
  c0 = mat[:, 0] * size[0]
  c1 = mat[:, 1] * size[1]
  c2 = mat[:, 2] * size[2]
  base = pos
  u = c1
  v = c2
  if idx == 0:  # right
    base = pos + c0
  elif idx == 1:  # left
    base = pos - c0
    v = -c2
  elif idx == 2:  # top
    base = pos + c1
    u = -c2
    v = -c0
  elif idx == 3:  # bottom
    base = pos - c1
    u = c2
    v = -c0
  elif idx == 4:  # front
    base = pos + c2
    v = -c0
  elif idx == 5:  # back
    base = pos - c2
    v = c0
  else:
    return 0
  face_out[0] = base + u + v
  face_out[1] = base + u - v
  face_out[2] = base - u - v
  face_out[3] = base - u + v
  return 4


# recover mesh polygon from its index, return number of edges
@wp.func
def _mesh_face(
  # In:
  mat: wp.mat33,
  pos: wp.vec3,
  vertadr: int,
  polyadr: int,
  vert: wp.array[wp.vec3],
  polyvertadr: wp.array[int],
  polyvertnum: wp.array[int],
  polyvert: wp.array[int],
  idx: int,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  adr = polyvertadr[polyadr + idx]
  j = int(0)
  nvert = polyvertnum[polyadr + idx]
  for i in range(nvert - 1, -1, -1):
    v = vert[vertadr + polyvert[adr + i]]
    face_out[j] = mat @ v + pos
    j += 1
  return nvert


# try recovering the cylinder normal from vertex index
@wp.func
def _cylinder_normals(
  # In:
  feature_dim: int,
  feature_index: wp.vec3i,
  mat: wp.mat33,
  # Out:
  normal_out: wp.array[wp.vec3],
  index_out: wp.array[int],
) -> int:
  if feature_dim == 1:
    sgn = wp.where(feature_index[0] != 0, -1.0, 1.0)
    normal_out[0] = mat[:, 2] * sgn
    index_out[0] = feature_index[0]
    return 1
  return 0


# recover edge normal of a cylinder
@wp.func
def _cylinder_edge_normals(
  # In:
  dim: int,
  mat: wp.mat33,
  # Out:
  normal_out: wp.array[wp.vec3],
) -> int:
  if dim == 1 or dim == 2:
    normal_out[0] = mat[:, 2]
    return 1
  return 0


# recover contact edge of a cylinder from a colliding geom face normal
@wp.func
def _cylinder_edge(
  # In:
  mat: wp.mat33,
  pos: wp.vec3,
  size: wp.vec3,
  other_normal: wp.vec3,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  radius = size[0]
  halflen = size[1]
  axis = mat[:, 2]
  proj = other_normal - wp.dot(other_normal, axis) * axis
  n = wp.norm_l2(proj)
  if n < MINVAL:
    return 0
  center = pos - safe_div(radius, n) * proj
  face_out[0] = center - halflen * axis
  face_out[1] = center + halflen * axis
  return 2


# recover plane normal
@wp.func
def _plane_normals(
  # In:
  mat: wp.mat33,
  # Out:
  normal_out: wp.array[wp.vec3],
  index_out: wp.array[int],
) -> int:
  normal_out[0] = mat[:, 2]
  index_out[0] = 0
  return 1


# recover plane point (0 edges as infinite plane needs no edge clipping)
@wp.func
def _plane_face(
  # In:
  pos: wp.vec3,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  face_out[0] = pos
  return 0


# recover face of a cylinder (approximated as a 16-gon) from its index
@wp.func
def _cylinder_face(
  # In:
  mat: wp.mat33,
  pos: wp.vec3,
  size: wp.vec3,
  idx: int,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  sgn = wp.where(idx != 0, -1.0, 1.0)
  center = mat[:, 2] * (sgn * size[1]) + pos
  col0 = mat[:, 0] * size[0]
  col1 = mat[:, 1] * (size[0] * sgn)
  face_out[0] = col0 * wp.static(_CYLINDER_COS_16[0]) - col1 * wp.static(_CYLINDER_SIN_16[0]) + center
  face_out[1] = col0 * wp.static(_CYLINDER_COS_16[1]) - col1 * wp.static(_CYLINDER_SIN_16[1]) + center
  face_out[2] = col0 * wp.static(_CYLINDER_COS_16[2]) - col1 * wp.static(_CYLINDER_SIN_16[2]) + center
  face_out[3] = col0 * wp.static(_CYLINDER_COS_16[3]) - col1 * wp.static(_CYLINDER_SIN_16[3]) + center
  face_out[4] = col0 * wp.static(_CYLINDER_COS_16[4]) - col1 * wp.static(_CYLINDER_SIN_16[4]) + center
  face_out[5] = col0 * wp.static(_CYLINDER_COS_16[5]) - col1 * wp.static(_CYLINDER_SIN_16[5]) + center
  face_out[6] = col0 * wp.static(_CYLINDER_COS_16[6]) - col1 * wp.static(_CYLINDER_SIN_16[6]) + center
  face_out[7] = col0 * wp.static(_CYLINDER_COS_16[7]) - col1 * wp.static(_CYLINDER_SIN_16[7]) + center
  face_out[8] = col0 * wp.static(_CYLINDER_COS_16[8]) - col1 * wp.static(_CYLINDER_SIN_16[8]) + center
  face_out[9] = col0 * wp.static(_CYLINDER_COS_16[9]) - col1 * wp.static(_CYLINDER_SIN_16[9]) + center
  face_out[10] = col0 * wp.static(_CYLINDER_COS_16[10]) - col1 * wp.static(_CYLINDER_SIN_16[10]) + center
  face_out[11] = col0 * wp.static(_CYLINDER_COS_16[11]) - col1 * wp.static(_CYLINDER_SIN_16[11]) + center
  face_out[12] = col0 * wp.static(_CYLINDER_COS_16[12]) - col1 * wp.static(_CYLINDER_SIN_16[12]) + center
  face_out[13] = col0 * wp.static(_CYLINDER_COS_16[13]) - col1 * wp.static(_CYLINDER_SIN_16[13]) + center
  face_out[14] = col0 * wp.static(_CYLINDER_COS_16[14]) - col1 * wp.static(_CYLINDER_SIN_16[14]) + center
  face_out[15] = col0 * wp.static(_CYLINDER_COS_16[15]) - col1 * wp.static(_CYLINDER_SIN_16[15]) + center
  return 16


# recover axis normal of a capsule
@wp.func
def _capsule_edge_normals(
  # In:
  mat: wp.mat33,
  # Out:
  normal_out: wp.array[wp.vec3],
) -> int:
  normal_out[0] = mat[:, 2]
  return 1


# recover contact edge of a capsule from a colliding geom face normal
@wp.func
def _capsule_edge(
  # In:
  mat: wp.mat33,
  pos: wp.vec3,
  size: wp.vec3,
  normal: wp.vec3,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  radius = size[0]
  halflen = size[1]
  axis = mat[:, 2]

  # offset capsule axis along -normal by radius so endpoints lie on the capsule surface
  # facing the colliding plane and exert zero axial torque along axis
  center = pos - radius * normal
  face_out[0] = center - halflen * axis
  face_out[1] = center + halflen * axis
  return 2


# compute possible face normal of an hfield prism given up to 3 vertices;
# only top/bottom faces are handled (vertical side walls fall back to 1 contact)
@wp.func
def _hfield_normals(
  # In:
  feature_dim: int,
  feature_index: wp.vec3i,
  mat: wp.mat33,
  prism: mat63,
  # Out:
  normal_out: wp.array[wp.vec3],
  index_out: wp.array[int],
) -> int:
  if feature_dim == 0:
    return 0
  top = bool(True)
  bottom = bool(True)
  for i in range(feature_dim):
    vi = feature_index[i]
    if vi < 3 or vi > 5:
      top = False
    if vi < 0 or vi > 2:
      bottom = False
  if top:
    local = wp.normalize(wp.cross(prism[4] - prism[3], prism[5] - prism[3]))
    normal_out[0] = mat @ local
    index_out[0] = 0
    return 1
  if bottom:
    normal_out[0] = -mat[:, 2]
    index_out[0] = 1
    return 1
  return 0


# compute possible edge normals of an hfield prism top or bottom triangle
@wp.func
def _hfield_edge_normals(
  # In:
  dim: int,
  mat: wp.mat33,
  pos: wp.vec3,
  prism: mat63,
  v1i: int,
  v2i: int,
  # Out:
  normal_out: wp.array[wp.vec3],
  endvert_out: wp.array[wp.vec3],
) -> Tuple[int, wp.vec3]:
  if v1i < 0 or v1i > 5:
    return 0, wp.vec3()

  base = wp.where(v1i >= 3, 3, 0)
  v1 = mat @ prism[v1i] + pos
  if dim == 2:
    if v2i < base or v2i > base + 2 or v2i == v1i:
      return 0, v1
    v2 = mat @ prism[v2i] + pos
    endvert_out[0] = v2
    normal_out[0] = wp.normalize(v2 - v1)
    return 1, v1
  if dim == 1:
    cnt = int(0)
    for k in range(base, base + 3):
      if k == v1i:
        continue
      vk = mat @ prism[k] + pos
      endvert_out[cnt] = vk
      normal_out[cnt] = wp.normalize(vk - v1)
      cnt += 1
    return cnt, v1
  return 0, v1


# recover top (idx == 0) or bottom (idx == 1) triangle vertices of an hfield prism in global frame
@wp.func
def _hfield_face(
  # In:
  mat: wp.mat33,
  pos: wp.vec3,
  prism: mat63,
  idx: int,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  if idx == 0:
    face_out[0] = mat @ prism[3] + pos
    face_out[1] = mat @ prism[5] + pos
    face_out[2] = mat @ prism[4] + pos
    return 3
  if idx == 1:
    face_out[0] = mat @ prism[0] + pos
    face_out[1] = mat @ prism[1] + pos
    face_out[2] = mat @ prism[2] + pos
    return 3
  return 0


@wp.func
def _plane_normal(v1: wp.vec3, v2: wp.vec3, n: wp.vec3) -> Tuple[float, wp.vec3]:
  v3 = v1 + n
  res = wp.cross(v2 - v1, v3 - v1)
  return wp.dot(res, v1), res


@wp.func
def _halfspace(a: wp.vec3, n: wp.vec3, p: wp.vec3) -> bool:
  return wp.dot(p - a, n) > -1e-10


@wp.func
def _plane_intersect(pn: wp.vec3, pd: float, a: wp.vec3, b: wp.vec3) -> float:
  """Returns the parameter t where the line a + t(b - a) intersects the given plane."""
  dot = wp.dot(pn, b - a)

  # parallel; no intersection
  if wp.abs(dot) < 1e-10:
    return FLOAT_MAX

  return (pd - wp.dot(pn, a)) / dot


@wp.func
def _witness_on_face(v: wp.vec3, p: wp.vec3, n: wp.vec3, dir: wp.vec3) -> Tuple[wp.vec3, wp.vec3, float]:
  d = v - p
  w1 = v - wp.dot(d, n) * n
  dist = wp.dot(w1 - v, dir)
  w2 = w1 - dist * dir
  return w1, w2, dist


@wp.func
def _clip_segment_to_edge(
  # In:
  v0: wp.vec3,
  v1: wp.vec3,
  n: wp.vec3,
  p0: wp.vec3,
  p1: wp.vec3,
) -> Tuple[bool, wp.vec3, wp.vec3]:
  """Clip segment (p0, p1) against the halfspace of polygon edge (v0, v1)."""
  _, pn = _plane_normal(v0, v1, n)
  inside1 = _halfspace(v0, pn, p0)
  inside2 = _halfspace(v0, pn, p1)
  if not inside1 and not inside2:
    return False, p0, p1
  if not (inside1 and inside2):
    dist_p = wp.dot(p0 - v0, pn)
    dist_q = wp.dot(p1 - v0, pn)
    denom = dist_p - dist_q
    if denom != 0.0:
      t = wp.clamp(dist_p / denom, 0.0, 1.0)
      pt = p0 + t * (p1 - p0)
      if inside1:
        p1 = pt
      else:
        p0 = pt
  return True, p0, p1


@wp.func
def _prune_edge_contacts(
  # In:
  p0: wp.vec3,
  p1: wp.vec3,
  span: wp.vec3,
  f0: wp.vec3,
  n: wp.vec3,
  dir: wp.vec3,
  margin: float,
) -> Tuple[int, wp.vec3, wp.vec3, float, wp.vec3, wp.vec3, float]:
  """Prune clipped endpoints beyond margin and collapse coincident endpoints."""
  nx = int(0)
  w1_0 = wp.vec3()
  w2_0 = wp.vec3()
  d0 = float(0.0)
  w1_1 = wp.vec3()
  w2_1 = wp.vec3()
  d1 = float(0.0)
  if wp.dot(p0 - f0, n) <= margin:
    w1_0, w2_0, d0 = _witness_on_face(p0, f0, n, dir)
    nx = 1
  if wp.dot(p1 - f0, n) <= margin:
    emit = True
    if nx == 1:
      # bound ULP scale by max of edge length and world coordinate magnitudes
      scale2 = wp.max(wp.dot(span, span), wp.max(wp.dot(p0, p0), wp.dot(p1, p1)))
      sep = p1 - p0
      if wp.dot(sep, sep) <= 1e-12 * scale2:
        emit = False
    if emit:
      cw1, cw2, cd = _witness_on_face(p1, f0, n, dir)
      if nx == 0:
        w1_0 = cw1
        w2_0 = cw2
        d0 = cd
      else:
        w1_1 = cw1
        w2_1 = cw2
        d1 = cd
      nx += 1
  return nx, w1_0, w2_0, d0, w1_1, w2_1, d1


# clip a 2-vertex edge against a convex polygon
@wp.func
def _edge_clip(
  # In:
  face1: wp.array[wp.vec3],
  nface1: int,
  face2: wp.array[wp.vec3],
  n: wp.vec3,
  dir: wp.vec3,
  margin: float,
) -> Tuple[int, mat43, mat43, wp.vec4]:
  witness1 = mat43()
  witness2 = mat43()
  dists = wp.vec4()

  # nface1 == 0 denotes an unbounded plane face (only face1[0] is populated)
  if nface1 != 0 and nface1 < 3:
    return 0, witness1, witness2, dists

  p0 = face2[0]
  p1 = face2[1]
  span = p1 - p0
  f0 = face1[0]
  v1 = f0

  # loop over each edge of the face
  for e in range(nface1):
    v0 = v1
    v1 = face1[e + 1] if e + 1 < nface1 else f0
    ok, p0, p1 = _clip_segment_to_edge(v0, v1, n, p0, p1)
    if not ok:
      return 0, witness1, witness2, dists

  nx, w1_0, w2_0, d0, w1_1, w2_1, d1 = _prune_edge_contacts(p0, p1, span, f0, n, dir, margin)
  if nx >= 1:
    witness1[0] = w1_0
    witness2[0] = w2_0
    dists[0] = d0
  if nx >= 2:
    witness1[1] = w1_1
    witness2[1] = w2_1
    dists[1] = d1
  return nx, witness1, witness2, dists


@wp.func
def hfield_capsule_multicontact(
  # In:
  prism: mat63,
  tri_n: wp.vec3,
  hf_face: int,
  x1: wp.vec3,
  x2: wp.vec3,
  dist: float,
  cap_pos: wp.vec3,
  cap_axis: wp.vec3,
  cap_radius: float,
  cap_halflen: float,
  margin1: float,
  margin2: float,
) -> Tuple[int, wp.vec3, wp.vec3, float, wp.vec3, wp.vec3, float]:
  """Register-only multicontact for an hfield prism top/bottom triangle against a capsule."""
  if hf_face < 0:
    return 1, x1, x2, dist, wp.vec3(), wp.vec3(), 0.0

  n = wp.where(hf_face == 0, tri_n, wp.vec3(0.0, 0.0, -1.0))
  dir_neg = x1 - x2
  best = wp.max(FACE_TOL * wp.norm_l2(dir_neg), MINVAL)
  if wp.dot(n, dir_neg) <= best or wp.abs(wp.dot(cap_axis, n)) >= EDGE_TOL:
    return 1, x1, x2, dist, wp.vec3(), wp.vec3(), 0.0

  if hf_face == 0:
    v0 = prism[3]
    v1 = prism[5]
    v2 = prism[4]
  else:
    v0 = prism[0]
    v1 = prism[1]
    v2 = prism[2]

  center = cap_pos - cap_radius * n
  p0 = center - cap_halflen * cap_axis
  p1 = center + cap_halflen * cap_axis
  span = p1 - p0

  e = int(0)
  while e < 3:
    va = wp.where(e == 0, v0, wp.where(e == 1, v1, v2))
    vb = wp.where(e == 0, v1, wp.where(e == 1, v2, v0))
    ok, p0, p1 = _clip_segment_to_edge(va, vb, n, p0, p1)
    if not ok:
      return 1, x1, x2, dist, wp.vec3(), wp.vec3(), 0.0
    e += 1

  margin = margin1 + margin2
  nx, w1_0, w2_0, d0, w1_1, w2_1, d1 = _prune_edge_contacts(p0, p1, span, v0, n, -n, margin)
  if nx < 1:
    return 1, x1, x2, dist, wp.vec3(), wp.vec3(), 0.0

  if margin1 != 0.0 or margin2 != 0.0:
    if margin1 != 0.0:
      w1_0 = w1_0 + margin1 * n
    if margin2 != 0.0:
      w2_0 = w2_0 - margin2 * n
    d0 -= margin
    if nx > 1:
      if margin1 != 0.0:
        w1_1 = w1_1 + margin1 * n
      if margin2 != 0.0:
        w2_1 = w2_1 - margin2 * n
      d1 -= margin

  return nx, w1_0, w2_0, d0, w1_1, w2_1, d1


# clip a polygon against another polygon
@wp.func
def _polygon_clip(
  # In:
  plane_normal: wp.array[wp.vec3],
  plane_dist: wp.array[float],
  face1: wp.array[wp.vec3],
  nface1: int,
  face2: wp.array[wp.vec3],
  nface2: int,
  n: wp.vec3,
  dir: wp.vec3,
  margin: float,
  # Out:
  polygon_out: wp.array[wp.vec3],
  clipped_out: wp.array[wp.vec3],
) -> Tuple[int, mat43, mat43, wp.vec4]:
  witness1 = mat43()
  witness2 = mat43()
  dists = wp.vec4()

  # clipping face needs to be an infinite plane (0 edges) or at least a triangle
  if nface1 != 0 and nface1 < 3:
    return 0, witness1, witness2, dists

  # compute plane normal and distance to plane for each vertex
  pn = plane_normal
  pd = plane_dist
  if nface1 > 0:
    for i in range(nface1 - 1):
      pdi, pni = _plane_normal(face1[i], face1[i + 1], n)
      pd[i] = pdi
      pn[i] = pni
    pdi, pni = _plane_normal(face1[nface1 - 1], face1[0], n)
    pd[nface1 - 1] = pdi
    pn[nface1 - 1] = pni

  # reserve 2 * max_sides as max sides for a clipped polygon
  npolygon = nface2
  nclipped = int(0)

  for i in range(nface2):
    polygon_out[i] = face2[i]

  # clip the polygon by one edge e at a time
  for e in range(nface1):
    for i in range(npolygon):
      # get edge PQ of the polygon
      P = polygon_out[i]
      Q = polygon_out[(i + 1) % npolygon]

      # determine if P and Q are in the halfspace of the clipping edge
      inside1 = _halfspace(face1[e], pn[e], P)
      inside2 = _halfspace(face1[e], pn[e], Q)

      # PQ entirely outside the clipping edge, skip
      if not inside1 and not inside2:
        continue

      # edge PQ is inside the clipping edge, add Q
      if inside1 and inside2:
        clipped_out[nclipped] = Q
        nclipped += 1
        continue

      # add new vertex to clipped polygon where PQ intersects the clipping edge
      t = _plane_intersect(pn[e], pd[e], P, Q)
      if t > -INTERSECT_TOL and t < 1.0 + INTERSECT_TOL:
        t = wp.clamp(t, 0.0, 1.0)
        if (inside1 and t > 0.0) or (inside2 and t < 1.0):
          clipped_out[nclipped] = P + t * (Q - P)
          nclipped += 1

      # add Q as PQ is now back inside the clipping edge
      if inside2:
        clipped_out[nclipped] = Q
        nclipped += 1

    # swap clipped and polygon
    tmp = polygon_out
    polygon_out = clipped_out
    clipped_out = tmp
    npolygon = nclipped
    nclipped = 0

  # prune out vertices with distance from the face exceeding margin
  m = int(npolygon)
  npolygon = int(0)
  for i in range(m):
    if wp.dot(polygon_out[i] - face1[0], n) <= margin:
      if npolygon != i:
        polygon_out[npolygon] = polygon_out[i]
      npolygon += 1

  if npolygon < 1:
    return 0, witness1, witness2, dists

  if npolygon > 4:
    quad = _polygon_quad(polygon_out, npolygon)
    for i in range(4):
      w1, w2, d = _witness_on_face(polygon_out[quad[i]], face1[0], n, dir)
      witness1[i] = w1
      witness2[i] = w2
      dists[i] = d
    return 4, witness1, witness2, dists

  # no pruning needed
  for i in range(npolygon):
    w1, w2, d = _witness_on_face(polygon_out[i], face1[0], n, dir)
    witness1[i] = w1
    witness2[i] = w2
    dists[i] = d
  return npolygon, witness1, witness2, dists


@wp.func
def _set_edge(
  # In:
  v: wp.vec3,
  endvert_in: wp.array[wp.vec3],
  end: int,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  face_out[0] = v
  face_out[1] = endvert_in[end]
  return 2


@wp.func
def _geom_face_normals(
  # In:
  geom: Geom,
  geomtype: int,
  nface: int,
  feature_index: wp.vec3i,
  dir: wp.vec3,
  # Out:
  normals_out: wp.array[wp.vec3],
  idx_out: wp.array[int],
) -> int:
  """Recover candidate face normals and face indices for a box, mesh, cylinder, or plane."""
  if geomtype == GeomType.BOX:
    return _box_normals(nface, feature_index, geom.rot, dir, normals_out, idx_out)
  if geomtype == GeomType.MESH:
    return _mesh_normals(
      nface,
      feature_index,
      geom.rot,
      geom.vertadr,
      geom.mesh_polyadr,
      geom.mesh_polynormal,
      geom.mesh_polymapadr,
      geom.mesh_polymapnum,
      geom.mesh_polymap,
      normals_out,
      idx_out,
    )
  if geomtype == GeomType.CYLINDER:
    return _cylinder_normals(nface, feature_index, geom.rot, normals_out, idx_out)
  if geomtype == GeomType.PLANE:
    return _plane_normals(geom.rot, normals_out, idx_out)
  if geomtype == GeomType.HFIELD:
    return _hfield_normals(nface, feature_index, geom.rot, geom.polyvert, normals_out, idx_out)
  return int(0)


@wp.func
def _geom_face(
  # In:
  geom: Geom,
  geomtype: int,
  ind: int,
  # Out:
  face_out: wp.array[wp.vec3],
) -> int:
  """Recover face polygon vertices for a box, mesh, cylinder, or plane."""
  if geomtype == GeomType.BOX:
    return _box_face(geom.rot, geom.pos, geom.size, ind, face_out)
  if geomtype == GeomType.MESH:
    return _mesh_face(
      geom.rot,
      geom.pos,
      geom.vertadr,
      geom.mesh_polyadr,
      geom.vert,
      geom.mesh_polyvertadr,
      geom.mesh_polyvertnum,
      geom.mesh_polyvert,
      ind,
      face_out,
    )
  if geomtype == GeomType.CYLINDER:
    return _cylinder_face(geom.rot, geom.pos, geom.size, ind, face_out)
  if geomtype == GeomType.PLANE:
    return _plane_face(geom.pos, face_out)
  if geomtype == GeomType.HFIELD:
    return _hfield_face(geom.rot, geom.pos, geom.polyvert, ind, face_out)
  return int(0)


@wp.func
def _geom_edge_normals(
  # In:
  geom: Geom,
  geomtype: int,
  nface: int,
  feature_index: wp.vec3i,
  # Out:
  edge_out: wp.array[wp.vec3],
  endvert_out: wp.array[wp.vec3],
) -> Tuple[int, wp.vec3]:
  """Recover candidate edge directions and endpoints for a box, mesh, cylinder, or capsule."""
  if geomtype == GeomType.BOX:
    return _box_edge_normals(nface, geom.rot, geom.pos, geom.size, feature_index[0], feature_index[1], edge_out, endvert_out)
  if geomtype == GeomType.MESH:
    return _mesh_edge_normals(
      nface,
      geom.rot,
      geom.pos,
      geom.vertadr,
      geom.mesh_polyadr,
      geom.vert,
      geom.mesh_polyvertadr,
      geom.mesh_polyvertnum,
      geom.mesh_polyvert,
      geom.mesh_polymapadr,
      geom.mesh_polymapnum,
      geom.mesh_polymap,
      feature_index[0],
      feature_index[1],
      edge_out,
      endvert_out,
    )
  if geomtype == GeomType.CYLINDER:
    return _cylinder_edge_normals(nface, geom.rot, edge_out), wp.vec3()
  if geomtype == GeomType.CAPSULE:
    return _capsule_edge_normals(geom.rot, edge_out), wp.vec3()
  if geomtype == GeomType.HFIELD:
    return _hfield_edge_normals(
      nface, geom.rot, geom.pos, geom.polyvert, feature_index[0], feature_index[1], edge_out, endvert_out
    )
  return int(0), wp.vec3()


@wp.func
def multicontact_from_features(
  # In:
  polygon: wp.array[wp.vec3],
  clipped: wp.array[wp.vec3],
  plane_normal: wp.array[wp.vec3],
  plane_dist: wp.array[float],
  idx1: wp.array[int],
  idx2: wp.array[int],
  n1: wp.array[wp.vec3],
  n2: wp.array[wp.vec3],
  edge: wp.array[wp.vec3],
  endvert: wp.array[wp.vec3],
  face1: wp.array[wp.vec3],
  face2: wp.array[wp.vec3],
  nface1_in: int,
  feature_index1: wp.vec3i,
  nface2_in: int,
  feature_index2: wp.vec3i,
  x1: wp.vec3,
  x2: wp.vec3,
  dist: float,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  speculative: bool,
) -> Tuple[int, mat43, mat43, wp.vec4]:
  """Recover clipped contacts from precomputed GJK/EPA feature indices.

  Returns clipped witnesses and their margin-inflated distances, or the original
  GJK/EPA witness and distance as one fallback contact.
  """
  witness1 = mat43()
  witness2 = mat43()
  dists = wp.vec4()
  witness1[0] = x1
  witness2[0] = x2
  dists[0] = dist

  if (geomtype1 != GeomType.PLANE and nface1_in < 1) or (geomtype2 != GeomType.PLANE and nface2_in < 1):
    return 1, witness1, witness2, dists
  if geomtype1 == GeomType.MESH and (geom1.mesh_polynum <= 0 or geom1.mesh_polyadr < 0):
    return 1, witness1, witness2, dists
  if geomtype2 == GeomType.MESH and (geom2.mesh_polynum <= 0 or geom2.mesh_polyadr < 0):
    return 1, witness1, witness2, dists

  nface1 = wp.where(geomtype1 == GeomType.PLANE, 3, nface1_in)
  nface2 = wp.where(geomtype2 == GeomType.PLANE, 3, nface2_in)

  if geomtype1 == GeomType.PLANE:
    dir_neg = geom1.rot[:, 2]
    dir = -dir_neg
  elif geomtype2 == GeomType.PLANE:
    dir = geom2.rot[:, 2]
    dir_neg = -dir
  else:
    dir = x2 - x1
    dir_neg = -dir

  # get all possible face normals for each geom
  nnorms1 = _geom_face_normals(geom1, geomtype1, nface1, feature_index1, dir_neg, n1, idx1)
  nnorms2 = _geom_face_normals(geom2, geomtype2, nface2, feature_index2, dir, n2, idx2)

  # determine if any two face normals match (planes skip face tolerance)
  is_edge_contact_geom1 = int(0)
  is_edge_contact_geom2 = int(0)
  v1 = wp.vec3()
  v2 = wp.vec3()
  face_tol = wp.where(geomtype1 == GeomType.PLANE or geomtype2 == GeomType.PLANE, 0.0, FACE_TOL)
  nres, res = _aligned_faces(n1, nnorms1, n2, nnorms2, dir, face_tol)
  if not nres:
    # check for an edge-face collision: test the edges of geom 2 first if its feature is
    # smaller (or geom 2 has no face normals), then the edges of the other geom if they don't
    # align with a face
    geom2_first = (nface2 < nface1 or nnorms2 == 0) and nface2 < 3 and nnorms1 > 0

    # discrete box-box pairs test one box's edges only (matching mjc_BoxBox); speculative
    # box-box calls mjc_multicontact directly in MuJoCo C and tests both orders
    ntest = wp.where(not speculative and geomtype1 == GeomType.BOX and geomtype2 == GeomType.BOX, 1, 2)

    for k in range(ntest):
      test_geom1 = (k == 0) != geom2_first
      if test_geom1:
        # the edges of geom 1 against the faces of geom 2
        if nface1 < 3 and nnorms2 > 0:
          nedge, v1 = _geom_edge_normals(geom1, geomtype1, nface1, feature_index1, edge, endvert)
          nres, res = _aligned_face_edge(edge, nedge, n2, nnorms2, dir)
          if nres:
            is_edge_contact_geom1 = 1
            break
      elif nface2 < 3 and nnorms1 > 0:
        # the edges of geom 2 against the faces of geom 1
        nedge, v2 = _geom_edge_normals(geom2, geomtype2, nface2, feature_index2, edge, endvert)
        nres, res = _aligned_face_edge(edge, nedge, n1, nnorms1, dir_neg)
        if nres:
          is_edge_contact_geom2 = 1
          break

    # no multi-contact
    if not nres:
      return 1, witness1, witness2, dists

  i = res[0]
  j = res[1]

  # recover geom1 matching edge or face
  if is_edge_contact_geom1:
    if geomtype1 == GeomType.CYLINDER:
      nface1 = _cylinder_edge(geom1.rot, geom1.pos, geom1.size, n2[j], face1)
      if nface1 == 0:
        return 1, witness1, witness2, dists
    elif geomtype1 == GeomType.CAPSULE:
      nface1 = _capsule_edge(geom1.rot, geom1.pos, geom1.size, n2[j], face1)
    else:
      nface1 = _set_edge(v1, endvert, i, face1)
  else:
    ind = wp.where(is_edge_contact_geom2, idx1[j], idx1[i])
    nface1 = _geom_face(geom1, geomtype1, ind, face1)

  # recover geom2 matching edge or face
  if is_edge_contact_geom2:
    if geomtype2 == GeomType.CYLINDER:
      nface2 = _cylinder_edge(geom2.rot, geom2.pos, geom2.size, n1[j], face2)
      if nface2 == 0:
        return 1, witness1, witness2, dists
    elif geomtype2 == GeomType.CAPSULE:
      nface2 = _capsule_edge(geom2.rot, geom2.pos, geom2.size, n1[j], face2)
    else:
      nface2 = _set_edge(v2, endvert, i, face2)
  else:
    nface2 = _geom_face(geom2, geomtype2, idx2[j], face2)

  # remaining uninflated margins
  margin1 = 0.5 * geom1.margin
  margin2 = 0.5 * geom2.margin
  margin = margin1 + margin2

  flip = is_edge_contact_geom1 or geomtype2 == GeomType.PLANE
  if flip:
    # face1 is an edge or face2 is a plane; clip face1 against face2
    wit_dir = -n2[j]
    normal = wit_dir
    clip_face1 = face2
    clip_nface1 = nface2
    clip_face2 = face1
    clip_nface2 = nface1
    clip_n = n2[j]
  elif is_edge_contact_geom2 or geomtype1 == GeomType.PLANE:
    # face2 is an edge or face1 is a plane; clip face2 against face1
    ind = wp.where(is_edge_contact_geom2, j, i)
    wit_dir = -n1[ind]
    normal = n1[ind]
    clip_face1 = face1
    clip_nface1 = nface1
    clip_face2 = face2
    clip_nface2 = nface2
    clip_n = n1[ind]
  else:
    # face-face collision
    wit_dir = n2[j]
    normal = -n2[j]
    clip_face1 = face1
    clip_nface1 = nface1
    clip_face2 = face2
    clip_nface2 = nface2
    clip_n = n1[i]

  if clip_nface2 == 2:
    nclipped, clipped1, clipped2, d = _edge_clip(
      clip_face1,
      clip_nface1,
      clip_face2,
      clip_n,
      wit_dir,
      margin,
    )
  else:
    nclipped, clipped1, clipped2, d = _polygon_clip(
      plane_normal,
      plane_dist,
      clip_face1,
      clip_nface1,
      clip_face2,
      clip_nface2,
      clip_n,
      wit_dir,
      margin,
      polygon,
      clipped,
    )
  if flip:
    # the faces were flipped in calling _polygon_clip so we need to flip them back
    clipped_w1 = clipped2
    clipped_w2 = clipped1
  else:
    clipped_w1 = clipped1
    clipped_w2 = clipped2

  if nclipped < 1:
    return 1, witness1, witness2, dists

  if margin1 != 0.0 or margin2 != 0.0:
    for k in range(nclipped):
      if margin1 != 0.0:
        clipped_w1[k] = clipped_w1[k] + margin1 * normal
      if margin2 != 0.0:
        clipped_w2[k] = clipped_w2[k] - margin2 * normal
      d[k] -= margin

  return nclipped, clipped_w1, clipped_w2, d


@wp.func
def multicontact(
  # In:
  polygon: wp.array[wp.vec3],
  clipped: wp.array[wp.vec3],
  plane_normal: wp.array[wp.vec3],
  plane_dist: wp.array[float],
  idx1: wp.array[int],
  idx2: wp.array[int],
  n1: wp.array[wp.vec3],
  n2: wp.array[wp.vec3],
  edge: wp.array[wp.vec3],
  endvert: wp.array[wp.vec3],
  face1: wp.array[wp.vec3],
  face2: wp.array[wp.vec3],
  epa_vert_index: wp.array[int],
  epa_face: int,
  x1: wp.vec3,
  x2: wp.vec3,
  dist: float,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
) -> Tuple[int, mat43, mat43, wp.vec4]:
  """Recover clipped contacts from GJK/EPA features."""
  face = _get_face_verts(epa_face)
  nface1, feature_index1 = _feature_dim(face, epa_vert_index, 0)
  nface2, feature_index2 = _feature_dim(face, epa_vert_index, 1)
  return multicontact_from_features(
    polygon,
    clipped,
    plane_normal,
    plane_dist,
    idx1,
    idx2,
    n1,
    n2,
    edge,
    endvert,
    face1,
    face2,
    nface1,
    feature_index1,
    nface2,
    feature_index2,
    x1,
    x2,
    dist,
    geom1,
    geom2,
    geomtype1,
    geomtype2,
    False,
  )


@wp.func
def _inflate(result: GJKResult, margin1: float, margin2: float) -> Tuple[float, wp.vec3, wp.vec3]:
  dist = result.dist
  x1 = result.x1
  x2 = result.x2

  n = wp.normalize(x2 - x1)
  if margin1 > 0.0:
    x1 += margin1 * n

  if margin2 > 0.0:
    x2 -= margin2 * n
  dist -= margin1 + margin2
  return dist, x1, x2


@wp.func
def supports_multiccd(geomtype1: int, geomtype2: int) -> bool:
  """Return True if a geom pair supports multicontact polygon clipping."""
  if geomtype1 == GeomType.PLANE and geomtype2 == GeomType.PLANE:
    return False
  has_face1 = (
    geomtype1 == GeomType.PLANE
    or geomtype1 == GeomType.BOX
    or geomtype1 == GeomType.MESH
    or geomtype1 == GeomType.CYLINDER
    or geomtype1 == GeomType.HFIELD
  )
  has_face2 = (
    geomtype2 == GeomType.PLANE
    or geomtype2 == GeomType.BOX
    or geomtype2 == GeomType.MESH
    or geomtype2 == GeomType.CYLINDER
    or geomtype2 == GeomType.HFIELD
  )
  has_edge1 = geomtype1 == GeomType.CAPSULE
  has_edge2 = geomtype2 == GeomType.CAPSULE
  return (has_face1 and has_face2) or (has_edge1 and has_face2) or (has_face1 and has_edge2)


@wp.func
def _gjk_simplex_to_epa(
  # In:
  result: GJKResult,
  # Out:
  vert_out: wp.array[wp.vec3],
  vert_index_out: wp.array[int],
  face_out: wp.array[int],
) -> int:
  i2 = wp.where(result.dim > 1, 1, 0)
  i3 = wp.where(result.dim > 2, 2, 0)
  vert_out[0] = result.simplex1[0]
  vert_out[1] = result.simplex2[0]
  vert_out[2] = result.simplex1[i2]
  vert_out[3] = result.simplex2[i2]
  vert_out[4] = result.simplex1[i3]
  vert_out[5] = result.simplex2[i3]
  vert_index_out[0] = result.simplex_index1[0]
  vert_index_out[1] = result.simplex_index2[0]
  vert_index_out[2] = result.simplex_index1[i2]
  vert_index_out[3] = result.simplex_index2[i2]
  vert_index_out[4] = result.simplex_index1[i3]
  vert_index_out[5] = result.simplex_index2[i3]
  face_out[0] = 0 + (1 << 10) + (2 << 20)
  return 0


@wp.func
def gjk_phase(
  # In:
  tolerance: float,
  cutoff: float,
  gjk_iterations: int,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  x_1: wp.vec3,
  x_2: wp.vec3,
  use_extrema: bool,
) -> Tuple[bool, float, int, wp.vec3, wp.vec3, GJKResult, Geom, Geom]:
  """Run GJK phase of CCD."""
  orig_margin1 = geom1.margin
  orig_margin2 = geom2.margin
  orig_size1 = geom1.size
  orig_size2 = geom2.size
  full_margin1 = 0.0
  full_margin2 = 0.0
  empty = GJKResult()
  if gjk_iterations <= 0:
    return False, FLOAT_MAX, 0, wp.vec3(0.0), wp.vec3(0.0), empty, geom1, geom2

  # special handling for sphere, capsule, and margin (shrink to underlying geom)
  has_shape_margin = (supports_multiccd(geomtype1, geomtype2) or geomtype1 == GeomType.HFIELD) and (
    orig_margin1 > 0.0 or orig_margin2 > 0.0
  )
  if geomtype1 == GeomType.SPHERE or geomtype1 == GeomType.CAPSULE:
    full_margin1 = geom1.size[0] + 0.5 * orig_margin1
    geom1.margin = 0.0
    geom1.size = wp.vec3(0.0, geom1.size[1], geom1.size[2])
  elif has_shape_margin:
    full_margin1 = 0.5 * orig_margin1
    geom1.margin = 0.0

  if geomtype2 == GeomType.SPHERE or geomtype2 == GeomType.CAPSULE:
    full_margin2 = geom2.size[0] + 0.5 * orig_margin2
    geom2.margin = 0.0
    geom2.size = wp.vec3(0.0, geom2.size[1], geom2.size[2])
  elif has_shape_margin or (geomtype1 == GeomType.MESH and (geomtype2 == GeomType.TRIANGLE or geomtype2 == GeomType.FLEX)):
    # mesh-vs-flex elements (always geom2) carry their radius in margin: run GJK on the bare
    # element and only run EPA on the inflated element when the bare element overlaps, at a depth
    # of at least the radius. MuJoCo C runs GJK/EPA on the inflated element, with the same result.
    full_margin2 = 0.5 * orig_margin2
    geom2.margin = 0.0

  # use a two-pass while loop so gjk is inlined once instead of twice
  has_shrink = full_margin1 + full_margin2 > 0.0
  pass_idx = wp.where(has_shrink, 0, 1)
  if has_shrink:
    cutoff += full_margin1 + full_margin2

  result = empty
  while pass_idx < 2:
    is_discrete = _discrete_geoms(geomtype1, geomtype2) and (geom1.margin == 0.0 and geom2.margin == 0.0)
    result = gjk(tolerance, gjk_iterations, geom1, geom2, x_1, x_2, geomtype1, geomtype2, cutoff, is_discrete, use_extrema)
    geom1.index = result.index1
    geom2.index = result.index2

    if pass_idx == 0:
      # shallow penetration, inflate contact
      if result.dist > tolerance:
        if result.dist == FLOAT_MAX:
          geom1.margin = orig_margin1
          geom1.size = orig_size1
          geom2.margin = orig_margin2
          geom2.size = orig_size2
          return False, result.dist, 1, result.x1, result.x2, empty, geom1, geom2
        dist, x1, x2 = _inflate(result, full_margin1, full_margin2)
        geom1.margin = orig_margin1
        geom1.size = orig_size1
        geom2.margin = orig_margin2
        geom2.size = orig_size2
        return False, dist, 1, x1, x2, result, geom1, geom2

      # deep penetration: reset initial conditions and rerun GJK + EPA
      geom1.margin = orig_margin1
      geom1.size = orig_size1
      geom2.margin = orig_margin2
      geom2.size = orig_size2
      cutoff -= full_margin1 + full_margin2
    pass_idx += 1

  # no penetration depth to recover
  if result.dist > tolerance or result.dim < 2 or result.separated:
    return False, result.dist, 1, result.x1, result.x2, empty, geom1, geom2

  return True, result.dist, 1, result.x1, result.x2, result, geom1, geom2


@wp.func
def epa_phase(
  # In:
  tolerance: float,
  epa_iterations: int,
  result: GJKResult,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  vert: wp.array[wp.vec3],
  vert_index: wp.array[int],
  face: wp.array[int],
  face_pr: wp.array[wp.vec3],
  face_norm2: wp.array[float],
  horizon: wp.array[int],
  warn_overflow: bool,
  use_extrema: bool,
  worldid: int,
  # Data out:
  overflow_out: wp.array[int],
) -> Tuple[float, int, wp.vec3, wp.vec3, int]:
  """Run EPA given GJK result. Returns (dist, ncontact, x1, x2, multiccd_idx)."""
  pt = Polytope()
  pt.nface = 0
  pt.nvert = 0
  pt.nhorizon = 0
  pt.vert = vert
  pt.vert_index = vert_index
  pt.face = face
  pt.face_pr = face_pr
  pt.face_norm2 = face_norm2
  pt.horizon = horizon

  if result.dim == 2:
    pt, new_result = _polytope2(
      pt,
      result.simplex,
      result.simplex1,
      result.simplex2,
      result.simplex_index1,
      result.simplex_index2,
      geom1,
      geom2,
      geomtype1,
      geomtype2,
      use_extrema,
    )
    if pt.status == -1:
      result.simplex = new_result.simplex
      result.simplex1 = new_result.simplex1
      result.simplex2 = new_result.simplex2
      result.simplex_index1 = new_result.simplex_index1
      result.simplex_index2 = new_result.simplex_index2
      result.dim = 3
  elif result.dim == 4:
    pt, new_result = _polytope4(
      pt,
      result.simplex,
      result.simplex1,
      result.simplex2,
      result.simplex_index1,
      result.simplex_index2,
    )
    if pt.status == -1:
      result.simplex = new_result.simplex
      result.simplex1 = new_result.simplex1
      result.simplex2 = new_result.simplex2
      result.simplex_index1 = new_result.simplex_index1
      result.simplex_index2 = new_result.simplex_index2
      result.dim = 3

  # polytope2 and polytope4 may need to fallback here
  if result.dim == 3:
    pt = _polytope3(
      pt,
      result.dist,
      result.simplex,
      result.simplex1,
      result.simplex2,
      result.simplex_index1,
      result.simplex_index2,
      geom1,
      geom2,
      geomtype1,
      geomtype2,
      use_extrema,
    )

  # origin on boundary (objects are not considered penetrating)
  if pt.status:
    return result.dist, 1, result.x1, result.x2, -1

  is_discrete = _discrete_geoms(geomtype1, geomtype2) and (geom1.margin == 0.0 and geom2.margin == 0.0)
  dist, x1, x2, idx = _epa(
    tolerance,
    epa_iterations,
    pt,
    geom1,
    geom2,
    geomtype1,
    geomtype2,
    is_discrete,
    warn_overflow,
    use_extrema,
    worldid,
    overflow_out,
  )
  if idx == -1:
    return FLOAT_MAX, 0, wp.vec3(), wp.vec3(), -1

  if not supports_multiccd(geomtype1, geomtype2) and geomtype1 != GeomType.HFIELD:
    idx = -1

  return dist, 1, x1, x2, idx


@wp.func
def ccd(
  # In:
  tolerance: float,
  cutoff: float,
  gjk_iterations: int,
  epa_iterations: int,
  geom1: Geom,
  geom2: Geom,
  geomtype1: int,
  geomtype2: int,
  x_1: wp.vec3,
  x_2: wp.vec3,
  vert: wp.array[wp.vec3],
  vert_index: wp.array[int],
  face: wp.array[int],
  face_pr: wp.array[wp.vec3],
  face_norm2: wp.array[float],
  horizon: wp.array[int],
  warn_overflow: bool,
  worldid: int,
  # Data out:
  overflow_out: wp.array[int],
) -> Tuple[float, int, wp.vec3, wp.vec3, int]:
  """General convex collision detection via GJK/EPA."""
  needs_epa, dist, ncontact, x1, x2, result, geom1, geom2 = gjk_phase(
    tolerance, cutoff, gjk_iterations, geom1, geom2, geomtype1, geomtype2, x_1, x_2, True
  )
  if not needs_epa:
    idx = -1
    if (
      dist < 0.0
      and result.dim > 0
      and (supports_multiccd(geomtype1, geomtype2) or geomtype1 == GeomType.HFIELD)
    ):
      idx = _gjk_simplex_to_epa(result, vert, vert_index, face)
    return dist, ncontact, x1, x2, idx
  return epa_phase(
    tolerance,
    epa_iterations,
    result,
    geom1,
    geom2,
    geomtype1,
    geomtype2,
    vert,
    vert_index,
    face,
    face_pr,
    face_norm2,
    horizon,
    warn_overflow,
    True,
    worldid,
    overflow_out,
  )
