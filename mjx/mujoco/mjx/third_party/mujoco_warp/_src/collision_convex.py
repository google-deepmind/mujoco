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

from mujoco.mjx.third_party.mujoco_warp._src.collision_core import CollisionContext
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import Geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import allocate_multiccd_scratch
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_margin_gap
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import contact_material_params
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import geom_collision_pair_from_types
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import make_gjk_geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import multiccd_scratch_dims
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import write_contact
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import GJKResult
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import _dedup_feature_indices
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import _get_face_verts
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import _gjk_simplex_to_epa
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import epa_phase
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import gjk_phase
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import hfield_capsule_multicontact
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import multicontact
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import multicontact_from_features
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import support
from mujoco.mjx.third_party.mujoco_warp._src.math import make_frame
from mujoco.mjx.third_party.mujoco_warp._src.math import normalize_with_norm
from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import upper_trid_index
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAX_EPAFACES
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAX_EPAHORIZON
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXCONPAIR
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import mat43
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

# TODO(team): improve compile time to enable backward pass
wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

# cosine tolerance on unit-normal dot products: <= tol (~90 deg), >= 1 - tol (~0.26 deg)
_HFIELD_ANG_TOL = 1e-5

# geometric distance tolerance for point-in-face and plane-crossing predicates
_HFIELD_DIST_TOL = 1e-5

# maximum projected-depth / EPA-depth ratio for fallback paths
_HFIELD_DEPTH_RATIO_MAX = 7.0

# lateral tilt weight along face tangent when probing a wide object straddling a prism face
_HFIELD_PROBE_TILT = 0.25

# classification of a heightfield prism contact feature against its EPA normal
_CON_VALID = 0
_CON_PROJECT = 1
_CON_SEAM = 2

# shared Stage 1 heightfield hit-pool multiplier relative to d.naconmax
_HFIELD_HIT_MULT = 8

# per-pair raw prism-hit cap in Stage 1 (4x MJ_MAXCONPAIR headroom for rejected/deduped hits)
_HFIELD_MAX_PAIR_HITS = 4 * MJ_MAXCONPAIR


@wp.func
def _hfield_filter(
  # Model:
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  geom_rbound: wp.array2d[float],
  mesh_vertadr: wp.array[int],
  mesh_vertnum: wp.array[int],
  mesh_graphadr: wp.array[int],
  mesh_hullvertadr: wp.array[int],
  mesh_extrema: wp.array2d[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_graph: wp.array[int],
  mesh_hullblk: wp.array[wp.vec2i],
  mesh_hulledge_vert: wp.array[vec12],
  mesh_hulledge_id: wp.array[wp.vec4i],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  mesh_polymapadr: wp.array[int],
  mesh_polymapnum: wp.array[int],
  mesh_polymap: wp.array[int],
  hfield_size: wp.array[wp.vec4],
  mesh_graphvert: wp.array[wp.vec3],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  worldid: int,
  g1: int,
  g2: int,
  geomtype2: int,
  margin: float,
) -> Tuple[bool, float, float, float, float, float, float, Geom]:
  """Filter for height field collisions.

  See MuJoCo mjc_ConvexHField.
  """
  # height field info
  dataid_setid = worldid % geom_dataid.shape[0]
  hfdataid = geom_dataid[dataid_setid, g1]
  size1 = hfield_size[hfdataid]

  # geom info
  rbound_id = worldid % geom_rbound.shape[0]

  pos1 = geom_xpos_in[worldid, g1]
  mat1 = quat_to_mat(geom_xquat_in[worldid, g1])
  mat1T = wp.transpose(mat1)
  pos2 = geom_xpos_in[worldid, g2]
  pos = mat1T @ (pos2 - pos1)
  r2 = geom_rbound[rbound_id, g2]

  # box-sphere test: horizontal plane
  for i in range(2):
    if (size1[i] < pos[i] - r2 - margin) or (-size1[i] > pos[i] + r2 + margin):
      return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, Geom()

  # box-sphere test: vertical direction
  if size1[2] < pos[2] - r2 - margin:  # up
    return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, Geom()

  if -size1[3] > pos[2] + r2 + margin:  # down
    return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, Geom()

  # create geom in height field frame for support function queries
  geom2 = make_gjk_geom(
    geom_dataid,
    geom_size,
    mesh_vertadr,
    mesh_vertnum,
    mesh_graphadr,
    mesh_hullvertadr,
    mesh_extrema,
    mesh_vert,
    mesh_graph,
    mesh_hullblk,
    mesh_hulledge_vert,
    mesh_hulledge_id,
    mesh_polynum,
    mesh_polyadr,
    mesh_polyvertadr,
    mesh_polyvertnum,
    mesh_polyvert,
    mesh_polymapadr,
    mesh_polymapnum,
    mesh_polymap,
    mesh_graphvert,
    geom_xpos_in,
    geom_xquat_in,
    geomtype2,
    g2,
    worldid,
  )
  geom2.pos = pos
  geom2.rot = mat1T @ geom2.rot

  # use support functions for tight AABB bounds (while loop so support is inlined once)
  xmin = float(0.0)
  xmax = float(0.0)
  ymin = float(0.0)
  ymax = float(0.0)
  zmin = float(0.0)
  zmax = float(0.0)
  ax = int(0)
  while ax < 6:
    d = wp.vec3(
      wp.where(ax == 0, 1.0, wp.where(ax == 1, -1.0, 0.0)),
      wp.where(ax == 2, 1.0, wp.where(ax == 3, -1.0, 0.0)),
      wp.where(ax == 4, 1.0, wp.where(ax == 5, -1.0, 0.0)),
    )
    p = support(geom2, geomtype2, d).point
    if ax == 0:
      xmax = p[0]
    elif ax == 1:
      xmin = p[0]
    elif ax == 2:
      ymax = p[1]
    elif ax == 3:
      ymin = p[1]
    elif ax == 4:
      zmax = p[2]
    else:
      zmin = p[2]
    ax += 1

  # box-box test
  if (
    (xmin - margin > size1[0])
    or (xmax + margin < -size1[0])
    or (ymin - margin > size1[1])
    or (ymax + margin < -size1[1])
    or (zmin - margin > size1[2])
    or (zmax + margin < -size1[3])
  ):
    return True, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL, geom2
  else:
    return False, xmin, xmax, ymin, ymax, zmin, zmax, geom2


@wp.func
def _hfield_face_index(mask: int) -> int:
  return int(mask > 1) + int(mask > 2) + int(mask > 4) + int(mask > 8)


@wp.func
def _hfield_face_verts(face: int) -> Tuple[int, wp.vec4i]:
  if face == 0:
    return 3, wp.vec4i(3, 4, 5, -1)
  if face == 1:
    return 3, wp.vec4i(0, 2, 1, -1)
  if face == 2:
    return 4, wp.vec4i(3, 0, 1, 4)
  if face == 3:
    return 4, wp.vec4i(4, 1, 2, 5)
  return 4, wp.vec4i(5, 2, 0, 3)


@wp.func
def _hfield_face_normal(tri_n: wp.vec3, tri: int, face: int) -> wp.vec3:
  if face == 0:
    return tri_n
  if face == 1:
    return wp.vec3(0.0, 0.0, -1.0)
  if tri == 0:
    if face == 2:
      return wp.vec3(-1.0, 0.0, 0.0)
    if face == 4:
      return wp.vec3(0.0, 1.0, 0.0)
    return wp.vec3(0.0, 0.0, 0.0)
  if face == 2:
    return wp.vec3(0.0, -1.0, 0.0)
  if face == 3:
    return wp.vec3(1.0, 0.0, 0.0)
  return wp.vec3(0.0, 0.0, 0.0)


@wp.func
def _tri_normal(v0: wp.vec3, v1: wp.vec3, v2: wp.vec3) -> wp.vec3:
  n = wp.cross(v1 - v0, v2 - v0)
  nlen = wp.length(n)
  if nlen < MJ_MINVAL:
    return wp.vec3(0.0, 0.0, 1.0)
  return n / nlen


@wp.func
def _hfield_is_outer_corner(nrow: int, ncol: int, r: int, c: int, tri: int, k: int) -> bool:
  vr = r + wp.where(tri == 0, int(k != 1), int(k == 2))
  vc = c + wp.where(tri == 0, int(k == 2), int(k != 0))
  return (vr == 0 or vr == nrow - 1) and (vc == 0 or vc == ncol - 1)


@wp.func
def _hfield_seam_edge_cliff(
  # Model:
  hfield_data: wp.array[float],
  # In:
  adr: int,
  nrow: int,
  ncol: int,
  size: wp.vec4,
  dx: float,
  dy: float,
  prism: mat63,
  tri_n: wp.vec3,
  r: int,
  c: int,
  tri: int,
  facemask: int,
  s: int,
  local_n: wp.vec3,
) -> Tuple[int, bool]:
  # classify local_n leaning across top edge above side wall s (2 <= s <= 4);
  # return (class, leaned) where leaned is True iff local_n leans outward across that edge
  k = s - 2
  knxt = (k + 1) % 3
  edge = prism[3 + knxt] - prism[3 + k]
  m_out = wp.cross(edge, tri_n)
  mlen = wp.length(m_out)
  if mlen < MJ_MINVAL:
    return _CON_VALID, True
  m_out = m_out / mlen
  leaned = wp.dot(local_n, m_out) > _HFIELD_ANG_TOL
  if not leaned:
    return _CON_VALID, False
  # perimeter edge: the side wall below it is a real exterior face
  if (facemask & (1 << s)) != 0:
    return _CON_VALID, True

  # load only the single opposite grid vertex of the neighbor triangle across shared edge k
  if tri == 0:
    opp_r = r + wp.where(k == 2, 2, 0)
    opp_c = c + wp.where(k == 0, -1, 1)
  else:
    opp_r = r + wp.where(k == 0, -1, 1)
    opp_c = c + wp.where(k == 1, 2, 0)
  if opp_r < 0 or opp_r >= nrow or opp_c < 0 or opp_c >= ncol:
    return _CON_VALID, True

  opp = wp.vec3(
    dx * float(opp_c) - size[0],
    dy * float(opp_r) - size[1],
    hfield_data[adr + opp_r * ncol + opp_c] * size[2],
  )
  nbr_n = _tri_normal(prism[3 + knxt], prism[3 + k], opp)
  if wp.dot(nbr_n, m_out) > _HFIELD_ANG_TOL:
    # convex ridge: valid only while local_n stays within the [tri_n, nbr_n] cone
    m_in_neighbor = wp.cross(edge, nbr_n)
    m_in_len = wp.length(m_in_neighbor)
    if m_in_len >= MJ_MINVAL and wp.dot(local_n, m_in_neighbor) > _HFIELD_ANG_TOL * m_in_len:
      return _CON_PROJECT, True
    return _CON_VALID, True
  if wp.dot(nbr_n, tri_n) > 1.0 - _HFIELD_ANG_TOL:
    return _CON_SEAM, True
  return _CON_PROJECT, True


@wp.func
def _hfield_bottom_edge_cliff(prism: mat63, facemask: int, s: int, local_n: wp.vec3) -> Tuple[bool, bool]:
  # return (is_interior_seam, leaned) for bottom edge below side wall s (2 <= s <= 4)
  k = s - 2
  knxt = (k + 1) % 3
  pa = prism[k]
  pb = prism[knxt]
  mx = pb[1] - pa[1]
  my = pa[0] - pb[0]
  mlen = wp.sqrt(mx * mx + my * my)
  leaned = mlen >= MJ_MINVAL and (mx * local_n[0] + my * local_n[1] > _HFIELD_ANG_TOL * mlen)
  return leaned and (facemask & (1 << s)) == 0, leaned


@wp.func
def _hfield_point_in_face_prism(pt: wp.vec3, gv: mat43, nvert: int, n: wp.vec3, tol: float) -> bool:
  for i in range(nvert):
    inxt = wp.where(i + 1 == nvert, 0, i + 1)
    edge = gv[inxt] - gv[i]
    m_out = wp.cross(edge, n)
    mlen = wp.length(m_out)
    if mlen < MJ_MINVAL:
      continue
    if wp.dot(pt - gv[i], m_out) > tol * mlen:
      return False
  return True


@wp.func
def _hfield_vertex_in_cone(
  # Model:
  hfield_data: wp.array[float],
  # In:
  adr: int,
  nrow: int,
  ncol: int,
  size: wp.vec4,
  dx: float,
  dy: float,
  r: int,
  c: int,
  tri: int,
  k: int,
  local_n: wp.vec3,
) -> bool:
  # return True if local_n lies in the normal cone of the hfield surface at top vertex column k:
  # no surface edge leaving the vertex, in any of the prisms sharing it, points along local_n
  vr = r + wp.where(tri == 0, int(k != 1), int(k == 2))
  vc = c + wp.where(tri == 0, int(k == 2), int(k != 0))

  # the surface never overhangs, so its normals never point down
  if local_n[2] < 0.0:
    return False

  h = hfield_data[adr + vr * ncol + vc]

  # grid offsets of the surface edges at a vertex, including the cell diagonal:
  # (0, 1), (1, 0), (1, 1) and their negatives
  i = int(0)
  while i < 6:
    sgn = wp.where(i < 3, 1, -1)
    j = i % 3
    dr = sgn * int(j != 0)
    dc = sgn * int(j != 1)
    nr = vr + dr
    nc = vc + dc
    if nr >= 0 and nr < nrow and nc >= 0 and nc < ncol:
      dh = hfield_data[adr + nr * ncol + nc] - h
      edge = wp.vec3(dx * float(dc), dy * float(dr), dh * size[2])
      if wp.dot(local_n, edge) > _HFIELD_ANG_TOL * wp.length(edge):
        return False
    i += 1
  return True


@wp.func
def _hfield_classify_feature(
  # Model:
  hfield_data: wp.array[float],
  # In:
  adr: int,
  nrow: int,
  ncol: int,
  size: wp.vec4,
  dx: float,
  dy: float,
  prism: mat63,
  tri_n: wp.vec3,
  r: int,
  c: int,
  tri: int,
  facemask: int,
  mark: int,
  local_n: wp.vec3,
  ccd_tol: float,
) -> int:
  # simplex dimension and lowest simplex vertex
  dim = int(0)
  v0 = int(-1)
  v = int(0)
  while v < 6:
    if (mark & (1 << v)) != 0:
      v0 = wp.where(v0 < 0, v, v0)
      dim += 1
    v += 1

  if dim == 0:
    return _CON_VALID
  if dim == 4:
    return _CON_PROJECT

  # faces containing every simplex vertex
  common = (
    int((0x38 & mark) == mark)  # top: verts 3, 4, 5
    | (int((0x07 & mark) == mark) << 1)  # bottom: verts 0, 1, 2
    | (int((0x1B & mark) == mark) << 2)  # side 2: verts 0, 1, 3, 4
    | (int((0x36 & mark) == mark) << 3)  # side 3: verts 1, 2, 4, 5
    | (int((0x2D & mark) == mark) << 4)  # side 4: verts 0, 2, 3, 5
  )

  # EPA angular error near perpendicularity scales as sqrt(ccd_tolerance)
  perp_tol = wp.max(_HFIELD_ANG_TOL, wp.min(1e-2, wp.sqrt(wp.max(0.0, ccd_tol))))
  ext = common & facemask

  # triangle: valid iff it lies on an exterior face aligned with local_n
  if dim == 3:
    if ext != 0 and wp.dot(local_n, _hfield_face_normal(tri_n, tri, _hfield_face_index(ext))) >= 1.0 - _HFIELD_ANG_TOL:
      return _CON_VALID
    return _CON_PROJECT

  # share one call site each for _hfield_seam_edge_cliff and _hfield_bottom_edge_cliff across
  # segment (dim == 2) and vertex (dim == 1) paths to avoid code bloat from repeated inlining
  check_horiz = int(-1)
  n_edges = int(0)
  e0 = int(0)
  e1 = int(0)
  facing_away = bool(False)
  k = v0 % 3
  s1 = 2 + k
  s2 = 2 + ((k + 2) % 3)

  # top vertex: always valid inside the surface normal cone, which at a sharp peak or ridge includes
  # normals that are perpendicular to this prism's top face or face away from it
  if dim == 1 and v0 >= 3:
    if _hfield_vertex_in_cone(hfield_data, adr, nrow, ncol, size, dx, dy, r, c, tri, k, local_n):
      return _CON_VALID

  # segment: prism edge or side wall diagonal
  if dim == 2:
    top = mark >> 3
    bot = mark & 0x07
    if top != 0 and bot != 0 and top != bot:
      if ext != 0 and wp.dot(local_n, _hfield_face_normal(tri_n, tri, _hfield_face_index(ext))) >= 1.0 - _HFIELD_ANG_TOL:
        return _CON_VALID
      return _CON_PROJECT
    if ext == common:
      return _CON_VALID
    if ext == 0:
      return _CON_PROJECT
    f = _hfield_face_index(ext)
    ndn = wp.dot(local_n, _hfield_face_normal(tri_n, tri, f))
    if ndn <= perp_tol:
      # the normal cone of a sharp convex ridge spans more than 90 deg, so a normal inside it can be
      # perpendicular to the top face or face away from it
      if f != 0:
        return _CON_PROJECT
      facing_away = True
    if ndn >= 1.0 - _HFIELD_ANG_TOL:
      return _CON_VALID
    if f >= 2:
      # vertical edge between one perimeter wall and one internal wall: valid only at the 4 outer
      # hfield corners, otherwise the perimeter skirt continues coplanarly into the adjacent cell
      return wp.where(_hfield_is_outer_corner(nrow, ncol, r, c, tri, k), _CON_VALID, _CON_SEAM)
    check_horiz = f
    n_edges = 1
    e0 = _hfield_face_index(common & 0x1C)
  else:
    # vertex: check incident horizontal face (0 for top, 1 for bottom) before side walls
    f_h = wp.where(v0 >= 3, 0, 1)
    if (ext & (1 << f_h)) != 0:
      ndn = wp.dot(local_n, _hfield_face_normal(tri_n, tri, f_h))
      if ndn > perp_tol:
        if ndn >= 1.0 - _HFIELD_ANG_TOL:
          return _CON_VALID
        check_horiz = f_h
        n_edges = 2
        e0 = s1
        e1 = s2

  saw_seam = bool(False)
  if check_horiz == 0:
    any_leaned = bool(False)
    cliff = int(_CON_VALID)
    ei = int(0)
    while ei < n_edges:
      s = wp.where(ei == 0, e0, e1)
      ce, le = _hfield_seam_edge_cliff(
        hfield_data, adr, nrow, ncol, size, dx, dy, prism, tri_n, r, c, tri, facemask, s, local_n
      )
      any_leaned = any_leaned or le
      cliff = wp.max(cliff, ce)
      ei += 1
    cliff = wp.where(any_leaned, cliff, _CON_PROJECT)
    if facing_away and cliff != _CON_VALID:
      return _CON_PROJECT
    if dim == 2 or cliff == _CON_VALID:
      return cliff
    if cliff == _CON_SEAM:
      saw_seam = True
  elif check_horiz == 1:
    any_seam = bool(False)
    any_leaned = bool(False)
    ei = int(0)
    while ei < n_edges:
      s = wp.where(ei == 0, e0, e1)
      be, le = _hfield_bottom_edge_cliff(prism, facemask, s, local_n)
      any_seam = any_seam or be
      any_leaned = any_leaned or le
      ei += 1
    cliff = wp.where(any_seam, _CON_SEAM, wp.where(any_leaned, _CON_VALID, _CON_PROJECT))
    if dim == 2 or cliff == _CON_VALID:
      return cliff
    if cliff == _CON_SEAM:
      saw_seam = True

  # vertex: check incident exterior perimeter side walls in ascending face order
  sa = wp.min(s1, s2)
  sb = wp.max(s1, s2)
  si = int(0)
  while si < 2:
    f = wp.where(si == 0, sa, sb)
    if (ext & (1 << f)) != 0:
      fn = _hfield_face_normal(tri_n, tri, f)
      ndn = wp.dot(local_n, fn)
      if ndn > perp_tol:
        if ndn >= 1.0 - _HFIELD_ANG_TOL:
          return _CON_VALID
        # exterior perimeter side wall: valid at an outer corner or in the vertical (fn, z) plane,
        # otherwise local_n leans horizontally across an interior cut wall along the coplanar skirt
        if not saw_seam and (
          _hfield_is_outer_corner(nrow, ncol, r, c, tri, k)
          or wp.abs(-fn[1] * local_n[0] + fn[0] * local_n[1]) <= _HFIELD_ANG_TOL
        ):
          return _CON_VALID
        saw_seam = True
    si += 1
  # top vertex: local_n leans over a higher neighbor and away from this prism's top face, so the
  # contact belongs to the neighbor
  if v0 >= 3 and wp.dot(local_n, _hfield_face_normal(tri_n, tri, 0)) < -perp_tol:
    return _CON_SEAM
  return wp.where(saw_seam, _CON_SEAM, _CON_PROJECT)


@wp.func
def _hfield_straddle_probe(
  # In:
  other: Geom,
  other_type: int,
  gv: mat43,
  nvert: int,
  n: wp.vec3,
  x_supp: wp.vec3,
  c_other: wp.vec3,
  margin_prism: float,
  margin_tol: float,
  max_depth: float,
) -> Tuple[bool, wp.vec3, float]:
  # probe whether a wide object straddles face f's centroid by interpolating between its deepest
  # support x_supp along -n and a second support tilted toward the centroid
  fc = wp.vec3(0.0)
  for i in range(nvert):
    fc += gv[i]
  fc = fc / float(nvert)

  t = fc - x_supp
  t = t - wp.dot(t, n) * n
  tlen = wp.length(t)
  if tlen < MJ_MINVAL:
    return False, wp.vec3(0.0), 0.0
  t = t / tlen
  dir_probe = wp.normalize(-n + _HFIELD_PROBE_TILT * t)
  x2 = support(other, other_type, dir_probe).point
  span = x2 - x_supp
  denom = wp.dot(span, t)
  if denom <= MJ_MINVAL or tlen > denom + _HFIELD_DIST_TOL:
    return False, wp.vec3(0.0), 0.0
  alpha = wp.min(1.0, tlen / denom)
  p_interp = x_supp + alpha * span
  if wp.dot(p_interp - c_other, n) > margin_tol:
    return False, wp.vec3(0.0), 0.0
  dist = wp.dot(p_interp - gv[0], n) - margin_prism
  if dist >= 0.0 or -dist > max_depth:
    return False, wp.vec3(0.0), 0.0
  return True, fc + (margin_prism + dist) * n, dist


@wp.func
def _hfield_project_exterior(
  # In:
  prism: mat63,
  tri_n: wp.vec3,
  tri: int,
  facemask: int,
  mark: int,
  margin_prism: float,
  other: Geom,
  other_type: int,
  n_epa: wp.vec3,
  depth: float,
  x_prism_orig: wp.vec3,
  x_other_orig: wp.vec3,
  supp_only: bool,
) -> Tuple[bool, wp.vec3, wp.vec3, float, int, int]:
  margin_other = 0.5 * other.margin
  margin_tol = margin_prism + margin_other + _HFIELD_DIST_TOL
  max_fallback_depth = _HFIELD_DEPTH_RATIO_MAX * depth + margin_tol

  # restrict candidate exterior faces when the simplex lies on the top or bottom face
  cand = facemask
  if (0x38 & mark) == mark:
    cand &= 0x1
  elif (0x07 & mark) == mark:
    cand &= 0x2

  c_other = other.pos
  best_face = int(-1)
  best_other_vi = int(-1)
  best_score = float(0.0)
  best_dist = float(0.0)
  best_xp = x_prism_orig
  best_xo = x_other_orig

  # whether other lies completely below the plane of the top face
  below_top = bool(False)

  # use a while loop so support, _hfield_point_in_face_prism, and _hfield_straddle_probe are
  # inlined once instead of five times
  gv = mat43()
  f = int(0)
  while f < 5:
    if (cand & (1 << f)) != 0:
      n = _hfield_face_normal(tri_n, tri, f)
      nvert, fvert = _hfield_face_verts(f)
      for i in range(nvert):
        gv[i] = prism[fvert[i]]

      # support along +n (crossing check) then -n (deepest penetration) via one call site
      crossed = bool(False)
      x_supp = wp.vec3(0.0)
      supp_vi = int(-1)
      s_pass = int(0)
      while s_pass < 2:
        sp = support(other, other_type, wp.where(s_pass == 0, n, -n))
        if s_pass == 0:
          if wp.dot(sp.point - gv[0], n) - margin_prism < -_HFIELD_DIST_TOL:
            if f == 0:
              below_top = True
            break
          crossed = True
        else:
          x_supp = sp.point
          supp_vi = sp.vertex_index
        s_pass += 1

      if crossed:
        x_other = x_supp
        score = wp.dot(x_other - gv[0], n) - margin_prism
        if score < 0.0:
          # share one _hfield_point_in_face_prism call across x_other and x_other_orig
          use_supp = bool(False)
          use_orig = bool(False)
          p_pass = int(0)
          while p_pass < 2:
            probe_pt = wp.where(p_pass == 0, x_other, x_other_orig)
            in_face = _hfield_point_in_face_prism(probe_pt, gv, nvert, n, _HFIELD_DIST_TOL)
            if p_pass == 0:
              if in_face and wp.dot(x_other - x_prism_orig, n_epa) <= margin_tol:
                use_supp = True
                break
              if supp_only or -score > max_fallback_depth:
                break
            else:
              use_orig = in_face
            p_pass += 1

          dist = float(0.0)
          valid = bool(False)
          if use_supp:
            dist = score
            valid = True
          elif use_orig:
            # fallback 1: EPA witness x_other_orig lies inside face f on the -n side of other
            if wp.dot(x_other_orig - c_other, n) <= margin_tol:
              x_other = x_other_orig
              dist = wp.dot(x_other - gv[0], n) - margin_prism
              if dist < 0.0:
                score = dist
                valid = True
          elif not supp_only and -score <= max_fallback_depth:
            # fallback 2: wide object straddling face f whose support(-n) is a distant corner
            ok, x_other, dist = _hfield_straddle_probe(
              other, other_type, gv, nvert, n, x_supp, c_other, margin_prism, margin_tol, max_fallback_depth
            )
            if ok:
              score = dist
              valid = True

          if valid and (best_face < 0 or score > best_score):
            best_face = f
            best_other_vi = supp_vi
            best_score = score
            best_dist = dist
            best_xo = x_other
            best_xp = x_other - dist * n
    f += 1

  # buried fallback: other is centered over this prism below its top face and above its bottom face;
  # also allow when supp_only if other is completely below the top plane (never crosses face 0)
  if best_face < 0 and (cand & 0x1) != 0:
    gv[0] = prism[3]
    gv[1] = prism[4]
    gv[2] = prism[5]
    allow = below_top
    if not supp_only:
      allow = wp.dot(c_other - gv[0], tri_n) <= margin_tol
    above_bottom = (facemask & 0x2) == 0 or (prism[0, 2] - c_other[2]) <= margin_tol
    if allow and above_bottom and _hfield_point_in_face_prism(c_other, gv, 3, tri_n, _HFIELD_DIST_TOL):
      sp_top = support(other, other_type, -tri_n)
      x_other = sp_top.point
      dist = wp.dot(x_other - gv[0], tri_n) - margin_prism
      if dist < 0.0:
        best_face = 0
        best_other_vi = sp_top.vertex_index
        best_dist = dist
        best_xo = x_other
        best_xp = x_other - dist * tri_n

  if best_face < 0:
    return False, x_prism_orig, x_other_orig, 0.0, -1, -1
  return True, best_xp, best_xo, best_dist, best_face, best_other_vi


@wp.func
def _hfield_check_and_project(
  # Model:
  hfield_data: wp.array[float],
  # In:
  adr: int,
  nrow: int,
  ncol: int,
  size: wp.vec4,
  dx: float,
  dy: float,
  prism: mat63,
  r: int,
  c: int,
  tri: int,
  mark: int,
  margin_prism: float,
  other: Geom,
  other_type: int,
  x_prism: wp.vec3,
  x_other: wp.vec3,
  dist: float,
  ccd_tol: float,
) -> Tuple[bool, wp.vec3, wp.vec3, float, int, int, wp.vec3]:
  n = x_prism - x_other
  depth = wp.length(n)
  if depth < MJ_MINVAL:
    return True, x_prism, x_other, dist, -1, -1, wp.vec3(0.0)
  n = n / depth

  tri_n = _tri_normal(prism[3], prism[4], prism[5])
  facemask = int(0x3)  # top (0) and bottom (1) are always exterior
  if tri == 0:
    facemask |= (int(c == 0) << 2) | (int(r == nrow - 2) << 4)
  else:
    facemask |= (int(r == 0) << 2) | (int(c == ncol - 2) << 3)

  feature = _hfield_classify_feature(
    hfield_data, adr, nrow, ncol, size, dx, dy, prism, tri_n, r, c, tri, facemask, mark, n, ccd_tol
  )
  if feature == _CON_VALID:
    return True, x_prism, x_other, dist, -1, -1, tri_n
  keep, xp, xo, pdist, pface, pvi = _hfield_project_exterior(
    prism, tri_n, tri, facemask, mark, margin_prism, other, other_type, n, depth, x_prism, x_other, feature == _CON_SEAM
  )
  return keep, xp, xo, pdist, pface, pvi, tri_n


@wp.func
def _are_hfield_prisms_adjacent(nc: int, pa: int, pb: int) -> bool:
  if pa == pb:
    return True
  cell_a = pa // 2
  cell_b = pb // 2
  dr = cell_a // nc - cell_b // nc
  dc = cell_a % nc - cell_b % nc
  return dr >= -1 and dr <= 1 and dc >= -1 and dc <= 1


@wp.func
def _dedupe_tol2(r1: float, r2: float) -> float:
  r = wp.where(r1 > 0.0 and r2 > 0.0, wp.min(r1, r2), wp.max(r1, r2))
  tol = 1e-3 * r
  return tol * tol


@wp.func
def _contact_less(
  # In:
  dist_a: float,
  pos_a: wp.vec3,
  n_a: wp.vec3,
  dist_b: float,
  pos_b: wp.vec3,
  n_b: wp.vec3,
) -> bool:
  if dist_a != dist_b:
    return dist_a < dist_b
  for i in range(3):
    if pos_a[i] != pos_b[i]:
      return pos_a[i] < pos_b[i]
  for i in range(3):
    if n_a[i] != n_b[i]:
      return n_a[i] < n_b[i]
  return False


@wp.func
def _hfield_prism(
  # Model:
  hfield_data: wp.array[float],
  # In:
  adr: int,
  ncol: int,
  size: wp.vec4,
  dx: float,
  dy: float,
  r: int,
  c: int,
  tri: int,
) -> mat63:
  """Build counter-clockwise heightfield prism (bottom verts 0..2, top verts 3..5)."""
  x0 = dx * float(c) - size[0]
  x1 = dx * float(c + 1) - size[0]
  y0 = dy * float(r) - size[1]
  y1 = dy * float(r + 1) - size[1]
  h00 = hfield_data[adr + r * ncol + c] * size[2]
  h11 = hfield_data[adr + (r + 1) * ncol + c + 1] * size[2]
  zbot = -size[3]
  prism = mat63()
  if tri == 0:
    h10 = hfield_data[adr + (r + 1) * ncol + c] * size[2]
    prism[0] = wp.vec3(x0, y1, zbot)
    prism[1] = wp.vec3(x0, y0, zbot)
    prism[2] = wp.vec3(x1, y1, zbot)
    prism[3] = wp.vec3(x0, y1, h10)
    prism[4] = wp.vec3(x0, y0, h00)
    prism[5] = wp.vec3(x1, y1, h11)
  else:
    h01 = hfield_data[adr + r * ncol + c + 1] * size[2]
    prism[0] = wp.vec3(x0, y0, zbot)
    prism[1] = wp.vec3(x1, y0, zbot)
    prism[2] = wp.vec3(x1, y1, zbot)
    prism[3] = wp.vec3(x0, y0, h00)
    prism[4] = wp.vec3(x1, y0, h01)
    prism[5] = wp.vec3(x1, y1, h11)
  return prism


@cache_kernel
def ccd_hfield_scan_kernel_builder(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  epa_iterations: int,
  use_multiccd: bool,
  geomgeomid: int,
  warn_overflow: int,
  block_dim: int,
):
  """Stage 1 heightfield kernel: filter pairs, run GJK/EPA per prism, and queue prism hits."""

  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=block_dim if block_dim > 256 else None,
  )
  def ccd_hfield_scan_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    geom_type: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_size: wp.array2d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    hfield_size: wp.array[wp.vec4],
    hfield_nrow: wp.array[int],
    hfield_ncol: wp.array[int],
    hfield_adr: wp.array[int],
    hfield_data: wp.array[float],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    nhitmax_in: int,
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    nccd_in: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    hf_counts_out: wp.array[int],
    hf_hit_next_out: wp.array[int],
    hf_hit_prism_out: wp.array[int],
    hf_hit_dist_out: wp.array[float],
    hf_hit_w1_out: wp.array[wp.vec3],
    hf_hit_w2_out: wp.array[wp.vec3],
    hf_hit_v1_out: wp.array[int],
    hf_hit_v2_out: wp.array[wp.vec3i],
    hf_pair_cid_out: wp.array[int],
    hf_pair_head_out: wp.array[int],
  ):
    tid = wp.tid()
    stop = wp.min(ncollision_in[0], naconmax_in)

    for collisionid in range(tid, stop, grid_stride_in):
      geoms = collision_pair_in[collisionid]
      g1 = geoms[0]
      g2 = geoms[1]

      if geom_type[g1] != geomtype1 or geom_type[g2] != geomtype2:
        continue

      worldid = collision_worldid_in[collisionid]
      collision_pairid = collision_pairid_in[collisionid]

      margin, gap = contact_margin_gap(
        geom_margin, geom_gap, pair_margin, pair_gap, geoms, collision_pairid[0], worldid
      )
      total_margin = margin + gap

      # height field filter (returns geom2 already in heightfield frame)
      no_hf_collision, xmin, xmax, ymin, ymax, zmin, zmax, geom2 = _hfield_filter(
        geom_dataid,
        geom_size,
        geom_rbound,
        mesh_vertadr,
        mesh_vertnum,
        mesh_graphadr,
        mesh_hullvertadr,
        mesh_extrema,
        mesh_vert,
        mesh_graph,
        mesh_hullblk,
        mesh_hulledge_vert,
        mesh_hulledge_id,
        mesh_polynum,
        mesh_polyadr,
        mesh_polyvertadr,
        mesh_polyvertnum,
        mesh_polyvert,
        mesh_polymapadr,
        mesh_polymapnum,
        mesh_polymap,
        hfield_size,
        mesh_graphvert,
        geom_xpos_in,
        geom_xquat_in,
        worldid,
        g1,
        g2,
        geomtype2,
        total_margin,
      )
      if no_hf_collision:
        continue

      ccdid = wp.atomic_add(nccd_in, wp.static(geomgeomid), 1)  # kernel_analyzer: ignore[atomic]
      if ccdid >= naccdmax_in:
        if wp.static(bool(warn_overflow & OverflowType.CCD)):
          wp.printf(
            "CCD overflow - please increase naccdmax beyond %u\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
            naccdmax_in,
          )
        wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.CCD))
        continue

      # geom1 has identity pose in heightfield frame
      geom1 = Geom()
      geom1.pos = wp.vec3(0.0, 0.0, 0.0)
      geom1.rot = wp.identity(n=3, dtype=float)
      geom1.index = -1

      geom1_dataid = geom_dataid[worldid % geom_dataid.shape[0], g1]
      nrow = hfield_nrow[geom1_dataid]
      ncol = hfield_ncol[geom1_dataid]
      size = hfield_size[geom1_dataid]

      nc = ncol - 1
      x_scale = 0.5 * float(nc) / size[0]
      y_scale = 0.5 * float(nrow - 1) / size[1]
      cmin = wp.max(0, int(wp.floor((xmin - total_margin + size[0]) * x_scale)))
      cmax = wp.min(nc, int(wp.ceil((xmax + total_margin + size[0]) * x_scale)))
      rmin = wp.max(0, int(wp.floor((ymin - total_margin + size[1]) * y_scale)))
      rmax = wp.min(nrow - 1, int(wp.ceil((ymax + total_margin + size[1]) * y_scale)))

      if cmin >= cmax:
        continue

      dx = (2.0 * size[0]) / float(nc)
      dy = (2.0 * size[1]) / float(nrow - 1)
      z_thresh = zmin - total_margin

      prism = mat63()
      prism[0, 2] = -size[3]
      prism[1, 2] = -size[3]
      prism[2, 2] = -size[3]

      adr = hfield_adr[geom1_dataid]

      # symmetric half-margin inflation matching MuJoCo mjc_penetration
      geom1.margin = total_margin
      geom2.margin = total_margin

      # use the thread's own scratch row when there are fewer rows than candidates
      row = wp.where(epa_vert_in.shape[0] < naccdmax_in, tid, ccdid)
      epa_vert = epa_vert_in[row]
      epa_vert_index = epa_vert_index_in[row]
      epa_face = epa_face_in[row]
      epa_pr = epa_pr_in[row]
      epa_norm2 = epa_norm2_in[row]
      epa_horizon = epa_horizon_in[row]

      ccd_tol = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]

      hit_head = int(-1)
      hit_tail = int(-1)
      pair_hits = int(0)
      hit_overflow = int(0)

      for r in range(rmin, rmax):
        if hit_overflow > 0:
          break
        y0 = dy * float(r) - size[1]
        y1 = dy * float(r + 1) - size[1]
        x0 = dx * float(cmin) - size[0]
        h00 = hfield_data[adr + r * ncol + cmin] * size[2]
        h10 = hfield_data[adr + (r + 1) * ncol + cmin] * size[2]
        for c in range(cmin, cmax):
          if hit_overflow > 0:
            break
          x1 = dx * float(c + 1) - size[0]
          h01 = hfield_data[adr + r * ncol + c + 1] * size[2]
          h11 = hfield_data[adr + (r + 1) * ncol + c + 1] * size[2]

          for tri in range(2):
            if tri == 0:
              if h10 < z_thresh and h00 < z_thresh and h11 < z_thresh:
                continue
              prism[0, 0] = x0
              prism[0, 1] = y1
              prism[1, 0] = x0
              prism[1, 1] = y0
              prism[2, 0] = x1
              prism[2, 1] = y1
              prism[3] = wp.vec3(x0, y1, h10)
              prism[4] = wp.vec3(x0, y0, h00)
              prism[5] = wp.vec3(x1, y1, h11)
            else:
              if h00 < z_thresh and h01 < z_thresh and h11 < z_thresh:
                continue
              prism[0, 0] = x0
              prism[0, 1] = y0
              prism[1, 0] = x1
              prism[1, 1] = y0
              prism[2, 0] = x1
              prism[2, 1] = y1
              prism[3] = wp.vec3(x0, y0, h00)
              prism[4] = wp.vec3(x1, y0, h01)
              prism[5] = wp.vec3(x1, y1, h11)

            geom1.polyvert = prism
            x_c = (prism[0] + prism[1] + prism[2] + prism[3] + prism[4] + prism[5]) * wp.static(1.0 / 6.0)

            needs_epa, dist, ncontact, w1, w2, gjk_res, g1_tmp, g2_tmp = gjk_phase(
              ccd_tol,
              0.0,
              gjk_iterations,
              geom1,
              geom2,
              geomtype1,
              geomtype2,
              x_c,
              geom2.pos,
              True,
            )
            has_feat = int(0)
            vi0 = int(-1)
            vi1 = int(-1)
            vi2 = int(-1)
            v2_0 = int(-1)
            v2_1 = int(-1)
            v2_2 = int(-1)
            if not needs_epa:
              if ncontact == 0 or dist >= 0.0:
                continue
              if gjk_res.dim > 0:
                has_feat = 1
                i2 = wp.where(gjk_res.dim > 1, 1, 0)
                i3 = wp.where(gjk_res.dim > 2, 2, 0)
                vi0 = gjk_res.simplex_index1[0]
                vi1 = gjk_res.simplex_index1[i2]
                vi2 = gjk_res.simplex_index1[i3]
                if wp.static(
                  use_multiccd
                  and (geomtype2 == GeomType.BOX or geomtype2 == GeomType.MESH or geomtype2 == GeomType.CYLINDER)
                ):
                  v2_0 = gjk_res.simplex_index2[0]
                  v2_1 = gjk_res.simplex_index2[i2]
                  v2_2 = gjk_res.simplex_index2[i3]
            else:
              dist, ncontact, w1, w2, idx = epa_phase(
                ccd_tol,
                epa_iterations,
                gjk_res,
                g1_tmp,
                g2_tmp,
                geomtype1,
                geomtype2,
                epa_vert,
                epa_vert_index,
                epa_face,
                epa_pr,
                epa_norm2,
                epa_horizon,
                wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
                True,
                worldid,
                overflow_out,
              )
              if ncontact == 0 or dist >= 0.0:
                continue
              if idx >= 0:
                has_feat = 1
                face = _get_face_verts(epa_face[idx])
                vi0 = epa_vert_index[2 * face[0]]
                vi1 = epa_vert_index[2 * face[1]]
                vi2 = epa_vert_index[2 * face[2]]
                if wp.static(
                  use_multiccd
                  and (geomtype2 == GeomType.BOX or geomtype2 == GeomType.MESH or geomtype2 == GeomType.CYLINDER)
                ):
                  v2_0 = epa_vert_index[2 * face[0] + 1]
                  v2_1 = epa_vert_index[2 * face[1] + 1]
                  v2_2 = epa_vert_index[2 * face[2] + 1]

            if pair_hits >= _HFIELD_MAX_PAIR_HITS:
              hit_overflow = 2
              break
            h = wp.atomic_add(hf_counts_out, 0, 1)  # kernel_analyzer: ignore[atomic]
            if h >= nhitmax_in:
              hit_overflow = 1
              break
            pair_hits += 1
            hf_hit_prism_out[h] = (r * nc + c) * 2 + tri
            hf_hit_dist_out[h] = dist
            hf_hit_w1_out[h] = w1
            hf_hit_w2_out[h] = w2
            hf_hit_v1_out[h] = has_feat | ((vi0 + 1) << 1) | ((vi1 + 1) << 5) | ((vi2 + 1) << 9)
            if wp.static(
              use_multiccd and (geomtype2 == GeomType.BOX or geomtype2 == GeomType.MESH or geomtype2 == GeomType.CYLINDER)
            ):
              hf_hit_v2_out[h] = wp.vec3i(v2_0, v2_1, v2_2)
            if hit_head < 0:
              hit_head = h
            else:
              hf_hit_next_out[hit_tail] = h
            hit_tail = h

          x0 = x1
          h00 = h01
          h10 = h11

      if hit_overflow > 0:
        if wp.static(bool(warn_overflow & OverflowType.HFIELD)):
          if hit_overflow == 1:
            wp.printf(
              "height field collision hit buffer overflow, number of prism hits > %u - please increase naconmax beyond %u\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.HFIELD (or = 0 for all)\n",
              nhitmax_in,
              nhitmax_in // _HFIELD_HIT_MULT,
            )
          else:
            wp.printf(
              "height field collision overflow, number of prism hits > %u - please adjust resolution:\n"
              "decrease the number of hfield rows/cols or modify size of colliding geom\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.HFIELD (or = 0 for all)\n",
              _HFIELD_MAX_PAIR_HITS,
            )
        wp.atomic_or(overflow_out, worldid, OverflowType.HFIELD)

      if hit_head >= 0:
        q = wp.atomic_add(hf_counts_out, 1, 1)  # kernel_analyzer: ignore[atomic]
        if q < naccdmax_in:
          hf_hit_next_out[hit_tail] = -1
          hf_pair_cid_out[q] = collisionid
          hf_pair_head_out[q] = hit_head

  return ccd_hfield_scan_kernel


@cache_kernel
def ccd_hfield_resolve_kernel_builder(
  geomtype1: int,
  geomtype2: int,
  use_multiccd: bool,
  warn_overflow: int,
  block_dim: int,
):
  """Stage 2 heightfield kernel: classify, project, multicontact, dedup, and emit contacts."""

  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=block_dim if block_dim > 256 else None,
  )
  def ccd_hfield_resolve_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polynormal: wp.array[wp.vec3],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    hfield_size: wp.array[wp.vec4],
    hfield_nrow: wp.array[int],
    hfield_ncol: wp.array[int],
    hfield_adr: wp.array[int],
    hfield_data: wp.array[float],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    hf_counts_in: wp.array[int],
    hf_hit_next_in: wp.array[int],
    hf_hit_prism_in: wp.array[int],
    hf_hit_dist_in: wp.array[float],
    hf_hit_w1_in: wp.array[wp.vec3],
    hf_hit_w2_in: wp.array[wp.vec3],
    hf_hit_v1_in: wp.array[int],
    hf_hit_v2_in: wp.array[wp.vec3i],
    hf_pair_cid_in: wp.array[int],
    hf_pair_head_in: wp.array[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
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
    overflow_out: wp.array[int],
  ):
    tid = wp.tid()
    nactive = wp.min(hf_counts_in[1], naccdmax_in)
    if tid >= nactive:
      return

    hfield_contact_dist = wp.empty(shape=MJ_MAXCONPAIR, dtype=float)
    hfield_contact_pos = wp.empty(shape=MJ_MAXCONPAIR, dtype=wp.vec3)
    hfield_contact_normal = wp.empty(shape=MJ_MAXCONPAIR, dtype=wp.vec3)
    hfield_contact_prism = wp.empty(shape=MJ_MAXCONPAIR, dtype=int)

    for q in range(tid, nactive, grid_stride_in):
      collisionid = hf_pair_cid_in[q]
      h = hf_pair_head_in[q]

      geoms = collision_pair_in[collisionid]
      g1 = geoms[0]
      g2 = geoms[1]
      worldid = collision_worldid_in[collisionid]
      collision_pairid = collision_pairid_in[collisionid]

      margin, gap = contact_margin_gap(
        geom_margin, geom_gap, pair_margin, pair_gap, geoms, collision_pairid[0], worldid
      )
      total_margin = margin + gap
      margin_prism = 0.5 * total_margin

      hf_pos = geom_xpos_in[worldid, g1]
      hf_mat = quat_to_mat(geom_xquat_in[worldid, g1])
      hf_matT = wp.transpose(hf_mat)

      geom2 = make_gjk_geom(
        geom_dataid,
        geom_size,
        mesh_vertadr,
        mesh_vertnum,
        mesh_graphadr,
        mesh_hullvertadr,
        mesh_extrema,
        mesh_vert,
        mesh_graph,
        mesh_hullblk,
        mesh_hulledge_vert,
        mesh_hulledge_id,
        mesh_polynum,
        mesh_polyadr,
        mesh_polyvertadr,
        mesh_polyvertnum,
        mesh_polyvert,
        mesh_polymapadr,
        mesh_polymapnum,
        mesh_polymap,
        mesh_graphvert,
        geom_xpos_in,
        geom_xquat_in,
        geomtype2,
        g2,
        worldid,
      )
      geom2.pos = hf_matT @ (geom2.pos - hf_pos)
      geom2.rot = hf_matT @ geom2.rot
      geom2.margin = total_margin
      if wp.static(geomtype2 == GeomType.MESH):
        geom2.mesh_polynormal = mesh_polynormal

      geom1 = Geom()
      if wp.static(
        use_multiccd and (geomtype2 == GeomType.BOX or geomtype2 == GeomType.MESH or geomtype2 == GeomType.CYLINDER)
      ):
        geom1.pos = wp.vec3(0.0, 0.0, 0.0)
        geom1.rot = wp.identity(n=3, dtype=float)
        geom1.index = -1
        geom1.margin = total_margin

      geom1_dataid = geom_dataid[worldid % geom_dataid.shape[0], g1]
      nrow = hfield_nrow[geom1_dataid]
      ncol = hfield_ncol[geom1_dataid]
      size = hfield_size[geom1_dataid]
      nc = ncol - 1
      dx = (2.0 * size[0]) / float(nc)
      dy = (2.0 * size[1]) / float(nrow - 1)
      adr = hfield_adr[geom1_dataid]

      rbound_id = worldid % geom_rbound.shape[0]
      dedupe_tol2 = _dedupe_tol2(geom_rbound[rbound_id, g1], geom_rbound[rbound_id, g2])
      ccd_tol = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]

      count = int(0)
      min_id = int(-1)
      has_rej = bool(False)
      noverflow = int(0)

      while h >= 0 and noverflow == 0:
        prism_id = hf_hit_prism_in[h]
        dist = hf_hit_dist_in[h]
        w1 = hf_hit_w1_in[h]
        w2 = hf_hit_w2_in[h]
        v1p = hf_hit_v1_in[h]
        h_next = hf_hit_next_in[h]

        has_feat = (v1p & 1) != 0
        vi0 = ((v1p >> 1) & 15) - 1
        vi1 = ((v1p >> 5) & 15) - 1
        vi2 = ((v1p >> 9) & 15) - 1

        mark = int(0)
        if has_feat:
          if vi0 >= 0:
            mark |= 1 << vi0
          if vi1 >= 0:
            mark |= 1 << vi1
          if vi2 >= 0:
            mark |= 1 << vi2

        cell = prism_id >> 1
        r = cell // nc
        c = cell - r * nc
        tri = prism_id & 1
        prism = _hfield_prism(hfield_data, adr, ncol, size, dx, dy, r, c, tri)

        w1_orig = w1
        w2_orig = w2
        dist_orig = dist

        keep, w1, w2, dist, proj_face, proj_other_vi, tri_n = _hfield_check_and_project(
          hfield_data,
          adr,
          nrow,
          ncol,
          size,
          dx,
          dy,
          prism,
          r,
          c,
          tri,
          mark,
          margin_prism,
          geom2,
          geomtype2,
          w1,
          w2,
          dist,
          ccd_tol,
        )
        if not keep:
          # reuse slot 0 for the rejected-contact fallback while no kept contact exists
          if count == 0:
            rej_dist = dist_orig + total_margin
            if rej_dist < total_margin:
              rej_pos = 0.5 * (w1_orig + w2_orig)
              rej_n = wp.normalize(w1_orig - w2_orig)
              if not has_rej or _contact_less(
                rej_dist, rej_pos, rej_n, hfield_contact_dist[0], hfield_contact_pos[0], hfield_contact_normal[0]
              ):
                has_rej = True
                hfield_contact_dist[0] = rej_dist
                hfield_contact_pos[0] = rej_pos
                hfield_contact_normal[0] = rej_n
          h = h_next
          continue

        # all contacts of a prism share one normal; take it from the deepest contact, where the
        # difference of the witness points loses the least precision
        if wp.static(
          use_multiccd and (geomtype2 == GeomType.BOX or geomtype2 == GeomType.MESH or geomtype2 == GeomType.CYLINDER)
        ):
          geom1.polyvert = prism
          ncon_prism = int(1)
          witness1 = mat43()
          witness2 = mat43()
          dists = wp.vec4()
          witness1[0] = w1
          witness2[0] = w2
          dists[0] = dist

          nface1 = int(0)
          nface2 = int(0)
          feature_index1 = wp.vec3i(-1, -1, -1)
          feature_index2 = wp.vec3i(-1, -1, -1)
          if proj_face >= 0:
            can_multi = proj_face < 2 and proj_other_vi >= 0
            if wp.static(geomtype2 == GeomType.MESH):
              can_multi = can_multi and geom2.mesh_polynum > 0
            if can_multi:
              _nvert, fv = _hfield_face_verts(proj_face)
              nface1 = 3
              feature_index1 = wp.vec3i(fv[0], fv[1], fv[2])
              nface2 = 1
              feature_index2 = wp.vec3i(proj_other_vi, proj_other_vi, proj_other_vi)
          elif has_feat:
            v2 = hf_hit_v2_in[h]
            nface1, feature_index1 = _dedup_feature_indices(vi0, vi1, vi2)
            nface2, feature_index2 = _dedup_feature_indices(v2[0], v2[1], v2[2])
            if wp.static(geomtype2 == GeomType.MESH):
              if geom2.mesh_polynum <= 0:
                nface1 = 0

          if nface1 > 0:
            ncon_prism, witness1, witness2, dists = multicontact_from_features(
              multiccd_polygon_in[tid],
              multiccd_clipped_in[tid],
              multiccd_pnormal_in[tid],
              multiccd_pdist_in[tid],
              multiccd_idx1_in[tid],
              multiccd_idx2_in[tid],
              multiccd_n1_in[tid],
              multiccd_n2_in[tid],
              multiccd_edge_in[tid],
              multiccd_endvert_in[tid],
              multiccd_face1_in[tid],
              multiccd_face2_in[tid],
              nface1,
              feature_index1,
              nface2,
              feature_index2,
              w1,
              w2,
              dist,
              geom1,
              geom2,
              geomtype1,
              geomtype2,
              False,
            )

          best_ci = int(0)
          for ci in range(1, ncon_prism):
            if dists[ci] < dists[best_ci]:
              best_ci = ci
          best_d = dists[best_ci]
          best_diff = witness1[best_ci] - witness2[best_ci]
        else:
          ncon_prism = int(1)
          cw1_0 = w1
          cw2_0 = w2
          cd_0 = dist
          cw1_1 = wp.vec3()
          cw2_1 = wp.vec3()
          cd_1 = float(0.0)

          if wp.static(use_multiccd and geomtype2 == GeomType.CAPSULE):
            hf_face = int(-1)
            if proj_face >= 0:
              hf_face = wp.where(proj_face < 2, proj_face, -1)
            elif has_feat:
              all_top = vi0 >= 3 and vi0 <= 5 and vi1 >= 3 and vi1 <= 5 and vi2 >= 3 and vi2 <= 5
              all_bot = vi0 >= 0 and vi0 <= 2 and vi1 >= 0 and vi1 <= 2 and vi2 >= 0 and vi2 <= 2
              hf_face = wp.where(all_top, 0, wp.where(all_bot, 1, -1))
            ncon_prism, cw1_0, cw2_0, cd_0, cw1_1, cw2_1, cd_1 = hfield_capsule_multicontact(
              prism,
              tri_n,
              hf_face,
              w1,
              w2,
              dist,
              geom2.pos,
              geom2.rot[:, 2],
              geom2.size[0],
              geom2.size[1],
              margin_prism,
              margin_prism,
            )

          best_is_1 = ncon_prism > 1 and cd_1 < cd_0
          best_d = wp.where(best_is_1, cd_1, cd_0)
          best_diff = wp.where(best_is_1, cw1_1 - cw2_1, cw1_0 - cw2_0)

        if best_d + total_margin < total_margin:
          normal_local = wp.normalize(best_diff)
          ci = int(0)
          while ci < ncon_prism:
            if wp.static(
              use_multiccd and (geomtype2 == GeomType.BOX or geomtype2 == GeomType.MESH or geomtype2 == GeomType.CYLINDER)
            ):
              true_dist = dists[ci] + total_margin
              pos_local = 0.5 * (witness1[ci] + witness2[ci])
            else:
              true_dist = wp.where(ci == 0, cd_0, cd_1) + total_margin
              pos_local = 0.5 * (wp.where(ci == 0, cw1_0, cw1_1) + wp.where(ci == 0, cw2_0, cw2_1))

            if true_dist < total_margin:
              # deduplicate coincident contacts across adjacent prisms in hfield-local frame
              is_dup = bool(False)
              for j in range(count):
                diff = hfield_contact_pos[j] - pos_local
                if wp.dot(diff, diff) > dedupe_tol2:
                  continue
                adj = _are_hfield_prisms_adjacent(nc, hfield_contact_prism[j], prism_id)
                cos_tol = wp.where(adj, 1.0 - 1e-2, 1.0 - 1e-4)
                if wp.dot(hfield_contact_normal[j], normal_local) <= cos_tol:
                  continue
                is_dup = True
                if _contact_less(
                  true_dist, pos_local, normal_local, hfield_contact_dist[j], hfield_contact_pos[j], hfield_contact_normal[j]
                ):
                  hfield_contact_dist[j] = true_dist
                  hfield_contact_pos[j] = pos_local
                  hfield_contact_normal[j] = normal_local
                  hfield_contact_prism[j] = prism_id
                  if j == min_id or _contact_less(
                    true_dist,
                    pos_local,
                    normal_local,
                    hfield_contact_dist[min_id],
                    hfield_contact_pos[min_id],
                    hfield_contact_normal[min_id],
                  ):
                    min_id = j
                break
              if not is_dup:
                if count >= MJ_MAXCONPAIR:
                  noverflow = 1
                  break

                # cache contact information in hfield-local frame
                hfield_contact_dist[count] = true_dist
                hfield_contact_pos[count] = pos_local
                hfield_contact_normal[count] = normal_local
                hfield_contact_prism[count] = prism_id

                # contact with minimum distance
                if min_id < 0 or _contact_less(
                  true_dist,
                  pos_local,
                  normal_local,
                  hfield_contact_dist[min_id],
                  hfield_contact_pos[min_id],
                  hfield_contact_normal[min_id],
                ):
                  min_id = count

                count += 1
            ci += 1

        h = h_next

      # warn once per pair rather than once per prism that did not fit
      if noverflow > 0:
        if wp.static(bool(warn_overflow & OverflowType.HFIELD)):
          wp.printf(
            "height field collision overflow, number of collisions >= %u - please adjust resolution: \n"
            "decrease the number of hfield rows/cols or modify size of colliding geom\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.HFIELD (or = 0 for all)\n",
            MJ_MAXCONPAIR,
          )
        wp.atomic_or(overflow_out, worldid, OverflowType.HFIELD)

      # safety net: never drop an entire penetrating pair to zero contacts
      if count == 0 and has_rej:
        min_id = 0
        count = 1

      if count == 0:
        continue

      min_pos = hfield_contact_pos[min_id]
      min_normal = hfield_contact_normal[min_id]

      condim, friction, solref, solreffriction, solimp, adhesion = contact_material_params(
        opt_fricmix,
        opt_solmix,
        geom_condim,
        geom_priority,
        geom_solref,
        geom_solimp,
        geom_friction,
        geom_adhesion,
        pair_dim,
        pair_solref,
        pair_solreffriction,
        pair_solimp,
        pair_adhesion,
        pair_friction,
        geoms,
        collision_pairid[0],
        worldid,
      )

      nsel = int(1)
      id1 = int(-1)
      id2 = int(-1)
      id3 = int(-1)

      if wp.static(True):
        MIN_DIST_TO_NEXT_CONTACT = 1.0e-3

        # contact 1: furthest from minimum distance contact
        dist1 = float(-MJ_MAXVAL)
        for i in range(count):
          if i == min_id:
            continue

          c_pos = hfield_contact_pos[i]
          dist = wp.norm_l2(c_pos - min_pos)

          if dist > dist1:
            id1 = i
            dist1 = dist

        if id1 != -1 and dist1 > MIN_DIST_TO_NEXT_CONTACT:
          nsel = 2
          pos1 = hfield_contact_pos[id1]

          # contact 2: point furthest from min_pos - pos1 line
          dist_min1, dist_min1_norm = normalize_with_norm(wp.cross(min_normal, min_pos - pos1))
          if dist_min1_norm > MJ_MINVAL:
            dist_12 = float(-MJ_MAXVAL)
            for i in range(count):
              if i == min_id or i == id1:
                continue

              c_pos = hfield_contact_pos[i]
              dist = wp.abs(wp.dot(c_pos - min_pos, dist_min1))

              if dist > dist_12:
                id2 = i
                dist_12 = dist

            if id2 != -1 and dist_12 > MIN_DIST_TO_NEXT_CONTACT:
              nsel = 3
              pos2 = hfield_contact_pos[id2]

              # contact 3: point furthest from min_pos - pos2 and pos1 - pos2 lines
              vec_min2, vec_min2_norm = normalize_with_norm(wp.cross(min_normal, min_pos - pos2))
              vec_12, vec_12_norm = normalize_with_norm(wp.cross(min_normal, pos1 - pos2))
              if vec_min2_norm > MJ_MINVAL and vec_12_norm > MJ_MINVAL:
                dist3 = float(-MJ_MAXVAL)
                for i in range(count):
                  if i == min_id or i == id1 or i == id2:
                    continue

                  c_pos = hfield_contact_pos[i]
                  dist = wp.abs(wp.dot(c_pos - min_pos, vec_min2)) + wp.abs(wp.dot(pos1 - c_pos, vec_12))

                  if dist > dist3:
                    id3 = i
                    dist3 = dist

                if id3 != -1 and dist3 > MIN_DIST_TO_NEXT_CONTACT:
                  nsel = 4

      # emit contacts 0..nsel-1 in world frame
      wi = int(0)
      while wi < nsel:
        cid = wp.where(wi == 0, min_id, wp.where(wi == 1, id1, wp.where(wi == 2, id2, id3)))
        c_pos = hfield_contact_pos[cid]
        c_norm = hfield_contact_normal[cid]
        write_contact(
          naconmax_in,
          wi,
          hfield_contact_dist[cid],
          hf_mat @ c_pos + hf_pos,
          make_frame(hf_mat @ c_norm),
          margin,
          gap,
          condim,
          friction,
          solref,
          solreffriction,
          solimp,
          adhesion,
          geoms,
          collision_pairid,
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
        wi += 1

  return ccd_hfield_resolve_kernel


_CCD_OVERSUBSCRIBE_WAVES = 2
_CCD_MIN_BLOCKS = 8
_PACK_BLOCK_DIM = 256
_PACK_MIN_CONVEX_PAIRS = 64
_SPLIT_MIN_NCONMAX = 128
_PAIR_TYPE_COUNT = len(GeomType) * (len(GeomType) + 1) // 2


def _pair_uses_multiccd(geomtype1: int, geomtype2: int, use_multiccd: bool) -> bool:
  has_face1 = geomtype1 in (GeomType.BOX, GeomType.MESH, GeomType.CYLINDER)
  has_face2 = geomtype2 in (GeomType.BOX, GeomType.MESH, GeomType.CYLINDER)
  has_edge1 = geomtype1 == GeomType.CAPSULE
  has_edge2 = geomtype2 == GeomType.CAPSULE
  return (geomtype1 == GeomType.BOX and geomtype2 == GeomType.BOX) or (
    use_multiccd and ((has_face1 and has_face2) or (has_edge1 and has_face2) or (has_face1 and has_edge2))
  )


def _ccd_mode(m: Model, d: Data, convex_types: tuple[tuple[int, int, int], ...]) -> Tuple[bool, bool]:
  """Returns (use_packed, use_split) for non-heightfield convex CCD."""
  total_pairs = sum(int(m.geom_pair_type_count[b]) for _, _, b in convex_types)
  use_packed = len(convex_types) > 1 and total_pairs >= _PACK_MIN_CONVEX_PAIRS
  use_split = total_pairs >= _PACK_MIN_CONVEX_PAIRS and (d.naconmax // max(1, d.nworld)) >= _SPLIT_MIN_NCONMAX
  return use_packed, use_split


def should_use_mesh_extrema(hullvert_p75: int, hullvert_max: int, is_cuda: bool, arch: int) -> bool:
  """Returns whether to enable compile-time mesh_extrema seeding in CCD kernels.

  Seeding reduces hill-climbing iterations across all hull sizes, but on CUDA sm < 100
  it adds local-memory spill inside the register-capped CCD kernel (~200 B/thread for
  MESH-MESH), regressing small-hull models. On sm >= 100 the local stack delta is zero
  and seeding wins down to 16-vertex hulls; CPU has no register-spill penalty.
  """
  if hullvert_max <= 0:
    return False
  if not is_cuda:
    return True
  if arch >= 100:
    return hullvert_max >= 16
  return hullvert_p75 >= 32


@cache_kernel
def _ccd_overflow_reporter(warn: bool):
  """Build a CCD overflow reporter with compile-time warning elimination."""

  @wp.func
  def report_ccd_overflow(
    # Data in:
    naccdmax_in: int,
    # In:
    worldid: int,
    # Data out:
    overflow_out: wp.array[int],
  ):
    if wp.static(warn):
      wp.printf(
        "CCD overflow - please increase naccdmax beyond %u\n"
        "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
        naccdmax_in,
      )
    wp.atomic_or(overflow_out, worldid, OverflowType.CCD)

  return report_ccd_overflow


@wp.func
def _emit_ccd_contacts(
  # Model:
  opt_fricmix: int,
  opt_solmix: int,
  geom_condim: wp.array[int],
  geom_priority: wp.array[int],
  geom_solref: wp.array2d[wp.vec2],
  geom_solimp: wp.array2d[vec5],
  geom_friction: wp.array2d[wp.vec3],
  geom_adhesion: wp.array2d[float],
  pair_dim: wp.array[int],
  pair_solref: wp.array2d[wp.vec2],
  pair_solreffriction: wp.array2d[wp.vec2],
  pair_solimp: wp.array2d[vec5],
  pair_adhesion: wp.array2d[float],
  pair_friction: wp.array2d[vec5],
  # Data in:
  naconmax_in: int,
  # In:
  ncon: int,
  dist: float,
  dists: wp.vec4,
  witness1: mat43,
  witness2: mat43,
  origin: wp.vec3,
  margin: float,
  gap: float,
  geoms: wp.vec2i,
  pairid: wp.vec2i,
  worldid: int,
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
):
  condim, friction, solref, solreffriction, solimp, adhesion = contact_material_params(
    opt_fricmix,
    opt_solmix,
    geom_condim,
    geom_priority,
    geom_solref,
    geom_solimp,
    geom_friction,
    geom_adhesion,
    pair_dim,
    pair_solref,
    pair_solreffriction,
    pair_solimp,
    pair_adhesion,
    pair_friction,
    geoms,
    pairid[0],
    worldid,
  )

  # When shapes overlap (inflated dist <= 0), witness1 has crossed past witness2, so
  # witness1 - witness2 points from geom[0] to geom[1]. When shapes are separated in
  # the gap band (inflated dist > 0), witness1 is on geom[0] and witness2 is on
  # geom[1], so witness2 - witness1 points from geom[0] to geom[1].
  if dist <= 0.0:
    frame = make_frame(witness1[0] - witness2[0])
  else:
    frame = make_frame(witness2[0] - witness1[0])

  for i in range(ncon):
    write_contact(
      naconmax_in,
      i,
      dists[i] + margin,
      0.5 * (witness1[i] + witness2[i]) + origin,
      frame,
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


# 1-stage convex CCD


@cache_kernel
def _ccd_contact_evaluator(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  epa_iterations: int,
  use_multiccd: bool,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Build the contact evaluator for one convex geom type pair."""
  bucket = upper_trid_index(len(GeomType), geomtype1, geomtype2)
  report_ccd_overflow = _ccd_overflow_reporter(bool(warn_overflow & OverflowType.CCD))

  @wp.func
  def eval_ccd_write_contact(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_friction: wp.array2d[wp.vec3],
    geom_adhesion: wp.array2d[float],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    # Data in:
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    geom1: Geom,
    geom2: Geom,
    geoms: wp.vec2i,
    worldid: int,
    nccd_in: wp.array[int],
    margin: float,
    gap: float,
    pairid: wp.vec2i,
    tid: int,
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
    overflow_out: wp.array[int],
  ):
    geom1.margin = margin
    geom2.margin = margin
    tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]
    is_collision_sensor = pairid[1] >= 0
    if is_collision_sensor:
      cutoff = 1.0e32
    else:
      cutoff = gap
    # Shift origin to geom1 position for translation invariance with numerical precision.
    origin = geom1.pos
    geom1.pos = wp.vec3(0.0)
    geom2.pos = geom2.pos - origin
    needs_epa, dist, ncollision, w1, w2, gjk_result, geom1, geom2 = gjk_phase(
      tolerance,
      cutoff,
      gjk_iterations,
      geom1,
      geom2,
      wp.static(geomtype1),
      wp.static(geomtype2),
      geom1.pos,
      geom2.pos,
      wp.static(bool(enable_extrema)),
    )

    row = int(-1)
    multiccd_idx = int(-1)

    if needs_epa:
      ccdid = wp.atomic_add(nccd_in, wp.static(bucket), 1)  # kernel_analyzer: ignore[atomic]
      if ccdid >= naccdmax_in:
        report_ccd_overflow(naccdmax_in, worldid, overflow_out)
        return
      # the thread's own scratch row when there are fewer rows than candidates
      row = wp.where(epa_vert_in.shape[0] < naccdmax_in, tid, ccdid)
      dist, ncollision, w1, w2, multiccd_idx = epa_phase(
        tolerance,
        epa_iterations,
        gjk_result,
        geom1,
        geom2,
        wp.static(geomtype1),
        wp.static(geomtype2),
        epa_vert_in[row],
        epa_vert_index_in[row],
        epa_face_in[row],
        epa_pr_in[row],
        epa_norm2_in[row],
        epa_horizon_in[row],
        wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
        wp.static(bool(enable_extrema)),
        worldid,
        overflow_out,
      )

    if ncollision == 0 or (dist >= gap and not is_collision_sensor):
      return

    # CCD operates on margin-inflated shapes (support() inflates each geom by
    # 0.5 * margin).  The returned dist is therefore relative to the inflated
    # geometry.  Correct back to the true surface-to-surface distance so that
    # the constraint pipeline (pos = dist - includemargin) works consistently
    # with the primitive narrowphase, which reports un-inflated distances.
    witness1 = mat43()
    witness2 = mat43()
    dists = wp.vec4()
    witness1[0] = w1
    witness2[0] = w2
    dists[0] = dist

    if wp.static(_pair_uses_multiccd(geomtype1, geomtype2, use_multiccd)):
      if not needs_epa and dist < 0.0 and gjk_result.dim > 0:
        ccdid = wp.atomic_add(nccd_in, wp.static(bucket), 1)  # kernel_analyzer: ignore[atomic]
        if ccdid >= naccdmax_in:
          report_ccd_overflow(naccdmax_in, worldid, overflow_out)
          return
        row = wp.where(epa_vert_in.shape[0] < naccdmax_in, tid, ccdid)
        multiccd_idx = _gjk_simplex_to_epa(gjk_result, epa_vert_in[row], epa_vert_index_in[row], epa_face_in[row])

      if wp.static(geomtype1 == GeomType.MESH):
        # verify that geom1 mesh data is present for multicontact
        if geom1.mesh_polynum <= 0 or geom1.mesh_polyadr < 0:
          multiccd_idx = -1

      if wp.static(geomtype2 == GeomType.MESH):
        # verify that geom2 mesh data is present for multicontact
        if geom2.mesh_polynum <= 0 or geom2.mesh_polyadr < 0:
          multiccd_idx = -1

      if multiccd_idx > -1:
        ncollision, witness1, witness2, dists = multicontact(
          multiccd_polygon_in[row],
          multiccd_clipped_in[row],
          multiccd_pnormal_in[row],
          multiccd_pdist_in[row],
          multiccd_idx1_in[row],
          multiccd_idx2_in[row],
          multiccd_n1_in[row],
          multiccd_n2_in[row],
          multiccd_edge_in[row],
          multiccd_endvert_in[row],
          multiccd_face1_in[row],
          multiccd_face2_in[row],
          epa_vert_index_in[row],
          epa_face_in[row, multiccd_idx],
          w1,
          w2,
          dists[0],
          geom1,
          geom2,
          wp.static(geomtype1),
          wp.static(geomtype2),
        )

    _emit_ccd_contacts(
      opt_fricmix,
      opt_solmix,
      geom_condim,
      geom_priority,
      geom_solref,
      geom_solimp,
      geom_friction,
      geom_adhesion,
      pair_dim,
      pair_solref,
      pair_solreffriction,
      pair_solimp,
      pair_adhesion,
      pair_friction,
      naconmax_in,
      ncollision,
      dist,
      dists,
      witness1,
      witness2,
      origin,
      margin,
      gap,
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

  return eval_ccd_write_contact


@cache_kernel
def ccd_kernel_builder(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  epa_iterations: int,
  use_multiccd: bool,
  block_dim: int,
  warn_overflow: int,
  packed: bool,
  enable_extrema: bool = True,
):
  """Kernel builder for non-heightfield CCD collisions (no hfield args)."""
  bucket = upper_trid_index(len(GeomType), geomtype1, geomtype2)
  evaluator = _ccd_contact_evaluator(
    geomtype1,
    geomtype2,
    gjk_iterations,
    epa_iterations,
    use_multiccd,
    warn_overflow,
    enable_extrema and (geomtype1 == GeomType.MESH or geomtype2 == GeomType.MESH),
  )

  # Compile occupancy queries and launches with the same block dimension.
  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=(block_dim, _CCD_MIN_BLOCKS),
  )
  def ccd_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polynormal: wp.array[wp.vec3],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    nccd_in: wp.array[int],
    packed_candidate_indices_in: wp.array[int],
    bucket_offsets_in: wp.array[int],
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
    # Data out:
    overflow_out: wp.array[int],
  ):
    tid = wp.tid()
    start = tid
    stop = int(0)
    if wp.static(packed):
      start = bucket_offsets_in[wp.static(bucket)] + tid
      stop = bucket_offsets_in[wp.static(bucket + 1)]
    else:
      stop = wp.min(ncollision_in[0], naconmax_in)

    for work_index in range(start, stop, grid_stride_in):
      collisionid = work_index
      if wp.static(packed):
        collisionid = packed_candidate_indices_in[work_index]

      geoms = collision_pair_in[collisionid]
      if wp.static(not packed):
        if geom_type[geoms[0]] != wp.static(geomtype1) or geom_type[geoms[1]] != wp.static(geomtype2):
          continue

      worldid = collision_worldid_in[collisionid]
      pairid = collision_pairid_in[collisionid]
      margin, gap = contact_margin_gap(
        geom_margin,
        geom_gap,
        pair_margin,
        pair_gap,
        geoms,
        pairid[0],
        worldid,
      )

      geom1, geom2 = geom_collision_pair_from_types(
        geom_dataid,
        geom_size,
        mesh_vertadr,
        mesh_vertnum,
        mesh_graphadr,
        mesh_hullvertadr,
        mesh_extrema,
        mesh_vert,
        mesh_graph,
        mesh_hullblk,
        mesh_hulledge_vert,
        mesh_hulledge_id,
        mesh_polynum,
        mesh_polyadr,
        mesh_polynormal,
        mesh_polyvertadr,
        mesh_polyvertnum,
        mesh_polyvert,
        mesh_polymapadr,
        mesh_polymapnum,
        mesh_polymap,
        mesh_graphvert,
        geom_xpos_in,
        geom_xquat_in,
        wp.static(geomtype1),
        wp.static(geomtype2),
        geoms,
        worldid,
      )

      evaluator(
        opt_ccd_tolerance,
        opt_fricmix,
        opt_solmix,
        geom_condim,
        geom_priority,
        geom_solref,
        geom_solimp,
        geom_friction,
        geom_adhesion,
        pair_dim,
        pair_solref,
        pair_solreffriction,
        pair_solimp,
        pair_adhesion,
        pair_friction,
        naconmax_in,
        naccdmax_in,
        epa_vert_in,
        epa_vert_index_in,
        epa_face_in,
        epa_pr_in,
        epa_norm2_in,
        epa_horizon_in,
        multiccd_polygon_in,
        multiccd_clipped_in,
        multiccd_pnormal_in,
        multiccd_pdist_in,
        multiccd_idx1_in,
        multiccd_idx2_in,
        multiccd_n1_in,
        multiccd_n2_in,
        multiccd_edge_in,
        multiccd_endvert_in,
        multiccd_face1_in,
        multiccd_face2_in,
        geom1,
        geom2,
        geoms,
        worldid,
        nccd_in,
        margin,
        gap,
        pairid,
        tid,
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
        overflow_out,
      )

  return ccd_kernel


# 2-stage split convex CCD (GJK -> EPA/MultiCCD)


@cache_kernel
def _gjk_pair_evaluator(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  pair_multiccd: bool,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Build the Stage 1 GJK evaluator for one convex geom type pair."""
  bucket = upper_trid_index(len(GeomType), geomtype1, geomtype2)
  report_ccd_overflow = _ccd_overflow_reporter(bool(warn_overflow & OverflowType.CCD))

  @wp.func
  def eval_gjk_pair(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_adhesion: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    collisionid: int,
    geoms: wp.vec2i,
    worldid: int,
    pairid: wp.vec2i,
    margin: float,
    gap: float,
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
    overflow_out: wp.array[int],
    # Out:
    nepa_out: wp.array[int],
    epa_collisionid_out: wp.array[int],
    epa_meta_out: wp.array[wp.vec4i],
    epa_dist_out: wp.array[float],
    epa_x1_out: wp.array[wp.vec3],
    epa_x2_out: wp.array[wp.vec3],
    epa_simplex1_out: wp.array2d[wp.vec3],
    epa_simplex2_out: wp.array2d[wp.vec3],
    epa_simplex_index1_out: wp.array[wp.vec4i],
    epa_simplex_index2_out: wp.array[wp.vec4i],
  ):
    geom1 = make_gjk_geom(
      geom_dataid,
      geom_size,
      mesh_vertadr,
      mesh_vertnum,
      mesh_graphadr,
      mesh_hullvertadr,
      mesh_extrema,
      mesh_vert,
      mesh_graph,
      mesh_hullblk,
      mesh_hulledge_vert,
      mesh_hulledge_id,
      mesh_polynum,
      mesh_polyadr,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      mesh_polymapadr,
      mesh_polymapnum,
      mesh_polymap,
      mesh_graphvert,
      geom_xpos_in,
      geom_xquat_in,
      wp.static(geomtype1),
      geoms[0],
      worldid,
    )
    geom2 = make_gjk_geom(
      geom_dataid,
      geom_size,
      mesh_vertadr,
      mesh_vertnum,
      mesh_graphadr,
      mesh_hullvertadr,
      mesh_extrema,
      mesh_vert,
      mesh_graph,
      mesh_hullblk,
      mesh_hulledge_vert,
      mesh_hulledge_id,
      mesh_polynum,
      mesh_polyadr,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      mesh_polymapadr,
      mesh_polymapnum,
      mesh_polymap,
      mesh_graphvert,
      geom_xpos_in,
      geom_xquat_in,
      wp.static(geomtype2),
      geoms[1],
      worldid,
    )
    geom1.margin = margin
    geom2.margin = margin
    tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]
    is_collision_sensor = pairid[1] >= 0
    if is_collision_sensor:
      cutoff = 1.0e32
    else:
      cutoff = gap

    origin = geom1.pos
    geom1.pos = wp.vec3(0.0)
    geom2.pos = geom2.pos - origin
    needs_epa, dist, ncollision, w1, w2, gjk_result, geom1, geom2 = gjk_phase(
      tolerance,
      cutoff,
      gjk_iterations,
      geom1,
      geom2,
      wp.static(geomtype1),
      wp.static(geomtype2),
      geom1.pos,
      geom2.pos,
      wp.static(bool(enable_extrema)),
    )

    needs_stage2 = needs_epa
    if wp.static(pair_multiccd):
      if not needs_epa and (dist < gap or is_collision_sensor) and dist < 0.0 and gjk_result.dim > 0:
        has_poly = True
        if wp.static(geomtype1 == GeomType.MESH):
          if geom1.mesh_polynum <= 0 or geom1.mesh_polyadr < 0:
            has_poly = False
        if wp.static(geomtype2 == GeomType.MESH):
          if geom2.mesh_polynum <= 0 or geom2.mesh_polyadr < 0:
            has_poly = False
        if has_poly:
          needs_stage2 = True

    if needs_stage2:
      qid = wp.atomic_add(nepa_out, wp.static(bucket), 1)  # kernel_analyzer: ignore[atomic]
      if qid >= naccdmax_in:
        report_ccd_overflow(naccdmax_in, worldid, overflow_out)
      else:
        # Keep packed GJKResult fields mirrored with eval_epa_pair unpack.
        epa_collisionid_out[qid] = collisionid
        epa_meta_out[qid] = wp.vec4i(int(needs_epa), gjk_result.dim, geom1.index, geom2.index)
        epa_dist_out[qid] = dist
        epa_x1_out[qid] = w1
        epa_x2_out[qid] = w2
        for k in range(gjk_result.dim):
          epa_simplex1_out[k, qid] = gjk_result.simplex1[k]
          epa_simplex2_out[k, qid] = gjk_result.simplex2[k]
        epa_simplex_index1_out[qid] = gjk_result.simplex_index1
        epa_simplex_index2_out[qid] = gjk_result.simplex_index2
      return

    if ncollision == 0 or (dist >= gap and not is_collision_sensor):
      return

    condim, friction, solref, solreffriction, solimp, adhesion = contact_material_params(
      opt_fricmix,
      opt_solmix,
      geom_condim,
      geom_priority,
      geom_solref,
      geom_solimp,
      geom_friction,
      geom_adhesion,
      pair_dim,
      pair_solref,
      pair_solreffriction,
      pair_solimp,
      pair_adhesion,
      pair_friction,
      geoms,
      pairid[0],
      worldid,
    )

    if dist <= 0.0:
      frame = make_frame(w1 - w2)
    else:
      frame = make_frame(w2 - w1)

    write_contact(
      naconmax_in,
      0,
      dist + margin,
      0.5 * (w1 + w2) + origin,
      frame,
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

  return eval_gjk_pair


@cache_kernel
def _gjk_kernel_builder(
  geomtype1: int,
  geomtype2: int,
  gjk_iterations: int,
  pair_multiccd: bool,
  block_dim: int,
  warn_overflow: int,
  packed: bool,
  enable_extrema: bool = True,
):
  """Stage 1 kernel builder: GJK-only + shallow contact write + SoA queue compaction."""
  bucket = upper_trid_index(len(GeomType), geomtype1, geomtype2)
  evaluator = _gjk_pair_evaluator(
    geomtype1,
    geomtype2,
    gjk_iterations,
    pair_multiccd,
    warn_overflow,
    enable_extrema,
  )

  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=(block_dim, _CCD_MIN_BLOCKS),
  )
  def gjk_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    packed_candidate_indices_in: wp.array[int],
    bucket_offsets_in: wp.array[int],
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
    overflow_out: wp.array[int],
    # Out:
    nepa_out: wp.array[int],
    epa_collisionid_out: wp.array[int],
    epa_meta_out: wp.array[wp.vec4i],
    epa_dist_out: wp.array[float],
    epa_x1_out: wp.array[wp.vec3],
    epa_x2_out: wp.array[wp.vec3],
    epa_simplex1_out: wp.array2d[wp.vec3],
    epa_simplex2_out: wp.array2d[wp.vec3],
    epa_simplex_index1_out: wp.array[wp.vec4i],
    epa_simplex_index2_out: wp.array[wp.vec4i],
  ):
    tid = wp.tid()
    start = tid
    stop = int(0)
    if wp.static(packed):
      start = bucket_offsets_in[wp.static(bucket)] + tid
      stop = bucket_offsets_in[wp.static(bucket + 1)]
    else:
      stop = wp.min(ncollision_in[0], naconmax_in)

    for work_index in range(start, stop, grid_stride_in):
      collisionid = work_index
      if wp.static(packed):
        collisionid = packed_candidate_indices_in[work_index]

      geoms = collision_pair_in[collisionid]
      if wp.static(not packed):
        if geom_type[geoms[0]] != wp.static(geomtype1) or geom_type[geoms[1]] != wp.static(geomtype2):
          continue

      worldid = collision_worldid_in[collisionid]
      pairid = collision_pairid_in[collisionid]
      margin, gap = contact_margin_gap(
        geom_margin,
        geom_gap,
        pair_margin,
        pair_gap,
        geoms,
        pairid[0],
        worldid,
      )

      evaluator(
        opt_ccd_tolerance,
        opt_fricmix,
        opt_solmix,
        geom_condim,
        geom_dataid,
        geom_priority,
        geom_solref,
        geom_solimp,
        geom_size,
        geom_friction,
        geom_adhesion,
        mesh_vertadr,
        mesh_vertnum,
        mesh_graphadr,
        mesh_hullvertadr,
        mesh_extrema,
        mesh_vert,
        mesh_graph,
        mesh_hullblk,
        mesh_hulledge_vert,
        mesh_hulledge_id,
        mesh_polynum,
        mesh_polyadr,
        mesh_polyvertadr,
        mesh_polyvertnum,
        mesh_polyvert,
        mesh_polymapadr,
        mesh_polymapnum,
        mesh_polymap,
        pair_dim,
        pair_solref,
        pair_solreffriction,
        pair_solimp,
        pair_adhesion,
        pair_friction,
        mesh_graphvert,
        geom_xpos_in,
        geom_xquat_in,
        naconmax_in,
        naccdmax_in,
        collisionid,
        geoms,
        worldid,
        pairid,
        margin,
        gap,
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
        overflow_out,
        nepa_out,
        epa_collisionid_out,
        epa_meta_out,
        epa_dist_out,
        epa_x1_out,
        epa_x2_out,
        epa_simplex1_out,
        epa_simplex2_out,
        epa_simplex_index1_out,
        epa_simplex_index2_out,
      )

  return gjk_kernel


@cache_kernel
def _epa_pair_evaluator(
  geomtype1: int,
  geomtype2: int,
  epa_iterations: int,
  pair_multiccd: bool,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Build the Stage 2 EPA + MultiCCD evaluator for one convex geom type pair."""

  @wp.func
  def eval_epa_pair(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polynormal: wp.array[wp.vec3],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    # In:
    slot: int,
    qid: int,
    collisionid: int,
    meta: wp.vec4i,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    epa_dist_in: wp.array[float],
    epa_x1_in: wp.array[wp.vec3],
    epa_x2_in: wp.array[wp.vec3],
    epa_simplex1_in: wp.array2d[wp.vec3],
    epa_simplex2_in: wp.array2d[wp.vec3],
    epa_simplex_index1_in: wp.array[wp.vec4i],
    epa_simplex_index2_in: wp.array[wp.vec4i],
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
    overflow_out: wp.array[int],
  ):
    # Keep unpacked GJKResult fields mirrored with eval_gjk_pair pack.
    needs_epa = meta[0] != 0
    gjk_result = GJKResult()
    gjk_result.separated = False
    gjk_result.dist = epa_dist_in[qid]
    gjk_result.x1 = epa_x1_in[qid]
    gjk_result.x2 = epa_x2_in[qid]
    gjk_result.dim = meta[1]
    gjk_result.index1 = meta[2]
    gjk_result.index2 = meta[3]
    for k in range(gjk_result.dim):
      s1 = epa_simplex1_in[k, qid]
      s2 = epa_simplex2_in[k, qid]
      gjk_result.simplex1[k] = s1
      gjk_result.simplex2[k] = s2
      gjk_result.simplex[k] = s1 - s2
    gjk_result.simplex_index1 = epa_simplex_index1_in[qid]
    gjk_result.simplex_index2 = epa_simplex_index2_in[qid]

    geoms = collision_pair_in[collisionid]
    worldid = collision_worldid_in[collisionid]
    pairid = collision_pairid_in[collisionid]
    margin, gap = contact_margin_gap(
      geom_margin,
      geom_gap,
      pair_margin,
      pair_gap,
      geoms,
      pairid[0],
      worldid,
    )
    tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]
    is_collision_sensor = pairid[1] >= 0

    geom1, geom2 = geom_collision_pair_from_types(
      geom_dataid,
      geom_size,
      mesh_vertadr,
      mesh_vertnum,
      mesh_graphadr,
      mesh_hullvertadr,
      mesh_extrema,
      mesh_vert,
      mesh_graph,
      mesh_hullblk,
      mesh_hulledge_vert,
      mesh_hulledge_id,
      mesh_polynum,
      mesh_polyadr,
      mesh_polynormal,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      mesh_polymapadr,
      mesh_polymapnum,
      mesh_polymap,
      mesh_graphvert,
      geom_xpos_in,
      geom_xquat_in,
      wp.static(geomtype1),
      wp.static(geomtype2),
      geoms,
      worldid,
    )
    geom1.margin = margin
    geom2.margin = margin
    geom1.index = gjk_result.index1
    geom2.index = gjk_result.index2
    origin = geom1.pos
    geom1.pos = wp.vec3(0.0)
    geom2.pos = geom2.pos - origin

    dist = gjk_result.dist
    ncollision = int(1)
    w1 = gjk_result.x1
    w2 = gjk_result.x2
    multiccd_idx = int(-1)
    run_epa = True
    # Keep wp.static(pair_multiccd) as a sole top-level condition so Warp drops
    # _gjk_simplex_to_epa and multicontact from non-multiccd specializations.
    if wp.static(pair_multiccd):
      run_epa = needs_epa
      if not needs_epa:
        multiccd_idx = _gjk_simplex_to_epa(gjk_result, epa_vert_in[slot], epa_vert_index_in[slot], epa_face_in[slot])
    if run_epa:
      dist, ncollision, w1, w2, multiccd_idx = epa_phase(
        tolerance,
        epa_iterations,
        gjk_result,
        geom1,
        geom2,
        wp.static(geomtype1),
        wp.static(geomtype2),
        epa_vert_in[slot],
        epa_vert_index_in[slot],
        epa_face_in[slot],
        epa_pr_in[slot],
        epa_norm2_in[slot],
        epa_horizon_in[slot],
        wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
        wp.static(bool(enable_extrema)),
        worldid,
        overflow_out,
      )

    if (dist >= gap and not is_collision_sensor) or ncollision == 0:
      return

    witness1 = mat43()
    witness2 = mat43()
    dists = wp.vec4()
    witness1[0] = w1
    witness2[0] = w2
    dists[0] = dist
    if wp.static(pair_multiccd):
      if wp.static(geomtype1 == GeomType.MESH):
        if geom1.mesh_polynum <= 0 or geom1.mesh_polyadr < 0:
          multiccd_idx = -1
      if wp.static(geomtype2 == GeomType.MESH):
        if geom2.mesh_polynum <= 0 or geom2.mesh_polyadr < 0:
          multiccd_idx = -1
      if multiccd_idx > -1:
        ncollision, witness1, witness2, dists = multicontact(
          multiccd_polygon_in[slot],
          multiccd_clipped_in[slot],
          multiccd_pnormal_in[slot],
          multiccd_pdist_in[slot],
          multiccd_idx1_in[slot],
          multiccd_idx2_in[slot],
          multiccd_n1_in[slot],
          multiccd_n2_in[slot],
          multiccd_edge_in[slot],
          multiccd_endvert_in[slot],
          multiccd_face1_in[slot],
          multiccd_face2_in[slot],
          epa_vert_index_in[slot],
          epa_face_in[slot, multiccd_idx],
          w1,
          w2,
          dists[0],
          geom1,
          geom2,
          wp.static(geomtype1),
          wp.static(geomtype2),
        )

    _emit_ccd_contacts(
      opt_fricmix,
      opt_solmix,
      geom_condim,
      geom_priority,
      geom_solref,
      geom_solimp,
      geom_friction,
      geom_adhesion,
      pair_dim,
      pair_solref,
      pair_solreffriction,
      pair_solimp,
      pair_adhesion,
      pair_friction,
      naconmax_in,
      ncollision,
      dist,
      dists,
      witness1,
      witness2,
      origin,
      margin,
      gap,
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

  return eval_epa_pair


@cache_kernel
def _epa_kernel_builder(
  geomtype1: int,
  geomtype2: int,
  epa_iterations: int,
  pair_multiccd: bool,
  block_dim: int,
  warn_overflow: int,
  enable_extrema: bool = True,
):
  """Stage 2 kernel builder: Compacted EPA + MultiCCD with per-thread scratch reuse."""
  bucket = upper_trid_index(len(GeomType), geomtype1, geomtype2)
  evaluator = _epa_pair_evaluator(
    geomtype1,
    geomtype2,
    epa_iterations,
    pair_multiccd,
    warn_overflow,
    enable_extrema,
  )

  @wp.kernel(
    module="unique",
    module_options={"block_dim": block_dim},
    enable_backward=False,
    grid_stride=False,
    launch_bounds=(block_dim, _CCD_MIN_BLOCKS),
  )
  def epa_kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_fricmix: int,
    opt_solmix: int,
    geom_condim: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    mesh_vertadr: wp.array[int],
    mesh_vertnum: wp.array[int],
    mesh_graphadr: wp.array[int],
    mesh_hullvertadr: wp.array[int],
    mesh_extrema: wp.array2d[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_graph: wp.array[int],
    mesh_hullblk: wp.array[wp.vec2i],
    mesh_hulledge_vert: wp.array[vec12],
    mesh_hulledge_id: wp.array[wp.vec4i],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polynormal: wp.array[wp.vec3],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    mesh_polymapadr: wp.array[int],
    mesh_polymapnum: wp.array[int],
    mesh_polymap: wp.array[int],
    pair_dim: wp.array[int],
    pair_solref: wp.array2d[wp.vec2],
    pair_solreffriction: wp.array2d[wp.vec2],
    pair_solimp: wp.array2d[vec5],
    pair_margin: wp.array2d[float],
    pair_gap: wp.array2d[float],
    pair_adhesion: wp.array2d[float],
    pair_friction: wp.array2d[vec5],
    mesh_graphvert: wp.array[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    naccdmax_in: int,
    # In:
    grid_stride_in: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_pairid_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    epa_vert_in: wp.array2d[wp.vec3],
    epa_vert_index_in: wp.array2d[int],
    epa_face_in: wp.array2d[int],
    epa_pr_in: wp.array2d[wp.vec3],
    epa_norm2_in: wp.array2d[float],
    epa_horizon_in: wp.array2d[int],
    multiccd_polygon_in: wp.array2d[wp.vec3],
    multiccd_clipped_in: wp.array2d[wp.vec3],
    multiccd_pnormal_in: wp.array2d[wp.vec3],
    multiccd_pdist_in: wp.array2d[float],
    multiccd_idx1_in: wp.array2d[int],
    multiccd_idx2_in: wp.array2d[int],
    multiccd_n1_in: wp.array2d[wp.vec3],
    multiccd_n2_in: wp.array2d[wp.vec3],
    multiccd_edge_in: wp.array2d[wp.vec3],
    multiccd_endvert_in: wp.array2d[wp.vec3],
    multiccd_face1_in: wp.array2d[wp.vec3],
    multiccd_face2_in: wp.array2d[wp.vec3],
    # In (Stage 2 SoA queue):
    nepa_in: wp.array[int],
    epa_collisionid_in: wp.array[int],
    epa_meta_in: wp.array[wp.vec4i],
    epa_dist_in: wp.array[float],
    epa_x1_in: wp.array[wp.vec3],
    epa_x2_in: wp.array[wp.vec3],
    epa_simplex1_in: wp.array2d[wp.vec3],
    epa_simplex2_in: wp.array2d[wp.vec3],
    epa_simplex_index1_in: wp.array[wp.vec4i],
    epa_simplex_index2_in: wp.array[wp.vec4i],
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
    overflow_out: wp.array[int],
  ):
    slot = wp.tid()
    nepa = wp.min(nepa_in[wp.static(bucket)], naccdmax_in)
    if slot >= nepa:
      return

    for qid in range(slot, nepa, grid_stride_in):
      collisionid = epa_collisionid_in[qid]
      meta = epa_meta_in[qid]

      evaluator(
        opt_ccd_tolerance,
        opt_fricmix,
        opt_solmix,
        geom_condim,
        geom_dataid,
        geom_priority,
        geom_solref,
        geom_solimp,
        geom_size,
        geom_friction,
        geom_margin,
        geom_gap,
        geom_adhesion,
        mesh_vertadr,
        mesh_vertnum,
        mesh_graphadr,
        mesh_hullvertadr,
        mesh_extrema,
        mesh_vert,
        mesh_graph,
        mesh_hullblk,
        mesh_hulledge_vert,
        mesh_hulledge_id,
        mesh_polynum,
        mesh_polyadr,
        mesh_polynormal,
        mesh_polyvertadr,
        mesh_polyvertnum,
        mesh_polyvert,
        mesh_polymapadr,
        mesh_polymapnum,
        mesh_polymap,
        pair_dim,
        pair_solref,
        pair_solreffriction,
        pair_solimp,
        pair_margin,
        pair_gap,
        pair_adhesion,
        pair_friction,
        mesh_graphvert,
        geom_xpos_in,
        geom_xquat_in,
        naconmax_in,
        slot,
        qid,
        collisionid,
        meta,
        collision_pair_in,
        collision_pairid_in,
        collision_worldid_in,
        epa_vert_in,
        epa_vert_index_in,
        epa_face_in,
        epa_pr_in,
        epa_norm2_in,
        epa_horizon_in,
        multiccd_polygon_in,
        multiccd_clipped_in,
        multiccd_pnormal_in,
        multiccd_pdist_in,
        multiccd_idx1_in,
        multiccd_idx2_in,
        multiccd_n1_in,
        multiccd_n2_in,
        multiccd_edge_in,
        multiccd_endvert_in,
        multiccd_face1_in,
        multiccd_face2_in,
        epa_dist_in,
        epa_x1_in,
        epa_x2_in,
        epa_simplex1_in,
        epa_simplex2_in,
        epa_simplex_index1_in,
        epa_simplex_index2_in,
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
        overflow_out,
      )

  return epa_kernel


# Bucket packing for convex CCD


@wp.func
def _convex_pair_bucket(geom_type: wp.array[int], candidate: wp.vec2i, eligible: wp.uint64) -> int:
  # Inline upper_trid_index since math.upper_trid_index is a plain Python host helper.
  g1 = geom_type[candidate[0]]
  g2 = geom_type[candidate[1]]
  lo = wp.min(g1, g2)
  hi = wp.max(g1, g2)
  bucket = (lo * (2 * wp.static(len(GeomType)) - lo - 1)) // 2 + hi
  if bucket >= 0 and bucket < 64 and (eligible & (wp.uint64(1) << wp.uint64(bucket))) != wp.uint64(0):
    return bucket
  return -1


@wp.kernel(enable_backward=False, module="unique")
def _count_convex_pairs(
  # Model:
  geom_type: wp.array[int],
  # Data in:
  ncollision_in: wp.array[int],
  # In:
  candidates_in: wp.array[wp.vec2i],
  eligible_in: wp.uint64,
  # Out:
  bucket_offsets_out: wp.array[int],
):
  block_idx, lane = wp.tid()
  ncand = wp.min(ncollision_in[0], candidates_in.shape[0])
  block_start = block_idx * wp.block_dim()
  if block_start >= ncand:
    return
  index = block_start + lane
  bucket = int(-1)
  if index < ncand:
    bucket = _convex_pair_bucket(geom_type, candidates_in[index], eligible_in)
  bins = wp.tile_zeros(shape=_PAIR_TYPE_COUNT, dtype=int, storage="shared")
  wp.tile_scatter_add(bins, bucket, 1, bucket >= 0)
  # bucket_offsets_out is in CSR layout, thus offset 1.
  wp.tile_atomic_add(bucket_offsets_out, bins, offset=1)


@wp.kernel(enable_backward=False)
def _convex_bucket_offsets(
  # Out:
  bucket_offsets_out: wp.array[int],
):
  # Serial exclusive scan.
  offset = int(0)
  for bucket in range(_PAIR_TYPE_COUNT):
    count = bucket_offsets_out[bucket + 1]
    bucket_offsets_out[bucket + 1] = offset
    offset += count


@wp.kernel(enable_backward=False, module="unique")
def _scatter_convex_pairs(
  # Model:
  geom_type: wp.array[int],
  # Data in:
  ncollision_in: wp.array[int],
  # In:
  candidates_in: wp.array[wp.vec2i],
  eligible_in: wp.uint64,
  # Out:
  bucket_offsets_out: wp.array[int],
  packed_out: wp.array[int],
):
  block_idx, lane = wp.tid()
  ncand = wp.min(ncollision_in[0], candidates_in.shape[0])
  block_start = block_idx * wp.block_dim()
  if block_start >= ncand:
    return
  index = block_start + lane
  bucket = int(-1)
  if index < ncand:
    bucket = _convex_pair_bucket(geom_type, candidates_in[index], eligible_in)

  last_lane = wp.block_dim() - 1
  # Iterate only over set bits (block-uniform) to avoid shifting uint64 by >= 64.
  mask = eligible_in
  while mask != wp.uint64(0):
    lsb = mask & (wp.uint64(0) - mask)
    b = wp.bit_count(lsb - wp.uint64(1))
    mask = mask ^ lsb
    is_b = int(bucket == b)
    ranks = wp.tile_scan_exclusive(wp.tile(is_b))
    local_rank = wp.untile(ranks)

    # The last lane of a block atomically increments the global bucket offset to find base offset.
    block_base = int(0)
    if lane == last_lane:
      block_count = local_rank + is_b
      if block_count > 0:
        block_base = wp.atomic_add(bucket_offsets_out, b + 1, block_count)  # kernel_analyzer: ignore[atomic]

    base = wp.tile_from_thread(shape=1, value=block_base, thread_idx=last_lane, storage="shared")[0]
    if is_b != 0:
      packed_out[base + local_rank] = index


# Scratch allocation and narrowphase dispatch


def _pair_count(m: Model, p1: int, p2: int) -> Tuple[int, int]:
  idx = upper_trid_index(len(GeomType), p1, p2)
  return m.geom_pair_type_count[idx], idx


def _active_convex_pair_types(m: Model, collision_table: list[tuple[GeomType, GeomType]]) -> tuple[tuple[int, int, int], ...]:
  types = []
  for first, second in collision_table:
    if GeomType.HFIELD in (first, second):
      continue
    count, bucket = _pair_count(m, first.value, second.value)
    if count:
      types.append((first.value, second.value, bucket))
  return tuple(types)


def ccd_grid_size(kernel, naconmax: int, device) -> int:
  # Grid-stride launch width for the CCD kernel: a few device waves, capped at the contact
  # capacity. The kernel strides over the actual candidate count, so we avoid launching one
  # (mostly idle) thread per naconmax slot.
  if device.is_cpu:
    # Warp forces CPU block_dim to 1 and has no CUDA occupancy information.
    return naconmax

  block_size, min_grid_size = wp.get_suggested_block_size(kernel, device)
  return max(1, min(naconmax, _CCD_OVERSUBSCRIBE_WAVES * block_size * min_grid_size))


def _ccd_scratch_rows(m: Model, d: Data) -> int:
  """Returns the number of EPA and multiccd scratch rows."""
  device = d.ncollision.device
  if device.is_cpu:
    return d.naccdmax
  # a thread of the CCD kernel finishes a candidate before it takes the next, so a row per thread
  # of the grid its launch bounds guarantee is enough
  return min(d.naccdmax, _CCD_OVERSUBSCRIBE_WAVES * m.block_dim.convex_ccd * _CCD_MIN_BLOCKS * device.sm_count)


def _convex_scratch_dims(
  m: Model, collision_table: list[tuple[GeomType, GeomType]]
) -> Tuple[int, int, bool, int, int, int, int, int]:
  ncollision = sum(_pair_count(m, g[0].value, g[1].value)[0] for g in collision_table)
  if ncollision == 0:
    return 0, 0, False, 0, 0, 0, 0, 0

  nboxbox, _ = _pair_count(m, GeomType.BOX.value, GeomType.BOX.value)
  if (GeomType.BOX, GeomType.BOX) not in collision_table:
    nboxbox = 0

  # clamp to [0, 1000] to match mjEPA_MAXITER in C and epa() in collision_gjk.py
  epa_iterations = max(0, min(16 if nboxbox == ncollision else m.opt.ccd_iterations, 1000))
  use_multiccd = (m.opt.disableflags & DisableBit.MULTICCD) == 0
  npolygonmax, nmeshdegmax = multiccd_scratch_dims(m, collision_table, speculative=False)
  nvert = 10 + 2 * epa_iterations
  nface = 6 + MJ_MAX_EPAFACES * epa_iterations
  nclip = 2 * npolygonmax
  return ncollision, epa_iterations, use_multiccd, nvert, nface, nclip, npolygonmax, nmeshdegmax


def _hfield_scratch_dims(
  m: Model,
  d: Data,
  collision_table: list[tuple[GeomType, GeomType]],
  use_multiccd: bool,
) -> Tuple[bool, int, bool]:
  """Returns (has_hfield, nhitmax, need_v2) for heightfield Stage 1/2 scratch buffers."""
  has_hfield = False
  need_v2 = False
  for g1, g2 in collision_table:
    if GeomType.HFIELD not in (g1, g2):
      continue
    if _pair_count(m, g1.value, g2.value)[0] == 0:
      continue
    has_hfield = True
    other = g2 if g1 == GeomType.HFIELD else g1
    if use_multiccd and other in (GeomType.BOX, GeomType.MESH, GeomType.CYLINDER):
      need_v2 = True
  if not has_hfield:
    return False, 0, False
  nhitmax = max(_HFIELD_HIT_MULT * d.naconmax, 65536) if (d.naconmax > 0 and d.naccdmax > 0) else 0
  return True, nhitmax, need_v2 and nhitmax > 0


def prepare_convex_context(m: Model, d: Data, ctx: CollisionContext, collision_table: list[tuple[GeomType, GeomType]]):
  """Allocates EPA, multiccd, bucket, and Stage 2 scratch arrays on ctx for convex_narrowphase."""
  ncollision, _, use_multiccd, nvert, nface, _, npolygonmax, nmeshdegmax = _convex_scratch_dims(m, collision_table)
  if ncollision == 0:
    return

  # Per-pair-type atomic counters indexed by geomgeomid (upper-triangular geom pair type
  # index), allocating EPA/multiccd scratch rows (1-stage/hfield) or Stage 2 queue slots.
  ctx.nccd = wp.empty(_PAIR_TYPE_COUNT, dtype=int)
  nrow = _ccd_scratch_rows(m, d)
  ctx.epa_vert = wp.empty(shape=(nrow, nvert), dtype=wp.vec3)
  ctx.epa_vert_index = wp.empty(shape=(nrow, nvert), dtype=int)
  ctx.epa_face = wp.empty(shape=(nrow, nface), dtype=int)
  ctx.epa_pr = wp.empty(shape=(nrow, nface), dtype=wp.vec3)
  ctx.epa_norm2 = wp.empty(shape=(nrow, nface), dtype=float)
  ctx.epa_horizon = wp.empty(shape=(nrow, MJ_MAX_EPAHORIZON), dtype=int)
  allocate_multiccd_scratch(ctx, nrow, npolygonmax, nmeshdegmax)
  convex_types = _active_convex_pair_types(m, collision_table)
  use_packed, use_split = _ccd_mode(m, d, convex_types)
  if use_packed:
    ctx.packed_candidate_indices = wp.empty(d.naconmax, dtype=int)
    ctx.bucket_offsets = wp.empty(_PAIR_TYPE_COUNT + 1, dtype=int)
  if use_split:
    ctx.epa_collisionid = wp.empty(d.naccdmax, dtype=int)
    ctx.epa_meta = wp.empty(d.naccdmax, dtype=wp.vec4i)
    ctx.epa_dist = wp.empty(d.naccdmax, dtype=float)
    ctx.epa_x1 = wp.empty(d.naccdmax, dtype=wp.vec3)
    ctx.epa_x2 = wp.empty(d.naccdmax, dtype=wp.vec3)
    ctx.epa_simplex1 = wp.empty(shape=(4, d.naccdmax), dtype=wp.vec3)
    ctx.epa_simplex2 = wp.empty(shape=(4, d.naccdmax), dtype=wp.vec3)
    ctx.epa_simplex_index1 = wp.empty(d.naccdmax, dtype=wp.vec4i)
    ctx.epa_simplex_index2 = wp.empty(d.naccdmax, dtype=wp.vec4i)
  has_hfield, nhitmax, need_hf_v2 = _hfield_scratch_dims(m, d, collision_table, use_multiccd)
  if has_hfield:
    ctx.hf_counts = wp.empty(2, dtype=int)
    ctx.hf_hit_next = wp.empty(nhitmax, dtype=int)
    ctx.hf_hit_prism = wp.empty(nhitmax, dtype=int)
    ctx.hf_hit_dist = wp.empty(nhitmax, dtype=float)
    ctx.hf_hit_w1 = wp.empty(nhitmax, dtype=wp.vec3)
    ctx.hf_hit_w2 = wp.empty(nhitmax, dtype=wp.vec3)
    ctx.hf_hit_v1 = wp.empty(nhitmax, dtype=int)
    ctx.hf_hit_v2 = wp.empty(nhitmax if need_hf_v2 else 0, dtype=wp.vec3i)
    ctx.hf_pair_cid = wp.empty(d.naccdmax, dtype=int)
    ctx.hf_pair_head = wp.empty(d.naccdmax, dtype=int)


@event_scope
def convex_narrowphase(m: Model, d: Data, ctx: CollisionContext, collision_table: list[tuple[GeomType, GeomType]]):
  """Runs narrowphase collision detection for convex geom pairs.

  This function handles collision detection for pairs of convex geometries that were
  identified during the broadphase. It uses the Gilbert-Johnson-Keerthi (GJK) algorithm to
  determine the distance between shapes and the Expanding Polytope Algorithm (EPA) to find
  the penetration depth and contact normal for colliding pairs.

  The convex geom types handled by this function are `SPHERE`, `CAPSULE`, `ELLIPSOID`, `CYLINDER`,
  `BOX`, `MESH`, `HFIELD`.

  Non-heightfield convex pairs dispatch across three regimes:
  - Direct 1-stage: models with fewer than 64 total convex pairs, or a single active pair type
    with low per-world contact capacity, launch one CCD kernel per pair type directly to avoid
    packing overhead.
  - Packed 1-stage: multi-type models with at least 64 convex pairs and low per-world contact
    capacity pack candidates by pair type into contiguous buckets and launch one specialized
    CCD kernel per pair type over its bucket slice.
  - 2-stage split: models with at least 64 convex pairs and high per-world contact capacity
    separate Stage 1 GJK (writing shallow contacts directly and compacting deep/multiccd pairs
    into an SoA queue) from Stage 2 EPA/MultiCCD per pair type.
  """
  ncollision, epa_iterations, use_multiccd, nvert, nface, nclip, npolygonmax, nmeshdegmax = _convex_scratch_dims(
    m, collision_table
  )
  # no convex collisions, early return
  if ncollision == 0:
    return

  nrow = _ccd_scratch_rows(m, d)
  convex_types = _active_convex_pair_types(m, collision_table)
  use_packed, use_split = _ccd_mode(m, d, convex_types)
  has_hfield, nhitmax_req, need_hf_v2 = _hfield_scratch_dims(m, d, collision_table, use_multiccd)
  if (
    ctx.epa_vert is None
    or ctx.epa_vert.shape[0] < nrow
    or ctx.epa_vert.shape[1] < nvert
    or ctx.epa_face.shape[1] < nface
    or ctx.multiccd_polygon.shape[1] < nclip
    or ctx.multiccd_face1.shape[1] < npolygonmax
    or ctx.multiccd_idx1.shape[1] < nmeshdegmax
    or (use_packed and (ctx.packed_candidate_indices is None or ctx.packed_candidate_indices.shape[0] < d.naconmax))
    or (use_split and (ctx.epa_collisionid is None or ctx.epa_collisionid.shape[0] < d.naccdmax))
    or (
      has_hfield
      and (
        ctx.hf_hit_next is None
        or ctx.hf_hit_next.shape[0] < nhitmax_req
        or ctx.hf_pair_cid.shape[0] < d.naccdmax
        or (need_hf_v2 and ctx.hf_hit_v2.shape[0] < nhitmax_req)
      )
    )
  ):
    prepare_convex_context(m, d, ctx, collision_table)

  ctx.nccd.zero_()

  # Launch 2-stage heightfield collision kernels (Stage 1 scan -> Stage 2 resolve on hitting pairs)
  device = d.ncollision.device
  for geom_pair in collision_table:
    g1 = geom_pair[0].value
    g2 = geom_pair[1].value
    count, geomgeomid = _pair_count(m, g1, g2)
    if (g1 == GeomType.HFIELD or g2 == GeomType.HFIELD) and count:
      ctx.hf_counts.zero_()
      scan_kernel = ccd_hfield_scan_kernel_builder(
        g1,
        g2,
        m.opt.ccd_iterations,
        epa_iterations,
        use_multiccd,
        geomgeomid,
        int(m.opt.warn_overflow),
        m.block_dim.convex_ccd,
      )
      scan_grid = ccd_grid_size(scan_kernel, d.naconmax, device)
      if ctx.epa_vert.shape[0] < d.naccdmax:
        # a scratch row per thread
        scan_grid = min(scan_grid, ctx.epa_vert.shape[0])
      wp.launch(
        scan_kernel,
        dim=scan_grid,
        block_dim=m.block_dim.convex_ccd,
        inputs=[
          m.opt.ccd_tolerance,
          m.geom_type,
          m.geom_dataid,
          m.geom_size,
          m.geom_rbound,
          m.geom_margin,
          m.geom_gap,
          m.mesh_vertadr,
          m.mesh_vertnum,
          m.mesh_graphadr,
          m.mesh_hullvertadr,
          m.mesh_extrema,
          m.mesh_vert,
          m.mesh_graph,
          m.mesh_hullblk,
          m.mesh_hulledge_vert,
          m.mesh_hulledge_id,
          m.mesh_polynum,
          m.mesh_polyadr,
          m.mesh_polyvertadr,
          m.mesh_polyvertnum,
          m.mesh_polyvert,
          m.mesh_polymapadr,
          m.mesh_polymapnum,
          m.mesh_polymap,
          m.hfield_size,
          m.hfield_nrow,
          m.hfield_ncol,
          m.hfield_adr,
          m.hfield_data,
          m.pair_margin,
          m.pair_gap,
          m.mesh_graphvert,
          d.geom_xpos,
          d.geom_xquat,
          d.naconmax,
          d.naccdmax,
          d.ncollision,
          nhitmax_req,
          scan_grid,
          ctx.collision_pair,
          ctx.collision_pairid,
          ctx.collision_worldid,
          ctx.epa_vert,
          ctx.epa_vert_index,
          ctx.epa_face,
          ctx.epa_pr,
          ctx.epa_norm2,
          ctx.epa_horizon,
          ctx.nccd,
        ],
        outputs=[
          d.overflow,
          ctx.hf_counts,
          ctx.hf_hit_next,
          ctx.hf_hit_prism,
          ctx.hf_hit_dist,
          ctx.hf_hit_w1,
          ctx.hf_hit_w2,
          ctx.hf_hit_v1,
          ctx.hf_hit_v2,
          ctx.hf_pair_cid,
          ctx.hf_pair_head,
        ],
      )
      resolve_kernel = ccd_hfield_resolve_kernel_builder(
        g1,
        g2,
        use_multiccd,
        int(m.opt.warn_overflow),
        m.block_dim.convex_ccd,
      )
      resolve_grid = min(ccd_grid_size(resolve_kernel, d.naccdmax, device), ctx.multiccd_polygon.shape[0])
      wp.launch(
        resolve_kernel,
        dim=resolve_grid,
        block_dim=m.block_dim.convex_ccd,
        inputs=[
          m.opt.ccd_tolerance,
          m.opt.fricmix,
          m.opt.solmix,
          m.geom_condim,
          m.geom_dataid,
          m.geom_priority,
          m.geom_solref,
          m.geom_solimp,
          m.geom_size,
          m.geom_rbound,
          m.geom_friction,
          m.geom_margin,
          m.geom_gap,
          m.geom_adhesion,
          m.mesh_vertadr,
          m.mesh_vertnum,
          m.mesh_graphadr,
          m.mesh_hullvertadr,
          m.mesh_extrema,
          m.mesh_vert,
          m.mesh_graph,
          m.mesh_hullblk,
          m.mesh_hulledge_vert,
          m.mesh_hulledge_id,
          m.mesh_polynum,
          m.mesh_polyadr,
          m.mesh_polynormal,
          m.mesh_polyvertadr,
          m.mesh_polyvertnum,
          m.mesh_polyvert,
          m.mesh_polymapadr,
          m.mesh_polymapnum,
          m.mesh_polymap,
          m.hfield_size,
          m.hfield_nrow,
          m.hfield_ncol,
          m.hfield_adr,
          m.hfield_data,
          m.pair_dim,
          m.pair_solref,
          m.pair_solreffriction,
          m.pair_solimp,
          m.pair_margin,
          m.pair_gap,
          m.pair_adhesion,
          m.pair_friction,
          m.mesh_graphvert,
          d.geom_xpos,
          d.geom_xquat,
          d.naconmax,
          d.naccdmax,
          resolve_grid,
          ctx.collision_pair,
          ctx.collision_pairid,
          ctx.collision_worldid,
          ctx.hf_counts,
          ctx.hf_hit_next,
          ctx.hf_hit_prism,
          ctx.hf_hit_dist,
          ctx.hf_hit_w1,
          ctx.hf_hit_w2,
          ctx.hf_hit_v1,
          ctx.hf_hit_v2,
          ctx.hf_pair_cid,
          ctx.hf_pair_head,
          ctx.multiccd_polygon,
          ctx.multiccd_clipped,
          ctx.multiccd_pnormal,
          ctx.multiccd_pdist,
          ctx.multiccd_idx1,
          ctx.multiccd_idx2,
          ctx.multiccd_n1,
          ctx.multiccd_n2,
          ctx.multiccd_edge,
          ctx.multiccd_endvert,
          ctx.multiccd_face1,
          ctx.multiccd_face2,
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
          d.overflow,
        ],
      )

  if not convex_types:
    return

  device = d.ncollision.device
  use_extrema = should_use_mesh_extrema(m.mesh_hullvert_p75, m.mesh_hullvert_max, device.is_cuda, device.arch)

  if use_packed:
    # Zero on every call because ctx is reused across steps; bucket_offsets holds
    # per-bucket counts, then exclusive-scan write cursors, then final CSR offsets
    # after scatter advances each cursor to its end.
    ctx.bucket_offsets.zero_()
    pack_block_dim = 1 if device.is_cpu else _PACK_BLOCK_DIM
    num_blocks = (d.naconmax + pack_block_dim - 1) // pack_block_dim
    assert all(0 <= bucket < 64 for _, _, bucket in convex_types)
    eligible = wp.uint64(sum(1 << bucket for _, _, bucket in convex_types))
    wp.launch_tiled(
      _count_convex_pairs,
      dim=num_blocks,
      inputs=[m.geom_type, d.ncollision, ctx.collision_pair, eligible],
      outputs=[ctx.bucket_offsets],
      block_dim=pack_block_dim,
    )
    wp.launch(
      _convex_bucket_offsets,
      dim=1,
      outputs=[ctx.bucket_offsets],
    )
    wp.launch_tiled(
      _scatter_convex_pairs,
      dim=num_blocks,
      inputs=[m.geom_type, d.ncollision, ctx.collision_pair, eligible],
      outputs=[ctx.bucket_offsets, ctx.packed_candidate_indices],
      block_dim=pack_block_dim,
    )

  if use_split:
    # Pair types run serially on one stream so they reuse the shared Stage 2 SoA queue.
    for g1, g2, _ in convex_types:
      pair_multiccd = _pair_uses_multiccd(g1, g2, use_multiccd)
      pair_extrema = use_extrema and (g1 == GeomType.MESH or g2 == GeomType.MESH)
      gjk_k = _gjk_kernel_builder(
        g1,
        g2,
        m.opt.ccd_iterations,
        pair_multiccd,
        m.block_dim.convex_ccd,
        int(m.opt.warn_overflow),
        use_packed,
        pair_extrema,
      )
      gjk_grid = ccd_grid_size(gjk_k, d.naconmax, device)
      wp.launch(
        gjk_k,
        dim=gjk_grid,
        block_dim=m.block_dim.convex_ccd,
        inputs=[
          m.opt.ccd_tolerance,
          m.opt.fricmix,
          m.opt.solmix,
          m.geom_type,
          m.geom_condim,
          m.geom_dataid,
          m.geom_priority,
          m.geom_solref,
          m.geom_solimp,
          m.geom_size,
          m.geom_friction,
          m.geom_margin,
          m.geom_gap,
          m.geom_adhesion,
          m.mesh_vertadr,
          m.mesh_vertnum,
          m.mesh_graphadr,
          m.mesh_hullvertadr,
          m.mesh_extrema,
          m.mesh_vert,
          m.mesh_graph,
          m.mesh_hullblk,
          m.mesh_hulledge_vert,
          m.mesh_hulledge_id,
          m.mesh_polynum,
          m.mesh_polyadr,
          m.mesh_polyvertadr,
          m.mesh_polyvertnum,
          m.mesh_polyvert,
          m.mesh_polymapadr,
          m.mesh_polymapnum,
          m.mesh_polymap,
          m.pair_dim,
          m.pair_solref,
          m.pair_solreffriction,
          m.pair_solimp,
          m.pair_margin,
          m.pair_gap,
          m.pair_adhesion,
          m.pair_friction,
          m.mesh_graphvert,
          d.geom_xpos,
          d.geom_xquat,
          d.naconmax,
          d.naccdmax,
          d.ncollision,
          gjk_grid,
          ctx.collision_pair,
          ctx.collision_pairid,
          ctx.collision_worldid,
          # Unused non-None placeholder when packed buffers are not allocated.
          ctx.packed_candidate_indices if use_packed else ctx.nccd,
          ctx.bucket_offsets if use_packed else ctx.nccd,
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
          d.overflow,
          ctx.nccd,
          ctx.epa_collisionid,
          ctx.epa_meta,
          ctx.epa_dist,
          ctx.epa_x1,
          ctx.epa_x2,
          ctx.epa_simplex1,
          ctx.epa_simplex2,
          ctx.epa_simplex_index1,
          ctx.epa_simplex_index2,
        ],
      )
      epa_k = _epa_kernel_builder(
        g1,
        g2,
        epa_iterations,
        pair_multiccd,
        m.block_dim.convex_ccd,
        int(m.opt.warn_overflow),
        pair_extrema,
      )
      epa_grid = min(ccd_grid_size(epa_k, d.naccdmax, device), ctx.epa_vert.shape[0])
      wp.launch(
        epa_k,
        dim=epa_grid,
        block_dim=m.block_dim.convex_ccd,
        inputs=[
          m.opt.ccd_tolerance,
          m.opt.fricmix,
          m.opt.solmix,
          m.geom_condim,
          m.geom_dataid,
          m.geom_priority,
          m.geom_solref,
          m.geom_solimp,
          m.geom_size,
          m.geom_friction,
          m.geom_margin,
          m.geom_gap,
          m.geom_adhesion,
          m.mesh_vertadr,
          m.mesh_vertnum,
          m.mesh_graphadr,
          m.mesh_hullvertadr,
          m.mesh_extrema,
          m.mesh_vert,
          m.mesh_graph,
          m.mesh_hullblk,
          m.mesh_hulledge_vert,
          m.mesh_hulledge_id,
          m.mesh_polynum,
          m.mesh_polyadr,
          m.mesh_polynormal,
          m.mesh_polyvertadr,
          m.mesh_polyvertnum,
          m.mesh_polyvert,
          m.mesh_polymapadr,
          m.mesh_polymapnum,
          m.mesh_polymap,
          m.pair_dim,
          m.pair_solref,
          m.pair_solreffriction,
          m.pair_solimp,
          m.pair_margin,
          m.pair_gap,
          m.pair_adhesion,
          m.pair_friction,
          m.mesh_graphvert,
          d.geom_xpos,
          d.geom_xquat,
          d.naconmax,
          d.naccdmax,
          epa_grid,
          ctx.collision_pair,
          ctx.collision_pairid,
          ctx.collision_worldid,
          ctx.epa_vert,
          ctx.epa_vert_index,
          ctx.epa_face,
          ctx.epa_pr,
          ctx.epa_norm2,
          ctx.epa_horizon,
          ctx.multiccd_polygon,
          ctx.multiccd_clipped,
          ctx.multiccd_pnormal,
          ctx.multiccd_pdist,
          ctx.multiccd_idx1,
          ctx.multiccd_idx2,
          ctx.multiccd_n1,
          ctx.multiccd_n2,
          ctx.multiccd_edge,
          ctx.multiccd_endvert,
          ctx.multiccd_face1,
          ctx.multiccd_face2,
          ctx.nccd,
          ctx.epa_collisionid,
          ctx.epa_meta,
          ctx.epa_dist,
          ctx.epa_x1,
          ctx.epa_x2,
          ctx.epa_simplex1,
          ctx.epa_simplex2,
          ctx.epa_simplex_index1,
          ctx.epa_simplex_index2,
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
          d.overflow,
        ],
      )
    return

  # 1-stage path: per-pair-type specialized launches (reading packed slices when use_packed)
  for g1, g2, _ in convex_types:
    pair_multiccd = _pair_uses_multiccd(g1, g2, use_multiccd)
    pair_extrema = use_extrema and (g1 == GeomType.MESH or g2 == GeomType.MESH)
    ccd_k = ccd_kernel_builder(
      g1,
      g2,
      m.opt.ccd_iterations,
      epa_iterations,
      pair_multiccd,
      m.block_dim.convex_ccd,
      int(m.opt.warn_overflow),
      use_packed,
      pair_extrema,
    )
    ccd_grid = ccd_grid_size(ccd_k, d.naconmax, device)
    if ctx.epa_vert.shape[0] < d.naccdmax:
      # a scratch row per thread
      ccd_grid = min(ccd_grid, ctx.epa_vert.shape[0])
    wp.launch(
      ccd_k,
      dim=ccd_grid,
      block_dim=m.block_dim.convex_ccd,
      inputs=[
        m.opt.ccd_tolerance,
        m.opt.fricmix,
        m.opt.solmix,
        m.geom_type,
        m.geom_condim,
        m.geom_dataid,
        m.geom_priority,
        m.geom_solref,
        m.geom_solimp,
        m.geom_size,
        m.geom_friction,
        m.geom_margin,
        m.geom_gap,
        m.geom_adhesion,
        m.mesh_vertadr,
        m.mesh_vertnum,
        m.mesh_graphadr,
        m.mesh_hullvertadr,
        m.mesh_extrema,
        m.mesh_vert,
        m.mesh_graph,
        m.mesh_hullblk,
        m.mesh_hulledge_vert,
        m.mesh_hulledge_id,
        m.mesh_polynum,
        m.mesh_polyadr,
        m.mesh_polynormal,
        m.mesh_polyvertadr,
        m.mesh_polyvertnum,
        m.mesh_polyvert,
        m.mesh_polymapadr,
        m.mesh_polymapnum,
        m.mesh_polymap,
        m.pair_dim,
        m.pair_solref,
        m.pair_solreffriction,
        m.pair_solimp,
        m.pair_margin,
        m.pair_gap,
        m.pair_adhesion,
        m.pair_friction,
        m.mesh_graphvert,
        d.geom_xpos,
        d.geom_xquat,
        d.naconmax,
        d.naccdmax,
        d.ncollision,
        ccd_grid,
        ctx.collision_pair,
        ctx.collision_pairid,
        ctx.collision_worldid,
        ctx.epa_vert,
        ctx.epa_vert_index,
        ctx.epa_face,
        ctx.epa_pr,
        ctx.epa_norm2,
        ctx.epa_horizon,
        ctx.multiccd_polygon,
        ctx.multiccd_clipped,
        ctx.multiccd_pnormal,
        ctx.multiccd_pdist,
        ctx.multiccd_idx1,
        ctx.multiccd_idx2,
        ctx.multiccd_n1,
        ctx.multiccd_n2,
        ctx.multiccd_edge,
        ctx.multiccd_endvert,
        ctx.multiccd_face1,
        ctx.multiccd_face2,
        ctx.nccd,
        # Unused non-None placeholder when packed buffers are not allocated.
        ctx.packed_candidate_indices if use_packed else ctx.nccd,
        ctx.bucket_offsets if use_packed else ctx.nccd,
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
        d.overflow,
      ],
    )
