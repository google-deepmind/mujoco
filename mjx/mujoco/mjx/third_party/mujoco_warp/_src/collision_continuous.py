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
"""Continuous collision detection (CCD) and candidate generation for deformables.

Matches MuJoCo C engine_collision_continuous.c / engine_collision_continuous.h.
Provides GPU distance primitives (point-triangle, segment-segment, static geom features),
ownership predicates (mjc_ipcOwnsFlexFlex, mjc_ipcOwnsFlexGeom), pair geometry (mjc_pairGap,
mjc_pairVerts, mjc_pairBand, mjc_standoff), swept candidate discovery (mjc_candidates),
and conservative advancement ToI bisection (mjc_advance).

Candidate discovery tests flex vertex x static geom, static geom corner x flex triangle,
static geom edge x flex edge, flex vertex x flex triangle, and flex edge x flex edge with
AABB early exits, using the per-flex BVH (m.flex_bvh_tree) for flex-flex/self-collision
broadphase.
"""

from enum import IntEnum
from typing import TYPE_CHECKING

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src.collision_core import flex_bvh_refit
from mujoco.mjx.third_party.mujoco_warp._src.collision_primitive_core import tri_weights
from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import safe_div
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import side_stream

if TYPE_CHECKING:
  from mujoco.mjx.third_party.mujoco_warp._src.ipc import IpcWorkspace

wp.set_module_options({"enable_backward": False})


class FlexPairType(IntEnum):
  """Pair types for continuous collision."""

  FLEX_VERT_TRI = 0
  FLEX_EDGE_EDGE = 1
  FLEX_VERT_GEOM = 2
  GEOM_CORNER_TRI = 3
  GEOM_EDGE_EDGE = 4


@wp.func
def _geom_supported(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  # In:
  worldid: int,
  gi: int,
) -> bool:
  """Returns True if geom gi is a primitive or mesh supported by IPC (mjc_GeomSupported)."""
  gt = geom_type[gi]
  if (
    gt == int(GeomType.PLANE)
    or gt == int(GeomType.SPHERE)
    or gt == int(GeomType.CAPSULE)
    or gt == int(GeomType.ELLIPSOID)
    or gt == int(GeomType.CYLINDER)
    or gt == int(GeomType.BOX)
  ):
    return True
  if gt == int(GeomType.MESH):
    return geom_dataid[worldid % geom_dataid.shape[0], gi] >= 0
  return False


@wp.func
def ipc_flex_active(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  # In:
  f: int,
) -> bool:
  """Returns True if flex f is handled by IPC (2D direct/trilinear or 3D trilinear w/ shell+BVH)."""
  if not (bool(opt_enableflags & int(EnableBit.IPC)) or flex_ipc[f]):
    return False
  dim = flex_dim[f]
  interp = flex_interp[f]
  if dim == 2:
    return interp == 0 or interp == 1
  if dim == 3:
    return interp == 1 and flex_shellnum[f] > 0 and flex_bvhadr[f] >= 0
  return False


@wp.func
def ipc_owns_flex_flex(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  # In:
  f1: int,
  f2: int,
) -> bool:
  """Returns True if IPC handles collision between flexes f1 and f2 (mjc_ipcOwnsFlexFlex)."""
  return ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f1) and ipc_flex_active(
    opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f2
  )


@wp.func
def ipc_owns_flex_geom(
  # Model:
  opt_enableflags: int,
  body_weldid: wp.array[int],
  geom_type: wp.array[int],
  geom_bodyid: wp.array[int],
  geom_dataid: wp.array2d[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  # In:
  worldid: int,
  f: int,
  gi: int,
) -> bool:
  """Returns True if IPC handles collision between flex f and static geom gi."""
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f):
    return False
  b = geom_bodyid[gi]
  if b >= 0 and body_weldid[b] != 0:
    return False
  return _geom_supported(geom_type, geom_dataid, worldid, gi)


@wp.func
def _cell_range_shared(lo1: wp.vec3i, hi1: wp.vec3i, lo2: wp.vec3i, hi2: wp.vec3i) -> bool:
  """Returns True if two vertex cell ranges are within distance 1 on every axis."""
  return (
    lo2[0] - hi1[0] <= 1
    and lo1[0] - hi2[0] <= 1
    and lo2[1] - hi1[1] <= 1
    and lo1[1] - hi2[1] <= 1
    and lo2[2] - hi1[2] <= 1
    and lo1[2] - hi2[2] <= 1
  )


@wp.func
def _self_interp_skip(flex_interp: wp.array[int], flex_cellnum: wp.array[wp.vec3i], f: int) -> bool:
  """Returns True if interpolated flex f has <= 2 cells on every axis (all cells are neighbors)."""
  if flex_interp[f] <= 0:
    return False
  cn = flex_cellnum[f]
  return cn[0] <= 2 and cn[1] <= 2 and cn[2] <= 2


@wp.func
def standoff(band: float, cap: float) -> float:
  """Computes rest standoff distance from activation band and cap (mjc_standoff)."""
  return wp.min(band, cap)


@wp.func
def _feat_radius(gt: int, gsz: wp.vec3) -> float:
  """Returns rounding radius for sphere/capsule hull features (featRadius)."""
  return gsz[0] if (gt == int(GeomType.CAPSULE) or gt == int(GeomType.SPHERE)) else 0.0


@wp.func
def _gap_normal(diff: wp.vec3, d_val: float) -> wp.vec3:
  """Returns unit contact normal or zero vector on degenerate gap (gapNormal)."""
  return diff / d_val if d_val >= 1e-15 else wp.vec3(0.0, 0.0, 0.0)


@wp.func
def pair_vert_range(pt: int) -> tuple[int, int]:
  """Returns (start_offset, num_verts) in pair_idx for a FlexPairType (mjc_pairVerts)."""
  if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.FLEX_EDGE_EDGE):
    return 0, 4
  if pt == int(FlexPairType.FLEX_VERT_GEOM):
    return 0, 1
  if pt == int(FlexPairType.GEOM_CORNER_TRI):
    return 1, 3
  if pt == int(FlexPairType.GEOM_EDGE_EDGE):
    return 1, 2
  return 0, 0


@wp.func
def _pair_bo_and_band(
  # In:
  pt: int,
  idx: wp.vec4i,
  rad: wp.array[float],
  ghat: float,
) -> wp.vec2:
  """Returns (midsurface_offset bo, activation_band min(ghat, r_min)) (mjc_pairBand)."""
  if pt == int(FlexPairType.FLEX_VERT_TRI):
    r0 = rad[idx[0]]
    r1 = rad[idx[1]]
    return wp.vec2(r0 + r1, wp.min(ghat, wp.min(r0, r1)))
  if pt == int(FlexPairType.FLEX_EDGE_EDGE):
    r0 = rad[idx[0]]
    r1 = rad[idx[2]]
    return wp.vec2(r0 + r1, wp.min(ghat, wp.min(r0, r1)))
  if pt == int(FlexPairType.FLEX_VERT_GEOM):
    r0 = rad[idx[0]]
    return wp.vec2(r0, wp.min(ghat, r0))
  if pt == int(FlexPairType.GEOM_CORNER_TRI) or pt == int(FlexPairType.GEOM_EDGE_EDGE):
    r0 = rad[idx[1]]
    return wp.vec2(r0, wp.min(ghat, r0))
  return wp.vec2(0.0, 0.0)


@wp.func
def _mask_filtered(c1: int, a1: int, c2: int, a2: int) -> bool:
  """Returns True if contype/conaffinity bitmasks filter out the pair (maskFiltered)."""
  return (c1 & a2) == 0 and (c2 & a1) == 0


@wp.func
def _vec3_isfinite(v: wp.vec3) -> bool:
  return wp.isfinite(v[0]) and wp.isfinite(v[1]) and wp.isfinite(v[2])


@wp.func
def _vec3_l1(v: wp.vec3) -> float:
  return wp.abs(v[0]) + wp.abs(v[1]) + wp.abs(v[2])


@wp.func
def _swept_aabb_separated(
  # In:
  a_min: wp.vec3,
  a_max: wp.vec3,
  b_min: wp.vec3,
  b_max: wp.vec3,
  base: float,
  scale: float,
) -> bool:
  """Conservative directional swept-AABB distance check matching C addCand (float32)."""
  lim = base + 1e-4 * (wp.abs(base) + scale) + 1e-5
  dx = wp.max(0.0, wp.max(a_min[0] - b_max[0], b_min[0] - a_max[0]))
  dy = wp.max(0.0, wp.max(a_min[1] - b_max[1], b_min[1] - a_max[1]))
  dz = wp.max(0.0, wp.max(a_min[2] - b_max[2], b_min[2] - a_max[2]))
  return dx * dx + dy * dy + dz * dz > lim * lim


@wp.func
def _aabb_separated(a_min: wp.vec3, a_max: wp.vec3, b_min: wp.vec3, b_max: wp.vec3, pad: float) -> bool:
  slack = pad + 1e-6 * wp.abs(pad) + 1e-7
  return (
    a_max[0] + slack < b_min[0]
    or a_min[0] - slack > b_max[0]
    or a_max[1] + slack < b_min[1]
    or a_min[1] - slack > b_max[1]
    or a_max[2] + slack < b_min[2]
    or a_min[2] - slack > b_max[2]
  )


@wp.func
def _aabb_overlap(qlo: wp.vec3, qhi: wp.vec3, blo: wp.vec3, bhi: wp.vec3) -> bool:
  return not (qhi[0] < blo[0] or qlo[0] > bhi[0] or qhi[1] < blo[1] or qlo[1] > bhi[1] or qhi[2] < blo[2] or qlo[2] > bhi[2])


@wp.func
def _bvh_step_children(
  # Model:
  bvh_child: wp.array[wp.vec2i],
  # In:
  bvh_lower: wp.array2d[wp.vec3],
  bvh_upper: wp.array2d[wp.vec3],
  worldid: int,
  bvhadr: int,
  base: int,
  node: int,
  qlo: wp.vec3,
  qhi: wp.vec3,
) -> wp.vec2i:
  """Tests both children of a BVH node; returns (next_node, push_node) with -1 for none."""
  child = bvh_child[bvhadr + node]
  c0 = child[0]
  c1 = child[1]
  hit0 = _aabb_overlap(qlo, qhi, bvh_lower[worldid, base + c0], bvh_upper[worldid, base + c0])
  hit1 = _aabb_overlap(qlo, qhi, bvh_lower[worldid, base + c1], bvh_upper[worldid, base + c1])
  if hit0 and hit1:
    return wp.vec2i(c0, c1)
  if hit0:
    return wp.vec2i(c0, -1)
  if hit1:
    return wp.vec2i(c1, -1)
  return wp.vec2i(-1, -1)


@wp.func
def _bvh_record_stack_overflow(
  # In:
  warn_overflow: bool,
  worldid: int,
  # Data out:
  overflow_out: wp.array[int],
):
  """Sets BROADPHASE overflow and prints once per world when the BVH traversal stack fills."""
  prev = wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.BROADPHASE))  # kernel_analyzer: ignore[atomic]
  if warn_overflow and not (prev & wp.static(OverflowType.BROADPHASE)):
    wp.printf(
      "IPC BVH traversal stack overflow (depth >= %u)\n"
      "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
      _FLEX_BVH_STACK_SIZE,
    )


@wp.func
def _pt_tri_dist(p: wp.vec3, a: wp.vec3, b: wp.vec3, c: wp.vec3):
  """Computes point-triangle distance, closest point, and barycentric weights (mjc_PtTri)."""
  w = tri_weights(p, a, b, c)
  cp = a * w[0] + b * w[1] + c * w[2]
  return wp.length(p - cp), cp, w


@wp.func
def _seg_seg_dist(p1: wp.vec3, p2: wp.vec3, q1: wp.vec3, q2: wp.vec3):
  """Computes segment-segment distance and closest points (mjc_SegSeg)."""
  d1 = p2 - p1
  d2 = q2 - q1
  rr = p1 - q1

  a = wp.dot(d1, d1)
  e = wp.dot(d2, d2)
  fq = wp.dot(d2, rr)
  c = wp.dot(d1, rr)

  s = float(0.0)
  t = float(0.0)
  if a <= MJ_MINVAL and e <= MJ_MINVAL:
    s = 0.0
    t = 0.0
  elif a <= MJ_MINVAL:
    s = 0.0
    t = wp.clamp(fq / e, 0.0, 1.0)
  elif e <= MJ_MINVAL:
    s = wp.clamp(-c / a, 0.0, 1.0)
    t = 0.0
  else:
    b = wp.dot(d1, d2)
    cross = wp.cross(d1, d2)
    det = wp.dot(cross, cross)
    if det > 1e-8 * a * e:
      s = wp.clamp(wp.dot(cross, wp.cross(d2, rr)) / det, 0.0, 1.0)
    else:
      s = 0.0
    t = (b * s + fq) / e
    if t < 0.0:
      t = 0.0
      s = wp.clamp(-c / a, 0.0, 1.0)
    elif t > 1.0:
      t = 1.0
      s = wp.clamp((b - c) / a, 0.0, 1.0)

  cp1 = p1 + d1 * s
  cp2 = q1 + d2 * t
  dist = wp.length(cp1 - cp2)
  return dist, cp1, cp2, s, t


@wp.func
def _closest_on_poly(
  # Model:
  mesh_vert: wp.array[wp.vec3],
  mesh_polyvert: wp.array[int],
  # In:
  pl: wp.vec3,
  va: int,
  pv_adr: int,
  nv_p: int,
  pnl: wp.vec3,
) -> wp.vec3:
  """Closest point on a convex polygon face to pl in mesh-local coordinates (closestOnPoly)."""
  a0 = mesh_vert[va + mesh_polyvert[pv_adr]]
  dpl = wp.dot(pnl, pl - a0)
  pp = pl - pnl * dpl

  npos = int(0)
  nneg = int(0)
  for i in range(nv_p):
    a = mesh_vert[va + mesh_polyvert[pv_adr + i]]
    next_i = (i + 1) if (i + 1) < nv_p else 0
    b = mesh_vert[va + mesh_polyvert[pv_adr + next_i]]
    e = b - a
    w = pp - a
    cr = wp.dot(wp.cross(e, w), pnl)
    if cr > 0.0:
      npos += 1
    elif cr < 0.0:
      nneg += 1

  if npos == 0 or nneg == 0:
    return pp

  best = float(1e30)
  out = pp
  for i in range(nv_p):
    a = mesh_vert[va + mesh_polyvert[pv_adr + i]]
    next_i = (i + 1) if (i + 1) < nv_p else 0
    b = mesh_vert[va + mesh_polyvert[pv_adr + next_i]]
    e = b - a
    w = pl - a
    len_sq = wp.dot(e, e) + 1e-18
    t = wp.clamp(wp.dot(e, w) / len_sq, 0.0, 1.0)
    c = a + e * t
    d2 = wp.dot(pl - c, pl - c)
    if d2 < best:
      best = d2
      out = c
  return out


@wp.func
def _geom_dist_mesh(
  # Model:
  mesh_vert: wp.array[wp.vec3],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  # In:
  pl: wp.vec3,
  va: int,
  pa: int,
  pn: int,
  distmax: float,
) -> tuple[float, wp.vec3]:
  """Signed distance and outward normal from static mesh to local point pl."""
  if pn <= 0:
    return float(1e30), wp.vec3(0.0, 0.0, 1.0)
  maxd = float(-1e30)
  bestn = mesh_polynormal[pa]
  for p_idx in range(pn):
    pnl = mesh_polynormal[pa + p_idx]
    pv_adr = mesh_polyvertadr[pa + p_idx]
    v0 = mesh_vert[va + mesh_polyvert[pv_adr]]
    dist_p = wp.dot(pnl, pl - v0)
    if dist_p > maxd:
      maxd = dist_p
      bestn = pnl

  if maxd <= 0.0 or maxd > distmax:
    return maxd, bestn

  best = float(1e30)
  bc = wp.vec3(0.0, 0.0, 0.0)
  for p_idx in range(pn):
    pnl = mesh_polynormal[pa + p_idx]
    pv_adr = mesh_polyvertadr[pa + p_idx]
    nv_p = mesh_polyvertnum[pa + p_idx]
    cc = _closest_on_poly(mesh_vert, mesh_polyvert, pl, va, pv_adr, nv_p, pnl)
    d2 = wp.dot(pl - cc, pl - cc)
    if d2 < best:
      best = d2
      bc = cc

  dist = wp.sqrt(best)
  nl = (pl - bc) / dist if dist > 1e-12 else bestn
  return dist, nl


@wp.func
def _geom_dist_cylinder(p: wp.vec3, gsz: wp.vec3) -> tuple[float, wp.vec3]:
  """Signed distance and local outward normal for cylinder (mjc_GeomDist)."""
  # Closed-form cylindrical projection avoids float32 GJK stagnation near curved rims and caps.
  r = wp.sqrt(p[0] * p[0] + p[1] * p[1])
  dr = r - gsz[0]
  dz = wp.abs(p[2]) - gsz[1]
  sz = 1.0 if p[2] >= 0.0 else -1.0
  if dr > 0.0 and dz > 0.0:
    dd = wp.sqrt(dr * dr + dz * dz)
    inv_r_dd = safe_div(dr, r * dd)
    return dd, wp.vec3(p[0] * inv_r_dd, p[1] * inv_r_dd, safe_div(sz * dz, dd))
  if dr > 0.0:
    inv_r = safe_div(1.0, r)
    return dr, wp.vec3(p[0] * inv_r, p[1] * inv_r, 0.0)
  if dz > 0.0:
    return dz, wp.vec3(0.0, 0.0, sz)
  if -dr < -dz:
    if r > MJ_MINVAL:
      inv_r = 1.0 / r
      return dr, wp.vec3(p[0] * inv_r, p[1] * inv_r, 0.0)
    return dr, wp.vec3(1.0, 0.0, 0.0)
  return dz, wp.vec3(0.0, 0.0, sz)


@wp.func
def _geom_dist_ellipsoid(p: wp.vec3, gsz: wp.vec3, distmax: float) -> tuple[float, wp.vec3]:
  """Signed distance and local outward normal for ellipsoid (mjc_GeomDist)."""
  if wp.abs(p[0]) - gsz[0] > distmax or wp.abs(p[1]) - gsz[1] > distmax or wp.abs(p[2]) - gsz[2] > distmax:
    return float(1e30), wp.vec3(0.0, 0.0, 1.0)
  q = wp.cw_div(p, gsz)
  qnorm = wp.length(q)
  a2 = wp.cw_mul(gsz, gsz)
  if qnorm <= 1.0:
    smin = wp.min(gsz[0], wp.min(gsz[1], gsz[2]))
    dd = (qnorm - 1.0) * smin
    g = wp.cw_div(p, a2)
    gn = wp.length(g)
    nl = g / gn if gn > MJ_MINVAL else wp.vec3(0.0, 0.0, 1.0)
    return dd, nl
  # Closed-form 1D secular root sum_k (a_k * p_k / (t + a_k^2))^2 = 1 avoids float32 GJK stagnation.
  ap = wp.cw_mul(gsz, p)
  ap_norm = wp.length(ap)
  a2_max = wp.max(a2[0], wp.max(a2[1], a2[2]))
  a2_min = wp.min(a2[0], wp.min(a2[1], a2[2]))
  lo = wp.max(0.0, ap_norm - a2_max)
  hi = wp.max(lo, ap_norm - a2_min)
  t = lo
  for _ in range(10):
    denom = wp.vec3(t + a2[0], t + a2[1], t + a2[2])
    inv = wp.vec3(safe_div(1.0, denom[0]), safe_div(1.0, denom[1]), safe_div(1.0, denom[2]))
    r_vec = wp.cw_mul(ap, inv)
    r2 = wp.cw_mul(r_vec, r_vec)
    f_val = r2[0] + r2[1] + r2[2] - 1.0
    if wp.abs(f_val) <= 1e-6 or hi - lo <= 1e-7 * wp.max(1.0, t):
      break
    if f_val > 0.0:
      lo = t
    else:
      hi = t
    df = -2.0 * wp.dot(r2, inv)
    t_new = t - f_val / df if df < -1e-30 else 0.5 * (lo + hi)
    t = t_new if (t_new > lo and t_new < hi) else 0.5 * (lo + hi)
  g = wp.vec3(safe_div(p[0], t + a2[0]), safe_div(p[1], t + a2[1]), safe_div(p[2], t + a2[2]))
  gn = wp.length(g)
  dd = t * gn
  if dd > distmax:
    return float(1e30), wp.vec3(0.0, 0.0, 1.0)
  nl = g / gn if gn > MJ_MINVAL else wp.vec3(0.0, 0.0, 1.0)
  return dd, nl


@wp.func
def _geom_point_dist_normal(
  # Model:
  mesh_vert: wp.array[wp.vec3],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  # In:
  gt: int,
  gsz: wp.vec3,
  gp: wp.vec3,
  gR: wp.mat33,
  pos: wp.vec3,
  va: int,
  pa: int,
  pn: int,
  distmax: float,
) -> tuple[float, wp.vec3]:
  """Signed distance and outward world normal from static geom to pos (mjc_GeomDist)."""
  if gt == int(GeomType.PLANE):
    n = gR[:, 2]
    return wp.dot(pos - gp, n), n
  if gt == int(GeomType.SPHERE):
    diff = pos - gp
    dist = wp.length(diff)
    return dist - gsz[0], (diff / dist if dist >= 1e-12 else wp.vec3(0.0, 0.0, 1.0))
  if gt == int(GeomType.CAPSULE):
    p_loc = wp.transpose(gR) * (pos - gp)
    zc = wp.clamp(p_loc[2], -gsz[1], gsz[1])
    q = wp.vec3(p_loc[0], p_loc[1], p_loc[2] - zc)
    L = wp.length(q)
    nl = wp.vec3(1.0, 0.0, 0.0) if L < 1e-12 else q / L
    return L - gsz[0], gR * nl
  if gt == int(GeomType.ELLIPSOID):
    d_ell, nl = _geom_dist_ellipsoid(wp.transpose(gR) * (pos - gp), gsz, distmax)
    return d_ell, gR * nl
  if gt == int(GeomType.CYLINDER):
    d_cyl, nl = _geom_dist_cylinder(wp.transpose(gR) * (pos - gp), gsz)
    return d_cyl, gR * nl
  if gt == int(GeomType.BOX):
    loc = wp.transpose(gR) * (pos - gp)
    px = gsz[0] - wp.abs(loc[0])
    py = gsz[1] - wp.abs(loc[1])
    pz = gsz[2] - wp.abs(loc[2])
    if px < 0.0 or py < 0.0 or pz < 0.0:
      cp = wp.vec3(
        wp.clamp(loc[0], -gsz[0], gsz[0]),
        wp.clamp(loc[1], -gsz[1], gsz[1]),
        wp.clamp(loc[2], -gsz[2], gsz[2]),
      )
      diff = loc - cp
      dd = wp.length(diff)
      nl = diff / dd if dd >= 1e-15 else wp.vec3(0.0, 0.0, 0.0)
    elif px <= py and px <= pz:
      dd = -px
      nl = wp.vec3(1.0 if loc[0] >= 0.0 else -1.0, 0.0, 0.0)
    elif py <= pz:
      dd = -py
      nl = wp.vec3(0.0, 1.0 if loc[1] >= 0.0 else -1.0, 0.0)
    else:
      dd = -pz
      nl = wp.vec3(0.0, 0.0, 1.0 if loc[2] >= 0.0 else -1.0)
    return dd, gR * nl
  if gt == int(GeomType.MESH):
    pl = wp.transpose(gR) * (pos - gp)
    d_mesh, n_mesh = _geom_dist_mesh(
      mesh_vert,
      mesh_polynormal,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      pl,
      va,
      pa,
      pn,
      distmax,
    )
    return d_mesh, gR * n_mesh
  return float(1e30), wp.vec3(0.0, 0.0, 1.0)


@wp.func
def _pair_gap(
  # Model:
  mesh_vert: wp.array[wp.vec3],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  # In:
  pt: int,
  idx: wp.vec4i,
  gt: int,
  gsz: wp.vec3,
  feat_rad: float,
  gp: wp.vec3,
  gR: wp.mat33,
  corner: wp.vec3,
  eg0: wp.vec3,
  eg1: wp.vec3,
  p0: wp.vec3,
  p1: wp.vec3,
  p2: wp.vec3,
  p3: wp.vec3,
  va: int,
  pa: int,
  pn: int,
) -> tuple[float, wp.vec3, wp.vec4i, wp.vec4, int]:
  """Evaluates midsurface gap, outward normal, participant vertices, and weights (mjc_pairGap)."""
  if pt == int(FlexPairType.FLEX_VERT_TRI):
    d_val, cp, w_bary = _pt_tri_dist(p0, p1, p2, p3)
    return (
      d_val,
      _gap_normal(p0 - cp, d_val),
      idx,
      wp.vec4(1.0, -w_bary[0], -w_bary[1], -w_bary[2]),
      4,
    )
  if pt == int(FlexPairType.FLEX_EDGE_EDGE):
    d_val, cp1, cp2, s_val, t_val = _seg_seg_dist(p0, p1, p2, p3)
    return (
      d_val,
      _gap_normal(cp1 - cp2, d_val),
      idx,
      wp.vec4(1.0 - s_val, s_val, -(1.0 - t_val), -t_val),
      4,
    )
  if pt == int(FlexPairType.GEOM_CORNER_TRI):
    d_val, cp, w_bary = _pt_tri_dist(corner, p0, p1, p2)
    return (
      d_val - feat_rad,
      _gap_normal(corner - cp, d_val),
      wp.vec4i(idx[1], idx[2], idx[3], 0),
      wp.vec4(-w_bary[0], -w_bary[1], -w_bary[2], 0.0),
      3,
    )
  if pt == int(FlexPairType.GEOM_EDGE_EDGE):
    d_val, cp1, cp2, _s_val, t_val = _seg_seg_dist(eg0, eg1, p0, p1)
    return (
      d_val - feat_rad,
      _gap_normal(cp1 - cp2, d_val),
      wp.vec4i(idx[1], idx[2], 0, 0),
      wp.vec4(-(1.0 - t_val), -t_val, 0.0, 0.0),
      2,
    )
  if pt == int(FlexPairType.FLEX_VERT_GEOM):
    dd, n = _geom_point_dist_normal(
      mesh_vert,
      mesh_polynormal,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      gt,
      gsz,
      gp,
      gR,
      p0,
      va,
      pa,
      pn,
      float(1e30),
    )
    return dd, n, wp.vec4i(idx[0], 0, 0, 0), wp.vec4(1.0, 0.0, 0.0, 0.0), 1
  return float(1e30), wp.vec3(0.0, 0.0, 0.0), wp.vec4i(0, 0, 0, 0), wp.vec4(0.0, 0.0, 0.0, 0.0), 0


@wp.func
def _unpack_pair_geom(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  geom_corners: wp.array2d[wp.vec3],
  geom_edges: wp.array3d[wp.vec3],
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  gi: int,
) -> tuple[int, wp.vec3, float, wp.vec3, wp.mat33, wp.vec3, wp.vec3, wp.vec3, int, int, int]:
  """Unpacks static geom pose, size, feature radius, mesh addresses, and corner/edge endpoints."""
  gt = int(0)
  gsz = wp.vec3(0.0, 0.0, 0.0)
  feat_rad = float(0.0)
  gp = wp.vec3(0.0, 0.0, 0.0)
  gR = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
  va = int(0)
  pa = int(0)
  pn = int(0)
  if gi >= 0:
    gt = geom_type[gi]
    gsz = geom_size[worldid % geom_size.shape[0], gi]
    feat_rad = _feat_radius(gt, gsz)
    gp = geom_xpos_in[worldid, gi]
    gR = quat_to_mat(geom_xquat_in[worldid, gi])
    if gt == int(GeomType.MESH):
      mid = geom_dataid[worldid % geom_dataid.shape[0], gi]
      va = mesh_vertadr[mid]
      pa = mesh_polyadr[mid]
      pn = mesh_polynum[mid]
  corner = geom_corners[worldid, idx[0]] if pt == int(FlexPairType.GEOM_CORNER_TRI) else wp.vec3(0.0, 0.0, 0.0)
  eg0 = geom_edges[worldid, idx[0], 0] if pt == int(FlexPairType.GEOM_EDGE_EDGE) else wp.vec3(0.0, 0.0, 0.0)
  eg1 = geom_edges[worldid, idx[0], 1] if pt == int(FlexPairType.GEOM_EDGE_EDGE) else wp.vec3(0.0, 0.0, 0.0)
  return gt, gsz, feat_rad, gp, gR, corner, eg0, eg1, va, pa, pn


@wp.func
def eval_pair_gap(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  geom_corners: wp.array2d[wp.vec3],
  geom_edges: wp.array3d[wp.vec3],
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  gi: int,
  p0: wp.vec3,
  p1: wp.vec3,
  p2: wp.vec3,
  p3: wp.vec3,
) -> tuple[float, wp.vec3, wp.vec4i, wp.vec4, int]:
  """Unpacks static geom features and evaluates pair_gap at (p0, p1, p2, p3)."""
  gt, gsz, feat_rad, gp, gR, corner, eg0, eg1, va, pa, pn = _unpack_pair_geom(
    geom_type,
    geom_dataid,
    geom_size,
    mesh_vertadr,
    mesh_polynum,
    mesh_polyadr,
    geom_xpos_in,
    geom_xquat_in,
    geom_corners,
    geom_edges,
    worldid,
    pt,
    idx,
    gi,
  )
  return _pair_gap(
    mesh_vert,
    mesh_polynormal,
    mesh_polyvertadr,
    mesh_polyvertnum,
    mesh_polyvert,
    pt,
    idx,
    gt,
    gsz,
    feat_rad,
    gp,
    gR,
    corner,
    eg0,
    eg1,
    p0,
    p1,
    p2,
    p3,
    va,
    pa,
    pn,
  )


# Traversal stack for MuJoCo's balanced per-flex BVHs (depth ~ log2(nelem)).
_FLEX_BVH_STACK_SIZE: int = 32
_vec_bvh_stack = wp.types.vector(length=_FLEX_BVH_STACK_SIZE, dtype=int)


@wp.func
def _emit_cand(
  # In:
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  gi: int,
  dd: float,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  c = wp.atomic_add(ncand_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
  max_cand = cand_type_out.shape[1]
  if c >= max_cand:
    if warn_overflow and c == max_cand:
      wp.printf(
        "IPC candidate overflow - please increase nccdmax beyond %u or naccdmax beyond %u\n"
        "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
        max_cand,
        max_cand * ncand_out.shape[0],
      )
    wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.BROADPHASE))
    return
  cand_type_out[worldid, c] = pt
  cand_idx_out[worldid, c] = idx
  cand_geom_out[worldid, c] = gi
  cand_ld0_out[worldid, c] = dd


@wp.func
def _add_cand_geom(
  # In:
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  gi: int,
  dd: float,
  bo: float,
  band: float,
  reach: float,
  dl: wp.array2d[float],
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Applies mjc_addCand filtering for flex-geom pairs using precomputed vertex travel dl."""
  if dd >= bo + reach:
    return
  off, nv = pair_vert_range(pt)
  bound = dl[worldid, idx[off]]
  if nv > 1:
    bound = wp.max(bound, dl[worldid, idx[off + 1]])
  if nv > 2:
    bound = wp.max(bound, dl[worldid, idx[off + 2]])
  if dd >= bo + band + bound:
    return
  _emit_cand(
    worldid,
    pt,
    idx,
    gi,
    dd,
    warn_overflow,
    overflow_out,
    ncand_out,
    cand_type_out,
    cand_idx_out,
    cand_geom_out,
    cand_ld0_out,
  )


@wp.func
def _add_cand(
  # In:
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  gi: int,
  dd: float,
  bo: float,
  band: float,
  reach: float,
  dv0: wp.vec3,
  dv1: wp.vec3,
  dv2: wp.vec3,
  dv3: wp.vec3,
  dl: wp.array2d[float],
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Applies mjc_addCand filtering and emits flex-flex candidate to cand arrays."""
  if dd >= bo + reach or dd <= 0.0:
    return

  v0 = idx[0]
  v1 = idx[1]
  v2 = idx[2]
  v3 = idx[3]
  dl0 = dl[worldid, v0]
  dl1 = dl[worldid, v1]
  dl2 = dl[worldid, v2]
  dl3 = dl[worldid, v3]
  dl_upper = (
    dl0 + wp.max(dl1, wp.max(dl2, dl3)) if pt == int(FlexPairType.FLEX_VERT_TRI) else wp.max(dl0, dl1) + wp.max(dl2, dl3)
  )
  if dd >= bo + band + dl_upper + 1e-6:
    return

  bound = (
    wp.max(wp.length(dv1 - dv0), wp.max(wp.length(dv2 - dv0), wp.length(dv3 - dv0)))
    if pt == int(FlexPairType.FLEX_VERT_TRI)
    else wp.max(wp.max(wp.length(dv0 - dv2), wp.length(dv0 - dv3)), wp.max(wp.length(dv1 - dv2), wp.length(dv1 - dv3)))
  )
  if dd >= bo + band + bound:
    return

  _emit_cand(
    worldid,
    pt,
    idx,
    gi,
    dd,
    warn_overflow,
    overflow_out,
    ncand_out,
    cand_type_out,
    cand_idx_out,
    cand_geom_out,
    cand_ld0_out,
  )


@wp.func
def _flex_vert_tri_leaf(
  # Model:
  flex_vertbodyid: wp.array[int],
  # In:
  rad: wp.array[float],
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  dl: wp.array2d[float],
  ghat: float,
  worldid: int,
  v: int,
  bv: int,
  p0: wp.vec3,
  dv0: wp.vec3,
  r1: float,
  dl_v: float,
  fsweep_f2: float,
  v0: int,
  v1: int,
  v2: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Tests vertex v against triangle (v0, v1, v2) after flex-pair filtering."""
  if v == v0 or v == v1 or v == v2:
    return
  if bv >= 0 and (bv == flex_vertbodyid[v0] or bv == flex_vertbodyid[v1] or bv == flex_vertbodyid[v2]):
    return
  r_v0 = rad[v0]
  bo = r1 + r_v0
  band = wp.min(ghat, wp.min(r1, r_v0))
  raw_reach = band + dl_v + fsweep_f2
  reach = raw_reach + 1e-6 * wp.abs(raw_reach) + 1e-6
  p1 = x[worldid, v0]
  p2 = x[worldid, v1]
  p3 = x[worldid, v2]
  tri_lo = wp.min(wp.min(p1, p2), p3)
  tri_hi = wp.max(wp.max(p1, p2), p3)
  if _aabb_separated(p0, p0, tri_lo, tri_hi, bo + reach):
    return
  dv1 = dto[worldid, v0] - dfrom[worldid, v0]
  dv2 = dto[worldid, v1] - dfrom[worldid, v1]
  dv3 = dto[worldid, v2] - dfrom[worldid, v2]
  # Relative-frame directional swept-AABB pre-cull matching C sweptAABBFFSep
  if _swept_aabb_separated(p0, p0, tri_lo, tri_hi, bo + band, 0.0):
    q1 = p1 + (dv1 - dv0)
    q2 = p2 + (dv2 - dv0)
    q3 = p3 + (dv3 - dv0)
    if (
      _vec3_isfinite(p0)
      and _vec3_isfinite(p1)
      and _vec3_isfinite(q1)
      and _vec3_isfinite(p2)
      and _vec3_isfinite(q2)
      and _vec3_isfinite(p3)
      and _vec3_isfinite(q3)
    ):
      tlo = wp.min(tri_lo, wp.min(wp.min(q1, q2), q3))
      thi = wp.max(tri_hi, wp.max(wp.max(q1, q2), q3))
      scale = _vec3_l1(p0) + _vec3_l1(tlo) + _vec3_l1(thi) + _vec3_l1(dv0)
      if _swept_aabb_separated(p0, p0, tlo, thi, bo + band, scale):
        return
  dd, _cp, _w = _pt_tri_dist(p0, p1, p2, p3)
  _add_cand(
    worldid,
    int(FlexPairType.FLEX_VERT_TRI),
    wp.vec4i(v, v0, v1, v2),
    -1,
    dd,
    bo,
    band,
    reach,
    dv0,
    dv1,
    dv2,
    dv3,
    dl,
    warn_overflow,
    overflow_out,
    ncand_out,
    cand_type_out,
    cand_idx_out,
    cand_geom_out,
    cand_ld0_out,
  )


@wp.func
def _flex_edge_edge_leaf(
  # Model:
  flex_vertbodyid: wp.array[int],
  # In:
  rad: wp.array[float],
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  dl: wp.array2d[float],
  ghat: float,
  worldid: int,
  a1: int,
  b1: int,
  ba1: int,
  bb1: int,
  p0: wp.vec3,
  p1: wp.vec3,
  dv0: wp.vec3,
  dv1: wp.vec3,
  elo: wp.vec3,
  ehi: wp.vec3,
  r1: float,
  dl_e: float,
  fsweep_f2: float,
  a2: int,
  b2: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Tests edge (a1, b1) against edge (a2, b2) after flex-pair filtering."""
  if a1 == a2 or a1 == b2 or b1 == a2 or b1 == b2:
    return
  if ba1 >= 0 or bb1 >= 0:
    ba2 = flex_vertbodyid[a2]
    bb2 = flex_vertbodyid[b2]
    if (ba1 >= 0 and (ba1 == ba2 or ba1 == bb2)) or (bb1 >= 0 and (bb1 == ba2 or bb1 == bb2)):
      return
  r_a2 = rad[a2]
  bo = r1 + r_a2
  band = wp.min(ghat, wp.min(r1, r_a2))
  raw_reach = band + dl_e + fsweep_f2
  reach = raw_reach + 1e-6 * wp.abs(raw_reach) + 1e-6
  p2 = x[worldid, a2]
  p3 = x[worldid, b2]
  e2_lo = wp.min(p2, p3)
  e2_hi = wp.max(p2, p3)
  if _aabb_separated(elo, ehi, e2_lo, e2_hi, bo + reach):
    return
  dv2 = dto[worldid, a2] - dfrom[worldid, a2]
  dv3 = dto[worldid, b2] - dfrom[worldid, b2]
  # Relative-frame directional swept-AABB pre-cull matching C sweptAABBFFSep, plus world-space
  # swept-AABB check so stretching/rotating edges match the world-space swept BVH exactly
  if _swept_aabb_separated(elo, ehi, e2_lo, e2_hi, bo + band, 0.0):
    q1 = p1 + (dv1 - dv0)
    q2 = p2 + (dv2 - dv0)
    q3 = p3 + (dv3 - dv0)
    if (
      _vec3_isfinite(p0)
      and _vec3_isfinite(p1)
      and _vec3_isfinite(q1)
      and _vec3_isfinite(p2)
      and _vec3_isfinite(q2)
      and _vec3_isfinite(p3)
      and _vec3_isfinite(q3)
    ):
      lo1_s = wp.min(elo, q1)
      hi1_s = wp.max(ehi, q1)
      lo2_s = wp.min(e2_lo, wp.min(q2, q3))
      hi2_s = wp.max(e2_hi, wp.max(q2, q3))
      scale = _vec3_l1(lo1_s) + _vec3_l1(hi1_s) + _vec3_l1(lo2_s) + _vec3_l1(hi2_s) + _vec3_l1(dv0)
      if _swept_aabb_separated(lo1_s, hi1_s, lo2_s, hi2_s, bo + band, scale):
        return
      qw0 = p0 + dv0
      qw1 = p1 + dv1
      qw2 = p2 + dv2
      qw3 = p3 + dv3
      if _vec3_isfinite(qw0) and _vec3_isfinite(qw1) and _vec3_isfinite(qw2) and _vec3_isfinite(qw3):
        wlo1 = wp.min(elo, wp.min(qw0, qw1))
        whi1 = wp.max(ehi, wp.max(qw0, qw1))
        wlo2 = wp.min(e2_lo, wp.min(qw2, qw3))
        whi2 = wp.max(e2_hi, wp.max(qw2, qw3))
        wscale = _vec3_l1(wlo1) + _vec3_l1(whi1) + _vec3_l1(wlo2) + _vec3_l1(whi2)
        if _swept_aabb_separated(wlo1, whi1, wlo2, whi2, bo + band, wscale):
          return
  dd, _cp1, _cp2, _s, _t = _seg_seg_dist(p0, p1, p2, p3)
  _add_cand(
    worldid,
    int(FlexPairType.FLEX_EDGE_EDGE),
    wp.vec4i(a1, b1, a2, b2),
    -1,
    dd,
    bo,
    band,
    reach,
    dv0,
    dv1,
    dv2,
    dv3,
    dl,
    warn_overflow,
    overflow_out,
    ncand_out,
    cand_type_out,
    cand_idx_out,
    cand_geom_out,
    cand_ld0_out,
  )


@wp.func
def _flex_vert_tri_pair(
  # Model:
  opt_enableflags: int,
  flex_contype: wp.array[int],
  flex_conaffinity: wp.array[int],
  flex_selfcollide: wp.array[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_shellnum: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  ipc_tri: wp.array[wp.vec3i],
  ipc_vert_is_surf: wp.array[bool],
  ipc_vert_cell_lo: wp.array[wp.vec3i],
  ipc_vert_cell_hi: wp.array[wp.vec3i],
  # In:
  rad: wp.array[float],
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  dl: wp.array2d[float],
  fsweep: wp.array2d[float],
  ghat: float,
  worldid: int,
  v: int,
  t: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Tests IPC surface vertex v against surface triangle t and emits a FLEX_VERT_TRI candidate."""
  if not ipc_vert_is_surf[v]:
    return
  tri = ipc_tri[t]
  v0 = tri[0]
  v1 = tri[1]
  v2 = tri[2]
  if v == v0 or v == v1 or v == v2:
    return
  f1 = flex_vertflexid[v]
  f2 = flex_vertflexid[v0]
  if not ipc_owns_flex_flex(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f1, f2):
    return
  fc1 = flex_contype[f1]
  fa1 = flex_conaffinity[f1]
  if f1 == f2:
    if flex_selfcollide[f1] == 0 or (fc1 & fa1) == 0 or _self_interp_skip(flex_interp, flex_cellnum, f1):
      return
    if flex_interp[f1] > 0:
      vlo = ipc_vert_cell_lo[v]
      vhi = ipc_vert_cell_hi[v]
      if (
        _cell_range_shared(vlo, vhi, ipc_vert_cell_lo[v0], ipc_vert_cell_hi[v0])
        or _cell_range_shared(vlo, vhi, ipc_vert_cell_lo[v1], ipc_vert_cell_hi[v1])
        or _cell_range_shared(vlo, vhi, ipc_vert_cell_lo[v2], ipc_vert_cell_hi[v2])
      ):
        return
  elif _mask_filtered(fc1, fa1, flex_contype[f2], flex_conaffinity[f2]):
    return

  bv = flex_vertbodyid[v]
  if bv >= 0 and (bv == flex_vertbodyid[v0] or bv == flex_vertbodyid[v1] or bv == flex_vertbodyid[v2]):
    return
  p0 = x[worldid, v]
  r1 = rad[v]
  r_v0 = rad[v0]
  bo = r1 + r_v0
  band = wp.min(ghat, wp.min(r1, r_v0))
  dl_v = dl[worldid, v]
  fsweep_f2 = fsweep[worldid, f2]
  raw_reach = band + dl_v + fsweep_f2
  reach = raw_reach + 1e-6 * wp.abs(raw_reach) + 1e-6
  p1 = x[worldid, v0]
  p2 = x[worldid, v1]
  p3 = x[worldid, v2]
  if _aabb_separated(p0, p0, wp.min(wp.min(p1, p2), p3), wp.max(wp.max(p1, p2), p3), bo + reach):
    return

  _flex_vert_tri_leaf(
    flex_vertbodyid,
    rad,
    x,
    dfrom,
    dto,
    dl,
    ghat,
    worldid,
    v,
    bv,
    p0,
    dto[worldid, v] - dfrom[worldid, v],
    r1,
    dl_v,
    fsweep_f2,
    v0,
    v1,
    v2,
    warn_overflow,
    overflow_out,
    ncand_out,
    cand_type_out,
    cand_idx_out,
    cand_geom_out,
    cand_ld0_out,
  )


@wp.func
def _flex_edge_edge_pair(
  # Model:
  opt_enableflags: int,
  flex_contype: wp.array[int],
  flex_conaffinity: wp.array[int],
  flex_selfcollide: wp.array[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_elemnum: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  ipc_edge: wp.array[wp.vec2i],
  ipc_vert_cell_lo: wp.array[wp.vec3i],
  ipc_vert_cell_hi: wp.array[wp.vec3i],
  # In:
  rad: wp.array[float],
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  dl: wp.array2d[float],
  fsweep: wp.array2d[float],
  ghat: float,
  worldid: int,
  e1: int,
  e2: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Tests IPC surface edges e1 < e2 and emits a FLEX_EDGE_EDGE candidate when non-adjacent."""
  ev1 = ipc_edge[e1]
  a1 = ev1[0]
  b1 = ev1[1]
  ev2 = ipc_edge[e2]
  a2 = ev2[0]
  b2 = ev2[1]
  if a1 == a2 or a1 == b2 or b1 == a2 or b1 == b2:
    return
  f1 = flex_vertflexid[a1]
  f2 = flex_vertflexid[a2]
  if not ipc_owns_flex_flex(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f1, f2):
    return
  if flex_elemnum[f1] <= 0 or flex_elemnum[f2] <= 0:
    return
  fc1 = flex_contype[f1]
  fa1 = flex_conaffinity[f1]
  if f1 == f2:
    if flex_selfcollide[f1] == 0 or (fc1 & fa1) == 0 or _self_interp_skip(flex_interp, flex_cellnum, f1):
      return
    if flex_interp[f1] > 0:
      la1 = ipc_vert_cell_lo[a1]
      ha1 = ipc_vert_cell_hi[a1]
      lb1 = ipc_vert_cell_lo[b1]
      hb1 = ipc_vert_cell_hi[b1]
      la2 = ipc_vert_cell_lo[a2]
      ha2 = ipc_vert_cell_hi[a2]
      lb2 = ipc_vert_cell_lo[b2]
      hb2 = ipc_vert_cell_hi[b2]
      if (
        _cell_range_shared(la1, ha1, la2, ha2)
        or _cell_range_shared(la1, ha1, lb2, hb2)
        or _cell_range_shared(lb1, hb1, la2, ha2)
        or _cell_range_shared(lb1, hb1, lb2, hb2)
      ):
        return
  elif _mask_filtered(fc1, fa1, flex_contype[f2], flex_conaffinity[f2]):
    return

  ba1 = flex_vertbodyid[a1]
  bb1 = flex_vertbodyid[b1]
  if ba1 >= 0 or bb1 >= 0:
    ba2 = flex_vertbodyid[a2]
    bb2 = flex_vertbodyid[b2]
    if (ba1 >= 0 and (ba1 == ba2 or ba1 == bb2)) or (bb1 >= 0 and (bb1 == ba2 or bb1 == bb2)):
      return
  p0 = x[worldid, a1]
  p1 = x[worldid, b1]
  elo = wp.min(p0, p1)
  ehi = wp.max(p0, p1)
  r1 = rad[a1]
  r_a2 = rad[a2]
  bo = r1 + r_a2
  band = wp.min(ghat, wp.min(r1, r_a2))
  dl_e = wp.max(dl[worldid, a1], dl[worldid, b1])
  fsweep_f2 = fsweep[worldid, f2]
  raw_reach = band + dl_e + fsweep_f2
  reach = raw_reach + 1e-6 * wp.abs(raw_reach) + 1e-6
  p2 = x[worldid, a2]
  p3 = x[worldid, b2]
  if _aabb_separated(elo, ehi, wp.min(p2, p3), wp.max(p2, p3), bo + reach):
    return
  _flex_edge_edge_leaf(
    flex_vertbodyid,
    rad,
    x,
    dfrom,
    dto,
    dl,
    ghat,
    worldid,
    a1,
    b1,
    ba1,
    bb1,
    p0,
    p1,
    dto[worldid, a1] - dfrom[worldid, a1],
    dto[worldid, b1] - dfrom[worldid, b1],
    elo,
    ehi,
    r1,
    dl_e,
    fsweep_f2,
    a2,
    b2,
    warn_overflow,
    overflow_out,
    ncand_out,
    cand_type_out,
    cand_idx_out,
    cand_geom_out,
    cand_ld0_out,
  )


@wp.func
def _unit_sep_normal(n: wp.vec3) -> tuple[bool, wp.vec3]:
  """Validates and renormalizes a candidate unit separating normal."""
  n2 = wp.dot(n, n)
  if not wp.isfinite(n2) or n2 < 0.99 or n2 > 1.01:
    return False, wp.vec3(0.0, 0.0, 0.0)
  nu = n / wp.sqrt(n2)
  if not _vec3_isfinite(nu):
    return False, wp.vec3(0.0, 0.0, 0.0)
  return True, nu


@wp.func
def _pt_tri_sep(
  # In:
  n: wp.vec3,
  p: wp.vec3,
  a: wp.vec3,
  b: wp.vec3,
  c: wp.vec3,
  feat_rad: float,
) -> tuple[float, float]:
  """Certified lower bound g_n on point-triangle surface gap along unit normal n."""
  eps = float(1.1920929e-7)
  r0 = a - p
  r1 = b - p
  r2 = c - p
  d0 = wp.dot(n, r0)
  d1 = wp.dot(n, r1)
  d2 = wp.dot(n, r2)
  if not (wp.isfinite(d0) and wp.isfinite(d1) and wp.isfinite(d2)):
    return float(-1e30), float(0.0)
  mx = wp.max(d0, wp.max(d1, d2))
  span = wp.max(_vec3_l1(r0), wp.max(_vec3_l1(r1), _vec3_l1(r2)))
  pscale = wp.max(wp.max(_vec3_l1(p), _vec3_l1(a)), wp.max(_vec3_l1(b), _vec3_l1(c)))
  slack = 16.0 * eps * (span + feat_rad) + 4.0 * eps * pscale
  gn = -mx - feat_rad - slack
  if not wp.isfinite(gn):
    return float(-1e30), float(0.0)
  return gn, slack


@wp.func
def _certify_pt_tri(
  # In:
  n: wp.vec3,
  p: wp.vec3,
  a: wp.vec3,
  b: wp.vec3,
  c: wp.vec3,
  is_interior: bool,
  g: float,
  feat_rad: float,
) -> tuple[float, wp.vec3, float]:
  """Certifies point-triangle separating normal (trying oriented face normal on interior hits)."""
  ok, n_best = _unit_sep_normal(n)
  gn = float(-1e30)
  slack = float(0.0)
  if ok:
    gn, slack = _pt_tri_sep(n_best, p, a, b, c, feat_rad)
  if is_interior:
    nf = wp.cross(b - a, c - a)
    nf2 = wp.dot(nf, nf)
    if wp.isfinite(nf2) and nf2 > 0.0:
      nf = nf / wp.sqrt(nf2)
      if wp.dot(nf, p - a) < 0.0:
        nf = -nf
      f_ok, nf_u = _unit_sep_normal(nf)
      if f_ok:
        gnf, sf = _pt_tri_sep(nf_u, p, a, b, c, feat_rad)
        if gnf > gn:
          gn = gnf
          n_best = nf_u
          slack = sf
  return wp.min(gn, g), n_best, slack


@wp.func
def _certify_seg_seg(
  # In:
  n: wp.vec3,
  a0: wp.vec3,
  a1: wp.vec3,
  b0: wp.vec3,
  b1: wp.vec3,
  g: float,
  feat_rad: float,
) -> tuple[float, wp.vec3, float]:
  """Certifies segment-segment separating normal ([b0, b1] -> [a0, a1])."""
  eps = float(1.1920929e-7)
  ok, nu = _unit_sep_normal(n)
  if not ok:
    return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)
  ra1 = a1 - a0
  rb0 = b0 - a0
  rb1 = b1 - a0
  da1 = wp.dot(nu, ra1)
  db0 = wp.dot(nu, rb0)
  db1 = wp.dot(nu, rb1)
  if not (wp.isfinite(da1) and wp.isfinite(db0) and wp.isfinite(db1)):
    return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)
  mn_a = wp.min(0.0, da1)
  mx_b = wp.max(db0, db1)
  span = wp.max(_vec3_l1(ra1), wp.max(_vec3_l1(rb0), _vec3_l1(rb1)))
  pscale = wp.max(wp.max(_vec3_l1(a0), _vec3_l1(a1)), wp.max(_vec3_l1(b0), _vec3_l1(b1)))
  slack = 16.0 * eps * (span + feat_rad) + 4.0 * eps * pscale
  gn = (mn_a - mx_b) - feat_rad - slack
  if not wp.isfinite(gn):
    return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)
  return wp.min(gn, g), nu, slack


@wp.func
def _certify_geom(
  # In:
  n: wp.vec3,
  gt: int,
  gsz: wp.vec3,
  gp: wp.vec3,
  gR: wp.mat33,
  p: wp.vec3,
  g: float,
) -> tuple[float, wp.vec3, float]:
  """Certifies point-vs-closed-form-convex-geom separating normal."""
  eps = float(1.1920929e-7)
  nc = gR[:, 2] if gt == int(GeomType.PLANE) else n
  ok, nu = _unit_sep_normal(nc)
  if not ok:
    return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)
  diff = p - gp
  proj = wp.dot(nu, diff)
  span = _vec3_l1(diff)
  pscale = wp.max(_vec3_l1(p), _vec3_l1(gp))
  sup = float(0.0)
  if gt == int(GeomType.SPHERE):
    sup = gsz[0]
    span += gsz[0]
  elif gt == int(GeomType.CAPSULE):
    nl = wp.transpose(gR) * nu
    sup = gsz[0] + gsz[1] * wp.abs(nl[2])
    span += gsz[0] + gsz[1]
  elif gt == int(GeomType.BOX):
    nl = wp.transpose(gR) * nu
    sup = gsz[0] * wp.abs(nl[0]) + gsz[1] * wp.abs(nl[1]) + gsz[2] * wp.abs(nl[2])
    span += gsz[0] + gsz[1] + gsz[2]
  elif gt != int(GeomType.PLANE):
    return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)
  slack = 16.0 * eps * span + 4.0 * eps * pscale
  gn = proj - sup - slack
  if not wp.isfinite(gn):
    return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)
  return wp.min(gn, g), nu, slack


@wp.func
def _certify_pair_sep(
  # In:
  pt: int,
  gt: int,
  gsz: wp.vec3,
  feat_rad: float,
  gp: wp.vec3,
  gR: wp.mat33,
  corner: wp.vec3,
  eg0: wp.vec3,
  eg1: wp.vec3,
  p0: wp.vec3,
  p1: wp.vec3,
  p2: wp.vec3,
  p3: wp.vec3,
  g: float,
  n: wp.vec3,
  lcw: wp.vec4,
) -> tuple[float, wp.vec3, float]:
  """Dispatches separating-hyperplane certification for all closed-form convex pair types."""
  if pt == int(FlexPairType.FLEX_VERT_TRI):
    is_int = lcw[1] < 0.0 and lcw[2] < 0.0 and lcw[3] < 0.0
    return _certify_pt_tri(n, p0, p1, p2, p3, is_int, g, 0.0)
  if pt == int(FlexPairType.FLEX_EDGE_EDGE):
    return _certify_seg_seg(n, p0, p1, p2, p3, g, 0.0)
  if pt == int(FlexPairType.GEOM_CORNER_TRI):
    is_int = lcw[0] < 0.0 and lcw[1] < 0.0 and lcw[2] < 0.0
    return _certify_pt_tri(n, corner, p0, p1, p2, is_int, g, feat_rad)
  if pt == int(FlexPairType.GEOM_EDGE_EDGE):
    return _certify_seg_seg(n, eg0, eg1, p0, p1, g, feat_rad)
  if pt == int(FlexPairType.FLEX_VERT_GEOM):
    return _certify_geom(n, gt, gsz, gp, gR, p0, g)
  return float(-1e30), wp.vec3(0.0, 0.0, 0.0), float(0.0)


@wp.func
def _dir_closing_rate(
  # In:
  pt: int,
  n: wp.vec3,
  dx0: wp.vec3,
  dx1: wp.vec3,
  dx2: wp.vec3,
  dx3: wp.vec3,
) -> tuple[bool, float]:
  """Directed upper bound on gap-shrink rate along certified unit normal n (matching C)."""
  n2 = wp.dot(n, n)
  if not wp.isfinite(n2) or n2 < 0.99 or n2 > 1.01:
    return False, float(0.0)
  l_dir = float(0.0)
  dx_scale = float(0.0)
  if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.FLEX_EDGE_EDGE):
    if not (_vec3_isfinite(dx0) and _vec3_isfinite(dx1) and _vec3_isfinite(dx2) and _vec3_isfinite(dx3)):
      return False, float(0.0)
    dx_scale = wp.max(wp.max(_vec3_l1(dx0), _vec3_l1(dx1)), wp.max(_vec3_l1(dx2), _vec3_l1(dx3)))
    d1 = wp.dot(n, dx1 - dx0)
    d2 = wp.dot(n, dx2 - dx0)
    d3 = wp.dot(n, dx3 - dx0)
    if not (wp.isfinite(d1) and wp.isfinite(d2) and wp.isfinite(d3)):
      return False, float(0.0)
    if pt == int(FlexPairType.FLEX_VERT_TRI):
      l_dir = wp.max(d1, wp.max(d2, d3))
    else:
      l_dir = wp.max(d2, d3) - wp.min(0.0, d1)
  elif pt == int(FlexPairType.FLEX_VERT_GEOM):
    if not _vec3_isfinite(dx0):
      return False, float(0.0)
    dx_scale = _vec3_l1(dx0)
    l_dir = -wp.dot(n, dx0)
    if not wp.isfinite(l_dir):
      return False, float(0.0)
  elif pt == int(FlexPairType.GEOM_CORNER_TRI):
    if not (_vec3_isfinite(dx0) and _vec3_isfinite(dx1) and _vec3_isfinite(dx2)):
      return False, float(0.0)
    dx_scale = wp.max(_vec3_l1(dx0), wp.max(_vec3_l1(dx1), _vec3_l1(dx2)))
    d0 = wp.dot(n, dx0)
    d1 = wp.dot(n, dx1)
    d2 = wp.dot(n, dx2)
    if not (wp.isfinite(d0) and wp.isfinite(d1) and wp.isfinite(d2)):
      return False, float(0.0)
    l_dir = wp.max(d0, wp.max(d1, d2))
  elif pt == int(FlexPairType.GEOM_EDGE_EDGE):
    if not (_vec3_isfinite(dx0) and _vec3_isfinite(dx1)):
      return False, float(0.0)
    dx_scale = wp.max(_vec3_l1(dx0), _vec3_l1(dx1))
    d0 = wp.dot(n, dx0)
    d1 = wp.dot(n, dx1)
    if not (wp.isfinite(d0) and wp.isfinite(d1)):
      return False, float(0.0)
    l_dir = wp.max(d0, d1)
  else:
    return False, float(0.0)
  l_eff = l_dir + 16.0 * 1.1920929e-7 * dx_scale
  if not wp.isfinite(l_eff):
    return False, float(0.0)
  return True, wp.max(0.0, l_eff)


@wp.func
def _swept_tri_aabb(
  # In:
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  worldid: int,
  tri: wp.vec3i,
) -> tuple[bool, wp.vec3, wp.vec3]:
  """Computes (is_finite, lo, hi) for a triangle swept along x + t*(dto - dfrom)."""
  p0 = x[worldid, tri[0]]
  p1 = x[worldid, tri[1]]
  p2 = x[worldid, tri[2]]
  q0 = p0 + (dto[worldid, tri[0]] - dfrom[worldid, tri[0]])
  q1 = p1 + (dto[worldid, tri[1]] - dfrom[worldid, tri[1]])
  q2 = p2 + (dto[worldid, tri[2]] - dfrom[worldid, tri[2]])
  if (
    _vec3_isfinite(p0)
    and _vec3_isfinite(p1)
    and _vec3_isfinite(p2)
    and _vec3_isfinite(q0)
    and _vec3_isfinite(q1)
    and _vec3_isfinite(q2)
  ):
    lo = wp.min(wp.min(wp.min(p0, p1), p2), wp.min(wp.min(q0, q1), q2))
    hi = wp.max(wp.max(wp.max(p0, p1), p2), wp.max(wp.max(q0, q1), q2))
    return True, lo, hi
  return False, wp.vec3(-1e30, -1e30, -1e30), wp.vec3(1e30, 1e30, 1e30)


@wp.kernel
def ipc_init_geom_features_kernel(
  # Model:
  ngeom: int,
  nmesh: int,
  body_weldid: wp.array[int],
  geom_type: wp.array[int],
  geom_contype: wp.array[int],
  geom_conaffinity: wp.array[int],
  geom_bodyid: wp.array[int],
  geom_dataid: wp.array2d[int],
  mesh_vertadr: wp.array[int],
  mesh_vertnum: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  # Out:
  ngv_out: wp.array[int],
  nge_out: wp.array[int],
  geom_corner_loc_out: wp.array2d[wp.vec3],
  corner_geom_out: wp.array2d[int],
  geom_edge_loc_out: wp.array3d[wp.vec3],
  edge_geom_out: wp.array2d[int],
):
  """Extracts local-space corners and edges of static supported geoms once per model."""
  worldid = wp.tid()
  max_c = geom_corner_loc_out.shape[1]
  max_e = geom_edge_loc_out.shape[1]
  ngv = int(0)
  nge = int(0)

  for gi in range(ngeom):
    if body_weldid[geom_bodyid[gi]] != 0:
      continue
    if geom_contype[gi] == 0 and geom_conaffinity[gi] == 0:
      continue

    gt = geom_type[gi]
    if gt == int(GeomType.SPHERE):
      if ngv < max_c:
        geom_corner_loc_out[worldid, ngv] = wp.vec3(0.0, 0.0, 0.0)
        corner_geom_out[worldid, ngv] = gi
      ngv += 1
    elif gt == int(GeomType.CAPSULE):
      if ngv < max_c:
        geom_corner_loc_out[worldid, ngv] = wp.vec3(0.0, 0.0, -1.0)
        corner_geom_out[worldid, ngv] = gi
      ngv += 1
      if ngv < max_c:
        geom_corner_loc_out[worldid, ngv] = wp.vec3(0.0, 0.0, 1.0)
        corner_geom_out[worldid, ngv] = gi
      ngv += 1
      if nge < max_e:
        geom_edge_loc_out[worldid, nge, 0] = wp.vec3(0.0, 0.0, -1.0)
        geom_edge_loc_out[worldid, nge, 1] = wp.vec3(0.0, 0.0, 1.0)
        edge_geom_out[worldid, nge] = gi
      nge += 1
    elif gt == int(GeomType.BOX):
      for ix in range(2):
        sx = -1.0 if ix == 0 else 1.0
        for iy in range(2):
          sy = -1.0 if iy == 0 else 1.0
          for iz in range(2):
            sz = -1.0 if iz == 0 else 1.0
            if ngv < max_c:
              geom_corner_loc_out[worldid, ngv] = wp.vec3(sx, sy, sz)
              corner_geom_out[worldid, ngv] = gi
            ngv += 1
      for axis in range(3):
        for i1 in range(2):
          s1 = -1.0 if i1 == 0 else 1.0
          for i2 in range(2):
            s2 = -1.0 if i2 == 0 else 1.0
            if nge < max_e:
              lo = wp.vec3(0.0, 0.0, 0.0)
              hi = wp.vec3(0.0, 0.0, 0.0)
              if axis == 0:
                lo = wp.vec3(-1.0, s1, s2)
                hi = wp.vec3(1.0, s1, s2)
              elif axis == 1:
                lo = wp.vec3(s2, -1.0, s1)
                hi = wp.vec3(s2, 1.0, s1)
              else:
                lo = wp.vec3(s1, s2, -1.0)
                hi = wp.vec3(s1, s2, 1.0)
              geom_edge_loc_out[worldid, nge, 0] = lo
              geom_edge_loc_out[worldid, nge, 1] = hi
              edge_geom_out[worldid, nge] = gi
            nge += 1
    elif gt == int(GeomType.MESH) and nmesh > 0:
      mid = geom_dataid[worldid % geom_dataid.shape[0], gi]
      if mid < 0:
        continue
      mv_num = mesh_vertnum[mid]
      mv_adr = mesh_vertadr[mid]
      for i in range(mv_num):
        if ngv + i < max_c:
          geom_corner_loc_out[worldid, ngv + i] = mesh_vert[mv_adr + i]
          corner_geom_out[worldid, ngv + i] = gi
      ngv += mv_num
      pn = mesh_polynum[mid]
      pa = mesh_polyadr[mid]
      for p in range(pn):
        adr = mesh_polyvertadr[pa + p]
        nvp = mesh_polyvertnum[pa + p]
        for j in range(nvp):
          a = mesh_polyvert[adr + j]
          next_j = (j + 1) if (j + 1) < nvp else 0
          b = mesh_polyvert[adr + next_j]
          if a < b:
            if nge < max_e:
              geom_edge_loc_out[worldid, nge, 0] = mesh_vert[mv_adr + a]
              geom_edge_loc_out[worldid, nge, 1] = mesh_vert[mv_adr + b]
              edge_geom_out[worldid, nge] = gi
            nge += 1

  ngv_out[worldid] = ngv
  nge_out[worldid] = nge


@cache_kernel
def _ipc_update_geom_features_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    geom_type: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    # In:
    ngv: wp.array[int],
    nge: wp.array[int],
    geom_corner_loc: wp.array2d[wp.vec3],
    corner_geom: wp.array2d[int],
    geom_edge_loc: wp.array3d[wp.vec3],
    edge_geom: wp.array2d[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    geom_corners_out: wp.array2d[wp.vec3],
    geom_edges_out: wp.array3d[wp.vec3],
  ):
    """Transforms static geom corners and edges into world space (mjc_GeomVerts, mjc_GeomEdges)."""
    worldid, idx = wp.tid()
    max_c = geom_corners_out.shape[1]
    max_e = geom_edges_out.shape[1]
    ngv_raw = ngv[worldid]
    nge_raw = nge[worldid]
    if idx == 0 and (ngv_raw > max_c or nge_raw > max_e):
      if wp.static(bool(warn_overflow & OverflowType.BROADPHASE)):
        wp.printf(
          "IPC static geom feature overflow (ngv=%u/%u, nge=%u/%u)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
          ngv_raw,
          max_c,
          nge_raw,
          max_e,
        )
      wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.BROADPHASE))

    ngv_w = wp.min(ngv_raw, max_c)
    nge_w = wp.min(nge_raw, max_e)

    sz_w = worldid % geom_size.shape[0]
    if idx < ngv_w:
      gi = corner_geom[worldid, idx]
      gt = geom_type[gi]
      gp = geom_xpos_in[worldid, gi]
      gR = quat_to_mat(geom_xquat_in[worldid, gi])
      loc = geom_corner_loc[worldid, idx]
      if gt == int(GeomType.CAPSULE):
        gsz = geom_size[sz_w, gi]
        loc = wp.vec3(0.0, 0.0, loc[2] * gsz[1])
      elif gt == int(GeomType.BOX):
        gsz = geom_size[sz_w, gi]
        loc = wp.vec3(loc[0] * gsz[0], loc[1] * gsz[1], loc[2] * gsz[2])
      geom_corners_out[worldid, idx] = gp + gR * loc

    if idx < nge_w:
      gi = edge_geom[worldid, idx]
      gt = geom_type[gi]
      gp = geom_xpos_in[worldid, gi]
      gR = quat_to_mat(geom_xquat_in[worldid, gi])
      loc0 = geom_edge_loc[worldid, idx, 0]
      loc1 = geom_edge_loc[worldid, idx, 1]
      if gt == int(GeomType.CAPSULE):
        gsz = geom_size[sz_w, gi]
        loc0 = wp.vec3(0.0, 0.0, loc0[2] * gsz[1])
        loc1 = wp.vec3(0.0, 0.0, loc1[2] * gsz[1])
      elif gt == int(GeomType.BOX):
        gsz = geom_size[sz_w, gi]
        loc0 = wp.vec3(loc0[0] * gsz[0], loc0[1] * gsz[1], loc0[2] * gsz[2])
        loc1 = wp.vec3(loc1[0] * gsz[0], loc1[1] * gsz[1], loc1[2] * gsz[2])
      geom_edges_out[worldid, idx, 0] = gp + gR * loc0
      geom_edges_out[worldid, idx, 1] = gp + gR * loc1

  return kernel


@wp.kernel
def _ipc_update_geom_aabbs_kernel(
  # Model:
  geom_aabb: wp.array3d[wp.vec3],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # Out:
  geom_aabb_min_out: wp.array2d[wp.vec3],
  geom_aabb_max_out: wp.array2d[wp.vec3],
):
  """Computes world-space AABBs for all geoms."""
  worldid, gi = wp.tid()
  gp = geom_xpos_in[worldid, gi]
  gR = quat_to_mat(geom_xquat_in[worldid, gi])
  aabb_w = worldid % geom_aabb.shape[0]
  la_center = geom_aabb[aabb_w, gi, 0]
  la_half = geom_aabb[aabb_w, gi, 1]
  wc = gp + gR * la_center
  wh = wp.vec3(
    wp.abs(gR[0, 0]) * la_half[0] + wp.abs(gR[0, 1]) * la_half[1] + wp.abs(gR[0, 2]) * la_half[2],
    wp.abs(gR[1, 0]) * la_half[0] + wp.abs(gR[1, 1]) * la_half[1] + wp.abs(gR[1, 2]) * la_half[2],
    wp.abs(gR[2, 0]) * la_half[0] + wp.abs(gR[2, 1]) * la_half[1] + wp.abs(gR[2, 2]) * la_half[2],
  )
  geom_aabb_min_out[worldid, gi] = wc - wh
  geom_aabb_max_out[worldid, gi] = wc + wh


def ipc_update_geom_features(m: Model, d: Data, ws: "IpcWorkspace"):
  """Updates world-space static geom corners, edges, and AABBs across all worlds."""
  wp.launch(
    _ipc_update_geom_features_kernel(int(m.opt.warn_overflow)),
    dim=(d.nworld, max(ws.max_ngv, ws.max_nge)),
    inputs=[
      m.geom_type,
      m.geom_size,
      d.geom_xpos,
      d.geom_xquat,
      ws.ngv,
      ws.nge,
      ws.geom_corner_loc,
      ws.corner_geom,
      ws.geom_edge_loc,
      ws.edge_geom,
    ],
    outputs=[
      d.overflow,
      ws.geom_corners,
      ws.geom_edges,
    ],
  )
  wp.launch(
    _ipc_update_geom_aabbs_kernel,
    dim=(d.nworld, m.ngeom),
    inputs=[
      m.geom_aabb,
      d.geom_xpos,
      d.geom_xquat,
    ],
    outputs=[ws.geom_aabb_min, ws.geom_aabb_max],
  )


@wp.kernel
def _ipc_compute_fsweep_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  ipc_vert_is_surf: wp.array[bool],
  # In:
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  world_done: wp.array[int],
  # Out:
  dl_out: wp.array2d[float],
  fsweep_out: wp.array2d[float],
):
  """Computes per-vertex travel dl and per-flex maximum travel fsweep along dfrom -> dto."""
  worldid, v = wp.tid()
  if world_done[worldid] != 0:
    return
  f = flex_vertflexid[v]
  if not ipc_vert_is_surf[v] or not ipc_flex_active(
    opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f
  ):
    dl_out[worldid, v] = 0.0
    return
  dl_v = wp.length(dto[worldid, v] - dfrom[worldid, v])
  dl_out[worldid, v] = dl_v
  wp.atomic_max(fsweep_out, worldid, f, dl_v)  # kernel_analyzer: ignore[atomic]


@cache_kernel
def _ipc_cand_vert_geom_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    body_weldid: wp.array[int],
    geom_type: wp.array[int],
    geom_contype: wp.array[int],
    geom_conaffinity: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_size: wp.array2d[wp.vec3],
    geom_aabb: wp.array3d[wp.vec3],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_bvhadr: wp.array[int],
    mesh_vertadr: wp.array[int],
    mesh_vert: wp.array[wp.vec3],
    mesh_polynum: wp.array[int],
    mesh_polyadr: wp.array[int],
    mesh_polynormal: wp.array[wp.vec3],
    mesh_polyvertadr: wp.array[int],
    mesh_polyvertnum: wp.array[int],
    mesh_polyvert: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_vert_is_surf: wp.array[bool],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    # In:
    fidx: wp.array[int],
    pin_has_chain: wp.array[bool],
    rad: wp.array[float],
    geom_aabb_min: wp.array2d[wp.vec3],
    geom_aabb_max: wp.array2d[wp.vec3],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    thresh: float,
    ghat: float,
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    """Discovers FLEX_VERT_GEOM candidates between IPC surface vertices and static geoms."""
    worldid, v, gi = wp.tid()
    if world_done[worldid] != 0:
      return
    if not ipc_vert_is_surf[v]:
      return
    if fidx[v] < 0 and not pin_has_chain[v]:
      return
    f = flex_vertflexid[v]
    if not ipc_owns_flex_geom(
      opt_enableflags,
      body_weldid,
      geom_type,
      geom_bodyid,
      geom_dataid,
      flex_ipc,
      flex_dim,
      flex_interp,
      flex_shellnum,
      flex_bvhadr,
      worldid,
      f,
      gi,
    ):
      return
    fc = flex_contype[f]
    fa = flex_conaffinity[f]
    gc = geom_contype[gi]
    ga = geom_conaffinity[gi]
    if _mask_filtered(fc, fa, gc, ga):
      return

    gt = geom_type[gi]
    va = int(0)
    pa = int(0)
    pn = int(0)
    if gt == int(GeomType.MESH):
      mid = geom_dataid[worldid % geom_dataid.shape[0], gi]
      va = mesh_vertadr[mid]
      pa = mesh_polyadr[mid]
      pn = mesh_polynum[mid]

    idx = wp.vec4i(v, 0, 0, 0)
    bo_band = _pair_bo_and_band(int(FlexPairType.FLEX_VERT_GEOM), idx, rad, ghat)
    bo = bo_band[0]
    band = bo_band[1]
    reach = thresh + dl[worldid, v]
    pv = x[worldid, v]

    if gt != int(GeomType.PLANE):
      if _aabb_separated(pv, pv, geom_aabb_min[worldid, gi], geom_aabb_max[worldid, gi], bo + reach):
        return
      gp = geom_xpos_in[worldid, gi]
      gR = quat_to_mat(geom_xquat_in[worldid, gi])
      # directional swept-OBB pre-cull matching C addCand (mjcFLEX_VERT_GEOM)
      x1 = pv + (dto[worldid, v] - dfrom[worldid, v])
      if _vec3_isfinite(pv) and _vec3_isfinite(x1):
        gr_t = wp.transpose(gR)
        l0 = gr_t * (pv - gp)
        l1 = gr_t * (x1 - gp)
        aabb_w = worldid % geom_aabb.shape[0]
        la_c = geom_aabb[aabb_w, gi, 0]
        la_h = geom_aabb[aabb_w, gi, 1]
        scale = _vec3_l1(pv) + _vec3_l1(x1) + _vec3_l1(gp) + _vec3_l1(la_c) + _vec3_l1(la_h)
        if _swept_aabb_separated(wp.min(l0, l1), wp.max(l0, l1), la_c - la_h, la_c + la_h, bo + band, scale):
          return
      gsz = geom_size[worldid % geom_size.shape[0], gi]
    else:
      gp = geom_xpos_in[worldid, gi]
      gR = quat_to_mat(geom_xquat_in[worldid, gi])
      gsz = wp.vec3(0.0, 0.0, 0.0)
    dd, _n = _geom_point_dist_normal(
      mesh_vert,
      mesh_polynormal,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      gt,
      gsz,
      gp,
      gR,
      pv,
      va,
      pa,
      pn,
      bo + reach,
    )

    _add_cand_geom(
      worldid,
      int(FlexPairType.FLEX_VERT_GEOM),
      idx,
      gi,
      dd,
      bo,
      band,
      reach,
      dl,
      wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
      overflow_out,
      ncand_out,
      cand_type_out,
      cand_idx_out,
      cand_geom_out,
      cand_ld0_out,
    )

  return kernel


@cache_kernel
def _ipc_cand_corner_tri_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    geom_type: wp.array[int],
    geom_contype: wp.array[int],
    geom_conaffinity: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_tri: wp.array[wp.vec3i],
    # In:
    rad: wp.array[float],
    ngv: wp.array[int],
    geom_corners: wp.array2d[wp.vec3],
    corner_geom: wp.array2d[int],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    fsweep: wp.array2d[float],
    thresh_geom: float,
    ghat: float,
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    """Discovers GEOM_CORNER_TRI candidates between static geom corners and an IPC surface tri."""
    worldid, t = wp.tid()
    if world_done[worldid] != 0:
      return
    tri = ipc_tri[t]
    v0 = tri[0]
    f = flex_vertflexid[v0]
    if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f):
      return

    v1 = tri[1]
    v2 = tri[2]
    fc = flex_contype[f]
    fa = flex_conaffinity[f]

    p1 = x[worldid, v0]
    p2 = x[worldid, v1]
    p3 = x[worldid, v2]
    tri_min = wp.min(wp.min(p1, p2), p3)
    tri_max = wp.max(wp.max(p1, p2), p3)
    q1 = p1 + (dto[worldid, v0] - dfrom[worldid, v0])
    q2 = p2 + (dto[worldid, v1] - dfrom[worldid, v1])
    q3 = p3 + (dto[worldid, v2] - dfrom[worldid, v2])
    swept_finite = (
      _vec3_isfinite(p1)
      and _vec3_isfinite(q1)
      and _vec3_isfinite(p2)
      and _vec3_isfinite(q2)
      and _vec3_isfinite(p3)
      and _vec3_isfinite(q3)
    )
    flo = wp.min(tri_min, wp.min(wp.min(q1, q2), q3))
    fhi = wp.max(tri_max, wp.max(wp.max(q1, q2), q3))
    f_scale = _vec3_l1(flo) + _vec3_l1(fhi)
    reach = thresh_geom + fsweep[worldid, f]
    bo = rad[v0]
    band = wp.min(ghat, bo)

    nc = wp.min(ngv[worldid], geom_corners.shape[1])
    for c_i in range(nc):
      gi = corner_geom[worldid, c_i]
      if _mask_filtered(fc, fa, geom_contype[gi], geom_conaffinity[gi]):
        continue
      fr = _feat_radius(geom_type[gi], geom_size[worldid % geom_size.shape[0], gi])
      corner = geom_corners[worldid, c_i]
      if _aabb_separated(corner, corner, tri_min, tri_max, bo + reach + fr):
        continue
      if swept_finite:
        if _swept_aabb_separated(flo, fhi, corner, corner, bo + band + fr, f_scale + _vec3_l1(corner)):
          continue

      d_val, _cp, _w = _pt_tri_dist(corner, p1, p2, p3)
      _add_cand_geom(
        worldid,
        int(FlexPairType.GEOM_CORNER_TRI),
        wp.vec4i(c_i, v0, v1, v2),
        gi,
        d_val - fr,
        bo,
        band,
        reach,
        dl,
        wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
        overflow_out,
        ncand_out,
        cand_type_out,
        cand_idx_out,
        cand_geom_out,
        cand_ld0_out,
      )

  return kernel


@cache_kernel
def _ipc_cand_geom_edge_edge_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    geom_type: wp.array[int],
    geom_contype: wp.array[int],
    geom_conaffinity: wp.array[int],
    geom_size: wp.array2d[wp.vec3],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_edge: wp.array[wp.vec2i],
    # In:
    rad: wp.array[float],
    nge: wp.array[int],
    geom_edges: wp.array3d[wp.vec3],
    edge_geom: wp.array2d[int],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    fsweep: wp.array2d[float],
    thresh_geom: float,
    ghat: float,
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    """Discovers GEOM_EDGE_EDGE candidates between static geom edges and an IPC surface edge."""
    worldid, fe = wp.tid()
    if world_done[worldid] != 0:
      return
    ev = ipc_edge[fe]
    v0 = ev[0]
    f = flex_vertflexid[v0]
    if (
      not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
      or flex_elemnum[f] <= 0
    ):
      return

    v1 = ev[1]
    fc = flex_contype[f]
    fa = flex_conaffinity[f]

    p1 = x[worldid, v0]
    p2 = x[worldid, v1]
    seg_min = wp.min(p1, p2)
    seg_max = wp.max(p1, p2)
    q1 = p1 + (dto[worldid, v0] - dfrom[worldid, v0])
    q2 = p2 + (dto[worldid, v1] - dfrom[worldid, v1])
    swept_finite = _vec3_isfinite(p1) and _vec3_isfinite(q1) and _vec3_isfinite(p2) and _vec3_isfinite(q2)
    flo = wp.min(seg_min, wp.min(q1, q2))
    fhi = wp.max(seg_max, wp.max(q1, q2))
    f_scale = _vec3_l1(flo) + _vec3_l1(fhi)
    reach = thresh_geom + fsweep[worldid, f]
    bo = rad[v0]
    band = wp.min(ghat, bo)

    ne = wp.min(nge[worldid], geom_edges.shape[1])
    for e_i in range(ne):
      gi = edge_geom[worldid, e_i]
      if _mask_filtered(fc, fa, geom_contype[gi], geom_conaffinity[gi]):
        continue
      fr = _feat_radius(geom_type[gi], geom_size[worldid % geom_size.shape[0], gi])
      eg0 = geom_edges[worldid, e_i, 0]
      eg1 = geom_edges[worldid, e_i, 1]
      eg_min = wp.min(eg0, eg1)
      eg_max = wp.max(eg0, eg1)
      if _aabb_separated(eg_min, eg_max, seg_min, seg_max, bo + reach + fr):
        continue
      if swept_finite:
        if _swept_aabb_separated(flo, fhi, eg_min, eg_max, bo + band + fr, f_scale + _vec3_l1(eg_min) + _vec3_l1(eg_max)):
          continue

      d_val, _cp1, _cp2, _s, _t = _seg_seg_dist(eg0, eg1, p1, p2)
      _add_cand_geom(
        worldid,
        int(FlexPairType.GEOM_EDGE_EDGE),
        wp.vec4i(e_i, v0, v1, 0),
        gi,
        d_val - fr,
        bo,
        band,
        reach,
        dl,
        wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
        overflow_out,
        ncand_out,
        cand_type_out,
        cand_idx_out,
        cand_geom_out,
        cand_ld0_out,
      )

  return kernel


@cache_kernel
def _ipc_cand_vert_tri_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_selfcollide: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_tri: wp.array[wp.vec3i],
    ipc_vert_is_surf: wp.array[bool],
    ipc_vert_cell_lo: wp.array[wp.vec3i],
    ipc_vert_cell_hi: wp.array[wp.vec3i],
    # In:
    rad: wp.array[float],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    fsweep: wp.array2d[float],
    ghat: float,
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    """Discovers FLEX_VERT_TRI candidates by testing every vertex-triangle pair."""
    worldid, v, t = wp.tid()
    if world_done[worldid] != 0:
      return
    _flex_vert_tri_pair(
      opt_enableflags,
      flex_contype,
      flex_conaffinity,
      flex_selfcollide,
      flex_ipc,
      flex_dim,
      flex_interp,
      flex_cellnum,
      flex_shellnum,
      flex_vertbodyid,
      flex_bvhadr,
      flex_vertflexid,
      ipc_tri,
      ipc_vert_is_surf,
      ipc_vert_cell_lo,
      ipc_vert_cell_hi,
      rad,
      x,
      dfrom,
      dto,
      dl,
      fsweep,
      ghat,
      worldid,
      v,
      t,
      wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
      overflow_out,
      ncand_out,
      cand_type_out,
      cand_idx_out,
      cand_geom_out,
      cand_ld0_out,
    )

  return kernel


@cache_kernel
def _ipc_cand_flex_edge_edge_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_selfcollide: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_elemnum: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_edge: wp.array[wp.vec2i],
    ipc_vert_cell_lo: wp.array[wp.vec3i],
    ipc_vert_cell_hi: wp.array[wp.vec3i],
    # In:
    rad: wp.array[float],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    fsweep: wp.array2d[float],
    ghat: float,
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    """Discovers FLEX_EDGE_EDGE candidates by testing every edge pair e1 < e2."""
    worldid, e1, e2 = wp.tid()
    if world_done[worldid] != 0 or e2 <= e1:
      return
    _flex_edge_edge_pair(
      opt_enableflags,
      flex_contype,
      flex_conaffinity,
      flex_selfcollide,
      flex_ipc,
      flex_dim,
      flex_interp,
      flex_cellnum,
      flex_elemnum,
      flex_shellnum,
      flex_vertbodyid,
      flex_bvhadr,
      flex_vertflexid,
      ipc_edge,
      ipc_vert_cell_lo,
      ipc_vert_cell_hi,
      rad,
      x,
      dfrom,
      dto,
      dl,
      fsweep,
      ghat,
      worldid,
      e1,
      e2,
      wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
      overflow_out,
      ncand_out,
      cand_type_out,
      cand_idx_out,
      cand_geom_out,
      cand_ld0_out,
    )

  return kernel


@wp.kernel
def _ipc_bvh_leaf_kernel(
  # Model:
  nbvhstatic: int,
  opt_enableflags: int,
  bvh_nodeid: wp.array[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_bvhflexid: wp.array[int],
  flex_bvh_leaf: wp.array[int],
  ipc_tri_adr: wp.array[int],
  ipc_tri: wp.array[wp.vec3i],
  ipc_tet_adr: wp.array[int],
  ipc_tet_tri: wp.array[wp.vec4i],
  # In:
  world_done: wp.array[int],
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  # Out:
  bvh_lower_out: wp.array2d[wp.vec3],
  bvh_upper_out: wp.array2d[wp.vec3],
):
  """Computes swept IPC surface leaf AABBs along x + t*(dto - dfrom) for per-flex BVH refitting."""
  worldid, leaf_idx = wp.tid()
  if world_done[worldid] != 0:
    return
  nodeid = flex_bvh_leaf[leaf_idx]
  e = bvh_nodeid[nbvhstatic + nodeid]
  if e < 0:
    return
  f = flex_bvhflexid[nodeid]
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f):
    return
  if flex_dim[f] == 2:
    _ok, lo, hi = _swept_tri_aabb(x, dfrom, dto, worldid, ipc_tri[ipc_tri_adr[f] + e])
    bvh_lower_out[worldid, nodeid] = lo
    bvh_upper_out[worldid, nodeid] = hi
  else:
    tids = ipc_tet_tri[ipc_tet_adr[f] + e]
    lo = wp.vec3(1e30, 1e30, 1e30)
    hi = wp.vec3(-1e30, -1e30, -1e30)
    for k in range(4):
      tid = tids[k]
      if tid < 0:
        break
      ok_t, tlo, thi = _swept_tri_aabb(x, dfrom, dto, worldid, ipc_tri[tid])
      if ok_t:
        lo = wp.min(lo, tlo)
        hi = wp.max(hi, thi)
      else:
        lo = tlo
        hi = thi
        break
    bvh_lower_out[worldid, nodeid] = lo
    bvh_upper_out[worldid, nodeid] = hi


@cache_kernel
def _ipc_bvh_vert_tri_kernel(warn_overflow: int, has_interp: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nbvhstatic: int,
    nflex: int,
    opt_enableflags: int,
    bvh_child: wp.array[wp.vec2i],
    bvh_nodeid: wp.array[int],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_selfcollide: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_tri_adr: wp.array[int],
    ipc_tri: wp.array[wp.vec3i],
    ipc_vert_is_surf: wp.array[bool],
    ipc_tet_adr: wp.array[int],
    ipc_tet_tri: wp.array[wp.vec4i],
    ipc_vert_cell_lo: wp.array[wp.vec3i],
    ipc_vert_cell_hi: wp.array[wp.vec3i],
    # In:
    rad: wp.array[float],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    fsweep: wp.array2d[float],
    ghat: float,
    bvh_lower: wp.array2d[wp.vec3],
    bvh_upper: wp.array2d[wp.vec3],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    worldid, v = wp.tid()
    if world_done[worldid] != 0:
      return
    if not ipc_vert_is_surf[v]:
      return
    f1 = flex_vertflexid[v]
    if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f1):
      return
    fc1 = flex_contype[f1]
    fa1 = flex_conaffinity[f1]
    bv = flex_vertbodyid[v]
    p0 = x[worldid, v]
    dv0 = dto[worldid, v] - dfrom[worldid, v]
    q0 = p0 + dv0
    swept_ok = _vec3_isfinite(p0) and _vec3_isfinite(q0)
    vlo_s = wp.min(p0, q0) if swept_ok else p0
    vhi_s = wp.max(p0, q0) if swept_ok else p0
    vscale = (_vec3_l1(vlo_s) + _vec3_l1(vhi_s)) if swept_ok else 0.0
    r1 = rad[v]
    dl_v = dl[worldid, v]
    vlo = wp.vec3i(0, 0, 0)
    vhi = wp.vec3i(0, 0, 0)
    if wp.static(has_interp):
      if flex_interp[f1] > 0:
        vlo = ipc_vert_cell_lo[v]
        vhi = ipc_vert_cell_hi[v]
    stack = _vec_bvh_stack()

    for f2 in range(nflex):
      if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f2):
        continue
      bvhadr = flex_bvhadr[f2]
      if bvhadr < 0:
        continue
      if f1 == f2:
        if flex_selfcollide[f1] == 0 or (fc1 & fa1) == 0:
          continue
        if wp.static(has_interp):
          if _self_interp_skip(flex_interp, flex_cellnum, f1):
            continue
      elif _mask_filtered(fc1, fa1, flex_contype[f2], flex_conaffinity[f2]):
        continue

      check_cell = (f1 == f2) and (flex_interp[f1] > 0) if wp.static(has_interp) else False
      r2 = flex_radius[f2]
      band = wp.min(ghat, wp.min(r1, r2))
      fsweep_f2 = fsweep[worldid, f2]
      if swept_ok:
        base_pad = r1 + r2 + band
        slack = base_pad + 1e-4 * (wp.abs(base_pad) + vscale + fsweep_f2) + 1e-5
        qlo = vlo_s - wp.vec3(slack)
        qhi = vhi_s + wp.vec3(slack)
      else:
        pad = r1 + r2 + band + dl_v + fsweep_f2 + 1.0e-5
        slack = pad + 1e-6 * wp.abs(pad) + 1e-7
        qlo = p0 - wp.vec3(slack)
        qhi = p0 + wp.vec3(slack)
      base = bvhadr - nbvhstatic
      if not _aabb_overlap(qlo, qhi, bvh_lower[worldid, base], bvh_upper[worldid, base]):
        continue
      is_dim2 = True if not wp.static(has_interp) else (flex_dim[f2] == 2)
      t_adr = ipc_tri_adr[f2]
      tet_base = int(0) if not wp.static(has_interp) else (int(0) if is_dim2 else ipc_tet_adr[f2])
      node = int(0)
      sp = int(0)
      while True:
        e_local = bvh_nodeid[bvhadr + node]
        if e_local >= 0:
          tids = wp.vec4i(t_adr + e_local, -1, -1, -1) if is_dim2 else ipc_tet_tri[tet_base + e_local]
          max_ti = int(1) if not wp.static(has_interp) else (int(1) if is_dim2 else int(4))
          for ti in range(max_ti):
            tid = tids[ti]
            if tid < 0:
              break
            tri = ipc_tri[tid]
            v0 = tri[0]
            v1 = tri[1]
            v2 = tri[2]
            if wp.static(has_interp):
              if check_cell and (
                _cell_range_shared(vlo, vhi, ipc_vert_cell_lo[v0], ipc_vert_cell_hi[v0])
                or _cell_range_shared(vlo, vhi, ipc_vert_cell_lo[v1], ipc_vert_cell_hi[v1])
                or _cell_range_shared(vlo, vhi, ipc_vert_cell_lo[v2], ipc_vert_cell_hi[v2])
              ):
                continue
            _flex_vert_tri_leaf(
              flex_vertbodyid,
              rad,
              x,
              dfrom,
              dto,
              dl,
              ghat,
              worldid,
              v,
              bv,
              p0,
              dv0,
              r1,
              dl_v,
              fsweep_f2,
              v0,
              v1,
              v2,
              wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
              overflow_out,
              ncand_out,
              cand_type_out,
              cand_idx_out,
              cand_geom_out,
              cand_ld0_out,
            )
          if sp == 0:
            break
          sp -= 1
          node = stack[sp]
        else:
          step = _bvh_step_children(bvh_child, bvh_lower, bvh_upper, worldid, bvhadr, base, node, qlo, qhi)
          if step[1] >= 0:
            if sp < _FLEX_BVH_STACK_SIZE:
              stack[sp] = step[1]
              sp += 1
            else:
              _bvh_record_stack_overflow(wp.static(bool(warn_overflow & OverflowType.BROADPHASE)), worldid, overflow_out)
            node = step[0]
          elif step[0] >= 0:
            node = step[0]
          else:
            if sp == 0:
              break
            sp -= 1
            node = stack[sp]

  return kernel


@cache_kernel
def _ipc_bvh_edge_edge_kernel(warn_overflow: int, has_interp: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nbvhstatic: int,
    nflex: int,
    opt_enableflags: int,
    bvh_child: wp.array[wp.vec2i],
    bvh_nodeid: wp.array[int],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_selfcollide: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_elemnum: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_radius: wp.array[float],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    ipc_tri_adr: wp.array[int],
    ipc_tri_edge: wp.array[wp.vec3i],
    ipc_edge: wp.array[wp.vec2i],
    ipc_edge_tri: wp.array[int],
    ipc_tet_adr: wp.array[int],
    ipc_tet_tri: wp.array[wp.vec4i],
    ipc_vert_cell_lo: wp.array[wp.vec3i],
    ipc_vert_cell_hi: wp.array[wp.vec3i],
    # In:
    rad: wp.array[float],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    dfrom: wp.array2d[wp.vec3],
    dto: wp.array2d[wp.vec3],
    dl: wp.array2d[float],
    fsweep: wp.array2d[float],
    ghat: float,
    bvh_lower: wp.array2d[wp.vec3],
    bvh_upper: wp.array2d[wp.vec3],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ncand_out: wp.array[int],
    cand_type_out: wp.array2d[int],
    cand_idx_out: wp.array2d[wp.vec4i],
    cand_geom_out: wp.array2d[int],
    cand_ld0_out: wp.array2d[float],
  ):
    worldid, e1 = wp.tid()
    if world_done[worldid] != 0:
      return
    ev1 = ipc_edge[e1]
    a1 = ev1[0]
    b1 = ev1[1]
    f1 = flex_vertflexid[a1]
    if (
      not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f1)
      or flex_elemnum[f1] <= 0
    ):
      return
    fc1 = flex_contype[f1]
    fa1 = flex_conaffinity[f1]
    ba1 = flex_vertbodyid[a1]
    bb1 = flex_vertbodyid[b1]
    p0 = x[worldid, a1]
    p1 = x[worldid, b1]
    elo = wp.min(p0, p1)
    ehi = wp.max(p0, p1)
    dv0 = dto[worldid, a1] - dfrom[worldid, a1]
    dv1 = dto[worldid, b1] - dfrom[worldid, b1]
    q0 = p0 + dv0
    q1 = p1 + dv1
    swept_ok = _vec3_isfinite(p0) and _vec3_isfinite(p1) and _vec3_isfinite(q0) and _vec3_isfinite(q1)
    elo_s = wp.min(elo, wp.min(q0, q1)) if swept_ok else elo
    ehi_s = wp.max(ehi, wp.max(q0, q1)) if swept_ok else ehi
    escale = (_vec3_l1(elo_s) + _vec3_l1(ehi_s)) if swept_ok else 0.0
    r1 = rad[a1]
    dl_e = wp.max(dl[worldid, a1], dl[worldid, b1])
    la1 = wp.vec3i(0, 0, 0)
    ha1 = wp.vec3i(0, 0, 0)
    lb1 = wp.vec3i(0, 0, 0)
    hb1 = wp.vec3i(0, 0, 0)
    if wp.static(has_interp):
      if flex_interp[f1] > 0:
        la1 = ipc_vert_cell_lo[a1]
        ha1 = ipc_vert_cell_hi[a1]
        lb1 = ipc_vert_cell_lo[b1]
        hb1 = ipc_vert_cell_hi[b1]
    stack = _vec_bvh_stack()

    for f2 in range(f1, nflex):
      if (
        not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f2)
        or flex_elemnum[f2] <= 0
      ):
        continue
      bvhadr = flex_bvhadr[f2]
      if bvhadr < 0:
        continue
      if f1 == f2:
        if flex_selfcollide[f1] == 0 or (fc1 & fa1) == 0:
          continue
        if wp.static(has_interp):
          if _self_interp_skip(flex_interp, flex_cellnum, f1):
            continue
      elif _mask_filtered(fc1, fa1, flex_contype[f2], flex_conaffinity[f2]):
        continue

      check_cell = (f1 == f2) and (flex_interp[f1] > 0) if wp.static(has_interp) else False
      r2 = flex_radius[f2]
      band = wp.min(ghat, wp.min(r1, r2))
      fsweep_f2 = fsweep[worldid, f2]
      if swept_ok:
        base_pad = r1 + r2 + band
        slack = base_pad + 1e-4 * (wp.abs(base_pad) + escale + fsweep_f2) + 1e-5
        qlo = elo_s - wp.vec3(slack)
        qhi = ehi_s + wp.vec3(slack)
      else:
        pad = r1 + r2 + band + dl_e + fsweep_f2 + 1.0e-5
        slack = pad + 1e-6 * wp.abs(pad) + 1e-7
        qlo = elo - wp.vec3(slack)
        qhi = ehi + wp.vec3(slack)
      base = bvhadr - nbvhstatic
      if not _aabb_overlap(qlo, qhi, bvh_lower[worldid, base], bvh_upper[worldid, base]):
        continue
      is_dim2 = True if not wp.static(has_interp) else (flex_dim[f2] == 2)
      t_adr = ipc_tri_adr[f2]
      tet_base = int(0) if not wp.static(has_interp) else (int(0) if is_dim2 else ipc_tet_adr[f2])
      node = int(0)
      sp = int(0)
      while True:
        e_local = bvh_nodeid[bvhadr + node]
        if e_local >= 0:
          tids = wp.vec4i(t_adr + e_local, -1, -1, -1) if is_dim2 else ipc_tet_tri[tet_base + e_local]
          max_ti = int(1) if not wp.static(has_interp) else (int(1) if is_dim2 else int(4))
          for ti in range(max_ti):
            t2 = tids[ti]
            if t2 < 0:
              break
            te = ipc_tri_edge[t2]
            for k in range(3):
              e2 = te[k]
              # each edge is owned by its minimum-index incident triangle so (e1, e2) is tested once
              if e2 > e1 and ipc_edge_tri[e2] == t2:
                ev2 = ipc_edge[e2]
                a2 = ev2[0]
                b2 = ev2[1]
                if wp.static(has_interp):
                  if check_cell:
                    la2 = ipc_vert_cell_lo[a2]
                    ha2 = ipc_vert_cell_hi[a2]
                    lb2 = ipc_vert_cell_lo[b2]
                    hb2 = ipc_vert_cell_hi[b2]
                    if (
                      _cell_range_shared(la1, ha1, la2, ha2)
                      or _cell_range_shared(la1, ha1, lb2, hb2)
                      or _cell_range_shared(lb1, hb1, la2, ha2)
                      or _cell_range_shared(lb1, hb1, lb2, hb2)
                    ):
                      continue
                _flex_edge_edge_leaf(
                  flex_vertbodyid,
                  rad,
                  x,
                  dfrom,
                  dto,
                  dl,
                  ghat,
                  worldid,
                  a1,
                  b1,
                  ba1,
                  bb1,
                  p0,
                  p1,
                  dv0,
                  dv1,
                  elo,
                  ehi,
                  r1,
                  dl_e,
                  fsweep_f2,
                  a2,
                  b2,
                  wp.static(bool(warn_overflow & OverflowType.BROADPHASE)),
                  overflow_out,
                  ncand_out,
                  cand_type_out,
                  cand_idx_out,
                  cand_geom_out,
                  cand_ld0_out,
                )
          if sp == 0:
            break
          sp -= 1
          node = stack[sp]
        else:
          step = _bvh_step_children(bvh_child, bvh_lower, bvh_upper, worldid, bvhadr, base, node, qlo, qhi)
          if step[1] >= 0:
            if sp < _FLEX_BVH_STACK_SIZE:
              stack[sp] = step[1]
              sp += 1
            else:
              _bvh_record_stack_overflow(wp.static(bool(warn_overflow & OverflowType.BROADPHASE)), worldid, overflow_out)
            node = step[0]
          elif step[0] >= 0:
            node = step[0]
          else:
            if sp == 0:
              break
            sp -= 1
            node = stack[sp]

  return kernel


# Conservative-advancement gap-closure threshold and motion multipliers shared between
# _ipc_eval_toi_kernel and _ipc_cand0_decide_kernel (matches engine_collision_continuous.h).
_IPC_ADVANCE_GAP_FRAC = 0.8
_IPC_ADVANCE_SELF_BOUND = 2.32
_IPC_CAND0_MARGIN_FRAC = 0.79


def _can_capture_if(m: Model, cond: wp.array) -> bool:
  """Whether wp.capture_if should emit a CUDA conditional graph node (skipping eager host syncs)."""
  return (
    bool(m.opt.graph_conditional)
    and cond.device.is_cuda
    and cond.device.captures.get(cond.device.stream) is not None
  )


@wp.kernel
def ipc_init_cand0_meta_kernel(
  # Model:
  ngeom: int,
  opt_enableflags: int,
  body_weldid: wp.array[int],
  geom_type: wp.array[int],
  geom_contype: wp.array[int],
  geom_conaffinity: wp.array[int],
  geom_bodyid: wp.array[int],
  geom_dataid: wp.array2d[int],
  flex_contype: wp.array[int],
  flex_conaffinity: wp.array[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  ipc_vert_is_surf: wp.array[bool],
  # In:
  rad: wp.array[float],
  # Out:
  frmin_out: wp.array[float],
  flex_has_geom_out: wp.array[int],
):
  """Precomputes per-flex minimum vertex radius and static-geom eligibility for outer == 0 reuse."""
  f = wp.tid()
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f):
    frmin_out[f] = 0.0
    flex_has_geom_out[f] = 0
    return

  va = flex_vertadr[f]
  vn = flex_vertnum[f]
  rlo = float(1e30)
  any_surf = bool(False)
  for k in range(vn):
    v = va + k
    if not ipc_vert_is_surf[v]:
      continue
    rv = rad[v]
    if not wp.isfinite(rv) or rv < 0.0:
      rlo = -1.0
      any_surf = True
      break
    if not any_surf or rv < rlo:
      rlo = rv
    any_surf = True
  frmin_out[f] = rlo if any_surf else 0.0

  fc = flex_contype[f]
  fa = flex_conaffinity[f]
  has_g = int(0)
  nwg = geom_dataid.shape[0]
  for gi in range(ngeom):
    if _mask_filtered(fc, fa, geom_contype[gi], geom_conaffinity[gi]):
      continue
    b = geom_bodyid[gi]
    if b >= 0 and body_weldid[b] != 0:
      continue
    for w in range(nwg):
      if _geom_supported(geom_type, geom_dataid, w, gi):
        has_g = 1
        break
    if has_g != 0:
      break
  flex_has_geom_out[f] = has_g


@wp.kernel
def _ipc_cand0_disp_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  ipc_vert_is_surf: wp.array[bool],
  # In:
  outer_iter: wp.array[int],
  world_done: wp.array[int],
  cand0_valid: wp.array[int],
  xfree: wp.array2d[wp.vec3],
  x: wp.array2d[wp.vec3],
  # Out:
  fsweep_out: wp.array2d[float],
  cand0_bad_out: wp.array[int],
  need_discover_out: wp.array[int],
  any_reuse_out: wp.array[int],
):
  """Accumulates per-flex max displacement ||x - xfree|| on outer == 0 for candidate reuse check."""
  worldid, v = wp.tid()
  if worldid == 0 and v == 0:
    need_discover_out[0] = 0
    any_reuse_out[0] = 0
  if outer_iter[0] != 0 or world_done[worldid] != 0 or cand0_valid[worldid] == 0:
    return
  if not ipc_vert_is_surf[v]:
    return
  f = flex_vertflexid[v]
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f):
    return
  dx = x[worldid, v] - xfree[worldid, v]
  if not _vec3_isfinite(dx):
    cand0_bad_out[worldid] = 1
    return
  dl_v = wp.length(dx)
  if dl_v > 0.0:
    wp.atomic_max(fsweep_out, worldid, f, dl_v)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _ipc_cand0_decide_kernel(
  # Model:
  nflex: int,
  opt_enableflags: int,
  flex_contype: wp.array[int],
  flex_conaffinity: wp.array[int],
  flex_selfcollide: wp.array[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  # In:
  has_flex_flex: bool,
  max_cand: int,
  ghat: float,
  outer_iter: wp.array[int],
  world_done: wp.array[int],
  cand0_valid: wp.array[int],
  cand0_bad: wp.array[int],
  naset: wp.array[int],
  frmin: wp.array[float],
  flex_has_geom: wp.array[int],
  fsweep: wp.array2d[float],
  # Out:
  reuse_cand0_out: wp.array[int],
  discover_skip_out: wp.array[int],
  need_discover_out: wp.array[int],
  any_reuse_out: wp.array[int],
):
  """Decides per world whether outer == 0 can reuse Call 1 candidates (ipc_canReuseCand0)."""
  worldid = wp.tid()
  if world_done[worldid] != 0:
    reuse_cand0_out[worldid] = 0
    discover_skip_out[worldid] = 1
    return

  can_reuse = (
    int(1)
    if (
      outer_iter[0] == 0
      and cand0_valid[worldid] != 0
      and cand0_bad[worldid] == 0
      and naset[worldid] <= max_cand
    )
    else int(0)
  )

  # Flex vs static-geom margin check
  if can_reuse != 0:
    for k in range(nflex):
      if flex_has_geom[k] == 0:
        continue
      dk = fsweep[worldid, k]
      if dk <= 0.0:
        continue
      rk = frmin[k]
      if not wp.isfinite(rk) or rk < 0.0:
        can_reuse = 0
        break
      pb = wp.min(rk, ghat)
      if dk > _IPC_CAND0_MARGIN_FRAC * (rk + pb):
        can_reuse = 0
        break

  # Flex-flex and self-collision margin check
  if can_reuse != 0 and has_flex_flex:
    for k in range(nflex):
      if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, k):
        continue
      rk = frmin[k]
      if not wp.isfinite(rk) or rk < 0.0:
        can_reuse = 0
        break
      dk = fsweep[worldid, k]
      fck = flex_contype[k]
      fak = flex_conaffinity[k]
      for kj in range(k + 1):
        if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, kj):
          continue
        if k == kj:
          if flex_selfcollide[k] == 0 or (fck & fak) == 0 or _self_interp_skip(flex_interp, flex_cellnum, k):
            continue
          dpair = _IPC_ADVANCE_SELF_BOUND * dk
        else:
          if _mask_filtered(fck, fak, flex_contype[kj], flex_conaffinity[kj]):
            continue
          dpair = dk + fsweep[worldid, kj]
        if dpair <= 0.0:
          continue
        rkj = frmin[kj]
        if not wp.isfinite(rkj) or rkj < 0.0:
          can_reuse = 0
          break
        pb = wp.min(wp.min(rk, rkj), ghat)
        if dpair > _IPC_CAND0_MARGIN_FRAC * (rk + rkj + pb):
          can_reuse = 0
          break
      if can_reuse == 0:
        break

  reuse_cand0_out[worldid] = can_reuse
  discover_skip_out[worldid] = can_reuse
  if can_reuse != 0:
    any_reuse_out[0] = 1
  else:
    need_discover_out[0] = 1


@wp.kernel
def _ipc_copy_aset_to_cand_kernel(
  # In:
  reuse_cand0: wp.array[int],
  naset: wp.array[int],
  aset_type: wp.array2d[int],
  aset_idx: wp.array2d[wp.vec4i],
  aset_geom: wp.array2d[int],
  aset_ld0: wp.array2d[float],
  # Out:
  ncand_out: wp.array[int],
  cand_type_out: wp.array2d[int],
  cand_idx_out: wp.array2d[wp.vec4i],
  cand_geom_out: wp.array2d[int],
  cand_ld0_out: wp.array2d[float],
):
  """Copies seeded aset and its pre-evaluated xfree gaps into cand for reusing worlds."""
  worldid, c = wp.tid()
  if reuse_cand0[worldid] == 0:
    return
  n = wp.min(wp.min(naset[worldid], aset_type.shape[1]), cand_type_out.shape[1])
  if c == 0:
    ncand_out[worldid] = n
  if c >= n:
    return
  cand_type_out[worldid, c] = aset_type[worldid, c]
  cand_idx_out[worldid, c] = aset_idx[worldid, c]
  cand_geom_out[worldid, c] = aset_geom[worldid, c]
  cand_ld0_out[worldid, c] = aset_ld0[worldid, c]


def ipc_discover_candidates(
  m: Model,
  d: Data,
  ws: "IpcWorkspace",
  x: wp.array2d[wp.vec3],
  dfrom: wp.array2d[wp.vec3],
  dto: wp.array2d[wp.vec3],
  thresh: float,
  thresh_geom: float,
  ghat: float = 0.003,
  use_bvh: bool = True,
  skip: wp.array | None = None,
):
  """Launches GPU candidate discovery across all 5 pair families (mjc_candidates)."""
  ws.fsweep.zero_()
  ws.ncand.zero_()
  if bool(m.opt.disableflags & (DisableBit.CONTACT | DisableBit.CONSTRAINT)):
    return

  skip_arr = ws.world_done if skip is None else skip
  nipctri = m.ipc_tri.shape[0]
  nipcedge = m.ipc_edge.shape[0]
  has_interp = m.has_ipc_interp_flex if bool(m.opt.enableflags & EnableBit.IPC) else m.has_flex_ipc_interp
  has_flex_flex = m.has_flex_selfcollide or m.nflex > 1
  run_bvh = has_flex_flex and use_bvh and m.flex_bvh_leaf.shape[0] > 0 and nipctri > 0
  # BVH leaf bounds and refit read x, dfrom, and dto, independent of fsweep and flex-geom candidates
  bvh_stream = side_stream(d.qacc.device) if run_bvh else None
  if run_bvh:
    with wp.ScopedStream(bvh_stream):
      wp.launch(
        _ipc_bvh_leaf_kernel,
        dim=(d.nworld, m.flex_bvh_leaf.shape[0]),
        inputs=[
          m.nbvhstatic,
          m.opt.enableflags,
          m.bvh_nodeid,
          m.flex_ipc,
          m.flex_dim,
          m.flex_interp,
          m.flex_shellnum,
          m.flex_bvhadr,
          m.flex_bvhflexid,
          m.flex_bvh_leaf,
          m.ipc_tri_adr,
          m.ipc_tri,
          m.ipc_tet_adr,
          m.ipc_tet_tri,
          skip_arr,
          x,
          dfrom,
          dto,
        ],
        outputs=[ws.bvh_lower, ws.bvh_upper],
      )
      for level in reversed(m.flex_bvh_tree):
        wp.launch(
          flex_bvh_refit,
          dim=(d.nworld, level.size),
          inputs=[m.nbvhstatic, m.bvh_child, m.flex_bvhadr, m.flex_bvhflexid, level],
          outputs=[ws.bvh_lower, ws.bvh_upper],
        )

  wp.launch(
    _ipc_compute_fsweep_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.enableflags,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      m.ipc_vert_is_surf,
      dfrom,
      dto,
      skip_arr,
    ],
    outputs=[ws.dl, ws.fsweep],
  )

  warn_overflow = int(m.opt.warn_overflow)

  wp.launch(
    _ipc_cand_vert_geom_kernel(warn_overflow),
    dim=(d.nworld, m.nflexvert, m.ngeom),
    inputs=[
      m.opt.enableflags,
      m.body_weldid,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_bodyid,
      m.geom_dataid,
      m.geom_size,
      m.geom_aabb,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.mesh_vertadr,
      m.mesh_vert,
      m.mesh_polynum,
      m.mesh_polyadr,
      m.mesh_polynormal,
      m.mesh_polyvertadr,
      m.mesh_polyvertnum,
      m.mesh_polyvert,
      m.flex_vertflexid,
      m.ipc_vert_is_surf,
      d.geom_xpos,
      d.geom_xquat,
      ws.fidx,
      ws.pin_has_chain,
      ws.rad,
      ws.geom_aabb_min,
      ws.geom_aabb_max,
      skip_arr,
      x,
      dfrom,
      dto,
      ws.dl,
      thresh,
      ghat,
    ],
    outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
  )
  wp.launch(
    _ipc_cand_corner_tri_kernel(warn_overflow),
    dim=(d.nworld, nipctri),
    inputs=[
      m.opt.enableflags,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_size,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      m.ipc_tri,
      ws.rad,
      ws.ngv,
      ws.geom_corners,
      ws.corner_geom,
      skip_arr,
      x,
      dfrom,
      dto,
      ws.dl,
      ws.fsweep,
      thresh_geom,
      ghat,
    ],
    outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
  )
  wp.launch(
    _ipc_cand_geom_edge_edge_kernel(warn_overflow),
    dim=(d.nworld, nipcedge),
    inputs=[
      m.opt.enableflags,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_size,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_elemnum,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      m.ipc_edge,
      ws.rad,
      ws.nge,
      ws.geom_edges,
      ws.edge_geom,
      skip_arr,
      x,
      dfrom,
      dto,
      ws.dl,
      ws.fsweep,
      thresh_geom,
      ghat,
    ],
    outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
  )
  if not has_flex_flex:
    return

  if run_bvh:
    if bvh_stream is not None:
      wp.wait_stream(bvh_stream)
    wp.launch(
      _ipc_bvh_vert_tri_kernel(warn_overflow, has_interp),
      dim=(d.nworld, m.nflexvert),
      inputs=[
        m.nbvhstatic,
        m.nflex,
        m.opt.enableflags,
        m.bvh_child,
        m.bvh_nodeid,
        m.flex_contype,
        m.flex_conaffinity,
        m.flex_selfcollide,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_shellnum,
        m.flex_vertbodyid,
        m.flex_radius,
        m.flex_bvhadr,
        m.flex_vertflexid,
        m.ipc_tri_adr,
        m.ipc_tri,
        m.ipc_vert_is_surf,
        m.ipc_tet_adr,
        m.ipc_tet_tri,
        m.ipc_vert_cell_lo,
        m.ipc_vert_cell_hi,
        ws.rad,
        skip_arr,
        x,
        dfrom,
        dto,
        ws.dl,
        ws.fsweep,
        ghat,
        ws.bvh_lower,
        ws.bvh_upper,
      ],
      outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
    )
    wp.launch(
      _ipc_bvh_edge_edge_kernel(warn_overflow, has_interp),
      dim=(d.nworld, nipcedge),
      inputs=[
        m.nbvhstatic,
        m.nflex,
        m.opt.enableflags,
        m.bvh_child,
        m.bvh_nodeid,
        m.flex_contype,
        m.flex_conaffinity,
        m.flex_selfcollide,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_elemnum,
        m.flex_shellnum,
        m.flex_vertbodyid,
        m.flex_radius,
        m.flex_bvhadr,
        m.flex_vertflexid,
        m.ipc_tri_adr,
        m.ipc_tri_edge,
        m.ipc_edge,
        m.ipc_edge_tri,
        m.ipc_tet_adr,
        m.ipc_tet_tri,
        m.ipc_vert_cell_lo,
        m.ipc_vert_cell_hi,
        ws.rad,
        skip_arr,
        x,
        dfrom,
        dto,
        ws.dl,
        ws.fsweep,
        ghat,
        ws.bvh_lower,
        ws.bvh_upper,
      ],
      outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
      block_dim=128,
    )
  else:
    wp.launch(
      _ipc_cand_vert_tri_kernel(warn_overflow),
      dim=(d.nworld, m.nflexvert, nipctri),
      inputs=[
        m.opt.enableflags,
        m.flex_contype,
        m.flex_conaffinity,
        m.flex_selfcollide,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_shellnum,
        m.flex_vertbodyid,
        m.flex_bvhadr,
        m.flex_vertflexid,
        m.ipc_tri,
        m.ipc_vert_is_surf,
        m.ipc_vert_cell_lo,
        m.ipc_vert_cell_hi,
        ws.rad,
        skip_arr,
        x,
        dfrom,
        dto,
        ws.dl,
        ws.fsweep,
        ghat,
      ],
      outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
    )
    wp.launch(
      _ipc_cand_flex_edge_edge_kernel(warn_overflow),
      dim=(d.nworld, nipcedge, nipcedge),
      inputs=[
        m.opt.enableflags,
        m.flex_contype,
        m.flex_conaffinity,
        m.flex_selfcollide,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_elemnum,
        m.flex_shellnum,
        m.flex_vertbodyid,
        m.flex_bvhadr,
        m.flex_vertflexid,
        m.ipc_edge,
        m.ipc_vert_cell_lo,
        m.ipc_vert_cell_hi,
        ws.rad,
        skip_arr,
        x,
        dfrom,
        dto,
        ws.dl,
        ws.fsweep,
        ghat,
      ],
      outputs=[d.overflow, ws.ncand, ws.cand_type, ws.cand_idx, ws.cand_geom, ws.cand_ld0],
    )


def ipc_discover_or_reuse_cand0(
  m: Model,
  d: Data,
  ws: "IpcWorkspace",
  thresh: float,
  thresh_geom: float,
  ghat: float = 0.003,
  use_bvh: bool = True,
):
  """Reuses Call 1 candidates on outer == 0 when displacement margins hold, else runs discovery."""
  if bool(m.opt.disableflags & (DisableBit.CONTACT | DisableBit.CONSTRAINT)):
    ws.fsweep.zero_()
    ws.ncand.zero_()
    return

  has_flex_flex = m.has_flex_selfcollide or m.nflex > 1
  wp.launch(
    _ipc_cand0_disp_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.enableflags,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      m.ipc_vert_is_surf,
      ws.outer_iter,
      ws.world_done,
      ws.cand0_valid,
      ws.xfree,
      ws.x,
    ],
    outputs=[ws.fsweep, ws.cand0_bad, ws.need_discover, ws.any_reuse],
  )
  wp.launch(
    _ipc_cand0_decide_kernel,
    dim=d.nworld,
    inputs=[
      m.nflex,
      m.opt.enableflags,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_selfcollide,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_cellnum,
      m.flex_shellnum,
      m.flex_bvhadr,
      has_flex_flex,
      ws.max_cand,
      ghat,
      ws.outer_iter,
      ws.world_done,
      ws.cand0_valid,
      ws.cand0_bad,
      ws.naset,
      ws.frmin,
      ws.flex_has_geom,
      ws.fsweep,
    ],
    outputs=[
      ws.reuse_cand0,
      ws.discover_skip,
      ws.need_discover,
      ws.any_reuse,
    ],
  )

  def _run_discover():
    ipc_discover_candidates(
      m, d, ws, ws.xfree, ws.xfree, ws.x, thresh, thresh_geom, ghat, use_bvh=use_bvh, skip=ws.discover_skip
    )

  def _run_copy():
    wp.launch(
      _ipc_copy_aset_to_cand_kernel,
      dim=(d.nworld, ws.max_aset),
      inputs=[
        ws.reuse_cand0,
        ws.naset,
        ws.aset_type,
        ws.aset_idx,
        ws.aset_geom,
        ws.aset_ld0,
      ],
      outputs=[
        ws.ncand,
        ws.cand_type,
        ws.cand_idx,
        ws.cand_geom,
        ws.cand_ld0,
      ],
    )

  if _can_capture_if(m, ws.need_discover):
    wp.capture_if(ws.need_discover, on_true=_run_discover)
    wp.capture_if(ws.any_reuse, on_true=_run_copy)
  else:
    _run_discover()
    _run_copy()


@wp.kernel
def _ipc_eval_toi_kernel(
  # Model:
  geom_type: wp.array[int],
  geom_dataid: wp.array2d[int],
  geom_size: wp.array2d[wp.vec3],
  mesh_vertadr: wp.array[int],
  mesh_vert: wp.array[wp.vec3],
  mesh_polynum: wp.array[int],
  mesh_polyadr: wp.array[int],
  mesh_polynormal: wp.array[wp.vec3],
  mesh_polyvertadr: wp.array[int],
  mesh_polyvertnum: wp.array[int],
  mesh_polyvert: wp.array[int],
  flex_vertflexid: wp.array[int],
  # Data in:
  geom_xpos_in: wp.array2d[wp.vec3],
  geom_xquat_in: wp.array2d[wp.quat],
  # In:
  ncand: wp.array[int],
  cand_type: wp.array2d[int],
  cand_idx: wp.array2d[wp.vec4i],
  cand_geom: wp.array2d[int],
  cand_ld0: wp.array2d[float],
  geom_corners: wp.array2d[wp.vec3],
  geom_edges: wp.array3d[wp.vec3],
  world_done: wp.array[int],
  x: wp.array2d[wp.vec3],
  xfree: wp.array2d[wp.vec3],
  # Out:
  cand_toi_out: wp.array2d[float],
  alpha_min_out: wp.array[float],
):
  """Evaluates conservative advancement time-of-impact across candidates (mjc_advance)."""
  worldid, c = wp.tid()
  if world_done[worldid] != 0 or c >= wp.min(ncand[worldid], cand_type.shape[1]):
    return
  g0 = cand_ld0[worldid, c]
  if g0 >= 1e20:
    cand_toi_out[worldid, c] = -1.0
    return

  pt = cand_type[worldid, c]
  idx = cand_idx[worldid, c]
  off, nv = pair_vert_range(pt)

  v0 = idx[off]
  xf0 = xfree[worldid, v0]
  dx0 = x[worldid, v0] - xf0
  dp0 = dx0

  xf1 = wp.vec3(0.0, 0.0, 0.0)
  dx1 = wp.vec3(0.0, 0.0, 0.0)
  dp1 = wp.vec3(0.0, 0.0, 0.0)
  if nv > 1:
    v1 = idx[off + 1]
    xf1 = xfree[worldid, v1]
    dx1 = x[worldid, v1] - xf1
    dp1 = dx1

  xf2 = wp.vec3(0.0, 0.0, 0.0)
  dx2 = wp.vec3(0.0, 0.0, 0.0)
  dp2 = wp.vec3(0.0, 0.0, 0.0)
  if nv > 2:
    v2 = idx[off + 2]
    xf2 = xfree[worldid, v2]
    dx2 = x[worldid, v2] - xf2
    dp2 = dx2

  xf3 = wp.vec3(0.0, 0.0, 0.0)
  dx3 = wp.vec3(0.0, 0.0, 0.0)
  dp3 = wp.vec3(0.0, 0.0, 0.0)
  if nv > 3:
    v3 = idx[off + 3]
    xf3 = xfree[worldid, v3]
    dx3 = x[worldid, v3] - xf3
    dp3 = dx3

  # Coherent mean displacement removal for true same-flex self-collision
  if pt <= int(FlexPairType.FLEX_EDGE_EDGE):
    other = idx[1] if pt == int(FlexPairType.FLEX_VERT_TRI) else idx[2]
    if flex_vertflexid[idx[0]] == flex_vertflexid[other]:
      mean = (dp0 + dp1 + dp2 + dp3) * 0.25
      dp0 -= mean
      dp1 -= mean
      dp2 -= mean
      dp3 -= mean

  # Bound l on the gap-shrink rate per unit alpha
  l_disp = float(0.0)
  if pt == int(FlexPairType.FLEX_VERT_TRI):
    l_disp = wp.length(dp0) + wp.max(wp.length(dp1), wp.max(wp.length(dp2), wp.length(dp3)))
  elif pt == int(FlexPairType.FLEX_EDGE_EDGE):
    l_disp = wp.max(wp.length(dp0), wp.length(dp1)) + wp.max(wp.length(dp2), wp.length(dp3))
  else:
    l_disp = wp.length(dp0)
    if nv > 1:
      l_disp = wp.max(l_disp, wp.length(dp1))
    if nv > 2:
      l_disp = wp.max(l_disp, wp.length(dp2))

  # Keep _IPC_ADVANCE_GAP_FRAC and _IPC_ADVANCE_SELF_BOUND in sync with _ipc_cand0_decide_kernel.
  if l_disp < 1e-12 or g0 <= 0.0 or l_disp <= _IPC_ADVANCE_GAP_FRAC * g0:
    cand_toi_out[worldid, c] = -1.0
    return

  gt, gsz, feat_rad, gp, gR, corner, eg0, eg1, va, pa, pn = _unpack_pair_geom(
    geom_type,
    geom_dataid,
    geom_size,
    mesh_vertadr,
    mesh_polynum,
    mesh_polyadr,
    geom_xpos_in,
    geom_xquat_in,
    geom_corners,
    geom_edges,
    worldid,
    pt,
    idx,
    cand_geom[worldid, c],
  )

  use_dir = (pt != int(FlexPairType.FLEX_VERT_GEOM)) or (
    gt == int(GeomType.PLANE)
    or gt == int(GeomType.SPHERE)
    or gt == int(GeomType.CAPSULE)
    or gt == int(GeomType.BOX)
  )

  gtarget = (1.0 - _IPC_ADVANCE_GAP_FRAC) * g0
  tol = 1e-9 * g0
  inv_l_disp = 1.0 / l_disp
  t = float(0.0)

  for _it in range(32):
    p0_t = xf0 + dx0 * t
    p1_t = xf1 + dx1 * t
    p2_t = xf2 + dx2 * t
    p3_t = xf3 + dx3 * t
    g, n, _liv, lcw, _lniv = _pair_gap(
      mesh_vert,
      mesh_polynormal,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      pt,
      idx,
      gt,
      gsz,
      feat_rad,
      gp,
      gR,
      corner,
      eg0,
      eg1,
      p0_t,
      p1_t,
      p2_t,
      p3_t,
      va,
      pa,
      pn,
    )
    gn = float(-1e30)
    l_dir = l_disp
    slack = float(0.0)
    dir_ok = False
    if use_dir:
      gn, n_cert, slack = _certify_pair_sep(
        pt, gt, gsz, feat_rad, gp, gR, corner, eg0, eg1, p0_t, p1_t, p2_t, p3_t, g, n, lcw
      )
      if _it == 0:
        gn = wp.min(gn, g0)
      if gn > gtarget:
        dir_ok, l_dir = _dir_closing_rate(pt, n_cert, dx0, dx1, dx2, dx3)
    if _it == 0 and dir_ok and (l_dir <= 0.0 or gn - gtarget >= l_dir):
      cand_toi_out[worldid, c] = -1.0
      return
    room = g - gtarget
    if room <= tol:
      break
    if use_dir and _it > 0 and not dir_ok and slack > 0.0 and room <= 2.0 * slack and room <= 0.02 * g0:
      break
    reach_end = room >= (1.0 - t) * l_disp
    if dir_ok and (l_dir <= 0.0 or gn - gtarget >= (1.0 - t) * l_dir):
      reach_end = True
    if reach_end:
      t = 1.0
      break
    dt = room * inv_l_disp
    if dir_ok:
      dt = wp.max(dt, (gn - gtarget) / l_dir)
    t += dt
    if t >= 1.0:
      t = 1.0
      break

  cand_toi_out[worldid, c] = t
  if t < 1.0:
    wp.atomic_min(alpha_min_out, worldid, t)  # kernel_analyzer: ignore[atomic]


def ipc_advance(m: Model, d: Data, ws: "IpcWorkspace"):
  """Evaluates conservative advancement time-of-impact and reduces alpha_min (mjc_advance)."""
  ws.alpha_min.fill_(1.0)
  wp.launch(
    _ipc_eval_toi_kernel,
    dim=(d.nworld, ws.cand_type.shape[1]),
    inputs=[
      m.geom_type,
      m.geom_dataid,
      m.geom_size,
      m.mesh_vertadr,
      m.mesh_vert,
      m.mesh_polynum,
      m.mesh_polyadr,
      m.mesh_polynormal,
      m.mesh_polyvertadr,
      m.mesh_polyvertnum,
      m.mesh_polyvert,
      m.flex_vertflexid,
      d.geom_xpos,
      d.geom_xquat,
      ws.ncand,
      ws.cand_type,
      ws.cand_idx,
      ws.cand_geom,
      ws.cand_ld0,
      ws.geom_corners,
      ws.geom_edges,
      ws.world_done,
      ws.x,
      ws.xfree,
    ],
    outputs=[
      ws.cand_toi,
      ws.alpha_min,
    ],
  )
