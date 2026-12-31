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
"""Flex collision detection (geom vs flex triangles)."""

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import collision_primitive_core
from mujoco.mjx.third_party.mujoco_warp._src import sort
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_flex_active
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_owns_flex_flex
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_owns_flex_geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import CollisionContext
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import FlexWorkspace
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import Geom
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import flex_bvh_refit
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import mix_friction
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import mix_solimp
from mujoco.mjx.third_party.mujoco_warp._src.collision_core import mix_solref
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import ccd
from mujoco.mjx.third_party.mujoco_warp._src.collision_gjk import support as gjk_support
from mujoco.mjx.third_party.mujoco_warp._src.math import make_frame
from mujoco.mjx.third_party.mujoco_warp._src.math import orthogonals
from mujoco.mjx.third_party.mujoco_warp._src.math import quat_to_mat
from mujoco.mjx.third_party.mujoco_warp._src.math import safe_div
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAX_EPAFACES
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAX_EPAHORIZON
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXCONPAIR
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINMU
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import ContactType
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import GeomType
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import SleepState
from mujoco.mjx.third_party.mujoco_warp._src.types import mat23
from mujoco.mjx.third_party.mujoco_warp._src.types import mat63
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec12
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

_FPS_SLOTS: int = 8  # candidates per thread kept in registers during FPS
ENABLE_SAT_PREFILTER: bool = True
# traversal stack for the flex BVHs, which MuJoCo builds balanced (depth ~ log2(nelem))
_FLEX_BVH_STACK_SIZE: int = 32
_FLEX_BVH_QUERY_THREADS: int = 1 << 16
_FLEX_BVH_MAX_SPLIT_DEPTH: int = 4
_FEAT_VERT: int = 0
_FEAT_BOXROD: int = 1
_FEAT_EDGE: int = 2
_FEAT_FACE: int = 3
_FEAT_INTERIOR: int = 4
# matches MuJoCo C mjUSESINGLE tolerances (double uses 1e-10 / 1e-9, so near-vertex
# witnesses may classify as VERT in float32 vs EDGE in double)
_ANALYTIC_FLEX_DEDUP_EPS: float = 1e-5
_MIN_FLEX_DEDUP_POS_TOL: float = 1e-5
_FLEX_DEDUP_NORMAL_COS: float = 0.99
# non-analytic vertex caps tolerate slightly larger GJK/EPA tangent wobble at sharp collider apices
_FLEX_DEDUP_VERT_NORMAL_COS: float = 0.9
_INF_VERT: int = 2147483647
# Sleep mask bits per (world, body/flex): a pair collides iff (s1 | s2) == _AWAKE_NOW.
_AWAKE_NOW: int = 1
_AWAKE_PREV: int = 2

_vec_bvh_stack = wp.types.vector(length=_FLEX_BVH_STACK_SIZE, dtype=int)


def _can_capture_if(m: Model, cond: wp.array) -> bool:
  """Whether wp.capture_if should emit a CUDA conditional graph node (skipping eager host syncs)."""
  return (
    bool(m.opt.graph_conditional)
    and cond.device.is_cuda
    # Mirror wp.capture_if's lookup to avoid its eager readback on external/forked captures.
    and cond.device.captures.get(cond.device.stream) is not None
  )


@wp.func
def _cmp_vec2i(a: wp.vec2i, b: wp.vec2i) -> int:
  """Lexicographic comparison of two vec2i values (-1, 0, or 1)."""
  for k in range(2):
    if a[k] != b[k]:
      return -1 if a[k] < b[k] else 1
  return 0


@wp.func
def _cmp_vec3f(a: wp.vec3, b: wp.vec3) -> int:
  """Lexicographic comparison of two vec3 values using total float bit order (-1, 0, or 1)."""
  for k in range(3):
    ka = sort.float_key(wp.cast(a[k], wp.uint32))
    kb = sort.float_key(wp.cast(b[k], wp.uint32))
    if ka != kb:
      return -1 if ka < kb else 1
  return 0


@wp.func
def _flex_element_aabb_filter(
  # In:
  box1_min: wp.vec3,
  box1_max: wp.vec3,
  box2_min: wp.vec3,
  box2_max: wp.vec3,
):
  """Return True if the two AABBs do NOT intersect (discard pair)."""
  if box1_max[0] < box2_min[0] or box1_min[0] > box2_max[0]:
    return True
  if box1_max[1] < box2_min[1] or box1_min[1] > box2_max[1]:
    return True
  if box1_max[2] < box2_min[2] or box1_min[2] > box2_max[2]:
    return True
  return False


@wp.func
def _axis_separated(
  # In:
  p0: wp.vec3,
  p1: wp.vec3,
  p2: wp.vec3,
  q0: wp.vec3,
  q1: wp.vec3,
  q2: wp.vec3,
  ax: wp.vec3,
  cutoff_sq: float,
) -> bool:
  min1 = wp.min(wp.dot(p0, ax), wp.min(wp.dot(p1, ax), wp.dot(p2, ax)))
  max1 = wp.max(wp.dot(p0, ax), wp.max(wp.dot(p1, ax), wp.dot(p2, ax)))
  min2 = wp.min(wp.dot(q0, ax), wp.min(wp.dot(q1, ax), wp.dot(q2, ax)))
  max2 = wp.max(wp.dot(q0, ax), wp.max(wp.dot(q1, ax), wp.dot(q2, ax)))
  diff = wp.max(min1 - max2, min2 - max1)
  if diff > 0.0:
    lax_sq = wp.length_sq(ax)
    if lax_sq > 1e-12 and diff * diff > cutoff_sq * lax_sq:
      return True
  return False


@wp.func
def _point_segment_axis(p: wp.vec3, a: wp.vec3, b: wp.vec3) -> wp.vec3:
  ab = b - a
  ab_len_sq = wp.length_sq(ab)
  if ab_len_sq > 1e-12:
    ap = p - a
    t = wp.clamp(wp.dot(ap, ab) / ab_len_sq, 0.0, 1.0)
    return ap - t * ab
  return p - a


@wp.func
def _triangle_sat_separated(
  # In:
  p0: wp.vec3,
  p1: wp.vec3,
  p2: wp.vec3,
  q0: wp.vec3,
  q1: wp.vec3,
  q2: wp.vec3,
  cutoff_sq: float,
) -> bool:
  """Returns True if two triangles inflated by cutoff are separated (no contact possible)."""
  e1_0 = p1 - p0
  e1_1 = p2 - p1
  e1_2 = p0 - p2

  # Face normal of triangle 1
  n1 = wp.cross(e1_0, e1_1)
  p_proj = wp.dot(p0, n1)
  q0_d = wp.dot(q0, n1)
  q1_d = wp.dot(q1, n1)
  q2_d = wp.dot(q2, n1)
  diff1 = wp.max(p_proj - wp.max(q0_d, wp.max(q1_d, q2_d)), wp.min(q0_d, wp.min(q1_d, q2_d)) - p_proj)
  if diff1 > 0.0:
    ln1_sq = wp.length_sq(n1)
    if ln1_sq > 1e-12 and diff1 * diff1 > cutoff_sq * ln1_sq:
      return True

  # Face normal of triangle 2
  e2_0 = q1 - q0
  e2_1 = q2 - q1
  e2_2 = q0 - q2
  n2 = wp.cross(e2_0, e2_1)
  q_proj = wp.dot(q0, n2)
  p0_d = wp.dot(p0, n2)
  p1_d = wp.dot(p1, n2)
  p2_d = wp.dot(p2, n2)
  diff2 = wp.max(wp.min(p0_d, wp.min(p1_d, p2_d)) - q_proj, q_proj - wp.max(p0_d, wp.max(p1_d, p2_d)))
  if diff2 > 0.0:
    ln2_sq = wp.length_sq(n2)
    if ln2_sq > 1e-12 and diff2 * diff2 > cutoff_sq * ln2_sq:
      return True

  # Edge-edge cross products (3x3 = 9 axes)
  for i in range(3):
    e1 = e1_0
    if i == 1:
      e1 = e1_1
    elif i == 2:
      e1 = e1_2
    for j in range(3):
      e2 = e2_0
      if j == 1:
        e2 = e2_1
      elif j == 2:
        e2 = e2_2
      if _axis_separated(p0, p1, p2, q0, q1, q2, wp.cross(e1, e2), cutoff_sq):
        return True

  # In-plane edge normals for triangle 1 (3 axes)
  for i in range(3):
    e = e1_0
    if i == 1:
      e = e1_1
    elif i == 2:
      e = e1_2
    if _axis_separated(p0, p1, p2, q0, q1, q2, wp.cross(e, n1), cutoff_sq):
      return True

  # In-plane edge normals for triangle 2 (3 axes)
  for i in range(3):
    e = e2_0
    if i == 1:
      e = e2_1
    elif i == 2:
      e = e2_2
    if _axis_separated(p0, p1, p2, q0, q1, q2, wp.cross(e, n2), cutoff_sq):
      return True

  # Vertex-to-vertex axes (3x3 = 9 axes)
  for i in range(3):
    p = p0
    if i == 1:
      p = p1
    elif i == 2:
      p = p2
    for j in range(3):
      q = q0
      if j == 1:
        q = q1
      elif j == 2:
        q = q2
      if _axis_separated(p0, p1, p2, q0, q1, q2, p - q, cutoff_sq):
        return True

  # Vertex-to-edge axes: vertices of T1 to edges of T2 (9 axes)
  for i in range(3):
    p = p0
    if i == 1:
      p = p1
    elif i == 2:
      p = p2
    for j in range(3):
      qa = q0
      qb = q1
      if j == 1:
        qa = q1
        qb = q2
      elif j == 2:
        qa = q2
        qb = q0
      if _axis_separated(p0, p1, p2, q0, q1, q2, _point_segment_axis(p, qa, qb), cutoff_sq):
        return True

  # Vertex-to-edge axes: vertices of T2 to edges of T1 (9 axes)
  for i in range(3):
    q = q0
    if i == 1:
      q = q1
    elif i == 2:
      q = q2
    for j in range(3):
      pa = p0
      pb = p1
      if j == 1:
        pa = p1
        pb = p2
      elif j == 2:
        pa = p2
        pb = p0
      if _axis_separated(p0, p1, p2, q0, q1, q2, _point_segment_axis(q, pa, pb), cutoff_sq):
        return True

  return False


@wp.func
def _flex_has_awake_dofs(
  # Model:
  body_treeid: wp.array[int],
  jnt_bodyid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodeadr: wp.array[int],
  flex_nodenum: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_rod_has_twist: wp.array[bool],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_jnt: wp.array[int],
  # In:
  awake: wp.array2d[int],
  worldid: int,
  flexid: int,
) -> bool:
  """Returns True if a flex has any awake dynamic body (matching hasAwakeDofs)."""
  if flex_interp[flexid] != 0:
    adr = flex_nodeadr[flexid]
    for i in range(flex_nodenum[flexid]):
      b = flex_nodebodyid[adr + i]
      if b >= 0 and body_treeid[b] >= 0 and awake[worldid, b] == int(SleepState.AWAKE):
        return True
  else:
    adr = flex_vertadr[flexid]
    for i in range(flex_vertnum[flexid]):
      b = flex_vertbodyid[adr + i]
      if b >= 0 and body_treeid[b] >= 0 and awake[worldid, b] == int(SleepState.AWAKE):
        return True

  if flex_rod_has_twist[flexid]:
    eadr = flex_rod_edgeadr[flexid]
    for e in range(flex_rod_edgenum[flexid]):
      j = flex_rodedge_jnt[eadr + e]
      if j >= 0:
        b = jnt_bodyid[j]
        if b >= 0 and body_treeid[b] >= 0 and awake[worldid, b] == int(SleepState.AWAKE):
          return True

  return False


@cache_kernel
def _compute_bodyflex_awake(incremental: bool, check_woke: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nbody: int,
    body_treeid: wp.array[int],
    jnt_bodyid: wp.array[int],
    flex_interp: wp.array[int],
    flex_nodeadr: wp.array[int],
    flex_nodenum: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_vertnum: wp.array[int],
    flex_nodebodyid: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    # Data in:
    body_awake_in: wp.array2d[int],
    # In:
    awake_prev_in: wp.array2d[int],
    woke_in: wp.array[int],
    # Out:
    bodyflex_awake_out: wp.array2d[int],
  ):
    """Packs current and prior hasAwakeDofs bits for bodies and flexes."""
    worldid, bfid = wp.tid()
    if wp.static(check_woke):
      if woke_in[0] == 0:
        # Mark all entries as already visited so downstream flex kernels exit immediately.
        bodyflex_awake_out[worldid, bfid] = _AWAKE_PREV
        return

    mask = int(0)
    if bfid < nbody:
      if body_treeid[bfid] >= 0:
        if body_awake_in[worldid, bfid] == int(SleepState.AWAKE):
          mask = _AWAKE_NOW
        if wp.static(incremental):
          if awake_prev_in[worldid, bfid] == int(SleepState.AWAKE):
            mask = mask | _AWAKE_PREV
    else:
      flexid = bfid - nbody
      if _flex_has_awake_dofs(
        body_treeid,
        jnt_bodyid,
        flex_interp,
        flex_nodeadr,
        flex_nodenum,
        flex_vertadr,
        flex_vertnum,
        flex_nodebodyid,
        flex_vertbodyid,
        flex_rod_has_twist,
        flex_rod_edgeadr,
        flex_rod_edgenum,
        flex_rodedge_jnt,
        body_awake_in,
        worldid,
        flexid,
      ):
        mask = _AWAKE_NOW
      if wp.static(incremental):
        if _flex_has_awake_dofs(
          body_treeid,
          jnt_bodyid,
          flex_interp,
          flex_nodeadr,
          flex_nodenum,
          flex_vertadr,
          flex_vertnum,
          flex_nodebodyid,
          flex_vertbodyid,
          flex_rod_has_twist,
          flex_rod_edgeadr,
          flex_rod_edgenum,
          flex_rodedge_jnt,
          awake_prev_in,
          worldid,
          flexid,
        ):
          mask = mask | _AWAKE_PREV

    bodyflex_awake_out[worldid, bfid] = mask

  return kernel


@wp.func
def _flex_contact_adhesion(
  # Model:
  flex_adhesion: wp.array[float],
  flex_dim: wp.array[int],
  flex_radius: wp.array[float],
  # In:
  flexid: int,
) -> float:
  """Per-particle adhesive force (N) for a flex contact side (0 for dim >= 1)."""
  if flex_dim[flexid] != 0:
    return 0.0
  r = flex_radius[flexid]
  return flex_adhesion[flexid] * wp.pi * r * r


@wp.kernel(module="unique", enable_backward=False, grid_stride=False)
def _flex_broadphase_bounds(
  # Model:
  flex_margin: wp.array[float],
  flex_gap: wp.array[float],
  flex_vertadr: wp.array[int],
  flex_vertnum: wp.array[int],
  flex_radius: wp.array[float],
  flex_rod_is_box: wp.array[bool],
  flex_rod_box_size: wp.array[wp.vec2],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # Data out:
  flex_aabb_min_out: wp.array2d[wp.vec3],
  flex_aabb_max_out: wp.array2d[wp.vec3],
):
  worldid, flexid = wp.tid()

  start = flex_vertadr[flexid]
  num = flex_vertnum[flexid]
  if num == 0:
    return

  min_bound = wp.vec3(MJ_MAXVAL, MJ_MAXVAL, MJ_MAXVAL)
  max_bound = wp.vec3(-MJ_MAXVAL, -MJ_MAXVAL, -MJ_MAXVAL)

  for i in range(num):
    pos = flexvert_xpos_in[worldid, start + i]
    min_bound = wp.min(min_bound, pos)
    max_bound = wp.max(max_bound, pos)

  margin = flex_margin[flexid] + flex_gap[flexid]
  rad = flex_radius[flexid]
  is_box, box_2d = support.rod_box_size(flex_rod_is_box, flex_rod_box_size, flexid)
  if is_box:
    rad = wp.max(rad, wp.length(box_2d))
  bound = rad + margin
  inflate = wp.vec3(bound, bound, bound)

  flex_aabb_min_out[worldid, flexid] = min_bound - inflate
  flex_aabb_max_out[worldid, flexid] = max_bound + inflate


# TODO(team): generalize into a shared contact parameter mixing function
#   (mj_contactParam) that works for both geom-geom and geom-flex contacts.
@wp.func
def _mix_flex_contact_params(
  # In:
  fricmix: int,
  solmix: int,
  a_condim: int,
  a_priority: int,
  a_solref: wp.vec2,
  a_solimp: vec5,
  a_friction: wp.vec3,
  a_gap: float,
  a_adhesion: float,
  b_condim: int,
  b_priority: int,
  b_solref: wp.vec2,
  b_solimp: vec5,
  b_friction: wp.vec3,
  b_gap: float,
  b_adhesion: float,
) -> tuple[int, float, wp.vec2, vec5, vec5, float]:
  """Mix contact parameters between geom and flex, matching mj_contactParam."""
  gap = a_gap + b_gap

  if a_priority > b_priority:
    condim = a_condim
    solref = a_solref
    solimp = a_solimp
    fri = a_friction
    adhesion = a_adhesion
  elif a_priority < b_priority:
    condim = b_condim
    solref = b_solref
    solimp = b_solimp
    fri = b_friction
    adhesion = b_adhesion
  else:
    # same priority
    adhesion = a_adhesion + b_adhesion
    condim = wp.max(a_condim, b_condim)
    solref = mix_solref(a_solref, b_solref, solmix)
    solimp = mix_solimp(a_solimp, b_solimp, solmix)

    fri = mix_friction(a_friction, b_friction, fricmix)

  # unpack 5D friction with MJ_MINMU floor
  friction = vec5(
    wp.max(MJ_MINMU, fri[0]),
    wp.max(MJ_MINMU, fri[0]),
    wp.max(MJ_MINMU, fri[1]),
    wp.max(MJ_MINMU, fri[2]),
    wp.max(MJ_MINMU, fri[2]),
  )

  return condim, gap, solref, solimp, friction, adhesion


@wp.func
def _write_candidate(
  # In:
  max_candidates: int,
  dist: float,
  pos: wp.vec3,
  nrm: wp.vec3,
  geom: int,
  flexid1: int,
  flexid2: int,
  elemid: int,
  vertid: int,
  worldid: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
) -> int:
  if dist >= MJ_MAXVAL:
    return -1

  candid = wp.atomic_add(ncand_out, 0, 1)  # kernel_analyzer: ignore[atomic]
  if candid >= max_candidates:
    if warn_overflow:
      wp.printf(
        "flex candidate overflow - please increase naconmax beyond %u\n"
        "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
        max_candidates,
      )
    wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.NARROWPHASE))
    return -1

  cand_dist_out[candid] = dist
  cand_pos_out[candid] = pos
  cand_nrm_out[candid] = nrm
  if geom >= 0:
    cand_geom_out[candid] = wp.vec2i(geom, -1)
    cand_flex_out[candid] = wp.vec2i(flexid1, flexid2)
    cand_elem_out[candid] = wp.vec2i(-1, elemid)
    cand_vert_out[candid] = wp.vec2i(-1, vertid)
  elif geom == -2:
    cand_geom_out[candid] = wp.vec2i(-1, -1)
    cand_flex_out[candid] = wp.vec2i(flexid1, flexid2)
    cand_elem_out[candid] = wp.vec2i(elemid, vertid)
    cand_vert_out[candid] = wp.vec2i(-1, -1)
  else:
    cand_geom_out[candid] = wp.vec2i(-1, -1)
    cand_flex_out[candid] = wp.vec2i(flexid1, flexid2)
    cand_elem_out[candid] = wp.vec2i(-1, elemid)
    cand_vert_out[candid] = wp.vec2i(vertid, -1)
  cand_worldid_out[candid] = worldid
  return candid


@wp.func
def _hash_mix_u64(h: wp.uint64, x: int) -> wp.uint64:
  """Mixes a 32-bit integer into a 64-bit hash state."""
  return h ^ (wp.uint64(wp.uint32(x)) + wp.uint64(0x9E3779B97F4A7C15) + (h << wp.uint64(6)) + (h >> wp.uint64(2)))


@wp.func
def _match_tri_vertex(
  # In:
  q: wp.vec3,
  t1: wp.vec3,
  t2: wp.vec3,
  t3: wp.vec3,
  lv0: int,
  lv1: int,
  lv2: int,
  tol_sq: float,
) -> wp.vec3i:
  """Returns (matched local vert, opposite vert a, opposite vert b), or (-1, -1, -1)."""
  if wp.length_sq(q - t1) <= tol_sq:
    return wp.vec3i(lv0, lv1, lv2)
  if wp.length_sq(q - t2) <= tol_sq:
    return wp.vec3i(lv1, lv0, lv2)
  if wp.length_sq(q - t3) <= tol_sq:
    return wp.vec3i(lv2, lv0, lv1)
  return wp.vec3i(-1, -1, -1)


@wp.func
def _write_claimed_tri_candidate(
  # In:
  max_candidates: int,
  dist: float,
  pos: wp.vec3,
  nrm: wp.vec3,
  geomid: int,
  flexid: int,
  elemid: int,
  worldid: int,
  gvertid: int,
  mode_face: int,
  u0: int,
  u1: int,
  claim_mask: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  claim_key_out: wp.array[wp.uint64],
  claim_win_out: wp.array[wp.uint64],
  cand_claim_slot_out: wp.array[int],
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
):
  """Deduplicates identical 2D triangle vertex hits via an atomic claim table before write."""
  if dist >= MJ_MAXVAL:
    return

  slot = int(-1)
  if (
    claim_mask > 0
    and gvertid >= 0
    and worldid < (1 << 18)
    and geomid < (1 << 18)
    and gvertid < (1 << 24)
    and u0 < (1 << 21)
    and u1 < (1 << 21)
    and elemid < (1 << 21)
  ):
    # pack (worldid:18 | geomid:18 | gvertid:24 | mode_face:3) into 63 bits
    key = (
      (wp.uint64(worldid) << wp.uint64(45))
      | (wp.uint64(geomid) << wp.uint64(27))
      | (wp.uint64(gvertid) << wp.uint64(3))
      | wp.uint64(mode_face)
    )
    lo = wp.min(u0, u1)
    hi = wp.max(u0, u1)
    # order-invariant canonical code keyed by sorted opposite vertex ids above local element id
    win_code = (wp.uint64(lo) << wp.uint64(42)) | (wp.uint64(hi) << wp.uint64(21)) | wp.uint64(elemid)
    h = _hash_mix_u64(_hash_mix_u64(wp.uint64(0), int(key & wp.uint64(0xFFFFFFFF))), int(key >> wp.uint64(32)))
    base = int(h & wp.uint64(claim_mask))
    empty = ~wp.uint64(0)
    for p in range(4):
      cand_slot = (base + p) & claim_mask
      prev = wp.atomic_cas(claim_key_out, cand_slot, empty, key)  # kernel_analyzer: ignore[atomic]
      if prev == empty or prev == key:
        wp.atomic_min(claim_win_out, cand_slot, win_code)  # kernel_analyzer: ignore[atomic]
        if prev == key:
          return
        slot = cand_slot
        break

  candid = _write_candidate(
    max_candidates,
    dist,
    pos,
    nrm,
    geomid,
    -1,
    flexid,
    elemid,
    -1,
    worldid,
    warn_overflow,
    overflow_out,
    cand_dist_out,
    cand_pos_out,
    cand_nrm_out,
    cand_geom_out,
    cand_flex_out,
    cand_elem_out,
    cand_vert_out,
    cand_worldid_out,
    ncand_out,
  )
  if slot >= 0 and candid >= 0:
    cand_claim_slot_out[candid] = slot


@wp.func
def _collide_geom_sphere_detect(
  # In:
  max_candidates: int,
  gtype: int,
  pos: wp.vec3,
  rot: wp.mat33,
  size_val: wp.vec3,
  sphere_pos: wp.vec3,
  sphere_radius: float,
  margin: float,
  geomid: int,
  flexid: int,
  elemid: int,
  vertex_id: int,
  worldid: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
):
  dist = float(collision_primitive_core.MJ_MAXVAL)
  contact_pos = wp.vec3(0.0, 0.0, 0.0)
  nrm = wp.vec3(0.0, 0.0, 0.0)

  if gtype == int(GeomType.SPHERE):
    g_axis = wp.vec3(rot[0, 2], rot[1, 2], rot[2, 2])
    dist, contact_pos, nrm = collision_primitive_core.sphere_sphere(
      pos, size_val[0], sphere_pos, sphere_radius, g_axis, wp.vec3(0.0, 0.0, 1.0)
    )
  elif gtype == int(GeomType.CAPSULE):
    g_axis = wp.vec3(rot[0, 2], rot[1, 2], rot[2, 2])
    dist, contact_pos, cap_nrm = collision_primitive_core.sphere_capsule(
      sphere_pos, wp.vec3(0.0, 0.0, 1.0), sphere_radius, pos, g_axis, size_val[0], size_val[1]
    )
    nrm = -cap_nrm
  elif gtype == int(GeomType.CYLINDER):
    g_axis = wp.vec3(rot[0, 2], rot[1, 2], rot[2, 2])
    dist, contact_pos, cyl_nrm = collision_primitive_core.sphere_cylinder(
      sphere_pos, wp.vec3(0.0, 0.0, 1.0), sphere_radius, pos, g_axis, size_val[0], size_val[1]
    )
    nrm = -cyl_nrm
  elif gtype == int(GeomType.BOX):
    dist, contact_pos, box_nrm = collision_primitive_core.sphere_box(sphere_pos, sphere_radius, pos, rot, size_val)
    nrm = -box_nrm

  if dist < margin:
    _write_candidate(
      max_candidates,
      dist,
      contact_pos,
      nrm,
      geomid,
      -1,
      flexid,
      elemid,
      vertex_id,
      worldid,
      warn_overflow,
      overflow_out,
      cand_dist_out,
      cand_pos_out,
      cand_nrm_out,
      cand_geom_out,
      cand_flex_out,
      cand_elem_out,
      cand_vert_out,
      cand_worldid_out,
      ncand_out,
    )


@wp.func
def _collide_geom_capsule_detect(
  # In:
  max_candidates: int,
  gtype: int,
  pos: wp.vec3,
  rot: wp.mat33,
  size_val: wp.vec3,
  cap_pos: wp.vec3,
  cap_axis: wp.vec3,
  cap_radius: float,
  cap_half_len: float,
  margin: float,
  geomid: int,
  flexid: int,
  elemid: int,
  vertex_id: int,
  worldid: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
):
  if gtype == int(GeomType.SPHERE):
    sphere_radius = size_val[0]
    dist, contact_pos, nrm = collision_primitive_core.sphere_capsule(
      pos, rot[:, 2], sphere_radius, cap_pos, cap_axis, cap_radius, cap_half_len
    )
    if dist < margin:
      _write_candidate(
        max_candidates,
        dist,
        contact_pos,
        nrm,
        geomid,
        -1,
        flexid,
        elemid,
        vertex_id,
        worldid,
        warn_overflow,
        overflow_out,
        cand_dist_out,
        cand_pos_out,
        cand_nrm_out,
        cand_geom_out,
        cand_flex_out,
        cand_elem_out,
        cand_vert_out,
        cand_worldid_out,
        ncand_out,
      )
    return

  dists = wp.vec2(collision_primitive_core.MJ_MAXVAL, collision_primitive_core.MJ_MAXVAL)
  poss = mat23(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  nrms = mat23(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

  if gtype == int(GeomType.CAPSULE):
    g_radius = size_val[0]
    g_half_len = size_val[1]
    g_axis = wp.vec3(rot[0, 2], rot[1, 2], rot[2, 2])
    dists, poss, nrms = collision_primitive_core.capsule_capsule(
      pos, g_axis, g_radius, g_half_len, cap_pos, cap_axis, cap_radius, cap_half_len
    )
  elif gtype == int(GeomType.BOX):
    dists, poss, box_nrms = collision_primitive_core.capsule_box(
      cap_pos, cap_axis, cap_radius, cap_half_len, pos, rot, size_val
    )
    nrms = -box_nrms

  for i in range(2):
    if dists[i] < margin:
      _write_candidate(
        max_candidates,
        dists[i],
        poss[i],
        nrms[i],
        geomid,
        -1,
        flexid,
        elemid,
        vertex_id,
        worldid,
        warn_overflow,
        overflow_out,
        cand_dist_out,
        cand_pos_out,
        cand_nrm_out,
        cand_geom_out,
        cand_flex_out,
        cand_elem_out,
        cand_vert_out,
        cand_worldid_out,
        ncand_out,
      )


@wp.func
def _collide_geom_box_rod_detect(
  # In:
  max_candidates: int,
  gtype: int,
  pos: wp.vec3,
  rot: wp.mat33,
  size_val: wp.vec3,
  box_pos: wp.vec3,
  box_rot: wp.mat33,
  box_size: wp.vec3,
  margin: float,
  geomid: int,
  flexid: int,
  elemid: int,
  vertex_id: int,
  worldid: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
):
  if gtype == int(GeomType.SPHERE):
    dist, contact_pos, nrm = collision_primitive_core.sphere_box(pos, size_val[0], box_pos, box_rot, box_size)
    if dist < margin:
      _write_candidate(
        max_candidates,
        dist,
        contact_pos,
        nrm,
        geomid,
        -1,
        flexid,
        elemid,
        vertex_id,
        worldid,
        warn_overflow,
        overflow_out,
        cand_dist_out,
        cand_pos_out,
        cand_nrm_out,
        cand_geom_out,
        cand_flex_out,
        cand_elem_out,
        cand_vert_out,
        cand_worldid_out,
        ncand_out,
      )
    return

  if gtype == int(GeomType.CAPSULE):
    g_axis = wp.vec3(rot[0, 2], rot[1, 2], rot[2, 2])
    dists, poss, nrms = collision_primitive_core.capsule_box(pos, g_axis, size_val[0], size_val[1], box_pos, box_rot, box_size)
    for i in range(2):
      if dists[i] < margin:
        _write_candidate(
          max_candidates,
          dists[i],
          poss[i],
          nrms[i],
          geomid,
          -1,
          flexid,
          elemid,
          vertex_id,
          worldid,
          warn_overflow,
          overflow_out,
          cand_dist_out,
          cand_pos_out,
          cand_nrm_out,
          cand_geom_out,
          cand_flex_out,
          cand_elem_out,
          cand_vert_out,
          cand_worldid_out,
          ncand_out,
        )
    return

  if gtype == int(GeomType.BOX):
    ncon, b_dists, b_poss, b_nrm = collision_primitive_core.box_box(pos, rot, size_val, box_pos, box_rot, box_size, margin)
    for i in range(ncon):
      if b_dists[i] < margin:
        _write_candidate(
          max_candidates,
          b_dists[i],
          b_poss[i],
          b_nrm,
          geomid,
          -1,
          flexid,
          elemid,
          vertex_id,
          worldid,
          warn_overflow,
          overflow_out,
          cand_dist_out,
          cand_pos_out,
          cand_nrm_out,
          cand_geom_out,
          cand_flex_out,
          cand_elem_out,
          cand_vert_out,
          cand_worldid_out,
          ncand_out,
        )


@wp.func
def _canonical_capsule_tri_vertex(
  # In:
  pos: wp.vec3,
  cap_axis: wp.vec3,
  cap_radius: float,
  cap_half_len: float,
  t1: wp.vec3,
  t2: wp.vec3,
  t3: wp.vec3,
  vert_adr: int,
  lv0: int,
  lv1: int,
  lv2: int,
  tri_radius: float,
  margin: float,
  dist: float,
  cpos: wp.vec3,
  nrm: wp.vec3,
) -> tuple[float, wp.vec3, wp.vec3, int, int, int]:
  """Canonicalizes a sphere or capsule single-vertex triangle hit for order-invariant claims."""
  if dist < MJ_MAXVAL:
    tri_scale_sq = wp.max(wp.length_sq(t2 - t1), wp.max(wp.length_sq(t3 - t2), wp.length_sq(t1 - t3)))
    vert_tol_sq = wp.max(1e-10 * tri_scale_sq, 1e-12)
    vert_tol = wp.sqrt(vert_tol_sq)
    clear_eps = wp.max(1e-5, 10.0 * vert_tol)
    if dist > -(cap_radius + tri_radius) + clear_eps:
      q = cpos + nrm * (tri_radius + 0.5 * dist)
      mv = _match_tri_vertex(q, t1, t2, t3, lv0, lv1, lv2, vert_tol_sq)
      if mv[0] >= 0:
        t_v = t1 if mv[0] == lv0 else (t2 if mv[0] == lv1 else t3)
        # defer triangle-dependent regime-2 exits and secondary endpoints to full sorted dedup
        center = pos
        if cap_half_len > 0.0:
          center = pos + cap_axis * wp.clamp(wp.dot(t_v - pos, cap_axis), -cap_half_len, cap_half_len)
        dist_v, pos_v, nrm_v = collision_primitive_core.sphere_sphere(
          center, cap_radius, t_v, tri_radius, wp.vec3(0.0), wp.vec3(0.0)
        )
        if (
          dist_v <= margin
          and dist_v > -(cap_radius + tri_radius) + clear_eps
          and wp.dot(nrm, nrm_v) > 0.9999
          and wp.abs(dist - dist_v) <= vert_tol
        ):
          return dist_v, pos_v, nrm_v, vert_adr + mv[0], mv[1], mv[2]
  return dist, cpos, nrm, -1, 0, 0


@wp.func
def _collide_geom_triangle_detect(
  # In:
  max_candidates: int,
  gtype: int,
  pos: wp.vec3,
  rot: wp.mat33,
  size_val: wp.vec3,
  t1: wp.vec3,
  t2: wp.vec3,
  t3: wp.vec3,
  nbr_mask: int,
  edge_own: int,
  nbr_active: int,
  nbr0: wp.vec3,
  nbr1: wp.vec3,
  nbr2: wp.vec3,
  tri_radius: float,
  margin: float,
  geomid: int,
  flexid: int,
  elemid: int,
  vertex_id: int,
  vert_adr: int,
  lv0: int,
  lv1: int,
  lv2: int,
  worldid: int,
  claim_mask: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  claim_key_out: wp.array[wp.uint64],
  claim_win_out: wp.array[wp.uint64],
  cand_claim_slot_out: wp.array[int],
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
):
  if gtype == int(GeomType.SPHERE):
    sphere_radius = size_val[0]
    dist, contact_pos, nrm = collision_primitive_core.sphere_triangle(pos, sphere_radius, t1, t2, t3, tri_radius, margin)
    dist, contact_pos, nrm, gvertid, u0, u1 = _canonical_capsule_tri_vertex(
      pos,
      wp.vec3(0.0, 0.0, 0.0),
      sphere_radius,
      0.0,
      t1,
      t2,
      t3,
      vert_adr,
      lv0,
      lv1,
      lv2,
      tri_radius,
      margin,
      dist,
      contact_pos,
      nrm,
    )
    _write_claimed_tri_candidate(
      max_candidates,
      dist,
      contact_pos,
      nrm,
      geomid,
      flexid,
      elemid,
      worldid,
      gvertid,
      0,
      u0,
      u1,
      claim_mask,
      warn_overflow,
      overflow_out,
      claim_key_out,
      claim_win_out,
      cand_claim_slot_out,
      cand_dist_out,
      cand_pos_out,
      cand_nrm_out,
      cand_geom_out,
      cand_flex_out,
      cand_elem_out,
      cand_vert_out,
      cand_worldid_out,
      ncand_out,
    )
    return

  if gtype == int(GeomType.CAPSULE):
    cap_radius = size_val[0]
    cap_half_len = size_val[1]
    cap_axis = rot[:, 2]
    ncon, cap_dists, cap_poss, cap_nrms = collision_primitive_core.capsule_triangle(
      pos,
      cap_axis,
      cap_radius,
      cap_half_len,
      t1,
      t2,
      t3,
      tri_radius,
      margin,
      nbr_mask,
      edge_own,
      nbr_active,
      nbr0,
      nbr1,
      nbr2,
    )
    for i in range(ncon):
      c_dist, c_pos, c_nrm, gvertid, u0, u1 = _canonical_capsule_tri_vertex(
        pos,
        cap_axis,
        cap_radius,
        cap_half_len,
        t1,
        t2,
        t3,
        vert_adr,
        lv0,
        lv1,
        lv2,
        tri_radius,
        margin,
        cap_dists[i],
        cap_poss[i],
        cap_nrms[i],
      )
      _write_claimed_tri_candidate(
        max_candidates,
        c_dist,
        c_pos,
        c_nrm,
        geomid,
        flexid,
        elemid,
        worldid,
        gvertid,
        0,
        u0,
        u1,
        claim_mask,
        warn_overflow,
        overflow_out,
        claim_key_out,
        claim_win_out,
        cand_claim_slot_out,
        cand_dist_out,
        cand_pos_out,
        cand_nrm_out,
        cand_geom_out,
        cand_flex_out,
        cand_elem_out,
        cand_vert_out,
        cand_worldid_out,
        ncand_out,
      )
    return

  if gtype == int(GeomType.BOX):
    box_rotT = wp.transpose(rot)
    v0 = box_rotT @ (t1 - pos)
    v1 = box_rotT @ (t2 - pos)
    v2 = box_rotT @ (t3 - pos)
    separated, regime2, valid_tri, plane_straddles, touch, best_gap, best_axis, best_kind, best_idx = (
      collision_primitive_core.box_triangle_sat(v0, v1, v2, size_val, tri_radius, margin, nbr_mask)
    )
    if separated:
      return
    if regime2:
      ncon, r2_d, r2_p, r2_n = collision_primitive_core.box_triangle_regime2(
        v0, v1, v2, t1, t2, t3, pos, rot, size_val, tri_radius, margin, touch, best_gap, best_axis, best_kind, best_idx
      )
      # key discrete box face exit normals into slots 1..6 so differing exit axes never merge
      mode_face = int(0)
      face_ax = int(0)
      face_sign = float(0.0)
      face_nrm = wp.vec3(0.0, 0.0, 0.0)
      for ax in range(3):
        proj = wp.dot(r2_n, rot[:, ax])
        if wp.abs(proj) > 0.99999:
          face_ax = ax
          face_sign = 1.0 if proj > 0.0 else -1.0
          face_nrm = face_sign * rot[:, ax]
          mode_face = 1 + 2 * ax + (1 if proj > 0.0 else 0)
          break
      vert_tol_sq = 0.0
      vert_tol = 0.0
      if mode_face > 0 and ncon > 0:
        tri_scale_sq = wp.max(wp.length_sq(t2 - t1), wp.max(wp.length_sq(t3 - t2), wp.length_sq(t1 - t3)))
        vert_tol_sq = wp.max(1e-10 * tri_scale_sq, 1e-12)
        vert_tol = wp.sqrt(vert_tol_sq)
      for i in range(ncon):
        c_dist = r2_d[i]
        c_pos = r2_p[i]
        c_nrm = r2_n
        gvertid = -1
        u0 = 0
        u1 = 0
        if mode_face > 0 and c_dist < MJ_MAXVAL:
          q = c_pos + c_nrm * (tri_radius + 0.5 * c_dist)
          mv = _match_tri_vertex(q, t1, t2, t3, lv0, lv1, lv2, vert_tol_sq)
          if mv[0] >= 0:
            t_v = t1 if mv[0] == lv0 else (t2 if mv[0] == lv1 else t3)
            v_v = v0 if mv[0] == lv0 else (v1 if mv[0] == lv1 else v2)
            # project matched vertex directly onto the discrete face axis for bit-identical claims
            dist_v = face_sign * v_v[face_ax] - size_val[face_ax] - tri_radius
            pos_v = t_v - face_nrm * (tri_radius + 0.5 * dist_v)
            if dist_v <= margin and wp.abs(c_dist - dist_v) <= vert_tol:
              c_dist = dist_v
              c_pos = pos_v
              c_nrm = face_nrm
              gvertid = vert_adr + mv[0]
              u0 = mv[1]
              u1 = mv[2]
        _write_claimed_tri_candidate(
          max_candidates,
          c_dist,
          c_pos,
          c_nrm,
          geomid,
          flexid,
          elemid,
          worldid,
          gvertid,
          mode_face,
          u0,
          u1,
          claim_mask,
          warn_overflow,
          overflow_out,
          claim_key_out,
          claim_win_out,
          cand_claim_slot_out,
          cand_dist_out,
          cand_pos_out,
          cand_nrm_out,
          cand_geom_out,
          cand_flex_out,
          cand_elem_out,
          cand_vert_out,
          cand_worldid_out,
          ncand_out,
        )
      return

    # regime-1 vertex hits depend solely on the matched vertex t_i and are already order-invariant
    rbound = tri_radius + margin
    vi = int(0)
    while vi < 3:
      v_i = v0 if vi == 0 else (v1 if vi == 1 else v2)
      t_i = t1 if vi == 0 else (t2 if vi == 1 else t3)
      lv_i = lv0 if vi == 0 else (lv1 if vi == 1 else lv2)
      u0 = lv1 if vi == 0 else lv0
      u1 = lv2 if vi < 2 else lv1
      d_v, p_v, n_v = collision_primitive_core.box_triangle_vertex(v_i, t_i, rot, size_val, tri_radius, rbound)
      _write_claimed_tri_candidate(
        max_candidates,
        d_v,
        p_v,
        n_v,
        geomid,
        flexid,
        elemid,
        worldid,
        vert_adr + lv_i,
        0,
        u0,
        u1,
        claim_mask,
        warn_overflow,
        overflow_out,
        claim_key_out,
        claim_win_out,
        cand_claim_slot_out,
        cand_dist_out,
        cand_pos_out,
        cand_nrm_out,
        cand_geom_out,
        cand_flex_out,
        cand_elem_out,
        cand_vert_out,
        cand_worldid_out,
        ncand_out,
      )
      vi += 1

    ci = int(0)
    while ci < 8:
      d_c, p_c, n_c = collision_primitive_core.box_triangle_corner(ci, pos, rot, size_val, v0, v1, v2, tri_radius, rbound)
      _write_candidate(
        max_candidates,
        d_c,
        p_c,
        n_c,
        geomid,
        -1,
        flexid,
        elemid,
        vertex_id,
        worldid,
        warn_overflow,
        overflow_out,
        cand_dist_out,
        cand_pos_out,
        cand_nrm_out,
        cand_geom_out,
        cand_flex_out,
        cand_elem_out,
        cand_vert_out,
        cand_worldid_out,
        ncand_out,
      )
      ci += 1

    ak = int(0)
    while ak < 9:
      a = ak // 3
      k = ak % 3
      ak += 1
      has_nbr = (nbr_mask & (1 << k)) != 0
      nbr_k = nbr0 if k == 0 else (nbr1 if k == 1 else nbr2)
      n_e, ed, ep, en = collision_primitive_core.box_triangle_edge_pair(
        a,
        k,
        pos,
        rot,
        box_rotT,
        size_val,
        v0,
        v1,
        v2,
        tri_radius,
        rbound,
        touch,
        valid_tri,
        plane_straddles,
        has_nbr,
        nbr_k,
      )
      for m in range(n_e):
        _write_candidate(
          max_candidates,
          ed[m],
          ep[m],
          en[m],
          geomid,
          -1,
          flexid,
          elemid,
          vertex_id,
          worldid,
          warn_overflow,
          overflow_out,
          cand_dist_out,
          cand_pos_out,
          cand_nrm_out,
          cand_geom_out,
          cand_flex_out,
          cand_elem_out,
          cand_vert_out,
          cand_worldid_out,
          ncand_out,
        )
    return


@wp.func
def _collide_mesh_convex(
  # Model:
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
  mesh_graphvert: wp.array[wp.vec3],
  # In:
  max_candidates: int,
  mesh_geom_pos: wp.vec3,
  geom_rot: wp.mat33,
  geom_size_val: wp.vec3,
  r_geom: float,
  did: int,
  geom2: Geom,
  geom2_type: int,
  geom2_pos: wp.vec3,
  margin: float,
  geomid: int,
  flexid: int,
  elemid: int,
  vertid: int,
  worldid: int,
  epa_vert: wp.array[wp.vec3],
  epa_vert_index: wp.array[int],
  epa_face: wp.array[int],
  epa_pr: wp.array[wp.vec3],
  epa_norm2: wp.array[float],
  epa_horizon: wp.array[int],
  tolerance: float,
  ccd_iterations: int,
  warn_overflow: bool,
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  cand_dist_out: wp.array[float],
  cand_pos_out: wp.array[wp.vec3],
  cand_nrm_out: wp.array[wp.vec3],
  cand_geom_out: wp.array[wp.vec2i],
  cand_flex_out: wp.array[wp.vec2i],
  cand_elem_out: wp.array[wp.vec2i],
  cand_vert_out: wp.array[wp.vec2i],
  cand_worldid_out: wp.array[int],
  ncand_out: wp.array[int],
):
  # Construct Mesh Geom (geom1)
  geom1 = Geom()
  geom1.pos = mesh_geom_pos
  geom1.rot = geom_rot
  geom1.size = geom_size_val
  geom1.margin = 0.0
  geom1.index = -1
  geom1.dataid = did
  geom1.vertadr = wp.where(did >= 0, mesh_vertadr[did], -1)
  geom1.vertnum = wp.where(did >= 0, mesh_vertnum[did], -1)
  geom1.graphadr = wp.where(did >= 0, mesh_graphadr[did], -1)
  geom1.hullvertadr = wp.where(did >= 0, mesh_hullvertadr[did], -1)
  geom1.extrema = mesh_extrema
  geom1.vert = mesh_vert
  geom1.graph = mesh_graph
  geom1.graphvert = mesh_graphvert
  geom1.hullblk = mesh_hullblk
  geom1.hulledge_vert = mesh_hulledge_vert
  geom1.hulledge_id = mesh_hulledge_id
  geom1.mesh_polynum = wp.where(did >= 0, mesh_polynum[did], -1)
  geom1.mesh_polyadr = wp.where(did >= 0, mesh_polyadr[did], -1)
  geom1.mesh_polyvertadr = mesh_polyvertadr
  geom1.mesh_polyvertnum = mesh_polyvertnum
  geom1.mesh_polyvert = mesh_polyvert
  geom1.mesh_polymapadr = mesh_polymapadr
  geom1.mesh_polymapnum = mesh_polymapnum
  geom1.mesh_polymap = mesh_polymap

  dist, ncontact, w1, w2, _ = ccd(
    tolerance,
    margin,
    ccd_iterations,
    ccd_iterations,
    geom1,
    geom2,
    int(GeomType.MESH),
    geom2_type,
    mesh_geom_pos,
    geom2_pos,
    epa_vert,
    epa_vert_index,
    epa_face,
    epa_pr,
    epa_norm2,
    epa_horizon,
    warn_overflow,
    worldid,
    overflow_out,
  )

  if ncontact > 0 and dist < margin:
    diff = (w1 - w2) if dist < 0.0 else (w2 - w1)
    gjk_normal = wp.normalize(diff)
    if wp.length(diff) < MJ_MINVAL:
      fallback = geom2_pos - mesh_geom_pos
      gjk_normal = wp.normalize(fallback) if wp.length(fallback) >= MJ_MINVAL else wp.vec3(1.0, 0.0, 0.0)

    # If the mesh witness point lies strictly in the interior of a mesh face (a flex vertex or edge
    # against the face), use the exact face normal instead of the single-precision GJK/EPA normal,
    # which loses precision as the distance goes to zero.
    normal = gjk_normal
    if did >= 0:
      sv0 = gjk_support(geom1, int(GeomType.MESH), gjk_normal).vertex_index
      if sv0 >= 0:
        vertadr = geom1.vertadr
        polyadr = mesh_polyadr[did]
        geom_rot_T = wp.transpose(geom_rot)
        w1_local = geom_rot_T @ (w1 - mesh_geom_pos)
        gjk_normal_local = geom_rot_T @ gjk_normal
        plane_tol = 1.0e-3 * r_geom

        polymapadr = mesh_polymapadr[vertadr + sv0]
        polymapnum = mesh_polymapnum[vertadr + sv0]
        for k in range(polymapnum):
          poly = polyadr + mesh_polymap[polymapadr + k]
          npv = mesh_polyvertnum[poly]
          if npv < 3:
            continue
          poly_normal = mesh_polynormal[poly]
          if wp.dot(poly_normal, gjk_normal_local) <= 0.0:
            continue
          pvadr = mesh_polyvertadr[poly]
          v0 = mesh_vert[vertadr + mesh_polyvert[pvadr]]
          if wp.abs(wp.dot(w1_local - v0, poly_normal)) > plane_tol:
            continue

          v_curr = v0
          inside = bool(True)
          for j in range(npv):
            v_next = v0 if j + 1 == npv else mesh_vert[vertadr + mesh_polyvert[pvadr + j + 1]]
            edge = v_next - v_curr
            edge_len_sq = wp.length_sq(edge)
            if (
              edge_len_sq >= MJ_MINVAL * MJ_MINVAL
              and wp.dot(wp.cross(poly_normal, edge), w1_local - v_curr) <= 1.0e-5 * edge_len_sq
            ):
              inside = False
              break
            v_curr = v_next
          if inside:
            normal = wp.normalize(geom_rot @ poly_normal)
            break

    contact_pos = 0.5 * (w1 + w2)

    _write_candidate(
      max_candidates,
      dist,
      contact_pos,
      normal,
      geomid,
      -1,
      flexid,
      elemid,
      vertid,
      worldid,
      warn_overflow,
      overflow_out,
      cand_dist_out,
      cand_pos_out,
      cand_nrm_out,
      cand_geom_out,
      cand_flex_out,
      cand_elem_out,
      cand_vert_out,
      cand_worldid_out,
      ncand_out,
    )


@wp.func
def _cylinder_wall_normal(
  # In:
  grot: wp.mat33,
  gsize: wp.vec3,
  pos1: wp.vec3,
  normal: wp.vec3,
) -> wp.vec3:
  """Outward radial normal when local pos1 sits on the cylinder round wall, else normal."""
  # keep the collider normal near the flat wall, unless 4x closer to the round wall
  if wp.abs(pos1[2]) <= 0.95 * gsize[1]:
    r = wp.sqrt(pos1[0] * pos1[0] + pos1[1] * pos1[1])
    dst1 = wp.abs(gsize[1] - wp.abs(pos1[2]))
    dst2 = wp.abs(gsize[0] - r)
    if r >= MJ_MINVAL and dst1 >= 4.0 * dst2:
      return grot @ wp.normalize(wp.vec3(pos1[0], pos1[1], 0.0))
  return normal


@wp.func
def _fix_cylinder_normal(
  # In:
  gpos: wp.vec3,
  grot: wp.mat33,
  gsize: wp.vec3,
  pos: wp.vec3,
  normal: wp.vec3,
) -> wp.vec3:
  """Analytic cylinder normal for cylinder : 2D flex contacts (MuJoCo C mjc_fixNormal)."""
  grot_t = wp.transpose(grot)
  pos1 = grot_t @ (pos - gpos)
  # skip if normal tilts > 30 deg off radial plane (cap/rim) or opposes radial vector
  nrm = grot_t @ normal
  if wp.abs(nrm[2]) > 0.5 or pos1[0] * nrm[0] + pos1[1] * nrm[1] <= 0.0:
    return normal
  return _cylinder_wall_normal(grot, gsize, pos1, normal)


@wp.func
def _fix_ellipsoid_normal(
  # In:
  gpos: wp.vec3,
  grot: wp.mat33,
  gsize: wp.vec3,
  pos: wp.vec3,
  normal: wp.vec3,
) -> wp.vec3:
  """Analytic ellipsoid normal for ellipsoid : 2D flex contacts (MuJoCo C mjc_fixNormal)."""
  maxsize = wp.max(gsize[0], wp.max(gsize[1], gsize[2]))
  if maxsize < MJ_MINVAL:
    return normal

  inv = 1.0 / maxsize
  s = gsize * inv
  if s[0] < MJ_MINVAL or s[1] < MJ_MINVAL or s[2] < MJ_MINVAL:
    return normal

  pos1 = (wp.transpose(grot) @ (pos - gpos)) * inv
  nrm = wp.transpose(grot) @ normal
  s2 = wp.cw_mul(s, s)
  s2_inv = wp.vec3(1.0 / s2[0], 1.0 / s2[1], 1.0 / s2[2])
  dst1 = pos1[0] * pos1[0] * s2_inv[0] + pos1[1] * pos1[1] * s2_inv[1] + pos1[2] * pos1[2] * s2_inv[2]

  if dst1 <= 1.0:
    # ray-projection SQP for point inside or on ellipsoid (mjc_ellipsoidInside)
    c_val = dst1 - 1.0
    nrm = wp.normalize(nrm)
    processed = bool(True)
    for iter_idx in range(30):
      a_val = nrm[0] * nrm[0] * s2_inv[0] + nrm[1] * nrm[1] * s2_inv[1] + nrm[2] * nrm[2] * s2_inv[2]
      b_val = pos1[0] * nrm[0] * s2_inv[0] + pos1[1] * nrm[1] * s2_inv[1] + pos1[2] * nrm[2] * s2_inv[2]
      det = b_val * b_val - a_val * c_val
      if det < MJ_MINVAL or a_val < MJ_MINVAL:
        processed = iter_idx > 0
        break
      x = (-b_val + wp.sqrt(det)) / a_val
      if x < 0.0:
        processed = iter_idx > 0
        break
      pnt = pos1 + x * nrm
      newnrm = wp.normalize(wp.cw_mul(pnt, s2_inv))
      change = wp.length(nrm - newnrm)
      nrm = newnrm
      if change < 1e-6:
        break
    if not processed:
      return normal
    return grot @ wp.normalize(nrm)

  # diagonal QCQP for point outside ellipsoid (mjc_ellipsoidOutside)
  min_s2 = wp.min(s2[0], wp.min(s2[1], s2[2]))
  ps = wp.cw_mul(pos1, s)
  la = float(0.0)
  for _ in range(30):
    r = wp.vec3(safe_div(1.0, s2[0] + la), safe_div(1.0, s2[1] + la), safe_div(1.0, s2[2] + la))
    u = wp.cw_mul(ps, r)
    u2 = wp.cw_mul(u, u)
    val = u2[0] + u2[1] + u2[2] - 1.0
    if val < 1e-6:
      break
    deriv = -2.0 * wp.dot(u2, r)
    if deriv > -MJ_MINVAL:
      break
    delta = -val / deriv
    if delta < 1e-6 * (min_s2 + la):
      break
    la += delta

  nrm = wp.normalize(
    wp.vec3(
      safe_div(pos1[0], s2[0] + la),
      safe_div(pos1[1], s2[1] + la),
      safe_div(pos1[2], s2[2] + la),
    )
  )
  return grot @ nrm


@cache_kernel
def _flex_plane_narrowphase(
  warn_overflow: int,
  enable_ipc: bool = False,
  has_flex_rod_box: bool = True,
  enable_sleep: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    qpos0: wp.array2d[float],
    body_weldid: wp.array[int],
    jnt_qposadr: wp.array[int],
    geom_type: wp.array[int],
    geom_contype: wp.array[int],
    geom_conaffinity: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_margin: wp.array[float],
    flex_gap: wp.array[float],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemnum: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_plasticadr: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_elem: wp.array[int],
    flex_radius: wp.array[float],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    flex_plane_id: wp.array[int],
    flex_rod_is_box: wp.array[bool],
    flex_rod_root_clamped: wp.array[bool],
    flex_rod_tail_clamped: wp.array[bool],
    flex_rod_box_size: wp.array[wp.vec2],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_vert: wp.array[wp.vec2i],
    flex_rodedge_jnt: wp.array[int],
    flex_elem_rodedge: wp.array[wp.vec2i],
    flex_vert_rodelem: wp.array[int],
    # Data in:
    qpos_in: wp.array2d[float],
    plastic_in: wp.array2d[float],
    xquat_in: wp.array2d[wp.quat],
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_aabb_min_in: wp.array2d[wp.vec3],
    flex_aabb_max_in: wp.array2d[wp.vec3],
    flex_rod_frame0_loc_in: wp.array3d[wp.vec3],
    flex_rod_frame0_ref_in: wp.array3d[wp.vec3],
    flex_rod_tail_loc_in: wp.array3d[wp.vec3],
    # In:
    max_candidates: int,
    bodyflex_awake_in: wp.array2d[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    cand_dist_out: wp.array[float],
    cand_pos_out: wp.array[wp.vec3],
    cand_nrm_out: wp.array[wp.vec3],
    cand_geom_out: wp.array[wp.vec2i],
    cand_flex_out: wp.array[wp.vec2i],
    cand_elem_out: wp.array[wp.vec2i],
    cand_vert_out: wp.array[wp.vec2i],
    cand_worldid_out: wp.array[int],
    ncand_out: wp.array[int],
  ):
    worldid, vertid = wp.tid()

    flexid = flex_vertflexid[vertid]
    if wp.static(enable_sleep):
      f_awake = bodyflex_awake_in[worldid, body_weldid.shape[0] + flexid]
      if (f_awake & _AWAKE_PREV) != 0:
        return
    radius = flex_radius[flexid]
    flex_margin_val = flex_margin[flexid] + flex_gap[flexid]
    local_vertid = vertid - flex_vertadr[flexid]

    bound = radius
    if wp.static(has_flex_rod_box):
      elemnum = flex_elemnum[flexid]
      is_box = bool(False)
      box_2d = wp.vec2(0.0, 0.0)
      if elemnum > 0:
        is_box, box_2d = support.rod_box_size(flex_rod_is_box, flex_rod_box_size, flexid)
      if is_box:
        bound = wp.length(box_2d)
      ok_box = bool(False)
      box_evaluated = bool(False)
      bmat = wp.mat33(0.0)

    vert = flexvert_xpos_in[worldid, vertid]
    flex_aabb_min = flex_aabb_min_in[worldid, flexid]
    flex_aabb_max = flex_aabb_max_in[worldid, flexid]
    flex_center = 0.5 * (flex_aabb_min + flex_aabb_max)
    flex_half_size = 0.5 * (flex_aabb_max - flex_aabb_min)
    f_contype = flex_contype[flexid]
    f_conaffinity = flex_conaffinity[flexid]

    for pi in range(flex_plane_id.shape[0]):
      geomid = flex_plane_id[pi]

      g_contype = geom_contype[geomid]
      g_conaffinity = geom_conaffinity[geomid]
      if not ((g_contype & f_conaffinity) or (f_contype & g_conaffinity)):
        continue

      if wp.static(enable_sleep):
        if (f_awake | bodyflex_awake_in[worldid, geom_bodyid[geomid]]) != _AWAKE_NOW:
          continue

      if wp.static(enable_ipc):
        if ipc_owns_flex_geom(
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
          flexid,
          geomid,
        ):
          continue

      margin = (
        geom_margin[worldid % geom_margin.shape[0], geomid] + geom_gap[worldid % geom_gap.shape[0], geomid] + flex_margin_val
      )
      geom_pos = geom_xpos_in[worldid, geomid]
      geom_rot = quat_to_mat(geom_xquat_in[worldid, geomid])
      plane_normal = geom_rot[:, 2]

      # Coarse AABB vs plane test
      proj_half = (
        wp.abs(flex_half_size[0] * plane_normal[0])
        + wp.abs(flex_half_size[1] * plane_normal[1])
        + wp.abs(flex_half_size[2] * plane_normal[2])
      )
      diff_center = flex_center - geom_pos
      dist_center = wp.dot(diff_center, plane_normal)
      if dist_center - proj_half > margin:
        continue

      diff = vert - geom_pos
      signed_dist = wp.dot(diff, plane_normal)
      if signed_dist > margin + bound:
        continue

      if wp.static(has_flex_rod_box):
        if is_box and not box_evaluated:
          box_evaluated = True
          e_rod = flex_vert_rodelem[vertid]
          if e_rod >= 0:
            ok_box, _mid_box, bmat, _hsize_box = support.rod_box_elem(
              qpos0,
              jnt_qposadr,
              flex_vertadr,
              flex_elemadr,
              flex_elemnum,
              flex_elemdataadr,
              flex_plasticadr,
              flex_vertbodyid,
              flex_elem,
              flex_rod_is_box,
              flex_rod_root_clamped,
              flex_rod_tail_clamped,
              flex_rod_box_size,
              flex_rod_edgeadr,
              flex_rod_edgenum,
              flex_rodedge_vert,
              flex_rodedge_jnt,
              flex_elem_rodedge,
              qpos_in,
              plastic_in,
              xquat_in,
              flexvert_xpos_in,
              flex_rod_frame0_loc_in,
              flex_rod_frame0_ref_in,
              flex_rod_tail_loc_in,
              worldid,
              flexid,
              e_rod,
            )

        if ok_box:
          m1 = bmat[:, 0]
          m2 = bmat[:, 1]
          n1 = wp.dot(plane_normal, m1)
          n2 = wp.dot(plane_normal, m2)
          s1 = -1.0 if n1 >= 0.0 else 1.0
          s2 = -1.0 if n2 >= 0.0 else 1.0
          c1_0 = s1 * box_2d[0]
          c1_1 = c1_0
          c2_0 = s2 * box_2d[1]
          c2_1 = c2_0
          if box_2d[0] * wp.abs(n1) <= box_2d[1] * wp.abs(n2):
            c1_1 = -c1_0
          else:
            c2_1 = -c2_0
          c1_vec = wp.vec2(c1_0, c1_1)
          c2_vec = wp.vec2(c2_0, c2_1)
          for k in range(2):
            corner = c1_vec[k] * m1 + c2_vec[k] * m2
            ldist = wp.dot(corner, plane_normal)
            cdist = signed_dist + ldist
            if cdist < margin and not (k == 1 and ldist > 0.0):
              contact_pos = vert + corner - (0.5 * cdist) * plane_normal
              _write_candidate(
                max_candidates,
                cdist,
                contact_pos,
                plane_normal,
                geomid,
                -1,
                flexid,
                -1,
                local_vertid,
                worldid,
                wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                overflow_out,
                cand_dist_out,
                cand_pos_out,
                cand_nrm_out,
                cand_geom_out,
                cand_flex_out,
                cand_elem_out,
                cand_vert_out,
                cand_worldid_out,
                ncand_out,
              )
          continue

      dist = signed_dist - radius

      if dist < margin:
        contact_pos = vert - plane_normal * (dist * 0.5 + radius)
        _write_candidate(
          max_candidates,
          dist,
          contact_pos,
          plane_normal,
          geomid,
          -1,
          flexid,
          -1,
          local_vertid,
          worldid,
          wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
          overflow_out,
          cand_dist_out,
          cand_pos_out,
          cand_nrm_out,
          cand_geom_out,
          cand_flex_out,
          cand_elem_out,
          cand_vert_out,
          cand_worldid_out,
          ncand_out,
        )

  return kernel


@wp.func
def _exclude_self_collision(
  # Model:
  flex_interp: wp.array[int],
  flex_cagevertadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_vertnode: wp.array[wp.vec4i],
  # In:
  flexid: int,
  v1: wp.vec4i,
  n1: int,
  v2: wp.vec4i,
  n2: int,
  vert_adr: int,
) -> bool:
  if flex_interp[flexid] < 0:
    # shell cage mode: exclude pairs sharing a vertex or any primary cage triangle node
    cvadr = flex_cagevertadr[flexid]
    for i in range(n1):
      idx1 = v1[i]
      if idx1 >= 0:
        vn1 = flex_vertnode[cvadr + idx1]
        for j in range(n2):
          idx2 = v2[j]
          if idx1 == idx2:
            return True
          if idx2 >= 0:
            vn2 = flex_vertnode[cvadr + idx2]
            for a in range(3):
              na = vn1[a]
              if na == vn2[0] or na == vn2[1] or na == vn2[2]:
                return True
    return False
  for i in range(n1):
    idx1 = v1[i]
    if idx1 >= 0:
      b1 = flex_vertbodyid[vert_adr + idx1]
      for j in range(n2):
        idx2 = v2[j]
        if idx1 == idx2:
          return True
        if idx2 >= 0 and b1 >= 0:
          b2 = flex_vertbodyid[vert_adr + idx2]
          if b1 == b2:
            return True
  return False


@wp.func
def _get_element_vertices(
  # Model:
  flex_elem: wp.array[int],
  # In:
  dim: int,
  elem_data_idx: int,
) -> wp.vec4i:
  v0 = flex_elem[elem_data_idx]
  v1 = int(-1)
  v2 = int(-1)
  v3 = int(-1)
  if dim >= 1:
    v1 = flex_elem[elem_data_idx + 1]
  if dim >= 2:
    v2 = flex_elem[elem_data_idx + 2]
  if dim >= 3:
    v3 = flex_elem[elem_data_idx + 3]
  return wp.vec4i(v0, v1, v2, v3)


@wp.func
def _elem_active(
  # Model:
  flex_activelayers: wp.array[int],
  flex_dim: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemlayer: wp.array[int],
  # In:
  flexid: int,
  elemid: int,
) -> bool:
  if flex_dim[flexid] < 3:
    return True
  return flex_elemlayer[flex_elemadr[flexid] + elemid] < flex_activelayers[flexid]


@wp.kernel
def _flex_bvh_leaf(
  # Model:
  nbvhstatic: int,
  bvh_nodeid: wp.array[int],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_elem: wp.array[int],
  flex_radius: wp.array[float],
  flex_bvhflexid: wp.array[int],
  flex_bvh_leaf: wp.array[int],
  flex_rod_is_box: wp.array[bool],
  flex_rod_box_size: wp.array[wp.vec2],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # Out:
  bvh_lower_out: wp.array2d[wp.vec3],
  bvh_upper_out: wp.array2d[wp.vec3],
):
  worldid, leafidx = wp.tid()
  nodeid = flex_bvh_leaf[leafidx]

  # leaves hold active elements only (MuJoCo excludes inactive 3D elements from the flex BVH)
  e = bvh_nodeid[nbvhstatic + nodeid]
  flexid = flex_bvhflexid[nodeid]
  dim = flex_dim[flexid]
  vert_adr = flex_vertadr[flexid]
  v = _get_element_vertices(flex_elem, dim, flex_elemdataadr[flexid] + e * (dim + 1))

  p0 = flexvert_xpos_in[worldid, vert_adr + v[0]]
  aabb_min = p0
  aabb_max = p0

  if dim >= 1:
    p1 = flexvert_xpos_in[worldid, vert_adr + v[1]]
    aabb_min = wp.min(aabb_min, p1)
    aabb_max = wp.max(aabb_max, p1)
  if dim >= 2:
    p2 = flexvert_xpos_in[worldid, vert_adr + v[2]]
    aabb_min = wp.min(aabb_min, p2)
    aabb_max = wp.max(aabb_max, p2)
  if dim >= 3:
    p3 = flexvert_xpos_in[worldid, vert_adr + v[3]]
    aabb_min = wp.min(aabb_min, p3)
    aabb_max = wp.max(aabb_max, p3)

  radius = flex_radius[flexid]
  is_box, box_2d = support.rod_box_size(flex_rod_is_box, flex_rod_box_size, flexid)
  if is_box:
    radius = wp.max(radius, wp.length(box_2d))
  inflate = wp.vec3(radius, radius, radius)
  bvh_lower_out[worldid, nodeid] = aabb_min - inflate
  bvh_upper_out[worldid, nodeid] = aabb_max + inflate


@cache_kernel
def _flex_bvh_query(
  is_self: bool,
  warn_overflow: int,
  enable_sat: bool,
  split_depth: int,
  enable_sleep: bool = False,
  enable_ipc: bool = False,
):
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
    flex_margin: wp.array[float],
    flex_gap: wp.array[float],
    flex_selfcollide: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_cagevertadr: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_vertnode: wp.array[wp.vec4i],
    flex_elem: wp.array[int],
    flex_radius: wp.array[float],
    flex_bvhadr: wp.array[int],
    flex_bvhflexid: wp.array[int],
    flex_bvh_leaf: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    flex_aabb_min_in: wp.array2d[wp.vec3],
    flex_aabb_max_in: wp.array2d[wp.vec3],
    # In:
    bvh_lower_in: wp.array2d[wp.vec3],
    bvh_upper_in: wp.array2d[wp.vec3],
    max_pairs: int,
    bodyflex_awake_in: wp.array2d[int],
    # Data out:
    ncollision_out: wp.array[int],
    overflow_out: wp.array[int],
    # Out:
    collision_pair_out: wp.array[wp.vec2i],
    collision_worldid_out: wp.array[int],
  ):
    # one thread per leaf and subtree split: query the trees of the flexes the leaf element can
    # collide with
    worldid, leafidx, splitid = wp.tid()
    nodeid1 = flex_bvh_leaf[leafidx]

    bvhid1 = nbvhstatic + nodeid1
    e1 = bvh_nodeid[bvhid1]

    flexid1 = flex_bvhflexid[nodeid1]
    f1_ipc = bool(False)
    if wp.static(enable_ipc):
      f1_ipc = ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, flexid1)
    if wp.static(is_self):
      if f1_ipc:
        return
      if flex_selfcollide[flexid1] == 0 or (flex_contype[flexid1] & flex_conaffinity[flexid1]) == 0:
        return
    elif flexid1 >= nflex - 1:
      return

    if wp.static(enable_sleep):
      flex_offset = bodyflex_awake_in.shape[1] - nflex
      f1_awake = bodyflex_awake_in[worldid, flex_offset + flexid1]
      if wp.static(is_self):
        if f1_awake != _AWAKE_NOW:
          return
      elif (f1_awake & _AWAKE_PREV) != 0:
        return

    elem1 = flex_elemadr[flexid1] + e1
    lower1 = bvh_lower_in[worldid, nodeid1]
    upper1 = bvh_upper_in[worldid, nodeid1]
    dim1 = flex_dim[flexid1]
    vert_adr1 = flex_vertadr[flexid1]
    v1_indices = _get_element_vertices(flex_elem, dim1, flex_elemdataadr[flexid1] + e1 * (dim1 + 1))

    if wp.static(is_self):
      flexid_start = flexid1
      flexid_end = flexid1 + 1
    else:
      flexid_start = flexid1 + 1
      flexid_end = nflex

    stack = _vec_bvh_stack()

    for flexid2 in range(flexid_start, flexid_end):
      bvhadr = flex_bvhadr[flexid2]
      if bvhadr < 0:
        continue

      q_lower1 = lower1
      q_upper1 = upper1
      pair_margin = float(0.0)
      if not wp.static(is_self):
        if (
          wp.static(enable_ipc)
          and f1_ipc
          and ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, flexid2)
        ):
          continue
        if wp.static(enable_sleep):
          if (f1_awake | bodyflex_awake_in[worldid, flex_offset + flexid2]) != _AWAKE_NOW:
            continue
        if _flex_element_aabb_filter(
          flex_aabb_min_in[worldid, flexid1],
          flex_aabb_max_in[worldid, flexid1],
          flex_aabb_min_in[worldid, flexid2],
          flex_aabb_max_in[worldid, flexid2],
        ):
          continue

        contype1 = flex_contype[flexid1]
        conaffinity1 = flex_conaffinity[flexid1]
        contype2 = flex_contype[flexid2]
        conaffinity2 = flex_conaffinity[flexid2]
        if not ((contype1 & conaffinity2) or (contype2 & conaffinity1)):
          continue

        pair_margin = flex_margin[flexid1] + flex_margin[flexid2] + flex_gap[flexid1] + flex_gap[flexid2]
        margin_vec = wp.vec3(pair_margin, pair_margin, pair_margin)
        q_lower1 = lower1 - margin_vec
        q_upper1 = upper1 + margin_vec
      else:
        if dim1 == 0:
          pair_margin = 2.0 * (flex_margin[flexid1] + flex_gap[flexid1])
          if pair_margin > 0.0:
            margin_vec = wp.vec3(pair_margin, pair_margin, pair_margin)
            q_lower1 = lower1 - margin_vec
            q_upper1 = upper1 + margin_vec

      # trees are stored in preorder, the subtree of a left child ends where its sibling starts:
      # self-collision skips subtrees of leaves before this one, so each pair is visited once
      leaf1 = bvhid1 - bvhadr

      # start at the subtree selected by the bits of splitid, split_depth levels below the root
      node = int(0)
      valid = bool(True)
      for k in range(wp.static(split_depth)):
        if bvh_nodeid[bvhadr + node] >= 0:
          valid = (splitid >> k) == 0
          break
        child = bvh_child[bvhadr + node]
        if ((splitid >> k) & 1) != 0:
          node = child[1]
        else:
          if wp.static(is_self):
            if child[1] <= leaf1:
              valid = False
              break
          node = child[0]
      if not valid:
        continue

      startid = bvhadr + node - nbvhstatic
      if _flex_element_aabb_filter(q_lower1, q_upper1, bvh_lower_in[worldid, startid], bvh_upper_in[worldid, startid]):
        continue
      stack[0] = node
      nstack = int(1)

      dim2 = flex_dim[flexid2]
      vert_adr2 = flex_vertadr[flexid2]
      elem_adr2 = flex_elemadr[flexid2]
      elem_data_adr2 = flex_elemdataadr[flexid2]
      cutoff_sq = float(0.0)
      p0 = wp.vec3(0.0)
      p1 = wp.vec3(0.0)
      p2 = wp.vec3(0.0)
      if wp.static(enable_sat):
        if dim1 == 2 and dim2 == 2:
          r1 = flex_radius[flexid1]
          cutoff = float(2.0) * r1
          if not wp.static(is_self):
            cutoff = r1 + flex_radius[flexid2] + pair_margin
          cutoff_sq = cutoff * cutoff
          p0 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[0]]
          p1 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[1]]
          p2 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[2]]

      # nodes on the stack overlap the query element
      while nstack > 0:
        nstack -= 1
        bvhid2 = bvhadr + stack[nstack]
        e2 = bvh_nodeid[bvhid2]

        if e2 < 0:
          child = bvh_child[bvhid2]
          for i in range(2):
            if wp.static(is_self):
              if i == 0 and child[1] <= leaf1:
                continue
            childid = bvhadr + child[i] - nbvhstatic
            if not _flex_element_aabb_filter(
              q_lower1, q_upper1, bvh_lower_in[worldid, childid], bvh_upper_in[worldid, childid]
            ):
              stack[nstack] = child[i]
              nstack += 1
          continue

        if wp.static(is_self):
          if bvhid2 - bvhadr <= leaf1:
            continue

        elem2 = elem_adr2 + e2
        v2_indices = _get_element_vertices(flex_elem, dim2, elem_data_adr2 + e2 * (dim2 + 1))
        if wp.static(is_self):
          if _exclude_self_collision(
            flex_interp,
            flex_cagevertadr,
            flex_vertbodyid,
            flex_vertnode,
            flexid1,
            v1_indices,
            dim1 + 1,
            v2_indices,
            dim1 + 1,
            vert_adr1,
          ):
            continue
        else:
          shared_body = bool(False)
          for ii in range(dim1 + 1):
            idx1 = v1_indices[ii]
            if idx1 >= 0:
              b1 = flex_vertbodyid[vert_adr1 + idx1]
              for jj in range(dim2 + 1):
                idx2 = v2_indices[jj]
                if idx2 >= 0 and b1 >= 0:
                  b2 = flex_vertbodyid[vert_adr2 + idx2]
                  if b1 == b2:
                    shared_body = bool(True)
                    break
              if shared_body:
                break

          if shared_body:
            continue

        if dim1 == 2 and dim2 == 2 and wp.static(enable_sat):
          q0 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[0]]
          q1 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[1]]
          q2 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[2]]
          if _triangle_sat_separated(p0, p1, p2, q0, q1, q2, cutoff_sq):
            continue

        idx = wp.atomic_add(ncollision_out, 0, 1)  # kernel_analyzer: ignore[atomic]
        if idx >= max_pairs:
          if wp.static(bool(warn_overflow & OverflowType.BROADPHASE)):
            wp.printf(
              "Flex BVH buffer overflow - please increase naconmax beyond %u\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
              max_pairs,
            )
          wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.BROADPHASE))
          return

        elem_a = wp.min(elem1, elem2) if wp.static(is_self) else elem1
        elem_b = wp.max(elem1, elem2) if wp.static(is_self) else elem2
        collision_pair_out[idx] = wp.vec2i(elem_a, elem_b)
        collision_worldid_out[idx] = worldid

  return kernel


@wp.func
def _capsule_from_verts(
  # In:
  p0: wp.vec3,
  p1: wp.vec3,
) -> tuple[wp.vec3, wp.vec3, float]:
  """Computes capsule midpoint, unit axis along p1 - p0, and half-length."""
  seg = p1 - p0
  seg_len = wp.length(seg)
  axis = wp.vec3(0.0, 0.0, 1.0)
  if seg_len > MJ_MINVAL:
    axis = seg / seg_len
  return 0.5 * (p0 + p1), axis, 0.5 * seg_len


@wp.func
def _tri_neighbors(
  # Model:
  flex_edgeadr: wp.array[int],
  flex_elemedgeadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_edgeflap: wp.array[wp.vec2i],
  flex_elemedge: wp.array[int],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  worldid: int,
  flexid: int,
  elemid: int,
  vert_adr: int,
  v0: int,
  v1: int,
  v2: int,
  is_box: bool,
  skip_body1: int,
  skip_body2: int,
) -> tuple[int, int, int, wp.vec3, wp.vec3, wp.vec3]:
  """Populates adjacent triangle neighbor masks and opposite vertex positions."""
  nbr_mask = int(0)
  edge_own = int(0)
  nbr_active = int(0)
  nbr0 = wp.vec3(0.0, 0.0, 0.0)
  nbr1 = wp.vec3(0.0, 0.0, 0.0)
  nbr2 = wp.vec3(0.0, 0.0, 0.0)
  ee_adr = flex_elemedgeadr[flexid]
  if ee_adr >= 0 and flex_elemedge.shape[0] > 0 and flex_edgeflap.shape[0] > 0:
    eadr = flex_edgeadr[flexid]
    ee_base = ee_adr + elemid * 3
    for k in range(3):
      flap = flex_edgeflap[eadr + flex_elemedge[ee_base + k]]
      if flap[0] >= 0 and flap[1] >= 0:
        vk = v0 if k == 0 else (v1 if k == 1 else v2)
        is_first = flap[0] == vk
        vnbr = flap[1] if is_first else flap[0]
        nbr_mask = nbr_mask | (1 << k)
        load_nbr = is_box
        if not is_box:
          bv = flex_vertbodyid[vert_adr + vnbr]
          if bv < 0 or (bv != skip_body1 and bv != skip_body2):
            nbr_active = nbr_active | (1 << k)
            if is_first:
              edge_own = edge_own | (1 << k)
              load_nbr = True
        if load_nbr:
          nbr_pos = flexvert_xpos_in[worldid, vert_adr + vnbr]
          if k == 0:
            nbr0 = nbr_pos
          elif k == 1:
            nbr1 = nbr_pos
          else:
            nbr2 = nbr_pos
  return nbr_mask, edge_own, nbr_active, nbr0, nbr1, nbr2


@cache_kernel
def _flex_narrowphase(
  warn_overflow: int,
  grid_stride: bool = False,
  has_1d_2d: bool = False,
  has_1d_3d: bool = False,
  has_flex_rod_box: bool = False,
  has_2d_flex: bool = False,
  has_0d_flex: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=grid_stride)
  def kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    flex_margin: wp.array[float],
    flex_gap: wp.array[float],
    flex_activelayers: wp.array[int],
    flex_dim: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edgeflap: wp.array[wp.vec2i],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flex_elemlayer: wp.array[int],
    flex_radius: wp.array[float],
    flex_elemflexid: wp.array[int],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    naccdmax_in: int,
    ncollision_in: wp.array[int],
    # In:
    rod_box: wp.array2d[bool],
    rod_box_pos: wp.array2d[wp.vec3],
    rod_box_mat: wp.array2d[wp.mat33],
    rod_box_size: wp.array2d[wp.vec3],
    max_candidates: int,
    gjk_iterations: int,
    epa_iterations: int,
    collision_pair_in: wp.array[wp.vec2i],
    collision_worldid_in: wp.array[int],
    nthread_in: int,
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    workspace_verts_out: wp.array[wp.vec3],
    epa_vert_out: wp.array2d[wp.vec3],
    epa_vert_index_out: wp.array2d[int],
    epa_face_out: wp.array2d[int],
    epa_pr_out: wp.array2d[wp.vec3],
    epa_norm2_out: wp.array2d[float],
    epa_horizon_out: wp.array2d[int],
    cand_dist_out: wp.array[float],
    cand_pos_out: wp.array[wp.vec3],
    cand_nrm_out: wp.array[wp.vec3],
    cand_geom_out: wp.array[wp.vec2i],
    cand_flex_out: wp.array[wp.vec2i],
    cand_elem_out: wp.array[wp.vec2i],
    cand_vert_out: wp.array[wp.vec2i],
    cand_worldid_out: wp.array[int],
    ncand_out: wp.array[int],
  ):
    """Process broadphase-identified flex pairs through narrowphase."""
    pairid = wp.tid()

    # Check bounds
    if pairid >= ncollision_in[0]:
      return

    pair = collision_pair_in[pairid]
    elem1_global = pair[0]
    elem2_global = pair[1]
    worldid = collision_worldid_in[pairid]

    flexid1 = flex_elemflexid[elem1_global]
    flexid2 = flex_elemflexid[elem2_global]

    radius1 = flex_radius[flexid1]
    radius2 = flex_radius[flexid2]
    dim1 = flex_dim[flexid1]
    dim2 = flex_dim[flexid2]
    vert_adr1 = flex_vertadr[flexid1]
    vert_adr2 = flex_vertadr[flexid2]
    elem_adr1 = flex_elemadr[flexid1]
    elem_adr2 = flex_elemadr[flexid2]

    e1 = elem1_global - elem_adr1
    e2 = elem2_global - elem_adr2

    if not _elem_active(flex_activelayers, flex_dim, flex_elemadr, flex_elemlayer, flexid1, e1):
      return
    if not _elem_active(flex_activelayers, flex_dim, flex_elemadr, flex_elemlayer, flexid2, e2):
      return
    elem_data_idx1 = flex_elemdataadr[flexid1] + e1 * (dim1 + 1)
    elem_data_idx2 = flex_elemdataadr[flexid2] + e2 * (dim2 + 1)

    v1_indices = _get_element_vertices(flex_elem, dim1, elem_data_idx1)
    v2_indices = _get_element_vertices(flex_elem, dim2, elem_data_idx2)

    mix_margin = 0.0
    if flexid1 != flexid2 or dim1 == 0:
      mix_margin = flex_margin[flexid1] + flex_margin[flexid2] + flex_gap[flexid1] + flex_gap[flexid2]

    if wp.static(has_2d_flex):
      if dim1 == 2 and dim2 == 2:
        a0 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[0]]
        a1 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[1]]
        a2 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[2]]
        b0 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[0]]
        b1 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[1]]
        b2 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[2]]
        handled, tt_dist, tt_pos, tt_nrm = collision_primitive_core.triangle_triangle(
          a0, a1, a2, radius1, b0, b1, b2, radius2, mix_margin
        )
        if handled:
          if tt_dist < mix_margin:
            _write_candidate(
              max_candidates,
              tt_dist,
              tt_pos,
              tt_nrm,
              -2,
              flexid1,
              flexid2,
              e1,
              e2,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )
          return

    if wp.static(has_0d_flex):
      if dim1 == 0 and dim2 == 0:
        p0 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[0]]
        p2_0 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[0]]
        d_val, cpos, cnrm = collision_primitive_core.sphere_sphere(
          p0, radius1, p2_0, radius2, wp.vec3(0.0, 0.0, 1.0), wp.vec3(0.0, 0.0, 1.0)
        )
        if d_val <= mix_margin:
          _write_candidate(
            max_candidates,
            d_val,
            cpos,
            cnrm,
            -2,
            flexid1,
            flexid2,
            e1,
            e2,
            worldid,
            wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
            overflow_out,
            cand_dist_out,
            cand_pos_out,
            cand_nrm_out,
            cand_geom_out,
            cand_flex_out,
            cand_elem_out,
            cand_vert_out,
            cand_worldid_out,
            ncand_out,
          )
        return

      if dim1 == 0 or dim2 == 0:
        if dim1 == 0:
          s_pos = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[0]]
          s_rad = radius1
          o_dim = dim2
          o_rad = radius2
          o_elem_global = elem2_global
          o_vadr = vert_adr2
          o_vi = v2_indices
          flip = False
        else:
          s_pos = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[0]]
          s_rad = radius2
          o_dim = dim1
          o_rad = radius1
          o_elem_global = elem1_global
          o_vadr = vert_adr1
          o_vi = v1_indices
          flip = True

        if o_dim == 1:
          box_o = bool(False)
          if wp.static(has_flex_rod_box):
            box_o = rod_box[worldid, o_elem_global]
          if box_o:
            bpos_o = rod_box_pos[worldid, o_elem_global]
            bmat_o = rod_box_mat[worldid, o_elem_global]
            bsize_o = rod_box_size[worldid, o_elem_global]
            d_val, cpos, cnrm = collision_primitive_core.sphere_box(s_pos, s_rad, bpos_o, bmat_o, bsize_o)
          else:
            q0 = flexvert_xpos_in[worldid, o_vadr + o_vi[0]]
            q1 = flexvert_xpos_in[worldid, o_vadr + o_vi[1]]
            cap_pos, cap_axis, cap_half = _capsule_from_verts(q0, q1)
            d_val, cpos, cnrm = collision_primitive_core.sphere_capsule(
              s_pos, wp.vec3(0.0, 0.0, 1.0), s_rad, cap_pos, cap_axis, o_rad, cap_half
            )
          if d_val <= mix_margin:
            if flip:
              cnrm = -cnrm
            _write_candidate(
              max_candidates,
              d_val,
              cpos,
              cnrm,
              -2,
              flexid1,
              flexid2,
              e1,
              e2,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )
          return

        if o_dim == 2:
          q0 = flexvert_xpos_in[worldid, o_vadr + o_vi[0]]
          q1 = flexvert_xpos_in[worldid, o_vadr + o_vi[1]]
          q2 = flexvert_xpos_in[worldid, o_vadr + o_vi[2]]
          d_val, cpos, cnrm = collision_primitive_core.sphere_triangle(s_pos, s_rad, q0, q1, q2, o_rad, mix_margin)
          if d_val <= mix_margin:
            if flip:
              cnrm = -cnrm
            _write_candidate(
              max_candidates,
              d_val,
              cpos,
              cnrm,
              -2,
              flexid1,
              flexid2,
              e1,
              e2,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )
          return

        if o_dim == 3:
          q0 = flexvert_xpos_in[worldid, o_vadr + o_vi[0]]
          q1 = flexvert_xpos_in[worldid, o_vadr + o_vi[1]]
          q2 = flexvert_xpos_in[worldid, o_vadr + o_vi[2]]
          q3 = flexvert_xpos_in[worldid, o_vadr + o_vi[3]]
          valid, d_val, cpos, cnrm = collision_primitive_core.capsule_tetrahedron(s_pos, s_pos, s_rad, q0, q1, q2, q3, o_rad)
          if valid:
            if d_val <= mix_margin:
              if flip:
                cnrm = -cnrm
              _write_candidate(
                max_candidates,
                d_val,
                cpos,
                cnrm,
                -2,
                flexid1,
                flexid2,
                e1,
                e2,
                worldid,
                wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                overflow_out,
                cand_dist_out,
                cand_pos_out,
                cand_nrm_out,
                cand_geom_out,
                cand_flex_out,
                cand_elem_out,
                cand_vert_out,
                cand_worldid_out,
                ncand_out,
              )
            return

    use_ccd = bool(True)
    if dim1 == 1 and dim2 == 1:
      box1 = bool(False)
      box2 = bool(False)
      if wp.static(has_flex_rod_box):
        box1 = rod_box[worldid, elem1_global]
        box2 = rod_box[worldid, elem2_global]
      if box1 and box2:
        bpos1 = rod_box_pos[worldid, elem1_global]
        bmat1 = rod_box_mat[worldid, elem1_global]
        bsize1 = rod_box_size[worldid, elem1_global]
        bpos2 = rod_box_pos[worldid, elem2_global]
        bmat2 = rod_box_mat[worldid, elem2_global]
        bsize2 = rod_box_size[worldid, elem2_global]
        ncon_bb, bb_dists, bb_poss, bb_nrm = collision_primitive_core.box_box(
          bpos1, bmat1, bsize1, bpos2, bmat2, bsize2, mix_margin
        )
        for c in range(ncon_bb):
          d_val = bb_dists[c]
          if d_val <= mix_margin:
            _write_candidate(
              max_candidates,
              d_val,
              bb_poss[c],
              bb_nrm,
              -2,
              flexid1,
              flexid2,
              e1,
              e2,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )
        return

      if box1:
        bpos1 = rod_box_pos[worldid, elem1_global]
        bmat1 = rod_box_mat[worldid, elem1_global]
        bsize1 = rod_box_size[worldid, elem1_global]
        p2_0 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[0]]
        p2_1 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[1]]
        cap2_mid, cap2_axis, cap2_half = _capsule_from_verts(p2_0, p2_1)
        contact_dist, contact_pos, box_nrms = collision_primitive_core.capsule_box(
          cap2_mid,
          cap2_axis,
          radius2,
          cap2_half,
          bpos1,
          bmat1,
          bsize1,
        )
        contact_normal = -box_nrms
      elif box2:
        bpos2 = rod_box_pos[worldid, elem2_global]
        bmat2 = rod_box_mat[worldid, elem2_global]
        bsize2 = rod_box_size[worldid, elem2_global]
        p1_0 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[0]]
        p1_1 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[1]]
        cap1_mid, cap1_axis, cap1_half = _capsule_from_verts(p1_0, p1_1)
        contact_dist, contact_pos, contact_normal = collision_primitive_core.capsule_box(
          cap1_mid,
          cap1_axis,
          radius1,
          cap1_half,
          bpos2,
          bmat2,
          bsize2,
        )
      else:
        p1_0 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[0]]
        p1_1 = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[1]]
        cap1_mid, cap1_axis, cap1_half = _capsule_from_verts(p1_0, p1_1)
        p2_0 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[0]]
        p2_1 = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[1]]
        cap2_mid, cap2_axis, cap2_half = _capsule_from_verts(p2_0, p2_1)
        contact_dist, contact_pos, contact_normal = collision_primitive_core.capsule_capsule(
          cap1_mid,
          cap1_axis,
          radius1,
          cap1_half,
          cap2_mid,
          cap2_axis,
          radius2,
          cap2_half,
        )

      for c in range(2):
        d_val = contact_dist[c]
        if d_val <= mix_margin:
          _write_candidate(
            max_candidates,
            d_val,
            contact_pos[c],
            contact_normal[c],
            -2,
            flexid1,
            flexid2,
            e1,
            e2,
            worldid,
            wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
            overflow_out,
            cand_dist_out,
            cand_pos_out,
            cand_nrm_out,
            cand_geom_out,
            cand_flex_out,
            cand_elem_out,
            cand_vert_out,
            cand_worldid_out,
            ncand_out,
          )
      use_ccd = False

    if wp.static(has_1d_2d):
      if (dim1 == 1 and dim2 == 2) or (dim1 == 2 and dim2 == 1):
        flip = dim1 == 2
        nrm_sign = -1.0 if flip else 1.0
        rod_elem_global = elem2_global if flip else elem1_global
        rod_vert_adr = vert_adr2 if flip else vert_adr1
        rod_radius = radius2 if flip else radius1
        rod_v0 = v2_indices[0] if flip else v1_indices[0]
        rod_v1 = v2_indices[1] if flip else v1_indices[1]

        tri_flexid = flexid1 if flip else flexid2
        tri_elem = e1 if flip else e2
        tri_vert_adr = vert_adr1 if flip else vert_adr2
        tri_radius = radius1 if flip else radius2
        tv0 = v1_indices[0] if flip else v2_indices[0]
        tv1 = v1_indices[1] if flip else v2_indices[1]
        tv2 = v1_indices[2] if flip else v2_indices[2]
        t1 = flexvert_xpos_in[worldid, tri_vert_adr + tv0]
        t2 = flexvert_xpos_in[worldid, tri_vert_adr + tv1]
        t3 = flexvert_xpos_in[worldid, tri_vert_adr + tv2]

        ok_box = bool(False)
        if wp.static(has_flex_rod_box):
          ok_box = rod_box[worldid, rod_elem_global]
        rod_b0 = int(-1)
        rod_b1 = int(-1)
        if not ok_box and flex_elemedgeadr[tri_flexid] >= 0:
          rod_b0 = flex_vertbodyid[rod_vert_adr + rod_v0]
          rod_b1 = flex_vertbodyid[rod_vert_adr + rod_v1]
        nbr_mask, edge_own, nbr_active, nbr0, nbr1, nbr2 = _tri_neighbors(
          flex_edgeadr,
          flex_elemedgeadr,
          flex_vertbodyid,
          flex_edgeflap,
          flex_elemedge,
          flexvert_xpos_in,
          worldid,
          tri_flexid,
          tri_elem,
          tri_vert_adr,
          tv0,
          tv1,
          tv2,
          ok_box,
          rod_b0,
          rod_b1,
        )

        if ok_box:
          bpos = rod_box_pos[worldid, rod_elem_global]
          bmat = rod_box_mat[worldid, rod_elem_global]
          bsize = rod_box_size[worldid, rod_elem_global]
          box_rotT = wp.transpose(bmat)
          v0 = box_rotT @ (t1 - bpos)
          v1 = box_rotT @ (t2 - bpos)
          v2 = box_rotT @ (t3 - bpos)
          separated, regime2, valid_tri, plane_straddles, touch, best_gap, best_axis, best_kind, best_idx = (
            collision_primitive_core.box_triangle_sat(v0, v1, v2, bsize, tri_radius, mix_margin, nbr_mask)
          )
          if not separated:
            if regime2:
              ncon_r2, r2_d, r2_p, r2_n = collision_primitive_core.box_triangle_regime2(
                v0,
                v1,
                v2,
                t1,
                t2,
                t3,
                bpos,
                bmat,
                bsize,
                tri_radius,
                mix_margin,
                touch,
                best_gap,
                best_axis,
                best_kind,
                best_idx,
              )
              for ci in range(ncon_r2):
                _write_candidate(
                  max_candidates,
                  r2_d[ci],
                  r2_p[ci],
                  nrm_sign * r2_n,
                  -2,
                  flexid1,
                  flexid2,
                  e1,
                  e2,
                  worldid,
                  wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                  overflow_out,
                  cand_dist_out,
                  cand_pos_out,
                  cand_nrm_out,
                  cand_geom_out,
                  cand_flex_out,
                  cand_elem_out,
                  cand_vert_out,
                  cand_worldid_out,
                  ncand_out,
                )
            else:
              rbound = tri_radius + mix_margin
              vi = int(0)
              while vi < 3:
                v_i = v0 if vi == 0 else (v1 if vi == 1 else v2)
                t_i = t1 if vi == 0 else (t2 if vi == 1 else t3)
                d_v, p_v, n_v = collision_primitive_core.box_triangle_vertex(v_i, t_i, bmat, bsize, tri_radius, rbound)
                _write_candidate(
                  max_candidates,
                  d_v,
                  p_v,
                  nrm_sign * n_v,
                  -2,
                  flexid1,
                  flexid2,
                  e1,
                  e2,
                  worldid,
                  wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                  overflow_out,
                  cand_dist_out,
                  cand_pos_out,
                  cand_nrm_out,
                  cand_geom_out,
                  cand_flex_out,
                  cand_elem_out,
                  cand_vert_out,
                  cand_worldid_out,
                  ncand_out,
                )
                vi += 1

              ci = int(0)
              while ci < 8:
                d_c, p_c, n_c = collision_primitive_core.box_triangle_corner(
                  ci, bpos, bmat, bsize, v0, v1, v2, tri_radius, rbound
                )
                _write_candidate(
                  max_candidates,
                  d_c,
                  p_c,
                  nrm_sign * n_c,
                  -2,
                  flexid1,
                  flexid2,
                  e1,
                  e2,
                  worldid,
                  wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                  overflow_out,
                  cand_dist_out,
                  cand_pos_out,
                  cand_nrm_out,
                  cand_geom_out,
                  cand_flex_out,
                  cand_elem_out,
                  cand_vert_out,
                  cand_worldid_out,
                  ncand_out,
                )
                ci += 1

              ak = int(0)
              while ak < 9:
                a_ax = ak // 3
                k_edge = ak % 3
                ak += 1
                has_nbr = (nbr_mask & (1 << k_edge)) != 0
                nbr_k = nbr0 if k_edge == 0 else (nbr1 if k_edge == 1 else nbr2)
                n_e, ed, ep, en = collision_primitive_core.box_triangle_edge_pair(
                  a_ax,
                  k_edge,
                  bpos,
                  bmat,
                  box_rotT,
                  bsize,
                  v0,
                  v1,
                  v2,
                  tri_radius,
                  rbound,
                  touch,
                  valid_tri,
                  plane_straddles,
                  has_nbr,
                  nbr_k,
                )
                for e_idx in range(n_e):
                  _write_candidate(
                    max_candidates,
                    ed[e_idx],
                    ep[e_idx],
                    nrm_sign * en[e_idx],
                    -2,
                    flexid1,
                    flexid2,
                    e1,
                    e2,
                    worldid,
                    wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                    overflow_out,
                    cand_dist_out,
                    cand_pos_out,
                    cand_nrm_out,
                    cand_geom_out,
                    cand_flex_out,
                    cand_elem_out,
                    cand_vert_out,
                    cand_worldid_out,
                    ncand_out,
                  )
        else:
          pa = flexvert_xpos_in[worldid, rod_vert_adr + rod_v0]
          pb = flexvert_xpos_in[worldid, rod_vert_adr + rod_v1]
          cap_mid, cap_axis, cap_half = _capsule_from_verts(pb, pa)
          ncon_ct, cap_dists, cap_poss, cap_nrms = collision_primitive_core.capsule_triangle(
            cap_mid,
            cap_axis,
            rod_radius,
            cap_half,
            t1,
            t2,
            t3,
            tri_radius,
            mix_margin,
            nbr_mask,
            edge_own,
            nbr_active,
            nbr0,
            nbr1,
            nbr2,
          )
          for ci in range(ncon_ct):
            _write_candidate(
              max_candidates,
              cap_dists[ci],
              cap_poss[ci],
              nrm_sign * cap_nrms[ci],
              -2,
              flexid1,
              flexid2,
              e1,
              e2,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )
        use_ccd = False

    if wp.static(has_1d_3d):
      if (dim1 == 1 and dim2 == 3) or (dim1 == 3 and dim2 == 1):
        flip = dim1 == 3
        nrm_sign = -1.0 if flip else 1.0
        rod_elem_global = elem2_global if flip else elem1_global
        rod_vert_adr = vert_adr2 if flip else vert_adr1
        rod_radius = radius2 if flip else radius1
        rod_v0 = v2_indices[0] if flip else v1_indices[0]
        rod_v1 = v2_indices[1] if flip else v1_indices[1]

        tet_vert_adr = vert_adr1 if flip else vert_adr2
        tet_radius = radius1 if flip else radius2
        q0 = flexvert_xpos_in[worldid, tet_vert_adr + (v1_indices[0] if flip else v2_indices[0])]
        q1 = flexvert_xpos_in[worldid, tet_vert_adr + (v1_indices[1] if flip else v2_indices[1])]
        q2 = flexvert_xpos_in[worldid, tet_vert_adr + (v1_indices[2] if flip else v2_indices[2])]
        q3 = flexvert_xpos_in[worldid, tet_vert_adr + (v1_indices[3] if flip else v2_indices[3])]

        ok_box = bool(False)
        if wp.static(has_flex_rod_box):
          ok_box = rod_box[worldid, rod_elem_global]
        if ok_box:
          bpos = rod_box_pos[worldid, rod_elem_global]
          bmat = rod_box_mat[worldid, rod_elem_global]
          bsize = rod_box_size[worldid, rod_elem_global]
          valid, cdist, cpos, cnrm = collision_primitive_core.box_tetrahedron(
            bpos, bmat, bsize, q0, q1, q2, q3, tet_radius, mix_margin
          )
        else:
          pa = flexvert_xpos_in[worldid, rod_vert_adr + rod_v0]
          pb = flexvert_xpos_in[worldid, rod_vert_adr + rod_v1]
          valid, cdist, cpos, cnrm = collision_primitive_core.capsule_tetrahedron(
            pa, pb, rod_radius, q0, q1, q2, q3, tet_radius
          )
        if valid:
          if cdist < mix_margin:
            _write_candidate(
              max_candidates,
              cdist,
              cpos,
              nrm_sign * cnrm,
              -2,
              flexid1,
              flexid2,
              e1,
              e2,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )
          use_ccd = False

    if use_ccd:
      if pairid >= naccdmax_in:
        if wp.static(bool(warn_overflow & OverflowType.CCD)):
          wp.printf(
            "CCD overflow in flex narrowphase - please increase naccdmax beyond %u\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
            naccdmax_in,
          )
        wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.CCD))
        return

      # GJK/EPA narrowphase; the thread's workspace (8 slots) and EPA rows, _flex_threads
      slot = pairid
      if wp.static(grid_stride):
        slot = pairid % nthread_in
      box1 = bool(False)
      box2 = bool(False)
      if wp.static(has_flex_rod_box):
        if dim1 == 1:
          box1 = rod_box[worldid, elem1_global]
        if dim2 == 1:
          box2 = rod_box[worldid, elem2_global]

      offset1 = slot * 8
      offset2 = slot * 8 + 4

      geom1 = Geom()
      geom1.pos = wp.vec3(0.0)
      geom1.rot = wp.identity(n=3, dtype=float)
      geom1.size = wp.vec3(0.0)
      geom1.margin = 2.0 * radius1 + mix_margin
      geom1.vert = workspace_verts_out
      geom1.vertadr = offset1
      geom1.vertnum = dim1 + 1
      geom1.graphadr = -1
      geom1.index = -1
      gtype1 = int(GeomType.MESH)
      ccd_r1 = radius1
      center1 = wp.vec3(0.0)
      if wp.static(has_flex_rod_box) and box1:
        geom1.pos = rod_box_pos[worldid, elem1_global]
        geom1.rot = rod_box_mat[worldid, elem1_global]
        geom1.size = rod_box_size[worldid, elem1_global]
        geom1.margin = mix_margin
        gtype1 = int(GeomType.BOX)
        ccd_r1 = 0.0
        center1 = geom1.pos
      else:
        for idx in range(dim1 + 1):
          ccd_vp = flexvert_xpos_in[worldid, vert_adr1 + v1_indices[idx]]
          workspace_verts_out[offset1 + idx] = ccd_vp
          center1 += ccd_vp
        center1 = center1 / float(dim1 + 1)

      geom2 = Geom()
      geom2.pos = wp.vec3(0.0)
      geom2.rot = wp.identity(n=3, dtype=float)
      geom2.size = wp.vec3(0.0)
      geom2.margin = 2.0 * radius2 + mix_margin
      geom2.vert = workspace_verts_out
      geom2.vertadr = offset2
      geom2.vertnum = dim2 + 1
      geom2.graphadr = -1
      geom2.index = -1
      gtype2 = int(GeomType.MESH)
      ccd_r2 = radius2
      center2 = wp.vec3(0.0)
      if wp.static(has_flex_rod_box) and box2:
        geom2.pos = rod_box_pos[worldid, elem2_global]
        geom2.rot = rod_box_mat[worldid, elem2_global]
        geom2.size = rod_box_size[worldid, elem2_global]
        geom2.margin = mix_margin
        gtype2 = int(GeomType.BOX)
        ccd_r2 = 0.0
        center2 = geom2.pos
      else:
        for idx in range(dim2 + 1):
          ccd_vp = flexvert_xpos_in[worldid, vert_adr2 + v2_indices[idx]]
          workspace_verts_out[offset2 + idx] = ccd_vp
          center2 += ccd_vp
        center2 = center2 / float(dim2 + 1)

      tol = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]

      dist, ncontact, w1, w2, _ = ccd(
        tol,
        ccd_r1 + ccd_r2 + mix_margin,
        gjk_iterations,
        epa_iterations,
        geom1,
        geom2,
        gtype1,
        gtype2,
        center1,
        center2,
        epa_vert_out[slot],
        epa_vert_index_out[slot],
        epa_face_out[slot],
        epa_pr_out[slot],
        epa_norm2_out[slot],
        epa_horizon_out[slot],
        wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
        worldid,
        overflow_out,
      )

      if ncontact > 0 and dist < 0.0:
        phys_dist = dist + mix_margin
        pos = 0.5 * (w1 + w2)
        nrm = wp.normalize(w1 - w2)
        _write_candidate(
          max_candidates,
          phys_dist,
          pos,
          nrm,
          -2,
          flexid1,
          flexid2,
          e1,
          e2,
          worldid,
          wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
          overflow_out,
          cand_dist_out,
          cand_pos_out,
          cand_nrm_out,
          cand_geom_out,
          cand_flex_out,
          cand_elem_out,
          cand_vert_out,
          cand_worldid_out,
          ncand_out,
        )

  return kernel


@wp.kernel
def _flex_rod_box(
  # Model:
  qpos0: wp.array2d[float],
  jnt_qposadr: wp.array[int],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemnum: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_plasticadr: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_elem: wp.array[int],
  flex_elemflexid: wp.array[int],
  flex_rod_is_box: wp.array[bool],
  flex_rod_root_clamped: wp.array[bool],
  flex_rod_tail_clamped: wp.array[bool],
  flex_rod_box_size: wp.array[wp.vec2],
  flex_rod_edgeadr: wp.array[int],
  flex_rod_edgenum: wp.array[int],
  flex_rodedge_vert: wp.array[wp.vec2i],
  flex_rodedge_jnt: wp.array[int],
  flex_elem_rodedge: wp.array[wp.vec2i],
  # Data in:
  qpos_in: wp.array2d[float],
  plastic_in: wp.array2d[float],
  xquat_in: wp.array2d[wp.quat],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  flex_rod_frame0_loc_in: wp.array3d[wp.vec3],
  flex_rod_frame0_ref_in: wp.array3d[wp.vec3],
  flex_rod_tail_loc_in: wp.array3d[wp.vec3],
  # Out:
  rod_box_out: wp.array2d[bool],
  rod_box_pos_out: wp.array2d[wp.vec3],
  rod_box_mat_out: wp.array2d[wp.mat33],
  rod_box_size_out: wp.array2d[wp.vec3],
):
  """Computes the box of each 1D element for _flex_narrowphase_elem_detect and _flex_narrowphase.

  Launched once per step in flex_collision so both flex-geom and flex-flex narrowphase (and
  contact feature classification) share the precomputed frames while keeping kernel arguments
  under 4 KB (larger kernels crash inside CUDA graph capture on CUDA 12.4).
  """
  worldid, elemid = wp.tid()

  flexid = flex_elemflexid[elemid]
  if flex_dim[flexid] != 1:
    return

  ok_box, bpos, bmat, bsize = support.rod_box_elem(
    qpos0,
    jnt_qposadr,
    flex_vertadr,
    flex_elemadr,
    flex_elemnum,
    flex_elemdataadr,
    flex_plasticadr,
    flex_vertbodyid,
    flex_elem,
    flex_rod_is_box,
    flex_rod_root_clamped,
    flex_rod_tail_clamped,
    flex_rod_box_size,
    flex_rod_edgeadr,
    flex_rod_edgenum,
    flex_rodedge_vert,
    flex_rodedge_jnt,
    flex_elem_rodedge,
    qpos_in,
    plastic_in,
    xquat_in,
    flexvert_xpos_in,
    flex_rod_frame0_loc_in,
    flex_rod_frame0_ref_in,
    flex_rod_tail_loc_in,
    worldid,
    flexid,
    elemid - flex_elemadr[flexid],
  )
  rod_box_out[worldid, elemid] = ok_box
  if ok_box:
    rod_box_pos_out[worldid, elemid] = bpos
    rod_box_mat_out[worldid, elemid] = bmat
    rod_box_size_out[worldid, elemid] = bsize


@cache_kernel
def _flex_narrowphase_elem_detect(
  warn_overflow: int,
  has_mesh_geom: bool,
  has_0d_flex: bool,
  has_1d_flex: bool,
  has_2d_flex: bool,
  has_3d_flex: bool,
  has_flex_rod_box: bool,
  enable_ipc: bool = False,
  grid_stride: bool = False,
  enable_sleep: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=grid_stride)
  def kernel(
    # Model:
    opt_ccd_tolerance: wp.array[float],
    opt_enableflags: int,
    body_weldid: wp.array[int],
    geom_type: wp.array[int],
    geom_contype: wp.array[int],
    geom_conaffinity: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_size: wp.array2d[wp.vec3],
    geom_aabb: wp.array3d[wp.vec3],
    geom_rbound: wp.array2d[float],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    flex_contype: wp.array[int],
    flex_conaffinity: wp.array[int],
    flex_margin: wp.array[float],
    flex_gap: wp.array[float],
    flex_activelayers: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_edgeadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_elemedgeadr: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_vertbodyid: wp.array[int],
    flex_edgeflap: wp.array[wp.vec2i],
    flex_elem: wp.array[int],
    flex_elemedge: wp.array[int],
    flex_elemlayer: wp.array[int],
    flex_radius: wp.array[float],
    flex_bvhadr: wp.array[int],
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
    mesh_graphvert: wp.array[wp.vec3],
    flex_elemflexid: wp.array[int],
    flex_geom_id: wp.array[int],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    flexvert_xpos_in: wp.array2d[wp.vec3],
    naccdmax_in: int,
    flex_aabb_min_in: wp.array2d[wp.vec3],
    flex_aabb_max_in: wp.array2d[wp.vec3],
    # In:
    rod_box: wp.array2d[bool],
    rod_box_pos: wp.array2d[wp.vec3],
    rod_box_mat: wp.array2d[wp.mat33],
    rod_box_size: wp.array2d[wp.vec3],
    epa_vert: wp.array2d[wp.vec3],
    epa_vert_index: wp.array2d[int],
    epa_face: wp.array2d[int],
    epa_pr: wp.array2d[wp.vec3],
    epa_norm2: wp.array2d[float],
    epa_horizon: wp.array2d[int],
    nccd: wp.array[int],
    ccd_iterations: int,
    max_candidates: int,
    nthread_in: int,
    claim_mask: int,
    bodyflex_awake_in: wp.array2d[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    claim_key_out: wp.array[wp.uint64],
    claim_win_out: wp.array[wp.uint64],
    cand_claim_slot_out: wp.array[int],
    cand_dist_out: wp.array[float],
    cand_pos_out: wp.array[wp.vec3],
    cand_nrm_out: wp.array[wp.vec3],
    cand_geom_out: wp.array[wp.vec2i],
    cand_flex_out: wp.array[wp.vec2i],
    cand_elem_out: wp.array[wp.vec2i],
    cand_vert_out: wp.array[wp.vec2i],
    cand_worldid_out: wp.array[int],
    ncand_out: wp.array[int],
  ):
    worldid, elemid = wp.tid()

    flexid = flex_elemflexid[elemid]
    if wp.static(enable_sleep):
      f_awake = bodyflex_awake_in[worldid, body_weldid.shape[0] + flexid]
      if (f_awake & _AWAKE_PREV) != 0:
        return
    f_dim = flex_dim[flexid]

    # skip inactive elements of 3D flexes, see mj_isElemActive
    if wp.static(has_3d_flex):
      if f_dim == 3 and flex_elemlayer[elemid] >= flex_activelayers[flexid]:
        return
    else:
      if f_dim == 3:
        return

    local_elemid = elemid - flex_elemadr[flexid]
    vert_adr = flex_vertadr[flexid]
    elem_radius = flex_radius[flexid]
    elem_margin = flex_margin[flexid] + flex_gap[flexid]

    geom2 = Geom()
    geom2.pos = wp.vec3(0.0, 0.0, 0.0)
    geom2.rot = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    geom2.margin = 0.0
    geom2.index = -1

    centroid = wp.vec3(0.0, 0.0, 0.0)
    r_elem = float(0.0)
    cap_axis = wp.vec3(0.0, 0.0, 1.0)
    geom2_type = int(GeomType.TRIANGLE)
    elem_min = wp.vec3(0.0, 0.0, 0.0)
    elem_max = wp.vec3(0.0, 0.0, 0.0)
    t1 = wp.vec3(0.0, 0.0, 0.0)
    t2 = wp.vec3(0.0, 0.0, 0.0)
    t3 = wp.vec3(0.0, 0.0, 0.0)
    p0 = wp.vec3(0.0, 0.0, 0.0)
    p1 = wp.vec3(0.0, 0.0, 0.0)
    p2 = wp.vec3(0.0, 0.0, 0.0)
    p3 = wp.vec3(0.0, 0.0, 0.0)
    v0 = int(-1)
    v1 = int(-1)
    v2 = int(-1)
    v3 = int(-1)
    ok_box = False
    bpos = wp.vec3(0.0, 0.0, 0.0)
    bmat = wp.mat33(0.0)
    bsize = wp.vec3(0.0, 0.0, 0.0)

    if f_dim < 0 or f_dim > 3:
      return

    if wp.static(has_0d_flex):
      if f_dim == 0:
        edata_idx = flex_elemdataadr[flexid] + local_elemid
        v0 = flex_elem[edata_idx]
        p0 = flexvert_xpos_in[worldid, vert_adr + v0]

        centroid = p0
        r_elem = float(0.0)
        geom2.pos = p0
        geom2.rot = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        geom2.size = wp.vec3(elem_radius, 0.0, 0.0)
        geom2_type = int(GeomType.SPHERE)

        elem_min = p0 - wp.vec3(elem_radius, elem_radius, elem_radius)
        elem_max = p0 + wp.vec3(elem_radius, elem_radius, elem_radius)

    if wp.static(has_1d_flex):
      if f_dim == 1:
        edata_idx = flex_elemdataadr[flexid] + local_elemid * 2
        v0 = flex_elem[edata_idx]
        v1 = flex_elem[edata_idx + 1]

        t1 = flexvert_xpos_in[worldid, vert_adr + v0]
        t2 = flexvert_xpos_in[worldid, vert_adr + v1]

        centroid = 0.5 * (t1 + t2)
        seg = t1 - t2
        seg_len = wp.length(seg)
        r_elem = 0.5 * seg_len
        if seg_len > MJ_MINVAL:
          cap_axis = seg / seg_len
        b_ax, c_ax = orthogonals(cap_axis)

        geom2.pos = centroid
        geom2.rot = wp.matrix_from_cols(b_ax, c_ax, cap_axis)
        geom2.size = wp.vec3(elem_radius, r_elem, 0.0)
        geom2_type = int(GeomType.CAPSULE)

        pad = elem_radius
        if wp.static(has_flex_rod_box):
          ok_box = rod_box[worldid, elemid]
          if ok_box:
            bpos = rod_box_pos[worldid, elemid]
            bmat = rod_box_mat[worldid, elemid]
            bsize = rod_box_size[worldid, elemid]
            centroid = bpos
            r_elem = wp.length(bsize)
            geom2.pos = bpos
            geom2.rot = bmat
            geom2.size = bsize
            geom2_type = int(GeomType.BOX)
            pad = wp.max(pad, wp.sqrt(bsize[0] * bsize[0] + bsize[1] * bsize[1]))

        elem_min = wp.min(t1, t2) - wp.vec3(pad, pad, pad)
        elem_max = wp.max(t1, t2) + wp.vec3(pad, pad, pad)

    if wp.static(has_2d_flex):
      if f_dim == 2:
        edata_idx = flex_elemdataadr[flexid] + local_elemid * 3
        v0 = flex_elem[edata_idx]
        v1 = flex_elem[edata_idx + 1]
        v2 = flex_elem[edata_idx + 2]

        t1 = flexvert_xpos_in[worldid, vert_adr + v0]
        t2 = flexvert_xpos_in[worldid, vert_adr + v1]
        t3 = flexvert_xpos_in[worldid, vert_adr + v2]

        geom2.rot = wp.mat33(t1[0], t1[1], t1[2], t2[0], t2[1], t2[2], t3[0], t3[1], t3[2])
        geom2_type = int(GeomType.TRIANGLE)
        centroid = (t1 + t2 + t3) * wp.static(1.0 / 3.0)
        d1 = wp.length(t1 - centroid)
        d2 = wp.length(t2 - centroid)
        d3 = wp.length(t3 - centroid)
        r_elem = wp.max(d1, wp.max(d2, d3))

        elem_min = wp.min(t1, wp.min(t2, t3)) - wp.vec3(elem_radius, elem_radius, elem_radius)
        elem_max = wp.max(t1, wp.max(t2, t3)) + wp.vec3(elem_radius, elem_radius, elem_radius)

    if wp.static(has_3d_flex):
      if f_dim == 3:
        edata_idx = flex_elemdataadr[flexid] + local_elemid * 4
        v0 = flex_elem[edata_idx]
        v1 = flex_elem[edata_idx + 1]
        v2 = flex_elem[edata_idx + 2]
        v3 = flex_elem[edata_idx + 3]

        p0 = flexvert_xpos_in[worldid, vert_adr + v0]
        p1 = flexvert_xpos_in[worldid, vert_adr + v1]
        p2 = flexvert_xpos_in[worldid, vert_adr + v2]
        p3 = flexvert_xpos_in[worldid, vert_adr + v3]

        geom2.polyvert = mat63(
          p0[0],
          p0[1],
          p0[2],
          p1[0],
          p1[1],
          p1[2],
          p2[0],
          p2[1],
          p2[2],
          p3[0],
          p3[1],
          p3[2],
          0.0,
          0.0,
          0.0,
          0.0,
          0.0,
          0.0,
        )
        geom2_type = int(GeomType.FLEX)
        geom2.margin = 2.0 * elem_radius
        centroid = (p0 + p1 + p2 + p3) * wp.static(0.25)
        d0 = wp.length(p0 - centroid)
        d1 = wp.length(p1 - centroid)
        d2 = wp.length(p2 - centroid)
        d3 = wp.length(p3 - centroid)
        r_elem = wp.max(d0, wp.max(d1, wp.max(d2, d3)))

        elem_min = wp.min(p0, wp.min(p1, p2))
        elem_min = wp.min(elem_min, p3) - wp.vec3(elem_radius, elem_radius, elem_radius)
        elem_max = wp.max(p0, wp.max(p1, p2))
        elem_max = wp.max(elem_max, p3) + wp.vec3(elem_radius, elem_radius, elem_radius)

    b0 = flex_vertbodyid[vert_adr + v0]
    b1 = int(-1)
    b2 = int(-1)
    b3 = int(-1)
    if f_dim >= 1:
      b1 = flex_vertbodyid[vert_adr + v1]
    if f_dim >= 2:
      b2 = flex_vertbodyid[vert_adr + v2]
    if f_dim == 3:
      b3 = flex_vertbodyid[vert_adr + v3]

    f_contype = flex_contype[flexid]
    f_conaffinity = flex_conaffinity[flexid]
    flex_aabb_min_val = flex_aabb_min_in[worldid, flexid]
    flex_aabb_max_val = flex_aabb_max_in[worldid, flexid]

    for gi in range(flex_geom_id.shape[0]):
      geomid = flex_geom_id[gi]
      gtype = geom_type[geomid]

      g_contype = geom_contype[geomid]
      g_conaffinity = geom_conaffinity[geomid]
      if not ((g_contype & f_conaffinity) or (f_contype & g_conaffinity)):
        continue

      if wp.static(enable_ipc):
        if ipc_owns_flex_geom(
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
          flexid,
          geomid,
        ):
          continue

      # skip if element has vertices on the same body as geom
      b = geom_bodyid[geomid]
      if b >= 0 and (b == b0 or b == b1 or b == b2 or b == b3):
        continue

      if wp.static(enable_sleep):
        if (f_awake | bodyflex_awake_in[worldid, b]) != _AWAKE_NOW:
          continue

      geom_margin_val = geom_margin[worldid % geom_margin.shape[0], geomid] + geom_gap[worldid % geom_gap.shape[0], geomid]
      margin = geom_margin_val + elem_margin

      geom_pos = geom_xpos_in[worldid, geomid]
      geom_rot = quat_to_mat(geom_xquat_in[worldid, geomid])
      geom_size_val = geom_size[worldid % geom_size.shape[0], geomid]

      # Stage 1: Coarse flex object AABB vs Geom world AABB check
      aabb_id = worldid % geom_aabb.shape[0]
      geom_center_local = geom_aabb[aabb_id, geomid, 0]
      geom_half_size_local = geom_aabb[aabb_id, geomid, 1]
      geom_center_global = geom_rot @ geom_center_local + geom_pos
      geom_half_size_global = wp.vec3(
        wp.abs(geom_rot[0, 0]) * geom_half_size_local[0]
        + wp.abs(geom_rot[0, 1]) * geom_half_size_local[1]
        + wp.abs(geom_rot[0, 2]) * geom_half_size_local[2],
        wp.abs(geom_rot[1, 0]) * geom_half_size_local[0]
        + wp.abs(geom_rot[1, 1]) * geom_half_size_local[1]
        + wp.abs(geom_rot[1, 2]) * geom_half_size_local[2],
        wp.abs(geom_rot[2, 0]) * geom_half_size_local[0]
        + wp.abs(geom_rot[2, 1]) * geom_half_size_local[1]
        + wp.abs(geom_rot[2, 2]) * geom_half_size_local[2],
      )
      inflate = wp.vec3(margin, margin, margin)
      geom_box_min = geom_center_global - geom_half_size_global - inflate
      geom_box_max = geom_center_global + geom_half_size_global + inflate

      if _flex_element_aabb_filter(geom_box_min, geom_box_max, flex_aabb_min_val, flex_aabb_max_val):
        continue

      # Stage 2: Element AABB vs Geom world AABB check
      if _flex_element_aabb_filter(geom_box_min, geom_box_max, elem_min, elem_max):
        continue

      if wp.static(has_3d_flex):
        # sphere/capsule : tetrahedron, analytic (falls back to ccd for degenerate tetrahedra)
        if f_dim == 3 and (gtype == int(GeomType.SPHERE) or gtype == int(GeomType.CAPSULE)):
          cap_len = wp.where(gtype == int(GeomType.CAPSULE), geom_size_val[1], 0.0)
          cap_axis_g = geom_rot[:, 2]
          valid, cdist, cpos, cnrm = collision_primitive_core.capsule_tetrahedron(
            geom_pos - cap_len * cap_axis_g, geom_pos + cap_len * cap_axis_g, geom_size_val[0], p0, p1, p2, p3, elem_radius
          )
          if valid:
            if cdist < margin:
              _write_candidate(
                max_candidates,
                cdist,
                cpos,
                cnrm,
                geomid,
                -1,
                flexid,
                local_elemid,
                -1,
                worldid,
                wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                overflow_out,
                cand_dist_out,
                cand_pos_out,
                cand_nrm_out,
                cand_geom_out,
                cand_flex_out,
                cand_elem_out,
                cand_vert_out,
                cand_worldid_out,
                ncand_out,
              )
            continue

        # box : tetrahedron, analytic (falls back to ccd for degenerate tetrahedra)
        if f_dim == 3 and gtype == int(GeomType.BOX):
          valid, cdist, cpos, cnrm = collision_primitive_core.box_tetrahedron(
            geom_pos, geom_rot, geom_size_val, p0, p1, p2, p3, elem_radius, margin
          )
          if valid:
            if cdist < margin:
              _write_candidate(
                max_candidates,
                cdist,
                cpos,
                cnrm,
                geomid,
                -1,
                flexid,
                local_elemid,
                -1,
                worldid,
                wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                overflow_out,
                cand_dist_out,
                cand_pos_out,
                cand_nrm_out,
                cand_geom_out,
                cand_flex_out,
                cand_elem_out,
                cand_vert_out,
                cand_worldid_out,
                ncand_out,
              )
            continue

      handled = False
      if wp.static(has_mesh_geom):
        if gtype == int(GeomType.MESH):
          handled = True
          r_geom = geom_rbound[worldid % geom_rbound.shape[0], geomid]
          if wp.length(centroid - geom_pos) > r_geom + r_elem + margin + elem_radius:
            continue

          ccdid = wp.atomic_add(nccd, 0, 1)  # kernel_analyzer: ignore[atomic]
          if ccdid >= naccdmax_in:
            if wp.static(bool(warn_overflow & OverflowType.CCD)):
              wp.printf(
                "CCD overflow in flex narrowphase - please increase naccdmax beyond %u\n"
                "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
                naccdmax_in,
              )
            wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.CCD))
            continue
          row = ccdid
          if wp.static(grid_stride):  # (the thread's row, _flex_threads)
            row = (worldid * flex_elemflexid.shape[0] + elemid) % nthread_in

          did = geom_dataid[worldid % geom_dataid.shape[0], geomid]
          tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]

          if f_dim == 2:
            geom2.margin = 2.0 * elem_radius
          _collide_mesh_convex(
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
            max_candidates,
            geom_pos,
            geom_rot,
            geom_size_val,
            r_geom,
            did,
            geom2,
            geom2_type,
            centroid,
            margin,
            geomid,
            flexid,
            local_elemid,
            -1,
            worldid,
            epa_vert[row],
            epa_vert_index[row],
            epa_face[row],
            epa_pr[row],
            epa_norm2[row],
            epa_horizon[row],
            tolerance,
            ccd_iterations,
            wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
            overflow_out,
            cand_dist_out,
            cand_pos_out,
            cand_nrm_out,
            cand_geom_out,
            cand_flex_out,
            cand_elem_out,
            cand_vert_out,
            cand_worldid_out,
            ncand_out,
          )
          if f_dim == 2:
            geom2.margin = 0.0

      if wp.static(has_1d_flex):
        if (
          not handled
          and f_dim == 1
          and (gtype == int(GeomType.SPHERE) or gtype == int(GeomType.CAPSULE) or gtype == int(GeomType.BOX))
        ):
          handled = True
          box_handled = False
          if wp.static(has_flex_rod_box):
            if ok_box:
              box_handled = True
              _collide_geom_box_rod_detect(
                max_candidates,
                gtype,
                geom_pos,
                geom_rot,
                geom_size_val,
                bpos,
                bmat,
                bsize,
                margin,
                geomid,
                flexid,
                local_elemid,
                -1,
                worldid,
                wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
                overflow_out,
                cand_dist_out,
                cand_pos_out,
                cand_nrm_out,
                cand_geom_out,
                cand_flex_out,
                cand_elem_out,
                cand_vert_out,
                cand_worldid_out,
                ncand_out,
              )
          if not box_handled:
            _collide_geom_capsule_detect(
              max_candidates,
              gtype,
              geom_pos,
              geom_rot,
              geom_size_val,
              centroid,
              cap_axis,
              elem_radius,
              r_elem,
              margin,
              geomid,
              flexid,
              local_elemid,
              -1,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )

      if wp.static(has_2d_flex):
        if (
          not handled
          and f_dim == 2
          and (gtype == int(GeomType.SPHERE) or gtype == int(GeomType.CAPSULE) or gtype == int(GeomType.BOX))
        ):
          handled = True
          # neighbour triangles, loaded per geom that needs them rather than carried across geoms
          nbr_mask = int(0)
          edge_own = int(0)
          nbr_active = int(0)
          nbr0 = wp.vec3(0.0, 0.0, 0.0)
          nbr1 = wp.vec3(0.0, 0.0, 0.0)
          nbr2 = wp.vec3(0.0, 0.0, 0.0)
          if gtype == int(GeomType.CAPSULE) or gtype == int(GeomType.BOX):
            nbr_mask, edge_own, nbr_active, nbr0, nbr1, nbr2 = _tri_neighbors(
              flex_edgeadr,
              flex_elemedgeadr,
              flex_vertbodyid,
              flex_edgeflap,
              flex_elemedge,
              flexvert_xpos_in,
              worldid,
              flexid,
              local_elemid,
              vert_adr,
              v0,
              v1,
              v2,
              gtype == int(GeomType.BOX),
              b,
              b,
            )

          _collide_geom_triangle_detect(
            max_candidates,
            gtype,
            geom_pos,
            geom_rot,
            geom_size_val,
            t1,
            t2,
            t3,
            nbr_mask,
            edge_own,
            nbr_active,
            nbr0,
            nbr1,
            nbr2,
            elem_radius,
            margin,
            geomid,
            flexid,
            local_elemid,
            -1,
            vert_adr,
            v0,
            v1,
            v2,
            worldid,
            claim_mask,
            wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
            overflow_out,
            claim_key_out,
            claim_win_out,
            cand_claim_slot_out,
            cand_dist_out,
            cand_pos_out,
            cand_nrm_out,
            cand_geom_out,
            cand_flex_out,
            cand_elem_out,
            cand_vert_out,
            cand_worldid_out,
            ncand_out,
          )

      if wp.static(has_0d_flex):
        if (
          not handled
          and f_dim == 0
          and (
            gtype == int(GeomType.SPHERE)
            or gtype == int(GeomType.CAPSULE)
            or gtype == int(GeomType.CYLINDER)
            or gtype == int(GeomType.BOX)
          )
        ):
          handled = True
          _collide_geom_sphere_detect(
            max_candidates,
            gtype,
            geom_pos,
            geom_rot,
            geom_size_val,
            p0,
            elem_radius,
            margin,
            geomid,
            flexid,
            local_elemid,
            -1,
            worldid,
            wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
            overflow_out,
            cand_dist_out,
            cand_pos_out,
            cand_nrm_out,
            cand_geom_out,
            cand_flex_out,
            cand_elem_out,
            cand_vert_out,
            cand_worldid_out,
            ncand_out,
          )

      if not handled:
        ccdid = wp.atomic_add(nccd, 0, 1)  # kernel_analyzer: ignore[atomic]
        if ccdid >= naccdmax_in:
          if wp.static(bool(warn_overflow & OverflowType.CCD)):
            wp.printf(
              "CCD overflow in flex narrowphase - please increase naccdmax beyond %u\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.CCD (or = 0 for all)\n",
              naccdmax_in,
            )
          wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.CCD))
          continue
        row = ccdid
        if wp.static(grid_stride):  # (the thread's row, _flex_threads)
          row = (worldid * flex_elemflexid.shape[0] + elemid) % nthread_in

        tolerance = opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]

        geom1 = Geom()
        geom1.pos = geom_pos
        geom1.rot = geom_rot
        geom1.size = geom_size_val
        geom1.margin = 0.0
        geom1.index = -1

        r_geom = wp.length(geom_size_val)
        if wp.length(centroid - geom_pos) <= r_geom + r_elem + margin + elem_radius + 0.04:
          # cylinder/ellipsoid : triangle sees the triangle swept by the flex radius, as MuJoCo C's
          # support does (deep penetrations of the bare triangle give in-plane escape directions)
          swept = f_dim == 2 and (gtype == int(GeomType.CYLINDER) or gtype == int(GeomType.ELLIPSOID))
          if swept:
            geom2.margin = 2.0 * elem_radius
          ccd_cutoff = (margin + elem_radius) if (f_dim == 2 and not swept) else margin
          dist, ncontact, w1, w2, idx = ccd(
            tolerance,
            ccd_cutoff,
            ccd_iterations,
            ccd_iterations,
            geom1,
            geom2,
            gtype,
            geom2_type,
            geom_pos,
            centroid,
            epa_vert[row],
            epa_vert_index[row],
            epa_face[row],
            epa_pr[row],
            epa_norm2[row],
            epa_horizon[row],
            wp.static(bool(warn_overflow & OverflowType.EPA_HORIZON)),
            worldid,
            overflow_out,
          )

          cand_dist = (dist - elem_radius) if (f_dim == 2 and not swept) else dist
          if swept:
            geom2.margin = 0.0
          if ncontact > 0 and cand_dist < margin:
            diff = (w1 - w2) if dist < 0.0 else (w2 - w1)
            contact_pos = 0.5 * (w1 + w2)
            normal = wp.normalize(diff)
            if wp.length_sq(diff) < 1e-12:
              normal = wp.normalize(centroid - geom_pos)
              if wp.static(has_2d_flex):
                # avoid an axial centroid placeholder on flush 2D-flex cylinder wall contacts
                if (
                  f_dim == 2
                  and gtype == int(GeomType.CYLINDER)
                  and wp.abs(dist) < 0.05 * geom_size_val[0]
                  and wp.abs(dist) < 0.05 * geom_size_val[1]
                ):
                  pos1 = wp.transpose(geom_rot) @ (contact_pos - geom_pos)
                  normal = _cylinder_wall_normal(geom_rot, geom_size_val, pos1, normal)

            # curved-geom normal fixing runs in _write_filtered_contacts after dedup
            if f_dim == 2 and not swept:
              contact_pos -= 0.5 * elem_radius * normal

            _write_candidate(
              max_candidates,
              cand_dist,
              contact_pos,
              normal,
              geomid,
              -1,
              flexid,
              local_elemid,
              -1,
              worldid,
              wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)),
              overflow_out,
              cand_dist_out,
              cand_pos_out,
              cand_nrm_out,
              cand_geom_out,
              cand_flex_out,
              cand_elem_out,
              cand_vert_out,
              cand_worldid_out,
              ncand_out,
            )

  return kernel


@wp.struct
class _FlexFeat:
  kind: int
  v: wp.vec4i  # sorted local vertex ids of active feature (all element verts if INTERIOR)
  sv: wp.vec4i  # sorted local vertex ids of full element for order-invariant tie-breaks
  length: float


@wp.func
def _sort_vec4i(a: int, b: int, c: int, d: int) -> wp.vec4i:
  """Sorts four vertex indices (_INF_VERT unused) ascending and maps unused lanes to -1."""
  a, b = wp.min(a, b), wp.max(a, b)
  c, d = wp.min(c, d), wp.max(c, d)
  a, c = wp.min(a, c), wp.max(a, c)
  b, d = wp.min(b, d), wp.max(b, d)
  b, c = wp.min(b, c), wp.max(b, c)
  return wp.vec4i(
    -1 if a == _INF_VERT else a,
    -1 if b == _INF_VERT else b,
    -1 if c == _INF_VERT else c,
    -1 if d == _INF_VERT else d,
  )


@wp.func
def _cmp_vec4i(a: wp.vec4i, b: wp.vec4i) -> int:
  """Lexicographic comparison of two vec4i values (-1, 0, or 1)."""
  for k in range(4):
    if a[k] != b[k]:
      return -1 if a[k] < b[k] else 1
  return 0


@wp.func
def _cmp_feat(a: _FlexFeat, b: _FlexFeat) -> int:
  """Lexicographic comparison of canonical topological flex features."""
  if a.kind != b.kind:
    return -1 if a.kind < b.kind else 1
  return _cmp_vec4i(a.v, b.v)


@wp.func
def _hash_feat(h: wp.uint64, feat: _FlexFeat) -> wp.uint64:
  """Mixes a canonical topological feature into a 64-bit hash state."""
  h = _hash_mix_u64(h, feat.kind)
  for k in range(4):
    h = _hash_mix_u64(h, feat.v[k])
  return h


@wp.func
def _feat_pos_match(a: _FlexFeat, qa: wp.vec3, b: _FlexFeat, qb: wp.vec3, eps: float) -> bool:
  """Returns True if witnesses match within scaled tolerance for non-vertex features."""
  if a.kind == _FEAT_VERT or a.kind == _FEAT_INTERIOR:
    return True
  tol = wp.max(eps * wp.max(a.length, b.length), _MIN_FLEX_DEDUP_POS_TOL)
  return wp.length_sq(qa - qb) <= tol * tol


@wp.func
def _classify_flex_feature(
  # Model:
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_elem: wp.array[int],
  flex_radius: wp.array[float],
  flex_rod_is_box: wp.array[bool],
  flex_rod_box_size: wp.array[wp.vec2],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  rod_box: wp.array2d[bool],
  worldid: int,
  flex_id: int,
  elem_id: int,
  sign: float,
  dist: float,
  pos: wp.vec3,
  nrm: wp.vec3,
  eps: float,
) -> tuple[_FlexFeat, wp.vec3]:
  """Reconstructs and classifies a flex witness point into its canonical topological feature."""
  dim = flex_dim[flex_id]
  # check per-element rod_box (set by _flex_rod_box in flex_collision) so capsules keep flex_radius
  is_boxrod = False
  if dim == 1 and flex_rod_is_box[flex_id]:
    is_boxrod = rod_box[worldid, flex_elemadr[flex_id] + elem_id]
  r = 0.0 if is_boxrod else flex_radius[flex_id]
  q = pos + nrm * (sign * (r + 0.5 * dist))

  nvert = dim + 1
  vertadr = flex_vertadr[flex_id]
  edata = flex_elemdataadr[flex_id] + elem_id * nvert
  w = support.flex_elem_weights(
    flex_dim, flex_vertadr, flex_elemdataadr, flex_elem, flexvert_xpos_in, flex_id, elem_id, q, worldid
  )
  s0 = flex_elem[edata]
  s1 = flex_elem[edata + 1] if nvert > 1 else _INF_VERT
  s2 = flex_elem[edata + 2] if nvert > 2 else _INF_VERT
  s3 = flex_elem[edata + 3] if nvert > 3 else _INF_VERT
  sv = _sort_vec4i(s0, s1, s2, s3)

  b0 = w[0] > eps
  b1 = nvert > 1 and w[1] > eps
  b2 = nvert > 2 and w[2] > eps
  b3 = nvert > 3 and w[3] > eps
  cnt = int(b0) + int(b1) + int(b2) + int(b3)
  av = _sort_vec4i(
    s0 if b0 else _INF_VERT,
    s1 if b1 else _INF_VERT,
    s2 if b2 else _INF_VERT,
    s3 if b3 else _INF_VERT,
  )

  out = _FlexFeat()
  out.sv = sv
  out.v = av
  out.length = 0.0
  if cnt == 1:
    if is_boxrod:
      out.kind = _FEAT_BOXROD
      seg = wp.length(flexvert_xpos_in[worldid, vertadr + sv[0]] - flexvert_xpos_in[worldid, vertadr + sv[1]])
      out.length = wp.max(seg, 2.0 * flex_rod_box_size[flex_id][0])
    else:
      out.kind = _FEAT_VERT
  elif cnt == 2 and dim >= 2:
    out.kind = _FEAT_EDGE
    out.length = wp.length(flexvert_xpos_in[worldid, vertadr + av[0]] - flexvert_xpos_in[worldid, vertadr + av[1]])
  elif cnt == 3 and dim == 3:
    out.kind = _FEAT_FACE
    p0 = flexvert_xpos_in[worldid, vertadr + av[0]]
    p1 = flexvert_xpos_in[worldid, vertadr + av[1]]
    p2 = flexvert_xpos_in[worldid, vertadr + av[2]]
    out.length = wp.max(wp.length(p0 - p1), wp.max(wp.length(p1 - p2), wp.length(p2 - p0)))
  else:
    out.kind = _FEAT_INTERIOR
    out.v = sv
  return out, q


@wp.func
def _classify_candidate(
  # Model:
  opt_ccd_tolerance: wp.array[float],
  geom_type: wp.array[int],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_elem: wp.array[int],
  flex_radius: wp.array[float],
  flex_rod_is_box: wp.array[bool],
  flex_rod_box_size: wp.array[wp.vec2],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  rod_box: wp.array2d[bool],
  worldid: int,
  geom_id: int,
  flex_pair: wp.vec2i,
  elem_pair: wp.vec2i,
  vert_pair: wp.vec2i,
  dist: float,
  pos: wp.vec3,
  nrm: wp.vec3,
) -> tuple[bool, _FlexFeat, wp.vec3, _FlexFeat, wp.vec3, wp.vec3, float, bool]:
  """Classifies a narrowphase candidate into canonical flex feature descriptor(s)."""
  f0 = _FlexFeat()
  f1 = _FlexFeat()
  f0.kind = _FEAT_INTERIOR
  f1.kind = _FEAT_INTERIOR
  q0 = wp.vec3(0.0, 0.0, 0.0)
  q1 = wp.vec3(0.0, 0.0, 0.0)
  eps = _ANALYTIC_FLEX_DEDUP_EPS

  if geom_id >= 0:
    if vert_pair[1] >= 0 or elem_pair[1] < 0:
      return True, f0, q0, f1, q1, nrm, eps, True
    fl0 = flex_pair[1]
    if flex_dim[fl0] == 0:
      return True, f0, q0, f1, q1, nrm, eps, True
    gtype = geom_type[geom_id]
    analytic = flex_dim[fl0] <= 2 and (
      gtype == int(GeomType.SPHERE) or gtype == int(GeomType.CAPSULE) or gtype == int(GeomType.BOX)
    )
    if not analytic:
      eps = wp.min(1e-2, 2.0 * wp.sqrt(opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]))
    f0, q0 = _classify_flex_feature(
      flex_dim,
      flex_vertadr,
      flex_elemadr,
      flex_elemdataadr,
      flex_elem,
      flex_radius,
      flex_rod_is_box,
      flex_rod_box_size,
      flexvert_xpos_in,
      rod_box,
      worldid,
      fl0,
      elem_pair[1],
      1.0,
      dist,
      pos,
      nrm,
      eps,
    )
    return f0.kind == _FEAT_INTERIOR, f0, q0, f1, q1, nrm, eps, analytic

  if elem_pair[0] < 0 or elem_pair[1] < 0 or vert_pair[0] >= 0 or vert_pair[1] >= 0:
    return True, f0, q0, f1, q1, nrm, eps, True
  fl0 = flex_pair[0]
  fl1 = flex_pair[1]
  if flex_dim[fl0] == 0 and flex_dim[fl1] == 0:
    return True, f0, q0, f1, q1, nrm, eps, True
  # 0D:*, 1D:{1D,2D,3D}, and 2D:2D use analytic colliders (degenerate CCD fallbacks keep this path)
  analytic = (
    (flex_dim[fl0] == 0 or flex_dim[fl1] == 0)
    or (flex_dim[fl0] == 1 or flex_dim[fl1] == 1)
    or (flex_dim[fl0] == 2 and flex_dim[fl1] == 2)
  )
  if not analytic:
    eps = wp.min(1e-2, 2.0 * wp.sqrt(opt_ccd_tolerance[worldid % opt_ccd_tolerance.shape[0]]))
  f0, q0 = _classify_flex_feature(
    flex_dim,
    flex_vertadr,
    flex_elemadr,
    flex_elemdataadr,
    flex_elem,
    flex_radius,
    flex_rod_is_box,
    flex_rod_box_size,
    flexvert_xpos_in,
    rod_box,
    worldid,
    fl0,
    elem_pair[0],
    -1.0,
    dist,
    pos,
    nrm,
    eps,
  )
  f1, q1 = _classify_flex_feature(
    flex_dim,
    flex_vertadr,
    flex_elemadr,
    flex_elemdataadr,
    flex_elem,
    flex_radius,
    flex_rod_is_box,
    flex_rod_box_size,
    flexvert_xpos_in,
    rod_box,
    worldid,
    fl1,
    elem_pair[1],
    1.0,
    dist,
    pos,
    nrm,
    eps,
  )
  if f0.kind == _FEAT_INTERIOR and f1.kind == _FEAT_INTERIOR:
    return True, f0, q0, f1, q1, nrm, eps, analytic
  if fl1 < fl0 or (fl0 == fl1 and _cmp_feat(f1, f0) < 0):
    return False, f1, q1, f0, q0, -nrm, eps, analytic
  return False, f0, q0, f1, q1, nrm, eps, analytic


@cache_kernel
def _compute_filter_key(has_vert_claim: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    ngeom: int,
    nflex: int,
    opt_ccd_tolerance: wp.array[float],
    geom_type: wp.array[int],
    flex_dim: wp.array[int],
    flex_vertadr: wp.array[int],
    flex_elemadr: wp.array[int],
    flex_elemdataadr: wp.array[int],
    flex_elem: wp.array[int],
    flex_radius: wp.array[float],
    flex_rod_is_box: wp.array[bool],
    flex_rod_box_size: wp.array[wp.vec2],
    # Data in:
    flexvert_xpos_in: wp.array2d[wp.vec3],
    # In:
    rod_box: wp.array2d[bool],
    ncand: wp.array[int],
    cand_dist: wp.array[float],
    cand_pos: wp.array[wp.vec3],
    cand_nrm: wp.array[wp.vec3],
    cand_geom: wp.array[wp.vec2i],
    cand_flex: wp.array[wp.vec2i],
    cand_elem: wp.array[wp.vec2i],
    cand_vert: wp.array[wp.vec2i],
    cand_worldid: wp.array[int],
    vert_claim_win: wp.array[wp.uint64],
    cand_claim_slot: wp.array[int],
    # Out:
    cand_elem_out: wp.array[wp.vec2i],
    key_out: wp.array[wp.int64],
    val_out: wp.array[int],
  ):
    """Computes sort keys packing (worldid, group, is_self) above the canonical feature hash."""
    i = wp.tid()
    if i >= ncand[0]:
      key_out[i] = wp.int64(9223372036854775807)  # sort unused entries to end
      val_out[i] = i
      return

    elem_pair = cand_elem[i]
    if wp.static(has_vert_claim):
      slot = cand_claim_slot[i]
      if slot >= 0:
        elem_pair = wp.vec2i(-1, int(vert_claim_win[slot] & wp.uint64(0x1FFFFF)))
        cand_elem_out[i] = elem_pair

    worldid = cand_worldid[i]
    flex_pair = cand_flex[i]
    geom_id = cand_geom[i][0]
    if geom_id >= 0:
      group = geom_id * nflex + flex_pair[1]
    else:
      group = ngeom * nflex + wp.min(flex_pair[0], flex_pair[1]) * nflex + wp.max(flex_pair[0], flex_pair[1])

    group_id = wp.int64(worldid) * wp.int64(ngeom * nflex + nflex * nflex) + wp.int64(group)
    is_self = int(flex_pair[0] == flex_pair[1]) if geom_id < 0 else 0
    group_key = (group_id << wp.int64(1)) | wp.int64(is_self)

    is_interior, f0, _q0, f1, _q1, _cmp_n, _eps, _analytic = _classify_candidate(
      opt_ccd_tolerance,
      geom_type,
      flex_dim,
      flex_vertadr,
      flex_elemadr,
      flex_elemdataadr,
      flex_elem,
      flex_radius,
      flex_rod_is_box,
      flex_rod_box_size,
      flexvert_xpos_in,
      rod_box,
      worldid,
      geom_id,
      flex_pair,
      elem_pair,
      cand_vert[i],
      cand_dist[i],
      cand_pos[i],
      cand_nrm[i],
    )
    if is_interior:
      low = wp.int64(0x80000000)
    else:
      h = _hash_feat(wp.uint64(0), f0)
      if geom_id < 0:
        h = _hash_feat(h, f1)
      low = wp.int64((h ^ (h >> wp.uint64(31))) & wp.uint64(0x7FFFFFFF))

    key_out[i] = (group_key << wp.int64(32)) | low
    val_out[i] = i

  return kernel


@wp.kernel
def _filter_flex_candidates_sorted(
  # Model:
  opt_ccd_tolerance: wp.array[float],
  geom_type: wp.array[int],
  geom_size: wp.array2d[wp.vec3],
  flex_dim: wp.array[int],
  flex_vertadr: wp.array[int],
  flex_elemadr: wp.array[int],
  flex_elemdataadr: wp.array[int],
  flex_elem: wp.array[int],
  flex_radius: wp.array[float],
  flex_rod_is_box: wp.array[bool],
  flex_rod_box_size: wp.array[wp.vec2],
  # Data in:
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  rod_box: wp.array2d[bool],
  ncand: wp.array[int],
  sort_key: wp.array[wp.int64],
  sort_val: wp.array[int],
  cand_dist: wp.array[float],
  cand_pos: wp.array[wp.vec3],
  cand_nrm: wp.array[wp.vec3],
  cand_geom: wp.array[wp.vec2i],
  cand_flex: wp.array[wp.vec2i],
  cand_elem: wp.array[wp.vec2i],
  cand_vert: wp.array[wp.vec2i],
  cand_worldid: wp.array[int],
  # Out:
  cand_active_out: wp.array[int],
):
  """Deduplicates equivalent shared-feature contacts across equal sort-key runs."""
  si = wp.tid()
  ncand_limit = wp.min(ncand[0], cand_active_out.shape[0])
  if si >= ncand_limit:
    if si < cand_active_out.shape[0]:
      cand_active_out[sort_val[si]] = 0
    return

  i = sort_val[si]
  my_key = sort_key[si]
  # interior contacts, plane vertex contacts, and singleton buckets need no comparison
  if (my_key & wp.int64(0x80000000)) != wp.int64(0):
    cand_active_out[i] = 1
    return
  has_prev = si > 0 and sort_key[si - 1] == my_key
  has_next = si + 1 < ncand_limit and sort_key[si + 1] == my_key
  if not has_prev and not has_next:
    cand_active_out[i] = 1
    return

  worldid = cand_worldid[i]
  geom_id = cand_geom[i][0]
  is_elem_elem = geom_id < 0
  flex_i = cand_flex[i]
  elem_i = cand_elem[i]
  dist_i = cand_dist[i]
  pos_i = cand_pos[i]
  _is_int_i, f0_i, q0_i, f1_i, q1_i, nrm_i, eps, analytic_i = _classify_candidate(
    opt_ccd_tolerance,
    geom_type,
    flex_dim,
    flex_vertadr,
    flex_elemadr,
    flex_elemdataadr,
    flex_elem,
    flex_radius,
    flex_rod_is_box,
    flex_rod_box_size,
    flexvert_xpos_in,
    rod_box,
    worldid,
    geom_id,
    flex_i,
    elem_i,
    cand_vert[i],
    dist_i,
    pos_i,
    cand_nrm[i],
  )

  # find contiguous equal-key run [run_start, run_end)
  run_start = si
  while run_start > 0 and sort_key[run_start - 1] == my_key:
    run_start -= 1
  run_end = si + 1
  while run_end < ncand_limit and sort_key[run_end] == my_key:
    run_end += 1

  # sphere/capsule normals are arbitrary when the centerline coincides with the flex element
  sphere_cap = False
  degen_dist = 0.0
  if not is_elem_elem:
    fl0 = flex_i[1]
    gtype = geom_type[geom_id]
    if (
      analytic_i
      and (gtype == int(GeomType.SPHERE) or gtype == int(GeomType.CAPSULE))
      and not (flex_dim[fl0] == 1 and flex_rod_is_box[fl0])
    ):
      sphere_cap = True
      degen_dist = _MIN_FLEX_DEDUP_POS_TOL - geom_size[worldid % geom_size.shape[0], geom_id][0] - flex_radius[fl0]

  ki = sort.float_key(wp.cast(dist_i, wp.uint32))
  # require aligned normals (n_a' * n_b above threshold; wider only on non-analytic vertices)
  pure_vert = f0_i.kind == _FEAT_VERT and (not is_elem_elem or f1_i.kind == _FEAT_VERT)
  min_cos = _FLEX_DEDUP_VERT_NORMAL_COS if (pure_vert and not analytic_i) else _FLEX_DEDUP_NORMAL_COS
  # single-pass all-pairs dominance is order-invariant (matches C); a dominated entry can still
  # suppress a third neighbor outside the survivor's equivalence cone
  keep = int(1)
  for j in range(run_start, run_end):
    if j == si:
      continue
    oj = sort_val[j]
    flex_j = cand_flex[oj]
    elem_j = cand_elem[oj]
    if not is_elem_elem:
      if elem_j[1] == elem_i[1]:
        continue
    elif (flex_j == flex_i and elem_j == elem_i) or (
      flex_j[0] == flex_i[1] and flex_j[1] == flex_i[0] and elem_j[0] == elem_i[1] and elem_j[1] == elem_i[0]
    ):
      continue
    dist_j = cand_dist[oj]
    kj = sort.float_key(wp.cast(dist_j, wp.uint32))
    if kj > ki:
      continue
    pos_j = cand_pos[oj]
    _is_int_j, f0_j, q0_j, f1_j, q1_j, nrm_j, _eps_j, _analytic_j = _classify_candidate(
      opt_ccd_tolerance,
      geom_type,
      flex_dim,
      flex_vertadr,
      flex_elemadr,
      flex_elemdataadr,
      flex_elem,
      flex_radius,
      flex_rod_is_box,
      flex_rod_box_size,
      flexvert_xpos_in,
      rod_box,
      worldid,
      geom_id,
      flex_j,
      elem_j,
      cand_vert[oj],
      dist_j,
      pos_j,
      cand_nrm[oj],
    )
    if _cmp_feat(f0_i, f0_j) != 0 or (is_elem_elem and _cmp_feat(f1_i, f1_j) != 0):
      continue
    if not (sphere_cap and dist_j <= degen_dist and dist_i <= degen_dist) and wp.dot(nrm_i, nrm_j) <= min_cos:
      continue
    if not _feat_pos_match(f0_i, q0_i, f0_j, q0_j, eps) or (is_elem_elem and not _feat_pos_match(f1_i, q1_i, f1_j, q1_j, eps)):
      continue
    cmp = -1 if kj < ki else _cmp_vec4i(f0_j.sv, f0_i.sv)
    if cmp == 0 and is_elem_elem:
      cmp = _cmp_vec4i(f1_j.sv, f1_i.sv)
    if cmp == 0:
      cmp = _cmp_vec3f(pos_j, pos_i)
    if cmp == 0:
      cmp = _cmp_vec3f(nrm_j, nrm_i)
    if cmp < 0 or (cmp == 0 and oj < i):
      keep = 0
      break

  cand_active_out[i] = keep


@cache_kernel
def _write_filtered_contacts(
  warn_overflow: int,
  enable_ipc: bool,
  has_cylinder_geom: bool,
  has_ellipsoid_geom: bool,
):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    opt_fricmix: int,
    opt_solmix: int,
    body_weldid: wp.array[int],
    geom_type: wp.array[int],
    geom_condim: wp.array[int],
    geom_bodyid: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_priority: wp.array[int],
    geom_solref: wp.array2d[wp.vec2],
    geom_solimp: wp.array2d[vec5],
    geom_size: wp.array2d[wp.vec3],
    geom_friction: wp.array2d[wp.vec3],
    geom_margin: wp.array2d[float],
    geom_gap: wp.array2d[float],
    geom_adhesion: wp.array2d[float],
    flex_condim: wp.array[int],
    flex_priority: wp.array[int],
    flex_solref: wp.array[wp.vec2],
    flex_solimp: wp.array[vec5],
    flex_friction: wp.array[wp.vec3],
    flex_margin: wp.array[float],
    flex_gap: wp.array[float],
    flex_adhesion: wp.array[float],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_radius: wp.array[float],
    flex_bvhadr: wp.array[int],
    # Data in:
    geom_xpos_in: wp.array2d[wp.vec3],
    geom_xquat_in: wp.array2d[wp.quat],
    naconmax_in: int,
    # In:
    ncand: wp.array[int],
    cand_dist: wp.array[float],
    cand_pos: wp.array[wp.vec3],
    cand_nrm: wp.array[wp.vec3],
    cand_geom: wp.array[wp.vec2i],
    cand_flex: wp.array[wp.vec2i],
    cand_elem: wp.array[wp.vec2i],
    cand_vert: wp.array[wp.vec2i],
    cand_worldid: wp.array[int],
    cand_active: wp.array[int],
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
    contact_flex_out: wp.array[wp.vec2i],
    contact_elem_out: wp.array[wp.vec2i],
    contact_vert_out: wp.array[wp.vec2i],
    contact_efc_address_out: wp.array2d[int],
    contact_worldid_out: wp.array[int],
    contact_type_out: wp.array[int],
    contact_geomcollisionid_out: wp.array[int],
    contact_adhesion_out: wp.array[float],
    nacon_out: wp.array[int],
    overflow_out: wp.array[int],
  ):
    i = wp.tid()
    if i >= ncand[0]:
      return

    if cand_active[i] == 0:
      return

    geomid = cand_geom[i][0]
    worldid = cand_worldid[i]

    if wp.static(enable_ipc):
      if geomid >= 0:
        if ipc_owns_flex_geom(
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
          cand_flex[i][1],
          geomid,
        ):
          return
      elif ipc_owns_flex_flex(
        opt_enableflags,
        flex_ipc,
        flex_dim,
        flex_interp,
        flex_shellnum,
        flex_bvhadr,
        cand_flex[i][0],
        cand_flex[i][1],
      ):
        return

    condim = int(0)
    margin = float(0.0)
    gap = float(0.0)
    adhesion = float(0.0)
    solref = wp.vec2(0.0, 0.0)
    solimp = vec5(0.0, 0.0, 0.0, 0.0, 0.0)
    friction = vec5(0.0, 0.0, 0.0, 0.0, 0.0)

    if geomid >= 0:
      flexid = cand_flex[i][1]
      geom_margin_val = geom_margin[worldid % geom_margin.shape[0], geomid]
      tri_margin = flex_margin[flexid]
      margin = geom_margin_val + tri_margin
      geom_prio = geom_priority[geomid]
      flex_prio = flex_priority[flexid]

      condim, gap, solref, solimp, friction, adhesion = _mix_flex_contact_params(
        opt_fricmix,
        opt_solmix,
        geom_condim[geomid],
        geom_prio,
        geom_solref[worldid % geom_solref.shape[0], geomid],
        geom_solimp[worldid % geom_solimp.shape[0], geomid],
        geom_friction[worldid % geom_friction.shape[0], geomid],
        geom_gap[worldid % geom_gap.shape[0], geomid],
        geom_adhesion[worldid % geom_adhesion.shape[0], geomid],
        flex_condim[flexid],
        flex_prio,
        flex_solref[flexid],
        flex_solimp[flexid],
        flex_friction[flexid],
        flex_gap[flexid],
        _flex_contact_adhesion(flex_adhesion, flex_dim, flex_radius, flexid),
      )
    else:
      flex1 = cand_flex[i][0]
      flex2 = cand_flex[i][1]
      is_self = flex1 == flex2
      if is_self and flex_dim[flex1] != 0:
        margin = float(0.0)
        gap1 = float(0.0)
        gap2 = float(0.0)
      else:
        margin = flex_margin[flex1] + flex_margin[flex2]
        gap1 = flex_gap[flex1]
        gap2 = flex_gap[flex2]
      mixed_condim, gap, solref, solimp, friction, adhesion = _mix_flex_contact_params(
        opt_fricmix,
        opt_solmix,
        flex_condim[flex1],
        flex_priority[flex1],
        flex_solref[flex1],
        flex_solimp[flex1],
        flex_friction[flex1],
        gap1,
        _flex_contact_adhesion(flex_adhesion, flex_dim, flex_radius, flex1),
        flex_condim[flex2],
        flex_priority[flex2],
        flex_solref[flex2],
        flex_solimp[flex2],
        flex_friction[flex2],
        gap2,
        _flex_contact_adhesion(flex_adhesion, flex_dim, flex_radius, flex2),
      )

      if cand_vert[i][0] >= 0 and flex_dim[flex1] == 3:
        condim = 1
      else:
        condim = mixed_condim

    # contacts beyond the margin are inactive, see mj_collision
    dist = cand_dist[i]
    if dist >= margin + gap:
      return

    # in-gap adhesive contacts have no surface contact and reduce to normal-only (mj_setContact)
    if adhesion != 0.0 and dist >= margin:
      condim = 1

    id_ = wp.atomic_add(nacon_out, 0, 1)  # kernel_analyzer: ignore[atomic]
    if id_ >= naconmax_in:
      if wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)):
        wp.printf(
          "flex contact overflow - please increase naconmax beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
          naconmax_in,
        )
      wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.NARROWPHASE))
      return

    contact_dist_out[id_] = dist
    contact_pos_out[id_] = cand_pos[i]
    nrm = cand_nrm[i]
    if wp.static(has_cylinder_geom or has_ellipsoid_geom):
      if geomid >= 0 and flex_dim[cand_flex[i][1]] == 2:
        gtype = geom_type[geomid]
        if (wp.static(has_cylinder_geom) and gtype == int(GeomType.CYLINDER)) or (
          wp.static(has_ellipsoid_geom) and gtype == int(GeomType.ELLIPSOID)
        ):
          gpos = geom_xpos_in[worldid, geomid]
          grot = quat_to_mat(geom_xquat_in[worldid, geomid])
          gsize = geom_size[worldid % geom_size.shape[0], geomid]
          if wp.static(has_cylinder_geom) and gtype == int(GeomType.CYLINDER):
            nrm = _fix_cylinder_normal(gpos, grot, gsize, cand_pos[i], nrm)
          elif wp.static(has_ellipsoid_geom):
            nrm = _fix_ellipsoid_normal(gpos, grot, gsize, cand_pos[i], nrm)
    contact_frame_out[id_] = make_frame(nrm)
    contact_includemargin_out[id_] = margin
    contact_friction_out[id_] = friction
    contact_solref_out[id_] = solref
    contact_solreffriction_out[id_] = solref
    contact_solimp_out[id_] = solimp
    contact_dim_out[id_] = condim
    contact_geom_out[id_] = cand_geom[i]
    contact_flex_out[id_] = cand_flex[i]
    contact_elem_out[id_] = cand_elem[i]
    contact_vert_out[id_] = cand_vert[i]
    contact_worldid_out[id_] = cand_worldid[i]
    # clear the rows of whatever contact last used this slot (constraint construction writes only
    # this contact's dims, and the Jacobian kernels skip -1 entries)
    for k in range(contact_efc_address_out.shape[1]):
      contact_efc_address_out[id_, k] = -1
    contact_type_out[id_] = int(ContactType.CONSTRAINT)
    contact_geomcollisionid_out[id_] = 0
    contact_adhesion_out[id_] = adhesion

  return kernel


@wp.kernel
def _find_fps_groups(
  # In:
  ncand: wp.array[int],
  sort_key: wp.array[wp.int64],
  sort_val: wp.array[int],
  cand_active: wp.array[int],
  # Out:
  cand_active_sorted_out: wp.array[int],
  flex_group_bounds_out: wp.array[wp.vec2i],
  flex_num_groups_out: wp.array[int],
):
  """Populates sorted active flags and bounds for groups exceeding MJ_MAXCONPAIR."""
  si = wp.tid()
  ncand_limit = wp.min(ncand[0], cand_active_sorted_out.shape[0])
  if si >= ncand_limit:
    return

  cand_active_sorted_out[si] = cand_active[sort_val[si]]

  if ncand_limit <= MJ_MAXCONPAIR:
    return

  my_group = sort_key[si] >> wp.int64(32)
  if si > 0 and (sort_key[si - 1] >> wp.int64(32)) == my_group:
    return

  # Skip groups that already fit within MJ_MAXCONPAIR.
  if si + MJ_MAXCONPAIR >= ncand_limit or (sort_key[si + MJ_MAXCONPAIR] >> wp.int64(32)) != my_group:
    return

  # Binary search for the exclusive end of this candidate group.
  lo = si + MJ_MAXCONPAIR + 1
  hi = ncand_limit
  while lo < hi:
    mid = (lo + hi) >> 1
    if (sort_key[mid] >> wp.int64(32)) == my_group:
      lo = mid + 1
    else:
      hi = mid

  g = wp.atomic_add(flex_num_groups_out, 0, 1)  # kernel_analyzer: ignore[atomic]
  if g < flex_group_bounds_out.shape[0]:
    flex_group_bounds_out[g] = wp.vec2i(si, lo)


@wp.func
def _tie_break_fps(
  # In:
  curr_idx: int,
  sel_idx: int,
  cand_elem: wp.array[wp.vec2i],
  cand_vert: wp.array[wp.vec2i],
):
  if sel_idx < 0:
    return True

  elem_curr = cand_elem[curr_idx]
  elem_sel = cand_elem[sel_idx]
  if elem_curr[0] != elem_sel[0]:
    return elem_curr[0] < elem_sel[0]
  if elem_curr[1] != elem_sel[1]:
    return elem_curr[1] < elem_sel[1]

  vert_curr = cand_vert[curr_idx]
  vert_sel = cand_vert[sel_idx]
  if vert_curr[0] != vert_sel[0]:
    return vert_curr[0] < vert_sel[0]
  if vert_curr[1] != vert_sel[1]:
    return vert_curr[1] < vert_sel[1]
  return curr_idx < sel_idx


@wp.func
def _tie_break_fps_canonical(
  # In:
  curr_idx: int,
  sel_idx: int,
  cand_pos: wp.array[wp.vec3],
  cand_nrm: wp.array[wp.vec3],
  cand_flex: wp.array[wp.vec2i],
  cand_elem: wp.array[wp.vec2i],
  cand_vert: wp.array[wp.vec2i],
) -> bool:
  if sel_idx < 0:
    return True
  c = _cmp_vec2i(cand_flex[curr_idx], cand_flex[sel_idx])
  if c != 0:
    return c < 0
  c = _cmp_vec2i(cand_elem[curr_idx], cand_elem[sel_idx])
  if c != 0:
    return c < 0
  c = _cmp_vec2i(cand_vert[curr_idx], cand_vert[sel_idx])
  if c != 0:
    return c < 0
  c = _cmp_vec3f(cand_pos[curr_idx], cand_pos[sel_idx])
  if c != 0:
    return c < 0
  c = _cmp_vec3f(cand_nrm[curr_idx], cand_nrm[sel_idx])
  if c != 0:
    return c < 0
  return curr_idx < sel_idx


_fps_vecf = wp.types.vector(length=_FPS_SLOTS, dtype=float)
_fps_veci = wp.types.vector(length=_FPS_SLOTS, dtype=int)


@wp.struct
class _FpsPick:
  dist: float
  cidx: int
  elem: wp.vec2i
  vert: wp.vec2i


@wp.struct
class _FpsPickCanonical:
  dist: float
  cidx: int
  flex: wp.vec2i
  elem: wp.vec2i
  vert: wp.vec2i
  pos: wp.vec3
  nrm: wp.vec3


@wp.func
def _fps_pick(dist: float, cidx: int, cand_elem: wp.array[wp.vec2i], cand_vert: wp.array[wp.vec2i]) -> _FpsPick:
  pick = _FpsPick()
  pick.dist = dist
  pick.cidx = cidx
  if cidx >= 0:
    pick.elem = cand_elem[cidx]
    pick.vert = cand_vert[cidx]
  return pick


@wp.func
def _fps_pick_canonical(
  # In:
  dist: float,
  cidx: int,
  cand_pos: wp.array[wp.vec3],
  cand_nrm: wp.array[wp.vec3],
  cand_flex: wp.array[wp.vec2i],
  cand_elem: wp.array[wp.vec2i],
  cand_vert: wp.array[wp.vec2i],
) -> _FpsPickCanonical:
  pick = _FpsPickCanonical()
  pick.dist = dist
  pick.cidx = cidx
  if cidx >= 0:
    pick.flex = cand_flex[cidx]
    pick.elem = cand_elem[cidx]
    pick.vert = cand_vert[cidx]
    pick.pos = cand_pos[cidx]
    pick.nrm = cand_nrm[cidx]
  return pick


@wp.func
def _fps_pick_max(a: _FpsPick, b: _FpsPick) -> _FpsPick:
  """Returns the pick with the larger distance, breaking exact ties like _tie_break_fps."""
  if b.cidx < 0:
    return a
  if a.cidx < 0:
    return b
  if a.dist > b.dist:
    return a
  if b.dist > a.dist:
    return b
  if a.elem[0] != b.elem[0]:
    if a.elem[0] < b.elem[0]:
      return a
    return b
  if a.elem[1] != b.elem[1]:
    if a.elem[1] < b.elem[1]:
      return a
    return b
  if a.vert[0] != b.vert[0]:
    if a.vert[0] < b.vert[0]:
      return a
    return b
  if a.vert[1] != b.vert[1]:
    if a.vert[1] < b.vert[1]:
      return a
    return b
  if a.cidx < b.cidx:
    return a
  return b


@wp.func
def _fps_pick_max_canonical(a: _FpsPickCanonical, b: _FpsPickCanonical) -> _FpsPickCanonical:
  """Returns the pick with the larger distance, breaking ties like _tie_break_fps_canonical."""
  if b.cidx < 0:
    return a
  if a.cidx < 0:
    return b
  if a.dist > b.dist:
    return a
  if b.dist > a.dist:
    return b
  c = _cmp_vec2i(a.flex, b.flex)
  if c != 0:
    return a if c < 0 else b
  c = _cmp_vec2i(a.elem, b.elem)
  if c != 0:
    return a if c < 0 else b
  c = _cmp_vec2i(a.vert, b.vert)
  if c != 0:
    return a if c < 0 else b
  c = _cmp_vec3f(a.pos, b.pos)
  if c != 0:
    return a if c < 0 else b
  c = _cmp_vec3f(a.nrm, b.nrm)
  if c != 0:
    return a if c < 0 else b
  return a if a.cidx < b.cidx else b


@wp.func
def _flex_reducible(
  # Model:
  flex_interp: wp.array[int],
  flex_rigid: wp.array[bool],
  # In:
  f: int,
) -> bool:
  """Returns whether flex f has few DOFs (rigid or interpolated), matching C flexReducible."""
  return flex_rigid[f] or flex_interp[f] != 0


@cache_kernel
def _parallel_fps(canonical_ties: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    flex_interp: wp.array[int],
    flex_rigid: wp.array[bool],
    # In:
    flex_group_bounds_in: wp.array[wp.vec2i],
    flex_num_groups_in: wp.array[int],
    ncand: wp.array[int],
    cand_active_sorted: wp.array[int],
    sort_val: wp.array[int],
    cand_dist: wp.array[float],
    cand_pos: wp.array[wp.vec3],
    cand_nrm: wp.array[wp.vec3],
    cand_geom: wp.array[wp.vec2i],
    cand_flex: wp.array[wp.vec2i],
    cand_elem: wp.array[wp.vec2i],
    cand_vert: wp.array[wp.vec2i],
    # Out:
    fps_min_dist_out: wp.array[float],
    cand_active_out: wp.array[int],
  ):
    """Runs all FPS rounds for one candidate group per block.

    The first _FPS_SLOTS candidates per thread keep their position and min distance in
    registers; the rest fall back to global memory. Selected candidates are marked with
    a negative min distance.
    """
    g, tid = wp.tid()
    if g >= flex_num_groups_in[0] or ncand[0] <= MJ_MAXCONPAIR:
      return

    bounds = flex_group_bounds_in[g]
    g_start = bounds[0]
    g_end = bounds[1]

    # skip FPS capping unless the flex (or both flexes for flex-flex) is reducible
    # (matches C flexReducible)
    first_cand = sort_val[g_start]
    f1 = cand_flex[first_cand][1]
    if cand_geom[first_cand][0] >= 0:
      if not _flex_reducible(flex_interp, flex_rigid, f1):
        return
    else:
      f0 = cand_flex[first_cand][0]
      if not (_flex_reducible(flex_interp, flex_rigid, f0) and _flex_reducible(flex_interp, flex_rigid, f1)):
        return

    nthread = wp.block_dim()

    # load candidates and find the seed (smallest contact distance)
    slot_cidx = _fps_veci(-1)
    slot_md = _fps_vecf(wp.inf)
    slot_x = _fps_vecf(0.0)
    slot_y = _fps_vecf(0.0)
    slot_z = _fps_vecf(0.0)
    local_active = int(0)
    min_d = float(1e10)
    seed = int(-1)
    for j in range(wp.static(_FPS_SLOTS)):
      si = g_start + tid + j * nthread
      if si < g_end:
        if cand_active_sorted[si] == 1:
          c_idx = sort_val[si]
          slot_cidx[j] = c_idx
          p = cand_pos[c_idx]
          slot_x[j] = p[0]
          slot_y[j] = p[1]
          slot_z[j] = p[2]
          local_active += 1
          d_val = cand_dist[c_idx]
          if d_val < min_d:
            min_d = d_val
            seed = c_idx
          elif d_val == min_d:
            if wp.static(canonical_ties):
              if _tie_break_fps_canonical(c_idx, seed, cand_pos, cand_nrm, cand_flex, cand_elem, cand_vert):
                seed = c_idx
            elif _tie_break_fps(c_idx, seed, cand_elem, cand_vert):
              seed = c_idx

    overflow_start = g_start + tid + wp.static(_FPS_SLOTS) * nthread
    for si in range(overflow_start, g_end, nthread):
      if cand_active_sorted[si] == 1:
        c_idx = sort_val[si]
        fps_min_dist_out[c_idx] = wp.inf
        local_active += 1
        d_val = cand_dist[c_idx]
        if d_val < min_d:
          min_d = d_val
          seed = c_idx
        elif d_val == min_d:
          if wp.static(canonical_ties):
            if _tie_break_fps_canonical(c_idx, seed, cand_pos, cand_nrm, cand_flex, cand_elem, cand_vert):
              seed = c_idx
          elif _tie_break_fps(c_idx, seed, cand_elem, cand_vert):
            seed = c_idx

    if wp.tile_sum(wp.tile(local_active))[0] <= MJ_MAXCONPAIR:
      return

    # negating the distance turns the min search into a max with the same tie-break
    if wp.static(canonical_ties):
      sel = wp.tile_reduce(
        _fps_pick_max_canonical,
        wp.tile(_fps_pick_canonical(-min_d, seed, cand_pos, cand_nrm, cand_flex, cand_elem, cand_vert)),
      )[0].cidx
    else:
      sel = wp.tile_reduce(_fps_pick_max, wp.tile(_fps_pick(-min_d, seed, cand_elem, cand_vert)))[0].cidx

    for _ in range(MJ_MAXCONPAIR - 1):
      sel_p = cand_pos[sel]
      max_d = float(-1e10)
      best = int(-1)
      for j in range(wp.static(_FPS_SLOTS)):
        c_idx = slot_cidx[j]
        if c_idx >= 0:
          md = slot_md[j]
          if c_idx == sel:
            slot_md[j] = -1.0
          elif md > 0.0:
            md = wp.min(md, wp.length(wp.vec3(slot_x[j], slot_y[j], slot_z[j]) - sel_p))
            slot_md[j] = md
            if md > max_d:
              max_d = md
              best = c_idx
            elif md == max_d:
              if wp.static(canonical_ties):
                if _tie_break_fps_canonical(c_idx, best, cand_pos, cand_nrm, cand_flex, cand_elem, cand_vert):
                  best = c_idx
              elif _tie_break_fps(c_idx, best, cand_elem, cand_vert):
                best = c_idx

      for si in range(overflow_start, g_end, nthread):
        if cand_active_sorted[si] == 1:
          c_idx = sort_val[si]
          if c_idx == sel:
            fps_min_dist_out[c_idx] = -1.0
          else:
            md = fps_min_dist_out[c_idx]
            if md > 0.0:
              d = wp.length(cand_pos[c_idx] - sel_p)
              if d < md:
                md = d
                fps_min_dist_out[c_idx] = md
              if md > max_d:
                max_d = md
                best = c_idx
              elif md == max_d:
                if wp.static(canonical_ties):
                  if _tie_break_fps_canonical(c_idx, best, cand_pos, cand_nrm, cand_flex, cand_elem, cand_vert):
                    best = c_idx
                elif _tie_break_fps(c_idx, best, cand_elem, cand_vert):
                  best = c_idx

      if wp.static(canonical_ties):
        pick = wp.tile_reduce(
          _fps_pick_max_canonical,
          wp.tile(_fps_pick_canonical(max_d, best, cand_pos, cand_nrm, cand_flex, cand_elem, cand_vert)),
        )[0]
      else:
        pick = wp.tile_reduce(_fps_pick_max, wp.tile(_fps_pick(max_d, best, cand_elem, cand_vert)))[0]
      if pick.cidx < 0 or pick.dist <= 0.0:
        sel = -1
        break
      sel = pick.cidx

    for j in range(wp.static(_FPS_SLOTS)):
      c_idx = slot_cidx[j]
      if c_idx >= 0:
        cand_active_out[c_idx] = wp.where(slot_md[j] < 0.0 or c_idx == sel, 1, 0)

    for si in range(overflow_start, g_end, nthread):
      if cand_active_sorted[si] == 1:
        c_idx = sort_val[si]
        cand_active_out[c_idx] = wp.where(fps_min_dist_out[c_idx] < 0.0 or c_idx == sel, 1, 0)

  return kernel


def flex_broadphase_aabb(m: Model, d: Data):
  """Precompute dynamic flex object bounding boxes."""
  wp.launch(
    _flex_broadphase_bounds,
    dim=(d.nworld, m.nflex),
    inputs=[
      m.flex_margin,
      m.flex_gap,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_radius,
      m.flex_rod_is_box,
      m.flex_rod_box_size,
      d.flexvert_xpos,
    ],
    outputs=[
      d.flex_aabb_min,
      d.flex_aabb_max,
    ],
    block_dim=m.block_dim.flex_broadphase_bounds,
  )


_GRID_BLOCKS = 16  # (blocks of _GRID_BLOCK_DIM per SM: fewer, a tail of uneven indices; more, memory)
_GRID_BLOCK_DIM = 256


def _flex_threads(d: Data) -> int:
  """Returns the thread count of the flex kernels when they stride over their indices.

  A thread takes the indices congruent to its own modulo the thread count, one after another:
  a scratch row per thread suffices.
  """
  device = d.nacon.device
  return d.naccdmax if device.is_cpu else _GRID_BLOCKS * _GRID_BLOCK_DIM * device.sm_count


def _flex_grid(nthread: int) -> tuple[int, int]:
  """Returns block_dim and max_blocks of a launch of nthread threads."""
  block_dim = min(_GRID_BLOCK_DIM, nthread)
  return block_dim, nthread // block_dim


def _has_non_ipc_flex(m: Model) -> bool:
  """Returns True if any flex requires native (non-IPC) collision detection."""
  if m.opt.enableflags & EnableBit.IPC:
    return bool(m.has_non_ipc_global_flex)
  return bool(m.has_non_ipc_flex)


def _has_flex_geom_contact(m: Model) -> bool:
  """Returns True if any non-IPC-owned geom-flex pair can collide."""
  if m.opt.enableflags & EnableBit.IPC:
    return bool(m.has_flex_geom_contact_ipc)
  return bool(m.has_flex_geom_contact)


def _has_flex_elem_geom_contact(m: Model) -> bool:
  """Returns True if any non-IPC-owned element-colliding geom-flex pair can collide."""
  if m.opt.enableflags & EnableBit.IPC:
    return bool(m.has_flex_elem_geom_contact_ipc)
  return bool(m.has_flex_elem_geom_contact)


def _has_flex_selfcollide(m: Model) -> bool:
  """Returns True if any non-IPC flex has self-collision enabled."""
  if m.opt.enableflags & EnableBit.IPC:
    return bool(m.has_flex_selfcollide_ipc)
  return bool(m.has_flex_selfcollide_native)


def _has_flex_flex_contact(m: Model) -> bool:
  """Returns True if any non-IPC-owned distinct flex-flex pair can collide."""
  if m.opt.enableflags & EnableBit.IPC:
    return bool(m.has_flex_flex_contact_ipc)
  return bool(m.has_flex_flex_contact)


def _has_flex_elem_geom_3d(m: Model) -> bool:
  """Returns True if native element-geom narrowphase can touch a 3D flex."""
  if m.opt.enableflags & EnableBit.IPC:
    return bool(m.has_flex_elem_geom_3d_ipc)
  if m.has_flex_ipc:
    return bool(m.has_flex_elem_geom_3d)
  return bool(m.has_3d_flex)


def _allocate_flex_workspace(m: Model, d: Data) -> FlexWorkspace:
  epa_iterations = m.opt.ccd_iterations
  has_elem_geom = m.flex_geom_id.size > 0 and _has_flex_elem_geom_contact(m)
  has_bvh_collide = _has_flex_selfcollide(m) or (m.has_flex_flex_collide and _has_flex_flex_contact(m))
  # cylinder : triangle uses the general convex collider (MuJoCo C mjc_ConvexElem)
  cylinder_elem = m.has_cylinder_geom and m.has_2d_flex
  needs_nccd = has_elem_geom and (
    m.nmesh > 0 or m.has_ellipsoid_geom or cylinder_elem or m.has_1d_flex or _has_flex_elem_geom_3d(m)
  )
  has_epa = needs_nccd or has_bvh_collide
  # a row per thread of the kernels running EPA, if they have fewer threads than candidates
  nthread = _flex_threads(d) if has_epa and _flex_threads(d) < d.naccdmax else 0
  capacity = nthread or (d.naccdmax if has_epa else 1)
  nccd = wp.empty(1, dtype=int) if needs_nccd else None

  # only 1D box rods need per-element rod box buffers
  rod_shape = (d.nworld, m.nflexelem) if ((has_elem_geom or has_bvh_collide) and m.has_flex_rod_box) else (1, 1)

  has_geom_fps = m.has_reducible_flex and _has_flex_geom_contact(m)
  has_sap_fps = m.has_reducible_flex_pair
  has_fps = has_geom_fps or has_sap_fps
  if has_fps:
    nmax_geom_groups = d.nworld * m.ngeom * m.nflex if has_geom_fps else 0
    nmax_sap_groups = d.nworld * m.nflex * m.nflex if has_sap_fps else 0
    # Only groups with > MJ_MAXCONPAIR candidates enter FPS, bounding max active groups.
    nmax_groups = max(1, min(d.naconmax // (MJ_MAXCONPAIR + 1), max(nmax_geom_groups, nmax_sap_groups)))
    cand_active_sorted = wp.empty(d.naconmax, dtype=int)
    flex_group_bounds = wp.empty(nmax_groups, dtype=wp.vec2i)
    flex_fps_min_dist = wp.empty(d.naconmax, dtype=float)
    flex_num_groups = wp.zeros(1, dtype=int)
  else:
    cand_active_sorted = None
    flex_group_bounds = None
    flex_fps_min_dist = None
    flex_num_groups = None

  # Pre-allocate 2D vertex-claim, BVH, and sleep scratch so incremental passes stay capture-safe.
  use_vert_claim = bool(
    has_elem_geom and m.has_2d_flex and not (m.flex_geom_id.size == 1 and (m.has_cylinder_geom or m.has_ellipsoid_geom))
  )
  if use_vert_claim:
    claim_size = 1 << max(4, (2 * max(1, d.naconmax) - 1).bit_length())
    claim_mask = claim_size - 1
    vert_claim_key = wp.empty(claim_size, dtype=wp.uint64)
    vert_claim_win = wp.empty(claim_size, dtype=wp.uint64)
    cand_claim_slot = wp.empty(d.naconmax, dtype=int)
  else:
    claim_mask = 0
    vert_claim_key = wp.empty(1, dtype=wp.uint64) if has_elem_geom else None
    vert_claim_win = wp.empty(1, dtype=wp.uint64)
    cand_claim_slot = wp.empty(1, dtype=int)

  if has_bvh_collide and m.nbvhdynamic > 0 and _has_non_ipc_flex(m):
    bvh_lower = wp.empty((d.nworld, m.nbvhdynamic), dtype=wp.vec3)
    bvh_upper = wp.empty((d.nworld, m.nbvhdynamic), dtype=wp.vec3)
    workspace_verts = wp.empty((nthread or d.naconmax) * 8, dtype=wp.vec3)
  else:
    bvh_lower = None
    bvh_upper = None
    workspace_verts = None

  bodyflex_awake = wp.empty((d.nworld, m.nbody + m.nflex), dtype=int) if (m.opt.enableflags & EnableBit.SLEEP) else None

  return FlexWorkspace(
    dist=wp.empty(d.naconmax, dtype=float),
    pos=wp.empty(d.naconmax, dtype=wp.vec3),
    nrm=wp.empty(d.naconmax, dtype=wp.vec3),
    geom=wp.empty(d.naconmax, dtype=wp.vec2i),
    flex=wp.empty(d.naconmax, dtype=wp.vec2i),
    elem=wp.empty(d.naconmax, dtype=wp.vec2i),
    vert=wp.empty(d.naconmax, dtype=wp.vec2i),
    worldid=wp.empty(d.naconmax, dtype=int),
    ncand=wp.zeros(1, dtype=int),
    filter_key=wp.empty(d.naconmax * 2, dtype=wp.int64),
    filter_val=wp.empty(d.naconmax * 2, dtype=int),
    cand_active=wp.empty(d.naconmax, dtype=int),
    cand_active_sorted=cand_active_sorted,
    flex_group_bounds=flex_group_bounds,
    flex_fps_min_dist=flex_fps_min_dist,
    flex_num_groups=flex_num_groups,
    rod_box=wp.zeros(rod_shape, dtype=bool),
    rod_box_pos=wp.empty(rod_shape, dtype=wp.vec3),
    rod_box_mat=wp.empty(rod_shape, dtype=wp.mat33),
    rod_box_size=wp.empty(rod_shape, dtype=wp.vec3),
    epa_vert=wp.empty(shape=(capacity, 10 + 2 * epa_iterations), dtype=wp.vec3),
    epa_vert_index=wp.empty(shape=(capacity, 10 + 2 * epa_iterations), dtype=int),
    epa_face=wp.empty(shape=(capacity, 6 + MJ_MAX_EPAFACES * epa_iterations), dtype=int),
    epa_pr=wp.empty(shape=(capacity, 6 + MJ_MAX_EPAFACES * epa_iterations), dtype=wp.vec3),
    epa_norm2=wp.empty(shape=(capacity, 6 + MJ_MAX_EPAFACES * epa_iterations), dtype=float),
    epa_horizon=wp.empty(shape=(capacity, MJ_MAX_EPAHORIZON), dtype=int),
    nccd=nccd,
    nthread=nthread,
    vert_claim_key=vert_claim_key,
    vert_claim_win=vert_claim_win,
    cand_claim_slot=cand_claim_slot,
    claim_mask=claim_mask,
    bvh_lower=bvh_lower,
    bvh_upper=bvh_upper,
    workspace_verts=workspace_verts,
    bodyflex_awake=bodyflex_awake,
  )


def prepare_flex_context(m: Model, d: Data, ctx: CollisionContext):
  """Allocates flex collision scratch buffers on ctx for reuse across sleeping passes."""
  if m.nflex == 0 or m.nflexelem == 0:
    return
  if not (_has_flex_geom_contact(m) or _has_flex_selfcollide(m) or _has_flex_flex_contact(m)):
    return
  ctx.flex_ws = _allocate_flex_workspace(m, d)


def _run_filter_flex_fps(m: Model, ws: FlexWorkspace, canonical_ties: bool):
  """Applies Far Point Sampling to limit contact points per group to MJ_MAXCONPAIR in parallel."""
  wp.launch_tiled(
    _parallel_fps(canonical_ties),
    dim=ws.flex_group_bounds.shape[0],
    inputs=[
      m.flex_interp,
      m.flex_rigid,
      ws.flex_group_bounds,
      ws.flex_num_groups,
      ws.ncand,
      ws.cand_active_sorted,
      ws.filter_val,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
    ],
    outputs=[
      ws.flex_fps_min_dist,
      ws.cand_active,
    ],
    block_dim=m.block_dim.flex_fps,
  )


def _filter_and_write_contacts_body(
  m: Model,
  d: Data,
  ws: FlexWorkspace,
  enable_fps: bool,
  has_vert_claim: bool,
  claim_win: wp.array,
  claim_slot: wp.array,
):
  """Deduplicates candidates, optionally applies FPS filtering, and writes contacts to d.contact."""
  wp.launch(
    _compute_filter_key(has_vert_claim),
    dim=d.naconmax,
    inputs=[
      m.ngeom,
      m.nflex,
      m.opt.ccd_tolerance,
      m.geom_type,
      m.flex_dim,
      m.flex_vertadr,
      m.flex_elemadr,
      m.flex_elemdataadr,
      m.flex_elem,
      m.flex_radius,
      m.flex_rod_is_box,
      m.flex_rod_box_size,
      d.flexvert_xpos,
      ws.rod_box,
      ws.ncand,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
      ws.worldid,
      claim_win,
      claim_slot,
    ],
    outputs=[
      ws.elem,
      ws.filter_key,
      ws.filter_val,
    ],
  )

  wp.utils.radix_sort_pairs(ws.filter_key, ws.filter_val, d.naconmax)

  enable_ipc = bool(m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc
  canonical_ties = bool(m.opt.deterministic & DeterminismType.CONTACTS)
  wp.launch(
    _filter_flex_candidates_sorted,
    dim=d.naconmax,
    inputs=[
      m.opt.ccd_tolerance,
      m.geom_type,
      m.geom_size,
      m.flex_dim,
      m.flex_vertadr,
      m.flex_elemadr,
      m.flex_elemdataadr,
      m.flex_elem,
      m.flex_radius,
      m.flex_rod_is_box,
      m.flex_rod_box_size,
      d.flexvert_xpos,
      ws.rod_box,
      ws.ncand,
      ws.filter_key,
      ws.filter_val,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
      ws.worldid,
    ],
    outputs=[ws.cand_active],
  )

  if enable_fps:
    wp.launch(
      _find_fps_groups,
      dim=d.naconmax,
      inputs=[
        ws.ncand,
        ws.filter_key,
        ws.filter_val,
        ws.cand_active,
      ],
      outputs=[
        ws.cand_active_sorted,
        ws.flex_group_bounds,
        ws.flex_num_groups,
      ],
    )

    if _can_capture_if(m, ws.flex_num_groups):
      wp.capture_if(
        ws.flex_num_groups,
        on_true=_run_filter_flex_fps,
        m=m,
        ws=ws,
        canonical_ties=canonical_ties,
      )
    else:
      _run_filter_flex_fps(m, ws, canonical_ties)

  wp.launch(
    _write_filtered_contacts(int(m.opt.warn_overflow), enable_ipc, bool(m.has_cylinder_geom), bool(m.has_ellipsoid_geom)),
    dim=d.naconmax,
    inputs=[
      m.opt.enableflags,
      m.opt.fricmix,
      m.opt.solmix,
      m.body_weldid,
      m.geom_type,
      m.geom_condim,
      m.geom_bodyid,
      m.geom_dataid,
      m.geom_priority,
      m.geom_solref,
      m.geom_solimp,
      m.geom_size,
      m.geom_friction,
      m.geom_margin,
      m.geom_gap,
      m.geom_adhesion,
      m.flex_condim,
      m.flex_priority,
      m.flex_solref,
      m.flex_solimp,
      m.flex_friction,
      m.flex_margin,
      m.flex_gap,
      m.flex_adhesion,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_radius,
      m.flex_bvhadr,
      d.geom_xpos,
      d.geom_xquat,
      d.naconmax,
      ws.ncand,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
      ws.worldid,
      ws.cand_active,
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
      d.contact.flex,
      d.contact.elem,
      d.contact.vert,
      d.contact.efc_address,
      d.contact.worldid,
      d.contact.type,
      d.contact.geomcollisionid,
      d.contact.adhesion,
      d.nacon,
      d.overflow,
    ],
  )


def _filter_and_write_contacts(
  m: Model,
  d: Data,
  ws: FlexWorkspace,
  enable_fps: bool = False,
  has_vert_claim: bool = False,
):
  """Deduplicates candidates, optionally applies FPS filtering, and writes contacts to d.contact."""
  if _can_capture_if(m, ws.ncand):
    wp.capture_if(
      ws.ncand,
      on_true=_filter_and_write_contacts_body,
      m=m,
      d=d,
      ws=ws,
      enable_fps=enable_fps,
      has_vert_claim=has_vert_claim,
      claim_win=ws.vert_claim_win,
      claim_slot=ws.cand_claim_slot,
    )
  else:
    _filter_and_write_contacts_body(
      m,
      d,
      ws,
      enable_fps=enable_fps,
      has_vert_claim=has_vert_claim,
      claim_win=ws.vert_claim_win,
      claim_slot=ws.cand_claim_slot,
    )


def _detect_plane_flex_candidates(
  m: Model,
  d: Data,
  ws: FlexWorkspace,
):
  """Detect candidates between plane geoms and flex vertices."""
  if m.nflexvert == 0 or m.flex_plane_id.size == 0:
    return

  enable_ipc = bool(m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  wp.launch(
    _flex_plane_narrowphase(int(m.opt.warn_overflow), enable_ipc, bool(m.has_flex_rod_box), enable_sleep),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.enableflags,
      m.qpos0,
      m.body_weldid,
      m.jnt_qposadr,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_bodyid,
      m.geom_dataid,
      m.geom_margin,
      m.geom_gap,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_margin,
      m.flex_gap,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_vertadr,
      m.flex_elemadr,
      m.flex_elemnum,
      m.flex_elemdataadr,
      m.flex_plasticadr,
      m.flex_shellnum,
      m.flex_vertbodyid,
      m.flex_elem,
      m.flex_radius,
      m.flex_bvhadr,
      m.flex_vertflexid,
      m.flex_plane_id,
      m.flex_rod_is_box,
      m.flex_rod_root_clamped,
      m.flex_rod_tail_clamped,
      m.flex_rod_box_size,
      m.flex_rod_edgeadr,
      m.flex_rod_edgenum,
      m.flex_rodedge_vert,
      m.flex_rodedge_jnt,
      m.flex_elem_rodedge,
      m.flex_vert_rodelem,
      d.qpos,
      d.plastic,
      d.xquat,
      d.geom_xpos,
      d.geom_xquat,
      d.flexvert_xpos,
      d.flex_aabb_min,
      d.flex_aabb_max,
      d.flex_rod_frame0_loc,
      d.flex_rod_frame0_ref,
      d.flex_rod_tail_loc,
      d.naconmax,
      ws.bodyflex_awake,
    ],
    outputs=[
      d.overflow,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
      ws.worldid,
      ws.ncand,
    ],
  )


def _detect_elem_geom_candidates(
  m: Model,
  d: Data,
  ws: FlexWorkspace,
  claim_mask: int,
  vert_claim_key: wp.array,
  vert_claim_win: wp.array,
  cand_claim_slot: wp.array,
):
  """Detect candidates between 1D/2D/3D flex elements and geoms."""
  if m.flex_geom_id.size == 0:
    return
  epa_iterations = m.opt.ccd_iterations

  if ws.nccd is not None:
    ws.nccd.zero_()

  enable_ipc = bool(m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc
  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  block_dim, max_blocks = _flex_grid(ws.nthread) if ws.nthread else (None, 0)
  wp.launch(
    _flex_narrowphase_elem_detect(
      int(m.opt.warn_overflow),
      m.nmesh > 0,
      bool(m.has_0d_flex),
      bool(m.has_1d_flex),
      bool(m.has_2d_flex),
      _has_flex_elem_geom_3d(m),
      bool(m.has_flex_rod_box),
      enable_ipc,
      ws.nthread > 0,
      enable_sleep,
    ),
    dim=(d.nworld, m.nflexelem),
    max_blocks=max_blocks,
    block_dim=block_dim,
    inputs=[
      m.opt.ccd_tolerance,
      m.opt.enableflags,
      m.body_weldid,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_bodyid,
      m.geom_dataid,
      m.geom_size,
      m.geom_aabb,
      m.geom_rbound,
      m.geom_margin,
      m.geom_gap,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_margin,
      m.flex_gap,
      m.flex_activelayers,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_vertadr,
      m.flex_edgeadr,
      m.flex_elemadr,
      m.flex_elemdataadr,
      m.flex_elemedgeadr,
      m.flex_shellnum,
      m.flex_vertbodyid,
      m.flex_edgeflap,
      m.flex_elem,
      m.flex_elemedge,
      m.flex_elemlayer,
      m.flex_radius,
      m.flex_bvhadr,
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
      m.mesh_graphvert,
      m.flex_elemflexid,
      m.flex_geom_id,
      d.geom_xpos,
      d.geom_xquat,
      d.flexvert_xpos,
      d.naccdmax,
      d.flex_aabb_min,
      d.flex_aabb_max,
      ws.rod_box,
      ws.rod_box_pos,
      ws.rod_box_mat,
      ws.rod_box_size,
      ws.epa_vert,
      ws.epa_vert_index,
      ws.epa_face,
      ws.epa_pr,
      ws.epa_norm2,
      ws.epa_horizon,
      ws.nccd,
      epa_iterations,
      d.naconmax,
      ws.nthread or 1,
      claim_mask,
      ws.bodyflex_awake,
    ],
    outputs=[
      d.overflow,
      vert_claim_key,
      vert_claim_win,
      cand_claim_slot,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
      ws.worldid,
      ws.ncand,
    ],
  )


def _flex_bvh_update(
  m: Model,
  d: Data,
  bvh_bounds: tuple[wp.array, wp.array] | None = None,
) -> tuple[wp.array, wp.array]:
  """Refits the flex BVHs to the current element AABBs, leaves first then by decreasing depth."""
  if bvh_bounds is None:
    bvh_lower = wp.empty((d.nworld, m.nbvhdynamic), dtype=wp.vec3)
    bvh_upper = wp.empty((d.nworld, m.nbvhdynamic), dtype=wp.vec3)
  else:
    bvh_lower, bvh_upper = bvh_bounds

  wp.launch(
    _flex_bvh_leaf,
    dim=(d.nworld, m.flex_bvh_leaf.size),
    inputs=[
      m.nbvhstatic,
      m.bvh_nodeid,
      m.flex_dim,
      m.flex_vertadr,
      m.flex_elemdataadr,
      m.flex_elem,
      m.flex_radius,
      m.flex_bvhflexid,
      m.flex_bvh_leaf,
      m.flex_rod_is_box,
      m.flex_rod_box_size,
      d.flexvert_xpos,
    ],
    outputs=[bvh_lower, bvh_upper],
  )

  for level in reversed(m.flex_bvh_tree):
    wp.launch(
      flex_bvh_refit,
      dim=(d.nworld, level.size),
      inputs=[m.nbvhstatic, m.bvh_child, m.flex_bvhadr, m.flex_bvhflexid, level],
      outputs=[bvh_lower, bvh_upper],
    )

  return bvh_lower, bvh_upper


def _run_flex_narrowphase(
  m: Model,
  d: Data,
  ctx,
  ws: FlexWorkspace,
  workspace_verts: wp.array,
):
  """Executes narrowphase collision detection for element pairs."""
  epa_iterations = m.opt.ccd_iterations
  nthread = ws.nthread or d.naconmax
  block_dim, max_blocks = _flex_grid(ws.nthread) if ws.nthread else (None, 0)
  has_1d_2d = bool(m.has_1d_flex and m.has_2d_flex)
  has_1d_3d = bool(m.has_1d_flex and m.has_3d_flex)
  wp.launch(
    _flex_narrowphase(
      int(m.opt.warn_overflow),
      ws.nthread > 0,
      has_1d_2d,
      has_1d_3d,
      bool(m.has_flex_rod_box),
      bool(m.has_2d_flex),
      bool(m.has_0d_flex),
    ),
    dim=d.naconmax,
    max_blocks=max_blocks,
    block_dim=block_dim,
    inputs=[
      m.opt.ccd_tolerance,
      m.flex_margin,
      m.flex_gap,
      m.flex_activelayers,
      m.flex_dim,
      m.flex_vertadr,
      m.flex_edgeadr,
      m.flex_elemadr,
      m.flex_elemdataadr,
      m.flex_elemedgeadr,
      m.flex_vertbodyid,
      m.flex_edgeflap,
      m.flex_elem,
      m.flex_elemedge,
      m.flex_elemlayer,
      m.flex_radius,
      m.flex_elemflexid,
      d.flexvert_xpos,
      d.naccdmax,
      d.ncollision,
      ws.rod_box,
      ws.rod_box_pos,
      ws.rod_box_mat,
      ws.rod_box_size,
      d.naconmax,
      m.opt.ccd_iterations,
      epa_iterations,
      ctx.collision_pair,
      ctx.collision_worldid,
      nthread,
    ],
    outputs=[
      d.overflow,
      workspace_verts,
      ws.epa_vert,
      ws.epa_vert_index,
      ws.epa_face,
      ws.epa_pr,
      ws.epa_norm2,
      ws.epa_horizon,
      ws.dist,
      ws.pos,
      ws.nrm,
      ws.geom,
      ws.flex,
      ws.elem,
      ws.vert,
      ws.worldid,
      ws.ncand,
    ],
  )


def _flex_geom_collision(
  m: Model,
  d: Data,
  ws: FlexWorkspace,
):
  """Detect and write collisions between rigid geoms and flex objects."""
  if ws.flex_num_groups is not None:
    ws.flex_num_groups.zero_()
  if m.nflex == 0 or (m.flex_plane_id.size == 0 and m.flex_geom_id.size == 0):
    return

  ws.ncand.zero_()

  # Plane collisions (flex vertices vs infinite planes)
  _detect_plane_flex_candidates(m, d, ws)

  if _has_flex_elem_geom_contact(m) and m.flex_geom_id.size > 0:
    if ws.claim_mask > 0:
      ws.vert_claim_key.fill_(0xFFFFFFFFFFFFFFFF)
      ws.vert_claim_win.fill_(0xFFFFFFFFFFFFFFFF)
      ws.cand_claim_slot.fill_(-1)

    # 1D cable, 2D cloth, and 3D softbody element collisions (elements vs rigid geoms)
    _detect_elem_geom_candidates(m, d, ws, ws.claim_mask, ws.vert_claim_key, ws.vert_claim_win, ws.cand_claim_slot)

  # Contact writing pass
  _filter_and_write_contacts(
    m,
    d,
    ws,
    enable_fps=m.has_reducible_flex,
    has_vert_claim=ws.claim_mask > 0,
  )


def _flex_bvh_collision(
  m: Model,
  d: Data,
  ctx,
  ws: FlexWorkspace,
  is_self: bool,
  bvh_bounds: tuple[wp.array, wp.array],
  enable_sat: bool,
):
  """Detect and write flex self or flex-flex collision contacts (broadphase and narrowphase)."""
  if is_self and not _has_flex_selfcollide(m):
    return
  if not is_self and not (m.has_flex_flex_collide and _has_flex_flex_contact(m)):
    return
  if not _has_non_ipc_flex(m):
    return

  ws.ncand.zero_()
  if ws.flex_num_groups is not None:
    ws.flex_num_groups.zero_()

  bvh_lower, bvh_upper = bvh_bounds
  d.ncollision.zero_()

  # with few worlds, split each query over subtrees to fill the GPU
  split_depth = 0
  while (
    split_depth < _FLEX_BVH_MAX_SPLIT_DEPTH
    and (d.nworld * m.flex_bvh_leaf.size << (split_depth + 1)) <= _FLEX_BVH_QUERY_THREADS
  ):
    split_depth += 1

  enable_sleep = bool(m.opt.enableflags & EnableBit.SLEEP)
  enable_ipc = bool(m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc
  wp.launch(
    _flex_bvh_query(is_self, int(m.opt.warn_overflow), enable_sat, split_depth, enable_sleep, enable_ipc),
    dim=(d.nworld, m.flex_bvh_leaf.size, 1 << split_depth),
    inputs=[
      m.nbvhstatic,
      m.nflex,
      m.opt.enableflags,
      m.bvh_child,
      m.bvh_nodeid,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_margin,
      m.flex_gap,
      m.flex_selfcollide,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_cagevertadr,
      m.flex_vertadr,
      m.flex_elemadr,
      m.flex_elemdataadr,
      m.flex_shellnum,
      m.flex_vertbodyid,
      m.flex_vertnode,
      m.flex_elem,
      m.flex_radius,
      m.flex_bvhadr,
      m.flex_bvhflexid,
      m.flex_bvh_leaf,
      d.flexvert_xpos,
      d.flex_aabb_min,
      d.flex_aabb_max,
      bvh_lower,
      bvh_upper,
      d.naconmax,
      ws.bodyflex_awake,
    ],
    outputs=[
      d.ncollision,
      d.overflow,
      ctx.collision_pair,
      ctx.collision_worldid,
    ],
    block_dim=m.block_dim.flex_bvh_query,
  )

  if _can_capture_if(m, d.ncollision):
    wp.capture_if(
      d.ncollision,
      on_true=_run_flex_narrowphase,
      m=m,
      d=d,
      ctx=ctx,
      ws=ws,
      workspace_verts=ws.workspace_verts,
    )
  else:
    _run_flex_narrowphase(m, d, ctx, ws, ws.workspace_verts)

  _filter_and_write_contacts(m, d, ws, enable_fps=m.has_reducible_flex_pair)


@event_scope
def flex_collision(
  m: Model,
  d: Data,
  ctx: CollisionContext,
  enable_sat: bool | None = None,
  awake_prev: wp.array | None = None,
  woke: wp.array | None = None,
):
  """Runs collision detection for all flex collisions."""
  if m.nflex == 0 or m.nflexelem == 0:
    return

  if enable_sat is None:
    enable_sat = ENABLE_SAT_PREFILTER

  # Update dynamic flex object bounding boxes
  flex_broadphase_aabb(m, d)

  has_geom = _has_flex_geom_contact(m)
  has_elem_geom = _has_flex_elem_geom_contact(m)
  has_self = _has_flex_selfcollide(m)
  has_ff = _has_flex_flex_contact(m)
  if not (has_geom or has_self or has_ff):
    return

  ws = ctx.flex_ws if ctx.flex_ws is not None else _allocate_flex_workspace(m, d)

  if m.opt.enableflags & EnableBit.SLEEP:
    incremental = awake_prev is not None
    check_woke = incremental and (woke is not None)
    wp.launch(
      _compute_bodyflex_awake(incremental, check_woke),
      dim=(d.nworld, m.nbody + m.nflex),
      inputs=[
        m.nbody,
        m.body_treeid,
        m.jnt_bodyid,
        m.flex_interp,
        m.flex_nodeadr,
        m.flex_nodenum,
        m.flex_vertadr,
        m.flex_vertnum,
        m.flex_nodebodyid,
        m.flex_vertbodyid,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        d.body_awake,
        awake_prev if awake_prev is not None else d.body_awake,
        woke if woke is not None else d.nacon,
      ],
      outputs=[ws.bodyflex_awake],
    )

  if m.has_flex_rod_box and (
    (m.flex_geom_id.size > 0 and has_elem_geom) or has_self or (m.has_flex_flex_collide and has_ff)
  ):
    wp.launch(
      _flex_rod_box,
      dim=(d.nworld, m.nflexelem),
      inputs=[
        m.qpos0,
        m.jnt_qposadr,
        m.flex_dim,
        m.flex_vertadr,
        m.flex_elemadr,
        m.flex_elemnum,
        m.flex_elemdataadr,
        m.flex_plasticadr,
        m.flex_vertbodyid,
        m.flex_elem,
        m.flex_elemflexid,
        m.flex_rod_is_box,
        m.flex_rod_root_clamped,
        m.flex_rod_tail_clamped,
        m.flex_rod_box_size,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_vert,
        m.flex_rodedge_jnt,
        m.flex_elem_rodedge,
        d.qpos,
        d.plastic,
        d.xquat,
        d.flexvert_xpos,
        d.flex_rod_frame0_loc,
        d.flex_rod_frame0_ref,
        d.flex_rod_tail_loc,
      ],
      outputs=[ws.rod_box, ws.rod_box_pos, ws.rod_box_mat, ws.rod_box_size],
    )

  # Flex-geom collision (primitive and CCD)
  if has_geom:
    _flex_geom_collision(m, d, ws)

  # Refit the flex BVHs once for self and flex-flex collision
  if m.nbvhdynamic == 0 or not (has_self or (m.has_flex_flex_collide and has_ff)) or not _has_non_ipc_flex(m):
    return
  bvh_bounds = _flex_bvh_update(m, d, (ws.bvh_lower, ws.bvh_upper))

  # 2. Flex Self-Collision (Broadphase and Narrowphase)
  _flex_bvh_collision(m, d, ctx, ws, is_self=True, bvh_bounds=bvh_bounds, enable_sat=enable_sat)

  # 3. Flex-Flex Collision (Broadphase and Narrowphase)
  _flex_bvh_collision(m, d, ctx, ws, is_self=False, bvh_bounds=bvh_bounds, enable_sat=enable_sat)
