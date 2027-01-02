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
"""Barrier-free augmented Lagrangian contact for flexes (mj_ipc).

Matches MuJoCo C engine_ipc.c / engine_ipc.h.
"""

import dataclasses
from typing import Literal, Optional

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import derivative
from mujoco.mjx.third_party.mujoco_warp._src import forward
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import sensor
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import solver
from mujoco.mjx.third_party.mujoco_warp._src import sph
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import FlexPairType
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import eval_pair_gap
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_advance
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_discover_candidates
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_discover_or_reuse_cand0
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_flex_active
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_init_cand0_meta_kernel
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_init_geom_features_kernel
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import ipc_update_geom_features
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import pair_vert_range
from mujoco.mjx.third_party.mujoco_warp._src.collision_continuous import standoff
from mujoco.mjx.third_party.mujoco_warp._src.types import ConstraintState
from mujoco.mjx.third_party.mujoco_warp._src.types import ConstraintType
from mujoco.mjx.third_party.mujoco_warp._src.types import Data
from mujoco.mjx.third_party.mujoco_warp._src.types import DeterminismType
from mujoco.mjx.third_party.mujoco_warp._src.types import DisableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import EnableBit
from mujoco.mjx.third_party.mujoco_warp._src.types import FLEXCONTACT_OMEGA2
from mujoco.mjx.third_party.mujoco_warp._src.types import IPC_FLEX_ERRORS
from mujoco.mjx.third_party.mujoco_warp._src.types import IntegratorType
from mujoco.mjx.third_party.mujoco_warp._src.types import JointType
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MAXVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import MJ_MINVAL
from mujoco.mjx.third_party.mujoco_warp._src.types import Model
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import SolverContext
from mujoco.mjx.third_party.mujoco_warp._src.types import vec5
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8
from mujoco.mjx.third_party.mujoco_warp._src.types import vec8i
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope

wp.set_module_options({"enable_backward": False})

_vec32i = wp.types.vector(length=32, dtype=int)
_vec32 = wp.types.vector(length=32, dtype=float)

IPC_ASET_AGE = 25
IPC_EVICT = 44
IPC_DECAY = 0.9
IPC_ALPHA_LB = 1e-6
IPC_STALL_MAX = 64
IPC_WS_TOL = 1e-8
IPC_DELTACAP = 0.001
IPC_GHAT = 3.0 * IPC_DELTACAP
IPC_VEL_TOL = 0.05
IPC_FRIC_REST = 0.1
IPC_FRIC_VSLIP = 1e-3
IPC_WS_ROUNDS = 8
IPC_WS_ROUNDS_WHILE = 64
IPC_LS_ITERATIONS = 8
IPC_OUTER_ITERATIONS = 1024
IPC_STATIC_OUTER_ITERATIONS = 32


@dataclasses.dataclass
class IpcWorkspace:
  """Per-Data scratch arrays for GPU IPC execution."""

  w: wp.array2d  # (nworld, nv) float
  wfree: wp.array2d  # (nworld, nv) float
  wtil: wp.array2d  # (nworld, nv) float
  ddw: wp.array2d  # (nworld, nv) float
  da: wp.array2d  # (nworld, nv) float
  M_da: wp.array2d  # (nworld, nv) float
  merit_qacc0: wp.array2d  # (nworld, nv) float
  merit_Ma0: wp.array2d  # (nworld, nv) float
  wn: wp.array2d  # (nworld, nv) float

  xold: wp.array2d  # (nworld, nfv) vec3
  x: wp.array2d  # (nworld, nfv) vec3
  xtil: wp.array2d  # (nworld, nfv) vec3
  xfree: wp.array2d  # (nworld, nfv) vec3
  xn: wp.array2d  # (nworld, nfv) vec3
  pvel: wp.array2d  # (nworld, nfv) vec3

  beta: wp.array  # (nworld,) float
  world_done: wp.array  # (nworld,) int
  stall: wp.array  # (nworld,) int
  saved_nefc: wp.array  # (nworld,) int
  saved_jtdaj_nblock: wp.array  # (nworld,) int
  active_count: wp.array  # (nworld,) int
  active_nnz: wp.array  # (nworld,) int
  total_solver_niter: wp.array  # (nworld,) int

  newton_converged: wp.array  # (nworld,) int
  last_ls_alpha: wp.array  # (nworld,) float
  ls_done: wp.array  # (nworld,) int
  ls_accept: wp.array  # (nworld,) int
  merit_energy: wp.array  # (nworld,) float
  merit_energy_trial: wp.array  # (nworld,) float

  nvertbody: wp.array  # (nbody,) int
  nnodebody: wp.array  # (nbody,) int
  isflexvert_body: wp.array  # (nbody,) int
  npin: wp.array  # (nbody,) int
  apinned: wp.array  # (ntree,) int
  dofadr: wp.array  # (nfv,) int
  fidx: wp.array  # (nfv,) int
  mass: wp.array2d  # (nworld, nfv) float
  rad: wp.array  # (nfv,) float
  pbody: wp.array  # (nfv,) int
  own: wp.array  # (nv,) bool
  isflexdof: wp.array  # (nv,) bool
  isartictree: wp.array  # (ntree,) bool
  is_throttled: wp.array  # (nv,) bool
  pin_has_chain: wp.array  # (nfv,) bool
  pin_num_chain: wp.array  # (nfv,) int
  pin_chain_adr: wp.array  # (nfv,) int
  pin_chain_dof: wp.array  # (max_pin_dofs,) int
  npin_dofs: wp.array  # (1,) int
  pin_dof_axis: wp.array2d  # (nworld, nv) vec3
  node_dofadr: wp.array  # (nfn,) int
  node_pbody: wp.array  # (nfn,) int
  node_pin_has_chain: wp.array  # (nfn,) bool
  node_pin_num_chain: wp.array  # (nfn,) int
  node_pin_chain_adr: wp.array  # (nfn,) int
  node_pin_chain_dof: wp.array  # (max_node_pin_dofs,) int
  node_npin_dofs: wp.array  # (1,) int
  nmass: wp.array2d  # (nworld, nfn) float
  narea: wp.array2d  # (nworld, nfn) float
  nxold: wp.array2d  # (nworld, nfn) vec3
  nx: wp.array2d  # (nworld, nfn) vec3
  nvel: wp.array2d  # (nworld, nfn) vec3
  flex_has_dyn_node: wp.array  # (nflex,) int

  max_ngv: int
  max_nge: int
  ngv: wp.array  # (nworld,) int
  nge: wp.array  # (nworld,) int
  geom_corner_loc: wp.array2d  # (nworld, max_ngv) vec3
  geom_corners: wp.array2d  # (nworld, max_ngv) vec3
  corner_geom: wp.array2d  # (nworld, max_ngv) int
  geom_edge_loc: wp.array3d  # (nworld, max_nge, 2) vec3
  geom_edges: wp.array3d  # (nworld, max_nge, 2) vec3
  edge_geom: wp.array2d  # (nworld, max_nge) int
  geom_aabb_min: wp.array2d  # (nworld, ngeom) vec3
  geom_aabb_max: wp.array2d  # (nworld, ngeom) vec3

  max_aset: int
  max_cand: int
  naset: wp.array  # (nworld,) int
  aset_type: wp.array2d  # (nworld, max_aset) int
  aset_idx: wp.array2d  # (nworld, max_aset) vec4i
  aset_geom: wp.array2d  # (nworld, max_aset) int
  aset_standoff: wp.array2d  # (nworld, max_aset) float
  aset_mu: wp.array2d  # (nworld, max_aset) float
  aset_ld0: wp.array2d  # (nworld, max_aset) float
  aset_lam: wp.array2d  # (nworld, max_aset) float
  aset_cnt: wp.array2d  # (nworld, max_aset) int

  # active-set merge scratch, aliases pair_* and aset_ld0 (disjoint lifetimes)
  nret: wp.array  # (nworld,) int
  ret_type: wp.array2d  # (nworld, max_aset) int, aliases pair_lniv
  ret_idx: wp.array2d  # (nworld, max_aset) vec4i, aliases pair_liv
  ret_geom: wp.array2d  # (nworld, max_aset) int, aliases pair_rownnz
  ret_lam: wp.array2d  # (nworld, max_aset) float, aliases aset_ld0
  ret_cnt: wp.array2d  # (nworld, max_aset) int, aliases pair_in_ws
  sort_key: wp.array  # (2 * nworld * max_aset,) int, radix sort keys
  sort_val: wp.array  # (2 * nworld * max_aset,) int, radix sort permutation

  ncand: wp.array  # (nworld,) int
  cand_type: wp.array2d  # (nworld, max_cand) int
  cand_idx: wp.array2d  # (nworld, max_cand) vec4i
  cand_geom: wp.array2d  # (nworld, max_cand) int
  cand_ld0: wp.array2d  # (nworld, max_cand) float
  cand_toi: wp.array2d  # (nworld, max_cand) float

  pair_ln: wp.array2d  # (nworld, max_aset) vec3
  pair_lcw: wp.array2d  # (nworld, max_aset) vec4
  pair_liv: wp.array2d  # (nworld, max_aset) vec4i
  pair_lniv: wp.array2d  # (nworld, max_aset) int
  pair_rownnz: wp.array2d  # (nworld, max_aset) int
  pair_in_ws: wp.array2d  # (nworld, max_aset) int

  vert_rem: wp.array2d  # (nworld, nfv) float, remaining per-vertex load for seeding and merge
  vert_wsum: wp.array2d  # (nworld, nfv) float, accumulated |lcw| weights or claimed load
  vert_nnew: wp.array2d  # (nworld, nfv) int, newly admitted pair count per vertex
  pair_eng: wp.array2d  # (nworld, max_aset) int, engaged resting-pair flag for seed_lambda

  fric_max_dof: int
  fric_dof: wp.array2d  # (nworld * 2 * max_aset, fric_max_dof) int
  fric_val: wp.array2d  # (nworld * 2 * max_aset, fric_max_dof) float
  fric_scale: wp.array  # (nworld * 2 * max_aset,) float
  fric_nnz: wp.array  # (nworld * 2 * max_aset,) int
  fric_worldid: wp.array  # (nworld,) int
  fric_nworld: wp.array  # (1,) int
  fric_world_skip: wp.array  # (nworld,) bool
  efm_c_saved: wp.array2d  # (nworld, nv) float
  qacc_smooth_saved: wp.array2d  # (nworld, nv) float

  alpha_min: wp.array  # (nworld,) float
  vmin: wp.array2d  # (nworld, nfv) float, aliases dl
  ws_nadd: wp.array  # (nworld,) int
  ws_done: wp.array  # (nworld,) int
  qfrc_rows: wp.array2d  # (nworld, nv) float
  outer_cond: wp.array  # (1,) int
  outer_iter: wp.array  # (1,) int
  ws_cond: wp.array  # (1,) int
  ws_iter: wp.array  # (1,) int
  ls_cond: wp.array  # (1,) int
  ls_iter: wp.array  # (1,) int
  ws_entry: wp.array2d  # (nworld, nv) float
  init_ncand: wp.array  # (nworld,) int
  frmin: wp.array  # (nflex,) float
  flex_has_geom: wp.array  # (nflex,) int
  cand0_valid: wp.array  # (nworld,) int
  cand0_bad: wp.array  # (nworld,) int
  reuse_cand0: wp.array  # (nworld,) int
  discover_skip: wp.array  # (nworld,) int
  need_discover: wp.array  # (1,) int
  any_reuse: wp.array  # (1,) int
  dl: wp.array2d  # (nworld, nfv) float
  fsweep: wp.array2d  # (nworld, nflex) float
  bvh_lower: wp.array2d  # (nworld, max(nbvhdynamic, 1)) vec3
  bvh_upper: wp.array2d  # (nworld, max(nbvhdynamic, 1)) vec3
  solver_ctx: SolverContext


def is_ipc(m: Model) -> bool:
  """Returns True if IPC flex contact mode is active (per-flex flex_ipc or global EnableBit.IPC)."""
  return bool((m.opt.enableflags & EnableBit.IPC) or m.has_flex_ipc)


def ipc_skip_constraint(m: Model) -> bool:
  """Returns True if the constraint stage should be skipped during forward dynamics."""
  return bool(is_ipc(m) and m.opt.integrator == IntegratorType.DISCRETE and m.has_ipc_eligible_flex)


def _has_active_ipc_interp(m: Model) -> bool:
  """Returns True if any trilinear flex is active under the current IPC mode."""
  return bool(m.has_ipc_interp_flex if (m.opt.enableflags & EnableBit.IPC) else m.has_flex_ipc_interp)


@wp.func
def _pos_mass(m_val: float) -> float:
  return m_val if m_val > 0.0 else float(1e30)


@wp.func
def _pair_standoff_and_mu(
  # In:
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  rad: wp.array[float],
  mass: wp.array2d[float],
) -> wp.vec2:
  """Computes (standoff, mu) for a pair from vertex radii and masses (mjc_standoff + ipc_muPair)."""
  off, nv = pair_vert_range(pt)
  v0 = idx[off]
  r_min = rad[v0]
  m_raw = _pos_mass(mass[worldid, v0])
  for q in range(1, nv):
    vq = idx[off + q]
    r_min = wp.min(r_min, rad[vq])
    m_raw = wp.min(m_raw, _pos_mass(mass[worldid, vq]))
  m_min = 1e-9 if m_raw >= 1e29 else m_raw
  return wp.vec2(standoff(r_min, IPC_DELTACAP), FLEXCONTACT_OMEGA2 * m_min)


@wp.func
def _ipc_penalty_scale(mu: float, cnt: int) -> float:
  """Computes decayed augmented-Lagrangian penalty stiffness mu * IPC_DECAY^cexp."""
  cexp = cnt if cnt >= 0 else wp.max(0, -cnt - 6)
  return mu * wp.pow(IPC_DECAY, float(cexp))


@wp.func
def _ipc_age_step(a: int, active: bool) -> int:
  """Updates signed contact age counter matching MuJoCo C ipc_ageStep."""
  if active:
    return 0 if (a == 0 or a > 5) else -1
  return a + (1 if a >= 0 else -1)


@wp.func
def _aset_retained(lam: float, cnt: int) -> bool:
  """Returns True if an active-set pair satisfies age and multiplier retention criteria."""
  return (lam > 0.0 or cnt >= -IPC_EVICT) and cnt <= IPC_ASET_AGE


@wp.func
def _con_age(
  # Data in:
  flexvert_conage_in: wp.array2d[int],
  # In:
  worldid: int,
  pt: int,
  idx: wp.vec4i,
) -> int:
  """Computes warm-started contact age across participant vertices (ipc_conAge)."""
  off, nv = pair_vert_range(pt)
  min_cnt = int(2147483647)
  for q in range(nv):
    cnt_v = flexvert_conage_in[worldid, idx[off + q]]
    if cnt_v < min_cnt:
      min_cnt = cnt_v
  return 0 if min_cnt == 2147483647 else min_cnt


@wp.func
def _mix_priority_condim_friction(
  # In:
  p1: int,
  c1: int,
  f1: wp.vec3,
  p2: int,
  c2: int,
  f2: wp.vec3,
) -> tuple[int, wp.vec3]:
  """Mixes contact condim and 3D friction by priority (mj_contactParam)."""
  if p1 > p2:
    return c1, f1
  if p1 < p2:
    return c2, f2
  return wp.max(c1, c2), wp.max(f1, f2)


@wp.func
def _ipc_pair_friction(
  # Model:
  geom_condim: wp.array[int],
  geom_priority: wp.array[int],
  geom_friction: wp.array2d[wp.vec3],
  flex_condim: wp.array[int],
  flex_priority: wp.array[int],
  flex_friction: wp.array[wp.vec3],
  flex_vertflexid: wp.array[int],
  # In:
  worldid: int,
  pt: int,
  idx: wp.vec4i,
  gi: int,
) -> float:
  """Friction coefficient of a pair matching ipc_pairFriction / mj_contactParam."""
  off, nv = pair_vert_range(pt)
  f1 = flex_vertflexid[idx[off]]
  if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.FLEX_EDGE_EDGE):
    f2 = flex_vertflexid[idx[off + nv - 1]]
    condim, fri = _mix_priority_condim_friction(
      flex_priority[f1],
      flex_condim[f1],
      flex_friction[f1],
      flex_priority[f2],
      flex_condim[f2],
      flex_friction[f2],
    )
  else:
    condim, fri = _mix_priority_condim_friction(
      geom_priority[gi],
      geom_condim[gi],
      geom_friction[worldid % geom_friction.shape[0], gi],
      flex_priority[f1],
      flex_condim[f1],
      flex_friction[f1],
    )
  return fri[0] if condim >= 3 else 0.0


@wp.func
def _trilinear_vert_weights(
  # Model:
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  # In:
  f: int,
  v: int,
) -> tuple[vec8i, vec8]:
  """Returns (8 global lattice node ids, 8 trilinear weights) for vertex v of flex f."""
  coord = flex_vert0[v]
  cn = flex_cellnum[f]
  cx = cn[0]
  cy = cn[1]
  cz = cn[2]
  ux = coord[0] * float(cx)
  uy = coord[1] * float(cy)
  uz = coord[2] * float(cz)
  ci = wp.clamp(int(wp.floor(ux)), 0, cx - 1)
  cj = wp.clamp(int(wp.floor(uy)), 0, cy - 1)
  ck = wp.clamp(int(wp.floor(uz)), 0, cz - 1)
  cell = flex_vertcell[v]
  if cell >= 0 and cell != ci * cy * cz + cj * cz + ck:
    ck = cell % cz
    cj = (cell // cz) % cy
    ci = cell // (cy * cz)
    lx = wp.clamp(ux - float(ci), -0.02, 1.02)
    ly = wp.clamp(uy - float(cj), -0.02, 1.02)
    lz = wp.clamp(uz - float(ck), -0.02, 1.02)
  else:
    lx = wp.clamp(ux - float(ci), 0.0, 1.0)
    ly = wp.clamp(uy - float(cj), 0.0, 1.0)
    lz = wp.clamp(uz - float(ck), 0.0, 1.0)
  ny_g = cy + 1
  nz_g = cz + 1
  base = flex_nodeadr[f] + (ci * ny_g + cj) * nz_g + ck
  sy = nz_g
  sx = ny_g * nz_g
  wx0 = 1.0 - lx
  wy0 = 1.0 - ly
  wz0 = 1.0 - lz
  nodes = vec8i(
    base,
    base + 1,
    base + sy,
    base + sy + 1,
    base + sx,
    base + sx + 1,
    base + sx + sy,
    base + sx + sy + 1,
  )
  weights = vec8(
    wx0 * wy0 * wz0,
    wx0 * wy0 * lz,
    wx0 * ly * wz0,
    wx0 * ly * lz,
    lx * wy0 * wz0,
    lx * wy0 * lz,
    lx * ly * wz0,
    lx * ly * lz,
  )
  return nodes, weights


@wp.func
def _ipc_collect_interp_nodes(
  # Model:
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  flex_vertflexid: wp.array[int],
  # In:
  node_dofadr: wp.array[int],
  node_pin_has_chain: wp.array[bool],
  lniv: int,
  liv: wp.vec4i,
  lcw: wp.vec4,
) -> tuple[_vec32i, _vec32, int]:
  """Accumulates deduplicated dynamic trilinear node weights for a pair (ipc_addInterpRow)."""
  pnode = _vec32i()
  pnw = _vec32()
  npn = int(0)
  for p in range(lniv):
    v = liv[p]
    f = flex_vertflexid[v]
    if flex_interp[f] != 1:
      continue
    nodes, weights = _trilinear_vert_weights(flex_cellnum, flex_nodeadr, flex_vertcell, flex_vert0, f, v)
    cw = lcw[p]
    for q in range(8):
      w = cw * weights[q]
      if w == 0.0:
        continue
      ni = nodes[q]
      if node_dofadr[ni] < 0 and not node_pin_has_chain[ni]:
        continue
      found = bool(False)
      for i in range(npn):
        if pnode[i] == ni:
          pnw[i] = pnw[i] + w
          found = True
          break
      if not found and npn < 32:
        pnode[npn] = ni
        pnw[npn] = w
        npn += 1
  return pnode, pnw, npn


@wp.func
def _ipc_efc_row_add(
  # In:
  worldid: int,
  rowadr: int,
  max_nnz: int,
  n: int,
  c: int,
  x: float,
  # Data out:
  efc_J_colind_out: wp.array3d[int],
  efc_J_out: wp.array3d[float],
) -> int:
  """Adds x at column c of a sparse EFC Jacobian row kept ascending and unique."""
  i = int(0)
  while i < n and efc_J_colind_out[worldid, 0, rowadr + i] < c:
    i += 1
  if i < n and efc_J_colind_out[worldid, 0, rowadr + i] == c:
    efc_J_out[worldid, 0, rowadr + i] += x
    return n
  if n >= max_nnz:
    return n
  j = n
  while j > i:
    efc_J_colind_out[worldid, 0, rowadr + j] = efc_J_colind_out[worldid, 0, rowadr + j - 1]
    efc_J_out[worldid, 0, rowadr + j] = efc_J_out[worldid, 0, rowadr + j - 1]
    j -= 1
  efc_J_colind_out[worldid, 0, rowadr + i] = c
  efc_J_out[worldid, 0, rowadr + i] = x
  return n + 1


@wp.func
def _ipc_row_add(
  # In:
  rowid: int,
  max_dof: int,
  n: int,
  c: int,
  x: float,
  # Out:
  fric_dof_out: wp.array2d[int],
  fric_val_out: wp.array2d[float],
) -> int:
  """Adds x at column c of a sparse row kept ascending and unique (ipc_rowAdd)."""
  i = int(0)
  while i < n and fric_dof_out[rowid, i] < c:
    i += 1
  if i < n and fric_dof_out[rowid, i] == c:
    fric_val_out[rowid, i] += x
    return n
  if n >= max_dof:
    return n
  j = n
  while j > i:
    fric_dof_out[rowid, j] = fric_dof_out[rowid, j - 1]
    fric_val_out[rowid, j] = fric_val_out[rowid, j - 1]
    j -= 1
  fric_dof_out[rowid, i] = c
  fric_val_out[rowid, i] = x
  return n + 1


@wp.func
def _ipc_tangent_row(
  # Data in:
  xquat_in: wp.array2d[wp.quat],
  # In:
  dofadr: wp.array[int],
  pbody: wp.array[int],
  pin_has_chain: wp.array[bool],
  pin_num_chain: wp.array[int],
  pin_chain_adr: wp.array[int],
  pin_chain_dof: wp.array[int],
  pin_dof_axis: wp.array2d[wp.vec3],
  worldid: int,
  rowid: int,
  max_dof: int,
  lniv: int,
  liv: wp.vec4i,
  lcw: wp.vec4,
  t: wp.vec3,
  # Out:
  fric_dof_out: wp.array2d[int],
  fric_val_out: wp.array2d[float],
) -> int:
  """Builds one sparse tangent row over direct flex vertex DOFs along world direction t."""
  n = int(0)
  for p in range(lniv):
    v = liv[p]
    cw = lcw[p]
    da = dofadr[v]
    if da >= 0:
      R = math.quat_to_mat(xquat_in[worldid, pbody[v]])
      Rtt = wp.transpose(R) * t
      n = _ipc_row_add(rowid, max_dof, n, da, cw * Rtt[0], fric_dof_out, fric_val_out)
      n = _ipc_row_add(rowid, max_dof, n, da + 1, cw * Rtt[1], fric_dof_out, fric_val_out)
      n = _ipc_row_add(rowid, max_dof, n, da + 2, cw * Rtt[2], fric_dof_out, fric_val_out)
    elif pin_has_chain[v]:
      nchain = pin_num_chain[v]
      adr = pin_chain_adr[v]
      for j in range(nchain):
        jdof = pin_chain_dof[adr + j]
        tj = wp.dot(t, pin_dof_axis[worldid, jdof])
        n = _ipc_row_add(rowid, max_dof, n, jdof, cw * tj, fric_dof_out, fric_val_out)
  return n


@wp.func
def _pair_linear_gap(
  # In:
  dd0: float,
  delta: float,
  ln: wp.vec3,
  liv: wp.vec4i,
  lcw: wp.vec4,
  lniv: int,
  x: wp.array2d[wp.vec3],
  xfree: wp.array2d[wp.vec3],
  worldid: int,
) -> float:
  """Evaluates linearized pair gap c_raw(x) = dd0 - delta + sum(lcw * ln' * dx)."""
  craw = dd0 - delta
  for k in range(lniv):
    vk = liv[k]
    craw += lcw[k] * wp.dot(ln, x[worldid, vk] - xfree[worldid, vk])
  return craw


@wp.func
def _sort2(a: int, b: int) -> tuple[int, int]:
  if a <= b:
    return a, b
  return b, a


@wp.func
def _canon_idx(pt: int, idx: wp.vec4i) -> wp.vec4i:
  """Canonical role-aware pair indices for active-set identity (ipc_canonIdx)."""
  if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.GEOM_CORNER_TRI):
    i1, i2 = _sort2(idx[1], idx[2])
    i2, i3 = _sort2(i2, idx[3])
    i1, i2 = _sort2(i1, i2)
    return wp.vec4i(idx[0], i1, i2, i3)
  if pt == int(FlexPairType.FLEX_EDGE_EDGE):
    a0, a1 = _sort2(idx[0], idx[1])
    b0, b1 = _sort2(idx[2], idx[3])
    if a0 > b0 or (a0 == b0 and a1 > b1):
      return wp.vec4i(b0, b1, a0, a1)
    return wp.vec4i(a0, a1, b0, b1)
  if pt == int(FlexPairType.FLEX_VERT_GEOM):
    return wp.vec4i(idx[0], 0, 0, 0)
  if pt == int(FlexPairType.GEOM_EDGE_EDGE):
    i1, i2 = _sort2(idx[1], idx[2])
    return wp.vec4i(idx[0], i1, i2, 0)
  return idx


@wp.func
def _idx_cmp(idx_a: wp.vec4i, idx_b: wp.vec4i) -> int:
  """Lexicographic comparison of two vec4i index tuples returning -1, 0, or 1."""
  if idx_a[0] != idx_b[0]:
    return -1 if idx_a[0] < idx_b[0] else 1
  if idx_a[1] != idx_b[1]:
    return -1 if idx_a[1] < idx_b[1] else 1
  if idx_a[2] != idx_b[2]:
    return -1 if idx_a[2] < idx_b[2] else 1
  if idx_a[3] != idx_b[3]:
    return -1 if idx_a[3] < idx_b[3] else 1
  return 0


@wp.func
def _efc_jar_dense(
  # Model:
  nv: int,
  # Data in:
  efc_J_in: wp.array3d[float],
  efc_aref_in: wp.array2d[float],
  # In:
  worldid: int,
  r: int,
  qacc_eval: wp.array2d[float],
) -> float:
  jar = -efc_aref_in[worldid, r]
  for j in range(nv):
    jar += efc_J_in[worldid, r, j] * qacc_eval[worldid, j]
  return jar


@wp.func
def _efc_jar_sparse(
  # Data in:
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  efc_aref_in: wp.array2d[float],
  # In:
  worldid: int,
  r: int,
  qacc_eval: wp.array2d[float],
) -> float:
  jar = -efc_aref_in[worldid, r]
  nnz = efc_J_rownnz_in[worldid, r]
  adr = efc_J_rowadr_in[worldid, r]
  for k in range(nnz):
    col = efc_J_colind_in[worldid, 0, adr + k]
    val = efc_J_in[worldid, 0, adr + k]
    jar += val * qacc_eval[worldid, col]
  return jar


@wp.func
def _init_published_efc_row(
  # In:
  worldid: int,
  s: int,
  r: int,
  timestep: wp.array[float],
  aset_mu: wp.array2d[float],
  aset_ld0: wp.array2d[float],
  aset_standoff: wp.array2d[float],
  aset_lam: wp.array2d[float],
  aset_cnt: wp.array2d[int],
  # Data out:
  efc_type_out: wp.array2d[int],
  efc_id_out: wp.array2d[int],
  efc_D_out: wp.array2d[float],
  efc_frictionloss_out: wp.array2d[float],
  efc_force_out: wp.array2d[float],
  efc_state_out: wp.array2d[int],
):
  """Initializes published EFC row metadata and returns (h, h2, refc)."""
  h = timestep[worldid % timestep.shape[0]]
  h2 = h * h
  mu = aset_mu[worldid, s]
  dd = aset_ld0[worldid, s]
  delta = aset_standoff[worldid, s]
  lam_over_mu = aset_lam[worldid, s] / wp.max(mu, 1e-12)

  efc_type_out[worldid, r] = int(ConstraintType.CONTACT_FRICTIONLESS)
  efc_id_out[worldid, r] = -1
  efc_D_out[worldid, r] = _ipc_penalty_scale(mu, aset_cnt[worldid, s]) / h2
  efc_frictionloss_out[worldid, r] = 0.0
  efc_force_out[worldid, r] = 0.0
  efc_state_out[worldid, r] = int(ConstraintState.SATISFIED)

  refc = -(dd - delta) + lam_over_mu
  return h, h2, refc


@wp.func
def _flex_body_simple_wp(
  # Model:
  body_parentid: wp.array[int],
  body_weldid: wp.array[int],
  body_jntnum: wp.array[int],
  body_jntadr: wp.array[int],
  body_dofnum: wp.array[int],
  jnt_type: wp.array[int],
  jnt_axis: wp.array2d[wp.vec3],
  # In:
  b: int,
) -> bool:
  """Returns True if body b's weld body has 3 ordered XYZ slide joints under a static parent."""
  wb = body_weldid[b]
  if body_dofnum[wb] != 3 or body_jntnum[wb] != 3 or body_dofnum[body_weldid[body_parentid[wb]]] != 0:
    return False
  ja = body_jntadr[wb]
  for j in range(3):
    if jnt_type[ja + j] != int(JointType.SLIDE):
      return False
    # Flex node slide axes are assumed unbatched/fixed across worlds.
    ax = jnt_axis[0, ja + j]
    ex = 1.0 if j == 0 else 0.0
    ey = 1.0 if j == 1 else 0.0
    ez = 1.0 if j == 2 else 0.0
    if wp.abs(ax[0] - ex) > MJ_MINVAL or wp.abs(ax[1] - ey) > MJ_MINVAL or wp.abs(ax[2] - ez) > MJ_MINVAL:
      return False
  return True


@wp.kernel
def _ipc_count_body_verts_kernel(
  # Model:
  body_weldid: wp.array[int],
  flex_interp: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_vertflexid: wp.array[int],
  # Out:
  nvertbody_out: wp.array[int],
):
  """Counts how many direct flex vertices belong to each weld body."""
  vg = wp.tid()
  if flex_interp[flex_vertflexid[vg]] != 0:
    return
  bid = flex_vertbodyid[vg]
  if bid >= 0:
    wp.atomic_add(nvertbody_out, body_weldid[bid], 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _ipc_count_body_nodes_kernel(
  # Model:
  body_weldid: wp.array[int],
  flex_interp: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_nodeflexid: wp.array[int],
  # Out:
  nnodebody_out: wp.array[int],
):
  """Counts how many interpolated flex lattice nodes belong to each weld body."""
  ng = wp.tid()
  f = flex_nodeflexid[ng]
  if flex_interp[f] == 0:
    return
  nb = flex_nodebodyid[ng]
  if nb >= 0:
    wp.atomic_add(nnodebody_out, body_weldid[nb], 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _ipc_init_verts_and_bodies_kernel(
  # Model:
  opt_enableflags: int,
  body_jntnum: wp.array[int],
  body_jntadr: wp.array[int],
  body_dofadr: wp.array[int],
  body_mass: wp.array2d[float],
  body_subtreemass: wp.array2d[float],
  jnt_type: wp.array[int],
  dof_armature: wp.array2d[float],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_vertbodyid: wp.array[int],
  flex_vert: wp.array[wp.vec3],
  flex_radius: wp.array[float],
  flex_centered: wp.array[bool],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  # In:
  nvertbody: wp.array[int],
  nnodebody: wp.array[int],
  # Out:
  dofadr_out: wp.array[int],
  fidx_out: wp.array[int],
  mass_out: wp.array2d[float],
  rad_out: wp.array[float],
  pbody_out: wp.array[int],
  isflexvert_body_out: wp.array[int],
  own_out: wp.array[bool],
  isflexdof_out: wp.array[bool],
):
  """Initializes per-vertex IPC attributes and identifies free 3-slide flex vertices."""
  vg = wp.tid()
  f = flex_vertflexid[vg]
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f):
    dofadr_out[vg] = -1
    fidx_out[vg] = -1
    for w in range(mass_out.shape[0]):
      mass_out[w, vg] = 0.0
    rad_out[vg] = 0.0
    pbody_out[vg] = -1
    return

  if flex_interp[f] != 0:
    dofadr_out[vg] = -1
    fidx_out[vg] = -1
    for w in range(mass_out.shape[0]):
      mass_out[w, vg] = 0.0
    rad_out[vg] = flex_radius[f]
    pbody_out[vg] = -1
    return

  bid = flex_vertbodyid[vg]
  if bid < 0:
    dofadr_out[vg] = -1
    fidx_out[vg] = -1
    for w in range(mass_out.shape[0]):
      mass_out[w, vg] = 0.0
    rad_out[vg] = 0.0
    pbody_out[vg] = -1
    return

  rad_out[vg] = flex_radius[f]
  pbody_out[vg] = bid
  ja = body_jntadr[bid]
  lv = flex_vert[vg]
  at_origin = flex_centered[f] or (lv[0] == 0.0 and lv[1] == 0.0 and lv[2] == 0.0)
  slides = (
    body_jntnum[bid] == 3
    and jnt_type[ja] == int(JointType.SLIDE)
    and jnt_type[ja + 1] == int(JointType.SLIDE)
    and jnt_type[ja + 2] == int(JointType.SLIDE)
    and nvertbody[bid] == 1
    and nnodebody[bid] == 0
    and at_origin
  )
  if slides:
    da = body_dofadr[bid]
    dofadr_out[vg] = da
    fidx_out[vg] = vg
    for w in range(mass_out.shape[0]):
      bsm = body_subtreemass[w % body_subtreemass.shape[0], bid]
      m_base = bsm if bsm > 0.0 else body_mass[w % body_mass.shape[0], bid]
      mass_out[w, vg] = m_base + dof_armature[w % dof_armature.shape[0], da]
    isflexvert_body_out[bid] = 1
    own_out[da] = True
    own_out[da + 1] = True
    own_out[da + 2] = True
    isflexdof_out[da] = True
    isflexdof_out[da + 1] = True
    isflexdof_out[da + 2] = True
  else:
    dofadr_out[vg] = -1
    fidx_out[vg] = -1
    for w in range(mass_out.shape[0]):
      mass_out[w, vg] = 0.0


@wp.kernel
def _ipc_init_nodes_and_bodies_kernel(
  # Model:
  opt_disableflags: int,
  opt_enableflags: int,
  body_parentid: wp.array[int],
  body_weldid: wp.array[int],
  body_jntnum: wp.array[int],
  body_jntadr: wp.array[int],
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  body_treeid: wp.array[int],
  body_mass: wp.array2d[float],
  body_subtreemass: wp.array2d[float],
  jnt_type: wp.array[int],
  jnt_axis: wp.array2d[wp.vec3],
  dof_armature: wp.array2d[float],
  tree_dofnum: wp.array[int],
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_nodebodyid: wp.array[int],
  flex_node: wp.array[wp.vec3],
  flex_centered: wp.array[bool],
  flex_bvhadr: wp.array[int],
  flex_nodeflexid: wp.array[int],
  ipc_node_emass: wp.array[float],
  # In:
  nvertbody: wp.array[int],
  nnodebody: wp.array[int],
  # Out:
  node_dofadr_out: wp.array[int],
  node_pbody_out: wp.array[int],
  nmass_out: wp.array2d[float],
  isflexvert_body_out: wp.array[int],
  own_out: wp.array[bool],
  isflexdof_out: wp.array[bool],
  flex_has_dyn_node_out: wp.array[int],
):
  """Initializes trilinear IPC lattice nodes and identifies simple free 3-slide nodes."""
  ng = wp.tid()
  f = flex_nodeflexid[ng]
  if (
    flex_interp[f] != 1
    or not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
  ):
    node_dofadr_out[ng] = -1
    node_pbody_out[ng] = -1
    for w in range(nmass_out.shape[0]):
      nmass_out[w, ng] = 0.0
    return

  nbid = flex_nodebodyid[ng]
  node_pbody_out[ng] = nbid
  if nbid <= 0:
    node_dofadr_out[ng] = -1
    for w in range(nmass_out.shape[0]):
      nmass_out[w, ng] = 0.0
    return

  t = body_treeid[nbid]
  ln = flex_node[ng]
  at_origin = flex_centered[f] or (ln[0] == 0.0 and ln[1] == 0.0 and ln[2] == 0.0)
  slides = (
    _flex_body_simple_wp(body_parentid, body_weldid, body_jntnum, body_jntadr, body_dofnum, jnt_type, jnt_axis, nbid)
    and body_weldid[nbid] == nbid
    and t >= 0
    and tree_dofnum[t] == 3
    and nnodebody[nbid] == 1
    and nvertbody[nbid] == 0
    and at_origin
  )
  if slides:
    da = body_dofadr[nbid]
    node_dofadr_out[ng] = da
    emass = 0.0 if bool(opt_disableflags & int(DisableBit.SPRING)) else ipc_node_emass[ng]
    for w in range(nmass_out.shape[0]):
      bsm = body_subtreemass[w % body_subtreemass.shape[0], nbid]
      m_base = bsm if bsm > 0.0 else body_mass[w % body_mass.shape[0], nbid]
      nmass_out[w, ng] = m_base + dof_armature[w % dof_armature.shape[0], da] + emass
    isflexvert_body_out[nbid] = 1
    own_out[da] = True
    own_out[da + 1] = True
    own_out[da + 2] = True
    isflexdof_out[da] = True
    isflexdof_out[da + 1] = True
    isflexdof_out[da + 2] = True
    flex_has_dyn_node_out[f] = 1
  else:
    node_dofadr_out[ng] = -1
    for w in range(nmass_out.shape[0]):
      nmass_out[w, ng] = 0.0


@wp.kernel
def _ipc_init_trees_kernel(
  # Model:
  body_dofnum: wp.array[int],
  body_dofadr: wp.array[int],
  dof_treeid: wp.array[int],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  # In:
  isflexvert_body: wp.array[int],
  # Out:
  isartictree_out: wp.array[bool],
  own_out: wp.array[bool],
):
  """Identifies non-flex articulated trees and marks their DOFs as owned by IPC."""
  b = wp.tid()
  if b == 0 or body_dofnum[b] == 0 or isflexvert_body[b] != 0:
    return
  t = dof_treeid[body_dofadr[b]]
  isartictree_out[t] = True
  t_da = tree_dofadr[t]
  t_dn = tree_dofnum[t]
  for i in range(t_dn):
    own_out[t_da + i] = True


@cache_kernel
def _ipc_init_pins_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    body_parentid: wp.array[int],
    body_weldid: wp.array[int],
    body_jntnum: wp.array[int],
    body_jntadr: wp.array[int],
    body_treeid: wp.array[int],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_bvhadr: wp.array[int],
    flex_vertflexid: wp.array[int],
    # In:
    fidx: wp.array[int],
    pbody: wp.array[int],
    isartictree: wp.array[bool],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    pin_has_chain_out: wp.array[bool],
    pin_num_chain_out: wp.array[int],
    pin_chain_adr_out: wp.array[int],
    pin_chain_dof_out: wp.array[int],
    npin_dofs_out: wp.array[int],
    own_out: wp.array[bool],
    apinned_out: wp.array[int],
    npin_out: wp.array[int],
  ):
    """Extracts CSR slide joint chains for pinned direct flex vertices on articulated bodies."""
    vg = wp.tid()
    f = flex_vertflexid[vg]
    if (
      flex_interp[f] != 0
      or not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
      or fidx[vg] >= 0
    ):
      return
    b = pbody[vg]
    if b <= 0:
      return
    t = body_treeid[b]
    if t < 0 or not isartictree[t]:
      return

    cnt = int(0)
    curr = b
    while curr > 0:
      ja = body_jntadr[curr]
      for j in range(body_jntnum[curr]):
        if jnt_type[ja + j] == int(JointType.SLIDE):
          own_out[jnt_dofadr[ja + j]] = True
          cnt += 1
      curr = body_parentid[curr]
    if cnt == 0:
      return

    adr = wp.atomic_add(npin_dofs_out, 0, cnt)  # kernel_analyzer: ignore[atomic]
    max_pin_dofs = pin_chain_dof_out.shape[0]
    if adr + cnt > max_pin_dofs:
      if wp.static(bool(warn_overflow & OverflowType.BROADPHASE)):
        wp.printf(
          "IPC pinned vertex chain overflow (%d > %d)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
          adr + cnt,
          max_pin_dofs,
        )
      for w in range(overflow_out.shape[0]):
        wp.atomic_or(overflow_out, w, wp.static(OverflowType.BROADPHASE))
      return

    # chain dofs are stored in reverse traversal order (root first)
    k = adr + cnt - 1
    curr = b
    while curr > 0:
      ja = body_jntadr[curr]
      for j in range(body_jntnum[curr]):
        if jnt_type[ja + j] == int(JointType.SLIDE):
          pin_chain_dof_out[k] = jnt_dofadr[ja + j]
          k -= 1
      curr = body_parentid[curr]

    pin_has_chain_out[vg] = True
    pin_num_chain_out[vg] = cnt
    pin_chain_adr_out[vg] = adr
    apinned_out[t] = 1
    wp.atomic_add(npin_out, body_weldid[b], 1)  # kernel_analyzer: ignore[atomic]

  return kernel


@cache_kernel
def _ipc_init_node_pins_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_enableflags: int,
    body_parentid: wp.array[int],
    body_weldid: wp.array[int],
    body_jntnum: wp.array[int],
    body_jntadr: wp.array[int],
    body_treeid: wp.array[int],
    jnt_type: wp.array[int],
    jnt_dofadr: wp.array[int],
    flex_ipc: wp.array[bool],
    flex_dim: wp.array[int],
    flex_interp: wp.array[int],
    flex_shellnum: wp.array[int],
    flex_bvhadr: wp.array[int],
    flex_nodeflexid: wp.array[int],
    # In:
    node_dofadr: wp.array[int],
    node_pbody: wp.array[int],
    isartictree: wp.array[bool],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    node_pin_has_chain_out: wp.array[bool],
    node_pin_num_chain_out: wp.array[int],
    node_pin_chain_adr_out: wp.array[int],
    node_pin_chain_dof_out: wp.array[int],
    node_npin_dofs_out: wp.array[int],
    own_out: wp.array[bool],
    apinned_out: wp.array[int],
    npin_out: wp.array[int],
    flex_has_dyn_node_out: wp.array[int],
  ):
    """Extracts CSR slide joint chains for trilinear IPC lattice nodes on articulated bodies."""
    ng = wp.tid()
    f = flex_nodeflexid[ng]
    if (
      flex_interp[f] != 1
      or not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
      or node_dofadr[ng] >= 0
    ):
      return
    b = node_pbody[ng]
    if b <= 0:
      return
    t = body_treeid[b]
    if t < 0 or not isartictree[t]:
      return

    cnt = int(0)
    curr = b
    while curr > 0:
      ja = body_jntadr[curr]
      for j in range(body_jntnum[curr]):
        if jnt_type[ja + j] == int(JointType.SLIDE):
          own_out[jnt_dofadr[ja + j]] = True
          cnt += 1
      curr = body_parentid[curr]
    if cnt == 0:
      return

    adr = wp.atomic_add(node_npin_dofs_out, 0, cnt)  # kernel_analyzer: ignore[atomic]
    max_pin_dofs = node_pin_chain_dof_out.shape[0]
    if adr + cnt > max_pin_dofs:
      if wp.static(bool(warn_overflow & OverflowType.BROADPHASE)):
        wp.printf(
          "IPC pinned node chain overflow (%d > %d)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.BROADPHASE (or = 0 for all)\n",
          adr + cnt,
          max_pin_dofs,
        )
      for w in range(overflow_out.shape[0]):
        wp.atomic_or(overflow_out, w, wp.static(OverflowType.BROADPHASE))
      return

    k = adr + cnt - 1
    curr = b
    while curr > 0:
      ja = body_jntadr[curr]
      for j in range(body_jntnum[curr]):
        if jnt_type[ja + j] == int(JointType.SLIDE):
          node_pin_chain_dof_out[k] = jnt_dofadr[ja + j]
          k -= 1
      curr = body_parentid[curr]

    node_pin_has_chain_out[ng] = True
    node_pin_num_chain_out[ng] = cnt
    node_pin_chain_adr_out[ng] = adr
    apinned_out[t] = 1
    wp.atomic_add(npin_out, body_weldid[b], 1)  # kernel_analyzer: ignore[atomic]
    flex_has_dyn_node_out[f] = 1

  return kernel


@wp.kernel
def _ipc_finalize_meta_kernel(
  # Model:
  nv: int,
  nflexvert: int,
  body_weldid: wp.array[int],
  body_subtreemass: wp.array2d[float],
  dof_treeid: wp.array[int],
  # In:
  isflexdof: wp.array[bool],
  apinned: wp.array[int],
  pin_has_chain: wp.array[bool],
  pbody: wp.array[int],
  npin: wp.array[int],
  # Out:
  is_throttled_out: wp.array[bool],
  mass_out: wp.array2d[float],
):
  """Sets per-DOF CCD throttling flags and distributes carrier subtree mass to pinned vertices."""
  tid = wp.tid()
  if tid < nv:
    treeid = dof_treeid[tid]
    is_throttled_out[tid] = isflexdof[tid] or (treeid >= 0 and apinned[treeid] != 0)
  if tid < nflexvert:
    if pin_has_chain[tid]:
      wb = body_weldid[pbody[tid]]
      np_b = npin[wb]
      if np_b > 0:
        inv_np = 1.0 / float(np_b)
        for w in range(mass_out.shape[0]):
          mass_out[w, tid] = body_subtreemass[w % body_subtreemass.shape[0], wb] * inv_np


@wp.kernel
def _ipc_finalize_nodes_kernel(
  # Model:
  opt_disableflags: int,
  body_weldid: wp.array[int],
  body_jntnum: wp.array[int],
  body_jntadr: wp.array[int],
  body_dofnum: wp.array[int],
  body_subtreemass: wp.array2d[float],
  jnt_type: wp.array[int],
  ipc_node_emass: wp.array[float],
  # In:
  node_pin_has_chain: wp.array[bool],
  node_pbody: wp.array[int],
  npin: wp.array[int],
  # Out:
  nmass_out: wp.array2d[float],
):
  """Distributes carrier subtree mass and elastic stiffness floor to slide-chain lattice nodes."""
  ng = wp.tid()
  if not node_pin_has_chain[ng]:
    return
  nbid = node_pbody[ng]
  wb = body_weldid[nbid]
  np_b = npin[wb]
  if np_b <= 0:
    return
  inv_np = 1.0 / float(np_b)
  add_emass = float(0.0)
  if (
    wb == nbid
    and body_dofnum[nbid] == 3
    and body_jntnum[nbid] == 3
    and np_b == 1
    and not bool(opt_disableflags & int(DisableBit.SPRING))
  ):
    ja = body_jntadr[nbid]
    if (
      jnt_type[ja] == int(JointType.SLIDE)
      and jnt_type[ja + 1] == int(JointType.SLIDE)
      and jnt_type[ja + 2] == int(JointType.SLIDE)
    ):
      add_emass = ipc_node_emass[ng]
  for w in range(nmass_out.shape[0]):
    nmass_out[w, ng] = body_subtreemass[w % body_subtreemass.shape[0], wb] * inv_np + add_emass


@wp.kernel
def _ipc_init_interp_verts_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  # In:
  flex_has_dyn_node: wp.array[int],
  node_dofadr: wp.array[int],
  node_pin_has_chain: wp.array[bool],
  nmass: wp.array2d[float],
  # Out:
  fidx_out: wp.array[int],
  mass_out: wp.array2d[float],
):
  """Sets moving flags (fidx) and isolated effective vertex mass for trilinear IPC vertices."""
  vg = wp.tid()
  f = flex_vertflexid[vg]
  if (
    flex_interp[f] != 1
    or not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
  ):
    return
  if flex_has_dyn_node[f] != 0:
    fidx_out[vg] = vg
  nodes, weights = _trilinear_vert_weights(flex_cellnum, flex_nodeadr, flex_vertcell, flex_vert0, f, vg)
  w_dyn = vec8()
  for q in range(8):
    wq = weights[q]
    ni = nodes[q]
    if wq != 0.0 and (node_dofadr[ni] >= 0 or node_pin_has_chain[ni]):
      w_dyn[q] = wq
  for w in range(mass_out.shape[0]):
    inv_m = float(0.0)
    m_dyn_max = float(0.0)
    for q in range(8):
      wq = w_dyn[q]
      if wq == 0.0:
        continue
      nm = nmass[w, nodes[q]]
      if nm > 0.0:
        inv_m += (wq * wq) / nm
        if nm > m_dyn_max:
          m_dyn_max = nm
    if inv_m > 0.0:
      mv = 1.0 / inv_m
      mcap = 10000.0 * m_dyn_max
      mass_out[w, vg] = mv if mv < mcap else mcap
    else:
      mass_out[w, vg] = 0.0


@wp.kernel
def _ipc_init_fric_meta_kernel(
  # Data in:
  nworld_in: int,
  # Out:
  fric_worldid_out: wp.array[int],
  fric_nworld_out: wp.array[int],
):
  """Initializes friction world-id mapping and world count on device (graph-capture safe)."""
  worldid = wp.tid()
  fric_worldid_out[worldid] = worldid
  if worldid == 0:
    fric_nworld_out[0] = nworld_in


def _ipc_init_topology(m: Model, d: Data, ws: IpcWorkspace):
  """Populates IPC vertex, node, DOF, pinned-chain, and static geom topology arrays on GPU."""
  has_interp = _has_active_ipc_interp(m)
  ws.nvertbody.zero_()
  ws.nnodebody.zero_()
  ws.isflexvert_body.zero_()
  ws.npin.zero_()
  ws.apinned.zero_()
  ws.own.zero_()
  ws.isflexdof.zero_()
  ws.isartictree.zero_()
  ws.pin_has_chain.zero_()
  ws.pin_num_chain.zero_()
  ws.npin_dofs.zero_()
  if has_interp:
    ws.node_pin_has_chain.zero_()
    ws.node_pin_num_chain.zero_()
    ws.node_npin_dofs.zero_()
    ws.flex_has_dyn_node.zero_()

  wp.launch(
    _ipc_count_body_verts_kernel,
    dim=m.nflexvert,
    inputs=[m.body_weldid, m.flex_interp, m.flex_vertbodyid, m.flex_vertflexid],
    outputs=[ws.nvertbody],
  )
  wp.launch(
    _ipc_count_body_nodes_kernel,
    dim=m.nflexnode,
    inputs=[m.body_weldid, m.flex_interp, m.flex_nodebodyid, m.flex_nodeflexid],
    outputs=[ws.nnodebody],
  )
  wp.launch(
    _ipc_init_verts_and_bodies_kernel,
    dim=m.nflexvert,
    inputs=[
      m.opt.enableflags,
      m.body_jntnum,
      m.body_jntadr,
      m.body_dofadr,
      m.body_mass,
      m.body_subtreemass,
      m.jnt_type,
      m.dof_armature,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_vertbodyid,
      m.flex_vert,
      m.flex_radius,
      m.flex_centered,
      m.flex_bvhadr,
      m.flex_vertflexid,
      ws.nvertbody,
      ws.nnodebody,
    ],
    outputs=[
      ws.dofadr,
      ws.fidx,
      ws.mass,
      ws.rad,
      ws.pbody,
      ws.isflexvert_body,
      ws.own,
      ws.isflexdof,
    ],
  )
  if has_interp:
    wp.launch(
      _ipc_init_nodes_and_bodies_kernel,
      dim=m.nflexnode,
      inputs=[
        m.opt.disableflags,
        m.opt.enableflags,
        m.body_parentid,
        m.body_weldid,
        m.body_jntnum,
        m.body_jntadr,
        m.body_dofnum,
        m.body_dofadr,
        m.body_treeid,
        m.body_mass,
        m.body_subtreemass,
        m.jnt_type,
        m.jnt_axis,
        m.dof_armature,
        m.tree_dofnum,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_shellnum,
        m.flex_nodebodyid,
        m.flex_node,
        m.flex_centered,
        m.flex_bvhadr,
        m.flex_nodeflexid,
        m.ipc_node_emass,
        ws.nvertbody,
        ws.nnodebody,
      ],
      outputs=[
        ws.node_dofadr,
        ws.node_pbody,
        ws.nmass,
        ws.isflexvert_body,
        ws.own,
        ws.isflexdof,
        ws.flex_has_dyn_node,
      ],
    )
  wp.launch(
    _ipc_init_trees_kernel,
    dim=m.nbody,
    inputs=[
      m.body_dofnum,
      m.body_dofadr,
      m.dof_treeid,
      m.tree_dofadr,
      m.tree_dofnum,
      ws.isflexvert_body,
    ],
    outputs=[ws.isartictree, ws.own],
  )
  wp.launch(
    _ipc_init_pins_kernel(int(m.opt.warn_overflow)),
    dim=m.nflexvert,
    inputs=[
      m.opt.enableflags,
      m.body_parentid,
      m.body_weldid,
      m.body_jntnum,
      m.body_jntadr,
      m.body_treeid,
      m.jnt_type,
      m.jnt_dofadr,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      ws.fidx,
      ws.pbody,
      ws.isartictree,
    ],
    outputs=[
      d.overflow,
      ws.pin_has_chain,
      ws.pin_num_chain,
      ws.pin_chain_adr,
      ws.pin_chain_dof,
      ws.npin_dofs,
      ws.own,
      ws.apinned,
      ws.npin,
    ],
  )
  if has_interp:
    wp.launch(
      _ipc_init_node_pins_kernel(int(m.opt.warn_overflow)),
      dim=m.nflexnode,
      inputs=[
        m.opt.enableflags,
        m.body_parentid,
        m.body_weldid,
        m.body_jntnum,
        m.body_jntadr,
        m.body_treeid,
        m.jnt_type,
        m.jnt_dofadr,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_shellnum,
        m.flex_bvhadr,
        m.flex_nodeflexid,
        ws.node_dofadr,
        ws.node_pbody,
        ws.isartictree,
      ],
      outputs=[
        d.overflow,
        ws.node_pin_has_chain,
        ws.node_pin_num_chain,
        ws.node_pin_chain_adr,
        ws.node_pin_chain_dof,
        ws.node_npin_dofs,
        ws.own,
        ws.apinned,
        ws.npin,
        ws.flex_has_dyn_node,
      ],
    )
  wp.launch(
    _ipc_finalize_meta_kernel,
    dim=max(m.nv, m.nflexvert, 1),
    inputs=[
      m.nv,
      m.nflexvert,
      m.body_weldid,
      m.body_subtreemass,
      m.dof_treeid,
      ws.isflexdof,
      ws.apinned,
      ws.pin_has_chain,
      ws.pbody,
      ws.npin,
    ],
    outputs=[ws.is_throttled, ws.mass],
  )
  if has_interp:
    wp.launch(
      _ipc_finalize_nodes_kernel,
      dim=m.nflexnode,
      inputs=[
        m.opt.disableflags,
        m.body_weldid,
        m.body_jntnum,
        m.body_jntadr,
        m.body_dofnum,
        m.body_subtreemass,
        m.jnt_type,
        m.ipc_node_emass,
        ws.node_pin_has_chain,
        ws.node_pbody,
        ws.npin,
      ],
      outputs=[ws.nmass],
    )
    wp.launch(
      _ipc_init_interp_verts_kernel,
      dim=m.nflexvert,
      inputs=[
        m.opt.enableflags,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_shellnum,
        m.flex_vertcell,
        m.flex_vert0,
        m.flex_bvhadr,
        m.flex_vertflexid,
        ws.flex_has_dyn_node,
        ws.node_dofadr,
        ws.node_pin_has_chain,
        ws.nmass,
      ],
      outputs=[ws.fidx, ws.mass],
    )
  wp.launch(
    ipc_init_geom_features_kernel,
    dim=ws.ngv.shape[0],
    inputs=[
      m.ngeom,
      m.nmesh,
      m.body_weldid,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_bodyid,
      m.geom_dataid,
      m.mesh_vertadr,
      m.mesh_vertnum,
      m.mesh_vert,
      m.mesh_polynum,
      m.mesh_polyadr,
      m.mesh_polyvertadr,
      m.mesh_polyvertnum,
      m.mesh_polyvert,
    ],
    outputs=[
      ws.ngv,
      ws.nge,
      ws.geom_corner_loc,
      ws.corner_geom,
      ws.geom_edge_loc,
      ws.edge_geom,
    ],
  )
  wp.launch(
    _ipc_init_fric_meta_kernel,
    dim=d.nworld,
    inputs=[d.nworld],
    outputs=[ws.fric_worldid, ws.fric_nworld],
  )
  wp.launch(
    ipc_init_cand0_meta_kernel,
    dim=m.nflex,
    inputs=[
      m.ngeom,
      m.opt.enableflags,
      m.body_weldid,
      m.geom_type,
      m.geom_contype,
      m.geom_conaffinity,
      m.geom_bodyid,
      m.geom_dataid,
      m.flex_contype,
      m.flex_conaffinity,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_vertadr,
      m.flex_vertnum,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.ipc_vert_is_surf,
      ws.rad,
    ],
    outputs=[ws.frmin, ws.flex_has_geom],
  )


def _get_ipc_workspace(m: Model, d: Data) -> IpcWorkspace:
  """Allocates GPU workspace arrays for IPC and initializes static topology.

  Each array is allocated once per call; arrays with disjoint lifetimes within a step share
  storage (ret_* alias pair_* and aset_ld0, vmin aliases dl, and the free-flight velocity wtil
  is reused for the merit acceleration and the committed velocity).
  """
  has_interp = _has_active_ipc_interp(m)
  nv = max(m.nv, 1)
  nbody = max(m.nbody, 1)
  ntree = max(m.ntree, 1)
  ngeom = max(m.ngeom, 1)
  nfv = max(m.nflexvert, 1)
  nfn = max(m.nflexnode, 1) if has_interp else 1
  nflex = max(m.nflex, 1)
  nbvh_dyn = max(m.nbvhdynamic, 1)
  nconmax = max(d.naconmax // d.nworld, 1)
  nccdmax = max(d.naccdmax // d.nworld, 1)
  max_pin_dofs = max(m.nflexvert * m.ipc_max_pin_dofs, 1)
  max_node_pin_dofs = max(m.nflexnode * m.ipc_max_pin_dofs, 1) if has_interp else 1
  max_ngv = max(m.ipc_max_ngv, 1)
  max_nge = max(m.ipc_max_nge, 1)
  max_aset = nconmax if m.nflexvert > 0 else 1
  max_cand = nccdmax if m.nflexvert > 0 else 1
  fric_max_dof = m.ipc_fric_max_dof if has_interp else max(min(m.nv, 4 * max(3, m.ipc_max_pin_dofs)), 1)

  def vec_nv():
    return wp.empty((d.nworld, nv), dtype=float, device=d.qacc.device)

  def vec3_nfv():
    return wp.empty((d.nworld, nfv), dtype=wp.vec3, device=d.qacc.device)

  def int_nworld():
    return wp.zeros(d.nworld, dtype=int, device=d.qacc.device)

  def float_nworld():
    return wp.zeros(d.nworld, dtype=float, device=d.qacc.device)

  def aset(dtype):
    return wp.empty((d.nworld, max_aset), dtype=dtype, device=d.qacc.device)

  def cand(dtype):
    return wp.empty((d.nworld, max_cand), dtype=dtype, device=d.qacc.device)

  def cond():
    return wp.zeros(1, dtype=int, device=d.qacc.device)

  aset_ld0 = aset(float)
  pair_liv = aset(wp.vec4i)
  pair_lniv = wp.zeros((d.nworld, max_aset), dtype=int, device=d.qacc.device)
  pair_rownnz = aset(int)
  pair_in_ws = aset(int)
  dl = wp.empty((d.nworld, nfv), dtype=float, device=d.qacc.device)
  fric_nrows = d.nworld * 2 * max_aset

  ws = IpcWorkspace(
    w=vec_nv(),
    wfree=vec_nv(),
    wtil=vec_nv(),
    ddw=vec_nv(),
    # zero-initialized (and zeroed on skipped worlds) because eff_mul_m takes a bool skip mask,
    # whereas world_done and ls_done are int arrays
    da=wp.zeros((d.nworld, nv), dtype=float, device=d.qacc.device),
    M_da=vec_nv(),
    merit_qacc0=wp.zeros((d.nworld, nv), dtype=float, device=d.qacc.device),
    merit_Ma0=wp.zeros((d.nworld, nv), dtype=float, device=d.qacc.device),
    wn=vec_nv(),
    xold=vec3_nfv(),
    x=vec3_nfv(),
    xtil=vec3_nfv(),
    xfree=vec3_nfv(),
    xn=vec3_nfv(),
    pvel=vec3_nfv(),
    beta=float_nworld(),
    world_done=int_nworld(),
    stall=int_nworld(),
    saved_nefc=int_nworld(),
    saved_jtdaj_nblock=int_nworld(),
    active_count=int_nworld(),
    active_nnz=int_nworld(),
    total_solver_niter=int_nworld(),
    newton_converged=int_nworld(),
    last_ls_alpha=float_nworld(),
    ls_done=int_nworld(),
    ls_accept=int_nworld(),
    merit_energy=float_nworld(),
    merit_energy_trial=float_nworld(),
    nvertbody=wp.empty(nbody, dtype=int, device=d.qacc.device),
    nnodebody=wp.empty(nbody, dtype=int, device=d.qacc.device),
    isflexvert_body=wp.empty(nbody, dtype=int, device=d.qacc.device),
    npin=wp.empty(nbody, dtype=int, device=d.qacc.device),
    apinned=wp.empty(ntree, dtype=int, device=d.qacc.device),
    dofadr=wp.empty(nfv, dtype=int, device=d.qacc.device),
    fidx=wp.empty(nfv, dtype=int, device=d.qacc.device),
    mass=wp.empty((d.nworld, nfv), dtype=float, device=d.qacc.device),
    rad=wp.empty(nfv, dtype=float, device=d.qacc.device),
    pbody=wp.empty(nfv, dtype=int, device=d.qacc.device),
    own=wp.empty(nv, dtype=bool, device=d.qacc.device),
    isflexdof=wp.empty(nv, dtype=bool, device=d.qacc.device),
    isartictree=wp.empty(ntree, dtype=bool, device=d.qacc.device),
    is_throttled=wp.empty(nv, dtype=bool, device=d.qacc.device),
    pin_has_chain=wp.empty(nfv, dtype=bool, device=d.qacc.device),
    pin_num_chain=wp.empty(nfv, dtype=int, device=d.qacc.device),
    pin_chain_adr=wp.empty(nfv, dtype=int, device=d.qacc.device),
    pin_chain_dof=wp.empty(max_pin_dofs, dtype=int, device=d.qacc.device),
    npin_dofs=wp.empty(1, dtype=int, device=d.qacc.device),
    pin_dof_axis=wp.empty((d.nworld, nv), dtype=wp.vec3, device=d.qacc.device),
    node_dofadr=wp.empty(nfn, dtype=int, device=d.qacc.device),
    node_pbody=wp.empty(nfn, dtype=int, device=d.qacc.device),
    node_pin_has_chain=wp.empty(nfn, dtype=bool, device=d.qacc.device),
    node_pin_num_chain=wp.empty(nfn, dtype=int, device=d.qacc.device),
    node_pin_chain_adr=wp.empty(nfn, dtype=int, device=d.qacc.device),
    node_pin_chain_dof=wp.empty(max_node_pin_dofs, dtype=int, device=d.qacc.device),
    node_npin_dofs=wp.empty(1, dtype=int, device=d.qacc.device),
    nmass=wp.empty((d.nworld, nfn), dtype=float, device=d.qacc.device),
    narea=wp.empty((d.nworld, nfn), dtype=float, device=d.qacc.device),
    nxold=wp.empty((d.nworld, nfn), dtype=wp.vec3, device=d.qacc.device),
    nx=wp.empty((d.nworld, nfn), dtype=wp.vec3, device=d.qacc.device),
    nvel=wp.empty((d.nworld, nfn), dtype=wp.vec3, device=d.qacc.device),
    flex_has_dyn_node=wp.empty(nflex, dtype=int, device=d.qacc.device),
    max_ngv=max_ngv,
    max_nge=max_nge,
    ngv=int_nworld(),
    nge=int_nworld(),
    geom_corner_loc=wp.empty((d.nworld, max_ngv), dtype=wp.vec3, device=d.qacc.device),
    geom_corners=wp.empty((d.nworld, max_ngv), dtype=wp.vec3, device=d.qacc.device),
    corner_geom=wp.empty((d.nworld, max_ngv), dtype=int, device=d.qacc.device),
    geom_edge_loc=wp.empty((d.nworld, max_nge, 2), dtype=wp.vec3, device=d.qacc.device),
    geom_edges=wp.empty((d.nworld, max_nge, 2), dtype=wp.vec3, device=d.qacc.device),
    edge_geom=wp.empty((d.nworld, max_nge), dtype=int, device=d.qacc.device),
    geom_aabb_min=wp.empty((d.nworld, ngeom), dtype=wp.vec3, device=d.qacc.device),
    geom_aabb_max=wp.empty((d.nworld, ngeom), dtype=wp.vec3, device=d.qacc.device),
    max_aset=max_aset,
    max_cand=max_cand,
    naset=int_nworld(),
    aset_type=aset(int),
    aset_idx=aset(wp.vec4i),
    aset_geom=aset(int),
    aset_standoff=aset(float),
    aset_mu=aset(float),
    aset_ld0=aset_ld0,
    aset_lam=aset(float),
    aset_cnt=aset(int),
    nret=int_nworld(),
    ret_type=pair_lniv,
    ret_idx=pair_liv,
    ret_geom=pair_rownnz,
    ret_lam=aset_ld0,
    ret_cnt=pair_in_ws,
    sort_key=wp.empty(2 * d.nworld * max_aset, dtype=int, device=d.qacc.device),
    sort_val=wp.empty(2 * d.nworld * max_aset, dtype=int, device=d.qacc.device),
    ncand=int_nworld(),
    cand_type=cand(int),
    cand_idx=cand(wp.vec4i),
    cand_geom=cand(int),
    cand_ld0=cand(float),
    cand_toi=cand(float),
    pair_ln=aset(wp.vec3),
    pair_lcw=aset(wp.vec4),
    pair_liv=pair_liv,
    pair_lniv=pair_lniv,
    pair_rownnz=pair_rownnz,
    pair_in_ws=pair_in_ws,
    vert_rem=wp.empty((d.nworld, nfv), dtype=float, device=d.qacc.device),
    vert_wsum=wp.empty((d.nworld, nfv), dtype=float, device=d.qacc.device),
    vert_nnew=wp.empty((d.nworld, nfv), dtype=int, device=d.qacc.device),
    pair_eng=aset(int),
    fric_max_dof=fric_max_dof,
    fric_dof=wp.empty((fric_nrows, fric_max_dof), dtype=int, device=d.qacc.device),
    fric_val=wp.empty((fric_nrows, fric_max_dof), dtype=float, device=d.qacc.device),
    fric_scale=wp.zeros(fric_nrows, dtype=float, device=d.qacc.device),
    fric_nnz=wp.zeros(fric_nrows, dtype=int, device=d.qacc.device),
    fric_worldid=wp.empty(d.nworld, dtype=int, device=d.qacc.device),
    fric_nworld=wp.empty(1, dtype=int, device=d.qacc.device),
    fric_world_skip=wp.empty(d.nworld, dtype=bool, device=d.qacc.device),
    efm_c_saved=wp.empty((d.nworld, m.nv), dtype=float, device=d.qacc.device),
    qacc_smooth_saved=wp.empty((d.nworld, m.nv), dtype=float, device=d.qacc.device),
    alpha_min=float_nworld(),
    vmin=dl,
    ws_nadd=int_nworld(),
    ws_done=int_nworld(),
    qfrc_rows=wp.zeros((d.nworld, nv), dtype=float, device=d.qacc.device),
    outer_cond=cond(),
    outer_iter=cond(),
    ws_cond=cond(),
    ws_iter=cond(),
    ls_cond=cond(),
    ls_iter=cond(),
    ws_entry=vec_nv(),
    init_ncand=int_nworld(),
    frmin=wp.zeros(nflex, dtype=float, device=d.qacc.device),
    flex_has_geom=wp.zeros(nflex, dtype=int, device=d.qacc.device),
    cand0_valid=int_nworld(),
    cand0_bad=int_nworld(),
    reuse_cand0=int_nworld(),
    discover_skip=int_nworld(),
    need_discover=cond(),
    any_reuse=cond(),
    dl=dl,
    fsweep=wp.empty((d.nworld, nflex), dtype=float, device=d.qacc.device),
    bvh_lower=wp.zeros((d.nworld, nbvh_dyn), dtype=wp.vec3, device=d.qacc.device),
    bvh_upper=wp.zeros((d.nworld, nbvh_dyn), dtype=wp.vec3, device=d.qacc.device),
    solver_ctx=solver.create_solver_context(m, d, inplace_cholesky=True),
  )
  _ipc_init_topology(m, d, ws)
  return ws


# active-set sort key passes, least significant first
_SORT_IDX23 = 0
_SORT_IDX01 = 1
_SORT_IDX3 = 2
_SORT_IDX2 = 3
_SORT_IDX1 = 4
_SORT_IDX0 = 5
_SORT_WORLD_TYPE_GEOM = 6
_SORT_GEOM = 7
_SORT_WORLD_TYPE = 8
_SORT_PAD = 2147483647


@wp.kernel
def _ipc_sort_aset_key_kernel(
  # In:
  mode: int,
  idx_base: int,
  geom_base: int,
  nret: wp.array[int],
  ret_type: wp.array2d[int],
  ret_idx: wp.array2d[wp.vec4i],
  ret_geom: wp.array2d[int],
  # Out:
  sort_key_out: wp.array[int],
  sort_val_out: wp.array[int],
):
  """Key of slot k for one stable radix pass over the active-set scratch, all worlds at once.

  The first pass seeds the permutation with the global scratch index, so equal keys keep the
  scratch order; padding slots sort last within their world.
  """
  worldid, k = wp.tid()
  cap = ret_type.shape[1]
  slot = worldid * cap + k
  if mode == _SORT_IDX23 or (mode == _SORT_IDX3 and idx_base == 0):
    sort_val_out[slot] = slot
  # the passes before the last mix the worlds: each slot holds a global scratch index
  g = sort_val_out[slot]
  w = g // cap
  i = g - w * cap
  n = wp.min(nret[w], cap)
  key = int(_SORT_PAD)
  if mode == _SORT_WORLD_TYPE_GEOM:
    # world most significant, so each world's cap slots return in place
    key = (w * 8 + 7) * geom_base
    if i < n:
      key = (w * 8 + ret_type[w, i]) * geom_base + ret_geom[w, i] + 1
  elif mode == _SORT_GEOM:
    if i < n:
      key = ret_geom[w, i] + 1
  elif mode == _SORT_WORLD_TYPE:
    # world most significant, so each world's cap slots return in place
    key = w * 8 + 7
    if i < n:
      key = w * 8 + ret_type[w, i]
  elif i < n:
    idx = _canon_idx(ret_type[w, i], ret_idx[w, i])
    if mode == _SORT_IDX23:
      key = idx[2] * idx_base + idx[3]
    elif mode == _SORT_IDX01:
      key = idx[0] * idx_base + idx[1]
    elif mode == _SORT_IDX3:
      key = idx[3]
    elif mode == _SORT_IDX2:
      key = idx[2]
    elif mode == _SORT_IDX1:
      key = idx[1]
    else:
      key = idx[0]
  sort_key_out[slot] = key


@wp.kernel(module="unique")
def _ipc_sort_aset_write_kernel(
  # In:
  rad: wp.array[float],
  mass: wp.array2d[float],
  nret: wp.array[int],
  ret_type: wp.array2d[int],
  ret_idx: wp.array2d[wp.vec4i],
  ret_geom: wp.array2d[int],
  ret_lam: wp.array2d[float],
  ret_cnt: wp.array2d[int],
  sort_val: wp.array[int],
  world_done: wp.array[int],
  # Out:
  naset_out: wp.array[int],
  aset_type_out: wp.array2d[int],
  aset_idx_out: wp.array2d[wp.vec4i],
  aset_geom_out: wp.array2d[int],
  aset_standoff_out: wp.array2d[float],
  aset_mu_out: wp.array2d[float],
  aset_lam_out: wp.array2d[float],
  aset_cnt_out: wp.array2d[int],
):
  """Writes deduplicated active-set entries in canonical (type, geom, _canon_idx) order."""
  worldid, tid = wp.tid()
  if world_done[worldid] != 0:
    return
  nthread = wp.block_dim()
  cap = ret_type.shape[1]
  n = wp.min(nret[worldid], cap)
  chunk = (n + nthread - 1) // nthread
  r0 = wp.min(tid * chunk, n)
  r1 = wp.min(r0 + chunk, n)

  cnt_local = int(0)
  for rank in range(r0, r1):
    unique = bool(True)
    if rank > 0:
      i = sort_val[worldid * cap + rank] - worldid * cap
      ip = sort_val[worldid * cap + rank - 1] - worldid * cap
      ti = ret_type[worldid, i]
      tp = ret_type[worldid, ip]
      unique = (
        ti != tp
        or ret_geom[worldid, i] != ret_geom[worldid, ip]
        or _idx_cmp(_canon_idx(ti, ret_idx[worldid, i]), _canon_idx(tp, ret_idx[worldid, ip])) != 0
      )
    if unique:
      cnt_local += 1

  dst = wp.untile(wp.tile_scan_exclusive(wp.tile(cnt_local)))
  n_unique = wp.tile_sum(wp.tile(cnt_local))[0]
  if tid == 0:
    naset_out[worldid] = n_unique

  for rank in range(r0, r1):
    i = sort_val[worldid * cap + rank] - worldid * cap
    ti = ret_type[worldid, i]
    idxi = ret_idx[worldid, i]
    gi = ret_geom[worldid, i]
    if rank > 0:
      ip = sort_val[worldid * cap + rank - 1] - worldid * cap
      tp = ret_type[worldid, ip]
      if ti == tp and gi == ret_geom[worldid, ip] and _idx_cmp(_canon_idx(ti, idxi), _canon_idx(tp, ret_idx[worldid, ip])) == 0:
        continue
    aset_type_out[worldid, dst] = ti
    aset_idx_out[worldid, dst] = idxi
    aset_geom_out[worldid, dst] = gi
    sm = _pair_standoff_and_mu(worldid, ti, idxi, rad, mass)
    aset_standoff_out[worldid, dst] = sm[0]
    aset_mu_out[worldid, dst] = sm[1]
    aset_lam_out[worldid, dst] = ret_lam[worldid, i]
    aset_cnt_out[worldid, dst] = ret_cnt[worldid, i]
    dst += 1


def _ipc_sort_aset(m: Model, d: Data, ws: IpcWorkspace):
  """Sorts and deduplicates active-set scratch into canonical (type, geom, _canon_idx) order.

  Index pairs share a pass when their key fits in 32 bits.
  """
  cap = ws.max_aset
  idx_base = max(m.nflexvert, m.nflexedge, m.nflexelem, ws.max_ngv, ws.max_nge) + 1
  geom_base = m.ngeom + 2
  if idx_base * idx_base < _SORT_PAD:
    modes = [_SORT_IDX23, _SORT_IDX01]
  else:
    modes = [_SORT_IDX3, _SORT_IDX2, _SORT_IDX1, _SORT_IDX0]
    idx_base = 0
  if d.nworld * 8 * geom_base < _SORT_PAD:
    modes.append(_SORT_WORLD_TYPE_GEOM)
  else:
    modes.extend([_SORT_GEOM, _SORT_WORLD_TYPE])
  for mode in modes:
    wp.launch(
      _ipc_sort_aset_key_kernel,
      dim=(d.nworld, cap),
      inputs=[mode, idx_base, geom_base, ws.nret, ws.ret_type, ws.ret_idx, ws.ret_geom],
      outputs=[ws.sort_key, ws.sort_val],
    )
    wp.utils.radix_sort_pairs(ws.sort_key, ws.sort_val, d.nworld * cap)
  wp.launch_tiled(
    _ipc_sort_aset_write_kernel,
    dim=d.nworld,
    block_dim=m.block_dim.ipc_publish,
    inputs=[
      ws.rad,
      ws.mass,
      ws.nret,
      ws.ret_type,
      ws.ret_idx,
      ws.ret_geom,
      ws.ret_lam,
      ws.ret_cnt,
      ws.sort_val,
      ws.world_done,
    ],
    outputs=[
      ws.naset,
      ws.aset_type,
      ws.aset_idx,
      ws.aset_geom,
      ws.aset_standoff,
      ws.aset_mu,
      ws.aset_lam,
      ws.aset_cnt,
    ],
  )


@cache_kernel
def _ipc_seed_active_set_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    flexvert_conage_in: wp.array2d[int],
    overflow_in: wp.array[int],
    # In:
    ncand: wp.array[int],
    cand_type: wp.array2d[int],
    cand_idx: wp.array2d[wp.vec4i],
    cand_geom: wp.array2d[int],
    world_done: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    init_ncand_out: wp.array[int],
    cand0_valid_out: wp.array[int],
    cand0_bad_out: wp.array[int],
    nret_out: wp.array[int],
    ret_type_out: wp.array2d[int],
    ret_idx_out: wp.array2d[wp.vec4i],
    ret_geom_out: wp.array2d[int],
    ret_lam_out: wp.array2d[float],
    ret_cnt_out: wp.array2d[int],
  ):
    """Seeds initial active-set scratch from step-start candidates with zero multipliers."""
    worldid, c = wp.tid()
    if world_done[worldid] != 0:
      return
    n_raw = ncand[worldid]
    n = wp.min(n_raw, cand_type.shape[1])
    max_aset = ret_type_out.shape[1]
    n_seed = wp.min(n, max_aset)
    if c == 0:
      init_ncand_out[worldid] = 1 if n > 0 else 0
      cand0_bad_out[worldid] = 0
      cand0_valid_out[worldid] = (
        1
        if (
          n_raw <= cand_type.shape[1]
          and n_raw <= max_aset
          and (overflow_in[worldid] & wp.static(int(OverflowType.BROADPHASE.value))) == 0
        )
        else 0
      )
      nret_out[worldid] = n_seed
      if n > max_aset:
        if wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)):
          wp.printf(
            "IPC active set overflow - please increase nconmax beyond %u or naconmax beyond %u\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
            max_aset,
            max_aset * nret_out.shape[0],
          )
        wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.NARROWPHASE))
    if c >= n_seed:
      return

    pt = cand_type[worldid, c]
    idx = cand_idx[worldid, c]
    gi = cand_geom[worldid, c]
    cnt = _con_age(flexvert_conage_in, worldid, pt, idx)

    ret_type_out[worldid, c] = pt
    ret_idx_out[worldid, c] = idx
    ret_geom_out[worldid, c] = gi
    ret_lam_out[worldid, c] = 0.0
    ret_cnt_out[worldid, c] = cnt

  return kernel


def _ipc_seed_active_set(m: Model, d: Data, ws: IpcWorkspace):
  """Seeds ws.ret from step-start candidates in ws.cand and rank-sorts into ws.aset."""
  wp.launch(
    _ipc_seed_active_set_kernel(int(m.opt.warn_overflow)),
    dim=(d.nworld, ws.max_aset),
    inputs=[
      d.flexvert_conage,
      d.overflow,
      ws.ncand,
      ws.cand_type,
      ws.cand_idx,
      ws.cand_geom,
      ws.world_done,
    ],
    outputs=[
      d.overflow,
      ws.init_ncand,
      ws.cand0_valid,
      ws.cand0_bad,
      ws.nret,
      ws.ret_type,
      ws.ret_idx,
      ws.ret_geom,
      ws.ret_lam,
      ws.ret_cnt,
    ],
  )
  _ipc_sort_aset(m, d, ws)


@wp.kernel
def _ipc_seed_lambda_init_kernel(
  # Data in:
  flexvert_lambda_in: wp.array2d[float],
  # Out:
  vert_rem_out: wp.array2d[float],
  vert_wsum_out: wp.array2d[float],
  vert_claimed_out: wp.array2d[float],
):
  """Initializes per-vertex load partitioning buffers for _ipc_seed_lambda."""
  worldid, v = wp.tid()
  vert_rem_out[worldid, v] = flexvert_lambda_in[worldid, v]
  vert_wsum_out[worldid, v] = 0.0
  vert_claimed_out[worldid, v] = 0.0


@cache_kernel
def _ipc_seed_lambda_engage_kernel(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_standoff: wp.array2d[float],
    aset_mu: wp.array2d[float],
    aset_ld0: wp.array2d[float],
    pair_ln: wp.array2d[wp.vec3],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    vert_rem: wp.array2d[float],
    # Out:
    aset_lam_out: wp.array2d[float],
    pair_eng_out: wp.array2d[int],
    vert_wsum_out: wp.array2d[float],
  ):
    """Engages resting pairs and accumulates |lcw| weights of two-sided flex-flex pairs."""
    worldid, s = wp.tid()
    if s >= wp.min(naset[worldid], aset_type.shape[1]):
      return
    aset_lam_out[worldid, s] = 0.0
    pair_eng_out[worldid, s] = 0
    lniv = pair_lniv[worldid, s]
    ln = pair_ln[worldid, s]
    if lniv <= 0 or wp.dot(ln, ln) < 0.25:
      return
    liv = pair_liv[worldid, s]
    smax = float(0.0)
    for p in range(lniv):
      lv = vert_rem[worldid, liv[p]]
      if lv > smax:
        smax = lv
    if smax <= 0.0:
      return
    delta = aset_standoff[worldid, s]
    mu = aset_mu[worldid, s]
    if aset_ld0[worldid, s] - delta > wp.max(1e-3 * delta, math.safe_div(smax, mu)):
      return
    pair_eng_out[worldid, s] = 1
    pt = aset_type[worldid, s]
    if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.FLEX_EDGE_EDGE):
      lcw = pair_lcw[worldid, s]
      for p in range(lniv):
        wp.atomic_add(vert_wsum_out, worldid, liv[p], wp.abs(lcw[p]))

  return kernel


@cache_kernel
def _ipc_seed_lambda_two_sided_kernel(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    pair_eng: wp.array2d[int],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    vert_rem: wp.array2d[float],
    vert_wsum: wp.array2d[float],
    # Out:
    aset_lam_out: wp.array2d[float],
    vert_claimed_out: wp.array2d[float],
  ):
    """Partitions vertex normal load across engaged two-sided flex-flex pairs."""
    worldid, s = wp.tid()
    if s >= wp.min(naset[worldid], aset_type.shape[1]) or pair_eng[worldid, s] == 0:
      return
    pt = aset_type[worldid, s]
    if pt != int(FlexPairType.FLEX_VERT_TRI) and pt != int(FlexPairType.FLEX_EDGE_EDGE):
      return
    lniv = pair_lniv[worldid, s]
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    fpos = float(0.0)
    fneg = float(0.0)
    all_pos = int(1)
    all_neg = int(1)
    for p in range(lniv):
      v = liv[p]
      w_p = lcw[p]
      rv = vert_rem[worldid, v]
      ws_v = vert_wsum[worldid, v]
      if w_p > 1e-6:
        if rv <= 0.0:
          all_pos = 0
        if ws_v > 0.0:
          fpos += rv * (w_p / ws_v)
      elif w_p < -1e-6:
        if rv <= 0.0:
          all_neg = 0
        if ws_v > 0.0:
          fneg += rv * (-w_p / ws_v)
    if all_pos != 0 and all_neg != 0:
      lam = wp.min(fpos, fneg)
    elif all_pos != 0:
      lam = fpos
    elif all_neg != 0:
      lam = fneg
    else:
      lam = wp.max(fpos, fneg)
    aset_lam_out[worldid, s] = lam
    if lam > 0.0:
      for p in range(lniv):
        wp.atomic_add(vert_claimed_out, worldid, liv[p], lam * wp.abs(lcw[p]))

  return kernel


@wp.kernel
def _ipc_seed_lambda_sub_claimed_kernel(
  # In:
  vert_claimed: wp.array2d[float],
  # Out:
  vert_rem_out: wp.array2d[float],
  vert_wsum_out: wp.array2d[float],
):
  """Subtracts two-sided claimed load from remaining vertex load and resets wsum."""
  worldid, v = wp.tid()
  vert_rem_out[worldid, v] = wp.max(0.0, vert_rem_out[worldid, v] - vert_claimed[worldid, v])
  vert_wsum_out[worldid, v] = 0.0


@cache_kernel
def _ipc_seed_lambda_one_sided_wsum_kernel(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    pair_eng: wp.array2d[int],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    # Out:
    vert_wsum_out: wp.array2d[float],
  ):
    """Accumulates |lcw| weights of engaged one-sided flex-geom pairs."""
    worldid, s = wp.tid()
    if s >= wp.min(naset[worldid], aset_type.shape[1]) or pair_eng[worldid, s] == 0:
      return
    pt = aset_type[worldid, s]
    if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.FLEX_EDGE_EDGE):
      return
    lniv = pair_lniv[worldid, s]
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    for p in range(lniv):
      wp.atomic_add(vert_wsum_out, worldid, liv[p], wp.abs(lcw[p]))

  return kernel


@wp.kernel
def _ipc_seed_lambda_one_sided_kernel(
  # In:
  naset: wp.array[int],
  aset_type: wp.array2d[int],
  pair_eng: wp.array2d[int],
  pair_liv: wp.array2d[wp.vec4i],
  pair_lcw: wp.array2d[wp.vec4],
  pair_lniv: wp.array2d[int],
  vert_rem: wp.array2d[float],
  vert_wsum: wp.array2d[float],
  # Out:
  aset_lam_out: wp.array2d[float],
):
  """Partitions remaining vertex normal load across engaged one-sided flex-geom pairs."""
  worldid, s = wp.tid()
  if s >= wp.min(naset[worldid], aset_type.shape[1]) or pair_eng[worldid, s] == 0:
    return
  pt = aset_type[worldid, s]
  if pt == int(FlexPairType.FLEX_VERT_TRI) or pt == int(FlexPairType.FLEX_EDGE_EDGE):
    return
  lniv = pair_lniv[worldid, s]
  liv = pair_liv[worldid, s]
  lcw = pair_lcw[worldid, s]
  fn = float(0.0)
  for p in range(lniv):
    v = liv[p]
    w_p = wp.abs(lcw[p])
    ws_v = vert_wsum[worldid, v]
    if w_p > 0.0 and ws_v > 0.0:
      fn += vert_rem[worldid, v] * (w_p / ws_v)
  aset_lam_out[worldid, s] = fn


def _ipc_seed_lambda(m: Model, d: Data, ws: IpcWorkspace, max_aset: int):
  """Warm-starts seeded pair multipliers from flexvert_lambda after linearization at xfree."""
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _ipc_seed_lambda_init_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[d.flexvert_lambda],
    outputs=[ws.vert_rem, ws.vert_wsum, ws.dl],
  )
  wp.launch(
    _ipc_seed_lambda_engage_kernel(det_atomics),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.aset_standoff,
      ws.aset_mu,
      ws.aset_ld0,
      ws.pair_ln,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.vert_rem,
    ],
    outputs=[ws.aset_lam, ws.pair_eng, ws.vert_wsum],
  )
  wp.launch(
    _ipc_seed_lambda_two_sided_kernel(det_atomics),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.pair_eng,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.vert_rem,
      ws.vert_wsum,
    ],
    outputs=[ws.aset_lam, ws.dl],
  )
  wp.launch(
    _ipc_seed_lambda_sub_claimed_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[ws.dl],
    outputs=[ws.vert_rem, ws.vert_wsum],
  )
  wp.launch(
    _ipc_seed_lambda_one_sided_wsum_kernel(det_atomics),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.pair_eng,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
    ],
    outputs=[ws.vert_wsum],
  )
  wp.launch(
    _ipc_seed_lambda_one_sided_kernel,
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.pair_eng,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.vert_rem,
      ws.vert_wsum,
    ],
    outputs=[ws.aset_lam],
  )


@cache_kernel
def _ipc_build_friction_kernel(has_interp: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    geom_condim: wp.array[int],
    geom_priority: wp.array[int],
    geom_friction: wp.array2d[wp.vec3],
    flex_condim: wp.array[int],
    flex_priority: wp.array[int],
    flex_friction: wp.array[wp.vec3],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_vertcell: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flex_vertflexid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    xquat_in: wp.array2d[wp.quat],
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_idx: wp.array2d[wp.vec4i],
    aset_geom: wp.array2d[int],
    aset_standoff: wp.array2d[float],
    aset_mu: wp.array2d[float],
    aset_ld0: wp.array2d[float],
    aset_lam: wp.array2d[float],
    pair_ln: wp.array2d[wp.vec3],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    dofadr: wp.array[int],
    pbody: wp.array[int],
    pin_has_chain: wp.array[bool],
    pin_num_chain: wp.array[int],
    pin_chain_adr: wp.array[int],
    pin_chain_dof: wp.array[int],
    pin_dof_axis: wp.array2d[wp.vec3],
    node_dofadr: wp.array[int],
    node_pbody: wp.array[int],
    node_pin_has_chain: wp.array[bool],
    node_pin_num_chain: wp.array[int],
    node_pin_chain_adr: wp.array[int],
    node_pin_chain_dof: wp.array[int],
    # Out:
    fric_dof_out: wp.array2d[int],
    fric_val_out: wp.array2d[float],
    fric_scale_out: wp.array[float],
    fric_nnz_out: wp.array[int],
    fric_world_skip_out: wp.array[bool],
  ):
    """Builds lagged Coulomb friction tangent rows for resting pairs (ipc_friction)."""
    worldid, s = wp.tid()
    max_aset = aset_type.shape[1]
    r0 = (worldid * max_aset + s) * 2
    r1 = r0 + 1
    fric_nnz_out[r0] = 0
    fric_scale_out[r0] = 0.0
    fric_nnz_out[r1] = 0
    fric_scale_out[r1] = 0.0

    if s >= wp.min(naset[worldid], max_aset):
      return
    fn = aset_lam[worldid, s]
    lniv = pair_lniv[worldid, s]
    ln = pair_ln[worldid, s]
    if lniv <= 0 or fn <= 0.0 or wp.dot(ln, ln) < 0.25:
      return
    delta = aset_standoff[worldid, s]
    if aset_ld0[worldid, s] - delta > IPC_FRIC_REST * delta:
      return
    mu_fric = _ipc_pair_friction(
      geom_condim,
      geom_priority,
      geom_friction,
      flex_condim,
      flex_priority,
      flex_friction,
      flex_vertflexid,
      worldid,
      aset_type[worldid, s],
      aset_idx[worldid, s],
      aset_geom[worldid, s],
    )
    if mu_fric <= 0.0:
      return

    frame = math.make_frame(ln)
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    max_dof = fric_dof_out.shape[1]
    t0 = frame[1]
    t1 = frame[2]
    rn0 = _ipc_tangent_row(
      xquat_in,
      dofadr,
      pbody,
      pin_has_chain,
      pin_num_chain,
      pin_chain_adr,
      pin_chain_dof,
      pin_dof_axis,
      worldid,
      r0,
      max_dof,
      lniv,
      liv,
      lcw,
      t0,
      fric_dof_out,
      fric_val_out,
    )
    rn1 = _ipc_tangent_row(
      xquat_in,
      dofadr,
      pbody,
      pin_has_chain,
      pin_num_chain,
      pin_chain_adr,
      pin_chain_dof,
      pin_dof_axis,
      worldid,
      r1,
      max_dof,
      lniv,
      liv,
      lcw,
      t1,
      fric_dof_out,
      fric_val_out,
    )
    if wp.static(has_interp):
      pnode, pnw, npn = _ipc_collect_interp_nodes(
        flex_interp,
        flex_cellnum,
        flex_nodeadr,
        flex_vertcell,
        flex_vert0,
        flex_vertflexid,
        node_dofadr,
        node_pin_has_chain,
        lniv,
        liv,
        lcw,
      )
      for i in range(npn):
        w = pnw[i]
        if w == 0.0:
          continue
        ni = pnode[i]
        da = node_dofadr[ni]
        if da >= 0:
          Rt = wp.transpose(math.quat_to_mat(xquat_in[worldid, node_pbody[ni]]))
          Rtt0 = Rt * t0
          Rtt1 = Rt * t1
          rn0 = _ipc_row_add(r0, max_dof, rn0, da, w * Rtt0[0], fric_dof_out, fric_val_out)
          rn0 = _ipc_row_add(r0, max_dof, rn0, da + 1, w * Rtt0[1], fric_dof_out, fric_val_out)
          rn0 = _ipc_row_add(r0, max_dof, rn0, da + 2, w * Rtt0[2], fric_dof_out, fric_val_out)
          rn1 = _ipc_row_add(r1, max_dof, rn1, da, w * Rtt1[0], fric_dof_out, fric_val_out)
          rn1 = _ipc_row_add(r1, max_dof, rn1, da + 1, w * Rtt1[1], fric_dof_out, fric_val_out)
          rn1 = _ipc_row_add(r1, max_dof, rn1, da + 2, w * Rtt1[2], fric_dof_out, fric_val_out)
        elif node_pin_has_chain[ni]:
          nchain = node_pin_num_chain[ni]
          adr = node_pin_chain_adr[ni]
          for j in range(nchain):
            jdof = node_pin_chain_dof[adr + j]
            ax = pin_dof_axis[worldid, jdof]
            rn0 = _ipc_row_add(r0, max_dof, rn0, jdof, w * wp.dot(t0, ax), fric_dof_out, fric_val_out)
            rn1 = _ipc_row_add(r1, max_dof, rn1, jdof, w * wp.dot(t1, ax), fric_dof_out, fric_val_out)
    if rn0 == 0 and rn1 == 0:
      return

    vt0 = float(0.0)
    for a in range(rn0):
      vt0 += fric_val_out[r0, a] * qvel_in[worldid, fric_dof_out[r0, a]]
    vt1 = float(0.0)
    for a in range(rn1):
      vt1 += fric_val_out[r1, a] * qvel_in[worldid, fric_dof_out[r1, a]]

    h = opt_timestep[worldid % opt_timestep.shape[0]]
    vt = wp.sqrt(vt0 * vt0 + vt1 * vt1)
    cf = wp.min(math.safe_div(mu_fric * fn, wp.max(vt, IPC_FRIC_VSLIP)), h * aset_mu[worldid, s])
    if rn0 > 0:
      fric_nnz_out[r0] = rn0
      fric_scale_out[r0] = h * cf
    if rn1 > 0:
      fric_nnz_out[r1] = rn1
      fric_scale_out[r1] = h * cf
    fric_world_skip_out[worldid] = False

  return kernel


@wp.kernel
def _ipc_active_area_mark_kernel(
  # Model:
  flex_interp: wp.array[int],
  flex_vertflexid: wp.array[int],
  # In:
  naset: wp.array[int],
  aset_standoff: wp.array2d[float],
  aset_ld0: wp.array2d[float],
  aset_lam: wp.array2d[float],
  pair_liv: wp.array2d[wp.vec4i],
  pair_lcw: wp.array2d[wp.vec4],
  pair_lniv: wp.array2d[int],
  world_done: wp.array[int],
  # Out:
  vert_active_out: wp.array2d[int],
):
  """Marks interpolated flex vertices involved in active/near pairs for active-area mass."""
  worldid, s = wp.tid()
  if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_ld0.shape[1]):
    return
  delta = aset_standoff[worldid, s]
  if aset_lam[worldid, s] > 0.0 or aset_ld0[worldid, s] - delta <= 3.0 * delta:
    lniv = pair_lniv[worldid, s]
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    for p in range(lniv):
      if wp.abs(lcw[p]) <= 1e-6:
        continue
      v = liv[p]
      if flex_interp[flex_vertflexid[v]] == 1:
        vert_active_out[worldid, v] = 1


@cache_kernel
def _ipc_active_area_accum_kernel(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 8

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_vertcell: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flex_vertflexid: wp.array[int],
    ipc_vert_varea: wp.array[float],
    # In:
    vert_active: wp.array2d[int],
    world_done: wp.array[int],
    # Out:
    narea_out: wp.array2d[float],
  ):
    """Accumulates S_j^act = sum_{u active} |w_{u,j}| * A_u onto trilinear lattice nodes."""
    worldid, v = wp.tid()
    if world_done[worldid] != 0 or vert_active[worldid, v] == 0:
      return
    f = flex_vertflexid[v]
    if flex_interp[f] != 1:
      return
    av = ipc_vert_varea[v]
    if av <= 0.0:
      return
    nodes, weights = _trilinear_vert_weights(flex_cellnum, flex_nodeadr, flex_vertcell, flex_vert0, f, v)
    for q in range(8):
      wq = weights[q]
      if wq != 0.0:
        wp.atomic_add(narea_out, worldid, nodes[q], wp.abs(wq) * av)

  return kernel


@wp.kernel
def _ipc_active_area_mass_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  ipc_vert_is_surf: wp.array[bool],
  ipc_vert_varea: wp.array[float],
  # In:
  vert_active: wp.array2d[int],
  node_dofadr: wp.array[int],
  node_pin_has_chain: wp.array[bool],
  nmass: wp.array2d[float],
  narea: wp.array2d[float],
  world_done: wp.array[int],
  # Out:
  mass_out: wp.array2d[float],
):
  """Updates effective vertex mass m_v from active-area distribution (ipc_updateActiveAreaMass)."""
  worldid, v = wp.tid()
  if world_done[worldid] != 0 or not ipc_vert_is_surf[v]:
    return
  f = flex_vertflexid[v]
  if (
    flex_interp[f] != 1
    or not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
  ):
    return
  vact = vert_active[worldid, v] != 0
  av = ipc_vert_varea[v]
  nodes, weights = _trilinear_vert_weights(flex_cellnum, flex_nodeadr, flex_vertcell, flex_vert0, f, v)
  inv_m = float(0.0)
  inv_m_act = float(0.0)
  m_dyn_max = float(0.0)
  for q in range(8):
    wq = weights[q]
    if wq == 0.0:
      continue
    ni = nodes[q]
    if node_dofadr[ni] < 0 and not node_pin_has_chain[ni]:
      continue
    nm = nmass[worldid, ni]
    if nm > 0.0:
      inv_nm = 1.0 / nm
      inv_m += (wq * wq) * inv_nm
      if nm > m_dyn_max:
        m_dyn_max = nm
      if vact:
        na = narea[worldid, ni]
        if na > 0.0:
          inv_m_act += wp.abs(wq) * na * inv_nm
  mcap = 10000.0 * m_dyn_max
  if vact and inv_m_act > 0.0 and av > 0.0:
    mv = av / inv_m_act
    mass_out[worldid, v] = mv if mv < mcap else mcap
  elif inv_m > 0.0:
    mv = 1.0 / inv_m
    mass_out[worldid, v] = mv if mv < mcap else mcap
  else:
    mass_out[worldid, v] = 0.0


@cache_kernel
def _ipc_refresh_aset_mu_kernel(refresh_mu: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_idx: wp.array2d[wp.vec4i],
    aset_standoff: wp.array2d[float],
    aset_ld0: wp.array2d[float],
    aset_lam: wp.array2d[float],
    pair_ln: wp.array2d[wp.vec3],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    pair_rownnz: wp.array2d[int],
    rad: wp.array[float],
    mass: wp.array2d[float],
    x: wp.array2d[wp.vec3],
    xtil: wp.array2d[wp.vec3],
    xfree: wp.array2d[wp.vec3],
    world_done: wp.array[int],
    # Out:
    aset_mu_out: wp.array2d[float],
    pair_in_ws_out: wp.array2d[int],
  ):
    """Refreshes cached AL stiffness mu (optionally) and initial working-set mask."""
    worldid, s = wp.tid()
    if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_type.shape[1]):
      return
    if wp.static(refresh_mu):
      sm = _pair_standoff_and_mu(worldid, aset_type[worldid, s], aset_idx[worldid, s], rad, mass)
      mu = sm[1]
      aset_mu_out[worldid, s] = mu
    else:
      mu = aset_mu_out[worldid, s]
    lniv = pair_lniv[worldid, s]
    if lniv <= 0 or pair_rownnz[worldid, s] == 0:
      pair_in_ws_out[worldid, s] = 0
      return
    dd = aset_ld0[worldid, s]
    delta = aset_standoff[worldid, s]
    ln = pair_ln[worldid, s]
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    lam_over_mu = aset_lam[worldid, s] / wp.max(mu, 1e-12)
    r_til = _pair_linear_gap(dd, delta, ln, liv, lcw, lniv, xtil, xfree, worldid) - lam_over_mu
    r_x = _pair_linear_gap(dd, delta, ln, liv, lcw, lniv, x, xfree, worldid) - lam_over_mu
    pair_in_ws_out[worldid, s] = 1 if (r_til < 0.0 or r_x < 0.0) else 0

  return kernel


def _ipc_update_active_area_mass(m: Model, d: Data, ws: IpcWorkspace, max_aset: int):
  """Updates active-area effective masses and refreshes aset_mu for trilinear IPC flexes."""
  if not _has_active_ipc_interp(m) or max_aset <= 0:
    return
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  ws.vert_nnew.zero_()
  ws.narea.zero_()
  wp.launch(
    _ipc_active_area_mark_kernel,
    dim=(d.nworld, max_aset),
    inputs=[
      m.flex_interp,
      m.flex_vertflexid,
      ws.naset,
      ws.aset_standoff,
      ws.aset_ld0,
      ws.aset_lam,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.world_done,
    ],
    outputs=[ws.vert_nnew],
  )
  wp.launch(
    _ipc_active_area_accum_kernel(det_atomics),
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.flex_interp,
      m.flex_cellnum,
      m.flex_nodeadr,
      m.flex_vertcell,
      m.flex_vert0,
      m.flex_vertflexid,
      m.ipc_vert_varea,
      ws.vert_nnew,
      ws.world_done,
    ],
    outputs=[ws.narea],
  )
  wp.launch(
    _ipc_active_area_mass_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.enableflags,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_cellnum,
      m.flex_nodeadr,
      m.flex_shellnum,
      m.flex_vertcell,
      m.flex_vert0,
      m.flex_bvhadr,
      m.flex_vertflexid,
      m.ipc_vert_is_surf,
      m.ipc_vert_varea,
      ws.vert_nnew,
      ws.node_dofadr,
      ws.node_pin_has_chain,
      ws.nmass,
      ws.narea,
      ws.world_done,
    ],
    outputs=[ws.mass],
  )
  wp.launch(
    _ipc_refresh_aset_mu_kernel(True),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.aset_idx,
      ws.aset_standoff,
      ws.aset_ld0,
      ws.aset_lam,
      ws.pair_ln,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.pair_rownnz,
      ws.rad,
      ws.mass,
      ws.x,
      ws.xtil,
      ws.xfree,
      ws.world_done,
    ],
    outputs=[ws.aset_mu, ws.pair_in_ws],
  )


@wp.kernel
def _ipc_update_wtil_friction_kernel(
  # Data in:
  qvel_in: wp.array2d[float],
  qacc_smooth_in: wp.array2d[float],
  # In:
  own: wp.array[bool],
  timestep: wp.array[float],
  fric_world_skip: wp.array[bool],
  # Out:
  wtil_out: wp.array2d[float],
):
  """Updates free-flight velocity wtil after re-solving qacc_smooth with friction."""
  worldid, dofid = wp.tid()
  if fric_world_skip[worldid]:
    return
  h = timestep[worldid % timestep.shape[0]]
  if own[dofid]:
    wtil_out[worldid, dofid] = qvel_in[worldid, dofid] + h * qacc_smooth_in[worldid, dofid]
  else:
    wtil_out[worldid, dofid] = 0.0


@cache_kernel
def _ipc_add_friction_force_kernel(max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    # In:
    fric_stride: int,
    fric_dof: wp.array2d[int],
    fric_val: wp.array2d[float],
    fric_scale: wp.array[float],
    fric_nnz: wp.array[int],
    vel: wp.array2d[float],
    # Out:
    qfrc_out: wp.array2d[float],
  ):
    """Accumulates tangential friction force -c * row * (row' * vel) into qfrc_out."""
    rowid = wp.tid()
    nnz = fric_nnz[rowid]
    if nnz == 0:
      return
    scale = fric_scale[rowid]
    if scale == 0.0:
      return
    worldid = rowid // fric_stride
    h = opt_timestep[worldid % opt_timestep.shape[0]]
    cf = math.safe_div(scale, h)
    vt = float(0.0)
    for a in range(nnz):
      vt += fric_val[rowid, a] * vel[worldid, fric_dof[rowid, a]]
    coef = -cf * vt
    for a in range(nnz):
      wp.atomic_add(qfrc_out, worldid, fric_dof[rowid, a], coef * fric_val[rowid, a])

  return kernel


@wp.kernel
def _ipc_compute_vmin_kernel(
  # In:
  ncand: wp.array[int],
  cand_type: wp.array2d[int],
  cand_idx: wp.array2d[wp.vec4i],
  cand_toi: wp.array2d[float],
  world_done: wp.array[int],
  # Out:
  vmin_out: wp.array2d[float],
):
  """Computes earliest time-of-impact per flex vertex across approaching candidates."""
  worldid, c = wp.tid()
  if world_done[worldid] != 0 or c >= wp.min(ncand[worldid], cand_type.shape[1]):
    return
  t = cand_toi[worldid, c]
  if t < 0.0:
    return
  idx = cand_idx[worldid, c]
  off, nv = pair_vert_range(cand_type[worldid, c])
  for q in range(nv):
    wp.atomic_min(vmin_out, worldid, idx[off + q], t)  # kernel_analyzer: ignore[atomic]


@cache_kernel
def _ipc_retain_active_set_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_idx: wp.array2d[wp.vec4i],
    aset_geom: wp.array2d[int],
    aset_lam: wp.array2d[float],
    aset_cnt: wp.array2d[int],
    world_done: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    nret_out: wp.array[int],
    ret_type_out: wp.array2d[int],
    ret_idx_out: wp.array2d[wp.vec4i],
    ret_geom_out: wp.array2d[int],
    ret_lam_out: wp.array2d[float],
    ret_cnt_out: wp.array2d[int],
  ):
    """Compacts active-set pairs that pass retention criteria into ret buffer."""
    worldid, s = wp.tid()
    if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_type.shape[1]):
      return
    lam = aset_lam[worldid, s]
    cnt = aset_cnt[worldid, s]
    if _aset_retained(lam, cnt):
      r = wp.atomic_add(nret_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
      max_aset = ret_type_out.shape[1]
      if r >= max_aset:
        if wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)) and r == max_aset:
          wp.printf(
            "IPC active set overflow - please increase nconmax beyond %u or naconmax beyond %u\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
            max_aset,
            max_aset * nret_out.shape[0],
          )
        wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.NARROWPHASE))
        return
      ret_type_out[worldid, r] = aset_type[worldid, s]
      ret_idx_out[worldid, r] = aset_idx[worldid, s]
      ret_geom_out[worldid, r] = aset_geom[worldid, s]
      ret_lam_out[worldid, r] = lam
      ret_cnt_out[worldid, r] = cnt

  return kernel


@cache_kernel
def _ipc_merge_claimed_kernel(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_lam: wp.array2d[float],
    aset_cnt: wp.array2d[int],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    world_done: wp.array[int],
    # Out:
    vert_claimed_out: wp.array2d[float],
  ):
    """Accumulates per-vertex normal load claimed by retained active-set pairs."""
    worldid, s = wp.tid()
    if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_lam.shape[1]):
      return
    lam = aset_lam[worldid, s]
    if lam <= 0.0 or not _aset_retained(lam, aset_cnt[worldid, s]):
      return
    lniv = pair_lniv[worldid, s]
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    for p in range(lniv):
      wp.atomic_add(vert_claimed_out, worldid, liv[p], lam * wp.abs(lcw[p]))

  return kernel


@wp.kernel
def _ipc_merge_init_rem_kernel(
  # Data in:
  flexvert_lambda_in: wp.array2d[float],
  # In:
  vert_claimed: wp.array2d[float],
  world_done: wp.array[int],
  # Out:
  vert_rem_out: wp.array2d[float],
  vert_nnew_out: wp.array2d[int],
):
  """Computes remaining per-vertex load after kept pairs and zeros newly admitted pair counts."""
  worldid, v = wp.tid()
  if world_done[worldid] != 0:
    return
  vert_rem_out[worldid, v] = wp.max(0.0, flexvert_lambda_in[worldid, v] - vert_claimed[worldid, v])
  vert_nnew_out[worldid, v] = 0


@wp.kernel
def _ipc_merge_count_new_kernel(
  # In:
  naset: wp.array[int],
  aset_type: wp.array2d[int],
  aset_idx: wp.array2d[wp.vec4i],
  aset_lam: wp.array2d[float],
  world_done: wp.array[int],
  # Out:
  vert_nnew_out: wp.array2d[int],
):
  """Counts newly admitted active-set pairs touching each vertex."""
  worldid, s = wp.tid()
  if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_type.shape[1]):
    return
  if aset_lam[worldid, s] >= 0.0:
    return
  off, nv = pair_vert_range(aset_type[worldid, s])
  idx = aset_idx[worldid, s]
  for q in range(nv):
    wp.atomic_add(vert_nnew_out, worldid, idx[off + q], 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _ipc_merge_assign_new_lam_kernel(
  # In:
  naset: wp.array[int],
  aset_type: wp.array2d[int],
  aset_idx: wp.array2d[wp.vec4i],
  vert_rem: wp.array2d[float],
  vert_nnew: wp.array2d[int],
  world_done: wp.array[int],
  # Out:
  aset_lam_out: wp.array2d[float],
):
  """Warm-starts newly admitted pair multipliers from unclaimed per-vertex load."""
  worldid, s = wp.tid()
  if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_type.shape[1]):
    return
  if aset_lam_out[worldid, s] >= 0.0:
    return
  off, nv = pair_vert_range(aset_type[worldid, s])
  idx = aset_idx[worldid, s]
  s_lam = float(0.0)
  for q in range(nv):
    v = idx[off + q]
    nn = vert_nnew[worldid, v]
    if nn > 0:
      sv = vert_rem[worldid, v] / float(nn)
      if sv > s_lam:
        s_lam = sv
  aset_lam_out[worldid, s] = s_lam


@cache_kernel
def _ipc_admit_candidates_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    flexvert_conage_in: wp.array2d[int],
    # In:
    ncand: wp.array[int],
    cand_type: wp.array2d[int],
    cand_idx: wp.array2d[wp.vec4i],
    cand_geom: wp.array2d[int],
    cand_ld0: wp.array2d[float],
    cand_toi: wp.array2d[float],
    vmin: wp.array2d[float],
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_idx: wp.array2d[wp.vec4i],
    aset_geom: wp.array2d[int],
    aset_lam: wp.array2d[float],
    aset_cnt: wp.array2d[int],
    world_done: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    nret_out: wp.array[int],
    ret_type_out: wp.array2d[int],
    ret_idx_out: wp.array2d[wp.vec4i],
    ret_geom_out: wp.array2d[int],
    ret_lam_out: wp.array2d[float],
    ret_cnt_out: wp.array2d[int],
  ):
    """Merges newly admitted CCD candidates into ret, deduplicating retained pairs."""
    worldid, c = wp.tid()
    if world_done[worldid] != 0 or c >= wp.min(ncand[worldid], cand_type.shape[1]):
      return

    dd = cand_ld0[worldid, c]
    if dd >= 1e20:
      return

    pt = cand_type[worldid, c]
    idx = cand_idx[worldid, c]
    gi = cand_geom[worldid, c]
    t = cand_toi[worldid, c]

    admit = int(0)
    if dd <= 0.0:
      admit = 1
    elif t >= 0.0:
      off, nv = pair_vert_range(pt)
      for q in range(nv):
        if t <= vmin[worldid, idx[off + q]] + 1e-12:
          admit = 1
          break

    if admit == 0:
      return

    cidx = _canon_idx(pt, idx)
    naset_w = wp.min(naset[worldid], aset_type.shape[1])
    lo = int(0)
    hi = naset_w - 1
    while lo <= hi:
      mid = (lo + hi) >> 1
      tm = aset_type[worldid, mid]
      if tm != pt:
        cmp = -1 if tm < pt else 1
      else:
        gm = aset_geom[worldid, mid]
        if gm != gi:
          cmp = -1 if gm < gi else 1
        else:
          cmp = _idx_cmp(_canon_idx(tm, aset_idx[worldid, mid]), cidx)
      if cmp < 0:
        lo = mid + 1
      elif cmp > 0:
        hi = mid - 1
      else:
        if _aset_retained(aset_lam[worldid, mid], aset_cnt[worldid, mid]):
          return
        break

    cnt = _con_age(flexvert_conage_in, worldid, pt, idx)

    s = wp.atomic_add(nret_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
    max_aset = ret_type_out.shape[1]
    if s >= max_aset:
      if wp.static(bool(warn_overflow & OverflowType.NARROWPHASE)) and s == max_aset:
        wp.printf(
          "IPC active set overflow - please increase nconmax beyond %u or naconmax beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NARROWPHASE (or = 0 for all)\n",
          max_aset,
          max_aset * nret_out.shape[0],
        )
      wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.NARROWPHASE))
      return
    ret_type_out[worldid, s] = pt
    ret_idx_out[worldid, s] = idx
    ret_geom_out[worldid, s] = gi
    # sentinel distinguishes newly admitted entries from retained pairs after canonical sort
    ret_lam_out[worldid, s] = -1.0
    ret_cnt_out[worldid, s] = cnt

  return kernel


def _ipc_merge_active_set(m: Model, d: Data, ws: IpcWorkspace):
  """Filters earliest-ToI candidates, retains contacts, and merges pairs (ipc_mergeActiveSet)."""
  max_aset = ws.max_aset
  warn_overflow = int(m.opt.warn_overflow)
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)

  # compute vertex load claimed by retained pairs before ret_* overwrites aliased pair_* buffers
  ws.vert_wsum.zero_()
  wp.launch(
    _ipc_merge_claimed_kernel(det_atomics),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_lam,
      ws.aset_cnt,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.world_done,
    ],
    outputs=[ws.vert_wsum],
  )
  wp.launch(
    _ipc_merge_init_rem_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[d.flexvert_lambda, ws.vert_wsum, ws.world_done],
    outputs=[ws.vert_rem, ws.vert_nnew],
  )

  ws.vmin.fill_(2.0)
  wp.launch(
    _ipc_compute_vmin_kernel,
    dim=(d.nworld, ws.max_cand),
    inputs=[
      ws.ncand,
      ws.cand_type,
      ws.cand_idx,
      ws.cand_toi,
      ws.world_done,
    ],
    outputs=[ws.vmin],
  )
  ws.nret.zero_()
  wp.launch(
    _ipc_retain_active_set_kernel(warn_overflow),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.aset_idx,
      ws.aset_geom,
      ws.aset_lam,
      ws.aset_cnt,
      ws.world_done,
    ],
    outputs=[
      d.overflow,
      ws.nret,
      ws.ret_type,
      ws.ret_idx,
      ws.ret_geom,
      ws.ret_lam,
      ws.ret_cnt,
    ],
  )
  wp.launch(
    _ipc_admit_candidates_kernel(warn_overflow),
    dim=(d.nworld, ws.max_cand),
    inputs=[
      d.flexvert_conage,
      ws.ncand,
      ws.cand_type,
      ws.cand_idx,
      ws.cand_geom,
      ws.cand_ld0,
      ws.cand_toi,
      ws.vmin,
      ws.naset,
      ws.aset_type,
      ws.aset_idx,
      ws.aset_geom,
      ws.aset_lam,
      ws.aset_cnt,
      ws.world_done,
    ],
    outputs=[
      d.overflow,
      ws.nret,
      ws.ret_type,
      ws.ret_idx,
      ws.ret_geom,
      ws.ret_lam,
      ws.ret_cnt,
    ],
  )
  _ipc_sort_aset(m, d, ws)
  wp.launch(
    _ipc_merge_count_new_kernel,
    dim=(d.nworld, max_aset),
    inputs=[ws.naset, ws.aset_type, ws.aset_idx, ws.aset_lam, ws.world_done],
    outputs=[ws.vert_nnew],
  )
  wp.launch(
    _ipc_merge_assign_new_lam_kernel,
    dim=(d.nworld, max_aset),
    inputs=[ws.naset, ws.aset_type, ws.aset_idx, ws.vert_rem, ws.vert_nnew, ws.world_done],
    outputs=[ws.aset_lam],
  )


@wp.kernel
def _ipc_init_step_kernel(
  # Data in:
  qvel_in: wp.array2d[float],
  qacc_smooth_in: wp.array2d[float],
  # In:
  own: wp.array[bool],
  timestep: wp.array[float],
  # Out:
  w_out: wp.array2d[float],
  wtil_out: wp.array2d[float],
  wfree_out: wp.array2d[float],
  ddw_out: wp.array2d[float],
  beta_out: wp.array[float],
  world_done_out: wp.array[int],
  stall_out: wp.array[int],
  total_solver_niter_out: wp.array[int],
  newton_converged_out: wp.array[int],
  last_ls_alpha_out: wp.array[float],
  outer_cond_out: wp.array[int],
  outer_iter_out: wp.array[int],
  init_ncand_out: wp.array[int],
  cand0_valid_out: wp.array[int],
  naset_out: wp.array[int],
):
  worldid, dofid = wp.tid()
  h = timestep[worldid % timestep.shape[0]]
  v = qvel_in[worldid, dofid]
  w_out[worldid, dofid] = 0.0
  wfree_out[worldid, dofid] = 0.0
  ddw_out[worldid, dofid] = 0.0
  if own[dofid]:
    wtil_out[worldid, dofid] = v + h * qacc_smooth_in[worldid, dofid]
  else:
    wtil_out[worldid, dofid] = 0.0
  if dofid == 0:
    beta_out[worldid] = 0.0
    world_done_out[worldid] = 0
    stall_out[worldid] = 0
    total_solver_niter_out[worldid] = 0
    newton_converged_out[worldid] = 0
    last_ls_alpha_out[worldid] = 1.0
    init_ncand_out[worldid] = 0
    cand0_valid_out[worldid] = 0
    naset_out[worldid] = 0
    if worldid == 0:
      outer_cond_out[0] = 1
      outer_iter_out[0] = 0


@wp.kernel
def _ipc_check_init_bad_kernel(
  # Model:
  nv: int,
  # Data in:
  qacc_smooth_in: wp.array2d[float],
  # In:
  nfv: int,
  own: wp.array[bool],
  fidx: wp.array[int],
  pin_has_chain: wp.array[bool],
  wtil: wp.array2d[float],
  xtil: wp.array2d[wp.vec3],
  # Data out:
  overflow_out: wp.array[int],
  # Out:
  world_done_out: wp.array[int],
):
  """Aborts worlds with bad or non-finite free-flight predictors before broadphase."""
  worldid, tid = wp.tid()
  bad = False
  if tid < nv and own[tid]:
    qa = qacc_smooth_in[worldid, tid]
    wt = wtil[worldid, tid]
    if not wp.isfinite(qa) or wp.abs(qa) > MJ_MAXVAL or not wp.isfinite(wt) or wp.abs(wt) > MJ_MAXVAL:
      bad = True
  if tid < nfv and (fidx[tid] >= 0 or pin_has_chain[tid]):
    xt = xtil[worldid, tid]
    if not (wp.isfinite(xt[0]) and wp.isfinite(xt[1]) and wp.isfinite(xt[2])):
      bad = True
  if bad:
    world_done_out[worldid] = 2
    wp.atomic_or(overflow_out, worldid, int(OverflowType.BADQACC))  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _ipc_free_flight_init_wx_kernel(
  # Model:
  nv: int,
  # In:
  nfv: int,
  isflexdof: wp.array[bool],
  dofadr: wp.array[int],
  init_ncand: wp.array[int],
  world_done: wp.array[int],
  wtil: wp.array2d[float],
  xtil: wp.array2d[wp.vec3],
  # Data out:
  flexvert_lambda_out: wp.array2d[float],
  # Out:
  w_out: wp.array2d[float],
  x_out: wp.array2d[wp.vec3],
  interp_skip_out: wp.array[int],
):
  worldid, tid = wp.tid()
  if tid == 0:
    interp_skip_out[worldid] = 0 if (world_done[worldid] == 0 and init_ncand[worldid] == 0) else 1
  if world_done[worldid] == 2:
    if tid < nfv:
      flexvert_lambda_out[worldid, tid] = 0.0
    return
  if world_done[worldid] != 0 or init_ncand[worldid] != 0:
    return
  if tid < nv and isflexdof[tid]:
    w_out[worldid, tid] = wtil[worldid, tid]
  if tid < nfv and dofadr[tid] >= 0:
    x_out[worldid, tid] = xtil[worldid, tid]


@wp.kernel
def _ipc_init_verts_step_kernel(
  # Model:
  jnt_bodyid: wp.array[int],
  jnt_axis: wp.array2d[wp.vec3],
  dof_jntid: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  xquat_in: wp.array2d[wp.quat],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexvert_xpos_in: wp.array2d[wp.vec3],
  # In:
  dofadr: wp.array[int],
  pbody: wp.array[int],
  pin_has_chain: wp.array[bool],
  pin_num_chain: wp.array[int],
  pin_chain_adr: wp.array[int],
  pin_chain_dof: wp.array[int],
  wtil: wp.array2d[float],
  timestep: wp.array[float],
  # Out:
  pin_dof_axis_out: wp.array2d[wp.vec3],
  pvel_out: wp.array2d[wp.vec3],
  xold_out: wp.array2d[wp.vec3],
  xfree_out: wp.array2d[wp.vec3],
  x_out: wp.array2d[wp.vec3],
  xtil_out: wp.array2d[wp.vec3],
):
  """Fuses step-start xold/xfree/x copy, pinned chain axis/pvel update, and xtil = points(wtil)."""
  worldid, vg = wp.tid()
  h = timestep[worldid % timestep.shape[0]]
  x0 = flexvert_xpos_in[worldid, vg]
  xold_out[worldid, vg] = x0
  xfree_out[worldid, vg] = x0
  x_out[worldid, vg] = x0

  pv = wp.vec3(0.0, 0.0, 0.0)
  da = dofadr[vg]
  if da >= 0:
    R = math.quat_to_mat(xquat_in[worldid, pbody[vg]])
    wv = wp.vec3(wtil[worldid, da], wtil[worldid, da + 1], wtil[worldid, da + 2])
    xtil_out[worldid, vg] = x0 + (R * wv) * h
  elif pin_has_chain[vg]:
    nchain = pin_num_chain[vg]
    adr = pin_chain_adr[vg]
    disp = wp.vec3(0.0, 0.0, 0.0)
    for j in range(nchain):
      jda = pin_chain_dof[adr + j]
      ax = wp.spatial_bottom(cdof_in[worldid, jda])
      if wp.dot(ax, ax) < 1e-12:
        jid = dof_jntid[jda]
        bid = jnt_bodyid[jid]
        loc_ax = jnt_axis[worldid % jnt_axis.shape[0], jid]
        ax = math.quat_to_mat(xquat_in[worldid, bid]) * loc_ax
        ax_len = wp.length(ax)
        if ax_len > 1e-12:
          ax = ax / ax_len
      pin_dof_axis_out[worldid, jda] = ax
      pv += ax * qvel_in[worldid, jda]
      disp += ax * wtil[worldid, jda]
    xtil_out[worldid, vg] = x0 + disp * h
  else:
    xtil_out[worldid, vg] = x0
  pvel_out[worldid, vg] = pv


@wp.kernel
def _ipc_init_nodes_step_kernel(
  # Model:
  jnt_bodyid: wp.array[int],
  jnt_axis: wp.array2d[wp.vec3],
  dof_jntid: wp.array[int],
  # Data in:
  qvel_in: wp.array2d[float],
  xquat_in: wp.array2d[wp.quat],
  cdof_in: wp.array2d[wp.spatial_vector],
  flexnode_xpos_in: wp.array2d[wp.vec3],
  # In:
  node_dofadr: wp.array[int],
  node_pbody: wp.array[int],
  node_pin_has_chain: wp.array[bool],
  node_pin_num_chain: wp.array[int],
  node_pin_chain_adr: wp.array[int],
  node_pin_chain_dof: wp.array[int],
  wtil: wp.array2d[float],
  timestep: wp.array[float],
  # Out:
  pin_dof_axis_out: wp.array2d[wp.vec3],
  nxold_out: wp.array2d[wp.vec3],
  nx_out: wp.array2d[wp.vec3],
  nvel_out: wp.array2d[wp.vec3],
):
  """Initializes trilinear lattice node rest positions, velocities, and free-flight predictors."""
  worldid, ng = wp.tid()
  h = timestep[worldid % timestep.shape[0]]
  nx0 = flexnode_xpos_in[worldid, ng]
  nxold_out[worldid, ng] = nx0

  da = node_dofadr[ng]
  if da >= 0:
    R = math.quat_to_mat(xquat_in[worldid, node_pbody[ng]])
    qv = wp.vec3(qvel_in[worldid, da], qvel_in[worldid, da + 1], qvel_in[worldid, da + 2])
    wv = wp.vec3(wtil[worldid, da], wtil[worldid, da + 1], wtil[worldid, da + 2])
    nvel_out[worldid, ng] = R * qv
    nx_out[worldid, ng] = nx0 + (R * wv) * h
  elif node_pin_has_chain[ng]:
    nchain = node_pin_num_chain[ng]
    adr = node_pin_chain_adr[ng]
    nv_node = wp.vec3(0.0, 0.0, 0.0)
    disp = wp.vec3(0.0, 0.0, 0.0)
    for j in range(nchain):
      jda = node_pin_chain_dof[adr + j]
      ax = wp.spatial_bottom(cdof_in[worldid, jda])
      if wp.dot(ax, ax) < 1e-12:
        jid = dof_jntid[jda]
        bid = jnt_bodyid[jid]
        loc_ax = jnt_axis[worldid % jnt_axis.shape[0], jid]
        ax = math.quat_to_mat(xquat_in[worldid, bid]) * loc_ax
        ax_len = wp.length(ax)
        if ax_len > 1e-12:
          ax = ax / ax_len
      pin_dof_axis_out[worldid, jda] = ax
      nv_node += ax * qvel_in[worldid, jda]
      disp += ax * wtil[worldid, jda]
    nvel_out[worldid, ng] = nv_node
    nx_out[worldid, ng] = nx0 + disp * h
  else:
    nvel_out[worldid, ng] = wp.vec3(0.0, 0.0, 0.0)
    nx_out[worldid, ng] = nx0


@wp.kernel
def _ipc_interp_verts_init_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  # In:
  nx: wp.array2d[wp.vec3],
  nvel: wp.array2d[wp.vec3],
  # Out:
  xtil_out: wp.array2d[wp.vec3],
  pvel_out: wp.array2d[wp.vec3],
):
  """Trilinearly interpolates node predictors and velocities to trilinear IPC flex vertices."""
  worldid, vg = wp.tid()
  f = flex_vertflexid[vg]
  if (
    flex_interp[f] != 1
    or not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, f)
  ):
    return
  nodes, weights = _trilinear_vert_weights(flex_cellnum, flex_nodeadr, flex_vertcell, flex_vert0, f, vg)
  pos = wp.vec3(0.0, 0.0, 0.0)
  vel = wp.vec3(0.0, 0.0, 0.0)
  for q in range(8):
    wq = weights[q]
    ni = nodes[q]
    pos += wq * nx[worldid, ni]
    vel += wq * nvel[worldid, ni]
  xtil_out[worldid, vg] = pos
  pvel_out[worldid, vg] = vel


@wp.kernel
def _ipc_points_kernel(
  # Data in:
  xquat_in: wp.array2d[wp.quat],
  # In:
  dofadr: wp.array[int],
  pbody: wp.array[int],
  pin_has_chain: wp.array[bool],
  pin_num_chain: wp.array[int],
  pin_chain_adr: wp.array[int],
  pin_chain_dof: wp.array[int],
  pin_dof_axis: wp.array2d[wp.vec3],
  w_arr: wp.array2d[float],
  xold: wp.array2d[wp.vec3],
  timestep: wp.array[float],
  skip_world: wp.array[int],
  # Out:
  x_out: wp.array2d[wp.vec3],
):
  worldid, pt = wp.tid()
  if skip_world[worldid] != 0:
    return
  h = timestep[worldid % timestep.shape[0]]
  x0 = xold[worldid, pt]
  da = dofadr[pt]
  if da >= 0:
    R = math.quat_to_mat(xquat_in[worldid, pbody[pt]])
    wv = wp.vec3(w_arr[worldid, da], w_arr[worldid, da + 1], w_arr[worldid, da + 2])
    x_out[worldid, pt] = x0 + (R * wv) * h
  elif pin_has_chain[pt]:
    nchain = pin_num_chain[pt]
    adr = pin_chain_adr[pt]
    disp = wp.vec3(0.0, 0.0, 0.0)
    for j in range(nchain):
      jdof = pin_chain_dof[adr + j]
      disp += pin_dof_axis[worldid, jdof] * w_arr[worldid, jdof]
    x_out[worldid, pt] = x0 + disp * h
  else:
    x_out[worldid, pt] = x0


@wp.kernel
def _ipc_points_interp_kernel(
  # Model:
  flex_interp: wp.array[int],
  flex_cellnum: wp.array[wp.vec3i],
  flex_nodeadr: wp.array[int],
  flex_vertcell: wp.array[int],
  flex_vert0: wp.array[wp.vec3],
  flex_vertflexid: wp.array[int],
  # In:
  fidx: wp.array[int],
  nx: wp.array2d[wp.vec3],
  skip_world: wp.array[int],
  # Out:
  x_out: wp.array2d[wp.vec3],
):
  """Interpolates advanced lattice node positions nx to dynamic trilinear IPC flex vertices."""
  worldid, vg = wp.tid()
  if skip_world[worldid] != 0 or fidx[vg] < 0:
    return
  f = flex_vertflexid[vg]
  if flex_interp[f] != 1:
    return
  nodes, weights = _trilinear_vert_weights(flex_cellnum, flex_nodeadr, flex_vertcell, flex_vert0, f, vg)
  pos = wp.vec3(0.0, 0.0, 0.0)
  for q in range(8):
    pos += weights[q] * nx[worldid, nodes[q]]
  x_out[worldid, vg] = pos


def _points_interp(
  m: Model,
  d: Data,
  ws: IpcWorkspace,
  w_arr: wp.array2d[float],
  x_out: wp.array2d[wp.vec3],
  skip_world: wp.array[int],
):
  """Evaluates trilinear IPC flex vertex positions under velocity proposal w_arr."""
  wp.launch(
    _ipc_points_kernel,
    dim=(d.nworld, m.nflexnode),
    inputs=[
      d.xquat,
      ws.node_dofadr,
      ws.node_pbody,
      ws.node_pin_has_chain,
      ws.node_pin_num_chain,
      ws.node_pin_chain_adr,
      ws.node_pin_chain_dof,
      ws.pin_dof_axis,
      w_arr,
      ws.nxold,
      m.opt.timestep,
      skip_world,
    ],
    outputs=[ws.nx],
  )
  wp.launch(
    _ipc_points_interp_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.flex_interp,
      m.flex_cellnum,
      m.flex_nodeadr,
      m.flex_vertcell,
      m.flex_vert0,
      m.flex_vertflexid,
      ws.fidx,
      ws.nx,
      skip_world,
    ],
    outputs=[x_out],
  )


def _points(
  m: Model,
  d: Data,
  ws: IpcWorkspace,
  w_arr: wp.array2d[float],
  x_out: wp.array2d[wp.vec3],
  skip_world: wp.array[int],
):
  """Evaluates world positions of IPC flex vertices under velocity proposal w_arr (ipc_points)."""
  wp.launch(
    _ipc_points_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      d.xquat,
      ws.dofadr,
      ws.pbody,
      ws.pin_has_chain,
      ws.pin_num_chain,
      ws.pin_chain_adr,
      ws.pin_chain_dof,
      ws.pin_dof_axis,
      w_arr,
      ws.xold,
      m.opt.timestep,
      skip_world,
    ],
    outputs=[x_out],
  )
  if _has_active_ipc_interp(m):
    _points_interp(m, d, ws, w_arr, x_out, skip_world)


@wp.kernel(module="unique")
def _ipc_check_convergence_kernel(
  # Model:
  nv: int,
  # In:
  own: wp.array[bool],
  ddw: wp.array2d[float],
  # Out:
  newton_converged_out: wp.array[int],
):
  worldid, tid = wp.tid()
  local_max = float(0.0)
  BLOCK_DIM = wp.block_dim()

  for i in range(tid, nv, BLOCK_DIM):
    if own[i]:
      a = wp.abs(ddw[worldid, i])
      if a > local_max:
        local_max = a

  max_red = wp.tile_reduce(wp.max, wp.tile(local_max, preserve_type=True))
  if tid == 0:
    newton_converged_out[worldid] = 1 if max_red[0] <= IPC_VEL_TOL else 0


@wp.kernel
def _ipc_clear_flexvert_lambda_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  # In:
  world_done: wp.array[int],
  # Data out:
  flexvert_lambda_out: wp.array2d[float],
  # Out:
  vert_loaded_out: wp.array2d[int],
):
  worldid, v = wp.tid()
  if world_done[worldid] != 0:
    return
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, flex_vertflexid[v]):
    return
  flexvert_lambda_out[worldid, v] = 0.0
  vert_loaded_out[worldid, v] = 0


@wp.kernel
def _ipc_trial_w_kernel(
  # In:
  own: wp.array[bool],
  world_done: wp.array[int],
  ls_done: wp.array[int],
  ls_iter: wp.array[int],
  w: wp.array2d[float],
  ddw: wp.array2d[float],
  # Out:
  wn_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if world_done[worldid] != 0 or ls_done[worldid] != 0:
    return
  alpha = 1.0 / float(1 << ls_iter[0])
  if own[dofid]:
    wn_out[worldid, dofid] = w[worldid, dofid] + alpha * ddw[worldid, dofid]
  else:
    wn_out[worldid, dofid] = 0.0


@cache_kernel
def _ipc_linesearch_eval_trial_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # In:
    world_done: wp.array[int],
    ls_done: wp.array[int],
    ls_iter: wp.array[int],
    merit_energy: wp.array[float],
    merit_energy_trial: wp.array[float],
    newton_converged: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ls_done_out: wp.array[int],
    last_ls_alpha_out: wp.array[float],
    ls_accept_out: wp.array[int],
  ):
    worldid = wp.tid()
    if world_done[worldid] != 0 or ls_done[worldid] != 0:
      ls_accept_out[worldid] = 0
      return
    it = ls_iter[0]
    alpha = 1.0 / float(1 << it)
    if merit_energy_trial[worldid] <= merit_energy[worldid] + 1e-12 or newton_converged[worldid] != 0:
      ls_done_out[worldid] = 1
      last_ls_alpha_out[worldid] = alpha
      ls_accept_out[worldid] = 1
    elif it >= IPC_LS_ITERATIONS - 1:
      # matching engine_ipc.c, the final trial is accepted and alpha is halved once more
      ls_done_out[worldid] = 1
      last_ls_alpha_out[worldid] = 0.5 * alpha
      ls_accept_out[worldid] = 1
      if wp.static(bool(warn_overflow & OverflowType.LS_ITERATIONS)):
        wp.printf(
          "IPC line search iterations limit reached (world %d)\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.LS_ITERATIONS (or = 0 for all)\n",
          worldid,
        )
      wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.LS_ITERATIONS))
    else:
      ls_accept_out[worldid] = 0

  return kernel


@wp.kernel
def _ipc_linesearch_commit_wx_kernel(
  # Model:
  nv: int,
  # Data in:
  nworld_in: int,
  # In:
  nfv: int,
  world_done_in: wp.array[int],
  ls_done_in: wp.array[int],
  accept: wp.array[int],
  wn: wp.array2d[float],
  xn: wp.array2d[wp.vec3],
  # Out:
  w_out: wp.array2d[float],
  x_out: wp.array2d[wp.vec3],
  ls_iter_out: wp.array[int],
  ls_cond_out: wp.array[int],
):
  worldid, tid = wp.tid()
  if accept[worldid] != 0:
    if tid < nv:
      w_out[worldid, tid] = wn[worldid, tid]
    if tid < nfv:
      x_out[worldid, tid] = xn[worldid, tid]
  if worldid == 0 and tid == 0:
    it = ls_iter_out[0] + 1
    ls_iter_out[0] = it
    all_done = int(1)
    for w in range(nworld_in):
      if world_done_in[w] == 0 and ls_done_in[w] == 0:
        all_done = int(0)
        break
    ls_cond_out[0] = 0 if (all_done == 1 or it >= IPC_LS_ITERATIONS) else 1


@wp.kernel(module="unique")
def _ipc_eval_merit_contact_kernel(
  # In:
  naset: wp.array[int],
  aset_standoff: wp.array2d[float],
  aset_mu: wp.array2d[float],
  aset_ld0: wp.array2d[float],
  aset_lam: wp.array2d[float],
  aset_cnt: wp.array2d[int],
  pair_ln: wp.array2d[wp.vec3],
  pair_liv: wp.array2d[wp.vec4i],
  pair_lcw: wp.array2d[wp.vec4],
  pair_lniv: wp.array2d[int],
  x_tr: wp.array2d[wp.vec3],
  xfree: wp.array2d[wp.vec3],
  skip_world: wp.array[int],
  # Out:
  merit_out: wp.array[float],
):
  """Evaluates AL contact penalty cost across the active set (ipc_contactCost)."""
  worldid, tid = wp.tid()
  if skip_world[worldid] != 0:
    return

  local_val = float(0.0)
  BLOCK_DIM = wp.block_dim()
  naset_w = wp.min(naset[worldid], aset_ld0.shape[1])

  for s in range(tid, naset_w, BLOCK_DIM):
    lniv = pair_lniv[worldid, s]
    if lniv <= 0:
      continue
    craw = _pair_linear_gap(
      aset_ld0[worldid, s],
      aset_standoff[worldid, s],
      pair_ln[worldid, s],
      pair_liv[worldid, s],
      pair_lcw[worldid, s],
      lniv,
      x_tr,
      xfree,
      worldid,
    )
    mu = aset_mu[worldid, s]
    dd = craw - aset_lam[worldid, s] / wp.max(mu, 1e-12)
    if dd < 0.0:
      scale = _ipc_penalty_scale(mu, aset_cnt[worldid, s])
      local_val += 0.5 * scale * dd * dd

  val_tile = wp.tile(local_val, preserve_type=True)
  val_sum = wp.tile_reduce(wp.add, val_tile)
  if tid == 0:
    merit_out[worldid] += val_sum[0]


@wp.kernel
def _ipc_tangent_da_kernel(
  # Data in:
  qvel_in: wp.array2d[float],
  qacc_smooth_in: wp.array2d[float],
  # In:
  own: wp.array[bool],
  timestep: wp.array[float],
  w: wp.array2d[float],
  skip_world: wp.array[int],
  # Out:
  da_out: wp.array2d[float],
  qacc_eval_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if skip_world[worldid] != 0:
    da_out[worldid, dofid] = 0.0
    return
  h = timestep[worldid % timestep.shape[0]]
  if own[dofid]:
    qa = (w[worldid, dofid] - qvel_in[worldid, dofid]) / h
    qacc_eval_out[worldid, dofid] = qa
    da_out[worldid, dofid] = qa - qacc_smooth_in[worldid, dofid]
  else:
    qacc_eval_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]
    da_out[worldid, dofid] = 0.0


@wp.kernel(module="unique")
def _ipc_eval_gauss_energy_kernel(
  # Model:
  nv: int,
  # In:
  timestep: wp.array[float],
  da: wp.array2d[float],
  M_da: wp.array2d[float],
  skip_world: wp.array[int],
  # Out:
  merit_energy_out: wp.array[float],
):
  """Evaluates scaled Gauss energy 0.5 * h^2 * da' * M_hat * da (ipc_gaussCost)."""
  worldid, tid = wp.tid()
  if skip_world[worldid] != 0:
    return
  h = timestep[worldid % timestep.shape[0]]
  h2_half = 0.5 * h * h
  local_val = float(0.0)
  BLOCK_DIM = wp.block_dim()
  for dofid in range(tid, nv, BLOCK_DIM):
    local_val += h2_half * da[worldid, dofid] * M_da[worldid, dofid]

  val_tile = wp.tile(local_val, preserve_type=True)
  val_sum = wp.tile_reduce(wp.add, val_tile)
  if tid == 0:
    merit_energy_out[worldid] = val_sum[0]


@wp.kernel
def _ipc_anchor_qacc_kernel(
  # Data in:
  qvel_in: wp.array2d[float],
  qacc_smooth_in: wp.array2d[float],
  # In:
  own: wp.array[bool],
  timestep: wp.array[float],
  w: wp.array2d[float],
  skip_world: wp.array[int],
  # Out:
  qacc0_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if skip_world[worldid] != 0:
    qacc0_out[worldid, dofid] = 0.0
    return
  h = timestep[worldid % timestep.shape[0]]
  if own[dofid]:
    qacc0_out[worldid, dofid] = (w[worldid, dofid] - qvel_in[worldid, dofid]) / h
  else:
    qacc0_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]


@wp.kernel(module="unique")
def _ipc_eval_gauss_diff_kernel(
  # Model:
  nv: int,
  # In:
  timestep: wp.array[float],
  da: wp.array2d[float],
  M_a0: wp.array2d[float],
  qfrc_smooth_eff: wp.array2d[float],
  M_da: wp.array2d[float],
  skip_world: wp.array[int],
  # Out:
  merit_energy_out: wp.array[float],
):
  """Evaluates anchored Gauss energy diff h^2 * da' * (M_hat*a0 - b + 0.5*M_hat*da)."""
  worldid, tid = wp.tid()
  if skip_world[worldid] != 0:
    return
  local_val = float(0.0)
  BLOCK_DIM = wp.block_dim()
  for dofid in range(tid, nv, BLOCK_DIM):
    g0 = M_a0[worldid, dofid] - qfrc_smooth_eff[worldid, dofid]
    local_val += da[worldid, dofid] * (g0 + 0.5 * M_da[worldid, dofid])

  val_tile = wp.tile(local_val, preserve_type=True)
  val_sum = wp.tile_reduce(wp.add, val_tile)
  if tid == 0:
    h = timestep[worldid % timestep.shape[0]]
    merit_energy_out[worldid] = h * h * val_sum[0]


@cache_kernel
def _ipc_eval_merit_native_efc_kernel(is_sparse: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_aref_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    nacon_in: wp.array[int],
    # In:
    saved_nefc: wp.array[int],
    timestep: wp.array[float],
    qacc_eval: wp.array2d[float],
    skip_world: wp.array[int],
    # Out:
    merit_energy_out: wp.array[float],
  ):
    worldid, tid = wp.tid()
    if skip_world[worldid] != 0:
      return
    h = timestep[worldid % timestep.shape[0]]
    h2 = h * h
    nefc0 = wp.min(saved_nefc[worldid], efc_type_in.shape[1])
    local_val = float(0.0)
    BLOCK_DIM = wp.block_dim()

    for r in range(tid, nefc0, BLOCK_DIM):
      t = efc_type_in[worldid, r]
      c = float(0.0)
      if t == int(ConstraintType.CONTACT_ELLIPTIC):
        conid = efc_id_in[worldid, r]
        if conid >= 0 and conid < wp.min(nacon_in[0], contact_dim_in.shape[0]):
          efcid0 = contact_efc_address_in[conid, 0]
          if r == efcid0:
            dim = contact_dim_in[conid]
            friction = contact_friction_in[conid]
            D0 = efc_D_in[worldid, efcid0]
            efcid1 = contact_efc_address_in[conid, 1]
            mu_scale = (
              solver.elliptic_mu_scale(D0, efc_D_in[worldid, efcid1])
              if efcid1 >= 0
              else opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
            )
            mu = friction[0] * mu_scale
            jar0 = (
              _efc_jar_sparse(
                efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, efc_aref_in, worldid, efcid0, qacc_eval
              )
              if wp.static(is_sparse)
              else _efc_jar_dense(nv, efc_J_in, efc_aref_in, worldid, efcid0, qacc_eval)
            )
            TT = float(0.0)
            quad_tan = float(0.0)
            for j in range(1, dim):
              efcidj = contact_efc_address_in[conid, j]
              if efcidj >= 0:
                jarj = (
                  _efc_jar_sparse(
                    efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, efc_aref_in, worldid, efcidj, qacc_eval
                  )
                  if wp.static(is_sparse)
                  else _efc_jar_dense(nv, efc_J_in, efc_aref_in, worldid, efcidj, qacc_eval)
                )
                uj = jarj * friction[j - 1]
                TT += uj * uj
                quad_tan += 0.5 * efc_D_in[worldid, efcidj] * jarj * jarj
            c = solver.elliptic_cone_cost(jar0, D0, mu, TT, quad_tan)
      else:
        jar = (
          _efc_jar_sparse(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, efc_aref_in, worldid, r, qacc_eval)
          if wp.static(is_sparse)
          else _efc_jar_dense(nv, efc_J_in, efc_aref_in, worldid, r, qacc_eval)
        )
        c = solver.efc_row_cost(t, efc_D_in[worldid, r], efc_frictionloss_in[worldid, r], jar)
      local_val += h2 * c

    val_tile = wp.tile(local_val, preserve_type=True)
    val_sum = wp.tile_reduce(wp.add, val_tile)
    if tid == 0:
      merit_energy_out[worldid] += val_sum[0]

  return kernel


@wp.kernel
def _ipc_eval_row_force_dense_kernel(
  # Data in:
  nefc_in: wp.array[int],
  efc_J_in: wp.array3d[float],
  efc_force_in: wp.array2d[float],
  # In:
  saved_nefc: wp.array[int],
  ws_done: wp.array[int],
  # Out:
  qfrc_rows_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if ws_done[worldid] != 0:
    return
  njmax = efc_force_in.shape[1]
  nefc0 = wp.min(saved_nefc[worldid], njmax)
  nefc1 = wp.min(nefc_in[worldid], njmax)
  res = float(0.0)
  for r in range(nefc0, nefc1):
    f = efc_force_in[worldid, r]
    if f != 0.0:
      res += efc_J_in[worldid, r, dofid] * f
  qfrc_rows_out[worldid, dofid] = res


@wp.kernel
def _ipc_zero_qfrc_rows_kernel(
  # In:
  ws_done: wp.array[int],
  # Out:
  qfrc_rows_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if ws_done[worldid] != 0:
    return
  qfrc_rows_out[worldid, dofid] = 0.0


@cache_kernel
def _ipc_eval_row_force_sparse_kernel(max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    # In:
    saved_nefc: wp.array[int],
    ws_done: wp.array[int],
    # Out:
    qfrc_rows_out: wp.array2d[float],
  ):
    worldid, r = wp.tid()
    if ws_done[worldid] != 0:
      return
    njmax = efc_force_in.shape[1]
    nefc0 = wp.min(saved_nefc[worldid], njmax)
    nefc1 = wp.min(nefc_in[worldid], njmax)
    if r < nefc0 or r >= nefc1:
      return
    f = efc_force_in[worldid, r]
    if f == 0.0:
      return
    adr = efc_J_rowadr_in[worldid, r]
    for a in range(efc_J_rownnz_in[worldid, r]):
      col = efc_J_colind_in[worldid, 0, adr + a]
      wp.atomic_add(qfrc_rows_out, worldid, col, efc_J_in[worldid, 0, adr + a] * f)

  return kernel


def _efc_row_force(m: Model, d: Data, ws: IpcWorkspace):
  """Accumulates generalized constraint forces from published IPC rows (ipc_efcRowForce)."""
  if m.is_sparse:
    det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
    wp.launch(
      _ipc_zero_qfrc_rows_kernel,
      dim=(d.nworld, m.nv),
      inputs=[ws.ws_done],
      outputs=[ws.qfrc_rows],
    )
    wp.launch(
      _ipc_eval_row_force_sparse_kernel(ws.fric_max_dof if det_atomics else 0, det_atomics),
      dim=(d.nworld, d.njmax),
      inputs=[
        d.nefc,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        d.efc.J_colind,
        d.efc.J,
        d.efc.force,
        ws.saved_nefc,
        ws.ws_done,
      ],
      outputs=[ws.qfrc_rows],
    )
  else:
    wp.launch(
      _ipc_eval_row_force_dense_kernel,
      dim=(d.nworld, m.nv),
      inputs=[
        d.nefc,
        d.efc.J,
        d.efc.force,
        ws.saved_nefc,
        ws.ws_done,
      ],
      outputs=[ws.qfrc_rows],
    )


@wp.kernel
def _ipc_add_qfrc_rows_kernel(
  # In:
  qfrc_rows: wp.array2d[float],
  # Data out:
  qfrc_constraint_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  qfrc_constraint_out[worldid, dofid] += qfrc_rows[worldid, dofid]


@wp.kernel
def _ipc_flexvert_age_step_kernel(
  # Model:
  opt_enableflags: int,
  flex_ipc: wp.array[bool],
  flex_dim: wp.array[int],
  flex_interp: wp.array[int],
  flex_shellnum: wp.array[int],
  flex_bvhadr: wp.array[int],
  flex_vertflexid: wp.array[int],
  # In:
  vert_loaded_in: wp.array2d[int],
  world_done: wp.array[int],
  # Data out:
  flexvert_conage_out: wp.array2d[int],
):
  worldid, v = wp.tid()
  if world_done[worldid] != 0:
    return
  if not ipc_flex_active(opt_enableflags, flex_ipc, flex_dim, flex_interp, flex_shellnum, flex_bvhadr, flex_vertflexid[v]):
    return
  flexvert_conage_out[worldid, v] = _ipc_age_step(
    flexvert_conage_out[worldid, v],
    vert_loaded_in[worldid, v] != 0,
  )


@cache_kernel
def _ipc_eval_pairs_kernel(has_interp: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    geom_type: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_size: wp.array2d[wp.vec3],
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_vertcell: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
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
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_idx: wp.array2d[wp.vec4i],
    aset_geom: wp.array2d[int],
    aset_standoff: wp.array2d[float],
    aset_mu: wp.array2d[float],
    aset_lam: wp.array2d[float],
    geom_corners: wp.array2d[wp.vec3],
    geom_edges: wp.array3d[wp.vec3],
    world_done: wp.array[int],
    x: wp.array2d[wp.vec3],
    xtil: wp.array2d[wp.vec3],
    xfree: wp.array2d[wp.vec3],
    dofadr: wp.array[int],
    pin_has_chain: wp.array[bool],
    pin_num_chain: wp.array[int],
    node_dofadr: wp.array[int],
    node_pin_has_chain: wp.array[bool],
    node_pin_num_chain: wp.array[int],
    # Out:
    aset_ld0_out: wp.array2d[float],
    pair_ln_out: wp.array2d[wp.vec3],
    pair_lcw_out: wp.array2d[wp.vec4],
    pair_liv_out: wp.array2d[wp.vec4i],
    pair_lniv_out: wp.array2d[int],
    pair_rownnz_out: wp.array2d[int],
    pair_in_ws_out: wp.array2d[int],
  ):
    """Linearizes active-set pairs at xfree using pair_gap and selects initial working set."""
    worldid, s = wp.tid()
    if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_type.shape[1]):
      return

    pt = aset_type[worldid, s]
    idx = aset_idx[worldid, s]
    gi = aset_geom[worldid, s]
    delta = aset_standoff[worldid, s]
    mu = aset_mu[worldid, s]

    off, nvert = pair_vert_range(pt)
    xf0 = xfree[worldid, idx[off]]
    xf1 = xfree[worldid, idx[off + 1]] if nvert > 1 else wp.vec3(0.0, 0.0, 0.0)
    xf2 = xfree[worldid, idx[off + 2]] if nvert > 2 else wp.vec3(0.0, 0.0, 0.0)
    xf3 = xfree[worldid, idx[off + 3]] if nvert > 3 else wp.vec3(0.0, 0.0, 0.0)

    dd, n, liv, lcw, lniv = eval_pair_gap(
      geom_type,
      geom_dataid,
      geom_size,
      mesh_vertadr,
      mesh_vert,
      mesh_polynum,
      mesh_polyadr,
      mesh_polynormal,
      mesh_polyvertadr,
      mesh_polyvertnum,
      mesh_polyvert,
      geom_xpos_in,
      geom_xquat_in,
      geom_corners,
      geom_edges,
      worldid,
      pt,
      idx,
      gi,
      xf0,
      xf1,
      xf2,
      xf3,
    )

    row_entries = int(0)
    has_nonzero = bool(False)
    for k in range(lniv):
      vk = liv[k]
      if dofadr[vk] >= 0:
        row_entries += 3
        has_nonzero = True
      elif pin_has_chain[vk]:
        row_entries += pin_num_chain[vk]
        has_nonzero = True
    if wp.static(has_interp):
      pnode, pnw, npn = _ipc_collect_interp_nodes(
        flex_interp,
        flex_cellnum,
        flex_nodeadr,
        flex_vertcell,
        flex_vert0,
        flex_vertflexid,
        node_dofadr,
        node_pin_has_chain,
        lniv,
        liv,
        lcw,
      )
      for i in range(npn):
        ni = pnode[i]
        if node_dofadr[ni] >= 0:
          row_entries += 3
          if pnw[i] != 0.0:
            has_nonzero = True
        elif node_pin_has_chain[ni]:
          row_entries += node_pin_num_chain[ni]
          if pnw[i] != 0.0:
            has_nonzero = True
      row_entries = wp.min(row_entries, nv)
    aset_ld0_out[worldid, s] = dd
    pair_ln_out[worldid, s] = n
    pair_lcw_out[worldid, s] = lcw
    pair_liv_out[worldid, s] = liv
    pair_lniv_out[worldid, s] = lniv
    if lniv == 0 or row_entries == 0 or not has_nonzero:
      pair_rownnz_out[worldid, s] = 0
      pair_in_ws_out[worldid, s] = 0
      return
    pair_rownnz_out[worldid, s] = row_entries

    lam_over_mu = aset_lam[worldid, s] / wp.max(mu, 1e-12)
    r_til = _pair_linear_gap(dd, delta, n, liv, lcw, lniv, xtil, xfree, worldid) - lam_over_mu
    r_x = _pair_linear_gap(dd, delta, n, liv, lcw, lniv, x, xfree, worldid) - lam_over_mu
    pair_in_ws_out[worldid, s] = 1 if (r_til < 0.0 or r_x < 0.0) else 0

  return kernel


@wp.kernel
def _ipc_check_omitted_pairs_kernel(
  # In:
  naset: wp.array[int],
  aset_standoff: wp.array2d[float],
  aset_mu: wp.array2d[float],
  aset_ld0: wp.array2d[float],
  aset_lam: wp.array2d[float],
  pair_ln: wp.array2d[wp.vec3],
  pair_liv: wp.array2d[wp.vec4i],
  pair_lcw: wp.array2d[wp.vec4],
  pair_lniv: wp.array2d[int],
  pair_rownnz: wp.array2d[int],
  xprop: wp.array2d[wp.vec3],
  xfree: wp.array2d[wp.vec3],
  ws_done: wp.array[int],
  # Out:
  pair_in_ws_out: wp.array2d[int],
  ws_nadd_out: wp.array[int],
):
  """Checks omitted active-set pairs for working set expansion."""
  worldid, s = wp.tid()
  if ws_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_ld0.shape[1]):
    return
  if pair_in_ws_out[worldid, s] != 0:
    return
  lniv = pair_lniv[worldid, s]
  if lniv == 0 or pair_rownnz[worldid, s] == 0:
    return
  craw = _pair_linear_gap(
    aset_ld0[worldid, s],
    aset_standoff[worldid, s],
    pair_ln[worldid, s],
    pair_liv[worldid, s],
    pair_lcw[worldid, s],
    lniv,
    xprop,
    xfree,
    worldid,
  )
  r = craw - aset_lam[worldid, s] / wp.max(aset_mu[worldid, s], 1e-12)
  if r < -IPC_WS_TOL:
    pair_in_ws_out[worldid, s] = 1
    wp.atomic_add(ws_nadd_out, worldid, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _ipc_init_ws_kernel(
  # Model:
  is_sparse: bool,
  # Data in:
  qacc_warmstart_in: wp.array2d[float],
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  # In:
  saved_nefc: wp.array[int],
  world_done_in: wp.array[int],
  # Out:
  ws_entry_out: wp.array2d[float],
  ws_done_out: wp.array[int],
  active_count_out: wp.array[int],
  active_nnz_out: wp.array[int],
  ws_cond_out: wp.array[int],
  ws_iter_out: wp.array[int],
):
  worldid, dofid = wp.tid()
  ws_entry_out[worldid, dofid] = qacc_warmstart_in[worldid, dofid]
  if dofid == 0:
    ws_done_out[worldid] = world_done_in[worldid]
    active_count_out[worldid] = 0
    if is_sparse:
      # native rows are not ordered by rowadr, append after the largest row end
      snefc = wp.min(saved_nefc[worldid], efc_J_rowadr_in.shape[1])
      nnz = int(0)
      for r in range(snefc):
        nnz = wp.max(nnz, efc_J_rowadr_in[worldid, r] + efc_J_rownnz_in[worldid, r])
      active_nnz_out[worldid] = nnz
    if worldid == 0:
      ws_cond_out[0] = 1
      ws_iter_out[0] = 0


@cache_kernel
def _ipc_publish_assign_rows_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    is_sparse: bool,
    # Data in:
    njmax_in: int,
    njmax_nnz_in: int,
    # In:
    naset: wp.array[int],
    ws_done: wp.array[int],
    pair_rownnz: wp.array2d[int],
    saved_nefc: wp.array[int],
    saved_jtdaj_nblock: wp.array[int],
    # Data out:
    nefc_out: wp.array[int],
    efc_jtdaj_adr_out: wp.array2d[int],
    efc_jtdaj_nrow_out: wp.array2d[int],
    efc_jtdaj_nblock_out: wp.array[int],
    efc_J_rowadr_out: wp.array2d[int],
    overflow_out: wp.array[int],
    # Out:
    active_count_out: wp.array[int],
    active_nnz_out: wp.array[int],
    pair_in_ws_out: wp.array2d[int],
  ):
    """Assigns rows and JTDAJ blocks to the working-set pairs in slot order, one block per world.

    A block scan assigns them in parallel when every row fits; otherwise one thread assigns them in
    order, skipping the rows that overflow.
    """
    worldid, tid = wp.tid()
    if ws_done[worldid] != 0:
      return
    nthread = wp.block_dim()
    n = wp.min(naset[worldid], pair_in_ws_out.shape[1])
    snefc = wp.min(saved_nefc[worldid], njmax_in)
    sblk = wp.min(saved_jtdaj_nblock[worldid], njmax_in)
    act_cnt = active_count_out[worldid]
    act_nnz = active_nnz_out[worldid]

    # rows and nonzeros of each thread's contiguous chunk of slots
    chunk = (n + nthread - 1) // nthread
    s0 = wp.min(tid * chunk, n)
    s1 = wp.min(s0 + chunk, n)
    cnt_local = int(0)
    nnz_local = int(0)
    for s in range(s0, s1):
      if pair_in_ws_out[worldid, s] == 1:
        row_entries = pair_rownnz[worldid, s]
        if row_entries > 0:
          cnt_local += 1
          nnz_local += row_entries
    cnt_pre = wp.untile(wp.tile_scan_exclusive(wp.tile(cnt_local)))
    nnz_pre = wp.untile(wp.tile_scan_exclusive(wp.tile(nnz_local)))
    cnt_tot = wp.tile_sum(wp.tile(cnt_local))[0]
    nnz_tot = wp.tile_sum(wp.tile(nnz_local))[0]
    fits = snefc + act_cnt + cnt_tot <= njmax_in and (not is_sparse or act_nnz + nnz_tot <= njmax_nnz_in)
    if fits:
      r = snefc + act_cnt + cnt_pre
      b = sblk + act_cnt + cnt_pre
      adr = act_nnz + nnz_pre
      for s in range(s0, s1):
        if pair_in_ws_out[worldid, s] != 1:
          continue
        row_entries = pair_rownnz[worldid, s]
        if row_entries == 0:
          pair_in_ws_out[worldid, s] = 2
          continue
        if is_sparse:
          efc_J_rowadr_out[worldid, r] = adr
          adr += row_entries
          if b < njmax_in:
            efc_jtdaj_adr_out[worldid, b] = r
            efc_jtdaj_nrow_out[worldid, b] = 1
            b += 1
        pair_in_ws_out[worldid, s] = -(r + 1)
        r += 1
      if tid == 0:
        active_count_out[worldid] = act_cnt + cnt_tot
        active_nnz_out[worldid] = act_nnz + nnz_tot
        nefc_out[worldid] = wp.min(snefc + act_cnt + cnt_tot, njmax_in)
        if is_sparse:
          efc_jtdaj_nblock_out[worldid] = wp.min(sblk + act_cnt + cnt_tot, njmax_in)
      return
    if tid != 0:
      return

    overflow_nefc = bool(False)
    overflow_nnz = bool(False)
    for s in range(n):
      if pair_in_ws_out[worldid, s] != 1:
        continue
      row_entries = pair_rownnz[worldid, s]
      if row_entries == 0:
        pair_in_ws_out[worldid, s] = 2
        continue

      if is_sparse:
        if snefc + act_cnt >= njmax_in:
          overflow_nefc = True
          pair_in_ws_out[worldid, s] = 2
          continue
        if act_nnz + row_entries > njmax_nnz_in:
          overflow_nnz = True
          pair_in_ws_out[worldid, s] = 2
          continue
        r = snefc + act_cnt
        efc_J_rowadr_out[worldid, r] = act_nnz
        b = sblk + act_cnt
        if b < njmax_in:
          efc_jtdaj_adr_out[worldid, b] = r
          efc_jtdaj_nrow_out[worldid, b] = 1
        act_nnz += row_entries
        act_cnt += 1
        pair_in_ws_out[worldid, s] = -(r + 1)
      else:
        if snefc + act_cnt >= njmax_in:
          overflow_nefc = True
          pair_in_ws_out[worldid, s] = 2
          continue
        r = snefc + act_cnt
        act_cnt += 1
        pair_in_ws_out[worldid, s] = -(r + 1)

    if overflow_nefc:
      if wp.static(bool(warn_overflow & OverflowType.NEFC)):
        wp.printf(
          "IPC constraint rows overflow - please increase njmax beyond %d\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NEFC (or = 0 for all)\n",
          njmax_in,
        )
      overflow_out[worldid] = overflow_out[worldid] | wp.static(OverflowType.NEFC)
    if overflow_nnz:
      if wp.static(bool(warn_overflow & OverflowType.NJMAX_NNZ)):
        wp.printf(
          "IPC constraint Jacobian nonzeros overflow - please increase njmax_nnz beyond %d\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.NJMAX_NNZ (or = 0 for all)\n",
          njmax_nnz_in,
        )
      overflow_out[worldid] = overflow_out[worldid] | wp.static(OverflowType.NJMAX_NNZ)

    active_count_out[worldid] = act_cnt
    active_nnz_out[worldid] = act_nnz
    nefc_out[worldid] = wp.min(snefc + act_cnt, njmax_in)
    if is_sparse:
      efc_jtdaj_nblock_out[worldid] = wp.min(sblk + act_cnt, njmax_in)

  return kernel


@wp.kernel
def _ipc_zero_dense_efc_rows_kernel(
  # In:
  naset: wp.array[int],
  ws_done: wp.array[int],
  pair_in_ws: wp.array2d[int],
  # Data out:
  efc_J_out: wp.array3d[float],
):
  worldid, s, c = wp.tid()
  if ws_done[worldid] != 0 or s >= wp.min(naset[worldid], pair_in_ws.shape[1]):
    return
  pws = pair_in_ws[worldid, s]
  if pws >= 0:
    return
  r = -pws - 1
  efc_J_out[worldid, r, c] = 0.0


@cache_kernel
def _ipc_publish_pairs_kernel(is_sparse: bool, has_interp: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    flex_interp: wp.array[int],
    flex_cellnum: wp.array[wp.vec3i],
    flex_nodeadr: wp.array[int],
    flex_vertcell: wp.array[int],
    flex_vert0: wp.array[wp.vec3],
    flex_vertflexid: wp.array[int],
    # Data in:
    qvel_in: wp.array2d[float],
    xquat_in: wp.array2d[wp.quat],
    efc_J_rowadr_in: wp.array2d[int],
    # In:
    naset: wp.array[int],
    ws_done: wp.array[int],
    aset_standoff: wp.array2d[float],
    aset_mu: wp.array2d[float],
    aset_ld0: wp.array2d[float],
    aset_lam: wp.array2d[float],
    aset_cnt: wp.array2d[int],
    pair_ln: wp.array2d[wp.vec3],
    pair_lcw: wp.array2d[wp.vec4],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lniv: wp.array2d[int],
    pair_rownnz: wp.array2d[int],
    xold: wp.array2d[wp.vec3],
    xfree: wp.array2d[wp.vec3],
    pvel: wp.array2d[wp.vec3],
    fidx: wp.array[int],
    dofadr: wp.array[int],
    pbody: wp.array[int],
    timestep: wp.array[float],
    pin_has_chain: wp.array[bool],
    pin_num_chain: wp.array[int],
    pin_chain_adr: wp.array[int],
    pin_chain_dof: wp.array[int],
    pin_dof_axis: wp.array2d[wp.vec3],
    node_dofadr: wp.array[int],
    node_pbody: wp.array[int],
    node_pin_has_chain: wp.array[bool],
    node_pin_num_chain: wp.array[int],
    node_pin_chain_adr: wp.array[int],
    node_pin_chain_dof: wp.array[int],
    # Data out:
    efc_type_out: wp.array2d[int],
    efc_id_out: wp.array2d[int],
    efc_J_rownnz_out: wp.array2d[int],
    efc_J_colind_out: wp.array3d[int],
    efc_J_out: wp.array3d[float],
    efc_D_out: wp.array2d[float],
    efc_aref_out: wp.array2d[float],
    efc_frictionloss_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    pair_in_ws_out: wp.array2d[int],
  ):
    worldid, s = wp.tid()
    if ws_done[worldid] != 0 or s >= wp.min(naset[worldid], pair_in_ws_out.shape[1]):
      return
    pws = pair_in_ws_out[worldid, s]
    if pws >= 0:
      return
    r = -pws - 1
    pair_in_ws_out[worldid, s] = 2

    h, h2, refc = _init_published_efc_row(
      worldid,
      s,
      r,
      timestep,
      aset_mu,
      aset_ld0,
      aset_standoff,
      aset_lam,
      aset_cnt,
      efc_type_out,
      efc_id_out,
      efc_D_out,
      efc_frictionloss_out,
      efc_force_out,
      efc_state_out,
    )

    lniv = pair_lniv[worldid, s]
    ln = pair_ln[worldid, s]
    liv = pair_liv[worldid, s]
    lcw = pair_lcw[worldid, s]
    rowadr = efc_J_rowadr_in[worldid, r] if wp.static(is_sparse) else 0
    max_nnz = pair_rownnz[worldid, s] if wp.static(is_sparse) else 0
    cur = int(0)

    for k in range(lniv):
      vk = liv[k]
      cwk = lcw[k]
      cwk_h2 = cwk * h2
      xo_minus_xf = xold[worldid, vk] - xfree[worldid, vk]
      da = dofadr[vk]
      if da >= 0:
        R = math.quat_to_mat(xquat_in[worldid, pbody[vk]])
        qv = wp.vec3(qvel_in[worldid, da], qvel_in[worldid, da + 1], qvel_in[worldid, da + 2])
        refc -= cwk * wp.dot(ln, xo_minus_xf + (R * qv) * h)
        rtn = wp.transpose(R) * ln
        if wp.static(is_sparse):
          if wp.static(has_interp):
            for a in range(3):
              cur = _ipc_efc_row_add(worldid, rowadr, max_nnz, cur, da + a, cwk_h2 * rtn[a], efc_J_colind_out, efc_J_out)
          else:
            for a in range(3):
              efc_J_colind_out[worldid, 0, rowadr + cur] = da + a
              efc_J_out[worldid, 0, rowadr + cur] = cwk_h2 * rtn[a]
              cur += 1
        else:
          for a in range(3):
            efc_J_out[worldid, r, da + a] += cwk_h2 * rtn[a]
      elif pin_has_chain[vk]:
        refc -= cwk * wp.dot(ln, xo_minus_xf + pvel[worldid, vk] * h)
        nchain = pin_num_chain[vk]
        adr = pin_chain_adr[vk]
        for j in range(nchain):
          jdof = pin_chain_dof[adr + j]
          val = cwk_h2 * wp.dot(ln, pin_dof_axis[worldid, jdof])
          if wp.static(is_sparse):
            if wp.static(has_interp):
              cur = _ipc_efc_row_add(worldid, rowadr, max_nnz, cur, jdof, val, efc_J_colind_out, efc_J_out)
            else:
              efc_J_colind_out[worldid, 0, rowadr + cur] = jdof
              efc_J_out[worldid, 0, rowadr + cur] = val
              cur += 1
          else:
            efc_J_out[worldid, r, jdof] += val
      elif wp.static(has_interp):
        if flex_interp[flex_vertflexid[vk]] == 1 and fidx[vk] >= 0:
          refc -= cwk * wp.dot(ln, xo_minus_xf + pvel[worldid, vk] * h)

    if wp.static(has_interp):
      pnode, pnw, npn = _ipc_collect_interp_nodes(
        flex_interp,
        flex_cellnum,
        flex_nodeadr,
        flex_vertcell,
        flex_vert0,
        flex_vertflexid,
        node_dofadr,
        node_pin_has_chain,
        lniv,
        liv,
        lcw,
      )
      for i in range(npn):
        w = pnw[i]
        if w == 0.0:
          continue
        w_h2 = w * h2
        ni = pnode[i]
        da = node_dofadr[ni]
        if da >= 0:
          R = math.quat_to_mat(xquat_in[worldid, node_pbody[ni]])
          rtn = wp.transpose(R) * ln
          if wp.static(is_sparse):
            for a in range(3):
              cur = _ipc_efc_row_add(worldid, rowadr, max_nnz, cur, da + a, w_h2 * rtn[a], efc_J_colind_out, efc_J_out)
          else:
            for a in range(3):
              efc_J_out[worldid, r, da + a] += w_h2 * rtn[a]
        elif node_pin_has_chain[ni]:
          nchain = node_pin_num_chain[ni]
          adr = node_pin_chain_adr[ni]
          for j in range(nchain):
            jdof = node_pin_chain_dof[adr + j]
            val = w_h2 * wp.dot(ln, pin_dof_axis[worldid, jdof])
            if wp.static(is_sparse):
              cur = _ipc_efc_row_add(worldid, rowadr, max_nnz, cur, jdof, val, efc_J_colind_out, efc_J_out)
            else:
              efc_J_out[worldid, r, jdof] += val

    efc_aref_out[worldid, r] = refc

    if wp.static(is_sparse):
      if wp.static(has_interp):
        efc_J_rownnz_out[worldid, r] = cur
      else:
        # Insertion sort by column index and merge duplicate column entries
        for i in range(1, cur):
          ci = efc_J_colind_out[worldid, 0, rowadr + i]
          ji = efc_J_out[worldid, 0, rowadr + i]
          j = i - 1
          while j >= 0 and efc_J_colind_out[worldid, 0, rowadr + j] > ci:
            efc_J_colind_out[worldid, 0, rowadr + j + 1] = efc_J_colind_out[worldid, 0, rowadr + j]
            efc_J_out[worldid, 0, rowadr + j + 1] = efc_J_out[worldid, 0, rowadr + j]
            j -= 1
          efc_J_colind_out[worldid, 0, rowadr + j + 1] = ci
          efc_J_out[worldid, 0, rowadr + j + 1] = ji

        w = int(0)
        for i in range(cur):
          if w > 0 and efc_J_colind_out[worldid, 0, rowadr + w - 1] == efc_J_colind_out[worldid, 0, rowadr + i]:
            efc_J_out[worldid, 0, rowadr + w - 1] += efc_J_out[worldid, 0, rowadr + i]
          else:
            if w != i:
              efc_J_colind_out[worldid, 0, rowadr + w] = efc_J_colind_out[worldid, 0, rowadr + i]
              efc_J_out[worldid, 0, rowadr + w] = efc_J_out[worldid, 0, rowadr + i]
            w += 1
        efc_J_rownnz_out[worldid, r] = w

  return kernel


def _efc_publish(m: Model, d: Data, ws: IpcWorkspace, max_aset: int):
  """Assigns and populates EFC rows for newly added working-set pairs (ipc_efcPublish)."""
  wp.launch_tiled(
    _ipc_publish_assign_rows_kernel(int(m.opt.warn_overflow)),
    dim=d.nworld,
    block_dim=m.block_dim.ipc_publish,
    inputs=[
      m.is_sparse,
      d.njmax,
      d.njmax_nnz,
      ws.naset,
      ws.ws_done,
      ws.pair_rownnz,
      ws.saved_nefc,
      ws.saved_jtdaj_nblock,
    ],
    outputs=[
      d.nefc,
      d.efc.jtdaj_adr,
      d.efc.jtdaj_nrow,
      d.efc.jtdaj_nblock,
      d.efc.J_rowadr,
      d.overflow,
      ws.active_count,
      ws.active_nnz,
      ws.pair_in_ws,
    ],
  )
  if not m.is_sparse:
    wp.launch(
      _ipc_zero_dense_efc_rows_kernel,
      dim=(d.nworld, max_aset, d.efc.J.shape[2]),
      inputs=[
        ws.naset,
        ws.ws_done,
        ws.pair_in_ws,
      ],
      outputs=[d.efc.J],
    )
  wp.launch(
    _ipc_publish_pairs_kernel(m.is_sparse, _has_active_ipc_interp(m)),
    dim=(d.nworld, max_aset),
    inputs=[
      m.flex_interp,
      m.flex_cellnum,
      m.flex_nodeadr,
      m.flex_vertcell,
      m.flex_vert0,
      m.flex_vertflexid,
      d.qvel,
      d.xquat,
      d.efc.J_rowadr,
      ws.naset,
      ws.ws_done,
      ws.aset_standoff,
      ws.aset_mu,
      ws.aset_ld0,
      ws.aset_lam,
      ws.aset_cnt,
      ws.pair_ln,
      ws.pair_lcw,
      ws.pair_liv,
      ws.pair_lniv,
      ws.pair_rownnz,
      ws.xold,
      ws.xfree,
      ws.pvel,
      ws.fidx,
      ws.dofadr,
      ws.pbody,
      m.opt.timestep,
      ws.pin_has_chain,
      ws.pin_num_chain,
      ws.pin_chain_adr,
      ws.pin_chain_dof,
      ws.pin_dof_axis,
      ws.node_dofadr,
      ws.node_pbody,
      ws.node_pin_has_chain,
      ws.node_pin_num_chain,
      ws.node_pin_chain_adr,
      ws.node_pin_chain_dof,
    ],
    outputs=[
      d.efc.type,
      d.efc.id,
      d.efc.J_rownnz,
      d.efc.J_colind,
      d.efc.J,
      d.efc.D,
      d.efc.aref,
      d.efc.frictionloss,
      d.efc.force,
      d.efc.state,
      ws.pair_in_ws,
    ],
  )


@wp.kernel
def _ipc_finish_ws_and_init_ls_kernel(
  # In:
  saved_nefc: wp.array[int],
  saved_jtdaj_nblock: wp.array[int],
  world_done_in: wp.array[int],
  ws_entry_in: wp.array2d[float],
  # Data out:
  nefc_out: wp.array[int],
  qacc_warmstart_out: wp.array2d[float],
  efc_jtdaj_nblock_out: wp.array[int],
  # Out:
  ls_done_out: wp.array[int],
  ls_cond_out: wp.array[int],
  ls_iter_out: wp.array[int],
):
  worldid, dofid = wp.tid()
  qacc_warmstart_out[worldid, dofid] = ws_entry_in[worldid, dofid]
  if dofid == 0:
    nefc_out[worldid] = saved_nefc[worldid]
    efc_jtdaj_nblock_out[worldid] = saved_jtdaj_nblock[worldid]
    ls_done_out[worldid] = world_done_in[worldid]
    if worldid == 0:
      ls_cond_out[0] = 1
      ls_iter_out[0] = 0


def _efc_restore(m: Model, d: Data, ws: IpcWorkspace):
  """Restores d.nefc, d.efc.jtdaj_nblock, and d.qacc_warmstart after working-set solve."""
  wp.launch(
    _ipc_finish_ws_and_init_ls_kernel,
    dim=(d.nworld, m.nv),
    inputs=[
      ws.saved_nefc,
      ws.saved_jtdaj_nblock,
      ws.world_done,
      ws.ws_entry,
    ],
    outputs=[
      d.nefc,
      d.qacc_warmstart,
      d.efc.jtdaj_nblock,
      ws.ls_done,
      ws.ls_cond,
      ws.ls_iter,
    ],
  )


@wp.kernel
def _ipc_post_solve_kernel(
  # Data in:
  solver_niter_in: wp.array[int],
  qvel_in: wp.array2d[float],
  qacc_in: wp.array2d[float],
  # In:
  own: wp.array[bool],
  timestep: wp.array[float],
  w: wp.array2d[float],
  ws_done: wp.array[int],
  # Data out:
  qacc_warmstart_out: wp.array2d[float],
  # Out:
  wprop_out: wp.array2d[float],
  ddw_out: wp.array2d[float],
  total_solver_niter_out: wp.array[int],
):
  worldid, dofid = wp.tid()
  if ws_done[worldid] != 0:
    return
  if dofid == 0:
    total_solver_niter_out[worldid] += solver_niter_in[worldid]
  qacc_warmstart_out[worldid, dofid] = qacc_in[worldid, dofid]
  h = timestep[worldid % timestep.shape[0]]
  if own[dofid]:
    wp_val = qvel_in[worldid, dofid] + h * qacc_in[worldid, dofid]
    wprop_out[worldid, dofid] = wp_val
    ddw_out[worldid, dofid] = wp_val - w[worldid, dofid]
  else:
    wprop_out[worldid, dofid] = 0.0
    ddw_out[worldid, dofid] = 0.0


@cache_kernel
def _ipc_update_and_check_ws_done_kernel(warn_overflow: int, ws_rounds: int = IPC_WS_ROUNDS):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # In:
    ws_nadd_in: wp.array[int],
    # Data out:
    overflow_out: wp.array[int],
    # Out:
    ws_done_out: wp.array[int],
    ws_iter_out: wp.array[int],
    ws_cond_out: wp.array[int],
  ):
    worldid = wp.tid()
    if ws_nadd_in[worldid] == 0:
      ws_done_out[worldid] = 1
    if worldid == 0:
      nworld = ws_nadd_in.shape[0]
      it = ws_iter_out[0] + 1
      ws_iter_out[0] = it
      has_added = int(0)
      for w in range(nworld):
        if ws_nadd_in[w] > 0:
          has_added = int(1)
          if it >= wp.static(ws_rounds):
            if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
              wp.printf(
                "IPC working set rounds limit reached (world %d)\n"
                "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
                w,
              )
            overflow_out[w] = overflow_out[w] | wp.static(OverflowType.ITERATIONS)
      ws_cond_out[0] = 0 if it >= wp.static(ws_rounds) else has_added

  return kernel


@cache_kernel
def _ipc_update_lambda_kernel(deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = 4

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # In:
    naset: wp.array[int],
    aset_type: wp.array2d[int],
    aset_standoff: wp.array2d[float],
    aset_mu: wp.array2d[float],
    aset_ld0: wp.array2d[float],
    pair_ln: wp.array2d[wp.vec3],
    pair_liv: wp.array2d[wp.vec4i],
    pair_lcw: wp.array2d[wp.vec4],
    pair_lniv: wp.array2d[int],
    x: wp.array2d[wp.vec3],
    xfree: wp.array2d[wp.vec3],
    world_done: wp.array[int],
    # Data out:
    flexvert_lambda_out: wp.array2d[float],
    # Out:
    vert_loaded_out: wp.array2d[int],
    aset_lam_out: wp.array2d[float],
    aset_cnt_out: wp.array2d[int],
  ):
    """Updates AL multipliers and contact ages across active-set pairs (ipc_flexLamUpdate)."""
    worldid, s = wp.tid()
    if world_done[worldid] != 0 or s >= wp.min(naset[worldid], aset_type.shape[1]):
      return

    lam = aset_lam_out[worldid, s]
    lniv = pair_lniv[worldid, s]
    dd0 = aset_ld0[worldid, s]
    if dd0 < 1e20 or lam > 0.0:
      mu = aset_mu[worldid, s]
      craw = _pair_linear_gap(
        dd0,
        aset_standoff[worldid, s],
        pair_ln[worldid, s],
        pair_liv[worldid, s],
        pair_lcw[worldid, s],
        lniv,
        x,
        xfree,
        worldid,
      )
      active = craw - math.safe_div(lam, mu) <= 0.0
      lam = wp.max(0.0, lam - craw * mu) if active else 0.0
      aset_lam_out[worldid, s] = lam
      aset_cnt_out[worldid, s] = _ipc_age_step(aset_cnt_out[worldid, s], active)

    if lam > 0.0:
      liv = pair_liv[worldid, s]
      lcw = pair_lcw[worldid, s]
      for p in range(lniv):
        vert_loaded_out[worldid, liv[p]] = 1
        wp.atomic_add(flexvert_lambda_out, worldid, liv[p], lam * wp.abs(lcw[p]))

  return kernel


def _flex_lam_update(m: Model, d: Data, ws: IpcWorkspace, max_aset: int):
  """Updates AL multipliers and contact ages across pairs and vertices (ipc_flexLamUpdate)."""
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)
  wp.launch(
    _ipc_clear_flexvert_lambda_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.enableflags,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      ws.world_done,
    ],
    outputs=[d.flexvert_lambda, ws.vert_nnew],
  )
  wp.launch(
    _ipc_update_lambda_kernel(det_atomics),
    dim=(d.nworld, max_aset),
    inputs=[
      ws.naset,
      ws.aset_type,
      ws.aset_standoff,
      ws.aset_mu,
      ws.aset_ld0,
      ws.pair_ln,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      ws.x,
      ws.xfree,
      ws.world_done,
    ],
    outputs=[d.flexvert_lambda, ws.vert_nnew, ws.aset_lam, ws.aset_cnt],
  )
  wp.launch(
    _ipc_flexvert_age_step_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.opt.enableflags,
      m.flex_ipc,
      m.flex_dim,
      m.flex_interp,
      m.flex_shellnum,
      m.flex_bvhadr,
      m.flex_vertflexid,
      ws.vert_nnew,
      ws.world_done,
    ],
    outputs=[d.flexvert_conage],
  )


@wp.kernel
def _ipc_advance_wfree_kernel(
  # In:
  own: wp.array[bool],
  is_throttled: wp.array[bool],
  alpha_min: wp.array[float],
  w: wp.array2d[float],
  world_done: wp.array[int],
  # Out:
  wfree_out: wp.array2d[float],
):
  """Advances wfree along the accepted search direction w by the CCD step size alpha_min."""
  worldid, dofid = wp.tid()
  if world_done[worldid] != 0:
    return

  ac = alpha_min[worldid]
  if own[dofid]:
    if not is_throttled[dofid]:
      wfree_out[worldid, dofid] = w[worldid, dofid]
    elif ac > IPC_ALPHA_LB:
      wfree_out[worldid, dofid] += ac * (w[worldid, dofid] - wfree_out[worldid, dofid])


@wp.kernel
def _ipc_advance_world_state_kernel(
  # In:
  alpha_min: wp.array[float],
  last_ls_alpha: wp.array[float],
  newton_converged: wp.array[int],
  # Out:
  beta_out: wp.array[float],
  world_done_out: wp.array[int],
  stall_out: wp.array[int],
):
  """Updates cumulative step fraction beta, stall counter, and world completion flag."""
  worldid = wp.tid()
  if world_done_out[worldid] != 0:
    return

  ac = alpha_min[worldid]
  beta_val = beta_out[worldid] + (1.0 - beta_out[worldid]) * ac
  beta_out[worldid] = beta_val
  if beta_val >= 1.0 - 1e-6 and (last_ls_alpha[worldid] >= 1.0 - 1e-9 or newton_converged[worldid] != 0):
    world_done_out[worldid] = 1
  elif ac > IPC_ALPHA_LB:
    stall_out[worldid] = 0
  else:
    st = stall_out[worldid] + 1
    stall_out[worldid] = st
    if st >= IPC_STALL_MAX:
      world_done_out[worldid] = 1


@cache_kernel
def _ipc_prepare_commit_kernel(warn_overflow: int):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    qvel_in: wp.array2d[float],
    qacc_smooth_in: wp.array2d[float],
    # In:
    own: wp.array[bool],
    timestep: wp.array[float],
    total_solver_niter: wp.array[int],
    beta: wp.array[float],
    stall: wp.array[int],
    world_done: wp.array[int],
    # Data out:
    solver_niter_out: wp.array[int],
    qacc_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    wfree_out: wp.array2d[float],
    qvel_new_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if world_done[worldid] == 2:
      if dofid == 0:
        solver_niter_out[worldid] = 0
      qa = qacc_smooth_in[worldid, dofid]
      if own[dofid]:
        wt = qvel_new_out[worldid, dofid]
        qa_bad = not wp.isfinite(qa) or wp.abs(qa) > MJ_MAXVAL
        wt_bad = not wp.isfinite(wt) or wp.abs(wt) > MJ_MAXVAL
        qacc_out[worldid, dofid] = qa if qa_bad else (wt if wt_bad else qa)
      else:
        qacc_out[worldid, dofid] = qa
      wfree_out[worldid, dofid] = 0.0
      qvel_new_out[worldid, dofid] = qvel_in[worldid, dofid]
      return
    h = timestep[worldid % timestep.shape[0]]
    if dofid == 0:
      solver_niter_out[worldid] = total_solver_niter[worldid]
      if beta[worldid] < 1.0 - 1e-6:
        overflow_out[worldid] = overflow_out[worldid] | wp.static(OverflowType.ITERATIONS)
        if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
          if stall[worldid] >= IPC_STALL_MAX:
            wp.printf(
              "IPC stalled at beta=%.4f (world %d)\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
              beta[worldid],
              worldid,
            )
          else:
            wp.printf(
              "IPC outer iterations limit reached at beta=%.4f (world %d)\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
              beta[worldid],
              worldid,
            )
    if own[dofid]:
      wf = wfree_out[worldid, dofid]
      qvel_new_out[worldid, dofid] = wf
      qacc_out[worldid, dofid] = (wf - qvel_in[worldid, dofid]) / h
    else:
      wfree_out[worldid, dofid] = 0.0
      qvel_new_out[worldid, dofid] = qvel_in[worldid, dofid]
      qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]

  return kernel


@wp.kernel
def _ipc_check_outer_done_kernel(
  # Data in:
  nworld_in: int,
  # In:
  outer_cap: int,
  world_done_in: wp.array[int],
  # Out:
  outer_iter_out: wp.array[int],
  outer_cond_out: wp.array[int],
):
  tid = wp.tid()
  if tid == 0:
    it = outer_iter_out[0] + 1
    outer_iter_out[0] = it
    all_done = int(1)
    for w in range(nworld_in):
      if world_done_in[w] == 0:
        all_done = int(0)
        break
    outer_cond_out[0] = 0 if (all_done == 1 or it >= outer_cap) else 1


@event_scope
def _eval_merit_energy(
  m: Model,
  d: Data,
  ws: IpcWorkspace,
  w_in: wp.array2d[float],
  x_in: wp.array2d[wp.vec3],
  out_energy: wp.array[float],
  skip_world: wp.array[int],
  gauss_mode: Literal["eager", "anchor", "diff"] = "eager",
):
  """Evaluates augmented-Lagrangian merit energy (Gauss + native EFC + contact).

  ``gauss_mode`` selects the Gauss term: ``"eager"`` evaluates it directly against
  ``d.qacc_smooth``, ``"anchor"`` caches ``a0`` and ``M_hat * a0`` while omitting the canceling
  base Gauss offset, and ``"diff"`` evaluates the anchored force-form Gauss difference relative to
  ``a0`` without reading ``d.qacc_smooth``.
  """
  if gauss_mode not in ("eager", "anchor", "diff"):
    raise ValueError(f"Unknown gauss_mode: {gauss_mode!r}")
  out_energy.zero_()
  if gauss_mode == "anchor":
    qacc_eval = ws.merit_qacc0
    wp.launch(
      _ipc_anchor_qacc_kernel,
      dim=(d.nworld, m.nv),
      inputs=[d.qvel, d.qacc_smooth, ws.own, m.opt.timestep, w_in, skip_world],
      outputs=[ws.merit_qacc0],
    )
    derivative.eff_mul_m(
      m,
      d,
      ws.merit_Ma0,
      ws.merit_qacc0,
      efm_con=ws.solver_ctx.efm_con,
      flex_scratch=ws.solver_ctx.flex_scratch,
      sph_state=ws.solver_ctx.sph_state,
    )
  else:
    qacc_eval = ws.wtil
    qacc_ref = ws.merit_qacc0 if gauss_mode == "diff" else d.qacc_smooth
    wp.launch(
      _ipc_tangent_da_kernel,
      dim=(d.nworld, m.nv),
      inputs=[
        d.qvel,
        qacc_ref,
        ws.own,
        m.opt.timestep,
        w_in,
        skip_world,
      ],
      outputs=[ws.da, qacc_eval],
    )
    derivative.eff_mul_m(
      m,
      d,
      ws.M_da,
      ws.da,
      efm_con=ws.solver_ctx.efm_con,
      flex_scratch=ws.solver_ctx.flex_scratch,
      sph_state=ws.solver_ctx.sph_state,
    )
    if gauss_mode == "diff":
      wp.launch_tiled(
        _ipc_eval_gauss_diff_kernel,
        dim=d.nworld,
        inputs=[
          m.nv,
          m.opt.timestep,
          ws.da,
          ws.merit_Ma0,
          ws.solver_ctx.qfrc_smooth_eff,
          ws.M_da,
          skip_world,
        ],
        outputs=[out_energy],
        block_dim=m.block_dim.ipc_merit,
      )
    else:
      wp.launch_tiled(
        _ipc_eval_gauss_energy_kernel,
        dim=d.nworld,
        inputs=[m.nv, m.opt.timestep, ws.da, ws.M_da, skip_world],
        outputs=[out_energy],
        block_dim=m.block_dim.ipc_merit,
      )
  wp.launch_tiled(
    _ipc_eval_merit_native_efc_kernel(m.is_sparse),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.opt.impratio_invsqrt,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.D,
      d.efc.aref,
      d.efc.frictionloss,
      d.nacon,
      ws.saved_nefc,
      m.opt.timestep,
      qacc_eval,
      skip_world,
    ],
    outputs=[out_energy],
    block_dim=m.block_dim.ipc_merit,
  )
  wp.launch_tiled(
    _ipc_eval_merit_contact_kernel,
    dim=d.nworld,
    inputs=[
      ws.naset,
      ws.aset_standoff,
      ws.aset_mu,
      ws.aset_ld0,
      ws.aset_lam,
      ws.aset_cnt,
      ws.pair_ln,
      ws.pair_liv,
      ws.pair_lcw,
      ws.pair_lniv,
      x_in,
      ws.xfree,
      skip_world,
    ],
    outputs=[out_energy],
    block_dim=m.block_dim.ipc_merit,
  )


@event_scope
def ipc(
  m: Model,
  d: Data,
  ws: Optional[IpcWorkspace] = None,
  sph_state: Optional[sph.SphState] = None,
):
  """Executes the barrier-free augmented-Lagrangian IPC contact step across all worlds (mj_ipc)."""
  if m.ncap > 0:
    raise NotImplementedError("IPC is not supported with capstan friction.")
  if m.has_flex_pressure and not (m.opt.disableflags & DisableBit.CONSTRAINT):
    raise NotImplementedError("IPC is not supported with fluid restdensity.")
  if bool(m.opt.enableflags & EnableBit.IPC) and m.ipc_flex_error != 0:
    exc = NotImplementedError if m.ipc_flex_error >= 3 else ValueError
    raise exc(IPC_FLEX_ERRORS[m.ipc_flex_error])
  if not m.has_ipc_eligible_flex or m.nflexvert == 0 or m.nv == 0:
    forward.advance(m, d, d.qacc)
    return

  has_interp = _has_active_ipc_interp(m)
  if ws is None:
    ws = _get_ipc_workspace(m, d)
  max_aset = 0 if bool(m.opt.disableflags & (DisableBit.CONTACT | DisableBit.CONSTRAINT)) else ws.max_aset
  det_atomics = bool(m.opt.deterministic & DeterminismType.ATOMICS)

  ipc_update_geom_features(m, d, ws)

  ctx = ws.solver_ctx
  if sph_state is not None:
    ctx.sph_state = sph_state
  elif m.has_flex_viscosity and not (m.opt.disableflags & DisableBit.DAMPER):
    ctx.sph_state = sph.sph_refresh_state(m, d, ctx.sph_state)

  # Initialize step
  wp.launch(
    _ipc_init_step_kernel,
    dim=(d.nworld, m.nv),
    inputs=[
      d.qvel,
      d.qacc_smooth,
      ws.own,
      m.opt.timestep,
    ],
    outputs=[
      ws.w,
      ws.wtil,
      ws.wfree,
      ws.ddw,
      ws.beta,
      ws.world_done,
      ws.stall,
      ws.total_solver_niter,
      ws.newton_converged,
      ws.last_ls_alpha,
      ws.outer_cond,
      ws.outer_iter,
      ws.init_ncand,
      ws.cand0_valid,
      ws.naset,
    ],
  )

  # Update pinned chain axes, carrier velocity, initial vertex positions, and xtil = points(wtil)
  wp.launch(
    _ipc_init_verts_step_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[
      m.jnt_bodyid,
      m.jnt_axis,
      m.dof_jntid,
      d.qvel,
      d.xquat,
      d.cdof,
      d.flexvert_xpos,
      ws.dofadr,
      ws.pbody,
      ws.pin_has_chain,
      ws.pin_num_chain,
      ws.pin_chain_adr,
      ws.pin_chain_dof,
      ws.wtil,
      m.opt.timestep,
    ],
    outputs=[
      ws.pin_dof_axis,
      ws.pvel,
      ws.xold,
      ws.xfree,
      ws.x,
      ws.xtil,
    ],
  )
  if has_interp:
    wp.launch(
      _ipc_init_nodes_step_kernel,
      dim=(d.nworld, m.nflexnode),
      inputs=[
        m.jnt_bodyid,
        m.jnt_axis,
        m.dof_jntid,
        d.qvel,
        d.xquat,
        d.cdof,
        d.flexnode_xpos,
        ws.node_dofadr,
        ws.node_pbody,
        ws.node_pin_has_chain,
        ws.node_pin_num_chain,
        ws.node_pin_chain_adr,
        ws.node_pin_chain_dof,
        ws.wtil,
        m.opt.timestep,
      ],
      outputs=[
        ws.pin_dof_axis,
        ws.nxold,
        ws.nx,
        ws.nvel,
      ],
    )
    wp.launch(
      _ipc_interp_verts_init_kernel,
      dim=(d.nworld, m.nflexvert),
      inputs=[
        m.opt.enableflags,
        m.flex_ipc,
        m.flex_dim,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_shellnum,
        m.flex_vertcell,
        m.flex_vert0,
        m.flex_bvhadr,
        m.flex_vertflexid,
        ws.nx,
        ws.nvel,
      ],
      outputs=[ws.xtil, ws.pvel],
    )

  # Abort worlds with bad/non-finite free-flight predictors before broadphase
  wp.launch(
    _ipc_check_init_bad_kernel,
    dim=(d.nworld, max(m.nv, m.nflexvert)),
    inputs=[
      m.nv,
      d.qacc_smooth,
      m.nflexvert,
      ws.own,
      ws.fidx,
      ws.pin_has_chain,
      ws.wtil,
      ws.xtil,
    ],
    outputs=[
      d.overflow,
      ws.world_done,
    ],
  )

  # Save existing nefc and JTDAJ block count
  wp.copy(ws.saved_nefc, d.nefc)
  wp.copy(ws.saved_jtdaj_nblock, d.efc.jtdaj_nblock)
  ws.qfrc_rows.zero_()

  # Step-start candidate query at xold over xold -> xtil and seed active set
  ipc_discover_candidates(m, d, ws, ws.xold, ws.xold, ws.xtil, 3.0 * IPC_GHAT, IPC_GHAT, IPC_GHAT)
  _ipc_seed_active_set(m, d, ws)
  ws.fsweep.zero_()

  # When a world has zero initial candidates, initialize flex DOFs to wtil (free flight)
  wp.launch(
    _ipc_free_flight_init_wx_kernel,
    dim=(d.nworld, max(m.nv, m.nflexvert)),
    inputs=[m.nv, m.nflexvert, ws.isflexdof, ws.dofadr, ws.init_ncand, ws.world_done, ws.wtil, ws.xtil],
    outputs=[d.flexvert_lambda, ws.w, ws.x, ws.ls_done],
  )
  if has_interp:
    _points_interp(m, d, ws, ws.w, ws.x, ws.ls_done)

  def _eval_pairs():
    wp.launch(
      _ipc_eval_pairs_kernel(has_interp),
      dim=(d.nworld, max_aset),
      inputs=[
        m.nv,
        m.geom_type,
        m.geom_dataid,
        m.geom_size,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_vertcell,
        m.flex_vert0,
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
        ws.naset,
        ws.aset_type,
        ws.aset_idx,
        ws.aset_geom,
        ws.aset_standoff,
        ws.aset_mu,
        ws.aset_lam,
        ws.geom_corners,
        ws.geom_edges,
        ws.world_done,
        ws.x,
        ws.xtil,
        ws.xfree,
        ws.dofadr,
        ws.pin_has_chain,
        ws.pin_num_chain,
        ws.node_dofadr,
        ws.node_pin_has_chain,
        ws.node_pin_num_chain,
      ],
      outputs=[
        ws.aset_ld0,
        ws.pair_ln,
        ws.pair_lcw,
        ws.pair_liv,
        ws.pair_lniv,
        ws.pair_rownnz,
        ws.pair_in_ws,
      ],
    )
    if has_interp:
      _ipc_update_active_area_mass(m, d, ws, max_aset)

  # Defer the post-friction smooth solve when the inner solver starts from qacc_warmstart;
  # _ipc_init_verts_and_bodies_kernel and _ipc_init_trees_kernel mark every DOF owned, so
  # d.qacc_smooth is unread on tangent and commit projections (matching engine_ipc.c).
  skip_fric_smooth = (
    max_aset > 0
    and m.opt.integrator == IntegratorType.DISCRETE
    and not (m.opt.enableflags & EnableBit.SLEEP)
    and smooth.skip_qacc_smooth(m, d, allow_ipc=True)
    and ctx.qfrc_smooth_eff is not None
  )

  # Linearize seeded pairs at xfree, partition flexvert_lambda across resting pairs, and publish
  # lagged Coulomb friction rows into the discrete effective metric before preparing smooth forces
  if max_aset > 0:
    _eval_pairs()
    _ipc_seed_lambda(m, d, ws, max_aset)
    wp.copy(ws.efm_c_saved, d.efm_c)
    if not skip_fric_smooth:
      wp.copy(ws.qacc_smooth_saved, d.qacc_smooth)
    ws.fric_world_skip.fill_(True)
    wp.launch(
      _ipc_build_friction_kernel(has_interp),
      dim=(d.nworld, max_aset),
      inputs=[
        m.opt.timestep,
        m.geom_condim,
        m.geom_priority,
        m.geom_friction,
        m.flex_condim,
        m.flex_priority,
        m.flex_friction,
        m.flex_interp,
        m.flex_cellnum,
        m.flex_nodeadr,
        m.flex_vertcell,
        m.flex_vert0,
        m.flex_vertflexid,
        d.qvel,
        d.xquat,
        ws.naset,
        ws.aset_type,
        ws.aset_idx,
        ws.aset_geom,
        ws.aset_standoff,
        ws.aset_mu,
        ws.aset_ld0,
        ws.aset_lam,
        ws.pair_ln,
        ws.pair_liv,
        ws.pair_lcw,
        ws.pair_lniv,
        ws.dofadr,
        ws.pbody,
        ws.pin_has_chain,
        ws.pin_num_chain,
        ws.pin_chain_adr,
        ws.pin_chain_dof,
        ws.pin_dof_axis,
        ws.node_dofadr,
        ws.node_pbody,
        ws.node_pin_has_chain,
        ws.node_pin_num_chain,
        ws.node_pin_chain_adr,
        ws.node_pin_chain_dof,
      ],
      outputs=[
        ws.fric_dof,
        ws.fric_val,
        ws.fric_scale,
        ws.fric_nnz,
        ws.fric_world_skip,
      ],
    )
    wp.launch(
      _ipc_add_friction_force_kernel(ws.fric_max_dof if det_atomics else 0, det_atomics),
      dim=d.nworld * 2 * max_aset,
      inputs=[
        m.opt.timestep,
        2 * max_aset,
        ws.fric_dof,
        ws.fric_val,
        ws.fric_scale,
        ws.fric_nnz,
        d.qvel,
      ],
      outputs=[d.efm_c],
    )
    fric_efm_con = (
      ws.fric_dof,
      ws.fric_val,
      ws.fric_scale,
      None,
      ws.fric_nnz,
      2 * max_aset,
      ws.fric_max_dof,
      ws.fric_worldid,
      ws.fric_nworld,
    )
    if not skip_fric_smooth:
      if solver.use_eff_solve_newton(m, d, has_efm_con=True):
        solver.eff_solve_newton(m, d, d.qacc_smooth, efm_con=fric_efm_con, skip=ws.fric_world_skip, ctx=ctx)
      else:
        derivative.eff_solve(
          m, d, d.qacc_smooth, efm_con=fric_efm_con, skip=ws.fric_world_skip, tol_floor=1e-6, sph_state=ctx.sph_state
        )
      wp.launch(
        _ipc_update_wtil_friction_kernel,
        dim=(d.nworld, m.nv),
        inputs=[d.qvel, d.qacc_smooth, ws.own, m.opt.timestep, ws.fric_world_skip],
        outputs=[ws.wtil],
      )
      _points(m, d, ws, ws.wtil, ws.xtil, ws.world_done)
    # Refresh initial working-set flags for outer == 0 using seeded aset_lam and post-friction
    # xtil without re-running active-area mass (matching engine_ipc.c:3472-3476).
    wp.launch(
      _ipc_refresh_aset_mu_kernel(False),
      dim=(d.nworld, max_aset),
      inputs=[
        ws.naset,
        ws.aset_type,
        ws.aset_idx,
        ws.aset_standoff,
        ws.aset_ld0,
        ws.aset_lam,
        ws.pair_ln,
        ws.pair_liv,
        ws.pair_lcw,
        ws.pair_lniv,
        ws.pair_rownnz,
        ws.rad,
        ws.mass,
        ws.x,
        ws.xtil,
        ws.xfree,
        ws.world_done,
      ],
      outputs=[ws.aset_mu, ws.pair_in_ws],
    )
    ctx.efm_con = fric_efm_con
  else:
    ctx.efm_con = None
  # Shift asymmetric actuator-efficiency rows once outside wp.capture_while so inner solves and
  # merit evaluations share the translated box with no allocations inside the loop.
  eff_state = solver.efficiency_begin(
    m,
    d,
    ctx=ctx,
    efm_con=ctx.efm_con,
    recompute_qacc_smooth=not smooth.skip_qacc_smooth(m, d),
    sph_state=ctx.sph_state,
  )
  solver.update_qfrc_smooth_eff(m, d, ctx)

  # Outer loop
  # wp.capture_while exits on convergence when eager (host readback) or captured with graph
  # conditionals; a capture without graph conditionals requires static loops
  use_while = bool(m.opt.graph_conditional or not (d.qacc.device.is_cuda and d.qacc.device.is_capturing))
  outer_cap = IPC_OUTER_ITERATIONS if use_while else IPC_STATIC_OUTER_ITERATIONS
  ws_rounds = IPC_WS_ROUNDS_WHILE if use_while else IPC_WS_ROUNDS
  warn_overflow = int(m.opt.warn_overflow)

  def _ipc_outer_iteration():
    # Initialize working-set rounds, warmstart, and incremental EFC publishing state
    wp.launch(
      _ipc_init_ws_kernel,
      dim=(d.nworld, m.nv),
      inputs=[
        m.is_sparse,
        d.qacc_warmstart,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        ws.saved_nefc,
        ws.world_done,
      ],
      outputs=[
        ws.ws_entry,
        ws.ws_done,
        ws.active_count,
        ws.active_nnz,
        ws.ws_cond,
        ws.ws_iter,
      ],
    )

    def _ipc_ws_round():
      _efc_publish(m, d, ws, max_aset)

      # Solve coupled subproblem on GPU across all worlds (includes discrete warmstart selection)
      solver.solve(
        m,
        d,
        ctx=ctx,
        skip=ws.ws_done,
        qfrc_smooth_eff_ready=True,
        qacc_smooth_valid=ws.fric_world_skip if (skip_fric_smooth and eff_state is None) else None,
        eff_state=eff_state,
      )
      forward.launch_discrete_free_gyro(m, d, d.qacc, d.qacc, False, skip=ws.ws_done)
      _efc_row_force(m, d, ws)

      # Post solve: compute proposal velocity in ws.wn, ddw, and update qacc_warmstart
      wp.launch(
        _ipc_post_solve_kernel,
        dim=(d.nworld, m.nv),
        inputs=[
          d.solver_niter,
          d.qvel,
          d.qacc,
          ws.own,
          m.opt.timestep,
          ws.w,
          ws.ws_done,
        ],
        outputs=[d.qacc_warmstart, ws.wn, ws.ddw, ws.total_solver_niter],
      )

      _points(m, d, ws, ws.wn, ws.xn, ws.ws_done)
      ws.ws_nadd.zero_()
      wp.launch(
        _ipc_check_omitted_pairs_kernel,
        dim=(d.nworld, max_aset),
        inputs=[
          ws.naset,
          ws.aset_standoff,
          ws.aset_mu,
          ws.aset_ld0,
          ws.aset_lam,
          ws.pair_ln,
          ws.pair_liv,
          ws.pair_lcw,
          ws.pair_lniv,
          ws.pair_rownnz,
          ws.xn,
          ws.xfree,
          ws.ws_done,
        ],
        outputs=[ws.pair_in_ws, ws.ws_nadd],
      )
      wp.launch(
        _ipc_update_and_check_ws_done_kernel(warn_overflow, ws_rounds),
        dim=d.nworld,
        inputs=[ws.ws_nadd],
        outputs=[d.overflow, ws.ws_done, ws.ws_iter, ws.ws_cond],
      )

    if use_while:
      wp.capture_while(ws.ws_cond, while_body=_ipc_ws_round)
    else:
      for _ in range(IPC_WS_ROUNDS):
        _ipc_ws_round()

    # Restore qacc_warmstart, nefc, and jtdaj_nblock, and initialize line-search state
    _efc_restore(m, d, ws)

    # Check convergence of the solved direction
    wp.launch_tiled(
      _ipc_check_convergence_kernel,
      dim=d.nworld,
      inputs=[
        m.nv,
        ws.own,
        ws.ddw,
      ],
      outputs=[ws.newton_converged],
      block_dim=m.block_dim.ipc_merit,
    )

    # Base merit energy at current w
    _eval_merit_energy(
      m, d, ws, ws.w, ws.x, ws.merit_energy, ws.world_done, gauss_mode="anchor" if skip_fric_smooth else "eager"
    )

    def _ipc_ls_round():
      wp.launch(
        _ipc_trial_w_kernel,
        dim=(d.nworld, m.nv),
        inputs=[ws.own, ws.world_done, ws.ls_done, ws.ls_iter, ws.w, ws.ddw],
        outputs=[ws.wn],
      )
      _points(m, d, ws, ws.wn, ws.xn, ws.ls_done)
      _eval_merit_energy(
        m, d, ws, ws.wn, ws.xn, ws.merit_energy_trial, ws.ls_done, gauss_mode="diff" if skip_fric_smooth else "eager"
      )

      wp.launch(
        _ipc_linesearch_eval_trial_kernel(warn_overflow),
        dim=d.nworld,
        inputs=[
          ws.world_done,
          ws.ls_done,
          ws.ls_iter,
          ws.merit_energy,
          ws.merit_energy_trial,
          ws.newton_converged,
        ],
        outputs=[
          d.overflow,
          ws.ls_done,
          ws.last_ls_alpha,
          ws.ls_accept,
        ],
      )
      wp.launch(
        _ipc_linesearch_commit_wx_kernel,
        dim=(d.nworld, max(m.nv, m.nflexvert)),
        inputs=[
          m.nv,
          d.nworld,
          m.nflexvert,
          ws.world_done,
          ws.ls_done,
          ws.ls_accept,
          ws.wn,
          ws.xn,
        ],
        outputs=[
          ws.w,
          ws.x,
          ws.ls_iter,
          ws.ls_cond,
        ],
      )

    if use_while:
      wp.capture_while(ws.ls_cond, while_body=_ipc_ls_round)
    else:
      for _ in range(IPC_LS_ITERATIONS):
        _ipc_ls_round()

    # Update persistent pair multipliers across active set and sink into flexvert_lambda
    _flex_lam_update(m, d, ws, max_aset)

    # Post-solve candidate re-query over xfree -> x (reuse Call 1 candidates on outer == 0 when safe)
    ipc_discover_or_reuse_cand0(m, d, ws, 3.0 * IPC_GHAT, 3.0 * IPC_GHAT, IPC_GHAT)

    # Evaluate CCD time of impact and reduce alpha_min per world (mjc_advance)
    ipc_advance(m, d, ws)

    # Earliest-ToI vertex filter and active-set (aset) merge (ipc_mergeActiveSet)
    _ipc_merge_active_set(m, d, ws)

    # Advance wfree, beta, and check completion
    wp.launch(
      _ipc_advance_wfree_kernel,
      dim=(d.nworld, m.nv),
      inputs=[
        ws.own,
        ws.is_throttled,
        ws.alpha_min,
        ws.w,
        ws.world_done,
      ],
      outputs=[ws.wfree],
    )
    wp.launch(
      _ipc_advance_world_state_kernel,
      dim=d.nworld,
      inputs=[
        ws.alpha_min,
        ws.last_ls_alpha,
        ws.newton_converged,
      ],
      outputs=[
        ws.beta,
        ws.world_done,
        ws.stall,
      ],
    )

    # Update xfree = points(wfree) and re-linearize active set for the next outer iteration
    _points(m, d, ws, ws.wfree, ws.xfree, ws.world_done)
    if max_aset > 0:
      _eval_pairs()

    wp.launch(
      _ipc_check_outer_done_kernel,
      dim=1,
      inputs=[
        d.nworld,
        outer_cap,
        ws.world_done,
      ],
      outputs=[
        ws.outer_iter,
        ws.outer_cond,
      ],
    )

  if use_while:
    wp.capture_while(ws.outer_cond, while_body=_ipc_outer_iteration)
  else:
    for _ in range(outer_cap):
      _ipc_outer_iteration()

  if eff_state is not None and eff_state.save_qacc_smooth is not None:
    wp.copy(d.qacc_smooth, eff_state.save_qacc_smooth)

  # Prepare committed accelerations and velocities
  wp.launch(
    _ipc_prepare_commit_kernel(warn_overflow),
    dim=(d.nworld, m.nv),
    inputs=[
      d.qvel,
      d.qacc_smooth,
      ws.own,
      m.opt.timestep,
      ws.total_solver_niter,
      ws.beta,
      ws.stall,
      ws.world_done,
    ],
    outputs=[
      d.solver_niter,
      d.qacc,
      d.overflow,
      ws.wfree,
      ws.wtil,
    ],
  )

  # Evaluate native constraint forces at committed qacc and add pairs' normal and friction forces
  solver.update_constraint(m, d, ctx, eff_shifted=eff_state is not None)
  if eff_state is not None:
    solver.efficiency_end(m, d, eff_state, restore_qacc_smooth=False)
  wp.launch(
    _ipc_add_qfrc_rows_kernel,
    dim=(d.nworld, m.nv),
    inputs=[ws.qfrc_rows],
    outputs=[d.qfrc_constraint],
  )
  if max_aset > 0:
    wp.launch(
      _ipc_add_friction_force_kernel(ws.fric_max_dof if det_atomics else 0, det_atomics),
      dim=d.nworld * 2 * max_aset,
      inputs=[
        m.opt.timestep,
        2 * max_aset,
        ws.fric_dof,
        ws.fric_val,
        ws.fric_scale,
        ws.fric_nnz,
        ws.wtil,
      ],
      outputs=[d.qfrc_constraint],
    )
    wp.copy(d.efm_c, ws.efm_c_saved)
    if not skip_fric_smooth:
      wp.copy(d.qacc_smooth, ws.qacc_smooth_saved)
    ctx.efm_con = None

  # Acceleration sensors
  if m.opt.run_rne_postconstraint:
    smooth.rne_postconstraint(m, d)
  sensor.sensor_acc(m, d, skip_rne_postconstraint=m.opt.run_rne_postconstraint)

  # Advance state and restore IPC velocities and warmstart
  forward.advance(m, d, d.qacc, ws.wfree, qvel_end=ws.wtil)
  wp.copy(d.qacc_warmstart, ws.ws_entry)
