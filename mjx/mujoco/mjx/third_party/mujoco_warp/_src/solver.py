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
import functools
from math import ceil
from typing import Any, Optional

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import capstan
from mujoco.mjx.third_party.mujoco_warp._src import constraint
from mujoco.mjx.third_party.mujoco_warp._src import derivative
from mujoco.mjx.third_party.mujoco_warp._src import island
from mujoco.mjx.third_party.mujoco_warp._src import math
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import sph
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import clz64
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_augmented_factorize_solve_newton_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_factorize_solve_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_solve_newton_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_sparse_tiles_factorize_solve_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_sparse_tiles_factorize_solve_newton_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_sparse_tiles_solve_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_sparse_tiles_solve_newton_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_newton_tile_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import ctz64
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import solve_search_sums
from mujoco.mjx.third_party.mujoco_warp._src.types import InverseContext
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.types import SolverContext
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import efc_threads_per_world
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import event_scope
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import side_stream
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import tile_sync

wp.set_module_options({"enable_backward": False, "default_grid_stride": False})

_SPARSE_BLOCK_CHOLESKY_DIM = types.SPARSE_BLOCK_CHOLESKY_DIM
# Threadblocks per launch of the multi-block sparse-tile Cholesky, shared by the worlds.
_CHOLESKY_MULTIBLOCK_THREADBLOCKS = 1024


def _use_h_perm(m: types.Model) -> bool:
  """Whether sparse-tile Newton H assembly and Cholesky use Model.h_perm."""
  return m.has_h_perm and m.is_sparse and m.nv > _SPARSE_BLOCK_CHOLESKY_DIM and not m.M_tile_full


def _has_passive(m: types.Model) -> bool:
  """Whether passive spring or damper forces are enabled."""
  return not ((m.opt.disableflags & types.DisableBit.SPRING) and (m.opt.disableflags & types.DisableBit.DAMPER))


def _is_structural_h_tiles(m: types.Model, discrete: Optional[bool] = None) -> bool:
  """Whether sparse-tile H masks can be built structurally without scanning H."""
  is_discrete = (m.opt.integrator == types.IntegratorType.DISCRETE) if discrete is None else discrete
  return (
    m.nv > _SPARSE_BLOCK_CHOLESKY_DIM
    and not m.M_tile_full
    and m.is_sparse
    and (not is_discrete or (m.nflexrodedge == 0 and (m.nefmK == 0 or m.M_tile_has_efmK)))
  )


def _use_multiblock_cholesky(m: types.Model, d: types.Data) -> bool:
  """Whether sparse-tile Newton Cholesky uses the multi-block 32x32 factorization."""
  # Multi-block helps low-nworld scenes; high nworld already saturates the GPU per block.
  return (
    m.nv > _SPARSE_BLOCK_CHOLESKY_DIM
    and not m.M_tile_full
    and m.M_tile_size == types.TILE_SIZE_CHOLESKY_LARGE
    and d.nworld <= 512
  )


def _has_capstan(m: types.Model) -> bool:
  """Whether capstan friction constraints are active."""
  return m.ncapblock > 0 and not (m.opt.disableflags & (types.DisableBit.CONSTRAINT | types.DisableBit.FRICTIONLOSS))


def _use_pressure(m: types.Model) -> bool:
  """Whether matrix-free 0D SPH unilateral pressure constraints are active."""
  return m.has_flex_pressure and not (m.opt.disableflags & types.DisableBit.CONSTRAINT)


def _use_cg(m: types.Model) -> bool:
  """Whether the primal solver runs CG (explicitly requested or required for SPH pressure)."""
  return m.opt.solver == types.SolverType.CG or _use_pressure(m)


def create_inverse_context(m: types.Model, d: types.Data) -> InverseContext:
  """Create an InverseContext with allocated workspace arrays.

  Args:
    m: Model.
    d: Data.

  Returns:
    InverseContext with allocated arrays.
  """
  nworld = d.nworld
  njmax = d.njmax

  return InverseContext(
    Jaref=wp.empty((nworld, njmax), dtype=float),
    search_dot=wp.empty((nworld,), dtype=float),
    done=wp.empty((nworld,), dtype=bool),
    quad_changed_ids=wp.empty((nworld, 0), dtype=int),
    quad_changed_count=wp.empty((0,), dtype=int),
    state_changed_count=wp.empty((0,), dtype=int),
    ls_exhausted=wp.empty((0,), dtype=bool),
  )


def create_solver_context(
  m: types.Model,
  d: types.Data,
  inplace_cholesky: bool = False,
  sph_state: Optional[sph.SphState] = None,
) -> SolverContext:
  """Create a SolverContext with allocated workspace arrays.

  Args:
    m: Model.
    d: Data.
    inplace_cholesky: If True, alias hfactor to h for non-incremental Newton
      solves where blocked Cholesky overwrites h in-place each iteration.

  Returns:
    SolverContext with allocated arrays.
  """
  nworld = d.nworld
  nv = m.nv
  nv_pad = m.nv_pad
  njmax = d.njmax

  use_pressure = _use_pressure(m)
  alloc_h = m.opt.solver == types.SolverType.NEWTON and not use_pressure
  alloc_hfactor = alloc_h and nv > types.H_ONE_TILE_MAX
  alloc_sparse_tiles = alloc_h and nv > _SPARSE_BLOCK_CHOLESKY_DIM and not m.M_tile_full
  alloc_mgrad = m.opt.solver == types.SolverType.CG or use_pressure
  elliptic_incremental = _incremental_elliptic(m)
  alloc_incremental = alloc_h and (m.opt.cone != types.ConeType.ELLIPTIC or elliptic_incremental) and not _has_capstan(m)
  alloc_cone_rows = alloc_h and m.opt.cone == types.ConeType.ELLIPTIC and not m.is_sparse
  alloc_solve_ld_scratch = (
    alloc_mgrad and d.qLD.shape[1] > m.qLD_block_total and bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  )
  has_passive = _has_passive(m)
  alloc_tw_diag = (
    m.opt.integrator == types.IntegratorType.DISCRETE
    and alloc_mgrad
    and (m.nefmdof > 0 or (m.nflexrodedge > 0 and has_passive))
  )
  alloc_tree_blk = alloc_tw_diag and m.nefm_tree_blk > 0

  h = wp.empty((nworld, nv_pad, nv_pad), dtype=float) if alloc_h else wp.empty((nworld, 0, 0), dtype=float)
  if alloc_hfactor:
    # Non-incremental Newton rebuilds the upper triangle of h every iteration,
    # and blocked Cholesky loads each upper-triangular tile before storing U.
    if inplace_cholesky and not alloc_incremental:
      if not alloc_sparse_tiles and nv_pad <= nv:
        raise ValueError(f"inplace_cholesky requires an augmented padding column (nv={nv}, nv_pad={nv_pad})")
      hfactor = h
    else:
      hfactor = wp.empty((nworld, nv_pad, nv_pad), dtype=float)
    ntiles = nv_pad // m.M_tile_size
    nwords = (ntiles + 63) // 64
    structural = alloc_sparse_tiles and _is_structural_h_tiles(m)
    alloc_multi_block = alloc_sparse_tiles and _use_multiblock_cholesky(m, d)
    h_tile_nz = wp.empty((nworld, ntiles, ntiles), dtype=int) if alloc_sparse_tiles and not structural else None
    h_row_mask = wp.empty((nworld, ntiles, nwords), dtype=wp.uint64) if alloc_sparse_tiles else None
    h_col_mask = wp.empty((nworld, ntiles, nwords), dtype=wp.uint64) if alloc_sparse_tiles else None
    h_col_list = wp.empty((nworld, ntiles, ntiles), dtype=int) if alloc_multi_block else None
    h_col_cnt = wp.empty((nworld, ntiles), dtype=int) if alloc_multi_block else None
    h_tile_is_diag = wp.empty((nworld, ntiles), dtype=int) if alloc_sparse_tiles else None
    h_rhs_work = wp.empty((nworld, nv_pad, 1), dtype=float) if alloc_sparse_tiles else None
  else:
    hfactor = wp.empty((nworld, 0, 0), dtype=float)
    h_tile_nz = None
    h_row_mask = None
    h_col_mask = None
    h_col_list = None
    h_col_cnt = None
    h_tile_is_diag = None
    h_rhs_work = None

  alloc_cap_ls = _has_capstan(m)
  alloc_cap_h = alloc_h and alloc_cap_ls
  ncap = m.ncapblock if alloc_cap_ls else 0

  return SolverContext(
    Jaref=wp.empty((nworld, njmax), dtype=float),
    search_dot=wp.empty((nworld,), dtype=float),
    done=wp.empty((nworld,), dtype=bool),
    grad=wp.zeros((nworld, nv_pad), dtype=float),
    grad_dot=wp.empty((nworld,), dtype=float),
    newton_decrement=wp.empty((nworld,), dtype=float),
    Mgrad=wp.empty((nworld, nv_pad), dtype=float) if alloc_mgrad else wp.empty((nworld, 0), dtype=float),
    search=wp.empty((nworld, nv), dtype=float),
    mv=wp.empty((nworld, nv), dtype=float),
    jv=wp.empty((nworld, njmax), dtype=float),
    quad=wp.empty((nworld, njmax), dtype=wp.vec3),
    alpha=wp.empty((nworld,), dtype=float),
    grad_scale=wp.empty((nworld,), dtype=float),
    improvement=wp.empty((nworld,), dtype=float),
    ls_exhausted=wp.empty((nworld,), dtype=bool),
    search_unchanged=wp.empty((nworld,), dtype=bool),
    prev_grad=wp.empty((nworld, nv), dtype=float) if alloc_mgrad else wp.empty((nworld, 0), dtype=float),
    prev_Mgrad=wp.empty((nworld, nv), dtype=float) if alloc_mgrad else wp.empty((nworld, 0), dtype=float),
    h=h,
    hfactor=hfactor,
    # an elliptic contact has three rows or more
    cone_ids=wp.empty((nworld, njmax // 3), dtype=int) if elliptic_incremental else None,
    quad_changed_ids=wp.empty((nworld, njmax), dtype=int) if alloc_incremental else wp.empty((nworld, 0), dtype=int),
    quad_changed_count=wp.empty((nworld,), dtype=int) if alloc_incremental else wp.empty((0,), dtype=int),
    state_changed_count=wp.empty((nworld,), dtype=int) if alloc_incremental else wp.empty((0,), dtype=int),
    solve_ld_scratch=wp.empty((nworld, nv_pad), dtype=float) if alloc_solve_ld_scratch else None,
    tw_diag=wp.empty((nworld, nv), dtype=float) if alloc_tw_diag else None,
    tree_blk_val=wp.empty((nworld, m.nefm_tree_val), dtype=float) if alloc_tree_blk else None,
    tree_blk_active=wp.empty((nworld, m.nefm_tree_blk), dtype=bool) if alloc_tree_blk else None,
    h_tile_nz=h_tile_nz,
    h_row_mask=h_row_mask,
    h_col_mask=h_col_mask,
    h_col_list=h_col_list,
    h_col_cnt=h_col_cnt,
    h_tile_is_diag=h_tile_is_diag,
    h_rhs_work=h_rhs_work,
    inertia_scale=wp.empty((nworld,), dtype=float),
    cone_coef=wp.empty((nworld, njmax), dtype=types.vec6) if alloc_cone_rows else None,
    # tile-loaded in whole chunks, like efc.D
    cone_weight=wp.empty((nworld, d.njmax_pad), dtype=float) if alloc_cone_rows else None,
    cone_base=wp.empty((nworld, njmax), dtype=int) if alloc_cone_rows else None,
    nsolving=wp.empty((1,), dtype=int),
    qfrc_smooth_eff=wp.zeros((nworld, nv_pad), dtype=float) if m.opt.integrator == types.IntegratorType.DISCRETE else None,
    flex_scratch=(
      derivative.eff_mul_m_scratch(m, d)
      if (m.opt.integrator == types.IntegratorType.DISCRETE and m.nflex > 0 and m.nflexvert > 0)
      else None
    ),
    sph_state=(
      sph_state
      if sph_state is not None
      else (
        sph.sph_alloc_state(m, d)
        if (m.opt.integrator == types.IntegratorType.DISCRETE or use_pressure)
        else None
      )
    ),
    pressure=sph.alloc_pressure_context(m, d) if use_pressure else None,
    cap_H=wp.empty((nworld, m.ncapblock, 8, 8), dtype=float) if alloc_cap_h else None,
    cap_sigma=wp.zeros((nworld, ncap), dtype=int) if alloc_cap_ls else None,
    cap_tab_n=wp.zeros((nworld, ncap), dtype=int) if alloc_cap_ls else None,
    cap_tab_a=wp.empty((nworld, ncap, capstan.MAX_CAP_PIECES + 1), dtype=float) if alloc_cap_ls else None,
    cap_tab_q=wp.empty((nworld, ncap, capstan.MAX_CAP_PIECES), dtype=wp.vec3) if alloc_cap_ls else None,
    cap_tab_sig=wp.empty((nworld, ncap, capstan.MAX_CAP_PIECES), dtype=int) if alloc_cap_ls else None,
    cap_ls_alpha=wp.empty((nworld, 3), dtype=float) if alloc_cap_ls else None,
    cap_ls_pts=wp.empty((nworld, 3, ncap), dtype=wp.vec3) if alloc_cap_ls else None,
    cap_ls_done=wp.empty((nworld,), dtype=bool) if alloc_cap_ls else None,
    cap_ls_converged=wp.empty((nworld,), dtype=bool) if alloc_cap_ls else None,
    cap_ls_nsolving=wp.empty((1,), dtype=int) if alloc_cap_ls else None,
    cap_ls_iter=wp.empty((nworld,), dtype=int) if alloc_cap_ls else None,
    cap_ls_quad_gauss=wp.empty((nworld,), dtype=wp.vec3) if alloc_cap_ls else None,
    cap_ls_p0_delta=wp.empty((nworld,), dtype=wp.vec3) if alloc_cap_ls else None,
    cap_ls_lo=wp.empty((nworld,), dtype=wp.vec3) if alloc_cap_ls else None,
    cap_ls_hi=wp.empty((nworld,), dtype=wp.vec3) if alloc_cap_ls else None,
    cap_ls_bracket_alpha=wp.empty((nworld, 2), dtype=float) if alloc_cap_ls else None,
    cap_ls_gtol=wp.empty((nworld,), dtype=float) if alloc_cap_ls else None,
  )


@wp.kernel
def _add_qfrc_smooth_eff(
  # Model:
  opt_enableflags: int,
  dof_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  qfrc_smooth_in: wp.array2d[float],
  efm_c_in: wp.array2d[float],
  efm_ca_in: wp.array2d[float],
  # Out:
  qfrc_smooth_eff_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if (opt_enableflags & types.EnableBit.SLEEP) and tree_awake_in[worldid, dof_treeid[dofid]] == 0:
    qfrc_smooth_eff_out[worldid, dofid] = 0.0
    return
  qfrc_smooth_eff_out[worldid, dofid] = qfrc_smooth_in[worldid, dofid] + efm_c_in[worldid, dofid] + efm_ca_in[worldid, dofid]


@wp.func
def _diag_adr(rowadr: int, rownnz: int) -> int:
  return rowadr + rownnz - 1


@cache_kernel
def _inertia_scale(enable_sleep: bool = False):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # Out:
    inertia_scale_out: wp.array[float],
  ):
    """Inverse trace of M (enable_sleep: of its awake DOFs), which scales the termination."""
    worldid = wp.tid()
    trace = float(0.0)
    for i in range(nv):
      if wp.static(enable_sleep):
        if tree_awake_in[worldid, dof_treeid[i]] == 0:
          continue
      trace += M_in[worldid, M_rowadr[i] + M_rownnz[i] - 1]
    inertia_scale_out[worldid] = 1.0 / wp.max(types.MJ_MINVAL, trace)

  return kernel


@wp.kernel(module="unique", enable_backward=False)
def _inertia_scale_tiled(
  # Model:
  nv: int,
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  # Data in:
  M_in: wp.array2d[float],
  # Out:
  inertia_scale_out: wp.array[float],
):
  worldid, lane = wp.tid()
  trace = float(0.0)
  for start in range(0, nv, smooth.WORLD_SUM_CHUNK):
    rowadr = wp.tile_load(M_rowadr, shape=(smooth.WORLD_SUM_CHUNK,), offset=(start,))
    rownnz = wp.tile_load(M_rownnz, shape=(smooth.WORLD_SUM_CHUNK,), offset=(start,))
    diag = wp.tile_load_indexed(
      M_in[worldid], wp.tile_map(_diag_adr, rowadr, rownnz), shape=(smooth.WORLD_SUM_CHUNK,), storage="shared"
    )
    if lane == 0:
      for i in range(wp.min(smooth.WORLD_SUM_CHUNK, nv - start)):
        trace += diag[i]
  if lane == 0:
    inertia_scale_out[worldid] = 1.0 / wp.max(types.MJ_MINVAL, trace)


def launch_inertia_scale(
  m: types.Model, M: wp.array2d[float], inertia_scale: wp.array[float], tree_awake: Optional[wp.array] = None
):
  """tree_awake: the trace of the awake DOFs only (a solve that holds the sleeping ones)."""
  if tree_awake is None and m.nv > smooth.WORLD_SUM_BLOCK:
    wp.launch_tiled(
      _inertia_scale_tiled,
      dim=M.shape[0],
      inputs=[m.nv, m.M_rownnz, m.M_rowadr, M],
      outputs=[inertia_scale],
      block_dim=smooth.WORLD_SUM_BLOCK,
    )
  else:
    wp.launch(
      _inertia_scale(tree_awake is not None),
      dim=M.shape[0],
      inputs=[m.nv, m.dof_treeid, m.M_rownnz, m.M_rowadr, M, tree_awake],
      outputs=[inertia_scale],
    )


@wp.func
def _in_bracket(x: wp.vec3, y: wp.vec3) -> bool:
  return (x[1] < y[1] and y[1] < 0.0) or (x[1] > y[1] and y[1] > 0.0)


@wp.func
def _eval_pt_direct_alpha_zero(jaref: float, jv: float, d: float) -> wp.vec3:
  """Eval quadratic constraint at alpha=0."""
  jvD = jv * d
  return wp.vec3(0.5 * d * jaref * jaref, jvD * jaref, jv * jvD)


@wp.func
def _eval_pt_direct(jaref: float, jv: float, d: float, alpha: float) -> wp.vec3:
  """Eval quadratic constraint."""
  x = jaref + alpha * jv
  jvD = jv * d
  return wp.vec3(0.5 * d * x * x, jvD * x, jv * jvD)


@wp.func
def _eval_pt_direct_cost_alpha_zero(jaref: float, d: float) -> float:
  return 0.5 * d * jaref * jaref


@wp.func
def _eval_pt_direct_shifted(jaref: float, jv: float, d: float, alpha: float, offset: float) -> wp.vec3:
  """Eval quadratic constraint shifted by alpha=0, plus a constant cost offset."""
  jvD = jv * d
  hessian = jv * jvD
  alpha_h = alpha * hessian
  return wp.vec3(alpha * (jvD * jaref + 0.5 * alpha_h) + offset, jvD * jaref + alpha_h, hessian)


@wp.func
def _eval_pt_direct_3alphas(
  jaref: float, jv: float, d: float, lo_alpha: float, hi_alpha: float, mid_alpha: float
) -> tuple[wp.vec3, wp.vec3, wp.vec3]:
  """Eval quadratic constraint for 3 alphas."""
  x_lo = jaref + lo_alpha * jv
  x_hi = jaref + hi_alpha * jv
  x_mid = jaref + mid_alpha * jv
  jvD = jv * d
  hessian = jv * jvD
  half_d = 0.5 * d
  return (
    wp.vec3(half_d * x_lo * x_lo, jvD * x_lo, hessian),
    wp.vec3(half_d * x_hi * x_hi, jvD * x_hi, hessian),
    wp.vec3(half_d * x_mid * x_mid, jvD * x_mid, hessian),
  )


@wp.func
def _eval_pt_direct_shifted_3alphas(
  jaref: float, jv: float, d: float, lo_alpha: float, hi_alpha: float, mid_alpha: float, offset: float
) -> tuple[wp.vec3, wp.vec3, wp.vec3]:
  """Eval shifted quadratic constraint for 3 alphas, plus a constant cost offset."""
  jvD = jv * d
  grad0 = jvD * jaref
  hessian = jv * jvD
  lo_ah = lo_alpha * hessian
  hi_ah = hi_alpha * hessian
  mid_ah = mid_alpha * hessian
  return (
    wp.vec3(lo_alpha * (grad0 + 0.5 * lo_ah) + offset, grad0 + lo_ah, hessian),
    wp.vec3(hi_alpha * (grad0 + 0.5 * hi_ah) + offset, grad0 + hi_ah, hessian),
    wp.vec3(mid_alpha * (grad0 + 0.5 * mid_ah) + offset, grad0 + mid_ah, hessian),
  )


@wp.func
def _vec4(pt: wp.vec3, w: float) -> wp.vec4:
  return wp.vec4(pt[0], pt[1], pt[2], w)


@wp.func
def _eval_cost(quad: wp.vec3, alpha: float) -> float:
  return alpha * alpha * quad[2] + alpha * quad[1] + quad[0]


@wp.func
def _eval_pt(quad: wp.vec3, alpha: float) -> wp.vec3:
  """Eval quad polynomial at alpha, return (cost, grad, hessian)."""
  aq2 = alpha * quad[2]
  return wp.vec3(
    alpha * aq2 + alpha * quad[1] + quad[0],
    2.0 * aq2 + quad[1],
    2.0 * quad[2],
  )


@wp.func
def _eval_pt_3alphas(quad: wp.vec3, lo_alpha: float, hi_alpha: float, mid_alpha: float) -> tuple[wp.vec3, wp.vec3, wp.vec3]:
  """Eval quad polynomial for 3 alphas."""
  q0, q1, q2 = quad[0], quad[1], quad[2]
  hessian = 2.0 * q2
  lo_aq2 = lo_alpha * q2
  hi_aq2 = hi_alpha * q2
  mid_aq2 = mid_alpha * q2
  return (
    wp.vec3(lo_alpha * lo_aq2 + lo_alpha * q1 + q0, 2.0 * lo_aq2 + q1, hessian),
    wp.vec3(hi_alpha * hi_aq2 + hi_alpha * q1 + q0, 2.0 * hi_aq2 + q1, hessian),
    wp.vec3(mid_alpha * mid_aq2 + mid_alpha * q1 + q0, 2.0 * mid_aq2 + q1, hessian),
  )


@wp.func
def _eval_frictionloss_alpha_zero(jaref: float, jv: float, f: float, rf: float, d: float) -> wp.vec3:
  """Eval frictionloss at alpha=0 and return (cost, grad, hessian)."""
  if (-rf < jaref) and (jaref < rf):
    jvD = jv * d
    return wp.vec3(0.5 * d * jaref * jaref, jvD * jaref, jv * jvD)
  elif jaref <= -rf:
    return wp.vec3(f * (-0.5 * rf - jaref), -f * jv, 0.0)
  else:
    return wp.vec3(f * (-0.5 * rf + jaref), f * jv, 0.0)


@wp.func
def _eval_frictionloss_cost_diff(start: float, dx: float, f: float, rf: float, d: float) -> float:
  """Eval shifted frictionloss cost(start + dx) - cost(start) without float32 cancellation."""
  x = start + dx
  if (-rf < start) and (start < rf) and (-rf < x) and (x < rf):
    return 0.5 * d * dx * (x + start)
  if start <= -rf and x <= -rf:
    return -f * dx
  if start >= rf and x >= rf:
    return f * dx
  # Cross-zone transitions use the exact quadratic-to-linear boundary gap at +/-rf.
  if (-rf < start) and (start < rf):
    gap = wp.where(x >= rf, rf - start, rf + start)
    return wp.where(x >= rf, f * dx, -f * dx) - 0.5 * d * gap * gap
  if (-rf < x) and (x < rf):
    abs_x = wp.abs(x)
    if x * start >= 0.0:
      gap = rf - abs_x
      return wp.where(start >= rf, f * dx, -f * dx) + 0.5 * d * gap * gap
    return -(f * (wp.abs(start) - rf) + 0.5 * d * (rf - abs_x) * (rf + abs_x))
  return wp.where(x >= rf, f, -f) * (x + start)


@wp.func
def _eval_frictionloss_shifted_one(
  # In:
  start: float,
  dx: float,
  f: float,
  rf: float,
  d: float,
  jvD: float,
  hessian: float,
  f_jv: float,
) -> wp.vec3:
  """Eval shifted frictionloss with precomputed shared values."""
  x = start + dx
  cost = _eval_frictionloss_cost_diff(start, dx, f, rf, d)
  if (-rf < x) and (x < rf):
    return wp.vec3(cost, jvD * x, hessian)
  elif x <= -rf:
    return wp.vec3(cost, -f_jv, 0.0)
  else:
    return wp.vec3(cost, f_jv, 0.0)


@wp.func
def _eval_frictionloss_shifted(jaref: float, jv: float, f: float, rf: float, d: float, alpha: float) -> wp.vec3:
  """Eval frictionloss shifted by alpha=0."""
  jvD = jv * d
  return _eval_frictionloss_shifted_one(jaref, alpha * jv, f, rf, d, jvD, jv * jvD, f * jv)


@wp.func
def _eval_frictionloss_shifted_3alphas(
  # In:
  jaref: float,
  jv: float,
  f: float,
  rf: float,
  d: float,
  lo_alpha: float,
  hi_alpha: float,
  mid_alpha: float,
) -> tuple[wp.vec3, wp.vec3, wp.vec3]:
  """Eval shifted frictionloss for 3 alphas with shared precomputation."""
  jvD = jv * d
  hessian = jv * jvD
  f_jv = f * jv
  return (
    _eval_frictionloss_shifted_one(jaref, lo_alpha * jv, f, rf, d, jvD, hessian, f_jv),
    _eval_frictionloss_shifted_one(jaref, hi_alpha * jv, f, rf, d, jvD, hessian, f_jv),
    _eval_frictionloss_shifted_one(jaref, mid_alpha * jv, f, rf, d, jvD, hessian, f_jv),
  )


@wp.func
def _eval_elliptic_reference(
  # In:
  mu: float,
  quad: wp.vec3,
  quad1: wp.vec3,
  quad2: wp.vec3,
) -> tuple[float, float, float, int]:
  u0 = quad1[0]
  u_perp_sq = quad1[2]
  u_par = quad2[0]
  dm = quad2[2]
  uu = u_par * u_par + u_perp_sq

  if uu <= 0.0:
    if u0 < 0.0:
      return quad[0], 0.0, 0.0, int(types.ConstraintState.QUADRATIC)
    return 0.0, 0.0, 0.0, int(types.ConstraintState.SATISFIED)

  T0 = wp.sqrt(uu)
  if u0 >= mu * T0:
    return 0.0, T0, 0.0, int(types.ConstraintState.SATISFIED)
  if mu * u0 + T0 <= 0.0:
    return quad[0], T0, 0.0, int(types.ConstraintState.QUADRATIC)

  r0 = u0 - mu * T0
  return 0.5 * dm * r0 * r0, T0, r0, int(types.ConstraintState.CONE)


@wp.func
def _eval_elliptic_alpha_zero(mu: float, quad: wp.vec3, quad1: wp.vec3, quad2: wp.vec3) -> wp.vec3:
  cost0, T0, r0, state0 = _eval_elliptic_reference(mu, quad, quad1, quad2)
  if state0 == int(types.ConstraintState.QUADRATIC):
    return _eval_pt(quad, 0.0)
  if state0 == int(types.ConstraintState.CONE):
    u_perp_sq = quad1[2]
    u_par = quad2[0]
    v_norm = quad2[1]
    dm = quad2[2]
    T0_inv = 1.0 / T0
    T1 = u_par * v_norm * T0_inv
    T2 = (u_perp_sq / (T0 * T0)) * (v_norm * v_norm * T0_inv)
    r1 = quad1[1] - mu * T1
    return wp.vec3(cost0, dm * r0 * r1, dm * (r1 * r1 - mu * r0 * T2))
  return wp.vec3(0.0)


@wp.func
def _eval_elliptic_quadratic_cone_gap(mu: float, N: float, T: float, dm: float) -> float:
  """Return quadratic cost minus cone cost at the same point."""
  boundary = mu * N + T
  return 0.5 * dm * boundary * boundary


@wp.func
def _eval_elliptic_quadratic_shifted(
  # In:
  mu: float,
  quad: wp.vec3,
  alpha: float,
  N: float,
  Tsqr: float,
  u0: float,
  T0: float,
  dm: float,
  state0: int,
) -> wp.vec3:
  aq2 = alpha * quad[2]
  cost = alpha * (aq2 + quad[1])
  if state0 == int(types.ConstraintState.CONE):
    cost += _eval_elliptic_quadratic_cone_gap(mu, u0, T0, dm)
  elif state0 == int(types.ConstraintState.SATISFIED):
    cost = 0.5 * dm * (1.0 + mu * mu) * (N * N + wp.max(Tsqr, 0.0))
  return wp.vec3(cost, 2.0 * aq2 + quad[1], 2.0 * quad[2])


@wp.func
def _eval_elliptic_shifted(
  # In:
  mu: float,
  quad: wp.vec3,
  quad1: wp.vec3,
  quad2: wp.vec3,
  alpha: float,
  cost0: float,
  T0: float,
  r0: float,
  state0: int,
) -> wp.vec3:
  u0 = quad1[0]
  v0 = quad1[1]
  u_perp_sq = quad1[2]
  u_par = quad2[0]
  v_norm = quad2[1]
  dm = quad2[2]

  N = u0 + alpha * v0
  w_par = u_par + alpha * v_norm
  Tsqr = w_par * w_par + u_perp_sq

  if Tsqr <= 0.0:
    if N < 0.0:
      return _eval_elliptic_quadratic_shifted(mu, quad, alpha, N, Tsqr, u0, T0, dm, state0)
  else:
    T = wp.sqrt(Tsqr)
    if N >= mu * T:
      pass
    elif mu * N + T <= 0.0:
      return _eval_elliptic_quadratic_shifted(mu, quad, alpha, N, Tsqr, u0, T0, dm, state0)
    else:
      T_inv = 1.0 / T
      T1 = w_par * v_norm * T_inv
      T2 = (u_perp_sq / Tsqr) * (v_norm * v_norm * T_inv)
      r = N - mu * T
      r1 = v0 - mu * T1

      if state0 == int(types.ConstraintState.CONE):
        # Rationalize T - T0 before forming the small cone residual change.
        Tsqr_delta = alpha * v_norm * (u_par + w_par)
        T_delta = Tsqr_delta / (T + T0)
        r_delta = alpha * v0 - mu * T_delta
        cost = 0.5 * dm * r_delta * (2.0 * r0 + r_delta)
      elif state0 == int(types.ConstraintState.QUADRATIC):
        aq2 = alpha * quad[2]
        cost = alpha * (aq2 + quad[1]) - _eval_elliptic_quadratic_cone_gap(mu, N, T, dm)
      else:
        cost = 0.5 * dm * r * r

      return wp.vec3(
        cost,
        dm * r * r1,
        dm * (r1 * r1 + r * (-mu * T2)),
      )

  return wp.vec3(-cost0, 0.0, 0.0)


@wp.func
def eval_elliptic_middle(
  # In:
  N: float,
  T: float,
  D0: float,
  mu: float,
  ufrictionj: float,
  is_normal: bool,
) -> wp.vec2:
  """Computes the elliptic-cone middle-zone (force, cost) for one row (cost 0 on tangent rows)."""
  dm = math.safe_div(D0, mu * mu * (1.0 + mu * mu))
  nmt = N - mu * T
  force_normal = -dm * nmt * mu
  if is_normal:
    return wp.vec2(force_normal, 0.5 * dm * nmt * nmt)
  return wp.vec2(-math.safe_div(force_normal, T) * ufrictionj, 0.0)


@wp.func
def _eval_constraint(
  # In:
  is_equality: bool,
  is_friction: bool,
  is_elliptic: bool,
  jaref: float,
  D: float,
  frictionloss: float,
  efcid: int,
  efcid0: int,
  jaref0: float,
  D0: float,
  mu: float,
  ufrictionj: float,
  TT: float,
) -> wp.vec3:
  if is_equality:
    force = -D * jaref
    cost = 0.5 * D * jaref * jaref
    return wp.vec3(force, float(types.ConstraintState.QUADRATIC.value), cost)

  if is_friction:
    rf = math.safe_div(frictionloss, D)
    if jaref <= -rf:
      return wp.vec3(frictionloss, float(types.ConstraintState.LINEARNEG.value), -frictionloss * (0.5 * rf + jaref))
    elif jaref >= rf:
      return wp.vec3(-frictionloss, float(types.ConstraintState.LINEARPOS.value), -frictionloss * (0.5 * rf - jaref))
    else:
      return wp.vec3(-D * jaref, float(types.ConstraintState.QUADRATIC.value), 0.5 * D * jaref * jaref)

  if is_elliptic:
    N = jaref0 * mu
    if TT <= 0.0:
      T = 0.0
    else:
      T = wp.sqrt(TT)

    # Top zone
    if (N >= mu * T) or ((T <= 0.0) and (N >= 0.0)):
      return wp.vec3(0.0, float(types.ConstraintState.SATISFIED.value), 0.0)
    # Bottom zone
    elif (mu * N + T <= 0.0) or ((T <= 0.0) and (N < 0.0)):
      return wp.vec3(-D * jaref, float(types.ConstraintState.QUADRATIC.value), 0.5 * D * jaref * jaref)
    # Middle zone
    else:
      is_normal = efcid == efcid0
      fc = eval_elliptic_middle(N, T, D0, mu, ufrictionj, is_normal)
      return wp.vec3(fc[0], float(types.ConstraintState.CONE.value), fc[1])

  if jaref >= 0.0:
    return wp.vec3(0.0, float(types.ConstraintState.SATISFIED.value), 0.0)
  else:
    return wp.vec3(-D * jaref, float(types.ConstraintState.QUADRATIC.value), 0.5 * D * jaref * jaref)


# kernel_analyzer: off
@wp.func
def _compute_efc_eval_pt_pyramidal(
  efcid: int,
  alpha: float,
  ne: int,
  nf: int,
  # Per-row data:
  efc_D: float,
  efc_frictionloss: wp.array[float],
  ctx_Jaref: float,
  ctx_jv: float,
) -> wp.vec4:
  """Compute shifted cost, gradient, and hessian for pyramidal cones.

  Returns (cost(alpha) - cost(0), grad(alpha), hessian(alpha), cost(0)) summed across the row.
  """
  # Limit/other constraint
  if efcid >= ne + nf:
    x = ctx_Jaref + alpha * ctx_jv
    quad0 = _eval_pt_direct_cost_alpha_zero(ctx_Jaref, efc_D)
    cost0 = wp.where(ctx_Jaref < 0.0, quad0, 0.0)
    # _eval_pt_direct_shifted returns quad(alpha) - quad(0); add back quad(0) when the
    # constraint was inactive at alpha=0 (i.e. cost(0) = 0) so we get quad(alpha) - 0.
    offset = quad0 - cost0
    if x < 0.0:
      return _vec4(_eval_pt_direct_shifted(ctx_Jaref, ctx_jv, efc_D, alpha, offset), cost0)
    return wp.vec4(-cost0, 0.0, 0.0, cost0)

  # Friction constraint - needs quad for frictionloss computation
  if efcid >= ne:
    f = efc_frictionloss[efcid]
    rf = math.safe_div(f, efc_D)
    return _vec4(
      _eval_frictionloss_shifted(ctx_Jaref, ctx_jv, f, rf, efc_D, alpha),
      _eval_frictionloss_alpha_zero(ctx_Jaref, ctx_jv, f, rf, efc_D)[0],
    )

  # Equality constraint
  return _vec4(_eval_pt_direct_shifted(ctx_Jaref, ctx_jv, efc_D, alpha, 0.0), _eval_pt_direct_cost_alpha_zero(ctx_Jaref, efc_D))


@wp.func
def elliptic_mu_scale(D0: float, D1: float) -> float:
  """Regularized cone scale sqrt(R1/R0) from the normal and first friction rows."""
  return wp.sqrt(math.safe_div(D0, D1))


@wp.func
def efc_row_cost(efc_type: int, D: float, fl: float, jar: float) -> float:
  """Primal cost contribution of a non-elliptic EFC row."""
  if efc_type == int(types.ConstraintType.EQUALITY):
    return 0.5 * D * jar * jar
  if efc_type == int(types.ConstraintType.FRICTION_DOF) or efc_type == int(types.ConstraintType.FRICTION_TENDON):
    fl_over_D = math.safe_div(fl, D)
    if jar <= -fl_over_D:
      return fl * (-0.5 * fl_over_D - jar)
    if jar >= fl_over_D:
      return fl * (-0.5 * fl_over_D + jar)
    return 0.5 * D * jar * jar
  return 0.5 * D * jar * jar if jar < 0.0 else 0.0


@wp.func
def elliptic_cone_cost(jar0: float, D0: float, mu: float, TT: float, quad_tan: float) -> float:
  """Primal cost contribution of an elliptic friction cone contact."""
  N = jar0 * mu
  T = wp.sqrt(TT) if TT > 0.0 else 0.0
  if N >= mu * T or (T <= 0.0 and N >= 0.0):
    return 0.0
  if mu * N + T <= 0.0 or (T <= 0.0 and N < 0.0):
    return 0.5 * D0 * jar0 * jar0 + quad_tan
  Dm = math.safe_div(D0, mu * mu * (1.0 + mu * mu))
  NmT = N - mu * T
  return 0.5 * Dm * NmT * NmT


@wp.func
def _compute_efc_eval_pt_elliptic(
  efcid: int,
  alpha: float,
  ne: int,
  nf: int,
  impratio_invsqrt: float,
  # Per-row data (arrays for deferred load):
  efc_type: int,
  efc_D_in: wp.array[float],
  efc_frictionloss: wp.array[float],
  ctx_Jaref: float,
  ctx_jv: float,
  ctx_quad: wp.vec3,
  # Contact data (for elliptic):
  contact_friction: types.vec5,
  efc_address0: int,
  quad1: wp.vec3,
  quad2: wp.vec3,
) -> wp.vec4:
  """Compute shifted cost, gradient, and hessian for elliptic cones.

  Returns (cost(alpha) - cost(0), grad(alpha), hessian(alpha), cost(0)) summed across the row.
  """
  # Contact/limit/other constraints
  if efcid >= ne + nf:
    if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
      if efcid != efc_address0:  # Not primary row
        return wp.vec4(0.0)
      mu = contact_friction[0] * impratio_invsqrt
      cost0, T0, r0, state0 = _eval_elliptic_reference(mu, ctx_quad, quad1, quad2)
      return _vec4(_eval_elliptic_shifted(mu, ctx_quad, quad1, quad2, alpha, cost0, T0, r0, state0), cost0)

    # Limit/other constraint — direct eval (no quad read)
    x = ctx_Jaref + alpha * ctx_jv
    efc_D = efc_D_in[efcid]
    quad0 = _eval_pt_direct_cost_alpha_zero(ctx_Jaref, efc_D)
    cost0 = wp.where(ctx_Jaref < 0.0, quad0, 0.0)
    # See _compute_efc_eval_pt_pyramidal for the offset rationale.
    offset = quad0 - cost0
    if x < 0.0:
      return _vec4(_eval_pt_direct_shifted(ctx_Jaref, ctx_jv, efc_D, alpha, offset), cost0)
    return wp.vec4(-cost0, 0.0, 0.0, cost0)

  # Friction constraint - load D and frictionloss only here
  if efcid >= ne:
    efc_D = efc_D_in[efcid]
    f = efc_frictionloss[efcid]
    rf = math.safe_div(f, efc_D)
    return _vec4(
      _eval_frictionloss_shifted(ctx_Jaref, ctx_jv, f, rf, efc_D, alpha),
      _eval_frictionloss_alpha_zero(ctx_Jaref, ctx_jv, f, rf, efc_D)[0],
    )

  # Equality constraint — direct eval (no quad read)
  efc_D = efc_D_in[efcid]
  return _vec4(_eval_pt_direct_shifted(ctx_Jaref, ctx_jv, efc_D, alpha, 0.0), _eval_pt_direct_cost_alpha_zero(ctx_Jaref, efc_D))


@wp.func
def _compute_efc_eval_pt_alpha_zero_pyramidal(
  efcid: int,
  ne: int,
  nf: int,
  # Per-row data:
  efc_D: float,
  efc_frictionloss: wp.array[float],
  ctx_Jaref: float,
  ctx_jv: float,
) -> wp.vec3:
  """Optimized version for alpha=0.0, pyramidal cones."""
  # Limit/other constraint
  if efcid >= ne + nf:
    if ctx_Jaref < 0.0:
      return _eval_pt_direct_alpha_zero(ctx_Jaref, ctx_jv, efc_D)
    return wp.vec3(0.0)

  # Friction constraint - needs quad for frictionloss computation
  if efcid >= ne:
    f = efc_frictionloss[efcid]
    rf = math.safe_div(f, efc_D)
    return _eval_frictionloss_alpha_zero(ctx_Jaref, ctx_jv, f, rf, efc_D)

  # Equality constraint
  return _eval_pt_direct_alpha_zero(ctx_Jaref, ctx_jv, efc_D)


@wp.func
def _compute_efc_eval_pt_alpha_zero_elliptic(
  efcid: int,
  ne: int,
  nf: int,
  impratio_invsqrt: float,
  # Per-row data (arrays for deferred load):
  efc_type: int,
  efc_D_in: wp.array[float],
  efc_frictionloss: wp.array[float],
  ctx_Jaref: float,
  ctx_jv: float,
  ctx_quad: wp.vec3,
  # Contact data (for elliptic):
  contact_friction: types.vec5,
  efc_address0: int,
  quad1: wp.vec3,
  quad2: wp.vec3,
) -> wp.vec3:
  """Optimized version for alpha=0.0, elliptic cones."""
  # Contact/limit/other constraints
  if efcid >= ne + nf:
    if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
      if efcid != efc_address0:  # Not primary row
        return wp.vec3(0.0)
      mu = contact_friction[0] * impratio_invsqrt
      return _eval_elliptic_alpha_zero(mu, ctx_quad, quad1, quad2)

    # Limit/other constraint — direct eval (no quad read)
    if ctx_Jaref < 0.0:
      return _eval_pt_direct_alpha_zero(ctx_Jaref, ctx_jv, efc_D_in[efcid])
    return wp.vec3(0.0)

  # Friction constraint - load D and frictionloss only here
  if efcid >= ne:
    efc_D = efc_D_in[efcid]
    f = efc_frictionloss[efcid]
    rf = math.safe_div(f, efc_D)
    return _eval_frictionloss_alpha_zero(ctx_Jaref, ctx_jv, f, rf, efc_D)

  # Equality constraint — direct eval (no quad read)
  return _eval_pt_direct_alpha_zero(ctx_Jaref, ctx_jv, efc_D_in[efcid])


@wp.func
def _compute_efc_eval_pt_3alphas_pyramidal(
  efcid: int,
  lo_alpha: float,
  hi_alpha: float,
  mid_alpha: float,
  ne: int,
  nf: int,
  # Per-row data:
  efc_D: float,
  efc_frictionloss: wp.array[float],
  ctx_Jaref: float,
  ctx_jv: float,
) -> tuple[wp.vec3, wp.vec3, wp.vec3]:
  """Compute shifted cost, gradient, and hessian for 3 alphas, pyramidal cones.

  Returns a tuple of 3 vec3s for (lo_alpha, hi_alpha, mid_alpha).
  Constraint types checked in order: limit/other -> friction -> equality.
  """
  # Limit/other constraints: active only when x < 0
  if efcid >= ne + nf:
    x_lo = ctx_Jaref + lo_alpha * ctx_jv
    x_hi = ctx_Jaref + hi_alpha * ctx_jv
    x_mid = ctx_Jaref + mid_alpha * ctx_jv
    quad0 = _eval_pt_direct_cost_alpha_zero(ctx_Jaref, efc_D)
    cost0 = wp.where(ctx_Jaref < 0.0, quad0, 0.0)
    # See _compute_efc_eval_pt_pyramidal for the offset rationale.
    offset = quad0 - cost0
    pt_lo, pt_hi, pt_mid = _eval_pt_direct_shifted_3alphas(ctx_Jaref, ctx_jv, efc_D, lo_alpha, hi_alpha, mid_alpha, offset)
    inactive = wp.vec3(-cost0, 0.0, 0.0)
    return (
      wp.where(x_lo < 0.0, pt_lo, inactive),
      wp.where(x_hi < 0.0, pt_hi, inactive),
      wp.where(x_mid < 0.0, pt_mid, inactive),
    )

  # Friction constraint - needs quad for frictionloss computation
  if efcid >= ne:
    f = efc_frictionloss[efcid]
    rf = math.safe_div(f, efc_D)
    return _eval_frictionloss_shifted_3alphas(ctx_Jaref, ctx_jv, f, rf, efc_D, lo_alpha, hi_alpha, mid_alpha)

  # Equality constraint: always active
  return _eval_pt_direct_shifted_3alphas(ctx_Jaref, ctx_jv, efc_D, lo_alpha, hi_alpha, mid_alpha, 0.0)


@wp.func
def _compute_efc_eval_pt_3alphas_elliptic(
  efcid: int,
  lo_alpha: float,
  hi_alpha: float,
  mid_alpha: float,
  ne: int,
  nf: int,
  impratio_invsqrt: float,
  # Per-row data (arrays for deferred load):
  efc_type: int,
  efc_D_in: wp.array[float],
  efc_frictionloss: wp.array[float],
  ctx_Jaref: float,
  ctx_jv: float,
  ctx_quad: wp.vec3,
  # Contact data (for elliptic):
  contact_friction: types.vec5,
  efc_address0: int,
  quad1: wp.vec3,
  quad2: wp.vec3,
) -> tuple[wp.vec3, wp.vec3, wp.vec3]:
  """Compute shifted cost, gradient, and hessian for 3 alphas, elliptic cones.

  Returns a tuple of 3 vec3s for (lo_alpha, hi_alpha, mid_alpha).
  Constraint types checked in order: contact elliptic/limit/other -> friction -> equality.
  """
  # Contact/limit/other constraints
  if efcid >= ne + nf:
    # Contact elliptic: uses special elliptic cone evaluation
    if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
      if efcid != efc_address0:  # secondary rows contribute nothing
        return (wp.vec3(0.0), wp.vec3(0.0), wp.vec3(0.0))
      mu = contact_friction[0] * impratio_invsqrt
      cost0, T0, r0, state0 = _eval_elliptic_reference(mu, ctx_quad, quad1, quad2)
      return (
        _eval_elliptic_shifted(mu, ctx_quad, quad1, quad2, lo_alpha, cost0, T0, r0, state0),
        _eval_elliptic_shifted(mu, ctx_quad, quad1, quad2, hi_alpha, cost0, T0, r0, state0),
        _eval_elliptic_shifted(mu, ctx_quad, quad1, quad2, mid_alpha, cost0, T0, r0, state0),
      )

    # Limit/other constraints — direct eval (no quad read)
    x_lo = ctx_Jaref + lo_alpha * ctx_jv
    x_hi = ctx_Jaref + hi_alpha * ctx_jv
    x_mid = ctx_Jaref + mid_alpha * ctx_jv
    efc_D = efc_D_in[efcid]
    quad0 = _eval_pt_direct_cost_alpha_zero(ctx_Jaref, efc_D)
    cost0 = wp.where(ctx_Jaref < 0.0, quad0, 0.0)
    # See _compute_efc_eval_pt_pyramidal for the offset rationale.
    offset = quad0 - cost0
    pt_lo, pt_hi, pt_mid = _eval_pt_direct_shifted_3alphas(ctx_Jaref, ctx_jv, efc_D, lo_alpha, hi_alpha, mid_alpha, offset)
    inactive = wp.vec3(-cost0, 0.0, 0.0)
    return (
      wp.where(x_lo < 0.0, pt_lo, inactive),
      wp.where(x_hi < 0.0, pt_hi, inactive),
      wp.where(x_mid < 0.0, pt_mid, inactive),
    )

  # Friction constraint - load D and frictionloss only here
  if efcid >= ne:
    efc_D = efc_D_in[efcid]
    f = efc_frictionloss[efcid]
    rf = math.safe_div(f, efc_D)
    return _eval_frictionloss_shifted_3alphas(ctx_Jaref, ctx_jv, f, rf, efc_D, lo_alpha, hi_alpha, mid_alpha)

  # Equality constraint — direct eval (no quad read)
  efc_D = efc_D_in[efcid]
  return _eval_pt_direct_shifted_3alphas(ctx_Jaref, ctx_jv, efc_D, lo_alpha, hi_alpha, mid_alpha, 0.0)


# kernel_analyzer: on

# =============================================================================
# Iterative Linesearch
# =============================================================================
#
# Iterative linesearch implementation using Warp's tiled execution model with
# parallel reductions over constraint (EFC) rows.
#
# Key optimizations:
#
# 1. KERNEL FUSION - Reduces kernel launch overhead by combining:
#    - linesearch_jv_fused: jv = J @ search (for small nv <= 50)
#    - linesearch_prepare_quad: quad coefficients (pyramidal: computed directly,
#      elliptic: computed in a prepare phase with __syncthreads barrier)
#    - linesearch_prepare_gauss: quad_gauss via tile reduction over DOFs
#    - linesearch_qacc_ma: qacc and Ma updates at kernel end
#    - linesearch_jaref: Jaref update at kernel end
#
# 2. PARALLEL REDUCTIONS - Uses wp.tile_reduce for summing cost/gradient/hessian
#    contributions across EFC rows within each world. The main iteration loop
#    packs 3 vec3 reductions into a single mat33 reduction for efficiency.
#
# 3. COMPILE-TIME SPECIALIZATION via factory parameters:
#    - cone_type: Eliminates elliptic cone branches for pyramidal-only models
#    - ls_iterations: Enables loop unrolling for the main bracket search
#    - fuse_jv: Conditionally includes jv computation based on nv size
#
# 4. DIRECT EVALUATION (pyramidal only) - For equality and limit constraints,
#    computes cost/gradient/hessian directly from (Jaref, jv, efc_D, alpha)
#    without intermediate quad coefficients, using _eval_pt_direct functions.
#
# 5. BATCHED 3-ALPHA EVALUATION - The main iteration loop evaluates 3 alpha
#    values per iteration (lo_next, hi_next, mid). Instead of calling
#    _compute_efc_eval_pt 3 times per constraint row (which would repeat
#    constraint type checks and data loads), we use _compute_efc_eval_pt_3alphas
#    which:
#    - Performs constraint type branching once per row
#    - Loads efc_D, efc_frictionloss, contact data once
#    - Computes x = Jaref + alpha * jv for all 3 alphas
#    - For pyramidal direct evaluation: shares jvD = jv * efc_D, hessian = jv * jvD
#    - For quad-based evaluation: uses _eval_pt_3alphas which computes the
#      constant hessian (2.0 * quad[2]) once and reuses for all 3 alphas
#
# 6. DEFERRED DATA LOADING - efc_D and efc_frictionloss are only loaded
#    inside the constraint branches where they're needed, reducing register
#    pressure for other constraint types.
#
# Trade-offs:
# - Requires block synchronization (__syncthreads) for elliptic quad preparation
# - Separate kernel compilation for each (block_dim, ls_iterations, cone_type,
#   fuse_jv) combination (cached by Warp)
#
# Optimizations attempted but not beneficial:
# - Caching EFC data (Jaref, jv, quad, etc.) in shared memory tiles for reuse
#   across the p0, lo_in, and main iteration loops.
#
# =============================================================================


@wp.func_native(
  snippet="""
#if defined(__CUDA_ARCH__)
  return __fdiv_rn(x, y);
#else
  return x / y;
#endif
"""
)
def _div_rn(x: float, y: float) -> float: ...


@wp.func
def is_equality_row(constraint_type: int) -> bool:
  """A row's class by its type, where rows are not in class order (island order)."""
  return constraint_type == types.ConstraintType.EQUALITY


@wp.func
def is_friction_row(constraint_type: int) -> bool:
  return constraint_type == types.ConstraintType.FRICTION_DOF or constraint_type == types.ConstraintType.FRICTION_TENDON


@wp.func
def _row_bounds(row: int, constraint_type: int) -> wp.vec2i:
  """(ne, nf) that classify a row by its type for the linesearch's index-based helpers.

  ne < 0: an equality row (in quad_gauss, not evaluated per row).
  """
  if is_equality_row(constraint_type):
    return wp.vec2i(-1, 0)
  if is_friction_row(constraint_type):
    return wp.vec2i(row, 1)
  return wp.vec2i(0, 0)


@wp.struct
class IslandProblems:
  """The island solver's groups as linesearch problems (problem id: world * ntree + group).

  A group's rows start at rowadr and its DOFs are [dofadr, dofadr + ndof) of the world's island-
  ordered rows; the outputs are the island solver's per-group iteration state.
  """

  ntree: int
  rowadr: wp.array[int]
  dofadr: wp.array[int]
  ndof: wp.array[int]
  frc: wp.array2d[float]
  niter: wp.array[int]
  grad_scale: wp.array[float]
  changed: wp.array[bool]
  state_changed: wp.array[bool]


@wp.struct
class PressureLinesearch:
  """Matrix-free SPH unilateral pressure row data for the iterative linesearch."""

  nflexvert: int
  D: wp.array2d[float]
  Jaref: wp.array2d[float]
  Jp: wp.array2d[float]


@wp.func
def _pressure_eval_pt_alpha_zero(
  # In:
  Di: float,
  Jarefi: float,
  Jpi: float,
) -> wp.vec3:
  """Cost, first derivative, and curvature of one SPH pressure row at alpha = 0."""
  if Di <= 0.0 or Jarefi >= 0.0:
    return wp.vec3(0.0)
  DJ = Di * Jarefi
  DJp = Di * Jpi
  return wp.vec3(0.5 * DJ * Jarefi, DJ * Jpi, DJp * Jpi)


@wp.func
def _pressure_eval_pt_shifted(
  # In:
  Di: float,
  Jarefi: float,
  Jpi: float,
  alpha: float,
) -> wp.vec3:
  """Shifted cost(alpha) - cost(0), first derivative, and curvature of one SPH pressure row."""
  if Di <= 0.0:
    return wp.vec3(0.0)
  step = alpha * Jpi
  xa = Jarefi + step
  if Jarefi >= 0.0 and xa >= 0.0:
    return wp.vec3(0.0)
  if xa < 0.0:
    dc = 0.5 * Di * step * (Jarefi + xa) if Jarefi < 0.0 else 0.5 * Di * xa * xa
    DJp = Di * Jpi
    return wp.vec3(dc, DJp * xa, DJp * Jpi)
  return wp.vec3(-0.5 * Di * Jarefi * Jarefi, 0.0, 0.0)


@wp.func
def _sparse_row_dot(
  # Data in:
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  # In:
  worldid: int,
  efcid: int,
  vec_in: wp.array2d[float],
) -> float:
  val = float(0.0)
  rownnz = efc_J_rownnz_in[worldid, efcid]
  rowadr = efc_J_rowadr_in[worldid, efcid]
  for k in range(rownnz):
    sparseid = rowadr + k
    colind = efc_J_colind_in[worldid, 0, sparseid]
    val += efc_J_in[worldid, 0, sparseid] * vec_in[worldid, colind]
  return val


@wp.func
def _linesearch_newton_p0(newton_decrement: float, grad_scale: float) -> wp.vec3:
  """Slope and curvature at alpha = 0 along a Newton direction.

  H @ search = -grad for the Hessian of the current constraint states, so the slope is
  -newton_decrement / grad_scale and the curvature newton_decrement / grad_scale^2.
  """
  return wp.vec3(0.0, -math.safe_div(newton_decrement, grad_scale), math.safe_div(newton_decrement, grad_scale * grad_scale))


@wp.func
def _linesearch_tolerances(
  # In:
  p0: wp.vec3,
  rows_cost: float,
  rows_hessian: float,
  gauss_slope: float,
  gtol: float,
):
  """Tolerances of a linesearch from its sums at alpha = 0.

  Returns the slope below which a candidate is accepted, the step below which a root is
  rounding noise, and whether the start is already the line minimum.
  """
  # The bracketing search reads derivative sums whose rounding noise is ~eps
  # times their gross magnitude, so roots below eps * |q1| / p0[2] (and never
  # below 8 ulps of the unit ray anchor) are noise, not descent: an accepted
  # step under this floor means the stale ray is exhausted and the fast path
  # must rebuild the world. Per quadratic row |q1| = sqrt(2 * cost * hessian),
  # so Cauchy-Schwarz bounds the row total by sums already reduced for p0; the
  # smooth term is added exactly. Friction linear rows fall outside the bound,
  # which only lowers the floor toward the fixed 8-ulp base. On the Newton path
  # the row hessian is p0[2] less the smooth term, as exact as the solve.
  q1_abs = wp.sqrt(2.0 * wp.max(rows_cost, 0.0) * wp.max(rows_hessian, 0.0)) + wp.abs(gauss_slope)

  # set acceptance tolerance to avoid exceeding gtol in f32
  gtol_accept = wp.max(gtol, _ALPHA_NOISE_EPS * q1_abs)
  noise_floor = _ALPHA_NOISE_EPS * wp.max(1.0, math.safe_div(q1_abs, p0[2]))
  # a slope at alpha = 0 below rounding noise means the start is already the line minimum
  at_minimum = wp.abs(p0[1]) < _ALPHA_NOISE_EPS * q1_abs
  return gtol_accept, noise_floor, at_minimum


@wp.func
def _linesearch_accepts(pt: wp.vec3, gtol_accept: float) -> bool:
  """Whether a candidate ends the linesearch: its derivative is small and its cost improved."""
  return wp.abs(pt[1]) < gtol_accept and pt[0] < 0.0


@wp.func
def _linesearch_bracket_start(p0: wp.vec3, lo_in: wp.vec3, lo_alpha_in: float):
  """The bracket (lo, lo_alpha, hi, hi_alpha) of a linesearch from alpha = 0 and the first trial."""
  p0_delta = wp.vec3(0.0, p0[1], p0[2])
  lo_less = lo_in[1] < p0[1]
  lo = wp.where(lo_less, lo_in, p0_delta)
  lo_alpha = wp.where(lo_less, lo_alpha_in, 0.0)
  hi = wp.where(lo_less, p0_delta, lo_in)
  hi_alpha = wp.where(lo_less, 0.0, lo_alpha_in)
  return lo, lo_alpha, hi, hi_alpha


@wp.func
def _linesearch_bracket_step(
  # In:
  lo: wp.vec3,
  lo_alpha: float,
  hi: wp.vec3,
  hi_alpha: float,
  alpha: float,
  improvement: float,
  lo_next: wp.vec3,
  lo_next_alpha: float,
  hi_next: wp.vec3,
  hi_next_alpha: float,
  mid: wp.vec3,
  mid_alpha: float,
  gtol_accept: float,
):
  """One step of the bracketing linesearch from its three evaluated candidates.

  Returns the bracket (lo, lo_alpha, hi, hi_alpha), the best step so far and its improvement, and
  whether the search is done. The linesearch kernel has the same step inline: calling this there
  changes how its elliptic variant rounds. Inline in the on-chip tier, it makes the tier spill
  more registers when compiled for sm_90 and older.
  """
  # accept the lowest-cost converged candidate regardless of the sign of its derivative
  conv_lo = _linesearch_accepts(lo_next, gtol_accept)
  conv_hi = _linesearch_accepts(hi_next, gtol_accept)
  conv_mid = _linesearch_accepts(mid, gtol_accept)
  converged = conv_lo or conv_hi or conv_mid
  swap_lo = False
  swap_hi = False
  if converged:
    conv_pt = wp.vec3(types.MJ_MAXVAL, 0.0, 0.0)
    conv_alpha = float(0.0)
    if conv_lo and lo_next[0] < conv_pt[0]:
      conv_pt = lo_next
      conv_alpha = lo_next_alpha
    if conv_hi and hi_next[0] < conv_pt[0]:
      conv_pt = hi_next
      conv_alpha = hi_next_alpha
    if conv_mid and mid[0] < conv_pt[0]:
      conv_pt = mid
      conv_alpha = mid_alpha
    lo = conv_pt
    lo_alpha = conv_alpha
    hi = conv_pt
    hi_alpha = conv_alpha
  else:
    # bracket swapping
    # swap lo:
    swap_lo_lo_next = _in_bracket(lo, lo_next)
    lo = wp.where(swap_lo_lo_next, lo_next, lo)
    lo_alpha = wp.where(swap_lo_lo_next, lo_next_alpha, lo_alpha)
    swap_lo_mid = _in_bracket(lo, mid)
    lo = wp.where(swap_lo_mid, mid, lo)
    lo_alpha = wp.where(swap_lo_mid, mid_alpha, lo_alpha)
    swap_lo_hi_next = _in_bracket(lo, hi_next)
    lo = wp.where(swap_lo_hi_next, hi_next, lo)
    lo_alpha = wp.where(swap_lo_hi_next, hi_next_alpha, lo_alpha)
    swap_lo = swap_lo_lo_next or swap_lo_mid or swap_lo_hi_next

    # swap hi:
    # also accept a Newton step that crosses the minimizer from an undershooting hi,
    # turning the one-sided search into an opposite-sign bracket
    swap_hi_hi_next = _in_bracket(hi, hi_next) or (hi[1] < 0.0 and hi_next[1] > 0.0)
    hi = wp.where(swap_hi_hi_next, hi_next, hi)
    hi_alpha = wp.where(swap_hi_hi_next, hi_next_alpha, hi_alpha)
    swap_hi_mid = _in_bracket(hi, mid)
    hi = wp.where(swap_hi_mid, mid, hi)
    hi_alpha = wp.where(swap_hi_mid, mid_alpha, hi_alpha)
    swap_hi_lo_next = _in_bracket(hi, lo_next)
    hi = wp.where(swap_hi_lo_next, lo_next, hi)
    hi_alpha = wp.where(swap_hi_lo_next, lo_next_alpha, hi_alpha)
    swap_hi = swap_hi_hi_next or swap_hi_mid or swap_hi_lo_next

  # check for convergence
  ls_done = converged or (not swap_lo and not swap_hi)

  # update alpha if improved
  improved = lo[0] < 0.0 or hi[0] < 0.0
  lo_better = lo[0] < hi[0]
  best_alpha = wp.where(lo_better, lo_alpha, hi_alpha)
  best_delta = wp.where(lo_better, lo[0], hi[0])
  alpha = wp.where(improved, best_alpha, alpha)
  improvement = wp.where(improved, -best_delta, improvement)
  return lo, lo_alpha, hi, hi_alpha, alpha, improvement, ls_done


@wp.func
def _prepare_elliptic_contact_quad(
  # Data in:
  contact_friction_in: wp.array[types.vec5],
  contact_dim_in: wp.array[int],
  contact_efc_address_in: wp.array2d[int],
  efc_D_in: wp.array2d[float],
  # In:
  worldid: int,
  efcid: int,
  conid: int,
  mu_scale: float,
  ctx_Jaref_in: wp.array2d[float],
  ctx_jv_in: wp.array2d[float],
  # Out:
  ctx_quad_out: wp.array2d[wp.vec3],
):
  """Compute and store elliptic cone quad coefficients for primary contact row efcid."""
  Jaref = ctx_Jaref_in[worldid, efcid]
  jv = ctx_jv_in[worldid, efcid]
  efc_D = efc_D_in[worldid, efcid]

  jvD = jv * efc_D
  quad = wp.vec3(0.5 * Jaref * Jaref * efc_D, jvD * Jaref, 0.5 * jv * jvD)

  # primary row: accumulate secondary rows and write quad, quad1, quad2
  dim = wp.min(contact_dim_in[conid], contact_efc_address_in.shape[1])
  friction = contact_friction_in[conid]
  mu = friction[0] * mu_scale

  u0 = Jaref * mu
  v0 = jv * mu

  u_tan = types.vec5(0.0)
  v_tan = types.vec5(0.0)
  uu = float(0.0)
  uv = float(0.0)
  vv = float(0.0)
  det = float(0.0)
  row_max = wp.min(efc_D_in.shape[1], ctx_quad_out.shape[1])
  for j in range(1, dim):
    efcidj = contact_efc_address_in[conid, j]
    if efcidj >= 0 and efcidj < row_max:
      jvj = ctx_jv_in[worldid, efcidj]
      jarefj = ctx_Jaref_in[worldid, efcidj]
      dj = efc_D_in[worldid, efcidj]
      DJj = dj * jarefj

      quad += wp.vec3(0.5 * jarefj * DJj, jvj * DJj, 0.5 * jvj * dj * jvj)

      # rescale to make primal cone circular
      frictionj = friction[j - 1]
      uj = jarefj * frictionj
      vj = jvj * frictionj

      for k in range(j - 1):
        djk = uj * v_tan[k] - u_tan[k] * vj
        det += djk * djk
      u_tan[j - 1] = uj
      v_tan[j - 1] = vj

      uu += uj * uj
      uv += uj * vj
      vv += vj * vj

  v_norm = float(0.0)
  u_par = float(0.0)
  u_perp_sq = uu
  if vv > 0.0:
    v_norm = wp.sqrt(vv)
    u_par = uv / v_norm
    u_perp_sq = det / vv

  ctx_quad_out[worldid, efcid] = quad

  efcid1 = contact_efc_address_in[conid, 1]
  if efcid1 >= 0 and efcid1 < ctx_quad_out.shape[1]:
    ctx_quad_out[worldid, efcid1] = wp.vec3(u0, v0, u_perp_sq)

  mu2 = mu * mu
  efcid2 = contact_efc_address_in[conid, 2]
  if efcid2 >= 0 and efcid2 < ctx_quad_out.shape[1]:
    ctx_quad_out[worldid, efcid2] = wp.vec3(u_par, v_norm, math.safe_div(efc_D, mu2 * (1.0 + mu2)))


@wp.func
def _ls_next_alphas(lo: wp.vec3, lo_alpha: float, hi: wp.vec3, hi_alpha: float) -> tuple[float, float, float]:
  """Return the next three trial alphas (lo Newton, hi Newton, midpoint)."""
  return (
    lo_alpha - math.safe_div(lo[1], lo[2]),
    hi_alpha - math.safe_div(hi[1], hi[2]),
    0.5 * (lo_alpha + hi_alpha),
  )


@wp.func
def _ls_pack_3alphas(lo: wp.vec3, hi: wp.vec3, mid: wp.vec3) -> wp.mat33:
  """Pack three vec3 sums into mat33 columns for a single tile_reduce."""
  return wp.mat33(lo[0], hi[0], mid[0], lo[1], hi[1], mid[1], lo[2], hi[2], mid[2])


@functools.lru_cache(maxsize=None)
def linesearch_iterative_kernel_func(
  ls_iterations: int,
  cone_type: types.ConeType,
  fuse_jv: bool,
  is_sparse: bool,
  incremental: bool,
  warn_overflow: int,
  is_discrete: bool,
  update_efc: bool,
  newton: bool,
  island: bool = False,
  has_pressure: bool = False,
):
  """Factory for iterative linesearch kernel.

  Args:
    ls_iterations: Max linesearch iterations (compile-time constant for loop optimization).
    cone_type: Friction cone type (PYRAMIDAL or ELLIPTIC) for compile-time optimization.
    fuse_jv: Whether to compute jv = J @ search in-kernel (efficient for small nv).
    is_sparse: Use sparse matrix representation for constraint Jacobian.
    incremental: Use incremental linesearch updates.
    warn_overflow: Overflow warning bitmask.
    is_discrete: Discrete integrator (per-contact regularized cone scale).
    update_efc: Set pyramidal efc force and state with the Jaref update.
    newton: Newton search direction (slope, curvature and first trial step at alpha = 0 are known).
    island: Problems are the island solver's groups (problem id world * ntree + group): a group's
      rows, classified by type (merged groups are not in class order), and its DOFs, a range of a
      world's island-ordered rows.
  """
  if island and (fuse_jv or update_efc):
    raise ValueError("The linesearch over island groups takes J search and updates no row forces.")
  LS_ITERATIONS = ls_iterations
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  FUSE_JV = fuse_jv
  INCREMENTAL = incremental
  IS_SPARSE = is_sparse
  IS_DISCRETE = is_discrete
  UPDATE_EFC = update_efc
  NEWTON = newton
  ISLAND = island
  HAS_PRESSURE = has_pressure

  # Select specialized helper functions based on cone type
  if IS_ELLIPTIC:
    _compute_efc_eval_pt = _compute_efc_eval_pt_elliptic
    _compute_efc_eval_pt_alpha_zero = _compute_efc_eval_pt_alpha_zero_elliptic
    _compute_efc_eval_pt_3alphas = _compute_efc_eval_pt_3alphas_elliptic
  else:
    _compute_efc_eval_pt = _compute_efc_eval_pt_pyramidal
    _compute_efc_eval_pt_alpha_zero = _compute_efc_eval_pt_alpha_zero_pyramidal
    _compute_efc_eval_pt_3alphas = _compute_efc_eval_pt_3alphas_pyramidal

  @wp.func
  def linesearch_iterative_kernel_fn(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_ls_tolerance: wp.array[float],
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    nacon_in: wp.array[int],
    # In:
    worldid: int,
    tid: int,
    ctx_inertia_scale_in: wp.array[float],
    ctx_grad_scale_in: wp.array[float],
    ctx_newton_decrement_in: wp.array[float],
    ctx_search_unchanged_in: wp.array[bool],
    ctx_Jaref_in: wp.array2d[float],
    ctx_search_in: wp.array2d[float],
    ctx_search_dot_in: wp.array[float],
    ctx_mv_in: wp.array2d[float],
    ctx_jv_in: wp.array2d[float],
    ctx_quad_in: wp.array2d[wp.vec3],
    ctx_done_in: wp.array[bool],
    problems: IslandProblems,
    pressure: PressureLinesearch,
    # Data out:
    qacc_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    efc_Ma_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    ctx_Jaref_out: wp.array2d[float],
    ctx_jv_out: wp.array2d[float],
    ctx_quad_out: wp.array2d[wp.vec3],
    ctx_improvement_out: wp.array[float],
    ctx_alpha_out: wp.array[float],
    ctx_ls_exhausted_out: wp.array[bool],
    pressure_Jaref_out: wp.array2d[float],
  ):
    if ctx_done_in[worldid]:
      return

    nefc = wp.min(njmax_in, nefc_in[worldid])
    ne = wp.min(nefc, ne_in[worldid])
    nf = nf_in[worldid]
    rw = worldid
    ro = int(0)
    # dw: the world of the problem's DOFs [dofadr, dofend) and options
    dw = worldid
    dofadr = int(0)
    dofend = nv
    if wp.static(ISLAND):
      ro = problems.rowadr[worldid]
      dw = worldid // problems.ntree
      rw = dw
      dofadr = problems.dofadr[worldid]
      dofend = dofadr + problems.ndof[worldid]
      # rows are classified by type (_row_bounds): the group's rows start past ne
      ne = ro
      nf = 0
      nefc += ro

    # jv = J @ search (fused for small nv); on unchanged search the buffer
    # already holds jv (see _linesearch).
    if wp.static(FUSE_JV):
      recompute_jv = True
      if wp.static(INCREMENTAL):
        recompute_jv = not ctx_search_unchanged_in[worldid]
      if recompute_jv:
        for efcid in range(ro + tid, nefc, wp.block_dim()):
          if wp.static(IS_SPARSE):
            jv = _sparse_row_dot(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, rw, efcid, ctx_search_in)
          else:
            jv = float(0.0)
            for i in range(nv):
              jv += efc_J_in[rw, efcid, i] * ctx_search_in[rw, i]
          ctx_jv_out[rw, efcid] = jv

      tile_sync()  # ensure all jv values are written before reading

    # quad coefficients (elliptic contacts only, requires barrier sync)
    # Non-elliptic constraints (equality, friction, limit) now use direct
    # evaluation from (Jaref, jv, efc_D), avoiding quad reads entirely.
    if wp.static(IS_ELLIPTIC):
      # elliptic-only config values
      impratio_invsqrt = opt_impratio_invsqrt[dw % opt_impratio_invsqrt.shape[0]]
      nacon = nacon_in[0]

      for efcid in range(ro + tid, nefc, wp.block_dim()):
        # Only compute and store quad for CONTACT_ELLIPTIC (needs inter-row data)
        if efc_type_in[rw, efcid] == types.ConstraintType.CONTACT_ELLIPTIC:
          conid = efc_id_in[rw, efcid]
          if conid < nacon:
            efcid0 = contact_efc_address_in[conid, 0]
            if efcid == efcid0:
              mu_scale = impratio_invsqrt
              if wp.static(IS_DISCRETE):
                efcid1 = contact_efc_address_in[conid, 1]
                if efcid1 >= 0:
                  mu_scale = elliptic_mu_scale(efc_D_in[rw, efcid], efc_D_in[rw, efcid1])
              _prepare_elliptic_contact_quad(
                contact_friction_in,
                contact_dim_in,
                contact_efc_address_in,
                efc_D_in,
                rw,
                efcid,
                conid,
                mu_scale,
                ctx_Jaref_in,
                ctx_jv_in,
                ctx_quad_out,
              )

      tile_sync()  # ensure all quads are written before reading

    # gtol (tolerance values loaded here, deferred from kernel start)
    tolerance = opt_tolerance[dw % opt_tolerance.shape[0]]
    ls_tolerance = opt_ls_tolerance[dw % opt_ls_tolerance.shape[0]]
    snorm = wp.sqrt(ctx_search_dot_in[worldid])
    gtol = tolerance * ls_tolerance * snorm / ctx_inertia_scale_in[worldid]

    # quad_gauss = [0, search.T @ Ma - search.T @ qfrc_smooth, 0.5 * search.T @ mv] + equality
    local_gauss = wp.vec2(0.0)
    for dofid in range(dofadr + tid, dofend, wp.block_dim()):
      search = ctx_search_in[dw, dofid]
      local_gauss += wp.vec2(
        search * (efc_Ma_out[dw, dofid] - qfrc_smooth_in[dw, dofid]),
        0.5 * search * ctx_mv_in[dw, dofid],
      )

    eq_end = ne
    if wp.static(ISLAND):
      eq_end = nefc
    for efcid in range(ro + tid, eq_end, wp.block_dim()):
      if wp.static(ISLAND):
        if efc_type_in[rw, efcid] != types.ConstraintType.EQUALITY:
          continue
      jv = ctx_jv_in[rw, efcid]
      jvD = jv * efc_D_in[rw, efcid]
      local_gauss += wp.vec2(
        jvD * ctx_Jaref_in[rw, efcid],
        0.5 * jv * jvD,
      )

    # Newton: H @ search = -grad for the Hessian of the current constraint states, so at
    # alpha = 0 the slope is -newton_decrement / grad_scale, the curvature is
    # newton_decrement / grad_scale^2 and the first trial is grad_scale. Only the row cost
    # for the noise bound is still summed, in the pass that evaluates the trial.
    grad_scale = float(0.0)
    if wp.static(NEWTON):
      grad_scale = ctx_grad_scale_in[worldid]
    lo_alpha_in = grad_scale

    # p0 (Newton: lo_in and the row cost at alpha = 0) via reduction over non-equality constraints
    local_p0 = wp.vec3(0.0)
    local_lo_in = wp.vec4(0.0)
    if wp.static(HAS_PRESSURE):
      for v in range(tid, pressure.nflexvert, wp.block_dim()):
        local_p0 += _pressure_eval_pt_alpha_zero(pressure.D[dw, v], pressure.Jaref[dw, v], pressure.Jp[dw, v])
    for efcid in range(ne + tid, nefc, wp.block_dim()):
      rne = ne
      rnf = nf
      if wp.static(ISLAND):
        bounds = _row_bounds(efcid, efc_type_in[rw, efcid])
        if bounds[0] < 0:
          continue
        rne = bounds[0]
        rnf = bounds[1]
      if wp.static(IS_ELLIPTIC):
        efc_type = efc_type_in[rw, efcid]
        efc_id = 0
        contact_friction = types.vec5(0.0)
        efc_addr0 = int(0)
        mu_scale = impratio_invsqrt
        ctx_quad = wp.vec3(0.0)
        quad1 = wp.vec3(0.0)
        quad2 = wp.vec3(0.0)

        if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
          efc_id = efc_id_in[rw, efcid]
          contact_friction = contact_friction_in[efc_id]
          efc_addr0 = contact_efc_address_in[efc_id, 0]
          efc_addr1 = contact_efc_address_in[efc_id, 1]
          efc_addr2 = contact_efc_address_in[efc_id, 2]
          ctx_quad = ctx_quad_in[rw, efcid]
          quad1 = ctx_quad_in[rw, efc_addr1]
          quad2 = ctx_quad_in[rw, efc_addr2]
          if wp.static(IS_DISCRETE):
            if efcid == efc_addr0:
              mu_scale = elliptic_mu_scale(efc_D_in[rw, efc_addr0], efc_D_in[rw, efc_addr1])

        if wp.static(NEWTON):
          local_lo_in += _compute_efc_eval_pt(
            efcid,
            lo_alpha_in,
            rne,
            rnf,
            mu_scale,
            efc_type,
            efc_D_in[rw],
            efc_frictionloss_in[rw],
            ctx_Jaref_in[rw, efcid],
            ctx_jv_in[rw, efcid],
            ctx_quad,
            contact_friction,
            efc_addr0,
            quad1,
            quad2,
          )
        else:
          local_p0 += _compute_efc_eval_pt_alpha_zero(
            efcid,
            rne,
            rnf,
            mu_scale,
            efc_type,
            efc_D_in[rw],
            efc_frictionloss_in[rw],
            ctx_Jaref_in[rw, efcid],
            ctx_jv_in[rw, efcid],
            ctx_quad,
            contact_friction,
            efc_addr0,
            quad1,
            quad2,
          )
      else:
        # direct evaluation for pyramidal cones (no intermediate quad)
        if wp.static(NEWTON):
          local_lo_in += _compute_efc_eval_pt(
            efcid,
            lo_alpha_in,
            rne,
            rnf,
            efc_D_in[rw, efcid],
            efc_frictionloss_in[rw],
            ctx_Jaref_in[rw, efcid],
            ctx_jv_in[rw, efcid],
          )
        else:
          local_p0 += _compute_efc_eval_pt_alpha_zero(
            efcid,
            rne,
            rnf,
            efc_D_in[rw, efcid],
            efc_frictionloss_in[rw],
            ctx_Jaref_in[rw, efcid],
            ctx_jv_in[rw, efcid],
          )

    # Pack independent sums to share reduction synchronization.
    lo_in_rows = wp.vec3(0.0)
    if wp.static(NEWTON):
      initial6 = types.vec6(local_gauss[0], local_gauss[1], local_lo_in[0], local_lo_in[1], local_lo_in[2], local_lo_in[3])
      initial6_sum = wp.tile_reduce(wp.add, wp.tile(initial6, preserve_type=True))[0]
      ctx_quad_gauss = wp.vec3(0.0, initial6_sum[0], initial6_sum[1])
      lo_in_rows = wp.vec3(initial6_sum[2], initial6_sum[3], initial6_sum[4])

      newton_decrement = ctx_newton_decrement_in[worldid]
      if wp.static(ISLAND):
        # the decrement at the factorization: the gradient is grad_scale times its own since
        p0 = wp.vec3(0.0, -newton_decrement * grad_scale, newton_decrement)
      else:
        p0 = _linesearch_newton_p0(newton_decrement, grad_scale)
      rows_cost = initial6_sum[5]
      rows_hessian = p0[2] - 2.0 * ctx_quad_gauss[2]
    else:
      initial = types.vec5(local_gauss[0], local_gauss[1], local_p0[0], local_p0[1], local_p0[2])
      initial_sum = wp.tile_reduce(wp.add, wp.tile(initial, preserve_type=True))[0]
      ctx_quad_gauss = wp.vec3(0.0, initial_sum[0], initial_sum[1])
      rows = wp.vec3(initial_sum[2], initial_sum[3], initial_sum[4])

      # add quad_gauss contribution to p0
      p0 = wp.vec3(ctx_quad_gauss[0], ctx_quad_gauss[1], 2.0 * ctx_quad_gauss[2]) + rows
      rows_cost = rows[0]
      rows_hessian = rows[2]
    gtol_accept, alpha_noise, ls_converged = _linesearch_tolerances(p0, rows_cost, rows_hessian, ctx_quad_gauss[1], gtol)

    noise_floor = float(0.0)
    if wp.static(INCREMENTAL):
      noise_floor = alpha_noise

    alpha = float(0.0)
    improvement = float(0.0)

    if wp.static(NEWTON):
      lo_in = _eval_pt(ctx_quad_gauss, lo_alpha_in) + lo_in_rows
    else:
      # lo_in at lo_alpha_in = -p0[1] / p0[2]
      lo_alpha_in = -math.safe_div(p0[1], p0[2])
      lo_in = wp.vec3(0.0)

      if not ls_converged:
        for efcid in range(ne + tid, nefc, wp.block_dim()):
          rne = ne
          rnf = nf
          if wp.static(ISLAND):
            bounds = _row_bounds(efcid, efc_type_in[rw, efcid])
            if bounds[0] < 0:
              continue
            rne = bounds[0]
            rnf = bounds[1]
          if wp.static(IS_ELLIPTIC):
            efc_type = efc_type_in[rw, efcid]
            efc_id = 0
            contact_friction = types.vec5(0.0)
            efc_addr0 = int(0)
            mu_scale = impratio_invsqrt
            ctx_quad = wp.vec3(0.0)
            quad1 = wp.vec3(0.0)
            quad2 = wp.vec3(0.0)

            if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
              efc_id = efc_id_in[rw, efcid]
              contact_friction = contact_friction_in[efc_id]
              efc_addr0 = contact_efc_address_in[efc_id, 0]
              efc_addr1 = contact_efc_address_in[efc_id, 1]
              efc_addr2 = contact_efc_address_in[efc_id, 2]
              ctx_quad = ctx_quad_in[rw, efcid]
              quad1 = ctx_quad_in[rw, efc_addr1]
              quad2 = ctx_quad_in[rw, efc_addr2]
              if wp.static(IS_DISCRETE):
                if efcid == efc_addr0:
                  mu_scale = elliptic_mu_scale(efc_D_in[rw, efc_addr0], efc_D_in[rw, efc_addr1])

            local_lo_in += _compute_efc_eval_pt(
              efcid,
              lo_alpha_in,
              rne,
              rnf,
              mu_scale,
              efc_type,
              efc_D_in[rw],
              efc_frictionloss_in[rw],
              ctx_Jaref_in[rw, efcid],
              ctx_jv_in[rw, efcid],
              ctx_quad,
              contact_friction,
              efc_addr0,
              quad1,
              quad2,
            )
          else:
            # direct evaluation for pyramidal cones (no intermediate quad)
            local_lo_in += _compute_efc_eval_pt(
              efcid,
              lo_alpha_in,
              rne,
              rnf,
              efc_D_in[rw, efcid],
              efc_frictionloss_in[rw],
              ctx_Jaref_in[rw, efcid],
              ctx_jv_in[rw, efcid],
            )

        if wp.static(HAS_PRESSURE):
          for v in range(tid, pressure.nflexvert, wp.block_dim()):
            p_pt = _pressure_eval_pt_shifted(pressure.D[dw, v], pressure.Jaref[dw, v], pressure.Jp[dw, v], lo_alpha_in)
            local_lo_in += wp.vec4(p_pt[0], p_pt[1], p_pt[2], 0.0)

        lo_in_tile = wp.tile(wp.vec3(local_lo_in[0], local_lo_in[1], local_lo_in[2]), preserve_type=True)
        lo_in_sum = wp.tile_reduce(wp.add, lo_in_tile)
        lo_in = _eval_pt(ctx_quad_gauss, lo_alpha_in) + lo_in_sum[0]

    if not ls_converged:
      # accept Newton step if derivative is small and cost improved
      if _linesearch_accepts(lo_in, gtol_accept):
        ls_converged = True
        alpha = lo_alpha_in
        improvement = -lo_in[0]

    # main iterative loop - skip if already converged
    if not ls_converged:
      lo, lo_alpha, hi, hi_alpha = _linesearch_bracket_start(p0, lo_in, lo_alpha_in)

      for _ in range(LS_ITERATIONS):
        lo_next_alpha, hi_next_alpha, mid_alpha = _ls_next_alphas(lo, lo_alpha, hi, hi_alpha)

        local_lo = wp.vec3(0.0)
        local_hi = wp.vec3(0.0)
        local_mid = wp.vec3(0.0)

        for efcid in range(ne + tid, nefc, wp.block_dim()):
          rne = ne
          rnf = nf
          if wp.static(ISLAND):
            bounds = _row_bounds(efcid, efc_type_in[rw, efcid])
            if bounds[0] < 0:
              continue
            rne = bounds[0]
            rnf = bounds[1]
          if wp.static(IS_ELLIPTIC):
            efc_type = efc_type_in[rw, efcid]
            efc_id = 0
            contact_friction = types.vec5(0.0)
            efc_addr0 = int(0)
            mu_scale = impratio_invsqrt
            ctx_quad = wp.vec3(0.0)
            quad1 = wp.vec3(0.0)
            quad2 = wp.vec3(0.0)

            if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
              efc_id = efc_id_in[rw, efcid]
              contact_friction = contact_friction_in[efc_id]
              efc_addr0 = contact_efc_address_in[efc_id, 0]
              efc_addr1 = contact_efc_address_in[efc_id, 1]
              efc_addr2 = contact_efc_address_in[efc_id, 2]
              ctx_quad = ctx_quad_in[rw, efcid]
              quad1 = ctx_quad_in[rw, efc_addr1]
              quad2 = ctx_quad_in[rw, efc_addr2]
              if wp.static(IS_DISCRETE):
                if efcid == efc_addr0:
                  mu_scale = elliptic_mu_scale(efc_D_in[rw, efc_addr0], efc_D_in[rw, efc_addr1])

            r_lo, r_hi, r_mid = _compute_efc_eval_pt_3alphas(
              efcid,
              lo_next_alpha,
              hi_next_alpha,
              mid_alpha,
              rne,
              rnf,
              mu_scale,
              efc_type,
              efc_D_in[rw],
              efc_frictionloss_in[rw],
              ctx_Jaref_in[rw, efcid],
              ctx_jv_in[rw, efcid],
              ctx_quad,
              contact_friction,
              efc_addr0,
              quad1,
              quad2,
            )
          else:
            # direct evaluation for pyramidal cones (no intermediate quad)
            r_lo, r_hi, r_mid = _compute_efc_eval_pt_3alphas(
              efcid,
              lo_next_alpha,
              hi_next_alpha,
              mid_alpha,
              rne,
              rnf,
              efc_D_in[rw, efcid],
              efc_frictionloss_in[rw],
              ctx_Jaref_in[rw, efcid],
              ctx_jv_in[rw, efcid],
            )
          local_lo += r_lo
          local_hi += r_hi
          local_mid += r_mid

        if wp.static(HAS_PRESSURE):
          for v in range(tid, pressure.nflexvert, wp.block_dim()):
            Di = pressure.D[dw, v]
            if Di > 0.0:
              Jarefi = pressure.Jaref[dw, v]
              Jpi = pressure.Jp[dw, v]
              local_lo += _pressure_eval_pt_shifted(Di, Jarefi, Jpi, lo_next_alpha)
              local_hi += _pressure_eval_pt_shifted(Di, Jarefi, Jpi, hi_next_alpha)
              local_mid += _pressure_eval_pt_shifted(Di, Jarefi, Jpi, mid_alpha)

        # reduce with packed mat33 (3 vec3s into columns: col0=lo, col1=hi, col2=mid)
        # this is faster than 3 vec3 reductions because it avoids synchronization barriers
        local_combined = _ls_pack_3alphas(local_lo, local_hi, local_mid)
        combined_tile = wp.tile(local_combined, preserve_type=True)
        result = wp.tile_reduce(wp.add, combined_tile)[0]

        # extract columns back to vec3s and add quad_gauss contributions
        gauss_lo, gauss_hi, gauss_mid = _eval_pt_3alphas(ctx_quad_gauss, lo_next_alpha, hi_next_alpha, mid_alpha)
        lo_next = gauss_lo + wp.vec3(result[0, 0], result[1, 0], result[2, 0])
        hi_next = gauss_hi + wp.vec3(result[0, 1], result[1, 1], result[2, 1])
        mid = gauss_mid + wp.vec3(result[0, 2], result[1, 2], result[2, 2])

        # accept the lowest-cost converged candidate regardless of the sign of its derivative
        conv_lo = wp.abs(lo_next[1]) < gtol_accept and lo_next[0] < 0.0
        conv_hi = wp.abs(hi_next[1]) < gtol_accept and hi_next[0] < 0.0
        conv_mid = wp.abs(mid[1]) < gtol_accept and mid[0] < 0.0
        converged = conv_lo or conv_hi or conv_mid
        swap_lo = False
        swap_hi = False
        if converged:
          conv_pt = wp.vec3(types.MJ_MAXVAL, 0.0, 0.0)
          conv_alpha = float(0.0)
          if conv_lo and lo_next[0] < conv_pt[0]:
            conv_pt = lo_next
            conv_alpha = lo_next_alpha
          if conv_hi and hi_next[0] < conv_pt[0]:
            conv_pt = hi_next
            conv_alpha = hi_next_alpha
          if conv_mid and mid[0] < conv_pt[0]:
            conv_pt = mid
            conv_alpha = mid_alpha
          lo = conv_pt
          lo_alpha = conv_alpha
          hi = conv_pt
          hi_alpha = conv_alpha
        else:
          # bracket swapping
          # swap lo:
          swap_lo_lo_next = _in_bracket(lo, lo_next)
          lo = wp.where(swap_lo_lo_next, lo_next, lo)
          lo_alpha = wp.where(swap_lo_lo_next, lo_next_alpha, lo_alpha)
          swap_lo_mid = _in_bracket(lo, mid)
          lo = wp.where(swap_lo_mid, mid, lo)
          lo_alpha = wp.where(swap_lo_mid, mid_alpha, lo_alpha)
          swap_lo_hi_next = _in_bracket(lo, hi_next)
          lo = wp.where(swap_lo_hi_next, hi_next, lo)
          lo_alpha = wp.where(swap_lo_hi_next, hi_next_alpha, lo_alpha)
          swap_lo = swap_lo_lo_next or swap_lo_mid or swap_lo_hi_next

          # swap hi:
          # also accept a Newton step that crosses the minimizer from an undershooting hi,
          # turning the one-sided search into an opposite-sign bracket
          swap_hi_hi_next = _in_bracket(hi, hi_next) or (hi[1] < 0.0 and hi_next[1] > 0.0)
          hi = wp.where(swap_hi_hi_next, hi_next, hi)
          hi_alpha = wp.where(swap_hi_hi_next, hi_next_alpha, hi_alpha)
          swap_hi_mid = _in_bracket(hi, mid)
          hi = wp.where(swap_hi_mid, mid, hi)
          hi_alpha = wp.where(swap_hi_mid, mid_alpha, hi_alpha)
          swap_hi_lo_next = _in_bracket(hi, lo_next)
          hi = wp.where(swap_hi_lo_next, lo_next, hi)
          hi_alpha = wp.where(swap_hi_lo_next, lo_next_alpha, hi_alpha)
          swap_hi = swap_hi_hi_next or swap_hi_mid or swap_hi_lo_next

        # check for convergence
        ls_done = converged or (not swap_lo and not swap_hi)

        # update alpha if improved
        improved = lo[0] < 0.0 or hi[0] < 0.0
        lo_better = lo[0] < hi[0]
        best_alpha = wp.where(lo_better, lo_alpha, hi_alpha)
        best_delta = wp.where(lo_better, lo[0], hi[0])
        alpha = wp.where(improved, best_alpha, alpha)
        improvement = wp.where(improved, -best_delta, improvement)

        if ls_done:
          ls_converged = True
          break

    # qacc and Ma update
    for dofid in range(dofadr + tid, dofend, wp.block_dim()):
      qacc_out[dw, dofid] += alpha * ctx_search_in[dw, dofid]
      efc_Ma_out[dw, dofid] += alpha * ctx_mv_in[dw, dofid]
      if wp.static(ISLAND):
        # J'force at the new point: the megakernel accumulates it
        problems.frc[dw, dofid] = 0.0

    # Jaref update
    for efcid in range(ro + tid, nefc, wp.block_dim()):
      ctx_Jaref_out[rw, efcid] += alpha * ctx_jv_in[rw, efcid]

      if wp.static(UPDATE_EFC):
        jaref = ctx_Jaref_out[rw, efcid]
        efc_D = efc_D_in[rw, efcid]
        force = -efc_D * jaref
        state = int(types.ConstraintState.QUADRATIC.value)
        if efcid >= ne + nf:
          if jaref >= 0.0:
            force = 0.0
            state = int(types.ConstraintState.SATISFIED.value)
        elif efcid >= ne:
          # IEEE division as in _eval_constraint, outside this fast-math module
          frictionloss = efc_frictionloss_in[rw, efcid]
          rf = _div_rn(frictionloss, wp.where(efc_D != 0.0, efc_D, types.MJ_MINVAL))
          if jaref <= -rf:
            force = frictionloss
            state = int(types.ConstraintState.LINEARNEG.value)
          elif jaref >= rf:
            force = -frictionloss
            state = int(types.ConstraintState.LINEARPOS.value)
        efc_force_out[rw, efcid] = force
        efc_state_out[rw, efcid] = state

    if wp.static(HAS_PRESSURE):
      for v in range(tid, pressure.nflexvert, wp.block_dim()):
        pressure_Jaref_out[dw, v] += alpha * pressure.Jp[dw, v]

    if tid == 0:
      ctx_improvement_out[worldid] = improvement
      ctx_alpha_out[worldid] = alpha
      if wp.static(ISLAND):
        # an iteration; the change flags are read by now, for the island megakernel to set at the
        # new point; the gradient is grad_scale times the stored one while the states hold
        problems.niter[worldid] += 1
        problems.changed[worldid] = False
        # a step that is rounding noise counts as a change, as ls_exhausted for a world
        problems.state_changed[worldid] = wp.abs(alpha) < noise_floor
        problems.grad_scale[worldid] -= alpha
      if wp.static(INCREMENTAL and not ISLAND):
        ctx_ls_exhausted_out[worldid] = wp.abs(alpha) < noise_floor
      if not ls_converged:
        if wp.static(bool(warn_overflow & OverflowType.LS_ITERATIONS)):
          wp.printf(
            "linesearch iterations limit reached - please increase ls_iterations beyond %u\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.LS_ITERATIONS (or = 0 for all)\n",
            wp.static(LS_ITERATIONS),
          )
        wp.atomic_or(overflow_out, dw, int(OverflowType.LS_ITERATIONS.value))  # kernel_analyzer: ignore[atomic]

  return linesearch_iterative_kernel_fn


@cache_kernel
def _linesearch_iterative_kernel(
  ls_iterations: int,
  cone_type: types.ConeType,
  fuse_jv: bool,
  is_sparse: bool,
  incremental: bool,
  warn_overflow: int,
  is_discrete: bool,
  update_efc: bool,
  newton: bool,
  has_pressure: bool = False,
):
  linesearch_iterative_kernel_fn = linesearch_iterative_kernel_func(
    ls_iterations,
    cone_type,
    fuse_jv,
    is_sparse,
    incremental,
    warn_overflow,
    is_discrete,
    update_efc,
    newton,
    False,
    has_pressure,
  )

  # fast math only approximates div/sqrt here; keep transcendentals out of this kernel
  @wp.kernel(module="unique", enable_backward=False, grid_stride=True, module_options={"fast_math": True})
  def kernel(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_ls_tolerance: wp.array[float],
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    nacon_in: wp.array[int],
    # In:
    ctx_inertia_scale_in: wp.array[float],
    ctx_grad_scale_in: wp.array[float],
    ctx_newton_decrement_in: wp.array[float],
    ctx_search_unchanged_in: wp.array[bool],
    ctx_Jaref_in: wp.array2d[float],
    ctx_search_in: wp.array2d[float],
    ctx_search_dot_in: wp.array[float],
    ctx_mv_in: wp.array2d[float],
    ctx_jv_in: wp.array2d[float],
    ctx_quad_in: wp.array2d[wp.vec3],
    ctx_done_in: wp.array[bool],
    problems: IslandProblems,
    pressure: PressureLinesearch,
    # Data out:
    qacc_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    efc_Ma_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    ctx_Jaref_out: wp.array2d[float],
    ctx_jv_out: wp.array2d[float],
    ctx_quad_out: wp.array2d[wp.vec3],
    ctx_improvement_out: wp.array[float],
    ctx_alpha_out: wp.array[float],
    ctx_ls_exhausted_out: wp.array[bool],
    pressure_Jaref_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    linesearch_iterative_kernel_fn(
      nv,
      opt_tolerance,
      opt_ls_tolerance,
      opt_impratio_invsqrt,
      ne_in,
      nf_in,
      nefc_in,
      qfrc_smooth_in,
      contact_friction_in,
      contact_dim_in,
      contact_efc_address_in,
      efc_type_in,
      efc_id_in,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_D_in,
      efc_frictionloss_in,
      njmax_in,
      nacon_in,
      worldid,
      tid,
      ctx_inertia_scale_in,
      ctx_grad_scale_in,
      ctx_newton_decrement_in,
      ctx_search_unchanged_in,
      ctx_Jaref_in,
      ctx_search_in,
      ctx_search_dot_in,
      ctx_mv_in,
      ctx_jv_in,
      ctx_quad_in,
      ctx_done_in,
      problems,
      pressure,
      qacc_out,
      efc_force_out,
      efc_state_out,
      efc_Ma_out,
      overflow_out,
      ctx_Jaref_out,
      ctx_jv_out,
      ctx_quad_out,
      ctx_improvement_out,
      ctx_alpha_out,
      ctx_ls_exhausted_out,
      pressure_Jaref_out,
    )

  return kernel


def _make_pressure_linesearch(m: types.Model, ctx: SolverContext) -> PressureLinesearch:
  """Populates a read-only PressureLinesearch struct from SolverContext."""
  pressure_ls = PressureLinesearch()
  if ctx.pressure is not None:
    pressure_ls.nflexvert = m.nflexvert
    pressure_ls.D = ctx.pressure.D
    pressure_ls.Jaref = ctx.pressure.Jaref
    pressure_ls.Jp = ctx.pressure.Jp
  return pressure_ls


def _linesearch_iterative(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext,
  fuse_jv: bool,
  tolerance: wp.array[float] | None = None,
):
  """Iterative linesearch with parallel reductions over efc rows and dofs.

  Args:
    m: Model.
    d: Data.
    ctx: SolverContext.
    fuse_jv: Whether jv is computed in-kernel (True) or pre-computed (False).
    tolerance: Optional per-world tolerance override array.
  """
  is_discrete = m.opt.integrator == types.IntegratorType.DISCRETE
  # zeroing sleeping dofs breaks H @ search = -grad
  newton = (not _use_cg(m)) and not (is_discrete and (m.opt.enableflags & types.EnableBit.SLEEP))
  has_pressure = ctx.pressure is not None
  pressure_ls = _make_pressure_linesearch(m, ctx)
  tol = m.opt.tolerance if tolerance is None else tolerance
  wp.launch_tiled(
    _linesearch_iterative_kernel(
      m.opt.ls_iterations,
      m.opt.cone,
      fuse_jv,
      m.is_sparse,
      _use_incremental(m, ctx),
      int(m.opt.warn_overflow),
      is_discrete,
      _linesearch_update_efc(m, d),
      newton,
      has_pressure,
    ),
    dim=d.nworld,
    inputs=[
      m.nv,
      tol,
      m.opt.ls_tolerance,
      m.opt.impratio_invsqrt,
      d.ne,
      d.nf,
      d.nefc,
      d.qfrc_smooth,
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
      d.efc.frictionloss,
      d.njmax,
      d.nacon,
      ctx.inertia_scale,
      ctx.grad_scale,
      ctx.newton_decrement,
      ctx.search_unchanged,
      ctx.Jaref,
      ctx.search,
      ctx.search_dot,
      ctx.mv,
      ctx.jv,
      ctx.quad,
      ctx.done,
      IslandProblems(),
      pressure_ls,
    ],
    outputs=[
      d.qacc,
      d.efc.force,
      d.efc.state,
      d.efc.Ma,
      d.overflow,
      ctx.Jaref,
      ctx.jv,
      ctx.quad,
      ctx.improvement,
      ctx.alpha,
      ctx.ls_exhausted,
      ctx.pressure.Jaref if has_pressure else ctx.Jaref,
    ],
    block_dim=m.block_dim.linesearch_iterative,
  )


@wp.kernel
def _linesearch_zero_jv(
  # Data in:
  nefc_in: wp.array[int],
  # In:
  skip_in: wp.array[bool],
  # Out:
  ctx_jv_out: wp.array2d[float],
):
  worldid, efcid = wp.tid()

  if efcid >= nefc_in[worldid]:
    return

  if skip_in[worldid]:
    return

  ctx_jv_out[worldid, efcid] = 0.0


@cache_kernel
def _mul_jac_vec_kernel(is_sparse: bool, nv: int, dofs_per_thread: int, subtract_aref: bool, deterministic: bool = False):
  SUBTRACT_AREF = subtract_aref
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_aref_in: wp.array2d[float],
    njmax_in: int,
    # In:
    vec_in: wp.array2d[float],
    skip_in: wp.array[bool],
    efc_stride: int,
    # Out:
    out: wp.array2d[float],
  ):
    worldid, efcid, dofstart = wp.tid()
    if skip_in[worldid]:
      return
    nefc = wp.min(nefc_in[worldid], njmax_in)

    if wp.static(is_sparse):
      for efcid in range(efcid, nefc, efc_stride):
        val = _sparse_row_dot(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, vec_in)
        if wp.static(SUBTRACT_AREF):
          val -= efc_aref_in[worldid, efcid]
        out[worldid, efcid] = val
      return

    if efcid >= nefc:
      return

    val = float(0.0)
    if wp.static(dofs_per_thread >= nv):
      for i in range(wp.static(min(dofs_per_thread, nv))):
        val += efc_J_in[worldid, efcid, i] * vec_in[worldid, i]
      if wp.static(SUBTRACT_AREF):
        val -= efc_aref_in[worldid, efcid]
      out[worldid, efcid] = val
    else:
      for i in range(wp.static(dofs_per_thread)):
        ii = dofstart * wp.static(dofs_per_thread) + i
        if ii < nv:
          val += efc_J_in[worldid, efcid, ii] * vec_in[worldid, ii]
      if wp.static(SUBTRACT_AREF):
        if dofstart == 0:
          val -= efc_aref_in[worldid, efcid]
      wp.atomic_add(out, worldid, efcid, val)

  return kernel


def _mul_jac_vec(
  m: types.Model,
  d: types.Data,
  vec: wp.array2d[float],
  out: wp.array2d[float],
  skip: wp.array[bool],
  subtract_aref: bool = False,
):
  sparse = m.is_sparse
  if sparse:
    dofs_per_thread = m.nv
    threads_per_efc = 1
  else:
    dofs_per_thread = 20 if m.nv > 50 else 50
    threads_per_efc = ceil(m.nv / dofs_per_thread)

  if threads_per_efc > 1:
    wp.launch(_linesearch_zero_jv, dim=(d.nworld, d.njmax), inputs=[d.nefc, skip], outputs=[out])

  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  kernel = _mul_jac_vec_kernel(sparse, m.nv, dofs_per_thread, subtract_aref, det_atomics)
  efc_stride = efc_threads_per_world(d.nworld, d.njmax, d.qacc.device, kernel) if sparse else d.njmax
  wp.launch(
    kernel,
    dim=(d.nworld, efc_stride, threads_per_efc),
    inputs=[
      d.nefc,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.aref,
      d.njmax,
      vec,
      skip,
      efc_stride,
    ],
    outputs=[out],
  )


@wp.func
def _capstan_gather(
  # Data in:
  efc_D_in: wp.array2d[float],
  # In:
  worldid: int,
  efcid0: int,
  nbend: int,
  ctx_Jaref_in: wp.array2d[float],
  ctx_jv_in: wp.array2d[float],
) -> tuple[types.vec8, types.vec8, types.vec8]:
  """R, x0, dx of one capstan block, padded with inert bends (R = 1, x = dx = 0)."""
  R = types.vec8(1.0)
  x0 = types.vec8(0.0)
  dx = types.vec8(0.0)
  for k in range(capstan.MAX_CAP_BENDS):
    if k < nbend:
      row = efcid0 + k
      R[k] = 1.0 / wp.max(types.MJ_MINVAL, efc_D_in[worldid, row])
      x0[k] = ctx_Jaref_in[worldid, row]
      dx[k] = ctx_jv_in[worldid, row]
  return R, x0, dx


@wp.kernel(module="unique", enable_backward=False, grid_stride=False)
def _capstan_ls_setup_kernel(
  # Model:
  capblock_tendonid: wp.array[int],
  # Data in:
  ten_tref_in: wp.array2d[float],
  efc_D_in: wp.array2d[float],
  efc_force_in: wp.array2d[float],
  capblock_efcadr_in: wp.array2d[int],
  capblock_num_in: wp.array2d[int],
  capblock_beta_in: wp.array2d[types.vec8],
  capblock_weight_in: wp.array2d[types.vec9],
  # In:
  ctx_Jaref_in: wp.array2d[float],
  ctx_jv_in: wp.array2d[float],
  done_in: wp.array[bool],
  cap_sigma_in: wp.array2d[int],
  # Out:
  cap_ls_pts_out: wp.array3d[wp.vec3],
  cap_tab_n_out: wp.array2d[int],
  cap_tab_a_out: wp.array3d[float],
  cap_tab_q_out: wp.array3d[wp.vec3],
  cap_tab_sig_out: wp.array3d[int],
):
  """Exact s(alpha) along the search line as a table of pieces (one direction solve each)."""
  worldid, capid = wp.tid()
  if done_in[worldid]:
    return
  efcid0 = capblock_efcadr_in[worldid, capid]
  if efcid0 < 0:
    cap_ls_pts_out[worldid, 0, capid] = wp.vec3(0.0, 0.0, 0.0)
    cap_tab_n_out[worldid, capid] = 0
    return
  nbend = capblock_num_in[worldid, capid]
  R0, x00, dx = _capstan_gather(efc_D_in, worldid, efcid0, nbend, ctx_Jaref_in, ctx_jv_in)
  up, dn, em, eq, w, R, x0 = capstan.capstan_pad(
    nbend, capblock_beta_in[worldid, capid], capblock_weight_in[worldid, capid], R0, x00
  )
  c = capstan.capstan_tref(ten_tref_in, worldid, capblock_tendonid[capid])
  if c <= 0.0:
    cap_ls_pts_out[worldid, 0, capid] = wp.vec3(0.0, 0.0, 0.0)
    cap_tab_n_out[worldid, capid] = 1
    cap_tab_a_out[worldid, capid, 0] = 0.0
    cap_tab_a_out[worldid, capid, 1] = 1.0e30
    cap_tab_q_out[worldid, capid, 0] = wp.vec3(0.0, 0.0, 0.0)
    cap_tab_sig_out[worldid, capid, 0] = eq
    return
  sig = cap_sigma_in[worldid, capid]
  if sig < 0:
    # unsettled face: skip the line table so trial steps go to capstan_line_walk
    f0 = types.vec8(0.0)
    for k in range(capstan.MAX_CAP_BENDS):
      if k < nbend:
        f0[k] = efc_force_in[worldid, efcid0 + k]
    s0 = wp.max(0.0, capstan.capstan_cost(R, x0, f0))
    sp0 = -wp.dot(dx, f0)
    cap_ls_pts_out[worldid, 0, capid] = wp.vec3(s0, sp0, 0.0)
    cap_tab_n_out[worldid, capid] = 0
    return
  # _update_constraint_capstan sets cap_sigma = -1 on failed projection,
  # so sig >= 0 guarantees _face_ok
  T, f, lam, u, _face_ok = capstan.capstan_face(sig, up, dn, em, w, c, R, x0)
  mu = capstan.capstan_multipliers(sig, up, dn, w, R, x0, T, f, lam, u)
  a = float(0.0)
  ds = float(0.0)  # s(a) - s(0) at the piece start, accumulated exactly along the pieces
  n = int(0)
  alive = bool(True)
  while n < capstan.MAX_CAP_PIECES and alive:
    xa = x0 + a * dx
    tstep, sig_n, T_n, f_n, lam_n, mu_n, u_n, df = capstan.capstan_line_piece(
      up, dn, em, w, c, R, xa, dx, sig, T, f, lam, mu, u
    )
    q1 = -wp.dot(dx, f)
    q2_raw = -wp.dot(dx, df)
    if tstep < 0.0:
      if n == 0:
        s0 = wp.max(0.0, capstan.capstan_cost(R, x0, f))
        cap_ls_pts_out[worldid, 0, capid] = wp.vec3(s0, q1, 0.0)
      alive = False
    else:
      q = wp.vec3(ds, q1, wp.max(0.0, q2_raw))
      cap_tab_a_out[worldid, capid, n] = a
      cap_tab_q_out[worldid, capid, n] = q
      cap_tab_sig_out[worldid, capid, n] = sig
      if n == 0:
        s0 = wp.max(0.0, capstan.capstan_cost(R, x0, f))
        cap_ls_pts_out[worldid, 0, capid] = wp.vec3(s0, q[1], q[2])
      n += 1
      if tstep >= 1.0e29:
        alive = False
        cap_tab_a_out[worldid, capid, n] = 1.0e30
      else:
        a_n = a + tstep
        ds_n = ds + tstep * (q[1] + 0.5 * tstep * q[2])
        cap_tab_a_out[worldid, capid, n] = a_n
        # steps beyond a = 4 are rare: leave them to the exact fallback instead of more pieces
        if a_n >= 4.0 or sig_n < 0:
          alive = False
        else:
          a = a_n
          ds = ds_n
          sig = sig_n
          T = T_n
          f = f_n
          lam = lam_n
          mu = mu_n
          u = u_n
  cap_tab_n_out[worldid, capid] = n


@wp.func
def _capstan_tab_piece(
  # In:
  worldid: int,
  capid: int,
  alpha: float,
  cap_tab_n_in: wp.array2d[int],
  cap_tab_a_in: wp.array3d[float],
) -> int:
  """Piece of the exact line table containing alpha, or -1 if alpha is off the table."""
  n = cap_tab_n_in[worldid, capid]
  if n <= 0 or alpha < 0.0:
    return -1
  k = int(0)
  for kk in range(1, capstan.MAX_CAP_PIECES):
    if kk < n:
      if alpha >= cap_tab_a_in[worldid, capid, kk]:
        k = kk
  a_hi = cap_tab_a_in[worldid, capid, k + 1]
  if a_hi >= 1.0e29 or alpha < a_hi:
    return k
  return -1


@wp.func
def _capstan_tab_value(
  # In:
  worldid: int,
  capid: int,
  pt: int,
  alpha: float,
  cap_tab_n_in: wp.array2d[int],
  cap_tab_a_in: wp.array3d[float],
  cap_tab_q_in: wp.array3d[wp.vec3],
  cap_ls_pts_in: wp.array3d[wp.vec3],
) -> wp.vec3:
  """(s, s', s'') of a capstan block at alpha: exact table piece, or the fallback projection."""
  k = _capstan_tab_piece(worldid, capid, alpha, cap_tab_n_in, cap_tab_a_in)
  if k < 0:
    return cap_ls_pts_in[worldid, pt, capid]
  q = cap_tab_q_in[worldid, capid, k]
  d = alpha - cap_tab_a_in[worldid, capid, k]
  return wp.vec3(q[0] + d * (q[1] + 0.5 * d * q[2]), q[1] + d * q[2], q[2])


@wp.kernel(module="unique", enable_backward=False)
def _capstan_ls_fallback_kernel(
  # Model:
  capblock_tendonid: wp.array[int],
  # Data in:
  ten_tref_in: wp.array2d[float],
  efc_D_in: wp.array2d[float],
  capblock_efcadr_in: wp.array2d[int],
  capblock_num_in: wp.array2d[int],
  capblock_beta_in: wp.array2d[types.vec8],
  capblock_weight_in: wp.array2d[types.vec9],
  # In:
  ctx_Jaref_in: wp.array2d[float],
  ctx_jv_in: wp.array2d[float],
  cap_ls_alpha_in: wp.array2d[float],
  done_in: wp.array[bool],
  cap_sigma_in: wp.array2d[int],
  cap_tab_n_in: wp.array2d[int],
  cap_tab_a_in: wp.array3d[float],
  cap_tab_q_in: wp.array3d[wp.vec3],
  cap_tab_sig_in: wp.array3d[int],
  # Out:
  cap_ls_pts_out: wp.array3d[wp.vec3],
):
  """Exact (s(alpha) - s(0), s', s'') at trial steps off the table (rare), by walking pieces."""
  worldid, capid, pt = wp.tid()
  if done_in[worldid]:
    return
  efcid0 = capblock_efcadr_in[worldid, capid]
  alpha = cap_ls_alpha_in[worldid, pt]
  if efcid0 < 0:
    cap_ls_pts_out[worldid, pt, capid] = wp.vec3(0.0, 0.0, 0.0)
    return
  if _capstan_tab_piece(worldid, capid, alpha, cap_tab_n_in, cap_tab_a_in) >= 0:
    return
  nbend = capblock_num_in[worldid, capid]
  R, x0, dx = _capstan_gather(efc_D_in, worldid, efcid0, nbend, ctx_Jaref_in, ctx_jv_in)
  n = cap_tab_n_in[worldid, capid]
  up, dn, em, eq, w, Rp, xp = capstan.capstan_pad(
    nbend, capblock_beta_in[worldid, capid], capblock_weight_in[worldid, capid], R, x0
  )
  c = capstan.capstan_tref(ten_tref_in, worldid, capblock_tendonid[capid])
  val = wp.vec3(0.0, 0.0, 0.0)
  if c > 0.0:
    # walk from alpha = 0 backward, or forward from the end of the table
    a_s = float(0.0)
    ds_s = float(0.0)
    guess = cap_sigma_in[worldid, capid]
    if alpha >= 0.0 and n > 0:
      a_end = cap_tab_a_in[worldid, capid, n]
      q = cap_tab_q_in[worldid, capid, n - 1]
      t = a_end - cap_tab_a_in[worldid, capid, n - 1]
      a_s = a_end
      ds_s = q[0] + t * (q[1] + 0.5 * t * q[2])
      guess = cap_tab_sig_in[worldid, capid, n - 1]
    val = capstan.capstan_line_walk(up, dn, em, eq, w, c, Rp, xp, dx, a_s, ds_s, guess, alpha)
  cap_ls_pts_out[worldid, pt, capid] = val


@cache_kernel
def _capstan_ls_p0_kernel(cone_type: types.ConeType, is_discrete: bool, has_pressure: bool = False):
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  IS_DISCRETE = is_discrete
  HAS_PRESSURE = has_pressure

  if IS_ELLIPTIC:
    _compute_efc_eval_pt_alpha_zero = _compute_efc_eval_pt_alpha_zero_elliptic
  else:
    _compute_efc_eval_pt_alpha_zero = _compute_efc_eval_pt_alpha_zero_pyramidal

  @wp.kernel(module="unique", enable_backward=False, grid_stride=True, module_options={"fast_math": True})
  def kernel(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_ls_tolerance: wp.array[float],
    opt_impratio_invsqrt: wp.array[float],
    ncapblock: int,
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    njmax_in: int,
    nacon_in: wp.array[int],
    # In:
    ctx_inertia_scale_in: wp.array[float],
    ctx_Jaref_in: wp.array2d[float],
    ctx_search_in: wp.array2d[float],
    ctx_search_dot_in: wp.array[float],
    ctx_mv_in: wp.array2d[float],
    ctx_jv_in: wp.array2d[float],
    ctx_done_in: wp.array[bool],
    cap_ls_pts_in: wp.array3d[wp.vec3],
    pressure: PressureLinesearch,
    # Out:
    ctx_quad_out: wp.array2d[wp.vec3],
    ctx_improvement_out: wp.array[float],
    ctx_alpha_out: wp.array[float],
    cap_ls_alpha_out: wp.array2d[float],
    cap_ls_done_out: wp.array[bool],
    cap_ls_converged_out: wp.array[bool],
    cap_ls_iter_out: wp.array[int],
    cap_ls_quad_gauss_out: wp.array[wp.vec3],
    cap_ls_p0_delta_out: wp.array[wp.vec3],
    cap_ls_gtol_out: wp.array[float],
  ):
    worldid, tid = wp.tid()
    if ctx_done_in[worldid]:
      if tid == 0:
        cap_ls_done_out[worldid] = True
        cap_ls_converged_out[worldid] = True
      return

    nefc = wp.min(njmax_in, nefc_in[worldid])
    ne = wp.min(nefc, ne_in[worldid])
    nf = nf_in[worldid]

    if wp.static(IS_ELLIPTIC):
      impratio_invsqrt = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
      nacon = wp.min(
        nacon_in[0],
        wp.min(
          contact_efc_address_in.shape[0],
          wp.min(contact_friction_in.shape[0], contact_dim_in.shape[0]),
        ),
      )
      for efcid in range(tid, nefc, wp.block_dim()):
        if efc_type_in[worldid, efcid] == types.ConstraintType.CONTACT_ELLIPTIC:
          conid = efc_id_in[worldid, efcid]
          if conid >= 0 and conid < nacon:
            efcid0 = contact_efc_address_in[conid, 0]
            if efcid == efcid0:
              mu_scale = impratio_invsqrt
              if wp.static(IS_DISCRETE):
                efcid1 = contact_efc_address_in[conid, 1]
                if efcid1 >= 0 and efcid1 < nefc:
                  mu_scale = elliptic_mu_scale(efc_D_in[worldid, efcid], efc_D_in[worldid, efcid1])
              _prepare_elliptic_contact_quad(
                contact_friction_in,
                contact_dim_in,
                contact_efc_address_in,
                efc_D_in,
                worldid,
                efcid,
                conid,
                mu_scale,
                ctx_Jaref_in,
                ctx_jv_in,
                ctx_quad_out,
              )
      tile_sync()

    tolerance = opt_tolerance[worldid % opt_tolerance.shape[0]]
    ls_tolerance = opt_ls_tolerance[worldid % opt_ls_tolerance.shape[0]]
    snorm = wp.sqrt(ctx_search_dot_in[worldid])
    gtol = tolerance * ls_tolerance * snorm / ctx_inertia_scale_in[worldid]

    local_gauss = wp.vec2(0.0)
    for dofid in range(tid, nv, wp.block_dim()):
      search = ctx_search_in[worldid, dofid]
      local_gauss += wp.vec2(
        search * (efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid]),
        0.5 * search * ctx_mv_in[worldid, dofid],
      )
    for efcid in range(tid, ne, wp.block_dim()):
      jv = ctx_jv_in[worldid, efcid]
      jvD = jv * efc_D_in[worldid, efcid]
      local_gauss += wp.vec2(jvD * ctx_Jaref_in[worldid, efcid], 0.5 * jv * jvD)
    gauss_reduced = wp.tile_reduce(wp.add, wp.tile(local_gauss, preserve_type=True))[0]
    ctx_quad_gauss = wp.vec3(0.0, gauss_reduced[0], gauss_reduced[1])

    local_p0 = wp.vec3(0.0)
    for efcid in range(ne + tid, nefc, wp.block_dim()):
      efc_type = efc_type_in[worldid, efcid]
      if efc_type == types.ConstraintType.FRICTION_CAPSTAN:
        continue
      if wp.static(IS_ELLIPTIC):
        efc_id = 0
        contact_friction = types.vec5(0.0)
        efc_addr0 = int(0)
        mu_scale = impratio_invsqrt
        ctx_quad = wp.vec3(0.0)
        quad1 = wp.vec3(0.0)
        quad2 = wp.vec3(0.0)
        if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
          efc_id = efc_id_in[worldid, efcid]
          if efc_id < 0 or efc_id >= nacon:
            continue
          efc_addr0 = contact_efc_address_in[efc_id, 0]
          if efcid != efc_addr0:
            continue
          contact_friction = contact_friction_in[efc_id]
          efc_addr1 = contact_efc_address_in[efc_id, 1]
          efc_addr2 = contact_efc_address_in[efc_id, 2]
          ctx_quad = ctx_quad_out[worldid, efcid]
          if efc_addr1 >= 0 and efc_addr1 < nefc:
            quad1 = ctx_quad_out[worldid, efc_addr1]
            if wp.static(IS_DISCRETE):
              mu_scale = elliptic_mu_scale(efc_D_in[worldid, efcid], efc_D_in[worldid, efc_addr1])
          if efc_addr2 >= 0 and efc_addr2 < nefc:
            quad2 = ctx_quad_out[worldid, efc_addr2]
        local_p0 += _compute_efc_eval_pt_alpha_zero(
          efcid,
          ne,
          nf,
          mu_scale,
          efc_type,
          efc_D_in[worldid],
          efc_frictionloss_in[worldid],
          ctx_Jaref_in[worldid, efcid],
          ctx_jv_in[worldid, efcid],
          ctx_quad,
          contact_friction,
          efc_addr0,
          quad1,
          quad2,
        )
      else:
        local_p0 += _compute_efc_eval_pt_alpha_zero(
          efcid,
          ne,
          nf,
          efc_D_in[worldid, efcid],
          efc_frictionloss_in[worldid],
          ctx_Jaref_in[worldid, efcid],
          ctx_jv_in[worldid, efcid],
        )

    for capid in range(tid, ncapblock, wp.block_dim()):
      local_p0 += cap_ls_pts_in[worldid, 0, capid]

    if wp.static(HAS_PRESSURE):
      for v in range(tid, pressure.nflexvert, wp.block_dim()):
        local_p0 += _pressure_eval_pt_alpha_zero(pressure.D[worldid, v], pressure.Jaref[worldid, v], pressure.Jp[worldid, v])

    rows = wp.tile_reduce(wp.add, wp.tile(local_p0, preserve_type=True))[0]

    if tid == 0:
      p0 = wp.vec3(ctx_quad_gauss[0], ctx_quad_gauss[1], 2.0 * ctx_quad_gauss[2]) + rows
      p0_delta = wp.vec3(0.0, p0[1], p0[2])
      gtol_accept, _noise_floor, ls_converged = _linesearch_tolerances(p0, rows[0], rows[2], ctx_quad_gauss[1], gtol)
      lo_alpha_in = -math.safe_div(p0[1], p0[2])

      cap_ls_quad_gauss_out[worldid] = ctx_quad_gauss
      cap_ls_p0_delta_out[worldid] = p0_delta
      cap_ls_gtol_out[worldid] = gtol_accept
      cap_ls_alpha_out[worldid, 0] = lo_alpha_in
      ctx_alpha_out[worldid] = 0.0
      ctx_improvement_out[worldid] = 0.0
      cap_ls_done_out[worldid] = ls_converged
      cap_ls_converged_out[worldid] = ls_converged
      cap_ls_iter_out[worldid] = 0

  return kernel


@cache_kernel
def _capstan_ls_init_bracket_kernel(
  ls_iterations: int, cone_type: types.ConeType, is_discrete: bool, has_pressure: bool = False
):
  LS_ITERATIONS = ls_iterations
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  IS_DISCRETE = is_discrete
  HAS_PRESSURE = has_pressure

  if IS_ELLIPTIC:
    _compute_efc_eval_pt = _compute_efc_eval_pt_elliptic
  else:
    _compute_efc_eval_pt = _compute_efc_eval_pt_pyramidal

  @wp.kernel(module="unique", enable_backward=False, grid_stride=True, module_options={"fast_math": True})
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    ncapblock: int,
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    nacon_in: wp.array[int],
    # In:
    ctx_Jaref_in: wp.array2d[float],
    ctx_jv_in: wp.array2d[float],
    ctx_quad_in: wp.array2d[wp.vec3],
    cap_ls_pts_in: wp.array3d[wp.vec3],
    cap_tab_n_in: wp.array2d[int],
    cap_tab_a_in: wp.array3d[float],
    cap_tab_q_in: wp.array3d[wp.vec3],
    cap_ls_quad_gauss_in: wp.array[wp.vec3],
    cap_ls_gtol_in: wp.array[float],
    cap_ls_p0_delta_in: wp.array[wp.vec3],
    pressure: PressureLinesearch,
    # Out:
    ctx_alpha_out: wp.array[float],
    ctx_improvement_out: wp.array[float],
    cap_ls_alpha_out: wp.array2d[float],
    cap_ls_done_out: wp.array[bool],
    cap_ls_converged_out: wp.array[bool],
    cap_ls_lo_out: wp.array[wp.vec3],
    cap_ls_hi_out: wp.array[wp.vec3],
    cap_ls_bracket_alpha_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    if cap_ls_done_out[worldid]:
      return

    nefc = wp.min(njmax_in, nefc_in[worldid])
    ne = wp.min(nefc, ne_in[worldid])
    nf = nf_in[worldid]
    lo_alpha_in = cap_ls_alpha_out[worldid, 0]
    impratio_invsqrt = float(0.0)
    nacon = int(0)
    if wp.static(IS_ELLIPTIC):
      impratio_invsqrt = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
      nacon = wp.min(nacon_in[0], wp.min(contact_efc_address_in.shape[0], contact_friction_in.shape[0]))

    local_lo_in = wp.vec3(0.0)
    for efcid in range(ne + tid, nefc, wp.block_dim()):
      efc_type = efc_type_in[worldid, efcid]
      if efc_type == types.ConstraintType.FRICTION_CAPSTAN:
        continue
      if wp.static(IS_ELLIPTIC):
        efc_id = 0
        contact_friction = types.vec5(0.0)
        efc_addr0 = int(0)
        mu_scale = impratio_invsqrt
        ctx_quad = wp.vec3(0.0)
        quad1 = wp.vec3(0.0)
        quad2 = wp.vec3(0.0)
        if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
          efc_id = efc_id_in[worldid, efcid]
          if efc_id < 0 or efc_id >= nacon:
            continue
          efc_addr0 = contact_efc_address_in[efc_id, 0]
          if efcid != efc_addr0:
            continue
          contact_friction = contact_friction_in[efc_id]
          efc_addr1 = contact_efc_address_in[efc_id, 1]
          efc_addr2 = contact_efc_address_in[efc_id, 2]
          ctx_quad = ctx_quad_in[worldid, efcid]
          if efc_addr1 >= 0 and efc_addr1 < nefc:
            quad1 = ctx_quad_in[worldid, efc_addr1]
            if wp.static(IS_DISCRETE):
              mu_scale = elliptic_mu_scale(efc_D_in[worldid, efcid], efc_D_in[worldid, efc_addr1])
          if efc_addr2 >= 0 and efc_addr2 < nefc:
            quad2 = ctx_quad_in[worldid, efc_addr2]
        pt = _compute_efc_eval_pt(
          efcid,
          lo_alpha_in,
          ne,
          nf,
          mu_scale,
          efc_type,
          efc_D_in[worldid],
          efc_frictionloss_in[worldid],
          ctx_Jaref_in[worldid, efcid],
          ctx_jv_in[worldid, efcid],
          ctx_quad,
          contact_friction,
          efc_addr0,
          quad1,
          quad2,
        )
      else:
        pt = _compute_efc_eval_pt(
          efcid,
          lo_alpha_in,
          ne,
          nf,
          efc_D_in[worldid, efcid],
          efc_frictionloss_in[worldid],
          ctx_Jaref_in[worldid, efcid],
          ctx_jv_in[worldid, efcid],
        )
      local_lo_in += wp.vec3(pt[0], pt[1], pt[2])

    for capid in range(tid, ncapblock, wp.block_dim()):
      local_lo_in += _capstan_tab_value(worldid, capid, 0, lo_alpha_in, cap_tab_n_in, cap_tab_a_in, cap_tab_q_in, cap_ls_pts_in)

    if wp.static(HAS_PRESSURE):
      for v in range(tid, pressure.nflexvert, wp.block_dim()):
        local_lo_in += _pressure_eval_pt_shifted(
          pressure.D[worldid, v], pressure.Jaref[worldid, v], pressure.Jp[worldid, v], lo_alpha_in
        )

    lo_in_sum = wp.tile_reduce(wp.add, wp.tile(local_lo_in, preserve_type=True))[0]

    if tid == 0:
      lo_in = _eval_pt(cap_ls_quad_gauss_in[worldid], lo_alpha_in) + lo_in_sum
      gtol_accept = cap_ls_gtol_in[worldid]
      if wp.abs(lo_in[1]) < gtol_accept and lo_in[0] < 0.0:
        cap_ls_done_out[worldid] = True
        cap_ls_converged_out[worldid] = True
        ctx_alpha_out[worldid] = lo_alpha_in
        ctx_improvement_out[worldid] = -lo_in[0]
      elif wp.static(LS_ITERATIONS <= 0):
        cap_ls_done_out[worldid] = True
        cap_ls_converged_out[worldid] = False
      else:
        lo, lo_alpha, hi, hi_alpha = _linesearch_bracket_start(cap_ls_p0_delta_in[worldid], lo_in, lo_alpha_in)
        lo_next_alpha, hi_next_alpha, mid_alpha = _ls_next_alphas(lo, lo_alpha, hi, hi_alpha)
        cap_ls_lo_out[worldid] = lo
        cap_ls_hi_out[worldid] = hi
        cap_ls_bracket_alpha_out[worldid, 0] = lo_alpha
        cap_ls_bracket_alpha_out[worldid, 1] = hi_alpha
        cap_ls_alpha_out[worldid, 0] = lo_next_alpha
        cap_ls_alpha_out[worldid, 1] = hi_next_alpha
        cap_ls_alpha_out[worldid, 2] = mid_alpha

  return kernel


@cache_kernel
def _capstan_ls_zoom_kernel(
  ls_iterations: int, cone_type: types.ConeType, is_discrete: bool, fused: bool, has_pressure: bool = False
):
  LS_ITERATIONS = ls_iterations
  IS_ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  IS_DISCRETE = is_discrete
  FUSED = fused
  HAS_PRESSURE = has_pressure
  MAX_STEPS = ls_iterations if fused else 1

  if IS_ELLIPTIC:
    _compute_efc_eval_pt_3alphas = _compute_efc_eval_pt_3alphas_elliptic
  else:
    _compute_efc_eval_pt_3alphas = _compute_efc_eval_pt_3alphas_pyramidal

  @wp.kernel(module="unique", enable_backward=False, grid_stride=True, module_options={"fast_math": True})
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    ncapblock: int,
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    nacon_in: wp.array[int],
    capblock_efcadr_in: wp.array2d[int],
    # In:
    ctx_Jaref_in: wp.array2d[float],
    ctx_jv_in: wp.array2d[float],
    ctx_quad_in: wp.array2d[wp.vec3],
    cap_ls_pts_in: wp.array3d[wp.vec3],
    cap_tab_n_in: wp.array2d[int],
    cap_tab_a_in: wp.array3d[float],
    cap_tab_q_in: wp.array3d[wp.vec3],
    cap_ls_quad_gauss_in: wp.array[wp.vec3],
    cap_ls_gtol_in: wp.array[float],
    pressure: PressureLinesearch,
    # Out:
    ctx_alpha_out: wp.array[float],
    ctx_improvement_out: wp.array[float],
    cap_ls_alpha_out: wp.array2d[float],
    cap_ls_done_out: wp.array[bool],
    cap_ls_converged_out: wp.array[bool],
    cap_ls_lo_out: wp.array[wp.vec3],
    cap_ls_hi_out: wp.array[wp.vec3],
    cap_ls_bracket_alpha_out: wp.array2d[float],
    cap_ls_nsolving_out: wp.array[int],
    cap_ls_iter_out: wp.array[int],
  ):
    worldid, tid = wp.tid()
    if cap_ls_done_out[worldid]:
      return

    nefc = wp.min(njmax_in, nefc_in[worldid])
    ne = wp.min(nefc, ne_in[worldid])
    nf = nf_in[worldid]
    impratio_invsqrt = float(0.0)
    nacon = int(0)
    if wp.static(IS_ELLIPTIC):
      impratio_invsqrt = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
      nacon = wp.min(nacon_in[0], wp.min(contact_efc_address_in.shape[0], contact_friction_in.shape[0]))
    lo_next_alpha = cap_ls_alpha_out[worldid, 0]
    hi_next_alpha = cap_ls_alpha_out[worldid, 1]
    mid_alpha = cap_ls_alpha_out[worldid, 2]
    if wp.static(FUSED):
      lo = cap_ls_lo_out[worldid]
      hi = cap_ls_hi_out[worldid]
      lo_alpha = cap_ls_bracket_alpha_out[worldid, 0]
      hi_alpha = cap_ls_bracket_alpha_out[worldid, 1]
      gtol_accept = cap_ls_gtol_in[worldid]
      quad_gauss = cap_ls_quad_gauss_in[worldid]
      ls_it = cap_ls_iter_out[worldid]
    done = bool(False)
    converged_out = bool(False)

    for _ in range(MAX_STEPS):
      if wp.static(FUSED):
        # escape to the per-iteration loop if any trial step is off a capstan table
        local_miss = int(0)
        for capid in range(tid, ncapblock, wp.block_dim()):
          if capblock_efcadr_in[worldid, capid] >= 0:
            if _capstan_tab_piece(worldid, capid, lo_next_alpha, cap_tab_n_in, cap_tab_a_in) < 0:
              local_miss += 1
            if _capstan_tab_piece(worldid, capid, hi_next_alpha, cap_tab_n_in, cap_tab_a_in) < 0:
              local_miss += 1
            if _capstan_tab_piece(worldid, capid, mid_alpha, cap_tab_n_in, cap_tab_a_in) < 0:
              local_miss += 1
        if wp.tile_reduce(wp.add, wp.tile(local_miss))[0] > 0:
          break

      local_lo = wp.vec3(0.0)
      local_hi = wp.vec3(0.0)
      local_mid = wp.vec3(0.0)

      for efcid in range(ne + tid, nefc, wp.block_dim()):
        efc_type = efc_type_in[worldid, efcid]
        if efc_type == types.ConstraintType.FRICTION_CAPSTAN:
          continue
        if wp.static(IS_ELLIPTIC):
          efc_id = 0
          contact_friction = types.vec5(0.0)
          efc_addr0 = int(0)
          mu_scale = impratio_invsqrt
          ctx_quad = wp.vec3(0.0)
          quad1 = wp.vec3(0.0)
          quad2 = wp.vec3(0.0)
          if efc_type == types.ConstraintType.CONTACT_ELLIPTIC:
            efc_id = efc_id_in[worldid, efcid]
            if efc_id < 0 or efc_id >= nacon:
              continue
            efc_addr0 = contact_efc_address_in[efc_id, 0]
            if efcid != efc_addr0:
              continue
            contact_friction = contact_friction_in[efc_id]
            efc_addr1 = contact_efc_address_in[efc_id, 1]
            efc_addr2 = contact_efc_address_in[efc_id, 2]
            ctx_quad = ctx_quad_in[worldid, efcid]
            if efc_addr1 >= 0 and efc_addr1 < nefc:
              quad1 = ctx_quad_in[worldid, efc_addr1]
              if wp.static(IS_DISCRETE):
                mu_scale = elliptic_mu_scale(efc_D_in[worldid, efcid], efc_D_in[worldid, efc_addr1])
            if efc_addr2 >= 0 and efc_addr2 < nefc:
              quad2 = ctx_quad_in[worldid, efc_addr2]
          r_lo, r_hi, r_mid = _compute_efc_eval_pt_3alphas(
            efcid,
            lo_next_alpha,
            hi_next_alpha,
            mid_alpha,
            ne,
            nf,
            mu_scale,
            efc_type,
            efc_D_in[worldid],
            efc_frictionloss_in[worldid],
            ctx_Jaref_in[worldid, efcid],
            ctx_jv_in[worldid, efcid],
            ctx_quad,
            contact_friction,
            efc_addr0,
            quad1,
            quad2,
          )
        else:
          r_lo, r_hi, r_mid = _compute_efc_eval_pt_3alphas(
            efcid,
            lo_next_alpha,
            hi_next_alpha,
            mid_alpha,
            ne,
            nf,
            efc_D_in[worldid, efcid],
            efc_frictionloss_in[worldid],
            ctx_Jaref_in[worldid, efcid],
            ctx_jv_in[worldid, efcid],
          )
        local_lo += r_lo
        local_hi += r_hi
        local_mid += r_mid

      for capid in range(tid, ncapblock, wp.block_dim()):
        if capblock_efcadr_in[worldid, capid] >= 0:
          local_lo += _capstan_tab_value(
            worldid, capid, 0, lo_next_alpha, cap_tab_n_in, cap_tab_a_in, cap_tab_q_in, cap_ls_pts_in
          )
          local_hi += _capstan_tab_value(
            worldid, capid, 1, hi_next_alpha, cap_tab_n_in, cap_tab_a_in, cap_tab_q_in, cap_ls_pts_in
          )
          local_mid += _capstan_tab_value(worldid, capid, 2, mid_alpha, cap_tab_n_in, cap_tab_a_in, cap_tab_q_in, cap_ls_pts_in)

      if wp.static(HAS_PRESSURE):
        for v in range(tid, pressure.nflexvert, wp.block_dim()):
          Di = pressure.D[worldid, v]
          if Di > 0.0:
            Jarefi = pressure.Jaref[worldid, v]
            Jpi = pressure.Jp[worldid, v]
            local_lo += _pressure_eval_pt_shifted(Di, Jarefi, Jpi, lo_next_alpha)
            local_hi += _pressure_eval_pt_shifted(Di, Jarefi, Jpi, hi_next_alpha)
            local_mid += _pressure_eval_pt_shifted(Di, Jarefi, Jpi, mid_alpha)

      local_combined = _ls_pack_3alphas(local_lo, local_hi, local_mid)
      result = wp.tile_reduce(wp.add, wp.tile(local_combined, preserve_type=True))[0]

      if wp.static(not FUSED):
        if tid != 0:
          return
        lo = cap_ls_lo_out[worldid]
        hi = cap_ls_hi_out[worldid]
        lo_alpha = cap_ls_bracket_alpha_out[worldid, 0]
        hi_alpha = cap_ls_bracket_alpha_out[worldid, 1]
        gtol_accept = cap_ls_gtol_in[worldid]
        quad_gauss = cap_ls_quad_gauss_in[worldid]
        ls_it = cap_ls_iter_out[worldid]

      gauss_lo, gauss_hi, gauss_mid = _eval_pt_3alphas(quad_gauss, lo_next_alpha, hi_next_alpha, mid_alpha)
      lo_next = gauss_lo + wp.vec3(result[0, 0], result[1, 0], result[2, 0])
      hi_next = gauss_hi + wp.vec3(result[0, 1], result[1, 1], result[2, 1])
      mid = gauss_mid + wp.vec3(result[0, 2], result[1, 2], result[2, 2])

      lo, lo_alpha, hi, hi_alpha, _alpha, _improvement, ls_done = _linesearch_bracket_step(
        lo, lo_alpha, hi, hi_alpha, 0.0, 0.0, lo_next, lo_next_alpha, hi_next, hi_next_alpha, mid, mid_alpha, gtol_accept
      )

      improved = lo[0] < 0.0 or hi[0] < 0.0
      lo_better = lo[0] < hi[0]
      if improved and tid == 0:
        ctx_alpha_out[worldid] = wp.where(lo_better, lo_alpha, hi_alpha)
        ctx_improvement_out[worldid] = -wp.where(lo_better, lo[0], hi[0])

      ls_it += 1
      if ls_done:
        done = True
        converged_out = True
        break
      if ls_it >= wp.static(LS_ITERATIONS):
        done = True
        break
      lo_next_alpha, hi_next_alpha, mid_alpha = _ls_next_alphas(lo, lo_alpha, hi, hi_alpha)

    if tid == 0:
      cap_ls_iter_out[worldid] = ls_it
      if done:
        cap_ls_done_out[worldid] = True
        cap_ls_converged_out[worldid] = converged_out
      else:
        cap_ls_lo_out[worldid] = lo
        cap_ls_hi_out[worldid] = hi
        cap_ls_bracket_alpha_out[worldid, 0] = lo_alpha
        cap_ls_bracket_alpha_out[worldid, 1] = hi_alpha
        cap_ls_alpha_out[worldid, 0] = lo_next_alpha
        cap_ls_alpha_out[worldid, 1] = hi_next_alpha
        cap_ls_alpha_out[worldid, 2] = mid_alpha
        wp.atomic_add(cap_ls_nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]

  return kernel


@cache_kernel
def _capstan_ls_finalize_kernel(warn_overflow: int, ls_iterations: int, has_pressure: bool = False):
  LS_ITERATIONS = ls_iterations
  HAS_PRESSURE = has_pressure

  @wp.kernel(module="unique", enable_backward=False, grid_stride=True)
  def kernel(
    # Model:
    nv: int,
    # Data in:
    nefc_in: wp.array[int],
    njmax_in: int,
    # In:
    ctx_search_in: wp.array2d[float],
    ctx_mv_in: wp.array2d[float],
    ctx_jv_in: wp.array2d[float],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    cap_ls_converged_in: wp.array[bool],
    pressure: PressureLinesearch,
    # Data out:
    qacc_out: wp.array2d[float],
    efc_Ma_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    ctx_Jaref_out: wp.array2d[float],
    pressure_Jaref_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()
    if ctx_done_in[worldid]:
      return

    alpha = ctx_alpha_in[worldid]
    nefc = wp.min(njmax_in, nefc_in[worldid])
    for dofid in range(tid, nv, wp.block_dim()):
      qacc_out[worldid, dofid] += alpha * ctx_search_in[worldid, dofid]
      efc_Ma_out[worldid, dofid] += alpha * ctx_mv_in[worldid, dofid]
    for efcid in range(tid, nefc, wp.block_dim()):
      ctx_Jaref_out[worldid, efcid] += alpha * ctx_jv_in[worldid, efcid]
    if wp.static(HAS_PRESSURE):
      for v in range(tid, pressure.nflexvert, wp.block_dim()):
        pressure_Jaref_out[worldid, v] += alpha * pressure.Jp[worldid, v]

    if tid == 0:
      if not cap_ls_converged_in[worldid]:
        if wp.static(bool(warn_overflow & OverflowType.LS_ITERATIONS)):
          wp.printf(
            "linesearch iterations limit reached - please increase ls_iterations beyond %u\n"
            "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.LS_ITERATIONS (or = 0 for all)\n",
            wp.static(LS_ITERATIONS),
          )
        wp.atomic_or(overflow_out, worldid, int(OverflowType.LS_ITERATIONS.value))  # kernel_analyzer: ignore[atomic]

  return kernel


def _linesearch_capstan(m: types.Model, d: types.Data, ctx: SolverContext, tolerance: wp.array[float] | None = None):
  """Linesearch with capstan block evaluation decoupled into a flat (nworld, ncapblock) batch."""
  is_discrete = m.opt.integrator == types.IntegratorType.DISCRETE
  ls_block_dim = m.block_dim.linesearch_iterative
  has_pressure = ctx.pressure is not None
  pressure_ls = _make_pressure_linesearch(m, ctx)

  # exact piecewise-quadratic table of each capstan block along the search line
  wp.launch(
    _capstan_ls_setup_kernel,
    dim=(d.nworld, m.ncapblock),
    inputs=[
      m.capblock_tendonid,
      d.ten_tref,
      d.efc.D,
      d.efc.force,
      d.capblock_efcadr,
      d.capblock_num,
      d.capblock_beta,
      d.capblock_weight,
      ctx.Jaref,
      ctx.jv,
      ctx.done,
      ctx.cap_sigma,
    ],
    outputs=[ctx.cap_ls_pts, ctx.cap_tab_n, ctx.cap_tab_a, ctx.cap_tab_q, ctx.cap_tab_sig],
  )

  # reduce p0 and check zero-step convergence
  wp.launch_tiled(
    _capstan_ls_p0_kernel(m.opt.cone, is_discrete, has_pressure),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.opt.tolerance if tolerance is None else tolerance,
      m.opt.ls_tolerance,
      m.opt.impratio_invsqrt,
      m.ncapblock,
      d.ne,
      d.nf,
      d.nefc,
      d.qfrc_smooth,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.frictionloss,
      d.efc.Ma,
      d.njmax,
      d.nacon,
      ctx.inertia_scale,
      ctx.Jaref,
      ctx.search,
      ctx.search_dot,
      ctx.mv,
      ctx.jv,
      ctx.done,
      ctx.cap_ls_pts,
      pressure_ls,
    ],
    outputs=[
      ctx.quad,
      ctx.improvement,
      ctx.alpha,
      ctx.cap_ls_alpha,
      ctx.cap_ls_done,
      ctx.cap_ls_converged,
      ctx.cap_ls_iter,
      ctx.cap_ls_quad_gauss,
      ctx.cap_ls_p0_delta,
      ctx.cap_ls_gtol,
    ],
    block_dim=ls_block_dim,
  )

  def _launch_fallback(num_pts: int):
    wp.launch(
      _capstan_ls_fallback_kernel,
      dim=(d.nworld, m.ncapblock, num_pts),
      inputs=[
        m.capblock_tendonid,
        d.ten_tref,
        d.efc.D,
        d.capblock_efcadr,
        d.capblock_num,
        d.capblock_beta,
        d.capblock_weight,
        ctx.Jaref,
        ctx.jv,
        ctx.cap_ls_alpha,
        ctx.cap_ls_done,
        ctx.cap_sigma,
        ctx.cap_tab_n,
        ctx.cap_tab_a,
        ctx.cap_tab_q,
        ctx.cap_tab_sig,
      ],
      outputs=[ctx.cap_ls_pts],
    )

  # evaluate lo_in at alpha = -p0[1]/p0[2] and init bracket
  _launch_fallback(1)
  wp.launch_tiled(
    _capstan_ls_init_bracket_kernel(m.opt.ls_iterations, m.opt.cone, is_discrete, has_pressure),
    dim=d.nworld,
    inputs=[
      m.opt.impratio_invsqrt,
      m.ncapblock,
      d.ne,
      d.nf,
      d.nefc,
      d.contact.friction,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.frictionloss,
      d.njmax,
      d.nacon,
      ctx.Jaref,
      ctx.jv,
      ctx.quad,
      ctx.cap_ls_pts,
      ctx.cap_tab_n,
      ctx.cap_tab_a,
      ctx.cap_tab_q,
      ctx.cap_ls_quad_gauss,
      ctx.cap_ls_gtol,
      ctx.cap_ls_p0_delta,
      pressure_ls,
    ],
    outputs=[
      ctx.alpha,
      ctx.improvement,
      ctx.cap_ls_alpha,
      ctx.cap_ls_done,
      ctx.cap_ls_converged,
      ctx.cap_ls_lo,
      ctx.cap_ls_hi,
      ctx.cap_ls_bracket_alpha,
    ],
    block_dim=ls_block_dim,
  )

  def _launch_zoom(fused: bool):
    wp.launch_tiled(
      _capstan_ls_zoom_kernel(m.opt.ls_iterations, m.opt.cone, is_discrete, fused, has_pressure),
      dim=d.nworld,
      inputs=[
        m.opt.impratio_invsqrt,
        m.ncapblock,
        d.ne,
        d.nf,
        d.nefc,
        d.contact.friction,
        d.contact.efc_address,
        d.efc.type,
        d.efc.id,
        d.efc.D,
        d.efc.frictionloss,
        d.njmax,
        d.nacon,
        d.capblock_efcadr,
        ctx.Jaref,
        ctx.jv,
        ctx.quad,
        ctx.cap_ls_pts,
        ctx.cap_tab_n,
        ctx.cap_tab_a,
        ctx.cap_tab_q,
        ctx.cap_ls_quad_gauss,
        ctx.cap_ls_gtol,
        pressure_ls,
      ],
      outputs=[
        ctx.alpha,
        ctx.improvement,
        ctx.cap_ls_alpha,
        ctx.cap_ls_done,
        ctx.cap_ls_converged,
        ctx.cap_ls_lo,
        ctx.cap_ls_hi,
        ctx.cap_ls_bracket_alpha,
        ctx.cap_ls_nsolving,
        ctx.cap_ls_iter,
      ],
      block_dim=ls_block_dim,
    )

  # escaped worlds: 3-point bracket zoom loop via wp.capture_while
  def _ls_step_body():
    ctx.cap_ls_nsolving.zero_()
    _launch_fallback(3)
    _launch_zoom(fused=False)

  if m.opt.ls_iterations > 0:
    # zoom loop fused into one launch while all trial steps are on the exact tables
    ctx.cap_ls_nsolving.zero_()
    _launch_zoom(fused=True)
    if m.opt.graph_conditional:
      wp.capture_while(ctx.cap_ls_nsolving, while_body=_ls_step_body)
    else:
      for _ in range(m.opt.ls_iterations):
        _ls_step_body()

  # update qacc, Ma, Jaref, and overflow flags
  wp.launch_tiled(
    _capstan_ls_finalize_kernel(int(m.opt.warn_overflow), m.opt.ls_iterations, has_pressure),
    dim=d.nworld,
    inputs=[
      m.nv,
      d.nefc,
      d.njmax,
      ctx.search,
      ctx.mv,
      ctx.jv,
      ctx.alpha,
      ctx.done,
      ctx.cap_ls_converged,
      pressure_ls,
    ],
    outputs=[
      d.qacc,
      d.efc.Ma,
      d.overflow,
      ctx.Jaref,
      ctx.pressure.Jaref if has_pressure else ctx.Jaref,
    ],
    block_dim=ls_block_dim,
  )


@event_scope
def _linesearch(m: types.Model, d: types.Data, ctx: SolverContext, tolerance: wp.array[float] | None = None):
  """Linesearch for constraint solver.

  When state changes are tracked, worlds with ctx.search_unchanged reuse last
  iteration's mv/jv, so a fresh search requires clearing the flag (see
  _update_gradient_zero_grad_dot).

  Args:
    m: Model
    d: Data
    ctx: SolverContext
    tolerance: Optional per-world tolerance override array.
  """
  # mv and jv are pure functions of the search direction, and M and J are
  # constant within a solve, so worlds whose search was kept reuse last
  # iteration's values.
  skip = ctx.search_unchanged if _use_incremental(m, ctx) else ctx.done

  # Fuse small dense models, or sparse models with enough CUDA worlds.
  has_capstan = _has_capstan(m) and d.njmax > 0
  fuse_jv = (
    m.nv <= 50 and not has_capstan and (not m.is_sparse or (d.qacc.device.is_cuda and d.nworld >= 4 * d.qacc.device.sm_count))
  )

  # jv = J @ search (when not fused into iterative kernel), independent of mv below
  jv_stream = None if (fuse_jv or d.njmax == 0) else side_stream(d.qacc.device)
  if d.njmax > 0 and not fuse_jv:
    with wp.ScopedStream(jv_stream):
      _mul_jac_vec(m, d, ctx.search, ctx.jv, skip)

  # mv = M @ search (common to both parallel and iterative)
  _mul_m(m, d, ctx, ctx.mv, ctx.search, skip)
  if ctx.pressure is not None:
    sph.sph_mul_j(m, d, ctx.sph_state, ctx.pressure, ctx.search, ctx.pressure.Jp, skip)
  if jv_stream is not None:
    wp.wait_stream(jv_stream)

  if has_capstan:
    _linesearch_capstan(m, d, ctx, tolerance=tolerance)
  elif tolerance is None:
    _linesearch_iterative(m, d, ctx, fuse_jv)
  else:
    _linesearch_iterative(m, d, ctx, fuse_jv, tolerance=tolerance)


@cache_kernel
def _solve_init_dof(
  warmstart: bool,
  sparse: bool,
  run_qacc_smooth: bool,
  zero_efc_J_pad: bool = False,
  tile_size: int = types.TILE_SIZE_JTDAJ_DENSE,
):
  WARMSTART = warmstart
  SPARSE = sparse
  RUN_QACC_SMOOTH = run_qacc_smooth
  ZERO_EFC_J_PAD = zero_efc_J_pad
  TILE_SIZE = tile_size

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    qacc_warmstart_in: wp.array2d[float],
    qacc_smooth_in: wp.array2d[float],
    njmax_in: int,
    # Data out:
    qacc_out: wp.array2d[float],
    qfrc_constraint_out: wp.array2d[float],
    efc_J_out: wp.array3d[float],
  ):
    worldid, dofid = wp.tid()

    if wp.static(not ZERO_EFC_J_PAD) or dofid < qacc_out.shape[1]:
      if wp.static(not RUN_QACC_SMOOTH):
        # without constraint rows, Newton reaches qacc_smooth in one step from the warmstart
        qacc_out[worldid, dofid] = qacc_warmstart_in[worldid, dofid]
      elif wp.static(WARMSTART):
        if nefc_in[worldid] > 0:
          qacc_out[worldid, dofid] = qacc_warmstart_in[worldid, dofid]
        else:
          qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]
      else:
        qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]

      if wp.static(SPARSE):
        if nefc_in[worldid] == 0:
          qfrc_constraint_out[worldid, dofid] = 0.0

    if wp.static(ZERO_EFC_J_PAD):
      # Zero tile-padding rows [nefc, nefc_pad) once so dense tiled JTDAJ avoids stale NaNs.
      nefc = wp.min(nefc_in[worldid], njmax_in)
      rem = nefc % TILE_SIZE
      if rem != 0:
        nefc_pad = wp.min(nefc + (TILE_SIZE - rem), efc_J_out.shape[1])
        for r in range(nefc, nefc_pad):
          efc_J_out[worldid, r, dofid] = 0.0

  return kernel


@cache_kernel
def _solve_init_dof_skip(warmstart: bool, sparse: bool, run_qacc_smooth: bool):
  WARMSTART = warmstart
  SPARSE = sparse
  RUN_QACC_SMOOTH = run_qacc_smooth

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    qacc_warmstart_in: wp.array2d[float],
    qacc_smooth_in: wp.array2d[float],
    # In:
    skip_in: wp.array[int],
    # Data out:
    qacc_out: wp.array2d[float],
    qfrc_constraint_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if skip_in[worldid] != 0:
      return

    if wp.static(not RUN_QACC_SMOOTH):
      qacc_out[worldid, dofid] = qacc_warmstart_in[worldid, dofid]
    elif wp.static(WARMSTART):
      if nefc_in[worldid] > 0:
        qacc_out[worldid, dofid] = qacc_warmstart_in[worldid, dofid]
      else:
        qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]
    else:
      qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]

    if wp.static(SPARSE):
      if nefc_in[worldid] == 0:
        qfrc_constraint_out[worldid, dofid] = 0.0

  return kernel


@cache_kernel
def _solve_init_dof_skip_valid(warmstart: bool, sparse: bool):
  WARMSTART = warmstart
  SPARSE = sparse

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    qacc_warmstart_in: wp.array2d[float],
    qacc_smooth_in: wp.array2d[float],
    # In:
    skip_in: wp.array[int],
    qacc_smooth_valid_in: wp.array[bool],
    # Data out:
    qacc_out: wp.array2d[float],
    qfrc_constraint_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if skip_in[worldid] != 0:
      return

    use_smooth = qacc_smooth_valid_in[worldid] and (not wp.static(WARMSTART) or nefc_in[worldid] == 0)
    qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid] if use_smooth else qacc_warmstart_in[worldid, dofid]

    if wp.static(SPARSE):
      if nefc_in[worldid] == 0:
        qfrc_constraint_out[worldid, dofid] = 0.0

  return kernel


@wp.kernel(grid_stride=True)
def _solve_init_efc(
  # Data out:
  solver_niter_out: wp.array[int],
  # Out:
  ctx_search_dot_out: wp.array[float],
  ctx_done_out: wp.array[bool],
):
  worldid = wp.tid()
  solver_niter_out[worldid] = 0
  ctx_done_out[worldid] = False
  ctx_search_dot_out[worldid] = 0.0


@wp.kernel(grid_stride=True)
def _solve_init_efc_skip(
  # In:
  skip_in: wp.array[int],
  # Data out:
  solver_niter_out: wp.array[int],
  # Out:
  ctx_search_dot_out: wp.array[float],
  ctx_done_out: wp.array[bool],
):
  worldid = wp.tid()
  ctx_search_dot_out[worldid] = 0.0
  if skip_in[worldid] != 0:
    ctx_done_out[worldid] = True
  else:
    solver_niter_out[worldid] = 0
    ctx_done_out[worldid] = False


@wp.kernel
def _solve_skip_nsolving(
  # In:
  skip_in: wp.array[int],
  # Out:
  nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  if skip_in[worldid] != 0:
    wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _solve_skip_empty_efc(
  # Data in:
  nefc_in: wp.array[int],
  # Out:
  ctx_done_out: wp.array[bool],
  nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  if not ctx_done_out[worldid] and nefc_in[worldid] == 0:
    ctx_done_out[worldid] = True
    wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _solve_skip_empty_efc_valid(
  # Data in:
  nefc_in: wp.array[int],
  # In:
  qacc_smooth_valid_in: wp.array[bool],
  # Out:
  ctx_done_out: wp.array[bool],
  nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  if not ctx_done_out[worldid] and qacc_smooth_valid_in[worldid] and nefc_in[worldid] == 0:
    ctx_done_out[worldid] = True
    wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


def _cg_diag_prec(m: types.Model, d: types.Data, ctx: SolverContext) -> Optional[wp.array]:
  """Returns the diagonal preconditioner array when CG preconditioning is purely diagonal."""
  if m.opt.solver != types.SolverType.CG or _use_pressure(m) or (m.opt.enableflags & types.EnableBit.SLEEP):
    return None
  if m.opt.integrator != types.IntegratorType.DISCRETE:
    return d.qLDiagInv if d.qLD.shape[1] == 0 else None
  if d.qHLD.shape[1] > 0 or m.efm_chol_active or m.nflexrodedge > 0 or m.nflexrodhinge > 0:
    return None
  if m.nefmK > 0 and m.nefmdof > 0:
    return ctx.tw_diag if 3 * m.nefmdof == m.nv else None
  return d.qHDiagInv


@cache_kernel
def _solve_init_search_cg_tiled(proximal: bool = False, fused_diag: bool = False):
  PROXIMAL = proximal
  FUSED_DIAG = fused_diag

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_integrator: int,
    # Data in:
    qfrc_smooth_in: wp.array2d[float],
    qfrc_constraint_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    # In:
    ctx_inertia_scale_in: wp.array[float],
    diag_prec_in: wp.array2d[float],
    # Out:
    ctx_grad_out: wp.array2d[float],
    ctx_grad_dot_out: wp.array[float],
    ctx_Mgrad_out: wp.array2d[float],
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_prev_grad_out: wp.array2d[float],
    ctx_prev_Mgrad_out: wp.array2d[float],
    ctx_done_out: wp.array[bool],
    nsolving_out: wp.array[int],
    prox_tol_out: wp.array[float],
  ):
    worldid, tid = wp.tid()

    if ctx_done_out[worldid]:
      return

    # Accumulate search' * search, grad' * Mgrad, and grad' * grad in one reduction.
    local_sums = wp.vec3(0.0, 0.0, 0.0)
    BLOCK_DIM = wp.block_dim()

    for dofid in range(tid, nv, BLOCK_DIM):
      if wp.static(FUSED_DIAG):
        grad = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - qfrc_constraint_in[worldid, dofid]
        mgrad = diag_prec_in[worldid, dofid] * grad
        ctx_grad_out[worldid, dofid] = grad
        ctx_Mgrad_out[worldid, dofid] = mgrad
      else:
        grad = ctx_grad_out[worldid, dofid]
        mgrad = ctx_Mgrad_out[worldid, dofid]
      search = -1.0 * mgrad
      ctx_search_out[worldid, dofid] = search
      local_sums += wp.vec3(search * search, grad * mgrad, grad * grad)

      ctx_prev_grad_out[worldid, dofid] = grad
      ctx_prev_Mgrad_out[worldid, dofid] = mgrad

    sums = wp.tile_reduce(wp.add, wp.tile(local_sums, preserve_type=True))[0]

    if tid == 0:
      ctx_search_dot_out[worldid] = sums[0]
      if wp.static(FUSED_DIAG):
        ctx_grad_dot_out[worldid] = sums[2]
      opt_tol = opt_tolerance[worldid % opt_tolerance.shape[0]]
      scale = ctx_inertia_scale_in[worldid]
      gap = wp.max(0.0, 0.5 * scale * sums[1])
      grad_norm = scale * wp.sqrt(sums[2])
      is_discrete = opt_integrator == int(types.IntegratorType.DISCRETE.value)

      if wp.static(PROXIMAL):
        tol = prox_tol_out[worldid]
        done = (gap < tol) and (not is_discrete or grad_norm < tol)
        if done and tol > opt_tol:
          tol = opt_tol
          prox_tol_out[worldid] = tol
          done = (gap < tol) and (not is_discrete or grad_norm < tol)
        if done:
          ctx_done_out[worldid] = True
        else:
          wp.atomic_add(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]
      else:
        if (gap < opt_tol) and (not is_discrete or grad_norm < opt_tol):
          ctx_done_out[worldid] = True
          wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]

  return kernel


@cache_kernel
def constraint_row(cone_rows: bool = False, is_discrete: bool = False):
  """A constraint row's force and state at Jaref, the state returned.

  cone_rows: a cone-state row's virtual row for the dense Hessian (_cone_virtual_row). The caller
  classifies the row: by index in class order, by type in island order.
  """
  CONE_ROWS = cone_rows
  IS_DISCRETE = is_discrete

  @wp.func
  def func(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    # In:
    worldid: int,
    efcid: int,
    is_equality: bool,
    is_friction: bool,
    Jaref_in: wp.array2d[float],
    # Data out:
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    cone_coef_out: wp.array2d[types.vec6],
    cone_weight_out: wp.array2d[float],
    cone_base_out: wp.array2d[int],
  ) -> int:
    is_elliptic = efc_type_in[worldid, efcid] == types.ConstraintType.CONTACT_ELLIPTIC
    frictionloss = efc_frictionloss_in[worldid, efcid] if is_friction else 0.0

    efcid0 = -1
    jaref0 = float(0.0)
    D0 = float(0.0)
    mu = float(0.0)
    ufrictionj = float(0.0)
    TT = float(0.0)
    if wp.static(CONE_ROWS):
      dim = int(0)
      friction = types.vec5()
      u = types.vec6()

    if is_elliptic:
      conid = efc_id_in[worldid, efcid]
      efcid0 = contact_efc_address_in[conid, 0]
      dim = contact_dim_in[conid]
      friction = contact_friction_in[conid]
      jaref0 = Jaref_in[worldid, efcid0]
      D0 = efc_D_in[worldid, efcid0]
      mu_scale = float(0.0)
      if wp.static(IS_DISCRETE):
        mu_scale = elliptic_mu_scale(D0, efc_D_in[worldid, contact_efc_address_in[conid, 1]])
      else:
        mu_scale = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
      mu = friction[0] * mu_scale
      for j in range(1, dim):
        efcidj = contact_efc_address_in[conid, j]
        frictionj = friction[j - 1]
        uj = Jaref_in[worldid, efcidj] * frictionj
        if wp.static(CONE_ROWS):
          u[j] = uj
        TT += uj * uj
        if efcid == efcidj:
          ufrictionj = uj * frictionj

    res = _eval_constraint(
      is_equality,
      is_friction,
      is_elliptic,
      Jaref_in[worldid, efcid],
      efc_D_in[worldid, efcid],
      frictionloss,
      efcid,
      efcid0,
      jaref0,
      D0,
      mu,
      ufrictionj,
      TT,
    )

    new_state = int(res[1])
    efc_force_out[worldid, efcid] = res[0]
    efc_state_out[worldid, efcid] = new_state

    if wp.static(CONE_ROWS):
      if new_state == types.ConstraintState.CONE.value:
        coef, weight = _cone_virtual_row(efcid - efcid0, dim, mu, D0, jaref0, u, TT, friction)
        cone_coef_out[worldid, efcid] = coef
        cone_weight_out[worldid, efcid] = weight
        cone_base_out[worldid, efcid] = efcid0
    return new_state

  return func


@wp.kernel
def _solve_init_done_newton(
  # Model:
  opt_tolerance: wp.array[float],
  # In:
  ctx_inertia_scale_in: wp.array[float],
  ctx_grad_dot_in: wp.array[float],
  ctx_newton_decrement_in: wp.array[float],
  # Out:
  ctx_done_out: wp.array[bool],
  nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  if not ctx_done_out[worldid]:
    tolerance = opt_tolerance[worldid % opt_tolerance.shape[0]]
    scale = ctx_inertia_scale_in[worldid]
    if (
      scale * wp.sqrt(ctx_grad_dot_in[worldid]) < tolerance
      and wp.max(0.0, 0.5 * scale * ctx_newton_decrement_in[worldid]) < tolerance
    ):
      ctx_done_out[worldid] = True
      wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


@functools.lru_cache(maxsize=None)
def _elliptic_row_terms_func(is_discrete: bool):
  IS_DISCRETE = is_discrete

  @wp.func
  def elliptic_row_terms_fn(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    # In:
    worldid: int,
    efcid: int,
    ctx_Jaref_in: wp.array2d[float],
  ):
    """What _eval_constraint needs of the contact of an elliptic row.

    Returns the contact's first row with its Jaref and D, mu, this row's u * friction, |u|^2,
    u, and the contact's dimension and friction.
    """
    conid = efc_id_in[worldid, efcid]
    efcid0 = contact_efc_address_in[conid, 0]
    dim = contact_dim_in[conid]
    friction = contact_friction_in[conid]
    jaref0 = ctx_Jaref_in[worldid, efcid0]
    D0 = efc_D_in[worldid, efcid0]
    mu_scale = float(0.0)
    if wp.static(IS_DISCRETE):
      mu_scale = elliptic_mu_scale(D0, efc_D_in[worldid, contact_efc_address_in[conid, 1]])
    else:
      mu_scale = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
    mu = friction[0] * mu_scale

    u = types.vec6()
    ufrictionj = float(0.0)
    TT = float(0.0)
    for j in range(1, dim):
      efcidj = contact_efc_address_in[conid, j]
      frictionj = friction[j - 1]
      uj = ctx_Jaref_in[worldid, efcidj] * frictionj
      u[j] = uj
      TT += uj * uj
      if efcid == efcidj:
        ufrictionj = uj * frictionj
    return efcid0, jaref0, D0, mu, ufrictionj, TT, u, dim, friction

  return elliptic_row_terms_fn


@functools.lru_cache(maxsize=None)
def _update_constraint_efc_func(
  track_changes: bool, cone_rows: bool = False, is_discrete: bool = False, cone_changes: bool = False
):
  TRACK_CHANGES = track_changes
  CONE_CHANGES = cone_changes
  ROW = constraint_row(cone_rows, is_discrete)

  @wp.func
  def update_constraint_efc_fn(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    # In:
    worldid: int,
    tid: int,
    efc_stride: int,
    ctx_Jaref_in: wp.array2d[float],
    ctx_ls_exhausted_in: wp.array[bool],
    ctx_done_in: wp.array[bool],
    # Data out:
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    quad_changed_ids_out: wp.array2d[int],
    quad_changed_count_out: wp.array[int],
    state_changed_count_out: wp.array[int],
    ctx_cone_coef_out: wp.array2d[types.vec6],
    ctx_cone_weight_out: wp.array2d[float],
    ctx_cone_base_out: wp.array2d[int],
  ):
    if ctx_done_in[worldid]:
      return

    ne = ne_in[worldid]
    nf = nf_in[worldid]
    changed = int(0)
    if wp.static(TRACK_CHANGES):
      if tid == 0 and ctx_ls_exhausted_in[worldid]:
        changed = 1

    for efcid in range(tid, wp.min(nefc_in[worldid], njmax_in), efc_stride):
      # Read old state before overwriting
      if wp.static(TRACK_CHANGES):
        old_state = efc_state_out[worldid, efcid]

      is_equality = efcid < ne
      new_state = wp.static(ROW)(
        opt_impratio_invsqrt,
        contact_friction_in,
        contact_dim_in,
        contact_efc_address_in,
        efc_type_in,
        efc_id_in,
        efc_D_in,
        efc_frictionloss_in,
        worldid,
        efcid,
        is_equality,
        (not is_equality) and (efcid < ne + nf),
        ctx_Jaref_in,
        efc_force_out,
        efc_state_out,
        ctx_cone_coef_out,
        ctx_cone_weight_out,
        ctx_cone_base_out,
      )

      if wp.static(TRACK_CHANGES):
        if (old_state == types.ConstraintState.QUADRATIC.value) != (new_state == types.ConstraintState.QUADRATIC.value):
          # the calling kernel's module options decide determinism
          changeid = wp.atomic_add(quad_changed_count_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
          quad_changed_ids_out[worldid, changeid] = efcid
        # LINEARNEG <-> LINEARPOS friction transitions change the force without
        # changing the quadratic flag (or H); the fast path must still see them.
        if old_state != new_state:
          changed += 1
        elif wp.static(CONE_CHANGES):
          # the curvature of a contact in the cone's middle zone changes with every iterate
          if new_state == types.ConstraintState.CONE.value:
            changed += 1

    if wp.static(TRACK_CHANGES):
      if changed:
        wp.atomic_add(state_changed_count_out, worldid, changed)  # kernel_analyzer: ignore[atomic]

  return update_constraint_efc_fn


@cache_kernel
def _update_constraint_efc(
  track_changes: bool,
  cone_rows: bool = False,
  is_discrete: bool = False,
  cone_changes: bool = False,
  deterministic: bool = False,
):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    # a deterministic launch gives each thread one row (see _update_efc_force): one atomic per row
    # for the quadratic change list, one for the state change count
    module_options["deterministic_max_records"] = 2
  update_constraint_efc_fn = _update_constraint_efc_func(track_changes, cone_rows, is_discrete, cone_changes)

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    # In:
    efc_stride: int,
    ctx_Jaref_in: wp.array2d[float],
    ctx_ls_exhausted_in: wp.array[bool],
    ctx_done_in: wp.array[bool],
    # Data out:
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    quad_changed_ids_out: wp.array2d[int],
    quad_changed_count_out: wp.array[int],
    state_changed_count_out: wp.array[int],
    ctx_cone_coef_out: wp.array2d[types.vec6],
    ctx_cone_weight_out: wp.array2d[float],
    ctx_cone_base_out: wp.array2d[int],
  ):
    worldid, tid = wp.tid()
    update_constraint_efc_fn(
      opt_impratio_invsqrt,
      ne_in,
      nf_in,
      nefc_in,
      contact_friction_in,
      contact_dim_in,
      contact_efc_address_in,
      efc_type_in,
      efc_id_in,
      efc_D_in,
      efc_frictionloss_in,
      njmax_in,
      worldid,
      tid,
      efc_stride,
      ctx_Jaref_in,
      ctx_ls_exhausted_in,
      ctx_done_in,
      efc_force_out,
      efc_state_out,
      quad_changed_ids_out,
      quad_changed_count_out,
      state_changed_count_out,
      ctx_cone_coef_out,
      ctx_cone_weight_out,
      ctx_cone_base_out,
    )

  return kernel


@cache_kernel
def _init_qfrc_constraint_sparse(dof_friction: bool):
  DOF_FRICTION = dof_friction

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    nf_in: wp.array[int],
    efc_force_in: wp.array2d[float],
    dof_frictionadr_in: wp.array2d[int],
    # In:
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
  ):
    # Only reset worlds the rebuild will repopulate; done worlds keep their value.
    worldid, dofid = wp.tid()

    if ctx_done_in[worldid]:
      return

    if state_changed_count_in[worldid] == 0:
      return

    qfrc = float(0.0)
    # a DOF friction row (J = e_dof) has no JTDAJ block: its force lands on the diagonal here
    if wp.static(DOF_FRICTION):
      if nf_in[worldid] > 0:
        efcid = dof_frictionadr_in[worldid, dofid]
        if efcid >= 0:
          qfrc = efc_force_in[worldid, efcid]
    qfrc_constraint_out[worldid, dofid] = qfrc

  return kernel


def _scatter_qfrc_blocks():
  """J' force over JTDAJ blocks: one thread per block column sums its rows into one atomic."""

  @wp.func
  def scatter(
    # Data in:
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nrow_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    njmax_in: int,
    # In:
    worldid: int,
    tid: int,
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
  ):
    nblock = wp.min(efc_jtdaj_nblock_in[worldid], njmax_in)
    for pass_start in range(0, nblock, wp.block_dim()):
      blockid = pass_start + tid
      head = int(0)
      nrow = int(0)
      adr = int(0)
      ncol = int(0)
      if blockid < nblock:
        head = efc_jtdaj_adr_in[worldid, blockid]
        nrow = efc_jtdaj_nrow_in[worldid, blockid]
        adr = efc_J_rowadr_in[worldid, head]
        for row in range(nrow):
          if efc_force_in[worldid, head + row] != 0.0:
            ncol = efc_J_rownnz_in[worldid, head]
            break

      col_end = wp.tile_scan_inclusive(wp.tile(ncol))
      blocks = wp.tile(wp.vec3i(head, nrow, adr), preserve_type=True)

      # columns are handed out in order, so a thread's owning block only moves forward
      ncol_pass = col_end[wp.block_dim() - 1]
      owner = int(0)
      for entry in range(tid, ncol_pass, wp.block_dim()):
        while col_end[owner] <= entry:
          owner += 1
        col_start = int(0)
        if owner > 0:
          col_start = col_end[owner - 1]
        col = entry - col_start
        width = col_end[owner] - col_start

        block = blocks[owner]
        block_head = block[0]
        block_nrow = block[1]
        # a block's rows are stored back to back
        sparseid = block[2] + col
        colind = efc_J_colind_in[worldid, 0, sparseid]

        qfrc = float(0.0)
        for row in range(block_nrow):
          qfrc += efc_J_in[worldid, 0, sparseid + row * width] * efc_force_in[worldid, block_head + row]
        # the calling kernel's module options decide determinism
        wp.atomic_add(qfrc_constraint_out[worldid], colind, qfrc)  # kernel_analyzer: ignore[atomic]

  return scatter


@cache_kernel
def _update_constraint_init_qfrc_constraint_blocks(block_dim: int, max_records: int = 0, deterministic: bool = False):
  module_options = {"enable_backward": False, "block_dim": block_dim}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records
  scatter = _scatter_qfrc_blocks()

  # bound registers to fit block_dim when launching larger than the block_dim=32 occupancy probe
  @wp.kernel(module="unique", module_options=module_options, launch_bounds=block_dim if block_dim > 32 else None)
  def kernel(
    # Data in:
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nrow_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    njmax_in: int,
    # In:
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()

    if ctx_done_in[worldid]:
      return

    if state_changed_count_in[worldid] == 0:
      return

    scatter(
      efc_jtdaj_adr_in,
      efc_jtdaj_nrow_in,
      efc_jtdaj_nblock_in,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_force_in,
      njmax_in,
      worldid,
      tid,
      qfrc_constraint_out,
    )

  return kernel


@cache_kernel
def _update_constraint_init_qfrc_constraint_sparse(max_records: int, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    njmax_in: int,
    # In:
    efc_stride: int,
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
  ):
    worldid, tid = wp.tid()

    if ctx_done_in[worldid]:
      return

    if state_changed_count_in[worldid] == 0:
      return

    for efcid in range(tid, wp.min(nefc_in[worldid], njmax_in), efc_stride):
      force = efc_force_in[worldid, efcid]
      if force == 0.0:
        continue

      rownnz = efc_J_rownnz_in[worldid, efcid]
      rowadr = efc_J_rowadr_in[worldid, efcid]
      for i in range(rownnz):
        sparseid = rowadr + i
        colind = efc_J_colind_in[worldid, 0, sparseid]
        wp.atomic_add(qfrc_constraint_out[worldid], colind, efc_J_in[worldid, 0, sparseid] * force)

  return kernel


@functools.lru_cache(maxsize=None)
def _update_constraint_qfrc_gradient_sparse_tiled_func(nv: int, elliptic: bool = False):
  ELLIPTIC = elliptic
  elliptic_row_terms = _elliptic_row_terms_func(False)
  scatter = _scatter_qfrc_blocks()

  @wp.func
  def update_constraint_qfrc_gradient_sparse_tiled_fn(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nrow_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    dof_frictionadr_in: wp.array2d[int],
    njmax_in: int,
    # In:
    worldid: int,
    tid: int,
    ctx_Jaref_in: wp.array2d[float],
    ctx_ls_exhausted_in: wp.array[bool],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    quad_changed_ids_out: wp.array2d[int],
    quad_changed_count_out: wp.array[int],
    state_changed_count_out: wp.array[int],
    ctx_grad_out: wp.array2d[float],
    ctx_grad_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
    ctx_grad_scale_out: wp.array[float],
    ctx_search_unchanged_out: wp.array[bool],
  ):
    if ctx_done_in[worldid]:
      if tid == 0:
        quad_changed_count_out[worldid] = 0
        state_changed_count_out[worldid] = 0
        ctx_search_unchanged_out[worldid] = True
      return

    if tid == 0:
      quad_changed_count_out[worldid] = 0
    # Counter initialization must precede row atomics in every warp of the block.
    tile_sync()
    ne = ne_in[worldid]
    nf = nf_in[worldid]
    nefc = wp.min(nefc_in[worldid], njmax_in)
    changed = int(0)
    if tid == 0 and ctx_ls_exhausted_in[worldid]:
      changed = 1
    for efcid in range(tid, nefc, wp.block_dim()):
      old_state = efc_state_out[worldid, efcid]
      is_equality = efcid < ne
      is_friction = not is_equality and efcid < ne + nf
      frictionloss = efc_frictionloss_in[worldid, efcid] if is_friction else 0.0
      Jaref = ctx_Jaref_in[worldid, efcid]
      D = efc_D_in[worldid, efcid]
      is_elliptic = False
      efcid0 = -1
      jaref0 = float(0.0)
      D0 = float(0.0)
      mu = float(0.0)
      ufrictionj = float(0.0)
      TT = float(0.0)
      if wp.static(ELLIPTIC):
        is_elliptic = efc_type_in[worldid, efcid] == types.ConstraintType.CONTACT_ELLIPTIC
        if is_elliptic:
          efcid0, jaref0, D0, mu, ufrictionj, TT, _u, _dim, _friction = elliptic_row_terms(
            opt_impratio_invsqrt,
            contact_friction_in,
            contact_dim_in,
            contact_efc_address_in,
            efc_id_in,
            efc_D_in,
            worldid,
            efcid,
            ctx_Jaref_in,
          )
      res = _eval_constraint(
        is_equality, is_friction, is_elliptic, Jaref, D, frictionloss, efcid, efcid0, jaref0, D0, mu, ufrictionj, TT
      )
      new_state = int(res[1])
      efc_force_out[worldid, efcid] = res[0]
      efc_state_out[worldid, efcid] = new_state
      if (old_state == types.ConstraintState.QUADRATIC.value) != (new_state == types.ConstraintState.QUADRATIC.value):
        slot = wp.atomic_add(quad_changed_count_out, worldid, 1)  # kernel_analyzer: ignore[atomic]
        quad_changed_ids_out[worldid, slot] = efcid
      if old_state != new_state:
        changed += 1
      elif wp.static(ELLIPTIC):
        # the curvature of a contact in the cone's middle zone changes with every iterate
        if new_state == types.ConstraintState.CONE.value:
          changed += 1

    changed_sum = wp.tile_reduce(wp.add, wp.tile(changed, preserve_type=True))[0]
    if tid == 0:
      state_changed_count_out[worldid] = changed_sum
      ctx_search_unchanged_out[worldid] = changed_sum == 0

    # Stable worlds retain their force/gradient buffers and stay on the existing ray.
    if changed_sum == 0:
      if tid == 0:
        sigma = ctx_grad_scale_out[worldid]
        new_sigma = sigma - ctx_alpha_in[worldid]
        ratio = float(0.0)
        if sigma != 0.0:
          ratio = new_sigma / sigma
        ctx_grad_dot_out[worldid] *= ratio * ratio
        ctx_newton_decrement_out[worldid] *= ratio * ratio
        ctx_grad_scale_out[worldid] = new_sigma
      return

    # a DOF friction row (J = e_dof) has no JTDAJ block: its force lands on the diagonal here
    for dofid in range(tid, wp.static(nv), wp.block_dim()):
      qfrc = float(0.0)
      if nf > 0:
        efcid = dof_frictionadr_in[worldid, dofid]
        if efcid >= 0:
          qfrc = efc_force_out[worldid, efcid]
      qfrc_constraint_out[worldid, dofid] = qfrc
    # All DOFs must be initialized before any warp accumulates J^T f.
    tile_sync()
    scatter(
      efc_jtdaj_adr_in,
      efc_jtdaj_nrow_in,
      efc_jtdaj_nblock_in,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_force_out,
      njmax_in,
      worldid,
      tid,
      qfrc_constraint_out,
    )
    tile_sync()

    local_grad_dot = float(0.0)
    for dofid in range(tid, wp.static(nv), wp.block_dim()):
      grad = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - qfrc_constraint_out[worldid, dofid]
      ctx_grad_out[worldid, dofid] = grad
      local_grad_dot += grad * grad
    grad_dot_sum = wp.tile_reduce(wp.add, wp.tile(local_grad_dot, preserve_type=True))
    if tid == 0:
      ctx_grad_dot_out[worldid] = grad_dot_sum[0]
      ctx_newton_decrement_out[worldid] = 0.0
      ctx_grad_scale_out[worldid] = 1.0

  return update_constraint_qfrc_gradient_sparse_tiled_fn


@cache_kernel
def _update_constraint_qfrc_gradient_sparse_tiled(nv: int, elliptic: bool = False):
  update_constraint_qfrc_gradient_sparse_tiled_fn = _update_constraint_qfrc_gradient_sparse_tiled_func(nv, elliptic)

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nrow_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    dof_frictionadr_in: wp.array2d[int],
    njmax_in: int,
    # In:
    ctx_Jaref_in: wp.array2d[float],
    ctx_ls_exhausted_in: wp.array[bool],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    quad_changed_ids_out: wp.array2d[int],
    quad_changed_count_out: wp.array[int],
    state_changed_count_out: wp.array[int],
    ctx_grad_out: wp.array2d[float],
    ctx_grad_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
    ctx_grad_scale_out: wp.array[float],
    ctx_search_unchanged_out: wp.array[bool],
  ):
    worldid, tid = wp.tid()
    update_constraint_qfrc_gradient_sparse_tiled_fn(
      opt_impratio_invsqrt,
      ne_in,
      nf_in,
      nefc_in,
      qfrc_smooth_in,
      contact_friction_in,
      contact_dim_in,
      contact_efc_address_in,
      efc_type_in,
      efc_id_in,
      efc_jtdaj_adr_in,
      efc_jtdaj_nrow_in,
      efc_jtdaj_nblock_in,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_D_in,
      efc_frictionloss_in,
      efc_Ma_in,
      dof_frictionadr_in,
      njmax_in,
      worldid,
      tid,
      ctx_Jaref_in,
      ctx_ls_exhausted_in,
      ctx_alpha_in,
      ctx_done_in,
      qfrc_constraint_out,
      efc_force_out,
      efc_state_out,
      quad_changed_ids_out,
      quad_changed_count_out,
      state_changed_count_out,
      ctx_grad_out,
      ctx_grad_dot_out,
      ctx_newton_decrement_out,
      ctx_grad_scale_out,
      ctx_search_unchanged_out,
    )

  return kernel


@wp.kernel
def _qfrc_constraint_from_grad(
  # Data in:
  nefc_in: wp.array[int],
  qfrc_smooth_in: wp.array2d[float],
  efc_Ma_in: wp.array2d[float],
  # In:
  ctx_grad_in: wp.array2d[float],
  ctx_grad_scale_in: wp.array[float],
  # Data out:
  qfrc_constraint_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()

  if nefc_in[worldid] == 0:
    qfrc_constraint_out[worldid, dofid] = 0.0
    return

  grad = ctx_grad_scale_in[worldid] * ctx_grad_in[worldid, dofid]
  qfrc_constraint_out[worldid, dofid] = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - grad


@wp.kernel
def _qfrc_constraint_from_grad_skip(
  # Data in:
  nefc_in: wp.array[int],
  qfrc_smooth_in: wp.array2d[float],
  efc_Ma_in: wp.array2d[float],
  # In:
  grad_in: wp.array2d[float],
  grad_scale_in: wp.array[float],
  skip_in: wp.array[int],
  # Data out:
  qfrc_constraint_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if skip_in[worldid] != 0:
    return
  if nefc_in[worldid] == 0:
    qfrc_constraint_out[worldid, dofid] = 0.0
    return
  qfrc_constraint_out[worldid, dofid] = (
    efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - grad_in[worldid, dofid] * grad_scale_in[worldid]
  )


@functools.lru_cache(maxsize=None)
def _update_constraint_init_qfrc_constraint_dense_func(stable_fast: bool, write_grad: bool = False):
  STABLE_FAST = stable_fast
  WRITE_GRAD = write_grad

  @wp.func
  def update_constraint_init_qfrc_constraint_dense_fn(
    # Data in:
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    njmax_in: int,
    # In:
    worldid: int,
    dofid: int,
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
    # Out:
    ctx_grad_out: wp.array2d[float],
  ):
    if ctx_done_in[worldid]:
      return

    # Fast path: stale qfrc_constraint is never read; recovered after the solve.
    if wp.static(STABLE_FAST):
      if state_changed_count_in[worldid] == 0:
        return

    sum_qfrc = float(0.0)
    for efcid in range(min(njmax_in, nefc_in[worldid])):
      efc_J = efc_J_in[worldid, efcid, dofid]
      force = efc_force_in[worldid, efcid]
      sum_qfrc += efc_J * force

    qfrc_constraint_out[worldid, dofid] = sum_qfrc

    if wp.static(WRITE_GRAD):
      ctx_grad_out[worldid, dofid] = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - sum_qfrc

  return update_constraint_init_qfrc_constraint_dense_fn


@cache_kernel
def _update_constraint_init_qfrc_constraint_dense(stable_fast: bool, write_grad: bool = False):
  update_constraint_init_qfrc_constraint_dense_fn = _update_constraint_init_qfrc_constraint_dense_func(stable_fast, write_grad)

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Data in:
    nefc_in: wp.array[int],
    qfrc_smooth_in: wp.array2d[float],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    njmax_in: int,
    # In:
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Data out:
    qfrc_constraint_out: wp.array2d[float],
    # Out:
    ctx_grad_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    update_constraint_init_qfrc_constraint_dense_fn(
      nefc_in,
      qfrc_smooth_in,
      efc_J_in,
      efc_force_in,
      efc_Ma_in,
      njmax_in,
      worldid,
      dofid,
      state_changed_count_in,
      ctx_done_in,
      qfrc_constraint_out,
      ctx_grad_out,
    )

  return kernel


@wp.kernel
def _update_gradient_h_incremental(
  # Model:
  nv: int,
  # Data in:
  efc_J_in: wp.array3d[float],
  efc_D_in: wp.array2d[float],
  efc_state_in: wp.array2d[int],
  # In:
  quad_changed_ids_in: wp.array2d[int],
  quad_changed_count_in: wp.array[int],
  threads_per_world: int,
  # Out:
  ctx_h_out: wp.array3d[float],
):
  """Incrementally update upper triangle of H for changed constraints.

  Each world's threads stride over its unique (i, j) elements, so a world without
  changes costs a few warps instead of one thread per element. For each changed
  constraint, adds or subtracts D * J[i] * J[j].
  """
  worldid, threadid = wp.tid()

  n_changes = quad_changed_count_in[worldid]
  if n_changes == 0:
    return

  for elementid in range(threadid, nv * (nv + 1) // 2, threads_per_world):
    # Upper-triangle enumeration: elementid -> (row, col) where row <= col.
    col = (int(wp.sqrt(float(1 + 8 * elementid))) - 1) // 2
    row = elementid - (col * (col + 1)) // 2

    delta = float(0.0)
    for change_idx in range(n_changes):
      efcid = quad_changed_ids_in[worldid, change_idx]
      Jrow = efc_J_in[worldid, efcid, row]
      if Jrow == 0.0:
        continue
      Jcol = efc_J_in[worldid, efcid, col]
      if Jcol == 0.0:
        continue

      D = efc_D_in[worldid, efcid]
      if efc_state_in[worldid, efcid] == types.ConstraintState.QUADRATIC.value:
        delta += D * Jrow * Jcol
      else:
        delta -= D * Jrow * Jcol

    if delta != 0.0:
      ctx_h_out[worldid, row, col] += delta


@functools.lru_cache(maxsize=None)
def _update_gradient_h_incremental_sparse_func(permuted: bool = False):
  PERMUTED = permuted

  @wp.func
  def update_gradient_h_incremental_sparse_fn(
    # Model:
    h_perm: wp.array[int],
    # Data in:
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    worldid: int,
    slot: int,
    lane: int,
    quad_changed_ids_in: wp.array2d[int],
    quad_changed_count_in: wp.array[int],
    slots_per_world: int,
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    """Incrementally update upper triangle of H for changed constraints (sparse J).

    One warp per changed constraint row: the lanes split the row's upper-triangular
    entries (same sqrt triangular-number decode as JTDACJ_sparse), replacing the
    serial nnz^2 loop that dominated this kernel.
    """
    n_changes = quad_changed_count_in[worldid]
    for change_idx in range(slot, n_changes, slots_per_world):
      efcid = quad_changed_ids_in[worldid, change_idx]
      D = efc_D_in[worldid, efcid]
      sign = float(0.0)
      if efc_state_in[worldid, efcid] == types.ConstraintState.QUADRATIC.value:
        sign = D
      else:
        sign = -D

      rownnz = efc_J_rownnz_in[worldid, efcid]
      rowadr = efc_J_rowadr_in[worldid, efcid]
      n_entries = rownnz * (rownnz + 1) // 2

      for entry in range(lane, n_entries, wp.static(JTDAJ_THREADS_PER_GROUP)):
        ii = int((wp.sqrt(float(8 * entry + 1)) - 1.0) * 0.5)
        jj = entry - ii * (ii + 1) // 2
        Ji = efc_J_in[worldid, 0, rowadr + ii]
        Jj = efc_J_in[worldid, 0, rowadr + jj]
        h = sign * Ji * Jj
        if h != 0.0:
          colindi = efc_J_colind_in[worldid, 0, rowadr + ii]
          colindj = efc_J_colind_in[worldid, 0, rowadr + jj]
          if wp.static(PERMUTED):
            colindi = h_perm[colindi]
            colindj = h_perm[colindj]
          # the calling kernel's module options decide determinism
          hrow = wp.min(colindi, colindj)
          hcol = wp.max(colindi, colindj)
          wp.atomic_add(ctx_h_out[worldid, hrow], hcol, h)  # kernel_analyzer: ignore[atomic]

  return update_gradient_h_incremental_sparse_fn


@cache_kernel
def _update_gradient_h_incremental_sparse(max_records: int = 0, permuted: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records
  update_gradient_h_incremental_sparse_fn = _update_gradient_h_incremental_sparse_func(permuted)

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    h_perm: wp.array[int],
    # Data in:
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    quad_changed_ids_in: wp.array2d[int],
    quad_changed_count_in: wp.array[int],
    slots_per_world: int,
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    worldid, slot, lane = wp.tid()
    update_gradient_h_incremental_sparse_fn(
      h_perm,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_D_in,
      efc_state_in,
      worldid,
      slot,
      lane,
      quad_changed_ids_in,
      quad_changed_count_in,
      slots_per_world,
      ctx_h_out,
    )

  return kernel


@cache_kernel
def _update_constraint_capstan(newton: bool, cone_rows: bool = False, warmstart: bool = True):
  NEWTON = newton
  CONE_ROWS = cone_rows
  WARMSTART = warmstart

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    capblock_tendonid: wp.array[int],
    # Data in:
    ten_tref_in: wp.array2d[float],
    efc_D_in: wp.array2d[float],
    capblock_efcadr_in: wp.array2d[int],
    capblock_num_in: wp.array2d[int],
    capblock_beta_in: wp.array2d[types.vec8],
    capblock_weight_in: wp.array2d[types.vec9],
    # In:
    ctx_Jaref_in: wp.array2d[float],
    ctx_done_in: wp.array[bool],
    ctx_alpha_in: wp.array[float],
    cap_tab_n_in: wp.array2d[int],
    cap_tab_a_in: wp.array3d[float],
    cap_tab_sig_in: wp.array3d[int],
    # Data out:
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    cap_sigma_out: wp.array2d[int],
    cap_H_out: wp.array4d[float],
    ctx_cone_coef_out: wp.array2d[types.vec6],
    ctx_cone_weight_out: wp.array2d[float],
    ctx_cone_base_out: wp.array2d[int],
  ):
    """Exact block projection and face Hessian (Newton).

    Warm-started from the face found by the line search at its accepted step (one face solve when
    it is still optimal).
    """
    worldid, capid = wp.tid()
    if ctx_done_in[worldid]:
      return
    efcid0 = capblock_efcadr_in[worldid, capid]
    if efcid0 < 0:
      return

    nbend = capblock_num_in[worldid, capid]
    R0 = types.vec8(1.0)
    x0 = types.vec8(0.0)
    for k in range(capstan.MAX_CAP_BENDS):
      if k < nbend:
        row = efcid0 + k
        R0[k] = 1.0 / wp.max(types.MJ_MINVAL, efc_D_in[worldid, row])
        x0[k] = ctx_Jaref_in[worldid, row]
    up, dn, em, eq, w, R, x = capstan.capstan_pad(
      nbend, capblock_beta_in[worldid, capid], capblock_weight_in[worldid, capid], R0, x0
    )
    c = capstan.capstan_tref(ten_tref_in, worldid, capblock_tendonid[capid])

    guess = int(0)
    use_guess = bool(False)
    if wp.static(WARMSTART):
      n = cap_tab_n_in[worldid, capid]
      if n > 0:
        al = ctx_alpha_in[worldid]
        kp = int(0)
        for kk in range(1, capstan.MAX_CAP_PIECES):
          if kk < n:
            if al >= cap_tab_a_in[worldid, capid, kk]:
              kp = kk
        guess = cap_tab_sig_in[worldid, capid, kp]
        use_guess = guess >= 0
    f, _cost, sig, rank = capstan.capstan_project_padded(up, dn, em, eq, w, c, R, x, guess, use_guess)
    if c <= 0.0:
      blk_state = types.ConstraintState.SATISFIED.value
    elif rank == nbend:
      blk_state = types.ConstraintState.QUADRATIC.value
    elif rank > 0:
      blk_state = types.ConstraintState.CONE.value
    else:
      blk_state = types.ConstraintState.LINEARNEG.value

    for k in range(capstan.MAX_CAP_BENDS):
      if k < nbend:
        row = efcid0 + k
        efc_force_out[worldid, row] = f[k]
        efc_state_out[worldid, row] = blk_state
        if wp.static(CONE_ROWS):
          if blk_state == types.ConstraintState.CONE.value:
            ctx_cone_coef_out[worldid, row] = types.vec6(0.0)
            ctx_cone_weight_out[worldid, row] = 0.0
            ctx_cone_base_out[worldid, row] = 0
    if wp.static(WARMSTART):
      cap_sigma_out[worldid, capid] = sig

    if wp.static(NEWTON):
      if blk_state == types.ConstraintState.CONE.value:
        h_ok = bool(True)
        for j in range(capstan.MAX_CAP_BENDS):
          if j < nbend:
            e = types.vec8(0.0)
            e[j] = 1.0
            _t, df, _n, _du, df_ok = capstan.capstan_face(sig, up, dn, em, w, 0.0, R, e)
            h_ok = h_ok and df_ok
            for k in range(capstan.MAX_CAP_BENDS):
              if k < nbend:
                cap_H_out[worldid, capid, k, j] = -df[k]
        if not h_ok:
          # Unlike C capstanFaceFactor (pivoted Cholesky F'F stays PSD if one column fails),
          # Warp accumulates unfactored dense J^T H J directly; zeroing a single column leaves
          # H asymmetric or indefinite, so zero the whole block and mark LINEARNEG (matches MJX).
          if wp.static(WARMSTART):
            cap_sigma_out[worldid, capid] = -1
          for k in range(capstan.MAX_CAP_BENDS):
            if k < nbend:
              efc_state_out[worldid, efcid0 + k] = types.ConstraintState.LINEARNEG.value
              for j in range(capstan.MAX_CAP_BENDS):
                if j < nbend:
                  cap_H_out[worldid, capid, k, j] = 0.0

  return kernel


def _update_constraint(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext | InverseContext,
  track_changes: bool = False,
  stable_fast: bool = False,
):
  """Update constraint arrays after each solve iteration."""
  _update_efc_force(m, d, ctx, track_changes)
  _update_qfrc_constraint(m, d, ctx, stable_fast)


def _update_efc_force(m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, track_changes: bool = False):
  """Update constraint forces and states, recording state changes if track_changes."""
  if d.njmax == 0:
    return
  if island.rows_in_island_order(d):
    # the island solver's own iterations track its rows' changes
    _island_solver().update_efc_force(m, d, ctx.Jaref, ctx.done)
    return
  cone_rows = isinstance(ctx, SolverContext) and ctx.cone_coef is not None
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  cone_changes = track_changes and isinstance(ctx, SolverContext) and ctx.cone_ids is not None
  kernel = _update_constraint_efc(
    track_changes, cone_rows, m.opt.integrator == types.IntegratorType.DISCRETE, cone_changes, det_atomics
  )
  sparse = m.is_sparse
  efc_stride = efc_threads_per_world(d.nworld, d.njmax, d.qacc.device, kernel) if sparse and not det_atomics else d.njmax
  wp.launch(
    kernel,
    dim=(d.nworld, efc_stride),
    inputs=[
      m.opt.impratio_invsqrt,
      d.ne,
      d.nf,
      d.nefc,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.frictionloss,
      d.njmax,
      efc_stride,
      ctx.Jaref,
      ctx.ls_exhausted,
      ctx.done,
    ],
    outputs=[
      d.efc.force,
      d.efc.state,
      ctx.quad_changed_ids,
      ctx.quad_changed_count,
      ctx.state_changed_count,
      ctx.cone_coef if cone_rows else None,
      ctx.cone_weight if cone_rows else None,
      ctx.cone_base if cone_rows else None,
    ],
  )

  if _has_capstan(m):
    warmstart = isinstance(ctx, SolverContext)
    compute_hess = warmstart and ctx.cap_H is not None and ctx.cap_H.shape[1] > 0
    wp.launch(
      _update_constraint_capstan(compute_hess, cone_rows, warmstart),
      dim=(d.nworld, m.ncapblock),
      inputs=[
        m.capblock_tendonid,
        d.ten_tref,
        d.efc.D,
        d.capblock_efcadr,
        d.capblock_num,
        d.capblock_beta,
        d.capblock_weight,
        ctx.Jaref,
        ctx.done,
        ctx.alpha if warmstart else None,
        ctx.cap_tab_n if warmstart else None,
        ctx.cap_tab_a if warmstart else None,
        ctx.cap_tab_sig if warmstart else None,
      ],
      outputs=[
        d.efc.force,
        d.efc.state,
        ctx.cap_sigma if warmstart else None,
        ctx.cap_H if compute_hess else None,
        ctx.cone_coef if cone_rows else None,
        ctx.cone_weight if cone_rows else None,
        ctx.cone_base if cone_rows else None,
      ],
    )


def _update_qfrc_constraint_rows(m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, changed: wp.array):
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  # a deterministic launch gives each thread one row, which adds one record per non-zero
  max_records = min(m.nv, m.max_efc_J_rownnz) if det_atomics else 0
  kernel = _update_constraint_init_qfrc_constraint_sparse(max_records, det_atomics)
  efc_stride = d.njmax if det_atomics else efc_threads_per_world(d.nworld, d.njmax, d.qacc.device, kernel)
  wp.launch(
    kernel,
    dim=(d.nworld, efc_stride),
    inputs=[
      d.nefc,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.force,
      d.njmax,
      efc_stride,
      changed,
      ctx.done,
    ],
    outputs=[d.qfrc_constraint],
  )


def _update_qfrc_constraint_blocks(m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, changed: wp.array):
  device = d.qacc.device
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  # one thread block per world, sized for a single resident wave: more waves only add scan barriers
  block_dim = 1
  if device.is_cuda:
    # probe at block_dim=32; the launch kernel caps registers to fit block_dim via launch_bounds
    probe = _update_constraint_init_qfrc_constraint_blocks(32, 1 if det_atomics else 0, det_atomics)
    block_size, _ = wp.get_suggested_block_size(probe, device)
    block_dim = max(1, min(block_size, efc_threads_per_world(d.nworld, d.njmax, device, probe, num_waves=1)))
  # a pass gives each thread at most one block's worth of columns
  max_records = ceil(d.njmax / block_dim) * m.max_efc_J_rownnz if det_atomics else 0
  wp.launch(
    _update_constraint_init_qfrc_constraint_blocks(block_dim, max_records, det_atomics),
    dim=(d.nworld, block_dim),
    inputs=[
      d.efc.jtdaj_adr,
      d.efc.jtdaj_nrow,
      d.efc.jtdaj_nblock,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.force,
      d.njmax,
      changed,
      ctx.done,
    ],
    outputs=[d.qfrc_constraint],
    block_dim=block_dim,
  )


def _update_qfrc_constraint(
  m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, stable_fast: bool = False, write_grad: bool = False
):
  """Update qfrc_constraint from the constraint forces, and ctx.grad if write_grad."""
  if island.rows_in_island_order(d):
    # Newton only: no CG gradient
    _island_solver().update_qfrc_constraint(m, d, ctx.done)
    return
  has_pressure = isinstance(ctx, SolverContext) and ctx.pressure is not None
  # qfrc_constraint = efc_J.T @ efc_force (+ J_p.T @ f_p for SPH pressure). Fast-path worlds with no
  # state flips skip the rebuild; the public value is recovered after the solve.
  changed = ctx.state_changed_count if stable_fast else d.nefc
  if d.njmax == 0:
    wp.launch(
      _zero_qfrc_constraint_active,
      dim=(d.nworld, m.nv),
      inputs=[ctx.done],
      outputs=[d.qfrc_constraint],
    )
  elif m.is_sparse:
    if has_pressure:
      wp.launch(
        _zero_qfrc_constraint_active,
        dim=(d.nworld, m.nv),
        inputs=[ctx.done],
        outputs=[d.qfrc_constraint],
      )
      _update_qfrc_constraint_rows(m, d, ctx, changed)
    else:
      # Newton builds JTDAJ blocks for its Hessian; they cover every row but DOF friction and capstan
      blocks = (not _use_cg(m)) and not _has_capstan(m)
      wp.launch(
        _init_qfrc_constraint_sparse(blocks),
        dim=(d.nworld, m.nv),
        inputs=[d.nf, d.efc.force, d.dof_frictionadr, changed, ctx.done],
        outputs=[d.qfrc_constraint],
      )
      if blocks:
        _update_qfrc_constraint_blocks(m, d, ctx, changed)
      else:
        _update_qfrc_constraint_rows(m, d, ctx, changed)
  else:
    wp.launch(
      _update_constraint_init_qfrc_constraint_dense(stable_fast, write_grad and not has_pressure),
      dim=(d.nworld, m.nv),
      inputs=[d.nefc, d.qfrc_smooth, d.efc.J, d.efc.force, d.efc.Ma, d.njmax, changed, ctx.done],
      outputs=[d.qfrc_constraint, ctx.grad if (write_grad and not has_pressure) else None],
    )

  if has_pressure:
    _pressure_add_qfrc_constraint(m, d, ctx.sph_state, ctx.pressure, ctx.done)

  # inverse dynamics keeps the rows' forces on sleeping DOFs unless discrete (as mj_invConstraint)
  if _hold_sleeping(m) and (isinstance(ctx, SolverContext) or m.opt.integrator == types.IntegratorType.DISCRETE):
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[d.qfrc_constraint],
    )

  if write_grad and (d.njmax == 0 or m.is_sparse or has_pressure):
    wp.launch(
      _update_gradient_grad_cg,
      dim=(d.nworld, m.nv),
      inputs=[d.qfrc_smooth, d.qfrc_constraint, d.efc.Ma, ctx.done],
      outputs=[ctx.grad],
    )


@wp.func
def _rescale_unchanged_search(grad_scale: float, alpha: float, grad_dot: float, newton_decrement: float):
  """The gradient scale, its square and the Newton decrement after a step along an unchanged search.

  The gradient stays stale at its last rebuilt value g. The true gradient is grad_scale * g,
  and a linesearch step alpha along the (equally stale) search direction changes it to
  (grad_scale - alpha) * g.
  """
  new_scale = grad_scale - alpha
  ratio = float(0.0)
  if grad_scale != 0.0:
    ratio = new_scale / grad_scale
  ratio_sq = ratio * ratio
  return new_scale, grad_dot * ratio_sq, newton_decrement * ratio_sq


@functools.lru_cache(maxsize=None)
def _update_gradient_zero_grad_dot_func(stable_fast: bool):
  STABLE_FAST = stable_fast

  @wp.func
  def update_gradient_zero_grad_dot_fn(
    # In:
    worldid: int,
    state_changed_count_in: wp.array[int],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_grad_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
    ctx_grad_scale_out: wp.array[float],
    ctx_search_unchanged_out: wp.array[bool],
  ):
    if wp.static(STABLE_FAST):
      ctx_search_unchanged_out[worldid] = ctx_done_in[worldid] or state_changed_count_in[worldid] == 0
    else:
      ctx_search_unchanged_out[worldid] = ctx_done_in[worldid]

    if ctx_done_in[worldid]:
      return

    # Fast path: the gradient and the search direction keep their direction.
    if wp.static(STABLE_FAST):
      if state_changed_count_in[worldid] == 0:
        grad_scale, grad_dot, newton_decrement = _rescale_unchanged_search(
          ctx_grad_scale_out[worldid], ctx_alpha_in[worldid], ctx_grad_dot_out[worldid], ctx_newton_decrement_out[worldid]
        )
        ctx_grad_dot_out[worldid] = grad_dot
        ctx_newton_decrement_out[worldid] = newton_decrement
        ctx_grad_scale_out[worldid] = grad_scale
        return

    ctx_grad_dot_out[worldid] = 0.0
    ctx_newton_decrement_out[worldid] = 0.0
    ctx_grad_scale_out[worldid] = 1.0

  return update_gradient_zero_grad_dot_fn


@cache_kernel
def _update_gradient_zero_grad_dot(stable_fast: bool):
  update_gradient_zero_grad_dot_fn = _update_gradient_zero_grad_dot_func(stable_fast)

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    state_changed_count_in: wp.array[int],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_grad_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
    ctx_grad_scale_out: wp.array[float],
    ctx_search_unchanged_out: wp.array[bool],
  ):
    worldid = wp.tid()
    update_gradient_zero_grad_dot_fn(
      worldid,
      state_changed_count_in,
      ctx_alpha_in,
      ctx_done_in,
      ctx_grad_dot_out,
      ctx_newton_decrement_out,
      ctx_grad_scale_out,
      ctx_search_unchanged_out,
    )

  return kernel


@functools.lru_cache(maxsize=None)
def _update_gradient_grad_func(stable_fast: bool):
  STABLE_FAST = stable_fast

  @wp.func
  def update_gradient_grad_fn(
    # Data in:
    qfrc_smooth_in: wp.array2d[float],
    qfrc_constraint_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    # In:
    worldid: int,
    dofid: int,
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_grad_out: wp.array2d[float],
    ctx_grad_dot_out: wp.array[float],
  ):
    if ctx_done_in[worldid]:
      return

    # Fast path: grad stays stale (see _update_gradient_zero_grad_dot).
    if wp.static(STABLE_FAST):
      if state_changed_count_in[worldid] == 0:
        return

    grad = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - qfrc_constraint_in[worldid, dofid]
    ctx_grad_out[worldid, dofid] = grad
    # the calling kernel's module options decide determinism
    wp.atomic_add(ctx_grad_dot_out, worldid, grad * grad)  # kernel_analyzer: ignore[atomic]

  return update_gradient_grad_fn


@cache_kernel
def _update_gradient_grad(stable_fast: bool, enable_sleep: bool = False, deterministic: bool = False):
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
  update_gradient_grad_fn = _update_gradient_grad_func(stable_fast)

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    qfrc_smooth_in: wp.array2d[float],
    qfrc_constraint_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    # In:
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_grad_out: wp.array2d[float],
    ctx_grad_dot_out: wp.array[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(enable_sleep):
      if ctx_done_in[worldid]:
        return
      if wp.static(stable_fast):
        if state_changed_count_in[worldid] == 0:
          return
      if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
        ctx_grad_out[worldid, dofid] = 0.0
        return
    update_gradient_grad_fn(
      qfrc_smooth_in,
      qfrc_constraint_in,
      efc_Ma_in,
      worldid,
      dofid,
      state_changed_count_in,
      ctx_done_in,
      ctx_grad_out,
      ctx_grad_dot_out,
    )

  return kernel


@wp.kernel
def _update_gradient_grad_cg(
  # Data in:
  qfrc_smooth_in: wp.array2d[float],
  qfrc_constraint_in: wp.array2d[float],
  efc_Ma_in: wp.array2d[float],
  # In:
  ctx_done_in: wp.array[bool],
  # Out:
  ctx_grad_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()

  if ctx_done_in[worldid]:
    return

  ctx_grad_out[worldid, dofid] = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - qfrc_constraint_in[worldid, dofid]


@wp.kernel(module="unique")
def _update_gradient_grad_tiled(
  # Model:
  nv: int,
  # Data in:
  qfrc_smooth_in: wp.array2d[float],
  qfrc_constraint_in: wp.array2d[float],
  efc_Ma_in: wp.array2d[float],
  # In:
  ctx_done_in: wp.array[bool],
  # Out:
  ctx_grad_out: wp.array2d[float],
  ctx_grad_dot_out: wp.array[float],
):
  worldid, tid = wp.tid()

  if ctx_done_in[worldid]:
    return

  local_grad_dot = float(0.0)
  BLOCK_DIM = wp.block_dim()

  for dofid in range(tid, nv, BLOCK_DIM):
    grad = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - qfrc_constraint_in[worldid, dofid]
    ctx_grad_out[worldid, dofid] = grad
    local_grad_dot += grad * grad

  grad_dot_tile = wp.tile(local_grad_dot, preserve_type=True)
  grad_dot_sum = wp.tile_reduce(wp.add, grad_dot_tile)

  if tid == 0:
    ctx_grad_dot_out[worldid] = grad_dot_sum[0]


# sparse Newton Hessian init: floats per 32 B sector, one lane each per (world, row)
_INIT_H_SECTOR = 8


@wp.func
def _is_dof_asleep(dof_treeid: wp.array[int], tree_awake_in: wp.array2d[int], worldid: int, dofid: int) -> bool:
  return tree_awake_in[worldid, dof_treeid[dofid]] == 0


@cache_kernel
def _update_gradient_init_h_sparse(
  has_friction: bool = True, enable_sleep: bool = False, permuted: bool = False, scatter_m: bool = False
):
  """Initializes upper triangle of ctx.h; when scatter_m=True, CSR M is scattered afterwards."""
  HAS_FRICTION = has_friction
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted
  READ_M = not scatter_m

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    M_elemid: wp.array2d[int],
    h_invperm: wp.array[int],
    # Data in:
    nf_in: wp.array[int],
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    dof_frictionadr_in: wp.array2d[int],
    # In:
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    worldid, i, lane = wp.tid()

    if ctx_done_in[worldid]:
      return

    # write whole 32 B sectors of the world's n x n block: a partially written sector costs a DRAM
    # read once h is not in L2 (Cholesky reads the upper triangle only, nothing the zeros below it)
    n = ctx_h_out.shape[1]
    sector = wp.static(_INIT_H_SECTOR)
    row_end = (i + 1) * n

    # a padded row only meets padded columns
    padded_i = i >= nv
    padded_next = i + 1 >= nv
    if wp.static(PERMUTED):
      dof_i = h_invperm[i] if not padded_i else -1
      dof_next = h_invperm[i + 1] if not padded_next else -1
    else:
      dof_i = i
      dof_next = i + 1
    if wp.static(ENABLE_SLEEP):
      # Treat sleeping DOFs as identity rows so frozen/stale M entries cannot poison Cholesky.
      if not padded_i and _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof_i):
        padded_i = True
      if not padded_next and _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof_next):
        padded_next = True

    # the sectors starting in row i, from the one holding its diagonal (the block starts on a
    # sector, n being a multiple of 4)
    first_sector = wp.max((i * n + sector - 1) // sector, (i * n + i) // sector)
    last_sector = (row_end - 1) // sector
    for s in range(first_sector, last_sector + 1):
      e = s * sector + lane
      # a sector spans rows i and i + 1 at most: where row i ends mid-sector, it writes the next
      # row's head too
      next_row = e >= row_end
      r = wp.where(next_row, i + 1, i)
      c = e - r * n
      h = float(0.0)
      if c >= r:
        dof_r = wp.where(next_row, dof_next, dof_i)
        padded_row = wp.where(next_row, padded_next, padded_i)
        padded = c >= nv
        if wp.static(PERMUTED):
          dof_c = h_invperm[c] if not padded else -1
        else:
          dof_c = c
        if wp.static(ENABLE_SLEEP):
          if not padded and _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof_c):
            padded = True
        if padded_row:
          # identity on padded dofs keeps the factorization well conditioned
          h = wp.where(r == c, 1.0, 0.0)
        elif not padded:
          if wp.static(READ_M):
            # sparse M is stored in the lower triangle; permuted order may flip dof_r and dof_c
            if wp.static(PERMUTED):
              elemid = M_elemid[wp.max(dof_r, dof_c), wp.min(dof_r, dof_c)]
            else:
              elemid = M_elemid[dof_c, dof_r]
            if elemid >= 0:
              h = M_in[worldid, elemid]
          # a DOF friction row (J = e_dof) has no JTDAJ block: it adds D to the diagonal while
          # quadratic
          if wp.static(HAS_FRICTION):
            if r == c and nf_in[worldid] > 0:
              efcid = dof_frictionadr_in[worldid, dof_r]
              if efcid >= 0:
                if efc_state_in[worldid, efcid] == types.ConstraintState.QUADRATIC.value:
                  h += efc_D_in[worldid, efcid]
      ctx_h_out[worldid, r, c] = h

  return kernel


@cache_kernel
def _scatter_m_h_sparse(enable_sleep: bool = False, permuted: bool = False):
  """Scatters sparse CSR M entries into the upper triangle of ctx.h (no M_elemid scan)."""
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    M_colind: wp.array[int],
    M_hinit_i: wp.array[int],
    h_perm: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    # In:
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    worldid, madr = wp.tid()
    if ctx_done_in[worldid]:
      return
    # sparse M is stored in the lower triangle (dof_r <= dof_c)
    dof_r = M_colind[madr]
    dof_c = M_hinit_i[madr]
    if wp.static(ENABLE_SLEEP):
      # Preserve identity rows/columns written for sleeping DOFs in _update_gradient_init_h_sparse.
      if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof_r) or _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof_c):
        return
    if wp.static(PERMUTED):
      pr = h_perm[dof_r]
      pc = h_perm[dof_c]
      r = wp.min(pr, pc)
      c = wp.max(pr, pc)
    else:
      r = dof_r
      c = dof_c
    val = M_in[worldid, madr]
    # only the diagonal can hold nonzero DOF friction from _update_gradient_init_h_sparse
    if r == c:
      ctx_h_out[worldid, r, c] += val
    else:
      ctx_h_out[worldid, r, c] = val

  return kernel


@cache_kernel
def _add_tendon_metric_dense(
  max_ten_J_rownnz: int, enable_sleep: bool = False, permuted: bool = False, deterministic: bool = False
):
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_ten_J_rownnz * (max_ten_J_rownnz - 1) // 2

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    h_perm: wp.array[int],
    # Data in:
    ten_J_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    efm_ts_in: wp.array2d[float],
    # In:
    ctx_done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    worldid, t = wp.tid()
    if ctx_done_in[worldid]:
      return
    ts = efm_ts_in[worldid, t]
    if ts != 0.0:
      radr = ten_J_rowadr[t]
      rnnz = ten_J_rownnz[t]
      for i in range(rnnz):
        c1 = ten_J_colind[radr + i]
        if wp.static(ENABLE_SLEEP):
          if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c1):
            continue
        v1 = ten_J_in[worldid, radr + i]
        ts_v1 = ts * v1
        p1 = h_perm[c1] if wp.static(PERMUTED) else c1
        for j in range(rnnz):
          c2 = ten_J_colind[radr + j]
          if c2 > c1:
            if wp.static(ENABLE_SLEEP):
              if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c2):
                continue
            v2 = ten_J_in[worldid, radr + j]
            if wp.static(PERMUTED):
              p2 = h_perm[c2]
              wp.atomic_add(h_out, worldid, wp.min(p1, p2), wp.max(p1, p2), ts_v1 * v2)
            else:
              wp.atomic_add(h_out, worldid, c1, c2, ts_v1 * v2)

  return kernel


@cache_kernel
def _add_actuator_metric_dense(nv: int, enable_sleep: bool = False, permuted: bool = False, deterministic: bool = False):
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = nv * (nv - 1) // 2

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    h_perm: wp.array[int],
    # Data in:
    moment_rownnz_in: wp.array2d[int],
    moment_rowadr_in: wp.array2d[int],
    moment_colind_in: wp.array2d[int],
    actuator_moment_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    efm_as_in: wp.array2d[float],
    # In:
    ctx_done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    worldid, a = wp.tid()
    if ctx_done_in[worldid]:
      return
    as_val = efm_as_in[worldid, a]
    if as_val != 0.0:
      radr = moment_rowadr_in[worldid, a]
      rnnz = moment_rownnz_in[worldid, a]
      for i in range(rnnz):
        c1 = moment_colind_in[worldid, radr + i]
        if wp.static(ENABLE_SLEEP):
          if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c1):
            continue
        v1 = actuator_moment_in[worldid, radr + i]
        as_v1 = as_val * v1
        p1 = h_perm[c1] if wp.static(PERMUTED) else c1
        for j in range(rnnz):
          c2 = moment_colind_in[worldid, radr + j]
          if c2 > c1:
            if wp.static(ENABLE_SLEEP):
              if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c2):
                continue
            v2 = actuator_moment_in[worldid, radr + j]
            if wp.static(PERMUTED):
              p2 = h_perm[c2]
              wp.atomic_add(h_out, worldid, wp.min(p1, p2), wp.max(p1, p2), as_v1 * v2)
            else:
              wp.atomic_add(h_out, worldid, c1, c2, as_v1 * v2)

  return kernel


@cache_kernel
def _add_efmK_metric_dense(lanes: int = 1, enable_sleep: bool = False, permuted: bool = False):
  """Adds upper-triangle entries of unique-column CSR efm_K into h without atomics."""
  LANES = lanes
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    efm_K_rownnz: wp.array[int],
    efm_K_rowadr: wp.array[int],
    efm_K_colind: wp.array[int],
    h_perm: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    efm_K_val_in: wp.array2d[float],
    # In:
    ctx_done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    worldid, r, lane = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(ENABLE_SLEEP):
      if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, r):
        return
    radr = efm_K_rowadr[r]
    rnnz = efm_K_rownnz[r]
    pr = h_perm[r] if wp.static(PERMUTED) else r
    for k in range(lane, rnnz, wp.static(LANES)):
      idx = radr + k
      c = efm_K_colind[idx]
      if c >= r:
        if wp.static(ENABLE_SLEEP):
          if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c):
            continue
        if wp.static(PERMUTED):
          pc = h_perm[c]
          h_out[worldid, wp.min(pr, pc), wp.max(pr, pc)] += efm_K_val_in[worldid, idx]
        else:
          h_out[worldid, r, c] += efm_K_val_in[worldid, idx]

  return kernel


@cache_kernel
def _add_flexcon_metric_dense(
  max_records: int, enable_sleep: bool = False, permuted: bool = False, deterministic: bool = False
):
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  @wp.kernel(module="unique", module_options=module_options)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    h_perm: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    contact_worldid_in: wp.array[int],
    nacon_in: wp.array[int],
    # In:
    efm_con_stride: int,
    efm_con_dof_in: wp.array2d[int],
    efm_con_val_in: wp.array2d[float],
    efm_con_scale_in: wp.array[float],
    efm_con_nnz_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    rowid = wp.tid()
    cid = rowid // efm_con_stride
    nacon = wp.min(nacon_in[0], contact_worldid_in.shape[0])
    if cid >= nacon:
      return
    worldid = contact_worldid_in[cid]
    if ctx_done_in[worldid]:
      return
    scale = efm_con_scale_in[rowid]
    nnz = efm_con_nnz_in[rowid]
    if scale != 0.0 and nnz > 0:
      for i in range(nnz):
        c1 = efm_con_dof_in[rowid, i]
        if wp.static(ENABLE_SLEEP):
          if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c1):
            continue
        s_v1 = scale * efm_con_val_in[rowid, i]
        p1 = h_perm[c1] if wp.static(PERMUTED) else c1
        for j in range(i, nnz):
          c2 = efm_con_dof_in[rowid, j]
          if wp.static(ENABLE_SLEEP):
            if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, c2):
              continue
          val = s_v1 * efm_con_val_in[rowid, j]
          if wp.static(PERMUTED):
            p2 = h_perm[c2]
            wp.atomic_add(h_out, worldid, wp.min(p1, p2), wp.max(p1, p2), val)
          else:
            wp.atomic_add(h_out, worldid, c1, c2, val)

  return kernel


@cache_kernel
def _add_rod_twist_metric_dense(enable_sleep: bool = False, permuted: bool = False):
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_timestep: wp.array[float],
    opt_disableflags: int,
    jnt_dofadr: wp.array[int],
    dof_treeid: wp.array[int],
    flex_bendingadr: wp.array[int],
    flex_bending: wp.array[float],
    flex_damping: wp.array[float],
    flex_rigid: wp.array[bool],
    h_perm: wp.array[int],
    flex_rod_has_twist: wp.array[bool],
    flex_rod_edgeadr: wp.array[int],
    flex_rod_edgenum: wp.array[int],
    flex_rodedge_jnt: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    ctx_done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    worldid, flexid = wp.tid()
    if ctx_done_in[worldid]:
      return
    if flex_rigid[flexid] or not support.rod_has_twist(flex_rod_has_twist, flexid):
      return
    h_dt = opt_timestep[worldid % opt_timestep.shape[0]]
    s1 = 0.0 if (opt_disableflags & types.DisableBit.SPRING) else h_dt * h_dt
    s2 = 0.0 if (opt_disableflags & types.DisableBit.DAMPER) else h_dt
    scale_f = s1 + s2 * wp.max(0.0, flex_damping[flexid])
    b_adr = flex_bendingadr[flexid]
    nhinge = int(flex_bending[b_adr])
    if scale_f <= 0.0 or nhinge <= 0:
      return
    eadr = flex_rod_edgeadr[flexid]
    for hi in range(nhinge):
      kt = flex_bending[b_adr + 1 + types.ROD_HINGE_SIZE * hi + 8]
      if kt <= 0.0:
        continue
      jnt0 = flex_rodedge_jnt[eadr + hi]
      jnt1 = flex_rodedge_jnt[eadr + hi + 1]
      dof0 = jnt_dofadr[jnt0] if jnt0 >= 0 else -1
      dof1 = jnt_dofadr[jnt1] if jnt1 >= 0 else -1
      if dof0 < 0 or dof1 < 0 or dof0 == dof1:
        continue
      if wp.static(ENABLE_SLEEP):
        if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof0) or _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dof1):
          continue
      if wp.static(PERMUTED):
        p0 = h_perm[dof0]
        p1 = h_perm[dof1]
        r = wp.min(p0, p1)
        c = wp.max(p0, p1)
      else:
        r = wp.min(dof0, dof1)
        c = wp.max(dof0, dof1)
      h_out[worldid, r, c] -= scale_f * 2.0 * kt

  return kernel


@wp.func
def _state_check(D: float, state: int, active: float) -> float:
  # rows past nefc have stale states and weights
  if active == 0.0:
    return 0.0
  if state == types.ConstraintState.QUADRATIC.value:
    return D
  return 0.0


@wp.func
def _active_check(tid: int, threshold: int) -> float:
  if tid >= threshold:
    return 0.0
  else:
    return 1.0


@wp.func
def _cone_virtual_row(
  # In:
  slot: int,
  condim: int,
  mu: float,
  D0: float,
  jaref0: float,
  u: types.vec6,
  tt: float,
  friction: types.vec5,
):
  """Coefficients over its contact's rows and weight of the virtual Hessian row of row `slot`.

  The cone curvature dm [(a - mu p)(a - mu p)' + s Z'(I - uu')Z] (a = mu J_0, Z rows f_d J_d,
  p = Z'u) splits over a Householder basis h_k of the tangent space with h_1 along u: slot 0 is
  a - mu p, slots 1..m-1 are Z'h_{slot+1}, slot m is Z'h_1 with weight (1 - |u|^2) dm s.
  """
  coef = types.vec6()
  mu2 = mu * mu
  dm = math.safe_div(D0, mu2 * (1.0 + mu2))
  if dm == 0.0:
    return coef, 0.0

  t = wp.max(wp.sqrt(tt), types.MJ_MINVAL)
  inv_t = math.safe_div(1.0, t)
  uhat = u * inv_t
  uu = wp.dot(uhat, uhat)
  s = mu2 * (1.0 - jaref0 * inv_t)

  if slot == 0:
    coef[0] = mu
    for dim in range(1, 6):
      if dim < condim:
        coef[dim] = -mu * uhat[dim] * friction[dim - 1]
    return coef, dm

  # Householder reflector mapping e_1 to -+u/|u| (e_1 if u = 0)
  r = wp.sqrt(uu)
  v = types.vec6()
  if r > 0.0:
    v = uhat * (1.0 / r)
  else:
    v[1] = 1.0
  v[1] = v[1] + wp.where(v[1] >= 0.0, 1.0, -1.0)
  vv = wp.dot(v, v)

  col = slot + 1
  weight = dm * s
  if slot == condim - 1:
    col = 1
    weight = dm * s * (1.0 - uu)
  vcol = float(0.0)
  for dim in range(1, 6):
    if dim == col:
      vcol = v[dim]
  scale = -2.0 * vcol / vv
  for dim in range(1, 6):
    if dim < condim:
      h = scale * v[dim]
      if dim == col:
        h += 1.0
      coef[dim] = h * friction[dim - 1]
  return coef, weight


@wp.func
def _row_weight(D: float, state: int, cone_weight: float, active: float) -> float:
  # rows past nefc have stale states
  if active == 0.0:
    return 0.0
  if state == types.ConstraintState.QUADRATIC.value:
    return D
  if state == types.ConstraintState.CONE.value:
    return cone_weight
  return 0.0


@wp.func
def _is_cone(state: int, active: float) -> int:
  return wp.where(active != 0.0 and state == types.ConstraintState.CONE.value, 1, 0)


@wp.func
def _rewrite_cone_rows(
  # Data in:
  efc_J_in: wp.array3d[float],
  efc_state_in: wp.array2d[int],
  # In:
  ctx_cone_coef_in: wp.array2d[types.vec6],
  ctx_cone_base_in: wp.array2d[int],
  worldid: int,
  rank: int,
  lanes: int,
  nefc_world: int,
  k: int,
  nrow: int,
  ncol: int,
  J_kj: Any,
):
  """Replaces the cone-state rows of the shared Jacobian chunk with their virtual rows."""
  for it in range((nrow * ncol + lanes - 1) // lanes):
    e = it * lanes + rank
    in_tile = e < nrow * ncol
    ec = wp.where(in_tile, e, 0)
    erow = ec // ncol
    dofid = ec - erow * ncol
    efcid = k + erow
    enable = in_tile and (efcid < nefc_world)
    if enable:
      enable = efc_state_in[worldid, efcid] == types.ConstraintState.CONE.value
    value = float(0.0)
    if enable:
      base = ctx_cone_base_in[worldid, efcid]
      coef = ctx_cone_coef_in[worldid, efcid]
      # zero past condim
      for dim in range(6):
        if coef[dim] != 0.0:
          value += coef[dim] * efc_J_in[worldid, base + dim, dofid]
    wp.tile_scatter_masked(J_kj, erow, dofid, value, enable)


def jtdaj_upper_nblock(nv_pad: int) -> int:
  """Number of 4x2 blocks that cover the upper triangle of the nv_pad x nv_pad Hessian."""
  assert nv_pad % 4 == 0
  return sum(nv_pad // 2 - 2 * blockrow for blockrow in range(nv_pad // 4))


def _jtdaj_dense_block_dim(m: types.Model) -> int:
  """Block dimension of the dense Hessian kernel: the warps for one thread per 4x2 block."""
  block_dim = ((jtdaj_upper_nblock(m.nv_pad) + 31) // 32) * 32
  # every thread of the block takes part in rewriting the elliptic cone rows
  if m.opt.cone == types.ConeType.ELLIPTIC:
    block_dim = max(block_dim, 64)
  return min(m.block_dim.update_gradient_JTDAJ_dense, block_dim)


@wp.func
def jtdaj_upper_add(
  # Model:
  nv_pad: int,
  # In:
  D: Any,
  J: Any,
  nrow: int,
  nblock: int,
  rank: int,
  lanes: int,
  # Out:
  h_out: Any,
):
  """Adds J' D J of a chunk of rows to the upper triangle of h; every thread must call it.

  D, J and h are shared tiles. Thread `rank` sums the 4x2 blocks rank, rank + lanes, ... in
  registers.
  """
  for it in range((nblock + lanes - 1) // lanes):
    blockid = it * lanes + rank
    active = blockid < nblock
    # first row and column dof of a 4x2 block; blocks of a block row start at its diagonal
    # found before the branch (faster); a thread without a block takes block 0 and skips the loop
    ncol = nv_pad // 2
    blockrow = int(0)
    blockcol = wp.where(active, blockid, 0)
    while blockcol >= ncol:
      blockcol -= ncol
      ncol -= 2
      blockrow += 1
    dofi = 4 * blockrow
    dofj = dofi + 2 * blockcol
    sum0 = wp.vec4()
    sum1 = wp.vec4()
    if active:
      for row in range(nrow):
        J_i = wp.vec4(
          wp.tile_extract(J, row, dofi),
          wp.tile_extract(J, row, dofi + 1),
          wp.tile_extract(J, row, dofi + 2),
          wp.tile_extract(J, row, dofi + 3),
        )
        D_row = wp.tile_extract(D, row)
        sum0 += J_i * (D_row * wp.tile_extract(J, row, dofj))
        sum1 += J_i * (D_row * wp.tile_extract(J, row, dofj + 1))
    for i in range(4):
      wp.tile_scatter_add(h_out, dofi + i, dofj, sum0[i], active, atomic=False)
      wp.tile_scatter_add(h_out, dofi + i, dofj + 1, sum1[i], active, atomic=False)


@functools.lru_cache(maxsize=None)
def _update_gradient_JTDAJ_dense_tiled_func(
  nv_pad: int, tile_size: int, njmax: int, nC: int, elliptic: bool = False, enable_sleep: bool = False
):
  """Upper triangle of the dense Hessian h = M + J' D J of one world, for its block of threads."""
  if njmax < tile_size:
    tile_size = njmax
  TILE_SIZE_K = tile_size
  ELLIPTIC = elliptic
  NBLOCK = jtdaj_upper_nblock(nv_pad)
  ENABLE_SLEEP = enable_sleep

  @wp.func
  def update_gradient_JTDAJ_dense_tiled_fn(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    M_colind: wp.array[int],  # column index of each CSR entry
    M_hinit_i: wp.array[int],  # row index of each CSR entry
    # Data in:
    nefc_in: wp.array[int],
    M_in: wp.array2d[float],  # CSR M (nworld, nC)
    tree_awake_in: wp.array2d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    worldid: int,
    rank: int,
    ctx_done_in: wp.array[bool],
    ctx_cone_coef_in: wp.array2d[types.vec6],
    ctx_cone_weight_in: wp.array2d[float],
    ctx_cone_base_in: wp.array2d[int],
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    if ctx_done_in[worldid]:
      return

    nefc = wp.min(nefc_in[worldid], njmax)

    # CSR entries have unique destinations, so initializing M needs no atomics.
    # Densify M's upper triangle from CSR into the shared H tile (Cholesky reads fill_mode="upper").
    # Entry (i, col<=i) of M goes to the upper position (col, i); the lower triangle stays zero.
    m_tile = wp.tile_zeros(shape=(wp.static(nv_pad * nv_pad),), dtype=float, storage="shared")
    # Uniform trip count from the RUNTIME lane count: every lane iterates iters times (so the
    # collective scatter is always called by all lanes -- a divergent range(rank, nC, bd)
    # deadlocks). wp.block_dim() is 1 on the CPU backend, so lane 0 then covers every entry.
    lanes = wp.block_dim()
    iters = (nC + lanes - 1) // lanes
    for it in range(iters):
      e = it * lanes + rank
      enable = e < nC
      ec = wp.where(enable, e, 0)
      row = M_hinit_i[ec]
      col = M_colind[ec]
      pos = col * nv_pad + row
      if wp.static(ENABLE_SLEEP):
        # Put identity on sleeping DOFs so frozen/stale M entries cannot poison Cholesky.
        if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, row):
          val = 1.0
          enable = enable and (col == row)
        else:
          val = M_in[worldid, ec]
      else:
        val = M_in[worldid, ec]
      wp.tile_scatter_masked(m_tile, pos, val, enable)
    # identity on padded dofs keeps the factorization well conditioned
    for it in range((nv_pad - nv + lanes - 1) // lanes):
      dofid = nv + it * lanes + rank
      enable = dofid < nv_pad
      wp.tile_scatter_masked(m_tile, wp.where(enable, dofid * (nv_pad + 1), 0), 1.0, enable)
    sum_val = wp.tile_reshape(m_tile, (nv_pad, nv_pad))
    # row weights of a chunk, shared so that every thread can read them
    D_shared = wp.tile_empty(shape=TILE_SIZE_K, dtype=float, storage="shared")

    # Each block of threads sums one world's Hessian over all row chunks
    for k in range(0, njmax, TILE_SIZE_K):
      if k >= nefc:
        break

      if wp.static(ELLIPTIC):
        J_kj = wp.tile_load(efc_J_in[worldid], shape=(TILE_SIZE_K, nv_pad), offset=(k, 0), bounds_check=False, storage="shared")
        # not a shared wp.func: Warp does not reserve shared memory for a tile returned by one
        state = wp.tile_load(efc_state_in[worldid], shape=TILE_SIZE_K, offset=k, bounds_check=False)
        D_k = wp.tile_load(efc_D_in[worldid], shape=TILE_SIZE_K, offset=k, bounds_check=False)
        cone_weight = wp.tile_load(ctx_cone_weight_in[worldid], shape=TILE_SIZE_K, offset=k, bounds_check=False)
        active = wp.tile_map(
          _active_check, wp.tile_arange(TILE_SIZE_K, dtype=int), wp.tile_ones(shape=TILE_SIZE_K, dtype=int) * (nefc - k)
        )
        D_k = wp.tile_map(_row_weight, D_k, state, cone_weight, active)
        if wp.tile_reduce(wp.add, wp.tile_map(_is_cone, state, active))[0] > 0:
          _rewrite_cone_rows(
            efc_J_in, efc_state_in, ctx_cone_coef_in, ctx_cone_base_in, worldid, rank, lanes, nefc, k, TILE_SIZE_K, nv_pad, J_kj
          )
      else:
        # AD: leaving bounds-check disabled here because I'm not entirely sure that
        # everything always hits the fast path. The padding takes care of any
        #  potential OOB accesses.
        J_kj = wp.tile_load(efc_J_in[worldid], shape=(TILE_SIZE_K, nv_pad), offset=(k, 0), bounds_check=False, storage="shared")

        # state check
        D_k = wp.tile_load(efc_D_in[worldid], shape=TILE_SIZE_K, offset=k, bounds_check=False)
        state = wp.tile_load(efc_state_in[worldid], shape=TILE_SIZE_K, offset=k, bounds_check=False)
        active = wp.tile_map(
          _active_check, wp.tile_arange(TILE_SIZE_K, dtype=int), wp.tile_ones(shape=TILE_SIZE_K, dtype=int) * (nefc - k)
        )
        D_k = wp.tile_map(_state_check, D_k, state, active)

      # only the upper triangle of h is read
      wp.tile_assign(D_shared, D_k)
      jtdaj_upper_add(nv_pad, D_shared, J_kj, TILE_SIZE_K, NBLOCK, rank, lanes, sum_val)

    wp.tile_store(ctx_h_out[worldid], sum_val, bounds_check=False)

  return update_gradient_JTDAJ_dense_tiled_fn


@cache_kernel
def _update_gradient_JTDAJ_dense_tiled(
  nv_pad: int, tile_size: int, njmax: int, nC: int, elliptic: bool = False, enable_sleep: bool = False
):
  update_gradient_JTDAJ_dense_tiled_fn = _update_gradient_JTDAJ_dense_tiled_func(
    nv_pad, tile_size, njmax, nC, elliptic, enable_sleep
  )

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    M_colind: wp.array[int],  # column index of each CSR entry
    M_hinit_i: wp.array[int],  # row index of each CSR entry
    # Data in:
    nefc_in: wp.array[int],
    M_in: wp.array2d[float],  # CSR M (nworld, nC)
    tree_awake_in: wp.array2d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    ctx_done_in: wp.array[bool],
    ctx_cone_coef_in: wp.array2d[types.vec6],
    ctx_cone_weight_in: wp.array2d[float],
    ctx_cone_base_in: wp.array2d[int],
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    worldid, rank = wp.tid()
    update_gradient_JTDAJ_dense_tiled_fn(
      nv,
      dof_treeid,
      M_colind,
      M_hinit_i,
      nefc_in,
      M_in,
      tree_awake_in,
      efc_J_in,
      efc_D_in,
      efc_state_in,
      worldid,
      rank,
      ctx_done_in,
      ctx_cone_coef_in,
      ctx_cone_weight_in,
      ctx_cone_base_in,
      ctx_h_out,
    )

  return kernel


@wp.func
def _elliptic_hessian_entry_from_projections(
  # In:
  dm: float,
  mu: float,
  mu_n_over_t: float,
  tangent_diag: float,
  z01: float,
  z02: float,
  projection1: float,
  projection2: float,
  tangent_dot: float,
) -> float:
  # Contract the diagonal-plus-rank-one curvature without materializing the cone Hessian.
  return dm * (
    z01 * z02
    - mu * (z01 * projection2 + z02 * projection1)
    + mu_n_over_t * projection1 * projection2
    + tangent_diag * tangent_dot
  )


@functools.lru_cache(maxsize=None)
def _update_gradient_cholesky_func(tile_size: int, skip_noflip: bool = False):
  SKIP_NOFLIP = skip_noflip
  newton_tile = create_newton_tile_func(tile_size)

  @wp.func
  def update_gradient_cholesky_fn(
    # In:
    worldid: int,
    ctx_grad_in: wp.array2d[float],
    h_in: wp.array3d[float],
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    if ctx_done_in[worldid]:
      return

    # Fast path: skip the solve (see the blocked skip_unchanged variant).
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    sums = newton_tile(h_in[worldid], 0, ctx_grad_in[worldid], 0, ctx_search_out[worldid])
    ctx_search_dot_out[worldid] = sums[0]
    ctx_newton_decrement_out[worldid] = sums[1]

  return update_gradient_cholesky_fn


@cache_kernel
def _update_gradient_cholesky(tile_size: int, skip_noflip: bool = False):
  update_gradient_cholesky_fn = _update_gradient_cholesky_func(tile_size, skip_noflip)

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    ctx_grad_in: wp.array2d[float],
    h_in: wp.array3d[float],
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid = wp.tid()
    update_gradient_cholesky_fn(
      worldid,
      ctx_grad_in,
      h_in,
      state_changed_count_in,
      ctx_done_in,
      ctx_search_out,
      ctx_search_dot_out,
      ctx_newton_decrement_out,
    )

  return kernel


@cache_kernel
def _detect_h_tile_sparsity(tile_size: int, skip_unchanged: bool = False, skip_noflip: bool = False):
  TILE_SIZE = tile_size
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    ctx_h_in: wp.array3d[float],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    tile_nz_out: wp.array3d[int],
  ):
    worldid, pair_id, lane = wp.tid()

    if ctx_done_in[worldid]:
      return

    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return

    ti = int((wp.sqrt(float(8 * pair_id + 1)) - 1.0) * 0.5)
    while ti * (ti + 1) // 2 > pair_id:
      ti -= 1
    while (ti + 1) * (ti + 2) // 2 <= pair_id:
      ti += 1
    tk = pair_id - ti * (ti + 1) // 2

    # Note: with incremental H updates, subtracting removed constraints can leave
    # tiny float32 cancellation residues that keep a tile marked nonzero; this only
    # reduces sparsity and does not affect numerical correctness.
    STRIDE = wp.block_dim()
    nz = int(0)
    base_r = tk * wp.static(TILE_SIZE)
    base_c = ti * wp.static(TILE_SIZE)
    for c_off in range(lane, wp.static(TILE_SIZE), STRIDE):
      col = base_c + c_off
      r_end = c_off if tk == ti else wp.static(TILE_SIZE)
      for r in range(r_end):
        if ctx_h_in[worldid, base_r + r, col] != 0.0:
          nz = 1
          break
      if nz != 0:
        break

    nz_tile = wp.tile(nz, preserve_type=True)
    nz_sum = wp.tile_reduce(wp.add, nz_tile)[0]
    if lane == 0:
      tile_nz_out[worldid, tk, ti] = wp.where(nz_sum > 0, 1, 0)

  return kernel


@cache_kernel
def _init_h_tile_masks(nwords: int, skip_unchanged: bool = False, skip_noflip: bool = False):
  NWORDS = nwords
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    M_tile_colmask: wp.array2d[wp.uint64],
    M_tile_offdiag: wp.array[int],
    # In:
    ctx_done_in: wp.array[bool],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    col_mask_out: wp.array3d[wp.uint64],
    tile_offdiag_out: wp.array2d[int],
  ):
    """Resets col_mask and tile_offdiag to the tile pattern of M."""
    worldid, tk = wp.tid()

    if ctx_done_in[worldid]:
      return

    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return

    for w in range(wp.static(NWORDS)):
      col_mask_out[worldid, tk, w] = M_tile_colmask[tk, w]
    tile_offdiag_out[worldid, tk] = M_tile_offdiag[tk]

  return kernel


@wp.func
def _block_col_nonzero(efc_J_in: wp.array3d[float], worldid: int, rowadr: int, rownnz: int, nrow: int, pos: int) -> bool:
  for r in range(nrow):
    if efc_J_in[worldid, 0, rowadr + r * rownnz + pos] != 0.0:
      return True
  return False


@wp.func
def _emit_efc_tile_word(
  # In:
  worldid: int,
  word_idx: int,
  lower_word: wp.uint64,
  tiles: wp.uint64,
  multi: wp.uint64,
  # Out:
  col_mask_out: wp.array3d[wp.uint64],
  tile_offdiag_out: wp.array2d[int],
):
  """ORs coupled tile bits from one 64-tile word into col_mask_out and tile_offdiag_out."""
  m = tiles
  while m != wp.uint64(0):
    tb = ctz64(m)
    m = m & (m - wp.uint64(1))
    t = word_idx * 64 + tb
    bit = wp.uint64(1) << wp.uint64(tb)
    if word_idx > 0 and lower_word != wp.uint64(0):
      wp.atomic_or(col_mask_out, worldid, t, 0, lower_word)
    above = tiles & (bit - wp.uint64(1))
    if above != wp.uint64(0):
      wp.atomic_or(col_mask_out, worldid, t, word_idx, above)
    if (multi & bit) != wp.uint64(0):
      tile_offdiag_out[worldid, t] = 1


@wp.func
def _mark_tile_pair(
  # In:
  worldid: int,
  ta: int,
  tb: int,
  # Out:
  col_mask_out: wp.array3d[wp.uint64],
  tile_offdiag_out: wp.array2d[int],
):
  """Records symmetric coupling between tiles ta and tb into upper-triangular col_mask_out."""
  if tb == ta:
    tile_offdiag_out[worldid, ta] = 1
  elif tb > ta:
    w_a = ta // 64
    wp.atomic_or(col_mask_out, worldid, tb, w_a, wp.uint64(1) << wp.uint64(ta - w_a * 64))
  else:
    w_b = tb // 64
    wp.atomic_or(col_mask_out, worldid, ta, w_b, wp.uint64(1) << wp.uint64(tb - w_b * 64))


@cache_kernel
def _mark_h_tile_pattern_efc(
  nwords: int,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  tile_size: int = types.TILE_SIZE_JTDAJ_DENSE,
  permuted: bool = False,
  has_capstan: bool = False,
):
  NWORDS = nwords
  TILE_SIZE = tile_size
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip
  PERMUTED = permuted
  HAS_CAPSTAN = has_capstan

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    cap_tendonid: wp.array[int],
    h_perm: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_state_in: wp.array2d[int],
    # In:
    ctx_done_in: wp.array[bool],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    col_mask_out: wp.array3d[wp.uint64],
    tile_offdiag_out: wp.array2d[int],
  ):
    """Adds the J' * D * J tiles of the rows that contribute to H."""
    worldid, efcid = wp.tid()

    nefc = wp.min(nefc_in[worldid], efc_J_rownnz_in.shape[1])
    if efcid >= nefc or ctx_done_in[worldid]:
      return

    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return

    state = efc_state_in[worldid, efcid]
    if state != types.ConstraintState.QUADRATIC.value and state != types.ConstraintState.CONE.value:
      return

    # A cone block couples the columns of all its rows, which follow the head row with the same
    # support, so the head row marks the columns nonzero in any of them.
    nrow = int(1)
    if state == types.ConstraintState.CONE.value:
      is_capstan = bool(False)
      if wp.static(HAS_CAPSTAN):
        is_capstan = efc_type_in[worldid, efcid] == types.ConstraintType.FRICTION_CAPSTAN.value
      if is_capstan:
        tenid = cap_tendonid[efc_id_in[worldid, efcid]]
        if efcid > 0 and efc_type_in[worldid, efcid - 1] == types.ConstraintType.FRICTION_CAPSTAN.value:
          if cap_tendonid[efc_id_in[worldid, efcid - 1]] == tenid:
            return
        while efcid + nrow < nefc and efc_type_in[worldid, efcid + nrow] == types.ConstraintType.FRICTION_CAPSTAN.value:
          if cap_tendonid[efc_id_in[worldid, efcid + nrow]] != tenid:
            break
          nrow += 1
      else:
        conid = efc_id_in[worldid, efcid]
        if efcid != contact_efc_address_in[conid, 0]:
          return
        # a contact that overflows njmax keeps only its leading rows
        nrow = wp.min(contact_dim_in[conid], nefc - efcid)

    rownnz = efc_J_rownnz_in[worldid, efcid]
    rowadr = efc_J_rowadr_in[worldid, efcid]

    # up to two words (<= 128 tiles): collect the row's tiles in registers in a single pass
    if wp.static(NWORDS <= 2):
      t0 = wp.uint64(0)
      t1 = wp.uint64(0)
      m0 = wp.uint64(0)
      m1 = wp.uint64(0)
      for a in range(rownnz):
        # sparse J keeps structural zeros, e.g. flex vertices with zero barycentric weight
        if _block_col_nonzero(efc_J_in, worldid, rowadr, rownnz, nrow, a):
          col_a = efc_J_colind_in[worldid, 0, rowadr + a]
          if wp.static(PERMUTED):
            col_a = h_perm[col_a]
          t = col_a // wp.static(TILE_SIZE)
          if wp.static(NWORDS == 1) or t < 64:
            bit = wp.uint64(1) << wp.uint64(t)
            m0 = m0 | (t0 & bit)
            t0 = t0 | bit
          else:
            bit = wp.uint64(1) << wp.uint64(t - 64)
            m1 = m1 | (t1 & bit)
            t1 = t1 | bit
      _emit_efc_tile_word(worldid, 0, wp.uint64(0), t0, m0, col_mask_out, tile_offdiag_out)
      if wp.static(NWORDS == 2):
        _emit_efc_tile_word(worldid, 1, t0, t1, m1, col_mask_out, tile_offdiag_out)
      return

    prev_ta = int(-1)
    for a in range(rownnz):
      if not _block_col_nonzero(efc_J_in, worldid, rowadr, rownnz, nrow, a):
        continue
      col_a = efc_J_colind_in[worldid, 0, rowadr + a]
      if wp.static(PERMUTED):
        col_a = h_perm[col_a]
      ta = col_a // wp.static(TILE_SIZE)
      # Partial dedup when PERMUTED splits tile-contiguous columns; writes below are idempotent
      if ta == prev_ta:
        continue
      prev_ta = ta
      w_a = ta // 64
      bit_a = wp.uint64(1) << wp.uint64(ta - w_a * 64)
      nsame = int(0)
      for b in range(rownnz):
        if not _block_col_nonzero(efc_J_in, worldid, rowadr, rownnz, nrow, b):
          continue
        col_b = efc_J_colind_in[worldid, 0, rowadr + b]
        if wp.static(PERMUTED):
          col_b = h_perm[col_b]
        tb = col_b // wp.static(TILE_SIZE)
        if tb == ta:
          nsame += 1
        elif tb > ta:
          wp.atomic_or(col_mask_out, worldid, tb, w_a, bit_a)
      if nsame > 1:
        tile_offdiag_out[worldid, ta] = 1

  return kernel


@cache_kernel
def _mark_h_tile_pattern_csr_rank1(
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  tile_size: int = types.TILE_SIZE_JTDAJ_DENSE,
  permuted: bool = False,
):
  """Marks H tiles coupled by rank-1 CSR discrete metric rows (tendons or actuators)."""
  TILE_SIZE = tile_size
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    h_perm: wp.array[int],
    # In:
    rownnz_in: wp.array2d[int],
    rowadr_in: wp.array2d[int],
    colind_in: wp.array2d[int],
    val_in: wp.array2d[float],
    scale_in: wp.array2d[float],
    ctx_done_in: wp.array[bool],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    col_mask_out: wp.array3d[wp.uint64],
    tile_offdiag_out: wp.array2d[int],
  ):
    worldid, rowid = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return
    if scale_in[worldid, rowid] == 0.0:
      return
    row_w = worldid % rownnz_in.shape[0]
    nnz = rownnz_in[row_w, rowid]
    if nnz <= 1:
      return
    col_w = worldid % colind_in.shape[0]
    adr = rowadr_in[row_w, rowid]
    for a in range(nnz):
      if val_in[worldid, adr + a] == 0.0:
        continue
      col_a = colind_in[col_w, adr + a]
      if wp.static(PERMUTED):
        col_a = h_perm[col_a]
      ta = col_a // wp.static(TILE_SIZE)
      for b in range(a + 1, nnz):
        if val_in[worldid, adr + b] == 0.0:
          continue
        col_b = colind_in[col_w, adr + b]
        if wp.static(PERMUTED):
          col_b = h_perm[col_b]
        tb = col_b // wp.static(TILE_SIZE)
        _mark_tile_pair(worldid, ta, tb, col_mask_out, tile_offdiag_out)

  return kernel


@cache_kernel
def _mark_h_tile_pattern_efm_con(
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  tile_size: int = types.TILE_SIZE_JTDAJ_DENSE,
  permuted: bool = False,
):
  """Marks H tiles coupled by discrete contact/friction rank-1 rows (efm_con)."""
  TILE_SIZE = tile_size
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    h_perm: wp.array[int],
    # In:
    con_stride: int,
    con_worldid_in: wp.array[int],
    con_count_in: wp.array[int],
    efm_con_dof_in: wp.array2d[int],
    efm_con_val_in: wp.array2d[float],
    efm_con_scale_in: wp.array[float],
    efm_con_nnz_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    col_mask_out: wp.array3d[wp.uint64],
    tile_offdiag_out: wp.array2d[int],
  ):
    cid = wp.tid()
    slot = cid // con_stride
    if slot >= wp.min(con_count_in[0], con_worldid_in.shape[0]):
      return
    worldid = con_worldid_in[slot]
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return
    nnz = efm_con_nnz_in[cid]
    if nnz <= 1 or efm_con_scale_in[cid] == 0.0:
      return
    for a in range(nnz):
      if efm_con_val_in[cid, a] == 0.0:
        continue
      dof_a = efm_con_dof_in[cid, a]
      if wp.static(PERMUTED):
        dof_a = h_perm[dof_a]
      ta = dof_a // wp.static(TILE_SIZE)
      for b in range(a + 1, nnz):
        if efm_con_val_in[cid, b] == 0.0:
          continue
        dof_b = efm_con_dof_in[cid, b]
        if wp.static(PERMUTED):
          dof_b = h_perm[dof_b]
        tb = dof_b // wp.static(TILE_SIZE)
        _mark_tile_pair(worldid, ta, tb, col_mask_out, tile_offdiag_out)

  return kernel


@cache_kernel
def _symbolic_h_tile_init_from_nz(ntiles: int, skip_unchanged: bool = False, skip_noflip: bool = False):
  """Initializes col_mask and tile_is_diag from tile_nz in parallel across (world, tile)."""
  NWORDS = (ntiles + 63) // 64
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    tile_nz_in: wp.array3d[int],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    col_mask_out: wp.array3d[wp.uint64],
    tile_is_diag_out: wp.array2d[int],
  ):
    worldid, tk = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return

    for w in range(wp.static(NWORDS)):
      mask = wp.uint64(0)
      ti_end = wp.min((w + 1) * 64, tk)
      for ti in range(w * 64, ti_end):
        if tile_nz_in[worldid, ti, tk] > 0:
          mask = mask | (wp.uint64(1) << wp.uint64(ti - w * 64))
      col_mask_out[worldid, tk, w] = mask
    tile_is_diag_out[worldid, tk] = tile_nz_in[worldid, tk, tk]

  return kernel


@cache_kernel
def _symbolic_h_tile_cholesky(
  ntiles: int,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
):
  """Elimination-tree fill-in of the reverse block Cholesky column masks."""
  NTILES = ntiles
  NWORDS = (ntiles + 63) // 64
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    col_mask_out: wp.array3d[wp.uint64],
  ):
    worldid = wp.tid()

    if ctx_done_in[worldid]:
      return

    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return

    # Fill-in only needs to reach the elimination-tree parent (the next tile eliminated);
    # the parent passes it on to the remaining coupled tiles.
    for tk in range(NTILES - 1, -1, -1):
      parent = int(-1)
      for w_rev in range(wp.static(NWORDS)):
        w = wp.static(NWORDS) - 1 - w_rev
        cmask = col_mask_out[worldid, tk, w]
        if parent < 0 and cmask != wp.uint64(0):
          parent = w * 64 + 63 - clz64(cmask)
      if parent >= 0:
        p_w = parent // 64
        below_parent = (wp.uint64(1) << wp.uint64(parent - p_w * 64)) - wp.uint64(1)
        for w in range(wp.static(NWORDS)):
          cmask = col_mask_out[worldid, tk, w]
          if w == p_w:
            cmask = cmask & below_parent
          if w <= p_w and cmask != wp.uint64(0):
            col_mask_out[worldid, parent, w] = col_mask_out[worldid, parent, w] | cmask

  return kernel


@cache_kernel
def _symbolic_h_tile_transpose(
  ntiles: int,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  build_col_list: bool = False,
):
  """Builds row_mask, col_list/col_cnt, and tile_is_diag in parallel across (world, tile)."""
  NTILES = ntiles
  NWORDS = (ntiles + 63) // 64
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip
  BUILD_COL_LIST = build_col_list

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    col_mask_in: wp.array3d[wp.uint64],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    row_mask_out: wp.array3d[wp.uint64],
    tile_is_diag_out: wp.array2d[int],
    col_list_out: wp.array3d[int],
    col_cnt_out: wp.array2d[int],
  ):
    worldid, ti = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        return

    is_diag = tile_is_diag_out[worldid, ti] == 0
    cnt = int(0)
    for w in range(wp.static(NWORDS)):
      cm = col_mask_in[worldid, ti, w]
      if cm != wp.uint64(0):
        is_diag = False
      if wp.static(BUILD_COL_LIST):
        while cm != wp.uint64(0):
          r = w * 64 + ctz64(cm)
          cm = cm & (cm - wp.uint64(1))
          col_list_out[worldid, ti, cnt] = r
          cnt += 1
    if wp.static(BUILD_COL_LIST):
      col_cnt_out[worldid, ti] = cnt

    ti_w = ti // 64
    ti_bit = wp.uint64(1) << wp.uint64(ti - ti_w * 64)
    for w in range(wp.static(NWORDS)):
      rm = wp.uint64(0)
      tk_start = wp.max(w * 64, ti + 1)
      tk_end = wp.min((w + 1) * 64, wp.static(NTILES))
      for tk in range(tk_start, tk_end):
        if (col_mask_in[worldid, tk, ti_w] & ti_bit) != wp.uint64(0):
          rm = rm | (wp.uint64(1) << wp.uint64(tk - w * 64))
      row_mask_out[worldid, ti, w] = rm
      if rm != wp.uint64(0):
        is_diag = False

    tile_is_diag_out[worldid, ti] = wp.where(is_diag, 1, 0)

  return kernel


@cache_kernel
def _prepare_h_rhs_work(
  tile_size: int,
  nv: int,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  permuted: bool = False,
):
  TILE_SIZE = tile_size
  NV = nv
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    h_invperm: wp.array[int],
    # In:
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array2d[float],
    ctx_h_in: wp.array3d[float],
    tile_is_diag_in: wp.array2d[int],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    ctx_hfactor_out: wp.array3d[float],
    rhs_work_out: wp.array3d[float],
  ):
    worldid, dof = wp.tid()

    if ctx_done_in[worldid]:
      return

    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    tk = dof // wp.static(TILE_SIZE)
    is_diag = tile_is_diag_in[worldid, tk] != 0
    if dof < wp.static(NV):
      orig_dof = h_invperm[dof] if wp.static(PERMUTED) else dof
      b_val = ctx_grad_in[worldid, orig_dof]
    else:
      b_val = 0.0
    if is_diag:
      refactor = True
      if wp.static(SKIP_UNCHANGED):
        refactor = quad_changed_count_in[worldid] > 0
      if refactor:
        diag = ctx_h_in[worldid, dof, dof] if dof < wp.static(NV) else 1.0
        u_diag = wp.sqrt(wp.max(diag, types.MJ_MINVAL))
        ctx_hfactor_out[worldid, dof, dof] = u_diag
      else:
        u_diag = ctx_hfactor_out[worldid, dof, dof]
      rhs_work_out[worldid, dof, 0] = (b_val / u_diag) / u_diag
    else:
      rhs_work_out[worldid, dof, 0] = b_val

  return kernel


@cache_kernel
def _unpermute_h_solution_newton(skip_noflip: bool = False):
  SKIP_NOFLIP = skip_noflip

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    nv: int,
    h_perm: wp.array[int],
    # In:
    ctx_done_in: wp.array[bool],
    state_changed_count_in: wp.array[int],
    ctx_grad_in: wp.array2d[float],
    sol_perm_in: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid, tid = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    local_sums = wp.vec2(0.0, 0.0)
    nthread = wp.block_dim()
    for orig in range(tid, nv, nthread):
      x = sol_perm_in[worldid, h_perm[orig], 0]
      ctx_search_out[worldid, orig] = -x
      local_sums += solve_search_sums(ctx_grad_in[worldid, orig], x)
    sums = wp.tile_reduce(wp.add, wp.tile(local_sums, preserve_type=True))[0]
    if tid == 0:
      ctx_search_dot_out[worldid] = sums[0]
      ctx_newton_decrement_out[worldid] = sums[1]

  return kernel


@wp.kernel
def _unpermute_h_solution(
  # Model:
  h_perm: wp.array[int],
  # In:
  ctx_done_in: wp.array[bool],
  sol_perm_in: wp.array3d[float],
  # Out:
  res_out: wp.array2d[float],
):
  worldid, orig = wp.tid()
  if ctx_done_in[worldid]:
    return
  res_out[worldid, orig] = sol_perm_in[worldid, h_perm[orig], 0]


@cache_kernel
def _cholesky_sparse_column(tile_size: int, skip_unchanged: bool = False, skip_noflip: bool = False):
  """Factors the panel of tile column tk and the diagonal tile of column tk - 1.

  Left-looking: S_ij = H_ij - sum_{r>j} R_ir @ R_jr', read from the upper triangle only.
  Threadblock 0 takes R_(tk-1)tk and then U_(tk-1)(tk-1), which the next launch solves its panel
  against; the other threadblocks share the rest of the panel. Every tile also applies its part of
  the forward substitution R y = b to rhs_work, which is all that worlds keeping their
  factorization (skip_unchanged) do.
  """
  TILE_SIZE = tile_size
  SKIP_UNCHANGED = skip_unchanged
  SKIP_NOFLIP = skip_noflip

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False, module_options={"enable_mathdx_gemm": False})
  def kernel(
    # In:
    tk: int,
    groups: int,
    ctx_done_in: wp.array[bool],
    ctx_h_in: wp.array3d[float],
    row_mask_in: wp.array3d[wp.uint64],
    tile_is_diag_in: wp.array2d[int],
    col_list_in: wp.array3d[int],
    col_cnt_in: wp.array2d[int],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    ctx_hfactor_out: wp.array3d[float],
    rhs_work_out: wp.array3d[float],
  ):
    gid, worldid = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    factor = True
    src = ctx_h_in
    if wp.static(SKIP_UNCHANGED):
      if quad_changed_count_in[worldid] == 0:
        factor = False
        src = ctx_hfactor_out
    # panel tiles of column tk other than (tk - 1, tk), which is last in the ascending list
    npanel = int(0)
    chained = False
    if tk < col_cnt_in.shape[1]:
      npanel = col_cnt_in[worldid, tk]
      if npanel > 0:
        if col_list_in[worldid, tk, npanel - 1] == tk - 1:
          chained = True
          npanel -= 1
    # tasks: [0, npanel) panel tiles, npanel the chained panel tile, npanel + 1 the diagonal tile
    first = int(0)
    stop = npanel + 2
    step = int(1)
    if groups > 1:
      if gid == 0:
        first = npanel
      else:
        first = gid - 1
        stop = npanel
        step = groups - 1
    if first >= stop:
      return
    # Panel column, clamped for the first launch, which has none. Loaded on every path: with these
    # loads in the branches that use them, ipc_bag is 2% slower.
    k = wp.min(tk, col_cnt_in.shape[1] - 1) * wp.static(TILE_SIZE)
    U_kk = wp.tile_load(
      ctx_hfactor_out[worldid], shape=(TILE_SIZE, TILE_SIZE), offset=(k, k), storage="shared", bounds_check=False, aligned=True
    )
    y_k = wp.tile_load(rhs_work_out[worldid], shape=(TILE_SIZE, 1), offset=(k, 0), storage="shared", bounds_check=False)
    for task in range(first, stop, step):
      ti = tk - 1
      tj = tk
      if task == npanel + 1:
        if tile_is_diag_in[worldid, ti] != 0:
          continue
        tj = ti
        # the chained panel task of this threadblock just stored what this task loads
        tile_sync()
      elif task == npanel:
        if not chained:
          continue
      else:
        ti = col_list_in[worldid, tk, task]
      i = ti * wp.static(TILE_SIZE)
      j = tj * wp.static(TILE_SIZE)
      S_ij = wp.tile_load(
        src[worldid], shape=(TILE_SIZE, TILE_SIZE), offset=(i, j), storage="shared", bounds_check=False, aligned=True
      )
      if factor:
        for w in range(row_mask_in.shape[2]):
          mask = row_mask_in[worldid, ti, w] & row_mask_in[worldid, tj, w]
          while mask != wp.uint64(0):
            r = (w * 64 + ctz64(mask)) * wp.static(TILE_SIZE)
            mask = mask & (mask - wp.uint64(1))
            # The transposed operand sits in a tile one column wider: with an odd row stride the
            # threads of a warp read distinct shared-memory banks.
            R_jr = wp.tile_load(
              ctx_hfactor_out[worldid],
              shape=(TILE_SIZE, TILE_SIZE),
              offset=(j, r),
              storage="register",
              bounds_check=False,
              aligned=True,
            )
            R_jr_wide = wp.tile_empty(shape=(TILE_SIZE, wp.static(TILE_SIZE + 1)), dtype=float, storage="shared")
            wp.tile_assign(R_jr_wide, R_jr)
            R_jr_t = wp.tile_transpose(wp.tile_view(R_jr_wide, shape=(TILE_SIZE, TILE_SIZE), offset=(0, 0)))
            if ti == tj:
              wp.tile_matmul(wp.tile_view(R_jr_wide, shape=(TILE_SIZE, TILE_SIZE), offset=(0, 0)), R_jr_t, S_ij, alpha=-1.0)
            else:
              R_ir = wp.tile_load(
                ctx_hfactor_out[worldid],
                shape=(TILE_SIZE, TILE_SIZE),
                offset=(i, r),
                storage="shared",
                bounds_check=False,
                aligned=True,
              )
              wp.tile_matmul(R_ir, R_jr_t, S_ij, alpha=-1.0)
      y_i = wp.tile_load(rhs_work_out[worldid], shape=(TILE_SIZE, 1), offset=(i, 0), storage="shared", bounds_check=False)
      if ti == tj:
        if factor:
          # zero_opposite=False measured 3% slower here, though only the upper triangle is read
          wp.tile_cholesky_inplace(S_ij, fill_mode="upper")
        wp.tile_lower_solve_inplace(wp.tile_transpose(S_ij), y_i)
      else:
        if factor:
          wp.tile_lower_solve_inplace(wp.tile_transpose(U_kk), wp.tile_transpose(S_ij))
        wp.tile_matmul(S_ij, y_k, y_i, alpha=-1.0)
      wp.tile_store(rhs_work_out[worldid], y_i, offset=(i, 0), bounds_check=False)
      if factor:
        wp.tile_store(ctx_hfactor_out[worldid], S_ij, offset=(i, j), bounds_check=False, aligned=True)

  return kernel


@cache_kernel
def _cholesky_sparse_backward(
  tile_size: int,
  matrix_size: int,
  vector_size: int,
  skip_noflip: bool = False,
  with_newton_decrement: bool = False,
):
  """Back substitution with factored sparse tiles (optionally computing Newton decrement)."""
  SKIP_NOFLIP = skip_noflip
  WITH_NEWTON = with_newton_decrement

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False, module_options={"enable_mathdx_gemm": False})
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array3d[float],
    ctx_rhs_work_in: wp.array3d[float],
    ctx_row_mask_in: wp.array3d[wp.uint64],
    ctx_col_mask_in: wp.array3d[wp.uint64],
    ctx_tile_is_diag_in: wp.array2d[int],
    state_changed_count_in: wp.array[int],
    ctx_hfactor_in: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array3d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid = wp.tid()
    if ctx_done_in[worldid]:
      return
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return
    sums = wp.static(
      create_blocked_cholesky_sparse_tiles_solve_func(tile_size, matrix_size, vector_size, with_newton_decrement, False)
    )(
      ctx_hfactor_in[worldid],
      ctx_grad_in[worldid],
      ctx_rhs_work_in[worldid],
      ctx_row_mask_in[worldid],
      ctx_col_mask_in[worldid],
      ctx_tile_is_diag_in[worldid],
      matrix_size,
      ctx_search_out[worldid],
    )
    if wp.static(WITH_NEWTON):
      ctx_search_dot_out[worldid] = sums[0]
      ctx_newton_decrement_out[worldid] = sums[1]

  return kernel


def _factor_solve_cholesky_sparse_tiles_multiblock(
  m: types.Model,
  d: types.Data,
  done: wp.array[bool],
  h: wp.array3d[float],
  hfactor: wp.array3d[float],
  h_row_mask: wp.array3d[wp.uint64],
  h_col_mask: wp.array3d[wp.uint64],
  h_tile_is_diag: wp.array2d[int],
  h_col_list: wp.array3d[int],
  h_col_cnt: wp.array2d[int],
  h_rhs_work: wp.array3d[float],
  rhs: wp.array3d[float],
  res_out: wp.array3d[float],
  quad_changed: Optional[wp.array[int]] = None,
  state_changed: Optional[wp.array[int]] = None,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  search_dot_out: Optional[wp.array[float]] = None,
  newton_decrement_out: Optional[wp.array[float]] = None,
):
  """Left-looking multi-block 32x32 reverse sparse-tile Cholesky factorization and solve."""
  if quad_changed is None:
    quad_changed = d.nefc
  if state_changed is None:
    state_changed = quad_changed
  ntiles = m.nv_pad // m.M_tile_size
  col_k = _cholesky_sparse_column(m.M_tile_size, skip_unchanged, skip_noflip)
  # Threadblocks that find no tile still cost a launch slot, so high nworld gets few per world.
  max_groups = max(1, _CHOLESKY_MULTIBLOCK_THREADBLOCKS // d.nworld)
  for tk in range(ntiles, 0, -1):
    groups = 1 if tk == ntiles else min(tk, max_groups)
    # World is the last launch dimension so that threadblock 0 of every world is scheduled first:
    # its two tiles are the longest task of the launch.
    wp.launch_tiled(
      col_k,
      dim=(groups, d.nworld),
      inputs=[tk, groups, done, h, h_row_mask, h_tile_is_diag, h_col_list, h_col_cnt, quad_changed, state_changed],
      outputs=[hfactor, h_rhs_work],
      block_dim=128,
    )
  with_newton = search_dot_out is not None
  if not with_newton:
    empty_f = wp.empty((0,), dtype=float)
    search_dot_out = empty_f
    newton_decrement_out = empty_f
  wp.launch_tiled(
    _cholesky_sparse_backward(m.M_tile_size, m.nv_pad, m.nv, skip_noflip, with_newton),
    dim=d.nworld,
    inputs=[done, rhs, h_rhs_work, h_row_mask, h_col_mask, h_tile_is_diag, state_changed, hfactor],
    outputs=[res_out, search_dot_out, newton_decrement_out],
    block_dim=128,
  )


@cache_kernel
def _update_gradient_cholesky_blocked_sparse_tiles(
  tile_size: int, matrix_size: int, vector_size: int, compute_sums: bool = True
):
  COMPUTE_SUMS = compute_sums
  factor_solve = (
    create_blocked_cholesky_sparse_tiles_factorize_solve_newton_func(tile_size, matrix_size, vector_size)
    if compute_sums
    else create_blocked_cholesky_sparse_tiles_factorize_solve_func(tile_size, matrix_size, vector_size)
  )

  @wp.kernel(
    module="unique",
    enable_backward=False,
    grid_stride=False,
    module_options={"enable_mathdx_gemm": False},
  )
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array3d[float],
    ctx_rhs_work_in: wp.array3d[float],
    ctx_h_in: wp.array3d[float],
    ctx_row_mask_in: wp.array3d[wp.uint64],
    ctx_col_mask_in: wp.array3d[wp.uint64],
    ctx_tile_is_diag_in: wp.array2d[int],
    ctx_hfactor: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array3d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid = wp.tid()

    if ctx_done_in[worldid]:
      return

    sums = factor_solve(
      ctx_h_in[worldid],
      ctx_grad_in[worldid],
      ctx_rhs_work_in[worldid],
      ctx_row_mask_in[worldid],
      ctx_col_mask_in[worldid],
      ctx_tile_is_diag_in[worldid],
      matrix_size,
      ctx_hfactor[worldid],
      ctx_search_out[worldid],
    )
    if wp.static(COMPUTE_SUMS):
      ctx_search_dot_out[worldid] = sums[0]
      ctx_newton_decrement_out[worldid] = sums[1]

  return kernel


@cache_kernel
def _update_gradient_cholesky_blocked_sparse_tiles_skip_unchanged(
  tile_size: int,
  matrix_size: int,
  vector_size: int,
  skip_noflip: bool = False,
  compute_sums: bool = True,
):
  """Blocked sparse-tile Cholesky that skips factorization when no constraints changed."""
  SKIP_NOFLIP = skip_noflip
  COMPUTE_SUMS = compute_sums
  factor_solve = (
    create_blocked_cholesky_sparse_tiles_factorize_solve_newton_func(tile_size, matrix_size, vector_size)
    if compute_sums
    else create_blocked_cholesky_sparse_tiles_factorize_solve_func(tile_size, matrix_size, vector_size)
  )
  solve_only = (
    create_blocked_cholesky_sparse_tiles_solve_newton_func(tile_size, matrix_size, vector_size)
    if compute_sums
    else create_blocked_cholesky_sparse_tiles_solve_func(tile_size, matrix_size, vector_size)
  )

  @wp.kernel(
    module="unique",
    enable_backward=False,
    grid_stride=False,
    module_options={"enable_mathdx_gemm": False},
  )
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array3d[float],
    ctx_rhs_work_in: wp.array3d[float],
    ctx_h_in: wp.array3d[float],
    ctx_row_mask_in: wp.array3d[wp.uint64],
    ctx_col_mask_in: wp.array3d[wp.uint64],
    ctx_tile_is_diag_in: wp.array2d[int],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    ctx_hfactor: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array3d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid = wp.tid()

    if ctx_done_in[worldid]:
      return

    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    if quad_changed_count_in[worldid] > 0:
      sums = factor_solve(
        ctx_h_in[worldid],
        ctx_grad_in[worldid],
        ctx_rhs_work_in[worldid],
        ctx_row_mask_in[worldid],
        ctx_col_mask_in[worldid],
        ctx_tile_is_diag_in[worldid],
        matrix_size,
        ctx_hfactor[worldid],
        ctx_search_out[worldid],
      )
    else:
      sums = solve_only(
        ctx_hfactor[worldid],
        ctx_grad_in[worldid],
        ctx_rhs_work_in[worldid],
        ctx_row_mask_in[worldid],
        ctx_col_mask_in[worldid],
        ctx_tile_is_diag_in[worldid],
        matrix_size,
        ctx_search_out[worldid],
      )
    if wp.static(COMPUTE_SUMS):
      ctx_search_dot_out[worldid] = sums[0]
      ctx_newton_decrement_out[worldid] = sums[1]

  return kernel


@cache_kernel
def _update_gradient_cholesky_blocked(tile_size: int, matrix_size: int, vector_size: int):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False, module_options={"enable_mathdx_gemm": False})
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array3d[float],
    ctx_h_in: wp.array3d[float],
    ctx_hfactor: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array3d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid = wp.tid()
    TILE_SIZE = wp.static(tile_size)

    if ctx_done_in[worldid]:
      return

    # We need matrix size both as a runtime input as well as a static input:
    # static input is needed to specify the tile sizes for the compiler
    # runtime input is needed for the loop bounds, otherwise warp will unroll
    # unconditionally leading to shared memory capacity issues.

    sums = wp.static(create_blocked_cholesky_augmented_factorize_solve_newton_func(TILE_SIZE, matrix_size, vector_size))(
      ctx_h_in[worldid],
      ctx_grad_in[worldid],
      matrix_size,
      ctx_hfactor[worldid],
      ctx_search_out[worldid],
    )
    ctx_search_dot_out[worldid] = sums[0]
    ctx_newton_decrement_out[worldid] = sums[1]

  return kernel


@cache_kernel
def _cholesky_factorize_solve_blocked(tile_size: int, matrix_size: int, vector_size: int = 0):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False, module_options={"enable_mathdx_gemm": False})
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    A_in: wp.array3d[float],
    b_in: wp.array3d[float],
    # Out:
    U_out: wp.array3d[float],
    x_out: wp.array3d[float],
  ):
    worldid = wp.tid()
    if ctx_done_in[worldid]:
      return
    TILE_SIZE = wp.static(tile_size)

    wp.static(create_blocked_cholesky_factorize_solve_func(TILE_SIZE, matrix_size, vector_size))(
      A_in[worldid],
      b_in[worldid],
      matrix_size,
      U_out[worldid],
      x_out[worldid],
    )

  return kernel


@functools.lru_cache(maxsize=None)
def _update_gradient_cholesky_blocked_skip_unchanged_func(
  tile_size: int, matrix_size: int, vector_size: int, skip_noflip: bool = False
):
  """Blocked Cholesky that skips factorization when no constraints changed."""
  SKIP_NOFLIP = skip_noflip

  @wp.func
  def update_gradient_cholesky_blocked_skip_unchanged_fn(
    # In:
    worldid: int,
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array3d[float],
    ctx_h_in: wp.array3d[float],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    ctx_hfactor: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array3d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    TILE_SIZE = wp.static(tile_size)

    if ctx_done_in[worldid]:
      return

    # The linesearch is invariant to direction scale, so an unchanged ray can
    # keep its previous search direction.
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    if quad_changed_count_in[worldid] > 0:
      sums = wp.static(create_blocked_cholesky_augmented_factorize_solve_newton_func(TILE_SIZE, matrix_size, vector_size))(
        ctx_h_in[worldid],
        ctx_grad_in[worldid],
        matrix_size,
        ctx_hfactor[worldid],
        ctx_search_out[worldid],
      )
    else:
      sums = wp.static(create_blocked_cholesky_solve_newton_func(TILE_SIZE, matrix_size, vector_size))(
        ctx_hfactor[worldid],
        ctx_grad_in[worldid],
        matrix_size,
        ctx_search_out[worldid],
      )

    ctx_search_dot_out[worldid] = sums[0]
    ctx_newton_decrement_out[worldid] = sums[1]

  return update_gradient_cholesky_blocked_skip_unchanged_fn


@cache_kernel
def _update_gradient_cholesky_blocked_skip_unchanged(
  tile_size: int, matrix_size: int, vector_size: int, skip_noflip: bool = False
):
  update_gradient_cholesky_blocked_skip_unchanged_fn = _update_gradient_cholesky_blocked_skip_unchanged_func(
    tile_size, matrix_size, vector_size, skip_noflip
  )

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False, module_options={"enable_mathdx_gemm": False})
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    ctx_grad_in: wp.array3d[float],
    ctx_h_in: wp.array3d[float],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    ctx_hfactor: wp.array3d[float],
    # Out:
    ctx_search_out: wp.array3d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid = wp.tid()
    update_gradient_cholesky_blocked_skip_unchanged_fn(
      worldid,
      ctx_done_in,
      ctx_grad_in,
      ctx_h_in,
      quad_changed_count_in,
      state_changed_count_in,
      ctx_hfactor,
      ctx_search_out,
      ctx_search_dot_out,
      ctx_newton_decrement_out,
    )

  return kernel


def _symbolic_cholesky_sparse_tiles(
  m: types.Model,
  d: types.Data,
  done: wp.array[bool],
  h: Optional[wp.array3d[float]],
  h_tile_nz: Optional[wp.array3d[int]],
  h_row_mask: wp.array3d[wp.uint64],
  h_col_mask: wp.array3d[wp.uint64],
  h_tile_is_diag: wp.array2d[int],
  quad_changed: Optional[wp.array[int]] = None,
  state_changed: Optional[wp.array[int]] = None,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  h_col_list: Optional[wp.array3d[int]] = None,
  h_col_cnt: Optional[wp.array2d[int]] = None,
  efm_con: Optional[tuple] = None,
  include_efc: bool = True,
  permuted: bool = False,
):
  """Computes H tile sparsity masks and runs symbolic tile Cholesky."""
  ntiles = m.nv_pad // m.M_tile_size
  if quad_changed is None:
    quad_changed = d.nefc
  if state_changed is None:
    state_changed = quad_changed
  structural = h_tile_nz is None
  if structural:
    wp.launch(
      _init_h_tile_masks(h_col_mask.shape[2], skip_unchanged, skip_noflip),
      dim=(d.nworld, ntiles),
      inputs=[m.M_tile_colmask, m.M_tile_offdiag, done, quad_changed, state_changed],
      outputs=[h_col_mask, h_tile_is_diag],
    )
    if include_efc:
      wp.launch(
        _mark_h_tile_pattern_efc(h_col_mask.shape[2], skip_unchanged, skip_noflip, m.M_tile_size, permuted, _has_capstan(m)),
        dim=(d.nworld, d.njmax),
        inputs=[
          m.cap_tendonid,
          m.h_perm,
          d.nefc,
          d.contact.dim,
          d.contact.efc_address,
          d.efc.type,
          d.efc.id,
          d.efc.J_rownnz,
          d.efc.J_rowadr,
          d.efc.J_colind,
          d.efc.J,
          d.efc.state,
          done,
          quad_changed,
          state_changed,
        ],
        outputs=[h_col_mask, h_tile_is_diag],
      )
    if m.opt.integrator == types.IntegratorType.DISCRETE:
      wp.launch(
        _mark_h_tile_pattern_csr_rank1(skip_unchanged, skip_noflip, m.M_tile_size, permuted),
        dim=(d.nworld, m.ntendon),
        inputs=[
          m.h_perm,
          m.ten_J_rownnz.reshape((1, m.ten_J_rownnz.shape[0])),
          m.ten_J_rowadr.reshape((1, m.ten_J_rowadr.shape[0])),
          m.ten_J_colind.reshape((1, m.ten_J_colind.shape[0])),
          d.ten_J,
          d.efm_ts,
          done,
          quad_changed,
          state_changed,
        ],
        outputs=[h_col_mask, h_tile_is_diag],
      )
      wp.launch(
        _mark_h_tile_pattern_csr_rank1(skip_unchanged, skip_noflip, m.M_tile_size, permuted),
        dim=(d.nworld, m.nactuator),
        inputs=[
          m.h_perm,
          d.moment_rownnz,
          d.moment_rowadr,
          d.moment_colind,
          d.actuator_moment,
          d.efm_as,
          done,
          quad_changed,
          state_changed,
        ],
        outputs=[h_col_mask, h_tile_is_diag],
      )
      if derivative.has_efm_con(m, efm_con):
        efm_con_dof, efm_con_val, efm_con_scale, efm_con_nnz, con_stride, _, con_worldid, con_count, con_dim = (
          derivative.unpack_efm_con(m, d, efm_con)
        )
        wp.launch(
          _mark_h_tile_pattern_efm_con(skip_unchanged, skip_noflip, m.M_tile_size, permuted),
          dim=con_dim,
          inputs=[
            m.h_perm,
            con_stride,
            con_worldid,
            con_count,
            efm_con_dof,
            efm_con_val,
            efm_con_scale,
            efm_con_nnz,
            done,
            quad_changed,
            state_changed,
          ],
          outputs=[h_col_mask, h_tile_is_diag],
        )
  else:
    npairs = ntiles * (ntiles + 1) // 2
    wp.launch_tiled(
      _detect_h_tile_sparsity(m.M_tile_size, skip_unchanged, skip_noflip),
      dim=(d.nworld, npairs),
      inputs=[done, h, quad_changed, state_changed],
      outputs=[h_tile_nz],
      block_dim=32,
    )
    wp.launch(
      _symbolic_h_tile_init_from_nz(ntiles, skip_unchanged, skip_noflip),
      dim=(d.nworld, ntiles),
      inputs=[done, h_tile_nz, quad_changed, state_changed],
      outputs=[h_col_mask, h_tile_is_diag],
    )
  wp.launch(
    _symbolic_h_tile_cholesky(ntiles, skip_unchanged, skip_noflip),
    dim=d.nworld,
    inputs=[done, quad_changed, state_changed],
    outputs=[h_col_mask],
  )
  wp.launch(
    _symbolic_h_tile_transpose(ntiles, skip_unchanged, skip_noflip, h_col_list is not None),
    dim=(d.nworld, ntiles),
    inputs=[done, h_col_mask, quad_changed, state_changed],
    outputs=[h_row_mask, h_tile_is_diag, h_col_list, h_col_cnt],
  )


def _launch_symbolic_cholesky_stream(
  m: types.Model,
  d: types.Data,
  done: wp.array[bool],
  h_row_mask: wp.array3d[wp.uint64],
  h_col_mask: wp.array3d[wp.uint64],
  h_tile_is_diag: wp.array2d[int],
  h_col_list: Optional[wp.array3d[int]],
  h_col_cnt: Optional[wp.array2d[int]],
  efm_con: Optional[tuple] = None,
  include_efc: bool = True,
  permuted: bool = False,
) -> Optional[wp.Stream]:
  """Launches structural symbolic Cholesky on a side stream to overlap with Hessian assembly."""
  sym_stream = side_stream(d.qacc.device)
  if sym_stream is not None:
    with wp.ScopedStream(sym_stream):
      _symbolic_cholesky_sparse_tiles(
        m,
        d,
        done,
        None,
        None,
        h_row_mask,
        h_col_mask,
        h_tile_is_diag,
        h_col_list=h_col_list,
        h_col_cnt=h_col_cnt,
        efm_con=efm_con,
        include_efc=include_efc,
        permuted=permuted,
      )
  return sym_stream


def _prepare_cholesky_sparse_tiles(
  m: types.Model,
  d: types.Data,
  done: wp.array[bool],
  h: wp.array3d[float],
  hfactor: wp.array3d[float],
  rhs: wp.array2d[float],
  h_tile_nz: Optional[wp.array3d[int]],
  h_row_mask: wp.array3d[wp.uint64],
  h_col_mask: wp.array3d[wp.uint64],
  h_tile_is_diag: wp.array2d[int],
  h_rhs_work: wp.array3d[float],
  quad_changed: Optional[wp.array[int]] = None,
  state_changed: Optional[wp.array[int]] = None,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  permuted: bool = False,
  h_col_list: Optional[wp.array3d[int]] = None,
  h_col_cnt: Optional[wp.array2d[int]] = None,
  efm_con: Optional[tuple] = None,
  include_efc: bool = True,
  sym_stream: Optional[wp.Stream] = None,
):
  """Computes h tile sparsity, runs symbolic tile Cholesky, and fills hfactor and h_rhs_work."""
  if quad_changed is None:
    quad_changed = d.nefc
  if state_changed is None:
    state_changed = quad_changed
  if sym_stream is not None:
    wp.wait_stream(sym_stream)
  else:
    _symbolic_cholesky_sparse_tiles(
      m,
      d,
      done,
      h,
      h_tile_nz,
      h_row_mask,
      h_col_mask,
      h_tile_is_diag,
      quad_changed,
      state_changed,
      skip_unchanged,
      skip_noflip,
      h_col_list,
      h_col_cnt,
      efm_con,
      include_efc,
      permuted,
    )
  wp.launch(
    _prepare_h_rhs_work(m.M_tile_size, m.nv, skip_unchanged, skip_noflip, permuted),
    dim=(d.nworld, m.nv_pad),
    inputs=[m.h_invperm, done, rhs, h, h_tile_is_diag, quad_changed, state_changed],
    outputs=[hfactor, h_rhs_work],
  )


@cache_kernel
def _mask_sleeping_h(skip_unchanged: bool = False, skip_noflip: bool = False, permuted: bool = False):
  """Sets sleeping DOF rows and columns in the upper triangle of ctx.h to identity."""
  PERMUTED = permuted

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    h_invperm: wp.array[int],
    # Data in:
    tree_awake_in: wp.array2d[int],
    # In:
    ctx_done_in: wp.array[bool],
    quad_changed_count_in: wp.array[int],
    state_changed_count_in: wp.array[int],
    # Out:
    ctx_h_out: wp.array3d[float],
  ):
    worldid, r, c = wp.tid()
    if c < r or ctx_done_in[worldid]:
      return
    if wp.static(skip_noflip):
      if state_changed_count_in[worldid] == 0:
        return
    if wp.static(skip_unchanged):
      if quad_changed_count_in[worldid] == 0:
        return
    dof_r = h_invperm[r] if wp.static(PERMUTED) else r
    dof_c = h_invperm[c] if wp.static(PERMUTED) else c
    if tree_awake_in[worldid, dof_treeid[dof_r]] == 0 or tree_awake_in[worldid, dof_treeid[dof_c]] == 0:
      ctx_h_out[worldid, r, c] = 1.0 if r == c else 0.0

  return kernel


def _cholesky_factorize_solve(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext,
  skip_unchanged: bool = False,
  skip_noflip: bool = False,
  sym_stream: Optional[wp.Stream] = None,
):
  """Cholesky factorize ctx.h and form the Newton search direction.

  If skip_unchanged is True (blocked path only), worlds where no constraints
  changed reuse the cached factorization in hfactor instead of refactorizing.
  """
  if _hold_sleeping(m):
    quad_changed = ctx.quad_changed_count if skip_unchanged else d.nefc
    state_changed = ctx.state_changed_count if skip_noflip else quad_changed
    wp.launch(
      _mask_sleeping_h(skip_unchanged, skip_noflip, _use_h_perm(m)),
      dim=(d.nworld, m.nv, m.nv),
      inputs=[m.dof_treeid, m.h_invperm, d.tree_awake, ctx.done, quad_changed, state_changed],
      outputs=[ctx.h],
    )

  if m.nv <= types.H_ONE_TILE_MAX:
    wp.launch_tiled(
      _update_gradient_cholesky(m.nv_pad, skip_noflip),
      dim=d.nworld,
      inputs=[ctx.grad, ctx.h, ctx.state_changed_count if skip_noflip else d.nefc, ctx.done],
      outputs=[ctx.search, ctx.search_dot, ctx.newton_decrement],
      block_dim=m.block_dim.update_gradient_cholesky,
    )
  elif m.nv <= _SPARSE_BLOCK_CHOLESKY_DIM or m.M_tile_full:
    if skip_unchanged:
      if ctx.hfactor.ptr == ctx.h.ptr:
        raise ValueError("skip_unchanged requires separate h and hfactor buffers")
      wp.launch_tiled(
        _update_gradient_cholesky_blocked_skip_unchanged(types.TILE_SIZE_JTDAJ_DENSE, m.nv_pad, m.nv, skip_noflip),
        dim=d.nworld,
        inputs=[
          ctx.done,
          ctx.grad.reshape(shape=(d.nworld, ctx.grad.shape[1], 1)),
          ctx.h,
          ctx.quad_changed_count,
          ctx.state_changed_count if skip_noflip else ctx.quad_changed_count,
          ctx.hfactor,
        ],
        outputs=[
          ctx.search.reshape(shape=(d.nworld, m.nv, 1)),
          ctx.search_dot,
          ctx.newton_decrement,
        ],
        block_dim=m.block_dim.update_gradient_cholesky_blocked,
      )
    else:
      wp.launch_tiled(
        _update_gradient_cholesky_blocked(types.TILE_SIZE_JTDAJ_DENSE, m.nv_pad, m.nv),
        dim=d.nworld,
        inputs=[ctx.done, ctx.grad.reshape(shape=(d.nworld, ctx.grad.shape[1], 1)), ctx.h, ctx.hfactor],
        outputs=[
          ctx.search.reshape(shape=(d.nworld, m.nv, 1)),
          ctx.search_dot,
          ctx.newton_decrement,
        ],
        block_dim=m.block_dim.update_gradient_cholesky_blocked,
      )
  else:
    permuted = _use_h_perm(m)
    quad_changed = ctx.quad_changed_count if skip_unchanged else d.nefc
    state_changed = ctx.state_changed_count if skip_noflip else quad_changed
    _prepare_cholesky_sparse_tiles(
      m,
      d,
      ctx.done,
      ctx.h,
      ctx.hfactor,
      ctx.grad,
      ctx.h_tile_nz,
      ctx.h_row_mask,
      ctx.h_col_mask,
      ctx.h_tile_is_diag,
      ctx.h_rhs_work,
      quad_changed,
      state_changed,
      skip_unchanged,
      skip_noflip,
      permuted,
      ctx.h_col_list,
      ctx.h_col_cnt,
      efm_con=ctx.efm_con,
      sym_stream=sym_stream,
    )
    sol_out = ctx.h_rhs_work if permuted else ctx.search.reshape(shape=(d.nworld, m.nv, 1))
    if ctx.h_col_list is not None:
      if skip_unchanged and ctx.hfactor.ptr == ctx.h.ptr:
        raise ValueError("skip_unchanged requires separate h and hfactor buffers")
      _factor_solve_cholesky_sparse_tiles_multiblock(
        m,
        d,
        ctx.done,
        ctx.h,
        ctx.hfactor,
        ctx.h_row_mask,
        ctx.h_col_mask,
        ctx.h_tile_is_diag,
        ctx.h_col_list,
        ctx.h_col_cnt,
        ctx.h_rhs_work,
        ctx.grad.reshape(shape=(d.nworld, ctx.grad.shape[1], 1)),
        sol_out,
        quad_changed,
        state_changed,
        skip_unchanged,
        skip_noflip,
        None if permuted else ctx.search_dot,
        None if permuted else ctx.newton_decrement,
      )
    elif skip_unchanged:
      if ctx.hfactor.ptr == ctx.h.ptr:
        raise ValueError("skip_unchanged requires separate h and hfactor buffers")
      wp.launch_tiled(
        _update_gradient_cholesky_blocked_sparse_tiles_skip_unchanged(m.M_tile_size, m.nv_pad, m.nv, skip_noflip, not permuted),
        dim=d.nworld,
        inputs=[
          ctx.done,
          ctx.grad.reshape(shape=(d.nworld, ctx.grad.shape[1], 1)),
          ctx.h_rhs_work,
          ctx.h,
          ctx.h_row_mask,
          ctx.h_col_mask,
          ctx.h_tile_is_diag,
          ctx.quad_changed_count,
          state_changed,
          ctx.hfactor,
        ],
        outputs=[
          sol_out,
          ctx.search_dot,
          ctx.newton_decrement,
        ],
        block_dim=m.block_dim.update_gradient_cholesky_blocked,
      )
    else:
      wp.launch_tiled(
        _update_gradient_cholesky_blocked_sparse_tiles(m.M_tile_size, m.nv_pad, m.nv, not permuted),
        dim=d.nworld,
        inputs=[
          ctx.done,
          ctx.grad.reshape(shape=(d.nworld, ctx.grad.shape[1], 1)),
          ctx.h_rhs_work,
          ctx.h,
          ctx.h_row_mask,
          ctx.h_col_mask,
          ctx.h_tile_is_diag,
          ctx.hfactor,
        ],
        outputs=[
          sol_out,
          ctx.search_dot,
          ctx.newton_decrement,
        ],
        block_dim=m.block_dim.update_gradient_cholesky_blocked,
      )
    if permuted:
      wp.launch_tiled(
        _unpermute_h_solution_newton(skip_noflip),
        dim=d.nworld,
        inputs=[m.nv, m.h_perm, ctx.done, state_changed, ctx.grad, ctx.h_rhs_work],
        outputs=[ctx.search, ctx.search_dot, ctx.newton_decrement],
        block_dim=m.block_dim.update_gradient_grad,
      )


@cache_kernel
def _eff_cholesky_solve(tile_size: int):
  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    rhs_in: wp.array2d[float],
    h_in: wp.array3d[float],
    # Out:
    res_out: wp.array2d[float],
  ):
    worldid = wp.tid()
    if ctx_done_in[worldid]:
      return
    TILE_SIZE = wp.static(tile_size)
    mat_tile = wp.tile_load(h_in[worldid], shape=(TILE_SIZE, TILE_SIZE))
    wp.tile_cholesky_inplace(mat_tile, fill_mode="upper", zero_opposite=False)
    rhs_tile = wp.tile_load(rhs_in[worldid], shape=TILE_SIZE)
    out_tile = wp.tile_cholesky_solve(mat_tile, rhs_tile, fill_mode="upper")
    wp.tile_store(res_out[worldid], out_tile)

  return kernel


@cache_kernel
def _eff_cholesky_blocked_sparse_tiles(tile_size: int, matrix_size: int, vector_size: int):
  @wp.kernel(
    module="unique",
    enable_backward=False,
    grid_stride=False,
    module_options={"enable_mathdx_gemm": False},
  )
  def kernel(
    # In:
    ctx_done_in: wp.array[bool],
    rhs_work_in: wp.array3d[float],
    h_in: wp.array3d[float],
    row_mask_in: wp.array3d[wp.uint64],
    col_mask_in: wp.array3d[wp.uint64],
    tile_is_diag_in: wp.array2d[int],
    # Out:
    hfactor_out: wp.array3d[float],
    res_out: wp.array3d[float],
  ):
    worldid = wp.tid()
    if ctx_done_in[worldid]:
      return
    TILE_SIZE = wp.static(tile_size)
    wp.static(create_blocked_cholesky_sparse_tiles_factorize_solve_func(TILE_SIZE, matrix_size, vector_size))(
      h_in[worldid],
      rhs_work_in[worldid],
      rhs_work_in[worldid],
      row_mask_in[worldid],
      col_mask_in[worldid],
      tile_is_diag_in[worldid],
      matrix_size,
      hfactor_out[worldid],
      res_out[worldid],
    )

  return kernel


def _add_discrete_metric_h(
  m: types.Model,
  d: types.Data,
  h: wp.array3d[float],
  done: wp.array[bool],
  efm_con: Optional[tuple] = None,
  sph_state: Optional[sph.SphState] = None,
):
  """Accumulates discrete effective-metric terms into the upper triangle of h."""
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  enable_sleep = bool(m.opt.enableflags & types.EnableBit.SLEEP)
  permuted = _use_h_perm(m)
  wp.launch(
    _add_tendon_metric_dense(m.max_ten_J_rownnz if det_atomics else 0, enable_sleep, permuted, det_atomics),
    dim=(d.nworld, m.ntendon),
    inputs=[m.dof_treeid, m.ten_J_rownnz, m.ten_J_rowadr, m.ten_J_colind, m.h_perm, d.ten_J, d.tree_awake, d.efm_ts, done],
    outputs=[h],
  )
  wp.launch(
    _add_actuator_metric_dense(m.nv if det_atomics else 0, enable_sleep, permuted, det_atomics),
    dim=(d.nworld, m.nactuator),
    inputs=[
      m.dof_treeid,
      m.h_perm,
      d.moment_rownnz,
      d.moment_rowadr,
      d.moment_colind,
      d.actuator_moment,
      d.tree_awake,
      d.efm_as,
      done,
    ],
    outputs=[h],
  )
  if m.nefmK > 0:
    lanes = 32 if (m.nv > types.CHOLESKY_LARGE_DIM and d.nworld <= 512) else 1
    wp.launch(
      _add_efmK_metric_dense(lanes, enable_sleep, permuted),
      dim=(d.nworld, m.nv, lanes),
      inputs=[m.dof_treeid, m.efm_K_rownnz, m.efm_K_rowadr, m.efm_K_colind, m.h_perm, d.tree_awake, d.efm_K_val, done],
      outputs=[h],
    )
  if m.nflexrodedge > 0 and _has_passive(m):
    wp.launch(
      _add_rod_twist_metric_dense(enable_sleep, permuted),
      dim=(d.nworld, m.nflex),
      inputs=[
        m.opt.timestep,
        m.opt.disableflags,
        m.jnt_dofadr,
        m.dof_treeid,
        m.flex_bendingadr,
        m.flex_bending,
        m.flex_damping,
        m.flex_rigid,
        m.h_perm,
        m.flex_rod_has_twist,
        m.flex_rod_edgeadr,
        m.flex_rod_edgenum,
        m.flex_rodedge_jnt,
        d.tree_awake,
        done,
      ],
      outputs=[h],
    )
  if derivative.has_efm_con(m, efm_con):
    efm_con_dof, efm_con_val, efm_con_scale, efm_con_nnz, con_stride, con_max_dof, con_worldid, con_count, con_dim = (
      derivative.unpack_efm_con(m, d, efm_con)
    )
    max_rec = (con_max_dof * (con_max_dof + 1) // 2) if det_atomics else 0
    wp.launch(
      _add_flexcon_metric_dense(max_rec, enable_sleep, permuted, det_atomics),
      dim=con_dim,
      inputs=[
        m.dof_treeid,
        m.h_perm,
        d.tree_awake,
        con_worldid,
        con_count,
        con_stride,
        efm_con_dof,
        efm_con_val,
        efm_con_scale,
        efm_con_nnz,
        done,
      ],
      outputs=[h],
    )
  if m.has_flex_viscosity and not (m.opt.disableflags & types.DisableBit.DAMPER):
    sph.flex_visc_add_metric_h(m, d, h, done, permuted=permuted, sph_state=sph_state)


def use_eff_solve_newton(m: types.Model, d: types.Data, has_efm_con: bool = False) -> bool:
  """Whether direct Cholesky can solve the unconstrained effective-metric system."""
  has_flex_visc = m.has_flex_viscosity and not (m.opt.disableflags & types.DisableBit.DAMPER)
  return (
    not _use_cg(m)
    and (
      has_efm_con
      or has_flex_visc
      or (
        m.nefmK > 0
        and _has_passive(m)
        and not m.efm_prec_exact
        and not m.efm_chol_active
        and (m.nv <= _SPARSE_BLOCK_CHOLESKY_DIM or (not m.M_tile_full and (m.has_2d_flex or d.nworld <= 16)))
      )
    )
    and (m.efm_general_csr or (not m.has_non_simple_flex and m.flex_interp_assemblable))
    and not (m.opt.enableflags & types.EnableBit.SLEEP)
    and m.nv > 0
  )


@event_scope
def eff_solve_newton(
  m: types.Model,
  d: types.Data,
  qacc: wp.array2d[float],
  efm_con: Optional[tuple] = None,
  skip: Optional[wp.array] = None,
  ctx: Optional[SolverContext] = None,
  sph_state: Optional[sph.SphState] = None,
):
  """Solves (M + S) qacc = qfrc_eff via direct Cholesky factorization.

  When ``ctx`` is provided, its Hessian and sparse-tile buffers are reused as
  scratch. Callers must only pass ``ctx`` before ``solve()`` (which rebuilds
  ``ctx.h`` in ``_update_gradient`` before any incremental ``skip_unchanged``
  factor reuse), not mid-solve.
  """
  permuted = _use_h_perm(m)
  use_multiblock = _use_multiblock_cholesky(m, d)
  done = skip if skip is not None else wp.zeros((d.nworld,), dtype=bool)
  h = (
    ctx.h
    if (ctx is not None and ctx.h.shape == (d.nworld, m.nv_pad, m.nv_pad))
    else wp.empty((d.nworld, m.nv_pad, m.nv_pad), dtype=float)
  )

  # Overlap structural symbolic Cholesky with Hessian assembly on a side stream
  use_sparse_tiles = m.nv > _SPARSE_BLOCK_CHOLESKY_DIM and not m.M_tile_full
  sym_stream = None
  if use_sparse_tiles:
    ntiles = m.nv_pad // m.M_tile_size
    nwords = (ntiles + 63) // 64
    structural = _is_structural_h_tiles(m, discrete=True)
    reuse_ctx = ctx is not None and ctx.h_row_mask is not None and ctx.h_row_mask.shape == (d.nworld, ntiles, nwords)
    h_tile_nz = (
      None
      if structural
      else (ctx.h_tile_nz if (reuse_ctx and ctx.h_tile_nz is not None) else wp.empty((d.nworld, ntiles, ntiles), dtype=int))
    )
    h_row_mask = ctx.h_row_mask if reuse_ctx else wp.empty((d.nworld, ntiles, nwords), dtype=wp.uint64)
    h_col_mask = ctx.h_col_mask if reuse_ctx else wp.empty((d.nworld, ntiles, nwords), dtype=wp.uint64)
    h_tile_is_diag = ctx.h_tile_is_diag if reuse_ctx else wp.empty((d.nworld, ntiles), dtype=int)
    h_rhs_work = ctx.h_rhs_work if reuse_ctx else wp.empty((d.nworld, m.nv_pad, 1), dtype=float)
    h_col_list = (
      ctx.h_col_list
      if (use_multiblock and reuse_ctx and ctx.h_col_list is not None)
      else (wp.empty((d.nworld, ntiles, ntiles), dtype=int) if use_multiblock else None)
    )
    h_col_cnt = (
      ctx.h_col_cnt
      if (use_multiblock and reuse_ctx and ctx.h_col_cnt is not None)
      else (wp.empty((d.nworld, ntiles), dtype=int) if use_multiblock else None)
    )
    if structural:
      sym_stream = _launch_symbolic_cholesky_stream(
        m,
        d,
        done,
        h_row_mask,
        h_col_mask,
        h_tile_is_diag,
        h_col_list,
        h_col_cnt,
        efm_con=efm_con,
        include_efc=False,
        permuted=permuted,
      )

  scatter_m = m.nv > types.CHOLESKY_LARGE_DIM
  wp.launch(
    _update_gradient_init_h_sparse(False, False, permuted, scatter_m),
    dim=(d.nworld, m.nv_pad, _INIT_H_SECTOR),
    inputs=[
      m.nv,
      m.dof_treeid,
      m.M_elemid,
      m.h_invperm,
      d.nf,
      d.qH,
      d.tree_awake,
      d.efc.D,
      d.efc.state,
      d.dof_frictionadr,
      done,
    ],
    outputs=[h],
  )
  if scatter_m:
    wp.launch(
      _scatter_m_h_sparse(False, permuted),
      dim=(d.nworld, m.nC),
      inputs=[m.dof_treeid, m.M_colind, m.M_hinit_i, m.h_perm, d.qH, d.tree_awake, done],
      outputs=[h],
    )
  sph_st = sph_state if sph_state is not None else (ctx.sph_state if ctx is not None else None)
  _add_discrete_metric_h(m, d, h, done, efm_con=efm_con, sph_state=sph_st)

  # the one-tile and blocked solvers read a zero-padded right-hand side
  if m.nv <= _SPARSE_BLOCK_CHOLESKY_DIM or m.M_tile_full:
    rhs = wp.zeros((d.nworld, m.nv_pad), dtype=float)
  else:
    rhs = wp.empty((d.nworld, m.nv), dtype=float)
  wp.launch(
    _add_qfrc_smooth_eff,
    dim=(d.nworld, m.nv),
    inputs=[m.opt.enableflags, m.dof_treeid, d.tree_awake, d.qfrc_smooth, d.efm_c, d.efm_ca],
    outputs=[rhs],
  )

  if m.nv <= types.H_ONE_TILE_MAX:
    wp.launch_tiled(
      _eff_cholesky_solve(m.nv_pad),
      dim=d.nworld,
      inputs=[done, rhs, h],
      outputs=[qacc],
      block_dim=m.block_dim.update_gradient_cholesky,
    )
  elif m.nv <= _SPARSE_BLOCK_CHOLESKY_DIM or m.M_tile_full:
    wp.launch_tiled(
      _cholesky_factorize_solve_blocked(types.TILE_SIZE_JTDAJ_DENSE, m.nv_pad, m.nv),
      dim=d.nworld,
      inputs=[done, h, rhs.reshape(shape=(d.nworld, m.nv_pad, 1))],
      outputs=[h, qacc.reshape(shape=(d.nworld, m.nv, 1))],
      block_dim=m.block_dim.update_gradient_cholesky_blocked,
    )
  else:
    _prepare_cholesky_sparse_tiles(
      m,
      d,
      done,
      h,
      h,
      rhs,
      h_tile_nz,
      h_row_mask,
      h_col_mask,
      h_tile_is_diag,
      h_rhs_work,
      permuted=permuted,
      h_col_list=h_col_list,
      h_col_cnt=h_col_cnt,
      efm_con=efm_con,
      include_efc=False,
      sym_stream=sym_stream,
    )
    sol_out = h_rhs_work if permuted else qacc.reshape(shape=(d.nworld, m.nv, 1))
    if use_multiblock:
      _factor_solve_cholesky_sparse_tiles_multiblock(
        m,
        d,
        done,
        h,
        h,
        h_row_mask,
        h_col_mask,
        h_tile_is_diag,
        h_col_list,
        h_col_cnt,
        h_rhs_work,
        rhs.reshape(shape=(d.nworld, m.nv, 1)),
        sol_out,
      )
    else:
      wp.launch_tiled(
        _eff_cholesky_blocked_sparse_tiles(m.M_tile_size, m.nv_pad, m.nv),
        dim=d.nworld,
        inputs=[done, h_rhs_work, h, h_row_mask, h_col_mask, h_tile_is_diag],
        outputs=[h, sol_out],
        block_dim=m.block_dim.update_gradient_cholesky_blocked,
      )
    if permuted:
      wp.launch(
        _unpermute_h_solution,
        dim=(d.nworld, m.nv),
        inputs=[m.h_perm, done, h_rhs_work],
        outputs=[qacc],
      )


# ---------------------------------------------------------------------------
# Constraint groups contain consecutive rows with identical sparse support. Each thread group
# accumulates their upper-triangular Hessian block, including elliptic cone curvature.
# ---------------------------------------------------------------------------
JTDAJ_THREADS_PER_GROUP = 32
_JTDAJ_OVERSUBSCRIBE_WAVES = 6


@functools.lru_cache(maxsize=None)
def elliptic_curvature_funcs(max_condim: int, is_discrete: bool):
  """Curvature terms of a contact in the cone's middle zone, and its Hessian entry from them."""
  IS_DISCRETE = is_discrete
  MAX_CONDIM = max_condim

  def make_curvature_terms(condim: int):
    @wp.func
    def func(
      # Model:
      opt_impratio_invsqrt: wp.array[float],
      # Data in:
      efc_D_in: wp.array2d[float],
      # In:
      fri: types.vec5,
      ctx_Jaref_in: wp.array2d[float],
      worldid: int,
      efcid0: int,
    ) -> types.vec16:
      D0 = efc_D_in[worldid, efcid0]
      mu_scale = float(0.0)
      if wp.static(IS_DISCRETE):
        mu_scale = elliptic_mu_scale(D0, efc_D_in[worldid, efcid0 + 1])
      else:
        mu_scale = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
      mu = fri[0] * mu_scale
      mu2 = mu * mu
      dm = math.safe_div(D0, mu2 * (1.0 + mu2))
      if dm == 0.0:
        return types.vec16()

      n = ctx_Jaref_in[worldid, efcid0] * mu
      terms = types.vec16()
      terms[6] = mu
      tt = float(0.0)
      for dim in range(1, wp.static(condim)):
        efcid = efcid0 + dim
        scale = fri[dim - 1]
        u = ctx_Jaref_in[worldid, efcid] * scale
        terms[dim] = u
        terms[6 + dim] = scale
        tt += u * u

      t = wp.max(wp.sqrt(tt), types.MJ_MINVAL)
      inv_t = math.safe_div(1.0, t)
      for dim in range(1, wp.static(condim)):
        terms[dim] = terms[dim] * inv_t

      mu_n_over_t = mu * n * inv_t
      tangent_diag = mu2 - mu_n_over_t

      # Layout: normalized tangent u/t[1:6], scales[6:12], dm, mu, mu*n/t, tangent diagonal.
      terms[12] = dm
      terms[13] = mu
      terms[14] = mu_n_over_t
      terms[15] = tangent_diag
      return terms

    return func

  def make_hessian_entry(condim: int):
    @wp.func
    def func(
      # Data in:
      efc_J_in: wp.array3d[float],
      # In:
      terms: Any,
      rowadr: types.vec6i,
      worldid: int,
      pos1: int,
      pos2: int,
    ) -> float:
      z01 = terms[6] * efc_J_in[worldid, 0, rowadr[0] + pos1]
      z02 = terms[6] * efc_J_in[worldid, 0, rowadr[0] + pos2]
      projection1 = float(0.0)
      projection2 = float(0.0)
      tangent_dot = float(0.0)
      for dim in range(1, wp.static(condim)):
        z1 = terms[6 + dim] * efc_J_in[worldid, 0, rowadr[dim] + pos1]
        z2 = terms[6 + dim] * efc_J_in[worldid, 0, rowadr[dim] + pos2]
        projection1 += terms[dim] * z1
        projection2 += terms[dim] * z2
        tangent_dot += z1 * z2

      return _elliptic_hessian_entry_from_projections(
        terms[12],
        terms[13],
        terms[14],
        terms[15],
        z01,
        z02,
        projection1,
        projection2,
        tangent_dot,
      )

    return func

  curvature_terms3 = make_curvature_terms(3)
  curvature_terms4 = make_curvature_terms(4)
  curvature_terms6 = make_curvature_terms(6)
  hessian_entry3 = make_hessian_entry(3)
  hessian_entry4 = make_hessian_entry(4)
  hessian_entry6 = make_hessian_entry(6)

  @wp.func
  def curvature_terms(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    efc_D_in: wp.array2d[float],
    # In:
    fri: types.vec5,
    ctx_Jaref_in: wp.array2d[float],
    worldid: int,
    efcid0: int,
    condim: int,
  ) -> types.vec16:
    if wp.static(MAX_CONDIM == 3):
      return curvature_terms3(opt_impratio_invsqrt, efc_D_in, fri, ctx_Jaref_in, worldid, efcid0)

    if condim == 3:
      return curvature_terms3(opt_impratio_invsqrt, efc_D_in, fri, ctx_Jaref_in, worldid, efcid0)
    if wp.static(MAX_CONDIM == 4):
      return curvature_terms4(opt_impratio_invsqrt, efc_D_in, fri, ctx_Jaref_in, worldid, efcid0)
    if condim == 4:
      return curvature_terms4(opt_impratio_invsqrt, efc_D_in, fri, ctx_Jaref_in, worldid, efcid0)
    return curvature_terms6(opt_impratio_invsqrt, efc_D_in, fri, ctx_Jaref_in, worldid, efcid0)

  @wp.func
  def hessian_entry(
    # Data in:
    efc_J_in: wp.array3d[float],
    # In:
    terms: Any,
    rowadr: types.vec6i,
    worldid: int,
    pos1: int,
    pos2: int,
    condim: int,
  ) -> float:
    if wp.static(MAX_CONDIM == 3):
      return hessian_entry3(efc_J_in, terms, rowadr, worldid, pos1, pos2)

    if condim == 3:
      return hessian_entry3(efc_J_in, terms, rowadr, worldid, pos1, pos2)
    if wp.static(MAX_CONDIM == 4):
      return hessian_entry4(efc_J_in, terms, rowadr, worldid, pos1, pos2)
    if condim == 4:
      return hessian_entry4(efc_J_in, terms, rowadr, worldid, pos1, pos2)
    return hessian_entry6(efc_J_in, terms, rowadr, worldid, pos1, pos2)

  return curvature_terms, hessian_entry


@cache_kernel
def JTDACJ_sparse(
  cone_type: types.ConeType,
  max_condim: int,
  block_dim: int = types.BlockDim.update_gradient_JTDAJ_sparse,
  pool: int = 0,
  max_records: int = 0,
  is_discrete: bool = False,
  permuted: bool = False,
  deterministic: bool = False,
):
  # pool: the tile size of the island tile pool H is stored in (0: a dense H per world)
  POOL = pool
  IS_DISCRETE = is_discrete
  ELLIPTIC = cone_type == types.ConeType.ELLIPTIC
  MAX_CONDIM = max_condim
  PERMUTED = permuted
  module_options = {"enable_backward": False, "block_dim": block_dim}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN
    module_options["deterministic_max_records"] = max_records

  curvature_terms, hessian_entry = elliptic_curvature_funcs(MAX_CONDIM, IS_DISCRETE)

  @wp.kernel(module="unique", module_options=module_options, grid_stride=True)
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    h_perm: wp.array[int],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nrow_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    pool_row_in: wp.array2d[int],
    ctx_h_dof_local_in: wp.array2d[int],
    ctx_Jaref_in: wp.array2d[float],
    ctx_done_in: wp.array[bool],
    groups_per_world: int,
    # Out:
    h_out: wp.array3d[float],
  ):
    """J'DJ and cone curvature of sparse constraint blocks (pool: into island groups' blocks)."""
    worldid, slot, lane = wp.tid()
    if wp.static(ELLIPTIC):
      lanes = wp.block_dim()
    else:
      lanes = wp.static(JTDAJ_THREADS_PER_GROUP)
    if ctx_done_in[worldid]:
      return
    count = efc_jtdaj_nblock_in[worldid]
    for groupid in range(slot, count, groups_per_world):
      head_row = efc_jtdaj_adr_in[worldid, groupid]
      block_rows = efc_jtdaj_nrow_in[worldid, groupid]
      head_adr = efc_J_rowadr_in[worldid, head_row]
      support = efc_J_rownnz_in[worldid, head_row]
      n_entries = support * (support + 1) // 2

      is_cone = False
      if wp.static(ELLIPTIC):
        is_cone = efc_state_in[worldid, head_row] == types.ConstraintState.CONE
        condim = int(0)
        cone_rowadr = types.vec6i(head_adr, head_adr, head_adr, head_adr, head_adr, head_adr)
        if is_cone:
          conid = efc_id_in[worldid, head_row]
          if wp.static(MAX_CONDIM == 3):
            condim = int(3)
          else:
            condim = contact_dim_in[conid]
          for dim in range(1, wp.static(MAX_CONDIM)):
            cone_rowadr[dim] = head_adr + dim * support
          local_terms = types.vec16()
          if lane == 0:
            local_terms = curvature_terms(
              opt_impratio_invsqrt,
              efc_D_in,
              contact_friction_in[conid],
              ctx_Jaref_in,
              worldid,
              head_row,
              condim,
            )
          cone_terms = wp.tile_zeros(shape=(16,), dtype=float, storage="shared")
          for term_id in range(1, 16):
            wp.tile_scatter_masked(cone_terms, term_id, local_terms[term_id], lane == 0)

      for entry in range(lane, n_entries, lanes):
        block_col = int((wp.sqrt(float(8 * entry + 1)) - 1.0) * 0.5)
        block_row = entry - block_col * (block_col + 1) // 2
        dof_row = efc_J_colind_in[worldid, 0, head_adr + block_row]
        dof_col = efc_J_colind_in[worldid, 0, head_adr + block_col]
        hval = float(0.0)
        if wp.static(ELLIPTIC):
          if is_cone:
            hval = hessian_entry(
              efc_J_in,
              cone_terms,
              cone_rowadr,
              worldid,
              block_row,
              block_col,
              condim,
            )
        if not is_cone:
          for member in range(block_rows):
            member_row = head_row + member
            if efc_state_in[worldid, member_row] == types.ConstraintState.QUADRATIC.value:
              member_adr = efc_J_rowadr_in[worldid, member_row]
              j_row = efc_J_in[worldid, 0, member_adr + block_row]
              j_col = efc_J_in[worldid, 0, member_adr + block_col]
              hval += j_row * efc_D_in[worldid, member_row] * j_col
        if hval != 0.0:
          if wp.static(POOL):
            row_a = pool_row_in[worldid, dof_row]
            row_b = pool_row_in[worldid, dof_col]
            if row_a < 0 or row_b < 0:
              continue
            la = ctx_h_dof_local_in[worldid, dof_row]
            lb = ctx_h_dof_local_in[worldid, dof_col]
            # entry (la, lb) of the group's block in the tile pool, in its upper triangle
            if la <= lb:
              wp.atomic_add(h_out[worldid, row_a + wp.static(POOL) * (lb // wp.static(POOL))], lb % wp.static(POOL), hval)
            else:
              wp.atomic_add(h_out[worldid, row_b + wp.static(POOL) * (la // wp.static(POOL))], la % wp.static(POOL), hval)
            continue
          if wp.static(PERMUTED):
            dof_row = h_perm[dof_row]
            dof_col = h_perm[dof_col]
          wp.atomic_add(h_out[worldid, wp.min(dof_row, dof_col)], wp.max(dof_row, dof_col), hval)

  return kernel


def jtdaj_groups_per_world(nworld: int, max_groups: int, kernel: wp.Kernel, min_groups: int = 1) -> int:
  # CPU occupancy is (1, 1); keep group count independent of nworld for deterministic order.
  if not wp.get_device().is_cuda:
    return min_groups
  # Per-world work is sized for capacity and often idle, so cap groups at a few resident waves.
  block_size, min_grid_size = wp.get_suggested_block_size(kernel)
  device_warps = max(1, block_size * min_grid_size // JTDAJ_THREADS_PER_GROUP)
  return max(min_groups, min(max_groups, _JTDAJ_OVERSUBSCRIBE_WAVES * device_warps // nworld))


@functools.lru_cache(maxsize=None)
def _add_cone_contacts_func(max_condim: int):
  """Adds the curvature of the contacts in the cone's middle zone to a Hessian tile (sparse J)."""
  MAX_CONDIM = max_condim
  curvature_terms, hessian_entry = elliptic_curvature_funcs(max_condim, False)

  @wp.func
  def add_cone_contacts_fn(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    worldid: int,
    rank: int,
    ctx_Jaref_in: wp.array2d[float],
    mat_tile: Any,
    # Out:
    ctx_cone_ids_out: wp.array2d[int],
  ):
    # list the contacts in the cone's middle zone, each lane after the lanes before it
    lanes = wp.block_dim()
    nblock = efc_jtdaj_nblock_in[worldid]
    ncone_lane = int(0)
    for blockid in range(rank, nblock, lanes):
      if efc_state_in[worldid, efc_jtdaj_adr_in[worldid, blockid]] == types.ConstraintState.CONE.value:
        ncone_lane += 1
    prefix = wp.tile_scan_inclusive(wp.tile(ncone_lane))
    ncone = prefix[lanes - 1]
    if ncone == 0:
      return
    slot = wp.untile(prefix) - ncone_lane
    for blockid in range(rank, nblock, lanes):
      head_row = efc_jtdaj_adr_in[worldid, blockid]
      if efc_state_in[worldid, head_row] == types.ConstraintState.CONE.value:
        ctx_cone_ids_out[worldid, slot] = head_row
        slot += 1
    tile_sync()

    # a contact adds its curvature over the dofs it touches
    for c in range(ncone):
      head_row = ctx_cone_ids_out[worldid, c]
      head_adr = efc_J_rowadr_in[worldid, head_row]
      support = efc_J_rownnz_in[worldid, head_row]
      conid = efc_id_in[worldid, head_row]
      if wp.static(MAX_CONDIM == 3):
        condim = int(3)
      else:
        condim = contact_dim_in[conid]
      # the rows of a contact are stored one after the other over the same columns
      rowadr = types.vec6i(head_adr, head_adr, head_adr, head_adr, head_adr, head_adr)
      for dim in range(1, wp.static(MAX_CONDIM)):
        rowadr[dim] = head_adr + dim * support
      terms = curvature_terms(
        opt_impratio_invsqrt, efc_D_in, contact_friction_in[conid], ctx_Jaref_in, worldid, head_row, condim
      )
      n_entries = support * (support + 1) // 2
      for it in range((n_entries + lanes - 1) // lanes):
        entry = it * lanes + rank
        has_entry = entry < n_entries
        hrow = int(0)
        hcol = int(0)
        hval = float(0.0)
        if has_entry:
          block_col = int((wp.sqrt(float(8 * entry + 1)) - 1.0) * 0.5)
          block_row = entry - block_col * (block_col + 1) // 2
          dof_row = efc_J_colind_in[worldid, 0, head_adr + block_row]
          dof_col = efc_J_colind_in[worldid, 0, head_adr + block_col]
          hrow = wp.min(dof_row, dof_col)
          hcol = wp.max(dof_row, dof_col)
          hval = hessian_entry(efc_J_in, terms, rowadr, worldid, block_row, block_col, condim)
        # every lane has an entry of its own
        wp.tile_scatter_add(mat_tile, hrow, hcol, hval, has_entry, False)

  return add_cone_contacts_fn


@functools.lru_cache(maxsize=None)
def _update_gradient_cone_cholesky_sparse_func(nv_pad: int, skip_noflip: bool, max_condim: int):
  """Newton direction with elliptic cones, sparse Jacobian: cone contacts on the base Hessian."""
  NV_PAD = nv_pad
  SKIP_NOFLIP = skip_noflip
  add_cone_contacts = _add_cone_contacts_func(max_condim)

  @wp.func
  def update_gradient_cone_cholesky_sparse_fn(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    worldid: int,
    rank: int,
    ctx_Jaref_in: wp.array2d[float],
    ctx_grad_in: wp.array2d[float],
    ctx_h_in: wp.array3d[float],
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_cone_ids_out: wp.array2d[int],
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    if ctx_done_in[worldid]:
      return

    # a world with contacts in the cone's middle zone counts their rows as changes: it never skips
    if wp.static(SKIP_NOFLIP):
      if state_changed_count_in[worldid] == 0:
        return

    # the base Hessian in ctx.h stays without the cone terms: they go into the tile that is factored
    mat_tile = wp.tile_load(ctx_h_in[worldid], shape=(wp.static(NV_PAD), wp.static(NV_PAD)), storage="shared")
    add_cone_contacts(
      opt_impratio_invsqrt,
      contact_friction_in,
      contact_dim_in,
      efc_id_in,
      efc_jtdaj_adr_in,
      efc_jtdaj_nblock_in,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_D_in,
      efc_state_in,
      worldid,
      rank,
      ctx_Jaref_in,
      mat_tile,
      ctx_cone_ids_out,
    )
    # as _update_gradient_cholesky_func: Warp cannot factor in place a tile passed to a function
    wp.tile_cholesky_inplace(mat_tile, fill_mode="upper", zero_opposite=False)
    input_tile = wp.tile_load(ctx_grad_in[worldid], shape=wp.static(NV_PAD))
    output_tile = wp.tile_cholesky_solve(mat_tile, input_tile, fill_mode="upper")
    sums = wp.tile_reduce(wp.add, wp.tile_map(solve_search_sums, input_tile, output_tile))[0]
    ctx_search_dot_out[worldid] = sums[0]
    ctx_newton_decrement_out[worldid] = sums[1]
    # search has nv entries: the bounds-checked store drops the padding
    wp.tile_store(ctx_search_out[worldid], wp.tile_map(wp.mul, output_tile, -1.0))

  return update_gradient_cone_cholesky_sparse_fn


@cache_kernel
def _update_gradient_newton_elliptic_sparse(nv_pad: int, skip_noflip: bool, max_condim: int):
  update_gradient_cone_cholesky_sparse_fn = _update_gradient_cone_cholesky_sparse_func(nv_pad, skip_noflip, max_condim)

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False)
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    ctx_Jaref_in: wp.array2d[float],
    ctx_grad_in: wp.array2d[float],
    ctx_h_in: wp.array3d[float],
    state_changed_count_in: wp.array[int],
    ctx_done_in: wp.array[bool],
    # Out:
    ctx_cone_ids_out: wp.array2d[int],
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
  ):
    worldid, rank = wp.tid()
    update_gradient_cone_cholesky_sparse_fn(
      opt_impratio_invsqrt,
      contact_friction_in,
      contact_dim_in,
      efc_id_in,
      efc_jtdaj_adr_in,
      efc_jtdaj_nblock_in,
      efc_J_rownnz_in,
      efc_J_rowadr_in,
      efc_J_colind_in,
      efc_J_in,
      efc_D_in,
      efc_state_in,
      worldid,
      rank,
      ctx_Jaref_in,
      ctx_grad_in,
      ctx_h_in,
      state_changed_count_in,
      ctx_done_in,
      ctx_cone_ids_out,
      ctx_search_out,
      ctx_search_dot_out,
      ctx_newton_decrement_out,
    )

  return kernel


def _newton_direction_elliptic_sparse(m: types.Model, d: types.Data, ctx: SolverContext, skip_noflip: bool):
  """Newton direction from the base Hessian in ctx.h plus the cone contacts (sparse Jacobian)."""
  max_condim = max(3, int(m.nmaxcondim))
  wp.launch_tiled(
    _update_gradient_newton_elliptic_sparse(m.nv_pad, skip_noflip, max_condim),
    dim=d.nworld,
    inputs=[
      m.opt.impratio_invsqrt,
      d.contact.friction,
      d.contact.dim,
      d.efc.id,
      d.efc.jtdaj_adr,
      d.efc.jtdaj_nblock,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.D,
      d.efc.state,
      ctx.Jaref,
      ctx.grad,
      ctx.h,
      ctx.state_changed_count if skip_noflip else d.nefc,
      ctx.done,
    ],
    outputs=[ctx.cone_ids, ctx.search, ctx.search_dot, ctx.newton_decrement],
    block_dim=m.block_dim.update_gradient_cholesky,
  )


def _update_mgrad_cg(m: types.Model, d: types.Data, ctx: SolverContext):
  """Computes Mgrad = M^-1 grad for CG (accounting for discrete effective metric)."""
  if m.opt.integrator == types.IntegratorType.DISCRETE:
    if m.nefmK > 0 or m.nflexrodhinge > 0 or (m.opt.enableflags & types.EnableBit.SLEEP):
      derivative.eff_prec(
        m,
        d,
        ctx.Mgrad,
        ctx.grad,
        x_scratch=ctx.solve_ld_scratch,
        tw_diag=ctx.tw_diag,
        skip=ctx.done,
        tree_blk_val=ctx.tree_blk_val,
        tree_blk_active=ctx.tree_blk_active,
      )
    else:
      smooth.solve_LD(m, d, d.qHLD, d.qHDiagInv, ctx.Mgrad, ctx.grad, x_scratch=ctx.solve_ld_scratch)
  else:
    smooth.solve_m(m, d, ctx.Mgrad, ctx.grad, x_scratch=ctx.solve_ld_scratch)


@cache_kernel
def _update_gradient_capstan_hessian(
  include_quad: bool = False,
  enable_sleep: bool = False,
  permuted: bool = False,
  deterministic: bool = False,
):
  INCLUDE_QUAD = include_quad
  ENABLE_SLEEP = enable_sleep
  PERMUTED = permuted
  module_options = {"enable_backward": False}
  if deterministic:
    module_options["deterministic"] = wp.DeterministicMode.RUN_TO_RUN

  @wp.kernel(module="unique", module_options=module_options, grid_stride=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    tendon_capadr: wp.array[int],
    tendon_slipadr: wp.array[int],
    ten_J_rownnz: wp.array[int],
    ten_J_rowadr: wp.array[int],
    ten_J_colind: wp.array[int],
    h_perm: wp.array[int],
    capblock_tendonid: wp.array[int],
    # Data in:
    ten_Jslip_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    capblock_efcadr_in: wp.array2d[int],
    capblock_num_in: wp.array2d[int],
    # In:
    cap_H_in: wp.array4d[float],
    ctx_done_in: wp.array[bool],
    # Out:
    h_out: wp.array3d[float],
  ):
    worldid, capid, entry = wp.tid()
    if ctx_done_in[worldid]:
      return
    efcid0 = capblock_efcadr_in[worldid, capid]
    if efcid0 < 0:
      return
    state0 = efc_state_in[worldid, efcid0]
    is_quad = wp.static(INCLUDE_QUAD) and (state0 == types.ConstraintState.QUADRATIC.value)
    is_cone = state0 == types.ConstraintState.CONE.value
    if not (is_quad or is_cone):
      return
    tenid = capblock_tendonid[capid]
    rownnz = ten_J_rownnz[tenid]
    if entry >= rownnz * (rownnz + 1) // 2:
      return

    jj = int((wp.sqrt(float(8 * entry + 1)) - 1.0) * 0.5)
    if jj * (jj + 1) // 2 > entry:
      jj -= 1
    elif (jj + 1) * (jj + 2) // 2 <= entry:
      jj += 1
    ii = entry - jj * (jj + 1) // 2

    nbend = capblock_num_in[worldid, capid]
    capadr = tendon_capadr[tenid]
    j_base = tendon_slipadr[tenid]
    val = float(0.0)
    if is_quad:
      for a in range(nbend):
        bend = efc_id_in[worldid, efcid0 + a] - capadr
        ja = ten_Jslip_in[worldid, j_base + bend * rownnz + ii]
        jb = ten_Jslip_in[worldid, j_base + bend * rownnz + jj]
        val += ja * efc_D_in[worldid, efcid0 + a] * jb
    else:
      jb_vec = types.vec8(0.0)
      for b in range(nbend):
        bend = efc_id_in[worldid, efcid0 + b] - capadr
        jb_vec[b] = ten_Jslip_in[worldid, j_base + bend * rownnz + jj]
      for a in range(nbend):
        bend = efc_id_in[worldid, efcid0 + a] - capadr
        ja = ten_Jslip_in[worldid, j_base + bend * rownnz + ii]
        if ja != 0.0:
          hb = float(0.0)
          for b in range(nbend):
            hb += cap_H_in[worldid, capid, a, b] * jb_vec[b]
          val += ja * hb

    if val != 0.0:
      rowadr_ten = ten_J_rowadr[tenid]
      dofi = ten_J_colind[rowadr_ten + ii]
      dofj = ten_J_colind[rowadr_ten + jj]
      if wp.static(ENABLE_SLEEP):
        if _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dofi) or _is_dof_asleep(dof_treeid, tree_awake_in, worldid, dofj):
          return
      if wp.static(PERMUTED):
        dofi = h_perm[dofi]
        dofj = h_perm[dofj]
      wp.atomic_add(h_out[worldid, wp.min(dofi, dofj)], wp.max(dofi, dofj), val)  # kernel_analyzer: ignore[atomic]

  return kernel


def _update_gradient(m: types.Model, d: types.Data, ctx: SolverContext, grad: bool = True):
  use_cg = _use_cg(m)
  # grad = Ma - qfrc_smooth - qfrc_constraint (CG iterations set it in _update_qfrc_constraint)
  if use_cg:
    if grad:
      wp.launch_tiled(
        _update_gradient_grad_tiled,
        dim=d.nworld,
        inputs=[m.nv, d.qfrc_smooth, d.qfrc_constraint, d.efc.Ma, ctx.done],
        outputs=[ctx.grad, ctx.grad_dot],
        block_dim=m.block_dim.update_gradient_grad,
      )
  else:
    wp.launch(
      _update_gradient_zero_grad_dot(False),
      dim=d.nworld,
      inputs=[d.nefc, ctx.alpha, ctx.done],
      outputs=[ctx.grad_dot, ctx.newton_decrement, ctx.grad_scale, ctx.search_unchanged],
    )
    mask_sleep = _hold_sleeping(m)
    wp.launch(
      _update_gradient_grad(False, mask_sleep, bool(m.opt.deterministic & types.DeterminismType.ATOMICS)),
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake, d.qfrc_smooth, d.qfrc_constraint, d.efc.Ma, d.nefc, ctx.done],
      outputs=[ctx.grad, ctx.grad_dot],
    )

  if use_cg:
    _update_mgrad_cg(m, d, ctx)
  elif m.opt.solver == types.SolverType.NEWTON:
    solve_hessian(m, d, ctx)
  else:
    raise ValueError(f"Unknown solver type: {m.opt.solver}")

  if _hold_sleeping(m):
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, min(m.nv, ctx.Mgrad.shape[1])),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[ctx.Mgrad],
    )
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[ctx.search],
    )


def solve_hessian(m: types.Model, d: types.Data, ctx: SolverContext):
  """Assembles Newton's Hessian and solves H * ctx.search = -ctx.grad."""
  if m.opt.solver != types.SolverType.NEWTON:
    raise ValueError("Hessian solve requires the Newton solver")
  if island.rows_in_island_order(d):
    _island_solver().solve_hessian(m, d, ctx)
    return
  is_discrete = m.opt.integrator == types.IntegratorType.DISCRETE
  enable_sleep = bool(m.opt.enableflags & types.EnableBit.SLEEP)
  permuted = _use_h_perm(m)
  # Overlap structural symbolic Cholesky with Hessian assembly on a side stream
  sym_stream = None
  if _is_structural_h_tiles(m) and ctx.h_tile_nz is None:
    sym_stream = _launch_symbolic_cholesky_stream(
      m,
      d,
      ctx.done,
      ctx.h_row_mask,
      ctx.h_col_mask,
      ctx.h_tile_is_diag,
      ctx.h_col_list,
      ctx.h_col_cnt,
      ctx.efm_con,
      permuted=permuted,
    )
  # h = M + (efc_J.T * efc_D * active) @ efc_J
  if m.is_sparse:
    m_mat = d.qH if is_discrete else d.M
    scatter_m = m.nv > types.CHOLESKY_LARGE_DIM
    wp.launch(
      _update_gradient_init_h_sparse(True, enable_sleep, permuted, scatter_m),
      dim=(d.nworld, m.nv_pad, _INIT_H_SECTOR),
      inputs=[
        m.nv,
        m.dof_treeid,
        m.M_elemid,
        m.h_invperm,
        d.nf,
        m_mat,
        d.tree_awake,
        d.efc.D,
        d.efc.state,
        d.dof_frictionadr,
        ctx.done,
      ],
      outputs=[ctx.h],
    )
    if scatter_m:
      wp.launch(
        _scatter_m_h_sparse(enable_sleep, permuted),
        dim=(d.nworld, m.nC),
        inputs=[m.dof_treeid, m.M_colind, m.M_hinit_i, m.h_perm, m_mat, d.tree_awake, ctx.done],
        outputs=[ctx.h],
      )

    # an incremental base Hessian holds no cone terms: they are added for the factorization
    elliptic = m.opt.cone == types.ConeType.ELLIPTIC and ctx.cone_ids is None
    cone = types.ConeType.ELLIPTIC if elliptic else types.ConeType.PYRAMIDAL
    max_condim = 3
    if elliptic and m.nmaxcondim > 3:
      max_condim = int(m.nmaxcondim)
    threads_per_group = 1 if elliptic and wp.get_device().is_cpu else JTDAJ_THREADS_PER_GROUP
    block_dim = threads_per_group if elliptic else m.block_dim.update_gradient_JTDAJ_sparse
    jtdaj_kernel = JTDACJ_sparse(cone, max_condim, block_dim, 0, 0, is_discrete, permuted)
    groups_per_world = jtdaj_groups_per_world(d.nworld, d.njmax, jtdaj_kernel)
    if bool(m.opt.deterministic & types.DeterminismType.ATOMICS):
      # a group adds the upper triangle over its row support, not over all dofs
      support = m.max_efc_J_rownnz
      entries_per_lane = ceil((support * (support + 1) // 2) / threads_per_group)
      max_records = ceil(d.njmax / groups_per_world) * entries_per_lane
      jtdaj_kernel = JTDACJ_sparse(cone, max_condim, block_dim, 0, max_records, is_discrete, permuted, True)
    jtdaj_inputs = [
      m.opt.impratio_invsqrt,
      m.h_perm,
      d.contact.friction,
      d.contact.dim,
      d.efc.id,
      d.efc.jtdaj_adr,
      d.efc.jtdaj_nrow,
      d.efc.jtdaj_nblock,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.D,
      d.efc.state,
      None,
      None,
      ctx.Jaref,
      ctx.done,
      groups_per_world,
    ]
    wp.launch(
      jtdaj_kernel,
      dim=(d.nworld, groups_per_world, threads_per_group),
      inputs=jtdaj_inputs,
      outputs=[ctx.h],
      block_dim=block_dim,
    )
  else:
    m_mat = d.qH if is_discrete else d.M
    elliptic = m.opt.cone == types.ConeType.ELLIPTIC
    block_dim = _jtdaj_dense_block_dim(m)
    wp.launch_tiled(
      _update_gradient_JTDAJ_dense_tiled(
        m.nv_pad, types.TILE_SIZE_JTDAJ_DENSE, d.njmax, m.M_colind.shape[0], elliptic, enable_sleep
      ),
      dim=d.nworld,
      inputs=[
        m.nv,
        m.dof_treeid,
        m.M_colind,
        m.M_hinit_i,
        d.nefc,
        m_mat,
        d.tree_awake,
        d.efc.J,
        d.efc.D,
        d.efc.state,
        ctx.done,
        ctx.cone_coef,
        ctx.cone_weight,
        ctx.cone_base,
      ],
      outputs=[ctx.h],
      block_dim=block_dim,
    )

  if is_discrete:
    _add_discrete_metric_h(m, d, ctx.h, ctx.done, ctx.efm_con, sph_state=ctx.sph_state)

  if _has_capstan(m) and ctx.cap_H is not None and ctx.cap_H.shape[1] > 0:
    n_tri_max = max(1, m.max_ten_J_rownnz * (m.max_ten_J_rownnz + 1) // 2)
    det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
    wp.launch(
      _update_gradient_capstan_hessian(m.is_sparse, enable_sleep, permuted, det_atomics),
      dim=(d.nworld, m.ncapblock, n_tri_max),
      inputs=[
        m.dof_treeid,
        m.tendon_capadr,
        m.tendon_slipadr,
        m.ten_J_rownnz,
        m.ten_J_rowadr,
        m.ten_J_colind,
        m.h_perm,
        m.capblock_tendonid,
        d.ten_Jslip,
        d.tree_awake,
        d.efc.id,
        d.efc.D,
        d.efc.state,
        d.capblock_efcadr,
        d.capblock_num,
        ctx.cap_H,
        ctx.done,
      ],
      outputs=[ctx.h],
    )

  if ctx.cone_ids is not None:
    _newton_direction_elliptic_sparse(m, d, ctx, False)
  else:
    _cholesky_factorize_solve(m, d, ctx, sym_stream=sym_stream)


def _update_h_incremental(m: types.Model, d: types.Data, ctx: SolverContext):
  """Update upper triangle of H with delta from constraints that changed QUADRATIC state."""
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  if m.is_sparse:
    permuted = _use_h_perm(m)
    inc_kernel = _update_gradient_h_incremental_sparse(0, permuted, False)
    slots = jtdaj_groups_per_world(d.nworld, ctx.quad_changed_ids.shape[1], inc_kernel)
    if det_atomics:
      support = m.max_efc_J_rownnz
      entries_per_lane = ceil((support * (support + 1) // 2) / JTDAJ_THREADS_PER_GROUP)
      max_records = ceil(ctx.quad_changed_ids.shape[1] / slots) * entries_per_lane
      inc_kernel = _update_gradient_h_incremental_sparse(max_records, permuted, True)
    wp.launch(
      inc_kernel,
      dim=(d.nworld, slots, JTDAJ_THREADS_PER_GROUP),
      inputs=[
        m.h_perm,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        d.efc.J_colind,
        d.efc.J,
        d.efc.D,
        d.efc.state,
        ctx.quad_changed_ids,
        ctx.quad_changed_count,
        slots,
      ],
      outputs=[ctx.h],
    )
  else:
    # two groups per world keep busy iterations at large nworld as fast as one thread per element
    ntri = m.nv * (m.nv + 1) // 2
    groups = jtdaj_groups_per_world(d.nworld, ceil(ntri / JTDAJ_THREADS_PER_GROUP), _update_gradient_h_incremental, 2)
    threads_per_world = min(groups * JTDAJ_THREADS_PER_GROUP, ntri)
    wp.launch(
      _update_gradient_h_incremental,
      dim=(d.nworld, threads_per_world),
      inputs=[
        m.nv,
        d.efc.J,
        d.efc.D,
        d.efc.state,
        ctx.quad_changed_ids,
        ctx.quad_changed_count,
        threads_per_world,
      ],
      outputs=[ctx.h],
    )


def _update_gradient_incremental(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext,
  stable_fast: bool = False,
  h_stream: wp.Stream | None = None,
  gradient_ready: bool = False,
):
  """Incremental gradient update: update H for changed constraints + re-factorize.

  Skips the full J^T*D*J rebuild by applying only the delta from constraints
  that changed QUADRATIC state, then re-factorizes and solves. If h_stream is given,
  the caller already launched _update_h_incremental on it. If gradient_ready, the
  caller's fused kernel already produced the gradient.
  """
  if not gradient_ready:
    changed = ctx.state_changed_count if stable_fast else d.nefc
    wp.launch(
      _update_gradient_zero_grad_dot(stable_fast),
      dim=d.nworld,
      inputs=[changed, ctx.alpha, ctx.done],
      outputs=[ctx.grad_dot, ctx.newton_decrement, ctx.grad_scale, ctx.search_unchanged],
    )

    det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
    mask_sleep = _hold_sleeping(m)
    wp.launch(
      _update_gradient_grad(stable_fast, mask_sleep, det_atomics),
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake, d.qfrc_smooth, d.qfrc_constraint, d.efc.Ma, changed, ctx.done],
      outputs=[ctx.grad, ctx.grad_dot],
    )

  if h_stream is None:
    _update_h_incremental(m, d, ctx)
  else:
    wp.wait_stream(h_stream)

  if ctx.cone_ids is not None:
    _newton_direction_elliptic_sparse(m, d, ctx, stable_fast)
  else:
    _cholesky_factorize_solve(m, d, ctx, skip_unchanged=True, skip_noflip=stable_fast)
  if _hold_sleeping(m):
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, min(m.nv, ctx.Mgrad.shape[1])),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[ctx.Mgrad],
    )
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[ctx.search],
    )


@cache_kernel
def _solve_search_update_cg_tiled(
  warn_overflow: int, proximal: bool = False, record_iter_overflow: bool = True, fused_diag: bool = False
):
  WARN_OVERFLOW = warn_overflow
  PROXIMAL = proximal
  RECORD_ITER_OVERFLOW = record_iter_overflow
  FUSED_DIAG = fused_diag

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_iterations: int,
    # Data in:
    qfrc_smooth_in: wp.array2d[float],
    qfrc_constraint_in: wp.array2d[float],
    efc_Ma_in: wp.array2d[float],
    # In:
    ctx_inertia_scale_in: wp.array[float],
    ctx_prev_grad_in: wp.array2d[float],
    ctx_prev_Mgrad_in: wp.array2d[float],
    ctx_search_in: wp.array2d[float],
    ctx_improvement_in: wp.array[float],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    diag_prec_in: wp.array2d[float],
    # Data out:
    solver_niter_out: wp.array[int],
    overflow_out: wp.array[int],
    # Out:
    ctx_grad_out: wp.array2d[float],
    ctx_Mgrad_out: wp.array2d[float],
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_prev_grad_out: wp.array2d[float],
    ctx_prev_Mgrad_out: wp.array2d[float],
    nsolving_out: wp.array[int],
    ctx_done_out: wp.array[bool],
  ):
    worldid, tid = wp.tid()

    if ctx_done_in[worldid]:
      return

    niter = solver_niter_out[worldid] + 1
    BLOCK_DIM = wp.block_dim()

    # Hager-Zhang: d' * y, y' * M * y, y' * Mgrad, d' * grad, and grad' * grad
    local_sums = types.vec5(0.0)
    for dofid in range(tid, nv, BLOCK_DIM):
      if wp.static(FUSED_DIAG):
        grad = efc_Ma_in[worldid, dofid] - qfrc_smooth_in[worldid, dofid] - qfrc_constraint_in[worldid, dofid]
        Mgrad = diag_prec_in[worldid, dofid] * grad
        ctx_grad_out[worldid, dofid] = grad
        ctx_Mgrad_out[worldid, dofid] = Mgrad
      else:
        grad = ctx_grad_out[worldid, dofid]
        Mgrad = ctx_Mgrad_out[worldid, dofid]
      graddif = grad - ctx_prev_grad_in[worldid, dofid]
      mgraddif = Mgrad - ctx_prev_Mgrad_in[worldid, dofid]
      search = ctx_search_in[worldid, dofid]
      local_sums += types.vec5(search * graddif, graddif * mgraddif, graddif * Mgrad, search * grad, grad * grad)

    # also syncs the block before niter, done, search and prev_grad are written
    sums = wp.tile_reduce(wp.add, wp.tile(local_sums, preserve_type=True))[0]

    alpha = ctx_alpha_in[worldid]
    if wp.static(PROXIMAL):
      if alpha == 0.0:
        if tid == 0:
          ctx_done_out[worldid] = True
          wp.atomic_add(nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]
        return

    tolerance = opt_tolerance[worldid % opt_tolerance.shape[0]]
    scale = ctx_inertia_scale_in[worldid]
    improvement = scale * ctx_improvement_in[worldid]
    gradient = scale * wp.sqrt(sums[4])
    if wp.static(PROXIMAL):
      done = (improvement > 0.0 and improvement < tolerance) or (gradient < tolerance)
      stop = done or niter >= opt_iterations
    else:
      done = (alpha == 0.0) or (improvement > 0.0 and improvement < tolerance) or (gradient < tolerance)
      stop = done or niter == opt_iterations

    if tid == 0:
      solver_niter_out[worldid] = niter
      if stop:
        if wp.static(RECORD_ITER_OVERFLOW):
          if not done:
            if wp.static(bool(WARN_OVERFLOW & OverflowType.ITERATIONS)):
              wp.printf(
                "solver iterations limit reached - please increase iterations beyond %u\n"
                "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
                opt_iterations,
              )
            overflow_out[worldid] = overflow_out[worldid] | OverflowType.ITERATIONS
        ctx_done_out[worldid] = True
        wp.atomic_add(nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]

    if stop:
      return

    d_dot_y = sums[0]
    if d_dot_y < types.MJ_MINVAL:
      # conjugacy lost: restart to steepest descent
      beta = 0.0
    else:
      inv_dy = 1.0 / d_dot_y
      beta_hz = (sums[2] - 2.0 * sums[1] * inv_dy * sums[3]) * inv_dy
      # diverge from MuJoCo C (eta_k < 0): clamp beta >= 0 (HZ+) to avoid amplifying 1-ulp
      # parallel-reduction gradient differences (e.g. tree.xml) and an extra d' * d norm reduction
      beta = wp.max(0.0, beta_hz)

    local_search_dot = float(0.0)
    for dofid in range(tid, nv, BLOCK_DIM):
      mgrad = ctx_Mgrad_out[worldid, dofid]
      search = -1.0 * mgrad + beta * ctx_search_in[worldid, dofid]

      ctx_search_out[worldid, dofid] = search
      local_search_dot += search * search

      ctx_prev_grad_out[worldid, dofid] = ctx_grad_out[worldid, dofid]
      ctx_prev_Mgrad_out[worldid, dofid] = mgrad

    search_dot_sum = wp.tile_reduce(wp.add, wp.tile(local_search_dot, preserve_type=True))

    if tid == 0:
      ctx_search_dot_out[worldid] = search_dot_sum[0]

  return kernel


@wp.func
def newton_converged(
  tolerance: float, scale: float, alpha: float, improvement: float, grad_dot: float, newton_decrement: float
) -> bool:
  """Newton termination test; scale is the inverse inertia trace of the world or island."""
  improvement = scale * improvement
  gradient = scale * wp.sqrt(grad_dot)
  model_improvement = scale * 0.5 * newton_decrement
  return (
    (alpha == 0.0)
    or (improvement > 0.0 and improvement < tolerance)
    or (gradient < tolerance)
    or (model_improvement < tolerance)
  )


@functools.lru_cache(maxsize=None)
def _solve_done_func(warn_overflow: int, proximal: bool = False, record_iter_overflow: bool = True):
  PROXIMAL = proximal
  RECORD_ITER_OVERFLOW = record_iter_overflow

  @wp.func
  def solve_done_fn(
    # Model:
    opt_tolerance: wp.array[float],
    opt_iterations: int,
    # In:
    worldid: int,
    ctx_inertia_scale_in: wp.array[float],
    ctx_grad_dot_in: wp.array[float],
    ctx_newton_decrement_in: wp.array[float],
    ctx_improvement_in: wp.array[float],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    # Data out:
    solver_niter_out: wp.array[int],
    overflow_out: wp.array[int],
    # Out:
    nsolving_out: wp.array[int],
    ctx_done_out: wp.array[bool],
  ):
    if ctx_done_in[worldid]:
      return

    alpha = ctx_alpha_in[worldid]
    if wp.static(PROXIMAL):
      if alpha == 0.0:
        ctx_done_out[worldid] = True
        wp.atomic_add(nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]
        return

    solver_niter_out[worldid] += 1
    tolerance = opt_tolerance[worldid % opt_tolerance.shape[0]]
    scale = ctx_inertia_scale_in[worldid]

    if wp.static(PROXIMAL):
      improvement = scale * ctx_improvement_in[worldid]
      gradient = scale * wp.sqrt(ctx_grad_dot_in[worldid])
      model_improvement = scale * 0.5 * wp.max(0.0, ctx_newton_decrement_in[worldid])
      done = (improvement > 0.0 and improvement < tolerance) or (gradient < tolerance) or (model_improvement < tolerance)
      at_limit = solver_niter_out[worldid] >= opt_iterations
    else:
      done = newton_converged(
        tolerance,
        scale,
        alpha,
        ctx_improvement_in[worldid],
        ctx_grad_dot_in[worldid],
        ctx_newton_decrement_in[worldid],
      )
      at_limit = solver_niter_out[worldid] == opt_iterations
    if done or at_limit:
      # if the solver has converged or the maximum number of iterations has been reached then
      # mark this world as done and remove it from the number of unconverged worlds
      if wp.static(RECORD_ITER_OVERFLOW):
        if not done and at_limit:
          if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
            wp.printf(
              "solver iterations limit reached - please increase iterations beyond %u\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
              opt_iterations,
            )
          overflow_out[worldid] = overflow_out[worldid] | OverflowType.ITERATIONS
      ctx_done_out[worldid] = True
      wp.atomic_add(nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]

  return solve_done_fn


@cache_kernel
def _solve_done(warn_overflow: int, proximal: bool = False, record_iter_overflow: bool = True):
  solve_done_fn = _solve_done_func(warn_overflow, proximal, record_iter_overflow)

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_tolerance: wp.array[float],
    opt_iterations: int,
    # In:
    ctx_inertia_scale_in: wp.array[float],
    ctx_grad_dot_in: wp.array[float],
    ctx_newton_decrement_in: wp.array[float],
    ctx_improvement_in: wp.array[float],
    ctx_alpha_in: wp.array[float],
    ctx_done_in: wp.array[bool],
    # Data out:
    solver_niter_out: wp.array[int],
    overflow_out: wp.array[int],
    # Out:
    nsolving_out: wp.array[int],
    ctx_done_out: wp.array[bool],
  ):
    worldid = wp.tid()
    solve_done_fn(
      opt_tolerance,
      opt_iterations,
      worldid,
      ctx_inertia_scale_in,
      ctx_grad_dot_in,
      ctx_newton_decrement_in,
      ctx_improvement_in,
      ctx_alpha_in,
      ctx_done_in,
      solver_niter_out,
      overflow_out,
      nsolving_out,
      ctx_done_out,
    )

  return kernel


# The linesearch runs in ray units anchored at the last gradient rebuild, and
# its bracketing arithmetic cannot resolve steps below ~eps times the gross
# derivative-term magnitude over the curvature (see _linesearch_iterative_kernel).
# A world whose tolerance sits below that floor could never terminate on the
# stale ray; rebuilding re-anchors the arithmetic at the current (much smaller)
# gradient scale. The 8 is an allowance for the reduction depth of the sums.
_ALPHA_NOISE_EPS = 8.0 * 1.1920929e-07  # 8 * float32 eps


def _incremental_elliptic(m: types.Model) -> bool:
  """Whether elliptic cones keep an incremental base Hessian, with the cone terms added on top.

  The base holds M and the quadratic rows, which change when a row changes state. The curvature of
  a contact in the cone's middle zone changes with every iterate; it is added to the tile that is
  factored.
  """
  return (
    not _use_cg(m)
    and m.opt.solver == types.SolverType.NEWTON
    and m.opt.cone == types.ConeType.ELLIPTIC
    and m.is_sparse
    and m.nv <= types.H_ONE_TILE_MAX
    and m.opt.integrator != types.IntegratorType.DISCRETE
    and not (m.opt.enableflags & types.EnableBit.SLEEP)
    and not _has_capstan(m)
  )


def _use_incremental(m: types.Model, ctx: SolverContext) -> bool:
  """Whether constraint state changes are tracked for incremental H updates."""
  return (
    not _use_cg(m)
    and m.opt.solver == types.SolverType.NEWTON
    and (m.opt.cone != types.ConeType.ELLIPTIC or ctx.cone_ids is not None)
    and not _has_capstan(m)
  )


@wp.func
def _zero_change_counters_fn(
  # In:
  worldid: int,
  # Out:
  quad_changed_count_out: wp.array[int],
  state_changed_count_out: wp.array[int],
):
  quad_changed_count_out[worldid] = 0
  state_changed_count_out[worldid] = 0


def _linesearch_update_efc(m: types.Model, d: types.Data) -> bool:
  """Whether the CG linesearch sets pyramidal efc force and state with Jaref."""
  if not _use_cg(m) or d.njmax == 0 or m.opt.cone != types.ConeType.PYRAMIDAL or _has_capstan(m):
    return False
  # with fewer worlds than SMs, long rows run faster over (nworld, njmax) in _update_efc_force
  device = d.qacc.device
  return not device.is_cuda or d.nworld >= device.sm_count or d.njmax <= 8 * m.block_dim.linesearch_iterative


@wp.kernel(grid_stride=True)
def _zero_change_counters(
  # Out:
  quad_changed_count_out: wp.array[int],
  state_changed_count_out: wp.array[int],
):
  worldid = wp.tid()
  _zero_change_counters_fn(worldid, quad_changed_count_out, state_changed_count_out)


# Threads of the megakernel that must fit an SM: 16 blocks of 32 bound it at 128 registers per
# thread. Unbounded it takes 255 and half as many blocks are resident.
MEGAKERNEL_THREADS_PER_SM = 512
# Changed Jacobian rows that the megakernel stages in shared memory at a time for the dense Hessian
# update, so a lane loads each row once instead of once per Hessian element.
MEGAKERNEL_STAGE_ROWS = 4


def _megakernel_block_dim(m: types.Model, d: types.Data) -> int:
  """Threads of a megakernel block, which solves one world."""
  block_dim = m.block_dim.solve_megakernel
  device = d.qacc.device
  if m.nv <= types.H_ONE_TILE_MAX or not device.is_cuda:
    return block_dim
  # The blocked factorization above one tile uses more threads: four times as many while such
  # blocks of all worlds are resident at once, twice as many beyond that.
  if 4 * block_dim * d.nworld <= device.sm_count * MEGAKERNEL_THREADS_PER_SM:
    return 4 * block_dim
  return 2 * block_dim


def _megakernel_from_start(m: types.Model) -> bool:
  """Whether the megakernel also runs the first iterations, in which every world is solving."""
  # Not for elliptic cones: a dense Hessian is rebuilt every iteration, and with a sparse Jacobian a
  # world with contacts in the cone's middle zone factors every iteration; both measured faster as
  # launches of their own while most worlds solve. Not for worlds with dofs for less than half the
  # lanes of a block, which then mostly idle.
  return m.opt.cone == types.ConeType.PYRAMIDAL and 2 * m.nv > m.block_dim.solve_megakernel


def _megakernel_capacity(m: types.Model, d: types.Data, ctx: SolverContext) -> int:
  """Worlds whose blocks of the megakernel are resident on the device at once.

  Where the megakernel does not start, it takes over once this many worlds are left.
  """
  device = d.qacc.device
  if not device.is_cuda:
    return d.nworld
  block_size, min_grid_size = wp.get_suggested_block_size(_megakernel_kernel(m, d, ctx), device)
  return block_size * min_grid_size // _megakernel_block_dim(m, d)


@wp.kernel
def _megakernel_waiting(
  # In:
  nsolving_in: wp.array[int],
  capacity: int,
  # Out:
  waiting_out: wp.array[int],
):
  waiting_out[0] = int(nsolving_in[0] > capacity)


@wp.kernel
def _megakernel_worlds(
  # In:
  ctx_done_in: wp.array[bool],
  # Out:
  nlisted_out: wp.array[int],
  worlds_out: wp.array[int],
):
  """Lists the worlds that are still solving, one block of the megakernel each."""
  worldid = wp.tid()
  if not ctx_done_in[worldid]:
    worlds_out[wp.atomic_add(nlisted_out, 0, 1)] = worldid  # kernel_analyzer: ignore[atomic]


def _megakernel_round(m: types.Model, d: types.Data, ctx: SolverContext, nsolving: wp.array, waiting: wp.array, capacity: int):
  """One round per phase, and whether the worlds still solving exceed the megakernel's capacity."""
  _solver_iteration(m, d, ctx, nsolving)
  wp.launch(_megakernel_waiting, dim=1, inputs=[nsolving, capacity], outputs=[waiting])


def _megakernel_supported(m: types.Model) -> bool:
  """Whether the Newton iterations run as one launch with a loop per world."""
  return (
    not _use_cg(m)
    and m.opt.solver == types.SolverType.NEWTON
    and (
      m.nv <= types.H_ONE_TILE_MAX
      or (m.opt.cone != types.ConeType.ELLIPTIC and (m.nv <= _SPARSE_BLOCK_CHOLESKY_DIM or m.M_tile_full))
    )
    # a sparse elliptic Hessian rebuilt in every iteration is faster with a launch of its own
    and not (m.is_sparse and m.opt.cone == types.ConeType.ELLIPTIC and not _incremental_elliptic(m))
    and m.opt.integrator != types.IntegratorType.DISCRETE
    # the megakernel reads full M and does not mask sleeping DOFs
    and not (m.opt.enableflags & types.EnableBit.SLEEP)
    # the megakernel runs the phases' unordered atomics and has no deterministic variant
    and not (m.opt.deterministic & types.DeterminismType.ATOMICS)
    # capstan blocks use the decoupled linesearch and block Hessian
    and not _has_capstan(m)
  )


@cache_kernel
def _solve_megakernel(
  nv: int,
  nv_pad: int,
  ls_iterations: int,
  cone_type: types.ConeType,
  is_sparse: bool,
  warn_overflow: int,
  njmax: int,
  nC: int,
  cone_rows: bool,
  block_dim: int,
  cone_sparse: bool = False,
  max_condim: int = 3,
):
  """Newton iterations of a world in one block: the phases of _solver_iteration in a loop."""
  NV = nv
  STAGE_ROWS = MEGAKERNEL_STAGE_ROWS
  STAGE_WIDTH = -(-nv // block_dim) * block_dim
  IS_SPARSE = is_sparse
  # elliptic cones with a sparse Jacobian: an incremental base Hessian, the cone contacts on top
  CONE_SPARSE = cone_sparse
  INCREMENTAL = cone_type != types.ConeType.ELLIPTIC or cone_sparse
  mul_m = support.mul_m_kernel_func(True)
  # no CG, and no discrete integrator, whose sleeping dofs break the Newton direction's known slope
  linesearch = linesearch_iterative_kernel_func(
    ls_iterations, cone_type, True, is_sparse, INCREMENTAL, warn_overflow, False, False, True
  )
  constraint_gradient = _update_constraint_qfrc_gradient_sparse_tiled_func(nv, CONE_SPARSE)
  cone_cholesky_sparse = _update_gradient_cone_cholesky_sparse_func(nv_pad, True, max_condim)
  h_incremental_sparse = _update_gradient_h_incremental_sparse_func()
  constraint_efc = _update_constraint_efc_func(True, False, False)
  qfrc_dense = _update_constraint_init_qfrc_constraint_dense_func(True, False)
  zero_grad_dot = _update_gradient_zero_grad_dot_func(True)
  gradient = _update_gradient_grad_func(True)
  ONE_TILE = nv <= types.H_ONE_TILE_MAX
  cholesky = _update_gradient_cholesky_func(nv_pad, True)
  cholesky_blocked = _update_gradient_cholesky_blocked_skip_unchanged_func(types.TILE_SIZE_JTDAJ_DENSE, nv_pad, nv, True)
  solve_done = _solve_done_func(warn_overflow)
  # every iteration rebuilds the Hessian when constraint state changes are not tracked
  constraint_efc_full = _update_constraint_efc_func(False, cone_rows, False)
  qfrc_dense_full = _update_constraint_init_qfrc_constraint_dense_func(False, False)
  zero_grad_dot_full = _update_gradient_zero_grad_dot_func(False)
  gradient_full = _update_gradient_grad_func(False)
  jtdaj_dense = _update_gradient_JTDAJ_dense_tiled_func(nv_pad, types.TILE_SIZE_JTDAJ_DENSE, njmax, nC, not INCREMENTAL)
  cholesky_full = _update_gradient_cholesky_func(nv_pad, False)

  @wp.kernel(
    module="unique",
    enable_backward=False,
    grid_stride=False,
    # block_dim: the occupancy query of _megakernel_capacity loads the build that is launched
    module_options={"enable_mathdx_gemm": False, "block_dim": block_dim},
    launch_bounds=(block_dim, max(1, MEGAKERNEL_THREADS_PER_SM // block_dim)),
  )
  def kernel(
    # Model:
    opt_tolerance: wp.array[float],
    opt_ls_tolerance: wp.array[float],
    opt_iterations: int,
    opt_impratio_invsqrt: wp.array[float],
    M_colind: wp.array[int],
    M_hinit_i: wp.array[int],
    h_perm: wp.array[int],
    M_mulm_rowadr: wp.array[int],
    M_mulm_entry: wp.array[wp.uint64],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    M_in: wp.array2d[float],
    qfrc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_jtdaj_adr_in: wp.array2d[int],
    efc_jtdaj_nrow_in: wp.array2d[int],
    efc_jtdaj_nblock_in: wp.array[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    dof_frictionadr_in: wp.array2d[int],
    njmax_in: int,
    nacon_in: wp.array[int],
    # In:
    ctx_inertia_scale_in: wp.array[float],
    nlisted_in: wp.array[int],
    worlds_in: wp.array[int],
    # Data out:
    solver_niter_out: wp.array[int],
    qacc_out: wp.array2d[float],
    qfrc_constraint_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    efc_Ma_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    ctx_Jaref_out: wp.array2d[float],
    ctx_search_out: wp.array2d[float],
    ctx_search_dot_out: wp.array[float],
    ctx_search_unchanged_out: wp.array[bool],
    ctx_mv_out: wp.array2d[float],
    ctx_jv_out: wp.array2d[float],
    ctx_quad_out: wp.array2d[wp.vec3],
    ctx_improvement_out: wp.array[float],
    ctx_alpha_out: wp.array[float],
    ctx_ls_exhausted_out: wp.array[bool],
    ctx_grad_out: wp.array2d[float],
    ctx_grad_dot_out: wp.array[float],
    ctx_grad_scale_out: wp.array[float],
    ctx_newton_decrement_out: wp.array[float],
    ctx_h_out: wp.array3d[float],
    ctx_hfactor_out: wp.array3d[float],
    ctx_grad3_out: wp.array3d[float],
    ctx_search3_out: wp.array3d[float],
    quad_changed_ids_out: wp.array2d[int],
    quad_changed_count_out: wp.array[int],
    state_changed_count_out: wp.array[int],
    ctx_cone_coef_out: wp.array2d[types.vec6],
    ctx_cone_weight_out: wp.array2d[float],
    ctx_cone_base_out: wp.array2d[int],
    ctx_cone_ids_out: wp.array2d[int],
    nsolving_out: wp.array[int],
    ctx_done_out: wp.array[bool],
  ):
    slot, tid = wp.tid()
    if slot >= nlisted_in[0]:
      return
    if wp.static(INCREMENTAL and not IS_SPARSE):
      stage_rows = wp.tile_zeros(shape=(wp.static(STAGE_ROWS), wp.static(STAGE_WIDTH)), dtype=float, storage="shared")
      stage_sign = wp.tile_zeros(shape=(wp.static(STAGE_ROWS),), dtype=float, storage="shared")

    for _iter in range(opt_iterations):
      # Read again in the loop: with a loop-invariant world index the compiler keeps every array's
      # row address in a register across iterations, which spills at the register bound.
      worldid = worlds_in[slot]
      # linesearch
      for dofid in range(tid, wp.static(NV), wp.block_dim()):
        if wp.static(INCREMENTAL):
          mul_m(M_mulm_rowadr, M_mulm_entry, M_in, worldid, dofid, ctx_search_out, ctx_search_unchanged_out, ctx_mv_out)
        else:
          mul_m(M_mulm_rowadr, M_mulm_entry, M_in, worldid, dofid, ctx_search_out, ctx_done_out, ctx_mv_out)
      tile_sync()
      linesearch(
        wp.static(NV),
        opt_tolerance,
        opt_ls_tolerance,
        opt_impratio_invsqrt,
        ne_in,
        nf_in,
        nefc_in,
        qfrc_smooth_in,
        contact_friction_in,
        contact_dim_in,
        contact_efc_address_in,
        efc_type_in,
        efc_id_in,
        efc_J_rownnz_in,
        efc_J_rowadr_in,
        efc_J_colind_in,
        efc_J_in,
        efc_D_in,
        efc_frictionloss_in,
        njmax_in,
        nacon_in,
        worldid,
        tid,
        ctx_inertia_scale_in,
        ctx_grad_scale_out,
        ctx_newton_decrement_out,
        ctx_search_unchanged_out,
        ctx_Jaref_out,
        ctx_search_out,
        ctx_search_dot_out,
        ctx_mv_out,
        ctx_jv_out,
        ctx_quad_out,
        ctx_done_out,
        IslandProblems(),
        PressureLinesearch(),
        qacc_out,
        efc_force_out,
        efc_state_out,
        efc_Ma_out,
        overflow_out,
        ctx_Jaref_out,
        ctx_jv_out,
        ctx_quad_out,
        ctx_improvement_out,
        ctx_alpha_out,
        ctx_ls_exhausted_out,
        ctx_Jaref_out,
      )
      tile_sync()

      # constraint states and forces, qfrc_constraint, gradient
      if wp.static(not INCREMENTAL):
        constraint_efc_full(
          opt_impratio_invsqrt,
          ne_in,
          nf_in,
          nefc_in,
          contact_friction_in,
          contact_dim_in,
          contact_efc_address_in,
          efc_type_in,
          efc_id_in,
          efc_D_in,
          efc_frictionloss_in,
          njmax_in,
          worldid,
          tid,
          wp.block_dim(),
          ctx_Jaref_out,
          ctx_ls_exhausted_out,
          ctx_done_out,
          efc_force_out,
          efc_state_out,
          quad_changed_ids_out,
          quad_changed_count_out,
          state_changed_count_out,
          ctx_cone_coef_out,
          ctx_cone_weight_out,
          ctx_cone_base_out,
        )
        tile_sync()
        for dofid in range(tid, wp.static(NV), wp.block_dim()):
          qfrc_dense_full(
            nefc_in,
            qfrc_smooth_in,
            efc_J_in,
            efc_force_out,
            efc_Ma_out,
            njmax_in,
            worldid,
            dofid,
            nefc_in,
            ctx_done_out,
            qfrc_constraint_out,
            ctx_grad_out,
          )
        if tid == 0:
          zero_grad_dot_full(
            worldid,
            nefc_in,
            ctx_alpha_out,
            ctx_done_out,
            ctx_grad_dot_out,
            ctx_newton_decrement_out,
            ctx_grad_scale_out,
            ctx_search_unchanged_out,
          )
        tile_sync()
        for dofid in range(tid, wp.static(NV), wp.block_dim()):
          gradient_full(
            qfrc_smooth_in,
            qfrc_constraint_out,
            efc_Ma_out,
            worldid,
            dofid,
            nefc_in,
            ctx_done_out,
            ctx_grad_out,
            ctx_grad_dot_out,
          )
        # h = M + J' D J
        jtdaj_dense(
          wp.static(NV),
          M_colind,
          M_colind,
          M_hinit_i,
          nefc_in,
          M_in,
          efc_state_out,
          efc_J_in,
          efc_D_in,
          efc_state_out,
          worldid,
          tid,
          ctx_done_out,
          ctx_cone_coef_out,
          ctx_cone_weight_out,
          ctx_cone_base_out,
          ctx_h_out,
        )
        tile_sync()
        cholesky_full(
          worldid, ctx_grad_out, ctx_h_out, nefc_in, ctx_done_out, ctx_search_out, ctx_search_dot_out, ctx_newton_decrement_out
        )
      elif wp.static(IS_SPARSE):
        constraint_gradient(
          opt_impratio_invsqrt,
          ne_in,
          nf_in,
          nefc_in,
          qfrc_smooth_in,
          contact_friction_in,
          contact_dim_in,
          contact_efc_address_in,
          efc_type_in,
          efc_id_in,
          efc_jtdaj_adr_in,
          efc_jtdaj_nrow_in,
          efc_jtdaj_nblock_in,
          efc_J_rownnz_in,
          efc_J_rowadr_in,
          efc_J_colind_in,
          efc_J_in,
          efc_D_in,
          efc_frictionloss_in,
          efc_Ma_out,
          dof_frictionadr_in,
          njmax_in,
          worldid,
          tid,
          ctx_Jaref_out,
          ctx_ls_exhausted_out,
          ctx_alpha_out,
          ctx_done_out,
          qfrc_constraint_out,
          efc_force_out,
          efc_state_out,
          quad_changed_ids_out,
          quad_changed_count_out,
          state_changed_count_out,
          ctx_grad_out,
          ctx_grad_dot_out,
          ctx_newton_decrement_out,
          ctx_grad_scale_out,
          ctx_search_unchanged_out,
        )
        tile_sync()
        # a group of lanes per changed row, as in the separate launch; a block has one group or more
        groups = wp.max(wp.block_dim() // wp.static(JTDAJ_THREADS_PER_GROUP), 1)
        lane_stride = wp.min(wp.block_dim(), wp.static(JTDAJ_THREADS_PER_GROUP))
        for lane in range(tid % wp.static(JTDAJ_THREADS_PER_GROUP), wp.static(JTDAJ_THREADS_PER_GROUP), lane_stride):
          h_incremental_sparse(
            h_perm,
            efc_J_rownnz_in,
            efc_J_rowadr_in,
            efc_J_colind_in,
            efc_J_in,
            efc_D_in,
            efc_state_out,
            worldid,
            tid // wp.static(JTDAJ_THREADS_PER_GROUP),
            lane,
            quad_changed_ids_out,
            quad_changed_count_out,
            groups,
            ctx_h_out,
          )
      else:
        if tid == 0:
          _zero_change_counters_fn(worldid, quad_changed_count_out, state_changed_count_out)
        tile_sync()
        constraint_efc(
          opt_impratio_invsqrt,
          ne_in,
          nf_in,
          nefc_in,
          contact_friction_in,
          contact_dim_in,
          contact_efc_address_in,
          efc_type_in,
          efc_id_in,
          efc_D_in,
          efc_frictionloss_in,
          njmax_in,
          worldid,
          tid,
          wp.block_dim(),
          ctx_Jaref_out,
          ctx_ls_exhausted_out,
          ctx_done_out,
          efc_force_out,
          efc_state_out,
          quad_changed_ids_out,
          quad_changed_count_out,
          state_changed_count_out,
          ctx_cone_coef_out,
          ctx_cone_weight_out,
          ctx_cone_base_out,
        )
        tile_sync()
        # The Hessian update of _update_gradient_h_incremental, with the changed rows going through
        # shared memory once, a few at a time.
        n_changes = quad_changed_count_out[worldid]
        for c0 in range(0, n_changes, wp.static(STAGE_ROWS)):
          for k in range(wp.static(STAGE_ROWS)):
            c = c0 + k
            # every thread makes the same tile assignments: a block deadlocks otherwise
            sgn = float(0.0)
            efcid = int(0)
            if c < n_changes:
              efcid = quad_changed_ids_out[worldid, c]
              sgn = efc_D_in[worldid, efcid]
              if efc_state_out[worldid, efcid] != types.ConstraintState.QUADRATIC.value:
                sgn = -sgn
            stage_sign[k] = sgn
            for dofid in range(tid, wp.static(STAGE_WIDTH), wp.block_dim()):
              value = float(0.0)
              if c < n_changes and dofid < wp.static(NV):
                value = efc_J_in[worldid, efcid, dofid]
              stage_rows[k, dofid] = value
          tile_sync()
          for elementid in range(tid, wp.static(NV * (NV + 1) // 2), wp.block_dim()):
            col = (int(wp.sqrt(float(1 + 8 * elementid))) - 1) // 2
            row = elementid - (col * (col + 1)) // 2
            delta = float(0.0)
            for k in range(wp.static(STAGE_ROWS)):
              delta += stage_sign[k] * stage_rows[k, row] * stage_rows[k, col]
            if delta != 0.0:
              ctx_h_out[worldid, row, col] += delta
          tile_sync()
        for dofid in range(tid, wp.static(NV), wp.block_dim()):
          qfrc_dense(
            nefc_in,
            qfrc_smooth_in,
            efc_J_in,
            efc_force_out,
            efc_Ma_out,
            njmax_in,
            worldid,
            dofid,
            state_changed_count_out,
            ctx_done_out,
            qfrc_constraint_out,
            ctx_grad_out,
          )
        if tid == 0:
          zero_grad_dot(
            worldid,
            state_changed_count_out,
            ctx_alpha_out,
            ctx_done_out,
            ctx_grad_dot_out,
            ctx_newton_decrement_out,
            ctx_grad_scale_out,
            ctx_search_unchanged_out,
          )
        tile_sync()
        for dofid in range(tid, wp.static(NV), wp.block_dim()):
          gradient(
            qfrc_smooth_in,
            qfrc_constraint_out,
            efc_Ma_out,
            worldid,
            dofid,
            state_changed_count_out,
            ctx_done_out,
            ctx_grad_out,
            ctx_grad_dot_out,
          )
      tile_sync()

      # Newton direction; without tracked state changes the rebuild above ends with it
      if wp.static(CONE_SPARSE):
        cone_cholesky_sparse(
          opt_impratio_invsqrt,
          contact_friction_in,
          contact_dim_in,
          efc_id_in,
          efc_jtdaj_adr_in,
          efc_jtdaj_nblock_in,
          efc_J_rownnz_in,
          efc_J_rowadr_in,
          efc_J_colind_in,
          efc_J_in,
          efc_D_in,
          efc_state_out,
          worldid,
          tid,
          ctx_Jaref_out,
          ctx_grad_out,
          ctx_h_out,
          state_changed_count_out,
          ctx_done_out,
          ctx_cone_ids_out,
          ctx_search_out,
          ctx_search_dot_out,
          ctx_newton_decrement_out,
        )
      elif wp.static(INCREMENTAL and ONE_TILE):
        cholesky(
          worldid,
          ctx_grad_out,
          ctx_h_out,
          state_changed_count_out,
          ctx_done_out,
          ctx_search_out,
          ctx_search_dot_out,
          ctx_newton_decrement_out,
        )
      elif wp.static(INCREMENTAL):
        cholesky_blocked(
          worldid,
          ctx_done_out,
          ctx_grad3_out,
          ctx_h_out,
          quad_changed_count_out,
          state_changed_count_out,
          ctx_hfactor_out,
          ctx_search3_out,
          ctx_search_dot_out,
          ctx_newton_decrement_out,
        )
      tile_sync()

      if tid == 0:
        solve_done(
          opt_tolerance,
          opt_iterations,
          worldid,
          ctx_inertia_scale_in,
          ctx_grad_dot_out,
          ctx_newton_decrement_out,
          ctx_improvement_out,
          ctx_alpha_out,
          ctx_done_out,
          solver_niter_out,
          overflow_out,
          nsolving_out,
          ctx_done_out,
        )
      tile_sync()
      if ctx_done_out[worldid]:
        break

  return kernel


@wp.func_native(
  snippet="""
#if defined(__CUDA_ARCH__)
return __shfl_sync(0xffffffff, v, src);
#else
return v;
#endif
"""
)
def _warp_shuffle(v: float, src: int) -> float: ...


# A copy from a global array to a shared tile that runs while the thread goes on (cp.async, a
# plain copy before sm_80). BYTES, CACHE and TYPE are filled in per element size.
_COPY_ASYNC_SNIPPET = """
#if defined(__CUDA_ARCH__) && __CUDA_ARCH__ >= 800
unsigned s = (unsigned)__cvta_generic_to_shared(&t.data(wp::tile_coord(i)));
asm volatile("cp.async.CACHE.shared.global [%0], [%1], BYTES;\\n" :: "r"(s), "l"(wp::address(a, w, r, k)) : "memory");
#else
*reinterpret_cast<TYPE*>(&t.data(wp::tile_coord(i))) = *reinterpret_cast<const TYPE*>(wp::address(a, w, r, k));
#endif
"""


# The copies a thread started since its last commit are one group; a wait returns when the
# thread's groups have arrived.
@wp.func_native(
  snippet="""
#if defined(__CUDA_ARCH__) && __CUDA_ARCH__ >= 800
asm volatile("cp.async.commit_group;\\n" ::: "memory");
#endif
"""
)
def _copies_commit(): ...


@wp.func_native(
  snippet="""
#if defined(__CUDA_ARCH__) && __CUDA_ARCH__ >= 800
asm volatile("cp.async.wait_group 0;\\n" ::: "memory");
#endif
"""
)
def _copies_wait(): ...


# The on-chip tier of the megakernel: worlds of at most a Hessian tile of dofs. A block solves a
# world from the warmstart to the result, with thread t owning dof t: its entries of the vectors
# and its rows of M and of the Hessian's factor stay in registers, and the Jacobian rows and the
# row values in shared memory. Rows past the shared budget stay in global memory and pass
# through a few shared rows when they are needed.
# Shared memory of a one-warp block [bytes]; a two-warp block gets one and a half times that. It
# sets the rows held on-chip and, with the registers, the blocks per SM.
_ONCHIP_SHARED_BYTES = 8192
# Share of it for the values of rows, the rest holds Jacobian rows. With elliptic cones a row
# has more values, and a contact's rows read each other's.
_ONCHIP_VALUE_SHARE = 0.25
_ONCHIP_VALUE_SHARE_ELLIPTIC = 0.5
# The tier takes a model whose row capacity is at most this many times the rows whose values
# it holds: with many more rows than that, most of a world's rows are read from global memory
# in every phase and the megakernel's wide first rounds are faster.
_ONCHIP_ROW_FACTOR = 4
# Dofs up to which the kernel fits 128 registers per thread with pyramidal cones, measured:
# about 108 beside the thread's rows of M and of the factor. It is then bound to that, for 16
# blocks per SM; for more dofs, and with elliptic cones, a bound would spill.
_ONCHIP_BOUND_MAX_DOFS = 10
# Rows past the shared budget pass through shared memory in groups of this many, in two buffers
# in turn: a group is requested while the group before it is used.
_ONCHIP_STAGE_ROWS = 4
_ONCHIP_STAGE_BUFFERS = 2


def _megakernel_onchip(m: types.Model, d: types.Data) -> bool:
  """Whether the megakernel of a model is the on-chip tier."""
  if not d.qacc.device.is_cuda or m.nv > types.H_ONE_TILE_MAX:
    return False
  # elliptic cones: one warp and a dense Jacobian (measured: a block of two warps does not beat
  # the megakernel there; sparse elliptic models keep the megakernel's incremental Hessian)
  if m.opt.cone == types.ConeType.ELLIPTIC and (m.is_sparse or m.nv > 32):
    return False
  # the tier copies a dense Jacobian row 16 bytes at a time, which must be aligned
  J = d.efc.J
  if not m.is_sparse and (J.ptr % 16 != 0 or J.strides[1] % 16 != 0 or J.strides[2] != 4):
    return False
  return d.njmax <= _ONCHIP_ROW_FACTOR * _onchip_rows(m, d)[1]


def _onchip_block_dim(nv: int) -> int:
  """Threads of a block of the on-chip tier: a thread per dof, in whole warps."""
  return 32 if nv <= 32 else 64


def _onchip_rows(m: types.Model, d: types.Data) -> tuple[int, int]:
  """Constraint rows of a world whose Jacobian rows, and whose values, the tier holds on-chip.

  A row's values (Jaref, J v, D, force, state; with elliptic cones also its contact, friction
  and linesearch terms) are read in every phase, its Jacobian row in two passes of an
  iteration: the values of more rows are held.
  """
  tsp = m.nv_pad
  budget = _ONCHIP_SHARED_BYTES * (1 + _onchip_block_dim(m.nv) // 32) // 2
  njmax = (d.njmax + 3) // 4 * 4
  elliptic = m.opt.cone == types.ConeType.ELLIPTIC
  value_bytes = 44 if elliptic else 24
  share = _ONCHIP_VALUE_SHARE_ELLIPTIC if elliptic else _ONCHIP_VALUE_SHARE
  nvalue = min(njmax, int(share * budget) // value_bytes // 4 * 4)
  fixed = 4 * ((_ONCHIP_STAGE_BUFFERS * _ONCHIP_STAGE_ROWS + 1) * tsp + 4)
  rows = min(njmax, (budget - fixed - value_bytes * nvalue) // (4 * tsp) // 4 * 4)
  if rows > nvalue:
    # the values of the rows past nvalue take their share of the budget too
    rows = min(njmax, (budget - fixed) // (4 * tsp + value_bytes) // 4 * 4)
  # M's rows pass through the Jacobian's area on their way into registers
  rows = max(rows, tsp)
  return rows, max(nvalue, rows)


@cache_kernel
def _solve_megakernel_onchip(
  nv: int,
  nv_pad: int,
  nr_shared: int,
  nr_values: int,
  is_sparse: bool,
  elliptic: bool,
  ls_iterations: int,
  warn_overflow: int,
  warmstart: bool,
  run_qacc_smooth: bool,
):
  """The Newton solve of a world in one block, with its state on-chip."""
  TS = nv
  TSP = nv_pad
  TSP4 = TSP // 4
  BLOCK = _onchip_block_dim(nv)
  ONE_WARP = BLOCK == 32
  # threads that must fit an SM, which bounds the kernel's registers; 0: no bound
  threads_per_sm = 0
  # (not elliptic: its kernel spills at that bound on compilers for older architectures)
  if nv <= _ONCHIP_BOUND_MAX_DOFS and not elliptic:
    threads_per_sm = 512
  elif nv > 32:
    # two warps: 5 blocks per SM (unbounded, the compiler takes registers that leave room for 4)
    threads_per_sm = 320
  NR = nr_shared  # rows whose Jacobian row is held in shared memory
  NRV = nr_values  # rows whose values are, NR or more
  IS_SPARSE = is_sparse
  ELLIPTIC = elliptic
  LS_ITERATIONS = ls_iterations
  WARMSTART = warmstart
  RUN_QACC_SMOOTH = run_qacc_smooth
  STAGE = _ONCHIP_STAGE_ROWS
  NBUF = _ONCHIP_STAGE_BUFFERS
  # shared floats: Jacobian rows (zero padded to TSP), rows passing through, a dof vector, a
  # value one thread shows the others, then values per row
  SJ = 0
  STG = SJ + NR * TSP
  VEC = STG + NBUF * STAGE * TSP
  SHOW = VEC + TSP
  JAREF = SHOW + 4
  JV = JAREF + NRV
  DROW = JV + NRV
  DACT = DROW + NRV  # D of the rows in the Hessian, 0 for the others
  FORCE = DACT + NRV
  # elliptic cones: the friction coefficient of a contact's row (its first row: mu), and the
  # three terms per row that the linesearch keeps at a contact's first three rows
  FR = FORCE + NRV
  QUAD = FR + (NRV if ELLIPTIC else 0)
  NF = QUAD + (3 * NRV if ELLIPTIC else 0)
  # shared ints: the state of a row; elliptic cones: its contact as first row | rows << 16, -1
  # for a row of none
  INFO = NRV
  NI = NRV * (2 if ELLIPTIC else 1)
  QUADRATIC = int(types.ConstraintState.QUADRATIC.value)
  CONE = int(types.ConstraintState.CONE.value)
  CONTACT_ELLIPTIC = int(types.ConstraintType.CONTACT_ELLIPTIC.value)

  vects = wp.types.vector(length=TS, dtype=float)
  # entries of M's row that a thread loads together, so their latencies overlap
  MB = min(TS, 16)
  vecm = wp.types.vector(length=MB, dtype=float)
  vecmi = wp.types.vector(length=MB, dtype=int)
  NRQ = -(-NRV // BLOCK)
  vec8i = wp.types.vector(length=8, dtype=int)
  vecsi = wp.types.vector(length=STAGE, dtype=int)
  vecq = wp.types.vector(length=NRQ, dtype=float)
  TF = wp.tile(dtype=float, shape=(NF,))
  TI = wp.tile(dtype=int, shape=(NI,))

  # Writes without the block barrier of a tile assignment, and float4 accesses. These and the
  # copies below reach into Warp's tile and array C++ types (data, tile_coord, address), as of
  # Warp 1.15 to 1.21; a shared tile starts on a 16-byte boundary there (tile_alignment).
  @wp.func_native(snippet="t.data(wp::tile_coord(i)) = v;")
  def fset(t: TF, i: int, v: float): ...

  # i must be a multiple of 4
  @wp.func_native(
    snippet="const float4 v = *reinterpret_cast<const float4*>(&t.data(wp::tile_coord(i))); return wp::vec4(v.x, v.y, v.z, v.w);"
  )
  def fget4(t: TF, i: int) -> wp.vec4: ...

  # i must be a multiple of 4
  @wp.func_native(snippet="*reinterpret_cast<float4*>(&t.data(wp::tile_coord(i))) = make_float4(v[0], v[1], v[2], v[3]);")
  def fset4(t: TF, i: int, v: wp.vec4): ...

  # Copies from the Jacobian to shared memory that run while the thread goes on (plain copies
  # before sm_80): four floats of a dense row (i and k multiples of 4), or one entry.
  @wp.func_native(snippet=_COPY_ASYNC_SNIPPET.replace("BYTES", "16").replace("CACHE", "cg").replace("TYPE", "float4"))
  def copy4_async(t: TF, i: int, a: wp.array3d[float], w: int, r: int, k: int): ...

  @wp.func_native(snippet=_COPY_ASYNC_SNIPPET.replace("BYTES", "4").replace("CACHE", "ca").replace("TYPE", "float"))
  def copy_async(t: TF, i: int, a: wp.array3d[float], w: int, r: int, k: int): ...

  @wp.func_native(snippet="t.data(wp::tile_coord(i)) = v;")
  def iset(t: TI, i: int, v: int): ...

  # Within one warp by a shuffle; across two warps through shared memory behind a block
  # barrier, in two slots in turn, so a warp that is ahead does not overwrite what the other
  # still reads.
  @wp.func
  def broadcast(sf: TF, tid: int, step: int, owner: int, value: float) -> float:
    """The value of thread `owner`, for every thread."""
    if wp.static(ONE_WARP):
      return _warp_shuffle(value, owner)
    if tid == owner:
      fset(sf, SHOW + step % 2, value)
    tile_sync()
    return wp.tile_extract(sf, SHOW + step % 2)

  # a value of row r: in shared memory at base + r for the rows whose values are held there
  @wp.func
  def row_get(sf: TF, base: int, fallback: wp.array2d[float], worldid: int, r: int) -> float:
    if r < wp.static(NRV):
      return wp.tile_extract(sf, base + r)
    return fallback[worldid, r]

  @wp.func
  def row_set(
    # In:
    sf: TF,
    base: int,
    worldid: int,
    r: int,
    v: float,
    # Out:
    fallback_out: wp.array2d[float],
  ):
    if r < wp.static(NRV):
      fset(sf, base + r, v)
    else:
      fallback_out[worldid, r] = v

  # ---- elliptic cones: a contact's rows follow each other, and each reads the others
  @wp.func
  def contact_global(
    # Data in:
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    nacon_in: wp.array[int],
    # In:
    worldid: int,
    r: int,
  ) -> int:
    """The contact of a row as first row | rows << 16, or -1."""
    if efc_type_in[worldid, r] == CONTACT_ELLIPTIC:
      conid = efc_id_in[worldid, r]
      if conid >= 0 and conid < wp.min(nacon_in[0], contact_dim_in.shape[0]):
        return contact_efc_address_in[conid, 0] | (contact_dim_in[conid] << 16)
    return -1

  @wp.func
  def friction_global(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    efc_id_in: wp.array2d[int],
    # In:
    worldid: int,
    r: int,
    r0: int,
  ) -> float:
    """Friction coefficient of row r of the contact that starts at row r0: mu for the first."""
    friction = contact_friction_in[efc_id_in[worldid, r]]
    if r == r0:
      return friction[0] * opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
    return friction[r - r0 - 1]

  @wp.func
  def contact_get(
    # Data in:
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    nacon_in: wp.array[int],
    # In:
    si: TI,
    worldid: int,
    r: int,
  ) -> int:
    if r < wp.static(NRV):
      return wp.tile_extract(si, INFO + r)
    return contact_global(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, worldid, r)

  @wp.func
  def friction_get(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    efc_id_in: wp.array2d[int],
    # In:
    sf: TF,
    worldid: int,
    r: int,
    r0: int,
  ) -> float:
    if r < wp.static(NRV):
      return wp.tile_extract(sf, FR + r)
    return friction_global(opt_impratio_invsqrt, contact_friction_in, efc_id_in, worldid, r, r0)

  @wp.func
  def quad_get(sf: TF, ctx_quad: wp.array2d[wp.vec3], worldid: int, r: int) -> wp.vec3:
    if r < wp.static(NRV):
      return wp.vec3(
        wp.tile_extract(sf, QUAD + 3 * r), wp.tile_extract(sf, QUAD + 3 * r + 1), wp.tile_extract(sf, QUAD + 3 * r + 2)
      )
    return ctx_quad[worldid, r]

  @wp.func
  def quad_set(
    # In:
    sf: TF,
    worldid: int,
    r: int,
    v: wp.vec3,
    # Out:
    ctx_quad_out: wp.array2d[wp.vec3],
  ):
    if r < wp.static(NRV):
      fset(sf, QUAD + 3 * r, v[0])
      fset(sf, QUAD + 3 * r + 1, v[1])
      fset(sf, QUAD + 3 * r + 2, v[2])
    else:
      ctx_quad_out[worldid, r] = v

  # (a function: read in place, the kernel spills more when compiled for sm_90 and older)
  @wp.func
  def state_get(
    # Data in:
    efc_state_in: wp.array2d[int],
    # In:
    si: TI,
    worldid: int,
    r: int,
  ) -> int:
    if r < wp.static(NRV):
      return wp.tile_extract(si, r)
    return efc_state_in[worldid, r]

  # The Jacobian is read here and in row_dot_global only: everything else takes its rows from
  # shared memory, where they are dense.
  @wp.func
  def zero_rows(sf: TF, tid: int, dst: int, nrow: int):
    for e in range(tid, nrow * wp.static(TSP4), wp.static(BLOCK)):
      fset4(sf, dst + 4 * e, wp.vec4(0.0))

  @wp.func
  def request_rows(
    # Data in:
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # In:
    sf: TF,
    tid: int,
    worldid: int,
    row0: int,
    nrow: int,
    row_end: int,
    dst: int,
  ):
    """Starts the copies of Jacobian rows [row0, row0 + nrow) to shared memory at dst.

    Rows from row_end on are zero. Sparse rows scatter into dst, which the threads must have
    zeroed a barrier earlier. The rows are there after the copies are waited for and a barrier.
    """
    if wp.static(IS_SPARSE):
      # a thread takes rows, and loads their columns eight at a time
      for q in range(tid, nrow, wp.static(BLOCK)):
        r = row0 + q
        if r < row_end:
          rowadr = efc_J_rowadr_in[worldid, r]
          rownnz = efc_J_rownnz_in[worldid, r]
          for k0 in range(0, rownnz, 8):
            cols = vec8i(0)
            for u in range(8):
              if k0 + u < rownnz:
                cols[u] = efc_J_colind_in[worldid, 0, rowadr + k0 + u]
            for u in range(8):
              if k0 + u < rownnz:
                copy_async(sf, dst + q * wp.static(TSP) + cols[u], efc_J_in, worldid, 0, rowadr + k0 + u)
    else:
      for e in range(tid, nrow * wp.static(TSP4), wp.static(BLOCK)):
        q = e // wp.static(TSP4)
        c4 = e - q * wp.static(TSP4)
        if row0 + q < row_end:
          copy4_async(sf, dst + 4 * e, efc_J_in, worldid, row0 + q, 4 * c4)
        else:
          fset4(sf, dst + 4 * e, wp.vec4(0.0))

  @wp.func
  def request_stage(
    # Data in:
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # In:
    sf: TF,
    tid: int,
    worldid: int,
    stage: int,
    row_end: int,
  ):
    """Starts the copies of a group of rows that passes through shared memory to its buffer."""
    row0 = wp.static(NR) + wp.static(STAGE) * stage
    dst = STG + (stage % wp.static(NBUF)) * wp.static(STAGE * TSP)
    if wp.static(IS_SPARSE):
      # a row has a nonzero per dof at most, so a thread has one entry of each row at most, and
      # the loads for the rows of the group are in flight together
      nnz = vecsi(0)
      adr = vecsi(0)
      col = vecsi(-1)
      for c in range(wp.static(STAGE)):
        if row0 + c < row_end:
          nnz[c] = efc_J_rownnz_in[worldid, row0 + c]
          adr[c] = efc_J_rowadr_in[worldid, row0 + c] + tid
      for c in range(wp.static(STAGE)):
        if tid < nnz[c]:
          col[c] = efc_J_colind_in[worldid, 0, adr[c]]
      for c in range(wp.static(STAGE)):
        if col[c] >= 0:
          copy_async(sf, dst + c * wp.static(TSP) + col[c], efc_J_in, worldid, 0, adr[c])
    else:
      request_rows(
        efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, tid, worldid, row0, wp.static(STAGE), row_end, dst
      )

  @wp.func
  def row_dot_global(
    # Data in:
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # In:
    sf: TF,
    worldid: int,
    r: int,
  ) -> float:
    """Jacobian row r times VEC, for a row that is not held in shared memory."""
    acc = float(0.0)
    if wp.static(IS_SPARSE):
      rowadr = efc_J_rowadr_in[worldid, r]
      for k in range(efc_J_rownnz_in[worldid, r]):
        acc += efc_J_in[worldid, 0, rowadr + k] * wp.tile_extract(sf, VEC + efc_J_colind_in[worldid, 0, rowadr + k])
    else:
      # (VEC is zero past the dofs, whatever the row holds there)
      for j4 in range(TSP4):
        row4 = wp.vec4(
          efc_J_in[worldid, r, 4 * j4],
          efc_J_in[worldid, r, 4 * j4 + 1],
          efc_J_in[worldid, r, 4 * j4 + 2],
          efc_J_in[worldid, r, 4 * j4 + 3],
        )
        acc += wp.dot(row4, fget4(sf, VEC + 4 * j4))
    return acc

  @wp.func
  def row_dot(sf: TF, row: int) -> float:
    """The row at shared offset `row` times VEC."""
    acc = float(0.0)
    for j4 in range(TSP4):
      acc += wp.dot(fget4(sf, row + 4 * j4), fget4(sf, VEC + 4 * j4))
    return acc

  @wp.func
  def mul_m(sf: TF, m0: vects) -> float:
    """The thread's row of M times VEC."""
    acc = float(0.0)
    for j4 in range(TSP4):
      v4 = fget4(sf, VEC + 4 * j4)
      for c in range(4):
        if 4 * j4 + c < TS:
          acc += m0[4 * j4 + c] * v4[c]
    return acc

  module_options = {"enable_mathdx_gemm": False, "block_dim": BLOCK, "max_unroll": max(64, TS)}
  bounds = {}
  if threads_per_sm:
    bounds["launch_bounds"] = (BLOCK, max(1, threads_per_sm // BLOCK))

  @wp.kernel(module="unique", enable_backward=False, grid_stride=False, module_options=module_options, **bounds)
  def kernel(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_ls_tolerance: wp.array[float],
    opt_iterations: int,
    opt_impratio_invsqrt: wp.array[float],
    M_mulm_rowadr: wp.array[int],
    M_mulm_entry: wp.array[wp.uint64],
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    qacc_warmstart_in: wp.array2d[float],
    M_in: wp.array2d[float],
    qfrc_smooth_in: wp.array2d[float],
    qacc_smooth_in: wp.array2d[float],
    contact_friction_in: wp.array[types.vec5],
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
    njmax_in: int,
    nacon_in: wp.array[int],
    # Data out:
    solver_niter_out: wp.array[int],
    qacc_out: wp.array2d[float],
    qfrc_constraint_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    efc_Ma_out: wp.array2d[float],
    overflow_out: wp.array[int],
    # Out:
    ctx_Jaref_out: wp.array2d[float],
    ctx_jv_out: wp.array2d[float],
    ctx_quad_out: wp.array2d[wp.vec3],
  ):
    worldid, tid = wp.tid()
    sf = wp.tile_zeros(shape=(wp.static(NF),), dtype=float, storage="shared")
    si = wp.tile_zeros(shape=(wp.static(NI),), dtype=int, storage="shared")

    nefc = wp.min(njmax_in, nefc_in[worldid])
    ne = wp.min(nefc, ne_in[worldid])
    nf = nf_in[worldid]
    nr = wp.min(nefc, wp.static(NR))
    nr4 = (nr + 3) // 4
    nrv = wp.min(nefc, wp.static(NRV))
    own = tid < wp.static(TS)

    # ---- start-up: D and aref of the thread's rows, its dof (see _solve_init_dof for the
    # start), and its row of M, which goes through the Jacobian's area to its columns
    row_d = vecq(0.0)
    row_aref = vecq(0.0)
    for q in range(wp.static(NRQ)):
      r = tid + wp.static(BLOCK) * q
      if r < nrv:
        row_d[q] = efc_D_in[worldid, r]
        row_aref[q] = efc_aref_in[worldid, r]
        if wp.static(ELLIPTIC):
          info = contact_global(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, worldid, r)
          iset(si, INFO + r, info)
          if info >= 0:
            r0 = info & 0xFFFF
            fset(sf, FR + r, friction_global(opt_impratio_invsqrt, contact_friction_in, efc_id_in, worldid, r, r0))
    qacc = float(0.0)
    qsm = float(0.0)
    m0 = vects(0.0)
    diag = float(0.0)
    if own:
      if wp.static(not RUN_QACC_SMOOTH):
        qacc = qacc_warmstart_in[worldid, tid]
      elif wp.static(WARMSTART):
        if nefc > 0:
          qacc = qacc_warmstart_in[worldid, tid]
        else:
          qacc = qacc_smooth_in[worldid, tid]
      else:
        qacc = qacc_smooth_in[worldid, tid]
      qsm = qfrc_smooth_in[worldid, tid]
      m_end = M_mulm_rowadr[tid + 1]
      for k0 in range(M_mulm_rowadr[tid], m_end, wp.static(MB)):
        cols = vecmi(0)
        vals = vecm(0.0)
        for u in range(wp.static(MB)):
          if k0 + u < m_end:
            col, madr = support.mul_m_indices(M_mulm_entry[k0 + u])
            cols[u] = col
            vals[u] = M_in[worldid, madr]
        for u in range(wp.static(MB)):
          if k0 + u < m_end:
            fset(sf, SJ + tid * wp.static(TSP) + cols[u], vals[u])
      for j in range(wp.static(TS)):
        m0[j] = wp.tile_extract(sf, SJ + tid * wp.static(TSP) + j)
      diag = wp.tile_extract(sf, SJ + tid * wp.static(TSP) + tid)
    if tid < wp.static(TSP):
      fset(sf, VEC + tid, qacc)
    scale = 1.0 / wp.max(types.MJ_MINVAL, wp.tile_reduce(wp.add, wp.tile(diag))[0])
    tile_sync()
    ma = mul_m(sf, m0)

    if wp.static(RUN_QACC_SMOOTH):
      if nefc == 0:
        # no rows: qacc_smooth is the solution
        if own:
          qacc_out[worldid, tid] = qacc
          qfrc_constraint_out[worldid, tid] = 0.0
          efc_Ma_out[worldid, tid] = ma
        if tid == 0:
          solver_niter_out[worldid] = 0
        return

    tolerance = opt_tolerance[worldid % opt_tolerance.shape[0]]
    ls_tolerance = opt_ls_tolerance[worldid % opt_ls_tolerance.shape[0]]

    # ---- Jacobian rows held in shared memory (zero padded to whole groups of four rows), Jaref
    if wp.static(IS_SPARSE):
      zero_rows(sf, tid, SJ, 4 * nr4)
      tile_sync()
    request_rows(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, tid, worldid, 0, 4 * nr4, nr, SJ)
    for q in range(wp.static(NRQ)):
      r = tid + wp.static(BLOCK) * q
      if r < nrv:
        fset(sf, DROW + r, row_d[q])
    _copies_commit()
    _copies_wait()
    tile_sync()
    for q in range(wp.static(NRQ)):
      r = tid + wp.static(BLOCK) * q
      if r < nrv:
        dot = float(0.0)
        if r < nr:
          dot = row_dot(sf, SJ + r * wp.static(TSP))
        else:
          dot = row_dot_global(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, worldid, r)
        fset(sf, JAREF + r, dot - row_aref[q])
    # (a row keeps its thread, r modulo the block, whether it is held in shared memory or not)
    r_start = tid + ((wp.static(NRV + BLOCK - 1) - tid) // wp.static(BLOCK)) * wp.static(BLOCK)
    for r in range(r_start, nefc, wp.static(BLOCK)):
      ctx_Jaref_out[worldid, r] = (
        row_dot_global(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, worldid, r) - efc_aref_in[worldid, r]
      )

    mv = float(0.0)
    search = float(0.0)
    grad = float(0.0)
    grad_dot = float(0.0)
    grad_scale = float(1.0)
    search_dot = float(0.0)
    newton_decrement = float(0.0)
    alpha = float(0.0)
    improvement = float(0.0)
    ls_exhausted = int(0)
    first = int(1)
    niter = int(0)
    overflow = int(0)

    # A round: row states at the current point, gradient, Newton direction, then the linesearch
    # along it. The solver's iteration (see _solver_iteration) starts at the linesearch, so its
    # count and convergence test sit between the direction and the linesearch.
    for _round in range(opt_iterations + 1):
      # ---- row states and forces from Jaref (see _update_constraint_efc_func)
      changed = int(0)
      if tid == 0 and (first != 0 or ls_exhausted != 0):
        changed = 1
      if wp.static(ELLIPTIC):
        # a row of a contact reads the Jaref that the other rows' threads stepped
        tile_sync()
      for r in range(tid, nefc, wp.static(BLOCK)):
        D = row_get(sf, DROW, efc_D_in, worldid, r)
        is_equality = r < ne
        is_friction = (not is_equality) and (r < ne + nf)
        frictionloss = float(0.0)
        if is_friction:
          frictionloss = efc_frictionloss_in[worldid, r]
        r0 = int(-1)  # the first row of the row's elliptic contact
        jaref0 = float(0.0)
        D0 = float(0.0)
        mu = float(0.0)
        ufrictionj = float(0.0)
        TT = float(0.0)
        if wp.static(ELLIPTIC):
          info = contact_get(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, si, worldid, r)
          if info >= 0:
            r0 = info & 0xFFFF
            jaref0 = row_get(sf, JAREF, ctx_Jaref_out, worldid, r0)
            D0 = row_get(sf, DROW, efc_D_in, worldid, r0)
            mu = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, r0, r0)
            for j in range(1, info >> 16):
              frictionj = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, r0 + j, r0)
              uj = row_get(sf, JAREF, ctx_Jaref_out, worldid, r0 + j) * frictionj
              TT += uj * uj
              if r == r0 + j:
                ufrictionj = uj * frictionj
        res = _eval_constraint(
          is_equality,
          is_friction,
          r0 >= 0,
          row_get(sf, JAREF, ctx_Jaref_out, worldid, r),
          D,
          frictionloss,
          r,
          r0,
          jaref0,
          D0,
          mu,
          ufrictionj,
          TT,
        )
        new_state = int(res[1])
        old_state = int(0)
        if r < wp.static(NRV):
          old_state = wp.tile_extract(si, r)
          iset(si, r, new_state)
          fset(sf, FORCE + r, res[0])
          fset(sf, DACT + r, wp.where(new_state == QUADRATIC, D, 0.0))
        else:
          old_state = efc_state_out[worldid, r]
          efc_state_out[worldid, r] = new_state
          efc_force_out[worldid, r] = res[0]
        if old_state != new_state:
          changed += 1
        if wp.static(ELLIPTIC):
          # the curvature of a cone's middle zone changes with every step; the other zones are
          # convex, so a contact that stays in one of them keeps its quadratic along the step
          if new_state == CONE:
            changed += 1
      nchanged = wp.tile_reduce(wp.add, wp.tile(changed))[0]
      tile_sync()

      search_unchanged = nchanged == 0
      if search_unchanged:
        grad_scale, grad_dot, newton_decrement = _rescale_unchanged_search(grad_scale, alpha, grad_dot, newton_decrement)
      else:
        # ---- qfrc_constraint = J' force, and H = M + J' D J. A state change that leaves H as
        # it was (a friction row between its linear states, an exhausted linesearch) is rare, so
        # the factor is not kept for it: it would hold registers through the linesearch.
        qfrc4 = wp.vec4(0.0)
        hm = m0  # the thread's row of H, then of its factor
        # Rows in groups of four: those held in shared memory, then the others passing through
        # it. The first of those is requested now and arrives while the rows held there are used;
        # each later one is requested when the group before it is about to be used.
        nstage = (nefc - nr + wp.static(STAGE - 1)) // wp.static(STAGE)
        if nstage > 0:
          if wp.static(IS_SPARSE):
            zero_rows(sf, tid, STG, wp.static(STAGE))
            tile_sync()
          request_stage(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, tid, worldid, 0, nefc)
          _copies_commit()
        ngroup = nr4 + nstage
        if wp.static(ELLIPTIC):
          # Groups of virtual rows follow: a contact in the middle zone of its cone adds a row per
          # row to the Hessian, a combination of its rows (see _cone_virtual_row). They are built
          # in the buffers, where a contact's rows that are not held in shared memory pass first.
          ngroup += nefc  # (a bound: the loop ends with the last contact)
          rc = int(ne + nf)
          cone_more = int(0)
          cone_w = wp.vec4(0.0)
        for g in range(ngroup):
          rows = SJ + 4 * g * wp.static(TSP)
          force4 = wp.vec4(0.0)
          dact4 = wp.vec4(0.0)
          if g < nr4:
            force4 = fget4(sf, FORCE + 4 * g)
            dact4 = fget4(sf, DACT + 4 * g)
          elif wp.static(not ELLIPTIC) or g < nr4 + nstage:
            stage = g - nr4
            r0 = wp.static(NR) + wp.static(STAGE) * stage
            if wp.static(IS_SPARSE):
              if stage + 1 < nstage:
                zero_rows(sf, tid, STG + ((stage + 1) % wp.static(NBUF)) * wp.static(STAGE * TSP), wp.static(STAGE))
            _copies_wait()
            tile_sync()
            if stage + 1 < nstage:
              request_stage(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, tid, worldid, stage + 1, nefc)
              _copies_commit()
            rows = STG + (stage % wp.static(NBUF)) * wp.static(STAGE * TSP)
            if r0 < wp.static(NRV):
              force4 = fget4(sf, FORCE + r0)
              dact4 = fget4(sf, DACT + r0)
            else:
              for c in range(wp.static(STAGE)):
                if r0 + c < nefc:
                  force4[c] = efc_force_out[worldid, r0 + c]
                  if efc_state_out[worldid, r0 + c] == QUADRATIC:
                    dact4[c] = efc_D_in[worldid, r0 + c]
          elif wp.static(ELLIPTIC):
            if cone_more != 0:
              # the fifth and sixth virtual row of the contact before
              rows = STG + wp.static(STAGE * TSP)
              dact4 = cone_w
              cone_more = 0
            else:
              dim = int(1)
              found = int(0)
              while rc < nefc and found == 0:
                info = contact_get(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, si, worldid, rc)
                dim = 1
                if info >= 0:
                  dim = info >> 16
                  if state_get(efc_state_out, si, worldid, rc) == CONE:
                    found = 1
                if found == 0:
                  rc += dim
              if found == 0:
                break
              cone_mu = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, rc, rc)
              cone_D0 = row_get(sf, DROW, efc_D_in, worldid, rc)
              cone_jaref0 = row_get(sf, JAREF, ctx_Jaref_out, worldid, rc)
              cone_u = types.vec6(0.0)
              cone_friction = types.vec5(0.0)
              cone_tt = float(0.0)
              for j in range(1, dim):
                frictionj = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, rc + j, rc)
                uj = row_get(sf, JAREF, ctx_Jaref_out, worldid, rc + j) * frictionj
                cone_friction[j - 1] = frictionj
                cone_u[j] = uj
                cone_tt += uj * uj
              base = SJ + rc * wp.static(TSP)
              if rc + dim > wp.static(NR):
                # (elliptic models on the tier have a dense Jacobian)
                request_rows(
                  efc_J_rownnz_in,
                  efc_J_rowadr_in,
                  efc_J_colind_in,
                  efc_J_in,
                  sf,
                  tid,
                  worldid,
                  rc,
                  wp.static(NBUF * STAGE),
                  rc + dim,
                  STG,
                )
                _copies_commit()
                _copies_wait()
                tile_sync()
                base = STG
              # a thread combines its column of the contact's rows, in place if they are there
              cone_jcol = types.vec6(0.0)
              if tid < wp.static(TSP):
                for j in range(dim):
                  cone_jcol[j] = wp.tile_extract(sf, base + j * wp.static(TSP) + tid)
              weights = types.vec6(0.0)
              for k in range(dim):
                coef, weight = _cone_virtual_row(k, dim, cone_mu, cone_D0, cone_jaref0, cone_u, cone_tt, cone_friction)
                weights[k] = weight
                if tid < wp.static(TSP):
                  v = float(0.0)
                  for j in range(dim):
                    v += coef[j] * cone_jcol[j]
                  fset(sf, STG + k * wp.static(TSP) + tid, v)
              if tid < wp.static(TSP):
                for k in range(dim, wp.static(NBUF * STAGE)):
                  fset(sf, STG + k * wp.static(TSP) + tid, 0.0)
              tile_sync()
              rows = STG
              dact4 = wp.vec4(weights[0], weights[1], weights[2], weights[3])
              cone_w = wp.vec4(weights[4], weights[5], 0.0, 0.0)
              cone_more = wp.where(dim > 4, 1, 0)
              rc += dim
          if own:
            jcol = wp.vec4(
              wp.tile_extract(sf, rows + tid),
              wp.tile_extract(sf, rows + wp.static(TSP) + tid),
              wp.tile_extract(sf, rows + wp.static(2 * TSP) + tid),
              wp.tile_extract(sf, rows + wp.static(3 * TSP) + tid),
            )
            qfrc4 += wp.cw_mul(jcol, force4)
            if wp.length_sq(dact4) != 0.0:
              for c4 in range(4):
                rb = rows + c4 * wp.static(TSP)
                a = dact4[c4] * wp.tile_extract(sf, rb + tid)
                for j4 in range(wp.static(TSP4)):
                  v4 = fget4(sf, rb + 4 * j4)
                  for c in range(4):
                    if 4 * j4 + c < wp.static(TS):
                      hm[4 * j4 + c] += a * v4[c]
          if g >= nr4:
            # the buffer of this group is the one that the next request but one fills
            tile_sync()
        grad = ma - qsm - (qfrc4[0] + qfrc4[1] + qfrc4[2] + qfrc4[3])
        grad_dot = wp.tile_reduce(wp.add, wp.tile(grad * grad))[0]
        grad_scale = 1.0

        # ---- H = L D L' by right-looking elimination of thread-owned rows, with the forward
        # substitution of the gradient in the same pass. A row rotates by one register per step,
        # so step k has column k + s in slot s and every step is the same code. Unrolled, the
        # steps are a third of the kernel and stall instruction fetch where the worlds on an SM
        # are at different steps, so the bound is a kernel argument, which Warp does not unroll.
        # A thread shows its entry of column k at the slot the others read it in, or zero once
        # its row is final, which leaves that row as it is. Thread t ends with its row back in
        # place: row t of D L' right of the diagonal.
        rhs = grad
        y = float(0.0)
        dinv = float(0.0)
        for k in range(nv):
          ck = hm[0]
          column = wp.where(k % 2 == 0, VEC, STG)
          if own:
            slot = tid - k
            if slot < 0:
              slot += wp.static(TS)
            fset(sf, column + slot, wp.where(tid >= k, ck, 0.0))
          if tid == k:
            fset(sf, SHOW + k % 2, rhs)
          tile_sync()
          dk = 1.0 / wp.tile_extract(sf, column)
          yk = wp.tile_extract(sf, SHOW + k % 2)
          lk = wp.where(tid > k, ck * dk, 0.0)
          dinv = wp.where(tid == k, dk, dinv)
          y = wp.where(tid == k, yk, y)
          rhs -= lk * yk
          for j4 in range(wp.static((TS + 3) // 4)):
            col4 = fget4(sf, column + 4 * j4)
            for c in range(4):
              if 4 * j4 + c >= 1 and 4 * j4 + c < wp.static(TS):
                hm[4 * j4 + c - 1] = hm[4 * j4 + c] - lk * col4[c]
          hm[wp.static(TS - 1)] = ck

        # ---- search = -H^-1 grad: backward substitution with the threads' rows of D L'. A
        # thread's sum also takes its entries left of the diagonal, after its own unknown is
        # solved, where they no longer matter.
        x = float(0.0)
        bacc = float(0.0)
        for kk in range(wp.static(TS)):
          k = wp.static(TS) - 1 - kk
          xk = broadcast(sf, tid, wp.static(TS) + kk, k, (y - bacc) * dinv)
          x = wp.where(tid == k, xk, x)
          bacc += hm[k] * xk
        sums = wp.tile_reduce(wp.add, wp.tile(wp.vec2(x * x, grad * x), preserve_type=True))[0]
        search = -x
        search_dot = sums[0]
        newton_decrement = sums[1]

      # ---- convergence of the iteration that ends here (see _solve_done_func)
      if first == 0:
        niter += 1
        done = newton_converged(tolerance, scale, alpha, improvement, grad_dot, newton_decrement)
        if done or niter == opt_iterations:
          if not done:
            if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
              if tid == 0:
                wp.printf(
                  "solver iterations limit reached - please increase iterations beyond %u\n"
                  "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
                  opt_iterations,
                )
            overflow = overflow | wp.static(int(OverflowType.ITERATIONS))
          break
      first = 0

      # ---- linesearch (see _linesearch_iterative_kernel_func)
      if not search_unchanged:
        if tid < wp.static(TSP):
          fset(sf, VEC + tid, search)
        tile_sync()
        mv = mul_m(sf, m0)
        for r in range(tid, nefc, wp.static(BLOCK)):
          if r < wp.static(NR):
            fset(sf, JV + r, row_dot(sf, SJ + r * wp.static(TSP)))
          else:
            row_set(
              sf,
              JV,
              worldid,
              r,
              row_dot_global(efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, sf, worldid, r),
              ctx_jv_out,
            )
        # (the sums below read the rows from other threads when there are equality rows)
        tile_sync()
      if wp.static(ELLIPTIC):
        # The terms of a contact along the search direction, kept at its first three rows (see
        # _linesearch_iterative_kernel_func). The thread that writes them reads them: the sums
        # below take their rows from ne on. In every round: Jaref has stepped also where the
        # search direction is kept.
        for r in range(ne + tid, nefc, wp.static(BLOCK)):
          info = contact_get(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, si, worldid, r)
          if info >= 0 and r == (info & 0xFFFF):
            jaref_n = row_get(sf, JAREF, ctx_Jaref_out, worldid, r)
            jv_n = row_get(sf, JV, ctx_jv_out, worldid, r)
            D_n = row_get(sf, DROW, efc_D_in, worldid, r)
            quad = wp.vec3(0.5 * jaref_n * jaref_n * D_n, jv_n * D_n * jaref_n, 0.5 * jv_n * jv_n * D_n)
            u_tan = types.vec5(0.0)
            v_tan = types.vec5(0.0)
            uu = float(0.0)
            uv = float(0.0)
            vv = float(0.0)
            det = float(0.0)
            for j in range(1, info >> 16):
              jvj = row_get(sf, JV, ctx_jv_out, worldid, r + j)
              jarefj = row_get(sf, JAREF, ctx_Jaref_out, worldid, r + j)
              dj = row_get(sf, DROW, efc_D_in, worldid, r + j)
              quad += wp.vec3(0.5 * jarefj * dj * jarefj, jvj * dj * jarefj, 0.5 * jvj * dj * jvj)
              # rescale to make the primal cone circular
              frictionj = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, r + j, r)
              uj = jarefj * frictionj
              vj = jvj * frictionj
              for k in range(j - 1):
                djk = uj * v_tan[k] - u_tan[k] * vj
                det += djk * djk
              u_tan[j - 1] = uj
              v_tan[j - 1] = vj
              uu += uj * uj
              uv += uj * vj
              vv += vj * vj
            v_norm = float(0.0)
            u_par = float(0.0)
            u_perp_sq = uu
            if vv > 0.0:
              v_norm = wp.sqrt(vv)
              u_par = uv / v_norm
              u_perp_sq = det / vv
            mu_n = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, r, r)
            mu2 = mu_n * mu_n
            quad_set(sf, worldid, r, quad, ctx_quad_out)
            quad_set(sf, worldid, r + 1, wp.vec3(jaref_n * mu_n, jv_n * mu_n, u_perp_sq), ctx_quad_out)
            quad_set(sf, worldid, r + 2, wp.vec3(u_par, v_norm, math.safe_div(D_n, mu2 * (1.0 + mu2))), ctx_quad_out)

      gtol = tolerance * ls_tolerance * wp.sqrt(search_dot) / scale
      local_gauss = wp.vec2(search * (ma - qsm), 0.5 * search * mv)
      for r in range(tid, ne, wp.static(BLOCK)):
        jv = row_get(sf, JV, ctx_jv_out, worldid, r)
        jvD = jv * row_get(sf, DROW, efc_D_in, worldid, r)
        local_gauss += wp.vec2(jvD * row_get(sf, JAREF, ctx_Jaref_out, worldid, r), 0.5 * jv * jvD)

      lo_alpha_in = grad_scale
      local_lo_in = wp.vec4(0.0)
      for r in range(ne + tid, nefc, wp.static(BLOCK)):
        info = int(-1)
        if wp.static(ELLIPTIC):
          info = contact_get(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, si, worldid, r)
          if info >= 0:
            # a contact is evaluated as a whole at its first row
            if r == (info & 0xFFFF):
              ls_mu = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, r, r)
              ls_q0 = quad_get(sf, ctx_quad_out, worldid, r)
              ls_q1 = quad_get(sf, ctx_quad_out, worldid, r + 1)
              ls_q2 = quad_get(sf, ctx_quad_out, worldid, r + 2)
              cost0, T0, rr0, state0 = _eval_elliptic_reference(ls_mu, ls_q0, ls_q1, ls_q2)
              local_lo_in += _vec4(
                _eval_elliptic_shifted(ls_mu, ls_q0, ls_q1, ls_q2, lo_alpha_in, cost0, T0, rr0, state0), cost0
              )
        if info < 0:
          local_lo_in += _compute_efc_eval_pt_pyramidal(
            r,
            lo_alpha_in,
            ne,
            nf,
            row_get(sf, DROW, efc_D_in, worldid, r),
            efc_frictionloss_in[worldid],
            row_get(sf, JAREF, ctx_Jaref_out, worldid, r),
            row_get(sf, JV, ctx_jv_out, worldid, r),
          )
      initial6 = types.vec6(local_gauss[0], local_gauss[1], local_lo_in[0], local_lo_in[1], local_lo_in[2], local_lo_in[3])
      initial6_sum = wp.tile_reduce(wp.add, wp.tile(initial6, preserve_type=True))[0]
      quad_gauss = wp.vec3(0.0, initial6_sum[0], initial6_sum[1])
      lo_in_rows = wp.vec3(initial6_sum[2], initial6_sum[3], initial6_sum[4])
      p0 = _linesearch_newton_p0(newton_decrement, grad_scale)
      gtol_accept, noise_floor, ls_converged = _linesearch_tolerances(
        p0, initial6_sum[5], p0[2] - 2.0 * quad_gauss[2], quad_gauss[1], gtol
      )

      alpha = 0.0
      improvement = 0.0
      lo_in = _eval_pt(quad_gauss, lo_alpha_in) + lo_in_rows
      if not ls_converged:
        if _linesearch_accepts(lo_in, gtol_accept):
          ls_converged = True
          alpha = lo_alpha_in
          improvement = -lo_in[0]

      if not ls_converged:
        lo, lo_alpha, hi, hi_alpha = _linesearch_bracket_start(p0, lo_in, lo_alpha_in)
        for _ in range(LS_ITERATIONS):
          lo_next_alpha = lo_alpha - math.safe_div(lo[1], lo[2])
          hi_next_alpha = hi_alpha - math.safe_div(hi[1], hi[2])
          mid_alpha = 0.5 * (lo_alpha + hi_alpha)

          local_lo = wp.vec3(0.0)
          local_hi = wp.vec3(0.0)
          local_mid = wp.vec3(0.0)
          for r in range(ne + tid, nefc, wp.static(BLOCK)):
            info = int(-1)
            if wp.static(ELLIPTIC):
              info = contact_get(contact_dim_in, contact_efc_address_in, efc_type_in, efc_id_in, nacon_in, si, worldid, r)
              if info >= 0:
                if r == (info & 0xFFFF):
                  ls_mu = friction_get(opt_impratio_invsqrt, contact_friction_in, efc_id_in, sf, worldid, r, r)
                  ls_q0 = quad_get(sf, ctx_quad_out, worldid, r)
                  ls_q1 = quad_get(sf, ctx_quad_out, worldid, r + 1)
                  ls_q2 = quad_get(sf, ctx_quad_out, worldid, r + 2)
                  cost0, T0, rr0, state0 = _eval_elliptic_reference(ls_mu, ls_q0, ls_q1, ls_q2)
                  # one candidate at a time: three at once hold three sets of the cone's terms
                  alphas = wp.vec3(lo_next_alpha, hi_next_alpha, mid_alpha)
                  ncandidate = int(3)  # (a run-time bound keeps the loop a loop)
                  for ia in range(ncandidate):
                    pt = _eval_elliptic_shifted(ls_mu, ls_q0, ls_q1, ls_q2, alphas[ia], cost0, T0, rr0, state0)
                    if ia == 0:
                      local_lo += pt
                    elif ia == 1:
                      local_hi += pt
                    else:
                      local_mid += pt
            if info < 0:
              r_lo, r_hi, r_mid = _compute_efc_eval_pt_3alphas_pyramidal(
                r,
                lo_next_alpha,
                hi_next_alpha,
                mid_alpha,
                ne,
                nf,
                row_get(sf, DROW, efc_D_in, worldid, r),
                efc_frictionloss_in[worldid],
                row_get(sf, JAREF, ctx_Jaref_out, worldid, r),
                row_get(sf, JV, ctx_jv_out, worldid, r),
              )
              local_lo += r_lo
              local_hi += r_hi
              local_mid += r_mid
          local_combined = wp.matrix_from_cols(local_lo, local_hi, local_mid)
          result = wp.tile_reduce(wp.add, wp.tile(local_combined, preserve_type=True))[0]
          gauss_lo, gauss_hi, gauss_mid = _eval_pt_3alphas(quad_gauss, lo_next_alpha, hi_next_alpha, mid_alpha)
          lo_next = gauss_lo + result[:, 0]
          hi_next = gauss_hi + result[:, 1]
          mid = gauss_mid + result[:, 2]

          lo, lo_alpha, hi, hi_alpha, alpha, improvement, ls_done = _linesearch_bracket_step(
            lo,
            lo_alpha,
            hi,
            hi_alpha,
            alpha,
            improvement,
            lo_next,
            lo_next_alpha,
            hi_next,
            hi_next_alpha,
            mid,
            mid_alpha,
            gtol_accept,
          )
          if ls_done:
            ls_converged = True
            break

      if not ls_converged:
        if wp.static(bool(warn_overflow & OverflowType.LS_ITERATIONS)):
          if tid == 0:
            wp.printf(
              "linesearch iterations limit reached - please increase ls_iterations beyond %u\n"
              "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.LS_ITERATIONS (or = 0 for all)\n",
              wp.static(LS_ITERATIONS),
            )
        overflow = overflow | wp.static(int(OverflowType.LS_ITERATIONS))

      # ---- step
      qacc += alpha * search
      ma += alpha * mv
      for r in range(tid, nefc, wp.static(BLOCK)):
        row_set(
          sf,
          JAREF,
          worldid,
          r,
          row_get(sf, JAREF, ctx_Jaref_out, worldid, r) + alpha * row_get(sf, JV, ctx_jv_out, worldid, r),
          ctx_Jaref_out,
        )
      ls_exhausted = 0
      if wp.abs(alpha) < noise_floor:
        ls_exhausted = 1

    # ---- outputs (qfrc_constraint as in _qfrc_constraint_from_grad)
    if own:
      qacc_out[worldid, tid] = qacc
      efc_Ma_out[worldid, tid] = ma
      # (a world without rows has no constraint force, not the residual of its solve)
      qfrc_constraint_out[worldid, tid] = wp.where(nefc == 0, 0.0, ma - qsm - grad_scale * grad)
    for r in range(tid, nrv, wp.static(BLOCK)):
      efc_force_out[worldid, r] = wp.tile_extract(sf, FORCE + r)
      efc_state_out[worldid, r] = wp.tile_extract(si, r)
    if tid == 0:
      solver_niter_out[worldid] = niter
      if overflow != 0:
        overflow_out[worldid] = overflow_out[worldid] | overflow

  return kernel


def _solve_onchip(m: types.Model, d: types.Data, ctx: SolverContext | None):
  """Solves every world in one launch of the on-chip tier."""
  nr_shared, nr_values = _onchip_rows(m, d)
  elliptic = m.opt.cone == types.ConeType.ELLIPTIC
  if ctx is not None:
    jaref, jv, quad = ctx.Jaref, ctx.jv, ctx.quad
  else:
    # only the values of rows past those held on-chip go to global memory
    shape = (d.nworld, d.njmax) if d.njmax > nr_values else (0, 0)
    jaref = wp.empty(shape, dtype=float, device=d.qacc.device)
    jv = wp.empty(shape, dtype=float, device=d.qacc.device)
    quad = wp.empty(shape if elliptic else (0, 0), dtype=wp.vec3, device=d.qacc.device)
  warmstart = not (m.opt.disableflags & types.DisableBit.WARMSTART)
  run_qacc_smooth = not smooth.skip_qacc_smooth(m, d)
  wp.launch_tiled(
    _solve_megakernel_onchip(
      m.nv,
      m.nv_pad,
      nr_shared,
      nr_values,
      m.is_sparse,
      elliptic,
      m.opt.ls_iterations,
      int(m.opt.warn_overflow),
      warmstart,
      run_qacc_smooth,
    ),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.opt.tolerance,
      m.opt.ls_tolerance,
      m.opt.iterations,
      m.opt.impratio_invsqrt,
      m.M_mulm_rowadr,
      m.M_mulm_entry,
      d.ne,
      d.nf,
      d.nefc,
      d.qacc_warmstart,
      d.M,
      d.qfrc_smooth,
      d.qacc_smooth,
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
      d.njmax,
      d.nacon,
    ],
    outputs=[
      d.solver_niter,
      d.qacc,
      d.qfrc_constraint,
      d.efc.force,
      d.efc.state,
      d.efc.Ma,
      d.overflow,
      jaref,
      jv,
      quad,
    ],
    block_dim=_onchip_block_dim(m.nv),
  )


def _megakernel_kernel(m: types.Model, d: types.Data, ctx: SolverContext) -> wp.Kernel:
  """The megakernel of a model."""
  # only the dense elliptic Hessian rebuild is sized by njmax and nC
  rebuild = m.opt.cone == types.ConeType.ELLIPTIC and ctx.cone_ids is None
  # as the launches per phase: the context says whether the Hessian is an incremental base
  cone_sparse = ctx.cone_ids is not None
  return _solve_megakernel(
    m.nv,
    m.nv_pad,
    m.opt.ls_iterations,
    m.opt.cone,
    m.is_sparse,
    int(m.opt.warn_overflow),
    d.njmax if rebuild else 0,
    m.M_colind.shape[0] if rebuild else 0,
    ctx.cone_coef is not None,
    _megakernel_block_dim(m, d),
    cone_sparse,
    max(3, int(m.nmaxcondim)) if cone_sparse else 3,
  )


def _solve_megakernel_launch(m: types.Model, d: types.Data, ctx: SolverContext, nsolving: wp.array, nblocks: int):
  """Runs the megakernel on the worlds still solving; at most nblocks of them are left."""
  one_tile = m.nv <= types.H_ONE_TILE_MAX
  # the blocks take their worlds from a list, so worlds that are done cost no block
  nlisted = wp.zeros(1, dtype=int)
  worlds = wp.empty(d.nworld, dtype=int)
  wp.launch(_megakernel_worlds, dim=d.nworld, inputs=[ctx.done], outputs=[nlisted, worlds])
  wp.launch_tiled(
    _megakernel_kernel(m, d, ctx),
    dim=nblocks,
    inputs=[
      m.opt.tolerance,
      m.opt.ls_tolerance,
      m.opt.iterations,
      m.opt.impratio_invsqrt,
      m.M_colind,
      m.M_hinit_i,
      m.h_perm,
      m.M_mulm_rowadr,
      m.M_mulm_entry,
      d.ne,
      d.nf,
      d.nefc,
      d.M,
      d.qfrc_smooth,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.jtdaj_adr,
      d.efc.jtdaj_nrow,
      d.efc.jtdaj_nblock,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.D,
      d.efc.frictionloss,
      d.dof_frictionadr,
      d.njmax,
      d.nacon,
      ctx.inertia_scale,
      nlisted,
      worlds,
    ],
    outputs=[
      d.solver_niter,
      d.qacc,
      d.qfrc_constraint,
      d.efc.force,
      d.efc.state,
      d.efc.Ma,
      d.overflow,
      ctx.Jaref,
      ctx.search,
      ctx.search_dot,
      ctx.search_unchanged,
      ctx.mv,
      ctx.jv,
      ctx.quad,
      ctx.improvement,
      ctx.alpha,
      ctx.ls_exhausted,
      ctx.grad,
      ctx.grad_dot,
      ctx.grad_scale,
      ctx.newton_decrement,
      ctx.h,
      None if one_tile else ctx.hfactor,
      None if one_tile else ctx.grad.reshape(shape=(d.nworld, ctx.grad.shape[1], 1)),
      None if one_tile else ctx.search.reshape(shape=(d.nworld, m.nv, 1)),
      ctx.quad_changed_ids,
      ctx.quad_changed_count,
      ctx.state_changed_count,
      ctx.cone_coef,
      ctx.cone_weight,
      ctx.cone_base,
      ctx.cone_ids,
      nsolving,
      ctx.done,
    ],
    block_dim=_megakernel_block_dim(m, d),
  )


@event_scope
def _solver_iteration(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext,
  nsolving: wp.array[int],
  tolerance: wp.array[float] | None = None,
  proximal: bool = False,
):
  # Small sparse Newton models with an incremental Hessian can evaluate constraint states,
  # generalized forces, and the gradient together in one block per world.
  _linesearch(m, d, ctx, tolerance=tolerance)

  incremental = _use_incremental(m, ctx)
  fuse_constraint_update = (
    incremental
    and m.is_sparse
    and m.nv <= 50
    # The fused kernel accumulates qfrc_constraint and the gradient with unordered atomics.
    and not (m.opt.deterministic & types.DeterminismType.ATOMICS)
    # Holding sleeping DOFs needs separate force zeroing before gradient evaluation.
    and not _hold_sleeping(m)
    and d.qacc.device.is_cuda
    and d.nworld >= 4 * d.qacc.device.sm_count
  )

  diag_prec = None
  if fuse_constraint_update:
    wp.launch_tiled(
      _update_constraint_qfrc_gradient_sparse_tiled(m.nv, m.opt.cone == types.ConeType.ELLIPTIC),
      dim=d.nworld,
      inputs=[
        m.opt.impratio_invsqrt,
        d.ne,
        d.nf,
        d.nefc,
        d.qfrc_smooth,
        d.contact.friction,
        d.contact.dim,
        d.contact.efc_address,
        d.efc.type,
        d.efc.id,
        d.efc.jtdaj_adr,
        d.efc.jtdaj_nrow,
        d.efc.jtdaj_nblock,
        d.efc.J_rownnz,
        d.efc.J_rowadr,
        d.efc.J_colind,
        d.efc.J,
        d.efc.D,
        d.efc.frictionloss,
        d.efc.Ma,
        d.dof_frictionadr,
        d.njmax,
        ctx.Jaref,
        ctx.ls_exhausted,
        ctx.alpha,
        ctx.done,
      ],
      outputs=[
        d.qfrc_constraint,
        d.efc.force,
        d.efc.state,
        ctx.quad_changed_ids,
        ctx.quad_changed_count,
        ctx.state_changed_count,
        ctx.grad,
        ctx.grad_dot,
        ctx.newton_decrement,
        ctx.grad_scale,
        ctx.search_unchanged,
      ],
      block_dim=m.block_dim.update_constraint_qfrc_gradient_sparse_tiled,
    )
    _update_gradient_incremental(m, d, ctx, stable_fast=True, gradient_ready=True)
  elif incremental:
    # Must complete before _update_constraint_efc which atomically increments.
    wp.launch(
      _zero_change_counters,
      dim=d.nworld,
      outputs=[ctx.quad_changed_count, ctx.state_changed_count],
    )

    _update_efc_force(m, d, ctx, track_changes=True)

    # The H update only needs the state changes recorded above, so it can run beside
    # qfrc_constraint and the gradient.
    h_stream = side_stream(d.qacc.device)
    if h_stream is not None:
      with wp.ScopedStream(h_stream):
        _update_h_incremental(m, d, ctx)

    # The tracking also enables the stable-state fast path: worlds with no state
    # flips this iteration were exactly quadratic over the step, so grad/search
    # only changed by a scalar along the same ray. Skip their qfrc/grad/
    # solve/search updates and track the scalar in ctx.grad_scale.
    _update_qfrc_constraint(m, d, ctx, stable_fast=True)
    _update_gradient_incremental(m, d, ctx, stable_fast=True, h_stream=h_stream)
  else:
    if not _linesearch_update_efc(m, d):
      _update_efc_force(m, d, ctx)
    cg = _use_cg(m)
    diag_prec = _cg_diag_prec(m, d, ctx)
    _update_qfrc_constraint(m, d, ctx, write_grad=cg and diag_prec is None)
    if diag_prec is None:
      _update_gradient(m, d, ctx, grad=not cg)

  # Hager-Zhang conjugate direction update
  record_iter_overflow = not bool((m.opt.enableflags & types.EnableBit.IPC) or m.has_flex_ipc)
  tol = m.opt.tolerance if tolerance is None else tolerance
  if _use_cg(m):
    wp.launch_tiled(
      _solve_search_update_cg_tiled(int(m.opt.warn_overflow), proximal, record_iter_overflow, diag_prec is not None),
      dim=d.nworld,
      inputs=[
        m.nv,
        tol,
        m.opt.iterations,
        d.qfrc_smooth,
        d.qfrc_constraint,
        d.efc.Ma,
        ctx.inertia_scale,
        ctx.prev_grad,
        ctx.prev_Mgrad,
        ctx.search,
        ctx.improvement,
        ctx.alpha,
        ctx.done,
        diag_prec,
      ],
      outputs=[
        d.solver_niter,
        d.overflow,
        ctx.grad,
        ctx.Mgrad,
        ctx.search,
        ctx.search_dot,
        ctx.prev_grad,
        ctx.prev_Mgrad,
        nsolving,
        ctx.done,
      ],
      block_dim=m.block_dim.solve_search_update_cg,
    )

  else:
    wp.launch(
      _solve_done(int(m.opt.warn_overflow), proximal, record_iter_overflow),
      dim=d.nworld,
      inputs=[
        tol,
        m.opt.iterations,
        ctx.inertia_scale,
        ctx.grad_dot,
        ctx.newton_decrement,
        ctx.improvement,
        ctx.alpha,
        ctx.done,
      ],
      outputs=[d.solver_niter, d.overflow, nsolving, ctx.done],
    )


@wp.func
def _elliptic_row_cost(
  # Data in:
  contact_efc_address_in: wp.array2d[int],
  efc_D_in: wp.array2d[float],
  # In:
  friction: types.vec5,
  mu: float,
  dim: int,
  Dm: float,
  conid: int,
  worldid: int,
  jar: float,
  jar_in: wp.array2d[float],
) -> float:
  N = jar * mu
  T2 = float(0.0)
  for j in range(1, dim):
    uj = jar_in[worldid, contact_efc_address_in[conid, j]] * friction[j - 1]
    T2 += uj * uj
  T = wp.sqrt(T2)
  if N >= mu * T or (T <= 0.0 and N >= 0.0):
    return 0.0
  if mu * N + T <= 0.0 or (T <= 0.0 and N < 0.0):
    cost = float(0.0)
    for j in range(dim):
      rowj = contact_efc_address_in[conid, j]
      jarj = jar_in[worldid, rowj]
      cost += 0.5 * efc_D_in[worldid, rowj] * jarj * jarj
    return cost
  NmT = N - mu * T
  return 0.5 * Dm * NmT * NmT


@wp.func
def _constraint_row_cost_diff(
  # Data in:
  contact_friction_in: wp.array[types.vec5],
  contact_dim_in: wp.array[int],
  contact_efc_address_in: wp.array2d[int],
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  efc_D_in: wp.array2d[float],
  efc_frictionloss_in: wp.array2d[float],
  # In:
  impratio_invsqrt: float,
  nrow_equality: int,
  nrow_friction: int,
  efcid: int,
  worldid: int,
  jar_warmstart_in: wp.array2d[float],
  jar_smooth_in: wp.array2d[float],
) -> float:
  """Cost difference (warmstart - smooth) of row efcid (MuJoCo C mj_constraintUpdate_impl).

  An elliptic contact's cost is counted on its first row.
  """
  D = efc_D_in[worldid, efcid]
  jar_w = jar_warmstart_in[worldid, efcid]
  jar_s = jar_smooth_in[worldid, efcid]
  if efcid < nrow_equality:
    return 0.5 * D * (jar_w * jar_w - jar_s * jar_s)
  if efcid < nrow_equality + nrow_friction:
    if efc_type_in[worldid, efcid] == types.ConstraintType.FRICTION_CAPSTAN:
      return 0.0
    f = efc_frictionloss_in[worldid, efcid]
    rf = math.safe_div(f, D)
    return _eval_frictionloss_cost_diff(jar_s, jar_w - jar_s, f, rf, D)
  if efc_type_in[worldid, efcid] != types.ConstraintType.CONTACT_ELLIPTIC:
    cost_w = 0.5 * D * jar_w * jar_w if jar_w < 0.0 else 0.0
    cost_s = 0.5 * D * jar_s * jar_s if jar_s < 0.0 else 0.0
    return cost_w - cost_s
  conid = efc_id_in[worldid, efcid]
  if efcid != contact_efc_address_in[conid, 0]:
    return 0.0
  friction = contact_friction_in[conid]
  efcid1 = contact_efc_address_in[conid, 1]
  if efcid1 >= 0:
    mu_scale = elliptic_mu_scale(D, efc_D_in[worldid, efcid1])
  else:
    mu_scale = impratio_invsqrt
  mu = friction[0] * mu_scale
  dim = contact_dim_in[conid]
  Dm = math.safe_div(D, mu * mu * (1.0 + mu * mu))
  return _elliptic_row_cost(
    contact_efc_address_in, efc_D_in, friction, mu, dim, Dm, conid, worldid, jar_w, jar_warmstart_in
  ) - _elliptic_row_cost(contact_efc_address_in, efc_D_in, friction, mu, dim, Dm, conid, worldid, jar_s, jar_smooth_in)


@wp.kernel(module="unique", enable_backward=False, grid_stride=False)
def _warmstart_capstan_cost(
  # Model:
  capblock_tendonid: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  ten_tref_in: wp.array2d[float],
  efc_D_in: wp.array2d[float],
  capblock_efcadr_in: wp.array2d[int],
  capblock_num_in: wp.array2d[int],
  capblock_beta_in: wp.array2d[types.vec8],
  capblock_weight_in: wp.array2d[types.vec9],
  # In:
  jar_warmstart_in: wp.array2d[float],
  jar_smooth_in: wp.array2d[float],
  # Out:
  cap_ls_pts_out: wp.array3d[wp.vec3],
):
  """Cost difference (warmstart - smooth) of capstan block capid."""
  worldid, capid = wp.tid()
  efcid0 = capblock_efcadr_in[worldid, capid]
  nbend = capblock_num_in[worldid, capid]
  nefc = wp.min(nefc_in[worldid], jar_warmstart_in.shape[1])
  if efcid0 < 0 or efcid0 + nbend > nefc:
    cap_ls_pts_out[worldid, 0, capid] = wp.vec3(0.0, 0.0, 0.0)
    return
  c = capstan.capstan_tref(ten_tref_in, worldid, capblock_tendonid[capid])
  if c <= 0.0:
    cap_ls_pts_out[worldid, 0, capid] = wp.vec3(0.0, 0.0, 0.0)
    return
  R0, x_w0, x_s = _capstan_gather(efc_D_in, worldid, efcid0, nbend, jar_warmstart_in, jar_smooth_in)
  up, dn, em, eq, w, R, x_w = capstan.capstan_pad(
    nbend, capblock_beta_in[worldid, capid], capblock_weight_in[worldid, capid], R0, x_w0
  )
  _fw, cost_w, _sigw, _rw = capstan.capstan_project_padded(up, dn, em, eq, w, c, R, x_w, 0, False)
  _fs, cost_s, _sigs, _rs = capstan.capstan_project_padded(up, dn, em, eq, w, c, R, x_s, 0, False)
  cap_ls_pts_out[worldid, 0, capid] = wp.vec3(cost_w - cost_s, 0.0, 0.0)


@cache_kernel
def _warmstart_cost(
  has_efc: bool = True,
  has_capstan: bool = False,
  has_pressure: bool = False,
  has_skip: bool = False,
):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    nflexvert: int,
    opt_impratio_invsqrt: wp.array[float],
    ncapblock: int,
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    # In:
    jar_warmstart_in: wp.array2d[float],
    jar_smooth_in: wp.array2d[float],
    da_in: wp.array2d[float],
    Mda_in: wp.array2d[float],
    cap_ls_pts_in: wp.array3d[wp.vec3],
    pressure_D_in: wp.array2d[float],
    pressure_Jaref_ws_in: wp.array2d[float],
    pressure_Jaref_sm_in: wp.array2d[float],
    skip_in: wp.array[int],
    # Out:
    use_smooth_out: wp.array[bool],
  ):
    """Selects qacc_smooth when its primal cost is <= qacc_warmstart, one block per world."""
    worldid, tid = wp.tid()
    nthread = wp.block_dim()
    if tid == 0:
      use_smooth_out[worldid] = False
    if wp.static(has_skip):
      if skip_in[worldid] != 0:
        return
    nefc = wp.min(nefc_in[worldid], efc_type_in.shape[1]) if wp.static(has_efc) else 0
    if wp.static(not has_pressure):
      if nefc == 0:
        return
    # cost difference warmstart - smooth, rows and dofs split over the block
    diff = float(0.0)
    if wp.static(has_efc):
      if nefc > 0:
        impratio_invsqrt = opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]
        ne = ne_in[worldid]
        nf = nf_in[worldid]
        for efcid in range(tid, nefc, nthread):
          diff += _constraint_row_cost_diff(
            contact_friction_in,
            contact_dim_in,
            contact_efc_address_in,
            efc_type_in,
            efc_id_in,
            efc_D_in,
            efc_frictionloss_in,
            impratio_invsqrt,
            ne,
            nf,
            efcid,
            worldid,
            jar_warmstart_in,
            jar_smooth_in,
          )
      if wp.static(has_capstan):
        for capid in range(tid, ncapblock, nthread):
          diff += cap_ls_pts_in[worldid, 0, capid][0]
    for dofid in range(tid, nv, nthread):
      diff += 0.5 * da_in[worldid, dofid] * Mda_in[worldid, dofid]
    if wp.static(has_pressure):
      for gvert in range(tid, nflexvert, nthread):
        Di = pressure_D_in[worldid, gvert]
        if Di <= 0.0:
          continue
        x_ws = pressure_Jaref_ws_in[worldid, gvert]
        x_sm = pressure_Jaref_sm_in[worldid, gvert]
        c_ws = 0.5 * Di * x_ws * x_ws if x_ws < 0.0 else 0.0
        c_sm = 0.5 * Di * x_sm * x_sm if x_sm < 0.0 else 0.0
        diff += c_ws - c_sm
    total = wp.tile_sum(wp.tile(diff))[0]
    if tid == 0:
      use_smooth_out[worldid] = total > 0.0

  return kernel


@wp.kernel
def _warmstart_diff(
  # Data in:
  qacc_in: wp.array2d[float],
  qacc_smooth_in: wp.array2d[float],
  # Out:
  da_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  da_out[worldid, dofid] = qacc_in[worldid, dofid] - qacc_smooth_in[worldid, dofid]


@wp.kernel
def _warmstart_select(
  # Data in:
  qacc_smooth_in: wp.array2d[float],
  # In:
  use_smooth_in: wp.array[bool],
  # Data out:
  qacc_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if use_smooth_in[worldid]:
    qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]


def _warmstart_best(m: types.Model, d: types.Data, ctx: SolverContext, skip: wp.array | None = None):
  """Starts from the better of qacc_warmstart and qacc_smooth (MuJoCo C warmstart).

  Uses solver context buffers that are overwritten before their first use in the solve:
  Jaref and jv for the two constraint residuals, search and mv for the metric Gauss term, and
  search_unchanged for the per-world choice.
  """
  has_pressure = ctx.pressure is not None
  has_efc = d.njmax > 0
  # jar at qacc_smooth (into ctx.jv) and at qacc_warmstart (into ctx.Jaref, d.qacc = warmstart)
  if has_efc:
    if skip is not None:
      ctx.done.zero_()
      _init_jaref(m, dataclasses.replace(d, qacc=d.qacc_smooth), dataclasses.replace(ctx, Jaref=ctx.jv), done=ctx.done)
      _init_jaref(m, d, ctx, done=ctx.done)
    else:
      _init_jaref(m, dataclasses.replace(d, qacc=d.qacc_smooth), dataclasses.replace(ctx, Jaref=ctx.jv))
      _init_jaref(m, d, ctx)
  wp.launch(_warmstart_diff, dim=(d.nworld, m.nv), inputs=[d.qacc, d.qacc_smooth], outputs=[ctx.search])
  if m.opt.integrator == types.IntegratorType.DISCRETE:
    derivative.eff_mul_m(
      m, d, ctx.mv, ctx.search, efm_con=ctx.efm_con, flex_scratch=ctx.flex_scratch, sph_state=ctx.sph_state
    )
  else:
    ctx.done.zero_()
    _mul_m(m, d, ctx, ctx.mv, ctx.search, ctx.done)
  if has_pressure:
    ctx.done.zero_()
    sph.sph_mul_j(m, d, ctx.sph_state, ctx.pressure, d.qacc, ctx.pressure.Jaref, ctx.done, sub_aref=True)
    sph.sph_mul_j(m, d, ctx.sph_state, ctx.pressure, d.qacc_smooth, ctx.pressure.Jp, ctx.done, sub_aref=True)
  has_capstan = has_efc and _has_capstan(m) and (skip is None or has_pressure)
  if has_capstan:
    wp.launch(
      _warmstart_capstan_cost,
      dim=(d.nworld, m.ncapblock),
      inputs=[
        m.capblock_tendonid,
        d.nefc,
        d.ten_tref,
        d.efc.D,
        d.capblock_efcadr,
        d.capblock_num,
        d.capblock_beta,
        d.capblock_weight,
        ctx.Jaref,
        ctx.jv,
      ],
      outputs=[ctx.cap_ls_pts],
    )
  wp.launch_tiled(
    _warmstart_cost(has_efc, has_capstan, has_pressure, skip is not None),
    dim=d.nworld,
    block_dim=m.block_dim.warmstart_cost,
    inputs=[
      m.nv,
      m.nflexvert,
      m.opt.impratio_invsqrt,
      m.ncapblock if has_capstan else 0,
      d.ne,
      d.nf,
      d.nefc,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.frictionloss,
      ctx.Jaref,
      ctx.jv,
      ctx.search,
      ctx.mv,
      ctx.cap_ls_pts if has_capstan else None,
      ctx.pressure.D if has_pressure else None,
      ctx.pressure.Jaref if has_pressure else None,
      ctx.pressure.Jp if has_pressure else None,
      skip,
    ],
    outputs=[ctx.search_unchanged],
  )
  wp.launch(_warmstart_select, dim=(d.nworld, m.nv), inputs=[d.qacc_smooth, ctx.search_unchanged], outputs=[d.qacc])


def _island_solver():
  """The island solver for rows in island order (imported late: it builds on this module)."""
  from mujoco.mjx.third_party.mujoco_warp._src import island_solver

  return island_solver


def _init_jaref(m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, done: wp.array | None = None):
  """Computes ctx.Jaref = d.efc.J @ d.qacc - d.efc.aref."""
  # ctx.done may be stale from a previous solve here, so no world is skipped
  if done is None:
    done = wp.zeros(d.nworld, dtype=bool, device=d.qacc.device)
  if island.rows_in_island_order(d):
    _island_solver().init_jaref(m, d, ctx.Jaref, done)
    return
  _mul_jac_vec(m, d, d.qacc, ctx.Jaref, done, subtract_aref=True)


def update_constraint(m: types.Model, d: types.Data, ctx: SolverContext, eff_shifted: bool = False):
  """Evaluates constraint state, forces, and qfrc_constraint at current d.qacc."""
  eff_state = None if eff_shifted else constraint.efficiency_shift(m, d, shift_qfrc=False)
  ctx.done.zero_()
  d.qfrc_constraint.zero_()
  _init_jaref(m, d, ctx, done=ctx.done)
  _update_constraint(m, d, ctx)
  if eff_state is not None:
    constraint.efficiency_restore(m, d, eff_state)


def _get_qfrc_smooth_eff(
  m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, ready: bool = False
) -> wp.array2d[float]:
  is_solver_ctx = isinstance(ctx, types.SolverContext)
  qfrc_smooth_eff = ctx.qfrc_smooth_eff if is_solver_ctx else None
  if qfrc_smooth_eff is None:
    qfrc_smooth_eff = wp.zeros((d.nworld, m.nv_pad), dtype=float, device=d.qacc.device)
  if not (is_solver_ctx and ready and ctx.qfrc_smooth_eff is not None):
    wp.launch(
      _add_qfrc_smooth_eff,
      dim=(d.nworld, m.nv),
      inputs=[m.opt.enableflags, m.dof_treeid, d.tree_awake, d.qfrc_smooth, d.efm_c, d.efm_ca],
      outputs=[qfrc_smooth_eff],
    )
  return qfrc_smooth_eff


def update_qfrc_smooth_eff(m: types.Model, d: types.Data, ctx: SolverContext):
  """Computes step-invariant effective smooth forces into ctx.qfrc_smooth_eff."""
  if m.opt.integrator == types.IntegratorType.DISCRETE and ctx.qfrc_smooth_eff is not None:
    _get_qfrc_smooth_eff(m, d, ctx, ready=False)


def init_context(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext | InverseContext,
  grad: bool = True,
  skip: wp.array | None = None,
):
  if m.opt.integrator == types.IntegratorType.DISCRETE:
    if isinstance(ctx, types.SolverContext):
      if ctx.tw_diag is not None and _use_cg(m):
        derivative.eff_prec_fold(
          m,
          d,
          tw_diag=ctx.tw_diag,
          tree_blk_val=ctx.tree_blk_val,
          tree_blk_active=ctx.tree_blk_active,
          efm_con=ctx.efm_con,
        )
    if grad:
      d = dataclasses.replace(d, qfrc_smooth=_get_qfrc_smooth_eff(m, d, ctx))

  # inverse trace of the inertia matrix (of the awake DOFs if the sleeping ones are held)
  if isinstance(ctx, SolverContext):
    launch_inertia_scale(m, d.M, ctx.inertia_scale, d.tree_awake if _hold_sleeping(m) else None)

  # initialize some efc arrays
  if skip is not None:
    wp.launch(
      _solve_init_efc_skip,
      dim=d.nworld,
      inputs=[skip],
      outputs=[d.solver_niter, ctx.search_dot, ctx.done],
    )
  else:
    wp.launch(
      _solve_init_efc,
      dim=d.nworld,
      outputs=[d.solver_niter, ctx.search_dot, ctx.done],
    )

  # jaref = d.efc_J @ d.qacc - d.efc_aref
  if d.njmax > 0:
    _init_jaref(m, d, ctx, done=ctx.done if skip is not None else None)
  if isinstance(ctx, SolverContext) and ctx.pressure is not None:
    sph.sph_mul_j(m, d, ctx.sph_state, ctx.pressure, d.qacc, ctx.pressure.Jaref, ctx.done, sub_aref=True)

  # Ma = M @ qacc
  _mul_m(m, d, ctx, d.efc.Ma, d.qacc, ctx.done)

  _update_constraint(m, d, ctx)

  if grad:
    _update_gradient(m, d, ctx)


def _hold_sleeping(m: types.Model) -> bool:
  """A sleeping model's solve holds the sleeping DOFs at rest (the island solver's too)."""
  return bool(m.opt.enableflags & types.EnableBit.SLEEP)


@dataclasses.dataclass
class _ProximalContext:
  """Scratch arrays for the opt-in proximal primal NoSlip outer loop."""

  shift: wp.array2d[float]
  new_shift: wp.array2d[float]
  tol: wp.array[float]
  maxiter: wp.array[int]
  outer: wp.array[int]
  outer_done: wp.array[bool]
  shift_pending: wp.array[bool]
  pass_start_niter: wp.array[int]
  skip_mask: wp.array[bool]
  need_commit: wp.array[bool]
  check_shift: wp.array[bool]
  need_shift: wp.array[bool]
  outer_nsolving: wp.array[int]


@cache_kernel
def _prox_init_tiled(is_newton: bool):
  IS_NEWTON = is_newton

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_tolerance: wp.array[float],
    opt_iterations: int,
    opt_noslip_iterations: int,
    # Data in:
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    efc_type_in: wp.array2d[int],
    njmax_in: int,
    # In:
    ctx_inertia_scale_in: wp.array[float],
    ctx_grad_dot_in: wp.array[float],
    ctx_newton_decrement_in: wp.array[float],
    # Out:
    ctx_done_out: wp.array[bool],
    nsolving_out: wp.array[int],
    prox_maxiter_out: wp.array[int],
    prox_tol_out: wp.array[float],
  ):
    worldid, tid = wp.tid()
    BLOCK_DIM = wp.block_dim()

    # Detect whether this world has any frictionloss or contact rows.
    has_friction = int(1) if nf_in[worldid] > 0 else int(0)
    if has_friction == 0:
      ne = ne_in[worldid]
      nefc = wp.min(nefc_in[worldid], njmax_in)
      for efcid in range(ne + tid, nefc, BLOCK_DIM):
        tp = efc_type_in[worldid, efcid]
        if tp == int(types.ConstraintType.CONTACT_ELLIPTIC.value) or tp == int(types.ConstraintType.CONTACT_PYRAMIDAL.value):
          has_friction = int(1)
          break
      has_friction = wp.tile_reduce(wp.max, wp.tile(has_friction, preserve_type=True))[0]

    if tid == 0:
      maxiter = opt_noslip_iterations if has_friction > 0 else 0
      prox_maxiter_out[worldid] = maxiter
      opt_tol = opt_tolerance[worldid % opt_tolerance.shape[0]]
      prox_tol_out[worldid] = wp.max(opt_tol, 1e-3) if maxiter > 0 else opt_tol

      if not ctx_done_out[worldid]:
        done = opt_iterations == 0
        if wp.static(IS_NEWTON):
          if not done:
            scale = ctx_inertia_scale_in[worldid]
            grad_norm = scale * wp.sqrt(ctx_grad_dot_in[worldid])
            dec = 0.5 * scale * wp.max(0.0, ctx_newton_decrement_in[worldid])
            done = (grad_norm < opt_tol) and (dec < opt_tol)
        if done:
          ctx_done_out[worldid] = True
          wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]

  return kernel


@wp.kernel(grid_stride=True)
def _prox_post_pass_stage1(
  # Model:
  opt_iterations: int,
  # Data in:
  solver_niter_in: wp.array[int],
  # In:
  prox_maxiter_in: wp.array[int],
  prox_outer_in: wp.array[int],
  prox_pass_start_niter_in: wp.array[int],
  # Out:
  prox_outer_done_out: wp.array[bool],
  prox_shift_pending_out: wp.array[bool],
  prox_skip_mask_out: wp.array[bool],
  prox_need_commit_out: wp.array[bool],
  prox_check_shift_out: wp.array[bool],
  prox_outer_nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  prox_skip_mask_out[worldid] = True
  prox_need_commit_out[worldid] = False
  prox_check_shift_out[worldid] = False

  if prox_outer_done_out[worldid]:
    return

  niter = solver_niter_in[worldid]
  commit = prox_shift_pending_out[worldid]
  if commit:
    prox_shift_pending_out[worldid] = False
    if niter == prox_pass_start_niter_in[worldid]:
      # Zero inner iterations after a shift: revert shift and stop outer loop.
      prox_skip_mask_out[worldid] = False
      prox_outer_done_out[worldid] = True
      wp.atomic_add(prox_outer_nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]
      return

  if prox_outer_in[worldid] >= prox_maxiter_in[worldid] or niter >= opt_iterations:
    prox_outer_done_out[worldid] = True
    wp.atomic_add(prox_outer_nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]
    return

  prox_need_commit_out[worldid] = commit
  prox_check_shift_out[worldid] = True


@wp.kernel(grid_stride=True)
def _prox_revert_and_commit(
  # Data in:
  ne_in: wp.array[int],
  nefc_in: wp.array[int],
  njmax_in: int,
  # In:
  prox_skip_mask_in: wp.array[bool],
  prox_need_commit_in: wp.array[bool],
  prox_new_shift_in: wp.array2d[float],
  # Out:
  ctx_Jaref_out: wp.array2d[float],
  prox_shift_out: wp.array2d[float],
):
  worldid, efcid = wp.tid()
  need_revert = not prox_skip_mask_in[worldid]
  need_commit = prox_need_commit_in[worldid]
  if not need_revert and not need_commit:
    return
  if efcid < ne_in[worldid] or efcid >= wp.min(nefc_in[worldid], njmax_in):
    return
  if need_revert:
    ds = prox_new_shift_in[worldid, efcid] - prox_shift_out[worldid, efcid]
    if ds != 0.0:
      ctx_Jaref_out[worldid, efcid] += ds
  elif need_commit:
    prox_shift_out[worldid, efcid] = prox_new_shift_in[worldid, efcid]


@cache_kernel
def _prox_step_shift_tiled(is_newton: bool, incremental: bool = False):
  IS_NEWTON = is_newton
  INCREMENTAL = incremental

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    opt_tolerance: wp.array[float],
    opt_noslip_tolerance: wp.array[float],
    opt_integrator: int,
    # Data in:
    solver_niter_in: wp.array[int],
    ne_in: wp.array[int],
    nf_in: wp.array[int],
    nefc_in: wp.array[int],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_force_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    naconmax_in: int,
    njmax_in: int,
    nacon_in: wp.array[int],
    # In:
    ctx_inertia_scale_in: wp.array[float],
    ctx_grad_in: wp.array2d[float],
    ctx_grad_dot_in: wp.array[float],
    ctx_Mgrad_in: wp.array2d[float],
    ctx_newton_decrement_in: wp.array[float],
    prox_maxiter_in: wp.array[int],
    prox_check_shift_in: wp.array[bool],
    prox_shift_in: wp.array2d[float],
    # Out:
    ctx_Jaref_out: wp.array2d[float],
    ctx_done_out: wp.array[bool],
    prox_new_shift_out: wp.array2d[float],
    prox_tol_out: wp.array[float],
    prox_outer_out: wp.array[int],
    prox_outer_done_out: wp.array[bool],
    prox_shift_pending_out: wp.array[bool],
    prox_pass_start_niter_out: wp.array[int],
    prox_need_shift_out: wp.array[bool],
    prox_skip_mask_out: wp.array[bool],
    prox_outer_nsolving_out: wp.array[int],
  ):
    worldid, tid = wp.tid()
    if not prox_check_shift_in[worldid]:
      if tid == 0:
        prox_need_shift_out[worldid] = False
        prox_skip_mask_out[worldid] = True
      return

    ne = ne_in[worldid]
    nf = nf_in[worldid]
    nefc = wp.min(nefc_in[worldid], njmax_in)
    nacon = wp.min(nacon_in[0], naconmax_in)
    quad_val = int(types.ConstraintState.QUADRATIC.value)
    cone_val = int(types.ConstraintState.CONE.value)
    BLOCK_DIM = wp.block_dim()

    # Load tol before tile_reduce barrier so tid == 0 can safely update prox_tol_out afterwards.
    tol = prox_tol_out[worldid]
    # Accumulate (D * ds^2, nonzero shift count) in one reduction to avoid a second barrier.
    local_stats = wp.vec2(0.0, 0.0)
    single_pass = nefc - ne <= BLOCK_DIM
    cached_new_s = float(0.0)

    for efcid in range(ne + tid, nefc, BLOCK_DIM):
      new_s = float(0.0)
      D = float(0.0)
      active = bool(False)

      if efcid < ne + nf:
        D = efc_D_in[worldid, efcid]
        if D > 0.0:
          new_s = math.safe_div(efc_force_in[worldid, efcid], D)
        # every row of a capstan block counts, its forces stay coupled when sliding
        active = efc_state_in[worldid, efcid] == quad_val
        active = active or efc_type_in[worldid, efcid] == int(types.ConstraintType.FRICTION_CAPSTAN.value)
      else:
        tp = efc_type_in[worldid, efcid]
        if tp == int(types.ConstraintType.CONTACT_ELLIPTIC.value):
          conid = efc_id_in[worldid, efcid]
          if conid >= 0 and conid < nacon:
            efcid0 = contact_efc_address_in[conid, 0]
            if efcid != efcid0:
              D = efc_D_in[worldid, efcid]
              if D > 0.0:
                new_s = math.safe_div(efc_force_in[worldid, efcid], D)
              if efcid0 >= 0 and efcid0 < nefc:
                st0 = efc_state_in[worldid, efcid0]
                active = (st0 == quad_val) or (st0 == cone_val)
        elif tp == int(types.ConstraintType.CONTACT_PYRAMIDAL.value):
          conid = efc_id_in[worldid, efcid]
          if conid >= 0 and conid < nacon:
            efcid0 = contact_efc_address_in[conid, 0]
            if efcid0 >= 0:
              local = efcid - efcid0
              pair_idx = local // 2
              cdim = contact_dim_in[conid]
              if local >= 0 and pair_idx < cdim - 1:
                r_pos = contact_efc_address_in[conid, 2 * pair_idx]
                r_neg = contact_efc_address_in[conid, 2 * pair_idx + 1]
                if r_pos >= 0 and r_pos < nefc and r_neg >= 0 and r_neg < nefc:
                  D = efc_D_in[worldid, r_pos]
                  if D > 0.0:
                    diff = 0.5 * math.safe_div(efc_force_in[worldid, r_pos] - efc_force_in[worldid, r_neg], D)
                    new_s = diff if (local % 2 == 0) else -diff
                  active = (efc_state_in[worldid, r_pos] == quad_val) or (efc_state_in[worldid, r_neg] == quad_val)

      if single_pass:
        cached_new_s = new_s
      else:
        prox_new_shift_out[worldid, efcid] = new_s
      if active:
        ds = new_s - prox_shift_in[worldid, efcid]
        if ds != 0.0:
          local_stats += wp.vec2(D * ds * ds, 1.0)

    stats = wp.tile_reduce(wp.add, wp.tile(local_stats, preserve_type=True))[0]

    opt_tol = opt_tolerance[worldid % opt_tolerance.shape[0]]
    noslip_tol = opt_noslip_tolerance[worldid % opt_noslip_tolerance.shape[0]]
    scale = ctx_inertia_scale_in[worldid]
    imp = 0.5 * scale * stats[0]
    outer_converged = (stats[1] == 0.0) or (noslip_tol >= 0.0 and imp < noslip_tol)

    if outer_converged:
      if wp.static(IS_NEWTON):
        if tid == 0:
          if tol > opt_tol:
            prox_tol_out[worldid] = opt_tol
            flg_grad = scale * wp.sqrt(ctx_grad_dot_in[worldid]) < opt_tol
            flg_dec = 0.5 * scale * wp.max(0.0, ctx_newton_decrement_in[worldid]) < opt_tol
            if not (flg_grad and flg_dec):
              ctx_done_out[worldid] = False
              prox_need_shift_out[worldid] = False
              prox_skip_mask_out[worldid] = wp.static(not INCREMENTAL)
              return
          prox_outer_done_out[worldid] = True
          ctx_done_out[worldid] = True
          prox_need_shift_out[worldid] = False
          prox_skip_mask_out[worldid] = True
          wp.atomic_add(prox_outer_nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]
        return
      else:
        polish_done = bool(True)
        if tol > opt_tol:
          # Compute grad' * Mgrad and grad' * grad lazily only when polishing CG.
          local_cg = wp.vec2(0.0, 0.0)
          for dofid in range(tid, nv, BLOCK_DIM):
            g = ctx_grad_in[worldid, dofid]
            local_cg += wp.vec2(g * ctx_Mgrad_in[worldid, dofid], g * g)
          cg_sums = wp.tile_reduce(wp.add, wp.tile(local_cg, preserve_type=True))[0]
          flg_gap = wp.max(0.0, 0.5 * scale * cg_sums[0]) < opt_tol
          flg_grad = scale * wp.sqrt(cg_sums[1]) < opt_tol
          polish_done = flg_gap and (opt_integrator != int(types.IntegratorType.DISCRETE.value) or flg_grad)
        if tid == 0:
          if tol > opt_tol:
            prox_tol_out[worldid] = opt_tol
          prox_need_shift_out[worldid] = False
          prox_skip_mask_out[worldid] = True
          if not polish_done:
            ctx_done_out[worldid] = False
          else:
            prox_outer_done_out[worldid] = True
            ctx_done_out[worldid] = True
            wp.atomic_add(prox_outer_nsolving_out, 0, -1)  # kernel_analyzer: ignore[atomic]
        return

    # Apply proximal shift to Jaref in-place across all non-equality rows of this world.
    if single_pass:
      efcid = ne + tid
      if efcid < nefc:
        prox_new_shift_out[worldid, efcid] = cached_new_s
        ds = cached_new_s - prox_shift_in[worldid, efcid]
        if ds != 0.0:
          ctx_Jaref_out[worldid, efcid] -= ds
    else:
      for efcid in range(ne + tid, nefc, BLOCK_DIM):
        ds = prox_new_shift_out[worldid, efcid] - prox_shift_in[worldid, efcid]
        if ds != 0.0:
          ctx_Jaref_out[worldid, efcid] -= ds

    if tid == 0:
      prox_need_shift_out[worldid] = True
      prox_skip_mask_out[worldid] = False
      outer_next = prox_outer_out[worldid] + 1
      prox_outer_out[worldid] = outer_next
      prox_shift_pending_out[worldid] = True
      prox_pass_start_niter_out[worldid] = solver_niter_in[worldid]
      if wp.static(not IS_NEWTON):
        ctx_done_out[worldid] = False
      if outer_next >= prox_maxiter_in[worldid] or (noslip_tol > 0.0 and imp < 10.0 * noslip_tol):
        prox_tol_out[worldid] = opt_tol
      else:
        prox_tol_out[worldid] = wp.max(opt_tol, wp.min(0.1 * imp, 1e-3))

  return kernel


@wp.kernel(grid_stride=True)
def _prox_newton_post_shift_done(
  # Model:
  opt_tolerance: wp.array[float],
  # In:
  ctx_inertia_scale_in: wp.array[float],
  ctx_grad_dot_in: wp.array[float],
  ctx_newton_decrement_in: wp.array[float],
  prox_need_shift_in: wp.array[bool],
  # Out:
  ctx_done_out: wp.array[bool],
  nsolving_out: wp.array[int],
  prox_tol_out: wp.array[float],
):
  worldid = wp.tid()
  if prox_need_shift_in[worldid]:
    tol = prox_tol_out[worldid]
    opt_tol = opt_tolerance[worldid % opt_tolerance.shape[0]]
    scale = ctx_inertia_scale_in[worldid]
    grad_norm = scale * wp.sqrt(ctx_grad_dot_in[worldid])
    dec = 0.5 * scale * wp.max(0.0, ctx_newton_decrement_in[worldid])
    done = (grad_norm < tol) and (dec < tol)
    if done and tol > opt_tol:
      tol = opt_tol
      prox_tol_out[worldid] = tol
      done = (grad_norm < tol) and (dec < tol)
    ctx_done_out[worldid] = done
  else:
    done = ctx_done_out[worldid]
  if not done:
    wp.atomic_add(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


def _prox_outer_pass(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext,
  pctx: _ProximalContext,
  nsolving: wp.array[int],
):
  is_newton = not _use_cg(m)
  det_atomics = bool(m.opt.deterministic & types.DeterminismType.ATOMICS)
  mask_sleep = _hold_sleeping(m)
  incremental = _use_incremental(m, ctx)

  if m.opt.iterations != 0 and m.opt.graph_conditional:
    wp.capture_while(
      nsolving,
      while_body=_solver_iteration,
      m=m,
      d=d,
      ctx=ctx,
      nsolving=nsolving,
      tolerance=pctx.tol,
      proximal=True,
    )
  else:
    for _ in range(m.opt.iterations):
      _solver_iteration(m, d, ctx, nsolving, tolerance=pctx.tol, proximal=True)

  wp.launch(
    _prox_post_pass_stage1,
    dim=d.nworld,
    inputs=[m.opt.iterations, d.solver_niter, pctx.maxiter, pctx.outer, pctx.pass_start_niter],
    outputs=[
      pctx.outer_done,
      pctx.shift_pending,
      pctx.skip_mask,
      pctx.need_commit,
      pctx.check_shift,
      pctx.outer_nsolving,
    ],
  )

  if d.njmax > 0:
    wp.launch(
      _prox_revert_and_commit,
      dim=(d.nworld, d.njmax),
      inputs=[d.ne, d.nefc, d.njmax, pctx.skip_mask, pctx.need_commit, pctx.new_shift],
      outputs=[ctx.Jaref, pctx.shift],
    )

  # Restore consistent constraint forces and gradient for reverted worlds.
  reverted_ctx = dataclasses.replace(ctx, done=pctx.skip_mask)
  _update_constraint(m, d, reverted_ctx, track_changes=False, stable_fast=False)
  if incremental:
    # All worlds exited the inner loop (ctx.done == True), so overwriting search_unchanged is safe.
    wp.launch(
      _update_gradient_zero_grad_dot(False),
      dim=d.nworld,
      inputs=[d.nefc, ctx.alpha, pctx.skip_mask],
      outputs=[ctx.grad_dot, ctx.newton_decrement, ctx.grad_scale, ctx.search_unchanged],
    )
    wp.launch(
      _update_gradient_grad(False, mask_sleep, det_atomics),
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake, d.qfrc_smooth, d.qfrc_constraint, d.efc.Ma, d.nefc, pctx.skip_mask],
      outputs=[ctx.grad, ctx.grad_dot],
    )

  wp.launch_tiled(
    _prox_step_shift_tiled(is_newton, incremental),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.opt.tolerance,
      m.opt.noslip_tolerance,
      m.opt.integrator,
      d.solver_niter,
      d.ne,
      d.nf,
      d.nefc,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.force,
      d.efc.state,
      d.naconmax,
      d.njmax,
      d.nacon,
      ctx.inertia_scale,
      ctx.grad,
      ctx.grad_dot,
      ctx.Mgrad,
      ctx.newton_decrement,
      pctx.maxiter,
      pctx.check_shift,
      pctx.shift,
    ],
    outputs=[
      ctx.Jaref,
      ctx.done,
      pctx.new_shift,
      pctx.tol,
      pctx.outer,
      pctx.outer_done,
      pctx.shift_pending,
      pctx.pass_start_niter,
      pctx.need_shift,
      pctx.skip_mask,
      pctx.outer_nsolving,
    ],
    block_dim=m.block_dim.linesearch_iterative,
  )

  # Re-evaluate constraints, gradient, and Hessian/preconditioner for shifted and polish worlds.
  if incremental:
    wp.launch(
      _zero_change_counters,
      dim=d.nworld,
      outputs=[ctx.quad_changed_count, ctx.state_changed_count],
    )
  shifted_ctx = dataclasses.replace(ctx, done=pctx.skip_mask)
  _update_constraint(m, d, shifted_ctx, track_changes=incremental, stable_fast=False)
  if incremental:
    # Continuing incremental-Newton worlds have skip_mask == False, so skipped worlds are done.
    _update_gradient_incremental(m, d, shifted_ctx, stable_fast=False)
  else:
    _update_gradient(m, d, shifted_ctx)

  nsolving.zero_()
  if is_newton:
    wp.launch(
      _prox_newton_post_shift_done,
      dim=d.nworld,
      inputs=[m.opt.tolerance, ctx.inertia_scale, ctx.grad_dot, ctx.newton_decrement, pctx.need_shift],
      outputs=[ctx.done, nsolving, pctx.tol],
    )
  else:
    wp.launch_tiled(
      _solve_init_search_cg_tiled(True),
      dim=d.nworld,
      inputs=[m.nv, m.opt.tolerance, m.opt.integrator, None, None, None, ctx.inertia_scale, None],
      outputs=[
        ctx.grad,
        None,
        ctx.Mgrad,
        ctx.search,
        ctx.search_dot,
        ctx.prev_grad,
        ctx.prev_Mgrad,
        ctx.done,
        nsolving,
        pctx.tol,
      ],
      block_dim=m.block_dim.solve_init_search_cg,
    )


@wp.kernel
def _prox_seed_efficiency(
  # Data in:
  nefc_in: wp.array[int],
  efc_D_in: wp.array2d[float],
  njmax_in: int,
  # In:
  eff_shift: wp.array2d[float],
  # Out:
  prox_shift_out: wp.array2d[float],
):
  worldid, efcid = wp.tid()
  if efcid >= wp.min(nefc_in[worldid], njmax_in):
    return
  s = eff_shift[worldid, efcid]
  if s != 0.0:
    D = efc_D_in[worldid, efcid]
    if D > 0.0:
      prox_shift_out[worldid, efcid] = math.safe_div(s, D)


def _solve_proximal(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext,
  nsolving: wp.array[int],
  eff_shift: Optional[wp.array2d[float]] = None,
):
  """Proximal primal NoSlip outer loop inside _solve (matches C mj_solPrimal)."""
  pctx = _ProximalContext(
    shift=wp.zeros((d.nworld, d.njmax), dtype=float),
    new_shift=wp.empty((d.nworld, d.njmax), dtype=float),
    tol=wp.empty((d.nworld,), dtype=float),
    maxiter=wp.empty((d.nworld,), dtype=int),
    outer=wp.zeros((d.nworld,), dtype=int),
    outer_done=wp.zeros((d.nworld,), dtype=bool),
    shift_pending=wp.zeros((d.nworld,), dtype=bool),
    pass_start_niter=wp.zeros((d.nworld,), dtype=int),
    skip_mask=wp.ones((d.nworld,), dtype=bool),
    need_commit=wp.zeros((d.nworld,), dtype=bool),
    check_shift=wp.zeros((d.nworld,), dtype=bool),
    need_shift=wp.zeros((d.nworld,), dtype=bool),
    outer_nsolving=wp.full(shape=(1,), value=d.nworld, dtype=int),
  )
  # d.efc.aref already includes +R*shift from actuator efficiency; seed pctx.shift with it
  # so the proximal fixed point cancels that offset and enforces J*qacc = aref_0
  if eff_shift is not None:
    wp.launch(
      _prox_seed_efficiency,
      dim=(d.nworld, d.njmax),
      inputs=[d.nefc, d.efc.D, d.njmax, eff_shift],
      outputs=[pctx.shift],
    )
  is_newton = not _use_cg(m)

  wp.launch_tiled(
    _prox_init_tiled(is_newton),
    dim=d.nworld,
    inputs=[
      m.opt.tolerance,
      m.opt.iterations,
      m.opt.noslip_iterations,
      d.ne,
      d.nf,
      d.nefc,
      d.efc.type,
      d.njmax,
      ctx.inertia_scale,
      ctx.grad_dot,
      ctx.newton_decrement,
    ],
    outputs=[ctx.done, nsolving, pctx.maxiter, pctx.tol],
    block_dim=m.block_dim.linesearch_iterative,
  )

  if not is_newton:
    wp.launch_tiled(
      _solve_init_search_cg_tiled(False),
      dim=d.nworld,
      inputs=[m.nv, m.opt.tolerance, m.opt.integrator, None, None, None, ctx.inertia_scale, None],
      outputs=[ctx.grad, None, ctx.Mgrad, ctx.search, ctx.search_dot, ctx.prev_grad, ctx.prev_Mgrad, ctx.done, nsolving, None],
      block_dim=m.block_dim.solve_init_search_cg,
    )

  if m.opt.graph_conditional:
    wp.capture_while(
      pctx.outer_nsolving,
      while_body=_prox_outer_pass,
      m=m,
      d=d,
      ctx=ctx,
      pctx=pctx,
      nsolving=nsolving,
    )
  else:
    # A polish pass does not increment outer, and a subsequent shift can raise tol above opt_tol,
    # so up to 2 * noslip_iterations + 2 interleaved passes can occur without graph conditionals.
    for _ in range(2 * m.opt.noslip_iterations + 2):
      _prox_outer_pass(m, d, ctx, pctx, nsolving)


def efficiency_begin(
  m: types.Model,
  d: types.Data,
  *,
  ctx: Optional[SolverContext] = None,
  efm_con: Optional[tuple] = None,
  recompute_qacc_smooth: bool = True,
  shift_aref: bool = True,
  shift_force: bool = False,
  sph_state: Optional[sph.SphState] = None,
) -> Optional[constraint.EfficiencyState]:
  """Refreshes actuator-efficiency bounds, shifts inputs, and recomputes qacc_smooth if needed."""
  state = constraint.efficiency_shift(m, d, shift_qfrc=True, shift_aref=shift_aref, shift_force=shift_force)
  if state is None:
    return None
  if recompute_qacc_smooth:
    state.save_qacc_smooth = wp.clone(d.qacc_smooth)
    if m.opt.integrator == types.IntegratorType.DISCRETE:
      if use_eff_solve_newton(m, d, has_efm_con=efm_con is not None):
        eff_solve_newton(m, d, d.qacc_smooth, efm_con=efm_con, ctx=ctx, sph_state=sph_state)
      else:
        derivative.eff_solve(m, d, d.qacc_smooth, efm_con=efm_con, sph_state=sph_state)
    else:
      smooth.solve_m(m, d, d.qacc_smooth, d.qfrc_smooth)
  return state


def efficiency_end(
  m: types.Model,
  d: types.Data,
  state: constraint.EfficiencyState,
  *,
  restore_aref: bool = True,
  restore_qacc_smooth: bool = True,
):
  """Restores unshifted fields and maps friction forces back to physical space."""
  constraint.efficiency_restore(m, d, state, restore_aref=restore_aref, restore_qacc_smooth=restore_qacc_smooth)


@event_scope
def solve(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext | None = None,
  skip: wp.array | None = None,
  qfrc_smooth_eff_ready: bool = False,
  efm_con: Optional[tuple] = None,
  qacc_smooth_valid: wp.array | None = None,
  sph_state: Optional[sph.SphState] = None,
  eff_state: Optional[constraint.EfficiencyState] = None,
):
  constraint.capstan_tref_refresh(m, d)
  if m.nv == 0:
    d.solver_niter.fill_(0)
    return

  # the island solver where make_constraint wrote island rows (see island.island_rows); sleeping
  # islands are skipped, and make_constraint found the islands sleep() reads
  if d.njmax > 0 and island.rows_in_island_order(d):
    if skip is not None or efm_con is not None or not island.island_rows(m):
      raise ValueError("Rows in island order need the options make_constraint wrote them with, and no skip or efm_con.")
    own_eff = eff_state is None
    if own_eff:
      eff_state = efficiency_begin(
        m, d, ctx=ctx, recompute_qacc_smooth=not smooth.skip_qacc_smooth(m, d), sph_state=sph_state
      )
    _island_solver().solve(m, d)
    if own_eff and eff_state is not None:
      efficiency_end(m, d, eff_state)
    return

  use_pressure = _use_pressure(m)
  if use_pressure and m.opt.noslip_iterations > 0 and not (m.opt.enableflags & types.EnableBit.PRIMALNOSLIP):
    raise NotImplementedError("fluid restdensity is not supported with dual noslip (enable primalnoslip)")
  if d.njmax == 0 and not use_pressure:
    wp.copy(d.qacc, d.qacc_smooth)
    d.qfrc_constraint.zero_()
    support.mul_m(m, d, d.efc.Ma, d.qacc)
    d.solver_niter.fill_(0)
  else:
    own_eff = eff_state is None
    if own_eff:
      eff_state = efficiency_begin(
        m,
        d,
        ctx=ctx,
        efm_con=efm_con,
        recompute_qacc_smooth=qacc_smooth_valid is None and not smooth.skip_qacc_smooth(m, d),
        sph_state=sph_state,
      )
      if eff_state is not None:
        qfrc_smooth_eff_ready = False
    eff_shift = eff_state.shift if eff_state is not None else None
    _solve(
      m,
      d,
      ctx,
      skip=skip,
      qfrc_smooth_eff_ready=qfrc_smooth_eff_ready,
      efm_con=efm_con,
      qacc_smooth_valid=qacc_smooth_valid,
      sph_state=sph_state,
      eff_shift=eff_shift,
    )
    aref_restored = False
    if m.opt.noslip_iterations > 0 and not (m.opt.enableflags & types.EnableBit.PRIMALNOSLIP):
      if eff_state is not None and eff_state.save_aref is not None:
        # exclude the R*shift aref offset because dual noslip sets R = 0
        wp.copy(d.efc.aref, eff_state.save_aref)
        aref_restored = True
      _noslip(m, d, eff_shift=eff_shift)
    if own_eff and eff_state is not None:
      efficiency_end(m, d, eff_state, restore_aref=not aref_restored)

  if _hold_sleeping(m) and m.ntree > 1 and not (m.opt.disableflags & types.DisableBit.ISLAND):
    island.compute_island_mapping(m, d)


def _solve(
  m: types.Model,
  d: types.Data,
  ctx: SolverContext | None = None,
  skip: wp.array | None = None,
  qfrc_smooth_eff_ready: bool = False,
  efm_con: Optional[tuple] = None,
  qacc_smooth_valid: wp.array | None = None,
  sph_state: Optional[sph.SphState] = None,
  eff_shift: Optional[wp.array2d[float]] = None,
):
  """Finds forces that satisfy constraints."""
  if qacc_smooth_valid is not None and skip is None:
    raise ValueError("qacc_smooth_valid requires skip to be provided.")
  # (the on-chip tier solves every world, and has no proximal outer loop)
  proximal = (m.opt.enableflags & types.EnableBit.PRIMALNOSLIP) and m.opt.noslip_iterations > 0
  if m.opt.iterations != 0 and skip is None and not proximal and _megakernel_supported(m) and _megakernel_onchip(m, d):
    _solve_onchip(m, d, ctx)
    return

  if ctx is None:
    ctx = create_solver_context(m, d, inplace_cholesky=True, sph_state=sph_state)
  is_discrete = m.opt.integrator == types.IntegratorType.DISCRETE
  use_pressure = _use_pressure(m)
  use_cg = _use_cg(m)
  if is_discrete:
    d = dataclasses.replace(d, qfrc_smooth=_get_qfrc_smooth_eff(m, d, ctx, ready=qfrc_smooth_eff_ready))

    # effective-metric scratch for the solver iterations, which may run inside wp.capture_while
    if efm_con is not None:
      ctx.efm_con = efm_con
    if m.nflex and m.nflexvert and ctx.flex_scratch is None:
      ctx.flex_scratch = derivative.eff_mul_m_scratch(m, d)
    if sph_state is not None:
      ctx.sph_state = sph_state
    elif (not qfrc_smooth_eff_ready and m.has_flex_viscosity and not (m.opt.disableflags & types.DisableBit.DAMPER)) or (
      use_pressure
    ):
      if ctx.sph_state is None:
        ctx.sph_state = sph.sph_build_state(m, d)
      else:
        sph.sph_refresh_state(m, d, ctx.sph_state)
  elif use_pressure:
    if sph_state is not None:
      ctx.sph_state = sph_state
    elif ctx.sph_state is None:
      ctx.sph_state = sph.sph_build_state(m, d)
    else:
      sph.sph_refresh_state(m, d, ctx.sph_state)

  if use_pressure:
    if ctx.pressure is None:
      ctx.pressure = sph.alloc_pressure_context(m, d)
    sph.sph_prepare(m, d, ctx.sph_state, ctx.pressure, skip=skip)

  warmstart = not (m.opt.disableflags & types.DisableBit.WARMSTART)
  run_qacc_smooth = qacc_smooth_valid is None and (not smooth.skip_qacc_smooth(m, d))
  zero_efc_J_pad = (not use_cg) and m.opt.solver == types.SolverType.NEWTON and not m.is_sparse and d.njmax > 0 and m.nv > 0
  tile_size = min(d.njmax, types.TILE_SIZE_JTDAJ_DENSE) if zero_efc_J_pad else types.TILE_SIZE_JTDAJ_DENSE
  if skip is not None:
    if qacc_smooth_valid is not None:
      wp.launch(
        _solve_init_dof_skip_valid(warmstart, m.is_sparse),
        dim=(d.nworld, m.nv),
        inputs=[d.nefc, d.qacc_warmstart, d.qacc_smooth, skip, qacc_smooth_valid],
        outputs=[d.qacc, d.qfrc_constraint],
      )
    else:
      wp.launch(
        _solve_init_dof_skip(warmstart, m.is_sparse, run_qacc_smooth),
        dim=(d.nworld, m.nv),
        inputs=[d.nefc, d.qacc_warmstart, d.qacc_smooth, skip],
        outputs=[d.qacc, d.qfrc_constraint],
      )
  else:
    wp.launch(
      _solve_init_dof(warmstart, m.is_sparse, run_qacc_smooth, zero_efc_J_pad, tile_size),
      dim=(d.nworld, m.nv_pad if zero_efc_J_pad else m.nv),
      inputs=[d.nefc, d.qacc_warmstart, d.qacc_smooth, d.njmax],
      outputs=[d.qacc, d.qfrc_constraint, d.efc.J],
    )
  if use_pressure and warmstart and run_qacc_smooth:
    wp.launch(
      _pressure_init_qacc_warmstart(skip is not None),
      dim=(d.nworld, m.nv),
      inputs=[d.qacc_warmstart, ctx.pressure.active_world, skip if skip is not None else d.nefc],
      outputs=[d.qacc],
    )
  if _hold_sleeping(m):
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[d.qacc],
    )
  # TODO(team): extend _warmstart_best to non-discrete integrators
  if warmstart and run_qacc_smooth and (is_discrete or use_pressure):
    _warmstart_best(m, d, ctx, skip)

  # context
  init_context(m, d, ctx, grad=False, skip=skip)

  if ctx.nsolving is not None:
    nsolving = ctx.nsolving
    nsolving.fill_(d.nworld)
  else:
    nsolving = wp.full(shape=(1,), value=d.nworld, dtype=int)
  if skip is not None:
    wp.launch(
      _solve_skip_nsolving,
      dim=d.nworld,
      inputs=[skip],
      outputs=[nsolving],
    )
  if run_qacc_smooth:
    if use_pressure:
      wp.launch(
        _solve_skip_empty_efc_pressure,
        dim=d.nworld,
        inputs=[d.nefc, ctx.pressure.active_world],
        outputs=[ctx.done, nsolving],
      )
    else:
      wp.launch(
        _solve_skip_empty_efc,
        dim=d.nworld,
        inputs=[d.nefc],
        outputs=[ctx.done, nsolving],
      )
  elif qacc_smooth_valid is not None:
    if use_pressure:
      wp.launch(
        _solve_skip_empty_efc_valid_pressure,
        dim=d.nworld,
        inputs=[d.nefc, qacc_smooth_valid, ctx.pressure.active_world],
        outputs=[ctx.done, nsolving],
      )
    else:
      wp.launch(
        _solve_skip_empty_efc_valid,
        dim=d.nworld,
        inputs=[d.nefc, qacc_smooth_valid],
        outputs=[ctx.done, nsolving],
      )
  proximal = bool((m.opt.enableflags & types.EnableBit.PRIMALNOSLIP) and m.opt.noslip_iterations > 0)
  diag_prec = None if proximal else _cg_diag_prec(m, d, ctx)
  if diag_prec is None:
    _update_gradient(m, d, ctx)

  if skip is not None and _use_incremental(m, ctx):
    # A new solve computes a new search direction: invalidate the mv/jv reuse
    # left over from the previous solve.
    ctx.search_unchanged.zero_()

  if proximal:
    _solve_proximal(m, d, ctx, nsolving, eff_shift=eff_shift)
  else:
    # CG search = -Mgrad
    if use_cg:
      wp.launch_tiled(
        _solve_init_search_cg_tiled(False, diag_prec is not None),
        dim=d.nworld,
        inputs=[
          m.nv,
          m.opt.tolerance,
          m.opt.integrator,
          d.qfrc_smooth,
          d.qfrc_constraint,
          d.efc.Ma,
          ctx.inertia_scale,
          diag_prec,
        ],
        outputs=[
          ctx.grad,
          ctx.grad_dot,
          ctx.Mgrad,
          ctx.search,
          ctx.search_dot,
          ctx.prev_grad,
          ctx.prev_Mgrad,
          ctx.done,
          nsolving,
          None,
        ],
        block_dim=m.block_dim.solve_init_search_cg,
      )
    elif m.opt.solver == types.SolverType.NEWTON and is_discrete and skip is not None:
      wp.launch(
        _solve_init_done_newton,
        dim=d.nworld,
        inputs=[m.opt.tolerance, ctx.inertia_scale, ctx.grad_dot, ctx.newton_decrement],
        outputs=[ctx.done, nsolving],
      )
    if (
      m.opt.iterations != 0
      and _megakernel_supported(m)
      # as the launches per phase, the megakernel follows the context
      and not (m.is_sparse and m.opt.cone == types.ConeType.ELLIPTIC and ctx.cone_ids is None)
    ):
      nblocks = d.nworld
      if not _megakernel_from_start(m):
        # Launch per phase while more worlds are solving than the megakernel holds resident: there
        # the separate kernels keep more warps in flight. The loop then runs the rest, and no world
        # waits for the slowest one. The first round is always per phase.
        capacity = _megakernel_capacity(m, d, ctx) if m.opt.graph_conditional else d.nworld
        if capacity < d.nworld:
          waiting = wp.zeros(1, dtype=int)
          _megakernel_round(m, d, ctx, nsolving, waiting, capacity)
          wp.capture_while(
            waiting, while_body=_megakernel_round, m=m, d=d, ctx=ctx, nsolving=nsolving, waiting=waiting, capacity=capacity
          )
          nblocks = capacity
        else:
          _solver_iteration(m, d, ctx, nsolving)
      _solve_megakernel_launch(m, d, ctx, nsolving, nblocks)
    elif m.opt.iterations != 0 and m.opt.graph_conditional:
      # Note: the iteration kernel (indicated by while_body) is repeatedly launched
      # as long as condition_iteration is not zero.
      # condition_iteration is a warp array of size 1 and type int, it counts the number
      # of worlds that are not converged, it becomes 0 when all worlds are converged.
      # When the number of iterations reaches m.opt.iterations, solver_niter
      # becomes zero and all worlds are marked as converged to avoid an infinite loop.
      # note: we only launch the iteration kernel if everything is not done
      wp.capture_while(nsolving, while_body=_solver_iteration, m=m, d=d, ctx=ctx, nsolving=nsolving)
    else:
      # This branch is mostly for when JAX is used as it is currently not compatible
      # with CUDA graph conditional.
      # It should be removed when JAX becomes compatible.
      for _ in range(m.opt.iterations):
        _solver_iteration(m, d, ctx, nsolving)

  # Recover qfrc_constraint:
  # the fast path leaves it stale, and the per-iteration zeroing wiped it for
  # worlds that converged early.
  if _use_incremental(m, ctx):
    if skip is not None:
      wp.launch(
        _qfrc_constraint_from_grad_skip,
        dim=(d.nworld, m.nv),
        inputs=[d.nefc, d.qfrc_smooth, d.efc.Ma, ctx.grad, ctx.grad_scale, skip],
        outputs=[d.qfrc_constraint],
      )
    else:
      wp.launch(
        _qfrc_constraint_from_grad,
        dim=(d.nworld, m.nv),
        inputs=[d.nefc, d.qfrc_smooth, d.efc.Ma, ctx.grad, ctx.grad_scale],
        outputs=[d.qfrc_constraint],
      )
  if _hold_sleeping(m):
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[d.qacc],
    )
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[d.qfrc_constraint],
    )


def _mul_m(m: types.Model, d: types.Data, ctx: SolverContext | InverseContext, res, vec, skip):
  """M @ vec, in the effective metric for the discrete integrator."""
  if m.opt.integrator == types.IntegratorType.DISCRETE:
    derivative.eff_mul_m(
      m, d, res, vec, skip=skip, efm_con=ctx.efm_con, flex_scratch=ctx.flex_scratch, sph_state=ctx.sph_state
    )
    return
  support.mul_m(m, d, res, vec, skip=skip)
  # not for inverse dynamics, which takes the rows as they are (as mj_invConstraint)
  if isinstance(ctx, SolverContext) and _hold_sleeping(m):
    # the frozen M of sleeping trees must not reach the sums over all DOFs
    wp.launch(derivative.zero_sleeping_dofs, dim=(d.nworld, m.nv), inputs=[m.dof_treeid, d.tree_awake], outputs=[res])


@cache_kernel
def _noslip_minv_jt(is_sparse: bool, sleep: bool):
  IS_SPARSE = is_sparse
  SLEEP = sleep

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    dof_treeid: wp.array[int],
    tree_dofnum: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    M_colind: wp.array[int],
    qLD_block_total: int,
    qLD_block_adr: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    qLD_in: wp.array2d[float],
    qLDiagInv_in: wp.array2d[float],
    tree_awake_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # Out:
    noslip_Y_out: wp.array3d[float],
  ):
    """Y[efcid] = M^-1 J[efcid]'."""
    worldid, efcid = wp.tid()

    if efcid >= nefc_in[worldid]:
      return

    # load row of J, inactive (sleeping) dofs are frozen
    if wp.static(IS_SPARSE):
      for k in range(nv):
        noslip_Y_out[worldid, efcid, k] = 0.0
      rowadr = efc_J_rowadr_in[worldid, efcid]
      for k in range(efc_J_rownnz_in[worldid, efcid]):
        sparseid = rowadr + k
        colind = efc_J_colind_in[worldid, 0, sparseid]
        if wp.static(SLEEP):
          if tree_awake_in[worldid, dof_treeid[colind]] == 0:
            continue
        noslip_Y_out[worldid, efcid, colind] = efc_J_in[worldid, 0, sparseid]
    else:
      for k in range(nv):
        if wp.static(SLEEP):
          if tree_awake_in[worldid, dof_treeid[k]] == 0:
            noslip_Y_out[worldid, efcid, k] = 0.0
            continue
        noslip_Y_out[worldid, efcid, k] = efc_J_in[worldid, efcid, k]

    # solve per kinematic tree with its block of qLD, skipping trees where the row is zero
    y = noslip_Y_out[worldid, efcid]
    L = qLD_in[worldid]
    start = int(0)
    while start < nv:
      end = start + tree_dofnum[dof_treeid[start]]
      nonzero = bool(False)
      for i in range(start, end):
        if y[i] != 0.0:
          nonzero = True
          break
      if not nonzero:
        start = end
        continue

      factor_adr = qLD_block_adr[start]
      if factor_adr == types.Q_LD_BLOCK_COMPACT:
        # diagonal block: M = D
        for i in range(start, end):
          y[i] = y[i] * qLDiagInv_in[worldid, i]
      elif factor_adr == types.Q_LD_BLOCK_SPARSE:
        # sparse block, as in mj_solveLD: M = L'DL with L in the sparsity of M
        # backward substitution: L' z = J'
        for ii in range(start, end):
          i = start + end - 1 - ii
          yi = y[i]
          if yi != 0.0:
            rowadr = M_rowadr[i]
            for k in range(M_rownnz[i] - 1):
              colind = M_colind[rowadr + k]
              y[colind] = y[colind] - L[qLD_block_total + rowadr + k] * yi
        # forward substitution: L y = D^-1 z
        for i in range(start, end):
          rowadr = M_rowadr[i]
          val = y[i] * qLDiagInv_in[worldid, i]
          for k in range(M_rownnz[i] - 1):
            val -= L[qLD_block_total + rowadr + k] * y[M_colind[rowadr + k]]
          y[i] = val
      else:
        # dense block: M = L L' with L' row major at factor_adr
        size = end - start
        # forward substitution: L z = J'
        for i in range(size):
          val = y[start + i]
          for k in range(i):
            val -= L[factor_adr + k * size + i] * y[start + k]
          y[start + i] = val / L[factor_adr + i * size + i]
        # backward substitution: L' y = z
        for ii in range(size):
          i = size - 1 - ii
          val = y[start + i]
          for k in range(i + 1, size):
            val -= L[factor_adr + i * size + k] * y[start + k]
          y[start + i] = val / L[factor_adr + i * size + i]
      start = end

  return kernel


@wp.func
def _noslip_dot(
  # Model:
  nv: int,
  is_sparse: bool,
  # Data in:
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  # In:
  worldid: int,
  efcid: int,
  vec_in: wp.array[float],
) -> float:
  """Returns J[efcid] * vec."""
  res = float(0.0)
  if is_sparse:
    rowadr = efc_J_rowadr_in[worldid, efcid]
    for k in range(efc_J_rownnz_in[worldid, efcid]):
      sparseid = rowadr + k
      res += efc_J_in[worldid, 0, sparseid] * vec_in[efc_J_colind_in[worldid, 0, sparseid]]
  else:
    for k in range(nv):
      res += efc_J_in[worldid, efcid, k] * vec_in[k]
  return res


@wp.func
def _noslip_add(nv: int, vec_in: wp.array[float], scale: float, vec_out: wp.array[float]):
  """Adds scale * vec_in to vec_out."""
  if scale != 0.0:
    for k in range(nv):
      vec_out[k] += scale * vec_in[k]


# relative convergence tolerance on ||v||^2 for the QCQP solvers
_QCQP_TOL = 1.0e-6


@wp.func
def _qcqp2(Ain: types.mat55, bin: types.vec5, d: types.vec5, r: float):
  """Solves min 0.5 x' A x + x' b s.t.

  sum (x_i / d_i)^2 <= r^2 in 2 dimensions (mju_QCQP2).
  """
  # degenerate radius
  if not (r > 0.0):
    return types.vec5(0.0), False

  # scale A, b so that constraint becomes x' x <= r^2
  b1 = bin[0] * d[0]
  b2 = bin[1] * d[1]
  A11 = Ain[0, 0] * d[0] * d[0]
  A22 = Ain[1, 1] * d[1] * d[1]
  A12 = Ain[0, 1] * d[0] * d[1]

  # Newton iteration
  r2 = r * r
  la = float(0.0)
  v1 = float(0.0)
  v2 = float(0.0)
  active = bool(False)
  for _ in range(20):
    # det(A + la)
    det = (A11 + la) * (A22 + la) - A12 * A12

    # check SPD, with 1e-10 threshold
    if det < 1.0e-10:
      return types.vec5(0.0), False

    # P = inv(A + la)
    detinv = 1.0 / det
    P11 = (A22 + la) * detinv
    P22 = (A11 + la) * detinv
    P12 = -A12 * detinv

    # v = -P b
    v1 = -P11 * b1 - P12 * b2
    v2 = -P12 * b1 - P22 * b2

    # check for initial solution inside constraint set
    v1sq = v1 * v1
    v2sq = v2 * v2
    nrm2 = v1sq + v2sq
    if nrm2 <= r2:
      break

    # outside constraint set: solution is constrained, check for convergence
    active = True
    if nrm2 <= r2 * (1.0 + _QCQP_TOL):
      break

    # vPv = v' P v
    vPv = P11 * v1sq + 2.0 * P12 * v1 * v2 + P22 * v2sq

    # Newton step on 1/r - 1/||v||, exit if denominator underflows or no progress
    if not (vPv > 0.0):
      break
    la_new = la + (nrm2 / vPv) * ((wp.sqrt(nrm2) - r) / r)
    if not (la_new > la) or not wp.isfinite(la_new):
      break

    la = la_new

  # undo scaling
  return types.vec5(v1 * d[0], v2 * d[1], 0.0, 0.0, 0.0), active


@wp.func
def _qcqp3(Ain: types.mat55, bin: types.vec5, d: types.vec5, r: float):
  """Solves min 0.5 x' A x + x' b s.t.

  sum (x_i / d_i)^2 <= r^2 in 3 dimensions (mju_QCQP3).
  """
  # degenerate radius
  if not (r > 0.0):
    return types.vec5(0.0), False

  # scale A, b so that constraint becomes x' x <= r^2
  b1 = bin[0] * d[0]
  b2 = bin[1] * d[1]
  b3 = bin[2] * d[2]
  A11 = Ain[0, 0] * d[0] * d[0]
  A22 = Ain[1, 1] * d[1] * d[1]
  A33 = Ain[2, 2] * d[2] * d[2]
  A12 = Ain[0, 1] * d[0] * d[1]
  A13 = Ain[0, 2] * d[0] * d[2]
  A23 = Ain[1, 2] * d[1] * d[2]

  # Newton iteration
  r2 = r * r
  la = float(0.0)
  v1 = float(0.0)
  v2 = float(0.0)
  v3 = float(0.0)
  active = bool(False)
  for _ in range(20):
    # unscaled P
    P11 = (A22 + la) * (A33 + la) - A23 * A23
    P22 = (A11 + la) * (A33 + la) - A13 * A13
    P33 = (A11 + la) * (A22 + la) - A12 * A12
    P12 = A13 * A23 - A12 * (A33 + la)
    P13 = A12 * A23 - A13 * (A22 + la)
    P23 = A12 * A13 - A23 * (A11 + la)

    # det(A + la)
    det = (A11 + la) * P11 + A12 * P12 + A13 * P13

    # check SPD, with 1e-10 threshold
    if det < 1.0e-10:
      return types.vec5(0.0), False

    # final P
    detinv = 1.0 / det
    P11 *= detinv
    P22 *= detinv
    P33 *= detinv
    P12 *= detinv
    P13 *= detinv
    P23 *= detinv

    # v = -P b
    v1 = -P11 * b1 - P12 * b2 - P13 * b3
    v2 = -P12 * b1 - P22 * b2 - P23 * b3
    v3 = -P13 * b1 - P23 * b2 - P33 * b3

    # check for initial solution inside constraint set
    v1sq = v1 * v1
    v2sq = v2 * v2
    v3sq = v3 * v3
    nrm2 = v1sq + v2sq + v3sq
    if nrm2 <= r2:
      break

    # outside constraint set: solution is constrained, check for convergence
    active = True
    if nrm2 <= r2 * (1.0 + _QCQP_TOL):
      break

    # vPv = v' P v
    vPv = P11 * v1sq + P22 * v2sq + P33 * v3sq + 2.0 * (P12 * v1 * v2 + P13 * v1 * v3 + P23 * v2 * v3)

    # Newton step on 1/r - 1/||v||, exit if denominator underflows or no progress
    if not (vPv > 0.0):
      break
    la_new = la + (nrm2 / vPv) * ((wp.sqrt(nrm2) - r) / r)
    if not (la_new > la) or not wp.isfinite(la_new):
      break

    la = la_new

  # undo scaling
  return types.vec5(v1 * d[0], v2 * d[1], v3 * d[2], 0.0, 0.0), active


@wp.func
def _chol_solve5(L: types.mat55, b: types.vec5) -> types.vec5:
  """Solves L L' x = b in 5 dimensions (mju_cholSolve)."""
  # constant loop bounds let Warp unroll the loops and keep L and x in registers
  x = types.vec5(0.0)
  for i in range(5):
    val = b[i]
    for k in range(i):
      val -= L[i, k] * x[k]
    x[i] = val / L[i, i]
  for i in range(4, -1, -1):
    val = x[i]
    for k in range(4, i, -1):
      val -= L[k, i] * x[k]
    x[i] = val / L[i, i]
  return x


@wp.func
def _qcqp5(Ain: types.mat55, bin: types.vec5, d: types.vec5, r: float):
  """Solves min 0.5 x' A x + x' b s.t.

  sum (x_i / d_i)^2 <= r^2 in 5 dimensions (mju_QCQP).
  """
  # constant loop bounds let Warp unroll the loops and keep A and Ala in registers

  # degenerate radius
  if not (r > 0.0):
    return types.vec5(0.0), False

  # scale A, b so that constraint becomes x' x <= r^2
  b = wp.cw_mul(bin, d)
  A = types.mat55()
  for i in range(5):
    for j in range(5):
      A[i, j] = Ain[i, j] * d[i] * d[j]

  # Newton iteration
  r2 = r * r
  res = types.vec5(0.0)
  la = float(0.0)
  active = bool(False)
  for _ in range(20):
    # make A + la
    Ala = A
    for i in range(5):
      Ala[i, i] = A[i, i] + la

    # factorize, check rank with 1e-10 threshold (mju_cholFactor)
    for j in range(5):
      diag = Ala[j, j]
      for k in range(j):
        diag -= Ala[j, k] * Ala[j, k]
      if diag < 1.0e-10:
        return types.vec5(0.0), False
      diag = wp.sqrt(diag)
      Ala[j, j] = diag
      for i in range(4, j, -1):
        val = Ala[i, j]
        for k in range(j):
          val -= Ala[i, k] * Ala[j, k]
        Ala[i, j] = val / diag

    # res = -Ala \ b
    res = -_chol_solve5(Ala, b)

    # check for initial solution inside constraint set
    nrm2 = wp.dot(res, res)
    if nrm2 <= r2:
      break

    # outside constraint set: solution is constrained, check for convergence
    active = True
    if nrm2 <= r2 * (1.0 + _QCQP_TOL):
      break

    # vPv = b' Ala^-3 b
    tmp = _chol_solve5(Ala, res)
    vPv = wp.dot(res, tmp)

    # Newton step on 1/r - 1/||v||, exit if denominator underflows or no progress
    if not (vPv > 0.0):
      break
    la_new = la + (nrm2 / vPv) * ((wp.sqrt(nrm2) - r) / r)
    if not (la_new > la) or not wp.isfinite(la_new):
      break

    la = la_new

  # undo scaling
  return wp.cw_mul(res, d), active


# rounding a new force to float32 moves the cost by ~eps * |force * gradient|
_NOSLIP_NOISE_EPS = 8.0 * 1.1920929e-07  # 8 * float32 eps


@wp.func
def _noslip_pyramidal(
  # Model:
  nv: int,
  is_sparse: bool,
  # Data in:
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  efc_aref_in: wp.array2d[float],
  # In:
  sleep: bool,
  worldid: int,
  efcid: int,
  noslip_Y_in: wp.array2d[float],
  noslip_A_in: wp.array2d[types.vec5],
  # Data out:
  qacc_out: wp.array2d[float],
  efc_force_out: wp.array2d[float],
) -> float:
  """Updates a pair of opposing pyramid edges, returns the cost change."""
  efcid1 = efcid + 1

  # A submatrix
  A0 = noslip_A_in[worldid, efcid]
  A00 = A0[0]
  A01 = A0[1]
  A11 = noslip_A_in[worldid, efcid1][0]

  # rows without active (awake) dofs
  if sleep and A00 == 0.0 and A11 == 0.0:
    return 0.0

  # clamp diagonal
  A00 = wp.max(1.0e-10, A00)
  A11 = wp.max(1.0e-10, A11)

  # residual
  qacc = qacc_out[worldid]
  res0 = (
    _noslip_dot(nv, is_sparse, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, qacc)
    - efc_aref_in[worldid, efcid]
  )
  res1 = (
    _noslip_dot(nv, is_sparse, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid1, qacc)
    - efc_aref_in[worldid, efcid1]
  )

  oldforce0 = efc_force_out[worldid, efcid]
  oldforce1 = efc_force_out[worldid, efcid1]

  # b subvector + A_rest f_rest
  bc0 = res0 - (A00 * oldforce0 + A01 * oldforce1)
  bc1 = res1 - (A01 * oldforce0 + A11 * oldforce1)

  # f0 = mid + y, f1 = mid - y
  mid = 0.5 * (oldforce0 + oldforce1)

  # K1 = A00 + A11 - 2 A01, K0 = mid (A00 - A11) + b0 - b1
  K1 = A00 + A11 - A01 - A01
  K0 = mid * (A00 - A11) + bc0 - bc1

  force0 = float(mid)
  force1 = float(mid)

  # guard against A == 0, otherwise minimize over y in [-mid, mid]
  if K1 >= types.MJ_MINVAL:
    y = -K0 / K1
    if y < -mid:
      force0 = 0.0
      force1 = 2.0 * mid
    elif y > mid:
      force0 = 2.0 * mid
      force1 = 0.0
    else:
      force0 = mid + y
      force1 = mid - y

  # cost change, restore force if positive
  delta0 = force0 - oldforce0
  delta1 = force1 - oldforce1
  Adelta0 = A00 * delta0 + A01 * delta1
  Adelta1 = A01 * delta0 + A11 * delta1
  change = 0.5 * (delta0 * Adelta0 + delta1 * Adelta1)
  change += delta0 * res0 + delta1 * res1
  noise = wp.abs(force0 * (res0 + Adelta0)) + wp.abs(force1 * (res1 + Adelta1))
  if change > 1.0e-10 + _NOSLIP_NOISE_EPS * noise:
    return 0.0

  efc_force_out[worldid, efcid] = force0
  efc_force_out[worldid, efcid1] = force1
  if delta0 != 0.0 or delta1 != 0.0:
    Y0 = noslip_Y_in[efcid]
    Y1 = noslip_Y_in[efcid1]
    for k in range(nv):
      qacc[k] += delta0 * Y0[k] + delta1 * Y1[k]

  return change


@wp.func
def _noslip_elliptic(
  # Model:
  nv: int,
  is_sparse: bool,
  # Data in:
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  efc_aref_in: wp.array2d[float],
  # In:
  sleep: bool,
  worldid: int,
  efcid: int,
  dim: int,
  friction: types.vec5,
  noslip_Y_in: wp.array2d[float],
  noslip_A_in: wp.array2d[types.vec5],
  # Data out:
  qacc_out: wp.array2d[float],
  efc_force_out: wp.array2d[float],
) -> float:
  """Updates the frictional rows of an elliptic contact, returns the cost change."""
  n = dim - 1

  # A submatrix (upper triangle is precomputed)
  Ac = types.mat55()
  Adiag = float(0.0)
  for k in range(n):
    Ak = noslip_A_in[worldid, efcid + 1 + k]
    Adiag += Ak[k]
    for l in range(k, n):
      Ac[k, l] = Ak[l]
      Ac[l, k] = Ak[l]

  # rows without active (awake) dofs
  if sleep and Adiag == 0.0:
    return 0.0

  # residual, old force, clamp diagonal
  qacc = qacc_out[worldid]
  res = types.vec5(0.0)
  oldforce = types.vec5(0.0)
  for k in range(n):
    rowk = efcid + 1 + k
    res[k] = (
      _noslip_dot(nv, is_sparse, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, rowk, qacc)
      - efc_aref_in[worldid, rowk]
    )
    oldforce[k] = efc_force_out[worldid, rowk]
    Ac[k, k] = wp.max(1.0e-10, Ac[k, k])

  # b subvector + A_rest f_rest
  bc = types.vec5(0.0)
  for k in range(n):
    val = res[k]
    for l in range(n):
      val -= Ac[k, l] * oldforce[l]
    bc[k] = val

  # guard for normal force == 0, otherwise QCQP
  normal = efc_force_out[worldid, efcid]
  force = types.vec5(0.0)
  if normal >= types.MJ_MINVAL:
    active = bool(False)
    if n == 2:
      force, active = _qcqp2(Ac, bc, friction, normal)
    elif n == 3:
      force, active = _qcqp3(Ac, bc, friction, normal)
    else:
      force, active = _qcqp5(Ac, bc, friction, normal)

    # on constraint: put force on ellipsoid, in case QCQP is approximate
    if active:
      s = float(0.0)
      for k in range(n):
        fk = math.safe_div(force[k], friction[k])
        s += fk * fk
      scl = wp.sqrt(normal * normal / wp.max(types.MJ_MINVAL, s))
      for k in range(n):
        force[k] = force[k] * scl

  # cost change, restore force if positive
  delta = types.vec5(0.0)
  for k in range(n):
    delta[k] = force[k] - oldforce[k]
  change = float(0.0)
  noise = float(0.0)
  for k in range(n):
    Adelta = float(0.0)
    for l in range(n):
      Adelta += Ac[k, l] * delta[l]
    change += 0.5 * delta[k] * Adelta + delta[k] * res[k]
    noise += wp.abs(force[k] * (res[k] + Adelta))
  if change > 1.0e-10 + _NOSLIP_NOISE_EPS * noise:
    return 0.0

  for k in range(n):
    efc_force_out[worldid, efcid + 1 + k] = force[k]
  for i in range(nv):
    dqacc = float(0.0)
    for k in range(n):
      dqacc += delta[k] * noslip_Y_in[efcid + 1 + k, i]
    qacc[i] += dqacc

  return change


@cache_kernel
def _noslip_delassus(is_sparse: bool):
  IS_SPARSE = is_sparse

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    # Data in:
    nefc_in: wp.array[int],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # In:
    noslip_Y_in: wp.array3d[float],
    # Out:
    noslip_A_out: wp.array2d[types.vec5],
  ):
    """Diagonal blocks of A = J M^-1 J' for the frictional rows.

    Dry friction: A[efcid][0] = A_ii. Pyramidal: A[efcid][0] = A_ii and, for the first edge of a
    pair of opposing edges, A[efcid][1] = A_i,i+1. Elliptic: for frictional row k of a contact,
    A[efcid][l] = A_kl for l >= k.
    """
    worldid, efcid = wp.tid()
    nefc = wp.min(nefc_in[worldid], noslip_Y_in.shape[1])

    if efcid >= nefc:
      return

    efc_type = efc_type_in[worldid, efcid]
    Y = noslip_Y_in[worldid]
    A = types.vec5(0.0)

    if efc_type == int(types.ConstraintType.FRICTION_DOF) or efc_type == int(types.ConstraintType.FRICTION_TENDON):
      A[0] = _noslip_dot(nv, IS_SPARSE, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, Y[efcid])
    elif efc_type == int(types.ConstraintType.CONTACT_PYRAMIDAL):
      A[0] = _noslip_dot(nv, IS_SPARSE, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, Y[efcid])
      conid = efc_id_in[worldid, efcid]
      if (efcid - contact_efc_address_in[conid, 0]) % 2 == 0:
        Y1 = Y[efcid + 1]
        A[1] = _noslip_dot(nv, IS_SPARSE, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, Y1)
    elif efc_type == int(types.ConstraintType.CONTACT_ELLIPTIC):
      conid = efc_id_in[worldid, efcid]
      adr = contact_efc_address_in[conid, 0]
      n = contact_dim_in[conid] - 1
      k = efcid - adr - 1

      # skip the normal row
      if k < 0:
        return

      for l in range(k, n):
        Yl = Y[adr + 1 + l]
        A[l] = _noslip_dot(nv, IS_SPARSE, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, Yl)
    else:
      return

    noslip_A_out[worldid, efcid] = A

  return kernel


@cache_kernel
def _noslip_qacc_init(sleep: bool):
  SLEEP = sleep

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    tree_awake_in: wp.array2d[int],
    qacc_smooth_in: wp.array2d[float],
    efc_force_in: wp.array2d[float],
    njmax_in: int,
    # In:
    noslip_Y_in: wp.array3d[float],
    # Data out:
    qacc_out: wp.array2d[float],
  ):
    """Computes qacc = qacc_smooth + M^-1 J' force, the residual is A force + b = J qacc - aref."""
    worldid, dofid = wp.tid()
    nefc = wp.min(nefc_in[worldid], njmax_in)

    if nefc == 0:
      return

    # inactive (sleeping) dofs are frozen
    if wp.static(SLEEP):
      if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
        qacc_out[worldid, dofid] = 0.0
        return

    qacc = qacc_smooth_in[worldid, dofid]
    for efcid in range(nefc):
      qacc += noslip_Y_in[worldid, efcid, dofid] * efc_force_in[worldid, efcid]
    qacc_out[worldid, dofid] = qacc

  return kernel


@cache_kernel
def _noslip_solve(is_sparse: bool, sleep: bool, has_eff: bool = False):
  IS_SPARSE = is_sparse
  SLEEP = sleep

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    nv: int,
    opt_noslip_tolerance: wp.array[float],
    opt_noslip_iterations: int,
    # Data in:
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_aref_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    njmax_in: int,
    # In:
    noslip_Y_in: wp.array3d[float],
    noslip_A_in: wp.array2d[types.vec5],
    inertia_scale_in: wp.array[float],
    eff_shift: wp.array2d[float],
    # Data out:
    solver_niter_out: wp.array[int],
    qacc_out: wp.array2d[float],
    efc_force_out: wp.array2d[float],
  ):
    """Projected Gauss-Seidel sweeps over the frictional constraint rows."""
    worldid = wp.tid()
    nefc = wp.min(nefc_in[worldid], njmax_in)

    if nefc == 0:
      return

    noslip_Y = noslip_Y_in[worldid]
    qacc = qacc_out[worldid]
    efc_force = efc_force_out[worldid]

    scale = inertia_scale_in[worldid]
    tolerance = opt_noslip_tolerance[worldid % opt_noslip_tolerance.shape[0]]

    # main iteration
    niter = int(0)
    while niter < opt_noslip_iterations:
      improvement = float(0.0)

      # correct for cost change at iter 0
      if niter == 0:
        for efcid in range(nefc):
          efc_D = efc_D_in[worldid, efcid]
          if efc_D > 0.0:
            force = efc_force[efcid]
            if wp.static(has_eff):
              force -= eff_shift[worldid, efcid]
            improvement += 0.5 * force * force / efc_D

      # perform one sweep: dry friction
      for efcid in range(nefc):
        efc_type = efc_type_in[worldid, efcid]
        if efc_type != int(types.ConstraintType.FRICTION_DOF) and efc_type != int(types.ConstraintType.FRICTION_TENDON):
          continue

        # diagonal of A
        Adiag = noslip_A_in[worldid, efcid][0]

        # rows without active (awake) dofs
        if wp.static(SLEEP):
          if Adiag == 0.0:
            continue

        # residual
        res = _noslip_dot(nv, IS_SPARSE, efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, worldid, efcid, qacc)
        res -= efc_aref_in[worldid, efcid]

        Adiag = wp.max(types.MJ_MINVAL, Adiag)

        # unconstrained minimum, impose interval constraints
        oldforce = efc_force[efcid]
        frictionloss = efc_frictionloss_in[worldid, efcid]
        force = wp.clamp(oldforce - res / Adiag, -frictionloss, frictionloss)

        # add to improvement
        delta = force - oldforce
        improvement -= 0.5 * delta * delta * Adiag + delta * res

        efc_force[efcid] = force
        _noslip_add(nv, noslip_Y[efcid], delta, qacc)

      # perform one sweep: contact friction
      rowid = int(0)
      while rowid < nefc:
        efc_type = efc_type_in[worldid, rowid]
        if efc_type == int(types.ConstraintType.CONTACT_PYRAMIDAL):
          conid = efc_id_in[worldid, rowid]
          nrow = 2 * (contact_dim_in[conid] - 1)
          if rowid + nrow > nefc:
            break

          # loop over pairs of opposing pyramid edges
          for j in range(rowid, rowid + nrow, 2):
            improvement -= _noslip_pyramidal(
              nv,
              IS_SPARSE,
              efc_J_rownnz_in,
              efc_J_rowadr_in,
              efc_J_colind_in,
              efc_J_in,
              efc_aref_in,
              SLEEP,
              worldid,
              j,
              noslip_Y,
              noslip_A_in,
              qacc_out,
              efc_force_out,
            )
          rowid += nrow
        elif efc_type == int(types.ConstraintType.CONTACT_ELLIPTIC):
          conid = efc_id_in[worldid, rowid]
          dim = contact_dim_in[conid]
          if rowid + dim > nefc:
            break

          improvement -= _noslip_elliptic(
            nv,
            IS_SPARSE,
            efc_J_rownnz_in,
            efc_J_rowadr_in,
            efc_J_colind_in,
            efc_J_in,
            efc_aref_in,
            SLEEP,
            worldid,
            rowid,
            dim,
            contact_friction_in[conid],
            noslip_Y,
            noslip_A_in,
            qacc_out,
            efc_force_out,
          )
          rowid += dim
        else:
          rowid += 1

      # scale improvement, increment iteration count
      improvement *= scale
      niter += 1

      # terminate
      if improvement < tolerance:
        break

    solver_niter_out[worldid] += niter

  return kernel


@cache_kernel
def _noslip_qacc_qfrc(is_sparse: bool, sleep: bool):
  IS_SPARSE = is_sparse
  SLEEP = sleep

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    dof_treeid: wp.array[int],
    # Data in:
    nefc_in: wp.array[int],
    tree_awake_in: wp.array2d[int],
    qacc_smooth_in: wp.array2d[float],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_force_in: wp.array2d[float],
    njmax_in: int,
    # In:
    noslip_Y_in: wp.array3d[float],
    # Data out:
    qacc_out: wp.array2d[float],
    qfrc_constraint_out: wp.array2d[float],
  ):
    """Computes qacc = qacc_smooth + M^-1 J' force and qfrc_constraint = J' force."""
    worldid, dofid = wp.tid()
    nefc = wp.min(nefc_in[worldid], njmax_in)

    if nefc == 0:
      return

    # inactive (sleeping) dofs are frozen
    if wp.static(SLEEP):
      if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
        qacc_out[worldid, dofid] = 0.0
        qfrc_constraint_out[worldid, dofid] = 0.0
        return

    qacc = qacc_smooth_in[worldid, dofid]
    qfrc = float(0.0)
    for efcid in range(nefc):
      force = efc_force_in[worldid, efcid]
      if force == 0.0:
        continue
      qacc += noslip_Y_in[worldid, efcid, dofid] * force
      if wp.static(IS_SPARSE):
        rowadr = efc_J_rowadr_in[worldid, efcid]
        for k in range(efc_J_rownnz_in[worldid, efcid]):
          sparseid = rowadr + k
          if efc_J_colind_in[worldid, 0, sparseid] == dofid:
            qfrc += efc_J_in[worldid, 0, sparseid] * force
            break
      else:
        qfrc += efc_J_in[worldid, efcid, dofid] * force

    qacc_out[worldid, dofid] = qacc
    qfrc_constraint_out[worldid, dofid] = qfrc

  return kernel


@wp.kernel
def _noslip_state(
  # Model:
  opt_impratio_invsqrt: wp.array[float],
  # Data in:
  nefc_in: wp.array[int],
  contact_friction_in: wp.array[types.vec5],
  contact_dim_in: wp.array[int],
  contact_efc_address_in: wp.array2d[int],
  efc_type_in: wp.array2d[int],
  efc_id_in: wp.array2d[int],
  efc_frictionloss_in: wp.array2d[float],
  efc_force_in: wp.array2d[float],
  njmax_in: int,
  # Data out:
  efc_state_out: wp.array2d[int],
):
  """Dual constraint state."""
  worldid, efcid = wp.tid()
  nefc = wp.min(nefc_in[worldid], njmax_in)

  if efcid >= nefc:
    return

  efc_type = efc_type_in[worldid, efcid]
  force = efc_force_in[worldid, efcid]

  state = int(types.ConstraintState.QUADRATIC)
  if efc_type == int(types.ConstraintType.EQUALITY):
    state = int(types.ConstraintState.QUADRATIC)
  elif efc_type == int(types.ConstraintType.FRICTION_DOF) or efc_type == int(types.ConstraintType.FRICTION_TENDON):
    frictionloss = efc_frictionloss_in[worldid, efcid]
    if frictionloss == 0.0:
      state = int(types.ConstraintState.SATISFIED)
    elif force <= -frictionloss:
      state = int(types.ConstraintState.LINEARPOS)
    elif force >= frictionloss:
      state = int(types.ConstraintState.LINEARNEG)
  elif efc_type == int(types.ConstraintType.FRICTION_CAPSTAN):
    return
  elif efc_type == int(types.ConstraintType.CONTACT_ELLIPTIC):
    conid = efc_id_in[worldid, efcid]
    adr = contact_efc_address_in[conid, 0]
    dim = contact_dim_in[conid]
    friction = contact_friction_in[conid]
    mu = friction[0] * opt_impratio_invsqrt[worldid % opt_impratio_invsqrt.shape[0]]

    # map force to regular-cone space, N = normal, T = norm of tangent vector
    N = math.safe_div(efc_force_in[worldid, adr], mu)
    T = float(0.0)
    for j in range(1, dim):
      if adr + j < nefc:
        fj = math.safe_div(efc_force_in[worldid, adr + j], friction[j - 1])
        T += fj * fj
    T = wp.sqrt(T)

    state = int(types.ConstraintState.CONE)
    if mu * N >= T:
      state = int(types.ConstraintState.SATISFIED)
    elif N + mu * T <= 0.0:
      state = int(types.ConstraintState.QUADRATIC)
  elif force <= 0.0:
    state = int(types.ConstraintState.SATISFIED)

  efc_state_out[worldid, efcid] = state


@event_scope
def noslip(m: types.Model, d: types.Data):
  """Noslip solver: projected Gauss-Seidel over the frictional constraints.

  Post-processes the main solver result, keeping the non-frictional constraint forces fixed
  and re-solving the dof/tendon friction loss and contact friction forces with the
  unregularized Delassus operator J M^-1 J'. Updates efc.force, efc.state, qacc,
  qfrc_constraint, and efc.Ma. With sleeping enabled, inactive dofs stay frozen and
  constraint rows without active dofs are left unchanged.

  Args:
    m: The model containing kinematic and dynamic information (device).
    d: The data object containing the current state and output arrays (device).
  """
  if m.opt.integrator == types.IntegratorType.DISCRETE:
    raise NotImplementedError("noslip solver not implemented for the discrete integrator.")
  if m.ncap:
    raise NotImplementedError("dual noslip is not supported with capstan friction, use primalnoslip.")

  if d.njmax == 0 or m.nv == 0:
    return

  eff_state = efficiency_begin(m, d, shift_aref=False, shift_force=True)
  _noslip(m, d, eff_shift=eff_state.shift if eff_state is not None else None)
  if eff_state is not None:
    efficiency_end(m, d, eff_state, restore_aref=False)


def _noslip(m: types.Model, d: types.Data, eff_shift: Optional[wp.array2d[float]] = None):
  if m.opt.integrator == types.IntegratorType.DISCRETE:
    raise NotImplementedError("noslip solver not implemented for the discrete integrator.")
  if m.ncap:
    raise NotImplementedError("dual noslip is not supported with capstan friction, use primalnoslip.")

  noslip_Y = wp.empty((d.nworld, d.njmax, m.nv), dtype=float)
  noslip_A = wp.empty((d.nworld, d.njmax), dtype=types.vec5)
  inertia_scale = wp.empty((d.nworld,), dtype=float)

  sleep = bool(m.opt.enableflags & types.EnableBit.SLEEP)

  launch_inertia_scale(m, d.M, inertia_scale, d.tree_awake if sleep else None)
  wp.launch(
    _noslip_minv_jt(m.is_sparse, sleep),
    dim=(d.nworld, d.njmax),
    inputs=[
      m.nv,
      m.dof_treeid,
      m.tree_dofnum,
      m.M_rownnz,
      m.M_rowadr,
      m.M_colind,
      m.qLD_block_total,
      m.qLD_block_adr,
      d.nefc,
      d.qLD,
      d.qLDiagInv,
      d.tree_awake,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
    ],
    outputs=[noslip_Y],
  )
  wp.launch(
    _noslip_delassus(m.is_sparse),
    dim=(d.nworld, d.njmax),
    inputs=[
      m.nv,
      d.nefc,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      noslip_Y,
    ],
    outputs=[noslip_A],
  )
  wp.launch(
    _noslip_qacc_init(sleep),
    dim=(d.nworld, m.nv),
    inputs=[m.dof_treeid, d.nefc, d.tree_awake, d.qacc_smooth, d.efc.force, d.njmax, noslip_Y],
    outputs=[d.qacc],
  )
  wp.launch(
    _noslip_solve(m.is_sparse, sleep, eff_shift is not None),
    dim=d.nworld,
    inputs=[
      m.nv,
      m.opt.noslip_tolerance,
      m.opt.noslip_iterations,
      d.nefc,
      d.contact.friction,
      d.contact.dim,
      d.efc.type,
      d.efc.id,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.D,
      d.efc.aref,
      d.efc.frictionloss,
      d.njmax,
      noslip_Y,
      noslip_A,
      inertia_scale,
      eff_shift,
    ],
    outputs=[d.solver_niter, d.qacc, d.efc.force],
    block_dim=m.block_dim.noslip_solve,
  )
  wp.launch(
    _noslip_qacc_qfrc(m.is_sparse, sleep),
    dim=(d.nworld, m.nv),
    inputs=[
      m.dof_treeid,
      d.nefc,
      d.tree_awake,
      d.qacc_smooth,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.force,
      d.njmax,
      noslip_Y,
    ],
    outputs=[d.qacc, d.qfrc_constraint],
  )
  wp.launch(
    _noslip_state,
    dim=(d.nworld, d.njmax),
    inputs=[
      m.opt.impratio_invsqrt,
      d.nefc,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.frictionloss,
      d.efc.force,
      d.njmax,
    ],
    outputs=[d.efc.state],
  )

  # efc.Ma = M @ qacc is the right-hand side for the integrators
  support.mul_m(m, d, d.efc.Ma, d.qacc)


# ---------------------------------------------------------------------------
# Matrix-free unilateral SPH pressure helpers for dim=0 flexes
# ---------------------------------------------------------------------------


@wp.kernel
def _zero_qfrc_constraint_active(
  # In:
  ctx_done_in: wp.array[bool],
  # Data out:
  qfrc_constraint_out: wp.array2d[float],
):
  worldid, dofid = wp.tid()
  if not ctx_done_in[worldid]:
    qfrc_constraint_out[worldid, dofid] = 0.0


@wp.kernel
def _solve_skip_empty_efc_pressure(
  # Data in:
  nefc_in: wp.array[int],
  # In:
  pressure_active_in: wp.array[bool],
  # Out:
  ctx_done_out: wp.array[bool],
  nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  if not ctx_done_out[worldid] and nefc_in[worldid] == 0 and not pressure_active_in[worldid]:
    ctx_done_out[worldid] = True
    wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


@wp.kernel
def _solve_skip_empty_efc_valid_pressure(
  # Data in:
  nefc_in: wp.array[int],
  # In:
  qacc_smooth_valid_in: wp.array[bool],
  pressure_active_in: wp.array[bool],
  # Out:
  ctx_done_out: wp.array[bool],
  nsolving_out: wp.array[int],
):
  worldid = wp.tid()
  if not ctx_done_out[worldid] and qacc_smooth_valid_in[worldid] and nefc_in[worldid] == 0 and not pressure_active_in[worldid]:
    ctx_done_out[worldid] = True
    wp.atomic_sub(nsolving_out, 0, 1)  # kernel_analyzer: ignore[atomic]


@cache_kernel
def _pressure_init_qacc_warmstart(has_skip: bool):
  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Data in:
    qacc_warmstart_in: wp.array2d[float],
    # In:
    pressure_active_in: wp.array[bool],
    skip_in: wp.array[int],
    # Data out:
    qacc_out: wp.array2d[float],
  ):
    worldid, dofid = wp.tid()
    if wp.static(has_skip):
      if skip_in[worldid] != 0:
        return
    if pressure_active_in[worldid]:
      qacc_out[worldid, dofid] = qacc_warmstart_in[worldid, dofid]

  return kernel


@wp.kernel
def _pressure_eval_force_kernel(
  # In:
  D_in: wp.array2d[float],
  Jaref_in: wp.array2d[float],
  done_in: wp.array[bool],
  # Out:
  force_out: wp.array2d[float],
):
  worldid, gvert = wp.tid()
  if done_in[worldid]:
    return
  Di = D_in[worldid, gvert]
  x = Jaref_in[worldid, gvert]
  force_out[worldid, gvert] = -Di * x if (Di > 0.0 and x < 0.0) else 0.0


def _pressure_add_qfrc_constraint(
  m: types.Model,
  d: types.Data,
  sph_state: Optional[sph.SphState],
  pressure: sph.PressureContext,
  done: wp.array[bool],
):
  """Evaluates unilateral SPH pressure forces and accumulates +J_p^T @ f_p into d.qfrc_constraint."""
  if sph_state is None or m.nflexvert < 2:
    return
  wp.launch(
    _pressure_eval_force_kernel,
    dim=(d.nworld, m.nflexvert),
    inputs=[pressure.D, pressure.Jaref, done],
    outputs=[pressure.force],
  )
  sph.sph_mul_jt_add(m, d, sph_state, pressure, pressure.force, d.qfrc_constraint, done)


def inv_constraint_pressure(m: types.Model, d: types.Data, sph_state: Optional[sph.SphState] = None):
  """Accumulates SPH pressure constraint forces (+J_p^T @ f_p(d.qacc)) for inverse dynamics."""
  if not _use_pressure(m) or m.nflexvert < 2 or m.nv == 0:
    return
  if sph_state is None:
    sph_state = sph.sph_build_state(m, d)
  if sph_state is None:
    return
  pressure = sph.alloc_pressure_context(m, d)
  sph.sph_prepare(m, d, sph_state, pressure)
  sph.sph_mul_j(m, d, sph_state, pressure, d.qacc, pressure.Jaref, pressure.done_prep, sub_aref=True)
  _pressure_add_qfrc_constraint(m, d, sph_state, pressure, pressure.done_prep)
  if _hold_sleeping(m) and m.opt.integrator == types.IntegratorType.DISCRETE:
    wp.launch(
      derivative.zero_sleeping_dofs,
      dim=(d.nworld, m.nv),
      inputs=[m.dof_treeid, d.tree_awake],
      outputs=[d.qfrc_constraint],
    )
