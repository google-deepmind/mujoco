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
"""Newton constraint solver over islands (unless mjDSBL_ISLAND).

make_constraint writes an island's rows contiguously. Groups of up to island.dense_width(m) DOFs
store their Jacobian as dense rows (group-local columns); other groups keep sparse rows. A group's
DOFs are gathered into tile-aligned rows, and its inertia and Hessian are dense blocks of
_TILE x _TILE tiles in a per-world pool, solved by a block of the group megakernels. Every island
is solved with its own step size and convergence test, as MuJoCo's island solver does. Kernels run
over the work that exists: rows, DOFs, islands and the tile pairs of each island's Hessian.
"""

import functools
from typing import Any

import warp as wp

from mujoco.mjx.third_party.mujoco_warp._src import island
from mujoco.mjx.third_party.mujoco_warp._src import smooth
from mujoco.mjx.third_party.mujoco_warp._src import support
from mujoco.mjx.third_party.mujoco_warp._src import types
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_augmented_factorize_solve_newton_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_blocked_cholesky_solve_newton_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import create_newton_tile_func
from mujoco.mjx.third_party.mujoco_warp._src.block_cholesky import solve_search_sums
from mujoco.mjx.third_party.mujoco_warp._src.solver import JTDAJ_THREADS_PER_GROUP
from mujoco.mjx.third_party.mujoco_warp._src.solver import MEGAKERNEL_STAGE_ROWS
from mujoco.mjx.third_party.mujoco_warp._src.solver import MEGAKERNEL_THREADS_PER_SM
from mujoco.mjx.third_party.mujoco_warp._src.solver import PressureLinesearch
from mujoco.mjx.third_party.mujoco_warp._src.solver import IslandProblems
from mujoco.mjx.third_party.mujoco_warp._src.solver import JTDACJ_sparse
from mujoco.mjx.third_party.mujoco_warp._src.solver import constraint_row
from mujoco.mjx.third_party.mujoco_warp._src.solver import elliptic_curvature_funcs
from mujoco.mjx.third_party.mujoco_warp._src.solver import is_equality_row
from mujoco.mjx.third_party.mujoco_warp._src.solver import is_friction_row
from mujoco.mjx.third_party.mujoco_warp._src.solver import jtdaj_groups_per_world
from mujoco.mjx.third_party.mujoco_warp._src.solver import jtdaj_upper_add
from mujoco.mjx.third_party.mujoco_warp._src.solver import jtdaj_upper_nblock
from mujoco.mjx.third_party.mujoco_warp._src.solver import linesearch_iterative_kernel_func
from mujoco.mjx.third_party.mujoco_warp._src.solver import newton_converged
from mujoco.mjx.third_party.mujoco_warp._src.support import mul_m_indices
from mujoco.mjx.third_party.mujoco_warp._src.types import OverflowType
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import cache_kernel
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import efc_threads_per_world
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import side_stream
from mujoco.mjx.third_party.mujoco_warp._src.warp_util import tile_sync

wp.set_module_options({"enable_backward": False})

# the island tile pool's tile size (H and aligned DOF rows; U holds blocked groups' factors)
_TILE = 32
# groups up to this many DOFs (two pool tiles per side) are factored as one tile, larger ones
# blocked, as the world solver factors its H
_ONE_TILE_NV = types.H_ONE_TILE_MAX


def _island_pool_size(nv: int, ntree: int, tile: int) -> tuple[int, int]:
  """Tiles and aligned rows the tile pool needs at most (up to ntree groups of nv DOFs in all)."""
  ntile = -(-(nv * nv + 2 * tile * nv + tile * tile * ntree) // (tile * tile))
  # groups factored blocked take _blocked_rows each
  nrow = -(-(nv + (tile - 1) * ntree) // tile) * tile + nv // (_ONE_TILE_NV + 1) * _blocked_rows(nv)
  return ntile, nrow


# persistent blocks per SM of the group kernels
_BLOCKS_PER_SM = 32
# threads of a block of the group kernels (seed and dense rows' H), and of a megakernel block
_GROUP_BLOCK_DIM = 64
_MEGAKERNEL_BLOCK_DIM = 32
# elliptic groups factored blocked refactor at every iteration with a cone contact
_MEGAKERNEL_REFACTOR_BLOCK_DIM = 64


@wp.func
def _pool_rc(tilebase: int, ntile: int, la: int, lb: int) -> wp.vec2i:
  """Pool (row, column) of entry (la, lb) of an island block, read from its upper triangle."""
  i = wp.min(la, lb)
  j = wp.max(la, lb)
  return wp.vec2i(_TILE * (tilebase + (i // _TILE) * ntile + j // _TILE) + i % _TILE, j % _TILE)


@wp.func
def _triangle_row(entry: int) -> int:
  """Row i of entry i * (i + 1) / 2 + j, j <= i, of a packed triangle."""
  i = int((wp.sqrt(float(8 * entry + 1)) - 1.0) * 0.5)
  # the float root can be off by one
  if i * (i + 1) // 2 > entry:
    i -= 1
  elif (i + 1) * (i + 2) // 2 <= entry:
    i += 1
  return i


@wp.func
def _stable(niter: int, state_changed: bool) -> bool:
  """No row changed state since the last step: the search direction is kept."""
  return niter > 0 and not state_changed


@wp.func
def _blocked(ndof: int) -> bool:
  return ndof > _ONE_TILE_NV


@wp.func
def _ntile(ndof: int) -> int:
  """Pool tiles per side; groups factored blocked have a row more (the augmented Cholesky's)."""
  return wp.where(_blocked(ndof), (ndof + _TILE) // _TILE, (ndof + _TILE - 1) // _TILE)


def _blocked_rows(nv: int) -> int:
  """Layout rows of a group factored blocked: the static size of the blocked Cholesky's vectors."""
  return (nv + _TILE) // _TILE * _TILE


@wp.func
def _group_rows(ntile: int, ndof: int, blocked_rows: int) -> int:
  # groups factored blocked: the blocked Cholesky's static vector size
  return wp.where(ntile > 0 and _blocked(ndof), blocked_rows, ntile * _TILE)


@wp.func
def _list_class(ntile: int, ndof: int) -> int:
  """A listed group's list besides list 0: 1, 2 (one tile of that many tiles) or 3 (blocked)."""
  return wp.where(ntile > 0 and _blocked(ndof), 3, ntile)


@wp.func
def _in_lists_12(ntile: int, ndof: int) -> int:
  # lists 1 and 2 counted in 16-bit fields (of a chunk of at most island.SCAN_CHUNK groups)
  c = _list_class(ntile, ndof)
  return wp.where(c == 1, 1, wp.where(c == 2, 1 << 16, 0))


@wp.func
def _in_list_3(ntile: int, ndof: int) -> int:
  return int(_list_class(ntile, ndof) == 3)


@cache_kernel
def _group_layout(ntree: int, blocked_rows: int, chunk: int):
  # a chunk of trees or groups at a time in shared memory: larger models take more passes
  K = min(ntree, chunk)
  NCH = (ntree + K - 1) // K

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    tree_island_in: wp.array2d[int],
    # In:
    ngroup_in: wp.array[int],
    group_nv_in: wp.array2d[int],
    group_asleep_in: wp.array2d[bool],
    tree_group_in: wp.array2d[int],
    island_group_in: wp.array2d[int],
    # Out:
    group_count_out: wp.array[int],
    group_list_out: wp.array2d[int],
    done_out: wp.array2d[bool],
    niter_out: wp.array2d[int],
    alpha_out: wp.array2d[float],
    improvement_out: wp.array2d[float],
    scale_out: wp.array2d[float],
    ntile_out: wp.array2d[int],
    tilebase_out: wp.array2d[int],
    vbase_out: wp.array2d[int],
    row2dof_out: wp.array2d[int],
    iqacc_out: wp.array2d[float],
    iqfrc_smooth_out: wp.array2d[float],
    ifrc_out: wp.array2d[float],
    Ma_out: wp.array2d[float],
    grad_out: wp.array3d[float],
    search_out: wp.array3d[float],
    mv_out: wp.array2d[float],
    search_unchanged_out: wp.array2d[bool],
    changed_out: wp.array2d[bool],
    state_changed_out: wp.array2d[bool],
    grad_scale_out: wp.array2d[float],
    world_done_out: wp.array[bool],
  ):
    """A world's awake groups by path (all, one tile, blocked), with their pool tiles and rows.

    Starts the awake groups' iterations, with their inverse inertia traces.
    """
    worldid, lane = wp.tid()
    lanes = wp.block_dim()
    ngroup = ngroup_in[worldid]
    for g in range(lane, ntree, lanes):
      ntile = int(0)
      # the megakernel sets the solved groups'
      search_unchanged_out[worldid, g] = True
      changed_out[worldid, g] = False
      state_changed_out[worldid, g] = False
      grad_scale_out[worldid, g] = 1.0
      # groups that are not solved (sleeping, or past the world's last) are done
      done = True
      niter_out[worldid, g] = 0
      if g < ngroup:
        if not group_asleep_in[worldid, g]:
          done = False
          alpha_out[worldid, g] = 0.0
          improvement_out[worldid, g] = 0.0
          ntile = _ntile(group_nv_in[worldid, g])
      done_out[worldid, g] = done
      ntile_out[worldid, g] = ntile
    # a group's inertia trace, tree by tree (a group's DOFs are whole trees), a chunk of groups at a
    # time; MuJoCo scales an island's convergence tests by its inertia trace, not meaninertia * nv
    trace = wp.tile_zeros(shape=(K,), dtype=float, storage="shared")
    for gc in range(NCH):
      g0 = gc * K
      if g0 < ngroup:
        wp.tile_assign(trace, wp.tile_zeros(shape=(K,), dtype=float))
        for it in range((ntree + lanes - 1) // lanes):
          tree = it * lanes + lane
          k = int(-1)
          tsum = float(0.0)
          if tree < ntree:
            island = tree_island_in[worldid, tree]
            tg = int(-1)
            if island >= 0:
              tg = island_group_in[worldid, island]
            else:
              tg = tree_group_in[worldid, tree]
            if tg >= g0 and tg < g0 + K:
              k = tg - g0
              # the diagonal is the last entry of a row of the lower triangle
              for dof in range(tree_dofadr[tree], tree_dofadr[tree] + tree_dofnum[tree]):
                tsum += M_in[worldid, M_rowadr[dof] + M_rownnz[dof] - 1]
          wp.tile_scatter_add(trace, wp.max(k, 0), tsum, k >= 0)
        tile_sync()
        for k in range(lane, wp.min(K, ngroup - g0), lanes):
          scale_out[worldid, g0 + k] = 1.0 / wp.max(types.MJ_MINVAL, trace[k])
        tile_sync()
    tile_sync()
    # an atomic per list and world, not per group (a counter shared by all worlds serializes)
    n1 = int(0)
    n2 = int(0)
    n3 = int(0)
    for gc in range(NCH):
      tiles = wp.tile_load(ntile_out[worldid], shape=K, offset=gc * K)
      nvs = wp.tile_load(group_nv_in[worldid], shape=K, offset=gc * K)
      n12 = wp.tile_sum(wp.tile_map(_in_lists_12, tiles, nvs))[0]
      n1 += n12 & 0xFFFF
      n2 += n12 >> 16
      n3 += wp.tile_sum(wp.tile_map(_in_list_3, tiles, nvs))[0]
    # list 0: all; lists 1, 2: factored as one tile; 3: blocked (one lane: a CPU block is a thread)
    start = wp.vec4i(0)
    if lane == 0:
      count = wp.vec4i(n1 + n2 + n3, n1, n2, n3)
      for k in range(4):
        if count[k] > 0:
          start[k] = wp.atomic_add(group_count_out, k, count[k])  # kernel_analyzer: ignore[atomic]
    base = wp.tile_zeros(shape=(4,), dtype=int, storage="shared")
    for k in range(4):
      wp.tile_scatter_add(base, k, start[k], lane == 0)
    tile_sync()
    off12 = wp.tile_zeros(shape=(K,), dtype=int, storage="shared")
    off3 = wp.tile_zeros(shape=(K,), dtype=int, storage="shared")
    c1 = int(0)
    c2 = int(0)
    c3 = int(0)
    tilebase = int(0)
    nrow = int(0)
    for gc in range(NCH):
      g0 = gc * K
      tiles = wp.tile_load(ntile_out[worldid], shape=K, offset=g0)
      nvs = wp.tile_load(group_nv_in[worldid], shape=K, offset=g0)
      flags12 = wp.tile_map(_in_lists_12, tiles, nvs)
      flags3 = wp.tile_map(_in_list_3, tiles, nvs)
      wp.tile_assign(off12, wp.tile_scan_exclusive(flags12))
      wp.tile_assign(off3, wp.tile_scan_exclusive(flags3))
      tile_sync()
      for k in range(lane, wp.min(K, ngroup - g0), lanes):
        g = g0 + k
        ntile = ntile_out[worldid, g]
        if ntile > 0:
          c = _list_class(ntile, group_nv_in[worldid, g])
          o12 = off12[k]
          o1 = c1 + (o12 & 0xFFFF)
          o2 = c2 + (o12 >> 16)
          o3 = c3 + off3[k]
          oc = wp.where(c == 1, o1, wp.where(c == 2, o2, o3))
          packed = worldid * ntree + g
          group_list_out[0, base[0] + o1 + o2 + o3] = packed
          group_list_out[c, base[c] + oc] = packed
      n12 = wp.tile_sum(flags12)[0]
      c1 += n12 & 0xFFFF
      c2 += n12 >> 16
      c3 += wp.tile_sum(flags3)[0]
      sizes = wp.tile_map(wp.mul, tiles, tiles)
      wp.tile_store(
        tilebase_out[worldid],
        wp.tile_map(wp.add, wp.tile_scan_exclusive(sizes), wp.tile_full(K, tilebase, dtype=int)),
        offset=g0,
      )
      tilebase += wp.tile_sum(sizes)[0]
      # blocked_rows as a tile, not captured by a nested func: the kernel cache does not hash
      # captures of functions passed to tile_map
      rows = wp.tile_map(_group_rows, tiles, nvs, wp.tile_full(K, wp.static(blocked_rows), dtype=int))
      wp.tile_store(
        vbase_out[worldid], wp.tile_map(wp.add, wp.tile_scan_exclusive(rows), wp.tile_full(K, nrow, dtype=int)), offset=g0
      )
      nrow += wp.tile_sum(rows)[0]
      tile_sync()
    if lane == 0:
      world_done_out[worldid] = False
      # the row of the DOFs outside the groups (see _dofs)
      iqacc_out[worldid, iqacc_out.shape[1] - 1] = 0.0
      search_out[worldid, iqacc_out.shape[1] - 1, 0] = 0.0
    for row in range(lane, nrow, lanes):
      row2dof_out[worldid, row] = -1
      iqacc_out[worldid, row] = 0.0
      iqfrc_smooth_out[worldid, row] = 0.0
      ifrc_out[worldid, row] = 0.0
      Ma_out[worldid, row] = 0.0
      grad_out[worldid, row, 0] = 0.0
      search_out[worldid, row, 0] = 0.0
      mv_out[worldid, row] = 0.0

  return kernel


@functools.lru_cache(maxsize=None)
def _row_dot(width: int):
  """J of a row times a vector over its group's DOF rows.

  width: of the dense rows, whose loop unrolls (past max_unroll) so its loads overlap.
  """

  @wp.func
  def row_dot(
    # Data in:
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    # In:
    dof2row_in: wp.array2d[int],
    vec_in: wp.array2d[float],
    worldid: int,
    row: int,
    block: wp.vec4i,
    vbase: int,
  ) -> float:
    res = float(0.0)
    if block[0] > 0:
      # the row in its group's block of efc.J (see island._island_world)
      adr = block[1] + (row - block[3]) * island.dense_stride(block[0])
      for c in range(wp.static(width)):
        if c < block[0]:
          res += efc_J_in[worldid, 0, adr + c] * vec_in[worldid, vbase + c]
    else:
      rowadr = efc_J_rowadr_in[worldid, row]
      for k in range(efc_J_rownnz_in[worldid, row]):
        adr = rowadr + k
        res += efc_J_in[worldid, 0, adr] * vec_in[worldid, dof2row_in[worldid, efc_J_colind_in[worldid, 0, adr]]]
    return res

  return row_dot


@cache_kernel
def _init_rows(width: int, evaluate: bool):
  """width: of the dense rows.

  evaluate: also the force and state of the row (pyramidal cones, whose rows are independent;
  _rows evaluates those of elliptic cones).
  """
  EVALUATE = evaluate
  ROW = constraint_row(False)
  row_dot = _row_dot(width)

  @wp.kernel(module="unique", enable_backward=False, module_options={"max_unroll": width})
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    nefc_in: wp.array[int],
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
    efc_island_in: wp.array2d[int],
    # In:
    island_dense_in: wp.array2d[wp.vec4i],
    vbase_in: wp.array2d[int],
    dof2row_in: wp.array2d[int],
    iqacc_in: wp.array2d[float],
    done_in: wp.array2d[bool],
    lanes: int,
    # Data out:
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    row_jaref_out: wp.array2d[float],
    row_quad_out: wp.array2d[bool],
    cone_coef_out: wp.array2d[types.vec6],
    cone_weight_out: wp.array2d[float],
    cone_base_out: wp.array2d[int],
  ):
    """J qacc - aref of a row at the start point, as _mul_jac_vec's subtract_aref mode."""
    worldid, lane = wp.tid()
    for row in range(lane, wp.min(nefc_in[worldid], efc_aref_in.shape[1]), lanes):
      islandid = efc_island_in[worldid, row]
      # sleeping groups have no rows in the pool
      if done_in[worldid, islandid]:
        continue
      block = island_dense_in[worldid, islandid]
      # sparse rows find their DOFs' rows through dof2row
      vbase = int(0)
      if block[0] > 0:
        vbase = vbase_in[worldid, islandid]
      jv = wp.static(row_dot)(
        efc_J_rownnz_in, efc_J_rowadr_in, efc_J_colind_in, efc_J_in, dof2row_in, iqacc_in, worldid, row, block, vbase
      )
      row_jaref_out[worldid, row] = jv - efc_aref_in[worldid, row]
      if wp.static(EVALUATE):
        # the row's force and state at the start point
        constraint_type = efc_type_in[worldid, row]
        state = wp.static(ROW)(
          opt_impratio_invsqrt,
          contact_friction_in,
          contact_dim_in,
          contact_efc_address_in,
          efc_type_in,
          efc_id_in,
          efc_D_in,
          efc_frictionloss_in,
          worldid,
          row,
          is_equality_row(constraint_type),
          is_friction_row(constraint_type),
          row_jaref_out,
          efc_force_out,
          efc_state_out,
          cone_coef_out,
          cone_weight_out,
          cone_base_out,
        )
        row_quad_out[worldid, row] = state == types.ConstraintState.QUADRATIC.value

  return kernel


@wp.kernel(module="unique", enable_backward=False)
def _pool_seed(
  # Model:
  ntree: int,
  dof_treeid: wp.array[int],
  tree_dofadr: wp.array[int],
  tree_dofnum: wp.array[int],
  M_rownnz: wp.array[int],
  M_rowadr: wp.array[int],
  M_colind: wp.array[int],
  M_hinit_i: wp.array[int],
  # Data in:
  nf_in: wp.array[int],
  M_in: wp.array2d[float],
  efc_J_rownnz_in: wp.array2d[int],
  efc_D_in: wp.array2d[float],
  efc_state_in: wp.array2d[int],
  dof_frictionadr_in: wp.array2d[int],
  island_nv_in: wp.array2d[int],
  # In:
  nblock: int,
  group_count_in: wp.array[int],
  group_list_in: wp.array2d[int],
  row2dof_in: wp.array2d[int],
  tilebase_in: wp.array2d[int],
  ntile_in: wp.array2d[int],
  vbase_in: wp.array2d[int],
  group_dense_in: wp.array2d[wp.vec4i],
  # Out:
  H_out: wp.array3d[float],
):
  """Each group's block of M in the H pool, with quadratic DOF friction rows' D on the diagonal.

  DOF friction rows have no JTDAJ block (as in _update_gradient_init_h_sparse).
  """
  bid, lane = wp.tid()
  nthread = wp.block_dim()
  for e in range(bid, group_count_in[0], nblock):
    worldid = group_list_in[0, e] // ntree
    g = group_list_in[0, e] % ntree
    # groups with dense rows: _dense_rows_h assembles H from M
    if group_dense_in[worldid, g][0] > 0:
      continue
    n = island_nv_in[worldid, g]
    ntile = ntile_in[worldid, g]
    tilebase = tilebase_in[worldid, g]
    vbase = vbase_in[worldid, g]
    if ntile == 1:
      # the part of the tile the factorization reads (_megakernel: half size for small groups)
      size = wp.where(n <= _TILE // 2, _TILE // 2, _TILE)
      shift = wp.where(n <= _TILE // 2, wp.static((_TILE // 2).bit_length() - 1), wp.static(_TILE.bit_length() - 1))
      for idx in range(lane, size * size, nthread):
        r = idx >> shift
        c = idx & (size - 1)
        H_out[worldid, _TILE * tilebase + r, c] = wp.where(r == c and r >= n, 1.0, 0.0)
    else:
      # the upper tiles the factorization reads, then identity on the padding diagonal
      for t in range(ntile * ntile):
        if t // ntile <= t % ntile:
          wp.tile_store(H_out[worldid], wp.tile_zeros(shape=(_TILE, _TILE), dtype=float), offset=(_TILE * (tilebase + t), 0))
      tile_sync()
      for la in range(n + lane, ntile * _TILE, nthread):
        rc = _pool_rc(tilebase, ntile, la, la)
        H_out[worldid, rc[0], rc[1]] = 1.0
    tile_sync()
    col = int(0)
    while col < n:
      tree = dof_treeid[row2dof_in[worldid, vbase + col]]
      dofadr = tree_dofadr[tree]
      last = dofadr + tree_dofnum[tree] - 1
      beg = M_rowadr[dofadr]
      base = col - dofadr
      for ec in range(beg + lane, M_rowadr[last] + M_rownnz[last], nthread):
        rc = _pool_rc(tilebase, ntile, M_colind[ec] + base, M_hinit_i[ec] + base)
        H_out[worldid, rc[0], rc[1]] = M_in[worldid, ec]
      col += tree_dofnum[tree]
    tile_sync()
    # dof_frictionadr is only written while a world has friction rows; a row without storage
    # (njmax_nnz overflow) acts on no DOF
    if nf_in[worldid] > 0:
      for la in range(lane, n, nthread):
        efcid = dof_frictionadr_in[worldid, row2dof_in[worldid, vbase + la]]
        if efcid >= 0 and efcid < efc_J_rownnz_in.shape[1] and efc_J_rownnz_in[worldid, efcid] > 0:
          if efc_state_in[worldid, efcid] == types.ConstraintState.QUADRATIC.value:
            rc = _pool_rc(tilebase, ntile, la, la)
            H_out[worldid, rc[0], rc[1]] += efc_D_in[worldid, efcid]
    tile_sync()


@wp.func
def _mul_m_rows(
  # Model:
  M_mulm_rowadr: wp.array[int],
  M_mulm_entry: wp.array[wp.uint64],
  # Data in:
  M_in: wp.array2d[float],
  # In:
  row2dof_in: wp.array2d[int],
  search_in: wp.array2d[float],
  worldid: int,
  vbase: int,
  n: int,
  lane: int,
  lanes: int,
  # Out:
  mv_out: wp.array2d[float],
):
  """M search of a group's DOFs; every lane of the group calls it."""
  for la in range(lane, n, lanes):
    # sparse M: a group's DOFs are whole trees in order (column col of DOF dof: row + col - dof)
    row = vbase + la
    dof = row2dof_in[worldid, row]
    mv = float(0.0)
    for k in range(M_mulm_rowadr[dof], M_mulm_rowadr[dof + 1]):
      col, madr = mul_m_indices(M_mulm_entry[k])
      mv += M_in[worldid, madr] * search_in[worldid, row + col - dof]
    mv_out[worldid, row] = mv


@cache_kernel
def _rows():
  ROW = constraint_row(False)

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    nefc_in: wp.array[int],
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_type_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_D_in: wp.array2d[float],
    efc_frictionloss_in: wp.array2d[float],
    efc_island_in: wp.array2d[int],
    # In:
    done_in: wp.array2d[bool],
    row_jaref_in: wp.array2d[float],
    lanes: int,
    # Data out:
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    # Out:
    cone_coef_out: wp.array2d[types.vec6],
    cone_weight_out: wp.array2d[float],
    cone_base_out: wp.array2d[int],
  ):
    """Force and state of a row at row_jaref (an elliptic model's start point), classified by type.

    Without efc_island, done_in has a column per world (update_efc_force).
    """
    worldid, lane = wp.tid()
    for row in range(lane, wp.min(nefc_in[worldid], row_jaref_in.shape[1]), lanes):
      islandid = int(0)
      if efc_island_in:
        islandid = efc_island_in[worldid, row]
      if done_in[worldid, islandid]:
        continue
      constraint_type = efc_type_in[worldid, row]
      wp.static(ROW)(
        opt_impratio_invsqrt,
        contact_friction_in,
        contact_dim_in,
        contact_efc_address_in,
        efc_type_in,
        efc_id_in,
        efc_D_in,
        efc_frictionloss_in,
        worldid,
        row,
        is_equality_row(constraint_type),
        is_friction_row(constraint_type),
        row_jaref_in,
        efc_force_out,
        efc_state_out,
        cone_coef_out,
        cone_weight_out,
        cone_base_out,
      )

  return kernel


@wp.func
def _quad_weight(D: float, state: int) -> float:
  return wp.where(state == types.ConstraintState.QUADRATIC.value, D, 0.0)


@cache_kernel
def _dense_rows_h(width: int):
  """Upper triangle of H = M + J'DJ over a group's dense rows (_update_gradient_JTDAJ_dense_tiled).

  Quadratic rows only: the megakernel adds the cone contacts of an elliptic model when it factors.
  """
  # a multiple of 4 (io._island_tree_nv), as the 4x2 blocks of jtdaj_upper_add need
  W = width
  K = 16
  NBLOCK = jtdaj_upper_nblock(W)

  @wp.kernel(module="unique", enable_backward=False)
  def kernel(
    # Model:
    ntree: int,
    dof_treeid: wp.array[int],
    tree_dofadr: wp.array[int],
    tree_dofnum: wp.array[int],
    M_rownnz: wp.array[int],
    M_rowadr: wp.array[int],
    M_colind: wp.array[int],
    M_hinit_i: wp.array[int],
    # Data in:
    M_in: wp.array2d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    group_count_in: wp.array[int],
    group_list_in: wp.array2d[int],
    nblock: int,
    group_dense_in: wp.array2d[wp.vec4i],
    group_nv_in: wp.array2d[int],
    tilebase_in: wp.array2d[int],
    vbase_in: wp.array2d[int],
    row2dof_in: wp.array2d[int],
    iJ_in: wp.array3d[float],
    # Out:
    H_out: wp.array3d[float],
  ):
    bid, lane = wp.tid()
    lanes = wp.block_dim()
    for e in range(bid, group_count_in[0], nblock):
      worldid = group_list_in[0, e] // ntree
      g = group_list_in[0, e] % ntree
      block = group_dense_in[worldid, g]
      if block[0] == 0:
        continue
      rowadr = block[3]
      nrow = block[2]
      row0 = _TILE * tilebase_in[worldid, g]
      # views ending at the group's last row: the loads zero-fill past it; the block's rows are the
      # group's n DOFs, so the loads also zero-fill past column n
      J = wp.array(
        ptr=iJ_in[worldid, 0].ptr + wp.uint64(block[1]) * wp.uint64(4), shape=(nrow, island.dense_stride(block[0])), dtype=float
      )
      D = wp.array(ptr=efc_D_in[worldid].ptr, shape=(rowadr + nrow,), dtype=float)
      state = wp.array(ptr=efc_state_in[worldid].ptr, shape=(rowadr + nrow,), dtype=int)
      # M's upper triangle, tree by tree (a group's DOFs are whole trees in order, each tree's CSR
      # entries contiguous); identity on padding. Uniform trip counts: the scatters are collective
      m_tile = wp.tile_zeros(shape=(wp.static(W * W),), dtype=float, storage="shared")
      ndof = group_nv_in[worldid, g]
      vbase = vbase_in[worldid, g]
      c = int(0)
      while c < ndof:
        tree = dof_treeid[row2dof_in[worldid, vbase + c]]
        dofadr = tree_dofadr[tree]
        last = dofadr + tree_dofnum[tree] - 1
        beg = M_rowadr[dofadr]
        nent = M_rowadr[last] + M_rownnz[last] - beg
        base = c - dofadr
        for it in range((nent + lanes - 1) // lanes):
          ent = it * lanes + lane
          enable = ent < nent
          ec = beg + wp.where(enable, ent, 0)
          pos = (M_colind[ec] + base) * W + M_hinit_i[ec] + base
          wp.tile_scatter_add(m_tile, pos, wp.where(enable, M_in[worldid, ec], 0.0), enable)
        c += tree_dofnum[tree]
      for it in range((W + lanes - 1) // lanes):
        i = it * lanes + lane
        enable = i >= ndof and i < W
        wp.tile_scatter_add(m_tile, wp.where(enable, i * W + i, 0), 1.0, enable)
      h = wp.tile_reshape(m_tile, (W, W))
      # row weights of a chunk, shared so that every thread can read them
      D_shared = wp.tile_empty(shape=K, dtype=float, storage="shared")
      for k in range(0, nrow, K):
        J_k = wp.tile_load(J, shape=(K, W), offset=(k, 0), bounds_check=True, storage="shared")
        D_k = wp.tile_map(
          _quad_weight,
          wp.tile_load(D, shape=K, offset=rowadr + k, bounds_check=True),
          wp.tile_load(state, shape=K, offset=rowadr + k, bounds_check=True),
        )
        wp.tile_assign(D_shared, D_k)
        jtdaj_upper_add(W, D_shared, J_k, K, NBLOCK, lane, lanes, h)
      wp.tile_store(H_out[worldid], h, offset=(row0, 0))
      # the rest of the tile: identity on the padding diagonal (groups of up to half a tile factor
      # at half size and read only their corner)
      if wp.static(_TILE // 2 < W and W < _TILE):
        for idx in range(lane, wp.static(_TILE * _TILE), lanes):
          r = idx // _TILE
          c = idx % _TILE
          if r >= W or c >= W:
            H_out[worldid, row0 + r, c] = wp.where(r == c, 1.0, 0.0)

  return kernel


@functools.lru_cache(maxsize=None)
def _record_done(warn_overflow: int):
  @wp.func
  def record_done(
    # Model:
    opt_iterations: int,
    # In:
    worldid: int,
    niter: int,
    converged: bool,
    # Data out:
    solver_niter_out: wp.array[int],
    overflow_out: wp.array[int],
  ):
    """A finished group's iterations in its world's count, with the warning if it ran out."""
    if not converged and opt_iterations > 0:
      if wp.static(bool(warn_overflow & OverflowType.ITERATIONS)):
        wp.printf(
          "solver iterations limit reached - please increase iterations beyond %u\n"
          "To disable the print warning: m.opt.warn_overflow &= ~mjw.OverflowType.ITERATIONS (or = 0 for all)\n",
          opt_iterations,
        )
      wp.atomic_or(overflow_out, worldid, wp.static(OverflowType.ITERATIONS))
    wp.atomic_max(solver_niter_out, worldid, niter)  # kernel_analyzer: ignore[atomic]

  return record_done


@wp.func
def _group_gradient(
  # Data in:
  efc_J_in: wp.array3d[float],
  efc_force_in: wp.array2d[float],
  # In:
  Ma_in: wp.array2d[float],
  iqfrc_smooth_in: wp.array2d[float],
  worldid: int,
  block: wp.vec4i,
  vbase: int,
  ncol: int,
  lane: int,
  lanes: int,
  # Out:
  frc_out: wp.array2d[float],
  grad_out: wp.array2d[float],
):
  """J'force of a group's dense rows (sparse rows' is in frc) and its gradient; for every lane."""
  for col in range(lane, ncol, lanes):
    row = vbase + col
    frc = float(0.0)
    if block[0] > 0:
      if col < block[0]:
        # independent loads (no test of the force first): the row loop is latency bound
        for r in range(block[2]):
          frc += efc_J_in[worldid, 0, block[1] + r * island.dense_stride(block[0]) + col] * efc_force_in[worldid, block[3] + r]
      frc_out[worldid, row] = frc
    else:
      frc = frc_out[worldid, row]
    grad_out[worldid, row] = Ma_in[worldid, row] - iqfrc_smooth_in[worldid, row] - frc


@wp.kernel(module="unique", enable_backward=False)
def _scatter_back(
  # Model:
  ntree: int,
  # In:
  group_count_in: wp.array[int],
  group_list_in: wp.array2d[int],
  nblock: int,
  ntile_in: wp.array2d[int],
  vbase_in: wp.array2d[int],
  niter_in: wp.array2d[int],
  state_changed_in: wp.array2d[bool],
  Ma_in: wp.array2d[float],
  iqfrc_smooth_in: wp.array2d[float],
  grad_scale_in: wp.array2d[float],
  row2dof_in: wp.array2d[int],
  iqacc_in: wp.array2d[float],
  grad_in: wp.array2d[float],
  # Data out:
  qacc_out: wp.array2d[float],
  qfrc_constraint_out: wp.array2d[float],
  efc_Ma_out: wp.array2d[float],
  # Out:
  frc_out: wp.array2d[float],
):
  """Scatters the solutions back, with J'force that stable groups skipped from their gradient."""
  slot, lane = wp.tid()
  for e in range(slot, group_count_in[0], nblock):
    worldid = group_list_in[0, e] // ntree
    g = group_list_in[0, e] % ntree
    vbase = vbase_in[worldid, g]
    # J'force is at the solution unless the last iteration was stable (it skips J'force)
    stable = _stable(niter_in[worldid, g], state_changed_in[worldid, g])
    grad_scale = grad_scale_in[worldid, g]
    for col in range(lane, ntile_in[worldid, g] * _TILE, _TILE):
      row = vbase + col
      dofid = row2dof_in[worldid, row]
      if dofid >= 0:
        ma = Ma_in[worldid, row]
        if stable:
          frc = ma - iqfrc_smooth_in[worldid, row] - grad_scale * grad_in[worldid, row]
          frc_out[worldid, row] = frc
        else:
          frc = frc_out[worldid, row]
        qacc_out[worldid, dofid] = iqacc_in[worldid, row]
        qfrc_constraint_out[worldid, dofid] = frc
        efc_Ma_out[worldid, dofid] = ma


def _tile_newton(n: int, ntile: int):
  """Newton direction of a group factored as one n x n tile, refactored every time."""
  newton_tile = create_newton_tile_func(n)

  if ntile == 1:
    return newton_tile

  R = n - _TILE
  PAD = max(ntile * _TILE - n, 1)

  @wp.func
  def func(
    # In:
    H_in: wp.array2d[float],
    row0: int,
    grad_in: wp.array[float],
    vbase: int,
    # Out:
    search_out: wp.array[float],
  ) -> wp.vec2:
    # the block's upper tiles (0, 0), (0, 1), (1, 1), cut to n; the factorization reads no others
    U = wp.tile_zeros(shape=(n, n), dtype=float, storage="shared")
    wp.tile_assign(U, wp.tile_load(H_in, shape=(_TILE, _TILE), offset=(row0, 0)))
    wp.tile_assign(U, wp.tile_load(H_in, shape=(_TILE, R), offset=(row0 + _TILE, 0)), offset=(0, _TILE))
    wp.tile_assign(U, wp.tile_load(H_in, shape=(R, R), offset=(row0 + 3 * _TILE, 0)), offset=(_TILE, _TILE))
    wp.tile_cholesky_inplace(U, fill_mode="upper", zero_opposite=False)
    b = wp.tile_load(grad_in, shape=n, offset=vbase)
    x = wp.tile_cholesky_solve(U, b, fill_mode="upper")
    wp.tile_store(search_out, wp.tile_map(wp.neg, x), offset=vbase)
    if wp.static(n < ntile * _TILE):
      # the group's DOF rows past n are padding
      wp.tile_store(search_out, wp.tile_zeros(shape=PAD, dtype=float), offset=vbase + n)
    return wp.tile_reduce(wp.add, wp.tile_map(solve_search_sums, b, x))[0]

  return func


def _add_cone_contacts(max_condim: int, tile: bool):
  """Adds a group's contacts in the cone's middle zone to its H: a tile, else a dense array.

  As solver._add_cone_contacts_func, over a group's rows and DOFs.
  """
  curvature_terms, hessian_entry = elliptic_curvature_funcs(max_condim, False)

  @wp.func
  def func(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    dof2row_in: wp.array2d[int],
    row_jaref_in: wp.array2d[float],
    worldid: int,
    row0: int,
    nrow: int,
    block: wp.vec4i,
    vbase: int,
    ndof: int,
    lane: int,
    # Out:
    cone_rows_out: wp.array2d[int],
    H_out: Any,
  ):
    # list the first rows of the contacts in the cone's middle zone, each lane after the lanes
    # before it
    lanes = wp.block_dim()
    nhead_lane = int(0)
    for r in range(lane, nrow, lanes):
      row = row0 + r
      if efc_state_in[worldid, row] == types.ConstraintState.CONE.value:
        if contact_efc_address_in[efc_id_in[worldid, row], 0] == row:
          nhead_lane += 1
    prefix = wp.tile_scan_inclusive(wp.tile(nhead_lane))
    nhead = prefix[lanes - 1]
    if nhead == 0:
      return
    slot = wp.untile(prefix) - nhead_lane
    for r in range(lane, nrow, lanes):
      row = row0 + r
      if efc_state_in[worldid, row] == types.ConstraintState.CONE.value:
        if contact_efc_address_in[efc_id_in[worldid, row], 0] == row:
          cone_rows_out[worldid, row0 + slot] = r
          slot += 1
    tile_sync()

    for c in range(nhead):
      r = cone_rows_out[worldid, row0 + c]
      row = row0 + r
      conid = efc_id_in[worldid, row]
      condim = contact_dim_in[conid]
      terms = curvature_terms(opt_impratio_invsqrt, efc_D_in, contact_friction_in[conid], row_jaref_in, worldid, row, condim)
      # the rows of a contact are stored one after the other over the same columns
      support = int(0)
      head_adr = int(0)
      rowstride = int(0)
      if block[0] > 0:
        support = block[0]
        rowstride = island.dense_stride(block[0])
        head_adr = block[1] + r * rowstride
      else:
        support = efc_J_rownnz_in[worldid, row]
        rowstride = support
        head_adr = efc_J_rowadr_in[worldid, row]
      rowadr = types.vec6i(head_adr, head_adr, head_adr, head_adr, head_adr, head_adr)
      for dim in range(1, wp.static(max_condim)):
        rowadr[dim] = head_adr + dim * rowstride
      n_entries = support * (support + 1) // 2
      for it in range((n_entries + lanes - 1) // lanes):
        entry = it * lanes + lane
        has_entry = entry < n_entries
        hrow = int(0)
        hcol = int(0)
        hval = float(0.0)
        if has_entry:
          bc = _triangle_row(entry)
          br = entry - bc * (bc + 1) // 2
          li = br
          lj = bc
          if block[0] == 0:
            li = dof2row_in[worldid, efc_J_colind_in[worldid, 0, head_adr + br]] - vbase
            lj = dof2row_in[worldid, efc_J_colind_in[worldid, 0, head_adr + bc]] - vbase
          # not the DOFs of a sleeping tree, which are outside the group
          if li >= 0 and li < ndof and lj >= 0 and lj < ndof:
            hrow = wp.min(li, lj)
            hcol = wp.max(li, lj)
            hval = hessian_entry(efc_J_in, terms, rowadr, worldid, br, bc, condim)
          else:
            has_entry = False
        if wp.static(tile):
          # every lane has an entry of its own
          wp.tile_scatter_add(H_out, hrow, hcol, hval, has_entry, False)
        elif has_entry and hval != 0.0:
          # lanes are at different contacts
          wp.atomic_add(H_out, hrow, hcol, hval)  # kernel_analyzer: ignore[atomic]

  return func


def _tile_newton_cone(n: int, ntile: int, max_condim: int):
  """_tile_newton for elliptic cones: the contacts in the cone's middle zone on top of H."""
  add_cone_contacts = _add_cone_contacts(max_condim, True)
  R = n - _TILE
  PAD = max(ntile * _TILE - n, 1)

  @wp.func
  def func(
    # Model:
    opt_impratio_invsqrt: wp.array[float],
    # Data in:
    contact_friction_in: wp.array[types.vec5],
    contact_dim_in: wp.array[int],
    contact_efc_address_in: wp.array2d[int],
    efc_id_in: wp.array2d[int],
    efc_J_rownnz_in: wp.array2d[int],
    efc_J_rowadr_in: wp.array2d[int],
    efc_J_colind_in: wp.array3d[int],
    efc_J_in: wp.array3d[float],
    efc_D_in: wp.array2d[float],
    efc_state_in: wp.array2d[int],
    # In:
    dof2row_in: wp.array2d[int],
    row_jaref_in: wp.array2d[float],
    worldid: int,
    row0: int,
    nrow: int,
    block: wp.vec4i,
    vbase: int,
    ndof: int,
    lane: int,
    ncone: int,
    H_in: wp.array2d[float],
    hrow0: int,
    grad_in: wp.array[float],
    # Out:
    cone_rows_out: wp.array2d[int],
    search_out: wp.array[float],
  ) -> wp.vec2:
    if wp.static(ntile == 1):
      U = wp.tile_load(H_in, shape=(n, n), offset=(hrow0, 0), storage="shared")
    else:
      # the block's upper tiles (0, 0), (0, 1), (1, 1), cut to n (as _tile_newton)
      U = wp.tile_zeros(shape=(n, n), dtype=float, storage="shared")
      wp.tile_assign(U, wp.tile_load(H_in, shape=(_TILE, _TILE), offset=(hrow0, 0)))
      wp.tile_assign(U, wp.tile_load(H_in, shape=(_TILE, R), offset=(hrow0 + _TILE, 0)), offset=(0, _TILE))
      wp.tile_assign(U, wp.tile_load(H_in, shape=(R, R), offset=(hrow0 + 3 * _TILE, 0)), offset=(_TILE, _TILE))
    # ncone: the group's rows in the cone's middle zone
    if ncone > 0:
      add_cone_contacts(
        opt_impratio_invsqrt,
        contact_friction_in,
        contact_dim_in,
        contact_efc_address_in,
        efc_id_in,
        efc_J_rownnz_in,
        efc_J_rowadr_in,
        efc_J_colind_in,
        efc_J_in,
        efc_D_in,
        efc_state_in,
        dof2row_in,
        row_jaref_in,
        worldid,
        row0,
        nrow,
        block,
        vbase,
        ndof,
        lane,
        cone_rows_out,
        U,
      )
    wp.tile_cholesky_inplace(U, fill_mode="upper", zero_opposite=False)
    b = wp.tile_load(grad_in, shape=n, offset=vbase)
    x = wp.tile_cholesky_solve(U, b, fill_mode="upper")
    wp.tile_store(search_out, wp.tile_map(wp.neg, x), offset=vbase)
    if wp.static(n < ntile * _TILE):
      # the group's DOF rows past n are padding
      wp.tile_store(search_out, wp.tile_zeros(shape=PAD, dtype=float), offset=vbase + n)
    return wp.tile_reduce(wp.add, wp.tile_map(solve_search_sums, b, x))[0]

  return func


@wp.func
def _dof_row(
  # Data in:
  map_dof2idof_in: wp.array2d[int],
  # In:
  worldid: int,
  dofid: int,
  g: int,
  group_idofadr_in: wp.array2d[int],
  tilebase_in: wp.array2d[int],
  ntile_in: wp.array2d[int],
  vbase_in: wp.array2d[int],
  nrow: int,
  # Out:
  row2dof_out: wp.array2d[int],
  dof2row_out: wp.array2d[int],
  dof_poolrow_out: wp.array2d[int],
  dof_local_out: wp.array2d[int],
) -> int:
  """A DOF's aligned row (-1 outside the awake groups), pool row (first tile column) and index."""
  row = int(-1)
  poolrow = int(-1)
  local = int(-1)
  if g >= 0:
    ntile = ntile_in[worldid, g]
    if ntile > 0:
      local = map_dof2idof_in[worldid, dofid] - group_idofadr_in[worldid, g]
      row = vbase_in[worldid, g] + local
      poolrow = _TILE * (tilebase_in[worldid, g] + (local // _TILE) * ntile) + local % _TILE
      row2dof_out[worldid, row] = dofid
  # a row of a group can have nonzeros on a sleeping tree's DOFs, which are in no group: they map
  # to the last row, where the start point and the search stay zero
  dof2row_out[worldid, dofid] = wp.where(row >= 0, row, nrow - 1)
  dof_poolrow_out[worldid, dofid] = poolrow
  dof_local_out[worldid, dofid] = local
  return row


@wp.kernel
def _dofs(
  # Model:
  dof_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  qfrc_smooth_in: wp.array2d[float],
  qacc_smooth_in: wp.array2d[float],
  efc_Ma_in: wp.array2d[float],
  map_dof2idof_in: wp.array2d[int],
  # In:
  qacc0_in: wp.array2d[float],
  dof_group_in: wp.array2d[int],
  group_idofadr_in: wp.array2d[int],
  tilebase_in: wp.array2d[int],
  ntile_in: wp.array2d[int],
  vbase_in: wp.array2d[int],
  # Data out:
  qacc_out: wp.array2d[float],
  qfrc_constraint_out: wp.array2d[float],
  efc_Ma_out: wp.array2d[float],
  # Out:
  row2dof_out: wp.array2d[int],
  dof2row_out: wp.array2d[int],
  dof_poolrow_out: wp.array2d[int],
  dof_local_out: wp.array2d[int],
  iqacc_out: wp.array2d[float],
  iqfrc_smooth_out: wp.array2d[float],
  iMa_out: wp.array2d[float],
):
  """A DOF's rows (_dof_row), start point and smooth force.

  DOFs outside all groups have no constraints (M qacc_smooth = qfrc_smooth); sleeping ones rest.
  """
  worldid, dofid = wp.tid()
  g = dof_group_in[worldid, dofid]
  row = _dof_row(
    map_dof2idof_in,
    worldid,
    dofid,
    g,
    group_idofadr_in,
    tilebase_in,
    ntile_in,
    vbase_in,
    iqacc_out.shape[1],
    row2dof_out,
    dof2row_out,
    dof_poolrow_out,
    dof_local_out,
  )
  if row >= 0:
    iqacc_out[worldid, row] = qacc0_in[worldid, dofid]
    iqfrc_smooth_out[worldid, row] = qfrc_smooth_in[worldid, dofid]
    iMa_out[worldid, row] = efc_Ma_in[worldid, dofid]
  if tree_awake_in:
    if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
      qacc_out[worldid, dofid] = 0.0
      qfrc_constraint_out[worldid, dofid] = 0.0
      efc_Ma_out[worldid, dofid] = 0.0
      return
  if g < 0:
    qacc_out[worldid, dofid] = qacc_smooth_in[worldid, dofid]
    qfrc_constraint_out[worldid, dofid] = 0.0
    efc_Ma_out[worldid, dofid] = qfrc_smooth_in[worldid, dofid]


def _create_context(
  nworld: int, nv: int, ntree: int, njmax: int, cone: int, row_jaref: wp.array2d[float] | None = None
) -> types.IslandContext:
  """The solver's state for these sizes and cone (row_jaref: the caller's, solve_hessian)."""
  ntile_pool, nrow = _island_pool_size(nv, ntree, _TILE)
  # the last row is no group's: DOFs outside the groups map to it (see _dofs)
  nrow += _TILE
  elliptic = cone == types.ConeType.ELLIPTIC
  pool = (nworld, ntile_pool * _TILE, _TILE)
  return types.IslandContext(
    tilebase=wp.empty((nworld, ntree), dtype=int),
    ntile=wp.empty((nworld, ntree), dtype=int),
    vbase=wp.empty((nworld, ntree), dtype=int),
    row2dof=wp.empty((nworld, nrow), dtype=int),
    dof2row=wp.empty((nworld, nv), dtype=int),
    dof_poolrow=wp.empty((nworld, nv), dtype=int),
    dof_local=wp.empty((nworld, nv), dtype=int),
    qacc=wp.empty((nworld, nrow), dtype=float),
    Ma=wp.empty((nworld, nrow), dtype=float),
    qfrc_smooth=wp.empty((nworld, nrow), dtype=float),
    frc=wp.empty((nworld, nrow), dtype=float),
    grad=wp.empty((nworld, nrow, 1), dtype=float),
    search=wp.empty((nworld, nrow, 1), dtype=float),
    mv=wp.empty((nworld, nrow), dtype=float),
    row_jaref=wp.empty((nworld, njmax), dtype=float) if row_jaref is None else row_jaref,
    row_jv=wp.empty((nworld, njmax), dtype=float),
    # the megakernel's
    row_quad=wp.empty((nworld, njmax), dtype=bool),
    row_w=wp.empty((nworld, njmax), dtype=float),
    cone_rows=wp.empty((nworld, njmax) if elliptic else (0, 0), dtype=int),
    row_cone=wp.empty((nworld, njmax) if elliptic else (0, 0), dtype=wp.vec3),
    H=wp.empty(pool, dtype=float),
    # only groups factored blocked have a factor apart from H
    U=wp.empty(pool if nv > _ONE_TILE_NV else (0, 0, 0), dtype=float),
    scale=wp.empty((nworld, ntree), dtype=float),
    done=wp.empty((nworld, ntree), dtype=bool),
    niter=wp.empty((nworld, ntree), dtype=int),
    alpha=wp.empty((nworld, ntree), dtype=float),
    improvement=wp.empty((nworld, ntree), dtype=float),
    search_dot=wp.empty((nworld, ntree), dtype=float),
    newton_decrement=wp.empty((nworld, ntree), dtype=float),
    changed=wp.empty((nworld, ntree), dtype=bool),
    state_changed=wp.empty((nworld, ntree), dtype=bool),
    search_unchanged=wp.empty((nworld, ntree), dtype=bool),
    grad_scale=wp.empty((nworld, ntree), dtype=float),
    group_count=wp.empty(4, dtype=int),
    world_done=wp.empty(nworld, dtype=bool),
    group_list=wp.empty((4, nworld * ntree), dtype=int),
  )


@wp.kernel(module="unique", enable_backward=False, grid_stride=False)
def _reset_counts(
  # Data out:
  solver_niter_out: wp.array[int],
  # Out:
  group_count_out: wp.array[int],
):
  """Zero the iteration counts, and the global counters before _group_layout counts the groups."""
  worldid = wp.tid()
  solver_niter_out[worldid] = 0
  if worldid == 0:
    for i in range(group_count_out.shape[0]):
      group_count_out[i] = 0


def _nblock(d: types.Data, per_sm: int = 1) -> int:
  """Persistent blocks for the group kernels (they stride over the groups that exist)."""
  # at least one (a CPU device has no SMs), at most one per possible group
  ngroup_max = d.island_groups.group_nv.size
  return max(1, min(ngroup_max, wp.get_device().sm_count * _BLOCKS_PER_SM * per_sm))


def _seed_pool(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups):
  """H = M (identity on padding) for the groups with sparse rows."""
  wp.launch_tiled(
    _pool_seed,
    dim=_nblock(d),
    inputs=[
      m.ntree,
      m.dof_treeid,
      m.tree_dofadr,
      m.tree_dofnum,
      m.M_rownnz,
      m.M_rowadr,
      m.M_colind,
      m.M_hinit_i,
      d.nf,
      d.M,
      d.efc.J_rownnz,
      d.efc.D,
      d.efc.state,
      d.dof_frictionadr,
      g.group_nv,
      _nblock(d),
      ctx.group_count,
      ctx.group_list,
      ctx.row2dof,
      ctx.tilebase,
      ctx.ntile,
      ctx.vbase,
      g.group_dense,
    ],
    outputs=[ctx.H],
    block_dim=_GROUP_BLOCK_DIM,
  )


def _assemble_h(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups):
  """H = M + J'DJ over the quadratic rows at the start point.

  The megakernel adds the contacts in the cone's middle zone of an elliptic model when it factors.
  """

  def sparse_h():
    # dense rows have no constraint groups
    block_dim = m.block_dim.update_gradient_JTDAJ_sparse
    kernel = JTDACJ_sparse(types.ConeType.PYRAMIDAL, 3, block_dim, _TILE)
    groups_per_world = jtdaj_groups_per_world(d.nworld, d.njmax, kernel)
    wp.launch(
      kernel,
      dim=(d.nworld, groups_per_world, JTDAJ_THREADS_PER_GROUP),
      inputs=[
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
        ctx.dof_poolrow,
        ctx.dof_local,
        ctx.row_jaref,
        ctx.world_done,
        groups_per_world,
      ],
      outputs=[ctx.H],
      block_dim=block_dim,
    )

  def dense_h():
    wp.launch_tiled(
      _dense_rows_h(island.dense_width(m)),
      dim=_nblock(d),
      inputs=[
        m.ntree,
        m.dof_treeid,
        m.tree_dofadr,
        m.tree_dofnum,
        m.M_rownnz,
        m.M_rowadr,
        m.M_colind,
        m.M_hinit_i,
        d.M,
        d.efc.D,
        d.efc.state,
        ctx.group_count,
        ctx.group_list,
        _nblock(d),
        g.group_dense,
        g.group_nv,
        ctx.tilebase,
        ctx.vbase,
        ctx.row2dof,
        d.efc.J,
      ],
      outputs=[ctx.H],
      block_dim=_GROUP_BLOCK_DIM,
    )

  _seed_pool(m, d, ctx, g)
  sparse_h()
  dense_h()


def _launch_rows(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups):
  """An elliptic model's constraint state at the start point."""
  rows_kernel = _rows()
  rows_lanes = efc_threads_per_world(d.nworld, d.njmax, d.qacc.device, rows_kernel)
  wp.launch(
    rows_kernel,
    dim=(d.nworld, rows_lanes),
    inputs=[
      m.opt.impratio_invsqrt,
      d.nefc,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.frictionloss,
      g.efc_group,
      ctx.done,
      ctx.row_jaref,
      rows_lanes,
    ],
    outputs=[
      d.efc.force,
      d.efc.state,
      None,
      None,
      None,
    ],
  )


def _problems(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups) -> IslandProblems:
  """The groups as the linesearch's problems."""
  flat = d.nworld * m.ntree
  problems = IslandProblems()
  problems.ntree = m.ntree
  problems.rowadr = g.group_iefcadr.reshape(flat)
  problems.dofadr = ctx.vbase.reshape(flat)
  problems.ndof = g.group_nv.reshape(flat)
  problems.frc = ctx.frc
  problems.niter = ctx.niter.reshape(flat)
  problems.grad_scale = ctx.grad_scale.reshape(flat)
  problems.changed = ctx.changed.reshape(flat)
  problems.state_changed = ctx.state_changed.reshape(flat)
  return problems


@cache_kernel
def _megakernel(
  width: int,
  ls_iterations: int,
  warn_overflow: int,
  wide: bool,
  blocked_rows: int,
  iterate: bool,
  block_dim: int,
  elliptic: bool,
  max_condim: int,
  rhs: bool = False,
):
  """A group's solve in one block, from the rows and H at the start point.

  The first round finds the direction there, the later ones run a Newton iteration each.

  wide: the groups of more than one tile (sparse rows; one tile of up to 48 DOFs or blocked), else
  those of one tile (dense or sparse rows). blocked_rows: 0 for models without blocked groups.
  iterate: False without iterations, which need the forces at the start point but no direction.
  elliptic: H holds the quadratic rows; the contacts in the cone's middle zone are added to what is
  factored (as solver._incremental_elliptic).
  rhs: only the first round's direction, for the gradient in grad_out (solve_hessian).
  """
  WIDE = wide
  RHS = rhs
  STAGE = MEGAKERNEL_STAGE_ROWS
  # every lane stages an entry of a row: the tile assignments of a block are collective
  STAGE_W = -(-width // block_dim) * block_dim
  HALF = _TILE // 2
  BS = types.TILE_SIZE_JTDAJ_DENSE
  ELLIPTIC = elliptic
  linesearch = linesearch_iterative_kernel_func(
    ls_iterations,
    types.ConeType.ELLIPTIC if elliptic else types.ConeType.PYRAMIDAL,
    False,
    True,
    True,
    warn_overflow,
    False,
    False,
    True,
    True,
  )
  if elliptic and wide:
    cone48 = _tile_newton_cone(_ONE_TILE_NV, 2, max_condim)
    add_cone_contacts = _add_cone_contacts(max_condim, False)
  elif elliptic:
    full_cone = _tile_newton_cone(_TILE, 1, max_condim)
    half_cone = _tile_newton_cone(_TILE // 2, 1, max_condim)
  ROW = constraint_row(False)
  row_dot = _row_dot(width)
  record_done = _record_done(warn_overflow)
  BLOCKED = blocked_rows > 0
  ITERATE = iterate
  if wide:
    newton48 = _tile_newton(_ONE_TILE_NV, 2)
    if BLOCKED:
      # elliptic cones: H and the cone contacts are in the factor's place
      factorize = create_blocked_cholesky_augmented_factorize_solve_newton_func(
        BS, blocked_rows, blocked_rows, 0 if elliptic else _TILE
      )
      solve_only = create_blocked_cholesky_solve_newton_func(BS, blocked_rows, blocked_rows)
  else:
    full = _tile_newton(_TILE, 1)
    half = _tile_newton(HALF, 1)

  @wp.kernel(
    module="unique",
    enable_backward=False,
    module_options={"enable_mathdx_gemm": False, "max_unroll": width, "block_dim": block_dim},
    # the register bound of the world solver's megakernel
    launch_bounds=(block_dim, max(1, MEGAKERNEL_THREADS_PER_SM // block_dim)),
  )
  def kernel(
    # Model:
    ntree: int,
    opt_tolerance: wp.array[float],
    opt_ls_tolerance: wp.array[float],
    opt_iterations: int,
    opt_impratio_invsqrt: wp.array[float],
    M_mulm_rowadr: wp.array[int],
    M_mulm_entry: wp.array[wp.uint64],
    # Data in:
    M_in: wp.array2d[float],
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
    group_count_in: wp.array[int],
    group_list_in: wp.array2d[int],
    nblock: int,
    group_nefc_in: wp.array[int],
    group_dense_in: wp.array[wp.vec4i],
    tilebase_in: wp.array[int],
    ntile_in: wp.array[int],
    row2dof_in: wp.array2d[int],
    dof2row_in: wp.array2d[int],
    scale_in: wp.array[float],
    iqfrc_smooth_in: wp.array2d[float],
    problems: IslandProblems,
    # Data out:
    solver_niter_out: wp.array[int],
    efc_force_out: wp.array2d[float],
    efc_state_out: wp.array2d[int],
    overflow_out: wp.array[int],
    # Out:
    iqacc_out: wp.array2d[float],
    iMa_out: wp.array2d[float],
    grad_out: wp.array2d[float],
    search_out: wp.array2d[float],
    mv_out: wp.array2d[float],
    row_jaref_out: wp.array2d[float],
    row_jv_out: wp.array2d[float],
    row_cone_out: wp.array2d[wp.vec3],
    row_quad_out: wp.array2d[bool],
    row_w_out: wp.array2d[float],
    cone_rows_out: wp.array2d[int],
    cone_coef_out: wp.array2d[types.vec6],
    cone_weight_out: wp.array2d[float],
    cone_base_out: wp.array2d[int],
    H_out: wp.array3d[float],
    U_out: wp.array3d[float],
    done_out: wp.array[bool],
    alpha_out: wp.array[float],
    improvement_out: wp.array[float],
    search_dot_out: wp.array[float],
    newton_decrement_out: wp.array[float],
    search_unchanged_out: wp.array[bool],
  ):
    slot, lane = wp.tid()
    lanes = wp.block_dim()
    nunit = group_count_in[1]
    if wp.static(WIDE):
      nunit = group_count_in[2] + group_count_in[3]
    else:
      stage_rows = wp.tile_zeros(shape=(wp.static(STAGE), wp.static(STAGE_W)), dtype=float, storage="shared")
      stage_sign = wp.tile_zeros(shape=(wp.static(STAGE),), dtype=float, storage="shared")
    # persistent blocks stride over the listed groups
    for p in range(slot, nunit, nblock):
      # a blocked group's factor holds cone contacts (elliptic cones): the next one is made anew
      factor_cone = bool(False)
      for _iter in range(opt_iterations + 1):
        # read again in the loop: a loop-invariant index keeps every array's row address in a
        # register across the iterations (see solver._solve_megakernel)
        u = int(0)
        if wp.static(WIDE):
          if p < group_count_in[2]:
            u = group_list_in[2, p]
          else:
            u = group_list_in[3, p - group_count_in[2]]
        else:
          u = group_list_in[1, p]
        if done_out[u]:
          break
        worldid = u // ntree
        n = problems.ndof[u]
        vbase = problems.dofadr[u]
        nrow = group_nefc_in[u]
        row0 = problems.rowadr[u]
        ntile = ntile_in[u]
        tilebase = tilebase_in[u]
        dense = False
        block = wp.vec4i(0)
        stride = int(0)
        if wp.static(not WIDE):
          block = group_dense_in[u]
          dense = block[0] > 0
          stride = island.dense_stride(n)

        # the first round has the rows and H of the start point (_init_rows, _assemble_h)
        first = _iter == 0
        state_changed = bool(False)
        # rows in the cone's middle zone, whose contacts are not in H
        ncone = int(0)
        if wp.static(ELLIPTIC):
          if first:
            # H holds the quadratic rows (_assemble_h)
            for r in range(lane, nrow, lanes):
              state = efc_state_out[worldid, row0 + r]
              row_quad_out[worldid, row0 + r] = state == types.ConstraintState.QUADRATIC.value
              if state == types.ConstraintState.CONE.value:
                ncone += 1
        if not first:
          # M search and J search, unless the search direction is kept
          if not search_unchanged_out[u]:
            _mul_m_rows(M_mulm_rowadr, M_mulm_entry, M_in, row2dof_in, search_out, worldid, vbase, n, lane, lanes, mv_out)
            for r in range(lane, nrow, lanes):
              row_jv_out[worldid, row0 + r] = wp.static(row_dot)(
                efc_J_rownnz_in,
                efc_J_rowadr_in,
                efc_J_colind_in,
                efc_J_in,
                dof2row_in,
                search_out,
                worldid,
                row0 + r,
                block,
                vbase,
              )
          tile_sync()

          linesearch(
            0,
            opt_tolerance,
            opt_ls_tolerance,
            opt_impratio_invsqrt,
            group_nefc_in,
            group_nefc_in,
            group_nefc_in,
            iqfrc_smooth_in,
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
            u,
            lane,
            scale_in,
            problems.grad_scale,
            newton_decrement_out,
            search_unchanged_out,
            row_jaref_out,
            search_out,
            search_dot_out,
            mv_out,
            row_jv_out,
            row_cone_out,
            done_out,
            problems,
            PressureLinesearch(),
            iqacc_out,
            efc_force_out,
            efc_state_out,
            iMa_out,
            overflow_out,
            row_jaref_out,
            row_jv_out,
            row_cone_out,
            improvement_out,
            alpha_out,
            search_unchanged_out,
            row_jaref_out,
          )
          tile_sync()

          # force and state of the rows at the new point (as _rows); rows that flip are weighted
          # rows flipped in or out of the quadratic zone, rows that changed state, cone rows
          flips = wp.vec3i(0)
          for r in range(lane, nrow, lanes):
            row = row0 + r
            constraint_type = efc_type_in[worldid, row]
            old_state = efc_state_out[worldid, row]
            state = wp.static(ROW)(
              opt_impratio_invsqrt,
              contact_friction_in,
              contact_dim_in,
              contact_efc_address_in,
              efc_type_in,
              efc_id_in,
              efc_D_in,
              efc_frictionloss_in,
              worldid,
              row,
              is_equality_row(constraint_type),
              is_friction_row(constraint_type),
              row_jaref_out,
              efc_force_out,
              efc_state_out,
              cone_coef_out,
              cone_weight_out,
              cone_base_out,
            )
            if old_state != state:
              flips[1] += 1
            if state == types.ConstraintState.CONE.value:
              flips[2] += 1
            quad = state == types.ConstraintState.QUADRATIC.value
            w = float(0.0)
            if quad != row_quad_out[worldid, row]:
              row_quad_out[worldid, row] = quad
              w = wp.where(quad, efc_D_in[worldid, row], -efc_D_in[worldid, row])
              flips[0] += 1
            row_w_out[worldid, row] = w
          flips = wp.tile_reduce(wp.add, wp.tile(flips, preserve_type=True))[0]
          ncone = flips[2]
          # the linesearch has set the flag for a step that is rounding noise
          state_changed = flips[1] > 0 or problems.state_changed[u]
          if lane == 0:
            if flips[1] > 0:
              problems.state_changed[u] = True
            if flips[0] > 0:
              problems.changed[u] = True
          tile_sync()

          # the flipped rows' rank-1 updates of H: the lanes split its upper triangle
          if flips[0] > 0 and dense:
            # dense rows go through shared memory once, a few at a time (solver._solve_megakernel)
            if wp.static(not WIDE):
              nstage = int(0)
              for r in range(nrow):
                w = row_w_out[worldid, row0 + r]
                if w != 0.0:
                  adr = block[1] + r * stride
                  # every thread makes the same tile assignments
                  stage_sign[nstage] = w
                  for c in range(lane, wp.static(STAGE_W), lanes):
                    value = float(0.0)
                    if c < n:
                      value = efc_J_in[worldid, 0, adr + c]
                    stage_rows[nstage, c] = value
                  nstage += 1
                if nstage == wp.static(STAGE) or (r == nrow - 1 and nstage > 0):
                  tile_sync()
                  for entry in range(lane, n * (n + 1) // 2, lanes):
                    # the float root is exact below row 4607: a dense group has at most 528 entries
                    i = int((wp.sqrt(float(8 * entry + 1)) - 1.0) * 0.5)
                    j = entry - i * (i + 1) // 2
                    delta = float(0.0)
                    # only the rows staged now (the others hold an earlier group's), unrolled
                    for k in range(wp.static(STAGE)):
                      if k < nstage:
                        delta += stage_sign[k] * stage_rows[k, i] * stage_rows[k, j]
                    rc = _pool_rc(tilebase, ntile, i, j)
                    H_out[worldid, rc[0], rc[1]] += delta
                  tile_sync()
                  nstage = 0
          elif flips[0] > 0:
            for r in range(nrow):
              w = row_w_out[worldid, row0 + r]
              if w != 0.0:
                rowadr = efc_J_rowadr_in[worldid, row0 + r]
                rownnz = efc_J_rownnz_in[worldid, row0 + r]
                for entry in range(lane, rownnz * (rownnz + 1) // 2, lanes):
                  i = _triangle_row(entry)
                  j = entry - i * (i + 1) // 2
                  h = w * efc_J_in[worldid, 0, rowadr + i] * efc_J_in[worldid, 0, rowadr + j]
                  li = dof2row_in[worldid, efc_J_colind_in[worldid, 0, rowadr + i]] - vbase
                  lj = dof2row_in[worldid, efc_J_colind_in[worldid, 0, rowadr + j]] - vbase
                  # not the DOFs of a sleeping tree, which are outside the group
                  if h != 0.0 and li >= 0 and li < n and lj >= 0 and lj < n:
                    rc = _pool_rc(tilebase, ntile, li, lj)
                    # an entry of H belongs to other lanes in other rows, which run beside this
                    wp.atomic_add(H_out[worldid, rc[0]], rc[1], h)  # kernel_analyzer: ignore[atomic]
            tile_sync()

        if wp.static(ELLIPTIC):
          if first:
            ncone = wp.tile_reduce(wp.add, wp.tile(ncone))[0]
            tile_sync()
          elif ncone > 0:
            # the curvature of a contact in the cone's middle zone changes with every iterate
            state_changed = True
            if lane == 0:
              problems.state_changed[u] = True

        niter = problems.niter[u]
        stable = _stable(niter, state_changed)
        if not stable:
          if wp.static(not RHS):
            # J'force of sparse rows (zeroed by _group_layout and the linesearch)
            if not dense:
              for r in range(lane, nrow, lanes):
                force = efc_force_out[worldid, row0 + r]
                if force != 0.0:
                  rowadr = efc_J_rowadr_in[worldid, row0 + r]
                  for k in range(efc_J_rownnz_in[worldid, row0 + r]):
                    adr = rowadr + k
                    wp.atomic_add(
                      problems.frc[worldid],
                      dof2row_in[worldid, efc_J_colind_in[worldid, 0, adr]],
                      efc_J_in[worldid, 0, adr] * force,
                    )  # kernel_analyzer: ignore[atomic]
              tile_sync()
            _group_gradient(
              efc_J_in,
              efc_force_out,
              iMa_out,
              iqfrc_smooth_in,
              worldid,
              block,
              vbase,
              ntile * _TILE,
              lane,
              lanes,
              problems.frc,
              grad_out,
            )
            tile_sync()
          if wp.static(ITERATE):
            # the Newton direction (slower in a function of its own)
            sums = wp.vec2(0.0)
            hrow0 = _TILE * tilebase
            if wp.static(not WIDE and ELLIPTIC):
              if n <= HALF:
                sums = wp.static(half_cone)(
                  opt_impratio_invsqrt,
                  contact_friction_in,
                  contact_dim_in,
                  contact_efc_address_in,
                  efc_id_in,
                  efc_J_rownnz_in,
                  efc_J_rowadr_in,
                  efc_J_colind_in,
                  efc_J_in,
                  efc_D_in,
                  efc_state_out,
                  dof2row_in,
                  row_jaref_out,
                  worldid,
                  row0,
                  nrow,
                  block,
                  vbase,
                  n,
                  lane,
                  ncone,
                  H_out[worldid],
                  hrow0,
                  grad_out[worldid],
                  cone_rows_out,
                  search_out[worldid],
                )
              else:
                sums = wp.static(full_cone)(
                  opt_impratio_invsqrt,
                  contact_friction_in,
                  contact_dim_in,
                  contact_efc_address_in,
                  efc_id_in,
                  efc_J_rownnz_in,
                  efc_J_rowadr_in,
                  efc_J_colind_in,
                  efc_J_in,
                  efc_D_in,
                  efc_state_out,
                  dof2row_in,
                  row_jaref_out,
                  worldid,
                  row0,
                  nrow,
                  block,
                  vbase,
                  n,
                  lane,
                  ncone,
                  H_out[worldid],
                  hrow0,
                  grad_out[worldid],
                  cone_rows_out,
                  search_out[worldid],
                )
            elif wp.static(not WIDE):
              if n <= HALF:
                sums = wp.static(half)(H_out[worldid], hrow0, grad_out[worldid], vbase, search_out[worldid])
              else:
                sums = wp.static(full)(H_out[worldid], hrow0, grad_out[worldid], vbase, search_out[worldid])
            elif wp.static(BLOCKED):
              if n <= _ONE_TILE_NV:
                if wp.static(ELLIPTIC):
                  sums = wp.static(cone48)(
                    opt_impratio_invsqrt,
                    contact_friction_in,
                    contact_dim_in,
                    contact_efc_address_in,
                    efc_id_in,
                    efc_J_rownnz_in,
                    efc_J_rowadr_in,
                    efc_J_colind_in,
                    efc_J_in,
                    efc_D_in,
                    efc_state_out,
                    dof2row_in,
                    row_jaref_out,
                    worldid,
                    row0,
                    nrow,
                    block,
                    vbase,
                    n,
                    lane,
                    ncone,
                    H_out[worldid],
                    hrow0,
                    grad_out[worldid],
                    cone_rows_out,
                    search_out[worldid],
                  )
                else:
                  sums = wp.static(newton48)(H_out[worldid], hrow0, grad_out[worldid], vbase, search_out[worldid])
              else:
                R = ntile * _TILE
                # with the augmented row
                size = (n + BS) // BS * BS
                A = wp.array(
                  ptr=U_out[worldid].ptr + wp.uint64(tilebase) * wp.uint64(_TILE * _TILE * 4), shape=(R, R), dtype=float
                )
                b = wp.array(
                  ptr=grad_out[worldid].ptr + wp.uint64(vbase) * wp.uint64(4), shape=(wp.static(blocked_rows), 1), dtype=float
                )
                x = wp.array(
                  ptr=search_out[worldid].ptr + wp.uint64(vbase) * wp.uint64(4), shape=(wp.static(blocked_rows), 1), dtype=float
                )
                if wp.static(ELLIPTIC):
                  # the factor holds the cone contacts of the point it was made at
                  if problems.changed[u] or first or ncone > 0 or factor_cone:
                    factor_cone = ncone > 0
                    # H's upper tiles that cover size (the factorization reads no others)
                    nt = (size + _TILE - 1) // _TILE
                    for ti in range(nt):
                      for tj in range(ti, nt):
                        wp.tile_store(
                          A,
                          wp.tile_load(H_out[worldid], shape=(_TILE, _TILE), offset=(_TILE * (tilebase + ti * ntile + tj), 0)),
                          offset=(ti * _TILE, tj * _TILE),
                        )
                    tile_sync()
                    if ncone > 0:
                      wp.static(add_cone_contacts)(
                        opt_impratio_invsqrt,
                        contact_friction_in,
                        contact_dim_in,
                        contact_efc_address_in,
                        efc_id_in,
                        efc_J_rownnz_in,
                        efc_J_rowadr_in,
                        efc_J_colind_in,
                        efc_J_in,
                        efc_D_in,
                        efc_state_out,
                        dof2row_in,
                        row_jaref_out,
                        worldid,
                        row0,
                        nrow,
                        block,
                        vbase,
                        n,
                        lane,
                        cone_rows_out,
                        A,
                      )
                      tile_sync()
                    sums = wp.static(factorize)(A, b, size, A, x)
                  else:
                    sums = wp.static(solve_only)(A, b, size, x)
                elif problems.changed[u] or first:
                  H = wp.array(
                    ptr=H_out[worldid].ptr + wp.uint64(tilebase) * wp.uint64(_TILE * _TILE * 4),
                    shape=(ntile * ntile * _TILE, _TILE),
                    dtype=float,
                  )
                  sums = wp.static(factorize)(H, b, size, A, x)
                else:
                  sums = wp.static(solve_only)(A, b, size, x)
                tile_sync()  # every thread has read the flag
            elif wp.static(ELLIPTIC):
              sums = wp.static(cone48)(
                opt_impratio_invsqrt,
                contact_friction_in,
                contact_dim_in,
                contact_efc_address_in,
                efc_id_in,
                efc_J_rownnz_in,
                efc_J_rowadr_in,
                efc_J_colind_in,
                efc_J_in,
                efc_D_in,
                efc_state_out,
                dof2row_in,
                row_jaref_out,
                worldid,
                row0,
                nrow,
                block,
                vbase,
                n,
                lane,
                ncone,
                H_out[worldid],
                hrow0,
                grad_out[worldid],
                cone_rows_out,
                search_out[worldid],
              )
            else:
              sums = wp.static(newton48)(H_out[worldid], hrow0, grad_out[worldid], vbase, search_out[worldid])
            if lane == 0:
              problems.changed[u] = False
              search_dot_out[u] = sums[0]
              newton_decrement_out[u] = sums[1]
              problems.grad_scale[u] = 1.0
          tile_sync()

        # no test at the start point
        if first:
          if lane == 0:
            search_unchanged_out[u] = False
            # the direction alone; not a loop of one round: Warp unrolls loops holding wp.static,
            # and the unrolled break would leave the block's loop over its groups
            if opt_iterations == 0 or wp.static(RHS):
              done_out[u] = True
          tile_sync()
          continue

        # the convergence test (as solver._solve_done)
        grad_dot = float(0.0)
        for la in range(lane, n, lanes):
          grad_dot += grad_out[worldid, vbase + la] * grad_out[worldid, vbase + la]
        grad_dot = wp.tile_reduce(wp.add, wp.tile(grad_dot))[0]
        grad_scale = problems.grad_scale[u]
        converged = newton_converged(
          opt_tolerance[worldid % opt_tolerance.shape[0]],
          scale_in[u],
          alpha_out[u],
          improvement_out[u],
          grad_dot * grad_scale * grad_scale,
          newton_decrement_out[u] * grad_scale * grad_scale,
        )
        finished = converged or niter >= opt_iterations
        if lane == 0:
          search_unchanged_out[u] = finished or stable
          if finished:
            wp.static(record_done)(opt_iterations, worldid, niter, converged, solver_niter_out, overflow_out)
            done_out[u] = True
        tile_sync()

  return kernel


def _launch_megakernel(
  m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups, wide: bool, rhs: bool = False
):
  nrow = ctx.qacc.shape[1]
  flat = d.nworld * m.ntree
  problems = _problems(m, d, ctx, g)
  block_dim = _MEGAKERNEL_BLOCK_DIM
  if wide and m.opt.cone == types.ConeType.ELLIPTIC and m.nv > _ONE_TILE_NV:
    block_dim = _MEGAKERNEL_REFACTOR_BLOCK_DIM
  wp.launch_tiled(
    _megakernel(
      island.dense_width(m),
      m.opt.ls_iterations,
      int(m.opt.warn_overflow),
      wide,
      _blocked_rows(m.nv) if m.nv > _ONE_TILE_NV else 0,
      m.opt.iterations > 0 or rhs,
      block_dim,
      m.opt.cone == types.ConeType.ELLIPTIC,
      max(3, int(m.nmaxcondim)),
      rhs,
    ),
    # persistent blocks: a block per possible group would mostly exit at once
    dim=_nblock(d),
    inputs=[
      m.ntree,
      m.opt.tolerance,
      m.opt.ls_tolerance,
      m.opt.iterations,
      m.opt.impratio_invsqrt,
      m.M_mulm_rowadr,
      m.M_mulm_entry,
      d.M,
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
      ctx.group_count,
      ctx.group_list,
      _nblock(d),
      g.group_nefc.reshape(flat),
      g.group_dense.reshape(flat),
      ctx.tilebase.reshape(flat),
      ctx.ntile.reshape(flat),
      ctx.row2dof,
      ctx.dof2row,
      ctx.scale.reshape(flat),
      ctx.qfrc_smooth,
      problems,
    ],
    outputs=[
      d.solver_niter,
      d.efc.force,
      d.efc.state,
      d.overflow,
      ctx.qacc,
      ctx.Ma,
      ctx.grad.reshape((d.nworld, nrow)),
      ctx.search.reshape((d.nworld, nrow)),
      ctx.mv,
      ctx.row_jaref,
      ctx.row_jv,
      ctx.row_cone,
      ctx.row_quad,
      ctx.row_w,
      ctx.cone_rows,
      None,
      None,
      None,
      ctx.H,
      ctx.U,
      ctx.done.reshape(flat),
      ctx.alpha.reshape(flat),
      ctx.improvement.reshape(flat),
      ctx.search_dot.reshape(flat),
      ctx.newton_decrement.reshape(flat),
      ctx.search_unchanged.reshape(flat),
    ],
    block_dim=block_dim,
  )


def _launch_megakernels(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups, rhs: bool = False):
  """Runs the groups to convergence, a block each: the wide ones beside those of one tile."""
  stream = None
  if m.nv > _TILE:
    # a second stream while capturing
    stream = side_stream(d.qacc.device)
    with wp.ScopedStream(stream):
      _launch_megakernel(m, d, ctx, g, True, rhs)
  _launch_megakernel(m, d, ctx, g, False, rhs)
  if stream is not None:
    wp.wait_stream(stream)


def _solve_groups(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups):
  """Solve the awake groups, a block per group from the direction at the start point on.

  Elliptic cones as the world solver's incremental H (solver._incremental_elliptic): H holds the
  quadratic rows, and the contacts in the cone's middle zone are added to what is factored.
  """
  elliptic = m.opt.cone == types.ConeType.ELLIPTIC
  init_kernel = _init_rows(island.dense_width(m), not elliptic)
  init_lanes = efc_threads_per_world(d.nworld, d.njmax, d.qacc.device, init_kernel)
  wp.launch(
    init_kernel,
    dim=(d.nworld, init_lanes),
    inputs=[
      m.opt.impratio_invsqrt,
      d.nefc,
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
      g.efc_group,
      g.group_dense,
      ctx.vbase,
      ctx.dof2row,
      ctx.qacc,
      ctx.done,
      init_lanes,
    ],
    outputs=[
      d.efc.force,
      d.efc.state,
      ctx.row_jaref,
      ctx.row_quad,
      None,
      None,
      None,
    ],
  )
  if elliptic:
    _launch_rows(m, d, ctx, g)
  # without iterations only the forces at the start point are needed: no H and no direction
  iterate = m.opt.iterations > 0
  if iterate:
    # H = M + J'DJ over the quadratic rows, in kernels over all rows and groups
    _assemble_h(m, d, ctx, g)
  _launch_megakernels(m, d, ctx, g)

  nrow = ctx.qacc.shape[1]
  # warp slots striding over the groups, several per block (full occupancy; no tile operations)
  nslot = _nblock(d, 4)
  wp.launch(
    _scatter_back,
    dim=(nslot, _TILE),
    inputs=[
      g.group_dense.shape[1],
      ctx.group_count,
      ctx.group_list,
      nslot,
      ctx.ntile,
      ctx.vbase,
      ctx.niter,
      ctx.state_changed,
      ctx.Ma,
      ctx.qfrc_smooth,
      ctx.grad_scale,
      ctx.row2dof,
      ctx.qacc,
      ctx.grad.reshape((d.nworld, nrow)),
    ],
    outputs=[d.qacc, d.qfrc_constraint, d.efc.Ma, ctx.frc],
    block_dim=4 * _TILE,
  )


def _layout(m: types.Model, d: types.Data, ctx: types.IslandContext, g: types.IslandGroups):
  """The awake groups' lists, pool tiles and rows, counted from a zeroed group_count."""
  wp.launch_tiled(
    _group_layout(m.ntree, _blocked_rows(m.nv), island.SCAN_CHUNK),
    dim=d.nworld,
    inputs=[
      m.tree_dofadr,
      m.tree_dofnum,
      m.M_rownnz,
      m.M_rowadr,
      d.M,
      d.tree_island,
      g.ngroup,
      g.group_nv,
      g.group_asleep,
      g.tree_group,
      g.island_group,
    ],
    outputs=[
      ctx.group_count,
      ctx.group_list,
      ctx.done,
      ctx.niter,
      ctx.alpha,
      ctx.improvement,
      ctx.scale,
      ctx.ntile,
      ctx.tilebase,
      ctx.vbase,
      ctx.row2dof,
      ctx.qacc,
      ctx.qfrc_smooth,
      ctx.frc,
      ctx.Ma,
      ctx.grad,
      ctx.search,
      ctx.mv,
      ctx.search_unchanged,
      ctx.changed,
      ctx.state_changed,
      ctx.grad_scale,
      ctx.world_done,
    ],
    block_dim=island.layout_block_dim(m),
  )


def solve(m: types.Model, d: types.Data) -> types.IslandContext:
  """Solve every island with its own Newton iteration and scatter the results back."""
  # make_constraint found the islands and wrote the rows in island order
  # allocated per solve, as the world solver's context (once in a graph capture)
  ctx = _create_context(d.nworld, m.nv, m.ntree, d.njmax, int(m.opt.cone))
  wp.launch(_reset_counts, dim=d.nworld, outputs=[d.solver_niter, ctx.group_count])
  # islands are solved in groups (see island.MERGE_NV)
  g = island.group_buffers(m, d)
  _layout(m, d, ctx, g)
  # the start point (as the world solver: the warmstart, without it qacc_smooth) and M qacc there
  qacc0 = d.qacc_smooth if m.opt.disableflags & types.DisableBit.WARMSTART else d.qacc_warmstart
  support.mul_m(m, d, d.efc.Ma, qacc0)
  wp.launch(
    _dofs,
    dim=(d.nworld, m.nv),
    inputs=[
      m.dof_treeid,
      d.tree_awake if m.opt.enableflags & types.EnableBit.SLEEP else None,
      d.qfrc_smooth,
      d.qacc_smooth,
      d.efc.Ma,
      d.map_dof2idof,
      qacc0,
      g.dof_group,
      g.group_idofadr,
      ctx.tilebase,
      ctx.ntile,
      ctx.vbase,
    ],
    outputs=[
      d.qacc,
      d.qfrc_constraint,
      d.efc.Ma,
      ctx.row2dof,
      ctx.dof2row,
      ctx.dof_poolrow,
      ctx.dof_local,
      ctx.qacc,
      ctx.qfrc_smooth,
      ctx.Ma,
    ],
  )
  # unconditional: entering a conditional body costs more than kernels without groups
  _solve_groups(m, d, ctx, g)

  return ctx


# solver's row and Hessian functions for rows in island order (solver dispatches to them)


@wp.kernel(module="unique", enable_backward=False)
def _jaref(
  # Data in:
  nefc_in: wp.array[int],
  qacc_in: wp.array2d[float],
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  efc_aref_in: wp.array2d[float],
  map_idof2dof_in: wp.array2d[int],
  # In:
  group_idofadr_in: wp.array2d[int],
  group_dense_in: wp.array2d[wp.vec4i],
  efc_group_in: wp.array2d[int],
  done_in: wp.array[bool],
  # Out:
  Jaref_out: wp.array2d[float],
):
  """J qacc - aref of a row, dense rows' column c being their group's island-ordered DOF c."""
  worldid, row = wp.tid()
  if done_in[worldid] or row >= wp.min(nefc_in[worldid], Jaref_out.shape[1]):
    return
  g = efc_group_in[worldid, row]
  block = group_dense_in[worldid, g]
  res = float(0.0)
  if block[0] > 0:
    adr = block[1] + (row - block[3]) * island.dense_stride(block[0])
    idofadr = group_idofadr_in[worldid, g]
    for c in range(block[0]):
      res += efc_J_in[worldid, 0, adr + c] * qacc_in[worldid, map_idof2dof_in[worldid, idofadr + c]]
  else:
    rowadr = efc_J_rowadr_in[worldid, row]
    for k in range(efc_J_rownnz_in[worldid, row]):
      adr = rowadr + k
      res += efc_J_in[worldid, 0, adr] * qacc_in[worldid, efc_J_colind_in[worldid, 0, adr]]
  Jaref_out[worldid, row] = res - efc_aref_in[worldid, row]


@wp.kernel(module="unique", enable_backward=False)
def _qfrc_dense(
  # Model:
  dof_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  efc_J_in: wp.array3d[float],
  efc_force_in: wp.array2d[float],
  # In:
  dof_group_in: wp.array2d[int],
  dof_densecol_in: wp.array2d[int],
  group_dense_in: wp.array2d[wp.vec4i],
  done_in: wp.array[bool],
  # Data out:
  qfrc_constraint_out: wp.array2d[float],
):
  """J'force of a DOF's dense rows; zero for the others (_qfrc_sparse adds the sparse rows')."""
  worldid, dofid = wp.tid()
  if done_in[worldid]:
    return
  frc = float(0.0)
  awake = True
  if tree_awake_in:
    awake = tree_awake_in[worldid, dof_treeid[dofid]] != 0
  if awake:
    g = dof_group_in[worldid, dofid]
    col = dof_densecol_in[worldid, dofid]
    # a DOF has a column only in an island's group
    if col >= 0:
      block = group_dense_in[worldid, g]
      if block[0] > 0:
        stride = island.dense_stride(block[0])
        for r in range(block[2]):
          frc += efc_J_in[worldid, 0, block[1] + r * stride + col] * efc_force_in[worldid, block[3] + r]
  qfrc_constraint_out[worldid, dofid] = frc


@wp.kernel(module="unique", enable_backward=False)
def _qfrc_sparse(
  # Model:
  dof_treeid: wp.array[int],
  # Data in:
  nefc_in: wp.array[int],
  tree_awake_in: wp.array2d[int],
  efc_J_rownnz_in: wp.array2d[int],
  efc_J_rowadr_in: wp.array2d[int],
  efc_J_colind_in: wp.array3d[int],
  efc_J_in: wp.array3d[float],
  efc_force_in: wp.array2d[float],
  # In:
  done_in: wp.array[bool],
  # Data out:
  qfrc_constraint_out: wp.array2d[float],
):
  """J'force of a sparse row (dense rows have none); sleeping DOFs rest, as in solve."""
  worldid, row = wp.tid()
  if done_in[worldid] or row >= wp.min(nefc_in[worldid], efc_force_in.shape[1]):
    return
  force = efc_force_in[worldid, row]
  if force == 0.0:
    return
  rowadr = efc_J_rowadr_in[worldid, row]
  for k in range(efc_J_rownnz_in[worldid, row]):
    adr = rowadr + k
    dofid = efc_J_colind_in[worldid, 0, adr]
    if tree_awake_in:
      if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
        continue
    wp.atomic_add(qfrc_constraint_out[worldid], dofid, efc_J_in[worldid, 0, adr] * force)  # kernel_analyzer: ignore[atomic]


@wp.kernel(module="unique", enable_backward=False)
def _hessian_dofs(
  # Data in:
  map_dof2idof_in: wp.array2d[int],
  # In:
  dof_group_in: wp.array2d[int],
  group_idofadr_in: wp.array2d[int],
  tilebase_in: wp.array2d[int],
  ntile_in: wp.array2d[int],
  vbase_in: wp.array2d[int],
  grad_in: wp.array2d[float],
  # Out:
  row2dof_out: wp.array2d[int],
  dof2row_out: wp.array2d[int],
  dof_poolrow_out: wp.array2d[int],
  dof_local_out: wp.array2d[int],
  igrad_out: wp.array2d[float],
  rhs_out: wp.array2d[float],
):
  """A DOF's rows (_dof_row) and gradient, in its group's row and in rhs (the M solve's, if any)."""
  worldid, dofid = wp.tid()
  row = _dof_row(
    map_dof2idof_in,
    worldid,
    dofid,
    dof_group_in[worldid, dofid],
    group_idofadr_in,
    tilebase_in,
    ntile_in,
    vbase_in,
    igrad_out.shape[1],
    row2dof_out,
    dof2row_out,
    dof_poolrow_out,
    dof_local_out,
  )
  grad = grad_in[worldid, dofid]
  if row >= 0:
    igrad_out[worldid, row] = grad
  if rhs_out:
    rhs_out[worldid, dofid] = grad


@wp.kernel(module="unique", enable_backward=False)
def _skip_done(
  # In:
  world_done_in: wp.array[bool],
  # Out:
  done_out: wp.array2d[bool],
  world_done_out: wp.array[bool],
):
  """The groups of the worlds the caller skips are done."""
  worldid, g = wp.tid()
  skip = world_done_in[worldid]
  if skip:
    done_out[worldid, g] = True
  if g == 0:
    world_done_out[worldid] = skip


@wp.kernel(module="unique", enable_backward=False)
def _hessian_search(
  # Model:
  dof_treeid: wp.array[int],
  # Data in:
  tree_awake_in: wp.array2d[int],
  # In:
  done_in: wp.array[bool],
  dof2row_in: wp.array2d[int],
  dof_local_in: wp.array2d[int],
  isearch_in: wp.array2d[float],
  grad_in: wp.array2d[float],
  minv_grad_in: wp.array2d[float],
  # Out:
  search_out: wp.array2d[float],
):
  """A DOF's search: its group's; identity rows for sleeping DOFs and M for the others (no rows)."""
  worldid, dofid = wp.tid()
  if done_in[worldid]:
    return
  if dof_local_in[worldid, dofid] >= 0:
    search_out[worldid, dofid] = isearch_in[worldid, dof2row_in[worldid, dofid]]
    return
  if tree_awake_in:
    if tree_awake_in[worldid, dof_treeid[dofid]] == 0:
      search_out[worldid, dofid] = -grad_in[worldid, dofid]
      return
  if minv_grad_in:
    search_out[worldid, dofid] = -minv_grad_in[worldid, dofid]


def init_jaref(m: types.Model, d: types.Data, Jaref: wp.array2d[float], done: wp.array[bool]):
  """solver._init_jaref for rows in island order."""
  g = island.group_buffers(m, d)
  wp.launch(
    _jaref,
    dim=(d.nworld, d.njmax),
    inputs=[
      d.nefc,
      d.qacc,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.aref,
      d.map_idof2dof,
      g.group_idofadr,
      g.group_dense,
      g.efc_group,
      done,
    ],
    outputs=[Jaref],
  )


def update_efc_force(m: types.Model, d: types.Data, Jaref: wp.array2d[float], done: wp.array[bool]):
  """solver._update_efc_force for rows in island order."""
  rows_kernel = _rows()
  lanes = efc_threads_per_world(d.nworld, d.njmax, d.qacc.device, rows_kernel)
  wp.launch(
    rows_kernel,
    dim=(d.nworld, lanes),
    inputs=[
      m.opt.impratio_invsqrt,
      d.nefc,
      d.contact.friction,
      d.contact.dim,
      d.contact.efc_address,
      d.efc.type,
      d.efc.id,
      d.efc.D,
      d.efc.frictionloss,
      None,
      done.reshape((d.nworld, 1)),
      Jaref,
      lanes,
    ],
    outputs=[d.efc.force, d.efc.state, None, None, None],
  )


def update_qfrc_constraint(m: types.Model, d: types.Data, done: wp.array[bool]):
  """solver._update_qfrc_constraint for rows in island order."""
  g = island.group_buffers(m, d)
  tree_awake = d.tree_awake if m.opt.enableflags & types.EnableBit.SLEEP else None
  wp.launch(
    _qfrc_dense,
    dim=(d.nworld, m.nv),
    inputs=[m.dof_treeid, tree_awake, d.efc.J, d.efc.force, g.dof_group, g.dof_densecol, g.group_dense, done],
    outputs=[d.qfrc_constraint],
  )
  wp.launch(
    _qfrc_sparse,
    dim=(d.nworld, d.njmax),
    inputs=[
      m.dof_treeid,
      d.nefc,
      tree_awake,
      d.efc.J_rownnz,
      d.efc.J_rowadr,
      d.efc.J_colind,
      d.efc.J,
      d.efc.force,
      done,
    ],
    outputs=[d.qfrc_constraint],
  )


def solve_hessian(m: types.Model, d: types.Data, solver_ctx: types.SolverContext):
  """solver.solve_hessian for rows in island order; solver_ctx.h is not assembled.

  Each awake group's H (with its contacts in the cone's middle zone at solver_ctx.Jaref) is
  factored in its megakernel's first round. The trees outside the groups have no rows (H = M) and
  sleeping DOFs identity rows, as in the world solver's H.
  """
  ctx = _create_context(d.nworld, m.nv, m.ntree, d.njmax, int(m.opt.cone), solver_ctx.Jaref)
  ctx.group_count.zero_()
  g = island.group_buffers(m, d)
  _layout(m, d, ctx, g)
  nrow = ctx.qacc.shape[1]
  # without qacc_smooth the trees outside the islands are groups
  solve_m = not smooth.skip_qacc_smooth(m, d)
  rhs = wp.empty((d.nworld, m.nv), dtype=float) if solve_m else None
  wp.launch(
    _hessian_dofs,
    dim=(d.nworld, m.nv),
    inputs=[d.map_dof2idof, g.dof_group, g.group_idofadr, ctx.tilebase, ctx.ntile, ctx.vbase, solver_ctx.grad],
    outputs=[ctx.row2dof, ctx.dof2row, ctx.dof_poolrow, ctx.dof_local, ctx.grad.reshape((d.nworld, nrow)), rhs],
  )
  wp.launch(_skip_done, dim=(d.nworld, m.ntree), inputs=[solver_ctx.done], outputs=[ctx.done, ctx.world_done])
  _assemble_h(m, d, ctx, g)
  _launch_megakernels(m, d, ctx, g, rhs=True)
  minv_grad = None
  if solve_m:
    minv_grad = wp.empty((d.nworld, m.nv), dtype=float)
    L, D = wp.empty_like(d.qLD), wp.empty((d.nworld, m.nv), dtype=float)
    smooth.factor_solve_i(m, d, d.M, L, D, minv_grad, rhs, store_factor=False)
  wp.launch(
    _hessian_search,
    dim=(d.nworld, m.nv),
    inputs=[
      m.dof_treeid,
      d.tree_awake if m.opt.enableflags & types.EnableBit.SLEEP else None,
      solver_ctx.done,
      ctx.dof2row,
      ctx.dof_local,
      ctx.search.reshape((d.nworld, nrow)),
      solver_ctx.grad,
      minv_grad,
    ],
    outputs=[solver_ctx.search],
  )
