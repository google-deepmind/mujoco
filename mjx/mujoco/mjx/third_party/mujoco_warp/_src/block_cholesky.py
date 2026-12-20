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

from functools import lru_cache

import warp as wp


@wp.func
def solve_search_sums(grad: float, solution: float):
  return wp.vec2(solution * solution, grad * solution)


@lru_cache(maxsize=None)
def create_newton_tile_func(tile_size: int):
  """Newton direction from H factored as one tile: search = -H^-1 grad, and solve_search_sums.

  H is the tile at row row0 of h; grad and search are at offset (the store drops the entries past
  search's end).
  """

  @wp.func
  def newton_tile(
    # In:
    h: wp.array2d[float],
    row0: int,
    grad: wp.array[float],
    offset: int,
    # Out:
    search_out: wp.array[float],
  ) -> wp.vec2:
    mat_tile = wp.tile_load(h, shape=(tile_size, tile_size), offset=(row0, 0))
    wp.tile_cholesky_inplace(mat_tile, fill_mode="upper", zero_opposite=False)
    input_tile = wp.tile_load(grad, shape=tile_size, offset=offset)
    output_tile = wp.tile_cholesky_solve(mat_tile, input_tile, fill_mode="upper")
    wp.tile_store(search_out, wp.tile_map(wp.mul, output_tile, -1.0), offset=offset)
    return wp.tile_reduce(wp.add, wp.tile_map(solve_search_sums, input_tile, output_tile))[0]

  return newton_tile


@lru_cache(maxsize=None)
def _create_newton_decrement_func(matrix_size_static: int, vector_size_static: int):
  @wp.func
  def newton_decrement_func(
    # In:
    solution_tile: wp.tile[float, matrix_size_static, 1],
    b: wp.array2d[float],
    # Out:
    search_out: wp.array2d[float],
  ):
    grad_tile = wp.tile_load(b, shape=(vector_size_static, 1), offset=(0, 0), bounds_check=False)
    active_solution = wp.tile_view(solution_tile, shape=(vector_size_static, 1), offset=(0, 0))
    wp.tile_store(search_out, wp.tile_map(wp.mul, active_solution, -1.0), bounds_check=False)
    return wp.tile_reduce(wp.add, wp.tile_map(solve_search_sums, grad_tile, active_solution))[0]

  return newton_decrement_func


@lru_cache(maxsize=None)
def create_blocked_cholesky_factorize_solve_func(block_size: int, matrix_size_static: int, vector_size_static: int = 0):
  HAS_VECTOR_SIZE = vector_size_static > 0

  @wp.func
  def blocked_cholesky_factorize_solve_func(
    # In:
    A: wp.array2d[float],
    b: wp.array2d[float],
    matrix_size: int,
    # Out:
    U: wp.array2d[float],
    x: wp.array2d[float],
  ):
    """Block Cholesky factorization and solve while keeping the forward RHS live."""
    rhs_tile = wp.tile_load(b, shape=(matrix_size_static, 1), offset=(0, 0), storage="shared", bounds_check=False)

    for k in range(0, matrix_size, block_size):
      end = k + block_size
      rhs_view = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(k, 0))

      A_kk_tile = wp.tile_load(
        A, shape=(block_size, block_size), offset=(k, k), storage="shared", bounds_check=False, aligned=True
      )

      for j in range(0, k, block_size):
        U_block = wp.tile_load(
          U, shape=(block_size, block_size), offset=(j, k), storage="shared", bounds_check=False, aligned=True
        )
        wp.tile_matmul(wp.tile_transpose(U_block), U_block, A_kk_tile, alpha=-1.0)

        y_block = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
        wp.tile_matmul(wp.tile_transpose(U_block), y_block, rhs_view, alpha=-1.0)

      wp.tile_cholesky_inplace(A_kk_tile, fill_mode="upper", zero_opposite=False)
      wp.tile_store(U, A_kk_tile, offset=(k, k), bounds_check=False, aligned=True)

      wp.tile_lower_solve_inplace(wp.tile_transpose(A_kk_tile), rhs_view)

      for i in range(end, matrix_size, block_size):
        A_ki_tile = wp.tile_load(
          A, shape=(block_size, block_size), offset=(k, i), storage="shared", bounds_check=False, aligned=True
        )

        for j in range(0, k, block_size):
          U_jk_tile = wp.tile_load(
            U, shape=(block_size, block_size), offset=(j, k), storage="shared", bounds_check=False, aligned=True
          )
          U_ji_tile = wp.tile_load(
            U, shape=(block_size, block_size), offset=(j, i), storage="shared", bounds_check=False, aligned=True
          )
          wp.tile_matmul(wp.tile_transpose(U_jk_tile), U_ji_tile, A_ki_tile, alpha=-1.0)

        wp.tile_lower_solve_inplace(wp.tile_transpose(A_kk_tile), A_ki_tile)
        wp.tile_store(U, A_ki_tile, offset=(k, i), bounds_check=False, aligned=True)

    for i in range(matrix_size - block_size, -1, -block_size):
      i_end = i + block_size
      tmp_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(i, 0))
      for j in range(i_end, matrix_size, block_size):
        U_tile = wp.tile_load(
          U, shape=(block_size, block_size), offset=(i, j), storage="shared", bounds_check=False, aligned=True
        )
        x_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
        wp.tile_matmul(U_tile, x_tile, tmp_tile, alpha=-1.0)

      U_tile = wp.tile_load(
        U, shape=(block_size, block_size), offset=(i, i), storage="shared", bounds_check=False, aligned=True
      )
      wp.tile_upper_solve_inplace(U_tile, tmp_tile)

    if wp.static(HAS_VECTOR_SIZE):
      active_solution = wp.tile_view(rhs_tile, shape=(vector_size_static, 1), offset=(0, 0))
      wp.tile_store(x, active_solution, offset=(0, 0), bounds_check=False)
    else:
      wp.tile_store(x, rhs_tile, offset=(0, 0), bounds_check=False)

  return blocked_cholesky_factorize_solve_func


@lru_cache(maxsize=None)
def _create_blocked_cholesky_augmented_factorize_solve_func(
  block_size: int,
  matrix_size_static: int,
  with_newton_decrement: bool,
  vector_size_static: int,
  pool_tile: int = 0,
):
  WITH_NEWTON_DECREMENT = with_newton_decrement
  POOL_TILE = pool_tile
  border_size = block_size - 1

  @wp.func
  def blocked_cholesky_augmented_factorize_solve_func(
    # In:
    A: wp.array2d[float],
    b: wp.array2d[float],
    matrix_size: int,
    # Out:
    U_out: wp.array2d[float],
    result_out: wp.array2d[float],
  ):
    """Factor A with b as an augmented border and reuse it as the forward solution.

    With pool_tile (a multiple of block_size), A holds the upper tiles of that size as rows: tile
    (i, j) of ntile per side at row (i * ntile + j) * pool_tile.
    """
    rhs_tile = wp.tile_zeros(shape=(matrix_size_static, 1), dtype=float, storage="shared")
    ntile = int(0)
    if wp.static(POOL_TILE > 0):
      ntile = (matrix_size + POOL_TILE - 1) // POOL_TILE

    for k in range(0, matrix_size, block_size):
      end = k + block_size
      input_rhs = wp.tile_load(b, shape=(block_size, 1), offset=(k, 0), storage="shared", bounds_check=False)
      a_kk = wp.vec2i(k, k)
      if wp.static(POOL_TILE > 0):
        a_kk = wp.vec2i((k // POOL_TILE) * (ntile + 1) * POOL_TILE + k % POOL_TILE, k % POOL_TILE)
      A_kk_tile = wp.tile_load(
        A, shape=(block_size, block_size), offset=(a_kk[0], a_kk[1]), storage="shared", bounds_check=False, aligned=True
      )
      input_diagonal_rhs = wp.tile_view(input_rhs, shape=(border_size, 1), offset=(0, 0))
      if end == matrix_size:
        wp.tile_assign(A_kk_tile, input_diagonal_rhs, offset=(0, border_size))
        # Keep the augmented rank-one correction below float32 precision.
        A_kk_tile[border_size, border_size] = 1.0e30

      for j in range(0, k, block_size):
        U_block = wp.tile_load(
          U_out, shape=(block_size, block_size), offset=(j, k), storage="shared", bounds_check=False, aligned=True
        )
        wp.tile_matmul(wp.tile_transpose(U_block), U_block, A_kk_tile, alpha=-1.0)

      wp.tile_cholesky_inplace(A_kk_tile, fill_mode="upper", zero_opposite=False)
      diagonal_border = wp.tile_view(A_kk_tile, shape=(border_size, 1), offset=(0, border_size))
      if end == matrix_size:
        wp.tile_assign(rhs_tile, diagonal_border, offset=(k, 0))
      wp.tile_store(U_out, A_kk_tile, offset=(k, k), bounds_check=False, aligned=True)

      for i in range(end, matrix_size, block_size):
        a_ki = wp.vec2i(k, i)
        if wp.static(POOL_TILE > 0):
          a_ki = wp.vec2i(((k // POOL_TILE) * ntile + i // POOL_TILE) * POOL_TILE + k % POOL_TILE, i % POOL_TILE)
        A_ki_tile = wp.tile_load(
          A, shape=(block_size, block_size), offset=(a_ki[0], a_ki[1]), storage="shared", bounds_check=False, aligned=True
        )
        if i + block_size == matrix_size:
          wp.tile_assign(A_ki_tile, input_rhs, offset=(0, border_size))

        for j in range(0, k, block_size):
          U_jk_tile = wp.tile_load(
            U_out, shape=(block_size, block_size), offset=(j, k), storage="shared", bounds_check=False, aligned=True
          )
          U_ji_tile = wp.tile_load(
            U_out, shape=(block_size, block_size), offset=(j, i), storage="shared", bounds_check=False, aligned=True
          )
          wp.tile_matmul(wp.tile_transpose(U_jk_tile), U_ji_tile, A_ki_tile, alpha=-1.0)

        wp.tile_lower_solve_inplace(wp.tile_transpose(A_kk_tile), A_ki_tile)
        panel_border = wp.tile_view(A_ki_tile, shape=(block_size, 1), offset=(0, border_size))
        if i + block_size == matrix_size:
          wp.tile_assign(rhs_tile, panel_border, offset=(k, 0))
        wp.tile_store(U_out, A_ki_tile, offset=(k, i), bounds_check=False, aligned=True)

    for i in range(matrix_size - block_size, -1, -block_size):
      i_end = i + block_size
      tmp_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(i, 0))
      for j in range(i_end, matrix_size, block_size):
        U_tile = wp.tile_load(
          U_out, shape=(block_size, block_size), offset=(i, j), storage="shared", bounds_check=False, aligned=True
        )
        x_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
        wp.tile_matmul(U_tile, x_tile, tmp_tile, alpha=-1.0)

      U_tile = wp.tile_load(
        U_out, shape=(block_size, block_size), offset=(i, i), storage="shared", bounds_check=False, aligned=True
      )
      wp.tile_upper_solve_inplace(U_tile, tmp_tile)

    sums = wp.vec2(0.0)
    if wp.static(WITH_NEWTON_DECREMENT):
      sums = wp.static(_create_newton_decrement_func(matrix_size_static, vector_size_static))(rhs_tile, b, result_out)
    else:
      wp.tile_store(result_out, rhs_tile, offset=(0, 0), bounds_check=False)

    return sums

  return blocked_cholesky_augmented_factorize_solve_func


@lru_cache(maxsize=None)
def _create_blocked_cholesky_solve_func(
  block_size: int,
  matrix_size_static: int,
  with_newton_decrement: bool,
  vector_size_static: int,
):
  WITH_NEWTON_DECREMENT = with_newton_decrement

  @wp.func
  def blocked_cholesky_solve_func(
    # In:
    U: wp.array2d[float],
    b: wp.array2d[float],
    matrix_size: int,
    # Out:
    result_out: wp.array2d[float],
  ):
    """Block Cholesky solve.

    Solves A x = b given the Cholesky factor U (A = U^T U) using blocked forward and backward
    substitution.
    """
    rhs_tile = wp.tile_load(b, shape=(matrix_size_static, 1), offset=(0, 0), storage="shared", bounds_check=False)

    # Forward substitution: solve U^T y = b
    for i in range(0, matrix_size, block_size):
      rhs_view = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(i, 0))
      for j in range(0, i, block_size):
        U_block = wp.tile_load(
          U, shape=(block_size, block_size), offset=(j, i), storage="shared", bounds_check=False, aligned=True
        )
        y_block = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
        wp.tile_matmul(wp.tile_transpose(U_block), y_block, rhs_view, alpha=-1.0)

      U_tile = wp.tile_load(
        U, shape=(block_size, block_size), offset=(i, i), storage="shared", bounds_check=False, aligned=True
      )
      wp.tile_lower_solve_inplace(wp.tile_transpose(U_tile), rhs_view)

    # Backward substitution: solve U x = y
    for i in range(matrix_size - block_size, -1, -block_size):
      i_end = i + block_size
      tmp_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(i, 0))
      for j in range(i_end, matrix_size, block_size):
        U_tile = wp.tile_load(
          U, shape=(block_size, block_size), offset=(i, j), storage="shared", bounds_check=False, aligned=True
        )
        x_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
        wp.tile_matmul(U_tile, x_tile, tmp_tile, alpha=-1.0)
      U_tile = wp.tile_load(
        U, shape=(block_size, block_size), offset=(i, i), storage="shared", bounds_check=False, aligned=True
      )

      wp.tile_upper_solve_inplace(U_tile, tmp_tile)

    sums = wp.vec2(0.0)
    if wp.static(WITH_NEWTON_DECREMENT):
      sums = wp.static(_create_newton_decrement_func(matrix_size_static, vector_size_static))(rhs_tile, b, result_out)
    else:
      wp.tile_store(result_out, rhs_tile, offset=(0, 0), bounds_check=False)

    return sums

  return blocked_cholesky_solve_func


def create_blocked_cholesky_augmented_factorize_solve_func(block_size: int, matrix_size_static: int):
  return _create_blocked_cholesky_augmented_factorize_solve_func(block_size, matrix_size_static, False, 0)


def create_blocked_cholesky_augmented_factorize_solve_newton_func(
  block_size: int, matrix_size_static: int, vector_size_static: int, pool_tile: int = 0
):
  return _create_blocked_cholesky_augmented_factorize_solve_func(
    block_size, matrix_size_static, True, vector_size_static, pool_tile
  )


def create_blocked_cholesky_solve_func(block_size: int, matrix_size_static: int):
  return _create_blocked_cholesky_solve_func(block_size, matrix_size_static, False, 0)


def create_blocked_cholesky_solve_newton_func(block_size: int, matrix_size_static: int, vector_size_static: int):
  return _create_blocked_cholesky_solve_func(block_size, matrix_size_static, True, vector_size_static)


@wp.func_native(
  snippet="""
#if defined(__CUDA_ARCH__)
    return __ffsll((long long)x) - 1;
#else
    return __builtin_ctzll((unsigned long long)x);
#endif
"""
)
def ctz64(x: wp.uint64) -> int: ...


@wp.func_native(
  snippet="""
#if defined(__CUDA_ARCH__)
    return __clzll((long long)x);
#else
    return __builtin_clzll((unsigned long long)x);
#endif
"""
)
def clz64(x: wp.uint64) -> int: ...


@wp.func_native(snippet="WP_TILE_SYNC();")
def _tile_sync(): ...


@lru_cache(maxsize=None)
def _create_blocked_cholesky_sparse_tiles_factorize_solve_func(
  block_size: int,
  matrix_size_static: int,
  with_newton_decrement: bool,
  vector_size_static: int,
):
  WITH_NEWTON_DECREMENT = with_newton_decrement
  block_size_pad = block_size + 1
  nwords_static = (matrix_size_static // block_size + 63) // 64

  @wp.func
  def blocked_cholesky_sparse_tiles_factorize_solve_func(
    # In:
    A: wp.array2d[float],
    b: wp.array2d[float],
    rhs_work: wp.array2d[float],
    row_mask: wp.array2d[wp.uint64],
    col_mask: wp.array2d[wp.uint64],
    tile_is_diag: wp.array[int],
    matrix_size: int,
    # Out:
    U_out: wp.array2d[float],
    result_out: wp.array2d[float],
  ):
    """Reverse block Cholesky factorization and solve skipping zero and diagonal tiles."""
    rhs_tile = wp.tile_load(
      rhs_work,
      shape=(matrix_size_static, 1),
      offset=(0, 0),
      storage="shared",
      bounds_check=False,
    )
    ntiles = matrix_size // block_size

    # Reverse elimination (tk = ntiles - 1 down to 0): factor A = R R^T where R is
    # block-upper-triangular with diagonal blocks R_{tk,tk} = U_{tk,tk}^T and
    # off-diagonal blocks R_{ti,tk} = S_{ti,tk} U_{tk,tk}^{-1} (ti < tk).
    for tk in range(ntiles - 1, -1, -1):
      if tile_is_diag[tk] == 0:
        k = tk * block_size
        rhs_view = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(k, 0))

        A_kk_tile = wp.tile_load(
          A,
          shape=(block_size, block_size),
          offset=(k, k),
          storage="shared",
          bounds_check=False,
          aligned=True,
        )

        for w in range(wp.static(nwords_static)):
          m = row_mask[tk, w]
          while m != wp.uint64(0):
            tj = w * 64 + ctz64(m)
            m = m & (m - wp.uint64(1))
            j = tj * block_size
            # The transposed operand sits in a tile one column wider: with an odd row stride the
            # threads of a warp read distinct shared-memory banks.
            R_kj_reg = wp.tile_load(
              U_out,
              shape=(block_size, block_size),
              offset=(k, j),
              storage="register",
              bounds_check=False,
              aligned=True,
            )
            R_kj_wide = wp.tile_empty(shape=(block_size, block_size_pad), dtype=float, storage="shared")
            wp.tile_assign(R_kj_wide, R_kj_reg)
            R_kj_tile = wp.tile_view(R_kj_wide, shape=(block_size, block_size), offset=(0, 0))
            wp.tile_matmul(R_kj_tile, wp.tile_transpose(R_kj_tile), A_kk_tile, alpha=-1.0)

            y_block = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
            wp.tile_matmul(R_kj_tile, y_block, rhs_view, alpha=-1.0)

        wp.tile_cholesky_inplace(A_kk_tile, fill_mode="upper", zero_opposite=False)
        wp.tile_store(U_out, A_kk_tile, offset=(k, k), bounds_check=False, aligned=True)

        wp.tile_lower_solve_inplace(wp.tile_transpose(A_kk_tile), rhs_view)

        for w_i in range(wp.static(nwords_static)):
          cmask = col_mask[tk, w_i]
          while cmask != wp.uint64(0):
            ti = w_i * 64 + ctz64(cmask)
            cmask = cmask & (cmask - wp.uint64(1))
            i = ti * block_size
            A_ik_tile = wp.tile_load(
              A,
              shape=(block_size, block_size),
              offset=(i, k),
              storage="shared",
              bounds_check=False,
              aligned=True,
            )

            for w_j in range(wp.static(nwords_static)):
              m_ik = row_mask[tk, w_j] & row_mask[ti, w_j]
              while m_ik != wp.uint64(0):
                tj = w_j * 64 + ctz64(m_ik)
                m_ik = m_ik & (m_ik - wp.uint64(1))
                j = tj * block_size
                R_ij_tile = wp.tile_load(
                  U_out,
                  shape=(block_size, block_size),
                  offset=(i, j),
                  storage="shared",
                  bounds_check=False,
                  aligned=True,
                )
                # The transposed operand sits in a tile one column wider: with an odd row stride the
                # threads of a warp read distinct shared-memory banks.
                R_kj_reg = wp.tile_load(
                  U_out,
                  shape=(block_size, block_size),
                  offset=(k, j),
                  storage="register",
                  bounds_check=False,
                  aligned=True,
                )
                R_kj_wide = wp.tile_empty(shape=(block_size, block_size_pad), dtype=float, storage="shared")
                wp.tile_assign(R_kj_wide, R_kj_reg)
                R_kj_tile = wp.tile_view(R_kj_wide, shape=(block_size, block_size), offset=(0, 0))
                wp.tile_matmul(
                  R_ij_tile,
                  wp.tile_transpose(R_kj_tile),
                  A_ik_tile,
                  alpha=-1.0,
                )

            wp.tile_lower_solve_inplace(wp.tile_transpose(A_kk_tile), wp.tile_transpose(A_ik_tile))
            wp.tile_store(
              U_out,
              A_ik_tile,
              offset=(i, k),
              bounds_check=False,
              aligned=True,
            )

    # Second substitution (ti = 0 to ntiles - 1): solve R^T x = y
    for ti in range(ntiles):
      if tile_is_diag[ti] == 0:
        i = ti * block_size
        tmp_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(i, 0))
        for w in range(wp.static(nwords_static)):
          cmask = col_mask[ti, w]
          while cmask != wp.uint64(0):
            tk = w * 64 + ctz64(cmask)
            cmask = cmask & (cmask - wp.uint64(1))
            k = tk * block_size
            R_ki_tile = wp.tile_load(
              U_out,
              shape=(block_size, block_size),
              offset=(k, i),
              storage="shared",
              bounds_check=False,
              aligned=True,
            )
            x_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(k, 0))
            wp.tile_matmul(wp.tile_transpose(R_ki_tile), x_tile, tmp_tile, alpha=-1.0)

        U_tile = wp.tile_load(
          U_out,
          shape=(block_size, block_size),
          offset=(i, i),
          storage="shared",
          bounds_check=False,
          aligned=True,
        )
        wp.tile_upper_solve_inplace(U_tile, tmp_tile)

    sums = wp.vec2(0.0)
    if wp.static(WITH_NEWTON_DECREMENT):
      sums = wp.static(_create_newton_decrement_func(matrix_size_static, vector_size_static))(rhs_tile, b, result_out)
    else:
      active_solution = wp.tile_view(rhs_tile, shape=(vector_size_static, 1), offset=(0, 0))
      wp.tile_store(result_out, active_solution, offset=(0, 0), bounds_check=False)
    return sums

  return blocked_cholesky_sparse_tiles_factorize_solve_func


def create_blocked_cholesky_sparse_tiles_factorize_solve_func(
  block_size: int, matrix_size_static: int, vector_size_static: int
):
  return _create_blocked_cholesky_sparse_tiles_factorize_solve_func(block_size, matrix_size_static, False, vector_size_static)


def create_blocked_cholesky_sparse_tiles_factorize_solve_newton_func(
  block_size: int, matrix_size_static: int, vector_size_static: int
):
  return _create_blocked_cholesky_sparse_tiles_factorize_solve_func(block_size, matrix_size_static, True, vector_size_static)


@lru_cache(maxsize=None)
def _create_blocked_cholesky_sparse_tiles_solve_func(
  block_size: int,
  matrix_size_static: int,
  with_newton_decrement: bool,
  vector_size_static: int,
  forward: bool = True,
):
  WITH_NEWTON_DECREMENT = with_newton_decrement
  FORWARD = forward
  nwords_static = (matrix_size_static // block_size + 63) // 64

  @wp.func
  def blocked_cholesky_sparse_tiles_solve_func(
    # In:
    U: wp.array2d[float],
    b: wp.array2d[float],
    rhs_work: wp.array2d[float],
    row_mask: wp.array2d[wp.uint64],
    col_mask: wp.array2d[wp.uint64],
    tile_is_diag: wp.array[int],
    matrix_size: int,
    # Out:
    result_out: wp.array2d[float],
  ):
    """Reverse block Cholesky solve skipping zero and diagonal tiles."""
    rhs_tile = wp.tile_load(
      rhs_work,
      shape=(matrix_size_static, 1),
      offset=(0, 0),
      storage="shared",
      bounds_check=False,
    )
    ntiles = matrix_size // block_size

    # First substitution (tk = ntiles - 1 down to 0): solve R y = b
    if wp.static(FORWARD):
      for tk in range(ntiles - 1, -1, -1):
        if tile_is_diag[tk] == 0:
          k = tk * block_size
          rhs_view = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(k, 0))
          for w in range(wp.static(nwords_static)):
            rmask = row_mask[tk, w]
            while rmask != wp.uint64(0):
              tj = w * 64 + ctz64(rmask)
              rmask = rmask & (rmask - wp.uint64(1))
              j = tj * block_size
              R_kj_tile = wp.tile_load(
                U,
                shape=(block_size, block_size),
                offset=(k, j),
                storage="shared",
                bounds_check=False,
                aligned=True,
              )
              y_block = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(j, 0))
              wp.tile_matmul(R_kj_tile, y_block, rhs_view, alpha=-1.0)

          U_tile = wp.tile_load(
            U,
            shape=(block_size, block_size),
            offset=(k, k),
            storage="shared",
            bounds_check=False,
            aligned=True,
          )
          wp.tile_lower_solve_inplace(wp.tile_transpose(U_tile), rhs_view)

    # Second substitution (ti = 0 to ntiles - 1): solve R^T x = y
    for ti in range(ntiles):
      if tile_is_diag[ti] == 0:
        i = ti * block_size
        tmp_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(i, 0))
        for w in range(wp.static(nwords_static)):
          cmask = col_mask[ti, w]
          while cmask != wp.uint64(0):
            tk = w * 64 + ctz64(cmask)
            cmask = cmask & (cmask - wp.uint64(1))
            k = tk * block_size
            R_ki_tile = wp.tile_load(
              U,
              shape=(block_size, block_size),
              offset=(k, i),
              storage="shared",
              bounds_check=False,
              aligned=True,
            )
            x_tile = wp.tile_view(rhs_tile, shape=(block_size, 1), offset=(k, 0))
            wp.tile_matmul(wp.tile_transpose(R_ki_tile), x_tile, tmp_tile, alpha=-1.0)
        U_tile = wp.tile_load(
          U,
          shape=(block_size, block_size),
          offset=(i, i),
          storage="shared",
          bounds_check=False,
          aligned=True,
        )
        wp.tile_upper_solve_inplace(U_tile, tmp_tile)

    sums = wp.vec2(0.0)
    if wp.static(WITH_NEWTON_DECREMENT):
      sums = wp.static(_create_newton_decrement_func(matrix_size_static, vector_size_static))(rhs_tile, b, result_out)
    else:
      active_solution = wp.tile_view(rhs_tile, shape=(vector_size_static, 1), offset=(0, 0))
      wp.tile_store(result_out, active_solution, offset=(0, 0), bounds_check=False)
    return sums

  return blocked_cholesky_sparse_tiles_solve_func


def create_blocked_cholesky_sparse_tiles_solve_func(
  block_size: int,
  matrix_size_static: int,
  vector_size_static: int,
  with_newton_decrement: bool = False,
  forward: bool = True,
):
  """Reverse sparse-tile Cholesky solve; forward=False expects rhs_work to hold y of R y = b."""
  return _create_blocked_cholesky_sparse_tiles_solve_func(
    block_size, matrix_size_static, with_newton_decrement, vector_size_static, forward
  )


def create_blocked_cholesky_sparse_tiles_solve_newton_func(block_size: int, matrix_size_static: int, vector_size_static: int):
  return _create_blocked_cholesky_sparse_tiles_solve_func(block_size, matrix_size_static, True, vector_size_static)
