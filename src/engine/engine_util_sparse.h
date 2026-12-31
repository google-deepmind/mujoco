// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_SRC_ENGINE_ENGINE_UTIL_SPARSE_H_
#define MUJOCO_SRC_ENGINE_ENGINE_UTIL_SPARSE_H_

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjtype.h>
#include "engine/engine_crossplatform.h"  // IWYU pragma: export
#include "engine/engine_inline.h"
#include "engine/engine_simd.h"
#include "engine/engine_util_misc.h"

#ifdef __cplusplus
extern "C" {
#endif

//------------------------------ sparse operations -------------------------------------------------

// dot-product, both vectors are sparse
MJAPI mjtNum mju_dotSparse2(const mjtNum* vec1, const int* ind1, int nnz1,
                            const mjtNum* vec2, const int* ind2, int nnz2);

// dot-productX3, first vector is sparse; supernode of size 3
MJAPI void mju_dotSparseX3(mjtNum* res0, mjtNum* res1, mjtNum* res2,
                           const mjtNum* vec10, const mjtNum* vec11, const mjtNum* vec12,
                           const mjtNum* vec2, int nnz1, const int* ind1);

// convert matrix from dense to sparse
//  nnz is size of res and colind, return 1 if too small, 0 otherwise
MJAPI int mju_dense2sparse(mjtNum* res, const mjtNum* mat, int nr, int nc,
                           int* rownnz, int* rowadr, int* colind, int nnz);

// convert matrix from sparse to dense
MJAPI void mju_sparse2dense(mjtNum* res, const mjtNum* mat, int nr, int nc, const int* rownnz,
                            const int* rowadr, const int* colind);

// convert lower-triangular symmetric CSR matrix to full dense matrix
MJAPI void mju_sym2dense(mjtNum* res, const mjtNum* mat, int n,
                         const int* rownnz, const int* rowadr, const int* colind);

// res[row, :] = mat[row, :]
void mju_copySparse(mjtNum* res, const mjtNum* mat, const int* rownnz, const int* rowadr,
                    const int* row, int nrow);

// res[row, :] = 0
void mju_zeroSparse(mjtNum* res, const int* rownnz, const int* rowadr, const int* row, int nrow);

// multiply sparse matrix and dense vector:  res = mat * vec
MJAPI void mju_mulMatVecSparse(mjtNum* res, const mjtNum* mat, const mjtNum* vec,
                               int nr, const int* rownnz, const int* rowadr,
                               const int* colind, const int* rowsuper);

// multiply transposed sparse matrix and dense vector:  res = mat' * vec
MJAPI void mju_mulMatTVecSparse(mjtNum* res, const mjtNum* mat, const mjtNum* vec, int nr, int nc,
                                const int* rownnz, const int* rowadr, const int* colind);

// add sparse matrix M to sparse destination matrix
MJAPI void mju_addToMatSparse(mjtNum* dst, int* rownnz, int* rowadr, int* colind, int nr,
                              const mjtNum* M, const int* M_rownnz, const int* M_rowadr,
                              const int* M_colind);

// add symmetric matrix (only lower triangle represented) to dense matrix
MJAPI void mju_addToSymSparse(mjtNum* res, const mjtNum* mat, int n,
                              const int* rownnz, const int* rowadr, const int* colind,
                              int flg_upper);

// multiply symmetric matrix (only lower triangle represented) by vector:
//  res = (mat + strict_upper(mat')) * vec
MJAPI void mju_mulSymVecSparse(mjtNum* res, const mjtNum* mat, const mjtNum* vec, int n,
                               const int* rownnz, const int* rowadr, const int* colind);

// compress sparse matrix, remove elements with abs(value) <= minval, return total non-zeros
MJAPI int mju_compressSparse(mjtNum* mat, int nr, int nc,
                             int* rownnz, int* rowadr, int* colind, mjtNum minval);

// count the number of nonzeros in the sum of two sparse vectors
MJAPI int mju_combineSparseCount(int a_nnz, int b_nnz, const int* a_ind, const int* b_ind);

// incomplete combine sparse: dst = a*dst + b*src at common indices
void mju_combineSparseInc(mjtNum* dst, const mjtNum* src, int n, mjtNum a, mjtNum b,
                          int dst_nnz, int src_nnz, const int* dst_ind, const int* src_ind);

// dst += scl * src, only at common non-zero indices
MJAPI void mju_addToSclSparseInc(mjtNum* dst, const mjtNum* src,
                                 int nnzdst, const int* inddst,
                                 int nnzsrc, const int* indsrc, mjtNum scl);

// add to sparse matrix: dst = dst + scl*src, return nnz of result
int mju_addToSparseMat(mjtNum* dst, const mjtNum* src, int n, int nrow, mjtNum scl,
                       int dst_nnz, int src_nnz, int* dst_ind, const int* src_ind,
                       mjtNum* buf, int* buf_ind);

// add(merge) two chains
int mju_addChains(int* res, int n, int NV1, int NV2,
                  const int* chain1, const int* chain2);

// transpose sparse matrix, optionally compute output row supernodes and use input row supernodes
//   if res is NULL: pattern-only (populate res_colind without copying values)
//   if res_rownnz is NULL: skip counting pass (and res_rowsuper); res_rowadr must hold
//     packed, zero-based precomputed row starts on entry (used as write cursors and restored)
MJAPI void mju_transposeSparse(mjtNum* res, const mjtNum* mat, int nr, int nc,
                               int* res_rownnz, int* res_rowadr, int* res_colind,
                               int* res_rowsuper, const int* rownnz, const int* rowadr,
                               const int* colind, const int* rowsuper);

// construct row supernodes
MJAPI void mju_superSparse(int nr, int* rowsuper,
                           const int* rownnz, const int* rowadr, const int* colind);

// compute sparse M'*diag*M (diag=NULL: compute M'*M), res_rowadr must be precomputed
MJAPI void mju_sqrMatTDSparse(mjtNum* res, const mjtNum* mat, const mjtNum* matT,
                              const mjtNum* diag, int nr, int nc,
                              int* res_rownnz, const int* res_rowadr, int* res_colind,
                              const int* rownnz, const int* rowadr,
                              const int* colind, const int* rowsuper,
                              const int* rownnzT, const int* rowadrT,
                              const int* colindT, const int* rowsuperT,
                              mjData* d, int* diagind);

// LEGACY: row-based implementation
MJAPI void mju_sqrMatTDSparse_row(mjtNum* res, const mjtNum* mat, const mjtNum* matT,
                                  const mjtNum* diag, int nr, int nc,
                                  int* res_rownnz, const int* res_rowadr, int* res_colind,
                                  const int* rownnz, const int* rowadr,
                                  const int* colind, const int* rowsuper,
                                  const int* rownnzT, const int* rowadrT,
                                  const int* colindT, const int* rowsuperT,
                                  mjData* d, int* diagind);

// precount res_rownnz and precompute res_rowadr for mju_sqrMatTDSparse, return total non-zeros
MJAPI int mju_sqrMatTDSparseCount(int* res_rownnz, int* res_rowadr, int nr,
                                  const int* rownnz, const int* rowadr, const int* colind,
                                  const int* rownnzT, const int* rowadrT, const int* colindT,
                                  const int* rowsuperT, mjData* d, int flg_upper);

// symbolic phase for mju_sqrMatTDSparse: compute sparsity pattern of M'*M
//   if res_colind is NULL: count mode, fill res_rownnz/res_rowadr, return nnz
//   if res_colind is not NULL: fill mode, write sorted column indices
//   if res_diagind is not NULL: also fill upper triangle and output diagonal indices
//     (res_diagind[r] = -1 for empty rows)
MJAPI int mju_sqrMatTDSparseSymbolic(
    int* res_rownnz, int* res_rowadr, int* res_colind, int* res_diagind, int nr, int nc,
    const int* rownnz, const int* rowadr, const int* colind, const int* rowsuper,
    const int* rownnzT, const int* rowadrT, const int* colindT, const int* rowsuperT, mjData* d);

// numeric phase for mju_sqrMatTDSparse: compute values given pre-computed sparsity
//   res_colind, res_rownnz, res_rowadr must be pre-computed by mju_sqrMatTDSparseSymbolic
MJAPI void mju_sqrMatTDSparseNumeric(
    mjtNum* res, int nc,
    const int* res_rownnz, const int* res_rowadr, const int* res_colind, const int* res_diagind,
    const mjtNum* mat, const int* rownnz, const int* rowadr, const int* colind,
    const mjtNum* matT, const int* rownnzT, const int* rowadrT, const int* colindT,
    const int* rowsuperT, const mjtNum* diag, mjData* d);

// stack bytes mju_sqrMatTDSparseNumeric takes at most, for nc result rows
MJAPI size_t mju_sqrMatTDSparseNumericStackBytes(int nc);

// precompute res_rowadr for mju_sqrMatTDSparse using uncompressed memory
MJAPI void mju_sqrMatTDUncompressedInit(int* res_rowadr, int nc);

// extract a single block of a dense matrix
MJAPI void mju_block(mjtNum* res, const mjtNum* mat, int nc_mat, int nc_res, int nr,
                     const int* perm_r, const int* perm_c);

// block-diagonalize a dense matrix
MJAPI void mju_blockDiag(mjtNum* res, const mjtNum* mat, int nc_mat, int nc_res, int nb,
                         const int* perm_r, const int* perm_c,
                         const int* block_nr, const int* block_nc,
                         const int* block_r, const int* block_c);

// sort sparse row (colind, val) of length nnz ascending by colind
MJAPI void mju_sortSparseRow(int nnz, int* colind, mjtNum* val);

// permute lower-triangular + diagonal CSR matrix into sorted lower-triangular + diagonal CSR
MJAPI void mju_permuteLowerCSR(int nv, const int* perm,
                               int* dst_rownnz, int* dst_rowadr, int* dst_colind, mjtNum* dst_val,
                               const int* src_rownnz, const int* src_rowadr,
                               const int* src_colind, const mjtNum* src_val);

// degree-bucketed greedy minimum-degree ordering on undirected bitset graph adj (nb x words,
// modified in-place); writes reverse-Cholesky block permutation bperm[v] in [0, nb).
// If bsz is non-NULL, accumulates block-supernode Cholesky nL and flops, and aborts early
// (returns 0) if 5 * (*flops_out) >= 4 * max_flops.
// Scratch: deg_scratch has length 5*nb + words, nz_bits has length words.
MJAPI int mju_minDegree(int* bperm, uint64_t* adj, int nb, const int* bsz,
                        size_t* nL_out, mjtSize* flops_out, mjtSize max_flops,
                        int* deg_scratch, uint64_t* nz_bits);

// build gather indices mapping src to res, assumes pattern(res) \subseteq pattern(src)
MJAPI void mju_sparseMap(int* map, int nr,
                         const int* res_rowadr, const int* res_rownnz, const int* res_colind,
                         const int* src_rowadr, const int* src_rownnz, const int* src_colind);

// build masked-gather map to copy a lower-triangular src into symmetric res
//  `cursor` is a preallocated buffer of size `nr`
MJAPI void mju_lower2SymMap(int* map, int nr,
                            const int* res_rowadr, const int* res_rownnz, const int* res_colind,
                            const int* src_rowadr, const int* src_rownnz, const int* src_colind,
                            int* cursor);


//------------------------------- inlined functions ------------------------------------------------


// dot-product, first vector is sparse
static inline
mjtNum mju_dotSparse(const mjtNum* vec1, const mjtNum* vec2, int nnz1, const int* ind1) {
  int i = 0;
  mjtNum res = 0;
  int n_4 = nnz1 - 4;

  // vector part
  if (n_4 >= 0) {
    mjtNum4 sum = v4_mul(v4_load(vec1),
                         v4_set(vec2[ind1[0]], vec2[ind1[1]], vec2[ind1[2]], vec2[ind1[3]]));
    for (i = 4; i <= n_4; i += 4) {
      mjtNum4 v2 = v4_set(vec2[ind1[i+0]], vec2[ind1[i+1]], vec2[ind1[i+2]], vec2[ind1[i+3]]);
      sum = v4_add(sum, v4_mul(v4_load(vec1 + i), v2));
    }
    res = v4_sum(sum);
  }

  // scalar part (at most 3 remaining elements, left-to-right)
  int rem = nnz1 - i;
  if (rem >= 1) {
    res += vec1[i] * vec2[ind1[i]];
    if (rem >= 2) {
      res += vec1[i+1] * vec2[ind1[i+1]];
      if (rem >= 3) {
        res += vec1[i+2] * vec2[ind1[i+2]];
      }
    }
  }

  return res;
}


// combine two sparse vectors: dst = a*dst + b*src, return nnz of result
static inline
int mju_combineSparse(mjtNum* dst, const mjtNum* src, mjtNum a, mjtNum b,
                      int dst_nnz, int src_nnz, int* dst_ind, const int* src_ind) {
  // check for identical pattern
  if (dst_nnz == src_nnz) {
    if (mju_compare(dst_ind, src_ind, dst_nnz)) {
      // combine mjtNum data directly
      mju_addToSclScl(dst, src, a, b, dst_nnz);
      return dst_nnz;
    }
  }

  // compute total nnz of result
  int nnz = mju_combineSparseCount(dst_nnz, src_nnz, dst_ind, src_ind);

  // set up read/write pointers at end of arrays
  int bi = dst_nnz - 1, si = src_nnz - 1, w = nnz - 1;

  // merge backwards
  while (bi >= 0 && si >= 0) {
    int badr = dst_ind[bi];
    int sadr = src_ind[si];

    if (badr == sadr) {
      dst[w] = a*dst[bi] + b*src[si];
      dst_ind[w] = badr;
      bi--;
      si--;
    }

    // dst only
    else if (badr > sadr) {
      dst[w] = a*dst[bi];
      dst_ind[w] = badr;
      bi--;
    }

    // src only
    else {
      dst[w] = b*src[si];
      dst_ind[w] = sadr;
      si--;
    }
    w--;
  }

  // remaining src elements
  while (si >= 0) {
    dst[w] = b*src[si];
    dst_ind[w] = src_ind[si];
    si--;
    w--;
  }

  // remaining dst elements: already in place, scale by a
  if (a != 1) {
    while (bi >= 0) {
      dst[bi] *= a;
      bi--;
    }
  }

  return nnz;
}

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_UTIL_SPARSE_H_
