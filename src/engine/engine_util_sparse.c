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

#include "engine/engine_util_sparse.h"

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mjdata.h>
#include <mujoco/mjmacro.h>
#include <mujoco/mjsan.h>  // IWYU pragma: keep
#include <mujoco/mjtype.h>
#include "engine/engine_crossplatform.h"
#include "engine/engine_inline.h"
#include "engine/engine_memory.h"
#include "engine/engine_simd.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_misc.h"

//------------------------------ sparse operations -------------------------------------------------


// dot-productX3 helper (always inlined into mju_dotSparseX3 and mju_mulMatVecSparse)
static mjALWAYS_INLINE void dotSparseX3(mjtNum* res0, mjtNum* res1, mjtNum* res2,
                                        const mjtNum* vec10, const mjtNum* vec11,
                                        const mjtNum* vec12, const mjtNum* vec2,
                                        int nnz1, const int* ind1) {
  int i = 0;

  // clear result
  mjtNum RES0 = 0;
  mjtNum RES1 = 0;
  mjtNum RES2 = 0;
  int nnz1_4 = nnz1 - 4;

  // vector part
  if (nnz1_4 >= 0) {
    mjtNum4 val2 = v4_set(vec2[ind1[0]], vec2[ind1[1]], vec2[ind1[2]], vec2[ind1[3]]);
    mjtNum4 sum0 = v4_mul(v4_load(vec10), val2);
    mjtNum4 sum1 = v4_mul(v4_load(vec11), val2);
    mjtNum4 sum2 = v4_mul(v4_load(vec12), val2);
    i = 4;

    // parallel computation
    while (i <= nnz1_4) {
      // get val2 only once
      val2 = v4_set(vec2[ind1[i+0]], vec2[ind1[i+1]], vec2[ind1[i+2]], vec2[ind1[i+3]]);

      // process each val1
      sum0 = v4_add(sum0, v4_mul(v4_load(vec10 + i), val2));
      sum1 = v4_add(sum1, v4_mul(v4_load(vec11 + i), val2));
      sum2 = v4_add(sum2, v4_mul(v4_load(vec12 + i), val2));

      i += 4;
    }

    // reduce
    RES0 = v4_sum(sum0);
    RES1 = v4_sum(sum1);
    RES2 = v4_sum(sum2);
  }

  // scalar part (at most 3 remaining elements, left-to-right to match mju_dotSparse)
  int rem = nnz1 - i;
  if (rem >= 1) {
    mjtNum v2 = vec2[ind1[i]];
    RES0 += vec10[i] * v2;
    RES1 += vec11[i] * v2;
    RES2 += vec12[i] * v2;
    if (rem >= 2) {
      v2 = vec2[ind1[i+1]];
      RES0 += vec10[i+1] * v2;
      RES1 += vec11[i+1] * v2;
      RES2 += vec12[i+1] * v2;
      if (rem >= 3) {
        v2 = vec2[ind1[i+2]];
        RES0 += vec10[i+2] * v2;
        RES1 += vec11[i+2] * v2;
        RES2 += vec12[i+2] * v2;
      }
    }
  }

  // copy result
  *res0 = RES0;
  *res1 = RES1;
  *res2 = RES2;
}


// dot-productX3, first vector is sparse; supernode of size 3
void mju_dotSparseX3(mjtNum* res0, mjtNum* res1, mjtNum* res2,
                     const mjtNum* vec10, const mjtNum* vec11, const mjtNum* vec12,
                     const mjtNum* vec2, int nnz1, const int* ind1) {
  dotSparseX3(res0, res1, res2, vec10, vec11, vec12, vec2, nnz1, ind1);
}


// dot-productX2, first vector is sparse; supernode of size 2
static mjALWAYS_INLINE void dotSparseX2(mjtNum* res, const mjtNum* mat, const int* rowadr,
                                        const mjtNum* vec2, int nnz1, const int* ind1) {
  const mjtNum* vec10 = mat + rowadr[0];
  const mjtNum* vec11 = mat + rowadr[1];
  int i = 0;

  // clear result
  mjtNum RES0 = 0;
  mjtNum RES1 = 0;
  int nnz1_4 = nnz1 - 4;

  // vector part: RESk = sum_i vec1k[i] * vec2[ind1[i]]
  if (nnz1_4 >= 0) {
    mjtNum4 val2 = v4_set(vec2[ind1[0]], vec2[ind1[1]], vec2[ind1[2]], vec2[ind1[3]]);
    mjtNum4 sum0 = v4_mul(v4_load(vec10), val2);
    mjtNum4 sum1 = v4_mul(v4_load(vec11), val2);

    // parallel computation
    for (i=4; i <= nnz1_4; i += 4) {
      val2 = v4_set(vec2[ind1[i+0]], vec2[ind1[i+1]], vec2[ind1[i+2]], vec2[ind1[i+3]]);
      sum0 = v4_add(sum0, v4_mul(v4_load(vec10+i), val2));
      sum1 = v4_add(sum1, v4_mul(v4_load(vec11+i), val2));
    }

    // reduce
    RES0 = v4_sum(sum0);
    RES1 = v4_sum(sum1);
  }

  // scalar part (at most 3 remaining elements, left-to-right to match mju_dotSparse)
  int rem = nnz1 - i;
  if (rem >= 1) {
    mjtNum v2 = vec2[ind1[i]];
    RES0 += vec10[i] * v2;
    RES1 += vec11[i] * v2;
    if (rem >= 2) {
      v2 = vec2[ind1[i+1]];
      RES0 += vec10[i+1] * v2;
      RES1 += vec11[i+1] * v2;
      if (rem >= 3) {
        v2 = vec2[ind1[i+2]];
        RES0 += vec10[i+2] * v2;
        RES1 += vec11[i+2] * v2;
      }
    }
  }

  // copy result
  res[0] = RES0;
  res[1] = RES1;
}


// dot-product, both vectors are sparse
mjtNum mju_dotSparse2(const mjtNum* vec1, const int* ind1, int nnz1,
                      const mjtNum* vec2, const int* ind2, int nnz2) {
  int i1 = 0, i2 = 0;
  mjtNum res = 0;

  // check for empty array
  if (!nnz1 || !nnz2) {
    return 0;
  }

  while (i1 < nnz1 && i2 < nnz2) {
    // get current indices
    int adr1 = ind1[i1], adr2 = ind2[i2];

    // match: accumulate result, advance both
    if (adr1 == adr2) {
      res += vec1[i1++] * vec2[i2++];
    }

    // otherwise advance smaller
    else if (adr1 < adr2) {
      i1++;
    } else {
      i2++;
    }
  }

  return res;
}


// convert matrix from dense to sparse
//  nnz is size of res and colind, return 1 if too small, 0 otherwise
int mju_dense2sparse(mjtNum* res, const mjtNum* mat, int nr, int nc,
                     int* rownnz, int* rowadr, int* colind, int nnz) {
  if (nnz <= 0) {
    return 1;
  }

  int adr = 0;

  // find non-zeros and construct sparse
  for (int r=0; r < nr; r++) {
    // init row
    rownnz[r] = 0;
    rowadr[r] = adr;

    // find non-zeros
    for (int c=0; c < nc; c++) {
      if (mat[r*nc+c]) {
        // check for out of bounds
        if (adr >= nnz) {
          return 1;
        }

        // record index and count
        colind[adr] = c;
        rownnz[r]++;

        // copy element
        res[adr++] = mat[r*nc+c];
      }
    }
  }
  return 0;
}


// convert matrix from sparse to dense
void mju_sparse2dense(mjtNum* res, const mjtNum* mat, int nr, int nc,
                      const int* rownnz, const int* rowadr, const int* colind) {
  // clear
  mju_zero(res, nr*nc);

  // copy non-zeros
  for (int r=0; r < nr; r++) {
    for (int i=0; i < rownnz[r]; i++) {
      res[r*nc + colind[rowadr[r]+i]] = mat[rowadr[r]+i];
    }
  }
}


// convert lower-triangular symmetric CSR matrix to full dense matrix
void mju_sym2dense(mjtNum* res, const mjtNum* mat, int n,
                   const int* rownnz, const int* rowadr, const int* colind) {
  mju_zero(res, n*n);
  for (int i = 0; i < n; i++) {
    int adr = rowadr[i];
    for (int j = 0; j < rownnz[i]; j++) {
      int col = colind[adr+j];
      if (col <= i) {
        res[i*n+col] = mat[adr+j];
        res[col*n+i] = mat[adr+j];
      }
    }
  }
}


// res[row, :] = mat[row, :]
void mju_copySparse(mjtNum* res, const mjtNum* mat, const int* rownnz, const int* rowadr,
                    const int* row, int nrow) {
  for (int i=0; i < nrow; i++) {
    int r = row[i];
    mju_copy(res + rowadr[r], mat + rowadr[r], rownnz[r]);
  }
}


// res[row, :] = 0
void mju_zeroSparse(mjtNum* res, const int* rownnz, const int* rowadr, const int* row, int nrow) {
  for (int i=0; i < nrow; i++) {
    int r = row[i];
    mju_zero(res + rowadr[r], rownnz[r]);
  }
}


// specialize common row lengths, keeping the summation order of mju_dotSparse
static mjALWAYS_INLINE mjtNum dotSparseRow(const mjtNum* row, const mjtNum* vec,
                                           int nnz, const int* ind) {
  if (nnz == 6) {
    mjtNum r0 = row[0] * vec[ind[0]];
    mjtNum r1 = row[1] * vec[ind[1]];
    mjtNum r2 = row[2] * vec[ind[2]];
    mjtNum r3 = row[3] * vec[ind[3]];
    mjtNum r4 = row[4] * vec[ind[4]];
    mjtNum r5 = row[5] * vec[ind[5]];
    return (((r0 + r2) + (r1 + r3)) + r4) + r5;
  }
  if (nnz == 8) {
    mjtNum4 sum = v4_mul(v4_load(row),
                         v4_set(vec[ind[0]], vec[ind[1]], vec[ind[2]], vec[ind[3]]));
    sum = v4_add(sum, v4_mul(v4_load(row + 4),
                             v4_set(vec[ind[4]], vec[ind[5]], vec[ind[6]], vec[ind[7]])));
    return v4_sum(sum);
  }
  if (nnz == 7) {
    mjtNum4 sum = v4_mul(v4_load(row),
                         v4_set(vec[ind[0]], vec[ind[1]], vec[ind[2]], vec[ind[3]]));
    mjtNum res = v4_sum(sum);
    res += row[4] * vec[ind[4]];
    res += row[5] * vec[ind[5]];
    return res + row[6] * vec[ind[6]];
  }
  if (nnz == 3) {
    return (row[0]*vec[ind[0]] + row[1]*vec[ind[1]]) + row[2]*vec[ind[2]];
  }
  if (nnz == 4) {
    mjtNum r0 = row[0] * vec[ind[0]];
    mjtNum r1 = row[1] * vec[ind[1]];
    mjtNum r2 = row[2] * vec[ind[2]];
    mjtNum r3 = row[3] * vec[ind[3]];
    return (r0 + r2) + (r1 + r3);
  }
  return mju_dotSparse(row, vec, nnz, ind);
}


// multiply sparse matrix and dense vector:  res = mat * vec.
void mju_mulMatVecSparse(mjtNum* res, const mjtNum* mat, const mjtNum* vec,
                         int nr, const int* rownnz, const int* rowadr,
                         const int* colind, const int* rowsuper) {
  if (!rowsuper) {
    // regular sparse dot-product
    for (int r=0; r < nr; r++) {
      int adr = rowadr[r];
      res[r] = dotSparseRow(mat+adr, vec, rownnz[r], colind+adr);
    }

    return;
  }

  // regular or supernode
  for (int r=0; r < nr; ) {
    int rs = rowsuper[r];

    // supernode: rs+1 rows share the same column pattern
    if (rs) {
      rs++;
      int nnz = rownnz[r];
      const int* ind = colind + rowadr[r];

      // handle rows in blocks of 3
      while (rs >= 3) {
        dotSparseX3(res+r, res+r+1, res+r+2,
                    mat+rowadr[r], mat+rowadr[r+1], mat+rowadr[r+2],
                    vec, nnz, ind);
        r += 3;
        rs -= 3;
      }

      // handle remaining 2 rows (rs == 1 falls through to single-row path)
      if (rs == 2) {
        dotSparseX2(res+r, mat, rowadr+r, vec, nnz, ind);
        r += 2;
        continue;
      } else if (!rs) {
        continue;
      }
    }

    // single row
    int adr = rowadr[r];
    res[r] = dotSparseRow(mat+adr, vec, rownnz[r], colind+adr);
    r++;
  }
}


// multiply transposed sparse matrix and dense vector:  res = mat' * vec.
void mju_mulMatTVecSparse(mjtNum* res, const mjtNum* mat, const mjtNum* vec, int nr, int nc,
                          const int* rownnz, const int* rowadr, const int* colind) {
  // clear res
  mju_zero(res, nc);

  for (int i=0; i < nr; i++) {
    mjtNum scl = vec[i];

    // skip if 0
    if (!scl) continue;

    // add row scaled by the corresponding vector element
    int nnz = rownnz[i];
    int adr = rowadr[i];
    const int* ind = colind + adr;
    const mjtNum* row = mat + adr;
    for (int j=0; j < nnz; j++) {
      res[ind[j]] += row[j] * scl;
    }
  }
}


// add sparse matrix M to sparse destination matrix
void mju_addToMatSparse(mjtNum* dst, int* rownnz, int* rowadr, int* colind, int nr,
                        const mjtNum* M, const int* M_rownnz, const int* M_rowadr,
                        const int* M_colind) {
  for (int i=0; i < nr; i++) {
    rownnz[i] = mju_combineSparse(dst + rowadr[i], M + M_rowadr[i], 1, 1,
                                  rownnz[i], M_rownnz[i], colind + rowadr[i],
                                  M_colind + M_rowadr[i]);
  }
}


// add symmetric matrix (lower triangle) to dense matrix, upper triangle optional
void mju_addToSymSparse(mjtNum* res, const mjtNum* mat, int n,
                        const int* rownnz, const int* rowadr, const int* colind, int flg_upper) {
  for (int i=0; i < n; i++) {
    int start = rowadr[i];
    int end = start + rownnz[i];
    for (int adr=start; adr < end; adr++) {
      mjtNum val = mat[adr];
      int j = colind[adr];

      // lower + diagonal
      res[i*n+j] += val;

      // strict upper
      if (flg_upper && j < i) {
        res[j*n+i] += val;
      }
    }
  }
}


// multiply symmetric matrix (only lower triangle represented) by vector:
//  res = (mat + strict_upper(mat')) * vec
void mju_mulSymVecSparse(mjtNum* restrict res, const mjtNum* restrict mat,
                         const mjtNum* restrict vec, int n,
                         const int* restrict rownnz, const int* restrict rowadr,
                         const int* restrict colind) {
  // multiply
  for (int i=0; i < n; i++) {
    int adr = rowadr[i];
    int diag = rownnz[i] - 1;
    const mjtNum* row = mat + adr;

    // diagonal
    mjtNum vec_i = vec[i];
    mjtNum res_i = row[diag] * vec_i;

    // off-diagonals
    const int* ind = colind + adr;
    for (int k=diag-1; k >= 0; k--) {
      int j = ind[k];
      mjtNum val = row[k];
      res_i += val * vec[j];  // strict lower
      res[j] += val * vec_i;  // strict upper
    }
    res[i] = res_i;
  }
}


// count the number of non-zeros in the sum of two sparse vectors
int mju_combineSparseCount(int a_nnz, int b_nnz, const int* a_ind, const int* b_ind) {
  int a = 0, b = 0, c_nnz = 0;

  // count c_nnz: nonzero indices common to both a and b
  while (a < a_nnz && b < b_nnz) {
    // common index, increment everything
    if (a_ind[a] == b_ind[b]) {
      c_nnz++;
      a++;
      b++;
    }

    // update smallest index
    else if (a_ind[a] < b_ind[b]) {
      a++;
    } else {
      b++;
    }
  }

  // union minus the intersection
  return a_nnz + b_nnz - c_nnz;
}


// incomplete combine sparse: dst = a*dst + b*src at common indices
void mju_combineSparseInc(mjtNum* dst, const mjtNum* src, int n, mjtNum a, mjtNum b,
                          int dst_nnz, int src_nnz, const int* dst_ind, const int* src_ind) {
  // check for identical pattern
  if (dst_nnz == src_nnz) {
    if (mju_compare(dst_ind, src_ind, dst_nnz)) {
      // combine mjtNum data directly
      mju_addToSclScl(dst, src, a, b, dst_nnz);
      return;
    }
  }

  (void) n;

  // scale dst by a
  if (a != 1) {
    mju_scl(dst, dst, a, dst_nnz);
  }

  // add src*b at common indices
  mju_addToSclSparseInc(dst, src, dst_nnz, dst_ind, src_nnz, src_ind, b);
}


// dst += scl*src, only at common non-zero indices
void mju_addToSclSparseInc(mjtNum* restrict dst, const mjtNum* restrict src,
                           int nnzdst, const int* restrict inddst,
                           int nnzsrc, const int* restrict indsrc, mjtNum scl) {
  if (nnzdst <= 0 || nnzsrc <= 0 || !scl) {
    return;
  }

  int adrs = 0, adrd = 0;
  while (adrs < nnzsrc && adrd < nnzdst) {
    int inds = indsrc[adrs];
    int indd = inddst[adrd];

    if (inds == indd) {
      dst[adrd] += scl * src[adrs];
      adrs++;
      adrd++;
    } else if (inds < indd) {
      adrs++;
    } else {
      adrd++;
    }
  }
}


// add to sparse matrix: dst = dst + scl*src, return nnz of result
int mju_addToSparseMat(mjtNum* dst, const mjtNum* src, int n, int nrow, mjtNum scl,
                       int dst_nnz, int src_nnz, int* dst_ind, const int* src_ind,
                       mjtNum* buf, int* buf_ind) {
  // check for identical pattern
  if (dst_nnz == src_nnz) {
    if (dst_nnz == 0) {
      return 0;
    }
    if (mju_compare(dst_ind, src_ind, dst_nnz)) {
      // combine mjtNum data directly
      mju_addToScl(dst, src, scl, nrow*dst_nnz);
      return dst_nnz;
    }
  }

  // prepare to merge src and dst into buf^T
  int si = 0, di = 0, nnz = 0;
  int sadr = src_nnz ? src_ind[0] : n+1;
  int dadr = dst_nnz ? dst_ind[0] : n+1;

  // merge matrices
  while (si < src_nnz || di < dst_nnz) {
    // both
    if (sadr == dadr) {
      for (int k=0; k < nrow; k++) {
        buf[nrow*nnz+k] = dst[di+k*dst_nnz] + scl*src[si+k*src_nnz];
      }

      buf_ind[nnz++] = sadr;
      si++;
      di++;
      sadr = si < src_nnz ? src_ind[si] : n+1;
      dadr = di < dst_nnz ? dst_ind[di] : n+1;
    }

    // dst only
    else if (dadr < sadr) {
      for (int k=0; k < nrow; k++) {
        buf[nrow*nnz+k] = dst[di+k*dst_nnz];
      }

      buf_ind[nnz++] = dadr;
      di++;
      dadr = di < dst_nnz ? dst_ind[di] : n+1;
    }

    // src only
    else {
      for (int k=0; k < nrow; k++) {
        buf[nrow*nnz+k] = scl*src[si+k*src_nnz];
      }

      buf_ind[nnz++] = sadr;
      si++;
      sadr = si < src_nnz ? src_ind[si] : n+1;
    }
  }

  // copy transposed buf into dst
  mju_transpose(dst, buf, nnz, nrow);
  mju_copyInt(dst_ind, buf_ind, nnz);

  return nnz;
}


// add(merge) two chains
int mju_addChains(int* res, int n, int NV1, int NV2,
                  const int* chain1, const int* chain2) {
  (void) n;
  return mj_mergeSorted(res, chain1, NV1, chain2, NV2);
}


// compress sparse matrix, remove elements with abs(value) <= minval, return total non-zeros
int mju_compressSparse(mjtNum* mat, int nr, int nc, int* rownnz, int* rowadr, int* colind,
                       mjtNum minval) {
  if (nr <= 0) {
    return 0;
  }
  int remove_small = minval >= 0;
  int adr = 0;
  for (int r=0; r < nr; r++) {
    // save old rowadr, record new
    int rowadr_old = rowadr[r];
    rowadr[r] = adr;

    // shift mat and colind
    int nnz = 0;
    int end = rowadr_old + rownnz[r];
    for (int adr_old=rowadr_old; adr_old < end; adr_old++) {
      if (remove_small && mju_abs(mat[adr_old]) <= minval) {
        continue;
      }
      if (adr != adr_old) {
        mat[adr] = mat[adr_old];
        colind[adr] = colind[adr_old];
      }
      adr++;
      if (remove_small) nnz++;
    }
    if (remove_small) rownnz[r] = nnz;
  }

  return rowadr[nr-1] + rownnz[nr-1];
}


// scatter 4 contiguous rows of a supernode into transposed CSR
static void transposeScatter4(mjtNum* restrict res, int* restrict res_rowadr,
                              int* restrict res_colind, const int* restrict col_r,
                              const mjtNum* restrict mat_r, int r, int nnz) {
  const mjtNum* restrict m0 = mat_r;
  const mjtNum* restrict m1 = m0 + nnz;
  const mjtNum* restrict m2 = m1 + nnz;
  const mjtNum* restrict m3 = m2 + nnz;
  for (int j=0; j < nnz; j++) {
    int c = col_r[j];
    int adr = res_rowadr[c];
    res_rowadr[c] = adr + 4;
    res_colind[adr+0] = r;
    res_colind[adr+1] = r+1;
    res_colind[adr+2] = r+2;
    res_colind[adr+3] = r+3;
    res[adr+0] = m0[j];
    res[adr+1] = m1[j];
    res[adr+2] = m2[j];
    res[adr+3] = m3[j];
  }
}


// scatter 3 contiguous rows of a supernode into transposed CSR
static void transposeScatter3(mjtNum* restrict res, int* restrict res_rowadr,
                              int* restrict res_colind, const int* restrict col_r,
                              const mjtNum* restrict mat_r, int r, int nnz) {
  const mjtNum* restrict m0 = mat_r;
  const mjtNum* restrict m1 = m0 + nnz;
  const mjtNum* restrict m2 = m1 + nnz;
  for (int j=0; j < nnz; j++) {
    int c = col_r[j];
    int adr = res_rowadr[c];
    res_rowadr[c] = adr + 3;
    res_colind[adr+0] = r;
    res_colind[adr+1] = r+1;
    res_colind[adr+2] = r+2;
    res[adr+0] = m0[j];
    res[adr+1] = m1[j];
    res[adr+2] = m2[j];
  }
}


// scatter 2 contiguous rows of a supernode into transposed CSR
static void transposeScatter2(mjtNum* restrict res, int* restrict res_rowadr,
                              int* restrict res_colind, const int* restrict col_r,
                              const mjtNum* restrict mat_r, int r, int nnz) {
  const mjtNum* restrict m0 = mat_r;
  const mjtNum* restrict m1 = m0 + nnz;
  for (int j=0; j < nnz; j++) {
    int c = col_r[j];
    int adr = res_rowadr[c];
    res_rowadr[c] = adr + 2;
    res_colind[adr+0] = r;
    res_colind[adr+1] = r+1;
    res[adr+0] = m0[j];
    res[adr+1] = m1[j];
  }
}


// scatter 1 row into transposed CSR
static void transposeScatter1(mjtNum* restrict res, int* restrict res_rowadr,
                              int* restrict res_colind, const int* restrict col_r,
                              const mjtNum* restrict mat_r, int r, int nnz) {
  for (int j=0; j < nnz; j++) {
    int c = col_r[j];
    int adr = res_rowadr[c]++;
    res_colind[adr] = r;
    res[adr] = mat_r[j];
  }
}


// pattern-only scatter pass of sparse transpose using optional input row supernodes
static inline void transposePattern(int nr, int* restrict res_rowadr, int* restrict res_colind,
                                    const int* restrict rownnz, const int* restrict rowadr,
                                    const int* restrict colind, const int* restrict rowsuper) {
  int row_offset = rowadr[0];
  for (int r=0; r < nr; ) {
    int ns = rowsuper ? rowsuper[r] + 1 : 1;
    int nnz = rownnz[r];
    if (nnz > 0) {
      const int* restrict col_r = colind + (rowadr[r] - row_offset);
      if (ns == 1) {
        for (int j=0; j < nnz; j++) {
          res_colind[res_rowadr[col_r[j]]++] = r;
        }
      } else {
        for (int j=0; j < nnz; j++) {
          int c = col_r[j];
          int adr = res_rowadr[c];
          res_rowadr[c] = adr + ns;
          int* restrict dst_col = res_colind + adr;
          for (int s=0; s < ns; s++) {
            dst_col[s] = r + s;
          }
        }
      }
    }
    r += ns;
  }
}


// pass 2 of sparse transpose: fill res_colind (and res if non-NULL) using optional row supernodes;
// res_rowadr holds row starts on entry, advances as per-row write cursors, and is restored on exit
static void transposeSparseScatter(mjtNum* restrict res, const mjtNum* restrict mat, int nr, int nc,
                                   int* restrict res_rowadr, int* restrict res_colind,
                                   const int* restrict rownnz, const int* restrict rowadr,
                                   const int* restrict colind, const int* restrict rowsuper) {
  if (!nr || !nc) return;

  // scatter with values
  if (res) {
    int row_offset = rowadr[0];
    for (int r=0; r < nr; ) {
      int ns = rowsuper ? rowsuper[r] + 1 : 1;
      int nnz = rownnz[r];
      if (!nnz) {
        r += ns;
        continue;
      }

      int start0 = rowadr[r] - row_offset;

      // require contiguous row storage across the supernode for strided value access
      if (ns > 1 && rowadr[r+ns-1] - row_offset != start0 + (ns-1)*nnz) {
        ns = 1;
      }

      const int* restrict col_r = colind + start0;
      const mjtNum* restrict mat_r = mat + start0;

      // decompose supernode into 4-row blocks plus a 1..3-row tail
      int s = 0;
      while (ns - s >= 4) {
        transposeScatter4(res, res_rowadr, res_colind, col_r, mat_r + s*nnz, r + s, nnz);
        s += 4;
      }
      int rem = ns - s;
      if (rem == 3) {
        transposeScatter3(res, res_rowadr, res_colind, col_r, mat_r + s*nnz, r + s, nnz);
      } else if (rem == 2) {
        transposeScatter2(res, res_rowadr, res_colind, col_r, mat_r + s*nnz, r + s, nnz);
      } else if (rem == 1) {
        transposeScatter1(res, res_rowadr, res_colind, col_r, mat_r + s*nnz, r + s, nnz);
      }

      r += ns;
    }
  }

  // pattern-only scatter
  else {
    transposePattern(nr, res_rowadr, res_colind, rownnz, rowadr, colind, rowsuper);
  }

  // shift back row addresses
  for (int i=nc-1; i > 0; i--) {
    res_rowadr[i] = res_rowadr[i-1];
  }
  res_rowadr[0] = 0;
}


// transpose sparse matrix, optionally compute output row supernodes and use input row supernodes
void mju_transposeSparse(mjtNum* restrict res, const mjtNum* restrict mat, int nr, int nc,
                         int* restrict res_rownnz, int* restrict res_rowadr,
                         int* restrict res_colind, int* restrict res_rowsuper,
                         const int* restrict rownnz, const int* restrict rowadr,
                         const int* restrict colind, const int* restrict rowsuper) {
  if (!nr || !nc) return;

  // pass 1: count non-zeros per transposed row, compute res_rowsuper and res_rowadr
  if (res_rownnz) {
    // clear number of non-zeros for each row of transposed
    mju_zeroInt(res_rownnz, nc);

    // handle the case where the first row of mat is nonzero (offset wrt the base pointers)
    int row_offset = rowadr[0];

    // count non-zeros per transposed row, optionally tracking non-supernode column boundaries
    if (res_rowsuper) {
      for (int i=0; i < nc-1; i++) {
        res_rowsuper[i] = 1;
      }
      res_rowsuper[nc-1] = 0;

      for (int r=0; r < nr; ) {
        int ns = rowsuper ? rowsuper[r] + 1 : 1;
        int nnz = rownnz[r];
        if (nnz > 0) {
          const int* restrict col_r = colind + (rowadr[r] - row_offset);
          int c_prev = col_r[0];
          res_rownnz[c_prev] += ns;
          if (c_prev > 0) {
            res_rowsuper[c_prev-1] = 0;
          }
          for (int j=1; j < nnz; j++) {
            int c = col_r[j];
            res_rownnz[c] += ns;
            if (c != c_prev + 1) {
              res_rowsuper[c-1] = 0;
            }
            c_prev = c;
          }
        }
        r += ns;
      }

      // finalize and accumulate output supernodes
      for (int i=0; i < nc-1; i++) {
        res_rowsuper[i] &= (res_rownnz[i] == res_rownnz[i+1]);
      }
      for (int i=nc-2; i >= 0; i--) {
        if (res_rowsuper[i]) {
          res_rowsuper[i] += res_rowsuper[i+1];
        }
      }
    } else {
      for (int r=0; r < nr; ) {
        int ns = rowsuper ? rowsuper[r] + 1 : 1;
        int nnz = rownnz[r];
        if (nnz > 0) {
          const int* restrict col_r = colind + (rowadr[r] - row_offset);
          for (int j=0; j < nnz; j++) {
            res_rownnz[col_r[j]] += ns;
          }
        }
        r += ns;
      }
    }

    // compute the row addresses for the transposed matrix
    res_rowadr[0] = 0;
    for (int i=1; i < nc; i++) {
      res_rowadr[i] = res_rowadr[i-1] + res_rownnz[i-1];
    }
  }

  // pass 2: fill res_colind and optional res values (advances and restores res_rowadr)
  transposeSparseScatter(res, mat, nr, nc, res_rowadr, res_colind,
                         rownnz, rowadr, colind, rowsuper);
}


// construct row supernodes
void mju_superSparse(int nr, int* rowsuper,
                     const int* rownnz, const int* rowadr, const int* colind) {
  // no rows: nothing to do
  if (!nr) {
    return;
  }

  // find match to child
  for (int r=0; r < nr-1; r++) {
    // different number of nonzeros: cannot be a match
    if (rownnz[r] != rownnz[r+1]) {
      rowsuper[r] = 0;
    }

    // same number of nonzeros: compare colind vectors
    else {
      rowsuper[r] = mju_compare(colind+rowadr[r], colind+rowadr[r+1], rownnz[r]);
    }
  }

  // clear last (by definition)
  rowsuper[nr-1] = 0;

  // accumulate in reverse
  for (int r=nr-2; r >= 0; r--) {
    if (rowsuper[r]) {
      rowsuper[r] += rowsuper[r+1];
    }
  }
}


// precount res_rownnz and precompute res_rowadr for mju_sqrMatTDSparse, return total non-zeros
int mju_sqrMatTDSparseCount(int* res_rownnz, int* res_rowadr, int nr,
                            const int* rownnz, const int* rowadr, const int* colind,
                            const int* rownnzT, const int* rowadrT, const int* colindT,
                            const int* rowsuperT, mjData* d, int flg_upper) {
  if (nr <= 0) {
    return 0;
  }
  mj_markStack(d);
  int* chain = mjSTACKALLOC(d, 2*nr, int);
  int nchain = 0;
  int* res_colind = NULL;

  for (int r=0; r < nr; r++) {
    // supernode; copy everything to next row
    if (rowsuperT && r > 0 && rowsuperT[r-1] > 0) {
      res_rownnz[r] = res_rownnz[r-1];

      // fill in upper triangle
      if (flg_upper) {
        for (int j=0; j < nchain; j++) {
          res_rownnz[res_colind[j]]++;
        }
      }

      // update chain with diagonal
      if (rownnzT[r]) {
        res_colind[nchain++] = r;
        res_rownnz[r]++;
      }
    } else {
      int inew = 0, iold = nr;
      nchain = 0;

      for (int i=0; i < rownnzT[r]; i++) {
        int c = colindT[rowadrT[r] + i];

        int adr = inew;
        inew = iold;
        iold = adr;

        int nnewchain = 0;
        adr = 0;
        int end = rowadr[c] + rownnz[c];
        for (int adr1=rowadr[c]; adr1 < end; adr1++) {
          int col_mat = colind[adr1];
          while (adr < nchain && chain[iold+adr] < col_mat && chain[iold+adr] <= r) {
            chain[inew+nnewchain++] = chain[iold+adr++];
          }

          // skip upper triangle
          if (col_mat > r) {
            break;
          }

          if (adr < nchain && chain[iold+adr] == col_mat) {
            adr++;
          }
          chain[inew+nnewchain++] = col_mat;
        }

        while (adr < nchain && chain[iold+adr] <= r) {
          chain[inew+nnewchain++] = chain[iold+adr++];
        }
        nchain = nnewchain;
      }

      // only computed for lower triangle
      res_rownnz[r] = nchain;
      res_colind = chain + inew;

      // update upper triangle
      if (flg_upper) {
        int nchain_end = nchain;

        // avoid double counting
        if (nchain > 0 && res_colind[nchain-1] == r) {
          nchain_end = nchain - 1;
        }

        for (int j=0; j < nchain_end; j++) {
          res_rownnz[res_colind[j]]++;
        }
      }
    }
  }

  res_rowadr[0] = 0;
  for (int r = 1; r < nr; r++) {
    res_rowadr[r] = res_rowadr[r-1] + res_rownnz[r-1];
  }

  mj_freeStack(d);

  return res_rowadr[nr-1] + res_rownnz[nr-1];
}


// precompute res_rowadr for mju_sqrMatTDSparse using uncompressed memory
void mju_sqrMatTDUncompressedInit(int* res_rowadr, int nc) {
  for (int r=0; r < nc; r++) {
    res_rowadr[r] = r*nc;
  }
}


// max number of supernodes handled by column-based matrix squaring functions
#define mjMAXSUPER 8

// column-based symbolic phase for sparse matrix squaring: compute sparsity pattern of M'*M
//   if res_colind is NULL: count mode, fill res_rownnz/res_rowadr, return nnz
//   if res_colind is not NULL: fill mode, write sorted column indices
//   if res_diagind is not NULL: also fill upper triangle and output diagonal indices
//     (res_diagind[r] = -1 for empty rows)
int mju_sqrMatTDSparseSymbolic(
    int* restrict res_rownnz, int* restrict res_rowadr,
    int* restrict res_colind, int* restrict res_diagind, int nr, int nc,
    const int* rownnz, const int* rowadr, const int* colind, const int* rowsuper,
    const int* rownnzT, const int* rowadrT, const int* colindT, const int* rowsuperT, mjData* d) {
  if (nc <= 0 || nr <= 0) {
    if (nc > 0) {
      mju_zeroInt(res_rownnz, nc);
      if (!res_colind) {
        mju_zeroInt(res_rowadr, nc);
      }
      if (res_diagind) {
        mju_fillInt(res_diagind, -1, nc);
      }
    }
    return 0;
  }

  mj_markStack(d);

  // reinterpret M^T as CSC
  const int* colnnz = rownnzT;
  const int* coladr = rowadrT;
  const int* rowind = colindT;
  const int* colsuper = rowsuperT;

  // drop colsuper if all zeros so inner k loop avoids dependent colsuper[j] loads
  if (colsuper) {
    int any_super = 0;
    for (int c=0; c < nc; c++) {
      if (colsuper[c]) {
        any_super = 1;
        break;
      }
    }
    if (!any_super) {
      colsuper = NULL;
    }
  }

  // reinterpret M as CSC
  const int* colnnzT = rownnz;
  const int* coladrT = rowadr;
  const int* rowindT = colind;

  // marker[j] == tag if row j has been visited in current column batch
  int* restrict marker = mjSTACKALLOC(d, nc, int);
  mju_zeroInt(marker, nc);

  // rowstart[r]: first index in row r of M where column > current result column
  int* restrict rowstart = mjSTACKALLOC(d, nr, int);
  mju_zeroInt(rowstart, nr);

  // clear res_rownnz (used for both counting and filling)
  mju_zeroInt(res_rownnz, nc);

  // process result columns c = 0, 1, ..., nc-1
  int ns;  // set in the loop
  for (int c=0; c < nc; c += ns) {
    // column c of M^T
    int nnz_c = colnnz[c];
    int adr_c = coladr[c];
    const int* ind_c = rowind + adr_c;

    // supernode size: all consecutive columns sharing the same sparsity pattern
    ns = colsuper ? 1 + colsuper[c] : 1;

    // if column batch is empty, nothing to do (must follow ns computation since loop steps by ns)
    if (!nnz_c) {
      continue;
    }

    int tag = c + 1;

    // fill mode: write column indices directly into result rows
    if (res_colind) {
      if (ns == 1) {
        res_colind[res_rowadr[c] + res_rownnz[c]++] = c;
        if (!colsuper) {
          for (int i=0; i < nnz_c; i++) {
            int r = ind_c[i];
            int nnzT = colnnzT[r];
            const int* indT = rowindT + coladrT[r];

            // column c is at rowstart[r]; scan j >= c+1 branchlessly (diagonal slot is free)
            for (int k=++rowstart[r]; k < nnzT; k++) {
              int j = indT[k];
              int is_new = (marker[j] != tag);
              marker[j] = tag;
              int pos = res_rownnz[j];
              res_colind[res_rowadr[j] + pos] = c;
              res_rownnz[j] = pos + is_new;
            }
            if (rowsuper) {
              i += rowsuper[r];
            }
          }
        } else {
          for (int i=0; i < nnz_c; i++) {
            int r = ind_c[i];
            int nnzT = colnnzT[r];
            const int* indT = rowindT + coladrT[r];

            // column c is at rowstart[r]; scan j >= c+1
            for (int k=++rowstart[r]; k < nnzT; k++) {
              int j = indT[k];
              int ns_j = 1 + colsuper[j];
              if (marker[j] != tag) {
                marker[j] = tag;
                for (int t=0; t < ns_j; t++) {
                  int row = j + t;
                  res_colind[res_rowadr[row] + res_rownnz[row]++] = c;
                }
              }
              k += ns_j - 1;
            }
            if (rowsuper) {
              i += rowsuper[r];
            }
          }
        }
      } else {
        // write supernode lower-triangle and diagonal entries (rows c .. c+ns-1)
        for (int s=0; s < ns; s++) {
          int col = c + s;
          int adr_col = res_rowadr[col] + res_rownnz[col];
          for (int k=0; k <= s; k++) {
            res_colind[adr_col+k] = c + k;
          }
          res_rownnz[col] += s + 1;
        }

        // write off-diagonal entries for rows j >= c + ns
        for (int i=0; i < nnz_c; i++) {
          int r = ind_c[i];
          int nnzT = colnnzT[r];
          const int* indT = rowindT + coladrT[r];

          // columns c .. c+ns-1 are at rowstart[r] .. rowstart[r]+ns-1; scan j >= c+ns
          for (int k=(rowstart[r] += ns); k < nnzT; k++) {
            int j = indT[k];
            int ns_j = 1 + colsuper[j];
            if (marker[j] != tag) {
              marker[j] = tag;
              for (int t=0; t < ns_j; t++) {
                int row = j + t;
                int adr_j = res_rowadr[row] + res_rownnz[row];
                for (int s=0; s < ns; s++) {
                  res_colind[adr_j+s] = c + s;
                }
                res_rownnz[row] += ns;
              }
            }
            k += ns_j - 1;
          }
          if (rowsuper) {
            i += rowsuper[r];
          }
        }
      }
    }

    // count mode: accumulate row counts directly using timestamp markers
    else {
      int off_cnt = 0;
      if (!colsuper) {
        for (int i=0; i < nnz_c; i++) {
          int r = ind_c[i];
          int nnzT = colnnzT[r];
          const int* indT = rowindT + coladrT[r];

          // column c is at rowstart[r]; scan j >= c+1 branchlessly
          for (int k=++rowstart[r]; k < nnzT; k++) {
            int j = indT[k];
            int is_new = (marker[j] != tag);
            marker[j] = tag;
            off_cnt += is_new;
            res_rownnz[j] += is_new;
          }
          if (rowsuper) {
            i += rowsuper[r];
          }
        }
      } else {
        for (int i=0; i < nnz_c; i++) {
          int r = ind_c[i];
          int nnzT = colnnzT[r];
          const int* indT = rowindT + coladrT[r];

          // columns c .. c+ns-1 are at rowstart[r] .. rowstart[r]+ns-1; scan j >= c+ns
          for (int k=(rowstart[r] += ns); k < nnzT; k++) {
            int j = indT[k];
            int ns_j = 1 + colsuper[j];
            if (marker[j] != tag) {
              marker[j] = tag;
              off_cnt += ns_j;
              for (int t=0; t < ns_j; t++) {
                res_rownnz[j+t] += ns;
              }
            }
            k += ns_j - 1;
          }
          if (rowsuper) {
            i += rowsuper[r];
          }
        }
      }

      // count supernode lower-triangle, diagonal, and optional upper-triangle entries
      if (res_diagind) {
        for (int s=0; s < ns; s++) {
          res_rownnz[c+s] += ns + off_cnt;
        }
      } else {
        for (int s=0; s < ns; s++) {
          res_rownnz[c+s] += s + 1;
        }
      }
    }
  }

  // count mode: compute res_rowadr from res_rownnz
  if (!res_colind) {
    res_rowadr[0] = 0;
    for (int r=1; r < nc; r++) {
      res_rowadr[r] = res_rowadr[r-1] + res_rownnz[r-1];
    }
  }

  // fill mode with upper triangle: record diagonal positions and mirror from lower
  if (res_colind && res_diagind) {
    // save current counts (lower + diagonal)
    int* lower_nnz = mjSTACKALLOC(d, nc, int);
    mju_copyInt(lower_nnz, res_rownnz, nc);

    // save diagonal indices
    for (int r=0; r < nc; r++) {
      res_diagind[r] = lower_nnz[r] ? (res_rowadr[r] + lower_nnz[r] - 1) : -1;
    }

    // fill upper triangle: for each strictly lower entry (r, c) with c < r, write r to row c
    for (int r=0; r < nc; r++) {
      int adr = res_rowadr[r];
      int off = lower_nnz[r] - 1;
      for (int j=0; j < off; j++) {
        int col = res_colind[adr+j];
        res_colind[res_rowadr[col] + res_rownnz[col]++] = r;
      }
    }
  }

  mj_freeStack(d);

  return res_rowadr[nc-1] + res_rownnz[nc-1];
}


// read-only input matrix pointers for mju_sqrMatTDSparseNumeric supernode helpers
typedef struct {
  const mjtNum* restrict mat;
  const int* restrict rowadr;
  const int* restrict colind;
  const mjtNum* restrict diag;
} mjSqrMatInput;


// advance *pi to next row k with non-zero diag[k], returning row index or -1
static inline int nextActiveRow(int* pi, int* k_out, mjtNum* dk_out,
                                const int* restrict colindT_r,
                                const mjtNum* restrict diag, int nnzT_r) {
  for (int i=*pi; i < nnzT_r; i++) {
    int k = colindT_r[i];
    mjtNum dk = diag ? diag[k] : 1;
    if (!diag || dk != 0) {
      *pi = i + 1;
      *k_out = k;
      *dk_out = dk;
      return i;
    }
  }
  *pi = nnzT_r;
  return -1;
}


// build 4-wide scaled row vector, zeroing lanes >= ns
static inline mjtNum4 loadScale4(mjtNum v0, mjtNum v1, mjtNum v2, mjtNum v3,
                                 const mjtNum* restrict diag, mjtNum dk,
                                 mjtMask4 mask, mjtNum4 vzero) {
  mjtNum4 sc = v4_set(v0, v1, v2, v3);
  if (diag) {
    sc = v4_mul(sc, v4_splat(dk));
  }
  return v4_select(mask, sc, vzero);
}


// build 8-wide scaled row vectors (lo and hi), zeroing lanes >= ns
static inline void loadScale8(mjtNum4* sc_lo, mjtNum4* sc_hi,
                              const mjtNum* const p[mjMAXSUPER], int idx,
                              const mjtNum* restrict diag, mjtNum dk,
                              mjtMask4 mask_hi, mjtNum4 vzero) {
  mjtNum4 lo = v4_set(p[0][idx], p[1][idx], p[2][idx], p[3][idx]);
  mjtNum4 hi = v4_set(p[4][idx], p[5][idx], p[6][idx], p[7][idx]);
  if (diag) {
    mjtNum4 vdk = v4_splat(dk);
    lo = v4_mul(lo, vdk);
    hi = v4_mul(hi, vdk);
  }
  *sc_lo = lo;
  *sc_hi = v4_select(mask_hi, hi, vzero);
}


// accumulate off-diagonal entries of one row into 4-wide buffer (column r acts as sentinel)
static inline void accumOffDiag4(mjtNum* restrict buffer, const int* restrict ind,
                                 const mjtNum* restrict val, mjtNum4 sc, int j, int r) {
  for (; ; j++) {
    int c = ind[j];
    if (c >= r) {
      break;
    }
    mjtNum* buf = buffer + c*mjMAXSUPER;
    v4_store(buf, v4_add(v4_load(buf), v4_mul(sc, v4_splat(val[j]))));
  }
}


// accumulate off-diagonal entries of one row into 8-wide buffer (column r acts as sentinel)
static inline void accumOffDiag8(mjtNum* restrict buffer, const int* restrict ind,
                                 const mjtNum* restrict val, mjtNum4 sc_lo, mjtNum4 sc_hi,
                                 int j, int r) {
  for (; ; j++) {
    int c = ind[j];
    if (c >= r) {
      break;
    }
    mjtNum* buf = buffer + c*mjMAXSUPER;
    mjtNum4 vk = v4_splat(val[j]);
    v4_store(buf,   v4_add(v4_load(buf),   v4_mul(sc_lo, vk)));
    v4_store(buf+4, v4_add(v4_load(buf+4), v4_mul(sc_hi, vk)));
  }
}


// accumulate supernode block and off-diagonal entries for 2 <= ns <= 4 rows
// outlined to avoid 32-byte stack realignment in mju_sqrMatTDSparseNumeric
static mjNOINLINE void sqrMatSuper4(mjtNum block[mjMAXSUPER][mjMAXSUPER],
                                    mjtNum* restrict buffer, const mjSqrMatInput* in,
                                    const mjtNum* const matT_s[mjMAXSUPER],
                                    const int* restrict colindT_r, int nnzT_r,
                                    int r, int ns, int any_off) {
  // alias unused rows to p0 for safe unconditional loads; masked out below
  const mjtNum* restrict p0 = matT_s[0];
  const mjtNum* restrict p1 = matT_s[1];
  const mjtNum* restrict p2 = ns > 2 ? matT_s[2] : p0;
  const mjtNum* restrict p3 = ns > 3 ? matT_s[3] : p0;
  const mjtNum* restrict diag = in->diag;
  const mjtNum* restrict mat = in->mat;
  const int* restrict rowadr = in->rowadr;
  const int* restrict colind = in->colind;

  mjtNum4 vzero = v4_splat(0);
  mjtMask4 mask = v4_cmplt(v4_set(0, 1, 2, 3), v4_splat((mjtNum)ns));

  // keep supernode block rows in SIMD registers: blk[t][s] = res[r+s, r+t]
  mjtNum4 b0 = vzero, b1 = vzero, b2 = vzero, b3 = vzero;

  int i = 0;
  while (i < nnzT_r) {
    // find first active row k0
    int k0;
    mjtNum dk0;
    int i0 = nextActiveRow(&i, &k0, &dk0, colindT_r, diag, nnzT_r);
    if (i0 < 0) {
      break;
    }

    // scale[0..ns-1] = (diag ? dk0 : 1) * matT_s[s][i0], zeroing lanes >= ns
    mjtNum v00 = p0[i0], v01 = p1[i0], v02 = p2[i0], v03 = p3[i0];
    mjtNum4 sc0 = loadScale4(v00, v01, v02, v03, diag, dk0, mask, vzero);

    // accumulate k0 into supernode block: block[t][s] += sc0[s] * matT_s[t][i0]
    b0 = v4_add(b0, v4_mul(sc0, v4_splat(v00)));
    b1 = v4_add(b1, v4_mul(sc0, v4_splat(v01)));
    if (ns > 2) b2 = v4_add(b2, v4_mul(sc0, v4_splat(v02)));
    if (ns > 3) b3 = v4_add(b3, v4_mul(sc0, v4_splat(v03)));

    // no off-diagonal columns left of r: only the supernode block is needed
    if (!any_off) {
      continue;
    }

    // find second active row k1 for 2-row k blocking
    int k1;
    mjtNum dk1;
    int i1 = nextActiveRow(&i, &k1, &dk1, colindT_r, diag, nnzT_r);

    int adr0 = rowadr[k0];
    const int* restrict ind0 = colind + adr0;
    const mjtNum* restrict val0 = mat + adr0;

    // paired row k1: accumulate block and lockstep off-diagonal columns
    if (i1 >= 0) {
      mjtNum v10 = p0[i1], v11 = p1[i1], v12 = p2[i1], v13 = p3[i1];
      mjtNum4 sc1 = loadScale4(v10, v11, v12, v13, diag, dk1, mask, vzero);
      b0 = v4_add(b0, v4_mul(sc1, v4_splat(v10)));
      b1 = v4_add(b1, v4_mul(sc1, v4_splat(v11)));
      if (ns > 2) b2 = v4_add(b2, v4_mul(sc1, v4_splat(v12)));
      if (ns > 3) b3 = v4_add(b3, v4_mul(sc1, v4_splat(v13)));

      int adr1 = rowadr[k1];
      const int* restrict ind1 = colind + adr1;
      const mjtNum* restrict val1 = mat + adr1;

      // accumulate k0 and k1 in lockstep while column indices match (k0 then k1)
      // scalar equivalent: buf[s] = (buf[s] + sc0[s]*val0[j]) + sc1[s]*val1[j]
      int j = 0;
      for (; ; j++) {
        int c0 = ind0[j];
        int c1 = ind1[j];
        if (c0 != c1 || c0 >= r) {
          break;
        }
        mjtNum* buf = buffer + c0*mjMAXSUPER;
        mjtNum4 b = v4_load(buf);
        b = v4_add(b, v4_mul(sc0, v4_splat(val0[j])));
        b = v4_add(b, v4_mul(sc1, v4_splat(val1[j])));
        v4_store(buf, b);
      }

      // finish remaining off-diagonal entries of k0, then k1
      accumOffDiag4(buffer, ind0, val0, sc0, j, r);
      accumOffDiag4(buffer, ind1, val1, sc1, j, r);
    }

    // single trailing row k0
    else {
      accumOffDiag4(buffer, ind0, val0, sc0, 0, r);
    }
  }

  // store supernode block
  v4_store(block[0], b0);
  v4_store(block[1], b1);
  if (ns > 2) v4_store(block[2], b2);
  if (ns > 3) v4_store(block[3], b3);
}


// accumulate supernode block and off-diagonal entries for 5 <= ns <= 8 rows
// outlined to avoid 32-byte stack realignment in mju_sqrMatTDSparseNumeric
static mjNOINLINE void sqrMatSuper8(mjtNum block[mjMAXSUPER][mjMAXSUPER],
                                    mjtNum* restrict buffer, const mjSqrMatInput* in,
                                    const mjtNum* const matT_s[mjMAXSUPER],
                                    const int* restrict colindT_r, int nnzT_r,
                                    int r, int ns, int any_off) {
  // alias unused rows to p0 for safe unconditional loads; masked out below
  const mjtNum* const p[mjMAXSUPER] = {
    matT_s[0],
    matT_s[1],
    matT_s[2],
    matT_s[3],
    matT_s[4],
    ns > 5 ? matT_s[5] : matT_s[0],
    ns > 6 ? matT_s[6] : matT_s[0],
    ns > 7 ? matT_s[7] : matT_s[0],
  };
  const mjtNum* restrict diag = in->diag;
  const mjtNum* restrict mat = in->mat;
  const int* restrict rowadr = in->rowadr;
  const int* restrict colind = in->colind;

  mjtNum4 vzero = v4_splat(0);
  mjtMask4 mask_hi = v4_cmplt(v4_set(4, 5, 6, 7), v4_splat((mjtNum)ns));

  // zero supernode lower triangle (only t <= s is read, so t >= 4 omits lo half)
  for (int t=0; t < 4; t++) {
    v4_store(block[t],   vzero);
    v4_store(block[t]+4, vzero);
  }
  for (int t=4; t < ns; t++) {
    v4_store(block[t]+4, vzero);
  }

  // fused 2-row k blocking for both supernode block and off-diagonal accumulation
  int i = 0;
  while (i < nnzT_r) {
    // find first active row k0
    int k0;
    mjtNum dk0;
    int i0 = nextActiveRow(&i, &k0, &dk0, colindT_r, diag, nnzT_r);
    if (i0 < 0) {
      break;
    }

    mjtNum4 sc0_lo, sc0_hi;
    loadScale8(&sc0_lo, &sc0_hi, p, i0, diag, dk0, mask_hi, vzero);

    // find second active row k1
    int k1;
    mjtNum dk1;
    int i1 = nextActiveRow(&i, &k1, &dk1, colindT_r, diag, nnzT_r);

    // paired row k1: accumulate block and lockstep off-diagonal columns
    if (i1 >= 0) {
      mjtNum4 sc1_lo, sc1_hi;
      loadScale8(&sc1_lo, &sc1_hi, p, i1, diag, dk1, mask_hi, vzero);

      // accumulate k0 and k1 into supernode lower triangle
      // scalar equivalent: block[t][s] = (block[t][s] + sc0[s]*p_t[i0]) + sc1[s]*p_t[i1]
      for (int t=0; t < 4; t++) {
        mjtNum4 v0t = v4_splat(matT_s[t][i0]);
        mjtNum4 v1t = v4_splat(matT_s[t][i1]);
        mjtNum4 rlo = v4_load(block[t]);
        mjtNum4 rhi = v4_load(block[t]+4);
        rlo = v4_add(rlo, v4_mul(sc0_lo, v0t));
        rhi = v4_add(rhi, v4_mul(sc0_hi, v0t));
        rlo = v4_add(rlo, v4_mul(sc1_lo, v1t));
        rhi = v4_add(rhi, v4_mul(sc1_hi, v1t));
        v4_store(block[t],   rlo);
        v4_store(block[t]+4, rhi);
      }
      for (int t=4; t < ns; t++) {
        mjtNum4 v0t = v4_splat(matT_s[t][i0]);
        mjtNum4 v1t = v4_splat(matT_s[t][i1]);
        mjtNum4 rhi = v4_load(block[t]+4);
        rhi = v4_add(rhi, v4_mul(sc0_hi, v0t));
        rhi = v4_add(rhi, v4_mul(sc1_hi, v1t));
        v4_store(block[t]+4, rhi);
      }

      // no off-diagonal columns left of r
      if (!any_off) {
        continue;
      }

      int adr0 = rowadr[k0];
      const int* restrict ind0 = colind + adr0;
      const mjtNum* restrict val0 = mat + adr0;
      int adr1 = rowadr[k1];
      const int* restrict ind1 = colind + adr1;
      const mjtNum* restrict val1 = mat + adr1;

      // accumulate k0 and k1 in lockstep while column indices match (k0 then k1)
      // scalar equivalent: buf[s] = (buf[s] + sc0[s]*val0[j]) + sc1[s]*val1[j]
      int j = 0;
      for (; ; j++) {
        int c0 = ind0[j];
        int c1 = ind1[j];
        if (c0 != c1 || c0 >= r) {
          break;
        }
        mjtNum* buf = buffer + c0*mjMAXSUPER;
        mjtNum4 v0 = v4_splat(val0[j]);
        mjtNum4 v1 = v4_splat(val1[j]);
        mjtNum4 blo = v4_load(buf);
        mjtNum4 bhi = v4_load(buf+4);
        blo = v4_add(blo, v4_mul(sc0_lo, v0));
        bhi = v4_add(bhi, v4_mul(sc0_hi, v0));
        blo = v4_add(blo, v4_mul(sc1_lo, v1));
        bhi = v4_add(bhi, v4_mul(sc1_hi, v1));
        v4_store(buf,   blo);
        v4_store(buf+4, bhi);
      }

      // finish remaining off-diagonal entries of k0, then k1
      accumOffDiag8(buffer, ind0, val0, sc0_lo, sc0_hi, j, r);
      accumOffDiag8(buffer, ind1, val1, sc1_lo, sc1_hi, j, r);
    }

    // single trailing row k0
    else {
      for (int t=0; t < 4; t++) {
        mjtNum4 v0t = v4_splat(matT_s[t][i0]);
        v4_store(block[t],   v4_add(v4_load(block[t]),   v4_mul(sc0_lo, v0t)));
        v4_store(block[t]+4, v4_add(v4_load(block[t]+4), v4_mul(sc0_hi, v0t)));
      }
      for (int t=4; t < ns; t++) {
        mjtNum4 v0t = v4_splat(matT_s[t][i0]);
        v4_store(block[t]+4, v4_add(v4_load(block[t]+4), v4_mul(sc0_hi, v0t)));
      }

      // no off-diagonal columns left of r
      if (!any_off) {
        continue;
      }

      int adr0 = rowadr[k0];
      accumOffDiag8(buffer, colind+adr0, mat+adr0, sc0_lo, sc0_hi, 0, r);
    }
  }
}


// numeric phase for sparse matrix squaring: compute values given pre-computed sparsity
//   if res_diagind is not NULL, also fill upper triangle
void mju_sqrMatTDSparseNumeric(
    mjtNum* restrict res, int nc,
    const int* res_rownnz, const int* res_rowadr, const int* res_colind, const int* res_diagind,
    const mjtNum* mat, const int* rownnz, const int* rowadr, const int* colind,
    const mjtNum* matT, const int* rownnzT, const int* rowadrT, const int* colindT,
    const int* rowsuperT, const mjtNum* diag, mjData* d) {
  if (nc <= 0) {
    return;
  }

  mj_markStack(d);

  // dense accumulator for off-diagonal columns c < r, zeroed lazily up to flat index buf_zeroed
  mjtNum* restrict buffer = mjSTACKALLOC(d, nc * mjMAXSUPER, mjtNum);
  int buf_zeroed = 0;
  mjSqrMatInput sqr_in = {mat, rowadr, colind, diag};

  // process result rows
  int ns;  // set in the loop
  for (int r = 0; r < nc; r += ns) {
    // determine supernode size
    ns = 1;
    if (rowsuperT) {
      ns = rowsuperT[r] + 1;
      if (ns > mjMAXSUPER) ns = mjMAXSUPER;
    }

    // if row (or supernode) is empty, zero out result rows and continue
    int nnzT_r = rownnzT[r];
    if (!nnzT_r) {
      for (int s = 0; s < ns; s++) {
        int row = r + s;
        int adr = res_rowadr[row];
        int nnz = res_diagind ? res_diagind[row] - adr + 1 : res_rownnz[row];
        if (nnz > 0) {
          mju_zero(res + adr, nnz);
        }
      }
      continue;
    }
    int adr_r = rowadrT[r];

    // single row
    if (ns == 1) {
      int res_adr = res_rowadr[r];
      int res_nnz = res_diagind ? res_diagind[r] - res_adr + 1 : res_rownnz[r];
      int off_nnz = res_nnz - 1;
      mjtNum diag_r = 0;

      // lazily zero buffer up to column r
      if (off_nnz > 0 && r > buf_zeroed) {
        mju_zero(buffer + buf_zeroed, r - buf_zeroed);
        buf_zeroed = r;
      }

      // accumulate: res[r, :] = sum over k in M'[r, :] of diag[k] * M'[r, k] * M[k, :]
      for (int i = 0; i < nnzT_r; i++) {
        int k = colindT[adr_r+i];
        mjtNum valT = matT[adr_r+i];
        mjtNum scale = diag ? diag[k] * valT : valT;
        if (scale == 0) continue;
        diag_r += scale * valT;

        // column r is in M[k, :] since k is in M'[r, :], acting as a sentinel for c >= r
        if (off_nnz > 0) {
          int adr_k = rowadr[k];
          const int* ind_k = colind + adr_k;
          const mjtNum* val_k = mat + adr_k;
          for (int j = 0; ; j++) {
            int c = ind_k[j];
            if (c >= r) break;
            buffer[c] += scale * val_k[j];
          }
        }
      }

      // scatter off-diagonal columns from dense buffer and write diagonal
      const int* res_ind = res_colind + res_adr;
      mjtNum* res_val = res + res_adr;
      for (int j = 0; j < off_nnz; j++) {
        int c = res_ind[j];
        res_val[j] = buffer[c];
        buffer[c] = 0;
      }
      res_val[off_nnz] = diag_r;
    }

    // supernode: ns > 1 rows share the same sparsity pattern in M'
    else {
      // row addresses and counts of columns left of the supernode (c < r)
      int res_adr_s[mjMAXSUPER];
      int off_nnz_s[mjMAXSUPER];
      int any_off = 0;
      const mjtNum* matT_s[mjMAXSUPER];
      for (int s = 0; s < ns; s++) {
        int row = r + s;
        int adr = res_rowadr[row];
        int nnz = res_diagind ? res_diagind[row] - adr + 1 : res_rownnz[row];
        res_adr_s[s] = adr;
        off_nnz_s[s] = nnz - (s + 1);
        any_off |= off_nnz_s[s];
        matT_s[s] = matT + rowadrT[row];
      }

      // lazily zero buffer for off-diagonal columns (c < r)
      if (any_off && r * mjMAXSUPER > buf_zeroed) {
        mju_zero(buffer + buf_zeroed, r * mjMAXSUPER - buf_zeroed);
        buf_zeroed = r * mjMAXSUPER;
      }

      // supernode block: block[t][s] = res[r+s, r+t] (transposed for SIMD)
      mjtNum block[mjMAXSUPER][mjMAXSUPER];

      // accumulate: res[r:r+ns-1, :] = sum over k in M'[r:r+ns-1, :] of
      //   diag[k] * M'[r:r+ns-1, k] * M[k, :]
      // specialize SIMD width 4 vs 8
      if (ns <= 4) {
        sqrMatSuper4(block, buffer, &sqr_in, matT_s, colindT+adr_r, nnzT_r, r, ns, any_off);
      } else {
        sqrMatSuper8(block, buffer, &sqr_in, matT_s, colindT+adr_r, nnzT_r, r, ns, any_off);
      }

      // write off-diagonal columns c < r and supernode lower triangle
      for (int s = 0; s < ns; s++) {
        const int* res_ind = res_colind + res_adr_s[s];
        mjtNum* res_val = res + res_adr_s[s];
        int off_s = off_nnz_s[s];

        // copy off-diagonal entries from buffer to result
        for (int j = 0; j < off_s; j++) {
          int c = res_ind[j];
          res_val[j] = buffer[c*mjMAXSUPER+s];
          buffer[c*mjMAXSUPER+s] = 0;
        }

        // copy supernode lower triangle entries from block to result
        for (int t = 0; t <= s; t++) {
          res_val[off_s+t] = block[t][s];
        }
      }
    }
  }

  // fill upper triangle: mirror values from lower triangle
  if (res_diagind) {
    // initialize write positions after diagonal
    int* upper_pos = mjSTACKALLOC(d, nc, int);
    for (int r = 0; r < nc; r++) {
      upper_pos[r] = res_diagind[r] + 1;
    }

    // for each (r, c) with c < r, write r to row c
    for (int r = 0; r < nc; r++) {
      int adr = res_rowadr[r];
      int lower_nnz = res_diagind[r] - adr + 1;
      for (int j = 0; j < lower_nnz; j++) {
        int c = res_colind[adr+j];
        if (c < r) {
          res[upper_pos[c]++] = res[adr+j];
        }
      }
    }
  }

  mj_freeStack(d);
}


// save diagonal indices of lower-triangular CSR matrix res and mirror entries into upper triangle
static void mirrorLowerToUpperSparse(mjtNum* res, int nc, int* res_rownnz,
                                     const int* res_rowadr, int* res_colind, int* diagind) {
  // save diagonal indices
  for (int i=0; i < nc; i++) {
    diagind[i] = res_rowadr[i] + res_rownnz[i] - 1;
  }

  // fill upper triangle
  for (int i=0; i < nc; i++) {
    int start = res_rowadr[i];
    int end = start + res_rownnz[i] - 1;
    for (int j=start; j < end; j++) {
      int adr = res_rowadr[res_colind[j]] + res_rownnz[res_colind[j]]++;
      res[adr] = res[j];
      res_colind[adr] = i;
    }
  }
}


// compute sparse M'*diag*M (diag=NULL: compute M'*M), res_rowadr must be precomputed
void mju_sqrMatTDSparse(mjtNum* res, const mjtNum* mat, const mjtNum* matT,
                        const mjtNum* diag, int nr, int nc,
                        int* res_rownnz, const int* res_rowadr, int* res_colind,
                        const int* rownnz, const int* rowadr,
                        const int* colind, const int* rowsuper,
                        const int* rownnzT, const int* rowadrT,
                        const int* colindT, const int* rowsuperT,
                        mjData* d, int* diagind) {
  mj_markStack(d);

  // reinterpret transposed matrices as compressed sparse column
  const mjtNum* mat_csc  = matT;
  const int* colnnz      = rownnzT;
  const int* coladr      = rowadrT;
  const int* rowind      = colindT;
  const int* colsuper    = rowsuperT;
  const mjtNum* matT_csc = mat;
  const int* colnnzT     = rownnz;
  const int* coladrT     = rowadr;
  const int* rowindT     = colind;
  // rowsuper is unused

  // marker[i] = 1 if row i is set in current column
  int* marker = mjSTACKALLOC(d, nc, int);
  mju_zeroInt(marker, nc);

  // dense buffer (considered column-major) containing up to mjMAXSUPER columns
  mjtNum* buffer = mjSTACKALLOC(d, nc*mjMAXSUPER, mjtNum);

  // dense index vector of the current column (unsorted)
  int* buffer_idx = mjSTACKALLOC(d, nc, int);

  // rowstart[i]: address of first row in column mat'[:, i] with index > current column
  int* rowstart = mjSTACKALLOC(d, nr, int);
  mju_zeroInt(rowstart, nr);

  // clear res_rownnz
  mju_zeroInt(res_rownnz, nc);

  // construct res[lower+diagonal], by column
  for (int c=0; c < nc; c++) {
    int buffer_nnz = 0;

    // prepare column c of mat
    int nnz = colnnz[c];
    int adr = coladr[c];
    const int* ind = rowind + adr;

    // val: array of ns > 0 column pointers with identical pattern to c
    const mjtNum* val[mjMAXSUPER];

    // first column is c
    int ns = 1;
    val[0] = mat_csc + adr;

    // add c's supernodes, if any
    int cs;
    if (colsuper && (cs = colsuper[c])) {
      ns += mjMIN(cs, mjMAXSUPER - 1);
      for (int s=1; s < ns; s++) {
        val[s] = mat_csc + coladr[c+s];
      }
    }

    // diagonal special-case: dense dot product of column c, with/out diag
    mjtNum diag_c[mjMAXSUPER];
    if (diag) {
      for (int s=0; s < ns; s++) {
        mjtNum ds = 0;
        for (int k=0; k < nnz; k++) {
          ds += (val[s][k] * val[s][k]) * diag[ind[k]];
        }
        diag_c[s] = ds;
      }
    } else {
      for (int s=0; s < ns; s++) {
        diag_c[s] = mju_dot(val[s], val[s], nnz);
      }
    }

    // in the strict lower triangle, compute
    // res[:, c] = mat' * mat[:, c] = sum_r(diag[r] * mat'[:, r] * mat[:, c])
    for (int i=0; i < nnz; i++) {
      // prepare column r of mat'
      int r = ind[i];
      int adrT = coladrT[r];
      int nnzT = colnnzT[r];
      const int* indT = rowindT + adrT;
      const mjtNum* valT = matT_csc + adrT;

      // get v[s] = diag[r] * mat[r, c + s] for s in [0, ns)
      mjtNum v[mjMAXSUPER];
      if (diag) {
        mjtNum diag_r = diag[r];
        for (int s=0; s < ns; s++) {
          v[s] = diag_r * val[s][i];
        }
      } else {
        for (int s=0; s < ns; s++) {
          v[s] = val[s][i];
        }
      }

      // gather to dense buffer columns:  buffer[:, s] += mat'[:, r] * v[s]
      for (int k=rowstart[r]; k < nnzT; k++) {
        int j = indT[k];

        // if j is not in the strict lower triangle, increment rowstart and continue
        if (j <= c) {
          rowstart[r]++;
          continue;
        }

        // first nonzero in row j: mark and set value
        if (!marker[j]) {
          // mark j and save it
          marker[j] = 1;
          buffer_idx[buffer_nnz++] = j;

          // set value
          mjtNum vk = valT[k];
          for (int s=0; s < ns; s++) {
            buffer[s*nc+j] = vk * v[s];
          }
        }

        // otherwise existing nonzero in row j: add to value
        else {
          mjtNum vk = valT[k];
          for (int s=0; s < ns; s++) {
            buffer[s*nc+j] += vk * v[s];
          }
        }
      }
    }

    // scatter to res from dense buffer:  res[:, c + s] = buffer[:, s] for s in [0, ns)

    // write values under diagonal
    for (int i=0; i < buffer_nnz; i++) {
      int j = buffer_idx[i];
      marker[j] = 0;
      int adr_j = res_rowadr[j] + res_rownnz[j];

      // truncate row to strict lower triangle
      int lower = j - c;
      int nm = mjMIN(ns, lower);

      // increment nonzeros
      res_rownnz[j] += nm;

      // write value
      for (int s=0; s < nm; s++) {
        res[adr_j+s] = buffer[s*nc+j];
      }

      // write index
      for (int s=0; s < nm; s++) {
        res_colind[adr_j+s] = c + s;
      }
    }

    // write diagonal value
    for (int s=0; s < ns; s++) {
      int adr_s = res_rowadr[c+s] + res_rownnz[c+s]++;
      res_colind[adr_s] = c + s;
      res[adr_s] = diag_c[s];
    }

    // supernode: skip ahead if ns > 1
    c += ns - 1;
  }

  // upper triangle requested: save diagonal indices and fill
  if (diagind) {
    mirrorLowerToUpperSparse(res, nc, res_rownnz, res_rowadr, res_colind, diagind);
  }

  mj_freeStack(d);
}

#undef mjMAXSUPER



// legacy row-based implementation (reference)
void mju_sqrMatTDSparse_row(mjtNum* res, const mjtNum* mat, const mjtNum* matT,
                            const mjtNum* diag, int nr, int nc,
                            int* res_rownnz, const int* res_rowadr, int* res_colind,
                            const int* rownnz, const int* rowadr,
                            const int* colind, const int* rowsuper,
                            const int* rownnzT, const int* rowadrT,
                            const int* colindT, const int* rowsuperT,
                            mjData* d, int* diagind) {
  // allocate space for accumulation buffer and matT
  mj_markStack(d);

  // a dense row buffer that stores the current row in the resulting matrix
  mjtNum* buffer = mjSTACKALLOC(d, nc, mjtNum);

  // these mark the currently set columns in the dense row buffer,
  // used for when creating the resulting sparse row
  int* markers = mjSTACKALLOC(d, nc, int);

  for (int i=0; i < nc; i++) {
    int rowadr_i = res_rowadr[i];
    int* cols = res_colind + rowadr_i;

    res_rownnz[i] = 0;
    buffer[i] = 0;
    markers[i] = 0;

    // if rowsuper, use the previous row sparsity structure
    if (rowsuperT && i > 0 && rowsuperT[i-1]) {
      res_rownnz[i] = res_rownnz[i-1];
      mju_copyInt(cols, res_colind+res_rowadr[i-1], res_rownnz[i]);
    }

    // iterate through each row of M'
    int adrT = rowadrT[i];
    int end_r = adrT + rownnzT[i];
    for (int r = adrT; r < end_r; r++) {
      int t = colindT[r];
      int adr = rowadr[t];
      int end_c = adr + rownnz[t];
      for (int c=adr; c < end_c; c++) {
        int cc = colind[c];

        // ignore upper triangle
        if (cc > i) {
          break;
        }

        // add value to buffer
        if (diag) {
          buffer[cc] += matT[r] * diag[t] * mat[c];
        } else {
          buffer[cc] += matT[r] * mat[c];
        }

        // only need to insert nnz if not marked
        if (!markers[cc]) {
          markers[cc] = 1;

          // since i is the rightmost column, it can be inserted at the end
          if (cc == i) {
            cols[res_rownnz[i]++] = cc;
            continue;
          }

          // insert col in order via binary search
          int l = 0, h = res_rownnz[i];
          while (l < h) {
            int m = (l + h) >> 1;
            if (cols[m] < cc) {
              l = m + 1;
            } else {
              h = m;
            }
          }

          // cc is the rightmost column so far, it can be inserted at the end
          if (l == res_rownnz[i]) {
            cols[l] = cc;
            res_rownnz[i]++;
            continue;
          }

          // move the cols to the right
          h = res_rownnz[i];
          while (l < h) {
            cols[h] = cols[h-1];
            h--;
          }

          // insert
          cols[l] = cc;
          res_rownnz[i]++;
        }
      }
    }

    end_r = res_rownnz[i];

    // rowsuperT: reuse sparsity, copy into res
    if (rowsuperT && rowsuperT[i]) {
      for (int r=0; r < end_r; r++) {
        int c = cols[r];
        res[rowadr_i+r] = buffer[c];
        buffer[c] = 0;
      }
    }

    // clear out buffers, sparsity cannot be reused
    else {
      for (int r=0; r < end_r; r++) {
        int c = cols[r];
        int adr = rowadr_i + r;
        res[adr] = buffer[c];
        res_colind[adr] = c;
        buffer[c] = 0;
        markers[c] = 0;
      }
    }
  }


  // diagonal indices requested: fill upper triangle
  if (diagind) {
    mirrorLowerToUpperSparse(res, nc, res_rownnz, res_rowadr, res_colind, diagind);
  }

  mj_freeStack(d);
}


// extract a single block of a dense matrix
//   res         output matrix
//   mat         input matrix
//   nc_mat      number of columns in mat
//   nc_res      number of columns in res
//   nr          number of rows in res
//   perm_r      reverse permutation of rows (res -> mat)
//   perm_c      reverse permutation of columns (res -> mat)
void mju_block(mjtNum* restrict res, const mjtNum* restrict mat,
               int nc_mat, int nc_res, int nr,
               const int* restrict perm_r, const int* restrict perm_c) {
  for (int r = 0; r < nr; r++) {
    mjtNum* res_r = res + r * nc_res;
    const mjtNum* mat_r = mat + perm_r[r] * nc_mat;
    mju_gather(res_r, mat_r, perm_c, nc_res);
  }
}


// block-diagonalize a dense matrix
//   res         target matrix
//   mat         source full matrix
//   nc_mat      number of columns in source matrix
//   nc_res      number of columns in the block-diagonal target matrix
//   nb          number of blocks
//   perm_r      reverse permutation of rows (res -> mat)
//   perm_c      reverse permutation of columns (res -> mat)
//   block_nr    number of rows in each block
//   block_nc    number of columns in each block
//   block_r     first row of each block
//   block_c     first column of each block
void mju_blockDiag(mjtNum* restrict res, const mjtNum* restrict mat,
                   int nc_mat, int nc_res, int nb,
                   const int* restrict perm_r, const int* restrict perm_c,
                   const int* restrict block_nr, const int* restrict block_nc,
                   const int* restrict block_r, const int* restrict block_c) {
  for (int b = 0; b < nb; b++) {
    int adr = nc_res * block_r[b];
    mju_block(res + adr, mat, nc_mat, block_nc[b], block_nr[b],
              perm_r + block_r[b], perm_c + block_c[b]);
  }
}


// sort sparse row (colind, val) of length nnz ascending by colind
void mju_sortSparseRow(int nnz, int* restrict colind, mjtNum* restrict val) {
  int gap0 = nnz > 24 ? (nnz >> 1) : 1;
  for (int gap=gap0; gap > 0; gap >>= 1) {
    for (int a=gap; a < nnz; a++) {
      int c = colind[a];
      mjtNum v = val[a];
      int b = a - gap;
      while (b >= 0 && colind[b] > c) {
        colind[b+gap] = colind[b];
        val[b+gap] = val[b];
        b -= gap;
      }
      colind[b+gap] = c;
      val[b+gap] = v;
    }
  }
}


// permute lower-triangular + diagonal CSR matrix into sorted lower-triangular + diagonal CSR
void mju_permuteLowerCSR(int nv, const int* restrict perm,
                         int* restrict dst_rownnz, int* restrict dst_rowadr,
                         int* restrict dst_colind, mjtNum* restrict dst_val,
                         const int* restrict src_rownnz, const int* restrict src_rowadr,
                         const int* restrict src_colind, const mjtNum* restrict src_val) {
  mju_zeroInt(dst_rownnz, nv);
  for (int r=0; r < nv; r++) {
    int pr = perm[r];
    int end = src_rowadr[r] + src_rownnz[r];
    for (int j=src_rowadr[r]; j < end; j++) {
      int pc = perm[src_colind[j]];
      dst_rownnz[pr >= pc ? pr : pc]++;
    }
  }
  int adr = 0;
  for (int r=0; r < nv; r++) {
    dst_rowadr[r] = adr;
    adr += dst_rownnz[r];
    dst_rownnz[r] = 0;
  }
  for (int r=0; r < nv; r++) {
    int pr = perm[r];
    int end = src_rowadr[r] + src_rownnz[r];
    for (int j=src_rowadr[r]; j < end; j++) {
      int pc = perm[src_colind[j]];
      int row = pr >= pc ? pr : pc;
      int col = pr >= pc ? pc : pr;
      int w = dst_rowadr[row] + dst_rownnz[row]++;
      dst_colind[w] = col;
      dst_val[w] = src_val[j];
    }
  }
  for (int r=0; r < nv; r++) {
    mju_sortSparseRow(dst_rownnz[r], dst_colind+dst_rowadr[r], dst_val+dst_rowadr[r]);
  }
}


// insert vertex v with degree dg at the head of its degree bucket and update mindeg
static inline void bucketInsert(int v, int dg, int* deg, int* head, int* prev, int* next,
                                int* mindeg) {
  deg[v] = dg;
  int h = head[dg];
  prev[v] = -1;
  next[v] = h;
  if (h >= 0) {
    prev[h] = v;
  }
  head[dg] = v;
  if (dg < *mindeg) {
    *mindeg = dg;
  }
}


// degree-bucketed greedy minimum-degree ordering on undirected bitset graph adj (nb x words,
// modified in-place); writes reverse-Cholesky block permutation bperm[v] in [0, nb).
// If bsz is non-NULL, accumulates block-supernode Cholesky nL and flops, and aborts early
// (returns 0) if 5 * (*flops_out) >= 4 * max_flops.
// Scratch: deg_scratch has length 5*nb + words, nz_bits has length words.
int mju_minDegree(int* restrict bperm, uint64_t* restrict adj, int nb,
                  const int* restrict bsz, size_t* nL_out, mjtSize* flops_out, mjtSize max_flops,
                  int* restrict deg_scratch, uint64_t* restrict nz_bits) {
  int words = (nb + 63) / 64;
  int* deg  = deg_scratch;
  int* head = deg + nb;
  int* next = head + nb;
  int* prev = next + nb;
  int* nbr  = prev + nb;
  int* nz_w = nbr + nb;

  mju_fillInt(head, -1, nb);

  // initialize degrees and insert into degree buckets in descending k
  // so bucket heads start ascending
  int mindeg = nb;
  for (int k=nb-1; k >= 0; k--) {
    uint64_t* ak = adj + (size_t)k*words;
    ak[k>>6] &= ~(1ULL << (k & 63));
    int dg = 0;
    for (int w=0; w < words; w++) {
      dg += mju_popcount64(ak[w]);
    }
    bucketInsert(k, dg, deg, head, prev, next, &mindeg);
  }

  size_t nL = 0;
  mjtSize flops = 0;
  for (int step=0; step < nb; step++) {
    while (head[mindeg] < 0) {
      mindeg++;
    }
    int v = head[mindeg];
    int nxt = next[v];
    head[mindeg] = nxt;
    if (nxt >= 0) {
      prev[nxt] = -1;
    }
    deg[v] = -1;

    // extract alive neighbors of v and accumulate block-supernode Cholesky flops if requested
    const uint64_t* av = adj + (size_t)v*words;
    int nw = 0, nnbr = 0, w_off = 0;
    for (int w=0; w < words; w++) {
      uint64_t bits = av[w];
      if (bits) {
        nz_w[nw] = w;
        nz_bits[nw++] = bits;
        while (bits) {
          int u = (w << 6) + mju_ctz64(bits);
          bits &= bits - 1;
          nbr[nnbr++] = u;
          if (bsz) {
            w_off += bsz[u];
          }
        }
      }
    }
    if (bsz) {
      int sv = bsz[v];
      for (int a=1; a <= sv; a++) {
        mjtSize lnnz = w_off + a;
        nL += (size_t)lnnz;
        flops += lnnz * lnnz;
      }
      if (max_flops && 5 * flops >= 4 * max_flops) {
        if (nL_out) *nL_out = nL;
        if (flops_out) *flops_out = flops;
        return 0;
      }
    }

    bperm[v] = nb - 1 - step;

    // remove v from neighbors' adjacency rows and add fill clique among v's neighbors
    int vw = v >> 6;
    uint64_t vmask = ~(1ULL << (v & 63));
    for (int idx=0; idx < nnbr; idx++) {
      int u = nbr[idx];
      int old_dg = deg[u];
      int p = prev[u], n = next[u];
      if (p >= 0) {
        next[p] = n;
      } else {
        head[old_dg] = n;
      }
      if (n >= 0) {
        prev[n] = p;
      }

      uint64_t* au = adj + (size_t)u*words;
      au[vw] &= vmask;
      int dg = old_dg - 1;
      int uw = u >> 6;
      uint64_t ubit = 1ULL << (u & 63);
      for (int i=0; i < nw; i++) {
        int w = nz_w[i];
        uint64_t add = nz_bits[i] & ~au[w];
        if (w == uw) {
          add &= ~ubit;
        }
        if (add) {
          au[w] |= add;
          dg += mju_popcount64(add);
        }
      }

      bucketInsert(u, dg, deg, head, prev, next, &mindeg);
    }
  }

  if (nL_out) *nL_out = nL;
  if (flops_out) *flops_out = flops;
  return 1;
}


// build gather indices mapping src to res, assumes pattern(res) \subseteq pattern(src)
void mju_sparseMap(int* map, int nr,
                   const int* res_rowadr, const int* res_rownnz, const int* res_colind,
                   const int* src_rowadr, const int* src_rownnz, const int* src_colind) {
  for (int i = 0; i < nr; i++) {
    int res_cursor = res_rowadr[i];
    int res_end    = res_cursor + res_rownnz[i];
    int src_cursor = src_rowadr[i];
    int src_end    = src_cursor + src_rownnz[i];

    while (res_cursor < res_end) {
      int res_col = res_colind[res_cursor];
      while (src_cursor < src_end && src_colind[src_cursor] < res_col) {
        src_cursor++;
      }

      // found match, set index and advance cursors
      map[res_cursor++] = src_cursor++;
    }
  }
}


// build masked-gather map to copy a lower-triangular src into symmetric res
//  `cursor` is a preallocated buffer of size `nr`
void mju_lower2SymMap(int* map, int nr,
                      const int* res_rowadr, const int* res_rownnz, const int* res_colind,
                      const int* src_rowadr, const int* src_rownnz, const int* src_colind,
                      int* cursor) {
  if (!nr) return;

  // default all map entries to "no source"
  int nnz = res_rowadr[nr-1] + res_rownnz[nr-1];
  mju_fillInt(map, -1, nnz);

  // initialize per-row cursor
  for (int i = 0; i < nr; i++) {
    cursor[i] = res_rowadr[i];
  }

  // sweep src rows; for each lower (i,j) set res(i,j) and res(j,i)
  for (int i = 0; i < nr; i++) {
    int src_start = src_rowadr[i];
    int src_end   = src_start + src_rownnz[i];

    // sweep src row
    for (int k = src_start; k < src_end; k++) {
      int j = src_colind[k];
      if (j > i) break;  // use only lower triangle of src

      // --- lower triangle: res(i, j)
      int res_start = res_rowadr[i];
      int res_end   = res_start + res_rownnz[i];
      int c         = cursor[i];

      // increment c until there is a match
      while (c < res_end && res_colind[c] < j) c++;

      // found match, set index, advance and save cursor
      if (c < res_end && res_colind[c] == j) {
        map[c] = k;
        c++;
      }
      cursor[i] = c;


      // --- upper mirror: res(j, i)
      if (j != i) {
        res_start = res_rowadr[j];
        res_end   = res_start + res_rownnz[j];
        c         = cursor[j];

        // increment c until there is a match
        while (c < res_end && res_colind[c] < i) c++;

        // found match, set index and advance and save cursor
        if (c < res_end && res_colind[c] == i) {
          map[c] = k;
          c++;
        }
        cursor[j] = c;
      }
    }
  }
}
