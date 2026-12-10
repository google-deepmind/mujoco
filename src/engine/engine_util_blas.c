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

#include "engine/engine_util_blas.h"

#include <stdint.h>
#include <string.h>

#include <mujoco/mjtype.h>
#include "engine/engine_crossplatform.h"
#include "engine/engine_simd.h"



//------------------------------ 3D vector and matrix-vector operations ----------------------------

// res = 0
void mju_zero3(mjtNum res[3]) {
  res[0] = 0;
  res[1] = 0;
  res[2] = 0;
}


// vec1 == vec2
int mju_equal3(const mjtNum vec1[3], const mjtNum vec2[3]) {
  return mju_abs(vec1[0] - vec2[0]) < mjMINVAL &&
         mju_abs(vec1[1] - vec2[1]) < mjMINVAL &&
         mju_abs(vec1[2] - vec2[2]) < mjMINVAL;
}


// res = vec
void mju_copy3(mjtNum res[3], const mjtNum vec[3]) {
  mjtNum v0 = vec[0], v1 = vec[1], v2 = vec[2];
  res[0] = v0;
  res[1] = v1;
  res[2] = v2;
}


// res = mat
void mju_copy9(mjtNum res[9], const mjtNum mat[9]) {
  mjtNum m0 = mat[0], m1 = mat[1], m2 = mat[2];
  mjtNum m3 = mat[3], m4 = mat[4], m5 = mat[5];
  mjtNum m6 = mat[6], m7 = mat[7], m8 = mat[8];
  res[0] = m0;  res[1] = m1;  res[2] = m2;
  res[3] = m3;  res[4] = m4;  res[5] = m5;
  res[6] = m6;  res[7] = m7;  res[8] = m8;
}


// res = vec*scl
void mju_scl3(mjtNum res[3], const mjtNum vec[3], mjtNum scl) {
  mjtNum r0 = vec[0] * scl;
  mjtNum r1 = vec[1] * scl;
  mjtNum r2 = vec[2] * scl;
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// res = vec1 + vec2
void mju_add3(mjtNum res[3], const mjtNum vec1[3], const mjtNum vec2[3]) {
  mjtNum r0 = vec1[0] + vec2[0];
  mjtNum r1 = vec1[1] + vec2[1];
  mjtNum r2 = vec1[2] + vec2[2];
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// res = vec1 - vec2
void mju_sub3(mjtNum res[3], const mjtNum vec1[3], const mjtNum vec2[3]) {
  mjtNum r0 = vec1[0] - vec2[0];
  mjtNum r1 = vec1[1] - vec2[1];
  mjtNum r2 = vec1[2] - vec2[2];
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// res += vec
void mju_addTo3(mjtNum res[3], const mjtNum vec[3]) {
  mjtNum r0 = res[0] + vec[0];
  mjtNum r1 = res[1] + vec[1];
  mjtNum r2 = res[2] + vec[2];
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// res -= vec
void mju_subFrom3(mjtNum res[3], const mjtNum vec[3]) {
  mjtNum r0 = res[0] - vec[0];
  mjtNum r1 = res[1] - vec[1];
  mjtNum r2 = res[2] - vec[2];
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// res += vec*scl
void mju_addToScl3(mjtNum res[3], const mjtNum vec[3], mjtNum scl) {
  mjtNum r0 = res[0] + vec[0] * scl;
  mjtNum r1 = res[1] + vec[1] * scl;
  mjtNum r2 = res[2] + vec[2] * scl;
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// res = vec1 + vec2*scl
void mju_addScl3(mjtNum res[3], const mjtNum vec1[3], const mjtNum vec2[3], mjtNum scl) {
  mjtNum r0 = vec1[0] + scl*vec2[0];
  mjtNum r1 = vec1[1] + scl*vec2[1];
  mjtNum r2 = vec1[2] + scl*vec2[2];
  res[0] = r0;
  res[1] = r1;
  res[2] = r2;
}


// normalize vector, return length before normalization
mjtNum mju_normalize3(mjtNum vec[3]) {
  mjtNum norm = mju_sqrt(vec[0]*vec[0] + vec[1]*vec[1] + vec[2]*vec[2]);

  if (norm < mjMINVAL) {
    vec[0] = 1;
    vec[1] = 0;
    vec[2] = 0;
  } else {
    mjtNum normInv = 1/norm;
    vec[0] *= normInv;
    vec[1] *= normInv;
    vec[2] *= normInv;
  }

  return norm;
}


// compute vector length (without normalizing)
mjtNum mju_norm3(const mjtNum vec[3]) {
  return mju_sqrt(vec[0]*vec[0] + vec[1]*vec[1] + vec[2]*vec[2]);
}


// vector dot-product
mjtNum mju_dot3(const mjtNum vec1[3], const mjtNum vec2[3]) {
  return vec1[0]*vec2[0] + vec1[1]*vec2[1] + vec1[2]*vec2[2];
}


// Cartesian distance between 3D vectors
mjtNum mju_dist3(const mjtNum pos1[3], const mjtNum pos2[3]) {
  mjtNum dif[3] = {pos1[0]-pos2[0], pos1[1]-pos2[1], pos1[2]-pos2[2]};
  return mju_sqrt(dif[0]*dif[0] + dif[1]*dif[1] + dif[2]*dif[2]);
}


// multiply 3-by-3 matrix by vector
void mju_mulMatVec3(mjtNum res[3], const mjtNum mat[9], const mjtNum vec[3]) {
  mjtNum tmp[3] = {
    mat[0]*vec[0] + mat[1]*vec[1] + mat[2]*vec[2],
    mat[3]*vec[0] + mat[4]*vec[1] + mat[5]*vec[2],
    mat[6]*vec[0] + mat[7]*vec[1] + mat[8]*vec[2]
  };
  res[0] = tmp[0];
  res[1] = tmp[1];
  res[2] = tmp[2];
}


// multiply transposed 3-by-3 matrix by vector
void mju_mulMatTVec3(mjtNum res[3], const mjtNum mat[9], const mjtNum vec[3]) {
  mjtNum tmp[3] = {
    mat[0]*vec[0] + mat[3]*vec[1] + mat[6]*vec[2],
    mat[1]*vec[0] + mat[4]*vec[1] + mat[7]*vec[2],
    mat[2]*vec[0] + mat[5]*vec[1] + mat[8]*vec[2]
  };
  res[0] = tmp[0];
  res[1] = tmp[1];
  res[2] = tmp[2];
}


// multiply 3x3 matrices
void mju_mulMatMat3(mjtNum res[9], const mjtNum mat1[9], const mjtNum mat2[9]) {
  res[0] = mat1[0]*mat2[0] + mat1[1]*mat2[3] + mat1[2]*mat2[6];
  res[1] = mat1[0]*mat2[1] + mat1[1]*mat2[4] + mat1[2]*mat2[7];
  res[2] = mat1[0]*mat2[2] + mat1[1]*mat2[5] + mat1[2]*mat2[8];
  res[3] = mat1[3]*mat2[0] + mat1[4]*mat2[3] + mat1[5]*mat2[6];
  res[4] = mat1[3]*mat2[1] + mat1[4]*mat2[4] + mat1[5]*mat2[7];
  res[5] = mat1[3]*mat2[2] + mat1[4]*mat2[5] + mat1[5]*mat2[8];
  res[6] = mat1[6]*mat2[0] + mat1[7]*mat2[3] + mat1[8]*mat2[6];
  res[7] = mat1[6]*mat2[1] + mat1[7]*mat2[4] + mat1[8]*mat2[7];
  res[8] = mat1[6]*mat2[2] + mat1[7]*mat2[5] + mat1[8]*mat2[8];
}


// multiply 3x3 matrices, first argument transposed
void mju_mulMatTMat3(mjtNum res[9], const mjtNum mat1[9], const mjtNum mat2[9]) {
  res[0] = mat1[0]*mat2[0] + mat1[3]*mat2[3] + mat1[6]*mat2[6];
  res[1] = mat1[0]*mat2[1] + mat1[3]*mat2[4] + mat1[6]*mat2[7];
  res[2] = mat1[0]*mat2[2] + mat1[3]*mat2[5] + mat1[6]*mat2[8];
  res[3] = mat1[1]*mat2[0] + mat1[4]*mat2[3] + mat1[7]*mat2[6];
  res[4] = mat1[1]*mat2[1] + mat1[4]*mat2[4] + mat1[7]*mat2[7];
  res[5] = mat1[1]*mat2[2] + mat1[4]*mat2[5] + mat1[7]*mat2[8];
  res[6] = mat1[2]*mat2[0] + mat1[5]*mat2[3] + mat1[8]*mat2[6];
  res[7] = mat1[2]*mat2[1] + mat1[5]*mat2[4] + mat1[8]*mat2[7];
  res[8] = mat1[2]*mat2[2] + mat1[5]*mat2[5] + mat1[8]*mat2[8];
}


// multiply 3x3 matrices, second argument transposed
void mju_mulMatMatT3(mjtNum res[9], const mjtNum mat1[9], const mjtNum mat2[9]) {
  res[0] = mat1[0]*mat2[0] + mat1[1]*mat2[1] + mat1[2]*mat2[2];
  res[1] = mat1[0]*mat2[3] + mat1[1]*mat2[4] + mat1[2]*mat2[5];
  res[2] = mat1[0]*mat2[6] + mat1[1]*mat2[7] + mat1[2]*mat2[8];
  res[3] = mat1[3]*mat2[0] + mat1[4]*mat2[1] + mat1[5]*mat2[2];
  res[4] = mat1[3]*mat2[3] + mat1[4]*mat2[4] + mat1[5]*mat2[5];
  res[5] = mat1[3]*mat2[6] + mat1[4]*mat2[7] + mat1[5]*mat2[8];
  res[6] = mat1[6]*mat2[0] + mat1[7]*mat2[1] + mat1[8]*mat2[2];
  res[7] = mat1[6]*mat2[3] + mat1[7]*mat2[4] + mat1[8]*mat2[5];
  res[8] = mat1[6]*mat2[6] + mat1[7]*mat2[7] + mat1[8]*mat2[8];
}


//------------------------------ 4D vector and matrix-vector operations ----------------------------

// res = 0
void mju_zero4(mjtNum res[4]) {
  res[0] = 0;
  res[1] = 0;
  res[2] = 0;
  res[3] = 0;
}


// res = (1,0,0,0)
void mju_unit4(mjtNum res[4]) {
  res[0] = 1;
  res[1] = 0;
  res[2] = 0;
  res[3] = 0;
}


// res = vec
void mju_copy4(mjtNum res[4], const mjtNum data[4]) {
  v4_store(res, v4_load(data));
}


// normalize vector, return length before normalization
mjtNum mju_normalize4(mjtNum vec[4]) {
  mjtNum v0 = vec[0];
  mjtNum v1 = vec[1];
  mjtNum v2 = vec[2];
  mjtNum v3 = vec[3];
  mjtNum norm2 = (v0*v0 + v1*v1) + (v2*v2 + v3*v3);

  // fast path: already within mjMINVAL of unit norm (sqrt is DCE'd when return value unused)
  if (mju_abs(norm2 - 1) <= (mjtNum)1.5 * mjMINVAL) {
    return mju_sqrt(norm2);
  }
  mjtNum norm = mju_sqrt(norm2);

  if (norm < mjMINVAL) {
    v4_store(vec, v4_set(1, 0, 0, 0));
  } else if (mju_abs(norm - 1) > mjMINVAL) {
    v4_store(vec, v4_mul(v4_set(v0, v1, v2, v3), v4_splat(1 / norm)));
  }

  return norm;
}


//------------------------------ vector operations -------------------------------------------------

// res = 0
void mju_zero(mjtNum* res, int n) {
  memset(res, 0, n*sizeof(mjtNum));
}


// res = 0, at given indices
void mju_zeroInd(mjtNum* res, int n, const int* ind) {
  for (int i = 0; i < n; i++) {
    res[ind[i]] = 0;
  }
}


// res = val
void mju_fill(mjtNum* res, mjtNum val, int n) {
  for (int i=0; i < n; i++) {
    res[i] = val;
  }
}


// res = vec
void mju_copy(mjtNum* res, const mjtNum* vec, int n) {
  memcpy(res, vec, n*sizeof(mjtNum));
}


// res = vec, at given indices
void mju_copyInd(mjtNum* res, const mjtNum* vec, const int* ind, int n) {
  for (int i = 0; i < n; i++) {
    res[ind[i]] = vec[ind[i]];
  }
}


// sum(vec)
mjtNum mju_sum(const mjtNum* vec, int n) {
  int i = 0;
  int n_4 = n - 4;
  mjtNum res0 = 0;
  mjtNum res1 = 0;
  mjtNum res2 = 0;
  mjtNum res3 = 0;

  for (; i <= n_4; i+=4) {
    res0 += vec[i+0];
    res1 += vec[i+1];
    res2 += vec[i+2];
    res3 += vec[i+3];
  }
  mjtNum res = (res0 + res2) + (res1 + res3);

  // process remaining
  for (; i < n; i++) {
    res += vec[i];
  }

  return res;
}


// sum(abs(vec))
mjtNum mju_L1(const mjtNum* vec, int n) {
  int i = 0;
  int n_4 = n - 4;
  mjtNum res0 = 0;
  mjtNum res1 = 0;
  mjtNum res2 = 0;
  mjtNum res3 = 0;

  for (; i <= n_4; i+=4) {
    res0 += mju_abs(vec[i+0]);
    res1 += mju_abs(vec[i+1]);
    res2 += mju_abs(vec[i+2]);
    res3 += mju_abs(vec[i+3]);
  }
  mjtNum res = (res0 + res2) + (res1 + res3);

  // process remaining
  for (; i < n; i++) {
    res += mju_abs(vec[i]);
  }

  return res;
}


// res = vec*scl
void mju_scl(mjtNum* res, const mjtNum* vec, mjtNum scl, int n) {
  int i = 0;
  if (n >= 4) {
    mjtNum4 s = v4_splat(scl);
    for (; i <= n - 4; i += 4) {
      v4_store(res + i, v4_mul(v4_load(vec + i), s));
    }
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] = vec[i+0]*scl;
    res[i+1] = vec[i+1]*scl;
    res[i+2] = vec[i+2]*scl;
  } else if (n_i == 2) {
    res[i+0] = vec[i+0]*scl;
    res[i+1] = vec[i+1]*scl;
  } else if (n_i == 1) {
    res[i] = vec[i]*scl;
  }
}


// res = vec1 + vec2
void mju_add(mjtNum* res, const mjtNum* vec1, const mjtNum* vec2, int n) {
  int i = 0;
  for (; i <= n - 4; i += 4) {
    v4_store(res + i, v4_add(v4_load(vec1 + i), v4_load(vec2 + i)));
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] = vec1[i+0] + vec2[i+0];
    res[i+1] = vec1[i+1] + vec2[i+1];
    res[i+2] = vec1[i+2] + vec2[i+2];
  } else if (n_i == 2) {
    res[i+0] = vec1[i+0] + vec2[i+0];
    res[i+1] = vec1[i+1] + vec2[i+1];
  } else if (n_i == 1) {
    res[i] = vec1[i] + vec2[i];
  }
}


// res = vec1 + vec2, at selected indices
void mju_addInd(mjtNum* res, const mjtNum* vec1, const mjtNum* vec2, const int* ind, int n) {
  for (int i = 0; i < n; i++) {
    int j = ind[i];
    res[j] = vec1[j] + vec2[j];
  }
}


// res = vec1 - vec2
void mju_sub(mjtNum* res, const mjtNum* vec1, const mjtNum* vec2, int n) {
  int i = 0;
  for (; i <= n - 4; i += 4) {
    v4_store(res + i, v4_sub(v4_load(vec1 + i), v4_load(vec2 + i)));
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] = vec1[i+0] - vec2[i+0];
    res[i+1] = vec1[i+1] - vec2[i+1];
    res[i+2] = vec1[i+2] - vec2[i+2];
  } else if (n_i == 2) {
    res[i+0] = vec1[i+0] - vec2[i+0];
    res[i+1] = vec1[i+1] - vec2[i+1];
  } else if (n_i == 1) {
    res[i] = vec1[i] - vec2[i];
  }
}


// res = vec1 - vec2, at selected indices
void mju_subInd(mjtNum* res, const mjtNum* vec1, const mjtNum* vec2, const int* ind, int n) {
  for (int i = 0; i < n; i++) {
    int j = ind[i];
    res[j] = vec1[j] - vec2[j];
  }
}


// res += vec
void mju_addTo(mjtNum* res, const mjtNum* vec, int n) {
  int i = 0;
  for (; i <= n - 4; i += 4) {
    v4_store(res + i, v4_add(v4_load(res + i), v4_load(vec + i)));
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] += vec[i+0];
    res[i+1] += vec[i+1];
    res[i+2] += vec[i+2];
  } else if (n_i == 2) {
    res[i+0] += vec[i+0];
    res[i+1] += vec[i+1];
  } else if (n_i == 1) {
    res[i] += vec[i];
  }
}


// res += vec, at selected indices
void mju_addToInd(mjtNum* res, const mjtNum* vec, const int* ind, int n) {
  for (int i = 0; i < n; i++) {
    int j = ind[i];
    res[j] += vec[j];
  }
}


// res -= vec
void mju_subFrom(mjtNum* res, const mjtNum* vec, int n) {
  int i = 0;
  for (; i <= n - 4; i += 4) {
    v4_store(res + i, v4_sub(v4_load(res + i), v4_load(vec + i)));
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] -= vec[i+0];
    res[i+1] -= vec[i+1];
    res[i+2] -= vec[i+2];
  } else if (n_i == 2) {
    res[i+0] -= vec[i+0];
    res[i+1] -= vec[i+1];
  } else if (n_i == 1) {
    res[i] -= vec[i];
  }
}


// res += vec*scl
void mju_addToScl(mjtNum* res, const mjtNum* vec, mjtNum scl, int n) {
  int i = 0;
  if (n >= 4) {
    mjtNum4 s = v4_splat(scl);
    for (; i <= n - 4; i += 4) {
      v4_store(res + i, v4_add(v4_load(res + i), v4_mul(v4_load(vec + i), s)));
    }
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] += vec[i+0]*scl;
    res[i+1] += vec[i+1]*scl;
    res[i+2] += vec[i+2]*scl;
  } else if (n_i == 2) {
    res[i+0] += vec[i+0]*scl;
    res[i+1] += vec[i+1]*scl;
  } else if (n_i == 1) {
    res[i] += vec[i]*scl;
  }
}



// res += vec*scl, at given indices
void mju_addToSclInd(mjtNum* res, const mjtNum* vec, const int* ind, mjtNum scl, int n) {
  for (int i=0; i < n; i++) {
    int k = ind[i];
    res[k] += vec[k]*scl;
  }
}


// res = vec1 + vec2*scl
void mju_addScl(mjtNum* res, const mjtNum* vec1, const mjtNum* vec2, mjtNum scl, int n) {
  int i = 0;
  if (n >= 4) {
    mjtNum4 s = v4_splat(scl);
    for (; i <= n - 4; i += 4) {
      v4_store(res + i, v4_add(v4_load(vec1 + i), v4_mul(v4_load(vec2 + i), s)));
    }
  }

  int n_i = n - i;
  if (n_i == 3) {
    res[i+0] = vec1[i+0] + vec2[i+0]*scl;
    res[i+1] = vec1[i+1] + vec2[i+1]*scl;
    res[i+2] = vec1[i+2] + vec2[i+2]*scl;
  } else if (n_i == 2) {
    res[i+0] = vec1[i+0] + vec2[i+0]*scl;
    res[i+1] = vec1[i+1] + vec2[i+1]*scl;
  } else if (n_i == 1) {
    res[i] = vec1[i] + vec2[i]*scl;
  }
}


// normalize vector, return length before normalization
mjtNum mju_normalize(mjtNum* res, int n) {
  if (n <= 0) {
    return 0;
  }

  mjtNum norm = mju_sqrt(mju_dot(res, res, n));

  if (norm < mjMINVAL) {
    res[0] = 1;
    mju_zero(res + 1, n - 1);
  } else {
    mjtNum normInv = 1 / norm;
    for (int i=0; i < n; i++) {
      res[i] *= normInv;
    }
  }

  return norm;
}


// compute vector length (without normalizing)
mjtNum mju_norm(const mjtNum* res, int n) {
  return mju_sqrt(mju_dot(res, res, n));
}


// vector dot-product
mjtNum mju_dot(const mjtNum* vec1, const mjtNum* vec2, int n) {
  int i = 0;
  int n_4 = n - 4;
  mjtNum res = 0;

  if (n_4 >= 0) {
    mjtNum4 sum = v4_mul(v4_load(vec1), v4_load(vec2));
    for (i = 4; i <= n_4; i += 4) {
      sum = v4_add(sum, v4_mul(v4_load(vec1 + i), v4_load(vec2 + i)));
    }
    res = v4_sum(sum);
  }

  // process remaining
  int n_i = n - i;
  if (n_i == 3) {
    res += vec1[i+0]*vec2[i+0] + vec1[i+1]*vec2[i+1] + vec1[i+2]*vec2[i+2];
  } else if (n_i == 2) {
    res += vec1[i+0]*vec2[i+0] + vec1[i+1]*vec2[i+1];
  } else if (n_i == 1) {
    res += vec1[i]*vec2[i];
  }
  return res;
}


//------------------------------ matrix-vector operations ------------------------------------------

// compute 4-column group nonzero mask (up to 64 groups, nc <= 256) and 0..3 tail mask:
//   tmask: output 3-bit mask for trailing columns (nc & ~3)..(nc - 1)
//   row:   input dense row of length nc
//   nc:    number of columns (<= 256)
static inline uint64_t rowNonzeroGroupMask(unsigned* tmask, const mjtNum* row, int nc) {
  uint64_t gmask = 0;
  int k = 0;
  int gb = 0;
  if (nc >= 4) {
    mjtNum4 zero = v4_splat(0);

    // batch 4 groups (16 cols): lane g of s is sum(|row[k+4*g..+3]|), nonzero iff group g is
    for (; k <= nc - 16; k += 16, gb += 4) {
      mjtNum4 v0 = v4_abs(v4_load(row + k + 0));
      mjtNum4 v1 = v4_abs(v4_load(row + k + 4));
      mjtNum4 v2 = v4_abs(v4_load(row + k + 8));
      mjtNum4 v3 = v4_abs(v4_load(row + k + 12));
      v4_transpose(&v0, &v1, &v2, &v3);
      mjtNum4 s = v4_add(v4_add(v0, v1), v4_add(v2, v3));
      uint64_t b4 = (uint64_t)v4_movemask(v4_not(v4_cmpeq(s, zero)));
      gmask |= b4 << gb;
    }

    // remaining 4-col groups
    for (; k <= nc - 4; k += 4, gb++) {
      gmask |= (uint64_t)v4_any(v4_not(v4_cmpeq(v4_load(row + k), zero))) << gb;
    }
  }

  // explicit 0..3 tail (a loop triggers bloated auto-vectorized shift codegen)
  int rem = nc - k;
  unsigned tm = 0;
  if (rem == 3) {
    tm = (unsigned)(row[k+0] != 0) |
         ((unsigned)(row[k+1] != 0) << 1) |
         ((unsigned)(row[k+2] != 0) << 2);
  } else if (rem == 2) {
    tm = (unsigned)(row[k+0] != 0) | ((unsigned)(row[k+1] != 0) << 1);
  } else if (rem == 1) {
    tm = (unsigned)(row[k] != 0);
  }
  *tmask = tm;
  return gmask;
}


// SIMD dot product for a compile-time nrows (4 or 8) block of rows, matching mju_dot order:
//   res:        output slice of length nrows
//   mp:         row pointers for the nrows rows (each of length nc >= 4)
//   vec:        input vector of length nc
//   nc:         number of columns (>= 4)
//   rem, n4:    tail length nc & 3 and SIMD prefix length nc - rem
//   v0, v1, v2: hoisted tail entries vec[n4..nc-1] (0 when unused)
//   nrows:      compile-time block height (4 or 8)
static inline void mulMatVecBlock(mjtNum* res, const mjtNum* const* mp, const mjtNum* vec,
                                  int nc, int rem, int n4, mjtNum v0, mjtNum v1, mjtNum v2,
                                  int nrows) {
  // 4-wide SIMD accumulation
  int nc_4 = nc - 4;
  mjtNum4 v = v4_load(vec);
  mjtNum4 s[8];
  for (int j=0; j < nrows; j++) {
    s[j] = v4_mul(v4_load(mp[j]), v);
  }
  for (int i=4; i <= nc_4; i += 4) {
    v = v4_load(vec + i);
    for (int j=0; j < nrows; j++) {
      s[j] = v4_add(s[j], v4_mul(v4_load(mp[j] + i), v));
    }
  }

  // horizontal reduction
  mjtNum r[8];
  for (int j=0; j < nrows; j++) {
    r[j] = v4_sum(s[j]);
  }

  // scalar tail matching mju_dot's res += (a + b + c) reduction order
  if (rem == 3) {
    for (int j=0; j < nrows; j++) {
      r[j] += mp[j][n4+0]*v0 + mp[j][n4+1]*v1 + mp[j][n4+2]*v2;
    }
  } else if (rem == 2) {
    for (int j=0; j < nrows; j++) {
      r[j] += mp[j][n4+0]*v0 + mp[j][n4+1]*v1;
    }
  } else if (rem == 1) {
    for (int j=0; j < nrows; j++) {
      r[j] += mp[j][n4]*v0;
    }
  }
  for (int j=0; j < nrows; j++) {
    res[j] = r[j];
  }
}


// multiply matrix and vector
void mju_mulMatVec(mjtNum* res, const mjtNum* mat, const mjtNum* vec, int nr, int nc) {
  int r = 0;
  const mjtNum* m0 = mat;
  if (nc >= 4 && nr >= 4) {
    int nr_4 = nr - 4;
    int nr_8 = nr - 8;
    int rem = nc & 3;
    int n4 = nc - rem;
    int stride4 = 4*nc;
    int stride8 = 8*nc;
    mjtNum v0 = (rem >= 1) ? vec[n4+0] : 0;
    mjtNum v1 = (rem >= 2) ? vec[n4+1] : 0;
    mjtNum v2 = (rem == 3) ? vec[n4+2] : 0;
    const mjtNum* mp[8];
    mp[0] = m0;          mp[1] = m0 + nc;
    mp[2] = m0 + 2*nc;   mp[3] = m0 + 3*nc;

    // 8-row SIMD dot products to amortize vec loads, matching mju_dot reduction order
    if (nr_8 >= 0) {
      mp[4] = mp[0] + stride4; mp[5] = mp[1] + stride4;
      mp[6] = mp[2] + stride4; mp[7] = mp[3] + stride4;
      for (; r <= nr_8; r += 8) {
        mulMatVecBlock(res + r, mp, vec, nc, rem, n4, v0, v1, v2, 8);
        for (int j=0; j < 8; j++) {
          mp[j] += stride8;
        }
      }
      m0 = mp[0];
    }

    // remaining 4-row block
    if (r <= nr_4) {
      mulMatVecBlock(res + r, mp, vec, nc, rem, n4, v0, v1, v2, 4);
      r += 4;
      m0 += stride4;
    }
  }
  for (; r < nr; r++, m0 += nc) {
    res[r] = mju_dot(m0, vec, nc);
  }
}


// accumulate nact active rows into a compile-time nv4 (1..8) SIMD strip with overlapping last vec:
//   rc:    output strip res + c (length off + 4)
//   rows:  pointers to active source rows (nact entries; reads rows[k] + c)
//   vals:  active scalar weights corresponding to rows (nact entries)
//   nact:  number of active rows in this chunk
//   c:     starting column offset of the strip within each row
//   off:   column offset of the last 4-wide vector relative to c (may overlap 4*(nv4-2))
//   first: 1 on the first chunk (zero-initialize accumulators), 0 to accumulate onto rc
//   nv4:   compile-time number of 4-wide vectors in the strip (1..8)
static inline void mulMatTVecStrip(mjtNum* rc, const mjtNum* const* rows, const mjtNum* vals,
                                   unsigned nact, int c, int off, int first, int nv4) {
  mjtNum4 a[8];
  if (first) {
    mjtNum4 z = v4_splat(0);
    for (int j=0; j < nv4; j++) {
      a[j] = z;
    }
  } else {
    for (int j=0; j < nv4 - 1; j++) {
      a[j] = v4_load(rc + 4*j);
    }
    a[nv4-1] = v4_load(rc + off);
  }
  for (unsigned k=0; k < nact; k++) {
    const mjtNum* row = rows[k] + c;
    mjtNum4 s = v4_splat(vals[k]);
    for (int j=0; j < nv4 - 1; j++) {
      a[j] = v4_add(a[j], v4_mul(v4_load(row + 4*j), s));
    }
    a[nv4-1] = v4_add(a[nv4-1], v4_mul(v4_load(row + off), s));
  }
  for (int j=0; j < nv4 - 1; j++) {
    v4_store(rc + 4*j, a[j]);
  }
  v4_store(rc + off, a[nv4-1]);
}


// multiply transposed matrix and vector
void mju_mulMatTVec(mjtNum* res, const mjtNum* mat, const mjtNum* vec, int nr, int nc) {
  if (nc <= 0) {
    return;
  }
  if (nr <= 0) {
    mju_zero(res, nc);
    return;
  }

  // collect active rows in chunks and keep output column strips in vector registers
  const mjtNum* rows[128];
  mjtNum vals[128];
  int first = 1;
  const mjtNum* row_ptr = mat;
  for (int r0=0; r0 < nr; ) {
    unsigned nact = 0;
    for (; r0 < nr && nact < 128; r0++, row_ptr += nc) {
      mjtNum v = vec[r0];
      if (v) {
        rows[nact] = row_ptr;
        vals[nact] = v;
        nact++;
      }
    }
    if (nact == 0) {
      if (first) {
        mju_zero(res, nc);
      }
      break;
    }

    // process disjoint column strips up to 32 wide, overlapping the last 4-wide vector
    if (nc >= 4) {
      int c = 0;
      while (c < nc) {
        // pick 16 instead of 32 when 33..35 cols remain so the final strip stays >= 4 and disjoint
        int rem = nc - c;
        int step = (rem > 32) ? ((rem >= 36) ? 32 : 16) : rem;
        int nv4 = (step + 3) >> 2;
        int off = step - 4;
        mjtNum* rc = res + c;
        switch (nv4) {
          case 8:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 8); break;
          case 7:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 7); break;
          case 6:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 6); break;
          case 5:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 5); break;
          case 4:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 4); break;
          case 3:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 3); break;
          case 2:  mulMatTVecStrip(rc, rows, vals, nact, c, off, first, 2); break;
          default: mulMatTVecStrip(rc, rows, vals, nact, c, 0,   first, 1); break;
        }
        c += step;
      }
    } else {
      // narrow matrices (nc < 4)
      if (nc == 3) {
        mjtNum s0 = first ? 0 : res[0];
        mjtNum s1 = first ? 0 : res[1];
        mjtNum s2 = first ? 0 : res[2];
        for (unsigned k=0; k < nact; k++) {
          const mjtNum* row = rows[k];
          mjtNum v = vals[k];
          s0 += row[0]*v;
          s1 += row[1]*v;
          s2 += row[2]*v;
        }
        res[0] = s0;
        res[1] = s1;
        res[2] = s2;
      } else if (nc == 2) {
        mjtNum s0 = first ? 0 : res[0];
        mjtNum s1 = first ? 0 : res[1];
        for (unsigned k=0; k < nact; k++) {
          const mjtNum* row = rows[k];
          mjtNum v = vals[k];
          s0 += row[0]*v;
          s1 += row[1]*v;
        }
        res[0] = s0;
        res[1] = s1;
      } else {
        mjtNum s0 = first ? 0 : res[0];
        for (unsigned k=0; k < nact; k++) {
          s0 += rows[k][0]*vals[k];
        }
        res[0] = s0;
      }
    }
    first = 0;
  }
}


// multiply square matrix with vectors on both sides: return vec1'*mat*vec2
mjtNum mju_mulVecMatVec(const mjtNum* vec1, const mjtNum* mat, const mjtNum* vec2, int n) {
  mjtNum res = 0;
  for (int i=0; i < n; i++) {
    res += vec1[i] * mju_dot(mat + i*n, vec2, n);
  }
  return res;
}


//------------------------------ matrix operations -------------------------------------------------

// transpose matrix
void mju_transpose(mjtNum* res, const mjtNum* mat, int nr, int nc) {
  for (int i=0; i < nr; i++) {
    for (int j=0; j < nc; j++) {
      res[j*nr+i] = mat[i*nc+j];
    }
  }
}


// symmetrize square matrix res = (mat + mat')/2
void mju_symmetrize(mjtNum* res, const mjtNum* mat, int n) {
  for (int i=0; i < n; i++) {
    res[i*(n+1)] = mat[i*(n+1)];
    for (int j=0; j < i; j++) {
      res[i*n+j] = res[j*n+i] = 0.5 * (mat[i*n+j] + mat[j*n+i]);
    }
  }
}


// identity matrix
void mju_eye(mjtNum* mat, int n) {
  mju_zero(mat, n*n);
  for (int i=0; i < n; i++) {
    mat[i*(n+1)] = 1;
  }
}


// res[ind, :] = mat[ind, :]
void mju_copyRows(mjtNum* res, const mjtNum* mat, const int* ind, int n, int nc) {
  for (int i = 0; i < n; i++) {
    mju_copy(res + nc*ind[i], mat + nc*ind[i], nc);
  }
}


//------------------------------ matrix-matrix operations ------------------------------------------

// multiply matrices, exploit sparsity of mat1
void mju_mulMatMat(mjtNum* res, const mjtNum* mat1, const mjtNum* mat2,
                   int r1, int c1, int c2) {
  mjtNum tmp;

  mju_zero(res, r1*c2);

  for (int i=0; i < r1; i++) {
    for (int k=0; k < c1; k++) {
      if ((tmp = mat1[i*c1+k])) {
        mju_addToScl(res+i*c2, mat2+k*c2, tmp, c2);
      }
    }
  }
}


// multiply matrices, second argument transposed
void mju_mulMatMatT(mjtNum* res, const mjtNum* mat1, const mjtNum* mat2,
                    int r1, int c1, int r2) {
  for (int i=0; i < r1; i++) {
    for (int j=0; j < r2; j++) {
      res[i*r2+j] = mju_dot(mat1+i*c1, mat2+j*c1, c1);
    }
  }
}


// multiply matrices, first argument transposed
void mju_mulMatTMat(mjtNum* res, const mjtNum* mat1, const mjtNum* mat2,
                    int r1, int c1, int c2) {
  mjtNum tmp;

  mju_zero(res, c1*c2);

  for (int i=0; i < r1; i++) {
    for (int j=0; j < c1; j++) {
      if ((tmp = mat1[i*c1+j])) {
        mju_addToScl(res+j*c2, mat2+i*c2, tmp, c2);
      }
    }
  }
}


// accumulate lower-triangle 4x8 and 4x4 register tiles for 4-row group g..g+3:
//   res:       output matrix (nc x nc)
//   nc:        matrix column count
//   gb:        row group index (g = 4*gb)
//   gr:        active source row pointers (ng entries)
//   gs:        packed 4-tuples row[g..g+3]*dj for each active row (4*ng entries)
//   ng:        number of active rows
//   col_mask:  bitmask of active 4-column groups across gr[0..ng-1]
//   flg_upper: if 0, clear strictly-upper entries written by the 4x4 diagonal block
static inline void sqrMatTDTile4(mjtNum* restrict res, int nc, int gb,
                                 const mjtNum* const* gr, const mjtNum* gs,
                                 unsigned ng, uint64_t col_mask, int flg_upper) {
  int g = gb << 2;
  mjtNum* r0 = res + (g+0)*nc;
  mjtNum* r1 = res + (g+1)*nc;
  mjtNum* r2 = res + (g+2)*nc;
  mjtNum* r3 = res + (g+3)*nc;

  // lower-triangle column groups 0..gb; pair adjacent active groups into 4x8 tiles
  uint64_t cm = col_mask & (~(uint64_t)0 >> (63 - gb));
  while (cm) {
    int cb = mju_ctz64(cm);
    int c = cb << 2;
    if ((cm >> cb) & 2) {
      // 4x8 tile: scalar equivalent res[g+r, c+j] += (row[g+r]*dj) * row[c+j]
      mjtNum4 a00 = v4_load(r0 + c + 0);
      mjtNum4 a01 = v4_load(r0 + c + 4);
      mjtNum4 a10 = v4_load(r1 + c + 0);
      mjtNum4 a11 = v4_load(r1 + c + 4);
      mjtNum4 a20 = v4_load(r2 + c + 0);
      mjtNum4 a21 = v4_load(r2 + c + 4);
      mjtNum4 a30 = v4_load(r3 + c + 0);
      mjtNum4 a31 = v4_load(r3 + c + 4);
      for (unsigned k=0; k < ng; k++) {
        const mjtNum* rk = gr[k] + c;
        mjtNum4 v0 = v4_load(rk + 0);
        mjtNum4 v1 = v4_load(rk + 4);
        mjtNum4 sv = v4_load(gs + 4*k);
        mjtNum4 s0 = v4_shuffle(sv, 0, 0, 0, 0);
        mjtNum4 s1 = v4_shuffle(sv, 1, 1, 1, 1);
        mjtNum4 s2 = v4_shuffle(sv, 2, 2, 2, 2);
        mjtNum4 s3 = v4_shuffle(sv, 3, 3, 3, 3);
        a00 = v4_add(a00, v4_mul(v0, s0));
        a01 = v4_add(a01, v4_mul(v1, s0));
        a10 = v4_add(a10, v4_mul(v0, s1));
        a11 = v4_add(a11, v4_mul(v1, s1));
        a20 = v4_add(a20, v4_mul(v0, s2));
        a21 = v4_add(a21, v4_mul(v1, s2));
        a30 = v4_add(a30, v4_mul(v0, s3));
        a31 = v4_add(a31, v4_mul(v1, s3));
      }
      v4_store(r0 + c + 0, a00);
      v4_store(r0 + c + 4, a01);
      v4_store(r1 + c + 0, a10);
      v4_store(r1 + c + 4, a11);
      v4_store(r2 + c + 0, a20);
      v4_store(r2 + c + 4, a21);
      v4_store(r3 + c + 0, a30);
      v4_store(r3 + c + 4, a31);
      cm &= ~((uint64_t)3 << cb);
    } else {
      // 4x4 tile
      mjtNum4 a0 = v4_load(r0 + c);
      mjtNum4 a1 = v4_load(r1 + c);
      mjtNum4 a2 = v4_load(r2 + c);
      mjtNum4 a3 = v4_load(r3 + c);
      for (unsigned k=0; k < ng; k++) {
        mjtNum4 v0 = v4_load(gr[k] + c);
        mjtNum4 sv = v4_load(gs + 4*k);
        a0 = v4_add(a0, v4_mul(v0, v4_shuffle(sv, 0, 0, 0, 0)));
        a1 = v4_add(a1, v4_mul(v0, v4_shuffle(sv, 1, 1, 1, 1)));
        a2 = v4_add(a2, v4_mul(v0, v4_shuffle(sv, 2, 2, 2, 2)));
        a3 = v4_add(a3, v4_mul(v0, v4_shuffle(sv, 3, 3, 3, 3)));
      }
      v4_store(r0 + c, a0);
      v4_store(r1 + c, a1);
      v4_store(r2 + c, a2);
      v4_store(r3 + c, a3);
      cm &= cm - 1;
    }
  }

  // clear strictly-upper entries written by the 4x4 diagonal block
  if (!flg_upper) {
    r0[g+1] = 0; r0[g+2] = 0; r0[g+3] = 0;
    r1[g+2] = 0; r1[g+3] = 0;
    r2[g+3] = 0;
  }
}


// compute M'*diag*M (diag=NULL: compute M'*M), upper triangle optional
void mju_sqrMatTD_impl(mjtNum* restrict res, const mjtNum* restrict mat,
                       const mjtNum* restrict diag, int nr, int nc, int flg_upper) {
  // half of MatMat routine: only lower triangle
  mju_zero(res, nc*nc);

  // small/medium nc: collect active rows in chunks and compute lower triangle in 4x8/4x4 tiles
  if (nc > 0 && nc <= 256) {
    const mjtNum* act_row[64];
    mjtNum act_dj[64];
    uint64_t act_gmask[64];
    uint64_t group_rows[64];
    int g_end = nc & ~3;

    int j = 0;
    const mjtNum* mat_j = mat;
    while (j < nr) {
      unsigned nact = 0;
      uint64_t touched_g = 0;
      unsigned touched_t = 0;
      uint64_t tail_rows[3] = {0, 0, 0};
      for (; j < nr && nact < 64; j++, mat_j += nc) {
        mjtNum dj = diag ? diag[j] : 1;
        if (!dj) {
          continue;
        }
        unsigned tmask = 0;
        uint64_t gmask = rowNonzeroGroupMask(&tmask, mat_j, nc);
        if ((gmask | tmask) == 0) {
          continue;
        }
        act_row[nact] = mat_j;
        act_dj[nact] = dj;
        act_gmask[nact] = gmask;

        // lazily record active row bit per touched 4-column group (avoids zeroing group_rows)
        uint64_t rbit = (uint64_t)1 << nact;
        for (uint64_t nt = gmask & ~touched_g; nt; nt &= nt - 1) {
          group_rows[mju_ctz64(nt)] = rbit;
        }
        for (uint64_t ex = gmask & touched_g; ex; ex &= ex - 1) {
          group_rows[mju_ctz64(ex)] |= rbit;
        }
        touched_g |= gmask;
        touched_t |= tmask;
        if (tmask) {
          if (tmask & 1) tail_rows[0] |= rbit;
          if (tmask & 2) tail_rows[1] |= rbit;
          if (tmask & 4) tail_rows[2] |= rbit;
        }
        nact++;
      }

      if (nact == 0) {
        break;
      }

      // process 4-row groups g..g+3 in 4x8 and 4x4 register tiles
      for (uint64_t tg = touched_g; tg; tg &= tg - 1) {
        int gb = mju_ctz64(tg);
        int g = gb << 2;

        // gather active rows and scaled 4-tuples row[g..g+3]*dj
        const mjtNum* gr[64];
        mjtNum gs[64*4];
        const mjtNum** grp = gr;
        mjtNum* gsp = gs;
        uint64_t col_mask = 0;
        for (uint64_t rows = group_rows[gb]; rows; rows &= rows - 1) {
          unsigned a = (unsigned)mju_ctz64(rows);
          const mjtNum* row = act_row[a];
          *grp++ = row;
          v4_store(gsp, v4_mul(v4_load(row + g), v4_splat(act_dj[a])));
          gsp += 4;
          col_mask |= act_gmask[a];
        }
        unsigned ng = (unsigned)(grp - gr);

        sqrMatTDTile4(res, nc, gb, gr, gs, ng, col_mask, flg_upper);
      }

      // process remaining 0..3 rows (use 8-col strips where possible to avoid latency stalls)
      for (int t=0; t < nc - g_end; t++) {
        if ((touched_t & (1u << t)) == 0) {
          continue;
        }
        int i = g_end + t;

        // gather active rows and scaled row[i]*dj
        const mjtNum* r_i[64];
        mjtNum s_i[64];
        const mjtNum** rip = r_i;
        mjtNum* sip = s_i;
        uint64_t col_mask = 0;
        for (uint64_t rows = tail_rows[t]; rows; rows &= rows - 1) {
          unsigned a = (unsigned)mju_ctz64(rows);
          const mjtNum* row = act_row[a];
          *rip++ = row;
          *sip++ = row[i] * act_dj[a];
          col_mask |= act_gmask[a];
        }
        unsigned ni = (unsigned)(rip - r_i);
        mjtNum* res_i = res + i*nc;

        // 1x8 and 1x4 SIMD strips over full column groups
        uint64_t cm = col_mask;
        while (cm) {
          int cb = mju_ctz64(cm);
          int c = cb << 2;
          if ((cm >> cb) & 2) {
            mjtNum4 a0 = v4_load(res_i + c + 0);
            mjtNum4 a1 = v4_load(res_i + c + 4);
            for (unsigned k=0; k < ni; k++) {
              const mjtNum* rk = r_i[k] + c;
              mjtNum4 sv = v4_splat(s_i[k]);
              a0 = v4_add(a0, v4_mul(v4_load(rk + 0), sv));
              a1 = v4_add(a1, v4_mul(v4_load(rk + 4), sv));
            }
            v4_store(res_i + c + 0, a0);
            v4_store(res_i + c + 4, a1);
            cm &= ~((uint64_t)3 << cb);
          } else {
            mjtNum4 a0 = v4_load(res_i + c);
            for (unsigned k=0; k < ni; k++) {
              mjtNum4 sv = v4_splat(s_i[k]);
              a0 = v4_add(a0, v4_mul(v4_load(r_i[k] + c), sv));
            }
            v4_store(res_i + c, a0);
            cm &= cm - 1;
          }
        }

        // remaining 1..3 lower-triangle scalar columns
        for (int c=0; c <= t; c++) {
          mjtNum a0 = res_i[g_end+c];
          for (unsigned k=0; k < ni; k++) {
            a0 += r_i[k][g_end+c] * s_i[k];
          }
          res_i[g_end+c] = a0;
        }
      }
    }
  } else {
    for (int j=0; j < nr; j++) {
      mjtNum dj = diag ? diag[j] : 1;
      if (dj) {
        const mjtNum* mat_j = mat + j*nc;
        for (int i=0; i < nc; i++) {
          mjtNum tmp = mat_j[i];
          if (tmp) {
            mju_addToScl(res+i*nc, mat_j, tmp*dj, i+1);
          }
        }
      }
    }
  }

  // flg_upper is set: make symmetric
  if (flg_upper) {
    for (int i=0; i < nc; i++) {
      for (int j=i+1; j < nc; j++) {
        res[i*nc+j] = res[j*nc+i];
      }
    }
  }
}


// compute M'*diag*M (diag=NULL: compute M'*M)
void mju_sqrMatTD(mjtNum* res, const mjtNum* mat, const mjtNum* diag, int nr, int nc) {
  mju_sqrMatTD_impl(res, mat, diag, nr, nc, /*flg_upper=*/ 1);
}
