// Copyright 2025 DeepMind Technologies Limited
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

#ifndef MUJOCO_SRC_ENGINE_ENGINE_INLINE_H_
#define MUJOCO_SRC_ENGINE_ENGINE_INLINE_H_

#include <assert.h>

#include <mujoco/mjtype.h>
#include "engine/engine_simd.h"

#ifdef __cplusplus
  #if defined(_MSC_VER)
    #define restrict __restrict
  #else
    #define restrict __restrict__
  #endif
  extern "C" {
#endif

/* =================================================================================================

Private, high efficiency inlined functions for internal engine use.
Inlining on its own does nothing due to LTO, so criteria for mji_ functions are:
- More efficient assembly output due to `restrict` (e.g., mji_mulMatMat3 vectorizing with
  4-wide AVX instead of scalar reloads on aliasing-guarded mju_mulMatMat3) or pre-LTO
  scalarization/vectorization in tight accumulation loops (e.g., mji_addToScl3 in flex/rod loops).
- Skipped copies or alias-check branches due to non-alias guarantee (e.g., compare mju_cross
  and mji_cross, or mju_quat2Mat and mji_quat2Mat), including callers where the larger mju_
  wrapper fails to inline even under ThinLTO.
- Small functions without aliasing gains (e.g., mju_dot3) already inline under LTO and do not
  need mji_ equivalents.

mji_ functions:
- Should be modified as little as possible from their mju_ counterparts.
- Should be used only on the hotpath to prevent future bugs due to aliasing.

================================================================================================= */


//------------------------------ 3D vector and matrix-vector operations ----------------------------

// res += vec*scl
static inline
void mji_addToScl3(mjtNum* restrict res, const mjtNum vec[3], mjtNum scl) {
  res[0] += vec[0] * scl;
  res[1] += vec[1] * scl;
  res[2] += vec[2] * scl;
}


// multiply vector by 3D rotation matrix
static inline
void mji_mulMatVec3(mjtNum* restrict res, const mjtNum mat[9], const mjtNum vec[3]) {
  assert(res != vec);
  res[0] = mat[0]*vec[0] + mat[1]*vec[1] + mat[2]*vec[2];
  res[1] = mat[3]*vec[0] + mat[4]*vec[1] + mat[5]*vec[2];
  res[2] = mat[6]*vec[0] + mat[7]*vec[1] + mat[8]*vec[2];
}


// multiply vector by transposed 3D rotation matrix
static inline
void mji_mulMatTVec3(mjtNum* restrict res, const mjtNum mat[9], const mjtNum vec[3]) {
  assert(res != vec);
  res[0] = mat[0]*vec[0] + mat[3]*vec[1] + mat[6]*vec[2];
  res[1] = mat[1]*vec[0] + mat[4]*vec[1] + mat[7]*vec[2];
  res[2] = mat[2]*vec[0] + mat[5]*vec[1] + mat[8]*vec[2];
}


// multiply 3x3 matrices,
static inline
void mji_mulMatMat3(mjtNum* restrict res, const mjtNum mat1[9], const mjtNum mat2[9]) {
  assert(res != mat1 && res != mat2);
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
static inline
void mji_mulMatTMat3(mjtNum* restrict res, const mjtNum mat1[9], const mjtNum mat2[9]) {
  assert(res != mat1 && res != mat2);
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
static inline
void mji_mulMatMatT3(mjtNum* restrict res, const mjtNum mat1[9], const mjtNum mat2[9]) {
  assert(res != mat1 && res != mat2);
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


//------------------------------ quaternion operations ---------------------------------------------

// multiply quaternions
static inline
void mji_mulQuat(mjtNum* restrict res, const mjtNum qa[4], const mjtNum qb[4]) {
  assert(res != qa && res != qb);
  mjtNum4 vb = v4_load(qb);
  mjtNum4 va0 = v4_splat(qa[0]);
  mjtNum4 va1 = v4_splat(qa[1]);
  mjtNum4 va2 = v4_splat(qa[2]);
  mjtNum4 va3 = v4_splat(qa[3]);

  mjtNum4 vb1 = v4_shuffle(vb, 1, 0, 3, 2);
  mjtNum4 vb2 = v4_shuffle(vb, 2, 3, 0, 1);
  mjtNum4 vb3 = v4_shuffle(vb, 3, 2, 1, 0);

  mjtNum4 t0 = v4_mul(va0, vb);
  mjtNum4 t1 = v4_mul(v4_xorsign(va1, 1, 0, 1, 0), vb1);
  mjtNum4 t2 = v4_mul(v4_xorsign(va2, 1, 0, 0, 1), vb2);
  mjtNum4 t3 = v4_mul(v4_xorsign(va3, 1, 1, 0, 0), vb3);

  v4_store(res, v4_add(v4_add(t0, t1), v4_add(t2, t3)));
}


// convert quaternion to 3D rotation matrix
static inline
void mji_quat2Mat(mjtNum* restrict res, const mjtNum quat[4]) {
  assert(res != quat);
  mjtNum q0 = quat[0], q1 = quat[1], q2 = quat[2], q3 = quat[3];
  mjtNum q00 = q0*q0, q11 = q1*q1, q22 = q2*q2, q33 = q3*q3;
  mjtNum d02 = q00 - q22;
  mjtNum d13 = q11 - q33;
  mjtNum d0 = d02 + d13;
  mjtNum d4 = (q00 + q22) - (q11 + q33);
  mjtNum d8 = d02 - d13;

  mjtNum4 vq = v4_load(quat);
  mjtNum4 vq0 = v4_splat(q0);
  mjtNum4 vq1 = v4_splat(q1);
  mjtNum4 vq3 = v4_splat(q3);

  // res[1..3]: 2*(q12 - q03), 2*(q13 + q02), 2*(q12 + q03)
  mjtNum4 u0 = v4_shuffle(vq, 2, 2, 3, 2);
  mjtNum4 w0 = v4_shuffle(vq, 3, 3, 2, 3);
  mjtNum4 h0 = v4_add(v4_mul(vq1, u0), v4_mul(v4_xorsign(vq0, 0, 1, 0, 0), w0));
  mjtNum4 off0 = v4_add(h0, h0);

  // res[5..7]: 2*(q23 - q01), 2*(q13 - q02), 2*(q23 + q01)
  mjtNum4 u1 = v4_shuffle(vq, 1, 2, 1, 2);
  mjtNum4 w1 = v4_shuffle(vq, 2, 1, 2, 1);
  mjtNum4 h1 = v4_add(v4_mul(vq3, u1), v4_mul(v4_xorsign(vq0, 0, 1, 1, 0), w1));
  mjtNum4 off1 = v4_add(h1, h1);

  v4_store(res + 0, off0);
  res[0] = d0;
  v4_store(res + 4, off1);
  res[4] = d4;
  res[8] = d8;
}


//------------------------------ spatial algebra ---------------------------------------------------

// vector cross-product, 3D
static inline
void mji_cross(mjtNum* restrict res, const mjtNum a[3], const mjtNum b[3]) {
  assert(res != a && res != b);
  res[0] = a[1]*b[2] - a[2]*b[1];
  res[1] = a[2]*b[0] - a[0]*b[2];
  res[2] = a[0]*b[1] - a[1]*b[0];
}


// res = res*scl1 + vec*scl2
static inline
void mju_addToSclScl(mjtNum* res, const mjtNum* vec, mjtNum scl1, mjtNum scl2, int n) {
  int i = 0;
  int n_4 = n - 4;

  // vector part
  if (n_4 >= 0) {
    mjtNum4 sclpar1 = v4_splat(scl1);
    mjtNum4 sclpar2 = v4_splat(scl2);

    while (i <= n_4) {
      mjtNum4 val1 = v4_mul(v4_load(res + i), sclpar1);
      mjtNum4 val2 = v4_mul(v4_load(vec + i), sclpar2);
      v4_store(res + i, v4_add(val1, val2));
      i += 4;
    }
  }

  // process remaining
  int n_i = n - i;
  if (n_i == 3) {
    res[i] = res[i]*scl1 + vec[i]*scl2;
    res[i+1] = res[i+1]*scl1 + vec[i+1]*scl2;
    res[i+2] = res[i+2]*scl1 + vec[i+2]*scl2;
  } else if (n_i == 2) {
    res[i] = res[i]*scl1 + vec[i]*scl2;
    res[i+1] = res[i+1]*scl1 + vec[i+1]*scl2;
  } else if (n_i == 1) {
    res[i] = res[i]*scl1 + vec[i]*scl2;
  }
}


#ifdef __cplusplus
  }  // extern "C"
  #undef restrict
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_INLINE_H_
