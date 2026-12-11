// Copyright 2022 DeepMind Technologies Limited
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

// Tests for engine/engine_util_spatial.c

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <gtest/gtest-spi.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_inline.h"  // IWYU pragma: keep
#include "src/engine/engine_util_blas.h"
#include "src/engine/engine_util_spatial.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::ElementsAre;
using ::testing::Pointwise;

using Quat2MatTest = MujocoTest;

TEST_F(Quat2MatTest, NoRotation) {
  mjtNum result[9] = {0};
  mjtNum quat[] = {1, 0, 0, 0};
  mju_quat2Mat(result, quat);
  EXPECT_THAT(AsVector(result, 9), ElementsAre(1, 0, 0, 0, 1, 0, 0, 0, 1));
}

TEST_F(Quat2MatTest, TinyRotation) {
  mjtNum result[9] = {0};
  // An angle so small that cos(angle) == 1.0 to double accuracy
  mjtNum angle = 1e-8;
  mjtNum quat[] = {cos(angle / 2), sin(angle / 2), 0, 0};
  mju_quat2Mat(result, quat);
  EXPECT_THAT(AsVector(result, 9),
              ElementsAre(1, 0, 0, 0, cos(angle), -sin(angle), 0, sin(angle),
                          cos(angle)));
}

using MulQuatTest = MujocoTest;

TEST_F(MulQuatTest, TinyRotation) {
  mjtNum null_quat[4] = {1, 0, 0, 0};
  mjtNum result[4];
  // An angle so small that cos(angle) == 1.0 to double accuracy
  mjtNum angle = 1e-8;
  mjtNum quat[] = {cos(angle / 2), sin(angle / 2), 0, 0};
  mju_mulQuat(result, null_quat, quat);
  EXPECT_THAT(AsVector(result, 4),
              ElementsAre(cos(angle / 2), sin(angle / 2), 0, 0));
}

using RotVecQuatTest = MujocoTest;

TEST_F(RotVecQuatTest, NoRotation) {
  mjtNum result[3];
  mjtNum vec[] = {1, 2, 3};
  mjtNum quat[] = {1, 0, 0, 0};
  mju_rotVecQuat(result, vec, quat);
  EXPECT_THAT(AsVector(result, 3), ElementsAre(1, 2, 3));
}

TEST_F(RotVecQuatTest, TinyRotation) {
  mjtNum result[3];
  mjtNum vec[] = {0, 1, 0};
  // An angle so small that cos(angle) == 1.0 to double accuracy
  mjtNum angle = 1e-8;
  mjtNum quat[] = {cos(angle / 2), sin(angle / 2), 0, 0};
  mju_rotVecQuat(result, vec, quat);
  EXPECT_THAT(AsVector(result, 3), ElementsAre(0, cos(angle), sin(angle)));
}

// Rotate a vector by explicitly converting the quaternion to a 3x3 matrix
void RotVecQuatWithMatrix(mjtNum res[3], const mjtNum vec[3],
                          const mjtNum quat[4]) {
  if (quat[0] == 1 && quat[1] == 0 && quat[2] == 0 && quat[3] == 0) {
    mju_copy3(res, vec);
  } else {
    mjtNum mat[9];
    mju_quat2Mat(mat, quat);
    mju_mulMatVec3(res, mat, vec);
  }
}

TEST_F(RotVecQuatTest, TestEquivalence) {
  mjtNum resultActual[3], resultExpected[3], quat[4];
  // List of rotation axes
  mjtNum vecs[5][3] = {
      {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-0.5, 1, -0.5}, {1.22, -2.33, 3.44}};
  // List of angles to rotate by, in degrees
  mjtNum angles[6] = {0.0, 1e-8, 31, 47, 181, 271};
  static const mjtNum eps = MjTol(1e-15, 1e-5);
  for (auto vec : vecs) {
    // Unit-normalize the vector
    mju_normalize3(vec);
    for (auto angleDegree : angles) {
      // Convert the axis-angle to a quaternion
      auto angleRad = angleDegree * mjPI / 180;
      mju_axisAngle2Quat(quat, vec, angleRad);
      // Rotate
      mju_rotVecQuat(resultActual, vec, quat);
      RotVecQuatWithMatrix(resultExpected, vec, quat);
      // Compare
      EXPECT_NEAR(resultExpected[0], resultActual[0], eps);
      EXPECT_NEAR(resultExpected[1], resultActual[1], eps);
      EXPECT_NEAR(resultExpected[2], resultActual[2], eps);
    }
  }
}

TEST_F(RotVecQuatTest, ZeroVectorAndInPlace) {
  const mjtNum s = 1 / mju_sqrt(2);
  const mjtNum q[4] = {s, 0, 0, s};

  // zero vector gives zero result under finite quaternion
  mjtNum res[3];
  const mjtNum z[3] = {0, 0, 0};
  mju_rotVecQuat(res, z, q);
  EXPECT_THAT(AsVector(res, 3), ElementsAre(0, 0, 0));

  // branchless IEEE-754 propagation: 0 * NaN -> NaN
  const mjtNum qnan[4] = {NAN, 0, 0, 0};
  mju_rotVecQuat(res, z, qnan);
  EXPECT_TRUE(std::isnan(res[0]));
  EXPECT_TRUE(std::isnan(res[1]));
  EXPECT_TRUE(std::isnan(res[2]));

  // in-place aliasing: res == vec and res == quat
  const mjtNum v[3] = {1, 2, 3};
  mjtNum ref[3], ip_vec[3] = {1, 2, 3}, ip_quat[4] = {q[0], q[1], q[2], q[3]};
  mju_rotVecQuat(ref, v, q);
  mju_rotVecQuat(ip_vec, ip_vec, q);
  mju_rotVecQuat(ip_quat, v, ip_quat);
  EXPECT_EQ(std::memcmp(ip_vec, ref, sizeof(ref)), 0);
  EXPECT_EQ(std::memcmp(ip_quat, ref, sizeof(ref)), 0);
}

using Euler2QuatTest = MujocoTest;

TEST_F(Euler2QuatTest, BadSeq) {
  EXPECT_FATAL_FAILURE(
      {
        mjtNum quat[4];
        mjtNum euler[3] = {0};
        char seq[] = "xiz";
        mju_euler2Quat(quat, euler, seq);
      },
      "mju_euler2Quat: seq[1] is 'i', should be one of x, y, z, X, Y, Z");
}

TEST_F(Euler2QuatTest, BadSeqLength) {
  EXPECT_FATAL_FAILURE(
      {
        mjtNum quat[4];
        mjtNum euler[3] = {0};
        char seq[] = "xyzy";
        mju_euler2Quat(quat, euler, seq);
      },
      "mju_euler2Quat: seq must contain exactly 3 characters");
}

TEST_F(Euler2QuatTest, Euler2Quat) {
  mjtNum quat[4] = {0};
  mjtNum tol = MjTol(1e-14, 1e-6);

  char seq[] = "xyz";
  mjtNum euler[3] = {mjPI, 0, 0};
  mjtNum expected[4] = {0, 1, 0, 0};
  mju_euler2Quat(quat, euler, seq);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected));

  euler[1] = mjPI;
  mjtNum expected2[4] = {0, 0, 0, 1};
  mju_euler2Quat(quat, euler, seq);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected2));

  char seq2[] = "XYZ";
  mjtNum expected3[4] = {0, 0, 0, -1};
  mju_euler2Quat(quat, euler, seq2);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected3));

  mjtNum euler2[3] = {2 * mjPI, 2 * mjPI, 2 * mjPI};
  mjtNum expected4[4] = {-1, 0, 0, 0};
  mju_euler2Quat(quat, euler2, seq);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected4));
  mju_euler2Quat(quat, euler2, seq2);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected4));

  mjtNum euler3[3] = {mjPI / 2, mjPI / 2, mjPI / 2};
  mjtNum expected5[4] = {0, mju_sqrt(.5), 0, mju_sqrt(.5)};
  mju_euler2Quat(quat, euler3, seq);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected5));
  mju_euler2Quat(quat, euler3, seq2);
  mjtNum expected6[4] = {mju_sqrt(.5), 0, mju_sqrt(.5), 0};
  EXPECT_THAT(quat, Pointwise(MjNear(tol, tol), expected6));
}

using Mat2RotTest = MujocoTest;

TEST_F(Mat2RotTest, RotationFromArbitraryMatrix) {
  // create arbitrary target rotation matrix
  mjtNum target[4], rot[9];
  mjtNum axis[3] = {1, 1, 1};
  mju_axisAngle2Quat(target, axis, mjPI / 6);
  mju_normalize4(target);
  mju_quat2Mat(rot, target);

  // combine rotation with arbitrary stretch
  mjtNum mat[9];
  // clang-format off
  mjtNum deformation_gradient[9] = {0.5, 0.25, 0.125,
                                    0.3, 0.66, 0.999,
                                    0.4, 0.22, 0.111};
  // clang-format on
  mjtNum stretch[9];
  mju_mulMatTMat3(stretch, deformation_gradient, deformation_gradient);
  mju_mulMatMat3(mat, rot, stretch);

  // calculate rotational part of the matrix
  mjtNum quat[4] = {1, 0, 0, 0};
  int niter = mju_mat2Rot(quat, mat);
  EXPECT_THAT(quat, Pointwise(MjNear(1e-8, 1e-5), target));
  EXPECT_LE(niter, 150);
}

TEST_F(Mat2RotTest, IdentityFromRandomRotation) {
  // This test is based on the following paper:
  // Müller, Matthias, Jan Bender, Nuttapong Chentanez, and Miles Macklin. "A
  // robust method to extract the rotational part of deformations." In
  // Proceedings of the 9th International Conference on Motion in Games, pp.
  // 55-60. 2016.
  mjtNum mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  srand(123);

  for (int i = 0; i < 100; ++i) {
    // random quaternion
    mjtNum quat[4];
    for (int j = 0; j < 4; ++j) {
      quat[j] = rand() / (float)RAND_MAX;  // NOLINT
    }

    // calculate rotational part of the matrix
    mjtNum res[9];
    mju_normalize4(quat);
    EXPECT_LE(mju_mat2Rot(quat, mat), 40);
    mju_quat2Mat(res, quat);
    EXPECT_THAT(res, Pointwise(MjNear(1e-6, 1e-5), mat));
  }
}

TEST_F(Mat2RotTest, SpecialCases) {
  mjtNum eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  mjtNum quat[4] = {1, 0, 0, 0};
  EXPECT_EQ(mju_mat2Rot(quat, eye), 0);
  EXPECT_THAT(quat, Pointwise(MjNear(1e-8, 1e-8), {1, 0, 0, 0}));
  mjtNum unnorm_quat[4] = {2, 0, 0, 0};
  EXPECT_EQ(mju_mat2Rot(unnorm_quat, eye), 0);
  EXPECT_THAT(unnorm_quat, Pointwise(MjNear(1e-8, 1e-8), {1, 0, 0, 0}));
  EXPECT_NEAR(mju_norm(unnorm_quat, 4), 1, MjTol(1e-12, 1e-6));
  mjtNum zero[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  EXPECT_EQ(mju_mat2Rot(quat, zero), 0);
  EXPECT_THAT(quat, Pointwise(MjNear(1e-8, 1e-4), {1, 0, 0, 0}));
  mjtNum ones[9] = {1, 1, 1, 1, 1, 1, 1, 1, 1};
  EXPECT_EQ(mju_mat2Rot(quat, ones), 0);
  EXPECT_THAT(quat, Pointwise(MjNear(1e-8, 1e-4), {1, 0, 0, 0}));
}

TEST_F(Mat2RotTest, StretchedHalfTurn) {
  // mat = diag(2.5, -1, -1): trace is 0.5 > 0 from identity, but polar rotation
  // is 180 deg about x
  mjtNum mat[9] = {2.5, 0, 0, 0, -1, 0, 0, 0, -1};
  mjtNum quat[4] = {1, 0, 0, 0};
  EXPECT_LT(mju_mat2Rot(quat, mat), 100);
  mjtNum target[4] = {0, 1, 0, 0};
  mjtNum res[9], exp_mat[9];
  mju_quat2Mat(res, quat);
  mju_quat2Mat(exp_mat, target);
  EXPECT_THAT(res, Pointwise(MjNear(1e-8, 1e-5), exp_mat));
  EXPECT_NEAR(mju_norm(quat, 4), 1, MjTol(1e-12, 1e-6));

  // rotated off-axis: R * diag(2.5, -1, -1) * R^T
  mjtNum rot[9], rot_T[9], tmp[9], rot_mat[9];
  mjtNum qrot[4] = {0.5, 0.5, 0.5, 0.5};
  mju_normalize4(qrot);
  mju_quat2Mat(rot, qrot);
  mji_mulMatMat3(tmp, rot, mat);
  mju_transpose(rot_T, rot, 3, 3);
  mji_mulMatMat3(rot_mat, tmp, rot_T);

  mjtNum exp_rot_mat[9];
  mji_mulMatMat3(tmp, rot, exp_mat);
  mji_mulMatMat3(exp_rot_mat, tmp, rot_T);

  mjtNum quat_off[4] = {1, 0, 0, 0};
  EXPECT_LT(mju_mat2Rot(quat_off, rot_mat), 100);
  mjtNum res_off[9];
  mju_quat2Mat(res_off, quat_off);
  EXPECT_THAT(res_off, Pointwise(MjNear(1e-8, 1e-5), exp_rot_mat));
  EXPECT_NEAR(mju_norm(quat_off, 4), 1, MjTol(1e-12, 1e-6));
}

TEST_F(Mat2RotTest, HalfTurnFromIdentity) {
  // 180-degree rotations about x, y, z and a diagonal axis: the initial
  // identity is a stationary point with negative trace
  const mjtNum s = 1 / mju_sqrt(3);
  const mjtNum axes[4][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {s, s, s}};
  for (const mjtNum* axis : axes) {
    mjtNum target[4] = {0, axis[0], axis[1], axis[2]};
    mjtNum mat[9];
    mju_quat2Mat(mat, target);

    // unnormalized initial quaternion
    mjtNum quat[4] = {2, 0, 0, 0};
    EXPECT_LT(mju_mat2Rot(quat, mat), 100);
    mjtNum res[9];
    mju_quat2Mat(res, quat);
    EXPECT_THAT(res, Pointwise(MjNear(1e-8, 1e-5), mat));
    EXPECT_NEAR(mju_norm(quat, 4), 1, MjTol(1e-12, 1e-6));
  }
}

TEST_F(Mat2RotTest, FastQuadraticConvergenceAnisotropicStretch) {
  // Strongly anisotropic stretch with rotations in both the SPD Hessian basin
  // (<= 90 deg, quadratic convergence in <= 10 iters) and the indefinite basin
  // (> 90 deg, fallback to SPD basin then quadratic convergence).
  const mjtNum angles[5] = {mjPI / 6, mjPI / 3, mjPI / 2, 2 * mjPI / 3,
                            0.9 * mjPI};
  const int max_iters[5] = {10, 10, 20, 149, 149};
  const mjtNum axes[5][3] = {
      {1, 0, 0}, {0, 1, -1}, {1, 2, -1}, {-2, 1, 3}, {1, -3, 2}};
  const mjtNum diag[3] = {50, 1, 0.02};
  for (int i = 0; i < 5; i++) {
    mjtNum axis[3] = {axes[i][0], axes[i][1], axes[i][2]};
    mju_normalize3(axis);
    mjtNum target[4], rot[9];
    mju_axisAngle2Quat(target, axis, angles[i]);
    mju_quat2Mat(rot, target);

    // Build symmetric SPD stretch S = Q * diag * Q^T and M = rot * S.
    mjtNum qS[4] = {0.7, -0.3, 0.5, 0.4};
    mju_normalize4(qS);
    mjtNum Q[9], QS[9], S[9], mat[9];
    mju_quat2Mat(Q, qS);
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) {
        QS[3 * r + c] = Q[3 * r + c] * diag[c];
      }
    }
    mjtNum QT[9];
    mju_transpose(QT, Q, 3, 3);
    mji_mulMatMat3(S, QS, QT);
    mji_mulMatMat3(mat, rot, S);

    mjtNum quat[4] = {1, 0, 0, 0};
    int niter = mju_mat2Rot(quat, mat);
    EXPECT_LE(niter, max_iters[i]) << "case " << i;
    mjtNum res[9];
    mju_quat2Mat(res, quat);
    EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-4), rot));
    EXPECT_NEAR(mju_norm(quat, 4), 1, MjTol(1e-12, 1e-6));
  }
}

TEST_F(Mat2RotTest, FinalNewtonPolish) {
  // Sub-threshold rotation (angle < kRotEps = 1e-9): the stopping check fires
  // on iteration 0, and the final polish step must still be applied.
  const mjtNum tiny = static_cast<mjtNum>(5e-10);
  mjtNum axis[3] = {1, -2, 3};
  mju_normalize3(axis);
  mjtNum target[4], rot[9];
  mju_axisAngle2Quat(target, axis, tiny);
  mju_quat2Mat(rot, target);

  mjtNum quat[4] = {1, 0, 0, 0};
  EXPECT_EQ(mju_mat2Rot(quat, rot), 0);
  EXPECT_NEAR(quat[0], target[0], MjTol(1e-14, 1e-6));
  for (int i = 1; i < 4; i++) {
    EXPECT_NEAR(quat[i], target[i], MjTol(1e-14, 1e-14));
  }

  // Sweep across iteration-count boundaries on a tilted, stretched, sheared
  // matrix (residual stays near round-off instead of jumping up to ~1e-9).
  const mjtNum S[9] = {
      static_cast<mjtNum>(1.03),  static_cast<mjtNum>(0.02),
      static_cast<mjtNum>(-0.01), static_cast<mjtNum>(0.02),
      static_cast<mjtNum>(1.01),  static_cast<mjtNum>(0.03),
      static_cast<mjtNum>(-0.01), static_cast<mjtNum>(0.03),
      static_cast<mjtNum>(0.5),
  };
  int prev_iter = -1;
  int iter_changes = 0;
  for (int k = 0; k <= 150; k++) {
    mjtNum phi = static_cast<mjtNum>(k * 0.01);
    mjtNum qref[4], Rref[9], mat[9];
    mju_axisAngle2Quat(qref, axis, phi);
    mju_quat2Mat(Rref, qref);
    mji_mulMatMat3(mat, Rref, S);

    mjtNum q[4] = {1, 0, 0, 0};
    int niter = mju_mat2Rot(q, mat);
    if (prev_iter >= 0 && niter != prev_iter) {
      iter_changes++;
    }
    prev_iter = niter;
    mjtNum res[9];
    mju_quat2Mat(res, q);
    EXPECT_THAT(res, Pointwise(MjNear(1e-14, 2e-6), Rref)) << "k=" << k;
  }
  EXPECT_GT(iter_changes, 0);
}

using DerivExpmapTest = MujocoTest;

// mju_derivExpmap is the rate of the rotation vector log(exp(expmap) * exp(t *
// vel)) at t = 0: compare against central finite differences, for angles below
// and above the polynomial cutoff (1.75), near pi, and above pi (where the rate
// is that of the equivalent rotation vector with angle in (-pi, pi])
TEST_F(DerivExpmapTest, MatchesFiniteDifference) {
#ifdef mjUSESINGLE
  const mjtNum h = 1e-2;
#else
  const mjtNum h = 1e-5;
#endif
  const mjtNum kVel[3] = {0.3, -1.2, 0.7};
  for (mjtNum angle : {0.0, 1e-3, 0.5, 1.7, 1.8, 3.0, 4.0, 7.0}) {
    mjtNum axis[3] = {1, 2, -2};
    mju_normalize3(axis);
    mjtNum expmap[3];
    mju_scl3(expmap, axis, angle);

    mjtNum res[3];
    mju_derivExpmap(res, expmap, kVel);

    // finite difference of the rotation vector
    mjtNum quat_p[4], quat_m[4], rot_p[3], rot_m[3], expected[3];
    mju_axisAngle2Quat(quat_p, axis, angle);
    mju_copy4(quat_m, quat_p);
    mju_quatIntegrate(quat_p, kVel, h);
    mju_quatIntegrate(quat_m, kVel, -h);
    mju_quat2Vel(rot_p, quat_p, 1);
    mju_quat2Vel(rot_m, quat_m, 1);
    mju_sub3(expected, rot_p, rot_m);
    mju_scl3(expected, expected, 1 / (2 * h));
    EXPECT_THAT(res, Pointwise(MjNear(1e-9, 1e-4), expected))
        << "angle " << angle;

    // in place
    mjtNum vel[3] = {kVel[0], kVel[1], kVel[2]};
    mju_derivExpmap(vel, expmap, vel);
    EXPECT_THAT(vel, Pointwise(MjNear(0, 0), res)) << "angle " << angle;
  }
}

using QuatSimdParityTest = MujocoTest;

// Reference scalar implementations matching CL 2 evaluation order bit-for-bit.
mjtNum ScalarNormalize4(mjtNum vec[4]) {
  mjtNum norm = mju_sqrt((vec[0] * vec[0] + vec[1] * vec[1]) +
                         (vec[2] * vec[2] + vec[3] * vec[3]));
  if (norm < mjMINVAL) {
    vec[0] = 1;
    vec[1] = 0;
    vec[2] = 0;
    vec[3] = 0;
  } else if (mju_abs(norm - 1) > mjMINVAL) {
    mjtNum norm_inv = 1 / norm;
    vec[0] *= norm_inv;
    vec[1] *= norm_inv;
    vec[2] *= norm_inv;
    vec[3] *= norm_inv;
  }
  return norm;
}

void ScalarNegQuat(mjtNum res[4], const mjtNum quat[4]) {
  res[0] = quat[0];
  res[1] = -quat[1];
  res[2] = -quat[2];
  res[3] = -quat[3];
}

void ScalarMulQuat(mjtNum res[4], const mjtNum qa[4], const mjtNum qb[4]) {
  mjtNum tmp[4] = {
      (qa[0] * qb[0] - qa[1] * qb[1]) + (-qa[2] * qb[2] - qa[3] * qb[3]),
      (qa[0] * qb[1] + qa[1] * qb[0]) + (qa[2] * qb[3] - qa[3] * qb[2]),
      (qa[0] * qb[2] - qa[1] * qb[3]) + (qa[2] * qb[0] + qa[3] * qb[1]),
      (qa[0] * qb[3] + qa[1] * qb[2]) + (-qa[2] * qb[1] + qa[3] * qb[0]),
  };
  std::memcpy(res, tmp, sizeof(tmp));
}

void ScalarMulQuatAxis(mjtNum res[4], const mjtNum quat[4],
                       const mjtNum axis[3]) {
  mjtNum tmp[4] = {
      -quat[1] * axis[0] - quat[2] * axis[1] - quat[3] * axis[2],
      quat[0] * axis[0] - quat[3] * axis[1] + quat[2] * axis[2],
      quat[3] * axis[0] + quat[0] * axis[1] - quat[1] * axis[2],
      -quat[2] * axis[0] + quat[1] * axis[1] + quat[0] * axis[2],
  };
  std::memcpy(res, tmp, sizeof(tmp));
}

void ScalarQuat2Mat(mjtNum res[9], const mjtNum quat[4]) {
  if (quat[0] == 1 && quat[1] == 0 && quat[2] == 0 && quat[3] == 0) {
    res[0] = 1;
    res[1] = 0;
    res[2] = 0;
    res[3] = 0;
    res[4] = 1;
    res[5] = 0;
    res[6] = 0;
    res[7] = 0;
    res[8] = 1;
    return;
  }
  mjtNum q00 = quat[0] * quat[0];
  mjtNum q01 = quat[0] * quat[1];
  mjtNum q02 = quat[0] * quat[2];
  mjtNum q03 = quat[0] * quat[3];
  mjtNum q11 = quat[1] * quat[1];
  mjtNum q12 = quat[1] * quat[2];
  mjtNum q13 = quat[1] * quat[3];
  mjtNum q22 = quat[2] * quat[2];
  mjtNum q23 = quat[2] * quat[3];
  mjtNum q33 = quat[3] * quat[3];

  res[0] = (q00 - q22) + (q11 - q33);
  res[4] = (q00 + q22) - (q11 + q33);
  res[8] = (q00 - q22) - (q11 - q33);

  res[1] = 2 * (q12 - q03);
  res[2] = 2 * (q13 + q02);
  res[3] = 2 * (q12 + q03);
  res[5] = 2 * (q23 - q01);
  res[6] = 2 * (q13 - q02);
  res[7] = 2 * (q23 + q01);
}

#if defined(mjUSEPLATFORMSIMD) && defined(__AVX__)
  #ifndef mjUSEAVX
    #error \
        "mjUSEAVX must be defined when mjUSEPLATFORMSIMD and __AVX__ are active"
  #endif
#endif

TEST_F(QuatSimdParityTest, BitExactWithScalarAndInPlace) {
  const mjtNum kQuats[][4] = {
      {1, 0, 0, 0},
      {0, 0, 0, 0},
      {-0.0, 0.0, -0.0, 0.0},
      {1e-16, -2e-16, 3e-16, -1e-16},
      {0, 1, 0, 0},
      {0, 0, 0, 1},
      {0.5, -0.5, 0.5, -0.5},
      {0.7312, -0.4189, 0.2951, 0.4493},
      {-0.3104, 0.8127, -0.1945, 0.4521},
      {1.723, -2.419, 0.881, -0.337},
  };

  for (const auto& qa : kQuats) {
    // copy4 & normalize4
    mjtNum ref_n[4], mju_n[4], cpy_u[4];
    std::memcpy(ref_n, qa, sizeof(ref_n));
    std::memcpy(mju_n, qa, sizeof(mju_n));
    mju_copy4(cpy_u, qa);
    EXPECT_EQ(std::memcmp(cpy_u, qa, sizeof(cpy_u)), 0);

    mjtNum nr = ScalarNormalize4(ref_n);
    mjtNum nu = mju_normalize4(mju_n);
    EXPECT_EQ(std::memcmp(&nu, &nr, sizeof(mjtNum)), 0);
    EXPECT_EQ(std::memcmp(mju_n, ref_n, sizeof(ref_n)), 0);

    // negQuat (out-of-place and in-place)
    mjtNum neg_r[4], neg_u[4], neg_ip[4];
    ScalarNegQuat(neg_r, qa);
    mju_negQuat(neg_u, qa);
    std::memcpy(neg_ip, qa, sizeof(neg_ip));
    mju_negQuat(neg_ip, neg_ip);
    EXPECT_EQ(std::memcmp(neg_u, neg_r, sizeof(neg_r)), 0);
    EXPECT_EQ(std::memcmp(neg_ip, neg_r, sizeof(neg_r)), 0);

    // quat2Mat (out-of-place and in-place)
    mjtNum mat_r[9], mat_u[9], mat_i[9], mat_ip[9] = {0};
    ScalarQuat2Mat(mat_r, qa);
    mju_quat2Mat(mat_u, qa);
    mji_quat2Mat(mat_i, qa);
    std::memcpy(mat_ip, qa, sizeof(qa));
    mju_quat2Mat(mat_ip, mat_ip);
    EXPECT_EQ(std::memcmp(mat_u, mat_r, sizeof(mat_r)), 0);
    EXPECT_EQ(std::memcmp(mat_i, mat_r, sizeof(mat_r)), 0);
    EXPECT_EQ(std::memcmp(mat_ip, mat_r, sizeof(mat_r)), 0);

    for (const auto& qb : kQuats) {
      // mulQuat (out-of-place and both in-place aliasings)
      mjtNum mq_r[4], mq_u[4], mq_i[4], mq_ipa[4], mq_ipb[4];
      ScalarMulQuat(mq_r, qa, qb);
      mju_mulQuat(mq_u, qa, qb);
      mji_mulQuat(mq_i, qa, qb);
      std::memcpy(mq_ipa, qa, sizeof(mq_ipa));
      mju_mulQuat(mq_ipa, mq_ipa, qb);
      std::memcpy(mq_ipb, qb, sizeof(mq_ipb));
      mju_mulQuat(mq_ipb, qa, mq_ipb);
      EXPECT_EQ(std::memcmp(mq_u, mq_r, sizeof(mq_r)), 0);
      EXPECT_EQ(std::memcmp(mq_i, mq_r, sizeof(mq_r)), 0);
      EXPECT_EQ(std::memcmp(mq_ipa, mq_r, sizeof(mq_r)), 0);
      EXPECT_EQ(std::memcmp(mq_ipb, mq_r, sizeof(mq_r)), 0);

      // mulQuatAxis (out-of-place and in-place)
      const mjtNum axis[3] = {qb[1], qb[2], qb[3]};
      mjtNum ma_r[4], ma_u[4], ma_ip[4];
      ScalarMulQuatAxis(ma_r, qa, axis);
      mju_mulQuatAxis(ma_u, qa, axis);
      std::memcpy(ma_ip, qa, sizeof(ma_ip));
      mju_mulQuatAxis(ma_ip, ma_ip, axis);
      EXPECT_EQ(std::memcmp(ma_u, ma_r, sizeof(ma_r)), 0);
      EXPECT_EQ(std::memcmp(ma_ip, ma_r, sizeof(ma_r)), 0);
    }
  }
}

TEST_F(MulQuatTest, PoseOperationsInPlace) {
  const mjtNum pos1[3] = {10, 20, 30};
  const mjtNum pos2[3] = {1, 0, 0};
  const mjtNum s = mju_sqrt(0.5);
  const mjtNum quat1[4] = {s, 0, 0, s};
  const mjtNum quat2[4] = {s, 0, 0, s};

  mjtNum expected_pos[3], expected_quat[4];
  mju_mulPose(expected_pos, expected_quat, pos1, quat1, pos2, quat2);

  // mju_mulPose in-place with first pose
  mjtNum inplace_pos1[3] = {pos1[0], pos1[1], pos1[2]};
  mjtNum inplace_quat1[4] = {quat1[0], quat1[1], quat1[2], quat1[3]};
  mju_mulPose(inplace_pos1, inplace_quat1, inplace_pos1, inplace_quat1, pos2,
              quat2);
  EXPECT_THAT(inplace_pos1, Pointwise(MjNear(1e-12, 1e-5), expected_pos));
  EXPECT_THAT(inplace_quat1, Pointwise(MjNear(1e-12, 1e-5), expected_quat));

  // mju_mulPose in-place with second pose
  mjtNum inplace_pos2[3] = {pos2[0], pos2[1], pos2[2]};
  mjtNum inplace_quat2[4] = {quat2[0], quat2[1], quat2[2], quat2[3]};
  mju_mulPose(inplace_pos2, inplace_quat2, pos1, quat1, inplace_pos2,
              inplace_quat2);
  EXPECT_THAT(inplace_pos2, Pointwise(MjNear(1e-12, 1e-5), expected_pos));
  EXPECT_THAT(inplace_quat2, Pointwise(MjNear(1e-12, 1e-5), expected_quat));

  // mju_negPose in-place
  mjtNum expected_neg_pos[3], expected_neg_quat[4];
  mju_negPose(expected_neg_pos, expected_neg_quat, pos1, quat1);
  mjtNum inplace_neg_pos[3] = {pos1[0], pos1[1], pos1[2]};
  mjtNum inplace_neg_quat[4] = {quat1[0], quat1[1], quat1[2], quat1[3]};
  mju_negPose(inplace_neg_pos, inplace_neg_quat, inplace_neg_pos,
              inplace_neg_quat);
  EXPECT_THAT(inplace_neg_pos,
              Pointwise(MjNear(1e-12, 1e-5), expected_neg_pos));
  EXPECT_THAT(inplace_neg_quat,
              Pointwise(MjNear(1e-12, 1e-5), expected_neg_quat));

  // mju_trnVecPose in-place with pos and vec
  mjtNum expected_trn[3];
  mju_trnVecPose(expected_trn, pos1, quat1, pos2);
  mjtNum inplace_trn_pos[3] = {pos1[0], pos1[1], pos1[2]};
  mju_trnVecPose(inplace_trn_pos, inplace_trn_pos, quat1, pos2);
  EXPECT_THAT(inplace_trn_pos, Pointwise(MjNear(1e-12, 1e-5), expected_trn));
}

using MakeFrameTest = MujocoTest;

// Verifies that a 3x3 row-major frame is right-handed orthonormal.
void ExpectOrthonormalFrame(const mjtNum frame[9], mjtNum tol) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      mjtNum expected = (i == j) ? 1 : 0;
      EXPECT_NEAR(mju_dot3(frame + 3 * i, frame + 3 * j), expected, tol);
    }
  }
  mjtNum cross[3];
  mju_cross(cross, frame, frame + 3);
  EXPECT_NEAR(mju_dot3(cross, frame + 6), 1, tol);
}

TEST_F(MakeFrameTest, ParallelAndNearParallelOrthonormal) {
  const mjtNum ortho_tol = MjTol(1e-12, 1e-6);

  // Standard z- and y-aligned normals keep the (1, 0, 0) fallback tangent.
  const mjtNum axis_normals[][3] = {{0, 0, 1}, {0, 1, 0}};
  for (const auto& n_in : axis_normals) {
    mjtNum frame[9] = {n_in[0], n_in[1], n_in[2], n_in[0], n_in[1],
                       n_in[2], 0,       0,       0};
    mju_makeFrame(frame);
    ExpectOrthonormalFrame(frame, ortho_tol);
    EXPECT_THAT(AsVector(frame + 3, 3),
                Pointwise(MjNear(1e-14, 1e-6), std::vector<mjtNum>{1, 0, 0}));
  }

  // X-aligned normal hits the second (0, 1, 0) fallback branch.
  {
    mjtNum frame[9] = {1, 0, 0, 1, 0, 0, 0, 0, 0};
    mju_makeFrame(frame);
    ExpectOrthonormalFrame(frame, ortho_tol);
    EXPECT_THAT(AsVector(frame + 3, 3),
                Pointwise(MjNear(1e-14, 1e-6), std::vector<mjtNum>{0, 1, 0}));
  }

  // Exact-parallel tilted normal projects the (1, 0, 0) fallback onto the
  // plane.
  {
    mjtNum frame[9] = {1, 1, 1, 1, 1, 1, 0, 0, 0};
    mju_normalize3(frame);
    mju_normalize3(frame + 3);
    mju_makeFrame(frame);
    ExpectOrthonormalFrame(frame, ortho_tol);
    mjtNum expected_y[3] = {2, -1, -1};
    mju_normalize3(expected_y);
    EXPECT_THAT(AsVector(frame + 3, 3),
                Pointwise(MjNear(1e-14, 1e-6), AsVector(expected_y, 3)));
  }

  // Near-parallel tilted hint must stay orthonormal in both precisions.
  mjtNum near_frame[9] = {static_cast<mjtNum>(0.4),
                          static_cast<mjtNum>(0.3),
                          static_cast<mjtNum>(0.866),
                          static_cast<mjtNum>(0.401),
                          static_cast<mjtNum>(0.3),
                          static_cast<mjtNum>(0.866),
                          0,
                          0,
                          0};
  mju_normalize3(near_frame);
  mju_normalize3(near_frame + 3);
  mju_makeFrame(near_frame);
  ExpectOrthonormalFrame(near_frame, ortho_tol);
}

using CrossTest = MujocoTest;

TEST_F(CrossTest, KnownValue) {
  const mjtNum a[3] = {1, 2, 3};
  const mjtNum b[3] = {4, 5, 6};
  const mjtNum expected[3] = {-3, 6, -3};

  mjtNum res[3];
  mju_cross(res, a, b);
  EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected));
}

using SubQuatTest = MujocoTest;

TEST_F(SubQuatTest, KnownRotation) {
  const mjtNum qa[4] = {1, 0, 0, 0};
  const mjtNum s = mju_sqrt(0.5);
  const mjtNum qb[4] = {s, 0, 0, s};  // 90 degree rotation about z
  const mjtNum expected[3] = {0, 0, -mjPI / 2};

  mjtNum res[3];
  mju_subQuat(res, qa, qb);
  EXPECT_THAT(res, Pointwise(MjNear(1e-15, 1e-6), expected));
}

TEST_F(SubQuatTest, InverseRelation) {
  const mjtNum qa[4] = {0.5, 0.5, 0.5, 0.5};
  const mjtNum s = mju_sqrt(0.5);
  const mjtNum qb[4] = {s, 0, s, 0};

  mjtNum res[3];
  mju_subQuat(res, qa, qb);

  // rotating qb by res in its local frame recovers qa
  mjtNum quat[4] = {qb[0], qb[1], qb[2], qb[3]};
  mju_quatIntegrate(quat, res, 1);
  EXPECT_THAT(quat, Pointwise(MjNear(1e-12, 1e-5), qa));
}

TEST_F(SubQuatTest, EqualQuaternions) {
  const mjtNum quat[4] = {0.5, -0.5, 0.5, -0.5};

  mjtNum res[3];
  mju_subQuat(res, quat, quat);
  EXPECT_THAT(res, Pointwise(MjNear(0, 0), {0, 0, 0}));
}

using Mat2QuatTest = MujocoTest;

TEST_F(Mat2QuatTest, Branches) {
  // the four quaternions select the four branches of mju_mat2Quat
  const mjtNum quats[4][4] = {
      {1, 0, 0, 0},
      {0.1, 0.9, 0.2, 0.3},
      {0.1, 0.2, 0.9, 0.3},
      {0.1, 0.2, 0.3, 0.9},
  };

  for (const auto& q : quats) {
    mjtNum quat[4] = {q[0], q[1], q[2], q[3]};
    mju_normalize4(quat);

    mjtNum mat[9], res[4];
    mju_quat2Mat(mat, quat);
    mju_mat2Quat(res, mat);
    EXPECT_THAT(res, Pointwise(MjNear(1e-15, 1e-6), quat));
  }
}

using DerivQuatTest = MujocoTest;

TEST_F(DerivQuatTest, KnownValue) {
  const mjtNum quat[4] = {0.5, 0.5, 0.5, 0.5};
  const mjtNum vel[3] = {1, 2, 3};
  const mjtNum expected[4] = {-1.5, 0, 1, 0.5};

  mjtNum res[4];
  mju_derivQuat(res, quat, vel);
  EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected));
}

TEST_F(DerivQuatTest, IsTangent) {
  const mjtNum quat[4] = {0.5, 0.5, 0.5, 0.5};
  const mjtNum vel[3] = {0.3, -0.7, 1.1};

  mjtNum res[4];
  mju_derivQuat(res, quat, vel);
  EXPECT_NEAR(mju_dot(quat, res, 4), 0, MjTol(1e-14, 1e-7));
}

TEST_F(DerivQuatTest, ZeroVelocityGivesZeroDerivative) {
  mjtNum quat[4] = {0.5, 0.5, -0.5, 0.5};
  mjtNum vel[3] = {0, 0, 0};
  mjtNum res[4] = {1, 1, 1, 1};
  mju_derivQuat(res, quat, vel);
  EXPECT_THAT(AsVector(res, 4), ElementsAre(0, 0, 0, 0));
}

TEST_F(DerivQuatTest, IdentityQuatGivesHalfVelocity) {
  mjtNum quat[4] = {1, 0, 0, 0};
  mjtNum vel[3] = {0.5, -1, 2};
  mjtNum res[4];
  mju_derivQuat(res, quat, vel);
  EXPECT_THAT(AsVector(res, 4), ElementsAre(0, 0.25, -0.5, 1));
}

TEST_F(DerivQuatTest, MatchesQuaternionProduct) {
  // vel is the angular velocity in the global frame, so the derivative of
  // quat is 0.5 * (0, vel) * quat
  mjtNum quat[4] = {0.3, -0.5, 0.7, 0.1};
  mju_normalize4(quat);
  mjtNum vel[3] = {1.5, -0.25, 0.75};
  mjtNum velquat[4] = {0, vel[0], vel[1], vel[2]};
  mjtNum res[4], expected[4];
  mju_derivQuat(res, quat, vel);
  mju_mulQuat(expected, velquat, quat);
  mju_scl(expected, expected, 0.5, 4);
  const mjtNum tol = MjTol(1e-15, 1e-6);
  for (int i = 0; i < 4; i++) {
    EXPECT_NEAR(res[i], expected[i], tol);
  }
}

TEST_F(DerivQuatTest, MatchesFiniteDifferenceOfQuatIntegrate) {
  mjtNum quat[4] = {0.9, 0.1, -0.3, 0.2};
  mju_normalize4(quat);
  mjtNum vel[3] = {-0.6, 1.1, 0.4};
  mjtNum res[4];
  mju_derivQuat(res, quat, vel);

  // mju_quatIntegrate takes the angular velocity in the local frame, so
  // rotate the global-frame vel into the frame of quat first
  mjtNum negquat[4], localvel[3];
  mju_negQuat(negquat, quat);
  mju_rotVecQuat(localvel, vel, negquat);

  // central difference of mju_quatIntegrate
  const mjtNum h = MjEps(1e-6, 1e-2);
  mjtNum plus[4] = {quat[0], quat[1], quat[2], quat[3]};
  mjtNum minus[4] = {quat[0], quat[1], quat[2], quat[3]};
  mju_quatIntegrate(plus, localvel, h);
  mju_quatIntegrate(minus, localvel, -h);
  const mjtNum tol = MjTol(1e-8, 1e-3);
  for (int i = 0; i < 4; i++) {
    EXPECT_NEAR(res[i], (plus[i] - minus[i]) / (2 * h), tol);
  }
}

using QuatZ2VecTest = MujocoTest;

TEST_F(QuatZ2VecTest, Degenerate) {
  const mjtNum zero[3] = {0, 0, 0};
  const mjtNum z[3] = {0, 0, 1};
  const mjtNum neg_z[3] = {0, 0, -1};
  const mjtNum x[3] = {1, 0, 0};
  const mjtNum s = mju_sqrt(0.5);

  mjtNum quat[4];
  mju_quatZ2Vec(quat, zero);
  EXPECT_THAT(quat, Pointwise(MjNear(0, 0), {1, 0, 0, 0}));

  mju_quatZ2Vec(quat, z);
  EXPECT_THAT(quat, Pointwise(MjNear(0, 0), {1, 0, 0, 0}));

  mju_quatZ2Vec(quat, neg_z);
  EXPECT_THAT(quat, Pointwise(MjNear(0, 0), {0, 1, 0, 0}));

  const mjtNum expected_x[4] = {s, 0, s, 0};
  mju_quatZ2Vec(quat, x);
  EXPECT_THAT(quat, Pointwise(MjNear(1e-15, 1e-6), expected_x));
}

TEST_F(QuatZ2VecTest, General) {
  const mjtNum vec[3] = {1, 2, 3};
  const mjtNum z[3] = {0, 0, 1};

  mjtNum vec_normalized[3] = {vec[0], vec[1], vec[2]};
  mju_normalize3(vec_normalized);

  mjtNum quat[4], rotated[3];
  mju_quatZ2Vec(quat, vec);
  mju_rotVecQuat(rotated, z, quat);
  EXPECT_THAT(rotated, Pointwise(MjNear(1e-15, 1e-7), vec_normalized));
  EXPECT_NEAR(mju_norm(quat, 4), 1, MjTol(1e-14, 1e-6));
}

using MulInertVecTest = MujocoTest;

TEST_F(MulInertVecTest, PureMass) {
  const mjtNum inertia[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 2.5};
  const mjtNum vec[6] = {1, 2, 3, 4, 5, 6};
  const mjtNum expected[6] = {0, 0, 0, 10, 12.5, 15};

  mjtNum res[6];
  mju_mulInertVec(res, inertia, vec);
  EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected));
}

TEST_F(MulInertVecTest, FullMatrix) {
  const mjtNum inertia[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
  const mjtNum vec[6] = {0.3, -0.7, 1.1, 2.0, -1.0, 0.5};

  // dense form of the 6x6 inertia matrix
  // clang-format off
  const mjtNum mat[36] = {
      1, 4, 5, 0, -9, 8,
      4, 2, 6, 9, 0, -7,
      5, 6, 3, -8, 7, 0,
      0, 9, -8, 10, 0, 0,
      -9, 0, 7, 0, 10, 0,
      8, -7, 0, 0, 0, 10,
  };
  // clang-format on

  mjtNum expected[6] = {0};
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      expected[i] += mat[6 * i + j] * vec[j];
    }
  }

  mjtNum res[6];
  mju_mulInertVec(res, inertia, vec);
  EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected));
}

using TransformSpatialTest = MujocoTest;

TEST_F(TransformSpatialTest, Translation) {
  const mjtNum oldpos[3] = {0, 0, 0};
  const mjtNum newpos[3] = {1, 2, 3};
  const mjtNum vec[6] = {1, 0, 0, 4, 5, 6};
  const mjtNum identity[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  const mjtNum expected[2][6] = {
      {1, 0, 0, 4, 2, 8},   // motion
      {4, -6, 3, 4, 5, 6},  // force
  };

  for (int flg_force : {0, 1}) {
    mjtNum res[6];
    mju_transformSpatial(res, vec, flg_force, newpos, oldpos, nullptr);
    EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected[flg_force]));

    // an identity rotation is equivalent to omitting the rotation
    mju_transformSpatial(res, vec, flg_force, newpos, oldpos, identity);
    EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected[flg_force]));
  }
}

TEST_F(TransformSpatialTest, Rotation) {
  const mjtNum pos[3] = {0, 0, 0};
  const mjtNum vec[6] = {1, 2, 3, 4, 5, 6};
  const mjtNum expected[6] = {2, -1, 3, 5, -4, 6};

  // new frame axes expressed in the old frame: 90 degree rotation about z
  const mjtNum rot_z90[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};

  // a pure rotation acts identically on motion and force vectors
  for (int flg_force : {0, 1}) {
    mjtNum res[6];
    mju_transformSpatial(res, vec, flg_force, pos, pos, rot_z90);
    EXPECT_THAT(res, Pointwise(MjNear(1e-12, 1e-5), expected));
  }
}

TEST_F(TransformSpatialTest, RoundTrip) {
  const mjtNum oldpos[3] = {1, -2, 3};
  const mjtNum newpos[3] = {4, 5, -6};
  const mjtNum vec[6] = {1, 2, 3, 4, 5, 6};
  const mjtNum rot_z90[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
  const mjtNum rot_z90_t[9] = {0, 1, 0, -1, 0, 0, 0, 0, 1};
  const mjtNum zero[3] = {0, 0, 0};

  // position of the old frame origin, expressed in the new frame
  mjtNum shift[3], oldpos_in_new[3];
  mju_sub3(shift, oldpos, newpos);
  mju_mulMatTVec3(oldpos_in_new, rot_z90, shift);

  for (int flg_force : {0, 1}) {
    // transform to the new frame and back
    mjtNum res[6], back[6];
    mju_transformSpatial(res, vec, flg_force, newpos, oldpos, rot_z90);
    mju_transformSpatial(back, res, flg_force, oldpos_in_new, zero, rot_z90_t);
    EXPECT_THAT(back, Pointwise(MjNear(1e-12, 1e-5), vec));
  }
}

TEST_F(TransformSpatialTest, PowerInvariance) {
  const mjtNum oldpos[3] = {1, -2, 3};
  const mjtNum newpos[3] = {4, 5, -6};
  const mjtNum motion[6] = {1, 2, 3, 4, 5, 6};
  const mjtNum force[6] = {-3, 2, 5, 7, -11, 13};

  // new frame axes expressed in the old frame: 90 and 45 degrees about z
  const mjtNum c = mju_sqrt(0.5);
  const mjtNum rots[2][9] = {
      {0, -1, 0, 1, 0, 0, 0, 0, 1},
      {c, -c, 0, c, c, 0, 0, 0, 1},
  };

  for (const auto& rot : rots) {
    mjtNum motion_new[6], force_new[6];
    mju_transformSpatial(motion_new, motion, /*flg_force=*/0, newpos, oldpos,
                         rot);
    mju_transformSpatial(force_new, force, /*flg_force=*/1, newpos, oldpos,
                         rot);
    EXPECT_NEAR(mju_dot(force_new, motion_new, 6), mju_dot(force, motion, 6),
                MjTol(1e-12, 1e-4));
  }
}

using AxisAngle2QuatTest = MujocoTest;

TEST_F(AxisAngle2QuatTest, OverlapAndInPlace) {
  auto eq = [](const mjtNum* a, const mjtNum* b, int n) {
    return std::memcmp(a, b, n * sizeof(mjtNum)) == 0;
  };

  // mju_axisAngle2Quat with res overlapping axis (including res == axis)
  const mjtNum axis[3] = {0.2672612419124244, -0.5345224838248488,
                          0.8017837257372732};
  for (mjtNum angle : {mjtNum(0.0), mjtNum(1.1)}) {
    mjtNum qref[4];
    mju_axisAngle2Quat(qref, axis, angle);
    for (int off : {-3, -2, -1, 0, 1, 2}) {
      mjtNum buf[10] = {0};
      mju_copy3(buf + 3, axis);
      mju_axisAngle2Quat(buf + 3 + off, buf + 3, angle);
      EXPECT_TRUE(eq(buf + 3 + off, qref, 4))
          << "axisAngle2Quat angle=" << angle << " off=" << off;
    }
  }
}

using CrossMotionForceTest = MujocoTest;

TEST_F(CrossMotionForceTest, DisjointInPlaceAndOverlap) {
  auto eq = [](const mjtNum* a, const mjtNum* b, int n) {
    return std::memcmp(a, b, n * sizeof(mjtNum)) == 0;
  };

  const mjtNum vel[6] = {1.5, -2.25, 3.75, -4.5, 5.125, -6.5};
  const mjtNum v[6] = {-0.75, 2.5, -1.25, 3.5, -2.0, 4.25};
  const mjtNum f[6] = {2.25, -3.5, 1.75, -5.0, 0.625, 3.125};

  // disjoint reference against 3D cross products
  mjtNum ref_m[6], ref_f[6];
  mju_crossMotion(ref_m, vel, v);
  mju_crossForce(ref_f, vel, f);

  mjtNum exp_m[6], exp_f[6], tmp[3];
  mju_cross(exp_m, vel, v);
  mju_cross(exp_m + 3, vel, v + 3);
  mju_cross(tmp, vel + 3, v);
  mju_addTo3(exp_m + 3, tmp);
  EXPECT_THAT(ref_m, Pointwise(MjNear(1e-12, 1e-5), exp_m));

  mju_cross(exp_f, vel, f);
  mju_cross(tmp, vel + 3, f + 3);
  mju_addTo3(exp_f, tmp);
  mju_cross(exp_f + 3, vel, f + 3);
  EXPECT_THAT(ref_f, Pointwise(MjNear(1e-12, 1e-5), exp_f));

  // duality: <vel x* f, v> == -<f, vel x v>
  EXPECT_NEAR(mju_dot(ref_f, v, 6), -mju_dot(f, ref_m, 6), MjTol(1e-12, 1e-4));

  // in-place and shifted overlap with either input matches disjoint bit-for-bit
  for (int off : {-5, -3, -1, 0, 1, 3, 5}) {
    mjtNum buf[18] = {0};
    mju_copy(buf + 6, vel, 6);
    mju_crossMotion(buf + 6 + off, buf + 6, v);
    EXPECT_TRUE(eq(buf + 6 + off, ref_m, 6)) << "crossMotion vel off=" << off;

    mju_copy(buf + 6, v, 6);
    mju_crossMotion(buf + 6 + off, vel, buf + 6);
    EXPECT_TRUE(eq(buf + 6 + off, ref_m, 6)) << "crossMotion v off=" << off;

    mju_copy(buf + 6, vel, 6);
    mju_crossForce(buf + 6 + off, buf + 6, f);
    EXPECT_TRUE(eq(buf + 6 + off, ref_f, 6)) << "crossForce vel off=" << off;

    mju_copy(buf + 6, f, 6);
    mju_crossForce(buf + 6 + off, vel, buf + 6);
    EXPECT_TRUE(eq(buf + 6 + off, ref_f, 6)) << "crossForce f off=" << off;
  }

  // self-overlap (vel == v / f, res == vel)
  mjtNum self_m_ref[6], self_f_ref[6], self_m[6], self_f[6];
  mju_crossMotion(self_m_ref, vel, vel);
  mju_crossForce(self_f_ref, vel, vel);
  mju_copy(self_m, vel, 6);
  mju_copy(self_f, vel, 6);
  mju_crossMotion(self_m, self_m, self_m);
  mju_crossForce(self_f, self_f, self_f);
  EXPECT_TRUE(eq(self_m, self_m_ref, 6));
  EXPECT_TRUE(eq(self_f, self_f_ref, 6));
}

}  // namespace
}  // namespace mujoco
