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

// Tests for engine/engine_core_smooth.c.

#include "src/engine/engine_core_smooth.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "absl/types/span.h"
#include <mujoco/mjmodel.h>
#include <mujoco/mjxmacro.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_util_misc.h"
#include "src/engine/engine_util_sparse.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::string;
using ::std::vector;
using ::testing::Each;
using ::testing::ElementsAre;
using ::testing::HasSubstr;
using ::testing::IsEmpty;
using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::Pointwise;
using CoreSmoothTest = MujocoTest;

constexpr bool EndsWith(std::string_view str, std::string_view suffix) {
  return str.size() >= suffix.size() &&
         str.substr(str.size() - suffix.size()) == suffix;
}

// mjData values corresponding to the world body should be zero or identity
TEST_F(CoreSmoothTest, MjDataWorldBodyValuesAreInitialized) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag gravity="disable"/>
    </option>
    <worldbody/>
    <sensor>
      <subtreelinvel body="world"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_resetDataDebug(model.get(), data.get(), 'd');
  mj_forward(model.get(), data.get());
  mj_rnePostConstraint(model.get(), data.get());

  {
#define X(type, name, d0, d1)                                               \
  if constexpr (std::string_view(#d0) == "nbody") {                         \
    absl::Span<type> values(data->name, model->d0 * d1);                    \
    if constexpr (EndsWith(#name, "quat")) {                                \
      EXPECT_THAT(values, ElementsAre(1, 0, 0, 0)) << #name;                \
    } else if constexpr (EndsWith(#name, "mat")) {                          \
      EXPECT_THAT(values, ElementsAre(1, 0, 0, 0, 1, 0, 0, 0, 1)) << #name; \
    } else if constexpr (std::string_view(#type) == "mjtNum") {             \
      EXPECT_THAT(values, Each(MjNear(0.0, 1e-7, 1e-7))) << #name;          \
    }                                                                       \
  }
    MJDATA_POINTERS
#undef X
  }
}

// --------------------------- mj_kinematics -----------------------------------

TEST_F(CoreSmoothTest, MjKinematicsWorldXipos) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_resetDataDebug(model.get(), data.get(), 'd');
  mj_kinematics(model.get(), data.get());
  EXPECT_THAT(AsVector(&data->xipos[0], 3), ElementsAre(0, 0, 0));
}

// Verify mj_kinematics1 fast paths (zero jnt_pos and near-unit quat) are
// bit-exact against the unoptimized reference, including signed zeros.
TEST_F(CoreSmoothTest, MjKinematics1BitExactFastPaths) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="free_b" pos="0 0 1">
        <freejoint/>
        <geom size="0.1"/>
        <body name="hinge_zero_pos" pos="0 0 0">
          <joint type="hinge" pos="0 0 0" axis="0 1 0"/>
          <geom size="0.1"/>
          <body name="hinge_nz_pos" pos="0.1 -0.2 0.3">
            <joint type="hinge" pos="0.05 -0.03 0.08" axis="1 0 0"/>
            <joint type="hinge" pos="0 0 0" axis="0 0 1"/>
            <geom size="0.1"/>
          </body>
        </body>
        <body name="ball_b" pos="-0.2 0.1 0.0">
          <joint type="ball" pos="0 0 0"/>
          <geom size="0.1"/>
          <body name="ball_nz" pos="0.1 0 0">
            <joint type="ball" pos="0.02 0.04 -0.06"/>
            <geom size="0.1"/>
          </body>
        </body>
        <body name="slide_b" pos="0 0 0">
          <joint type="slide" pos="0 0 0" axis="0 0 1"/>
          <geom size="0.1"/>
        </body>
      </body>
      <body name="mocap_b" mocap="true" pos="0 0 0">
        <geom size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  auto ref_rot_vec_quat = [](mjtNum res[3], const mjtNum vec[3],
                             const mjtNum q[4]) {
    mjtNum tmp[3] = {
        q[0] * vec[0] + q[2] * vec[2] - q[3] * vec[1],
        q[0] * vec[1] + q[3] * vec[0] - q[1] * vec[2],
        q[0] * vec[2] + q[1] * vec[1] - q[2] * vec[0],
    };
    res[0] = vec[0] + 2 * (q[2] * tmp[2] - q[3] * tmp[1]);
    res[1] = vec[1] + 2 * (q[3] * tmp[0] - q[1] * tmp[2]);
    res[2] = vec[2] + 2 * (q[1] * tmp[1] - q[2] * tmp[0]);
  };

  auto ref_normalize4 = [](mjtNum vec[4]) {
    mjtNum norm = mju_sqrt((vec[0] * vec[0] + vec[1] * vec[1]) +
                           (vec[2] * vec[2] + vec[3] * vec[3]));
    if (norm < mjMINVAL) {
      vec[0] = 1;
      vec[1] = vec[2] = vec[3] = 0;
    } else if (mju_abs(norm - 1) > mjMINVAL) {
      mjtNum inv = 1 / norm;
      for (int k = 0; k < 4; ++k) vec[k] *= inv;
    }
    return norm;
  };

  auto check_bit_exact = [&](const mjModel* m, mjData* d) {
    // Run baseline mj_kinematics1 reference into separate arrays.
    int nbody = m->nbody;
    int njnt = m->njnt;
    std::vector<mjtNum> rxpos(3 * nbody, 0), rxquat(4 * nbody, 0),
        rxmat(9 * nbody, 0), rxanchor(3 * njnt, 0), rxaxis(3 * njnt, 0);
    rxquat[0] = 1;
    rxmat[0] = rxmat[4] = rxmat[8] = 1;
    for (int i = 1; i < nbody; ++i) {
      mjtNum xpos[3], xquat[4];
      int jntadr = m->body_jntadr[i];
      int jntnum = m->body_jntnum[i];
      if (jntnum == 1 && m->jnt_type[jntadr] == mjJNT_FREE) {
        int qadr = m->jnt_qposadr[jntadr];
        mju_copy3(xpos, d->qpos + qadr);
        mju_copy4(xquat, d->qpos + qadr + 3);
        ref_normalize4(xquat);
        mju_copy3(rxanchor.data() + 3 * jntadr, xpos);
        mju_copy3(rxaxis.data() + 3 * jntadr, m->jnt_axis + 3 * jntadr);
      } else {
        int pid = m->body_parentid[i];
        const mjtNum *bodypos, *bodyquat;
        mjtNum quat[4];
        if (m->body_mocapid[i] >= 0) {
          bodypos = d->mocap_pos + 3 * m->body_mocapid[i];
          mju_copy4(quat, d->mocap_quat + 4 * m->body_mocapid[i]);
          ref_normalize4(quat);
          bodyquat = quat;
        } else {
          bodypos = m->body_pos + 3 * i;
          bodyquat = m->body_quat + 4 * i;
        }
        if (pid) {
          mju_mulMatVec3(xpos, rxmat.data() + 9 * pid, bodypos);
          mju_addTo3(xpos, rxpos.data() + 3 * pid);
          mju_mulQuat(xquat, rxquat.data() + 4 * pid, bodyquat);
        } else {
          mju_copy3(xpos, bodypos);
          mju_copy4(xquat, bodyquat);
        }
        mjtNum xanchor[3], xaxis[3];
        for (int j = 0; j < jntnum; ++j) {
          int jid = jntadr + j;
          int qadr = m->jnt_qposadr[jid];
          mjtJoint jtype = static_cast<mjtJoint>(m->jnt_type[jid]);
          ref_rot_vec_quat(xaxis, m->jnt_axis + 3 * jid, xquat);
          ref_rot_vec_quat(xanchor, m->jnt_pos + 3 * jid, xquat);
          mju_addTo3(xanchor, xpos);
          if (jtype == mjJNT_SLIDE) {
            mju_addToScl3(xpos, xaxis, d->qpos[qadr] - m->qpos0[qadr]);
          } else {
            mjtNum qloc[4];
            if (jtype == mjJNT_BALL) {
              mju_copy4(qloc, d->qpos + qadr);
              ref_normalize4(qloc);
            } else {
              mju_axisAngle2Quat(qloc, m->jnt_axis + 3 * jid,
                                 d->qpos[qadr] - m->qpos0[qadr]);
            }
            mju_mulQuat(xquat, xquat, qloc);
            mjtNum vec[3];
            ref_rot_vec_quat(vec, m->jnt_pos + 3 * jid, xquat);
            mju_sub3(xpos, xanchor, vec);
          }
          mju_copy3(rxanchor.data() + 3 * jid, xanchor);
          mju_copy3(rxaxis.data() + 3 * jid, xaxis);
        }
      }
      ref_normalize4(xquat);
      mju_copy4(rxquat.data() + 4 * i, xquat);
      mju_copy3(rxpos.data() + 3 * i, xpos);
      mju_quat2Mat(rxmat.data() + 9 * i, xquat);
    }

    mj_kinematics(m, d);
    EXPECT_EQ(std::memcmp(d->xpos, rxpos.data(), 3 * nbody * sizeof(mjtNum)),
              0);
    EXPECT_EQ(std::memcmp(d->xquat, rxquat.data(), 4 * nbody * sizeof(mjtNum)),
              0);
    EXPECT_EQ(std::memcmp(d->xmat, rxmat.data(), 9 * nbody * sizeof(mjtNum)),
              0);
    EXPECT_EQ(
        std::memcmp(d->xanchor, rxanchor.data(), 3 * njnt * sizeof(mjtNum)), 0);
    EXPECT_EQ(std::memcmp(d->xaxis, rxaxis.data(), 3 * njnt * sizeof(mjtNum)),
              0);
  };

  // Case 1: default qpos (zero angles, unit quats, zero jnt_pos).
  mj_resetData(model.get(), data.get());
  check_bit_exact(model.get(), data.get());

  // Case 2: -0.0 in xpos and xquat with zero hinge angles and +0.0 jnt_pos.
  const mjtNum nz = -static_cast<mjtNum>(0.0);
  data->qpos[0] = nz;
  data->qpos[1] = nz;
  data->qpos[2] = nz;
  data->qpos[3] = static_cast<mjtNum>(1.0);
  data->qpos[4] = nz;
  data->qpos[5] = static_cast<mjtNum>(0.0);
  data->qpos[6] = nz;
  check_bit_exact(model.get(), data.get());

  // Case 3: -0.0 in jnt_pos (must not trigger +0.0 jnt_pos fast path).
  model->jnt_pos[3 * 1 + 0] = nz;
  check_bit_exact(model.get(), data.get());
  model->jnt_pos[3 * 1 + 0] = 0;

  // Case 4: non-unit, near-unit, and zero quats + nonzero angles.
  data->qpos[3] = static_cast<mjtNum>(1.0 + 0.5 * mjMINVAL);
  data->qpos[4] = static_cast<mjtNum>(0.0);
  data->qpos[5] = static_cast<mjtNum>(0.0);
  data->qpos[6] = static_cast<mjtNum>(0.0);
  data->qpos[7] = static_cast<mjtNum>(0.3);
  data->qpos[8] = static_cast<mjtNum>(-0.4);
  data->qpos[9] = static_cast<mjtNum>(0.0);
  // Non-unit ball quat and zero mocap quat.
  data->qpos[10] = static_cast<mjtNum>(0.5);
  data->qpos[11] = static_cast<mjtNum>(0.5);
  data->qpos[12] = static_cast<mjtNum>(0.5);
  data->qpos[13] = static_cast<mjtNum>(0.6);
  data->mocap_quat[0] = 0;
  data->mocap_quat[1] = 0;
  data->mocap_quat[2] = 0;
  data->mocap_quat[3] = 0;
  check_bit_exact(model.get(), data.get());

  // Case 5: quat just outside 1.5*mjMINVAL threshold.
  data->qpos[3] = static_cast<mjtNum>(1.0 + 2.0 * mjMINVAL);
  data->qpos[4] = static_cast<mjtNum>(0.0);
  data->qpos[5] = static_cast<mjtNum>(0.0);
  data->qpos[6] = static_cast<mjtNum>(0.0);
  check_bit_exact(model.get(), data.get());
}

// Verify mj_kinematics2 inlined local-to-global helper matches the full
// reference bit-for-bit across all mjtSameFrame modes and sleep states.
TEST_F(CoreSmoothTest, MjKinematics2BitExact) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom name="g_world" size="0.1"/>
      <site name="s_world" pos="0.1 -0.2 0.3" euler="10 20 30"/>
      <body name="b_body" pos="0.2 -0.1 0.5">
        <freejoint/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
        <geom size="0.05"/>
      </body>
      <body name="b_bodyrot" pos="-0.3 0.4 0.5">
        <joint axis="0 1 0"/>
        <inertial pos="0.05 -0.02 0.03" mass="1" diaginertia="0.1 0.1 0.1"/>
        <geom size="0.05"/>
      </body>
      <body name="b_none" pos="0.4 0.2 0.8">
        <freejoint/>
        <inertial pos="0.1 -0.05 0.02" quat="0.7 0.2 -0.3 0.6" mass="1"
                  diaginertia="0.1 0.2 0.3"/>
        <geom name="g_none" pos="0.03 0.04 -0.02" quat="0.6 0.3 0.5 -0.4"
              size="0.05"/>
        <geom name="g_body" size="0.05"/>
        <geom name="g_bodyrot" pos="0.07 -0.01 0.02" size="0.05"/>
        <geom name="g_inertia" pos="0.1 -0.05 0.02" quat="0.7 0.2 -0.3 0.6"
              size="0.05"/>
        <geom name="g_inertiarot" pos="-0.04 0.06 0.01" quat="0.7 0.2 -0.3 0.6"
              size="0.05"/>
        <site name="s_none" pos="-0.02 0.03 0.05" quat="0.5 -0.4 0.3 0.7"/>
        <site name="s_body"/>
        <site name="s_bodyrot" pos="0.01 -0.06 0.04"/>
        <site name="s_inertia" pos="0.1 -0.05 0.02" quat="0.7 0.2 -0.3 0.6"/>
        <site name="s_inertiarot" pos="0.08 0.02 -0.03"
              quat="0.7 0.2 -0.3 0.6"/>
      </body>
      <body name="b_asleep" pos="2 0 1" sleep="init">
        <freejoint/>
        <geom size="0.05" pos="0.1 0 0"/>
        <site pos="0.2 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();

  // Confirm all sameframe enum modes are exercised.
  EXPECT_EQ(m->body_sameframe[1], mjSAMEFRAME_BODY);
  EXPECT_EQ(m->body_sameframe[2], mjSAMEFRAME_BODYROT);
  EXPECT_EQ(m->body_sameframe[3], mjSAMEFRAME_NONE);
  EXPECT_EQ(m->geom_sameframe[mj_name2id(m, mjOBJ_GEOM, "g_none")],
            mjSAMEFRAME_NONE);
  EXPECT_EQ(m->geom_sameframe[mj_name2id(m, mjOBJ_GEOM, "g_body")],
            mjSAMEFRAME_BODY);
  EXPECT_EQ(m->geom_sameframe[mj_name2id(m, mjOBJ_GEOM, "g_bodyrot")],
            mjSAMEFRAME_BODYROT);
  EXPECT_EQ(m->geom_sameframe[mj_name2id(m, mjOBJ_GEOM, "g_inertia")],
            mjSAMEFRAME_INERTIA);
  EXPECT_EQ(m->geom_sameframe[mj_name2id(m, mjOBJ_GEOM, "g_inertiarot")],
            mjSAMEFRAME_INERTIAROT);
  EXPECT_EQ(m->site_sameframe[mj_name2id(m, mjOBJ_SITE, "s_none")],
            mjSAMEFRAME_NONE);
  EXPECT_EQ(m->site_sameframe[mj_name2id(m, mjOBJ_SITE, "s_body")],
            mjSAMEFRAME_BODY);
  EXPECT_EQ(m->site_sameframe[mj_name2id(m, mjOBJ_SITE, "s_bodyrot")],
            mjSAMEFRAME_BODYROT);
  EXPECT_EQ(m->site_sameframe[mj_name2id(m, mjOBJ_SITE, "s_inertia")],
            mjSAMEFRAME_INERTIA);
  EXPECT_EQ(m->site_sameframe[mj_name2id(m, mjOBJ_SITE, "s_inertiarot")],
            mjSAMEFRAME_INERTIAROT);

  // Set non-trivial poses (including a negative zero component).
  d->qpos[0] = -mjtNum{0};
  mjtNum q1[4] = {0.8, -0.3, 0.4, 0.2};
  mju_normalize4(q1);
  mju_copy4(d->qpos + 3, q1);
  d->qpos[7] = 0.6;
  mjtNum q3[4] = {0.5, 0.6, -0.2, 0.5};
  mju_normalize4(q3);
  mju_copy4(d->qpos + 11, q3);

  auto ref_l2g = [](const mjtNum* bpos, const mjtNum* bquat, const mjtNum* bmat,
                    const mjtNum* ipos, const mjtNum* iquat, const mjtNum* imat,
                    mjtNum* xpos, mjtNum* xquat, mjtNum* xmat,
                    const mjtNum pos[3], const mjtNum quat[4], int sf) {
    switch (sf) {
      case mjSAMEFRAME_NONE:
      case mjSAMEFRAME_BODYROT:
      case mjSAMEFRAME_INERTIAROT:
        mju_mulMatVec3(xpos, bmat, pos);
        mju_addTo3(xpos, bpos);
        break;
      case mjSAMEFRAME_BODY:
        mju_copy3(xpos, bpos);
        break;
      case mjSAMEFRAME_INERTIA:
        mju_copy3(xpos, ipos);
        break;
    }
    switch (sf) {
      case mjSAMEFRAME_NONE:
        mju_mulQuat(xquat, bquat, quat);
        mju_quat2Mat(xmat, xquat);
        break;
      case mjSAMEFRAME_BODY:
      case mjSAMEFRAME_BODYROT:
        mju_copy4(xquat, bquat);
        mju_copy(xmat, bmat, 9);
        break;
      case mjSAMEFRAME_INERTIA:
      case mjSAMEFRAME_INERTIAROT:
        mju_copy4(xquat, iquat);
        mju_copy(xmat, imat, 9);
        break;
    }
  };

  int nb = m->nbody, ng = m->ngeom, ns = m->nsite;
  auto check_all = [&]() {
    mj_kinematics(m, d);
    std::vector<mjtNum> xipos(d->xipos, d->xipos + 3 * nb);
    std::vector<mjtNum> xiquat(d->xiquat, d->xiquat + 4 * nb);
    std::vector<mjtNum> ximat(d->ximat, d->ximat + 9 * nb);
    std::vector<mjtNum> gpos(d->geom_xpos, d->geom_xpos + 3 * ng);
    std::vector<mjtNum> gquat(d->geom_xquat, d->geom_xquat + 4 * ng);
    std::vector<mjtNum> gmat(d->geom_xmat, d->geom_xmat + 9 * ng);
    std::vector<mjtNum> spos(d->site_xpos, d->site_xpos + 3 * ns);
    std::vector<mjtNum> squat(d->site_xquat, d->site_xquat + 4 * ns);
    std::vector<mjtNum> smat(d->site_xmat, d->site_xmat + 9 * ns);

    std::vector<mjtNum> rxipos(3 * nb, 7.0), rxiquat(4 * nb, 7.0),
        rximat(9 * nb, 7.0);
    std::vector<mjtNum> rgpos(3 * ng, 7.0), rgquat(4 * ng, 7.0),
        rgmat(9 * ng, 7.0);
    std::vector<mjtNum> rspos(3 * ns, 7.0), rsquat(4 * ns, 7.0),
        rsmat(9 * ns, 7.0);
    int sleep_on = mjENABLED(mjENBL_SLEEP);
    for (int i = 1; i < nb; i++) {
      if (sleep_on && d->body_awake[i] != mjS_AWAKE) continue;
      ref_l2g(
          d->xpos + 3 * i, d->xquat + 4 * i, d->xmat + 9 * i,
          rxipos.data() + 3 * i, rxiquat.data() + 4 * i, rximat.data() + 9 * i,
          rxipos.data() + 3 * i, rxiquat.data() + 4 * i, rximat.data() + 9 * i,
          m->body_ipos + 3 * i, m->body_iquat + 4 * i, m->body_sameframe[i]);
      EXPECT_EQ(std::memcmp(xipos.data() + 3 * i, rxipos.data() + 3 * i,
                            3 * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(xiquat.data() + 4 * i, rxiquat.data() + 4 * i,
                            4 * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(ximat.data() + 9 * i, rximat.data() + 9 * i,
                            9 * sizeof(mjtNum)),
                0);
    }
    for (int g = 0; g < ng; g++) {
      int i = m->geom_bodyid[g];
      if (sleep_on && d->body_awake[i] != mjS_AWAKE) continue;
      ref_l2g(d->xpos + 3 * i, d->xquat + 4 * i, d->xmat + 9 * i,
              rxipos.data() + 3 * i, rxiquat.data() + 4 * i,
              rximat.data() + 9 * i, rgpos.data() + 3 * g,
              rgquat.data() + 4 * g, rgmat.data() + 9 * g, m->geom_pos + 3 * g,
              m->geom_quat + 4 * g, m->geom_sameframe[g]);
      EXPECT_EQ(std::memcmp(gpos.data() + 3 * g, rgpos.data() + 3 * g,
                            3 * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(gquat.data() + 4 * g, rgquat.data() + 4 * g,
                            4 * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(gmat.data() + 9 * g, rgmat.data() + 9 * g,
                            9 * sizeof(mjtNum)),
                0);
    }
    for (int s = 0; s < ns; s++) {
      int i = m->site_bodyid[s];
      if (sleep_on && d->body_awake[i] != mjS_AWAKE) continue;
      ref_l2g(d->xpos + 3 * i, d->xquat + 4 * i, d->xmat + 9 * i,
              rxipos.data() + 3 * i, rxiquat.data() + 4 * i,
              rximat.data() + 9 * i, rspos.data() + 3 * s,
              rsquat.data() + 4 * s, rsmat.data() + 9 * s, m->site_pos + 3 * s,
              m->site_quat + 4 * s, m->site_sameframe[s]);
      EXPECT_EQ(std::memcmp(spos.data() + 3 * s, rspos.data() + 3 * s,
                            3 * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(squat.data() + 4 * s, rsquat.data() + 4 * s,
                            4 * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(smat.data() + 9 * s, rsmat.data() + 9 * s,
                            9 * sizeof(mjtNum)),
                0);
    }
  };

  // Sleep-filtered path (b_asleep stays asleep; world body is static).
  ASSERT_LT(d->nbody_awake, m->nbody);
  check_all();

  // Dense (non-sleep) path covering all bodies including world body (0).
  m->opt.enableflags &= ~mjENBL_SLEEP;
  check_all();
}

// ----------------------------- mj_tendon -------------------------------------

TEST_F(CoreSmoothTest, FixedTendonSortedIndices) {
  constexpr char xml[] = R"(
  <mujoco>
    <option jacobian="sparse"/>

    <worldbody>
      <body>
        <geom size=".1"/>
        <joint name="0"/>
      </body>
      <body pos="1 0 0">
        <geom size=".1"/>
        <joint name="1"/>
      </body>
      <body pos="2 0 0">
        <geom size=".1"/>
        <joint name="2"/>
      </body>
    </worldbody>

    <tendon>
      <fixed>
        <joint coef="3" joint="2"/>
        <joint coef="2" joint="1"/>
        <joint coef="1" joint="0"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->ntendon, 1);
  ASSERT_EQ(model->nwrap, 3);

  MjDataPtr data = MakeData(model);
  mj_fwdPosition(model.get(), data.get());

  mjtNum* J = data->ten_J;
  EXPECT_THAT(vector<mjtNum>(J, J + 3), ElementsAre(1, 2, 3));
}

static const char* const kTen_J0 = "engine/testdata/core_smooth/ten_J0.xml";
static const char* const kTen_J1 = "engine/testdata/core_smooth/ten_J1.xml";
static const char* const kTen_J2 = "engine/testdata/core_smooth/ten_J2.xml";
static const char* const kTen_J3 = "engine/testdata/core_smooth/ten_J3.xml";

TEST_F(CoreSmoothTest, TendonJdot) {
  for (const char* local_path : {kTen_J0, kTen_J1, kTen_J2, kTen_J3}) {
    const std::string xml_path = GetTestDataFilePath(local_path);
    char error[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
    int nv = m->nv;
    ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;
    EXPECT_EQ(m->ntendon, 1);
    mjData* d = mj_makeData(m);

    for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
      m->opt.jacobian = sparsity;

      if (m->nkey) {
        mj_resetDataKeyframe(m, d, 0);
      } else {
        mj_resetData(m, d);
        while (d->time < 1) {
          mjtNum time = d->time;
          mj_step(m, d);
          ASSERT_GT(d->time, time) << "Divergence detected";
        }
      }

      mj_forward(m, d);

      // get current J for the tendon
      vector<mjtNum> ten_J(nv);
      int zero = 0;
      mju_sparse2dense(ten_J.data(), d->ten_J, 1, nv, m->ten_J_rownnz, &zero,
                       m->ten_J_colind);

      // compute finite-differenced Jdot
      mjtNum h = MjTol(1e-7, 5e-4);
      mj_integratePos(m, d->qpos, d->qvel, h);
      mj_kinematics(m, d);
      mj_comPos(m, d);
      mj_tendon(m, d);
      vector<mjtNum> ten_Jh(nv);
      mju_sparse2dense(ten_Jh.data(), d->ten_J, 1, nv, m->ten_J_rownnz, &zero,
                       m->ten_J_colind);
      mju_subFrom(ten_Jh.data(), ten_J.data(), nv);
      mju_scl(ten_Jh.data(), ten_Jh.data(), 1.0 / h, nv);

      // test dot product against finite differences; in single precision the
      // finite difference is roundoff-limited at this h, so allow more slack
      mjtNum dot = mj_tendonDot(m, d, 0, d->qvel);
      mjtNum expected_dot = mju_dot(ten_Jh.data(), d->qvel, nv);
      EXPECT_NEAR(dot, expected_dot, MjTol(1e-5, 5e-3));
    }

    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

TEST_F(CoreSmoothTest, SpatialTendonSharedAncestors) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s_world" pos="0 0 2"/>
      <body name="base" pos="0 0 1">
        <freejoint/>
        <geom size=".1"/>
        <body name="upper">
          <joint axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -.3" size=".03"/>
          <site name="s_upper" pos=".05 0 0"/>
          <site name="s_upper2" pos="-.05 0 -.1"/>
          <body name="lower" pos="0 0 -.3">
            <joint axis="1 0 0"/>
            <geom name="wrap_cylinder" type="cylinder" size=".08 .05" zaxis="0 1 0"/>
            <site name="side" pos=".15 0 0"/>
            <body name="hand" pos="0 0 -.3">
              <joint type="ball"/>
              <geom size=".03"/>
              <site name="s_hand" pos=".05 0 0"/>
            </body>
          </body>
        </body>
        <body name="other" pos=".2 0 0">
          <joint axis="0 0 1"/>
          <geom name="wrap_far" size=".01" pos="0 .5 0"/>
          <site name="s_other" pos="0 .1 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial name="serial">
        <site site="s_upper"/>
        <site site="s_hand"/>
      </spatial>
      <spatial name="branch">
        <site site="s_hand"/>
        <site site="s_other"/>
      </spatial>
      <spatial name="wrap_hit">
        <site site="s_upper"/>
        <geom geom="wrap_cylinder" sidesite="side"/>
        <site site="s_hand"/>
      </spatial>
      <spatial name="wrap_miss">
        <site site="s_upper"/>
        <geom geom="wrap_far"/>
        <site site="s_hand"/>
      </spatial>
      <spatial name="world">
        <site site="s_world"/>
        <site site="s_hand"/>
      </spatial>
      <spatial name="same_body" limited="true" range="0 .05" frictionloss="1">
        <site site="s_upper"/>
        <site site="s_upper2"/>
      </spatial>
      <spatial name="pulley">
        <site site="s_upper"/>
        <site site="s_hand"/>
        <pulley divisor="2"/>
        <site site="s_hand"/>
        <site site="s_other"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="same_body"/>
      <motor tendon="serial"/>
    </actuator>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  mjData* d = mj_makeData(m);

  // DOFs: base[0..5], upper[6], lower[7], hand[8..10], other[11]
  ASSERT_EQ(m->nv, 12);
  ASSERT_EQ(m->ntendon, 7);
  EXPECT_EQ(m->nJten, 37);
  EXPECT_EQ(m->nJmom, 4);

  auto colind_of = [m](int t) {
    int adr = m->ten_J_rowadr[t];
    int nnz = m->ten_J_rownnz[t];
    return std::vector<int>(m->ten_J_colind + adr, m->ten_J_colind + adr + nnz);
  };

  EXPECT_THAT(colind_of(0), ElementsAre(7, 8, 9, 10));
  EXPECT_THAT(colind_of(1), ElementsAre(6, 7, 8, 9, 10, 11));
  EXPECT_THAT(colind_of(2), ElementsAre(7, 8, 9, 10));
  EXPECT_THAT(colind_of(3), ElementsAre(6, 7, 8, 9, 10, 11));
  EXPECT_THAT(colind_of(4), ElementsAre(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10));
  EXPECT_THAT(colind_of(5), ElementsAre());
  EXPECT_THAT(colind_of(6), ElementsAre(6, 7, 8, 9, 10, 11));

  // perturb all joints (including floating base rotation and ball joint)
  d->qpos[0] = 0.2;
  d->qpos[1] = -0.15;
  d->qpos[2] = 1.1;
  mjtNum qbase[4] = {0.9, 0.3, -0.2, 0.25};
  mju_normalize4(qbase);
  mju_copy4(d->qpos + 3, qbase);
  d->qpos[7] = 0.35;
  d->qpos[8] = -0.4;
  mjtNum qball[4] = {0.85, -0.2, 0.35, 0.3};
  mju_normalize4(qball);
  mju_copy4(d->qpos + 9, qball);
  d->qpos[13] = 0.25;

  mj_forward(m, d);

  // confirm wrap_hit wraps its cylinder and wrap_miss misses its sphere
  EXPECT_GT(d->ten_wrapnum[2], 2);
  EXPECT_EQ(d->ten_wrapnum[3], 2);

  // unpack analytic sparse ten_J to dense (ntendon x nv)
  std::vector<mjtNum> ten_J(m->ntendon * m->nv);
  mju_sparse2dense(ten_J.data(), d->ten_J, m->ntendon, m->nv, m->ten_J_rownnz,
                   m->ten_J_rowadr, m->ten_J_colind);

  // compare analytic ten_J against central finite differences of ten_length
  const mjtNum eps = MjTol(1e-6, 1e-3);
  std::vector<mjtNum> qpos0(d->qpos, d->qpos + m->nq);
  std::vector<mjtNum> dq(m->nv, 0);
  std::vector<mjtNum> len_plus(m->ntendon);
  std::vector<mjtNum> len_minus(m->ntendon);

  for (int j = 0; j < m->nv; j++) {
    dq[j] = eps;
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), 1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_plus.data(), d->ten_length, m->ntendon);

    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), -1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_minus.data(), d->ten_length, m->ntendon);
    dq[j] = 0;

    for (int t = 0; t < m->ntendon; t++) {
      mjtNum fd = (len_plus[t] - len_minus[t]) / (2 * eps);
      EXPECT_NEAR(ten_J[t * m->nv + j], fd, MjTol(1e-7, 1e-3))
          << "tendon=" << t << " dof=" << j;
    }
  }

  // verify sparse mj_tendonDot (flg_skipcommon=1) matches dense mj_tendonDot
  // with non-zero shared-ancestor velocities on all non-wrapping tendons
  mju_copy(d->qpos, qpos0.data(), m->nq);
  for (int j = 0; j < m->nv; j++) {
    d->qvel[j] = 0.3 * (j % 3 - 1) + 0.1 * j;
  }
  mj_forward(m, d);
  for (int t : {0, 1, 4, 5, 6}) {
    m->opt.jacobian = mjJAC_DENSE;
    mjtNum dot_dense = mj_tendonDot(m, d, t, d->qvel);
    m->opt.jacobian = mjJAC_SPARSE;
    mjtNum dot_sparse = mj_tendonDot(m, d, t, d->qvel);
    EXPECT_NEAR(dot_sparse, dot_dense, MjTol(1e-12, 1e-5)) << "tendon=" << t;
  }

  // verify stepping succeeds cleanly with active constraints and actuators on
  // same_body (rownnz == 0) under both dense and sparse Jacobians
  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mju_zero(d->qvel, m->nv);
    d->ctrl[0] = 1.0;
    d->ctrl[1] = -0.5;
    mj_step(m, d);
  }

  mj_deleteData(d);
}

// verify sparse ten_J matches dense mj_jac across contiguous, gapped, and empty
// colind rows, welded/mocap bodies, separate trees, cylinder wrap, and pulleys
TEST_F(CoreSmoothTest, SpatialTendonJacobianTopology) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s_world" pos="0.1 -0.2 0.8"/>
      <body name="weld_world" pos="0.2 0.1 0.5">
        <geom size=".02"/>
        <site name="s_ww" pos="0.03 -0.04 0.05"/>
      </body>
      <body name="mocap_b" mocap="true" pos="-0.2 0.3 0.7">
        <geom size=".02"/>
        <site name="s_mocap" pos="0.01 0.02 -0.01"/>
      </body>
      <body name="tree_a" pos="0 0 1">
        <freejoint/>
        <geom size=".05"/>
        <body name="branch_left" pos="-0.2 0 0">
          <joint axis="0 1 0"/>
          <geom size=".03"/>
          <site name="s_left" pos="0 0.05 -0.1"/>
          <body name="left_welded" pos="0 0 -0.15">
            <geom size=".02"/>
            <site name="s_left_w" pos="0.02 -0.03 0"/>
          </body>
        </body>
        <body name="branch_mid" pos="0 0.2 0">
          <joint axis="1 0 0"/>
          <joint axis="0 0 1"/>
          <geom size=".03"/>
        </body>
        <body name="branch_right" pos="0.2 0 0">
          <joint type="ball"/>
          <geom name="cyl" type="cylinder" size=".06 .05" zaxis="0 1 0"/>
          <site name="side_cyl" pos="0 0 0.15"/>
          <site name="s_right" pos="0 -0.04 -0.12"/>
        </body>
      </body>
      <body name="tree_b" pos="0.5 0 1">
        <joint name="jb" axis="0 1 0"/>
        <geom size=".04"/>
        <site name="s_b" pos="-0.05 0.02 -0.08"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="contig_serial">
        <site site="s_world"/>
        <site site="s_left_w"/>
      </spatial>
      <spatial name="gapped_branch">
        <site site="s_left"/>
        <site site="s_right"/>
      </spatial>
      <spatial name="gapped_wrap_pulley">
        <site site="s_left_w"/>
        <geom geom="cyl" sidesite="side_cyl"/>
        <site site="s_right"/>
        <pulley divisor="2.5"/>
        <site site="s_right"/>
        <site site="s_b"/>
      </spatial>
      <spatial name="world_to_mocap">
        <site site="s_ww"/>
        <site site="s_mocap"/>
      </spatial>
      <spatial name="same_weld">
        <site site="s_left"/>
        <site site="s_left_w"/>
      </spatial>
      <spatial name="gapped_branch_rev">
        <site site="s_right"/>
        <site site="s_left"/>
      </spatial>
      <spatial name="movable_to_mocap">
        <site site="s_left_w"/>
        <site site="s_mocap"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();

  // verify contiguous, gapped, and empty colind row patterns
  auto is_contig = [m](int t) {
    int nnz = m->ten_J_rownnz[t], adr = m->ten_J_rowadr[t];
    return nnz > 0 &&
           (m->ten_J_colind[adr + nnz - 1] - m->ten_J_colind[adr] == nnz - 1);
  };
  int t_contig = mj_name2id(m, mjOBJ_TENDON, "contig_serial");
  int t_gapped = mj_name2id(m, mjOBJ_TENDON, "gapped_branch");
  int t_pulley = mj_name2id(m, mjOBJ_TENDON, "gapped_wrap_pulley");
  EXPECT_TRUE(is_contig(t_contig));
  EXPECT_FALSE(is_contig(t_gapped));
  EXPECT_FALSE(is_contig(t_pulley));
  EXPECT_EQ(m->ten_J_rownnz[mj_name2id(m, mjOBJ_TENDON, "world_to_mocap")], 0);
  EXPECT_EQ(m->ten_J_rownnz[mj_name2id(m, mjOBJ_TENDON, "same_weld")], 0);

  // perturb all joints so rotations and cylinder wrap are active
  mjtNum q0[4] = {0.9, 0.2, -0.3, 0.15};
  mju_normalize4(q0);
  mju_copy4(d->qpos + 3, q0);
  d->qpos[7] = 0.4;
  d->qpos[8] = -0.25;
  d->qpos[9] = 0.3;
  mjtNum q1[4] = {0.8, -0.25, 0.35, -0.2};
  mju_normalize4(q1);
  mju_copy4(d->qpos + 10, q1);
  d->qpos[14] = -0.45;
  mj_kinematics(m, d);
  mj_comPos(m, d);
  mj_tendon(m, d);
  ASSERT_EQ(d->ten_wrapnum[t_pulley],
            7);  // s_left_w, 2 cyl, s_right, pulley, s_right, s_b

  // build dense reference J from mj_jac on each straight wrap segment
  int nv = m->nv;
  std::vector<mjtNum> j0(3 * nv), j1(3 * nv), jdif(3 * nv);
  auto add_seg = [&](std::vector<mjtNum>& row, int b0, int b1,
                     const mjtNum p0[3], const mjtNum p1[3], mjtNum divisor) {
    mjtNum dir[3];
    mju_sub3(dir, p1, p0);
    mju_normalize3(dir);
    mj_jac(m, d, j0.data(), nullptr, p0, b0);
    mj_jac(m, d, j1.data(), nullptr, p1, b1);
    mju_sub(jdif.data(), j1.data(), j0.data(), 3 * nv);
    for (int k = 0; k < nv; k++) {
      row[k] += (jdif[k] * dir[0] + jdif[nv + k] * dir[1] +
                 jdif[2 * nv + k] * dir[2]) /
                divisor;
    }
  };

  auto check_dense = [&](int t, const std::vector<mjtNum>& ref) {
    std::vector<mjtNum> got(nv, 0);
    mju_sparse2dense(got.data(), d->ten_J, 1, nv, m->ten_J_rownnz + t,
                     m->ten_J_rowadr + t, m->ten_J_colind);
    for (int k = 0; k < nv; k++) {
      EXPECT_NEAR(got[k], ref[k], MjTol(1e-12, 1e-5))
          << "t=" << t << " k=" << k;
    }
  };

  auto s_pos = [&](const char* name) {
    return d->site_xpos + 3 * mj_name2id(m, mjOBJ_SITE, name);
  };
  auto s_body = [&](const char* name) {
    return m->site_bodyid[mj_name2id(m, mjOBJ_SITE, name)];
  };
  const mjtNum* wp = d->wrap_xpos + 3 * d->ten_wrapadr[t_pulley];
  int b_cyl = m->geom_bodyid[mj_name2id(m, mjOBJ_GEOM, "cyl")];

  std::vector<mjtNum> r0(nv, 0), r1(nv, 0), r2(nv, 0);
  add_seg(r0, s_body("s_world"), s_body("s_left_w"), s_pos("s_world"),
          s_pos("s_left_w"), 1);
  add_seg(r1, s_body("s_left"), s_body("s_right"), s_pos("s_left"),
          s_pos("s_right"), 1);
  add_seg(r2, s_body("s_left_w"), b_cyl, wp, wp + 3, 1);
  add_seg(r2, b_cyl, s_body("s_right"), wp + 6, wp + 9, 1);
  add_seg(r2, s_body("s_right"), s_body("s_b"), s_pos("s_right"), s_pos("s_b"),
          2.5);
  check_dense(t_contig, r0);
  check_dense(t_gapped, r1);
  check_dense(t_pulley, r2);

  // reversed cross-branch (da0 > da1, exercises multiple while-loop steps)
  int t_rev = mj_name2id(m, mjOBJ_TENDON, "gapped_branch_rev");
  ASSERT_GT(m->body_dofadr[m->body_weldid[s_body("s_right")]],
            m->body_dofadr[m->body_weldid[s_body("s_left")]]);
  EXPECT_FALSE(is_contig(t_rev));
  check_dense(t_rev, r1);

  // movable-to-mocap (da0 >= 0, da1 == -1)
  int t_mocap = mj_name2id(m, mjOBJ_TENDON, "movable_to_mocap");
  ASSERT_GT(m->body_dofnum[m->body_weldid[s_body("s_left_w")]], 0);
  ASSERT_EQ(m->body_dofnum[m->body_weldid[s_body("s_mocap")]], 0);
  EXPECT_TRUE(is_contig(t_mocap));
  std::vector<mjtNum> r_mocap(nv, 0);
  add_seg(r_mocap, s_body("s_left_w"), s_body("s_mocap"), s_pos("s_left_w"),
          s_pos("s_mocap"), 1);
  check_dense(t_mocap, r_mocap);

  // cross-body norm reuse vs welded/mocap mju_dist3 lengths
  EXPECT_NEAR(d->ten_length[t_rev],
              mju_dist3(s_pos("s_right"), s_pos("s_left")), MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d->ten_length[t_mocap],
              mju_dist3(s_pos("s_left_w"), s_pos("s_mocap")),
              MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d->ten_length[mj_name2id(m, mjOBJ_TENDON, "same_weld")],
              mju_dist3(s_pos("s_left"), s_pos("s_left_w")),
              MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d->ten_length[mj_name2id(m, mjOBJ_TENDON, "world_to_mocap")],
              mju_dist3(s_pos("s_ww"), s_pos("s_mocap")), MjTol(1e-12, 1e-5));
}

TEST_F(CoreSmoothTest, SpatialTendonSharedAncestorsChain) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="base" pos="0 0 1">
        <freejoint/>
        <geom size=".1"/>
        <body name="mount">
          <joint axis="0 0 1"/>
          <geom size=".05"/>
          <body name="arm1">
            <joint axis="0 0 1"/>
            <geom size=".03"/>
            <site name="s_start" pos="-.3 0 0"/>
            <geom name="c1" type="cylinder" size=".06 .05" pos="-.1 .02 0"/>
            <site name="side1" pos="-.1 .15 0"/>
            <body name="arm2" pos=".2 0 0">
              <joint axis="0 0 1"/>
              <geom size=".03"/>
              <geom name="c2" type="cylinder" size=".06 .05" pos="0 -.02 0"/>
              <site name="side2" pos="0 -.15 0"/>
              <body name="hand" pos=".2 0 0">
                <joint axis="0 0 1"/>
                <geom size=".03"/>
                <site name="s_end" pos=".1 .05 .02"/>
              </body>
            </body>
          </body>
          <body name="other" pos="0 .15 0">
            <joint axis="0 0 1"/>
            <geom size=".03"/>
            <geom name="c_other" type="cylinder" size=".06 .05" pos=".05 .03 0"/>
            <site name="side_other" pos=".05 .18 0"/>
            <site name="s_other" pos=".25 -.1 -.02"/>
          </body>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial name="chain_serial">
        <site site="s_start"/>
        <geom geom="c1" sidesite="side1"/>
        <geom geom="c2" sidesite="side2"/>
        <site site="s_end"/>
      </spatial>
      <spatial name="chain_branch">
        <site site="s_start"/>
        <geom geom="c1" sidesite="side1"/>
        <geom geom="c_other" sidesite="side_other"/>
        <site site="s_other"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  mjData* d = mj_makeData(m);

  // DOFs: base[0..5], mount[6], arm1[7], arm2[8], hand[9], other[10]
  ASSERT_EQ(m->nv, 11);
  ASSERT_EQ(m->ntendon, 2);
  EXPECT_EQ(m->nJten, 4);

  auto colind_of = [m](int t) {
    int adr = m->ten_J_rowadr[t];
    int nnz = m->ten_J_rownnz[t];
    return std::vector<int>(m->ten_J_colind + adr, m->ten_J_colind + adr + nnz);
  };

  EXPECT_THAT(colind_of(0), ElementsAre(8, 9));
  EXPECT_THAT(colind_of(1), ElementsAre(7, 10));

  // perturb all joints (including floating base rotation and translation)
  d->qpos[0] = 0.2;
  d->qpos[1] = -0.15;
  d->qpos[2] = 1.1;
  mjtNum qbase[4] = {0.9, 0.3, -0.2, 0.25};
  mju_normalize4(qbase);
  mju_copy4(d->qpos + 3, qbase);
  d->qpos[7] = 0.25;
  d->qpos[8] = -0.15;
  d->qpos[9] = 0.2;
  d->qpos[10] = -0.1;
  d->qpos[11] = 0.15;

  mj_forward(m, d);

  // confirm both chains wrap their idlers
  EXPECT_EQ(d->ten_wrapnum[0], 6);
  EXPECT_GT(d->ten_wrapnum[1], 2);

  // unpack analytic sparse ten_J to dense (ntendon x nv)
  std::vector<mjtNum> ten_J(m->ntendon * m->nv);
  mju_sparse2dense(ten_J.data(), d->ten_J, m->ntendon, m->nv, m->ten_J_rownnz,
                   m->ten_J_rowadr, m->ten_J_colind);

  // compare analytic ten_J against central finite differences of ten_length
  const mjtNum eps = MjTol(1e-6, 1e-3);
  std::vector<mjtNum> qpos0(d->qpos, d->qpos + m->nq);
  std::vector<mjtNum> dq(m->nv, 0);
  std::vector<mjtNum> len_plus(m->ntendon);
  std::vector<mjtNum> len_minus(m->ntendon);

  for (int j = 0; j < m->nv; j++) {
    dq[j] = eps;
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), 1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_plus.data(), d->ten_length, m->ntendon);

    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), -1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_minus.data(), d->ten_length, m->ntendon);
    dq[j] = 0;

    for (int t = 0; t < m->ntendon; t++) {
      mjtNum fd = (len_plus[t] - len_minus[t]) / (2 * eps);
      EXPECT_NEAR(ten_J[t * m->nv + j], fd, MjTol(1e-7, 1e-3))
          << "tendon=" << t << " dof=" << j;
    }
  }

  mj_deleteData(d);
}

TEST_F(CoreSmoothTest, SpatialTendonSharedAncestorsSpool) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="base" pos="0 0 1">
        <freejoint/>
        <geom size=".1"/>
        <body name="mount">
          <joint axis="0 0 1"/>
          <geom size=".05"/>
          <site name="s_mount" pos=".35 -.05 0"/>
          <body name="drum_arm">
            <joint axis="0 0 1"/>
            <geom size=".03"/>
            <body name="drum">
              <joint axis="0 0 1"/>
              <geom name="drum" type="cylinder" size=".08 .05"/>
              <site name="s_anchor" pos=".08 0 0"/>
              <site name="s_inside" pos=".03 0 0"/>
            </body>
          </body>
          <body name="idler_arm" pos=".3 0 0">
            <joint axis="0 0 1"/>
            <geom size=".03"/>
            <geom name="idler" type="cylinder" size=".05 .05" pos="0 .05 0"/>
            <site name="s_side" pos="0 .15 0"/>
            <body name="load" pos=".25 -.05 0">
              <joint axis="0 0 1"/>
              <geom size=".03"/>
              <site name="s_load" pos=".05 -.05 .02"/>
            </body>
          </body>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial name="spool_direct">
        <site site="s_anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="s_load"/>
      </spatial>
      <spatial name="spool_chain">
        <site site="s_anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler" sidesite="s_side"/>
        <site site="s_load"/>
      </spatial>
      <spatial name="spool_inside">
        <site site="s_inside"/>
        <geom geom="drum" turns="2"/>
        <site site="s_load"/>
      </spatial>
      <spatial name="spool_mount">
        <site site="s_anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="s_mount"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  mjData* d = mj_makeData(m);

  // DOFs: base[0..5], mount[6], drum_arm[7], drum[8], idler_arm[9], load[10]
  ASSERT_EQ(m->nv, 11);
  ASSERT_EQ(m->ntendon, 4);
  EXPECT_EQ(m->nJten, 14);

  auto colind_of = [m](int t) {
    int adr = m->ten_J_rowadr[t];
    int nnz = m->ten_J_rownnz[t];
    return std::vector<int>(m->ten_J_colind + adr, m->ten_J_colind + adr + nnz);
  };

  EXPECT_THAT(colind_of(0), ElementsAre(7, 8, 9, 10));
  EXPECT_THAT(colind_of(1), ElementsAre(7, 8, 9, 10));
  EXPECT_THAT(colind_of(2), ElementsAre(7, 8, 9, 10));
  EXPECT_THAT(colind_of(3), ElementsAre(7, 8));

  // perturb all joints (including floating base pose and drum rotation)
  d->qpos[0] = 0.2;
  d->qpos[1] = -0.15;
  d->qpos[2] = 1.1;
  mjtNum qbase[4] = {0.9, 0.3, -0.2, 0.25};
  mju_normalize4(qbase);
  mju_copy4(d->qpos + 3, qbase);
  d->qpos[7] = 0.25;
  d->qpos[8] = -0.15;
  d->qpos[9] = 0.7;
  d->qpos[10] = -0.1;
  d->qpos[11] = 0.2;

  mj_forward(m, d);

  // confirm spools are wound and idler engages in spool_chain
  EXPECT_EQ(d->ten_wrapnum[0], 4);
  EXPECT_EQ(d->ten_wrapnum[1], 6);
  EXPECT_EQ(d->ten_wrapnum[2], 4);
  EXPECT_EQ(d->ten_wrapnum[3], 4);

  // unpack analytic sparse ten_J to dense (ntendon x nv)
  std::vector<mjtNum> ten_J(m->ntendon * m->nv);
  mju_sparse2dense(ten_J.data(), d->ten_J, m->ntendon, m->nv, m->ten_J_rownnz,
                   m->ten_J_rowadr, m->ten_J_colind);

  // compare analytic ten_J against central finite differences of ten_length
  const mjtNum eps = MjTol(1e-6, 1e-3);
  std::vector<mjtNum> qpos0(d->qpos, d->qpos + m->nq);
  std::vector<mjtNum> dq(m->nv, 0);
  std::vector<mjtNum> len_plus(m->ntendon);
  std::vector<mjtNum> len_minus(m->ntendon);

  for (int j = 0; j < m->nv; j++) {
    dq[j] = eps;
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), 1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_plus.data(), d->ten_length, m->ntendon);

    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), -1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_minus.data(), d->ten_length, m->ntendon);
    dq[j] = 0;

    for (int t = 0; t < m->ntendon; t++) {
      mjtNum fd = (len_plus[t] - len_minus[t]) / (2 * eps);
      EXPECT_NEAR(ten_J[t * m->nv + j], fd, MjTol(1e-7, 1e-3))
          << "tendon=" << t << " dof=" << j;
    }
  }

  mj_deleteData(d);
}

TEST_F(CoreSmoothTest, TendonDotZeroLengthSegmentDenseSparseAgree) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s0" pos="0.1 0.2 1.0"/>
      <body name="c1" pos="0 0 0.5">
        <joint name="h1"/>
        <geom type="capsule" fromto="0 0 0 0.25 0 0" size="0.02" mass="0.3"
              contype="0" conaffinity="0"/>
        <site name="s1" pos="0.25 0.125 0"/>
        <body name="c2" pos="0.5 0 0">
          <joint name="h2" axis="0 1 1"/>
          <geom type="capsule" fromto="0 0 0 -0.25 0 0" size="0.02" mass="0.3"
                contype="0" conaffinity="0"/>
          <site name="s2" pos="-0.25 0.125 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" armature="0.5">
        <site site="s0"/>
        <site site="s1"/>
        <site site="s2"/>
      </spatial>
      <spatial name="t_rev" armature="0.5">
        <site site="s2"/>
        <site site="s1"/>
        <site site="s0"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // h2 == 0 makes segment s1-s2 zero-length while h1 is common to c1 and c2
  const std::array<std::array<mjtNum, 4>, 4> states = {{
      {static_cast<mjtNum>(0.3), static_cast<mjtNum>(0.0),
       static_cast<mjtNum>(0.7), static_cast<mjtNum>(-0.5)},
      {static_cast<mjtNum>(0.3), static_cast<mjtNum>(1e-6),
       static_cast<mjtNum>(0.7), static_cast<mjtNum>(-0.5)},
      {static_cast<mjtNum>(0.3), static_cast<mjtNum>(-1e-6),
       static_cast<mjtNum>(0.7), static_cast<mjtNum>(-0.5)},
      {static_cast<mjtNum>(-0.4), static_cast<mjtNum>(0.6),
       static_cast<mjtNum>(-1.2), static_cast<mjtNum>(0.9)},
  }};

  for (const auto& st : states) {
    m->opt.jacobian = mjJAC_DENSE;
    mj_resetData(m.get(), d.get());
    d->qpos[0] = st[0];
    d->qpos[1] = st[1];
    d->qvel[0] = st[2];
    d->qvel[1] = st[3];
    mj_forward(m.get(), d.get());
    std::vector<mjtNum> dot_dense(m->ntendon);
    for (int t = 0; t < m->ntendon; t++) {
      dot_dense[t] = mj_tendonDot(m.get(), d.get(), t, d->qvel);
    }
    std::vector<mjtNum> bias_dense(d->qfrc_bias, d->qfrc_bias + m->nv);

    m->opt.jacobian = mjJAC_SPARSE;
    mj_resetData(m.get(), d.get());
    d->qpos[0] = st[0];
    d->qpos[1] = st[1];
    d->qvel[0] = st[2];
    d->qvel[1] = st[3];
    mj_forward(m.get(), d.get());
    std::vector<mjtNum> dot_sparse(m->ntendon);
    for (int t = 0; t < m->ntendon; t++) {
      dot_sparse[t] = mj_tendonDot(m.get(), d.get(), t, d->qvel);
    }
    std::vector<mjtNum> bias_sparse(d->qfrc_bias, d->qfrc_bias + m->nv);

    EXPECT_THAT(dot_dense, Pointwise(MjNear(1e-12, 1e-5), dot_sparse))
        << "h2=" << st[1];
    EXPECT_THAT(bias_dense, Pointwise(MjNear(1e-12, 1e-5), bias_sparse))
        << "h2=" << st[1];
  }
}

TEST_F(CoreSmoothTest, SpatialTendonSharedAncestorsCapstan) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="base" pos="0 0 1">
        <freejoint/>
        <geom size=".1"/>
        <body name="mount">
          <joint axis="0 0 1"/>
          <geom size=".05"/>
          <body name="upper">
            <joint axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 -.3" size=".03"/>
            <site name="s_upper" pos=".05 0 0"/>
            <site name="s_upper_mid" pos="0 .06 -.05"/>
            <site name="s_upper2" pos="-.05 0 -.1"/>
            <body name="lower" pos="0 0 -.3">
              <joint axis="1 0 0"/>
              <geom type="capsule" fromto="0 0 0 0 0 -.3" size=".03"/>
              <site name="s_lower" pos=".08 .04 0"/>
              <body name="hand" pos="0 0 -.3">
                <joint type="ball"/>
                <geom size=".03"/>
                <site name="s_hand" pos=".05 -.06 0"/>
              </body>
            </body>
          </body>
          <body name="other" pos=".25 0 -.2">
            <joint axis="0 0 1"/>
            <geom size=".03"/>
            <site name="s_other" pos="0 .12 -.1"/>
          </body>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial name="cap_branch" tensionref="mean" stiffness="50">
        <site site="s_upper"/>
        <site site="s_lower" capstan="0.3"/>
        <site site="s_hand" capstan="0.25"/>
        <site site="s_other"/>
      </spatial>
      <spatial name="cap_serial" tensionref="first" stiffness="50">
        <site site="s_upper"/>
        <site site="s_lower" capstan="0.4"/>
        <site site="s_hand"/>
      </spatial>
      <spatial name="cap_same_body" stiffness="50">
        <site site="s_upper"/>
        <site site="s_upper_mid" capstan="0.3"/>
        <site site="s_upper2"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="cap_branch"/>
      <motor tendon="cap_serial"/>
      <motor tendon="cap_same_body"/>
    </actuator>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  mjData* d = mj_makeData(m);

  // DOFs: base[0..5], mount[6], upper[7], lower[8], hand[9..11], other[12]
  ASSERT_EQ(m->nv, 13);
  ASSERT_EQ(m->ntendon, 3);
  ASSERT_EQ(m->ncap, 4);
  EXPECT_EQ(m->nJten, 10);
  EXPECT_EQ(m->nJtenslip, 16);

  auto colind_of = [m](int t) {
    int adr = m->ten_J_rowadr[t];
    int nnz = m->ten_J_rownnz[t];
    return std::vector<int>(m->ten_J_colind + adr, m->ten_J_colind + adr + nnz);
  };

  EXPECT_THAT(colind_of(0), ElementsAre(7, 8, 9, 10, 11, 12));
  EXPECT_THAT(colind_of(1), ElementsAre(8, 9, 10, 11));
  EXPECT_THAT(colind_of(2), ElementsAre());

  // perturb all joints (including floating base rotation and ball joint)
  d->qpos[0] = 0.2;
  d->qpos[1] = -0.15;
  d->qpos[2] = 1.1;
  mjtNum qbase[4] = {0.9, 0.3, -0.2, 0.25};
  mju_normalize4(qbase);
  mju_copy4(d->qpos + 3, qbase);
  d->qpos[7] = 0.2;
  d->qpos[8] = 0.35;
  d->qpos[9] = -0.4;
  mjtNum qball[4] = {0.85, -0.2, 0.35, 0.3};
  mju_normalize4(qball);
  mju_copy4(d->qpos + 10, qball);
  d->qpos[14] = 0.25;

  mj_forward(m, d);

  // confirm non-zero bend angles on all active bends
  for (int c = 0; c < 3; c++) {
    EXPECT_GT(d->cap_beta[c], 0) << "cap=" << c;
  }

  // unpack analytic sparse ten_J and ten_Jslip to dense
  std::vector<mjtNum> ten_J(m->ntendon * m->nv);
  mju_sparse2dense(ten_J.data(), d->ten_J, m->ntendon, m->nv, m->ten_J_rownnz,
                   m->ten_J_rowadr, m->ten_J_colind);

  std::vector<mjtNum> Jslip_dense(m->ncap * m->nv, 0);
  for (int t = 0; t < m->ntendon; t++) {
    int capnum = m->tendon_capnum[t];
    int capadr = m->tendon_capadr[t];
    int slipadr = m->tendon_slipadr[t];
    int nnz = m->ten_J_rownnz[t];
    const int* colind = m->ten_J_colind + m->ten_J_rowadr[t];
    for (int b = 0; b < capnum; b++) {
      const mjtNum* row = d->ten_Jslip + slipadr + b * nnz;
      for (int k = 0; k < nnz; k++) {
        Jslip_dense[(capadr + b) * m->nv + colind[k]] = row[k];
      }
    }
  }

  // freeze tail weights W_tail at qpos0; for straight site-to-site tendons,
  // J_slip[b] = W_tail[b] * dL/dq - d(L_tail[b])/dq
  std::vector<mjtNum> W_tail(d->cap_weight, d->cap_weight + m->ncap);
  auto compute_tail_lengths = [m](const mjData* d) {
    std::vector<mjtNum> L_tail(m->ncap, 0);
    for (int t = 0; t < m->ntendon; t++) {
      int adr = m->tendon_adr[t];
      int num = m->tendon_num[t];
      int capadr = m->tendon_capadr[t];
      int capnum = m->tendon_capnum[t];
      if (!capnum) continue;
      std::vector<mjtNum> grplen(capnum + 1, 0);
      int grp = 0;
      for (int j = 0; j < num - 1; j++) {
        if (j > 0 && grp < capnum && m->wrap_capstan[adr + j] > 0) {
          grp++;
        }
        int s0 = m->wrap_objid[adr + j];
        int s1 = m->wrap_objid[adr + j + 1];
        grplen[grp] += mju_dist3(d->site_xpos + 3 * s0, d->site_xpos + 3 * s1);
      }
      mjtNum tail = 0;
      for (int b = capnum - 1; b >= 0; b--) {
        tail += grplen[b + 1];
        L_tail[capadr + b] = tail;
      }
    }
    return L_tail;
  };

  // central finite differences across all nv DOFs (including shared ancestors)
  const mjtNum eps = MjTol(1e-6, 1e-3);
  std::vector<mjtNum> qpos0(d->qpos, d->qpos + m->nq);
  std::vector<mjtNum> dq(m->nv, 0);
  std::vector<mjtNum> len_plus(m->ntendon);
  std::vector<mjtNum> len_minus(m->ntendon);

  for (int j = 0; j < m->nv; j++) {
    dq[j] = eps;
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), 1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_plus.data(), d->ten_length, m->ntendon);
    std::vector<mjtNum> tail_plus = compute_tail_lengths(d);

    mju_copy(d->qpos, qpos0.data(), m->nq);
    mj_integratePos(m, d->qpos, dq.data(), -1);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_tendon(m, d);
    mju_copy(len_minus.data(), d->ten_length, m->ntendon);
    std::vector<mjtNum> tail_minus = compute_tail_lengths(d);
    dq[j] = 0;

    for (int t = 0; t < m->ntendon; t++) {
      mjtNum fd = (len_plus[t] - len_minus[t]) / (2 * eps);
      EXPECT_NEAR(ten_J[t * m->nv + j], fd, MjTol(1e-7, 1e-3))
          << "tendon=" << t << " dof=" << j;
    }
    for (int c = 0; c < m->ncap; c++) {
      int t = m->cap_tendonid[c];
      mjtNum dL = len_plus[t] - len_minus[t];
      mjtNum dTail = tail_plus[c] - tail_minus[c];
      mjtNum fd_slip = (W_tail[c] * dL - dTail) / (2 * eps);
      EXPECT_NEAR(Jslip_dense[c * m->nv + j], fd_slip, MjTol(1e-7, 1e-3))
          << "cap=" << c << " dof=" << j;
    }
  }

  // step with active tension under both dense and sparse Jacobians
  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mju_zero(d->qvel, m->nv);
    d->ctrl[0] = -10.0;
    d->ctrl[1] = -10.0;
    d->ctrl[2] = -5.0;
    mj_step(m, d);
    int ncap_rows = 0;
    for (int r = 0; r < d->nefc; r++) {
      if (d->efc_type[r] == mjCNSTR_FRICTION_CAPSTAN) ncap_rows++;
    }
    EXPECT_EQ(ncap_rows, 3);
    mj_rnePostConstraint(m, d);
  }

  mj_deleteData(d);
}

TEST_F(CoreSmoothTest, CapstanGeomBendAnglesAndSlipJacobianFD) {
  const mjtNum mu = 0.5;
  const mjtNum r = 0.2;

  // Planar, helical (incl. near-surface and rotated/translated), and sphere
  // turning angles.
  auto make_cyl_xml = [](double rad, double hz, double sx, double sy, double sz,
                         const double s0[3], const double s1[3], double cap,
                         const char* body_open = "",
                         const char* body_close = "") {
    char buf[1024];
    std::snprintf(buf, sizeof(buf),
                  "<mujoco><worldbody>%s"
                  "<geom name='cyl' type='cylinder' size='%.17g %.17g'/>"
                  "<site name='side' pos='%.17g %.17g %.17g'/>"
                  "<site name='s0' pos='%.17g %.17g %.17g'/>"
                  "<site name='s1' pos='%.17g %.17g %.17g'/>"
                  "%s</worldbody><tendon><spatial stiffness='100'>"
                  "<site site='s0'/>"
                  "<geom geom='cyl' sidesite='side' capstan='%.17g'/>"
                  "<site site='s1'/></spatial></tendon></mujoco>",
                  body_open, rad, hz, sx, sy, sz, s0[0], s0[1], s0[2], s1[0],
                  s1[1], s1[2], body_close, cap);
    return std::string(buf);
  };
  auto eval_beta = [&](const std::string& xml, int* wrapnum = nullptr,
                       double* beta_wrap = nullptr) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    if (!m) return mjtNum(0);
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    if (wrapnum) *wrapnum = d->ten_wrapnum[0];
    if (beta_wrap && d->ten_wrapnum[0] == 4) {
      const mjtNum* R =
          d->geom_xmat + 9 * mj_name2id(m.get(), mjOBJ_GEOM, "cyl");
      auto diff_loc = [&](int a, int b, double out[3]) {
        double dp[3];
        for (int k = 0; k < 3; k++)
          dp[k] = (double)d->wrap_xpos[3 * a + k] - d->wrap_xpos[3 * b + k];
        for (int k = 0; k < 3; k++)
          out[k] = R[k] * dp[0] + R[3 + k] * dp[1] + R[6 + k] * dp[2];
      };
      double d0[3], d1[3], span[3];
      diff_loc(1, 0, d0);
      diff_loc(2, 3, d1);
      diff_loc(3, 0, span);
      double s0 = std::hypot(d0[0], d0[1]), s1 = std::hypot(d1[0], d1[1]);
      double dphi = mjPI - std::atan2(s0, r) - std::atan2(s1, r);
      double tot = r * dphi + s0 + s1;
      *beta_wrap = mu * dphi * (tot / std::hypot(tot, span[2]));
    }
    return d->cap_beta[0];
  };

  for (mjtNum theta : {mjPI / 4, mjPI / 2, mjPI, mjtNum(1.5) * mjPI}) {
    double rl = theta > mjPI ? 0.5 : r, L = theta > mjPI ? 0.35 : 1.0;
    double a0 = 0.5 * (mjPI + theta), a1 = 0.5 * (mjPI - theta);
    double s0[3] = {rl * std::cos(a0) - L * std::sin(a0),
                    rl * std::sin(a0) + L * std::cos(a0), 0};
    double s1[3] = {rl * std::cos(a1) + L * std::sin(a1),
                    rl * std::sin(a1) - L * std::cos(a1), 0};
    EXPECT_NEAR(
        eval_beta(make_cyl_xml(rl, 0.2, 0, rl + 0.3, 0, s0, s1, mu)) / mu,
        theta, MjTol(1e-10, 1e-4));
  }

  for (mjtNum gamma : {0.0, mjPI / 6, mjPI / 4, mjPI / 3}) {
    double dz = std::tan(gamma) * (2.0 + r * mjPI);
    double s0[3] = {-r, -1.0, -0.5 * dz}, s1[3] = {r, -1.0, 0.5 * dz};
    EXPECT_NEAR(eval_beta(make_cyl_xml(r, 5.0, 0, 0.5, 0, s0, s1, mu)) / mu,
                mjPI * mju_cos(gamma), MjTol(1e-10, 1e-4));
  }

  // On-surface and near-surface helical cylinder turning angles (cardinal,
  // 45-deg crossover, steep, non-cardinal azimuth, and rotated/translated).
  auto exact_helical = [&](double dz, double off_r) {
    double ro = r + off_r;
    double dphi = mjPI - 2.0 * (off_r > 0 ? std::acos(r / ro) : 0.0);
    double sxy = off_r > 0 ? std::sqrt(std::max(0.0, ro * ro - r * r)) : 0.0;
    double tot_xy = r * dphi + 2.0 * sxy;
    return mu * dphi * (tot_xy / std::hypot(tot_xy, dz));
  };
  for (double dz : {0.2, -r * mjPI, r * mjPI, 60.0}) {
    double s0[3] = {0, r, 0.73}, s1[3] = {0, -r, 0.73 + dz};
    double got = eval_beta(make_cyl_xml(r, 100.0, 0.35, 0, 0.73, s0, s1, mu));
    double bex = exact_helical(dz, 0.0);
    EXPECT_LT(std::abs(got - bex) / bex, MjTol(1e-14, 1e-6)) << "dz=" << dz;
  }
  {
    double phi = 7 * 0.173, x0 = r * std::cos(phi), y0 = r * std::sin(phi);
    double s0[3] = {x0, y0, 1.0}, s1[3] = {-x0, -y0, 2.0};
    int wnum = 0;
    double bex_w = 0;
    double got = eval_beta(
        make_cyl_xml(r, 100.0, 1.75 * y0, -1.75 * x0, 1.0, s0, s1, mu), &wnum,
        &bex_w);
    if (wnum == 4) {
      double bex = exact_helical(1.0, 0.0);
      EXPECT_LT(std::abs(got - bex) / bex, MjTol(2e-8, 2e-4));
      EXPECT_LT(std::abs(got - bex_w) / bex_w, MjTol(1e-12, 2e-4));
    }
    for (double rel_off : {0.0, 1e-7, 1e-4}) {
      double ro = r * (1.0 + rel_off);
      double rs0[3] = {0, ro, 0}, rs1[3] = {0, -ro, 1.0};
      got = eval_beta(
          make_cyl_xml(r, 100.0, 1.75 * r, 0, 0, rs0, rs1, mu,
                       "<body pos='9.51 2.41 4.12' euler='51 87 129'>",
                       "</body>"),
          &wnum, &bex_w);
      if (wnum == 4) {
        double bex = exact_helical(1.0, rel_off * r);
        EXPECT_LT(std::abs(got - bex) / bex, MjTol(2e-7, 1e-3)) << rel_off;
        EXPECT_LT(std::abs(got - bex_w) / bex_w, MjTol(1e-12, 2e-4)) << rel_off;
      }
    }
  }

  // Sphere exterior wrap (theta = s/r) and inside wrap (point-bounce).
  {
    static constexpr char kSphereXml[] = R"(
    <mujoco>
      <worldbody>
        <geom name="sph_ext" type="sphere" pos="0 0 0" size="0.2"/>
        <site name="side_ext" pos="0 0.5 0"/>
        <site name="e0" pos="-0.2 -1 0"/>
        <site name="e1" pos="0.2 -1 0"/>
        <geom name="sph_in" type="sphere" pos="3 0 0" size="0.2"/>
        <site name="side_in" pos="3 0.05 0"/>
        <site name="i0" pos="2 0.8 0"/>
        <site name="i1" pos="4 0.8 0"/>
      </worldbody>
      <tendon>
        <spatial name="t_ext" stiffness="100">
          <site site="e0"/>
          <geom geom="sph_ext" sidesite="side_ext" capstan="0.5"/>
          <site site="e1"/>
        </spatial>
        <spatial name="t_in" stiffness="100">
          <site site="i0"/>
          <geom geom="sph_in" sidesite="side_in" capstan="0.5"/>
          <site site="i1"/>
        </spatial>
      </tendon>
    </mujoco>)";
    char error[1024];
    MjModelPtr m = LoadModelFromString(kSphereXml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    EXPECT_NEAR(d->cap_beta[0] / 0.5, mjPI, MjTol(1e-10, 1e-4));
    // Inside wrap bounces off the sphere surface at (3, 0.2, 0):
    // incoming (+1, -0.6, 0), outgoing (+1, +0.6, 0) -> angle 2*atan(0.6).
    EXPECT_NEAR(d->cap_beta[1] / 0.5, 2 * mju_atan2(0.6, 1.0),
                MjTol(1e-10, 1e-4));
  }

  // Material-point FD of ten_Jslip and RNE cfrc_ext balance across moving
  // geoms, wrapping chains, inside wraps, and LCA-trimmed floating bases.
  auto check_fd_and_rne = [&](const char* tag, const char* xml,
                              const std::vector<mjtNum>& qpos_init,
                              const std::vector<mjtNum>& qvel_init) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << tag << ": " << error;
    MjDataPtr d = MakeData(m);
    for (size_t i = 0; i < qpos_init.size() && i < (size_t)m->nq; i++) {
      d->qpos[i] = qpos_init[i];
    }
    for (size_t i = 0; i < qvel_init.size() && i < (size_t)m->nv; i++) {
      d->qvel[i] = qvel_init[i];
    }
    mj_forward(m.get(), d.get());
    mj_rnePostConstraint(m.get(), d.get());

    // RNE Newton-Euler consistency: sum_b J_b^T cfrc_ext[b] == qfrc_total
    std::vector<mjtNum> qfrc_rne(m->nv, 0);
    std::vector<mjtNum> jacp(3 * m->nv), jacr(3 * m->nv);
    for (int b = 1; b < m->nbody; b++) {
      mj_jac(m.get(), d.get(), jacp.data(), jacr.data(),
             d->subtree_com + 3 * m->body_rootid[b], b);
      const mjtNum* cf = d->cfrc_ext + 6 * b;
      for (int v = 0; v < m->nv; v++) {
        qfrc_rne[v] +=
            jacr[0 * m->nv + v] * cf[0] + jacr[1 * m->nv + v] * cf[1] +
            jacr[2 * m->nv + v] * cf[2] + jacp[0 * m->nv + v] * cf[3] +
            jacp[1 * m->nv + v] * cf[4] + jacp[2 * m->nv + v] * cf[5];
      }
    }
    for (int v = 0; v < m->nv; v++) {
      mjtNum qfrc_tot =
          d->qfrc_passive[v] + d->qfrc_actuator[v] + d->qfrc_constraint[v];
      EXPECT_NEAR(qfrc_rne[v], qfrc_tot, MjTol(1e-8, 5e-3))
          << tag << " rne dof=" << v;
    }

    // Material-point FD of ten_J and ten_Jslip by freezing wrap points in their
    // body frames at base qpos and perturbing each DOF via mj_integratePos.
    int adr = m->tendon_adr[0], num = m->tendon_num[0];
    int wadr = d->ten_wrapadr[0], wnum = d->ten_wrapnum[0];
    int capnum = m->tendon_capnum[0];
    struct SegInfo {
      int b0, b1, grp;
      mjtNum loc0[3], loc1[3];
    };
    std::vector<SegInfo> segs;
    {
      int p = wadr, pend = wadr + wnum;
      int prevb = -1, grp = 0;
      mjtNum prevw[3] = {0, 0, 0};
      for (int j = adr; j < adr + num; j++) {
        int type = m->wrap_type[j], objid = m->wrap_objid[j];
        int npnt, body;
        if (type == mjWRAP_SITE) {
          npnt = 1;
          body = m->site_bodyid[objid];
        } else {
          npnt = (p < pend && d->wrap_obj[p] == objid) ? 2 : 0;
          body = m->geom_bodyid[objid];
        }
        for (int k = 0; k < npnt; k++) {
          const mjtNum* pt = d->wrap_xpos + 3 * p;
          if (prevb >= 0 && body != prevb) {
            SegInfo s;
            s.b0 = prevb;
            s.b1 = body;
            s.grp = grp;
            mjtNum tmp[3];
            mju_sub3(tmp, prevw, d->xpos + 3 * prevb);
            mju_mulMatTVec3(s.loc0, d->xmat + 9 * prevb, tmp);
            mju_sub3(tmp, pt, d->xpos + 3 * body);
            mju_mulMatTVec3(s.loc1, d->xmat + 9 * body, tmp);
            segs.push_back(s);
          }
          prevb = body;
          mju_copy3(prevw, pt);
          p++;
        }
        if (j > adr && j < adr + num - 1 && m->wrap_capstan[j] > 0) {
          grp++;
        }
      }
    }

    auto eval_grplen = [&](const mjData* dp, std::vector<mjtNum>& Lgrp) {
      Lgrp.assign(capnum + 1, 0);
      for (const auto& s : segs) {
        mjtNum w0[3], w1[3], t0[3], t1[3];
        mju_mulMatVec3(t0, dp->xmat + 9 * s.b0, s.loc0);
        mju_add3(w0, dp->xpos + 3 * s.b0, t0);
        mju_mulMatVec3(t1, dp->xmat + 9 * s.b1, s.loc1);
        mju_add3(w1, dp->xpos + 3 * s.b1, t1);
        Lgrp[s.grp] += mju_dist3(w0, w1);
      }
    };

    const mjtNum eps = MjEps(1e-7, 1e-3);
    MjDataPtr dp = MakeData(m);
    MjDataPtr dm = MakeData(m);
    std::vector<mjtNum> Lp, Lm;
    std::vector<mjtNum> Jten_fd(m->nv, 0);
    std::vector<mjtNum> Jslip_fd(capnum * m->nv, 0);
    for (int v = 0; v < m->nv; v++) {
      mju_copy(dp->qpos, d->qpos, m->nq);
      mju_copy(dm->qpos, d->qpos, m->nq);
      std::vector<mjtNum> dv(m->nv, 0);
      dv[v] = 1;
      mj_integratePos(m.get(), dp->qpos, dv.data(), eps);
      mj_integratePos(m.get(), dm->qpos, dv.data(), -eps);
      mj_kinematics(m.get(), dp.get());
      mj_kinematics(m.get(), dm.get());
      eval_grplen(dp.get(), Lp);
      eval_grplen(dm.get(), Lm);
      mjtNum dLtot = 0;
      for (int g = 0; g <= capnum; g++) dLtot += (Lp[g] - Lm[g]) / (2 * eps);
      Jten_fd[v] = dLtot;
      mjtNum dLtail = 0;
      for (int b = capnum - 1; b >= 0; b--) {
        dLtail += (Lp[b + 1] - Lm[b + 1]) / (2 * eps);
        Jslip_fd[b * m->nv + v] = d->cap_weight[b] * dLtot - dLtail;
      }
    }

    int nnz = m->ten_J_rownnz[0];
    const int* col = m->ten_J_colind + m->ten_J_rowadr[0];
    std::vector<mjtNum> Jten_dense(m->nv, 0);
    for (int k = 0; k < nnz; k++) {
      Jten_dense[col[k]] = d->ten_J[m->ten_J_rowadr[0] + k];
    }
    for (int v = 0; v < m->nv; v++) {
      EXPECT_NEAR(Jten_dense[v], Jten_fd[v], MjTol(1e-7, 2e-3))
          << tag << " Jten dof=" << v;
    }
    for (int b = 0; b < capnum; b++) {
      std::vector<mjtNum> Js_dense(m->nv, 0);
      for (int k = 0; k < nnz; k++) {
        Js_dense[col[k]] = d->ten_Jslip[b * nnz + k];
      }
      for (int v = 0; v < m->nv; v++) {
        EXPECT_NEAR(Js_dense[v], Jslip_fd[b * m->nv + v], MjTol(1e-7, 2e-3))
            << tag << " Jslip bend=" << b << " dof=" << v;
      }
    }
  };

  // 4a) Free 6-DOF helical cylinder + moving endpoints
  check_fd_and_rne(
      "free_6dof_helical_cyl",
      R"(
      <mujoco>
        <option gravity="0 0 0" solver="Newton" tolerance="1e-12"/>
        <worldbody>
          <body name="cylb" pos="0.05 0.03 0.1">
            <freejoint/>
            <geom name="cyl" type="cylinder" size="0.18 0.5" mass="1"/>
          </body>
          <site name="side" pos="0 0.5 0"/>
          <body name="b0" pos="-0.6 -0.5 -0.3">
            <joint type="slide" axis="1 0 0"/>
            <joint type="slide" axis="0 1 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s0"/>
          </body>
          <body name="b1" pos="0.65 -0.45 0.35">
            <joint type="slide" axis="1 0 0"/>
            <joint type="slide" axis="0 0 1"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="500" springlength="0 0.5">
            <site site="s0"/>
            <geom geom="cyl" sidesite="side" capstan="0.45"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>)",
      {0.05, 0.03, 0.1, 0.98, 0.1, 0.12, 0.1, 0.05, -0.02, 0.03, 0.04},
      {0.3, -0.2, 0.4, 0.5, -0.6, 1.2, 0.4, -0.3, 0.2, -0.5});

  // 4b) Free 6-DOF sphere (exterior wrap)
  check_fd_and_rne("free_6dof_sphere",
                   R"(
      <mujoco>
        <option gravity="0 0 0" solver="Newton" tolerance="1e-12"/>
        <worldbody>
          <body name="sphb" pos="0.02 -0.04 0.05">
            <freejoint/>
            <geom name="sph" type="sphere" size="0.2" mass="1"/>
          </body>
          <site name="side" pos="0 0.6 0.1"/>
          <body name="b0" pos="-0.6 -0.4 -0.2">
            <joint type="slide" axis="1 0 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s0"/>
          </body>
          <body name="b1" pos="0.6 -0.3 0.25">
            <joint type="slide" axis="0 1 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="500" springlength="0 0.5">
            <site site="s0"/>
            <geom geom="sph" sidesite="side" capstan="0.4"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>)",
                   {0.02, -0.04, 0.05, 0.96, 0.15, -0.1, 0.2, 0.0, 0.0},
                   {0.2, 0.3, -0.1, 0.8, -0.4, 0.9, 0.5, -0.6});

  // 4c) Moving inside-wrap cylinder
  check_fd_and_rne("moving_inside_wrap_cyl",
                   R"(
      <mujoco>
        <option gravity="0 0 0" solver="Newton" tolerance="1e-12"/>
        <worldbody>
          <body name="cylb" pos="0 0 0">
            <joint type="slide" axis="1 0 0"/>
            <joint type="slide" axis="0 1 0"/>
            <joint type="hinge" axis="0 0 1"/>
            <geom name="cyl" type="cylinder" size="0.2 0.2" mass="1"/>
            <site name="side" pos="0 0.05 0"/>
          </body>
          <body name="b0" pos="-0.6 0.5 -0.1">
            <joint type="slide" axis="1 0 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s0"/>
          </body>
          <body name="b1" pos="0.6 0.55 0.15">
            <joint type="slide" axis="1 0 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s1"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="500" springlength="0 0.5">
            <site site="s0"/>
            <geom geom="cyl" sidesite="side" capstan="0.4"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>)",
                   {0.02, -0.01, 0.2, 0.0, 0.0}, {0.3, -0.2, 1.5, -0.4, 0.6});

  // 4d) Spool + 2 moving frictional idlers + frictional site
  check_fd_and_rne("spool_2idlers_site",
                   R"(
      <mujoco>
        <option gravity="0 0 0" solver="Newton" tolerance="1e-12"/>
        <worldbody>
          <body name="drum" pos="0 0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="d" type="cylinder" size="0.12 0.2" mass="1"/>
            <site name="anc" pos="0.12 0 0"/>
          </body>
          <body name="i1" pos="0.45 0.15 0">
            <joint type="hinge" axis="0 0 1"/>
            <joint type="slide" axis="0 1 0"/>
            <geom name="g1" type="cylinder" size="0.09 0.2" mass="1"/>
            <site name="sd1" pos="0 0.2 0"/>
          </body>
          <body name="i2" pos="0.9 -0.1 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="g2" type="cylinder" size="0.08 0.2" mass="1"/>
            <site name="sd2" pos="0 -0.2 0"/>
          </body>
          <body name="peg" pos="1.35 0.15 0.1">
            <joint type="slide" axis="0 1 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s_mid"/>
          </body>
          <body name="load" pos="1.7 -0.3 0.25">
            <joint type="slide" axis="1 0 0"/>
            <geom type="sphere" size="0.03" mass="1"/>
            <site name="s_end"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="500" springlength="0 0.5">
            <site site="anc"/>
            <geom geom="d" turns="1.5"/>
            <geom geom="g1" sidesite="sd1" capstan="0.35"/>
            <geom geom="g2" sidesite="sd2" capstan="0.4"/>
            <site site="s_mid" capstan="0.25"/>
            <site site="s_end"/>
          </spatial>
        </tendon>
      </mujoco>)",
                   {0.2, 0.1, 0.02, -0.3, 0.05, 0.1},
                   {1.2, -0.8, 0.3, 0.9, -0.4, 0.7});

  // 4e) Floating-base LCA-trimmed sheave (tendon wholly inside base subtree)
  check_fd_and_rne("floating_base_lca_sheave",
                   R"(
      <mujoco>
        <option gravity="0 0 0" solver="Newton" tolerance="1e-12"/>
        <worldbody>
          <body name="base" pos="0.2 0.3 0.4">
            <freejoint/>
            <geom type="box" size="0.2 0.2 0.05" mass="2"/>
            <site name="s0" pos="-0.3 -0.3 0"/>
            <site name="side" pos="0 0.3 0"/>
            <body name="sheave" pos="0 0 0">
              <joint type="hinge" axis="0 0 1"/>
              <geom name="g" type="cylinder" size="0.12 0.05" mass="0.5"/>
            </body>
            <body name="tip" pos="0.3 -0.3 0">
              <joint type="slide" axis="0 -1 0"/>
              <geom type="sphere" size="0.03" mass="0.5"/>
              <site name="s1"/>
            </body>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="500" springlength="0 0.2">
            <site site="s0"/>
            <geom geom="g" sidesite="side" capstan="0.5"/>
            <site site="s1"/>
          </spatial>
        </tendon>
      </mujoco>)",
                   {0.2, 0.3, 0.4, 0.92, 0.2, -0.3, 0.15, 0.4, 0.05},
                   {0.5, -0.4, 0.3, 0.7, -0.5, 0.9, 1.3, -0.8});

  // Path-reversal symmetry on a geom + site tendon (tensionref="mean").
  {
    static constexpr char kRevXml[] = R"(
    <mujoco>
      <option gravity="0 0 -10"/>
      <worldbody>
        <body name="b0" pos="-0.8 -0.3 0">
          <joint type="slide" axis="0 -1 0"/>
          <geom size="0.04" mass="1"/>
          <site name="s0"/>
        </body>
        <body name="sheave" pos="-0.2 0.2 0">
          <joint type="hinge" axis="0 0 1" damping="1"/>
          <geom name="cyl" type="cylinder" size="0.12 0.1" mass="1"/>
        </body>
        <site name="side" pos="-0.2 0.5 0"/>
        <site name="peg" pos="0.3 0.2 0"/>
        <body name="b1" pos="0.8 -0.3 0">
          <joint type="slide" axis="0 -1 0"/>
          <geom size="0.04" mass="2"/>
          <site name="s1"/>
        </body>
      </worldbody>
      <tendon>
        <spatial name="fwd" stiffness="500" springlength="0 1.5"
                 tensionref="mean">
          <site site="s0"/>
          <geom geom="cyl" sidesite="side" capstan="0.4"/>
          <site site="peg" capstan="0.3"/>
          <site site="s1"/>
        </spatial>
        <spatial name="rev" stiffness="500" springlength="0 1.5"
                 tensionref="mean">
          <site site="s1"/>
          <site site="peg" capstan="0.3"/>
          <geom geom="cyl" sidesite="side" capstan="0.4"/>
          <site site="s0"/>
        </spatial>
      </tendon>
    </mujoco>)";
    char error[1024];
    MjModelPtr m = LoadModelFromString(kRevXml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    d->qvel[0] = 0.2;
    d->qvel[1] = -0.3;
    d->qvel[2] = 0.5;
    mj_forward(m.get(), d.get());
    EXPECT_NEAR(d->ten_length[0], d->ten_length[1], MjTol(1e-12, 1e-5));
    EXPECT_NEAR(d->cap_beta[0], d->cap_beta[3], MjTol(1e-12, 1e-5));
    EXPECT_NEAR(d->cap_beta[1], d->cap_beta[2], MjTol(1e-12, 1e-5));
    EXPECT_NEAR(d->cap_weight[0] + d->cap_weight[3], 1.0, MjTol(1e-12, 1e-5));
    EXPECT_NEAR(d->cap_weight[1] + d->cap_weight[2], 1.0, MjTol(1e-12, 1e-5));
    int nnz = m->ten_J_rownnz[0];
    ASSERT_EQ(nnz, m->ten_J_rownnz[1]);
    for (int k = 0; k < nnz; k++) {
      EXPECT_NEAR(d->ten_Jslip[0 * nnz + k], -d->ten_Jslip[3 * nnz + k],
                  MjTol(1e-12, 1e-5));
      EXPECT_NEAR(d->ten_Jslip[1 * nnz + k], -d->ten_Jslip[2 * nnz + k],
                  MjTol(1e-12, 1e-5));
    }
  }
}

// tensionref="mean" excludes turns wound on a spool drum from group weights
TEST_F(CoreSmoothTest, CapstanSpoolMeanExcludesDrumTurns) {
  char error[1024];

  // Weights, ten_Jslip, and cap_beta are independent of spool turns across
  //    single-spool, spool+frictionless-idler, and spool+frictional-idler
  //    paths; first/last weights remain exact 0/1.
  auto make_spool_xml = [](double turns) {
    string t = std::to_string(turns);
    return R"(
      <mujoco>
        <default><geom contype="0" conaffinity="0"/></default>
        <worldbody>
          <body name="d1" pos="0 0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum1" type="cylinder" size="0.1 0.5"/>
            <site name="a1" pos="0 -0.1 0"/>
          </body>
          <site name="p1" pos="0.4 -0.1 0"/>
          <site name="e1" pos="0.7 0.2 0"/>

          <body name="d2" pos="0 1.5 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum2" type="cylinder" size="0.1 0.5"/>
            <site name="a2" pos="0 -0.1 0"/>
          </body>
          <geom name="idl2" type="cylinder" pos="0.4 1.5 0" size="0.1 0.5"/>
          <site name="sd2" pos="0.4 1.3 0"/>
          <site name="p2" pos="0.7 1.7 0"/>
          <site name="e2" pos="1.0 2.0 0"/>

          <body name="d3" pos="0 3.0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="drum3" type="cylinder" size="0.1 0.5"/>
            <site name="a3" pos="0 -0.1 -0.1"/>
          </body>
          <body name="b3" pos="0.5 3.0 0">
            <joint type="hinge" axis="0 0 1"/>
            <geom name="idl3" type="cylinder" size="0.1 0.5"/>
          </body>
          <site name="sd3" pos="0.5 2.8 0"/>
          <site name="e3" pos="0.7 3.2 0.2"/>
        </worldbody>
        <tendon>
          <spatial name="single_mean" stiffness="100" tensionref="mean">
            <site site="a1"/>
            <geom geom="drum1" turns=")" +
           t + R"("/>
            <site site="p1" capstan="0.3"/>
            <site site="e1"/>
          </spatial>
          <spatial name="single_first" stiffness="100" tensionref="first">
            <site site="a1"/>
            <geom geom="drum1" turns=")" +
           t + R"("/>
            <site site="p1" capstan="0.3"/>
            <site site="e1"/>
          </spatial>
          <spatial name="single_last" stiffness="100" tensionref="last">
            <site site="a1"/>
            <geom geom="drum1" turns=")" +
           t + R"("/>
            <site site="p1" capstan="0.3"/>
            <site site="e1"/>
          </spatial>
          <spatial name="chain_nf_mean" stiffness="100" tensionref="mean">
            <site site="a2"/>
            <geom geom="drum2" turns=")" +
           t + R"("/>
            <geom geom="idl2" sidesite="sd2"/>
            <site site="p2" capstan="0.3"/>
            <site site="e2"/>
          </spatial>
          <spatial name="chain_f_mean" stiffness="100" tensionref="mean">
            <site site="a3"/>
            <geom geom="drum3" turns=")" +
           t + R"("/>
            <geom geom="idl3" sidesite="sd3" capstan="0.3"/>
            <site site="e3"/>
          </spatial>
        </tendon>
      </mujoco>)";
  };

  MjModelPtr m_ref =
      LoadModelFromString(make_spool_xml(1.0), error, sizeof(error));
  ASSERT_THAT(m_ref.get(), NotNull()) << error;
  MjDataPtr d_ref = MakeData(m_ref);
  mj_fwdPosition(m_ref.get(), d_ref.get());

  // Analytic check for single_mean: free head = ||p1 - a1|| = 0.4, tail =
  // sqrt(0.3^2+0.3^2)
  const mjtNum head = 0.4;
  const mjtNum tail = mju_sqrt(0.09 + 0.09);
  EXPECT_NEAR(d_ref->cap_weight[0], tail / (head + tail), MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d_ref->cap_weight[1], 0.0, MjTol(1e-12, 1e-6));  // first
  EXPECT_NEAR(d_ref->cap_weight[2], 1.0, MjTol(1e-12, 1e-6));  // last

  for (double turns : {5.0, 20.0}) {
    MjModelPtr m =
        LoadModelFromString(make_spool_xml(turns), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());

    // ten_length grows by the added drum turns (planar: 2*pi*0.1*(turns-1))
    const mjtNum dlen = 2 * mjPI * 0.1 * (turns - 1.0);
    EXPECT_NEAR(d->ten_length[0] - d_ref->ten_length[0], dlen,
                MjTol(1e-10, 1e-4));
    EXPECT_NEAR(d->ten_length[3] - d_ref->ten_length[3], dlen,
                MjTol(1e-10, 1e-4));
    EXPECT_GT(d->ten_length[4], d_ref->ten_length[4] + 0.5 * dlen);

    // planar single-spool and chain_nf weights/beta/Jslip are identical across
    // turns
    for (int b : {0, 1, 2, 3}) {
      EXPECT_NEAR(d->cap_weight[b], d_ref->cap_weight[b], MjTol(1e-12, 1e-5));
      EXPECT_NEAR(d->cap_beta[b], d_ref->cap_beta[b], MjTol(1e-12, 1e-5));
    }
    EXPECT_EQ(m->nJtenslip, m_ref->nJtenslip);
    for (int k = 0; k < m->ten_J_rownnz[0]; k++) {
      EXPECT_NEAR(d->ten_Jslip[m->tendon_slipadr[0] + k],
                  d_ref->ten_Jslip[m_ref->tendon_slipadr[0] + k],
                  MjTol(1e-12, 1e-5));
    }
    // helical chain_f keeps ten_length growing while weight tracks only free
    // helical arc/spans
    EXPECT_GT(d->cap_weight[4], 0.1);
    EXPECT_LT(d->cap_weight[4], 0.9);
  }

  // Symmetric belt matching reel_to_reel.xml geometry (r=0.08, mu=0.3,
  // theta=pi,
  //    Tref=100 N): constant cap_weight=0.5 and idler slip torque (~7.0272 Nm)
  //    as drum turns sweep 0.5..20, and continuous cap_weight through payout at
  //    20 turns.
  const mjtNum r = 0.08;
  const mjtNum E = mju_exp(0.3 * mjPI);
  const mjtNum tau_slip_exact = r * 100.0 * 2.0 * (E - 1.0) / (E + 1.0);
  const mjtNum free_len = 0.5 + mjPI * r + 0.5;
  const char* kBeltXml = R"(
    <mujoco>
      <option solver="Newton" tolerance="1e-12" gravity="0 0 0"/>
      <default><geom contype="0" conaffinity="0"/></default>
      <worldbody>
        <body name="shaft" pos="-.25 0 .5">
          <joint name="shaft" type="hinge" axis="0 -1 0"/>
          <geom name="drumA" type="cylinder" size=".08 .02" zaxis="0 1 0" mass=".5"/>
          <site name="anchorA" pos="0 0 .08"/>
        </body>
        <site name="tail_end" pos="-.25 0 .42"/>
        <site name="eye" pos=".20 0 .42"/>
        <site name="idler_side" pos=".38 0 .57"/>
        <body name="idler" pos=".25 0 .5">
          <joint name="idler" type="hinge" axis="0 -1 0"/>
          <geom name="idler" type="cylinder" size=".08 .02" zaxis="0 1 0" mass="1"/>
        </body>
      </worldbody>
      <tendon>
        <spatial name="belt" stiffness="2000" springlength="0 1"
                 tensionref="mean" solreffriction=".004 1" solimpfriction=".999 .999">
          <site site="anchorA"/>
          <geom geom="drumA" turns="20"/>
          <geom geom="idler" sidesite="idler_side" capstan=".3"/>
          <site site="eye"/>
          <site site="tail_end"/>
        </spatial>
      </tendon>
    </mujoco>)";
  MjModelPtr mr = LoadModelFromString(kBeltXml, error, sizeof(error));
  ASSERT_THAT(mr.get(), NotNull()) << error;
  MjDataPtr dr = MakeData(mr);
  for (double rem_turns : {0.5, 2.0, 7.5, 15.0, 20.0}) {
    mj_resetData(mr.get(), dr.get());
    double paid = 20.0 - rem_turns;
    dr->qpos[0] = -paid * 2.0 * mjPI;
    // Set rest length so elastic stretch is exactly 0.05 m -> Tref = 100 N.
    mjtNum l_tot = rem_turns * 2.0 * mjPI * r + free_len;
    mr->tendon_lengthspring[1] = l_tot - 0.05;
    dr->qvel[1] = 20.0;  // sliding idler at capstan bound
    mj_forward(mr.get(), dr.get());
    EXPECT_NEAR(dr->ten_length[0], l_tot, MjTol(1e-7, 1e-3))
        << "rem_turns=" << rem_turns;
    EXPECT_NEAR(dr->cap_weight[0], 0.5, MjTol(1e-7, 1e-4))
        << "rem_turns=" << rem_turns;
    EXPECT_NEAR(mju_abs(dr->qfrc_constraint[1]), tau_slip_exact,
                MjTol(1e-2, 0.2))
        << "rem_turns=" << rem_turns;
  }
  // Payout continuity at 20 turns (drumA transitions from wound to unwound).
  dr->qpos[0] = -(20.0 - 1e-4) * 2.0 * mjPI;
  mj_fwdPosition(mr.get(), dr.get());
  int wrap_before = dr->ten_wrapnum[0];
  mjtNum w_before = dr->cap_weight[0];
  dr->qpos[0] = -(20.0 + 1e-4) * 2.0 * mjPI;
  mj_fwdPosition(mr.get(), dr.get());
  int wrap_after = dr->ten_wrapnum[0];
  mjtNum w_after = dr->cap_weight[0];
  EXPECT_EQ(wrap_before - wrap_after, 2);
  EXPECT_NEAR(w_before, w_after, 1e-3);

  // Exact ltot == 0 guard with all sites coincident inside the drum.
  const char* kZeroExactXml = R"(
  <mujoco>
    <default>
      <geom contype="0" conaffinity="0"/>
    </default>
    <worldbody>
      <body>
        <joint type="hinge" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size="0.5 0.2"/>
        <site name="a" pos="0.1 0 0"/>
      </body>
      <site name="b" pos="0.1 0 0"/>
      <site name="c" pos="0.1 0 0"/>
    </worldbody>
    <tendon>
      <spatial stiffness="100" tensionref="mean">
        <site site="a"/>
        <geom geom="drum" turns="2"/>
        <site site="b" capstan="0.3"/>
        <site site="c"/>
      </spatial>
    </tendon>
  </mujoco>)";
  MjModelPtr mze = LoadModelFromString(kZeroExactXml, error, sizeof(error));
  ASSERT_THAT(mze.get(), NotNull()) << error;
  MjDataPtr dze = MakeData(mze);
  mj_fwdPosition(mze.get(), dze.get());
  EXPECT_NEAR(dze->ten_length[0], 0.0, MjTol(1e-12, 1e-6));
  EXPECT_NEAR(dze->cap_weight[0], 0.5, MjTol(1e-12, 1e-6));

  // Bounded jump when spool wrap is skipped with 50 turns wound on the drum.
  auto make_skip_xml = [](double x_end) {
    return R"(
    <mujoco>
      <default>
        <geom contype="0" conaffinity="0"/>
      </default>
      <worldbody>
        <body>
          <joint type="hinge" axis="0 0 1"/>
          <geom name="drum" type="cylinder" size="0.1 0.2"/>
          <site name="a" pos="0 0.1 0"/>
        </body>
        <site name="p" pos=")" +
           std::to_string(x_end) + R"( 0 0"/>
        <site name="e" pos="0.5 0 0"/>
      </worldbody>
      <tendon>
        <spatial stiffness="100" tensionref="mean">
          <site site="a"/>
          <geom geom="drum" turns="50"/>
          <site site="p" capstan="0.3"/>
          <site site="e"/>
        </spatial>
      </tendon>
    </mujoco>)";
  };
  MjModelPtr mo =
      LoadModelFromString(make_skip_xml(0.11).c_str(), error, sizeof(error));
  MjModelPtr mi =
      LoadModelFromString(make_skip_xml(0.09).c_str(), error, sizeof(error));
  ASSERT_THAT(mo.get(), NotNull()) << error;
  ASSERT_THAT(mi.get(), NotNull()) << error;
  MjDataPtr do_ = MakeData(mo), di = MakeData(mi);
  mj_fwdPosition(mo.get(), do_.get());
  mj_fwdPosition(mi.get(), di.get());
  EXPECT_GT(do_->ten_length[0] - di->ten_length[0], 20.0);
  EXPECT_LT(mju_abs(do_->cap_weight[0] - di->cap_weight[0]), 0.25);
}

// mj_tendon stack scratch for frictional tendons does not grow with ntendon
TEST_F(CoreSmoothTest, CapstanTendonStackDoesNotGrowWithTendons) {
  constexpr int kLinks = 30;
  constexpr int kBends = 8;
  auto make_xml = [&](int ntendon, const char* memory) {
    string xml = "<mujoco><size memory=\"" + string(memory) + "\"/>";
    xml += "<option><flag frictionloss=\"disable\"/></option><worldbody>";
    xml += "<site name=\"base\" pos=\"0 0 0.1\"/>";
    for (int i = 0; i < kLinks; i++) {
      xml += "<body pos=\"" + string(i ? "0.1" : "0") + " 0 0\">";
      xml += "<joint axis=\"0 0 1\"/><geom size=\"0.02\"/>";
      xml += "<site name=\"s" + std::to_string(i) + "\" pos=\"0.05 " +
             string(i % 2 ? "0.05" : "-0.05") + " 0\"/>";
    }
    for (int i = 0; i < kLinks; i++) xml += "</body>";
    xml += "</worldbody><tendon>";
    for (int t = 0; t < ntendon; t++) {
      xml += "<spatial stiffness=\"100\"><site site=\"base\"/>";
      for (int b = 0; b < kBends; b++) {
        xml += "<site site=\"s" + std::to_string(3 * b + 2) +
               "\" capstan=\"0.3\"/>";
      }
      xml += "<site site=\"s" + std::to_string(kLinks - 1) + "\"/></spatial>";
    }
    xml += "</tendon></mujoco>";
    return xml;
  };

  // peak stack use of mj_tendon alone
  mjtSize stack[2];
  int ntendon[2] = {1, 40};
  for (int i = 0; i < 2; i++) {
    char error[1024];
    MjModelPtr m =
        LoadModelFromString(make_xml(ntendon[i], "1M"), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    d->maxuse_stack = 0;
    mj_tendon(m.get(), d.get());
    stack[i] = d->maxuse_stack;
  }
  EXPECT_LT(stack[1], 2 * stack[0]);

  // many frictional tendons fit in a small arena
  char error[1024];
  MjModelPtr m = LoadModelFromString(make_xml(40, "64K"), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  EXPECT_THAT(MjuErrorMessageFrom(mj_forward)(m.get(), d.get()), IsEmpty());
}

TEST_F(CoreSmoothTest, CapstanChainSiteOnCylinderSurface) {
  auto beta = [](const char* fmt, auto... a) -> std::pair<mjtNum, mjtNum> {
    char xml[1024];
    std::snprintf(xml, sizeof(xml), fmt, a...);
    MjModelPtr m = LoadModelFromString(xml);
    if (!m) return {-1, -1};
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    return {d->cap_beta[0], m->ncap > 1 ? d->cap_beta[1] : 0};
  };
  const char* kChain = R"(<mujoco><default><tendon stiffness="1"/></default>
  <worldbody><site name="s0" pos="%g -1 0"/><site name="s1" pos="%g 0 0"/>
  <geom name="c0" type="cylinder" size=".25 .1" pos="%g 0 0"/>
  <site name="d0" pos="%g .5 0"/><site name="d1" pos="%g .5 0"/>
  <geom name="c1" type="cylinder" size=".25 .1" pos="%g 0 0"/>
  <site name="s2" pos="%g 0 0"/><site name="s3" pos="%g -1 0"/>
  </worldbody><tendon><spatial><site site="s0"/><site site="s1" capstan=".5"/>
  <geom geom="c0" sidesite="d0"/><geom geom="c1" sidesite="d1"/>
  <site site="s2" capstan=".5"/><site site="s3"/></spatial></tendon></mujoco>)";
  for (double x : {0.25, 128.0}) {
    auto [b0, b1] =
        beta(kChain, x - 1, x - .25, x, x, x + 2, x + 2, x + 2.25, x + 3);
    EXPECT_NEAR(b0, 0.5 * std::acos(0.8), MjTol(1e-12, 1e-5)) << x;
    EXPECT_NEAR(b1, 0.5 * std::acos(0.8), MjTol(1e-12, 1e-5)) << x;
  }
  const char* kSpool = R"(<mujoco><worldbody><site name="s0" pos="%g -1 0"/>
  <body pos="%g 0 0"><joint axis="0 0 1"/><site name="s1" pos="-.2502 0 0"/>
  <geom name="g" type="cylinder" size=".25 .1"/></body>
  <site name="s2" pos="%g -1 0"/></worldbody><tendon><spatial stiffness="1">
  <site site="s0"/><site site="s1" capstan=".5"/><geom geom="g" turns="2"/>
  <site site="s2"/></spatial></tendon></mujoco>)";
  EXPECT_NEAR(beta(kSpool, 1023., 1024., 1025.).first,
              beta(kSpool, -1., 0., 1.).first, MjTol(1e-10, 2e-3));
}

// shipped capstan examples match their documented hold/slip and drum tensions
TEST_F(CoreSmoothTest, CapstanExampleModels) {
  auto load = [](const char* rel, MjModelPtr* out) {
    char err[1024];
    out->reset(
        mj_loadXML(GetModelPath(rel).c_str(), nullptr, err, sizeof(err)));
    ASSERT_THAT(out->get(), NotNull()) << rel << ": " << err;
  };
  auto qadr = [](const mjModel* m, const char* j) {
    return m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, j)];
  };
  auto vadr = [](const mjModel* m, const char* j) {
    return m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, j)];
  };

  // capstan_wrap: holds at "hold"; min_wrap already sits on the pad, so swing
  // down from "hold" using min_wrap's ctrl and confirm the load drops
  MjModelPtr m;
  ASSERT_NO_FATAL_FAILURE(load("tendon/capstan_wrap.xml", &m));
  MjDataPtr d = MakeData(m);
  int lq = qadr(m.get(), "load"), lv = vadr(m.get(), "load");
  int k_hold = mj_name2id(m.get(), mjOBJ_KEY, "hold");
  mj_resetDataKeyframe(m.get(), d.get(), k_hold);
  mjtNum q0 = d->qpos[lq];
  while (d->time < 0.2) mj_step(m.get(), d.get());
  EXPECT_NEAR(d->qpos[lq], q0, MjTol(2e-3, 3e-3));
  EXPECT_LT(std::abs(d->qvel[lv]), MjTol(1e-3, 5e-3));
  mj_resetDataKeyframe(m.get(), d.get(), k_hold);
  d->ctrl[0] = m->key_ctrl[mj_name2id(m.get(), mjOBJ_KEY, "min_wrap")];
  while (d->time < 0.3) mj_step(m.get(), d.get());
  EXPECT_LT(d->qpos[lq], q0 - 0.05);
  EXPECT_LT(d->qvel[lv], -0.2);

  // capstan_turns: from rest, loads 1-2 land, 3 creeps at bound, 4 holds
  ASSERT_NO_FATAL_FAILURE(load("tendon/capstan_turns.xml", &m));
  d = MakeData(m);
  while (d->time < 1.8) mj_step(m.get(), d.get());
  EXPECT_LT(d->qpos[qadr(m.get(), "load1")], -0.53);
  EXPECT_LT(d->qpos[qadr(m.get(), "load2")], -0.53);
  EXPECT_NEAR(d->qvel[vadr(m.get(), "load3")], -0.038, 0.005);
  EXPECT_LT(std::abs(d->qvel[vadr(m.get(), "load4")]), MjTol(1e-4, 1e-4));
  auto rel_ratio = [&](int t) {
    int a = m->tendon_capadr[t], n = m->tendon_capnum[t];
    mjtNum t0 = d->ten_tref[t], tn = t0, sb = 0;
    for (int r = d->ne; r < d->ne + d->nf; ++r) {
      int b = d->efc_id[r] - a;
      if (d->efc_type[r] == mjCNSTR_FRICTION_CAPSTAN && b >= 0 && b < n) {
        mjtNum w = d->cap_weight[a + b], f = d->efc_force[r];
        t0 -= w * f;
        tn += (1 - w) * f;
      }
    }
    for (int b = 0; b < n; ++b) sb += d->cap_beta[a + b];
    return t0 / (tn * mju_exp(sb));
  };
  EXPECT_NEAR(rel_ratio(2), 1, MjTol(1e-3, 5e-3));
  EXPECT_LT(rel_ratio(3), 0.8);

  // capstan_drum: scale tensions (k * qpos) and drum speed at keyframes
  ASSERT_NO_FATAL_FAILURE(load("tendon/capstan_drum.xml", &m));
  d = MakeData(m);
  int jl = mj_name2id(m.get(), mjOBJ_JOINT, "scale_L");
  int jr = mj_name2id(m.get(), mjOBJ_JOINT, "scale_R");
  const struct {
    const char* key;
    mjtNum tL, tR;
    bool stick;
  } kCases[] = {
      {"clear", 20, 20, true},
      {"deep_rest", 50, 50, true},
      {"deep_stick", 30, 70, true},
      {"deep_slip_cw", 20, 80, false},
  };
  for (const auto& c : kCases) {
    mj_resetDataKeyframe(m.get(), d.get(),
                         mj_name2id(m.get(), mjOBJ_KEY, c.key));
    while (d->time < 0.2) mj_step(m.get(), d.get());
    mjtNum tL = m->jnt_stiffness[jl] * d->qpos[m->jnt_qposadr[jl]];
    mjtNum tR = m->jnt_stiffness[jr] * d->qpos[m->jnt_qposadr[jr]];
    EXPECT_NEAR(tL, c.tL, MjTol(0.05, 0.1)) << c.key;
    EXPECT_NEAR(tR, c.tR, MjTol(0.05, 0.1)) << c.key;
    mjtNum sv = d->qvel[vadr(m.get(), "spin")];
    if (c.stick) {
      EXPECT_LT(std::abs(sv), MjTol(1e-3, 5e-3)) << c.key;
      EXPECT_NEAR(tR - tL, 10 * d->ctrl[1], MjTol(0.05, 0.1)) << c.key;
    } else {
      EXPECT_GT(sv, 0.5) << c.key;
    }
  }
  // capstan_sites: steady-cycle travel of first weight exceeds 3x the last
  ASSERT_NO_FATAL_FAILURE(load("tendon/capstan_sites.xml", &m));
  d = MakeData(m);
  int w0 = qadr(m.get(), "w0"), w4 = qadr(m.get(), "w4");
  mjtNum lo0 = 1, hi0 = -1, lo4 = 1, hi4 = -1;
  while (d->time < 13.0) {
    mj_step(m.get(), d.get());
    if (d->time >= 10.0) {
      lo0 = mju_min(lo0, d->qpos[w0]);
      hi0 = mju_max(hi0, d->qpos[w0]);
      lo4 = mju_min(lo4, d->qpos[w4]);
      hi4 = mju_max(hi4, d->qpos[w4]);
    }
  }
  EXPECT_GT(hi0 - lo0, 3 * (hi4 - lo4));
  EXPECT_GT(hi0 - lo0, 0.05);
  // capstan_scales: pull_slip holds tension ratio near e^(mu * pi)
  ASSERT_NO_FATAL_FAILURE(load("tendon/capstan_scales.xml", &m));
  d = MakeData(m);
  mj_resetDataKeyframe(m.get(), d.get(),
                       mj_name2id(m.get(), mjOBJ_KEY, "pull_slip"));
  while (d->time < 0.2) mj_step(m.get(), d.get());
  mjtNum ratio =
      d->qpos[qadr(m.get(), "scale_R")] / d->qpos[qadr(m.get(), "scale_L")];
  EXPECT_NEAR(ratio, mju_exp(0.35 * mjPI), MjTol(0.05, 0.05));
}

static const char* const kTen_offtree =
    "engine/testdata/core_smooth/ten_armature_offtree.xml";

TEST_F(CoreSmoothTest, TendonArmature) {
  mock_warning_handler.ExpectWarnings(
      "inertial coupling between branches is not modeled");
  const std::string xml_path = GetTestDataFilePath(kTen_offtree);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;
  int nv = m->nv;
  mjData* d = mj_makeData(m);

  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;

    mj_forward(m, d);

    // get full M, includes both CRB and tendon inertia
    vector<mjtNum> M(nv * nv);
    mj_fullM(m, d, M.data());

    // put only CRB inertia in M2
    mj_crb(m, d);
    vector<mjtNum> M2(nv * nv);
    mj_fullM(m, d, M2.data());

    vector<mjtNum> ten_J(nv);       // tendon Jacobian
    vector<mjtNum> ten_M(nv * nv);  // tendon inertia

    // add tendon inertias to M2 using outer product
    for (int j = 0; j < m->ntendon; j++) {
      // get tendon Jacobian
      int rowadr = m->ten_J_rowadr[j];
      int* rownnz = m->ten_J_rownnz + j;
      int zero = 0;
      mju_sparse2dense(ten_J.data(), d->ten_J + rowadr, 1, nv, rownnz, &zero,
                       m->ten_J_colind + rowadr);

      // get tendon inertia only, using outer product
      mju_mulMatMat(ten_M.data(), ten_J.data(), ten_J.data(), nv, 1, nv);
      mju_scl(ten_M.data(), ten_M.data(), m->tendon_armature[j], nv * nv);

      // manually add values, at nonzeros only
      for (int i = 0; i < nv * nv; i++) {
        if (M[i]) M2[i] += ten_M[i];
      }
    }

    // expect matrices to match
    EXPECT_THAT(M2, Pointwise(MjNear(1e-9, 1e-5), M));
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

static const char* const kTen_i0 =
    "engine/testdata/core_smooth/ten_armature_0.xml";
static const char* const kTen_i1 =
    "engine/testdata/core_smooth/ten_armature_1.xml";
static const char* const kTen_i2 =
    "engine/testdata/core_smooth/ten_armature_2.xml";
static const char* const kTen_i3 =
    "engine/testdata/core_smooth/ten_armature_3.xml";
static const char* const kTen_i4 =
    "engine/testdata/core_smooth/ten_armature_4.xml";

TEST_F(CoreSmoothTest, TendonArmatureConservesEnergy) {
  for (const char* local_path : {kTen_i0, kTen_i1, kTen_i2, kTen_i3, kTen_i4}) {
    const std::string xml_path = GetTestDataFilePath(local_path);
    char error[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;
    mjData* d = mj_makeData(m);

    for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
      m->opt.jacobian = sparsity;

      mj_resetDataKeyframe(m, d, 0);
      mj_forward(m, d);

      double energy_0 = d->energy[0] + d->energy[1];

      double eps = std::max(energy_0, 1.0) * 1e-5;
      while (d->time < 1) {
        mjtNum time = d->time;
        mj_step(m, d);
        ASSERT_GT(d->time, time) << "Divergence detected";
        mjtNum energy_t = d->energy[0] + d->energy[1];
        EXPECT_NEAR(energy_t, energy_0, MjTol(eps, 3 * eps));
      }
    }
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

TEST_F(CoreSmoothTest, TendonArmatureConservesMomentum) {
  const std::string xml_path = GetTestDataFilePath(kTen_i4);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;
  mjData* d = mj_makeData(m);

  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;

    mj_resetData(m, d);
    mj_forward(m, d);

    // this model contains subtreelinvel and subtreeangmom sensors
    vector<mjtNum> sdata_0 = AsVector(d->sensordata, m->nsensordata);
    EXPECT_THAT(sdata_0, Each(MjNear(0.0, 1e-15, 1e-7)));
    while (d->time < 1) {
      mjtNum time = d->time;
      mj_step(m, d);
      ASSERT_GT(d->time, time) << "Divergence detected";
      vector<mjtNum> sdata_t = AsVector(d->sensordata, m->nsensordata);
      EXPECT_THAT(sdata_t, Pointwise(MjNear(1e-5, 5e-4), sdata_0));
    }

    // momentum is conserved nontrivially (velocities are non-zero)
    EXPECT_GT(d->energy[1], 0);
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

static const char* const kTen_i0_equiv =
    "engine/testdata/core_smooth/ten_armature_0_equiv.xml";
static const char* const kTen_i1_equiv =
    "engine/testdata/core_smooth/ten_armature_1_equiv.xml";

TEST_F(CoreSmoothTest, TendonInertiaEquivalent) {
  for (const char* lpath : {kTen_i0, kTen_i1}) {
    // load tendon model
    const std::string path = GetTestDataFilePath(lpath);
    char error[1024];
    mjModel* m = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;
    int gid = mj_name2id(m, mjOBJ_GEOM, "query");
    mjData* d = mj_makeData(m);

    if (m->nkey) mj_resetDataKeyframe(m, d, 0);

    // load equivalent model
    const char* lpath_e = lpath == kTen_i0 ? kTen_i0_equiv : kTen_i1_equiv;
    const std::string path_e = GetTestDataFilePath(lpath_e);
    mjModel* m_e = mj_loadXML(path_e.c_str(), nullptr, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;
    int gid_e = mj_name2id(m_e, mjOBJ_GEOM, "query");
    mjData* d_e = mj_makeData(m_e);

    if (m_e->nkey) mj_resetDataKeyframe(m_e, d_e, 0);

    // the equality constraint in kTen_i1_equiv reduces precision
    double eps = lpath == kTen_i0 ? 1e-6 : 1e-3;

    while (d->time < 1) {
      mjtNum time = d->time;
      mj_step(m, d);
      ASSERT_GT(d->time, time) << "Divergence detected";
      vector<mjtNum> xpos = AsVector(d->geom_xpos + 3 * gid, 3);

      time = d_e->time;
      mj_step(m_e, d_e);
      ASSERT_GT(d_e->time, time) << "Divergence detected";
      vector<mjtNum> xpos_e = AsVector(d_e->geom_xpos + 3 * gid_e, 3);
      EXPECT_THAT(xpos, Pointwise(MjNear(eps, 10 * eps), xpos_e));
    }
    mj_deleteData(d);
    mj_deleteModel(m);
    mj_deleteData(d_e);
    mj_deleteModel(m_e);
  }
}

// --------------------------- connect constraint ------------------------------

// test that bodies hanging on connects lead to expected force sensor readings
void TestConnect(const char* const filepath) {
  const std::string xml_path = GetTestDataFilePath(filepath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model);
  // settle physics:
  for (int i = 0; i < 1000; i++) {
    mj_step(model, data);
  }
  for (int i = 0; i < 3; i++) {
    EXPECT_THAT(data->sensordata[i] - model->sensor_user[i],
                MjNear(0, 1e-6, 2e-4));
  }
  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(CoreSmoothTest, RnePostConnectForceSlide) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/connect/force_slide.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostConnectForceSlideRotated) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/connect/force_slide_rotated.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostConnectForceFree) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/connect/force_free.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostConnectTorque) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/connect/torque_free.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostConnectMultipleConstraints) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/connect/multiple_constraints.xml";
  TestConnect(kModelFilePath);
}

// --------------------------- weld constraint ---------------------------------

// test that all sensors read their expected values once the physics settles
void TestSensors(const char* const filepath, mjtNum tol = MjTol(1e-6, 5e-5)) {
  const std::string xml_path = GetTestDataFilePath(filepath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model);
  // settle physics:
  for (int i = 0; i < 1000; i++) {
    mj_step(model, data);
  }
  for (int sensor_index = 0; sensor_index < model->nsensor; sensor_index++) {
    for (int i = 0; i < 3; i++) {
      EXPECT_NEAR(data->sensordata[model->sensor_adr[sensor_index] + i],
                  model->sensor_user[model->nuser_sensor * sensor_index + i],
                  tol);
    }
  }
  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(CoreSmoothTest, RnePostWeldForceFree) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/force_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostWeldForceFreeRotated) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/force_free_rotated.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostWeldForceTorqueFree) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/force_torque_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostWeldForceTorqueFreeRotated) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/force_torque_free_rotated.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostWeldForceTorqueLever) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/force_torque_lever.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostWeldForceTorqueLeverRotated) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/"
      "force_torque_lever_rotated.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, WeldRatioForceFree) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/tfratio0_force_free.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, WeldRatioForceSlide) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/tfratio0_force_slide.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, WeldRatioTorqueFree) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/tfratio0_torque_free.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, WeldRatioForceSlideRotated) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/"
      "tfratio0_force_slide_rotated.xml";
  TestConnect(kModelFilePath);
}

TEST_F(CoreSmoothTest, WeldRatioMultipleConstraints) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/weld/"
      "tfratio0_multiple_constraints.xml";
  TestConnect(kModelFilePath);
}

// --------------------------- spatial tendons ---------------------------------

TEST_F(CoreSmoothTest, RnePostTendonSpring) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/spring_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostTendonLimit) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/limit_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostTendonActuator) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/actuator_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostTendonFrictionloss) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/frictionloss_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostTendonEquality) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/equality_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostTendonPulley) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/pulley_free.xml";
  TestSensors(kModelFilePath);
}

TEST_F(CoreSmoothTest, RnePostTendonWrap) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/wrap_free.xml";
  TestSensors(kModelFilePath, MjTol(1e-5, 2e-4));
}

// fixed tendons act through the joints: nothing to attribute to the bodies
TEST_F(CoreSmoothTest, RnePostTendonFixed) {
  constexpr char kModelFilePath[] =
      "engine/testdata/core_smooth/rne_post/tendon/fixed_slide.xml";
  TestSensors(kModelFilePath);
}

// --------------------------- geom chains -------------------------------------

// two cylinders, the second one on a slider; a single-geom tendon over the
// first
static constexpr char kChainLiftXml[] = R"(
<mujoco>
  <worldbody>
    <site name="a" pos="-1 0 -.2"/>
    <geom name="c1" type="cylinder" size=".1 .1"/>
    <site name="s1" pos="0 .2 0"/>
    <body name="slider" pos="1 0 .5">
      <joint name="slide" type="slide" axis="0 1 0"/>
      <geom name="c2" type="cylinder" size=".1 .1"/>
      <site name="s2" pos="0 .2 0"/>
    </body>
    <site name="b" pos="2 0 .3"/>
  </worldbody>
  <tendon>
    <spatial name="chain">
      <site site="a"/>
      <geom geom="c1" sidesite="s1"/>
      <geom geom="c2" sidesite="s2"/>
      <site site="b"/>
    </spatial>
    <spatial name="single">
      <site site="a"/>
      <geom geom="c1" sidesite="s1"/>
      <site site="b"/>
    </spatial>
  </tendon>
</mujoco>
)";

// lift-off by translating a cylinder: wrap points, continuity, single-geom
// limit
TEST_F(CoreSmoothTest, TendonChainLiftOff) {
  char error[1024];
  MjModelPtr mptr = LoadModelFromString(kChainLiftXml, error, sizeof(error));
  ASSERT_THAT(mptr, NotNull()) << error;
  mjModel* model = mptr.get();
  mjData* data = mj_makeData(model);

  // both cylinders touched: site, two points per cylinder, site
  mj_forward(model, data);
  EXPECT_EQ(data->ten_wrapnum[0], 6);
  EXPECT_THAT(AsVector(data->wrap_obj + data->ten_wrapadr[0], 6),
              ElementsAre(-1, 0, 0, 1, 1, -1));

  // slide the second cylinder down until it lifts off
  mjtNum prev = data->ten_length[0];
  int lifted = 0;
  for (int i = 1; i <= 100; i++) {
    data->qpos[0] = -0.5 * i / 100;
    mj_forward(model, data);
    EXPECT_LT(mju_abs(data->ten_length[0] - prev), 0.006);
    prev = data->ten_length[0];
    if (data->ten_wrapnum[0] == 4) {
      lifted++;
    } else {
      EXPECT_EQ(data->ten_wrapnum[0], 6);
    }
  }
  EXPECT_GT(lifted, 10);

  // lifted: same as the single-geom tendon
  EXPECT_EQ(data->ten_wrapnum[0], 4);
  EXPECT_NEAR(data->ten_length[0], data->ten_length[1], MjTol(1e-12, 1e-5));
  for (int j = 0; j < 4; j++) {
    for (int k = 0; k < 3; k++) {
      EXPECT_NEAR(data->wrap_xpos[3 * (data->ten_wrapadr[0] + j) + k],
                  data->wrap_xpos[3 * (data->ten_wrapadr[1] + j) + k],
                  MjTol(1e-12, 1e-5));
    }
  }

  mj_deleteData(data);
}

// axial offsets: the chain unrolls into a helix with constant slope
TEST_F(CoreSmoothTest, TendonChainUnroll) {
  char error[1024];
  MjModelPtr mptr = LoadModelFromString(kChainLiftXml, error, sizeof(error));
  ASSERT_THAT(mptr, NotNull()) << error;
  mjModel* model = mptr.get();
  mjData* data = mj_makeData(model);
  mj_forward(model, data);
  mjtNum len3 = data->ten_length[0];

  // cumulative planar length at the wrap points (arcs of radius 0.1, < pi)
  const mjtNum* x = data->wrap_xpos + 3 * data->ten_wrapadr[0];
  ASSERT_EQ(data->ten_wrapnum[0], 6);
  vector<mjtNum> planar = {0};
  for (int j = 0; j < 5; j++) {
    mjtNum dx = x[3 * j + 3] - x[3 * j], dy = x[3 * j + 4] - x[3 * j + 1];
    mjtNum seg = mju_sqrt(dx * dx + dy * dy);
    if (j % 2) {
      seg = 0.2 * mju_asin(mju_min(seg / 0.2, 1));
    }
    planar.push_back(planar.back() + seg);
  }

  // the axial coordinate is linear in planar length
  mjtNum dz = x[17] - x[2];
  for (int j = 0; j < 6; j++) {
    EXPECT_NEAR(x[3 * j + 2] - x[2], dz * planar[j] / planar[5],
                MjTol(1e-10, 1e-5));
  }

  // length: planar length and the axial offset in quadrature
  EXPECT_NEAR(len3, mju_sqrt(planar[5] * planar[5] + dz * dz),
              MjTol(1e-10, 1e-5));

  mj_deleteData(data);
}

// two-idler cable joint: idler 1 on the joint axis, idler 2 on the second link
static constexpr char kTwoIdlerXml[] = R"(
<mujoco>
  <worldbody>
    <site name="p0" pos=".2 .05 0"/>
    <geom name="idler1" type="cylinder" pos="1 0 0" size=".15 .05"/>
    <site name="s1" pos="1 1 0"/>
    <body name="link2" pos="1 0 0">
      <joint name="elbow" axis="0 0 1"/>
      <geom name="idler2" type="cylinder" pos=".45 0 0" size=".15 .05"/>
      <site name="s2" pos=".45 1 0"/>
      <site name="p1" pos=".9 -.1 0"/>
    </body>
  </worldbody>
  <tendon>
    <spatial>
      <site site="p0"/>
      <geom geom="idler1" sidesite="s1"/>
      <geom geom="idler2" sidesite="s2"/>
      <site site="p1"/>
    </spatial>
  </tendon>
</mujoco>
)";

// lift-off of both idlers across the joint range: lengths against a brute-force
// solver, continuous length and moment arm, moment arm against finite
// differences
TEST_F(CoreSmoothTest, TendonChainTwoIdler) {
  char error[1024];
  MjModelPtr mptr = LoadModelFromString(kTwoIdlerXml, error, sizeof(error));
  ASSERT_THAT(mptr, NotNull()) << error;
  mjModel* model = mptr.get();
  mjData* data = mj_makeData(model);

  auto length = [&](mjtNum angle) {
    data->qpos[0] = angle;
    mj_fwdPosition(model, data);
    return data->ten_length[0];
  };

  // reference lengths
  const mjtNum deg = mjPI / 180;
  EXPECT_NEAR(length(-60 * deg), 1.93175905828621, MjTol(1e-12, 1e-5));
  EXPECT_EQ(data->ten_wrapnum[0], 6);
  EXPECT_NEAR(length(0), 1.77467942560672, MjTol(1e-12, 1e-5));
  EXPECT_EQ(data->ten_wrapnum[0], 6);
  EXPECT_NEAR(length(30 * deg), 1.67365293528029, MjTol(1e-12, 1e-5));
  EXPECT_EQ(data->ten_wrapnum[0], 4);
  EXPECT_NEAR(length(70 * deg), 1.42274653093137, MjTol(1e-12, 1e-5));
  EXPECT_EQ(data->ten_wrapnum[0], 2);

  // sweep: idler 1 lifts off near 7.5 degrees, idler 2 near 57 degrees
  const int nstep = 320;
  const mjtNum h = sizeof(mjtNum) == sizeof(double) ? 1e-6 : 1e-3;
  mjtNum prevlen = 0, prevJ = 0, lift1 = 0, lift2 = 0;
  int prevnum = 6;
  for (int i = 0; i <= nstep; i++) {
    mjtNum angle = (-80 + 160.0 * i / nstep) * deg;
    mjtNum fd = (length(angle + h) - length(angle - h)) / (2 * h);
    mjtNum len = length(angle);
    mjtNum J = data->ten_J[0];
    EXPECT_NEAR(J, fd, MjTol(1e-6, 2e-2)) << "angle " << angle / deg;
    if (i) {
      EXPECT_LT(mju_abs(len - prevlen), 0.5 * deg);
      EXPECT_LT(mju_abs(J - prevJ), 0.02);
    }
    if (prevnum == 6 && data->ten_wrapnum[0] == 4) lift1 = angle / deg;
    if (prevnum == 4 && data->ten_wrapnum[0] == 2) lift2 = angle / deg;
    prevlen = len;
    prevJ = J;
    prevnum = data->ten_wrapnum[0];
  }
  EXPECT_NEAR(lift1, 7.5, 1);
  EXPECT_NEAR(lift2, 57, 1);

  mj_deleteData(data);
}

// envelope theorem: the moment arm of a chain is the sum of its straight
// segments, with cylinders on moving bodies
TEST_F(CoreSmoothTest, TendonChainJacobian) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="a" pos="-1 .3 .1"/>
      <body name="b1">
        <joint name="j1" type="slide" axis="1 1 0"/>
        <joint name="j2" axis="0 0 1" pos=".1 0 0"/>
        <geom name="c1" type="cylinder" size=".15 .1"/>
        <site name="s1" pos="0 .3 0"/>
        <body name="b2" pos="1 0 .2">
          <joint name="j3" axis="0 0 -1" pos="-.2 .1 0"/>
          <geom name="c2" type="cylinder" size=".2 .1" euler="180 0 0"/>
          <site name="s2" pos="0 -.4 0"/>
          <body name="b3" pos="1 0 0">
            <joint name="j4" type="slide" axis="0 1 0"/>
            <geom name="c3" type="cylinder" size=".1 .1"/>
            <site name="s3" pos="0 .3 0"/>
          </body>
        </body>
      </body>
      <site name="b" pos="3 .2 -.3"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="c1" sidesite="s1"/>
        <geom geom="c2" sidesite="s2"/>
        <geom geom="c3" sidesite="s3"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr mptr = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(mptr, NotNull()) << error;
  mjModel* model = mptr.get();
  mjData* data = mj_makeData(model);
  ASSERT_EQ(model->nq, model->nv);

  const mjtNum h = sizeof(mjtNum) == sizeof(double) ? 1e-6 : 1e-3;
  const vector<vector<mjtNum>> qpos = {
      {0, 0, 0, 0}, {0.1, 0.3, -0.4, 0.2}, {-0.2, -0.5, 0.6, -0.3}};
  for (const vector<mjtNum>& q : qpos) {
    // tendon Jacobian (dense)
    mju_copy(data->qpos, q.data(), model->nq);
    mj_fwdPosition(model, data);
    vector<mjtNum> J(model->nv);
    mju_sparse2dense(J.data(), data->ten_J, 1, model->nv, model->ten_J_rownnz,
                     model->ten_J_rowadr, model->ten_J_colind);

    // central finite differences
    for (int j = 0; j < model->nv; j++) {
      mju_copy(data->qpos, q.data(), model->nq);
      data->qpos[j] += h;
      mj_fwdPosition(model, data);
      mjtNum lp = data->ten_length[0];
      data->qpos[j] -= 2 * h;
      mj_fwdPosition(model, data);
      mjtNum lm = data->ten_length[0];
      EXPECT_NEAR(J[j], (lp - lm) / (2 * h), MjTol(1e-7, 1e-2))
          << "dof " << j << " qpos " << q[0] << " ...";
    }
  }

  mj_deleteData(data);
}

// touching cylinders on opposite sides: the zero-length bridge between them
// takes its direction from the planar wrap
TEST_F(CoreSmoothTest, TendonChainTouching) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="a" pos="-2 -1.5 0"/>
      <geom name="c1" type="cylinder" size=".6 .1"/>
      <site name="s1" pos="0 1 0"/>
      <body name="slider" pos="1.2 0 0">
        <joint name="y" type="slide" axis="0 1 0"/>
        <geom name="c2" type="cylinder" size=".6 .1"/>
        <site name="s2" pos="0 -1 0"/>
      </body>
      <site name="b" pos="3 1.5 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="c1" sidesite="s1"/>
        <geom geom="c2" sidesite="s2"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr mptr = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(mptr, NotNull()) << error;
  mjModel* model = mptr.get();
  mjData* data = mj_makeData(model);

  // touching: the two middle wrap points coincide at the contact point
  mj_fwdPosition(model, data);
  ASSERT_EQ(data->ten_wrapnum[0], 6);
  const mjtNum* x = data->wrap_xpos + 3 * data->ten_wrapadr[0];
  EXPECT_NEAR(mju_dist3(x + 6, x + 9), 0, MjTol(1e-12, 1e-6));
  EXPECT_NEAR(x[6], 0.6, MjTol(1e-12, 1e-6));
  mjtNum J = data->ten_J[0];

  // moving the slider sideways separates the cylinders in both directions
  const mjtNum h = sizeof(mjtNum) == sizeof(double) ? 1e-6 : 1e-3;
  data->qpos[0] = h;
  mj_fwdPosition(model, data);
  mjtNum lp = data->ten_length[0];
  data->qpos[0] = -h;
  mj_fwdPosition(model, data);
  mjtNum lm = data->ten_length[0];
  EXPECT_NEAR(J, (lp - lm) / (2 * h), MjTol(1e-5, 1e-2));

  mj_deleteData(data);
}

// the chain geoms of each tendon of a model
vector<vector<int>> ChainGeoms(const mjModel* m) {
  vector<vector<int>> geoms(m->ntendon);
  for (int i = 0; i < m->ntendon; i++) {
    for (int j = m->tendon_adr[i]; j < m->tendon_adr[i] + m->tendon_num[i];
         j++) {
      if (m->wrap_type[j] == mjWRAP_CYLINDER) {
        geoms[i].push_back(m->wrap_objid[j]);
      }
    }
  }
  return geoms;
}

// whether the path of tendon i touches geom g
bool TendonTouches(const mjData* d, int i, int g) {
  int adr = d->ten_wrapadr[i];
  for (int j = adr; j < adr + d->ten_wrapnum[i]; j++) {
    if (d->wrap_obj[j] == g) return true;
  }
  return false;
}

// chains whose idlers are out of order along the path: the straight segments
// of the path clear every idler
TEST_F(CoreSmoothTest, ChainOutOfOrderClearsIdlers) {
  for (int n = 0; n < 3; n++) {
    const std::string path = GetTestDataFilePath(
        "engine/testdata/core_smooth/tendon_wrap_chain_out_of_order" +
        std::to_string(n) + ".xml");
    char error[1024];
    MjModelPtr model =
        MjModelPtr(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    mj_resetDataKeyframe(m, d, 0);
    mj_fwdPosition(m, d);
    vector<int> geoms = ChainGeoms(m)[0];
    for (int j = 0; j < d->ten_wrapnum[0] - 1; j++) {
      const int* obj = d->wrap_obj + j;
      if (obj[0] >= 0 && obj[1] == obj[0]) continue;
      for (int g : geoms) {
        mjtNum p[2][3];
        for (int e = 0; e < 2; e++) {
          mjtNum dif[3];
          mju_sub3(dif, d->wrap_xpos + 3 * (j + e), d->geom_xpos + 3 * g);
          mju_mulMatTVec3(p[e], d->geom_xmat + 9 * g, dif);
        }
        mjtNum seg[2] = {p[1][0] - p[0][0], p[1][1] - p[0][1]};
        mjtNum len2 = seg[0] * seg[0] + seg[1] * seg[1];
        mjtNum t = len2 > 0 ? -(p[0][0] * seg[0] + p[0][1] * seg[1]) / len2 : 0;
        t = mju_clip(t, 0, 1);
        mjtNum x = p[0][0] + t * seg[0], y = p[0][1] + t * seg[1];
        EXPECT_GE(mju_sqrt(x * x + y * y),
                  m->geom_size[3 * g] * (1 - MjTol(1e-9, 1e-5)))
            << "case " << n << ", segment " << j << ", geom " << g;
      }
    }
  }
}

// the chain variants model: each tendon is taut in qpos0 and touches all its
// idlers
TEST_F(CoreSmoothTest, ChainVariants) {
  const std::string path =
      GetTestDataFilePath("engine/testdata/core_smooth/tendon_wrap_chain.xml");
  char error[1024];
  MjModelPtr model =
      MjModelPtr(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  vector<vector<int>> geoms = ChainGeoms(m);

  mj_forward(m, d);
  for (int i = 0; i < m->ntendon; i++) {
    EXPECT_GE(geoms[i].size(), 2);
    EXPECT_LE(m->tendon_length0[i], m->tendon_range[2 * i + 1]);
    EXPECT_GT(m->tendon_length0[i], m->tendon_range[2 * i + 1] - 1e-3);
    for (int g : geoms[i]) {
      EXPECT_TRUE(TendonTouches(d, i, g)) << mj_id2name(m, mjOBJ_GEOM, g);
    }
  }

  // the weights hang from the tendons, the actuators hold the idlers
  for (int step = 0; step < 500; step++) {
    mj_step(m, d);
  }
  int nlimit = 0;
  for (int i = 0; i < d->nefc; i++) {
    nlimit += d->efc_type[i] == mjCNSTR_LIMIT_TENDON;
  }
  EXPECT_EQ(nlimit, m->ntendon);
  for (int i = 0; i < mjNWARNING; i++) {
    EXPECT_EQ(d->warning[i].number, 0);
  }
}

// the Jacobian of every chain variant is the derivative of the length, while
// the actuated joints move an idler of every chain through lift-off and
// touchdown and the weights move along and about all axes
TEST_F(CoreSmoothTest, ChainVariantsJacobian) {
  const std::string path =
      GetTestDataFilePath("engine/testdata/core_smooth/tendon_wrap_chain.xml");
  char error[1024];
  MjModelPtr model =
      MjModelPtr(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  vector<vector<int>> geoms = ChainGeoms(m);
  int nv = m->nv, ntendon = m->ntendon;

  // for each tendon and geom: seen lifted off, seen touched
  vector<vector<std::array<bool, 2>>> seen(ntendon);
  for (int i = 0; i < ntendon; i++) {
    seen[i].assign(geoms[i].size(), {false, false});
  }
  mjtNum eps = MjEps(1e-6, 1e-3);
  for (int step = 0; step < 130; step++) {
    mju_copy(d->qpos, m->qpos0, m->nq);
    for (int j = 0; j < m->njnt; j++) {
      int adr = m->jnt_qposadr[j];
      mjtNum phase = 0.05 * step + j;
      if (m->jnt_type[j] == mjJNT_FREE) {
        for (int k = 0; k < 3; k++) {
          d->qpos[adr + k] += 0.02 * mju_sin(1.1 * phase + k);
        }
        mjtNum axis[3] = {mju_sin(phase), 1, mju_cos(phase)};
        mju_normalize3(axis);
        mju_axisAngle2Quat(d->qpos + adr + 3, axis, 0.5 * mju_sin(phase));
      } else {
        const mjtNum* range = m->jnt_range + 2 * j;
        d->qpos[adr] =
            range[0] + (range[1] - range[0]) * (0.5 + 0.5 * mju_sin(phase));
      }
    }
    vector<mjtNum> qpos = AsVector(d->qpos, m->nq);
    mj_fwdPosition(m, d);
    vector<mjtNum> jac(ntendon * nv);
    mju_sparse2dense(jac.data(), d->ten_J, ntendon, nv, m->ten_J_rownnz,
                     m->ten_J_rowadr, m->ten_J_colind);
    for (int i = 0; i < ntendon; i++) {
      for (int g = 0; g < geoms[i].size(); g++) {
        seen[i][g][TendonTouches(d, i, geoms[i][g])] = true;
      }
    }

    // central differences along each degree of freedom
    for (int v = 0; v < nv; v++) {
      vector<mjtNum> length[2];
      for (int side = 0; side < 2; side++) {
        vector<mjtNum> dq(nv, 0);
        dq[v] = side ? eps : -eps;
        mju_copy(d->qpos, qpos.data(), m->nq);
        mj_integratePos(m, d->qpos, dq.data(), 1);
        mj_fwdPosition(m, d);
        length[side] = AsVector(d->ten_length, ntendon);
      }
      for (int i = 0; i < ntendon; i++) {
        EXPECT_NEAR(jac[i * nv + v], (length[1][i] - length[0][i]) / (2 * eps),
                    MjTol(1e-7, 2e-3))
            << "step " << step << ", tendon " << mj_id2name(m, mjOBJ_TENDON, i)
            << ", dof " << v;
      }
    }
  }
  for (int i = 0; i < ntendon; i++) {
    int nswitch = 0;
    for (int g = 0; g < geoms[i].size(); g++) {
      nswitch += seen[i][g][0] && seen[i][g][1];
    }
    EXPECT_GT(nswitch, 0) << mj_id2name(m, mjOBJ_TENDON, i);
  }
}

TEST_F(CoreSmoothTest, EqualityBodySite) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/equality_site_body_compare.xml");

  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model);

  // simulate, get sensordata
  while (data->time < 0.1) {
    mj_step(model, data);
  }
  vector<mjtNum> sdata = AsVector(data->sensordata, model->nsensordata);

  // reset
  mj_resetData(model, data);

  // turn site-defined equalities off, equivalent body-defined equalities on
  for (int e = 0; e < 4; e++) data->eq_active[e] = 1 - data->eq_active[e];

  // simulate again, get sensordata
  while (data->time < 0.1) {
    mjtNum time = data->time;
    mj_step(model, data);
    ASSERT_GT(data->time, time) << "Divergence detected";
  }

  // compare
  EXPECT_THAT(AsVector(data->sensordata, model->nsensordata),
              Pointwise(MjNear(1e-8, 5e-4), sdata));

  mj_deleteData(data);
  mj_deleteModel(model);
}

// ------------------------- mj_rnePostConstraint ------------------------------

// projection of the interaction force with the parent onto the joint axes
vector<mjtNum> JointForce(const mjModel* m, mjData* d) {
  // the solver stops at its tolerance: make qacc exactly consistent with the
  // constraint force before the recursion
  vector<mjtNum> qfrc(m->nv);
  mju_add(qfrc.data(), d->qfrc_smooth, d->qfrc_constraint, m->nv);
  mj_solveM(m, d, d->qacc, qfrc.data(), 1);
  mj_rnePostConstraint(m, d);

  for (int v = 0; v < m->nv; v++) {
    qfrc[v] = mju_dot(d->cdof + 6 * v, d->cfrc_int + 6 * m->dof_bodyid[v], 6);
  }
  return qfrc;
}

// forces not transmitted through joints (constraints, contacts, perturbations,
// spatial tendons) are external: cfrc_int carries no component along the
// joint axes
TEST_F(CoreSmoothTest, RnePostBodyForcesAreExternal) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="1 1 .1"/>
      <site name="anchor" pos="-.3 0 1"/>
      <site name="anchor2" pos=".3 .5 1"/>
      <site name="anchor3" pos="-.5 .5 1"/>
      <body pos="0 0 .5">
        <joint type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 .3 0 0" size=".03"/>
        <site name="link" pos=".1 0 0"/>
        <body name="tip" pos=".3 0 0">
          <joint type="ball"/>
          <geom type="capsule" fromto="0 0 0 .2 0 0" size=".03"/>
          <site name="tip" pos=".2 0 0"/>
        </body>
      </body>
      <body name="box" pos=".5 0 .5" euler="0 0 20">
        <freejoint/>
        <geom type="box" size=".05 .05 .05"/>
        <site name="box" pos="0 0 .05"/>
      </body>
      <body name="ball" pos="0 .3 .09">
        <freejoint/>
        <geom type="sphere" size=".1"/>
        <site name="ball" pos="0 .1 0"/>
        <site name="ballweld" pos=".1 -.3 .41"/>
      </body>
      <body name="post" pos=".25 .2 .32">
        <geom name="wrap" type="sphere" size=".12" contype="0" conaffinity="0"/>
        <site name="side" pos="0 0 .3"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="spring" stiffness="20" damping=".5" armature=".05" springlength="0 .2">
        <site site="anchor"/>
        <site site="box"/>
      </spatial>
      <spatial name="wrapped" stiffness="5" springlength="0 .3">
        <site site="ball"/>
        <geom geom="wrap" sidesite="side"/>
        <site site="box"/>
      </spatial>
      <spatial name="pulley" limited="true" range="1.4 2" frictionloss=".2">
        <site site="tip"/>
        <site site="anchor2"/>
        <pulley divisor="2"/>
        <site site="anchor3"/>
        <site site="ball"/>
      </spatial>
    </tendon>
    <equality>
      <weld body1="tip" body2="box" torquescale=".5"/>
      <weld site1="link" site2="ballweld" torquescale="2"/>
      <connect body1="ball" body2="box" anchor="0 0 .1"/>
      <tendon tendon1="spring" tendon2="pulley" polycoef="0 .5 .3 0 0"/>
    </equality>
    <actuator>
      <motor tendon="wrapped" gear="2"/>
      <general tendon="pulley" biastype="affine" biasprm="-.5"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  int box = mj_name2id(m, mjOBJ_BODY, "box");
  int wrapped = mj_name2id(m, mjOBJ_TENDON, "wrapped");

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    m->opt.cone = cone;
    mj_resetData(m, d);

    // perturb, step away from the satisfied constraints
    for (int v = 0; v < m->nv; v++) {
      d->qvel[v] = (v % 2 ? -1 : 1) * 0.1 * (v + 1);
    }
    for (int i = 0; i < 6; i++) {
      d->xfrc_applied[6 * box + i] = i + 1;
    }
    d->ctrl[0] = 0.8;
    for (int i = 0; i < 50; i++) {
      mj_step(m, d);
    }
    mj_forward(m, d);

    // every force source carries load
    ASSERT_GT(mju_norm(d->efc_force, d->nefc), 1);
    ASSERT_GT(d->nf, 0);
    ASSERT_GT(d->nl, 0);
    ASSERT_EQ(d->ten_wrapnum[wrapped], 4);

    vector<mjtNum> qfrc = JointForce(m, d);
    for (int v = 0; v < m->nv; v++) {
      EXPECT_NEAR(qfrc[v], 0, MjTol(1e-11, 2e-3)) << "dof " << v;
    }
  }
}

// forces transmitted through joints are internal: cfrc_int projects onto the
// joint axes as the total joint-space force
TEST_F(CoreSmoothTest, RnePostJointForcesAreInternal) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 .5">
        <joint name="hinge" type="hinge" axis="0 1 0" damping=".1" stiffness="2"
               armature=".3" range="-.5 .5"/>
        <geom type="capsule" fromto="0 0 0 .3 0 0" size=".03"/>
        <body pos=".3 0 0">
          <joint name="slide" type="slide" axis="1 0 0" damping=".2" frictionloss=".1"/>
          <geom type="box" size=".05 .05 .05"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <fixed stiffness="3" damping=".1">
        <joint joint="hinge" coef="1"/>
        <joint joint="slide" coef="-.5"/>
      </fixed>
    </tendon>
    <equality>
      <joint joint1="hinge" joint2="slide" polycoef="0 .5 0 0 0"/>
    </equality>
    <actuator>
      <motor joint="hinge"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();

  // hinge beyond its limit, everything else in motion
  d->qpos[0] = 0.6;
  d->qpos[1] = 0.1;
  d->qvel[0] = 0.3;
  d->qvel[1] = -0.2;
  d->ctrl[0] = 0.7;
  d->qfrc_applied[0] = 0.4;
  d->qfrc_applied[1] = -0.5;
  mj_forward(m, d);
  ASSERT_GT(mju_norm(d->efc_force, d->nefc), 0.1);

  vector<mjtNum> qfrc = JointForce(m, d);
  for (int v = 0; v < m->nv; v++) {
    mjtNum expected = d->qfrc_passive[v] + d->qfrc_actuator[v] +
                      d->qfrc_applied[v] + d->qfrc_constraint[v] -
                      m->dof_armature[v] * d->qacc[v];
    EXPECT_NEAR(qfrc[v], expected, MjTol(1e-11, 3e-4)) << "dof " << v;
  }
}

// ------------------------------- spool wraps ---------------------------------

// options of the spool model
struct SpoolOptions {
  const char* turns = "0";         // turns of the tendon in qpos0
  const char* axis = "0 1 0";      // axis of the hinge of the drum
  const char* ref = "0";           // angle of the hinge in qpos0, in degrees
  const char* geompos = "0 0 0";   // center of the cylinder
  const char* anchor = "0 0 .04";  // anchor of the tendon on the drum
  const char* housing = "";        // joint of the housing
  const char* tendon = "";         // attributes of the tendon
};

// a drum on a hinge in a housing, and a tendon which is anchored to the drum,
// winds around it and ends at a load that moves on three slides
std::string SpoolModel(const SpoolOptions& options) {
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <body name="housing">
        HOUSING
        <geom type="box" size=".05 .02 .05" pos="0 .1 0"/>
        <body name="drum">
          <joint name="drum" axis="AXIS" ref="REF" damping=".01"/>
          <geom name="drum" type="cylinder" size=".04 .03" pos="GEOMPOS"
            zaxis="0 1 0"/>
          <site name="anchor" pos="ANCHOR"/>
        </body>
      </body>
      <body name="load" pos=".3 0 .1">
        <joint name="x" type="slide" axis="1 0 0"/>
        <joint name="y" type="slide" axis="0 1 0"/>
        <joint name="z" type="slide" axis="0 0 1"/>
        <geom size=".02"/>
        <site name="load"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="rope" TENDON>
        <site site="anchor"/>
        <geom geom="drum" turns="TURNS"/>
        <site site="load"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  auto replace = [&xml](const std::string& key, const char* value) {
    xml.replace(xml.find(key), key.size(), value);
  };
  replace("HOUSING", options.housing);
  replace("AXIS", options.axis);
  replace("REF", options.ref);
  replace("GEOMPOS", options.geompos);
  replace("ANCHOR", options.anchor);
  replace("TENDON", options.tendon);
  replace("TURNS", options.turns);
  return xml;
}

// the two sites of the spool model in the frame of the cylinder
struct SpoolSites {
  mjtNum angle;    // from the anchor to the load around the axis, in (-pi, pi]
  mjtNum dist[2];  // distances of the anchor and of the load from the axis
  mjtNum height;   // height of the load above the anchor, along the axis
};

SpoolSites GetSpoolSites(const mjModel* m, const mjData* d) {
  int geom = mj_name2id(m, mjOBJ_GEOM, "drum");
  int site[2] = {mj_name2id(m, mjOBJ_SITE, "anchor"),
                 mj_name2id(m, mjOBJ_SITE, "load")};
  mjtNum p[2][3];
  for (int k = 0; k < 2; k++) {
    mjtNum vec[3];
    mju_sub3(vec, d->site_xpos + 3 * site[k], d->geom_xpos + 3 * geom);
    mju_mulMatTVec3(p[k], d->geom_xmat + 9 * geom, vec);
  }
  SpoolSites sites;
  sites.angle = mju_atan2(p[0][0] * p[1][1] - p[0][1] * p[1][0],
                          p[0][0] * p[1][0] + p[0][1] * p[1][1]);
  sites.dist[0] = mju_sqrt(p[0][0] * p[0][0] + p[0][1] * p[0][1]);
  sites.dist[1] = mju_sqrt(p[1][0] * p[1][0] + p[1][1] * p[1][1]);
  sites.height = p[1][2] - p[0][2];
  return sites;
}

// length of the shortest path between the sites that turns around the
// cylinder by the given winding angle, and the angle of its arc on the surface
mjtNum SpoolLength(const SpoolSites& sites, mjtNum radius, mjtNum winding,
                   mjtNum* arc) {
  mjtNum tangent[2];
  for (int k = 0; k < 2; k++) {
    tangent[k] =
        mju_sqrt(mju_max(0, sites.dist[k] * sites.dist[k] - radius * radius));
  }
  *arc = mju_abs(winding) - mju_atan2(tangent[0], radius) -
         mju_atan2(tangent[1], radius);
  mjtNum planar = tangent[0] + radius * (*arc) + tangent[1];
  if (*arc <= 0) {
    planar =
        mju_sqrt(sites.dist[0] * sites.dist[0] + sites.dist[1] * sites.dist[1] -
                 2 * sites.dist[0] * sites.dist[1] * mju_cos(winding));
  }
  return mju_sqrt(planar * planar + sites.height * sites.height);
}

// row of the tendon Jacobian
vector<mjtNum> TendonJacobian(const mjModel* m, const mjData* d, int tendon) {
  vector<mjtNum> row(m->nv, 0);
  int adr = m->ten_J_rowadr[tendon];
  for (int k = 0; k < m->ten_J_rownnz[tendon]; k++) {
    row[m->ten_J_colind[adr + k]] = d->ten_J[adr + k];
  }
  return row;
}

// the number of turns is found from the hinge angle alone: over many turns in
// both directions, through full payout, with the load moving, the length is
// that of the path whose winding angle is tracked from step to step
TEST_F(CoreSmoothTest, SpoolLengthMatchesTrackedWinding) {
  struct Case {
    const char* name;
    SpoolOptions options;
    mjtNum yrange;  // range of motion of the load along the axis
  };
  SpoolOptions flipped, eccentric, outside, helix;
  flipped.axis = "0 -1 0";
  eccentric.geompos = ".01 0 .005";
  eccentric.anchor = ".01 0 .045";
  outside.anchor = ".02 0 .06";
  helix.anchor = "0 .02 .04";
  const Case cases[] = {
      {"planar", {}, 0},           {"flipped", flipped, 0},
      {"eccentric", eccentric, 0}, {"outside", outside, 0},
      {"helix", helix, 0.05},      {"outside helix", outside, 0.05}};
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    char error[1024];
    MjModelPtr model =
        LoadModelFromString(SpoolModel(c.options), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    ASSERT_EQ(m->wrap_type[1], mjWRAP_SPOOL);
    mjtNum radius = m->geom_size[3 * mj_name2id(m, mjOBJ_GEOM, "drum")];

    // no turns in qpos0: the winding angle is the angle between the sites
    mj_fwdPosition(m, d);
    SpoolSites sites = GetSpoolSites(m, d);
    mjtNum winding = sites.angle;
    mjtNum previous = sites.angle;

    // 6 turns one way, 6 turns the other way and back, with the load moving
    int nwound[2] = {0, 0}, nstraight = 0, nstep = 0;
    mjtNum q = 0;
    for (mjtNum target : {12 * mjPI, -12 * mjPI, 0.0}) {
      while (mju_abs(target - q) > 1e-6) {
        q += mju_max(-0.2, mju_min(0.2, target - q));
        nstep++;
        d->qpos[0] = q;
        d->qpos[1] = 0.1 * mju_sin(0.013 * nstep);
        d->qpos[2] = c.yrange * mju_sin(0.007 * nstep);
        d->qpos[3] = 0.1 * mju_sin(0.011 * nstep + 1);
        mj_fwdPosition(m, d);

        // track the winding angle: add the change of the angle between sites
        sites = GetSpoolSites(m, d);
        mjtNum change = sites.angle - previous;
        change -= 2 * mjPI * mju_round(change / (2 * mjPI));
        winding += change;
        previous = sites.angle;

        mjtNum arc;
        mjtNum expected = SpoolLength(sites, radius, winding, &arc);
        ASSERT_NEAR(d->ten_length[0], expected, MjTol(1e-14, 1e-5))
            << "hinge angle " << q;

        // away from payout, the path has two points or four
        if (mju_abs(arc) > 1e-3) {
          ASSERT_EQ(d->ten_wrapnum[0], arc > 0 ? 4 : 2) << "hinge angle " << q;
          if (arc > 0) {
            nwound[winding > 0]++;
          } else {
            nstraight++;
          }
        }
      }
    }
    EXPECT_GT(nwound[0], 100);
    EXPECT_GT(nwound[1], 100);
    EXPECT_GT(nstraight, 10);
  }
}

// lengths from a search for the shortest path with the tracked winding angle,
// computed outside MuJoCo: the hinge angle, the displacement of the load, the
// anchor, the length and whether the tendon is wound
TEST_F(CoreSmoothTest, SpoolLengthMatchesShortestPath) {
  struct Case {
    mjtNum q, x, y, z;
    const char* anchor;
    mjtNum length;
    bool wound;
  };
  const Case cases[] = {
      {15, 0, 0, 0, "0 0 .04", 0.805967293580945, true},
      {-15, 0, 0, 0, "0 0 .04", 0.905890955372808, true},
      {0.3, 0.1, 0, -0.05, "0 0 .04", 0.38835809175339, false},
      {-2, -0.1, 0, 0.2, "0 0 .04", 0.403464463543558, true},
      {40, 0.2, 0, 0.3, "0 0 .04", 2.14288815216597, true},
      {-33.3, -0.15, 0, -0.25, "0 0 .04", 1.5793304922103, true},
      {7, 0.1, 0.06, 0.1, "0 0 .04", 0.62477356089705, true},
      {-7, 0, -0.08, 0.2, "0 0 .04", 0.679461210928327, true},
      {25, 0.05, 0.03, -0.1, "0 .02 .04", 1.22666526739328, true},
      {1.2, 0, 0.05, 0, "0 -.02 .04", 0.285012631125312, false},
  };
  for (const Case& c : cases) {
    SpoolOptions options;
    options.anchor = c.anchor;
    char error[1024];
    MjModelPtr model =
        LoadModelFromString(SpoolModel(options), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    data->qpos[0] = c.q;
    data->qpos[1] = c.x;
    data->qpos[2] = c.y;
    data->qpos[3] = c.z;
    mj_fwdPosition(model.get(), data.get());
    EXPECT_NEAR(data->ten_length[0], c.length, MjTol(1e-13, 1e-6))
        << "hinge angle " << c.q;
    EXPECT_EQ(data->ten_wrapnum[0], c.wound ? 4 : 2) << "hinge angle " << c.q;
  }
}

// the turns in qpos0 are those given, to the nearest path that the sites
// allow; positive turns are wound on by positive rotation of the hinge, with
// the radius of the cylinder as moment arm, whichever way the hinge points
TEST_F(CoreSmoothTest, SpoolTurnsAndMomentArm) {
  for (const char* axis : {"0 1 0", "0 -1 0"}) {
    for (const char* ref : {"0", "130"}) {
      for (const char* turns : {"3", "3.4", "-3", "-2.6"}) {
        SCOPED_TRACE(std::string(axis) + ", " + ref + ", " + turns);
        SpoolOptions options;
        options.axis = axis;
        options.ref = ref;
        options.turns = turns;
        char error[1024];
        MjModelPtr model =
            LoadModelFromString(SpoolModel(options), error, sizeof(error));
        ASSERT_THAT(model.get(), NotNull()) << error;
        MjDataPtr data = MakeData(model);
        mjModel* m = model.get();
        mjData* d = data.get();
        mjtNum radius = 0.04;
        mjtNum sign = turns[0] == '-' ? -1 : 1;

        // qpos0: the winding angle is within half a turn of the given turns
        mjtNum q0 = m->qpos0[0];
        EXPECT_NEAR(q0, 130 * mjPI / 180 * (ref[0] != '0'), MjTol(1e-14, 1e-6));
        mj_fwdPosition(m, d);
        SpoolSites sites = GetSpoolSites(m, d);
        mjtNum length0 = d->ten_length[0];
        EXPECT_EQ(length0, m->tendon_length0[0]);
        mjtNum tangent =
            mju_sqrt(sites.dist[1] * sites.dist[1] - radius * radius);
        mjtNum winding =
            (length0 - tangent) / radius + mju_atan2(tangent, radius);
        EXPECT_NEAR(winding / (2 * mjPI), std::abs(std::stod(turns)), 0.5);

        // wound: the length is linear in the hinge angle
        for (mjtNum dq : {-5.0, -1.0, 2.0, 30.0}) {
          d->qpos[0] = q0 + sign * dq;
          mj_fwdPosition(m, d);
          EXPECT_NEAR(d->ten_length[0], length0 + radius * dq,
                      MjTol(1e-14, 5e-6));
          EXPECT_EQ(d->ten_wrapnum[0], 4);
          vector<mjtNum> jac = TendonJacobian(m, d, 0);
          EXPECT_NEAR(jac[0], sign * radius, MjTol(1e-15, 5e-7));
        }
      }
    }
  }
}

// the Jacobian of the tendon is the derivative of its length: wound either way
// and straight, with the housing floating and the load out of plane
TEST_F(CoreSmoothTest, SpoolJacobianMatchesFiniteDifferences) {
  SpoolOptions surface, flipped, outside, inside;
  surface.housing = flipped.housing = outside.housing = inside.housing =
      "<freejoint/>";
  flipped.axis = "0 -1 0";
  outside.anchor = ".02 .01 .06";
  inside.anchor = ".01 .01 .02";
  for (const SpoolOptions& options : {surface, flipped, outside, inside}) {
    char error[1024];
    MjModelPtr model =
        LoadModelFromString(SpoolModel(options), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    int nv = m->nv;
    ASSERT_EQ(nv, 10);

    // a hinge angle at which the tendon is straight
    const mjtNum qpos[11] = {0.1, -0.2, 0.3,  0.8,  0.2,  -0.4,
                             0.4, 0,    0.05, 0.03, -0.04};
    mju_copy(d->qpos, qpos, m->nq);
    mju_normalize4(d->qpos + 3);
    mjtNum straight = -4;
    d->qpos[7] = straight;
    mj_fwdPosition(m, d);
    while (d->ten_wrapnum[0] != 2) {
      straight += 0.5;
      ASSERT_LT(straight, 4);
      d->qpos[7] = straight;
      mj_fwdPosition(m, d);
    }

    // hinge angles: straight, wound, wound the other way
    bool seen[3] = {false, false, false};
    for (mjtNum wind : {0.0, 9.3, -8.1}) {
      mjtNum q = straight + wind;
      mju_copy(d->qpos, qpos, m->nq);
      mju_normalize4(d->qpos + 3);
      d->qpos[7] = q;
      vector<mjtNum> qpos0 = AsVector(d->qpos, m->nq);
      mj_fwdPosition(m, d);
      vector<mjtNum> jac = TendonJacobian(m, d, 0);
      int regime = d->ten_wrapnum[0] == 2 ? 2 : (jac[6] > 0);
      seen[regime] = true;

      // central differences along each degree of freedom
      mjtNum eps = MjEps(1e-6, 1e-3);
      for (int v = 0; v < nv; v++) {
        mjtNum length[2];
        for (int side = 0; side < 2; side++) {
          vector<mjtNum> dq(nv, 0);
          dq[v] = side ? eps : -eps;
          mju_copy(d->qpos, qpos0.data(), m->nq);
          mj_integratePos(m, d->qpos, dq.data(), 1);
          mj_fwdPosition(m, d);
          length[side] = d->ten_length[0];
        }
        EXPECT_NEAR(jac[v], (length[1] - length[0]) / (2 * eps),
                    MjTol(1e-9, 1e-3))
            << "hinge angle " << q << ", dof " << v;
      }
    }
    EXPECT_TRUE(seen[0] && seen[1] && seen[2]);
  }
}

// when the tendon is paid out it lifts off the cylinder: the length and the
// moment arm are continuous there, and the tendon winds the other way after
// the straight stretch
TEST_F(CoreSmoothTest, SpoolPayoutIsSmooth) {
  SpoolOptions options;
  options.turns = "1";
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(SpoolModel(options), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  mjtNum radius = 0.04;

  // positive turns: negative rotation pays out; find the angle of lift-off
  mjtNum wound = 0, straight = -2 * mjPI;
  d->qpos[0] = straight;
  mj_fwdPosition(m, d);
  ASSERT_EQ(d->ten_wrapnum[0], 2);
  for (int i = 0; i < 60; i++) {
    mjtNum mid = (wound + straight) / 2;
    d->qpos[0] = mid;
    mj_fwdPosition(m, d);
    (d->ten_wrapnum[0] == 4 ? wound : straight) = mid;
  }

  // just before and just after
  mjtNum eps = MjEps(1e-6, 1e-3);
  mjtNum length[2], arm[2];
  for (int side = 0; side < 2; side++) {
    d->qpos[0] = wound + (side ? -eps : eps);
    mj_fwdPosition(m, d);
    ASSERT_EQ(d->ten_wrapnum[0], side ? 2 : 4);
    length[side] = d->ten_length[0];
    arm[side] = TendonJacobian(m, d, 0)[0];
  }
  EXPECT_NEAR(arm[0], radius, MjTol(1e-15, 1e-7));
  EXPECT_NEAR(length[1], length[0] - 2 * eps * radius, MjTol(1e-13, 1e-6));
  EXPECT_NEAR(arm[1], radius, MjTol(5e-13, 1e-6));

  // the moment arm changes sign over the straight stretch, whose extent is
  // twice the angle between the load and its tangent point; the angle of
  // lift-off has the precision of the square root of the rounding error of
  // the anchor's distance from the axis
  SpoolSites sites = GetSpoolSites(m, d);
  mjtNum extent = 2 * mju_acos(radius / sites.dist[1]);
  d->qpos[0] = wound - extent / 2;
  mj_fwdPosition(m, d);
  EXPECT_EQ(d->ten_wrapnum[0], 2);
  EXPECT_NEAR(TendonJacobian(m, d, 0)[0], 0, MjTol(1e-8, 5e-4));
  EXPECT_NEAR(d->ten_length[0], sites.dist[1] - radius, MjTol(1e-15, 1e-6));
  d->qpos[0] = wound - extent - 0.5;
  mj_fwdPosition(m, d);
  EXPECT_EQ(d->ten_wrapnum[0], 4);
  EXPECT_NEAR(TendonJacobian(m, d, 0)[0], -radius, MjTol(1e-15, 1e-7));
}

// the tension of a spool tendon pulls the drum at the point where the tendon
// leaves it and the load at its site; these forces are external to the bodies
TEST_F(CoreSmoothTest, SpoolForcesAreExternal) {
  for (const char* housing : {"", "<freejoint/>"}) {
    for (const char* turns : {"2", "0"}) {
      SCOPED_TRACE(std::string(housing) + " turns " + turns);
      SpoolOptions options;
      options.housing = housing;
      options.turns = turns;
      options.tendon = "limited=\"true\" range=\"0 10\"";
      char error[1024];
      MjModelPtr model =
          LoadModelFromString(SpoolModel(options), error, sizeof(error));
      ASSERT_THAT(model.get(), NotNull()) << error;
      MjDataPtr data = MakeData(model);
      mjModel* m = model.get();
      mjData* d = data.get();
      int drum = mj_name2id(m, mjOBJ_BODY, "drum");
      int load = mj_name2id(m, mjOBJ_BODY, "load");

      // the tendon is taut in qpos0: a force on the load pulls on the drum
      m->tendon_range[1] = m->tendon_length0[0];
      m->opt.disableflags |= mjDSBL_CONTACT | mjDSBL_GRAVITY;
      int dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "x")];
      d->qfrc_applied[dof] = 5;
      d->qfrc_applied[dof + 2] = -2;
      for (int i = 0; i < 20; i++) {
        mj_step(m, d);
      }
      mj_forward(m, d);
      ASSERT_EQ(d->nl, 1);
      mjtNum tension = d->efc_force[d->ne + d->nf];
      ASSERT_GT(tension, 0.1);

      // only the forces applied at the joints are internal
      vector<mjtNum> qfrc = JointForce(m, d);
      for (int v = 0; v < m->nv; v++) {
        EXPECT_NEAR(qfrc[v], d->qfrc_passive[v] + d->qfrc_applied[v],
                    MjTol(1e-13, 1e-4))
            << "dof " << v;
      }

      // the force on each body is the tension along the last segment
      int last = d->ten_wrapadr[0] + d->ten_wrapnum[0] - 1;
      mjtNum dir[3];
      mju_sub3(dir, d->wrap_xpos + 3 * last, d->wrap_xpos + 3 * (last - 1));
      mju_normalize3(dir);
      for (int k = 0; k < 3; k++) {
        EXPECT_NEAR(d->cfrc_ext[6 * drum + 3 + k], tension * dir[k],
                    MjTol(1e-13, 1e-5));
        EXPECT_NEAR(d->cfrc_ext[6 * load + 3 + k], -tension * dir[k],
                    MjTol(1e-13, 1e-5));
      }
    }
  }
}

// the winch example: positive rotation of the drum winds the rope in and lifts
// the load, whose weight times the radius of the drum is the motor's torque
TEST_F(CoreSmoothTest, SpoolWinchLiftsLoad) {
  const std::string xml_path = GetModelPath("tendon/winch.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);
  int drum = m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "drum")];
  int lift = m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "lift")];
  mjtNum radius = m->geom_size[3 * mj_name2id(m, mjOBJ_GEOM, "drum")];

  // the load hangs from the rope
  while (d->time < 1) {
    mj_step(m, d);
  }
  EXPECT_EQ(d->nl, 1);
  mjtNum angle = d->qpos[drum], height = d->qpos[lift];
  EXPECT_NEAR(d->actuator_force[0], radius * 9.81, MjTol(5e-4, 5e-4));

  // 3 radians of the drum wind in 3 radii of rope
  d->ctrl[0] = 3;
  while (d->time < 3) {
    mj_step(m, d);
  }
  EXPECT_EQ(d->nl, 1);
  EXPECT_NEAR(d->qpos[drum] - angle, 3, 0.01);
  EXPECT_NEAR(d->qpos[lift] - height, radius * (d->qpos[drum] - angle),
              MjTol(2e-4, 2e-4));
  EXPECT_NEAR(d->actuator_force[0], radius * 9.81, MjTol(5e-4, 5e-4));

  mj_deleteData(d);
  mj_deleteModel(m);
}

// if the next site moves inside the infinite cylinder at run time, the wrap is
// skipped and the Jacobian matches finite differences; shifting qpos0 of the
// hinge and calling mj_setConst preserves the length at the same physical pose
TEST_F(CoreSmoothTest, SpoolSiteInsideAndSetConst) {
  SpoolOptions options;
  options.turns = "3";
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(SpoolModel(options), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();

  // move load inside the cylinder radius (both in-plane and past the axial end)
  mjtNum eps = MjEps(1e-6, 1e-3);
  for (mjtNum dy : {0.0, 0.5}) {
    mj_resetData(m, d);
    d->qpos[1] = -0.28;
    d->qpos[2] = dy;
    d->qpos[3] = -0.1;
    vector<mjtNum> qpos0 = AsVector(d->qpos, m->nq);
    mj_fwdPosition(m, d);
    EXPECT_EQ(d->ten_wrapnum[0], 2);
    vector<mjtNum> jac = TendonJacobian(m, d, 0);
    for (int v = 0; v < m->nv; v++) {
      mjtNum length[2];
      for (int side = 0; side < 2; side++) {
        mju_copy(d->qpos, qpos0.data(), m->nq);
        d->qpos[v] += side ? eps : -eps;
        mj_fwdPosition(m, d);
        length[side] = d->ten_length[0];
      }
      EXPECT_NEAR(jac[v], (length[1] - length[0]) / (2 * eps),
                  MjTol(1e-9, 1e-3))
          << "dy=" << dy << " dof=" << v;
    }
  }

  // shifting qpos0 of the hinge and calling mj_setConst keeps tendon_length0
  // and ten_length at the same physical pose (qpos - qpos0) invariant
  mj_resetData(m, d);
  d->qpos[0] = m->qpos0[0] + 1;
  mj_fwdPosition(m, d);
  mjtNum length_before = d->ten_length[0];
  mjtNum length0_before = m->tendon_length0[0];
  for (mjtNum delta : {0.5, 3.5, 7.0, -20.0}) {
    m->qpos0[0] += delta;
    mj_setConst(m, d);
    EXPECT_NEAR(m->tendon_length0[0], length0_before, MjTol(1e-13, 1e-5));
    d->qpos[0] = m->qpos0[0] + 1;
    mj_fwdPosition(m, d);
    EXPECT_NEAR(d->ten_length[0], length_before, MjTol(1e-13, 1e-5));
  }
}

// a spool wrap of the variants model: tendon, cylinder and hinge dof
struct SpoolWrap {
  int tendon, geom, dof;
};

std::vector<SpoolWrap> GetSpoolWraps(const mjModel* m) {
  std::vector<SpoolWrap> spools;
  for (int i = 0; i < m->ntendon; i++) {
    for (int j = m->tendon_adr[i]; j < m->tendon_adr[i] + m->tendon_num[i];
         j++) {
      if (m->wrap_type[j] == mjWRAP_SPOOL) {
        int geom = m->wrap_objid[j];
        int body = m->geom_bodyid[geom];
        int jnt = m->body_jntadr[body] + m->body_jntnum[body] - 1;
        spools.push_back({i, geom, m->jnt_dofadr[jnt]});
      }
    }
  }
  return spools;
}

// whether the cylinder of a spool is on the path of its tendon
bool SpoolIsWound(const mjData* d, const SpoolWrap& spool) {
  int adr = d->ten_wrapadr[spool.tendon];
  for (int j = adr; j < adr + d->ten_wrapnum[spool.tendon]; j++) {
    if (d->wrap_obj[j] == spool.geom) return true;
  }
  return false;
}

// mj_setConst sets the winding constant of a spool to the winding angle in
// qpos0 nearest to the one its turns request, refreshes it when the model
// changes, and leaves it unchanged when called again
TEST_F(CoreSmoothTest, SpoolSetConst) {
  SpoolOptions options;
  options.turns = "3";
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(SpoolModel(options), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();

  // a second call leaves the constant bit-identical
  vector<mjtNum> prm = AsVector(m->wrap_prm, m->nwrap);
  mj_setConst(m, d);
  EXPECT_EQ(AsVector(m->wrap_prm, m->nwrap), prm);

  // rotate the anchor about the axis: the turns are kept, the length in qpos0
  // is tendon_length0 and the Jacobian is the derivative of the length
  int anchor = mj_name2id(m, mjOBJ_SITE, "anchor");
  mjtNum angle = 0.3;
  m->site_pos[3 * anchor] = 0.04 * mju_sin(angle);
  m->site_pos[3 * anchor + 2] = 0.04 * mju_cos(angle);
  mj_setConst(m, d);
  EXPECT_NEAR(mju_abs(m->wrap_prm[1] - prm[1]), angle, MjTol(1e-12, 1e-5));
  mj_resetData(m, d);
  mj_fwdPosition(m, d);
  EXPECT_NEAR(d->ten_length[0], m->tendon_length0[0], MjTol(1e-12, 1e-5));
  mjtNum eps = MjEps(1e-6, 1e-3);
  for (mjtNum q : {0.0, 5.0, -25.0}) {
    mj_resetData(m, d);
    d->qpos[0] = q;
    d->qpos[2] = 0.05;
    vector<mjtNum> qpos = AsVector(d->qpos, m->nq);
    mj_fwdPosition(m, d);
    vector<mjtNum> jac = TendonJacobian(m, d, 0);
    for (int v = 0; v < m->nv; v++) {
      mjtNum length[2];
      for (int side = 0; side < 2; side++) {
        mju_copy(d->qpos, qpos.data(), m->nq);
        d->qpos[v] += side ? eps : -eps;
        mj_fwdPosition(m, d);
        length[side] = d->ten_length[0];
      }
      EXPECT_NEAR(jac[v], (length[1] - length[0]) / (2 * eps),
                  MjTol(1e-9, 1e-3))
          << "hinge angle " << q << ", dof " << v;
    }
  }
}

// reversing the axis of the cylinder or of the hinge in mjModel and calling
// mj_setConst gives the model compiled with the reversed axis and the same
// turns: the turns are in the sense of the hinge, whichever way the cylinder
// points
TEST_F(CoreSmoothTest, SpoolSetConstAxisFlip) {
  SpoolOptions options;
  options.turns = "3";
  std::string xml = SpoolModel(options);
  options.axis = "0 -1 0";
  std::string flipped_hinge = SpoolModel(options);
  std::string flipped_geom = xml;
  const std::string zaxis = R"(zaxis="0 1 0")";
  flipped_geom.replace(flipped_geom.find(zaxis), zaxis.size(),
                       R"(zaxis="0 -1 0")");
  for (bool hinge : {false, true}) {
    SCOPED_TRACE(hinge ? "hinge" : "cylinder");
    char error[1024];
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjModelPtr expected = LoadModelFromString(
        hinge ? flipped_hinge : flipped_geom, error, sizeof(error));
    ASSERT_THAT(expected.get(), NotNull()) << error;
    mjModel* m = model.get();
    mjModel* e = expected.get();
    if (hinge) {
      mju_scl3(m->jnt_axis, m->jnt_axis, -1);
    } else {
      int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
      mju_copy4(m->geom_quat + 4 * drum, e->geom_quat + 4 * drum);
    }
    MjDataPtr data = MakeData(model);
    mjData* d = data.get();
    mj_setConst(m, d);
    EXPECT_NEAR(m->wrap_prm[1], e->wrap_prm[1], MjTol(1e-12, 1e-5));
    EXPECT_NEAR(m->tendon_length0[0], e->tendon_length0[0], MjTol(1e-12, 1e-5));

    // the same lengths and Jacobians at other hinge angles
    MjDataPtr edata = MakeData(expected);
    for (mjtNum q : {-30.0, -2.0, 7.0}) {
      d->qpos[0] = edata->qpos[0] = q;
      mj_fwdPosition(m, d);
      mj_fwdPosition(e, edata.get());
      EXPECT_NEAR(d->ten_length[0], edata->ten_length[0], MjTol(1e-12, 1e-5))
          << "hinge angle " << q;
      vector<mjtNum> jac = TendonJacobian(m, d, 0);
      vector<mjtNum> ejac = TendonJacobian(e, edata.get(), 0);
      for (int v = 0; v < m->nv; v++) {
        EXPECT_NEAR(jac[v], ejac[v], MjTol(1e-12, 1e-5))
            << "hinge angle " << q << ", dof " << v;
      }
    }
  }
}

// turns half a turn away from the winding angle that the sites allow are a tie:
// just below and just above it, the nearest winding angles differ by one turn
TEST_F(CoreSmoothTest, SpoolTurnsNearTie) {
  // the winding angle from the anchor to the load in qpos0, in (-pi, pi]
  char error[1024];
  MjModelPtr zero = LoadModelFromString(SpoolModel({}), error, sizeof(error));
  ASSERT_THAT(zero.get(), NotNull()) << error;
  mjtNum winding = zero->wrap_prm[1];

  // turns t request the winding angle 2*pi*t
  mjtNum tie = 3 + (winding + mjPI) / (2 * mjPI);
  mjtNum prm[2];
  for (int side = 0; side < 2; side++) {
    char turns[32];
    std::snprintf(turns, sizeof(turns), "%.12f", tie + (side ? 0.01 : -0.01));
    SpoolOptions options;
    options.turns = turns;
    MjModelPtr model =
        LoadModelFromString(SpoolModel(options), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    prm[side] = model->wrap_prm[1];
    mjtNum requested = 2 * mjPI * std::stod(turns);
    EXPECT_LT(mju_abs(prm[side] - requested), mjPI) << turns;
    mjtNum branch = (prm[side] - winding) / (2 * mjPI);
    EXPECT_NEAR(branch, mju_round(branch), MjTol(1e-12, 1e-5)) << turns;
  }
  EXPECT_NEAR(mju_abs(prm[1] - prm[0]), 2 * mjPI, MjTol(1e-12, 1e-5));
}

// the variants model: each tendon is taut in qpos0 and wound
TEST_F(CoreSmoothTest, SpoolVariants) {
  const std::string path =
      GetTestDataFilePath("engine/testdata/core_smooth/tendon_wrap_spool.xml");
  char error[1024];
  MjModelPtr model =
      MjModelPtr(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  std::vector<SpoolWrap> spools = GetSpoolWraps(m);
  ASSERT_EQ(spools.size(), 6);

  mj_forward(m, d);
  for (int i = 0; i < m->ntendon; i++) {
    EXPECT_LE(m->tendon_length0[i], m->tendon_range[2 * i + 1]);
    EXPECT_GT(m->tendon_length0[i], m->tendon_range[2 * i + 1] - 1e-3);
  }
  for (const SpoolWrap& spool : spools) {
    const char* name = mj_id2name(m, mjOBJ_GEOM, spool.geom);
    ASSERT_TRUE(SpoolIsWound(d, spool)) << name;
  }

  // the weights hang from the tendons, the actuators hold the drums
  while (d->time < 1) {
    mj_step(m, d);
  }
  int nlimit = 0;
  for (int i = 0; i < d->nefc; i++) {
    nlimit += d->efc_type[i] == mjCNSTR_LIMIT_TENDON;
  }
  EXPECT_EQ(nlimit, m->ntendon);
  for (int i = 0; i < mjNWARNING; i++) {
    EXPECT_EQ(d->warning[i].number, 0);
  }
}

// the Jacobian of every variant is the derivative of the length, while each
// drum winds through payout and reversal and the weights move along and about
// all axes, within half a turn of their qpos0 directions
TEST_F(CoreSmoothTest, SpoolVariantsJacobian) {
  const std::string path =
      GetTestDataFilePath("engine/testdata/core_smooth/tendon_wrap_spool.xml");
  char error[1024];
  MjModelPtr model =
      MjModelPtr(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  std::vector<SpoolWrap> spools = GetSpoolWraps(m);
  int nv = m->nv, ntendon = m->ntendon;

  // regimes seen by each spool: wound positively, negatively, straight
  std::vector<std::array<bool, 3>> seen(spools.size(), {false, false, false});
  mjtNum eps = MjEps(1e-6, 1e-3);
  for (int step = 0; step < 130; step++) {
    mju_copy(d->qpos, m->qpos0, m->nq);
    for (int j = 0; j < m->njnt; j++) {
      int adr = m->jnt_qposadr[j];
      mjtNum phase = 0.05 * step + j;
      switch (m->jnt_type[j]) {
        case mjJNT_HINGE:
          d->qpos[adr] += 16 * mju_sin(phase);
          break;
        case mjJNT_FREE: {
          for (int k = 0; k < 3; k++) {
            d->qpos[adr + k] += 0.1 * mju_sin(1.1 * phase + k);
          }
          mjtNum axis[3] = {mju_sin(phase), 1, mju_cos(phase)};
          mju_normalize3(axis);
          mju_axisAngle2Quat(d->qpos + adr + 3, axis, mju_sin(0.7 * phase));
          break;
        }
        default:
          break;
      }
    }
    vector<mjtNum> qpos = AsVector(d->qpos, m->nq);
    mj_fwdPosition(m, d);
    vector<mjtNum> jac(ntendon * nv);
    mju_sparse2dense(jac.data(), d->ten_J, ntendon, nv, m->ten_J_rownnz,
                     m->ten_J_rowadr, m->ten_J_colind);
    for (int s = 0; s < spools.size(); s++) {
      mjtNum moment = jac[spools[s].tendon * nv + spools[s].dof];
      seen[s][SpoolIsWound(d, spools[s]) ? (moment > 0) : 2] = true;
    }

    // central differences along each degree of freedom
    for (int v = 0; v < nv; v++) {
      vector<mjtNum> length[2];
      for (int side = 0; side < 2; side++) {
        vector<mjtNum> dq(nv, 0);
        dq[v] = side ? eps : -eps;
        mju_copy(d->qpos, qpos.data(), m->nq);
        mj_integratePos(m, d->qpos, dq.data(), 1);
        mj_fwdPosition(m, d);
        length[side] = AsVector(d->ten_length, ntendon);
      }
      for (int i = 0; i < ntendon; i++) {
        EXPECT_NEAR(jac[i * nv + v], (length[1][i] - length[0][i]) / (2 * eps),
                    MjTol(1e-8, 2e-3))
            << "step " << step << ", tendon " << mj_id2name(m, mjOBJ_TENDON, i)
            << ", dof " << v;
      }
    }
  }
  for (int s = 0; s < spools.size(); s++) {
    EXPECT_TRUE(seen[s][0] && seen[s][1] && seen[s][2])
        << mj_id2name(m, mjOBJ_GEOM, spools[s].geom);
  }
}

// ------------------------------- spool and idler -----------------------------

// a drum on a hinge in a housing, and a rope that is anchored to the drum,
// winds around it, passes over an idler on a slide and ends at a load that
// moves on three slides; a second tendon goes from the drum to the load
// directly
std::string SpoolIdlerModel(const char* housing, const char* anchor) {
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <body name="housing">
        HOUSING
        <geom type="box" size=".05 .02 .05" pos="0 .1 0"/>
        <body name="drum">
          <joint name="drum" axis="0 1 0"/>
          <geom name="drum" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
          <site name="anchor" pos="ANCHOR"/>
        </body>
        <body name="idler" pos=".15 0 .08">
          <joint name="idler" type="slide" axis="0 0 1"/>
          <geom name="idler" type="cylinder" size=".02 .02" zaxis="0 1 0"/>
          <site name="side" pos="0 0 .03"/>
        </body>
      </body>
      <body name="load" pos=".3 0 .05">
        <joint name="x" type="slide" axis="1 0 0"/>
        <joint name="y" type="slide" axis="0 1 0"/>
        <joint name="z" type="slide" axis="0 0 1"/>
        <geom size=".02"/>
        <site name="load"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="rope">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler" sidesite="side"/>
        <site site="load"/>
      </spatial>
      <spatial name="direct">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="load"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  xml.replace(xml.find("HOUSING"), 7, housing);
  xml.replace(xml.find("ANCHOR"), 6, anchor);
  return xml;
}

// number of wrap points of tendon i on geom g
int WrapPoints(const mjData* d, int i, int g) {
  int n = 0;
  for (int k = 0; k < d->ten_wrapnum[i]; k++) {
    n += (d->wrap_obj[d->ten_wrapadr[i] + k] == g);
  }
  return n;
}

// configuration of the spool and idler model at step k of a sweep: the drum
// turns by the given angle, the idler and the load move, the load across the
// height where the rope lifts off the idler
void SpoolIdlerPose(const mjModel* m, mjData* d, mjtNum q, int k) {
  auto qpos = [&](const char* name) {
    return d->qpos + m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, name)];
  };
  *qpos("drum") = q;
  *qpos("idler") = 0.02 * mju_sin(0.0011 * k);
  *qpos("x") = 0.05 * mju_sin(0.0013 * k);
  *qpos("y") = 0.03 * mju_sin(0.0007 * k);
  *qpos("z") = 0.2 * mju_sin(0.0009 * k);
}

// over many turns in both directions, through payout and reversal, with the
// idler lifting off and touching down: the moment arm about the hinge is the
// radius while the rope is wound, the length is that of the direct tendon while
// the idler is lifted off, and the length and the Jacobian are continuous
TEST_F(CoreSmoothTest, SpoolIdlerSweep) {
  for (const char* anchor : {"0 0 .04", ".02 0 .06"}) {
    SCOPED_TRACE(anchor);
    char error[1024];
    MjModelPtr model =
        LoadModelFromString(SpoolIdlerModel("", anchor), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    int nv = m->nv;
    ASSERT_EQ(m->wrap_type[1], mjWRAP_SPOOL);
    ASSERT_EQ(m->wrap_type[2], mjWRAP_CYLINDER);
    int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
    int idler = mj_name2id(m, mjOBJ_GEOM, "idler");
    int dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "drum")];
    mjtNum radius = m->geom_size[3 * drum];

    // paid out, the moment arm is at most the distance of the anchor from the
    // axis, which is along y
    const mjtNum* anchor_pos =
        m->site_pos + 3 * mj_name2id(m, mjOBJ_SITE, "anchor");
    mjtNum reach =
        mju_sqrt(anchor_pos[0] * anchor_pos[0] + anchor_pos[2] * anchor_pos[2]);

    // 4 turns one way, 4 turns the other way and back
    int nwound[2] = {0, 0}, nstraight = 0, nlifted = 0, ntouched = 0;
    int npayout = 0, nliftoff = 0;
    int k = 0;
    mjtNum q = 0;
    bool wound0 = false, touched0 = false;
    vector<mjtNum> qpos0, jac0;
    mjtNum length0 = 0;
    for (mjtNum target : {8 * mjPI, -8 * mjPI, 0.0}) {
      while (mju_abs(target - q) > 1e-9) {
        q += mju_max(-2e-3, mju_min(2e-3, target - q));
        SpoolIdlerPose(m, d, q, k);
        mj_fwdPosition(m, d);
        vector<mjtNum> qpos = AsVector(d->qpos, m->nq);
        vector<mjtNum> jac = TendonJacobian(m, d, 0);
        mjtNum length = d->ten_length[0];
        bool wound = WrapPoints(d, 0, drum) == 2;
        bool touched = WrapPoints(d, 0, idler) == 2;

        // wound: the moment arm is the radius, less the slope of the helix
        // from the anchor to the load, whose height is along y
        if (wound) {
          mjtNum slope =
              *(d->qpos + m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "y")]) /
              length;
          ASSERT_NEAR(mju_abs(jac[dof]), radius * mju_sqrt(1 - slope * slope),
                      MjTol(1e-12, 1e-5))
              << "hinge angle " << q;
          nwound[jac[dof] > 0]++;
        } else {
          ASSERT_LT(mju_abs(jac[dof]), reach + MjTol(1e-12, 1e-5));
          nstraight++;
        }

        // idler lifted off: the length is that of the direct tendon
        if (!touched) {
          ASSERT_NEAR(length, d->ten_length[1], MjTol(1e-12, 1e-5))
              << "hinge angle " << q;
          nlifted++;
        } else {
          ntouched++;
        }

        // continuity: the change of the length is that predicted by the
        // Jacobian, which changes by little
        if (k > 0) {
          mjtNum predicted = 0, maxdq = 0, maxdj = 0;
          for (int v = 0; v < nv; v++) {
            mjtNum step = qpos[v] - qpos0[v];
            predicted += 0.5 * (jac[v] + jac0[v]) * step;
            maxdq = mju_max(maxdq, mju_abs(step));
            maxdj = mju_max(maxdj, mju_abs(jac[v] - jac0[v]));
          }
          ASSERT_NEAR(length - length0, predicted, MjTol(1e-7, 1e-4))
              << "hinge angle " << q;
          ASSERT_LT(maxdj, 5 * maxdq + MjTol(1e-12, 1e-4))
              << "hinge angle " << q;
          npayout += (wound != wound0);
          nliftoff += (touched != touched0);
        }
        wound0 = wound;
        touched0 = touched;
        qpos0 = qpos;
        jac0 = jac;
        length0 = length;
        k++;
      }
    }
    EXPECT_GT(nwound[0], 100);
    EXPECT_GT(nwound[1], 100);
    EXPECT_GT(nstraight, 100);
    EXPECT_GT(nlifted, 100);
    EXPECT_GT(ntouched, 100);
    EXPECT_GE(npayout, 4);
    EXPECT_GE(nliftoff, 4);
  }
}

// the Jacobian of the rope is the derivative of its length: wound either way
// and paid out, with the idler touched and lifted off, the housing floating
TEST_F(CoreSmoothTest, SpoolIdlerJacobianMatchesFiniteDifferences) {
  for (const char* anchor : {"0 0 .04", ".02 0 .06"}) {
    SCOPED_TRACE(anchor);
    char error[1024];
    MjModelPtr model = LoadModelFromString(
        SpoolIdlerModel("<freejoint/>", anchor), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    int nv = m->nv;
    int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
    int idler = mj_name2id(m, mjOBJ_GEOM, "idler");
    int dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "drum")];

    // regimes: wound positively, negatively, paid out; idler lifted, touched
    bool seen[3] = {false, false, false}, touched[2] = {false, false};
    mjtNum eps = MjEps(1e-6, 1e-3);
    for (int step = 0; step < 200; step++) {
      mju_copy(d->qpos, m->qpos0, m->nq);
      for (int j = 0; j < 3; j++) {
        d->qpos[j] += 0.1 * mju_sin(0.37 * step + j);
      }
      mjtNum axis[3] = {mju_sin(0.1 * step), 1, mju_cos(0.1 * step)};
      mju_normalize3(axis);
      mju_axisAngle2Quat(d->qpos + 3, axis, 0.5 * mju_sin(0.23 * step));
      SpoolIdlerPose(m, d, 20 * mju_sin(0.05 * step), 4000 * step);
      vector<mjtNum> qpos = AsVector(d->qpos, m->nq);
      mj_fwdPosition(m, d);
      vector<mjtNum> jac = TendonJacobian(m, d, 0);
      int regime = WrapPoints(d, 0, drum) == 2 ? (jac[dof] > 0) : 2;
      seen[regime] = true;
      touched[WrapPoints(d, 0, idler) == 2] = true;

      // central differences along each degree of freedom
      for (int v = 0; v < nv; v++) {
        mjtNum length[2];
        for (int side = 0; side < 2; side++) {
          vector<mjtNum> dq(nv, 0);
          dq[v] = side ? eps : -eps;
          mju_copy(d->qpos, qpos.data(), m->nq);
          mj_integratePos(m, d->qpos, dq.data(), 1);
          mj_fwdPosition(m, d);
          length[side] = d->ten_length[0];
        }
        EXPECT_NEAR(jac[v], (length[1] - length[0]) / (2 * eps),
                    MjTol(1e-8, 2e-3))
            << "step " << step << ", dof " << v;
      }
    }
    EXPECT_TRUE(seen[0] && seen[1] && seen[2]);
    EXPECT_TRUE(touched[0] && touched[1]);
  }
}

// the tension of the rope pulls on the drum, the idler and the load; these
// forces are external to the bodies
TEST_F(CoreSmoothTest, SpoolIdlerForcesAreExternal) {
  for (const char* housing : {"", "<freejoint/>"}) {
    SCOPED_TRACE(housing);
    char error[1024];
    MjModelPtr model = LoadModelFromString(SpoolIdlerModel(housing, "0 0 .04"),
                                           error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();

    // the rope is taut in qpos0 and touches the idler: a force on the load
    // pulls on the idler and the drum
    m->tendon_limited[0] = 1;
    m->tendon_range[0] = 0;
    m->tendon_range[1] = m->tendon_length0[0];
    m->opt.disableflags |= mjDSBL_CONTACT | mjDSBL_GRAVITY;
    int dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "x")];
    d->qfrc_applied[dof] = 5;
    d->qfrc_applied[dof + 2] = -2;
    for (int i = 0; i < 20; i++) {
      mj_step(m, d);
    }
    mj_forward(m, d);
    ASSERT_EQ(d->nl, 1);
    ASSERT_EQ(WrapPoints(d, 0, mj_name2id(m, mjOBJ_GEOM, "idler")), 2);
    ASSERT_GT(d->efc_force[d->ne + d->nf], 0.1);

    // only the forces applied at the joints are internal
    vector<mjtNum> qfrc = JointForce(m, d);
    for (int v = 0; v < m->nv; v++) {
      EXPECT_NEAR(qfrc[v], d->qfrc_passive[v] + d->qfrc_applied[v],
                  MjTol(1e-12, 1e-4))
          << "dof " << v;
    }
  }
}

// while the tendon is paid out, the side of the idler is decided along the
// polyline from the center of the drum, not from the anchor: in these models
// the two disagree, or the anchor crosses the ray behind the idler, as the drum
// turns; the length is continuous
TEST_F(CoreSmoothTest, SpoolIdlerPaidOutKeepsSides) {
  struct Case {
    mjtNum radius, rho, alpha;  // drum, anchor distance and angle at q = 0
    mjtNum center[2], idler;    // center and radius of the idler
    mjtNum side;                // side site above (1) or below (-1) the idler
    mjtNum end[2];              // end site
    mjtNum q[2];                // range of hinge angles, paid out
  };
  const Case cases[] = {
      {0.07175824839274816,
       0.2046126584966283,
       1.5355094681983648,
       {0.1569507481130074, 0.14383817998787238},
       0.04943547704446252,
       1,
       {0.3727949771355228, 0.28524072288290037},
       {-2.30, -2.16}},
      {0.07867234080536896,
       0.2102425767076074,
       -0.1407285804024787,
       {0.19221035713474166, -0.07012828382784335},
       0.030373298920081934,
       -1,
       {0.3794749445307063, -0.16618227378672693},
       {0.50, 0.60}},
  };
  for (const Case& c : cases) {
    char xml[2048];
    std::snprintf(xml, sizeof(xml), R"(
    <mujoco>
      <worldbody>
        <body>
          <joint axis="0 0 1"/>
          <geom name="drum" type="cylinder" size="%.17g .01"/>
          <site name="anchor" pos="%.17g %.17g 0"/>
        </body>
        <geom name="idler" type="cylinder" size="%.17g .01" pos="%.17g %.17g 0"/>
        <site name="side" pos="%.17g %.17g 0"/>
        <site name="end" pos="%.17g %.17g 0"/>
      </worldbody>
      <tendon>
        <spatial>
          <site site="anchor"/>
          <geom geom="drum" turns="0"/>
          <geom geom="idler" sidesite="side"/>
          <site site="end"/>
        </spatial>
      </tendon>
    </mujoco>
    )",
                  c.radius, c.rho * mju_cos(c.alpha), c.rho * mju_sin(c.alpha),
                  c.idler, c.center[0], c.center[1], c.center[0],
                  c.center[1] + 2 * c.side * c.idler, c.end[0], c.end[1]);
    char error[1024];
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    int drum = mj_name2id(m, mjOBJ_GEOM, "drum");

    // the moment arm is at most the distance of the anchor from the axis
    int nstep = 2000, npaid = 0;
    mjtNum dq = (c.q[1] - c.q[0]) / nstep, length0 = 0;
    for (int k = 0; k <= nstep; k++) {
      d->qpos[0] = c.q[0] + k * dq;
      mj_fwdPosition(m, d);
      npaid += WrapPoints(d, 0, drum) == 0;
      if (k) {
        EXPECT_LE(mju_abs(d->ten_length[0] - length0), c.rho * dq * 1.001)
            << "hinge angle " << d->qpos[0];
      }
      length0 = d->ten_length[0];
    }
    EXPECT_EQ(npaid, nstep + 1);
  }
}

// when all idlers lift off with the end site inside the drum cylinder, the drum
// wrap is skipped (matching the plain-spool case) so length and Jacobian stay
// consistent; when an idler remains touched, the drum stays wound
TEST_F(CoreSmoothTest, SpoolIdlerEndInsideDrum) {
  static constexpr char kOneIdler[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" type="hinge" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".1 .05"/>
        <site name="anchor" pos=".1 0 0"/>
      </body>
      <geom name="idler" type="cylinder" pos=".3 .2 0" size=".05 .05"/>
      <site name="side" pos=".3 .28 0"/>
      <body name="end" pos=".5 0 0">
        <joint name="sx" type="slide" axis="1 0 0"/>
        <joint name="sy" type="slide" axis="0 1 0"/>
        <joint name="sz" type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".01" contype="0" conaffinity="0"/>
        <site name="end"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="rope">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler" sidesite="side"/>
        <site site="end"/>
      </spatial>
      <spatial name="direct">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="end"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kOneIdler, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
  int idler = mj_name2id(m, mjOBJ_GEOM, "idler");

  auto check_fd = [&](mjtNum q0, mjtNum ex, mjtNum ey, mjtNum ez, int exp_drum,
                      int exp_idler, bool match_direct) {
    auto set = [&](mjtNum a, mjtNum x, mjtNum y, mjtNum z) {
      d->qpos[0] = a;
      d->qpos[1] = x - 0.5;
      d->qpos[2] = y;
      d->qpos[3] = z;
      mj_fwdPosition(m, d);
    };
    set(q0, ex, ey, ez);
    EXPECT_EQ(WrapPoints(d, 0, drum), exp_drum);
    EXPECT_EQ(WrapPoints(d, 0, idler), exp_idler);
    if (match_direct) {
      EXPECT_NEAR(d->ten_length[0], d->ten_length[1], MjTol(1e-12, 1e-5));
    }
    vector<mjtNum> jac = TendonJacobian(m, d, 0);
    mjtNum eps = MjEps(1e-6, 1e-3);
    for (int v = 0; v < m->nv; v++) {
      mjtNum q[4] = {q0, ex, ey, ez};
      q[v] += eps;
      set(q[0], q[1], q[2], q[3]);
      mjtNum lp = d->ten_length[0];
      q[v] -= 2 * eps;
      set(q[0], q[1], q[2], q[3]);
      mjtNum lm = d->ten_length[0];
      EXPECT_NEAR(jac[v], (lp - lm) / (2 * eps), MjTol(1e-8, 2e-3))
          << "dof " << v;
    }
  };

  // idler touched outside, lifted off outside, and lifted off inside the drum
  check_fd(0.0, 0.50, 0.00, 0.0, 2, 2, false);
  check_fd(0.0, 0.15, 0.00, 0.0, 2, 0, true);
  check_fd(0.0, 0.03, 0.04, 0.0, 0, 0, true);
  check_fd(0.7, 0.05, 0.02, 0.0, 0, 0, true);
  check_fd(0.0, 0.05, 0.00, 0.2, 0, 0, true);
  check_fd(0.0, 0.00, 0.00, 0.0, 0, 0, true);

  // two-idler U-turn back into the drum cylinder keeps the drum wound
  static constexpr char kTwoIdler[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" type="hinge" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".1 .05"/>
        <site name="anchor" pos=".1 0 0"/>
      </body>
      <geom name="idler1" type="cylinder" pos=".25 .12 0" size=".04 .05"/>
      <site name="side1" pos=".30 .20 0"/>
      <geom name="idler2" type="cylinder" pos=".25 -.12 0" size=".04 .05"/>
      <site name="side2" pos=".30 -.20 0"/>
      <body name="end" pos=".04 0 .1">
        <joint name="sx" type="slide" axis="1 0 0"/>
        <joint name="sy" type="slide" axis="0 1 0"/>
        <joint name="sz" type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".01" contype="0" conaffinity="0"/>
        <site name="end"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="rope">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <geom geom="idler2" sidesite="side2"/>
        <site site="end"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  MjModelPtr model2 = LoadModelFromString(kTwoIdler, error, sizeof(error));
  ASSERT_THAT(model2.get(), NotNull()) << error;
  MjDataPtr data2 = MakeData(model2);
  mjModel* m2 = model2.get();
  mjData* d2 = data2.get();
  mj_fwdPosition(m2, d2);
  EXPECT_EQ(WrapPoints(d2, 0, mj_name2id(m2, mjOBJ_GEOM, "drum")), 2);
  EXPECT_EQ(WrapPoints(d2, 0, mj_name2id(m2, mjOBJ_GEOM, "idler1")), 2);
  EXPECT_EQ(WrapPoints(d2, 0, mj_name2id(m2, mjOBJ_GEOM, "idler2")), 2);
  vector<mjtNum> jac2 = TendonJacobian(m2, d2, 0);
  mjtNum eps = MjEps(1e-6, 1e-3);
  for (int v = 0; v < m2->nv; v++) {
    mju_copy(d2->qpos, m2->qpos0, m2->nq);
    d2->qpos[v] += eps;
    mj_fwdPosition(m2, d2);
    mjtNum lp = d2->ten_length[0];
    mju_copy(d2->qpos, m2->qpos0, m2->nq);
    d2->qpos[v] -= eps;
    mj_fwdPosition(m2, d2);
    mjtNum lm = d2->ten_length[0];
    EXPECT_NEAR(jac2[v], (lp - lm) / (2 * eps), MjTol(1e-8, 2e-3))
        << "dof " << v;
  }
}

// spool + idler with a collinear side site does not flip as the drum rotates
// and agrees across z-axis sign, winding direction, helical pitch, tilted axis,
// and payout; sweeping the chain axis past |z_y| = 0.5 stays continuous
TEST_F(CoreSmoothTest, SpoolCollinearSidesiteInvariant) {
  mock_warning_handler.ExpectWarnings();

  auto spool_idler_xml = [](const char* body_pos, const char* axis,
                            const char* drum_size, const char* orient,
                            const char* anc, const char* idler_pos,
                            const char* idler_size, const char* side,
                            const char* eye, const char* turns) {
    char buf[1024];
    int n = std::snprintf(buf, sizeof(buf),
                          "<mujoco><worldbody>"
                          "<body name='shaft' pos='%s'>"
                          "<joint axis='%s'/>"
                          "<geom name='drum' type='cylinder' size='%s' %s/>"
                          "<site name='anc' pos='%s'/></body>"
                          "<geom name='idler' type='cylinder' pos='%s'"
                          " size='%s' %s/>"
                          "<site name='side' pos='%s'/>"
                          "<site name='eye' pos='%s'/>"
                          "</worldbody><tendon><spatial>"
                          "<site site='anc'/>"
                          "<geom geom='drum' turns='%s'/>"
                          "<geom geom='idler' sidesite='side'/>"
                          "<site site='eye'/>"
                          "</spatial></tendon></mujoco>",
                          body_pos, axis, drum_size, orient, anc, idler_pos,
                          idler_size, orient, side, eye, turns);
    EXPECT_GT(n, 0);
    EXPECT_LT(n, static_cast<int>(sizeof(buf)));
    return std::string(buf);
  };

  auto check_spin = [](const char* label, const std::string& xml,
                       int expected_wn, double q_span = 2 * mjPI) {
    char error[1024] = "";
    MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << label << ": " << error;
    mjModel* m = model.get();
    MjDataPtr data = MakeData(model);
    mjData* d = data.get();
    int flips = 0, prev = -1;
    for (int i = 0; i < 360; i++) {
      d->qpos[0] = static_cast<mjtNum>(q_span * i / 360.0);
      mj_kinematics(m, d);
      mj_tendon(m, d);
      int wn = d->ten_wrapnum[0];
      if (prev >= 0 && wn != prev) flips++;
      prev = wn;
      EXPECT_EQ(wn, expected_wn) << label << " i=" << i;
    }
    EXPECT_EQ(flips, 0) << label;
  };

  auto planar_xml = [&](const char* orient, const char* side,
                        const char* turns) {
    return spool_idler_xml("-.25 0 .50", "0 -1 0", ".08 .02", orient, "0 0 .08",
                           ".25 0 .50", ".08 .02", side, "0 0 .42", turns);
  };
  auto tilted_xml = [&](const char* turns) {
    return spool_idler_xml("1.5 -0.8 0.6", "1 1 1", ".10 .05", "zaxis='1 1 1'",
                           "-.1 .1 0", "1.85 -1.15 0.6", ".08 .05",
                           "2.00 -1.30 0.6", "1.58 -0.72 0.44", turns);
  };

  // planar spool + idler, side site strictly opposite drum center on +x ray:
  // drum exits top (z=+0.58) with turns=+20 and bottom (z=+0.42) with turns=-20
  check_spin("planar_zpos_t20", planar_xml("zaxis='0 1 0'", ".42 0 .50", "20"),
             6);
  check_spin("planar_zneg_t20", planar_xml("zaxis='0 -1 0'", ".42 0 .50", "20"),
             6);
  check_spin("planar_zpos_tm20",
             planar_xml("zaxis='0 1 0'", ".42 0 .50", "-20"), 4);
  check_spin("planar_zneg_tm20",
             planar_xml("zaxis='0 -1 0'", ".42 0 .50", "-20"), 4);

  // planar outside tie-break tolerance opposing o0: geometric offset wins
  check_spin("planar_zpos_t20_off",
             planar_xml("zaxis='0 1 0'", ".42 0 .499", "20"), 4);
  check_spin("planar_zneg_t20_off",
             planar_xml("zaxis='0 -1 0'", ".42 0 .499", "20"), 4);
  check_spin("planar_zpos_tm20_off",
             planar_xml("zaxis='0 1 0'", ".42 0 .501", "-20"), 6);
  check_spin("planar_zneg_tm20_off",
             planar_xml("zaxis='0 -1 0'", ".42 0 .501", "-20"), 6);

  // helical offset along cylinder axis (y = 0.1), euler="90 0 0" (exits bottom,
  // same side as eye at z = -0.15 -> skip)
  check_spin(
      "helical_eul90",
      spool_idler_xml("0 0 0", "0 1 0", ".10 .05", "euler='90 0 0'", "-.15 0 0",
                      ".50 .10 0", ".08 .05", ".62 .10 0", "0 0 -.15", "5"),
      4);

  // tilted non-cardinal axis (1, 1, 1) with helical shift and far-from-origin:
  // turns=+5 (o0=-1) exits on same side as eye (skip -> 4); turns=-5 wraps (6)
  check_spin("tilted_111_t5", tilted_xml("5"), 4);
  check_spin("tilted_111_tm5", tilted_xml("-5"), 6);

  // payout continuity through darc = 0: idler stays wrapped across the
  // wound -> paid-out transition with no jump in ten_length
  {
    std::string payout = planar_xml("zaxis='0 1 0'", ".42 0 .50", "0.25");
    char error[1024] = "";
    MjModelPtr model =
        LoadModelFromString(payout.c_str(), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    mjModel* m = model.get();
    MjDataPtr data = MakeData(model);
    mjData* d = data.get();
    int idler_id = mj_name2id(m, mjOBJ_GEOM, "idler");
    int drum_id = mj_name2id(m, mjOBJ_GEOM, "drum");
    bool saw_wound = false, saw_paid_out = false;
    mjtNum prev_len = 0;
    const int n = 80;
    for (int i = 0; i <= n; i++) {
      // unwind from +0.25 turns past payout (keeping wind > 0)
      d->qpos[0] = static_cast<mjtNum>(0.2 - 0.8 * i / n);
      mj_kinematics(m, d);
      mj_tendon(m, d);
      EXPECT_EQ(WrapPoints(d, 0, idler_id), 2) << "i=" << i;
      int ndrum = WrapPoints(d, 0, drum_id);
      if (ndrum == 2) saw_wound = true;
      if (ndrum == 0) saw_paid_out = true;
      if (i > 0) {
        EXPECT_LT(mju_abs(d->ten_length[0] - prev_len), 0.01) << "i=" << i;
      }
      prev_len = d->ten_length[0];
    }
    EXPECT_TRUE(saw_wound);
    EXPECT_TRUE(saw_paid_out);
  }

  // axis-frame reference switches at |z_y| = 0.5; a chain tilted across that
  // angle keeps length, moment, and wrap points continuous
  {
    static constexpr char kSeam[] = R"(
    <mujoco>
      <worldbody>
        <body name="rig">
          <joint name="tilt" type="hinge" axis="1 0 0"/>
          <geom name="c1" type="cylinder" pos="0 0 0" size=".08 .04"/>
          <geom name="c2" type="cylinder" pos=".5 0 0" size=".05 .04"/>
          <site name="s0" pos="-.2 -.1 -.05"/>
          <site name="ss1" pos="0 .15 0"/>
          <site name="ss2" pos=".5 .12 0"/>
          <site name="s1" pos=".7 -.1 .05"/>
        </body>
      </worldbody>
      <tendon>
        <spatial>
          <site site="s0"/>
          <geom geom="c1" sidesite="ss1"/>
          <geom geom="c2" sidesite="ss2"/>
          <site site="s1"/>
        </spatial>
      </tendon>
    </mujoco>)";
    char error[1024] = "";
    MjModelPtr model = LoadModelFromString(kSeam, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    mjModel* m = model.get();
    MjDataPtr data = MakeData(model);
    mjData* d = data.get();
    mj_kinematics(m, d);
    mj_tendon(m, d);
    mjtNum len0 = d->ten_length[0];
    // rotate rigidly around x across sin(angle) = 0.5 (pi/6 = 0.5236 rad)
    for (mjtNum ang : {mjtNum(0.49), mjtNum(0.5235), mjtNum(0.5237),
                       mjtNum(0.56), mjtNum(-0.5237)}) {
      d->qpos[0] = ang;
      mj_kinematics(m, d);
      mj_tendon(m, d);
      EXPECT_NEAR(d->ten_length[0], len0, MjTol(1e-13, 1e-6)) << "ang=" << ang;
      EXPECT_EQ(d->ten_wrapnum[0], 6) << "ang=" << ang;
    }
  }
}

// mj_rnePostConstraint advances past the actual rows instantiated by
// mjEQ_FLEXSTRAIN so subsequent equality constraint forces remain aligned.
TEST_F(CoreSmoothTest, RnePostConstraintFlexstrainRowAdvance) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="f" type="box" count="4 4 4" cellcount="2 1 1"
                spacing=".02 .02 .02" dim="3" dof="trilinear" radius=".001">
        <contact selfcollide="none"/>
      </flexcomp>
      <body name="b1" pos="0 0 1">
        <joint name="j1" type="slide" axis="0 0 1"/>
        <geom size="0.05" mass="1.5"/>
      </body>
    </worldbody>
    <equality>
      <flexstrain flex="f" cell="0 0 0"/>
      <connect body1="b1" anchor="0 0 1"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  mj_rnePostConstraint(model.get(), data.get());

  int b1 = mj_name2id(model.get(), mjOBJ_BODY, "b1");
  int j1 = mj_name2id(model.get(), mjOBJ_JOINT, "j1");
  ASSERT_GT(b1, 0);
  ASSERT_GE(j1, 0);
  int dof = model->jnt_dofadr[j1];

  // b1 is suspended by the connect equality constraint after flexstrain rows;
  // cfrc_ext vertical force on b1 must match the joint constraint force.
  EXPECT_GT(data->qfrc_constraint[dof], 10.0);
  EXPECT_NEAR(data->cfrc_ext[6 * b1 + 5], data->qfrc_constraint[dof],
              MjTol(1e-10, 1e-4));
}

namespace {

// true if body b is in the subtree rooted at root
bool BodyInSubtree(const mjModel* m, int b, int root) {
  while (b > 0) {
    if (b == root) return true;
    b = m->body_parentid[b];
  }
  return false;
}

// external contact wrench and gravity wrench on holder's subtree about site
void ComputeSubtreeWrenches(const mjModel* m, const mjData* d, int holder,
                            int site, mjtNum f_ext[3], mjtNum t_ext[3],
                            mjtNum f_grav[3], mjtNum t_grav[3],
                            int* n_ext_con) {
  mju_zero3(f_ext);
  mju_zero3(t_ext);
  mju_zero3(f_grav);
  mju_zero3(t_grav);
  *n_ext_con = 0;

  const mjtNum* o = d->site_xpos + 3 * site;
  for (int b = 1; b < m->nbody; b++) {
    if (!BodyInSubtree(m, b, holder)) continue;
    mjtNum mg[3];
    mju_scl3(mg, m->opt.gravity, m->body_mass[b]);
    mju_addTo3(f_grav, mg);
    mjtNum r[3], tau[3];
    mju_sub3(r, d->xipos + 3 * b, o);
    mju_cross(tau, r, mg);
    mju_addTo3(t_grav, tau);
  }

  for (int i = 0; i < d->ncon; i++) {
    const mjContact* con = d->contact + i;
    if (con->efc_address < 0) continue;
    bool in_sub[2] = {false, false};
    for (int s = 0; s < 2; s++) {
      int b = 0;
      if (con->geom[s] >= 0) {
        b = m->geom_bodyid[con->geom[s]];
      } else {
        int f = con->flex[s];
        if (m->flex_interp[f]) {
          b = m->flex_nodebodyid[m->flex_nodeadr[f]];
        } else if (con->vert[s] >= 0) {
          b = m->flex_vertbodyid[m->flex_vertadr[f] + con->vert[s]];
        } else {
          int dim = m->flex_dim[f];
          int v = m->flex_elem[m->flex_elemdataadr[f] + con->elem[s] * (dim + 1)];
          b = m->flex_vertbodyid[m->flex_vertadr[f] + v];
        }
      }
      in_sub[s] = BodyInSubtree(m, b, holder);
    }
    if (in_sub[0] == in_sub[1]) continue;

    mjtNum lfrc[6], fw[3], tw[3], r[3], rxf[3];
    mj_contactForce(m, d, i, lfrc);
    mju_mulMatTVec3(fw, con->frame, lfrc);
    mju_mulMatTVec3(tw, con->frame, lfrc + 3);
    mju_sub3(r, con->pos, o);
    mju_cross(rxf, r, fw);

    mjtNum sign = in_sub[1] ? 1 : -1;
    mju_addToScl3(f_ext, fw, sign);
    mju_addToScl3(t_ext, tw, sign);
    mju_addToScl3(t_ext, rxf, sign);
    (*n_ext_con)++;
  }
}

// check quasi-static force/torque equilibrium at sensor site "s" on "holder"
void ExpectSubtreeSensorEquilibrium(const mjModel* m, mjData* d,
                                    mjtNum f_tol, mjtNum t_tol,
                                    mjtNum min_f_ext, mjtNum min_t_ext = 0) {
  mj_rnePostConstraint(m, d);
  mj_sensorAcc(m, d);

  int holder = mj_name2id(m, mjOBJ_BODY, "holder");
  int site = mj_name2id(m, mjOBJ_SITE, "s");
  int fsens = mj_name2id(m, mjOBJ_SENSOR, "f");
  int tsens = mj_name2id(m, mjOBJ_SENSOR, "t");
  ASSERT_GT(holder, 0);
  ASSERT_GE(site, 0);
  ASSERT_GE(fsens, 0);
  ASSERT_GE(tsens, 0);

  mjtNum f_ext[3], t_ext[3], f_grav[3], t_grav[3];
  int n_ext_con = 0;
  ComputeSubtreeWrenches(m, d, holder, site, f_ext, t_ext, f_grav, t_grav,
                         &n_ext_con);
  ASSERT_GT(n_ext_con, 0);
  EXPECT_GT(mju_norm3(f_ext), min_f_ext);
  if (min_t_ext > 0) {
    EXPECT_GT(mju_norm3(t_ext), min_t_ext);
  }

  mjtNum f_sens[3], t_sens[3];
  mju_mulMatVec3(f_sens, d->site_xmat + 9 * site,
                 d->sensordata + m->sensor_adr[fsens]);
  mju_mulMatVec3(t_sens, d->site_xmat + 9 * site,
                 d->sensordata + m->sensor_adr[tsens]);

  for (int k = 0; k < 3; k++) {
    EXPECT_NEAR(f_sens[k] + f_ext[k] + f_grav[k], 0, f_tol) << "force axis " << k;
    EXPECT_NEAR(t_sens[k] + t_ext[k] + t_grav[k], 0, t_tol) << "torque axis " << k;
  }
}

}  // namespace

// flex and rigid contact forces in mj_rnePostConstraint
TEST_F(CoreSmoothTest, RnePostConstraintFlexContacts) {
  struct Case {
    const char* name;
    const char* option;
    const char* ground;
    const char* pos;
    const char* site;
    const char* tool;
    bool two_axis;
    mjtNum ctrl[2];
    int steps;
    mjtNum f_tol;
    mjtNum t_tol;
    mjtNum min_t;
    bool check_flex_flex;
    bool check_interp;
    bool check_rigid_fz;
  };

  const Case cases[] = {
      {"flex1d_box", "",
       R"(<geom type="box" pos="0 0 -.01" size=".1 .1 .01"/>)",
       "0 0 .032", "0 0 0",
       R"(<flexcomp name="rod" type="direct" dim="1" radius=".001" mass=".005"
            point="0 0 0  0 0 -.005  0 0 -.01  0 0 -.015  0 0 -.02  0 0 -.025  0 0 -.03"
            element="0 1 1 2 2 3 3 4 4 5 5 6">
            <edge equality="true"/><pin id="0 1"/></flexcomp>)",
       false, {0, -5}, 3000, MjTol(1e-4, 1e-2), MjTol(1e-5, 1e-3), 0,
       false, false, false},
      {"flex1d_oblique",
       R"(<option timestep="0.001" integrator="implicitfast"/>)",
       R"(<geom type="plane" size=".2 .2 .01" friction="0.8 0.005 0.0001"/>)",
       "0 0 .045", "0 0 .01",
       R"(<flexcomp name="rod" type="direct" dim="1" radius=".002" mass=".01"
            point="0 0 0  .006 0 -.008  .012 0 -.016  .018 0 -.024  .024 0 -.032  .030 0 -.040"
            element="0 1 1 2 2 3 3 4 4 5">
            <edge equality="true" solref="0.005 1"/>
            <contact friction="0.8 0.005 0.0001"/><pin id="0 1"/></flexcomp>)",
       true, {3, -5}, 4000, MjTol(1e-4, 2e-2), MjTol(1e-5, 2e-3),
       static_cast<mjtNum>(0.02), false, false, false},
      {"flex_flex", "",
       R"(<body name="pad_holder" pos="0 0 0">
            <flexcomp name="pad" type="grid" count="3 3 1" spacing=".015 .015 .015"
              radius=".002" mass=".02" dim="2">
              <edge equality="true"/><pin id="0 1 2 3 4 5 6 7 8"/></flexcomp></body>)",
       "0 0 .036", "0 0 0",
       R"(<flexcomp name="rod" type="direct" dim="1" radius=".002" mass=".005"
            point="0 0 0  0 0 -.005  0 0 -.01  0 0 -.015  0 0 -.02  0 0 -.025  0 0 -.03"
            element="0 1 1 2 2 3 3 4 4 5 5 6">
            <edge equality="true"/><pin id="0 1"/></flexcomp>)",
       false, {0, -5}, 3000, MjTol(1e-4, 1e-2), MjTol(1e-5, 1e-3), 0,
       true, false, false},
      {"flex2d_grid", "",
       R"(<geom type="plane" size=".2 .2 .01"/>)",
       "0 0 .025", "0 0 0",
       R"(<flexcomp name="sheet" type="grid" count="3 3 1" spacing=".01 .01 .01"
            pos="0 0 -.01" radius=".002" mass=".01" dim="2">
            <edge equality="true"/><pin id="0 1 2 6 7 8"/></flexcomp>)",
       false, {0, -5}, 3000, MjTol(1e-4, 1e-2), MjTol(1e-5, 1e-3), 0,
       false, false, false},
      {"flex3d_tet", "",
       R"(<geom type="plane" size=".2 .2 .01"/>)",
       "0 0 .025", "0 0 0",
       R"(<flexcomp name="block" type="box" count="2 2 2" spacing=".01 .01 .01"
            pos="0 0 -.01" radius=".002" mass=".02" dim="3">
            <contact selfcollide="none"/><edge equality="true"/>
            <pin id="1 3 5 7"/></flexcomp>)",
       false, {0, -5}, 3000, MjTol(1e-4, 1e-2), MjTol(1e-5, 1e-3), 0,
       false, false, false},
      {"flex3d_interp", R"(<option integrator="discrete"/>)",
       R"(<geom type="plane" size=".2 .2 .01"/>)",
       "0 0 .030", "0 0 0",
       R"(<flexcomp name="pad" type="grid" count="3 3 3" cellcount="1 1 1"
            spacing=".01 .01 .01" pos="0 0 -.015" radius=".002"
            mass=".02" dim="3" dof="trilinear">
            <contact selfcollide="none" passive="false"/>
            <elasticity young="1e5" poisson="0.3"/><pin id="1 3 5 7"/></flexcomp>)",
       false, {0, -5}, 3000, MjTol(1e-4, 2e-2), MjTol(1e-5, 2e-3), 0,
       false, true, false},
      {"rigid_regression", "",
       R"(<geom type="box" pos="0 0 -.01" size=".1 .1 .01" friction="0.8 0.005 0.0001"/>)",
       "0 0 .032", "0 0 .01",
       R"(<geom type="box" size=".002 .002 .015" pos=".01 0 -.015" mass=".005"
            friction="0.8 0.005 0.0001"/>)",
       true, {2, -5}, 3000, MjTol(1e-8, 1e-3), MjTol(1e-9, 1e-4),
       static_cast<mjtNum>(0.01), false, false, true},
  };

  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    std::string joints = c.two_axis
        ? R"(<joint name="x" type="slide" axis="1 0 0" damping="30"/>
             <joint name="z" type="slide" axis="0 0 1" damping="30"/>)"
        : R"(<joint name="z" type="slide" axis="0 0 1" damping="20"/>)";
    std::string actuators = c.two_axis
        ? R"(<motor joint="x" gear="1"/><motor joint="z" gear="1"/>)"
        : R"(<motor joint="z" gear="1"/>)";
    std::string xml = std::string("<mujoco>") + c.option + "<worldbody>" +
        c.ground + R"(<body name="carriage" pos=")" + c.pos + R"(">)" + joints +
        R"(<inertial pos="0 0 0" mass="1" diaginertia="1e-3 1e-3 1e-3"/>
           <body name="holder"><site name="s" pos=")" + c.site + R"("/>)" +
        c.tool + "</body></body></worldbody><actuator>" + actuators +
        R"(</actuator><sensor><force name="f" site="s"/>
           <torque name="t" site="s"/></sensor></mujoco>)";

    char error[1024];
    MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    if (c.check_interp) {
      ASSERT_GT(model->nflex, 0);
      ASSERT_NE(model->flex_interp[0], 0);
    }
    MjDataPtr data = MakeData(model);
    if (c.two_axis) {
      data->ctrl[0] = c.ctrl[0];
      data->ctrl[1] = c.ctrl[1];
    } else {
      data->ctrl[0] = c.ctrl[1];
    }
    for (int i = 0; i < c.steps; i++) {
      mj_step(model.get(), data.get());
    }
    if (c.check_flex_flex) {
      bool has_flex_flex = false;
      for (int i = 0; i < data->ncon; i++) {
        if (data->contact[i].flex[0] >= 0 && data->contact[i].flex[1] >= 0) {
          has_flex_flex = true;
          break;
        }
      }
      EXPECT_TRUE(has_flex_flex);
    }
    ExpectSubtreeSensorEquilibrium(model.get(), data.get(),
                                   c.f_tol, c.t_tol, 10, c.min_t);
    if (c.check_rigid_fz) {
      int fsens = mj_name2id(model.get(), mjOBJ_SENSOR, "f");
      EXPECT_NEAR(data->sensordata[model->sensor_adr[fsens] + 2],
                  static_cast<mjtNum>(-14.81), MjTol(1e-6, 1e-3));
    }
  }
}

// --------------------------- site actuators ----------------------------------

// Test Cartesian position control using site transmission with refsite
TEST_F(CoreSmoothTest, RefsiteBringsToPose) {
  constexpr char kRefsitePath[] = "engine/testdata/actuation/refsite.xml";
  const std::string xml_path = GetTestDataFilePath(kRefsitePath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model);

  // set pose target in ctrl (3 positions, 3 rotations)
  mjtNum targetpos[] = {.01, .02, .03};
  mjtNum targetrot[] = {.1, .2, .3};
  mju_copy3(data->ctrl, targetpos);
  mju_copy3(data->ctrl + 3, targetrot);

  // step for 5 seconds
  while (data->time < 10) {
    mjtNum time = data->time;
    mj_step(model, data);
    ASSERT_GT(data->time, time) << "Divergence detected";
  }

  // get site IDs
  int refsite_id = mj_name2id(model, mjOBJ_SITE, "reference");
  int site_id = mj_name2id(model, mjOBJ_SITE, "end_effector");

  // check that position matches target to within 1e-3 length units
  mjtNum relpos[3];
  mju_sub3(relpos, data->site_xpos + 3 * site_id,
           data->site_xpos + 3 * refsite_id);
  EXPECT_THAT(relpos, Pointwise(MjNear(1e-3, 5e-3), targetpos));

  // check that orientation matches target to within 0.06 radians
  mjtNum site_xquat[4], refsite_xquat[4], relrot[3];
  mju_mat2Quat(refsite_xquat, data->site_xmat + 9 * refsite_id);
  mju_mat2Quat(site_xquat, data->site_xmat + 9 * site_id);
  mju_subQuat(relrot, site_xquat, refsite_xquat);
  EXPECT_THAT(relrot, Pointwise(MjNear(0.06, 0.06), targetrot));

  mj_deleteData(data);
  mj_deleteModel(model);
}

// moments of a diverged state must fit in the space reserved by nJmom
TEST_F(CoreSmoothTest, SiteMomentNanStaysInBounds) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="base">
        <freejoint/>
        <geom size=".1"/>
        <site name="base"/>
        <body pos=".2 0 0">
          <joint axis="0 0 1"/>
          <geom size=".05"/>
          <site name="arm" pos=".1 0 0"/>
        </body>
      </body>
      <body pos="1 0 0">
        <freejoint/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <actuator>
      <general site="arm" refsite="base" gear="1 0 0 0 0 0"/>
      <general site="arm" refsite="base" gear="0 0 0 0 0 1"/>
      <general site="arm" gear="0 1 0 0 0 0"/>
      <general cranksite="arm" slidersite="base" cranklength="1"/>
      <orientation site="arm" refsite="base" kp="1" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_EQ(model->nJmom, 1 + 1 + 7 + 7 + 3 * model->nv);

  for (int i = 0; i < model->nq; i++) data->qpos[i] = NAN;
  mj_kinematics(model.get(), data.get());
  mj_comPos(model.get(), data.get());
  mj_transmission(model.get(), data.get());

  // slidersite="base" shares base's 6 dofs (kept because flg_skipcommon=0);
  // site/refsite and SO3 rows skip base and the unrelated free body (dof 6
  // only)
  EXPECT_THAT(
      std::vector<int>(data->moment_rownnz, data->moment_rownnz + model->nout),
      ElementsAre(1, 1, 7, 7, 1, 1, 1));
  for (int r = 4; r < 7; r++) {
    EXPECT_EQ(data->moment_colind[data->moment_rowadr[r]], 6);
  }
  int last = model->nout - 1;
  EXPECT_LE(data->moment_rowadr[last] + data->moment_rownnz[last],
            model->nJmom);

  // NaN is still reported at the dofs which do move the site
  EXPECT_TRUE(std::isnan(data->actuator_moment[0]));
}

// Test Cartesian position control w.r.t moving refsite
TEST_F(CoreSmoothTest, RefsiteConservesMomentum) {
  constexpr char kRefsitePath[] = "engine/testdata/actuation/refsite_free.xml";
  const std::string xml_path = GetTestDataFilePath(kRefsitePath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model);

  // assert tight momentum conservation: solve exactly, no early termination
  model->opt.tolerance = 0;

  data->ctrl[0] = 1;
  data->ctrl[1] = -1;

  // simulate, assert that momentum is conserved
  mjtNum eps = MjTol(1e-9, 2e-6);
  while (data->time < 0.1) {
    mjtNum time = data->time;
    mj_step(model, data);
    ASSERT_GT(data->time, time) << "Divergence detected";
    for (int i = 0; i < 6; i++) {
      EXPECT_LT(mju_abs(data->sensordata[i]), eps);
    }
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

// Test smooth tracking of a rotational target ramped through the pi boundary.
// Rotational transmission lengths live in (-pi, pi]; a servo whose error is
// computed in the chart rather than on the circle loses the target once it
// crosses pi and enters a phase-slipping limit cycle.
TEST_F(CoreSmoothTest, RefsiteTracksWindingTarget) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body quat="1 1 0 0">
        <site name="reference" quat="1 0 1 0"/>
      </body>
      <body name="box">
        <freejoint/>
        <geom type="box" size=".05 .07 .03"/>
        <site name="end_effector" quat="1 1 1 1"/>
      </body>
    </worldbody>
    <actuator>
      <position name="rz" site="end_effector" refsite="reference"
                gear="0 0 0 0 0 1" kp="1" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  int rz = mj_name2id(model.get(), mjOBJ_ACTUATOR, "rz");
  ASSERT_GE(rz, 0);

  // ramp the rz target from 0 to 2*pi, slowly enough to track
  const mjtNum rate = 0.5;  // rad/s
  while (data->time < 2 * mjPI / rate) {
    data->ctrl[rz] = rate * data->time;
    mj_step(model.get(), data);

    // distance between target and actuator length, measured on the circle
    mjtNum error = data->ctrl[rz] - data->actuator_length[rz];
    error -= 2 * mjPI * mju_round(error / (2 * mjPI));
    ASSERT_LT(mju_abs(error), 0.5)
        << "tracking lost at time " << data->time << ", target "
        << data->ctrl[rz] << ", length " << data->actuator_length[rz];
  }

  mj_deleteData(data);
}

// Test single-axis winding on a ball joint with per-axis (wrapped) servos:
// a target ramped through pi is tracked smoothly.
TEST_F(CoreSmoothTest, BallTracksWindingTarget) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <position name="rx" joint="ball" gear="1 0 0" kp="1" dampratio="1"/>
      <position name="ry" joint="ball" gear="0 1 0" kp="1" dampratio="1"/>
      <position name="rz" joint="ball" gear="0 0 1" kp="1" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  int rz = mj_name2id(model.get(), mjOBJ_ACTUATOR, "rz");
  ASSERT_GE(rz, 0);

  // ramp the rz target from 0 to 2*pi, assert tracking on the circle
  const mjtNum rate = 0.5;  // rad/s
  while (data->time < 2 * mjPI / rate) {
    data->ctrl[rz] = rate * data->time;
    mj_step(model.get(), data);
    mjtNum error = data->ctrl[rz] - data->actuator_length[rz];
    error -= 2 * mjPI * mju_round(error / (2 * mjPI));
    ASSERT_LT(mju_abs(error), 0.5) << "tracking lost at time " << data->time;
  }

  mj_deleteData(data);
}

// Wrapped rotational intvelocity: actrange is optional, constant ctrl produces
// steady rotation over many periods, activation stays bounded.
TEST_F(CoreSmoothTest, IntVelocityWindsWithBoundedAct) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <intvelocity name="rz" joint="ball" gear="0 0 1" kp="1" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  // command constant angular rate for 4 full turns
  const mjtNum rate = 1.0;  // rad/s
  data->ctrl[0] = rate;
  while (data->time < 8 * mjPI / rate) {
    mj_step(model.get(), data);
    ASSERT_LT(mju_abs(data->act[0]), mjPI + 0.1) << "act unbounded";
  }

  // steady rotation at the commanded rate
  EXPECT_NEAR(data->actuator_velocity[0], rate, 0.01);

  mj_deleteData(data);
}

// mj_forward must not mutate state: wrapping of act happens at integration
// time (mj_advance), never in the forward pass.
TEST_F(CoreSmoothTest, ForwardDoesNotMutateAct) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <intvelocity name="rz" joint="ball" gear="0 0 1" kp="1" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  // forward leaves a far-from-length activation untouched, bit-for-bit
  data->act[0] = 100;
  mj_forward(model.get(), data);
  mj_forward(model.get(), data);
  EXPECT_EQ(data->act[0], 100);

  // stepping wraps it to a bounded representative
  mj_step(model.get(), data);
  EXPECT_LT(mju_abs(data->act[0]), mjPI + 0.1);

  mj_deleteData(data);
}

// expmap (axis-angle) vector to quaternion
static void Expmap2Quat(mjtNum quat[4], const mjtNum v[3]) {
  mjtNum angle = mju_norm3(v);
  if (angle < mjMINVAL) {
    quat[0] = 1;
    quat[1] = quat[2] = quat[3] = 0;
  } else {
    mjtNum axis[3] = {v[0] / angle, v[1] / angle, v[2] / angle};
    mju_axisAngle2Quat(quat, axis, angle);
  }
}

// geodesic distance between the orientations given by expmap vectors u and v
static mjtNum GeodesicError(const mjtNum u[3], const mjtNum v[3]) {
  mjtNum q_tgt[4], q_cur[4], q_err[4], e[3];
  Expmap2Quat(q_tgt, u);
  Expmap2Quat(q_cur, v);
  mju_negQuat(q_cur, q_cur);
  mju_mulQuat(q_err, q_tgt, q_cur);
  mju_quat2Vel(e, q_err, 1);
  return mju_norm3(e);
}

// mixed model: three scalar translation servos and one SO3 orientation servo
static constexpr char kSO3RefsiteXml[] = R"(
<mujoco>
  <option integrator="implicitfast">
    <flag contact="disable" gravity="disable"/>
  </option>
  <worldbody>
    <body quat="1 1 0 0">
      <site name="reference" quat="1 0 1 0"/>
    </body>
    <body name="box">
      <freejoint/>
      <geom type="box" size=".05 .07 .03"/>
      <site name="end_effector" quat="1 1 1 1"/>
    </body>
  </worldbody>
  <actuator>
    <position name="x" site="end_effector" refsite="reference" gear="1 0 0 0 0 0"
              kp="100" dampratio="1"/>
    <orientation name="orient" site="end_effector" refsite="reference" kp="1" dampratio="1"/>
    <position name="y" site="end_effector" refsite="reference" gear="0 1 0 0 0 0"
              kp="100" dampratio="1"/>
    <position name="z" site="end_effector" refsite="reference" gear="0 0 1 0 0 0"
              kp="100" dampratio="1"/>
  </actuator>
  <sensor>
    <actuatorpos actuator="orient"/>
    <actuatorfrc actuator="orient"/>
  </sensor>
</mujoco>
)";

// Layout of a mixed model: the SO3 actuator owns 3-wide control and output
// blocks, misaligning nu/nout/nactuator with the actuator index; sensors on it
// are 3-dimensional; the model round-trips through XML.
TEST_F(CoreSmoothTest, SO3MixedModelLayout) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kSO3RefsiteXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // counts: 4 actuators, 3+3 controls, 3+3 force outputs
  EXPECT_EQ(model->nactuator, 4);
  EXPECT_EQ(model->nu, 6);
  EXPECT_EQ(model->nout, 6);

  // the orientation actuator is second, exercising address accumulation
  int orient = mj_name2id(model.get(), mjOBJ_ACTUATOR, "orient");
  ASSERT_EQ(orient, 1);
  EXPECT_EQ(model->actuator_ctrladr[orient], 1);
  EXPECT_EQ(model->actuator_ctrlnum[orient], 3);
  EXPECT_EQ(model->actuator_outadr[orient], 1);
  EXPECT_EQ(model->actuator_outnum[orient], 3);
  EXPECT_EQ(model->actuator_trntype[orient], mjTRN_SO3);

  // actuator sensors report one value per force output
  EXPECT_EQ(model->sensor_dim[0], 3);
  EXPECT_EQ(model->sensor_dim[1], 3);
  EXPECT_EQ(model->sensor_adr[1], 3);

  // XML round-trip preserves the layout
  std::string saved = SaveAndReadXml(model.get());
  MjModelPtr model2 = LoadModelFromString(saved.c_str(), error, sizeof(error));
  ASSERT_THAT(model2.get(), NotNull()) << error;
  EXPECT_EQ(model2->nactuator, 4);
  EXPECT_EQ(model2->nu, 6);
  EXPECT_EQ(model2->nout, 6);
  EXPECT_EQ(model2->actuator_trntype[orient], mjTRN_SO3);
}

// A mixed-axis orientation target beyond the pi shell is a true equilibrium:
// zero force when the body is at the commanded orientation, convergence to it
// from the initial state.
TEST_F(CoreSmoothTest, SO3RefsiteMixedAxisEquilibrium) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kSO3RefsiteXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  int orient = mj_name2id(model.get(), mjOBJ_ACTUATOR, "orient");
  int uadr = model->actuator_ctrladr[orient];
  int oadr = model->actuator_outadr[orient];

  // target: 5.66 rad rotation about the mixed axis (1,1,0)/sqrt(2), beyond pi;
  // canonical (shortest) expmap is u*(1 - 2*pi/norm(u)) = (-.4429, -.4429, 0)
  mjtNum target[3] = {4, 4, 0};
  mjtNum shrink = 1 - 2 * mjPI / mju_norm3(target);
  mjtNum canonical[3] = {target[0] * shrink, target[1] * shrink,
                         target[2] * shrink};
  mju_copy3(data->ctrl + uadr, target);

  // place the body at the commanded orientation (site quat (1,1,1,1) permutes
  // site axes (x,y,z) to world axes (y,z,x)): force must vanish
  mjtNum world_target[3] = {0, 4, 4};
  Expmap2Quat(data->qpos + 3, world_target);
  mj_forward(model.get(), data);
  for (int k = 0; k < 3; k++) {
    EXPECT_LT(mju_abs(data->actuator_force[oadr + k]), MjTol(1e-10, 1e-6));
    EXPECT_LT(mju_abs(data->actuator_length[oadr + k] - canonical[k]),
              MjTol(1e-10, 1e-6));

    // sensors: actuatorpos = canonical expmap, actuatorfrc = 0
    EXPECT_LT(mju_abs(data->sensordata[k] - canonical[k]), MjTol(1e-10, 1e-6));
    EXPECT_LT(mju_abs(data->sensordata[3 + k]), MjTol(1e-10, 1e-6));
  }

  // from the initial state, converge to the commanded orientation
  mj_resetData(model.get(), data);
  mju_copy3(data->ctrl + uadr, target);
  while (data->time < 10) {
    mj_step(model.get(), data);
  }
  for (int k = 0; k < 3; k++) {
    EXPECT_LT(mju_abs(data->actuator_length[oadr + k] - canonical[k]), 1e-3);
    EXPECT_LT(mju_abs(data->actuator_velocity[oadr + k]), 1e-3);
  }

  mj_deleteData(data);
}

// Test smooth tracking while winding one axis with another axis held nonzero:
// the regime where per-axis servo errors cannot work and only the geodesic
// error on SO(3) tracks correctly.
TEST_F(CoreSmoothTest, SO3RefsiteTracksMixedWindingTarget) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kSO3RefsiteXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  int orient = mj_name2id(model.get(), mjOBJ_ACTUATOR, "orient");
  int uadr = model->actuator_ctrladr[orient];
  int oadr = model->actuator_outadr[orient];

  // hold rx at 1 rad, let the servo settle
  data->ctrl[uadr] = 1;
  while (data->time < 2) {
    mj_step(model.get(), data);
  }

  // ramp the rz target from 0 to 2*pi
  const mjtNum rate = 0.5;  // rad/s
  mjtNum start = data->time;
  while (data->time - start < 2 * mjPI / rate) {
    data->ctrl[uadr + 2] = rate * (data->time - start);
    mj_step(model.get(), data);

    // geodesic distance between commanded and current orientation
    mjtNum err = GeodesicError(data->ctrl + uadr, data->actuator_length + oadr);
    ASSERT_LT(err, 0.5) << "tracking lost at time " << data->time
                        << ", target rz " << data->ctrl[uadr + 2];
  }

  mj_deleteData(data);
}

// Mixed-axis target beyond the pi shell on ball joints: the SO3 actuator has
// an exact equilibrium at the commanded orientation, per-axis wrapped servos
// do not.
TEST_F(CoreSmoothTest, SO3BallMixedAxisContrast) {
  constexpr char kOrientationPath[] =
      "engine/testdata/actuation/orientation.xml";
  const std::string xml_path = GetTestDataFilePath(kOrientationPath);
  char error[1024];
  MjModelPtr model(mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model.get());

  // place both joints exactly at the target orientation, expmap (4, 4, 0)
  mjtNum target[3] = {4, 4, 0};
  mjtNum quat[4];
  Expmap2Quat(quat, target);
  for (const char* name : {"peraxis", "expmap"}) {
    int jnt = mj_name2id(model.get(), mjOBJ_JOINT, name);
    mju_copy4(data->qpos + model->jnt_qposadr[jnt], quat);
  }

  int rx_peraxis = mj_name2id(model.get(), mjOBJ_ACTUATOR, "rx_peraxis");
  int orient = mj_name2id(model.get(), mjOBJ_ACTUATOR, "expmap");
  int uadr = model->actuator_ctrladr[orient];
  int oadr = model->actuator_outadr[orient];
  data->ctrl[rx_peraxis] = data->ctrl[rx_peraxis + 1] = 4;
  data->ctrl[uadr] = data->ctrl[uadr + 1] = 4;
  mj_forward(model.get(), data);

  // SO3: zero force at the commanded orientation
  for (int k = 0; k < 3; k++) {
    EXPECT_LT(mju_abs(data->actuator_force[oadr + k]), MjTol(1e-10, 1e-6));
  }

  // per-axis: residual force kp*(4.443 - 2*pi) = -1.84 on the wound members
  EXPECT_GT(mju_abs(data->actuator_force[rx_peraxis]), 1);
  EXPECT_GT(mju_abs(data->actuator_force[rx_peraxis + 1]), 1);

  mj_deleteData(data);
}

// Geodesic servo converges to large mixed-axis targets from rest: no limit
// cycles. Regression test: a parent-frame error driving child-frame torques is
// non-gradient feedback which pumps energy at large angles, settling into
// steady spinning.
TEST_F(CoreSmoothTest, SO3LargeAngleConvergence) {
  constexpr char kOrientationPath[] =
      "engine/testdata/actuation/orientation.xml";
  const std::string xml_path = GetTestDataFilePath(kOrientationPath);
  char error[1024];
  MjModelPtr model(mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model.get());

  int expmap = mj_name2id(model.get(), mjOBJ_ACTUATOR, "expmap");
  int jnt = mj_name2id(model.get(), mjOBJ_JOINT, "expmap");
  int uadr = model->actuator_ctrladr[expmap];
  int dofadr = model->jnt_dofadr[jnt];

  mjtNum targets[4][3] = {{1, 1, 1}, {-1, -1, 0}, {1, -1, 1}, {2.2, 2.2, 2.2}};
  for (const auto& u : targets) {
    SCOPED_TRACE(testing::Message()
                 << "target (" << u[0] << ", " << u[1] << ", " << u[2] << ")");
    mj_resetData(model.get(), data);
    mju_copy3(data->ctrl + uadr, u);
    for (int i = 0; i < 4000; i++) {
      mj_step(model.get(), data);
    }

    // orientation error and angular velocity vanish
    mjtNum q_tgt[4], q_cur[4], e[3];
    mjtNum axis[3] = {u[0], u[1], u[2]};
    mjtNum angle = mju_normalize3(axis);
    mju_axisAngle2Quat(q_tgt, axis, angle);
    mju_copy4(q_cur, data->qpos + model->jnt_qposadr[jnt]);
    mju_normalize4(q_cur);
    mju_subQuat(e, q_tgt, q_cur);
    EXPECT_LT(mju_norm3(e), MjTol(1e-4, 1e-2));
    EXPECT_LT(mju_norm3(data->qvel + dofadr), MjTol(1e-4, 1e-2));
  }
  mj_deleteData(data);
}

// Neutral ctrl: reset zeroes all controls except quat (to the identity).
TEST_F(CoreSmoothTest, SO3QuatNeutralCtrl) {
  constexpr char kOrientationPath[] =
      "engine/testdata/actuation/orientation.xml";
  const std::string xml_path = GetTestDataFilePath(kOrientationPath);
  char error[1024];
  MjModelPtr model(mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model.get());

  int quat = mj_name2id(model.get(), mjOBJ_ACTUATOR, "quat");
  int uadr = model->actuator_ctrladr[quat];
  for (int trial = 0; trial < 2; trial++) {
    for (int j = 0; j < model->nu; j++) {
      EXPECT_EQ(data->ctrl[j], j == uadr ? 1 : 0)
          << "ctrl " << j << " trial " << trial;
    }
    mju_fill(data->ctrl, 0.5, model->nu);
    mj_resetData(model.get(), data);
  }
  mj_deleteData(data);
}

// Input names: the declared input of a servo, chart components for SO3.
TEST_F(CoreSmoothTest, ActuatorInputNames) {
  constexpr char kOrientationPath[] =
      "engine/testdata/actuation/orientation.xml";
  const std::string xml_path = GetTestDataFilePath(kOrientationPath);
  char error[1024];
  MjModelPtr model(mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error)));
  ASSERT_THAT(model.get(), NotNull()) << "Failed to load model: " << error;

  int rx_peraxis = mj_name2id(model.get(), mjOBJ_ACTUATOR, "rx_peraxis");
  int expmap = mj_name2id(model.get(), mjOBJ_ACTUATOR, "expmap");
  int quat = mj_name2id(model.get(), mjOBJ_ACTUATOR, "quat");
  EXPECT_STREQ(mj_actuatorInputName(model.get(), rx_peraxis, 0), "pos");
  EXPECT_STREQ(mj_actuatorInputName(model.get(), expmap, 0), "rx");
  EXPECT_STREQ(mj_actuatorInputName(model.get(), expmap, 2), "rz");
  EXPECT_EQ(mj_actuatorInputName(model.get(), expmap, 3),
            nullptr);  // out of range
  EXPECT_STREQ(mj_actuatorInputName(model.get(), quat, 0), "qw");
  EXPECT_STREQ(mj_actuatorInputName(model.get(), quat, 3), "qz");
}

// SO3 integrator variant: act is the 3D orientation setpoint; constant ctrl
// produces steady rotation over many periods with bounded activation.
TEST_F(CoreSmoothTest, SO3IntVelocityWindsWithBoundedAct) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <general name="rot" joint="ball" dyntype="integrator"
               gaintype="so3" biastype="so3" gainprm="1" biasprm="0 -1 -1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // one actuator: 3 controls, 3 outputs, 3 activations
  EXPECT_EQ(model->nu, 3);
  EXPECT_EQ(model->nout, 3);
  EXPECT_EQ(model->na, 3);

  mjData* data = mj_makeData(model.get());

  // spin about z for 4 full turns
  const mjtNum rate = 1.0;  // rad/s
  data->ctrl[2] = rate;
  while (data->time < 8 * mjPI / rate) {
    mj_step(model.get(), data);
    ASSERT_LT(mju_norm3(data->act), mjPI + 0.1) << "act unbounded";
  }

  // steady rotation at the commanded rate about z
  EXPECT_NEAR(data->actuator_velocity[2], rate, 0.02);

  mj_deleteData(data);
}

// Compile-time validation of the SO3 actuator.
TEST_F(CoreSmoothTest, SO3CompileErrors) {
  char error[1024];

  // hinge joint target: rejected
  static constexpr char hinge_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size=".05"/>
      </body>
    </worldbody>
    <actuator>
      <orientation joint="hinge" kp="1"/>
    </actuator>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(hinge_xml, error, sizeof(error));
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("ball"));

  // site without refsite: rejected
  static constexpr char nosite_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <freejoint/>
        <geom size=".05"/>
        <site name="ee"/>
      </body>
    </worldbody>
    <actuator>
      <orientation site="ee" kp="1"/>
    </actuator>
  </mujoco>
  )";
  model = LoadModelFromString(nosite_xml, error, sizeof(error));
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("refsite"));

  // mismatched gaintype/biastype: rejected
  static constexpr char mismatch_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="ball" gaintype="so3" biastype="affine" gainprm="1"/>
    </actuator>
  </mujoco>
  )";
  model = LoadModelFromString(mismatch_xml, error, sizeof(error));
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("both"));

  // forcerange with nonzero lower bound: rejected (force clamped on the norm)
  static constexpr char forcerange_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <orientation joint="ball" kp="1" forcerange="-4 4"/>
    </actuator>
  </mujoco>
  )";
  model = LoadModelFromString(forcerange_xml, error, sizeof(error));
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("lower bound must be 0"));
}

// forcerange clamps the norm of the SO3 output torque, preserving direction.
TEST_F(CoreSmoothTest, SO3ForcerangeClampsNorm) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="unclamped" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
      <body pos="0 0 .3">
        <joint name="clamped" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <orientation name="unclamped" joint="unclamped" kp="1"/>
      <orientation name="clamped" joint="clamped" kp="1" forcerange="0 .5"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  // command the same mixed-axis target, error norm sqrt(5) > 0.5
  int unclamped = mj_name2id(model.get(), mjOBJ_ACTUATOR, "unclamped");
  int clamped = mj_name2id(model.get(), mjOBJ_ACTUATOR, "clamped");
  for (int i : {unclamped, clamped}) {
    int uadr = model->actuator_ctrladr[i];
    data->ctrl[uadr + 0] = 1;
    data->ctrl[uadr + 1] = 2;
    data->ctrl[uadr + 2] = 0;
  }
  mj_forward(model.get(), data);

  // clamped force has norm forcerange[1], parallel to the unclamped force
  const mjtNum* f_unclamped =
      data->actuator_force + model->actuator_outadr[unclamped];
  const mjtNum* f_clamped =
      data->actuator_force + model->actuator_outadr[clamped];
  mjtNum norm_unclamped = mju_norm3(f_unclamped);
  EXPECT_GT(norm_unclamped, 0.5);
  EXPECT_NEAR(mju_norm3(f_clamped), 0.5, MjTol(1e-12, 1e-6));
  mjtNum scale = 0.5 / norm_unclamped;
  for (int k = 0; k < 3; k++) {
    EXPECT_NEAR(f_clamped[k], scale * f_unclamped[k], MjTol(1e-12, 1e-6));
  }

  mj_deleteData(data);
}

// Quat-setpoint variant of the SO3 servo: 4 inputs, 3 outputs -- the first
// actuator with different input and output widths.
TEST_F(CoreSmoothTest, SO3QuatSetpoint) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body pos="-.15 0 .2">
        <joint name="ball_scalar" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
      <body pos=".15 0 .2">
        <joint name="ball_quat" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <position name="rz" joint="ball_scalar" gear="0 0 1" kp="1" dampratio="1"/>
      <orientation name="orient" joint="ball_quat" kp="1" dampratio="1" input="quat"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // rectangular layout: 2 actuators, 1+4 controls, 1+3 force outputs
  EXPECT_EQ(model->nactuator, 2);
  EXPECT_EQ(model->nu, 5);
  EXPECT_EQ(model->nout, 4);
  int orient = mj_name2id(model.get(), mjOBJ_ACTUATOR, "orient");
  int uadr = model->actuator_ctrladr[orient];
  int oadr = model->actuator_outadr[orient];
  EXPECT_EQ(uadr, 1);
  EXPECT_EQ(model->actuator_ctrlnum[orient], 4);
  EXPECT_EQ(oadr, 1);
  EXPECT_EQ(model->actuator_outnum[orient], 3);

  // XML round-trip preserves the input chart
  std::string saved = SaveAndReadXml(model.get());
  MjModelPtr model2 = LoadModelFromString(saved.c_str(), error, sizeof(error));
  ASSERT_THAT(model2.get(), NotNull()) << error;
  EXPECT_EQ(model2->nu, 5);
  EXPECT_EQ(model2->nout, 4);

  mjData* data = mj_makeData(model.get());

  // zero ctrl commands the identity orientation: zero force at qpos0
  mj_forward(model.get(), data);
  for (int k = 0; k < 3; k++) {
    EXPECT_LT(mju_abs(data->actuator_force[oadr + k]), MjTol(1e-10, 1e-6));
  }

  // target beyond the pi shell, mixed axis
  mjtNum target[3] = {4, 4, 0};
  mjtNum q_tgt[4];
  Expmap2Quat(q_tgt, target);
  int jnt = mj_name2id(model.get(), mjOBJ_JOINT, "ball_quat");

  // scale and antipodal invariance: q, 2q and -q command the same orientation
  mjtNum ctrl_variants[3][4];
  mju_copy4(ctrl_variants[0], q_tgt);
  for (int k = 0; k < 4; k++) {
    ctrl_variants[1][k] = 2 * q_tgt[k];
    ctrl_variants[2][k] = -q_tgt[k];
  }
  for (int v = 0; v < 3; v++) {
    mj_resetData(model.get(), data);
    mju_copy4(data->qpos + model->jnt_qposadr[jnt], q_tgt);
    mju_copy4(data->ctrl + uadr, ctrl_variants[v]);
    mj_forward(model.get(), data);
    for (int k = 0; k < 3; k++) {
      EXPECT_LT(mju_abs(data->actuator_force[oadr + k]), MjTol(1e-10, 1e-6))
          << "variant " << v;
    }
  }

  // from the initial state, converge to the commanded orientation
  mj_resetData(model.get(), data);
  mju_copy4(data->ctrl + uadr, q_tgt);
  while (data->time < 10) {
    mj_step(model.get(), data);
  }
  mjtNum shrink = 1 - 2 * mjPI / mju_norm3(target);
  for (int k = 0; k < 3; k++) {
    EXPECT_LT(mju_abs(data->actuator_length[oadr + k] - target[k] * shrink),
              1e-3);
    EXPECT_LT(mju_abs(data->actuator_velocity[oadr + k]), 1e-3);
  }

  mj_deleteData(data);
}

// The quat input chart requires stateless dynamics.
TEST_F(CoreSmoothTest, SO3QuatSetpointRequiresStateless) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="ball" dyntype="integrator" input="quat"
               gaintype="so3" biastype="so3" gainprm="1" biasprm="0 -1 -1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("dyntype"));
}

// PID servo with vref = 0 reproduces the position servo exactly.
TEST_F(CoreSmoothTest, PidMatchesPositionServo) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable"/>
    </option>
    <worldbody>
      <!-- identical overlapping bodies (contacts disabled): world-frame
           arithmetic is bit-identical, so the trajectories must be too -->
      <body pos="0 0 .2">
        <joint name="h_position" axis="0 1 0"/>
        <geom type="capsule" size=".02" fromto="0 0 0 .2 0 0"/>
      </body>
      <body pos="0 0 .2">
        <joint name="h_pd" axis="0 1 0"/>
        <geom type="capsule" size=".02" fromto="0 0 0 .2 0 0"/>
      </body>
    </worldbody>
    <actuator>
      <position name="servo" joint="h_position" kp="10" dampratio="1"/>
      <pid name="pid" joint="h_pd" kp="10" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // layout: 2 actuators, 1+2 controls, 1+1 outputs
  EXPECT_EQ(model->nactuator, 2);
  EXPECT_EQ(model->nu, 3);
  EXPECT_EQ(model->nout, 2);
  int pid = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pid");
  int uadr = model->actuator_ctrladr[pid];
  EXPECT_EQ(model->actuator_ctrlnum[pid], 2);

  mjData* data = mj_makeData(model.get());
  int j_servo = mj_name2id(model.get(), mjOBJ_JOINT, "h_position");
  int j_pd = mj_name2id(model.get(), mjOBJ_JOINT, "h_pd");

  // ramp the position target on both, v* = 0 on the pid
  while (data->time < 3) {
    mjtNum target = 0.8 * data->time;
    data->ctrl[0] = target;
    data->ctrl[uadr] = target;
    data->ctrl[uadr + 1] = 0;
    mj_step(model.get(), data);
    ASSERT_EQ(data->warning[mjWARN_BADQACC].number, 0) << "diverged";
    ASSERT_EQ(data->qpos[model->jnt_qposadr[j_servo]],
              data->qpos[model->jnt_qposadr[j_pd]])
        << "trajectories diverge at time " << data->time;
  }

  mj_deleteData(data);
}

// Constant velocity setpoint produces steady motion at the commanded rate.
TEST_F(CoreSmoothTest, PidVelocitySetpoint) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
    </worldbody>
    <actuator>
      <pid name="pid" joint="slide" kp="0" kv="10"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  data->ctrl[1] = 0.7;  // v*
  while (data->time < 3) {
    mj_step(model.get(), data);
    ASSERT_EQ(data->warning[mjWARN_BADQACC].number, 0) << "diverged";
  }
  EXPECT_NEAR(data->qvel[0], 0.7, MjTol(1e-6, 2e-6));

  mj_deleteData(data);
}

// The feedforward input adds directly to the actuator force.
TEST_F(CoreSmoothTest, PidFeedforward) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
    </worldbody>
    <actuator>
      <pid name="pid" joint="slide" kp="1" kv="1" input="pos vel ff"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_EQ(model->nu, 3);
  EXPECT_EQ(model->nout, 1);

  mjData* data = mj_makeData(model.get());
  data->ctrl[2] = 1.25;  // ff, with zero position/velocity error
  mj_forward(model.get(), data);
  EXPECT_EQ(data->actuator_force[0], 1.25);

  mj_deleteData(data);
}

// Input subsets: present inputs pack in canonical order, absent setpoints are
// zero, making single-input PIDs match the corresponding SISO servos.
TEST_F(CoreSmoothTest, PidInputSubsets) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j1" type="slide" axis="1 0 0"/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
      <body>
        <joint name="j2" type="slide" axis="1 0 0"/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
    </worldbody>
    <actuator>
      <pid joint="j1" kp="7" input="pos"/>
      <position joint="j1" kp="7"/>
      <pid joint="j2" kp="0" kv="3" input="vel"/>
      <velocity joint="j2" kv="3"/>
      <pid joint="j2" kp="5" kv="2" input="pos ff"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjModel* m = model.get();

  // layout: subsets shrink the control blocks
  EXPECT_EQ(m->nactuator, 5);
  EXPECT_EQ(m->nout, 5);
  EXPECT_EQ(m->nu, 6);
  int expected_ctrlnum[5] = {1, 1, 1, 1, 2};
  for (int i = 0; i < 5; i++) {
    EXPECT_EQ(m->actuator_ctrlnum[i], expected_ctrlnum[i]) << "actuator " << i;
  }

  mjData* data = mj_makeData(m);
  data->qpos[0] = 0.2;
  data->qpos[1] = -0.3;
  data->qvel[0] = 0.5;
  data->qvel[1] = -0.4;
  data->ctrl[0] = data->ctrl[1] = 0.6;   // pos-only pid and position servo
  data->ctrl[2] = data->ctrl[3] = -0.8;  // vel-only pid and velocity servo
  data->ctrl[4] = 0.3;                   // pos of the [pos, ff] pid
  data->ctrl[5] = 0.9;                   // ff  of the [pos, ff] pid
  mj_forward(m, data);

  // single-input PIDs match the SISO servos
  EXPECT_DOUBLE_EQ(data->actuator_force[0], data->actuator_force[1]);
  EXPECT_DOUBLE_EQ(data->actuator_force[2], data->actuator_force[3]);

  // [pos, ff]: kp*(qref - l) - kv*ldot + ff (absent velocity setpoint is zero)
  mjtNum expected = 5 * (0.3 - data->qpos[1]) - 2 * data->qvel[1] + 0.9;
  EXPECT_MJTNUM_EQ(data->actuator_force[4], expected);

  // input names skip absent inputs
  EXPECT_STREQ(mj_actuatorInputName(m, 4, 0), "pos");
  EXPECT_STREQ(mj_actuatorInputName(m, 4, 1), "ff");

  mj_deleteData(data);
}

// Integral action eliminates the steady-state error of a weak P servo under
// gravity; the integral state is clamped by imax.
TEST_F(CoreSmoothTest, PidIntegralAction) {
  static constexpr char xml_fmt[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable"/>
    </option>
    <worldbody>
      <body pos="0 0 .5">
        <joint name="hinge" axis="0 1 0"/>
        <geom type="capsule" size=".02" fromto="0 0 0 .2 0 0"/>
      </body>
    </worldbody>
    <actuator>
      <pid name="pid" joint="hinge" kp="1" dampratio="1" ki="%s" imax="2"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  char xml[2048];

  // P-only: gravity induces a steady-state error at target q* = 0
  snprintf(xml, sizeof(xml), xml_fmt, "0");
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_EQ(model->na, 0);
  mjData* data = mj_makeData(model.get());
  while (data->time < 10) {
    mj_step(model.get(), data);
    ASSERT_EQ(data->warning[mjWARN_BADQACC].number, 0) << "diverged";
  }
  mjtNum p_error = mju_abs(data->qpos[0]);
  EXPECT_GT(p_error, 0.05);
  mj_deleteData(data);

  // with integral action: error is eliminated, integral state is bounded
  snprintf(xml, sizeof(xml), xml_fmt, "2");
  model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_EQ(model->na, 1);
  data = mj_makeData(model.get());
  while (data->time < 20) {
    mj_step(model.get(), data);
    ASSERT_LE(mju_abs(data->act[0]), 2 + 1e-10)
        << "integral state exceeds imax";
  }
  EXPECT_LT(mju_abs(data->qpos[0]), 1e-3);
  mj_deleteData(data);
}

// slewmax limits the effective setpoint rate through an activation state.
TEST_F(CoreSmoothTest, PidSlewRateLimit) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.001"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom type="box" size=".1 .1 .1" mass="1"/>
      </body>
    </worldbody>
    <actuator>
      <pid name="servo" joint="slide" kp="200" kv="30" slewmax="0.5"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_EQ(model->actuator_actnum[0], 1);  // slew state
  mjData* data = mj_makeData(model.get());

  // step the setpoint to 1: the effective setpoint (act) ramps at slewmax
  data->ctrl[0] = 1.0;
  mjtNum t_ramp = 1.0 / 0.5;  // setpoint distance / slewmax
  while (data->time < t_ramp - 0.1) {
    mj_step(model.get(), data);
    EXPECT_LE(data->act[0], 0.5 * data->time + 1e-9) << "slew exceeded";
  }
  while (data->time < 3 * t_ramp) {
    mj_step(model.get(), data);
  }

  // the effective setpoint reached the command, and the joint tracked it
  EXPECT_NEAR(data->act[0], 1.0, 1e-6);
  EXPECT_NEAR(data->qpos[0], 1.0, 0.01);

  mj_deleteData(data);
}

// PID on a rotational transmission: the position setpoint wraps, winding
// targets are tracked smoothly through pi.
TEST_F(CoreSmoothTest, PidTracksWindingTarget) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom type="box" size=".05 .07 .03"/>
      </body>
    </worldbody>
    <actuator>
      <pid name="rz" joint="ball" gear="0 0 1" kp="1" dampratio="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  mjData* data = mj_makeData(model.get());

  const mjtNum rate = 0.5;
  while (data->time < 2 * mjPI / rate) {
    data->ctrl[0] = rate * data->time;
    data->ctrl[1] = rate;  // matched velocity setpoint
    mj_step(model.get(), data);
    mjtNum err = data->ctrl[0] - data->actuator_length[0];
    err -= 2 * mjPI * mju_round(err / (2 * mjPI));
    ASSERT_LT(mju_abs(err), 0.5) << "tracking lost at time " << data->time;
  }

  mj_deleteData(data);
}

// PID parameters compose through defaults classes; the model round-trips.
TEST_F(CoreSmoothTest, PidDefaultsAndRoundtrip) {
  static constexpr char xml[] = R"(
  <mujoco>
    <default>
      <default class="arm">
        <pid kp="7" ki="3" imax="1.5" velrange="-2 2" input="pos vel ff"/>
      </default>
    </default>
    <worldbody>
      <body>
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
    </worldbody>
    <actuator>
      <pid name="pid" joint="slide" class="arm"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // inherited: kp, ki, imax, input, velrange
  EXPECT_EQ(model->nu, 3);
  EXPECT_EQ(model->na, 1);
  EXPECT_EQ(model->actuator_gainprm[0], 3);   // ki
  EXPECT_EQ(model->actuator_biasprm[1], -7);  // -kp
  EXPECT_EQ(model->actuator_dynprm[0], 1.5);  // imax
  EXPECT_EQ(model->actuator_dyntype[0], mjDYN_PID);
  EXPECT_EQ(model->actuator_ctrlrange[2], -2);  // velrange lo, input 1
  EXPECT_EQ(model->actuator_ctrlrange[3], 2);
  EXPECT_TRUE(model->actuator_ctrllimited[1]);

  // round-trip preserves everything
  std::string saved = SaveAndReadXml(model.get());
  MjModelPtr model2 = LoadModelFromString(saved.c_str(), error, sizeof(error));
  ASSERT_THAT(model2.get(), NotNull()) << error;
  EXPECT_EQ(model2->nu, 3);
  EXPECT_EQ(model2->na, 1);
  EXPECT_EQ(model2->actuator_gainprm[0], 3);
  EXPECT_EQ(model2->actuator_ctrlrange[2], -2);
}

static const char* const kInertiaPath = "engine/testdata/inertia.xml";

TEST_F(CoreSmoothTest, FactorI) {
  const std::string xml_path = GetTestDataFilePath(kInertiaPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;

  mjData* data = mj_makeData(model);
  mj_forward(model, data);

  // dense L matrix
  int nv = model->nv;
  vector<mjtNum> Ldense(nv * nv, 0);
  mju_sparse2dense(Ldense.data(), data->qLD, nv, nv, model->M_rownnz,
                   model->M_rowadr, model->M_colind);
  for (int i = 0; i < nv; i++) {
    // set diagonal to 1
    Ldense[i * nv + i] = 1;
  }

  // dense D matrix
  vector<mjtNum> Ddense(nv * nv);
  mju_sparse2dense(Ddense.data(), data->qLD, nv, nv, model->M_rownnz,
                   model->M_rowadr, model->M_colind);
  for (int i = 0; i < nv; i++) {
    for (int j = 0; j < nv; j++) {
      // zero everything except the diagonal
      if (i != j) Ddense[i * nv + j] = 0;
    }
  }

  // perform multiplication: M = L^T * D * L
  vector<mjtNum> tmp(nv * nv);
  vector<mjtNum> M(nv * nv);
  mju_mulMatMat(tmp.data(), Ddense.data(), Ldense.data(), nv, nv, nv);
  mju_mulMatTMat(M.data(), Ldense.data(), tmp.data(), nv, nv, nv);

  // dense M matrix
  vector<mjtNum> Mexpected(nv * nv);
  mj_fullM(model, data, Mexpected.data());

  // expect matrices to match to floating point precision
  EXPECT_THAT(M, Pointwise(MjNear(1e-12, 3e-4), Mexpected));

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(CoreSmoothTest, SubtreeVelSleepingChildAngularMomentum) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="asleep_body" pos="1 0 0" sleep="init">
        <joint name="j1" type="slide" axis="0 1 0"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body name="awake_body" pos="-1 0 0">
        <joint name="j2" type="slide" axis="0 1 0"/>
        <geom size="0.1" mass="1"/>
      </body>
    </worldbody>
    <sensor>
      <subtreeangmom body="world"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  MjDataPtr d_sleep = MakeData(model);
  // Seed stale values in sleeping body subtree buffers to verify they are
  // cleared before accumulating parent Steiner angular momentum.
  d_sleep->subtree_linvel[3 * 1 + 1] = 99.0;
  d_sleep->subtree_angmom[3 * 1 + 2] = 99.0;
  d_sleep->qvel[1] = 2.0;
  mj_forward(model.get(), d_sleep.get());

  MjModelPtr model_nosleep = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model_nosleep.get(), NotNull()) << error;
  model_nosleep->opt.enableflags &= ~mjENBL_SLEEP;
  MjDataPtr d_nosleep = MakeData(model_nosleep);
  d_nosleep->qvel[1] = 2.0;
  mj_forward(model_nosleep.get(), d_nosleep.get());

  EXPECT_EQ(d_sleep->subtree_linvel[3 * 1 + 1], 0.0);
  EXPECT_EQ(d_sleep->subtree_angmom[3 * 1 + 2], 0.0);
  EXPECT_NEAR(d_sleep->subtree_angmom[2], d_nosleep->subtree_angmom[2],
              MjTol(1e-12, 1e-6));
  EXPECT_NEAR(d_sleep->sensordata[2], d_nosleep->sensordata[2],
              MjTol(1e-12, 1e-6));
}

TEST_F(CoreSmoothTest, TendonArmatureAndBiasSkipSleepingDof) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="b0" sleep="init">
        <joint name="j0" type="hinge" axis="0 0 1"/>
        <geom size=".1" mass="1"/>
        <site name="s0" pos="0.2 0.1 0"/>
      </body>
      <body name="b1" pos="1 0 0">
        <joint name="j1" type="hinge" axis="0 0 1"/>
        <geom size=".1" mass="1"/>
        <site name="s1" pos="0.2 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t01" armature="1.5">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  mock_warning_handler.ExpectWarnings(
      "inertial coupling between branches is not modeled");
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  ASSERT_EQ(data->tree_awake[0], 0);
  ASSERT_EQ(data->tree_awake[1], 1);

  data->qvel[1] = 2.0;
  mj_forward(model.get(), data.get());
  mjtNum m0_first = data->M[model->M_rowadr[0]];
  mjtNum bias0_first = data->qfrc_bias[0];

  // Repeated forward passes must not accumulate into unzeroed sleeping DOF 0.
  mj_forward(model.get(), data.get());
  EXPECT_MJTNUM_EQ(data->M[model->M_rowadr[0]], m0_first);
  EXPECT_MJTNUM_EQ(data->qfrc_bias[0], bias0_first);
}

TEST_F(CoreSmoothTest, RnePopulatesCallerBufferWhenSleeping) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 -9.81">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="mount" pos="0 0 1">
        <geom size="0.05"/>
        <body name="sleep_tree" pos="0 0 0" sleep="init">
          <joint name="j_sleep" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size="0.1" pos="0.5 0 0" mass="2"/>
        </body>
        <body name="awake_tree" pos="0 1 0">
          <joint name="j_awake" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size="0.1" pos="0.5 0 0" mass="2"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  data->qvel[1] = 1.5;
  mj_forward(model.get(), data.get());

  MjModelPtr model_nosleep = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model_nosleep.get(), NotNull()) << error;
  model_nosleep->opt.enableflags &= ~mjENBL_SLEEP;
  MjDataPtr data_nosleep = MakeData(model_nosleep);
  data_nosleep->qvel[1] = 1.5;
  mj_forward(model_nosleep.get(), data_nosleep.get());
  mju_copy(data_nosleep->qacc, data->qacc, model->nv);

  for (int flg_acc : {0, 1}) {
    std::vector<mjtNum> expected(model->nv, 0.0);
    mj_rne(model_nosleep.get(), data_nosleep.get(), flg_acc, expected.data());

    std::vector<mjtNum> actual(model->nv, -9999.0);
    mj_rne(model.get(), data.get(), flg_acc, actual.data());
    for (int i = 0; i < model->nv; i++) {
      EXPECT_NEAR(actual[i], expected[i], MjTol(1e-12, 1e-5))
          << "flg_acc=" << flg_acc << " dof=" << i;
    }
  }
}

TEST_F(CoreSmoothTest, TendonBiasTwoTreeArmatureInversePopulatesSleepingDof) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="b0" sleep="init">
        <joint name="j0" type="hinge" axis="0 0 1"/>
        <geom size=".1" mass="1"/>
        <site name="s0" pos="0.2 0.1 0"/>
      </body>
      <body name="b1" pos="1 0 0">
        <joint name="j1" type="hinge" axis="0 0 1"/>
        <geom size=".1" mass="1"/>
        <site name="s1" pos="0.2 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t01" armature="1.5">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  mock_warning_handler.ExpectWarnings(
      "inertial coupling between branches is not modeled");
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  data->qvel[1] = 2.0;
  mj_forward(model.get(), data.get());

  MjModelPtr model_nosleep = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model_nosleep.get(), NotNull()) << error;
  model_nosleep->opt.enableflags &= ~mjENBL_SLEEP;
  MjDataPtr data_nosleep = MakeData(model_nosleep);
  data_nosleep->qvel[1] = 2.0;
  mj_forward(model_nosleep.get(), data_nosleep.get());
  mju_copy(data_nosleep->qacc, data->qacc, model->nv);

  mj_inverse(model.get(), data.get());
  mj_inverse(model_nosleep.get(), data_nosleep.get());

  EXPECT_NEAR(data->qfrc_inverse[0], data_nosleep->qfrc_inverse[0],
              MjTol(1e-12, 1e-5));
  EXPECT_NEAR(data->qfrc_inverse[1], data_nosleep->qfrc_inverse[1],
              MjTol(1e-12, 1e-5));

  std::vector<mjtNum> qfrc_actual(model->nv, 0.0);
  std::vector<mjtNum> qfrc_expected(model->nv, 0.0);
  mj_tendonBias(model.get(), data.get(), qfrc_actual.data());
  mj_tendonBias(model_nosleep.get(), data_nosleep.get(), qfrc_expected.data());
  EXPECT_NEAR(qfrc_actual[0], qfrc_expected[0], MjTol(1e-12, 1e-5));
  EXPECT_NEAR(qfrc_actual[1], qfrc_expected[1], MjTol(1e-12, 1e-5));
  EXPECT_NE(qfrc_actual[0], 0.0);
}

TEST_F(CoreSmoothTest, DynamicSleepRneCallerBufferMatchesZeroVelocity) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 -9.81">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="b_sleep" pos="0 0 1">
        <joint name="j_sleep" type="hinge" axis="0 0 1" damping="1"/>
        <geom type="sphere" size="0.1" pos="0.5 0 0" mass="2"/>
      </body>
      <body name="b_awake" pos="0 1 1">
        <joint name="j_awake" type="hinge" axis="0 0 1"/>
        <geom type="sphere" size="0.1" pos="0.5 0 0" mass="2"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Give b_sleep non-zero velocity below sleep tolerance so cvel is non-zero
  // before transitioning to sleep.
  data->qvel[0] = 0.5 * model->opt.sleep_tolerance;
  data->qvel[1] = 1.0;

  for (int step = 0; step < 20; step++) {
    data->qvel[1] = 1.0;
    mj_step(model.get(), data.get());
  }
  ASSERT_EQ(data->tree_awake[0], 0);
  ASSERT_EQ(data->tree_awake[1], 1);

  MjModelPtr model_nosleep = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model_nosleep.get(), NotNull()) << error;
  model_nosleep->opt.enableflags &= ~mjENBL_SLEEP;
  MjDataPtr data_nosleep = MakeData(model_nosleep);
  mju_copy(data_nosleep->qpos, data->qpos, model->nq);
  mju_copy(data_nosleep->qvel, data->qvel, model->nv);
  mju_copy(data_nosleep->qacc, data->qacc, model->nv);
  mj_forward(model_nosleep.get(), data_nosleep.get());

  for (int flg_acc : {0, 1}) {
    std::vector<mjtNum> expected(model->nv, 0.0);
    mj_rne(model_nosleep.get(), data_nosleep.get(), flg_acc, expected.data());

    std::vector<mjtNum> actual(model->nv, -9999.0);
    mj_rne(model.get(), data.get(), flg_acc, actual.data());

    for (int i = 0; i < model->nv; i++) {
      EXPECT_NEAR(actual[i], expected[i], MjTol(1e-12, 1e-5))
          << "flg_acc=" << flg_acc << " dof=" << i;
    }
  }
}

TEST_F(CoreSmoothTest, SolveLD) {
  const std::string xml_path = GetTestDataFilePath(kInertiaPath);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;

  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  int nv = m->nv;

  // arbitrary RHS vector y
  vector<mjtNum> y(nv);
  for (int i = 0; i < nv; i++) y[i] = 20 + 30 * i;
  for (int i = 0; i < nv; i += 2) y[i] = 0;

  // x = inv(M) * y
  vector<mjtNum> x = y;
  mj_solveLD(x.data(), d->qLD, d->qLDiagInv, nv, 1, m->M_rownnz, m->M_rowadr,
             m->M_colind, nullptr);

  // z = M * x
  vector<mjtNum> z(nv);
  mj_mulM(m, d, z.data(), x.data());

  // expect z to match y
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(z[i], y[i], MjTol(1e-12, 5e-4));
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(CoreSmoothTest, SolveLDmultipleVectors) {
  const std::string xml_path = GetTestDataFilePath(kInertiaPath);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;

  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  int nv = m->nv;
  int n = 3;

  // Y: arbitrary RHS vectors (nv x n)
  vector<mjtNum> Y(nv * n);
  for (int i = 0; i < nv * n; i++) Y[i] = 2 + 3 * i;
  for (int i = 0; i < nv * n; i += 3) Y[i] = 0;

  // X = inv(M) * Y
  vector<mjtNum> X = Y;
  mj_solveLD(X.data(), d->qLD, d->qLDiagInv, nv, n, m->M_rownnz, m->M_rowadr,
             m->M_colind, nullptr);

  // verify each vector: Z_i = M * X_i
  for (int i = 0; i < n; i++) {
    vector<mjtNum> z(nv);
    mj_mulM(m, d, z.data(), X.data() + i * nv);
    for (int j = 0; j < nv; j++) {
      EXPECT_NEAR(z[j], Y[i * nv + j], MjTol(1e-12, 5e-4));
    }
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(CoreSmoothTest, SolveM2) {
  const std::string xml_path = GetTestDataFilePath(kInertiaPath);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << "Failed to load model: " << error;

  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  // inverse square root of D from inertia LDL decomposition
  int nv = m->nv;
  vector<mjtNum> sqrtInvD(nv);
  for (int i = 0; i < nv; i++) {
    int diag = m->M_rowadr[i] + m->M_rownnz[i] - 1;
    sqrtInvD[i] = 1 / mju_sqrt(d->qLD[diag]);
  }

  // compare full solve and half solve
  int n = 3;
  vector<mjtNum> vec(nv * n);
  vector<mjtNum> vec2(nv * n);
  for (int i = 0; i < nv * n; i++) vec[i] = vec2[i] = 2 + 3 * i;
  for (int i = 0; i < nv * n; i += 3) vec[i] = vec2[i] = 0;
  vector<mjtNum> res(nv * n);

  mj_solveM2(m, d, res.data(), vec.data(), sqrtInvD.data(), n);
  mj_solveLD(vec2.data(), d->qLD, d->qLDiagInv, nv, n, m->M_rownnz, m->M_rowadr,
             m->M_colind, nullptr);

  // expect equality of dot(v, M^-1 * v) and dot(M^-1/2 * v, M^-1/2 * v)
  for (int i = 0; i < n; i++) {
    EXPECT_NEAR(mju_dot(vec2.data() + i * nv, vec.data() + i * nv, nv),
                mju_dot(res.data() + i * nv, res.data() + i * nv, nv),
                MjTol(1e-10, 1e-2));
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

// two coincident hinges make M exactly singular: the dof-0 pivot vanishes after
// eliminating dof 1; expect a clamped pivot, one INERTIA warning naming dof 0,
// and finite accelerations
TEST_F(CoreSmoothTest, FactorMClampsSingularPivotAndWarns) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint axis="0 0 1"/>
        <joint axis="0 0 1"/>
        <geom size="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  // expect warnings from both the compiler (mj_setConst) and mj_forward below
  mock_warning_handler.ExpectWarnings(
      "Inertia matrix is too close to singular");

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());

  EXPECT_EQ(data->warning[mjWARN_INERTIA].number, 1);
  EXPECT_EQ(data->warning[mjWARN_INERTIA].lastinfo, 0);
  for (int i = 0; i < model->nv; i++) {
    EXPECT_TRUE(std::isfinite(data->qacc[i]));
  }
}

// Scalar reference for mj_factorI implementing the textbook backward L'*D*L.
int FactorIReference(mjtNum* mat, mjtNum* diaginv, int nv, const int* rownnz,
                     const int* rowadr, const int* colind, const int* index) {
  int clamped = -1;
  for (int j = nv - 1; j >= 0; j--) {
    int k = index ? index[j] : j;
    int start = rowadr[k];
    int diag = rownnz[k] - 1;
    int end = start + diag;
    if (mat[end] < mjMINVAL) {
      mat[end] = mjMINVAL;
      if (clamped < 0) clamped = k;
    }
    mjtNum invD = 1 / mat[end];
    if (diaginv) diaginv[k] = invD;
    for (int adr = end - 1; adr >= start; adr--) {
      int i = colind[adr];
      mjtNum f = -mat[adr] * invD;
      mjtNum* dst = mat + rowadr[i];
      const mjtNum* src = mat + start;
      for (int q = 0; q < rownnz[i]; q++) {
        dst[q] += src[q] * f;
      }
    }
    for (int q = 0; q < diag; q++) {
      mat[start + q] *= invD;
    }
  }
  return clamped;
}

// Check that mj_factorI matches FactorIReference exactly on mat, diaginv, and
// clamped return value; return the clamped dof index.
int ExpectFactorIMatchesReference(absl::Span<const mjtNum> mat_in,
                                  bool with_diaginv, int nv_run, int nv_total,
                                  const int* rownnz, const int* rowadr,
                                  const int* colind, const int* index) {
  vector<mjtNum> mat_got(mat_in.begin(), mat_in.end());
  vector<mjtNum> mat_ref = mat_got;
  vector<mjtNum> inv_got(nv_total, -1);
  vector<mjtNum> inv_ref(nv_total, -1);

  int c_got =
      mj_factorI(mat_got.data(), with_diaginv ? inv_got.data() : nullptr,
                 nv_run, rownnz, rowadr, colind, index);
  int c_ref =
      FactorIReference(mat_ref.data(), with_diaginv ? inv_ref.data() : nullptr,
                       nv_run, rownnz, rowadr, colind, index);
  EXPECT_EQ(c_got, c_ref);
  EXPECT_EQ(std::memcmp(mat_got.data(), mat_ref.data(),
                        mat_in.size() * sizeof(mjtNum)),
            0);
  if (with_diaginv) {
    EXPECT_EQ(
        std::memcmp(inv_got.data(), inv_ref.data(), nv_total * sizeof(mjtNum)),
        0);
  }
  return c_got;
}

// Verify mj_factorI matches the scalar reference across articulated trees,
// deep chains (diag 0..17), sleep index filtering, and diaginv == nullptr.
TEST_F(CoreSmoothTest, FactorIMatchesReference) {
  // 1. Real articulated benchmark model (inertia.xml: mixed diagonal runs,
  //    short rows diag=1..3, branches, and deep chains).
  {
    const std::string xml_path = GetTestDataFilePath(kInertiaPath);
    char error[1024];
    MjModelPtr model(
        mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error)));
    ASSERT_THAT(model.get(), NotNull()) << error;
    mjModel* m = model.get();
    MjDataPtr data = MakeData(model);
    mjData* d = data.get();
    for (int i = 0; i < m->nv; i++) {
      d->qvel[i] = 0.2 * std::sin(0.5 * i + 0.1);
    }
    mj_step(m, d);
    mj_forward(m, d);

    absl::Span<const mjtNum> M(d->M, m->nC);
    for (bool with_diaginv : {true, false}) {
      ExpectFactorIMatchesReference(M, with_diaginv, m->nv, m->nv, m->M_rownnz,
                                    m->M_rowadr, m->M_colind, nullptr);
    }

    // Sleep-filtered factorization (largest tree awake)
    int best_tree = 0;
    for (int t = 1; t < m->ntree; t++) {
      if (m->tree_dofnum[t] > m->tree_dofnum[best_tree]) best_tree = t;
    }
    vector<int> awake_ind;
    for (int i = 0; i < m->nv; i++) {
      if (m->dof_treeid[i] == best_tree) awake_ind.push_back(i);
    }
    ASSERT_GE(awake_ind.size(), 6u);
    ExpectFactorIMatchesReference(
        M, /*with_diaginv=*/true, static_cast<int>(awake_ind.size()), m->nv,
        m->M_rownnz, m->M_rowadr, m->M_colind, awake_ind.data());
  }

  // 2. Deep serial chain (18 DOFs: diag 0..17) + side branches so every
  //    diag % 4 remainder is hit in both single-row and fused-chain paths.
  static constexpr char kChainXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 2">
        <freejoint/>
        <geom size="0.1" mass="1"/>
        <body pos="0 0 -0.2">
          <joint axis="1 0 0"/>
          <geom size="0.05" mass="0.5"/>
          <body pos="0 0 -0.2">
            <joint axis="0 1 0"/>
            <geom size="0.05" mass="0.5"/>
            <body pos="0 0 -0.2">
              <joint axis="0 0 1"/>
              <geom size="0.05" mass="0.5"/>
              <body pos="0 0 -0.2">
                <joint axis="1 1 0"/>
                <geom size="0.05" mass="0.5"/>
                <body pos="0 0 -0.2">
                  <joint axis="0 1 1"/>
                  <geom size="0.05" mass="0.5"/>
                  <body pos="0 0 -0.2">
                    <joint axis="1 0 1"/>
                    <geom size="0.05" mass="0.5"/>
                    <body pos="0 0 -0.2">
                      <joint axis="1 -1 0"/>
                      <geom size="0.05" mass="0.5"/>
                      <body pos="0 0 -0.2">
                        <joint axis="0 1 -1"/>
                        <geom size="0.05" mass="0.5"/>
                        <body pos="0 0 -0.2">
                          <joint axis="1 0 -1"/>
                          <geom size="0.05" mass="0.5"/>
                          <body pos="0 0 -0.2">
                            <joint axis="1 2 0"/>
                            <geom size="0.05" mass="0.5"/>
                            <body pos="0 0 -0.2">
                              <joint axis="0 1 2"/>
                              <geom size="0.05" mass="0.5"/>
                              <body pos="0 0 -0.2">
                                <joint axis="2 0 1"/>
                                <geom size="0.05" mass="0.5"/>
                              </body>
                            </body>
                          </body>
                        </body>
                      </body>
                    </body>
                  </body>
                </body>
              </body>
            </body>
          </body>
          <body pos="0.2 0 0">
            <joint axis="1 0 0"/>
            <geom size="0.05" mass="0.4"/>
            <body pos="0.2 0 0">
              <joint axis="0 1 0"/>
              <geom size="0.05" mass="0.4"/>
            </body>
          </body>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kChainXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  for (int i = 0; i < model->nv; i++) {
    data->qvel[i] = 0.3 * (i % 3 - 1);
  }
  mj_step(model.get(), data.get());
  mj_forward(model.get(), data.get());

  absl::Span<const mjtNum> M(data->M, model->nC);
  ExpectFactorIMatchesReference(M, /*with_diaginv=*/true, model->nv, model->nv,
                                model->M_rownnz, model->M_rowadr,
                                model->M_colind, nullptr);

  // Non-contiguous awake index subset: root freejoint + first hinge (0..6) and
  // side branch (18..19), skipping main branch (7..17); hits chain2 with
  // index != nullptr on (19, 18) and index[j-1] != k - 1 on (18, 6).
  ASSERT_EQ(model->nv, 20);
  const int sub_ind[] = {0, 1, 2, 3, 4, 5, 6, 18, 19};
  constexpr int nsub = sizeof(sub_ind) / sizeof(sub_ind[0]);
  ExpectFactorIMatchesReference(M, /*with_diaginv=*/true, nsub, model->nv,
                                model->M_rownnz, model->M_rowadr,
                                model->M_colind, sub_ind);
}

// Verify diagonal-only SIMD batching edge cases (run lengths, non-contiguous
// rowadr, per-lane clamping, diaginv == nullptr) and singular clamping inside
// fused chain rows.
TEST_F(CoreSmoothTest, FactorIDiagonalAndChainClamping) {
  // 1. Contiguous diagonal-only runs of lengths 1..11, clamping each lane
  for (int nv = 1; nv <= 11; nv++) {
    vector<int> rownnz(nv, 1), rowadr(nv), colind(nv);
    vector<mjtNum> base_mat(nv);
    for (int i = 0; i < nv; i++) {
      rowadr[i] = i;
      colind[i] = i;
      base_mat[i] = mjtNum(1.5) + mjtNum(0.25) * i;
    }

    // No clamping, single clamped dof at each position, and two clamped dofs
    for (int bad = -1; bad < nv; bad++) {
      vector<mjtNum> mat_in = base_mat;
      if (bad >= 0) {
        mat_in[bad] = (bad % 2 == 0) ? mjtNum(-1) : mjtNum(0);
        if (bad >= 2) mat_in[bad - 2] = mjtNum(-0.5);
      }
      int c_got = ExpectFactorIMatchesReference(
          mat_in, /*with_diaginv=*/true, nv, nv, rownnz.data(), rowadr.data(),
          colind.data(), nullptr);
      EXPECT_EQ(c_got, bad) << "nv=" << nv << " bad=" << bad;
      if (nv == 9 && (bad == -1 || bad == 5)) {
        int c_noinv = ExpectFactorIMatchesReference(
            mat_in, /*with_diaginv=*/false, nv, nv, rownnz.data(),
            rowadr.data(), colind.data(), nullptr);
        EXPECT_EQ(c_noinv, bad);
      }
    }
  }

  // 2. Non-contiguous rowadr for diagonal-only rows (must break out cleanly)
  {
    constexpr int nv = 6;
    const int rownnz[nv] = {1, 1, 1, 1, 1, 1};
    const int rowadr[nv] = {10, 8, 6, 4, 2, 0};
    const int colind[11] = {5, 0, 4, 0, 3, 0, 2, 0, 1, 0, 0};
    const mjtNum mat_in[11] = {2, 0, 3, 0, -1, 0, 5, 0, 6, 0, 7};

    int c_got = ExpectFactorIMatchesReference(
        mat_in, /*with_diaginv=*/true, nv, nv, rownnz, rowadr, colind, nullptr);
    EXPECT_EQ(c_got, 3);
  }

  // 3. Singular clamping inside a fused chain pair (diag >= 5):
  //    coincident hinges at dofs 6 and 7 on top of a freejoint (dofs 0..5)
  //    make dof 6's pivot vanish after eliminating dof 7 (diag=7, diag1=6);
  //    independent body at dof 8 (diag=0) lets us test pre-existing clamping.
  static constexpr char kSingularChainXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body>
        <freejoint/>
        <geom size="0.2" mass="1"/>
        <body pos="0 0 -0.2">
          <joint axis="0 0 1"/>
          <joint axis="0 0 1"/>
          <geom size="0.1" mass="0.5"/>
        </body>
      </body>
      <body pos="2 0 0">
        <joint axis="1 0 0"/>
        <geom size="0.1" mass="0.5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  mock_warning_handler.ExpectWarnings(
      "Inertia matrix is too close to singular");
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(kSingularChainXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_EQ(model->nv, 9);
  ASSERT_EQ(model->M_rownnz[8], 1);  // independent dof 8
  ASSERT_EQ(model->M_rownnz[7], 8);  // diag = 7 -> fuses with dof 6 (diag1 = 6)

  // Case A: dof 7 positive, dof 6 vanishes after elimination -> clamped == 6
  // Case B: earlier dof 8 already clamped -> must keep clamped == 8
  // Case C: dof 7 itself clamped -> must keep clamped == 7
  for (int mode = 0; mode < 3; mode++) {
    vector<mjtNum> mat_in(data->M, data->M + model->nC);
    if (mode == 1) {
      mat_in[model->M_rowadr[8] + model->M_rownnz[8] - 1] = mjtNum(-1);
    } else if (mode == 2) {
      mat_in[model->M_rowadr[7] + model->M_rownnz[7] - 1] = mjtNum(-1);
    }
    int expected = mode == 0 ? 6 : (mode == 1 ? 8 : 7);
    for (bool with_diaginv : {true, false}) {
      int c_got = ExpectFactorIMatchesReference(
          mat_in, with_diaginv, model->nv, model->nv, model->M_rownnz,
          model->M_rowadr, model->M_colind, nullptr);
      EXPECT_EQ(c_got, expected) << "mode=" << mode;
    }
  }
}

TEST_F(CoreSmoothTest, KinematicsQuatsMatchMats) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom name="w_geom" type="box" size=".1 .1 .1" pos="1 2 3"
        euler="15 -25 35"/>
      <site name="w_site" pos="-1 0.5 2" euler="10 20 30"/>
      <body name="static_b" pos="0.5 -0.5 0" euler="30 10 -20">
        <geom name="static_g" size=".1" euler="5 15 25"/>
        <site name="static_s" pos="0.1 0 0" euler="-15 25 10"/>
      </body>
      <body name="b_none" pos="0 0 2" euler="12 -18 24">
        <freejoint/>
        <inertial pos="0.05 -0.03 0.02" euler="22 -14 31" mass="1.2"
          diaginertia="0.02 0.03 0.04"/>
        <geom name="g_none" type="box" size=".1 .2 .15" pos="0.1 -0.2 0.3"
          euler="33 -19 41"/>
        <geom name="g_body" type="sphere" size=".1"/>
        <geom name="g_bodyrot" type="sphere" size=".1" pos="0.2 0.1 -0.1"/>
        <geom name="g_inertia" type="box" size=".05 .05 .05"
          pos="0.05 -0.03 0.02" euler="22 -14 31"/>
        <geom name="g_inertiarot" type="box" size=".05 .05 .05"
          pos="0.3 0.2 0.1" euler="22 -14 31"/>
        <site name="s_none" pos="-0.1 0.2 -0.3" euler="-27 13 49"/>
        <site name="s_body"/>
        <site name="s_bodyrot" pos="0.15 -0.05 0.2"/>
        <site name="s_inertia" pos="0.05 -0.03 0.02" euler="22 -14 31"/>
        <site name="s_inertiarot" pos="-0.2 0.1 0.05" euler="22 -14 31"/>
        <body name="b_child" pos="0.2 0.1 -0.3" euler="-11 27 -16">
          <joint type="hinge" axis="1 1 0"/>
          <geom name="g_child" type="capsule" size=".04 .1" euler="40 -20 10"/>
          <site name="s_child" pos="0 0 -0.1" euler="18 36 -24"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  data->qvel[0] = 0.4;
  data->qvel[3] = 1.1;
  data->qvel[5] = -0.8;
  data->qvel[6] = 1.5;
  for (int step = 0; step < 25; ++step) {
    mj_step(model.get(), data.get());
  }

  mjtNum mat[9];
  for (int i = 0; i < model->nbody; ++i) {
    mju_quat2Mat(mat, data->xiquat + 4 * i);
    for (int k = 0; k < 9; ++k) {
      EXPECT_MJTNUM_EQ(mat[k], data->ximat[9 * i + k]) << "body " << i;
    }
  }
  for (int g = 0; g < model->ngeom; ++g) {
    mju_quat2Mat(mat, data->geom_xquat + 4 * g);
    for (int k = 0; k < 9; ++k) {
      EXPECT_MJTNUM_EQ(mat[k], data->geom_xmat[9 * g + k]) << "geom " << g;
    }
  }
  for (int s = 0; s < model->nsite; ++s) {
    mju_quat2Mat(mat, data->site_xquat + 4 * s);
    for (int k = 0; k < 9; ++k) {
      EXPECT_MJTNUM_EQ(mat[k], data->site_xmat[9 * s + k]) << "site " << s;
    }
  }
}

TEST_F(CoreSmoothTest, SliderCrankAfterOrientationActuatorUsesOwnCranklength) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="ref"/>
      <site name="slider"/>
      <body>
        <freejoint/>
        <geom size="0.1"/>
        <site name="ee"/>
      </body>
      <body>
        <joint name="j" type="slide" axis="0 0 1"/>
        <geom size="0.1"/>
        <site name="crank"/>
      </body>
    </worldbody>
    <actuator>
      <orientation name="orient" site="ee" refsite="ref" kp="1" dampratio="1"/>
      <general name="sc" cranksite="crank" slidersite="slider" cranklength="0.5"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  int sc = mj_name2id(model.get(), mjOBJ_ACTUATOR, "sc");
  ASSERT_EQ(sc, 1);
  ASSERT_EQ(model->actuator_outadr[sc], 3);
  EXPECT_MJTNUM_EQ(model->actuator_cranklength[sc], 0.5);

  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // With crank and slider coincident (vec = 0, av = 0), slider-crank length is
  // -rod = -0.5.
  EXPECT_MJTNUM_EQ(data->actuator_length[model->actuator_outadr[sc]], -0.5);
}

TEST_F(CoreSmoothTest, DynamicBVHRefitMatchesLeafBounds) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="v0" pos="0 0 0.2">
        <freejoint/>
        <geom size="0.01"/>
      </body>
      <body name="v1" pos="0.1 0 0.2">
        <freejoint/>
        <geom size="0.01"/>
      </body>
      <flexcomp name="cloth" type="grid" dim="2" count="5 5 1"
                spacing="0.05 0.05 0.05" pos="0 0 0.5" radius="0.004" mass="1">
        <edge equality="true"/>
        <contact selfcollide="bvh"/>
      </flexcomp>
    </worldbody>
    <deformable>
      <flex name="single" dim="1" radius="0.005" body="v0 v1" element="0 1">
        <edge stiffness="5" damping="0.1"/>
      </flex>
    </deformable>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();

  // Deform joints and run kinematics + flex BVH refit
  for (int i = 0; i < m->nv; ++i) {
    d->qvel[i] = 0.25 * std::sin(0.7 * i + 0.3);
  }
  mj_integratePos(m, d->qpos, d->qvel, 0.05);
  mj_kinematics(m, d);
  mj_flex(m, d);

  ASSERT_EQ(m->nflex, 2);
  int single_id = mj_name2id(m, mjOBJ_FLEX, "single");
  int cloth_id = mj_name2id(m, mjOBJ_FLEX, "cloth");
  EXPECT_EQ(m->flex_bvhnum[single_id], 1);
  EXPECT_GT(m->flex_bvhnum[cloth_id], 1);

  for (int f = 0; f < m->nflex; ++f) {
    int bvhadr = m->flex_bvhadr[f];
    int bvhnum = m->flex_bvhnum[f];
    ASSERT_GE(bvhadr, 0);
    const mjtNum* bvh = d->bvh_aabb_dyn + 6 * (bvhadr - m->nbvhstatic);

    // Compute exact leaf subtree [lo, hi] bounds for every node
    const mjtNum* elem_aabb = d->flexelem_aabb + 6 * m->flex_elemadr[f];
    std::vector<mjtNum> lo(3 * bvhnum), hi(3 * bvhnum);
    for (int i = bvhnum - 1; i >= 0; --i) {
      int nid = m->bvh_nodeid[bvhadr + i];
      if (nid >= 0) {
        for (int k = 0; k < 6; ++k) {
          EXPECT_MJTNUM_EQ(bvh[6 * i + k], elem_aabb[6 * nid + k]);
        }
        for (int k = 0; k < 3; ++k) {
          lo[3 * i + k] = bvh[6 * i + k] - bvh[6 * i + 3 + k];
          hi[3 * i + k] = bvh[6 * i + k] + bvh[6 * i + 3 + k];
        }
      } else {
        int c1 = m->bvh_child[2 * (bvhadr + i)];
        int c2 = m->bvh_child[2 * (bvhadr + i) + 1];
        ASSERT_GT(c1, i);
        ASSERT_GT(c2, i);
        for (int k = 0; k < 3; ++k) {
          lo[3 * i + k] = std::min(lo[3 * c1 + k], lo[3 * c2 + k]);
          hi[3 * i + k] = std::max(hi[3 * c1 + k], hi[3 * c2 + k]);
          EXPECT_MJTNUM_EQ(bvh[6 * i + k],
                           0.5 * (hi[3 * i + k] + lo[3 * i + k]));
          EXPECT_MJTNUM_EQ(bvh[6 * i + 3 + k],
                           0.5 * (hi[3 * i + k] - lo[3 * i + k]));
        }
      }
    }
  }
}

// a wound spool whose anchor site body was mutated away from the drum body with
// zero anchor-to-entry length must not read dir[-2] out of bounds
TEST_F(CoreSmoothTest, SpoolAnchorBodyMismatchNoOOB) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".1 .2"/>
        <site name="anchor" pos=".1 0 0"/>
      </body>
      <geom name="idler" type="cylinder" size=".05 .2" pos=".35 -.15 0"/>
      <site name="side" pos=".35 -.25 0"/>
      <site name="end" pos=".6 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="single">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="end"/>
      </spatial>
      <spatial name="chained">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler" sidesite="side"/>
        <site site="end"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data_ref = MakeData(model);
  mj_forward(model.get(), data_ref.get());

  int anchor = mj_name2id(model.get(), mjOBJ_SITE, "anchor");
  ASSERT_GE(anchor, 0);
  ASSERT_NE(model->site_bodyid[anchor], 0);
  model->site_bodyid[anchor] = 0;

  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  for (int i = 0; i < model->ntendon; ++i) {
    EXPECT_MJTNUM_EQ(data->ten_length[i], data_ref->ten_length[i]);
    EXPECT_MJTNUM_EQ(data->ten_J[i], data_ref->ten_J[i]);
  }
}

// Verify bit-exact flexelem_aabb and dynamic BVH updates across dim=1,2,3
// (including boundary lastvert loads, size-3 subtrees, and activelayers
// subsets).
TEST_F(CoreSmoothTest, FlexDynamicBVHBitExact) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="rod" type="grid" dim="1" count="9 1 1"
                spacing="0.05 0.05 0.05" pos="-1 0 0.5" radius="0.004" mass="1">
        <edge equality="true"/>
        <contact selfcollide="bvh"/>
      </flexcomp>
      <flexcomp name="cloth" type="grid" dim="2" count="9 9 1"
                spacing="0.04 0.04 0.04" pos="0 0 0.5" radius="0.004" mass="1">
        <edge equality="true"/>
        <contact selfcollide="bvh"/>
      </flexcomp>
      <flexcomp name="tet_sub" type="grid" dim="3" count="4 4 4"
                spacing="0.04 0.04 0.04" pos="1 0 0.5" radius="0.004" mass="1"
                dof="trilinear" cellcount="2 2 2">
        <elasticity young="1e4" poisson="0.2"/>
        <contact selfcollide="bvh" activelayers="1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();

  for (int i = 0; i < m->nv; ++i) {
    d->qvel[i] = 0.2 * std::sin(0.5 * i + 0.1);
  }
  mj_integratePos(m, d->qpos, d->qvel, 0.05);
  mj_kinematics(m, d);
  mj_flex(m, d);

  auto check_bvh_exact = [&](int f) {
    int bvhadr = m->flex_bvhadr[f];
    int bvhnum = m->flex_bvhnum[f];
    ASSERT_GE(bvhadr, 0);
    ASSERT_GT(bvhnum, 0);
    const mjtNum* bvh = d->bvh_aabb_dyn + 6 * (bvhadr - m->nbvhstatic);
    const mjtNum* elem_aabb = d->flexelem_aabb + 6 * m->flex_elemadr[f];
    std::vector<mjtNum> lo(3 * bvhnum), hi(3 * bvhnum);
    for (int i = bvhnum - 1; i >= 0; --i) {
      int nid = m->bvh_nodeid[bvhadr + i];
      if (nid >= 0) {
        for (int k = 0; k < 6; ++k) {
          EXPECT_MJTNUM_EQ(bvh[6 * i + k], elem_aabb[6 * nid + k]);
        }
        for (int k = 0; k < 3; ++k) {
          lo[3 * i + k] = bvh[6 * i + k] - bvh[6 * i + 3 + k];
          hi[3 * i + k] = bvh[6 * i + k] + bvh[6 * i + 3 + k];
        }
      } else {
        int c0 = m->bvh_child[2 * (bvhadr + i)];
        int c1 = m->bvh_child[2 * (bvhadr + i) + 1];
        ASSERT_GT(c0, i);
        ASSERT_GT(c1, i);
        for (int k = 0; k < 3; ++k) {
          lo[3 * i + k] = std::min(lo[3 * c0 + k], lo[3 * c1 + k]);
          hi[3 * i + k] = std::max(hi[3 * c0 + k], hi[3 * c1 + k]);
          EXPECT_MJTNUM_EQ(bvh[6 * i + k],
                           (mjtNum)0.5 * (hi[3 * i + k] + lo[3 * i + k]));
          EXPECT_MJTNUM_EQ(bvh[6 * i + 3 + k],
                           (mjtNum)0.5 * (hi[3 * i + k] - lo[3 * i + k]));
        }
      }
    }
  };

  // Verify flexelem_aabb and MakeBVH trees for dim=1, dim=2, and dim=3 subset.
  ASSERT_EQ(m->nflex, 3);
  for (int f = 0; f < m->nflex; ++f) {
    int dim = m->flex_dim[f];
    int elemnum = m->flex_elemnum[f];
    const int* edata = m->flex_elem + m->flex_elemdataadr[f];
    const mjtNum* vert = d->flexvert_xpos + 3 * m->flex_vertadr[f];
    const mjtNum* eaabb = d->flexelem_aabb + 6 * m->flex_elemadr[f];
    mjtNum pad = m->flex_radius[f];
    for (int e = 0; e < elemnum; ++e) {
      for (int k = 0; k < 3; ++k) {
        mjtNum vlo = vert[3 * edata[e * (dim + 1)] + k];
        mjtNum vhi = vlo;
        for (int j = 1; j <= dim; ++j) {
          mjtNum v = vert[3 * edata[e * (dim + 1) + j] + k];
          vlo = std::min(vlo, v);
          vhi = std::max(vhi, v);
        }
        EXPECT_MJTNUM_EQ(eaabb[6 * e + k], (mjtNum)0.5 * (vhi + vlo));
        EXPECT_MJTNUM_EQ(eaabb[6 * e + 3 + k], (mjtNum)0.5 * (vhi - vlo) + pad);
      }
    }
    check_bvh_exact(f);
  }
}

// mj_rnePostConstraint (addTendon) avoids cancellation on downstream segments
// under tensionref="last" when upstream tension is many orders larger.
TEST_F(CoreSmoothTest, CapstanCfrcExtNoCancellation) {
  constexpr bool kSingle = sizeof(mjtNum) == 4;
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint type="slide" axis="-1 0 0"/>
        <geom size="0.02" mass="1"/>
        <site name="s0"/>
      </body>
      <site name="p0" pos="0.2 0 0"/>
      <site name="p1" pos="0.2 0.2 0"/>
      <body pos="0.4 0.2 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="1"/>
        <site name="s1"/>
        <site name="fb"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="1000" springlength="0.5" tensionref="last">
        <site site="s0"/>
        <site site="p0" capstan="1"/>
        <site site="p1" capstan="1"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    <sensor>
      <force site="fb"/>
    </sensor>
  </mujoco>)";
  char err[1024] = "";
  MjModelPtr model = LoadModelFromString(kXml, err, sizeof(err));
  ASSERT_THAT(model, NotNull()) << err;
  mjModel* m = model.get();
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();
  const mjtNum tol = MjTol(1e-11, 1e-4);

  auto check = [&](double beta, double slen, double f_app, double expect_fx) {
    m->wrap_capstan[1] = m->wrap_capstan[2] =
        static_cast<mjtNum>(beta / (0.5 * mjPI));
    m->tendon_lengthspring[0] = m->tendon_lengthspring[1] =
        static_cast<mjtNum>(slen);
    d->qfrc_applied[0] = static_cast<mjtNum>(f_app);
    mj_forward(m, d);
    mj_rnePostConstraint(m, d);
    mj_sensorAcc(m, d);
    EXPECT_NEAR(d->cfrc_ext[6 * 2 + 3], expect_fx, tol);
    EXPECT_NEAR(d->sensordata[0], 0.0, tol);
  };
  check(kSingle ? 9.0 : 20.0, 0.5, kSingle ? 1e12 : 1e25, -100.0);
  check(kSingle ? 5.5 : 15.5, 0.6 - 100.123 / 1000.0, kSingle ? 1e8 : 1e18,
        -100.123);
}

}  // namespace
}  // namespace mujoco
