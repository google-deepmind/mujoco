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

// Tests for engine/engine_sensor.c.

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_support.h"
#include "src/engine/engine_util_blas.h"
#include "src/engine/engine_util_spatial.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::string;
using ::std::vector;

using ::testing::Each;
using ::testing::ElementsAre;
using ::testing::ElementsAreArray;
using ::testing::Eq;
using ::testing::HasSubstr;
using ::testing::IsNull;
using ::testing::Not;
using ::testing::NotNull;
using ::testing::Pointwise;
using ::testing::SizeIs;
using ::testing::StrEq;
using ::testing::WhenSorted;

const mjtNum tol = 1e-14;  // nearness tolerance for floating point numbers

// returns as a vector the measured values from sensor with index `id`
static vector<mjtNum> GetSensor(const mjModel* model, const mjData* data,
                                int id) {
  return vector<mjtNum>(
      data->sensordata + model->sensor_adr[id],
      data->sensordata + model->sensor_adr[id] + model->sensor_dim[id]);
}

// returns as a vector the measured values from sensor with name `name
static vector<mjtNum> GetSensor(const mjModel* model, const mjData* data,
                                const char* name) {
  int id = mj_name2id(model, mjOBJ_SENSOR, name);
  return vector<mjtNum>(
      data->sensordata + model->sensor_adr[id],
      data->sensordata + model->sensor_adr[id] + model->sensor_dim[id]);
}

using SensorTest = MujocoTest;

// --------------------- test sensor disable flag ------------------------------

TEST_F(SensorTest, DisableSensors) {
  constexpr char xml[] = R"(
  <mujoco>
    <sensor>
      <clock/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // call mj_forward, expect clock to report 0
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->sensordata[0], 0.0);

  // call mj_step, mj_step1, expect clock to be incremented by timestep
  mj_step(model.get(), data.get());
  mj_step1(model.get(), data.get());
  EXPECT_EQ(data->sensordata[0], model->opt.timestep);

  // disable sensors, call mj_step, mj_step1, expect clock to not increment
  model->opt.disableflags |= mjDSBL_SENSOR;
  mj_step(model.get(), data.get());
  mj_step1(model.get(), data.get());
  EXPECT_EQ(data->time, 2 * model->opt.timestep);
  EXPECT_EQ(data->sensordata[0], model->opt.timestep);

  // re-enable sensors, call mj_step, mj_step1, expect clock to match time
  model->opt.disableflags = 0;
  mj_step(model.get(), data.get());
  mj_step1(model.get(), data.get());
  EXPECT_EQ(data->time, data->sensordata[0]);
}

// --------------------- test relative frame sensors  --------------------------

using RelativeFrameSensorTest = MujocoTest;

// hand-picked positions and orientations for simple expected values
TEST_F(RelativeFrameSensorTest, ReferencePosMat) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="reference" pos="3 -4 0" xyaxes="4 3 0 -3 4 0"/>
      <site name="object" pos="4 3 0" xyaxes="3 -4 0 4 3 0"/>
    </worldbody>
    <sensor>
      <framepos objtype="site" objname="object"
                reftype="xbody" refname="reference"/>
      <framexaxis objtype="site" objname="object"
                  reftype="xbody" refname="reference"/>
      <frameyaxis objtype="site" objname="object"
                  reftype="xbody" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // compare actual and expected values
  vector pos = GetSensor(model.get(), data.get(), 0);
  EXPECT_THAT(pos, Pointwise(MjNear(tol, 1e-6), {5, 5, 0}));

  vector xaxis = GetSensor(model.get(), data.get(), 1);
  EXPECT_THAT(xaxis, Pointwise(MjNear(tol, 1e-6), {0, -1, 0}));

  vector yaxis = GetSensor(model.get(), data.get(), 2);
  EXPECT_THAT(yaxis, Pointwise(MjNear(tol, 1e-6), {1, 0, 0}));
}

// orientations given by quaternion and by orientation matrix are identical
TEST_F(RelativeFrameSensorTest, ReferenceQuatMat) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="reference" euler="10 20 30"/>
      <site name="object" euler="20 40 60"/>
    </worldbody>
    <sensor>
      <framexaxis objtype="site" objname="object"
                  reftype="site" refname="reference"/>
      <frameyaxis objtype="site" objname="object"
                  reftype="site" refname="reference"/>
      <framezaxis objtype="site" objname="object"
                  reftype="site" refname="reference"/>
      <framequat objtype="site" objname="object"
                  reftype="site" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  // call mj_forward and convert orientation matrix to quaternion
  mj_forward(model.get(), data.get());
  mjtNum mat[9], converted_quat[4];
  mju_transpose(mat, data->sensordata, 3, 3);
  mju_mat2Quat(converted_quat, mat);

  // compare quaternion sensor and quat derived from orientation matrix
  vector quat = GetSensor(model.get(), data.get(), 3);
  EXPECT_THAT(quat, Pointwise(MjNear(tol, 1e-6), converted_quat));
}

// compare global frame and initially co-located relative frame on same body
TEST_F(RelativeFrameSensorTest, ReferencePosMatQuat) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <freejoint/>
        <site name="reference"/>
        <geom name="object" euler="20 40 60" pos="1 2 3" size="1"/>
      </body>
    </worldbody>
    <sensor>
      <framepos objtype="geom" objname="object"/>
      <framexaxis objtype="geom" objname="object"/>
      <frameyaxis objtype="geom" objname="object"/>
      <framezaxis objtype="geom" objname="object"/>
      <framequat objtype="geom" objname="object"/>
      <framepos objtype="geom" objname="object"
                reftype="site" refname="reference"/>
      <framexaxis objtype="geom" objname="object"
                  reftype="site" refname="reference"/>
      <frameyaxis objtype="geom" objname="object"
                  reftype="site" refname="reference"/>
      <framezaxis objtype="geom" objname="object"
                  reftype="site" refname="reference"/>
      <framequat objtype="geom" objname="object"
                  reftype="site" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  constexpr int nsensordata = 32;
  ASSERT_EQ(model->nsensordata, nsensordata);
  MjDataPtr data = MakeData(model);

  // call mj_forward, save global sensors (colocated with reference frame)
  mj_forward(model.get(), data.get());
  vector expected_values(data->sensordata, data->sensordata + nsensordata / 2);

  // set qpos to arbitrary values, call mj_forward
  for (int i = 0; i < 7; i++) {
    data->qpos[i] = i + 1;
  }
  mj_forward(model.get(), data.get());

  // get values from relative sensors after moving the object
  vector actual_values(data->sensordata + nsensordata / 2,
                       data->sensordata + nsensordata);

  // object and reference have moved together, we expect values to not change
  EXPECT_THAT(actual_values, Pointwise(MjNear(tol, 1e-6), expected_values));
}

// hand-picked velocities and orientations for simple expected values
TEST_F(RelativeFrameSensorTest, FrameVelLinearFixed) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body xyaxes="1 -1 0 1 1 0">
        <joint type="slide" axis="1 0 0"/>
        <geom name="reference" size="1"/>
      </body>
      <body>
        <joint type="slide" axis="1 0 0"/>
        <geom name="object" size="1"/>
      </body>
    </worldbody>
    <sensor>
      <framelinvel objtype="geom" objname="object"
                   reftype="geom" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  data->qvel[0] = mju_sqrt(2);
  data->qvel[1] = 1;
  mj_forward(model.get(), data.get());

  // compare to expected values
  vector linvel = GetSensor(model.get(), data.get(), 0);
  const mjtNum expected_linvel[3] = {-mju_sqrt(0.5), mju_sqrt(0.5), 0};
  EXPECT_THAT(linvel, Pointwise(MjNear(tol, 1e-6), expected_linvel));
}

// object and reference in the same body, expect angular velocities to be zero
TEST_F(RelativeFrameSensorTest, FrameVelAngFixed) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint type="hinge" axis="1 2 3"/>
        <geom name="reference" size="1" pos="1 2 3"/>
        <geom name="object" size="1" pos="-3 -2 -1"/>
      </body>
    </worldbody>
    <sensor>
      <frameangvel objtype="geom" objname="object"
                   reftype="geom" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  // set joint velocities and call forward dynamics
  data->qvel[0] = 1;
  mj_forward(model.get(), data.get());

  // obj and ref rotate together, relative angular velocities should be zero
  vector angvel = GetSensor(model.get(), data.get(), 0);
  EXPECT_THAT(angvel, Pointwise(MjNear(tol, 1e-6), {0, 0, 0}));
}

// object and reference rotate on the same global axis
TEST_F(RelativeFrameSensorTest, FrameVelAngOpposing) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body xyaxes="0 -1 0 1 0 0">
        <joint type="hinge" axis="0 1 0"/>
        <geom name="reference" size="1"/>
      </body>
      <body>
        <joint type="hinge" axis="1 0 0"/>
        <geom name="object" size="1" pos="-3 -2 -1"/>
      </body>
    </worldbody>
    <sensor>
      <frameangvel objtype="geom" objname="object"
                   reftype="geom" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  // set joint velocities and call forward dynamics
  data->qvel[0] = -1;
  data->qvel[1] = 1;
  mj_forward(model.get(), data.get());

  // obj and ref rotate on same axis, we can just difference the velocities
  vector angvel = GetSensor(model.get(), data.get(), 0);
  const mjtNum expected_angvel[3] = {0, data->qvel[1] - data->qvel[0], 0};
  EXPECT_THAT(angvel, Pointwise(MjNear(tol, 1e-6), expected_angvel));
}

// two arbitrary frames, compare velocity sensors and fin-diffed positions
TEST_F(RelativeFrameSensorTest, FrameVelGeneral) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="1 2 3" euler="10 20 30">
        <joint type="hinge" axis="2 3 4"/>
        <geom name="reference" size="1" pos="0 1 2"/>
      </body>
      <body pos="-3 -2 -1" euler="20 40 60">
        <joint type="hinge" axis="2 3 4"/>
        <geom name="object" size="1" pos="1 2 3"/>
      </body>
    </worldbody>
    <sensor>
      <framepos objtype="geom" objname="object"
                reftype="geom" refname="reference"/>
      <framequat objtype="geom" objname="object"
                 reftype="geom" refname="reference"/>
      <framelinvel objtype="geom" objname="object"
                   reftype="geom" refname="reference"/>
      <frameangvel objtype="geom" objname="object"
                   reftype="geom" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mjtNum dt = MjTol(1e-6, 1e-3);  // timestep used for finite differencing

  // set (arbitrary) joint velocities and call forward dynamics
  data->qvel[0] = 1;
  data->qvel[1] = -1;
  mj_forward(model.get(), data.get());

  // save measured linear and angular velocities as vectors
  vector linvel = GetSensor(model.get(), data.get(), 2);
  vector angvel = GetSensor(model.get(), data.get(), 3);

  // save current position, quaternion as arrays
  mjtNum pos0[3], quat0[4];
  mju_copy3(pos0, data->sensordata);
  mju_copy4(quat0, data->sensordata + 3);

  // explicit Euler integration with small dt
  mju_addToScl(data->qpos, data->qvel, dt, 2);

  // call mj_forward again, save new position and quaternion
  mj_forward(model.get(), data.get());
  mjtNum pos1[3], quat1[4];
  mju_copy3(pos1, data->sensordata);
  mju_copy4(quat1, data->sensordata + 3);

  // compute expected linear velocities using finite differencing
  mjtNum linvel_findiff[3];
  mju_sub3(linvel_findiff, pos1, pos0);
  mju_scl3(linvel_findiff, linvel_findiff, 1 / dt);

  // compute expected angular velocities using finite differencing
  mjtNum dquat[4], angvel_findiff[3];
  mju_negQuat(quat0, quat0);
  mju_mulQuat(dquat, quat1, quat0);
  mju_quat2Vel(angvel_findiff, dquat, dt);

  // compare analytic and finite-differenced relative velocities
  EXPECT_THAT(linvel, Pointwise(MjNear(10 * dt, 1.5e-2), linvel_findiff));
  EXPECT_THAT(angvel, Pointwise(MjNear(10 * dt, 2e-3), angvel_findiff));
}

// ------------------------- general sensor tests  -----------------------------
using SensorTest = MujocoTest;

TEST_F(SensorTest, EnableEnergy) {
  constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 -5">
     <flag energy="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 2">
        <geom size="1" mass="3"/>
        <freejoint/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  EXPECT_NEAR(data->energy[0], 2 * 3 * 5, MjTol(1e-12, 1e-5));

  model->opt.enableflags &= ~mjENBL_ENERGY;
  mj_forward(model.get(), data.get());
  EXPECT_NEAR(data->energy[0], 0, MjTol(1e-12, 1e-5));
}

TEST_F(SensorTest, PotentialEnergy) {
  constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 -5"/>
    <worldbody>
      <body pos="0 0 2">
        <geom size="1" mass="3"/>
        <freejoint/>
      </body>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 2 * 3 * 5, MjTol(1e-12, 1e-5));

  data->qpos[2] = 7;
  mj_forward(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 7 * 3 * 5, MjTol(1e-12, 1e-5));
}

TEST_F(SensorTest, PotentialEnergyFreeJointSpring) {
  constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body>
        <geom size="1" mass="3"/>
        <joint type="free" stiffness="2"/>
      </body>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  data->qpos[0] = 1;
  data->qpos[1] = 2;
  data->qpos[2] = 3;
  mj_forward(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 0.5 * 2 * 14, MjTol(1e-12, 1e-5));
}

// normalized copy of joint quaternion is used for ball/free spring energy, so
// scaled and degenerate zero quaternions match mj_passive (zero -> identity)
TEST_F(SensorTest, PotentialEnergyBallAndFreeUnnormalizedQuat) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 0">
        <joint name="ball" type="ball" stiffness="3"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body pos="1 0 0">
        <joint name="free" type="free" stiffness="2"/>
        <geom size="0.1" mass="1"/>
      </body>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  // set non-identity quaternion spring references: 0.6 rad about z (ball),
  // 0.8 rad about y (free)
  m->qpos_spring[0] = mju_cos(static_cast<mjtNum>(0.3));
  m->qpos_spring[1] = 0;
  m->qpos_spring[2] = 0;
  m->qpos_spring[3] = mju_sin(static_cast<mjtNum>(0.3));

  int fp = m->jnt_qposadr[mj_name2id(m.get(), mjOBJ_JOINT, "free")];
  m->qpos_spring[fp + 3] = mju_cos(static_cast<mjtNum>(0.4));
  m->qpos_spring[fp + 4] = 0;
  m->qpos_spring[fp + 5] = mju_sin(static_cast<mjtNum>(0.4));
  m->qpos_spring[fp + 6] = 0;

  MjDataPtr d = MakeData(m);
  mjtNum qball[4] = {static_cast<mjtNum>(0.9), static_cast<mjtNum>(0.3),
                     static_cast<mjtNum>(-0.2), static_cast<mjtNum>(0.25)};
  mju_normalize4(qball);

  // unit vs scaled quaternions match
  mju_copy4(d->qpos, qball);
  d->qpos[fp + 0] = static_cast<mjtNum>(0.5);
  mju_copy4(d->qpos + fp + 3, qball);
  mj_forward(m.get(), d.get());
  mjtNum unit_energy = d->energy[0];
  EXPECT_GT(unit_energy, 0);

  for (mjtNum scale : {static_cast<mjtNum>(2.0), static_cast<mjtNum>(0.5)}) {
    for (int k = 0; k < 4; k++) {
      d->qpos[k] = scale * qball[k];
      d->qpos[fp + 3 + k] = scale * qball[k];
    }
    mj_forward(m.get(), d.get());
    EXPECT_NEAR(d->energy[0], unit_energy, MjTol(1e-12, 1e-5));
  }

  // degenerate zero quaternions resolve to identity via mju_normalize4
  const mjtNum expected = static_cast<mjtNum>(
      0.5 * 3 * 0.6 * 0.6 + 0.5 * 2 * (0.5 * 0.5 + 0.8 * 0.8));
  mju_zero(d->qpos, 4);
  mju_zero(d->qpos + fp + 3, 4);
  mj_forward(m.get(), d.get());
  EXPECT_NEAR(d->energy[0], expected, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d->sensordata[0], expected, MjTol(1e-12, 1e-5));

  // match explicit identity quaternions
  d->qpos[0] = 1;
  d->qpos[fp + 3] = 1;
  mj_forward(m.get(), d.get());
  EXPECT_NEAR(d->energy[0], expected, MjTol(1e-12, 1e-5));
}

// potential energy includes edge springs of 2D and 3D flexes
TEST_F(SensorTest, FlexEdgeSpringPotentialEnergy2D3D) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <body name="a0">
        <geom size="0.05"/>
      </body>
      <body name="a1" pos="1 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.05"/>
      </body>
      <body name="a2" pos="0 1 0">
        <geom size="0.05"/>
      </body>
      <body name="t0" pos="3 0 0">
        <geom size="0.05"/>
      </body>
      <body name="t1" pos="4 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.05"/>
      </body>
      <body name="t2" pos="3 1 0">
        <geom size="0.05"/>
      </body>
      <body name="t3" pos="3 0 1">
        <geom size="0.05"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="tri" dim="2" body="a0 a1 a2" element="0 1 2">
        <edge damping="0.1"/>
      </flex>
      <flex name="tet" dim="3" body="t0 t1 t2 t3" element="0 1 2 3">
        <edge damping="0.1"/>
      </flex>
    </deformable>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->nflex, 2);
  m->flex_edgestiffness[0] = 100;
  m->flex_edgestiffness[1] = 50;
  MjDataPtr d = MakeData(m);

  d->qpos[0] = 0.2;
  d->qpos[1] = -0.3;
  mj_forward(m.get(), d.get());

  // edge springs generate passive forces on both flexes
  EXPECT_LT(d->qfrc_spring[0], -10.0);
  EXPECT_GT(d->qfrc_spring[1], 10.0);

  mjtNum expected = 0;
  for (int f = 0; f < m->nflex; f++) {
    int adr = m->flex_edgeadr[f];
    for (int e = adr; e < adr + m->flex_edgenum[f]; e++) {
      if (!m->flexedge_rigid[e]) {
        mjtNum disp = m->flexedge_length0[e] - d->flexedge_length[e];
        expected += 0.5 * m->flex_edgestiffness[f] * disp * disp;
      }
    }
  }
  EXPECT_GT(expected, 1.0);
  EXPECT_NEAR(d->energy[0], expected, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d->sensordata[0], expected, MjTol(1e-12, 1e-5));
}

// interpolated flexes are skipped in edge spring potential energy even if
// flex_edgestiffness > 0 is set at runtime
TEST_F(SensorTest, FlexEdgeSpringPotentialEnergyInterpolatedSkipped) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <flexcomp name="test" type="grid" count="2 2 2" spacing="1 1 1" dim="3" dof="trilinear">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->nflex, 1);
  ASSERT_NE(m->flex_interp[0], 0);
  m->flex_edgestiffness[0] = 100;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());

  EXPECT_EQ(d->energy[0], 0);
  EXPECT_EQ(d->sensordata[0], 0);
}

// 1D discrete elastic rod bending and twist potential energy matches the
// gradient of -qfrc_spring across DER chains, single hinges, and hinge pairs
TEST_F(SensorTest, FlexRodPotentialEnergy) {
  constexpr mjtNum kEps = sizeof(mjtNum) == 4 ? static_cast<mjtNum>(1e-3)
                                              : static_cast<mjtNum>(1e-6);

  auto check_gradient = [&](mjModel* m, mjData* d,
                            const std::vector<mjtNum>& q0, mjtNum tol_d,
                            mjtNum tol_f) {
    mju_copy(d->qpos, q0.data(), m->nq);
    mju_zero(d->qvel, m->nv);
    mj_forward(m, d);
    mjtNum e0 = d->energy[0];
    EXPECT_GT(e0, 0);
    EXPECT_MJTNUM_EQ(d->sensordata[0], e0);
    std::vector<mjtNum> qfrc(d->qfrc_spring, d->qfrc_spring + m->nv);
    mjtNum max_err = 0;
    mjtNum max_frc = 0;
    for (int i = 0; i < m->nv; i++) {
      mju_copy(d->qpos, q0.data(), m->nq);
      d->qpos[i] += kEps;
      mj_forward(m, d);
      mjtNum ep = d->energy[0];

      mju_copy(d->qpos, q0.data(), m->nq);
      d->qpos[i] -= kEps;
      mj_forward(m, d);
      mjtNum em = d->energy[0];

      mjtNum grad = (ep - em) / (2 * kEps);
      max_err = mju_max(max_err, mju_abs(grad + qfrc[i]));
      max_frc = mju_max(max_frc, mju_abs(qfrc[i]));
    }
    EXPECT_GT(max_frc, 0);
    EXPECT_NEAR(max_err / max_frc, 0, MjTol(tol_d, tol_f));
  };

  // open DER rod chain: box section (anisotropic bending + twist DOFs) + edge
  // springs, plus a stepped plastic state so reference twist holonomy is active
  static constexpr char kChainXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" timestep="0.001">
      <flag contact="disable" energy="enable"/>
    </option>
    <worldbody>
      <flexcomp name="rod" type="grid" count="5 1 1" spacing="0.1 0.1 0.1"
                dim="1" radius="0.005" mass="0.05">
        <elasticity young="1e6" section="box" sectionsize="0.015 0.005"/>
        <edge stiffness="1000"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kChainXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_GE(m->flex_bendingadr[0], 0);
  ASSERT_GT(m->nplastic, 0);
  MjDataPtr d = MakeData(m);

  // straight reference pose has zero energy
  mj_forward(m.get(), d.get());
  EXPECT_NEAR(d->energy[0], 0, MjTol(1e-12, 1e-5));

  // bend and twist the rod, advance one step to anchor the time-parallel frame
  const mjtNum off[5][3] = {
      {0, 0, 0},
      {0, static_cast<mjtNum>(0.012), static_cast<mjtNum>(0.003)},
      {0, static_cast<mjtNum>(0.018), static_cast<mjtNum>(0.008)},
      {0, static_cast<mjtNum>(0.009), static_cast<mjtNum>(-0.005)},
      {0, 0, 0}};
  for (int v = 0; v < 5; v++) {
    int j = m->body_jntadr[mj_name2id(m.get(), mjOBJ_BODY,
                                      ("rod_" + std::to_string(v)).c_str())];
    int adr = m->jnt_qposadr[j];
    for (int c = 0; c < 3; c++) {
      d->qpos[adr + c] = off[v][c];
    }
  }
  for (int j = 0; j < m->njnt; j++) {
    if (m->jnt_type[j] == mjJNT_HINGE) {
      d->qpos[m->jnt_qposadr[j]] = static_cast<mjtNum>(0.15 * (j % 4));
    }
  }
  mj_step(m.get(), d.get());
  std::vector<mjtNum> q_chain(d->qpos, d->qpos + m->nq);
  check_gradient(m.get(), d.get(), q_chain, 2e-8, 2e-2);

  // pure bending + twist (edge stiffness zero) still contributes
  m->flex_edgestiffness[0] = 0;
  check_gradient(m.get(), d.get(), q_chain, 1e-9, 1e-3);

  // gating: disabled spring -> zero energy
  m->opt.disableflags |= mjDSBL_SPRING;
  mju_copy(d->qpos, q_chain.data(), m->nq);
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->energy[0], 0);
  m->opt.disableflags &= ~mjDSBL_SPRING;

  // gating: rigid flex -> zero energy
  m->flex_rigid[0] = 1;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->energy[0], 0);

  // non-chain single hinges: two disconnected 3-vertex segments (one straight,
  // one curved) without twist DOFs
  static constexpr char kSingleXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag contact="disable" energy="enable"/>
    </option>
    <worldbody>
      <flexcomp name="seg" type="direct" dim="1" radius="0.01" mass="0.06"
                point="0 0 0  0.1 0 0  0.2 0 0
                       0 0.3 0  0.1 0.3 0  0.18 0.36 0.02"
                element="0 1  1 2  3 4  4 5">
        <elasticity young="1e6"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr m_single = LoadModelFromString(kSingleXml, error, sizeof(error));
  ASSERT_THAT(m_single.get(), NotNull()) << error;
  ASSERT_GE(m_single->flex_bendingadr[0], 0);
  ASSERT_EQ(static_cast<int>(m_single->flex_bending[0]), 2);
  MjDataPtr d_single = MakeData(m_single);
  mj_forward(m_single.get(), d_single.get());
  EXPECT_NEAR(d_single->energy[0], 0, MjTol(1e-12, 1e-5));
  std::vector<mjtNum> q_single(d_single->qpos, d_single->qpos + m_single->nq);
  for (int i = 0; i < m_single->nq; i++) {
    q_single[i] += static_cast<mjtNum>(0.01 * ((i % 3) - 1));
  }
  q_single[4] += static_cast<mjtNum>(0.02);
  q_single[14] += static_cast<mjtNum>(0.015);
  check_gradient(m_single.get(), d_single.get(), q_single, 2e-9, 2e-3);

  // closed curved loop: hinge pairs with dihedral torsion (mj_rodPair)
  static constexpr char kLoopXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag contact="disable" energy="enable"/>
    </option>
    <worldbody>
      <flexcomp name="ring" type="circle" count="6 1 1" spacing="0.15 0.15 0.15"
                dim="1" radius="0.01" mass="0.1">
        <elasticity young="1e6"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
    <sensor>
      <e_potential/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr m_loop = LoadModelFromString(kLoopXml, error, sizeof(error));
  ASSERT_THAT(m_loop.get(), NotNull()) << error;
  ASSERT_GE(m_loop->flex_bendingadr[0], 0);
  ASSERT_GE(m_loop->flex_bending[m_loop->flex_bendingadr[0] + 1 + 3], 0);
  MjDataPtr d_loop = MakeData(m_loop);
  mj_forward(m_loop.get(), d_loop.get());
  EXPECT_NEAR(d_loop->energy[0], 0, MjTol(1e-12, 1e-5));
  std::vector<mjtNum> q_loop(d_loop->qpos, d_loop->qpos + m_loop->nq);
  for (int i = 0; i < m_loop->nq; i++) {
    q_loop[i] +=
        static_cast<mjtNum>(0.012 * mju_sin(static_cast<mjtNum>(i + 1)));
  }
  check_gradient(m_loop.get(), d_loop.get(), q_loop, 2e-9, 2e-3);
}

TEST_F(SensorTest, KineticEnergy) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 2">
        <geom size="1" mass="3"/>
        <freejoint/>
      </body>
    </worldbody>
    <sensor>
      <e_kinetic/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  while (data->time < 1.5) {
    mj_step(model.get(), data.get());
  }
  mj_forward(model.get(), data.get());

  mjtNum mass = 3;
  mjtNum speed = data->time * mju_norm3(model->opt.gravity);
  EXPECT_NEAR(data->sensordata[0], 0.5 * mass * speed * speed,
              MjTol(1e-7, 1e-2));
}

// e_kinetic is current with the energy flag enabled (lazy flag cleared)
TEST_F(SensorTest, KineticEnergyFlagEnabled) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag energy="enable"/>
    </option>
    <worldbody>
      <body>
        <joint type="slide"/>
        <geom size=".1" mass="2"/>
      </body>
    </worldbody>
    <sensor>
      <e_kinetic/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  for (int i = 1; i <= 2; i++) {
    data->qvel[0] = i;
    mj_forward(model.get(), data.get());
    EXPECT_NEAR(data->sensordata[0], i * i, MjTol(1e-12, 1e-5));
  }
  for (int i = 1; i <= 2; i++) {
    data->qvel[0] = i;
    mj_inverse(model.get(), data.get());
    EXPECT_NEAR(data->sensordata[0], i * i, MjTol(1e-12, 1e-5));
  }
}

TEST_F(SensorTest, PolyStiffnessEnergy) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.0001">
      <flag energy="enable"/>
    </option>

    <worldbody>
      <body>
        <joint type="slide" stiffness="10 5 1"/>
        <geom size="1" mass="1"/>
      </body>
    </worldbody>

    <keyframe>
      <key qpos="2"/>
    </keyframe>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_resetDataKeyframe(m.get(), d.get(), 0);

  mj_forward(m.get(), d.get());
  mjtNum total_energy = d->energy[0] + d->energy[1];

  for (int i = 0; i < 100; i++) {
    mj_step(m.get(), d.get());
    EXPECT_NEAR(d->energy[0] + d->energy[1], total_energy, 0.003);
  }
}

// test clock sensor
TEST_F(SensorTest, Clock) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="1e-3"/>
    <sensor>
      <clock/>
      <clock name="clampedclock" cutoff="3e-3"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  // call step 4 times, checking that clock works as expected
  for (int i = 0; i < 5; i++) {
    mj_step(model.get(), data.get());
    mj_step1(model.get(),
             data.get());  // update values of position-based sensors
    EXPECT_EQ(data->sensordata[0], data->time);
    EXPECT_EQ(data->sensordata[1], mju_min(data->time, 3e-3));
  }

  // check names
  const char* name0 = mj_id2name(model.get(), mjOBJ_SENSOR, 0);
  EXPECT_EQ(name0, nullptr);
  const char* name1 = mj_id2name(model.get(), mjOBJ_SENSOR, 1);
  EXPECT_THAT(name1, StrEq("clampedclock"));
}

// test that integer parameters pass through
TEST_F(SensorTest, IntPrm) {
  constexpr char xml[] = R"(
  <mujoco>
    <sensor>
      <clock name="dummy"/>
    </sensor>
  </mujoco>
  )";
  ASSERT_EQ(mjNSENS, 3);

  char err[1024];
  mjSpec* spec = mj_parseXMLString(xml, 0, err, sizeof(err));
  ASSERT_THAT(spec, NotNull()) << err;

  mjModel* model = mj_compile(spec, nullptr);
  EXPECT_EQ(model->sensor_intprm[0], 0);
  EXPECT_EQ(model->sensor_intprm[1], 0);
  mj_deleteModel(model);

  mjsSensor* s = mjs_asSensor(mjs_findElement(spec, mjOBJ_SENSOR, "dummy"));
  s->intprm[0] = 3;
  s->intprm[1] = 4;
  s->intprm[2] = 5;
  model = mj_compile(spec, nullptr);
  EXPECT_EQ(model->sensor_intprm[0], 3);
  EXPECT_EQ(model->sensor_intprm[1], 4);
  EXPECT_EQ(model->sensor_intprm[2], 5);
  mj_deleteModel(model);
  mj_deleteSpec(spec);
}

// test sequential collision sensors
TEST_F(SensorTest, CollisionSequential) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="plane" type="plane" size="1 1 1"/>
      <geom name="sphere1" pos="0 0 1" size="0.2"/>
      <geom name="sphere2" pos="1 0 1" size="0.3"/>
    </worldbody>
    <sensor>
      <distance name="0"  geom1="plane"   geom2="sphere1" cutoff="1"/>
      <distance name="1"  geom1="sphere2" geom2="plane" cutoff="1"/>
      <distance name="2"  geom1="sphere1" geom2="sphere2" cutoff="1"/>
      <normal   name="3"  geom1="plane"   geom2="sphere1" cutoff="1"/>
      <normal   name="4"  geom1="sphere2" geom2="plane" cutoff="1"/>
      <normal   name="5"  geom1="sphere1" geom2="sphere2" cutoff="1"/>
      <fromto   name="6"  geom1="plane"   geom2="sphere1" cutoff="1"/>
      <fromto   name="7"  geom1="sphere2" geom2="plane" cutoff="1"/>
      <fromto   name="8"  geom1="sphere1" geom2="sphere2" cutoff="1"/>
      <!-- sequential sensors with identical signature -->
      <distance name="9"  geom1="plane"   geom2="sphere1" cutoff="1"/>
      <fromto   name="10" geom1="plane"   geom2="sphere1" cutoff="1"/>
      <normal   name="11" geom1="plane"   geom2="sphere1" cutoff="1"/>
      <normal   name="12"  geom1="sphere1" geom2="sphere2" cutoff="1"/>
      <fromto   name="13"  geom1="sphere1" geom2="sphere2" cutoff="1"/>
      <distance name="14"  geom1="sphere1" geom2="sphere2" cutoff="1"/>

    </sensor>
  </mujoco>
  )";
  MjModelPtr model_ptr = LoadModelFromString(xml);
  MjDataPtr data_ptr = MakeData(model_ptr);

  mjModel* model = model_ptr.get();
  mjData* data = data_ptr.get();
  mj_forward(model, data);

  mjtNum eps = 1e-14;
  EXPECT_NEAR(data->sensordata[0], 0.8, MjTol(eps, 1e-7));
  EXPECT_NEAR(data->sensordata[1], 0.7, MjTol(eps, 1e-7));
  EXPECT_NEAR(data->sensordata[2], 0.5, MjTol(eps, 1e-7));

  EXPECT_THAT(GetSensor(model, data, 3),
              Pointwise(MjNear(eps, 1e-7), vector<mjtNum>{0, 0, 1}));
  EXPECT_THAT(GetSensor(model, data, 4),
              Pointwise(MjNear(eps, 1e-7), vector<mjtNum>{0, 0, -1}));
  EXPECT_THAT(GetSensor(model, data, 5),
              Pointwise(MjNear(eps, 1e-7), vector<mjtNum>{1, 0, 0}));
  EXPECT_THAT(GetSensor(model, data, 6),
              Pointwise(MjNear(eps, 1e-6), vector<mjtNum>{0, 0, 0, 0, 0, .8}));
  EXPECT_THAT(GetSensor(model, data, 7),
              Pointwise(MjNear(eps, 1e-6), vector<mjtNum>{1, 0, .7, 1, 0, 0}));
  EXPECT_THAT(GetSensor(model, data, 8),
              Pointwise(MjNear(eps, 1e-6), vector<mjtNum>{.2, 0, 1, .7, 0, 1}));

  EXPECT_THAT(GetSensor(model, data, 9),
              Pointwise(MjNear(eps, 1e-7), GetSensor(model, data, 0)));
  EXPECT_THAT(GetSensor(model, data, 10),
              Pointwise(MjNear(eps, 1e-6), GetSensor(model, data, 6)));
  EXPECT_THAT(GetSensor(model, data, 11),
              Pointwise(MjNear(eps, 1e-7), GetSensor(model, data, 3)));
  EXPECT_THAT(GetSensor(model, data, 12),
              Pointwise(MjNear(eps, 1e-7), GetSensor(model, data, 5)));
  EXPECT_THAT(GetSensor(model, data, 13),
              Pointwise(MjNear(eps, 1e-6), GetSensor(model, data, 8)));
  EXPECT_THAT(GetSensor(model, data, 14),
              Pointwise(MjNear(eps, 1e-7), GetSensor(model, data, 2)));
}

TEST_F(SensorTest, BadContact) {
  string xml_template = R"(
  <mujoco>
    <worldbody>
      <geom name="sphere1" pos="0 0 1" size="0.2"/>
      <body name="body">
        <freejoint/>
        <geom name="sphere2" pos="1 0 1" size="0.3"/>
        <site name="site" pos="1 0 1" size="0.3"/>
        <body name="non_root">
          <geom name="sphere3" pos="1 0 1" size="0.3"/>
        </body>
      </body>
    </worldbody>
    <sensor>
      <contact BAD_ATTR/>
    </sensor>
  </mujoco>
  )";

  struct Case {
    string bad_attr;
    string expected_error;
  };

  Case test_cases[] = {
      {"geom1='sphere1' geom2='sphere2' data='dist force normal'",
       "must be in order: found, force, torque, dist, pos, normal, tangent, "
       "linvel, angvel"},
      {"geom1='sphere1' geom2='sphere2' num='-3'",
       "'num' must be positive in sensor"},
      {"geom1='sphere1' geom2='sphere2' site='site'",
       "at most one of 'geom1', 'body1', 'subtree1', 'site' can be specified"},
      {"geom2='sphere1' body2='body'",
       "at most one of 'geom2', 'body2', 'subtree2' can be specified"},
      {"geom1='sphere1' geom2='sphere2' reduce='netforce' data='linvel'",
       "netforce reduction is incompatible with linvel or angvel"},
  };

  for (const auto& test : test_cases) {
    string xml = xml_template;
    size_t pos = xml.find("BAD_ATTR");
    ASSERT_NE(pos, string::npos);
    xml.replace(pos, 8, test.bad_attr);

    char error[1024];
    MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(model.get(), IsNull()) << "Test case: " << test.bad_attr;
    EXPECT_THAT(error, HasSubstr(test.expected_error))
        << "Test case: " << test.bad_attr;
  }
}

TEST_F(SensorTest, Contact) {
  const string xml_path =
      GetTestDataFilePath("engine/testdata/sensor/contact.xml");
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;

  mjData* data = mj_makeData(model);

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;

    mj_resetData(model, data);
    while (data->time < 2) {
      mj_step(model, data);
    }

    vector all = GetSensor(model, data, "all");
    EXPECT_EQ(all, vector<mjtNum>{4});

    vector world = GetSensor(model, data, "world");
    EXPECT_EQ(world, vector<mjtNum>{3});

    vector b1 = GetSensor(model, data, "b1");
    EXPECT_EQ(b1, vector<mjtNum>{3});

    vector g1 = GetSensor(model, data, "g1");
    EXPECT_EQ(g1, vector<mjtNum>{3});

    vector b1g2 = GetSensor(model, data, "b1:g2");
    EXPECT_EQ(b1g2, vector<mjtNum>{1});

    vector b1world = GetSensor(model, data, "b1:world");
    EXPECT_EQ(b1world, vector<mjtNum>{2});

    vector site = GetSensor(model, data, "site");
    EXPECT_EQ(site, vector<mjtNum>{2});

    vector sitewall = GetSensor(model, data, "site:wall");
    EXPECT_EQ(sitewall, vector<mjtNum>{1});

    vector wall = GetSensor(model, data, "wall");
    EXPECT_THAT(wall, Pointwise(MjNear(1e-4, 0.02),
                                {1, 8, 0, 0, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0}));

    // normals points *away* from b2 (towards floor / b1)
    vector b2 = GetSensor(model, data, "b2");
    EXPECT_THAT(b2, Pointwise(MjNear(1e-4, 0.02),
                              {3, 0, 0, 0, 0, -1, 4, 0, 0, 1, 0, 0}));

    // normal points *towards* b2
    vector b2f = GetSensor(model, data, "b2_flipped");
    EXPECT_THAT(b2f, Pointwise(MjNear(1e-4, 0.02),
                               {3, 0, 0, 0, 0, 1, 4, 0, 0, -1, 0, 0}));

    vector b2r = GetSensor(model, data, "b2_reduced");
    EXPECT_THAT(b2r, Pointwise(MjNear(1e-4, 0.02), {4, 0, 0, -1, 0, 0}));
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(SensorTest, ContactSorted) {
  const string xml_path =
      GetTestDataFilePath("engine/testdata/sensor/contact_sorted.xml");
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;

  mjData* data = mj_makeData(model);
  while (data->time < .5) {
    mj_step(model, data);
  }

  vector unsorted = GetSensor(model, data, "unsorted");
  EXPECT_THAT(unsorted, SizeIs(4));
  EXPECT_THAT(unsorted, Not(WhenSorted(ElementsAreArray(unsorted))));

  vector sorted = GetSensor(model, data, "sorted dist");
  EXPECT_THAT(sorted, SizeIs(4));
  EXPECT_THAT(sorted, WhenSorted(ElementsAreArray(sorted)));

  vector sorted_force = GetSensor(model, data, "sorted force");
  EXPECT_THAT(sorted_force, SizeIs(12));
  vector<mjtNum> nnorms;
  for (size_t i = 0; i < sorted_force.size(); i += 3) {
    nnorms.push_back(-sorted_force[i] * sorted_force[i] +
                     -sorted_force[i + 1] * sorted_force[i + 1] +
                     -sorted_force[i + 2] * sorted_force[i + 2]);
  }
  EXPECT_THAT(nnorms, WhenSorted(ElementsAreArray(nnorms)));

  vector smallest = GetSensor(model, data, "smallest dist");
  EXPECT_THAT(smallest, SizeIs(1));
  EXPECT_EQ(smallest[0], sorted[0]);

  vector largest = GetSensor(model, data, "largest force");
  EXPECT_THAT(largest, SizeIs(3));
  EXPECT_THAT(largest,
              ElementsAre(sorted_force[0], sorted_force[1], sorted_force[2]));

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(SensorTest, ContactSubtree) {
  const string xml_path =
      GetTestDataFilePath("engine/testdata/sensor/contact_subtree.xml");
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;

  mjData* data = mj_makeData(model);

  while (data->time < 0.2) {
    mj_step(model, data);

    int all = GetSensor(model, data, "all")[0];
    int w_t1 = GetSensor(model, data, "w_t1")[0];
    int w_t2 = GetSensor(model, data, "w_t2")[0];
    int t1 = GetSensor(model, data, "t1")[0];
    int t2 = GetSensor(model, data, "t2")[0];
    int t1_t1 = GetSensor(model, data, "t1_t1")[0];
    int t2_t2 = GetSensor(model, data, "t2_t2")[0];
    int t1_t2 = GetSensor(model, data, "t1_t2")[0];
    int t2_t1 = GetSensor(model, data, "t2_t1")[0];

    // compute the number of first tree contacts in two different ways
    EXPECT_EQ(t1, w_t1 + t1_t1 + t1_t2);

    // compute the number of second tree contacts in two different ways
    EXPECT_EQ(t2, w_t2 + t2_t2 + t2_t1);

    // compute the number of all contacts in two different ways
    EXPECT_EQ(all, w_t1 + w_t2 + t1_t1 + t2_t2 + t1_t2);
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(SensorTest, ContactSubtreePartial) {
  const string xml_path =
      GetTestDataFilePath("engine/testdata/sensor/contact_subtree_partial.xml");
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;

  mjData* data = mj_makeData(model);

  while (data->time < 0.6) {
    mj_step(model, data);
  }

  EXPECT_EQ(GetSensor(model, data, "all")[0], 4);
  EXPECT_EQ(GetSensor(model, data, "world")[0], 4);
  EXPECT_EQ(GetSensor(model, data, "thigh")[0], 4);
  EXPECT_EQ(GetSensor(model, data, "shin")[0], 2);
  EXPECT_EQ(GetSensor(model, data, "foot")[0], 1);
  EXPECT_EQ(GetSensor(model, data, "foot_w")[0], 0);
  EXPECT_EQ(GetSensor(model, data, "foot_w2")[0], 1);

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(SensorTest, ContactNet) {
  const string xml_path =
      GetTestDataFilePath("engine/testdata/sensor/contact_net.xml");
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  int b1 = mj_name2id(model, mjOBJ_BODY, "b1");
  int b2 = mj_name2id(model, mjOBJ_BODY, "b2");
  int nv = model->nv;

  mjData* data = mj_makeData(model);

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;
    mj_resetData(model, data);

    // for each timestep, compare the net force computation to qfrc_constraint
    // data->ncon varies in [0, 6]
    int nconmax = 0;
    while (data->time < 0.2) {
      mj_step(model, data);
      vector<mjtNum> qfrc_expected = AsVector(data->qfrc_constraint, nv);

      // check net force, sensor returns body1 -> body2
      vector net12 = GetSensor(model, data, "net12");
      EXPECT_EQ(net12.size(), 9);
      mjtNum* force = net12.data();
      mjtNum* torque = net12.data() + 3;
      mjtNum* point = net12.data() + 6;

      // apply wrench to b2
      vector<mjtNum> qfrc(nv, 0.0);
      mj_applyFT(model, data, force, torque, point, b2, qfrc.data());

      // apply opposite wrench to b1
      mju_scl3(force, force, -1);
      mju_scl3(torque, torque, -1);
      mj_applyFT(model, data, force, torque, point, b1, qfrc.data());

      // compare
      EXPECT_THAT(qfrc, Pointwise(MjNear(1e-6, 2e-4), qfrc_expected));

      // check net force, sensor returns body2 -> body1
      vector net21 = GetSensor(model, data, "net21");
      EXPECT_EQ(net21.size(), 9);
      force = net21.data();
      torque = net21.data() + 3;
      point = net21.data() + 6;
      qfrc.assign(nv, 0.0);

      // apply wrench to b1
      mj_applyFT(model, data, force, torque, point, b1, qfrc.data());

      // apply opposite wrench to b2
      mju_scl3(force, force, -1);
      mju_scl3(torque, torque, -1);
      mj_applyFT(model, data, force, torque, point, b2, qfrc.data());

      // compare
      EXPECT_THAT(qfrc, Pointwise(MjNear(1e-6, 2e-4), qfrc_expected));

      nconmax = std::max(nconmax, data->ncon);
    }

    // at least 5 contacts happened
    EXPECT_GT(nconmax, 4);
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(SensorTest, ContactNetEmpty) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="b1" pos="0 0 1">
        <freejoint/>
        <geom type="sphere" size="0.1"/>
      </body>
      <body name="b2" pos="0 0 5">
        <freejoint/>
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <contact body1="b1" body2="b2" reduce="netforce"
               data="found force torque dist pos normal tangent"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->ncon, 0);
  EXPECT_THAT(GetSensor(model.get(), data.get(), 0),
              ElementsAre(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
}

TEST_F(SensorTest, ContactStage) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 1"/>
      <body name="b" pos="0 0 0.08">
        <freejoint/>
        <geom name="sphere" type="sphere" size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <contact name="pos_found" data="found dist pos normal tangent" reduce="mindist"/>
      <contact name="vel_lin" data="found linvel angvel"/>
      <contact name="acc_force" data="found force"/>
      <contact name="acc_torque" data="torque"/>
      <contact name="acc_force_vel" data="force linvel"/>
      <contact name="acc_maxforce" data="found dist" reduce="maxforce"/>
      <contact name="acc_netforce" data="found dist" reduce="netforce"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mju_zero(data->sensordata, model->nsensordata);

  EXPECT_EQ(model->sensor_needstage[0], mjSTAGE_POS);
  EXPECT_EQ(model->sensor_needstage[1], mjSTAGE_VEL);
  EXPECT_EQ(model->sensor_needstage[2], mjSTAGE_ACC);
  EXPECT_EQ(model->sensor_needstage[3], mjSTAGE_ACC);
  EXPECT_EQ(model->sensor_needstage[4], mjSTAGE_ACC);
  EXPECT_EQ(model->sensor_needstage[5], mjSTAGE_ACC);
  EXPECT_EQ(model->sensor_needstage[6], mjSTAGE_ACC);

  data->qvel[0] = 1.0;
  data->qvel[1] = 2.0;
  data->qvel[2] = -0.5;
  data->qvel[3] = 0.3;
  data->qvel[4] = -0.4;
  data->qvel[5] = 0.7;

  // mj_fwdPosition + mj_sensorPos should populate only the POS-stage sensor
  mj_fwdPosition(model.get(), data.get());
  mj_sensorPos(model.get(), data.get());
  EXPECT_THAT(
      GetSensor(model.get(), data.get(), "pos_found"),
      Pointwise(MjNear(1e-6, 1e-5),
                vector<mjtNum>{1, -0.02, 0, 0, -0.01, 0, 0, 1, 0, 1, 0}));
  EXPECT_THAT(GetSensor(model.get(), data.get(), "vel_lin"),
              ElementsAre(0, 0, 0, 0, 0, 0, 0));
  EXPECT_THAT(GetSensor(model.get(), data.get(), "acc_force"),
              ElementsAre(0, 0, 0, 0));

  // mj_fwdVelocity + mj_sensorVel should populate the VEL-stage sensor
  mj_fwdVelocity(model.get(), data.get());
  mj_sensorVel(model.get(), data.get());
  EXPECT_EQ(GetSensor(model.get(), data.get(), "vel_lin")[0], 1);
  EXPECT_NE(GetSensor(model.get(), data.get(), "vel_lin")[1], 0);
  EXPECT_THAT(GetSensor(model.get(), data.get(), "acc_force"),
              ElementsAre(0, 0, 0, 0));
}

TEST_F(SensorTest, ContactVelocity) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 1" condim="6"/>
      <body name="b" pos="0 0 0.08">
        <freejoint/>
        <geom name="sphere" type="sphere" size="0.1" condim="6" friction="0.8 0.1 0.05"/>
      </body>
    </worldbody>
    <sensor>
      <contact name="vel12" geom1="floor" geom2="sphere" data="linvel angvel"/>
      <contact name="vel21" geom1="sphere" geom2="floor" data="linvel angvel"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  const mjtNum qvel[6] = {1.2, -0.7, 0.4, 0.5, -1.1, 0.8};

  // with elliptic cone, efc_vel is directly the 6D contact velocity
  m->opt.cone = mjCONE_ELLIPTIC;
  mj_resetData(m.get(), d.get());
  mju_copy(d->qvel, qvel, 6);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);

  const mjContact& con = d->contact[0];
  const mjtNum* efc_vel6 = d->efc_vel + con.efc_address;

  // vel12 (unflipped) should match efc_vel in all 6 components
  vector vel12 = GetSensor(m.get(), d.get(), "vel12");
  EXPECT_THAT(vel12, Pointwise(MjNear(1e-12, 1e-5),
                               vector<mjtNum>(efc_vel6, efc_vel6 + 6)));

  // vel21 (flipped) should negate the z-component (index 2 and 5)
  vector vel21 = GetSensor(m.get(), d.get(), "vel21");
  vector<mjtNum> expected_flipped = {vel12[0], vel12[1], -vel12[2],
                                     vel12[3], vel12[4], -vel12[5]};
  EXPECT_THAT(vel21, Pointwise(MjNear(1e-12, 1e-5), expected_flipped));

  // pyramidal cone should report the exact same velocity
  m->opt.cone = mjCONE_PYRAMIDAL;
  mj_resetData(m.get(), d.get());
  mju_copy(d->qvel, qvel, 6);
  mj_forward(m.get(), d.get());
  EXPECT_THAT(GetSensor(m.get(), d.get(), "vel12"),
              Pointwise(MjNear(1e-12, 1e-5), vel12));

  // even when condim = 1 (frictionless), sensor still reports full 6D velocity
  vector vel_condim6 = GetSensor(m.get(), d.get(), "vel12");
  m->geom_condim[0] = 1;
  m->geom_condim[1] = 1;
  mj_resetData(m.get(), d.get());
  mju_copy(d->qvel, qvel, 6);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->contact[0].dim, 1);
  EXPECT_THAT(GetSensor(m.get(), d.get(), "vel12"),
              Pointwise(MjNear(1e-12, 1e-5), vel_condim6));
}

TEST_F(SensorTest, CameraProjection) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="1.1 0 1">
        <geom type="box" size=".1 .6 .375"/>
        <site name="frontorigin" pos="-.1  .6  .375"/>
        <site name="frontcorner" pos="-.1 -.6 -.375"/>
      </body>
      <body pos="-1.1 0 1">
        <geom type="box" size=".1 .6 .375"/>
        <site name="backcenter" pos="-.1 0 0"/>
      </body>
      <camera pos="0 0 1" xyaxes="0 -1 0 0 0 1" fovy="41.11209"
              resolution="1920 1200" name="fixedcamera"/>
    </worldbody>
    <sensor>
      <camprojection site="frontorigin" camera="fixedcamera"/>
      <camprojection site="frontcorner" camera="fixedcamera"/>
      <camprojection site="backcenter" camera="fixedcamera"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  // update positions and sensors
  mj_fwdPosition(model.get(), data.get());
  mj_sensorPos(model.get(), data.get());
  EXPECT_THAT(model->cam_resolution[0], 1920);
  EXPECT_THAT(model->cam_resolution[1], 1200);
  mjtNum eps = 1e-4;
  EXPECT_NEAR(data->sensordata[0], 0, eps);
  EXPECT_NEAR(data->sensordata[1], 0, eps);
  EXPECT_NEAR(data->sensordata[2], 1920, eps);
  EXPECT_NEAR(data->sensordata[3], 1200, eps);
  EXPECT_NEAR(data->sensordata[4], 960, eps);
  EXPECT_NEAR(data->sensordata[5], 600, eps);
}

// previous implementation of cam_project to verify the new one
static void cam_project_old(mjtNum sensordata[2], const mjtNum target_xpos[3],
                            const mjtNum cam_xpos[3], const mjtNum cam_xmat[9],
                            const int cam_res[2], mjtNum cam_fovy,
                            const float cam_intrinsic[4],
                            const float cam_sensorsize[2]) {
  mjtNum fx, fy;

  // translation matrix (4x4)
  mjtNum translation[4][4] = {};
  translation[0][0] = 1;
  translation[1][1] = 1;
  translation[2][2] = 1;
  translation[3][3] = 1;
  translation[0][3] = -cam_xpos[0];
  translation[1][3] = -cam_xpos[1];
  translation[2][3] = -cam_xpos[2];

  // rotation matrix (4x4)
  mjtNum rotation[4][4] = {};
  rotation[0][0] = 1;
  rotation[1][1] = 1;
  rotation[2][2] = 1;
  rotation[3][3] = 1;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      rotation[i][j] = cam_xmat[j * 3 + i];
    }
  }

  // focal transformation matrix (3x4)
  if (cam_sensorsize[0] && cam_sensorsize[1]) {
    fx = cam_intrinsic[0] / cam_sensorsize[0] * cam_res[0];
    fy = cam_intrinsic[1] / cam_sensorsize[1] * cam_res[1];
  } else {
    fx = fy = .5 / mju_tan(cam_fovy * mjPI / 360.) * cam_res[1];
  }

  mjtNum focal[3][4] = {};
  focal[0][0] = -fx;
  focal[1][1] = fy;
  focal[2][2] = 1.0;

  // image matrix (3x3)
  mjtNum image[3][3] = {};
  image[0][0] = 1;
  image[1][1] = 1;
  image[2][2] = 1;
  image[0][2] = (mjtNum)cam_res[0] / 2.0;
  image[1][2] = (mjtNum)cam_res[1] / 2.0;

  // projection matrix (3x4): product of all 4 matrices
  mjtNum proj[3][4] = {};
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 4; k++) {
        for (int l = 0; l < 4; l++) {
          for (int n = 0; n < 4; n++) {
            proj[i][n] +=
                image[i][j] * focal[j][k] * rotation[k][l] * translation[l][n];
          }
        }
      }
    }
  }

  // projection matrix multiplies homogenous [x, y, z, 1] vectors
  mjtNum pos_hom[4] = {0, 0, 0, 1};
  mju_copy3(pos_hom, target_xpos);

  // project world coordinates into pixel space, see:
  // https://en.wikipedia.org/wiki/3D_projection#Mathematical_formula
  mjtNum pixel_coord_hom[3] = {0};
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 4; j++) {
      pixel_coord_hom[i] += proj[i][j] * pos_hom[j];
    }
  }

  // avoid dividing by tiny numbers
  mjtNum denom = pixel_coord_hom[2];
  if (mju_abs(denom) < mjMINVAL) {
    if (denom < 0) {
      denom = mju_min(denom, -mjMINVAL);
    } else {
      denom = mju_max(denom, mjMINVAL);
    }
  }

  // compute projection
  sensordata[0] = pixel_coord_hom[0] / denom;
  sensordata[1] = pixel_coord_hom[1] / denom;
}

TEST_F(SensorTest, CameraProjectionComparison) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="1.5 0.5 1.2">
        <site name="target1" pos="0 0 0"/>
      </body>
      <body pos="-0.8 -1.2 0.5">
        <site name="target2" pos="0 0 0"/>
      </body>
      <body pos="-0.5 0.5 0.5">
        <site name="target3" pos="0 0 0"/>
      </body>

      <camera name="cam1" pos="0 0 1" xyaxes="0 -1 0 0 0 1" fovy="45" resolution="800 600"/>
      <camera name="cam2" pos="1 -1 2" euler="10 20 30" fovy="60" resolution="1024 768"/>
      <camera name="cam3" pos="-1 1 1.5" euler="-10 -20 30"
              resolution="640 480" sensorsize="0.032 0.024"
              focalpixel="500 500"/>
    </worldbody>
    <sensor>
      <camprojection site="target1" camera="cam1"/>
      <camprojection site="target2" camera="cam1"/>
      <camprojection site="target3" camera="cam1"/>

      <camprojection site="target1" camera="cam2"/>
      <camprojection site="target2" camera="cam2"/>
      <camprojection site="target3" camera="cam2"/>

      <camprojection site="target1" camera="cam3"/>
      <camprojection site="target2" camera="cam3"/>
      <camprojection site="target3" camera="cam3"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_fwdPosition(model.get(), data.get());
  mj_sensorPos(model.get(), data.get());

  for (int i = 0; i < model->nsensor; ++i) {
    if (model->sensor_type[i] == mjSENS_CAMPROJECTION) {
      int objid = model->sensor_objid[i];
      int refid = model->sensor_refid[i];

      mjtNum expected[2];
      cam_project_old(expected, data->site_xpos + 3 * objid,
                      data->cam_xpos + 3 * refid, data->cam_xmat + 9 * refid,
                      model->cam_resolution + 2 * refid, model->cam_fovy[refid],
                      model->cam_intrinsic + 4 * refid,
                      model->cam_sensorsize + 2 * refid);

      int adr = model->sensor_adr[i];
      EXPECT_NEAR(data->sensordata[adr], expected[0], MjTol(1e-10, 1e-3));
      EXPECT_NEAR(data->sensordata[adr + 1], expected[1], MjTol(1e-10, 1e-3));
    }
  }
}

TEST_F(SensorTest, InsideSite) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 1">
        <joint type="slide" axis="1 0 0" range="-.75 .75"/>
        <geom name="query" type="sphere" size=".01" rgba="1 0 0 1"/>
      </body>

      <site name="sphere"    type="sphere"    size=".11"                           pos="-.5 0 1"/>
      <site name="capsule"   type="capsule"   size=".08 .15"     euler="20 -40 60" pos="-.25 0 1"/>
      <site name="ellipsoid" type="ellipsoid" size=".11 .15 .09" euler="20 40 -60" pos="0 0 1"/>
      <site name="cylinder"  type="cylinder"  size=".09 .12"     euler="-20 40 60" pos=".25 0 1"/>
      <site name="box"       type="box"       size=".08 .1 .14"  euler="20 -40 60" pos=".5 0 1"/>
    </worldbody>

    <sensor>
      <insidesite name="sphere"    site="sphere"    objtype="geom" objname="query"/>
      <insidesite name="capsule"   site="capsule"   objtype="geom" objname="query"/>
      <insidesite name="ellipsoid" site="ellipsoid" objtype="geom" objname="query"/>
      <insidesite name="cylinder"  site="cylinder"  objtype="geom" objname="query"/>
      <insidesite name="box"       site="box"       objtype="geom" objname="query"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->nsensordata, 5);
  MjDataPtr data = MakeData(model);

  mjtNum hpos[5] = {-.5, -.25, 0, .25, .5};
  for (int i = 0; i < 5; i++) {
    data->qpos[0] = hpos[i];
    mj_forward(model.get(), data.get());
    vector<mjtNum> expected(5, 0.0);
    expected[i] = 1.0;
    EXPECT_EQ(AsVector(data->sensordata, model->nsensordata), expected);
  }
}

TEST_F(SensorTest, InsideSiteMesh) {
  constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box_mesh" vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  0.1 0.1 -0.1  -0.1 0.1 -0.1  -0.1 -0.1 0.1  0.1 -0.1 0.1  0.1 0.1 0.1  -0.1 0.1 0.1"/>
    </asset>

    <worldbody>
      <body pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom name="query" type="sphere" size=".001"/>
      </body>

      <site name="mesh_site" type="mesh" mesh="box_mesh" pos="1.0 0 0"/>
    </worldbody>

    <sensor>
      <insidesite name="inside" site="mesh_site" objtype="geom" objname="query"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->nsensordata, 1);
  MjDataPtr data = MakeData(model);

  // Position query inside mesh site
  data->qpos[0] = 1.0;
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->sensordata[0], 1.0);

  // Position query outside mesh site (to the left)
  data->qpos[0] = 0.0;
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->sensordata[0], 0.0);

  // Position query outside mesh site (to the right)
  data->qpos[0] = 2.0;
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->sensordata[0], 0.0);
}

TEST_F(SensorTest, InsideSiteEnclosed) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="box_site" type="box" size="1.0 1.0 1.0" pos="0 0 0"/>

      <geom name="inner_sphere" type="sphere" size="0.4" pos="0.5 0 0"/>
      <geom name="protrude_sphere" type="sphere" size="0.4" pos="0.7 0 0"/>

      <site name="inner_site" type="sphere" size="0.5" pos="0 0 0"/>
      <site name="protrude_site" type="sphere" size="0.5" pos="0.6 0 0"/>

      <body name="body_enclosed" pos="0 0 0">
        <geom name="bg1" type="sphere" size="0.2" pos="-0.5 0 0"/>
        <geom name="bg2" type="sphere" size="0.3" pos="0.5 0 0"/>
      </body>

      <body name="body_protrude" pos="0 0 0">
        <geom name="bg3" type="sphere" size="0.2" pos="-0.5 0 0"/>
        <geom name="bg4" type="sphere" size="0.3" pos="0.8 0 0"/>
      </body>

      <body name="xbody_parent" pos="0 0 0">
        <geom name="p_geom" type="sphere" size="0.2" pos="0 0 0"/>
        <body name="xbody_child" pos="0.9 0 0">
          <geom name="c_geom" type="sphere" size="0.3" pos="0 0 0"/>
        </body>
      </body>
    </worldbody>

    <sensor>
      <insidesite name="s_inner_sphere"    site="box_site" objtype="geom"   objname="inner_sphere"    enclosed="true"/>
      <insidesite name="s_protrude_sphere" site="box_site" objtype="geom"   objname="protrude_sphere" enclosed="true"/>
      <insidesite name="s_inner_site"      site="box_site" objtype="site"   objname="inner_site"      enclosed="true"/>
      <insidesite name="s_protrude_site"   site="box_site" objtype="site"   objname="protrude_site"   enclosed="true"/>
      <insidesite name="s_body_enclosed"   site="box_site" objtype="body"   objname="body_enclosed"   enclosed="true"/>
      <insidesite name="s_body_protrude"   site="box_site" objtype="body"   objname="body_protrude"   enclosed="true"/>
      <insidesite name="s_xbody"           site="box_site" objtype="xbody"  objname="xbody_parent"    enclosed="true"/>
    </sensor>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->nsensordata, 7);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // inner_sphere: x max = 0.5 + 0.4 = 0.9, box size = 1.0 -> dist = -0.1
  EXPECT_NEAR(data->sensordata[0], -0.1, 1e-5);

  // protrude_sphere: x max = 0.7 + 0.4 = 1.1, box size = 1.0 -> dist = 0.1
  EXPECT_NEAR(data->sensordata[1], 0.1, 1e-5);

  // inner_site: radius = 0.5, box size = 1.0 -> dist = -0.5
  EXPECT_NEAR(data->sensordata[2], -0.5, 1e-5);

  // protrude_site: x max = 0.6 + 0.5 = 1.1, box size = 1.0 -> dist = 0.1
  EXPECT_NEAR(data->sensordata[3], 0.1, 1e-5);

  // body_enclosed: max(bg1: -0.3, bg2: 0.5+0.3-1.0 = -0.2) = -0.2
  EXPECT_NEAR(data->sensordata[4], -0.2, 1e-5);

  // body_protrude: max(bg3: -0.3, bg4: 0.8+0.3-1.0 = 0.1) = 0.1
  EXPECT_NEAR(data->sensordata[5], 0.1, 1e-5);

  // xbody_parent: max(p_geom: -0.8, c_geom: 0.9+0.3-1.0 = 0.2) = 0.2
  EXPECT_NEAR(data->sensordata[6], 0.2, 1e-5);

  // non-convex geom on body should fail compilation
  constexpr char bad_xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="box_site" type="box" size="1 1 1"/>
      <body name="b">
        <geom name="plane_geom" type="plane" size="1 1 1"/>
      </body>
    </worldbody>
    <sensor>
      <insidesite site="box_site" objtype="body" objname="b" enclosed="true"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr bad_model = LoadModelFromString(bad_xml, error, sizeof(error));
  EXPECT_THAT(bad_model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("compact convex shape"));

  // body with 0 geoms should fail compilation
  constexpr char empty_body_xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="box_site" type="box" size="1 1 1"/>
      <body name="empty_b"/>
    </worldbody>
    <sensor>
      <insidesite site="box_site" objtype="body" objname="empty_b" enclosed="true"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr empty_body_model =
      LoadModelFromString(empty_body_xml, error, sizeof(error));
  EXPECT_THAT(empty_body_model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("must have at least one geom"));
}

TEST_F(SensorTest, RangefinderCamera) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="10 10 .1"/>
      <body pos="0 0 2">
        <camera name="persp" xyaxes="1 0 0 0 1 0" resolution="3 3" fovy="90"/>
        <camera name="ortho" euler="0 45 0" resolution="3 3"
          projection="orthographic" fovy="2"/>
      </body>
    </worldbody>

    <sensor>
      <rangefinder camera="persp" data="dist depth"/>
      <rangefinder camera="ortho" data="dist dir origin point"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // first sensor: data="dist depth" => (1+1)*9 = 18
  // second sensor: data="dist dir origin point" => (1+3+3+3)*9 = 90
  EXPECT_EQ(model->nsensordata, 108);

  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  mjtNum tol = 1e-6;
  mjtNum height = 2.0;
  mjtNum fy = 1.5;
  mjtNum offsets[3] = {-1.0, 0.0, 1.0};  // pixel center - principal point

  // test 1: perspective camera - rays diverge, distance varies with angle
  int adr0 = model->sensor_adr[0];
  constexpr int stride0 = 2;  // dist(1) + depth(1)
  for (int row = 0; row < 3; row++) {
    for (int col = 0; col < 3; col++) {
      int idx = row * 3 + col;
      mjtNum dx = offsets[col] / fy;
      mjtNum dy = offsets[row] / fy;
      mjtNum expected_dist = height * mju_sqrt(1 + dx * dx + dy * dy);
      mjtNum dist = data->sensordata[adr0 + idx * stride0];
      EXPECT_NEAR(dist, expected_dist, tol)
          << "perspective dist pixel (" << row << ", " << col << ")";

      // depth should equal camera height (2.0) for all pixels
      mjtNum depth = data->sensordata[adr0 + idx * stride0 + 1];
      EXPECT_NEAR(depth, height, tol)
          << "perspective depth pixel (" << row << ", " << col << ")";
    }
  }

  // test 2: orthographic camera distance - tilted 45 degrees around Y axis
  mjtNum extent = 2.0;  // fovy for orthographic
  mjtNum half_extent = extent / 2;
  mjtNum fx = 1.5;  // width / 2 for 3x3 image
  mjtNum cx = 1.5;  // principal point
  mjtNum cos45 = mju_sqrt(0.5);
  mjtNum sin45 = mju_sqrt(0.5);
  int adr1 = model->sensor_adr[1];
  constexpr int stride1 = 10;  // dist(1) + dir(3) + origin(3) + point(3)
  for (int row = 0; row < 3; row++) {
    for (int col = 0; col < 3; col++) {
      int idx = row * 3 + col;

      // pixel offset in camera frame: matches mju_camPixelRay formula
      mjtNum px_cam = (col + 0.5 - cx) / fx * half_extent;

      // camera tilted 45 around Y: local +X maps to world (+cos45, 0, -sin45)
      mjtNum origin_z = height - px_cam * sin45;

      // ray hits z=0 plane: distance = origin_z / cos45
      mjtNum expected_dist = origin_z / cos45;
      mjtNum dist = data->sensordata[adr1 + idx * stride1];
      EXPECT_NEAR(dist, expected_dist, tol)
          << "orthographic dist pixel (" << row << ", " << col << ")";

      // verify point = origin + dir * dist
      mjtNum* dir = data->sensordata + adr1 + idx * stride1 + 1;
      mjtNum* origin = data->sensordata + adr1 + idx * stride1 + 4;
      mjtNum* point = data->sensordata + adr1 + idx * stride1 + 7;
      mjtNum expected_point[3];
      mju_addScl3(expected_point, origin, dir, dist);
      EXPECT_NEAR(point[0], expected_point[0], tol)
          << "ortho point[0] pixel (" << row << ", " << col << ")";
      EXPECT_NEAR(point[1], expected_point[1], tol)
          << "ortho point[1] pixel (" << row << ", " << col << ")";
      EXPECT_NEAR(point[2], expected_point[2], tol)
          << "ortho point[2] pixel (" << row << ", " << col << ")";
    }
  }
}

TEST_F(SensorTest, RFCamera) {
  const string xml_path =
      GetTestDataFilePath("engine/testdata/sensor/rfcamera.xml");
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;

  // both sensors have data="dist point normal" => (1+3+3)*16 = 112
  ASSERT_EQ(model->nsensor, 2);
  EXPECT_EQ(model->sensor_dim[0], 112);
  EXPECT_EQ(model->sensor_dim[1], 112);

  mjData* data = mj_makeData(model);
  mj_step(model, data);

  // check both sensors: dist, point, normal
  constexpr int stride = 7;  // dist(1) + point(3) + normal(3)
  for (int s = 0; s < 2; s++) {
    int adr = model->sensor_adr[s];
    for (int i = 0; i < 16; i++) {
      mjtNum dist = data->sensordata[adr + i * stride];
      mjtNum* point = data->sensordata + adr + i * stride + 1;
      mjtNum* normal = data->sensordata + adr + i * stride + 4;

      EXPECT_TRUE(dist > 0 || dist == -1) << "sensor " << s << " pixel " << i;

      if (dist > 0) {
        EXPECT_GT(mju_norm3(point), 0.0) << "sensor " << s << " point " << i;
        EXPECT_NEAR(mju_norm3(normal), 1.0, 1e-6)
            << "sensor " << s << " normal " << i;
      } else {
        EXPECT_NEAR(mju_norm3(point), 0.0, 1e-6)
            << "sensor " << s << " point " << i;
        EXPECT_NEAR(mju_norm3(normal), 0.0, 1e-6)
            << "sensor " << s << " normal " << i;
      }
    }
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

// ------------------------------- sensor delays -------------------------------

TEST_F(SensorTest, SensorDelay) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" delay="0.02" nsample="3"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // delay = 0.02 seconds, timestep = 0.01
  // history = 3 (more than delay/timestep=2) to ensure buffer coverage
  EXPECT_EQ(model->sensor_history[0], 3);
  EXPECT_NEAR(model->sensor_delay[0], 0.02, MjTol(1e-10, 1e-7));

  // Use different values to verify exact delay timing.
  // With delay=0.02 and timestep=0.01, we expect 2-step delay:
  // - At step N, sensordata should reflect qpos from step N-2.

  // step 0: qpos=10, read from initial buffer
  data->qpos[0] = 10.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 0.0, 1e-10) << "step 0";

  // step 1: qpos=20, still reading initial buffer
  data->qpos[0] = 20.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 0.0, 1e-10) << "step 1";

  // step 2: qpos=30, read value from step 0 (delay=2 steps)
  data->qpos[0] = 30.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 10.0, 1e-10) << "step 2";

  // step 3: qpos=40, read value from step 1 (delay=2 steps)
  data->qpos[0] = 40.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 20.0, 1e-10) << "step 3";

  // step 4: qpos=50, read value from step 2 (delay=2 steps)
  data->qpos[0] = 50.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 30.0, 1e-10) << "step 4";
}

// Test sensor delay with linear interpolation (interp=1)
// Uses delay = 1.5*timestep so interpolation is meaningful
TEST_F(SensorTest, SensorDelayLinearInterp) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" delay="0.015" nsample="3" interp="linear"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // delay = 0.015 seconds = 1.5*timestep, nsample=3, interp=1 (linear)
  // With linear interpolation and 1.5*timestep delay, the read time falls
  // exactly between two buffer samples, so we should get the average.
  EXPECT_EQ(model->sensor_history[0], 3);
  EXPECT_EQ(model->sensor_history[1], 1);  // interp=1 (linear)
  EXPECT_NEAR(model->sensor_delay[0], 0.015, MjTol(1e-10, 1e-7));

  // Set increasing qpos values: step i -> qpos = (i+1)*10
  // Buffer has samples at times: -0.02, -0.01, 0 (initialized)
  // After step 0 at time=0.01: buffer has times -0.01, 0, 0.01 with values 0,
  // 0, 10 Read at time 0.01 - 0.015 = -0.005: interpolate between t=-0.01
  // (val=0) and t=0 (val=0) Expected: 0 * 0.5 + 0 * 0.5 = 0

  data->qpos[0] = 10.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 0.0, 1e-10) << "step 0";

  // After step 1 at time=0.02: buffer has times 0, 0.01, 0.02 with values 0,
  // 10, 20 Read at time 0.02 - 0.015 = 0.005: interpolate between t=0 (val=0)
  // and t=0.01 (val=10) Expected: 0 * 0.5 + 10 * 0.5 = 5

  data->qpos[0] = 20.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 5.0, 1e-10) << "step 1";

  // After step 2 at time=0.03: buffer has times 0.01, 0.02, 0.03 with values
  // 10, 20, 30 Read at 0.03 - 0.015 = 0.015: interpolate between t=0.01
  // (val=10) and t=0.02 (val=20) Expected: 10 * 0.5 + 20 * 0.5 = 15

  data->qpos[0] = 30.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 15.0, 1e-10) << "step 2";
}

TEST_F(SensorTest, SensorInterval) {
  // This test uses the exact values from the documentation for interval:
  // timestep=1, interval=2.5, producing times 0, 3, 5, 8, 10, 13, ...
  // with interval="2.5 -1.5", producing times 1, 4, 6, 9, 11, 14, ...
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="1" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos name="default_phase" joint="slide" interval="2.5 0" nsample="10"/>
      <jointpos name="offset_phase" joint="slide" interval="2.5 -1.5" nsample="10"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  int sensor0 = mj_name2id(model.get(), mjOBJ_SENSOR, "default_phase");
  int sensor1 = mj_name2id(model.get(), mjOBJ_SENSOR, "offset_phase");
  int adr0 = model->sensor_adr[sensor0];
  int adr1 = model->sensor_adr[sensor1];

  // Verify initial buffer timestamps (after mj_makeData/mj_resetData)
  // With period=2.5, dt=1.0, nsample=10:
  // sensor0 (phase = -period = -2.5): continuous times are -2.5, -5, -7.5, ...
  //   rounded up to dt: -2, -5, -7, -10, -12, -15, -17, -20, -22, -25
  // sensor1 (phase = -1.5): continuous times are -1.5, -4, -6.5, ...
  //   rounded up to dt: -1, -4, -6, -9, -11, -14, -16, -19, -21, -24
  int n0 = model->sensor_history[2 * sensor0];
  int n1 = model->sensor_history[2 * sensor1];
  mjtNum* buf0 = data->history + model->sensor_historyadr[sensor0];
  mjtNum* buf1 = data->history + model->sensor_historyadr[sensor1];
  mjtNum* times0 = buf0 + 2;
  mjtNum* times1 = buf1 + 2;
  mjtNum expected_times0[] = {-25, -22, -20, -17, -15, -12, -10, -7, -5, -2};
  mjtNum expected_times1[] = {-24, -21, -19, -16, -14, -11, -9, -6, -4, -1};
  for (int i = 0; i < n0; i++) {
    EXPECT_NEAR(times0[i], expected_times0[i], 1e-10);
  }
  for (int i = 0; i < n1; i++) {
    EXPECT_NEAR(times1[i], expected_times1[i], 1e-10);
  }

  // sensor0: interval="2.5 0" -> time_prev starts at -2.5
  //   triggers at: 0, 3, 5, 8, 10, 13, ... (gaps: 3,2,3,2,3,...)
  // sensor1: interval="2.5 -1.5" -> time_prev starts at -1.5
  //   triggers at: 1, 4, 6, 9, 11, 14, ... (gaps: 3,2,3,2,3,...)

  // Arrays tracking when each sensor triggers (1=triggers, 0=holds)
  // Times:         0  1  2  3  4  5  6  7  8  9 10 11 12 13 14
  int triggers0[] = {1, 0, 0, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0};
  int triggers1[] = {0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1};

  mjtNum value0 = 0, value1 = 0;
  for (int t = 0; t < 15; t++) {
    // set position to current time (so we can track when sensor was computed)
    data->qpos[0] = t;
    mj_step(model.get(), data.get());

    // update expected values based on trigger pattern
    if (triggers0[t]) value0 = t;
    if (triggers1[t]) value1 = t;

    EXPECT_NEAR(data->sensordata[adr0], value0, MjTol(1e-10, 1e-7))
        << "sensor0 at t=" << t;
    EXPECT_NEAR(data->sensordata[adr1], value1, MjTol(1e-10, 1e-7))
        << "sensor1 at t=" << t;
  }
}

TEST_F(SensorTest, SensorDelayInterval) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" delay="0.02" interval="0.03 0" nsample="5"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Combined delay and interval
  EXPECT_EQ(model->sensor_history[0], 5);
  EXPECT_NEAR(model->sensor_delay[0], 0.02, MjTol(1e-10, 1e-7));
  EXPECT_NEAR(model->sensor_interval[2 * 0], 0.03, MjTol(1e-10, 1e-7));

  // Verify initial buffer timestamps (after mj_makeData/mj_resetData)
  // With period=0.03, dt=0.01, nsample=5, phase=0 (means -period=-0.03):
  // continuous times: -0.03, -0.06, -0.09, -0.12, -0.15
  // rounded up to dt: -0.03, -0.06, -0.09, -0.12, -0.15 (multiples of dt)
  int n = model->sensor_history[0];
  mjtNum* buf = data->history + model->sensor_historyadr[0];
  mjtNum* times = buf + 2;
  mjtNum expected_times[] = {-0.15, -0.12, -0.09, -0.06, -0.03};
  for (int i = 0; i < n; i++) {
    EXPECT_NEAR(times[i], expected_times[i], MjTol(1e-10, 0.015));
  }

  // set position
  data->qpos[0] = 5.0;

  // initial steps: reading from buffer (initially 0)
  // With delay=0.02, interval=0.03:
  // - At t=0, interval satisfied: compute 5.0, insert at t=0 (current time)
  // - Reading happens at d->time - delay; at t=0.02, reads at t=0.00 (5.0)
  for (int i = 0; i < 2; i++) {
    mj_step(model.get(), data.get());
    // sensor reads delayed value (0.0 from initial buffer)
    EXPECT_NEAR(data->sensordata[0], 0.0, MjTol(1e-10, 1e-7)) << "step " << i;
  }

  // step 3 (i=2): reading at t=0.00 now returns the inserted value 5.0
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 5.0, MjTol(1e-10, 1e-7));
}

TEST_F(SensorTest, SensorHistoryOnly) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" nsample="5"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // history only, no delay or interval
  EXPECT_EQ(model->sensor_history[0], 5);
  EXPECT_NEAR(model->sensor_delay[0], 0.0, MjTol(1e-10, 1e-7));
  EXPECT_NEAR(model->sensor_interval[2 * 0], 0.0, MjTol(1e-10, 1e-7));

  // set position
  data->qpos[0] = 3.0;

  // without delay, sensordata reflects current value immediately
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 3.0, 1e-10);

  // change position, check again
  data->qpos[0] = 7.0;
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 7.0, 1e-10);
}

TEST_F(SensorTest, SensorDelayMultiDim) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01"/>
    <worldbody>
      <body>
        <joint name="ball" type="ball"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <ballangvel joint="ball" delay="0.02" nsample="2"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // ballangvel is 3D
  EXPECT_EQ(model->sensor_dim[0], 3);
  EXPECT_EQ(model->sensor_history[0], 2);

  // set angular velocity
  data->qvel[0] = 1.0;
  data->qvel[1] = 2.0;
  data->qvel[2] = 3.0;

  // step: reading delayed value (initially 0)
  mj_step(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[0], 0.0, 1e-10);
  EXPECT_NEAR(data->sensordata[1], 0.0, 1e-10);
  EXPECT_NEAR(data->sensordata[2], 0.0, 1e-10);

  // after delay, values should propagate
  mj_step(model.get(), data.get());
  mj_step(model.get(), data.get());
  mj_step(model.get(), data.get());
  // angular velocity is affected by dynamics, just check the buffer works
  EXPECT_THAT(AsVector(data->sensordata, 3), Not(ElementsAre(0.0, 0.0, 0.0)));
}

TEST_F(SensorTest, ReadSensor) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" nsample="5"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // step with different qpos values to populate buffer
  // mj_advance inserts at current time, then time advances
  data->qpos[0] = 1.0;
  mj_step(model.get(), data.get());  // inserts 1.0 at t=0, time -> 0.01

  data->qpos[0] = 2.0;
  mj_step(model.get(), data.get());  // inserts 2.0 at t=0.01, time -> 0.02

  data->qpos[0] = 3.0;
  mj_step(model.get(), data.get());  // inserts 3.0 at t=0.02, time -> 0.03

  // now time=0.03, buffer has: [t=0: 1.0, t=0.01: 2.0, t=0.02: 3.0]

  // read at different times from history
  mjtNum result[1];
  const mjtNum* ptr;

  // read at t=0 -> returns 1.0
  ptr = mj_readSensor(model.get(), data.get(), 0, 0.0, result, /*order=*/0);
  EXPECT_NEAR(*ptr, 1.0, 1e-10);

  // read at t=0.01 -> returns 2.0 (ZOH: exactly at insertion time)
  ptr = mj_readSensor(model.get(), data.get(), 0, 0.01, result, /*order=*/0);
  EXPECT_NEAR(*ptr, 2.0, 1e-10);

  // read at t=0.02 -> returns 3.0
  ptr = mj_readSensor(model.get(), data.get(), 0, 0.02, result, /*order=*/0);
  EXPECT_NEAR(*ptr, 3.0, 1e-10);
}

// mj_sensorAcc returns correct accelerometer after mj_step1 (issue #3133)
TEST_F(SensorTest, AccelerometerAfterStep1) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="10 10 0.1"/>
      <body pos="0 0 0.1">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="10"/>
        <site name="imu"/>
      </body>
    </worldbody>
    <sensor>
      <accelerometer site="imu"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);

  // settle the simulation with split-step loop
  for (int i = 0; i < 100; i++) {
    mj_step1(model.get(), data.get());
    mj_step2(model.get(), data.get());
  }

  // call mj_step1 + mj_sensorAcc, expect gravity reading (~9.81 m/s^2)
  mj_step1(model.get(), data.get());
  mj_sensorAcc(model.get(), data.get());
  EXPECT_NEAR(data->sensordata[2], 9.81, 1e-2);
}

// accelerometer and framelinacc on static and mocap bodies read gravity
TEST_F(SensorTest, AccelerometerStaticAndMocap) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <site name="world"/>
      <body name="static" pos="1 2 3">
        <geom size="0.1"/>
        <site name="static" euler="90 0 0"/>
        <camera name="static" euler="90 0 0"/>
      </body>
      <body name="mocap" mocap="true" pos="-1 0 2">
        <geom size="0.1"/>
        <site name="mocap"/>
      </body>
      <body pos="0 0 5" sleep="init">
        <freejoint/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <accelerometer site="world"/>
      <accelerometer site="static"/>
      <accelerometer site="mocap"/>
      <framelinacc objtype="body" objname="static"/>
      <frameangacc objtype="body" objname="mocap"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  EXPECT_LT(data->nbody_awake, model->nbody);

  std::vector<mjtNum> expected = {
      0, 0,    9.81,  // accelerometer: world
      0, 9.81, 0,     // accelerometer: static site rotated +90 deg about x
      0, 0,    9.81,  // accelerometer: mocap
      0, 0,    9.81,  // framelinacc: static
      0, 0,    0,     // frameangacc: mocap
  };
  EXPECT_THAT(AsVector(data->sensordata, 15),
              Pointwise(MjNear(1e-12, 1e-5), expected));

  mjtNum acc[6];
  int cam_id = mj_name2id(model.get(), mjOBJ_CAMERA, "static");
  mj_objectAcceleration(model.get(), data.get(), mjOBJ_CAMERA, cam_id, acc, 1);
  EXPECT_THAT(
      AsVector(acc, 6),
      Pointwise(MjNear(1e-12, 1e-5), std::vector<mjtNum>{0, 0, 0, 0, 9.81, 0}));
}

// velocity of tracking and targeting cameras matches finite-differenced pose
TEST_F(SensorTest, TrackingCameraVelocity) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag gravity="disable" contact="disable"/>
    </option>
    <worldbody>
      <camera name="world_trackcom" mode="trackcom" pos="0 -5 1"/>
      <camera name="world_targetbody" mode="targetbody" target="arm" pos="0 -5 1"/>
      <camera name="world_targetbodycom" mode="targetbodycom" target="arm" pos="0 -5 1"/>
      <camera name="world_targetworld" mode="targetbodycom" target="world" pos="0 -5 1"/>
      <body name="arm" pos="1 0 1">
        <freejoint/>
        <geom size=".1" pos=".1 .2 .3"/>
        <camera name="track" mode="track" pos=".3 .4 .5"/>
        <camera name="trackcom" mode="trackcom" pos=".3 .4 .5"/>
        <camera name="target_static" mode="targetbody" target="static" pos=".3 .4 .5"/>
        <camera name="target_child" mode="targetbody" target="hand" pos=".3 .4 .5"/>
        <body name="hand" pos=".5 0 0">
          <joint axis="0 1 0"/>
          <geom type="capsule" size=".05" fromto="0 0 0 .3 .1 .2"/>
          <camera name="target_ball" mode="targetbodycom" target="ball" pos=".1 0 .2"/>
        </body>
      </body>
      <body name="ball" pos="-1 2 .5">
        <freejoint/>
        <geom size=".2"/>
      </body>
      <body name="static" pos="0 3 2">
        <geom size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  int nv = model->nv, nq = model->nq;

  // arbitrary configuration and velocity
  std::vector<mjtNum> dq(nv), qpos(nq);
  for (int i = 0; i < nv; i++) {
    dq[i] = 0.3 * mju_sin(i + 1);
    data->qvel[i] = mju_cos(2 * i + 1);
  }
  mj_integratePos(model.get(), data->qpos, dq.data(), 1);
  mju_copy(qpos.data(), data->qpos, nq);
  mj_forward(model.get(), data.get());

  // centered finite differences of the camera poses
  const mjtNum eps = MjTol(1e-6, 1e-2);
  MjDataPtr plus = MakeData(model), minus = MakeData(model);
  mju_copy(plus->qpos, qpos.data(), nq);
  mju_copy(minus->qpos, qpos.data(), nq);
  mj_integratePos(model.get(), plus->qpos, data->qvel, eps);
  mj_integratePos(model.get(), minus->qpos, data->qvel, -eps);
  mj_forward(model.get(), plus.get());
  mj_forward(model.get(), minus.get());

  for (int i = 0; i < model->ncam; i++) {
    std::vector<mjtNum> expected(6), expected_local(6);
    mjtNum quat_plus[4], quat_minus[4];
    mju_mat2Quat(quat_plus, plus->cam_xmat + 9 * i);
    mju_mat2Quat(quat_minus, minus->cam_xmat + 9 * i);

    // subQuat returns a rotation in the local frame of the second argument
    mjtNum local[3];
    mju_subQuat(local, quat_plus, quat_minus);
    mju_rotVecQuat(expected.data(), local, quat_minus);
    mju_sub3(expected.data() + 3, plus->cam_xpos + 3 * i,
             minus->cam_xpos + 3 * i);
    mju_scl(expected.data(), expected.data(), 1 / (2 * eps), 6);
    mju_mulMatTVec3(expected_local.data(), data->cam_xmat + 9 * i,
                    expected.data());
    mju_mulMatTVec3(expected_local.data() + 3, data->cam_xmat + 9 * i,
                    expected.data() + 3);

    const char* name = mj_id2name(model.get(), mjOBJ_CAMERA, i);
    mjtNum vel[6];
    mj_objectVelocity(model.get(), data.get(), mjOBJ_CAMERA, i, vel, 0);
    EXPECT_THAT(AsVector(vel, 6), Pointwise(MjNear(1e-8, 1e-3), expected))
        << name;
    mj_objectVelocity(model.get(), data.get(), mjOBJ_CAMERA, i, vel, 1);
    EXPECT_THAT(AsVector(vel, 6), Pointwise(MjNear(1e-8, 1e-3), expected_local))
        << name;
  }
}

// orientation of a targeting camera is constant if the direction is degenerate
TEST_F(SensorTest, TargetingCameraVelocityDegenerate) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <camera name="above" mode="targetbody" target="box" pos="0 0 2"/>
      <camera name="inside" mode="targetbody" target="box"/>
      <body name="box">
        <freejoint/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <sensor>
      <frameangvel objtype="camera" objname="above"/>
      <frameangvel objtype="camera" objname="inside"/>
      <framelinvel objtype="camera" objname="above"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  data->qvel[2] = 1;
  mj_forward(model.get(), data.get());
  EXPECT_THAT(AsVector(data->sensordata, 9), Each(Eq(0)));
}

// frame velocity sensors use the actual motion of the camera frame
TEST_F(SensorTest, TargetingCameraFrameVelocity) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="anchor" pos="0 1 0"/>
      <body name="slider">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".05"/>
        <camera name="cam" mode="targetbody" target="anchor"/>
      </body>
    </worldbody>
    <sensor>
      <frameangvel objtype="camera" objname="cam"/>
      <framelinvel objtype="camera" objname="cam"/>
      <frameangvel objtype="xbody" objname="anchor" reftype="camera" refname="cam"/>
      <framelinvel objtype="xbody" objname="anchor" reftype="camera" refname="cam"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  data->qvel[0] = 1;
  mj_forward(model.get(), data.get());

  // camera looks along +y and moves along +x at unit distance from the target;
  // the target is fixed in the camera frame, whose y-axis is vertical
  std::vector<mjtNum> expected = {0, 0,  1, 1, 0, 0,   // camera in world
                                  0, -1, 0, 0, 0, 0};  // target in camera
  EXPECT_THAT(AsVector(data->sensordata, 12),
              Pointwise(MjNear(1e-12, 1e-5), expected));
}

// Test tactile sensor reads non-zero values when contacts occur
TEST_F(SensorTest, TactileSkipTangents) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag multiccd="enable"/>
    </option>
    <asset>
      <mesh name="sensor_mesh" builtin="sphere" params="0"/>
    </asset>
    <worldbody>
      <body pos="0 0 1">
        <freejoint/>
        <geom name="sensor_geom" type="mesh" mesh="sensor_mesh"/>
      </body>
      <body>
        <geom type="box" size=".7 .7 .3"/>
      </body>
    </worldbody>
    <sensor>
      <tactile geom="sensor_geom" mesh="sensor_mesh"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_GT(model->nsensordata, 0) << "No sensor data allocated";
  EXPECT_EQ(model->sensor_needstage[0], mjSTAGE_VEL);
  MjDataPtr data = MakeData(model);

  // Compute position and velocity stages only (no mj_sensorAcc needed)
  mj_fwdPosition(model.get(), data.get());
  mj_fwdVelocity(model.get(), data.get());
  mj_sensorVel(model.get(), data.get());

  // Verify initial state
  EXPECT_EQ(data->time, 0.0);
  EXPECT_GT(data->ncon, 0) << "No contacts generated";

  // Tactile sensor layout: [depths..., tang1_vel..., tang2_vel...]
  int ntaxel = model->nsensordata / 3;
  ASSERT_EQ(model->nsensordata % 3, 0) << "Sensor dim should be divisible by 3";

  // No tangents, so tangent components should be zero
  for (int i = ntaxel; i < model->nsensordata; i++) {
    EXPECT_EQ(data->sensordata[i], 0.0)
        << "Tangent component at index " << i << " should be 0";
  }

  // Penetration depth components: verify count, sign, and magnitude ~0.2
  int nonzero_count = 0;
  for (int i = 0; i < ntaxel; i++) {
    if (data->sensordata[i] != 0) {
      nonzero_count++;
      EXPECT_NEAR(data->sensordata[i], 0.2, 0.1)
          << "Penetration depth at taxel " << i;
    }
  }
  EXPECT_EQ(nonzero_count, 2) << "Expected 2 taxels in contact";
}

// Test tactile sensor cutoff attribute, engine clamping, and round-trip XML
// save/load
TEST_F(SensorTest, TactileCutoff) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag multiccd="enable"/>
    </option>
    <asset>
      <mesh name="sensor_mesh" builtin="sphere" params="0"/>
    </asset>
    <worldbody>
      <body pos="0 0 1">
        <freejoint/>
        <geom name="sensor_geom" type="mesh" mesh="sensor_mesh"/>
      </body>
      <body>
        <geom type="box" size=".7 .7 .3"/>
      </body>
    </worldbody>
    <sensor>
      <tactile geom="sensor_geom" mesh="sensor_mesh" cutoff="0.05"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_GT(model->nsensordata, 0) << "No sensor data allocated";
  EXPECT_MJTNUM_EQ(model->sensor_cutoff[0], 0.05);

  MjDataPtr data = MakeData(model);

  // Compute collisions and sensors at t=0
  mj_forward(model.get(), data.get());

  int ntaxel = model->nsensordata / 3;
  int nonzero_count = 0;
  for (int i = 0; i < ntaxel; i++) {
    if (data->sensordata[i] != 0) {
      nonzero_count++;
      // Without cutoff, penetration is ~0.2; with cutoff=0.05, it must be
      // clamped to 0.05
      EXPECT_NEAR(data->sensordata[i], 0.05, MjTol(1e-6, 1e-4))
          << "Penetration depth at taxel " << i
          << " should be clamped to cutoff";
    }
  }
  EXPECT_EQ(nonzero_count, 2) << "Expected 2 taxels in contact";

  // Verify XML round-trip preserves cutoff without schema errors
  std::string saved_xml = SaveAndReadXml(model.get());
  EXPECT_THAT(saved_xml, HasSubstr("cutoff=\"0.05\""));
  EXPECT_THAT(saved_xml, Not(HasSubstr("noise")));

  MjModelPtr reloaded =
      LoadModelFromString(saved_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(reloaded.get(), NotNull()) << error;
  EXPECT_MJTNUM_EQ(reloaded->sensor_cutoff[0], 0.05);
}

// insidesite uses subtree_com for massless flex parent bodies
TEST_F(SensorTest, InsideSiteFlexBody) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body name="parent">
        <flexcomp name="soft" type="grid" count="3 3 3"
                  radius="0.01" dim="3" mass="1">
            <elasticity young="5e4" poisson="0.2"/>
        </flexcomp>
      </body>

      <!-- large site centered at origin, should contain the flex -->
      <site name="container" type="box" size="2 2 2"/>
    </worldbody>

    <sensor>
      <insidesite name="inside" site="container"
                  objtype="body" objname="parent"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  EXPECT_CALL(mock_warning_handler, Warn(testing::HasSubstr("is not rigid")))
      .WillOnce(testing::Return());
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // flex is at origin, site is a large box at origin — should be inside
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->sensordata[0], 1)
      << "flex body should be inside the container site";

  // shift all vertex/node bodies far outside the site via qpos
  // each body has 3 slide joints (x, y, z); shift z by +10
  int parent_id = mj_name2id(m.get(), mjOBJ_BODY, "parent");
  for (int b = parent_id + 1; b < m->nbody; b++) {
    if (m->body_parentid[b] == parent_id) {
      int jadr = m->body_jntadr[b];
      if (jadr >= 0 && m->body_jntnum[b] == 3) {
        // z-slide is the 3rd joint
        d->qpos[m->jnt_qposadr[jadr + 2]] = 10.0;
      }
    }
  }
  mj_forward(m.get(), d.get());

  // subtree_com should now be far outside; sensor should read 0
  EXPECT_EQ(d->sensordata[0], 0)
      << "flex body should be outside the container site after displacement";
}

// Test that a tactile sensor's compile-time body-collision check correctly
// uses the referenced Geom ID instead of mistakenly indexing by Mesh ID.
TEST_F(SensorTest, TactileMeshIdMismatchedValidator) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="sensor_mesh" builtin="sphere" params="0"/>
    </asset>
    <worldbody>
      <body>
        <geom size="0.1" contype="0" conaffinity="0"/>
      </body>
      <body>
        <geom name="sensor_geom" type="mesh" mesh="sensor_mesh"/>
      </body>
    </worldbody>
    <sensor>
      <tactile geom="sensor_geom" mesh="sensor_mesh"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
}

// Test that tactile tangent channels correctly project relative velocity
// when the tactile sensor geom is rotated relative to the world.
TEST_F(SensorTest, TactileRotatedGeomTangents) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag multiccd="enable"/>
    </option>
    <asset>
      <mesh name="sensor_mesh" builtin="wedge" params="3 3 45 45 0" scale=".2 .2 .2"/>
    </asset>
    <worldbody>
      <body>
        <geom type="box" size=".25 .25 .25"/>
        <geom name="sensor_geom" type="mesh" mesh="sensor_mesh" euler="0 90 0"
              mass="0" contype="0" conaffinity="0"/>
      </body>
      <body name="slider" pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom type="box" size=".3 .3 .3"/>
      </body>
    </worldbody>
    <sensor>
      <tactile geom="sensor_geom" mesh="sensor_mesh"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Set sliding velocity along world X
  d->qvel[0] = 2.0;

  mj_forward(m.get(), d.get());

  int ntaxel = m->mesh_vertnum[0];
  ASSERT_EQ(ntaxel, 9);
  ASSERT_EQ(m->nsensordata, 27);

  // At least some taxels should be in contact and register penetration
  int in_contact = 0;
  mjtNum total_tangent_slip = 0;
  for (int j = 0; j < ntaxel; j++) {
    if (d->sensordata[0 * ntaxel + j] > 0) {
      in_contact++;
      total_tangent_slip +=
          d->sensordata[1 * ntaxel + j] + d->sensordata[2 * ntaxel + j];
    }
  }
  EXPECT_GT(in_contact, 0);
  EXPECT_GT(total_tangent_slip, 0.0);
}

// Test that self-geom contacts do not evaluate distance against the sensor
// itself.
TEST_F(SensorTest, TactileSelfGeomExclusion) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="sensor_mesh" builtin="sphere" params="0"/>
    </asset>
    <worldbody>
      <body>
        <geom name="sensor_geom" type="mesh" mesh="sensor_mesh"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="sensor_geom" geom2="sensor_geom"/>
    </contact>
    <sensor>
      <tactile geom="sensor_geom" mesh="sensor_mesh"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());

  // With self-geom exclusion, sensor readings must remain 0
  for (int i = 0; i < m->nsensordata; i++) {
    EXPECT_EQ(d->sensordata[i], 0.0);
  }
}

// Test that rotating bodies in contact produce tangential velocity via surface
// contact kinematics.
TEST_F(SensorTest, TactileSpinningContactVelocity) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag multiccd="enable"/>
    </option>
    <asset>
      <mesh name="sensor_mesh" builtin="wedge" params="3 3 45 45 0" scale=".2 .2 .2"/>
    </asset>
    <worldbody>
      <body>
        <geom type="box" size=".25 .25 .25"/>
        <geom name="sensor_geom" type="mesh" mesh="sensor_mesh"
              mass="0" contype="0" conaffinity="0"/>
      </body>
      <body name="spinner" pos="0 0 0">
        <joint type="hinge" axis="0 1 0"/>
        <geom type="sphere" size=".5"/>
      </body>
    </worldbody>
    <sensor>
      <tactile geom="sensor_geom" mesh="sensor_mesh"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Set angular velocity about Y axis (pure rotation, zero linear velocity at
  // body origin)
  d->qvel[0] = 10.0;

  mj_forward(m.get(), d.get());

  int ntaxel = m->mesh_vertnum[0];
  ASSERT_EQ(ntaxel, 9);
  ASSERT_EQ(m->nsensordata, 27);

  mjtNum total_tangent_slip = 0;
  for (int j = 0; j < ntaxel; j++) {
    total_tangent_slip +=
        d->sensordata[1 * ntaxel + j] + d->sensordata[2 * ntaxel + j];
  }
  EXPECT_GT(total_tangent_slip, 0.0);
}

// Test tactile sensor against a plugin-less SDF geom and a heightfield
TEST_F(SensorTest, TactileSdfAndHfieldPartner) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="slab" vertex="-.1 -.1 -.05  .1 -.1 -.05  -.1 .1 -.05
                                 .1 .1 -.05  -.1 -.1 .05  .1 -.1 .05
                                 -.1 .1 .05  .1 .1 .05"/>
      <mesh name="taxels" vertex="-.02 -.02 -.01  .02 -.02 -.01
                                   -.02 .02 -.01  .02 .02 -.01  0 0 .01"/>
      <hfield name="terrain" nrow="4" ncol="4" size=".5 .5 .02 .05"/>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="slab"/>
      <geom type="hfield" hfield="terrain" pos="1 0 0"/>
      <body pos="0 0 .055">
        <freejoint/>
        <geom name="pad1" type="box" size=".03 .03 .01"/>
      </body>
      <body pos="1 0 .005">
        <freejoint/>
        <geom name="pad2" type="box" size=".03 .03 .01"/>
      </body>
    </worldbody>
    <sensor>
      <tactile name="sdf" geom="pad1" mesh="taxels"/>
      <tactile name="hfield" geom="pad2" mesh="taxels"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // both pads are in contact
  int pad1 = mj_name2id(m.get(), mjOBJ_GEOM, "pad1");
  int pad2 = mj_name2id(m.get(), mjOBJ_GEOM, "pad2");
  int ncon1 = 0, ncon2 = 0;
  for (int i = 0; i < d->ncon; i++) {
    ncon1 += d->contact[i].geom[0] == pad1 || d->contact[i].geom[1] == pad1;
    ncon2 += d->contact[i].geom[0] == pad2 || d->contact[i].geom[1] == pad2;
  }
  ASSERT_GT(ncon1, 0);
  ASSERT_GT(ncon2, 0);

  // some taxels penetrate the sdf
  vector sdf = GetSensor(m.get(), d.get(), "sdf");
  EXPECT_GT(*std::max_element(sdf.begin(), sdf.begin() + 5), 0);

  // heightfield partner is skipped
  vector hfield = GetSensor(m.get(), d.get(), "hfield");
  for (mjtNum v : hfield) {
    EXPECT_EQ(v, 0);
  }
}

// Test that touch sensors on a box site and the same box as a mesh site agree
TEST_F(SensorTest, TouchMeshSite) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="zone" vertex="-.05 -.05 -.06  .05 -.05 -.06  -.05 .05 -.06
                                .05 .05 -.06  -.05 -.05 -.02  .05 -.05 -.02
                                -.05 .05 -.02  .05 .05 -.02"/>
    </asset>
    <worldbody>
      <geom type="plane" size="1 1 .1"/>
      <body pos="0 0 .049">
        <freejoint/>
        <geom type="sphere" size=".01" pos=".03 .03 -.04"/>
        <geom type="sphere" size=".01" pos="-.03 -.03 -.04"/>
        <geom type="sphere" size=".01" pos=".09 0 -.04"/>
        <site name="box" type="box" size=".05 .05 .02" pos="0 0 -.04"/>
        <site name="mesh" type="mesh" mesh="zone"/>
      </body>
    </worldbody>
    <sensor>
      <touch name="box" site="box"/>
      <touch name="mesh" site="mesh"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 3);

  // total normal force, the zone excludes one contact
  mjtNum total = 0;
  for (int i = 0; i < d->ncon; i++) {
    mjtNum f[6];
    mj_contactForce(m.get(), d.get(), i, f);
    total += f[0];
  }
  mjtNum box = GetSensor(m.get(), d.get(), "box")[0];
  mjtNum mesh = GetSensor(m.get(), d.get(), "mesh")[0];
  EXPECT_GT(box, 0);
  EXPECT_LT(box, total);
  EXPECT_NEAR(mesh, box, MjTol(1e-12, 1e-5));
}

// Test that contact and touch sensors work with Flex contacts.
TEST_F(SensorTest, FlexContactSensors) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 -9.81"/>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 10"/>
      <body name="parent" pos="0 0 0.005">
        <flexcomp name="soft" type="grid" dof="trilinear" cellcount="2 2 2"
                  count="7 8 9" radius="0.01" dim="3" mass="1"
                  spacing="0.05 0.05 0.05">
            <elasticity young="5e4" poisson="0.2"/>
            <contact selfcollide="none"/>
        </flexcomp>
      </body>
      <site name="floor_site" type="box" size="1 1 0.01" pos="0 0 0"/>
    </worldbody>
    <sensor>
      <contact name="flex_contact_subtree" subtree1="parent"/>
      <contact name="flex_contact_body" body1="parent"/>
      <contact name="flex_vel" geom1="floor" subtree2="parent" data="linvel angvel"/>
      <touch name="floor_touch" site="floor_site"/>
    </sensor>
  </mujoco>
  )";

  char error[1024] = {0};
  EXPECT_CALL(mock_warning_handler, Warn(testing::HasSubstr("is not rigid")))
      .WillOnce(testing::Return());
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  m->opt.cone = mjCONE_ELLIPTIC;
  mj_step(m.get(), d.get());
  mj_forward(m.get(), d.get());

  // We expect at least one contact between the flex and the floor
  ASSERT_GT(d->ncon, 0) << "No contacts generated";

  // Check the contact sensor "flex_contact_subtree"
  vector flex_contact_subtree =
      GetSensor(m.get(), d.get(), "flex_contact_subtree");
  EXPECT_GT(flex_contact_subtree[0], 0)
      << "Flex contact sensor (subtree) did not detect any contacts";

  // Check the contact sensor "flex_contact_body"
  vector flex_contact_body = GetSensor(m.get(), d.get(), "flex_contact_body");
  EXPECT_EQ(flex_contact_body[0], 0)
      << "Flex contact sensor (body) should not match contacts on child bodies";

  // Check flex contact velocity against solver constraint velocity
  const mjContact& con = d->contact[0];
  const mjtNum* efc_vel = d->efc_vel + con.efc_address;
  vector flex_vel = GetSensor(m.get(), d.get(), "flex_vel");
  EXPECT_THAT(vector<mjtNum>(flex_vel.begin(), flex_vel.begin() + con.dim),
              Pointwise(MjNear(1e-12, 1e-5),
                        vector<mjtNum>(efc_vel, efc_vel + con.dim)));

  // Check the touch sensor "floor_touch"
  vector floor_touch = GetSensor(m.get(), d.get(), "floor_touch");
  EXPECT_GT(floor_touch[0], 0.0)
      << "Floor touch sensor did not detect any force";
}

// sleeping sensor with delay keeps draining its history buffer
TEST_F(SensorTest, SleepingDelayedSensorDrainsHistory) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" delay="0.12" nsample="25"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // hold position at 10
  for (int step = 0; step < 10; ++step) {
    data->qpos[0] = 10.0;
    mj_step(model.get(), data.get());
  }

  // move to 0 at rest, step until the tree falls asleep
  data->qpos[0] = 0.0;
  data->qvel[0] = 0.0;
  for (int step = 0; step < 15; ++step) {
    mj_step(model.get(), data.get());
  }
  ASSERT_EQ(data->tree_awake[0], 0);

  // advance while asleep: delayed reading must drain to 0, not stay at 10
  for (int step = 0; step < 15; ++step) {
    mj_step(model.get(), data.get());
  }
  EXPECT_NEAR(data->sensordata[0], 0.0, MjTol(1e-10, 1e-5));
}

// sleeping sensor with interval keeps sampling
TEST_F(SensorTest, SleepingIntervalSensorSamples) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body>
        <joint name="slide" type="slide"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="slide" interval="0.3 0" nsample="5"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // hold position at 10, sampled at t=0
  for (int step = 0; step < 10; ++step) {
    data->qpos[0] = 10.0;
    mj_step(model.get(), data.get());
  }

  // move to 0 at rest, step until the tree falls asleep
  data->qpos[0] = 0.0;
  data->qvel[0] = 0.0;
  for (int step = 0; step < 15; ++step) {
    mj_step(model.get(), data.get());
  }
  ASSERT_EQ(data->tree_awake[0], 0);

  // advance past the t=0.3 sample while asleep: reading must update to 0
  for (int step = 0; step < 15; ++step) {
    mj_step(model.get(), data.get());
  }
  EXPECT_EQ(data->tree_awake[0], 0);
  EXPECT_NEAR(data->sensordata[0], 0.0, MjTol(1e-10, 1e-5));
}

// potential energy includes joint and tendon springs of sleeping trees
TEST_F(SensorTest, EnergyPosIncludesSleepingSprings) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 -10">
      <flag sleep="enable" energy="enable"/>
    </option>
    <worldbody>
      <body name="b1">
        <joint name="j1" type="slide" axis="0 0 1" stiffness="5" springref="1"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body name="b2" pos="2 0 0">
        <joint name="j2" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed stiffness="5" springlength="1">
        <joint joint="j1" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // at qpos=0 b1 is in equilibrium: gravity (-10) balanced by joint spring (+5)
  // and tendon spring (+5), storing 0.5*5*1^2 + 0.5*5*1^2 = 5
  d->qvel[1] = 1.0;  // keep b2 awake
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->body_awake[1], mjS_AWAKE);
  EXPECT_NEAR(d->energy[0], 5.0, MjTol(1e-7, 1e-4));

  // step until b1 falls asleep, energy must be unchanged
  for (int i = 0; i < 20; i++) {
    mj_step(m.get(), d.get());
  }
  ASSERT_EQ(d->body_awake[1], mjS_ASLEEP);
  ASSERT_EQ(d->body_awake[2], mjS_AWAKE);
  EXPECT_NEAR(d->energy[0], 5.0, MjTol(1e-7, 1e-4));
}

TEST_F(SensorTest, SiteDistanceNormalFromto) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="unit_box" vertex="0 0 0  0.2 0 0  0 0.2 0  0.2 0.2 0
                                    0 0 0.2  0.2 0 0.2  0 0.2 0.2  0.2 0.2 0.2"/>
    </asset>
    <worldbody>
      <geom name="plane" type="plane" size="1 1 1"/>
      <geom name="sphere_g" type="sphere" pos="0 0 1" size="0.2"/>
      <site name="sphere_s" type="sphere" pos="1 0 1" size="0.3"/>
      <site name="box_s" type="box" pos="0.15 0 1" size="0.1 0.1 0.1"/>
      <site name="mesh_s" type="mesh" mesh="unit_box" pos="0 2 0"/>
      <geom name="near_mesh" type="sphere" pos="0.1 2.4 0.1" size="0.1"/>
      <site name="pen_plane_s" type="sphere" pos="0 -2 0.1" size="0.25"/>
      <body name="pair_body" pos="0 0 1">
        <geom name="far_g" type="sphere" pos="-2 0 0" size="0.1"/>
        <geom name="close_g" type="sphere" pos="0.4 0 0" size="0.1"/>
      </body>
    </worldbody>
    <sensor>
      <!-- separated geom-site and site-geom -->
      <distance name="d_gs" geom1="sphere_g" site2="sphere_s" cutoff="2"/>
      <normal   name="n_gs" geom1="sphere_g" site2="sphere_s" cutoff="2"/>
      <fromto   name="f_gs" geom1="sphere_g" site2="sphere_s" cutoff="2"/>
      <distance name="d_sg" site1="sphere_s" geom2="sphere_g" cutoff="2"/>
      <normal   name="n_sg" site1="sphere_s" geom2="sphere_g" cutoff="2"/>
      <!-- overlapping geom-site with cutoff=0 (reports negative penetration) -->
      <distance name="d_overlap" geom1="sphere_g" site2="box_s" cutoff="0"/>
      <normal   name="n_overlap" geom1="sphere_g" site2="box_s" cutoff="0"/>
      <!-- separated beyond cutoff -->
      <distance name="d_far" geom1="sphere_g" site2="sphere_s" cutoff="0.2"/>
      <normal   name="n_far" geom1="sphere_g" site2="sphere_s" cutoff="0.2"/>
      <fromto   name="f_far" geom1="sphere_g" site2="sphere_s" cutoff="0.2"/>
      <!-- body-site picks closest geom in body -->
      <distance name="d_bs" body1="pair_body" site2="sphere_s" cutoff="2"/>
      <!-- site-site -->
      <distance name="d_ss" site1="box_s" site2="sphere_s" cutoff="2"/>
      <!-- geom vs mesh site (mesh vertices span [0, 0.2]^3 -> y in [2.0, 2.2]) -->
      <distance name="d_mesh" geom1="near_mesh" site2="mesh_s" cutoff="2"/>
      <fromto   name="f_mesh" geom1="near_mesh" site2="mesh_s" cutoff="2"/>
      <!-- plane vs separated site (both orders) -->
      <distance name="d_ps" geom1="plane" site2="sphere_s" cutoff="2"/>
      <normal   name="n_ps" geom1="plane" site2="sphere_s" cutoff="2"/>
      <fromto   name="f_ps" geom1="plane" site2="sphere_s" cutoff="2"/>
      <distance name="d_sp" site1="sphere_s" geom2="plane" cutoff="2"/>
      <normal   name="n_sp" site1="sphere_s" geom2="plane" cutoff="2"/>
      <!-- plane vs penetrating site (dist = -0.15) -->
      <distance name="d_ps_pen" geom1="plane" site2="pen_plane_s" cutoff="0"/>
      <normal   name="n_ps_pen" geom1="plane" site2="pen_plane_s" cutoff="0"/>
      <fromto   name="f_ps_pen" geom1="plane" site2="pen_plane_s" cutoff="0"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model_ptr = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model_ptr.get(), NotNull()) << error;
  MjDataPtr data_ptr = MakeData(model_ptr);
  mjModel* m = model_ptr.get();
  mjData* d = data_ptr.get();
  mj_forward(m, d);

  auto by_name = [&](const char* name) {
    int id = mj_name2id(m, mjOBJ_SENSOR, name);
    EXPECT_GE(id, 0) << name;
    return GetSensor(m, d, id);
  };

  mjtNum tol = MjTol(1e-6, 1e-4);
  // sphere_g (x=0, r=0.2) to sphere_s (x=1, r=0.3): dist = 0.5
  EXPECT_NEAR(by_name("d_gs")[0], 0.5, tol);
  EXPECT_THAT(by_name("n_gs"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{1, 0, 0}));
  EXPECT_THAT(by_name("f_gs"), Pointwise(MjNear(1e-6, 1e-4),
                                         vector<mjtNum>{0.2, 0, 1, 0.7, 0, 1}));
  EXPECT_NEAR(by_name("d_sg")[0], 0.5, tol);
  EXPECT_THAT(by_name("n_sg"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{-1, 0, 0}));

  // sphere_g (x in [-0.2, 0.2]) vs box_s (x in [0.05, 0.25]): -0.15
  EXPECT_NEAR(by_name("d_overlap")[0], -0.15, tol);
  EXPECT_THAT(by_name("n_overlap"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{-1, 0, 0}));

  // separated beyond cutoff=0.2
  EXPECT_NEAR(by_name("d_far")[0], 0.2, tol);
  EXPECT_THAT(by_name("n_far"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{0, 0, 0}));
  EXPECT_THAT(by_name("f_far"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{0, 0, 0, 0, 0, 0}));

  // pair_body close_g (x=0.4, r=0.1) to sphere_s (x=1.0, r=0.3): dist = 0.2
  EXPECT_NEAR(by_name("d_bs")[0], 0.2, tol);

  // box_s (x_max=0.25) to sphere_s (x_min=0.7): dist = 0.45
  EXPECT_NEAR(by_name("d_ss")[0], 0.45, tol);

  // near_mesh (y=2.4, r=0.1 -> y_min=2.3) to mesh_s (y_max=2.2): dist = 0.1
  EXPECT_NEAR(by_name("d_mesh")[0], 0.1, tol);
  EXPECT_THAT(by_name("f_mesh"),
              Pointwise(MjNear(1e-5, 1e-4),
                        vector<mjtNum>{0.1, 2.3, 0.1, 0.1, 2.2, 0.1}));

  // plane (z=0) to sphere_s (z=1, r=0.3): dist = 0.7
  EXPECT_NEAR(by_name("d_ps")[0], 0.7, tol);
  EXPECT_THAT(by_name("n_ps"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{0, 0, 1}));
  EXPECT_THAT(by_name("f_ps"), Pointwise(MjNear(1e-6, 1e-4),
                                         vector<mjtNum>{1, 0, 0, 1, 0, 0.7}));
  EXPECT_NEAR(by_name("d_sp")[0], 0.7, tol);
  EXPECT_THAT(by_name("n_sp"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{0, 0, -1}));

  // plane (z=0) to pen_plane_s (z=0.1, r=0.25 -> z_min=-0.15): dist = -0.15
  EXPECT_NEAR(by_name("d_ps_pen")[0], -0.15, tol);
  EXPECT_THAT(by_name("n_ps_pen"),
              Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{0, 0, -1}));
  EXPECT_THAT(
      by_name("f_ps_pen"),
      Pointwise(MjNear(1e-6, 1e-4), vector<mjtNum>{0, -2, 0, 0, -2, -0.15}));

  // XML write/read round-trip preserves site1/site2 attributes and readings
  mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
  ASSERT_THAT(spec, NotNull()) << error;
  mjModel* compiled = mj_compile(spec, nullptr);
  ASSERT_THAT(compiled, NotNull()) << mjs_getError(spec);
  int xml_size = mj_saveXMLString(spec, nullptr, 0, error, sizeof(error));
  ASSERT_GT(xml_size, 0) << error;
  string saved(xml_size + 1, '\0');
  ASSERT_GE(
      mj_saveXMLString(spec, saved.data(), saved.size(), error, sizeof(error)),
      0)
      << error;
  mj_deleteModel(compiled);
  mj_deleteSpec(spec);

  MjModelPtr reloaded =
      LoadModelFromString(saved.c_str(), error, sizeof(error));
  ASSERT_THAT(reloaded.get(), NotNull()) << error;
  MjDataPtr reloaded_data = MakeData(reloaded);
  mj_forward(reloaded.get(), reloaded_data.get());
  EXPECT_EQ(reloaded->nsensordata, m->nsensordata);
  for (int i = 0; i < m->nsensordata; ++i) {
    EXPECT_NEAR(reloaded_data->sensordata[i], d->sensordata[i], tol);
  }
}

TEST_F(SensorTest, BadSiteDistanceSensor) {
  static constexpr char same_site_xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s1" size="0.1"/>
    </worldbody>
    <sensor>
      <distance site1="s1" site2="s1"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  EXPECT_THAT(LoadModelFromString(same_site_xml, error, sizeof(error)),
              IsNull());
  EXPECT_THAT(error, HasSubstr("must be different"));

  static constexpr char duplicate_attr_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="g1" size="0.1"/>
      <site name="s1" size="0.1"/>
      <site name="s2" size="0.1"/>
    </worldbody>
    <sensor>
      <distance geom1="g1" site1="s1" site2="s2"/>
    </sensor>
  </mujoco>
  )";
  EXPECT_THAT(LoadModelFromString(duplicate_attr_xml, error, sizeof(error)),
              IsNull());

  // SDF geom paired with a site is rejected at compile time
  static constexpr char sdf_geom_xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="m" builtin="sphere" params="0"/>
    </asset>
    <worldbody>
      <geom name="sdf_g" type="sdf" mesh="m"/>
      <site name="s1" size="0.1"/>
    </worldbody>
    <sensor>
      <distance geom1="sdf_g" site2="s1"/>
    </sensor>
  </mujoco>
  )";
  EXPECT_THAT(LoadModelFromString(sdf_geom_xml, error, sizeof(error)),
              IsNull());
  EXPECT_THAT(error, HasSubstr("SDF"));

  // body containing an SDF geom paired with a site is rejected
  static constexpr char sdf_body_xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="m" builtin="sphere" params="0"/>
    </asset>
    <worldbody>
      <body name="b1">
        <geom name="sdf_g" type="sdf" mesh="m"/>
      </body>
      <site name="s1" size="0.1"/>
    </worldbody>
    <sensor>
      <distance body1="b1" site2="s1"/>
    </sensor>
  </mujoco>
  )";
  EXPECT_THAT(LoadModelFromString(sdf_body_xml, error, sizeof(error)),
              IsNull());
  EXPECT_THAT(error, HasSubstr("SDF"));

  // body containing an hfield geom paired with a site is rejected
  static constexpr char hfield_body_xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <body name="b1">
        <geom name="hf_g" type="hfield" hfield="hf"/>
      </body>
      <site name="s1" size="0.1"/>
    </worldbody>
    <sensor>
      <distance body1="b1" site2="s1"/>
    </sensor>
  </mujoco>
  )";
  EXPECT_THAT(LoadModelFromString(hfield_body_xml, error, sizeof(error)),
              IsNull());
  EXPECT_THAT(error, HasSubstr("height fields"));

  // non-compact-convex site (e.g. type=mjGEOM_SDF via mjSpec) is rejected
  mjSpec* spec = mj_makeSpec();
  mjsBody* world = mjs_findBody(spec, "world");
  mjsSite* bad_site = mjs_addSite(world, nullptr);
  mjs_setName(bad_site->element, "bad_site");
  bad_site->type = mjGEOM_SDF;
  mjsGeom* g = mjs_addGeom(world, nullptr);
  mjs_setName(g->element, "g1");
  g->size[0] = 0.1;
  mjsSensor* sensor = mjs_addSensor(spec);
  sensor->type = mjSENS_GEOMDIST;
  sensor->objtype = mjOBJ_GEOM;
  mjs_setString(sensor->objname, "g1");
  sensor->reftype = mjOBJ_SITE;
  mjs_setString(sensor->refname, "bad_site");
  EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
  EXPECT_THAT(mjs_getError(spec), HasSubstr("not allowed in site"));
  mj_deleteSpec(spec);
}

}  // namespace
}  // namespace mujoco
