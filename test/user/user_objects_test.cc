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

// Tests for user/user_objects.cc.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

const double kInertiaTol = MjTol(1e-6, 1e-6);

using std::string;
using ::testing::ElementsAre;
using ::testing::HasSubstr;
using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::Pointwise;

// -------------------- test OS filesystem fallback ----------------------------

using VfsTest = MujocoTest;

TEST_F(VfsTest, HFieldPngWithVFS) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hfield" file="unknown_file.png" size="0.5 0.5 1 0.1"/>
    </asset>

    <worldbody>
      <geom type="hfield" hfield="hfield" pos="-.4 .6 .05"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should fallback to OS filesystem
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("Error opening file"));
  mj_deleteVFS(vfs.get());
}

TEST_F(VfsTest, HFieldCustomWithVFS) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hfield" file="unknown_file" size="0.5 0.5 1 0.1"/>
    </asset>

    <worldbody>
      <geom type="hfield" hfield="hfield" pos="-.4 .6 .05"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should fallback to OS filesystem
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("Error opening file"));
  mj_deleteVFS(vfs.get());
}

TEST_F(VfsTest, TexturePngWithVFS) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="texture" file="unknown_file.png" type="2d"/>
      <material name="material" texture="texture"/>
    </asset>

    <worldbody>
      <geom type="plane" material="material" size="4 4 4"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should fallback to OS filesystem
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("Error opening file"));
  mj_deleteVFS(vfs.get());
}

// ------------------------ test content_type attribute ------------------------

using ContentTypeTest = MujocoTest;

TEST_F(ContentTypeTest, HFieldPngWithContentType) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hfield" content_type="image/png"
              file="some_file.png" size="0.5 0.5 1 0.1"/>
    </asset>

    <worldbody>
      <geom type="hfield" hfield="hfield" pos="-.4 .6 .05"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should try loading the file
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("Error opening file"));
  mj_deleteVFS(vfs.get());
}

TEST_F(ContentTypeTest, HFieldCustomWithContentType) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hfield" content_type="image/vnd.mujoco.hfield"
              file="some_file" size="0.5 0.5 1 0.1"/>
    </asset>

    <worldbody>
      <geom type="hfield" hfield="hfield" pos="-.4 .6 .05"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should try loading the file
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("Error opening file"));
  mj_deleteVFS(vfs.get());
}

TEST_F(ContentTypeTest, HFieldWithContentTypeError) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hfield" content_type="image/jpeg"
              file="some_file" size="0.5 0.5 1 0.1"/>
    </asset>

    <worldbody>
      <geom type="hfield" hfield="hfield" pos="-.4 .6 .05"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should try loading the file
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("unsupported content type: 'image/jpeg'"));
  mj_deleteVFS(vfs.get());
}

TEST_F(ContentTypeTest, TexturePngWithContentType) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="texture" content_type="image/png" file="some_file" type="2d"/>
      <material name="material" texture="texture"/>
    </asset>

    <worldbody>
      <geom type="plane" material="material" size="4 4 4"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should try loading the file
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("Error opening file"));
  mj_deleteVFS(vfs.get());
}

TEST_F(ContentTypeTest, TextureWithContentTypeError) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="texture" content_type="image/jpeg"
              file="some_file" type="2d"/>
      <material name="material" texture="texture"/>
    </asset>

    <worldbody>
      <geom type="plane" material="material" size="4 4 4"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());

  // should try loading the file
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("unsupported content type: 'image/jpeg'"));
  mj_deleteVFS(vfs.get());
}

TEST_F(ContentTypeTest, TextureLoadPng) {
  static constexpr char filename[] = "tiny";
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture content_type="image/png" file="tiny" type="2d"/>
      <material name="material" texture="tiny"/>
    </asset>

    <worldbody>
      <geom type="plane" material="material" size="4 4 4"/>
    </worldbody>
  </mujoco>
  )";

  // tiny RGB 2 x 3 PNG file
  static constexpr unsigned char tiny[] = {
      0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00,
      0x0d, 0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00,
      0x00, 0x02, 0x08, 0x02, 0x00, 0x00, 0x00, 0x12, 0x16, 0xf1, 0x4d,
      0x00, 0x00, 0x00, 0x1c, 0x49, 0x44, 0x41, 0x54, 0x08, 0xd7, 0x63,
      0x78, 0xc1, 0xc0, 0xc0, 0xc0, 0xf0, 0xbf, 0xb8, 0xb8, 0x98, 0x81,
      0xe1, 0x3f, 0xc3, 0xff, 0xff, 0xff, 0xc5, 0xc4, 0xc4, 0x00, 0x46,
      0xd7, 0x07, 0x7f, 0xd2, 0x52, 0xa1, 0x41, 0x00, 0x00, 0x00, 0x00,
      0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};

  size_t tiny_sz = sizeof(tiny);

  char error[1024];
  size_t error_sz = 1024;

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());
  mj_addBufferVFS(vfs.get(), filename, tiny, tiny_sz);

  // loading the file should be successful
  MjModelPtr model = LoadModelFromString(xml, error, error_sz, vfs.get());
  EXPECT_THAT(model.get(), NotNull());
  mj_deleteVFS(vfs.get());
}

// ------------------------ test keyframes -------------------------------------

using KeyframeTest = MujocoTest;

constexpr char kKeyframePath[] = "user/testdata/keyframe.xml";

TEST_F(KeyframeTest, CheckValues) {
  const string xml_path = GetTestDataFilePath(kKeyframePath);
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, nullptr, 0);
  ASSERT_THAT(model, NotNull());
  EXPECT_EQ(model->nkey, 7);
  EXPECT_MJTNUM_EQ(model->key_time[0 * 1], 0.1);
  EXPECT_MJTNUM_EQ(model->key_qpos[1 * model->nq], 0.2);
  EXPECT_MJTNUM_EQ(model->key_qvel[2 * model->nv], 0.3);
  EXPECT_MJTNUM_EQ(model->key_act[3 * model->na], 0.4);
  EXPECT_THAT(AsVector(model->key_ctrl + 4 * model->nu, model->nu),
              ElementsAre(0.5, 0.6));
  EXPECT_THAT(AsVector(model->key_mpos + 3 * model->nmocap * 5, 3),
              ElementsAre(.1, .2, .3));
  EXPECT_THAT(AsVector(model->key_mquat + 4 * model->nmocap * 6, 4),
              ElementsAre(.5, .5, .5, .5));
  mj_deleteModel(model);
}

TEST_F(KeyframeTest, ResetDataKeyframe) {
  const string xml_path = GetTestDataFilePath(kKeyframePath);
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, nullptr, 0);
  ASSERT_THAT(model, NotNull());
  mjData* data = mj_makeData(model);

  mj_resetDataKeyframe(model, data, 0);
  EXPECT_MJTNUM_EQ(data->time, 0.1);

  mj_resetDataKeyframe(model, data, 1);
  EXPECT_MJTNUM_EQ(data->qpos[0], 0.2);

  mj_resetDataKeyframe(model, data, 2);
  EXPECT_MJTNUM_EQ(data->qvel[0], 0.3);

  mj_resetDataKeyframe(model, data, 3);
  EXPECT_MJTNUM_EQ(data->act[0], 0.4);

  mj_resetDataKeyframe(model, data, 4);
  EXPECT_MJTNUM_EQ(data->ctrl[0], 0.5);
  EXPECT_MJTNUM_EQ(data->ctrl[1], 0.6);

  mj_resetDataKeyframe(model, data, 5);
  EXPECT_THAT(AsVector(data->mocap_pos, 3), ElementsAre(.1, .2, .3));

  mj_resetDataKeyframe(model, data, 6);
  EXPECT_THAT(AsVector(data->mocap_quat, 4), ElementsAre(.5, .5, .5, .5));

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(KeyframeTest, ResetDataKeyframeAcceptsNegativeKeyframe) {
  const string xml_path = GetTestDataFilePath(kKeyframePath);
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, nullptr, 0);
  ASSERT_THAT(model, NotNull());
  mjData* data = mj_makeData(model);
  data->time = data->qpos[0] = data->qvel[0] = data->act[0] = data->ctrl[0] =
      data->mocap_pos[0] = data->mocap_quat[0] = 1337.0;

  mj_resetDataKeyframe(model, data, -1);

  EXPECT_EQ(data->time, 0.0);
  EXPECT_EQ(data->qpos[0], 0.0);
  EXPECT_EQ(data->qvel[0], 0.0);
  EXPECT_EQ(data->act[0], 0.0);
  EXPECT_EQ(data->ctrl[0], 0.0);
  EXPECT_EQ(data->mocap_pos[0], 0.0);
  EXPECT_EQ(data->mocap_quat[0], 1.0);

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(KeyframeTest, BadSize) {
  static constexpr char xml[] = R"(
  <mujoco>
    <keyframe>
      <key qpos="1"/>
    </keyframe>
  </mujoco>
  )";
  char error[1024];
  size_t error_sz = 1024;
  MjModelPtr model = LoadModelFromString(xml, error, error_sz);
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("invalid qpos size, expected 0, got 1"));
}

TEST_F(KeyframeTest, JointDefaultOverride) {
  static constexpr char xml[] = R"(
  <mujoco>
    <default>
      <default class="cubelet">
        <joint type="ball"/>
        <geom type="box" size=".1 .1 .05"/>
      </default>
    </default>
    <worldbody>
      <body name="cube" pos="0 0 1" childclass="cubelet">
        <freejoint/>
        <geom/>
        <body name="layer">
          <joint name="turn" type="hinge" axis="1 0 0"/>
          <geom pos="0 0 .2"/>
        </body>
      </body>
    </worldbody>
    <keyframe>
      <key qpos="0 0 1 1 0 0 0 0.5"/>
    </keyframe>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_EQ(model->nq, 8);
  EXPECT_MJTNUM_EQ(model->key_qpos[7], 0.5);
}

// a vector which is shorter than the model is completed with the default
// configuration, which for a free joint or a mocap body includes its frame
TEST_F(KeyframeTest, ShortVectorTakesDefaults) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="slider">
        <joint type="slide"/>
        <geom size=".1"/>
      </body>
      <body name="target" mocap="true"/>
      <frame pos="1 0 0" euler="0 0 90">
        <body name="floating" pos="0 0 1">
          <freejoint/>
          <geom size=".1"/>
        </body>
        <body name="marker" mocap="true" pos="0 0 2"/>
      </frame>
    </worldbody>
    <keyframe>
      <key name="short" qpos="0.5" mpos="3 4 5" mquat="0 1 0 0"/>
      <key name="default"/>
    </keyframe>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->nq, 8);
  ASSERT_EQ(model->nmocap, 2);

  // the free joint and the second mocap body are as in the default keyframe
  const mjtNum* qpos = model->key_qpos;
  const mjtNum* mpos = model->key_mpos;
  const mjtNum* mquat = model->key_mquat;
  EXPECT_EQ(AsVector(qpos + 1, 7), AsVector(qpos + 8 + 1, 7));
  EXPECT_EQ(AsVector(mpos + 3, 3), AsVector(mpos + 6 + 3, 3));
  EXPECT_EQ(AsVector(mquat + 4, 4), AsVector(mquat + 8 + 4, 4));
}

// ------------- test relative frame sensor compilation-------------------------

using RelativeFrameSensorParsingTest = MujocoTest;

TEST_F(RelativeFrameSensorParsingTest, RefTypeNotRequired) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="sensorized"/>
    </worldbody>
    <sensor>
      <framepos objtype="body" objname="sensorized"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml, 0, 0);
  ASSERT_THAT(model.get(), NotNull());
}

TEST_F(RelativeFrameSensorParsingTest, ReferenceBodyFound) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="reference"/>
      <body name="sensorized"/>
    </worldbody>
    <sensor>
      <framepos objtype="xbody" objname="sensorized"
                reftype="xbody" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml, 0, 0);
  ASSERT_THAT(model.get(), NotNull());
  ASSERT_EQ(model->sensor_reftype[0], mjOBJ_XBODY);
  ASSERT_EQ(model->sensor_refid[0], 1);
}

TEST_F(RelativeFrameSensorParsingTest, MissingRefname) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="reference"/>
      <body name="sensorized"/>
    </worldbody>
    <sensor>
      <framepos objtype="body" objname="sensorized"
                reftype="body" refname=""/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(error.data(), HasSubstr("missing name of reference frame"));
}

TEST_F(RelativeFrameSensorParsingTest, BadRefName) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="reference"/>
      <body name="sensorized"/>
    </worldbody>
    <sensor>
      <framepos objtype="body" objname="sensorized"
                reftype="body" refname="wrong_name"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(error.data(),
              HasSubstr("unrecognized name 'wrong_name' of object"));
  EXPECT_THAT(error.data(), HasSubstr("line 8"));
}

TEST_F(RelativeFrameSensorParsingTest, BadRefType) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <light name="reference"/>
      <body name="sensorized"/>
    </worldbody>
    <sensor>
      <framepos objtype="body" objname="sensorized"
                reftype="light" refname="reference"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(error.data(), HasSubstr("invalid keyword: 'light'"));
  EXPECT_THAT(error.data(), HasSubstr("line 8"));
}

TEST_F(RelativeFrameSensorParsingTest, BadObjName) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="a"/>
    </worldbody>
    <sensor>
      <framepos name="tom" objtype="site" objname="alessio" reftype="site" refname="a"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(),
              HasSubstr("unrecognized name 'alessio' of sensorized object"));
  EXPECT_THAT(error.data(), HasSubstr("name 'tom'"));
  EXPECT_THAT(error.data(), HasSubstr("line 7"));
}

TEST_F(RelativeFrameSensorParsingTest, BadObjRefName) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="a"/>
    </worldbody>
    <sensor>
      <framepos name="tom" objtype="site" objname="a" reftype="site" refname="alessio"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("unrecognized name 'alessio' of object"));
  EXPECT_THAT(error.data(), HasSubstr("name 'tom'"));
  EXPECT_THAT(error.data(), HasSubstr("line 7"));
}

// ------------- sensor compilation --------------------------------------------

using SensorTest = MujocoTest;
TEST_F(SensorTest, OjbtypeParsedButNotRequired) {
  static constexpr char xml[] = R"(
  <mujoco>
    <sensor>
      <user dim="3" needstage="vel" datatype="axis"/>
      <user dim="2" needstage="pos" objtype="body" objname="world"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml, 0, 0);
  ASSERT_THAT(model.get(), NotNull());
  EXPECT_EQ(model->sensor_datatype[0], mjDATATYPE_AXIS);
  EXPECT_EQ(model->sensor_objtype[0], mjOBJ_UNKNOWN);
  EXPECT_EQ(model->sensor_dim[0], 3);
  EXPECT_EQ(model->sensor_datatype[1], mjDATATYPE_REAL);
  EXPECT_EQ(model->sensor_objtype[1], mjOBJ_BODY);
  EXPECT_EQ(model->sensor_objid[1], 0);
}

TEST_F(SensorTest, NegativeIntervalError) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="j" interval="-1"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("negative interval"));
}

TEST_F(SensorTest, PositivePhaseError) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="j" interval="0.1 0.05"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("positive phase"));
}

TEST_F(SensorTest, DelayWithoutHistoryError) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="j" delay="0.1"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("delay > 0 without a history buffer"));
}

// ------------- test capsule inertias -----------------------------------------

static const char* const kCapsuleInertiaPath =
    "user/testdata/capsule_inertia.xml";

using MjCGeomTest = MujocoTest;

static constexpr int kSphereBodyId = 1, kCylinderBodyId = 2, kCapsuleBodyId = 3,
                     kCapsuleGeomId = 2;

TEST_F(MjCGeomTest, CapsuleMass) {
  const string xml_path = GetTestDataFilePath(kCapsuleInertiaPath);
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, 0, 0);
  // Mass of capsule should equal mass of cylinder + mass of sphere.
  mjtNum sphere_cylinder_mass =
      model->body_mass[kSphereBodyId] + model->body_mass[kCylinderBodyId];
  mjtNum capsule_mass = model->body_mass[kCapsuleBodyId];
  EXPECT_DOUBLE_EQ(sphere_cylinder_mass, capsule_mass);
  mj_deleteModel(model);
}

TEST_F(MjCGeomTest, CapsuleInertiaZ) {
  const string xml_path = GetTestDataFilePath(kCapsuleInertiaPath);
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, 0, 0);
  // z-inertia of capsule should equal sphere + cylinder z-inertia.
  mjtNum sphere_cylinder_z_inertia =
      model->body_inertia[3 * kSphereBodyId + 2] +
      model->body_inertia[3 * kCylinderBodyId + 2];
  mjtNum capsule_z_inertia = model->body_inertia[3 * kCapsuleBodyId + 2];
  EXPECT_DOUBLE_EQ(sphere_cylinder_z_inertia, capsule_z_inertia);
  mj_deleteModel(model);
}

TEST_F(MjCGeomTest, CapsuleInertiaX) {
  const string xml_path = GetTestDataFilePath(kCapsuleInertiaPath);
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, 0, 0);

  // The CoM of a solid hemisphere is 3/8*radius away from from the disk.
  mjtNum hs_com = model->geom_size[3 * kCapsuleGeomId] * 3 / 8;

  // The mass of the two hemispherical end-caps is just the mass of the sphere.
  mjtNum sphere_mass = model->body_mass[1];

  // x-inertia of capsule should equal sphere + cylinder x-inertias, with
  // corrections from shifting the hemispheres using parallel axis theorem.
  mjtNum sphere_cylinder_x_inertia = model->body_inertia[3 * kSphereBodyId] +
                                     model->body_inertia[3 * kCylinderBodyId];

  // Parallel axis-theorem #1: translate the hemispheres in to the origin.
  mjtNum translate_in = hs_com;
  sphere_cylinder_x_inertia -= sphere_mass * translate_in * translate_in;

  // Parallel axis-theorem #2: translate the hemispheres out to the end caps.
  mjtNum cylinder_half_length = model->geom_size[3 * kCapsuleGeomId + 1];
  mjtNum translate_out = cylinder_half_length + hs_com;
  sphere_cylinder_x_inertia += sphere_mass * translate_out * translate_out;

  // Compare native capsule inertia and computed inertia.
  mjtNum capsule_x_inertia = model->body_inertia[3 * kCapsuleBodyId];
  EXPECT_DOUBLE_EQ(sphere_cylinder_x_inertia, capsule_x_inertia);
  mj_deleteModel(model);
}

TEST_F(MjCGeomTest, ShellInertiaSphere) {
  if constexpr (sizeof(mjtNum) == sizeof(float)) {
    GTEST_SKIP() << "ShellInertia tests use radii differences of ~1e-8, which "
                    "vanish in float32 precision";
  }
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="sphere"size="1.5" shellinertia="true"/>
      </body>
      <body>
        <!-- mass is difference of body 4 and 3 masses -->
        <geom type="sphere" size="1.5" mass="28.274333953857422" shellinertia="true"/>
      </body>
      <body>
        <geom type="sphere" size="1.5" density="1e8"/>
      </body>
      <body>
        <geom type="sphere" size="1.50000001" density="1e8"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // radius
  mjtNum r = 1.5;
  mjtNum r2 = r * r;

  // body 1: shell inertia
  mjtNum mass1 = 4 * mjPI * r2 * 1000;  // surface area * surface density
  EXPECT_NEAR(m->body_mass[1], mass1, kInertiaTol);
  mjtNum I1 = 2 * mass1 * r2 / 3;
  EXPECT_NEAR(m->body_inertia[3], I1, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], I1, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], I1, kInertiaTol);

  // body 2: shell inertia, with specified mass
  mjtNum I2 = 2 * m->body_mass[2] * r2 / 3;
  EXPECT_NEAR(m->body_inertia[6], I2, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[7], I2, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[8], I2, kInertiaTol);

  mjtNum mass3 = m->body_mass[3];
  mjtNum mass4 = m->body_mass[4];
  EXPECT_MJTNUM_EQ(mass4 - mass3, m->body_mass[2]);

  // compute approximate shell inertia by subtracting inertias of massive bodies
  // with small radius difference
  mjtNum* inertia3 = m->body_inertia + 9;
  mjtNum* inertia4 = m->body_inertia + 12;
  mjtNum shell_inertia[3];
  mju_sub3(shell_inertia, inertia4, inertia3);
  EXPECT_NEAR(shell_inertia[0], m->body_inertia[6], kInertiaTol);
  EXPECT_NEAR(shell_inertia[1], m->body_inertia[7], kInertiaTol);
  EXPECT_NEAR(shell_inertia[2], m->body_inertia[8], kInertiaTol);
}

TEST_F(MjCGeomTest, ShellInertiaCapsule) {
  if constexpr (sizeof(mjtNum) == sizeof(float)) {
    GTEST_SKIP() << "ShellInertia tests use radii differences of ~1e-8, which "
                    "vanish in float32 precision";
  }
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="capsule" size="0.1 0.25" shellinertia="true"/>
      </body>
      <!-- mass is difference of body 4 and 3 masses -->
      <body>
        <geom type="capsule" size="0.1 0.25" mass="4.3982325" shellinertia="true"/>
      </body>
      <body>
        <geom type="capsule" size="0.1 0.25" density="1e8"/>
      </body>
      <body>
        <geom type="capsule" size="0.1000001 0.25" density="1e8"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // dimensions
  mjtNum r = 0.1;
  mjtNum r2 = r * r;
  mjtNum hh = 0.25;
  mjtNum h = 2 * hh;
  mjtNum h2 = h * h;

  // hemisphere
  mjtNum hs_com = r / 2;        // height of hemisphere center of mass
  mjtNum hs_pos = hh + hs_com;  // distance from origin to hemisphere com

  // surface area
  double Asphere = 4 * mjPI * r2;       // sphere
  double Acylinder = 2 * mjPI * r * h;  // cylinder
  double Atotal = Asphere + Acylinder;

  // body 1: shell inertia
  mjtNum mass1 = Atotal * 1000;  // surface area * surface density
  EXPECT_NEAR(m->body_mass[1], mass1, kInertiaTol);
  mjtNum mass1_sphere = mass1 * Asphere / Atotal;
  mjtNum mass1_cylinder = mass1 - mass1_sphere;
  double sphere1_inertia = 2 * mass1_sphere * r2 / 3;
  mjtNum I1x = mass1_cylinder * (6 * r2 + h2) / 12 + sphere1_inertia +
               mass1_sphere * (hs_pos * hs_pos - hs_com * hs_com);
  mjtNum I1z = mass1_cylinder * r2 + sphere1_inertia;
  EXPECT_NEAR(m->body_inertia[3], I1x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], I1x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], I1z, kInertiaTol);

  // body 2: shell inertia, with specified mass
  mjtNum mass2 = 4.3982325;
  EXPECT_NEAR(m->body_mass[2], mass2, kInertiaTol);
  EXPECT_FLOAT_EQ(m->body_mass[4] - m->body_mass[3], m->body_mass[2]);

  mjtNum mass2_sphere = mass2 * Asphere / Atotal;
  mjtNum mass2_cylinder = mass2 - mass2_sphere;
  double sphere2_inertia = 2 * mass2_sphere * r2 / 3;
  mjtNum I2x = mass2_cylinder * (6 * r2 + h2) / 12 + sphere2_inertia +
               mass2_sphere * (hs_pos * hs_pos - hs_com * hs_com);
  mjtNum I2z = mass2_cylinder * r2 + sphere2_inertia;
  EXPECT_NEAR(m->body_inertia[6], I2x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[7], I2x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[8], I2z, kInertiaTol);

  // compute approximate shell inertia by subtracting inertias of massive bodies
  // with small radius difference
  mjtNum* inertia3 = m->body_inertia + 9;
  mjtNum* inertia4 = m->body_inertia + 12;
  mjtNum shell_inertia[3];
  mju_sub3(shell_inertia, inertia4, inertia3);
  EXPECT_NEAR(shell_inertia[0], m->body_inertia[6], kInertiaTol);
  EXPECT_NEAR(shell_inertia[1], m->body_inertia[7], kInertiaTol);
  EXPECT_NEAR(shell_inertia[2], m->body_inertia[8], kInertiaTol);
}

TEST_F(MjCGeomTest, ShellInertiaCylinder) {
  if constexpr (sizeof(mjtNum) == sizeof(float)) {
    GTEST_SKIP() << "ShellInertia tests use radii differences of ~1e-8, which "
                    "vanish in float32 precision";
  }
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="cylinder" size="0.1 0.25" shellinertia="true"/>
      </body>
      <!-- mass is difference of body 4 and 3 masses -->
      <body>
        <geom type="cylinder" size="0.1 0.25" mass="3.7699139" shellinertia="true"/>
      </body>
      <body>
        <geom type="cylinder" size="0.1 0.25" density="1e8"/>
      </body>
      <body>
        <geom type="cylinder" size="0.1000001 0.2500001" density="1e8"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // dimensions
  mjtNum r = 0.1;
  mjtNum hh = 0.25;
  mjtNum r2 = r * r;
  mjtNum h = 2 * hh;
  mjtNum h2 = h * h;

  // surface area
  double Adisk = mjPI * r2;             // disk
  double Acylinder = 2 * mjPI * r * h;  // cylinder
  double Atotal = 2 * Adisk + Acylinder;

  // body 1: shell inertia
  mjtNum mass1 = Atotal * 1000;  // surface area * surface density
  EXPECT_NEAR(m->body_mass[1], mass1, kInertiaTol);
  mjtNum mass1_disk = mass1 * Adisk / Atotal;
  mjtNum mass1_cylinder = mass1 - 2 * mass1_disk;
  mjtNum I1x = mass1_cylinder * (6 * r2 + h2) / 12 +
               2 * (mass1_disk * r2 / 4 + mass1_disk * hh * hh);
  mjtNum I1z = mass1_cylinder * r2 + mass1_disk * r2;
  EXPECT_NEAR(m->body_inertia[3], I1x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], I1x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], I1z, kInertiaTol);

  // body 2: shell inertia, with specified mass
  mjtNum mass2 = 3.7699139;
  EXPECT_NEAR(m->body_mass[2], mass2, kInertiaTol);
  EXPECT_FLOAT_EQ(m->body_mass[4] - m->body_mass[3], m->body_mass[2]);

  mjtNum mass2_disk = mass2 * Adisk / Atotal;
  mjtNum mass2_cylinder = mass2 - 2 * mass2_disk;
  mjtNum I2x = mass2_cylinder * (6 * r2 + h2) / 12 +
               2 * (mass2_disk * r2 / 4 + mass2_disk * hh * hh);
  mjtNum I2z = mass2_cylinder * r2 + mass2_disk * r2;
  EXPECT_NEAR(m->body_inertia[6], I2x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[7], I2x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[8], I2z, kInertiaTol);

  // compute approximate shell inertia by subtracting inertias of massive bodies
  // with small radius difference
  mjtNum* inertia3 = m->body_inertia + 9;
  mjtNum* inertia4 = m->body_inertia + 12;
  mjtNum shell_inertia[3];
  mju_sub3(shell_inertia, inertia4, inertia3);
  EXPECT_NEAR(shell_inertia[0], m->body_inertia[6], kInertiaTol);
  EXPECT_NEAR(shell_inertia[1], m->body_inertia[7], kInertiaTol);
  EXPECT_NEAR(shell_inertia[2], m->body_inertia[8], kInertiaTol);
}

// mass, center of mass on the axis (from the apex) and moments of inertia about
// it (xx, zz) of a solid cone with base radius r, height h and density rho
static void ConeInertia(mjtNum r, mjtNum h, mjtNum rho, mjtNum* mass,
                        mjtNum* com, mjtNum inertia[2]) {
  *mass = rho * mjPI * r * r * h / 3;
  *com = 3 * h / 4;
  inertia[0] = *mass * (3 * r * r / 20 + 3 * h * h / 80);
  inertia[1] = 3 * *mass * r * r / 10;
}

TEST_F(MjCGeomTest, ConeInertia) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="cone" size="0.1 0.3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // base of radius 0.1 at z = -0.3, apex at z = 0.3
  mjtNum mass, com, inertia[2];
  ConeInertia(0.1, 0.6, 1000, &mass, &com, inertia);
  EXPECT_NEAR(m->body_mass[1], mass, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[3], 0, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[4], 0, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[5], 0.3 - com, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[3], inertia[0], kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], inertia[0], kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], inertia[1], kInertiaTol);
}

TEST_F(MjCGeomTest, FrustumInertia) {
  // frustum with radius 0.15 at z = -0.2 and 0.05 at z = 0.2, and the same
  // frustum given by fromto, along z and along x
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="cone" size="0.15 0.2 0.05"/>
      </body>
      <body>
        <geom type="cone" size="0.15 0.05" fromto="0 0 -0.2 0 0 0.2"/>
      </body>
      <body>
        <geom type="cone" size="0.05 0.15" fromto="0.2 0 0 -0.2 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // frustum is a cone with apex at z = 0.4 minus a cone with apex at z = 0.4
  // and base at z = 0.2
  mjtNum mass1, com1, inertia1[2], mass2, com2, inertia2[2];
  ConeInertia(0.15, 0.6, 1000, &mass1, &com1, inertia1);
  ConeInertia(0.05, 0.2, 1000, &mass2, &com2, inertia2);
  mjtNum mass = mass1 - mass2;
  mjtNum z1 = 0.4 - com1, z2 = 0.4 - com2;
  mjtNum com = (mass1 * z1 - mass2 * z2) / mass;
  mjtNum ixx = inertia1[0] + mass1 * (z1 - com) * (z1 - com) -
               inertia2[0] - mass2 * (z2 - com) * (z2 - com);
  mjtNum izz = inertia1[1] - inertia2[1];

  // body 1: frustum along z, the center of mass is towards the large end
  EXPECT_LT(com, 0);
  EXPECT_NEAR(m->body_mass[1], mass, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[5], com, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[3], ixx, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], ixx, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], izz, kInertiaTol);

  // body 2: the first radius is at the "from" point, the large end at z = -0.2
  EXPECT_NEAR(m->body_mass[2], mass, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[8], com, kInertiaTol);

  // body 3: along x, the large end at x = -0.2
  EXPECT_NEAR(m->body_mass[3], mass, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[9], com, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[10], 0, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[11], 0, kInertiaTol);
}

TEST_F(MjCGeomTest, ConeInertiaMultipleGeoms) {
  // body with two geoms: a cone and a sphere, the center of mass of the body
  // takes the offset of the center of mass of the cone into account
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="cone" size="0.1 0.3" pos="1 0 0"/>
        <geom type="sphere" size="0.1" pos="-1 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  mjtNum mass, com, inertia[2];
  ConeInertia(0.1, 0.6, 1000, &mass, &com, inertia);
  mjtNum sphere_mass = 1000 * 4 * mjPI * 0.001 / 3;
  mjtNum total = mass + sphere_mass;
  EXPECT_NEAR(m->body_mass[1], total, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[3], (mass - sphere_mass) / total, kInertiaTol);
  EXPECT_NEAR(m->body_ipos[5], mass * (0.3 - com) / total, kInertiaTol);
}

TEST_F(MjCGeomTest, ShellInertiaCone) {
  if constexpr (sizeof(mjtNum) == sizeof(float)) {
    GTEST_SKIP() << "ShellInertia tests use radii differences of ~1e-8, which "
                    "vanish in float32 precision";
  }

  // frustum with radius rb at z = -h and rt at z = h
  const mjtNum rb = 0.15, rt = 0.05, h = 0.2;

  // offset surface at distance eps: the round side moves out along its normal
  const mjtNum eps = 1e-7;
  const mjtNum b = (rt - rb) / (2 * h);
  const mjtNum c = eps * mju_sqrt(1 + b * b);
  char xml[1000];
  std::snprintf(xml, sizeof(xml), R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="cone" size="%.17g %.17g %.17g" shellinertia="true"/>
      </body>
      <body>
        <geom type="cone" size="%.17g %.17g %.17g" density="1e10"/>
      </body>
      <body>
        <geom type="cone" size="%.17g %.17g %.17g" density="1e10"/>
      </body>
    </worldbody>
  </mujoco>
  )", rb, h, rt, rb, h, rt, rb - b * eps + c, h + eps, rt + b * eps + c);
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // surface area
  mjtNum slant = mju_sqrt((rt - rb) * (rt - rb) + 4 * h * h);
  mjtNum area = mjPI * (rt * rt + rb * rb) + mjPI * (rt + rb) * slant;
  EXPECT_NEAR(m->body_mass[1], 1000 * area, kInertiaTol);

  // mass, center of mass and inertia of the shell are those of the difference
  // of the solids, of density 1e10 and thickness 1e-7 (surface density 1000),
  // up to the relative error of the thin-shell approximation
  const mjtNum tol = 1e-5;
  mjtNum mass = m->body_mass[3] - m->body_mass[2];
  EXPECT_NEAR(m->body_mass[1], mass, tol * mass);
  mjtNum com = (m->body_mass[3] * m->body_ipos[11] -
                m->body_mass[2] * m->body_ipos[8]) / mass;
  EXPECT_NEAR(m->body_ipos[5], com, tol * h);
  mjtNum d2 = m->body_ipos[8] - m->body_ipos[5];
  mjtNum d3 = m->body_ipos[11] - m->body_ipos[5];
  mjtNum ixx = m->body_inertia[9] + m->body_mass[3] * d3 * d3 -
               m->body_inertia[6] - m->body_mass[2] * d2 * d2;
  mjtNum izz = m->body_inertia[11] - m->body_inertia[8];
  EXPECT_NEAR(m->body_inertia[3], ixx, tol * ixx);
  EXPECT_NEAR(m->body_inertia[5], izz, tol * izz);
}

TEST_F(MjCGeomTest, ConeSize) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="cone" type="cone" size="0.1 0.2"/>
      <geom name="frustum" type="cone" size="0.1 0.2 0.05"/>
      <geom name="fromto1" type="cone" size="0.1" fromto="0 0 0 0 0 1"/>
      <geom name="fromto2" type="cone" size="0.1 0.05" fromto="0 0 0 0 0 1"/>
      <geom name="fromto_apex" type="cone" size="0 0.1" fromto="0 0 0 0 0 1"/>
      <geom name="fromto3" type="cone" size="0.1 0.05 0.3" fromto="0 0 0 0 0 1"/>
      <geom name="apex_down" type="cone" size="0 0.2 0.1"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // size: radius at -z, half-height, radius at +z (0 if not given)
  auto size = [&](int g) { return AsVector(m->geom_size + 3 * g, 3); };
  auto near = [](std::vector<mjtNum> v) {
    return Pointwise(MjNear(1e-12, 1e-6), v);
  };
  EXPECT_THAT(size(0), near({0.1, 0.2, 0}));
  EXPECT_THAT(size(1), near({0.1, 0.2, 0.05}));
  EXPECT_THAT(size(6), near({0, 0.2, 0.1}));

  // fromto: the +z end is at the "from" point, so the radius at "from" is the
  // radius at +z, and the radius at "to" (0 if not given) is the radius at -z
  EXPECT_THAT(size(2), near({0, 0.5, 0.1}));
  EXPECT_THAT(size(3), near({0.05, 0.5, 0.1}));
  EXPECT_THAT(size(4), near({0.1, 0.5, 0}));
  EXPECT_THAT(size(5), near({0.05, 0.5, 0.1}));
  mjtNum zaxis[3] = {0, 0, 1}, axis[3];
  mju_rotVecQuat(axis, zaxis, m->geom_quat + 8);
  EXPECT_NEAR(axis[2], -1, MjTol(1e-12, 1e-6));

  // bounding box and sphere take the larger radius
  EXPECT_THAT(AsVector(m->geom_aabb + 6 + 3, 3), near({0.1, 0.1, 0.2}));
  EXPECT_THAT(AsVector(m->geom_aabb + 36 + 3, 3), near({0.1, 0.1, 0.2}));
  EXPECT_NEAR(m->geom_rbound[6], mju_sqrt(0.1 * 0.1 + 0.2 * 0.2),
              MjTol(1e-12, 1e-6));
}

TEST_F(MjCGeomTest, ConeSizeErrors) {
  const char* sizes[] = {"0 0.2", "-0.1 0.2", "0.1 0.2 -0.1", "0.1 0"};
  const char* errors[] = {"size 0 or size 2 must be positive in cone",
                          "size 0 must be non-negative in cone",
                          "size 2 must be non-negative in cone",
                          "size 1 must be positive in cone"};
  for (int i = 0; i < 4; ++i) {
    char xml[200];
    std::snprintf(xml, sizeof(xml), R"(
    <mujoco>
      <worldbody>
        <geom type="cone" size="%s"/>
      </worldbody>
    </mujoco>
    )", sizes[i]);
    std::array<char, 1000> error;
    MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
    EXPECT_THAT(m.get(), IsNull()) << sizes[i];
    EXPECT_THAT(error.data(), HasSubstr(errors[i]));
  }

  // tendons cannot wrap around cones
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s1" pos="-1 0 0"/>
      <site name="s2" pos="1 0 0"/>
      <body>
        <freejoint/>
        <geom name="cone" type="cone" size="0.1 0.2"/>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="s1"/>
        <geom geom="cone"/>
        <site site="s2"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("is not sphere or cylinder"));
}

TEST_F(MjCGeomTest, ConeSite) {
  // a radius which is not given is 0, not the default size of sites
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site type="cone" size="0.1 0.2"/>
      <site type="cone" size="0.1 0.2 0.05"/>
      <site type="cone" size="0.1" fromto="0 0 0 0 0 1"/>
      <site type="cylinder" size="0.1 0.2"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  auto near = [](std::vector<mjtNum> v) {
    return Pointwise(MjNear(1e-12, 1e-6), v);
  };
  EXPECT_THAT(AsVector(m->site_size, 3), near({0.1, 0.2, 0}));
  EXPECT_THAT(AsVector(m->site_size + 3, 3), near({0.1, 0.2, 0.05}));
  EXPECT_THAT(AsVector(m->site_size + 6, 3), near({0, 0.5, 0.1}));
  EXPECT_THAT(AsVector(m->site_size + 9, 3), near({0.1, 0.2, 0.005}));
}

TEST_F(MjCGeomTest, ShellInertiaEllipsoid) {
  if constexpr (sizeof(mjtNum) == sizeof(float)) {
    GTEST_SKIP() << "ShellInertia tests use radii differences of ~1e-8, which "
                    "vanish in float32 precision";
  }
  // test special case of ellipsoid with dimensions: a = b = c
  // TODO(taylorhowell): add test for ellipsoid with dimensions: a != b != c
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="ellipsoid" size="0.1 0.1 0.1" shellinertia="true"/>
      </body>
      <body>
        <!-- mass is difference of body 4 and 3 masses -->
        <geom type="ellipsoid" size="0.1 0.1 0.1" mass="0.12566371" shellinertia="true"/>
      </body>
      <body>
        <geom type="ellipsoid" size="0.1 0.1 0.1" density="1e8"/>
      </body>
      <body>
        <geom type="ellipsoid" size="0.10000001 0.10000001 0.10000001" density="1e8"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // dimensions
  mjtNum r = 0.1;
  mjtNum r2 = r * r;

  // body 1: shell inertia
  mjtNum mass1 = 4 * mjPI * r2 * 1000;  // surface area * surface density
  EXPECT_NEAR(m->body_mass[1], mass1, kInertiaTol);
  mjtNum I1 = 2 * mass1 * r2 / 3;

  // note: increased tolerance, this is due to ellipsoid approximation
  EXPECT_NEAR(m->body_inertia[3], I1, 10 * kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], I1, 10 * kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], I1, 10 * kInertiaTol);

  // body 2: shell inertia, with specified mass
  mjtNum mass2 = 0.12566371;
  EXPECT_NEAR(m->body_mass[2], mass2, kInertiaTol);
  EXPECT_FLOAT_EQ(m->body_mass[4] - m->body_mass[3], m->body_mass[2]);

  mjtNum I2 = 2 * m->body_mass[2] * r2 / 3;
  EXPECT_NEAR(m->body_inertia[6], I2, 10 * kInertiaTol);
  EXPECT_NEAR(m->body_inertia[7], I2, 10 * kInertiaTol);
  EXPECT_NEAR(m->body_inertia[8], I2, 10 * kInertiaTol);

  // compute approximate shell inertia by subtracting inertias of massive bodies
  // with small radius difference
  mjtNum* inertia3 = m->body_inertia + 9;
  mjtNum* inertia4 = m->body_inertia + 12;
  mjtNum shell_inertia[3];
  mju_sub3(shell_inertia, inertia4, inertia3);
  EXPECT_NEAR(shell_inertia[0], m->body_inertia[6], 10 * kInertiaTol);
  EXPECT_NEAR(shell_inertia[1], m->body_inertia[7], 10 * kInertiaTol);
  EXPECT_NEAR(shell_inertia[2], m->body_inertia[8], 10 * kInertiaTol);
}

TEST_F(MjCGeomTest, ShellInertiaBox) {
  if constexpr (sizeof(mjtNum) == sizeof(float)) {
    GTEST_SKIP() << "ShellInertia tests use radii differences of ~1e-8, which "
                    "vanish in float32 precision";
  }
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="box" size="0.1 0.2 0.3" shellinertia="true"/>
      </body>
      <!-- mass is difference of body 4 and 3 masses -->
      <body>
        <geom type="box" size="0.1 0.2 0.3" mass="8.800005" shellinertia="true"/>
      </body>
      <body>
        <geom type="box" size="0.1 0.2 0.3" density="1e8"/>
      </body>
      <body>
        <geom type="box" size="0.1000001 0.2000001 0.3000001" density="1e8"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // dimensions
  mjtNum dx = 0.1;
  mjtNum dy = 0.2;
  mjtNum dz = 0.3;

  // length
  mjtNum lx = 2 * dx;
  mjtNum ly = 2 * dy;
  mjtNum lz = 2 * dz;

  // surface area
  double A0 = lx * ly;
  double A1 = ly * lz;
  double A2 = lz * lx;
  double Atotal = 2 * (A0 + A1 + A2);

  // body 1: shell inertia
  mjtNum mass1 = Atotal * 1000;  // surface area * surface density
  EXPECT_NEAR(m->body_mass[1], mass1, kInertiaTol);

  mjtNum mass1_0 = mass1 * A0 / Atotal;
  mjtNum mass1_1 = mass1 * A1 / Atotal;
  mjtNum mass1_2 = mass1 * A2 / Atotal;
  mjtNum I1x = 2 * (mass1_0 * ly * ly / 12 + mass1_0 * dz * dz +
                    mass1_1 * (ly * ly + lz * lz) / 12 +
                    mass1_2 * lz * lz / 12 + mass1_2 * dy * dy);
  mjtNum I1y =
      2 * (mass1_0 * lx * lx / 12 + mass1_0 * dz * dz + mass1_1 * lz * lz / 12 +
           mass1_1 * dx * dx + mass1_2 * (lx * lx + lz * lz) / 12);
  mjtNum I1z =
      2 * (mass1_0 * (lx * lx + ly * ly) / 12 + mass1_1 * ly * ly / 12 +
           mass1_1 * dx * dx + mass1_2 * lx * lx / 12 + mass1_2 * dy * dy);

  EXPECT_NEAR(m->body_inertia[3], I1x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[4], I1y, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[5], I1z, kInertiaTol);

  // body 2: shell inertia, with specified mass
  mjtNum mass2 = 8.800005;
  EXPECT_NEAR(m->body_mass[2], mass2, 1e-6);
  EXPECT_FLOAT_EQ(m->body_mass[4] - m->body_mass[3], m->body_mass[2]);

  mjtNum mass2_0 = mass2 * A0 / Atotal;
  mjtNum mass2_1 = mass2 * A1 / Atotal;
  mjtNum mass2_2 = mass2 * A2 / Atotal;
  mjtNum I2x = 2 * (mass2_0 * ly * ly / 12 + mass2_0 * dz * dz +
                    mass2_1 * (ly * ly + lz * lz) / 12 +
                    mass2_2 * lz * lz / 12 + mass2_2 * dy * dy);
  mjtNum I2y =
      2 * (mass2_0 * lx * lx / 12 + mass2_0 * dz * dz + mass2_1 * lz * lz / 12 +
           mass2_1 * dx * dx + mass2_2 * (lx * lx + lz * lz) / 12);
  mjtNum I2z =
      2 * (mass2_0 * (lx * lx + ly * ly) / 12 + mass2_1 * ly * ly / 12 +
           mass2_1 * dx * dx + mass2_2 * lx * lx / 12 + mass2_2 * dy * dy);

  EXPECT_NEAR(m->body_inertia[6], I2x, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[7], I2y, kInertiaTol);
  EXPECT_NEAR(m->body_inertia[8], I2z, kInertiaTol);

  // compute approximate shell inertia by subtracting inertias of massive bodies
  // with small radius difference
  mjtNum* inertia3 = m->body_inertia + 9;
  mjtNum* inertia4 = m->body_inertia + 12;
  mjtNum shell_inertia[3];
  mju_sub3(shell_inertia, inertia4, inertia3);
  EXPECT_NEAR(shell_inertia[0], m->body_inertia[6], kInertiaTol);
  EXPECT_NEAR(shell_inertia[1], m->body_inertia[7], kInertiaTol);
  EXPECT_NEAR(shell_inertia[2], m->body_inertia[8], kInertiaTol);
}

// ------------- test inertiagrouprange ----------------------------------------

TEST_F(MjCGeomTest, IgnoreGeomOutsideInertiagrouprange) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler inertiagrouprange="0 1"/>
    <worldbody>
      <body>
        <geom size="1" group="3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m = LoadModelFromString(xml, nullptr, 0);
  EXPECT_THAT(m->body_mass[1], 0);
}

TEST_F(MjCGeomTest, IgnoreBadGeomOutsideInertiagrouprange) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler inertiagrouprange="0 1"/>
    <asset>
      <mesh name="malformed_mesh"
        vertex="0 0 0  1 0 0  0 1 0  0 0 1"
        face="2 0 3  0 1 3  1 2 3  0 1 2" />
    </asset>
    <worldbody>
      <body>
        <geom type="mesh" mesh="malformed_mesh" group="3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m = LoadModelFromString(xml, nullptr, 0);
  EXPECT_THAT(m->body_mass[1], 0);
}

// ------------- test invalid size values --------------------------------------

TEST_F(MjCGeomTest, NanSize) {
  // even if the caller ignores warnings, models shouldn't compile with NaN
  // geom sizes
  mock_warning_handler.ExpectWarnings();
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="box" size="1 1 nan" mass="1" />
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1000> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), testing::IsNull());
  ASSERT_THAT(error.data(), HasSubstr("nan"));
  EXPECT_THAT(error.data(), HasSubstr("line 5"));
}

TEST_F(MjCGeomTest, BadMeshZeroMassDensityDoesntError) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="bad_mesh"
        vertex="0 0 0  1 0 0  0 1 0  0 0 1"
        face="0 2 1"  inertia="shell"/>
    </asset>
    <worldbody>
      <body>
        <geom type="mesh" mesh="bad_mesh" mass="0"/>
      </body>
      <body>
        <geom type="mesh" mesh="bad_mesh" density="0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_EQ(model->body_mass[1], 0);
  EXPECT_EQ(model->body_mass[2], 0);
}

using MjCSiteTest = MujocoTest;

TEST_F(MjCSiteTest, MeshSiteValid) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box_mesh" vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  0.1 0.1 -0.1  -0.1 0.1 -0.1  -0.1 -0.1 0.1  0.1 -0.1 0.1  0.1 0.1 0.1  -0.1 0.1 0.1"/>
    </asset>
    <worldbody>
      <body>
        <site name="mesh_site" type="mesh" mesh="box_mesh" pos="1 2 3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_EQ(model->site_type[0], mjGEOM_MESH);
  EXPECT_EQ(model->site_dataid[0], 0);
}

TEST_F(MjCSiteTest, MeshSiteMissingMesh) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <site name="mesh_site" type="mesh" mesh="nonexistent_mesh"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("not found in site"));
}

TEST_F(MjCSiteTest, MeshSiteFromtoDisallowed) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box_mesh" vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  0.1 0.1 -0.1  -0.1 0.1 -0.1  -0.1 -0.1 0.1  0.1 -0.1 0.1  0.1 0.1 0.1  -0.1 0.1 0.1"/>
    </asset>
    <worldbody>
      <body>
        <site name="mesh_site" type="mesh" mesh="box_mesh" fromto="0 0 0 1 1 1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(),
              HasSubstr("fromto requires capsule, cylinder, cone, box or ellipsoid"));
}

TEST_F(MjCSiteTest, NonMeshSiteWithMeshDisallowed) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box_mesh"
            vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  0.1 0.1 -0.1  -0.1 0.1 -0.1  -0.1 -0.1 0.1  0.1 -0.1 0.1  0.1 0.1 0.1  -0.1 0.1 0.1"/>
    </asset>
    <worldbody>
      <body>
        <site name="sphere_site" type="sphere" mesh="box_mesh" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(),
              HasSubstr("mesh can only be specified for mesh sites"));
}

TEST_F(MjCSiteTest, MeshSiteMaterialInheritance) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <material name="mat" rgba="1 0 0 1"/>
      <mesh name="box_mesh" material="mat"
            vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  0.1 0.1 -0.1  -0.1 0.1 -0.1  -0.1 -0.1 0.1  0.1 -0.1 0.1  0.1 0.1 0.1  -0.1 0.1 0.1"/>
    </asset>
    <worldbody>
      <body>
        <site name="mesh_site" type="mesh" mesh="box_mesh"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_EQ(model->site_matid[0], 0);
}

TEST_F(MjCSiteTest, DisallowedSiteTypes) {
  for (mjtGeom type : {mjGEOM_PLANE, mjGEOM_HFIELD, mjGEOM_SDF}) {
    mjSpec* spec = mj_makeSpec();
    mjsSite* site = mjs_addSite(mjs_findBody(spec, "world"), nullptr);
    site->type = type;
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec),
                HasSubstr("hfields, planes, and SDFs not allowed in site"));
    mj_deleteSpec(spec);
  }
}

TEST_F(MjCGeomTest, FittedPrimitiveHasNoMeshDataid) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="blob"
        vertex="0 0 .3  .2 0 0  0 .2 0  -.2 0 0  0 -.2 0  0 0 -.3"
        face="0 1 2  0 2 3  0 3 4  0 4 1  5 2 1  5 3 2  5 4 3  5 1 4"/>
    </asset>
    <worldbody>
      <body><geom type="sphere" mesh="blob"/></body>
      <body><geom type="capsule" mesh="blob"/></body>
      <body><geom type="ellipsoid" mesh="blob"/></body>
      <body><geom type="cylinder" mesh="blob"/></body>
      <body><geom type="box" mesh="blob"/></body>
      <body><geom type="mesh" mesh="blob"/></body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  ASSERT_EQ(model->ngeom, 6);

  // fitted primitives must not reference the mesh they were fitted to
  for (int i = 0; i < 5; i++) {
    EXPECT_NE(model->geom_type[i], mjGEOM_MESH);
    EXPECT_EQ(model->geom_dataid[i], -1) << "geom " << i;
  }

  // an actual mesh geom still references its mesh
  EXPECT_EQ(model->geom_type[5], mjGEOM_MESH);
  EXPECT_EQ(model->geom_dataid[5], 0);
}

// ------------- test joints --------------------------------------------------

using MjCJointTest = MujocoTest;

TEST_F(MjCJointTest, AlignFree) {
  const std::string xml_path =
      GetTestDataFilePath("user/testdata/freejoint.xml");
  std::array<char, 1024> err;
  mjSpec* s = mj_parseXML(xml_path.c_str(), nullptr, err.data(), err.size());
  ASSERT_THAT(s, NotNull()) << err.data();
  s->compiler.alignfree = 1;  // auto-aligned free joint
  MjModelPtr m(mj_compile(s, nullptr));
  ASSERT_THAT(m.get(), NotNull());

  // with alignfree the body has sameframe and simple and all dof are simple
  EXPECT_EQ(m->body_sameframe[1], 1);
  EXPECT_EQ(m->body_simple[1], 1);
  EXPECT_EQ(m->dof_simplenum[0], 6);

  // make unaligned model
  s->compiler.alignfree = 0;  // unaligned free joint
  MjModelPtr m_u(mj_compile(s, nullptr));
  ASSERT_THAT(m_u.get(), NotNull());

  // no sameframe or simple
  EXPECT_EQ(m_u->body_sameframe[1], 0);
  EXPECT_EQ(m_u->body_simple[1], 0);

  // make datas for both models
  MjDataPtr d = MakeData(m);
  MjDataPtr d_u = MakeData(m_u);

  // call mj_forward
  mj_forward(m.get(), d.get());
  mj_forward(m_u.get(), d_u.get());

  // expect x-frames (sensors) to match to very high precision
  double eps = MjTol(1e-10, 1e-6);
  EXPECT_THAT(
      AsVector(d->sensordata, m->nsensordata),
      Pointwise(MjNear(eps, eps), AsVector(d_u->sensordata, m->nsensordata)));

  // no frame sensors for lights, test separately
  EXPECT_THAT(AsVector(d->light_xpos, 3),
              Pointwise(MjNear(eps, eps), AsVector(d_u->light_xpos, 3)));
  EXPECT_THAT(AsVector(d->light_xdir, 3),
              Pointwise(MjNear(eps, eps), AsVector(d_u->light_xdir, 3)));

  // reduce timestep to 0.1ms and use RK4, simulate for 1 second
  m->opt.timestep = m_u->opt.timestep = 1e-4;
  m->opt.integrator = m_u->opt.integrator = mjINT_RK4;
  while (d->time < 1) {
    mj_step(m.get(), d.get());
    mj_step(m_u.get(), d_u.get());
  }

  // expect qpos to be significantly different, since the semantics are changed
  mj_markStack(d.get());
  int nq = m->nq;
  mjtNum* dqpos = mj_stackAllocNum(d.get(), nq);
  mju_sub(dqpos, d->qpos, d_u->qpos, nq);
  EXPECT_GT(mju_norm(dqpos, nq), 1.0);
  mj_freeStack(d.get());

  // expect x-frames to match to reasonable precision
  eps = MjTol(1e-5, 1e-2);
  EXPECT_THAT(
      AsVector(d->sensordata, m->nsensordata),
      Pointwise(MjNear(eps, eps), AsVector(d_u->sensordata, m->nsensordata)));
  EXPECT_THAT(AsVector(d->light_xpos, 3),
              Pointwise(MjNear(eps, eps), AsVector(d_u->light_xpos, 3)));
  EXPECT_THAT(AsVector(d->light_xdir, 3),
              Pointwise(MjNear(eps, eps), AsVector(d_u->light_xdir, 3)));

  mj_deleteSpec(s);
}

TEST_F(MjCJointTest, BodySimpleFalse) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="B1">
        <joint type="slide"/>
        <geom size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  constexpr char xml_nosimple[] = R"(
  <mujoco>
    <worldbody>
      <body name="B1" simple="false">
        <joint type="slide"/>
        <geom size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];

  // compile default model: body should be simple
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int b = mj_name2id(m.get(), mjOBJ_BODY, "B1");
  EXPECT_GT(m->body_simple[b], 0);
  EXPECT_GT(m->dof_simplenum[0], 0);

  // compile with simple="false": body should not be simple
  MjModelPtr m_ns = LoadModelFromString(xml_nosimple, error, sizeof(error));
  ASSERT_THAT(m_ns.get(), NotNull()) << error;
  EXPECT_EQ(m_ns->body_simple[b], 0);
  EXPECT_EQ(m_ns->dof_simplenum[0], 0);

  // forward kinematics should produce identical results
  MjDataPtr d = MakeData(m);
  MjDataPtr d_ns = MakeData(m_ns);
  d->qpos[0] = d_ns->qpos[0] = 0.5;
  mj_forward(m.get(), d.get());
  mj_forward(m_ns.get(), d_ns.get());
  EXPECT_THAT(d_ns->xpos[3 * b + 0], MjNear(d->xpos[3 * b + 0], 1e-10, 1e-6));
  EXPECT_THAT(d_ns->xpos[3 * b + 1], MjNear(d->xpos[3 * b + 1], 1e-10, 1e-6));
  EXPECT_THAT(d_ns->xpos[3 * b + 2], MjNear(d->xpos[3 * b + 2], 1e-10, 1e-6));
}

// sliders on the same axis are coupled by the mass of their body, which is then
// not simple
TEST_F(MjCJointTest, RepeatedSlideAxisDemotesSimpleBody) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint type="slide" axis="0 0 1" armature="1"/>
        <joint type="slide" axis="0 0 -1" armature="1"/>
        <geom size=".1" mass="1"/>
      </body>
      <body pos="1 0 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 0 1"/>
        <geom size=".1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_EQ(m->body_simple[1], 0);
  EXPECT_EQ(m->body_simple[2], 2);

  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // M = [[mass + armature, -mass], [-mass, mass + armature]]
  EXPECT_EQ(m->M_rownnz[1], 2);
  mjtNum* M = d->M + m->M_rowadr[1];
  EXPECT_THAT(M[0], MjNear(-1, 1e-14, 1e-6));
  EXPECT_THAT(M[1], MjNear(2, 1e-14, 1e-6));

  // free fall: the two sliders together accelerate by 2/3 of gravity
  mjtNum acc = d->qacc[0] - d->qacc[1];
  EXPECT_THAT(acc, MjNear(m->opt.gravity[2] * 2 / 3, 1e-14, 1e-5));
}

// the armature of a fixed tendon, or of an actuator on a tendon, couples the
// dofs of a body which is then not simple
TEST_F(MjCJointTest, TendonArmatureCouplingDemotesSimpleBody) {
  constexpr char xml_fixed[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j1" type="slide" axis="1 0 0"/>
        <joint name="j2" type="slide" axis="0 1 0"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t" armature="1.5">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";

  constexpr char xml_actuator[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j1" type="slide" axis="1 0 0"/>
        <joint name="j2" type="slide" axis="0 1 0"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="1"/>
      </fixed>
    </tendon>
    <actuator>
      <general tendon="t" gear="2" armature="0.5"/>
    </actuator>
  </mujoco>
  )";

  // off-diagonal entry: tendon armature, actuator armature times gear squared
  for (auto [xml, coupling] :
       {std::pair{xml_fixed, 1.5}, {xml_actuator, 2.0}}) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    EXPECT_EQ(m->body_simple[1], 0);
    EXPECT_EQ(m->dof_simplenum[0], 0);
    EXPECT_EQ(m->dof_simplenum[1], 0);
    EXPECT_EQ(m->M_rownnz[1], 2);

    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    mjtNum M[4];
    mj_fullM(m.get(), d.get(), M);
    EXPECT_THAT(M[1], MjNear(coupling, 1e-12, 1e-6));
    EXPECT_THAT(M[2], MjNear(coupling, 1e-12, 1e-6));
  }
}

// ------------- test height fields --------------------------------------------

using MjCHFieldTest = MujocoTest;

TEST_F(MjCHFieldTest, PngMap) {
  const string xml_path = GetTestDataFilePath("user/testdata/hfield_png.xml");
  std::array<char, 1024> error;
  mjModel* model =
      mj_loadXML(xml_path.c_str(), nullptr, error.data(), error.size());
  ASSERT_THAT(model, NotNull()) << error.data();
  EXPECT_EQ(model->nhfield, 1);
  EXPECT_EQ(model->geom_type[0], mjGEOM_HFIELD);
  EXPECT_GT(model->nhfielddata, 0);

  float min_hfield = 1e7;
  float max_hfield = -1e7;
  for (int i = 0; i < model->nhfielddata; i++) {
    float v = model->hfield_data[i];
    min_hfield = std::min(min_hfield, v);
    max_hfield = std::max(max_hfield, v);
  }
  EXPECT_EQ(min_hfield, 0) << "hfield should be normalised to [0, 1]";
  EXPECT_EQ(max_hfield, 1) << "hfield should be normalised to [0, 1]";

  mj_deleteModel(model);
}

TEST_F(MjCHFieldTest, OverflowUserdata) {
  mjSpec* spec = mj_makeSpec();
  mjsHField* hf = mjs_addHField(spec);
  mjs_setName(hf->element, "hf");
  hf->nrow = 1073741825;  // 1073741825 * 4 wraps to 4 in 32-bit int
  hf->ncol = 4;
  hf->size[0] = hf->size[1] = hf->size[2] = hf->size[3] = 1.0;
  const float elevation[4] = {0.0f, 1.0f, 2.0f, 3.0f};
  mjs_setFloat(hf->userdata, elevation, 4);

  EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
  EXPECT_THAT(mjs_getError(spec), HasSubstr("hfield nrow*ncol overflows int"));
  mj_deleteSpec(spec);
}

TEST_F(MjCHFieldTest, OverflowCustomFile) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" content_type="image/vnd.mujoco.hfield"
              file="bad.hfield" size="1 1 1 1"/>
    </asset>
  </mujoco>
  )";

  // 8-byte header (nrow=1073741825, ncol=4) + 4 floats = 24 bytes
  struct Payload {
    int dims[2];
    float data[4];
  } payload = {{1073741825, 4}, {0.0f, 1.0f, 2.0f, 3.0f}};

  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());
  ASSERT_EQ(mj_addBufferVFS(vfs.get(), "bad.hfield", &payload, sizeof(payload)),
            0);

  std::array<char, 1024> error;
  MjModelPtr model =
      LoadModelFromString(xml, error.data(), error.size(), vfs.get());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("hfield nrow*ncol overflows int"));
  mj_deleteVFS(vfs.get());
}

TEST_F(MjCHFieldTest, FromBuiltinTextures) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="grad_a" type="2d" builtin="gradient" width="7" height="5"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="grad_b" type="2d" builtin="gradient" width="7" height="5"
        rgb1="1 0.2 0.8" rgb2="0.1 0.9 0" mark="edge" markrgb="1 1 1"/>
      <texture name="grad_same" type="2d" builtin="gradient" width="7" height="5"
        rgb1="0.3 0.3 0.3" rgb2="0.3 0.3 0.3" mark="random" random="0.5"
        markrgb="1 0 0"/>
      <texture name="chk" type="2d" builtin="checker" width="5" height="3"/>
      <texture name="flt" type="2d" builtin="flat" width="5" height="3"
        rgb1="0.9 0.1 0.2"/>
      <hfield name="hf_grad_a" texture="grad_a" size="2 3 1 0.1"/>
      <hfield name="hf_grad_b" texture="grad_b" size="2 3 1 0.1"/>
      <hfield name="hf_grad_same" texture="grad_same" size="2 3 1 0.1"/>
      <hfield name="hf_chk" texture="chk" size="2 3 1 0.1"/>
      <hfield name="hf_flt" texture="flt" size="2 3 1 0.1"/>
    </asset>
    <worldbody>
      <geom name="g1" type="hfield" hfield="hf_grad_a"/>
      <frame scale="2 2 2">
        <geom name="g2" type="hfield" hfield="hf_grad_a"/>
      </frame>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();

  // gradient: asymmetric dims (nrow=5, ncol=7), center=0, corners=1, smooth
  // float32
  int id_a = mj_name2id(model.get(), mjOBJ_HFIELD, "hf_grad_a");
  int id_b = mj_name2id(model.get(), mjOBJ_HFIELD, "hf_grad_b");
  int id_same = mj_name2id(model.get(), mjOBJ_HFIELD, "hf_grad_same");
  ASSERT_GE(id_a, 0);
  ASSERT_GE(id_b, 0);
  ASSERT_GE(id_same, 0);
  EXPECT_EQ(model->hfield_nrow[id_a], 5);
  EXPECT_EQ(model->hfield_ncol[id_a], 7);
  const float* data_a = model->hfield_data + model->hfield_adr[id_a];
  const float* data_b = model->hfield_data + model->hfield_adr[id_b];
  const float* data_same = model->hfield_data + model->hfield_adr[id_same];
  EXPECT_FLOAT_EQ(data_a[2 * 7 + 3], 0.0f);  // center
  EXPECT_FLOAT_EQ(data_a[0], 1.0f);          // corner
  EXPECT_FLOAT_EQ(data_a[4 * 7 + 6], 1.0f);  // opposite corner
  EXPECT_FLOAT_EQ(data_a[1 * 7 + 3], 0.5f);  // interior (pos = 0)
  EXPECT_FLOAT_EQ(data_a[2 * 7 + 4],
                  static_cast<float>(0.5 * (1.0 - 1.0 / std::sqrt(5.0))));

  // RGB colors and marks must not affect scalar elevation
  for (int i = 0; i < 35; i++) {
    EXPECT_FLOAT_EQ(data_b[i], data_a[i]);
    EXPECT_FLOAT_EQ(data_same[i], data_a[i]);
  }

  // checker: odd 5x3 distinguishes bottom-to-top row flip from value inversion
  // and column reversal
  int id_chk = mj_name2id(model.get(), mjOBJ_HFIELD, "hf_chk");
  ASSERT_GE(id_chk, 0);
  EXPECT_EQ(model->hfield_nrow[id_chk], 3);
  EXPECT_EQ(model->hfield_ncol[id_chk], 5);
  const float* data_chk = model->hfield_data + model->hfield_adr[id_chk];
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 5; c++) {
      // image top-left (r_img < 1, c < 2) is 0; bottom-to-top flips r_img = 2-r
      bool img_top = (2 - r) < 1;
      float expected = (img_top != (c < 2)) ? 1.0f : 0.0f;
      EXPECT_FLOAT_EQ(data_chk[r * 5 + c], expected) << "r=" << r << " c=" << c;
    }
  }

  // flat: constant 0 with no NaN
  int id_flt = mj_name2id(model.get(), mjOBJ_HFIELD, "hf_flt");
  ASSERT_GE(id_flt, 0);
  EXPECT_EQ(model->hfield_nrow[id_flt], 3);
  EXPECT_EQ(model->hfield_ncol[id_flt], 5);
  const float* data_flt = model->hfield_data + model->hfield_adr[id_flt];
  for (int i = 0; i < 15; i++) {
    EXPECT_FLOAT_EQ(data_flt[i], 0.0f);
  }

  // scaled frame created a second compiled instance of hf_grad_a with scaled
  // size
  EXPECT_EQ(model->nhfield, 6);
  int g1 = mj_name2id(model.get(), mjOBJ_GEOM, "g1");
  int g2 = mj_name2id(model.get(), mjOBJ_GEOM, "g2");
  ASSERT_GE(g1, 0);
  ASSERT_GE(g2, 0);
  int inst_id = model->geom_dataid[g2];
  EXPECT_NE(inst_id, model->geom_dataid[g1]);
  EXPECT_MJTNUM_EQ(model->hfield_size[4 * inst_id + 0], 4.0);
  EXPECT_MJTNUM_EQ(model->hfield_size[4 * inst_id + 1], 6.0);
  const float* data_inst = model->hfield_data + model->hfield_adr[inst_id];
  for (int i = 0; i < 35; i++) {
    EXPECT_FLOAT_EQ(data_inst[i], data_a[i]);
  }
}

TEST_F(MjCHFieldTest, FromTextureErrors) {
  auto expect_xml_error = [](const char* xml, const char* substr,
                             mjVFS* vfs = nullptr) {
    std::array<char, 1024> error;
    MjModelPtr model =
        LoadModelFromString(xml, error.data(), error.size(), vfs);
    EXPECT_THAT(model.get(), IsNull());
    EXPECT_THAT(error.data(), HasSubstr(substr));
  };

  // missing texture
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <hfield name="hf" texture="missing" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "texture 'missing' not found in hfield");

  // non-2d texture (cube)
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="cube" type="cube" builtin="gradient" width="4"/>
      <hfield name="hf" texture="cube" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "must have type '2d'");

  // non-2d texture (skybox)
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="sky" type="skybox" builtin="gradient" width="4"/>
      <hfield name="hf" texture="sky" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "must have type '2d'");

  // non-builtin texture (file)
  static constexpr unsigned char png1x1[] = {
      0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d,
      0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
      0x08, 0x02, 0x00, 0x00, 0x00, 0x90, 0x77, 0x53, 0xde, 0x00, 0x00, 0x00,
      0x0c, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0xf8, 0xdf, 0xc0, 0x00,
      0x00, 0x04, 0x01, 0x01, 0x80, 0xfb, 0xd7, 0xcb, 0xf1, 0x00, 0x00, 0x00,
      0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());
  ASSERT_EQ(mj_addBufferVFS(vfs.get(), "img.png", png1x1, sizeof(png1x1)), 0);
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="img" type="2d" file="img.png"/>
      <hfield name="hf" texture="img" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "must be a builtin texture", vfs.get());
  mj_deleteVFS(vfs.get());

  // dimensions < 2
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="thin" type="2d" builtin="gradient" width="1" height="4"/>
      <hfield name="hf" texture="thin" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "hfield dimensions must be at least 2");

  // non-builtin texture (user buffer) via C spec API, including when builtin is
  // also set (buffer takes precedence over builtin in mjCTexture::Compile)
  for (mjtBuiltin builtin : {mjBUILTIN_NONE, mjBUILTIN_GRADIENT}) {
    mjSpec* spec = mj_makeSpec();
    mjsTexture* tex = mjs_addTexture(spec, nullptr);
    mjs_setName(tex->element, "buf");
    tex->type = mjTEXTURE_2D;
    tex->builtin = builtin;
    tex->width = 2;
    tex->height = 2;
    tex->nchannel = 3;
    std::vector<std::byte> px(12, std::byte{128});
    mjs_setBuffer(tex->data, px.data(), px.size());
    mjsHField* hf = mjs_addHField(spec);
    mjs_setName(hf->element, "hf");
    mjs_setString(hf->texture, "buf");
    hf->size[0] = hf->size[1] = hf->size[2] = hf->size[3] = 1.0;
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec), HasSubstr("must be a builtin texture"));
    mj_deleteSpec(spec);
  }

  // one-sided or too-small nrow/ncol with texture
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="grad" type="2d" builtin="gradient" width="8" height="8"/>
      <hfield name="hf" texture="grad" nrow="4" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "both nrow and ncol");
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="grad" type="2d" builtin="gradient" width="8" height="8"/>
      <hfield name="hf" texture="grad" ncol="4" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "both nrow and ncol");
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="grad" type="2d" builtin="gradient" width="8" height="8"/>
      <hfield name="hf" texture="grad" nrow="1" ncol="4" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "hfield dimensions must be at least 2");
  expect_xml_error(R"(
  <mujoco>
    <asset>
      <texture name="grad" type="2d" builtin="gradient" width="8" height="8"/>
      <hfield name="hf" texture="grad" nrow="-2" ncol="4" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )",
                   "hfield dimensions must be at least 2");

  // mutual exclusion and invalid nrow/ncol via C spec API
  for (int mode = 0; mode < 4; mode++) {
    mjSpec* spec = mj_makeSpec();
    mjsTexture* tex = mjs_addTexture(spec, nullptr);
    mjs_setName(tex->element, "grad");
    tex->type = mjTEXTURE_2D;
    tex->builtin = mjBUILTIN_GRADIENT;
    tex->width = 4;
    tex->height = 4;
    mjsHField* hf = mjs_addHField(spec);
    mjs_setName(hf->element, "hf");
    mjs_setString(hf->texture, "grad");
    hf->size[0] = hf->size[1] = hf->size[2] = hf->size[3] = 1.0;
    const char* expected = nullptr;
    if (mode == 0) {
      mjs_setString(hf->file, "dummy.png");
      expected = "both file and texture";
    } else if (mode == 1) {
      hf->nrow = 4;
      expected = "both nrow and ncol";
    } else if (mode == 2) {
      hf->nrow = 1;
      hf->ncol = 4;
      expected = "hfield dimensions must be at least 2";
    } else {
      const float elev[4] = {0, 1, 2, 3};
      mjs_setFloat(hf->userdata, elev, 4);
      expected = "from texture and manually";
    }
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec), HasSubstr(expected));
    mj_deleteSpec(spec);
  }
}

TEST_F(MjCHFieldTest, FromTextureExplicitSize) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="g_hi" type="2d" builtin="gradient" width="32" height="32"/>
      <texture name="g_lo" type="2d" builtin="gradient" width="7" height="5"/>
      <texture name="g_1x1" type="2d" builtin="gradient" width="1" height="1"/>
      <texture name="c_hi" type="2d" builtin="checker" width="32" height="32"/>
      <texture name="c_lo" type="2d" builtin="checker" width="6" height="4"/>
      <texture name="f_hi" type="2d" builtin="flat" width="16" height="16"/>
      <texture name="f_lo" type="2d" builtin="flat" width="5" height="4"/>
      <texture name="p_hi" type="2d" builtin="perlin" width="64" height="64"
        frequency="3 2" seed="7" params="4 0.5"/>
      <texture name="p_lo" type="2d" builtin="perlin" width="12" height="10"
        frequency="3 2" seed="7" params="4 0.5"/>
      <texture name="r_hi" type="2d" builtin="voronoi" width="32" height="32"
        frequency="2 3" seed="11" warp="0.2" power="1.4" levels="5"
        softness="0.2" invert="true"/>
      <texture name="r_lo" type="2d" builtin="voronoi" width="9" height="7"
        frequency="2 3" seed="11" warp="0.2" power="1.4" levels="5"
        softness="0.2" invert="true"/>
      <texture name="ci_hi" type="2d" builtin="checker" width="32" height="32"
        invert="true"/>
      <texture name="ci_lo" type="2d" builtin="checker" width="6" height="4"
        invert="true"/>
      <texture name="pyr_1x1" type="2d" builtin="pyramid" width="1" height="1"
        clip="0 0.75"/>
      <texture name="pyr_ref" type="2d" builtin="pyramid" width="9" height="9"
        clip="0 0.75"/>
      <hfield name="hf_g_sub" texture="g_hi" nrow="5" ncol="7"
        size="1 1 1 0.1"/>
      <hfield name="hf_g_ref" texture="g_lo" size="1 1 1 0.1"/>
      <hfield name="hf_g_same" texture="g_hi" nrow="32" ncol="32"
        size="1 1 1 0.1"/>
      <hfield name="hf_g_full" texture="g_hi" size="1 1 1 0.1"/>
      <hfield name="hf_g_up" texture="g_1x1" nrow="5" ncol="7"
        size="1 1 1 0.1"/>
      <hfield name="hf_c_sub" texture="c_hi" nrow="4" ncol="6"
        size="1 1 1 0.1"/>
      <hfield name="hf_c_ref" texture="c_lo" size="1 1 1 0.1"/>
      <hfield name="hf_f_sub" texture="f_hi" nrow="4" ncol="5"
        size="1 1 1 0.1"/>
      <hfield name="hf_f_ref" texture="f_lo" size="1 1 1 0.1"/>
      <hfield name="hf_p_sub" texture="p_hi" nrow="10" ncol="12"
        size="1 1 1 0.1"/>
      <hfield name="hf_p_ref" texture="p_lo" size="1 1 1 0.1"/>
      <hfield name="hf_p_same" texture="p_hi" nrow="64" ncol="64"
        size="1 1 1 0.1"/>
      <hfield name="hf_p_full" texture="p_hi" size="1 1 1 0.1"/>
      <hfield name="hf_r_sub" texture="r_hi" nrow="7" ncol="9"
        size="1 1 1 0.1"/>
      <hfield name="hf_r_ref" texture="r_lo" size="1 1 1 0.1"/>
      <hfield name="hf_ci_sub" texture="ci_hi" nrow="4" ncol="6"
        size="1 1 1 0.1"/>
      <hfield name="hf_ci_ref" texture="ci_lo" size="1 1 1 0.1"/>
      <hfield name="hf_pyr_up" texture="pyr_1x1" nrow="9" ncol="9"
        size="1 1 1 0.1"/>
      <hfield name="hf_pyr_ref" texture="pyr_ref" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  for (auto [sub, ref] : std::array<std::pair<const char*, const char*>, 10>{{
           {"hf_g_sub", "hf_g_ref"},
           {"hf_g_same", "hf_g_full"},
           {"hf_g_up", "hf_g_ref"},
           {"hf_c_sub", "hf_c_ref"},
           {"hf_f_sub", "hf_f_ref"},
           {"hf_p_sub", "hf_p_ref"},
           {"hf_p_same", "hf_p_full"},
           {"hf_r_sub", "hf_r_ref"},
           {"hf_ci_sub", "hf_ci_ref"},
           {"hf_pyr_up", "hf_pyr_ref"},
       }}) {
    int a = mj_name2id(m.get(), mjOBJ_HFIELD, sub);
    int b = mj_name2id(m.get(), mjOBJ_HFIELD, ref);
    ASSERT_GE(a, 0) << sub;
    ASSERT_GE(b, 0) << ref;
    ASSERT_EQ(m->hfield_nrow[a], m->hfield_nrow[b]) << sub;
    ASSERT_EQ(m->hfield_ncol[a], m->hfield_ncol[b]) << sub;
    int n = m->hfield_nrow[a] * m->hfield_ncol[a];
    for (int i = 0; i < n; i++) {
      EXPECT_FLOAT_EQ(m->hfield_data[m->hfield_adr[a] + i],
                      m->hfield_data[m->hfield_adr[b] + i])
          << sub << "[" << i << "]";
    }
  }
}

TEST_F(MjCHFieldTest, FromTextureAttachNamespace) {
  static constexpr char child_xml[] = R"(
  <mujoco>
    <asset>
      <texture name="grad" type="2d" builtin="gradient" width="5" height="3"/>
      <hfield name="hf" texture="grad" size="1 1 1 0.1"/>
    </asset>
    <worldbody>
      <body name="b">
        <geom type="hfield" hfield="hf"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  mjSpec* child =
      mj_parseXMLString(child_xml, nullptr, error.data(), error.size());
  ASSERT_THAT(child, NotNull()) << error.data();
  mjSpec* parent = mj_makeSpec();
  mjsFrame* frame = mjs_addFrame(mjs_findBody(parent, "world"), nullptr);
  ASSERT_THAT(mjs_attach(frame->element, child->element, "pre_", "_suf"),
              NotNull())
      << mjs_getError(parent);

  mjsHField* attached_hf =
      mjs_asHField(mjs_findElement(parent, mjOBJ_HFIELD, "pre_hf_suf"));
  ASSERT_THAT(attached_hf, NotNull());
  EXPECT_STREQ(mjs_getString(attached_hf->texture), "pre_grad_suf");

  mjModel* model = mj_compile(parent, nullptr);
  ASSERT_THAT(model, NotNull()) << mjs_getError(parent);
  int id = mj_name2id(model, mjOBJ_HFIELD, "pre_hf_suf");
  ASSERT_GE(id, 0);
  EXPECT_EQ(model->hfield_nrow[id], 3);
  EXPECT_EQ(model->hfield_ncol[id], 5);
  EXPECT_FLOAT_EQ(model->hfield_data[model->hfield_adr[id] + 1 * 5 + 2], 0.0f);
  mj_deleteModel(model);
  mj_deleteSpec(parent);
  mj_deleteSpec(child);
}

// ------------- test textures -------------------------------------------------

using MjCTextureTest = MujocoTest;

TEST_F(MjCTextureTest, TexturesLoad) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="body" type="cube" builtin="flat" mark="cross" width="8"
       rgb1="0.8 0.6 0.4" rgb2="0.8 0.6 0.4" markrgb="1 1 1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
}

TEST_F(MjCTextureTest, Builtin2DByteExact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="flt" type="2d" builtin="flat" width="3" height="2"
        rgb1="0.2 0.4 0.8" rgb2="1 1 1"/>
      <texture name="chk" type="2d" builtin="checker" width="5" height="3"
        rgb1="0.1 0.2 0.3" rgb2="0.7 0.8 0.9"/>
      <texture name="grad" type="2d" builtin="gradient" width="5" height="3"
        rgb1="0.2 0.5 0.8" rgb2="0.9 0.4 0.1" mark="edge" markrgb="0 1 0"/>
      <texture name="grad_prec" type="2d" builtin="gradient" width="5"
        height="5" rgb1="0 0 0" rgb2="0.50889937 0.50889937 0.50889937"/>
      <hfield name="hf_prec" texture="grad_prec" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // flat: every pixel is rgb1
  int id_flt = mj_name2id(m.get(), mjOBJ_TEXTURE, "flt");
  ASSERT_GE(id_flt, 0);
  const mjtByte* px_flt = m->tex_data + m->tex_adr[id_flt];
  for (int i = 0; i < 6; i++) {
    EXPECT_EQ(px_flt[3 * i + 0], (mjtByte)(255 * 0.2));
    EXPECT_EQ(px_flt[3 * i + 1], (mjtByte)(255 * 0.4));
    EXPECT_EQ(px_flt[3 * i + 2], (mjtByte)(255 * 0.8));
  }

  // checker (odd 5x3): top-left (r<1, c<2) and bottom-right (r>=1, c>=2) = rgb1
  int id_chk = mj_name2id(m.get(), mjOBJ_TEXTURE, "chk");
  ASSERT_GE(id_chk, 0);
  const mjtByte* px_chk = m->tex_data + m->tex_adr[id_chk];
  const double rgb1[3] = {0.1, 0.2, 0.3};
  const double rgb2[3] = {0.7, 0.8, 0.9};
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 5; c++) {
      const double* col = ((r < 1) == (c < 2)) ? rgb1 : rgb2;
      for (int j = 0; j < 3; j++) {
        EXPECT_EQ(px_chk[3 * (r * 5 + c) + j], (mjtByte)(255 * col[j]));
      }
    }
  }

  // gradient (5x3) with edge mark: center is rgb1, border is markrgb (0,255,0)
  int id_grad = mj_name2id(m.get(), mjOBJ_TEXTURE, "grad");
  ASSERT_GE(id_grad, 0);
  const mjtByte* px_grad = m->tex_data + m->tex_adr[id_grad];
  EXPECT_EQ(px_grad[0], 0);
  EXPECT_EQ(px_grad[1], 255);
  EXPECT_EQ(px_grad[2], 0);
  int center = 3 * (1 * 5 + 2);
  EXPECT_EQ(px_grad[center + 0], (mjtByte)(255 * 0.2));
  EXPECT_EQ(px_grad[center + 1], (mjtByte)(255 * 0.5));
  EXPECT_EQ(px_grad[center + 2], (mjtByte)(255 * 0.8));

  // gradient (5x5) stays byte-identical to double-precision Sigmoid even when
  // also backing an hfield (rounding Sigmoid to float flips (1, 1) to 100)
  int id_prec = mj_name2id(m.get(), mjOBJ_TEXTURE, "grad_prec");
  ASSERT_GE(id_prec, 0);
  const mjtByte* px_prec = m->tex_data + m->tex_adr[id_prec];
  const double corr = 1.0 / std::sqrt(2.0);
  for (int r = 0; r < 5; r++) {
    double y = 1.0 - 2.0 * r / 4.0;
    for (int c = 0; c < 5; c++) {
      double x = 2.0 * c / 4.0 - 1.0;
      double pos = 2 * std::sqrt(x * x + y * y) - 1;
      double alpha = std::clamp(
          0.5 * (1 + pos / std::sqrt(1 + pos * pos) / corr), 0.0, 1.0);
      mjtByte expected = (mjtByte)(255 * (alpha * 0.50889937));
      for (int j = 0; j < 3; j++) {
        EXPECT_EQ(px_prec[3 * (r * 5 + c) + j], expected)
            << "r=" << r << " c=" << c << " j=" << j;
      }
    }
  }
  EXPECT_EQ(px_prec[3 * (1 * 5 + 1) + 0], 99);
}

TEST_F(MjCTextureTest, ColorRampOklab2D) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="legacy" type="2d" builtin="gradient" width="5" height="5"
        rgb1="0 0 1" rgb2="1 1 0"/>
      <texture name="oklab" type="2d" builtin="gradient" width="5" height="5"
        colors="0 0 1  1 1 0"/>
      <texture name="oklab_srgb" type="2d" builtin="gradient" width="5" height="5"
        colorspace="sRGB" colors="0 0 1  1 1 0"/>
      <texture name="oklab_srgb_mid" type="2d" builtin="gradient" width="5"
        height="5" colorspace="sRGB" colors="0 0 0  0.02 0.4 0.8  1 1 1"/>
      <texture name="three" type="2d" builtin="gradient" width="5" height="5"
        colors="0 0 1  0 1 0  1 0 0" stops="0 0.5 1"/>
      <texture name="clamped" type="2d" builtin="gradient" width="5" height="5"
        colors="0.2 0.4 0.6  0.8 0.6 0.4" stops="0.25 0.75"/>
      <texture name="hardband" type="2d" builtin="gradient" width="5" height="5"
        colors="0 0 1  0 0 1  1 0 0  1 0 0" stops="0 0.5 0.5 1"/>
      <texture name="chk_ramp" type="2d" builtin="checker" width="4" height="4"
        rgb1="1 1 1" rgb2="1 1 1" colors="0.2 0 0  0 0.6 0  0 0 0.8"/>
      <texture name="flt_ramp" type="2d" builtin="flat" width="4" height="4"
        rgb1="1 1 1" colors="0.4 0.2 0.8  0 0 0"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  auto px = [&](const char* name, int r, int c) {
    int id = mj_name2id(m.get(), mjOBJ_TEXTURE, name);
    EXPECT_GE(id, 0) << name;
    int w = m->tex_width[id];
    return m->tex_data + m->tex_adr[id] + 3 * (r * w + c);
  };

  // for 5x5 gradient: center (2,2) has t=0, midpoint (2,3) has x=0.5,y=0 ->
  // pos=0 -> t=0.5 exactly, corner (0,0) has t=1
  const mjtByte* ok_c = px("oklab", 2, 2);
  const mjtByte* ok_m = px("oklab", 2, 3);
  const mjtByte* ok_e = px("oklab", 0, 0);
  EXPECT_EQ(ok_c[0], 0);
  EXPECT_EQ(ok_c[1], 0);
  EXPECT_EQ(ok_c[2], 255);
  EXPECT_EQ(ok_e[0], 255);
  EXPECT_EQ(ok_e[1], 255);
  EXPECT_EQ(ok_e[2], 0);

  // Oklab blue->yellow midpoint avoids neutral gray (127,127,127) and matches
  // linear colorspace by default
  const mjtByte* leg_m = px("legacy", 2, 3);
  EXPECT_EQ(leg_m[0], 127);
  EXPECT_EQ(leg_m[1], 127);
  EXPECT_EQ(leg_m[2], 127);
  EXPECT_LT(ok_m[0], 95);
  EXPECT_GT(ok_m[2], ok_m[1]);
  EXPECT_GT(ok_m[1], ok_m[0]);

  // colorspace="sRGB" applies the sRGB transfer curve and differs at the
  // midpoint
  const mjtByte* srgb_m = px("oklab_srgb", 2, 3);
  EXPECT_GT(srgb_m[1], 170);
  EXPECT_NE(srgb_m[1], ok_m[1]);
  EXPECT_EQ(px("oklab_srgb", 2, 2)[2], 255);
  EXPECT_EQ(px("oklab_srgb", 0, 0)[0], 255);

  // non-0/1 sRGB midpoint covers both linear (<= 0.04045) and power branches
  const mjtByte* srgb_mid = px("oklab_srgb_mid", 2, 3);
  EXPECT_EQ(srgb_mid[0], 5);
  EXPECT_EQ(srgb_mid[1], 102);
  EXPECT_EQ(srgb_mid[2], 204);

  // 3-stop ramp hits exact green at t=0.5
  const mjtByte* th_m = px("three", 2, 3);
  EXPECT_EQ(th_m[0], 0);
  EXPECT_EQ(th_m[1], 255);
  EXPECT_EQ(th_m[2], 0);

  // clamped stops: t=0 clamps to first color (51,102,153), t=1 to last
  // (204,153,102)
  EXPECT_EQ(px("clamped", 2, 2)[0], 51);
  EXPECT_EQ(px("clamped", 2, 2)[1], 102);
  EXPECT_EQ(px("clamped", 2, 2)[2], 153);
  EXPECT_EQ(px("clamped", 0, 0)[0], 204);
  EXPECT_EQ(px("clamped", 0, 0)[1], 153);
  EXPECT_EQ(px("clamped", 0, 0)[2], 102);

  // hard band with repeated stop 0.5: t=0 is blue, t=1 is red, t=0.5 stays
  // valid
  EXPECT_EQ(px("hardband", 2, 2)[2], 255);
  EXPECT_EQ(px("hardband", 0, 0)[0], 255);
  EXPECT_EQ(px("hardband", 2, 3)[0], 0);
  EXPECT_EQ(px("hardband", 2, 3)[2], 255);
  EXPECT_EQ(px("hardband", 1, 1)[0], 255);
  EXPECT_EQ(px("hardband", 1, 1)[1], 0);
  EXPECT_EQ(px("hardband", 1, 1)[2], 0);

  // checker and flat override rgb1/rgb2 with colors[0] and colors.back()
  EXPECT_EQ(px("chk_ramp", 0, 0)[0], 51);
  EXPECT_EQ(px("chk_ramp", 0, 0)[2], 0);
  EXPECT_EQ(px("chk_ramp", 0, 2)[0], 0);
  EXPECT_EQ(px("chk_ramp", 0, 2)[2], 204);
  EXPECT_EQ(px("flt_ramp", 0, 0)[0], 102);
  EXPECT_EQ(px("flt_ramp", 0, 0)[1], 51);
  EXPECT_EQ(px("flt_ramp", 0, 0)[2], 204);
}

TEST_F(MjCTextureTest, ColorRampCubeAndSkybox) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="sky" type="skybox" builtin="gradient" width="5"
        colors="0 0 1  0 1 0  1 0 0" stops="0 0.5 1"/>
      <texture name="cube_flt" type="cube" builtin="flat" width="4"
        rgb1="0.2 0.4 0.6" rgb2="0.8 0.2 0.1"/>
      <texture name="cube_chk" type="cube" builtin="checker" width="4"
        rgb1="0.2 0.4 0.6" rgb2="0.8 0.2 0.1"/>
      <texture name="cube_flt_ramp" builtin="flat" width="4"
        colors="0.2 0 0  0 0.6 0  0 0 0.8"/>
      <texture name="cube_chk_ramp" builtin="checker" width="4"
        colors="0.2 0 0  0 0.6 0  0 0 0.8"/>
      <texture name="cube_w1" builtin="gradient" width="1"
        colors="0 0 1  1 0 0"/>
      <texture name="cube_prec" type="cube" builtin="gradient" width="5"
        rgb1="0.09762761 0.09762761 0.09762761" rgb2="0 0 0"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // skybox: up face (2) center -> t=0 (blue), side face (0) midrow (r=2) ->
  // elside=0 -> t=0.5 (green), down face (3) center -> t=1 (red)
  int id_sky = mj_name2id(m.get(), mjOBJ_TEXTURE, "sky");
  ASSERT_GE(id_sky, 0);
  int w = m->tex_width[id_sky];
  int ww = w * w;
  const mjtByte* sky = m->tex_data + m->tex_adr[id_sky];
  const mjtByte* up_c = sky + 3 * (2 * ww + 2 * w + 2);
  const mjtByte* side_m = sky + 3 * (0 * ww + 2 * w + 2);
  const mjtByte* dn_c = sky + 3 * (3 * ww + 2 * w + 2);
  EXPECT_EQ(up_c[0], 0);
  EXPECT_EQ(up_c[1], 0);
  EXPECT_EQ(up_c[2], 255);
  EXPECT_EQ(side_m[0], 0);
  EXPECT_EQ(side_m[1], 255);
  EXPECT_EQ(side_m[2], 0);
  EXPECT_EQ(dn_c[0], 255);
  EXPECT_EQ(dn_c[1], 0);
  EXPECT_EQ(dn_c[2], 0);

  // legacy cube flat: face 0..2,4..5 are rgb1, face 3 (down) is rgb2
  int id_flt = mj_name2id(m.get(), mjOBJ_TEXTURE, "cube_flt");
  ASSERT_GE(id_flt, 0);
  const mjtByte* cflt = m->tex_data + m->tex_adr[id_flt];
  EXPECT_EQ(cflt[0], (mjtByte)(255 * 0.2));
  EXPECT_EQ(cflt[3 * (3 * 16) + 0], (mjtByte)(255 * 0.8));

  // legacy cube checker: face 0 top-left is rgb1, face 4 top-left is rgb2
  int id_chk = mj_name2id(m.get(), mjOBJ_TEXTURE, "cube_chk");
  ASSERT_GE(id_chk, 0);
  const mjtByte* cchk = m->tex_data + m->tex_adr[id_chk];
  EXPECT_EQ(cchk[0], (mjtByte)(255 * 0.2));
  EXPECT_EQ(cchk[3 * (4 * 16) + 0], (mjtByte)(255 * 0.8));

  // legacy cube gradient stays byte-identical to double-precision Sigmoid
  // (rounding 1 - Sigmoid(elside) to float flips side face (1, 1) from 17 to
  // 16)
  int id_prec = mj_name2id(m.get(), mjOBJ_TEXTURE, "cube_prec");
  ASSERT_GE(id_prec, 0);
  const mjtByte* cprec = m->tex_data + m->tex_adr[id_prec];
  const double corr = 1.0 / std::sqrt(2.0);
  auto sigmoid = [corr](double pos) {
    return std::clamp(0.5 * (1 + pos / std::sqrt(1 + pos * pos) / corr), 0.0,
                      1.0);
  };
  for (int r = 0; r < 5; r++) {
    double y = 1.0 - 2.0 * r / 4.0;
    for (int c = 0; c < 5; c++) {
      double x = 2.0 * c / 4.0 - 1.0;
      double elside =
          std::asin(y / std::sqrt(1 + x * x + y * y)) / (0.5 * mjPI);
      double elup =
          1 - std::acos(1.0 / std::sqrt(1 + x * x + y * y)) / (0.5 * mjPI);
      mjtByte eside = (mjtByte)(255 * (sigmoid(elside) * 0.09762761));
      mjtByte eup = (mjtByte)(255 * (sigmoid(elup) * 0.09762761));
      mjtByte edown = (mjtByte)(255 * (sigmoid(-elup) * 0.09762761));
      int idx = r * 5 + c;
      EXPECT_EQ(cprec[3 * (0 * 25 + idx)], eside);
      EXPECT_EQ(cprec[3 * (1 * 25 + idx)], eside);
      EXPECT_EQ(cprec[3 * (2 * 25 + idx)], eup);
      EXPECT_EQ(cprec[3 * (3 * 25 + idx)], edown);
      EXPECT_EQ(cprec[3 * (4 * 25 + idx)], eside);
      EXPECT_EQ(cprec[3 * (5 * 25 + idx)], eside);
    }
  }
  EXPECT_EQ(cprec[3 * (0 * 25 + 1 * 5 + 1)], 17);

  // cube flat and checker with colors sample only endpoints (0 and 1)
  int id_flt_r = mj_name2id(m.get(), mjOBJ_TEXTURE, "cube_flt_ramp");
  ASSERT_GE(id_flt_r, 0);
  const mjtByte* cflt_r = m->tex_data + m->tex_adr[id_flt_r];
  EXPECT_EQ(cflt_r[0], 51);
  EXPECT_EQ(cflt_r[2], 0);
  EXPECT_EQ(cflt_r[3 * (3 * 16) + 0], 0);
  EXPECT_EQ(cflt_r[3 * (3 * 16) + 2], 204);

  int id_chk_r = mj_name2id(m.get(), mjOBJ_TEXTURE, "cube_chk_ramp");
  ASSERT_GE(id_chk_r, 0);
  const mjtByte* cchk_r = m->tex_data + m->tex_adr[id_chk_r];
  EXPECT_EQ(cchk_r[0], 51);
  EXPECT_EQ(cchk_r[2], 0);
  EXPECT_EQ(cchk_r[3 * 2 + 2], 204);
  EXPECT_EQ(cchk_r[3 * (4 * 16) + 0], 0);
  EXPECT_EQ(cchk_r[3 * (4 * 16) + 2], 204);

  // width="1" cube gradient avoids 0/0: up (2) is blue, down (3) is red
  int id_w1 = mj_name2id(m.get(), mjOBJ_TEXTURE, "cube_w1");
  ASSERT_GE(id_w1, 0);
  const mjtByte* cw1 = m->tex_data + m->tex_adr[id_w1];
  EXPECT_EQ(cw1[3 * 2 + 0], 0);
  EXPECT_EQ(cw1[3 * 2 + 2], 255);
  EXPECT_EQ(cw1[3 * 3 + 0], 255);
  EXPECT_EQ(cw1[3 * 3 + 2], 0);
  EXPECT_GT(cw1[0], 0);
  EXPECT_GT(cw1[2], 0);
}

TEST_F(MjCTextureTest, ColorRampErrors) {
  auto expect_err = [](const char* xml, const char* substr) {
    std::array<char, 1024> error;
    MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
    EXPECT_THAT(m.get(), IsNull());
    EXPECT_THAT(error.data(), HasSubstr(substr));
  };

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        stops="0 1"/>
    </asset>
  </mujoco>
  )",
             "requires 'colors'");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1"/>
    </asset>
  </mujoco>
  )",
             "at least 2 RGB triples");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1  1 0 0  0.5"/>
    </asset>
  </mujoco>
  )",
             "at least 2 RGB triples");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1  1.5 0 0"/>
    </asset>
  </mujoco>
  )",
             "values must be in [0, 1]");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="-0.1 0 1  1 0 0"/>
    </asset>
  </mujoco>
  )",
             "values must be in [0, 1]");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1  0 1 0  1 0 0" stops="0 1"/>
    </asset>
  </mujoco>
  )",
             "must match number of colors");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1  1 0 0" stops="-0.1 1"/>
    </asset>
  </mujoco>
  )",
             "values must be in [0, 1]");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1  1 0 0" stops="0 1.1"/>
    </asset>
  </mujoco>
  )",
             "values must be in [0, 1]");

  expect_err(R"(
  <mujoco>
    <asset>
      <texture name="t" type="2d" builtin="gradient" width="4" height="4"
        colors="0 0 1  0 1 0  1 0 0" stops="0 0.8 0.2"/>
    </asset>
  </mujoco>
  )",
             "must be non-decreasing");

  // NaN in colors and stops via C spec API (avoids ReadAttrVec XML warning)
  for (bool in_stops : {false, true}) {
    mjSpec* spec = mj_makeSpec();
    mjsTexture* tex = mjs_addTexture(spec, nullptr);
    mjs_setName(tex->element, "t");
    tex->type = mjTEXTURE_2D;
    tex->builtin = mjBUILTIN_GRADIENT;
    tex->width = tex->height = 4;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    double colors[6] = {0, 0, 1, in_stops ? 1.0 : nan, 0, 0};
    mjs_setDouble(tex->colors, colors, 6);
    if (in_stops) {
      double stops[2] = {0, nan};
      mjs_setDouble(tex->stops, stops, 2);
    }
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec), HasSubstr("values must be in [0, 1]"));
    mj_deleteSpec(spec);
  }
}

TEST_F(MjCTextureTest, ContourMark) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="grad_plain" type="2d" builtin="gradient" width="33"
        height="33" rgb1="0 0 1" rgb2="0 1 0"/>
      <texture name="grad_cnt" type="2d" builtin="gradient" width="33"
        height="33" colors="0 0 1  0 1 0" mark="contour" markrgb="1 0 0"/>
      <texture name="flt_cnt" type="2d" builtin="flat" width="8" height="8"
        rgb1="0 0 1" mark="contour" markrgb="1 0 0"/>
      <texture name="chk_cnt" type="2d" builtin="checker" width="6" height="4"
        rgb1="0 0 1" rgb2="0 1 0" mark="contour" markrgb="1 0 0"/>
      <texture name="sky_cnt" type="skybox" builtin="gradient" width="17"
        rgb1="0 0 1" rgb2="0 1 0" mark="contour" markrgb="1 0 0"/>
      <hfield name="hf_plain" texture="grad_plain" size="1 1 1 0.1"/>
      <hfield name="hf_cnt" texture="grad_cnt" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  auto is_red = [](const mjtByte* p) {
    return p[0] == 255 && p[1] == 0 && p[2] == 0;
  };

  // gradient 33x33: contours appear, symmetric, center and corners unmarked
  int id_g = mj_name2id(m.get(), mjOBJ_TEXTURE, "grad_cnt");
  ASSERT_GE(id_g, 0);
  const mjtByte* g = m->tex_data + m->tex_adr[id_g];
  int marked = 0;
  for (int r = 0; r < 33; r++) {
    for (int c = 0; c < 33; c++) {
      bool cur = is_red(g + 3 * (r * 33 + c));
      bool lr = is_red(g + 3 * (r * 33 + (32 - c)));
      bool tb = is_red(g + 3 * ((32 - r) * 33 + c));
      EXPECT_EQ(cur, lr);
      EXPECT_EQ(cur, tb);
      marked += cur;
    }
  }
  EXPECT_GT(marked, 50);
  EXPECT_FALSE(is_red(g + 3 * (16 * 33 + 16)));  // center
  EXPECT_FALSE(is_red(g));                       // corner

  // flat produces zero contour pixels
  int id_f = mj_name2id(m.get(), mjOBJ_TEXTURE, "flt_cnt");
  ASSERT_GE(id_f, 0);
  const mjtByte* f = m->tex_data + m->tex_adr[id_f];
  for (int i = 0; i < 64; i++) {
    EXPECT_FALSE(is_red(f + 3 * i));
  }

  // checker 6x4: uphill pixels (t=1) adjacent to t=0 are marked; interior is
  // not
  int id_c = mj_name2id(m.get(), mjOBJ_TEXTURE, "chk_cnt");
  ASSERT_GE(id_c, 0);
  const mjtByte* chk = m->tex_data + m->tex_adr[id_c];
  EXPECT_FALSE(is_red(chk + 3 * (0 * 6 + 2)));  // t=0 next to seam
  EXPECT_TRUE(is_red(chk + 3 * (0 * 6 + 3)));   // t=1 next to seam
  EXPECT_FALSE(is_red(chk + 3 * (0 * 6 + 5)));  // t=1 interior

  // skybox gradient has contour lines on side faces
  int id_s = mj_name2id(m.get(), mjOBJ_TEXTURE, "sky_cnt");
  ASSERT_GE(id_s, 0);
  const mjtByte* sky = m->tex_data + m->tex_adr[id_s];
  int sky_marked = 0;
  for (int i = 0; i < 17 * 17; i++) {
    sky_marked += is_red(sky + 3 * i);
  }
  EXPECT_GT(sky_marked, 17);

  // hfield elevation is completely unaffected by colors/stops and
  // mark="contour"
  int hf_p = mj_name2id(m.get(), mjOBJ_HFIELD, "hf_plain");
  int hf_c = mj_name2id(m.get(), mjOBJ_HFIELD, "hf_cnt");
  ASSERT_GE(hf_p, 0);
  ASSERT_GE(hf_c, 0);
  for (int i = 0; i < 33 * 33; i++) {
    EXPECT_FLOAT_EQ(m->hfield_data[m->hfield_adr[hf_c] + i],
                    m->hfield_data[m->hfield_adr[hf_p] + i]);
  }
}

TEST_F(MjCTextureTest, ProceduralBuiltins2D) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="perlin_a" type="2d" builtin="perlin" width="16" height="16"
        frequency="3 2" seed="7" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="perlin_a2" type="2d" builtin="perlin" width="16"
        height="16" frequency="3 2" seed="7" colors="0 0 1  0 1 0  1 0 0"
        mark="contour" markrgb="1 1 1"/>
      <texture name="perlin_b" type="2d" builtin="perlin" width="16" height="16"
        frequency="3 2" seed="8"/>
      <texture name="perlin_2x" type="2d" builtin="perlin" width="32"
        height="32" frequency="3 2" seed="7" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="perlin_tile" type="2d" builtin="perlin" width="64"
        height="64" frequency="3 2" seed="7" params="1 0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_frac" type="2d" builtin="perlin" width="16"
        height="16" frequency="2.5 2.5"/>
      <texture name="perlin_o1" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" params="1 0.5"/>
      <texture name="perlin_g0" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" params="4 0"/>
      <texture name="perlin_lvl" type="2d" builtin="perlin" width="32"
        height="32" frequency="3 3" levels="4"/>
      <texture name="perlin_pow" type="2d" builtin="perlin" width="16"
        height="16" frequency="3 2" seed="7" power="2.0" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_warp" type="2d" builtin="perlin" width="16"
        height="16" frequency="3 2" seed="7" warp="0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="waves_x" type="2d" builtin="waves" width="8" height="4"
        frequency="2 0"/>
      <texture name="waves_y" type="2d" builtin="waves" width="4" height="8"
        frequency="0 2"/>
      <texture name="waves_2d" type="2d" builtin="waves" width="6" height="8"
        frequency="2 3" params="0.5 0.25" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="pyr" type="2d" builtin="pyramid" width="5" height="5"/>
      <texture name="pyr_plat" type="2d" builtin="pyramid" width="5" height="5"
        clip="0 0.5"/>
      <texture name="pyr_2x2" type="2d" builtin="pyramid" width="9" height="9"
        frequency="2 2"/>
      <texture name="pyr_1d" type="2d" builtin="pyramid" width="5" height="4"
        frequency="1 0"/>
      <texture name="ramp_u" type="2d" builtin="ramp" width="5" height="3"/>
      <texture name="ramp_v" type="2d" builtin="ramp" width="3" height="5"
        frequency="0 1"/>
      <texture name="ramp_desc" type="2d" builtin="ramp" width="5" height="2"
        params="0"/>
      <texture name="ramp_gable" type="2d" builtin="ramp" width="5" height="2"
        params="0.5"/>
      <texture name="ramp_trap" type="2d" builtin="ramp" width="5" height="2"
        params="0.5" clip="0 0.5"/>
      <texture name="ramp_l3_inv" type="2d" builtin="ramp" width="11" height="2"
        levels="3" invert="true"/>
      <texture name="ramp_l2_inv" type="2d" builtin="ramp" width="3" height="2"
        levels="2" invert="true"/>
      <texture name="grad_ref" type="2d" builtin="gradient" width="7" height="7"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="grad_inv" type="2d" builtin="gradient" width="7" height="7"
        rgb1="0 0 0" rgb2="1 1 1" invert="true"/>
      <texture name="grad_lvl" type="2d" builtin="gradient" width="7" height="7"
        rgb1="0 0 0" rgb2="1 1 1" levels="3"/>
      <texture name="chk_ref" type="2d" builtin="checker" width="6" height="4"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="chk_inv" type="2d" builtin="checker" width="6" height="4"
        rgb1="0 0 0" rgb2="1 1 1" invert="true"/>
      <texture name="flt_inv" type="2d" builtin="flat" width="4" height="4"
        rgb1="0 0 0" rgb2="1 1 1" invert="true"/>
      <texture name="perlin_1x1" type="2d" builtin="perlin" width="1"
        height="1" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="waves_1x1" type="2d" builtin="waves" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="pyr_1x1" type="2d" builtin="pyramid" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="ramp_1x1" type="2d" builtin="ramp" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dome_1x1" type="2d" builtin="dome" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="vor_1x1" type="2d" builtin="voronoi" width="1" height="1"
        params="0" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="vore_1x1" type="2d" builtin="voronoiedge" width="1"
        height="1" params="0" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="vorc_1x1" type="2d" builtin="voronoicell" width="1"
        height="1" params="0 0.05" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_1x1" type="2d" builtin="dunes" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="brick_1x1" type="2d" builtin="brick" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="craters_1x1" type="2d" builtin="craters" width="1"
        height="1" params="3 0" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="unif_1x1" type="2d" builtin="uniform" width="1" height="1"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="unif_const" type="2d" builtin="uniform" width="4"
        height="4" rgb1="0 0 0" rgb2="1 1 1"/>
      <hfield name="hf_pa" texture="perlin_a" size="1 1 1 0.1"/>
      <hfield name="hf_pa2" texture="perlin_a2" size="1 1 1 0.1"/>
      <hfield name="hf_pb" texture="perlin_b" size="1 1 1 0.1"/>
      <hfield name="hf_pf" texture="perlin_frac" size="1 1 1 0.1"/>
      <hfield name="hf_po1" texture="perlin_o1" size="1 1 1 0.1"/>
      <hfield name="hf_pg0" texture="perlin_g0" size="1 1 1 0.1"/>
      <hfield name="hf_plvl" texture="perlin_lvl" size="1 1 1 0.1"/>
      <hfield name="hf_wx" texture="waves_x" size="1 1 1 0.1"/>
      <hfield name="hf_wy" texture="waves_y" size="1 1 1 0.1"/>
      <hfield name="hf_w2" texture="waves_2d" size="1 1 1 0.1"/>
      <hfield name="hf_pyr" texture="pyr" size="1 1 1 0.1"/>
      <hfield name="hf_pyr_p" texture="pyr_plat" size="1 1 1 0.1"/>
      <hfield name="hf_pyr_2" texture="pyr_2x2" size="1 1 1 0.1"/>
      <hfield name="hf_pyr_1" texture="pyr_1d" size="1 1 1 0.1"/>
      <hfield name="hf_ru" texture="ramp_u" size="1 1 1 0.1"/>
      <hfield name="hf_rv" texture="ramp_v" size="1 1 1 0.1"/>
      <hfield name="hf_rd" texture="ramp_desc" size="1 1 1 0.1"/>
      <hfield name="hf_rg" texture="ramp_gable" size="1 1 1 0.1"/>
      <hfield name="hf_rt" texture="ramp_trap" size="1 1 1 0.1"/>
      <hfield name="hf_rl3" texture="ramp_l3_inv" size="1 1 1 0.1"/>
      <hfield name="hf_rl2" texture="ramp_l2_inv" size="1 1 1 0.1"/>
      <hfield name="hf_gr" texture="grad_ref" size="1 1 1 0.1"/>
      <hfield name="hf_gi" texture="grad_inv" size="1 1 1 0.1"/>
      <hfield name="hf_gl" texture="grad_lvl" size="1 1 1 0.1"/>
      <hfield name="hf_cr" texture="chk_ref" size="1 1 1 0.1"/>
      <hfield name="hf_ci" texture="chk_inv" size="1 1 1 0.1"/>
      <hfield name="hf_fi" texture="flt_inv" size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  auto hf = [&](const char* name) -> const float* {
    int id = mj_name2id(m.get(), mjOBJ_HFIELD, name);
    EXPECT_GE(id, 0) << name;
    return m->hfield_data + m->hfield_adr[id];
  };
  auto check_range = [&](const float* d, int n, bool expect_vary) {
    float lo = d[0], hi = d[0];
    for (int i = 0; i < n; i++) {
      ASSERT_TRUE(std::isfinite(d[i]));
      EXPECT_GE(d[i], 0.0f);
      EXPECT_LE(d[i], 1.0f);
      lo = std::min(lo, d[i]);
      hi = std::max(hi, d[i]);
    }
    if (expect_vary) EXPECT_GT(hi - lo, 0.1f);
  };

  auto tex = [&](const char* name) -> const mjtByte* {
    int id = mj_name2id(m.get(), mjOBJ_TEXTURE, name);
    EXPECT_GE(id, 0) << name;
    return m->tex_data + m->tex_adr[id];
  };

  // perlin determinism, color/mark isolation, seed variation, periodicity
  const float* pa = hf("hf_pa");
  const float* pa2 = hf("hf_pa2");
  const float* pb = hf("hf_pb");
  check_range(pa, 256, true);
  check_range(hf("hf_pf"), 256, true);
  const mjtByte* t_pa = tex("perlin_a");
  const mjtByte* t_ppow = tex("perlin_pow");
  const mjtByte* t_pwarp = tex("perlin_warp");
  int diff_seed = 0, diff_pow = 0, diff_warp = 0;
  for (int i = 0; i < 256; i++) {
    EXPECT_FLOAT_EQ(pa[i], pa2[i]);
    diff_seed += (pa[i] != pb[i]);
    EXPECT_LE(t_ppow[3 * i], t_pa[3 * i]);
    diff_pow += (t_ppow[3 * i] != t_pa[3 * i]);
    diff_warp += (t_pwarp[3 * i] != t_pa[3 * i]);
    EXPECT_FLOAT_EQ(hf("hf_po1")[i], hf("hf_pg0")[i]);
  }
  EXPECT_GT(diff_seed, 100);
  EXPECT_GT(diff_pow, 50);
  EXPECT_GT(diff_warp, 100);
  // half-open sampling: 16x16 matches every second texel of 32x32 at same freq
  const mjtByte* t_p2x = tex("perlin_2x");
  for (int r = 0; r < 16; r++) {
    for (int c = 0; c < 16; c++) {
      EXPECT_EQ(t_p2x[3 * (2 * r * 32 + 2 * c)], t_pa[3 * (r * 16 + c)]);
    }
  }
  // integer frequency wraps seamlessly across opposing edges
  const mjtByte* t_tile = tex("perlin_tile");
  int max_u_seam = 0, max_v_seam = 0;
  for (int i = 0; i < 64; i++) {
    max_u_seam = std::max(
        max_u_seam, std::abs(t_tile[3 * (i * 64)] - t_tile[3 * (i * 64 + 63)]));
    max_v_seam = std::max(max_v_seam,
                          std::abs(t_tile[3 * i] - t_tile[3 * (63 * 64 + i)]));
  }
  EXPECT_LT(max_u_seam, 25);
  EXPECT_LT(max_v_seam, 20);

  // color ramp and contour marks still run on procedural builtins
  int id_pa2 = mj_name2id(m.get(), mjOBJ_TEXTURE, "perlin_a2");
  ASSERT_GE(id_pa2, 0);
  const mjtByte* t_pa2 = m->tex_data + m->tex_adr[id_pa2];
  int contours = 0;
  for (int i = 0; i < 256; i++) {
    contours += (t_pa2[3 * i] == 255 && t_pa2[3 * i + 1] == 255 &&
                 t_pa2[3 * i + 2] == 255);
  }
  EXPECT_GT(contours, 0);

  // levels quantization on perlin
  std::vector<float> uniq(hf("hf_plvl"), hf("hf_plvl") + 1024);
  std::sort(uniq.begin(), uniq.end());
  uniq.erase(std::unique(uniq.begin(), uniq.end()), uniq.end());
  ASSERT_EQ(uniq.size(), 4u);
  for (int i = 0; i < 4; i++) {
    EXPECT_NEAR(uniq[i], i / 3.0f, 1e-6f);
  }

  // integer-frequency perlin hfield samples inclusively and stitches along
  // opposing edges
  for (int i = 0; i < 16; i++) {
    EXPECT_FLOAT_EQ(pa[i * 16 + 0], pa[i * 16 + 15]);
    EXPECT_FLOAT_EQ(pa[0 * 16 + i], pa[15 * 16 + i]);
  }

  // waves (hfield rows are flipped bottom-to-top relative to image row r_img;
  // hfield samples inclusively at c/(ncol-1), r/(nrow-1) and is min-max
  // normalized, while tex_data stays half-open at c/w, r/h)
  auto check_norm = [](const float* got, const std::vector<double>& raw) {
    auto [lo_it, hi_it] = std::minmax_element(raw.begin(), raw.end());
    double lo = *lo_it, hi = *hi_it;
    for (size_t i = 0; i < raw.size(); i++) {
      EXPECT_NEAR(got[i], (raw[i] - lo) / (hi - lo), 1e-6);
    }
  };
  std::vector<double> wx_raw(32), wy_raw(32), w2_raw(48);
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 8; c++) {
      wx_raw[r * 8 + c] = 0.5 + 0.5 * std::sin(2.0 * mjPI * 2.0 * c / 7);
    }
  }
  check_norm(hf("hf_wx"), wx_raw);
  for (int r = 0; r < 8; r++) {
    int r_img = 7 - r;
    double val = 0.5 + 0.5 * std::sin(2.0 * mjPI * 2.0 * r_img / 7);
    for (int c = 0; c < 4; c++) {
      wy_raw[r * 4 + c] = val;
    }
  }
  check_norm(hf("hf_wy"), wy_raw);
  const mjtByte* t_w2 = tex("waves_2d");
  for (int r_img = 0; r_img < 8; r_img++) {
    for (int c = 0; c < 6; c++) {
      double tval =
          0.5 + 0.25 * (std::sin(2.0 * mjPI * 2.0 * c / 6 + 0.5) +
                        std::sin(2.0 * mjPI * 3.0 * r_img / 8 + 0.25));
      EXPECT_EQ(t_w2[3 * (r_img * 6 + c)], static_cast<mjtByte>(255 * tval));
    }
  }
  for (int r = 0; r < 8; r++) {
    int r_img = 7 - r;
    for (int c = 0; c < 6; c++) {
      w2_raw[r * 6 + c] =
          0.5 + 0.25 * (std::sin(2.0 * mjPI * 2.0 * c / 5 + 0.5) +
                        std::sin(2.0 * mjPI * 3.0 * r_img / 7 + 0.25));
    }
  }
  check_norm(hf("hf_w2"), w2_raw);

  // pyramid: border 0, center 1, plateau, 2x2 tiling, 1D ridge
  const float* pyr = hf("hf_pyr");
  const float* pyr_p = hf("hf_pyr_p");
  EXPECT_FLOAT_EQ(pyr[0], 0.0f);
  EXPECT_FLOAT_EQ(pyr[2 * 5 + 2], 1.0f);
  EXPECT_FLOAT_EQ(pyr[1 * 5 + 2], 0.5f);
  EXPECT_FLOAT_EQ(pyr_p[1 * 5 + 2], 1.0f);
  for (int r = 0; r < 5; r++) {
    for (int c = 0; c < 5; c++) {
      EXPECT_FLOAT_EQ(pyr[r * 5 + c], pyr[r * 5 + (4 - c)]);
      EXPECT_FLOAT_EQ(pyr[r * 5 + c], pyr[(4 - r) * 5 + c]);
    }
  }
  const float* pyr2 = hf("hf_pyr_2");
  EXPECT_FLOAT_EQ(pyr2[0], 0.0f);
  EXPECT_FLOAT_EQ(pyr2[4 * 9 + 4], 0.0f);
  EXPECT_FLOAT_EQ(pyr2[2 * 9 + 2], 1.0f);
  EXPECT_FLOAT_EQ(pyr2[6 * 9 + 6], 1.0f);
  const float* pyr1 = hf("hf_pyr_1");
  for (int r = 0; r < 4; r++) {
    EXPECT_FLOAT_EQ(pyr1[r * 5 + 2], 1.0f);
    EXPECT_FLOAT_EQ(pyr1[r * 5 + 0], 0.0f);
  }

  // ramp: u, v, descending, gable, trapezoid, and levels-before-invert order
  const float* ru = hf("hf_ru");
  const float* rv = hf("hf_rv");
  const float* rd = hf("hf_rd");
  const float* rg = hf("hf_rg");
  const float* rt = hf("hf_rt");
  for (int c = 0; c < 5; c++) {
    EXPECT_FLOAT_EQ(ru[c], c * 0.25f);
    EXPECT_FLOAT_EQ(rv[(4 - c) * 3 + 0], c * 0.25f);
    EXPECT_FLOAT_EQ(rd[c], 1.0f - c * 0.25f);
    EXPECT_FLOAT_EQ(rg[c], 1.0f - std::abs(2.0f * (c * 0.25f) - 1.0f));
  }
  EXPECT_FLOAT_EQ(rt[0], 0.0f);
  EXPECT_FLOAT_EQ(rt[1], 1.0f);
  EXPECT_FLOAT_EQ(rt[2], 1.0f);
  EXPECT_FLOAT_EQ(rt[3], 1.0f);
  EXPECT_FLOAT_EQ(rt[4], 0.0f);
  const float* rl3 = hf("hf_rl3");
  EXPECT_FLOAT_EQ(rl3[0], 1.0f);
  EXPECT_FLOAT_EQ(rl3[2], 1.0f);
  EXPECT_FLOAT_EQ(rl3[4], 0.5f);
  EXPECT_FLOAT_EQ(rl3[9], 0.0f);
  EXPECT_FLOAT_EQ(hf("hf_rl2")[1], 0.0f);

  // levels and invert on legacy builtins
  const float* gr = hf("hf_gr");
  const float* gi = hf("hf_gi");
  const float* gl = hf("hf_gl");
  for (int i = 0; i < 49; i++) {
    EXPECT_NEAR(gi[i], 1.0f - gr[i], 1e-6f);
    EXPECT_TRUE(gl[i] == 0.0f || gl[i] == 0.5f || gl[i] == 1.0f);
  }
  const float* cr = hf("hf_cr");
  const float* ci = hf("hf_ci");
  for (int i = 0; i < 24; i++) {
    EXPECT_FLOAT_EQ(ci[i], 1.0f - cr[i]);
  }
  // inverted flat outputs rgb2 (255); hfield normalizes constant grids to 0
  const mjtByte* t_fi = tex("flt_inv");
  const float* fi = hf("hf_fi");
  for (int i = 0; i < 16; i++) {
    EXPECT_EQ(t_fi[3 * i], 255);
    EXPECT_FLOAT_EQ(fi[i], 0.0f);
  }

  // 1x1 procedural textures compile cleanly and match expected scalar RGB
  for (auto [name, expected] : std::array<std::pair<const char*, int>, 11>{{
           {"perlin_1x1", 128},
           {"waves_1x1", 128},
           {"pyr_1x1", 255},
           {"ramp_1x1", 128},
           {"dome_1x1", 255},
           {"vor_1x1", 207},
           {"vore_1x1", 0},
           {"vorc_1x1", 0},
           {"dunes_1x1", 0},
           {"brick_1x1", 0},
           {"craters_1x1", 166},
       }}) {
    const mjtByte* px = tex(name);
    EXPECT_EQ(px[0], px[1]) << name;
    EXPECT_EQ(px[1], px[2]) << name;
    EXPECT_NEAR(px[0], expected, 1) << name;
  }
  const mjtByte* u_px = tex("unif_1x1");
  EXPECT_EQ(u_px[0], u_px[1]);
  EXPECT_EQ(u_px[1], u_px[2]);
  const mjtByte* u_const = tex("unif_const");
  for (int i = 0; i < 16 * 3; i++) {
    EXPECT_EQ(u_const[i], u_px[i % 3]);
  }
}

TEST_F(MjCTextureTest, ExtendedProceduralBuiltinsAndModifiers) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="dome" type="2d" builtin="dome" width="5" height="5"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dome_plat" type="2d" builtin="dome" width="9" height="9"
        params="0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="vor" type="2d" builtin="voronoi" width="16" height="16"
        frequency="4 4" seed="7"/>
      <texture name="vore" type="2d" builtin="voronoiedge" width="16"
        height="16" frequency="4 4" seed="7"/>
      <texture name="vore_raw" type="2d" builtin="voronoiedge" width="16"
        height="16" frequency="4 4" seed="7" params="0.9 0" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="vore_warp" type="2d" builtin="voronoiedge" width="16"
        height="16" frequency="4 4" seed="7" warp="0.4" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="vorc" type="2d" builtin="voronoicell" width="16"
        height="16" frequency="4 4" seed="7"/>
      <texture name="vorc_nogap" type="2d" builtin="voronoicell" width="16"
        height="16" frequency="4 4" seed="7" params="0.9 0"/>
      <texture name="dunes" type="2d" builtin="dunes" width="16" height="16"
        frequency="3 3" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_warp" type="2d" builtin="dunes" width="16"
        height="16" frequency="3 3" warp="0.4" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_rot" type="2d" builtin="dunes" width="16" height="16"
        frequency="3 3" params="0.5 0.72" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="brick" type="2d" builtin="brick" width="16" height="16"
        frequency="4 8" seed="3"/>
      <texture name="craters" type="2d" builtin="craters" width="16" height="16"
        frequency="3 3" seed="5"/>
      <texture name="unif" type="2d" builtin="uniform" width="16" height="16"
        frequency="4 4" seed="9" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="unif_hi" type="2d" builtin="uniform" width="32" height="32"
        frequency="4 4" seed="9" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="soft_ramp" type="2d" builtin="ramp" width="41" height="2"
        levels="4" softness="0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="hard_ramp" type="2d" builtin="ramp" width="41" height="2"
        levels="4" softness="0" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="soft_tiny" type="2d" builtin="ramp" width="41" height="2"
        levels="4" softness="1e-30" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="soft_off" type="2d" builtin="ramp" width="11" height="2"
        levels="0" softness="0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="raw_ramp" type="2d" builtin="ramp" width="11" height="2"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="clip_ramp" type="2d" builtin="ramp" width="11" height="2"
        clip="0.2 0.8" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="clip_pow" type="2d" builtin="ramp" width="11" height="2"
        clip="0.2 0.8" power="2" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="clip_grad" type="2d" builtin="gradient" width="7"
        height="7" clip="0.3 0.7" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="grad_warp" type="2d" builtin="gradient" width="16"
        height="16" warp="0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="grad_plain" type="2d" builtin="gradient" width="16"
        height="16" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="chk_warp" type="2d" builtin="checker" width="16"
        height="16" warp="0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="chk_plain" type="2d" builtin="checker" width="16"
        height="16" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="ramp_2x" type="2d" builtin="ramp" width="9" height="2"
        frequency="2 1" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="waves_1d_l2" type="2d" builtin="waves" width="16"
        height="2" frequency="3 0" levels="2" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="waves_y_p0" type="2d" builtin="waves" width="2"
        height="16" frequency="0 2" params="0 0" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="waves_y_p1" type="2d" builtin="waves" width="2"
        height="16" frequency="0 2" params="0 1" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="waves_2d_l4" type="2d" builtin="waves" width="16"
        height="16" frequency="2 2" levels="4" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="pyr_sym81" type="2d" builtin="pyramid" width="81"
        height="81" levels="5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="ramp_sym81" type="2d" builtin="ramp" width="81" height="2"
        params="0.5" levels="5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="waves_huge" type="2d" builtin="waves" width="4" height="4"
        params="1e20" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_huge" type="2d" builtin="dunes" width="4" height="4"
        params="1e20 0.7" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_v0" type="2d" builtin="dunes" width="16" height="16"
        frequency="0 3" params="0 0.72" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_veps" type="2d" builtin="dunes" width="16"
        height="16" frequency="0 3" params="1e-12 0.72" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="brick_x0" type="2d" builtin="brick" width="16" height="16"
        frequency="4 0" seed="3" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="brick_x0_w" type="2d" builtin="brick" width="16"
        height="16" frequency="4 0" seed="3" warp="0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="dunes_x0" type="2d" builtin="dunes" width="16" height="16"
        frequency="3 0" params="1.57079632679 0.72" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="dunes_x0_w" type="2d" builtin="dunes" width="16"
        height="16" frequency="3 0" params="1.57079632679 0.72" warp="0.5"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="perlin_s0_f4" type="2d" builtin="perlin" width="16"
        height="16" frequency="4 4" seed="0" params="1 0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_s1_f4" type="2d" builtin="perlin" width="16"
        height="16" frequency="4 4" seed="1" params="1 0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_s0_o2" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" seed="0" params="2 10" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="vore_j1" type="2d" builtin="voronoiedge" width="64"
        height="64" frequency="8 8" seed="7" params="1 0" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <!-- perlin lacunarity: default 2 matches explicit 2, integer 3 tiles -->
      <texture name="perlin_lac_def" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" seed="4" params="3 0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_lac2" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" seed="4" params="3 0.5 2" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_lac3" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" seed="4" params="3 0.5 3" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="perlin_lac15" type="2d" builtin="perlin" width="16"
        height="16" frequency="2 2" seed="4" params="3 0.5 1.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <hfield name="hf_plac3" texture="perlin_lac3" nrow="16" ncol="16"
        size="1 1 1 0.1"/>
      <hfield name="hf_waves_l2" texture="waves_1d_l2" nrow="2" ncol="16"
        size="1 1 1 0.1"/>
      <hfield name="hf_waves_l4" texture="waves_2d_l4" nrow="16" ncol="16"
        size="1 1 1 0.1"/>
      <hfield name="hf_vor" texture="vor" size="1 1 1 0.1"/>
      <hfield name="hf_vore" texture="vore" size="1 1 1 0.1"/>
      <hfield name="hf_vorc" texture="vorc" size="1 1 1 0.1"/>
      <hfield name="hf_brick" texture="brick" size="1 1 1 0.1"/>
      <hfield name="hf_craters" texture="craters" size="1 1 1 0.1"/>
      <hfield name="hf_unif" texture="unif" size="1 1 1 0.1"/>
      <hfield name="hf_unif_sub" texture="unif_hi" nrow="16" ncol="16"
        size="1 1 1 0.1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  auto tex = [&](const char* name) {
    int id = mj_name2id(m.get(), mjOBJ_TEXTURE, name);
    EXPECT_GE(id, 0) << name;
    return m->tex_data + m->tex_adr[id];
  };
  auto hf = [&](const char* name) {
    int id = mj_name2id(m.get(), mjOBJ_HFIELD, name);
    EXPECT_GE(id, 0) << name;
    return m->hfield_data + m->hfield_adr[id];
  };

  // dome: 1 at center, 0 at edge midpoint, flat plateau covers inner circle
  const mjtByte* dm = tex("dome");
  EXPECT_EQ(dm[3 * (2 * 5 + 2)], 255);
  EXPECT_EQ(dm[3 * (0 * 5 + 2)], 0);
  EXPECT_EQ(dm[3 * 0], 0);
  const mjtByte* dmp = tex("dome_plat");
  EXPECT_EQ(dmp[3 * (4 * 9 + 4)], 255);
  EXPECT_EQ(dmp[3 * (4 * 9 + 3)], 255);

  // periodic builtins stitch along opposing inclusive hfield edges
  for (const char* name :
       {"hf_vor", "hf_vore", "hf_vorc", "hf_brick", "hf_craters", "hf_unif"}) {
    const float* d = hf(name);
    for (int i = 0; i < 16; i++) {
      EXPECT_FLOAT_EQ(d[i * 16 + 0], d[i * 16 + 15]) << name;
      EXPECT_FLOAT_EQ(d[0 * 16 + i], d[15 * 16 + i]) << name;
    }
  }
  // decoupled uniform hfield matches native 16x16 exactly
  for (int i = 0; i < 256; i++) {
    EXPECT_FLOAT_EQ(hf("hf_unif")[i], hf("hf_unif_sub")[i]);
  }
  // dunes: unwarped at warp=0 is constant along v; warp and angle change it
  const mjtByte* dn = tex("dunes");
  for (int r = 1; r < 16; r++) {
    for (int c = 0; c < 16; c++) {
      EXPECT_EQ(dn[3 * (r * 16 + c)], dn[3 * c]);
    }
  }
  EXPECT_NE(std::memcmp(dn, tex("dunes_warp"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(dn, tex("dunes_rot"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(tex("vore_raw"), tex("vore_warp"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(tex("grad_plain"), tex("grad_warp"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(tex("chk_plain"), tex("chk_warp"), 256 * 3), 0);

  // soft levels: exact endpoints, intermediate transition values vs hard levels
  const mjtByte* sr = tex("soft_ramp");
  const mjtByte* hr = tex("hard_ramp");
  EXPECT_EQ(sr[0], 0);
  EXPECT_EQ(sr[3 * 40], 255);
  EXPECT_NEAR(sr[3 * 20], 128, 1);  // midpoint symmetry
  int intermediate = 0;
  for (int c = 0; c < 41; c++) {
    int v = sr[3 * c];
    if (v > 0 && v < 84) intermediate++;
    EXPECT_GE(v, c > 0 ? sr[3 * (c - 1)] : 0);
  }
  EXPECT_GT(intermediate, 2);
  EXPECT_NE(std::memcmp(sr, hr, 41 * 3), 0);
  // sub-ULP softness collapses cleanly to hard levels without NaN
  EXPECT_EQ(std::memcmp(tex("soft_tiny"), hr, 41 * 3), 0);
  // levels == 0 disables quantization and ignores softness
  EXPECT_EQ(std::memcmp(tex("soft_off"), tex("raw_ramp"), 11 * 3), 0);

  // clip flattens outside [lo, hi], rescales linearly inside, runs before power
  const mjtByte* clr = tex("clip_ramp");
  const mjtByte* clp = tex("clip_pow");
  for (int c = 0; c <= 2; c++) {
    EXPECT_EQ(clr[3 * c], 0);
    EXPECT_EQ(clp[3 * c], 0);
  }
  for (int c = 8; c <= 10; c++) {
    EXPECT_EQ(clr[3 * c], 255);
    EXPECT_EQ(clp[3 * c], 255);
  }
  EXPECT_NEAR(clr[3 * 5], 128, 1);  // (0.5 - 0.2) / 0.6 = 0.5
  EXPECT_NEAR(clp[3 * 5], 64, 1);   // 0.5^2 = 0.25 (clip before power)
  EXPECT_EQ(tex("clip_grad")[0], 255);
  EXPECT_EQ(tex("clip_grad")[3 * (3 * 7 + 3)], 0);
  EXPECT_NE(std::memcmp(tex("vorc"), tex("vorc_nogap"), 256 * 3), 0);

  // ramp wrapping branch (frequency != 1)
  const mjtByte* r2 = tex("ramp_2x");
  EXPECT_EQ(r2[3 * 0], 0);
  EXPECT_NEAR(r2[3 * 2], 128, 1);
  EXPECT_EQ(r2[3 * 4], 0);
  EXPECT_NEAR(r2[3 * 6], 128, 1);
  EXPECT_EQ(r2[3 * 8], 0);

  // waves + levels stitch cleanly across opposing inclusive hfield edges
  const float* hwl2 = hf("hf_waves_l2");
  EXPECT_FLOAT_EQ(hwl2[0], hwl2[15]);
  const float* hwl4 = hf("hf_waves_l4");
  for (int i = 0; i < 16; i++) {
    EXPECT_FLOAT_EQ(hwl4[i * 16 + 0], hwl4[i * 16 + 15]);
    EXPECT_FLOAT_EQ(hwl4[0 * 16 + i], hwl4[15 * 16 + i]);
  }
  EXPECT_NE(std::memcmp(tex("waves_y_p0"), tex("waves_y_p1"), 32 * 3), 0);

  // perlin lacunarity: default 2 matches explicit 2, integer 3 tiles on hfield
  EXPECT_EQ(std::memcmp(tex("perlin_lac_def"), tex("perlin_lac2"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(tex("perlin_lac2"), tex("perlin_lac3"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(tex("perlin_lac2"), tex("perlin_lac15"), 256 * 3), 0);
  const float* hpl3 = hf("hf_plac3");
  for (int i = 0; i < 16; i++) {
    EXPECT_FLOAT_EQ(hpl3[i * 16 + 0], hpl3[i * 16 + 15]);
    EXPECT_FLOAT_EQ(hpl3[0 * 16 + i], hpl3[15 * 16 + i]);
  }

  // pyramid and gable ramp stay mirror-symmetric on odd grids under levels
  const mjtByte* ps = tex("pyr_sym81");
  const mjtByte* rs = tex("ramp_sym81");
  for (int r = 0; r < 81; r++) {
    for (int c = 0; c < 40; c++) {
      EXPECT_EQ(ps[3 * (r * 81 + c)], ps[3 * (r * 81 + 80 - c)]);
      EXPECT_EQ(ps[3 * (r * 81 + c)], ps[3 * ((80 - r) * 81 + c)]);
    }
  }
  for (int c = 0; c < 40; c++) {
    EXPECT_EQ(rs[3 * c], rs[3 * (80 - c)]);
  }

  // large finite params[0] on waves/dunes compile without UB
  EXPECT_EQ(tex("waves_huge")[0], tex("waves_huge")[1]);
  EXPECT_EQ(tex("dunes_huge")[0], tex("dunes_huge")[1]);

  // dunes rotates continuously from v when frequency[0] == 0
  const mjtByte* dv0 = tex("dunes_v0");
  const mjtByte* dve = tex("dunes_veps");
  for (int i = 0; i < 256; i++) {
    EXPECT_NEAR(dv0[3 * i], dve[3 * i], 1) << i;
  }

  // warp applies along the substituted axis when one frequency component is 0
  EXPECT_NE(std::memcmp(tex("brick_x0"), tex("brick_x0_w"), 256 * 3), 0);
  EXPECT_NE(std::memcmp(tex("dunes_x0"), tex("dunes_x0_w"), 256 * 3), 0);

  // consecutive perlin seeds do not collide with octave 1 of seed 0
  EXPECT_NE(std::memcmp(tex("perlin_s0_f4"), tex("perlin_s1_f4"), 256 * 3), 0);
  int diff_s1_o2 = 0;
  const mjtByte* ps1 = tex("perlin_s1_f4");
  const mjtByte* po2 = tex("perlin_s0_o2");
  for (int i = 0; i < 256; i++) {
    diff_s1_o2 += std::abs(ps1[3 * i] - po2[3 * i]);
  }
  EXPECT_GT(diff_s1_o2, 256 * 15);

  // high-jitter raw voronoiedge satisfies 2-Lipschitz step bound (2*8/64*255)
  const mjtByte* vj = tex("vore_j1");
  for (int r = 0; r < 64; r++) {
    for (int c = 0; c < 64; c++) {
      int cur = vj[3 * (r * 64 + c)];
      int right = vj[3 * (r * 64 + (c + 1) % 64)];
      int down = vj[3 * (((r + 1) % 64) * 64 + c)];
      EXPECT_LE(std::abs(cur - right), 66);
      EXPECT_LE(std::abs(cur - down), 66);
    }
  }
}

TEST_F(MjCTextureTest, ProceduralBuiltinsCube) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="c_perlin" type="cube" builtin="perlin" width="64"
        frequency="2 2" seed="3" params="1 0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_perlin_y" type="cube" builtin="perlin" width="64"
        frequency="0 2" seed="3" params="1 0.5" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_perlin_warp" type="skybox" builtin="perlin" width="64"
        frequency="2 2" seed="3" warp="0.4" params="1 0.5" rgb1="0 0 0"
        rgb2="1 1 1"/>
      <texture name="c_grad_warp" type="cube" builtin="gradient" width="64"
        frequency="2 2" seed="3" warp="0.4" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_chk_warp" type="cube" builtin="checker" width="8"
        warp="0.4" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_chk8_ref" type="cube" builtin="checker" width="8"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_dome" type="cube" builtin="dome" width="5"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_vor" type="cube" builtin="voronoi" width="8"
        frequency="2 2" rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_waves" type="cube" builtin="waves" width="8"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_pyr" type="cube" builtin="pyramid" width="5"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_ramp" type="cube" builtin="ramp" width="5"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_grad_ref" type="cube" builtin="gradient" width="9"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_grad_inv" type="cube" builtin="gradient" width="9"
        rgb1="0 0 0" rgb2="1 1 1" invert="true"/>
      <texture name="c_grad_lvl" type="cube" builtin="gradient" width="9"
        rgb1="0 0 0" rgb2="1 1 1" levels="3"/>
      <texture name="c_grad_clip" type="cube" builtin="gradient" width="9"
        rgb1="0 0 0" rgb2="1 1 1" clip="0.4 0.6"/>
      <texture name="c_flt_inv" type="cube" builtin="flat" width="4"
        rgb1="0 0 0" rgb2="1 1 1" invert="true"/>
      <texture name="c_chk_inv" type="cube" builtin="checker" width="4"
        rgb1="0 0 0" rgb2="1 1 1" invert="true"/>
      <texture name="c_chk_ref" type="cube" builtin="checker" width="4"
        rgb1="0 0 0" rgb2="1 1 1"/>
      <texture name="c_perlin_1" type="cube" builtin="perlin" width="1"/>
      <texture name="c_waves_1" type="cube" builtin="waves" width="1"/>
      <texture name="c_pyr_1" type="cube" builtin="pyramid" width="1"/>
      <texture name="c_ramp_1" type="cube" builtin="ramp" width="1"/>
    </asset>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  auto tex = [&](const char* name) {
    int id = mj_name2id(m.get(), mjOBJ_TEXTURE, name);
    EXPECT_GE(id, 0) << name;
    return m->tex_data + m->tex_adr[id];
  };

  // frequency[0] == 0 falls back to frequency[1] on cube perlin
  EXPECT_EQ(std::memcmp(tex("c_perlin"), tex("c_perlin_y"), 6 * 64 * 64 * 3),
            0);

  // warped cube perlin differs from unwarped
  EXPECT_NE(std::memcmp(tex("c_perlin"), tex("c_perlin_warp"), 6 * 64 * 64 * 3),
            0);

  // perlin, warped perlin, and warped cube gradient stay continuous across
  // shared cube seams (+Z/+X, +Z/+Y) relative to interior single-texel steps
  constexpr int kW = 64;
  constexpr int kFace = kW * kW * 3;
  for (const char* name : {"c_perlin", "c_perlin_warp", "c_grad_warp"}) {
    const mjtByte* d = tex(name);
    int max_zx = 0, max_zy = 0, max_interior = 0;
    for (int f : {0, 2, 4}) {
      for (int r = 0; r < kW; r++) {
        for (int c = 1; c < kW; c++) {
          int dh = std::abs(d[f * kFace + 3 * (r * kW + c)] -
                            d[f * kFace + 3 * (r * kW + c - 1)]);
          int dv = std::abs(d[f * kFace + 3 * (c * kW + r)] -
                            d[f * kFace + 3 * ((c - 1) * kW + r)]);
          max_interior = std::max(max_interior, std::max(dh, dv));
        }
      }
    }
    for (int i = 0; i < kW; i++) {
      int pz_r = d[4 * kFace + 3 * (i * kW + (kW - 1))];
      int px_l = d[0 * kFace + 3 * (i * kW + 0)];
      max_zx = std::max(max_zx, std::abs(pz_r - px_l));
      int pz_t = d[4 * kFace + 3 * (0 * kW + i)];
      int py_b = d[2 * kFace + 3 * ((kW - 1) * kW + i)];
      max_zy = std::max(max_zy, std::abs(pz_t - py_b));
    }
    EXPECT_GT(max_interior, 0) << name;
    EXPECT_LE(max_zx, max_interior) << name;
    EXPECT_LE(max_zy, max_interior) << name;
  }

  // per-face procedural builtins repeat identically on all 6 faces
  for (auto [name, w] : std::array<std::pair<const char*, int>, 5>{{
           {"c_waves", 8},
           {"c_pyr", 5},
           {"c_ramp", 5},
           {"c_dome", 5},
           {"c_vor", 8},
       }}) {
    const mjtByte* d = tex(name);
    int bytes = w * w * 3;
    for (int f = 1; f < 6; f++) {
      EXPECT_EQ(std::memcmp(d, d + f * bytes, bytes), 0) << name;
    }
  }

  // cube gradient invert/levels, flat invert, checker invert
  const mjtByte* gr = tex("c_grad_ref");
  const mjtByte* gi = tex("c_grad_inv");
  const mjtByte* gl = tex("c_grad_lvl");
  for (int i = 0; i < 6 * 81; i++) {
    EXPECT_NEAR(gr[3 * i] + gi[3 * i], 255, 1);
    EXPECT_TRUE(gl[3 * i] == 0 || gl[3 * i] == 127 || gl[3 * i] == 255);
  }
  EXPECT_EQ(tex("c_grad_clip")[2 * 81 * 3], 0);
  EXPECT_EQ(tex("c_grad_clip")[3 * 81 * 3], 255);
  const mjtByte* fi = tex("c_flt_inv");
  EXPECT_EQ(fi[0], 255);         // +X inverted to rgb2
  EXPECT_EQ(fi[3 * 16 * 3], 0);  // -Y inverted to rgb1
  const mjtByte* cr = tex("c_chk_ref");
  const mjtByte* ci = tex("c_chk_inv");
  for (int i = 0; i < 6 * 16 * 3; i++) {
    EXPECT_EQ(cr[i] + ci[i], 255);
  }
  EXPECT_NE(std::memcmp(tex("c_chk_warp"), tex("c_chk8_ref"), 6 * 64 * 3), 0);
  for (const char* name : {"c_perlin_1", "c_waves_1", "c_pyr_1", "c_ramp_1"}) {
    const mjtByte* d = tex(name);
    for (int f = 0; f < 6; f++) {
      EXPECT_EQ(d[3 * f], d[3 * f + 1]) << name;
      EXPECT_EQ(d[3 * f + 1], d[3 * f + 2]) << name;
    }
  }
  for (const char* name : {"c_waves_1", "c_pyr_1", "c_ramp_1"}) {
    const mjtByte* d = tex(name);
    for (int f = 1; f < 6; f++) {
      EXPECT_EQ(std::memcmp(d, d + 3 * f, 3), 0) << name;
    }
  }
}

TEST_F(MjCTextureTest, ProceduralBuiltinsErrors) {
  auto expect_err = [](const string& attrs, const char* substr) {
    string xml =
        "<mujoco><asset><texture name=\"t\" type=\"2d\" width=\"4\" "
        "height=\"4\" " +
        attrs + "/></asset></mujoco>";
    std::array<char, 1024> error;
    EXPECT_THAT(LoadModelFromString(xml.c_str(), error.data(), error.size()),
                IsNull())
        << attrs;
    EXPECT_THAT(error.data(), HasSubstr(substr)) << attrs;
  };

  for (const char* freq : {"-1 1", "1 -1", "0 0", "1000001 1"}) {
    expect_err(string("builtin=\"perlin\" frequency=\"") + freq + "\"",
               "frequency");
  }
  for (const char* lvl : {"-1", "1", "1.9", "4.9"}) {
    expect_err(string("builtin=\"perlin\" levels=\"") + lvl + "\"", "levels");
  }
  for (const char* soft : {"-0.1", "1.1"}) {
    expect_err(string("builtin=\"perlin\" softness=\"") + soft + "\"",
               "softness");
    expect_err(
        string("builtin=\"perlin\" levels=\"4\" softness=\"") + soft + "\"",
        "softness");
  }
  expect_err("builtin=\"perlin\" warp=\"-0.1\"", "warp");
  expect_err("builtin=\"perlin\" warp=\"1000001\"", "warp");
  expect_err("builtin=\"perlin\" warp=\"1\" frequency=\"1e-7 1\"", "warp");
  expect_err("builtin=\"perlin\" warp=\"1\" frequency=\"1 1e-7\"", "warp");
  for (const char* clp : {"-0.1 1", "0 1.1", "0.5 0.5", "0.8 0.2"}) {
    expect_err(string("builtin=\"perlin\" clip=\"") + clp + "\"", "clip");
  }
  expect_err("builtin=\"perlin\" power=\"0\"", "power");
  expect_err("builtin=\"perlin\" power=\"-1\"", "power");
  expect_err("builtin=\"flat\" params=\"1\"", "at most 0");
  expect_err("builtin=\"gradient\" params=\"1\"", "at most 0");
  expect_err("builtin=\"checker\" params=\"1\"", "at most 0");
  expect_err("builtin=\"uniform\" params=\"1\"", "at most 0");
  expect_err("builtin=\"perlin\" params=\"1 0.5 2 3\"", "at most 3");
  expect_err("builtin=\"waves\" params=\"0 1 2\"", "at most 2");
  expect_err("builtin=\"pyramid\" params=\"0.1\"", "at most 0");
  expect_err("builtin=\"dome\" params=\"0.1 0.2\"", "at most 1");
  expect_err("builtin=\"voronoi\" params=\"0.5 0.1\"", "at most 1");
  expect_err("builtin=\"ramp\" params=\"0.5 0.1\"", "at most 1");
  expect_err("builtin=\"voronoiedge\" params=\"0.5 0.1 0.2\"", "at most 2");
  expect_err("builtin=\"voronoicell\" params=\"0.5 0.1 0.2\"", "at most 2");
  expect_err("builtin=\"dunes\" params=\"0 0.5 1\"", "at most 2");
  expect_err("builtin=\"brick\" params=\"0.1 0.2 0.3\"", "at most 2");
  expect_err("builtin=\"craters\" params=\"3 0.5 1\"", "at most 2");
  expect_err("builtin=\"perlin\" params=\"0\"", "octaves");
  expect_err("builtin=\"perlin\" params=\"17\"", "octaves");
  expect_err("builtin=\"perlin\" params=\"2.5\"", "octaves");
  expect_err("builtin=\"perlin\" params=\"2 -0.1\"", "gain");
  expect_err("builtin=\"perlin\" params=\"2 11\"", "gain");
  expect_err("builtin=\"perlin\" params=\"2 0.5 0.5\"", "lacunarity");
  expect_err("builtin=\"perlin\" params=\"2 0.5 1000001\"", "lacunarity");
  expect_err("builtin=\"perlin\" params=\"16 0.5 100\"", "lacunarity");
  expect_err("builtin=\"dome\" params=\"-0.1\"", "plateau");
  expect_err("builtin=\"dome\" params=\"1\"", "plateau");
  expect_err("builtin=\"ramp\" params=\"-0.1\"", "symmetry");
  expect_err("builtin=\"ramp\" params=\"1.1\"", "symmetry");
  expect_err("builtin=\"voronoi\" params=\"-0.1\"", "jitter");
  expect_err("builtin=\"voronoi\" params=\"1.1\"", "jitter");
  expect_err("builtin=\"voronoiedge\" params=\"0.5 1.1\"", "width");
  expect_err("builtin=\"voronoicell\" params=\"0.5 -0.1\"", "gap");
  expect_err("builtin=\"dunes\" params=\"0 1.1\"", "symmetry");
  expect_err("builtin=\"brick\" params=\"0.5\"", "mortar");
  expect_err("builtin=\"brick\" params=\"0.1 1.1\"", "variation");
  expect_err("builtin=\"craters\" params=\"0\"", "layers");
  expect_err("builtin=\"craters\" params=\"9\"", "layers");
  expect_err("builtin=\"craters\" params=\"2.5\"", "layers");
  expect_err("builtin=\"craters\" params=\"3 1.1\"", "density");

  // non-finite values via C spec API
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto expect_spec_err = [](mjtBuiltin builtin, double f0,
                            const std::vector<double>& params,
                            const char* substr) {
    mjSpec* spec = mj_makeSpec();
    mjsTexture* tex = mjs_addTexture(spec, nullptr);
    mjs_setName(tex->element, "t");
    tex->type = mjTEXTURE_2D;
    tex->builtin = builtin;
    tex->width = tex->height = 4;
    tex->frequency[0] = f0;
    if (!params.empty()) {
      mjs_setDouble(tex->params, params.data(), params.size());
    }
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec), HasSubstr(substr));
    mj_deleteSpec(spec);
  };
  expect_spec_err(mjBUILTIN_PERLIN, nan, {}, "frequency");
  expect_spec_err(mjBUILTIN_PERLIN, inf, {}, "frequency");
  expect_spec_err(mjBUILTIN_PERLIN, 1.0, {nan}, "octaves");
  expect_spec_err(mjBUILTIN_PERLIN, 1.0, {2.0, nan}, "gain");
  expect_spec_err(mjBUILTIN_PERLIN, 1.0, {2.0, 0.5, nan}, "lacunarity");
  expect_spec_err(mjBUILTIN_PERLIN, 1.0, {2.0, 0.5, inf}, "lacunarity");
  expect_spec_err(mjBUILTIN_WAVES, 1.0, {nan}, "phase_x");
  expect_spec_err(mjBUILTIN_WAVES, 1.0, {inf}, "phase_x");
  expect_spec_err(mjBUILTIN_WAVES, 1.0, {0.0, nan}, "phase_y");
  expect_spec_err(mjBUILTIN_PYRAMID, 1.0, {nan}, "at most 0");
  expect_spec_err(mjBUILTIN_RAMP, 1.0, {nan}, "symmetry");
  expect_spec_err(mjBUILTIN_RAMP, 1.0, {0.5, nan}, "at most 1");
  expect_spec_err(mjBUILTIN_DOME, 1.0, {nan}, "plateau");
  expect_spec_err(mjBUILTIN_VORONOI, 1.0, {nan}, "jitter");
  expect_spec_err(mjBUILTIN_DUNES, 1.0, {inf}, "angle");
  expect_spec_err(mjBUILTIN_BRICK, 1.0, {nan}, "mortar");
  expect_spec_err(mjBUILTIN_CRATERS, 1.0, {nan}, "layers");
  auto expect_mod_err = [](double warp, double c0, double c1, double power,
                           int levels, double softness, const char* substr) {
    mjSpec* spec = mj_makeSpec();
    mjsTexture* tex = mjs_addTexture(spec, nullptr);
    mjs_setName(tex->element, "t");
    tex->type = mjTEXTURE_2D;
    tex->builtin = mjBUILTIN_PERLIN;
    tex->width = tex->height = 4;
    tex->warp = warp;
    tex->clip[0] = c0;
    tex->clip[1] = c1;
    tex->power = power;
    tex->levels = levels;
    tex->softness = softness;
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec), HasSubstr(substr));
    mj_deleteSpec(spec);
  };
  expect_mod_err(nan, 0.0, 1.0, 1.0, 0, 0.0, "warp");
  expect_mod_err(inf, 0.0, 1.0, 1.0, 0, 0.0, "warp");
  expect_mod_err(0.0, nan, 1.0, 1.0, 0, 0.0, "clip");
  expect_mod_err(0.0, 0.0, nan, 1.0, 0, 0.0, "clip");
  expect_mod_err(0.0, 0.0, 1.0, nan, 0, 0.0, "power");
  expect_mod_err(0.0, 0.0, 1.0, inf, 0, 0.0, "power");
  expect_mod_err(0.0, 0.0, 1.0, 1.0, -1, 0.0, "levels");
  expect_mod_err(0.0, 0.0, 1.0, 1.0, 1, 0.0, "levels");
  expect_mod_err(0.0, 0.0, 1.0, 1.0, 4, nan, "softness");
  expect_mod_err(0.0, 0.0, 1.0, 1.0, 0, nan, "softness");
}

TEST_F(MjCTextureTest, BuiltinColorsAreClamped) {
  mjSpec* spec = mj_makeSpec();
  mjsTexture* texture = mjs_addTexture(spec, nullptr);
  mjs_setName(texture->element, "texture");
  texture->type = mjTEXTURE_2D;
  texture->builtin = mjBUILTIN_FLAT;
  texture->width = texture->height = 1;
  texture->rgb1[0] = -1;
  texture->rgb1[1] = 3;
  texture->rgb1[2] = std::numeric_limits<double>::quiet_NaN();
  MjModelPtr m(mj_compile(spec, nullptr));
  ASSERT_THAT(m.get(), NotNull()) << mjs_getError(spec);
  EXPECT_EQ(m->tex_data[0], 0);
  EXPECT_EQ(m->tex_data[1], 255);
  EXPECT_EQ(m->tex_data[2], 0);
  mj_deleteSpec(spec);
}

TEST_F(MjCTextureTest, BuiltinCubeTooLarge) {
  mjSpec* spec = mj_makeSpec();
  mjsTexture* texture = mjs_addTexture(spec, nullptr);
  mjs_setName(texture->element, "texture");
  texture->type = mjTEXTURE_CUBE;
  texture->builtin = mjBUILTIN_FLAT;
  texture->width = 50000;  // width^2 overflows int
  EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
  EXPECT_THAT(mjs_getError(spec), HasSubstr("width is too large"));
  mj_deleteSpec(spec);
}

TEST_F(MjCTextureTest, BuiltinMustHaveThreeChannels) {
  for (int nchannel : {1, 4}) {
    mjSpec* spec = mj_makeSpec();
    mjsTexture* texture = mjs_addTexture(spec, nullptr);
    mjs_setName(texture->element, "texture");
    texture->type = mjTEXTURE_2D;
    texture->builtin = mjBUILTIN_FLAT;
    texture->width = 2;
    texture->height = 1;
    texture->nchannel = nchannel;
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec),
                HasSubstr("builtin textures must have 3 channels"));
    mj_deleteSpec(spec);
  }
}

TEST_F(MjCTextureTest, CubeFromFileMustHaveThreeChannels) {
  // 1 x 1 RGB PNG file
  static constexpr unsigned char pixel[] = {
      0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d,
      0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
      0x08, 0x02, 0x00, 0x00, 0x00, 0x90, 0x77, 0x53, 0xde, 0x00, 0x00, 0x00,
      0x0c, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0xf8, 0xdf, 0xc0, 0x00,
      0x00, 0x04, 0x01, 0x01, 0x80, 0xfb, 0xd7, 0xcb, 0xf1, 0x00, 0x00, 0x00,
      0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};

  // load VFS on the heap
  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());
  mj_addBufferVFS(vfs.get(), "pixel.png", pixel, sizeof(pixel));
  mj_addBufferVFS(vfs.get(), "blob.ktx", pixel, 1);

  // a KTX file is loaded as a single-channel blob, whatever nchannel is
  struct Case {
    const char* file;
    int nchannel;
  };
  const Case cases[] = {{"pixel.png", 1}, {"pixel.png", 4}, {"blob.ktx", 3}};
  for (const Case& c : cases) {
    for (bool separate : {false, true}) {
      mjSpec* spec = mj_makeSpec();
      mjsTexture* texture = mjs_addTexture(spec, nullptr);
      mjs_setName(texture->element, "texture");
      texture->type = mjTEXTURE_CUBE;
      texture->nchannel = c.nchannel;
      if (separate) {
        mjs_setInStringVec(texture->cubefiles, 0, c.file);
      } else {
        mjs_setString(texture->file, c.file);
      }
      EXPECT_THAT(mj_compile(spec, vfs.get()), IsNull());
      EXPECT_THAT(mjs_getError(spec), HasSubstr("must have 3 channels"));
      mj_deleteSpec(spec);
    }
  }
  mj_deleteVFS(vfs.get());
}

// the spec does not keep the pixels of its textures between compilations: a
// file, a builtin and a buffer texture compile to the same tex_data every time,
// with and without the asset cache
TEST_F(MjCTextureTest, PixelsSameAfterRecompile) {
  // 1 x 1 RGB PNG file
  static constexpr unsigned char pixel[] = {
      0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d,
      0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
      0x08, 0x02, 0x00, 0x00, 0x00, 0x90, 0x77, 0x53, 0xde, 0x00, 0x00, 0x00,
      0x0c, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0xf8, 0xdf, 0xc0, 0x00,
      0x00, 0x04, 0x01, 0x01, 0x80, 0xfb, 0xd7, 0xcb, 0xf1, 0x00, 0x00, 0x00,
      0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};
  static constexpr std::byte buffer[] = {
      std::byte{1},  std::byte{2},  std::byte{3},  std::byte{11},
      std::byte{12}, std::byte{13}, std::byte{21}, std::byte{22},
      std::byte{23}, std::byte{31}, std::byte{32}, std::byte{33}};

  auto vfs = std::make_unique<mjVFS>();
  mj_defaultVFS(vfs.get());
  mj_addBufferVFS(vfs.get(), "pixel.png", pixel, sizeof(pixel));

  mjSpec* spec = mj_makeSpec();
  mjsTexture* file = mjs_addTexture(spec, nullptr);
  mjs_setName(file->element, "file");
  file->type = mjTEXTURE_2D;
  mjs_setString(file->file, "pixel.png");
  mjsTexture* builtin = mjs_addTexture(spec, nullptr);
  mjs_setName(builtin->element, "builtin");
  builtin->type = mjTEXTURE_2D;
  builtin->builtin = mjBUILTIN_CHECKER;
  builtin->width = 4;
  builtin->height = 4;
  mjsTexture* buffered = mjs_addTexture(spec, nullptr);
  mjs_setName(buffered->element, "buffer");
  buffered->type = mjTEXTURE_2D;
  buffered->width = 2;
  buffered->height = 2;
  buffered->nchannel = 3;
  buffered->hflip = 1;
  mjs_setBuffer(buffered->data, buffer, sizeof(buffer));

  mjModel* m = mj_compile(spec, vfs.get());
  ASSERT_THAT(m, NotNull()) << mjs_getError(spec);
  ASSERT_EQ(m->ntex, 3);
  ASSERT_EQ(m->ntexdata, 3 + 48 + 12);
  std::vector<mjtByte> expected(m->tex_data, m->tex_data + m->ntexdata);
  EXPECT_EQ(expected[0], 255);             // the pixel of the file is red
  EXPECT_EQ(expected[m->tex_adr[2]], 11);  // the buffer is flipped

  // recompile with a warm cache, then with a cold one, then compile again
  for (int i = 0; i < 3; i++) {
    if (i == 1) mj_clearCache(mj_getCache());
    if (i < 2) {
      ASSERT_EQ(mj_recompile(spec, vfs.get(), m, nullptr), 0)
          << mjs_getError(spec);
    } else {
      mj_deleteModel(m);
      m = mj_compile(spec, vfs.get());
      ASSERT_THAT(m, NotNull()) << mjs_getError(spec);
    }
    ASSERT_EQ(m->ntexdata, expected.size()) << i;
    EXPECT_EQ(std::vector<mjtByte>(m->tex_data, m->tex_data + m->ntexdata),
              expected)
        << i;
  }

  mj_deleteModel(m);
  mj_deleteSpec(spec);
  mj_deleteVFS(vfs.get());
}

// ------------- test quaternion normalization----------------------------------

using QuatNorm = MujocoTest;

TEST_F(QuatNorm, QuatNotNormalized) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site quat="1 2 2 4"/>
      <camera quat="1 2 2 4"/>
      <body quat="1 2 2 4">
        <geom quat="1 2 2 4" size="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(AsVector(m->body_quat + 4, 4),
              ElementsAre(1. / 5, 2. / 5, 2. / 5, 4. / 5));
  EXPECT_THAT(AsVector(m->geom_quat, 4),
              ElementsAre(1. / 5, 2. / 5, 2. / 5, 4. / 5));
  EXPECT_THAT(AsVector(m->site_quat, 4),
              ElementsAre(1. / 5, 2. / 5, 2. / 5, 4. / 5));
  EXPECT_THAT(AsVector(m->cam_quat, 4),
              ElementsAre(1. / 5, 2. / 5, 2. / 5, 4. / 5));
}

// ------------- test camera specifications ------------------------------------

using CameraSpecTest = MujocoTest;

TEST_F(CameraSpecTest, FovyLimits) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <camera fovy="180"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), IsNull()) << error.data();
  EXPECT_THAT(error.data(), HasSubstr("fovy too large"));
  EXPECT_THAT(error.data(), HasSubstr("line 6"));
}

TEST_F(CameraSpecTest, FovyErrorFormatsDouble) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <camera name="wide" fovy="180.5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), IsNull());
  EXPECT_THAT(
      error.data(),
      HasSubstr("fovy too large in camera 'wide' (id = 0, value = 180.5)"));
}

TEST_F(CameraSpecTest, DuplicatedFocalIgnorePixel) {
  static constexpr char xml[] = R"(
  <mujoco>
    <visual>
      <map znear="0.01"/>
    </visual>
    <worldbody>
      <body>
        <geom size="1"/>
        <camera focal="8e-3 8e-3" focalpixel="100 100"
                resolution="1920 1200" sensorsize="9.6e-3 6e-3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), NotNull()) << error.data();
  EXPECT_NEAR(m->cam_intrinsic[0], 5e-4, 1e-6);  // focal length in meters (x)
  EXPECT_NEAR(m->cam_intrinsic[1], 5e-4, 1e-6);  // focal length in meters (y)
}

TEST_F(CameraSpecTest, FovyFromResolution) {
  static constexpr char xml[] = R"(
  <mujoco>
    <visual>
      <map znear="0.01"/>
    </visual>
    <worldbody>
      <body>
        <geom size="1"/>
        <!-- 8mm focal length lenses -->
        <camera focal="8e-3 8e-3" resolution="1920 1200" sensorsize="9.6e-3 6e-3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), NotNull()) << error.data();
  EXPECT_NEAR(m->cam_fovy[0], 41.112, 1e-3);
  EXPECT_NEAR(m->cam_intrinsic[0], 8e-3, 1e-6);  // focal length in meters (x)
  EXPECT_NEAR(m->cam_intrinsic[1], 8e-3, 1e-6);  // focal length in meters (y)
  EXPECT_EQ(m->cam_intrinsic[2], 0);  // principal point in meters (x)
  EXPECT_EQ(m->cam_intrinsic[3], 0);  // principal point in meters (y)
}

TEST_F(CameraSpecTest, FovyFromResolutionPixel) {
  static constexpr char xml[] = R"(
  <mujoco>
    <visual>
      <map znear="0.01"/>
    </visual>
    <worldbody>
      <body>
        <geom size="1"/>
        <!-- 8mm focal length lenses -->
        <camera focalpixel="1600 1600" resolution="1920 1200" sensorsize="9.6e-3 6e-3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), NotNull()) << error.data();
  EXPECT_NEAR(m->cam_fovy[0], 41.112, 1e-3);
  EXPECT_NEAR(m->cam_intrinsic[0], 8e-3, 1e-6);  // focal length in meters (x)
  EXPECT_NEAR(m->cam_intrinsic[1], 8e-3, 1e-6);  // focal length in meters (y)
  EXPECT_EQ(m->cam_intrinsic[2], 0);  // principal point in meters (x)
  EXPECT_EQ(m->cam_intrinsic[3], 0);  // principal point in meters (y)
}

TEST_F(CameraSpecTest, ParentTargetingNull) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom size="1"/>
      <camera mode="targetbody" target="world"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), NotNull()) << error.data();
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  // orientation can't be decided so we get an arbitrary but valid xmat
  // (camera pointed towards the negative x-axis)
  EXPECT_THAT(AsVector(data->cam_xmat, 9),
              ElementsAre(0, 0, 1, 1, 0, 0, 0, 1, 0));
}

TEST_F(CameraSpecTest, ParentTargeting) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom size="1"/>
      <camera pos="1 1 0" mode="targetbody" target="world"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), NotNull()) << error.data();
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  // expect negative z-axis to point from camera to world
  EXPECT_FLOAT_EQ(data->cam_xmat[2], mju_sqrt(0.5));
  EXPECT_FLOAT_EQ(data->cam_xmat[5], mju_sqrt(0.5));
  EXPECT_FLOAT_EQ(data->cam_xmat[8], 0);
}

// ------------- test actuator order -------------------------------------------

using ActuatorTest = MujocoTest;

// The dynamics read their inputs without checks.
TEST_F(ActuatorTest, DynamicsRequireMatchingInputs) {
  const std::string prefix = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" gaintype="dcmotor" gainprm="2 0.05" )";
  const std::string suffix = R"(/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;

  // integrator: one activation per input
  std::string xml = prefix + R"(dyntype="integrator" input="pos vel")" + suffix;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("one activation per input"));

  // filter: reads the first input
  xml = prefix + R"(dyntype="filter" dynprm="1" input="none")" + suffix;
  model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("require an input"));
}

TEST_F(ActuatorTest, ActuatorOrderDoesntMatter) {
  static constexpr char xml1[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" dyntype="filter"/>
      <general joint="hinge"/>
    </actuator>
  </mujoco>
  )";
  static constexpr char xml2[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge"/>
      <general joint="hinge" dyntype="filter"/>
    </actuator>
  </mujoco>
  )";
  MjModelPtr model1 = LoadModelFromString(xml1, nullptr, 0);
  MjDataPtr data1 = MakeData(model1);
  MjModelPtr model2 = LoadModelFromString(xml2, nullptr, 0);
  MjDataPtr data2 = MakeData(model2);

  // check activation indexing
  EXPECT_EQ(model1->actuator_actadr[0], 0);
  EXPECT_EQ(model1->actuator_actadr[1], -1);
  EXPECT_EQ(model2->actuator_actadr[0], -1);
  EXPECT_EQ(model2->actuator_actadr[1], 0);

  // integrate both models, flipping the controls
  while (data1->time < 1) {
    data1->ctrl[0] = data1->time;
    data1->ctrl[1] = -data1->time;
    mj_step(model1.get(), data1.get());
  }
  while (data2->time < 1) {
    data2->ctrl[0] = -data2->time;
    data2->ctrl[1] = data2->time;
    mj_step(model2.get(), data2.get());
  }

  // expect states to match exactly
  EXPECT_EQ(data1->qpos[0], data2->qpos[0]);
  EXPECT_EQ(data1->qvel[0], data2->qvel[0]);
  EXPECT_EQ(data1->act[0], data2->act[0]);
}

// ------------- test inheritrange attribute ----------------------------------

using InheritrangeTest = MujocoTest;

TEST_F(InheritrangeTest, ErrorIfTargetMissingRange) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="jnt"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <position joint="jnt" inheritrange="1"/>
    </actuator>
  </mujoco>

  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("target 'jnt' has no range defined"));
}

TEST_F(InheritrangeTest, WorksForDegrees) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="jnt" range="90 180"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <position joint="jnt" inheritrange="1"/>
    </actuator>
  </mujoco>

  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_MJTNUM_EQ(model->actuator_ctrlrange[0], mjPI / 2);
  EXPECT_MJTNUM_EQ(model->actuator_ctrlrange[1], mjPI);
}

// ------------- test actlimited and actrange fields ---------------------------

using ActRangeTest = MujocoTest;

TEST_F(ActRangeTest, ActRangeParsed) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general dyntype="integrator" joint="hinge" actlimited="true" actrange="-1 1.5"/>
    </actuator>
  </mujoco>
  )";
  MjModelPtr m = LoadModelFromString(xml, nullptr, 0);
  EXPECT_EQ(m->actuator_actlimited[0], 1);
  EXPECT_EQ(m->actuator_actrange[0], -1);
  EXPECT_EQ(m->actuator_actrange[1], 1.5);
}

TEST_F(ActRangeTest, ActRangeBad) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general dyntype="integrator" joint="hinge" actlimited="true" actrange="1 -1"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actrange"));
  EXPECT_THAT(error.data(), HasSubstr("line 10"));
}

TEST_F(ActRangeTest, ActRangeUndefined) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general dyntype="integrator" joint="hinge" actlimited="true"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actrange"));
  EXPECT_THAT(error.data(), HasSubstr("line 10"));
}

TEST_F(ActRangeTest, ActRangeNoDyntype) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="hinge"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" actlimited="true" actrange="-1 1"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(),
              HasSubstr("actrange specified but dyntype is 'none'"));
}

TEST_F(ActRangeTest, ActRangeDefaultsPropagate) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01"/>
    <default>
      <general dyntype="integrator" actlimited="true" actrange="-1 1"/>
      <default class="dclass">
        <general actlimited="false" actrange="2 3"/>
      </default>
    </default>
    <worldbody>
      <body>
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="slide"/>
      <general joint="slide" class="dclass"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());

  // first actuator
  EXPECT_THAT(model->actuator_actlimited[0], 1);
  EXPECT_THAT(model->actuator_actrange[0], -1);
  EXPECT_THAT(model->actuator_actrange[1], 1);

  // // second actuator
  EXPECT_THAT(model->actuator_actlimited[1], 0);
  EXPECT_THAT(model->actuator_actrange[2], 2);
  EXPECT_THAT(model->actuator_actrange[3], 3);
}

// ---------------------------- test actdim ------------------------------------

using ActDimTest = MujocoTest;

TEST_F(ActDimTest, BiggerThanOneOnlyForUser) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="hinge"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" actdim="2"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());

  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(),
              HasSubstr("actdim > 1 is only allowed for dyntype 'user'"));
}

TEST_F(ActDimTest, NonzeroNotAllowedInStateless) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="hinge"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" actdim="1"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());

  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actdim 1 in stateless"));
  EXPECT_THAT(error.data(), HasSubstr("line 10"));
}

TEST_F(ActDimTest, ZeroNotAllowedInStateful) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="hinge"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" dyntype="filter" actdim="0"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());

  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actdim 0 in stateful"));
  EXPECT_THAT(error.data(), HasSubstr("line 10"));
}

TEST_F(ActDimTest, DCMotorMustMatchParameters) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="hinge"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" dyntype="dcmotor" gaintype="dcmotor"
               biastype="dcmotor" actearly="true" gainprm="1 1"
               dynprm="0 0 1 1"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  // unauthored actdim < 0 is inferred from enabled slots
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_EQ(model->na, 1);

  // explicit mismatching actdim >= 0 is rejected
  std::string bad_xml = xml;
  bad_xml.replace(bad_xml.find("dynprm="), 0, "actdim=\"2\" ");
  model = LoadModelFromString(bad_xml.c_str(), error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("DC motor parameters in actuator '' (id "
                                      "= 0) require actdim 1, got 2"));

  // DC motor gain or bias with another dynamics type must also match slots
  static constexpr char bad_gain_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="hinge"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" dyntype="integrator" gaintype="dcmotor"
               gainprm="1 1" dynprm="0"/>
    </actuator>
  </mujoco>
  )";
  model = LoadModelFromString(bad_gain_xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("require actdim 0, got 1"));

  static constexpr char bad_bias_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="hinge"/>
      </body>
    </worldbody>
    <actuator>
      <general joint="hinge" biastype="dcmotor" dynprm="0 0 0 0 0 1"/>
    </actuator>
  </mujoco>
  )";
  model = LoadModelFromString(bad_bias_xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("require actdim 1, got 0"));
}

// ------------- test nuser_xxx fields -----------------------------------------

using UserDataTest = MujocoTest;

TEST_F(UserDataTest, NBodyTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_body="2"/>
    <worldbody>
      <body user="1 2 3"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_body"));
  EXPECT_THAT(error.data(), HasSubstr("line 5"));
}

TEST_F(UserDataTest, NJointTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_jnt="2"/>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint user="1 2 3"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_jnt"));
  EXPECT_THAT(error.data(), HasSubstr("line 7"));
}

TEST_F(UserDataTest, NGeomTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_geom="2"/>
    <worldbody>
      <geom size="1" user="1 2 3"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_geom"));
  EXPECT_THAT(error.data(), HasSubstr("line 5"));
}

TEST_F(UserDataTest, NSiteTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_site="2"/>
    <worldbody>
      <site user="1 2 3"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_site"));
  EXPECT_THAT(error.data(), HasSubstr("line 5"));
}

TEST_F(UserDataTest, NCameraTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_cam="2"/>
    <worldbody>
      <camera user="1 2 3"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_cam"));
  EXPECT_THAT(error.data(), HasSubstr("line 5"));
}

TEST_F(UserDataTest, NTendonTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_tendon="2"/>
    <worldbody>
      <site name="a"/>
      <site name="b"/>
    </worldbody>
    <tendon>
      <spatial user="1 2 3">
        <site site="a"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_tendon"));
  EXPECT_THAT(error.data(), HasSubstr("line 9"));
}

TEST_F(UserDataTest, NActuatorTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_actuator="2"/>
    <worldbody>
      <body>
        <geom size="1"/>
        <joint name="a"/>
      </body>
    </worldbody>
    <actuator>
      <motor joint="a" user="1 2 3"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_actuator"));
  EXPECT_THAT(error.data(), HasSubstr("line 11"));
}

TEST_F(UserDataTest, NSensorTooSmall) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size nuser_sensor="2"/>
    <worldbody>
      <site name="a"/>
    </worldbody>
    <sensor>
      <accelerometer site="a" user="1 2 3"/>
    </sensor>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("nuser_sensor"));
  EXPECT_THAT(error.data(), HasSubstr("line 8"));
}

// ------------- test for auto parsing of *limited fields ----------------------

using LimitedTest = MujocoTest;

constexpr char kKeyAutoLimits[] = "user/testdata/auto_limits.xml";

// check joint limit values when automatically inferred based on range
TEST_F(LimitedTest, JointLimited) {
  const string path = GetTestDataFilePath(kKeyAutoLimits);
  std::array<char, 1024> err;
  mjModel* model = mj_loadXML(path.c_str(), nullptr, err.data(), err.size());
  ASSERT_THAT(model, NotNull()) << err.data();

  // see `user/testdata/auto_limits.xml` for expected values
  for (int i = 0; i < model->njnt; i++) {
    EXPECT_EQ(model->jnt_limited[i], (mjtBool)model->jnt_user[i])
        << i << " " << (int)model->jnt_limited[i] << " "
        << (int)model->jnt_user[i];
  }

  mj_deleteModel(model);
}

TEST_F(LimitedTest, ErrorIfLimitedMissingOnJoint) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler autolimits="false"/>
    <worldbody>
      <body>
        <joint user="1" range="0 1"/>
        <geom size="1"/>
      </body>
    </worldbody>
  </mujoco>

  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("limited"));
  EXPECT_THAT(error.data(), HasSubstr("line 6"));
}

TEST_F(LimitedTest, ExplicitLimitedFalseIsOk) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler autolimits="false"/>
    <worldbody>
      <body>
        <joint user="1" limited="false" range="0 1"/>
        <geom size="1"/>
      </body>
    </worldbody>
  </mujoco>

  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();

  EXPECT_EQ(model->jnt_limited[0], 0);
}

TEST_F(LimitedTest, ErrorIfLimitedMissingOnTendon) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler autolimits="false"/>
    <worldbody>
      <body>
        <joint type="slide"/>
        <geom size="1"/>
        <site name="s1"/>
      </body>
      <site name="s2"/>
    </worldbody>
    <tendon>
      <spatial range="-1 1">
        <site site="s1"/>
        <site site="s2"/>
      </spatial>
    </tendon>
  </mujoco>

  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("limited"));
  EXPECT_THAT(error.data(), HasSubstr("tendon"));
  EXPECT_THAT(error.data(), HasSubstr("line 13"));
}

TEST_F(LimitedTest, ErrorIfForceLimitedMissingOnActuator) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler autolimits="false"/>
    <worldbody>
      <body>
        <joint type="slide" name="J1"/>
        <geom size="1"/>
      </body>
    </worldbody>
    <actuator>
      <position joint="J1" forcerange="0 100"/>
    </actuator>
  </mujoco>

  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("forcelimited"));
  EXPECT_THAT(error.data(), HasSubstr("forcerange"));
  EXPECT_THAT(error.data(), HasSubstr("actuator"));
  EXPECT_THAT(error.data(), HasSubstr("line 11"));
}

TEST_F(LimitedTest, ErrorIfActuatorForceLimitedMissingOnJoint) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler autolimits="false"/>
    <worldbody>
      <body>
        <joint user="1" actuatorfrcrange="0 1"/>
        <geom size="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("actuatorfrclimited"));
  EXPECT_THAT(error.data(), HasSubstr("line 6"));
}

// ------------- tests for tendon ----------------------------------------------

using TendonTest = MujocoTest;

// model with one tendon (attributes and path given) and optional actuators
static std::string CableModel(const std::string& tendon,
                              const std::string& actuators = "") {
  return R"(
  <mujoco>
    <worldbody>
      <site name="a"/>
      <body pos="1 0 0">
        <joint name="j" type="slide"/>
        <geom size=".1"/>
        <site name="b"/>
      </body>
    </worldbody>
    <tendon>
      )" +
         tendon + R"(
    </tendon>
    <actuator>
      )" +
         actuators + R"(
    </actuator>
  </mujoco>
  )";
}

// a cable with zero stiffness has zero tension, so its damping has no effect
TEST_F(TendonTest, ZeroStiffnessCableDampingWarns) {
  const std::string path = R"(<site site="a"/><site site="b"/>)";
  const std::vector<std::pair<std::string, std::string>> damped = {
      {R"(<spatial name="c" springlength="0 .5" damping="2">)" + path +
           "</spatial>",
       ""},
      {R"(<spatial name="c" springlength="0 .5" damping="0 1">)" + path +
           "</spatial>",
       ""},
      {R"(<spatial name="c" springlength="0 .5">)" + path + "</spatial>",
       R"(<general tendon="c" damping="3"/>)"},
      {R"(<spatial name="c" springlength="0 .5">)" + path + "</spatial>",
       R"(<general tendon="c" damping="0 0 1"/>)"},
  };
  for (const auto& [tendon, actuators] : damped) {
    mock_warning_handler.ExpectWarnings("zero stiffness");
    std::array<char, 1024> error;
    MjModelPtr model = LoadModelFromString(CableModel(tendon, actuators),
                                           error.data(), error.size());
    ASSERT_THAT(model.get(), NotNull()) << error.data();
    EXPECT_THAT(error.data(), HasSubstr("zero stiffness"))
        << tendon << actuators;
    EXPECT_THAT(error.data(), HasSubstr("Element name 'c'"))
        << tendon << actuators;
    testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);
  }
}

TEST_F(TendonTest, ZeroStiffnessCableWarningOnlyWhenDampingIsLost) {
  const std::string path = R"(<site site="a"/><site site="b"/>)";
  const std::vector<std::pair<std::string, std::string>> silent = {
      // stiffness or polynomial stiffness
      {R"(<spatial springlength="0 .5" stiffness="10" damping="2">)" + path +
           "</spatial>",
       ""},
      {R"(<spatial springlength="0 .5" stiffness="0 10" damping="2">)" + path +
           "</spatial>",
       ""},
      // not a cable
      {R"(<spatial springlength=".1 .5" damping="2">)" + path + "</spatial>",
       ""},
      {R"(<spatial springlength="0 0" damping="2">)" + path + "</spatial>", ""},
      {R"(<fixed springlength="0 .5" damping="2"><joint joint="j" coef="1"/></fixed>)",
       ""},
      // no damping
      {R"(<spatial name="c" springlength="0 .5">)" + path + "</spatial>",
       R"(<general tendon="c"/>)"},
  };
  for (const auto& [tendon, actuators] : silent) {
    std::array<char, 1024> error;
    MjModelPtr model = LoadModelFromString(CableModel(tendon, actuators),
                                           error.data(), error.size());
    ASSERT_THAT(model.get(), NotNull()) << error.data();
    EXPECT_STREQ(error.data(), "") << tendon << actuators;
  }
}

TEST_F(TendonTest, SiteBetweenPulleyNotAllowed) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="1"/>
      <site name="2"/>
      <site name="3"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="1"/>
        <pulley divisor="1"/>
        <site site="3"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("needs a neighbor that is not a pulley"));
  EXPECT_THAT(error.data(), HasSubstr("line 9"));
}

TEST_F(TendonTest, PulleyZeroDivisorRejected) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="1" pos="0 0 0"/>
      <site name="2" pos="0 0 1"/>
      <site name="3" pos="1 0 0"/>
      <site name="4" pos="1 0 1"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="1"/>
        <site site="2"/>
        <pulley divisor="0"/>
        <site site="3"/>
        <site site="4"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("pulley divisor must be positive"));
}

TEST_F(TendonTest,
       FixedTendonRejectsNegativeArmatureNonScalarAndDuplicateJoints) {
  static constexpr char xml_neg_armature[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j1" type="hinge"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t" armature="-1">
        <joint joint="j1" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m1 =
      LoadModelFromString(xml_neg_armature, error.data(), error.size());
  EXPECT_THAT(m1.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("tendon armature cannot be negative"));

  static constexpr char xml_ball_joint[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="jball" type="ball"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t">
        <joint joint="jball" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  MjModelPtr m2 =
      LoadModelFromString(xml_ball_joint, error.data(), error.size());
  EXPECT_THAT(m2.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("must be slide or hinge"));

  static constexpr char xml_dup_joint[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j1" type="hinge"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t">
        <joint joint="j1" coef="1"/>
        <joint joint="j1" coef="2"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  MjModelPtr m3 =
      LoadModelFromString(xml_dup_joint, error.data(), error.size());
  EXPECT_THAT(m3.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("is repeated"));

  // Attached child with prefix: ball joint must not fall back to unprefixed
  // hinge joint with the same base name during ResolveReferences.
  static constexpr char xml_parent[] = R"(
  <mujoco>
    <worldbody>
      <body name="parent_b">
        <joint name="j1" type="hinge"/>
        <geom size="0.1"/>
      </body>
      <frame name="mount"/>
    </worldbody>
  </mujoco>
  )";
  static constexpr char xml_child[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint name="j1" type="ball"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t">
        <joint joint="j1" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  mjSpec* parent =
      mj_parseXMLString(xml_parent, nullptr, error.data(), error.size());
  ASSERT_THAT(parent, NotNull()) << error.data();
  mjSpec* child =
      mj_parseXMLString(xml_child, nullptr, error.data(), error.size());
  ASSERT_THAT(child, NotNull()) << error.data();
  mjsFrame* mount = mjs_findFrame(parent, "mount");
  ASSERT_THAT(mount, NotNull());
  ASSERT_THAT(mjs_attach(mount->element, child->element, "p_", ""), NotNull());
  mjModel* m4 = mj_compile(parent, nullptr);
  EXPECT_THAT(m4, IsNull());
  EXPECT_THAT(mjs_getError(parent), HasSubstr("joint 'p_j1'"));
  EXPECT_THAT(mjs_getError(parent), HasSubstr("must be slide or hinge"));
  if (m4) {
    mj_deleteModel(m4);
  }
  mj_deleteSpec(child);
  mj_deleteSpec(parent);
}

TEST_F(TendonTest, ActuatorArmatureRejectsGeomWrappingTendon) {
  for (const char* geom_type : {"sphere", "cylinder"}) {
    std::string xml = std::string(R"(
    <mujoco>
      <worldbody>
        <site name="s0" pos="-0.12 0 0.9"/>
        <body name="link" pos="0 0 1">
          <joint name="j1" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.02"/>
          <geom name="wrap" type=")") +
                      geom_type +
                      R"(" size="0.06 0.06" pos="0 0 -0.15"/>
          <site name="s2" pos="0.12 0 -0.25"/>
        </body>
      </worldbody>
      <tendon>
        <spatial name="wrap_ten">
          <site site="s0"/>
          <geom geom="wrap"/>
          <site site="s2"/>
        </spatial>
      </tendon>
      <actuator>
        <motor name="wrap_act" tendon="wrap_ten" armature="0.05"/>
      </actuator>
    </mujoco>
    )";
    std::array<char, 1024> error;
    MjModelPtr m = LoadModelFromString(xml.c_str(), error.data(), error.size());
    EXPECT_THAT(m.get(), IsNull()) << geom_type;
    EXPECT_THAT(error.data(), HasSubstr("wrap_ten"));
    EXPECT_THAT(error.data(), HasSubstr("wrap_act"));
    EXPECT_THAT(error.data(), HasSubstr("geom wrapping"));
  }

  // spool wrap with actuator armature is also rejected
  {
    static constexpr char xml_spool[] = R"(
    <mujoco>
      <worldbody>
        <site name="s0" pos="0.2 0 0"/>
        <body name="drum">
          <joint name="j1"/>
          <geom name="g" type="cylinder" size="0.05 0.05"/>
          <site name="s1" pos="0.05 0 0"/>
        </body>
      </worldbody>
      <tendon>
        <spatial name="spool_ten">
          <site site="s1"/>
          <geom geom="g" turns="1"/>
          <site site="s0"/>
        </spatial>
      </tendon>
      <actuator>
        <motor name="spool_act" tendon="spool_ten" armature="0.05"/>
      </actuator>
    </mujoco>
    )";
    std::array<char, 1024> error;
    MjModelPtr m = LoadModelFromString(xml_spool, error.data(), error.size());
    EXPECT_THAT(m.get(), IsNull());
    EXPECT_THAT(error.data(), HasSubstr("spool_ten"));
    EXPECT_THAT(error.data(), HasSubstr("spool_act"));
    EXPECT_THAT(error.data(), HasSubstr("geom wrapping"));
  }

  // control: zero actuator armature on geom-wrapping tendon compiles
  {
    static constexpr char xml_ok[] = R"(
    <mujoco>
      <worldbody>
        <site name="s0" pos="-0.12 0 0.9"/>
        <body name="link" pos="0 0 1">
          <joint name="j1" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.02"/>
          <geom name="wrap" size="0.06" pos="0 0 -0.15"/>
          <site name="s2" pos="0.12 0 -0.25"/>
        </body>
      </worldbody>
      <tendon>
        <spatial name="wrap_ten">
          <site site="s0"/>
          <geom geom="wrap"/>
          <site site="s2"/>
        </spatial>
      </tendon>
      <actuator>
        <motor name="wrap_act" tendon="wrap_ten"/>
      </actuator>
    </mujoco>
    )";
    std::array<char, 1024> error;
    MjModelPtr m = LoadModelFromString(xml_ok, error.data(), error.size());
    EXPECT_THAT(m.get(), NotNull()) << error.data();
  }
}

TEST_F(TendonTest, TendonArmatureWarnsOnMultiBranchAndMultiTree) {
  const std::vector<std::pair<const char*, const char*>> warned = {
      // spatial tendon with own armature spanning sibling branches
      {"cross_spatial", R"(
      <mujoco>
        <worldbody>
          <body name="base">
            <joint name="j0"/>
            <geom size="0.05"/>
            <body name="armA" pos="0.1 0 0">
              <joint name="jA" axis="0 1 0"/>
              <geom size="0.05"/>
              <site name="sA" pos="0.2 0 0"/>
            </body>
            <body name="armB" pos="-0.1 0 0">
              <joint name="jB" axis="1 0 0"/>
              <geom size="0.05"/>
              <site name="sB" pos="-0.2 0 0"/>
            </body>
          </body>
        </worldbody>
        <tendon>
          <spatial name="cross_spatial" armature="0.8">
            <site site="sA"/>
            <site site="sB"/>
          </spatial>
        </tendon>
      </mujoco>
      )"},
      // fixed tendon with own armature spanning two trees
      {"two_tree_fixed", R"(
      <mujoco>
        <worldbody>
          <body>
            <joint name="j1" type="slide"/>
            <geom size="0.1"/>
          </body>
          <body>
            <joint name="j2" type="slide"/>
            <geom size="0.1"/>
          </body>
        </worldbody>
        <tendon>
          <fixed name="two_tree_fixed" armature="1.0">
            <joint joint="j1" coef="1"/>
            <joint joint="j2" coef="-1"/>
          </fixed>
        </tendon>
      </mujoco>
      )"},
      // actuator armature on sibling-branch fixed tendon
      {"act_fixed", R"(
      <mujoco>
        <worldbody>
          <body name="base">
            <joint name="j0"/>
            <geom size="0.05"/>
            <body name="a" pos="0.1 0 0">
              <joint name="jA"/>
              <geom size="0.05"/>
            </body>
            <body name="b" pos="-0.1 0 0">
              <joint name="jB"/>
              <geom size="0.05"/>
            </body>
          </body>
        </worldbody>
        <tendon>
          <fixed name="act_fixed">
            <joint joint="jA" coef="1"/>
            <joint joint="jB" coef="1"/>
          </fixed>
        </tendon>
        <actuator>
          <motor tendon="act_fixed" armature="0.5"/>
        </actuator>
      </mujoco>
      )"},
  };
  for (const auto& [name, xml] : warned) {
    mock_warning_handler.ExpectWarnings(
        "inertial coupling between branches is not modeled");
    std::array<char, 1024> error;
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error.data(), error.size());
    ASSERT_THAT(spec, NotNull()) << name << ": " << error.data();
    mjModel* m = mj_compile(spec, nullptr);
    ASSERT_THAT(m, NotNull()) << name << ": " << mjs_getError(spec);
    EXPECT_EQ(mjs_numWarnings(spec), 1) << name;
    EXPECT_THAT(mjs_getWarning(spec, 0), HasSubstr(name));
    EXPECT_THAT(mjs_getWarning(spec, 0),
                HasSubstr("inertial coupling between branches is not modeled"));
    mj_deleteModel(m);
    mj_deleteSpec(spec);

    MjModelPtr m2 = LoadModelFromString(xml, error.data(), error.size());
    ASSERT_THAT(m2.get(), NotNull()) << name << ": " << error.data();
    EXPECT_THAT(error.data(), HasSubstr(name));
    EXPECT_THAT(error.data(),
                HasSubstr("inertial coupling between branches is not modeled"));
    testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);
  }

  // controls: single-chain armature tendons and zero-armature multi-branch
  // tendons compile without warning
  {
    static constexpr char xml[] = R"(
    <mujoco>
      <worldbody>
        <body name="base">
          <joint name="j0"/>
          <geom size="0.05"/>
          <site name="s0"/>
          <body name="a" pos="0.1 0 0">
            <joint name="jA"/>
            <geom size="0.05"/>
            <site name="sA"/>
          </body>
          <body name="b" pos="-0.1 0 0">
            <joint name="jB"/>
            <geom size="0.05"/>
            <site name="sB"/>
          </body>
        </body>
      </worldbody>
      <tendon>
        <spatial name="chain_spatial" armature="0.5">
          <site site="s0"/>
          <site site="sA"/>
        </spatial>
        <fixed name="chain_fixed" armature="0.5">
          <joint joint="j0" coef="1"/>
          <joint joint="jA" coef="1"/>
        </fixed>
        <spatial name="cross_no_arm">
          <site site="sA"/>
          <site site="sB"/>
        </spatial>
        <fixed name="cross_fixed_no_arm">
          <joint joint="jA" coef="1"/>
          <joint joint="jB" coef="1"/>
        </fixed>
      </tendon>
    </mujoco>
    )";
    std::array<char, 1024> error;
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error.data(), error.size());
    ASSERT_THAT(spec, NotNull()) << error.data();
    mjModel* m = mj_compile(spec, nullptr);
    ASSERT_THAT(m, NotNull()) << mjs_getError(spec);
    EXPECT_EQ(mjs_numWarnings(spec), 0);
    mj_deleteModel(m);
    mj_deleteSpec(spec);

    MjModelPtr m2 = LoadModelFromString(xml, error.data(), error.size());
    ASSERT_THAT(m2.get(), NotNull()) << error.data();
    EXPECT_STREQ(error.data(), "");
  }
}

// a two-cylinder chain; each test replaces one attribute or element to make it
// invalid
static constexpr char kChainXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="a" pos="-1 0 0"/>
      <geom name="g1" type="cylinder" size=".1 .1"/>
      <site name="s1" pos="0 .2 0"/>
      <body name="link" pos="1 0 0">
        <joint name="hinge" axis="0 0 1"/>
        <geom name="g2" type="cylinder" size=".1 .1"/>
        <site name="s2" pos="0 -.2 0"/>
        <site name="b" pos="1 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="g1" sidesite="s1"/>
        <geom geom="g2" sidesite="s2"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

// replace the first occurrence of `from` in the chain model with `to`
static std::string ChainXml(const std::string& from, const std::string& to) {
  std::string xml = kChainXml;
  size_t pos = xml.find(from);
  EXPECT_NE(pos, std::string::npos) << from;
  return xml.replace(pos, from.size(), to);
}

static std::string ChainError(const std::string& xml) {
  std::array<char, 1024> error;
  MjModelPtr model =
      LoadModelFromString(xml.c_str(), error.data(), error.size());
  EXPECT_THAT(model.get(), IsNull());
  return error.data();
}

TEST_F(TendonTest, ChainRequiresCylinders) {
  std::string xml =
      ChainXml(R"(name="g2" type="cylinder")", R"(name="g2" type="sphere")");
  EXPECT_THAT(
      ChainError(xml),
      HasSubstr("geom at pos 2 is in a wrapping chain, which only supports "
                "cylinders"));
}

TEST_F(TendonTest, ChainRequiresSidesite) {
  std::string xml = ChainXml(R"(sidesite="s2")", "");
  EXPECT_THAT(
      ChainError(xml),
      HasSubstr("geom at pos 2 is in a wrapping chain and needs a sidesite"));
}

TEST_F(TendonTest, ChainSidesiteInside) {
  std::string xml =
      ChainXml(R"(name="s2" pos="0 -.2 0")", R"(name="s2" pos="0 -.05 0")");
  EXPECT_THAT(ChainError(xml),
              HasSubstr("sidesite of geom at pos 2 is inside the cylinder"));
}

TEST_F(TendonTest, ChainRepeatedGeom) {
  std::string xml =
      ChainXml(R"(geom="g2" sidesite="s2")", R"(geom="g1" sidesite="s1")");
  EXPECT_THAT(ChainError(xml), HasSubstr("geom at pos 1 is repeated"));
}

TEST_F(TendonTest, ChainRepeatedGeomNotConsecutive) {
  std::string xml = ChainXml(R"(<geom geom="g2" sidesite="s2"/>)",
                             R"(<geom geom="g2" sidesite="s2"/>
        <geom geom="g1" sidesite="s1"/>)");
  EXPECT_THAT(
      ChainError(xml),
      HasSubstr("geom at pos 1 is repeated in a wrapping chain at pos 3"));
}

TEST_F(TendonTest, ChainSpool) {
  for (const char* sidesite : {R"( sidesite="s2")", ""}) {
    std::string xml =
        ChainXml(R"(<geom geom="g2" sidesite="s2"/>)",
                 std::string(R"(<geom geom="g2" turns="1")") + sidesite + "/>");
    EXPECT_THAT(ChainError(xml), HasSubstr("it cannot follow another geom"));
  }
}

// a spool followed by idlers: the idlers are a chain that starts at the drum
static constexpr char kSpoolIdlerXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 1 0"/>
        <geom name="drum" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
        <site name="anchor" pos="0 0 .04"/>
      </body>
      <body name="idler" pos=".15 0 .08">
        <joint name="idler" type="slide" axis="0 0 1"/>
        <geom name="idler" type="cylinder" size=".02 .02" zaxis="0 1 0"/>
        <site name="side" pos="0 0 .03"/>
      </body>
      <site name="load" pos=".3 0 -.1"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler" sidesite="side"/>
        <site site="load"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

// replace the first occurrence of `from` in the spool and idler model with `to`
static std::string SpoolIdlerXml(const std::string& from,
                                 const std::string& to) {
  std::string xml = kSpoolIdlerXml;
  size_t pos = xml.find(from);
  EXPECT_NE(pos, std::string::npos) << from;
  return xml.replace(pos, from.size(), to);
}

TEST_F(TendonTest, SpoolIdler) {
  std::array<char, 1024> error;
  MjModelPtr model =
      LoadModelFromString(kSpoolIdlerXml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_EQ(model->wrap_type[1], mjWRAP_SPOOL);
  EXPECT_EQ(model->wrap_type[2], mjWRAP_CYLINDER);
}

TEST_F(TendonTest, SpoolIdlerErrors) {
  // the idler is a cylinder
  EXPECT_THAT(ChainError(SpoolIdlerXml(R"(name="idler" type="cylinder")",
                                       R"(name="idler" type="sphere")")),
              HasSubstr("the geom after it must be a cylinder"));

  // the idler needs a sidesite
  EXPECT_THAT(ChainError(SpoolIdlerXml(R"( sidesite="side")", "")),
              HasSubstr("needs a sidesite"));

  // the axes are parallel
  EXPECT_THAT(ChainError(SpoolIdlerXml(R"(size=".02 .02" zaxis="0 1 0")",
                                       R"(size=".02 .02" zaxis="0 0 1")")),
              HasSubstr("non-parallel axes"));

  // the idler moves relative to the drum (child and drum body itself)
  std::string xml = SpoolIdlerXml(R"(pos="0 0 .04"/>
      </body>)",
                                  R"(pos="0 0 .04"/>)");
  xml.replace(xml.find(R"(<site name="load")"), 0, "</body>\n      ");
  EXPECT_THAT(ChainError(xml),
              AllOf(HasSubstr("idler"), HasSubstr("in its subtree")));

  std::string xml_in_drum = SpoolIdlerXml(
      R"(<site name="anchor" pos="0 0 .04"/>
      </body>
      <body name="idler" pos=".15 0 .08">
        <joint name="idler" type="slide" axis="0 0 1"/>
        <geom name="idler" type="cylinder" size=".02 .02" zaxis="0 1 0"/>
        <site name="side" pos="0 0 .03"/>
      </body>)",
      R"(<site name="anchor" pos="0 0 .04"/>
        <geom name="idler" type="cylinder" size=".02 .02" pos=".15 0 .08"
              zaxis="0 1 0"/>
        <site name="side" pos=".15 0 .11"/>
      </body>)");
  EXPECT_THAT(ChainError(xml_in_drum),
              AllOf(HasSubstr("idler"), HasSubstr("in its subtree")));

  // non-parallel hinge on the idler body
  EXPECT_THAT(ChainError(SpoolIdlerXml(
                  R"(<joint name="idler" type="slide" axis="0 0 1"/>)",
                  R"(<joint name="idler" type="hinge" axis="0 0 1"/>)")),
              HasSubstr("must be a slide or a hinge parallel"));

  // non-parallel upstream joint on the drum body before its spool hinge
  EXPECT_THAT(ChainError(SpoolIdlerXml(R"(<joint name="drum" axis="0 1 0"/>)",
                                       R"(<joint name="tilt" axis="1 0 0"/>
        <joint name="drum" axis="0 1 0"/>)")),
              HasSubstr("must be a slide or a hinge parallel"));

  // mocap body on the idler
  std::string xml_mocap =
      SpoolIdlerXml(R"(<body name="idler" pos=".15 0 .08">)",
                    R"(<body name="idler" pos=".15 0 .08" mocap="true">)");
  std::string idler_jnt = R"(<joint name="idler" type="slide" axis="0 0 1"/>)";
  xml_mocap.replace(xml_mocap.find(idler_jnt), idler_jnt.size(), "");
  EXPECT_THAT(ChainError(xml_mocap), HasSubstr("mocap body 'idler'"));
}

TEST_F(TendonTest, SpoolMultiIdlerSubtree) {
  // valid multi-idler spool: both idlers outside the drum subtree
  static constexpr char kValidXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".05 .05"/>
        <site name="anchor" pos=".05 0 0"/>
      </body>
      <body name="arm" pos=".15 -.08 0">
        <joint name="arm_slide" type="slide" axis="0 1 0"/>
        <geom name="idler1" type="cylinder" size=".02 .05"/>
        <site name="side1" pos="0 -.04 0"/>
      </body>
      <geom name="idler2" type="cylinder" size=".02 .05" pos=".3 .08 0"/>
      <site name="side2" pos=".3 .12 0"/>
      <site name="hook" pos=".45 0 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <geom geom="idler2" sidesite="side2"/>
        <site site="hook"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(kValidXml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();

  // valid: idler1 in parent of drum (not moved by drum's hinge), idler2 in
  // world, plus no-idler fairlead in parent of drum
  static constexpr char kIdlerInParentXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="carriage">
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom name="idler1" type="cylinder" size=".02 .05" pos=".15 -.08 0"/>
        <site name="side1" pos=".15 -.12 0"/>
        <site name="parent_site" pos=".25 0 0"/>
        <body name="drum">
          <joint name="drum" axis="0 0 1"/>
          <geom name="drum" type="cylinder" size=".05 .05"/>
          <site name="anchor" pos=".05 0 0"/>
        </body>
      </body>
      <geom name="idler2" type="cylinder" size=".02 .05" pos=".3 .08 0"/>
      <site name="side2" pos=".3 .12 0"/>
      <site name="hook" pos=".45 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="with_idlers">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <geom geom="idler2" sidesite="side2"/>
        <site site="hook"/>
      </spatial>
      <spatial name="direct_parent">
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="parent_site"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  MjModelPtr parent_model =
      LoadModelFromString(kIdlerInParentXml, error.data(), error.size());
  ASSERT_THAT(parent_model.get(), NotNull()) << error.data();

  // valid: a geom or site in the drum body appearing in a later pulley segment
  // after the spool chain's end site is unaffected by CheckSpoolGeom
  static constexpr char kPulleySecondSegXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".05 .05"/>
        <site name="anchor" pos=".05 0 0"/>
        <geom name="post_in_drum" type="cylinder" size=".01 .05" pos="-.1 0 0"/>
        <site name="s_drum" pos="-.1 .03 0"/>
      </body>
      <geom name="idler1" type="cylinder" size=".02 .05" pos=".15 -.08 0"/>
      <site name="side1" pos=".15 -.12 0"/>
      <site name="hook" pos=".35 0 0"/>
      <site name="s_a" pos="-.2 0 0"/>
      <site name="s_b" pos="0 .2 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <site site="hook"/>
        <pulley divisor="2"/>
        <site site="s_a"/>
        <geom geom="post_in_drum"/>
        <site site="s_b"/>
        <site site="s_drum"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  MjModelPtr pulley_model =
      LoadModelFromString(kPulleySecondSegXml, error.data(), error.size());
  ASSERT_THAT(pulley_model.get(), NotNull()) << error.data();

  // existing no-idler fairlead rule unchanged: grandchild of drum rejected
  static constexpr char kFairleadGrandchildXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".05 .05"/>
        <site name="anchor" pos=".05 0 0"/>
        <body name="child" pos=".1 0 0">
          <joint name="child_j" type="slide" axis="1 0 0"/>
          <body name="grandchild" pos=".1 0 0">
            <site name="fairlead"/>
          </body>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <site site="fairlead"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  EXPECT_THAT(
      ChainError(kFairleadGrandchildXml),
      HasSubstr(
          "the site or geom after it cannot be in the body of the geom or in "
          "its subtree"));

  // idler2 in the drum body itself
  static constexpr char kInDrumXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".05 .05"/>
        <site name="anchor" pos=".05 0 0"/>
        <geom name="idler2" type="cylinder" size=".02 .05" pos=".15 .08 0"/>
        <site name="side2" pos=".15 .12 0"/>
      </body>
      <geom name="idler1" type="cylinder" size=".02 .05" pos=".12 -.08 0"/>
      <site name="side1" pos=".12 -.12 0"/>
      <site name="hook" pos=".35 0 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <geom geom="idler2" sidesite="side2"/>
        <site site="hook"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  EXPECT_THAT(ChainError(kInDrumXml),
              AllOf(HasSubstr("idler2"), HasSubstr("in its subtree")));

  // idler2 in a child of the drum body
  static constexpr char kInChildXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".05 .05"/>
        <site name="anchor" pos=".05 0 0"/>
        <body name="child" pos=".15 .08 0">
          <joint name="child_j" type="slide" axis="1 0 0"/>
          <geom name="idler2" type="cylinder" size=".02 .05"/>
          <site name="side2" pos="0 .04 0"/>
        </body>
      </body>
      <geom name="idler1" type="cylinder" size=".02 .05" pos=".12 -.08 0"/>
      <site name="side1" pos=".12 -.12 0"/>
      <site name="hook" pos=".35 0 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <geom geom="idler2" sidesite="side2"/>
        <site site="hook"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  EXPECT_THAT(ChainError(kInChildXml),
              AllOf(HasSubstr("idler2"), HasSubstr("in its subtree")));

  // idler2 in a deeper descendant (grandchild) of the drum body
  static constexpr char kInGrandchildXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".05 .05"/>
        <site name="anchor" pos=".05 0 0"/>
        <body name="child" pos=".1 0 0">
          <joint name="child_j" type="slide" axis="1 0 0"/>
          <body name="grandchild" pos=".05 .08 0">
            <joint name="grandchild_j" type="hinge" axis="0 0 1"/>
            <geom name="idler2" type="cylinder" size=".02 .05"/>
            <site name="side2" pos="0 .04 0"/>
          </body>
        </body>
      </body>
      <geom name="idler1" type="cylinder" size=".02 .05" pos=".12 -.08 0"/>
      <site name="side1" pos=".12 -.12 0"/>
      <site name="hook" pos=".35 0 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="anchor"/>
        <geom geom="drum" turns="2"/>
        <geom geom="idler1" sidesite="side1"/>
        <geom geom="idler2" sidesite="side2"/>
        <site site="hook"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  EXPECT_THAT(ChainError(kInGrandchildXml),
              AllOf(HasSubstr("idler2"), HasSubstr("in its subtree")));
}

TEST_F(TendonTest, SpoolEndSiteSubtree) {
  auto make_xml = [](int num_idlers, const char* hook_name) {
    std::string xml = R"(
    <mujoco>
      <worldbody>
        <body name="carriage">
          <joint name="slide" type="slide" axis="1 0 0"/>
          <geom size=".01"/>
          <site name="hook_parent" pos=".35 0 0"/>
          <body name="drum">
            <joint name="drum" axis="0 0 1"/>
            <geom name="drum" type="cylinder" size=".05 .05"/>
            <site name="anchor" pos=".05 0 0"/>
            <site name="hook_drum" pos=".12 -.04 0"/>
            <body name="child" pos=".12 -.04 0">
              <joint name="child_j" type="slide" axis="1 0 0"/>
              <geom size=".01"/>
              <site name="hook_child"/>
              <body name="grandchild" pos=".05 0 0">
                <site name="hook_grandchild"/>
              </body>
            </body>
          </body>
        </body>
        <body name="sibling" pos=".4 0 0">
          <joint name="sib_j" type="slide" axis="0 1 0"/>
          <geom size=".01"/>
          <site name="hook_sibling"/>
        </body>
        <geom name="idler1" type="cylinder" size=".025 .05" pos=".2 .05 0"/>
        <site name="side1" pos=".2 .12 0"/>
        <geom name="idler2" type="cylinder" size=".025 .05" pos=".3 -.05 0"/>
        <site name="side2" pos=".3 -.12 0"/>
        <site name="hook_world" pos=".45 0 0"/>
      </worldbody>
      <tendon>
        <spatial>
          <site site="anchor"/>
          <geom geom="drum" turns="2"/>
          <geom geom="idler1" sidesite="side1"/>
    )";
    if (num_idlers == 2) {
      xml += R"(      <geom geom="idler2" sidesite="side2"/>)";
    }
    xml += std::string(R"(      <site site=")") + hook_name + R"("/>
        </spatial>
      </tendon>
    </mujoco>)";
    return xml;
  };

  for (int nid : {1, 2}) {
    // valid end-site bodies outside drum subtree
    for (const char* valid : {"hook_world", "hook_sibling", "hook_parent"}) {
      std::array<char, 1024> error;
      MjModelPtr model = LoadModelFromString(make_xml(nid, valid).c_str(),
                                             error.data(), error.size());
      EXPECT_THAT(model.get(), NotNull())
          << "nid=" << nid << " " << valid << ": " << error.data();
    }
    // invalid end-site bodies in drum or its subtree
    for (const char* bad : {"hook_drum", "hook_child", "hook_grandchild"}) {
      EXPECT_THAT(ChainError(make_xml(nid, bad)),
                  AllOf(HasSubstr(bad), HasSubstr("in its subtree")))
          << "nid=" << nid << " " << bad;
    }
  }
}

TEST_F(TendonTest, ChainBodyPlacement) {
  std::array<char, 1024> error;

  // accepted: antiparallel cylinder axes
  {
    std::string xml = ChainXml(R"(name="g2" type="cylinder")",
                               R"(name="g2" type="cylinder" zaxis="0 0 -1")");
    MjModelPtr m = LoadModelFromString(xml.c_str(), error.data(), error.size());
    EXPECT_THAT(m.get(), NotNull()) << error.data();
  }

  // accepted: slide joint between chain geoms
  {
    std::string xml = ChainXml(R"(name="hinge" axis="0 0 1")",
                               R"(name="slider" type="slide" axis="1 0 0")");
    MjModelPtr m = LoadModelFromString(xml.c_str(), error.data(), error.size());
    EXPECT_THAT(m.get(), NotNull()) << error.data();
  }

  // accepted: shared freejoint ancestor or shared mocap ancestor above both
  // geoms, and same geom reused in a separate chain after a site
  static constexpr char kSharedFreeXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="base">
        <freejoint/>
        <site name="a" pos="-1 0 0"/>
        <geom name="g1" type="cylinder" size=".1 .1"/>
        <site name="s1" pos="0 .2 0"/>
        <body name="link" pos="1 0 0">
          <joint name="hinge" axis="0 0 1"/>
          <geom name="g2" type="cylinder" size=".1 .1"/>
          <site name="s2" pos="0 -.2 0"/>
          <site name="mid" pos=".5 0 0"/>
          <site name="b" pos="1 0 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="g1" sidesite="s1"/>
        <geom geom="g2" sidesite="s2"/>
        <site site="mid"/>
        <geom geom="g2" sidesite="s2"/>
        <geom geom="g1" sidesite="s1"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  {
    MjModelPtr m =
        LoadModelFromString(kSharedFreeXml, error.data(), error.size());
    EXPECT_THAT(m.get(), NotNull()) << error.data();
  }

  static constexpr char kSharedMocapXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="base" mocap="true">
        <site name="a" pos="-1 0 0"/>
        <geom name="g1" type="cylinder" size=".1 .1"/>
        <site name="s1" pos="0 .2 0"/>
        <body name="link" pos="1 0 0">
          <geom name="g2" type="cylinder" size=".1 .1"/>
          <site name="s2" pos="0 -.2 0"/>
          <site name="b" pos="1 0 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="g1" sidesite="s1"/>
        <geom geom="g2" sidesite="s2"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  {
    MjModelPtr m =
        LoadModelFromString(kSharedMocapXml, error.data(), error.size());
    EXPECT_THAT(m.get(), NotNull()) << error.data();
  }

  // rejected: freejoint between chain geoms
  {
    std::string xml =
        ChainXml(R"(<joint name="hinge" axis="0 0 1"/>)", R"(<freejoint/>)");
    EXPECT_THAT(ChainError(xml),
                HasSubstr("must be a slide or a hinge parallel"));
  }

  // rejected: mocap ancestor on one branch of a chain
  static constexpr char kMocapAncestorXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="a" pos="-1 0 0"/>
      <geom name="g1" type="cylinder" size=".1 .1"/>
      <site name="s1" pos="0 .2 0"/>
      <body name="carrier" pos="1 0 0" mocap="true">
        <body name="child">
          <geom name="g2" type="cylinder" size=".1 .1"/>
          <site name="s2" pos="0 -.2 0"/>
          <site name="b" pos="1 0 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="g1" sidesite="s1"/>
        <geom geom="g2" sidesite="s2"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  EXPECT_THAT(ChainError(kMocapAncestorXml),
              HasSubstr("mocap body 'carrier' connects geoms"));
}

// a side site on the surface of its cylinder, up to a relative tolerance, is
// allowed, so that a saved model with rounded positions can be loaded again
TEST_F(TendonTest, ChainSidesiteOnSurfaceRoundTrip) {
  const double radius = 0.1234567891234;
  for (double scale : {1 + 1e-7, 1 - 5e-4}) {
    double angle = -1.2345678;
    char size[100], pos[100];
    std::snprintf(size, sizeof(size), R"(size="%.15g .1" euler="0 0 33.3")",
                  radius);
    std::snprintf(pos, sizeof(pos), R"(name="s2" pos="%.15g %.15g 0")",
                  scale * radius * std::cos(angle),
                  scale * radius * std::sin(angle));
    std::string xml = ChainXml(R"(name="s2" pos="0 -.2 0")", pos);
    std::string from = R"(name="g2" type="cylinder" size=".1 .1")";
    xml.replace(xml.find(from), from.size(),
                std::string(R"(name="g2" type="cylinder" )") + size);
    std::array<char, 1024> error;
    MjModelPtr model =
        LoadModelFromString(xml.c_str(), error.data(), error.size());
    ASSERT_THAT(model.get(), NotNull()) << error.data();
    std::string saved = SaveAndReadXml(model.get());
    MjModelPtr reloaded =
        LoadModelFromString(saved.c_str(), error.data(), error.size());
    EXPECT_THAT(reloaded.get(), NotNull()) << error.data() << "\n" << saved;
  }
}

TEST_F(TendonTest, ChainNonParallelAxes) {
  for (const char* bad : {"euler=\"90 0 0\"", "zaxis=\"0.0002 0 1\""}) {
    std::string xml =
        ChainXml(R"(name="g2" type="cylinder")",
                 std::string(R"(name="g2" type="cylinder" )") + bad);
    EXPECT_THAT(
        ChainError(xml),
        HasSubstr("geoms at pos 1 and 2 in a wrapping chain have non-parallel "
                  "axes"));
  }
  std::string xml =
      ChainXml(R"(name="g2" type="cylinder")",
               R"(name="g2" type="cylinder" zaxis="0.00005 0 1")");
  std::array<char, 1024> error;
  MjModelPtr model =
      LoadModelFromString(xml.c_str(), error.data(), error.size());
  EXPECT_THAT(model.get(), NotNull()) << error.data();
}

TEST_F(TendonTest, ChainNonParallelHinge) {
  for (const char* bad : {"0 1 0", "0.0002 0 1"}) {
    std::string xml =
        ChainXml(R"(axis="0 0 1")", std::string("axis=\"") + bad + "\"");
    EXPECT_THAT(
        ChainError(xml),
        HasSubstr("joint 'hinge' between geoms at pos 1 and 2 in a wrapping "
                  "chain must "
                  "be a slide or a hinge parallel to the cylinder axes"));
  }
  std::string xml = ChainXml(R"(axis="0 0 1")", R"(axis="0.00005 0 1")");
  std::array<char, 1024> error;
  MjModelPtr model =
      LoadModelFromString(xml.c_str(), error.data(), error.size());
  EXPECT_THAT(model.get(), NotNull()) << error.data();
}

// axes and hinges are checked against the first cylinder in the chain, so small
// per-link tilts cannot accumulate past the tolerance across a multi-cylinder
// chain
TEST_F(TendonTest, ChainNonParallelCumulativeTilt) {
  auto make_xml = [](const char* g3_zaxis, const char* h2_axis) {
    return std::string(R"(
  <mujoco>
    <worldbody>
      <site name="a" pos="-1 0 0"/>
      <geom name="g1" type="cylinder" size=".1 .1" zaxis="0 0 1"/>
      <site name="s1" pos="0 .2 0"/>
      <body name="link1" pos="1 0 0">
        <joint name="hinge1" axis="0 0 1"/>
        <geom name="g2" type="cylinder" size=".1 .1" zaxis="0.00007 0 1"/>
        <site name="s2" pos="0 -.2 0"/>
        <body name="link2" pos="1 0 0">
          <joint name="hinge2" axis=")") +
           h2_axis + R"("/>
          <geom name="g3" type="cylinder" size=".1 .1" zaxis=")" +
           g3_zaxis + R"("/>
          <site name="s3" pos="0 .2 0"/>
          <site name="b" pos="1 0 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="g1" sidesite="s1"/>
        <geom geom="g2" sidesite="s2"/>
        <geom geom="g3" sidesite="s3"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  };

  // g1->g2 and g2->g3 are each within tolerance (7e-5), but g1->g3 is 1.4e-4
  EXPECT_THAT(
      ChainError(make_xml("0.00014 0 1", "0 0 1")),
      HasSubstr("geoms at pos 1 and 3 in a wrapping chain have non-parallel "
                "axes"));

  // hinge2 is within tolerance of g2 (7e-5), but 1.4e-4 from g1
  EXPECT_THAT(
      ChainError(make_xml("0.00009 0 1", "0.00014 0 1")),
      HasSubstr("joint 'hinge2' between geoms at pos 2 and 3 in a wrapping "
                "chain must be a slide or a hinge parallel to the cylinder "
                "axes"));

  // all axes within tolerance of g1: valid
  std::string valid = make_xml("0.00009 0 1", "0.00009 0 1");
  std::array<char, 1024> error;
  MjModelPtr model =
      LoadModelFromString(valid.c_str(), error.data(), error.size());
  EXPECT_THAT(model.get(), NotNull()) << error.data();
}

// a chain with non-round rotated body frames and axes survives a 6-digit XML
// round trip
TEST_F(TendonTest, ChainRotatedAxesRoundTrip) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body euler="17.3 -29.7 41.1">
        <site name="a" pos="-1 0 0"/>
        <geom name="g1" type="cylinder" size=".1 .1" zaxis=".37 -.51 .77"/>
        <site name="s1" pos="0 .2 0"/>
        <body pos="1 .2 -.3"
              quat="0.71078997548960876 -0.41144515040951291 0.31166354204948093 0.47786644107443471">
          <joint axis="-0.73417926400049938 -0.6750809022630182 -0.072433305263769177"/>
          <geom name="g2" type="cylinder" size=".1 .1"
                zaxis="-0.73417926400049938 -0.6750809022630182 -0.072433305263769177"/>
          <site name="s2" pos="0 -.2 0"/>
          <site name="b" pos="1 0 0"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="g1" sidesite="s1"/>
        <geom geom="g2" sidesite="s2"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  std::string saved = SaveAndReadXml(model.get());
  MjModelPtr reloaded =
      LoadModelFromString(saved.c_str(), error.data(), error.size());
  EXPECT_THAT(reloaded.get(), NotNull()) << error.data() << "\n" << saved;
}

// a wrapping chain whose side site or non-adjacent segment falls within
// 1e-3 rad of a cylinder center emits a compile warning naming the side site
// or offending segment; offsetting it clears the warning, and single geoms do
// not trigger it
TEST_F(TendonTest, ChainCollinearSideSiteWarning) {
  auto compile_spec = [](const char* xml,
                         const std::vector<const char*>& expected) {
    char error[1024] = "";
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
    EXPECT_THAT(spec, NotNull()) << error;
    if (!spec) return;
    mjModel* m = mj_compile(spec, nullptr);
    EXPECT_THAT(m, NotNull()) << mjs_getError(spec);
    EXPECT_EQ(mjs_numWarnings(spec), static_cast<int>(expected.size()));
    for (int i = 0;
         i < mjs_numWarnings(spec) && i < static_cast<int>(expected.size());
         i++) {
      std::string msg = mjs_getWarning(spec, i);
      EXPECT_EQ(msg.substr(0, msg.find('\n')), expected[i]);
    }
    if (m) mj_deleteModel(m);
    mj_deleteSpec(spec);
  };

  // spool + idler with side site directly opposite drum center (adjacent)
  mock_warning_handler.ExpectWarnings("collinear");
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <body name="shaft" pos="-.25 0 .5">
        <joint type="hinge" axis="0 -1 0"/>
        <geom name="drum" type="cylinder" size=".08 .02" zaxis="0 1 0"/>
        <site name="anc" pos="0 0 .08"/>
      </body>
      <geom name="idler" type="cylinder" pos=".25 0 .5"
            size=".08 .02" zaxis="0 1 0"/>
      <site name="side" pos=".42 0 .5"/>
      <site name="eye" pos="0 0 .42"/>
    </worldbody>
    <tendon>
      <spatial name="belt">
        <site site="anc"/>
        <geom geom="drum" turns="5"/>
        <geom geom="idler" sidesite="side"/>
        <site site="eye"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {"tendon 'belt' (id = 0): wrapping chain side site 'side' of "
                "geom 'idler' at pos 2 is nearly collinear with a chain "
                "segment in qpos0; offset it off the line of centers"});
  testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);

  // plain 2-cylinder chain with both side sites on the centerline (adjacent)
  mock_warning_handler.ExpectWarnings("collinear");
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <geom name="c1" type="cylinder" pos="0 0 0" size=".08 .04"/>
      <geom name="c2" type="cylinder" pos=".5 0 0" size=".05 .04"/>
      <site name="s0" pos=".25 -.1 0"/>
      <site name="ss1" pos="-.15 0 0"/>
      <site name="ss2" pos=".62 0 0"/>
      <site name="s1" pos=".25 -.1 0"/>
    </worldbody>
    <tendon>
      <spatial name="plain">
        <site site="s0"/>
        <geom geom="c1" sidesite="ss1"/>
        <geom geom="c2" sidesite="ss2"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {"tendon 'plain' (id = 0): wrapping chain side site 'ss1' of "
                "geom 'c1' at pos 1 is nearly collinear with a chain segment "
                "in qpos0; offset it off the line of centers",
                "tendon 'plain' (id = 0): wrapping chain side site 'ss2' of "
                "geom 'c2' at pos 2 is nearly collinear with a chain segment "
                "in qpos0; offset it off the line of centers"});
  testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);

  // non-adjacent segment q = 2 (pos 2 -> pos 3) collinear with c1 (pos 1):
  // warning names segment endpoints instead of c1's own side site
  mock_warning_handler.ExpectWarnings("collinear");
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <geom name="c1" type="cylinder" pos="0 0 0" size=".08 .04"/>
      <geom name="c2" type="cylinder" pos=".5 .05 0" size=".05 .04"/>
      <site name="s0" pos="-.3 .1 0"/>
      <site name="ss1" pos="0 .15 0"/>
      <site name="ss2" pos=".5 -.1 0"/>
      <site name="s1" pos="-.4 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="nonadj">
        <site site="s0"/>
        <geom geom="c1" sidesite="ss1"/>
        <geom geom="c2" sidesite="ss2"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {"tendon 'nonadj' (id = 0): wrapping chain segment between pos "
                "2 and pos 3 is nearly collinear with the center of geom 'c1' "
                "at pos 1 in qpos0; offset a segment endpoint off the line of "
                "centers"});
  testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);

  // offsetting segment endpoint s1 clears the non-adjacent warning
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <geom name="c1" type="cylinder" pos="0 0 0" size=".08 .04"/>
      <geom name="c2" type="cylinder" pos=".5 .05 0" size=".05 .04"/>
      <site name="s0" pos="-.3 .1 0"/>
      <site name="ss1" pos="0 .15 0"/>
      <site name="ss2" pos=".5 -.1 0"/>
      <site name="s1" pos="-.4 .01 0"/>
    </worldbody>
    <tendon>
      <spatial name="nonadj">
        <site site="s0"/>
        <geom geom="c1" sidesite="ss1"/>
        <geom geom="c2" sidesite="ss2"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {});

  // spool + 2-idler non-adjacent segment q = 0 (pos 1 -> pos 2) collinear with
  // idler c2 (pos 3)
  mock_warning_handler.ExpectWarnings("collinear");
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <body name="shaft">
        <joint type="hinge" axis="0 0 1"/>
        <geom name="drum" type="cylinder" size=".08 .04"/>
        <site name="anc" pos="0 .08 0"/>
      </body>
      <geom name="c1" type="cylinder" pos=".5 .05 0" size=".05 .04"/>
      <geom name="c2" type="cylinder" pos=".25 0 0" size=".05 .04"/>
      <site name="ss1" pos=".5 -.1 0"/>
      <site name="ss2" pos=".25 .15 0"/>
      <site name="s1" pos=".25 .3 0"/>
    </worldbody>
    <tendon>
      <spatial name="spool_nonadj">
        <site site="anc"/>
        <geom geom="drum" turns="5"/>
        <geom geom="c1" sidesite="ss1"/>
        <geom geom="c2" sidesite="ss2"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {"tendon 'spool_nonadj' (id = 0): wrapping chain segment "
                "between pos 1 and pos 2 is nearly collinear with the center "
                "of geom 'c2' at pos 3 in qpos0; offset a segment endpoint off "
                "the line of centers"});
  testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);

  // offset > 1e-3 rad clears the warning (0.005 / 0.17 = 0.029 rad)
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <body name="shaft" pos="-.25 0 .5">
        <joint type="hinge" axis="0 -1 0"/>
        <geom name="drum" type="cylinder" size=".08 .02" zaxis="0 1 0"/>
        <site name="anc" pos="0 0 .08"/>
      </body>
      <geom name="idler" type="cylinder" pos=".25 0 .5"
            size=".08 .02" zaxis="0 1 0"/>
      <site name="side" pos=".42 0 .505"/>
      <site name="eye" pos="0 0 .42"/>
    </worldbody>
    <tendon>
      <spatial name="belt">
        <site site="anc"/>
        <geom geom="drum" turns="5"/>
        <geom geom="idler" sidesite="side"/>
        <site site="eye"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {});

  // single-cylinder near-2*pi wrap (1e-7 rad) must not trigger a chain warning
  compile_spec(R"(
  <mujoco>
    <worldbody>
      <geom name="c" type="cylinder" size="1 .1"/>
      <site name="a" pos="1 -1e-7 0"/>
      <site name="b" pos="1 1e-7 0"/>
      <site name="side" pos="-2 0 0"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="a"/>
        <geom geom="c" sidesite="side"/>
        <site site="b"/>
      </spatial>
    </tendon>
  </mujoco>)",
               {});
}

TEST_F(TendonTest, ChainBallJoint) {
  std::string xml =
      ChainXml(R"(name="hinge" axis="0 0 1")", R"(name="ball" type="ball")");
  EXPECT_THAT(ChainError(xml),
              HasSubstr("joint 'ball' between geoms at pos 1 and 2"));
}

TEST_F(TendonTest, ChainMocapBody) {
  std::string joint = R"(<joint name="hinge" axis="0 0 1"/>)";
  std::string xml = ChainXml(R"(pos="1 0 0">)", R"(pos="1 0 0" mocap="true">)");
  xml.replace(xml.find(joint), joint.size(), "");
  EXPECT_THAT(ChainError(xml), HasSubstr("mocap body 'link' connects geoms at "
                                         "pos 1 and 2 in a wrapping chain"));
}

TEST_F(TendonTest, ChainNotBracketedBySites) {
  std::string xml = ChainXml(R"(<site site="b"/>)", R"(<pulley divisor="2"/>
        <site site="a"/>
        <site site="b"/>)");
  EXPECT_THAT(ChainError(xml),
              HasSubstr("geom at pos 2 not bracketed by sites"));
}

TEST_F(TendonTest, ActuatorForceRangeNotAllowed) {
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <site name="site0"/>
      <site name="site1"/>
    </worldbody>
    <tendon>
      <spatial name="spatial" actuatorfrclimited="true" actuatorfrcrange="{}">
        <site site="site0"/>
        <site site="site1"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="spatial"/>
    </actuator>
  </mujoco>
  )";

  std::array<char, 1024> error;
  std::string str_replace = "{}";
  size_t rng_ind = xml.find(str_replace);

  std::string xml0 = xml;
  std::string range0 = "-2 -1";
  xml0.replace(rng_ind, str_replace.length(), range0);
  MjModelPtr m0 = LoadModelFromString(xml0.c_str(), error.data(), error.size());
  EXPECT_THAT(m0.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actuatorfrcrange in tendon"));

  std::string xml1 = xml;
  std::string range1 = "1 2";
  xml1.replace(rng_ind, str_replace.length(), range1);
  MjModelPtr m1 = LoadModelFromString(xml1.c_str(), error.data(), error.size());
  EXPECT_THAT(m1.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actuatorfrcrange in tendon"));

  std::string xml2 = xml;
  std::string range2 = "1 0";
  xml2.replace(rng_ind, str_replace.length(), range2);
  MjModelPtr m2 = LoadModelFromString(xml2.c_str(), error.data(), error.size());
  EXPECT_THAT(m2.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid actuatorfrcrange in tendon"));
}

TEST_F(TendonTest, ActuatorForceRangeAutoLimited) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="site0"/>
      <site name="site1"/>
    </worldbody>
    <tendon>
      <spatial name="spatial" actuatorfrcrange="-1 1">
        <site site="site0"/>
        <site site="site1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_EQ(model->tendon_actfrclimited[0], 1);
}

TEST_F(TendonTest, ErrorIfActuatorForceLimitedMissing) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler autolimits="false"/>
    <worldbody>
      <site name="site0"/>
      <site name="site1"/>
    </worldbody>
    <tendon>
      <spatial name="spatial" actuatorfrcrange="-1 1">
        <site site="site0"/>
        <site site="site1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("actuatorfrclimited"));
  EXPECT_THAT(error.data(), HasSubstr("tendon"));
  EXPECT_THAT(error.data(), HasSubstr("line 9"));
}

// ------------- tests for tendon springrange ----------------------------------

using SpringrangeTest = MujocoTest;

TEST_F(SpringrangeTest, DefaultsPropagate) {
  static constexpr char xml[] = R"(
  <mujoco>
    <default>
      <tendon springlength=".2 .5"/>
    </default>

    <worldbody>
      <site name="0"/>
      <site name="1" pos="1 0 0"/>
    </worldbody>

    <tendon>
      <spatial>
        <site site="0"/>
        <site site="1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  EXPECT_MJTNUM_EQ(model->tendon_lengthspring[0], .2);
  EXPECT_MJTNUM_EQ(model->tendon_lengthspring[1], .5);
}

TEST_F(SpringrangeTest, InvalidRange) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="0"/>
      <site name="1" pos="1 0 0"/>
    </worldbody>

    <tendon>
      <spatial springlength="1 0">
        <site site="0"/>
        <site site="1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid springlength in tendon"));
  EXPECT_THAT(error.data(), HasSubstr("line 9"));
}

using UserObjectsTest = MujocoTest;

// ------------- test frame ----------------------------------------------------
TEST_F(UserObjectsTest, Frame) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <frame euler="0 0 30">
        <geom name="0" size=".1" euler="0 0 20"/>
      </frame>

      <frame axisangle="0 1 0 90">
        <frame axisangle="0 0 1 90">
          <geom name="1" size=".1"/>
        </frame>
      </frame>

      <frame pos="0 1 0" euler="0 20 0">
        <geom name="2" pos=".5 .6 .7" size=".1" euler="30 0 0"/>
      </frame>

      <body>
        <frame pos="0 1 0">
          <geom name="3" size=".1" pos="0 1 0"/>
          <body pos="1 0 0">
            <geom name="4" size=".1" pos="0 0 1"/>
          </body>
        </frame>
      </body>

      <body>
        <geom name="5" size=".1"/>
        <frame euler="90 0 0">
          <joint type="hinge" axis="0 0 1"/>
        </frame>
      </body>

      <body pos="0 1 0" euler="0 20 0">
        <geom name="6" pos=".5 .6 .7" size=".1" euler="30 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  const mjtNum eps = MjTol(1e-14, 1e-5);
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), testing::NotNull()) << error.data();
  EXPECT_EQ(m->nbody, 5);

  // geom quat transformed to euler = 0 0 50
  EXPECT_NEAR(m->geom_quat[0], mju_cos(25. * mjPI / 180.), 1e-3);
  EXPECT_NEAR(m->geom_quat[1], 0, 0);
  EXPECT_NEAR(m->geom_quat[2], 0, 0);
  EXPECT_NEAR(m->geom_quat[3], mju_sin(25. * mjPI / 180.), 1e-3);

  // geom transformed to frame 0 1 0, 0 0 1, 1 0 0
  EXPECT_NEAR(m->geom_quat[4], .5, eps);
  EXPECT_NEAR(m->geom_quat[5], .5, eps);
  EXPECT_NEAR(m->geom_quat[6], .5, eps);
  EXPECT_NEAR(m->geom_quat[7], .5, eps);

  // geom pos transformed from 0 1 0 to 0 2 0
  EXPECT_EQ(m->geom_pos[9], 0);
  EXPECT_EQ(m->geom_pos[10], 2);
  EXPECT_EQ(m->geom_pos[11], 0);

  // body pos transformed from 1 0 0 to 1 1 0
  EXPECT_EQ(m->body_pos[6], 1);
  EXPECT_EQ(m->body_pos[7], 1);
  EXPECT_EQ(m->body_pos[8], 0);

  // nested geom pos not transformed
  EXPECT_EQ(m->geom_pos[12], 0);
  EXPECT_EQ(m->geom_pos[13], 0);
  EXPECT_EQ(m->geom_pos[14], 1);

  // joint axis transformed to 0 -1 0
  EXPECT_NEAR(m->jnt_axis[0], 0, eps);
  EXPECT_NEAR(m->jnt_axis[1], -1, eps);
  EXPECT_NEAR(m->jnt_axis[2], 0, eps);

  MjDataPtr d = MakeData(m);
  mj_kinematics(m.get(), d.get());

  // body and frame equivalence geom 2 vs 6
  EXPECT_NEAR(d->geom_xpos[6], d->geom_xpos[18], eps);
  EXPECT_NEAR(d->geom_xpos[7], d->geom_xpos[19], eps);
  EXPECT_NEAR(d->geom_xpos[8], d->geom_xpos[20], eps);
  EXPECT_NEAR(d->geom_xmat[18], d->geom_xmat[54], eps);
  EXPECT_NEAR(d->geom_xmat[19], d->geom_xmat[55], eps);
  EXPECT_NEAR(d->geom_xmat[20], d->geom_xmat[56], eps);
  EXPECT_NEAR(d->geom_xmat[21], d->geom_xmat[57], eps);
}

TEST_F(UserObjectsTest, FrameTransformsLight) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <frame euler="0 45 0" pos="0 0 1">
        <light pos="-1 0 0" dir="1 0 -1"/>
      </frame>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), NotNull()) << error.data();
  EXPECT_EQ(m->nlight, 1);

  const mjtNum eps = MjTol(1e-14, 1e-5);
  EXPECT_NEAR(m->light_pos[0], -mju_sqrt(.5), eps);
  EXPECT_NEAR(m->light_pos[1], 0, eps);
  EXPECT_NEAR(m->light_pos[2], 1 + mju_sqrt(.5), eps);

  EXPECT_NEAR(m->light_dir[0], 0, eps);
  EXPECT_NEAR(m->light_dir[1], 0, eps);
  EXPECT_NEAR(m->light_dir[2], -1, eps);
}

TEST_F(ContentTypeTest, ImageLightsReferenceTexture) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <texture name="texture" type="cube" builtin="flat" mark="cross" width="8"
       rgb1="0.8 0.6 0.4" rgb2="0.8 0.6 0.4" markrgb="1 1 1"/>
    </asset>

    <worldbody>
      <light type="image" texture="texture"/>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(m.get(), NotNull());
  EXPECT_EQ(m->ntex, 1);
  EXPECT_EQ(m->nlight, 1);
  EXPECT_THAT(m->light_texid[0], 0);
}

// ------------- test bvh ------------------------------------------------------
TEST_F(UserObjectsTest, RobustBVH) {
  static constexpr char xml1[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size=".1" pos="0 0 0"/>
        <geom size=".1" pos="0 1 0"/>
        <geom size=".1" pos="1 0 0"/>
        <geom size=".1" pos="1 1 0"/>
        <geom size=".1" pos="2 0 0"/>
        <geom size=".1" pos="2 1 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  static constexpr char xml2[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom size=".1" pos="0 0 0"/>
        <geom size=".1" pos="0 1 0"/>
        <geom size=".1" pos="1.00000000000001 0 0"/>
        <geom size=".1" pos="1 1.00000000000001 0"/>
        <geom size=".1" pos="2 0 0"/>
        <geom size=".1" pos="2 1 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr m1 = LoadModelFromString(xml1, error.data(), error.size());
  EXPECT_THAT(m1.get(), NotNull()) << error.data();

  MjModelPtr m2 = LoadModelFromString(xml2, error.data(), error.size());
  EXPECT_THAT(m2.get(), NotNull()) << error.data();

  EXPECT_EQ(m1->nbvh, m2->nbvh);
  for (int i = 0; i < m1->nbvh; i++) {
    EXPECT_EQ(m1->bvh_nodeid[i], m2->bvh_nodeid[i]);
  }
}

// ------------- test equality compilation -------------------------------------

TEST_F(UserObjectsTest, BadConnect) {
  string base = R"(
  <mujoco>
    <worldbody>
      <site name="0" size="1"/>
      <body name="1" pos="0 0 1">
        <freejoint/>
        <geom size="1"/>
        <site name="1"/>
      </body>
    </worldbody>
    <equality>
      CONNECT
    </equality>
  </mujoco>
  )";
  int pos = base.find("CONNECT");
  int len = 7;

  // good model using body semantic
  string xml = base.replace(pos, len, "<connect body1='1' anchor='0 0 1'/>");
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_THAT(AsVector(m->eq_data, 6), ElementsAre(0, 0, 1, 0, 0, 2));

  // good model using site semantic
  xml = base.replace(pos, len, "<connect site1='0' site2='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_THAT(AsVector(m->eq_data, 6), ElementsAre(0, 0, 0, 0, 0, 0));

  char error_missing[] =
      "one of ('site1', 'site2'), ('body1', 'anchor') must be specified"
      "\nElement 'connect', line 12";

  // bad model (missing anchor)
  xml = base.replace(pos, len, "<connect body1='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_missing));

  char error_mixed[] =
      "at most one of ('site1', 'site2'), ('body1', 'body2', 'anchor')"
      " can be specified\nElement 'connect', line 12";

  // bad model (mixing body and site)
  xml = base.replace(pos, len, "<connect body1='1' site1='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_mixed));

  // load spec with no constraints
  xml = base.erase(pos, len);
  mjSpec* s = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(s, NotNull()) << error;

  // add a connect but don't set objtype
  mjsEquality* equality = mjs_addEquality(s, nullptr);
  equality->type = mjEQ_CONNECT;
  mjs_setString(equality->name1, "0");
  mjs_setString(equality->name2, "1");

  // expect compilation to fail
  m.reset(mj_compile(s, nullptr));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(mjs_getError(s),
              HasSubstr("connect constraint supports only sites and bodies"));

  // set objtype, expect compilation to succeed
  equality->objtype = mjOBJ_SITE;
  m.reset(mj_compile(s, nullptr));
  ASSERT_THAT(m.get(), NotNull()) << mjs_getError(s);
  mj_deleteSpec(s);
}

TEST_F(UserObjectsTest, BadWeld) {
  string base = R"(
  <mujoco>
    <worldbody>
      <site name="0" size="1"/>
      <body name="1" pos="0 0 1">
        <freejoint/>
        <geom size="1"/>
        <site name="1"/>
      </body>
    </worldbody>
    <equality>
      WELD
    </equality>
  </mujoco>
  )";
  int pos = base.find("WELD");
  int len = 4;

  // good model using body semantic
  string xml = base.replace(pos, len,
                            "<weld body1='1' anchor='0 0 1' torquescale='2'/>");
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_THAT(AsVector(m->eq_data, 10),
              ElementsAre(0, 0, 1, 0, 0, 0, 1, 0, 0, 0));

  // good model using site semantic
  xml = base.replace(pos, len, "<weld site1='0' site2='1' torquescale='2'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_THAT(AsVector(m->eq_data, 10),
              ElementsAre(0, 1, 0, 0, 0, 0, 0, 0, 0, 0));

  char error_mixed[] =
      "at most one of ('site1', 'site2'), ('body1', 'body2', 'anchor', "
      "'relpose') can be specified\nElement 'weld', line 12";

  // bad model (mixing body and site)
  xml = base.replace(pos, len, "<weld body1='1' site1='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_mixed));

  // bad model (mixing site and anchor)
  xml = base.replace(pos, len, "<weld anchor='0 0 1' site1='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_mixed));

  // bad model (mixing site and relpose)
  xml = base.replace(pos, len, "<weld relpose='0 0 0 1 0 0 0' site1='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_mixed));

  // bad model (body and site semantics are valid, but both are specified)
  xml = base.replace(pos, len, "<weld body1='1' site1='1' site2='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_mixed));

  char error_underspecified[] =
      "one of ('site1', 'site2'), 'body1' must be specified"
      "\nElement 'weld', line 12";

  // bad model (underspecified body semantics)
  xml = base.replace(pos, len, "<weld anchor='0 0 1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_underspecified));

  // bad model (underspecified site semantics)
  xml = base.replace(pos, len, "<weld site2='1'/>");
  m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr(error_underspecified));

  // load spec with no constraints
  xml = base.erase(pos, len);
  mjSpec* s = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(s, NotNull()) << error;

  // add a weld but don't set objtype
  mjsEquality* equality = mjs_addEquality(s, nullptr);
  equality->type = mjEQ_WELD;
  mjs_setString(equality->name1, "0");
  mjs_setString(equality->name2, "1");

  // expect compilation to fail
  m.reset(mj_compile(s, nullptr));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(mjs_getError(s),
              HasSubstr("weld constraint supports only sites and bodies"));

  // set objtype, expect compilation to succeed
  equality->objtype = mjOBJ_SITE;
  m.reset(mj_compile(s, nullptr));
  ASSERT_THAT(m.get(), NotNull()) << mjs_getError(s);
  mj_deleteSpec(s);
}

TEST_F(UserObjectsTest, Inertial) {
  string xml = R"(
  <mujoco>
    <compiler angle="radian"/>
    <worldbody>
      <body>
        <inertial mass="1" pos="2 3 4" euler="3 4 5" diaginertia="4 5 6"/>
      </body>
      <body>
        <inertial mass="2" pos="1 2 3" fullinertia="4 3 2 0 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_EQ(m->body_mass[1], 1);
  EXPECT_THAT(AsVector(m->body_ipos + 3, 3), ElementsAre(2, 3, 4));
  EXPECT_THAT(AsVector(m->body_inertia + 3, 3), ElementsAre(4, 5, 6));

  mjtNum quat[4];
  const mjtNum euler[3] = {3, 4, 5};
  mju_euler2Quat(quat, euler, "xyz");
  EXPECT_THAT(AsVector(m->body_iquat + 4, 4),
              Pointwise(MjNear(1e-8, 1e-6), AsVector(quat, 4)));

  EXPECT_EQ(m->body_mass[2], 2);
  EXPECT_THAT(AsVector(m->body_ipos + 6, 3), ElementsAre(1, 2, 3));
  EXPECT_THAT(AsVector(m->body_inertia + 6, 3), ElementsAre(4, 3, 2));

  string bad_xml1 = R"(
  <mujoco>
    <worldbody>
      <body>
        <inertial mass="1" pos="0 0 0" diaginertia="4 5 6" fullinertia="4 3 2 0 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(bad_xml1.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("fullinertia and diagonal inertia cannot both"));

  string bad_xml2 = R"(
  <mujoco>
    <worldbody>
      <body>
        <inertial mass="1" pos="0 0 0" euler="4 5 6" fullinertia="4 3 2 0 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(bad_xml2.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("at most one of 'fullinertia', 'quat'"));
}

// Merged COM must be correct when a fused-static child has a non-identity
// inertial-frame orientation (e.g. from a degenerate diaginertia).
TEST_F(UserObjectsTest, FuseStaticWithRotatedInertial) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler fusestatic="true"/>
    <worldbody>
      <body name="parent">
        <freejoint/>
        <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <body name="child" pos="1 0 0">
          <inertial pos="0 0 0" quat="0.5 0.5 -0.5 0.5"
                    mass="1" diaginertia="0.01 0.01 0.02"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  // Child fuses into parent; only world + parent remain.
  EXPECT_EQ(m->nbody, 2);
  EXPECT_EQ(m->body_mass[1], 2);
  // Mass-weighted COM in parent frame: (1*(0,0,0) + 1*(1,0,0)) / 2.
  const mjtNum expected_com[3] = {0.5, 0, 0};
  EXPECT_THAT(AsVector(m->body_ipos + 3, 3),
              Pointwise(MjNear(1e-8, 1e-6), AsVector(expected_com, 3)));
}

TEST_F(UserObjectsTest, ZeroMass) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <body>
          <geom mass="0" size="0.01"/>
          <geom mass="0" size="0.01"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(model.get(), NotNull()) << error;
}

TEST_F(UserObjectsTest, FullInertiaBoundInertia) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler boundinertia="0.01"/>
    <worldbody>
      <body>
        <freejoint/>
        <inertial mass="1" pos="0 0 0" fullinertia="1 1 0 0 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  // singular fullinertia is bounded by boundinertia
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_THAT(AsVector(m->body_inertia + 3, 3),
              Pointwise(MjNear(1e-12, 1e-6), {1.0, 1.0, 0.01}));

  // without boundinertia: error
  string bad_xml = xml;
  bad_xml.replace(bad_xml.find("0.01"), 4, "0");
  m = LoadModelFromString(bad_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("inertia must have positive eigenvalues"));

  // clearly negative fullinertia: error even with boundinertia
  static constexpr char neg_xml[] = R"(
  <mujoco>
    <compiler boundinertia="0.01"/>
    <worldbody>
      <body>
        <freejoint/>
        <inertial mass="1" pos="0 0 0" fullinertia="-1 -1 -1 0 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(neg_xml, error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("inertia must have positive eigenvalues"));
}

TEST_F(UserObjectsTest, GeomInferredInertiaBoundInertia) {
  static constexpr char xml[] = R"(
  <mujoco>
    <compiler boundinertia="0.01"/>
    <worldbody>
      <body>
        <freejoint/>
        <geom type="sphere" size="1e-7" density="2.38732414637843e20" pos="0 0 1"/>
        <geom type="sphere" size="1e-7" density="2.38732414637843e20" pos="0 0 -1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  // singular geom-inferred inertia is bounded by boundinertia
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_THAT(AsVector(m->body_inertia + 3, 3),
              Pointwise(MjNear(1e-12, 1e-6), {2.0, 2.0, 0.01}));

  // without boundinertia: error
  string bad_xml = xml;
  bad_xml.replace(bad_xml.find("0.01"), 4, "0");
  m = LoadModelFromString(bad_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error, HasSubstr("inertia must have positive eigenvalues"));
}

TEST_F(UserObjectsTest, PairUndefinedSolrefFromGeoms) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="g1" size="1" solref="0.02 1"/>
      <geom name="g2" size="1" solref="0.06 2"/>
      <geom name="d1" size="1" solref="-1000 -10"/>
      <geom name="d2" size="1" solref="-2000 -5"/>
    </worldbody>
    <contact>
      <pair geom1="g1" geom2="g2"/>
      <pair geom1="d1" geom2="d2"/>
      <pair geom1="g1" geom2="d1"/>
    </contact>
  </mujoco>
  )";
  std::array<char, 1024> error;
  mjSpec* spec = mj_parseXMLString(xml, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();

  // mark pair solref as undefined, inherit from geoms
  for (mjsElement* el = mjs_firstElement(spec, mjOBJ_PAIR); el;
       el = mjs_nextElement(spec, el)) {
    mjs_asPair(el)->solref[0] = NAN;
  }
  mjModel* m = mj_compile(spec, nullptr);
  ASSERT_THAT(m, NotNull()) << mjs_getError(spec);
  ASSERT_EQ(m->npair, 3);

  // standard: mix (equal solmix), direct or mixed: element-wise min
  EXPECT_THAT(AsVector(m->pair_solref, 6),
              Pointwise(MjNear(1e-12, 1e-6),
                        {0.04, 1.5, -2000.0, -10.0, -1000.0, -10.0}));
  mj_deleteModel(m);
  mj_deleteSpec(spec);
}

// ------------- test Octree SDF computation -----------------------------------

using OctreeSDFTest = MujocoTest;

TEST_F(OctreeSDFTest, TetrahedronSDFSign) {
  // Four outward-facing triangles form a closed tetrahedron in z >= 0.
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tetra"
            vertex="0 0 0  2 0 0  0 .2 0  0 0 1"
            face="0 2 1  0 1 3  0 3 2  1 2 3"/>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="tetra"/>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml, nullptr, error.data(), error.size()),
      mj_deleteSpec);
  ASSERT_THAT(spec.get(), NotNull()) << error.data();
  mjsMesh* mesh = mjs_asMesh(mjs_firstElement(spec.get(), mjOBJ_MESH));
  ASSERT_THAT(mesh, NotNull());
  // Outward unit normals and offsets of the face planes, n.x <= d inside.
  const mjtNum norm = mju_sqrt(0.25 + 25 + 1);
  const mjtNum planes[4][4] = {{0, 0, -1, 0},
                               {0, -1, 0, 0},
                               {-1, 0, 0, 0},
                               {1 / (2 * norm), 5 / norm, 1 / norm, 1 / norm}};
  // Depth one exposes vertex errors; deeper octrees also expose edge errors.
  for (int depth = 1; depth <= 3; ++depth) {
    SCOPED_TRACE(depth);
    mesh->octree_maxdepth = depth;
    MjModelPtr model(mj_compile(spec.get(), nullptr));
    ASSERT_THAT(model.get(), NotNull()) << mjs_getError(spec.get());
    ASSERT_EQ(model->nmesh, 1);
    ASSERT_GT(model->mesh_octnum[0], 0);

    mjtNum rotation[9];
    mju_quat2Mat(rotation, model->mesh_quat);
    int outside_count = 0;
    int below_count = 0;
    int inside_count = 0;
    int start = model->mesh_octadr[0];
    int stop = start + model->mesh_octnum[0];
    for (int node = start; node < stop; ++node) {
      const mjtNum* aabb = model->oct_aabb + 6 * node;
      for (int corner = 0; corner < 8; ++corner) {
        // Each box stores its center and half-sizes; corner bits select signs.
        mjtNum local[3];
        for (int axis = 0; axis < 3; ++axis) {
          mjtNum sign = (corner & (1 << axis)) ? 1 : -1;
          local[axis] = aabb[axis] + sign * aabb[axis + 3];
        }
        // Undo the rotation and translation applied by mesh compilation.
        mjtNum point[3];
        mju_mulMatVec3(point, rotation, local);
        mju_addTo3(point, model->mesh_pos);
        // A convex mesh contains a point iff it is inside every face plane.
        mjtNum plane_distance = -mjMAXVAL;
        for (const auto& plane : planes) {
          plane_distance =
              std::max(plane_distance, mju_dot3(plane, point) - plane[3]);
        }
        // Skip points too close to the surface for a well-defined sign.
        if (std::abs(plane_distance) < 1e-6) {
          continue;
        }
        bool outside = plane_distance > 0;
        outside_count += outside;
        below_count += point[2] < -0.01;
        inside_count += !outside;
        EXPECT_EQ(model->oct_coeff[8 * node + corner] > 0, outside)
            << (outside ? "Outside" : "Inside") << " point (" << point[0]
            << ", " << point[1] << ", " << point[2] << "), node " << node
            << ", corner " << corner;
      }
    }
    EXPECT_GT(below_count, 0) << "The test must sample points below the mesh.";
    EXPECT_GT(outside_count, below_count);
    if (depth > 1) {
      EXPECT_GT(inside_count, 0);
    }
  }
}

TEST_F(OctreeSDFTest, BoxSDFCoefficients) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box" vertex="-1 -2 -3  1 -2 -3  -1 2 -3  1 2 -3
                               -1 -2 3   1 -2 3   -1 2 3   1 2 3"/>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="box"/>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml, nullptr, error.data(), error.size()),
      mj_deleteSpec);
  ASSERT_THAT(spec.get(), NotNull()) << error.data();
  mjsMesh* mesh = mjs_asMesh(mjs_firstElement(spec.get(), mjOBJ_MESH));
  ASSERT_THAT(mesh, NotNull());
  mesh->octree_maxdepth = 1;
  MjModelPtr model(mj_compile(spec.get(), nullptr));
  ASSERT_THAT(model.get(), NotNull()) << mjs_getError(spec.get());
  ASSERT_EQ(model->nmesh, 1);
  ASSERT_GT(model->mesh_octnum[0], 0);

  const mjtNum half_size[3] = {1, 2, 3};
  mjtNum rotation[9];
  mju_quat2Mat(rotation, model->mesh_quat);
  std::array<int, 4> counts{};
  int start = model->mesh_octadr[0];
  int stop = start + model->mesh_octnum[0];
  for (int node = start; node < stop; ++node) {
    const mjtNum* aabb = model->oct_aabb + 6 * node;
    for (int corner = 0; corner < 8; ++corner) {
      mjtNum local[3], point[3];
      for (int axis = 0; axis < 3; ++axis) {
        mjtNum sign = (corner & (1 << axis)) ? 1 : -1;
        local[axis] = aabb[axis] + sign * aabb[axis + 3];
      }
      mju_mulMatVec3(point, rotation, local);
      mju_addTo3(point, model->mesh_pos);

      // Analytic box SDF: outside Euclidean distance plus inside face distance.
      mjtNum q[3], outside[3];
      int outside_axes = 0;
      for (int axis = 0; axis < 3; ++axis) {
        q[axis] = std::abs(point[axis]) - half_size[axis];
        outside[axis] = std::max(q[axis], mjtNum{0});
        outside_axes += q[axis] > 0;
      }
      ++counts[outside_axes];
      mjtNum expected = mju_norm3(outside) +
                        std::min(std::max({q[0], q[1], q[2]}), mjtNum{0});
      EXPECT_THAT(model->oct_coeff[8 * node + corner],
                  MjNear(expected, 1e-14, 1e-6))
          << "node " << node << ", corner " << corner;
    }
  }
  // Cover inside points and exterior face, edge, and vertex regions.
  for (int count : counts) {
    EXPECT_GT(count, 0);
  }
}

TEST_F(OctreeSDFTest, SphereSDF) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="sphere" builtin="supersphere" params="16 1 1"/>
    </asset>
    <worldbody>
      <geom name="sdf_sphere" type="sdf" mesh="sphere"/>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  EXPECT_GT(model->nmesh, 0);
  EXPECT_EQ(model->geom_type[0], mjGEOM_SDF);

  int geom_id = 0;
  int mesh_id = model->geom_dataid[geom_id];
  mjSDF sdf;
  const mjpPlugin* null_plugin = nullptr;
  sdf.plugin = &null_plugin;
  sdf.id = &mesh_id;
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.geomtype = (mjtGeom*)(model->geom_type + geom_id);

  // Analytic SDF for unit sphere: distance = |p| - 1
  auto analyticSdf = [](const mjtNum* p) -> double {
    return mju_sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) - 1.0;
  };

  int sign_errors = 0;
  int total_points = 0;
  double sum_sq_error = 0.0;

  // Test grid of points
  for (double x = -2.0; x <= 2.0; x += 0.5) {
    for (double y = -2.0; y <= 2.0; y += 0.5) {
      for (double z = -2.0; z <= 2.0; z += 0.5) {
        mjtNum p[3] = {(mjtNum)x, (mjtNum)y, (mjtNum)z};
        double sdf_dist = mjc_distance(model.get(), data.get(), &sdf, p);
        double gt_dist = analyticSdf(p);

        if ((sdf_dist < 0) != (gt_dist < 0)) {
          sign_errors++;
        }

        double error = sdf_dist - gt_dist;
        sum_sq_error += error * error;
        total_points++;
      }
    }
  }

  double rmse = mju_sqrt(sum_sq_error / total_points);

  EXPECT_LT(sign_errors, total_points / 200)
      << "No more than 0.5% of points should have sign errors";
  EXPECT_LT(rmse, 0.11) << "RMSE should be less than 0.11";
}

TEST_F(OctreeSDFTest, TorusSDF) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="torus" builtin="supertorus" params="16 0.3 1 1"/>
    </asset>
    <worldbody>
      <geom name="sdf_torus" type="sdf" mesh="torus"/>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(model.get(), NotNull()) << error.data();
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  EXPECT_GT(model->nmesh, 0);
  EXPECT_EQ(model->geom_type[0], mjGEOM_SDF);

  int geom_id = 0;
  int mesh_id = model->geom_dataid[geom_id];
  mjSDF sdf;
  const mjpPlugin* null_plugin = nullptr;
  sdf.plugin = &null_plugin;
  sdf.id = &mesh_id;
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.geomtype = (mjtGeom*)(model->geom_type + geom_id);

  // Analytic SDF for torus: distance = |p_proj| - r, where p_proj is
  // projection of p onto circle of radius R, and r is minor radius.
  // R=1, r=0.3
  auto analyticSdf = [](const mjtNum* p) -> double {
    double xy = mju_sqrt(p[0] * p[0] + p[1] * p[1]);
    double vec[2] = {xy - 1.0, p[2]};
    return mju_sqrt(vec[0] * vec[0] + vec[1] * vec[1]) - 0.3;
  };

  int sign_errors = 0;
  int total_points = 0;
  double sum_sq_error = 0.0;

  // Test grid of points
  for (mjtNum x = -2.0; x <= 2.0; x += 0.5) {
    for (mjtNum y = -2.0; y <= 2.0; y += 0.5) {
      for (mjtNum z = -2.0; z <= 2.0; z += 0.5) {
        mjtNum p[3] = {x, y, z};
        double sdf_dist = mjc_distance(model.get(), data.get(), &sdf, p);
        double gt_dist = analyticSdf(p);

        if ((sdf_dist < 0) != (gt_dist < 0)) {
          sign_errors++;
        }

        double error = sdf_dist - gt_dist;
        sum_sq_error += error * error;
        total_points++;
      }
    }
  }

  double rmse = mju_sqrt(sum_sq_error / total_points);

  EXPECT_LT(sign_errors, total_points / 20)
      << "No more than 5% of points should have sign errors";
  EXPECT_LT(rmse, 0.52) << "RMSE should be close to 0.516";
}

// ------------- test actuator damping/armature validation ---------------------

using ActuatorTransmissionTest = MujocoTest;

TEST_F(ActuatorTransmissionTest, DampingRejectsSiteTransmission) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint type="slide"/>
        <geom size="1"/>
        <site name="s"/>
      </body>
    </worldbody>
    <actuator>
      <general site="s" damping="1"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("damping requires joint or tendon"));
}

TEST_F(ActuatorTransmissionTest, ArmatureRejectsSiteTransmission) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint type="slide"/>
        <geom size="1"/>
        <site name="s"/>
      </body>
    </worldbody>
    <actuator>
      <general site="s" armature="1"/>
    </actuator>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), IsNull());
  EXPECT_THAT(error.data(), HasSubstr("armature requires joint or tendon"));
}

TEST_F(ActuatorTransmissionTest, GravcompValidation) {
  struct Case {
    const char* name;
    const char* body_extra;
    const char* actuators;
    const char* expected_error;
  };
  const Case cases[] = {
      {"duplicate_same_joint", "",
       R"(<motor name="a1" joint="h" gravcomp="true"/>
          <motor name="a2" jointinparent="h" gravcomp="true"/>)",
       "multiple actuators enable gravcomp"},
      {"conflict_joint_actuatorgravcomp",
       R"(<body>
            <joint name="hc" actuatorgravcomp="true"/>
            <geom size=".1"/>
          </body>)",
       R"(<motor joint="hc" gravcomp="true"/>)",
       "cannot be combined with actuatorgravcomp"},
      {"ball_joint", "", R"(<motor joint="b" gravcomp="true"/>)",
       "hinge or slide joint"},
      {"free_joint", "", R"(<motor joint="f" gravcomp="true"/>)",
       "hinge or slide joint"},
      {"tendon", "", R"(<motor tendon="t" gravcomp="true"/>)",
       "joint or jointinparent transmission"},
      {"site", "", R"(<motor site="s1" gravcomp="true"/>)",
       "joint or jointinparent transmission"},
      {"slidercrank", "",
       R"(<motor cranksite="s1" slidersite="s2" cranklength="1"
            gravcomp="true"/>)",
       "joint or jointinparent transmission"},
      {"body", "", R"(<general body="bh" gravcomp="true"/>)",
       "joint or jointinparent transmission"},
      {"zero_gear", "", R"(<motor joint="h" gear="0" gravcomp="true"/>)",
       "nonzero gear[0]"},
      {"passive_dcmotor", "",
       R"(<dcmotor joint="h" motorconst="1" resistance="1" input="none"
            gravcomp="true"/>)",
       "passive dcmotor"},
      {"zero_k_dcmotor", "",
       R"(<general joint="h" gaintype="dcmotor" biastype="dcmotor"
            gainprm="1 0" gravcomp="true"/>)",
       "positive motor constant"},
  };

  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    std::string xml = std::string(R"(
    <mujoco>
      <worldbody>
        <site name="s2" pos="1 0 0"/>
        <body name="bh">
          <joint name="h"/>
          <geom size=".1"/>
          <site name="s1"/>
        </body>
        <body>
          <joint name="b" type="ball"/>
          <geom size=".1"/>
        </body>
        <body>
          <joint name="f" type="free"/>
          <geom size=".1"/>
        </body>
    )") + c.body_extra +
                      R"(
      </worldbody>
      <tendon>
        <fixed name="t">
          <joint joint="h" coef="1"/>
        </fixed>
      </tendon>
      <actuator>
    )" + c.actuators +
                      R"(
      </actuator>
    </mujoco>
    )";
    std::array<char, 1024> error;
    MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
    ASSERT_THAT(m.get(), IsNull());
    EXPECT_THAT(error.data(), HasSubstr(c.expected_error));
  }
}

TEST_F(ActuatorTransmissionTest, JointActuatorGravcompWarning) {
  using SpecPtr = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
  static constexpr char kWarning[] =
      "joint sets actuatorgravcomp=\"true\" and has a direct joint actuator";

  struct Case {
    const char* name;
    const char* xml;
  };
  const Case warned[] = {
      {"hinge_joint", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="hinge_joint" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <motor joint="hinge_joint"/>
          </actuator>
        </mujoco>
      )"},
      {"slide_jointinparent", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="slide_jointinparent" type="slide"
                     actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <motor jointinparent="slide_jointinparent" gear="-2"/>
          </actuator>
        </mujoco>
      )"},
      {"stacked_hinge", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="stacked_hinge" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <position joint="stacked_hinge" kp="10"/>
            <velocity jointinparent="stacked_hinge" kv="1"/>
          </actuator>
        </mujoco>
      )"},
  };
  for (const Case& c : warned) {
    SCOPED_TRACE(c.name);
    mock_warning_handler.ExpectWarnings(kWarning);
    std::array<char, 1024> error;
    SpecPtr spec(mj_parseXMLString(c.xml, nullptr, error.data(), error.size()),
                 mj_deleteSpec);
    ASSERT_THAT(spec.get(), NotNull()) << error.data();
    MjModelPtr m(mj_compile(spec.get(), nullptr));
    ASSERT_THAT(m.get(), NotNull()) << mjs_getError(spec.get());
    ASSERT_EQ(mjs_numWarnings(spec.get()), 1);
    EXPECT_THAT(mjs_getWarning(spec.get(), 0), HasSubstr(c.name));
    EXPECT_THAT(mjs_getWarning(spec.get(), 0), HasSubstr(kWarning));

    MjModelPtr m2 = LoadModelFromString(c.xml, error.data(), error.size());
    ASSERT_THAT(m2.get(), NotNull()) << error.data();
    EXPECT_THAT(error.data(), HasSubstr(c.name));
    EXPECT_THAT(error.data(), HasSubstr(kWarning));
    testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);
  }

  // ineligible or non-direct actuators compile without warning
  const Case silent[] = {
      {"unactuated_hinge", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="h" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
        </mujoco>
      )"},
      {"site_only", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="h" actuatorgravcomp="true"/>
              <geom size=".1"/>
              <site name="s"/>
            </body>
          </worldbody>
          <actuator>
            <motor site="s"/>
          </actuator>
        </mujoco>
      )"},
      {"tendon_only", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="h" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <tendon>
            <fixed name="t"><joint joint="h" coef="1"/></fixed>
          </tendon>
          <actuator>
            <motor tendon="t"/>
          </actuator>
        </mujoco>
      )"},
      {"ball_joint", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="b" type="ball" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <motor joint="b"/>
          </actuator>
        </mujoco>
      )"},
      {"free_jointinparent", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="f" type="free" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <motor jointinparent="f"/>
          </actuator>
        </mujoco>
      )"},
      {"zero_gear", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="h" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <motor joint="h" gear="0"/>
          </actuator>
        </mujoco>
      )"},
      {"passive_dcmotor", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="h" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <dcmotor joint="h" motorconst="1" resistance="1" input="none"/>
          </actuator>
        </mujoco>
      )"},
      {"zero_k_dcmotor", R"(
        <mujoco>
          <worldbody>
            <body>
              <joint name="h" actuatorgravcomp="true"/>
              <geom size=".1"/>
            </body>
          </worldbody>
          <actuator>
            <general joint="h" gaintype="dcmotor" biastype="dcmotor"
                     gainprm="1 0" dynprm="0"/>
          </actuator>
        </mujoco>
      )"},
  };
  for (const Case& c : silent) {
    SCOPED_TRACE(c.name);
    std::array<char, 1024> error;
    SpecPtr spec(mj_parseXMLString(c.xml, nullptr, error.data(), error.size()),
                 mj_deleteSpec);
    ASSERT_THAT(spec.get(), NotNull()) << error.data();
    MjModelPtr m(mj_compile(spec.get(), nullptr));
    ASSERT_THAT(m.get(), NotNull()) << mjs_getError(spec.get());
    EXPECT_EQ(mjs_numWarnings(spec.get()), 0);
  }

  // conflict with actuator/gravcomp still fails to compile without warning
  {
    static constexpr char xml[] = R"(
      <mujoco>
        <worldbody>
          <body>
            <joint name="hc" actuatorgravcomp="true"/>
            <geom size=".1"/>
          </body>
        </worldbody>
        <actuator>
          <motor joint="hc" gravcomp="true"/>
        </actuator>
      </mujoco>
    )";
    std::array<char, 1024> error;
    SpecPtr spec(mj_parseXMLString(xml, nullptr, error.data(), error.size()),
                 mj_deleteSpec);
    ASSERT_THAT(spec.get(), NotNull()) << error.data();
    MjModelPtr m(mj_compile(spec.get(), nullptr));
    EXPECT_THAT(m.get(), IsNull());
    EXPECT_THAT(mjs_getError(spec.get()),
                HasSubstr("cannot be combined with actuatorgravcomp"));
    EXPECT_EQ(mjs_numWarnings(spec.get()), 0);
  }
}

TEST_F(MujocoTest, CamprojectionAndRangefinderCameraValidation) {
  std::array<char, 1024> error;

  static constexpr char xml_neg_proj[] = R"(
  <mujoco>
    <worldbody>
      <camera name="cam" resolution="-64 -48"/>
      <site name="s"/>
    </worldbody>
    <sensor>
      <camprojection site="s" camera="cam"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr m_neg_proj =
      LoadModelFromString(xml_neg_proj, error.data(), error.size());
  EXPECT_THAT(m_neg_proj.get(), IsNull());
  EXPECT_THAT(error.data(),
              HasSubstr("camera projection sensor requires camera resolution"));

  static constexpr char xml_neg_rf[] = R"(
  <mujoco>
    <worldbody>
      <camera name="cam" resolution="-4 -4"/>
    </worldbody>
    <sensor>
      <rangefinder camera="cam"/>
    </sensor>
  </mujoco>
  )";
  MjModelPtr m_neg_rf =
      LoadModelFromString(xml_neg_rf, error.data(), error.size());
  EXPECT_THAT(m_neg_rf.get(), IsNull());
  EXPECT_THAT(
      error.data(),
      HasSubstr(
          "rangefinder camera sensor requires positive camera resolution"));

  static constexpr char xml_base[] = R"(
  <mujoco>
    <worldbody>
      <body name="b">
        <site name="s"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  mjSpec* spec =
      mj_parseXMLString(xml_base, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();
  mjsSensor* sen = mjs_addSensor(spec);
  sen->type = mjSENS_CAMPROJECTION;
  sen->objtype = mjOBJ_SITE;
  mjs_setString(sen->objname, "s");
  sen->reftype = mjOBJ_BODY;
  mjs_setString(sen->refname, "b");
  mjModel* m_bad_ref = mj_compile(spec, nullptr);
  EXPECT_THAT(m_bad_ref, IsNull());
  EXPECT_THAT(mjs_getError(spec), HasSubstr("camera reference"));
  if (m_bad_ref) {
    mj_deleteModel(m_bad_ref);
  }
  mj_deleteSpec(spec);
}

TEST_F(MujocoTest, AddBodyChildrenWithDeletedChildclassDoesNotInsertNullDef) {
  mjSpec* spec = mj_makeSpec();
  ASSERT_THAT(spec, NotNull());
  mjsDefault* main_def = mjs_getSpecDefault(spec);
  mjsDefault* custom_def = mjs_addDefault(spec, "deleted_cls", nullptr);
  ASSERT_THAT(custom_def, NotNull());

  mjsBody* world = mjs_findBody(spec, "world");
  mjsBody* body = mjs_addBody(world, custom_def);
  ASSERT_THAT(body, NotNull());
  EXPECT_EQ(mjs_getDefault(body->element), custom_def);

  ASSERT_EQ(mjs_delete(spec, custom_def->element), 0) << mjs_getError(spec);
  EXPECT_THAT(mjs_getDefault(body->element), IsNull());

  mjsJoint* jnt = mjs_addJoint(body, nullptr);
  mjsGeom* geom = mjs_addGeom(body, nullptr);
  mjsSite* site = mjs_addSite(body, nullptr);
  mjsCamera* cam = mjs_addCamera(body, nullptr);
  mjsLight* light = mjs_addLight(body, nullptr);

  EXPECT_THAT(mjs_getDefault(body->element), IsNull());
  EXPECT_EQ(mjs_getDefault(jnt->element), main_def);
  EXPECT_EQ(mjs_getDefault(geom->element), main_def);
  EXPECT_EQ(mjs_getDefault(site->element), main_def);
  EXPECT_EQ(mjs_getDefault(cam->element), main_def);
  EXPECT_EQ(mjs_getDefault(light->element), main_def);

  mj_deleteSpec(spec);
}

TEST_F(MujocoTest, AddTreeObjectsFastPathAndInteriorFallback) {
  mjSpec* spec = mj_makeSpec();
  ASSERT_THAT(spec, NotNull());
  mjsBody* world = mjs_findBody(spec, "world");

  // Tail-only body builds, including adding to ancestors on the rightmost path
  // (b1, world) while the last body (b1_a_leaf, b1_b) is deeper.
  mjsBody* b1 = mjs_addBody(world, nullptr);
  mjs_setName(b1->element, "b1");
  mjsBody* b1_a = mjs_addBody(b1, nullptr);
  mjs_setName(b1_a->element, "b1_a");
  mjsBody* b1_a_leaf = mjs_addBody(b1_a, nullptr);
  mjs_setName(b1_a_leaf->element, "b1_a_leaf");
  mjsBody* b1_b = mjs_addBody(b1, nullptr);
  mjs_setName(b1_b->element, "b1_b");
  mjsBody* b2 = mjs_addBody(world, nullptr);
  mjs_setName(b2->element, "b2");

  // Branch 1: first element of each type on a non-last body (ml.empty()).
  mjsJoint* j0 = mjs_addJoint(b1, nullptr);
  j0->axis[0] = 1;
  j0->axis[2] = 0;
  mjs_setName(j0->element, "j0");
  mjsGeom* g0 = mjs_addGeom(b1, nullptr);
  g0->size[0] = 0.1;
  mjs_setName(g0->element, "g0");
  mjsSite* s0 = mjs_addSite(b1, nullptr);
  mjs_setName(s0->element, "s0");
  mjsCamera* c0 = mjs_addCamera(b1, nullptr);
  mjs_setName(c0->element, "c0");
  mjsLight* l0 = mjs_addLight(b1, nullptr);
  mjs_setName(l0->element, "l0");
  mjsFrame* f0 = mjs_addFrame(b1, nullptr);
  mjs_setName(f0->element, "f0");

  // Branch 2: second element of each type on a non-last body whose previous
  // element ends the model list (bl.size() > 1 && ml.back() == bl[size - 2]).
  mjsJoint* j1 = mjs_addJoint(b1, nullptr);
  mjs_setName(j1->element, "j1");
  mjsGeom* g1 = mjs_addGeom(b1, nullptr);
  g1->size[0] = 0.1;
  mjs_setName(g1->element, "g1");
  mjsSite* s1 = mjs_addSite(b1, nullptr);
  mjs_setName(s1->element, "s1");
  mjsCamera* c1 = mjs_addCamera(b1, nullptr);
  mjs_setName(c1->element, "c1");
  mjsLight* l1 = mjs_addLight(b1, nullptr);
  mjs_setName(l1->element, "l1");
  mjsFrame* f1 = mjs_addFrame(b1, nullptr);
  mjs_setName(f1->element, "f1");

  // Branch 3: element of each type on the last body (this == bodies_.back()).
  mjsJoint* j2 = mjs_addFreeJoint(b2);
  mjs_setName(j2->element, "j2");
  mjsGeom* g2 = mjs_addGeom(b2, nullptr);
  g2->size[0] = 0.1;
  mjs_setName(g2->element, "g2");
  mjsSite* s2 = mjs_addSite(b2, nullptr);
  mjs_setName(s2->element, "s2");
  mjsCamera* c2 = mjs_addCamera(b2, nullptr);
  mjs_setName(c2->element, "c2");
  mjsLight* l2 = mjs_addLight(b2, nullptr);
  mjs_setName(l2->element, "l2");
  mjsFrame* f2 = mjs_addFrame(b2, nullptr);
  mjs_setName(f2->element, "f2");

  // Compile immediately after the tail-only build (no fallback rebuilds) and
  // check compiled IDs per element type.
  mjModel* m1 = mj_compile(spec, nullptr);
  ASSERT_THAT(m1, NotNull()) << mjs_getError(spec);
  EXPECT_EQ(m1->nbody, 6);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_BODY, "world"), 0);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_BODY, "b1"), 1);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_BODY, "b1_a"), 2);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_BODY, "b1_a_leaf"), 3);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_BODY, "b1_b"), 4);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_BODY, "b2"), 5);

  EXPECT_EQ(m1->njnt, 3);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_JOINT, "j0"), 0);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_JOINT, "j1"), 1);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_JOINT, "j2"), 2);

  EXPECT_EQ(m1->ngeom, 3);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_GEOM, "g0"), 0);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_GEOM, "g1"), 1);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_GEOM, "g2"), 2);

  EXPECT_EQ(m1->nsite, 3);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_SITE, "s0"), 0);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_SITE, "s1"), 1);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_SITE, "s2"), 2);

  EXPECT_EQ(m1->ncam, 3);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_CAMERA, "c0"), 0);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_CAMERA, "c1"), 1);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_CAMERA, "c2"), 2);

  EXPECT_EQ(m1->nlight, 3);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_LIGHT, "l0"), 0);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_LIGHT, "l1"), 1);
  EXPECT_EQ(mj_name2id(m1, mjOBJ_LIGHT, "l2"), 2);

  // Post-compile tail append + interior fallback insertions, then recompile.
  mjsBody* b3 = mjs_addBody(world, nullptr);
  mjs_setName(b3->element, "b3");
  mjsGeom* g3 = mjs_addGeom(b3, nullptr);
  g3->size[0] = 0.1;
  mjs_setName(g3->element, "g3");

  mjsBody* b1_mid = mjs_addBody(b1, nullptr);
  mjs_setName(b1_mid->element, "b1_mid");
  mjsGeom* g1_mid = mjs_addGeom(b1_a, nullptr);
  g1_mid->size[0] = 0.1;
  mjs_setName(g1_mid->element, "g1_mid");

  mjModel* m2 = mj_compile(spec, nullptr);
  ASSERT_THAT(m2, NotNull()) << mjs_getError(spec);
  EXPECT_EQ(m2->nbody, 8);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_BODY, "b1_b"), 4);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_BODY, "b1_mid"), 5);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_BODY, "b2"), 6);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_BODY, "b3"), 7);

  EXPECT_EQ(m2->ngeom, 5);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_GEOM, "g0"), 0);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_GEOM, "g1"), 1);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_GEOM, "g1_mid"), 2);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_GEOM, "g2"), 3);
  EXPECT_EQ(mj_name2id(m2, mjOBJ_GEOM, "g3"), 4);

  mj_deleteModel(m1);
  mj_deleteModel(m2);
  mj_deleteSpec(spec);
}

TEST_F(MujocoTest, AddTreeObjectsAttachByReferenceSkipsFastPath) {
  mjSpec* parent = mj_makeSpec();
  mjSpec* child = mj_makeSpec();
  mjSpec* leaf = mj_makeSpec();
  mjs_setDeepCopy(parent, false);
  mjs_setDeepCopy(child, false);

  mjsBody* p_world = mjs_findBody(parent, "world");
  mjsBody* p0 = mjs_addBody(p_world, nullptr);
  mjs_setName(p0->element, "p0");
  mjsFrame* pf = mjs_addFrame(p_world, nullptr);

  mjsBody* c_world = mjs_findBody(child, "world");
  mjsBody* c_body = mjs_addBody(c_world, nullptr);
  mjs_setName(c_body->element, "c_body");
  mjsFrame* cf = mjs_addFrame(c_world, nullptr);

  mjsBody* l_world = mjs_findBody(leaf, "world");
  mjsBody* l_body = mjs_addBody(l_world, nullptr);
  mjs_setName(l_body->element, "l_body");

  // 1. Attach a body of C into P by reference.
  ASSERT_THAT(mjs_attach(pf->element, c_body->element, "c_", ""), NotNull())
      << mjs_getError(parent);
  // 2. Add a body to P (resets P's own body IDs).
  mjsBody* p1 = mjs_addBody(p_world, nullptr);
  mjs_setName(p1->element, "p1");
  // 3. Attach something into C (indexes shared elements in C).
  ASSERT_THAT(mjs_attach(cf->element, l_body->element, "l_", ""), NotNull())
      << mjs_getError(child);
  // 4. Append a body to P's world and compile P.
  mjsBody* p2 = mjs_addBody(p_world, nullptr);
  mjs_setName(p2->element, "p2");

  mjModel* m = mj_compile(parent, nullptr);
  ASSERT_THAT(m, NotNull()) << mjs_getError(parent);
  EXPECT_EQ(mj_name2id(m, mjOBJ_BODY, "p0"), 1);
  EXPECT_EQ(mj_name2id(m, mjOBJ_BODY, "c_c_body"), 2);
  EXPECT_EQ(mj_name2id(m, mjOBJ_BODY, "p1"), 3);
  EXPECT_EQ(mj_name2id(m, mjOBJ_BODY, "p2"), 4);

  mj_deleteModel(m);
  mj_deleteSpec(leaf);
  mj_deleteSpec(child);
  mj_deleteSpec(parent);
}

TEST_F(UserObjectsTest, FricMixSpecDefaultsCopyPairAndValidation) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option fricmix="geometric"/>
    <worldbody>
      <geom name="g1" size=".1" friction="0.16 0.04 0.01" priority="1"/>
      <geom name="g2" size=".1" friction="0.64 0.16 0.09"/>
      <geom name="g3" size=".1" friction="0.16 0.04 0.01"/>
    </worldbody>
    <contact>
      <pair geom1="g1" geom2="g2"/>
      <pair geom1="g2" geom2="g3"/>
      <pair geom1="g1" geom2="g3" friction="0.5 0.5 0.02 0.005 0.005"/>
    </contact>
  </mujoco>
  )";
  mjSpec* def_spec = mj_makeSpec();
  EXPECT_EQ(def_spec->option.fricmix, mjFRICMIX_MAX);
  mj_deleteSpec(def_spec);

  std::array<char, 1024> error;
  mjSpec* spec = mj_parseXMLString(xml, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();
  EXPECT_EQ(spec->option.fricmix, mjFRICMIX_GEOMETRIC);

  int pair_idx = 0;
  for (mjsElement* el = mjs_firstElement(spec, mjOBJ_PAIR); el;
       el = mjs_nextElement(spec, el)) {
    if (pair_idx++ < 2) {
      mjs_asPair(el)->friction[0] = std::numeric_limits<double>::quiet_NaN();
    }
  }

  mjSpec* copy = mj_copySpec(spec);
  ASSERT_THAT(copy, NotNull());
  EXPECT_EQ(copy->option.fricmix, mjFRICMIX_GEOMETRIC);
  mjsGeom* g1 = mjs_asGeom(mjs_findElement(copy, mjOBJ_GEOM, "g1"));
  ASSERT_THAT(g1, NotNull());

  MjModelPtr m(mj_compile(copy, nullptr));
  ASSERT_THAT(m.get(), NotNull()) << mjs_getError(copy);
  EXPECT_EQ(m->opt.fricmix, mjFRICMIX_GEOMETRIC);
  // pair 0: priority wins -> 0.16; pair 1: geometric(0.64, 0.16) -> 0.32; pair
  // 2: explicit
  EXPECT_MJTNUM_EQ(m->pair_friction[5 * 0 + 0], 0.16);
  EXPECT_MJTNUM_EQ(m->pair_friction[5 * 1 + 0], 0.32);
  EXPECT_MJTNUM_EQ(m->pair_friction[5 * 2 + 0], 0.5);

  // mutating spec option updates compiled mjCPair mixing
  copy->option.fricmix = mjFRICMIX_MIN;
  MjModelPtr m_min(mj_compile(copy, nullptr));
  ASSERT_THAT(m_min.get(), NotNull()) << mjs_getError(copy);
  EXPECT_EQ(m_min->opt.fricmix, mjFRICMIX_MIN);
  EXPECT_MJTNUM_EQ(m_min->pair_friction[5 * 1 + 0], 0.16);

  // negative friction clamps safely under GEOMETRIC, equal priority
  copy->option.fricmix = mjFRICMIX_GEOMETRIC;
  g1->priority = 0;
  g1->friction[0] = -0.25;
  MjModelPtr m_clamp(mj_compile(copy, nullptr));
  ASSERT_THAT(m_clamp.get(), NotNull()) << mjs_getError(copy);
  EXPECT_MJTNUM_EQ(m_clamp->pair_friction[0], 0.0);

  // out-of-range spec.option.fricmix rejected at compile
  copy->option.fricmix = 99;
  EXPECT_THAT(mj_compile(copy, nullptr), IsNull());
  EXPECT_THAT(mjs_getError(copy), HasSubstr("opt.fricmix"));

  // invalid XML keywords and removed geom/flex attributes rejected
  static constexpr char bad_xml[] =
      "<mujoco><option fricmix='bogus'/></mujoco>";
  EXPECT_THAT(mj_parseXMLString(bad_xml, nullptr, error.data(), error.size()),
              IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid keyword: 'bogus'"));

  static constexpr char removed_avg_xml[] =
      "<mujoco><option fricmix='avg'/></mujoco>";
  EXPECT_THAT(
      mj_parseXMLString(removed_avg_xml, nullptr, error.data(), error.size()),
      IsNull());
  EXPECT_THAT(error.data(), HasSubstr("invalid keyword: 'avg'"));

  static constexpr char removed_geom_attr_xml[] =
      "<mujoco><worldbody><geom size='.1' fricmix='min'/></worldbody></mujoco>";
  EXPECT_THAT(mj_parseXMLString(removed_geom_attr_xml, nullptr, error.data(),
                                error.size()),
              IsNull());

  mj_deleteSpec(copy);
  mj_deleteSpec(spec);
}

TEST_F(MujocoTest, OptionSolMix) {
  // Default option.solmix and spec copy
  mjSpec* spec = mj_makeSpec();
  EXPECT_EQ(spec->option.solmix, mjSOLMIX_AVERAGE);
  spec->option.solmix = mjSOLMIX_SERIES;
  mjSpec* copy = mj_copySpec(spec);
  EXPECT_EQ(copy->option.solmix, mjSOLMIX_SERIES);
  mj_deleteSpec(copy);

  // Compiled <pair> with unset solref/solimp respects option.solmix
  mjsBody* world = mjs_findBody(spec, "world");
  mjsGeom* g0 = mjs_addGeom(world, nullptr);
  mjs_setName(g0->element, "g0");
  g0->size[0] = 0.1;
  g0->solref[0] = 0.02;
  g0->solref[1] = 1.0;
  g0->solimp[0] = 0.0;
  g0->solimp[1] = 0.95;
  g0->solimp[2] = 0.01;

  mjsGeom* g1 = mjs_addGeom(world, nullptr);
  mjs_setName(g1->element, "g1");
  g1->size[0] = 0.1;
  g1->solref[0] = 0.004;
  g1->solref[1] = 1.0;
  g1->solimp[0] = 0.9;
  g1->solimp[1] = 0.8;
  g1->solimp[2] = 0.0;

  // Pair with unset solref/solimp (inherits mixed parameters)
  mjsPair* p_mixed = mjs_addPair(spec, nullptr);
  mjs_setString(p_mixed->geomname1, "g0");
  mjs_setString(p_mixed->geomname2, "g1");
  p_mixed->solref[0] = NAN;
  p_mixed->solimp[0] = NAN;

  // Pair with explicit solref/solimp (overrides option.solmix)
  mjsPair* p_explicit = mjs_addPair(spec, nullptr);
  mjs_setString(p_explicit->geomname1, "g0");
  mjs_setString(p_explicit->geomname2, "g1");
  p_explicit->solref[0] = 0.05;
  p_explicit->solref[1] = 0.7;
  p_explicit->solimp[0] = 0.4;
  p_explicit->solimp[1] = 0.6;
  p_explicit->solimp[2] = 0.002;
  p_explicit->solimp[3] = 0.5;
  p_explicit->solimp[4] = 2.0;

  const mjtNum tol = MjTol(1e-12, 1e-5);
  mjModel* m_ser = mj_compile(spec, nullptr);
  ASSERT_THAT(m_ser, NotNull()) << mjs_getError(spec);
  EXPECT_EQ(m_ser->opt.solmix, mjSOLMIX_SERIES);
  const mjtNum expected_tc = mju_sqrt(0.5 * (0.02 * 0.02 + 0.004 * 0.004));
  EXPECT_NEAR(m_ser->pair_solref[0], expected_tc, tol);
  EXPECT_NEAR(m_ser->pair_solref[1], 1.0, tol);
  EXPECT_EQ(m_ser->pair_solimp[0], 0.0);
  EXPECT_NEAR(m_ser->pair_solimp[1], 2 * 0.95 * 0.8 / (0.95 + 0.8), tol);
  EXPECT_NEAR(m_ser->pair_solimp[2], 0.005, tol);
  // Explicit pair attributes override mixing
  EXPECT_NEAR(m_ser->pair_solref[mjNREF + 0], 0.05, tol);
  EXPECT_NEAR(m_ser->pair_solref[mjNREF + 1], 0.7, tol);
  EXPECT_NEAR(m_ser->pair_solimp[mjNIMP + 0], 0.4, tol);
  mj_deleteModel(m_ser);

  // Same spec compiled under AVERAGE
  spec->option.solmix = mjSOLMIX_AVERAGE;
  mjModel* m_avg = mj_compile(spec, nullptr);
  ASSERT_THAT(m_avg, NotNull()) << mjs_getError(spec);
  EXPECT_NEAR(m_avg->pair_solref[0], 0.012, tol);
  EXPECT_NEAR(m_avg->pair_solimp[0], 0.45, tol);
  mj_deleteModel(m_avg);

  // Invalid runtime solmix fails compilation via mj_validateReferences
  spec->option.solmix = 99;
  EXPECT_EQ(mj_compile(spec, nullptr), nullptr);
  EXPECT_THAT(mjs_getError(spec), HasSubstr("opt.solmix"));
  mj_deleteSpec(spec);

  // Invalid XML keyword fails to load
  std::array<char, 1024> error;
  EXPECT_EQ(LoadModelFromString("<mujoco><option solmix='bogus'/></mujoco>",
                                error.data(), error.size()),
            nullptr);
}

TEST_F(MujocoTest, FreeJointLimitedWarnsUnlessInherited) {
  std::array<char, 1024> error;
  auto compile = [&](const char* xml, int expected_warnings) {
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error.data(), error.size());
    ASSERT_THAT(spec, NotNull()) << error.data();
    mjModel* m = mj_compile(spec, nullptr);
    ASSERT_THAT(m, NotNull()) << mjs_getError(spec);
    EXPECT_EQ(m->jnt_limited[0], 0);
    ASSERT_EQ(mjs_numWarnings(spec), expected_warnings);
    if (expected_warnings > 0) {
      EXPECT_THAT(mjs_getWarning(spec, 0),
                  HasSubstr("free joint cannot be limited"));
    }
    mj_deleteModel(m);
    mj_deleteSpec(spec);
  };

  compile(R"(
    <mujoco>
      <default><joint limited="true"/></default>
      <worldbody>
        <body>
          <joint name="root" type="free"/>
          <geom size=".1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
          0);
  compile(R"(
    <mujoco>
      <default><default class="c"><joint limited="true"/></default></default>
      <worldbody>
        <body childclass="c">
          <joint name="root" type="free"/>
          <geom size=".1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
          0);
  mock_warning_handler.ExpectWarnings("free joint cannot be limited");
  compile(R"(
    <mujoco>
      <worldbody>
        <body>
          <joint name="root" type="free" limited="true"/>
          <geom size=".1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
          1);
}

TEST_F(MujocoTest, CapstanCompileErrors) {
  auto make_xml = [](const char* ten_attrs, const char* path,
                     const char* extra_body = "", const char* act = "") {
    return std::string(R"(
    <mujoco>
      <worldbody>
        <body>
          <joint name="j" type="slide" axis="0 0 1"/>
          <geom size=".05"/>
          <site name="s0" pos="-1 0 0"/>
        </body>
        <site name="peg" pos="0 0 1"/>
        <site name="s1" pos="1 0 0"/>
        <site name="s2" pos="2 0 0"/>)") +
           extra_body + R"(
      </worldbody>
      <tendon>
        <spatial name="rope" )" +
           ten_attrs + ">" + path + R"(
        </spatial>
      </tendon>)" +
           act + "</mujoco>";
  };
  auto expect_err = [](const std::string& xml, const char* substr) {
    char error[1024] = "";
    EXPECT_THAT(LoadModelFromString(xml.c_str(), error, sizeof(error)).get(),
                IsNull())
        << substr;
    EXPECT_THAT(error, HasSubstr(substr));
  };

  expect_err(
      make_xml(
          R"(stiffness="10")",
          R"(<site site="s0"/><site site="peg" capstan="-0.1"/><site site="s1"/>)"),
      "capstan");
  expect_err(
      make_xml(
          R"(stiffness="10")",
          R"(<site site="s0" capstan="0.2"/><site site="peg"/><site site="s1"/>)"),
      "endpoints");
  expect_err(
      make_xml(
          R"(stiffness="10")",
          R"(<site site="s0"/><site site="peg"/><site site="s1" capstan="0.2"/>)"),
      "endpoints");
  expect_err(
      make_xml(
          R"(stiffness="10")",
          R"(<site site="s0"/><site site="peg" capstan="0.3"/><site site="s1"/>)"
          R"(<pulley divisor="2"/><site site="s1"/><site site="s2"/>)"),
      "pulley");
  expect_err(
      make_xml(
          R"(limited="true" range="0 3")",
          R"(<site site="s0"/><site site="peg" capstan="0.3"/><site site="s1"/>)"),
      "tendon 'rope' (id = 0): capstan friction requires nonzero stiffness or "
      "a tendon-transmission actuator (limit-only tendons are not supported)");
  expect_err(
      make_xml(
          R"(stiffness="10")",
          R"(<site site="s0"/><site site="peg" capstan="1e11"/><site site="s1"/>)"),
      "capstan must be in [0,");

  // spool wrap with capstan rejected
  expect_err(
      make_xml(
          R"(stiffness="10")",
          R"(<site site="a"/><geom geom="cyl" turns="2" capstan="0.2"/><site site="s1"/>)",
          R"(<body pos="-2 0 0"><joint type="hinge" axis="0 0 1"/>)"
          R"(<geom name="cyl" type="cylinder" size="0.05 0.1"/>)"
          R"(<site name="a" pos="0.05 0 0"/></body>)"),
      "spool");

  // 8 mixed geom+site frictional bends allowed; 9 rejected
  auto make_mixed_xml = [](int ngeoms, int nsites) {
    std::string body = R"(<site name="s0"/>)", path = R"(<site site="s0"/>)";
    for (int k = 0; k < ngeoms; k++) {
      std::string g = "g" + std::to_string(k), p = "p" + std::to_string(k);
      body += "<geom name=\"" + g + "\" size=\"0.05\" pos=\"" +
              std::to_string(0.2 * (k + 1)) + " 0 0\"/>";
      body += "<site name=\"" + p + "\" pos=\"" +
              std::to_string(0.2 * (k + 1) + 0.1) + " 0 0\"/>";
      path += "<geom geom=\"" + g + "\" capstan=\"0.1\"/>";
      path +=
          "<site site=\"" + p + (k < nsites ? "\" capstan=\"0.1\"/>" : "\"/>");
    }
    return "<mujoco><worldbody>" + body +
           R"(<site name="se" pos="2 0 0"/></worldbody><tendon><spatial stiffness="10">)" +
           path + R"(<site site="se"/></spatial></tendon></mujoco>)";
  };
  char err[1024] = "";
  MjModelPtr m8 =
      LoadModelFromString(make_mixed_xml(4, 4).c_str(), err, sizeof(err));
  ASSERT_THAT(m8.get(), NotNull()) << err;
  EXPECT_EQ(m8->ncap, 8);
  expect_err(make_mixed_xml(5, 4), "at most 8 frictional bends");

  // capstan == mjMAXVAL compiles and round-trips through MJB
  std::string at_max = make_xml(
      R"(stiffness="10")",
      R"(<site site="s0"/><site site="peg" capstan="1e10"/><site site="s1"/>)");
  MjModelPtr mmax = LoadModelFromString(at_max.c_str(), err, sizeof(err));
  ASSERT_THAT(mmax.get(), NotNull()) << err;
  std::vector<char> buf(mj_sizeModel(mmax.get()));
  mj_saveModel(mmax.get(), nullptr, buf.data(), buf.size());
  MjModelPtr mload(mj_loadModelBuffer(buf.data(), buf.size()));
  ASSERT_THAT(mload.get(), NotNull());
  EXPECT_EQ(mload->wrap_capstan[1], static_cast<mjtNum>(1e10));

  // mjSpec errors: NaN, Inf, > FLT_MAX, invalid tensionref, fixed tendon
  mjSpec* s = mj_parseXMLString(at_max.c_str(), nullptr, err, sizeof(err));
  ASSERT_THAT(s, NotNull()) << err;
  mjsTendon* ten = mjs_asTendon(mjs_firstElement(s, mjOBJ_TENDON));
  mjsWrap* w1 = mjs_getWrap(ten, 1);
  for (double bad : {std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity(), 1e40}) {
    w1->capstan = bad;
    EXPECT_THAT(mj_compile(s, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(s), HasSubstr("capstan"));
  }
  w1->capstan = 0.2;
  ten->tensionref = static_cast<mjtTendonRef>(3);
  EXPECT_THAT(mj_compile(s, nullptr), IsNull());
  EXPECT_THAT(mjs_getError(s), HasSubstr("tensionref"));
  ten->tensionref = mjTENREF_MEAN;
  mjsTendon* tf = mjs_addTendon(s, nullptr);
  tf->stiffness[0] = 10;
  mjs_wrapJoint(tf, "j", 1.0)->capstan = 0.2;
  EXPECT_THAT(mj_compile(s, nullptr), IsNull());
  EXPECT_THAT(mjs_getError(s), HasSubstr("capstan"));
  mj_deleteSpec(s);

  // valid tension sources: actuator only, stiffnesspoly only, or capstan=0
  static constexpr char kValidXml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <joint type="slide" axis="0 0 1"/>
        <geom size=".05"/>
        <site name="s0" pos="-1 0 0"/>
      </body>
      <site name="peg" pos="0 0 1"/>
      <site name="s1" pos="1 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="act_only">
        <site site="s0"/>
        <site site="peg" capstan="0.3"/>
        <site site="s1"/>
      </spatial>
      <spatial stiffness="0 5 0">
        <site site="s0"/>
        <site site="peg" capstan="0.3"/>
        <site site="s1"/>
      </spatial>
      <spatial>
        <site site="s0"/>
        <site site="peg" capstan="0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="act_only"/>
    </actuator>
  </mujoco>)";
  MjModelPtr mv = LoadModelFromString(kValidXml, err, sizeof(err));
  ASSERT_THAT(mv.get(), NotNull()) << err;
  EXPECT_EQ(mv->ncap, 2);
}

TEST_F(MujocoTest, CapstanXmlAndSpecRoundTrip) {
  static constexpr char xml[] = R"(
  <mujoco>
    <default>
      <tendon tensionref="first"/>
      <default class="last_ref">
        <tendon tensionref="last"/>
      </default>
    </default>
    <worldbody>
      <body pos="-0.6 0 0">
        <joint type="hinge" axis="0 1 0"/>
        <geom name="spool" type="cylinder" size="0.1 0.1" euler="90 0 0"/>
        <site name="anchor" pos="0 0 0.1"/>
      </body>
      <geom name="idler0" type="cylinder" pos="-0.2 0 0.25" size="0.08 0.1"
            euler="90 0 0"/>
      <site name="side0" pos="-0.2 0 0.4"/>
      <geom name="idler1" type="cylinder" pos="0.2 0 0.25" size="0.08 0.1"
            euler="90 0 0"/>
      <site name="side1" pos="0.2 0 0.4"/>
      <site name="mid" pos="0.5 0 0"/>
      <geom name="sph" type="sphere" pos="0.8 0 0.2" size="0.08"/>
      <site name="sph_side" pos="0.8 0 0.35"/>
      <site name="end" pos="1.1 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="t_first" stiffness="50">
        <site site="anchor"/>
        <geom geom="spool" turns="1"/>
        <geom geom="idler0" sidesite="side0" capstan="0.35"/>
        <geom geom="idler1" sidesite="side1" capstan="0.25"/>
        <site site="mid" capstan="0.15"/>
        <geom geom="sph" sidesite="sph_side" capstan="0.45"/>
        <site site="end"/>
      </spatial>
      <spatial class="last_ref" stiffness="50">
        <site site="anchor"/>
        <site site="mid" capstan="0.6"/>
        <site site="end"/>
      </spatial>
      <spatial tensionref="mean" stiffness="50">
        <site site="anchor"/>
        <site site="mid" capstan="0.2"/>
        <site site="end"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char error[1024] = "";
  const mjtNum tol = MjTol(1e-12, 1e-6);
  mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
  ASSERT_THAT(spec, NotNull()) << error;
  MjModelPtr m1(mj_compile(spec, nullptr));
  ASSERT_THAT(m1.get(), NotNull()) << mjs_getError(spec);
  EXPECT_EQ(m1->ncap, 6);
  EXPECT_EQ(m1->tendon_tensionref[0], mjTENREF_FIRST);
  EXPECT_EQ(m1->tendon_tensionref[1], mjTENREF_LAST);
  EXPECT_EQ(m1->tendon_tensionref[2], mjTENREF_MEAN);
  EXPECT_EQ(m1->wrap_type[1], mjWRAP_SPOOL);
  EXPECT_EQ(m1->wrap_capstan[1], 0);
  EXPECT_NEAR(m1->wrap_capstan[2], 0.35, tol);
  EXPECT_NEAR(m1->wrap_capstan[4], 0.15, tol);
  EXPECT_NEAR(m1->wrap_capstan[5], 0.45, tol);

  // XML round trip
  std::string saved(8192, '\0');
  EXPECT_EQ(
      mj_saveXMLString(spec, saved.data(), saved.size(), error, sizeof(error)),
      0)
      << error;
  MjModelPtr m2 = LoadModelFromString(saved.c_str(), error, sizeof(error));
  ASSERT_THAT(m2.get(), NotNull()) << error;
  EXPECT_EQ(m2->ncap, m1->ncap);
  EXPECT_EQ(m2->nJtenslip, m1->nJtenslip);
  for (int i = 0; i < 3; i++) {
    EXPECT_EQ(m2->tendon_tensionref[i], m1->tendon_tensionref[i]);
  }
  for (int i = 0; i < m1->nwrap; i++) {
    EXPECT_NEAR(m2->wrap_capstan[i], m1->wrap_capstan[i], tol);
  }

  // spec copy, mutate, recompile, copyBack (both geom and site wraps)
  mjSpec* copy = mj_copySpec(spec);
  ASSERT_THAT(copy, NotNull());
  mjsTendon* ten = mjs_asTendon(mjs_findElement(copy, mjOBJ_TENDON, "t_first"));
  ASSERT_THAT(ten, NotNull());
  ten->tensionref = mjTENREF_LAST;
  mjs_getWrap(ten, 2)->capstan = 0.6;
  mjs_getWrap(ten, 4)->capstan = 0.75;
  MjModelPtr m3(mj_compile(copy, nullptr));
  ASSERT_THAT(m3.get(), NotNull()) << mjs_getError(copy);
  EXPECT_EQ(m3->tendon_tensionref[0], mjTENREF_LAST);
  EXPECT_NEAR(m3->wrap_capstan[2], 0.6, tol);
  EXPECT_NEAR(m3->wrap_capstan[4], 0.75, tol);

  m3->tendon_tensionref[0] = mjTENREF_MEAN;
  m3->wrap_capstan[2] = 0.2;
  m3->wrap_capstan[4] = 0.25;
  EXPECT_EQ(mj_copyBack(copy, m3.get()), 1);
  EXPECT_EQ(ten->tensionref, mjTENREF_MEAN);
  EXPECT_NEAR(mjs_getWrap(ten, 2)->capstan, 0.2, tol);
  EXPECT_NEAR(mjs_getWrap(ten, 4)->capstan, 0.25, tol);

  mj_deleteSpec(copy);
  mj_deleteSpec(spec);
}

TEST_F(MujocoTest, SiteEqualityRequiresSecondSite) {
  for (mjtEq type : {mjEQ_CONNECT, mjEQ_WELD}) {
    mjSpec* spec = mj_makeSpec();
    mjsBody* body = mjs_addBody(mjs_findBody(spec, "world"), nullptr);
    mjsSite* site = mjs_addSite(body, nullptr);
    mjs_setName(site->element, "s1");
    mjsEquality* eq = mjs_addEquality(spec, nullptr);
    eq->type = type;
    eq->objtype = mjOBJ_SITE;
    mjs_setString(eq->name1, "s1");
    EXPECT_THAT(mj_compile(spec, nullptr), IsNull());
    EXPECT_THAT(mjs_getError(spec), HasSubstr("second site is required"));
    mj_deleteSpec(spec);
  }
}

}  // namespace
}  // namespace mujoco
