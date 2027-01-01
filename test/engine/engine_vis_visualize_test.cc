// Copyright 2024 DeepMind Technologies Limited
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

#include "src/engine/engine_vis_visualize.h"

#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjvisualize.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_vis_visualize.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::NotNull;

static const char* const kModelPath = "testdata/model.xml";

class MjvSceneTest : public MujocoTest {
 protected:
  static constexpr int kMaxGeom = 10000;

  void InitSceneObjects(mjModel* model, int maxgeom = kMaxGeom) {
    mjv_defaultScene(&scn_);
    mjv_makeScene(model, &scn_, maxgeom);
    mjv_defaultOption(&opt_);
    mjv_defaultPerturb(&pert_);
    mjv_defaultFreeCamera(model, &cam_);

    // enable flags to exercise additional code paths
    for (int i = 0; i < mjNVISFLAG; ++i) {
      opt_.flags[i] = 1;
    }
  }

  void FreeSceneObjects() { mjv_freeScene(&scn_); }

  mjvScene scn_;
  mjvOption opt_;
  mjvPerturb pert_;
  mjvCamera cam_;
};

TEST_F(MjvSceneTest, UpdateScene) {
  const std::string xml_path = GetTestDataFilePath(kModelPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull())
      << "Failed to load model from " << kModelPath << ": " << error;

  InitSceneObjects(model);

  mjData* data = mj_makeData(model);
  while (data->time < .2) {
    mj_step(model, data);
  }

  mjv_updateScene(model, data, &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
  EXPECT_EQ(scn_.status, 0);
  EXPECT_GT(scn_.ngeom, 0);
  EXPECT_GT(scn_.nlight, 0);
  if (model->nskin) EXPECT_GT(scn_.nskin, 0);
  if (model->nflex) EXPECT_GT(scn_.nflex, 0);

  mjv_updateScene(model, data, &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);

  // call mj_copyData to expose any memory leaks in mjv_updateScene
  mjData* data_copy = mj_copyData(nullptr, model, data);

  mj_deleteData(data_copy);
  mj_deleteData(data);
  FreeSceneObjects();
  mj_deleteModel(model);
}

TEST_F(MjvSceneTest, UpdateSceneGeomsExhausted) {
  const std::string xml_path = GetTestDataFilePath(kModelPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull())
      << "Failed to load model from " << kModelPath << ": " << error;

  const int maxgeoms = 1;
  InitSceneObjects(model, maxgeoms);

  mjData* data = mj_makeData(model);
  mj_forward(model, data);

  // clear handlers to avoid test failure; we are explicitly expecting a warning
  mju_clearHandlers();
  mjv_updateScene(model, data, &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
  EXPECT_EQ(scn_.status, 1);
  EXPECT_EQ(scn_.ngeom, maxgeoms);
  mj_deleteData(data);
  FreeSceneObjects();
  mj_deleteModel(model);
}

TEST_F(MjvSceneTest, PrincipalPointFrustumSign) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <camera name="cam" pos="0 0 1" zaxis="0 0 1"
              sensorsize="0.01 0.01" focal="0.01 0.01"
              principal="0 0.002"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());

  // point camera at the fixed cam
  cam_.type = mjCAMERA_FIXED;
  cam_.fixedcamid = 0;
  mjv_updateCamera(model.get(), data.get(), &cam_, &scn_);

  float top = scn_.camera[0].frustum_top;
  float bottom = scn_.camera[0].frustum_bottom;

  // with cy > 0 the principal point is above center, so the frustum should
  // extend further downward than upward: |bottom| > top
  EXPECT_GT(-bottom, top);

  // verify exact values against the pinhole model
  float znear = model->vis.map.znear * model->stat.extent;
  float cy = model->cam_intrinsic[3];
  float fy = model->cam_intrinsic[1];
  float sh = model->cam_sensorsize[1];
  float half = znear / fy * (sh / 2);
  float offset = znear / fy * cy;

  EXPECT_FLOAT_EQ(top, half - offset);
  EXPECT_FLOAT_EQ(bottom, -(half + offset));

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CameraDistortion) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <camera name="pinhole"/>
      <camera name="fisheye" projection="fisheye"
              distortion="0.1 -0.02 0.003 -0.0004"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  InitSceneObjects(model.get());

  // the free camera is perspective with no distortion
  mjv_updateCamera(model.get(), data.get(), &cam_, &scn_);
  EXPECT_EQ(scn_.camera[0].projection, mjPROJ_PERSPECTIVE);

  // a fixed fisheye camera passes projection and coefficients to both views
  cam_.type = mjCAMERA_FIXED;
  cam_.fixedcamid = 1;
  mjv_updateCamera(model.get(), data.get(), &cam_, &scn_);
  const float expected[4] = {0.1, -0.02, 0.003, -0.0004};
  for (int view = 0; view < 2; ++view) {
    EXPECT_EQ(scn_.camera[view].orthographic, 0);
    EXPECT_EQ(scn_.camera[view].projection, mjPROJ_FISHEYE);
    for (int i = 0; i < 4; ++i) {
      EXPECT_FLOAT_EQ(scn_.camera[view].distortion[i], expected[i]);
    }
    for (int i = 4; i < mjNDISTCOEF; ++i) {
      EXPECT_EQ(scn_.camera[view].distortion[i], 0);
    }
  }

  // which mjv_averageCamera and mjv_camera2GLCamera preserve
  mjvGLCamera average = mjv_averageCamera(scn_.camera, scn_.camera + 1);
  EXPECT_EQ(average.projection, mjPROJ_FISHEYE);
  EXPECT_FLOAT_EQ(average.distortion[3], expected[3]);
  mjvGLCamera gl = mjv_camera2GLCamera(model.get(), data.get(), &cam_);
  EXPECT_EQ(gl.projection, mjPROJ_FISHEYE);
  EXPECT_FLOAT_EQ(gl.distortion[0], expected[0]);

  // runtime changes to the model are picked up
  model->cam_distortion[mjNDISTCOEF + 0] = 0.5;
  mjv_updateCamera(model.get(), data.get(), &cam_, &scn_);
  EXPECT_FLOAT_EQ(scn_.camera[0].distortion[0], 0.5);

  // a fixed pinhole camera resets projection and clears distortion
  cam_.fixedcamid = 0;
  mjv_updateCamera(model.get(), data.get(), &cam_, &scn_);
  EXPECT_EQ(scn_.camera[0].projection, mjPROJ_PERSPECTIVE);
  EXPECT_EQ(scn_.camera[0].distortion[0], 0);
  gl = mjv_camera2GLCamera(model.get(), data.get(), &cam_);
  EXPECT_EQ(gl.projection, mjPROJ_PERSPECTIVE);

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, InvalidFixedCamId) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <camera name="cam" pos="0 0 1"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  cam_.type = mjCAMERA_FIXED;

  cam_.fixedcamid = -1;
  EXPECT_THAT(MjuErrorMessageFrom(mjv_updateCamera)(model.get(), data.get(),
                                                    &cam_, &scn_),
              ::testing::HasSubstr("fixed camera id is outside valid range"));
  EXPECT_THAT(MjuErrorMessageFrom(mjv_cameraFrame)(nullptr, nullptr, nullptr,
                                                   nullptr, data.get(), &cam_),
              ::testing::HasSubstr("fixed camera id is outside valid range"));

  cam_.fixedcamid = model->ncam;
  EXPECT_THAT(MjuErrorMessageFrom(mjv_updateCamera)(model.get(), data.get(),
                                                    &cam_, &scn_),
              ::testing::HasSubstr("fixed camera id is outside valid range"));

  FreeSceneObjects();
}

static constexpr char kMeshSiteXml[] = R"(
<mujoco>
  <asset>
    <mesh name="offset_box"
          vertex="1 -.5 0  3 -.5 0  3 .5 0  1 .5 0
                  1 -.5 4  3 -.5 4  3 .5 4  1 .5 4"/>
  </asset>
  <worldbody>
    <body pos=".4 .5 .6" euler="10 20 30">
      <freejoint/>
      <inertial pos="0 0 0" mass="1" diaginertia="1 2 3"/>
      <frame pos=".3 -.2 .1" euler="30 10 20">
        <site name="plain" pos=".1 .2 .3" euler="20 30 10" size=".01"/>
        <site name="mesh" type="mesh" mesh="offset_box"
              pos=".1 .2 .3" euler="20 30 10"/>
        <geom name="reference" type="mesh" mesh="offset_box"
              pos=".1 .2 .3" euler="20 30 10" contype="0" conaffinity="0"/>
      </frame>
    </body>
  </worldbody>
  <sensor>
    <framepos objtype="site" objname="plain"/>
    <framepos objtype="site" objname="mesh"/>
    <framequat objtype="site" objname="plain"/>
    <framequat objtype="site" objname="mesh"/>
    <gyro site="plain"/>
    <gyro site="mesh"/>
    <accelerometer site="plain"/>
    <accelerometer site="mesh"/>
  </sensor>
</mujoco>
)";

TEST_F(MjvSceneTest, MeshSitePreservesAuthoredFrame) {
  MjModelPtr model = LoadModelFromString(kMeshSiteXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  int plain = mj_name2id(model.get(), mjOBJ_SITE, "plain");
  int mesh = mj_name2id(model.get(), mjOBJ_SITE, "mesh");
  for (int j = 0; j < 3; ++j) {
    EXPECT_EQ(model->site_pos[3 * plain + j], model->site_pos[3 * mesh + j]);
  }
  for (int j = 0; j < 4; ++j) {
    EXPECT_EQ(model->site_quat[4 * plain + j], model->site_quat[4 * mesh + j]);
  }
  for (int i = 0; i < model->nv; ++i) {
    data->qvel[i] = 0.1 * (i + 1);
    data->qfrc_applied[i] = 0.2 * (i + 1);
  }
  mj_forward(model.get(), data.get());
  for (int sensor = 0; sensor < model->nsensor; sensor += 2) {
    int adr1 = model->sensor_adr[sensor];
    int adr2 = model->sensor_adr[sensor + 1];
    for (int j = 0; j < model->sensor_dim[sensor]; ++j) {
      EXPECT_NEAR(data->sensordata[adr1 + j], data->sensordata[adr2 + j], 1e-6);
    }
  }
}

TEST_F(MjvSceneTest, MeshSitePreservesVisualPoseAndVolume) {
  MjModelPtr model = LoadModelFromString(kMeshSiteXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  int site = mj_name2id(model.get(), mjOBJ_SITE, "mesh");
  int geom = mj_name2id(model.get(), mjOBJ_GEOM, "reference");
  InitSceneObjects(model.get());
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);
  const mjvGeom* mesh_site = nullptr;
  const mjvGeom* mesh_geom = nullptr;
  for (int i = 0; i < scn_.ngeom; ++i) {
    const mjvGeom* item = scn_.geoms + i;
    if (item->objtype == mjOBJ_SITE && item->objid == site) mesh_site = item;
    if (item->objtype == mjOBJ_GEOM && item->objid == geom) mesh_geom = item;
  }
  ASSERT_THAT(mesh_site, NotNull());
  ASSERT_THAT(mesh_geom, NotNull());
  for (int j = 0; j < 3; ++j) {
    EXPECT_NEAR(mesh_site->pos[j], mesh_geom->pos[j], 1e-6);
  }
  for (int j = 0; j < 9; ++j) {
    EXPECT_NEAR(mesh_site->mat[j], mesh_geom->mat[j], 1e-6);
  }
  EXPECT_EQ(
      mj_insideSite(model.get(), data.get(), site, data->geom_xpos + 3 * geom),
      1);
  mjtNum outside[3] = {100, 100, 100};
  EXPECT_EQ(mj_insideSite(model.get(), data.get(), site, outside), 0);
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, TendonWrapGeodesicLength) {
  constexpr char kWrapXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="0a" pos="0 0 1"/>
      <geom name="0g" type="sphere" size=".1" pos="0 0 0.5"/>
      <site name="0b" pos="0 .05 .15"/>

      <site name="1a" pos=".4 0 1"/>
      <geom name="1g" type="sphere" size=".1" pos=".4 0 0.5"/>
      <site name="1s" pos=".52 0 .5"/>
      <site name="1b" pos=".25 0 .15"/>

      <site name="2a" pos="-.4 0 1"/>
      <geom name="2g" type="sphere" size=".1" pos="-.4 0 0.5"/>
      <site name="2s" pos="-.49 0 .5"/>
      <site name="2b" pos="-.4 0 .15"/>

      <site name="3a" pos="0 1 1"/>
      <geom name="3g" type="cylinder" size=".05 .2" zaxis="0 1 .2" pos="0 1 0.5"/>
      <site name="3s" pos=".12 1 .5"/>
      <site name="3b" pos="-.15 1.1 .15"/>
    </worldbody>
    <tendon>
      <spatial>
        <site site="0a"/>
        <geom geom="0g"/>
        <site site="0b"/>
      </spatial>
      <spatial>
        <site site="1a"/>
        <geom geom="1g" sidesite="1s"/>
        <site site="1b"/>
      </spatial>
      <spatial>
        <site site="2a"/>
        <geom geom="2g" sidesite="2s"/>
        <site site="2b"/>
      </spatial>
      <spatial>
        <site site="3a"/>
        <geom geom="3g" sidesite="3s"/>
        <site site="3b"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kWrapXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  for (int i = 0; i < model->ntendon; ++i) {
    mjtNum vis_length = 0;
    for (int g = 0; g < scn_.ngeom; ++g) {
      const mjvGeom* geom = scn_.geoms + g;
      if (geom->objtype == mjOBJ_TENDON && geom->objid == i) {
        vis_length += 2 * geom->size[2];
      }
    }
    EXPECT_NEAR(vis_length, data->ten_length[i], 1e-3) << "tendon=" << i;
  }

  FreeSceneObjects();
}

// all turns of a tendon wound around a spool are drawn
TEST_F(MjvSceneTest, SpoolTurns) {
  constexpr char kSpoolXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 1 0"/>
        <geom name="drum" type="cylinder" size=".1 .2" zaxis="0 1 0"/>
        <site name="anchor" pos="0 -.1 .1"/>
      </body>
      <geom name="post" type="cylinder" size=".05 .2" pos=".5 0 0"
        zaxis="0 1 0"/>
      <site name="side" pos=".45 0 -.2"/>
      <site name="load" pos=".5 .1 .3"/>
      <site name="end" pos="1 0 .3"/>
    </worldbody>
    <tendon>
      <spatial name="rope">
        <site site="anchor"/>
        <geom geom="drum" turns="5"/>
        <site site="load"/>
      </spatial>
      <spatial name="wrap">
        <site site="load"/>
        <geom geom="post" sidesite="side"/>
        <site site="end"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="rope"/>
    </actuator>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kSpoolXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  InitSceneObjects(m);
  int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
  mjtNum radius = m->geom_size[3 * drum];
  mjtNum pts[3 * mjMAXSPOOL];

  // 5 turns, half a turn, 40 turns, and wound the other way
  for (mjtNum q : {0.0, -28.0, 220.0, -60.0}) {
    d->qpos[0] = q;
    mj_forward(m, d);
    EXPECT_EQ(d->ten_wrapnum[0], 4);
    EXPECT_EQ(d->ten_wrapnum[1], 4);

    // the points along the turns are on the cylinder, and the polyline through
    // them has the length of the wrap, unless turns are left out
    int npts = mjv_spool(m, d, 0, 1, pts, mjMAXSPOOL);
    EXPECT_GT(npts, 2);
    EXPECT_LE(npts, mjMAXSPOOL);
    mjtNum length = 0;
    for (int k = 0; k < npts; k++) {
      mjtNum vec[3], local[3];
      mju_sub3(vec, pts + 3 * k, d->geom_xpos + 3 * drum);
      mju_mulMatTVec3(local, d->geom_xmat + 9 * drum, vec);
      EXPECT_NEAR(mju_sqrt(local[0] * local[0] + local[1] * local[1]), radius,
                  MjTol(1e-15, 1e-6));
      if (k) length += mju_dist3(pts + 3 * k, pts + 3 * k - 3);
    }
    mjtNum wrap =
        d->ten_length[0] - mju_dist3(d->wrap_xpos + 6, d->wrap_xpos + 9);
    if (wrap < 30 * 2 * mjPI * radius) {
      EXPECT_NEAR(length, wrap, 0.01 * wrap) << "hinge angle " << q;
    } else {
      EXPECT_LT(length, wrap);
      EXPECT_GT(length, 30 * 2 * mjPI * radius);
    }

    // the scene has a segment between each pair of these points, and the two
    // straight segments on either side; so has the actuator of the tendon
    mjv_updateScene(m, d, &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
    int nsegment = 0, nactuator = 0;
    for (int g = 0; g < scn_.ngeom; ++g) {
      const mjvGeom* geom = scn_.geoms + g;
      nsegment += geom->objtype == mjOBJ_TENDON && geom->objid == 0;
      nactuator += geom->objtype == mjOBJ_ACTUATOR && geom->objid == 0;
    }
    EXPECT_EQ(nsegment, npts + 1);
    EXPECT_EQ(nactuator, npts + 1);
  }

  // sweep between 22 and 32 stored turns: all turns fit and none are skipped
  for (int s = 0; s <= 200; s++) {
    d->qpos[0] = 2 * mjPI * (17 + 10.0 * s / 200);
    mj_forward(m, d);
    int npts = mjv_spool(m, d, 0, 1, pts, mjMAXSPOOL);
    mjtNum length = 0;
    for (int k = 1; k < npts; k++) {
      length += mju_dist3(pts + 3 * k, pts + 3 * k - 3);
    }
    mjtNum wrap =
        d->ten_length[0] - mju_dist3(d->wrap_xpos + 6, d->wrap_xpos + 9);
    EXPECT_NEAR(length, wrap, 0.01 * wrap) << "step " << s;
  }

  // not the wrap points of a spool: no points
  EXPECT_EQ(mjv_spool(m, d, 0, 0, pts, mjMAXSPOOL), 0);
  EXPECT_EQ(mjv_spool(m, d, 0, 2, pts, mjMAXSPOOL), 0);
  EXPECT_EQ(mjv_spool(m, d, 0, 3, pts, mjMAXSPOOL), 0);
  EXPECT_EQ(mjv_spool(m, d, 1, d->ten_wrapadr[1] + 1, pts, mjMAXSPOOL), 0);

  FreeSceneObjects();
}

// all turns of a tendon wound around a spool and passing over an idler are
// drawn: the turns grow with the hinge angle as the length of the tendon
TEST_F(MjvSceneTest, SpoolIdlerTurns) {
  constexpr char kSpoolIdlerXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 1 0"/>
        <geom name="drum" type="cylinder" size=".1 .2" zaxis="0 1 0"/>
        <site name="anchor" pos="0 -.1 .1"/>
      </body>
      <geom name="post" type="cylinder" size=".05 .2" pos=".5 0 .3"
        zaxis="0 1 0"/>
      <site name="side" pos=".5 0 .4"/>
      <site name="end" pos="1 .1 0"/>
    </worldbody>
    <tendon>
      <spatial name="rope">
        <site site="anchor"/>
        <geom geom="drum" turns="5"/>
        <geom geom="post" sidesite="side"/>
        <site site="end"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kSpoolIdlerXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  InitSceneObjects(m);
  int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
  mjtNum radius = m->geom_size[3 * drum];
  mjtNum pts[3 * mjMAXSPOOL];

  // the points along the turns are on the cylinder, and the length of the
  // polyline through them changes as the length of the tendon
  mjtNum length0 = 0, ten_length0 = 0;
  for (mjtNum q : {0.0, -20.0, 40.0}) {
    d->qpos[0] = q;
    mj_forward(m, d);
    ASSERT_EQ(d->ten_wrapnum[0], 6);
    int npts = mjv_spool(m, d, 0, 1, pts, mjMAXSPOOL);
    EXPECT_GT(npts, 2);
    EXPECT_LE(npts, mjMAXSPOOL);
    mjtNum length = 0;
    for (int k = 0; k < npts; k++) {
      mjtNum vec[3], local[3];
      mju_sub3(vec, pts + 3 * k, d->geom_xpos + 3 * drum);
      mju_mulMatTVec3(local, d->geom_xmat + 9 * drum, vec);
      EXPECT_NEAR(mju_sqrt(local[0] * local[0] + local[1] * local[1]), radius,
                  MjTol(1e-15, 1e-6));
      if (k) length += mju_dist3(pts + 3 * k, pts + 3 * k - 3);
    }
    if (q == 0) {
      length0 = length;
      ten_length0 = d->ten_length[0];
      EXPECT_NEAR(length, 5 * 2 * mjPI * radius, 2 * mjPI * radius);
    } else {
      mjtNum change = d->ten_length[0] - ten_length0;
      EXPECT_NEAR(length - length0, change, 0.01 * mju_abs(change))
          << "hinge angle " << q;
    }

    // the scene has a segment between each pair of these points
    mjv_updateScene(m, d, &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
    int nsegment = 0;
    for (int g = 0; g < scn_.ngeom; ++g) {
      const mjvGeom* geom = scn_.geoms + g;
      nsegment += geom->objtype == mjOBJ_TENDON && geom->objid == 0;
    }
    EXPECT_GT(nsegment, npts);
  }

  // not the wrap points of the spool: no points
  EXPECT_EQ(mjv_spool(m, d, 0, 0, pts, mjMAXSPOOL), 0);
  EXPECT_EQ(mjv_spool(m, d, 0, 3, pts, mjMAXSPOOL), 0);

  FreeSceneObjects();
}

// small and degenerate buffers passed to mjv_spool must not write out of bounds
// or flip the sign of the winding arc
TEST_F(MjvSceneTest, SpoolSmallBuffer) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="drum">
        <joint name="drum" axis="0 1 0"/>
        <geom name="drum" type="cylinder" size=".1 .2" zaxis="0 1 0"/>
        <site name="anchor" pos="0 -.1 .1"/>
      </body>
      <site name="end" pos=".5 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="rope">
        <site site="anchor"/>
        <geom geom="drum" turns="5"/>
        <site site="end"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  int drum = mj_name2id(m, mjOBJ_GEOM, "drum");
  mjtNum radius = m->geom_size[3 * drum];

  auto signed_sweep = [&](const mjtNum* pts, int n) {
    mjtNum sweep = 0;
    for (int k = 1; k < n; ++k) {
      mjtNum v0[3], v1[3], l0[3], l1[3];
      mju_sub3(v0, pts + 3 * (k - 1), d->geom_xpos + 3 * drum);
      mju_sub3(v1, pts + 3 * k, d->geom_xpos + 3 * drum);
      mju_mulMatTVec3(l0, d->geom_xmat + 9 * drum, v0);
      mju_mulMatTVec3(l1, d->geom_xmat + 9 * drum, v1);
      mjtNum cross = l0[0] * l1[1] - l0[1] * l1[0];
      mjtNum dot = l0[0] * l1[0] + l0[1] * l1[1];
      sweep += mju_atan2(cross, dot);
    }
    return sweep;
  };

  // null buffer and npts < 2 return 0 without writing out of bounds
  mj_forward(m, d);
  EXPECT_EQ(mjv_spool(m, d, 0, 1, nullptr, mjMAXSPOOL), 0);
  for (int nbuf : {-2, -1, 0, 1}) {
    std::vector<mjtNum> buf(nbuf > 0 ? 3 * nbuf : 1, 0);
    EXPECT_EQ(mjv_spool(m, d, 0, 1, buf.data(), nbuf), 0) << "nbuf=" << nbuf;
  }

  // multi-turn, fractional-turn, and opposite-sign windings with npts < 17
  for (mjtNum q : {0.0, -26.0, -60.0}) {
    d->qpos[0] = q;
    mj_forward(m, d);
    ASSERT_EQ(d->ten_wrapnum[0], 4);
    mjtNum pts_ref[3 * mjMAXSPOOL];
    int n_ref = mjv_spool(m, d, 0, 1, pts_ref, mjMAXSPOOL);
    ASSERT_GT(n_ref, 2);
    mjtNum ref_sweep = signed_sweep(pts_ref, n_ref);

    for (int nbuf : {2, 3, 4, 6, 10, 16, 17}) {
      std::vector<mjtNum> buf(3 * nbuf, 0);
      int n = mjv_spool(m, d, 0, 1, buf.data(), nbuf);
      EXPECT_GE(n, 2) << "q=" << q << " nbuf=" << nbuf;
      EXPECT_LE(n, nbuf) << "q=" << q << " nbuf=" << nbuf;
      for (int k = 0; k < n; ++k) {
        mjtNum v[3], loc[3];
        mju_sub3(v, buf.data() + 3 * k, d->geom_xpos + 3 * drum);
        mju_mulMatTVec3(loc, d->geom_xmat + 9 * drum, v);
        EXPECT_NEAR(mju_sqrt(loc[0] * loc[0] + loc[1] * loc[1]), radius,
                    MjTol(1e-14, 1e-5))
            << "q=" << q << " nbuf=" << nbuf << " k=" << k;
      }
      // for nbuf >= 3 at these fractional-turn angles, at least one interior
      // point must be emitted and its winding sign must match ref
      if (nbuf >= 3) {
        EXPECT_GE(n, 3) << "q=" << q << " nbuf=" << nbuf;
        if (n >= 3) {
          mjtNum sw = signed_sweep(buf.data(), n);
          EXPECT_GT(sw * ref_sweep, 0) << "q=" << q << " nbuf=" << nbuf
                                       << " ref=" << ref_sweep << " sw=" << sw;
        }
      }
    }
  }
}

TEST_F(MjvSceneTest, FlexDim2FlatskinNormalsPointOutward) {
  constexpr char kFlexXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="sheet" type="direct" dim="2" radius="0.01" flatskin="true"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kFlexXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  // First 3 vertices belong to the +radius face (normal +z), next 3 to the
  // -radius face (normal -z).
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(scn_.flexnormal[3 * k + 0], 0.0f, 1e-5f);
    EXPECT_NEAR(scn_.flexnormal[3 * k + 1], 0.0f, 1e-5f);
    EXPECT_NEAR(scn_.flexnormal[3 * k + 2], 1.0f, 1e-5f);
  }
  for (int k = 3; k < 6; ++k) {
    EXPECT_NEAR(scn_.flexnormal[3 * k + 0], 0.0f, 1e-5f);
    EXPECT_NEAR(scn_.flexnormal[3 * k + 1], 0.0f, 1e-5f);
    EXPECT_NEAR(scn_.flexnormal[3 * k + 2], -1.0f, 1e-5f);
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, ContactSurfaceVelocityArrow) {
  // Static belt before body, static belt after body, and welded static body
  // declared after movable body (higher bodyid, still static).
  constexpr char kBeltFirstXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="belt" type="plane" size="5 5 .1" surfacevel="1 0 0  0 0 0"/>
      <body pos="0 0 .09">
        <freejoint/>
        <geom type="sphere" size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  constexpr char kBeltSecondXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 .09">
        <freejoint/>
        <geom type="sphere" size=".1"/>
      </body>
      <geom name="belt" type="plane" size="5 5 .1" surfacevel="1 0 0  0 0 0"/>
    </worldbody>
  </mujoco>
  )";
  constexpr char kWeldedBeltAfterBodyXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 .09">
        <freejoint/>
        <geom type="sphere" size=".1"/>
      </body>
      <body name="conveyor">
        <geom name="belt" type="plane" size="5 5 .1"
          surfacevel="1 0 0  0 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  for (const char* xml :
       {kBeltFirstXml, kBeltSecondXml, kWeldedBeltAfterBodyXml}) {
    MjModelPtr model = LoadModelFromString(xml);
    ASSERT_THAT(model.get(), NotNull());
    MjDataPtr data = MakeData(model);
    mj_forward(model.get(), data.get());
    ASSERT_EQ(data->ncon, 1);

    InitSceneObjects(model.get());
    mjv_defaultOption(&opt_);
    opt_.flags[mjVIS_CONTACTPOINT] = 1;
    mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                    &scn_);

    int n_arrows = 0;
    int n_arrows2 = 0;
    const mjvGeom* arrow = nullptr;
    for (int i = 0; i < scn_.ngeom; ++i) {
      if (scn_.geoms[i].type == mjGEOM_ARROW) {
        arrow = &scn_.geoms[i];
        ++n_arrows;
      } else if (scn_.geoms[i].type == mjGEOM_ARROW2) {
        ++n_arrows2;
      }
    }
    EXPECT_EQ(n_arrows, 1);
    EXPECT_EQ(n_arrows2, 0);
    if (arrow) {
      EXPECT_NEAR(arrow->size[2], 0.5f, 1e-5f);
      // Arrow +z axis (third column of mat) points along +x belt velocity.
      EXPECT_NEAR(arrow->mat[2], 1.0f, 1e-5f);
      EXPECT_NEAR(arrow->mat[5], 0.0f, 1e-5f);
      EXPECT_NEAR(arrow->mat[8], 0.0f, 1e-5f);
    }

    // Frictionless contacts (dim == 1) do not draw a surface velocity arrow.
    data->contact[0].dim = 1;
    mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                    &scn_);
    n_arrows = 0;
    for (int i = 0; i < scn_.ngeom; ++i) {
      if (scn_.geoms[i].type == mjGEOM_ARROW ||
          scn_.geoms[i].type == mjGEOM_ARROW2) {
        ++n_arrows;
      }
    }
    EXPECT_EQ(n_arrows, 0);

    FreeSceneObjects();
  }

  // Two movable bodies: double-sided arrow (mjGEOM_ARROW2) along tangent axis.
  constexpr char kTwoMovableXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 0">
        <freejoint/>
        <geom type="sphere" size=".1" surfacevel="1 0 0  0 0 0"/>
      </body>
      <body pos="0 0 .19">
        <freejoint/>
        <geom type="sphere" size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(kTwoMovableXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->ncon, 1);

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  opt_.flags[mjVIS_CONTACTPOINT] = 1;
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  int n_arrows = 0;
  int n_arrows2 = 0;
  const mjvGeom* arrow2 = nullptr;
  for (int i = 0; i < scn_.ngeom; ++i) {
    if (scn_.geoms[i].type == mjGEOM_ARROW) {
      ++n_arrows;
    } else if (scn_.geoms[i].type == mjGEOM_ARROW2) {
      arrow2 = &scn_.geoms[i];
      ++n_arrows2;
    }
  }
  EXPECT_EQ(n_arrows, 0);
  EXPECT_EQ(n_arrows2, 1);
  if (arrow2) {
    EXPECT_NEAR(arrow2->size[2], 0.5f, 1e-5f);
    EXPECT_NEAR(std::abs(arrow2->mat[2]), 1.0f, 1e-5f);
    EXPECT_NEAR(arrow2->mat[5], 0.0f, 1e-5f);
    EXPECT_NEAR(arrow2->mat[8], 0.0f, 1e-5f);
  }
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, GeomCastshadow) {
  constexpr char kXml[] = R"(
  <mujoco>
    <default>
      <default class="noshadow">
        <geom castshadow="false"/>
      </default>
    </default>
    <worldbody>
      <geom name="default_geom" type="sphere" size="0.1"/>
      <geom name="noshadow_explicit" type="sphere" size="0.1" castshadow="false"/>
      <geom name="noshadow_class" class="noshadow" type="sphere" size="0.1"/>
      <geom name="override_class" class="noshadow" type="sphere" size="0.1" castshadow="true"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  ASSERT_EQ(model->ngeom, 4);
  EXPECT_EQ(model->geom_castshadow[0], 1);
  EXPECT_EQ(model->geom_castshadow[1], 0);
  EXPECT_EQ(model->geom_castshadow[2], 0);
  EXPECT_EQ(model->geom_castshadow[3], 1);

  // XML save/load round-trip preserves geom_castshadow
  const std::string saved_xml = SaveAndReadXml(model.get());
  MjModelPtr reloaded = LoadModelFromString(saved_xml);
  ASSERT_THAT(reloaded.get(), NotNull());
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(reloaded->geom_castshadow[i], model->geom_castshadow[i])
        << "i=" << i;
  }

  // mjv_initGeom defaults castshadow to 1
  mjvGeom init_geom;
  mjv_initGeom(&init_geom, mjGEOM_SPHERE, nullptr, nullptr, nullptr, nullptr);
  EXPECT_EQ(init_geom.castshadow, 1);

  // mjv_updateScene propagates model->geom_castshadow and picks up runtime
  // edits
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_STATIC,
                  &scn_);

  for (int g = 0; g < scn_.ngeom; ++g) {
    const mjvGeom& geom = scn_.geoms[g];
    if (geom.objtype == mjOBJ_GEOM) {
      EXPECT_EQ(geom.castshadow, model->geom_castshadow[geom.objid])
          << "objid=" << geom.objid;
    }
  }

  model->geom_castshadow[0] = 0;
  model->geom_castshadow[1] = 1;
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_STATIC,
                  &scn_);
  for (int g = 0; g < scn_.ngeom; ++g) {
    const mjvGeom& geom = scn_.geoms[g];
    if (geom.objtype == mjOBJ_GEOM) {
      EXPECT_EQ(geom.castshadow, model->geom_castshadow[geom.objid])
          << "objid=" << geom.objid;
    }
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, AddFlexBvhGeomsDoesNotLeakStack) {
  static constexpr char kFlexXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="softbody">
        <flexcomp name="soft" type="grid" count="2 2 2" spacing=".05 .05 .05"
                  dim="3" radius=".001" mass=".005" dof="trilinear"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(kFlexXml);
  ASSERT_THAT(model.get(), NotNull());
  ASSERT_GT(model->nflex, 0);
  ASSERT_GT(model->flex_interp[0], 0);

  InitSceneObjects(model.get());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  size_t pstack_before = data->pstack;
  for (int frame = 0; frame < 5; ++frame) {
    mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                    &scn_);
    EXPECT_EQ(data->pstack, pstack_before)
        << "pstack leaked at frame " << frame;
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, AddMeshBvhGeomsSkipsHfield) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="m" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
      <hfield name="h1" nrow="2" ncol="2" size="1 1 1 1"/>
      <hfield name="h2" nrow="2" ncol="2" size="1 1 1 1"/>
    </asset>
    <worldbody>
      <geom type="mesh" mesh="m" pos="0 0 0"/>
      <geom type="hfield" hfield="h1" pos="10 0 0"/>
      <geom type="hfield" hfield="h2" pos="20 0 0"/>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  EXPECT_EQ(model->nmesh, 1);
  EXPECT_EQ(model->nhfield, 2);

  InitSceneObjects(model.get());
  for (int i = 0; i < mjNVISFLAG; ++i) {
    opt_.flags[i] = 0;
  }
  opt_.flags[mjVIS_MESHBVH] = 1;

  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  int mesh_lineboxes = 0;
  int hfield_lineboxes = 0;
  for (int g = 0; g < scn_.ngeom; ++g) {
    if (scn_.geoms[g].type == mjGEOM_LINEBOX &&
        scn_.geoms[g].category == mjCAT_DECOR) {
      if (scn_.geoms[g].pos[0] > 5.0f) {
        hfield_lineboxes++;
      } else {
        mesh_lineboxes++;
      }
    }
  }
  EXPECT_GT(mesh_lineboxes, 0);
  EXPECT_EQ(hfield_lineboxes, 0);

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, MakeSceneFlexDim1AllocatesZeroFaces) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="cable" type="direct" dim="1"
                point="0 0 0  1 0 0  2 0 0" element="0 1  1 2"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  ASSERT_EQ(model->nflex, 1);
  ASSERT_EQ(model->flex_dim[0], 1);
  ASSERT_EQ(model->flex_elemnum[0], 2);

  InitSceneObjects(model.get());
  EXPECT_EQ(scn_.flexfacenum[0], 0);
  EXPECT_EQ(scn_.flexface, nullptr);
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CatenaryTendonLabelsOnlyFirstSegment) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s0" pos="0 0 1"/>
      <site name="s1" pos="1 0 1"/>
    </worldbody>
    <tendon>
      <spatial name="rope" limited="true" range="0 2.0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  opt_.label = mjLABEL_TENDON;
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  int tendon_geoms = 0;
  int labeled_geoms = 0;
  for (int i = 0; i < scn_.ngeom; ++i) {
    const mjvGeom& geom = scn_.geoms[i];
    if (geom.objtype == mjOBJ_TENDON && geom.objid == 0) {
      if (tendon_geoms == 0) {
        EXPECT_NE(geom.label[0], '\0');
      }
      tendon_geoms++;
      if (geom.label[0] != '\0') {
        labeled_geoms++;
      }
    }
  }
  EXPECT_GT(tendon_geoms, 1);
  EXPECT_EQ(labeled_geoms, 1);
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CatenaryDampedCable) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s0" pos="0 0 1"/>
      <site name="s1" pos="1 0 1"/>
    </worldbody>
    <tendon>
      <!-- 0: damped cable -> catenary -->
      <spatial stiffness="100" damping="5" springlength="0 2.0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <!-- 1: polynomial-damped cable -> catenary -->
      <spatial stiffness="100" damping="0 5 1" springlength="0 2.0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <!-- 2: limited tendon with slack damping (not a cable) -> straight -->
      <spatial limited="true" range="0 2.0" damping="5">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <!-- 3: limited undamped tendon -> catenary -->
      <spatial limited="true" range="0 2.0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <!-- 4: damped spatial tendon with springlength 0 0 -> straight -->
      <spatial stiffness="100" damping="5" springlength="0 0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <!-- 5: zero-stiffness damped cable with range limit -> catenary -->
      <spatial limited="true" range="0 2.0" damping="5" springlength="0 2.0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  // tendon 5 has damping without stiffness, which has no effect
  mock_warning_handler.ExpectWarnings("zero stiffness");
  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  int counts[6] = {0};
  for (int i = 0; i < scn_.ngeom; ++i) {
    const mjvGeom& geom = scn_.geoms[i];
    if (geom.objtype == mjOBJ_TENDON && geom.objid >= 0 && geom.objid < 6) {
      counts[geom.objid]++;
    }
  }
  EXPECT_GT(counts[0], 1);
  EXPECT_GT(counts[1], 1);
  EXPECT_EQ(counts[2], 1);
  EXPECT_GT(counts[3], 1);
  EXPECT_EQ(counts[4], 1);
  EXPECT_GT(counts[5], 1);
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CatenaryTautCableFinite) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s0" pos="0 0 1"/>
      <body pos="1 0 1">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".05"/>
        <site name="horiz"/>
      </body>
      <body pos="0.6 0 1.8">
        <joint type="slide" axis="0.6 0 0.8"/>
        <geom size=".05"/>
        <site name="incl"/>
      </body>
      <body pos="0 0 2">
        <joint type="slide" axis="0 0 1"/>
        <geom size=".05"/>
        <site name="vert"/>
      </body>
      <body pos="1e-8 0 2">
        <joint type="slide" axis="0 0 1"/>
        <geom size=".05"/>
        <site name="nearvert"/>
      </body>
    </worldbody>
    <tendon>
      <!-- 0: horizontal damped cable -->
      <spatial stiffness="100" damping="5" springlength="0 1.0">
        <site site="s0"/>
        <site site="horiz"/>
      </spatial>
      <!-- 1: inclined damped cable -->
      <spatial stiffness="100" damping="5" springlength="0 1.0">
        <site site="s0"/>
        <site site="incl"/>
      </spatial>
      <!-- 2: vertical damped cable (h = 0) -->
      <spatial stiffness="100" damping="5" springlength="0 1.0">
        <site site="s0"/>
        <site site="vert"/>
      </spatial>
      <!-- 3: near-vertical damped cable (h -> 0) -->
      <spatial stiffness="100" damping="5" springlength="0 1.0">
        <site site="s0"/>
        <site site="nearvert"/>
      </spatial>
      <!-- 4: horizontal undamped cable -->
      <spatial stiffness="100" springlength="0 1.0">
        <site site="s0"/>
        <site site="horiz"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);

  const mjtNum eps = std::numeric_limits<mjtNum>::epsilon();
  const mjtNum offsets[] = {
      -0.1,     -1e-4,    -1e-6, -1000 * eps, -100 * eps, -10 * eps,
      -2 * eps, -1 * eps, 0,     1 * eps,     2 * eps,
  };
  for (mjtNum dq : offsets) {
    for (int j = 0; j < model->nq; ++j) {
      data->qpos[j] = dq;
    }
    mj_forward(model.get(), data.get());
    mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                    &scn_);

    int counts[5] = {0};
    for (int i = 0; i < scn_.ngeom; ++i) {
      const mjvGeom& geom = scn_.geoms[i];
      if (geom.objtype != mjOBJ_TENDON) {
        continue;
      }
      ASSERT_GE(geom.objid, 0);
      ASSERT_LT(geom.objid, 5);
      counts[geom.objid]++;
      for (int k = 0; k < 3; ++k) {
        EXPECT_TRUE(std::isfinite(geom.pos[k]))
            << "dq=" << dq << " tendon=" << geom.objid << " pos[" << k << "]";
        EXPECT_TRUE(std::isfinite(geom.size[k]))
            << "dq=" << dq << " tendon=" << geom.objid << " size[" << k << "]";
      }
      for (int k = 0; k < 9; ++k) {
        EXPECT_TRUE(std::isfinite(geom.mat[k]))
            << "dq=" << dq << " tendon=" << geom.objid << " mat[" << k << "]";
      }
    }
    for (int t = 0; t < 5; ++t) {
      EXPECT_GE(counts[t], 1) << "dq=" << dq << " tendon=" << t;
      if (dq >= 0) {
        EXPECT_EQ(counts[t], 1) << "dq=" << dq << " tendon=" << t;
      } else if (dq == mjtNum(-0.1)) {
        EXPECT_GT(counts[t], 1) << "dq=" << dq << " tendon=" << t;
      }
    }
  }
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CatenaryBufferBounds) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s0" pos="0 0 1"/>
      <site name="sh" pos="1 0 1"/>
      <site name="sv" pos="0 0 2"/>
    </worldbody>
    <tendon>
      <spatial stiffness="100" damping="5" springlength="0 2.0">
        <site site="s0"/>
        <site site="sh"/>
      </spatial>
      <spatial stiffness="100" damping="5" springlength="0 2.0">
        <site site="s0"/>
        <site site="sv"/>
      </spatial>
      <spatial stiffness="100" springlength="0 2.0">
        <site site="s0"/>
        <site site="sh"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);

  // mjv_updateScene with small/negative numslices (e.g. mutated in memory)
  for (int slices : {-1, -2, 0, 1}) {
    model->vis.quality.numslices = slices;
    mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                    &scn_);
    for (int i = 0; i < scn_.ngeom; ++i) {
      const mjvGeom& geom = scn_.geoms[i];
      if (geom.objtype != mjOBJ_TENDON) {
        continue;
      }
      for (int k = 0; k < 3; ++k) {
        EXPECT_TRUE(std::isfinite(geom.pos[k]));
        EXPECT_TRUE(std::isfinite(geom.size[k]));
      }
    }
  }

  // direct mjv_catenary calls with exact-size heap buffers (checked by ASan)
  const mjtNum x0[3] = {0, 0, 1};
  const mjtNum xh[3] = {1, 0, 1};
  const mjtNum xv[3] = {0, 0, 2};
  const mjtNum grav[3] = {0, 0, -9.81};

  // null buffer returns 0 on every branch
  EXPECT_EQ(mjv_catenary(x0, xh, grav, 1.0, nullptr, 10), 0);
  EXPECT_EQ(mjv_catenary(x0, xv, grav, 2.0, nullptr, 10), 0);
  EXPECT_EQ(mjv_catenary(x0, xh, grav, 2.0, nullptr, 10), 0);

  // small/non-positive ncatenary must not write out of bounds
  for (int n : {-2, -1, 0, 1, 2}) {
    std::vector<mjtNum> buf(n > 0 ? 3 * n : 1, 0);
    mjtNum* ptr = buf.data();
    // taut (dist == length, needs >= 2)
    int n_taut = mjv_catenary(x0, xh, grav, 1.0, ptr, n);
    EXPECT_EQ(n_taut, n >= 2 ? 2 : 0) << "n=" << n;
    // near-taut degenerate fallback (needs >= 2)
    int n_deg = mjv_catenary(x0, xh, grav, 1.0 + 1e-12, ptr, n);
    EXPECT_EQ(n_deg, n >= 2 ? 2 : 0) << "n=" << n;
    // vertical hanging-bead branch (needs >= 3)
    int n_bead = mjv_catenary(x0, xv, grav, 2.0, ptr, n);
    EXPECT_EQ(n_bead, n >= 3 ? 3 : 0) << "n=" << n;
    // slack full catenary (needs >= 2)
    int n_full = mjv_catenary(x0, xh, grav, 2.0, ptr, n);
    EXPECT_EQ(n_full, n >= 2 ? n : 0) << "n=" << n;
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, Model2RoomDoesNotScaleTranslation) {
  mjvScene scn;
  mjv_defaultScene(&scn);
  scn.enabletransform = 1;
  scn.translate[0] = 10.0f;
  scn.translate[1] = -4.0f;
  scn.translate[2] = 6.0f;
  scn.rotate[0] = 1.0f;
  scn.rotate[1] = 0.0f;
  scn.rotate[2] = 0.0f;
  scn.rotate[3] = 0.0f;
  scn.scale = 2.0f;

  mjtNum modelpos[3] = {3.0, 5.0, -2.0};
  mjtNum modelquat[4] = {1.0, 0.0, 0.0, 0.0};
  mjtNum roompos[3] = {0.0, 0.0, 0.0};
  mjtNum roomquat[4] = {1.0, 0.0, 0.0, 0.0};
  mjtNum roundtrip_pos[3] = {0.0, 0.0, 0.0};
  mjtNum roundtrip_quat[4] = {1.0, 0.0, 0.0, 0.0};

  mjv_model2room(roompos, roomquat, modelpos, modelquat, &scn);
  EXPECT_MJTNUM_EQ(roompos[0], static_cast<mjtNum>(10.0 + 2.0 * 3.0));
  EXPECT_MJTNUM_EQ(roompos[1], static_cast<mjtNum>(-4.0 + 2.0 * 5.0));
  EXPECT_MJTNUM_EQ(roompos[2], static_cast<mjtNum>(6.0 + 2.0 * (-2.0)));

  mjv_room2model(roundtrip_pos, roundtrip_quat, roompos, roomquat, &scn);
  EXPECT_MJTNUM_EQ(roundtrip_pos[0], modelpos[0]);
  EXPECT_MJTNUM_EQ(roundtrip_pos[1], modelpos[1]);
  EXPECT_MJTNUM_EQ(roundtrip_pos[2], modelpos[2]);
}

TEST_F(MjvSceneTest, MovePerturbInvalidSelect) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 1">
        <freejoint/>
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  for (int bad_sel : {0, -1, static_cast<int>(model->nbody)}) {
    mjv_defaultPerturb(&pert_);
    pert_.select = bad_sel;

    mjv_movePerturb(model.get(), data.get(), mjMOUSE_MOVE_V_REL, 0.25, 0.35,
                    &scn_, &pert_);
    EXPECT_MJTNUM_EQ(pert_.refpos[0], static_cast<mjtNum>(0.0))
        << "bad_sel=" << bad_sel;
    EXPECT_MJTNUM_EQ(pert_.refpos[1], static_cast<mjtNum>(0.0))
        << "bad_sel=" << bad_sel;
    EXPECT_MJTNUM_EQ(pert_.refpos[2], static_cast<mjtNum>(0.0))
        << "bad_sel=" << bad_sel;

    mjv_movePerturb(model.get(), data.get(), mjMOUSE_ROTATE_V, 0.25, 0.35,
                    &scn_, &pert_);
    EXPECT_MJTNUM_EQ(pert_.refquat[0], static_cast<mjtNum>(1.0))
        << "bad_sel=" << bad_sel;
    EXPECT_MJTNUM_EQ(pert_.refquat[1], static_cast<mjtNum>(0.0))
        << "bad_sel=" << bad_sel;
    EXPECT_MJTNUM_EQ(pert_.refquat[2], static_cast<mjtNum>(0.0))
        << "bad_sel=" << bad_sel;
    EXPECT_MJTNUM_EQ(pert_.refquat[3], static_cast<mjtNum>(0.0))
        << "bad_sel=" << bad_sel;
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, ApplyPerturbForceCombinesTranslateAndRotateTorque) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box" pos="0 0 1">
        <freejoint/>
        <geom type="box" size="0.2 0.2 0.2" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);
  mjv_defaultPerturb(&pert_);
  pert_.select = 1;
  pert_.localpos[0] = 0.2;
  pert_.localpos[1] = 0.0;
  pert_.localpos[2] = 0.0;

  pert_.active = mjPERT_TRANSLATE;
  pert_.active2 = mjPERT_ROTATE;
  mjv_initPerturb(model.get(), data.get(), &scn_, &pert_);

  pert_.refselpos[1] += 0.5;
  const mjtNum axis[3] = {0, 0, 1};
  mjtNum dquat[4];
  mju_axisAngle2Quat(dquat, axis, 0.2);
  mju_mulQuat(pert_.refquat, dquat, pert_.refquat);

  pert_.active = mjPERT_TRANSLATE;
  pert_.active2 = 0;
  mju_zero(data->xfrc_applied, 6 * model->nbody);
  mjv_applyPerturbForce(model.get(), data.get(), &pert_);
  mjtNum torque_translate[3];
  mju_copy3(torque_translate, data->xfrc_applied + 6 * pert_.select + 3);
  EXPECT_GT(mju_norm3(torque_translate), 1e-3);

  pert_.active = 0;
  pert_.active2 = mjPERT_ROTATE;
  mju_zero(data->xfrc_applied, 6 * model->nbody);
  mjv_applyPerturbForce(model.get(), data.get(), &pert_);
  mjtNum torque_rotate[3];
  mju_copy3(torque_rotate, data->xfrc_applied + 6 * pert_.select + 3);
  EXPECT_GT(mju_norm3(torque_rotate), 1e-3);

  pert_.active = mjPERT_TRANSLATE;
  pert_.active2 = mjPERT_ROTATE;
  mju_zero(data->xfrc_applied, 6 * model->nbody);
  mjv_applyPerturbForce(model.get(), data.get(), &pert_);
  const mjtNum* torque_both = data->xfrc_applied + 6 * pert_.select + 3;
  for (int j = 0; j < 3; ++j) {
    EXPECT_MJTNUM_EQ(torque_both[j], torque_translate[j] + torque_rotate[j])
        << "j=" << j;
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, SelectRespectsCalibratedFrustumWidth) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <camera name="cam" pos="0 0 1" zaxis="0 0 1"
              sensorsize="0.04 0.02" focal="0.01 0.01"/>
      <body name="target_body" pos="1.9 0 0">
        <geom name="target_geom" type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  cam_.type = mjCAMERA_FIXED;
  cam_.fixedcamid = 0;
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);
  ASSERT_GT(scn_.camera[0].frustum_width, 0.0f);

  mjtNum selpnt[3] = {0, 0, 0};
  int geomid = -1;
  int flexid = -1;
  int skinid = -1;
  int bodyid = mjv_select(model.get(), data.get(), &opt_,
                          /*aspectratio=*/1.0, /*relx=*/0.975, /*rely=*/0.5,
                          &scn_, selpnt, &geomid, &flexid, &skinid);
  EXPECT_EQ(bodyid, 1);
  EXPECT_EQ(geomid, 0);

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, MoveCameraTurnVClampedElevationPreservesHeadpos) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="sphere" size="0.1"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());

  mjvCamera cam;
  mjv_defaultCamera(&cam);
  cam.type = mjCAMERA_FREE;
  cam.azimuth = 0.0;
  cam.elevation = 85.0;
  cam.distance = 2.0;

  mjtNum headpos_before[3] = {0, 0, 0};
  mjtNum forward_before[3] = {0, 0, 0};
  mjv_cameraFrame(headpos_before, forward_before, nullptr, nullptr, nullptr,
                  &cam);

  mjv_moveCamera(model.get(), mjMOUSE_TURN_V, 0.0, -0.1, &cam);
  EXPECT_MJTNUM_EQ(cam.elevation, static_cast<mjtNum>(89.0));

  mjtNum headpos_after[3] = {0, 0, 0};
  mjtNum forward_after[3] = {0, 0, 0};
  mjv_cameraFrame(headpos_after, forward_after, nullptr, nullptr, nullptr,
                  &cam);
  for (int j = 0; j < 3; ++j) {
    EXPECT_NEAR(headpos_after[j], headpos_before[j], MjTol(1e-12, 1e-5));
  }
}

TEST_F(MjvSceneTest, CameraOrthographicGovernedByCameraNotModel) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <visual>
      <global orthographic="true" fovy="2"/>
    </visual>
    <worldbody>
      <geom type="sphere" size="0.1"/>
    </worldbody>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // 1) mjv_defaultFreeCamera initializes cam.orthographic from
  // model->vis.global.orthographic.
  mjvCamera cam_default;
  mjv_defaultFreeCamera(model.get(), &cam_default);
  EXPECT_EQ(cam_default.orthographic, 1);

  const float znear = model->vis.map.znear * model->stat.extent;
  const float expected_persp_half_height =
      znear * mju_tan(model->vis.global.fovy * mjPI / 360.0);

  InitSceneObjects(model.get());

  // Helper lambda to test frustum, gl_camera, and scene camera
  auto verify_camera = [&](const mjvCamera& cam, bool expect_ortho) {
    float zver[2] = {0, 0};
    mjv_cameraFrustum(zver, nullptr, nullptr, model.get(), &cam);
    if (expect_ortho) {
      const float expected_ortho_half_height =
          cam.distance * mju_tan(model->vis.global.fovy * mjPI / 360.0);
      EXPECT_FLOAT_EQ(zver[0], expected_ortho_half_height);
    } else {
      EXPECT_NEAR(zver[0], expected_persp_half_height, 1e-6);
    }

    mjvGLCamera gl_cam = mjv_camera2GLCamera(model.get(), data.get(), &cam);
    EXPECT_EQ(gl_cam.orthographic, expect_ortho ? 1 : 0);

    mjvCamera cam_copy = cam;
    mjv_updateCamera(model.get(), data.get(), &cam_copy, &scn_);
    EXPECT_EQ(scn_.camera[0].orthographic, expect_ortho ? 1 : 0);
  };

  // Case A: model->vis.global.orthographic = 0, cam.orthographic = 1 (behaves
  // orthographic)
  model->vis.global.orthographic = 0;
  mjvCamera cam_ortho = cam_default;
  cam_ortho.orthographic = 1;
  cam_ortho.azimuth = 0.0;
  cam_ortho.elevation = 0.0;
  cam_ortho.distance = 2.0;
  verify_camera(cam_ortho, /*expect_ortho=*/true);

  // Case B: model->vis.global.orthographic = 1, cam.orthographic = 0 (behaves
  // perspective)
  model->vis.global.orthographic = 1;
  mjvCamera cam_persp = cam_default;
  cam_persp.orthographic = 0;
  cam_persp.azimuth = 0.0;
  cam_persp.elevation = 0.0;
  cam_persp.distance = 2.0;
  verify_camera(cam_persp, /*expect_ortho=*/false);

  // Verify mjv_moveCamera: cam.orthographic controls moveCamera, independent of
  // model
  mjvCamera cam_ortho_m0 = cam_ortho;
  model->vis.global.orthographic = 0;
  mjv_moveCamera(model.get(), mjMOUSE_MOVE_H, 0.1, 0.0, &cam_ortho_m0);

  mjvCamera cam_ortho_m1 = cam_ortho;
  model->vis.global.orthographic = 1;
  mjv_moveCamera(model.get(), mjMOUSE_MOVE_H, 0.1, 0.0, &cam_ortho_m1);

  // Both orthographic moves must produce identical results regardless of model
  // flag
  for (int j = 0; j < 3; ++j) {
    EXPECT_NEAR(cam_ortho_m0.lookat[j], cam_ortho_m1.lookat[j],
                MjTol(1e-12, 1e-5));
  }

  mjvCamera cam_persp_m0 = cam_persp;
  model->vis.global.orthographic = 0;
  mjv_moveCamera(model.get(), mjMOUSE_MOVE_H, 0.1, 0.0, &cam_persp_m0);

  mjvCamera cam_persp_m1 = cam_persp;
  model->vis.global.orthographic = 1;
  mjv_moveCamera(model.get(), mjMOUSE_MOVE_H, 0.1, 0.0, &cam_persp_m1);

  // Both perspective moves must produce identical results regardless of model
  // flag
  for (int j = 0; j < 3; ++j) {
    EXPECT_NEAR(cam_persp_m0.lookat[j], cam_persp_m1.lookat[j],
                MjTol(1e-12, 1e-5));
  }

  // Orthographic and perspective free cameras match in view height at lookat,
  // so planar moves by the same screen fraction match too.
  for (int j = 0; j < 3; ++j) {
    EXPECT_NEAR(cam_ortho_m0.lookat[j], cam_persp_m0.lookat[j],
                MjTol(1e-6, 1e-4));
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, MjvSelectRespectsFlexAndSkinGroups) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="b0" pos="0 0 0"/>
    </worldbody>
    <deformable>
      <flex name="f0" dim="2" group="3" body="b0 b0 b0"
            vertex="-1 -1 0  1 -1 0  0 1 0" element="0 1 2"/>
      <skin name="s0" group="3" vertex="-1 -1 0.5  1 -1 0.5  0 1 0.5" face="0 1 2">
        <bone body="b0" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/>
      </skin>
    </deformable>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  ASSERT_EQ(opt_.flexgroup[3], 0);
  ASSERT_EQ(opt_.skingroup[3], 0);

  cam_.type = mjCAMERA_FREE;
  cam_.lookat[0] = 0.0;
  cam_.lookat[1] = 0.0;
  cam_.lookat[2] = 0.0;
  cam_.distance = 2.0;
  cam_.azimuth = 90.0;
  cam_.elevation = -90.0;

  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  mjtNum selpnt[3] = {0, 0, 0};
  int geomid = -1, flexid = -1, skinid = -1;
  int selbody = mjv_select(model.get(), data.get(), &opt_, 1.0, 0.5, 0.5, &scn_,
                           selpnt, &geomid, &flexid, &skinid);
  EXPECT_EQ(selbody, -1);
  EXPECT_EQ(flexid, -1);
  EXPECT_EQ(skinid, -1);

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, DefaultInitializersClearAllStructBytes) {
  mjvOption vopt_zero, vopt_ones, vopt_uninit;
  std::memset(&vopt_zero, 0x00, sizeof(vopt_zero));
  std::memset(&vopt_ones, 0xFF, sizeof(vopt_ones));
  mjv_defaultOption(&vopt_zero);
  mjv_defaultOption(&vopt_ones);
  mjv_defaultOption(&vopt_uninit);
  EXPECT_EQ(std::memcmp(&vopt_zero, &vopt_ones, sizeof(mjvOption)), 0);
  EXPECT_EQ(std::memcmp(&vopt_zero, &vopt_uninit, sizeof(mjvOption)), 0);

  mjVisual vis_zero, vis_ones, vis_uninit;
  std::memset(&vis_zero, 0x00, sizeof(vis_zero));
  std::memset(&vis_ones, 0xFF, sizeof(vis_ones));
  mj_defaultVisual(&vis_zero);
  mj_defaultVisual(&vis_ones);
  mj_defaultVisual(&vis_uninit);
  EXPECT_EQ(std::memcmp(&vis_zero, &vis_ones, sizeof(mjVisual)), 0);
  EXPECT_EQ(std::memcmp(&vis_zero, &vis_uninit, sizeof(mjVisual)), 0);

  MjModelPtr model = LoadModelFromString("<mujoco/>");
  ASSERT_THAT(model.get(), NotNull());
  mjStatistic stat_copy;
  std::memcpy(&stat_copy, &model->stat, sizeof(mjStatistic));
  EXPECT_EQ(std::memcmp(&model->stat, &stat_copy, sizeof(mjStatistic)), 0);
}

TEST_F(MjvSceneTest, OptionOffsetShiftsGeomsLightsFlexAndSkin) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <light name="spot" type="spot" pos="0.5 -1 2" dir="0 0 -1"/>
      <geom name="floor" type="plane" size="2 2 0.1"/>
      <body name="box_body" pos="0.2 0.3 0.4">
        <freejoint/>
        <geom name="box" type="box" size="0.1 0.1 0.1"/>
      </body>
      <body name="deform_body" pos="0.1 -0.2 0.5"/>
    </worldbody>
    <deformable>
      <flex name="f0" dim="2" radius="0.01" body="deform_body deform_body deform_body"
            vertex="0 0 0  1 0 0  0 1 0" element="0 1 2"/>
      <skin name="s0" vertex="0 0 0.5  1 0 0.5  0 1 0.5" face="0 1 2">
        <bone body="deform_body" bindpos="0 0 0" bindquat="1 0 0 0"
              vertid="0 1 2" vertweight="1 1 1"/>
      </skin>
    </deformable>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  opt_.flags[mjVIS_FLEXVERT] = 1;
  opt_.flags[mjVIS_FLEXEDGE] = 1;
  opt_.flags[mjVIS_FLEXFACE] = 1;
  opt_.flags[mjVIS_FLEXSKIN] = 0;
  opt_.flags[mjVIS_SKIN] = 1;
  opt_.frame = mjFRAME_BODY;

  // Baseline update with zero offset.
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);
  ASSERT_GT(scn_.ngeom, 0);
  ASSERT_GE(scn_.nlight, 2);
  ASSERT_GT(scn_.flexfaceused[0], 0);
  ASSERT_GT(scn_.skinvertnum[0], 0);

  const int base_ngeom = scn_.ngeom;
  const int base_nlight = scn_.nlight;
  const int base_nflexface = scn_.flexfaceused[0];
  std::vector<mjvGeom> base_geoms(scn_.geoms, scn_.geoms + base_ngeom);
  std::vector<mjvLight> base_lights(scn_.lights, scn_.lights + base_nlight);
  const mjvGLCamera base_cam = scn_.camera[0];
  std::vector<float> base_flexvert(scn_.flexvert,
                                   scn_.flexvert + 3 * model->nflexvert);
  std::vector<float> base_flexface(scn_.flexface,
                                   scn_.flexface + 9 * base_nflexface);
  std::vector<float> base_flexnormal(scn_.flexnormal,
                                     scn_.flexnormal + 9 * base_nflexface);
  std::vector<float> base_skinvert(scn_.skinvert,
                                   scn_.skinvert + 3 * scn_.skinvertnum[0]);
  std::vector<float> base_skinnormal(scn_.skinnormal,
                                     scn_.skinnormal + 3 * scn_.skinvertnum[0]);

  // Update with a non-zero offset.
  const float offset1[3] = {1.5f, -2.5f, 3.0f};
  std::memcpy(opt_.offset, offset1, sizeof(offset1));
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  ASSERT_EQ(scn_.ngeom, base_ngeom);
  for (int i = 0; i < base_ngeom; ++i) {
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(scn_.geoms[i].pos[k], base_geoms[i].pos[k] + offset1[k],
                  1e-5f)
          << "geom=" << i << " k=" << k;
    }
    for (int k = 0; k < 9; ++k) {
      EXPECT_FLOAT_EQ(scn_.geoms[i].mat[k], base_geoms[i].mat[k]);
    }
  }

  // Camera stays in scene space; headlight stays with camera; model light
  // shifts by offset.
  for (int k = 0; k < 3; ++k) {
    EXPECT_FLOAT_EQ(scn_.camera[0].pos[k], base_cam.pos[k]);
  }
  ASSERT_EQ(scn_.nlight, base_nlight);
  for (int i = 0; i < base_nlight; ++i) {
    for (int k = 0; k < 3; ++k) {
      const float shift = base_lights[i].headlight ? 0.0f : offset1[k];
      EXPECT_NEAR(scn_.lights[i].pos[k], base_lights[i].pos[k] + shift, 1e-5f)
          << "light=" << i << " k=" << k;
      EXPECT_FLOAT_EQ(scn_.lights[i].dir[k], base_lights[i].dir[k]);
    }
  }

  for (int v = 0; v < model->nflexvert; ++v) {
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(scn_.flexvert[3 * v + k],
                  base_flexvert[3 * v + k] + offset1[k], 1e-5f);
    }
  }
  ASSERT_EQ(scn_.flexfaceused[0], base_nflexface);
  for (int v = 0; v < 3 * base_nflexface; ++v) {
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(scn_.flexface[3 * v + k],
                  base_flexface[3 * v + k] + offset1[k], 1e-5f);
      EXPECT_FLOAT_EQ(scn_.flexnormal[3 * v + k], base_flexnormal[3 * v + k]);
    }
  }
  for (int v = 0; v < scn_.skinvertnum[0]; ++v) {
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(scn_.skinvert[3 * v + k],
                  base_skinvert[3 * v + k] + offset1[k], 1e-5f);
      EXPECT_FLOAT_EQ(scn_.skinnormal[3 * v + k], base_skinnormal[3 * v + k]);
    }
  }

  // Appending a second simulation with mjv_addGeoms (without mjCAT_DECOR)
  // shifts only the newly added geoms.
  const float offset2[3] = {-4.0f, 5.0f, 0.5f};
  std::memcpy(opt_.offset, offset2, sizeof(offset2));
  mjv_addGeoms(model.get(), data.get(), &opt_, &pert_, mjCAT_DYNAMIC, &scn_);
  ASSERT_GT(scn_.ngeom, base_ngeom);

  // Earlier geoms keep offset1.
  for (int i = 0; i < base_ngeom; ++i) {
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(scn_.geoms[i].pos[k], base_geoms[i].pos[k] + offset1[k],
                  1e-5f);
    }
  }

  // Newly added box geom has offset2.
  const int box_id = mj_name2id(model.get(), mjOBJ_GEOM, "box");
  ASSERT_GE(box_id, 0);
  const mjvGeom* second_box = nullptr;
  for (int i = base_ngeom; i < scn_.ngeom; ++i) {
    if (scn_.geoms[i].objtype == mjOBJ_GEOM && scn_.geoms[i].objid == box_id) {
      second_box = &scn_.geoms[i];
      break;
    }
  }
  ASSERT_THAT(second_box, NotNull());
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(
        second_box->pos[k],
        static_cast<float>(data->geom_xpos[3 * box_id + k]) + offset2[k],
        1e-5f);
  }

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CatenaryHorizontalSpacingIsUniform) {
  const mjtNum x0[3] = {0, 0, 1};
  const mjtNum x1[3] = {1, 0, 1};
  const mjtNum grav[3] = {0, 0, -9.81};
  constexpr int kN = 5;
  mjtNum pts[3 * kN] = {};
  ASSERT_EQ(mjv_catenary(x0, x1, grav, 2.0, pts, kN), kN);
  for (int i = 0; i < kN; ++i) {
    EXPECT_MJTNUM_EQ(pts[3 * i], static_cast<mjtNum>(i) / (kN - 1));
  }
}

TEST_F(MjvSceneTest, CameraFrameNullForwardComputesHeadpos) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="1 2 3">
        <geom size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  mjvCamera cam;
  mjv_defaultCamera(&cam);
  cam.type = mjCAMERA_FREE;
  cam.lookat[0] = 0.5;
  cam.lookat[1] = -1.0;
  cam.lookat[2] = 2.0;
  cam.distance = 4.0;
  cam.azimuth = 30.0;
  cam.elevation = -20.0;

  mjtNum expected[3], forward[3], actual[3];
  mjv_cameraFrame(expected, forward, nullptr, nullptr, nullptr, &cam);
  mjv_cameraFrame(actual, nullptr, nullptr, nullptr, nullptr, &cam);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(actual[i], expected[i]);
  }

  cam.type = mjCAMERA_TRACKING;
  cam.trackbodyid = 1;
  mjv_cameraFrame(expected, forward, nullptr, nullptr, data.get(), &cam);
  mjv_cameraFrame(actual, nullptr, nullptr, nullptr, data.get(), &cam);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(actual[i], expected[i]);
  }
}

TEST_F(MjvSceneTest, MovePerturbZoomLeavesPerturbUnchanged) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <freejoint/>
        <geom size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  mjvScene scn;
  mjv_defaultScene(&scn);
  mjv_defaultPerturb(&pert_);
  pert_.select = 1;

  mjv_movePerturb(model.get(), data.get(), mjMOUSE_ZOOM, 0.25, -0.35, &scn,
                  &pert_);
  for (int i = 0; i < 3; ++i) {
    EXPECT_MJTNUM_EQ(pert_.refpos[i], static_cast<mjtNum>(0.0));
  }
  EXPECT_MJTNUM_EQ(pert_.refquat[0], static_cast<mjtNum>(1.0));
  for (int i = 1; i < 4; ++i) {
    EXPECT_MJTNUM_EQ(pert_.refquat[i], static_cast<mjtNum>(0.0));
  }
}

TEST_F(MjvSceneTest, SelectSkipsUnbonedCloserSkin) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="b0" pos="0 0 0"/>
      <body name="b1" pos="0 0 0"/>
    </worldbody>
    <deformable>
      <skin name="s0" vertex="-1 -1 0.5  1 -1 0.5  0 1 0.5" face="0 1 2">
        <bone body="b0" bindpos="0 0 0" bindquat="1 0 0 0"
              vertid="0 1 2" vertweight="1 1 1"/>
      </skin>
      <skin name="s1" vertex="-1 -1 0  1 -1 0  0 1 0" face="0 1 2">
        <bone body="b1" bindpos="0 0 0" bindquat="1 0 0 0"
              vertid="0 1 2" vertweight="1 1 1"/>
      </skin>
    </deformable>
  </mujoco>
  )";
  char error[1024] = "";
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  cam_.type = mjCAMERA_FREE;
  cam_.lookat[0] = 0.0;
  cam_.lookat[1] = 0.0;
  cam_.lookat[2] = 0.0;
  cam_.distance = 2.0;
  cam_.azimuth = 90.0;
  cam_.elevation = -90.0;
  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);

  // drop bone bindings on closer skin so only the farther skin binds a body
  model->skin_bonenum[0] = 0;

  mjtNum selpnt[3] = {0, 0, 0};
  int geomid = -1, flexid = -1, skinid = -1;
  int selbody = mjv_select(model.get(), data.get(), &opt_, 1.0, 0.5, 0.5, &scn_,
                           selpnt, &geomid, &flexid, &skinid);
  EXPECT_EQ(skinid, 1);
  EXPECT_EQ(selbody, mj_name2id(model.get(), mjOBJ_BODY, "b1"));

  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CapstanVisualAfterFwdPosition) {
  MjModelPtr m = LoadModelFromString(R"(<mujoco><option integrator="discrete"/>
  <worldbody><flexcomp name="f" type="grid" dim="2" count="2 2 1"
  spacing=".1 .1 1" radius=".01" mass=".05" pos="0 0 2"/><site name="a"
  pos="-1 0 0"/><site name="b" pos="0 0 1"/><body pos="1 0 0"><joint
  type="slide"/><geom size=".1"/><site name="c"/></body></worldbody><tendon>
  <spatial stiffness="10" springlength="0 1"><site site="a"/><site site="b"
  capstan=".5"/><site site="c"/></spatial></tendon></mujoco>)");
  MjDataPtr d = MakeData(m);
  InitSceneObjects(m.get());
  auto vis = [&] {
    mjv_updateScene(m.get(), d.get(), &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
  };
  mj_kinematics(m.get(), d.get());
  mj_comPos(m.get(), d.get());
  mj_flex(m.get(), d.get());
  mj_tendon(m.get(), d.get());
  vis();
  mj_resetData(m.get(), d.get());
  mj_fwdPosition(m.get(), d.get());
  vis();
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ten_tref[0], 0);
  mj_fwdPosition(m.get(), d.get());
  vis();
  m->opt.enableflags |= mjENBL_IPC;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->ten_tref[0], 0);
  vis();
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, CapstanTendonTensionColor) {
  constexpr char kXml[] = R"(<mujoco><worldbody><site name="a" pos="-1 0 0"/>
  <site name="b" pos="0 0 1"/><body pos="1 0 0"><joint type="slide"
  axis="1 0 0"/><geom size=".1"/><site name="c"/></body></worldbody><tendon>
  <spatial stiffness="100" springlength="0 2"><site site="a"/><site site="b"
  capstan=".5"/><site site="c"/></spatial></tendon></mujoco>)";
  char err[256];
  MjModelPtr m = LoadModelFromString(kXml, err, sizeof(err));
  ASSERT_THAT(m.get(), NotNull()) << err;
  MjDataPtr d = MakeData(m);
  d->qvel[0] = 1;
  mj_forward(m.get(), d.get());
  InitSceneObjects(m.get());
  mjv_defaultOption(&opt_);
  mjv_updateScene(m.get(), d.get(), &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
  auto check = [](const float* g, const float* tgt) {
    float a = (g[0] - 0.5f) / (tgt[0] - 0.5f);
    EXPECT_TRUE(a > 0.1f && a <= 1.0f) << a;
    for (int k = 0; k < 3; ++k)
      EXPECT_NEAR(g[k], (1 - a) * 0.5f + a * tgt[k], 1e-5f);
  };
  const float *lo = nullptr, *hi = nullptr;
  for (int i = 0; i < scn_.ngeom; ++i)
    if (scn_.geoms[i].objtype == mjOBJ_TENDON)
      (lo ? hi : lo) = scn_.geoms[i].rgba;
  ASSERT_TRUE(lo && hi);
  check(lo, m->vis.rgba.actuatornegative);
  check(hi, m->vis.rgba.actuatorpositive);
  m->tendon_rgba[0] = 0.2f;
  mjv_updateScene(m.get(), d.get(), &opt_, &pert_, &cam_, mjCAT_ALL, &scn_);
  int ntendon_geom = 0;
  for (int i = 0; i < scn_.ngeom; ++i) {
    if (scn_.geoms[i].objtype == mjOBJ_TENDON) {
      ++ntendon_geom;
      for (int k = 0; k < 3; ++k) {
        EXPECT_FLOAT_EQ(scn_.geoms[i].rgba[k], m->tendon_rgba[k]);
      }
    }
  }
  EXPECT_EQ(ntendon_geom, 2);
  FreeSceneObjects();
}

TEST_F(MjvSceneTest, FlexDim0VisualizationAndRay) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="pts" type="grid" dim="0" count="2 2 2"
                spacing="0.05 0.05 0.05" radius="0.015" pos="0 0 0.5"
                rgba="0.1 0.6 0.9 1"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_fwdPosition(model.get(), data.get());

  InitSceneObjects(model.get());
  mjv_defaultOption(&opt_);
  EXPECT_EQ(scn_.nflex, 1);
  EXPECT_EQ(scn_.flexvertnum[0], 8);
  EXPECT_EQ(scn_.flexedgenum[0], 0);
  EXPECT_EQ(scn_.flexfacenum[0], 0);
  EXPECT_EQ(scn_.flexedge, nullptr);

  mjv_updateScene(model.get(), data.get(), &opt_, &pert_, &cam_, mjCAT_ALL,
                  &scn_);
  EXPECT_EQ(scn_.status, 0);
  EXPECT_EQ(scn_.flexfaceused[0], 0);

  // Verify mjGEOM_FLEX scene geom has radius and rgba set.
  const mjvGeom* flex_geom = nullptr;
  for (int i = 0; i < scn_.ngeom; ++i) {
    if (scn_.geoms[i].type == mjGEOM_FLEX && scn_.geoms[i].objid == 0) {
      flex_geom = &scn_.geoms[i];
      break;
    }
  }
  ASSERT_THAT(flex_geom, NotNull());
  EXPECT_FLOAT_EQ(flex_geom->size[0], 0.015f);
  EXPECT_FLOAT_EQ(flex_geom->rgba[0], 0.1f);
  EXPECT_FLOAT_EQ(flex_geom->rgba[1], 0.6f);
  EXPECT_FLOAT_EQ(flex_geom->rgba[2], 0.9f);
  EXPECT_FLOAT_EQ(flex_geom->rgba[3], 1.0f);

  // Verify raycast hits vertex 0 sphere with mjVIS_FLEXSKIN enabled.
  mjtNum pnt[3] = {data->flexvert_xpos[0], data->flexvert_xpos[1],
                   data->flexvert_xpos[2] + static_cast<mjtNum>(0.2)};
  mjtNum vec[3] = {0, 0, -1};
  int vertid = -1;
  mjtNum normal[3];
  mjtNum dist = mj_rayFlex(model.get(), data.get(), 0, /*flg_vert=*/0,
                           /*flg_edge=*/0, /*flg_face=*/0, /*flg_skin=*/1,
                           /*flexid=*/0, pnt, vec, &vertid, normal);
  EXPECT_GT(dist, 0);
  EXPECT_GE(vertid, 0);
  EXPECT_NEAR(normal[2], 1.0, MjTol(1e-5, 1e-4));

  FreeSceneObjects();
}
}  // namespace
}  // namespace mujoco
