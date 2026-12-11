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

// Tests for sdf collisions.

#include "src/engine/engine_collision_sdf.h"

#include <cmath>

#include <gmock/gmock.h>
#include <gtest/gtest-spi.h>
#include <gtest/gtest.h>
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::NotNull;
using SdfTest = MujocoTest;

static constexpr int kpoints = 6;
static constexpr int kgeoms = 5;
static constexpr char kSdfModel[] = R"(
<mujoco>
  <worldbody>
    <geom type="plane" size="5 5 .1" pos="0 0 -1"/>
    <body pos="-.1 .2 2" euler="0 0 45">
      <geom type="sphere" size="1"/>
      <geom type="capsule" size=".1" fromto="-2 -2 1 2 2 1"/>
      <geom type="cylinder" size="1" fromto="0 0 0 2 0 0"/>
      <geom type="box" size="1 1 1"/>
    </body>
  </worldbody>
</mujoco>
)";

TEST_F(SdfTest, SdfPrimitive) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kSdfModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  ASSERT_THAT(model->ngeom, kgeoms);

  mjSDF sdf;
  const mjpPlugin* null_plugin = NULL;
  mjtNum gradient[3],
      dist[kgeoms][kpoints] = {
          {0, 0, 0, 0, 1, 1},  // plane
          {-1, 0, 0, mju_sqrt(2) - 1, mju_sqrt(2) - 1,
           mju_sqrt(3) - 1},  // sphere
          {(mjtNum)-.1, (mjtNum).9, (mjtNum).9, mju_sqrt(2) - (mjtNum).1,
           (mjtNum).9, mju_sqrt(2) - (mjtNum).1},           // capsule
          {-1, 0, 0, mju_sqrt(2) - 1, 0, mju_sqrt(2) - 1},  // cylinder
          {-mju_sqrt(3), 0, 0, 0, 0, 0},                    // box
      };
  mjtNum points[kpoints][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                               {1, 1, 0}, {0, 1, 1}, {1, 1, 1}};

  for (int i = 0; i < kgeoms; i++) {
    sdf.plugin = &null_plugin;
    sdf.id = &i;
    sdf.type = mjSDFTYPE_SINGLE;
    sdf.geomtype = (mjtGeom*)(model->geom_type + i);
    for (int j = 0; j < kpoints; j++) {
      EXPECT_NEAR(mjc_distance(model.get(), data.get(), &sdf, points[j]),
                  dist[i][j], MjTol(1e-9, 5e-7));
      mjc_gradient(model.get(), data.get(), &sdf, gradient, points[j]);
    }
  }
}

static constexpr char kFlexSdfModel[] = R"(
<mujoco>
  <extension>
    <plugin plugin="mujoco.sdf.torus">
      <instance name="torus">
        <config key="radius1" value="0.35"/>
        <config key="radius2" value="0.15"/>
      </instance>
    </plugin>
  </extension>

  <asset>
    <mesh name="torus">
      <plugin instance="torus"/>
    </mesh>
  </asset>

  <worldbody>
    <body pos="0 0 -0.3">
      <geom type="sdf" mesh="torus">
        <plugin instance="torus"/>
      </geom>
    </body>
    <body name="flex">
      <flexcomp name="test" type="grid" count="3 3 1" spacing=".2 .2 .2" dim="2">
        <elasticity young="1e4"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </body>
  </worldbody>
</mujoco>
)";

TEST_F(SdfTest, FlexSdfCollision) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kFlexSdfModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  // check there is at least one flex
  ASSERT_GT(model->nflex, 0);

  // simulate for a few steps to let flex fall onto torus
  for (int i = 0; i < 100; i++) {
    mj_step(model.get(), data.get());
  }

  // should have contacts between flex and SDF
  EXPECT_GT(data->ncon, 0) << "Expected flex-SDF contacts";

  // check that contacts involve the flex
  bool has_flex_contact = false;
  for (int i = 0; i < data->ncon; i++) {
    if (data->contact[i].flex[0] >= 0 || data->contact[i].flex[1] >= 0) {
      has_flex_contact = true;
      break;
    }
  }
  EXPECT_TRUE(has_flex_contact) << "Expected at least one flex contact";
}

TEST_F(SdfTest, OctreeAnalyticGradientMatchesFiniteDiff) {
  static constexpr char kCubeXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-1 -1 -1  1 -1 -1  -1 1 -1  1 1 -1
                                -1 -1  1  1 -1  1  -1 1  1  1 1  1"/>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="cube"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kCubeXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_GT(model->mesh_octnum[0], 0);

  const mjpPlugin* plugin = nullptr;
  int meshid = 0;
  mjtGeom geomtype = mjGEOM_SDF;
  mjSDF sdf{};
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.id = &meshid;
  sdf.plugin = &plugin;
  sdf.geomtype = &geomtype;

  const mjtNum points[][3] = {
      {0.8, 0.4, -0.2},
      {0.2, -0.3, 0.5},
      {-0.4, 0.2, -0.6},
      {0.1, 0.1, 0.1},
  };
  const mjtNum eps = MjTol(1e-6, 1e-3);

  for (const auto& point : points) {
    mjtNum grad_analytic[3];
    mjc_gradient(model.get(), nullptr, &sdf, grad_analytic, point);

    mjtNum grad_fd[3];
    for (int k = 0; k < 3; ++k) {
      mjtNum p_plus[3] = {point[0], point[1], point[2]};
      mjtNum p_minus[3] = {point[0], point[1], point[2]};
      p_plus[k] += eps;
      p_minus[k] -= eps;
      mjtNum d_plus = mjc_distance(model.get(), nullptr, &sdf, p_plus);
      mjtNum d_minus = mjc_distance(model.get(), nullptr, &sdf, p_minus);
      grad_fd[k] = (d_plus - d_minus) / (2.0 * eps);
    }

    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(grad_analytic[k], grad_fd[k], MjTol(1e-3, 0.05));
    }
  }
}

TEST_F(SdfTest, PenetrationContactPositionIsMidpoint) {
  static constexpr char kPenetrationXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5 0.5 -0.5  0.5 0.5 -0.5
                                -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5 0.5  0.5  0.5 0.5  0.5"/>
      <mesh name="small_cube" vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  -0.1 0.1 -0.1  0.1 0.1 -0.1
                                      -0.1 -0.1  0.1  0.1 -0.1  0.1  -0.1 0.1  0.1  0.1 0.1  0.1"/>
    </asset>
    <worldbody>
      <body pos="0 0 0.55">
        <geom name="geom1" type="mesh" mesh="small_cube"/>
      </body>
      <body pos="0 0 0">
        <geom name="geom2" type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kPenetrationXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  mjPreContact con[mjMAXCONPAIR];
  int ncon = mjCOLLISIONFUNC[mjGEOM_MESH][mjGEOM_SDF](model.get(), data.get(),
                                                      con, 0, 1, 0.0);
  ASSERT_GT(ncon, 0);

  // Mesh bottom face is at z = 0.45, SDF top face is at z = 0.50
  // Penetration distance = -0.05m
  // Midpoint is at z = (0.45 + 0.50) / 2 = 0.475m
  for (int i = 0; i < ncon; ++i) {
    EXPECT_NEAR(con[i].dist, -0.05, MjTol(2e-3, 5e-3));
    EXPECT_NEAR(con[i].pos[2], 0.475, MjTol(2e-3, 5e-3));
    EXPECT_NEAR(con[i].normal[2], -1.0, MjTol(1e-3, 5e-3));
  }
}

TEST_F(SdfTest, ParallelSlabsRecoverDepthMidpointAndNormal) {
  // Exact slabs isolate reconstruction from octree interpolation and edges.
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = "mujoco.test.sdf_slab";
  plugin.capabilityflags = mjPLUGIN_SDF;
  plugin.nstate = +[](const mjModel*, int) { return 0; };
  plugin.init = +[](const mjModel*, mjData*, int) { return 0; };
  plugin.reset = +[](const mjModel*, mjtNum*, void*, int) {};
  plugin.compute = +[](const mjModel*, mjData*, int, int) {};
  plugin.sdf_distance = +[](const mjtNum p[3], const mjData*, int) -> mjtNum {
    return mju_abs(p[2]) - .5;
  };
  plugin.sdf_gradient = +[](mjtNum g[3], const mjtNum p[3], const mjData*, int) {
    g[0] = g[1] = 0;
    g[2] = p[2] > 0 ? 1 : -1;
  };
  ASSERT_GE(mjp_registerPlugin(&plugin), 0);

  static constexpr char kXml[] = R"(
  <mujoco>
    <extension><plugin plugin="mujoco.test.sdf_slab"/></extension>
    <asset>
      <mesh name="cube" vertex="-.5 -.5 -.5  .5 -.5 -.5  -.5 .5 -.5  .5 .5 -.5
                               -.5 -.5  .5  .5 -.5  .5  -.5 .5  .5  .5 .5  .5"/>
    </asset>
    <worldbody>
      <body pos="0 0 .8">
        <geom type="sdf" mesh="cube"><plugin plugin="mujoco.test.sdf_slab"/></geom>
      </body>
      <body>
        <geom type="sdf" mesh="cube"><plugin plugin="mujoco.test.sdf_slab"/></geom>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  // The optimizer can favor either surface: max(A, B) underestimates the
  // overlap, and x is not a surface point from which to offset a midpoint.
  // All candidates must recover the full depth and the facing-plane midpoint.
  for (mjtNum depth : {-.02, .02, .2, .4}) {
    SCOPED_TRACE(depth);
    model->body_pos[5] = 1 - depth;
    mj_forward(model.get(), data.get());
    for (int swap : {0, 1}) {
      SCOPED_TRACE(swap);
      mjPreContact con[mjMAXCONPAIR];
      int ncon = mjCOLLISIONFUNC[mjGEOM_SDF][mjGEOM_SDF](
          model.get(), data.get(), con, swap, 1-swap, 0);
      if (depth < 0) {
        EXPECT_EQ(ncon, 0);
        continue;
      }
      ASSERT_GT(ncon, 0);
      for (int i = 0; i < ncon; ++i) {
        SCOPED_TRACE(i);
        EXPECT_NEAR(con[i].dist, -depth, MjTol(1e-9, 2e-6));
        EXPECT_NEAR(con[i].pos[2], (1-depth)/2, MjTol(1e-9, 2e-6));
        EXPECT_NEAR(con[i].normal[0], 0, MjTol(1e-9, 2e-6));
        EXPECT_NEAR(con[i].normal[1], 0, MjTol(1e-9, 2e-6));
        EXPECT_NEAR(con[i].normal[2], swap ? 1 : -1, MjTol(1e-9, 2e-6));
      }
    }
  }
}

TEST_F(SdfTest, NestedToriKeepPenetratingContact) {
  // Tori with the same centerline have identical gradients even when one
  // tube lies entirely inside the other.
  static constexpr char kXml[] = R"(
  <mujoco>
    <extension>
      <plugin plugin="mujoco.sdf.torus">
        <instance name="outer"><config key="radius2" value=".020"/></instance>
        <instance name="inner"><config key="radius2" value=".009"/></instance>
      </plugin>
    </extension>
    <asset>
      <mesh name="outer"><plugin instance="outer"/></mesh>
      <mesh name="inner"><plugin instance="inner"/></mesh>
    </asset>
    <worldbody>
      <geom name="outer" type="sdf" mesh="outer"><plugin instance="outer"/></geom>
      <body>
        <freejoint/>
        <geom name="inner" type="sdf" mesh="inner"><plugin instance="inner"/></geom>
      </body>
    </worldbody>
    <sensor><distance geom1="outer" geom2="inner" cutoff=".1"/></sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  // A 1 micron offset makes the gradients differ slightly. Both poses should
  // retain at least 8 mm of the 9 mm depth available in the inner tube.
  for (mjtNum offset : {0.0, 1e-6}) {
    SCOPED_TRACE(offset);
    data->qpos[0] = offset;
    mj_forward(model.get(), data.get());
    EXPECT_GT(data->ncon, 0);
    EXPECT_LE(data->sensordata[0], -.008);
    EXPECT_TRUE(std::isfinite(data->sensordata[0]));
  }
}

TEST_F(SdfTest, SdfCollisionExcessContactsNoCrash) {
  static constexpr char kSdfSdfXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5 0.5 -0.5  0.5 0.5 -0.5
                                -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5 0.5  0.5  0.5 0.5  0.5"/>
    </asset>
    <worldbody>
      <body pos="0 0 0.8">
        <geom name="geom1" type="sdf" mesh="cube"/>
      </body>
      <body pos="0 0 0">
        <geom name="geom2" type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kSdfSdfXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  // More starting points than contact slots must stop before writing past the
  // buffer.
  model->opt.sdf_initpoints = 2 * mjMAXCONPAIR;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  mjPreContact con[mjMAXCONPAIR];
  int ncon = mjCOLLISIONFUNC[mjGEOM_SDF][mjGEOM_SDF](model.get(), data.get(),
                                                     con, 0, 1, 0.0);
  EXPECT_EQ(ncon, mjMAXCONPAIR);
}

TEST_F(SdfTest, MeshSdfSmallInitPointsDoesNotOverflowArena) {
  static constexpr char kMeshSdfXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5 0.5 -0.5  0.5 0.5 -0.5
                                -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5 0.5  0.5  0.5 0.5  0.5"/>
      <mesh name="small_cube" vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1  -0.1 0.1 -0.1  0.1 0.1 -0.1
                                      -0.1 -0.1  0.1  0.1 -0.1  0.1  -0.1 0.1  0.1  0.1 0.1  0.1"/>
    </asset>
    <worldbody>
      <body pos="0 0 0.4">
        <freejoint/>
        <geom name="geom1" type="mesh" mesh="small_cube"/>
      </body>
      <body pos="0 0 0">
        <geom name="geom2" type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kMeshSdfXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.sdf_initpoints = 1;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  // Multi-face mesh-SDF collision produces > sdf_initpoints contacts safely
  // within mjMAXCONPAIR without overflowing conbuffer on d->arena.
  EXPECT_GT(data->ncon, 1);
  EXPECT_LE(data->ncon, mjMAXCONPAIR);
}

TEST_F(SdfTest, PlaneSdfSmallInitPointsDoesNotOverflowArena) {
  static constexpr char kPlaneSdfXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5 0.5 -0.5  0.5 0.5 -0.5
                                -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5 0.5  0.5  0.5 0.5  0.5"/>
    </asset>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.1"/>
      <body pos="0 0 0.45">
        <freejoint/>
        <geom name="box_sdf" type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kPlaneSdfXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.sdf_initpoints = 1;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  // mjc_PlaneConvex emits 4 face-corner contacts even when sdf_initpoints == 1.
  EXPECT_EQ(data->ncon, 4);
}

TEST_F(SdfTest, PrimitiveGradientAndDistanceSingularities) {
  static constexpr char kPrimitivesXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="sphere" type="sphere" size="1"/>
      <geom name="capsule" type="capsule" size="0.2 1"/>
      <geom name="box" type="box" size="1 2 3"/>
      <geom name="ellipsoid" type="ellipsoid" size="1 2 3"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kPrimitivesXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  mjSDF sdf{};
  const mjpPlugin* null_plugin = nullptr;
  sdf.plugin = &null_plugin;
  sdf.type = mjSDFTYPE_SINGLE;

  mjtNum gradient[3];
  const mjtNum origin[3] = {0, 0, 0};

  // Sphere origin: gradient is zero.
  int sphere_id = 0;
  mjtGeom sphere_type = mjGEOM_SPHERE;
  sdf.id = &sphere_id;
  sdf.geomtype = &sphere_type;
  gradient[0] = gradient[1] = gradient[2] = 9.0;
  mjc_gradient(model.get(), data.get(), &sdf, gradient, origin);
  EXPECT_MJTNUM_EQ(gradient[0], 0.0);
  EXPECT_MJTNUM_EQ(gradient[1], 0.0);
  EXPECT_MJTNUM_EQ(gradient[2], 0.0);

  // Capsule axis: gradient is zero.
  int capsule_id = 1;
  mjtGeom capsule_type = mjGEOM_CAPSULE;
  sdf.id = &capsule_id;
  sdf.geomtype = &capsule_type;
  const mjtNum axis_point[3] = {0, 0, 0.5};
  gradient[0] = gradient[1] = gradient[2] = 9.0;
  mjc_gradient(model.get(), data.get(), &sdf, gradient, axis_point);
  EXPECT_MJTNUM_EQ(gradient[0], 0.0);
  EXPECT_MJTNUM_EQ(gradient[1], 0.0);
  EXPECT_MJTNUM_EQ(gradient[2], 0.0);

  // Ellipsoid origin: distance is -min(size) and gradient is zero.
  int ellipsoid_id = 3;
  mjtGeom ellipsoid_type = mjGEOM_ELLIPSOID;
  sdf.id = &ellipsoid_id;
  sdf.geomtype = &ellipsoid_type;
  EXPECT_MJTNUM_EQ(mjc_distance(model.get(), data.get(), &sdf, origin), -1.0);
  gradient[0] = gradient[1] = gradient[2] = 9.0;
  mjc_gradient(model.get(), data.get(), &sdf, gradient, origin);
  EXPECT_MJTNUM_EQ(gradient[0], 0.0);
  EXPECT_MJTNUM_EQ(gradient[1], 0.0);
  EXPECT_MJTNUM_EQ(gradient[2], 0.0);

  // Box faces and edges: unit outward normals.
  int box_id = 2;
  mjtGeom box_type = mjGEOM_BOX;
  sdf.id = &box_id;
  sdf.geomtype = &box_type;

  const mjtNum faces[6][3] = {{1, 0, 0},  {-1, 0, 0}, {0, 2, 0},
                              {0, -2, 0}, {0, 0, 3},  {0, 0, -3}};
  const mjtNum expected[6][3] = {{1, 0, 0},  {-1, 0, 0}, {0, 1, 0},
                                 {0, -1, 0}, {0, 0, 1},  {0, 0, -1}};
  for (int f = 0; f < 6; ++f) {
    mjc_gradient(model.get(), data.get(), &sdf, gradient, faces[f]);
    EXPECT_MJTNUM_EQ(gradient[0], expected[f][0]);
    EXPECT_MJTNUM_EQ(gradient[1], expected[f][1]);
    EXPECT_MJTNUM_EQ(gradient[2], expected[f][2]);
  }

  const mjtNum edge[3] = {1, 2, 0};
  mjc_gradient(model.get(), data.get(), &sdf, gradient, edge);
  EXPECT_NEAR(mju_norm3(gradient), 1.0, MjTol(1e-12, 1e-6));
  EXPECT_NEAR(gradient[0], gradient[1], MjTol(1e-12, 1e-6));
  EXPECT_MJTNUM_EQ(gradient[2], 0.0);
}

TEST_F(SdfTest, ObtuseMeshTriangleNotPrunedByCircumradius) {
  // Obtuse triangle [(1, 0, 0), (0, -0.1, -0.1), (0, 0.1, -0.1)] has
  // circumradius ~0.5075 < max centroid-to-vertex distance ~0.6700. At x =
  // -1.49 against a [-0.5, 0.5]^3 SDF box, centroid SDF distance is ~0.653
  // (exceeding circumradius while the tip at x = -0.49 penetrates by 0.01).
  static constexpr char kObtuseMeshSdfXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="obtuse_tet"
            vertex="1 0 0  0 -0.1 -0.1  0 0.1 -0.1  0 0 0.2"/>
      <mesh name="cube"
            vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                    -0.5  0.5 -0.5  0.5  0.5 -0.5
                    -0.5 -0.5  0.5  0.5 -0.5  0.5
                    -0.5  0.5  0.5  0.5  0.5  0.5"/>
    </asset>
    <worldbody>
      <body pos="-1.49 0 0">
        <freejoint/>
        <geom name="tet" type="mesh" mesh="obtuse_tet"/>
      </body>
      <geom name="sdf" type="sdf" mesh="cube"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(kObtuseMeshSdfXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  ASSERT_GE(data->ncon, 1);
  mjtNum min_dist = 0;
  for (int i = 0; i < data->ncon; ++i) {
    min_dist = mju_min(min_dist, data->contact[i].dist);
  }
  EXPECT_NEAR(min_dist, -0.01, MjTol(2e-3, 2e-3));
}

TEST_F(SdfTest, MissingOctreeReportsErrorWithoutDereference) {
  // mesh compiled without needsdf="true" leaves mesh_octadr[0] == -1
  static constexpr char kMeshXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tet" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
    </asset>
    <worldbody>
      <geom name="tet" type="mesh" mesh="tet"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kMeshXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->mesh_octadr[0], -1);
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  const mjpPlugin* null_plugin = nullptr;
  int mesh_id = 0;
  mjtGeom sdf_type = mjGEOM_SDF;
  mjSDF sdf{};
  sdf.plugin = &null_plugin;
  sdf.id = &mesh_id;
  sdf.geomtype = &sdf_type;
  sdf.type = mjSDFTYPE_SINGLE;
  const mjtNum origin[3] = {0, 0, 0};

  struct CallState {
    const mjModel* m;
    mjData* d;
    const mjSDF* sdf;
    const mjtNum* origin;
    mjtNum dist;
    mjtNum grad[3];
  };
  static CallState state;
  state = {model.get(), data.get(), &sdf, origin, -1, {1, 2, 3}};

  EXPECT_FATAL_FAILURE(
      state.dist = mjc_distance(state.m, state.d, state.sdf, state.origin),
      "Octree not found in mesh 0");
  EXPECT_MJTNUM_EQ(state.dist, 0.0);

  EXPECT_FATAL_FAILURE(
      mjc_gradient(state.m, state.d, state.sdf, state.grad, state.origin),
      "Octree not found in mesh 0");
  EXPECT_MJTNUM_EQ(state.grad[0], 0.0);
  EXPECT_MJTNUM_EQ(state.grad[1], 0.0);
  EXPECT_MJTNUM_EQ(state.grad[2], 0.0);
}

}  // namespace
}  // namespace mujoco
