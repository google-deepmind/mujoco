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

#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest-spi.h>
#include <gtest/gtest.h>
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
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

TEST_F(SdfTest, MeshSdfUsesFarthestPointSamplingBeyondMaxConPair) {
  // Build an 8x8 planar grid (128 triangles) overlapping a wider SDF cube so
  // far more than mjMAXCONPAIR raw candidates are generated across [-1, 1]^2.
  constexpr int kGrid = 8;
  std::string verts;
  std::string faces;
  for (int iy = 0; iy <= kGrid; ++iy) {
    for (int ix = 0; ix <= kGrid; ++ix) {
      double x = -1.0 + 2.0 * ix / kGrid;
      double y = -1.0 + 2.0 * iy / kGrid;
      double z = (ix == 0 && iy == 0) ? -0.01 : 0.0;
      verts += std::to_string(x) + " " + std::to_string(y) + " " +
               std::to_string(z) + "  ";
    }
  }
  for (int iy = 0; iy < kGrid; ++iy) {
    for (int ix = 0; ix < kGrid; ++ix) {
      int v0 = iy * (kGrid + 1) + ix;
      int v1 = v0 + 1;
      int v2 = v0 + (kGrid + 1);
      int v3 = v2 + 1;
      faces += std::to_string(v0) + " " + std::to_string(v1) + " " +
               std::to_string(v3) + "  ";
      faces += std::to_string(v0) + " " + std::to_string(v3) + " " +
               std::to_string(v2) + "  ";
    }
  }
  std::string xml =
      R"(<mujoco>
  <asset>
    <mesh name="grid" vertex=")" +
      verts + R"(" face=")" + faces + R"("/>
    <mesh name="cube"
          vertex="-1.5 -1.5 -0.5  1.5 -1.5 -0.5
                  -1.5  1.5 -0.5  1.5  1.5 -0.5
                  -1.5 -1.5  0.5  1.5 -1.5  0.5
                  -1.5  1.5  0.5  1.5  1.5  0.5"/>
  </asset>
  <worldbody>
    <body pos="0 0 0">
      <freejoint/>
      <geom type="mesh" mesh="grid"/>
    </body>
    <geom type="sdf" mesh="cube" pos="0 0 0.45"/>
  </worldbody>
</mujoco>)";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  ASSERT_GT(data->ncon, 10);
  mjtNum min_x = mjMAXVAL, max_x = -mjMAXVAL;
  mjtNum min_y = mjMAXVAL, max_y = -mjMAXVAL;
  for (int i = 0; i < data->ncon; ++i) {
    min_x = mju_min(min_x, data->contact[i].pos[0]);
    max_x = mju_max(max_x, data->contact[i].pos[0]);
    min_y = mju_min(min_y, data->contact[i].pos[1]);
    max_y = mju_max(max_y, data->contact[i].pos[1]);
  }
  EXPECT_LT(min_x, -0.5);
  EXPECT_GT(max_x, 0.5);
  EXPECT_LT(min_y, -0.5);
  EXPECT_GT(max_y, 0.5);
}

TEST_F(SdfTest, SdfDeduplicatesNearCoincidentContacts) {
  // Overlapping sphere and SDF cube share a single deepest contact on the flat
  // cube face; multiple Halton starts should collapse within 1e-3 * rbound
  // instead of duplicating down to mjMINVAL (1e-15).
  static constexpr char kSphereCubeXml[] = R"(
  <mujoco>
    <option sdf_initpoints="20" sdf_iterations="40"/>
    <asset>
      <mesh name="cube"
            vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                    -0.5  0.5 -0.5  0.5  0.5 -0.5
                    -0.5 -0.5  0.5  0.5 -0.5  0.5
                    -0.5  0.5  0.5  0.5  0.5  0.5"/>
    </asset>
    <worldbody>
      <geom type="sphere" size="0.5"/>
      <body pos="0 0 0.98">
        <freejoint/>
        <geom type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kSphereCubeXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  ASSERT_GE(data->ncon, 1);
  EXPECT_LT(data->ncon, 20);
  const mjtNum tol = (mjtNum)1e-3 * model->geom_rbound[0];
  for (int i = 0; i < data->ncon; ++i) {
    for (int j = i + 1; j < data->ncon; ++j) {
      mjtNum xi[3], xj[3];
      mju_addScl3(xi, data->contact[i].pos, data->contact[i].frame,
                  -data->contact[i].dist / 2);
      mju_addScl3(xj, data->contact[j].pos, data->contact[j].frame,
                  -data->contact[j].dist / 2);
      EXPECT_GE(mju_dist3(xi, xj), tol * (mjtNum)0.99);
    }
  }
}

TEST_F(SdfTest, SdfMarginGeneratesSeparatedContacts) {
  auto count_contacts = [&](const std::string& xml, mjtNum* min_dist) {
    char error[1024];
    MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(model.get(), NotNull()) << error;
    if (!model) return -1;
    MjDataPtr data = MakeData(model);
    mj_forward(model.get(), data.get());
    *min_dist = mjMAXVAL;
    for (int i = 0; i < data->ncon; ++i) {
      *min_dist = mju_min(*min_dist, data->contact[i].dist);
    }
    return data->ncon;
  };
  auto check_margin = [&](const auto& build_xml) {
    mjtNum min_dist = 0;
    EXPECT_EQ(count_contacts(build_xml("0"), &min_dist), 0);
    EXPECT_EQ(count_contacts(build_xml("0.02"), &min_dist), 0);
    EXPECT_GE(count_contacts(build_xml("0.06"), &min_dist), 1);
    EXPECT_NEAR(min_dist, 0.03, MjTol(1e-3, 1e-3));
  };
  static constexpr char kCubeAsset[] = R"(
    <mesh name="cube"
          vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                  -0.5  0.5 -0.5  0.5  0.5 -0.5
                  -0.5 -0.5  0.5  0.5 -0.5  0.5
                  -0.5  0.5  0.5  0.5  0.5  0.5"/>
  )";

  // 1. mjc_SDF (sphere vs SDF cube, surface gap = 0.03)
  check_margin([&](const char* margin) {
    return std::string(R"(<mujoco>
  <asset>)") +
           kCubeAsset + R"(</asset>
  <worldbody>
    <geom type="sdf" mesh="cube" margin=")" +
           margin + R"("/>
    <body pos="0 0 1.03">
      <freejoint/>
      <geom type="sphere" size="0.5"/>
    </body>
  </worldbody>
</mujoco>)";
  });
  // 2. mjc_MeshSDF (mesh cube vs SDF cube, surface gap = 0.03)
  check_margin([&](const char* margin) {
    return std::string(R"(<mujoco>
  <asset>)") +
           kCubeAsset + R"(</asset>
  <worldbody>
    <geom type="sdf" mesh="cube" margin=")" +
           margin + R"("/>
    <body pos="0 0 1.03">
      <freejoint/>
      <geom type="mesh" mesh="cube"/>
    </body>
  </worldbody>
</mujoco>)";
  });
  // 3. mjc_FlexSDF (dim-2 grid flex vs SDF cube, surface gap = 0.03)
  check_margin([&](const char* margin) {
    return std::string(R"(<mujoco>
  <asset>)") +
           kCubeAsset + R"(</asset>
  <worldbody>
    <geom type="sdf" mesh="cube" margin=")" +
           margin + R"("/>
    <flexcomp name="tri" type="grid" count="2 2 1"
              spacing="0.4 0.4 0.4" pos="0 0 0.53" dim="2">
      <contact selfcollide="none" margin="0"/>
      <elasticity young="1e4" poisson="0.3"/>
    </flexcomp>
  </worldbody>
</mujoco>)";
  });
}

TEST_F(SdfTest, TetrahedralFlexCollidesWithSdf) {
  static constexpr char kTetFlexSdfXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube"
            vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                    -0.5  0.5 -0.5  0.5  0.5 -0.5
                    -0.5 -0.5  0.5  0.5 -0.5  0.5
                    -0.5  0.5  0.5  0.5  0.5  0.5"/>
    </asset>
    <worldbody>
      <geom name="sdf" type="sdf" mesh="cube"/>
      <flexcomp name="box" type="grid" count="2 2 2" spacing="0.3 0.3 0.3"
                pos="0 0 0.6" dim="3">
        <contact selfcollide="none"/>
        <elasticity young="1e4" poisson="0.3"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kTetFlexSdfXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->flex_dim[0], 3);
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  ASSERT_GE(data->ncon, 1);
  for (int i = 0; i < data->ncon; ++i) {
    EXPECT_EQ(data->contact[i].geom[0], 0);
    EXPECT_EQ(data->contact[i].flex[1], 0);
    EXPECT_GE(data->contact[i].elem[1], 0);
    EXPECT_LT(data->contact[i].elem[1], model->flex_elemnum[0]);
    EXPECT_LT(data->contact[i].dist, 0);
  }
}

TEST_F(SdfTest, SdfIterationsZeroDetectsContacts) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option sdf_iterations="0" sdf_initpoints="16"/>
    <asset>
      <mesh name="cube"
            vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                    -0.5  0.5 -0.5  0.5  0.5 -0.5
                    -0.5 -0.5  0.5  0.5 -0.5  0.5
                    -0.5  0.5  0.5  0.5  0.5  0.5"/>
    </asset>
    <worldbody>
      <geom type="sphere" size="0.5"/>
      <body pos="0 0 0.95">
        <freejoint/>
        <geom type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  ASSERT_GE(data->ncon, 1);
  mjtNum min_dist = mjMAXVAL;
  for (int i = 0; i < data->ncon; ++i) {
    min_dist = mju_min(min_dist, data->contact[i].dist);
    EXPECT_GT(data->contact[i].frame[2], 0.9);
  }
  EXPECT_NEAR(min_dist, -0.05, 0.02);
}

TEST_F(SdfTest, CylinderBoundaryGradientAndCollision) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube"
            vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                    -0.5  0.5 -0.5  0.5  0.5 -0.5
                    -0.5 -0.5  0.5  0.5 -0.5  0.5
                    -0.5  0.5  0.5  0.5  0.5  0.5"/>
    </asset>
    <worldbody>
      <geom name="cyl" type="cylinder" size="0.3 0.5"/>
      <body pos="0 0 0.95">
        <freejoint/>
        <geom name="sdf" type="sdf" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());
  mj_forward(model.get(), data.get());

  // exact boundary gradient on cylinder barrel (a[0] == 0) and cap (a[1] == 0)
  int cyl_id = 0;
  mjtGeom geomtype = mjGEOM_CYLINDER;
  const mjpPlugin* plugin = nullptr;
  mjSDF sdf;
  sdf.id = &cyl_id;
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.plugin = &plugin;
  sdf.geomtype = &geomtype;

  mjtNum barrel_pt[3] = {static_cast<mjtNum>(0.3), 0, 0};
  mjtNum cap_pt[3] = {0, 0, static_cast<mjtNum>(0.5)};
  mjtNum grad[3];
  mjc_gradient(model.get(), data.get(), &sdf, grad, barrel_pt);
  EXPECT_NEAR(grad[0], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(grad[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(grad[2], 0.0, MjTol(1e-6, 1e-5));

  mjc_gradient(model.get(), data.get(), &sdf, grad, cap_pt);
  EXPECT_NEAR(grad[0], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(grad[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(grad[2], 1.0, MjTol(1e-6, 1e-5));

  ASSERT_GE(data->ncon, 1);
  mjtNum min_dist = mjMAXVAL;
  for (int i = 0; i < data->ncon; ++i) {
    min_dist = mju_min(min_dist, data->contact[i].dist);
    EXPECT_GT(data->contact[i].frame[2], 0.99);
  }
  EXPECT_NEAR(min_dist, -0.05, 5e-3);
}

TEST_F(SdfTest, MeshSdfVertexPseudonormalAndOpenSheetOverhang) {
  static constexpr char kCubeVerts[] =
      "-0.5 -0.5 -0.5  0.5 -0.5 -0.5 -0.5 0.5 -0.5  0.5 0.5 -0.5 "
      "-0.5 -0.5  0.5  0.5 -0.5  0.5 -0.5 0.5  0.5  0.5 0.5  0.5";
  char error[1024];

  // 1. Diagonal corner contact against non-octree closed mesh exercises
  // angle-weighted vertex pseudonormal sign classification.
  std::string corner_xml = std::string(R"(<mujoco>
    <asset>
      <mesh name="bvh_cube" vertex=")") +
                           kCubeVerts + R"("/>
      <mesh name="sdf_cube" vertex=")" +
                           kCubeVerts + R"("/>
    </asset>
    <worldbody>
      <geom type="mesh" mesh="bvh_cube"/>
      <body pos="0.96 0.96 0.96">
        <freejoint/>
        <geom type="sdf" mesh="sdf_cube"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr m_corner =
      LoadModelFromString(corner_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m_corner.get(), NotNull()) << error;
  ASSERT_EQ(m_corner->mesh_octadr[0], -1);
  MjDataPtr d_corner = MakeData(m_corner);
  mj_forward(m_corner.get(), d_corner.get());
  ASSERT_GE(d_corner->ncon, 1);
  EXPECT_LT(d_corner->contact[0].dist, 0);

  // 2. Open 2-triangle sheet: overhang outside lateral boundary (inside mesh
  // AABB) must be rejected while direct overlap above the sheet detects
  // contact.
  auto make_sheet_xml = [&](const char* pos) {
    return std::string(R"(<mujoco>
      <asset>
        <mesh name="sheet"
              vertex="0 0 0  1 0 0  1 1 0  0.9 1 0.05"
              face="0 1 2  0 2 3"/>
        <mesh name="sdf_cube" scale="0.2 0.2 0.2" vertex=")") +
           kCubeVerts + R"("/>
      </asset>
      <worldbody>
        <geom type="mesh" mesh="sheet"/>
        <body pos=")" +
           pos + R"(">
          <freejoint/>
          <geom type="sdf" mesh="sdf_cube"/>
        </body>
      </worldbody>
    </mujoco>)";
  };
  MjModelPtr m_over = LoadModelFromString(make_sheet_xml("0.1 0.9 0.0").c_str(),
                                          error, sizeof(error));
  ASSERT_THAT(m_over.get(), NotNull()) << error;
  MjDataPtr d_over = MakeData(m_over);
  mj_forward(m_over.get(), d_over.get());
  EXPECT_EQ(d_over->ncon, 0);

  MjModelPtr m_hit = LoadModelFromString(make_sheet_xml("0.7 0.2 0.08").c_str(),
                                         error, sizeof(error));
  ASSERT_THAT(m_hit.get(), NotNull()) << error;
  MjDataPtr d_hit = MakeData(m_hit);
  mj_forward(m_hit.get(), d_hit.get());
  ASSERT_GE(d_hit->ncon, 1);
  EXPECT_NEAR(d_hit->contact[0].dist, -0.02, 5e-3);

  // 3. Mesh target with compiled octree bypasses the 0.25*r_ref open-sheet cap
  // and detects deep penetration (> 0.25*r_ref = 0.217) into a large box mesh.
  std::string deep_xml = std::string(R"(<mujoco>
    <asset>
      <mesh name="floor_mesh"
            vertex="-5 -5 -1  5 -5 -1 -5 5 -1  5 5 -1
                    -5 -5  0  5 -5  0 -5 5  0  5 5  0"/>
      <mesh name="sdf_cube" vertex=")") +
                         kCubeVerts + R"("/>
    </asset>
    <worldbody>
      <geom type="mesh" mesh="floor_mesh"/>
      <geom type="sdf" mesh="floor_mesh" contype="0" conaffinity="0"/>
      <body pos="0 0 0.2">
        <freejoint/>
        <geom type="sdf" mesh="sdf_cube"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr m_deep =
      LoadModelFromString(deep_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m_deep.get(), NotNull()) << error;
  ASSERT_GE(m_deep->mesh_octadr[0], 0);
  MjDataPtr d_deep = MakeData(m_deep);
  mj_forward(m_deep.get(), d_deep.get());
  ASSERT_GE(d_deep->ncon, 1);
  mjtNum min_dist = mjMAXVAL;
  for (int i = 0; i < d_deep->ncon; ++i) {
    min_dist = mju_min(min_dist, d_deep->contact[i].dist);
  }
  EXPECT_LT(min_dist, -0.25);
}

TEST_F(SdfTest, HighAspectRatioPreservesSupportPolygon) {
  auto check_case = [](const char* size_str, const char* pos_str,
                       mjtNum min_span_x, mjtNum min_span_y) {
    std::string xml = std::string(R"(<mujoco>
      <asset>
        <mesh name="slab" vertex="-1 -1 -0.1  1 -1 -0.1  1 1 -0.1  -1 1 -0.1
                                  -1 -1  0.0  1 -1  0.0  1 1  0.0  -1 1  0.0"/>
      </asset>
      <worldbody>
        <geom type="sdf" mesh="slab"/>
        <body pos=")") +
                      pos_str + R"(">
          <freejoint/>
          <geom type="box" size=")" +
                      size_str + R"("/>
        </body>
      </worldbody>
    </mujoco>)";
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    ASSERT_GE(d->ncon, 4);
    mjtNum xmin = mjMAXVAL, xmax = -mjMAXVAL;
    mjtNum ymin = mjMAXVAL, ymax = -mjMAXVAL;
    for (int i = 0; i < d->ncon; ++i) {
      xmin = mju_min(xmin, d->contact[i].pos[0]);
      xmax = mju_max(xmax, d->contact[i].pos[0]);
      ymin = mju_min(ymin, d->contact[i].pos[1]);
      ymax = mju_max(ymax, d->contact[i].pos[1]);
    }
    EXPECT_GT(xmax - xmin, min_span_x);
    EXPECT_GT(ymax - ymin, min_span_y);
  };

  // 100:1 standing box tip (1cm x 1cm x 1m): must preserve 2D tip support.
  check_case("0.005 0.005 0.50", "0 0 0.499", static_cast<mjtNum>(0.006),
             static_cast<mjtNum>(0.006));
  // 100:1 standing blade edge (1m x 1cm x 20cm): must preserve 2D strip width.
  check_case("0.50 0.005 0.10", "0 0 0.099", static_cast<mjtNum>(0.5),
             static_cast<mjtNum>(0.006));
}

TEST_F(SdfTest, FlexSdf2DAnd3DContactsAndScale) {
  // 1. Small 2D cloth (0.2m x 0.2m) resting on a large 4m x 4m SDF slab:
  //    r_ref must incorporate flex_r so contacts span the cloth rather than
  //    collapsing under the slab's large rbound, for both polished and iter=0.
  for (int iter : {3, 0}) {
    std::string xml =
        "<mujoco><option sdf_iterations=\"" + std::to_string(iter) + R"("/>
      <asset>
        <mesh name="slab" vertex="-2 -2 -0.2  2 -2 -0.2  2 2 -0.2  -2 2 -0.2
                                  -2 -2  0.0  2 -2  0.0  2 2  0.0  -2 2  0.0"/>
      </asset>
      <worldbody>
        <geom type="sdf" mesh="slab"/>
        <flexcomp name="cloth" type="grid" count="5 5 1" spacing="0.05 0.05 0.05"
                  pos="0 0 -0.005" dim="2">
          <contact selfcollide="none"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    ASSERT_GE(d->ncon, 4);
    mjtNum xmin = mjMAXVAL, xmax = -mjMAXVAL;
    mjtNum ymin = mjMAXVAL, ymax = -mjMAXVAL;
    for (int i = 0; i < d->ncon; ++i) {
      EXPECT_LT(d->contact[i].dist, 0);
      EXPECT_NEAR(d->contact[i].dist, static_cast<mjtNum>(-0.005),
                  static_cast<mjtNum>(2e-3));
      EXPECT_GT(d->contact[i].frame[2], static_cast<mjtNum>(0.9));
      xmin = mju_min(xmin, d->contact[i].pos[0]);
      xmax = mju_max(xmax, d->contact[i].pos[0]);
      ymin = mju_min(ymin, d->contact[i].pos[1]);
      ymax = mju_max(ymax, d->contact[i].pos[1]);
    }
    EXPECT_GT(xmax - xmin, static_cast<mjtNum>(0.1));
    EXPECT_GT(ymax - ymin, static_cast<mjtNum>(0.1));
  }

  // 2. 3D tetrahedral flex penetrating an octree SDF slab.
  static constexpr char kFlex3DXml[] = R"(<mujoco>
    <asset>
      <mesh name="slab" vertex="-1 -1 -0.2  1 -1 -0.2  1 1 -0.2  -1 1 -0.2
                                -1 -1  0.0  1 -1  0.0  1 1  0.0  -1 1  0.0"/>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="slab"/>
      <flexcomp name="box3d" type="box" count="3 3 3" spacing="0.1 0.1 0.1"
                pos="0 0 0.09" dim="3">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  char error[1024] = {0};
  MjModelPtr m3 = LoadModelFromString(kFlex3DXml, error, sizeof(error));
  ASSERT_THAT(m3.get(), NotNull()) << error;
  MjDataPtr d3 = MakeData(m3);
  mj_forward(m3.get(), d3.get());
  ASSERT_GE(d3->ncon, 4);
  mjtNum min_dist = mjMAXVAL;
  for (int i = 0; i < d3->ncon; ++i) {
    min_dist = mju_min(min_dist, d3->contact[i].dist);
    EXPECT_GT(d3->contact[i].frame[2], static_cast<mjtNum>(0.9));
  }
  EXPECT_NEAR(min_dist, static_cast<mjtNum>(-0.01), static_cast<mjtNum>(2e-3));
}

TEST_F(SdfTest, FlexDim0SDFCollision) {
  // 8x8 = 64 particles (> mjMAXCONPAIR=50) resting on top of a [-0.5, 0.5]^3
  // SDF cube.
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube"
            vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5
                    -0.5  0.5 -0.5  0.5  0.5 -0.5
                    -0.5 -0.5  0.5  0.5 -0.5  0.5
                    -0.5  0.5  0.5  0.5  0.5  0.5"/>
    </asset>
    <worldbody>
      <geom name="sdf" type="sdf" mesh="cube"/>
      <flexcomp name="pts" type="grid" dim="0" count="8 8 1"
                spacing="0.05 0.05 0.05" radius="0.02" pos="0 0 0.515">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_fwdPosition(model.get(), data.get());

  // All 64 particles should collide (not capped at mjMAXCONPAIR=50).
  ASSERT_EQ(data->ncon, 64);
  for (int i = 0; i < data->ncon; ++i) {
    const mjContact& c = data->contact[i];
    EXPECT_EQ(c.geom[0], 0);
    EXPECT_EQ(c.flex[1], 0);
    EXPECT_NEAR(c.dist, -0.005, MjTol(1e-3, 2e-3));
    EXPECT_NEAR(c.frame[0], 0.0, MjTol(1e-3, 2e-3));
    EXPECT_NEAR(c.frame[1], 0.0, MjTol(1e-3, 2e-3));
    EXPECT_NEAR(c.frame[2], 1.0, MjTol(1e-3, 2e-3));
    EXPECT_NEAR(c.pos[2], 0.4975, MjTol(1e-3, 2e-3));
  }
}

// 1D flexes against a table and a ball, as SDFs and as native geoms.
static std::string RodXml(const char* geom, const char* flex) {
  return std::string(R"(<mujoco>
    <option timestep="0.004" integrator="discrete"/>
    <asset>
      <mesh name="table" vertex="-.4 -.4 -.1  .4 -.4 -.1  .4 .4 -.1  -.4 .4 -.1
                                 -.4 -.4  0   .4 -.4  0   .4 .4  0   -.4 .4  0"/>
      <mesh name="ball" builtin="sphere" params="3" scale=".03 .03 .03"/>
    </asset>
    <worldbody>
      <geom )") + geom + "/>" + flex + "</worldbody></mujoco>";
}

TEST_F(SdfTest, FlexDim1RestsOnSdf) {
  // round rope and box-section rod, dropped from 3 cm above the table
  static constexpr char kRope[] = R"(
    <flexcomp name="rod" type="grid" count="8 1 1" spacing=".06 .06 .06"
              pos="0 0 .04" dim="1" mass=".5" radius=".01">
      <contact ipc="%"/>
      <edge equality="true"/>
    </flexcomp>)";
  static constexpr char kBoxRod[] = R"(
    <flexcomp name="rod" type="grid" count="8 1 1" spacing=".06 .06 .06"
              pos="0 0 .04" dim="1" mass=".5" radius=".01">
      <contact ipc="%"/>
      <elasticity young="1e6" damping="0.01" section="box"
                  sectionsize=".02 .01"/>
    </flexcomp>)";
  for (const char* flex : {kRope, kBoxRod}) {
    for (const char* ipc : {"false", "true"}) {
      // the compiler rejects box-section rods with IPC
      if (flex == kBoxRod && ipc[0] == 't') continue;
      std::string flex_xml = flex;
      flex_xml.replace(flex_xml.find('%'), 1, ipc);
      std::string xml = RodXml("type=\"sdf\" mesh=\"table\"", flex_xml.c_str());
      SCOPED_TRACE(xml);
      char error[1024];
      MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
      ASSERT_THAT(m.get(), NotNull()) << error;
      ASSERT_EQ(m->flex_dim[0], 1);
      MjDataPtr d = MakeData(m);
      for (int i = 0; i < 300; i++) mj_step(m.get(), d.get());
      EXPECT_GE(d->ncon, 2);
      for (int v = 0; v < m->flex_vertnum[0]; v++) {
        EXPECT_NEAR(d->flexvert_xpos[3*v + 2], 0.01, 0.005);
      }
    }
  }
}

TEST_F(SdfTest, FlexDim1ContactMatchesNative) {
  // one segment above the table: a contact at each end, as for a box geom
  // one segment above the ball, touching between its vertices: one contact
  static constexpr char kFlat[] = R"(
    <flexcomp name="rod" type="grid" count="2 1 1" spacing=".2 .2 .2"
              pos="0 0 .008" dim="1" mass=".5" radius=".01"/>)";
  static constexpr char kAcross[] = R"(
    <flexcomp name="rod" type="grid" count="2 1 1" spacing=".2 .2 .2"
              pos=".03 0 .038" dim="1" mass=".5" radius=".01"/>)";
  struct Case {
    const char* sdf;
    const char* native;
    const char* flex;
    int ncon;
  };
  for (const Case& c : {
           Case{"type=\"sdf\" mesh=\"table\"",
                "type=\"box\" size=\".4 .4 .05\" pos=\"0 0 -.05\"", kFlat, 2},
           Case{"type=\"sdf\" mesh=\"ball\"", "type=\"sphere\" size=\".03\"",
                kAcross, 1}}) {
    char error[1024];
    MjModelPtr m1 = LoadModelFromString(RodXml(c.sdf, c.flex).c_str(), error,
                                        sizeof(error));
    ASSERT_THAT(m1.get(), NotNull()) << error;
    MjModelPtr m2 = LoadModelFromString(RodXml(c.native, c.flex).c_str(),
                                        error, sizeof(error));
    ASSERT_THAT(m2.get(), NotNull()) << error;
    MjDataPtr d1 = MakeData(m1), d2 = MakeData(m2);
    mj_fwdPosition(m1.get(), d1.get());
    mj_fwdPosition(m2.get(), d2.get());
    ASSERT_EQ(d1->ncon, c.ncon);
    ASSERT_EQ(d2->ncon, c.ncon);
    for (int i = 0; i < c.ncon; i++) {
      // contacts may come in a different order
      const mjContact& con = d1->contact[i];
      bool same = c.ncon == 1 ||
                  (con.pos[0] > 0) == (d2->contact[0].pos[0] > 0);
      const mjContact& ref = d2->contact[same ? 0 : 1];
      EXPECT_EQ(con.flex[1], 0);
      EXPECT_EQ(con.elem[1], 0);
      EXPECT_NEAR(con.dist, ref.dist, 1e-3);
      EXPECT_LT(mju_dist3(con.pos, ref.pos), 5e-3);
      EXPECT_GT(mju_dot3(con.frame, ref.frame), 0.99);
    }
  }
}

TEST_F(SdfTest, FlexDim1AttachedToSdfBody) {
  // the segment attached to the SDF body does not collide with it
  static constexpr char kXml[] = R"(<mujoco>
    <asset>
      <mesh name="ball" builtin="sphere" params="3" scale=".1 .1 .1"/>
    </asset>
    <worldbody>
      <body name="ball">
        <freejoint/>
        <geom type="sdf" mesh="ball"/>
      </body>
      <flexcomp name="rope" type="grid" count="3 1 1" spacing=".1 .1 .1"
                pos=".19 0 0" dim="1" mass=".5" radius=".005">
        <pin id="0"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int body = mj_name2id(m.get(), mjOBJ_BODY, "ball");
  MjDataPtr d = MakeData(m);
  mj_fwdPosition(m.get(), d.get());
  EXPECT_GT(d->ncon, 0);
  m->flex_vertbodyid[0] = body;
  mj_fwdPosition(m.get(), d.get());
  EXPECT_EQ(d->ncon, 0);
}

}  // namespace
}  // namespace mujoco
