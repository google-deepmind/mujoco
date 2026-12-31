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

// Tests for ray casting.

#include "src/engine/engine_ray.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

static constexpr char kSingleGeomModel[] = R"(
<mujoco>
  <worldbody>
    <body pos="-2 0 0">
      <geom type="sphere" pos="1 0 0" size=".1"/>
    </body>
  </worldbody>
</mujoco>
)";

static constexpr char kRayCastingModel[] = R"(
<mujoco>
  <worldbody>
    <geom name="static_group1" type="sphere" size=".1" pos="1 0 0" group="1"/>
    <body pos="0 0 0">
      <body pos="0 0 0">
        <joint/>
        <geom name="group0" type="sphere" size=".1" pos="3 0 0"/>
      </body>
      <geom name="group2" type="sphere" size=".1" pos="5 0 0" group="2"/>
    </body>
  </worldbody>
</mujoco>
)";

static constexpr char kCubeletModel[] = R"(
<mujoco>
  <asset>
    <mesh name="cubelet"
    vertex="0.0085  -0.01     0.0085   -0.0085  -0.01    -0.0085    0.0085  -0.01    -0.0085
            0.01     0.0085   0.0085    0.01    -0.0085  -0.0085    0.01     0.0085  -0.0085
           -0.0085   0.0085   0.01      0.0085  -0.0085   0.01      0.0085   0.0085   0.01
           -0.01    -0.0085   0.0085   -0.01     0.0085  -0.0085   -0.01    -0.0085  -0.0085
           -0.0085   0.01     0.0085    0.0085   0.01    -0.0085   -0.0085   0.01    -0.0085
           -0.0085  -0.0085  -0.01     -0.0085  -0.01     0.0085   -0.0085  -0.0085   0.01
           -0.0085   0.0085  -0.01     -0.01     0.0085   0.0085    0.0085  -0.0085  -0.01
            0.01    -0.0085   0.0085    0.0085   0.0085  -0.01      0.0085   0.01     0.0085"/>
  </asset>

  <worldbody>
    <body pos="1 0 0">
      <geom type="mesh" mesh="cubelet"/>
    </body>
  </worldbody>
</mujoco>
)";

using ::std::string;
using ::testing::AnyOf;
using ::testing::ElementsAre;
using ::testing::NotNull;
using ::testing::Pointwise;
using RayTest = MujocoTest;

TEST_F(RayTest, NoExclusions) {
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(kRayCastingModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  mjtNum pnt[] = {0.0, 0.0, 0.0};
  mjtNum vec[] = {1.0, 0.0, 0.0};
  mjtByte* geomgroup = nullptr;
  mjtByte flg_static = 1;  // Include static geoms
  int bodyexclude = -1;
  int geomid = -1;

  mj_kinematics(model.get(), data.get());
  mjtNum distance = mj_ray(model.get(), data.get(), pnt, vec, geomgroup,
                           flg_static, bodyexclude, &geomid, nullptr);
  EXPECT_STREQ(mj_id2name(model.get(), mjOBJ_GEOM, geomid), "static_group1");
  EXPECT_MJTNUM_EQ(distance, 0.9);
}

TEST_F(RayTest, Exclusions) {
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(kRayCastingModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  mjtNum pnt[] = {0.0, 0.0, 0.0};
  mjtNum vec[] = {1.0, 0.0, 0.0};
  mjtByte geomgroup[] = {1, 1, 1};
  mjtByte flg_static = 1;
  int bodyexclude = -1;
  int geomid = -1;

  mj_kinematics(model.get(), data.get());
  mjtNum distance = mj_ray(model.get(), data.get(), pnt, vec, geomgroup,
                           flg_static, bodyexclude, &geomid, nullptr);
  EXPECT_STREQ(mj_id2name(model.get(), mjOBJ_GEOM, geomid), "static_group1");
  EXPECT_NEAR(distance, 0.9, MjTol(1e-12, 1e-5));

  // Exclude nearest geom
  geomgroup[1] = 0;
  distance = mj_ray(model.get(), data.get(), pnt, vec, geomgroup, flg_static,
                    bodyexclude, &geomid, nullptr);
  EXPECT_STREQ(mj_id2name(model.get(), mjOBJ_GEOM, geomid), "group0");
  EXPECT_NEAR(distance, 2.9, MjTol(1e-12, 1e-5));

  geomgroup[0] = 0;
  distance = mj_ray(model.get(), data.get(), pnt, vec, geomgroup, flg_static,
                    bodyexclude, &geomid, nullptr);
  EXPECT_STREQ(mj_id2name(model.get(), mjOBJ_GEOM, geomid), "group2");
  EXPECT_NEAR(distance, 4.9, MjTol(1e-12, 1e-5));

  geomgroup[2] = 0;
  distance = mj_ray(model.get(), data.get(), pnt, vec, geomgroup, flg_static,
                    bodyexclude, &geomid, nullptr);
  EXPECT_EQ(geomid, -1);
  EXPECT_NEAR(distance, -1, MjTol(1e-12, 1e-5));
}

TEST_F(RayTest, ExcludeStatic) {
  char error[1024];
  MjModelPtr model =
      LoadModelFromString(kRayCastingModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  ASSERT_THAT(data, NotNull());

  mjtNum pnt[] = {0.0, 0.0, 0.0};
  mjtNum vec[] = {1.0, 0.0, 0.0};
  mjtByte geomgroup[] = {1, 1, 1};
  mjtByte flg_static = 0;  // Exclude static geoms
  int bodyexclude = -1;
  int geomid = -1;

  mj_kinematics(model.get(), data.get());
  mjtNum distance = mj_ray(model.get(), data.get(), pnt, vec, geomgroup,
                           flg_static, bodyexclude, &geomid, nullptr);
  EXPECT_STREQ(mj_id2name(model.get(), mjOBJ_GEOM, geomid), "group0");
  EXPECT_NEAR(distance, 2.9, MjTol(1e-12, 1e-5));
}

// ------------------------------- mj_multiRay --------------------------------

TEST_F(RayTest, MultiRayEqualsSingleRay) {
  char error[1024];
  MjModelPtr m = LoadModelFromString(kRayCastingModel, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m.get(), d.get());

  // create ray array
  constexpr int N = 80;
  constexpr int M = 60;
  mjtNum vec[3 * N * M];
  mjtNum pnt[3] = {-1, 0, 0};
  mjtNum cone[4][3] = {{1, .2, -.2}, {1, .2, .2}, {1, -.2, -.2}, {1, -.2, .2}};
  memset(vec, 0, 3 * N * M * sizeof(mjtNum));

  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < M; ++j) {
      for (int k = 0; k < 3; ++k) {
        vec[3 * (i * M + j) + k] = i * cone[0][k] / (N - 1) +
                                   j * cone[1][1] / (M - 1) +
                                   (N - i - 1) * cone[2][k] / (N - 1) +
                                   (M - j - 1) * cone[3][k] / (M - 1);
      }
    }
  }

  // compute intersections with multiray functions
  mjtNum dist_multiray[N * M];
  int rgeomid_multiray[N * M];
  mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, rgeomid_multiray,
              dist_multiray, nullptr, N * M, mjMAXVAL);

  // compare results with single ray function
  mjtNum dist;
  int rgeomid;
  int nhits = 0;
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < M; ++j) {
      int idx = i * M + j;
      dist = mj_ray(m.get(), d.get(), pnt, vec + 3 * idx, nullptr, 1, -1,
                    &rgeomid, nullptr);
      EXPECT_MJTNUM_EQ(dist, dist_multiray[idx]);
      EXPECT_EQ(rgeomid, rgeomid_multiray[idx]);
      nhits += dist >= 0;
    }
  }
  EXPECT_GT(nhits, 10);
}

TEST_F(RayTest, MultiRayNormalEqualsSingleRayNormal) {
  char error[1024];
  MjModelPtr m = LoadModelFromString(kRayCastingModel, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m.get(), d.get());

  // create ray array
  constexpr int N = 80;
  constexpr int M = 60;
  mjtNum vec[3 * N * M];
  mjtNum pnt[3] = {-1, 0, 0};
  mjtNum cone[4][3] = {{1, .2, -.2}, {1, .2, .2}, {1, -.2, -.2}, {1, -.2, .2}};
  memset(vec, 0, 3 * N * M * sizeof(mjtNum));

  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < M; ++j) {
      for (int k = 0; k < 3; ++k) {
        vec[3 * (i * M + j) + k] = i * cone[0][k] / (N - 1) +
                                   j * cone[1][1] / (M - 1) +
                                   (N - i - 1) * cone[2][k] / (N - 1) +
                                   (M - j - 1) * cone[3][k] / (M - 1);
      }
    }
  }

  // compute intersections with multiray normal function
  mjtNum dist_multiray[N * M];
  int rgeomid_multiray[N * M];
  mjtNum normal_multiray[3 * N * M];
  mj_multiRay(m.get(), d.get(), pnt, vec, NULL, 1, -1, rgeomid_multiray,
              dist_multiray, normal_multiray, N * M, mjMAXVAL);

  // compare results with single ray normal function
  mjtNum dist;
  int rgeomid;
  mjtNum normal[3];
  int nhits = 0;
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < M; ++j) {
      int idx = i * M + j;
      dist = mj_ray(m.get(), d.get(), pnt, vec + 3 * idx, NULL, 1, -1, &rgeomid,
                    normal);
      EXPECT_MJTNUM_EQ(dist, dist_multiray[idx]);
      EXPECT_EQ(rgeomid, rgeomid_multiray[idx]);
      EXPECT_MJTNUM_EQ(normal[0], normal_multiray[3 * idx]);
      EXPECT_MJTNUM_EQ(normal[1], normal_multiray[3 * idx + 1]);
      EXPECT_MJTNUM_EQ(normal[2], normal_multiray[3 * idx + 2]);
      nhits += dist >= 0;
    }
  }
  EXPECT_GT(nhits, 10);
}

TEST_F(RayTest, EdgeCases) {
  char error[1024];
  MjModelPtr m = LoadModelFromString(kSingleGeomModel, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_THAT(m->nbvh, 1);
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m.get(), d.get());

  mjtNum dist;
  int rgeomid;

  // pnt contained in bounding sphere
  mjtNum pnt1[] = {-1, 0, 0};
  mjtNum vec1[] = {1, 0, 0};
  mj_multiRay(m.get(), d.get(), pnt1, vec1, NULL, 1, -1, &rgeomid, &dist,
              nullptr, 1, mjMAXVAL);
  EXPECT_EQ(rgeomid, 0);
  EXPECT_FLOAT_EQ(dist, 0.1);

  // pnt facing -x (azimuth discontinuity at phi = +/-pi)
  mjtNum pnt2[] = {-.5, 0, 0};
  mjtNum vec2[] = {-1, 0, 0};
  mj_multiRay(m.get(), d.get(), pnt2, vec2, NULL, 1, -1, &rgeomid, &dist,
              nullptr, 1, mjMAXVAL);
  EXPECT_EQ(rgeomid, 0);
  EXPECT_FLOAT_EQ(dist, 0.4);

  // with cutoff just above and below sphere distance (0.5 - 0.1 = 0.4)
  mjtNum cutoff1 = 0.41, cutoff2 = 0.39;
  mj_multiRay(m.get(), d.get(), pnt2, vec2, NULL, 1, -1, &rgeomid, &dist,
              nullptr, 1, cutoff1);
  EXPECT_EQ(rgeomid, 0);
  EXPECT_FLOAT_EQ(dist, 0.4);
  mj_multiRay(m.get(), d.get(), pnt2, vec2, NULL, 1, -1, &rgeomid, &dist,
              nullptr, 1, cutoff2);
  EXPECT_EQ(rgeomid, -1);
  EXPECT_FLOAT_EQ(dist, -1);

  // pnt outside box pointing away
  mjtNum pnt3[] = {.1, .1, .05};
  mjtNum vec3[] = {1, 1, 0};
  mj_multiRay(m.get(), d.get(), pnt3, vec3, NULL, 1, -1, &rgeomid, &dist,
              nullptr, 1, mjMAXVAL);
  EXPECT_EQ(rgeomid, -1);
  EXPECT_FLOAT_EQ(dist, -1);

  // size 0 geom_aabb still intersects via geom_rbound
  mjtNum pnt4[] = {-2, 0, 0};
  m->geom_aabb[0] = m->geom_aabb[1] = m->geom_aabb[2] = 0;
  m->geom_aabb[3] = m->geom_aabb[4] = m->geom_aabb[5] = 0;
  mjtNum vec4[] = {1, 0, 0};
  mj_multiRay(m.get(), d.get(), pnt4, vec4, NULL, 1, -1, &rgeomid, &dist,
              nullptr, 1, mjMAXVAL);
  EXPECT_EQ(rgeomid, 0);
  EXPECT_FLOAT_EQ(dist, 0.9);
}

// ------------------------------- mj_rayMesh ---------------------------------

// old ray mesh intersection
mjtNum _rayMesh(const mjModel* m, const mjData* d, int geomid,
                const mjtNum* pnt, const mjtNum* vec) {
  // check geom type
  if (m->geom_type[geomid] != mjGEOM_MESH) {
    mju_error("mj_rayMesh: geom with mesh type expected");
  }

  // map to local frame
  mjtNum lpnt[3], lvec[3];
  const mjtNum* pos = d->geom_xpos + 3 * geomid;
  const mjtNum dif[3] = {pnt[0] - pos[0], pnt[1] - pos[1], pnt[2] - pos[2]};
  mju_mulMatTVec3(lpnt, d->geom_xmat + 9 * geomid, dif);
  mju_mulMatTVec3(lvec, d->geom_xmat + 9 * geomid, vec);

  // construct basis vectors of normal plane
  mjtNum b0[3] = {1, 1, 1}, b1[3];
  if (mju_abs(lvec[0]) >= mju_abs(lvec[1]) &&
      mju_abs(lvec[0]) >= mju_abs(lvec[2])) {
    b0[0] = 0;
  } else if (mju_abs(lvec[1]) >= mju_abs(lvec[2])) {
    b0[1] = 0;
  } else {
    b0[2] = 0;
  }
  mju_addScl3(b1, b0, lvec, -mju_dot3(lvec, b0) / mju_dot3(lvec, lvec));
  mju_normalize3(b1);
  mju_cross(b0, b1, lvec);
  mju_normalize3(b0);

  // init solution
  mjtNum x = -1, sol;

  // process all triangles
  int face, meshid = m->geom_dataid[geomid];
  for (face = m->mesh_faceadr[meshid];
       face < m->mesh_faceadr[meshid] + m->mesh_facenum[meshid]; face++) {
    // get float vertices
    float* vf[3];
    vf[0] =
        m->mesh_vert + 3 * (m->mesh_face[3 * face] + m->mesh_vertadr[meshid]);
    vf[1] = m->mesh_vert +
            3 * (m->mesh_face[3 * face + 1] + m->mesh_vertadr[meshid]);
    vf[2] = m->mesh_vert +
            3 * (m->mesh_face[3 * face + 2] + m->mesh_vertadr[meshid]);

    // convert to mjtNum
    mjtNum v[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        v[i][j] = (mjtNum)vf[i][j];
      }
    }

    // solve
    sol = mju_rayTriangle(v, lpnt, lvec, b0, b1, nullptr);

    // update
    if (sol >= 0 && (x < 0 || sol < x)) {
      x = sol;
    }
  }

  return x;
}

// performs a ray mesh test using a given mjModel
void _rayMeshTest(const mjModel* m) {
  mjData* d = mj_makeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m, d);

  // create ray array
  constexpr int N = 80;
  constexpr int M = 60;
  mjtNum vec[3 * N * M];
  mjtNum pnt[3] = {1, .2, 0};
  mjtNum cone[4][3] = {{-1, -1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, -1, -1}};
  memset(vec, 0, 3 * N * M * sizeof(mjtNum));

  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < M; ++j) {
      for (int k = 0; k < 3; ++k) {
        vec[3 * (i * M + j) + k] = i * cone[0][k] / (N - 1) +
                                   j * cone[1][1] / (M - 1) +
                                   (N - i - 1) * cone[2][k] / (N - 1) +
                                   (M - j - 1) * cone[3][k] / (M - 1);
      }
    }
  }
  // compare results with single ray function
  mjtNum dist_new, dist_old;

  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < M; ++j) {
      int idx = i * M + j;
      dist_old = _rayMesh(m, d, /*geomid=*/0, pnt, vec + 3 * idx);
      dist_new = mj_rayMesh(m, d, /*geomid=*/0, pnt, vec + 3 * idx, nullptr);
      EXPECT_FLOAT_EQ(dist_new, dist_old);
    }
  }
  mj_deleteData(d);
}

TEST_F(RayTest, RayMeshPruning) {
  char error[1024];
  const string xml_path =
      GetTestDataFilePath("engine/testdata/ray/stanford_bunny.xml");

  MjModelPtr m(mj_loadXML(xml_path.c_str(), NULL, error, sizeof(error)));
  ASSERT_THAT(m.get(), NotNull()) << error;
  _rayMeshTest(m.get());

  m = LoadModelFromString(kCubeletModel, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  _rayMeshTest(m.get());
}

TEST_F(RayTest, RayAxisAlignedMesh) {
  static constexpr char kBoxMeshModel[] = R"(
  <mujoco>
    <asset>
      <mesh name="box" scale=".025 .025 .025"
        vertex="-1 -1 -1  1 -1 -1  1  1 -1  1  1  1
                 1 -1  1 -1  1 -1 -1  1  1 -1 -1  1"/>
    </asset>
    <worldbody>
      <body>
        <geom type="mesh" mesh="box"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(kBoxMeshModel, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  const mjtNum pnt[3] = {0, 0, 1};
  const mjtNum vec[3] = {0, 0, -1};
  int geomid = -1;
  mjtNum dist =
      mj_ray(m.get(), d.get(), pnt, vec, nullptr, 1, -1, &geomid, nullptr);
  EXPECT_EQ(geomid, 0);
  EXPECT_THAT(dist, MjNear(0.975, 1e-6, 1e-5));
}

TEST_F(RayTest, RayHfield) {
  const char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="J" size="2 3 1 1" nrow="4" ncol="3"
              elevation="0 0 0
                         0 0 0
                         1 1 1
                         1 1 1"/>
    </asset>

    <worldbody>
      <light pos="0 0 1"/>
      <body name="dummy">
        <geom type="hfield" hfield="J" pos="0 0 .5"/>
      </body>
      <site name="1" pos="3 -2 1" zaxis="-1 0 0"/>
      <site name="2" pos="3 -2 0" zaxis="-1 0 0"/>
      <site name="3" pos="3  1 0" zaxis="-1 0 0"/>
      <body mocap="true" pos="1 0 1.5">
        <geom type="box" size=".2 .2 .2"/>
        <site name="4" zaxis="0 0 -1"/>
      </body>
    </worldbody>

    <sensor>
      <rangefinder site="1"/>
      <rangefinder site="2"/>
      <rangefinder site="3"/>
      <rangefinder site="4"/>
    </sensor>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());

  EXPECT_THAT(data->sensordata[0], MjNear(1, 1e-8, 1e-5));
  EXPECT_THAT(data->sensordata[1], MjNear(1, 1e-8, 1e-5));
  EXPECT_THAT(data->sensordata[2], MjNear(1, 1e-8, 1e-5));
  EXPECT_THAT(data->sensordata[3], MjNear(0.5, 1e-8, 1e-5));
}

static const char* const kPlaneModel = "engine/testdata/ray/plane.xml";
static const char* const kSphereModel = "engine/testdata/ray/sphere.xml";
static const char* const kCapsuleModel = "engine/testdata/ray/capsule.xml";
static const char* const kEllipsoidModel = "engine/testdata/ray/ellipsoid.xml";
static const char* const kCylinderModel = "engine/testdata/ray/cylinder.xml";
static const char* const kBoxModel = "engine/testdata/ray/box.xml";
static const char* const kMeshModel = "engine/testdata/ray/mesh.xml";
static const char* const kSdfModel = "engine/testdata/ray/sdf.xml";
static const char* const kHfieldModel = "engine/testdata/ray/hfield.xml";
static const char* const kFlexModel = "engine/testdata/ray/flex.xml";

TEST_F(RayTest, RayNormal) {
#ifdef mjUSESINGLE
  GTEST_SKIP() << "Flex face normals differ significantly in float32";
#endif
  for (const char* path : {kPlaneModel, kSphereModel, kCapsuleModel,
                           kEllipsoidModel, kCylinderModel, kBoxModel,
                           kMeshModel, kSdfModel, kHfieldModel, kFlexModel}) {
    const std::string xml_path = GetTestDataFilePath(path);
    char error[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << error;

    // exactly one geom or one flex, and one site in each model
    ASSERT_EQ(m->nsite, 1) << path;
    ASSERT_TRUE((m->ngeom == 1) != (m->nflex == 1)) << path;
    bool is_flex = m->nflex == 1;

    mjData* d = mj_makeData(m);

    // test parameters
    mjtNum kDuration = 2.0;  // length of rollout (seconds)
    int kCompare = 100;      // number of tests per rollout
    int compare_every = kDuration / (m->opt.timestep * kCompare);

    // roll out and compare analytic normal with fin-diff approximation
    int ntest = 0;  // tests performed
    int nstep = 0;  // steps elapsed
    while (d->time < kDuration) {
      mj_step(m, d);
      nstep++;

      // skip until this is timestep we should test on
      if (nstep % compare_every != 1) {
        continue;
      }

      // site info
      const mjtNum* pnt = d->site_xpos;
      const mjtNum vec[3] = {d->site_xmat[2], d->site_xmat[5], d->site_xmat[8]};

      // compute ray length and normal, compare with sensor
      mjtNum r, normal[3];
      if (!is_flex) {
        int geomid;
        r = mj_ray(m, d, pnt, vec, nullptr, 1, -1, &geomid, normal);

        // compare with sensor, expect geomid to be 0
        EXPECT_EQ(r, d->sensordata[0]) << path << ", time " << d->time;
        EXPECT_EQ(geomid, r >= 0 ? 0 : -1);
      } else {
        r = mj_rayFlex(m, d, /*flex_layer*/ 0, /*flg_vert*/ 1,
                       /*flg_edge*/ 1, /*flg_face*/ 1,
                       /*flg_skin*/ 1, /*flex_id*/ 0, pnt, vec, nullptr,
                       normal);
        // no sensor comparison: rangefinders only intersect with geoms
      }

      // if no intersection, skip
      if (r < 0) {
        EXPECT_THAT(normal, ElementsAre(0, 0, 0))
            << path << ", time " << d->time;
        continue;
      }

      // compute surface intersection point s
      mjtNum s[3];
      mju_addScl3(s, pnt, vec, r);

      // compute intersection points ds, nudged by eps in x,y site frame
      mjtNum eps = 1e-6;
      mjtNum ds[2][3];
      for (int i = 0; i < 2; ++i) {
        mjtNum nudge[3] = {d->site_xmat[0 + i], d->site_xmat[3 + i],
                           d->site_xmat[6 + i]};
        mjtNum dr, dpnt[3];
        mju_addScl3(dpnt, pnt, nudge, eps);
        if (!is_flex) {
          dr = mj_ray(m, d, dpnt, vec, NULL, 1, -1, nullptr, nullptr);
        } else {
          dr = mj_rayFlex(m, d, 0, 1, 1, 1, 1, 0, dpnt, vec, nullptr, nullptr);
        }
        mju_addScl3(ds[i], dpnt, vec, dr);
      }

      // compute in-plane tangents and expected normal
      mjtNum t0[3], t1[3], expected[3];
      mju_sub3(t0, ds[0], s);
      mju_sub3(t1, ds[1], s);
      mju_cross(expected, t1, t0);

      // normalize expected normal, skip if degenerate
      mjtNum norm = mju_normalize3(expected);
      if (norm < mjMINVAL) continue;

      // flipped expected normal, should match either expected or -expected
      mjtNum expected_neg[3] = {-expected[0], -expected[1], -expected[2]};

      // compare analytic with fin-diff approximation
      EXPECT_THAT(normal,
                  AnyOf(Pointwise(MjNear(100 * eps, 1e-3), expected),
                        Pointwise(MjNear(100 * eps, 1e-3), expected_neg)))
          << path << ", time " << d->time;

      // increment count
      ntest++;
    }

    // at least 10 tests should have been performed
    EXPECT_GT(ntest, 10);

    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

TEST_F(RayTest, MultiRayCutoffInfinitePlane) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="ground" type="plane" size="0 0 1"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m.get(), d.get());

  // Plane at z=0 is at distance 1 <= cutoff=5 even though dist(xpos, pnt) > 5.
  mjtNum pnt[3] = {10.0, 0.0, 1.0};
  mjtNum vec[3] = {0.0, 0.0, -1.0};
  mjtNum cutoff = 5.0;

  int geomid_single = -1, geomid_multi = -1;
  mjtNum dist_single = mj_ray(m.get(), d.get(), pnt, vec, nullptr, 1, -1,
                              &geomid_single, nullptr);
  mjtNum dist_multi = -1;
  mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, &geomid_multi,
              &dist_multi, nullptr, 1, cutoff);

  EXPECT_EQ(geomid_single, 0);
  EXPECT_MJTNUM_EQ(dist_single, 1.0);
  EXPECT_EQ(geomid_multi, geomid_single);
  EXPECT_MJTNUM_EQ(dist_multi, dist_single);
}

TEST_F(RayTest, SingleRayRotatedBodyBvh) {
  static constexpr char kRotatedBodyModel[] = R"(
  <mujoco>
    <compiler angle="degree"/>
    <worldbody>
      <body pos="0 0 0" euler="0 90 0">
        <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <geom type="sphere" pos="1 0 0" size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kRotatedBodyModel, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->nbvh, 1);
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  // Rotated by 90 deg around Y: local (1, 0, 0) maps to world (0, 0, -1).
  mjtNum pnt[] = {0, 0, -3};
  mjtNum vec[] = {0, 0, 1};
  mjtNum dist = -1;
  int rgeomid = -1;

  mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, &rgeomid, &dist,
              nullptr, 1, mjMAXVAL);

  EXPECT_EQ(rgeomid, 0);
  EXPECT_NEAR(dist, 1.9, MjTol(1e-12, 1e-5));
}

TEST_F(RayTest, MultiRayOffsetAABBFromGeomOrigin) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="boxmesh"
        vertex="-1 -1 -1  1 -1 -1  1  1 -1 -1  1 -1
                -1 -1  1  1 -1  1  1  1  1 -1  1  1"/>
    </asset>
    <worldbody>
      <body>
        <geom type="mesh" mesh="boxmesh"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m.get(), d.get());

  // Shift mesh and local AABB by +2 along x so pnt = geom_xpos = (0,0,0) is
  // outside the AABB [1, 3] x [-1, 1] x [-1, 1].
  for (int i = 0; i < m->nmeshvert; ++i) {
    m->mesh_vert[3 * i + 0] += 2.0f;
  }
  m->geom_aabb[0] = 2.0;
  m->geom_aabb[1] = 0.0;
  m->geom_aabb[2] = 0.0;
  m->geom_aabb[3] = 1.0;
  m->geom_aabb[4] = 1.0;
  m->geom_aabb[5] = 1.0;
  m->geom_rbound[0] = 4.0;
  for (int i = 0; i < m->nbvh; ++i) {
    m->bvh_aabb[6 * i + 0] = 2.0;
    m->bvh_aabb[6 * i + 3] = 1.0;
    m->bvh_aabb[6 * i + 4] = 1.0;
    m->bvh_aabb[6 * i + 5] = 1.0;
  }

  mjtNum pnt[3] = {0.0, 0.0, 0.0};
  mjtNum vec[3] = {1.0, 0.0, 0.9};

  int geomid_single = -1, geomid_multi = -1;
  mjtNum dist_single = mj_ray(m.get(), d.get(), pnt, vec, nullptr, 1, -1,
                              &geomid_single, nullptr);
  mjtNum dist_multi = -1;
  mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, &geomid_multi,
              &dist_multi, nullptr, 1, mjMAXVAL);
  EXPECT_EQ(geomid_multi, geomid_single);
  EXPECT_MJTNUM_EQ(dist_multi, dist_single);
}

TEST_F(RayTest, RaySdfNonUnitVector) {
  static constexpr char kModel[] = R"(
  <mujoco>
    <extension>
      <plugin plugin="mujoco.sdf.torus">
        <instance name="torus">
          <config key="radius1" value="1"/>
          <config key="radius2" value="0.3"/>
        </instance>
      </plugin>
    </extension>
    <asset>
      <mesh name="torus">
        <plugin instance="torus"/>
      </mesh>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="torus">
        <plugin instance="torus"/>
      </geom>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  mjtNum pnt[3] = {0, 1, 2};
  mjtNum vec_unit[3] = {0, 0, -1};
  mjtNum vec_double[3] = {0, 0, -2};

  int geomid1 = -1, geomid2 = -1;
  mjtNum dist_unit = mj_ray(model.get(), data.get(), pnt, vec_unit, nullptr, 1,
                            -1, &geomid1, nullptr);
  mjtNum dist_double = mj_ray(model.get(), data.get(), pnt, vec_double, nullptr,
                              1, -1, &geomid2, nullptr);

  ASSERT_GE(dist_unit, 0);
  ASSERT_GE(dist_double, 0);
  EXPECT_EQ(geomid1, 0);
  EXPECT_EQ(geomid2, 0);
  EXPECT_NEAR(dist_double, dist_unit / 2.0, MjTol(1e-5, 1e-4));
}

// far from an octree SDF box, the projected point must land inside the root box
TEST_F(RayTest, RayOctreeSdfFarStart) {
  static constexpr char kModel[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" scale=".08 .08 .08"
            vertex="-1 -1 -1  1 -1 -1  -1 1 -1  1 1 -1
                    -1 -1  1  1 -1  1  -1 1  1  1 1  1"/>
    </asset>
    <worldbody>
      <geom type="sdf" mesh="cube"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kModel, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_GT(model->mesh_octnum[0], 0);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  mjtNum pnt[3] = {0.01, 0.02, 400};
  mjtNum vec[3] = {0, 0, -1};
  int geomid = -1;
  mjtNum dist = mj_ray(model.get(), data.get(), pnt, vec, nullptr, 1, -1,
                       &geomid, nullptr);

  // in single precision the march may miss at this range, but must not error
  if (geomid != -1 || sizeof(mjtNum) == sizeof(double)) {
    EXPECT_EQ(geomid, 0);
    EXPECT_NEAR(dist, 399.92, 1e-3);
  }
}

TEST_F(RayTest, MultiRayShortRayOutputsInitialized) {
  static constexpr char kPlaneXml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="1 1 1" contype="0" conaffinity="0"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kPlaneXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  mjtNum pnt[] = {0, 0, 0.9};
  // Ray 0 has norm 0 (< mjMINVAL); Ray 1 has norm 1e-10 (>= mjMINVAL, but
  // norm^2 = 1e-20 < mjMINVAL) and should match mj_ray on a plane geom.
  mjtNum vec[6] = {0, 0, 0, 0, 0, -1e-10};
  int geomid[2] = {999, 999};
  mjtNum dist[2] = {123.0, 123.0};
  mjtNum normal[6] = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};

  mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, geomid, dist, normal,
              2, mjMAXVAL);

  EXPECT_EQ(dist[0], -1);
  EXPECT_EQ(geomid[0], -1);
  EXPECT_EQ(normal[0], 0);
  EXPECT_EQ(normal[1], 0);
  EXPECT_EQ(normal[2], 0);

  int single_geomid = -1;
  mjtNum single_dist = mj_ray(m.get(), d.get(), pnt, vec + 3, nullptr, 1, -1,
                              &single_geomid, nullptr);
  EXPECT_EQ(single_geomid, 0);
  EXPECT_EQ(geomid[1], single_geomid);
  ASSERT_GT(single_dist, 0);
  EXPECT_NEAR(dist[1] / single_dist, 1, MjTol(1e-12, 1e-5));
}

TEST_F(RayTest, RayTriangleBehindOriginReturnsMinusOne) {
  mjtNum v[3][3] = {
      {1, 0, -5},
      {0, 1, -5},
      {-1, -1, -5},
  };
  const mjtNum lpnt[3] = {0, 0, 0};
  const mjtNum lvec[3] = {0, 0, 1};
  const mjtNum b0[3] = {1, 0, 0};
  const mjtNum b1[3] = {0, 1, 0};
  mjtNum normal[3] = {9, 9, 9};

  mjtNum dist = mju_rayTriangle(v, lpnt, lvec, b0, b1, normal);
  EXPECT_EQ(dist, -1);
  EXPECT_THAT(normal, ElementsAre(0, 0, 0));
}

TEST_F(RayTest, RayFlexAndSkinInitializeVertidAndCheckEdgelessVertices) {
  static constexpr char kFlexXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="b" pos="0 0 1">
        <geom size="0.05"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f" dim="1" radius="0.1" body="b b" vertex="0 0 0  1 0 0"
            element="0 1"/>
    </deformable>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kFlexXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // mj_rayFlex on a miss must initialize *vertid to -1.
  const mjtNum miss_pnt[3] = {0, 0, 5};
  const mjtNum miss_vec[3] = {0, 0, 1};
  int vertid = 42;
  mjtNum dist = mj_rayFlex(model.get(), data.get(), /*flex_layer=*/0,
                           /*flg_vert=*/1, /*flg_edge=*/1, /*flg_face=*/1,
                           /*flg_skin=*/1, /*flexid=*/0, miss_pnt, miss_vec,
                           &vertid, nullptr);
  EXPECT_EQ(dist, -1);
  EXPECT_EQ(vertid, -1);

  // mju_raySkin on a miss must initialize *vertid to -1.
  const int face[3] = {0, 1, 2};
  const float skin_vert[9] = {0, 0, 0, 1, 0, 0, 0, 1, 0};
  int skin_vertid = 42;
  mjtNum skin_dist =
      mju_raySkin(1, 3, face, skin_vert, miss_pnt, miss_vec, &skin_vertid);
  EXPECT_EQ(skin_dist, -1);
  EXPECT_EQ(skin_vertid, -1);

  // When flex_edgenum == 0, mj_rayFlex with flg_vert=1 and flg_edge=1 must
  // still test vertices.
  model->flex_edgenum[0] = 0;
  const mjtNum hit_pnt[3] = {0, 0, 0};
  const mjtNum hit_vec[3] = {0, 0, 1};
  vertid = -1;
  dist = mj_rayFlex(model.get(), data.get(), /*flex_layer=*/0,
                    /*flg_vert=*/1, /*flg_edge=*/1, /*flg_face=*/0,
                    /*flg_skin=*/0, /*flexid=*/0, hit_pnt, hit_vec, &vertid,
                    nullptr);
  EXPECT_NEAR(dist, 0.9, MjTol(1e-12, 1e-6));
  EXPECT_EQ(vertid, 0);
}

TEST_F(RayTest, RayHfieldDegenerateDimensions) {
  static constexpr char kInvalidXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="1" ncol="2" size="1 1 1 1" elevation="0 0"/>
    </asset>
    <worldbody>
      <geom type="hfield" hfield="hf"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr invalid_model =
      LoadModelFromString(kInvalidXml, error, sizeof(error));
  EXPECT_EQ(invalid_model, nullptr);
  EXPECT_THAT(error, ::testing::HasSubstr("at least 2"));

  // Runtime guard in mj_rayHfield when nrow < 2 or ncol < 2.
  static constexpr char kValidXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="1 1 1 1" elevation="0 1 0 1"/>
    </asset>
    <worldbody>
      <geom type="hfield" hfield="hf"/>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr valid_model = LoadModelFromString(kValidXml, error, sizeof(error));
  ASSERT_THAT(valid_model, NotNull()) << error;
  valid_model->hfield_nrow[0] = 1;
  valid_model->hfield_ncol[0] = 2;
  MjDataPtr valid_data = MakeData(valid_model);
  mj_forward(valid_model.get(), valid_data.get());

  // Horizontal ray hitting the +x side of the top box (would read past row 0
  // and return 1.0 without the guard).
  mjtNum side_pnt[3] = {2, 0, 0.5};
  mjtNum side_vec[3] = {-1, 0, 0};
  mjtNum normal[3] = {-1, -1, -1};
  mjtNum side_dist = mj_ray(valid_model.get(), valid_data.get(), side_pnt,
                            side_vec, nullptr, 1, -1, nullptr, normal);
  EXPECT_EQ(side_dist, -1);
  EXPECT_THAT(normal, ElementsAre(0, 0, 0));

  // Vertical ray still returns base-box hit and base normal.
  mjtNum pnt[3] = {0, 0, 2};
  mjtNum vec[3] = {0, 0, -1};
  mjtNum dist = mj_ray(valid_model.get(), valid_data.get(), pnt, vec, nullptr,
                       1, -1, nullptr, normal);
  EXPECT_MJTNUM_EQ(dist, 2.0);
  EXPECT_THAT(normal, ElementsAre(0, 0, 1));
}

TEST_F(RayTest, RayCullBehindOriginAndCloserHit) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="behind" type="sphere" pos="-2 0 0" size="0.5" group="0"/>
      <geom name="straddle" type="sphere" pos="-0.3 0 0" size="0.5" group="1"/>
      <geom name="near" type="sphere" pos="2 0 0" size="0.4" group="2"/>
      <geom name="far_occluded" type="cylinder" pos="5 0 0" size="0.5 0.5"
        group="2"/>
      <geom name="off_axis" type="box" pos="1.5 2 0" size="0.4 0.4 0.4"
        group="2"/>
      <geom name="small_front_center" type="sphere" pos="3 0 0" size="0.2"
        group="3"/>
      <geom name="large_far_center" type="sphere" pos="3.5 0 0" size="1.0"
        group="3"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  const mjtNum pnt[3] = {0, 0, 0};
  const mjtNum vec[3] = {2, 0, 0};

  // Coaxial sphere behind origin (infinite line intersects, forward ray
  // misses).
  const mjtByte group_behind[mjNGROUP] = {1, 0, 0, 0, 0, 0};
  int geomid = 99;
  mjtNum normal[3] = {1, 2, 3};
  mjtNum dist =
      mj_ray(m.get(), d.get(), pnt, vec, group_behind, 1, -1, &geomid, normal);
  EXPECT_EQ(dist, -1);
  EXPECT_EQ(geomid, -1);
  EXPECT_THAT(normal, ElementsAre(0, 0, 0));

  // Sphere with center behind origin (-0.3) whose front cap (+0.2) is ahead.
  const mjtByte group_straddle[mjNGROUP] = {0, 1, 0, 0, 0, 0};
  int straddle_id = mj_name2id(m.get(), mjOBJ_GEOM, "straddle");
  dist = mj_ray(m.get(), d.get(), pnt, vec, group_straddle, 1, -1, &geomid,
                normal);
  EXPECT_EQ(geomid, straddle_id);
  EXPECT_NEAR(dist, 0.1, MjTol(1e-15, 1e-7));
  EXPECT_THAT(normal, ElementsAre(MjNear(1, 1e-15, 1e-7), 0, 0));

  // Closer hit at x = 1.6 culls coaxial cylinder at x = 5 and off-axis box.
  const mjtByte group_occluded[mjNGROUP] = {1, 0, 1, 0, 0, 0};
  int near_id = mj_name2id(m.get(), mjOBJ_GEOM, "near");
  dist = mj_ray(m.get(), d.get(), pnt, vec, group_occluded, 1, -1, &geomid,
                normal);
  EXPECT_EQ(geomid, near_id);
  EXPECT_NEAR(dist, 0.8, MjTol(1e-15, 1e-6));
  EXPECT_THAT(normal, ElementsAre(MjNear(-1, 1e-15, 1e-6), 0, 0));

  // Sphere with farther center (3.5 > 2.8) but closer front cap (2.5 < 2.8)
  // must not be culled by the earlier hit at x = 2.8.
  const mjtByte group_overlap[mjNGROUP] = {0, 0, 0, 1, 0, 0};
  int large_id = mj_name2id(m.get(), mjOBJ_GEOM, "large_far_center");
  dist =
      mj_ray(m.get(), d.get(), pnt, vec, group_overlap, 1, -1, &geomid, normal);
  EXPECT_EQ(geomid, large_id);
  EXPECT_NEAR(dist, 1.25, MjTol(1e-15, 1e-7));
  EXPECT_THAT(normal, ElementsAre(MjNear(-1, 1e-15, 1e-7), 0, 0));
}

TEST_F(RayTest, RayCullOffsetMeshVertices) {
  // Asymmetric frustum with wide base at x = 0 and narrow cap at x = 3:
  // compiler places geom_xpos at CoM (x < 0.9), far behind the x = 3 cap.
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="frustum"
        vertex="0 -1.5 -1.5  0  1.5 -1.5  0  1.5  1.5  0 -1.5  1.5
                3 -0.2 -0.2  3  0.2 -0.2  3  0.2  0.2  3 -0.2  0.2"/>
    </asset>
    <worldbody>
      <geom name="blocker" type="sphere" pos="2.2 0 0" size="0.2"/>
      <geom name="frustum_geom" type="mesh" mesh="frustum"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  int frustum_id = mj_name2id(m.get(), mjOBJ_GEOM, "frustum_geom");
  EXPECT_LT(d->geom_xpos[3 * frustum_id], 0.9);

  // Shoot from x = 5 along -x: blocker hits first at x = 2.4, while frustum's
  // geom_xpos is near x = 0.65 (far beyond x = 2.4) yet its x = 3 cap is
  // closer (dist = (5 - 3) / 2 = 1.0; mesh_vert is float in both precisions).
  const mjtNum pnt[3] = {5, 0, 0};
  const mjtNum vec[3] = {-2, 0.04, 0.02};
  int geomid = -1;
  mjtNum normal[3] = {0, 0, 0};
  mjtNum dist =
      mj_ray(m.get(), d.get(), pnt, vec, nullptr, 1, -1, &geomid, normal);
  EXPECT_EQ(geomid, frustum_id);
  EXPECT_NEAR(dist, 1.0, MjTol(1e-6, 1e-6));
  EXPECT_THAT(normal, ElementsAre(MjNear(1, 1e-6, 1e-6), MjNear(0, 1e-6, 1e-6),
                                  MjNear(0, 1e-6, 1e-6)));
}

TEST_F(RayTest, RayTreeRotatedAndBvActive) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box"
        vertex="-0.5 -0.4 -0.3  0.5 -0.4 -0.3  0.5  0.4 -0.3 -0.5  0.4 -0.3
                -0.5 -0.4  0.3  0.5 -0.4  0.3  0.5  0.4  0.3 -0.5  0.4  0.3"/>
    </asset>
    <worldbody>
      <body pos="1.2 -0.7 0.4" euler="25 -40 55">
        <geom name="mesh_geom" type="mesh" mesh="box"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  m->vis.global.bvactive = 1;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  // Shoot along the rotated local -z axis so lvec[0] == lvec[1] == 0 (±Inf
  // invdir).
  const mjtNum* xpos = d->geom_xpos;
  const mjtNum* xmat = d->geom_xmat;
  mjtNum pnt[3] = {xpos[0] + 2 * xmat[2], xpos[1] + 2 * xmat[5],
                   xpos[2] + 2 * xmat[8]};
  mjtNum vec[3] = {-xmat[2], -xmat[5], -xmat[8]};
  mjtNum normal[3] = {0, 0, 0};
  std::fill(d->bvh_active, d->bvh_active + m->nbvh, 0);

  mjtNum dist = mj_rayMesh(m.get(), d.get(), 0, pnt, vec, normal);
  mjtNum dist_ref = _rayMesh(m.get(), d.get(), 0, pnt, vec);
  EXPECT_MJTNUM_EQ(dist, dist_ref);
  EXPECT_NEAR(dist, 1.5, MjTol(1e-13, 1e-6));
  EXPECT_THAT(normal, ElementsAre(MjNear(xmat[2], 1e-13, 1e-6),
                                  MjNear(xmat[5], 1e-13, 1e-6),
                                  MjNear(xmat[8], 1e-13, 1e-6)));
  EXPECT_TRUE(d->bvh_active[m->mesh_bvhadr[0]]);
}

TEST_F(RayTest, RayHfieldGridWalkParity) {
  // Brute-force reference matching MuJoCo's hfield triangulation (for interior
  // triangles above z=0, plus verifying rays against exact elevation sweep).
  auto ref_hfield_triangles = [](const mjModel* m, const mjData* d, int geomid,
                                 const mjtNum pnt[3], const mjtNum vec[3]) {
    int hid = m->geom_dataid[geomid];
    int nrow = m->hfield_nrow[hid];
    int ncol = m->hfield_ncol[hid];
    const mjtNum* size = m->hfield_size + 4 * hid;
    const float* data = m->hfield_data + m->hfield_adr[hid];
    const mjtNum* xpos = d->geom_xpos + 3 * geomid;
    const mjtNum* xmat = d->geom_xmat + 9 * geomid;

    mjtNum dif[3], lpnt[3], lvec[3];
    mju_sub3(dif, pnt, xpos);
    mju_mulMatTVec3(lpnt, xmat, dif);
    mju_mulMatTVec3(lvec, xmat, vec);

    mjtNum b0[3] = {1, 1, 1}, b1[3];
    if (mju_abs(lvec[0]) >= mju_abs(lvec[1]) &&
        mju_abs(lvec[0]) >= mju_abs(lvec[2])) {
      b0[0] = 0;
    } else if (mju_abs(lvec[1]) >= mju_abs(lvec[2])) {
      b0[1] = 0;
    } else {
      b0[2] = 0;
    }
    mju_addScl3(b1, b0, lvec, -mju_dot3(lvec, b0) / mju_dot3(lvec, lvec));
    mju_normalize3(b1);
    mju_cross(b0, b1, lvec);
    mju_normalize3(b0);

    // Skip triangle scan if ray misses top box (matching mj_rayHfield).
    mjtNum base_size[3] = {size[0], size[1], size[3] * mjtNum(0.5)};
    mjtNum base_pos[3] = {xpos[0] - xmat[2] * base_size[2],
                          xpos[1] - xmat[5] * base_size[2],
                          xpos[2] - xmat[8] * base_size[2]};
    mjtNum best =
        mju_rayGeom(base_pos, xmat, base_size, pnt, vec, mjGEOM_BOX, nullptr);
    mjtNum top_size[3] = {size[0], size[1], size[2] * mjtNum(0.5)};
    mjtNum top_pos[3] = {xpos[0] + xmat[2] * top_size[2],
                         xpos[1] + xmat[5] * top_size[2],
                         xpos[2] + xmat[8] * top_size[2]};
    if (mju_rayGeom(top_pos, xmat, top_size, pnt, vec, mjGEOM_BOX, nullptr) <
        0) {
      return best;
    }

    mjtNum dx = (2 * size[0]) / (ncol - 1);
    mjtNum dy = (2 * size[1]) / (nrow - 1);
    for (int r = 0; r < nrow - 1; ++r) {
      for (int c = 0; c < ncol - 1; ++c) {
        mjtNum va[3][3] = {
            {dx * c - size[0], dy * r - size[1], data[r * ncol + c] * size[2]},
            {dx * (c + 1) - size[0], dy * r - size[1],
             data[r * ncol + (c + 1)] * size[2]},
            {dx * (c + 1) - size[0], dy * (r + 1) - size[1],
             data[(r + 1) * ncol + (c + 1)] * size[2]},
        };
        mjtNum s = mju_rayTriangle(va, lpnt, lvec, b0, b1, nullptr);
        if (s >= 0 && (best < 0 || s < best)) best = s;
        mjtNum vb[3][3] = {
            {dx * c - size[0], dy * r - size[1], data[r * ncol + c] * size[2]},
            {dx * (c + 1) - size[0], dy * (r + 1) - size[1],
             data[(r + 1) * ncol + (c + 1)] * size[2]},
            {dx * c - size[0], dy * (r + 1) - size[1],
             data[(r + 1) * ncol + c] * size[2]},
        };
        s = mju_rayTriangle(vb, lpnt, lvec, b0, b1, nullptr);
        if (s >= 0 && (best < 0 || s < best)) best = s;
      }
    }
    // Also include the four vertical side walls (matching mj_rayHfield).
    const mjtNum eps_wall = MjTol(1e-12, 1e-5);
    auto check_wall = [&](int axis, mjtNum sign) {
      if (mju_abs(lvec[axis]) < mjMINVAL) return;
      mjtNum coord = sign * size[axis];
      mjtNum t = (coord - lpnt[axis]) / lvec[axis];
      if (t < 0 || (best >= 0 && t >= best)) return;
      int other = 1 - axis;
      mjtNum u = lpnt[other] + t * lvec[other];
      if (mju_abs(u) > size[other] + eps_wall) return;
      mjtNum z = (lpnt[2] + t * lvec[2]) / size[2];
      if (z < 0 || z > 1) return;
      int n = (axis == 0) ? nrow : ncol;
      mjtNum dstep = (axis == 0) ? dy : dx;
      mjtNum y = (u + size[other]) / dstep;
      int y0 = mjMAX(0, mjMIN(n - 2, (int)mju_floor(y)));
      int y1 = y0 + 1;
      float z0, z1;
      if (axis == 0) {
        int col = (sign < 0) ? 0 : ncol - 1;
        z0 = data[y0 * ncol + col];
        z1 = data[y1 * ncol + col];
      } else {
        int row = (sign < 0) ? 0 : nrow - 1;
        z0 = data[row * ncol + y0];
        z1 = data[row * ncol + y1];
      }
      if (z < z0 * (y0 + 1 - y) + z1 * (y - y0)) {
        best = t;
      }
    };
    check_wall(0, -1);
    check_wall(0, 1);
    check_wall(1, -1);
    check_wall(1, 1);
    return best;
  };

  struct Spec {
    int nrow;
    int ncol;
    std::string euler;
    std::string pos;
  };
  const Spec specs[] = {
      {2, 2, "0 0 0", "0 0 0"},
      {9, 13, "0 0 0", "0.5 -0.3 0.2"},
      {13, 9, "18 -27 42", "-0.4 0.6 0.1"},
      {2, 19, "0 0 0", "0 0 0"},
  };

  for (const Spec& sp : specs) {
    std::string xml = std::string(R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow=")") +
                      std::to_string(sp.nrow) + R"(" ncol=")" +
                      std::to_string(sp.ncol) +
                      R"(" size="2.5 1.8 1.2 0.4"/>
    </asset>
    <worldbody>
      <geom type="hfield" hfield="hf" pos=")" +
                      sp.pos + R"(" euler=")" + sp.euler + R"("/>
    </worldbody>
  </mujoco>)";
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    for (int r = 0; r < sp.nrow; ++r) {
      for (int c = 0; c < sp.ncol; ++c) {
        // Interior elevations across [0, 1] with sharp ridges and exact zeros.
        float h =
            (r == 0 || c == 0 || r == sp.nrow - 1 || c == sp.ncol - 1)
                ? 0.0f
                : static_cast<float>(0.5 + 0.5 * std::sin(1.3 * r + 0.7 * c));
        if (r == sp.nrow / 2 && c == sp.ncol / 2) h = 1.0f;
        m->hfield_data[r * sp.ncol + c] = h;
      }
    }
    MjDataPtr d = MakeData(m);
    ASSERT_THAT(d.get(), NotNull());
    mj_forward(m.get(), d.get());

    const mjtNum* xpos = d->geom_xpos;
    const mjtNum* xmat = d->geom_xmat;
    const mjtNum sz[4] = {m->hfield_size[0], m->hfield_size[1],
                          m->hfield_size[2], m->hfield_size[3]};
    auto to_world = [&](mjtNum lx, mjtNum ly, mjtNum lz, mjtNum out[3],
                        bool is_dir) {
      mjtNum lv[3] = {lx, ly, lz};
      mju_mulMatVec3(out, xmat, lv);
      if (!is_dir) mju_addTo3(out, xpos);
    };

    // Sweep diagonal, vertical, axis-parallel, grazing (z=0 and z=size[2]),
    // starting inside and outside the top box, and non-unit ray vectors.
    std::vector<std::array<mjtNum, 6>> rays;
    // Vertical up/down (including above peaks and below base).
    rays.push_back({0, 0, 4, 0, 0, -1});
    rays.push_back({mjtNum(1.2), mjtNum(-0.7), mjtNum(0.5), 0, 0, -2});
    rays.push_back({0, 0, -2, 0, 0, 1});
    // Horizontal grazing at z = 0 and z = size[2] along +/-x and +/-y.
    rays.push_back({-4, 0, 0, 1, 0, 0});
    rays.push_back({4, mjtNum(0.3), sz[2], -1, 0, 0});
    rays.push_back({0, -4, mjtNum(0.5) * sz[2], 0, 1, 0});
    rays.push_back({mjtNum(0.4), 4, mjtNum(0.25) * sz[2], 0, -1, 0});
    // Boundary-edge and distant ray origin (guards float-to-int overflow).
    rays.push_back({mjtNum(-1e5), 0, mjtNum(0.5) * sz[2], mjtNum(1e3), 0, 0});
    // Deterministic slanted/inside/outside sweep (perimeter h=0 avoids side
    // hits).
    uint32_t rng = static_cast<uint32_t>(17 * sp.nrow + 31 * sp.ncol + 1);
    auto randf = [&]() -> mjtNum {
      rng = rng * 1664525u + 1013904223u;
      return static_cast<mjtNum>((rng >> 8) / double(1u << 24));
    };
    for (int k = 0; k < 200; ++k) {
      mjtNum px = (randf() * 2 - 1) * (sz[0] + 2);
      mjtNum py = (randf() * 2 - 1) * (sz[1] + 2);
      mjtNum pz = randf() * (sz[2] + 2) - mjtNum(0.1);
      mjtNum tx = (randf() * 2 - 1) * sz[0];
      mjtNum ty = (randf() * 2 - 1) * sz[1];
      mjtNum tz = randf() * sz[2];
      mjtNum scale = (k % 3 == 0) ? mjtNum(0.5) : mjtNum(2.5);
      mjtNum vx = (tx - px) * scale;
      mjtNum vy = (ty - py) * scale;
      mjtNum vz = (tz - pz) * scale;
      if (mju_abs(vx) + mju_abs(vy) + mju_abs(vz) < mjtNum(1e-3)) vz = -1;
      rays.push_back({px, py, pz, vx, vy, vz});
    }

    for (size_t k = 0; k < rays.size(); ++k) {
      mjtNum pnt[3], vec[3], nrm[3] = {0, 0, 0};
      to_world(rays[k][0], rays[k][1], rays[k][2], pnt, false);
      to_world(rays[k][3], rays[k][4], rays[k][5], vec, true);
      mjtNum got = mj_rayHfield(m.get(), d.get(), 0, pnt, vec, nrm);
      EXPECT_FALSE(std::isnan(got)) << "ray " << k;
      mjtNum ref = ref_hfield_triangles(m.get(), d.get(), 0, pnt, vec);
      // Side-wall intersections can differ by 1 ULP between local slab and
      // ray_box(top_pos), so EXPECT_MJTNUM_EQ uses the default 4-ULP matcher.
      EXPECT_MJTNUM_EQ(got, ref)
          << "nrow=" << sp.nrow << " ncol=" << sp.ncol << " ray=" << k;
      if (got >= 0) {
        mjtNum nlen = mju_norm3(nrm);
        EXPECT_NEAR(nlen, 1.0, MjTol(1e-12, 1e-5)) << "ray=" << k;
      }
    }
  }
}

TEST_F(RayTest, MultiRayParityAndEdgeCases) {
  // Empty model (ngeom == 0) and zero-ray calls.
  {
    static constexpr char kEmpty[] = "<mujoco/>";
    char error[1024];
    MjModelPtr m = LoadModelFromString(kEmpty, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    ASSERT_THAT(d.get(), NotNull());
    mj_forward(m.get(), d.get());

    const mjtNum pnt[3] = {0, 0, 0};
    const mjtNum vec[6] = {1, 0, 0, 0, 1, 0};
    int gids[2] = {7, 7};
    mjtNum dists[2] = {5, 5};
    mjtNum normals[6] = {1, 2, 3, 4, 5, 6};
    mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, gids, dists,
                normals, 2, mjMAXVAL);
    EXPECT_EQ(gids[0], -1);
    EXPECT_EQ(gids[1], -1);
    EXPECT_EQ(dists[0], -1);
    EXPECT_EQ(dists[1], -1);
    EXPECT_THAT(normals, ElementsAre(0, 0, 0, 0, 0, 0));

    // nray == 0 is a no-op.
    gids[0] = 42;
    mj_multiRay(m.get(), d.get(), pnt, vec, nullptr, 1, -1, gids, dists,
                normals, 0, mjMAXVAL);
    EXPECT_EQ(gids[0], 42);
  }

  // Plane + 11 bounded geoms (non-multiple of 4 for all filter cases), incl.
  // coincident pair where tie_b (box, higher id) has a smaller rbound-based
  // dmin than tie_a (sphere, lower id) so rayGeomSort visits tie_b first at
  // exact tie distance 1.5, bounded spheres straddling the +/-z poles,
  // dynamic/static geoms, group filters, visual-only geom offset from a
  // colliding geom on the same body, and a mesh.
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tri"
        vertex="0 -0.4 -0.4  0 0.4 -0.4  0 0 0.5  0.3 0 0"/>
    </asset>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1" group="0"/>
      <geom name="tie_a" type="sphere" pos="2 0 1" size="0.5" group="0"/>
      <geom name="tie_b" type="box" pos="2 0 1" size="0.5 0.5 0.5" group="0"/>
      <geom name="cyl" type="cylinder" pos="-2.1 0.1 1" size="0.25 0.5"
            euler="15 -20 30" group="1"/>
      <geom name="box" type="box" pos="0 2.5 1.1" size="0.4 0.2 0.5"
            euler="0 0 40" group="2"/>
      <geom name="cap" type="capsule" pos="0.3 -1.8 0.9" size="0.2 0.35"
            group="0"/>
      <geom name="tail" type="sphere" pos="0 -3 1" size="0.1" group="0"/>
      <geom name="pole_hi" type="sphere" pos="0.04 -0.02 3.2" size="0.3"
            group="0"/>
      <geom name="pole_lo" type="sphere" pos="-0.03 0.02 0.4" size="0.15"
            group="0"/>
      <body name="mixed" pos="0 0 1">
        <freejoint/>
        <geom name="small_col" type="sphere" pos="0 0 0.9" size="0.1"/>
        <geom name="far_vis" type="sphere" pos="-1.2 -1.2 0" size="0.35"
              contype="0" conaffinity="0"/>
      </body>
      <body name="meshbody" pos="1.4 1.3 1.1" euler="10 25 -15">
        <geom name="meshg" type="mesh" mesh="tri"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  // 42 rays covering +/-pi azimuth discontinuity, +/-z poles and near-pole
  // tilts (b/305169525), non-unit lengths, grazing angles, direct tie ray, and
  // a zero-length ray.
  constexpr int kNray = 42;
  mjtNum vec[3 * kNray];
  for (int i = 0; i < 32; ++i) {
    double az = -mjPI + (2.0 * mjPI * i) / 31.0;
    double el = -0.6 + (1.2 * ((i * 7) % 11)) / 10.0;
    double scale = (i % 3 == 0) ? 0.25 : ((i % 3 == 1) ? 1.0 : 3.5);
    vec[3 * i + 0] = scale * std::cos(el) * std::cos(az);
    vec[3 * i + 1] = scale * std::cos(el) * std::sin(az);
    vec[3 * i + 2] = scale * std::sin(el);
  }
  const mjtNum kPoleRays[8][3] = {
      {0, 0, 1},
      {0, 0, -1},
      {mjtNum{1e-4}, 0, 1},
      {mjtNum{-1e-4}, 0, 1},
      {0, mjtNum{-1e-4}, 1},
      {mjtNum{0.08}, mjtNum{-0.05}, 1},
      {mjtNum{1e-4}, 0, -1},
      {mjtNum{-1e-4}, mjtNum{1e-4}, mjtNum{-2.5}},
  };
  for (int i = 0; i < 8; ++i) {
    vec[3 * (32 + i) + 0] = kPoleRays[i][0];
    vec[3 * (32 + i) + 1] = kPoleRays[i][1];
    vec[3 * (32 + i) + 2] = kPoleRays[i][2];
  }
  // Direct tie ray aiming straight at tie_a / tie_b, plus a zero ray.
  vec[3 * 40 + 0] = 1;
  vec[3 * 40 + 1] = 0;
  vec[3 * 40 + 2] = 0;
  vec[3 * 41 + 0] = 0;
  vec[3 * 41 + 1] = 0;
  vec[3 * 41 + 2] = 0;

  const mjtNum pnt[3] = {0, 0, 1};
  const mjtByte group_mask[mjNGROUP] = {1, 0, 1, 0, 0, 0};
  const int mixed_id = mj_name2id(m.get(), mjOBJ_BODY, "mixed");

  struct Case {
    const mjtByte* geomgroup;
    mjtBool flg_static;
    int bodyexclude;
  };
  const Case cases[] = {
      {nullptr, 1, -1},
      {group_mask, 1, -1},
      {nullptr, 0, -1},
      {nullptr, 1, mixed_id},
  };
  for (const Case& c : cases) {
    std::vector<int> gids(kNray, -99);
    std::vector<mjtNum> dists(kNray, -99);
    std::vector<mjtNum> normals(3 * kNray, -99);
    mj_multiRay(m.get(), d.get(), pnt, vec, c.geomgroup, c.flg_static,
                c.bodyexclude, gids.data(), dists.data(), normals.data(), kNray,
                mjMAXVAL);
    for (int i = 0; i < kNray - 1; ++i) {
      int ref_gid = -1;
      mjtNum ref_n[3] = {0, 0, 0};
      mjtNum ref_d = mj_ray(m.get(), d.get(), pnt, vec + 3 * i, c.geomgroup,
                            c.flg_static, c.bodyexclude, &ref_gid, ref_n);
      EXPECT_EQ(gids[i], ref_gid) << "ray " << i;
      EXPECT_EQ(std::memcmp(&dists[i], &ref_d, sizeof(mjtNum)), 0)
          << "ray " << i << " got=" << dists[i] << " ref=" << ref_d;
      EXPECT_EQ(std::memcmp(&normals[3 * i], ref_n, 3 * sizeof(mjtNum)), 0)
          << "ray " << i;
    }
    // Zero ray returns -1 and zero normal.
    EXPECT_EQ(gids[kNray - 1], -1);
    EXPECT_EQ(dists[kNray - 1], -1);
    EXPECT_EQ(normals[3 * (kNray - 1) + 0], 0);
    EXPECT_EQ(normals[3 * (kNray - 1) + 1], 0);
    EXPECT_EQ(normals[3 * (kNray - 1) + 2], 0);
  }

  // Tie-breaker picks tie_a (lower geom id) over tie_b even when nray >= 4
  // triggers front-to-back sorting and visits tie_b (larger rbound, smaller
  // dmin) first at the exact same floating-point hit distance 1.5.
  {
    const int id_a = mj_name2id(m.get(), mjOBJ_GEOM, "tie_a");
    const int id_b = mj_name2id(m.get(), mjOBJ_GEOM, "tie_b");
    ASSERT_LT(id_a, id_b);
    ASSERT_GT(m->geom_rbound[id_b], m->geom_rbound[id_a]);
    int gid[4] = {-1, -1, -1, -1};
    mjtNum dist[4] = {-1, -1, -1, -1};
    const mjtNum dirs[12] = {1, 0, 0, 0, 1, 0, 0, -1, 0, -1, 0, 0};
    mj_multiRay(m.get(), d.get(), pnt, dirs, nullptr, 1, -1, gid, dist, nullptr,
                4, mjMAXVAL);
    EXPECT_EQ(gid[0], id_a);
    EXPECT_EQ(dist[0], mjtNum{1.5});
  }

  // Nullable geomid and normal pointers.
  {
    mjtNum d_out[2] = {-99, -99};
    mj_multiRay(m.get(), d.get(), pnt, vec + 3 * (kNray - 2), nullptr, 1, -1,
                nullptr, d_out, nullptr, 2, mjMAXVAL);
    EXPECT_EQ(d_out[0], mjtNum{1.5});
    EXPECT_EQ(d_out[1], -1);
  }

  // Explicit +/-z pole sanity check confirming pole geoms are actually hit.
  {
    const mjtNum pole_dirs[12] = {
        0, 0, 1, 0, 0, -1, mjtNum{1e-4}, 0, 1, mjtNum{-1e-4}, 0, -1};
    int gid[4] = {-1, -1, -1, -1};
    mjtNum dist[4] = {-1, -1, -1, -1};
    mj_multiRay(m.get(), d.get(), pnt, pole_dirs, nullptr, 1, mixed_id, gid,
                dist, nullptr, 4, mjMAXVAL);
    EXPECT_EQ(gid[0], mj_name2id(m.get(), mjOBJ_GEOM, "pole_hi"));
    EXPECT_EQ(gid[1], mj_name2id(m.get(), mjOBJ_GEOM, "pole_lo"));
    EXPECT_EQ(gid[2], mj_name2id(m.get(), mjOBJ_GEOM, "pole_hi"));
    EXPECT_EQ(gid[3], mj_name2id(m.get(), mjOBJ_GEOM, "pole_lo"));
  }

  // Direct hit on offset visual-only geom on a body that also has a small
  // colliding geom far away from it.
  {
    int gid = -1;
    mjtNum dist = -1;
    const mjtNum dir[3] = {-1, -1, 0};
    mj_multiRay(m.get(), d.get(), pnt, dir, nullptr, 1, -1, &gid, &dist,
                nullptr, 1, mjMAXVAL);
    EXPECT_EQ(gid, mj_name2id(m.get(), mjOBJ_GEOM, "far_vis"));
    EXPECT_GT(dist, 0);
  }
}

TEST_F(RayTest, RayMeshAxisParallelAndSignedZero) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <geom name="boxg" type="mesh" mesh="box"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  // Vertices occupy [-1, 1]^3 centered at geom_xpos.
  // Test both +y and -y axis-parallel directions: when geom_xmat == I and
  // vec = {-0.0, -1, -0.0}, ray_map produces lvec = {-0.0, -1, -0.0},
  // exercising invdir = -INFINITY (neg[d] == 1) in raySlabDist.
  const mjtNum* p = d->geom_xpos;
  const mjtNum* mat = d->geom_xmat;
  const mjtNum pzero = 0.0;
  const mjtNum nzero = -0.0;
  ASSERT_TRUE(
      std::signbit(mat[0] * nzero + mat[3] * mjtNum(-1) + mat[6] * nzero));
  for (mjtNum sy : {mjtNum(1), mjtNum(-1)}) {
    const mjtNum y0 = p[1] - 3 * sy;
    for (mjtNum dz : {pzero, nzero}) {
      const mjtNum dir_y[3] = {dz, sy, dz};
      const mjtNum p_below_x[3] = {p[0] - 2, y0, p[2]};
      const mjtNum p_above_x[3] = {p[0] + 2, y0, p[2]};
      EXPECT_EQ(mj_rayMesh(m.get(), d.get(), 0, p_below_x, dir_y, nullptr), -1);
      EXPECT_EQ(mj_rayMesh(m.get(), d.get(), 0, p_above_x, dir_y, nullptr), -1);

      // Rays parallel to +/-y grazing the x = +/-1 and z = +/-1 faces.
      for (mjtNum sx : {mjtNum(-1), mjtNum(0), mjtNum(1)}) {
        for (mjtNum sz : {mjtNum(-1), mjtNum(0), mjtNum(1)}) {
          const mjtNum pnt[3] = {p[0] + sx, y0, p[2] + sz};
          mjtNum got = mj_rayMesh(m.get(), d.get(), 0, pnt, dir_y, nullptr);
          mjtNum ref = _rayMesh(m.get(), d.get(), 0, pnt, dir_y);
          EXPECT_MJTNUM_EQ(got, ref)
              << "sy=" << sy << " sx=" << sx << " sz=" << sz;
        }
      }
    }
  }
}

TEST_F(RayTest, RayMeshBvhPruningAndParity) {
  // 8 parallel double-triangle layers stacked along x = 1..8 so the BVH spans
  // spatially separated front and back layers.
  std::string verts, faces;
  for (int layer = 0; layer < 8; ++layer) {
    float x = 1.0f + layer;
    verts += std::to_string(x) + " -2 -2  " + std::to_string(x) + " 2 -2  " +
             std::to_string(x) + " 2 2  " + std::to_string(x) + " -2 2  ";
    int b = 4 * layer;
    faces += std::to_string(b) + " " + std::to_string(b + 2) + " " +
             std::to_string(b + 1) + "  " + std::to_string(b) + " " +
             std::to_string(b + 3) + " " + std::to_string(b + 2) + "  ";
  }
  std::string xml = R"(
  <mujoco>
    <asset>
      <mesh name="layers" vertex=")" +
                    verts + R"(" face=")" + faces + R"("/>
    </asset>
    <worldbody>
      <body pos="2 0 0" euler="12 -18 25">
        <geom name="layers_geom" type="mesh" mesh="layers"/>
      </body>
    </worldbody>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  m->vis.global.bvactive = 1;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  const int gid = mj_name2id(m.get(), mjOBJ_GEOM, "layers_geom");
  const int bvhadr = m->mesh_bvhadr[0];
  const int bvhnum = m->mesh_bvhnum[0];

  // Sweep rotated rays + exact triangle parity vs brute-force _rayMesh.
  const mjtNum* xpos = d->geom_xpos + 3 * gid;
  for (int i = 0; i < 64; ++i) {
    mjtNum a = static_cast<mjtNum>(0.1 * i);
    mjtNum el = static_cast<mjtNum>(-0.8 + 1.6 * ((i * 5) % 13) / 12.0);
    mjtNum pnt[3] = {
        xpos[0] + 8 * mju_cos(a) * mju_cos(el),
        xpos[1] + 8 * mju_sin(a) * mju_cos(el),
        xpos[2] + 8 * mju_sin(el),
    };
    mjtNum vec[3] = {
        (xpos[0] - pnt[0]) + static_cast<mjtNum>(0.3 * std::sin(i * 1.7)),
        (xpos[1] - pnt[1]) + static_cast<mjtNum>(0.3 * std::cos(i * 2.3)),
        (xpos[2] - pnt[2]) + static_cast<mjtNum>(0.2 * std::sin(i * 3.1)),
    };
    mjtNum got = mj_rayMesh(m.get(), d.get(), gid, pnt, vec, nullptr);
    mjtNum ref = _rayMesh(m.get(), d.get(), gid, pnt, vec);
    EXPECT_MJTNUM_EQ(got, ref) << "ray " << i;
  }

  // Locate layer 0 centroid and outward face normal (towards the ray origin,
  // away from the remaining layers).
  const int f0 = m->mesh_faceadr[0];
  const int va = m->mesh_vertadr[0];
  mjtNum wv[3][3];
  for (int i = 0; i < 3; ++i) {
    const float* fv = m->mesh_vert + 3 * (va + m->mesh_face[3 * f0 + i]);
    mjtNum lv[3] = {fv[0], fv[1], fv[2]};
    mju_mulMatVec3(wv[i], d->geom_xmat + 9 * gid, lv);
    mju_addTo3(wv[i], xpos);
  }
  mjtNum e1[3], e2[3], fn[3];
  mju_sub3(e1, wv[1], wv[0]);
  mju_sub3(e2, wv[2], wv[0]);
  mju_cross(fn, e1, e2);
  mju_normalize3(fn);
  mjtNum c0[3] = {(wv[0][0] + wv[1][0] + wv[2][0]) / 3,
                  (wv[0][1] + wv[1][1] + wv[2][1]) / 3,
                  (wv[0][2] + wv[1][2] + wv[2][2]) / 3};
  mjtNum p_mesh[3] = {c0[0] + 2 * fn[0], c0[1] + 2 * fn[1], c0[2] + 2 * fn[2]};
  mjtNum v_mesh[3] = {-fn[0], -fn[1], -fn[2]};

  auto count_active = [&]() {
    int count = 0;
    for (int k = 0; k < bvhnum; ++k) {
      count += d->bvh_active[bvhadr + k] ? 1 : 0;
    }
    return count;
  };

  // Near-child-first inside mesh from the front (layer 0 -> layer 7):
  // layer 0 is hit first and the back layers are pruned.
  std::fill(d->bvh_active, d->bvh_active + m->nbvh, 0);
  mjtNum d_front = mj_rayMesh(m.get(), d.get(), gid, p_mesh, v_mesh, nullptr);
  EXPECT_NEAR(d_front, 2.0, MjTol(1e-12, 1e-5));
  EXPECT_MJTNUM_EQ(d_front, _rayMesh(m.get(), d.get(), gid, p_mesh, v_mesh));
  const int active_front = count_active();
  EXPECT_GT(active_front, 0);
  EXPECT_LT(active_front, bvhnum / 2);

  // Also from the back (layer 7 -> layer 0) so near-child-first works
  // regardless of child order in the BVH.
  std::fill(d->bvh_active, d->bvh_active + m->nbvh, 0);
  mjtNum p_back[3] = {c0[0] - 9 * fn[0], c0[1] - 9 * fn[1], c0[2] - 9 * fn[2]};
  mjtNum d_back = mj_rayMesh(m.get(), d.get(), gid, p_back, fn, nullptr);
  EXPECT_NEAR(d_back, 2.0, MjTol(1e-12, 1e-5));
  EXPECT_MJTNUM_EQ(d_back, _rayMesh(m.get(), d.get(), gid, p_back, fn));
  const int active_back = count_active();
  EXPECT_GT(active_back, 0);
  EXPECT_LT(active_back, bvhnum / 2);
}

TEST_F(RayTest, RayMeshZeroAndTinyDirection) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <body pos="0.5 -0.3 0.2" euler="15 -22 31">
        <geom name="boxg" type="mesh" mesh="box"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  m->vis.global.bvactive = 1;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  const int gid = mj_name2id(m.get(), mjOBJ_GEOM, "boxg");
  const int bvhadr = m->mesh_bvhadr[0];
  const int bvhnum = m->mesh_bvhnum[0];
  // Start strictly inside the mesh root AABB.
  const mjtNum* pnt = d->geom_xpos + 3 * gid;

  // Underflowing, below-threshold, zero, overflowing, infinite, and NaN dirs.
  const mjtNum tiny = sizeof(mjtNum) == sizeof(double)
                          ? static_cast<mjtNum>(1e-165)
                          : static_cast<mjtNum>(1e-23f);
  const mjtNum overflow = sizeof(mjtNum) == sizeof(double)
                              ? static_cast<mjtNum>(1e160)
                              : static_cast<mjtNum>(1e20f);
  const mjtNum below = mjtNum{0.5} * mjMINVAL;
  const mjtNum nan_val = std::numeric_limits<mjtNum>::quiet_NaN();
  const mjtNum inf_val = std::numeric_limits<mjtNum>::infinity();
  const mjtNum bad_dirs[][3] = {
      {0, 0, 0},
      {-mjtNum{0}, -mjtNum{0}, -mjtNum{0}},
      {tiny, 0, 0},
      {tiny, tiny, -tiny},
      {below, 0, 0},
      {nan_val, 0, 0},
      {inf_val, 0, 0},
      {-inf_val, 0, 0},
      {inf_val, -inf_val, 0},
      {overflow, 0, 0},
  };
  for (const auto& vec : bad_dirs) {
    std::fill(d->bvh_active, d->bvh_active + m->nbvh, 0);
    mjtNum nrm[3] = {1, 2, 3};
    mjtNum got = mj_rayMesh(m.get(), d.get(), gid, pnt, vec, nrm);
    EXPECT_FALSE(std::isnan(got));
    EXPECT_EQ(got, mjtNum{-1});
    for (int i = 0; i < 3; ++i) {
      EXPECT_FALSE(std::isnan(nrm[i]));
      EXPECT_EQ(nrm[i], mjtNum{0});
    }
    for (int k = 0; k < bvhnum; ++k) {
      EXPECT_EQ(d->bvh_active[bvhadr + k], 0);
    }
  }

  // Non-finite origins with a valid unit direction on a rotated mesh.
  const mjtNum ok_dir[3] = {1, 0, 0};
  const mjtNum bad_pnts[][3] = {
      {-inf_val, 0, 0}, {inf_val, 0, 0}, {0, -inf_val, 0},
      {nan_val, 0, 0},  {0, nan_val, 0},
  };
  for (const auto& bp : bad_pnts) {
    std::fill(d->bvh_active, d->bvh_active + m->nbvh, 0);
    mjtNum nrm[3] = {1, 2, 3};
    mjtNum got = mj_rayMesh(m.get(), d.get(), gid, bp, ok_dir, nrm);
    EXPECT_FALSE(std::isnan(got));
    EXPECT_EQ(got, mjtNum{-1});
    for (int i = 0; i < 3; ++i) {
      EXPECT_FALSE(std::isnan(nrm[i]));
      EXPECT_EQ(nrm[i], mjtNum{0});
    }
    for (int k = 0; k < bvhnum; ++k) {
      EXPECT_EQ(d->bvh_active[bvhadr + k], 0);
    }
  }

  // Controls: valid unit and large finite (> mjMAXVAL) rays still hit.
  mjtNum nrm[3] = {0, 0, 0};
  mjtNum got = mj_rayMesh(m.get(), d.get(), gid, pnt, ok_dir, nrm);
  EXPECT_GT(got, mjtNum{0});
  EXPECT_MJTNUM_EQ(got, _rayMesh(m.get(), d.get(), gid, pnt, ok_dir));

  const mjtNum big_dir[3] = {mjtNum{1e11}, 0, 0};
  mjtNum big_got = mj_rayMesh(m.get(), d.get(), gid, pnt, big_dir, nrm);
  EXPECT_GT(big_got, mjtNum{0});
  EXPECT_MJTNUM_EQ(big_got, _rayMesh(m.get(), d.get(), gid, pnt, big_dir));
}

TEST_F(RayTest, RayMeshFloatNarrowingPruning) {
  // Double-precision scaling during mjCMesh::Compile writes bvh_aabb at
  // +/-1.00000007, then narrows mesh_vert to float (+/-1.000000119209f), so
  // the x = -1 face protrudes ~4.9e-8 outside bvh_aabb in double precision.
  // "box" tests unpadded root AABB corner-grazing; "plates" is 3-axis
  // symmetric (CoM = 0, diagonal inertia so axes stay aligned) pairing inner
  // x = +/-1 plates (faces 0..3) with wider y = +/-1 plates spanning
  // x in [-1.5, 1.5] (faces 4..7) so rays grazing x = -1 near y = +1 hit
  // the wider y = +1 face first under unpadded BVH order, tightening max_t
  // inside ray_meshTree before testing the x = -1 leaf.
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box" scale="1.00000007 1 1"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
      <mesh name="plates" inertia="shell" scale="1.00000007 1 1"
        vertex="-1 -1 -1  -1  1 -1  -1  1  1  -1 -1  1
                 1 -1 -1   1  1 -1   1  1  1   1 -1  1
                -1.5  1 -1  1.5  1 -1  1.5  1  1 -1.5  1  1
                -1.5 -1 -1  1.5 -1 -1  1.5 -1  1 -1.5 -1  1"
        face="0 1 2  0 2 3  4 6 5  4 7 6
              8 10 9  8 11 10  12 13 14  12 14 15"/>
    </asset>
    <worldbody>
      <geom name="boxg" type="mesh" mesh="box" group="0"/>
      <geom name="platesg" type="mesh" mesh="plates" group="1"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  const int box_gid = mj_name2id(m.get(), mjOBJ_GEOM, "boxg");
  const int plt_gid = mj_name2id(m.get(), mjOBJ_GEOM, "platesg");
  const int box_mid = m->geom_dataid[box_gid];
  const int plt_mid = m->geom_dataid[plt_gid];
  const mjtNum flt_eps = std::numeric_limits<float>::epsilon();

  auto min_x_vert = [&](int mid) {
    const float* v = m->mesh_vert + 3 * m->mesh_vertadr[mid];
    float mv = v[0];
    for (int i = 0; i < m->mesh_vertnum[mid]; ++i) {
      mv = std::min(mv, v[3 * i]);
    }
    return static_cast<mjtNum>(mv);
  };
  auto to_world = [&](int gid, const mjtNum lpnt[3], const mjtNum ldir[3],
                      mjtNum wpnt[3], mjtNum wdir[3]) {
    mju_mulMatVec3(wpnt, d->geom_xmat + 9 * gid, lpnt);
    mju_addTo3(wpnt, d->geom_xpos + 3 * gid);
    mju_mulMatVec3(wdir, d->geom_xmat + 9 * gid, ldir);
  };

  // Identify the constant local axes of faces 0 and 4 in `plates`
  // (inertia eigensolver may permute or sign-flip symmetric principal axes).
  int p_x = 0, p_y = 1;
  {
    const float* vp = m->mesh_vert + 3 * m->mesh_vertadr[plt_mid];
    const float* v0 = vp + 3 * m->mesh_face[3 * m->mesh_faceadr[plt_mid] + 0];
    const float* v1 = vp + 3 * m->mesh_face[3 * m->mesh_faceadr[plt_mid] + 1];
    const float* v2 = vp + 3 * m->mesh_face[3 * m->mesh_faceadr[plt_mid] + 2];
    for (int k = 0; k < 3; ++k) {
      if (v0[k] == v1[k] && v1[k] == v2[k]) p_x = k;
    }
    const float* y0 =
        vp + 3 * m->mesh_face[3 * (m->mesh_faceadr[plt_mid] + 4) + 0];
    const float* y1 =
        vp + 3 * m->mesh_face[3 * (m->mesh_faceadr[plt_mid] + 4) + 1];
    const float* y2 =
        vp + 3 * m->mesh_face[3 * (m->mesh_faceadr[plt_mid] + 4) + 2];
    for (int k = 0; k < 3; ++k) {
      if (y0[k] == y1[k] && y1[k] == y2[k]) p_y = k;
    }
  }
  const float* vp0 =
      m->mesh_vert + 3 * (m->mesh_vertadr[plt_mid] +
                          m->mesh_face[3 * m->mesh_faceadr[plt_mid]]);
  const mjtNum px_val = static_cast<mjtNum>(vp0[p_x]);
  const mjtNum px_sgn = px_val < 0 ? mjtNum{1} : mjtNum{-1};
  const float* vy4 =
      m->mesh_vert + 3 * (m->mesh_vertadr[plt_mid] +
                          m->mesh_face[3 * (m->mesh_faceadr[plt_mid] + 4)]);
  const mjtNum py_val = static_cast<mjtNum>(vy4[p_y]);
  const mjtNum py_sgn = py_val > 0 ? mjtNum{1} : mjtNum{-1};

  // 1) Unmutated box corner-grazing (f64): ray hits x = vx at t = 0.001 before
  // exiting y = +1 at t = 0.003; unpadded slab exits y = +1 before entering
  // bmin_x (~0.0059), reproducing a pre-existing HEAD miss.
  if (sizeof(mjtNum) == sizeof(double)) {
    const mjtNum vx = min_x_vert(box_mid);
    const mjtNum* root = m->bvh_aabb + 6 * m->mesh_bvhadr[box_mid];
    ASSERT_LT(vx, root[0] - root[3]);
    const mjtNum pnt[3] = {vx - mjtNum{1e-8}, mjtNum{0.997}, 0};
    const mjtNum dir[3] = {mjtNum{1e-5}, 1, 0};
    const mjtNum ref = _rayMesh(m.get(), d.get(), box_gid, pnt, dir);
    ASSERT_NEAR(ref, 0.001, 1e-6);
    EXPECT_MJTNUM_EQ(mj_rayMesh(m.get(), d.get(), box_gid, pnt, dir, nullptr),
                     ref);
  }

  // 2) Unmutated intra-mesh oblique pruning (f64): wider y plate hits at
  // t = 0.0125 (< unpadded inner x-leaf slab entry ~0.0149), so ray_meshTree
  // visits the y plate first and tightens max_t = 0.0125 before testing the
  // protruding x-plate leaf whose true hit is t = 0.01.
  if (sizeof(mjtNum) == sizeof(double)) {
    mjtNum lpnt[3] = {0, 0, 0}, ldir[3] = {0, 0, 0};
    lpnt[p_x] = px_val - px_sgn * mjtNum{1e-7};
    lpnt[p_y] = py_val - py_sgn * mjtNum{0.0125};
    ldir[p_x] = px_sgn * mjtNum{1e-5};
    ldir[p_y] = py_sgn;
    mjtNum pnt[3], dir[3];
    to_world(plt_gid, lpnt, ldir, pnt, dir);
    const mjtNum ref = _rayMesh(m.get(), d.get(), plt_gid, pnt, dir);
    ASSERT_NEAR(ref, 0.01, 1e-4);
    EXPECT_MJTNUM_EQ(mj_rayMesh(m.get(), d.get(), plt_gid, pnt, dir, nullptr),
                     ref);

    // Same ray via mj_ray and mj_multiRay (isolating platesg in group 1).
    const mjtByte grp[mjNGROUP] = {0, 1, 0, 0, 0, 0};
    int hit_gid = -1;
    const mjtNum hit_ray =
        mj_ray(m.get(), d.get(), pnt, dir, grp, 1, -1, &hit_gid, nullptr);
    EXPECT_EQ(hit_gid, plt_gid);
    EXPECT_MJTNUM_EQ(hit_ray, ref);
    int mhit = -1;
    mjtNum mdist = -1;
    mj_multiRay(m.get(), d.get(), pnt, dir, grp, 1, -1, &mhit, &mdist, nullptr,
                1, mjMAXVAL);
    EXPECT_EQ(mhit, plt_gid);
    EXPECT_MJTNUM_EQ(mdist, ref);
  }

  // 3) Inward 1-ULP root AABB shift corner-grazing (both f64 and f32): enters
  // x = vx at t ~ 0.00238, exits y = +1 at t = 0.003; unpadded root slab
  // enters at t ~ 0.00358 > 0.003.
  {
    const mjtNum vx = min_x_vert(box_mid);
    mjtNum* root = m->bvh_aabb + 6 * m->mesh_bvhadr[box_mid];
    const mjtNum saved_hx = root[3];
    root[3] = saved_hx - flt_eps;
    const mjtNum pnt[3] = {vx - mjtNum{2} * flt_eps, mjtNum{0.997}, 0};
    const mjtNum dir[3] = {mjtNum{1e-4}, 1, 0};
    const mjtNum ref = _rayMesh(m.get(), d.get(), box_gid, pnt, dir);
    ASSERT_GT(ref, 0);
    ASSERT_LT(ref, mjtNum{0.0029});
    const mjtNum got = mj_rayMesh(m.get(), d.get(), box_gid, pnt, dir, nullptr);
    root[3] = saved_hx;
    EXPECT_MJTNUM_EQ(got, ref);
  }

  // 4) Inward leaf AABB shift with intra-mesh blocker (both f64 and f32):
  // shift faces 0 and 1 (the x plate at px_val) inward by 3*flt_eps (strictly
  // within root-based pad ~6*flt_eps in f64, ~10*flt_eps in f32); wider y plate
  // hits at t = 0.003 while unpadded x-plate leaf enters at t ~ 0.00375
  // (true hit t ~ 0.00272). Without slab padding, ray_meshTree prunes the
  // x-plate leaf and returns the farther y-plate hit t = 0.003.
  {
    const int bvhadr = m->mesh_bvhadr[plt_mid];
    const int bvhnum = m->mesh_bvhnum[plt_mid];
    int leaf0 = -1, leaf1 = -1;
    for (int k = 0; k < bvhnum; ++k) {
      if (m->bvh_nodeid[bvhadr + k] == 0) leaf0 = k;
      if (m->bvh_nodeid[bvhadr + k] == 1) leaf1 = k;
    }
    ASSERT_GE(leaf0, 0);
    ASSERT_GE(leaf1, 0);
    mjtNum* a0 = m->bvh_aabb + 6 * (bvhadr + leaf0);
    mjtNum* a1 = m->bvh_aabb + 6 * (bvhadr + leaf1);
    const mjtNum saved0 = a0[p_x];
    const mjtNum saved1 = a1[p_x];
    a0[p_x] = saved0 + px_sgn * mjtNum{3} * flt_eps;
    a1[p_x] = saved1 + px_sgn * mjtNum{3} * flt_eps;

    mjtNum lpnt[3] = {0, 0, 0}, ldir[3] = {0, 0, 0};
    lpnt[p_x] = px_val - px_sgn * mjtNum{8} * flt_eps;
    lpnt[p_y] = py_val - py_sgn * mjtNum{0.003};
    ldir[p_x] = px_sgn * mjtNum{3.5e-4};
    ldir[p_y] = py_sgn;
    mjtNum pnt[3], dir[3];
    to_world(plt_gid, lpnt, ldir, pnt, dir);
    const mjtNum ref = _rayMesh(m.get(), d.get(), plt_gid, pnt, dir);
    ASSERT_GT(ref, 0);
    ASSERT_LT(ref, mjtNum{0.0029});
    const mjtNum got = mj_rayMesh(m.get(), d.get(), plt_gid, pnt, dir, nullptr);
    a0[p_x] = saved0;
    a1[p_x] = saved1;
    EXPECT_MJTNUM_EQ(got, ref);
  }
}

TEST_F(RayTest, RayTriangleMollerTrumboreEdgeCases) {
  const mjtNum dummy_b0[3] = {0, 1, 0};
  const mjtNum dummy_b1[3] = {0, 0, 1};

  // Front- and back-facing hits (opposite det signs) with and without normal.
  mjtNum v_front[3][3] = {{2, -1, -1}, {2, 1, -1}, {2, 0, 1}};
  mjtNum v_back[3][3] = {{2, -1, -1}, {2, 0, 1}, {2, 1, -1}};
  const mjtNum p0[3] = {0, 0, 0};
  const mjtNum d_pos[3] = {1, 0, 0};
  mjtNum nrm[3] = {9, 9, 9};

  mjtNum t_front = mju_rayTriangle(v_front, p0, d_pos, dummy_b0, dummy_b1, nrm);
  EXPECT_NEAR(t_front, 2.0, MjTol(1e-15, 1e-6));
  EXPECT_THAT(nrm, ElementsAre(MjNear(1, 1e-15, 1e-6), MjNear(0, 1e-15, 1e-6),
                               MjNear(0, 1e-15, 1e-6)));
  EXPECT_NEAR(mju_rayTriangle(v_front, p0, d_pos, dummy_b0, dummy_b1, nullptr),
              2.0, MjTol(1e-15, 1e-6));

  mjtNum t_back = mju_rayTriangle(v_back, p0, d_pos, dummy_b0, dummy_b1, nrm);
  EXPECT_NEAR(t_back, 2.0, MjTol(1e-15, 1e-6));
  EXPECT_THAT(nrm, ElementsAre(MjNear(-1, 1e-15, 1e-6), MjNear(0, 1e-15, 1e-6),
                               MjNear(0, 1e-15, 1e-6)));

  // Origin right on triangle plane (t == 0, never -0.0).
  const mjtNum p_on[3] = {2, 0, 0};
  mjtNum t_zero =
      mju_rayTriangle(v_front, p_on, d_pos, dummy_b0, dummy_b1, nrm);
  EXPECT_EQ(t_zero, 0);
  EXPECT_FALSE(std::signbit(t_zero));

  // Edge and vertex hits vs just-outside misses on all three barycentric
  // bounds.
  const mjtNum p_edge_u[3] = {0, 0, -1};
  const mjtNum p_edge_v[3] = {0, -0.5, 0};
  const mjtNum p_edge_uv[3] = {0, 0.5, 0};
  const mjtNum p_vert[3] = {0, -1, -1};
  EXPECT_NEAR(
      mju_rayTriangle(v_front, p_edge_u, d_pos, dummy_b0, dummy_b1, nullptr),
      2.0, MjTol(1e-15, 1e-6));
  EXPECT_NEAR(
      mju_rayTriangle(v_front, p_edge_v, d_pos, dummy_b0, dummy_b1, nullptr),
      2.0, MjTol(1e-15, 1e-6));
  EXPECT_NEAR(
      mju_rayTriangle(v_front, p_edge_uv, d_pos, dummy_b0, dummy_b1, nullptr),
      2.0, MjTol(1e-15, 1e-6));
  EXPECT_NEAR(
      mju_rayTriangle(v_front, p_vert, d_pos, dummy_b0, dummy_b1, nullptr), 2.0,
      MjTol(1e-15, 1e-6));

  const mjtNum p_out_u[3] = {0, 0, -1.01};
  const mjtNum p_out_v[3] = {0, -0.51, 0};
  const mjtNum p_out_uv[3] = {0, 0.51, 0};
  nrm[0] = 3;
  EXPECT_EQ(mju_rayTriangle(v_front, p_out_u, d_pos, dummy_b0, dummy_b1, nrm),
            -1);
  EXPECT_THAT(nrm, ElementsAre(0, 0, 0));
  EXPECT_EQ(
      mju_rayTriangle(v_front, p_out_v, d_pos, dummy_b0, dummy_b1, nullptr),
      -1);
  EXPECT_EQ(
      mju_rayTriangle(v_front, p_out_uv, d_pos, dummy_b0, dummy_b1, nullptr),
      -1);

  // Behind origin, parallel ray, degenerate triangle.
  const mjtNum d_neg[3] = {-1, 0, 0};
  const mjtNum d_par[3] = {0, 1, 0};
  mjtNum v_deg[3][3] = {{2, 0, 0}, {2, 1, 0}, {2, 2, 0}};
  EXPECT_EQ(mju_rayTriangle(v_front, p0, d_neg, dummy_b0, dummy_b1, nrm), -1);
  EXPECT_THAT(nrm, ElementsAre(0, 0, 0));
  EXPECT_EQ(mju_rayTriangle(v_front, p0, d_par, dummy_b0, dummy_b1, nrm), -1);
  EXPECT_EQ(mju_rayTriangle(v_deg, p0, d_pos, dummy_b0, dummy_b1, nrm), -1);

  // Large direction vector (exercises scaled det_eps = mjMINVAL * ||lvec||).
  const mjtNum d_big[3] = {mjtNum{1e11}, 0, 0};
  mjtNum t_big = mju_rayTriangle(v_front, p0, d_big, dummy_b0, dummy_b1, nrm);
  EXPECT_NEAR(t_big, mjtNum{2e-11}, MjTol(1e-25, 1e-17));
  EXPECT_THAT(nrm, ElementsAre(MjNear(1, 1e-15, 1e-6), MjNear(0, 1e-15, 1e-6),
                               MjNear(0, 1e-15, 1e-6)));

  // Zero, NaN, and Inf directions/origins must cleanly return -1 and zero
  // normal.
  const mjtNum d_zero[3] = {0, 0, 0};
  const mjtNum d_nan[3] = {NAN, 1, 0};
  const mjtNum d_inf[3] = {INFINITY, 0, 0};
  const mjtNum p_nan[3] = {0, NAN, 0};
  nrm[1] = 5;
  EXPECT_EQ(mju_rayTriangle(v_front, p0, d_zero, dummy_b0, dummy_b1, nrm), -1);
  EXPECT_THAT(nrm, ElementsAre(0, 0, 0));
  EXPECT_EQ(mju_rayTriangle(v_front, p0, d_nan, dummy_b0, dummy_b1, nrm), -1);
  EXPECT_EQ(mju_rayTriangle(v_front, p0, d_inf, dummy_b0, dummy_b1, nrm), -1);
  EXPECT_EQ(mju_rayTriangle(v_front, p_nan, d_pos, dummy_b0, dummy_b1, nrm),
            -1);
}

TEST_F(RayTest, RaySkinOrthogonalCullAndParity) {
  // Regular octahedron (6 vertices, 8 faces) translated off-origin.
  const float verts[18] = {
      2.0f, 0.5f,  0.0f, 0.0f, 0.5f, 0.0f, 1.0f, 1.5f, 0.0f,
      1.0f, -0.5f, 0.0f, 1.0f, 0.5f, 1.0f, 1.0f, 0.5f, -1.0f,
  };
  const int faces[24] = {
      0, 2, 4, 2, 1, 4, 1, 3, 4, 3, 0, 4, 2, 0, 5, 1, 2, 5, 3, 1, 5, 0, 3, 5,
  };

  auto ref_skin = [&](const mjtNum pnt[3], const mjtNum vec[3], int* out_vid) {
    const mjtNum b0[3] = {0, 0, 0}, b1[3] = {0, 0, 0};
    mjtNum best = -1;
    *out_vid = -1;
    for (int i = 0; i < 8; ++i) {
      mjtNum v[3][3];
      for (int k = 0; k < 3; ++k) {
        const float* vf = verts + 3 * faces[3 * i + k];
        v[k][0] = vf[0];
        v[k][1] = vf[1];
        v[k][2] = vf[2];
      }
      mjtNum sol = mju_rayTriangle(v, pnt, vec, b0, b1, nullptr);
      if (sol >= 0 && (best < 0 || sol < best)) {
        best = sol;
        mjtNum hitp[3];
        mju_addScl3(hitp, pnt, vec, sol);
        mjtNum d0 = mju_dist3(hitp, v[0]);
        *out_vid = faces[3 * i];
        for (int k = 1; k < 3; ++k) {
          mjtNum dk = mju_dist3(hitp, v[k]);
          if (dk < d0) {
            d0 = dk;
            *out_vid = faces[3 * i + k];
          }
        }
      }
    }
    return best;
  };

  // Exercise all 3 smallest-component axis selections for the orthogonal plane
  // cull, including diagonal far-origin rays (sensitive to non-zero b0 . vec),
  // interior hits, edge/vertex grazes, and misses.
  const mjtNum pnts[][3] = {
      {-2.0, 0.7, 0.2},    // dominant x (|z| smallest)
      {1.2, -3.0, 0.3},    // dominant y (|z| smallest)
      {1.1, 0.4, -3.0},    // dominant z (|x| smallest)
      {0.5, -4.5, -4.5},   // diagonal, |x| smallest (a0=1, a1=2)
      {-4.0, 0.0, -4.5},   // diagonal, |y| smallest (a0=0, a1=2)
      {-4.0, -4.0, -0.5},  // diagonal, |z| smallest (a0=0, a1=1)
      {-2.0, 0.5, 0.0},    // direct vertex hit along +x
      {1.0, 0.5, 3.0},     // direct vertex hit along -z
      {-2.0, 5.0, 5.0},    // complete miss
  };
  const mjtNum vecs[][3] = {
      {1.0, -0.05, -0.04}, {-0.06, 1.0, -0.05}, {-0.03, 0.04, 1.0},
      {0.1, 1.0, 0.9},     {1.0, 0.1, 0.9},     {1.0, 0.9, 0.1},
      {1.0, 0.0, 0.0},     {0.0, 0.0, -1.0},    {1.0, 0.0, 0.0},
  };
  for (int i = 0; i < 9; ++i) {
    int vid = 99, ref_vid = 99;
    mjtNum got = mju_raySkin(8, 6, faces, verts, pnts[i], vecs[i], &vid);
    mjtNum ref = ref_skin(pnts[i], vecs[i], &ref_vid);
    EXPECT_MJTNUM_EQ(got, ref) << "ray index " << i;
    EXPECT_EQ(vid, ref_vid) << "ray index " << i;
  }

  // Empty skin edge case.
  int empty_vid = 7;
  EXPECT_EQ(mju_raySkin(0, 0, faces, verts, pnts[0], vecs[0], &empty_vid), -1);
  EXPECT_EQ(empty_vid, -1);
}

TEST_F(RayTest, RayMeshBranchlessSlabAllOctants) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="octa"
        vertex="1 0 0  -1 0 0  0 1 0  0 -1 0  0 0 1  0 0 -1"/>
    </asset>
    <worldbody>
      <geom name="octa_geom" type="mesh" mesh="octa" pos="0.3 -0.2 0.4" euler="15 -25 35"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());
  mj_forward(m.get(), d.get());

  // Shoot inward from all 8 octants plus axis-aligned +/-0.0 directions.
  const mjtNum dirs[11][3] = {
      {1, 1, 1},    {-1, 1, 1},  {1, -1, 1},   {-1, -1, 1},
      {1, 1, -1},   {-1, 1, -1}, {1, -1, -1},  {-1, -1, -1},
      {1, 0, -0.0}, {0, -1, 0},  {-0.0, 0, 1},
  };
  for (int i = 0; i < 11; ++i) {
    mjtNum pnt[3] = {
        d->geom_xpos[0] - mjtNum{3} * dirs[i][0],
        d->geom_xpos[1] - mjtNum{3} * dirs[i][1],
        d->geom_xpos[2] - mjtNum{3} * dirs[i][2],
    };
    mjtNum nrm[3] = {0, 0, 0};
    mjtNum got = mj_rayMesh(m.get(), d.get(), 0, pnt, dirs[i], nrm);
    mjtNum ref = _rayMesh(m.get(), d.get(), 0, pnt, dirs[i]);
    EXPECT_GT(got, 0) << "octant " << i;
    EXPECT_MJTNUM_EQ(got, ref) << "octant " << i;
    EXPECT_NEAR(mju_norm3(nrm), 1.0, MjTol(1e-14, 1e-6)) << "octant " << i;
  }
}

}  // namespace
}  // namespace mujoco
