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

// Tests for engine/engine_collision_convex.c.

#include "src/engine/engine_collision_convex.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <ccd/vec3.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::NotNull;

static const char* const kFramelessContactPath =
    "engine/testdata/collision_convex/frameless_contact.xml";
static const char* const kFramelessContactHfieldPath =
    "engine/testdata/collision_convex/frameless_contact_hfield.xml";
static const char* const kCylinderBoxPath =
    "engine/testdata/collision_convex/cylinder_box.xml";

using MjcConvexTest = MujocoTest;

TEST_F(MjcConvexTest, FramelessContact) {
  const std::string xml_path = GetTestDataFilePath(kFramelessContactPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  // Loading used to fail with "engine error: xaxis of contact frame undefined".
  EXPECT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mj_deleteModel(model);
}

TEST_F(MjcConvexTest, FramelessContactHfield) {
  const std::string xml_path = GetTestDataFilePath(kFramelessContactHfieldPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  // Loading used to fail with "engine error: xaxis of contact frame undefined".
  EXPECT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mj_deleteModel(model);
}

TEST_F(MjcConvexTest, CylinderBox) {
  const std::string xml_path = GetTestDataFilePath(kCylinderBoxPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << "Failed to load model: " << error;
  mjData* data = mj_makeData(model);

  // with multiCCD enabled, should find 4 contacts
  mj_forward(model, data);
  EXPECT_EQ(data->ncon, 4);

  // with multiCCD disabled, should find 1 contact
  model->opt.disableflags |= mjDSBL_MULTICCD;
  mj_forward(model, data);
  EXPECT_EQ(data->ncon, 1);

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(MjcConvexTest, PlaneConvexMultipleFaces) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="wedge" vertex="1 1 -1 1 -1 -1 -1 -1 -1 -1 1 -1 0 1 1 0 -1 1"/>
    </asset>
    <worldbody>
      <geom type="plane" size="10 10 0.1"/>
      <body pos="0 -2 0">
        <freejoint/>
        <geom type="mesh" mesh="wedge"/>
      </body>
      <body pos="0 2 0.8" euler="-90 0 0">
        <freejoint/>
        <geom type="mesh" mesh="wedge"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());

  // quad bottom has 4 contacts, triangular side has 3 contacts
  EXPECT_EQ(data->ncon, 7);
}

TEST_F(MjcConvexTest, CylinderBoxHorizontal) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="box" size="1 1 1" pos="0 0 0"/>
      <body pos="0 0 1.49">
        <freejoint/>
        <geom type="cylinder" size="0.5 1" euler="90 0 0"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 2);

  model->opt.disableflags |= mjDSBL_MULTICCD;
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 1);
}

TEST_F(MjcConvexTest, CylinderCylinderFaceToFace) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="1 1" pos="0 0 0"/>
      <body pos="0 0 1.99">
        <freejoint/>
        <geom type="cylinder" size="1 1"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 4);

  model->opt.disableflags |= mjDSBL_MULTICCD;
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 1);
}

TEST_F(MjcConvexTest, CylinderCylinderSideToSide) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="1 1" pos="0 0 0" euler="90 0 0"/>
      <body pos="0 0 1.99">
        <freejoint/>
        <geom type="cylinder" size="1 1" euler="90 0 0"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());
  // TODO(kylebayes): support edge-edge cylinder multicontact
  EXPECT_EQ(data->ncon, 1);

  model->opt.disableflags |= mjDSBL_MULTICCD;
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 1);
}

TEST_F(MjcConvexTest, PlaneFittedEllipsoid) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="blob"
        vertex="0 0 .3  .2 0 0  0 .2 0  -.2 0 0  0 -.2 0  0 0 -.3"
        face="0 1 2  0 2 3  0 3 4  0 4 1  5 2 1  5 3 2  5 4 3  5 1 4"/>
    </asset>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom type="ellipsoid" mesh="blob"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // plane vs ellipsoid is a single contact, whether or not it was mesh-fitted
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 1);
}

mjtNum HausdorffDist(const MjModelPtr& m, const MjDataPtr& d,
                     std::string_view name1, std::string_view name2,
                     int nitermax = 50, mjtNum stepsize = 0.5,
                     mjtNum tol = 1e-6) {
  int g1 = mj_name2id(m.get(), mjOBJ_GEOM, std::string(name1).c_str());
  int g2 = mj_name2id(m.get(), mjOBJ_GEOM, std::string(name2).c_str());
  mjCCDObj obj1, obj2;
  mjc_initCCDObj(&obj1, m.get(), d.get(), g1, 0);
  mjc_initCCDObj(&obj2, m.get(), d.get(), g2, 0);
  return mjc_hausdorff(&obj1, &obj2, nitermax, stepsize, tol);
}

int CheckEnclosed(const MjModelPtr& m, const MjDataPtr& d,
                  std::string_view name1, std::string_view name2,
                  int nitermax = 50, mjtNum stepsize = 0.5, mjtNum tol = 1e-6) {
  return HausdorffDist(m, d, name1, name2, nitermax, stepsize, tol) <= 0;
}

TEST_F(MjcConvexTest, IsEnclosedSpheres) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="outer" type="sphere" pos="0 0 0" size="1.0"/>
      <geom name="inner_center" type="sphere" pos="0 0 0" size="0.4"/>
      <geom name="inner_axial" type="sphere" pos="0.59 0 0" size="0.4"/>
      <geom name="protrude_axial" type="sphere" pos="0.61 0 0" size="0.4"/>
      <geom name="inner_diag" type="sphere" pos="0.4 0.4 0.4" size="0.3"/>
      <geom name="protrude_diag" type="sphere" pos="0.42 0.42 0.42" size="0.3"/>
      <geom name="disjoint" type="sphere" pos="3.0 0 0" size="0.2"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // concentric and identical
  EXPECT_NEAR(HausdorffDist(model, data, "inner_center", "outer"), -0.6, 1e-5);
  EXPECT_NEAR(HausdorffDist(model, data, "outer", "inner_center"), 0.6, 1e-5);
  EXPECT_NEAR(HausdorffDist(model, data, "outer", "outer"), 0.0, 1e-5);

  // offset along X axis: 0.59 + 0.4 - 1.0 = -0.01 vs 0.61 + 0.4 - 1.0 = +0.01
  EXPECT_NEAR(HausdorffDist(model, data, "inner_axial", "outer"), -0.01, 1e-5);
  EXPECT_NEAR(HausdorffDist(model, data, "protrude_axial", "outer"), 0.01,
              1e-5);

  // offset along (1,1,1) diagonal:
  // inner_diag: 0.4 * sqrt(3) + 0.3 - 1.0 = -0.00717968 (enclosed)
  // protrude_diag: 0.42 * sqrt(3) + 0.3 - 1.0 = +0.02745626 (protrudes)
  EXPECT_NEAR(HausdorffDist(model, data, "inner_diag", "outer"),
              0.4 * mju_sqrt(3.0) - 0.7, 1e-4);
  EXPECT_NEAR(HausdorffDist(model, data, "protrude_diag", "outer"),
              0.42 * mju_sqrt(3.0) - 0.7, 1e-4);

  // completely separated: 3.0 + 0.2 - 1.0 = 2.2
  EXPECT_NEAR(HausdorffDist(model, data, "disjoint", "outer"), 2.2, 1e-5);
}

TEST_F(MjcConvexTest, IsEnclosedBoxesAndRotations) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="box_outer" type="box" pos="0 0 0" size="1 1 1"/>
      <geom name="box_inner" type="box" pos="0.2 -0.3 0.1" size="0.5 0.5 0.5"/>
      <geom name="box_rotated_fit" type="box" pos="0 0 0" euler="35 25 45" size="0.5 0.5 0.5"/>
      <geom name="box_rotated_poke" type="box" pos="0 0 0" euler="0 0 45" size="0.75 0.75 0.75"/>
      <body pos="1.5 -2.0 0.5" euler="30 45 60">
        <geom name="tilted_outer" type="box" size="1.0 0.8 0.6"/>
        <geom name="tilted_inner" type="box" pos="0.1 0.1 -0.05" euler="15 -20 10" size="0.4 0.3 0.2"/>
        <geom name="tilted_poke" type="box" pos="0.5 0.0 0.0" euler="0 45 0" size="0.5 0.3 0.5"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // closest face of box_inner is along -Y: 0.3 + 0.5 - 1.0 = -0.2
  EXPECT_NEAR(HausdorffDist(model, data, "box_inner", "box_outer"), -0.2, 1e-4);
  EXPECT_GT(HausdorffDist(model, data, "box_outer", "box_inner"), 0.0);
  EXPECT_EQ(CheckEnclosed(model, data, "box_rotated_fit", "box_outer"), 1);

  // corner reaches 0.75 * sqrt(2) = 1.06066 > 1.0 along X/Y faces
  EXPECT_NEAR(HausdorffDist(model, data, "box_rotated_poke", "box_outer"),
              0.75 * mju_sqrt(2.0) - 1.0, 1e-4);

  // arbitrarily rotated outer box container
  EXPECT_EQ(CheckEnclosed(model, data, "tilted_inner", "tilted_outer"), 1);
  EXPECT_EQ(CheckEnclosed(model, data, "tilted_outer", "tilted_inner"), 0);
  EXPECT_EQ(CheckEnclosed(model, data, "tilted_poke", "tilted_outer"), 0);
}

TEST_F(MjcConvexTest, IsEnclosedBoxInSphereCornerProtrusion) {
  // stress test for S^2 hill-climbing: a box centered in a unit sphere has
  // axial extent h < 1.0 (so all 6 k=0 axial checks are negative), but its 8
  // corners sit at distance h * sqrt(3) along the (+/-1, +/-1, +/-1) diagonals
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="sphere" type="sphere" size="1.0"/>
      <geom name="box_in" type="box" size="0.57 0.57 0.57"/>
      <geom name="box_out" type="box" size="0.59 0.59 0.59"/>
      <geom name="box_rot_in" type="box" euler="23 41 17" size="0.57 0.57 0.57"/>
      <geom name="box_rot_out" type="box" euler="23 41 17" size="0.59 0.59 0.59"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // 0.57 * sqrt(3) - 1.0 = -0.01273 < 0 -> enclosed
  EXPECT_NEAR(HausdorffDist(model, data, "box_in", "sphere"),
              0.57 * mju_sqrt(3.0) - 1.0, 1e-4);
  EXPECT_NEAR(HausdorffDist(model, data, "box_rot_in", "sphere"),
              0.57 * mju_sqrt(3.0) - 1.0, 1e-4);

  // 0.59 * sqrt(3) - 1.0 = +0.02191 > 0 -> corners poke out of sphere
  EXPECT_NEAR(HausdorffDist(model, data, "box_out", "sphere"),
              0.59 * mju_sqrt(3.0) - 1.0, 1e-4);
  EXPECT_NEAR(HausdorffDist(model, data, "box_rot_out", "sphere"),
              0.59 * mju_sqrt(3.0) - 1.0, 1e-4);

  // sphere inside box: protrudes by 1.0 - 0.57 = 0.43 along box face normals
  EXPECT_NEAR(HausdorffDist(model, data, "sphere", "box_in"), 0.43, 1e-4);
}

TEST_F(MjcConvexTest, IsEnclosedSmoothAndPolytopeShapes) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="ellipsoid" type="ellipsoid" euler="20 -35 50" size="1.2 0.8 0.6"/>
      <geom name="cap_in" type="capsule" euler="20 -35 50" size="0.2 0.3"/>
      <geom name="cap_out" type="capsule" euler="20 -35 50" size="0.25 0.4"/>
      <geom name="cyl_outer" type="cylinder" euler="15 25 -40" size="1.0 1.0"/>
      <geom name="cyl_inner" type="cylinder" euler="15 25 -40" size="0.7 0.8"/>
      <geom name="box_in_cyl" type="box" euler="15 25 -40" size="0.69 0.69 0.95"/>
      <geom name="box_out_cyl" type="box" euler="15 25 -40" size="0.72 0.72 0.95"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  EXPECT_EQ(CheckEnclosed(model, data, "cap_in", "ellipsoid"), 1);
  EXPECT_NEAR(HausdorffDist(model, data, "cap_out", "ellipsoid"), 0.05, 1e-4);
  EXPECT_NEAR(HausdorffDist(model, data, "cyl_inner", "cyl_outer"), -0.2, 1e-4);
  // Rim of cyl_outer (r=1, z=1) to rim of cyl_inner (r=0.7, z=0.8) has
  // Euclidean Hausdorff distance sqrt(0.3^2 + 0.2^2) = sqrt(0.13)
  EXPECT_NEAR(HausdorffDist(model, data, "cyl_outer", "cyl_inner"),
              mju_sqrt(0.3 * 0.3 + 0.2 * 0.2), 1e-4);

  // box in cylinder: radial corner distance 0.69 * sqrt(2) = 0.9758 < 1.0 vs
  // 0.72 * sqrt(2) = 1.0182 > 1.0
  EXPECT_EQ(CheckEnclosed(model, data, "box_in_cyl", "cyl_outer"), 1);
  EXPECT_NEAR(HausdorffDist(model, data, "box_out_cyl", "cyl_outer"),
              0.72 * mju_sqrt(2.0) - 1.0, 1e-4);
}

TEST_F(MjcConvexTest, IsEnclosedConvexMeshes) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="octa_outer"
            vertex=" 1  0  0  -1  0  0   0  1  0   0 -1  0   0  0  1   0  0 -1"/>
      <mesh name="octa_inner"
            vertex=" 0.8  0  0  -0.8  0  0   0  0.8  0   0 -0.8  0   0  0  0.8   0  0 -0.8"/>
      <mesh name="cube_in_octa"
            vertex="-0.32 -0.32 -0.32   0.32 -0.32 -0.32   0.32  0.32 -0.32  -0.32  0.32 -0.32
                    -0.32 -0.32  0.32   0.32 -0.32  0.32   0.32  0.32  0.32  -0.32  0.32  0.32"/>
      <mesh name="cube_out_octa"
            vertex="-0.35 -0.35 -0.35   0.35 -0.35 -0.35   0.35  0.35 -0.35  -0.35  0.35 -0.35
                    -0.35 -0.35  0.35   0.35 -0.35  0.35   0.35  0.35  0.35  -0.35  0.35  0.35"/>
    </asset>
    <worldbody>
      <geom name="outer" type="mesh" mesh="octa_outer"/>
      <geom name="inner" type="mesh" mesh="octa_inner"/>
      <geom name="cube_in" type="mesh" mesh="cube_in_octa"/>
      <geom name="cube_out" type="mesh" mesh="cube_out_octa"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // octahedron face plane is |x|+|y|+|z| <= 1
  // (face distance 1/sqrt(3) = 0.57735)
  EXPECT_EQ(CheckEnclosed(model, data, "inner", "outer"), 1);
  EXPECT_EQ(CheckEnclosed(model, data, "outer", "inner"), 0);

  // cube with half-side 0.32 has |x|+|y|+|z| = 0.96 < 1.0 (inside octahedron)
  EXPECT_EQ(CheckEnclosed(model, data, "cube_in", "outer"), 1);

  // cube with half-side 0.35 has |x|+|y|+|z| = 1.05 > 1.0 (corners poke through
  // the 8 diagonal faces of the octahedron by (1.05 - 1.0) / sqrt(3))
  EXPECT_NEAR(HausdorffDist(model, data, "cube_out", "outer"),
              0.05 / mju_sqrt(3.0), 1e-4);
}

TEST_F(MjcConvexTest, IsEnclosedDisjointInsideWorldAABB) {
  // verify that non-intersecting objects whose world AABB is strictly inside
  // obj2's world AABB are rejected without needing GJK first.
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="tilted_slab" type="ellipsoid" euler="0 45 0" size="1.0 1.0 0.05"/>
      <geom name="tucked_sphere" type="sphere" pos="-0.35 0 0.35" size="0.05"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  EXPECT_EQ(CheckEnclosed(model, data, "tucked_sphere", "tilted_slab"), 0);
}

TEST_F(MjcConvexTest, IsEnclosedScaleInvariance) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="micro_sphere" type="sphere" size="1e-4"/>
      <geom name="micro_box_in" type="box" size="5.7e-5 5.7e-5 5.7e-5"/>
      <geom name="micro_box_out" type="box" size="5.9e-5 5.9e-5 5.9e-5"/>
      <geom name="macro_sphere" type="sphere" size="1e3"/>
      <geom name="macro_box_in" type="box" size="570 570 570"/>
      <geom name="macro_box_out" type="box" size="590 590 590"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // micro scale (1e-4 m)
  EXPECT_NEAR(HausdorffDist(model, data, "micro_box_in", "micro_sphere"),
              (0.57 * mju_sqrt(3.0) - 1.0) * 1e-4, 1e-8);
  EXPECT_NEAR(HausdorffDist(model, data, "micro_box_out", "micro_sphere"),
              (0.59 * mju_sqrt(3.0) - 1.0) * 1e-4, 1e-8);

  // macro scale (1e3 m)
  EXPECT_NEAR(HausdorffDist(model, data, "macro_box_in", "macro_sphere"),
              (0.57 * mju_sqrt(3.0) - 1.0) * 1e3, 1e-1);
  EXPECT_NEAR(HausdorffDist(model, data, "macro_box_out", "macro_sphere"),
              (0.59 * mju_sqrt(3.0) - 1.0) * 1e3, 1e-1);
}

TEST_F(MjcConvexTest, IsEnclosedSite) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="outer_site" type="box" size="1.0 1.0 1.0" pos="0 0 0"/>
      <site name="inner_site" type="sphere" size="0.8" pos="0.1 0.1 0.1"/>
      <site name="protrude_site" type="sphere" size="0.8" pos="0.3 0 0"/>
      <geom name="inner_geom" type="capsule" size="0.2 0.5" pos="0 0 0"/>
      <geom name="protrude_geom" type="capsule" size="0.2 0.9" pos="0 0 0"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  int outer_s = mj_name2id(model.get(), mjOBJ_SITE, "outer_site");
  int inner_s = mj_name2id(model.get(), mjOBJ_SITE, "inner_site");
  int protrude_s = mj_name2id(model.get(), mjOBJ_SITE, "protrude_site");
  int inner_g = mj_name2id(model.get(), mjOBJ_GEOM, "inner_geom");
  int protrude_g = mj_name2id(model.get(), mjOBJ_GEOM, "protrude_geom");

  mjCCDObj outer_obj, inner_s_obj, protrude_s_obj, inner_g_obj, protrude_g_obj;
  mjc_initCCDObjSite(&outer_obj, model.get(), data.get(), outer_s, 0);
  mjc_initCCDObjSite(&inner_s_obj, model.get(), data.get(), inner_s, 0);
  mjc_initCCDObjSite(&protrude_s_obj, model.get(), data.get(), protrude_s, 0);
  mjc_initCCDObj(&inner_g_obj, model.get(), data.get(), inner_g, 0);
  mjc_initCCDObj(&protrude_g_obj, model.get(), data.get(), protrude_g, 0);

  // inner site is completely inside outer box: max dist along axes is 0.1 + 0.8
  // - 1.0 = -0.1
  EXPECT_NEAR(mjc_hausdorff(&inner_s_obj, &outer_obj, 50, 0.5, 1e-6), -0.1,
              1e-5);

  // protrude site extends to x = 0.3 + 0.8 = 1.1, outer box is 1.0 -> dist =
  // +0.1
  EXPECT_NEAR(mjc_hausdorff(&protrude_s_obj, &outer_obj, 50, 0.5, 1e-6), 0.1,
              1e-5);

  // capsule geom inside site: max z is 0.5 + 0.2 = 0.7, box is 1.0 -> dist =
  // -0.3
  EXPECT_NEAR(mjc_hausdorff(&inner_g_obj, &outer_obj, 50, 0.5, 1e-6), -0.3,
              1e-5);

  // capsule geom protruding: max z is 0.9 + 0.2 = 1.1, box is 1.0 -> dist =
  // +0.1
  EXPECT_NEAR(mjc_hausdorff(&protrude_g_obj, &outer_obj, 50, 0.5, 1e-6), 0.1,
              1e-5);
}

TEST_F(MjcConvexTest, HFieldMarginAndGap) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf" margin="0.02" gap="0.01"/>
      <body pos="0.1 0.1 0.065">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
      <flexcomp name="flex" type="grid" count="2 2 1" spacing="0.2 0.2 0.2"
                pos="-0.2 -0.2 0.065" radius="0.05" dim="2"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // sphere and flex bottoms are at z = 0.065 - 0.05 = 0.015, within margin
  // (0.02)
  int ngeom = 0, nflex = 0;
  for (int i = 0; i < data->ncon; i++) {
    if (data->contact[i].geom[1] >= 0) ngeom++;
    if (data->contact[i].flex[1] >= 0) nflex++;
    EXPECT_NEAR(data->contact[i].dist, 0.015, MjTol(1e-6, 1e-5));
    EXPECT_NEAR(data->contact[i].pos[2], 0.0075, MjTol(1e-6, 1e-5));
  }
  EXPECT_GT(ngeom, 0);
  EXPECT_GT(nflex, 0);
}

TEST_F(MjcConvexTest, HillclimbWarmStartMatchesBruteForce) {
  // 24-vertex 12-gon prism with flat caps and 10 interior vertices so
  // vert_globalid is non-identity; exercises cold start, warm start with
  // grid_idx != meshindex, and back-to-back queries with grid_idx == meshindex.
  std::string verts;
  for (int i = 0; i < 10; ++i) {
    double a = 0.6 * i;
    verts += std::to_string(0.02 * std::cos(a)) + " " +
             std::to_string(0.02 * std::sin(a)) + " 0  ";
  }
  for (int k = 0; k < 12; ++k) {
    double a = 2.0 * mjPI * k / 12.0;
    double x = 0.12 * std::cos(a);
    double y = 0.12 * std::sin(a);
    verts += std::to_string(x) + " " + std::to_string(y) + " -0.08  ";
    verts += std::to_string(x) + " " + std::to_string(y) + " 0.08  ";
  }
  std::string xml = std::string(R"(
  <mujoco>
    <asset>
      <mesh name="p" vertex=")") +
                    verts + R"("/>
    </asset>
    <worldbody>
      <body pos="0.1 -0.2 0.3" euler="15 25 35">
        <freejoint/>
        <geom name="g" type="mesh" mesh="p"/>
      </body>
    </worldbody>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_kinematics(m.get(), d.get());
  mj_comPos(m.get(), d.get());

  int g = mj_name2id(m.get(), mjOBJ_GEOM, "g");
  mjCCDObj obj_warm, obj_cold;
  mjc_initCCDObj(&obj_warm, m.get(), d.get(), g, 0);
  mjc_initCCDObj(&obj_cold, m.get(), d.get(), g, 0);
  ASSERT_THAT(obj_warm.data.mesh.graph, NotNull());

  int mid = m->geom_dataid[g];
  int nvert = m->mesh_vertnum[mid];
  const float* vdata = m->mesh_vert + 3 * m->mesh_vertadr[mid];

  for (int t = 0; t < 40; ++t) {
    mjtNum dir[3];
    // Repeat identical direction on consecutive iterations (t % 5 == 3, 4) to
    // guarantee the grid_idx == imax warm-start branch runs.
    if (t % 5 == 3 || t % 5 == 4) {
      dir[0] = 0;
      dir[1] = 0;
      dir[2] = 1;
    } else {
      double th = 0.73 * t;
      double ph = 1.11 * t;
      dir[0] = std::cos(th) * std::cos(ph);
      dir[1] = std::sin(th) * std::cos(ph);
      dir[2] = std::sin(ph);
    }
    obj_cold.meshindex = -1;
    mjtNum res_warm[3], res_cold[3];
    obj_warm.support(res_warm, &obj_warm, dir);
    obj_cold.support(res_cold, &obj_cold, dir);

    // Non-tied rotated directions produce bit-identical support vertices.
    EXPECT_EQ(obj_warm.meshindex, obj_cold.meshindex);
    EXPECT_EQ(obj_warm.vertindex, obj_cold.vertindex);
    for (int k = 0; k < 3; ++k) {
      EXPECT_EQ(res_warm[k], res_cold[k]);
    }

    // Brute-force maximum projection over all mesh vertices.
    mjtNum best_dot = -1e30;
    for (int v = 0; v < nvert; ++v) {
      mjtNum lv[3] = {vdata[3 * v], vdata[3 * v + 1], vdata[3 * v + 2]};
      mjtNum gv[3];
      mju_mulMatVec3(gv, obj_warm.mat, lv);
      mju_addTo3(gv, obj_warm.pos);
      mjtNum dot = mju_dot3(gv, dir);
      if (dot > best_dot) best_dot = dot;
    }
    EXPECT_EQ(mju_dot3(res_warm, dir), best_dot);
  }
}

TEST_F(MjcConvexTest, SiteCCDObjCenterAndSupport) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="sphere_s" type="sphere" pos="1 2 3" size="0.4"/>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  int sphere_s = mj_name2id(model.get(), mjOBJ_SITE, "sphere_s");

  // valid site sets site id, center returns site_xpos, and libccd support works
  mjCCDObj site_obj;
  mjc_initCCDObjSite(&site_obj, model.get(), data.get(), sphere_s, 0);
  EXPECT_EQ(site_obj.geom, -1);
  EXPECT_EQ(site_obj.site, sphere_s);
  ASSERT_NE(site_obj.support, nullptr);

  mjtNum center[3];
  mjc_center(center, &site_obj);
  EXPECT_MJTNUM_EQ(center[0], 1.0);
  EXPECT_MJTNUM_EQ(center[1], 2.0);
  EXPECT_MJTNUM_EQ(center[2], 3.0);

  ccd_vec3_t dir = {{1, 0, 0}};
  ccd_vec3_t sup;
  mjccd_support(&site_obj, &dir, &sup);
  EXPECT_MJTNUM_EQ(sup.v[0], 1.4);
  EXPECT_MJTNUM_EQ(sup.v[1], 2.0);
  EXPECT_MJTNUM_EQ(sup.v[2], 3.0);
}

TEST_F(MjcConvexTest, HFieldBoxMultiContact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="2 2 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="-0.6 0.6 0.095">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Box rests strictly inside a single hfield triangle: multicontact must
  // produce all 4 corners.
  ASSERT_EQ(data->ncon, 4);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[2].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[3].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].frame[2], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[2].frame[2], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[3].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldTiltedMultiContact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="2 2 0.1 0.1"/>
    </asset>
    <worldbody>
      <body pos="0.3 -0.2 0.5" euler="15 -10 25">
        <geom name="terrain" type="hfield" hfield="hf"/>
      </body>
      <body pos="0.3 -0.2 0.5" euler="15 -10 25">
        <body pos="-0.6 0.6 0.095">
          <joint type="slide" axis="0 0 1"/>
          <geom type="box" size="0.1 0.1 0.1"/>
        </body>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  int g_hf = mj_name2id(model.get(), mjOBJ_GEOM, "terrain");
  const mjtNum* xmat = data->geom_xmat + 9 * g_hf;

  ASSERT_EQ(data->ncon, 4);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[2].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[3].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[0], xmat[2], MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[1], xmat[5], MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], xmat[8], MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[3].frame[0], xmat[2], MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[3].frame[1], xmat[5], MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[3].frame[2], xmat[8], MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldCapsuleMultiContact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="2 2 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="-0.6 0.6 0.045">
        <freejoint/>
        <geom type="capsule" size="0.05 0.15" euler="0 90 0"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Horizontal capsule resting strictly inside a single hfield triangle
  // produces 2 contacts.
  ASSERT_EQ(data->ncon, 2);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldFlatSeamSmoothNormalAndDedup) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="5" ncol="5" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="0 0 0.045">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Sphere sits directly on the interior grid vertex (0, 0) shared by 6 prisms:
  // deduplication collapses all coincident seam hits to 1 exact vertical
  // contact.
  ASSERT_EQ(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[0], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldRuntimeDataMutation) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="0 0 0.095">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);

  // Initially flat at z = 0: sphere bottom at z = 0.045 -> no contact.
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 0);

  // Raise center vertex (row 1, col 1) to z = 0.05 (elevation = 0.5 * 0.1).
  model->hfield_data[1 * 3 + 1] = 0.5f;
  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldConvexRidgeNormalPreserved) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 0.5 0.1"
              elevation="0 1 0  0 1 0  0 1 0"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="0 0 0.545">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Sphere rests on the sharp convex ridge along x = 0 (z = 0.5):
  // exact vertical ridge normal (0, 0, 1) must be preserved.
  ASSERT_EQ(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[0], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldConcaveValleyTwoWalls) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 1.0 0.1"
              elevation="1 0 1  1 0 1  1 0 1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="0 0 0.06">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // 45-degree V-valley along x = 0: sphere at z = 0.06 has distance
  // 0.06/sqrt(2) = 0.04243 to each wall -> dist = 0.04243 - 0.05 = -0.00757 on
  // both walls.
  ASSERT_EQ(data->ncon, 2);
  const mjtNum expected_dist = 0.06 / mju_sqrt(2.0) - 0.05;
  const mjtNum inv_sqrt2 = 1.0 / mju_sqrt(2.0);
  EXPECT_NEAR(data->contact[0].dist, expected_dist, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(data->contact[1].dist, expected_dist, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(mju_abs(data->contact[0].frame[0]), inv_sqrt2, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(data->contact[0].frame[2], inv_sqrt2, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(mju_abs(data->contact[1].frame[0]), inv_sqrt2, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(data->contact[1].frame[2], inv_sqrt2, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(data->contact[0].frame[0] + data->contact[1].frame[0], 0.0,
              MjTol(1e-5, 1e-4));
}

TEST_F(MjcConvexTest, HFieldPerimeterWallAndBottom) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 0.1 0.2"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="1.045 0 -0.1">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
      <body pos="0 0 -0.245">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Contact 0: +X outer perimeter skirt wall at x = 1.0.
  // Contact 1: bottom base face at z = -0.2.
  ASSERT_EQ(data->ncon, 2);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[0], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 0.0, MjTol(1e-6, 1e-5));

  EXPECT_NEAR(data->contact[1].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].frame[0], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].frame[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[1].frame[2], -1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldRotatedAndTranslated) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="5" ncol="5" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf" pos="1 2 3" euler="0 90 0"/>
      <body pos="1.045 2 3">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // HField local +Z is rotated to world +X at x = 1.0.
  ASSERT_EQ(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[0], 1.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 0.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldGeomDistance) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf" pos="0.5 -0.25 0.1"/>
      <body pos="0.5 -0.25 0.17">
        <freejoint/>
        <geom name="ball" type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Sphere bottom at z = 0.12, hfield top at z = 0.10 -> exact clearance +0.02.
  mjtNum fromto[6];
  mjtNum dist = mj_geomDistance(model.get(), data.get(), 0, 1, 1.0, fromto);
  EXPECT_NEAR(dist, 0.02, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(fromto[2], 0.10, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(fromto[5], 0.12, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldLibCCDFallback) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag nativeccd="disable"/>
    </option>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf" pos="0.5 -0.25 0.1"/>
      <body pos="0.75 -0.05 0.145">
        <freejoint/>
        <geom name="ball" type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  ASSERT_GE(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.005, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-5, 1e-4));
}

TEST_F(MjcConvexTest, HFieldBoxStraddlingCoplanarDiagonal) {
  static constexpr char xml[] = R"(
  <mujoco model="hfield_box">
    <asset>
      <hfield name="terrain" nrow="7" ncol="7" size="2 2 0.35 0.15"
              elevation="0.3 0.2 0.1 0.0 0.1 0.2 0.3
                         0.2 0.3 0.2 0.1 0.2 0.3 0.2
                         0.1 0.2 0.4 0.3 0.4 0.2 0.1
                         0.0 0.1 0.3 0.5 0.3 0.1 0.0
                         0.1 0.2 0.4 0.3 0.4 0.2 0.1
                         0.2 0.3 0.2 0.1 0.2 0.3 0.2
                         0.3 0.2 0.1 0.0 0.1 0.2 0.3"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="terrain"/>
      <body name="box" pos="-1.522677207463953 -0.22033049005970881 0.06225335803253635">
        <freejoint/>
        <geom name="box_geom" type="box" size="0.18 0.14 0.10" density="500"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mjtNum xmat[9] = {
      0.27582557074416225,  0.91288194415988488, -0.30094320153565235,
      -0.39958262206363437, 0.39365172759499756, 0.82787199826194557,
      0.87421621048137177,  -0.1080965928618704, 0.47335097332027021};
  mju_mat2Quat(data->qpos + 3, xmat);
  mj_forward(model.get(), data.get());

  // Box deeply penetrates a flat coplanar diagonal in cell (2, 0): both prisms
  // lean across the shared diagonal seam, so the prism containing support(box,
  // -n) must recover the upward top contact (neither mutually rejecting nor
  // projecting onto the prism bottom face).
  ASSERT_GE(data->ncon, 1);
  EXPECT_LT(data->contact[0].dist, -0.2);
  EXPECT_GT(data->contact[0].frame[2], 0.95);
}

TEST_F(MjcConvexTest, HFieldFlatBoxNoBottomProjection) {
  static constexpr char xml[] = R"(
  <mujoco model="hfield_box">
    <asset>
      <hfield name="terrain" nrow="7" ncol="7" size="2 2 0.45 0.15"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="terrain"/>
      <body name="box" pos="-0.37280900998464783 -0.14712976626822702 0.016604375241072028">
        <freejoint/>
        <geom name="box_geom" type="box" size="0.18 0.14 0.10" density="500"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mjtNum xmat[9] = {
      0.96132634457216515,    -0.27541176528981975,   -0.00013700898089753598,
      0.27541176087936398,    0.96132635427519586,    -5.0450825002932784e-05,
      0.00014560509488357391, 1.0765822495441864e-05, 0.99999998934162515};
  mju_mat2Quat(data->qpos + 3, xmat);
  mj_forward(model.get(), data.get());

  // Box penetrates a flat hfield by 8.34 cm across a diagonal seam (hfield
  // bottom at z = -0.15): internal cut-wall projection must choose the top face
  // (+Z), never the prism bottom face (-Z).
  ASSERT_EQ(data->ncon, 8);
  EXPECT_GT(data->contact[0].frame[2], 0.99);
  EXPECT_GT(data->contact[1].frame[2], 0.99);
  EXPECT_GT(data->contact[2].frame[2], 0.99);
  EXPECT_GT(data->contact[3].frame[2], 0.99);
  EXPECT_GT(data->contact[4].frame[2], 0.99);
  EXPECT_GT(data->contact[5].frame[2], 0.99);
  EXPECT_GT(data->contact[6].frame[2], 0.99);
  EXPECT_GT(data->contact[7].frame[2], 0.99);
  EXPECT_NEAR(data->contact[4].dist, -0.0834, MjTol(1e-3, 1e-3));
  EXPECT_NEAR(data->contact[5].dist, -0.0834, MjTol(1e-3, 1e-3));
}

TEST_F(MjcConvexTest, HFieldConvexRidgeNormalConeBound) {
  static constexpr char xml[] = R"(
  <mujoco model="hfield_box">
    <asset>
      <hfield name="terrain" nrow="7" ncol="7" size="2 2 0.35 0.15"
              elevation="0.3 0.2 0.1 0.0 0.1 0.2 0.3
                         0.2 0.3 0.2 0.1 0.2 0.3 0.2
                         0.1 0.2 0.4 0.3 0.4 0.2 0.1
                         0.0 0.1 0.3 0.5 0.3 0.1 0.0
                         0.1 0.2 0.4 0.3 0.4 0.2 0.1
                         0.2 0.3 0.2 0.1 0.2 0.3 0.2
                         0.3 0.2 0.1 0.0 0.1 0.2 0.3"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="terrain"/>
      <body name="box" pos="1.2291534755106039 -1.3018332947965632 0.21112095846018542">
        <freejoint/>
        <geom name="box_geom" type="box" size="0.18 0.14 0.10" density="500"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mjtNum xmat[9] = {
      -0.025591262721486652,  0.98811668901313665,  0.1515602064066835,
      -0.99963606309253816,   -0.02400025874001005, -0.012317830379743544,
      -0.0085339696022078831, -0.15182027688727628, 0.98837127380792467};
  mju_mat2Quat(data->qpos + 3, xmat);
  mj_forward(model.get(), data.get());

  // Box penetrates a gentle (~6 deg) convex peak at (1.333, -1.333): EPA's
  // 81-deg horizontal normal leans far past the neighbor's top face normal and
  // must be projected onto the top face.
  ASSERT_EQ(data->ncon, 1);
  EXPECT_LT(data->contact[0].dist, -0.1);
  EXPECT_GT(data->contact[0].frame[2], 0.95);
}

TEST_F(MjcConvexTest, HFieldNoOppositeFaceProjection) {
  static constexpr char xml[] = R"(
  <mujoco model="hfield_box">
    <asset>
      <hfield name="terrain" nrow="7" ncol="7" size="2 2 0.35 0.15"
              elevation="0.3 0.2 0.1 0.0 0.1 0.2 0.3
                         0.2 0.3 0.2 0.1 0.2 0.3 0.2
                         0.1 0.2 0.4 0.3 0.4 0.2 0.1
                         0.0 0.1 0.3 0.5 0.3 0.1 0.0
                         0.1 0.2 0.4 0.3 0.4 0.2 0.1
                         0.2 0.3 0.2 0.1 0.2 0.3 0.2
                         0.3 0.2 0.1 0.0 0.1 0.2 0.3"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="terrain"/>
      <body name="box" pos="1.290959802878253 1.3394672686806754 0.1732816533039348">
        <freejoint/>
        <geom name="box_geom" type="box" size="0.18 0.14 0.10" density="500"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mjtNum xmat[9] = {
      0.42412264118593529,  -0.90528454058091345, -0.024080818480090055,
      -0.886558646579369,   -0.42048076884575919, 0.19289813168156081,
      -0.18475321758720173, -0.06046340724838381, -0.98092325131739644};
  mju_mat2Quat(data->qpos + 3, xmat);
  mj_forward(model.get(), data.get());

  // Box sits well above the hfield bottom (z = -0.15): projection must never
  // pick the bottom face (-Z) that the box never crosses; all contacts must
  // point upward (+Z).
  ASSERT_EQ(data->ncon, 5);
  for (int i = 0; i < data->ncon; i++) {
    EXPECT_GT(data->contact[i].frame[2], 0.95);
  }
}

TEST_F(MjcConvexTest, HFieldBuriedNearCutWallPushedOutTop) {
  // single cell split by the diagonal y = x into two prisms; flat top at z = 0
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="-0.5 -0.48 -0.05">
        <freejoint/>
        <geom type="sphere" size="0.01"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Sphere is fully buried inside one prism, closer to the diagonal cut wall
  // than to the top face: EPA exits through the cut wall, and the contact must
  // be recovered on the top face (pushing the sphere up) rather than dropped.
  ASSERT_EQ(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.06, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldSlotInsertionBottomContact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size memory="10M"/>
    <option timestep="0.002" gravity="0 0 -9.81">
      <flag multiccd="enable"/>
    </option>
    <asset>
      <hfield name="slot" nrow="13" ncol="41" size="0.020 0.006 0.08 0.02"
              elevation="
                1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1
                1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1"/>
    </asset>
    <worldbody>
      <geom name="socket" type="hfield" hfield="slot"/>
      <body name="peg" pos="0 0 0.042">
        <freejoint/>
        <geom name="peg_geom" type="box" size="0.019 0.005 0.05" mass="0.2"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Box bottom is at z = -0.008 (deeper than its 0.005 half-thickness in y), so
  // EPA exits through internal +/-y cut walls of the 1 mm floor prisms;
  // projection must still recover upward contacts on the slot floor.
  ASSERT_GT(data->ncon, 0);
  EXPECT_NEAR(data->contact[0].dist, -0.008, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-5, 1e-4));
}

TEST_F(MjcConvexTest, HFieldPointyMeshDeepContact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="9" ncol="9" size="1 1 0.2 0.3"/>
      <mesh name="pointy"
            vertex="-.1 -.07 -.05  .1 -.07 -.05  .1 .07 -.05  -.1 .07 -.05
                    -.06 -.04 .06  .06 -.04 .06  .06 .04 .06  -.06 .04 .06
                    0 0 -.08"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="-0.018365817432462128 -0.39639541515912646 0.078349176842597804"
            quat="0.11216143314766064 0.24399635536152969 -0.056156242695631568 0.96162990172459906">
        <freejoint/>
        <geom type="mesh" mesh="pointy"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Pointy mesh vertex penetrates ~17.3 mm below the flat hfield while EPA
  // exits an internal diagonal cut wall with ~2 mm depth: projection must not
  // drop it.
  ASSERT_GT(data->ncon, 0);
  EXPECT_NEAR(data->contact[0].dist, -0.0173, MjTol(1e-3, 1e-3));
  EXPECT_NEAR(data->contact[0].frame[2], 1.0, MjTol(1e-6, 1e-5));
}

TEST_F(MjcConvexTest, HFieldUnderneathBottomNotPulledUp) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="11" ncol="11" size="0.5 0.5 0.1 0.2"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="0.02 0.02 -0.22">
        <freejoint/>
        <geom type="sphere" size="0.025"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Sphere centered below the bottom plane (-0.2) poking 5 mm upward into the
  // base must be pushed downward (-Z), never pulled upward through the terrain.
  ASSERT_GT(data->ncon, 0);
  for (int i = 0; i < data->ncon; i++) {
    EXPECT_LT(data->contact[i].frame[2], -0.99);
    EXPECT_NEAR(data->contact[i].dist, -0.005, MjTol(1e-6, 1e-5));
  }
}

TEST_F(MjcConvexTest, HFieldFlatVsPlaneRandomPoses) {
  static constexpr const char* kGeomSpecs[] = {
      R"(<geom type="sphere" size="0.05"/>)",
      R"(<geom type="box" size="0.08 0.05 0.03"/>)",
      R"(<geom type="capsule" size="0.03 0.08"/>)",
      R"(<geom type="cylinder" size="0.04 0.07"/>)",
      R"(<geom type="ellipsoid" size="0.07 0.04 0.025"/>)",
      R"(<geom type="mesh" mesh="pointy"/>)",
  };
  static constexpr mjtNum kTolerances[] = {1e-6, 1e-3};

  for (const char* geom_xml : kGeomSpecs) {
    std::string hf_xml =
        R"(<mujoco>
             <asset>
               <hfield name="hf" nrow="9" ncol="9" size="1 1 0.2 0.3"/>
               <mesh name="pointy"
                     vertex="-.1 -.07 -.05  .1 -.07 -.05  .1 .07 -.05  -.1 .07 -.05
                             -.06 -.04 .06  .06 -.04 .06  .06 .04 .06  -.06 .04 .06
                             0 0 -.08"/>
             </asset>
             <worldbody>
               <geom type="hfield" hfield="hf"/>
               <body><freejoint/>)" +
        std::string(geom_xml) +
        R"(</body>
             </worldbody>
           </mujoco>)";
    std::string pl_xml =
        R"(<mujoco>
             <asset>
               <mesh name="pointy"
                     vertex="-.1 -.07 -.05  .1 -.07 -.05  .1 .07 -.05  -.1 .07 -.05
                             -.06 -.04 .06  .06 -.04 .06  .06 .04 .06  -.06 .04 .06
                             0 0 -.08"/>
             </asset>
             <worldbody>
               <geom type="plane" size="2 2 0.1"/>
               <body><freejoint/>)" +
        std::string(geom_xml) +
        R"(</body>
             </worldbody>
           </mujoco>)";

    MjModelPtr m_hf = LoadModelFromString(hf_xml);
    MjModelPtr m_pl = LoadModelFromString(pl_xml);
    ASSERT_THAT(m_hf, NotNull());
    ASSERT_THAT(m_pl, NotNull());
    MjDataPtr d_hf = MakeData(m_hf);
    MjDataPtr d_pl = MakeData(m_pl);

    for (mjtNum ccd_tol : kTolerances) {
      m_hf->opt.ccd_tolerance = ccd_tol;
      m_pl->opt.ccd_tolerance = ccd_tol;
      std::mt19937 rng(42);
      std::uniform_real_distribution<double> xy_dist(-0.5, 0.5);
      std::uniform_real_distribution<double> z_dist(-0.04, 0.12);
      std::normal_distribution<double> norm_dist(0.0, 1.0);

      for (int trial = 0; trial < 200; trial++) {
        mjtNum qpos[7];
        qpos[0] = xy_dist(rng);
        qpos[1] = xy_dist(rng);
        qpos[2] = z_dist(rng);
        mjtNum qn = 0;
        for (int k = 0; k < 4; k++) {
          qpos[3 + k] = norm_dist(rng);
          qn += qpos[3 + k] * qpos[3 + k];
        }
        qn = mju_sqrt(qn);
        for (int k = 0; k < 4; k++) {
          qpos[3 + k] /= qn;
        }

        mju_copy(d_hf->qpos, qpos, 7);
        mju_copy(d_pl->qpos, qpos, 7);
        mj_forward(m_hf.get(), d_hf.get());
        mj_forward(m_pl.get(), d_pl.get());

        mjtNum pl_min_dist = 1.0;
        for (int i = 0; i < d_pl->ncon; i++) {
          pl_min_dist = mju_min(pl_min_dist, d_pl->contact[i].dist);
        }
        if (pl_min_dist < -1e-4) {
          ASSERT_GT(d_hf->ncon, 0)
              << "Missed contact for " << geom_xml << " tol=" << ccd_tol
              << " trial=" << trial << " pl_dist=" << pl_min_dist;
          mjtNum hf_min_dist = 1.0;
          for (int i = 0; i < d_hf->ncon; i++) {
            hf_min_dist = mju_min(hf_min_dist, d_hf->contact[i].dist);
            // allow ~8 deg for multicontact face-face alignment on pointy
            // meshes
            EXPECT_GT(d_hf->contact[i].frame[2], 0.99)
                << "Tilted normal for " << geom_xml << " tol=" << ccd_tol
                << " trial=" << trial;
          }
          // allow ~0.5 mm for multicontact face/capsule alignment tolerance
          // (~4.5 deg)
          EXPECT_NEAR(hf_min_dist, pl_min_dist,
                      mju_max(MjTol(5e-4, 1e-3), 5.0 * ccd_tol))
              << "Depth mismatch for " << geom_xml << " tol=" << ccd_tol
              << " trial=" << trial;
        }
      }
    }
  }
}

TEST_F(MjcConvexTest, HFieldLargeMarginCliffNoPlateauProjection) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="0.5 0.5 0.1 0.2"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf" margin="0.2"/>
      <body pos="0.62 0 0.08">
        <freejoint/>
        <geom type="sphere" size="0.05" margin="0.2"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // Sphere is 12 cm laterally outside the x = 0.5 cliff edge and 8 cm above
  // the top face: true distance to cliff edge is sqrt(0.12^2 + 0.08^2) - 0.05
  // = +0.09422 (within margin 0.2), with diagonal outward normal. Must not be
  // projected onto the infinite top plane (which would give dist = +0.03, +Z).
  ASSERT_EQ(data->ncon, 1);
  mjtNum expected_dist = mju_sqrt(0.12 * 0.12 + 0.08 * 0.08) - 0.05;
  EXPECT_NEAR(data->contact[0].dist, expected_dist, MjTol(1e-5, 1e-4));
  EXPECT_GT(data->contact[0].frame[0], 0.8);
  EXPECT_LT(data->contact[0].frame[2], 0.6);
}

TEST_F(MjcConvexTest, HFieldSteepStepNoDeepLateralContact) {
  static constexpr struct {
    const char* xml;
    mjtNum expected_min_dist;
  } kShallowCases[] = {
      {R"(
      <mujoco>
        <option gravity="0 0 0" timestep="0.002"/>
        <asset>
          <hfield name="h" nrow="2" ncol="3" size="0.01 0.005 0.08170526325702666 0.05"
                  elevation="0.0 1.0 0.9672054046914733  0.0 1.0 0.9672054046914733"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="h" solref="0.004 1"/>
          <body pos="-0.03178721362964487 -0.05639624196666729 0.10875525933560659"
                quat="0.9974496160442857 -0.002908575389932469 0.06032518054219775 -0.03803519731587859">
            <freejoint/>
            <geom type="box" size="0.0913 0.0656 0.023" mass="1" solref="0.004 1"/>
          </body>
        </worldbody>
      </mujoco>)",
       -5.42e-5},
      {R"(
      <mujoco>
        <option gravity="0 0 0" timestep="0.002"/>
        <asset>
          <hfield name="h" nrow="3" ncol="2" size="0.005 0.01 0.07770526260137557 0.05667949169874192"
                  elevation="0.0 0.034482763084188794  1.0 1.0  0.9655172512981973 0.9655172512981973"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="h" solref="0.004 1"/>
          <body pos="0.00801783032067549 0.0021761581295583476 0.13823997542468486"
                quat="0.3977589210463837 -0.5961415712732975 0.30731081993172404 0.6260695869316044">
            <freejoint/>
            <geom type="box" size="0.05942 0.0235 0.015" mass="1" solref="0.004 1"/>
          </body>
        </worldbody>
      </mujoco>)",
       -7.53e-5},
  };

  // Issue #4230: a box resting on top of a steep heightfield step must not
  // receive a deep lateral contact from projecting across the steep prism's
  // internal vertical cut wall onto the neighboring plateau.
  for (const auto& tc : kShallowCases) {
    for (int disable_flags : {0, static_cast<int>(mjDSBL_MULTICCD)}) {
      MjModelPtr model = LoadModelFromString(tc.xml);
      ASSERT_THAT(model, NotNull());
      model->opt.disableflags = disable_flags;
      MjDataPtr data = MakeData(model);
      mj_forward(model.get(), data.get());
      ASSERT_GT(data->ncon, 0);
      mjtNum min_dist = 0;
      for (int i = 0; i < data->ncon; i++) {
        min_dist = mju_min(min_dist, data->contact[i].dist);
        EXPECT_GT(data->contact[i].frame[2], 0.95);
      }
      EXPECT_NEAR(min_dist, tc.expected_min_dist, MjTol(1e-6, 1e-6));
    }
  }

  // Deeper step penetration (fallback straddle-probe and multicontact clipping
  // regimes, plus nonzero margin): must still produce no -X cliff contacts.
  static constexpr const char* kFallbackCases[] = {
      // 9 mm step penetration where plateau overhang <= DEPTH_RATIO_MAX * depth
      R"(
      <mujoco>
        <option gravity="0 0 0" timestep="0.002"/>
        <asset>
          <hfield name="h" nrow="2" ncol="3" size="0.01 0.005 0.08170526325702666 0.05"
                  elevation="0.0 1.0 0.9672054046914733  0.0 1.0 0.9672054046914733"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="h" solref="0.004 1"/>
          <body pos="-0.03178721362964487 -0.05639624196666729 0.09975525933560659"
                quat="0.9974496160442857 -0.002908575389932469 0.06032518054219775 -0.03803519731587859">
            <freejoint/>
            <geom type="box" size="0.0615 0.0656 0.023" mass="1" solref="0.004 1"/>
          </body>
        </worldbody>
      </mujoco>)",
      // 1 mm step penetration with ccd_tolerance=1e-4 (fallback 1 + multiccd)
      R"(
      <mujoco>
        <option gravity="0 0 0" timestep="0.002" ccd_tolerance="1e-4"/>
        <asset>
          <hfield name="h" nrow="2" ncol="3" size="0.01 0.005 0.08170526325702666 0.05"
                  elevation="0.0 1.0 0.9672054046914733  0.0 1.0 0.9672054046914733"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="h" solref="0.004 1"/>
          <body pos="-0.03178721362964487 -0.05639624196666729 0.10775525933560659"
                quat="0.9974496160442857 -0.002908575389932469 0.06032518054219775 -0.03803519731587859">
            <freejoint/>
            <geom type="box" size="0.0371 0.0656 0.023" mass="1" solref="0.004 1"/>
          </body>
        </worldbody>
      </mujoco>)",
      // Large shape margin exceeding cell width
      R"(
      <mujoco>
        <option gravity="0 0 0" timestep="0.002"/>
        <asset>
          <hfield name="h" nrow="2" ncol="3" size="0.01 0.005 0.08170526325702666 0.05"
                  elevation="0.0 1.0 0.9672054046914733  0.0 1.0 0.9672054046914733"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="h" margin="0.1"/>
          <body pos="-0.03178721362964487 -0.05639624196666729 0.10875525933560659"
                quat="0.9974496160442857 -0.002908575389932469 0.06032518054219775 -0.03803519731587859">
            <freejoint/>
            <geom type="box" size="0.0913 0.0656 0.023" mass="1" margin="0.1"/>
          </body>
        </worldbody>
      </mujoco>)",
      // Sphere buried under plateau grazing internal vertical cliff cut wall
      R"(
      <mujoco>
        <option gravity="0 0 0"/>
        <asset>
          <hfield name="h" nrow="2" ncol="3" size="0.02 0.02 0.08170526325702666 0.05"
                  elevation="0.0 1.0 1.0  0.0 1.0 1.0"/>
        </asset>
        <worldbody>
          <geom type="hfield" hfield="h"/>
          <body pos="0.0195 0.0 0.045">
            <freejoint/>
            <geom type="sphere" size="0.020"/>
          </body>
        </worldbody>
      </mujoco>)",
  };

  for (const char* xml : kFallbackCases) {
    for (int disable_flags : {0, static_cast<int>(mjDSBL_MULTICCD)}) {
      MjModelPtr model = LoadModelFromString(xml);
      ASSERT_THAT(model, NotNull());
      model->opt.disableflags = disable_flags;
      MjDataPtr data = MakeData(model);
      mj_forward(model.get(), data.get());
      ASSERT_GT(data->ncon, 0);
      for (int i = 0; i < data->ncon; i++) {
        // No contact may push strongly in -X from the steep cliff face
        // (except at sub-millimetre depth <= 1e-4).
        if (data->contact[i].frame[0] < -0.5) {
          EXPECT_GT(data->contact[i].dist, -1e-4);
        }
      }
    }
  }
}

TEST_F(MjcConvexTest, HFieldIdentityMatchesGeneral) {
  // mjc_center identity fast path vs general matrix multiply, plus rotated mat.
  mjCCDObj obj = {};
  obj.geom = -1;
  obj.site = -1;
  obj.geom_type = mjGEOM_HFIELD;
  const mjtNum prism[18] = {
      mjtNum(-0.3), mjtNum(-0.2), mjtNum(-0.1), mjtNum(0.4),  mjtNum(-0.2),
      mjtNum(-0.1), mjtNum(-0.3), mjtNum(0.5),  mjtNum(-0.1), mjtNum(-0.3),
      mjtNum(-0.2), mjtNum(0.07), mjtNum(0.4),  mjtNum(-0.2), mjtNum(0.23),
      mjtNum(-0.3), mjtNum(0.5),  mjtNum(0.31),
  };
  mju_copy(obj.data.hfield.prism, prism, 18);
  obj.pos[0] = mjtNum(0.25);
  obj.pos[1] = mjtNum(-0.35);
  obj.pos[2] = mjtNum(0.15);
  obj.mat[0] = obj.mat[4] = obj.mat[8] = 1;

  mjtNum lcen[3] = {0, 0, 0};
  for (int i = 0; i < 6; ++i) {
    mju_addTo3(lcen, prism + 3 * i);
  }
  mju_scl3(lcen, lcen, static_cast<mjtNum>(1.0 / 6.0));

  mjtNum got[3], ref[3];
  mjc_center(got, &obj);
  mju_mulMatVec3(ref, obj.mat, lcen);
  mju_addTo3(ref, obj.pos);
  for (int k = 0; k < 3; ++k) {
    EXPECT_EQ(got[k], ref[k]);
  }

  mjtNum qn[4] = {mjtNum(0.8), mjtNum(0.3), mjtNum(-0.4), mjtNum(0.331662479)};
  mju_normalize4(qn);
  mju_quat2Mat(obj.mat, qn);
  mjc_center(got, &obj);
  mju_mulMatVec3(ref, obj.mat, lcen);
  mju_addTo3(ref, obj.pos);
  for (int k = 0; k < 3; ++k) {
    EXPECT_EQ(got[k], ref[k]);
  }

  // mjc_initHFieldPrism -> mjc_prismSupportIdentity vs mjc_prismSupport via
  // public mj_collision against a strictly orthogonal 180-deg-Z mirror.
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="0.5 0.4 0.3 0.1"
              elevation="0.0 0.8 0.4 1.0"/>
    </asset>
    <worldbody>
      <geom name="g_id" type="hfield" hfield="hf" pos="0.2 -0.3 0.1"
            contype="1" conaffinity="1"/>
      <geom name="g_rot" type="hfield" hfield="hf" pos="-0.2 0.3 0.1"
            quat="0 0 0 1" contype="2" conaffinity="2"/>
      <body name="b_id" pos="-0.05 -0.05 0.32">
        <freejoint/>
        <geom type="capsule" size="0.06 0.08" contype="1" conaffinity="1"/>
      </body>
      <body name="b_rot" pos="0.05 0.05 0.32">
        <freejoint/>
        <geom type="capsule" size="0.06 0.08" contype="2" conaffinity="2"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m, NotNull());
  MjDataPtr d = MakeData(m);
  mj_kinematics(m.get(), d.get());
  mj_collision(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);
  int g_id = mj_name2id(m.get(), mjOBJ_GEOM, "g_id");
  const mjContact& c_id =
      (d->contact[0].geom[0] == g_id) ? d->contact[0] : d->contact[1];
  const mjContact& c_rot =
      (d->contact[0].geom[0] == g_id) ? d->contact[1] : d->contact[0];
  EXPECT_EQ(c_id.dist, c_rot.dist);
  EXPECT_EQ(c_id.pos[0], -c_rot.pos[0]);
  EXPECT_EQ(c_id.pos[1], -c_rot.pos[1]);
  EXPECT_EQ(c_id.pos[2], c_rot.pos[2]);
  EXPECT_EQ(c_id.frame[0], -c_rot.frame[0]);
  EXPECT_EQ(c_id.frame[1], -c_rot.frame[1]);
  EXPECT_EQ(c_id.frame[2], c_rot.frame[2]);
}

mjContact SingleForwardContact(const char* xml) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(model, NotNull()) << error;
  if (!model) return {};
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  EXPECT_EQ(data->ncon, 1);
  return data->ncon > 0 ? data->contact[0] : mjContact{};
}

// Verify outward unit normal n at point p satisfies the ellipsoid KKT
// condition: q_i = s_i^2 * n_i / ||s .* n|| lies on the surface with (p - q)
// parallel to n (same sign outside, opposite inside).
void ExpectEllipsoidNormalKkt(const mjtNum s[3], const mjtNum p[3],
                              const mjtNum n[3], bool outside, mjtNum tol) {
  mjtNum q2 = (p[0] / s[0]) * (p[0] / s[0]) + (p[1] / s[1]) * (p[1] / s[1]) +
              (p[2] / s[2]) * (p[2] / s[2]);
  if (outside) {
    ASSERT_GT(q2, 1.0);
  } else {
    ASSERT_LT(q2, 1.0);
  }
  mjtNum sn = mju_sqrt(s[0] * s[0] * n[0] * n[0] + s[1] * s[1] * n[1] * n[1] +
                       s[2] * s[2] * n[2] * n[2]);
  mjtNum q[3] = {s[0] * s[0] * n[0] / sn, s[1] * s[1] * n[1] / sn,
                 s[2] * s[2] * n[2] / sn};
  mjtNum diff[3];
  mju_sub3(diff, p, q);
  mjtNum diff_norm = mju_norm3(diff);
  ASSERT_GT(diff_norm, 0);
  mjtNum dot = mju_dot3(diff, n);
  if (outside) {
    EXPECT_GT(dot, 0);
  } else {
    EXPECT_LT(dot, 0);
  }
  mjtNum cross[3];
  mju_cross(cross, diff, n);
  EXPECT_LT(mju_norm3(cross) / diff_norm, tol);
}

TEST_F(MjcConvexTest, FlexCylinderCapNormal) {
  // Cap contacts deeper than the 5% length guard used to turn sideways when
  // dst_flat > dst_round/4 under the inverted ratio test.
  static constexpr char cap_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="1.0 0.1"/>
      <flexcomp name="cap" type="direct" dim="2" radius="0.002" mass="1"
                point="0.69 0.67 0.08  0.695 0.665 0.08  0.695 0.675 0.08"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjContact c = SingleForwardContact(cap_xml);
  mjtNum dst_flat = mju_abs(static_cast<mjtNum>(0.1) - mju_abs(c.pos[2]));
  mjtNum dst_round = mju_abs(static_cast<mjtNum>(1.0) - mju_norm(c.pos, 2));
  EXPECT_LT(mju_abs(c.pos[2]), static_cast<mjtNum>(0.95 * 0.1));
  EXPECT_GT(dst_flat, dst_round / 4);
  EXPECT_LT(dst_flat, dst_round);
  EXPECT_NEAR(c.frame[0], 0.0, MjTol(5e-5, 5e-5));
  EXPECT_NEAR(c.frame[1], 0.0, MjTol(5e-5, 5e-5));
  EXPECT_NEAR(c.frame[2], 1.0, MjTol(1e-9, 1e-6));

  // Near-axis cap contact on a tall cylinder preserves the +Z cap normal.
  static constexpr char axis_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="0.2 1.0"/>
      <flexcomp name="axis" type="direct" dim="2" radius="0.001" mass="1"
                point="-0.001 -0.001 0.85  0.001 -0.001 0.85  0 0.001 0.85"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  c = SingleForwardContact(axis_xml);
  dst_flat = mju_abs(static_cast<mjtNum>(1.0) - mju_abs(c.pos[2]));
  dst_round = mju_abs(static_cast<mjtNum>(0.2) - mju_norm(c.pos, 2));
  EXPECT_LT(mju_abs(c.pos[2]), static_cast<mjtNum>(0.95));
  EXPECT_GT(dst_flat, dst_round / 4);
  EXPECT_LT(dst_flat, dst_round);
  EXPECT_NEAR(c.frame[0], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(c.frame[1], 0.0, MjTol(1e-6, 1e-5));
  EXPECT_NEAR(c.frame[2], 1.0, MjTol(1e-12, 1e-6));
}

TEST_F(MjcConvexTest, FlexCylinderCapRimNormal) {
  // Helper that asserts the contact midpoint lies inside the cylinder position
  // region where mjc_fixNormal considers snapping to the round wall
  // (|pos1[2]| <= 0.95*hl and dst_flat >= 4*dst_round).
  auto check_in_region = [](const char* xml, int cyl_geom, mjtNum pos1[3],
                            mjContact* out) {
    char error[1024];
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model, NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mj_forward(model.get(), data.get());
    ASSERT_EQ(data->ncon, 1);
    *out = data->contact[0];
    mjtNum dif[3];
    mju_sub3(dif, out->pos, data->geom_xpos + 3 * cyl_geom);
    mju_mulMatTVec3(pos1, data->geom_xmat + 9 * cyl_geom, dif);
    const mjtNum* size = model->geom_size + 3 * cyl_geom;
    mjtNum r = mju_norm(pos1, 2);
    mjtNum dst_flat = mju_abs(size[1] - mju_abs(pos1[2]));
    mjtNum dst_round = mju_abs(size[0] - r);
    EXPECT_LT(mju_abs(pos1[2]), static_cast<mjtNum>(0.95) * size[1]);
    EXPECT_GE(dst_flat, 4 * dst_round);
  };

  // Bottom cap-rim contact deeper than 0.1*hl on a flat 2D flex triangle keeps
  // the vertical -Z normal (with and without margin).
  static constexpr char kRimTemplate[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="0.06 0.04" pos="0 0 0.04"
        euler="0 0.01 0" margin="%.2g"/>
      <flexcomp name="t" type="direct" dim="2" radius="0.005" mass="1"
        point="-0.2 -0.2 0  0.2 -0.2 0  0 0.2 0" element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  for (double margin : {0.0, 0.01}) {
    SCOPED_TRACE(margin);
    char xml[512];
    std::snprintf(xml, sizeof(xml), kRimTemplate, margin);
    mjtNum pos1[3];
    mjContact c;
    ASSERT_NO_FATAL_FAILURE(check_in_region(xml, 0, pos1, &c));
    EXPECT_LT(c.dist, static_cast<mjtNum>(-0.004));
    EXPECT_NEAR(c.frame[0], 0.0, MjTol(1e-6, 1e-6));
    EXPECT_NEAR(c.frame[1], 0.0, MjTol(2e-6, 2e-6));
    EXPECT_NEAR(c.frame[2], -1.0, MjTol(1e-12, 1e-6));
  }

  // Asymmetric tilted top-cap rim contact (~10 deg tilt, so dst_flat/dst_round
  // is ~cot(10 deg) > 4) keeps the +Z normal.
  static constexpr char tilted_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="0.09 0.025" euler="6 -8 0"/>
      <flexcomp name="t" type="direct" dim="2" radius="0.004" mass="1"
        point="-0.25 -0.25 0.039  0.25 -0.25 0.039  0 0.25 0.039"
        element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  {
    mjtNum pos1[3];
    mjContact c;
    ASSERT_NO_FATAL_FAILURE(check_in_region(tilted_xml, 0, pos1, &c));
    EXPECT_LT(c.dist, static_cast<mjtNum>(-0.004));
    EXPECT_NEAR(c.frame[0], 0.0, MjTol(4e-6, 4e-6));
    EXPECT_NEAR(c.frame[1], 0.0, MjTol(2e-6, 2e-6));
    EXPECT_NEAR(c.frame[2], 1.0, MjTol(1e-12, 1e-6));
  }

  // Deep side contact (-dist > 2*R) whose midpoint crosses the cylinder axis
  // keeps the -X normal instead of flipping 180 deg to +X.
  static constexpr char deep_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="0.02 0.5"/>
      <flexcomp name="t" type="direct" dim="2" radius="0.03" mass="1"
        point="-0.005 -0.2 -0.2  -0.005 0.2 -0.2  -0.005 0 0.2"
        element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  {
    mjtNum pos1[3];
    mjContact c;
    ASSERT_NO_FATAL_FAILURE(check_in_region(deep_xml, 0, pos1, &c));
    EXPECT_GT(pos1[0], 0.0);
    EXPECT_NEAR(c.dist, -0.045, MjTol(3e-7, 3e-7));
    EXPECT_NEAR(c.frame[0], -1.0, MjTol(1e-12, 1e-6));
    EXPECT_NEAR(c.frame[1], 0.0, MjTol(2e-6, 2e-6));
    EXPECT_NEAR(c.frame[2], 0.0, MjTol(2e-7, 1e-6));
  }

  // Control: under libccd, a cylinder as g2 hit on its round wall by g1's flat
  // cap still receives the reversed analytic radial normal.
  static constexpr char g2_side_xml[] = R"(
  <mujoco>
    <option>
      <flag nativeccd="disable" multiccd="disable"/>
    </option>
    <worldbody>
      <geom type="cylinder" size="0.05 0.05" pos="0.086 0.065 0.01"
        zaxis="-0.8 -0.6 0"/>
      <body>
        <freejoint/>
        <geom type="cylinder" size="0.06 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  {
    mjtNum pos1[3];
    mjContact c;
    ASSERT_NO_FATAL_FAILURE(check_in_region(g2_side_xml, 1, pos1, &c));
    EXPECT_EQ(c.geom[1], 1);
    mjtNum r = mju_norm(pos1, 2);
    EXPECT_NEAR(c.frame[0], -pos1[0] / r, MjTol(1e-12, 1e-6));
    EXPECT_NEAR(c.frame[1], -pos1[1] / r, MjTol(1e-12, 1e-6));
    EXPECT_NEAR(c.frame[2], 0.0, MjTol(1e-12, 1e-6));
  }
}

TEST_F(MjcConvexTest, FlexCylinderSideNormal) {
  // Round-wall contact at least 4x closer to the side wall gets the analytic XY
  // radial normal.
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="cylinder" size="1.0 0.1"/>
      <flexcomp name="side" type="direct" dim="2" radius="0.002" mass="1"
                point="0.594 0.792 0  0.594 0.792 0.01  0.606 0.808 0"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjContact c = SingleForwardContact(xml);
  mjtNum r = mju_norm(c.pos, 2);
  mjtNum dst_flat = mju_abs(static_cast<mjtNum>(0.1) - mju_abs(c.pos[2]));
  mjtNum dst_round = mju_abs(static_cast<mjtNum>(1.0) - r);
  EXPECT_GE(dst_flat, 4 * dst_round);
  EXPECT_NEAR(c.frame[0], c.pos[0] / r, MjTol(1e-12, 1e-6));
  EXPECT_NEAR(c.frame[1], c.pos[1] / r, MjTol(1e-12, 1e-6));
  EXPECT_NEAR(c.frame[2], 0.0, MjTol(1e-12, 1e-6));
}

TEST_F(MjcConvexTest, FlexEllipsoidOutsideScaleInvariance) {
  // Outside ellipsoid normal projection used to exit early at small scales.
  static constexpr char kTemplate[] = R"(
  <mujoco>
    <option ccd_tolerance="%.12g"/>
    <worldbody>
      <geom type="ellipsoid" size="%.12g %.12g %.12g" margin="%.12g"/>
      <flexcomp name="fl" type="direct" dim="2" radius="%.12g" mass="1"
                point="%.12g %.12g 0  %.12g %.12g %.12g  %.12g %.12g %.12g"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  mjtNum ref_n[3] = {0, 0, 0};
  bool have_ref = false;
  for (double s : {1.0, 1e-2, 1e-3, 1e-4, 1e2}) {
    SCOPED_TRACE(s);
    char xml[1024];
    std::snprintf(xml, sizeof(xml), kTemplate, 1e-6 * s, s, 0.3 * s, 0.3 * s,
                  0.5 * s, 0.05 * s, 0.8 * s, 0.5 * s, 0.85 * s, 0.55 * s,
                  -0.02 * s, 0.85 * s, 0.55 * s, 0.02 * s);
    mjContact c = SingleForwardContact(xml);
    const mjtNum size[3] = {static_cast<mjtNum>(s),
                            static_cast<mjtNum>(0.3 * s),
                            static_cast<mjtNum>(0.3 * s)};
    ExpectEllipsoidNormalKkt(size, c.pos, c.frame, /*outside=*/true,
                             MjTol(1e-9, 1e-5));
    if (!have_ref) {
      mju_copy3(ref_n, c.frame);
      have_ref = true;
    } else {
      EXPECT_NEAR(c.frame[0], ref_n[0], MjTol(1e-12, 5e-3));
      EXPECT_NEAR(c.frame[1], ref_n[1], MjTol(1e-12, 5e-3));
      EXPECT_NEAR(c.frame[2], ref_n[2], MjTol(1e-12, 5e-3));
    }
  }

  // Strong aspect ratio (1000:1) used to stall even at unit max semi-axis.
  static constexpr char thin_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="ellipsoid" size="1 0.001 0.001" margin="0.005"/>
      <flexcomp name="fl" type="direct" dim="2" radius="0.0005" mass="1"
                point="0.99 0.002 -0.0002  0.99 0.002 0.0002  0.991 0.0025 0"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjContact c = SingleForwardContact(thin_xml);
  const mjtNum thin_size[3] = {1, static_cast<mjtNum>(0.001),
                               static_cast<mjtNum>(0.001)};
  ExpectEllipsoidNormalKkt(thin_size, c.pos, c.frame, /*outside=*/true,
                           MjTol(5e-5, 1e-3));
}

TEST_F(MjcConvexTest, FlexEllipsoidInsideScaleInvariance) {
  // Inside ray-projection SQP used to bail out at large scales (S >= 1e8).
  static constexpr char kTemplate[] = R"(
  <mujoco>
    <option ccd_tolerance="%.12g"/>
    <worldbody>
      <geom type="ellipsoid" size="%.12g %.12g %.12g"/>
      <flexcomp name="fl" type="direct" dim="2" radius="%.12g" mass="1"
                point="%.12g %.12g %.12g  %.12g %.12g %.12g  %.12g %.12g %.12g"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  mjtNum ref_n[3] = {0, 0, 0};
  bool have_ref = false;
  for (double s : {1.0, 1e-4, 1e4, 1e8}) {
    SCOPED_TRACE(s);
    char xml[1024];
    std::snprintf(xml, sizeof(xml), kTemplate, 1e-6 * s, s, 0.4 * s, 0.3 * s,
                  0.005 * s, 0.6 * s, 0.2 * s, 0.1 * s, 0.65 * s, 0.2 * s,
                  0.1 * s, 0.6 * s, 0.22 * s, 0.12 * s);
    mjContact c = SingleForwardContact(xml);
    const mjtNum size[3] = {static_cast<mjtNum>(s),
                            static_cast<mjtNum>(0.4 * s),
                            static_cast<mjtNum>(0.3 * s)};
    ExpectEllipsoidNormalKkt(size, c.pos, c.frame, /*outside=*/false,
                             MjTol(5e-6, 5e-5));
    if (!have_ref) {
      mju_copy3(ref_n, c.frame);
      have_ref = true;
    } else {
      EXPECT_NEAR(c.frame[0], ref_n[0], MjTol(1e-12, 2e-2));
      EXPECT_NEAR(c.frame[1], ref_n[1], MjTol(1e-12, 2e-2));
      EXPECT_NEAR(c.frame[2], ref_n[2], MjTol(1e-12, 2e-2));
    }
  }
}

TEST_F(MjcConvexTest, BoxBoxConvexMulticcdDisabledLargeMesh) {
  // Unrelated 200-gon prism makes m->npolygonmax much larger than box scratch.
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag multiccd="disable"/>
    </option>
    <asset>
      <mesh name="disk" builtin="cone" params="200 1" scale="0.5 0.5 0.1"/>
    </asset>
    <worldbody>
      <geom name="b1" type="box" size="1 1 1" pos="0 0 0"/>
      <body pos="0 0 1.8" euler="0 0 45">
        <freejoint/>
        <geom name="b2" type="box" size="1 1 1"/>
      </body>
      <geom name="unused" type="mesh" mesh="disk" pos="100 0 0"
            contype="0" conaffinity="0"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  ASSERT_GE(model->npolygonmax, 200);
  MjDataPtr data = MakeData(model);

  // Direct mjc_Convex path (stack-allocated per-call buffer).
  mj_kinematics(model.get(), data.get());
  mjPreContact precon[mjMAXCONPAIR];
  int g1 = mj_name2id(model.get(), mjOBJ_GEOM, "b1");
  int g2 = mj_name2id(model.get(), mjOBJ_GEOM, "b2");
  int ncon = mjc_Convex(model.get(), data.get(), precon, g1, g2, 0);
  EXPECT_EQ(ncon, 8);
  for (int i = 0; i < ncon; ++i) {
    EXPECT_NEAR(precon[i].dist, -0.2, MjTol(1e-7, 1e-5));
  }

  // Batched mj_collision path with scoped box-box collider override.
  struct ScopedCollisionFunc {
    mjfCollision prev;
    explicit ScopedCollisionFunc(mjfCollision fn)
        : prev(mjCOLLISIONFUNC[mjGEOM_BOX][mjGEOM_BOX]) {
      mjCOLLISIONFUNC[mjGEOM_BOX][mjGEOM_BOX] = fn;
    }
    ~ScopedCollisionFunc() { mjCOLLISIONFUNC[mjGEOM_BOX][mjGEOM_BOX] = prev; }
  };
  {
    ScopedCollisionFunc guard(mjc_Convex);
    mj_collision(model.get(), data.get());
  }
  ASSERT_EQ(data->ncon, 8);
  for (int i = 0; i < data->ncon; ++i) {
    EXPECT_NEAR(data->contact[i].dist, -0.2, MjTol(1e-7, 1e-5));
  }
}

TEST_F(MjcConvexTest, HausdorffLargeRadius) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="small" size="1"/>
      <geom name="small_offset" pos="100 0 0" size="1"/>
      <geom name="huge" size="2e10"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_kinematics(model.get(), data.get());

  mjCCDObj obj_small, obj_offset, obj_huge;
  mjc_initCCDObj(&obj_small, model.get(), data.get(),
                 mj_name2id(model.get(), mjOBJ_GEOM, "small"), 0);
  mjc_initCCDObj(&obj_offset, model.get(), data.get(),
                 mj_name2id(model.get(), mjOBJ_GEOM, "small_offset"), 0);
  mjc_initCCDObj(&obj_huge, model.get(), data.get(),
                 mj_name2id(model.get(), mjOBJ_GEOM, "huge"), 0);

  // Radius exceeds mjMAXVAL (1e10): k == 0 must initialize best_val/best_x.
  mjtNum dist = mjc_hausdorff(&obj_small, &obj_huge, 10, 0.5, 1e-6);
  EXPECT_LT(dist, static_cast<mjtNum>(-mjMAXVAL));
  EXPECT_NEAR(dist, static_cast<mjtNum>(1.0 - 2e10), MjTol(1.0, 1e4));

  // Offset sphere triggers gradient stepping with tight tolerance.
  mjtNum dist_off = mjc_hausdorff(&obj_offset, &obj_huge, 10, 0.5, 1e-12);
  EXPECT_LT(dist_off, static_cast<mjtNum>(-mjMAXVAL));
  EXPECT_NEAR(dist_off, static_cast<mjtNum>(101.0 - 2e10), MjTol(1.0, 1e4));
}

TEST_F(MjcConvexTest, PlaneEllipsoidStaleDataId) {
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="
        -1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
        -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <body pos="0 0 0.3">
        <freejoint/>
        <geom name="ell" type="ellipsoid" size="0.2 0.3 0.4"/>
      </body>
      <geom type="mesh" mesh="cube" pos="10 0 0" contype="0" conaffinity="0"/>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  int ell = mj_name2id(model.get(), mjOBJ_GEOM, "ell");
  model->geom_dataid[ell] = 0;

  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->ncon, 1);
  EXPECT_NEAR(data->contact[0].dist, -0.1, MjTol(1e-7, 1e-5));
}

// Area of a convex coplanar quadrilateral given vertices in arbitrary order.
mjtNum ConvexQuadArea(const mjtNum* p0, const mjtNum* p1, const mjtNum* p2,
                      const mjtNum* p3) {
  auto pair_cross = [](const mjtNum* a, const mjtNum* b, const mjtNum* c,
                       const mjtNum* d) {
    mjtNum u[3], v[3], cr[3];
    mju_sub3(u, a, b);
    mju_sub3(v, c, d);
    mju_cross(cr, u, v);
    return mju_norm3(cr);
  };
  mjtNum m = pair_cross(p0, p1, p2, p3);
  m = mju_max(m, pair_cross(p0, p2, p1, p3));
  m = mju_max(m, pair_cross(p0, p3, p1, p2));
  return static_cast<mjtNum>(0.5) * m;
}

TEST_F(MjcConvexTest, PlaneConvexTiltedPolygonPruning) {
  // 16-gon prism tilted 1 deg: z = 0.205 puts 7 vertices below the plane
  // (pruned to 4); z = 0.214 puts 3 below the plane (n <= 4 early exit).
  static constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="prism" builtin="cone" params="16 1" scale="1 1 0.2"/>
    </asset>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <body pos="0 0 0.205" euler="1 0 0">
        <freejoint/>
        <geom type="mesh" mesh="prism"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  MjDataPtr data = MakeData(model);

  struct Case {
    mjtNum z;
    int expected_ncon;
  };
  for (const Case& c : {Case{static_cast<mjtNum>(0.205), 4},
                        Case{static_cast<mjtNum>(0.214), 3}}) {
    SCOPED_TRACE(c.expected_ncon);
    data->qpos[2] = c.z;
    mj_forward(model.get(), data.get());

    ASSERT_EQ(data->ncon, c.expected_ncon);
    for (int i = 0; i < data->ncon; ++i) {
      EXPECT_LE(data->contact[i].dist, 0);
      EXPECT_NEAR(data->contact[i].frame[2], 1.0, MjTol(1e-12, 1e-6));
      for (int j = i + 1; j < data->ncon; ++j) {
        EXPECT_GT(mju_dist3(data->contact[i].pos, data->contact[j].pos), 0.1);
      }
    }
  }
}

TEST_F(MjcConvexTest, PlaneConvexRoundedSquareMaxArea) {
  // 40-vertex rounded unit square mesh across vertex shifts on a flat plane;
  // anchored hull4f retains area > 0.88.
  static constexpr std::string_view kPrefix = R"(
  <mujoco>
    <asset>
      <mesh name="rsq" vertex=")";
  static constexpr std::string_view kSuffix = R"("/>
    </asset>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <body pos="0 0 0.09">
        <freejoint/>
        <geom type="mesh" mesh="rsq"/>
      </body>
    </worldbody>
  </mujoco>)";

  const double r = 0.05;
  struct Corner {
    double cx, cy, a0, a1;
  };
  const Corner corners[4] = {
      {1 - r, 1 - r, 0, mjPI / 2},
      {r, 1 - r, mjPI / 2, mjPI},
      {r, r, mjPI, 3 * mjPI / 2},
      {1 - r, r, 3 * mjPI / 2, 2 * mjPI},
  };
  std::vector<double> vx, vy;
  for (const auto& c : corners) {
    for (int k = 0; k < 10; ++k) {
      double th = c.a0 + (c.a1 - c.a0) * k / 9.0;
      vx.push_back(c.cx + r * std::cos(th) - 0.5);
      vy.push_back(c.cy + r * std::sin(th) - 0.5);
    }
  }
  for (int shift : {0, 3, 7, 15, 29}) {
    SCOPED_TRACE(shift);
    std::string vstr;
    for (int i = 0; i < 40; ++i) {
      int k = (i + shift) % 40;
      vstr += std::to_string(vx[k]) + " " + std::to_string(vy[k]) + " -0.1 ";
      vstr += std::to_string(vx[k]) + " " + std::to_string(vy[k]) + " 0.1 ";
    }
    std::string xml;
    xml.reserve(kPrefix.size() + vstr.size() + kSuffix.size());
    xml.append(kPrefix).append(vstr).append(kSuffix);
    MjModelPtr model = LoadModelFromString(xml.c_str());
    ASSERT_THAT(model, NotNull());
    MjDataPtr data = MakeData(model);
    mj_forward(model.get(), data.get());
    ASSERT_EQ(data->ncon, 4);
    mjtNum area = ConvexQuadArea(data->contact[0].pos, data->contact[1].pos,
                                 data->contact[2].pos, data->contact[3].pos);
    EXPECT_GT(area, static_cast<mjtNum>(0.88));
  }
}

}  // namespace
}  // namespace mujoco
