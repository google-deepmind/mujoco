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

// Tests for engine/engine_collision_driver.c.

#include "src/engine/engine_collision_convex.h"
#include "src/engine/engine_collision_driver.h"
#include "src/engine/engine_collision_gjk.h"
#include "src/engine/engine_collision_nonconvex.h"
#include "src/engine/engine_core_util.h"
#include "src/engine/engine_memory.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using MjCollisionTest = MujocoTest;
using GeomPair = std::pair<std::string, std::string>;
using ::testing::AllOf;
using ::testing::Each;
using ::testing::ElementsAre;
using ::testing::IsEmpty;
using ::testing::Not;
using ::testing::NotNull;

// Returns a sorted list of pairs of colliding geom names, where each pair of
// geom names is sorted.
static std::vector<GeomPair> colliding_pairs(const mjModel* model,
                                             const mjData* data) {
  std::vector<GeomPair> result;
  for (int i = 0; i < data->ncon; i++) {
    std::string geom1 = mj_id2name(model, mjOBJ_GEOM, data->contact[i].geom[0]);
    std::string geom2 = mj_id2name(model, mjOBJ_GEOM, data->contact[i].geom[1]);
    result.push_back(GeomPair(std::min(geom1, geom2), std::max(geom1, geom2)));
  }
  std::sort(result.begin(), result.end());
  return result;
}

TEST_F(MjCollisionTest, AllCollisions) {
  static const char* const kModelFilePath = "engine/testdata/collisions.xml";
  const std::string xml_path = GetTestDataFilePath(kModelFilePath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjData* data = mj_makeData(model);

  // mjCOL_ALL is the default
  mj_fwdPosition(model, data);
  EXPECT_THAT(colliding_pairs(model, data),
              ElementsAre(GeomPair("box", "sphere_collides"),
                          GeomPair("box", "sphere_predefined")));

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(MjCollisionTest, EmptyModel) {
  char error[1024];
  MjModelPtr model = LoadModelFromString("<mujoco/>", error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_fwdPosition(model.get(), data.get());
  EXPECT_THAT(colliding_pairs(model.get(), data.get()), IsEmpty());
}

TEST_F(MjCollisionTest, ContactCount) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom type="plane" size="5 5 .01"/>
      </body>
      <body pos="0 0 0.9">
        <freejoint/>
        <geom type="sphere" size="1" pos="-1 -1 0"/>
        <geom type="sphere" size="1" pos="-1  1 0"/>
        <geom type="sphere" size="1" pos=" 1 -1 0"/>
        <geom type="sphere" size="1" pos=" 1  1 0"/>
        <geom type="sphere" size="1" pos="-2 -2 0"/>
        <geom type="sphere" size="1" pos="-2  2 0"/>
        <geom type="sphere" size="1" pos=" 2 -2 0"/>
        <geom type="sphere" size="1" pos=" 2  2 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_forward(m.get(), d.get());

  // there are 8 spheres, all touching the floor
  EXPECT_EQ(d->ncon, 8);
}

TEST_F(MjCollisionTest, InGapContactsMultiGeomBody) {
  // In-gap contacts survive mid-phase BVH pruning. Both bodies
  // have a "far" geom that pulls the BVH root box away, so detecting the A-B
  // pair requires the descent filter to account for gap (body_margin).
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 1">
        <freejoint/>
        <geom name="A" type="box" size=".005 .01 .3" pos="-.015 0 0" gap=".004"/>
        <geom name="far1" type="box" size=".005 .01 .3" pos="-.2 0 0"/>
      </body>
      <body pos="0 0 1">
        <freejoint/>
        <geom name="B" type="box" size=".005 .01 .3" pos="-.0022 0 0" gap=".004"/>
        <geom name="far2" type="box" size=".005 .01 .3" pos=".1 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_forward(m.get(), d.get());

  // geoms A and B are separated by 2.8mm, within the 8mm combined gap:
  // inactive contacts are expected
  EXPECT_GT(d->ncon, 0);
  for (int i = 0; i < d->ncon; i++) {
    EXPECT_GT(d->contact[i].dist, 0);
    EXPECT_LT(d->contact[i].dist, 0.008);
    EXPECT_EQ(d->contact[i].efc_address, -1);
  }
}

TEST_F(MjCollisionTest, MidphaseDescendsLargerTree) {
  // The small body sits inside the large body's root box but touches neither
  // leaf. Descending the larger tree first prunes immediately, so the small
  // body's children are never tested. The inertial offset makes BVH center ==
  // size, which zeroes the area if (center, size) is mistaken for (min, max).
  static constexpr char xml[] = R"(
  <mujoco>
    <visual>
      <global bvactive="true"/>
    </visual>
    <worldbody>
      <body>
        <freejoint/>
        <inertial pos="-1.1 -.1 -.1" mass="1" diaginertia="1 1 1"/>
        <geom type="box" size=".1 .1 .1" pos="-1 0 0"/>
        <geom type="box" size=".1 .1 .1" pos="1 0 0"/>
      </body>
      <body>
        <freejoint/>
        <geom type="box" size=".02 .02 .02" pos="-.05 0 0"/>
        <geom type="box" size=".02 .02 .02" pos=".05 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());

  // only the two root nodes are active
  int bvhadr = m->body_bvhadr[2];
  EXPECT_TRUE(d->bvh_active[m->body_bvhadr[1]]);
  EXPECT_TRUE(d->bvh_active[bvhadr]);
  for (int i = 1; i < m->body_bvhnum[2]; i++) {
    EXPECT_FALSE(d->bvh_active[bvhadr + i]);
  }
}

TEST_F(MjCollisionTest, FilterParent) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 0">
        <freejoint/>
        <geom name="colliding1" size="1" pos="0 0 100"/>
        <body>
          <geom size="1"/>
          <body>
            <joint axis="1 0 0"/>
            <geom size="1" pos="0 0 50"/>
            <body>
              <geom name="colliding2" size="1" pos="0 0 99.5"/>
            </body>
          </body>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_fwdPosition(m.get(), d.get());

  // there should be zero contacts, because colliding1 and colliding2 are in
  // bodies that have a parent-child relationship, through welds
  EXPECT_EQ(d->ncon, 0);

  // when this filtering is disabled, the geoms should collide
  m->opt.disableflags |= mjDSBL_FILTERPARENT;
  mj_fwdPosition(m.get(), d.get());

  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("colliding1", "colliding2")));
}

TEST_F(MjCollisionTest, FilterParentDoesntAffectWorldBody) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="colliding1" size="1" pos="0 0 100"/>
      <body pos="0 0 0">
        <joint axis="1 0 0"/>
        <geom name="colliding2" size="1" pos="0 0 99.5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_fwdPosition(m.get(), d.get());

  // even though colliding1 and colliding2 are have a parent-child relationship,
  // they collide because colliding1 is in <worldbody>
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("colliding1", "colliding2")));
}

TEST_F(MjCollisionTest, FilterStaticFlex) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 .1"/>
      <body name="static">
        <geom name="static" size=".1"/>
      </body>
      <body name="rigid">
        <flexcomp name="rigid" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2" rigid="true"/>
      </body>
      <body name="mocap" mocap="true" pos=".05 .05 .001">
        <flexcomp name="mocap" type="grid" count="3 3 1" spacing=".1 .1 .1" dim="2" rigid="true"/>
      </body>
      <body name="ball" pos="0 0 .09">
        <freejoint/>
        <geom name="ball" size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_forward(m.get(), d.get());

  // the floor, the static geom and the two flexes overlap but have no dofs:
  // they collide only with the ball
  int ball = mj_name2id(m.get(), mjOBJ_GEOM, "ball");
  int nflexcon[2] = {0, 0};
  for (int i = 0; i < d->ncon; i++) {
    const mjContact& con = d->contact[i];
    EXPECT_TRUE(con.geom[0] == ball || con.geom[1] == ball);
    if (con.flex[1] >= 0) {
      nflexcon[con.flex[1]]++;
    }
  }
  EXPECT_GT(nflexcon[0], 0);
  EXPECT_GT(nflexcon[1], 0);
}

TEST_F(MjCollisionTest, FilterStaticFlexSelfCollision) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="a" pos="-1 0 0"/>
      <body name="b" pos="1 0 0"/>
      <body name="c" pos="0 -1 .01"/>
      <body name="d" pos="0 1 .01"/>
      <body pos="0 0 1">
        <freejoint/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="rope" dim="1" radius=".01" body="a b c d" element="0 1 2 3">
        <edge stiffness="1"/>
      </flex>
    </deformable>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_forward(m.get(), d.get());

  // the two elements of the flex cross, but its vertices are in static bodies
  EXPECT_EQ(d->ncon, 0);
}

TEST_F(MjCollisionTest, TestOBB) {
  mjtNum bvh1[6] = {-1, -1, -1, 1, 1, 1};
  mjtNum bvh2[6] = {-1, -1, -1, 1, 1, 1};
  mjtNum pos1[3] = {0, 0, 0};
  mjtNum mat1[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  mjtNum pos2[3] = {1.71, 1.71, 0};  // just a little more than 1+sqrt(2)/2
  mjtNum mat2[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

  EXPECT_THAT(
      mj_collideOBB(bvh1, bvh2, pos1, mat1, pos2, mat2, 0, NULL, NULL, 0),
      true);

  // rotate by 45 degrees
  mat2[0] = 1. / mju_sqrt(2.);
  mat2[1] = -1. / mju_sqrt(2.);
  mat2[3] = 1. / mju_sqrt(2.);
  mat2[4] = 1. / mju_sqrt(2.);

  EXPECT_THAT(
      mj_collideOBB(bvh1, bvh2, pos1, mat1, pos2, mat2, 0, NULL, NULL, 0),
      false);
}

TEST_F(MjCollisionTest, TestOBBMatchesReference) {
  // Reference 6-axis SAT implementation matching the original Gottschalk logic.
  // Returns -1 if close to the separating boundary (ill-conditioned).
  auto ref_obb = [](const mjtNum aabb1[6], const mjtNum aabb2[6],
                    const mjtNum xpos1[3], const mjtNum xmat1[9],
                    const mjtNum xpos2[3], const mjtNum xmat2[9], mjtNum margin,
                    mjtNum eps) -> int {
    bool inf1[3] = {aabb1[3] >= mjMAXVAL, aabb1[4] >= mjMAXVAL,
                    aabb1[5] >= mjMAXVAL};
    bool inf2[3] = {aabb2[3] >= mjMAXVAL, aabb2[4] >= mjMAXVAL,
                    aabb2[5] >= mjMAXVAL};
    if ((inf1[0] && inf1[1] && inf1[2]) || (inf2[0] && inf2[1] && inf2[2])) {
      return 1;
    }
    const mjtNum* aabb[2] = {aabb1, aabb2};
    const mjtNum* xmat[2] = {xmat1, xmat2};
    const mjtNum* xpos[2] = {xpos1, xpos2};
    bool infinite[2] = {inf1[0] || inf1[1] || inf1[2],
                        inf2[0] || inf2[1] || inf2[2]};
    double xc[2][3], n[2][3][3];
    for (int i = 0; i < 2; ++i) {
      for (int r = 0; r < 3; ++r) {
        double v = xmat[i]
                       ? (static_cast<double>(xmat[i][3 * r + 0]) * aabb[i][0] +
                          static_cast<double>(xmat[i][3 * r + 1]) * aabb[i][1] +
                          static_cast<double>(xmat[i][3 * r + 2]) * aabb[i][2])
                       : static_cast<double>(aabb[i][r]);
        xc[i][r] = v + (xpos[i] ? static_cast<double>(xpos[i][r]) : 0.0);
        for (int c = 0; c < 3; ++c) {
          n[i][r][c] = xmat[i] ? static_cast<double>(xmat[i][3 * c + r])
                               : (r == c ? 1.0 : 0.0);
        }
      }
    }
    auto dot = [](const double a[3], const double b[3]) {
      return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    bool near_boundary = false;
    for (int j = 0; j < 2; ++j) {
      if (infinite[1 - j]) continue;
      for (int k = 0; k < 3; ++k) {
        double proj[2], rad[2];
        for (int i = 0; i < 2; ++i) {
          proj[i] = dot(xc[i], n[j][k]);
          rad[i] = std::abs(aabb[i][3] * dot(n[i][0], n[j][k])) +
                   std::abs(aabb[i][4] * dot(n[i][1], n[j][k])) +
                   std::abs(aabb[i][5] * dot(n[i][2], n[j][k]));
        }
        double diff = std::abs(proj[1] - proj[0]) - (rad[0] + rad[1] + margin);
        if (std::abs(diff) < eps) {
          near_boundary = true;
        }
        if (diff > eps) {
          return 0;
        }
      }
    }
    return near_boundary ? -1 : 1;
  };

  std::uint64_t state = 0x123456789abcdefULL;
  auto unif = [&state]() -> mjtNum {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    double u = static_cast<double>(state >> 11) / 9007199254740992.0;
    return static_cast<mjtNum>(2.0 * u - 1.0);
  };
  auto rand_mat = [&unif](mjtNum mat[9]) {
    mjtNum q[4] = {unif(), unif(), unif(), unif()};
    mju_normalize4(q);
    mju_quat2Mat(mat, q);
  };

  const mjtNum eps = MjEps(1e-10, 1e-4);
  int n_overlap = 0, n_sep = 0;
  for (int trial = 0; trial < 200; ++trial) {
    mjtNum pos1[3] = {unif(), unif(), unif()};
    mjtNum pos2[3] = {unif(), unif(), unif()};
    mjtNum mat1[9], mat2[9];
    rand_mat(mat1);
    rand_mat(mat2);

    // exercise all 4 NULL-frame combinations
    const mjtNum* p1 = (trial % 4 == 2 || trial % 4 == 3) ? nullptr : pos1;
    const mjtNum* m1 = (trial % 4 == 2 || trial % 4 == 3) ? nullptr : mat1;
    const mjtNum* p2 = (trial % 4 == 1 || trial % 4 == 3) ? nullptr : pos2;
    const mjtNum* m2 = (trial % 4 == 1 || trial % 4 == 3) ? nullptr : mat2;

    mjtNum product[36], offset[12];
    mjtBool init = true;
    for (int sub = 0; sub < 4; ++sub) {
      mjtNum aabb1[6] = {static_cast<mjtNum>(0.5) * unif(),
                         static_cast<mjtNum>(0.5) * unif(),
                         static_cast<mjtNum>(0.5) * unif(),
                         static_cast<mjtNum>(0.05 + 0.5 * std::abs(unif())),
                         static_cast<mjtNum>(0.05 + 0.5 * std::abs(unif())),
                         static_cast<mjtNum>(0.05 + 0.5 * std::abs(unif()))};
      mjtNum aabb2[6] = {static_cast<mjtNum>(0.5) * unif(),
                         static_cast<mjtNum>(0.5) * unif(),
                         static_cast<mjtNum>(0.5) * unif(),
                         static_cast<mjtNum>(0.05 + 0.5 * std::abs(unif())),
                         static_cast<mjtNum>(0.05 + 0.5 * std::abs(unif())),
                         static_cast<mjtNum>(0.05 + 0.5 * std::abs(unif()))};
      mjtNum margin = static_cast<mjtNum>(0.1) * unif();
      int expected = ref_obb(aabb1, aabb2, p1, m1, p2, m2, margin, eps);
      int got_cached = mj_collideOBB(aabb1, aabb2, p1, m1, p2, m2, margin,
                                     product, offset, &init);
      int got_uncached = mj_collideOBB(aabb1, aabb2, p1, m1, p2, m2, margin,
                                       nullptr, nullptr, nullptr);
      EXPECT_FALSE(init);
      if (expected >= 0) {
        EXPECT_EQ(got_cached, expected) << "trial " << trial << " sub " << sub;
        EXPECT_EQ(got_uncached, expected)
            << "trial " << trial << " sub " << sub;
        if (expected) {
          n_overlap++;
        } else {
          n_sep++;
        }
      }
    }
  }
  EXPECT_GT(n_overlap, 100);
  EXPECT_GT(n_sep, 100);

  // Infinite plane cases: plane vs finite box (above/below), rotated plane,
  // plane vs plane, and all-3-infinite box.
  mjtNum plane[6] = {0,        0,        -static_cast<mjtNum>(0.5) * mjMAXVAL,
                     mjMAXVAL, mjMAXVAL, static_cast<mjtNum>(0.5) * mjMAXVAL};
  mjtNum box[6] = {0,
                   0,
                   0,
                   static_cast<mjtNum>(0.1),
                   static_cast<mjtNum>(0.1),
                   static_cast<mjtNum>(0.1)};
  mjtNum all_inf[6] = {0, 0, 0, mjMAXVAL, mjMAXVAL, mjMAXVAL};
  mjtNum p_origin[3] = {0, 0, 0};
  mjtNum p_above[3] = {0, 0, static_cast<mjtNum>(0.5)};
  mjtNum p_touch[3] = {0, 0, static_cast<mjtNum>(0.05)};
  mjtNum eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  mjtNum rot[9];
  rand_mat(rot);
  mjtNum product[36], offset[12];
  mjtBool init = true;
  EXPECT_EQ(mj_collideOBB(plane, box, p_origin, eye, p_above, rot, 0, product,
                          offset, &init),
            0);
  EXPECT_EQ(mj_collideOBB(plane, box, p_origin, eye, p_above, rot, 0, nullptr,
                          nullptr, nullptr),
            0);
  init = true;
  EXPECT_EQ(mj_collideOBB(plane, box, p_origin, eye, p_touch, rot, 0, product,
                          offset, &init),
            1);
  EXPECT_EQ(mj_collideOBB(box, plane, p_above, rot, p_origin, eye, 0, nullptr,
                          nullptr, nullptr),
            0);
  EXPECT_EQ(mj_collideOBB(box, plane, p_touch, rot, p_origin, eye, 0, nullptr,
                          nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(plane, plane, p_origin, eye, p_above, rot, 0, nullptr,
                          nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(all_inf, box, p_origin, eye, p_above, rot, 0, nullptr,
                          nullptr, nullptr),
            1);

  // Large box touching plane at z=0 with margin (in f32, 5e9f + 255f rounds
  // down while 5e9f + 256.5f rounds up under center-subtraction).
  mjtNum big_box[6] = {0, 0, 0, 1, 1, 255};
  mjtNum p_big[3] = {0, 0, static_cast<mjtNum>(256.5)};
  EXPECT_EQ(mj_collideOBB(plane, big_box, p_origin, eye, p_big, eye, 2, nullptr,
                          nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(big_box, plane, p_big, eye, p_origin, eye, 2, nullptr,
                          nullptr, nullptr),
            1);

  // Uncached OBB-vs-world-AABB cases (xpos2/xmat2 = nullptr -> collideOBBAABB)
  // covering both separation loops against the plane at z in [-mjMAXVAL, 0].
  mjtNum box_above[6] = {0,
                         0,
                         static_cast<mjtNum>(0.5),
                         static_cast<mjtNum>(0.1),
                         static_cast<mjtNum>(0.1),
                         static_cast<mjtNum>(0.1)};
  mjtNum big_box_world[6] = {0, 0, static_cast<mjtNum>(256.5), 1, 1, 255};
  EXPECT_EQ(mj_collideOBB(plane, box_above, p_origin, eye, nullptr, nullptr, 0,
                          nullptr, nullptr, nullptr),
            0);
  EXPECT_EQ(mj_collideOBB(plane, big_box_world, p_origin, eye, nullptr, nullptr,
                          2, nullptr, nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(box, plane, p_above, rot, nullptr, nullptr, 0,
                          nullptr, nullptr, nullptr),
            0);
  EXPECT_EQ(mj_collideOBB(big_box, plane, p_big, eye, nullptr, nullptr, 2,
                          nullptr, nullptr, nullptr),
            1);

  // Far-from-origin finite boxes overlapping by 2^-16 (~15.3 um) in f32 where
  // c + s rounds down to c + 2^-6 (ulp(1024) = 2^-13): must NOT separate.
  mjtNum far_aabb[6] = {0, 0, 1024,
                        1, 1, static_cast<mjtNum>(1.0 / 64 + 1.0 / 32768)};
  mjtNum near_box[6] = {
      0, 0, 0, 1, 1, static_cast<mjtNum>(1.0 / 8 - 1.0 / 64 - 1.0 / 65536)};
  mjtNum p_far[3] = {0, 0, static_cast<mjtNum>(1024.125)};
  mjtNum near_world[6] = {
      0, 0, static_cast<mjtNum>(1024.125),
      1, 1, static_cast<mjtNum>(1.0 / 8 - 1.0 / 64 - 1.0 / 65536)};
  EXPECT_EQ(mj_collideOBB(near_box, far_aabb, p_far, eye, nullptr, nullptr, 0,
                          nullptr, nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(far_aabb, near_world, p_origin, eye, nullptr, nullptr,
                          0, nullptr, nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(far_aabb, near_box, p_origin, eye, p_far, eye, 0,
                          nullptr, nullptr, nullptr),
            1);
  EXPECT_EQ(mj_collideOBB(near_box, far_aabb, p_far, eye, p_origin, eye, 0,
                          nullptr, nullptr, nullptr),
            1);
  init = true;
  EXPECT_EQ(mj_collideOBB(far_aabb, near_box, p_origin, eye, p_far, eye, 0,
                          product, offset, &init),
            1);
  init = true;
  EXPECT_EQ(mj_collideOBB(near_box, far_aabb, p_far, eye, p_origin, eye, 0,
                          product, offset, &init),
            1);
  mjtNum far_inf_x[6] = {
      0, 0, 1024, mjMAXVAL, 1, static_cast<mjtNum>(1.0 / 64 + 1.0 / 32768)};
  EXPECT_EQ(mj_collideOBB(near_box, far_inf_x, p_far, eye, nullptr, nullptr, 0,
                          nullptr, nullptr, nullptr),
            1);
}

TEST_F(MjCollisionTest, PlaneBvhHighAltitudeParity) {
  // Single-precision BVH nodes holding a plane (aamm z in [-mjMAXVAL, 0]) and
  // a sibling geom must enclose both ends without rounding shrinkage, and
  // midphase must match all-to-all (mjDSBL_MIDPHASE) across heights and axes.
  auto expect_matches_all_to_all = [](const char* xml, int min_con,
                                      const char* label) {
    std::array<char, 1024> error;
    MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
    ASSERT_THAT(model, NotNull()) << label << ": " << error.data();
    MjDataPtr d_mid = MakeData(model);
    MjDataPtr d_all = MakeData(model);

    mj_forward(model.get(), d_mid.get());
    model->opt.disableflags |= mjDSBL_MIDPHASE;
    mj_forward(model.get(), d_all.get());

    EXPECT_GE(d_mid->ncon, min_con) << label;
    EXPECT_EQ(d_mid->ncon, d_all->ncon) << label;
    for (int i = 0; i < std::min(d_mid->ncon, d_all->ncon); i++) {
      EXPECT_EQ(std::memcmp(&d_mid->contact[i].dist, &d_all->contact[i].dist,
                            sizeof(mjtNum)),
                0)
          << label << " contact " << i;
      EXPECT_EQ(std::memcmp(d_mid->contact[i].pos, d_all->contact[i].pos,
                            3 * sizeof(mjtNum)),
                0)
          << label << " contact " << i;
      EXPECT_EQ(std::memcmp(d_mid->contact[i].frame, d_all->contact[i].frame,
                            9 * sizeof(mjtNum)),
                0)
          << label << " contact " << i;
    }
  };

  // Ground plane at z=0 + elevated platform at z=300 + sphere resting on it.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ground" type="plane" size="0 0 1"/>
        <geom name="platform" type="box" pos="0 0 300" size="5 5 0.5"/>
        <body pos="0 0 300.55">
          <freejoint/>
          <geom size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            1, "plane300_sphere");

  // Ground plane + platform at z=300 + two-box body (non-single-geom body).
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ground" type="plane" size="0 0 1"/>
        <geom name="platform" type="box" pos="0 0 300" size="5 5 0.5"/>
        <body pos="0 0 300.55">
          <freejoint/>
          <geom type="box" size="0.1 0.1 0.1"/>
          <geom type="box" pos="0.5 0 0" size="0.1 0.1 0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            8, "plane300_2box");

  // Elevated plane at z=300 + sibling box + box resting directly on plane.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ground" type="plane" pos="0 0 300" size="0 0 1"/>
        <geom name="dummy" type="box" pos="0 0 299" size="0.1 0.1 0.1"/>
        <body pos="0 0 300.05">
          <freejoint/>
          <geom type="box" size="0.1 0.1 0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            4, "elevated_plane300");

  // Ground plane + elevated sphere at z=300 + flexcomp cloth draping over it.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ground" type="plane" size="0 0 1"/>
        <geom name="ball" pos="0 0 300" size="0.5"/>
        <flexcomp name="cloth" type="grid" count="3 3 1" spacing="0.2 0.2 0.2"
                  pos="0 0 300.51" dim="2" radius="0.02">
          <contact condim="3"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )",
                            1, "flex300");

  // Plane at z=-300 + platform at z=0.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ground" type="plane" pos="0 0 -300" size="0 0 1"/>
        <geom name="platform" type="box" size="5 5 0.5"/>
        <body pos="0 0 0.55">
          <freejoint/>
          <geom size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            1, "plane_neg300");

  // Tilted plane (45 deg) + platform at z=0.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ground" type="plane" euler="0 45 0" size="0 0 1"/>
        <geom name="platform" type="box" size="5 5 0.5"/>
        <body pos="0 0 0.55">
          <freejoint/>
          <geom size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            1, "plane_tilted45");

  // Vertical wall plane (+X normal) + platform at x=300.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="wall" type="plane" euler="0 90 0" size="0 0 1"/>
        <geom name="platform" type="box" pos="300 0 0" size="0.5 5 5"/>
        <body pos="300.55 0 0">
          <freejoint/>
          <geom size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            1, "wall_x300");

  // Inverted ceiling plane (-Z normal) + platform at z=-300.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <geom name="ceiling" type="plane" euler="0 180 0" size="0 0 1"/>
        <geom name="platform" type="box" pos="0 0 -300" size="5 5 0.5"/>
        <body pos="0 0 -300.55">
          <freejoint/>
          <geom size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            1, "ceiling_zneg300");

  // Plane inside a welded static child body + sibling platform at z=300.
  expect_matches_all_to_all(R"(
    <mujoco>
      <worldbody>
        <body name="static_env">
          <geom name="ground" type="plane" size="0 0 1"/>
          <geom name="platform" type="box" pos="0 0 300" size="5 5 0.5"/>
        </body>
        <body pos="0 0 300.55">
          <freejoint/>
          <geom size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
  )",
                            1, "welded_child_plane300");

  // Sweep ULP-band heights (in f32, ulp(5e9) = 512, ulp(1e10) = 1024).
  for (int h : {1, 255, 256, 257, 300, 511, 512, 513, 768, 1024, 1500}) {
    char xml[512];
    std::snprintf(xml, sizeof(xml), R"(
      <mujoco>
        <worldbody>
          <geom type="plane" size="0 0 1"/>
          <geom type="box" pos="0 0 %d" size="5 5 0.5"/>
          <body pos="0 0 %d.55">
            <freejoint/>
            <geom size="0.1"/>
          </body>
        </worldbody>
      </mujoco>
    )",
                  h, h);
    std::string label = "sweep_z" + std::to_string(h);
    expect_matches_all_to_all(xml, 1, label.c_str());

    // Worldbody BVH root [c - s, c + s] must enclose both plane and box ends.
    std::array<char, 1024> error;
    MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
    ASSERT_THAT(model, NotNull()) << label << ": " << error.data();
    ASSERT_GE(model->body_bvhadr[0], 0);
    const mjtNum* aabb = model->bvh_aabb + 6 * model->body_bvhadr[0];
    EXPECT_LE(aabb[2] - aabb[5], -mjMAXVAL) << label;
    EXPECT_GE(aabb[2] + aabb[5],
              static_cast<mjtNum>(h) + static_cast<mjtNum>(0.5))
        << label;
  }
}

TEST_F(MjCollisionTest, MidphaseMatchesAllToAllMultiGeom) {
  // Multi-geom bodies mixing fullinertia, diaginertia, rotated geoms, spheres,
  // boxes, capsules, planes, and margins: midphase must match all-to-all.
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1"/>
      <geom name="wall" type="plane" pos="0.4 0 0" zaxis="-1 0 0"
            size="5 5 0.1"/>
      <body name="a" pos="0 0 0.15" euler="15 25 35">
        <freejoint/>
        <inertial pos="0.01 -0.02 0.01" mass="1"
                  fullinertia="0.02 0.03 0.04 0.005 -0.003 0.004"/>
        <geom name="a_box0" type="box" size="0.08 0.04 0.03" pos="-0.06 0 0"
              margin="0.005"/>
        <geom name="a_box1" type="box" size="0.04 0.07 0.02" pos="0.07 0.02 0"
              euler="30 20 10"/>
        <geom name="a_cap" type="capsule" size="0.03 0.06" pos="0 -0.06 0.02"
              euler="45 0 30"/>
        <geom name="a_sph" type="sphere" size="0.04" pos="0 0 -0.07"/>
      </body>
      <body name="b" pos="0.12 0.03 0.16" euler="-20 40 10">
        <freejoint/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.02 0.02 0.02"/>
        <geom name="b_box0" type="box" size="0.06 0.05 0.04" pos="-0.04 0 0"/>
        <geom name="b_box1" type="box" size="0.03 0.03 0.05" pos="0.06 -0.03 0"/>
        <geom name="b_cyl" type="cylinder" size="0.03 0.05" pos="0 0.05 0.01"
              euler="10 50 20" gap="0.01"/>
        <geom name="b_sph" type="sphere" size="0.04" pos="-0.02 -0.04 -0.05"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  MjDataPtr d_mid = MakeData(m);
  MjDataPtr d_all = MakeData(m);

  for (int step = 0; step < 20; ++step) {
    m->opt.disableflags = 0;
    mj_fwdPosition(m.get(), d_mid.get());
    m->opt.disableflags = mjDSBL_MIDPHASE;
    mju_copy(d_all->qpos, d_mid->qpos, m->nq);
    mju_copy(d_all->qvel, d_mid->qvel, m->nv);
    mj_fwdPosition(m.get(), d_all.get());
    ASSERT_EQ(d_mid->ncon, d_all->ncon) << "step " << step;
    EXPECT_EQ(colliding_pairs(m.get(), d_mid.get()),
              colliding_pairs(m.get(), d_all.get()))
        << "step " << step;
    m->opt.disableflags = 0;
    mj_step(m.get(), d_mid.get());
  }
}

TEST_F(MjCollisionTest, PlaneInBody) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom pos="0 0 0" type="plane" size="1 1 .01"/>
      </body>
      <body pos="0 0 .0499">
        <joint type="slide" axis="0 0 1"/>
        <geom size=".05"/>
      </body>
    </worldbody>
    </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_step(m.get(), d.get());
}

TEST_F(MjCollisionTest, PinchingSucceeds) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -9.81"/>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1"/>

      <body name="gripper" pos="0 0 0.5">
        <joint name="lift" type="slide" axis="0 0 1" damping="50"/>
        <geom type="box" size="0.2 0.05 0.02" rgba="0.5 0.5 0.5 1"/> <!-- base -->

        <body name="left_finger" pos="-0.1 0 -0.1">
          <joint name="left_slide" type="slide" axis="1 0 0" damping="10"/>
          <geom type="box" size="0.02 0.1 0.1" rgba="0.8 0.2 0.2 1"/>
        </body>

        <body name="right_finger" pos="0.1 0 -0.1">
          <joint name="right_slide" type="slide" axis="-1 0 0" damping="10"/>
          <geom type="box" size="0.02 0.1 0.1" rgba="0.8 0.2 0.2 1"/>
        </body>
      </body>

      <flexcomp name="cloth" type="grid" dim="2" count="9 9 1" spacing="0.05 0.05 0.05"
                pos="0 0 0.1" radius="0.01">
        <edge equality="true"/>
      </flexcomp>
    </worldbody>

    <equality>
      <joint joint1="right_slide" joint2="left_slide"/>
    </equality>

    <tendon>
      <fixed name="grasp">
        <joint joint="right_slide" coef="1"/>
        <joint joint="left_slide" coef="1"/>
      </fixed>
    </tendon>

    <actuator>
      <position name="lift" joint="lift" kp="600" dampratio="1" ctrlrange="-1 1"/>
      <position name="grasp" tendon="grasp" kp="200" dampratio="1" ctrlrange="0 1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  int lift_id = mj_name2id(m.get(), mjOBJ_ACTUATOR, "lift");
  int grasp_id = mj_name2id(m.get(), mjOBJ_ACTUATOR, "grasp");

  // Phase 1: Lower gripper.
  // The gripper base starts at z=0.5. The finger has length 0.2 (size 0.1),
  // extending from z=0.4 to z=0.2 relative to base (center at -0.1).
  // The cloth is at z=0.1. We need to lower the gripper so the fingertips
  // reach the cloth. A lift value of -0.35 places the fingertips near z=0.05.

  for (int i = 0; i < 500; ++i) {
    d->ctrl[lift_id] = -0.35;  // Lower
    d->ctrl[grasp_id] = 0;     // Open
    mj_step(m.get(), d.get());
  }

  // Phase 2: Pinch
  for (int i = 0; i < 100; ++i) {
    d->ctrl[lift_id] = -0.35;  // Hold height
    d->ctrl[grasp_id] = 0.8;   // Close (max 1)
    mj_step(m.get(), d.get());
  }

  // Phase 3: Lift
  for (int i = 0; i < 1000; ++i) {
    d->ctrl[lift_id] = 0.5;   // Lift up
    d->ctrl[grasp_id] = 0.8;  // Keep closed
    mj_step(m.get(), d.get());
  }

  // Check if cloth is lifted
  // flex verts are in d->flexvert_xpos
  // original z is ~0.1 (falling to floor ~0.0)
  // gripper lifted to > 0.5 probably

  // Find average Z of cloth
  double avg_z = 0;
  int nvert = m->flex_vertnum[0];
  for (int i = 0; i < nvert; ++i) {
    avg_z += d->flexvert_xpos[3 * i + 2];
  }
  avg_z /= nvert;

  // If lifted, avg_z should be significantly > 0.1
  // If failed (slipped), avg_z should be near 0 (floor)

  // Specialized primitives (mjraw_BoxTriangle, mjraw_CapsuleTriangle) should
  // enable stable pinching, so we expect the cloth to be lifted.
  EXPECT_GT(avg_z, 0.2) << "Cloth slipped out of gripper!";
}

TEST_F(MjCollisionTest, MarginSumming) {
  // Two spheres with size 0.1, placed 0.21 apart (distance of 0.01).
  // With margin summing, margin1 + margin2 = 0.00999 + 0.00999 = 0.01998 > 0.01
  // so a contact should be generated.
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom name="sphere1" type="sphere" size=".1" margin="0.00999"/>
        <joint type="slide" axis="1 0 0"/>
      </body>
      <body pos=".21 0 0">
        <geom name="sphere2" type="sphere" size=".1" margin="0.00999"/>
        <joint type="slide" axis="1 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_fwdPosition(m.get(), d.get());

  // With margin summing, we expect 1 contact
  EXPECT_EQ(d->ncon, 1);
}

TEST_F(MjCollisionTest, MaxContact) {
  constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag multiccd="enable"/>
    </option>
    <asset>
      <mesh name="smallbox"
        vertex="-1 -1 -1  1 -1 -1   1  1 -1
                 1  1  1  1 -1  1  -1  1 -1
                -1  1  1 -1 -1  1"/>
    </asset>
    <worldbody>
      <geom name="mesh" type="mesh" mesh="smallbox"/>
      <geom name="box" type="box" size="1 1 1"/>
      <geom name="plane" type="plane" size="1 1 1"/>
      <geom name="sphere" type="sphere" size="1"/>
      <geom name="capsule" type="capsule" size="1 1"/>
      <geom name="ellipsoid" type="ellipsoid" size="1 1 1"/>
      <geom name="cylinder" type="cylinder" size="1 1"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  int mesh = mj_name2id(m.get(), mjOBJ_GEOM, "mesh");
  int box = mj_name2id(m.get(), mjOBJ_GEOM, "box");
  int plane = mj_name2id(m.get(), mjOBJ_GEOM, "plane");
  int sphere = mj_name2id(m.get(), mjOBJ_GEOM, "sphere");
  int capsule = mj_name2id(m.get(), mjOBJ_GEOM, "capsule");
  int ellipsoid = mj_name2id(m.get(), mjOBJ_GEOM, "ellipsoid");
  int cylinder = mj_name2id(m.get(), mjOBJ_GEOM, "cylinder");

  EXPECT_EQ(mj_maxContact(m.get(), mesh, box, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), mesh, plane, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), box, plane, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), mesh, mesh, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), box, box, -1), 8);
  EXPECT_EQ(mj_maxContact(m.get(), capsule, capsule, -1), 2);
  EXPECT_EQ(mj_maxContact(m.get(), capsule, box, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), capsule, plane, -1), 2);
  EXPECT_EQ(mj_maxContact(m.get(), cylinder, plane, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, sphere, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, capsule, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, box, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, mesh, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, plane, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, cylinder, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), ellipsoid, ellipsoid, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), ellipsoid, box, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), ellipsoid, mesh, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), ellipsoid, plane, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), ellipsoid, cylinder, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), ellipsoid, capsule, -1), 1);
  EXPECT_EQ(mj_maxContact(m.get(), capsule, cylinder, -1), 2);
  EXPECT_EQ(mj_maxContact(m.get(), capsule, mesh, -1), 2);
  EXPECT_EQ(mj_maxContact(m.get(), cylinder, cylinder, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), cylinder, box, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), cylinder, mesh, -1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), mesh, box, 1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), mesh, mesh, 1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), cylinder, box, 1), 4);
  EXPECT_EQ(mj_maxContact(m.get(), capsule, mesh, 1), 2);
}

// flex lying on a plane and on 16 spheres of the world body
std::string FlexOnGeoms(const std::string& flex,
                        const std::string& option = "") {
  return R"(
  <mujoco>
    )" + option +
         R"(
    <worldbody>
      <geom name="plane" type="plane" size="0 0 1" pos="0 0 .05"/>
      <replicate count="4" offset=".2 0 0">
        <replicate count="4" offset="0 .2 0">
          <geom size=".05" pos="-.3 -.3 0"/>
        </replicate>
      </replicate>
      )" +
         flex + R"(
    </worldbody>
  </mujoco>
  )";
}

// contacts with the plane, all contacts, maximum contacts with one sphere
struct FlexContacts {
  int nplane = 0;
  int ncon = 0;
  int maxsphere = 0;
};

FlexContacts CountFlexContacts(const mjModel* m, mjData* d) {
  mj_fwdPosition(m, d);
  int plane = mj_name2id(m, mjOBJ_GEOM, "plane");
  std::vector<int> ngeom(m->ngeom, 0);
  FlexContacts count;
  count.ncon = d->ncon;
  for (int i = 0; i < d->ncon; i++) {
    int g = d->contact[i].geom[0] >= 0 ? d->contact[i].geom[0]
                                       : d->contact[i].geom[1];
    ngeom[g]++;
  }
  for (int g = 0; g < m->ngeom; g++) {
    if (g == plane) {
      count.nplane = ngeom[g];
    } else if (m->geom_type[g] == mjGEOM_SPHERE) {
      count.maxsphere = std::max(count.maxsphere, ngeom[g]);
    }
  }
  return count;
}

TEST_F(MjCollisionTest, VertexFlexContactsAreNotLimited) {
  char error[1024];
  MjModelPtr m = LoadModelFromString(FlexOnGeoms(R"(
      <flexcomp name="cloth" type="grid" count="15 15 1" spacing=".05 .05 .05" dim="2"
                pos="0 0 .053" radius=".005">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>)"),
                                     error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->flex_rigid[0], 0);
  ASSERT_EQ(m->flex_interp[0], 0);

  MjDataPtr d_bvh = MakeData(m);
  FlexContacts bvh = CountFlexContacts(m.get(), d_bvh.get());

  // every vertex touches the plane, all contacts are kept
  EXPECT_EQ(bvh.nplane, m->flex_vertnum[0]);
  EXPECT_GT(bvh.ncon - bvh.nplane, 0);

  // same contacts without midphase
  m->opt.disableflags |= mjDSBL_MIDPHASE;
  MjDataPtr d_all = MakeData(m);
  FlexContacts all = CountFlexContacts(m.get(), d_all.get());
  EXPECT_EQ(all.nplane, bvh.nplane);
  EXPECT_EQ(all.ncon, bvh.ncon);
}

TEST_F(MjCollisionTest, ReducibleFlexContactLimitIsPerGeom) {
  // rigid cloth in a free body, trilinear soft box with its bottom layer on the
  // geoms
  const char* rigid = R"(
      <body name="cloth" pos="0 0 .053">
        <freejoint/>
        <inertial pos="0 0 0" mass="1" diaginertia=".1 .1 .1"/>
        <flexcomp name="cloth" type="grid" count="15 15 1" spacing=".05 .05 .05" dim="2"
                  radius=".005" rigid="true">
          <contact selfcollide="none"/>
        </flexcomp>
      </body>)";
  const char* trilinear = R"(
      <flexcomp name="box" type="grid" count="15 15 2" spacing=".05 .05 .05" dim="3"
                pos="0 0 .078" radius=".005" mass="1" dof="trilinear">
        <contact selfcollide="none"/>
      </flexcomp>)";
  for (const char* attrib : {rigid, trilinear}) {
    char error[1024];
    MjModelPtr m =
        LoadModelFromString(FlexOnGeoms(attrib), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << attrib << ": " << error;
    ASSERT_TRUE(m->flex_rigid[0] || m->flex_interp[0]) << attrib;

    MjDataPtr d_bvh = MakeData(m);
    FlexContacts bvh = CountFlexContacts(m.get(), d_bvh.get());

    // every vertex touches the plane, mjMAXCONPAIR contacts are kept
    EXPECT_EQ(bvh.nplane, mjMAXCONPAIR) << attrib;

    // each of the 16 spheres touches a single shared vertex (deduplicated to
    // 1 contact per sphere)
    EXPECT_EQ(bvh.ncon - bvh.nplane, 16) << attrib;
    EXPECT_LE(bvh.maxsphere, mjMAXCONPAIR) << attrib;

    // same contacts without midphase
    m->opt.disableflags |= mjDSBL_MIDPHASE;
    MjDataPtr d_all = MakeData(m);
    FlexContacts all = CountFlexContacts(m.get(), d_all.get());
    EXPECT_EQ(all.nplane, bvh.nplane) << attrib;
    EXPECT_EQ(all.ncon, bvh.ncon) << attrib;
  }
}

TEST_F(MjCollisionTest, Flex3DActiveLayersMidphaseDisabled) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="box" type="box" size="0.15 0.15 0.05" pos="0 0 0"/>
      <flexcomp name="vol1" type="grid" dim="3" count="4 4 4"
                spacing="0.06 0.06 0.06" pos="0 0 0.09" radius="0.005" mass="1">
        <contact selfcollide="none" activelayers="1"/>
        <edge equality="true"/>
      </flexcomp>
      <flexcomp name="vol2" type="grid" dim="3" count="4 4 4"
                spacing="0.06 0.06 0.06" pos="0 0 0.22" radius="0.005" mass="1">
        <contact selfcollide="none" activelayers="1"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  MjDataPtr d_bvh = MakeData(m);
  mj_forward(m.get(), d_bvh.get());
  EXPECT_GT(d_bvh->ncon, 0);

  m->opt.disableflags |= mjDSBL_MIDPHASE;
  MjDataPtr d_all = MakeData(m);
  mj_forward(m.get(), d_all.get());
  EXPECT_EQ(d_all->ncon, d_bvh->ncon);

  for (int i = 0; i < d_all->ncon; ++i) {
    for (int k = 0; k < 2; ++k) {
      int f = d_all->contact[i].flex[k];
      int e = d_all->contact[i].elem[k];
      if (f >= 0 && e >= 0) {
        int layer = m->flex_elemlayer[m->flex_elemadr[f] + e];
        EXPECT_LT(layer, m->flex_activelayers[f]);
      }
    }
  }
}

// GJK/EPA options with a tight tolerance: EPA normals of curved shapes converge
// as the square root of the distance tolerance
std::string CcdOption() {
  return sizeof(mjtNum) == sizeof(float)
             ? R"(ccd_tolerance="1e-6" ccd_iterations="200")"
             : R"(ccd_tolerance="1e-12" ccd_iterations="200")";
}

// model with the given options, a probe geom on a free body, and the given
// bodies
std::string ProbeModel(const std::string& probe, const std::string& bodies,
                       const std::string& options = "") {
  return R"(
  <mujoco>
    )" + options +
         R"(
    <asset>
      <mesh name="tet" vertex="0 0 0  .1 0 0  0 .1 0  0 0 .1"/>
    </asset>
    <worldbody>
      <body>
        <freejoint/>
        )" +
         probe + R"(
      </body>
      )" +
         bodies + R"(
    </worldbody>
  </mujoco>)";
}

// compares the probe contacts of two models over random probe poses around the
// tetrahedron with vertices (0, 0, 0), (.1, 0, 0), (0, .1, 0), (0, 0, .1);
// returns the number of poses with a contact
int CompareProbeContacts(const std::string& xml1, const std::string& xml2) {
  char error[1024];
  MjModelPtr m1 = LoadModelFromString(xml1.c_str(), error, sizeof(error));
  EXPECT_THAT(m1.get(), NotNull()) << error;
  MjModelPtr m2 = LoadModelFromString(xml2.c_str(), error, sizeof(error));
  EXPECT_THAT(m2.get(), NotNull()) << error;
  if (!m1 || !m2) return 0;
  MjDataPtr d1 = MakeData(m1);
  MjDataPtr d2 = MakeData(m2);

  // pseudo-random numbers in [-1, 1), identical on all platforms (64-bit LCG)
  std::uint64_t state = 1;
  auto unif = [&state]() {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    double u = static_cast<double>(state >> 11) / 9007199254740992.0;  // 2^53
    return static_cast<mjtNum>(2 * u - 1);
  };
  // in single precision, GJK/EPA occasionally misses a contact
  const bool single = sizeof(mjtNum) == sizeof(float);
  int ncontact = 0, nmismatch = 0;
  std::string mismatched;
  for (int i = 0; i < 300; i++) {
    // position within .07 of the tetrahedron centroid, random orientation
    mjtNum qpos[7];
    for (int k = 0; k < 7; k++) {
      qpos[k] = unif();
    }
    for (int k = 0; k < 3; k++) {
      qpos[k] = .025 + .07 * qpos[k];
    }
    mju_normalize4(qpos + 3);
    mju_copy(d1->qpos, qpos, 7);
    mju_copy(d2->qpos, qpos, 7);
    mj_fwdPosition(m1.get(), d1.get());
    mj_fwdPosition(m2.get(), d2.get());

    // skip poses at the contact boundary, where existence is ill-conditioned
    if (d1->ncon + d2->ncon == 0) continue;
    if (d1->ncon != d2->ncon) {
      const mjContact* c = d1->ncon ? d1->contact : d2->contact;
      if (std::abs(c->dist - c->includemargin) < MjTol(1e-6, 1e-4)) continue;
    }

    SCOPED_TRACE("pose " + std::to_string(i));
    if (d1->ncon != 1 || d2->ncon != 1) {
      const mjContact* c = d1->ncon ? d1->contact : d2->contact;
      if (!single) {
        ADD_FAILURE() << "ncon " << d1->ncon << " vs " << d2->ncon
                      << ", dist - includemargin "
                      << c->dist - c->includemargin;
      }
      nmismatch++;
      mismatched += " " + std::to_string(i);
      continue;
    }
    const mjContact& con1 = d1->contact[0];
    const mjContact& con2 = d2->contact[0];
    // in single precision, GJK/EPA normals of curved shapes are limited by the
    // achievable tolerance: they converge as the square root of the distance
    // tolerance, and the frame tolerance (about 17 degrees) reflects the float
    // GJK/EPA reference, not the analytic contacts
    EXPECT_NEAR(con1.dist, con2.dist, MjTol(2e-8, 3e-5));
    for (int k = 0; k < 3; k++) {
      EXPECT_NEAR(con1.frame[k], con2.frame[k], MjTol(3e-4, 3e-1));
      EXPECT_NEAR(con1.pos[k], con2.pos[k], MjTol(2e-6, 1e-3));
    }
    ncontact++;
  }
  EXPECT_LE(nmismatch, single ? 3 : 0) << "mismatched poses:" << mismatched;
  return ncontact;
}

TEST_F(MjCollisionTest, Flex3DSphereCapsuleMatchMesh) {
  // flex tetrahedron with zero radius, and the same tetrahedron as a mesh
  const std::string flex = R"(
      <flexcomp name="tet" type="direct" dim="3" radius="0" mass="1"
                point="0 0 0  .1 0 0  0 .1 0  0 0 .1" element="0 1 2 3">
        <contact selfcollide="none"/>
      </flexcomp>)";
  const std::string mesh = R"(
      <body>
        <freejoint/>
        <geom type="mesh" mesh="tet"/>
      </body>)";
  const std::string nomulti = "<option " + CcdOption() + R"(>
      <flag multiccd="disable"/>
    </option>)";

  // analytic sphere and capsule : tetrahedron match GJK/EPA with the mesh
  for (const char* probe :
       {R"(<geom size=".02"/>)", R"(<geom type="capsule" size=".015 .03"/>)"}) {
    SCOPED_TRACE(probe);
    EXPECT_GT(CompareProbeContacts(ProbeModel(probe, flex),
                                   ProbeModel(probe, mesh, nomulti)),
              50);
  }
}

TEST_F(MjCollisionTest, Flex3DBoxMatchesConvex) {
  // 1. Zero-radius flex tetrahedron vs box matches GJK/EPA (box vs mesh tet).
  {
    const std::string flex = R"(
        <flexcomp name="tet" type="direct" dim="3" radius="0" mass="1"
                  point="0 0 0  .1 0 0  0 .1 0  0 0 .1" element="0 1 2 3">
          <contact selfcollide="none"/>
        </flexcomp>)";
    const std::string mesh = R"(
        <body>
          <freejoint/>
          <geom type="mesh" mesh="tet"/>
        </body>)";
    const std::string nomulti = "<option " + CcdOption() + R"(>
        <flag multiccd="disable"/>
      </option>)";
    for (const char* probe : {R"(<geom type="box" size=".02 .025 .015"/>)",
                              R"(<geom type="box" size=".004 .03 .02"/>)"}) {
      SCOPED_TRACE(probe);
      EXPECT_GT(CompareProbeContacts(ProbeModel(probe, flex),
                                     ProbeModel(probe, mesh, nomulti)),
                50);
    }
  }

  // 2. Non-zero flex radius and margin: analytic box : tet matches GJK/EPA
  //    (same flex tet against an equivalent box mesh geom).
  {
    auto make_box_model = [](const char* probe_geom,
                             const std::string& extra_option) {
      return std::string(R"(
        <mujoco>
          )") +
             extra_option + R"(
          <asset>
            <mesh name="boxmesh" vertex="
              -.02 -.025 -.015   .02 -.025 -.015
              -.02  .025 -.015   .02  .025 -.015
              -.02 -.025  .015   .02 -.025  .015
              -.02  .025  .015   .02  .025  .015"/>
          </asset>
          <worldbody>
            <body>
              <freejoint/>
              )" +
             probe_geom + R"(
            </body>
            <flexcomp name="tet" type="direct" dim="3" radius=".005" mass="1"
                      point="0 0 0  .1 0 0  0 .1 0  0 0 .1" element="0 1 2 3">
              <contact selfcollide="none" margin=".01"/>
            </flexcomp>
          </worldbody>
        </mujoco>)";
    };
    const std::string nomulti = "<option " + CcdOption() + R"(>
        <flag multiccd="disable"/>
      </option>)";
    EXPECT_GT(
        CompareProbeContacts(
            make_box_model(R"(<geom type="box" size=".02 .025 .015"/>)", ""),
            make_box_model(R"(<geom type="mesh" mesh="boxmesh"/>)", nomulti)),
        50);
  }
}

TEST_F(MjCollisionTest, Flex3DSphereRadiusMarginMatchEllipsoid) {
  // with flex radius and margin, analytic sphere matches GJK/EPA with an
  // ellipsoid of equal radii, which uses the general geom : elem path
  const std::string flex = R"(
      <flexcomp name="tet" type="direct" dim="3" radius=".005" mass="1"
                point="0 0 0  .1 0 0  0 .1 0  0 0 .1" element="0 1 2 3">
        <contact selfcollide="none" margin=".01"/>
      </flexcomp>)";
  const std::string ccd = "<option " + CcdOption() + "/>";
  EXPECT_GT(CompareProbeContacts(
                ProbeModel(R"(<geom size=".02"/>)", flex),
                ProbeModel(R"(<geom type="ellipsoid" size=".02 .02 .02"/>)",
                           flex, ccd)),
            50);
}

TEST_F(MjCollisionTest, Flex3DLargeScaleDistances) {
  auto run = [](const std::string& xml) -> std::pair<MjModelPtr, MjDataPtr> {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = m ? MakeData(m) : MjDataPtr();
    if (d) {
      mj_fwdPosition(m.get(), d.get());
    }
    return {std::move(m), std::move(d)};
  };
  auto make_xml = [](const std::string& geom_pos, const std::string& geom,
                     const std::string& radius, const std::string& points) {
    const std::string pos_attr =
        geom_pos.empty() ? "" : " pos=\"" + geom_pos + "\"";
    return std::string(R"(
<mujoco>
  <worldbody>
    <body)") +
           pos_attr + R"(>
      <freejoint/>
      )" + geom +
           R"(
    </body>
    <flexcomp name="tet" type="direct" dim="3" radius=")" +
           radius + R"(" point=")" + points + R"(" element="0 1 2 3">
      <pin id="0 1 2 3"/>
      <contact selfcollide="none"/>
    </flexcomp>
  </worldbody>
</mujoco>
)";
  };

  // Sphere vs tetrahedron with core distance 2.5e5 > sqrt(mjMAXVAL).
  const std::string sph_pts = "0 0 0  1e5 0 0  0 1e5 0  0 0 1e5";
  {
    auto [m, d] = run(
        make_xml("0 0 -2.5e5", R"(<geom size="2e5" mass="1"/>)", "0", sph_pts));
    ASSERT_THAT(d.get(), NotNull());
    EXPECT_EQ(d->ncon, 0);
  }
  {
    // Inside the vertex AABB so broadphase invokes capsuleTetrahedron, while
    // Euclidean distance 1.2e5 * sqrt(3) > 2e5.
    auto [m, d] = run(make_xml("-1.2e5 -1.2e5 -1.2e5",
                               R"(<geom size="2e5" mass="1"/>)", "0", sph_pts));
    ASSERT_THAT(d.get(), NotNull());
    EXPECT_EQ(d->ncon, 0);
  }
  {
    auto [m, d] = run(
        make_xml("0 0 -2.5e5", R"(<geom size="3e5" mass="1"/>)", "0", sph_pts));
    ASSERT_THAT(d.get(), NotNull());
    ASSERT_EQ(d->ncon, 1);
    EXPECT_LT(d->contact[0].dist, 0);
    EXPECT_MJTNUM_EQ(d->contact[0].dist, -5e4);
    EXPECT_MJTNUM_EQ(d->contact[0].frame[0], 0);
    EXPECT_MJTNUM_EQ(d->contact[0].frame[1], 0);
    EXPECT_MJTNUM_EQ(d->contact[0].frame[2], 1);
    EXPECT_MJTNUM_EQ(mju_norm3(d->contact[0].frame), 1);
  }

  // Box vs tetrahedron (vertex KKT path) with core distance 2e5 * sqrt(2).
  {
    const std::string kkt_pts =
        "0 1.2e6 1.2e6  1e6 2.2e6 1.2e6  0 1.2e6 2.2e6  0 2.2e6 2.2e6";
    auto [m, d] =
        run(make_xml("", R"(<geom type="box" size="1e6 1e6 1e6" mass="1"/>)",
                     "5e5", kkt_pts));
    ASSERT_THAT(d.get(), NotNull());
    ASSERT_EQ(d->ncon, 1);
    const mjtNum s2 = mju_sqrt(static_cast<mjtNum>(2));
    EXPECT_LT(d->contact[0].dist, 0);
    EXPECT_MJTNUM_EQ(d->contact[0].dist, static_cast<mjtNum>(2e5) * s2 - 5e5);
    EXPECT_MJTNUM_EQ(d->contact[0].frame[0], 0);
    EXPECT_NEAR(d->contact[0].frame[1], 1 / s2, MjTol(1e-15, 6e-7));
    EXPECT_NEAR(d->contact[0].frame[2], 1 / s2, MjTol(1e-15, 6e-7));
    EXPECT_MJTNUM_EQ(mju_norm3(d->contact[0].frame), 1);
  }

  // Asymmetric skewed box-edge vs tet-edge pair at L = 1e6 (enters segTriangle
  // fallback): closest points are (1e6, 1e6, 0.2e6) and (1.24e6, 1.12e6,
  // 0.2e6), with core distance 1.2e5 * sqrt(5) and normal (2, 1, 0) / sqrt(5).
  const std::string edge_pts =
      "0.8e6 2e6 0.2e6  1.8e6 0 0.2e6  2.2e6 1.8e6 0.8e6  2e6 2.2e6 -0.4e6";
  {
    auto [m, d] =
        run(make_xml("", R"(<geom type="box" size="1e6 1e6 1e6" mass="1"/>)",
                     "2e5", edge_pts));
    ASSERT_THAT(d.get(), NotNull());
    EXPECT_EQ(d->ncon, 0);
  }
  {
    auto [m, d] =
        run(make_xml("", R"(<geom type="box" size="1e6 1e6 1e6" mass="1"/>)",
                     "5e5", edge_pts));
    ASSERT_THAT(d.get(), NotNull());
    ASSERT_EQ(d->ncon, 1);
    const mjtNum s5 = mju_sqrt(static_cast<mjtNum>(5));
    EXPECT_LT(d->contact[0].dist, 0);
    EXPECT_MJTNUM_EQ(d->contact[0].dist, static_cast<mjtNum>(1.2e5) * s5 - 5e5);
    EXPECT_NEAR(d->contact[0].frame[0], 2 / s5, MjTol(2e-15, 6e-7));
    EXPECT_NEAR(d->contact[0].frame[1], 1 / s5, MjTol(1e-15, 3e-7));
    EXPECT_NEAR(d->contact[0].frame[2], 0, MjTol(9e-15, 5e-6));
    EXPECT_NEAR(d->contact[0].pos[2], 2e5, MjTol(3e-9, 2));
    EXPECT_NEAR(mju_norm3(d->contact[0].frame), 1, MjTol(2e-15, 1e-6));
  }
}

TEST_F(MjCollisionTest, Flex3DSphereFlatElementMatchesConvex) {
  // nearly flat tetrahedron, which is too thin for the analytic path: sphere
  // matches GJK/EPA with an ellipsoid of equal radii (the analytic path would
  // also match in double precision; the Warp test_degenerate_tetrahedron checks
  // that it rejects the element)
  const std::string flex = R"(
      <flexcomp name="tet" type="direct" dim="3" radius=".005" mass="1"
                point="0 0 0  .1 0 0  0 .1 0  .03 .03 1e-8" element="0 1 2 3">
        <contact selfcollide="none"/>
      </flexcomp>)";
  const std::string ccd = "<option " + CcdOption() + "/>";
  EXPECT_GT(CompareProbeContacts(
                ProbeModel(R"(<geom size=".02"/>)", flex, ccd),
                ProbeModel(R"(<geom type="ellipsoid" size=".02 .02 .02"/>)",
                           flex, ccd)),
            20);
}

// expects a single contact between the probe at the free joint pose qpos and
// the unit tetrahedron with vertices pos, pos + (1, 0, 0), pos + (0, 1, 0),
// pos + (0, 0, 1), with the given distance and normal (from the probe to the
// tetrahedron)
void ExpectUnitTetrahedronContact(const char* probe, const char* pos,
                                  const mjtNum qpos[7], mjtNum dist,
                                  const mjtNum normal[3], mjtNum tol) {
  const std::string flex = std::string(R"(
      <flexcomp name="tet" type="direct" dim="3" radius="0" mass="1" pos=")") +
                           pos + R"("
                point="0 0 0  1 0 0  0 1 0  0 0 1" element="0 1 2 3">
        <contact selfcollide="none"/>
      </flexcomp>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(ProbeModel(probe, flex).c_str(), error,
                                     sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mju_copy(d->qpos, qpos, 7);
  mj_fwdPosition(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, dist, tol);
  for (int k = 0; k < 3; k++) {
    EXPECT_NEAR(d->contact[0].frame[k], normal[k], tol);
  }
}

TEST_F(MjCollisionTest, Flex3DSphereCenterOnFace) {
  // sphere centers on the face x + y + z = 1, on either side of it within
  // rounding, also far from the origin: the normal is the face normal and the
  // depth is the radius
  const mjtNum s3 = 1 / mju_sqrt(3.0);
  const mjtNum normal[3] = {-s3, -s3, -s3};
  const mjtNum w[5][3] = {{.2, .3, .5},
                          {.6, .2, .2},
                          {.25, .5, .25},
                          {s3 * s3, s3 * s3, s3 * s3},
                          {.45, .1, .45}};
  struct {
    const char* str;
    mjtNum val[3];
  } offsets[2] = {{"0 0 0", {0, 0, 0}}, {"100 -50 30", {100, -50, 30}}};
  for (const auto& offset : offsets) {
    for (const auto& wi : w) {
      SCOPED_TRACE(offset.str);
      mjtNum qpos[7] = {0, 0, 0, 1, 0, 0, 0};
      for (int k = 0; k < 3; k++) {
        qpos[k] = offset.val[k] + wi[k];
      }
      ExpectUnitTetrahedronContact(R"(<geom size=".1"/>)", offset.str, qpos,
                                   -.1, normal, MjTol(1e-10, 1e-4));
    }
  }
}

TEST_F(MjCollisionTest, Flex3DSphereCapsuleNearTouchingNormals) {
  // probes whose center or axis passes just outside the unit tetrahedron: the
  // normals are exact, for a closest point at a vertex, inside an edge and
  // inside a face
  const mjtNum s2 = 1 / mju_sqrt(2.0), s3 = 1 / mju_sqrt(3.0);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // sphere near vertex (0, 0, 0)
  {
    const mjtNum qpos[7] = {-5e-6, -5e-6, -5e-6, 1, 0, 0, 0};
    const mjtNum normal[3] = {s3, s3, s3};
    ExpectUnitTetrahedronContact(R"(<geom size=".01"/>)", "0 0 0", qpos,
                                 5e-6 * mju_sqrt(3.0) - .01, normal, tol);
  }

  // capsule along (0, 1, -1) crossing just outside edge x, rotated by -135
  // degrees about x
  {
    const mjtNum qpos[7] = {
        .5, -5e-6, -5e-6, mju_cos(-3 * mjPI / 8), mju_sin(-3 * mjPI / 8), 0, 0};
    const mjtNum normal[3] = {0, s2, s2};
    ExpectUnitTetrahedronContact(R"(<geom type="capsule" size=".05 .14"/>)",
                                 "0 0 0", qpos, 5e-6 * mju_sqrt(2.0) - .05,
                                 normal, tol);
  }

  // capsule along x just below face z = 0, overhanging the tetrahedron
  {
    const mjtNum qpos[7] = {0, .5, -1e-7, s2, 0, s2, 0};
    const mjtNum normal[3] = {0, 0, 1};
    ExpectUnitTetrahedronContact(R"(<geom type="capsule" size=".01 5"/>)",
                                 "0 0 0", qpos, 1e-7 - .01, normal, tol);
  }
}

TEST_F(MjCollisionTest, Flex3DBoxExactFeaturesAndLargeCoords) {
  const mjtNum s3 = 1 / mju_sqrt(3.0);
  const mjtNum tol = MjTol(1e-10, 1e-4);

  // Box corner poking into diagonal face x + y + z = 1 (also at large offset).
  for (const auto& [offset_str, off] :
       std::vector<std::pair<const char*, std::array<mjtNum, 3>>>{
           {"0 0 0", {0, 0, 0}}, {"100 -50 30", {100, -50, 30}}}) {
    SCOPED_TRACE(offset_str);
    // Box half-size 0.1; corner (-0.1, -0.1, -0.1) placed at (0.3, 0.3, 0.35),
    // which is 0.05/sqrt(3) inside x + y + z = 1 along (-1,-1,-1)/sqrt(3).
    const mjtNum qpos[7] = {off[0] + mjtNum{0.4},
                            off[1] + mjtNum{0.4},
                            off[2] + mjtNum{0.45},
                            1,
                            0,
                            0,
                            0};
    const mjtNum normal[3] = {-s3, -s3, -s3};
    ExpectUnitTetrahedronContact(R"(<geom type="box" size=".1 .1 .1"/>)",
                                 offset_str, qpos, -0.05 * s3, normal, tol);
  }

  // Box flat face pressing into bottom tet face z = 0 (penetrating by 0.02).
  {
    const mjtNum qpos[7] = {0.25, 0.25, -0.08, 1, 0, 0, 0};
    const mjtNum normal[3] = {0, 0, 1};
    ExpectUnitTetrahedronContact(R"(<geom type="box" size=".1 .1 .1"/>)",
                                 "0 0 0", qpos, -0.02, normal, tol);
  }

  // Degenerate flat tetrahedron falls back cleanly to CCD and matches box mesh.
  {
    const std::string flex = R"(
        <flexcomp name="tet" type="direct" dim="3" radius=".005" mass="1"
                  point="0 0 0  .1 0 0  0 .1 0  .03 .03 1e-8" element="0 1 2 3">
          <contact selfcollide="none"/>
        </flexcomp>)";
    const std::string ccd = "<option " + CcdOption() + "/>";
    MjModelPtr m = LoadModelFromString(
        ProbeModel(R"(<geom type="box" size=".02 .02 .02"/>)", flex, ccd)
            .c_str(),
        nullptr, 0);
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    d->qpos[0] = 0.03;
    d->qpos[1] = 0.03;
    d->qpos[2] = 0.01;
    mj_fwdPosition(m.get(), d.get());
    EXPECT_EQ(d->ncon, 1);
    EXPECT_NEAR(d->contact[0].dist, -0.015, MjTol(1e-6, 1e-4));
  }
}

TEST_F(MjCollisionTest, Flex2DTriTriMatchesConvex) {
  // Compare analytic triangleTriangle (via mj_fwdPosition) against reference
  // GJK/EPA (mjc_ccd) across random 3D, coplanar, parallel-edge, and asymmetric
  // radius/margin poses, plus swap symmetry.
  auto run_suite = [](mjtNum r1, mjtNum r2, mjtNum margin) {
    auto make_model = [](mjtNum rad1, mjtNum rad2, mjtNum marg) {
      char xml[1024];
      std::snprintf(xml, sizeof(xml), R"(
        <mujoco>
          <option ccd_tolerance="1e-12" ccd_iterations="200">
            <flag multiccd="disable"/>
          </option>
          <worldbody>
            <flexcomp name="f1" type="direct" dim="2" radius="%.6g" mass="1"
                      point="0 0 0  .1 0 0  0 .1 0" element="0 1 2">
              <contact selfcollide="none" margin="%.6g"/>
            </flexcomp>
            <flexcomp name="f2" type="direct" dim="2" radius="%.6g" mass="1"
                      point="0 0 0  .1 0 0  0 .1 0" element="0 1 2">
              <contact selfcollide="none" margin="0"/>
            </flexcomp>
          </worldbody>
        </mujoco>)",
                    (double)rad1, (double)marg, (double)rad2);
      return LoadModelFromString(xml, nullptr, 0);
    };
    MjModelPtr m = make_model(r1, r2, margin);
    MjModelPtr m_swap = make_model(r2, r1, margin);
    ASSERT_THAT(m.get(), NotNull());
    ASSERT_THAT(m_swap.get(), NotNull());
    MjDataPtr d = MakeData(m);
    MjDataPtr d_swap = MakeData(m_swap);
    mj_fwdPosition(m.get(), d.get());
    mj_fwdPosition(m_swap.get(), d_swap.get());

    const mjtNum vref[3][3] = {{0, 0, 0}, {0.1, 0, 0}, {0, 0.1, 0}};
    const mjtNum v1_0[3][3] = {{0, 0, 0}, {0.1, 0, 0}, {0.02, 0.09, 0}};
    const mjtNum v2_0[3][3] = {{0, 0, 0}, {0.08, 0.01, 0}, {-0.01, 0.07, 0}};
    // Edge 0 is parallel to v1_0's edge 0 (for real small-angle sweeps).
    const mjtNum v2_par[3][3] = {{0, 0, 0}, {0.1, 0, 0}, {0.01, 0.07, 0}};
    auto dist_to_tri = [](const mjtNum pt[3], const mjtNum t[3][3]) -> mjtNum {
      auto sub = [](mjtNum o[3], const mjtNum u[3], const mjtNum v[3]) {
        o[0] = u[0] - v[0];
        o[1] = u[1] - v[1];
        o[2] = u[2] - v[2];
      };
      mjtNum ab[3], ac[3], ap[3], bp[3], cp[3], cl[3], dif[3];
      sub(ab, t[1], t[0]);
      sub(ac, t[2], t[0]);
      sub(ap, pt, t[0]);
      mjtNum d1 = mju_dot3(ab, ap), d2 = mju_dot3(ac, ap);
      if (d1 <= 0 && d2 <= 0) {
        return mju_norm3(ap);
      }
      sub(bp, pt, t[1]);
      mjtNum d3 = mju_dot3(ab, bp), d4 = mju_dot3(ac, bp);
      if (d3 >= 0 && d4 <= d3) {
        return mju_norm3(bp);
      }
      mjtNum vc = d1 * d4 - d3 * d2;
      if (vc <= 0 && d1 >= 0 && d3 <= 0) {
        mjtNum v = d1 / (d1 - d3);
        mju_addScl3(cl, t[0], ab, v);
        sub(dif, pt, cl);
        return mju_norm3(dif);
      }
      sub(cp, pt, t[2]);
      mjtNum d5 = mju_dot3(ab, cp), d6 = mju_dot3(ac, cp);
      if (d6 >= 0 && d5 <= d6) {
        return mju_norm3(cp);
      }
      mjtNum vb = d5 * d2 - d1 * d6;
      if (vb <= 0 && d2 >= 0 && d6 <= 0) {
        mjtNum w = d2 / (d2 - d6);
        mju_addScl3(cl, t[0], ac, w);
        sub(dif, pt, cl);
        return mju_norm3(dif);
      }
      mjtNum va = d3 * d6 - d5 * d4;
      if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
        mjtNum w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        mjtNum bc[3];
        sub(bc, t[2], t[1]);
        mju_addScl3(cl, t[1], bc, w);
        sub(dif, pt, cl);
        return mju_norm3(dif);
      }
      mjtNum denom = 1 / (va + vb + vc);
      mjtNum v = vb * denom, w = vc * denom;
      for (int k = 0; k < 3; k++) {
        cl[k] = t[0][k] + v * ab[k] + w * ac[k];
      }
      sub(dif, pt, cl);
      return mju_norm3(dif);
    };
    auto set_verts = [&](const mjModel* mod, mjData* dat, int f,
                         const mjtNum cur[3][3]) {
      for (int i = 0; i < 3; i++) {
        int b = mod->flex_vertbodyid[mod->flex_vertadr[f] + i];
        int qadr = mod->jnt_qposadr[mod->body_jntadr[b]];
        for (int k = 0; k < 3; k++) {
          dat->qpos[qadr + k] = cur[i][k] - vref[i][k];
        }
      }
    };

    std::vector<uint8_t> ccd_buf(mjc_ccdSize(0, 0, 200));
    auto run_ccd = [&](const mjModel* mod, const mjData* dat,
                       mjPreContact* out) {
      mjCCDObj obj1, obj2;
      mjc_initCCDObj(&obj1, mod, dat, -1, margin);
      mjc_initCCDObj(&obj2, mod, dat, -1, margin);
      obj1.flex = 0;
      obj1.elem = 0;
      obj1.vert = -1;
      obj1.data.flex.vert_xpos += 3 * mod->flex_vertadr[0];
      obj1.data.flex.aabb += 6 * mod->flex_elemadr[0];
      obj1.data.flex.elem += mod->flex_elemdataadr[0];
      obj2.flex = 1;
      obj2.elem = 0;
      obj2.vert = -1;
      obj2.data.flex.vert_xpos += 3 * mod->flex_vertadr[1];
      obj2.data.flex.aabb += 6 * mod->flex_elemadr[1];
      obj2.data.flex.elem += mod->flex_elemdataadr[1];

      mjCCDConfig cfg;
      cfg.max_iterations = 200;
      cfg.tolerance = MjEps(1e-10, 1e-5);
      cfg.max_contacts = 1;
      cfg.dist_cutoff = 0;
      cfg.npolygonmax = 0;
      cfg.nmeshdegmax = 0;
      cfg.buffer = ccd_buf.data();
      mjCCDStatus status;
      if (mjc_ccd(&cfg, &status, &obj1, &obj2) < 0 && status.nx > 0) {
        out->dist = margin + status.dist[0];
        mju_add3(out->pos, status.x1, status.x2);
        mju_scl3(out->pos, out->pos, 0.5);
        mju_copy3(out->normal, status.normal);
        return 1;
      }
      return 0;
    };

    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> u_pos(-0.12, 0.12);
    std::uniform_real_distribution<double> u_ang(-3.14159265, 3.14159265);
    std::uniform_real_distribution<double> u_norm(-1.0, 1.0);
    const mjtNum dist_tol = MjTol(1e-6, 5e-4);
    const mjtNum nrm_tol = MjTol(1e-4, 5e-3);
    const mjtNum wit_tol = MjTol(1e-5, 5e-4);
    int n_sep_hit = 0, n_pen_hit = 0, n_miss = 0;

    for (int trial = 0; trial < 800; trial++) {
      mjtNum a[3][3], b[3][3];
      for (int i = 0; i < 3; i++) {
        mju_copy3(a[i], v1_0[i]);
      }
      mjtNum q[4];
      mjtNum shift[3];
      const mjtNum(*v2_src)[3] = v2_0;
      if (trial < 480) {
        // general 3D random orientation + translation
        for (int k = 0; k < 4; k++) q[k] = u_norm(rng);
        mju_normalize4(q);
        for (int k = 0; k < 3; k++) shift[k] = u_pos(rng);
      } else if (trial < 620) {
        // coplanar 2D poses (z = 0, like gripper_2d)
        mjtNum ang = u_ang(rng);
        q[0] = mju_cos(ang / 2);
        q[1] = 0;
        q[2] = 0;
        q[3] = mju_sin(ang / 2);
        shift[0] = u_pos(rng);
        shift[1] = u_pos(rng);
        shift[2] = 0;
      } else if (trial < 700) {
        // nearly-parallel planes separated by small z
        mjtNum ang = u_ang(rng);
        q[0] = mju_cos(ang / 2);
        q[1] = mjtNum{1e-4} * u_norm(rng);
        q[2] = mjtNum{1e-4} * u_norm(rng);
        q[3] = mju_sin(ang / 2);
        mju_normalize4(q);
        shift[0] = u_pos(rng);
        shift[1] = u_pos(rng);
        shift[2] = mjtNum{0.015} * u_norm(rng);
      } else if (trial < 760) {
        // genuine nearly-parallel edges (theta in [1e-6, 1e-2], incl. reversed)
        v2_src = v2_par;
        mjtNum tilt = u_ang(rng);
        mjtNum yaw =
            mju_pow(mjtNum{10},
                    mjtNum{-6} + mjtNum{4} * (mjtNum{0.5} * (u_norm(rng) + 1)));
        if (trial % 2) yaw = -yaw;
        if (trial % 4 >= 2) yaw += mjtNum{3.141592653589793};
        mjtNum q1[4] = {mju_cos(tilt / 2), mju_sin(tilt / 2), 0, 0};
        mjtNum q2[4] = {mju_cos(yaw / 2), 0, 0, mju_sin(yaw / 2)};
        mju_mulQuat(q, q2, q1);
        shift[0] = mjtNum{0.05} * u_norm(rng);
        shift[1] = mjtNum{0.01} * u_norm(rng);
        shift[2] = mjtNum{0.01} * u_norm(rng);
      } else {
        // grid-aligned random coordinates to force exact geometric ties
        std::uniform_int_distribution<int> u_grid(-4, 4);
        for (int i = 0; i < 3; i++) {
          for (int k = 0; k < 3; k++) {
            a[i][k] = mjtNum{0.025} * u_grid(rng);
            b[i][k] = mjtNum{0.025} * u_grid(rng);
          }
        }
        q[0] = 1;
        q[1] = q[2] = q[3] = 0;
        shift[0] = shift[1] = shift[2] = 0;
      }
      if (trial < 760) {
        mjtNum mat[9];
        mju_quat2Mat(mat, q);
        for (int i = 0; i < 3; i++) {
          mju_mulMatVec3(b[i], mat, v2_src[i]);
          mju_addTo3(b[i], shift);
        }
      }
      // Apply a shared random SO(3) rotation + non-power-of-2 offset to both
      // triangles so axis alignment never masks rounding bugs.
      mjtNum q_glob[4], mat_glob[9];
      for (int k = 0; k < 4; k++) q_glob[k] = u_norm(rng);
      mju_normalize4(q_glob);
      mju_quat2Mat(mat_glob, q_glob);
      mjtNum off_glob[3] = {static_cast<mjtNum>(0.37 * u_norm(rng)),
                            static_cast<mjtNum>(-0.73 * u_norm(rng)),
                            static_cast<mjtNum>(1.19 * u_norm(rng))};
      for (int i = 0; i < 3; i++) {
        mjtNum ta[3], tb[3];
        mju_mulMatVec3(ta, mat_glob, a[i]);
        mju_mulMatVec3(tb, mat_glob, b[i]);
        mju_add3(a[i], ta, off_glob);
        mju_add3(b[i], tb, off_glob);
      }
      set_verts(m.get(), d.get(), 0, a);
      set_verts(m.get(), d.get(), 1, b);
      mj_fwdPosition(m.get(), d.get());

      mjPreContact con_ccd;
      int na = d->ncon;
      int nc = run_ccd(m.get(), d.get(), &con_ccd);

      // Skip grazing boundary within tolerance where strict < margin can flip.
      if (na != nc) {
        mjtNum dd = (na > 0) ? d->contact[0].dist : con_ccd.dist;
        EXPECT_NEAR(dd, margin, dist_tol) << "trial=" << trial;
        continue;
      }
      if (na == 0) {
        n_miss++;
        continue;
      }
      EXPECT_EQ(na, 1);
      const mjContact& ca = d->contact[0];
      // Grid-aligned touching ties (trial >= 760) with rsum > 0 hit EPA's
      // ~2.5e-6 rounded-polytope floor; analytic dist is exact and checked by
      // the self-contained MTV invariant below.
      EXPECT_NEAR(ca.dist, con_ccd.dist,
                  trial >= 760 ? MjTol(5e-6, 5e-4) : dist_tol)
          << "trial=" << trial;

      // Self-contained witness and MTV invariants independent of mjc_ccd:
      // reconstruct p1, p2 and check dist(p1, T1), dist(p2, T2), and MTV gap.
      EXPECT_NEAR(mju_norm3(ca.frame), 1, MjTol(1e-10, 1e-5))
          << "trial=" << trial;
      mjtNum p1_rec[3], p2_rec[3];
      for (int k = 0; k < 3; k++) {
        p1_rec[k] = ca.pos[k] - (r1 + mjtNum{0.5} * ca.dist) * ca.frame[k];
        p2_rec[k] = ca.pos[k] + (r2 + mjtNum{0.5} * ca.dist) * ca.frame[k];
      }
      EXPECT_LE(dist_to_tri(p1_rec, a), wit_tol) << "trial=" << trial;
      EXPECT_LE(dist_to_tri(p2_rec, b), wit_tol) << "trial=" << trial;
      mjtNum max_t1 =
          mjMAX(mju_dot3(a[0], ca.frame),
                mjMAX(mju_dot3(a[1], ca.frame), mju_dot3(a[2], ca.frame)));
      mjtNum min_t2 =
          mjMIN(mju_dot3(b[0], ca.frame),
                mjMIN(mju_dot3(b[1], ca.frame), mju_dot3(b[2], ca.frame)));
      EXPECT_NEAR(min_t2 - max_t1, ca.dist + r1 + r2, wit_tol)
          << "trial=" << trial;

      if (ca.dist > -(r1 + r2) + 1e-4) {
        n_sep_hit++;
        // Separated cores have a unique global normal.
        EXPECT_GT(mju_dot3(ca.frame, con_ccd.normal), 1 - nrm_tol)
            << "trial=" << trial << " dist=" << ca.dist;
      } else {
        n_pen_hit++;
        // Intersecting cores: coplanar overlap allows +-n1.
        if (trial >= 480 && trial < 620) {
          EXPECT_GT(std::abs(mju_dot3(ca.frame, con_ccd.normal)), 1 - nrm_tol)
              << "trial=" << trial;
        }
      }

      // Bit-exact antisymmetry under swapping (f1, e1) <-> (f2, e2).
      set_verts(m_swap.get(), d_swap.get(), 0, b);
      set_verts(m_swap.get(), d_swap.get(), 1, a);
      mj_fwdPosition(m_swap.get(), d_swap.get());
      ASSERT_EQ(d_swap->ncon, 1) << "trial=" << trial;
      const mjContact& cs = d_swap->contact[0];
      EXPECT_EQ(ca.dist, cs.dist);
      for (int k = 0; k < 3; k++) {
        EXPECT_EQ(ca.pos[k], cs.pos[k]);
        EXPECT_EQ(ca.frame[k], -cs.frame[k]);
      }
    }
    EXPECT_GT(n_miss, 50);
    if (r1 + r2 + margin > 0) {
      EXPECT_GT(n_sep_hit, 30);
    }
    EXPECT_GT(n_pen_hit, 30);
  };

  {
    SCOPED_TRACE("zero_radius");
    run_suite(0, 0, 0);
  }
  {
    SCOPED_TRACE("equal_radius");
    run_suite(0.005, 0.005, 0);
  }
  {
    SCOPED_TRACE("asym_radius_margin");
    run_suite(0.003, 0.009, 0.005);
  }
}

TEST_F(MjCollisionTest, Flex2DTriTriExactFeaturesAndLargeCoords) {
  const mjtNum tol = MjTol(1e-10, 1e-4);

  auto eval_pair = [&](const mjtNum a[3][3], mjtNum r1, const mjtNum b[3][3],
                       mjtNum r2, mjtNum margin, mjContact* out) {
    char xml[2048];
    std::snprintf(xml, sizeof(xml), R"(
      <mujoco>
        <worldbody>
          <flexcomp name="f1" type="direct" dim="2" radius="%.6g" mass="1"
                    point="%.17g %.17g %.17g  %.17g %.17g %.17g
                           %.17g %.17g %.17g"
                    element="0 1 2">
            <contact selfcollide="none" margin="%.6g"/>
          </flexcomp>
          <flexcomp name="f2" type="direct" dim="2" radius="%.6g" mass="1"
                    point="%.17g %.17g %.17g  %.17g %.17g %.17g
                           %.17g %.17g %.17g"
                    element="0 1 2">
            <contact selfcollide="none" margin="0"/>
          </flexcomp>
        </worldbody>
      </mujoco>)",
                  (double)r1, (double)a[0][0], (double)a[0][1], (double)a[0][2],
                  (double)a[1][0], (double)a[1][1], (double)a[1][2],
                  (double)a[2][0], (double)a[2][1], (double)a[2][2],
                  (double)margin, (double)r2, (double)b[0][0], (double)b[0][1],
                  (double)b[0][2], (double)b[1][0], (double)b[1][1],
                  (double)b[1][2], (double)b[2][0], (double)b[2][1],
                  (double)b[2][2]);
    MjModelPtr m = LoadModelFromString(xml, nullptr, 0);
    EXPECT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    if (d->ncon > 0 && out) {
      *out = d->contact[0];
    }
    return d->ncon;
  };

  // 1. Vertex-face separated & penetrating, also at large world offset.
  for (const std::array<mjtNum, 3>& off :
       std::vector<std::array<mjtNum, 3>>{{0, 0, 0}, {100, -50, 30}}) {
    mjtNum a[3][3] = {{off[0], off[1], off[2]},
                      {off[0] + 1, off[1], off[2]},
                      {off[0], off[1] + 1, off[2]}};
    // Separated along +z by 0.004 with r1=0.003, r2=0.005 -> dist = -0.004.
    mjtNum b_sep[3][3] = {
        {off[0] + mjtNum{0.25}, off[1] + mjtNum{0.25}, off[2] + mjtNum{0.004}},
        {off[0] + mjtNum{0.25}, off[1] + mjtNum{0.75}, off[2] + mjtNum{0.5}},
        {off[0] + mjtNum{0.75}, off[1] + mjtNum{0.25}, off[2] + mjtNum{0.5}}};
    mjContact c;
    ASSERT_EQ(eval_pair(a, 0.003, b_sep, 0.005, 0, &c), 1);
    EXPECT_NEAR(c.dist, -0.004, tol);
    EXPECT_NEAR(c.frame[0], 0, tol);
    EXPECT_NEAR(c.frame[1], 0, tol);
    EXPECT_NEAR(c.frame[2], 1, tol);
    EXPECT_NEAR(c.pos[0], off[0] + 0.25, tol);
    EXPECT_NEAR(c.pos[1], off[1] + 0.25, tol);
    EXPECT_NEAR(c.pos[2], off[2] + 0.001, tol);

    // Penetrating vertex at z = -0.02 with r1=0.003, r2=0.005 -> dist = -0.028.
    mjtNum b_pen[3][3] = {
        {off[0] + mjtNum{0.25}, off[1] + mjtNum{0.25}, off[2] - mjtNum{0.02}},
        {off[0] + mjtNum{0.25}, off[1] + mjtNum{0.75}, off[2] + mjtNum{0.5}},
        {off[0] + mjtNum{0.75}, off[1] + mjtNum{0.25}, off[2] + mjtNum{0.5}}};
    ASSERT_EQ(eval_pair(a, 0.003, b_pen, 0.005, 0, &c), 1);
    EXPECT_NEAR(c.dist, -0.028, tol);
    EXPECT_NEAR(c.frame[0], 0, tol);
    EXPECT_NEAR(c.frame[1], 0, tol);
    EXPECT_NEAR(c.frame[2], 1, tol);
  }

  // 2. Skew edge-edge crossing (separated by 0.003 along z, r1=r2=0.004).
  {
    mjtNum a[3][3] = {{-1, 0, 0}, {1, 0, 0}, {0, 0, -1}};
    mjtNum b[3][3] = {{0, -1, 0.003}, {0, 1, 0.003}, {0, 0, 1.003}};
    mjContact c;
    ASSERT_EQ(eval_pair(a, 0.004, b, 0.004, 0, &c), 1);
    EXPECT_NEAR(c.dist, -0.005, tol);
    EXPECT_NEAR(c.frame[0], 0, tol);
    EXPECT_NEAR(c.frame[1], 0, tol);
    EXPECT_NEAR(c.frame[2], 1, tol);
    EXPECT_NEAR(c.pos[0], 0, tol);
    EXPECT_NEAR(c.pos[1], 0, tol);
    EXPECT_NEAR(c.pos[2], 0.0015, tol);
  }

  // 3. Coplanar in-plane separation (like gripper_2d) -> in-plane normal +x.
  {
    mjtNum a[3][3] = {{-0.1, 0, 0}, {0, 0, 0}, {-0.05, 0.1, 0}};
    mjtNum b[3][3] = {{0.003, -0.05, 0}, {0.003, 0.05, 0}, {0.1, 0, 0}};
    mjContact c;
    ASSERT_EQ(eval_pair(a, 0.004, b, 0.004, 0, &c), 1);
    EXPECT_NEAR(c.dist, -0.005, tol);
    EXPECT_NEAR(c.frame[0], 1, tol);
    EXPECT_NEAR(c.frame[1], 0, tol);
    EXPECT_NEAR(c.frame[2], 0, tol);
  }

  // 4. Degenerate (collinear) triangle falls back cleanly to mjc_ConvexElem.
  {
    mjtNum a[3][3] = {{0, 0, 0}, {0.1, 0, 0}, {0.05, 0, 0}};
    mjtNum b[3][3] = {
        {0, -0.05, 0.004}, {0.1, -0.05, 0.004}, {0.05, 0.05, 0.004}};
    mjContact c;
    ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
    EXPECT_NEAR(c.dist, -0.006, MjTol(1e-6, 1e-4));
  }

  // Helper to rotate+translate a pair by an arbitrary SO(3) + offset.
  auto make_rot = [](int idx, mjtNum mat[9], mjtNum off[3]) {
    mjtNum a1 = mjtNum{0.73} * idx + mjtNum{0.41};
    mjtNum a2 = mjtNum{1.19} * idx + mjtNum{0.83};
    mjtNum a3 = mjtNum{0.57} * idx + mjtNum{1.27};
    mjtNum q1[4] = {mju_cos(a1 / 2), mju_sin(a1 / 2), 0, 0};
    mjtNum q2[4] = {mju_cos(a2 / 2), 0, mju_sin(a2 / 2), 0};
    mjtNum q3[4] = {mju_cos(a3 / 2), 0, 0, mju_sin(a3 / 2)};
    mjtNum qt[4], q[4];
    mju_mulQuat(qt, q2, q1);
    mju_mulQuat(q, q3, qt);
    mju_quat2Mat(mat, q);
    off[0] = mjtNum{0.37} * (idx % 5 - 2);
    off[1] = mjtNum{-0.61} * (idx % 3 - 1);
    off[2] = mjtNum{0.89} * (idx % 4 - 1);
  };
  auto xform = [](mjtNum dst[3][3], const mjtNum src[3][3], const mjtNum mat[9],
                  const mjtNum off[3]) {
    for (int i = 0; i < 3; i++) {
      mju_mulMatVec3(dst[i], mat, src[i]);
      mju_addTo3(dst[i], off);
    }
  };

  // 5. Rotated orthogonal skew edges near z ~ touch: never falls through to
  //    Regime 2 with stale face best_gap.
  {
    const mjtNum touch_scale = MjEps(1e-12, 1e-6);
    const mjtNum zs[] = {mjtNum{0.2} * touch_scale, mjtNum{0.9} * touch_scale,
                         mjtNum{1.0} * touch_scale, mjtNum{1.5} * touch_scale,
                         mjtNum{5.0} * touch_scale};
    for (int zi = 0; zi < 5; zi++) {
      mjtNum a0[3][3] = {{-0.5, 0, 0}, {0.5, 0, 0}, {0, 0, -0.5}};
      mjtNum b0[3][3] = {{0, -0.5, zs[zi]}, {0, 0.5, zs[zi]}, {0, 0, 0.5}};
      for (int r = 0; r < 10; r++) {
        mjtNum mat[9], off[3], a[3][3], b[3][3];
        make_rot(r + 10 * zi, mat, off);
        xform(a, a0, mat, off);
        xform(b, b0, mat, off);
        mjContact c;
        ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
        EXPECT_NEAR(c.dist, zs[zi] - mjtNum{0.01}, MjTol(1e-8, 1e-4));
        mjtNum z_rot[3] = {mat[2], mat[5], mat[8]};
        EXPECT_GT(mju_dot3(c.frame, z_rot), mjtNum{0.999});
      }
    }
  }

  // 6. Rotated coplanar inner-in-outer triangle, 6-gon Star-of-David overlap,
  //    and +-eps clip-edge continuity (no 1-ULP EE win or vertex-avg jump).
  {
    const mjtNum outer0[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    const mjtNum inner0[3][3] = {{0.2, 0.2, 0}, {0.3, 0.2, 0}, {0.2, 0.3, 0}};
    const mjtNum inner_cen[3] = {mjtNum{0.7 / 3.0}, mjtNum{0.7 / 3.0}, 0};
    for (int r = 0; r < 20; r++) {
      mjtNum mat[9], off[3], a[3][3], b[3][3], exp_pos[3];
      make_rot(r, mat, off);
      xform(a, outer0, mat, off);
      xform(b, inner0, mat, off);
      mju_mulMatVec3(exp_pos, mat, inner_cen);
      mju_addTo3(exp_pos, off);
      mjContact c;
      ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
      EXPECT_NEAR(c.dist, -0.01, MjTol(1e-8, 1e-4));
      for (int k = 0; k < 3; k++) {
        EXPECT_NEAR(c.pos[k], exp_pos[k], MjTol(1e-8, 1e-4));
      }
    }
    // Star-of-David 6-gon overlap centered at origin.
    const mjtNum s3 = mju_sqrt(mjtNum{3});
    const mjtNum up0[3][3] = {{0, 1, 0}, {-s3 / 2, -0.5, 0}, {s3 / 2, -0.5, 0}};
    const mjtNum dn0[3][3] = {{0, -1, 0}, {s3 / 2, 0.5, 0}, {-s3 / 2, 0.5, 0}};
    for (int r = 0; r < 10; r++) {
      mjtNum mat[9], off[3], a[3][3], b[3][3];
      make_rot(r + 50, mat, off);
      xform(a, up0, mat, off);
      xform(b, dn0, mat, off);
      mjContact c;
      ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
      for (int k = 0; k < 3; k++) {
        EXPECT_NEAR(c.pos[k], off[k], MjTol(1e-8, 1e-4));
      }
    }
    // +-eps clip-edge continuity on stacked identical triangles.
    const mjtNum eps = MjEps(1e-13, 1e-6);
    mjtNum b_neg[3][3] = {{-eps, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    mjtNum b_pos[3][3] = {{eps, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    mjContact cn, cp;
    ASSERT_EQ(eval_pair(outer0, 0.005, b_neg, 0.005, 0, &cn), 1);
    ASSERT_EQ(eval_pair(outer0, 0.005, b_pos, 0.005, 0, &cp), 1);
    mjtNum jump[3];
    mju_sub3(jump, cp.pos, cn.pos);
    EXPECT_LT(mju_norm3(jump), MjTol(1e-9, 1e-4));
  }

  // 7. Edgebias-band tilted incident edge: vertex outside T1 never wins
  //    unclamped over the crossing edge-edge axis.
  {
    const mjtNum a[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    const mjtNum dzs[] = {MjEps(1e-11, 1e-5), MjEps(1e-9, 5e-5),
                          MjEps(1e-7, 2e-4)};
    for (mjtNum dz : dzs) {
      mjtNum b[3][3] = {
          {-0.5, 0.3, -0.1}, {0.3, 0.3, mjtNum{-0.1} + dz}, {0.3, 0.3, 1.0}};
      mjContact c;
      ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
      EXPECT_GE(c.pos[0], -MjTol(1e-6, 1e-3));
      EXPECT_LE(c.pos[0], mjtNum{0.3} + MjTol(1e-6, 1e-3));
    }
  }

  // 8. Small-angle skew edge-edge: Binet-Cauchy precision, Regime-2 crossing
  //    witness (not snapped to midpoint), and r=0 reversed-e2 / disjoint
  //    checks.
  {
    const mjtNum theta = MjEps(3e-6, 3e-3);
    const mjtNum zsep = MjEps(1e-9, 1e-5);
    const mjtNum ct = mju_cos(theta), st = mju_sin(theta);
    mjtNum a0[3][3] = {{-0.5, 0, 0}, {0.5, 0, 0}, {0, 0, -0.5}};
    mjtNum b0[3][3] = {
        {mjtNum{0.1} - mjtNum{0.5} * ct, -mjtNum{0.5} * st, zsep},
        {mjtNum{0.1} + mjtNum{0.5} * ct, mjtNum{0.5} * st, zsep},
        {0.1, 0, 0.5}};
    for (int r = 0; r < 10; r++) {
      mjtNum mat[9], off[3], a[3][3], b[3][3];
      make_rot(r + 80, mat, off);
      xform(a, a0, mat, off);
      xform(b, b0, mat, off);
      mjContact c;
      ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
      mjtNum z_rot[3] = {mat[2], mat[5], mat[8]};
      EXPECT_GT(mju_dot3(c.frame, z_rot), mjtNum{0.999});
    }
    // Regime-2 crossing at x = 0.8 with small theta: penetration depth in z
    // is smaller than the lateral y overlap so the EE axis is the true MTV,
    // and the witness stays near x = 0.8 (not snapped to midpoint 0.0).
    const mjtNum th2 = MjEps(5e-5, 2e-3);
    const mjtNum zpen = MjEps(1e-6, 1e-4);
    const mjtNum c2 = mju_cos(th2), s2 = mju_sin(th2);
    mjtNum ax[3][3] = {{-1, 0, 0}, {1, 0, 0}, {0, 0, -1}};
    mjtNum bx[3][3] = {{mjtNum{0.8} - c2, -s2, -zpen},
                       {mjtNum{0.8} + c2, s2, -zpen},
                       {0.8, 0, 1}};
    mjContact cx;
    ASSERT_EQ(eval_pair(ax, 0.005, bx, 0.005, 0, &cx), 1);
    EXPECT_NEAR(cx.pos[0], 0.8, MjTol(1e-4, 5e-3));

    // Disjoint r=0 near-parallel -> 0 contacts; intersecting reversed-e2 -> 1.
    const mjtNum th3 = MjEps(9e-9, 2e-4);
    const mjtNum z3 = MjEps(1e-9, 1e-5);
    const mjtNum c3 = mju_cos(th3), s3 = mju_sin(th3);
    mjtNum ad[3][3] = {{0, 0, 0}, {1, 0, 0}, {0.5, 0, -0.5}};
    mjtNum bd_sep[3][3] = {
        {mjtNum{0.5} - mjtNum{0.5} * c3, -mjtNum{0.5} * s3, z3},
        {mjtNum{0.5} + mjtNum{0.5} * c3, mjtNum{0.5} * s3, z3},
        {0.5, 0, 0.5}};
    EXPECT_EQ(eval_pair(ad, 0, bd_sep, 0, 0, nullptr), 0);
    mjtNum bd_hit[3][3] = {
        {mjtNum{0.5} + mjtNum{0.5} * c3, mjtNum{0.5} * s3, -z3},
        {mjtNum{0.5} - mjtNum{0.5} * c3, -mjtNum{0.5} * s3, -z3},
        {0.5, 0, 0.5}};
    EXPECT_EQ(eval_pair(ad, 0, bd_hit, 0, 0, nullptr), 1);
  }

  // 9. Rotated grazing V-on-E on a 20 m edge at g = 0: stays at midpoint.
  {
    const mjtNum a0[3][3] = {{0, 0, 0}, {-0.5, -0.5, -1}, {0.5, -0.5, -1}};
    const mjtNum b0[3][3] = {{-10, 0, 0}, {10, 0, 0}, {0, 1, 0}};
    for (int r = 0; r < 10; r++) {
      mjtNum mat[9], off[3], a[3][3], b[3][3];
      make_rot(r + 120, mat, off);
      xform(a, a0, mat, off);
      xform(b, b0, mat, off);
      mjContact c;
      ASSERT_EQ(eval_pair(a, 0.005, b, 0.005, 0, &c), 1);
      mjtNum err[3];
      mju_sub3(err, c.pos, off);
      EXPECT_LT(mju_norm3(err), MjTol(1e-5, 5e-3));
    }
  }

  // 10. Rotated edge-on-edge clip and extreme scale sweep (1e-7 .. 1e7).
  {
    const mjtNum scales[] = {mjtNum{1e-7}, mjtNum{1e-5}, mjtNum{1}, mjtNum{1e5},
                             mjtNum{1e7}};
    for (mjtNum s : scales) {
      mjtNum a0[3][3] = {{0, 0, 0}, {s, 0, 0}, {0, s, 0}};
      mjtNum b0[3][3] = {{mjtNum{0.2} * s, mjtNum{0.2} * s, mjtNum{0.004} * s},
                         {mjtNum{0.2} * s, mjtNum{0.6} * s, mjtNum{0.5} * s},
                         {mjtNum{0.6} * s, mjtNum{0.2} * s, mjtNum{0.5} * s}};
      mjtNum mat[9], off[3], a[3][3], b[3][3];
      make_rot(17, mat, off);
      for (int k = 0; k < 3; k++) off[k] *= s;
      xform(a, a0, mat, off);
      xform(b, b0, mat, off);
      mjContact c;
      ASSERT_EQ(eval_pair(a, mjtNum{0.005} * s, b, mjtNum{0.005} * s, 0, &c), 1)
          << "scale=" << s;
      EXPECT_NEAR(c.dist, mjtNum{-0.006} * s, MjTol(1e-8, 1e-3) * s)
          << "scale=" << s;
    }
    // Rotated segment lying directly on T1's edge at L = 1 and L = 100.
    for (mjtNum L : {mjtNum{1}, mjtNum{100}}) {
      mjtNum a0[3][3] = {{0, 0, 0}, {L, 0, 0}, {0, L, 0}};
      mjtNum b0[3][3] = {{-mjtNum{0.2} * L, 0, mjtNum{0.004} * L},
                         {mjtNum{1.2} * L, 0, mjtNum{0.004} * L},
                         {mjtNum{0.5} * L, 0, L}};
      const mjtNum mid0[3] = {mjtNum{0.5} * L, 0, mjtNum{0.002} * L};
      for (int r = 0; r < 10; r++) {
        mjtNum mat[9], off[3], a[3][3], b[3][3], exp_pos[3];
        make_rot(r + 160, mat, off);
        for (int k = 0; k < 3; k++) off[k] *= L;
        xform(a, a0, mat, off);
        xform(b, b0, mat, off);
        mju_mulMatVec3(exp_pos, mat, mid0);
        mju_addTo3(exp_pos, off);
        mjContact c;
        ASSERT_EQ(eval_pair(a, mjtNum{0.005} * L, b, mjtNum{0.005} * L, 0, &c),
                  1);
        for (int k = 0; k < 3; k++) {
          EXPECT_NEAR(c.pos[k], exp_pos[k], MjTol(1e-6, 1e-3) * L);
        }
      }
    }
  }

  // 11. Cyclic vertex-permutation / winding invariance on a needle &
  //     third-vertex independence on a separated vertex-face contact.
  {
    const mjtNum needle[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, mjtNum{1e-3}, 0}};
    const mjtNum b[3][3] = {
        {0.5, 0.0005, 0.004}, {0.5, 0.5, 0.5}, {0.9, 0.0005, 0.5}};
    mjContact ref;
    ASSERT_EQ(eval_pair(needle, 0.005, b, 0.005, 0, &ref), 1);
    const int perms[5][3] = {
        {1, 2, 0}, {2, 0, 1}, {0, 2, 1}, {2, 1, 0}, {1, 0, 2}};
    for (int pi = 0; pi < 5; pi++) {
      mjtNum ap[3][3];
      for (int i = 0; i < 3; i++) mju_copy3(ap[i], needle[perms[pi][i]]);
      mjContact cp;
      ASSERT_EQ(eval_pair(ap, 0.005, b, 0.005, 0, &cp), 1);
      EXPECT_NEAR(cp.dist, ref.dist, MjTol(1e-10, 1e-5));
      for (int k = 0; k < 3; k++) {
        EXPECT_NEAR(cp.pos[k], ref.pos[k], MjTol(1e-10, 1e-5));
        EXPECT_NEAR(cp.frame[k], ref.frame[k], MjTol(1e-10, 1e-5));
      }
    }
    // Separated needle in mjc_triWeights' fallback band ((1e-16, 1e-11] in f64,
    // (1e-7, 1e-5] in f32): verify interior-face VF contact and Regime-1
    // triTriClosestPair contact (bypassing faceSupportWitness).
    const mjtNum h = MjEps(1e-6, 1e-3);
    const mjtNum thin[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, h, 0}};
    const mjtNum b_up[3][3] = {
        {mjtNum{0.2}, mjtNum{0.4} * h, mjtNum{0.2} * h},
        {mjtNum{0.2}, mjtNum{0.4} * h + mjtNum{0.1}, mjtNum{0.1}},
        {mjtNum{0.3}, mjtNum{0.4} * h + mjtNum{0.1}, mjtNum{0.1}}};
    mjContact c_up;
    ASSERT_EQ(eval_pair(thin, mjtNum{0.1} * h, b_up, mjtNum{0.1} * h,
                        mjtNum{0.1} * h, &c_up),
              1);
    EXPECT_NEAR(c_up.dist, 0, MjTol(1e-10, 1e-6));
    EXPECT_NEAR(c_up.pos[0], mjtNum{0.2}, MjTol(1e-9, 1e-5));
    EXPECT_NEAR(c_up.pos[1], mjtNum{0.4} * h, MjTol(1e-9, 1e-5));
    EXPECT_NEAR(c_up.pos[2], mjtNum{0.1} * h, MjTol(1e-9, 1e-5));
    EXPECT_NEAR(c_up.frame[0], 0, MjTol(1e-8, 1e-4));
    EXPECT_NEAR(c_up.frame[1], 0, MjTol(1e-8, 1e-4));
    EXPECT_NEAR(c_up.frame[2], 1, MjTol(1e-8, 1e-4));

    const mjtNum b_sep[3][3] = {
        {mjtNum{0.2}, mjtNum{0.4} * h, mjtNum{0.2} * h},
        {mjtNum{0.2}, mjtNum{0.4} * h + mjtNum{0.1}, mjtNum{-0.01}},
        {mjtNum{0.3}, mjtNum{0.4} * h + mjtNum{0.1}, mjtNum{-0.01}}};
    mjContact c_thin;
    ASSERT_EQ(eval_pair(thin, mjtNum{0.1} * h, b_sep, mjtNum{0.1} * h,
                        mjtNum{0.1} * h, &c_thin),
              1);
    const mjtNum slope_y = mjtNum{0.01} + mjtNum{0.2} * h;
    const mjtNum nlen = mju_sqrt(slope_y * slope_y + mjtNum{0.01});
    const mjtNum exp_d =
        (mjtNum{0.2} * h * mjtNum{0.1} - mjtNum{0.4} * h * slope_y) / nlen;
    EXPECT_NEAR(c_thin.dist, exp_d - mjtNum{0.2} * h, MjTol(1e-10, 1e-6));
    EXPECT_NEAR(c_thin.frame[0], 0, MjTol(1e-6, 1e-3));
    EXPECT_NEAR(c_thin.frame[1], slope_y / nlen, MjTol(1e-6, 1e-3));
    EXPECT_NEAR(c_thin.frame[2], mjtNum{0.1} / nlen, MjTol(1e-6, 1e-3));
    // Third-vertex independence: moving the non-participating vertex of b does
    // not change a separated vertex-face contact.
    const mjtNum t1[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    const mjtNum b1[3][3] = {
        {0.25, 0.25, 0.004}, {0.25, 0.75, 0.5}, {0.75, 0.25, 0.5}};
    const mjtNum b2[3][3] = {
        {0.25, 0.25, 0.004}, {0.25, 0.75, 0.5}, {1.5, -0.4, 0.9}};
    mjContact c1, c2;
    ASSERT_EQ(eval_pair(t1, 0.003, b1, 0.005, 0, &c1), 1);
    ASSERT_EQ(eval_pair(t1, 0.003, b2, 0.005, 0, &c2), 1);
    EXPECT_NEAR(c1.dist, c2.dist, tol);
    for (int k = 0; k < 3; k++) {
      EXPECT_NEAR(c1.pos[k], c2.pos[k], tol);
      EXPECT_NEAR(c1.frame[k], c2.frame[k], tol);
    }
  }
}

// closed box surface with n[i] points along edge i and half-sizes size[i], as
// point and element strings of a flexcomp of type direct
void BoxSurface(const int n[3], const mjtNum size[3], std::string* point,
                std::string* element) {
  // index surface points
  std::vector<int> id(n[0] * n[1] * n[2], -1);
  int npoint = 0;
  for (int i = 0; i < n[0]; i++) {
    for (int j = 0; j < n[1]; j++) {
      for (int k = 0; k < n[2]; k++) {
        if (i == 0 || i == n[0] - 1 || j == 0 || j == n[1] - 1 || k == 0 ||
            k == n[2] - 1) {
          int ijk[3] = {i, j, k};
          id[(i * n[1] + j) * n[2] + k] = npoint++;
          for (int a = 0; a < 3; a++) {
            *point += std::to_string(size[a] * (2.0 * ijk[a] / (n[a] - 1) - 1));
            *point += ' ';
          }
        }
      }
    }
  }

  // two triangles per quad on each face
  for (int a = 0; a < 3; a++) {
    int b = (a + 1) % 3, c = (a + 2) % 3;
    for (int s : {0, n[a] - 1}) {
      for (int u = 0; u < n[b] - 1; u++) {
        for (int v = 0; v < n[c] - 1; v++) {
          int quad[4];
          int corner[4][2] = {{u, v}, {u + 1, v}, {u + 1, v + 1}, {u, v + 1}};
          for (int q = 0; q < 4; q++) {
            int ijk[3];
            ijk[a] = s;
            ijk[b] = corner[q][0];
            ijk[c] = corner[q][1];
            quad[q] = id[(ijk[0] * n[1] + ijk[1]) * n[2] + ijk[2]];
          }
          int tri[2][3] = {{quad[0], quad[1], quad[2]},
                           {quad[0], quad[2], quad[3]}};
          for (auto& t : tri) {
            if (s == 0) {
              std::swap(t[1], t[2]);
            }
            for (int vid : t) {
              *element += std::to_string(vid) + " ";
            }
          }
        }
      }
    }
  }
}

// pillow: closed box surface of 10 x 10 x 2 cm with interpolated dofs, resting
// on a floor, optionally pressed by a plate
std::string Pillow(const std::string& cellcount, const std::string& selfcollide,
                   const std::string& dof = "trilinear", bool plate = false) {
  const int n[3] = {11, 11, 3};
  const mjtNum size[3] = {.05, .05, .01};
  std::string point, element;
  BoxSurface(n, size, &point, &element);

  std::string plate_xml = plate ? R"(
      <body name="plate" pos="0 0 .028">
        <joint name="press" type="slide" axis="0 0 1" damping="5"/>
        <geom type="box" size=".07 .07 .005" mass=".1"/>
      </body>)"
                                : "";
  std::string actuator_xml = plate ? R"(
    <actuator>
      <motor joint="press" gear="-1"/>
    </actuator>)"
                                   : "";
  // narrow phase only: all element pairs are allocated on the arena
  std::string memory = selfcollide == "narrow" ? "200M" : "10M";
  return R"(
  <mujoco>
    <option timestep="1e-3" solver="CG" tolerance="1e-8" integrator="discrete"/>
    <size memory=")" +
         memory + R"("/>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 .1"/>)" +
         plate_xml + R"(
      <flexcomp name="pillow" type="direct" dim="2" pos="0 0 .0115"
                radius=".001" mass=".1" dof=")" +
         dof + R"(" cellcount=")" + cellcount + R"("
                point=")" +
         point + R"(" element=")" + element + R"(">
        <elasticity young="300" poisson=".2" damping=".002" elastic2d="none"/>
        <contact selfcollide=")" +
         selfcollide + R"(" solref=".005 1"/>
      </flexcomp>
    </worldbody>)" +
         actuator_xml + R"(
  </mujoco>
  )";
}

// self contacts of a flex: total, between its top and bottom faces, smallest
// distance
struct SelfContacts {
  int nself = 0;
  int ntopbottom = 0;
  mjtNum mindist = mjMAXVAL;
};

// vertex v (global index) of an interpolated flex on the top (side=1) or
// bottom (side=0) face of the cage, from its parametric coordinates
bool VertOnFace(const mjModel* m, int v, int side) {
  return std::abs(m->flex_vert0[3 * v + 2] - side) < 1e-6;
}

// element of interpolated flex f on the top (side=1) or bottom (side=0) face of
// the cage
bool OnFace(const mjModel* m, int f, int e, int side) {
  int dim = m->flex_dim[f];
  const int* edata = m->flex_elem + m->flex_elemdataadr[f] + e * (dim + 1);
  for (int i = 0; i <= dim; i++) {
    if (!VertOnFace(m, m->flex_vertadr[f] + edata[i], side)) {
      return false;
    }
  }
  return true;
}

SelfContacts CountSelfContacts(const mjModel* m, const mjData* d, int f) {
  SelfContacts count;
  for (int i = 0; i < d->ncon; i++) {
    const mjContact& con = d->contact[i];
    if (con.flex[0] != f || con.flex[1] != f) {
      continue;
    }
    count.nself++;
    count.mindist = std::min(count.mindist, con.dist);
    if ((OnFace(m, f, con.elem[0], 0) && OnFace(m, f, con.elem[1], 1)) ||
        (OnFace(m, f, con.elem[0], 1) && OnFace(m, f, con.elem[1], 0))) {
      count.ntopbottom++;
    }
  }
  return count;
}

// move the nodes of interpolated flex f such that the cage is flattened along z
// to thickness eps above its lowest node
void FlattenCage(const mjModel* m, mjData* d, int f, mjtNum eps) {
  mj_resetData(m, d);
  mj_kinematics(m, d);
  int order = std::abs(m->flex_interp[f]);
  int nz = m->flex_cellnum[3 * f + 2] * order + 1;
  int nodeadr = m->flex_nodeadr[f];
  mjtNum zmin = mjMAXVAL;
  for (int i = 0; i < m->flex_nodenum[f]; i++) {
    zmin = std::min(zmin, d->xpos[3 * m->flex_nodebodyid[nodeadr + i] + 2]);
  }
  for (int i = 0; i < m->flex_nodenum[f]; i++) {
    int b = m->flex_nodebodyid[nodeadr + i];
    mjtNum ztarget = zmin + eps * (i % nz) / (nz - 1);
    for (int j = m->body_jntadr[b]; j < m->body_jntadr[b] + m->body_jntnum[b];
         j++) {
      if (m->jnt_type[j] == mjJNT_SLIDE && m->jnt_axis[3 * j + 2] == 1) {
        d->qpos[m->jnt_qposadr[j]] += ztarget - d->xpos[3 * b + 2];
      }
    }
  }
  mj_fwdPosition(m, d);
}

TEST_F(MjCollisionTest, InterpolatedSelfCollisionNoContactsAtRest) {
  for (const char* cellcount : {"1 1 1", "2 2 3", "4 4 4"}) {
    for (const char* selfcollide : {"narrow", "bvh", "sap", "auto"}) {
      for (const char* dof : {"trilinear", "quadratic"}) {
        char error[1024];
        MjModelPtr m = LoadModelFromString(Pillow(cellcount, selfcollide, dof),
                                           error, sizeof(error));
        ASSERT_THAT(m.get(), NotNull()) << error;
        ASSERT_NE(m->flex_interp[0], 0);
        MjDataPtr d = MakeData(m);
        mj_fwdPosition(m.get(), d.get());

        // adjacent elements touch, but they share cage nodes: no self contacts
        EXPECT_EQ(CountSelfContacts(m.get(), d.get(), 0).nself, 0)
            << cellcount << ", " << selfcollide << ", " << dof;
      }
    }
  }
}

TEST_F(MjCollisionTest, InterpolatedSelfCollisionExcludesSharedNodes) {
  for (const char* selfcollide : {"narrow", "bvh", "sap", "auto"}) {
    // top and bottom faces are in cells 2 and 0, which have no common node
    char error[1024];
    MjModelPtr m =
        LoadModelFromString(Pillow("2 2 3", selfcollide), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    FlattenCage(m.get(), d.get(), 0, 0.5 * m->flex_radius[0]);
    SelfContacts flat = CountSelfContacts(m.get(), d.get(), 0);
    EXPECT_GT(flat.ntopbottom, 0) << selfcollide;
    EXPECT_LE(flat.nself, mjMAXCONPAIR) << selfcollide;

    // top and bottom faces are in neighboring cells, which share the middle
    // layer of nodes: no self contacts
    for (const char* cellcount : {"2 2 1", "2 2 2"}) {
      MjModelPtr m_near = LoadModelFromString(Pillow(cellcount, selfcollide),
                                              error, sizeof(error));
      ASSERT_THAT(m_near.get(), NotNull()) << error;
      MjDataPtr d_near = MakeData(m_near);
      FlattenCage(m_near.get(), d_near.get(), 0, 0.5 * m->flex_radius[0]);
      EXPECT_EQ(CountSelfContacts(m_near.get(), d_near.get(), 0).nself, 0)
          << cellcount << ", " << selfcollide;
    }
  }
}

TEST_F(MjCollisionTest, InterpolatedSelfCollisionMidphaseParity) {
  // compare selfcollide="auto" (cell-level midphase) against "narrow", "bvh",
  // and "sap" on trilinear and quadratic pillows (including a 3x3x3 cell grid
  // where the 10x10x2 vertex grid has elements straddling cell boundaries)
  for (const char* cellcount : {"2 2 3", "3 3 3"}) {
    for (const char* dof : {"trilinear", "quadratic"}) {
      char error[1024];
      MjModelPtr m_auto = LoadModelFromString(Pillow(cellcount, "auto", dof),
                                              error, sizeof(error));
      ASSERT_THAT(m_auto.get(), NotNull()) << error;
      MjDataPtr d_auto = MakeData(m_auto);

      // push the top-corner cage node down to the bottom face so a small patch
      // of opposite cells collides (< mjMAXCONPAIR contacts, avoiding tie-break
      // truncation differences when bvh/sap swap (e1, e2) in GJK)
      mj_resetData(m_auto.get(), d_auto.get());
      mj_kinematics(m_auto.get(), d_auto.get());
      int nodeadr = m_auto->flex_nodeadr[0];
      mjtNum zmin = mjMAXVAL;
      for (int i = 0; i < m_auto->flex_nodenum[0]; i++) {
        zmin = std::min(
            zmin, d_auto->xpos[3 * m_auto->flex_nodebodyid[nodeadr + i] + 2]);
      }
      int b = m_auto->flex_nodebodyid[nodeadr + m_auto->flex_nodenum[0] - 1];
      mjtNum ztarget = zmin - 0.5 * m_auto->flex_radius[0];
      for (int j = m_auto->body_jntadr[b];
           j < m_auto->body_jntadr[b] + m_auto->body_jntnum[b]; j++) {
        if (m_auto->jnt_type[j] == mjJNT_SLIDE &&
            m_auto->jnt_axis[3 * j + 2] == 1) {
          d_auto->qpos[m_auto->jnt_qposadr[j]] +=
              ztarget - d_auto->xpos[3 * b + 2];
        }
      }
      mj_forward(m_auto.get(), d_auto.get());
      SelfContacts c_auto = CountSelfContacts(m_auto.get(), d_auto.get(), 0);
      ASSERT_GT(c_auto.ntopbottom, 0);
      ASSERT_LT(c_auto.nself, mjMAXCONPAIR);

      for (const char* mode : {"narrow", "bvh", "sap"}) {
        MjModelPtr m = LoadModelFromString(Pillow(cellcount, mode, dof), error,
                                           sizeof(error));
        ASSERT_THAT(m.get(), NotNull()) << error;
        MjDataPtr d = MakeData(m);
        mju_copy(d->qpos, d_auto->qpos, m->nq);
        mj_forward(m.get(), d.get());

        ASSERT_EQ(d->ncon, d_auto->ncon)
            << cellcount << ", " << dof << ", " << mode;

        if (std::string(mode) == "narrow") {
          // auto and narrow both canonicalize (e1 < e2) and sort pairs, so
          // their contacts are bit-for-bit identical
          for (int i = 0; i < d->ncon; i++) {
            EXPECT_EQ(d->contact[i].elem[0], d_auto->contact[i].elem[0])
                << cellcount << ", " << dof << ", contact " << i;
            EXPECT_EQ(d->contact[i].elem[1], d_auto->contact[i].elem[1])
                << cellcount << ", " << dof << ", contact " << i;
            EXPECT_EQ(d->contact[i].dist, d_auto->contact[i].dist)
                << cellcount << ", " << dof << ", contact " << i;
            for (int k = 0; k < 3; k++) {
              EXPECT_EQ(d->contact[i].pos[k], d_auto->contact[i].pos[k]);
              EXPECT_EQ(d->contact[i].frame[k], d_auto->contact[i].frame[k]);
            }
          }
          for (int i = 0; i < m->nv; i++) {
            EXPECT_EQ(d->qfrc_constraint[i], d_auto->qfrc_constraint[i])
                << cellcount << ", " << dof << ", dof " << i;
          }
        } else {
          // bvh and sap do not canonicalize e1 < e2 before GJK/EPA, so GJK
          // distances can differ by ~1e-7 when swapping (e1, e2)
          SelfContacts c_mode = CountSelfContacts(m.get(), d.get(), 0);
          EXPECT_EQ(c_mode.nself, c_auto.nself);
          EXPECT_EQ(c_mode.ntopbottom, c_auto.ntopbottom);
          EXPECT_NEAR(c_mode.mindist, c_auto.mindist, 1e-6);
          for (int i = 0; i < m->nv; i++) {
            EXPECT_THAT(d->qfrc_constraint[i],
                        MjNear(d_auto->qfrc_constraint[i], 1e-4, 1e-3))
                << cellcount << ", " << dof << ", " << mode << ", dof " << i;
          }
        }
      }
    }
  }

  // also test an element spanning >= 2 cells colliding with another element in
  // the same primary cell (both have e_lo = 0, but one spans cells [0, 3] and
  // has only 1 vertex in cell 0 and 2 vertices in cell 3, while the other is
  // in cell 0; after flattening the cage, only the vertices in cell 3 touch
  // cell 0)
  std::string xml_span = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="span" type="direct" dim="2" dof="trilinear"
                cellcount="1 1 4" radius=".01" mass="1"
                element="0 1 2  3 4 5  6 7 8"
                point="0 0 0  1 0 0  0 1 0
                       1 1 0  1 0 1  0 1 1
                       5 0 0  5 1 0  5 0 1">
        <elasticity young="1"/>
        <contact selfcollide="auto"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m_span_auto =
      LoadModelFromString(xml_span.c_str(), error, sizeof(error));
  ASSERT_THAT(m_span_auto.get(), NotNull()) << error;
  MjDataPtr d_span_auto = MakeData(m_span_auto);
  FlattenCage(m_span_auto.get(), d_span_auto.get(), 0,
              0.5 * m_span_auto->flex_radius[0]);
  mj_forward(m_span_auto.get(), d_span_auto.get());

  for (const char* mode : {"narrow", "bvh", "sap"}) {
    std::string xml_mode = xml_span;
    size_t pos = xml_mode.find("auto");
    xml_mode.replace(pos, 4, mode);
    MjModelPtr m_span =
        LoadModelFromString(xml_mode.c_str(), error, sizeof(error));
    ASSERT_THAT(m_span.get(), NotNull()) << error;
    MjDataPtr d_span = MakeData(m_span);
    FlattenCage(m_span.get(), d_span.get(), 0, 0.5 * m_span->flex_radius[0]);
    mj_forward(m_span.get(), d_span.get());
    ASSERT_EQ(d_span->ncon, d_span_auto->ncon) << mode;
    for (int i = 0; i < d_span->ncon; i++) {
      EXPECT_EQ(
          std::min(d_span->contact[i].elem[0], d_span->contact[i].elem[1]),
          d_span_auto->contact[i].elem[0]);
      EXPECT_EQ(
          std::max(d_span->contact[i].elem[0], d_span->contact[i].elem[1]),
          d_span_auto->contact[i].elem[1]);
      EXPECT_NEAR(d_span->contact[i].dist, d_span_auto->contact[i].dist, 1e-6);
    }
  }
}

// number of contacts between elements 0 and 1 of the flex with two horizontal
// triangles at heights z1 and z2 (and a vertical triangle far away, so that the
// cage spans z in [0, 1] with 4 cells along z), after flattening the cage
int FlattenedTrianglePairContacts(mjtNum z1, mjtNum z2) {
  char point[512];
  std::snprintf(point, sizeof(point),
                "0 0 %.17g  1 0 %.17g  0 1 %.17g  0 0 %.17g  1 0 %.17g  "
                "0 1 %.17g  5 0 0  5 1 0  5 0 1",
                z1, z1, z1, z2, z2, z2);
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="tris" type="direct" dim="2" dof="trilinear"
                cellcount="1 1 4" radius=".001" mass="1"
                element="0 1 2  3 4 5  6 7 8" point=")" +
                    std::string(point) + R"(">
        <contact selfcollide="narrow"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  EXPECT_THAT(m.get(), NotNull()) << error;
  if (!m) return -1;
  MjDataPtr d = MakeData(m);
  FlattenCage(m.get(), d.get(), 0, 0.5 * m->flex_radius[0]);
  int ncon = 0;
  for (int i = 0; i < d->ncon; i++) {
    const mjContact& con = d->contact[i];
    if (con.flex[0] == 0 && con.flex[1] == 0 &&
        std::min(con.elem[0], con.elem[1]) == 0 &&
        std::max(con.elem[0], con.elem[1]) == 1) {
      ncon++;
    }
  }
  return ncon;
}

TEST_F(MjCollisionTest, InterpolatedSelfCollisionBoundarySymmetry) {
  // with 4 cells along z, heights 0, .25, .5, .75 and 1 are cell planes 0 to 4;
  // a triangle on an internal plane belongs to the cells on both sides

  // symmetric about plane 2: a triangle on plane 2 is in cells 1 and 2, which
  // neighbor cells 0 and 3
  EXPECT_EQ(FlattenedTrianglePairContacts(0, .5), 0);
  EXPECT_EQ(FlattenedTrianglePairContacts(.5, 1), 0);
  EXPECT_GT(FlattenedTrianglePairContacts(0, .75), 0);
  EXPECT_GT(FlattenedTrianglePairContacts(.25, 1), 0);
  EXPECT_GT(FlattenedTrianglePairContacts(0, 1), 0);

  // rounding below a cell plane does not change the cells of a triangle
  EXPECT_EQ(FlattenedTrianglePairContacts(0, .5 - 1e-16), 0);
  EXPECT_EQ(FlattenedTrianglePairContacts(.5 - 1e-16, 1), 0);

  // a triangle inside cell 1 neighbors cells 0 and 2, not 3
  EXPECT_EQ(FlattenedTrianglePairContacts(.375, 0), 0);
  EXPECT_GT(FlattenedTrianglePairContacts(.375, 1), 0);
}

// lowest vertex of the top face and highest vertex of the bottom face of the
// cage
std::pair<mjtNum, mjtNum> FaceHeights(const mjModel* m, const mjData* d,
                                      int f) {
  mjtNum ztop = mjMAXVAL, zbottom = -mjMAXVAL;
  for (int v = m->flex_vertadr[f]; v < m->flex_vertadr[f] + m->flex_vertnum[f];
       v++) {
    mjtNum z = d->flexvert_xpos[3 * v + 2];
    if (VertOnFace(m, v, 1)) {
      ztop = std::min(ztop, z);
    } else if (VertOnFace(m, v, 0)) {
      zbottom = std::max(zbottom, z);
    }
  }
  return {ztop, zbottom};
}

TEST_F(MjCollisionTest, InterpolatedSelfCollisionPressedPillow) {
  for (const char* selfcollide : {"auto", "none"}) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(
        Pillow("2 2 3", selfcollide, "trilinear", /*plate=*/true), error,
        sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);

    // press the plate down with a force that collapses the cage, then hold it
    // until the pillow settles; track the smallest gap between the faces
    bool is_auto = std::string(selfcollide) == "auto";
    int nstep = is_auto ? 1000 : 500;
    mjtNum mingap = mjMAXVAL;
    for (int i = 0; i < nstep; i++) {
      d->ctrl[0] = 3 * std::min(1.0, i / 400.0);
      mj_step(m.get(), d.get());
      if (!is_auto) {
        auto [top, bottom] = FaceHeights(m.get(), d.get(), 0);
        mingap = std::min(mingap, top - bottom);
      }
    }
    SelfContacts pressed = CountSelfContacts(m.get(), d.get(), 0);
    auto [ztop, zbottom] = FaceHeights(m.get(), d.get(), 0);
    mjtNum vmax = 0;
    for (int i = 0; i < m->nv; i++) {
      vmax = std::max(vmax, std::abs(d->qvel[i]));
    }

    // simulation is stable
    for (int i = 0; i < m->nq; i++) {
      EXPECT_TRUE(std::isfinite(d->qpos[i])) << selfcollide;
    }
    for (int i = 0; i < mjNWARNING; i++) {
      EXPECT_EQ(d->warning[i].number, 0) << selfcollide << ", warning " << i;
    }

    if (std::string(selfcollide) == "auto") {
      // settled: top and bottom faces are in contact, penetration is bounded
      // (only the settled state is checked: the deepest transient penetration
      // depends on the platform)
      EXPECT_LT(vmax, 0.06);
      EXPECT_GT(pressed.ntopbottom, 0);
      EXPECT_GT(pressed.mindist, -m->flex_radius[0]);
      EXPECT_GT(ztop, zbottom);
    } else {
      // without self-collision, the faces collapse well past their 2*radius
      // contact thickness (in auto, mindist > -radius keeps the gap > radius)
      EXPECT_EQ(pressed.ntopbottom, 0);
      EXPECT_LT(mingap, 0.5 * m->flex_radius[0]);
    }
  }
}

TEST_F(MjCollisionTest, ParallelCapsuleCapsule) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body euler="30 45 60">
        <geom name="a" type="capsule" size="0.01 2.0" pos="0 0.005 0"/>
      </body>
      <body euler="30 0 0">
        <body euler="0 45 60">
          <geom name="b" type="capsule" size="0.01 1.5" pos="0 -0.005 0.3"/>
          <geom name="c" type="capsule" size="0.01 1.5" pos="0 -0.095 0.3"/>
          <geom name="d" type="capsule" size="0.01 1.5" pos="0 -0.095 0.3" euler="0 0.1 0"/>
          <geom name="e" type="capsule" size="0.01 1.5" pos="0 -0.015 0.3" euler="0 0.01 0"/>
        </body>
      </body>
    </worldbody>
    <contact>
      <pair geom1="a" geom2="b"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mj_forward(m.get(), d.get());

  // Penetrating rotated parallel capsules (a, b) should generate 2 contacts.
  ASSERT_EQ(d->ncon, 2);
  EXPECT_THAT(d->contact[0].dist, MjNear(-0.01, 1e-12, 1e-5));
  EXPECT_THAT(d->contact[1].dist, MjNear(-0.01, 1e-12, 1e-5));

  // Separated rotated parallel capsules (a, c) have surface distance 0.08.
  int a = mj_name2id(m.get(), mjOBJ_GEOM, "a");
  int c = mj_name2id(m.get(), mjOBJ_GEOM, "c");
  EXPECT_THAT(mj_geomDistance(m.get(), d.get(), a, c, 0.2, nullptr),
              MjNear(0.08, 1e-12, 1e-5));

  // Near-parallel (0.1 deg) capsules (a, d): surface distance 0.08, closest
  // point on d is at its center cross-section (distance 0.01 from d's xpos).
  int d_id = mj_name2id(m.get(), mjOBJ_GEOM, "d");
  mjtNum fromto[6];
  EXPECT_THAT(mj_geomDistance(m.get(), d.get(), a, d_id, 0.2, fromto),
              MjNear(0.08, 1e-12, 1e-5));
  EXPECT_THAT(mju_dist3(fromto + 3, d->geom_xpos + 3 * d_id),
              MjNear(0.01, 1e-12, 1e-2));

  // Near-parallel (0.01 deg) capsules (a, e): surface distance 0.0, closest
  // point on e is at its center cross-section (distance 0.01 from e's xpos).
  int e_id = mj_name2id(m.get(), mjOBJ_GEOM, "e");
  EXPECT_THAT(mj_geomDistance(m.get(), d.get(), a, e_id, 0.2, fromto),
              MjNear(0.0, 1e-12, 1e-5));
  EXPECT_THAT(mju_dist3(fromto + 3, d->geom_xpos + 3 * e_id),
              MjNear(0.01, 1e-12, 2e-1));
}

// Parallel capsules where the first one overhangs the second: the closest
// points come from the second capsule's endpoints, so the distance must not
// depend on distmax (the collision margin) or on the geom order.
TEST_F(MjCollisionTest, ParallelCapsuleCapsuleOverhang) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="long" type="capsule" size="0.05 0.3"/>
      <body>
        <geom name="short" type="capsule" size="0.08 0.2" pos="0.2 0 0.05"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="long" geom2="short" margin="1"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_forward(m.get(), d.get());

  // Surface distance: 0.2 - (0.05 + 0.08) = 0.07 at both ends of short's span
  // [-0.15, 0.25].
  ASSERT_EQ(d->ncon, 2);
  EXPECT_MJTNUM_EQ(d->contact[0].dist, 0.07);
  EXPECT_MJTNUM_EQ(d->contact[1].dist, 0.07);
  EXPECT_MJTNUM_EQ(d->contact[0].pos[2], -0.15);
  EXPECT_MJTNUM_EQ(d->contact[1].pos[2], 0.25);

  int l = mj_name2id(m.get(), mjOBJ_GEOM, "long");
  int s = mj_name2id(m.get(), mjOBJ_GEOM, "short");
  for (mjtNum distmax : {0.08, 1.0}) {
    mjtNum fromto[6];
    EXPECT_MJTNUM_EQ(mj_geomDistance(m.get(), d.get(), l, s, distmax, fromto),
                     0.07);
    EXPECT_MJTNUM_EQ(fromto[2], -0.15);
    EXPECT_MJTNUM_EQ(fromto[5], -0.15);

    EXPECT_MJTNUM_EQ(mj_geomDistance(m.get(), d.get(), s, l, distmax, fromto),
                     0.07);
    EXPECT_MJTNUM_EQ(fromto[2], -0.15);
    EXPECT_MJTNUM_EQ(fromto[5], -0.15);
  }
}

// A common translation preserves small capsule gaps and overlaps where
// world-frame segment endpoints round away the delta in both float32 and
// float64.
TEST_F(MjCollisionTest, CapsuleCapsuleLargeOffset) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom name="cap1" type="capsule" size="0.125 0.25" pos="1024 0 0"
          zaxis="1 0 0"/>
      </body>
      <body>
        <geom name="cap2" type="capsule" size="0.125 0.25" pos="1024.5 0 0"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="cap1" geom2="cap2"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  const int g1 = mj_name2id(m.get(), mjOBJ_GEOM, "cap1");
  const int g2 = mj_name2id(m.get(), mjOBJ_GEOM, "cap2");
#ifdef mjUSESINGLE
  const mjtNum delta = mjtNum{1} / (1 << 16);  // 2^-16 < ULP(1024)/2 in f32
#else
  const mjtNum delta = mjtNum{1} / (1LL << 45);  // 2^-45 < ULP(1024)/2 in f64
#endif

  const mjtNum qy = m->geom_quat[4 * g1 + 2];
  for (int axis_sign : {1, -1}) {
    // Flip cap1's axis so both +1 (s_hi) and -1 (s_lo) endpoints are tested.
    m->geom_quat[4 * g1 + 2] = axis_sign * qy;
    for (int sign : {-1, 1}) {
      const mjtNum expected = sign * delta;
      // Signed distance: 0.5 - (0.25 - 2*expected) - 0.125 - (0.125 +
      // expected).
      m->geom_size[3 * g1 + 1] = mjtNum{0.25} - 2 * expected;
      m->geom_size[3 * g2 + 0] = mjtNum{0.125} + expected;
      m->geom_rbound[g1] = m->geom_size[3 * g1 + 0] + m->geom_size[3 * g1 + 1];
      m->geom_rbound[g2] = m->geom_size[3 * g2 + 0] + m->geom_size[3 * g2 + 1];
      mj_forward(m.get(), d.get());

      if (sign < 0) {
        ASSERT_EQ(d->ncon, 1);
        EXPECT_LT(d->contact[0].dist, 0);
        EXPECT_NEAR(d->contact[0].dist, expected, MjTol(1e-15, 3e-7));
        EXPECT_MJTNUM_EQ(d->contact[0].pos[0],
                         mjtNum{1024.375} - mjtNum{1.5} * expected);
        EXPECT_MJTNUM_EQ(d->contact[0].frame[0], 1);
      } else {
        EXPECT_EQ(d->ncon, 0);
      }

      const mjtNum dist12 =
          mj_geomDistance(m.get(), d.get(), g1, g2, 0.1, nullptr);
      const mjtNum dist21 =
          mj_geomDistance(m.get(), d.get(), g2, g1, 0.1, nullptr);
      if (sign < 0) {
        EXPECT_LT(dist12, 0);
        EXPECT_LT(dist21, 0);
      } else {
        EXPECT_GT(dist12, 0);
        EXPECT_GT(dist21, 0);
      }
      EXPECT_NEAR(dist12, expected, MjTol(1e-15, 3e-7));
      EXPECT_NEAR(dist21, expected, MjTol(1e-15, 3e-7));
    }
  }

  // Tilted parallel capsules far from the origin preserve both contacts (world
  // endpoint rounding otherwise breaks the sin^2 parallel threshold).
  constexpr char parallel_xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom name="long" type="capsule" size="0.125 0.5" pos="1024 1024 0"
          zaxis="3 4 0"/>
      </body>
      <body>
        <geom name="short" type="capsule" size="0.1875 0.25"
          pos="1024.25 1023.8125 0" zaxis="3 4 0"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="long" geom2="short"/>
    </contact>
  </mujoco>
  )";
  MjModelPtr pm = LoadModelFromString(parallel_xml, error, sizeof(error));
  ASSERT_THAT(pm.get(), NotNull()) << error;
  MjDataPtr pd = MakeData(pm);
  ASSERT_THAT(pd, NotNull());

  const int pl = mj_name2id(pm.get(), mjOBJ_GEOM, "long");
  const int ps = mj_name2id(pm.get(), mjOBJ_GEOM, "short");
  pm->geom_size[3 * ps + 0] = mjtNum{0.1875} + delta;  // overlap = -delta
  pm->geom_rbound[ps] = pm->geom_size[3 * ps + 0] + pm->geom_size[3 * ps + 1];
  for (bool long_first : {true, false}) {
    const int pg1 = long_first ? pl : ps;
    const int pg2 = long_first ? ps : pl;
    const mjtNum nsign = long_first ? 1 : -1;
    pm->pair_geom1[0] = pg1;
    pm->pair_geom2[0] = pg2;
    mj_forward(pm.get(), pd.get());

    ASSERT_EQ(pd->ncon, 2);
    for (int i = 0; i < 2; i++) {
      EXPECT_LT(pd->contact[i].dist, 0);
      EXPECT_NEAR(pd->contact[i].dist, -delta, MjTol(1e-15, 3e-7));
      EXPECT_NEAR(pd->contact[i].frame[0], nsign * mjtNum{0.8},
                  MjTol(1e-12, 1e-6));
      EXPECT_NEAR(pd->contact[i].frame[1], nsign * mjtNum{-0.6},
                  MjTol(1e-12, 1e-6));
    }
    EXPECT_NEAR(pd->contact[0].pos[0], 1023.95, MjTol(1e-12, 2e-4));
    EXPECT_NEAR(pd->contact[0].pos[1], 1023.725, MjTol(1e-12, 2e-4));
    EXPECT_NEAR(pd->contact[1].pos[0], 1024.25, MjTol(1e-12, 2e-4));
    EXPECT_NEAR(pd->contact[1].pos[1], 1024.125, MjTol(1e-12, 2e-4));
    EXPECT_NEAR(mj_geomDistance(pm.get(), pd.get(), pg1, pg2, 0.1, nullptr),
                -delta, MjTol(1e-15, 3e-7));
  }
}

// A common translation preserves small sphere-capsule gaps and overlaps where
// world-frame projection pos2 + axis * proj rounds away the delta.
TEST_F(MjCollisionTest, SphereCapsuleLargeOffset) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <geom name="sph" type="sphere" size="0.125" pos="1024.5 0 0"/>
      </body>
      <body>
        <geom name="cap" type="capsule" size="0.125 0.25" pos="1024 0 0"
          zaxis="1 0 0"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="sph" geom2="cap"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  const int gs = mj_name2id(m.get(), mjOBJ_GEOM, "sph");
  const int gc = mj_name2id(m.get(), mjOBJ_GEOM, "cap");
#ifdef mjUSESINGLE
  const mjtNum delta = mjtNum{1} / (1 << 16);  // 2^-16 < ULP(1024)/2 in f32
#else
  const mjtNum delta = mjtNum{1} / (1LL << 45);  // 2^-45 < ULP(1024)/2 in f64
#endif

  const mjtNum qy = m->geom_quat[4 * gc + 2];
  for (int axis_sign : {1, -1}) {
    m->geom_quat[4 * gc + 2] = axis_sign * qy;
    for (int sign : {-1, 1}) {
      const mjtNum expected = sign * delta;
      m->geom_size[3 * gs + 0] = mjtNum{0.125} + expected;
      m->geom_size[3 * gc + 1] = mjtNum{0.25} - 2 * expected;
      m->geom_rbound[gs] = m->geom_size[3 * gs + 0];
      m->geom_rbound[gc] = m->geom_size[3 * gc + 0] + m->geom_size[3 * gc + 1];
      mj_forward(m.get(), d.get());

      if (sign < 0) {
        ASSERT_EQ(d->ncon, 1);
        EXPECT_LT(d->contact[0].dist, 0);
        EXPECT_NEAR(d->contact[0].dist, expected, MjTol(1e-15, 3e-7));
        EXPECT_MJTNUM_EQ(d->contact[0].pos[0],
                         mjtNum{1024.375} - mjtNum{1.5} * expected);
        EXPECT_MJTNUM_EQ(d->contact[0].frame[0], -1);
      } else {
        EXPECT_EQ(d->ncon, 0);
      }

      const mjtNum dist =
          mj_geomDistance(m.get(), d.get(), gs, gc, 0.1, nullptr);
      if (sign < 0) {
        EXPECT_LT(dist, 0);
      } else {
        EXPECT_GT(dist, 0);
      }
      EXPECT_NEAR(dist, expected, MjTol(1e-15, 3e-7));
    }
  }
}

TEST_F(MjCollisionTest, MaxContactSdfPairs) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5 0.5 -0.5  0.5 0.5 -0.5
                                -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5 0.5  0.5  0.5 0.5  0.5"/>
      <hfield name="hf" nrow="2" ncol="2" size="1 1 1 1" elevation="0 0 0 0"/>
    </asset>
    <worldbody>
      <geom name="sdf" type="sdf" mesh="cube"/>
      <geom name="plane" type="plane" size="1 1 0.1"/>
      <geom name="mesh" type="mesh" mesh="cube"/>
      <geom name="sphere" type="sphere" size="0.5"/>
      <geom name="hfield" type="hfield" hfield="hf"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  int sdf = mj_name2id(m.get(), mjOBJ_GEOM, "sdf");
  int plane = mj_name2id(m.get(), mjOBJ_GEOM, "plane");
  int mesh = mj_name2id(m.get(), mjOBJ_GEOM, "mesh");
  int sphere = mj_name2id(m.get(), mjOBJ_GEOM, "sphere");
  int hfield = mj_name2id(m.get(), mjOBJ_GEOM, "hfield");

  m->opt.sdf_initpoints = 2;
  EXPECT_EQ(mj_maxContact(m.get(), plane, sdf, 0), 4);
  EXPECT_EQ(mj_maxContact(m.get(), sdf, plane, 0), 4);
  EXPECT_EQ(mj_maxContact(m.get(), mesh, sdf, 0), mjMAXCONPAIR);
  EXPECT_EQ(mj_maxContact(m.get(), sdf, mesh, 0), mjMAXCONPAIR);
  EXPECT_EQ(mj_maxContact(m.get(), hfield, sdf, 0), 0);
  EXPECT_EQ(mj_maxContact(m.get(), sphere, sdf, 0), mjMAXCONPAIR);

  m->opt.sdf_initpoints = 2 * mjMAXCONPAIR;
  EXPECT_EQ(mj_maxContact(m.get(), sphere, sdf, 0), mjMAXCONPAIR);

  m->opt.sdf_initpoints = -5;
  EXPECT_EQ(mj_maxContact(m.get(), sphere, sdf, 0), mjMAXCONPAIR);
}

TEST_F(MjCollisionTest, FlexBVHPruningIncludesFlexGap) {
  // flex : flex intermediate BVH pruning includes flex_gap.
  static constexpr char kFlexFlexXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="vol1" type="grid" dim="3" count="4 4 4"
                spacing="0.06 0.06 0.06" pos="0 0 0" radius="0.005" mass="1">
        <contact selfcollide="none" gap="0.05"/>
        <edge equality="true"/>
      </flexcomp>
      <flexcomp name="vol2" type="grid" dim="3" count="4 4 4"
                spacing="0.06 0.06 0.06" pos="0 0 0.22" radius="0.005" mass="1">
        <contact selfcollide="none" gap="0.05"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kFlexFlexXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  m->opt.disableflags |= mjDSBL_MIDPHASE;
  MjDataPtr d_all = MakeData(m);
  mj_forward(m.get(), d_all.get());
  ASSERT_GT(d_all->ncon, 0);

  m->opt.disableflags &= ~mjDSBL_MIDPHASE;
  MjDataPtr d_bvh = MakeData(m);
  mj_forward(m.get(), d_bvh.get());
  EXPECT_EQ(d_bvh->ncon, d_all->ncon);

  // body : flex intermediate BVH pruning includes flex_gap.
  static constexpr char kBodyFlexXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 -0.15">
        <geom type="sphere" pos="-0.03 0 0.03" size="0.01"/>
        <geom type="sphere" pos="0.03 0 -0.03" size="0.01"/>
      </body>
      <flexcomp name="vol" type="grid" dim="3" count="4 4 4"
                spacing="0.06 0.06 0.06" pos="0 0 0" radius="0.005" mass="1">
        <contact selfcollide="none" gap="0.05"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mb = LoadModelFromString(kBodyFlexXml, error, sizeof(error));
  ASSERT_THAT(mb.get(), NotNull()) << error;

  mb->opt.disableflags |= mjDSBL_MIDPHASE;
  MjDataPtr db_all = MakeData(mb);
  mj_forward(mb.get(), db_all.get());
  ASSERT_GT(db_all->ncon, 0);

  mb->opt.disableflags &= ~mjDSBL_MIDPHASE;
  MjDataPtr db_bvh = MakeData(mb);
  mj_forward(mb.get(), db_bvh.get());
  EXPECT_EQ(db_bvh->ncon, db_all->ncon);
}

TEST_F(MjCollisionTest, PlaneAndSdfFlexRespectGeomBitmaskInMidphase) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" vertex="-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5 0.5 -0.5  0.5 0.5 -0.5
                                -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5 0.5  0.5  0.5 0.5  0.5"/>
    </asset>
    <worldbody>
      <geom name="far_sphere" type="sphere" size="0.01" pos="10 0 0"
            contype="1" conaffinity="1"/>
      <geom name="plane_filtered" type="plane" size="1 1 0.1" pos="0 0 0.05"
            contype="0" conaffinity="0"/>
      <geom name="sdf_filtered" type="sdf" mesh="cube" pos="0 0 -0.445"
            contype="2" conaffinity="2"/>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing=".05 .05 .05"
                dim="2" pos="0 0 0.053" radius=".005">
        <edge equality="true"/>
        <contact selfcollide="none" contype="1" conaffinity="1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  MjDataPtr d_bvh = MakeData(m);
  mj_fwdPosition(m.get(), d_bvh.get());
  EXPECT_EQ(d_bvh->ncon, 0);

  m->opt.disableflags |= mjDSBL_MIDPHASE;
  MjDataPtr d_all = MakeData(m);
  mj_fwdPosition(m.get(), d_all.get());
  EXPECT_EQ(d_all->ncon, 0);
}

// Exclude two-pointer merge with out-of-order excludes, midphase, and <pair>.
TEST_F(MjCollisionTest, ExcludeMergeAndPairOverride) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="gw" size="0.3"/>
      <replicate count="20" offset="0.001 0 0">
        <body name="r">
          <freejoint/>
          <geom name="gr" size="0.3" contype="2" conaffinity="0"/>
        </body>
      </replicate>
      <body name="a" pos="0.01 0 0">
        <freejoint/>
        <geom name="ga" size="0.3"/>
      </body>
      <body name="b" pos="0.02 0 0">
        <freejoint/>
        <geom name="gb0" size="0.3"/>
        <geom name="gb1" pos="0 0 0.01" size="0.3"/>
      </body>
    </worldbody>
    <contact>
      <exclude body1="b" body2="a"/>
      <exclude body1="b" body2="r10"/>
      <exclude body1="a" body2="world"/>
      <exclude body1="r05" body2="world"/>
      <pair geom1="gb1" geom2="ga"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  for (int disable : {0, static_cast<int>(mjDSBL_MIDPHASE)}) {
    m->opt.disableflags = disable;
    mj_forward(m.get(), d.get());
    EXPECT_THAT(colliding_pairs(m.get(), d.get()),
                ElementsAre(GeomPair("ga", "gb1"), GeomPair("gb0", "gw"),
                            GeomPair("gb1", "gw")));
  }
}

struct ScopedCollisionFunc {
  mjtGeom type1;
  mjtGeom type2;
  mjfCollision prev;
  ScopedCollisionFunc(mjtGeom t1, mjtGeom t2, mjfCollision fn)
      : type1(t1), type2(t2), prev(mjCOLLISIONFUNC[t1][t2]) {
    mjCOLLISIONFUNC[t1][t2] = fn;
  }
  ~ScopedCollisionFunc() { mjCOLLISIONFUNC[type1][type2] = prev; }
};

// Narrowphase skips CCD stack buffers unless convex or custom colliders run.
TEST_F(MjCollisionTest, NarrowphaseCCDBuffer) {
  static constexpr char sphere_xml[] = R"(
  <mujoco>
    <worldbody>
      <replicate count="20" offset="0.01 0 0">
        <body>
          <freejoint/>
          <geom type="sphere" size="0.2"/>
        </body>
      </replicate>
    </worldbody>
  </mujoco>
  )";
  static constexpr char ellipsoid_xml[] = R"(
  <mujoco>
    <worldbody>
      <replicate count="20" offset="0.01 0 0">
        <body>
          <freejoint/>
          <geom type="ellipsoid" size="0.2 0.2 0.2"/>
        </body>
      </replicate>
    </worldbody>
  </mujoco>
  )";
  auto max_stack = [](const char* xml, int workers, int disable = 0) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    m->opt.disableflags = disable;
    MjDataPtr d = MakeData(m);
    mju_threadpool(d.get(), workers);
    mj_forward(m.get(), d.get());
    d->maxuse_stack = 0;
    mj_collision(m.get(), d.get());
    EXPECT_EQ(d->ncon, 190);
    return static_cast<ptrdiff_t>(d->maxuse_stack);
  };

  ptrdiff_t prim = max_stack(sphere_xml, 4);
  ptrdiff_t convex = max_stack(ellipsoid_xml, 4);
  ptrdiff_t ccd_buf = max_stack(ellipsoid_xml, 0) - max_stack(sphere_xml, 0);
  ASSERT_GT(ccd_buf, 0);
  EXPECT_LE(prim, max_stack(ellipsoid_xml, 4, mjDSBL_NATIVECCD));
  EXPECT_LT(prim - max_stack(sphere_xml, 0), ccd_buf / 10);
  EXPECT_GE(convex - prim, 4 * ccd_buf);

  static mjfCollision ccd = mjCOLLISIONFUNC[mjGEOM_ELLIPSOID][mjGEOM_ELLIPSOID];
  ptrdiff_t custom = 0;
  ptrdiff_t unmodified = 0;
  {
    ScopedCollisionFunc guard(
        mjGEOM_SPHERE, mjGEOM_SPHERE,
        [](const mjModel* m, mjData* d, mjPreContact* c, int g1, int g2,
           mjtNum margin) { return ccd(m, d, c, g1, g2, margin); });
    custom = max_stack(sphere_xml, 4);
    unmodified = max_stack(ellipsoid_xml, 4);
  }
  // Overridden pairs reserve mjMAXCONPAIR slots instead of 1; unmodified slots
  // keep their built-in reservation.
  constexpr ptrdiff_t kExtraCon =
      190 * (mjMAXCONPAIR - 1) * sizeof(mjPreContact);
  EXPECT_NEAR(custom - kExtraCon, convex, ccd_buf / 4);
  EXPECT_LT(custom - kExtraCon - prim, 10 * ccd_buf);
  EXPECT_EQ(unmodified, convex);
}

// Custom mjCOLLISIONFUNC callbacks may return up to mjMAXCONPAIR contacts
// without corrupting adjacent pairs in the narrowphase contact buffer.
TEST_F(MjCollisionTest, CustomCollisionFuncMaxContacts) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <freejoint/>
        <geom name="e1" type="ellipsoid" size="0.2 0.15 0.1"/>
      </body>
      <body pos="0.1 0 0">
        <freejoint/>
        <geom name="e2" type="ellipsoid" size="0.18 0.12 0.1"/>
      </body>
      <body pos="2 0 0">
        <freejoint/>
        <geom name="e3" type="ellipsoid" size="0.2 0.15 0.1"/>
      </body>
      <body pos="2.1 0 0">
        <freejoint/>
        <geom name="e4" type="ellipsoid" size="0.18 0.12 0.1"/>
      </body>
      <body pos="4 0 0">
        <freejoint/>
        <geom name="s1" size="0.125"/>
      </body>
      <body pos="4.125 0 0">
        <freejoint/>
        <geom name="s2" size="0.125"/>
      </body>
      <body pos="6 0 0">
        <freejoint/>
        <geom name="e5" type="ellipsoid" size="0.2 0.15 0.1"/>
      </body>
      <body pos="6.1 0 0">
        <freejoint/>
        <geom name="s3" size="0.125"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  int e1 = mj_name2id(m.get(), mjOBJ_GEOM, "e1");
  int e2 = mj_name2id(m.get(), mjOBJ_GEOM, "e2");
  int e3 = mj_name2id(m.get(), mjOBJ_GEOM, "e3");
  int e4 = mj_name2id(m.get(), mjOBJ_GEOM, "e4");
  int s1 = mj_name2id(m.get(), mjOBJ_GEOM, "s1");
  int s2 = mj_name2id(m.get(), mjOBJ_GEOM, "s2");
  int e5 = mj_name2id(m.get(), mjOBJ_GEOM, "e5");
  int s3 = mj_name2id(m.get(), mjOBJ_GEOM, "s3");
  ASSERT_EQ(mj_maxContact(m.get(), e1, e2, 0), 1);
  ASSERT_EQ(mj_maxContact(m.get(), e5, s3, 0), 1);

  static constexpr int kSphereEllipsoidCount = 4;
  static constexpr mjtNum kDistStep = 1.0f / 1024.0f;
  auto fill_ee = [](const mjModel*, mjData*, mjPreContact* c, int g1, int g2,
                    mjtNum) {
    for (int k = 0; k < mjMAXCONPAIR; ++k) {
      c[k] = {};
      c[k].dist = -static_cast<mjtNum>(k + 1) * kDistStep;
      c[k].pos[0] = static_cast<mjtNum>(g1 * 100 + g2);
      c[k].pos[1] = static_cast<mjtNum>(k);
      c[k].pos[2] = static_cast<mjtNum>(-k);
      c[k].normal[2] = 1;
    }
    return mjMAXCONPAIR;
  };
  auto fill_se = [](const mjModel*, mjData*, mjPreContact* c, int g1, int g2,
                    mjtNum) {
    for (int k = 0; k < kSphereEllipsoidCount; ++k) {
      c[k] = {};
      c[k].dist = -static_cast<mjtNum>(k + 1) * kDistStep;
      c[k].pos[0] = static_cast<mjtNum>(g1 * 100 + g2);
      c[k].pos[1] = static_cast<mjtNum>(k);
      c[k].pos[2] = static_cast<mjtNum>(-k);
      c[k].normal[1] = 1;
    }
    return kSphereEllipsoidCount;
  };

  mjfCollision orig_ee = mjCOLLISIONFUNC[mjGEOM_ELLIPSOID][mjGEOM_ELLIPSOID];
  mjfCollision orig_se = mjCOLLISIONFUNC[mjGEOM_SPHERE][mjGEOM_ELLIPSOID];
  {
    ScopedCollisionFunc guard_ee(mjGEOM_ELLIPSOID, mjGEOM_ELLIPSOID, fill_ee);
    ScopedCollisionFunc guard_se(mjGEOM_SPHERE, mjGEOM_ELLIPSOID, fill_se);
    mj_fwdPosition(m.get(), d.get());
  }
  EXPECT_EQ(mjCOLLISIONFUNC[mjGEOM_ELLIPSOID][mjGEOM_ELLIPSOID], orig_ee);
  EXPECT_EQ(mjCOLLISIONFUNC[mjGEOM_SPHERE][mjGEOM_ELLIPSOID], orig_se);

  EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 0);
  ASSERT_EQ(d->ncon, 2 * mjMAXCONPAIR + kSphereEllipsoidCount + 1);

  int count_e12 = 0;
  int count_e34 = 0;
  int count_se = 0;
  int count_ss = 0;
  auto check_custom = [&](const mjContact& con, int g1, int g2, int k,
                          int axis) {
    EXPECT_MJTNUM_EQ(con.dist, -static_cast<mjtNum>(k + 1) * kDistStep);
    EXPECT_MJTNUM_EQ(con.pos[0], static_cast<mjtNum>(g1 * 100 + g2));
    EXPECT_MJTNUM_EQ(con.pos[1], static_cast<mjtNum>(k));
    EXPECT_MJTNUM_EQ(con.pos[2], static_cast<mjtNum>(-k));
    for (int a = 0; a < 3; ++a) {
      EXPECT_MJTNUM_EQ(con.frame[a], a == axis ? 1 : 0);
    }
  };
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& con = d->contact[i];
    int g1 = con.geom[0];
    int g2 = con.geom[1];
    if (g1 == e1 && g2 == e2) {
      check_custom(con, e1, e2, count_e12++, 2);
    } else if (g1 == e3 && g2 == e4) {
      check_custom(con, e3, e4, count_e34++, 2);
    } else if (g1 == s3 && g2 == e5) {
      check_custom(con, s3, e5, count_se++, 1);
    } else if (g1 == s1 && g2 == s2) {
      ++count_ss;
      EXPECT_MJTNUM_EQ(con.dist, -0.125f);
      EXPECT_MJTNUM_EQ(con.pos[0], 4.0625f);
      EXPECT_MJTNUM_EQ(con.pos[1], 0);
      EXPECT_MJTNUM_EQ(con.pos[2], 0);
      EXPECT_MJTNUM_EQ(con.frame[0], 1);
      EXPECT_MJTNUM_EQ(con.frame[1], 0);
      EXPECT_MJTNUM_EQ(con.frame[2], 0);
    } else {
      ADD_FAILURE() << "unexpected contact pair (" << g1 << ", " << g2 << ")";
    }
  }
  EXPECT_EQ(count_e12, mjMAXCONPAIR);
  EXPECT_EQ(count_e34, mjMAXCONPAIR);
  EXPECT_EQ(count_se, kSphereEllipsoidCount);
  EXPECT_EQ(count_ss, 1);
}

TEST_F(MjCollisionTest, ArenaExhaustionPrefixContactsAndUnclampedDemand) {
  auto make_xml = [](const std::string& size_tag) {
    return R"(
    <mujoco>
      )" + size_tag +
           R"(
      <option ccd_iterations="0">
        <flag multiccd="disable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="boxes" pos="0 0 0.5">
          <joint name="z" type="slide" axis="0 0 1"/>
          <geom type="box" size="0.1 0.1 0.1" pos="-2.0 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="-1.5 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="-1.0 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="-0.5 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="0.0 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="0.5 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="1.0 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="1.5 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="2.0 0 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="2.5 0 0"/>
        </body>
      </worldbody>
    </mujoco>
    )";
  };

  char error[1024];
  std::string full_xml = make_xml("");
  MjModelPtr m_full = LoadModelFromString(full_xml, error, sizeof(error));
  ASSERT_THAT(m_full.get(), NotNull()) << error;
  MjDataPtr d_full = MakeData(m_full);
  ASSERT_THAT(d_full, NotNull());

  d_full->qpos[0] = -0.41;
  mj_kinematics(m_full.get(), d_full.get());
  mj_comPos(m_full.get(), d_full.get());
  mj_collision(m_full.get(), d_full.get());

  // 10 box-plane pairs * 4 contacts each = 40 contacts
  int full_ncon = d_full->ncon;
  ASSERT_EQ(full_ncon, 40);
  EXPECT_EQ(d_full->warning[mjWARN_CONTACTFULL].number, 0);

  // size memory via XML so stack allocations succeed, but only a prefix of
  // contacts fits on the arena during addPairContacts
  size_t mem = d_full->maxuse_arena - (full_ncon / 2) * sizeof(mjContact);
  ASSERT_GT(mem, d_full->maxuse_stack);
  std::string tight_xml =
      make_xml("<size memory=\"" + std::to_string(mem) + "\"/>");
  MjModelPtr m = LoadModelFromString(tight_xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  mock_warning_handler.ExpectWarnings("Too many contacts");
  d->qpos[0] = -0.41;
  mj_kinematics(m.get(), d.get());
  mj_comPos(m.get(), d.get());
  mj_collision(m.get(), d.get());

  EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].lastinfo, full_ncon);
  ASSERT_GT(d->ncon, 0);
  ASSERT_LT(d->ncon, full_ncon);
  for (int i = 0; i < d->ncon; i++) {
    EXPECT_EQ(d->contact[i].geom[0], d_full->contact[i].geom[0]);
    EXPECT_EQ(d->contact[i].geom[1], d_full->contact[i].geom[1]);
    EXPECT_MJTNUM_EQ(d->contact[i].dist, d_full->contact[i].dist);
    EXPECT_MJTNUM_EQ(d->contact[i].pos[0], d_full->contact[i].pos[0]);
    EXPECT_MJTNUM_EQ(d->contact[i].pos[1], d_full->contact[i].pos[1]);
    EXPECT_MJTNUM_EQ(d->contact[i].pos[2], d_full->contact[i].pos[2]);
  }
}

TEST_F(MjCollisionTest, SingleCollidingGeomWithVisualGeoms) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="a">
        <freejoint/>
        <geom name="a_vis0" size="0.5" contype="0" conaffinity="0"/>
        <geom name="a_col" pos="1 0 0" size="0.2"/>
        <geom name="a_vis1" pos="100 0 0" size="50"
          contype="0" conaffinity="0"/>
      </body>
      <body name="b">
        <freejoint/>
        <geom name="b_vis" size="0.5" contype="0" conaffinity="0"/>
        <geom name="b_col" pos="1.3 0 0" size="0.2"/>
      </body>
      <body name="c" pos="100 0 0">
        <freejoint/>
        <geom name="c_col" size="0.2"/>
      </body>
      <body name="d" pos="0.1 0 0">
        <freejoint/>
        <geom name="d_vis" size="0.2" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="a_vis0" geom2="d_vis"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int body_a = mj_name2id(m.get(), mjOBJ_BODY, "a");
  int body_b = mj_name2id(m.get(), mjOBJ_BODY, "b");
  ASSERT_EQ(m->body_bvhnum[body_a], 1);
  ASSERT_EQ(m->body_bvhnum[body_b], 1);

  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  EXPECT_THAT(
      colliding_pairs(m.get(), d.get()),
      ElementsAre(GeomPair("a_col", "b_col"), GeomPair("a_vis0", "d_vis")));

  // bvactive bypasses the single-BVH-node fast-path and marks active BVHs
  m->vis.global.bvactive = 1;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(
      colliding_pairs(m.get(), d.get()),
      ElementsAre(GeomPair("a_col", "b_col"), GeomPair("a_vis0", "d_vis")));
  EXPECT_TRUE(d->bvh_active[m->body_bvhadr[body_a]]);
  EXPECT_TRUE(d->bvh_active[m->body_bvhadr[body_b]]);
  m->vis.global.bvactive = 0;

  // mjDSBL_MIDPHASE bypasses body_bvhnum == 1 and falls back to all-to-all
  int a_vis1 = mj_name2id(m.get(), mjOBJ_GEOM, "a_vis1");
  m->geom_contype[a_vis1] = 1;
  m->opt.disableflags = mjDSBL_MIDPHASE;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(
      colliding_pairs(m.get(), d.get()),
      ElementsAre(GeomPair("a_col", "b_col"), GeomPair("a_vis0", "d_vis"),
                  GeomPair("a_vis1", "c_col")));
}

TEST_F(MjCollisionTest, ContactFilterCallbackIncludesZeroMaskGeoms) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option>
      <flag midphase="disable"/>
    </option>
    <worldbody>
      <body name="a">
        <freejoint/>
        <geom name="a_zero" size="0.2" contype="0" conaffinity="0"/>
        <geom name="a_far" pos="100 0 0" size="0.2"/>
      </body>
      <body name="b" pos="0.1 0 0">
        <freejoint/>
        <geom name="b_col" size="0.2"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()), IsEmpty());

  mjcb_contactfilter = [](const mjModel*, mjData*, int, int) { return 0; };
  mj_forward(m.get(), d.get());
  mjcb_contactfilter = nullptr;
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("a_zero", "b_col")));
}

TEST_F(MjCollisionTest, MidphaseLeafBitmaskPrunesSubtree) {
  // Body a has two geoms: a_far (mask 1) far away so pairCollidable(a, b) is
  // true, and a_near (mask 2) overlapping body b's multi-geom BVH (mask 1).
  // Once a descends to leaf a_near, filterGeomBody(a_near, b) prunes b's
  // entire subtree without traversing b's children.
  static constexpr char kXml[] = R"(
  <mujoco>
    <visual>
      <global bvactive="true"/>
    </visual>
    <worldbody>
      <body name="a">
        <freejoint/>
        <geom name="a_near" size="0.5" contype="2" conaffinity="2"/>
        <geom name="a_far" pos="10 0 0" size="0.1"
          contype="1" conaffinity="1"/>
      </body>
      <body name="b">
        <freejoint/>
        <geom name="b0" pos="-0.1 0 0" size="0.05"
          contype="1" conaffinity="1"/>
        <geom name="b1" pos="0.1 0 0" size="0.05"
          contype="1" conaffinity="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()), IsEmpty());

  int body_b = mj_name2id(m.get(), mjOBJ_BODY, "b");
  int bvhadr_b = m->body_bvhadr[body_b];
  ASSERT_EQ(m->body_bvhnum[body_b], 3);
  EXPECT_FALSE(d->bvh_active[bvhadr_b + 1]);
  EXPECT_FALSE(d->bvh_active[bvhadr_b + 2]);
}

TEST_F(MjCollisionTest, SpeculativeFastGeomIgnoresNonCollidingGeoms) {
  // A non-colliding geom with a large sweep (even when populated in the sweep
  // cache via an explicit <pair>) must not inflate body_max_sweep and defeat
  // midphase BVH pruning for the body's collidable geoms.
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <visual>
      <global bvactive="true"/>
    </visual>
    <worldbody>
      <geom name="dummy" pos="50 0 0" size="0.1" contype="0" conaffinity="0"/>
      <body name="a">
        <freejoint/>
        <geom name="a_far_vis" pos="20 0 0" size="0.1"
              contype="0" conaffinity="0"/>
        <geom name="a_col0" pos="-0.2 0 0" size="0.1"/>
        <geom name="a_col1" pos="0.2 0 0" size="0.1"/>
      </body>
      <body name="b" pos="0 0 0.15">
        <freejoint/>
        <geom name="b_near0" pos="-0.2 0 0" size="0.1"/>
        <geom name="b_near1" pos="0.2 0 0" size="0.1"/>
        <geom name="b_far0" pos="-0.2 1.5 0" size="0.1"/>
        <geom name="b_far1" pos="0.2 1.5 0" size="0.1"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="a_far_vis" geom2="dummy"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Spin body a around z at 10 rad/s: a_far_vis at x=20 sweeps ~2.0 m (enough
  // to overlap b's far subtree at y=1.5 if leaked into body_max_sweep), while
  // a_col0/a_col1 at |x|=0.2 sweep only ~0.02 m.
  d->qvel[5] = 10.0;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("a_col0", "b_near0"),
                          GeomPair("a_col1", "b_near1")));

  // Verify body b's BVH ran and pruned the internal node covering
  // b_far0/b_far1.
  int body_b = mj_name2id(m.get(), mjOBJ_BODY, "b");
  int bvhadr_b = m->body_bvhadr[body_b];
  int bvhnum_b = m->body_bvhnum[body_b];
  ASSERT_GE(bvhadr_b, 0);
  EXPECT_TRUE(d->bvh_active[bvhadr_b]);
  int g_far0 = mj_name2id(m.get(), mjOBJ_GEOM, "b_far0");
  int g_far1 = mj_name2id(m.get(), mjOBJ_GEOM, "b_far1");
  int found_far_parent = 0;
  for (int i = 0; i < bvhnum_b; i++) {
    int c0 = m->bvh_child[2 * (bvhadr_b + i)];
    int c1 = m->bvh_child[2 * (bvhadr_b + i) + 1];
    if (c0 >= 0 && c1 >= 0) {
      int id0 = m->bvh_nodeid[bvhadr_b + c0];
      int id1 = m->bvh_nodeid[bvhadr_b + c1];
      if ((id0 == g_far0 && id1 == g_far1) ||
          (id0 == g_far1 && id1 == g_far0)) {
        found_far_parent = 1;
        EXPECT_FALSE(d->bvh_active[bvhadr_b + i]);
      }
    }
  }
  EXPECT_EQ(found_far_parent, 1);
}

TEST_F(MjCollisionTest, SpeculativeCachedMotionArticulatedAndExplicitPair) {
  // Verify that the cached step motion catches:
  // 1) a welded child geom at the tip of a fast 2-link articulated arm, and
  // 2) an explicit <contact><pair> whose geoms have contype=0 conaffinity=0, so
  //    that they get step motion only because the pair names them.
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <worldbody>
      <geom name="arm_wall" type="box" size="0.5 0.01 0.5" pos="0 0.20 0"/>
      <body name="link1">
        <joint name="j1" axis="0 0 1"/>
        <geom name="g1" size="0.02" mass="1"/>
        <body name="link2" pos="0.2 0 0">
          <joint name="j2" axis="0 0 1"/>
          <geom name="g2" size="0.02" mass="1"/>
          <body name="tip_welded" pos="0.2 0 0">
            <geom name="tip_geom" type="box" size="0.02 0.02 0.02" mass="0.5"/>
          </body>
        </body>
      </body>
      <body name="explicit_ball" pos="5 0 0.036">
        <freejoint/>
        <geom name="explicit_ball_geom" size="0.03" mass="1"
              contype="0" conaffinity="0"/>
      </body>
      <body name="explicit_wall_body" mocap="true" pos="5 0 0">
        <geom name="explicit_wall" type="box" size="0.5 0.5 0.002"
              contype="0" conaffinity="0"/>
      </body>
      <body name="explicit_wall2_body" mocap="true" pos="10 0 0">
        <geom name="explicit_wall2" type="box" size="0.5 0.5 0.002"
              contype="0" conaffinity="0"/>
      </body>
      <body name="explicit_ball2" pos="10 0 0.036">
        <freejoint/>
        <geom name="explicit_ball2_geom" size="0.03" mass="1"
              contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="explicit_ball_geom" geom2="explicit_wall"/>
      <pair geom1="explicit_wall2" geom2="explicit_ball2_geom"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Check that one moving explicit-pair geom lands in pair_geom1 and the other
  // lands in pair_geom2.
  int g_ball1 = mj_name2id(m.get(), mjOBJ_GEOM, "explicit_ball_geom");
  int g_ball2 = mj_name2id(m.get(), mjOBJ_GEOM, "explicit_ball2_geom");
  ASSERT_EQ(m->npair, 2);
  bool ball1_in_geom1 =
      (m->pair_geom1[0] == g_ball1 || m->pair_geom1[1] == g_ball1);
  bool ball2_in_geom2 =
      (m->pair_geom2[0] == g_ball2 || m->pair_geom2[1] == g_ball2);
  ASSERT_TRUE(ball1_in_geom1);
  ASSERT_TRUE(ball2_in_geom2);

  // Spin both hinge joints so the welded tip sweeps through arm_wall at y=0.20.
  d->qvel[0] = 60.0;
  d->qvel[1] = 60.0;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              testing::Contains(GeomPair("arm_wall", "tip_geom")));

  // Move each explicit-pair ball 0.006 per step past its wall's 0.002
  // half-thickness: each pair is found only if that ball has step motion.
  mj_resetData(m.get(), d.get());
  int dof_ball1 = m->body_dofadr[m->geom_bodyid[g_ball1]];
  int dof_ball2 = m->body_dofadr[m->geom_bodyid[g_ball2]];
  d->qvel[dof_ball1 + 2] = -0.6;
  d->qvel[dof_ball2 + 2] = -0.6;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              testing::IsSupersetOf(
                  {GeomPair("explicit_ball_geom", "explicit_wall"),
                   GeomPair("explicit_ball2_geom", "explicit_wall2")}));

  // Stationary scene with speculative enabled: no spurious contacts.
  mj_resetData(m.get(), d.get());
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()), IsEmpty());
}

TEST_F(MjCollisionTest, SpeculativeFastGeomMeetsSlowMovingGeom) {
  // Two boxes close a gap of 0.04 within one step: one moves 0.03, more than
  // its 0.025 half-size, and the other moves 0.02 towards it. The pair is found
  // only if broadphase also sweeps the box that is not fast on its own.
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 0.045">
        <freejoint/>
        <geom name="fast" type="box" size="0.025 0.025 0.025"/>
      </body>
      <body pos="0 0 -0.045">
        <freejoint/>
        <geom name="slow" type="box" size="0.025 0.025 0.025"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  d->qvel[2] = -3.0;
  d->qvel[8] = 2.0;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              testing::Contains(GeomPair("fast", "slow")));
}

TEST_F(MjCollisionTest, SpeculativeFastBodyUsesMidphaseBvh) {
  // Fast multi-geom body approaching a multi-geom world body must keep midphase
  // BVH enabled: nearby thin wall is caught without tunneling while distant
  // static geoms are pruned by the sweep-padded BVH.
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <visual>
      <global bvactive="true"/>
    </visual>
    <worldbody>
      <geom name="near_wall" type="box" size="0.5 0.5 0.01" pos="0 0 0"/>
      <geom name="far_a" type="box" size="0.2 0.2 0.2" pos="10 0 0"/>
      <geom name="far_b" type="box" size="0.2 0.2 0.2" pos="11 0 0"/>
      <geom name="far_c" type="box" size="0.2 0.2 0.2" pos="-10 0 0"/>
      <geom name="far_d" type="box" size="0.2 0.2 0.2" pos="-11 0 0"/>
      <body name="fast_body" pos="0 0 0.25">
        <freejoint/>
        <geom name="ball1" type="sphere" size="0.03" pos="-0.05 0 0" mass="1"/>
        <geom name="ball2" type="sphere" size="0.03" pos="0.05 0 0" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_GE(m->body_bvhadr[0], 0);
  MjDataPtr d = MakeData(m);

  d->qvel[2] = -50.0;
  mj_step(m.get(), d.get());

  // Both spheres on fast_body caught near_wall and did not tunnel past z = 0.
  EXPECT_GT(d->qpos[2], 0.01);

  // Re-evaluate at the high-speed state to inspect midphase BVH activity.
  mj_resetData(m.get(), d.get());
  d->qvel[2] = -50.0;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("ball1", "near_wall"),
                          GeomPair("ball2", "near_wall")));

  int bvhadr0 = m->body_bvhadr[0];
  int bvhnum0 = m->body_bvhnum[0];
  EXPECT_TRUE(d->bvh_active[bvhadr0]);
  int g_far_a = mj_name2id(m.get(), mjOBJ_GEOM, "far_a");
  int g_far_c = mj_name2id(m.get(), mjOBJ_GEOM, "far_c");
  int found = 0;
  for (int i = 0; i < bvhnum0; i++) {
    int nodeid = m->bvh_nodeid[bvhadr0 + i];
    if (nodeid == g_far_a || nodeid == g_far_c) {
      found++;
      EXPECT_FALSE(d->bvh_active[bvhadr0 + i]);
    }
  }
  EXPECT_EQ(found, 2);
}

TEST_F(MjCollisionTest, SpeculativeMidphaseBvhFastMeetsSlow) {
  // Two multi-geom bodies close a 0.04 gap in one step: one moves 0.03 (past
  // its 0.025 half-size), the other moves 0.02 toward it. Midphase BVH must run
  // and must not prune the pair at the leaf OBB check.
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <visual>
      <global bvactive="true"/>
    </visual>
    <worldbody>
      <body name="fast_body" pos="0 0 0.045">
        <freejoint/>
        <geom name="fast" type="box" size="0.025 0.025 0.025"/>
        <geom name="fast_aux" type="box" size="0.025 0.025 0.025" pos="2 0 0"/>
      </body>
      <body name="slow_body" pos="0 0 -0.045">
        <freejoint/>
        <geom name="slow" type="box" size="0.025 0.025 0.025"/>
        <geom name="slow_aux" type="box" size="0.025 0.025 0.025" pos="-2 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_GE(m->body_bvhadr[1], 0);
  ASSERT_GE(m->body_bvhadr[2], 0);
  MjDataPtr d = MakeData(m);

  d->qvel[2] = -3.0;
  d->qvel[8] = 2.0;
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              testing::Contains(GeomPair("fast", "slow")));
  EXPECT_TRUE(d->bvh_active[m->body_bvhadr[1]]);
  EXPECT_TRUE(d->bvh_active[m->body_bvhadr[2]]);
}

TEST_F(MjCollisionTest, BroadphaseSleepMocapAndStaticPlanes) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="floor_body">
        <geom name="floor" type="plane" size="5 5 0.1"/>
      </body>
      <body name="vis_plane_body" pos="20 0 0">
        <geom name="vis_plane" type="plane" size="5 5 0.1"
          contype="0" conaffinity="0"/>
        <geom name="far_obstacle" size="0.1"/>
      </body>
      <body name="sleeper1" pos="0 0 0.09" sleep="init">
        <freejoint/>
        <geom name="s1" size="0.1"/>
      </body>
      <body name="sleeper2" pos="0.15 0 0.09" sleep="init">
        <freejoint/>
        <geom name="s2" size="0.1"/>
      </body>
      <body name="pusher" mocap="true" pos="5 0 0.09">
        <geom name="mocap_geom" size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // All dynamic bodies asleep and mocap far away: no contacts generated.
  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()), IsEmpty());

  // Move mocap body to touch only sleeper1 while all dynamic bodies are asleep:
  // mj_collision must detect mocap-vs-asleep even with nawake == 0, and
  // mj_forward then wakes the entire sleeping island {sleeper1, sleeper2}.
  int pusher = mj_name2id(m.get(), mjOBJ_BODY, "pusher");
  int mocap_id = m->body_mocapid[pusher];
  d->mocap_pos[3 * mocap_id + 0] = -0.1;
  mj_kinematics(m.get(), d.get());
  mj_comPos(m.get(), d.get());
  mj_collision(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("mocap_geom", "s1")));

  mj_forward(m.get(), d.get());
  EXPECT_THAT(colliding_pairs(m.get(), d.get()),
              ElementsAre(GeomPair("floor", "s1"), GeomPair("floor", "s2"),
                          GeomPair("mocap_geom", "s1"), GeomPair("s1", "s2")));
}

TEST_F(MjCollisionTest, BroadphaseSleepMatchesUnfiltered) {
  auto ordered_geom_pairs = [](const mjData* d) {
    std::vector<std::pair<int, int>> pairs;
    pairs.reserve(d->ncon);
    for (int i = 0; i < d->ncon; ++i) {
      pairs.emplace_back(d->contact[i].geom[0], d->contact[i].geom[1]);
    }
    return pairs;
  };

  // 1. All dynamic bodies asleep with no mocap bodies: early-exit returns 0.
  {
    static constexpr char kAllAsleepXml[] = R"(
    <mujoco>
      <option>
        <flag sleep="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="wall_body" pos="0 0 0">
          <geom name="wall" type="plane" size="5 5 0.1"/>
        </body>
        <body name="s1" pos="0 0 0.08" sleep="init">
          <freejoint/>
          <geom name="g1" size="0.1"/>
        </body>
        <body name="s2" pos="0.12 0 0.08" sleep="init">
          <freejoint/>
          <geom name="g2" size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
    )";
    char error[1024];
    MjModelPtr m = LoadModelFromString(kAllAsleepXml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 0);
    ASSERT_EQ(m->nmocap, 0);
    mj_collision(m.get(), d.get());
    EXPECT_EQ(d->ncon, 0);
  }

  // 2. Mostly-asleep scene with world/static planes, a mocap plane, sleeping
  //    bodies, and awake bodies: contacts and order must match disabling sleep
  //    and filtering out pairs with no awake or mocap body.
  {
    static constexpr char kMixedXml[] = R"(
    <mujoco>
      <option>
        <flag sleep="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="sleep_far" pos="-1.0 0 0.09" sleep="init">
          <freejoint/>
          <geom name="g_sleep_far" size="0.1"/>
        </body>
        <body name="sleep_near" pos="0.0 0 0.09" sleep="init">
          <freejoint/>
          <geom name="g_sleep_near" size="0.1"/>
        </body>
        <body name="awake_touch" pos="0.5 0 0.09">
          <freejoint/>
          <geom name="g_awake_touch" size="0.1"/>
        </body>
        <body name="static_plane_body" pos="0 0 0.01">
          <geom name="static_plane" type="plane" size="5 5 0.1"/>
        </body>
        <body name="mocap_plane_body" mocap="true" pos="0 0 5.0">
          <geom name="mocap_plane" type="plane" size="5 5 0.1"
                zaxis="0 0 -1"/>
        </body>
        <body name="awake_solo" pos="1.0 0 0.09">
          <freejoint/>
          <geom name="g_awake_solo" size="0.1"/>
        </body>
      </worldbody>
    </mujoco>
    )";
    char error[1024];
    MjModelPtr m = LoadModelFromString(kMixedXml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d_sleep = MakeData(m);
    MjDataPtr d_nosleep = MakeData(m);

    // Move mocap plane and awake_touch into contact with sleeping bodies.
    int awake_body = mj_name2id(m.get(), mjOBJ_BODY, "awake_touch");
    int awake_qadr = m->jnt_qposadr[m->body_jntadr[awake_body]];
    int mocap_body = mj_name2id(m.get(), mjOBJ_BODY, "mocap_plane_body");
    int mocap_id = m->body_mocapid[mocap_body];
    d_sleep->qpos[awake_qadr] = d_nosleep->qpos[awake_qadr] = 0.15;
    d_sleep->mocap_pos[3 * mocap_id + 2] =
        d_nosleep->mocap_pos[3 * mocap_id + 2] = 0.17;

    mj_kinematics(m.get(), d_sleep.get());
    mj_comPos(m.get(), d_sleep.get());
    int sleep_far_body = mj_name2id(m.get(), mjOBJ_BODY, "sleep_far");
    int sleep_near_body = mj_name2id(m.get(), mjOBJ_BODY, "sleep_near");
    int static_body = mj_name2id(m.get(), mjOBJ_BODY, "static_plane_body");
    int awake_solo_body = mj_name2id(m.get(), mjOBJ_BODY, "awake_solo");
    ASSERT_EQ(d_sleep->body_awake[sleep_far_body], mjS_ASLEEP);
    ASSERT_EQ(d_sleep->body_awake[sleep_near_body], mjS_ASLEEP);
    ASSERT_LT(d_sleep->nbody_awake, m->nbody);
    // Ensure static/mocap planes follow sleeping bodies and both an
    // always-colliding body and an awake body sit at indices >= nbody_awake.
    ASSERT_GT(static_body, sleep_near_body);
    ASSERT_GE(mocap_body, d_sleep->nbody_awake);
    ASSERT_GE(awake_solo_body, d_sleep->nbody_awake);
    mj_collision(m.get(), d_sleep.get());

    // Reference: disable sleep and filter using d_sleep's body_awake states.
    int saved_enbl = m->opt.enableflags;
    m->opt.enableflags &= ~mjENBL_SLEEP;
    mj_kinematics(m.get(), d_nosleep.get());
    mj_comPos(m.get(), d_nosleep.get());
    mj_collision(m.get(), d_nosleep.get());
    m->opt.enableflags = saved_enbl;

    auto is_mocap_welded = [&](int b) {
      return m->body_treeid[b] < 0 && m->body_weldid[b] != 0;
    };
    std::vector<std::pair<int, int>> expected;
    for (int i = 0; i < d_nosleep->ncon; ++i) {
      int g1 = d_nosleep->contact[i].geom[0];
      int g2 = d_nosleep->contact[i].geom[1];
      int b1 = m->geom_bodyid[g1];
      int b2 = m->geom_bodyid[g2];
      bool active1 =
          d_sleep->body_awake[b1] == mjS_AWAKE || is_mocap_welded(b1);
      bool active2 =
          d_sleep->body_awake[b2] == mjS_AWAKE || is_mocap_welded(b2);
      if (active1 || active2) {
        expected.emplace_back(g1, g2);
      }
    }
    EXPECT_GT(d_nosleep->ncon, d_sleep->ncon);
    EXPECT_EQ(ordered_geom_pairs(d_sleep.get()), expected);
  }
}

// scene for the passive-cull tests: sleeping and static multi-geom bodies near
// an actuated arm, a mocap pusher, a static plane, margins and gaps, and an
// optional flex
static std::string PassiveCullScene(const std::string& option, bool flex) {
  std::string xml = "<mujoco><option>" + option + "</option>";
  xml += R"(
    <worldbody>
      <geom name="floor" type="plane" size="3 3 0.1"/>
      <body name="low_plane_body" pos="0 0 -0.05">
        <geom type="plane" size="0.5 0.5 0.1"/>
      </body>
      <body name="slab" pos="0.5 0 0.3">
        <geom type="box" size="0.3 0.3 0.01"/>
        <geom type="box" size="0.02 0.02 0.02" pos="0.25 0.25 0.03" margin="0.01"/>
        <geom type="box" size="0.02 0.02 0.02" pos="-0.25 0.25 0.03" gap="0.005" margin="0.01"/>
        <geom type="sphere" size="0.05" pos="0 -0.25 0.06" contype="0" conaffinity="0"/>
      </body>)";
  // sleeping free bodies on the slab, each built from many boxes
  for (int p = 0; p < 6; p++) {
    double x = 0.3 + 0.2 * (p % 3), y = -0.1 + 0.2 * (p / 3);
    xml += "<body pos=\"" + std::to_string(x) + " " + std::to_string(y) +
           " 0.33\" sleep=\"init\"><freejoint/>";
    for (int g = 0; g < 16; g++) {
      double gx = -0.045 + 0.03 * (g % 4), gy = -0.045 + 0.03 * (g / 4);
      xml += "<geom type=\"box\" size=\"0.012 0.012 0.012\" pos=\"" +
             std::to_string(gx) + " " + std::to_string(gy) + " 0.012\"/>";
    }
    xml += "</body>";
  }
  xml += R"(
      <body name="pusher" mocap="true" pos="0.5 -0.6 0.34">
        <geom type="box" size="0.03 0.03 0.03"/>
      </body>
      <body name="arm" pos="0 0 0.45">
        <joint name="yaw" axis="0 0 1" damping="5" armature="0.05"/>
        <geom type="capsule" fromto="0 0 -0.45 0 0 0" size="0.03"/>
        <body>
          <joint name="pitch" axis="0 1 0" damping="5" armature="0.05"/>
          <geom type="capsule" fromto="0 0 0 0.45 0 0" size="0.02"/>
          <geom type="box" size="0.03 0.02 0.03" pos="0.5 0 0" margin="0.002"/>
        </body>
      </body>
      <body name="ball" pos="0.3 -0.1 0.8">
        <freejoint/>
        <geom type="sphere" size="0.03"/>
      </body>)";
  if (flex) {
    xml += R"(
      <flexcomp name="sheet" type="grid" dim="2" count="4 4 1" spacing="0.04 0.04 0.04"
                pos="0.9 0.6 0.5" radius="0.005" mass="0.02">
        <contact condim="3" selfcollide="none"/>
        <edge equality="true"/>
      </flexcomp>)";
  }
  xml += R"(
    </worldbody>
    <actuator>
      <position joint="yaw" kp="20"/>
      <position joint="pitch" kp="40"/>
    </actuator>
  </mujoco>)";
  return xml;
}

// reproduces the default bitmask test; any contact filter keeps mj_broadphase
// on its exact path
static int DefaultBitmaskFilter(const mjModel* m, mjData*, int g1, int g2) {
  return !(m->geom_contype[g1] & m->geom_conaffinity[g2]) &&
         !(m->geom_contype[g2] & m->geom_conaffinity[g1]);
}

// step two copies in lockstep, one with the default filter (passive cull) and
// one with an equivalent filter callback (exact path); contacts must be
// identical at every step
static void ExpectPassiveCullMatchesExact(const std::string& xml, int nstep,
                                          bool move_mocap) {
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d_cull = MakeData(m);
  MjDataPtr d_exact = MakeData(m);
  int npassive_pair = 0;
  for (int k = 0; k < nstep; k++) {
    for (mjData* d : {d_cull.get(), d_exact.get()}) {
      for (int i = 0; i < m->nu; i++) {
        d->ctrl[i] = 1.2 * std::sin(0.004 * k * (i + 1));
      }
      if (move_mocap && m->nmocap) {
        d->mocap_pos[1] = -0.6 + 0.0008 * k;
      }
    }
    mjcb_contactfilter = nullptr;
    mj_step(m.get(), d_cull.get());
    mjcb_contactfilter = DefaultBitmaskFilter;
    mj_step(m.get(), d_exact.get());
    mjcb_contactfilter = nullptr;

    ASSERT_EQ(d_cull->ncon, d_exact->ncon) << "step " << k;
    for (int i = 0; i < d_cull->ncon; i++) {
      const mjContact& a = d_cull->contact[i];
      const mjContact& b = d_exact->contact[i];
      ASSERT_EQ(a.geom[0], b.geom[0]) << "step " << k << " contact " << i;
      ASSERT_EQ(a.geom[1], b.geom[1]) << "step " << k << " contact " << i;
      ASSERT_EQ(a.dist, b.dist) << "step " << k << " contact " << i;
      for (int j = 0; j < 3; j++) {
        ASSERT_EQ(a.pos[j], b.pos[j]) << "step " << k << " contact " << i;
      }

      // count geom contacts between a body without dofs or asleep and one with
      // awake dofs
      if (a.geom[0] < 0 || a.geom[1] < 0) {
        continue;
      }
      int b1 = m->geom_bodyid[a.geom[0]];
      int b2 = m->geom_bodyid[a.geom[1]];
      int passive1 =
          m->body_treeid[b1] < 0 || d_cull->body_awake[b1] != mjS_AWAKE;
      int passive2 =
          m->body_treeid[b2] < 0 || d_cull->body_awake[b2] != mjS_AWAKE;
      npassive_pair += (passive1 != passive2);
    }
    for (int i = 0; i < m->nq; i++) {
      ASSERT_EQ(d_cull->qpos[i], d_exact->qpos[i]) << "step " << k;
    }
  }

  // the scene exercises contacts across the active/passive boundary
  EXPECT_GT(npassive_pair, 0);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullMatchesExactPath) {
  ExpectPassiveCullMatchesExact(
      PassiveCullScene("<flag sleep=\"enable\"/>", false), 1500, true);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullMatchesExactPathNoSleep) {
  // without sleep, static bodies are the passive entries
  ExpectPassiveCullMatchesExact(PassiveCullScene("", false), 600, true);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullMatchesExactPathOverride) {
  ExpectPassiveCullMatchesExact(
      PassiveCullScene("<flag sleep=\"enable\" override=\"enable\"/>", false),
      600, true);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullMatchesExactPathSpeculative) {
  ExpectPassiveCullMatchesExact(
      PassiveCullScene("<flag sleep=\"enable\" speculative=\"enable\"/>",
                       false),
      600, true);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullMatchesExactPathFlex) {
  ExpectPassiveCullMatchesExact(
      PassiveCullScene("<flag sleep=\"enable\"/>", true), 600, true);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullMocapOnly) {
  // all trees asleep, only the mocap pusher is active and sweeps into the
  // sleeping free bodies
  std::string xml = PassiveCullScene("<flag sleep=\"enable\"/>", false);
  for (const char* drop :
       {"<joint name=\"yaw\" axis=\"0 0 1\" damping=\"5\" armature=\"0.05\"/>",
        "<joint name=\"pitch\" axis=\"0 1 0\" damping=\"5\" "
        "armature=\"0.05\"/>",
        "<position joint=\"yaw\" kp=\"20\"/>",
        "<position joint=\"pitch\" kp=\"40\"/>"}) {
    xml.erase(xml.find(drop), std::string(drop).size());
  }
  xml.replace(xml.find("<body name=\"ball\" pos=\"0.3 -0.1 0.8\">"),
              std::string("<body name=\"ball\" pos=\"0.3 -0.1 0.8\">").size(),
              "<body name=\"ball\" pos=\"-1 -1 0.03\" sleep=\"init\">");
  ExpectPassiveCullMatchesExact(xml, 1200, true);
}

TEST_F(MjCollisionTest, BroadphasePassiveCullNearFlush) {
  // a static body and one on a slide joint at and around flush contact, with
  // and without margin on the static one: the edge of the cull; a static body
  // with one geom is tested with its exact AAMM, a row of three with bounds
  // that are tight for spheres, and one with far geoms with loose bounds
  auto check = [](const char* type, int layout, mjtNum margin) {
    std::string geom =
        std::string("type=\"") + type + "\" size=\"0.1 0.1 0.1\"";
    std::string passive = geom + " margin=\"" + std::to_string(margin) + "\"";
    auto passive_geom = [&](const char* name, const char* pos) {
      return "<geom name=\"" + std::string(name) + "\" " + passive + " pos=\"" +
             pos + "\"/>";
    };
    std::string block = passive_geom("block", "0 0 0");
    if (layout == 1) {
      block += passive_geom("left", "-0.3 0 0");
      block += passive_geom("right", "0.3 0 0");
    } else if (layout == 2) {
      block += passive_geom("far1", "5 5 5");
      block += passive_geom("far2", "-5 5 5");
    }

    // two far static bodies make the passive entries the majority, which
    // enables the cull
    std::string xml = "<mujoco><worldbody>";
    xml += "<body pos=\"9 0 0\"><geom " + geom + "/></body>";
    xml += "<body pos=\"-9 0 0\"><geom " + geom + "/></body>";
    xml += "<body name=\"block\">" + block + "</body>";
    xml += "<body name=\"slider\" pos=\"0 0 0.2\">";
    xml += "<joint type=\"slide\" axis=\"0 0 1\"/>";
    xml += "<geom name=\"slider\" " + geom + "/>";
    xml += "</body></worldbody></mujoco>";
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    for (mjtNum offset : {-1e-3, -1e-6, 0.0, 1e-6, 5e-4, 1e-3, 2e-3}) {
      d->qpos[0] = offset;
      mjcb_contactfilter = DefaultBitmaskFilter;
      mj_forward(m.get(), d.get());
      std::vector<GeomPair> exact = colliding_pairs(m.get(), d.get());
      mjcb_contactfilter = nullptr;
      mj_forward(m.get(), d.get());
      EXPECT_EQ(colliding_pairs(m.get(), d.get()), exact)
          << type << " layout " << layout << " margin " << margin << " offset "
          << offset;
      if (offset < margin) {
        EXPECT_THAT(colliding_pairs(m.get(), d.get()),
                    AllOf(Not(IsEmpty()), Each(GeomPair("block", "slider"))))
            << type << " layout " << layout << " margin " << margin
            << " offset " << offset;
      }
    }
  };
  for (const char* type : {"box", "sphere"}) {
    for (int layout : {0, 1, 2}) {
      for (mjtNum margin : {0.0, 1e-3}) {
        check(type, layout, margin);
      }
    }
  }
}

TEST_F(MjCollisionTest, BroadphaseSAPMatchesBruteForce) {
  std::string xml = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="rail_a" pos="0 -0.15 0.5">
        <geom name="rail_a" type="box" size="2.0 0.03 0.03"/>
      </body>
      <body name="rail_b" pos="0 0.15 0.5">
        <geom name="rail_b" type="box" size="2.0 0.03 0.03"/>
      </body>
  )";
  for (int i = 0; i < 40; ++i) {
    double x = -0.9 + 0.048 * i;
    double y = 0.06 * std::sin(1.3 * i);
    double z = (i < 20 ? 0.2 : 0.8) + 0.05 * std::cos(0.9 * i);
    xml += "      <body pos=\"" + std::to_string(x) + " " + std::to_string(y) +
           " " + std::to_string(z) + "\"" + (i < 20 ? " sleep=\"init\"" : "") +
           ">\n";
    xml += "        <freejoint/>\n";
    xml += "        <geom name=\"s" + std::to_string(i) +
           "\" type=\"sphere\" size=\"0.055\"/>\n";
    xml += "      </body>\n";
  }
  xml += "    </worldbody>\n  </mujoco>\n";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_kinematics(m.get(), d.get());
  mj_comPos(m.get(), d.get());
  mj_collision(m.get(), d.get());

  // Compute exact colliding awake sphere-sphere pairs by brute force
  std::vector<GeomPair> expected_spheres;
  for (int g1 = 0; g1 < m->ngeom; ++g1) {
    if (m->geom_type[g1] != mjGEOM_SPHERE) continue;
    int b1 = m->geom_bodyid[g1];
    bool awake1 = d->body_awake[b1] == mjS_AWAKE;
    for (int g2 = g1 + 1; g2 < m->ngeom; ++g2) {
      if (m->geom_type[g2] != mjGEOM_SPHERE) continue;
      int b2 = m->geom_bodyid[g2];
      bool awake2 = d->body_awake[b2] == mjS_AWAKE;
      if (!awake1 && !awake2) continue;
      mjtNum dx = d->geom_xpos[3 * g1 + 0] - d->geom_xpos[3 * g2 + 0];
      mjtNum dy = d->geom_xpos[3 * g1 + 1] - d->geom_xpos[3 * g2 + 1];
      mjtNum dz = d->geom_xpos[3 * g1 + 2] - d->geom_xpos[3 * g2 + 2];
      mjtNum rsum = m->geom_size[3 * g1] + m->geom_size[3 * g2];
      if (dx * dx + dy * dy + dz * dz < rsum * rsum) {
        std::string n1 = mj_id2name(m.get(), mjOBJ_GEOM, g1);
        std::string n2 = mj_id2name(m.get(), mjOBJ_GEOM, g2);
        expected_spheres.emplace_back(std::min(n1, n2), std::max(n1, n2));
      }
    }
  }
  std::sort(expected_spheres.begin(), expected_spheres.end());

  std::vector<GeomPair> actual_spheres;
  for (const GeomPair& p : colliding_pairs(m.get(), d.get())) {
    if (p.first[0] == 's' && p.second[0] == 's') {
      actual_spheres.push_back(p);
    }
  }
  EXPECT_GT(expected_spheres.size(), 5u);
  EXPECT_EQ(actual_spheres, expected_spheres);
}

TEST_F(MjCollisionTest, FlexSAPSelfCollideMatchesNarrow) {
  auto make_xml = [](const char* mode) {
    return std::string(R"(
    <mujoco>
      <worldbody>
        <flexcomp name="cloth" type="grid" dim="2" count="4 4 1"
                  spacing="0.05 0.05 0.05" pos="0 0 0.5" radius="0.008" mass="1">
          <edge equality="true"/>
          <contact selfcollide=")") +
           mode + R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
  };

  char error[1024];
  std::string xml_sap = make_xml("sap");
  std::string xml_narrow = make_xml("narrow");
  MjModelPtr m_sap = LoadModelFromString(xml_sap.c_str(), error, sizeof(error));
  ASSERT_THAT(m_sap.get(), NotNull()) << error;
  MjModelPtr m_narrow =
      LoadModelFromString(xml_narrow.c_str(), error, sizeof(error));
  ASSERT_THAT(m_narrow.get(), NotNull()) << error;

  MjDataPtr d_sap = MakeData(m_sap);
  MjDataPtr d_narrow = MakeData(m_narrow);

  // Fold the cloth along X so non-adjacent triangles self-intersect
  int nvert = m_sap->flex_vertnum[0];
  for (int v = 0; v < nvert; ++v) {
    int b = m_sap->flex_vertbodyid[v];
    int qadr = m_sap->jnt_qposadr[m_sap->body_jntadr[b]];
    double x = m_sap->body_pos[3 * b + 0];
    if (x > 0.02) {
      d_sap->qpos[qadr + 0] = -2.0 * x + 0.01;
      d_sap->qpos[qadr + 2] = 0.005;
    }
    d_narrow->qpos[qadr + 0] = d_sap->qpos[qadr + 0];
    d_narrow->qpos[qadr + 1] = d_sap->qpos[qadr + 1];
    d_narrow->qpos[qadr + 2] = d_sap->qpos[qadr + 2];
  }

  mj_forward(m_sap.get(), d_sap.get());
  mj_forward(m_narrow.get(), d_narrow.get());

  EXPECT_GT(d_sap->ncon, 0);
  ASSERT_EQ(d_sap->ncon, d_narrow->ncon);

  auto sorted_pairs = [](const mjData* d) {
    std::vector<std::pair<std::pair<int, int>, mjtNum>> out;
    out.reserve(d->ncon);
    for (int i = 0; i < d->ncon; ++i) {
      int e0 = std::min(d->contact[i].elem[0], d->contact[i].elem[1]);
      int e1 = std::max(d->contact[i].elem[0], d->contact[i].elem[1]);
      out.push_back({{e0, e1}, d->contact[i].dist});
    }
    std::sort(out.begin(), out.end());
    return out;
  };

  auto c_sap = sorted_pairs(d_sap.get());
  auto c_narrow = sorted_pairs(d_narrow.get());
  for (size_t i = 0; i < c_sap.size(); ++i) {
    EXPECT_EQ(c_sap[i].first, c_narrow[i].first);
    EXPECT_NEAR(c_sap[i].second, c_narrow[i].second, MjTol(1e-5, 1e-4));
  }
}

TEST_F(MjCollisionTest, FlexSelfCollideSkipsSharedBodyPreArena) {
  auto make_grid_xml = [](int n, const char* mode) {
    return std::string(R"(
      <mujoco>
        <worldbody>
          <flexcomp name="cloth" type="grid" dim="2" count=")") +
           std::to_string(n) + " " + std::to_string(n) + R"( 1"
                    spacing="0.05 0.05 0.05" pos="0 0 0.5"
                    radius="0.008" mass="1">
            <edge equality="true"/>
            <contact selfcollide=")" +
           mode + R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>)";
  };

  struct CollisionMemory {
    mjtSize arena = 0;
    mjtSize stack = 0;
  };
  auto measure_collision_mem = [&](const std::string& xml,
                                   int expected_ncon) -> CollisionMemory {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    if (!m) {
      return {};
    }
    EXPECT_EQ(m->flex_interp[0], 0);
    MjDataPtr d = MakeData(m);
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    mj_flex(m.get(), d.get());
    EXPECT_EQ(d->parena, 0u);
    d->maxuse_arena = 0;
    d->maxuse_stack = 0;
    mj_collision(m.get(), d.get());
    EXPECT_EQ(d->ncon, expected_ncon);
    return {d->maxuse_arena, d->maxuse_stack};
  };

  // 1. 6-body, 5-triangle fan around a shared center vertex (all 10 pairs
  // share body 0 and have overlapping AABBs; 0 non-adjacent pairs): bvh, sap,
  // and narrow skip every pair before arena insertion, leaving parena at 0
  // (maxuse_arena == maxuse_stack) and using far less arena than a 6-body,
  // 2-triangle disjoint flex with one overlapping pair.
  auto make_fan_xml = [](const char* mode) {
    return std::string(R"(
      <mujoco>
        <worldbody>
          <flexcomp name="fan" type="direct" dim="2" radius="0.008" mass="1"
                    point="0 0 0  .05 0 0  .015 .048 0
                           -.04 .029 0  -.04 -.029 0  .015 -.048 0"
                    element="0 1 2  0 2 3  0 3 4  0 4 5  0 5 1">
            <edge equality="true"/>
            <contact selfcollide=")") +
           mode + R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>)";
  };
  auto make_disjoint_xml = [](const char* mode) {
    return std::string(R"(
      <mujoco>
        <worldbody>
          <flexcomp name="two" type="direct" dim="2" radius="0.008" mass="1"
                    point="0 0 0  .05 0 0  0 .05 0
                           .05 0 .004  .05 .05 .004  0 .05 .004"
                    element="0 1 2  3 4 5">
            <edge equality="true"/>
            <contact selfcollide=")") +
           mode + R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>)";
  };
  CollisionMemory mem_fan_none = measure_collision_mem(make_fan_xml("none"), 0);
  for (const char* mode : {"bvh", "sap", "narrow"}) {
    SCOPED_TRACE(std::string("fan_") + mode);
    CollisionMemory mem_fan = measure_collision_mem(make_fan_xml(mode), 0);
    CollisionMemory mem_disjoint =
        measure_collision_mem(make_disjoint_xml(mode), 1);
    EXPECT_EQ(mem_fan.arena, mem_fan.stack);
    if (std::strcmp(mode, "narrow") == 0) {
      EXPECT_EQ(mem_fan.arena, mem_fan_none.arena);
    }
    EXPECT_LT(mem_fan.arena, mem_disjoint.arena);
  }

  // 2. Straight 1D rod (16 segments, 15 adjacent AABB overlaps, 0 non-adjacent
  // AABB overlaps since spacing 0.05 > 2*radius 0.016): bvh and sap skip all
  // adjacent pairs before arena insertion (maxuse_arena == maxuse_stack, with
  // zero arena pairs pushed), staying strictly below "narrow" (which pushes
  // non-adjacent pairs onto the arena).
  auto make_rod_xml = [](const char* mode) {
    return std::string(R"(
      <mujoco>
        <worldbody>
          <flexcomp name="rod" type="grid" dim="1" count="17 1 1"
                    spacing="0.05 0.05 0.05" pos="0 0 0.5"
                    radius="0.008" mass="1">
            <edge equality="true"/>
            <contact selfcollide=")") +
           mode + R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>)";
  };
  CollisionMemory mem_rod_none = measure_collision_mem(make_rod_xml("none"), 0);
  CollisionMemory mem_rod_bvh = measure_collision_mem(make_rod_xml("bvh"), 0);
  CollisionMemory mem_rod_sap = measure_collision_mem(make_rod_xml("sap"), 0);
  CollisionMemory mem_rod_narrow =
      measure_collision_mem(make_rod_xml("narrow"), 0);
  EXPECT_EQ(mem_rod_none.arena, mem_rod_none.stack);
  EXPECT_EQ(mem_rod_bvh.arena, mem_rod_bvh.stack);
  EXPECT_EQ(mem_rod_sap.arena, mem_rod_sap.stack);
  EXPECT_LT(mem_rod_bvh.arena, mem_rod_narrow.arena);
  EXPECT_LT(mem_rod_sap.arena, mem_rod_narrow.arena);

  // 3. Folded 4x4 cloth with both adjacent and non-adjacent overlaps: verify
  // cross-mode consistency across bvh, sap, and narrow (all route through
  // pushSelfElemElem), confirming non-adjacent pairs still enter the arena and
  // produce consistent contacts.
  auto run_folded = [&](const char* mode, mjtSize* collision_arena) {
    char error[1024];
    std::string xml = make_grid_xml(4, mode);
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    if (!m) {
      return std::vector<mjContact>{};
    }
    MjDataPtr d = MakeData(m);
    int nvert = m->flex_vertnum[0];
    for (int v = 0; v < nvert; ++v) {
      int b = m->flex_vertbodyid[v];
      int qadr = m->jnt_qposadr[m->body_jntadr[b]];
      mjtNum x = m->body_pos[3 * b + 0];
      if (x > mjtNum{0.02}) {
        d->qpos[qadr + 0] = -2 * x + mjtNum{0.01};
        d->qpos[qadr + 2] = mjtNum{0.005};
      }
    }
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    mj_flex(m.get(), d.get());
    d->maxuse_arena = 0;
    d->maxuse_stack = 0;
    mj_collision(m.get(), d.get());
    *collision_arena = d->maxuse_arena;
    std::vector<mjContact> cons(d->contact, d->contact + d->ncon);
    std::sort(cons.begin(), cons.end(),
              [](const mjContact& a, const mjContact& b) {
                auto key = [](const mjContact& c) {
                  return std::make_tuple(std::min(c.elem[0], c.elem[1]),
                                         std::max(c.elem[0], c.elem[1]), c.dist,
                                         c.pos[0], c.pos[1], c.pos[2]);
                };
                return key(a) < key(b);
              });
    return cons;
  };

  mjtSize arena_none = 0, arena_bvh = 0, arena_sap = 0, arena_narrow = 0;
  EXPECT_TRUE(run_folded("none", &arena_none).empty());
  auto c_bvh = run_folded("bvh", &arena_bvh);
  auto c_sap = run_folded("sap", &arena_sap);
  auto c_narrow = run_folded("narrow", &arena_narrow);
  EXPECT_GT(arena_bvh, arena_none);
  EXPECT_GT(arena_sap, arena_none);
  EXPECT_GT(arena_narrow, arena_none);
  ASSERT_GT(c_bvh.size(), 0u);
  ASSERT_EQ(c_sap.size(), c_bvh.size());
  ASSERT_EQ(c_narrow.size(), c_bvh.size());
  const mjtNum tol = MjTol(1e-6, 1e-4);
  for (size_t i = 0; i < c_bvh.size(); ++i) {
    for (const auto* other : {&c_sap[i], &c_narrow[i]}) {
      EXPECT_EQ(std::min(c_bvh[i].elem[0], c_bvh[i].elem[1]),
                std::min(other->elem[0], other->elem[1]));
      EXPECT_EQ(std::max(c_bvh[i].elem[0], c_bvh[i].elem[1]),
                std::max(other->elem[0], other->elem[1]));
      EXPECT_NEAR(c_bvh[i].dist, other->dist, tol);
      mjtNum sign = (c_bvh[i].elem[0] == other->elem[0]) ? 1 : -1;
      for (int k = 0; k < 3; ++k) {
        EXPECT_NEAR(c_bvh[i].pos[k], other->pos[k], tol);
        EXPECT_NEAR(c_bvh[i].frame[k], sign * other->frame[k], tol);
      }
    }
  }
}

TEST_F(MjCollisionTest, Flex1D2DRodTriangleMatchesGeomAndSwap) {
  const mjtNum tol = MjTol(1e-10, 1e-4);

  auto run_and_sort = [](const std::string& xml) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    if (!m) return std::vector<mjContact>{};
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    std::vector<mjContact> cons(d->contact, d->contact + d->ncon);
    std::sort(cons.begin(), cons.end(),
              [](const mjContact& a, const mjContact& b) {
                return std::make_tuple(a.dist, a.pos[0], a.pos[1], a.pos[2],
                                       a.frame[0], a.frame[1], a.frame[2]) <
                       std::make_tuple(b.dist, b.pos[0], b.pos[1], b.pos[2],
                                       b.frame[0], b.frame[1], b.frame[2]);
              });
    return cons;
  };

  auto check_swap = [&](const std::string& xml_ab, const std::string& xml_ba) {
    auto cab = run_and_sort(xml_ab);
    auto cba = run_and_sort(xml_ba);
    EXPECT_GT(cab.size(), 0u);
    EXPECT_EQ(cab.size(), cba.size());
    if (cab.size() == cba.size()) {
      // Sort cba with negated normal so ties break identically to cab.
      std::sort(
          cba.begin(), cba.end(), [](const mjContact& a, const mjContact& b) {
            return std::make_tuple(a.dist, a.pos[0], a.pos[1], a.pos[2],
                                   -a.frame[0], -a.frame[1], -a.frame[2]) <
                   std::make_tuple(b.dist, b.pos[0], b.pos[1], b.pos[2],
                                   -b.frame[0], -b.frame[1], -b.frame[2]);
          });
      for (size_t i = 0; i < cab.size(); ++i) {
        EXPECT_NEAR(cab[i].dist, cba[i].dist, tol);
        for (int k = 0; k < 3; ++k) {
          EXPECT_NEAR(cab[i].pos[k], cba[i].pos[k], tol);
          EXPECT_NEAR(cab[i].frame[k], -cba[i].frame[k], tol);
        }
      }
    }
    return cab;
  };

  // 1. Capsule 1D rod vs. 2D 2x2 cloth (2 triangles sharing diagonal edge):
  // both separated and penetrating poses match rigid capsule geom & swap order.
  for (double z : {0.012, -0.002}) {
    SCOPED_TRACE("capsule_z=" + std::to_string(z));
    std::string cloth = R"(
      <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                spacing="0.1 0.1 0.1" pos="0 0 0" radius="0.005" mass="1">
        <edge equality="true"/>
        <contact selfcollide="none" margin="0.002"/>
      </flexcomp>)";
    char rod_buf[512], geom_buf[512];
    std::snprintf(rod_buf, sizeof(rod_buf), R"(
      <flexcomp name="rod" type="direct" dim="1" radius="0.01" mass="0.1"
                point="-0.03 0.0 %g  0.03 0.0 %g" element="0 1">
        <edge equality="true"/>
        <contact selfcollide="none" margin="0.002"/>
      </flexcomp>)",
                  z, z);
    std::snprintf(geom_buf, sizeof(geom_buf), R"(
      <geom name="cap" type="capsule" fromto="-0.03 0.0 %g  0.03 0.0 %g"
            size="0.01" margin="0.002"/>)",
                  z, z);
    auto wrap = [](const std::string& body) {
      return "<mujoco><worldbody>" + body + "</worldbody></mujoco>";
    };

    auto c_rod = check_swap(wrap(std::string(rod_buf) + cloth),
                            wrap(cloth + std::string(rod_buf)));
    auto c_geom = run_and_sort(wrap(std::string(geom_buf) + cloth));
    ASSERT_EQ(c_rod.size(), c_geom.size());
    EXPECT_GE(c_rod.size(), 2u);
    for (size_t i = 0; i < c_rod.size(); ++i) {
      EXPECT_NEAR(c_rod[i].dist, c_geom[i].dist, tol);
      for (int k = 0; k < 3; ++k) {
        EXPECT_NEAR(c_rod[i].pos[k], c_geom[i].pos[k], tol);
        EXPECT_NEAR(c_rod[i].frame[k], c_geom[i].frame[k], tol);
      }
    }
  }

  // 2. Box-section 1D rod vs. 2D 2x2 cloth: separated (Regime 1) and
  // penetrating (Regime 2) match rigid box geom and swap symmetry.
  for (double z : {0.014, 0.004}) {
    SCOPED_TRACE("box_z=" + std::to_string(z));
    std::string cloth = R"(
      <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                spacing="0.1 0.1 0.1" pos="0 0 0" radius="0.005" mass="1">
        <edge equality="true"/>
        <contact selfcollide="none" margin="0.002"/>
      </flexcomp>)";
    char rod_buf[512], geom_buf[512];
    std::snprintf(rod_buf, sizeof(rod_buf), R"(
      <flexcomp name="brod" type="grid" dim="1" count="3 1 1"
                spacing="0.08 0.08 0.08" pos="0 0 %g" mass="0.1">
        <contact selfcollide="none" margin="0.002"/>
        <elasticity young="1e6" damping="0.01" section="box"
                    sectionsize="0.006 0.010"/>
      </flexcomp>)",
                  z);
    // Two axis-aligned boxes matching the two 0.08 m segments of brod centered
    // at x = -0.04 and x = +0.04 (u = +y has size 0.006, v = +z has 0.010).
    std::snprintf(geom_buf, sizeof(geom_buf), R"(
      <geom name="b0" type="box" pos="-0.04 0 %g"
            size="0.04 0.006 0.010" margin="0.002"/>
      <geom name="b1" type="box" pos="0.04 0 %g"
            size="0.04 0.006 0.010" margin="0.002"/>)",
                  z, z);
    auto wrap = [](const std::string& body) {
      return "<mujoco><worldbody>" + body + "</worldbody></mujoco>";
    };

    auto c_rod = check_swap(wrap(std::string(rod_buf) + cloth),
                            wrap(cloth + std::string(rod_buf)));
    ASSERT_GT(c_rod.size(), 0u);
    // Asymmetric box cross-section check: swapping m1/m2 would change z
    // half-thickness from 0.012 to 0.006 and break the 0.002 depth delta.
    char rect_buf[512];
    std::snprintf(rect_buf, sizeof(rect_buf), R"(
      <flexcomp name="rrod" type="grid" dim="1" count="3 1 1"
                spacing="0.08 0.08 0.08" pos="0 0 %g" mass="0.1">
        <contact selfcollide="none" margin="0.002"/>
        <elasticity young="1e6" damping="0.01" section="box"
                    sectionsize="0.006 0.012"/>
      </flexcomp>)",
                  z);
    auto c_rect = check_swap(wrap(std::string(rect_buf) + cloth),
                             wrap(cloth + std::string(rect_buf)));
    ASSERT_GT(c_rect.size(), 0u);
    // Box half-thickness 0.012 must penetrate deeper than 0.010 by 0.002.
    EXPECT_NEAR(c_rect[0].dist, c_rod[0].dist - 0.002, tol);
    // Rigid box reference must have identical minimum distance.
    auto c_geom = run_and_sort(wrap(std::string(geom_buf) + cloth));
    ASSERT_GT(c_geom.size(), 0u);
    EXPECT_NEAR(c_rod[0].dist, c_geom[0].dist, tol);
  }

  // 3. skip_body2 in triNeighbors: rod's second vertex shares a body with the
  // neighbor triangle's opposite vertex, so broadphase filters that neighbor
  // out. Without skip_body2, triangle 1 (which does not own the shared edge)
  // would suppress the edge contact expecting filtered triangle 0 to emit it.
  {
    const char* xml_ab = R"(
      <mujoco><worldbody>
        <body name="shared" pos="0 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="r0" pos="0.05 0.02 0.011"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="c0" pos="0 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="c1" pos="0.1 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="c2" pos="0 0.1 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
      </worldbody><deformable>
        <flex name="rod" dim="1" radius="0.008"
              body="r0 shared" vertex="0 0 0  0.05 0.08 0.011"
              element="0 1"/>
        <flex name="cloth" dim="2" radius="0.005"
              body="c0 c1 c2 shared"
              vertex="0 0 0  0 0 0  0 0 0  0.1 0.1 0"
              element="1 3 2  0 1 2"/>
      </deformable></mujoco>)";
    const char* xml_ba = R"(
      <mujoco><worldbody>
        <body name="shared" pos="0 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="r0" pos="0.05 0.02 0.011"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="c0" pos="0 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="c1" pos="0.1 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
        <body name="c2" pos="0 0.1 0"><freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
        </body>
      </worldbody><deformable>
        <flex name="cloth" dim="2" radius="0.005"
              body="c0 c1 c2 shared"
              vertex="0 0 0  0 0 0  0 0 0  0.1 0.1 0"
              element="1 3 2  0 1 2"/>
        <flex name="rod" dim="1" radius="0.008"
              body="r0 shared" vertex="0 0 0  0.05 0.08 0.011"
              element="0 1"/>
      </deformable></mujoco>)";
    auto c_skip = check_swap(xml_ab, xml_ba);
    EXPECT_GE(c_skip.size(), 2u);
    bool has_diag_contact = false;
    for (const auto& c : c_skip) {
      if (std::abs(c.pos[0] - 0.05) < 1e-3 &&
          std::abs(c.pos[1] - 0.05) < 1e-3) {
        has_diag_contact = true;
      }
    }
    EXPECT_TRUE(has_diag_contact);
  }
}

TEST_F(MjCollisionTest, Flex1D3DRodTetrahedronMatchesGeomAndSwap) {
  const mjtNum tol = MjTol(1e-10, 1e-4);

  auto run_one = [](const std::string& xml, mjContact* out) {
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    if (!m) return -1;
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    if (d->ncon > 0 && out) {
      *out = d->contact[0];
    }
    return d->ncon;
  };

  auto wrap = [](const std::string& body) {
    return "<mujoco><worldbody>" + body + "</worldbody></mujoco>";
  };

  std::string tet = R"(
    <flexcomp name="tet" type="direct" dim="3" radius="0.003" mass="1"
              point="0 0 0  0.1 0 0  0 0.1 0  0 0 0.1" element="0 1 2 3">
      <contact selfcollide="none" margin="0.004"/>
    </flexcomp>)";

  // 1. Capsule 1D rod vs. 3D tetrahedron (separated and penetrating).
  for (double z : {-0.012, 0.01}) {
    SCOPED_TRACE("cap_tet_z=" + std::to_string(z));
    char rod_buf[512], geom_buf[512];
    std::snprintf(rod_buf, sizeof(rod_buf), R"(
      <flexcomp name="rod" type="direct" dim="1" radius="0.008" mass="0.1"
                point="0.02 0.02 %g  0.05 0.02 %g" element="0 1">
        <edge equality="true"/>
        <contact selfcollide="none" margin="0.004"/>
      </flexcomp>)",
                  z, z - 0.002);
    std::snprintf(geom_buf, sizeof(geom_buf), R"(
      <geom name="cap" type="capsule" fromto="0.02 0.02 %g  0.05 0.02 %g"
            size="0.008" margin="0.004"/>)",
                  z, z - 0.002);
    mjContact c_ab, c_ba, c_geom;
    ASSERT_EQ(run_one(wrap(std::string(rod_buf) + tet), &c_ab), 1);
    ASSERT_EQ(run_one(wrap(tet + std::string(rod_buf)), &c_ba), 1);
    ASSERT_EQ(run_one(wrap(std::string(geom_buf) + tet), &c_geom), 1);
    EXPECT_NEAR(c_ab.dist, c_geom.dist, tol);
    EXPECT_NEAR(c_ab.dist, c_ba.dist, tol);
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(c_ab.pos[k], c_geom.pos[k], tol);
      EXPECT_NEAR(c_ab.frame[k], c_geom.frame[k], tol);
      EXPECT_NEAR(c_ab.pos[k], c_ba.pos[k], tol);
      EXPECT_NEAR(c_ab.frame[k], -c_ba.frame[k], tol);
    }
  }

  // 2. Box-section 1D rod vs. 3D tetrahedron (separated and penetrating) with
  // asymmetric sectionsize so m1/m2 axis swaps change penetration depth, and a
  // slightly tilted base face so the Regime-1 witness point is unique.
  std::string tet_tilt = R"(
    <flexcomp name="tet" type="direct" dim="3" radius="0.003" mass="1"
              point="0 0 0  0.1 0 0.004  0 0.1 0.002  0 0 0.1"
              element="0 1 2 3">
      <contact selfcollide="none" margin="0.004"/>
    </flexcomp>)";
  for (double z : {-0.013, 0.006}) {
    SCOPED_TRACE("box_tet_z=" + std::to_string(z));
    char rod_buf[512], geom_buf[512];
    // Segment 0 spans x in [0.05, 0.12] (colliding); segment 1 spans
    // [0.12, 0.19] (disjoint from tet).
    std::snprintf(rod_buf, sizeof(rod_buf), R"(
      <flexcomp name="brod" type="grid" dim="1" count="3 1 1"
                spacing="0.07 0.07 0.07" pos="0.12 0.02 %g" mass="0.1">
        <contact selfcollide="none" margin="0.004"/>
        <elasticity young="1e6" damping="0.01" section="box"
                    sectionsize="0.006 0.012"/>
      </flexcomp>)",
                  z);
    std::snprintf(geom_buf, sizeof(geom_buf), R"(
      <geom name="b0" type="box" pos="0.085 0.02 %g"
            xyaxes="0 1 0  0 0 1" size="0.006 0.012 0.035" margin="0.004"/>)",
                  z);
    mjContact c_ab, c_ba, c_geom;
    ASSERT_EQ(run_one(wrap(std::string(rod_buf) + tet_tilt), &c_ab), 1);
    ASSERT_EQ(run_one(wrap(tet_tilt + std::string(rod_buf)), &c_ba), 1);
    ASSERT_EQ(run_one(wrap(std::string(geom_buf) + tet_tilt), &c_geom), 1);
    EXPECT_NEAR(c_ab.dist, c_geom.dist, tol);
    EXPECT_NEAR(c_ab.dist, c_ba.dist, tol);
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(c_ab.pos[k], c_geom.pos[k], tol);
      EXPECT_NEAR(c_ab.frame[k], c_geom.frame[k], tol);
      EXPECT_NEAR(c_ab.pos[k], c_ba.pos[k], tol);
      EXPECT_NEAR(c_ab.frame[k], -c_ba.frame[k], tol);
    }
  }

  // 3. Degenerate (flat) tetrahedron falls back cleanly to mjc_ConvexElem with
  // correct normal orientation in both 1D:3D and 3D:1D flex orderings.
  std::string flat_tet = R"(
    <flexcomp name="ft" type="direct" dim="3" radius="0.003" mass="1"
              point="0 0 0  0.1 0 0  0 0.1 0  0.03 0.03 0" element="0 1 2 3">
      <contact selfcollide="none" margin="0.004"/>
    </flexcomp>)";
  std::string rod = R"(
    <flexcomp name="rod" type="direct" dim="1" radius="0.008" mass="0.1"
              point="0.01 0.02 -0.008  0.05 0.02 -0.008" element="0 1">
      <edge equality="true"/>
      <contact selfcollide="none" margin="0.004"/>
    </flexcomp>)";
  mjContact cf_ab, cf_ba;
  ASSERT_EQ(run_one(wrap(rod + flat_tet), &cf_ab), 1);
  ASSERT_EQ(run_one(wrap(flat_tet + rod), &cf_ba), 1);
  EXPECT_NEAR(cf_ab.dist, -0.003, MjTol(1e-5, 1e-4));
  EXPECT_NEAR(cf_ba.dist, -0.003, MjTol(1e-5, 1e-4));
  EXPECT_GT(cf_ab.frame[2], 0.99);
  EXPECT_LT(cf_ba.frame[2], -0.99);
}

TEST_F(MjCollisionTest, Flex1DBoxRodCCDUsesOrientedBox) {
  static constexpr char kRod[] = R"(
      <flexcomp name="rod" type="grid" count="3 1 1" spacing="0.1 0.1 0.1"
                radius="0.003" dim="1" mass="100">
        <contact selfcollide="none"/>
        <elasticity young="1e7" shear="4e6" section="box"
                    sectionsize="0.02 0.003"/>
      </flexcomp>)";
  char error[1024];

  // 1. Cylinder, ellipsoid, and mesh hit the wide face (y = 0.015, outside the
  // minor-radius 0.003 capsule) in both native CCD and libccd, with and
  // without positive margin, and stop under mj_step.
  const struct {
    const char* name;
    const char* geom;
    bool is_mesh;
  } geoms[] = {
      {"cylinder",
       R"(<geom type="cylinder" size="0.004 0.02" euler="0 90 0" mass="0.1"/>)",
       false},
      {"ellipsoid",
       R"(<geom type="ellipsoid" size="0.02 0.004 0.004" mass="0.1"/>)", false},
      {"mesh", R"(<geom type="mesh" mesh="bar" mass="0.1"/>)", true},
  };
  for (const auto& g : geoms) {
    SCOPED_TRACE(g.name);
    std::string xml = std::string(R"(
    <mujoco>
      <option timestep="0.001" gravity="0 0 0"/>
      <asset>
        <mesh name="bar"
              vertex="-0.02 -0.004 -0.004  0.02 -0.004 -0.004
                      -0.02  0.004 -0.004  0.02  0.004 -0.004
                      -0.02 -0.004  0.004  0.02 -0.004  0.004
                      -0.02  0.004  0.004  0.02  0.004  0.004"/>
      </asset>
      <worldbody>
        <body name="obj" pos="-0.05 0.015 0.006">
          <freejoint/>
          )") + g.geom +
                      R"(
        </body>)" + kRod +
                      R"(
      </worldbody>
    </mujoco>)";
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    for (bool libccd : {false, true}) {
      SCOPED_TRACE(libccd ? "libccd" : "nativeccd");
      if (libccd) {
        m->opt.disableflags |= mjDSBL_NATIVECCD;
      } else {
        m->opt.disableflags &= ~mjDSBL_NATIVECCD;
      }
      m->geom_margin[0] = 0;
      mj_resetData(m.get(), d.get());
      bool exact_m0 = true;
#ifdef mjUSESINGLE
      // In single precision, libccd MPR stalls on the exact x = -0.05 symmetry
      // plane (identical on a rigid box geom); offset cylinder/ellipsoid in x
      // and check only detection and sign for the zero-margin mesh case.
      if (libccd) {
        if (!g.is_mesh) {
          d->qpos[0] = static_cast<mjtNum>(-0.04);
        } else {
          exact_m0 = false;
        }
      }
#endif
      mj_fwdPosition(m.get(), d.get());
      ASSERT_EQ(d->ncon, 1);
      EXPECT_LT(d->contact[0].dist, 0);
      if (exact_m0) {
        EXPECT_NEAR(d->contact[0].dist, -0.001, MjTol(2e-6, 2e-6));
        EXPECT_LT(d->contact[0].frame[2], -0.99);
      }

      // Separated by 0.002 within margin 0.005: margin/2 must be applied once.
      m->geom_margin[0] = static_cast<mjtNum>(0.005);
      d->qpos[2] = static_cast<mjtNum>(0.009);
      mj_fwdPosition(m.get(), d.get());
      ASSERT_EQ(d->ncon, 1);
      EXPECT_GT(d->contact[0].dist, 0);
      EXPECT_NEAR(d->contact[0].dist, 0.002, MjTol(1e-6, 2e-6));
      EXPECT_LT(d->contact[0].frame[2], -0.99);
    }

    // Dynamic drop onto the wide face must not tunnel through (free-fall ends
    // at z = -0.01; 1-point CCD on the flat mesh bar dips to ~0.0037, matching
    // rigid 1-point mesh-mesh).
    m->opt.disableflags &= ~mjDSBL_NATIVECCD;
    m->geom_margin[0] = 0;
    mj_resetData(m.get(), d.get());
    d->qpos[2] = static_cast<mjtNum>(0.01);
    d->qvel[2] = static_cast<mjtNum>(-0.2);
    int total_con = 0;
    for (int s = 0; s < 100; ++s) {
      mj_step(m.get(), d.get());
      total_con += d->ncon;
    }
    EXPECT_GT(total_con, 0);
    EXPECT_GT(d->qpos[2], g.is_mesh ? 0.002 : 0.005);
  }

  // 2. Twisting the rod by pi/2 rotates the wide axis from y to z; an
  // ellipsoid centered on the untwisted seam at x = 0 deduplicates to 1.
  {
    std::string xml = std::string(R"(
    <mujoco>
      <worldbody>
        <body name="ell" pos="0 0.015 0.006">
          <freejoint/>
          <geom type="ellipsoid" size="0.004 0.004 0.004" mass="0.1"/>
        </body>)") + kRod +
                      R"(
      </worldbody>
    </mujoco>)";
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1);
    EXPECT_NEAR(d->contact[0].dist, -0.001, MjTol(1e-6, 1e-6));

    int ntwist = 0;
    for (int j = 0; j < m->njnt; ++j) {
      if (m->jnt_type[j] == mjJNT_HINGE) {
        d->qpos[m->jnt_qposadr[j]] = static_cast<mjtNum>(mjPI / 2);
        ntwist++;
      }
    }
    ASSERT_EQ(ntwist, 2);
    d->qpos[0] = static_cast<mjtNum>(-0.05);
    d->qpos[1] = static_cast<mjtNum>(0.015);
    d->qpos[2] = static_cast<mjtNum>(0.006);
    mj_fwdPosition(m.get(), d.get());
    EXPECT_EQ(d->ncon, 0);

    d->qpos[1] = 0;
    d->qpos[2] = static_cast<mjtNum>(0.023);
    mj_fwdPosition(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1);
    EXPECT_NEAR(d->contact[0].dist, -0.001, MjTol(5e-10, 2e-8));
    EXPECT_LT(d->contact[0].frame[2], -0.99);
  }

  // 3. Heightfield touching only the wide edge (y in [0.015, 0.035], disjoint
  // from centerline +- 0.003): subgrid query and CCD must both detect it.
  {
    std::string xml = std::string(R"(
    <mujoco>
      <asset>
        <hfield name="hf" nrow="2" ncol="2" size="0.2 0.01 0.01 0.02"
                elevation="0 0 0 0"/>
      </asset>
      <worldbody>
        <geom name="hf" type="hfield" hfield="hf" pos="0 0.025 -0.002"/>)") +
                      kRod + R"(
      </worldbody>
    </mujoco>)";
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    int rmin, rmax, cmin, cmax;
    mjtNum zmin;
    EXPECT_EQ(mjc_hfieldSubgridElem(m.get(), d.get(), 0, 0, 0, 0, &rmin, &rmax,
                                    &cmin, &cmax, &zmin),
              1);
    ASSERT_GE(d->ncon, 1);
    mjtNum dmin = d->contact[0].dist;
    for (int i = 0; i < d->ncon; ++i) {
      dmin = mju_min(dmin, d->contact[i].dist);
      EXPECT_GT(d->contact[i].frame[2], 0.99);
    }
    EXPECT_MJTNUM_EQ(dmin, -0.001);
  }

  // 4. Degenerate flat tetrahedron over the wide edge (y in [0.012, 0.030]) in
  // both 1D:3D and 3D:1D flex orderings.
  {
    const std::string flat_tet = R"(
      <flexcomp name="ft" type="direct" dim="3" radius="0.003" mass="1"
                point="-0.08 0.012 0.005  -0.02 0.012 0.005
                       -0.05 0.030 0.005  -0.05 0.018 0.005"
                element="0 1 2 3">
        <pin id="0 1 2 3"/>
        <contact selfcollide="none"/>
      </flexcomp>)";
    for (bool rod_first : {true, false}) {
      SCOPED_TRACE(rod_first ? "1D:3D" : "3D:1D");
      std::string xml = "<mujoco><worldbody>" +
                        (rod_first ? std::string(kRod) + flat_tet
                                   : flat_tet + std::string(kRod)) +
                        "</worldbody></mujoco>";
      MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
      ASSERT_THAT(m.get(), NotNull()) << error;
      MjDataPtr d = MakeData(m);
      mj_fwdPosition(m.get(), d.get());
      ASSERT_EQ(d->ncon, 1);
      EXPECT_MJTNUM_EQ(d->contact[0].dist, -0.001);
      if (rod_first) {
        EXPECT_GT(d->contact[0].frame[2], 0.99);
      } else {
        EXPECT_LT(d->contact[0].frame[2], -0.99);
      }
    }
  }
}

TEST_F(MjCollisionTest, HFieldSubgridAndPrismHelpers) {
  // Verify prism id encode/decode round-trip.
  int r = -1, c = -1, tri = -1;
  int id = mjc_hfieldPrismId(/*r=*/2, /*c=*/3, /*tri=*/1, /*nc=*/4);
  mjc_hfieldPrismCoords(id, /*nc=*/4, &r, &c, &tri);
  EXPECT_EQ(r, 2);
  EXPECT_EQ(c, 3);
  EXPECT_EQ(tri, 1);

  // 5x5 hfield covering [-1, 1] x [-1, 1] (4x4 cells, grid lines at -1, -0.5,
  // 0, 0.5, 1).
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="5" ncol="5" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <body name="far" pos="0 0 2.0">
        <freejoint/>
        <geom name="far_sphere" type="sphere" size="0.1"/>
      </body>
      <body name="mid" pos="0.25 0.25 0.05">
        <freejoint/>
        <geom name="mid_box" type="box" size="0.1 0.1 0.1"/>
      </body>
      <flexcomp name="gridline_flex" type="direct" dim="1" radius="0"
                point="0 0 0  0 0 0.05" element="0 1">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="border_flex" type="direct" dim="1" radius="0"
                pos="-1 -1 0" point="0 0 0  0 0 0.05" element="0 1">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int g_hf = mj_name2id(m.get(), mjOBJ_GEOM, "hf");
  int g_far = mj_name2id(m.get(), mjOBJ_GEOM, "far_sphere");
  int g_mid = mj_name2id(m.get(), mjOBJ_GEOM, "mid_box");

  int rmin = 0, rmax = 0, cmin = 0, cmax = 0;
  mjtNum zmin = 0;

  // Disjoint geom returns 0.
  EXPECT_EQ(mjc_hfieldSubgridGeom(m.get(), d.get(), g_hf, g_far, 0, &rmin,
                                  &rmax, &cmin, &cmax, &zmin),
            0);

  // Box centered at (0.25, 0.25) with half-size 0.1 lies strictly inside cell
  // (2, 2).
  EXPECT_EQ(mjc_hfieldSubgridGeom(m.get(), d.get(), g_hf, g_mid, 0, &rmin,
                                  &rmax, &cmin, &cmax, &zmin),
            1);
  EXPECT_EQ(rmin, 2);
  EXPECT_EQ(rmax, 3);
  EXPECT_EQ(cmin, 2);
  EXPECT_EQ(cmax, 3);

  // Zero-radius vertical flex segment on interior grid line (0, 0) expands
  // symmetrically to [1, 3).
  int f_grid = mj_name2id(m.get(), mjOBJ_FLEX, "gridline_flex");
  EXPECT_EQ(mjc_hfieldSubgridElem(m.get(), d.get(), g_hf, f_grid, 0, 0, &rmin,
                                  &rmax, &cmin, &cmax, &zmin),
            1);
  EXPECT_EQ(rmin, 1);
  EXPECT_EQ(rmax, 3);
  EXPECT_EQ(cmin, 1);
  EXPECT_EQ(cmax, 3);

  // Zero-radius vertical flex segment on outer border (-1, -1) expands to [0,
  // 1).
  int f_border = mj_name2id(m.get(), mjOBJ_FLEX, "border_flex");
  EXPECT_EQ(mjc_hfieldSubgridElem(m.get(), d.get(), g_hf, f_border, 0, 0, &rmin,
                                  &rmax, &cmin, &cmax, &zmin),
            1);
  EXPECT_EQ(rmin, 0);
  EXPECT_EQ(rmax, 1);
  EXPECT_EQ(cmin, 0);
  EXPECT_EQ(cmax, 1);

  // Overlapping sphere at an asymmetric pose crossing cell lines with non-zero
  // margin matches an axis-aligned box of the same half-size, pose, and margin.
  const mjtNum pos[3] = {mjtNum(-0.42), mjtNum(0.37), mjtNum(0.08)};
  const mjtNum margin = mjtNum(0.09);
  int q_sph = m->jnt_qposadr[m->body_jntadr[m->geom_bodyid[g_far]]];
  int q_box = m->jnt_qposadr[m->body_jntadr[m->geom_bodyid[g_mid]]];
  mju_copy3(d->qpos + q_sph, pos);
  mju_copy3(d->qpos + q_box, pos);
  mj_kinematics(m.get(), d.get());
  int rmin_b = 0, rmax_b = 0, cmin_b = 0, cmax_b = 0;
  mjtNum zmin_b = 0;
  EXPECT_EQ(mjc_hfieldSubgridGeom(m.get(), d.get(), g_hf, g_far, margin, &rmin,
                                  &rmax, &cmin, &cmax, &zmin),
            1);
  EXPECT_EQ(mjc_hfieldSubgridGeom(m.get(), d.get(), g_hf, g_mid, margin,
                                  &rmin_b, &rmax_b, &cmin_b, &cmax_b, &zmin_b),
            1);
  EXPECT_EQ(rmin, rmin_b);
  EXPECT_EQ(rmax, rmax_b);
  EXPECT_EQ(cmin, cmin_b);
  EXPECT_EQ(cmax, cmax_b);
  EXPECT_EQ(rmin, 2);
  EXPECT_EQ(rmax, 4);
  EXPECT_EQ(cmin, 0);
  EXPECT_EQ(cmax, 2);
  EXPECT_EQ(zmin, zmin_b);
  EXPECT_EQ(zmin, (pos[2] - m->geom_size[3 * g_far]) - margin);
}

TEST_F(MjCollisionTest, HFieldThreadedParity) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="9" ncol="9" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <body name="b1" pos="0 0 0.08">
        <freejoint/>
        <geom type="box" size="0.3 0.3 0.1"/>
      </body>
      <body name="b2" pos="0.5 0.2 0.08">
        <freejoint/>
        <geom type="sphere" size="0.1"/>
      </body>
      <body name="b3" pos="-0.4 -0.3 0.08">
        <freejoint/>
        <geom type="capsule" size="0.08 0.15"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  MjDataPtr d_serial = MakeData(m);
  mj_forward(m.get(), d_serial.get());
  ASSERT_GT(d_serial->ncon, 0);

  MjDataPtr d_threaded = MakeData(m);
  mju_threadpool(d_threaded.get(), 4);
  mj_forward(m.get(), d_threaded.get());

  EXPECT_EQ(d_threaded->ncon, d_serial->ncon);
  EXPECT_MJTNUM_EQ(d_threaded->contact[0].dist, d_serial->contact[0].dist);
  EXPECT_MJTNUM_EQ(d_threaded->contact[0].pos[2], d_serial->contact[0].pos[2]);
  int last = d_serial->ncon - 1;
  EXPECT_MJTNUM_EQ(d_threaded->contact[last].dist,
                   d_serial->contact[last].dist);
  EXPECT_MJTNUM_EQ(d_threaded->contact[last].pos[2],
                   d_serial->contact[last].pos[2]);
}

TEST_F(MjCollisionTest, HFieldMaxConPairReductionAndArenaFallback) {
  // Large flat box overlapping 14x14x2 = 392 prisms (> mjMAXCONPAIR).
  static constexpr char kXmlNormal[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="15" ncol="15" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <body name="big_box" pos="0 0 0.09">
        <freejoint/>
        <geom type="box" size="0.9 0.9 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXmlNormal, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->ncon, mjMAXCONPAIR);

  // Tight arena budget forces canAllocPairs() to fall back to unexpanded
  // mjc_ConvexHField without triggering a stack overflow in mj_narrowphase.
  static constexpr char kXmlTight[] = R"(
  <mujoco>
    <size memory="30K"/>
    <asset>
      <hfield name="hf" nrow="15" ncol="15" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <body name="big_box" pos="0 0 0.09">
        <freejoint/>
        <geom type="box" size="0.9 0.9 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m_tight = LoadModelFromString(kXmlTight, error, sizeof(error));
  ASSERT_THAT(m_tight.get(), NotNull()) << error;
  MjDataPtr d_tight = MakeData(m_tight);
  mj_kinematics(m_tight.get(), d_tight.get());
  mj_collision(m_tight.get(), d_tight.get());
  EXPECT_GT(d_tight->ncon, 0);
  EXPECT_LE(d_tight->ncon, mjMAXCONPAIR);
}

TEST_F(MjCollisionTest, HFieldFlexCollisionAndPinnedSkip) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="5" ncol="5" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <flexcomp name="free_tri" type="direct" dim="2" radius="0.02"
                point="-0.2 -0.2 0.01  0.2 -0.2 0.01  0 0.2 0.01"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  EXPECT_GT(d->ncon, 0);

  // Pinning a vertex to body 0 (same body as the heightfield) skips the element
  // in pushGeomElem.
  static constexpr char kXmlPinned[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="5" ncol="5" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <flexcomp name="pinned_tri" type="direct" dim="2" radius="0.02"
                point="-0.2 -0.2 0.01  0.2 -0.2 0.01  0 0.2 0.01"
                element="0 1 2">
        <pin id="0"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m_pin = LoadModelFromString(kXmlPinned, error, sizeof(error));
  ASSERT_THAT(m_pin.get(), NotNull()) << error;
  MjDataPtr d_pin = MakeData(m_pin);
  mj_forward(m_pin.get(), d_pin.get());
  EXPECT_EQ(d_pin->ncon, 0);
}

// return number of contact pairs whose positions coincide within pos_tol and
// whose frame normals differ by less than normal_tol
int NumDuplicateContacts(const mjData* d, mjtNum pos_tol, mjtNum normal_tol) {
  int ndup = 0;
  for (int i = 0; i < d->ncon; ++i) {
    for (int j = i + 1; j < d->ncon; ++j) {
      if (mju_dist3(d->contact[i].pos, d->contact[j].pos) <= pos_tol &&
          mju_dist3(d->contact[i].frame, d->contact[j].frame) < normal_tol) {
        ndup++;
      }
    }
  }
  return ndup;
}

TEST_F(MjCollisionTest, HFieldSharedVertexNoDuplicates) {
  // flat 2x2-cell hfield: box covers the shared center vertex, edges and
  // diagonals
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="0.5 0.5 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body pos="0.01 0.02 0.049">
        <freejoint/>
        <geom type="box" size="0.3 0.3 0.05"/>
      </body>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ncon, 0);
  EXPECT_EQ(NumDuplicateContacts(d.get(), 3e-4, 2.0), 0);

  // serial fallback mjc_ConvexHField deduplicates the same shared features
  int g_hf = mj_name2id(m.get(), mjOBJ_GEOM, "terrain");
  mjPreContact pre[mjMAXCONPAIR];
  int nserial = mjCOLLISIONFUNC[mjGEOM_HFIELD][mjGEOM_BOX](m.get(), d.get(),
                                                           pre, g_hf, 1, 0);
  EXPECT_EQ(nserial, d->ncon);
}

TEST_F(MjCollisionTest, HFieldTiltedNoDuplicates) {
  // rotated, offset hfield produces rounding-level twins across shared edges
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <asset>
      <hfield name="hf" nrow="4" ncol="4" size="0.5 0.5 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom type="hfield" hfield="hf" pos="0.3 -0.7 0.2" euler="6 12 18"/>
      <body pos="0.3 -0.7 0.249" euler="6 12 18">
        <freejoint/>
        <geom type="box" size="0.2 0.15 0.05"/>
      </body>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ncon, 0);
  EXPECT_EQ(NumDuplicateContacts(d.get(), 2e-4, 1e-1), 0);
}

TEST_F(MjCollisionTest, HFieldRidgeKeepsDistinctNormals) {
  // ridge along the cell diagonal: sphere touches both prisms at the ridge with
  // distinct normals
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="0.5 0.5 0.5 0.1" elevation="1 0 0 1"/>
    </asset>
    <worldbody>
      <geom type="hfield" hfield="hf"/>
      <body pos="0 0 0.04">
        <freejoint/>
        <geom type="sphere" size="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);
  EXPECT_LT(mju_dot3(d->contact[0].frame, d->contact[1].frame), 0.9);
}

TEST_F(MjCollisionTest, HFieldSinglePrismKeepsAllContacts) {
  // box resting on tri 1 only, next to the diagonal: all 4 face contacts
  // survive deduplication
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <asset>
      <hfield name="hf" nrow="2" ncol="2" size="0.5 0.5 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom type="hfield" hfield="hf"/>
      <body pos="0.2 -0.2 0.049">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.05"/>
      </body>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->ncon, 4);
}

TEST_F(MjCollisionTest, PlaneCapsuleNearParallelFrame) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <default>
      <geom margin="1"/>
    </default>
    <worldbody>
      <geom type="plane" size="1 1 .1" zaxis=".4 .3 .866"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom type="capsule" size=".08 .2" zaxis=".401 .3 .866" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);

  const mjtNum ortho_tol = MjTol(1e-12, 1e-6);
  const mjtNum normal[3] = {d->geom_xmat[2], d->geom_xmat[5], d->geom_xmat[8]};
  for (int c = 0; c < d->ncon; ++c) {
    const mjtNum* f = d->contact[c].frame;
    for (int i = 0; i < 3; ++i) {
      EXPECT_NEAR(f[i], normal[i], ortho_tol);
      for (int j = 0; j < 3; ++j) {
        EXPECT_NEAR(mju_dot3(f + 3 * i, f + 3 * j), (i == j) ? 1 : 0,
                    ortho_tol);
      }
    }
  }
}

TEST_F(MjCollisionTest, PlaneCylinderAlignedOnTiltedPlane) {
  const char* kEulers[] = {"17 23 9", "11 78 4", "3 0 0"};
  const mjtNum tol = MjTol(1e-13, 1e-5);

  for (const char* euler : kEulers) {
    std::string xml = std::string(R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <default>
      <geom condim="1"/>
    </default>
    <worldbody>
      <geom type="plane" size="2 2 .1" euler=")") +
                      euler + R"("/>
      <body>
        <freejoint/>
        <geom type="cylinder" size=".05 .1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);

    // Align the cylinder with the tilted plane normal so the bottom cap
    // penetrates by 0.05.
    mj_kinematics(m.get(), d.get());
    const mjtNum normal[3] = {d->geom_xmat[2], d->geom_xmat[5],
                              d->geom_xmat[8]};
    for (int i = 0; i < 3; ++i) {
      d->qpos[i] = static_cast<mjtNum>(0.05) * normal[i];
    }
    for (int i = 0; i < 4; ++i) {
      d->qpos[3 + i] = m->geom_quat[i];
    }
    mj_forward(m.get(), d.get());

    ASSERT_EQ(d->ncon, 3);
    const mjtNum* cmat = d->geom_xmat + 9;
    const mjtNum cpos[3] = {d->geom_xpos[3], d->geom_xpos[4], d->geom_xpos[5]};
    const mjtNum radius = m->geom_size[3];
    const mjtNum half_height = m->geom_size[4];
    mjtNum expected_pos0[3];
    for (int i = 0; i < 3; ++i) {
      expected_pos0[i] = cpos[i] + cmat[3 * i] * radius -
                         cmat[3 * i + 2] * half_height +
                         normal[i] * static_cast<mjtNum>(0.025);
    }
    for (int c = 0; c < d->ncon; ++c) {
      EXPECT_NEAR(d->contact[c].dist, static_cast<mjtNum>(-0.05), tol);
    }
    for (int i = 0; i < 3; ++i) {
      EXPECT_NEAR(d->contact[0].pos[i], expected_pos0[i], tol);
    }
  }
}

// Verify that contacts in d->contact are ordered monotonically by canonical
// (min_body, max_body) signature.
void ExpectCanonicalBodyPairOrder(const mjModel* m, const mjData* d) {
  uint32_t prev_sig = 0;
  for (int i = 0; i < d->ncon; ++i) {
    int b1 = m->geom_bodyid[d->contact[i].geom[0]];
    int b2 = m->geom_bodyid[d->contact[i].geom[1]];
    uint32_t sig = (static_cast<uint32_t>(std::min(b1, b2)) << 16) |
                   static_cast<uint32_t>(std::max(b1, b2));
    EXPECT_GE(sig, prev_sig);
    prev_sig = sig;
  }
}

TEST_F(MjCollisionTest, BroadphaseRadixSortMatchesBruteForce) {
  // 120 spheres along a tilted 45-degree diagonal (triggers sapRadixSort
  // n >= 96 and bfRadixSort 2-pass counting sort), spanning negative, zero,
  // and positive coordinates plus a world plane.
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="20 20 0.1"/>
  )";
  for (int i = 0; i < 120; ++i) {
    double t = (i - 60) * 0.045;
    double x = t;
    double y = t + 0.03 * std::sin(1.7 * i);
    double z = 0.05 + 0.02 * std::cos(1.1 * i);
    xml += "      <body pos=\"" + std::to_string(x) + " " + std::to_string(y) +
           " " + std::to_string(z) + "\">\n";
    xml += "        <freejoint/>\n";
    xml += "        <geom name=\"s" + std::to_string(i) +
           "\" type=\"sphere\" size=\"0.055\"/>\n";
    xml += "      </body>\n";
  }
  xml += "    </worldbody>\n  </mujoco>\n";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_kinematics(m.get(), d.get());
  mj_comPos(m.get(), d.get());
  mj_collision(m.get(), d.get());

  // Exact brute-force sphere-sphere and sphere-plane contacts
  std::vector<GeomPair> expected;
  for (int g1 = 1; g1 < m->ngeom; ++g1) {
    if (d->geom_xpos[3 * g1 + 2] < m->geom_size[3 * g1]) {
      expected.emplace_back("floor", mj_id2name(m.get(), mjOBJ_GEOM, g1));
    }
    for (int g2 = g1 + 1; g2 < m->ngeom; ++g2) {
      mjtNum dx = d->geom_xpos[3 * g1 + 0] - d->geom_xpos[3 * g2 + 0];
      mjtNum dy = d->geom_xpos[3 * g1 + 1] - d->geom_xpos[3 * g2 + 1];
      mjtNum dz = d->geom_xpos[3 * g1 + 2] - d->geom_xpos[3 * g2 + 2];
      mjtNum rsum = m->geom_size[3 * g1] + m->geom_size[3 * g2];
      if (dx * dx + dy * dy + dz * dz < rsum * rsum) {
        std::string n1 = mj_id2name(m.get(), mjOBJ_GEOM, g1);
        std::string n2 = mj_id2name(m.get(), mjOBJ_GEOM, g2);
        expected.emplace_back(std::min(n1, n2), std::max(n1, n2));
      }
    }
  }
  std::sort(expected.begin(), expected.end());

  EXPECT_GT(expected.size(), 150u);
  EXPECT_EQ(colliding_pairs(m.get(), d.get()), expected);
  ExpectCanonicalBodyPairOrder(m.get(), d.get());
}

TEST_F(MjCollisionTest, BroadphaseSapRadixEdgeCases) {
  // 1) All-equal x_min keys (last_pass < 0 in sapRadixSort): 100 coincident
  // equal-radius spheres at the origin.
  {
    std::string xml = "<mujoco><worldbody>\n";
    for (int i = 0; i < 100; ++i) {
      xml +=
          "  <body pos=\"0 0 0\"><freejoint/>"
          "<geom type=\"sphere\" size=\"0.05\"/></body>\n";
    }
    xml += "</worldbody></mujoco>\n";

    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    mj_collision(m.get(), d.get());

    EXPECT_EQ(d->ncon, 100 * 99 / 2);
    ExpectCanonicalBodyPairOrder(m.get(), d.get());
  }

  // 2) Explicit -0.0f / +0.0f x_min endpoints reaching floatToRadixKey in
  // sapRadixSort (9x9 flex -> 128 elements >= 96, elongated in X so axis = 0).
  {
    auto make_xml = [](const char* mode) {
      return std::string(R"(
      <mujoco>
        <worldbody>
          <flexcomp name="cloth" type="grid" dim="2" count="9 9 1"
            spacing="0.08 0.04 0.04" pos="0 0 0.5" radius="0.008" mass="1">
            <edge equality="true"/>
            <contact selfcollide=")") +
             mode + R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>)";
    };

    char error[1024];
    std::string xml_sap = make_xml("sap");
    std::string xml_narrow = make_xml("narrow");
    MjModelPtr m_sap =
        LoadModelFromString(xml_sap.c_str(), error, sizeof(error));
    ASSERT_THAT(m_sap.get(), NotNull()) << error;
    MjModelPtr m_narrow =
        LoadModelFromString(xml_narrow.c_str(), error, sizeof(error));
    ASSERT_THAT(m_narrow.get(), NotNull()) << error;
    MjDataPtr d_sap = MakeData(m_sap);
    MjDataPtr d_narrow = MakeData(m_narrow);

    // Fold cloth so self-collisions occur, then place two elements at exact
    // -0.0 and +0.0 x_min endpoints (center = +-0.0, radius = 0.0 along X).
    int nvert = m_sap->flex_vertnum[0];
    for (int v = 0; v < nvert; ++v) {
      int b = m_sap->flex_vertbodyid[v];
      int qadr = m_sap->jnt_qposadr[m_sap->body_jntadr[b]];
      double x = m_sap->body_pos[3 * b + 0];
      if (x > 0.04) {
        d_sap->qpos[qadr + 0] = -2.0 * x + 0.01;
        d_sap->qpos[qadr + 2] = 0.005;
      }
      d_narrow->qpos[qadr + 0] = d_sap->qpos[qadr + 0];
      d_narrow->qpos[qadr + 1] = d_sap->qpos[qadr + 1];
      d_narrow->qpos[qadr + 2] = d_sap->qpos[qadr + 2];
    }

    for (auto [m, d] : std::vector<std::pair<mjModel*, mjData*>>{
             {m_sap.get(), d_sap.get()}, {m_narrow.get(), d_narrow.get()}}) {
      mj_kinematics(m, d);
      mj_comPos(m, d);
      mj_flex(m, d);
      const mjtNum* bvh =
          d->bvh_aabb_dyn + 6 * (m->flex_bvhadr[0] - m->nbvhstatic);
      int axis =
          (bvh[3] > bvh[4] && bvh[3] > bvh[5]) ? 0 : (bvh[4] > bvh[5] ? 1 : 2);
      // Higher element id gets -0.0, lower gets +0.0 along the SAP axis so
      // canonicalization keeps their relative order consistent with SAPcmp.
      d->flexelem_aabb[6 * 10 + axis] = 0.0;
      d->flexelem_aabb[6 * 10 + 3 + axis] = 0.0;
      d->flexelem_aabb[6 * 20 + axis] = -0.0;
      d->flexelem_aabb[6 * 20 + 3 + axis] = 0.0;
      ASSERT_TRUE(std::signbit(
          static_cast<float>(d->flexelem_aabb[6 * 20 + axis] -
                             d->flexelem_aabb[6 * 20 + 3 + axis])));
      mj_collision(m, d);
    }

    EXPECT_GT(d_sap->ncon, 10);
    EXPECT_EQ(d_sap->ncon, d_narrow->ncon);
  }
}

TEST_F(MjCollisionTest, BroadphaseSparseHighIdRadix) {
  // 1) 4-pass unsorted case: 320 bodies (bound = 321 > 256, n >= 128,
  // n < bound/2) with colliding non-floor box pairs across low and high body
  // IDs placed so SAP emits them after (0, 272) in reverse body-ID order.
  {
    std::string xml = R"(
    <mujoco>
      <worldbody>
        <geom name="floor" type="plane" size="200 200 0.1"/>
    )";
    for (int i = 0; i < 320; ++i) {
      double x = i * 0.5;
      double z = 0.05;
      // Place colliding non-floor pairs in reverse ID order along X:
      // (271, 272) at x=100, (260, 261) at x=110, (2, 3) at x=120.
      if (i == 270) {
        x = 100.0;
        z = 1.0;
      } else if (i == 271) {
        x = 100.05;
        z = 1.0;
      } else if (i == 259) {
        x = 110.0;
        z = 1.0;
      } else if (i == 260) {
        x = 110.05;
        z = 1.0;
      } else if (i == 1) {
        x = 120.0;
        z = 0.05;
      } else if (i == 2) {
        x = 120.05;
        z = 0.05;
      }
      xml += "      <body pos=\"" + std::to_string(x) + " 0 " +
             std::to_string(z) + "\">\n";
      xml += "        <freejoint/>\n";
      if (i < 138 || i == 259 || i == 260 || i == 270 || i == 271) {
        xml += "        <geom name=\"c" + std::to_string(i) +
               "\" type=\"box\" size=\"0.06 0.06 0.06\"/>\n";
      } else {
        xml +=
            "        <geom type=\"sphere\" size=\"0.05\" contype=\"0\""
            " conaffinity=\"0\"/>\n";
      }
      xml += "      </body>\n";
    }
    xml += "    </worldbody>\n  </mujoco>\n";

    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    mj_collision(m.get(), d.get());

    ExpectCanonicalBodyPairOrder(m.get(), d.get());
    int floor_contacts = 0;
    int low_pair = 0, mid_pair = 0, high_pair = 0;
    for (int i = 0; i < d->ncon; ++i) {
      int b1 = m->geom_bodyid[d->contact[i].geom[0]];
      int b2 = m->geom_bodyid[d->contact[i].geom[1]];
      int lo = std::min(b1, b2);
      int hi = std::max(b1, b2);
      if (lo == 0) {
        floor_contacts++;
      } else if (lo == 2 && hi == 3) {
        low_pair++;
      } else if (lo == 260 && hi == 261) {
        mid_pair++;
      } else if (lo == 271 && hi == 272) {
        high_pair++;
      }
    }
    EXPECT_EQ(floor_contacts, 138 * 4);
    EXPECT_GT(low_pair, 0);
    EXPECT_GT(mid_pair, 0);
    EXPECT_GT(high_pair, 0);
  }

  // 2) 3-pass (odd) case exercising the src != pair memcpy copy-back:
  // all pairs have hi < 256 (pass 3 skipped) while lo spans < 256 and >= 256.
  {
    std::string xml = R"(
    <mujoco>
      <worldbody>
        <geom name="floor" type="plane" size="200 200 0.1"/>
    )";
    for (int i = 0; i < 320; ++i) {
      double x = i * 0.5;
      double z = 0.05;
      // Non-floor pairs (200, 270) at x=100 and (2, 3) at x=120:
      // hi in {0, 2, 200} (< 256), lo includes 270 (>= 256).
      if (i == 199) {
        x = 100.0;
        z = 1.0;
      } else if (i == 269) {
        x = 100.05;
        z = 1.0;
      } else if (i == 1) {
        x = 120.0;
        z = 0.05;
      } else if (i == 2) {
        x = 120.05;
        z = 0.05;
      }
      xml += "      <body pos=\"" + std::to_string(x) + " 0 " +
             std::to_string(z) + "\">\n";
      xml += "        <freejoint/>\n";
      if (i < 138 || i == 199 || i == 269) {
        xml += "        <geom name=\"c" + std::to_string(i) +
               "\" type=\"box\" size=\"0.06 0.06 0.06\"/>\n";
      } else {
        xml +=
            "        <geom type=\"sphere\" size=\"0.05\" contype=\"0\""
            " conaffinity=\"0\"/>\n";
      }
      xml += "      </body>\n";
    }
    xml += "    </worldbody>\n  </mujoco>\n";

    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_kinematics(m.get(), d.get());
    mj_comPos(m.get(), d.get());
    mj_collision(m.get(), d.get());

    ExpectCanonicalBodyPairOrder(m.get(), d.get());
    int floor_contacts = 0;
    int low_pair = 0, cross_pair = 0;
    for (int i = 0; i < d->ncon; ++i) {
      int b1 = m->geom_bodyid[d->contact[i].geom[0]];
      int b2 = m->geom_bodyid[d->contact[i].geom[1]];
      int lo = std::min(b1, b2);
      int hi = std::max(b1, b2);
      if (lo == 0) {
        floor_contacts++;
      } else if (lo == 2 && hi == 3) {
        low_pair++;
      } else if (lo == 200 && hi == 270) {
        cross_pair++;
      }
    }
    EXPECT_EQ(floor_contacts, 138 * 4);
    EXPECT_GT(low_pair, 0);
    EXPECT_GT(cross_pair, 0);
  }
}

TEST_F(MjCollisionTest, FlexSAPOrderedLargeMatchesNarrow) {
  // 8x8 grid -> 128 triangles (>= 96), exercising sapRadixSort with ordered=1
  auto make_xml = [](const char* mode) {
    return std::string(R"(
    <mujoco>
      <worldbody>
        <flexcomp name="cloth" type="grid" dim="2" count="9 9 1"
          spacing="0.04 0.04 0.04" pos="0 0 0.5" radius="0.008" mass="1">
          <edge equality="true"/>
          <contact selfcollide=")") +
           mode + R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
  };

  char error[1024];
  std::string xml_sap = make_xml("sap");
  std::string xml_narrow = make_xml("narrow");
  MjModelPtr m_sap = LoadModelFromString(xml_sap.c_str(), error, sizeof(error));
  ASSERT_THAT(m_sap.get(), NotNull()) << error;
  MjModelPtr m_narrow =
      LoadModelFromString(xml_narrow.c_str(), error, sizeof(error));
  ASSERT_THAT(m_narrow.get(), NotNull()) << error;

  MjDataPtr d_sap = MakeData(m_sap);
  MjDataPtr d_narrow = MakeData(m_narrow);

  int nvert = m_sap->flex_vertnum[0];
  for (int v = 0; v < nvert; ++v) {
    int b = m_sap->flex_vertbodyid[v];
    int qadr = m_sap->jnt_qposadr[m_sap->body_jntadr[b]];
    double x = m_sap->body_pos[3 * b + 0];
    if (x > 0.02) {
      d_sap->qpos[qadr + 0] = -2.0 * x + 0.01;
      d_sap->qpos[qadr + 2] = 0.005;
    }
    d_narrow->qpos[qadr + 0] = d_sap->qpos[qadr + 0];
    d_narrow->qpos[qadr + 1] = d_sap->qpos[qadr + 1];
    d_narrow->qpos[qadr + 2] = d_sap->qpos[qadr + 2];
  }

  mj_forward(m_sap.get(), d_sap.get());
  mj_forward(m_narrow.get(), d_narrow.get());

  EXPECT_GT(d_sap->ncon, 20);
  ASSERT_EQ(d_sap->ncon, d_narrow->ncon);

  auto sorted_pairs = [](const mjData* d) {
    std::vector<std::pair<std::pair<int, int>, mjtNum>> out;
    out.reserve(d->ncon);
    for (int i = 0; i < d->ncon; ++i) {
      int e0 = std::min(d->contact[i].elem[0], d->contact[i].elem[1]);
      int e1 = std::max(d->contact[i].elem[0], d->contact[i].elem[1]);
      out.push_back({{e0, e1}, d->contact[i].dist});
    }
    std::sort(out.begin(), out.end());
    return out;
  };

  auto c_sap = sorted_pairs(d_sap.get());
  auto c_narrow = sorted_pairs(d_narrow.get());
  for (size_t i = 0; i < c_sap.size(); ++i) {
    EXPECT_EQ(c_sap[i].first, c_narrow[i].first);
    EXPECT_EQ(c_sap[i].second, c_narrow[i].second);
  }
}

TEST_F(MjCollisionTest, BroadphaseFlushZeroMarginBoxesIdentityFrame) {
  // Two zero-margin boxes placed mathematically flush at z = 0.002:
  //   floor_box top:    0.001 + 0.001 = 0.002
  //   top_box bottom:  (0.002 + 0.016) - 0.016 > 0.002 by 1-4 ULPs
  // Symmetric X-axis spacers force a strictly diagonal covariance with largest
  // variance along X, so even mju_eig3Tol returns the exact identity SAP frame
  // and Z is a secondary mjtNum axis in mj_SAP.
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 0">
        <freejoint/>
        <geom name="floor_box" type="box" pos="0 0 0.001"
              size="0.0864 0.0630 0.001"/>
      </body>
      <body pos="0 0 0.002">
        <freejoint/>
        <geom name="top_box" type="box" pos="0 0 0.016"
              size="0.010 0.010 0.016"/>
      </body>
      <body pos="-1 0 0.0095">
        <freejoint/>
        <geom type="sphere" size="0.01"/>
      </body>
      <body pos="1 0 0.0095">
        <freejoint/>
        <geom type="sphere" size="0.01"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  EXPECT_EQ(colliding_pairs(m.get(), d.get()),
            std::vector<GeomPair>(4, {"floor_box", "top_box"}));
  EXPECT_EQ(d->ncon, 4);
}

TEST_F(MjCollisionTest, BroadphaseAlignedAndTiltedFrameMatch) {
  // Axis-aligned identity fast path and tilted PCA power-iteration frame must
  // produce identical contacts for an asymmetric mesh, box, and flex.
  auto make_xml = [](bool tilted_frame) {
    std::string s = R"(
    <mujoco>
      <asset>
        <mesh name="asym"
          vertex="0.1 0 0  0.3 0 0  0.1 0.2 0  0.1 0 0.2"/>
      </asset>
      <worldbody>
        <body name="mesh_body" pos="0.0 0.0 0.05" euler="15 25 35">
          <freejoint/>
          <geom name="mesh_geom" type="mesh" mesh="asym"/>
        </body>
        <body name="box_body" pos="0.12 0.05 0.05">
          <freejoint/>
          <geom name="box_geom" type="box" size="0.06 0.06 0.06"/>
        </body>
        <flexcomp name="sheet6" type="grid" dim="2" count="3 2 1"
          spacing="0.05 0.05 0.05" pos="0.12 0.02 0.05"
          radius="0.02" mass="1">
          <edge equality="true"/>
          <contact selfcollide="none"/>
        </flexcomp>
    )";
    if (tilted_frame) {
      s += R"(
        <body pos="5 5 2">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
        <body pos="-5 -5 -2">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
      )";
    } else {
      s += R"(
        <body pos="5 0 0">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
        <body pos="-5 0 0">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
      )";
    }
    s += "      </worldbody>\n    </mujoco>\n";
    return s;
  };

  char error[1024];
  std::string xml_aligned = make_xml(false);
  std::string xml_tilted = make_xml(true);
  MjModelPtr ma =
      LoadModelFromString(xml_aligned.c_str(), error, sizeof(error));
  ASSERT_THAT(ma.get(), NotNull()) << error;
  MjModelPtr mt = LoadModelFromString(xml_tilted.c_str(), error, sizeof(error));
  ASSERT_THAT(mt.get(), NotNull()) << error;
  MjDataPtr da = MakeData(ma);
  MjDataPtr dt = MakeData(mt);
  mj_forward(ma.get(), da.get());
  mj_forward(mt.get(), dt.get());

  EXPECT_GT(da->ncon, 0);
  ASSERT_EQ(da->ncon, dt->ncon);
  int has_mesh_box = 0, has_flex = 0;
  for (int i = 0; i < da->ncon; ++i) {
    EXPECT_EQ(da->contact[i].geom[0], dt->contact[i].geom[0]);
    EXPECT_EQ(da->contact[i].geom[1], dt->contact[i].geom[1]);
    EXPECT_EQ(da->contact[i].flex[0], dt->contact[i].flex[0]);
    EXPECT_EQ(da->contact[i].flex[1], dt->contact[i].flex[1]);
    EXPECT_EQ(da->contact[i].elem[0], dt->contact[i].elem[0]);
    EXPECT_EQ(da->contact[i].elem[1], dt->contact[i].elem[1]);
    EXPECT_EQ(da->contact[i].dist, dt->contact[i].dist);
    if (da->contact[i].flex[1] >= 0) {
      has_flex = 1;
    } else if (da->contact[i].geom[0] >= 0 && da->contact[i].geom[1] >= 0) {
      has_mesh_box = 1;
    }
  }
  EXPECT_EQ(has_mesh_box, 1);
  EXPECT_EQ(has_flex, 1);
}

TEST_F(MjCollisionTest, FlexAAMMVertexCountsAlignedAndTiltedMatch) {
  // Exercise all flexAAMM vertex-count paths in both axis-aligned and tilted
  // SAP frames:
  // - tri3 (3 verts): < 4 init + tail, probed only at tail vertex 2
  // - quad4 (4 verts): exact multiple of 4 (no scalar tail)
  // - sheet10 (10 verts): 2 full 4-wide SIMD chunks (0..3, 4..7) + 2-vert tail
  //   (8..9), with separate probes overlapping ONLY chunk 1 (verts 4..7 at
  //   y=-0.50) and ONLY the scalar tail (vert 9 at x=+0.52).
  auto make_xml = [](bool tilted_frame) {
    std::string s = R"(
    <mujoco>
      <worldbody>
        <body name="probe_tri3_tail" pos="0.00 0.35 0.05">
          <freejoint/>
          <geom name="g_tri3_tail" type="sphere" size="0.02"/>
        </body>
        <body name="probe_quad4" pos="-0.40 0.00 0.05">
          <freejoint/>
          <geom name="g_quad4" type="sphere" size="0.02"/>
        </body>
        <body name="probe_sheet10_chunk1" pos="0.025 -0.50 0.05">
          <freejoint/>
          <geom name="g_sheet10_chunk1" type="sphere" size="0.02"/>
        </body>
        <body name="probe_sheet10_tail" pos="0.52 0.05 0.05">
          <freejoint/>
          <geom name="g_sheet10_tail" type="sphere" size="0.02"/>
        </body>
        <flexcomp name="tri3" type="direct" dim="2" radius="0.02" mass="1"
          point="0.00 0.00 0.05  0.05 0.00 0.05  0.00 0.35 0.05"
          element="0 1 2">
          <edge equality="true"/>
          <contact selfcollide="none"/>
        </flexcomp>
        <flexcomp name="quad4" type="grid" dim="2" count="2 2 1"
          spacing="0.05 0.05 0.05" pos="-0.40 0.00 0.05"
          radius="0.02" mass="1">
          <edge equality="true"/>
          <contact selfcollide="none"/>
        </flexcomp>
        <flexcomp name="sheet10" type="direct" dim="2" radius="0.02" mass="1"
          point="0.00  0.00 0.05  0.05  0.00 0.05
                 0.00  0.05 0.05  0.05  0.05 0.05
                 0.00 -0.45 0.05  0.05 -0.45 0.05
                 0.00 -0.50 0.05  0.05 -0.50 0.05
                 0.48  0.00 0.05  0.52  0.05 0.05"
          element="0 1 2  1 3 2  4 5 6  5 7 6  1 8 9">
          <edge equality="true"/>
          <contact selfcollide="none"/>
        </flexcomp>
    )";
    if (tilted_frame) {
      s += R"(
        <body pos="5 5 2">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
        <body pos="-5 -5 -2">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
      )";
    } else {
      s += R"(
        <body pos="5 0 0.05">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
        <body pos="-5 0 0.05">
          <freejoint/>
          <geom type="sphere" size="0.05"/>
        </body>
      )";
    }
    s += "      </worldbody>\n    </mujoco>\n";
    return s;
  };

  char error[1024];
  std::string xml_aligned = make_xml(false);
  std::string xml_tilted = make_xml(true);
  MjModelPtr ma =
      LoadModelFromString(xml_aligned.c_str(), error, sizeof(error));
  ASSERT_THAT(ma.get(), NotNull()) << error;
  MjModelPtr mt = LoadModelFromString(xml_tilted.c_str(), error, sizeof(error));
  ASSERT_THAT(mt.get(), NotNull()) << error;
  ASSERT_EQ(ma->nflex, 3);
  EXPECT_EQ(ma->flex_vertnum[0], 3);
  EXPECT_EQ(ma->flex_vertnum[1], 4);
  EXPECT_EQ(ma->flex_vertnum[2], 10);

  MjDataPtr da = MakeData(ma);
  MjDataPtr dt = MakeData(mt);
  mj_forward(ma.get(), da.get());
  mj_forward(mt.get(), dt.get());

  EXPECT_GT(da->ncon, 0);
  ASSERT_EQ(da->ncon, dt->ncon);

  int g_tri3_tail = mj_name2id(ma.get(), mjOBJ_GEOM, "g_tri3_tail");
  int g_quad4 = mj_name2id(ma.get(), mjOBJ_GEOM, "g_quad4");
  int g_chunk1 = mj_name2id(ma.get(), mjOBJ_GEOM, "g_sheet10_chunk1");
  int g_tail = mj_name2id(ma.get(), mjOBJ_GEOM, "g_sheet10_tail");
  int hit_tri3_tail = 0, hit_quad4 = 0, hit_chunk1 = 0, hit_tail = 0;

  for (int i = 0; i < da->ncon; ++i) {
    EXPECT_EQ(da->contact[i].geom[0], dt->contact[i].geom[0]);
    EXPECT_EQ(da->contact[i].geom[1], dt->contact[i].geom[1]);
    EXPECT_EQ(da->contact[i].flex[0], dt->contact[i].flex[0]);
    EXPECT_EQ(da->contact[i].flex[1], dt->contact[i].flex[1]);
    EXPECT_EQ(da->contact[i].elem[0], dt->contact[i].elem[0]);
    EXPECT_EQ(da->contact[i].elem[1], dt->contact[i].elem[1]);
    EXPECT_EQ(da->contact[i].dist, dt->contact[i].dist);
    int g = da->contact[i].geom[0] >= 0 ? da->contact[i].geom[0]
                                        : da->contact[i].geom[1];
    int f = da->contact[i].flex[0] >= 0 ? da->contact[i].flex[0]
                                        : da->contact[i].flex[1];
    if (g == g_tri3_tail && f == 0) hit_tri3_tail++;
    if (g == g_quad4 && f == 1) hit_quad4++;
    if (g == g_chunk1 && f == 2) hit_chunk1++;
    if (g == g_tail && f == 2) hit_tail++;
  }
  EXPECT_GT(hit_tri3_tail, 0);
  EXPECT_GT(hit_quad4, 0);
  EXPECT_GT(hit_chunk1, 0);
  EXPECT_GT(hit_tail, 0);
}

TEST_F(MjCollisionTest, Flex2DCapsuleShaftEdgeAndCoplanar) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="0.5 -0.03 0">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 0.5"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // 1. Shaft pressing against edge (t1, t2) with both end caps far outside.
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.02, tol);
  EXPECT_NEAR(d->contact[0].frame[0], 0, tol);
  EXPECT_NEAR(d->contact[0].frame[1], 1, tol);
  EXPECT_NEAR(d->contact[0].frame[2], 0, tol);
  EXPECT_NEAR(d->contact[0].pos[0], 0.5, tol);
  EXPECT_NEAR(d->contact[0].pos[1], 0.01, tol);
  EXPECT_NEAR(d->contact[0].pos[2], 0, tol);

  // 2. Coplanar capsule lying flat in the triangle plane emits two -z contacts.
  m->geom_size[1] = 0.1;
  mjtNum qpos_coplanar[7] = {
      0.25, 0.25, 0, mju_cos(mjPI / 4), 0, mju_sin(mjPI / 4), 0};
  mju_copy(d->qpos, qpos_coplanar, 7);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);
  for (int i = 0; i < 2; ++i) {
    EXPECT_NEAR(d->contact[i].dist, -0.05, tol);
    EXPECT_NEAR(d->contact[i].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[2], -1, tol);
  }

  // 3. Tilted capsule with one end slightly below and one above keeps both.
  const mjtNum angle = mju_atan2(0.2, 0.025);  // axis tilted mostly horizontal
  mjtNum qpos_tilted[7] = {
      0.3, 0.3, 0.0075, mju_cos(angle / 2), 0, mju_sin(angle / 2), 0};
  mju_copy(d->qpos, qpos_tilted, 7);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);
  for (int i = 0; i < 2; ++i) {
    EXPECT_LT(d->contact[i].frame[2], -0.99);
  }

  // 4. Far from the origin: precision is preserved relative to t1.
  m->geom_size[1] = 0.5;
  const mjtNum shift[3] = {1000, -1000, 500};
  const mjtNum qpos_far[7] = {static_cast<mjtNum>(shift[0] + 0.5),
                              static_cast<mjtNum>(shift[1] - 0.03),
                              shift[2],
                              1,
                              0,
                              0,
                              0};
  mju_copy(d->qpos, qpos_far, 7);
  for (int v = 0; v < 3; ++v) {
    for (int j = 0; j < 3; ++j) {
      d->qpos[7 + 3 * v + j] = shift[j];
    }
  }
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  const mjtNum far_tol = MjTol(1e-10, 1e-4);
  EXPECT_NEAR(d->contact[0].dist, -0.02, far_tol);
  EXPECT_NEAR(d->contact[0].frame[0], 0, far_tol);
  EXPECT_NEAR(d->contact[0].frame[1], 1, far_tol);
  EXPECT_NEAR(d->contact[0].frame[2], 0, far_tol);

  // 5. Coplanar capsule inside a rotated triangle: rounding must not let a
  // boundary edge axis replace the two end caps. Odd rotations are also far
  // from the origin, where single precision rounds the geometry itself out of
  // the plane (hence the loose tolerance).
  m->geom_size[1] = 0.1;
  const mjtNum point[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  const mjtNum center[3] = {0.25, 0.25, 0};
  const mjtNum flat[4] = {mju_cos(mjPI / 4), 0, mju_sin(mjPI / 4), 0};
  const mjtNum zaxis[3] = {0, 0, 1};
  const mjtNum offset[3] = {100, -100, 50};
  for (int i = 0; i < 200; ++i) {
    mjtNum quat[4] = {mju_sin(1.3 * i + 0.1), mju_sin(2.1 * i + 0.7),
                      mju_sin(3.7 * i + 1.9), mju_sin(5.3 * i + 2.3)};
    mju_normalize4(quat);
    mju_rotVecQuat(d->qpos, center, quat);
    mju_mulQuat(d->qpos + 3, quat, flat);
    for (int v = 0; v < 3; ++v) {
      mjtNum rotated[3];
      mju_rotVecQuat(rotated, point[v], quat);
      mju_sub3(d->qpos + 7 + 3 * v, rotated, point[v]);
    }
    if (i % 2) {
      mju_addTo3(d->qpos, offset);
      for (int v = 0; v < 3; ++v) {
        mju_addTo3(d->qpos + 7 + 3 * v, offset);
      }
    }
    mjtNum normal[3];
    mju_rotVecQuat(normal, zaxis, quat);
    mj_forward(m.get(), d.get());
    const mjtNum rot_tol = (i % 2) ? MjTol(1e-13, 1e-2) : MjTol(4e-15, 2e-6);
    ASSERT_EQ(d->ncon, 2) << "rotation " << i;
    for (int c = 0; c < 2; ++c) {
      EXPECT_NEAR(d->contact[c].dist, -0.05, rot_tol) << "rotation " << i;
      EXPECT_NEAR(mju_abs(mju_dot3(d->contact[c].frame, normal)), 1, rot_tol)
          << "rotation " << i;
    }
    EXPECT_NEAR(mju_dot3(d->contact[0].frame, d->contact[1].frame), 1, rot_tol)
        << "rotation " << i;
    EXPECT_NEAR(mju_dist3(d->contact[0].pos, d->contact[1].pos), 0.2, rot_tol)
        << "rotation " << i;
  }
}

TEST_F(MjCollisionTest, Flex2DCapsuleCoplanarInteriorTriangle) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="-0.3 0 0.5">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 1"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 0 1  -1 0 0.5  1 0 0.5  -1 0 1.5  -1 0 -0.5"
                element="0 1 2  1 0 3  2 1 4  0 2 5">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // Capsule lying in the cloth plane with both end caps outside the cloth: its
  // axis crosses two interior edges of the center triangle, which has three
  // neighbours. Each of the three crossed triangles must emit one contact, at
  // the first edge (in element order) that the axis crosses.
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 3);
  std::vector<mjtNum> z;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(d->contact[i].dist, -0.05, tol);
    EXPECT_NEAR(d->contact[i].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 1, tol);
    EXPECT_NEAR(d->contact[i].frame[2], 0, tol);
    EXPECT_NEAR(d->contact[i].pos[0], -0.3, tol);
    EXPECT_NEAR(d->contact[i].pos[1], 0.025, tol);
    z.push_back(d->contact[i].pos[2]);
  }
  std::sort(z.begin(), z.end());
  EXPECT_NEAR(z[0], -0.15, tol);
  EXPECT_NEAR(z[1], 0.85, tol);
  EXPECT_NEAR(z[2], 1.15, tol);
}

TEST_F(MjCollisionTest, Flex2DCapsuleInteriorEdgeAndVFold) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="-0.2 0.5 0.08">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 0.1"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -1 0.5 0  1 0.5 0"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // 1. Piercing flat two-triangle cloth near shared interior edge: exit along
  // -z only, with no opposing lateral contact from the adjacent triangle.
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.07, tol);
  EXPECT_NEAR(d->contact[0].frame[0], 0, tol);
  EXPECT_NEAR(d->contact[0].frame[1], 0, tol);
  EXPECT_NEAR(d->contact[0].frame[2], -1, tol);

  // 2. Convex V-fold crease: drop the two outer vertices to z = -0.5 and press
  // a horizontal capsule shaft across the shared ridge from above.
  d->qpos[7 + 3 * 2 + 2] = -0.5;
  d->qpos[7 + 3 * 3 + 2] = -0.5;
  m->geom_size[1] = 0.5;
  mjtNum qpos_ridge[7] = {0, 0.5, 0.03, mju_cos(mjPI / 4), 0, mju_sin(mjPI / 4),
                          0};
  mju_copy(d->qpos, qpos_ridge, 7);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_LT(d->contact[0].frame[2], -0.99);
  EXPECT_NEAR(d->contact[0].dist, -0.02, tol);
}

TEST_F(MjCollisionTest, Flex2DCapsuleInteriorEdgeUniqueness) {
  static constexpr char kClothXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                spacing="0.1 0.1 0.1" radius="0.005" mass="0.2">
        <contact selfcollide="none"/>
        <elasticity young="1e4" poisson="0.2" thickness="0.002"/>
      </flexcomp>
      <body name="cap" pos="0 0.03 0.0249">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.02 0.12"
              quat="0.70710678118654757 0 0.70710678118654757 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kClothXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const int cap_q =
      m->jnt_qposadr[m->body_jntadr[mj_name2id(m.get(), mjOBJ_BODY, "cap")]];
  const mjtNum reach = static_cast<mjtNum>(0.02 + 0.005);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // 1. Level capsule across 3x3 cloth: 3 interior + 2 boundary edges emit
  // once each (no twins), from both sides (+z and -z).
  for (mjtNum side : {static_cast<mjtNum>(1), static_cast<mjtNum>(-1)}) {
    mj_resetData(m.get(), d.get());
    d->qpos[cap_q + 0] = 0;
    d->qpos[cap_q + 1] = static_cast<mjtNum>(0.03);
    d->qpos[cap_q + 2] = side * (reach - static_cast<mjtNum>(1e-4));
    d->qpos[cap_q + 3] = 1;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 5) << "side=" << side;
    std::vector<mjtNum> xs;
    for (int i = 0; i < d->ncon; ++i) {
      EXPECT_NEAR(d->contact[i].dist, -1e-4, MjTol(1e-12, 1e-5));
      EXPECT_NEAR(d->contact[i].frame[2], -side, MjTol(1e-12, 1e-5));
      xs.push_back(d->contact[i].pos[0]);
    }
    std::sort(xs.begin(), xs.end());
    EXPECT_NEAR(xs[0], -0.10, tol);
    EXPECT_NEAR(xs[1], -0.07, tol);
    EXPECT_NEAR(xs[2], 0.00, tol);
    EXPECT_NEAR(xs[3], 0.03, tol);
    EXPECT_NEAR(xs[4], 0.10, tol);
  }

  // 2. Long sloping capsule crossing the cloth's extended plane far outside
  // the mesh (dz = +1e-5 vs -1e-5): same 3 contacts and continuous force.
  static constexpr char kLongClothXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                spacing="0.1 0.1 0.1" radius="0.005" mass="0.2">
        <contact selfcollide="none"/>
        <elasticity young="1e4" poisson="0.2" thickness="0.002"/>
      </flexcomp>
      <body name="cap" pos="0 0.03 0.3">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.02 0.7"
              quat="0.70710678118654757 0 0.70710678118654757 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kLongClothXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  const int lcap_q =
      m->jnt_qposadr[m->body_jntadr[mj_name2id(m.get(), mjOBJ_BODY, "cap")]];
  const mjtNum slope = static_cast<mjtNum>(0.02);
  const mjtNum tilt = mju_atan2(slope, 1);
  const mjtNum h0 = (reach - static_cast<mjtNum>(1e-4)) / mju_cos(tilt);
  const mjtNum dz_vals[2] = {static_cast<mjtNum>(1e-5),
                             static_cast<mjtNum>(-1e-5)};
  mjtNum total_force[2] = {0, 0};
  mjtNum diag_force[2] = {0, 0};
  int elems[2][3] = {};
  for (int k = 0; k < 2; ++k) {
    mjtNum xend = (h0 - dz_vals[k]) / slope;
    mj_resetData(m.get(), d.get());
    d->qpos[lcap_q + 0] = xend - static_cast<mjtNum>(0.7) * mju_cos(tilt);
    d->qpos[lcap_q + 1] = static_cast<mjtNum>(0.03);
    d->qpos[lcap_q + 2] = dz_vals[k] + static_cast<mjtNum>(0.7) * mju_sin(tilt);
    d->qpos[lcap_q + 3] = mju_cos(static_cast<mjtNum>(0.5) * tilt);
    d->qpos[lcap_q + 4] = 0;
    d->qpos[lcap_q + 5] = mju_sin(static_cast<mjtNum>(0.5) * tilt);
    d->qpos[lcap_q + 6] = 0;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 3) << "k=" << k;
    for (int i = 0; i < d->ncon; ++i) {
      mjtNum f[6];
      mj_contactForce(m.get(), d.get(), i, f);
      total_force[k] += f[0];
      if (mju_abs(d->contact[i].pos[0] - static_cast<mjtNum>(0.03)) <
          static_cast<mjtNum>(0.01)) {
        diag_force[k] += f[0];
      }
      elems[k][i] = d->contact[i].elem[0] >= 0 ? d->contact[i].elem[0]
                                               : d->contact[i].elem[1];
    }
    std::sort(elems[k], elems[k] + 3);
  }
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(elems[0][i], elems[1][i]);
  }
  EXPECT_GT(diag_force[0], static_cast<mjtNum>(0.01));
  EXPECT_NEAR(diag_force[0], diag_force[1], MjTol(1e-4, 5e-4));
  EXPECT_NEAR(total_force[0], total_force[1], MjTol(1e-4, 5e-4));

  // 3. Piercing either side of a shared interior edge within capsule radius
  // (end caps beyond capsule radius from the cloth so only the open shaft
  // passes within r of the interior edge): both sides must emit only a single
  // -z exit with no lateral snag regardless of triangle ownership order.
  static constexpr char kPairXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="-0.02 0.5 0.4">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 0.5"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -1 0.5 0  1 0.5 0"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kPairXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  for (mjtNum x : {static_cast<mjtNum>(-0.02), static_cast<mjtNum>(0.02)}) {
    mj_resetData(m.get(), d.get());
    d->qpos[0] = x;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << "x=" << x;
    EXPECT_NEAR(d->contact[0].dist, -0.15, tol);
    EXPECT_NEAR(d->contact[0].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[0].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[0].frame[2], -1, tol);
  }

  // 4. Sweeping dihedral across slightly convex (-1e-4), flat (0), slightly
  // concave (+1e-4), and deeper concave (+0.03, where d1 * d2 < 0 on both
  // extended planes): all four emit 1 contact for the interior edge plus 2
  // boundary edges (3 total, no twin on convex and no drop on concave).
  static constexpr char kFoldXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="0 0.25 0.03" euler="0 90 0">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 1.5"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -1 0.5 0  1 0.5 0"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kFoldXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  for (mjtNum zout : {static_cast<mjtNum>(-1e-4), static_cast<mjtNum>(0.0),
                      static_cast<mjtNum>(1e-4), static_cast<mjtNum>(0.03)}) {
    mj_resetData(m.get(), d.get());
    d->qpos[7 + 3 * 2 + 2] = zout;
    d->qpos[7 + 3 * 3 + 2] = zout;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 3) << "zout=" << zout;
    int n_interior = 0;
    for (int i = 0; i < d->ncon; ++i) {
      if (mju_abs(d->contact[i].pos[0]) < static_cast<mjtNum>(0.1)) {
        EXPECT_NEAR(d->contact[i].dist, -0.02, tol) << "zout=" << zout;
        EXPECT_NEAR(d->contact[i].frame[2], -1, tol) << "zout=" << zout;
        n_interior++;
      }
    }
    EXPECT_EQ(n_interior, 1) << "zout=" << zout;
  }

  // 5. Sharp 90 deg convex crease: level and tilted grazing shaft emit 1
  // contact (no twin across the ridge).
  for (mjtNum graze : {static_cast<mjtNum>(0.0), static_cast<mjtNum>(0.3)}) {
    mj_resetData(m.get(), d.get());
    d->qpos[7 + 3 * 2 + 2] = -1;
    d->qpos[7 + 3 * 3 + 2] = -1;
    d->qpos[0] = 0;
    d->qpos[1] = static_cast<mjtNum>(0.5);
    d->qpos[2] = static_cast<mjtNum>(0.03) / mju_cos(graze);
    const mjtNum rot = mjPI / 2 + graze;
    d->qpos[3] = mju_cos(static_cast<mjtNum>(0.5) * rot);
    d->qpos[4] = 0;
    d->qpos[5] = mju_sin(static_cast<mjtNum>(0.5) * rot);
    d->qpos[6] = 0;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << "graze=" << graze;
    EXPECT_NEAR(d->contact[0].dist, -0.02, tol) << "graze=" << graze;
    EXPECT_NEAR(d->contact[0].frame[0], -mju_sin(graze), tol)
        << "graze=" << graze;
    EXPECT_NEAR(d->contact[0].frame[2], -mju_cos(graze), tol)
        << "graze=" << graze;
  }

  // 6. Unoriented (same-direction) winding on the shared edge still emits once.
  static constexpr char kSameWindXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="0 0.5 0.03" euler="0 90 0">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 0.5"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -1 0.5 -0.5  1 0.5 -0.5"
                element="0 1 2  0 1 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kSameWindXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.02, tol);

  // 7. Same-body filter skips the owner triangle (vertex 2 pinned to worldbody,
  // capsule geom also on worldbody): the active neighbor must emit the edge.
  static constexpr char kPinnedOwnerXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="cap" type="capsule" size="0.05 0.5"
            pos="0 0.5 0.03" euler="0 90 0"/>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -1 0.5 -0.5  1 0.5 -0.5"
                element="0 1 2  1 0 3">
        <pin id="2"/>
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kPinnedOwnerXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.02, tol);
  EXPECT_NEAR(d->contact[0].frame[2], -1, tol);

  // 8. Folded-cloth piercing where owner T0 has d1 * d2 > 0 while the shaft
  // pierces non-owner T1: segTouchesTri suppresses the lateral snag on T0 so
  // only the -z exit through T1 is emitted.
  static constexpr char kFoldPierceXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="0.02 0.5 0.4">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 0.5"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -0.1 0.5 1  1 0.5 0"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kFoldPierceXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.15, tol);
  EXPECT_NEAR(d->contact[0].frame[0], 0, tol);
  EXPECT_NEAR(d->contact[0].frame[1], 0, tol);
  EXPECT_NEAR(d->contact[0].frame[2], -1, tol);

  // 9. Same-body filter skips non-owner T1 (vertex 3 pinned to worldbody,
  // capsule geom also on worldbody piercing T1): owner T0 must still emit the
  // interior edge rather than suppressing it via segTouchesTri(T1).
  static constexpr char kPinnedNonOwnerXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="cap" type="capsule" size="0.05 0.5" pos="0.02 0.5 0.4"/>
      <flexcomp name="cloth" type="direct" dim="2" radius="0"
                point="0 0 0  0 1 0  -1 0.5 0  1 0.5 0"
                element="0 1 2  1 0 3">
        <pin id="3"/>
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  m = LoadModelFromString(kPinnedNonOwnerXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.03, tol);
  EXPECT_NEAR(d->contact[0].frame[0], -1, tol);
}

TEST_F(MjCollisionTest, Flex2DCapsuleDegenerateNoNaN) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="cap" pos="0.5 0.03 0">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.05 0.1"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Zero-length capsule and collapsed triangle (v1 == v0) must produce a single
  // finite contact without NaN (the two coincident end caps count once).
  m->geom_size[1] = 0;
  d->qpos[7 + 3 * 1 + 0] = -1;  // collapse vertex 1 onto vertex 0
  d->qpos[7 + 3 * 2 + 0] = 1;   // move vertex 2 to (1, 0, 0)
  d->qpos[7 + 3 * 2 + 1] = -1;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  for (int i = 0; i < d->ncon; ++i) {
    EXPECT_TRUE(std::isfinite(d->contact[i].dist));
    for (int j = 0; j < 3; ++j) {
      EXPECT_TRUE(std::isfinite(d->contact[i].pos[j]));
      EXPECT_TRUE(std::isfinite(d->contact[i].frame[j]));
    }
  }
  EXPECT_NEAR(d->contact[0].dist, -0.02, MjTol(1e-10, 1e-5));
}

TEST_F(MjCollisionTest, Flex2DBoxEdgeCrossing) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box" pos="0.5 -0.08 0">
        <freejoint/>
        <geom name="box" type="box" size="0.1 0.1 0.5"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0.03"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // 1. Box +y face (y = -0.02) facing triangle edge (t1, t2) at y = 0, with all
  // triangle vertices and box corners far away.
  d->qpos[1] = -0.12;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);
  for (int i = 0; i < 2; ++i) {
    EXPECT_NEAR(d->contact[i].dist, -0.01, tol);
    EXPECT_NEAR(d->contact[i].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 1, tol);
    EXPECT_NEAR(d->contact[i].frame[2], 0, tol);
    // Midpoint between the box face (y = -0.02) and the inflated triangle.
    EXPECT_NEAR(d->contact[i].pos[1], -0.025, tol);
  }
  // Both vertical edges x = 0.4 and x = 0.6 of the +y face must generate
  // symmetric support contacts (sgneps handles zero transverse component).
  EXPECT_NEAR(mju_abs(d->contact[0].pos[0] - d->contact[1].pos[0]), 0.2, tol);

  // 2. Rotated box (45 deg about z): single vertical box edge at (0.5, -0.02)
  // approaches edge (t1, t2) with all vertices and corners far away.
  const mjtNum s2 = mju_sqrt(2.0);
  mjtNum qpos_rot[7] = {0.5,
                        static_cast<mjtNum>(-0.1 * s2 - 0.02),
                        0,
                        mju_cos(mjPI / 8),
                        0,
                        0,
                        mju_sin(mjPI / 8)};
  mju_copy(d->qpos, qpos_rot, 7);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_NEAR(d->contact[0].dist, -0.01, tol);
  EXPECT_NEAR(d->contact[0].frame[0], 0, tol);
  EXPECT_NEAR(d->contact[0].frame[1], 1, tol);
  EXPECT_NEAR(d->contact[0].frame[2], 0, tol);
  EXPECT_NEAR(d->contact[0].pos[0], 0.5, tol);
  EXPECT_NEAR(d->contact[0].pos[1], -0.025, tol);
}

TEST_F(MjCollisionTest, Flex2DBoxPiercingAndInteriorEdge) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box" pos="-0.2 0.5 0.08">
        <freejoint/>
        <geom name="box" type="box" size="0.05 0.05 0.1"/>
      </body>
      <flexcomp name="cloth" type="direct" dim="2" radius="0.005"
                point="0 0 0  0 1 0  -1 0.5 0  1 0.5 0"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // Box bottom face penetrates 0.02 below z = 0 near the shared interior edge
  // x = 0: must exit along -z with multi-point support and no opposing lateral
  // contact from the adjacent triangle.
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 4);
  for (int i = 0; i < d->ncon; ++i) {
    EXPECT_NEAR(d->contact[i].dist, -0.025, tol);
    EXPECT_NEAR(d->contact[i].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[2], -1, tol);
  }
}

TEST_F(MjCollisionTest, Flex2DBoxNoPhantomVertexAndDegenerate) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box" pos="0 0 0">
        <freejoint/>
        <geom name="box" type="box" size="0.1 0.1 0.1"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0.005"
                point="0.1045 0.1045 0  0.5 0.5 0  0.5 0.1045 0"
                element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Vertex 0 is 0.0045 outside two box faces (Euclidean distance 0.00636 >
  // rt = 0.005): must emit zero contacts (no L-infinity phantom penetration).
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->ncon, 0);

  // Collapsed triangle (v1 == v0) touching the box must emit finite contacts.
  d->qpos[7 + 0] = -0.002;
  d->qpos[7 + 1] = -0.002;
  d->qpos[7 + 3] = 0.1025 - 0.5;
  d->qpos[7 + 4] = 0.1025 - 0.5;
  mj_forward(m.get(), d.get());
  ASSERT_GE(d->ncon, 1);
  for (int i = 0; i < d->ncon; ++i) {
    EXPECT_TRUE(std::isfinite(d->contact[i].dist));
    for (int j = 0; j < 3; ++j) {
      EXPECT_TRUE(std::isfinite(d->contact[i].pos[j]));
      EXPECT_TRUE(std::isfinite(d->contact[i].frame[j]));
    }
  }
}

TEST_F(MjCollisionTest, Flex2DBoxThinPiercing) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="thin" pos="0 0 0.08">
        <freejoint/>
        <geom name="thin" type="box" size="0.005 0.1 0.1"/>
      </body>
      <body name="plate" pos="0 0 2">
        <freejoint/>
        <geom name="plate" type="box" size="0.5 0.5 0.01"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0.005"
                point="-3 -3 0  3 -3 0  0 3 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // 1. Thin box pushed 0.02 into the triangle, deeper than its thickness: the
  // triangle crosses both thin faces, which are not valid exits.
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 4);
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(d->contact[i].dist, -0.025, tol);
    EXPECT_NEAR(d->contact[i].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[2], -1, tol);
    EXPECT_NEAR(mju_abs(d->contact[i].pos[0]), 0.005, tol);
    EXPECT_NEAR(mju_abs(d->contact[i].pos[1]), 0.1, tol);
    EXPECT_NEAR(d->contact[i].pos[2], -0.0075, tol);
  }

  // 2. Thin plate tilted by 20 degrees about y, its lowest edge 0.03 below the
  // triangle: exits along the triangle normal with the four corners of the
  // lowest side face, which all penetrate.
  const mjtNum angle = 20 * mjPI / 180;
  const mjtNum height = 0.5 * mju_sin(angle) + 0.01 * mju_cos(angle) - 0.03;
  d->qpos[2] = 2;
  mjtNum qpos_plate[7] = {
      0, 0, height, mju_cos(angle / 2), 0, mju_sin(angle / 2), 0};
  mju_copy(d->qpos + 7, qpos_plate, 7);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 4);
  std::vector<mjtNum> dist;
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(d->contact[i].frame[0], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[2], -1, tol);
    EXPECT_NEAR(mju_abs(d->contact[i].pos[1]), 0.5, tol);
    dist.push_back(d->contact[i].dist);
  }
  std::sort(dist.begin(), dist.end());
  EXPECT_NEAR(dist[0], -0.035, tol);
  EXPECT_NEAR(dist[1], -0.035, tol);
  EXPECT_NEAR(dist[2], -0.035 + 0.02 * mju_cos(angle), tol);
  EXPECT_NEAR(dist[3], -0.035 + 0.02 * mju_cos(angle), tol);
}

TEST_F(MjCollisionTest, Flex2DBoxNormalExitEdgeDeeperThanCorner) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box">
        <freejoint/>
        <geom name="box" type="box" size="0.4 0.2 0.3"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0"
                point="0.16 0.06 -0.2  -0.09 0.31 0.15  0.56 -0.34 0.38"
                element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);
  const mjtNum sqrt2 = mju_sqrt(2);

  // Triangle in the plane x + y = 0.22 - 2 * offset. The box edge (0.4, 0.2, z)
  // pierces it, (0.38 + 2 * offset) / sqrt(2) deep along the triangle normal,
  // which is the exit. The deepest corner (0.4, 0.2, 0.3) is not under the
  // triangle, and the only corner that is, (0.4, -0.2, 0.3), is much shallower:
  // it must not stand for the whole contact. A second contact is the middle of
  // the part of the piercing edge that is under the triangle, z in
  // [-0.1275, 0.15 + 0.23 * 0.6 / 1.3].
  const mjtNum zmid = 0.5 * (-0.1275 + 0.15 + 0.23 * 0.6 / 1.3);
  struct Case {
    mjtNum offset;
    mjtNum radius;
    mjtNum margin;
  };
  const Case cases[] = {{0, 0, 0.05}, {0, 0.02, 0}, {0.02, 0, 0}};
  for (const Case& c : cases) {
    m->geom_margin[0] = c.margin;
    m->flex_radius[0] = c.radius;
    const mjtNum deep = -(0.38 + 2 * c.offset) / sqrt2 - c.radius;
    const mjtNum shallow = (0.02 - 2 * c.offset) / sqrt2 - c.radius;

    // same result for every cyclic order of the triangle vertices
    for (int shift = 0; shift < 3; ++shift) {
      const mjtNum point[3][3] = {
          {0.16, 0.06, -0.2}, {-0.09, 0.31, 0.15}, {0.56, -0.34, 0.38}};
      for (int v = 0; v < 3; ++v) {
        mjtNum* qpos = d->qpos + 7 + 3 * v;
        mju_sub3(qpos, point[(v + shift) % 3], point[v]);
        qpos[0] -= c.offset;
        qpos[1] -= c.offset;
      }
      mj_forward(m.get(), d.get());
      ASSERT_EQ(d->ncon, 2) << "offset " << c.offset << " shift " << shift;
      for (int i = 0; i < 2; ++i) {
        EXPECT_NEAR(d->contact[i].frame[0], 1 / sqrt2, tol);
        EXPECT_NEAR(d->contact[i].frame[1], 1 / sqrt2, tol);
        EXPECT_NEAR(d->contact[i].frame[2], 0, tol);
      }

      // piercing edge
      int ideep = d->contact[0].dist < d->contact[1].dist ? 0 : 1;
      const mjContact& edge = d->contact[ideep];
      EXPECT_NEAR(edge.dist, deep, tol) << "offset " << c.offset;
      EXPECT_NEAR(edge.pos[0], 0.4 + 0.5 * deep / sqrt2, tol);
      EXPECT_NEAR(edge.pos[1], 0.2 + 0.5 * deep / sqrt2, tol);
      EXPECT_NEAR(edge.pos[2], zmid, tol);

      // corner under the triangle
      const mjContact& corner = d->contact[1 - ideep];
      EXPECT_NEAR(corner.dist, shallow, tol) << "offset " << c.offset;
      EXPECT_NEAR(corner.pos[0], 0.4 + 0.5 * shallow / sqrt2, tol);
      EXPECT_NEAR(corner.pos[1], -0.2 + 0.5 * shallow / sqrt2, tol);
      EXPECT_NEAR(corner.pos[2], 0.3, tol);
    }
  }
}

TEST_F(MjCollisionTest, Flex2DBoxNormalExitDeepestOnLessAlignedFace) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box">
        <freejoint/>
        <geom name="box" type="box" size="1 1 1"/>
      </body>
      <flexcomp name="sheet" type="direct" dim="2" radius="0"
                point="0.88 0.6 1.2  0.88 1.2 0.6  0.25 1.25 1.25  1.6 0.5 0.5"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);
  const mjtNum norm = mju_sqrt(262);

  // Flat sheet in the plane 10 x + 9 y + 9 z = 25, which the box corner
  // (1, 1, 1) pierces 3 / sqrt(262) deep. The corner is under the second
  // triangle, which exits through the face +x, 0.12 deep, with the two points
  // of its edge x = 0.88 that are over that face. The first triangle, across
  // that interior edge, which is not an exit, exits along the normal. No box
  // corner is under it, and neither is the face +x, which the normal is most
  // aligned with: the deepest box point under it, (0.88 + 1 / 9, 1, 1), is on
  // the faces +y and +z, and 0.1 * sqrt(262) / 9 deep.
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 3);
  int nfirst = 0;
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& con = d->contact[i];
    if (con.elem[0] != 0 && con.elem[1] != 0) {
      EXPECT_NEAR(con.dist, -0.12, tol);
      EXPECT_NEAR(con.frame[0], 1, tol);
      EXPECT_NEAR(con.frame[1], 0, tol);
      EXPECT_NEAR(con.frame[2], 0, tol);
      EXPECT_NEAR(con.pos[0], 0.94, tol);
      EXPECT_NEAR(con.pos[1] + con.pos[2], 1.8, tol);
      EXPECT_NEAR(mju_abs(con.pos[1] - con.pos[2]), 0.2, tol);
      continue;
    }
    nfirst++;
    EXPECT_NEAR(con.dist, -0.1 * norm / 9, tol);
    EXPECT_NEAR(con.frame[0], 10 / norm, tol);
    EXPECT_NEAR(con.frame[1], 9 / norm, tol);
    EXPECT_NEAR(con.frame[2], 9 / norm, tol);
    EXPECT_NEAR(con.pos[0], 0.88 + 1.0 / 18, tol);
    EXPECT_NEAR(con.pos[1], 0.95, tol);
    EXPECT_NEAR(con.pos[2], 0.95, tol);
  }
  EXPECT_EQ(nfirst, 1);
}

TEST_F(MjCollisionTest, Flex2DBoxGrazingAndRefinedFacePreference) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box">
        <freejoint/>
        <geom name="box" type="box" size="1 1 1"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0.001"
                point="1 -0.5 0  1 0.5 0  1 0 2" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);
  const mjtNum point[3][3] = {{1, -0.5, 0}, {1, 0.5, 0}, {1, 0, 2}};
  auto set_triangle = [&](const mjtNum vert[3][3]) {
    for (int v = 0; v < 3; ++v) {
      mju_sub3(d->qpos + 7 + 3 * v, vert[v], point[v]);
    }
  };

  // 1. Triangle leaning over the box edge x = z = 1, its core eps away from the
  // edge (half the touching tolerance). The part of the triangle above the +z
  // face clears that face by 0.005 > radius, which is not an exit: the contact
  // along +x must survive.
  const bool single = sizeof(mjtNum) == sizeof(float);
  const mjtNum eps = single ? 1e-6 : 1e-12;
  const mjtNum slope = 200 * eps;
  const mjtNum grazing[3][3] = {{1 + slope + eps, -0.5, 0},
                                {1 + slope + eps, 0.5, 0},
                                {1 - slope + eps, 0, 2}};
  set_triangle(grazing);
  mj_forward(m.get(), d.get());
  ASSERT_GE(d->ncon, 1);
  for (int i = 0; i < d->ncon; ++i) {
    EXPECT_NEAR(d->contact[i].dist, -0.001, 2 * slope + tol);
    EXPECT_NEAR(d->contact[i].frame[0], 1, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[2], 0, 2 * slope + tol);
  }

  // 2. Boundary edge crossing the +x face at a shallow angle: the edge axis
  // (0.3658 deep) beats the +x face of the SAT (0.5 deep), but is not 5% better
  // than the +x face refined to its lateral prism (0.3667 deep), which is
  // preferred and yields a two-point patch.
  const mjtNum shallow[3][3] = {{0.5, -3, 0}, {0.9, 3, 0}, {3, 0, 0}};
  set_triangle(shallow);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 2);
  for (int i = 0; i < 2; ++i) {
    EXPECT_NEAR(d->contact[i].frame[0], 1, tol);
    EXPECT_NEAR(d->contact[i].frame[1], 0, tol);
    EXPECT_NEAR(d->contact[i].frame[2], 0, tol);
  }
  const mjtNum deep = mjMIN(d->contact[0].dist, d->contact[1].dist);
  const mjtNum shal = mjMAX(d->contact[0].dist, d->contact[1].dist);
  EXPECT_NEAR(deep, -11.0 / 30 - 0.001, tol);
  EXPECT_NEAR(shal, -7.0 / 30 - 0.001, tol);

  // 3. Boundary edge axis within 8 degrees of +x, 0.10166 deep. The +x face
  // refined to its lateral prism (0.1020 deep) is preferred to it. The +y face
  // (0.1018 deep) is shallower than +x but not than the edge axis, and must not
  // replace +x. Mirrored about x = y, +y is preferred in the same way: the
  // result does not depend on the order of the faces.
  const mjtNum near_x[3][3] = {
      {2, 0.95, 0}, {0.9063, 0.8982, 0}, {0.898, 1, 0}};
  for (int mirror = 0; mirror < 2; ++mirror) {
    mjtNum vert[3][3];
    for (int v = 0; v < 3; ++v) {
      vert[v][0] = near_x[v][mirror];
      vert[v][1] = near_x[v][1 - mirror];
      vert[v][2] = 0;
    }
    set_triangle(vert);
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 2) << "mirror " << mirror;
    for (int i = 0; i < 2; ++i) {
      const mjtNum* frame = d->contact[i].frame;
      EXPECT_NEAR(frame[0], 1 - mirror, tol) << "mirror " << mirror;
      EXPECT_NEAR(frame[1], mirror, tol) << "mirror " << mirror;
      EXPECT_NEAR(frame[2], 0, tol) << "mirror " << mirror;
    }
    const mjtNum dist_min = mjMIN(d->contact[0].dist, d->contact[1].dist);
    const mjtNum dist_max = mjMAX(d->contact[0].dist, d->contact[1].dist);
    EXPECT_NEAR(dist_min, -0.103, tol) << "mirror " << mirror;
    EXPECT_NEAR(dist_max, -0.0947, tol) << "mirror " << mirror;
  }
}

TEST_F(MjCollisionTest, Flex2DBoxInteriorEdgeSeparatingCores) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box">
        <freejoint/>
        <geom name="box" type="box" size="1 1 1"/>
      </body>
      <flexcomp name="ridge" type="direct" dim="2" radius="0.001"
                point="0.5 -1 1.5  1.5 1 0.5  3 0 0.5  0.5 0 3"
                element="0 1 2  1 0 3">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);

  // Two triangles meet at a ridge that passes the box edge x = z = 1 at a
  // distance delta / sqrt(2), around the touching tolerance. The ridge is an
  // interior edge, which is not an exit, and the exits of both triangles are
  // deep (0.34 along their normals). But the ridge separates the cores: each
  // triangle touches the box, whatever side of the tolerance delta is on.
  const bool single = sizeof(mjtNum) == sizeof(float);
  const mjtNum touch = 3 * (single ? 1e-6 : 1e-12);
  for (int i = 0; i < 9; ++i) {
    const mjtNum delta = (0.8 + 0.1 * i) * touch;
    d->qpos[7 + 2] = delta;  // z of the first vertex
    d->qpos[7 + 3] = delta;  // x of the second vertex
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << "delta " << delta;
    EXPECT_NEAR(d->contact[0].dist, -0.001, 2 * touch + tol)
        << "delta " << delta;

    // inside the tolerance, the contact is along the edge axis; in single
    // precision the range is a few ulps wide and i = 4 may be outside of it
    if (i == 4 && !single) {
      const mjtNum axis = mju_sqrt(0.5);
      EXPECT_NEAR(d->contact[0].frame[0], axis, tol);
      EXPECT_NEAR(d->contact[0].frame[1], 0, tol);
      EXPECT_NEAR(d->contact[0].frame[2], axis, tol);
      EXPECT_NEAR(d->contact[0].pos[0], 1 - 0.0005 * axis, tol);
      EXPECT_NEAR(d->contact[0].pos[1], 0, tol);
      EXPECT_NEAR(d->contact[0].pos[2], 1 - 0.0005 * axis, tol);
    }
  }
}

TEST_F(MjCollisionTest, Flex2DBoxOppositeFaceAndPerpendicularTriangle) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box">
        <freejoint/>
        <geom name="box" type="box" size="1 1 0.5"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0.001"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-10, 1e-5);
  const mjtNum point[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  auto set_triangle = [&](const mjtNum vert[3][3], int shift) {
    for (int v = 0; v < 3; ++v) {
      mju_sub3(d->qpos + 7 + 3 * v, vert[(v + shift) % 3], point[v]);
    }
  };

  // 1. Triangle crossing the box near its center. The boundary edge axis
  // (0, -0.6, -0.8) is 1.05 deep. The best face axis is the triangle normal,
  // 1.0912 deep and within 8 degrees of the opposite direction: it is not a
  // substitute for the edge axis, which would flip the normal.
  const mjtNum crossing[3][3] = {
      {1.75, -0.25, 0}, {-1, 1.75, -1.25}, {0.25, -1.25, 1}};

  // 2. Triangle perpendicular to the +z face, with two vertices above each
  // other 0.05 and 0.5 below the face: they are one contact, the deeper one,
  // whatever the order of the vertices.
  const mjtNum upright[3][3] = {{0, 0, 0.45}, {0, 0, 0}, {0.5, 0, 0.2}};

  for (int shift = 0; shift < 3; ++shift) {
    set_triangle(crossing, shift);
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << "shift " << shift;
    EXPECT_NEAR(d->contact[0].dist, -1.051, tol) << "shift " << shift;
    EXPECT_NEAR(d->contact[0].frame[0], 0, tol) << "shift " << shift;
    EXPECT_NEAR(d->contact[0].frame[1], -0.6, tol) << "shift " << shift;
    EXPECT_NEAR(d->contact[0].frame[2], -0.8, tol) << "shift " << shift;

    set_triangle(upright, shift);
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 2) << "shift " << shift;
    const int deep = d->contact[0].dist < d->contact[1].dist ? 0 : 1;
    const mjContact& con_deep = d->contact[deep];
    const mjContact& con_shal = d->contact[1 - deep];
    EXPECT_NEAR(con_deep.dist, -0.501, tol) << "shift " << shift;
    EXPECT_NEAR(con_shal.dist, -0.301, tol) << "shift " << shift;
    const mjtNum pos_deep[3] = {0, 0, 0.2495};
    const mjtNum pos_shal[3] = {0.5, 0, 0.3495};
    for (int j = 0; j < 3; ++j) {
      EXPECT_NEAR(con_deep.frame[j], j == 2, tol) << "shift " << shift;
      EXPECT_NEAR(con_shal.frame[j], j == 2, tol) << "shift " << shift;
      EXPECT_NEAR(con_deep.pos[j], pos_deep[j], tol) << "shift " << shift;
      EXPECT_NEAR(con_shal.pos[j], pos_shal[j], tol) << "shift " << shift;
    }
  }
}

// Clips a triangle to a box centered at the origin, returns the vertex count
// of the clipped polygon (0 if the triangle and the box are disjoint).
int ClipTriangleToBox(const mjtNum tri[3][3], const mjtNum size[3]) {
  std::vector<std::array<mjtNum, 3>> poly;
  for (int i = 0; i < 3; ++i) {
    poly.push_back({tri[i][0], tri[i][1], tri[i][2]});
  }
  for (int j = 0; j < 3; ++j) {
    for (int si = 0; si < 2; ++si) {
      const mjtNum s = si ? 1 : -1;
      std::vector<std::array<mjtNum, 3>> out;
      for (size_t k = 0; k < poly.size(); ++k) {
        const std::array<mjtNum, 3>& p = poly[k];
        const std::array<mjtNum, 3>& q = poly[(k + 1) % poly.size()];
        const mjtNum dp = s * p[j] - size[j];
        const mjtNum dq = s * q[j] - size[j];
        if (dp <= 0) {
          out.push_back(p);
        }
        if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) {
          const mjtNum t = dp / (dp - dq);
          out.push_back({p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]),
                         p[2] + t * (q[2] - p[2])});
        }
      }
      poly = out;
    }
  }
  return poly.size();
}

TEST_F(MjCollisionTest, Flex2DBoxRandomPiercing) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body name="box">
        <freejoint/>
        <geom name="box" type="box" size="0.3 0.3 0.3"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-9, 1e-4);
  const mjtNum point[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};

  // deterministic pseudo-random numbers in [0, 1)
  auto rnd = [](int i, int k) {
    const double x = std::sin(12.9898 * i + 78.233 * k + 0.5) * 43758.5453;
    return static_cast<mjtNum>(x - std::floor(x));
  };

  // Random triangles piercing random boxes, many of them thin. Whatever exit
  // the narrowphase picks, it is never deeper than the exit along the triangle
  // normal, it separates the shapes, it is not flipped, and it does not depend
  // on the order of the triangle vertices.
  int npierce = 0;
  for (int i = 0; i < 500; ++i) {
    mjtNum size[3];
    for (int j = 0; j < 3; ++j) {
      size[j] = 0.01 + 0.29 * rnd(i, j) * rnd(i, j);
      m->geom_size[j] = size[j];
    }
    mjtNum quat[4], plane[4];
    for (int k = 0; k < 4; ++k) {
      quat[k] = rnd(i, 3 + k) - 0.5;
      plane[k] = rnd(i, 20 + k) - 0.5;
    }
    mju_normalize4(quat);
    mju_zero3(d->qpos);
    mju_copy4(d->qpos + 3, quat);
    // triangle around a point near the box, in a random plane
    mju_normalize4(plane);
    const mjtNum xaxis[3] = {1, 0, 0};
    const mjtNum yaxis[3] = {0, 1, 0};
    mjtNum u[3], w[3];
    mju_rotVecQuat(u, xaxis, plane);
    mju_rotVecQuat(w, yaxis, plane);
    mjtNum vert[3][3];
    for (int v = 0; v < 3; ++v) {
      const mjtNum angle = 2 * mjPI * v / 3 + 1.6 * (rnd(i, 10 + v) - 0.5);
      const mjtNum radius = 0.05 + 1.45 * rnd(i, 13 + v) * rnd(i, 13 + v);
      for (int j = 0; j < 3; ++j) {
        vert[v][j] = 0.4 * (rnd(i, 7 + j) - 0.5) +
                     radius * (mju_cos(angle) * u[j] + mju_sin(angle) * w[j]);
      }
    }

    int ncon0 = 0;
    mjtNum dist0 = 0;
    mjtNum normal0[3] = {0, 0, 0};
    for (int shift = 0; shift < 3; ++shift) {
      for (int v = 0; v < 3; ++v) {
        mju_sub3(d->qpos + 7 + 3 * v, vert[(v + shift) % 3], point[v]);
      }
      mj_forward(m.get(), d.get());

      // triangle in the box frame
      mjtNum tri[3][3];
      for (int v = 0; v < 3; ++v) {
        mjtNum dif[3];
        mju_sub3(dif, d->flexvert_xpos + 3 * v, d->geom_xpos);
        mju_mulMatTVec3(tri[v], d->geom_xmat, dif);
      }
      mjtNum e1[3], e2[3], nh[3];
      mju_sub3(e1, tri[1], tri[0]);
      mju_sub3(e2, tri[2], tri[0]);
      mju_cross(nh, e1, e2);
      if (shift == 0) {
        if (mju_normalize3(nh) < 1e-3 || !ClipTriangleToBox(tri, size)) {
          break;
        }
        npierce++;
      } else {
        mju_normalize3(nh);
      }

      ASSERT_GE(d->ncon, 1) << "trial " << i;
      mjtNum dist = d->contact[0].dist;
      for (int c = 1; c < d->ncon; ++c) {
        dist = mju_min(dist, d->contact[c].dist);
        EXPECT_NEAR(mju_dot3(d->contact[c].frame, d->contact[0].frame), 1, tol)
            << "trial " << i;
      }
      mjtNum normal[3];
      mju_mulMatTVec3(normal, d->geom_xmat, d->contact[0].frame);

      // depth of the exit that moves the triangle along a given direction
      auto depth = [&](const mjtNum dir[3], mjtNum sign) {
        mjtNum rho = 0;
        mjtNum pmin = mjMAXVAL;
        for (int j = 0; j < 3; ++j) {
          rho += size[j] * mju_abs(dir[j]);
          pmin = mju_min(pmin, sign * mju_dot3(dir, tri[j]));
        }
        return rho - pmin;
      };

      // never deeper than the shallower exit along the triangle normal
      EXPECT_GE(dist, -mju_min(depth(nh, 1), depth(nh, -1)) - tol)
          << "trial " << i;

      if (mju_abs(mju_dot3(normal, nh)) > 1 - tol) {
        // exit along the triangle normal: not flipped
        EXPECT_LE(depth(normal, 1), depth(normal, -1) + tol) << "trial " << i;
      }

      // the deepest contact separates the triangle from the box
      mjtNum moved[3][3];
      for (int v = 0; v < 3; ++v) {
        mju_addScl3(moved[v], tri[v], normal, -dist + tol);
      }
      EXPECT_EQ(ClipTriangleToBox(moved, size), 0) << "trial " << i;

      // same result for every cyclic order of the triangle vertices
      if (shift == 0) {
        ncon0 = d->ncon;
        dist0 = dist;
        mju_copy3(normal0, d->contact[0].frame);
      } else {
        EXPECT_EQ(d->ncon, ncon0) << "trial " << i;
        EXPECT_NEAR(dist, dist0, tol) << "trial " << i;
        EXPECT_NEAR(mju_dot3(d->contact[0].frame, normal0), 1, tol)
            << "trial " << i;
      }
    }
  }
  EXPECT_GT(npierce, 200);
}

TEST_F(MjCollisionTest, FlexPlaneAndSiblingBvActiveParity) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="ground" type="plane" size="0 0 1"/>
      <geom name="ball" pos="0.3 0.3 0.05" size="0.1"/>
      <flexcomp name="cloth" type="grid" count="4 4 1" spacing="0.15 0.15 0.1"
                pos="0.15 0.15 0.0" dim="2" radius="0.02">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int plane_id = mj_name2id(m.get(), mjOBJ_GEOM, "ground");
  int ball_id = mj_name2id(m.get(), mjOBJ_GEOM, "ball");
  ASSERT_GE(plane_id, 0);
  ASSERT_GE(ball_id, 0);

  m->vis.global.bvactive = 0;
  MjDataPtr d0 = MakeData(m);
  std::memset(d0->bvh_active, 0, m->nbvh);
  mj_forward(m.get(), d0.get());

  m->vis.global.bvactive = 1;
  MjDataPtr d1 = MakeData(m);
  mj_forward(m.get(), d1.get());

  // Both plane-flex and sibling sphere-flex contacts must be present.
  int nplane = 0, nball = 0;
  for (int i = 0; i < d0->ncon; ++i) {
    if (d0->contact[i].geom[0] == plane_id) ++nplane;
    if (d0->contact[i].geom[0] == ball_id) ++nball;
  }
  EXPECT_GT(nplane, 0);
  EXPECT_GT(nball, 0);

  // Contacts must be bit-identical whether plane/SDF leaf pruning ran or not.
  ASSERT_EQ(d0->ncon, d1->ncon);
  for (int i = 0; i < d0->ncon; ++i) {
    EXPECT_EQ(d0->contact[i].geom[0], d1->contact[i].geom[0]);
    EXPECT_EQ(d0->contact[i].geom[1], d1->contact[i].geom[1]);
    EXPECT_EQ(d0->contact[i].flex[0], d1->contact[i].flex[0]);
    EXPECT_EQ(d0->contact[i].flex[1], d1->contact[i].flex[1]);
    EXPECT_EQ(d0->contact[i].elem[1], d1->contact[i].elem[1]);
    EXPECT_EQ(d0->contact[i].vert[1], d1->contact[i].vert[1]);
    EXPECT_EQ(
        std::memcmp(&d0->contact[i].dist, &d1->contact[i].dist, sizeof(mjtNum)),
        0);
    EXPECT_EQ(std::memcmp(d0->contact[i].pos, d1->contact[i].pos,
                          sizeof(d0->contact[i].pos)),
              0);
    EXPECT_EQ(std::memcmp(d0->contact[i].frame, d1->contact[i].frame,
                          sizeof(d0->contact[i].frame)),
              0);
  }

  // With bvactive=1, the plane's BVH leaf is still marked active.
  int plane_bvh = -1;
  int adr = m->body_bvhadr[0];
  int num = m->body_bvhnum[0];
  for (int j = 0; j < num; ++j) {
    if (m->bvh_nodeid[adr + j] == plane_id) {
      plane_bvh = adr + j;
      break;
    }
  }
  ASSERT_GE(plane_bvh, 0);
  EXPECT_FALSE(d0->bvh_active[plane_bvh]);
  EXPECT_TRUE(d1->bvh_active[plane_bvh]);
}

TEST_F(MjCollisionTest, OverrideBroadphaseGap) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" o_margin="0.01"/>
    <worldbody>
      <body>
        <freejoint/>
        <geom size="0.1" margin="0.005" gap="0.02"/>
      </body>
      <body pos="0.2 0 0">
        <freejoint/>
        <geom size="0.1" margin="0.005" gap="0.02"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  const mjtNum tol = MjTol(1e-12, 1e-5);

  // Override with o_margin equal to the pair margin matches override off.
  const double seps[] = {0.004, 0.009, 0.011, 0.02, 0.03,
                         0.04,  0.049, 0.051, 0.06};
  for (double s : seps) {
    d->qpos[7] = static_cast<mjtNum>(0.2 + s);
    m->opt.enableflags &= ~mjENBL_OVERRIDE;
    mj_forward(m.get(), d.get());
    const int ncon_off = d->ncon;
    const int excl_off = ncon_off ? d->contact[0].exclude : -1;
    const mjtNum dist_off = ncon_off ? d->contact[0].dist : 0;

    m->opt.enableflags |= mjENBL_OVERRIDE;
    mj_forward(m.get(), d.get());
    EXPECT_EQ(d->ncon, ncon_off) << "sep=" << s;
    if (ncon_off) {
      EXPECT_EQ(d->contact[0].exclude, excl_off) << "sep=" << s;
      EXPECT_NEAR(d->contact[0].dist, dist_off, tol) << "sep=" << s;
      EXPECT_NEAR(d->contact[0].dist, static_cast<mjtNum>(s), tol);
      EXPECT_EQ(d->contact[0].exclude, s < 0.01 ? 0 : 1) << "sep=" << s;
      EXPECT_MJTNUM_EQ(d->contact[0].includemargin, static_cast<mjtNum>(0.01));
    }
  }

  // Asymmetric gap (all on geom 1) with override enabled.
  m->opt.enableflags |= mjENBL_OVERRIDE;
  m->opt.o_margin = static_cast<mjtNum>(0.01);
  m->geom_gap[0] = 0;
  m->geom_gap[1] = static_cast<mjtNum>(0.04);
  d->qpos[7] = static_cast<mjtNum>(0.2 + 0.045);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  EXPECT_EQ(d->contact[0].exclude, 1);
  EXPECT_NEAR(d->contact[0].dist, static_cast<mjtNum>(0.045), tol);

  // o_margin == 0 must not fall back to geom_margin when override is enabled.
  m->opt.o_margin = 0;
  m->geom_gap[0] = static_cast<mjtNum>(0.02);
  m->geom_gap[1] = static_cast<mjtNum>(0.02);
  for (double gm : {-0.05, 0.05}) {
    m->geom_margin[0] = static_cast<mjtNum>(gm);
    m->geom_margin[1] = static_cast<mjtNum>(gm);

    d->qpos[7] = static_cast<mjtNum>(0.2 - 0.005);
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << "gm=" << gm;
    EXPECT_EQ(d->contact[0].exclude, 0) << "gm=" << gm;

    d->qpos[7] = static_cast<mjtNum>(0.2 + 0.03);
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << "gm=" << gm;
    EXPECT_EQ(d->contact[0].exclude, 1) << "gm=" << gm;
    EXPECT_MJTNUM_EQ(d->contact[0].includemargin, 0);

    d->qpos[7] = static_cast<mjtNum>(0.2 + 0.045);
    mj_forward(m.get(), d.get());
    EXPECT_EQ(d->ncon, 0) << "gm=" << gm;
  }

  // Negative o_margin on a small geom must not invert its SAP interval.
  static constexpr char kSmallXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" o_margin="-0.02">
      <flag override="enable"/>
    </option>
    <worldbody>
      <body>
        <freejoint/>
        <geom size="0.005" gap="0"/>
      </body>
      <body pos="0.115 0 0">
        <freejoint/>
        <geom size="0.1" gap="0.04"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr ms = LoadModelFromString(kSmallXml, error, sizeof(error));
  ASSERT_THAT(ms.get(), NotNull()) << error;
  MjDataPtr ds = MakeData(ms);
  mj_forward(ms.get(), ds.get());
  ASSERT_EQ(ds->ncon, 1);
  EXPECT_EQ(ds->contact[0].exclude, 1);
  EXPECT_NEAR(ds->contact[0].dist, static_cast<mjtNum>(0.01), tol);

  // Explicit <contact><pair> preserves pair_gap under override.
  static constexpr char kPairXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" o_margin="0.01">
      <flag override="enable"/>
    </option>
    <worldbody>
      <body>
        <freejoint/>
        <geom name="g1" size="0.1" contype="0" conaffinity="0"/>
      </body>
      <body pos="0.2 0 0">
        <freejoint/>
        <geom name="g2" size="0.1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="g1" geom2="g2" margin="0.002" gap="0.04"/>
    </contact>
  </mujoco>
  )";
  MjModelPtr mp = LoadModelFromString(kPairXml, error, sizeof(error));
  ASSERT_THAT(mp.get(), NotNull()) << error;
  MjDataPtr dp = MakeData(mp);

  dp->qpos[7] = static_cast<mjtNum>(0.2 + 0.045);
  mj_forward(mp.get(), dp.get());
  ASSERT_EQ(dp->ncon, 1);
  EXPECT_EQ(dp->contact[0].exclude, 1);

  mp->opt.o_margin = 0;
  dp->qpos[7] = static_cast<mjtNum>(0.2 + 0.035);
  mj_forward(mp.get(), dp.get());
  ASSERT_EQ(dp->ncon, 1);
  EXPECT_EQ(dp->contact[0].exclude, 1);

  dp->qpos[7] = static_cast<mjtNum>(0.2 + 0.045);
  mj_forward(mp.get(), dp.get());
  EXPECT_EQ(dp->ncon, 0);
}

TEST_F(MjCollisionTest, OverrideMidphaseMultiGeomGap) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag override="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 1">
        <freejoint/>
        <geom type="box" size=".005 .01 .3" pos="-.015 0 0" gap=".004"/>
        <geom type="box" size=".005 .01 .3" pos="-.2 0 0"/>
      </body>
      <body pos="0 0 1">
        <freejoint/>
        <geom type="box" size=".005 .01 .3" pos="-.0022 0 0" gap=".004"/>
        <geom type="box" size=".005 .01 .3" pos=".1 0 0"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Separation is 0.0028 with combined gap 0.008.
  for (double om : {0.0, 0.001, 0.004}) {
    m->opt.o_margin = static_cast<mjtNum>(om);
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->ncon, 0) << "o_margin=" << om;
    const int expect_exclude = om <= 0.0028 ? 1 : 0;
    for (int i = 0; i < d->ncon; i++) {
      EXPECT_EQ(d->contact[i].exclude, expect_exclude) << "o_margin=" << om;
    }
  }
}

TEST_F(MjCollisionTest, OverrideFlexGap) {
  // Multi-geom body (with far geom so BVH midphase runs) vs dim-2 flex.
  static constexpr char kBodyFlexXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" o_margin="0.01">
      <flag override="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 0.12">
        <freejoint/>
        <geom size="0.1"/>
        <geom size="0.05" pos="0 0 0.5"/>
      </body>
      <flexcomp name="tri" type="direct" dim="2" radius="0"
                point="-0.2 -0.2 0  0.2 -0.2 0  0 0.2 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kBodyFlexXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // Surface separation is 0.02; geom gap 0.03 only.
  m->geom_gap[0] = static_cast<mjtNum>(0.03);
  m->flex_gap[0] = 0;
  for (double om : {0.01, 0.0}) {
    m->opt.o_margin = static_cast<mjtNum>(om);
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->ncon, 0) << "geom_gap om=" << om;
    EXPECT_EQ(d->contact[0].exclude, 1);
  }

  // Zero-radius flat flex with negative o_margin: z interval must not invert.
  m->opt.o_margin = static_cast<mjtNum>(-0.02);
  m->geom_gap[0] = static_cast<mjtNum>(0.05);
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ncon, 0);
  EXPECT_EQ(d->contact[0].exclude, 1);

  // Flex gap 0.03 only, including negative flex_margin at o_margin == 0.
  m->geom_gap[0] = 0;
  m->flex_gap[0] = static_cast<mjtNum>(0.03);
  m->flex_margin[0] = static_cast<mjtNum>(-0.05);
  for (double om : {0.01, 0.0}) {
    m->opt.o_margin = static_cast<mjtNum>(om);
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->ncon, 0) << "flex_gap om=" << om;
    EXPECT_EQ(d->contact[0].exclude, 1);
  }

  // Flex vs flex broadphase and BVH midphase with override enabled.
  static constexpr char kFlexFlexXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" o_margin="0.01">
      <flag override="enable"/>
    </option>
    <worldbody>
      <flexcomp name="f1" type="direct" dim="2" radius="0.01"
                point="-0.2 -0.2 0  0.2 -0.2 0  0 0.2 0" element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none" margin="0.005" gap="0.02"/>
      </flexcomp>
      <flexcomp name="f2" type="direct" dim="2" radius="0.01"
                point="-0.2 -0.2 0.045  0.2 -0.2 0.045  0 0.2 0.045"
                element="0 1 2">
        <edge equality="true"/>
        <contact selfcollide="none" margin="0.005" gap="0.02"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mf = LoadModelFromString(kFlexFlexXml, error, sizeof(error));
  ASSERT_THAT(mf.get(), NotNull()) << error;
  MjDataPtr df = MakeData(mf);

  // Surface separation is 0.045 - 2*0.01 = 0.025 (inside combined gap 0.04).
  for (double om : {0.01, 0.0}) {
    mf->opt.o_margin = static_cast<mjtNum>(om);
    mf->flex_margin[0] = static_cast<mjtNum>(om == 0.0 ? -0.05 : 0.005);
    mf->flex_margin[1] = mf->flex_margin[0];
    mj_forward(mf.get(), df.get());
    ASSERT_GT(df->ncon, 0) << "flex:flex om=" << om;
    EXPECT_EQ(df->contact[0].exclude, 1);
  }
}

TEST_F(MjCollisionTest, SphereCollapsedFlexTriangle) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <flexcomp name="tri" type="direct" dim="2" radius="0.02" mass="0.3"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2">
        <contact selfcollide="none" margin="0.05"/>
        <elasticity young="1e4" poisson="0.2" thickness="0.002"/>
      </flexcomp>
      <body name="ball" pos="0.3 0.3 0.5">
        <freejoint/>
        <geom name="ball" type="sphere" size="0.12" margin="0.05"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  int ballg = mj_name2id(m.get(), mjOBJ_GEOM, "ball");
  int ballq =
      m->jnt_qposadr[m->body_jntadr[mj_name2id(m.get(), mjOBJ_BODY, "ball")]];
  constexpr mjtNum kRs = 0.12;
  constexpr mjtNum kRt = 0.02;
  const mjtNum ref[3][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  const mjtNum margin = m->geom_margin[ballg] + m->flex_margin[0];
  const mjtNum tol = MjTol(1e-9, 1e-5);
  const mjtNum near_ratio = MjEps(1e-8, 5e-4);
  const mjtNum needle_ratio = MjEps(1e-8, 1e-4);

  auto seg_dist = [](const mjtNum p[3], const mjtNum a[3], const mjtNum b[3]) {
    mjtNum ab[3], ap[3], diff[3];
    mju_sub3(ab, b, a);
    mju_sub3(ap, p, a);
    mjtNum den = mju_dot3(ab, ab);
    mjtNum t = den > 0 ? mju_clip(mju_dot3(ab, ap) / den, 0, 1) : 0;
    mju_addScl3(diff, ap, ab, -t);
    return mju_norm3(diff);
  };

  std::mt19937_64 gen(12345);
  std::uniform_real_distribution<double> uni(-1, 1);

  // Five degenerate families: exact collinear (C between A and B, C beyond B,
  // C before A), nearly collinear (h/L ~ 1e-8 double / 5e-4 float), and
  // short-edge needle (|AC| << |AB| with sin^2(angle A) = 0.5).
  for (int fam = 0; fam < 5; ++fam) {
    int ncon = 0;
    for (int k = 0; k < 300; ++k) {
      mjtNum a[3], b[3], c[3], s_pos[3];
      for (int i = 0; i < 3; ++i) {
        a[i] = static_cast<mjtNum>(0.3 * uni(gen));
        b[i] = a[i] + static_cast<mjtNum>(0.4 * uni(gen));
      }
      mjtNum ab[3];
      mju_sub3(ab, b, a);
      mjtNum ab_len = mju_norm3(ab);
      if (ab_len < static_cast<mjtNum>(0.05)) {
        b[0] += static_cast<mjtNum>(0.2);
        mju_sub3(ab, b, a);
        ab_len = mju_norm3(ab);
      }

      mjtNum h = 0;
      if (fam < 3) {
        mjtNum s = static_cast<mjtNum>(fam == 0   ? 0.5 + 0.45 * uni(gen)
                                       : fam == 1 ? 1.5 + 0.45 * uni(gen)
                                                  : -0.5 + 0.45 * uni(gen));
        mju_addScl3(c, a, ab, s);
      } else {
        mjtNum axis[3] = {0, 0, 0};
        axis[mju_abs(ab[0]) <= mju_abs(ab[1]) ? 0 : 1] = 1;
        mjtNum perp[3];
        mju_cross(perp, ab, axis);
        mju_normalize3(perp);
        if (fam == 3) {
          mjtNum s = static_cast<mjtNum>(0.5 + 0.45 * uni(gen));
          h = near_ratio * ab_len;
          mju_addScl3(c, a, ab, s);
          mju_addToScl3(c, perp, h);
        } else {
          h = needle_ratio * ab_len;
          mju_addScl3(c, a, ab, needle_ratio);
          mju_addToScl3(c, perp, h);
        }
      }

      mjtNum u = static_cast<mjtNum>(0.5 + 0.7 * uni(gen));
      for (int i = 0; i < 3; ++i) {
        s_pos[i] = a[i] + u * ab[i] + static_cast<mjtNum>(0.09 * uni(gen));
      }

      mj_resetData(m.get(), d.get());
      const mjtNum* p[3] = {a, b, c};
      for (int v = 0; v < 3; ++v) {
        int body = m->flex_vertbodyid[m->flex_vertadr[0] + v];
        int qadr = m->jnt_qposadr[m->body_jntadr[body]];
        for (int i = 0; i < 3; ++i) {
          d->qpos[qadr + i] = p[v][i] - ref[v][i];
        }
      }
      mju_copy3(d->qpos + ballq, s_pos);
      mj_forward(m.get(), d.get());

      const mjtNum* x = d->flexvert_xpos;
      mjtNum exact = mju_min(seg_dist(s_pos, x, x + 3),
                             mju_min(seg_dist(s_pos, x, x + 6),
                                     seg_dist(s_pos, x + 3, x + 6))) -
                     kRs - kRt;
      const mjtNum check_tol = tol + h;
      if (exact < margin - check_tol) {
        ASSERT_EQ(d->ncon, 1) << "family " << fam << " pose " << k;
        EXPECT_NEAR(d->contact[0].dist, exact, check_tol)
            << "family " << fam << " pose " << k;
        ncon++;
      } else if (exact > margin + check_tol) {
        EXPECT_EQ(d->ncon, 0) << "family " << fam << " pose " << k;
      }
    }
    EXPECT_GT(ncon, 200) << "family " << fam;
  }
}

bool RunFlexFwdPos(const std::string& xml, MjModelPtr* m, MjDataPtr* d) {
  char error[1024];
  *m = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(m->get(), NotNull()) << error;
  if (!*m) {
    return false;
  }
  *d = MakeData(*m);
  mj_fwdPosition(m->get(), d->get());
  return true;
}

TEST_F(MjCollisionTest, FlexDedupSharedVertex) {
  // 1D rod, 2D cloth, and 3D two-tet mesh with a geom centered directly over an
  // interior/shared vertex (including deep penetration dist < -2*flex_radius).
  const std::string rod_xml = R"(
      <flexcomp name="f" type="direct" dim="1"
                point="-.1 0 0  0 0 0  .1 0 0" element="0 1  1 2">
        <contact selfcollide="none"/>
      </flexcomp>)";
  const std::string grid_xml = R"(
      <flexcomp name="f" count="3 3 1" spacing=".1 .1 .1">
        <contact selfcollide="none"/>
      </flexcomp>)";
  const std::string pyramid_xml = R"(
      <flexcomp name="f" type="direct"
                point="-.1 -.1 .02  .1 -.1 .02  .1 .1 .02  -.1 .1 .02  0 0 -.005"
                element="0 1 4  1 2 4  2 3 4  3 0 4">
        <contact selfcollide="none"/>
      </flexcomp>)";
  const std::string tet_xml = R"(
      <flexcomp name="f" type="direct" dim="3"
                point="0 0 0  .1 0 .05  -.1 0 .05  0 .1 .05  0 -.1 .05"
                element="0 1 3 4  0 2 4 3">
        <contact selfcollide="none"/>
      </flexcomp>)";
  struct Case {
    const char* name;
    const char* geom;
    const std::string& flex;
    bool check_deep;
  };
  const std::vector<Case> cases = {
      {"1d_sphere", R"(<geom size=".03" pos="0 0 -.025"/>)", rod_xml, false},
      {"2d_sphere", R"(<geom size=".03" pos="0 0 -.025"/>)", grid_xml, false},
      {"2d_box", R"(<geom type="box" size=".03 .03 .03" pos="0 0 -.035"/>)",
       pyramid_xml, false},
      {"2d_capsule",
       R"(<geom type="capsule" size=".02 .03" pos="0 0 -.025"
            quat="0.7071068 0 0.7071068 0"/>)",
       pyramid_xml, false},
      {"2d_ellipsoid",
       R"(<geom type="ellipsoid" size=".03 .03 .03" pos="0 0 -.025"/>)",
       grid_xml, false},
      {"3d_sphere", R"(<geom size=".03" pos="0 0 -.025"/>)", tet_xml, false},
      {"1d_sphere_deep", R"(<geom size=".03" pos="0 0 -.01"/>)", rod_xml, true},
      {"2d_sphere_deep", R"(<geom size=".03" pos="0 0 -.01"/>)", grid_xml,
       true},
  };

  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    std::string xml = std::string(R"(
  <mujoco>
    <worldbody>
      )") + c.geom + c.flex +
                      R"(
    </worldbody>
  </mujoco>)";
    MjModelPtr m;
    MjDataPtr d;
    ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d));
    EXPECT_EQ(d->ncon, 1);
    if (c.check_deep) {
      ASSERT_EQ(d->ncon, 1);
      EXPECT_LT(d->contact[0].dist, -2 * m->flex_radius[0]);
    }
  }
}

TEST_F(MjCollisionTest, FlexDedupSharedEdgeAndFace) {
  // 2D two-triangle quad: sphere directly under the shared diagonal edge
  constexpr char xml_edge[] = R"(
  <mujoco>
    <worldbody>
      <geom size=".03" pos="0 0 -.025"/>
      <flexcomp name="f" type="direct"
                point="-.1 -.1 0  .1 -.1 0  .1 .1 0  -.1 .1 0"
                element="0 1 2  0 2 3">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m_edge;
  MjDataPtr d_edge;
  ASSERT_TRUE(RunFlexFwdPos(xml_edge, &m_edge, &d_edge));
  EXPECT_EQ(d_edge->ncon, 1);

  // 3D two tets sharing face (0, 1, 2) in the z=0 plane with a small sphere
  // centered squarely on the shared face: opposite outward normals (+z and -z,
  // n_0' * n_1 < -0.99) are both retained to preserve symmetry.
  constexpr char xml_face[] = R"(
  <mujoco>
    <worldbody>
      <geom size=".01" pos=".033 .033 0"/>
      <flexcomp name="f" type="direct" dim="3" radius=".001"
                point="0 0 0  .1 0 0  0 .1 0  .033 .033 .1  .033 .033 -.1"
                element="0 1 2 3  0 2 1 4">
        <contact selfcollide="none" activelayers="2"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m_face;
  MjDataPtr d_face;
  ASSERT_TRUE(RunFlexFwdPos(xml_face, &m_face, &d_face));
  ASSERT_EQ(d_face->ncon, 2);
  EXPECT_LT(mju_dot3(d_face->contact[0].frame, d_face->contact[1].frame),
            -0.99);
}

TEST_F(MjCollisionTest, FlexDedupMultiBodyPinned) {
  // 2D flex with two triangles sharing vertex 1; vertex 0 is pinned to body b1
  // which has a colliding geom, and vertex 2 is pinned to body b2. Excluding
  // the triangle pinned to b1 leaves the sibling triangle's contact against
  // b1's geom intact after post-narrowphase deduplication.
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="b1">
        <freejoint/>
        <geom size=".04" pos=".1 0 -.035"/>
      </body>
      <body name="b2">
        <freejoint/>
        <geom size=".01" pos="1 1 1"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f" body="b1 world b2 world"
            vertex="0 0 0  .1 0 0  .2 0 0  .1 .1 0"
            element="0 1 3  1 2 3"/>
    </deformable>
  </mujoco>)";
  MjModelPtr m;
  MjDataPtr d;
  ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d));
  EXPECT_EQ(d->ncon, 1);
}

TEST_F(MjCollisionTest, FlexDedupBoxSectionRods) {
  constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <worldbody>
      <geom name="table" type="box" size="0.5 0.5 0.02" pos="0 0 -0.028"/>
      <flexcomp name="rod" count="3 1 1" spacing="0.1 0.1 0.1" dim="1"
                mass="0.1">
        <contact selfcollide="none"/>
        <elasticity young="1e6" damping="0.01" section="box"
                    sectionsize="0.01 0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  // Straight flat rod: coincident corners at the middle vertex deduplicate (8
  // -> 6).
  MjModelPtr m;
  MjDataPtr d_flat;
  ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d_flat));
  EXPECT_EQ(d_flat->ncon, 6);

  // Bent V-ridge: tilted segment end-face corners are distinct and both
  // segments stay active.
  MjDataPtr d_bent = MakeData(m);
  d_bent->qpos[2] += 0.04;
  d_bent->qpos[8] += 0.04;
  mj_fwdPosition(m.get(), d_bent.get());
  EXPECT_EQ(d_bent->ncon, 4);
  EXPECT_NE(d_bent->contact[0].elem[1],
            d_bent->contact[d_bent->ncon - 1].elem[1]);

  // Twisted rod: rotated second segment keeps its distinct end-face corners.
  MjDataPtr d_twist = MakeData(m);
  int twist_jnt = -1;
  for (int j = 0; j < m->njnt; j++) {
    if (m->jnt_type[j] == mjJNT_HINGE) {
      twist_jnt = j;
    }
  }
  ASSERT_GE(twist_jnt, 0);
  d_twist->qpos[m->jnt_qposadr[twist_jnt]] = 0.5;
  mj_fwdPosition(m.get(), d_twist.get());
  bool has_e0 = false, has_e1 = false;
  for (int i = 0; i < d_twist->ncon; i++) {
    has_e0 |= (d_twist->contact[i].elem[1] == 0);
    has_e1 |= (d_twist->contact[i].elem[1] == 1);
  }
  EXPECT_TRUE(has_e0);
  EXPECT_TRUE(has_e1);
}

TEST_F(MjCollisionTest, FlexDedupCrossFlexSharedBodies) {
  for (const char* anchor : {"handle", "world"}) {
    SCOPED_TRACE(anchor);
    std::string xml = std::string(R"(
  <mujoco>
    <worldbody>
      <body name="handle">
        <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      </body>
      <body name="a1">
        <freejoint/>
        <inertial pos="0.1 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="a2">
        <freejoint/>
        <inertial pos="0.05 0.1 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="a3">
        <freejoint/>
        <inertial pos="0.2 0.05 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b1">
        <freejoint/>
        <inertial pos="0.1 0 0.005" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b2">
        <freejoint/>
        <inertial pos="0.15 -0.1 0.005" mass="0.1"
                  diaginertia="1e-4 1e-4 1e-4"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="fa" radius="0.01" body=")") +
                      anchor + R"( a1 a2 a3"
            vertex="0 0 0  0.1 0 0  0.05 0.1 0  0.2 0.05 0"
            element="0 1 2  1 3 2"/>
      <flex name="fb" radius="0.01" body=")" +
                      anchor + R"( b1 b2"
            vertex="0 0 0.05  0.1 0 0.005  0.15 -0.1 0.005"
            element="0 1 2"/>
    </deformable>
  </mujoco>)";
    MjModelPtr m;
    MjDataPtr d;
    ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d));
    EXPECT_EQ(d->ncon, 1);
  }
}

TEST_F(MjCollisionTest, FlexDedup3DSharedFaceExcludedOwner) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="probe">
        <geom size="0.01" pos="0.033 0.033 0.005"/>
      </body>
      <body name="v0">
        <freejoint/>
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="v1">
        <freejoint/>
        <inertial pos="0.1 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="v2">
        <freejoint/>
        <inertial pos="0 0.1 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="v4">
        <freejoint/>
        <inertial pos="0.033 0.033 -0.1" mass="0.1"
                  diaginertia="1e-4 1e-4 1e-4"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="tets" dim="3" radius="0.001" body="v0 v1 v2 probe v4"
            vertex="0 0 0  0.1 0 0  0 0.1 0  0.033 0.033 0.1  0.033 0.033 -0.1"
            element="0 1 2 3  0 2 1 4">
        <contact selfcollide="none" activelayers="2"/>
      </flex>
    </deformable>
  </mujoco>)";
  MjModelPtr m;
  MjDataPtr d;
  ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d));
  ASSERT_EQ(d->ncon, 1);
  EXPECT_EQ(d->contact[0].elem[1], 1);
}

TEST_F(MjCollisionTest, FlexDedupStackedCoplanarCloth) {
  auto run_pose = [](const char* elems, const char* pose_attr) {
    std::string xml = std::string(R"(
  <mujoco>
    <worldbody>
      <flexcomp name="bottom" type="direct" )") +
                      pose_attr + R"(
                point="0 0 0  0.1 0 0  0.1 0.1 0  0 0.1 0"
                element="0 1 2  0 2 3">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="top" type="direct" )" +
                      pose_attr + R"(
                point="0 0 0.008  0.1 0 0.008  0.1 0.1 0.008  0 0.1 0.008"
                element=")" +
                      elems + R"(">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
    MjModelPtr m;
    MjDataPtr d;
    return RunFlexFwdPos(xml, &m, &d) ? d->ncon : -1;
  };
  for (const char* pose : {"", R"(pos="0.37 -0.61 1.19" euler="27 41 63")",
                           R"(pos="-1.13 0.79 -0.43" euler="-53 19 117")"}) {
    SCOPED_TRACE(pose);
    int n_fwd = run_pose("0 1 2  0 2 3", pose);
    int n_rev = run_pose("0 2 3  0 1 2", pose);
    EXPECT_EQ(n_fwd, n_rev);
    EXPECT_EQ(n_fwd, 3);
  }
}

TEST_F(MjCollisionTest, FlexDedupElementOrderInvariance) {
  auto run_xml = [](const std::string& xml) {
    MjModelPtr m;
    MjDataPtr d;
    std::vector<std::array<mjtNum, 7>> out;
    if (!RunFlexFwdPos(xml, &m, &d)) {
      return out;
    }
    for (int i = 0; i < d->ncon; i++) {
      const mjContact& c = d->contact[i];
      out.push_back({c.dist, c.pos[0], c.pos[1], c.pos[2], c.frame[0],
                     c.frame[1], c.frame[2]});
    }
    std::sort(out.begin(), out.end());
    return out;
  };
  struct OrderCase {
    const char* name;
    const char* prefix;
    const char* elems_a;
    const char* elems_b;
    const char* suffix;
  };
  const OrderCase cases[] = {
      {"1d_rod", R"(
  <mujoco>
    <worldbody>
      <geom size=".03" pos="0 0 -.025"/>
      <flexcomp name="f" type="direct" dim="1"
                point="-.1 0 0  0 0 0  .1 0 0" element=")",
       "0 1  1 2", "1 2  0 1", R"(">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)"},
      {"2d_box", R"(
  <mujoco>
    <option integrator="discrete"/>
    <worldbody>
      <geom type="box" size=".5 .5 .05" pos="0 0 -.052"/>
      <flexcomp name="f" type="direct"
                point="0 0 0  .1 0 0  .1 .1 0  0 .1 0" element=")",
       "0 1 2  0 2 3", "0 2 3  0 1 2", R"(">
        <contact selfcollide="none"/>
        <elasticity young="1e3"/>
      </flexcomp>
    </worldbody>
  </mujoco>)"},
      {"2d_folded_capsule", R"(
  <mujoco>
    <worldbody>
      <geom type="capsule" fromto="0 0.9 2 0 1 -1" size="1.0"/>
      <flexcomp name="fold" type="direct" radius="0.01"
                point="-1 0 0  1 0 0  0 -1 0  0 0 1" element=")",
       "0 1 2  0 3 1", "0 3 1  0 1 2", R"(">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)"},
      {"3d_tets", R"(
  <mujoco>
    <worldbody>
      <geom size=".03" pos="0 0 -.025"/>
      <flexcomp name="f" type="direct" dim="3"
                point="0 0 0  -.1 0 .05  0 .1 .05  0 -.1 .05  .1 0 .05"
                element=")",
       "0 1 2 3  0 2 4 3", "0 2 4 3  0 1 2 3", R"(">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)"},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    auto a = run_xml(std::string(c.prefix) + c.elems_a + c.suffix);
    auto b = run_xml(std::string(c.prefix) + c.elems_b + c.suffix);
    ASSERT_FALSE(a.empty());
    ASSERT_EQ(a.size(), b.size());
    for (size_t i = 0; i < a.size(); i++) {
      for (int k = 0; k < 7; k++) {
        EXPECT_NEAR(a[i][k], b[i][k], MjTol(1e-12, 1e-5));
      }
    }
  }
}

TEST_F(MjCollisionTest, FlexDedupClothOnFlatBox) {
  // 30x30 2D cloth (900 vertices) resting on a flat box emits exactly one
  // contact per vertex without hitting the mjMAXCONPAIR cap or duplicating
  // contacts across shared triangles.
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="box" size="0.5 0.5 0.05" pos="0 0 -0.05"/>
      <flexcomp name="cloth" count="30 30 1" spacing="0.014 0.014 0.014"
                radius="0.003" pos="0 0 0.002" mass="0.1">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m;
  MjDataPtr d;
  ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d));
  ASSERT_EQ(m->nflexvert, 900);
  EXPECT_EQ(d->ncon, 900);
}

TEST_F(MjCollisionTest, FlexDedupSplitPairRuns) {
  // Non-reducible flex vs heightfield splits across group = -1 (single active
  // prism) and group >= 0 (multi-prism) when a sibling geom sorts in between.
  constexpr char hfield_xml[] = R"(
  <mujoco>
    <asset>
      <hfield name="hf" nrow="3" ncol="3" size="0.2 0.2 0.1 0.05"
              elevation="0 0 0  0 1 0  0 0 0"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="hf"/>
      <geom name="sep" size="0.02" pos="-0.05 0.05 0.265"/>
      <flexcomp name="rod" type="direct" dim="1" radius="0.01" mass="0.1"
                point="0.04 -0.04 0.095  0.05 -0.05 0.055  -0.05 0.05 0.25"
                element="0 1  1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m;
  MjDataPtr d;
  ASSERT_TRUE(RunFlexFwdPos(hfield_xml, &m, &d));
  int hf_ncon = 0;
  int sep_ncon = 0;
  for (int i = 0; i < d->ncon; i++) {
    hf_ncon += (d->contact[i].geom[0] == 0);
    sep_ncon += (d->contact[i].geom[0] == 1);
  }
  EXPECT_EQ(hf_ncon, 1);
  EXPECT_EQ(sep_ncon, 1);

  // Two flexes colliding with the same geom share local element indices that
  // interleave in pairCompare; each flex must still deduplicate to 1 contact.
  constexpr char multiflex_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom size="0.04" pos="0 0 -0.035" conaffinity="2"/>
      <flexcomp name="rod0" type="direct" dim="1" mass="0.1"
                point="-0.1 0 0.04  0 0 0  0.1 0 0.04" element="0 1  1 2">
        <contact selfcollide="none" contype="2"/>
      </flexcomp>
      <flexcomp name="rod1" type="direct" dim="1" mass="0.1"
                point="0 -0.1 0.04  0 0 0  0 0.1 0.04" element="0 1  1 2">
        <contact selfcollide="none" contype="2"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  ASSERT_TRUE(RunFlexFwdPos(multiflex_xml, &m, &d));
  EXPECT_EQ(d->ncon, 2);
}

TEST_F(MjCollisionTest, FlexDedupTightStackFallback) {
  // Tight memory budgets just below dedup's peak stack must emit
  // mjWARN_CONTACTFULL, skip flex dedup cleanly instead of aborting, and still
  // apply deferred mjc_fixNormal on curved 2D flex contacts.
  auto make_xml = [](const std::string& geom_xml, const std::string& size_tag) {
    return std::string(R"(
  <mujoco>
    )") + size_tag +
           R"(
    <worldbody>)" +
           geom_xml + R"(
      <flexcomp name="cloth" count="30 30 1" pos="0 0 0.004">
        <contact selfcollide="none" condim="1"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  };
  auto run_collision = [&](const std::string& xml, bool expect_warning,
                           MjModelPtr* m_out, MjDataPtr* d_out) {
    char error[1024];
    *m_out = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m_out->get(), NotNull()) << error;
    *d_out = MakeData(*m_out);
    if (expect_warning) {
      mock_warning_handler.ExpectWarnings("Too many contacts");
    }
    mj_kinematics(m_out->get(), d_out->get());
    mj_comPos(m_out->get(), d_out->get());
    mj_flex(m_out->get(), d_out->get());
    mj_collision(m_out->get(), d_out->get());
    if (expect_warning) {
      testing::Mock::VerifyAndClearExpectations(&mock_warning_handler);
    }
  };

  const std::string box_geom = R"(
      <geom type="box" size="1 1 0.05" pos="0 0 -0.05" condim="1"/>)";
  MjModelPtr m_full;
  MjDataPtr d_full;
  ASSERT_NO_FATAL_FAILURE(run_collision(
      make_xml(box_geom, "<size memory=\"32M\"/>"), false, &m_full, &d_full));
  ASSERT_EQ(d_full->ncon, 900);

  MjModelPtr m;
  MjDataPtr d;
  std::string tight_mem =
      "<size memory=\"" + std::to_string(d_full->maxuse_stack - 4096) + "\"/>";
  ASSERT_NO_FATAL_FAILURE(
      run_collision(make_xml(box_geom, tight_mem), true, &m, &d));
  EXPECT_GT(d->ncon, 0);
  EXPECT_GE(d->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_GT(d->warning[mjWARN_CONTACTFULL].lastinfo, d_full->ncon);

  // Two small boxes inflate arg.conbuffer (pairMaxContact = mjMAXCONPAIR) above
  // BVH traversal while keeping each box run smaller than the full cylinder
  // run, so cylinder dedup sets maxuse_stack and takes the fixNormal fallback.
  const std::string small_box = R"(
      <body>
        <geom type="box" size="0.13 0.13 0.05" pos="0 0 -0.05" condim="1"/>
      </body>)";
  const std::string cyl_xml = std::string(R"(
      <geom name="cyl" type="cylinder" size="1.0 0.5" pos="0 0 -0.95"
            euler="90 0 0" condim="1"/>)") +
                              small_box + small_box;
  MjModelPtr mc_full;
  MjDataPtr dc_full;
  ASSERT_NO_FATAL_FAILURE(run_collision(
      make_xml(cyl_xml, "<size memory=\"32M\"/>"), false, &mc_full, &dc_full));
  int cyl_id = mj_name2id(mc_full.get(), mjOBJ_GEOM, "cyl");
  int cyl_full_ncon = 0;
  for (int i = 0; i < dc_full->ncon; i++) {
    if (dc_full->contact[i].geom[0] == cyl_id) cyl_full_ncon++;
  }
  ASSERT_GT(cyl_full_ncon, 0);

  MjModelPtr mc;
  MjDataPtr dc;
  std::string cyl_mem =
      "<size memory=\"" + std::to_string(dc_full->maxuse_stack - 4096) + "\"/>";
  ASSERT_NO_FATAL_FAILURE(
      run_collision(make_xml(cyl_xml, cyl_mem), true, &mc, &dc));
  EXPECT_GT(dc->ncon, 0);
  EXPECT_GE(dc->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_GT(dc->warning[mjWARN_CONTACTFULL].lastinfo, cyl_full_ncon);
  int matched_sloped = 0;
  for (int i = 0; i < dc->ncon; i++) {
    const mjContact& c = dc->contact[i];
    if (c.geom[0] != cyl_id) continue;
    for (int j = 0; j < dc_full->ncon; j++) {
      const mjContact& ref = dc_full->contact[j];
      if (c.geom[0] == ref.geom[0] && c.flex[1] == ref.flex[1] &&
          c.elem[1] == ref.elem[1] &&
          mju_dist3(c.pos, ref.pos) <
              (mjtNum)(sizeof(mjtNum) == 4 ? 1e-6 : 1e-12)) {
        EXPECT_THAT(
            AsVector(c.frame, 3),
            ::testing::Pointwise(MjNear(1e-12, 1e-6), AsVector(ref.frame, 3)));
        if (ref.frame[0] * ref.frame[0] + ref.frame[1] * ref.frame[1] > 1e-2) {
          matched_sloped++;
        }
        break;
      }
    }
  }
  EXPECT_GT(matched_sloped, 0);
}

TEST_F(MjCollisionTest, FlexDedupAnalyticVertexNormalCone) {
  // Analytic capsule vertex hits 14.3 deg apart (n_a' * n_b ~= 0.969, between
  // 0.9 and 0.99) must not collapse under the non-analytic vertex normal cone.
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="capsule" size="0.02 0.006" pos="0 0 -0.0235" zaxis="1 0 0"/>
      <flexcomp name="fan" type="direct" mass="0.2"
                point="0 0 0  0.05 -0.04 0  0.05 0.04 0
                       -0.05 -0.04 0  -0.05 0.04 0"
                element="0 1 2  0 3 4">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m;
  MjDataPtr d;
  ASSERT_TRUE(RunFlexFwdPos(xml, &m, &d));
  int pos_x = 0;
  int neg_x = 0;
  int shaft = 0;
  for (int i = 0; i < d->ncon; i++) {
    mjtNum nx = d->contact[i].frame[0];
    if (nx > 0.2) {
      pos_x++;
    } else if (nx < -0.2) {
      neg_x++;
    } else if (mju_abs(nx) < 1e-6 && d->contact[i].frame[2] > 0.999) {
      mjtNum qx = d->contact[i].pos[0];
      if (mju_abs(qx) < 1e-6) {
        shaft++;
      }
    }
  }
  EXPECT_EQ(pos_x, 1);
  EXPECT_EQ(neg_x, 1);
  EXPECT_EQ(shaft, 1);
}

TEST_F(MjCollisionTest, FlexDedupIpcWithDynamicGeom) {
  // Native contacts declined by IPC (dynamic geom) deduplicate and step
  // alongside IPC-owned static plane barriers without double counting.
  constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.05"/>
      <flexcomp name="cloth" count="3 3 1" spacing="0.025 0.025 0.025"
                radius="0.004" pos="0 0 0.005" mass="0.1">
        <contact ipc="true"/>
        <elasticity young="1e5" poisson="0.2" damping="0.001"
                    thickness="0.002" elastic2d="both"/>
      </flexcomp>
      <body name="box_body" pos="0 0 0.028">
        <freejoint/>
        <geom name="dyn_box" type="box" size="0.05 0.05 0.02" mass="0.05"
              condim="1"/>
      </body>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  int floor_id = mj_name2id(m.get(), mjOBJ_GEOM, "floor");
  int box_id = mj_name2id(m.get(), mjOBJ_GEOM, "dyn_box");

  mj_forward(m.get(), d.get());
  int floor_con = 0;
  int box_con = 0;
  for (int i = 0; i < d->ncon; i++) {
    const mjContact& c = d->contact[i];
    if (c.geom[0] == floor_id || c.geom[1] == floor_id) floor_con++;
    if (c.geom[0] == box_id || c.geom[1] == box_id) box_con++;
  }
  EXPECT_EQ(floor_con, 0);
  EXPECT_EQ(box_con, 9);

  for (int step = 0; step < 5; step++) {
    mj_step(m.get(), d.get());
  }
  EXPECT_FALSE(d->warning[mjWARN_BADQACC].number);
  for (int i = 0; i < d->ncon; i++) {
    EXPECT_NE(d->contact[i].geom[0], floor_id);
    EXPECT_NE(d->contact[i].geom[1], floor_id);
  }
  EXPECT_GT(d->nefc, 0);
}

TEST_F(MjCollisionTest, HFieldRigidFlexDedup) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <size memory="64M"/>
    <asset>
      <hfield name="hf" nrow="33" ncol="33" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body name="flex_body" pos="0 0 0.005">
        <freejoint/>
        <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <flexcomp name="rigid" type="grid" count="25 25 1"
                  spacing="0.06 0.06 0.06" dim="2" radius="0.01" rigid="true">
          <contact selfcollide="none"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // Reducible rigid flex on a multi-cell flat hfield: dedup runs in O(n) per
  // element run, caps to mjMAXCONPAIR, and keeps clean upward contacts with no
  // per-element duplicates.
  ASSERT_GT(d->ncon, 0);
  EXPECT_LE(d->ncon, mjMAXCONPAIR);
  for (int i = 0; i < d->ncon; ++i) {
    EXPECT_GT(d->contact[i].frame[2], 0.99);
    EXPECT_NEAR(d->contact[i].dist, -0.005, MjTol(1e-5, 1e-4));
    for (int j = i + 1; j < d->ncon; ++j) {
      if (d->contact[i].elem[1] == d->contact[j].elem[1]) {
        mjtNum diff[3];
        mju_sub3(diff, d->contact[i].pos, d->contact[j].pos);
        EXPECT_GT(mju_norm3(diff), 1e-4);
      }
    }
  }
}

// Verify O(N) uniform spatial hash matches brute-force O(N^2) across negative
// coordinates, large coordinates, dense stacks, and exact boundary distances.
TEST_F(MjCollisionTest, SpatialHashExactParityWithBruteForce) {
  char error[1024];
  MjModelPtr m = LoadModelFromString("<mujoco/>", error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d.get(), NotNull());

  auto collect_pair = [](int i, int j, mjtNum /*d2*/, void* ctx) {
    auto* out = static_cast<std::vector<std::pair<int, int>>*>(ctx);
    out->emplace_back(i, j);
  };

  auto check_parity = [&](const std::vector<mjtNum>& pos, mjtNum cutoff) {
    const int n = static_cast<int>(pos.size()) / 3;
    std::vector<std::pair<int, int>> expected_self;
    std::vector<std::pair<int, int>> expected_cross;
    const mjtNum r2 = cutoff * cutoff;
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j < n; ++j) {
        mjtNum dx = pos[3 * j + 0] - pos[3 * i + 0];
        mjtNum dy = pos[3 * j + 1] - pos[3 * i + 1];
        mjtNum dz = pos[3 * j + 2] - pos[3 * i + 2];
        if (dx * dx + dy * dy + dz * dz <= r2) {
          expected_cross.emplace_back(i, j);
          if (i < j) {
            expected_self.emplace_back(i, j);
          }
        }
      }
    }

    size_t pstack_before = d->pstack;
    mj_markStack(d.get());
    mjSpatialHash hash;
    mj_spatialHashBuild(d.get(), &hash, pos.data(), n, cutoff);

    std::vector<std::pair<int, int>> actual_self;
    mj_spatialHashPairs(&hash, cutoff, collect_pair, &actual_self);
    std::sort(actual_self.begin(), actual_self.end());

    std::vector<std::pair<int, int>> actual_cross;
    mj_spatialHashQueryPairs(&hash, pos.data(), n, cutoff, collect_pair,
                             &actual_cross);
    std::sort(actual_cross.begin(), actual_cross.end());

    mj_freeStack(d.get());
    EXPECT_EQ(d->pstack, pstack_before);
    EXPECT_EQ(actual_self, expected_self);
    EXPECT_EQ(actual_cross, expected_cross);
  };

  // 1. Exact boundary distance (2*radius + margin) straddling 0 & negative
  // coords.
  const mjtNum cutoff = static_cast<mjtNum>(0.025);
  {
    const mjtNum eps = static_cast<mjtNum>(1e-6);
    std::vector<mjtNum> pos = {
        -eps,
        0,
        0,
        cutoff - eps,
        0,
        0,
        cutoff,
        0,
        0,
        static_cast<mjtNum>(-2.0) * cutoff,
        0,
        0,
        static_cast<mjtNum>(-1.0) * cutoff,
        0,
        0,
        0,
        cutoff,
        0,
        0,
        0,
        -cutoff,
        static_cast<mjtNum>(0.5) * cutoff,
        static_cast<mjtNum>(0.5) * cutoff,
        0,
    };
    check_parity(pos, cutoff);
  }

  // 2. Large coordinate offset (both positive and negative).
  {
    const mjtNum shift = static_cast<mjtNum>(1e4);
    std::vector<mjtNum> pos;
    uint32_t seed = 12345u;
    auto next_u = [&]() -> mjtNum {
      seed = seed * 1664525u + 1013904223u;
      return static_cast<mjtNum>((seed >> 8) & 0xFFFF) /
             static_cast<mjtNum>(0xFFFF);
    };
    for (int i = 0; i < 80; ++i) {
      pos.push_back(shift + (next_u() - static_cast<mjtNum>(0.5)) *
                                static_cast<mjtNum>(0.15));
      pos.push_back(-shift + (next_u() - static_cast<mjtNum>(0.5)) *
                                 static_cast<mjtNum>(0.15));
      pos.push_back(shift + (next_u() - static_cast<mjtNum>(0.5)) *
                                static_cast<mjtNum>(0.15));
    }
    check_parity(pos, cutoff);
  }

  // 3. Dense stack (> 40 points in one cell) + sparse outliers.
  {
    std::vector<mjtNum> pos;
    for (int i = 0; i < 45; ++i) {
      pos.push_back(static_cast<mjtNum>(1e-4 * (i % 5)));
      pos.push_back(static_cast<mjtNum>(1e-4 * ((i / 5) % 5)));
      pos.push_back(static_cast<mjtNum>(1e-4 * (i / 25)));
    }
    for (int i = 0; i < 10; ++i) {
      pos.push_back(static_cast<mjtNum>(10.0 * (i - 5)));
      pos.push_back(static_cast<mjtNum>(-20.0 * i));
      pos.push_back(static_cast<mjtNum>(5.0 * i));
    }
    check_parity(pos, cutoff);
  }

  // 4. Empty / non-positive cell size leaves hash empty with zero pairs.
  {
    const std::vector<mjtNum> pos = {0, 0, 0, 1, 0, 0};
    mjSpatialHash bad_hash;
    mj_markStack(d.get());
    mj_spatialHashBuild(d.get(), &bad_hash, pos.data(), 2, 0);
    EXPECT_EQ(bad_hash.npoint, 0);
    std::vector<std::pair<int, int>> pairs;
    mj_spatialHashPairs(&bad_hash, 1, collect_pair, &pairs);
    mj_spatialHashQueryPairs(&bad_hash, pos.data(), 2, 1, collect_pair, &pairs);
    EXPECT_TRUE(pairs.empty());
    mj_freeStack(d.get());
  }

  // 5. Non-finite point 0 does not poison hash origin for finite neighbors.
  {
    const mjtNum nan_val = std::numeric_limits<mjtNum>::quiet_NaN();
    const std::vector<mjtNum> pos = {
        nan_val, 0, 0, 0, 0, 0, static_cast<mjtNum>(0.01), 0, 0};
    mjSpatialHash hash;
    mj_markStack(d.get());
    mj_spatialHashBuild(d.get(), &hash, pos.data(), 3, cutoff);
    std::vector<std::pair<int, int>> pairs;
    mj_spatialHashPairs(&hash, cutoff, collect_pair, &pairs);
    EXPECT_EQ(pairs, (std::vector<std::pair<int, int>>{{1, 2}}));
    mj_freeStack(d.get());
  }
}

// Verify dim=0 self-collision modes (auto=spatial hash, narrow=brute-force,
// bvh, sap) produce identical contacts, and selfcollide="none" yields 0.
TEST_F(MjCollisionTest, FlexDim0SelfCollisionParity) {
  auto make_xml = [](const char* mode) {
    std::string xml = R"(
    <mujoco>
      <worldbody>
        <flexcomp name="pts" type="direct" dim="0" radius="0.02"
                  point="-0.03 0 0   0 0 0   0.035 0 0   0.035 0.03 0
                         -0.03 -0.025 0   0.2 0.2 0.2   0.21 0.2 0.2
                         -0.5 -0.5 -0.5  -0.5 -0.5 -0.535">
          <contact selfcollide=")";
    xml += mode;
    xml += R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    return xml;
  };

  struct ConSig {
    int e1, e2;
    mjtNum dist;
    mjtNum pos[3];
    mjtNum nrm[3];
  };
  auto run_mode = [&](const char* mode) {
    char error[1024];
    std::string xml = make_xml(mode);
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_fwdPosition(m.get(), d.get());
    std::vector<ConSig> out;
    for (int i = 0; i < d->ncon; ++i) {
      const mjContact& c = d->contact[i];
      ConSig s;
      s.e1 = c.elem[0];
      s.e2 = c.elem[1];
      s.dist = c.dist;
      mju_copy3(s.pos, c.pos);
      mju_copy3(s.nrm, c.frame);
      if (s.e1 > s.e2) {
        std::swap(s.e1, s.e2);
        mju_scl3(s.nrm, s.nrm, -1);
      }
      out.push_back(s);
    }
    return out;
  };

  auto c_none = run_mode("none");
  EXPECT_TRUE(c_none.empty());

  auto c_narrow = run_mode("narrow");
  auto c_auto = run_mode("auto");
  auto c_bvh = run_mode("bvh");
  auto c_sap = run_mode("sap");

  ASSERT_GT(c_narrow.size(), 0u);
  // Spatial hash (auto) must match brute-force (narrow) in exact order &
  // values.
  ASSERT_EQ(c_auto.size(), c_narrow.size());
  for (size_t i = 0; i < c_narrow.size(); ++i) {
    EXPECT_EQ(c_auto[i].e1, c_narrow[i].e1);
    EXPECT_EQ(c_auto[i].e2, c_narrow[i].e2);
    EXPECT_NEAR(c_auto[i].dist, c_narrow[i].dist, MjTol(1e-12, 1e-6));
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(c_auto[i].pos[k], c_narrow[i].pos[k], MjTol(1e-12, 1e-6));
      EXPECT_NEAR(c_auto[i].nrm[k], c_narrow[i].nrm[k], MjTol(1e-12, 1e-6));
    }
  }

  // BVH and SAP must match the same contact set.
  auto sort_sig = [](std::vector<ConSig>& v) {
    std::sort(v.begin(), v.end(), [](const ConSig& a, const ConSig& b) {
      return std::tie(a.e1, a.e2) < std::tie(b.e1, b.e2);
    });
  };
  sort_sig(c_bvh);
  sort_sig(c_sap);
  ASSERT_EQ(c_bvh.size(), c_narrow.size());
  ASSERT_EQ(c_sap.size(), c_narrow.size());
  for (size_t i = 0; i < c_narrow.size(); ++i) {
    EXPECT_EQ(c_bvh[i].e1, c_narrow[i].e1);
    EXPECT_EQ(c_bvh[i].e2, c_narrow[i].e2);
    EXPECT_EQ(c_sap[i].e1, c_narrow[i].e1);
    EXPECT_EQ(c_sap[i].e2, c_narrow[i].e2);
  }
}

// Verify dim=0 particles collide accurately with plane, primitives, convex
// mesh, and other flexes (dim=0, 1, 2, 3).
TEST_F(MjCollisionTest, FlexDim0GeomAndCrossFlexCollisions) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube"
            vertex="-0.05 -0.05 -0.05  0.05 -0.05 -0.05
                    -0.05  0.05 -0.05  0.05  0.05 -0.05
                    -0.05 -0.05  0.05  0.05 -0.05  0.05
                    -0.05  0.05  0.05  0.05  0.05  0.05"/>
    </asset>
    <worldbody>
      <!-- 1. Plane at z=0 -->
      <geom name="plane" type="plane" size="5 5 0.01"/>
      <flexcomp name="p_plane" type="direct" dim="0" radius="0.02"
                point="0 0 0.015"/>

      <!-- 2. Box at (1, 0, 0.5) half-size 0.05 -> top at z=0.55 -->
      <geom name="box" type="box" size="0.05 0.05 0.05" pos="1 0 0.5"/>
      <flexcomp name="p_box" type="direct" dim="0" radius="0.02"
                point="1 0 0.565"/>

      <!-- 3. Cylinder at (2, 0, 0.5) r=0.05 h=0.05 -> top at z=0.55 -->
      <geom name="cyl" type="cylinder" size="0.05 0.05" pos="2 0 0.5"/>
      <flexcomp name="p_cyl" type="direct" dim="0" radius="0.02"
                point="2 0 0.565"/>

      <!-- 4. Sphere at (3, 0, 0.5) r=0.05 -> top at z=0.55 -->
      <geom name="sph" type="sphere" size="0.05" pos="3 0 0.5"/>
      <flexcomp name="p_sph" type="direct" dim="0" radius="0.02"
                point="3 0 0.565"/>

      <!-- 5. Capsule at (4, 0, 0.5) r=0.03 half-len=0.04 -> top at z=0.57 -->
      <geom name="cap" type="capsule" size="0.03 0.04" pos="4 0 0.5"/>
      <flexcomp name="p_cap" type="direct" dim="0" radius="0.02"
                point="4 0 0.585"/>

      <!-- 6. Convex mesh cube at (5, 0, 0.5) -> top at z=0.55 -->
      <geom name="meshg" type="mesh" mesh="cube" pos="5 0 0.5"/>
      <flexcomp name="p_mesh" type="direct" dim="0" radius="0.02"
                point="5 0 0.565"/>

      <!-- 7. Cross-flex dim=0 vs dim=0 with margin -->
      <flexcomp name="p_a" type="direct" dim="0" radius="0.02"
                point="6 0 0.5">
        <contact margin="0.005"/>
      </flexcomp>
      <flexcomp name="p_b" type="direct" dim="0" radius="0.02"
                point="6 0 0.542">
        <contact margin="0.005"/>
      </flexcomp>

      <!-- 8. Cross-flex dim=0 vs dim=1 rod -->
      <flexcomp name="rod" type="grid" dim="1" count="3 1 1"
                spacing="0.05 0.05 0.05" radius="0.01" pos="7 0 0.5"
                rigid="true"/>
      <flexcomp name="p_rod" type="direct" dim="0" radius="0.02"
                point="7 0 0.525"/>

      <!-- 9. Cross-flex dim=0 vs dim=2 triangle -->
      <flexcomp name="sheet" type="grid" dim="2" count="2 2 1"
                spacing="0.1 0.1 0.1" radius="0.01" pos="8 0 0.5"
                rigid="true"/>
      <flexcomp name="p_sheet" type="direct" dim="0" radius="0.02"
                point="8 0 0.525"/>

      <!-- 10. Cross-flex dim=0 vs dim=3 tetrahedron -->
      <flexcomp name="solid" type="grid" dim="3" count="2 2 2"
                spacing="0.1 0.1 0.1" radius="0.01" pos="9 0 0.5"
                rigid="true"/>
      <flexcomp name="p_solid" type="direct" dim="0" radius="0.02"
                point="9 0 0.575"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_fwdPosition(m.get(), d.get());

  auto find_geom_flex = [&](const char* gname,
                            const char* fname) -> const mjContact* {
    int g = mj_name2id(m.get(), mjOBJ_GEOM, gname);
    int f = mj_name2id(m.get(), mjOBJ_FLEX, fname);
    for (int i = 0; i < d->ncon; ++i) {
      if (d->contact[i].geom[0] == g && d->contact[i].flex[1] == f) {
        return &d->contact[i];
      }
    }
    return nullptr;
  };
  auto find_flex_flex = [&](const char* f1name,
                            const char* f2name) -> const mjContact* {
    int f1 = mj_name2id(m.get(), mjOBJ_FLEX, f1name);
    int f2 = mj_name2id(m.get(), mjOBJ_FLEX, f2name);
    for (int i = 0; i < d->ncon; ++i) {
      if ((d->contact[i].flex[0] == f1 && d->contact[i].flex[1] == f2) ||
          (d->contact[i].flex[0] == f2 && d->contact[i].flex[1] == f1)) {
        return &d->contact[i];
      }
    }
    return nullptr;
  };

  const mjtNum tol = MjTol(1e-5, 1e-4);
  for (const auto& [gname, fname] :
       std::vector<std::pair<const char*, const char*>>{
           {"plane", "p_plane"},
           {"box", "p_box"},
           {"cyl", "p_cyl"},
           {"sph", "p_sph"},
           {"cap", "p_cap"},
           {"meshg", "p_mesh"},
       }) {
    const mjContact* c = find_geom_flex(gname, fname);
    ASSERT_THAT(c, NotNull()) << gname << " vs " << fname;
    EXPECT_NEAR(c->dist, -0.005, tol) << gname;
    // Normal must point +z (from geom to particle above it).
    EXPECT_NEAR(c->frame[2], 1.0, tol) << gname;
  }

  // dim=0 vs dim=0 with margin (center dist=0.042, r1+r2=0.04, margin=0.01 ->
  // dist=+0.002).
  {
    const mjContact* c = find_flex_flex("p_a", "p_b");
    ASSERT_THAT(c, NotNull());
    EXPECT_NEAR(c->dist, 0.002, tol);
    EXPECT_NEAR(std::abs(c->frame[2]), 1.0, tol);
  }

  // dim=0 vs dim=1, dim=2, dim=3.
  for (const auto& [f1, f2] : std::vector<std::pair<const char*, const char*>>{
           {"rod", "p_rod"},
           {"sheet", "p_sheet"},
           {"solid", "p_solid"},
       }) {
    const mjContact* c = find_flex_flex(f1, f2);
    ASSERT_THAT(c, NotNull()) << f1 << " vs " << f2;
    EXPECT_NEAR(c->dist, -0.005, tol) << f1 << " vs " << f2;
  }
}

// Verify broadphase pair buffer scales with collidable bodyflexes rather than
// total bodies (avoiding O(N^2) stack usage on geom-less flex vertex bodies),
// and handles multiple always-colliding bodies without overflowing.
TEST_F(MjCollisionTest, BroadphaseSkipsNonCollidableBodies) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.1"/>
      <body name="lid" mocap="true" pos="0 0 0.5" euler="180 0 0">
        <geom name="lid_plane" type="plane" size="2 2 0.1"/>
      </body>
      <body name="ball" pos="0.5 0 0.04">
        <freejoint/>
        <geom name="ball_geom" type="sphere" size="0.05"/>
      </body>
      <flexcomp name="pts" type="grid" dim="0" count="10 10 10"
                spacing="0.02 0.02 0.02" radius="0.008" pos="0 0 0.2">
        <contact selfcollide="auto"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_GT(m->nbody, 1000);
  MjDataPtr d = MakeData(m);
  mj_fwdPosition(m.get(), d.get());
  // Only 4 collidable bodyflexes (world, lid, ball, flex) -> broadphase stack
  // is O(N) tiny rather than 4 * nbody*(nbody-1)/2 (~2 MB).
  EXPECT_LT(d->maxuse_stack, 512 * 1024);
  // Ball touches floor despite two always-colliding plane bodies.
  EXPECT_EQ(d->ncon, 1);
}

// Verify dim=0 flex_adhesion sets flg_adhesion, scales stress by pi*r^2,
// follows mj_contactParam priority/sum mixing, and leaves non-IPC dim>=1 alone.
TEST_F(MjCollisionTest, FlexDim0AdhesionParamsAndMixing) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <!-- Self-collision: 2 * 100 * pi * 0.02^2 -->
      <flexcomp name="self" type="direct" dim="0" radius="0.02"
                point="0 0 0  0.03 0 0">
        <contact selfcollide="auto" adhesion="100" condim="3"/>
      </flexcomp>

      <!-- Equal-priority cross-flex dim=0 vs dim=0 -->
      <flexcomp name="a" type="direct" dim="0" radius="0.02" point="1 0 0">
        <contact adhesion="100" priority="1"/>
      </flexcomp>
      <flexcomp name="b" type="direct" dim="0" radius="0.03" point="1.04 0 0">
        <contact adhesion="200" priority="1"/>
      </flexcomp>

      <!-- Priority override cross-flex: hi (priority=2) wins over lo -->
      <flexcomp name="hi" type="direct" dim="0" radius="0.02" point="2 0 0">
        <contact adhesion="50" priority="2"/>
      </flexcomp>
      <flexcomp name="lo" type="direct" dim="0" radius="0.03" point="2.04 0 0">
        <contact adhesion="500" priority="1"/>
      </flexcomp>

      <!-- Equal-priority geom (N) + dim=0 flex (N/m^2 * pi * r^2) -->
      <geom name="g_eq" type="sphere" size="0.05" pos="3 0 0"
            adhesion="0.25" priority="1"/>
      <flexcomp name="p_geq" type="direct" dim="0" radius="0.02"
                point="3.06 0 0">
        <contact adhesion="100" priority="1"/>
      </flexcomp>

      <!-- Higher-priority non-stick geom disables adhesion -->
      <geom name="g_ns" type="sphere" size="0.05" pos="4 0 0"
            adhesion="0" priority="3"/>
      <flexcomp name="p_gns" type="direct" dim="0" radius="0.02"
                point="4.06 0 0">
        <contact adhesion="100" priority="1"/>
      </flexcomp>

      <!-- dim=0 vs non-IPC dim=2: only dim=0 contributes -->
      <flexcomp name="tri" type="direct" dim="2" radius="0.01"
                point="5 -0.1 0  5.1 0.1 0  4.9 0.1 0" element="0 1 2">
        <contact adhesion="999"/>
      </flexcomp>
      <flexcomp name="p_tri" type="direct" dim="0" radius="0.02"
                point="5 0 0.02">
        <contact adhesion="150"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_EQ(m->flg_adhesion, 1);

  MjDataPtr d = MakeData(m);
  mj_fwdPosition(m.get(), d.get());

  auto fid = [&](const char* name) {
    return mj_name2id(m.get(), mjOBJ_FLEX, name);
  };
  auto gid = [&](const char* name) {
    return mj_name2id(m.get(), mjOBJ_GEOM, name);
  };
  auto find_ff = [&](int f1, int f2) -> const mjContact* {
    for (int i = 0; i < d->ncon; ++i) {
      const mjContact& c = d->contact[i];
      if ((c.flex[0] == f1 && c.flex[1] == f2) ||
          (c.flex[0] == f2 && c.flex[1] == f1)) {
        return &c;
      }
    }
    return nullptr;
  };
  auto find_gf = [&](int g, int f) -> const mjContact* {
    for (int i = 0; i < d->ncon; ++i) {
      const mjContact& c = d->contact[i];
      if (c.geom[0] == g && c.flex[1] == f) return &c;
    }
    return nullptr;
  };

  const mjtNum tol = MjTol(1e-12, 1e-6);
  const mjtNum f02 = mjPI * 0.02 * 0.02;
  const mjtNum f03 = mjPI * 0.03 * 0.03;

  const mjContact* c_self = find_ff(fid("self"), fid("self"));
  ASSERT_THAT(c_self, NotNull());
  EXPECT_NEAR(c_self->adhesion, 2 * 100 * f02, tol);
  EXPECT_EQ(c_self->dim, 3);

  const mjContact* c_ab = find_ff(fid("a"), fid("b"));
  ASSERT_THAT(c_ab, NotNull());
  EXPECT_NEAR(c_ab->adhesion, 100 * f02 + 200 * f03, tol);

  const mjContact* c_hl = find_ff(fid("hi"), fid("lo"));
  ASSERT_THAT(c_hl, NotNull());
  EXPECT_NEAR(c_hl->adhesion, 50 * f02, tol);

  const mjContact* c_geq = find_gf(gid("g_eq"), fid("p_geq"));
  ASSERT_THAT(c_geq, NotNull());
  EXPECT_NEAR(c_geq->adhesion, 0.25 + 100 * f02, tol);

  const mjContact* c_gns = find_gf(gid("g_ns"), fid("p_gns"));
  ASSERT_THAT(c_gns, NotNull());
  EXPECT_EQ(c_gns->adhesion, 0);

  const mjContact* c_tri = find_ff(fid("tri"), fid("p_tri"));
  ASSERT_THAT(c_tri, NotNull());
  EXPECT_NEAR(c_tri->adhesion, 150 * f02, tol);

  // Non-IPC dim=2 flex alone must not set flg_adhesion or emit adhesion.
  static constexpr char kDim2Only[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <flexcomp name="tri" type="direct" dim="2" radius="0.02"
                point="-0.1 0 0.01  0.1 0 0.01  0 0.1 0.01" element="0 1 2">
        <contact adhesion="500"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m2 = LoadModelFromString(kDim2Only, error, sizeof(error));
  ASSERT_THAT(m2.get(), NotNull()) << error;
  EXPECT_EQ(m2->flg_adhesion, 0);
  MjDataPtr d2 = MakeData(m2);
  mj_fwdPosition(m2.get(), d2.get());
  ASSERT_GT(d2->ncon, 0);
  for (int i = 0; i < d2->ncon; ++i) {
    EXPECT_EQ(d2->contact[i].adhesion, 0);
  }
}

// Verify dim=0 self-collision honors both margin and gap across all 4
// selfcollide modes: adhesive in-gap contacts stay active with dim=1, while dry
// in-gap contacts are detected as excluded (exclude=1) and positive margin
// sets includemargin=2*margin.
TEST_F(MjCollisionTest, FlexDim0AdhesionSelfGapAndModes) {
  auto make_xml = [](const char* mode, const char* margin, const char* gap,
                     const char* adhesion) {
    // r = 0.02 -> 2*r = 0.04.
    // Pair (0,1): spacing 0.035 -> dist = -0.005 (penetrating).
    // Pair (2,3): spacing 0.044 -> dist = +0.004.
    // Pair (4,5): spacing 0.055 -> dist = +0.015.
    std::string xml = R"(
    <mujoco>
      <worldbody>
        <flexcomp name="pts" type="direct" dim="0" radius="0.02"
                  point="0 0 0     0.035 0 0
                         1 0 0     1.044 0 0
                         2 0 0     2.055 0 0">
          <contact selfcollide=")";
    xml += mode;
    xml += R"(" condim="3" margin=")";
    xml += margin;
    xml += R"(" gap=")";
    xml += gap;
    xml += R"(" adhesion=")";
    xml += adhesion;
    xml += R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    return xml;
  };

  const mjtNum expected_adh = 2 * 250 * mjPI * 0.02 * 0.02;
  const mjtNum tol = MjTol(1e-12, 1e-6);
  for (const char* mode : {"auto", "narrow", "bvh", "sap"}) {
    char error[1024];
    // Adhesive with margin=0, gap=0.005 -> cutoff 2*gap = 0.01.
    std::string wet_xml = make_xml(mode, "0", "0.005", "250");
    MjModelPtr mw = LoadModelFromString(wet_xml.c_str(), error, sizeof(error));
    ASSERT_THAT(mw.get(), NotNull()) << mode << ": " << error;
    EXPECT_EQ(mw->flg_adhesion, 1);
    MjDataPtr dw = MakeData(mw);
    mj_fwdPosition(mw.get(), dw.get());
    ASSERT_EQ(dw->ncon, 2) << mode;

    bool saw_pen = false, saw_gap = false;
    for (int i = 0; i < dw->ncon; ++i) {
      const mjContact& c = dw->contact[i];
      int e1 = std::min(c.elem[0], c.elem[1]);
      int e2 = std::max(c.elem[0], c.elem[1]);
      EXPECT_EQ(c.includemargin, 0) << mode;
      EXPECT_EQ(c.exclude, 0) << mode;
      EXPECT_NEAR(c.adhesion, expected_adh, tol) << mode;
      if (e1 == 0 && e2 == 1) {
        saw_pen = true;
        EXPECT_NEAR(c.dist, -0.005, tol) << mode;
        EXPECT_EQ(c.dim, 3) << mode;
      } else if (e1 == 2 && e2 == 3) {
        saw_gap = true;
        EXPECT_NEAR(c.dist, 0.004, tol) << mode;
        EXPECT_EQ(c.dim, 1) << mode;
      }
    }
    EXPECT_TRUE(saw_pen && saw_gap) << mode;

    // Dry with margin=0, gap=0.005 -> in-gap pair (2,3) detected as excluded.
    std::string dry_xml = make_xml(mode, "0", "0.005", "0");
    MjModelPtr md = LoadModelFromString(dry_xml.c_str(), error, sizeof(error));
    ASSERT_THAT(md.get(), NotNull()) << mode << ": " << error;
    EXPECT_EQ(md->flg_adhesion, 0);
    MjDataPtr dd = MakeData(md);
    mj_fwdPosition(md.get(), dd.get());
    ASSERT_EQ(dd->ncon, 2) << mode;
    for (int i = 0; i < dd->ncon; ++i) {
      const mjContact& c = dd->contact[i];
      int e1 = std::min(c.elem[0], c.elem[1]);
      EXPECT_EQ(c.includemargin, 0) << mode;
      EXPECT_EQ(c.adhesion, 0) << mode;
      EXPECT_EQ(c.exclude, (e1 == 2) ? 1 : 0) << mode;
    }

    // Dry with margin=0.003, gap=0.003 -> includemargin=0.006, cutoff=0.012:
    // pair (2,3) at dist=0.004 is active (exclude=0), pair (4,5) outside.
    std::string margin_xml = make_xml(mode, "0.003", "0.003", "0");
    MjModelPtr mm =
        LoadModelFromString(margin_xml.c_str(), error, sizeof(error));
    ASSERT_THAT(mm.get(), NotNull()) << mode << ": " << error;
    MjDataPtr dm = MakeData(mm);
    mj_fwdPosition(mm.get(), dm.get());
    ASSERT_EQ(dm->ncon, 2) << mode;
    for (int i = 0; i < dm->ncon; ++i) {
      EXPECT_NEAR(dm->contact[i].includemargin, 0.006, tol) << mode;
      EXPECT_EQ(dm->contact[i].exclude, 0) << mode;
      EXPECT_EQ(dm->contact[i].dim, 3) << mode;
    }
  }
}

// Verify qfrc_adhesion (dense vs sparse, disableflag), mj_contactForce, and
// physical suspension of a cohesive particle against gravity.
TEST_F(MjCollisionTest, FlexDim0AdhesionForcesAndHold) {
  auto make_pair_xml = [](const char* jacobian, const char* adhesion) {
    // 2 particles, total mass 0.02 -> 0.01 kg each (weight ~0.0981 N).
    // Particle 0 is pinned at origin; particle 1 hangs in-gap below it:
    // r = 0.02, gap = 0.005, z1 = -0.044 -> dist = +0.004 < 2*gap = 0.01.
    // With adhesion = 200 N/m^2: a = 2 * 200 * pi * 0.02^2 ~ 0.5027 N > mg.
    std::string xml = R"(
    <mujoco>
      <option timestep="0.001" gravity="0 0 -9.81" jacobian=")";
    xml += jacobian;
    xml += R"("/>
      <worldbody>
        <flexcomp name="pts" type="direct" dim="0" radius="0.02" mass="0.02"
                  point="0 0 0  0 0 -0.044">
          <pin id="0"/>
          <contact selfcollide="auto" gap="0.005" adhesion=")";
    xml += adhesion;
    xml += R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    return xml;
  };

  const mjtNum expected_adh = 2 * 200 * mjPI * 0.02 * 0.02;
  const mjtNum tol = MjTol(1e-10, 1e-5);
  mjtNum qfrc_dense[3] = {0, 0, 0};
  for (const char* jac : {"dense", "sparse"}) {
    char error[1024];
    std::string xml = make_pair_xml(jac, "200");
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << jac << ": " << error;
    ASSERT_EQ(m->nv, 3);
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, 1) << jac;
    EXPECT_EQ(d->contact[0].dim, 1) << jac;
    EXPECT_NEAR(d->qfrc_adhesion[0], 0, tol) << jac;
    EXPECT_NEAR(d->qfrc_adhesion[1], 0, tol) << jac;
    // Normal points from particle 0 to particle 1 (-z), so adhesion pulls +z.
    EXPECT_NEAR(d->qfrc_adhesion[2], expected_adh, tol) << jac;
    if (std::string(jac) == "dense") {
      mju_copy3(qfrc_dense, d->qfrc_adhesion);
    } else {
      for (int k = 0; k < 3; ++k) {
        EXPECT_NEAR(d->qfrc_adhesion[k], qfrc_dense[k], tol);
      }
    }

    // Disabling contacts clears qfrc_adhesion.
    m->opt.disableflags |= mjDSBL_CONTACT;
    mj_forward(m.get(), d.get());
    EXPECT_EQ(d->qfrc_adhesion[2], 0) << jac;
  }

  // Step wet vs dry under gravity: wet stays attached and carries tension.
  char error[1024];
  std::string wet_xml = make_pair_xml("dense", "200");
  MjModelPtr mw = LoadModelFromString(wet_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(mw.get(), NotNull()) << error;
  MjDataPtr dw = MakeData(mw);
  for (int step = 0; step < 200; ++step) {
    mj_step(mw.get(), dw.get());
  }
  mj_forward(mw.get(), dw.get());
  ASSERT_EQ(dw->ncon, 1);
  mjtNum cforce[6] = {0};
  mj_contactForce(mw.get(), dw.get(), 0, cforce);
  EXPECT_LT(cforce[0], -0.05);  // tensile normal force holding particle weight
  EXPECT_GT(dw->flexvert_xpos[5], -0.05);  // stays attached near z = -0.04

  std::string dry_xml = make_pair_xml("dense", "0");
  MjModelPtr md = LoadModelFromString(dry_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(md.get(), NotNull()) << error;
  MjDataPtr dd = MakeData(md);
  for (int step = 0; step < 200; ++step) {
    mj_step(md.get(), dd.get());
  }
  EXPECT_LT(dd->flexvert_xpos[5], -0.2);  // falls freely under gravity
}

TEST_F(MjCollisionTest, FilterPreContactsTieBreak) {
  // Flat box on a flat regular heightfield cut to mjMAXCONPAIR contacts:
  // tiny rounding-level horizontal shifts must not flip the selected contact
  // set or cause discontinuous qacc jumps.
  static constexpr char kXml[] = R"(
  <mujoco>
    <size memory="20M"/>
    <asset>
      <hfield name="hf" nrow="31" ncol="31" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body name="box" pos="0.0031 0.0047 0.0499" euler="0 0 17">
        <freejoint/>
        <geom name="b" type="box" size="0.2 0.2 0.05" density="500"/>
      </body>
    </worldbody>
  </mujoco>)";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, mjMAXCONPAIR);

  std::vector<mjtNum> base_qpos(d->qpos, d->qpos + m->nq);
  std::vector<mjtNum> base_qacc(d->qacc, d->qacc + m->nv);
  std::vector<mjtNum> base_pos(3 * d->ncon);
  for (int i = 0; i < d->ncon; ++i) {
    mju_copy3(base_pos.data() + 3 * i, d->contact[i].pos);
  }

  const mjtNum dl = MjEps(1e-10, 1e-6);
  for (int sgn : {-1, 1}) {
    mj_resetData(m.get(), d.get());
    mju_copy(d->qpos, base_qpos.data(), m->nq);
    d->qpos[0] += sgn * dl;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ncon, mjMAXCONPAIR);
    mjtNum max_pos_diff = 0;
    for (int i = 0; i < d->ncon; ++i) {
      max_pos_diff = mju_max(
          max_pos_diff, mju_dist3(d->contact[i].pos, base_pos.data() + 3 * i));
    }
    EXPECT_LE(max_pos_diff, MjTol(1e-8, 1e-4));
    mjtNum max_qacc_diff = 0;
    for (int i = 0; i < m->nv; ++i) {
      max_qacc_diff =
          mju_max(max_qacc_diff, mju_abs(d->qacc[i] - base_qacc[i]));
    }
    EXPECT_LE(max_qacc_diff, MjTol(1e-5, 1e-2));
  }

  // Verify far world coordinates preserve exact tie-breaking invariance.
  static constexpr char kFarXml[] = R"(
  <mujoco>
    <size memory="20M"/>
    <asset>
      <hfield name="hf" nrow="31" ncol="31" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf" pos="100 -50 10"/>
      <body name="box" pos="100.0031 -49.9953 10.0499">
        <freejoint/>
        <geom name="b" type="box" size="0.2 0.2 0.05" density="500"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr mf = LoadModelFromString(kFarXml, error, sizeof(error));
  ASSERT_THAT(mf.get(), NotNull()) << error;
  MjDataPtr df = MakeData(mf);
  mj_forward(mf.get(), df.get());
  ASSERT_EQ(df->ncon, mjMAXCONPAIR);
  std::vector<mjtNum> far_qpos(df->qpos, df->qpos + mf->nq);
  std::vector<mjtNum> far_pos(3 * df->ncon);
  for (int i = 0; i < df->ncon; ++i) {
    mju_copy3(far_pos.data() + 3 * i, df->contact[i].pos);
  }
  const mjtNum dl_far = MjEps(1e-10, 1e-5);
  mj_resetData(mf.get(), df.get());
  mju_copy(df->qpos, far_qpos.data(), mf->nq);
  df->qpos[0] += dl_far;
  mj_forward(mf.get(), df.get());
  ASSERT_EQ(df->ncon, mjMAXCONPAIR);
  for (int i = 0; i < df->ncon; ++i) {
    EXPECT_LE(mju_dist3(df->contact[i].pos, far_pos.data() + 3 * i),
              MjTol(1e-8, 1e-3));
  }

  // Verify tilted box still selects the genuinely deepest contact (no washout).
  static constexpr char kTiltXml[] = R"(
  <mujoco>
    <size memory="20M"/>
    <asset>
      <hfield name="hf" nrow="41" ncol="41" size="1 1 0.1 0.1"/>
    </asset>
    <worldbody>
      <geom name="terrain" type="hfield" hfield="hf"/>
      <body name="box" pos="0 0 0.047" euler="0 0.2 0">
        <freejoint/>
        <geom name="b" type="box" size="0.2 0.2 0.05"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr mt = LoadModelFromString(kTiltXml, error, sizeof(error));
  ASSERT_THAT(mt.get(), NotNull()) << error;
  MjDataPtr dt = MakeData(mt);
  mj_forward(mt.get(), dt.get());
  ASSERT_EQ(dt->ncon, mjMAXCONPAIR);
  mjtNum deepest_x = 0;
  mjtNum min_dist = mjMAXVAL;
  for (int i = 0; i < dt->ncon; ++i) {
    if (dt->contact[i].dist < min_dist) {
      min_dist = dt->contact[i].dist;
      deepest_x = dt->contact[i].pos[0];
    }
  }
  // +Y tilt pushes +X edge downward into the hfield.
  EXPECT_GT(deepest_x, 0.15);
}

}  // namespace
}  // namespace mujoco
