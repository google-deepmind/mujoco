// Copyright 2026 DeepMind Technologies Limited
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

// Tests for the IPC contact mode, engine/engine_ipc.c.
//
// Most tests exercise the geometry/barrier kernels directly (no stepping). The
// two behavioral tests take a single mj_step on a 3x3 cloth: one checks free
// fall, one checks the intersection-free guarantee (a fast cloth cannot tunnel
// a plane in one step).

#include "src/engine/engine_collision_continuous.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <sstream>
#include <string>
#include <thread>  // NOLINT(build/c++11)
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include <mujoco/mjtype.h>
#include "src/engine/engine_derivative.h"
#include "src/engine/engine_ipc.h"
#include "src/engine/engine_memory.h"
#include "src/engine/engine_metric.h"
#include "src/engine/engine_step.h"
#include "test/fixture.h"
#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace mujoco {
namespace {

// convenience shims over the MJAPI geometry kernels (pose taken from d, scratch
// dropped)
static mjtNum PtTri(const mjtNum* p, const mjtNum* a, const mjtNum* b,
                    const mjtNum* c) {
  mjtNum cp[3], w[3];
  return mjc_PtTri(p, a, b, c, cp, w);
}
static mjtNum SegSeg(const mjtNum* p1, const mjtNum* p2, const mjtNum* q1,
                     const mjtNum* q2) {
  mjtNum cp1[3], cp2[3], st[2];
  return mjc_SegSeg(p1, p2, q1, q2, cp1, cp2, st);
}
static mjtNum GeomDist(const mjModel* m, const mjData* d, int gi,
                       const mjtNum* x, mjtNum* n) {
  return mjc_GeomDist(m, d, gi, d->geom_xpos + 3 * gi, d->geom_xmat + 9 * gi, x,
                      n, 1e30);
}
static int GeomVerts(const mjModel* m, const mjData* d, int gi, mjtNum* out) {
  return mjc_GeomVerts(m, gi, d->geom_xpos + 3 * gi, d->geom_xmat + 9 * gi,
                       out);
}
static int GeomEdges(const mjModel* m, const mjData* d, int gi, mjtNum* out) {
  return mjc_GeomEdges(m, gi, d->geom_xpos + 3 * gi, d->geom_xmat + 9 * gi,
                       out);
}

using ::testing::HasSubstr;
using ::testing::NotNull;

class IpcTest : public MujocoTest {
 protected:
  void SetUp() override {
    MujocoTest::SetUp();
    ON_CALL(mock_warning_handler, Warn(HasSubstr("flag 'ipc' is deprecated")))
        .WillByDefault(::testing::Return());
  }
};

using PerFlexIpcTest = MujocoTest;

static mjModel* Load(const char* xml) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(model.get(), NotNull()) << error;
  return model.release();
}

//---------------------------------- element distances
//--------------------------------------------

// point-triangle distance: interior (perpendicular), edge region, vertex region
TEST_F(IpcTest, PointTriangleDistance) {
  mjtNum a[3] = {0, 0, 0}, b[3] = {1, 0, 0}, c[3] = {0, 1, 0};

  mjtNum p_above[3] = {0.2, 0.2, 0.5};  // over the interior
  EXPECT_NEAR(PtTri(p_above, a, b, c), 0.5, 1e-12);

  mjtNum p_edge[3] = {-1, 0.5, 0};  // nearest the x=0 edge
  EXPECT_NEAR(PtTri(p_edge, a, b, c), 1.0, 1e-12);

  mjtNum p_vert[3] = {-3, -4, 0};  // nearest vertex a
  EXPECT_NEAR(PtTri(p_vert, a, b, c), 5.0, 1e-12);

  mjtNum p_on[3] = {0.25, 0.25, 0};  // on the triangle
  EXPECT_NEAR(PtTri(p_on, a, b, c), 0.0, 1e-12);
}

// segment-segment distance: perpendicular crossing, collinear gap, parallel
// offset
TEST_F(IpcTest, SegmentSegmentDistance) {
  mjtNum p1[3] = {-1, 0, 0}, p2[3] = {1, 0, 0};

  mjtNum q1[3] = {0, -1, 0.3}, q2[3] = {0, 1, 0.3};  // perpendicular, 0.3 above
  EXPECT_NEAR(SegSeg(p1, p2, q1, q2), 0.3, MjTol(1e-12, 1e-6));

  mjtNum r1[3] = {2, 0, 0}, r2[3] = {3, 0, 0};  // collinear, gap 1
  EXPECT_NEAR(SegSeg(p1, p2, r1, r2), 1.0, 1e-12);

  mjtNum s1[3] = {-1, 0, 0.5}, s2[3] = {1, 0, 0.5};  // parallel, 0.5 above
  EXPECT_NEAR(SegSeg(p1, p2, s1, s2), 0.5, 1e-12);
}

//---------------------------------- geom distance
//------------------------------------------------

constexpr char kPrimitivesXml[] = R"(
<mujoco>
  <worldbody>
    <geom name="box" type="box" size="0.1 0.2 0.3" pos="0 0 0"/>
    <geom name="sphere" type="sphere" size="0.1" pos="1 0 0"/>
    <geom name="plane" type="plane" size="0 0 1" pos="0 0 -1"/>
  </worldbody>
</mujoco>
)";

TEST_F(IpcTest, GeomDistance) {
  mjModel* m = Load(kPrimitivesXml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);
  int box = mj_name2id(m, mjOBJ_GEOM, "box");
  int sphere = mj_name2id(m, mjOBJ_GEOM, "sphere");
  int plane = mj_name2id(m, mjOBJ_GEOM, "plane");
  mjtNum n[3];

  // box (half-extent 0.1 in x): point on +x at 0.5 -> surface distance 0.4,
  // normal +x
  mjtNum px[3] = {0.5, 0, 0};
  EXPECT_NEAR(GeomDist(m, d, box, px, n), 0.4, MjTol(1e-9, 1e-6));
  EXPECT_NEAR(n[0], 1, 1e-9);
  EXPECT_NEAR(n[1], 0, 1e-9);
  EXPECT_NEAR(n[2], 0, 1e-9);

  // interior point -> negative signed distance
  mjtNum pc[3] = {0, 0, 0};
  EXPECT_LT(GeomDist(m, d, box, pc, n), 0);

  // sphere radius 0.1 at (1,0,0): point at (1.3,0,0) -> 0.2, normal +x
  mjtNum ps[3] = {1.3, 0, 0};
  EXPECT_NEAR(GeomDist(m, d, sphere, ps, n), 0.2, MjTol(1e-9, 1e-6));
  EXPECT_NEAR(n[0], 1, 1e-9);

  // plane at z=-1: point at z=0 -> 1.0, normal +z
  mjtNum pp[3] = {0.3, -0.2, 0};
  EXPECT_NEAR(GeomDist(m, d, plane, pp, n), 1.0, 1e-9);
  EXPECT_NEAR(n[2], 1, 1e-9);

  mj_deleteData(d);
  mj_deleteModel(m);
}

//---------------------------------- geom sharp features
//------------------------------------------

// a box exposes its 8 corners (at +/-size) and 12 edges
TEST_F(IpcTest, BoxFeatures) {
  constexpr char xml[] = R"(
  <mujoco><worldbody>
    <geom type="box" size="0.1 0.2 0.3"/>
  </worldbody></mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjtNum verts[8 * 3], edges[12 * 6];
  int nv = GeomVerts(m, d, /*gi=*/0, verts);
  int ne = GeomEdges(m, d, /*gi=*/0, edges);
  EXPECT_EQ(nv, 8);
  EXPECT_EQ(ne, 12);
  const mjtNum tol = MjTol(1e-9, 1e-6);
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(std::fabs(verts[3 * i + 0]), 0.1, tol);
    EXPECT_NEAR(std::fabs(verts[3 * i + 1]), 0.2, tol);
    EXPECT_NEAR(std::fabs(verts[3 * i + 2]), 0.3, tol);
  }
  // every box edge has unit length along exactly one axis (here 0.2, 0.4, or
  // 0.6)
  for (int i = 0; i < ne; i++) {
    mjtNum dx = edges[6 * i + 3] - edges[6 * i + 0];
    mjtNum dy = edges[6 * i + 4] - edges[6 * i + 1];
    mjtNum dz = edges[6 * i + 5] - edges[6 * i + 2];
    mjtNum len = std::sqrt(dx * dx + dy * dy + dz * dz);
    EXPECT_TRUE(std::fabs(len - 0.2) < tol || std::fabs(len - 0.4) < tol ||
                std::fabs(len - 0.6) < tol)
        << "edge " << i << " length " << len;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// a convex mesh exposes its vertices and its (deduplicated) hull edges; a
// tetrahedron has 4 and 6
TEST_F(IpcTest, MeshFeatures) {
  constexpr char xml[] = R"(
  <mujoco>
    <asset><mesh name="tet" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/></asset>
    <worldbody><geom type="mesh" mesh="tet"/></worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjtNum verts[64 * 3], edges[256 * 6];
  int nv = GeomVerts(m, d, /*gi=*/0, verts);
  int ne = GeomEdges(m, d, /*gi=*/0, edges);
  EXPECT_EQ(nv, 4);  // tetrahedron vertices
  EXPECT_EQ(ne, 6);  // tetrahedron edges (each shared hull edge emitted once)
  mj_deleteData(d);
  mj_deleteModel(m);
}

//---------------------------------- contact mode behavior
//------------------------------------------

// a single 2D cloth, no contact: one step is free fall (qvel gains -g*dt on
// every free vertex)
constexpr char kClothXml[] = R"(
<mujoco>
  <option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
  <worldbody>
    <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.05 0.05 1"
              radius="0.005" mass="0.05" pos="0 0 0.5"/>
  </worldbody>
</mujoco>
)";

// Friction under the flag is the lagged Coulomb law of passive contact, with
// the pairs' multipliers as the normal force. A cloth on a slope (gravity is
// tilted, the plane is not) is held below the friction angle up to the creep of
// the law's viscous zone, is opposed by mu times the normal force above it, and
// slides freely with condim 1.
TEST_F(IpcTest, Friction) {
  static constexpr char xml_format[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG" iterations="400"
            gravity="%.17g 0 %.17g">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1" friction="%g" condim="%d"/>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                spacing=".04 .04 1" radius=".004" mass=".09" pos="0 0 .001">
        <contact selfcollide="none" friction="%g" condim="%d"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  const mjtNum g = 9.81;
  const int nstep = 250;

  // mean displacement of the cloth along the slope after nstep steps
  auto slide = [&](mjtNum slope, mjtNum mu, int condim) -> mjtNum {
    mjtNum norm = std::sqrt(1 + slope * slope);
    char xml[2048];
    std::snprintf(xml, sizeof(xml), xml_format, g * slope / norm, -g / norm, mu,
                  condim, mu, condim);
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    mj_forward(m, d);
    auto mean = [&](int axis) {
      mjtNum x = 0;
      for (int i = 0; i < m->nflexvert; i++) {
        x += d->flexvert_xpos[3 * i + axis] / m->nflexvert;
      }
      return x;
    };
    mjtNum x0 = mean(0);
    for (int i = 0; i < nstep; i++) {
      mj_step(m, d);
    }
    EXPECT_FALSE(d->warning[mjWARN_BADQACC].number);
    if (condim >= 3 && slope > mu) {
      int nv = m->nv;
      std::vector<mjtNum> Mqacc(nv);
      mj_mulM(m, d, Mqacc.data(), d->qacc);
      mjtNum scale = 0, residual = 0, fx_con = 0;
      for (int i = 0; i < nv; i++) {
        scale = std::max(scale, std::abs(d->qfrc_smooth[i]));
        residual = std::max(residual, std::abs(Mqacc[i] - d->qfrc_smooth[i] -
                                               d->qfrc_constraint[i]));
        if (i % 3 == 0) fx_con += d->qfrc_constraint[i];
        EXPECT_MJTNUM_EQ(d->efm_c[i], 0);
      }
      EXPECT_LT(residual, MjTol(1e-4, 1e-2) * scale);
      mjtNum fn_expected = 0.09 * g / norm;
      EXPECT_NEAR(fx_con, -mu * fn_expected, 0.05 * mu * fn_expected);
    }
    mj_forward(m, d);
    mjtNum dx = mean(0) - x0;
    EXPECT_NEAR(mean(2), 0.001, 2e-4) << "the cloth left its standoff";
    // the pairs are the mode's: no native contact, whose friction is the
    // constraint solver's, holds the cloth
    EXPECT_EQ(d->ncon, 0);
    mj_deleteData(d);
    mj_deleteModel(m);
    return dx;
  };
  mjtNum time = nstep * 0.002;

  // frictionless: the full component of gravity along the slope
  mjtNum slope = 0.2, mu = 0.5;
  mjtNum along = g * slope / std::sqrt(1 + slope * slope);
  mjtNum dx_free = slide(slope, mu, 1);
  EXPECT_NEAR(dx_free, 0.5 * along * time * time, 0.04 * dx_free);

  // below the friction angle: held, creeping at no more than the slip speed
  // times the fraction of the friction capacity in use
  mjtNum dx_stick = slide(slope, mu, 3);
  mjtNum creep = mjFLEXCONTACT_VSLIP * slope / mu * time;
  EXPECT_GT(dx_stick, 0);
  EXPECT_LT(dx_stick, 1.5 * creep);

  // above it: gravity along the slope less mu times the normal force. The
  // lagged law overshoots mu*fn by the growth of the speed over a step, which
  // costs a few percent of the distance over these steps
  slope = 1;
  along = g * (slope - mu) / std::sqrt(1 + slope * slope);
  mjtNum dx_slide = slide(slope, mu, 3);
  EXPECT_NEAR(dx_slide, 0.5 * along * time * time, 0.1 * dx_slide);

  // shared-vertex load invariance: sliding over a multi-triangle static mesh
  // (activating VERT_GEOM, GEOM_CORNER_TRI and GEOM_EDGE_EDGE pairs on each
  // cloth vertex) and over a pinned second cloth (FLEX_VERT_TRI and
  // FLEX_EDGE_EDGE pairs) delivers the same mu*m*g friction as the plane
  static constexpr char mesh_and_cloth_format[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG" iterations="400"
            gravity="%.17g 0 %.17g">
      <flag ipc="enable"/>
    </option>
    <asset>
      <mesh name="slab"
            vertex="-.06 -.06  0  -.02 -.06  0   .02 -.06  0   .06 -.06  0   .10 -.06  0
                    -.06 -.02  0  -.02 -.02  0   .02 -.02  0   .06 -.02  0   .10 -.02  0
                    -.06  .02  0  -.02  .02  0   .02  .02  0   .06  .02  0   .10  .02  0
                    -.06  .06  0  -.02  .06  0   .02  .06  0   .06  .06  0   .10  .06  0
                    -.06 -.06 -.05  .10 -.06 -.05  .10  .06 -.05 -.06  .06 -.05"
            face="0 1 6  0 6 5  1 2 7  1 7 6  2 3 8  2 8 7  3 4 9  3 9 8
                  5 6 11  5 11 10  6 7 12  6 12 11  7 8 13  7 13 12  8 9 14  8 14 13
                  10 11 16  10 16 15  11 12 17  11 17 16  12 13 18  12 18 17  13 14 19  13 19 18
                  20 22 21  20 23 22
                  0 20 21  0 21 4  4 21 22  4 22 19  19 22 23  19 23 15  15 23 20  15 20 0"/>
    </asset>
    <worldbody>
      %s
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                spacing=".04 .04 1" radius=".004" mass=".09" pos="0 0 .001">
        <contact selfcollide="none" friction="%g" condim="3"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  const char* substrates[] = {
      R"(<geom type="mesh" mesh="slab" friction="0.5" condim="3"/>)",
      R"(<flexcomp name="base" type="grid" dim="2" count="9 7 1"
                   spacing=".02 .02 1" radius=".004" mass=".09" pos=".02 0 0">
           <contact selfcollide="none" friction="0.5" condim="3"/>
           <pin range="0 62"/>
         </flexcomp>)",
  };
  const int nstep_sub = 60;
  mjtNum time_sub = nstep_sub * 0.002;
  for (const char* sub : substrates) {
    auto run_sub = [&](mjtNum slp, mjtNum* fx_out, mjtNum* fz_out) {
      mjtNum nrm = std::sqrt(1 + slp * slp);
      char xml[4096];
      std::snprintf(xml, sizeof(xml), mesh_and_cloth_format, g * slp / nrm,
                    -g / nrm, sub, mu);
      mjModel* m = Load(xml);
      mjData* d = mj_makeData(m);
      mj_forward(m, d);
      int cloth_id = mj_name2id(m, mjOBJ_FLEX, "cloth");
      EXPECT_GE(cloth_id, 0);
      int vadr = m->flex_vertadr[cloth_id], vnum = m->flex_vertnum[cloth_id];
      auto cloth_x = [&]() {
        mjtNum x = 0;
        for (int i = 0; i < vnum; i++) {
          x += d->flexvert_xpos[3 * (vadr + i)] / vnum;
        }
        return x;
      };
      mjtNum x0 = cloth_x();
      *fx_out = *fz_out = 0;
      const int nwarmup = 10;
      for (int i = 0; i < nstep_sub; i++) {
        mj_step(m, d);
        if (i >= nwarmup) {
          for (int v = 0; v < vnum; v++) {
            int da = m->body_dofadr[m->flex_vertbodyid[vadr + v]];
            *fx_out += d->qfrc_constraint[da] / (nstep_sub - nwarmup);
            *fz_out += d->qfrc_constraint[da + 2] / (nstep_sub - nwarmup);
          }
        }
      }
      EXPECT_FALSE(d->warning[mjWARN_BADQACC].number);
      mj_forward(m, d);
      mjtNum dx = cloth_x() - x0;
      mj_deleteData(d);
      mj_deleteModel(m);
      return dx;
    };

    // stiction below the friction angle (0.2 < mu = 0.5)
    mjtNum fx_stick, fz_stick;
    mjtNum dx_sub_stick = run_sub(0.2, &fx_stick, &fz_stick);
    EXPECT_LT(dx_sub_stick, 1.5 * mjFLEXCONTACT_VSLIP * (0.2 / mu) * time_sub);

    // Coulomb sliding above the friction angle (slope = 1 > mu = 0.5)
    mjtNum fx_sub, fz_sub;
    mjtNum dx_sub_slide = run_sub(slope, &fx_sub, &fz_sub);
    mjtNum norm = std::sqrt(1 + slope * slope);
    mjtNum fn_expected = 0.09 * g / norm;
    EXPECT_NEAR(fz_sub, fn_expected, 0.05 * fn_expected);
    EXPECT_NEAR(fx_sub, -mu * fn_expected, 0.08 * mu * fn_expected);
    mjtNum dx_expected = 0.5 * along * time_sub * time_sub;
    EXPECT_NEAR(dx_sub_slide, dx_expected, 0.12 * dx_expected);
  }
}

// the reported constraint force accounts for the contact pairs: at rest on a
// plane, M*qacc equals qfrc_smooth + qfrc_constraint and the contact rows carry
// the cloth's weight
TEST_F(IpcTest, ConstraintForceReported) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1" pos="0 0 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="5 5 1" spacing="0.04 0.04 1"
                radius="0.004" mass="0.1" pos="0 0 0.03">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  mjModel* m = Load(kXml);
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 500; s++) {
    mj_step(m, d);
    ASSERT_FALSE(d->warning[mjWARN_BADQACC].number) << "diverged at step " << s;
  }
  int nv = m->nv;
  std::vector<mjtNum> Mqacc(nv);
  mj_mulM(m, d, Mqacc.data(), d->qacc);
  mjtNum scale = 0, residual = 0, load = 0;
  for (int i = 0; i < nv; i++) {
    scale = std::max(scale, std::abs(d->qfrc_smooth[i]));
    residual = std::max(residual, std::abs(Mqacc[i] - d->qfrc_smooth[i] -
                                           d->qfrc_constraint[i]));
    if (i % 3 == 2)
      load += d->qfrc_constraint[i];  // the vertices' vertical dofs
  }
  EXPECT_GT(scale, 0);
  // the identity M*qacc = qfrc_smooth + qfrc_constraint holds with the contact
  // pairs included to the solver's own tolerance: the identity is the CG's
  // stationarity condition
  EXPECT_LT(residual, MjTol(1e-4, 1e-2) * scale)
      << "residual " << residual << " scale " << scale;
  // the pairs carry the weight: the vertical constraint force sums to m*g
  mjtNum weight = 0.1 * 9.81;
  EXPECT_NEAR(load, weight, MjTol(1e-3, 1e-2) * weight);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// a 5x5 cloth 3 cm above the floor, with slots for extra option flags, extra
// geoms and flex contact attributes
static constexpr char kClothOverFloorXml[] = R"(
<mujoco>
  <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">
    <flag ipc="enable" %s/>
  </option>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 1"/>
    %s
    <flexcomp name="cloth" type="grid" dim="2" count="5 5 1" spacing="0.04 0.04 1"
              radius="0.004" mass="0.1" pos="0 0 0.03">
      <edge equality="true"/>
      <contact selfcollide="none" %s/>
    </flexcomp>
  </worldbody>
</mujoco>
)";

// the lowest vertex of the cloth above after 1 s
static mjtNum ClothMinHeight(const char* flags, const char* geoms,
                             const char* contact) {
  char xml[2048];
  snprintf(xml, sizeof(xml), kClothOverFloorXml, flags, geoms, contact);
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 500; s++) {
    mj_step(m, d);
  }
  mjtNum zmin = 1;
  for (int v = 0; v < m->nflexvert; v++) {
    zmin = std::min(zmin, d->flexvert_xpos[3 * v + 2]);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
  return zmin;
}

// the contact pairs follow the native collision filtering: none with the
// contact flag disabled, and the contype/conaffinity rule between a flex and a
// geom
TEST_F(IpcTest, ContactFlagAndMasksFilterGeomPairs) {
  // the cloth rests on the floor
  EXPECT_GT(ClothMinHeight("", "", ""), 0);
  // contact disabled: it falls through
  EXPECT_LT(ClothMinHeight("contact=\"disable\"", "", ""), -1);
  // the flex's masks zero: filtered against everything
  EXPECT_LT(ClothMinHeight("", "", "contype=\"0\" conaffinity=\"0\""), -1);
  // the bitmask rule: type 2 misses the floor's affinity 1 and lands on a
  // lower plane whose affinity 2 meets it
  mjtNum z = ClothMinHeight(
      "",
      "<geom type=\"plane\" size=\"0 0 1\" pos=\"0 0 -0.5\" contype=\"0\" "
      "conaffinity=\"2\"/>",
      "contype=\"2\" conaffinity=\"2\"");
  EXPECT_GT(z, -0.5);
  EXPECT_LT(z, -0.45);
}

TEST_F(IpcTest, FreeFall) {
  mjModel* m = Load(kClothXml);
  mjData* d = mj_makeData(m);
  int f = mj_name2id(m, mjOBJ_FLEX, "cloth");
  ASSERT_GE(f, 0);

  mj_step(m, d);
  EXPECT_NEAR(d->time, m->opt.timestep, 1e-12);

  // every free vertex slide-joint along z should hold v = g_z * dt after one
  // step
  mjtNum want = m->opt.gravity[2] * m->opt.timestep;
  int checked = 0;
  for (int i = 0; i < m->flex_vertnum[f]; i++) {
    int bid = m->flex_vertbodyid[m->flex_vertadr[f] + i];
    for (int j = 0; j < m->body_jntnum[bid]; j++) {
      int jid = m->body_jntadr[bid] + j;
      if (m->jnt_type[jid] == mjJNT_SLIDE && m->jnt_axis[3 * jid + 2] > 0.5) {
        EXPECT_NEAR(d->qvel[m->jnt_dofadr[jid]], want, MjTol(1e-6, 1e-4))
            << "vertex " << i;
        checked++;
      }
    }
  }
  EXPECT_GT(checked, 0);  // the model really did expose free z slide joints
  EXPECT_FALSE(std::isnan(d->qpos[0]));
  mj_deleteData(d);
  mj_deleteModel(m);
}

// two flexes sharing a vertex body (a seam: one flex's vertex attached to
// another flex's vertex body, here 1.5 mm above the other flex's triangle).
// Features with points on one body move rigidly together, so they make no
// contact pair: a pair would push the body against itself, bending the
// triangle. Both flexes fall freely.
TEST_F(IpcTest, SharedVertexBodyMakesNoContact) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">
      <flag ipc="enable"/>
    </option>
    <default>
      <joint type="slide"/>
    </default>
    <worldbody>
      <body name="a0" pos="0 0 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
      <body name="a1" pos=".04 0 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
      <body name="a2" pos="0 .04 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
      <body name="a3" pos=".04 .04 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
      <body name="b1" pos="-.04 0 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
      <body name="b2" pos="0 -.04 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
      <body name="b3" pos="-.04 -.04 .2">
        <inertial pos="0 0 0" mass=".01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint axis="1 0 0"/><joint axis="0 1 0"/><joint axis="0 0 1"/></body>
    </worldbody>
    <deformable>
      <flex name="a" dim="2" radius=".004" body="a0 a1 a2 a3" element="0 1 2 1 3 2">
        <contact selfcollide="none"/>
      </flex>
      <flex name="b" dim="2" radius=".004" body="a0 b1 b2 b3" element="0 1 2 1 3 2"
            vertex=".01 .01 .0015  0 0 0  0 0 0  0 0 0">
        <contact selfcollide="none"/>
      </flex>
    </deformable>
  </mujoco>
  )";
  mjModel* m = Load(xml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 50; s++) {
    mj_step(m, d);
    ASSERT_FALSE(d->warning[mjWARN_BADQACC].number) << "diverged at step " << s;
  }

  // no contact force: every vertex falls by the same amount
  mjtNum z0 = d->xpos[3 * mj_name2id(m, mjOBJ_BODY, "a0") + 2];
  EXPECT_LT(z0, 0.2 - 0.01);
  for (const char* name : {"a1", "a2", "a3", "b1", "b2", "b3"}) {
    int b = mj_name2id(m, mjOBJ_BODY, name);
    EXPECT_NEAR(d->xpos[3 * b + 2], z0, MjTol(1e-9, 1e-5)) << name;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// the intersection-free guarantee: a cloth driven hard at a plane cannot pass
// through in one step (a single explicit Euler step at this speed would put it
// far below the plane).
TEST_F(IpcTest, ContactBlocksTunneling) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1" pos="0 0 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.05 0.05 1"
                radius="0.005" mass="0.05" pos="0 0 0.05"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  int f = mj_name2id(m, mjOBJ_FLEX, "cloth");
  ASSERT_GE(f, 0);

  // drive every vertex straight down at 50 m/s (0.1 m of travel per 2 ms step,
  // far past the plane)
  for (int i = 0; i < m->flex_vertnum[f]; i++) {
    int bid = m->flex_vertbodyid[m->flex_vertadr[f] + i];
    for (int j = 0; j < m->body_jntnum[bid]; j++) {
      int jid = m->body_jntadr[bid] + j;
      if (m->jnt_type[jid] == mjJNT_SLIDE && m->jnt_axis[3 * jid + 2] > 0.5) {
        d->qvel[m->jnt_dofadr[jid]] = -50;
      }
    }
  }

  mj_step(m, d);
  mj_kinematics(m, d);
  mj_flex(m, d);

  // no vertex crossed the plane (center stays above z=0; the radius keeps the
  // surface above that)
  mjtNum minz = 1e30;
  for (int i = 0; i < m->flex_vertnum[f]; i++) {
    mjtNum z = d->flexvert_xpos[3 * (m->flex_vertadr[f] + i) + 2];
    if (z < minz) minz = z;
  }
  EXPECT_GT(minz, 0) << "cloth tunneled through the plane";
  EXPECT_FALSE(std::isnan(minz));
  mj_deleteData(d);
  mj_deleteModel(m);
}

// an arm carrying a fully pinned 3x3 cloth as a paddle, with slots for the
// option flags, the arm's joint and a second flex
static constexpr char kPaddleXml[] = R"(
<mujoco>
  <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">%s</option>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 1"/>
    <body name="arm" pos="0 0 0.2">
      <joint name="carrier" %s/>
      <geom type="capsule" fromto="0 0 0  0.1 0 0" size="0.005" mass="0.02"
            contype="0" conaffinity="0"/>
      <flexcomp name="paddle" type="grid" dim="2" count="3 3 1" spacing="0.04 0.04 1"
                radius="0.004" mass="0.05" pos="0.06 0 0">
        <contact selfcollide="none"/>
        <pin id="0 1 2 3 4 5 6 7 8"/>
      </flexcomp>
    </body>
    %s
  </worldbody>
</mujoco>
)";

// the arm on a sprung, well-damped vertical slide
static constexpr char kSlide[] =
    "type=\"slide\" axis=\"0 0 1\" stiffness=\"50\" damping=\"2\"";

// a body carrying pinned flex vertices is integrated like any articulated
// body: released 5 cm below its rest, the arm with the pinned paddle follows
// the same trajectory under the IPC mode as under the plain discrete integrator
TEST_F(IpcTest, PinnedFlexBodyIntegrates) {
  mjtNum q[2], v[2];
  const char* flags[2] = {"<flag ipc=\"enable\"/>", ""};
  for (int i = 0; i < 2; i++) {
    char xml[2048];
    snprintf(xml, sizeof(xml), kPaddleXml, flags[i], kSlide, "");
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    d->qpos[0] = -0.05;
    for (int s = 0; s < 200; s++) {
      mj_step(m, d);
    }
    q[i] = d->qpos[0];
    v[i] = d->qvel[0];
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  EXPECT_GT(std::fabs(q[1] + 0.05), 0.005) << "the arm did not move";
  EXPECT_NEAR(q[0], q[1], MjTol(1e-8, 1e-4));
  EXPECT_NEAR(v[0], v[1], MjTol(1e-6, 1e-3));
}

// a free cloth dropped on the pinned paddle rests on it and loads the arm
// through the pinned corners: the slide sags further than under the paddle's
// own weight, and the slide's constraint force closes its equation of motion
TEST_F(IpcTest, PinnedPaddleCarriesCloth) {
  static constexpr char kCloth[] = R"(
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.03 0.03 1"
                radius="0.004" mass="0.05" pos="0.06 0 0.24">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>)";
  mjtNum q[2];
  const char* extra[2] = {"", kCloth};
  for (int i = 0; i < 2; i++) {
    char xml[4096];
    snprintf(xml, sizeof(xml), kPaddleXml, "<flag ipc=\"enable\"/>", kSlide,
             extra[i]);
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 500; s++) {
      mj_step(m, d);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number)
          << "diverged at step " << s;
    }
    q[i] = d->qpos[0];
    if (i == 1) {
      // the cloth stays on the paddle, above the floor by far
      int f = mj_name2id(m, mjOBJ_FLEX, "cloth");
      for (int k = 0; k < m->flex_vertnum[f]; k++) {
        EXPECT_GT(d->flexvert_xpos[3 * (m->flex_vertadr[f] + k) + 2], 0.15)
            << "cloth vertex " << k << " fell off the paddle";
      }
      // M*qacc = qfrc_smooth + qfrc_constraint on the slide: the rows of the
      // pairs with pinned corners act on the arm's dof. The mode applies the
      // joint damping implicitly, at the new velocity, where qfrc_smooth
      // carries it at the old one, so that increment is accounted for; the
      // identity holds to the outer loop's velocity tolerance on the arm's
      // dof, looser than the CG's stationarity on the cloth's
      std::vector<mjtNum> Mqacc(m->nv);
      mj_mulM(m, d, Mqacc.data(), d->qacc);
      mjtNum scale = 0;
      for (int j = 0; j < m->nv; j++)
        scale = std::max(scale, std::abs(d->qfrc_smooth[j]));
      mjtNum damping = m->dof_damping[0] * d->qacc[0] * m->opt.timestep;
      EXPECT_LT(std::abs(Mqacc[0] - d->qfrc_smooth[0] + damping -
                         d->qfrc_constraint[0]),
                MjTol(1e-3, 1e-1) * scale);
    }
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  // the arm sags under its own weight (a pinned vertex carries no mass, so the
  // paddle adds none), and further under the cloth's: 4 mm and 10 mm at this
  // stiffness; the slide keeps the paddle level, so the frictionless cloth
  // stays on it
  mjtNum dir = q[0] > 0 ? 1 : -1;
  EXPECT_GT(std::fabs(q[0]), 1e-3) << "the arm did not sag";
  EXPECT_GT((q[1] - q[0]) * dir, 3e-3)
      << "the cloth's weight did not reach the arm";
}

// a body with three slide joints is a free flex vertex only when it is the
// vertex: a cloth fully pinned to one such body shares the body's three dofs
// among its nine vertices and must take the pinned path once, so a step
// moves the carrier by h*v like the discrete integrator, not nine times that
TEST_F(IpcTest, SlideCarrierMovesOnce) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton" gravity="0 0 0">
      %s
    </option>
    <worldbody>
      <body name="carrier" pos="0 0 0.5">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.01" mass="0.1" contype="0" conaffinity="0"/>
        <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.03 0.03 1"
                  radius="0.004" mass="0.05" pos="0.06 0 0">
          <pin id="0 1 2 3 4 5 6 7 8"/>
          <edge equality="true"/>
          <contact selfcollide="none"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>)";
  const char* flags[2] = {"<flag ipc=\"enable\"/>", ""};
  mjtNum qx[2], cx[2];
  for (int i = 0; i < 2; i++) {
    char xml[2048];
    snprintf(xml, sizeof(xml), kXml, flags[i]);
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    d->qvel[0] = 1;
    for (int s = 0; s < 10; s++) mj_step(m, d);
    int f = mj_name2id(m, mjOBJ_FLEX, "cloth");
    qx[i] = d->qpos[0];
    cx[i] = 0;
    for (int k = 0; k < m->flex_vertnum[f]; k++)
      cx[i] +=
          d->flexvert_xpos[3 * (m->flex_vertadr[f] + k)] / m->flex_vertnum[f];
    EXPECT_NEAR(d->qvel[0], 1, MjTol(1e-12, 1e-6));
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  EXPECT_NEAR(qx[0], 0.02, MjTol(1e-12, 1e-6))
      << "the carrier moved by h*v per step";
  EXPECT_NEAR(qx[0], qx[1], MjTol(1e-12, 1e-6)) << "IPC vs discrete: carrier";
  EXPECT_NEAR(cx[0], cx[1], MjTol(1e-12, 1e-6)) << "IPC vs discrete: cloth";
}

// a pinned vertex rides a body whose chain translates: its path over a step is
// the straight segment the CCD sweeps. A hinge or a ball joint on the chain
// moves it on an arc and is refused, at load, since the compiler steps the
// model once; a ball joint has three dofs like a flex vertex's slides and must
// not be taken for one
TEST_F(IpcTest, PinnedCarrierMustTranslate) {
  const char* joints[2] = {"type=\"hinge\" axis=\"0 1 0\"", "type=\"ball\""};
  for (int i = 0; i < 2; i++) {
    char xml[2048], error[1024];
    snprintf(xml, sizeof(xml), kPaddleXml, "<flag ipc=\"enable\"/>", joints[i],
             "");
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    EXPECT_THAT(m.get(), testing::IsNull()) << "joint " << joints[i];
    EXPECT_THAT(error, testing::HasSubstr("slide joints only"));
  }
}

// a fully pinned paddle on a free vertical slide falls onto the floor and
// stops on it: the pinned vertices move with their body and meet the plane
// through the mode's pairs, the only contact they have under the flag
TEST_F(IpcTest, PinnedPaddleStopsOnPlane) {
  char xml[2048];
  snprintf(xml, sizeof(xml), kPaddleXml, "<flag ipc=\"enable\"/>",
           "type=\"slide\" axis=\"0 0 1\" damping=\"0.05\"", "");
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  int f = mj_name2id(m, mjOBJ_FLEX, "paddle");
  mjtNum zmin = 1;
  for (int s = 0; s < 500; s++) {
    mj_step(m, d);
    ASSERT_FALSE(d->warning[mjWARN_BADQACC].number) << "diverged at step " << s;
    for (int k = 0; k < m->flex_vertnum[f]; k++)
      zmin = std::min(zmin, d->flexvert_xpos[3 * (m->flex_vertadr[f] + k) + 2]);
  }
  EXPECT_GT(zmin, 0) << "the paddle passed through the floor";
  EXPECT_LT(d->qpos[0], -0.15) << "the arm did not fall";
  EXPECT_LT(std::fabs(d->qvel[0]), 0.05) << "the arm is not at rest";
  mj_deleteData(d);
  mj_deleteModel(m);
}

// under the flag the collision pipeline does not generate the contacts the
// mode resolves: a cloth on the floor has no native contact with it, while a
// free ball resting on the cloth keeps its native contacts, the mode leaving
// flex against moving bodies to the constraint solver
TEST_F(IpcTest, NativeCollisionSkipsTheModesPairs) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">%s</option>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1"/>
      <flexcomp name="cloth" type="grid" dim="2" count="5 5 1" spacing="0.04 0.04 1"
                radius="0.004" mass="0.1" pos="0 0 0.004">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
      <body name="ball" pos="0 0 0.05">
        <freejoint/>
        <geom type="sphere" size="0.02" mass="0.05"/>
      </body>
    </worldbody>
  </mujoco>)";
  for (int flag = 0; flag < 2; flag++) {
    char xml[2048];
    snprintf(xml, sizeof(xml), kXml, flag ? "<flag ipc=\"enable\"/>" : "");
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
    }
    int floor = 0, ball = 0;
    for (int c = 0; c < d->ncon; c++) {
      const mjContact* con = d->contact + c;
      if (con->flex[0] < 0 && con->flex[1] < 0) continue;
      int g = con->geom[0] >= 0 ? con->geom[0] : con->geom[1];
      if (g < 0) continue;
      if (m->geom_bodyid[g] == 0) {
        floor++;
      } else {
        ball++;
      }
    }
    if (flag) {
      EXPECT_EQ(floor, 0) << "cloth-floor contacts generated under the flag";
    } else {
      EXPECT_GT(floor, 0) << "the cloth does not touch the floor";
    }
    EXPECT_GT(ball, 0) << "the ball's contacts with the cloth are missing";
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// a cloth dropped on a sphere or a capsule too small to come near any of its
// vertices: the obstacle meets a triangle's interior (the sphere) or its edges
// (the capsule), and the cloth must tent over it rather than pass through
TEST_F(IpcTest, SmoothGeomsCoverTriangleInterior) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1"/>
      %s
      <flexcomp name="cloth" type="grid" dim="2" count="5 5 1" spacing="0.04 0.04 1"
                radius="0.004" mass="0.1" pos="0 0 0.05">
        <edge equality="true"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  // a 5 mm sphere under a triangle's interior, 27 mm from the nearest vertex,
  // and a 5 mm capsule along x midway between two vertex rows
  const char* obstacles[2] = {
      "<geom name=\"obstacle\" type=\"sphere\" size=\"0.005\" "
      "pos=\"0.021 0.019 0.02\"/>",
      "<geom name=\"obstacle\" type=\"capsule\" size=\"0.005 0.03\" "
      "pos=\"0 0.02 0.02\" euler=\"0 90 0\"/>"};
  for (const char* obstacle : obstacles) {
    char xml[2048];
    snprintf(xml, sizeof(xml), kXml, obstacle);
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 500; s++) {
      mj_step(m, d);
    }
    int f = mj_name2id(m, mjOBJ_FLEX, "cloth");
    int gi = mj_name2id(m, mjOBJ_GEOM, "obstacle");
    mjtNum r = m->geom_size[3 * gi], half = m->geom_size[3 * gi + 1];
    const mjtNum* gp = d->geom_xpos + 3 * gi;
    const mjtNum* gR = d->geom_xmat + 9 * gi;
    // probe points on the obstacle's axis: the centre and, for the capsule,
    // both ends of the axis
    int nprobe = m->geom_type[gi] == mjGEOM_CAPSULE ? 3 : 1;
    for (int q = 0; q < nprobe; q++) {
      mjtNum along = (q == 0 ? 0 : (q == 1 ? half : -half));
      mjtNum p[3] = {gp[0] + along * gR[2], gp[1] + along * gR[5],
                     gp[2] + along * gR[8]};
      // the closest cloth triangle to the probe point
      mjtNum best = 1e30, bcp[3] = {0, 0, 0};
      const int* el = m->flex_elem + m->flex_elemdataadr[f];
      const mjtNum* xv = d->flexvert_xpos + 3 * m->flex_vertadr[f];
      for (int e = 0; e < m->flex_elemnum[f]; e++) {
        mjtNum cp[3], w[3];
        mjtNum dd = mjc_PtTri(p, xv + 3 * el[3 * e], xv + 3 * el[3 * e + 1],
                              xv + 3 * el[3 * e + 2], cp, w);
        if (dd < best) {
          best = dd;
          for (int c = 0; c < 3; c++) bcp[c] = cp[c];
        }
      }
      EXPECT_GT(bcp[2], p[2]) << obstacle << ": the cloth passed through";
      EXPECT_GT(best, 0.9 * r)
          << obstacle << ": a triangle inside the obstacle";
    }
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// Total linear momentum, summed over the flex vertex bodies (each a point mass
// on three slide joints). Read from qvel rather than d->cvel, which is stale
// after mj_step.
static mjtNum FlexMomentum(const mjModel* m, const mjData* d, mjtNum P[3]) {
  mjtNum mass = 0;
  mju_zero3(P);
  for (int b = 1; b < m->nbody; b++) {
    int adr = m->body_dofadr[b];
    if (adr < 0 || m->body_dofnum[b] != 3) {
      continue;
    }
    mass += m->body_mass[b];
    for (int k = 0; k < 3; k++) {
      P[k] += m->body_mass[b] * d->qvel[adr + k];
    }
  }
  return mass;
}

// CONSERVATION under self-contact. Two cloths collide in mid-air with nothing
// else in the scene: no pins, no floor, no geoms, so contact, elastic and
// damping forces are all INTERNAL and cancel in the sum. Summing the step
// update over every vertex therefore gives, exactly,
//
//     sum_i m_i * (v_i+ - v_i)  ==  h * M_total * g
//
// independent of the contact solve -- PROVIDED the committed step is the
// solution of that solve. This is what makes the test worth its cost: a step
// that commits a line-search-truncated iterate discards the motion the
// truncation dropped, and the deficit lands here as missing momentum. That
// failure looks healthy to every other test we have (no NaN, no tunneling,
// plausible timings), so without this invariant a solver that silently stops
// advancing time passes CI.
TEST_F(IpcTest, SelfContactConservesMomentum) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
    <worldbody>
      <flexcomp name="lower" type="grid" dim="2" count="3 3 1" spacing="0.04 0.04 1"
                radius="0.004" mass="0.02" pos="0 0 0.5"/>
      <flexcomp name="upper" type="grid" dim="2" count="3 3 1" spacing="0.04 0.04 1"
                radius="0.004" mass="0.02" pos="0 0 0.54"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  int upper = mj_name2id(m, mjOBJ_FLEX, "upper");
  ASSERT_GE(upper, 0);

  // drive the upper cloth down onto the lower one: under uniform gravity alone
  // the two would fall together and never touch, so the approach velocity is
  // what creates the contact
  for (int i = 0; i < m->flex_vertnum[upper]; i++) {
    int bid = m->flex_vertbodyid[m->flex_vertadr[upper] + i];
    for (int j = 0; j < m->body_jntnum[bid]; j++) {
      int jid = m->body_jntadr[bid] + j;
      if (m->jnt_type[jid] == mjJNT_SLIDE && m->jnt_axis[3 * jid + 2] > 0.5) {
        d->qvel[m->jnt_dofadr[jid]] = -2;
      }
    }
  }

  mjtNum P0[3], P1[3];
  mjtNum mass = FlexMomentum(m, d, P0);
  ASSERT_GT(mass, 0) << "no flex vertex bodies found: the scene is not the one "
                        "this test assumes";
  mjtNum h = m->opt.timestep;
  mjtNum scale = mass * mju_norm3(m->opt.gravity) *
                 h;  // magnitude of one step's momentum change

  // 40 steps: the cloths meet at ~step 10 and stay in contact for the rest, so
  // the window covers approach, impact and sustained contact
  for (int s = 0; s < 40; s++) {
    mj_step(m, d);
    FlexMomentum(m, d, P1);
    ASSERT_FALSE(std::isnan(P1[2])) << "NaN at step " << s;
    for (int k = 0; k < 3; k++) {
      mjtNum got = P1[k] - P0[k];
      mjtNum want = h * mass * m->opt.gravity[k];
      // tolerance is a fraction of ONE step's momentum change, so it stays
      // meaningful under sustained contact; the failure this guards discards
      // most of a step and is O(1) relative
      EXPECT_NEAR(got, want, MjTol(1e-6, 1e-3) * scale)
          << "step " << s << " axis " << k
          << ": internal contact forces must cancel";
      P0[k] = P1[k];
    }
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// a cloth that STARTS inside a geom is pushed back out. Broad-phase must keep
// pairs whose gap is already negative: dropping them leaves the penetration
// with nothing acting on it and the cloth free-falls through.
TEST_F(IpcTest, ContactRecoversFromPenetration) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1" pos="0 0 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.05 0.05 1"
                radius="0.005" mass="0.05" pos="0 0 -0.02"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  int f = mj_name2id(m, mjOBJ_FLEX, "cloth");
  ASSERT_GE(f, 0);

  // every vertex starts 20 mm below the plane, so every flex-geom gap is
  // negative at step 0
  for (int i = 0; i < 100; i++) {
    mj_step(m, d);
  }
  mj_kinematics(m, d);
  mj_flex(m, d);

  mjtNum minz = 1e30;
  for (int i = 0; i < m->flex_vertnum[f]; i++) {
    mjtNum z = d->flexvert_xpos[3 * (m->flex_vertadr[f] + i) + 2];
    if (z < minz) minz = z;
  }
  EXPECT_GT(minz, 0) << "cloth stayed below the plane it started inside";
  EXPECT_FALSE(std::isnan(minz));
  mj_deleteData(d);
  mj_deleteModel(m);
}

// RUNG 0 of the all-joint rebuild: the per-tree generalized-coordinate core
// (mj_ipcTree). With NO contact the smooth forces enter explicitly through the
// predictor (qacc_smooth), so the variational step reduces to semi-implicit
// Euler EXACTLY -- the only things under test are the predictor, the
// configuration manifold (mj_integratePos/differentiatePos exp/log for
// quaternion DOFs), and the coupled per-tree mass (mj_mulM / mj_solveM). A
// free, a freely-spinning (quaternion + Coriolis), and an articulated (coupled
// M(q)) body under flag ipc must therefore match the discrete integrator
// without the flag to machine precision: the mode adds nothing without flex
// contact.
TEST_F(IpcTest, RigidNoContactMatchesDiscrete) {
  struct Scene {
    const char* name;
    const char* xml;
  };
  const Scene scenes[] = {
      {"free_ballistic", R"(
      <mujoco><option timestep="0.002" gravity="0 0 -9.81"/>
        <worldbody><body pos="0 0 1"><freejoint/><geom type="box" size="0.1 0.15 0.2" mass="1"/></body></worldbody>
        <keyframe><key qvel="1 0.5 -0.3 0 0 0"/></keyframe></mujoco>)"},
      {"free_spin", R"(
      <mujoco><option timestep="0.002" gravity="0 0 0"/>
        <worldbody><body pos="0 0 1"><freejoint/><geom type="box" size="0.1 0.2 0.3" mass="1"/></body></worldbody>
        <keyframe><key qvel="0 0 0 2 1.3 0.7"/></keyframe></mujoco>)"},
      {"hinge_chain", R"(
      <mujoco><option timestep="0.002" gravity="0 0 -9.81"/>
        <worldbody>
          <body pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/>
            <body pos="0.3 0 0"><joint type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/>
              <body pos="0.3 0 0"><joint type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/></body>
            </body></body>
        </worldbody></mujoco>)"},
  };
  const int N = 500;
  for (const Scene& s : scenes) {
    mjModel* mi = Load(s.xml);
    mi->opt.integrator = mjINT_DISCRETE;
    mi->opt.solver =
        mjSOL_NEWTON;  // required under the flag; the reference matches it
    mi->opt.enableflags |= mjENBL_IPC;
    mjModel* me = Load(s.xml);
    me->opt.integrator = mjINT_DISCRETE;
    me->opt.solver = mjSOL_NEWTON;
    mjData* di = mj_makeData(mi);
    mjData* de = mj_makeData(me);
    if (mi->nkey > 0) {
      mj_resetDataKeyframe(mi, di, 0);
      mj_resetDataKeyframe(me, de, 0);
    }
    for (int k = 0; k < N; k++) {
      mj_step(mi, di);
      mj_step(me, de);
    }
    // manifold qpos error (mj_differentiatePos -- never componentwise
    // quaternion subtraction) + qvel error
    mjtNum dq[64];
    mj_differentiatePos(mi, dq, 1.0, de->qpos, di->qpos);
    mjtNum eq = 0, ev = 0;
    for (int i = 0; i < mi->nv; i++) {
      mjtNum a = std::fabs(dq[i]);
      if (a > eq) eq = a;
      mjtNum b = std::fabs(di->qvel[i] - de->qvel[i]);
      if (b > ev) ev = b;
    }
    EXPECT_LT(eq, MjTol(1e-9, 1e-5))
        << s.name
        << ": qpos (manifold) IPC vs discrete should match to round-off";
    EXPECT_LT(ev, MjTol(1e-9, 1e-5))
        << s.name << ": qvel IPC vs discrete should match to round-off";
    mj_deleteData(di);
    mj_deleteModel(mi);
    mj_deleteData(de);
    mj_deleteModel(me);
  }
}

// A delayed sensor is sampled when the step advances, at the state the step
// started from, by every integrator: the IPC step commits its endpoint through
// the same advance, with the history work before the state and the effective
// acceleration published ahead of it, so a delayed position, velocity or
// acceleration sensor reads what it reads under the discrete integrator.
TEST_F(IpcTest, DelayedSensorsMatchDiscrete) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -9.81" integrator="discrete" solver="Newton"/>
    <worldbody>
      <body pos="0 0 1">
        <joint name="j1" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/>
        <body name="tip" pos="0.3 0 0">
          <joint name="j2" type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/>
          <site name="tip" pos="0.3 0 0"/>
        </body>
      </body>
    </worldbody>
    <sensor>
      <jointpos joint="j1" delay="0.01" nsample="8"/>
      <jointvel joint="j2" delay="0.01" nsample="8"/>
      <accelerometer site="tip" delay="0.01" nsample="8"/>
      <framelinacc objtype="body" objname="tip" delay="0.01" nsample="8"/>
    </sensor>
  </mujoco>)";
  mjModel* mi = Load(xml);
  mi->opt.enableflags |= mjENBL_IPC;
  mjModel* me = Load(xml);
  mjData* di = mj_makeData(mi);
  mjData* de = mj_makeData(me);
  for (int k = 0; k < 100; k++) {
    mj_step(mi, di);
    mj_step(me, de);
  }
  for (int i = 0; i < mi->nsensordata; i++) {
    EXPECT_NEAR(di->sensordata[i], de->sensordata[i], MjTol(1e-9, 1e-5))
        << "sensordata[" << i << "] IPC vs discrete should match to round-off";
  }
  mj_deleteData(di);
  mj_deleteModel(mi);
  mj_deleteData(de);
  mj_deleteModel(me);
}

// With a 2D flex in the model the forward pass skips the constraint stage, so
// its acceleration-stage sensors see the free-flight acceleration; the step
// recomputes them from its own acceleration and constraint force before it
// commits. A sphere resting on the floor beside a pinned, non-colliding cloth
// reads gravity on its accelerometer after a step, as it does without the flag.
TEST_F(IpcTest, AccelerationSensorsSeeContact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"/>
    <worldbody>
      <geom type="plane" size="0 0 1"/>
      <body name="ball" pos="0 0 0.1">
        <freejoint/>
        <geom type="sphere" size="0.1" mass="1"/>
        <site name="imu"/>
      </body>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.05 0.05 1"
                radius="0.005" mass="0.05" pos="1 0 0.5">
        <contact contype="0" conaffinity="0"/>
        <pin id="0 1 2 3 4 5 6 7 8"/>
      </flexcomp>
    </worldbody>
    <sensor>
      <accelerometer site="imu"/>
      <framelinacc objtype="body" objname="ball"/>
    </sensor>
  </mujoco>)";
  mjModel* mi = Load(xml);
  mi->opt.enableflags |= mjENBL_IPC;
  mjModel* me = Load(xml);
  mjData* di = mj_makeData(mi);
  mjData* de = mj_makeData(me);
  for (int k = 0; k < 200; k++) {
    mj_step(mi, di);
    mj_step(me, de);
  }
  // resting: the accelerometer reads +g along its z axis
  EXPECT_NEAR(di->sensordata[2], 9.81, 0.1);
  // the two solves of the same contact row agree to their solver residuals
  for (int i = 0; i < mi->nsensordata; i++) {
    EXPECT_NEAR(di->sensordata[i], de->sensordata[i], MjTol(1e-4, 1e-3))
        << "sensordata[" << i << "] IPC vs discrete";
  }
  mj_deleteData(di);
  mj_deleteModel(mi);
  mj_deleteData(de);
  mj_deleteModel(me);
}

// CONTACT rung: rigid contact now reproduces MuJoCo's solref/solimp
// spring-damper (explicit aref when the timeconst >= 2h, the refsafe-safe
// regime), so a RIGID-ONLY scene through the IPC contact mode must track the
// EULER integrator of the same scene -- the fidelity property we are after. (A
// sub-2h timeconst switches to the stable implicit branch and is deliberately
// NOT Euler-faithful, since MuJoCo would have clamped it via refsafe.) The gap
// is LIVE through nonlinear FK -> no tunnel. Default solref timeconst here is
// 0.02 = 10h, well above 2h.
TEST_F(IpcTest, RigidContactMatchesEuler) {
  struct Scene {
    const char* name;
    const char* xml;
    int steps;
  };
  const Scene scenes[] = {
      {"sphere on floor", R"(
      <mujoco><option timestep="0.002" gravity="0 0 -9.81"/>
        <worldbody><geom type="plane" size="3 3 0.1"/>
          <body pos="0 0 0.4"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="1"/></body>
        </worldbody></mujoco>)",
       600},
      {"two spheres stack", R"(
      <mujoco><option timestep="0.002" gravity="0 0 -9.81"/>
        <worldbody><geom type="plane" size="3 3 0.1"/>
          <body pos="0 0 0.1"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="1"/></body>
          <body pos="0 0 0.33"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="1"/></body>
        </worldbody></mujoco>)",
       800},
  };
  for (const Scene& s : scenes) {
    mjModel* mi = Load(s.xml);
    mi->opt.integrator = mjINT_DISCRETE;
    mi->opt.solver =
        mjSOL_NEWTON;  // required under the flag; the reference matches it
    mi->opt.enableflags |= mjENBL_IPC;
    mjModel* me = Load(s.xml);
    me->opt.integrator = mjINT_EULER;
    mjData* di = mj_makeData(mi);
    mjData* de = mj_makeData(me);
    for (int k = 0; k < s.steps; k++) {
      mj_step(mi, di);
      mj_step(me, de);
    }
    mjtNum dq[64];
    mj_differentiatePos(
        mi, dq, 1.0, de->qpos,
        di->qpos);  // manifold qpos diff (freejoint-quaternion safe)
    mjtNum eq = 0, ev = 0;
    for (int i = 0; i < mi->nv; i++) {
      mjtNum a = std::fabs(dq[i]);
      if (a > eq) eq = a;
      mjtNum b = std::fabs(di->qvel[i] - de->qvel[i]);
      if (b > ev) ev = b;
    }
    // bounds one decade above observed round-off accumulation (grew ~4x at the
    // port to the effective-metric base: the native contact pipeline under both
    // integrators moved). In single precision the stacked spheres are a
    // sensitive configuration: the two paths' round-off differs and the stack
    // settles differently, so the float bounds are loose (measured 0.8 mm, 7
    // mm/s)
    EXPECT_LT(eq, MjTol(1e-8, 1e-2))
        << s.name << ": IPC qpos should track Euler to round-off";
    EXPECT_LT(ev, MjTol(1e-7, 1e-1))
        << s.name << ": IPC qvel should track Euler to round-off";
    EXPECT_FALSE(std::isnan(di->qvel[2])) << s.name;
    mj_deleteData(di);
    mj_deleteModel(mi);
    mj_deleteData(de);
    mj_deleteModel(me);
  }
}

// GENERAL ARTICULATED contact: the penalty is driven by MuJoCo's own collision
// (mj_collision -- mj_step disables contact for the IPC predictor) and
// assembled through the FULL kinematic chain via mj_jac (b = J_B^T n - J_A^T
// n), with the gap LIVE through nonlinear FK. A capsule on a HINGE (its contact
// Jacobian runs through the joint, not a translation DOF) swings onto the floor
// and must NOT tunnel through it -- this is the humanoid-foot case in miniature
// (capsule geom + articulated body), which the old sphere-only / "first 3
// linear DOFs" path missed.
TEST_F(IpcTest, ArticulatedCapsuleDoesNotTunnel) {
  mjModel* m = Load(R"(
    <mujoco><option timestep="0.002" gravity="0 0 -9.81" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
      <worldbody><geom type="plane" size="3 3 0.1"/>
        <body pos="0 0 0.3"><joint type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0.4 0 0" size="0.05" mass="1"/>
        </body>
      </worldbody></mujoco>)");
  mjData* d = mj_makeData(m);
  int gcap = m->body_geomadr[1];
  mjtNum worst = 1e9;  // lowest capsule SURFACE point over the run
  for (int s = 0; s < 700; s++) {
    mj_step(m, d);
    // capsule long axis = local z = xmat column 2; lowest surface z = center_z
    // - |halflen*axis_z| - radius
    mjtNum cz = d->geom_xpos[3 * gcap + 2], axz = d->geom_xmat[9 * gcap + 8];
    mjtNum lowest = cz - std::abs(m->geom_size[3 * gcap + 1] * axz) -
                    m->geom_size[3 * gcap];
    if (lowest < worst) worst = lowest;
    ASSERT_FALSE(std::isnan(d->qvel[0])) << "NaN at step " << s;
  }
  EXPECT_GT(worst, -0.03)
      << "capsule tunneled through the floor (lowest surface z = " << worst
      << ")";
  // it comes to rest propped on the floor (hinge can't fall through): the bob
  // is supported, qvel settles
  EXPECT_LT(std::abs(d->qvel[0]), 5e-2)
      << "hinge should settle against the floor";
  mj_deleteData(d);
  mj_deleteModel(m);
}

// FLEX-UNIFY 4b: articulated bodies participate in the UNIFIED flex solver
// vector with bit-exact kinetics. A hinge integrated in a flex scene (the
// unified path: its generalized DOFs are appended to the dense flex packing,
// share the one PCG + line search, with ih2*M / h2*M^-1 applied via
// mj_mulM/mj_solveM and a qdelta state) must match the SAME hinge alone (the
// mj_ipcTree path) to solver tolerance. A far, pinned cloth forces the unified
// path without any contact. This is the regression gate for the
// appended-articulated-kinetic machinery.
TEST_F(IpcTest, ArticulatedKineticInFlexMatchesTree) {
  mjModel* m1 = Load(R"(
    <mujoco><option timestep="0.002" gravity="0 0 -9.81" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
      <worldbody><body pos="0 0 1"><joint type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/></body></worldbody></mujoco>)");
  mjModel* m2 = Load(R"(
    <mujoco><option timestep="0.002" gravity="0 0 -9.81" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
      <worldbody><body pos="0 0 1"><joint type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/></body>
        <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.05 0.05 1" radius="0.005" mass="0.05"
                  pos="3 0 1"><pin id="0 2 6 8"/></flexcomp>
      </worldbody></mujoco>)");
  ASSERT_GT(m2->nv, m1->nv)
      << "the flex scene must add DOFs (forces the unified path)";
  mjData* d1 = mj_makeData(m1);  // hinge alone -> mj_ipcTree
  mjData* d2 =
      mj_makeData(m2);  // hinge + far cloth -> unified flex path (na_artic==1)
  mjtNum worst = 0;
  for (int s = 0; s < 400; s++) {
    mj_step(m1, d1);
    mj_step(m2, d2);
    worst = std::max(
        worst, std::abs(d1->qpos[0] -
                        d2->qpos[0]));  // qpos[0] is the hinge angle in both
    ASSERT_FALSE(std::isnan(d2->qpos[0])) << "NaN at step " << s;
  }
  EXPECT_LT(worst, 1e-9)
      << "hinge in the unified flex path must match mj_ipcTree (max diff "
      << worst << ")";
  mj_deleteData(d1);
  mj_deleteModel(m1);
  mj_deleteData(d2);
  mj_deleteModel(m2);
}

// the flag's option fences: each incompatible setting is rejected at the start
// of the step, with the other settings valid
TEST_F(IpcTest, RejectsIncompatibleOptions) {
  mjModel* m = Load(R"(
    <mujoco><option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
      <worldbody><body pos="0 0 1"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>)");
  mjData* d = mj_makeData(m);
  auto forward_error = MjuErrorMessageFrom(mj_forward);
  EXPECT_EQ(forward_error(m, d), "");

  m->opt.integrator = mjINT_EULER;
  EXPECT_THAT(forward_error(m, d),
              HasSubstr("IPC flex contact requires integrator='discrete'"));
  m->opt.integrator = mjINT_DISCRETE;

  m->opt.solver = mjSOL_CG;
  EXPECT_EQ(forward_error(m, d), "");
  m->opt.solver = mjSOL_PGS;
  EXPECT_THAT(forward_error(m, d),
              HasSubstr("IPC flex contact requires solver='Newton' or 'CG'"));
  m->opt.solver = mjSOL_NEWTON;

  m->opt.enableflags |= mjENBL_FWDINV;
  EXPECT_THAT(forward_error(m, d),
              HasSubstr("IPC flex contact does not support flag fwdinv"));
  m->opt.enableflags &= ~mjENBL_FWDINV;

  m->opt.enableflags |= mjENBL_SLEEP;
  EXPECT_THAT(forward_error(m, d),
              HasSubstr("IPC flex contact does not support flag sleep"));
  m->opt.enableflags &= ~mjENBL_SLEEP;

  EXPECT_EQ(forward_error(m, d), "");
  mj_deleteData(d);
  mj_deleteModel(m);
}

// IPC inner solves run under either primal solver (Newton or CG)
TEST_F(IpcTest, NewtonAndCGAgreeOnContactStep) {
  constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" iterations="200" tolerance="1e-10">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1" pos="0 0 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1" spacing="0.05 0.05 1"
                radius="0.005" mass="0.05" pos="0 0 0.004">
        <elasticity young="1e4" damping="0.01" thickness="0.005"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjModel* mn = Load(kXml);
  mjModel* mc = Load(kXml);
  ASSERT_THAT(mn, NotNull());
  ASSERT_THAT(mc, NotNull());
  mn->opt.solver = mjSOL_NEWTON;
  mc->opt.solver = mjSOL_CG;
  mjData* dn = mj_makeData(mn);
  mjData* dc = mj_makeData(mc);
  for (int s = 0; s < 5; s++) {
    mj_step(mn, dn);
    mj_step(mc, dc);
  }
  for (int i = 0; i < mn->nq; i++) {
    EXPECT_NEAR(dn->qpos[i], dc->qpos[i], MjTol(1e-6, 1e-4));
  }
  mj_deleteData(dc);
  mj_deleteData(dn);
  mj_deleteModel(mc);
  mj_deleteModel(mn);
}

// under the flag the collision pipeline does not generate the contacts the
// IPC step handles (dim-2 flex against static geometry, dim-2 flex against
// dim-2 flex), while flex against a moving body stays: a sheet resting on a
// static box with a ball on top
TEST_F(IpcTest, NativeRowsExcludedForIpcPairs) {
  mjModel* m = Load(R"(
    <mujoco><option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
      <worldbody>
        <geom name="table" type="box" size=".3 .3 .05" pos="0 0 .05"/>
        <flexcomp name="sheet" type="grid" dim="2" count="8 8 1" spacing=".04 .04 1" radius=".004"
                  mass=".05" pos="0 0 .13">
          <edge equality="true" solref=".004 1"/>
          <contact selfcollide="auto" contype="1" conaffinity="1" solref=".004 1"/>
        </flexcomp>
        <body pos="0 0 .25"><freejoint/><geom type="sphere" size=".03" mass=".2"/></body>
      </worldbody></mujoco>)");
  mjData* d = mj_makeData(m);
  int flex_static = 0, flex_moving = 0;
  for (int s = 0; s < 400; s++) {
    mj_step(m, d);
    for (int i = 0; i < d->ncon; i++) {
      const mjContact* c = d->contact + i;
      int fs = (c->flex[0] >= 0) != (c->flex[1] >= 0);  // exactly one flex side
      if (!fs) continue;
      int g = c->flex[0] >= 0 ? c->geom[1] : c->geom[0];
      int is_static = g >= 0 && m->body_weldid[m->geom_bodyid[g]] == 0;
      if (is_static)
        flex_static++;
      else if (c->exclude == 0)
        flex_moving++;
    }
  }
  EXPECT_EQ(flex_static, 0)
      << "sheet-vs-table contacts are the IPC step's: none is generated";
  EXPECT_GT(flex_moving, 0) << "ball-vs-sheet stays on the constraint solver";
  mj_deleteData(d);
  mj_deleteModel(m);
}

// geom types the IPC step cannot detect keep their native rows, so the sheet
// still rests on them
TEST_F(IpcTest, NativeRowsKeptForUnsupportedGeoms) {
  static constexpr char kModel[] = R"(
    <mujoco><option timestep="0.002" integrator="discrete" solver="Newton"><flag ipc="enable"/></option>
      <asset>
        <hfield name="hf" nrow="2" ncol="2" elevation="1 1 1 1" size=".2 .2 .1 .1"/>
        <mesh name="boxmesh" vertex="-.2 -.2 -.1  .2 -.2 -.1  -.2 .2 -.1  .2 .2 -.1
                                     -.2 -.2  .1  .2 -.2  .1  -.2 .2  .1  .2 .2  .1"/>
      </asset>
      <worldbody>
        <geom name="drum" type="%s" %s/>
        <flexcomp name="sheet" type="grid" dim="2" count="9 9 1" spacing=".03 .03 1" radius=".003"
                  mass=".05" pos="0 0 .5">
          <edge equality="true" solref=".004 1"/>
          <contact selfcollide="auto" contype="1" conaffinity="1" solref=".004 1"/>
        </flexcomp>
      </worldbody></mujoco>)";
  const char* geoms[][2] = {{"hfield", "hfield=\"hf\" pos=\"0 0 .3\""},
                            {"cylinder", "size=\".2 .1\" pos=\"0 0 .2\""},
                            {"ellipsoid", "size=\".2 .2 .1\" pos=\"0 0 .2\""},
                            {"box", "size=\".2 .2 .1\" pos=\"0 0 .2\""},
                            {"sdf", "mesh=\"boxmesh\" pos=\"0 0 .2\""}};
  for (const auto& g : geoms) {
    char xml[1024];
    snprintf(xml, sizeof(xml), kModel, g[0], g[1]);
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    int native = 0;
    for (int s = 0; s < 200; s++) {
      mj_step(m, d);
      native += d->ncon;
    }
    mjtNum zmin = 1;
    for (int v = 0; v < m->nflexvert; v++)
      zmin = mju_min(zmin, d->flexvert_xpos[3 * v + 2]);
    bool supported = mjc_GeomSupported(m->geom_type[0]);
    EXPECT_EQ(native > 0, !supported)
        << g[0] << ": native contacts only for unsupported types";
    EXPECT_GT(zmin, 0.25) << g[0] << ": the sheet rests on top";
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// a cloth coarser than a static curved geom rests on it with its edges and
// triangles, as on a capsule or box of the same size: no vertex comes near
TEST_F(IpcTest, CoarseClothRestsOnCurvedGeom) {
  static constexpr char kModel[] = R"(
    <mujoco><option timestep="0.004" integrator="discrete"/>
      <worldbody>
        <geom name="bar" %s/>
        <flexcomp name="sheet" type="grid" dim="2" count="6 6 1" spacing=".1 .1 1" radius=".003"
                  mass=".3" pos="0 0 .23">
          <contact ipc="true" selfcollide="none"/>
          <edge equality="true"/>
        </flexcomp>
      </worldbody></mujoco>)";
  const char* geoms[] = {
      // across the sheet, between two rows of vertices
      "type=\"capsule\" size=\".02 .4\" pos=\"0 0 .2\" euler=\"90 0 0\"",
      "type=\"cylinder\" size=\".02 .4\" pos=\"0 0 .2\" euler=\"90 0 0\"",
      "type=\"cylinder\" size=\".02 .4\" pos=\"0 0 .2\" euler=\"90 11.25 0\"",
      "type=\"ellipsoid\" size=\".02 .02 .4\" pos=\"0 0 .2\" euler=\"90 0 0\"",
      "type=\"ellipsoid\" size=\".4 .02 .02\" pos=\"0 0 .2\" euler=\"0 0 90\"",
  };
  for (const char* geom : geoms) {
    char xml[1024];
    snprintf(xml, sizeof(xml), kModel, geom);
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    int bar = mj_name2id(m, mjOBJ_GEOM, "bar");

    // the two columns of vertices on either side of the bar's highest line,
    // and their mean height
    mjtNum zmid = 1;
    for (int s = 0; s < 75; s++) {
      mj_step(m, d);
      EXPECT_EQ(d->ncon, 0) << geom;
      mjtNum z = 0;
      for (int v = 0; v < m->nflexvert; v++) {
        const mjtNum* x = d->flexvert_xpos + 3 * v;
        if (v / 6 == 2 || v / 6 == 3) z += x[2] / 12;
        EXPECT_GT(mjc_GeomDist(m, d, bar, d->geom_xpos + 3 * bar,
                               d->geom_xmat + 9 * bar, x, nullptr, mjMAXVAL),
                  0) << geom << " vertex " << v << " at step " << s;
      }
      zmid = mju_min(zmid, z);
    }
    EXPECT_GT(zmid, 0.2) << geom << ": the sheet passed through";
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// a rope keeps its native contacts with a static cylinder when a cloth in the
// same model gives that cylinder features
TEST_F(IpcTest, RopeStaysNativeOnCurvedGeomBesideCloth) {
  static constexpr char kModel[] = R"(
    <mujoco><option timestep="0.002" integrator="discrete"/>
      <worldbody>
        <geom name="bar" type="cylinder" size=".02 .4" pos="0 0 .1" euler="90 0 0"/>
        <flexcomp name="rope" type="direct" dim="1" radius=".005" mass=".02"
                  point="-.06 .3 .14  .06 .3 .14" element="0 1">
          <contact ipc="true"/>
          <edge equality="true" solref=".004 1"/>
        </flexcomp>%s
      </worldbody></mujoco>)";
  static constexpr char kCloth[] = R"(
        <flexcomp name="sheet" type="grid" dim="2" count="4 4 1" spacing=".1 .1 1" radius=".003"
                  mass=".1" pos="0 -.2 .14">
          <contact ipc="true" selfcollide="none" contype="2" conaffinity="1"/>
          <edge equality="true"/>
        </flexcomp>)";
  mjtNum z[2];
  for (int cloth = 0; cloth < 2; cloth++) {
    char xml[2048];
    snprintf(xml, sizeof(xml), kModel, cloth ? kCloth : "");
    mjModel* m = Load(xml);
    mjData* d = mj_makeData(m);
    int native = 0;
    for (int s = 0; s < 120; s++) {
      mj_step(m, d);
      native += d->ncon;
    }
    EXPECT_GT(native, 0);
    z[cloth] = 0.5 * (d->flexvert_xpos[2] + d->flexvert_xpos[5]);
    EXPECT_GT(z[cloth], 0.115);
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  EXPECT_NEAR(z[0], z[1], MjTol(1e-4, 1e-3));
}

// mj_effMulAdd's measured stack use stays within mj_effMulAddScratch on both
// matrix-free fallback paths: a bending-only 2D flex and a 3D trilinear
// interpolated flex, each parented to a hinged body so neither assembles into
// efm_K.
TEST_F(IpcTest, MulAddScratchBounds) {
  static constexpr char kBendStretch[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep=".002"/>
    <worldbody>
      <body name="root" pos="0 0 .5">
        <joint type="hinge"/>
        <geom type="sphere" size=".02" mass=".1"/>
        <flexcomp name="sheet" type="grid" dim="2" count="4 4 1"
                  spacing=".05 .05 1" radius=".005" mass=".1">
          <contact selfcollide="none"/>
          <elasticity young="1e4" thickness="1e-2" elastic2d="bend"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  static constexpr char kInterp[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep=".002"/>
    <worldbody>
      <body name="root" pos="0 0 .5">
        <joint type="hinge"/>
        <geom type="sphere" size=".02" mass=".1"/>
        <flexcomp name="solid" type="grid" dim="3" dof="trilinear"
                  count="4 4 4" spacing=".05 .05 .05" radius=".005" mass=".1">
          <contact selfcollide="none"/>
          <elasticity young="1e4"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";

  for (const char* xml : {kBendStretch, kInterp}) {
    mjModel* m = Load(xml);
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    mj_forward(m, d);
    ASSERT_TRUE(d->efm_active);
    EXPECT_EQ(d->nefmK, 0);

    size_t budget = mj_effMulAddScratch(m, d);
    EXPECT_GT(budget, 0u);

    std::vector<mjtNum> vec(m->nv, 1.0), res(m->nv, 0.0);
    size_t parena0 = d->parena, maxarena0 = d->maxuse_arena;
    ASSERT_EQ(d->pstack, 0u);
    ASSERT_LE(parena0 + budget, d->narena);

    // cap the free stack at budget bytes: any unbudgeted allocation overflows
    d->parena = d->narena - budget;
    d->maxuse_stack = 0;
    mj_effMulAdd(m, d, res.data(), vec.data(), /*flg_contact=*/1);
    d->parena = parena0;
    d->maxuse_arena = maxarena0;

    EXPECT_GT(d->maxuse_stack, 0u);
    EXPECT_LE(d->maxuse_stack, budget);
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

//--------------------------- sparse metric factor ----------------------------

// two 2D sheets that collide (the lower one pinned), under the IPC step
static constexpr char kSheets[] = R"(
<mujoco>
  <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">
    <flag ipc="enable"/>
  </option>
  <worldbody>
    <flexcomp name="lower" type="grid" dim="2" count="9 9 1" spacing=".04 .04 1"
              radius=".004" mass=".3" pos="0 0 .2">
      <contact selfcollide="auto"/>
      <elasticity young="1e5" poisson=".2" thickness="2e-3" elastic2d="both" damping="1e-4"/>
      <pin id="0 8 72 80"/>
    </flexcomp>
    <flexcomp name="upper" type="grid" dim="2" count="5 5 1" spacing=".04 .04 1"
              radius=".004" mass=".1" pos="0 0 .27">
      <contact selfcollide="auto"/>
      <elasticity young="1e5" poisson=".2" thickness="2e-3" elastic2d="both" damping="1e-4"/>
    </flexcomp>
  </worldbody>
</mujoco>
)";

// one pinned sheet with no contact
static constexpr char kHanging[] = R"(
<mujoco>
  <option timestep="0.002" integrator="discrete" solver="Newton" iterations="400">
    <flag ipc="enable"/>
  </option>
  <worldbody>
    <flexcomp name="sheet" type="grid" dim="2" count="9 9 1" spacing=".04 .04 1"
              radius=".004" mass=".3" pos="0 0 .5">
      <contact selfcollide="none"/>
      <elasticity young="1e5" poisson=".2" thickness="2e-3" elastic2d="both" damping="1e-4"/>
      <pin id="0 8"/>
    </flexcomp>
  </worldbody>
</mujoco>
)";

// the last step analysed, reserved and factored the sparse metric factor
static bool FactorUsed(const mjData* d) {
  return d->nefmdof && d->nefmL > 0 && d->efm_L[0] == 1;
}

// the last step used the qH diagonal fallback rather than the sparse factor
static bool BlocksUsed(const mjData* d) {
  return d->nefmdof && (d->nefmL == 0 || d->efm_L[0] != 1);
}

// the vertices in the model's ordering
static int OrderedVertices(const mjModel* m) {
  int n = 0;
  for (int t = 0; t < m->nefmCvert; t++) {
    n += m->efmC_perm[t] >= 0;
  }
  return n;
}

// a copy of m without the ordering, as mj_setConst leaves it when it cannot
// order: steps use the blocks
static mjModel* BlocksCopy(const mjModel* m) {
  mjModel* mb = mj_copyModel(nullptr, m);
  for (int t = 0; t < mb->nefmCvert; t++) {
    mb->efmC_perm[t] = -1;
  }
  return mb;
}

static bool SameState(const mjModel* m, const mjData* a, const mjData* b) {
  return !memcmp(a->qpos, b->qpos, sizeof(mjtNum) * m->nq) &&
         !memcmp(a->qvel, b->qvel, sizeof(mjtNum) * m->nv) &&
         !memcmp(a->qacc, b->qacc, sizeof(mjtNum) * m->nv);
}

// the sparse factor and the 3x3 blocks precondition the same solves: from the
// same state, one step gives the same accelerations up to the solver tolerances
TEST_F(IpcTest, SparseFactorMatchesBlocks) {
  // converge the constraint solve rather than cap it
  std::string xml(kSheets);
  size_t pos = xml.find("iterations=\"400\"");
  xml.replace(pos, std::string("iterations=\"400\"").size(),
              "iterations=\"4000\" tolerance=\"1e-12\"");
  mjModel* m = Load(xml.c_str());
  ASSERT_THAT(m, NotNull());
  ASSERT_GT(OrderedVertices(m), 0);
  mjModel* mb = BlocksCopy(m);
  mjData* d = mj_makeData(m);
  mjData* db = mj_makeData(mb);

  bool contact = false;
  mjtNum rel = 0, rel_smooth = 0;
  for (int s = 0; s < 150; s++) {
    mj_copyData(db, mb, d);
    mj_step(m, d);
    mj_step(mb, db);
    ASSERT_TRUE(FactorUsed(d)) << "step " << s;
    ASSERT_TRUE(BlocksUsed(db)) << "step " << s;
    contact = contact || mju_norm(d->qfrc_constraint, m->nv) > 0;

    mjtNum scale = 0, diff = 0, scale_s = 0, diff_s = 0;
    for (int i = 0; i < m->nv; i++) {
      scale = mju_max(scale, mju_abs(db->qacc[i]));
      diff = mju_max(diff, mju_abs(d->qacc[i] - db->qacc[i]));
      scale_s = mju_max(scale_s, mju_abs(db->qacc_smooth[i]));
      diff_s = mju_max(diff_s, mju_abs(d->qacc_smooth[i] - db->qacc_smooth[i]));
    }
    rel = mju_max(rel, diff / scale);
    rel_smooth = mju_max(rel_smooth, diff_s / scale_s);
  }
  EXPECT_LE(rel_smooth, MjTol(2e-11, 2e-4)) << "qacc_smooth";
  EXPECT_LE(rel, MjTol(1e-4, 2e-4)) << "qacc";
  EXPECT_TRUE(contact) << "the sheets must collide";

  mj_deleteData(db);
  mj_deleteData(d);
  mj_deleteModel(mb);
  mj_deleteModel(m);
}

// for a 2D flex the factor applies whatever the IPC flag, cone and solver: it
// serves qacc_smooth, and CG preconditions with folded blocks of its own
TEST_F(IpcTest, SparseFactorFollowsIpcFlagAndSolver) {
  mjModel* m = Load(kHanging);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);

  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));
  m->opt.enableflags &= ~mjENBL_IPC;
  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));
  m->opt.cone = mjCONE_ELLIPTIC;
  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));
  m->opt.cone = mjCONE_PYRAMIDAL;
  m->opt.solver = mjSOL_CG;
  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));
  m->opt.solver = mjSOL_NEWTON;
  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));

  mj_deleteData(d);
  mj_deleteModel(m);
}

// the ordering survives a binary save and load
TEST_F(IpcTest, SparseFactorSaveLoad) {
  mjModel* m = Load(kSheets);
  ASSERT_THAT(m, NotNull());
  ASSERT_GT(OrderedVertices(m), 0);
  std::vector<char> buffer(mj_sizeModel(m));
  mj_saveModel(m, nullptr, buffer.data(), buffer.size());
  mjModel* ml = mj_loadModelBuffer(buffer.data(), buffer.size());
  ASSERT_THAT(ml, NotNull());
  EXPECT_EQ(ml->nefmCvert, m->nefmCvert);
  EXPECT_EQ(memcmp(ml->efmC_perm, m->efmC_perm, sizeof(int) * m->nefmCvert), 0);

  mjData* d = mj_makeData(m);
  mjData* dl = mj_makeData(ml);
  for (int s = 0; s < 50; s++) {
    mj_step(m, d);
    mj_step(ml, dl);
  }
  EXPECT_TRUE(FactorUsed(dl));
  EXPECT_TRUE(SameState(m, d, dl));

  mj_deleteData(dl);
  mj_deleteData(d);
  mj_deleteModel(ml);
  mj_deleteModel(m);
}

// a model compiled without the IPC flag has the ordering too: CG without IPC
// uses the factor, and so does enabling the flag at run time
TEST_F(IpcTest, SparseFactorWithoutCompileTimeIpc) {
  std::string xml(kHanging);
  xml.erase(xml.find("<flag ipc=\"enable\"/>"),
            std::string("<flag ipc=\"enable\"/>").size());
  mjModel* m = Load(xml.c_str());
  ASSERT_THAT(m, NotNull());
  EXPECT_GT(OrderedVertices(m), 0);
  mjData* d = mj_makeData(m);
  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));
  m->opt.enableflags |= mjENBL_IPC;
  mj_step(m, d);
  EXPECT_TRUE(FactorUsed(d));
  EXPECT_FALSE(d->warning[mjWARN_BADQACC].number);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// each model carries its own ordering: two models step interleaved, and a copy
// outlives its source, each matching a freshly compiled reference bitwise
TEST_F(IpcTest, SparseFactorModelCopies) {
  mjModel* a = Load(kSheets);
  mjModel* b = Load(kHanging);
  ASSERT_THAT(a, NotNull());
  ASSERT_THAT(b, NotNull());
  ASSERT_GT(OrderedVertices(a), 0);
  ASSERT_GT(OrderedVertices(b), 0);
  mjModel* c = mj_copyModel(nullptr, a);

  // the copy owns an equal ordering
  EXPECT_EQ(c->nefmCvert, a->nefmCvert);
  EXPECT_NE(c->efmC_perm, a->efmC_perm);
  EXPECT_EQ(memcmp(c->efmC_perm, a->efmC_perm, sizeof(int) * a->nefmCvert), 0);
  mj_deleteModel(a);

  mjModel* ra = Load(kSheets);
  mjModel* rb = Load(kHanging);
  mjData* dc = mj_makeData(c);
  mjData* db = mj_makeData(b);
  mjData* dra = mj_makeData(ra);
  mjData* drb = mj_makeData(rb);
  for (int s = 0; s < 100; s++) {
    mj_step(c, dc);
    mj_step(b, db);
  }
  for (int s = 0; s < 100; s++) {
    mj_step(ra, dra);
  }
  for (int s = 0; s < 100; s++) {
    mj_step(rb, drb);
  }
  EXPECT_TRUE(FactorUsed(dc));
  EXPECT_TRUE(FactorUsed(db));
  EXPECT_TRUE(SameState(c, dc, dra));
  EXPECT_TRUE(SameState(b, db, drb));

  mj_deleteData(drb);
  mj_deleteData(dra);
  mj_deleteData(db);
  mj_deleteData(dc);
  mj_deleteModel(rb);
  mj_deleteModel(ra);
  mj_deleteModel(c);
  mj_deleteModel(b);
}

// an arena too small for the factor, but large enough for the blocks: the
// blocks, with a warning, and the blocks' results
TEST_F(IpcTest, SparseFactorSmallArena) {
  // a larger sheet: the factor's arena use grows faster than the blocks'
  std::string xml(kHanging);
  xml.replace(xml.find("count=\"9 9 1\""),
              std::string("count=\"9 9 1\"").size(), "count=\"15 15 1\"");
  xml.replace(xml.find("<pin id=\"0 8\"/>"),
              std::string("<pin id=\"0 8\"/>").size(), "<pin id=\"0 14\"/>");
  mjModel* m = Load(xml.c_str());
  ASSERT_THAT(m, NotNull());
  ASSERT_GT(OrderedVertices(m), 0);
  mjModel* mb = BlocksCopy(m);

  // peak arena use of each path (without the ASAN red zones)
  auto peak = [](const mjModel* model, bool factor) {
    mjData* data = mj_makeData(model);
    for (int s = 0; s < 20; s++) {
      mj_step(model, data);
    }
    EXPECT_TRUE(factor ? FactorUsed(data) : BlocksUsed(data));
    size_t maxuse = data->maxuse_arena;
    mj_deleteData(data);
    return maxuse;
  };
  // under Newton with a large default arena, BlocksCopy uses effSolveNewton
  // (full sparse Cholesky on the stack, larger than the AMD-ordered effChol);
  // probe the qH-block fallback floor under CG, then test small-arena overflow
  // under Newton
  mb->opt.solver = mjSOL_CG;
  size_t blocks = peak(mb, false);
  mb->opt.solver = mjSOL_NEWTON;
  size_t factor = peak(m, true);
  ASSERT_GT(factor, blocks);

  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  m->narena = mb->narena = blocks + (factor - blocks) / 3;
  mjData* d = mj_makeData(m);
  mjData* db = mj_makeData(mb);
  for (int s = 0; s < 20; s++) {
    mj_step(m, d);
    mj_step(mb, db);
    ASSERT_TRUE(BlocksUsed(d)) << "step " << s;
  }
  EXPECT_GT(d->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_FALSE(db->warning[mjWARN_CNSTRFULL].number);
  EXPECT_TRUE(SameState(m, d, db));

  mj_deleteData(db);
  mj_deleteData(d);
  mj_deleteModel(mb);
  mj_deleteModel(m);
}

// threads stepping their own mjData on one model match a serial run
TEST_F(IpcTest, SparseFactorThreads) {
  mjModel* m = Load(kSheets);
  ASSERT_THAT(m, NotNull());
  constexpr int kThreads = 4;
  constexpr int kSteps = 60;

  mjData* ref = mj_makeData(m);
  for (int s = 0; s < kSteps; s++) {
    mj_step(m, ref);
  }

  std::vector<mjData*> d(kThreads);
  for (int t = 0; t < kThreads; t++) {
    d[t] = mj_makeData(m);
  }
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; t++) {
    threads.emplace_back([m, dt = d[t]]() {
      for (int s = 0; s < kSteps; s++) {
        mj_step(m, dt);
      }
    });
  }
  for (std::thread& th : threads) {
    th.join();
  }
  for (int t = 0; t < kThreads; t++) {
    EXPECT_TRUE(FactorUsed(d[t])) << "thread " << t;
    EXPECT_TRUE(SameState(m, d[t], ref)) << "thread " << t;
    mj_deleteData(d[t]);
  }

  mj_deleteData(ref);
  mj_deleteModel(m);
}

// a stiffness edited at run time changes the efm_K pattern: the next step
// analyses the new pattern under the model's ordering, restricted to the
// remaining vertices, silently
TEST_F(IpcTest, SparseFactorPatternChange) {
  // the upper sheet's stencils are its stretch elements only
  std::string xml(kSheets);
  size_t upper = xml.find("name=\"upper\"");
  size_t pos = xml.find("elastic2d=\"both\"", upper);
  xml.replace(pos, std::string("elastic2d=\"both\"").size(),
              "elastic2d=\"stretch\"");
  mjModel* m = Load(xml.c_str());
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  mj_step(m, d);
  ASSERT_TRUE(FactorUsed(d));
  int nb = d->nefmdof;

  // without its stretch stiffness, the upper sheet leaves efm_K
  m->flex_stiffness[m->flex_stiffnessadr[1]] = 0;
  for (int s = 0; s < 3; s++) {
    mj_step(m, d);
    EXPECT_TRUE(FactorUsed(d)) << "step " << s;
    EXPECT_LT(d->nefmdof, nb);
  }
  int nw = 0;
  for (int i = 0; i < mjNWARNING; i++) {
    nw += d->warning[i].number;
  }
  EXPECT_EQ(nw, 0);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// the coverage rules: the compiler sizes the ordering for models with a 2D flex
// or an elastic rod, mj_setConst orders the vertices of the engine's own
// stencils, and models with a covered 3D flex use the blocks for the metric. A
// 2D flex uses the metric's sparse factor under Newton, and the 3x3 blocks
// under CG
TEST_F(IpcTest, SparseFactorCoverage) {
  static constexpr char kTemplate[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" iterations="400" %s>
      %s
    </option>
    <worldbody>
      %s
    </worldbody>
  </mujoco>
  )";
  static constexpr char kCG[] = R"(solver="CG")";
  static constexpr char kNewton[] = R"(solver="Newton")";
  static constexpr char kIpc[] = R"(<flag ipc="enable"/>)";
  static constexpr char kSheet[] = R"(
      <flexcomp name="sheet" type="grid" dim="2" count="7 6 1" spacing=".04 .04 1"
                radius=".004" mass=".3" pos="0 0 .5">
        <contact selfcollide="none"/>
        <elasticity young="1e5" poisson=".2" thickness="2e-3" elastic2d="%s"/>
        %s
      </flexcomp>)";
  static constexpr char kSecond[] = R"(
      <flexcomp name="second" type="grid" dim="2" count="4 5 1" spacing=".04 .04 1"
                radius=".004" mass=".1" pos="1 0 .5">
        <contact selfcollide="none"/>
        <elasticity young="1e4" poisson=".3" thickness="2e-3"/>
      </flexcomp>)";
  static constexpr char kCable[] = R"(
      <flexcomp name="cable" type="grid" dim="1" count="8 1 1" spacing=".04 1 1"
                radius=".004" mass=".1" pos="0 1 .5">
        <contact selfcollide="none"/>
      </flexcomp>)";
  static constexpr char kRod[] = R"(
      <flexcomp name="rod" type="grid" dim="1" count="8 1 1" spacing=".04 1 1"
                radius=".004" mass=".1" pos="0 1 .5">
        <contact selfcollide="none"/>
        <elasticity young="1e5"/>
      </flexcomp>)";
  static constexpr char kSolid[] = R"(
      <flexcomp name="solid" type="grid" dim="3" count="3 3 3" spacing=".04 .04 .04"
                radius=".004" mass=".1" pos="0 -1 .5">
        <contact selfcollide="none"/>
        <elasticity young="1e4" poisson=".2"/>
      </flexcomp>)";
  static constexpr char kHinge[] = R"(
      <body pos="0 2 1"><joint type="hinge"/><geom size=".05"/></body>)";

  auto sheet = [&](const char* elastic2d, const char* pin) {
    char buf[1024];
    snprintf(buf, sizeof(buf), kSheet, elastic2d, pin);
    return std::string(buf);
  };
  struct Case {
    std::string name;
    std::string attrs;
    std::string option;
    std::string bodies;
    bool sized;  // the model has ordering slots
    bool used;   // the step uses the factor (efm_K is assembled)
  };
  std::vector<Case> cases = {
      {"stretch and bending", kNewton, kIpc, sheet("both", ""), true, true},
      {"pins", kNewton, kIpc, sheet("both", R"(<pin id="0 6 35 41"/>)"), true,
       true},
      {"stretch only", kNewton, kIpc, sheet("stretch", ""), true, true},
      {"bending only", kNewton, kIpc, sheet("bend", ""), true, true},
      {"two sheets", kNewton, kIpc, sheet("both", "") + kSecond, true, true},
      {"joint before the sheet", kNewton, kIpc,
       std::string(kHinge) + sheet("both", ""), true, true},
      {"sheet and cable", kNewton, kIpc, sheet("both", "") + kCable, true,
       true},
      {"sheet and elastic rod", kNewton, kIpc, sheet("both", "") + kRod, true,
       true},
      {"elastic rod, no IPC", kCG, "", kRod, true, true},
      {"sheet and elastic rod, no IPC", kCG, "", sheet("both", "") + kRod, true,
       true},
      {"sheet and solid", kNewton, kIpc, sheet("both", "") + kSolid, true,
       false},
      {"solid", kNewton, kIpc, kSolid, true, false},
      {"no IPC, CG", kCG, "", sheet("both", ""), true, true},
      {"no IPC, two sheets, CG", kCG, "", sheet("both", "") + kSecond, true,
       true},
      {"no IPC, Newton", kNewton, "", sheet("both", ""), true, true},
      {"no IPC, Newton elliptic", R"(solver="Newton" cone="elliptic")", "",
       sheet("both", ""), true, true},
      {"no IPC, elliptic", R"(solver="CG" cone="elliptic")", "",
       sheet("both", ""), true, true},
      {"no IPC, sleep", kCG, R"(<flag sleep="enable"/>)", sheet("both", ""),
       true, true},
      {"elastic rod, no IPC, Newton", kNewton, "", kRod, true, true},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    char xml[4096];
    snprintf(xml, sizeof(xml), kTemplate, c.attrs.c_str(), c.option.c_str(),
             c.bodies.c_str());
    mjModel* m = Load(xml);
    ASSERT_THAT(m, NotNull());
    EXPECT_EQ(m->nefmCvert > 0, c.sized);
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 3; s++) {
      mj_step(m, d);
    }
    if (c.used) {
      EXPECT_TRUE(FactorUsed(d));
      // the model's ordering holds exactly the step's covered vertices
      EXPECT_EQ(OrderedVertices(m), d->nefmdof);
      // the factor holds at least the covered matrix's lower block triangles
      EXPECT_GE(d->nefmL, 6 * d->nefmdof);
    } else {
      EXPECT_FALSE(FactorUsed(d));
    }
    EXPECT_FALSE(d->warning[mjWARN_BADQACC].number);
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// each budgeted frame (mj_effCholSetConst and effCholReserve/effCholEnsure)
// fits within the exact narena where its avail >= need gate first passes
TEST_F(IpcTest, SparseFactorScratchBounds) {
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("flag 'ipc' is deprecated")))
      .Times(::testing::AnyNumber())
      .WillRepeatedly(::testing::Return());
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  auto min_arena = [](mjModel* m, size_t lo, auto passes) {
    size_t orig = m->narena;
    size_t hi = orig;
    while (lo < hi) {
      size_t mid = lo + (hi - lo) / 2;
      m->narena = mid;
      mjData* d = mj_makeData(m);
      bool ok = passes(m, d);
      EXPECT_LE(d->maxuse_arena, d->narena);
      mj_deleteData(d);
      if (ok) {
        hi = mid;
      } else {
        lo = mid + 1;
      }
    }
    m->narena = lo;
    mjData* d = mj_makeData(m);
    EXPECT_TRUE(passes(m, d));
    EXPECT_EQ(d->warning[mjWARN_CNSTRFULL].number, 0);
    EXPECT_LE(d->maxuse_arena, d->narena);
    mj_deleteData(d);
    m->narena = orig;
  };

  for (const char* xml : {kSheets, kHanging}) {
    mjModel* m = Load(xml);
    ASSERT_THAT(m, NotNull());
    mjModel* mb = BlocksCopy(m);
    mjData* db = mj_makeData(mb);
    for (int s = 0; s < 15; s++) {
      mj_step(mb, db);
    }
    size_t blocks_peak = db->maxuse_arena;
    mj_deleteData(db);
    mj_deleteModel(mb);

    // 1. mj_effCholSetConst: exact minimum arena for ordering the stencils
    min_arena(m, 64, [](mjModel* model, mjData* d) {
      std::fill_n(model->efmC_perm, model->nefmCvert, -1);
      mj_effCholSetConst(model, d);
      return OrderedVertices(model) > 0 &&
             d->warning[mjWARN_CNSTRFULL].number == 0;
    });

    // 2. effCholReserve + effCholEnsure + effCholApply: exact minimum arena
    // for reserving, factoring, and applying the step's sparse factor
    min_arena(m, blocks_peak, [](mjModel* model, mjData* d) {
      mj_forward(model, d);
      if (!FactorUsed(d) || d->warning[mjWARN_CNSTRFULL].number) {
        return false;
      }
      std::vector<mjtNum> b(model->nv, 1), x(model->nv, 0);
      mj_effPrec(model, d, x.data(), b.data());
      return d->nefmL > 0 && d->efm_L[0] == 1 &&
             d->warning[mjWARN_CNSTRFULL].number == 0;
    });

    // 3. sweep narena across the full mj_step solve path from blocks_peak up to
    // the sparse-factor peak: warnings are expected, but no arena overflow
    mjData* ref = mj_makeData(m);
    for (int s = 0; s < 15; s++) {
      mj_step(m, ref);
    }
    ASSERT_TRUE(FactorUsed(ref));
    mjData* ds = mj_makeData(m);
    for (int s = 0; s < 15; s++) {
      mj_step(m, ds);
    }
    size_t overhead = mj_stackBytes(1, 1) - 1;
    size_t lo_step = blocks_peak + 128 * overhead;
    size_t hi_step = ds->maxuse_arena + 128 * overhead;
    mj_deleteData(ds);
    size_t orig = m->narena;
    for (int k = 0; k <= 32; k++) {
      m->narena =
          lo_step + (hi_step > lo_step ? ((hi_step - lo_step) * k) / 32 : 0);
      mjData* d = mj_makeData(m);
      mju_copy(d->qpos, ref->qpos, m->nq);
      mju_copy(d->qvel, ref->qvel, m->nv);
      mj_step(m, d);
      EXPECT_LE(d->maxuse_arena, d->narena);
      mj_deleteData(d);
    }
    m->narena = orig;

    mj_deleteData(ref);
    mj_deleteModel(m);
  }
}

TEST_F(IpcTest, SingleAndMultiThreadedMatch) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              iterations="50" tolerance="1e-10">
        <flag ipc="enable"/>
      </option>
      <size memory="16M"/>
      <worldbody>
        <geom type="plane" size="2 2 0.05"/>
        <geom type="box" pos="0 0 0.04" size="0.12 0.12 0.04"/>
        <flexcomp name="s1" type="grid" dim="2" count="6 6 1"
                  spacing="0.03 0.03 0.03" pos="0 0 0.081"
                  radius="0.004" mass="0.1">
          <contact selfcollide="auto"/>
          <elasticity young="5e3" poisson="0.3" thickness="0.002"/>
        </flexcomp>
        <flexcomp name="s2" type="grid" dim="2" count="6 6 1"
                  spacing="0.03 0.03 0.03" pos="0.01 -0.01 0.083"
                  radius="0.004" mass="0.1">
          <contact selfcollide="auto"/>
          <elasticity young="5e3" poisson="0.3" thickness="0.002"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  mjModel* mt = Load(kXml);
  mjData* d = mj_makeData(m);
  mjData* dt = mj_makeData(mt);
  mju_threadpool(dt, 4);

  for (int s = 0; s < 25; s++) {
    mj_step(m, d);
    mj_step(mt, dt);
  }
  EXPECT_GT(mju_norm(d->qfrc_constraint, m->nv), 0);
  EXPECT_EQ(std::memcmp(d->qpos, dt->qpos, sizeof(mjtNum) * m->nq), 0);
  EXPECT_EQ(std::memcmp(d->qvel, dt->qvel, sizeof(mjtNum) * m->nv), 0);
  EXPECT_EQ(std::memcmp(d->qacc, dt->qacc, sizeof(mjtNum) * m->nv), 0);
  EXPECT_EQ(std::memcmp(d->qfrc_constraint, dt->qfrc_constraint,
                        sizeof(mjtNum) * m->nv),
            0);
  EXPECT_EQ(std::memcmp(d->flexvert_lambda, dt->flexvert_lambda,
                        sizeof(mjtNum) * m->nflexvert),
            0);
  EXPECT_EQ(std::memcmp(d->flexvert_conage, dt->flexvert_conage,
                        sizeof(int) * m->nflexvert),
            0);

  // Block-pool overflow in threaded mjc_candidates still merges the collected
  // blocks onto the arena instead of discarding all candidates.
  mock_warning_handler.ExpectWarnings("IPC: arena full");
  mock_warning_handler.ExpectWarnings("Too many contacts");
  int nfv = mt->nflexvert;
  std::vector<mjtNum> radii(nfv, mt->flex_radius[0]);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  int flist[2] = {0, 1};
  int fxadr[2] = {0, mt->flex_vertnum[0]};
  for (int v = 0; v < nfv; v++) {
    fidx[v] = v;
    pt2flex[v] = v >= fxadr[1] ? 1 : 0;
  }
  size_t saved_parena = dt->parena;
  mjcFlexPair* cand_full = nullptr;
  int nfull = mjc_candidates(
      mt, dt, dt->flexvert_xpos, nullptr, nullptr, nullptr, nullptr, 0, 0,
      radii.data(), 0.2, 0.2, dt->flexvert_xpos, dt->flexvert_xpos, 0.05, nfv,
      nfv, fidx.data(), nullptr, flist, fxadr, 2, pt2flex.data(), &cand_full);
  dt->parena = saved_parena;
  EXPECT_GT(nfull, 128);

  mj_markStack(dt);
  size_t keep = 16384;
  size_t avail = dt->narena - dt->pstack - dt->parena;
  if (avail > keep) {
    mj_stackAllocByte(dt, avail - keep, 1);
  }
  mjcFlexPair* cand_part = nullptr;
  int npart = mjc_candidates(
      mt, dt, dt->flexvert_xpos, nullptr, nullptr, nullptr, nullptr, 0, 0,
      radii.data(), 0.2, 0.2, dt->flexvert_xpos, dt->flexvert_xpos, 0.05, nfv,
      nfv, fidx.data(), nullptr, flist, fxadr, 2, pt2flex.data(), &cand_part);
  mj_freeStack(dt);
  dt->parena = saved_parena;
  EXPECT_GT(npart, 0);
  EXPECT_LT(npart, nfull);
  EXPECT_NE(cand_part, nullptr);

  mj_deleteData(dt);
  mj_deleteModel(mt);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// The active-set merge identifies a pair by role-aware canonical indices: a
// permutation within a role is the same pair, while distinct pairs sharing an
// index multiset (e.g. geom edge 1 vs flex edge (2,3) and geom edge 2 vs flex
// edge (1,3)) are kept apart.
TEST_F(IpcTest, MergeActiveSetDedupsByPairIdentity) {
  mjModel* m = Load("<mujoco/>");
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);

  auto count = [&](mjcFlexPair a, mjcFlexPair b) {
    mjcFlexPair pairs[2] = {a, b};
    return mj_ipcCountDistinct(d, pairs, 2, nullptr, 0);
  };

  // geom edge vs flex edge: {feature, a, b, 0}
  EXPECT_EQ(count({mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 0},
                  {mjcGEOM_EDGE_EDGE, {2, 1, 3, 0}, 0}),
            2);
  EXPECT_EQ(count({mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 0},
                  {mjcGEOM_EDGE_EDGE, {1, 3, 2, 0}, 0}),
            1);
  EXPECT_EQ(count({mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 0},
                  {mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 1}),
            2);

  // geom corner/sphere vs 1D flex edge: {feature, a, b, 0}
  EXPECT_EQ(count({mjcGEOM_CORNER_EDGE, {1, 2, 3, 0}, 0},
                  {mjcGEOM_CORNER_EDGE, {2, 1, 3, 0}, 0}),
            2);
  EXPECT_EQ(count({mjcGEOM_CORNER_EDGE, {1, 2, 3, 0}, 0},
                  {mjcGEOM_CORNER_EDGE, {1, 3, 2, 0}, 0}),
            1);
  EXPECT_EQ(count({mjcGEOM_CORNER_EDGE, {1, 2, 3, 0}, 0},
                  {mjcGEOM_CORNER_EDGE, {1, 2, 3, 0}, 1}),
            2);

  // geom corner vs flex triangle: {feature, A, B, C}
  EXPECT_EQ(count({mjcGEOM_CORNER_TRI, {0, 1, 2, 3}, 0},
                  {mjcGEOM_CORNER_TRI, {1, 0, 2, 3}, 0}),
            2);
  EXPECT_EQ(count({mjcGEOM_CORNER_TRI, {0, 1, 2, 3}, 0},
                  {mjcGEOM_CORNER_TRI, {0, 3, 1, 2}, 0}),
            1);

  // flex vertex vs flex triangle: {v, A, B, C}
  EXPECT_EQ(count({mjcFLEX_VERT_TRI, {1, 2, 3, 4}, -1},
                  {mjcFLEX_VERT_TRI, {2, 1, 3, 4}, -1}),
            2);
  EXPECT_EQ(count({mjcFLEX_VERT_TRI, {1, 2, 3, 4}, -1},
                  {mjcFLEX_VERT_TRI, {1, 4, 3, 2}, -1}),
            1);

  // flex edge vs flex edge: {a1, b1, a2, b2}
  EXPECT_EQ(count({mjcFLEX_EDGE_EDGE, {1, 2, 3, 4}, -1},
                  {mjcFLEX_EDGE_EDGE, {1, 3, 2, 4}, -1}),
            2);
  EXPECT_EQ(count({mjcFLEX_EDGE_EDGE, {1, 2, 3, 4}, -1},
                  {mjcFLEX_EDGE_EDGE, {4, 3, 2, 1}, -1}),
            1);

  // flex vertex vs geom surface: {vertex, 0, 0, 0}; differing idx[1..3]
  // deduplicate
  EXPECT_EQ(count({mjcFLEX_VERT_GEOM, {1, 0, 0, 0}, 0},
                  {mjcFLEX_VERT_GEOM, {1, 2, 3, 4}, 0}),
            1);
  EXPECT_EQ(count({mjcFLEX_VERT_GEOM, {1, 0, 0, 0}, 0},
                  {mjcFLEX_VERT_GEOM, {2, 0, 0, 0}, 0}),
            2);
  EXPECT_EQ(count({mjcFLEX_VERT_GEOM, {1, 0, 0, 0}, 0},
                  {mjcFLEX_VERT_GEOM, {1, 0, 0, 0}, 1}),
            2);

  // step 1: non-empty old active set deduplication and old vs candidate merge
  auto merge_count = [&](const std::vector<mjcFlexPair>& old_set,
                         const std::vector<mjcFlexPair>& cand_set) {
    return mj_ipcCountDistinct(d, cand_set.data(), cand_set.size(),
                               old_set.data(), old_set.size());
  };

  // old set deduplication: permuted copies in old set are dropped in step 1
  EXPECT_EQ(merge_count({{mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 0},
                         {mjcGEOM_EDGE_EDGE, {1, 3, 2, 0}, 0}},
                        {}),
            1);

  // old vs candidate: permuted copy of old pair dropped from candidate set
  EXPECT_EQ(merge_count({{mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 0}},
                        {{mjcGEOM_EDGE_EDGE, {1, 3, 2, 0}, 0}}),
            1);

  // old vs candidate: distinct look-alike candidate is kept
  EXPECT_EQ(merge_count({{mjcGEOM_EDGE_EDGE, {1, 2, 3, 0}, 0}},
                        {{mjcGEOM_EDGE_EDGE, {2, 1, 3, 0}, 0}}),
            2);

  // old vs candidate: flex vertex vs geom surface (type 2) differing in
  // idx[1..3]
  EXPECT_EQ(merge_count({{mjcFLEX_VERT_GEOM, {1, 0, 0, 0}, 0}},
                        {{mjcFLEX_VERT_GEOM, {1, 5, 6, 7}, 0}}),
            1);
  EXPECT_EQ(merge_count({{mjcFLEX_VERT_GEOM, {1, 0, 0, 0}, 0}},
                        {{mjcFLEX_VERT_GEOM, {2, 0, 0, 0}, 0}}),
            2);

  mj_deleteData(d);
  mj_deleteModel(m);
}

//---------------------------------- 1D flex IPC
//-----------------------------------------------

// Ownership rules under mjENBL_IPC: positive-radius circular dim-1 flexes,
// dim-2 flexes (vertex and interpolated), and interpolated dim-3 flexes are
// owned (with each other and against static supported geoms), while
// non-interpolated dim-3 flexes, zero-radius dim-1 flexes, box-section 1D rods,
// dynamic geoms, and static cylinders/ellipsoids against dim-1 flexes stay
// native.
TEST_F(IpcTest, Dim1OwnershipAndExclusions) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.1"/>
        <geom name="cyl" type="cylinder" size="0.02 0.1" pos="0 -0.4 0.02"/>
        <geom name="ell" type="ellipsoid" size="0.02 0.02 0.01" pos="0 -0.6 0.02"/>
        <body name="mover" pos="0 0 0.5">
          <joint type="slide" axis="0 0 1"/>
          <geom name="ball" type="sphere" size="0.02" mass="0.1"/>
        </body>
        <flexcomp name="rope" type="grid" dim="1" count="5 1 1"
                  spacing="0.03 1 1" pos="0 0 0.1" radius="0.005" mass="0.02"/>
        <flexcomp name="zero_rad" type="direct" dim="1" radius="0" mass="0.02"
                  pos="0 0.2 0.1"
                  point="0 0 0  0.03 0 0  0.06 0 0"
                  element="0 1  1 2"/>
        <flexcomp name="box_rod" type="grid" dim="1" count="5 1 1"
                  spacing="0.03 1 1" pos="0 0.4 0.1" radius="0.005" mass="0.02">
          <elasticity young="1e6" shear="5e5" section="box"
                      sectionsize="0.01 0.002"/>
        </flexcomp>
        <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                  spacing="0.03 0.03 1" pos="0 -0.2 0.1" radius="0.003"
                  mass="0.02"/>
        <flexcomp name="interp2d" type="box" dim="2" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.035 0.035 0.035"
                  pos="0 0.6 0.1" radius="0.003" mass="0.25">
          <elasticity young="2e3" poisson="0.2" thickness="0.005"
                      elastic2d="both"/>
        </flexcomp>
        <flexcomp name="interp3d" type="grid" dim="3" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.035 0.035 0.035"
                  pos="0 0.8 0.1" radius="0.003" mass="0.25">
          <elasticity young="2e3" poisson="0.2"/>
        </flexcomp>
        <flexcomp name="tet3d" type="grid" dim="3" count="2 2 2"
                  spacing="0.035 0.035 0.035" pos="0 -0.8 0.1" radius="0.003"
                  mass="0.25">
          <elasticity young="2e3" poisson="0.2"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());

  int f_rope = mj_name2id(m, mjOBJ_FLEX, "rope");
  int f_zero = mj_name2id(m, mjOBJ_FLEX, "zero_rad");
  int f_box = mj_name2id(m, mjOBJ_FLEX, "box_rod");
  int f_cloth = mj_name2id(m, mjOBJ_FLEX, "cloth");
  int f_interp2d = mj_name2id(m, mjOBJ_FLEX, "interp2d");
  int f_interp3d = mj_name2id(m, mjOBJ_FLEX, "interp3d");
  int f_tet3d = mj_name2id(m, mjOBJ_FLEX, "tet3d");
  int g_floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  int g_cyl = mj_name2id(m, mjOBJ_GEOM, "cyl");
  int g_ell = mj_name2id(m, mjOBJ_GEOM, "ell");
  int g_ball = mj_name2id(m, mjOBJ_GEOM, "ball");

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_rope, f_rope), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_rope, f_cloth), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_rope, g_floor), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_rope, g_ball), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_rope, g_cyl), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_rope, g_ell), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_cloth, g_cyl), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_cloth, g_ell), 1);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_zero, f_zero), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_zero, f_rope), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_zero, g_floor), 0);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_box, f_box), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_box, f_rope), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_box, g_floor), 0);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_interp2d, f_interp2d), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_interp2d, f_cloth), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_interp2d, f_rope), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_interp2d, f_interp3d), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_interp2d, g_floor), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_interp2d, g_cyl), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_interp2d, g_ell), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_interp2d, g_ball), 0);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_interp3d, f_interp3d), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_interp3d, g_floor), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_interp3d, g_ball), 0);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_tet3d, f_tet3d), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_tet3d, f_interp3d), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_tet3d, g_floor), 0);

  // Stepping with owned and native flexes together under IPC succeeds cleanly.
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 5; s++) {
    mj_step(m, d);
    EXPECT_FALSE(d->warning[mjWARN_BADQACC].number);
  }
  mj_deleteData(d);

  mj_deleteModel(m);

  // A 1D segment dropped across a static horizontal cylinder between its
  // vertices stays on the native pipeline and does not tunnel through.
  constexpr char kCylXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="bar" type="cylinder" size="0.02 0.1" pos="0 0 0.05"
              euler="90 0 0"/>
        <flexcomp name="seg" type="direct" dim="1" radius="0.005" mass="0.02"
                  point="-0.06 0 0.09  0.06 0 0.09" element="0 1">
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* mc = Load(kCylXml);
  ASSERT_THAT(mc, NotNull());
  mjData* dc = mj_makeData(mc);
  int native_contacts = 0;
  for (int s = 0; s < 120; s++) {
    mj_step(mc, dc);
    native_contacts += dc->ncon;
  }
  EXPECT_GT(native_contacts, 0);
  mjtNum zmid = 0.5 * (dc->flexvert_xpos[2] + dc->flexvert_xpos[5]);
  EXPECT_GT(zmid, 0.065);  // rests near bar_z (0.05) + 0.02 + 0.005 = 0.075
  mj_deleteData(dc);
  mj_deleteModel(mc);
}

// 1D flex IPC uses the flex's physical radius as rest standoff (not capped at
// 2D's 1 mm), and static spheres collide with 1D edge interiors via
// mjcGEOM_CORNER_EDGE even when the sphere sits midway between vertices.
TEST_F(IpcTest, Dim1PhysicalRadiusStandoffAndSphereEdge) {
  // Part A: r=5 mm rope resting on a plane settles near z = 0.005 (not 0.001).
  constexpr char kPlaneXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom type="plane" size="1 1 0.1"/>
        <flexcomp name="rope" type="grid" dim="1" count="5 1 1"
                  spacing="0.02 1 1" pos="0 0 0.02" radius="0.005" mass="0.02">
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kPlaneXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 150; s++) {
    mj_step(m, d);
  }
  EXPECT_EQ(d->ncon, 0);
  for (int v = 0; v < m->nflexvert; v++) {
    EXPECT_NEAR(d->flexvert_xpos[3 * v + 2], 0.005, 5e-4);
  }
  mj_deleteData(d);
  mj_deleteModel(m);

  // Part B: coarse 1D rope (spacing 40 mm, r=2 mm) draped over a 5 mm sphere
  // placed midway between two vertices.
  constexpr char kSphereXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="sph" type="sphere" size="0.005" pos="0 0 0.20"/>
        <flexcomp name="rope" type="grid" dim="1" count="7 1 1"
                  spacing="0.04 1 1" pos="0.02 0 0.215" radius="0.002"
                  mass="0.03">
          <contact selfcollide="auto"/>
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* ms = Load(kSphereXml);
  ASSERT_THAT(ms, NotNull());
  mjData* ds = mj_makeData(ms);
  const mjtNum center[3] = {0, 0, 0.20};
  mjtNum min_dist = 1e9;
  for (int s = 0; s < 150; s++) {
    mj_step(ms, ds);
    for (int e = 0; e < ms->nflexedge; e++) {
      int v1 = ms->flex_edge[2 * e];
      int v2 = ms->flex_edge[2 * e + 1];
      mjtNum dist = SegSeg(center, center, ds->flexvert_xpos + 3 * v1,
                           ds->flexvert_xpos + 3 * v2);
      if (dist < min_dist) min_dist = dist;
    }
  }
  EXPECT_EQ(ds->ncon, 0);
  // Centerline-to-sphere-center surface is r_sphere + r_rope = 7 mm.
  EXPECT_GT(min_dist, 0.0065);
  EXPECT_LT(min_dist, 0.0080);
  mj_deleteData(ds);
  mj_deleteModel(ms);
}

// Two interlocking 1D U-loops moving apart at 3 m/s relative speed (12 mm per
// 4 ms step = 3x diameter/step) catch without tunneling under IPC, and match
// bit-for-bit between single-threaded and 4-threaded execution.
TEST_F(IpcTest, Dim1FastCrossingNoTunnelingAndThreadedMatch) {
  auto make_u_xml = [](const char* name, int sign_x, int in_xy,
                       const char* rgba) {
    // 11-vertex U-loop of radius 0.03 m, leg length 0.05 m.
    std::ostringstream pts, elems;
    std::vector<std::array<double, 3>> v;
    const double R = 0.03, leg = 0.05;
    // top leg -> semicircle -> bottom leg
    for (int i = 0; i < 3; i++) {
      double x = sign_x * (0.015 + leg * (2 - i) / 2.0);
      double u = R;
      v.push_back(in_xy ? std::array<double, 3>{x, u, 0.25}
                        : std::array<double, 3>{x, 0.0, 0.25 + u});
    }
    for (int i = 1; i < 6; i++) {
      double ang = (mjPI / 2.0) - (mjPI * i / 6.0);
      double x = sign_x * (0.015 - R * std::cos(ang));
      double u = R * std::sin(ang);
      v.push_back(in_xy ? std::array<double, 3>{x, u, 0.25}
                        : std::array<double, 3>{x, 0.0, 0.25 + u});
    }
    for (int i = 0; i < 3; i++) {
      double x = sign_x * (0.015 + leg * i / 2.0);
      double u = -R;
      v.push_back(in_xy ? std::array<double, 3>{x, u, 0.25}
                        : std::array<double, 3>{x, 0.0, 0.25 + u});
    }
    for (size_t i = 0; i < v.size(); i++) {
      pts << v[i][0] << " " << v[i][1] << " " << v[i][2] << " ";
      if (i + 1 < v.size()) elems << i << " " << (i + 1) << " ";
    }
    std::ostringstream oss;
    oss << R"(
        <flexcomp name=")"
        << name
        << R"(" type="direct" dim="1" radius="0.002" mass="0.04" rgba=")"
        << rgba << R"(" point=")" << pts.str() << R"(" element=")"
        << elems.str() << R"(">
          <contact condim="3" selfcollide="auto" friction="0.3 0.005 0.0001"/>
          <edge equality="true" solref="0.008 1" solimp="0.99 0.999 0.0001"/>
          <elasticity young="2.4e7" shear="9.6e6" damping="0.005"/>
        </flexcomp>
    )";
    return oss.str();
  };

  std::ostringstream xml;
  xml << R"(
    <mujoco>
      <option timestep="0.004" integrator="discrete" solver="Newton"
              gravity="0 0 0" iterations="100">
        <flag ipc="enable"/>
      </option>
      <worldbody>
  )" << make_u_xml("loopA", -1, 1, "0.9 0.2 0.2 1")
      << make_u_xml("loopB", +1, 0, "0.2 0.5 0.9 1") << R"(
        <body name="anchorA" pos="-0.065 0 0.25">
          <joint name="slideA" type="slide" axis="1 0 0" damping="0.02"/>
          <geom type="sphere" size="0.005" mass="0.05" contype="0" conaffinity="0"/>
        </body>
        <body name="anchorB" pos="0.065 0 0.25">
          <joint name="slideB" type="slide" axis="1 0 0" damping="0.02"/>
          <geom type="sphere" size="0.005" mass="0.05" contype="0" conaffinity="0"/>
        </body>
      </worldbody>
      <equality>
        <connect body1="loopA_0" body2="anchorA" anchor="0 0 0"
                 solref="0.008 1" solimp="0.99 0.999 0.0001"/>
        <connect body1="loopA_10" body2="anchorA" anchor="0 0 0"
                 solref="0.008 1" solimp="0.99 0.999 0.0001"/>
        <connect body1="loopB_0" body2="anchorB" anchor="0 0 0"
                 solref="0.008 1" solimp="0.99 0.999 0.0001"/>
        <connect body1="loopB_10" body2="anchorB" anchor="0 0 0"
                 solref="0.008 1" solimp="0.99 0.999 0.0001"/>
      </equality>
      <actuator>
        <motor joint="slideA" gear="-1"/>
        <motor joint="slideB" gear="1"/>
      </actuator>
    </mujoco>
  )";

  mjModel* m = Load(xml.str().c_str());
  mjModel* mt = Load(xml.str().c_str());
  ASSERT_THAT(m, NotNull());
  ASSERT_THAT(mt, NotNull());
  mjData* d = mj_makeData(m);
  mjData* dt = mj_makeData(mt);
  mju_threadpool(dt, 4);

  auto init_vel = [](const mjModel* mod, mjData* dat) {
    int nA = mod->flex_vertnum[0];
    int jA = mj_name2id(mod, mjOBJ_JOINT, "slideA");
    int jB = mj_name2id(mod, mjOBJ_JOINT, "slideB");
    dat->qvel[mod->jnt_dofadr[jA]] = -1.5;
    dat->qvel[mod->jnt_dofadr[jB]] = +1.5;
    for (int v = 0; v < mod->nflexvert; v++) {
      dat->qvel[mod->body_dofadr[mod->flex_vertbodyid[v]]] =
          (v < nA) ? -1.5 : +1.5;
    }
    dat->ctrl[0] = 2.0;
    dat->ctrl[1] = 2.0;
    mj_forward(mod, dat);
  };
  init_vel(m, d);
  init_vel(mt, dt);

  for (int s = 0; s < 50; s++) {
    mj_step(m, d);
    mj_step(mt, dt);
  }

  // Loops remain interlocked: max_x(loopA) > min_x(loopB).
  int nA = m->flex_vertnum[0];
  mjtNum max_xA = -1e9, min_xB = 1e9, max_lam = 0;
  for (int v = 0; v < m->nflexvert; v++) {
    mjtNum xv = d->flexvert_xpos[3 * v];
    if (v < nA) {
      if (xv > max_xA) max_xA = xv;
    } else {
      if (xv < min_xB) min_xB = xv;
    }
    if (d->flexvert_lambda[v] > max_lam) max_lam = d->flexvert_lambda[v];
  }
  EXPECT_EQ(d->ncon, 0);
  EXPECT_GT(max_xA, min_xB);
  EXPECT_GT(max_lam, 0);

  // Threaded and single-threaded trajectories match bit-for-bit.
  EXPECT_EQ(std::memcmp(d->qpos, dt->qpos, sizeof(mjtNum) * m->nq), 0);
  EXPECT_EQ(std::memcmp(d->qvel, dt->qvel, sizeof(mjtNum) * m->nv), 0);
  EXPECT_EQ(std::memcmp(d->flexvert_lambda, dt->flexvert_lambda,
                        sizeof(mjtNum) * m->nflexvert),
            0);

  mj_deleteData(dt);
  mj_deleteModel(mt);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// Single 1D flex overhand knot pulled under 5 N tension holds via self-contact
// without crossing or popping through.
TEST_F(IpcTest, Dim1OverhandKnotSelfContact) {
  // Open trefoil curve with smooth x-aligned tails, resampled to ds ~= 0.012 m.
  std::vector<std::array<double, 3>> raw;
  const double scale = 0.024;
  const int n_raw = 400;
  for (int i = 0; i < n_raw; i++) {
    double t = -0.85 * mjPI + (1.70 * mjPI) * i / (n_raw - 1);
    raw.push_back({-(std::sin(t) + 2.0 * std::sin(2.0 * t)) * scale,
                   (std::cos(t) - 2.0 * std::cos(2.0 * t)) * scale,
                   0.25 - 1.2 * std::sin(3.0 * t) * scale});
  }
  auto add_tail = [](const std::array<double, 3>& p0,
                     const std::array<double, 3>& p1, double dir_x,
                     double len) {
    double tx = p0[0] - p1[0], ty = p0[1] - p1[1], tz = p0[2] - p1[2];
    double tn = std::sqrt(tx * tx + ty * ty + tz * tz);
    tx /= tn;
    ty /= tn;
    tz /= tn;
    std::vector<std::array<double, 3>> out;
    std::array<double, 3> p = p0;
    const int ns = 40;
    for (int k = 1; k <= ns; k++) {
      double a = std::min(1.0, k / (0.4 * ns));
      a = 3 * a * a - 2 * a * a * a;
      double dx = (1 - a) * tx + a * dir_x, dy = (1 - a) * ty,
             dz = (1 - a) * tz;
      double dn = std::sqrt(dx * dx + dy * dy + dz * dz);
      p = {p[0] + (len / ns) * dx / dn, p[1] + (len / ns) * dy / dn,
           p[2] + (len / ns) * dz / dn};
      out.push_back(p);
    }
    return out;
  };
  auto tail_l = add_tail(raw.front(), raw[1], -1.0, 0.05);
  auto tail_r = add_tail(raw.back(), raw[raw.size() - 2], +1.0, 0.05);
  std::vector<std::array<double, 3>> dense;
  dense.insert(dense.end(), tail_l.rbegin(), tail_l.rend());
  dense.insert(dense.end(), raw.begin(), raw.end());
  dense.insert(dense.end(), tail_r.begin(), tail_r.end());

  std::vector<double> cum(dense.size(), 0.0);
  for (size_t i = 1; i < dense.size(); i++) {
    double dx = dense[i][0] - dense[i - 1][0];
    double dy = dense[i][1] - dense[i - 1][1];
    double dz = dense[i][2] - dense[i - 1][2];
    cum[i] = cum[i - 1] + std::sqrt(dx * dx + dy * dy + dz * dz);
  }
  const double total_len = cum.back();
  const int n_seg = static_cast<int>(std::round(total_len / 0.012));
  std::vector<std::array<double, 3>> pts(n_seg + 1);
  size_t cursor = 0;
  for (int i = 0; i <= n_seg; i++) {
    double s = total_len * i / n_seg;
    while (cursor + 1 < cum.size() && cum[cursor + 1] < s) cursor++;
    double denom = std::max(1e-12, cum[cursor + 1] - cum[cursor]);
    double u = (s - cum[cursor]) / denom;
    for (int k = 0; k < 3; k++) {
      pts[i][k] = (1 - u) * dense[cursor][k] + u * dense[cursor + 1][k];
    }
  }

  std::ostringstream pt_str, el_str;
  for (int i = 0; i <= n_seg; i++) {
    pt_str << pts[i][0] << " " << pts[i][1] << " " << pts[i][2] << " ";
    if (i < n_seg) el_str << i << " " << (i + 1) << " ";
  }
  std::ostringstream xml;
  xml << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              gravity="0 0 0" iterations="100">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="rope" type="direct" dim="1" radius="0.0025" mass="0.05"
                  point=")"
      << pt_str.str() << R"(" element=")" << el_str.str() << R"(">
          <contact condim="3" selfcollide="auto" friction="0.4 0.005 0.0001"/>
          <edge equality="true" solref="0.004 1" solimp="0.99 0.999 0.0001"/>
          <elasticity young="1e7" shear="4e6" damping="0.005"/>
        </flexcomp>
        <body name="end_L" pos=")"
      << pts.front()[0] << " " << pts.front()[1] << " " << pts.front()[2]
      << R"(">
          <joint name="end_L_x" type="slide" axis="1 0 0" damping="1.0"/>
          <geom type="sphere" size="0.005" mass="0.05" contype="0" conaffinity="0"/>
        </body>
        <body name="end_R" pos=")"
      << pts.back()[0] << " " << pts.back()[1] << " " << pts.back()[2] << R"(">
          <joint name="end_R_x" type="slide" axis="1 0 0" damping="1.0"/>
          <geom type="sphere" size="0.005" mass="0.05" contype="0" conaffinity="0"/>
        </body>
      </worldbody>
      <equality>
        <connect body1="rope_0" body2="end_L" anchor="0 0 0"
                 solref="0.004 1" solimp="0.99 0.999 0.0001"/>
        <connect body1="rope_)"
      << n_seg << R"(" body2="end_R" anchor="0 0 0"
                 solref="0.004 1" solimp="0.99 0.999 0.0001"/>
      </equality>
      <actuator>
        <motor joint="end_L_x" gear="-1"/>
        <motor joint="end_R_x" gear="1"/>
      </actuator>
    </mujoco>
  )";

  mjModel* m = Load(xml.str().c_str());
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjtNum L0 = 0;
  for (int e = 0; e < m->nflexedge; e++) L0 += m->flexedge_length0[e];

  for (int s = 0; s < 350; s++) {
    mjtNum ramp = std::min<mjtNum>(1.0, (s * m->opt.timestep) / 0.25);
    d->ctrl[0] = 5.0 * ramp;
    d->ctrl[1] = 5.0 * ramp;
    mj_step(m, d);
  }

  mjtNum L_curr = 0, max_lam = 0;
  for (int e = 0; e < m->nflexedge; e++) L_curr += d->flexedge_length[e];
  for (int v = 0; v < m->nflexvert; v++) {
    if (d->flexvert_lambda[v] > max_lam) max_lam = d->flexvert_lambda[v];
  }
  const mjtNum* p0 = d->flexvert_xpos;
  const mjtNum* pN = d->flexvert_xpos + 3 * (m->nflexvert - 1);
  mjtNum span = mju_dist3(p0, pN);
  mjtNum dmin = 1e9;
  for (int i = 0; i < m->nflexedge; i++) {
    for (int j = i + 3; j < m->nflexedge; j++) {
      mjtNum dist = SegSeg(d->flexvert_xpos + 3 * m->flex_edge[2 * i],
                           d->flexvert_xpos + 3 * m->flex_edge[2 * i + 1],
                           d->flexvert_xpos + 3 * m->flex_edge[2 * j],
                           d->flexvert_xpos + 3 * m->flex_edge[2 * j + 1]);
      if (dist < dmin) dmin = dist;
    }
  }

  EXPECT_EQ(d->ncon, 0);
  EXPECT_GT(max_lam, 0);
  EXPECT_LT(L_curr / L0, 1.05);    // inextensible under 5 N tension
  EXPECT_GT(L_curr - span, 0.04);  // knot loop remains intact (not straight)
  EXPECT_GT(dmin, 0.0035);         // no self-penetration (2*r = 5 mm)

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Checks that every vertex of 1D flex `f_rope` lies strictly above the local
// triangle of 2D flex `f_cloth` directly underneath it in XY, and keeps at
// least `min_clearance` 3D distance from every cloth triangle.
static void ExpectRopeAboveCloth(const mjModel* m, const mjData* d, int f_cloth,
                                 int f_rope, mjtNum min_clearance) {
  int va_c = m->flex_vertadr[f_cloth];
  int ea_c = m->flex_elemdataadr[f_cloth];
  int ne_c = m->flex_elemnum[f_cloth];
  int va_r = m->flex_vertadr[f_rope];
  int nv_r = m->flex_vertnum[f_rope];
  for (int v = 0; v < nv_r; v++) {
    const mjtNum* p = d->flexvert_xpos + 3 * (va_r + v);
    mjtNum min_dist = 1e9;
    bool covered = false;
    mjtNum local_dz = 1e9;
    for (int e = 0; e < ne_c; e++) {
      const mjtNum* a =
          d->flexvert_xpos + 3 * (va_c + m->flex_elem[ea_c + 3 * e + 0]);
      const mjtNum* b =
          d->flexvert_xpos + 3 * (va_c + m->flex_elem[ea_c + 3 * e + 1]);
      const mjtNum* c =
          d->flexvert_xpos + 3 * (va_c + m->flex_elem[ea_c + 3 * e + 2]);
      min_dist = std::min(min_dist, PtTri(p, a, b, c));
      mjtNum v0x = b[0] - a[0], v0y = b[1] - a[1];
      mjtNum v1x = c[0] - a[0], v1y = c[1] - a[1];
      mjtNum det = v0x * v1y - v1x * v0y;
      if (std::abs(det) > 1e-12) {
        mjtNum dx = p[0] - a[0], dy = p[1] - a[1];
        mjtNum u = (dx * v1y - v1x * dy) / det;
        mjtNum w = (v0x * dy - dx * v0y) / det;
        if (u >= -1e-6 && w >= -1e-6 && u + w <= 1 + 1e-6) {
          mjtNum z_cloth = (1 - u - w) * a[2] + u * b[2] + w * c[2];
          local_dz = std::min(local_dz, p[2] - z_cloth);
          covered = true;
        }
      }
    }
    EXPECT_TRUE(covered) << "rope vertex " << v << " outside cloth footprint";
    EXPECT_GT(local_dz, min_clearance)
        << "rope vertex " << v << " penetrated cloth locally";
    EXPECT_GT(min_dist, min_clearance)
        << "rope vertex " << v << " too close to cloth surface";
  }
}

// Mixed dim-1 / dim-2 IPC: a 1D rope (r=4 mm) dropped onto a pinned 2D cloth
// (r=3 mm, capped at 1 mm) rests above the cloth at ~5 mm standoff.
TEST_F(IpcTest, Dim1OnDim2Cloth) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="cloth" type="grid" dim="2" count="5 5 1"
                  spacing="0.05 0.05 1" pos="0 0 0.20" radius="0.003"
                  mass="0.1">
          <pin id="0 4 20 24"/>
          <elasticity young="1e5" poisson="0.2" thickness="0.002"
                      elastic2d="both" damping="0.001"/>
        </flexcomp>
        <flexcomp name="rope" type="grid" dim="1" count="5 1 1"
                  spacing="0.03 1 1" pos="0 0 0.22" radius="0.004" mass="0.03">
          <contact selfcollide="auto"/>
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 200; s++) {
    mj_step(m, d);
  }
  EXPECT_EQ(d->ncon, 0);
  ExpectRopeAboveCloth(m, d, 0, 1, 0.004);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// Fast 1D vertex starting beyond ghat + r from a static convex mjGEOM_MESH
// must not skip CCD or tunnel through the mesh in a single step.
TEST_F(IpcTest, Dim1FastMeshNoTunneling) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.005" integrator="discrete" solver="Newton"
              gravity="0 0 0">
        <flag ipc="enable"/>
      </option>
      <asset>
        <mesh name="slab"
              vertex="-0.2 -0.2 -0.02  0.2 -0.2 -0.02  0.2 0.2 -0.02  -0.2 0.2 -0.02
                      -0.2 -0.2  0.00  0.2 -0.2  0.00  0.2 0.2  0.00  -0.2 0.2  0.00"/>
      </asset>
      <worldbody>
        <geom name="table" type="mesh" mesh="slab"/>
        <flexcomp name="rope" type="direct" dim="1" radius="0.002" mass="0.02"
                  point="-0.03 0 0.01  0.03 0 0.01" element="0 1">
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  // 10 mm above the mesh (past ghat + r = 5 mm); move 25 mm downward in 1 step.
  for (int v = 0; v < m->nflexvert; v++) {
    d->qvel[m->body_dofadr[m->flex_vertbodyid[v]] + 2] = -5.0;
  }
  mj_forward(m, d);
  for (int s = 0; s < 5; s++) {
    mj_step(m, d);
  }
  EXPECT_EQ(d->ncon, 0);
  for (int v = 0; v < m->nflexvert; v++) {
    EXPECT_GT(d->flexvert_xpos[3 * v + 2], 0.001);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// A 1D rope starting outside its physical standoff (g0 = 14 mm > delta = 10 mm)
// and pulled across the standoff in one step by a constraint (not in xtil) so
// centerline travel stays below 0.8*g0 must still be admitted and opposed on
// that same step.
TEST_F(IpcTest, Dim1SweptStandoffAdmission) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              gravity="0 0 0">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.1"/>
        <flexcomp name="rope" type="direct" dim="1" radius="0.01" mass="0.02"
                  point="-0.03 0 0.014  0.03 0 0.014" element="0 1">
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
        <body name="puller" pos="0 0 0.003">
          <joint name="pz" type="slide" axis="0 0 1"/>
          <geom type="sphere" size="0.005" mass="10" contype="0" conaffinity="0"/>
        </body>
      </worldbody>
      <equality>
        <connect body1="rope_0" body2="puller" anchor="0 0 0"
                 solref="0.004 1"/>
        <connect body1="rope_1" body2="puller" anchor="0 0 0"
                 solref="0.004 1"/>
      </equality>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  // Puller moves -11 mm in one step (dt=0.002) while rope starts with qvel=0
  // (so xtil stays at z=14 mm and misses the floor in the initial broadphase).
  int jz = mj_name2id(m, mjOBJ_JOINT, "pz");
  d->qvel[m->jnt_dofadr[jz]] = -5.5;
  mj_forward(m, d);
  mj_step(m, d);
  mj_kinematics(m, d);
  mj_flex(m, d);
  // Standoff is r = 10 mm; without end-of-sweep admission the rope would drop
  // unopposed toward z = 3 mm on step 1 with zero contact load.
  EXPECT_EQ(d->ncon, 0);
  mjtNum max_lam = 0;
  for (int v = 0; v < m->nflexvert; v++) {
    EXPECT_LT(d->flexvert_xpos[3 * v + 2], 0.013);
    EXPECT_GT(d->flexvert_xpos[3 * v + 2], 0.0085);
    if (d->flexvert_lambda[v] > max_lam) max_lam = d->flexvert_lambda[v];
  }
  EXPECT_GT(max_lam, 0);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// Mixed positive-radius 1D flex on a zero-radius 2D cloth: mjc_pairBand keeps
// the positive 1D radius (capped by ghat) instead of collapsing to 0, so the
// resting rope stays in broadphase and carries contact load.
TEST_F(IpcTest, Dim1OnZeroRadiusDim2Cloth) {
  mjcFlexPair pair = {mjcFLEX_VERT_TRI, {0, 1, 2, 3}, -1};
  mjtNum radii[4] = {0.005, 0.0, 0.0, 0.0};
  EXPECT_MJTNUM_EQ(mjc_pairBand(&pair, radii, 0.003), 0.003);
  radii[0] = 0.002;
  EXPECT_MJTNUM_EQ(mjc_pairBand(&pair, radii, 0.003), 0.002);
  radii[0] = 0.0;
  EXPECT_MJTNUM_EQ(mjc_pairBand(&pair, radii, 0.003), 0.0);

  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="cloth" type="grid" dim="2" count="5 5 1"
                  spacing="0.05 0.05 1" pos="0 0 0.20" radius="0" mass="0.1">
          <pin id="0 4 20 24"/>
          <elasticity young="1e5" poisson="0.2" thickness="0.002"
                      elastic2d="both" damping="0.05"/>
        </flexcomp>
        <flexcomp name="rope" type="grid" dim="1" count="5 1 1"
                  spacing="0.03 1 1" pos="0 0 0.204" radius="0.004" mass="0.03">
          <contact selfcollide="auto" condim="3" friction="0.4 0.005 0.0001"/>
          <edge equality="true" solref="0.004 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  for (int s = 0; s < 150; s++) {
    mj_step(m, d);
  }
  int nv_cloth = m->flex_vertnum[0];
  mjtNum max_lam_rope = 0;
  for (int v = nv_cloth; v < m->nflexvert; v++) {
    max_lam_rope = mju_max(max_lam_rope, d->flexvert_lambda[v]);
  }
  EXPECT_EQ(d->ncon, 0);
  ExpectRopeAboveCloth(m, d, 0, 1, 0.003);
  EXPECT_GT(max_lam_rope, 0);
  mj_deleteData(d);
  mj_deleteModel(m);
}

// 1D flex segment interior crossing a static box edge, static capsule axis, and
// static convex mesh edge exercises mjcGEOM_EDGE_EDGE through segment interiors
// (the rope endpoints overhang in empty air, so no vertex-geom contact occurs).
TEST_F(IpcTest, Dim1GeomEdgeEdgeInterior) {
  struct Case {
    const char* name;
    const char* asset_xml;
    const char* geom_xml;
    mjtNum edge_p0[3];
    mjtNum edge_p1[3];
    mjtNum min_centerline_dist;
  };
  const Case cases[] = {
      {
          "box_edge",
          "",
          R"(<geom name="ridge" type="box" size="0.03 0.15 0.03"
                   pos="0 0 0.0075735931" euler="0 45 0"/>)",
          {0, -0.15, 0.05},
          {0, 0.15, 0.05},
          0.003,  // r_rope = 4 mm
      },
      {
          "capsule_axis",
          "",
          R"(<geom name="cap" type="capsule" fromto="0 -0.15 0.03 0 0.15 0.03"
                   size="0.02"/>)",
          {0, -0.15, 0.03},
          {0, 0.15, 0.03},
          0.023,  // r_cap (20 mm) + r_rope (4 mm) = 24 mm
      },
      {
          "mesh_edge",
          R"(<asset><mesh name="prism"
                vertex="-0.04 -0.15 0  0.04 -0.15 0  0 -0.15 0.05
                        -0.04  0.15 0  0.04  0.15 0  0  0.15 0.05"/></asset>)",
          R"(<geom name="roof" type="mesh" mesh="prism"/>)",
          {0, -0.15, 0.05},
          {0, 0.15, 0.05},
          0.003,  // r_rope = 4 mm
      },
  };
  for (const Case& tc : cases) {
    std::ostringstream xml;
    xml << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton">
          <flag ipc="enable"/>
        </option>
    )" << tc.asset_xml
        << R"(
        <worldbody>
    )" << tc.geom_xml
        << R"(
          <flexcomp name="rope" type="direct" dim="1" radius="0.004" mass="0.02"
                    point="-0.10 0 0.06  0.10 0 0.06" element="0 1">
            <edge equality="true" solref="0.004 1"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    mjModel* m = Load(xml.str().c_str());
    ASSERT_THAT(m, NotNull()) << tc.name;
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 150; s++) {
      mj_step(m, d);
    }
    const mjtNum* r0 = d->flexvert_xpos;
    const mjtNum* r1 = d->flexvert_xpos + 3;
    mjtNum dist = SegSeg(r0, r1, tc.edge_p0, tc.edge_p1);
    mjtNum z_mid = 0.5 * (r0[2] + r1[2]);
    mjtNum max_lam = std::max(d->flexvert_lambda[0], d->flexvert_lambda[1]);
    EXPECT_EQ(d->ncon, 0) << tc.name;
    EXPECT_GT(max_lam, 0) << tc.name;
    EXPECT_GT(dist, tc.min_centerline_dist) << tc.name;
    EXPECT_GT(z_mid, 0.0525) << tc.name;
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// IPC sliding friction on a circular 1D DER rod couples into the explicit axial
// twist DOFs with the same sign as native contact (mj_rodContactJac): lateral
// slip induces rolling twist, axial spin drives lateral rolling translation,
// frictionless contact leaves twist uncoupled, and negative-side
// mjcGEOM_EDGE_EDGE pairs carry the same physical sign.
TEST_F(IpcTest, Dim1DerTwistFriction) {
  auto make_plane_xml = [](bool ipc, int condim) {
    std::ostringstream xml;
    xml << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton">
          <flag ipc=")"
        << (ipc ? "enable" : "disable") << R"("/>
        </option>
        <worldbody>
          <geom name="floor" type="plane" size="2 2 0.1"
                condim=")"
        << condim << R"(" friction="0.8"/>
          <flexcomp name="rod" type="grid" dim="1" count="4 1 1"
                    spacing="0.04 1 1" pos="0 0 0.0102" radius="0.01" mass="0.08">
            <contact condim=")"
        << condim << R"(" friction="0.8"
                     selfcollide="none"/>
            <edge equality="true" solref="0.004 1"/>
            <elasticity young="1e6" shear="5e5" damping="0.001"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    return xml.str();
  };

  auto collect_twist_dofs = [](const mjModel* m) {
    std::vector<int> dofs;
    for (int j = 0; j < m->njnt; j++) {
      if (m->jnt_type[j] == mjJNT_HINGE) {
        dofs.push_back(m->jnt_dofadr[j]);
      }
    }
    return dofs;
  };

  // 1. Lateral slip (+y) on a frictional plane induces negative twist about +x
  //    in both IPC and native contact; frictionless (condim=1) induces zero.
  mjtNum mean_w_ipc = 0, mean_w_native = 0, mean_w_fric0 = 0;
  mjtNum min_qfrc_twist = 0;
  for (int mode = 0; mode < 3; mode++) {
    bool ipc = (mode != 1);
    int condim = (mode == 2) ? 1 : 3;
    mjModel* m = Load(make_plane_xml(ipc, condim).c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    std::vector<int> tdofs = collect_twist_dofs(m);
    ASSERT_EQ(tdofs.size(), 3u);

    for (int s = 0; s < 30; s++) mj_step(m, d);
    for (int v = 0; v < m->nflexvert; v++) {
      d->qvel[m->body_dofadr[m->flex_vertbodyid[v]] + 1] = 0.5;
    }
    for (int s = 0; s < 20; s++) {
      mj_step(m, d);
      if (mode == 0) {
        EXPECT_EQ(d->ncon, 0);
        for (int dof : tdofs) {
          min_qfrc_twist = std::min(min_qfrc_twist, d->qfrc_constraint[dof]);
        }
      }
    }
    mjtNum mean_w = 0;
    for (int dof : tdofs) mean_w += d->qvel[dof] / tdofs.size();
    if (mode == 0) mean_w_ipc = mean_w;
    if (mode == 1) mean_w_native = mean_w;
    if (mode == 2) mean_w_fric0 = mean_w;
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  EXPECT_LT(mean_w_native, -1.0);
  EXPECT_LT(mean_w_ipc, -1.0);
  EXPECT_LT(min_qfrc_twist, -1e-4);
  EXPECT_EQ(mean_w_fric0, 0.0);

  // 2. Transpose direction: positive spin about +x drives the bottom surface
  //    in +y, so floor friction rolls the rod toward -y.
  {
    mjModel* m = Load(make_plane_xml(/*ipc=*/true, /*condim=*/3).c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    std::vector<int> tdofs = collect_twist_dofs(m);
    for (int s = 0; s < 30; s++) mj_step(m, d);
    for (int dof : tdofs) d->qvel[dof] = 30.0;
    for (int s = 0; s < 25; s++) mj_step(m, d);
    mjtNum mean_y = 0, mean_vy = 0;
    for (int v = 0; v < m->nflexvert; v++) {
      mean_y += d->flexvert_xpos[3 * v + 1] / m->nflexvert;
      mean_vy +=
          d->qvel[m->body_dofadr[m->flex_vertbodyid[v]] + 1] / m->nflexvert;
    }
    EXPECT_EQ(d->ncon, 0);
    EXPECT_LT(mean_vy, -0.05);
    EXPECT_LT(mean_y, -0.001);
    mj_deleteData(d);
    mj_deleteModel(m);
  }

  // 3. Negative-side mjcGEOM_EDGE_EDGE: DER rod resting across a static box
  //    ridge edge along y, sliding in +y induces negative twist about +x.
  {
    constexpr char kRidgeXml[] = R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton">
          <flag ipc="enable"/>
        </option>
        <worldbody>
          <geom name="ridge" type="box" size="0.03 0.30 0.03"
                pos="0 0 0.0075735931" euler="0 45 0"
                condim="3" friction="0.8"/>
          <flexcomp name="rod" type="grid" dim="1" count="4 1 1"
                    spacing="0.06 1 1" pos="0 0 0.0602" radius="0.01" mass="0.08">
            <contact condim="3" friction="0.8" selfcollide="none"/>
            <edge equality="true" solref="0.004 1"/>
            <elasticity young="1e6" shear="5e5" damping="0.001"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    mjModel* m = Load(kRidgeXml);
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    std::vector<int> tdofs = collect_twist_dofs(m);
    ASSERT_EQ(tdofs.size(), 3u);
    for (int s = 0; s < 30; s++) mj_step(m, d);
    for (int v = 0; v < m->nflexvert; v++) {
      d->qvel[m->body_dofadr[m->flex_vertbodyid[v]] + 1] = 0.5;
    }
    for (int s = 0; s < 20; s++) mj_step(m, d);
    EXPECT_EQ(d->ncon, 0);
    // Middle edge (index 1) rests directly across the ridge at x = 0.
    EXPECT_LT(d->qvel[tdofs[1]], -0.5);
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// Self-colliding circular 1D flex under IPC warns at compile time when any
// non-rigid rest edge length is shorter than 2*radius (since only adjacent
// edges are excluded from self-contact).
TEST_F(IpcTest, Dim1ShortSegmentCompileWarning) {
  auto make_xml = [](const char* ipc, const char* selfcollide, double ds) {
    std::ostringstream pts;
    for (int i = 0; i < 5; i++) {
      pts << (i * ds) << " 0 0.2 ";
    }
    std::ostringstream xml;
    xml << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton"/>
        <worldbody>
          <flexcomp name="rope" type="direct" dim="1" radius="0.005" mass="0.02"
                    point=")"
        << pts.str() << R"(" element="0 1  1 2  2 3  3 4">
            <contact ipc=")"
        << ipc << R"(" selfcollide=")" << selfcollide << R"("/>
            <edge equality="true" solref="0.004 1"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    return xml.str();
  };

  // No warning when L == 2*r, when self-collision is disabled, or without IPC.
  for (const std::string& xml :
       {make_xml("true", "auto", 0.01), make_xml("true", "none", 0.008),
        make_xml("false", "auto", 0.008)}) {
    mjModel* m = Load(xml.c_str());
    ASSERT_THAT(m, NotNull());
    mj_deleteModel(m);
  }

  // L = 8 mm < 2*r = 10 mm with self-collision and IPC triggers compile
  // warning.
  mock_warning_handler.ExpectWarnings("rest edge length");
  mjModel* m = Load(make_xml("true", "auto", 0.008).c_str());
  ASSERT_THAT(m, NotNull());
  mj_deleteModel(m);
}

// 1D circular flexes under IPC share the 2D restriction: vertices pinned to a
// non-slide jointed body or free vertices parented under a jointed body raise
// mjERROR on load.
TEST_F(IpcTest, Dim1JointedPinError) {
  constexpr char kPinnedHingeXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <body name="arm" pos="0 0 0.5">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size="0.01" mass="0.1" contype="0" conaffinity="0"/>
          <flexcomp name="rope" type="grid" dim="1" count="4 1 1"
                    spacing="0.03 1 1" radius="0.004" mass="0.02">
            <pin id="0 1 2 3"/>
          </flexcomp>
        </body>
      </worldbody>
    </mujoco>
  )";
  {
    char error[1024];
    MjModelPtr m = LoadModelFromString(kPinnedHingeXml, error, sizeof(error));
    EXPECT_THAT(m.get(), testing::IsNull());
    EXPECT_THAT(error, testing::HasSubstr("slide joints only"));
  }

  constexpr char kFreeUnderJointedXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <body name="arm" pos="0 0 0.5">
          <joint name="slide" type="slide" axis="0 0 1"/>
          <geom type="sphere" size="0.01" mass="0.1" contype="0" conaffinity="0"/>
          <flexcomp name="rope" type="grid" dim="1" count="4 1 1"
                    spacing="0.03 1 1" radius="0.004" mass="0.02">
            <pin id="3"/>
          </flexcomp>
        </body>
      </worldbody>
    </mujoco>
  )";
  {
    char error[1024];
    MjModelPtr m =
        LoadModelFromString(kFreeUnderJointedXml, error, sizeof(error));
    EXPECT_THAT(m.get(), testing::IsNull());
    EXPECT_THAT(error,
                testing::HasSubstr("free vertices under a jointed body"));
  }
}

// High-speed drop of both dim=2 (surface box) and dim=3 (tet grid with interior
// vertices and boundary flex_shell) trilinear flexes onto a static plane under
// Newton and CG: zero native contacts, zero tunneling, and Newton/CG agreement.
TEST_F(IpcTest, InterpTrilinear2dAnd3dDropAndBounce) {
  auto make_xml = [](const char* solver, const char* type, int dim) {
    std::ostringstream oss;
    oss << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver=")"
        << solver << R"(" iterations="200">
          <flag ipc="enable"/>
        </option>
        <worldbody>
          <geom name="floor" type="plane" size="2 2 0.1" condim="1"/>
          <flexcomp name="block" type=")"
        << type << R"(" dim=")" << dim
        << R"(" dof="trilinear" count="3 3 3" cellcount="1 1 1"
                    spacing="0.025 0.025 0.025" pos="0 0 0.06" radius="0.001"
                    mass="0.3">
            <elasticity young="5e4" poisson="0.2" damping="0.005"/>
            <contact selfcollide="none" condim="1"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    return oss.str();
  };

  for (int dim : {2, 3}) {
    const char* type = (dim == 2) ? "box" : "grid";
    mjtNum zcom_end[2] = {0, 0};
    for (int si = 0; si < 2; si++) {
      const char* solver = (si == 0) ? "Newton" : "CG";
      std::string xml = make_xml(solver, type, dim);
      mjModel* m = Load(xml.c_str());
      ASSERT_THAT(m, NotNull());
      mjData* d = mj_makeData(m);
      int f = mj_name2id(m, mjOBJ_FLEX, "block");
      if (dim == 3) {
        ASSERT_GT(m->flex_shellnum[f], 0);
      }

      // Fast downward initial velocity so free flight would cross z=0 in ~4
      // steps.
      for (int i = 0; i < m->nv; i += 3) {
        d->qvel[i + 2] = -2.0;
      }

      mjtNum zmin_all = 1e9;
      for (int s = 0; s < 150; s++) {
        mj_step(m, d);
        ASSERT_EQ(d->ncon, 0)
            << "dim=" << dim << " solver=" << solver << " step=" << s;
        ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
        int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
        for (int v = 0; v < nv; v++) {
          mjtNum z = d->flexvert_xpos[3 * (va + v) + 2];
          if (z < zmin_all) zmin_all = z;
        }
      }
      EXPECT_GT(zmin_all, 0.0)
          << "dim=" << dim << " solver=" << solver << " tunneled through plane";

      int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
      mjtNum zmin_end = 1e9, zsum = 0;
      for (int v = 0; v < nv; v++) {
        mjtNum z = d->flexvert_xpos[3 * (va + v) + 2];
        if (z < zmin_end) zmin_end = z;
        zsum += z;
      }
      EXPECT_GT(zmin_end, 0.0);
      EXPECT_LT(zmin_end, 0.015)
          << "dim=" << dim << " solver=" << solver << " did not settle";
      zcom_end[si] = zsum / nv;

      mj_deleteData(d);
      mj_deleteModel(m);
    }
    EXPECT_NEAR(zcom_end[0], zcom_end[1], 1e-3)
        << "dim=" << dim << " Newton and CG disagree";
  }
}

// Quadratic volume mode (dim=2 and dim=3) and Coons TFI shell mode
// (flex_interp < 0, elastic2d="bend" on a 2x2x2 lattice) under IPC against
// static box/plane/sphere geoms.
TEST_F(IpcTest, InterpQuadraticAndShellMode) {
  // 1) Quadratic dim=2 box resting on a static box corner/edge + plane.
  constexpr char kQuad2dXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1" condim="1"/>
        <geom name="pedestal" type="box" size="0.025 0.025 0.02" pos="0 0 0.02"
              condim="1"/>
        <flexcomp name="qbox" type="box" dim="2" dof="quadratic"
                  count="3 3 3" cellcount="1 1 1" spacing="0.03 0.03 0.03"
                  pos="0.01 0 0.085" radius="0.001" mass="0.3">
          <elasticity young="5e4" poisson="0.2" damping="0.005"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  {
    mjModel* m = Load(kQuad2dXml);
    ASSERT_THAT(m, NotNull());
    int f = mj_name2id(m, mjOBJ_FLEX, "qbox");
    ASSERT_EQ(m->flex_interp[f], 2);
    mjData* d = mj_makeData(m);
    int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
    mjtNum zmin_all = 1e9;
    for (int s = 0; s < 120; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      for (int v = 0; v < nv; v++) {
        zmin_all = std::min(zmin_all, d->flexvert_xpos[3 * (va + v) + 2]);
      }
    }
    EXPECT_GT(zmin_all, 0.035) << "quadratic dim=2 box tunneled into pedestal";
    mj_deleteData(d);
    mj_deleteModel(m);
  }

  // 2) Quadratic dim=3 tet grid dropped onto a static plane.
  constexpr char kQuad3dXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1" condim="1"/>
        <flexcomp name="qtet" type="grid" dim="3" dof="quadratic"
                  count="3 3 3" cellcount="1 1 1" spacing="0.025 0.025 0.025"
                  pos="0 0 0.06" radius="0.001" mass="0.3">
          <elasticity young="5e4" poisson="0.2" damping="0.005"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  {
    mjModel* m = Load(kQuad3dXml);
    ASSERT_THAT(m, NotNull());
    int f = mj_name2id(m, mjOBJ_FLEX, "qtet");
    ASSERT_EQ(m->flex_interp[f], 2);
    mjData* d = mj_makeData(m);
    int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
    mjtNum zmin_all = 1e9;
    for (int s = 0; s < 120; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      for (int v = 0; v < nv; v++) {
        zmin_all = std::min(zmin_all, d->flexvert_xpos[3 * (va + v) + 2]);
      }
    }
    EXPECT_GT(zmin_all, 0.0);
    mj_deleteData(d);
    mj_deleteModel(m);
  }

  // 3) Shell mode (flex_interp == -1, 2x2x2 lattice with TFI interior node)
  // dropped onto a static sphere.
  constexpr char kShellXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="ball" type="sphere" size="0.04" pos="0 0 0.04" condim="1"/>
        <flexcomp name="shell" type="box" dim="2" dof="trilinear"
                  count="3 3 3" cellcount="2 2 2" spacing="0.03 0.03 0.03"
                  pos="0 0 0.135" radius="0.001" mass="0.2">
          <elasticity young="5e4" poisson="0.2" thickness="0.005"
                      elastic2d="both"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  {
    mjModel* m = Load(kShellXml);
    ASSERT_THAT(m, NotNull());
    int f = mj_name2id(m, mjOBJ_FLEX, "shell");
    ASSERT_EQ(m->flex_interp[f], -1);
    mjData* d = mj_makeData(m);
    int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
    mjtNum min_r = 1e9;
    for (int s = 0; s < 150; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      for (int v = 0; v < nv; v++) {
        const mjtNum* p = d->flexvert_xpos + 3 * (va + v);
        mjtNum dx = p[0], dy = p[1], dz = p[2] - 0.04;
        min_r = std::min(min_r, mju_sqrt(dx * dx + dy * dy + dz * dz));
      }
    }
    EXPECT_GT(min_r, 0.039) << "shell-mode flex penetrated static sphere";
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// Almost-rigid 1-cell trilinear ABD peg (young=1e7) inserted into a closed
// concave chamfered pocket (rigid dim=2 mesh, no CoACD/SDF) with initial
// lateral misalignment: hits the chamfer, self-aligns, slides past the vertical
// cavity walls without tunneling or jamming, and seats at the cavity floor.
TEST_F(IpcTest, InterpConcaveInsertion) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <!-- Concave chamfered pocket in Y in [-0.05, 0.05] with closed end walls:
             cavity floor z=0.02, inner walls x=+/-0.025 up to z=0.113,
             45-deg entry chamfers to (+/-0.032, 0.12), outer top lips to +/-0.08 -->
        <flexcomp name="socket" type="direct" dim="2" rigid="true"
                  radius="0.0005" mass="1"
                  point="-0.08  -0.05 0.12   -0.08  0.05 0.12
                         -0.032 -0.05 0.12   -0.032 0.05 0.12
                         -0.025 -0.05 0.113  -0.025 0.05 0.113
                         -0.025 -0.05 0.02   -0.025 0.05 0.02
                          0.025 -0.05 0.02    0.025 0.05 0.02
                          0.025 -0.05 0.113   0.025 0.05 0.113
                          0.032 -0.05 0.12    0.032 0.05 0.12
                          0.08  -0.05 0.12    0.08  0.05 0.12"
                  element="0 1 2   1 3 2
                           2 3 4   3 5 4
                           4 5 6   5 7 6
                           6 7 8   7 9 8
                           8 9 10  9 11 10
                           10 11 12  11 13 12
                           12 13 14  13 15 14
                           4 6 8   4 8 10
                           5 9 7   5 11 9">
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
        <!-- Almost-rigid 44mm-wide solid peg starting 4mm off-center above the 50mm cavity -->
        <flexcomp name="peg" type="grid" dim="3" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.044 0.044 0.06"
                  pos="0.004 0 0.155" radius="0.0005" mass="0.2">
          <elasticity young="1e7" poisson="0.3" damping="0.001"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  int f_peg = mj_name2id(m, mjOBJ_FLEX, "peg");
  int va = m->flex_vertadr[f_peg], nv = m->flex_vertnum[f_peg];

  mjtNum zmin_all = 1e9;
  mjtNum xmax_inside = 0;
  for (int s = 0; s < 250; s++) {
    mj_step(m, d);
    ASSERT_EQ(d->ncon, 0) << "step " << s;
    ASSERT_FALSE(d->warning[mjWARN_BADQACC].number) << "step " << s;
    for (int v = 0; v < nv; v++) {
      const mjtNum* p = d->flexvert_xpos + 3 * (va + v);
      zmin_all = std::min(zmin_all, p[2]);
      if (p[2] < 0.112) {
        xmax_inside = std::max(xmax_inside, mju_abs(p[0]));
      }
    }
  }

  // Zero floor or wall tunneling throughout the entire insertion.
  EXPECT_GT(zmin_all, 0.0195) << "peg tunneled through cavity floor";
  EXPECT_LT(xmax_inside, 0.0255) << "peg tunneled through cavity side wall";

  // Peg self-aligned into the concave cavity and seated on the floor.
  mjtNum zmin_end = 1e9, xsum = 0;
  for (int v = 0; v < nv; v++) {
    const mjtNum* p = d->flexvert_xpos + 3 * (va + v);
    zmin_end = std::min(zmin_end, p[2]);
    xsum += p[0];
  }
  EXPECT_GT(zmin_end, 0.02);
  EXPECT_LT(zmin_end, 0.03) << "peg jammed instead of seating at cavity floor";
  EXPECT_LT(mju_abs(xsum / nv), 0.0035) << "peg did not center in cavity";
  // Almost-rigid ABD preserves its bottom edge length (0.044 m) within 1%.
  mjtNum edge[3];
  mju_sub3(edge, d->flexvert_xpos + 3 * (va + 4), d->flexvert_xpos + 3 * va);
  EXPECT_NEAR(mju_norm3(edge), 0.044, 0.0005);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Inter-flex collisions involving interpolated flexes:
// 1) Two free trilinear ABDs colliding in zero gravity conserve linear momentum
//    and separate cleanly (guards ptbody == -1 for shared world parent).
// 2) A 1D circular rope and a 2D cloth dropped onto a trilinear block stay on
//    top of it without tunneling.
TEST_F(IpcTest, InterpInterFlexMomentumAndMixedDim) {
  // 1) Zero-gravity head-on collision between two trilinear ABDs.
  constexpr char kMomentumXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              gravity="0 0 0">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="a" type="grid" dim="3" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.04 0.04 0.04"
                  pos="-0.03 0 0" radius="0.001" mass="0.4">
          <elasticity young="5e4" poisson="0.2" damping="0.001"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
        <flexcomp name="b" type="grid" dim="3" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.04 0.04 0.04"
                  pos="0.03 0 0" radius="0.001" mass="0.4">
          <elasticity young="5e4" poisson="0.2" damping="0.001"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  {
    mjModel* m = Load(kMomentumXml);
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    int fa = mj_name2id(m, mjOBJ_FLEX, "a");
    int fb = mj_name2id(m, mjOBJ_FLEX, "b");
    // Give block a vx = +1.0, block b vx = -0.5.
    int half = m->nv / 2;
    for (int i = 0; i < half; i += 3) d->qvel[i] = 1.0;
    for (int i = half; i < m->nv; i += 3) d->qvel[i] = -0.5;
    mj_forward(m, d);

    auto momentum = [&](mjtNum p[3]) {
      p[0] = p[1] = p[2] = 0;
      for (int i = 0; i < m->nv; i++) {
        mjtNum mi = d->M[m->M_rowadr[i] + m->M_rownnz[i] - 1];
        p[i % 3] += mi * d->qvel[i];
      }
    };
    mjtNum p0[3], p1[3];
    momentum(p0);

    mjtNum min_gap = 1e9;
    for (int s = 0; s < 60; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      mjtNum axmax = -1e9, bxmin = 1e9;
      for (int v = 0; v < m->flex_vertnum[fa]; v++) {
        axmax =
            std::max(axmax, d->flexvert_xpos[3 * (m->flex_vertadr[fa] + v)]);
      }
      for (int v = 0; v < m->flex_vertnum[fb]; v++) {
        bxmin =
            std::min(bxmin, d->flexvert_xpos[3 * (m->flex_vertadr[fb] + v)]);
      }
      min_gap = std::min(min_gap, bxmin - axmax);
    }
    momentum(p1);
    EXPECT_GT(min_gap, 0.0) << "two trilinear ABDs penetrated each other";
    for (int c = 0; c < 3; c++) {
      EXPECT_NEAR(p1[c], p0[c], MjTol(1e-7, 1e-4))
          << "momentum axis " << c << " not conserved";
    }
    mj_deleteData(d);
    mj_deleteModel(m);
  }

  // 2) 1D rope and 2D cloth dropped onto a trilinear block on a floor.
  constexpr char kMixedXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1" condim="1"/>
        <flexcomp name="block" type="grid" dim="3" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.12 0.12 0.04"
                  pos="0 0 0.022" radius="0.001" mass="1.0">
          <elasticity young="1e5" poisson="0.2" damping="0.005"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
        <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                  spacing="0.03 0.03 1" pos="-0.02 0 0.075" radius="0.002"
                  mass="0.03">
          <elasticity young="5e3" poisson="0.2" thickness="0.002"
                      elastic2d="both" damping="0.001"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
        <flexcomp name="rope" type="grid" dim="1" count="4 1 1"
                  spacing="0.025 1 1" pos="0.02 0 0.08" radius="0.004"
                  mass="0.02">
          <edge equality="true" solref="0.004 1"/>
          <contact selfcollide="none" condim="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  {
    mjModel* m = Load(kMixedXml);
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    int f_blk = mj_name2id(m, mjOBJ_FLEX, "block");
    int f_cl = mj_name2id(m, mjOBJ_FLEX, "cloth");
    int f_rp = mj_name2id(m, mjOBJ_FLEX, "rope");
    for (int s = 0; s < 120; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
    }
    mjtNum blk_top = -1e9;
    for (int v = 0; v < m->flex_vertnum[f_blk]; v++) {
      blk_top = std::max(
          blk_top, d->flexvert_xpos[3 * (m->flex_vertadr[f_blk] + v) + 2]);
    }
    mjtNum cl_min = 1e9, rp_min = 1e9;
    for (int v = 0; v < m->flex_vertnum[f_cl]; v++) {
      cl_min = std::min(cl_min,
                        d->flexvert_xpos[3 * (m->flex_vertadr[f_cl] + v) + 2]);
    }
    for (int v = 0; v < m->flex_vertnum[f_rp]; v++) {
      rp_min = std::min(rp_min,
                        d->flexvert_xpos[3 * (m->flex_vertadr[f_rp] + v) + 2]);
    }
    EXPECT_GT(cl_min, blk_top - 0.002) << "cloth tunneled into trilinear block";
    EXPECT_GT(rp_min, blk_top) << "rope tunneled into trilinear block";
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// Multi-cell (>= 3 cells along one axis) interpolated flex with
// selfcollide="auto" excludes neighboring cells cleanly while resolving
// self-contact when non-neighbor cells are driven into each other; with
// selfcollide="none", the same ends cross through each other.
TEST_F(IpcTest, InterpMultiCellSelfCollision) {
  auto run = [&](const char* selfcollide, mjtNum* out_left_max,
                 mjtNum* out_right_min) {
    std::ostringstream oss;
    oss << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton"
                gravity="0 0 0">
          <flag ipc="enable"/>
        </option>
        <worldbody>
          <flexcomp name="bar" type="box" dim="2" dof="trilinear"
                    count="4 2 2" cellcount="3 1 1" spacing="0.03 0.03 0.03"
                    pos="0 0 0.1" radius="0.001" mass="0.3">
            <elasticity young="2e3" poisson="0.1" damping="0.005"/>
            <contact selfcollide=")"
        << selfcollide << R"(" condim="1"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    mjModel* m = Load(oss.str().c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    int f = mj_name2id(m, mjOBJ_FLEX, "bar");
    int na = m->flex_nodeadr[f], nn = m->flex_nodenum[f];

    // Bend the bar into a U by driving the two end-layer node columns (+x and
    // -x) upward in +z and inward toward x = 0 so cell 0 and cell 2 collide.
    mj_forward(m, d);
    for (int ln = 0; ln < nn; ln++) {
      int bid = m->flex_nodebodyid[na + ln];
      int da = m->body_dofadr[bid];
      mjtNum x0 = d->xpos[3 * bid];
      if (x0 < -0.04) {
        d->qvel[da + 0] = 0.8;
        d->qvel[da + 2] = 1.5;
      } else if (x0 > 0.04) {
        d->qvel[da + 0] = -0.8;
        d->qvel[da + 2] = 1.5;
      }
    }
    for (int s = 0; s < 50; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
    }
    mjtNum left_max = -1e9, right_min = 1e9;
    int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
    for (int v = 0; v < nv; v++) {
      mjtNum u0 = m->flex_vert0[3 * (va + v)];
      mjtNum xv = d->flexvert_xpos[3 * (va + v)];
      if (u0 < 0.01) left_max = std::max(left_max, xv);
      if (u0 > 0.99) right_min = std::min(right_min, xv);
    }
    *out_left_max = left_max;
    *out_right_min = right_min;
    mj_deleteData(d);
    mj_deleteModel(m);
  };

  mjtNum left_auto = 0, right_auto = 0;
  mjtNum left_none = 0, right_none = 0;
  run("auto", &left_auto, &right_auto);
  run("none", &left_none, &right_none);

  EXPECT_LT(left_auto, right_auto) << "bar ends crossed through each other";
  EXPECT_GT(left_none, right_none)
      << "selfcollide=\"none\" ends did not cross (self-contact not exercised)";
}

// Friction on a trilinear block sliding along a plane slows translational
// motion, couples off-center bottom friction into forward pitching torque
// (top moves faster than bottom), and reports the delivered force in
// d->qfrc_constraint.
TEST_F(IpcTest, InterpFrictionRollingAndConstraintForce) {
  auto run = [&](int condim, mjtNum mu, mjtNum* out_x, mjtNum* out_pitch,
                 mjtNum* out_fx_con) {
    std::ostringstream oss;
    oss << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton">
          <flag ipc="enable"/>
        </option>
        <worldbody>
          <geom name="floor" type="plane" size="5 5 0.1"
                friction=")"
        << mu << R"(" condim=")" << condim << R"("/>
          <flexcomp name="cube" type="grid" dim="3" dof="trilinear"
                    count="2 2 2" cellcount="1 1 1" spacing="0.03 0.03 0.09"
                    pos="0 0 0.0465" radius="0.001" mass="0.4">
            <elasticity young="5e5" poisson="0.2" damping="0.005"/>
            <contact selfcollide="none" friction=")"
        << mu << R"(" condim=")" << condim << R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    mjModel* m = Load(oss.str().c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    // Let the block settle briefly, then launch horizontally in +x.
    for (int s = 0; s < 15; s++) mj_step(m, d);
    for (int i = 0; i < m->nv; i += 3) d->qvel[i] = 1.0;

    mjtNum fx_sum = 0;
    for (int s = 0; s < 40; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      if (s == 5) {
        for (int i = 0; i < m->nv; i += 3) fx_sum += d->qfrc_constraint[i];
      }
    }
    int f = mj_name2id(m, mjOBJ_FLEX, "cube");
    int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
    mjtNum xmean = 0, xtop = 0, xbot = 0;
    int ntop = 0, nbot = 0;
    for (int v = 0; v < nv; v++) {
      mjtNum x = d->flexvert_xpos[3 * (va + v)];
      mjtNum z0 = m->flex_vert0[3 * (va + v) + 2];
      xmean += x / nv;
      if (z0 > 0.9) {
        xtop += x;
        ntop++;
      }
      if (z0 < 0.1) {
        xbot += x;
        nbot++;
      }
    }
    *out_x = xmean;
    *out_pitch = xtop / ntop - xbot / nbot;
    *out_fx_con = fx_sum;
    mj_deleteData(d);
    mj_deleteModel(m);
  };

  mjtNum x_slip = 0, pitch_slip = 0, fx_slip = 0;
  mjtNum x_fric = 0, pitch_fric = 0, fx_fric = 0;
  run(1, 0.0, &x_slip, &pitch_slip, &fx_slip);
  run(3, 0.8, &x_fric, &pitch_fric, &fx_fric);

  EXPECT_LT(x_fric, x_slip - 0.015) << "friction did not decelerate block";
  EXPECT_GT(pitch_fric, pitch_slip + 0.005)
      << "bottom friction did not induce forward rolling pitch";
  EXPECT_LT(fx_fric, -0.5)
      << "qfrc_constraint did not report opposing horizontal friction force";
  EXPECT_NEAR(fx_slip, 0.0, MjTol(1e-6, 1e-4));
}

// Interpolated flex parented under a sliding body (gripper_trilinear pattern:
// back nodes pinned to the slide carrier, front nodes free) compresses cleanly
// against a static wall under IPC, while an interpolated flex parented under a
// hinge body is refused with mjERROR.
TEST_F(IpcTest, InterpSlideParentAndNonSlideError) {
  constexpr char kSlideXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              gravity="0 0 0">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="wall" type="plane" pos="0 0 0" zaxis="1 0 0" size="1 1 0.1"
              condim="1"/>
        <body name="carrier" pos="0.06 0 0">
          <joint name="slide" type="slide" axis="1 0 0"/>
          <geom type="box" size="0.005 0.02 0.02" pos="0.03 0 0" mass="0.2"
                contype="0" conaffinity="0"/>
          <flexcomp name="pad" type="grid" dim="3" dof="trilinear"
                    count="2 2 2" cellcount="1 1 1" spacing="0.04 0.04 0.04"
                    pos="0 0 0" radius="0.001" mass="0.1">
            <elasticity young="5e4" poisson="0.2" damping="0.005"/>
            <contact selfcollide="none" condim="1"/>
            <pin id="4 5 6 7"/>
          </flexcomp>
        </body>
      </worldbody>
    </mujoco>
  )";
  {
    mjModel* m = Load(kSlideXml);
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    int f = mj_name2id(m, mjOBJ_FLEX, "pad");
    int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
    // Push the slide carrier and pad toward the wall at x = 0.
    d->qvel[0] = -0.8;
    mjtNum xmin_all = 1e9;
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      for (int v = 0; v < nv; v++) {
        xmin_all = std::min(xmin_all, d->flexvert_xpos[3 * (va + v)]);
      }
    }
    EXPECT_GT(xmin_all, 0.0) << "slide-parented pad tunneled through wall";
    EXPECT_GT(d->qvel[0], -0.1) << "wall did not arrest slide carrier";
    mj_deleteData(d);
    mj_deleteModel(m);
  }

  // Friction pulled back through a slide chain (npjnv > 0 in ipc_addInterpRow
  // via ipc_tangentRow): pressing a 2-slide carrier into a wall with condim=3
  // decelerates its tangential slide compared to condim=1.
  {
    auto run_slide_fric = [&](int condim, mjtNum mu, mjtNum* out_y,
                              mjtNum* out_vy, mjtNum* out_fy_con) {
      std::ostringstream oss;
      oss << R"(
        <mujoco>
          <option timestep="0.002" integrator="discrete" solver="Newton"
                  gravity="0 0 0">
            <flag ipc="enable"/>
          </option>
          <worldbody>
            <geom name="wall" type="plane" pos="0 0 0" zaxis="1 0 0"
                  size="1 1 0.1" condim=")"
          << condim << R"(" friction=")" << mu << R"("/>
            <body name="carrier" pos="0.022 0 0">
              <joint name="slide_x" type="slide" axis="1 0 0"/>
              <joint name="slide_y" type="slide" axis="0 1 0"/>
              <geom type="box" size="0.005 0.02 0.02" pos="0.03 0 0" mass="0.2"
                    contype="0" conaffinity="0"/>
              <flexcomp name="pad" type="grid" dim="3" dof="trilinear"
                        count="2 2 2" cellcount="1 1 1" spacing="0.04 0.04 0.04"
                        pos="0 0 0" radius="0.001" mass="0.1">
                <elasticity young="5e4" poisson="0.2" damping="0.005"/>
                <contact selfcollide="none" condim=")"
          << condim << R"(" friction=")" << mu << R"("/>
                <pin id="4 5 6 7"/>
              </flexcomp>
            </body>
          </worldbody>
        </mujoco>
      )";
      mjModel* m = Load(oss.str().c_str());
      ASSERT_THAT(m, NotNull());
      mjData* d = mj_makeData(m);
      // Press the carrier into the wall along -x, then launch along +y.
      for (int s = 0; s < 20; s++) {
        d->qfrc_applied[0] = -4.0;
        mj_step(m, d);
      }
      for (int i = 0; i < m->nv; i++) {
        if (m->jnt_axis[3 * m->dof_jntid[i] + 1] > 0.5) d->qvel[i] = 1.0;
      }
      mjtNum fy_sum = 0;
      for (int s = 0; s < 40; s++) {
        d->qfrc_applied[0] = -4.0;
        mj_step(m, d);
        ASSERT_EQ(d->ncon, 0);
        ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
        if (s == 5) fy_sum = d->qfrc_constraint[1];
      }
      *out_y = d->qpos[1];
      *out_vy = d->qvel[1];
      *out_fy_con = fy_sum;
      mj_deleteData(d);
      mj_deleteModel(m);
    };
    mjtNum y_slip = 0, vy_slip = 0, fy_slip = 0;
    mjtNum y_fric = 0, vy_fric = 0, fy_fric = 0;
    run_slide_fric(1, 0.0, &y_slip, &vy_slip, &fy_slip);
    run_slide_fric(3, 0.8, &y_fric, &vy_fric, &fy_fric);
    EXPECT_LT(y_fric, y_slip - 0.01)
        << "slide-chain friction did not decelerate carrier";
    EXPECT_LT(vy_fric, vy_slip - 0.1)
        << "slide-chain friction did not slow carrier velocity";
    EXPECT_LT(fy_fric, -0.5)
        << "qfrc_constraint did not report opposing slide-chain friction";
    EXPECT_NEAR(fy_slip, 0.0, MjTol(1e-6, 1e-4));
  }

  constexpr char kHingeXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <body name="arm" pos="0 0 0.2">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size="0.01" mass="0.1" contype="0" conaffinity="0"/>
          <flexcomp name="pad" type="box" dim="2" dof="trilinear"
                    count="2 2 2" cellcount="1 1 1" spacing="0.03 0.03 0.03"
                    pos="0 0 0" radius="0.001" mass="0.1">
            <elasticity young="1e4" poisson="0.2"/>
            <pin id="0"/>
          </flexcomp>
        </body>
      </worldbody>
    </mujoco>
  )";
  {
    char error[1024];
    MjModelPtr m = LoadModelFromString(kHingeXml, error, sizeof(error));
    EXPECT_THAT(m.get(), testing::IsNull());
    EXPECT_THAT(error, testing::HasSubstr("slide joints only"));
  }
}

// Single-threaded and multi-threaded IPC steps are bit-exact on a mixed
// dim=2 + dim=3 interpolated flex scene colliding with each other and static
// geoms.
TEST_F(IpcTest, InterpThreadedBitExact) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1" friction="0.4"/>
        <geom name="step" type="box" size="0.04 0.04 0.015" pos="0.02 0 0.015"
              friction="0.4"/>
        <flexcomp name="bottom" type="grid" dim="3" dof="trilinear"
                  count="3 3 3" cellcount="1 1 1" spacing="0.025 0.025 0.025"
                  pos="0 0 0.065" radius="0.001" mass="0.3">
          <elasticity young="5e4" poisson="0.2" damping="0.005"/>
          <contact selfcollide="none" friction="0.4"/>
        </flexcomp>
        <flexcomp name="top" type="box" dim="2" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.04 0.04 0.04"
                  pos="0 0 0.125" radius="0.001" mass="0.2">
          <elasticity young="5e4" poisson="0.2" damping="0.005"/>
          <contact selfcollide="none" friction="0.4"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d1 = mj_makeData(m);
  mjData* d4 = mj_makeData(m);
  mju_threadpool(d4, 4);

  for (int s = 0; s < 80; s++) {
    mj_step(m, d1);
    mj_step(m, d4);
    ASSERT_EQ(d1->ncon, 0);
    ASSERT_EQ(d4->ncon, 0);
  }
  for (int i = 0; i < m->nq; i++) {
    EXPECT_EQ(d1->qpos[i], d4->qpos[i]) << "qpos[" << i << "]";
  }
  for (int i = 0; i < m->nv; i++) {
    EXPECT_EQ(d1->qvel[i], d4->qvel[i]) << "qvel[" << i << "]";
    EXPECT_EQ(d1->qfrc_constraint[i], d4->qfrc_constraint[i])
        << "qfrc_constraint[" << i << "]";
  }

  mj_deleteData(d4);
  mj_deleteData(d1);
  mj_deleteModel(m);
}

// Dynamic interpolated flex landing and sliding on a genuinely static
// interpolated flex obstacle (flex_interp > 0 with all nodes on world,
// flex_dyn == 0).
TEST_F(IpcTest, InterpStaticInterpObstacle) {
  auto run = [&](int condim, mjtNum mu, mjtNum* out_x, mjtNum* out_zmin) {
    std::ostringstream oss;
    oss << R"(
      <mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton">
          <flag ipc="enable"/>
        </option>
        <worldbody>
          <flexcomp name="base" type="grid" dim="3" dof="trilinear"
                    count="3 3 2" cellcount="1 1 1" spacing="0.08 0.08 0.02"
                    pos="0 0 0.01" radius="0.001" mass="1.0">
            <elasticity young="1e6" poisson="0.2" damping="0.01"/>
            <contact selfcollide="none" condim=")"
        << condim << R"(" friction=")" << mu << R"("/>
            <pin id="0 1 2 3 4 5 6"/>
          </flexcomp>
          <flexcomp name="slider" type="grid" dim="3" dof="trilinear"
                    count="2 2 2" cellcount="1 1 1" spacing="0.025 0.025 0.025"
                    pos="0 0 0.036" radius="0.001" mass="0.3">
            <elasticity young="5e5" poisson="0.2" damping="0.005"/>
            <contact selfcollide="none" condim=")"
        << condim << R"(" friction=")" << mu << R"("/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    // Reassign the single unpinned node of `base` to world via mjSpec so
    // `base` remains interpolated (flex_interp > 0) while all nodes are static
    // (flex_dyn == 0). (Pinning all 8 in <flexcomp> lowers to flex_rigid = 1.)
    mjSpec* spec = mj_parseXMLString(oss.str().c_str(), nullptr, nullptr, 0);
    ASSERT_THAT(spec, NotNull());
    mjsFlex* fbase = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "base"));
    ASSERT_THAT(fbase, NotNull());
    // Copy the last node's body world position into its local node offset on
    // world before reparenting it to world.
    mjsBody* n7 = mjs_asBody(
        mjs_findElement(spec, mjOBJ_BODY, (*fbase->nodebody)[7].c_str()));
    ASSERT_THAT(n7, NotNull());
    (*fbase->nodebody)[7] = "world";
    (*fbase->node)[21] = n7->pos[0];
    (*fbase->node)[22] = n7->pos[1];
    (*fbase->node)[23] = n7->pos[2];
    MjModelPtr m(mj_compile(spec, nullptr));
    mj_deleteSpec(spec);
    ASSERT_THAT(m.get(), NotNull());
    mjData* d = mj_makeData(m.get());
    int f_base = mj_name2id(m.get(), mjOBJ_FLEX, "base");
    int f_slid = mj_name2id(m.get(), mjOBJ_FLEX, "slider");
    ASSERT_GT(m->flex_interp[f_base], 0);
    for (int ln = 0; ln < m->flex_nodenum[f_base]; ln++) {
      ASSERT_EQ(m->flex_nodebodyid[m->flex_nodeadr[f_base] + ln], 0);
    }
    for (int s = 0; s < 20; s++) mj_step(m.get(), d);
    int na_s = m->flex_nodeadr[f_slid], nn_s = m->flex_nodenum[f_slid];
    for (int ln = 0; ln < nn_s; ln++) {
      int da = m->body_dofadr[m->flex_nodebodyid[na_s + ln]];
      d->qvel[da + 0] = 0.6;
    }
    mjtNum zmin = 1e9;
    int va = m->flex_vertadr[f_slid], nv = m->flex_vertnum[f_slid];
    for (int s = 0; s < 40; s++) {
      mj_step(m.get(), d);
      ASSERT_EQ(d->ncon, 0);
      ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
      for (int v = 0; v < nv; v++) {
        zmin = std::min(zmin, d->flexvert_xpos[3 * (va + v) + 2]);
      }
    }
    mjtNum xmean = 0;
    for (int v = 0; v < nv; v++) {
      xmean += d->flexvert_xpos[3 * (va + v)] / nv;
    }
    *out_x = xmean;
    *out_zmin = zmin;
    mj_deleteData(d);
  };

  mjtNum x_slip = 0, zmin_slip = 0;
  mjtNum x_fric = 0, zmin_fric = 0;
  run(1, 0.0, &x_slip, &zmin_slip);
  run(3, 0.8, &x_fric, &zmin_fric);

  // Static base top is at z = 0.02 (radius 0.001).
  EXPECT_GT(zmin_slip, 0.019) << "slider tunneled into static interp obstacle";
  EXPECT_GT(zmin_fric, 0.019) << "slider tunneled into static interp obstacle";
  EXPECT_LT(x_fric, x_slip - 0.008)
      << "friction against static interp obstacle did not decelerate slider";
}

// A 0-dof child body welded to a 3-slide node body shares the parent's weld
// root: both nodes take the articulated slide-chain path rather than treating
// the welded child node as static.
TEST_F(IpcTest, InterpWeldedChildNodeFollowsSlideBody) {
  constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1" condim="1"/>
        <body name="carrier" pos="-0.02 -0.02 0.03">
          <joint name="sx" type="slide" axis="1 0 0"/>
          <joint name="sy" type="slide" axis="0 1 0"/>
          <joint name="sz" type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.2" diaginertia="1e-4 1e-4 1e-4"/>
          <body name="welded" pos="0 0 0"/>
        </body>
        <flexcomp name="pad" type="grid" dim="3" dof="trilinear"
                  count="2 2 2" cellcount="1 1 1" spacing="0.04 0.04 0.04"
                  pos="0 0 0.05" radius="0.001" mass="0.2">
          <elasticity young="5e4" poisson="0.2" damping="0.005"/>
          <contact selfcollide="none" condim="1"/>
          <pin id="0 1"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjSpec* spec = mj_parseXMLString(kXml, nullptr, nullptr, 0);
  ASSERT_THAT(spec, NotNull());
  mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "pad"));
  ASSERT_THAT(flex, NotNull());
  // Attach node 0 to the 3-slide carrier (zero local offset) and node 1 to its
  // 0-dof welded child.
  (*flex->nodebody)[0] = "carrier";
  (*flex->nodebody)[1] = "welded";
  (*flex->node)[0] = 0.0;
  (*flex->node)[1] = 0.0;
  (*flex->node)[2] = 0.0;
  (*flex->node)[3] = 0.0;
  (*flex->node)[4] = 0.0;
  (*flex->node)[5] = 0.04;
  MjModelPtr m(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(m.get(), NotNull());
  mjData* d = mj_makeData(m.get());

  int f = mj_name2id(m.get(), mjOBJ_FLEX, "pad");
  int carrier = mj_name2id(m.get(), mjOBJ_BODY, "carrier");
  int welded = mj_name2id(m.get(), mjOBJ_BODY, "welded");
  ASSERT_EQ(m->body_weldid[welded], carrier);
  ASSERT_EQ(m->flex_nodebodyid[m->flex_nodeadr[f] + 0], carrier);
  ASSERT_EQ(m->flex_nodebodyid[m->flex_nodeadr[f] + 1], welded);

  int va = m->flex_vertadr[f], nv = m->flex_vertnum[f];
  mjtNum zmin = 1e9;
  for (int s = 0; s < 100; s++) {
    mj_step(m.get(), d);
    ASSERT_EQ(d->ncon, 0);
    ASSERT_FALSE(d->warning[mjWARN_BADQACC].number);
    for (int v = 0; v < nv; v++) {
      zmin = std::min(zmin, d->flexvert_xpos[3 * (va + v) + 2]);
    }
  }
  // Carrier must descend under gravity and stop cleanly above the floor.
  EXPECT_LT(d->xpos[3 * carrier + 2], 0.02);
  EXPECT_GT(zmin, 0.0) << "welded-child pad tunneled through floor";
  mj_deleteData(d);
}

// A pinned flex on a sliding tree (npa > 0) in active contact with friction
// alongside an unconstrained spinning free rigid body must restore d->xpos /
// d->xmat to q_n before mj_fwdConstraint so discreteGyro matches a
// standalone discrete rollout of the free rigid body.
TEST_F(IpcTest, PinnedFlexWithFreeBodyMatchesDiscreteGyro) {
  constexpr char kWithFlex[] = R"(
    <mujoco>
      <option timestep="0.005" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1" friction="0.5"/>
        <body name="carrier" pos="0 0 0.002">
          <inertial pos="0 0 0" mass="0.2" diaginertia="1e-4 1e-4 1e-4"/>
          <joint name="cx" type="slide" axis="1 0 0"/>
          <joint name="cz" type="slide" axis="0 0 1"/>
          <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                    spacing="0.05 0.05 0.05" pos="0 0 0" radius="0.001"
                    rigid="true">
            <contact friction="0.5"/>
          </flexcomp>
        </body>
        <body name="spinner" pos="2 0 1">
          <freejoint name="spin"/>
          <inertial pos="0.05 -0.03 0.02" mass="1.0"
                    diaginertia="2e-3 3e-3 4e-3"/>
        </body>
      </worldbody>
    </mujoco>
  )";
  constexpr char kFreeOnly[] = R"(
    <mujoco>
      <option timestep="0.005" integrator="discrete" solver="Newton"/>
      <worldbody>
        <body name="spinner" pos="2 0 1">
          <freejoint name="spin"/>
          <inertial pos="0.05 -0.03 0.02" mass="1.0"
                    diaginertia="2e-3 3e-3 4e-3"/>
        </body>
      </worldbody>
    </mujoco>
  )";
  mjModel* mf = Load(kWithFlex);
  ASSERT_THAT(mf, NotNull());
  mjModel* mr = Load(kFreeOnly);
  ASSERT_THAT(mr, NotNull());
  mjData* df = mj_makeData(mf);
  mjData* dr = mj_makeData(mr);

  int jcx = mj_name2id(mf, mjOBJ_JOINT, "cx");
  int jf = mj_name2id(mf, mjOBJ_JOINT, "spin");
  int jr = mj_name2id(mr, mjOBJ_JOINT, "spin");
  ASSERT_GE(jcx, 0);
  ASSERT_GE(jf, 0);
  ASSERT_GE(jr, 0);
  df->qvel[mf->jnt_dofadr[jcx]] = 0.5;
  int qf = mf->jnt_qposadr[jf], vf = mf->jnt_dofadr[jf];
  int qr = mr->jnt_qposadr[jr], vr = mr->jnt_dofadr[jr];
  const mjtNum v0[6] = {1.0, -2.0, 3.0, 20.0, -15.0, 10.0};
  for (int i = 0; i < 6; i++) {
    df->qvel[vf + i] = v0[i];
    dr->qvel[vr + i] = v0[i];
  }

  for (int s = 0; s < 30; s++) {
    mj_step(mf, df);
    mj_step(mr, dr);
  }
  for (int i = 0; i < 7; i++) {
    EXPECT_NEAR(df->qpos[qf + i], dr->qpos[qr + i], MjTol(1e-10, 1e-4))
        << "qpos[" << i << "]";
  }
  for (int i = 0; i < 6; i++) {
    EXPECT_NEAR(df->qvel[vf + i], dr->qvel[vr + i], MjTol(1e-9, 1e-3))
        << "qvel[" << i << "]";
  }

  mj_deleteData(dr);
  mj_deleteData(df);
  mj_deleteModel(mr);
  mj_deleteModel(mf);
}

// Flex-on-flex sliding across shared triangle edges/vertices: seam
// deduplication keeps normal-force ripple bounded and penetration-free without
// warnings.
TEST_F(IpcTest, SeamDeduplicationSmoothSliding) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              iterations="200" tolerance="1e-8">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="bed" type="grid" count="12 6 1" spacing="0.04 0.04 0.04"
                  pos="0 0 0" dim="2" radius="0.001" rigid="true">
          <contact condim="3" friction="0.2" selfcollide="none"/>
        </flexcomp>
        <flexcomp name="pad" type="grid" count="4 4 1" spacing="0.02 0.02 0.02"
                  pos="-0.12 0 0.003" dim="2" mass="0.2" radius="0.001">
          <elasticity young="1e5" poisson="0.3" damping="0.02"/>
          <contact condim="3" friction="0.2" selfcollide="none"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  for (int i = 0; i < m->nv; i += 3) {
    d->qvel[i] = 0.5;
  }

  constexpr int kSteps = 200;
  constexpr int kWarmup = 40;
  double sum_fz = 0;
  double sum_fz2 = 0;
  int nsample = 0;
  int pad_v0 = m->flex_vertadr[1];
  int pad_nv = m->flex_vertnum[1];
  for (int s = 0; s < kSteps; s++) {
    mj_step(m, d);
    for (int v = 0; v < pad_nv; v++) {
      EXPECT_GT(d->flexvert_xpos[3 * (pad_v0 + v) + 2], 0.0);
    }
    if (s >= kWarmup) {
      double fz = 0;
      for (int i = 2; i < m->nv; i += 3) {
        fz += d->qfrc_constraint[i];
      }
      sum_fz += fz;
      sum_fz2 += fz * fz;
      nsample++;
    }
  }
  double mean_fz = sum_fz / nsample;
  double rms_fz =
      std::sqrt(std::max(0.0, sum_fz2 / nsample - mean_fz * mean_fz));
  EXPECT_NEAR(mean_fz, 0.2 * 9.81, MjTol(0.05, 0.1));
  EXPECT_LT(rms_fz, 0.15);
  for (int w = 0; w < mjNWARNING; w++) {
    EXPECT_EQ(d->warning[w].number, 0) << "warning " << w;
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

// IPC partitions work across ADVANCE, POSITION/POS_COLLISION (COL_BROAD and
// COL_NARROW), and CONSTRAINT while counting CONSTRAINT and ADVANCE once per
// step for both flex (nfd > 0) and rigid-only (nfd == 0) models, as well as
// standalone mj_forward calls.
TEST_F(IpcTest, IpcTimerAttribution) {
  static mjtNum mock_clock = 0;
  mock_clock = 0;
  struct ScopedTimer {
    mjfTime prev;
    ScopedTimer() : prev(mjcb_time) {
      mjcb_time = []() -> mjtNum {
        mock_clock += 1;
        return mock_clock;
      };
    }
    ~ScopedTimer() { mjcb_time = prev; }
  } scoped_timer;

  constexpr char kFlexIpc[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom type="plane" size="2 2 0.1"/>
        <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                  spacing="0.05 0.05 0.05" pos="0 0 0.002" radius="0.002"
                  mass="0.1">
          <elasticity young="1e4" poisson="0.2" thickness="2e-3"
                      elastic2d="both" damping="1e-3"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* mf = Load(kFlexIpc);
  ASSERT_THAT(mf, NotNull());
  mjData* df = mj_makeData(mf);

  // standalone mj_forward must record a non-zero CONSTRAINT count alongside
  // mj_fwdAcceleration's duration even when ipcSkipConstraint skips the solve
  mj_forward(mf, df);
  EXPECT_EQ(df->timer[mjTIMER_CONSTRAINT].number, 1);
  EXPECT_GT(df->timer[mjTIMER_CONSTRAINT].duration, 0);

  for (int i = 0; i < mjNTIMER; i++) {
    df->timer[i].duration = 0;
    df->timer[i].number = 0;
  }
  constexpr int kSteps = 3;
  for (int s = 0; s < kSteps; s++) {
    mj_step(mf, df);
  }
  EXPECT_EQ(df->timer[mjTIMER_STEP].number, kSteps);
  EXPECT_EQ(df->timer[mjTIMER_POSITION].number, kSteps);
  EXPECT_EQ(df->timer[mjTIMER_POS_COLLISION].number, kSteps);
  EXPECT_EQ(df->timer[mjTIMER_COL_BROAD].number, kSteps);
  EXPECT_EQ(df->timer[mjTIMER_COL_NARROW].number, kSteps);
  EXPECT_EQ(df->timer[mjTIMER_CONSTRAINT].number, kSteps);
  EXPECT_EQ(df->timer[mjTIMER_ADVANCE].number, kSteps);

  EXPECT_GT(df->timer[mjTIMER_ADVANCE].duration, 0);
  EXPECT_GT(df->timer[mjTIMER_CONSTRAINT].duration, 0);
  // mj_collision + IPC candidate/CCD sweeps each add ticks to broad & narrow
  EXPECT_GT(df->timer[mjTIMER_COL_BROAD].duration, kSteps);
  EXPECT_GT(df->timer[mjTIMER_COL_NARROW].duration, kSteps);

  mjtNum sum_top = df->timer[mjTIMER_POSITION].duration +
                   df->timer[mjTIMER_VELOCITY].duration +
                   df->timer[mjTIMER_ACTUATION].duration +
                   df->timer[mjTIMER_CONSTRAINT].duration +
                   df->timer[mjTIMER_ADVANCE].duration;
  EXPECT_GE(df->timer[mjTIMER_STEP].duration, sum_top);

  mjtNum sum_pos = df->timer[mjTIMER_POS_KINEMATICS].duration +
                   df->timer[mjTIMER_POS_INERTIA].duration +
                   df->timer[mjTIMER_POS_COLLISION].duration +
                   df->timer[mjTIMER_POS_MAKE].duration +
                   df->timer[mjTIMER_POS_PROJECT].duration;
  EXPECT_GE(df->timer[mjTIMER_POSITION].duration, sum_pos);

  mjtNum sum_col = df->timer[mjTIMER_COL_BROAD].duration +
                   df->timer[mjTIMER_COL_NARROW].duration;
  EXPECT_GE(df->timer[mjTIMER_POS_COLLISION].duration, sum_col);

  mj_deleteData(df);
  mj_deleteModel(mf);

  // rigid-only model with mjENBL_IPC (nfd == 0): fwdConstraintStage and mj_ipc
  // both call mj_fwdConstraint, yet CONSTRAINT.number must stay 1 per step
  constexpr char kRigidIpc[] = R"(
    <mujoco>
      <option timestep="0.005" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom type="plane" size="2 2 0.1"/>
        <body pos="0 0 0.05">
          <freejoint/>
          <geom type="sphere" size="0.05" mass="1"/>
        </body>
      </worldbody>
    </mujoco>
  )";
  mjModel* mr = Load(kRigidIpc);
  ASSERT_THAT(mr, NotNull());
  mjData* dr = mj_makeData(mr);
  for (int s = 0; s < kSteps; s++) {
    mj_step(mr, dr);
  }
  EXPECT_EQ(dr->timer[mjTIMER_CONSTRAINT].number, kSteps);
  EXPECT_EQ(dr->timer[mjTIMER_ADVANCE].number, kSteps);
  EXPECT_GT(dr->timer[mjTIMER_CONSTRAINT].duration, 0);
  EXPECT_GT(dr->timer[mjTIMER_ADVANCE].duration, 0);

  mj_deleteData(dr);
  mj_deleteModel(mr);
}

// Helper to build a watertight closed box [-L/2, L/2]^3 flexcomp direct mesh.
static void BuildBoxMeshStrings(double L, const std::vector<double>& xs,
                                const std::vector<double>& ys,
                                const std::vector<double>& zs,
                                std::string& points, std::string& elements) {
  int nx = static_cast<int>(xs.size()) - 1;
  int ny = static_cast<int>(ys.size()) - 1;
  int nz = static_cast<int>(zs.size()) - 1;
  std::vector<int> vid((nx + 1) * (ny + 1) * (nz + 1), -1);
  auto idx = [&](int i, int j, int k) {
    return (i * (ny + 1) + j) * (nz + 1) + k;
  };
  std::ostringstream ps, es;
  int nvert = 0;
  for (int i = 0; i <= nx; i++) {
    for (int j = 0; j <= ny; j++) {
      for (int k = 0; k <= nz; k++) {
        if (i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz) {
          vid[idx(i, j, k)] = nvert++;
          ps << xs[i] * L << " " << ys[j] * L << " " << zs[k] * L << " ";
        }
      }
    }
  }
  auto add_quad = [&](int a, int b, int c, int d) {
    es << a << " " << b << " " << c << " " << a << " " << c << " " << d << " ";
  };
  for (int i = 0; i < nx; i++) {
    for (int j = 0; j < ny; j++) {
      add_quad(vid[idx(i, j, 0)], vid[idx(i, j + 1, 0)],
               vid[idx(i + 1, j + 1, 0)], vid[idx(i + 1, j, 0)]);
      add_quad(vid[idx(i, j, nz)], vid[idx(i + 1, j, nz)],
               vid[idx(i + 1, j + 1, nz)], vid[idx(i, j + 1, nz)]);
    }
  }
  for (int i = 0; i < nx; i++) {
    for (int k = 0; k < nz; k++) {
      add_quad(vid[idx(i, 0, k)], vid[idx(i + 1, 0, k)],
               vid[idx(i + 1, 0, k + 1)], vid[idx(i, 0, k + 1)]);
      add_quad(vid[idx(i, ny, k)], vid[idx(i, ny, k + 1)],
               vid[idx(i + 1, ny, k + 1)], vid[idx(i + 1, ny, k)]);
    }
  }
  for (int j = 0; j < ny; j++) {
    for (int k = 0; k < nz; k++) {
      add_quad(vid[idx(0, j, k)], vid[idx(0, j, k + 1)],
               vid[idx(0, j + 1, k + 1)], vid[idx(0, j + 1, k)]);
      add_quad(vid[idx(nx, j, k)], vid[idx(nx, j + 1, k)],
               vid[idx(nx, j + 1, k + 1)], vid[idx(nx, j, k + 1)]);
    }
  }
  points = ps.str();
  elements = es.str();
}

// A symmetric 1-cell trilinear cube whose bottom face is 12x more finely
// triangulated on x < 0 than on x > 0 must impact and settle without
// mesh-density-induced tilt or CG conditioning blow-up.
TEST_F(IpcTest, InterpolatedAsymmetricMeshSymmetricContact) {
  std::vector<double> xs;
  for (int i = 0; i <= 12; i++) xs.push_back(-0.5 + 0.5 * i / 12.0);
  xs.push_back(0.5);
  std::vector<double> ys = {-0.5, -0.25, 0.0, 0.25, 0.5};
  std::vector<double> zs = {-0.5, 0.0, 0.5};
  std::string pts, elems;
  BuildBoxMeshStrings(0.1, xs, ys, zs, pts, elems);

  std::ostringstream ss;
  ss << R"(<mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG"
            iterations="200" tolerance="1e-8">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="1 1 0.1"/>
      <flexcomp name="blk" type="direct" point=")"
     << pts << R"(" element=")" << elems
     << R"(" dim="2" dof="trilinear" cellcount="1 1 1" pos="0 0 0.08"
            mass="1.0" radius="0.001">
        <elasticity young="1e5" poisson="0.3" damping="0.01"/>
        <contact condim="1" selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(ss.str().c_str());
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);

  int nnode = m->flex_nodenum[0];
  int n0 = m->flex_nodeadr[0];
  double zmid = 0;
  for (int i = 0; i < nnode; i++) zmid += m->flex_node0[3 * (n0 + i) + 2];
  zmid /= nnode;

  double max_tilt = 0;
  int max_iter = 0;
  for (int s = 0; s < 120; s++) {
    mj_step(m, d);
    double zl = 0, zr = 0;
    int nl = 0, nr = 0;
    for (int i = 0; i < nnode; i++) {
      int b = m->flex_nodebodyid[n0 + i];
      const mjtNum* p0 = m->flex_node0 + 3 * (n0 + i);
      if (p0[2] < zmid) {
        if (p0[0] < 0) {
          zl += d->xpos[3 * b + 2];
          nl++;
        } else {
          zr += d->xpos[3 * b + 2];
          nr++;
        }
      }
    }
    max_tilt = std::max(max_tilt, std::fabs(zl / nl - zr / nr));
    max_iter = std::max(max_iter, d->solver_niter[0]);
  }
  double fl = 0, fr = 0;
  for (int i = 0; i < nnode; i++) {
    int da = m->body_dofadr[m->flex_nodebodyid[n0 + i]];
    if (da < 0) continue;
    if (m->flex_node0[3 * (n0 + i)] < 0) {
      fl += d->qfrc_constraint[da + 2];
    } else {
      fr += d->qfrc_constraint[da + 2];
    }
  }
  EXPECT_LT(max_tilt, MjTol(2e-6, 1e-4));
  EXPECT_NEAR(fl, fr, MjTol(0.05, 0.1));
  EXPECT_NEAR(fl + fr, 9.81, MjTol(0.05, 0.1));
  EXPECT_LE(max_iter, 25);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Refining the fine surface mesh of an interpolated flex (from 26 to 578
// vertices on the same 2x2x2 lattice) preserves equilibrium height and keeps
// CG iteration count bounded rather than growing with fine-mesh density.
TEST_F(IpcTest, InterpolatedRefinementBoundedCG) {
  auto run_res = [&](int N, double* zmean_out, int* max_iter_out) {
    std::vector<double> xs(N + 1), ys(N + 1);
    for (int i = 0; i <= N; i++) {
      xs[i] = ys[i] = -0.5 + static_cast<double>(i) / N;
    }
    int nz = std::max(2, N / 2);
    std::vector<double> zs(nz + 1);
    for (int i = 0; i <= nz; i++) zs[i] = -0.5 + static_cast<double>(i) / nz;
    std::string pts, elems;
    BuildBoxMeshStrings(0.1, xs, ys, zs, pts, elems);

    std::ostringstream ss;
    ss << R"(<mujoco>
      <option timestep="0.002" integrator="discrete" solver="CG"
              iterations="200" tolerance="1e-8">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom type="plane" size="1 1 0.1"/>
        <flexcomp name="blk" type="direct" point=")"
       << pts << R"(" element=")" << elems
       << R"(" dim="2" dof="trilinear" cellcount="2 2 2" pos="0 0 0.08"
              mass="1.0" radius="0.001">
          <elasticity young="1e5" poisson="0.3" damping="0.01"/>
          <contact condim="1" selfcollide="none"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    int max_iter = 0;
    for (int s = 0; s < 120; s++) {
      mj_step(m, d);
      max_iter = std::max(max_iter, d->solver_niter[0]);
    }
    double zmean = 0;
    int nv = m->flex_vertnum[0];
    for (int v = 0; v < nv; v++) zmean += d->flexvert_xpos[3 * v + 2];
    *zmean_out = zmean / nv;
    *max_iter_out = max_iter;
    mj_deleteData(d);
    mj_deleteModel(m);
  };

  double z_coarse = 0, z_fine = 0;
  int it_coarse = 0, it_fine = 0;
  run_res(2, &z_coarse, &it_coarse);
  run_res(12, &z_fine, &it_fine);
  EXPECT_NEAR(z_coarse, z_fine, MjTol(1e-4, 5e-4));
  EXPECT_LE(it_fine, 25);
}

// Direct dim=2 stiff lightweight sheet: the elastic stiffness floor keeps
// normal AL stiffness mu and adhesive tangential hold cmax = h*mu independent
// of vanishing physical vertex mass (and disables cleanly under mjDSBL_SPRING).
TEST_F(IpcTest, Direct2dElasticMassFloorVanishingMassAndSpringFlag) {
  auto build_sheet = [&](double mass, double adhesion, double z0,
                         double timestep, const char* elastic2d,
                         bool edge_eq = false) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep=")"
       << timestep << R"(" integrator="discrete" gravity="0 0 0"/>
      <worldbody>
        <geom type="plane" size="1 1 0.1"/>
        <flexcomp name="s" type="grid" dim="2" count="3 3 1"
          spacing="0.015 0.015 0.015" pos="0 0 )"
       << z0 << R"(" mass=")" << mass << R"(" radius="0.001">)";
    if (elastic2d != nullptr) {
      ss << R"(
          <elasticity young="3e7" poisson="0.3" thickness="4.5e-4"
            elastic2d=")"
         << elastic2d << R"("/>)";
    }
    ss << R"(
          <contact ipc="true" selfcollide="none" adhesion=")"
       << adhesion << R"(" gap="0.004" adhesionside="neg"/>
          )"
       << (edge_eq ? R"(<edge equality="true"/>)" : "") << R"(
        </flexcomp>
      </worldbody>
    </mujoco>)";
    return MjModelPtr(Load(ss.str().c_str()));
  };

  auto measure_shear = [&](double mass, bool disable_spring) {
    MjModelPtr m =
        build_sheet(mass, /*adhesion=*/14000, /*z0=*/0.001, 0.002, "both");
    EXPECT_THAT(m.get(), NotNull());
    if (disable_spring) m->opt.disableflags |= mjDSBL_SPRING;
    MjDataPtr d = MakeData(m);
    const mjtNum fx_total = static_cast<mjtNum>(0.5);
    const int nv = m->flex_vertnum[0];
    // Establish adhesion then apply uniform tangential pull.
    mj_step(m.get(), d.get());
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    double x0 = 0;
    for (int v = 0; v < nv; v++) x0 += d->flexvert_xpos[3 * v];
    x0 /= nv;
    for (int v = 0; v < nv; v++) {
      d->qfrc_applied[m->body_dofadr[m->flex_vertbodyid[v]]] = fx_total / nv;
    }
    for (int s = 0; s < 10; s++) mj_step(m.get(), d.get());
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    double x1 = 0;
    for (int v = 0; v < nv; v++) x1 += d->flexvert_xpos[3 * v];
    x1 /= nv;
    return x1 - x0;
  };

  // Dropping mass 1000x leaves tangential creep tiny and virtually unchanged.
  double dx_heavy = measure_shear(1e-4, false);
  double dx_light = measure_shear(1e-7, false);
  EXPECT_GT(dx_heavy, 0.0);
  EXPECT_LT(dx_light, 1e-4);
  EXPECT_NEAR(dx_light, dx_heavy, MjTol(2e-6, 1e-5));

  // Disabling springs removes the elastic floor and exposes soft mass-only
  // cmax.
  double dx_nospring = measure_shear(1e-6, true);
  EXPECT_GT(dx_nospring, 100.0 * dx_light);

  // Normal contact resolution on a slight overlap stays stiff when mass drops
  // (without the floor, mu = omega2 * m_v is too soft to clear the overlap in
  // one step).
  auto measure_normal = [&](double mass, bool disable_spring) {
    MjModelPtr m =
        build_sheet(mass, /*adhesion=*/0, /*z0=*/0.0009, 0.0001, "both");
    EXPECT_THAT(m.get(), NotNull());
    if (disable_spring) m->opt.disableflags |= mjDSBL_SPRING;
    MjDataPtr d = MakeData(m);
    mj_step(m.get(), d.get());
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    double zmin = 1e9;
    for (int v = 0; v < m->flex_vertnum[0]; v++) {
      zmin = std::min(zmin, static_cast<double>(d->flexvert_xpos[3 * v + 2]));
    }
    return zmin;
  };
  double z_heavy = measure_normal(1e-5, false);
  double z_light = measure_normal(1e-8, false);
  double z_nospring = measure_normal(1e-8, true);
  EXPECT_GE(z_heavy, 0.001 - MjTol(1e-6, 5e-6));
  EXPECT_GE(z_light, 0.001 - MjTol(1e-6, 5e-6));
  EXPECT_LT(z_nospring, 0.00095);

  // elastic2d="none" and pure edge-equality flexes add no elastic floor and
  // step cleanly.
  auto check_no_floor = [&](const char* elastic2d, bool edge_eq) {
    MjModelPtr m = build_sheet(1e-6, /*adhesion=*/14000, /*z0=*/0.001, 0.002,
                               elastic2d, edge_eq);
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    mj_step(m.get(), d.get());
    const int nv = m->flex_vertnum[0];
    for (int v = 0; v < nv; v++) {
      d->qfrc_applied[m->body_dofadr[m->flex_vertbodyid[v]]] =
          static_cast<mjtNum>(0.5) / nv;
    }
    for (int s = 0; s < 5; s++) mj_step(m.get(), d.get());
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    double dx = 0;
    for (int v = 0; v < nv; v++) {
      EXPECT_TRUE(std::isfinite(d->flexvert_xpos[3 * v]));
      dx += d->flexvert_xpos[3 * v];
    }
    EXPECT_GT(dx / nv, 20.0 * dx_light);
  };
  check_no_floor("none", false);
  check_no_floor(nullptr, true);

  // Bending-only direct dim=2 flex contributes a positive elastic floor.
  MjModelPtr m_bend =
      build_sheet(1e-7, /*adhesion=*/14000, /*z0=*/0.001, 0.002, "bend");
  ASSERT_THAT(m_bend.get(), NotNull());
  const int nv_bend = m_bend->flex_vertnum[0];
  auto step_bend = [&](bool dis) {
    m_bend->opt.disableflags = dis ? mjDSBL_SPRING : 0;
    MjDataPtr db = MakeData(m_bend);
    mj_step(m_bend.get(), db.get());
    for (int v = 0; v < nv_bend; v++) {
      db->qfrc_applied[m_bend->body_dofadr[m_bend->flex_vertbodyid[v]]] =
          static_cast<mjtNum>(0.01) / nv_bend;
    }
    for (int s = 0; s < 5; s++) mj_step(m_bend.get(), db.get());
    mj_kinematics(m_bend.get(), db.get());
    mj_flex(m_bend.get(), db.get());
    double dx = 0;
    for (int v = 0; v < nv_bend; v++) dx += db->flexvert_xpos[3 * v];
    return dx / nv_bend;
  };
  EXPECT_LT(step_bend(false), 0.5 * step_bend(true));
}

// The direct dim=2 elastic mass floor is invariant to 3D rigid rotation of the
// rest configuration (using rest edge lengths and scaled flex_vert0).
TEST_F(IpcTest, Direct2dElasticMassFloorRotationInvariance) {
  auto run_rot = [&](const std::array<double, 9>& R) {
    auto rot = [&](double x, double y, double z) {
      return std::array<double, 3>{R[0] * x + R[1] * y + R[2] * z,
                                   R[3] * x + R[4] * y + R[5] * z,
                                   R[6] * x + R[7] * y + R[8] * z};
    };
    std::string pts;
    for (double lx : {-0.015, 0.0, 0.015}) {
      for (double ly : {-0.015, 0.0, 0.015}) {
        auto p = rot(lx, ly, 0.001);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%.12g %.12g %.12g ", p[0], p[1], p[2]);
        pts += buf;
      }
    }
    auto nz = rot(0, 0, 1);
    auto tx = rot(1, 0, 0);
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option integrator="discrete" gravity="0 0 0"/>
      <worldbody>
        <geom type="plane" size="1 1 0.1" zaxis=")"
       << nz[0] << " " << nz[1] << " " << nz[2] << R"("/>
        <flexcomp name="s" type="direct" dim="2" mass="1e-6" radius="0.001"
          point=")"
       << pts << R"("
          element="0 3 4 0 4 1 1 4 5 1 5 2 3 6 7 3 7 4 4 7 8 4 8 5">
          <elasticity young="1e7" poisson="0.3" thickness="1e-3"
            elastic2d="both"/>
          <contact ipc="true" selfcollide="none" adhesion="14000" gap="0.004"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    MjModelPtr m(Load(ss.str().c_str()));
    EXPECT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    mj_step(m.get(), d.get());
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    const int nv = m->flex_vertnum[0];
    double s0 = 0;
    for (int v = 0; v < nv; v++) {
      s0 += tx[0] * d->flexvert_xpos[3 * v] +
            tx[1] * d->flexvert_xpos[3 * v + 1] +
            tx[2] * d->flexvert_xpos[3 * v + 2];
    }
    s0 /= nv;
    for (int v = 0; v < nv; v++) {
      int da = m->body_dofadr[m->flex_vertbodyid[v]];
      for (int c = 0; c < 3; c++) {
        d->qfrc_applied[da + c] = static_cast<mjtNum>(0.5 * tx[c] / nv);
      }
    }
    for (int s = 0; s < 10; s++) mj_step(m.get(), d.get());
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    double s1 = 0;
    for (int v = 0; v < nv; v++) {
      s1 += tx[0] * d->flexvert_xpos[3 * v] +
            tx[1] * d->flexvert_xpos[3 * v + 1] +
            tx[2] * d->flexvert_xpos[3 * v + 2];
    }
    return s1 / nv - s0;
  };

  std::array<double, 9> I = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  mjtNum axis[3] = {static_cast<mjtNum>(1), static_cast<mjtNum>(2),
                    static_cast<mjtNum>(-1.5)};
  mju_normalize3(axis);
  mjtNum quat[4], rmat[9];
  mju_axisAngle2Quat(quat, axis, static_cast<mjtNum>(0.93));
  mju_quat2Mat(rmat, quat);
  std::array<double, 9> R;
  for (int i = 0; i < 9; i++) R[i] = static_cast<double>(rmat[i]);

  double ds_id = run_rot(I);
  double ds_rot = run_rot(R);
  EXPECT_GT(ds_id, 0.0);
  EXPECT_LT(ds_id, 1e-4);
  EXPECT_NEAR(ds_rot, ds_id, MjTol(1e-7, 1e-5));
}

// The elastic mass floor adjusts contact stiffness only and does not alter
// physical inertia or gravitational free-fall of a lightweight direct dim=2
// sheet.
TEST_F(IpcTest, Direct2dElasticMassFloorPreservesFreeFallInertia) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <worldbody>
      <flexcomp name="s" type="grid" dim="2" count="3 3 1"
        spacing="0.015 0.015 0.015" pos="0 0 0.5" mass="1e-4" radius="0.001">
        <elasticity young="1e7" poisson="0.3" thickness="4.5e-4"
          elastic2d="both"/>
        <contact ipc="true" selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  const int nv = m->flex_vertnum[0];
  const double ax = 100.0;
  for (int v = 0; v < nv; v++) {
    int bid = m->flex_vertbodyid[v];
    d->qfrc_applied[m->body_dofadr[bid]] =
        m->body_mass[bid] * static_cast<mjtNum>(ax);
  }
  const int nsteps = 10;
  const double h = static_cast<double>(m->opt.timestep);
  for (int s = 0; s < nsteps; s++) mj_step(m.get(), d.get());
  mj_kinematics(m.get(), d.get());
  mj_flex(m.get(), d.get());

  double vz_exp = -9.81 * nsteps * h;
  double vx_exp = ax * nsteps * h;
  double z_exp = 0.5 - 9.81 * h * h * (nsteps * (nsteps + 1) / 2.0);
  double x_exp = ax * h * h * (nsteps * (nsteps + 1) / 2.0);
  for (int v = 0; v < nv; v++) {
    int da = m->body_dofadr[m->flex_vertbodyid[v]];
    EXPECT_NEAR(d->qvel[da], vx_exp, MjTol(1e-9, 5e-3));
    EXPECT_NEAR(d->qvel[da + 2], vz_exp, MjTol(1e-9, 5e-3));
    EXPECT_NEAR(d->flexvert_xpos[3 * v + 2], z_exp, MjTol(1e-10, 1e-4));
  }
  double xmean = 0;
  for (int v = 0; v < nv; v++) xmean += d->flexvert_xpos[3 * v];
  EXPECT_NEAR(xmean / nv, x_exp, MjTol(1e-10, 1e-4));
}

//---------------------------------- IPC Flex Adhesion
//---------------------------------------------

TEST_F(IpcTest, AdhesionSchemaAndDefaults) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <flexcomp name="plain" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        pos="0 0 0.05" mass="0.01" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="sticky" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        pos="0 0.2 0.05" mass="0.01" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" adhesion="2500" gap="0.004"
          adhesionside="neg"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  EXPECT_MJTNUM_EQ(m->flex_adhesion[0], 0.0);
  EXPECT_MJTNUM_EQ(m->flex_gap[0], 0.0);
  EXPECT_EQ(m->flex_adhesionside[0], 0);
  EXPECT_MJTNUM_EQ(m->flex_adhesion[1], 2500.0);
  EXPECT_MJTNUM_EQ(m->flex_gap[1], 0.004);
  EXPECT_EQ(m->flex_adhesionside[1], 2);
  mj_deleteModel(m);

  // invalid parameters are rejected
  char err[1024];
  EXPECT_EQ(LoadModelFromString(R"(
  <mujoco>
    <worldbody>
      <flexcomp name="bad" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        mass="0.01">
        <contact adhesion="-10"/>
      </flexcomp>
    </worldbody>
  </mujoco>)",
                                err, sizeof(err)),
            nullptr);
  EXPECT_EQ(LoadModelFromString(R"(
  <mujoco>
    <worldbody>
      <flexcomp name="bad" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        mass="0.01">
        <contact adhesion="inf"/>
      </flexcomp>
    </worldbody>
  </mujoco>)",
                                err, sizeof(err)),
            nullptr);
  EXPECT_EQ(LoadModelFromString(R"(
  <mujoco>
    <worldbody>
      <flexcomp name="bad" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        mass="0.01">
        <contact gap="-0.001"/>
      </flexcomp>
    </worldbody>
  </mujoco>)",
                                err, sizeof(err)),
            nullptr);
  EXPECT_EQ(LoadModelFromString(R"(
  <mujoco>
    <worldbody>
      <flexcomp name="bad" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        mass="0.01">
        <contact gap="inf"/>
      </flexcomp>
    </worldbody>
  </mujoco>)",
                                err, sizeof(err)),
            nullptr);
  EXPECT_EQ(LoadModelFromString(R"(
  <mujoco>
    <worldbody>
      <flexcomp name="bad" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        mass="0.01">
        <contact adhesion="100" adhesionside="invalid"/>
      </flexcomp>
    </worldbody>
  </mujoco>)",
                                err, sizeof(err)),
            nullptr);

  // NaN / out-of-range enum via mjSpec is rejected by mjCFlex::Compile
  mjSpec* spec = mj_parseXMLString(kXml, nullptr, err, sizeof(err));
  ASSERT_THAT(spec, NotNull());
  mjsFlex* sticky = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "sticky"));
  ASSERT_THAT(sticky, NotNull());
  sticky->adhesion = NAN;
  EXPECT_EQ(mj_compile(spec, nullptr), nullptr);
  sticky->adhesion = 2500.0;
  sticky->gap = NAN;
  EXPECT_EQ(mj_compile(spec, nullptr), nullptr);
  sticky->gap = 0.004;
  sticky->adhesionside = 3;
  EXPECT_EQ(mj_compile(spec, nullptr), nullptr);
  mj_deleteSpec(spec);
}

// One-sidedness: a 2D tape placed just below a ceiling plane (normal -Z) sticks
// under gravity when its +n face (facing +Z toward the ceiling) is sticky
// (adhesionside="pos"), and falls freely when only its -n face is sticky
// (adhesionside="neg").
TEST_F(IpcTest, AdhesionOneSidedGate) {
  auto run_ceiling = [&](const char* side) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="ceil" type="plane" pos="0 0 0" zaxis="0 0 -1"
          size="1 1 0.1"/>
        <flexcomp name="tape" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0 0 -0.001" mass="0.005"
          radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="none" adhesion="2000" gap="0.004"
            adhesionside=")"
       << side << R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    EXPECT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
    }
    double zmean = 0;
    for (int v = 0; v < m->flex_vertnum[0]; v++) {
      zmean += d->flexvert_xpos[3 * v + 2];
    }
    zmean /= m->flex_vertnum[0];
    mj_deleteData(d);
    mj_deleteModel(m);
    return zmean;
  };

  double z_sticky = run_ceiling("pos");   // sticky +Z face meets ceiling
  double z_backing = run_ceiling("neg");  // non-sticky +Z face meets ceiling
  double z_both = run_ceiling("both");    // double-sided tape sticks too

  EXPECT_GT(
      z_sticky,
      -0.003);  // stays stuck to ceiling (within standoff + small elastic sag)
  EXPECT_GT(z_both, -0.003);  // double-sided also stays stuck
  EXPECT_LT(z_backing,
            -0.15);  // falls freely (~ -0.5 * 9.81 * 0.2^2 = -0.196 m)
}

// Shear holding at zero normal load: a tape stuck to a vertical wall holds its
// own weight against gravity pulling tangentially down the wall, whereas a
// non-adhesive tape falls freely.
TEST_F(IpcTest, AdhesionShearHoldZeroNormalLoad) {
  auto run_wall = [&](double adhesion) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="wall" type="plane" pos="0 0 0" zaxis="1 0 0"
          size="1 1 0.1"/>
        <flexcomp name="tape" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0.001 0 0.2" euler="0 90 0"
          mass="0.005" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact condim="3" friction="1 0.005 0.0001" selfcollide="none"
            adhesion=")"
       << adhesion << R"(" gap="0.004" adhesionside="neg"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    EXPECT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
    }
    double zmean = 0, xmean = 0;
    for (int v = 0; v < m->flex_vertnum[0]; v++) {
      xmean += d->flexvert_xpos[3 * v + 0];
      zmean += d->flexvert_xpos[3 * v + 2];
    }
    xmean /= m->flex_vertnum[0];
    zmean /= m->flex_vertnum[0];
    mj_deleteData(d);
    mj_deleteModel(m);
    return std::pair<double, double>{xmean, zmean};
  };

  auto [x_adh, z_adh] = run_wall(2000.0);
  auto [x_none, z_none] = run_wall(0.0);

  // Sticky tape holds on the wall (initial z = 0.2, tiny viscous creep < 1 mm)
  EXPECT_NEAR(x_adh, 0.001, MjTol(1e-11, 1e-8));
  EXPECT_GT(z_adh, 0.195);
  // Non-sticky tape drops under gravity (~0.2 - 0.196 = 0.004)
  EXPECT_LT(z_none, 0.05);
}

// Helper for 90-degree peel test at configurable mesh resolution (nx x ny).
static void RunPeelTest(int nx, int ny, double sigma, double da, int condim,
                        double damping, double* mean_peel_force_out,
                        double* final_zmin_out, double* detached_force_out,
                        int* warn_out) {
  const double L = 0.16;
  const double W = 0.04;
  const double dx = L / (nx - 1);
  const double dy = W / (ny - 1);
  const double mass = 0.004;

  // Build explicit 2D flex so left column (ix == 0) is pinned to a sliding pull
  // handle.
  std::ostringstream verts, elems, bodies;
  for (int ix = 0; ix < nx; ix++) {
    for (int iy = 0; iy < ny; iy++) {
      double px = ix * dx;
      double py = (iy - 0.5 * (ny - 1)) * dy;
      if (ix == 0) {
        bodies << " handle";
        verts << " " << px << " " << py << " 0";
      } else {
        std::string bname =
            "v_" + std::to_string(ix) + "_" + std::to_string(iy);
        bodies << " " << bname;
        verts << " 0 0 0";
      }
    }
  }
  for (int ix = 0; ix < nx - 1; ix++) {
    for (int iy = 0; iy < ny - 1; iy++) {
      int v0 = ix * ny + iy;
      int v1 = (ix + 1) * ny + iy;
      int v2 = (ix + 1) * ny + (iy + 1);
      int v3 = ix * ny + (iy + 1);
      elems << " " << v0 << " " << v1 << " " << v2 << " " << v0 << " " << v2
            << " " << v3;
    }
  }
  double vmass = mass / (nx * ny);
  std::ostringstream body_xml;
  body_xml << "<body name=\"handle\" pos=\"0 0 0.001\">"
           << "<joint name=\"slide_x\" type=\"slide\" axis=\"1 0 0\"/>"
           << "<joint name=\"lift_z\" type=\"slide\" axis=\"0 0 1\"/>"
           << "<inertial pos=\"0 0 0\" mass=\"" << (ny * vmass)
           << "\" diaginertia=\"1e-6 1e-6 1e-6\"/>"
           << "</body>\n";
  for (int ix = 1; ix < nx; ix++) {
    for (int iy = 0; iy < ny; iy++) {
      double px = ix * dx;
      double py = (iy - 0.5 * (ny - 1)) * dy;
      std::string bname = "v_" + std::to_string(ix) + "_" + std::to_string(iy);
      body_xml << "<body name=\"" << bname << "\" pos=\"" << px << " " << py
               << " 0.001\">"
               << "<joint type=\"slide\" axis=\"1 0 0\"/>"
               << "<joint type=\"slide\" axis=\"0 1 0\"/>"
               << "<joint type=\"slide\" axis=\"0 0 1\"/>"
               << "<inertial pos=\"0 0 0\" mass=\"" << vmass
               << "\" diaginertia=\"1e-8 1e-8 1e-8\"/>"
               << "</body>\n";
    }
  }

  std::ostringstream ss;
  ss << R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"
      iterations="100" tolerance="1e-8" gravity="0 0 -9.81">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom name="table" type="plane" size="1 1 0.1" condim=")"
     << condim << R"("/>
      )"
     << body_xml.str() << R"(
    </worldbody>
    <deformable>
      <flex name="tape" dim="2" radius="0.001"
        body=")"
     << bodies.str() << R"("
        vertex=")"
     << verts.str() << R"("
        element=")"
     << elems.str() << R"(">
        <elasticity young="5e6" poisson="0.2" thickness="1e-3" elastic2d="both"
          damping=")"
     << damping << R"("/>
        <contact condim=")"
     << condim << R"(" friction="1 0.005 0.0001" selfcollide="none"
          adhesion=")"
     << sigma << R"(" gap=")" << da << R"(" adhesionside="neg"/>
      </flex>
    </deformable>
    <actuator>
      <position name="pull_x" joint="slide_x" kp="200" kv="0.2"/>
      <position name="pull_z" joint="lift_z" kp="200" kv="0.2"/>
    </actuator>
  </mujoco>)";

  mjModel* m = Load(ss.str().c_str());
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);

  // True 90-degree peel trajectory: handle moves along (x, z) = (s, s) at 0.20
  // m/s so the peeled leg hangs vertically without stretching the stuck tape.
  const double v_lift = 0.20;
  const int nsteps = 560;  // reaches s = 0.224 m > L = 0.16 m
  double force_sum = 0;
  int force_cnt = 0;
  double detached_sum = 0;
  int detached_cnt = 0;
  int warnings = 0;

  for (int s = 0; s < nsteps; s++) {
    double t = s * m->opt.timestep;
    double target = v_lift * t;
    d->ctrl[0] = target;  // slide_x
    d->ctrl[1] = target;  // lift_z
    mj_step(m, d);
    for (int w = 0; w < mjNWARNING; w++) {
      warnings += d->warning[w].number;
    }
    // End-of-step implicit actuator force: kp*(ctrl - q_{n+1}) - kv*v_{n+1}
    double fz_end = 200.0 * (target - d->qpos[1]) - 0.2 * d->qvel[1];
    // Steady-state peeling window: handle height between 0.04 m and 0.12 m
    double zh = d->qpos[1];
    if (zh >= 0.04 && zh <= 0.12) {
      double f_net = fz_end - (zh / L) * mass * 9.81;
      force_sum += f_net;
      force_cnt++;
    }
    // Fully detached window: last 40 steps
    if (s >= nsteps - 40) {
      detached_sum += fz_end;
      detached_cnt++;
    }
  }

  double zmin = 1e9;
  for (int v = 0; v < m->flex_vertnum[0]; v++) {
    double zv = d->flexvert_xpos[3 * v + 2];
    EXPECT_TRUE(std::isfinite(zv));
    if (zv < zmin) zmin = zv;
  }

  *mean_peel_force_out = force_cnt > 0 ? force_sum / force_cnt : 0;
  *final_zmin_out = zmin;
  *detached_force_out = detached_cnt > 0 ? detached_sum / detached_cnt : 0;
  *warn_out = warnings;

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Tape strip sticks to a static table, peels progressively at 90 degrees
// matching Rivlin's theoretical peel force F = W * G_c = W * 0.5 * sigma * d_a,
// detaches cleanly with zero warnings, and is mesh-resolution invariant.
TEST_F(IpcTest, AdhesionTapePeelAndMeshInvariance) {
  const double sigma = 1000.0;  // N/m^2
  const double da = 0.010;  // m -> G_c = 5.0 J/m^2, W*G_c = 0.04 * 5.0 = 0.20 N
  const double f_rivlin = 0.04 * 0.5 * sigma * da;

  // Mode-I (condim=1, low damping): matches classical Rivlin F = W * G_c
  // closely
  double f_coarse = 0, zmin_coarse = 0, f_det_coarse = 0;
  int warn_coarse = 0;
  RunPeelTest(17, 5, sigma, da, /*condim=*/1, /*damping=*/2e-4, &f_coarse,
              &zmin_coarse, &f_det_coarse, &warn_coarse);

  double f_fine = 0, zmin_fine = 0, f_det_fine = 0;
  int warn_fine = 0;
  RunPeelTest(33, 9, sigma, da, /*condim=*/1, /*damping=*/2e-4, &f_fine,
              &zmin_fine, &f_det_fine, &warn_fine);

  // Mixed-mode (condim=3, with shear adhesion): higher effective peel force,
  // still mesh-invariant
  double f_fric_c = 0, zmin_fc = 0, f_det_fc = 0;
  int warn_fc = 0;
  RunPeelTest(17, 5, sigma, da, /*condim=*/3, /*damping=*/2e-3, &f_fric_c,
              &zmin_fc, &f_det_fc, &warn_fc);

  EXPECT_EQ(warn_coarse, 0);
  EXPECT_EQ(warn_fine, 0);
  EXPECT_EQ(warn_fc, 0);
  // Entire tape detached well above table (z > 0.04 m)
  EXPECT_GT(zmin_coarse, 0.04);
  EXPECT_GT(zmin_fine, 0.04);
  EXPECT_GT(zmin_fc, 0.04);
  // Once detached, actuator force returns to tape weight (~0.004 * 9.81 =
  // 0.0392 N)
  EXPECT_NEAR(f_det_coarse, 0.004 * 9.81, MjTol(1e-3, 1e-3));
  EXPECT_NEAR(f_det_fine, 0.004 * 9.81, MjTol(1e-3, 1e-3));
  // Steady-state Mode-I peel force matches Rivlin W*G_c and is mesh-resolution
  // invariant
  EXPECT_NEAR(f_coarse, f_rivlin, MjTol(0.15, 0.15) * f_rivlin);
  EXPECT_NEAR(f_fine, f_rivlin, MjTol(0.10, 0.10) * f_rivlin);
  EXPECT_NEAR(f_coarse, f_fine, MjTol(0.10, 0.10) * f_rivlin);
  // Shear adhesion increases effective mixed-mode peel resistance
  EXPECT_GT(f_fric_c, f_coarse);
}

// Flex-to-flex adhesion: a sticky tape strip sticks to a second flex strip
// underneath it against upside-down gravity, and a flat self-colliding sticky
// strip does not shrink in-plane.
TEST_F(IpcTest, AdhesionFlexToFlexAndSelfFlatStability) {
  // 1) Flex-to-flex: bottom strip pinned to ceiling, top (lower) sticky strip
  // hangs
  //    from it under gravity when sticky face faces up (+1), and falls when
  //    adhesion=0.
  auto run_ff = [&](double sigma) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="base" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0 0 0" mass="0.005" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="none"/>
          <pin range="0 20"/>
        </flexcomp>
        <flexcomp name="tape" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0 0 -0.001" mass="0.005"
          radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="none" adhesion=")"
       << sigma << R"(" gap="0.004" adhesionside="pos"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    EXPECT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
    }
    double zmean = 0;
    int v0 = m->flex_vertadr[1], nv = m->flex_vertnum[1];
    for (int v = 0; v < nv; v++) {
      zmean += d->flexvert_xpos[3 * (v0 + v) + 2];
    }
    zmean /= nv;
    mj_deleteData(d);
    mj_deleteModel(m);
    return zmean;
  };

  double z_ff_sticky = run_ff(2500.0);
  double z_ff_plain = run_ff(0.0);
  EXPECT_GT(z_ff_sticky, -0.004);
  EXPECT_LT(z_ff_plain, -0.15);

  // 2) Self-colliding flat sticky strip with gap > mesh spacing does not
  //    shrink in-plane (self-adhesion face-alignment filter rejects in-plane
  //    pairs).
  static constexpr char kSelfFlatXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" gravity="0 0 0">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <flexcomp name="flat" type="grid" count="9 3 1"
        spacing="0.005 0.005 0.005" pos="0 0 0.05" mass="0.005" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3" elastic2d="both"
          damping="0.005"/>
        <contact selfcollide="auto" adhesion="5000" gap="0.012"
          adhesionside="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kSelfFlatXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  mj_forward(m, d);
  auto xspan = [&]() {
    double lo = 1e9, hi = -1e9;
    for (int v = 0; v < m->flex_vertnum[0]; v++) {
      double xv = d->flexvert_xpos[3 * v];
      lo = std::min(lo, xv);
      hi = std::max(hi, xv);
    }
    return hi - lo;
  };
  double span0 = xspan();
  for (int s = 0; s < 50; s++) mj_step(m, d);
  double span1 = xspan();
  EXPECT_NEAR(span1, span0, MjTol(1e-10, 1e-6));
  mj_deleteData(d);
  mj_deleteModel(m);

  // 3) Self-adhesion fold: a single U-folded tape strip with its upper leg
  // pinned
  //    at z=0 and lower leg folded directly underneath at z=-0.001 sticks to
  //    itself against gravity when adhesion > 0, and unfolds/drops when
  //    adhesion=0.
  auto run_self_fold = [&](double sigma) {
    // 10 stations along the U-fold: 0..4 pinned on top leg (x = 0.04..0, z =
    // 0), 5..9 free on bottom leg (x = 0..0.04, z = -0.001), width ny=3 along
    // y.
    const int nlen = 10, ny = 3;
    const double dy = 0.01;
    const double xs[10] = {0.04, 0.03, 0.02, 0.01, 0.0,
                           0.0,  0.01, 0.02, 0.03, 0.04};
    const double zs[10] = {0.0,    0.0,    0.0,    0.0,    0.0,
                           -0.001, -0.001, -0.001, -0.001, -0.001};
    std::ostringstream bodies, verts, elems, body_xml;
    const double vmass = 0.004 / (nlen * ny);
    for (int i = 0; i < nlen; i++) {
      for (int iy = 0; iy < ny; iy++) {
        double py = (iy - 1) * dy;
        if (i < 5) {
          bodies << " world";
          verts << " " << xs[i] << " " << py << " " << zs[i];
        } else {
          std::string bn = "f_" + std::to_string(i) + "_" + std::to_string(iy);
          bodies << " " << bn;
          verts << " 0 0 0";
          body_xml << "<body name=\"" << bn << "\" pos=\"" << xs[i] << " " << py
                   << " " << zs[i] << "\">"
                   << "<joint type=\"slide\" axis=\"1 0 0\"/>"
                   << "<joint type=\"slide\" axis=\"0 1 0\"/>"
                   << "<joint type=\"slide\" axis=\"0 0 1\"/>"
                   << "<inertial pos=\"0 0 0\" mass=\"" << vmass
                   << "\" diaginertia=\"1e-8 1e-8 1e-8\"/></body>\n";
        }
      }
    }
    for (int i = 0; i < nlen - 1; i++) {
      for (int iy = 0; iy < ny - 1; iy++) {
        int v0 = i * ny + iy;
        int v1 = (i + 1) * ny + iy;
        int v2 = (i + 1) * ny + (iy + 1);
        int v3 = i * ny + (iy + 1);
        elems << " " << v0 << " " << v1 << " " << v2 << " " << v0 << " " << v2
              << " " << v3;
      }
    }
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
        gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        )"
       << body_xml.str() << R"(
      </worldbody>
      <deformable>
        <flex name="fold" dim="2" radius="0.001"
          body=")"
       << bodies.str() << R"("
          vertex=")"
       << verts.str() << R"("
          element=")"
       << elems.str() << R"(">
          <elasticity young="5e5" poisson="0.2" thickness="5e-4"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="auto" adhesion=")"
       << sigma << R"(" gap="0.004" adhesionside="both"/>
        </flex>
      </deformable>
    </mujoco>)";
    mjModel* mf = Load(ss.str().c_str());
    EXPECT_THAT(mf, NotNull());
    mjData* df = mj_makeData(mf);
    for (int s = 0; s < 80; s++) mj_step(mf, df);
    // Measure z of the free tip (i == 9)
    double ztip = 0;
    for (int iy = 0; iy < ny; iy++) {
      ztip += df->flexvert_xpos[3 * (9 * ny + iy) + 2];
    }
    ztip /= ny;
    mj_deleteData(df);
    mj_deleteModel(mf);
    return ztip;
  };

  double z_fold_sticky = run_self_fold(2500.0);
  double z_fold_plain = run_self_fold(0.0);
  EXPECT_GT(z_fold_sticky, -0.004);  // stays stuck to upper half of itself
  EXPECT_LT(z_fold_plain, -0.025);   // unfolds downward under gravity
}

// A thin flexible 2D adhesive tape strip (tight gap=1.5 mm, single pull tab on
// one end, free draping tail on the other) lies across a 3D trilinear flex cube
// resting on a table. Pulling only the left end upward bends the tape, wraps
// its free tail over the far edge, tilts the cube, and hoists the dangling 3D
// cube cleanly off the table. Non-sticky (adhesion=0) and wrong-side
// (adhesionside="pos") strips slide right off and leave the cube on the table.
TEST_F(IpcTest, AdhesionTapeLifts3DFlexCube) {
  auto run_lift = [&](double sigma, const char* side, double* z_cube_min_out,
                      double* z_cube_mean_out, double* z_tape_mean_out,
                      int* warn_out, int* total_niter_out = nullptr) {
    const int nx = 19, ny = 5;
    const double L = 0.11, W = 0.036;
    const double dx = L / (nx - 1), dy = W / (ny - 1);
    const double z0 = 0.0525;  // sits right on top of the 0.051 m cube
    const double vmass = 0.0015 / (nx * ny);

    std::ostringstream bodies, verts, elems, body_xml;
    body_xml << "<body name=\"tab\" pos=\"0 0 " << z0 << "\">"
             << "<joint name=\"tab_z\" type=\"slide\" axis=\"0 0 1\"/>"
             << "<inertial pos=\"0 0 0\" mass=\"0.005\" "
                "diaginertia=\"1e-6 1e-6 1e-6\"/></body>\n";
    for (int ix = 0; ix < nx; ix++) {
      for (int iy = 0; iy < ny; iy++) {
        double px = ix * dx;
        double py = (iy - 0.5 * (ny - 1)) * dy;
        if (ix == 0) {
          bodies << " tab";
          verts << " " << px << " " << py << " 0";
        } else {
          std::string bn = "t_" + std::to_string(ix) + "_" + std::to_string(iy);
          bodies << " " << bn;
          verts << " 0 0 0";
          body_xml << "<body name=\"" << bn << "\" pos=\"" << px << " " << py
                   << " " << z0 << "\">"
                   << "<joint type=\"slide\" axis=\"1 0 0\"/>"
                   << "<joint type=\"slide\" axis=\"0 1 0\"/>"
                   << "<joint type=\"slide\" axis=\"0 0 1\"/>"
                   << "<inertial pos=\"0 0 0\" mass=\"" << vmass
                   << "\" diaginertia=\"1e-9 1e-9 1e-9\"/></body>\n";
        }
      }
    }
    for (int ix = 0; ix < nx - 1; ix++) {
      for (int iy = 0; iy < ny - 1; iy++) {
        int v0 = ix * ny + iy;
        int v1 = (ix + 1) * ny + iy;
        int v2 = (ix + 1) * ny + (iy + 1);
        int v3 = ix * ny + (iy + 1);
        elems << " " << v0 << " " << v1 << " " << v2 << " " << v0 << " " << v2
              << " " << v3;
      }
    }

    std::ostringstream ss;
    ss << R"(<mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"
              iterations="100" tolerance="1e-8" gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="table" type="plane" size="1 1 0.1" condim="3"
              friction="0.8 0.005 0.0001"/>
        <flexcomp name="cube" type="grid" dim="3" dof="trilinear"
                  count="3 3 3" cellcount="2 2 2"
                  spacing="0.025 0.025 0.025" pos="0.050 0 0.026"
                  mass="0.012" radius="0.001">
          <elasticity young="1.0e4" poisson="0.3" damping="0.012"/>
          <contact condim="3" friction="0.8 0.005 0.0001" selfcollide="none"/>
        </flexcomp>
        )"
       << body_xml.str() << R"(
      </worldbody>
      <deformable>
        <flex name="tape" dim="2" radius="0.0008"
              body=")"
       << bodies.str() << R"("
              vertex=")"
       << verts.str() << R"("
              element=")"
       << elems.str() << R"(">
          <elasticity young="3e6" poisson="0.25" thickness="2.5e-4"
                      elastic2d="both" damping="0.002"/>
          <contact condim="3" friction="1.0 0.005 0.0001" selfcollide="none"
                   adhesion=")"
       << sigma << R"(" gap="0.0015" adhesionside=")" << side << R"("/>
        </flex>
      </deformable>
      <actuator>
        <velocity name="lift" joint="tab_z" kv="30"/>
      </actuator>
    </mujoco>)";

    mjModel* m = Load(ss.str().c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);

    int warnings = 0;
    int total_niter = 0;
    const int nsteps = 500;  // 1.0 s at 0.12 m/s -> 12 cm single-end lift
    d->ctrl[0] = 0.12;
    for (int s = 0; s < nsteps; s++) {
      mj_step(m, d);
      total_niter += d->solver_niter[0];
      for (int w = 0; w < mjNWARNING; w++) warnings += d->warning[w].number;
    }

    int fcube = mj_name2id(m, mjOBJ_FLEX, "cube");
    int ftape = mj_name2id(m, mjOBJ_FLEX, "tape");
    ASSERT_GE(fcube, 0);
    ASSERT_GE(ftape, 0);
    int cv0 = m->flex_vertadr[fcube], cnv = m->flex_vertnum[fcube];
    int tv0 = m->flex_vertadr[ftape], tnv = m->flex_vertnum[ftape];
    double czmin = 1e9, czmean = 0, tzmean = 0;
    for (int v = 0; v < cnv; v++) {
      double zv = d->flexvert_xpos[3 * (cv0 + v) + 2];
      EXPECT_TRUE(std::isfinite(zv));
      if (zv < czmin) czmin = zv;
      czmean += zv;
    }
    czmean /= cnv;
    for (int v = 0; v < tnv; v++) {
      tzmean += d->flexvert_xpos[3 * (tv0 + v) + 2];
    }
    tzmean /= tnv;

    *z_cube_min_out = czmin;
    *z_cube_mean_out = czmean;
    *z_tape_mean_out = tzmean;
    *warn_out = warnings;
    if (total_niter_out) *total_niter_out = total_niter;

    mj_deleteData(d);
    mj_deleteModel(m);
  };

  double czmin_s = 0, czmean_s = 0, tzmean_s = 0;
  int warn_s = 0, niter_s = 0;
  run_lift(5000.0, "neg", &czmin_s, &czmean_s, &tzmean_s, &warn_s, &niter_s);

  double czmin_0 = 0, czmean_0 = 0, tzmean_0 = 0;
  int warn_0 = 0;
  run_lift(0.0, "neg", &czmin_0, &czmean_0, &tzmean_0, &warn_0);

  double czmin_b = 0, czmean_b = 0, tzmean_b = 0;
  int warn_b = 0;
  run_lift(5000.0, "pos", &czmin_b, &czmean_b, &tzmean_b, &warn_b);

  EXPECT_EQ(warn_s, 0);
  EXPECT_EQ(warn_0, 0);
  EXPECT_EQ(warn_b, 0);
  // Smooth one-sided taper avoids outer limit cycling across adhesionside gate
  // (hard step gate stalls at IPC_ADH_OUTER_CAP and exceeds 20k solver iters)
  EXPECT_LT(niter_s, 10000);
  // Sticky underside wraps/adheres and lifts the dangling 3D cube off the table
  EXPECT_GT(czmin_s, 0.035);
  EXPECT_GT(czmean_s, 0.070);
  // Non-sticky control and wrong-side backing slide off and leave the cube
  EXPECT_LT(czmin_0, 0.005);
  EXPECT_LT(czmean_0, 0.030);
  EXPECT_LT(czmin_b, 0.005);
  EXPECT_GT(tzmean_0, 0.10);
}

// Multiplier-gated adhesion exerts zero force at a distance before physical
// contact even inside a generous gap (5 mm), then latches once pressed into
// contact and lifts a 3D trilinear flex cube off the table.
TEST_F(IpcTest, AdhesionNoAttractionBeforeTouch) {
  const int nx = 9, ny = 5;
  const double L = 0.08, W = 0.036;
  const double dx = L / (nx - 1), dy = W / (ny - 1);
  // Start 4.0 mm above the 0.052 m contact standoff (even after ~1.5 mm
  // gravity sag, the tape belly hovers ~2.5 mm above the cube — strictly
  // inside gap = 5 mm without touching).
  const double z0 = 0.056;
  const double vmass = 0.0015 / (nx * ny);

  std::ostringstream bodies, verts, elems, body_xml;
  body_xml << "<body name=\"bar\" pos=\"0 0 " << z0 << "\">"
           << "<joint name=\"bar_z\" type=\"slide\" axis=\"0 0 1\"/>"
           << "<inertial pos=\"0 0 0\" mass=\"0.01\" "
              "diaginertia=\"1e-5 1e-5 1e-5\"/></body>\n";
  for (int ix = 0; ix < nx; ix++) {
    for (int iy = 0; iy < ny; iy++) {
      double px = -0.5 * L + ix * dx;
      double py = (iy - 0.5 * (ny - 1)) * dy;
      if (ix == 0 || ix == nx - 1) {
        bodies << " bar";
        verts << " " << px << " " << py << " 0";
      } else {
        std::string bn = "h_" + std::to_string(ix) + "_" + std::to_string(iy);
        bodies << " " << bn;
        verts << " 0 0 0";
        body_xml << "<body name=\"" << bn << "\" pos=\"" << px << " " << py
                 << " " << z0 << "\">"
                 << "<joint type=\"slide\" axis=\"1 0 0\"/>"
                 << "<joint type=\"slide\" axis=\"0 1 0\"/>"
                 << "<joint type=\"slide\" axis=\"0 0 1\"/>"
                 << "<inertial pos=\"0 0 0\" mass=\"" << vmass
                 << "\" diaginertia=\"1e-9 1e-9 1e-9\"/></body>\n";
      }
    }
  }
  for (int ix = 0; ix < nx - 1; ix++) {
    for (int iy = 0; iy < ny - 1; iy++) {
      int v0 = ix * ny + iy;
      int v1 = (ix + 1) * ny + iy;
      int v2 = (ix + 1) * ny + (iy + 1);
      int v3 = ix * ny + (iy + 1);
      elems << " " << v0 << " " << v1 << " " << v2 << " " << v0 << " " << v2
            << " " << v3;
    }
  }

  std::ostringstream ss;
  ss << R"(<mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"
            iterations="100" tolerance="1e-8" gravity="0 0 -9.81">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom name="table" type="plane" size="1 1 0.1" condim="3"
            friction="0.8 0.005 0.0001"/>
      <flexcomp name="cube" type="grid" dim="3" dof="trilinear"
                count="3 3 3" cellcount="2 2 2"
                spacing="0.025 0.025 0.025" pos="0 0 0.026"
                mass="0.012" radius="0.001">
        <elasticity young="1.0e4" poisson="0.3" damping="0.015"/>
        <contact condim="3" friction="0.8 0.005 0.0001" selfcollide="none"/>
      </flexcomp>
      )"
     << body_xml.str() << R"(
    </worldbody>
    <deformable>
      <flex name="tape" dim="2" radius="0.0008"
            body=")"
     << bodies.str() << R"("
            vertex=")"
     << verts.str() << R"("
            element=")"
     << elems.str() << R"(">
        <elasticity young="3e6" poisson="0.25" thickness="3e-4"
                    elastic2d="both" damping="0.004"/>
        <contact condim="3" friction="0.8 0.005 0.0001" selfcollide="none"
                 adhesion="5000" gap="0.005" adhesionside="neg"/>
      </flex>
    </deformable>
    <actuator>
      <position name="move_z" joint="bar_z" kp="250" kv="2.5"/>
    </actuator>
  </mujoco>)";

  mjModel* m = Load(ss.str().c_str());
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);

  int fcube = mj_name2id(m, mjOBJ_FLEX, "cube");
  int ftape = mj_name2id(m, mjOBJ_FLEX, "tape");
  ASSERT_GE(fcube, 0);
  ASSERT_GE(ftape, 0);
  int cv0 = m->flex_vertadr[fcube], cnv = m->flex_vertnum[fcube];
  int tv0 = m->flex_vertadr[ftape], tnv = m->flex_vertnum[ftape];

  int warnings = 0;
  // Phase 1: hover strictly inside gap=5 mm for 50 steps -> must exert zero
  // attractive pull (cube stays flat on table, tape hovers with lambda==0)
  d->ctrl[0] = 0.0;
  for (int s = 0; s < 50; s++) {
    mj_step(m, d);
    for (int w = 0; w < mjNWARNING; w++) warnings += d->warning[w].number;
  }
  double czmin_hover = 1e9, czmax_hover = -1e9, tzmin_hover = 1e9;
  for (int v = 0; v < cnv; v++) {
    double zv = d->flexvert_xpos[3 * (cv0 + v) + 2];
    if (zv < czmin_hover) czmin_hover = zv;
    if (zv > czmax_hover) czmax_hover = zv;
  }
  mjtNum max_tape_lam = 0;
  for (int v = 0; v < tnv; v++) {
    double zv = d->flexvert_xpos[3 * (tv0 + v) + 2];
    if (zv < tzmin_hover) tzmin_hover = zv;
    max_tape_lam =
        std::max(max_tape_lam, std::abs(d->flexvert_lambda[tv0 + v]));
  }
  EXPECT_LT(czmin_hover, 0.002);
  EXPECT_LT(czmax_hover, 0.052);
  EXPECT_GT(tzmin_hover, 0.053);   // did not snap down onto cube
  EXPECT_LT(tzmin_hover, 0.0565);  // strictly inside gap = 5 mm
  EXPECT_EQ(max_tape_lam, 0.0);

  // Phase 2: press down onto cube top (z: 0.056 -> 0.049) and dwell
  for (int s = 0; s < 80; s++) {
    d->ctrl[0] = s < 60 ? -0.0070 * (s + 1) / 60.0 : -0.0070;
    mj_step(m, d);
    for (int w = 0; w < mjNWARNING; w++) warnings += d->warning[w].number;
  }

  // Phase 3: lift up +0.075 m -> bonded tape now lifts the cube off the table
  for (int s = 0; s < 140; s++) {
    d->ctrl[0] = -0.0070 + 0.075 * (s + 1) / 140.0;
    mj_step(m, d);
    for (int w = 0; w < mjNWARNING; w++) warnings += d->warning[w].number;
  }
  double czmin_lift = 1e9;
  for (int v = 0; v < cnv; v++) {
    double zv = d->flexvert_xpos[3 * (cv0 + v) + 2];
    EXPECT_TRUE(std::isfinite(zv));
    if (zv < czmin_lift) czmin_lift = zv;
  }
  EXPECT_EQ(warnings, 0);
  EXPECT_GT(czmin_lift, 0.035);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Contact priority and force-space adhesion mixing on VERT_GEOM and VERT_TRI:
//  1. Higher-priority non-stick static geom (Teflon liner) disables adhesion.
//  2. Higher-priority flex overrides static geom_adhesion.
//  3. Equal-priority flex-geom sums flex_adhesion * area + geom_adhesion.
//  4. Higher-priority non-stick flex liner disables VERT_TRI adhesion.
TEST_F(IpcTest, AdhesionPriorityAndGeomMixing) {
  auto run_geom = [&](double f_adh, int f_prio, double g_adh, int g_prio,
                      double mass) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="ceil" type="plane" pos="0 0 0" zaxis="0 0 -1"
          size="1 1 0.1" priority=")"
       << g_prio << R"(" adhesion=")" << g_adh << R"(" gap="0.004"/>
        <flexcomp name="tape" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0 0 -0.001" mass=")"
       << mass << R"(" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="none" priority=")"
       << f_prio << R"(" adhesion=")" << f_adh
       << R"(" gap="0.004" adhesionside="pos"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    EXPECT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
    }
    double zmean = 0;
    for (int v = 0; v < m->flex_vertnum[0]; v++) {
      zmean += d->flexvert_xpos[3 * v + 2];
    }
    zmean /= m->flex_vertnum[0];
    mj_deleteData(d);
    mj_deleteModel(m);
    return zmean;
  };

  // 1) Teflon static geom (priority 1, adhesion 0) overrides sticky tape
  EXPECT_GT(run_geom(2000.0, 0, 0.0, 0, 0.005), -0.003);
  EXPECT_LT(run_geom(2000.0, 0, 0.0, 1, 0.005), -0.15);

  // 2) Higher flex_priority (1, adhesion 0) overrides sticky static geom
  EXPECT_GT(run_geom(0.0, 0, 0.05, 0, 0.005), -0.003);
  EXPECT_LT(run_geom(0.0, 1, 0.05, 0, 0.005), -0.15);

  // 3) Equal-priority force-space sum: dynamic drop from s=0 requires
  //    F_max > 2*m*g = 0.392 N; neither flex alone (~0.24 N) nor geom alone
  //    (21 * 0.012 = 0.252 N) holds, while their force-space sum (~0.492 N)
  //    holds cleanly.
  EXPECT_LT(run_geom(200.0, 0, 0.0, 0, 0.020), -0.05);
  EXPECT_LT(run_geom(0.0, 0, 0.012, 0, 0.020), -0.05);
  EXPECT_GT(run_geom(200.0, 0, 0.012, 0, 0.020), -0.004);

  // 4) Non-stick flex liner (priority 1, adhesion 0) overrides sticky tape
  auto run_ff = [&](int base_prio) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" gravity="0 0 -9.81">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="base" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0 0 0" mass="0.005" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="none" priority=")"
       << base_prio << R"("/>
          <pin range="0 20"/>
        </flexcomp>
        <flexcomp name="tape" type="grid" count="7 3 1"
          spacing="0.01 0.01 0.01" pos="0 0 -0.001" mass="0.005"
          radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0.005"/>
          <contact selfcollide="none" priority="0" adhesion="2500" gap="0.004"
            adhesionside="pos"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    EXPECT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);
    for (int s = 0; s < 100; s++) {
      mj_step(m, d);
    }
    double zmean = 0;
    int v0 = m->flex_vertadr[1], nv = m->flex_vertnum[1];
    for (int v = 0; v < nv; v++) {
      zmean += d->flexvert_xpos[3 * (v0 + v) + 2];
    }
    zmean /= nv;
    mj_deleteData(d);
    mj_deleteModel(m);
    return zmean;
  };
  EXPECT_GT(run_ff(0), -0.004);
  EXPECT_LT(run_ff(1), -0.15);
}

// Equal-priority flex-geom adhesion with unequal detachment ranges (da_f !=
// da_g) must remain C1-continuous across s0 = min(da_f, da_g) and stay active
// up to da = max(da_f, da_g).
TEST_F(IpcTest, AdhesionEqualPriorityUnequalRangeC1) {
  auto check_case = [&](double da_f, double da_g) {
    const double f_adh = 250.0;  // 250 * 0.04 * 0.04 = 0.40 N total
    const double g_adh = 0.04;   // 9 * 0.04 = 0.36 N total -> Fmax = 0.76 N
    const double fmax_expected = f_adh * 0.04 * 0.04 + 9.0 * g_adh;
    const double da = std::max(da_f, da_g);
    const double dp = 0.25 * da;
    const double da_min = std::min(da_f, da_g);

    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.0001" integrator="discrete" gravity="0 0 0">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" pos="0 0 0" size="1 1 0.1"
          priority="0" adhesion=")"
       << g_adh << R"(" gap=")" << da_g << R"("/>
        <flexcomp name="patch" type="grid" count="3 3 1"
          spacing="0.02 0.02 0.02" pos="0 0 0.001" mass="0.09" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0"/>
          <contact selfcollide="none" priority="0" adhesion=")"
       << f_adh << R"(" gap=")" << da_f << R"(" adhesionside="neg"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);

    // Establish bonding and find exact rest standoff z_eq.
    for (int i = 0; i < m->nv; i += 3) d->qfrc_applied[i + 2] = -0.01;
    for (int s = 0; s < 5; s++) mj_step(m, d);
    double z_eq = d->flexvert_xpos[2];
    double qpos_z_eq = d->qpos[2];
    EXPECT_NEAR(z_eq, 0.001, MjTol(1e-7, 1e-7));

    // Measure total downward adhesive force F(s0) at separation s0 above z_eq.
    std::vector<mjtNum> qfrc(m->nv);
    auto measure_force = [&](double s0) {
      mju_zero(d->qpos, m->nq);
      mju_zero(d->qvel, m->nv);
      mju_zero(d->qfrc_applied, m->nv);
      for (int i = 0; i < m->nq; i += 3) d->qpos[i + 2] = qpos_z_eq + s0;
      for (int v = 0; v < m->flex_vertnum[0]; v++) d->flexvert_lambda[v] = 1.0;
      mj_step(m, d);
      mj_mulM(m, d, qfrc.data(), d->qacc);
      double f_pull = 0;
      for (int i = 0; i < m->nv; i += 3) f_pull -= qfrc[i + 2];
      return f_pull;
    };

    auto expected_force = [&](double s0) {
      if (s0 <= 0 || s0 >= da) return 0.0;
      if (s0 <= dp) return fmax_expected * (s0 / dp);
      return fmax_expected * (da - s0) / (da - dp);
    };

    // Sweep tightly across s0 = da_min (must have no step discontinuity) and
    // up past da = max(da_f, da_g).
    const double eps = 1e-4;
    double f_below = measure_force(da_min - eps);
    double f_at = measure_force(da_min);
    double f_above = measure_force(da_min + eps);
    EXPECT_NEAR(f_below, expected_force(da_min - eps),
                MjTol(1e-3, 1e-3) * fmax_expected);
    EXPECT_NEAR(f_at, expected_force(da_min),
                MjTol(1e-4, 1e-4) * fmax_expected);
    EXPECT_NEAR(f_above, expected_force(da_min + eps),
                MjTol(1e-4, 1e-4) * fmax_expected);
    // No cliff drop across min(da_f, da_g)
    EXPECT_LT(std::abs(f_above - f_below), 0.08 * fmax_expected);

    // Still active at midpoint between da_min and da, combining both terms
    double s_mid = 0.5 * (da_min + da);
    EXPECT_NEAR(measure_force(s_mid), expected_force(s_mid),
                MjTol(1e-4, 1e-4) * fmax_expected);

    // Zero force beyond da = max(da_f, da_g)
    EXPECT_NEAR(measure_force(da + 5e-4), 0.0, MjTol(1e-9, 1e-6));

    mj_deleteData(d);
    mj_deleteModel(m);
  };

  check_case(/*da_f=*/0.002, /*da_g=*/0.008);
  check_case(/*da_f=*/0.008, /*da_g=*/0.002);
}

// Equal-priority flex-flex adhesion with unequal peak stress and detachment
// range must commit to the stronger surface (sigma, da) before testing
// s0 >= da, so force stays zero beyond the stronger surface's detachment range
// instead of jumping back up to the weaker surface's curve.
TEST_F(IpcTest, AdhesionFlexFlexEqualPriorityUnequalRangeC1) {
  auto check_case = [&](double adh_top, double da_top, double adh_bot,
                        double da_bot) {
    const double da_strong = (adh_top > adh_bot) ? da_top : da_bot;
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.0001" integrator="discrete" gravity="0 0 0">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <flexcomp name="bottom" type="grid" count="3 3 1"
          spacing="0.03 0.03 0.03" pos="0 0 0" mass="0.09" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0"/>
          <contact selfcollide="none" priority="0" adhesion=")"
       << adh_bot << R"(" gap=")" << da_bot << R"("/>
          <pin id="0 1 2 3 4 5 6 7 8"/>
        </flexcomp>
        <flexcomp name="top" type="grid" count="3 3 1"
          spacing="0.02 0.02 0.02" pos="0 0 0.002" mass="0.09" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both" damping="0"/>
          <contact selfcollide="none" priority="0" adhesion=")"
       << adh_top << R"(" gap=")" << da_top << R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    mjModel* m = Load(ss.str().c_str());
    ASSERT_THAT(m, NotNull());
    mjData* d = mj_makeData(m);

    // Establish bonding and find rest standoff z_eq of the top patch.
    for (int i = 0; i < m->nv; i += 3) d->qfrc_applied[i + 2] = -0.02;
    for (int s = 0; s < 5; s++) mj_step(m, d);
    double qpos_z_eq = d->qpos[2];

    std::vector<mjtNum> qfrc(m->nv);
    auto measure_force = [&](double s0) {
      mju_zero(d->qpos, m->nq);
      mju_zero(d->qvel, m->nv);
      mju_zero(d->qfrc_applied, m->nv);
      for (int i = 0; i < m->nq; i += 3) d->qpos[i + 2] = qpos_z_eq + s0;
      for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = 1.0;
      mj_step(m, d);
      mj_mulM(m, d, qfrc.data(), d->qacc);
      double f_pull = 0;
      for (int i = 0; i < m->nv; i += 3) f_pull -= qfrc[i + 2];
      return f_pull;
    };

    // Peak pull at 0.25 * da_strong must be strongly positive.
    double f_peak = measure_force(0.25 * da_strong);
    EXPECT_GT(f_peak, 0.2);

    // Near detachment (0.95 * da_strong) force decays smoothly toward zero, and
    // just past da_strong (still well inside the weaker surface's 8 mm range)
    // force must stay zero with no discontinuous jump back up.
    double f_near = measure_force(0.95 * da_strong);
    double f_just_past = measure_force(da_strong + 2e-4);
    double f_mid_weak = measure_force(0.004);
    EXPECT_LT(f_near, 0.2 * f_peak);
    EXPECT_NEAR(f_just_past, 0.0, MjTol(1e-9, 1e-6));
    EXPECT_NEAR(f_mid_weak, 0.0, MjTol(1e-9, 1e-6));

    mj_deleteData(d);
    mj_deleteModel(m);
  };

  check_case(/*adh_top=*/1000.0, /*da_top=*/0.002,
             /*adh_bot=*/500.0, /*da_bot=*/0.008);
  check_case(/*adh_top=*/500.0, /*da_top=*/0.008,
             /*adh_bot=*/1000.0, /*da_bot=*/0.002);
}

// Sum vertical IPC constraint force on all free vertices of a named flex.
double SumFlexConstraintFz(const mjModel* m, const mjData* d,
                           const char* name) {
  int fid = mj_name2id(m, mjOBJ_FLEX, name);
  EXPECT_GE(fid, 0) << name;
  if (fid < 0) return 0;
  double fz = 0;
  int va = m->flex_vertadr[fid], nv = m->flex_vertnum[fid];
  for (int lv = 0; lv < nv; lv++) {
    int bid = m->flex_vertbodyid[va + lv];
    if (m->body_dofnum[bid] == 3) {
      fz += d->qfrc_constraint[m->body_dofadr[bid] + 2];
    }
  }
  return fz;
}

// Offset vertical qpos of all free vertices of a named flex (world-aligned).
void SetFlexOffsetZ(const mjModel* m, mjData* d, const char* name, mjtNum dz) {
  int fid = mj_name2id(m, mjOBJ_FLEX, name);
  ASSERT_GE(fid, 0) << name;
  int va = m->flex_vertadr[fid], nv = m->flex_vertnum[fid];
  for (int lv = 0; lv < nv; lv++) {
    int bid = m->flex_vertbodyid[va + lv];
    if (m->body_jntnum[bid] == 3) {
      int qa = m->jnt_qposadr[m->body_jntadr[bid] + 2];
      d->qpos[qa] = dz;
    }
  }
}

// Three-layer sandwich (sticky A over sticky B over C): B blocks ghost A<->C
// adhesion while A<->B and B<->C bonds remain intact.
TEST_F(IpcTest, AdhesionOcclusionThreeLayerSandwich) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.0001" integrator="discrete" gravity="0 0 0"/>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <flexcomp name="C" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
        pos="0 0 0" mass="0.09" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none"/>
        <pin id="0 1 2 3 4 5 6 7 8"/>
      </flexcomp>
      <flexcomp name="B" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
        pos="0 0 0.001" mass="0.09" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.004"
          adhesionside="neg"/>
      </flexcomp>
      <flexcomp name="A" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        pos="0 0 0.002" mass="0.09" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.004"
          adhesionside="neg"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  mjData* d = mj_makeData(m.get());
  int fB = mj_name2id(m.get(), mjOBJ_FLEX, "B");
  int fC = mj_name2id(m.get(), mjOBJ_FLEX, "C");

  auto step_at = [&](mjtNum dz_a, mjtNum dz_b, bool enable_b, bool enable_c) {
    m->flex_contype[fB] = enable_b ? 1 : 0;
    m->flex_conaffinity[fB] = enable_b ? 1 : 0;
    m->flex_contype[fC] = enable_c ? 1 : 0;
    m->flex_conaffinity[fC] = enable_c ? 1 : 0;
    mj_resetData(m.get(), d);
    SetFlexOffsetZ(m.get(), d, "A", dz_a);
    SetFlexOffsetZ(m.get(), d, "B", dz_b);
    // Negative multiplier marks all vertices bonded without seeding repulsion.
    for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = -1;
    mj_step(m.get(), d);
    return std::pair<double, double>{SumFlexConstraintFz(m.get(), d, "A"),
                                     SumFlexConstraintFz(m.get(), d, "B")};
  };

  // At rest standoff (s_AB = s_BC = 0, s_AC = 1 mm = d_p), no A->C ghost pull.
  auto [fz_a_rest, fz_b_rest] = step_at(0, 0, true, true);
  EXPECT_NEAR(fz_a_rest, 0.0, MjTol(1e-9, 1e-3));
  EXPECT_NEAR(fz_b_rest, 0.0, MjTol(1e-9, 1e-3));

  // Control: removing B exposes the strong A->C bond at peak separation d_p.
  auto [fz_a_no_b, fz_b_no_b] = step_at(0, 0, false, true);
  EXPECT_LT(fz_a_no_b, -1.0);

  // Lifting A into softening (s_AB = 1.5 mm, s_AC = 2.5 mm < 4 mm) keeps A->B
  // equal to the two-layer (no-C) pull with no extra A->C contribution.
  auto [fz_a_lift, fz_b_lift] =
      step_at(static_cast<mjtNum>(0.0015), 0, true, true);
  auto [fz_a_lift_no_c, fz_b_lift_no_c] =
      step_at(static_cast<mjtNum>(0.0015), 0, true, false);
  EXPECT_LT(fz_a_lift, -1.0);
  EXPECT_GT(fz_b_lift, 1.0);
  EXPECT_NEAR(fz_a_lift, fz_a_lift_no_c, MjTol(1e-6, 1e-3));

  // Lifting A and B together (s_AB = 0, s_BC = 0.5 mm, s_AC = 1.5 mm) keeps
  // B->C strongly bonded while A sees no A->C ghost pull.
  auto [fz_a_both, fz_b_both] = step_at(
      static_cast<mjtNum>(0.0005), static_cast<mjtNum>(0.0005), true, true);
  EXPECT_LT(fz_b_both, -1.0);
  EXPECT_NEAR(fz_a_both, 0.0, MjTol(1e-2, 1e-2));

  mj_deleteData(d);
}

// A non-sticky intervening liner (priority=1, adhesion=0) lets sticky A lift
// freely above sticky C even when all vertices carry nonzero flexvert_lambda,
// for both dynamic and static (pinned) liners.
TEST_F(IpcTest, AdhesionOcclusionNonStickyLiner) {
  for (bool pin_liner : {false, true}) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.0005" integrator="discrete" gravity="0 0 0"/>
      <default>
        <flex>
          <contact ipc="true"/>
        </flex>
      </default>
      <worldbody>
        <flexcomp name="C" type="grid" count="3 3 1" spacing="0.015 0.015 0.015"
          pos="0 0 0" mass="0.09" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both"/>
          <contact selfcollide="none" adhesion="4000" gap="0.005"/>
          <pin id="0 1 2 3 4 5 6 7 8"/>
        </flexcomp>
        <flexcomp name="B" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
          pos="0 0 0.001" mass="0.09" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both"/>
          <contact selfcollide="none" priority="1" adhesion="0"/>
          )"
       << (pin_liner ? R"(<pin id="0 1 2 3 4 5 6 7 8"/>)" : "") << R"(
        </flexcomp>
        <flexcomp name="A" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
          pos="0 0 0.0022" mass="0.09" radius="0.001">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
            elastic2d="both"/>
          <contact selfcollide="none" adhesion="4000" gap="0.005"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    MjModelPtr m(Load(ss.str().c_str()));
    ASSERT_THAT(m.get(), NotNull());
    mjData* d = mj_makeData(m.get());
    int fA = mj_name2id(m.get(), mjOBJ_FLEX, "A");
    int fB = mj_name2id(m.get(), mjOBJ_FLEX, "B");
    int va = m->flex_vertadr[fA], nva = m->flex_vertnum[fA];
    const mjtNum az_lift = 1;  // 0.09 N total upward << A<->C ghost pull

    auto run = [&](bool enable_b, mjtNum pal_val) {
      m->flex_contype[fB] = enable_b ? 1 : 0;
      m->flex_conaffinity[fB] = enable_b ? 1 : 0;
      mj_resetData(m.get(), d);
      for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = pal_val;
      for (int lv = 0; lv < nva; lv++) {
        int bid = m->flex_vertbodyid[va + lv];
        d->qfrc_applied[m->body_dofadr[bid] + 2] = m->body_mass[bid] * az_lift;
      }
      mj_step(m.get(), d);
      double vz = 0;
      for (int lv = 0; lv < nva; lv++) {
        int da = m->body_dofadr[m->flex_vertbodyid[va + lv]];
        vz += d->qvel[da + 2];
      }
      return std::pair<double, double>{vz / nva,
                                       SumFlexConstraintFz(m.get(), d, "A")};
    };

    const double expected_vz = static_cast<double>(az_lift) * m->opt.timestep;
    for (mjtNum pal : {static_cast<mjtNum>(-1), static_cast<mjtNum>(1)}) {
      auto [vz, fz] = run(/*enable_b=*/true, pal);
      EXPECT_NEAR(fz, 0.0, MjTol(1e-12, 1e-6))
          << "pin_liner=" << pin_liner << " pal=" << pal;
      EXPECT_NEAR(vz, expected_vz, MjTol(1e-12, 1e-6))
          << "pin_liner=" << pin_liner << " pal=" << pal;
    }

    // Control: without the liner, A is pulled downward by C despite the lift.
    auto [vz_no_b, fz_no_b] = run(/*enable_b=*/false, static_cast<mjtNum>(-1));
    EXPECT_LT(fz_no_b, -1.0) << "pin_liner=" << pin_liner;
    EXPECT_LT(vz_no_b, 0.0) << "pin_liner=" << pin_liner;

    mj_deleteData(d);
  }
}

// A non-sticky flex liner occludes VERT_GEOM adhesion to a static geom below,
// including when the static geom itself carries geom_adhesion > 0.
TEST_F(IpcTest, AdhesionOcclusionVertGeomByFlexLiner) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.0001" integrator="discrete" gravity="0 0 0"/>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.1" adhesion="0.2"
        gap="0.005"/>
      <flexcomp name="liner" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
        pos="0 0 0.001" mass="0.09" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" priority="1" adhesion="0"/>
        <pin id="0 1 2 3 4 5 6 7 8"/>
      </flexcomp>
      <flexcomp name="tape" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
        pos="0 0 0.0022" mass="0.09" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.005"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  mjData* d = mj_makeData(m.get());
  int fL = mj_name2id(m.get(), mjOBJ_FLEX, "liner");

  for (mjtNum g_adh : {static_cast<mjtNum>(0), static_cast<mjtNum>(0.2)}) {
    m->geom_adhesion[0] = g_adh;
    for (bool enable_liner : {true, false}) {
      m->flex_contype[fL] = enable_liner ? 1 : 0;
      m->flex_conaffinity[fL] = enable_liner ? 1 : 0;
      mj_resetData(m.get(), d);
      for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = -1;
      mj_step(m.get(), d);
      double fz = SumFlexConstraintFz(m.get(), d, "tape");
      if (enable_liner) {
        EXPECT_NEAR(fz, 0.0, MjTol(1e-12, 1e-6)) << "g_adh=" << g_adh;
      } else {
        EXPECT_LT(fz, -1.0) << "g_adh=" << g_adh;
      }
    }
  }
  mj_deleteData(d);
}

// Rays passing directly through a shared interior diagonal of a rotated,
// off-origin two-triangle liner must not leak (even after seam deduplication).
TEST_F(IpcTest, AdhesionOcclusionSharedDiagonalNoLeak) {
  const double cx = 1.0, cy = 0.5;
  const double yaw = 0.6457718232379019;  // 37 deg
  const double ca = std::cos(yaw), sa = std::sin(yaw);
  auto fmt_pt = [&](double lx, double ly, double z) {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%.12g %.12g %.12g ",
                  cx + ca * lx - sa * ly, cy + sa * lx + ca * ly, z);
    return std::string(buf);
  };

  // Two-triangle quad split along the diagonal (-0.03,-0.03) -> (0.03,0.03).
  std::string liner_pts =
      fmt_pt(-0.03, -0.03, 0.001) + fmt_pt(0.03, -0.03, 0.001) +
      fmt_pt(0.03, 0.03, 0.001) + fmt_pt(-0.03, 0.03, 0.001);
  // 3x3 tape patch whose vertices (-0.01,-0.01), (0,0), (0.01,0.01) lie
  // directly on the liner's shared diagonal.
  std::string tape_pts;
  for (double lx : {-0.01, 0.0, 0.01}) {
    for (double ly : {-0.01, 0.0, 0.01}) {
      tape_pts += fmt_pt(lx, ly, 0.0022);
    }
  }
  std::ostringstream ss;
  ss << R"(
  <mujoco>
    <option timestep="0.0001" integrator="discrete" gravity="0 0 0"/>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.1"/>
      <flexcomp name="liner" type="direct" dim="2" mass="0.04" radius="0.001"
        point=")"
     << liner_pts << R"(" element="0 1 2 0 2 3">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" priority="1" adhesion="0"/>
        <pin id="0 1 2 3"/>
      </flexcomp>
      <flexcomp name="tape" type="direct" dim="2" mass="0.09" radius="0.001"
        point=")"
     << tape_pts << R"("
        element="0 3 4 0 4 1 1 4 5 1 5 2 3 6 7 3 7 4 4 7 8 4 8 5">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.005"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(ss.str().c_str()));
  ASSERT_THAT(m.get(), NotNull());
  mjData* d = mj_makeData(m.get());
  int fT = mj_name2id(m.get(), mjOBJ_FLEX, "tape");
  int va = m->flex_vertadr[fT], nv = m->flex_vertnum[fT];

  for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = -1;
  mj_step(m.get(), d);
  for (int lv = 0; lv < nv; lv++) {
    int da = m->body_dofadr[m->flex_vertbodyid[va + lv]];
    EXPECT_NEAR(d->qfrc_constraint[da + 2], 0.0, MjTol(1e-12, 1e-6))
        << "tape vertex " << lv;
  }

  // Control: disabling the liner pulls every vertex (including diagonal ones).
  int fL = mj_name2id(m.get(), mjOBJ_FLEX, "liner");
  m->flex_contype[fL] = 0;
  m->flex_conaffinity[fL] = 0;
  mj_resetData(m.get(), d);
  for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = -1;
  mj_step(m.get(), d);
  for (int lv : {0, 4, 8}) {
    int da = m->body_dofadr[m->flex_vertbodyid[va + lv]];
    EXPECT_LT(d->qfrc_constraint[da + 2], -0.05) << "diag vertex " << lv;
  }
  mj_deleteData(d);
}

// A partial-coverage liner suppresses adhesion only on covered vertices while
// the unoccluded side continues to bond to the substrate.
TEST_F(IpcTest, AdhesionOcclusionPartialCoverageLiner) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.0001" integrator="discrete" gravity="0 0 0"/>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.1"/>
      <flexcomp name="liner" type="grid" count="2 2 1" spacing="0.06 0.08 0.01"
        pos="-0.035 0 0.001" mass="0.04" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" priority="1" adhesion="0"/>
        <pin id="0 1 2 3"/>
      </flexcomp>
      <flexcomp name="tape" type="grid" count="5 3 1" spacing="0.02 0.02 0.02"
        pos="0 0 0.0022" mass="0.15" radius="0.001">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
          elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.005"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  mjData* d = mj_makeData(m.get());
  int fT = mj_name2id(m.get(), mjOBJ_FLEX, "tape");
  int va = m->flex_vertadr[fT], nv = m->flex_vertnum[fT];

  for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = -1;
  mj_step(m.get(), d);

  int n_covered = 0, n_open = 0;
  for (int lv = 0; lv < nv; lv++) {
    int bid = m->flex_vertbodyid[va + lv];
    int da = m->body_dofadr[bid];
    mjtNum x = d->flexvert_xpos[3 * (va + lv)];
    if (x < static_cast<mjtNum>(-0.01)) {
      EXPECT_NEAR(d->qfrc_constraint[da + 2], 0.0, MjTol(1e-12, 1e-6))
          << "covered x=" << x;
      n_covered++;
    } else {
      EXPECT_LT(d->qfrc_constraint[da + 2], -0.1) << "open x=" << x;
      n_open++;
    }
  }
  EXPECT_EQ(n_covered, 6);
  EXPECT_EQ(n_open, 9);
  mj_deleteData(d);
}

// Decoupled adhesive broadphase reach preserves occlusion when a non-sticky
// liner sits strictly beyond the normal repulsion band (but inside delta + da),
// keeps long-range (gap > 3 * IPC_GHAT) static-geom adhesion active, and
// matches 1-thread vs 4-worker threaded stepping bit-for-bit.
TEST_F(IpcTest, AdhesionDecoupledReachOcclusionLongRangeAndThreadedParity) {
  static constexpr char kOcclXml[] = R"(
  <mujoco>
    <option timestep="0.0005" integrator="discrete" gravity="0 0 0"/>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <flexcomp name="base" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
                mass="0.09" radius="0.0006">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                    elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.004"/>
        <pin id="0 1 2 3 4 5 6 7 8"/>
      </flexcomp>
      <flexcomp name="liner" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
                pos="0 0 0.002" mass="0.09" radius="0.0006">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                    elastic2d="both"/>
        <contact selfcollide="none" priority="1" adhesion="0"/>
        <pin id="0 1 2 3 4 5 6 7 8"/>
      </flexcomp>
      <flexcomp name="tape" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
                pos="0 0 0.004" mass="0.09" radius="0.0006">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                    elastic2d="both"/>
        <contact selfcollide="none" adhesion="4000" gap="0.004"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(kOcclXml));
  ASSERT_THAT(m.get(), NotNull());
  mjData* ds = mj_makeData(m.get());
  mjData* dt = mj_makeData(m.get());
  mju_threadpool(dt, 4);
  int fL = mj_name2id(m.get(), mjOBJ_FLEX, "liner");

  // Liner at 2 mm (> 1.8 mm normal band) still blocks tape-base pull at 4 mm.
  for (int v = 0; v < m->nflexvert; v++) {
    ds->flexvert_lambda[v] = dt->flexvert_lambda[v] = -1;
  }
  for (int s = 0; s < 3; s++) {
    mj_step(m.get(), ds);
    mj_step(m.get(), dt);
  }
  EXPECT_NEAR(SumFlexConstraintFz(m.get(), ds, "tape"), 0.0,
              MjTol(1e-12, 1e-6));
  EXPECT_EQ(std::memcmp(ds->qpos, dt->qpos, sizeof(mjtNum) * m->nq), 0);
  EXPECT_EQ(std::memcmp(ds->qvel, dt->qvel, sizeof(mjtNum) * m->nv), 0);
  EXPECT_EQ(std::memcmp(ds->qacc, dt->qacc, sizeof(mjtNum) * m->nv), 0);
  EXPECT_EQ(std::memcmp(ds->flexvert_lambda, dt->flexvert_lambda,
                        sizeof(mjtNum) * m->nflexvert),
            0);

  // Without the liner, tape is pulled toward base, still bit-exact threaded.
  m->flex_contype[fL] = m->flex_conaffinity[fL] = 0;
  mj_resetData(m.get(), ds);
  mj_resetData(m.get(), dt);
  for (int v = 0; v < m->nflexvert; v++) {
    ds->flexvert_lambda[v] = dt->flexvert_lambda[v] = -1;
  }
  mj_step(m.get(), ds);
  mj_step(m.get(), dt);
  EXPECT_LT(SumFlexConstraintFz(m.get(), ds, "tape"), -0.1);
  EXPECT_EQ(std::memcmp(ds->qpos, dt->qpos, sizeof(mjtNum) * m->nq), 0);
  EXPECT_EQ(std::memcmp(ds->flexvert_lambda, dt->flexvert_lambda,
                        sizeof(mjtNum) * m->nflexvert),
            0);
  mj_deleteData(dt);
  mj_deleteData(ds);

  // Long-range static-geom adhesion (gap = 20 mm > 3 * IPC_GHAT = 9 mm).
  static constexpr char kGeomXml[] = R"(
  <mujoco>
    <option timestep="0.0005" integrator="discrete" gravity="0 0 0"/>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <geom name="box" type="box" size="0.1 0.1 0.01" pos="0 0 -0.01"
            adhesion="1.0" gap="0.02"/>
      <flexcomp name="tape" type="grid" count="3 3 1" spacing="0.01 0.01 0.01"
                pos="0 0 0.012" mass="0.05" radius="0.0006">
        <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                    elastic2d="both"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr mg(Load(kGeomXml));
  ASSERT_THAT(mg.get(), NotNull());
  mjData* dg = mj_makeData(mg.get());
  for (int v = 0; v < mg->nflexvert; v++) dg->flexvert_lambda[v] = -1;
  mj_step(mg.get(), dg);
  EXPECT_LT(SumFlexConstraintFz(mg.get(), dg, "tape"), -0.1);
  mj_deleteData(dg);
}

// Verify ipc_adhUpdateReach preserves bonded VERT_TRI pairs in [da_f, delta +
// da_f) when a sticky zero-radius dim-2 flex pairs with a non-sticky or
// smaller-gap positive-radius dim-2 flex (where mjc_pairBand ignores the zero
// radius), and preserves 1D+2D VERT_TRI candidate admission up to
// ipc_pairStandoff1d + da_f in both sticky-2D and sticky-1D orientations.
TEST_F(IpcTest, AdhesionZeroRadiusAnd1DPairStandoffReach) {
  // 1. Sticky zero-radius dim-2 flex + positive-radius dim-2 flex
  // (r = 0.8 mm -> delta = 0.8 mm, da_f = 4 mm, bo + pb = 1.6 mm < da_f,
  // detachment at delta + da_f = 4.8 mm; probe at 4.4 mm and control 5.0 mm).
  auto check_zero_rad = [&](double base_adh, double base_gap,
                            bool sticky_on_bottom) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.0005" integrator="discrete" gravity="0 0 0"/>
      <default>
        <flex>
          <contact ipc="true"/>
        </flex>
      </default>
      <worldbody>
        <flexcomp name="base" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
                  mass="0.09" radius=")"
       << (sticky_on_bottom ? "0" : "0.0008") << R"(">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                      elastic2d="both"/>
          <contact selfcollide="none" adhesion=")"
       << (sticky_on_bottom ? 4000.0 : base_adh) << R"(" gap=")"
       << (sticky_on_bottom ? 0.004 : base_gap) << R"("/>
          <pin id="0 1 2 3 4 5 6 7 8"/>
        </flexcomp>
        <flexcomp name="top" type="grid" count="3 3 1" spacing="0.02 0.02 0.02"
                  mass="0.09" radius=")"
       << (sticky_on_bottom ? "0.0008" : "0") << R"(">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                      elastic2d="both"/>
          <contact selfcollide="none" adhesion=")"
       << (sticky_on_bottom ? base_adh : 4000.0) << R"(" gap=")"
       << (sticky_on_bottom ? base_gap : 0.004) << R"("/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    MjModelPtr m(Load(ss.str().c_str()));
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);

    auto fz_at = [&](mjtNum z) {
      mj_resetData(m.get(), d.get());
      SetFlexOffsetZ(m.get(), d.get(), "top", z);
      for (int v = 0; v < m->nflexvert; v++) d->flexvert_lambda[v] = -1;
      mj_step(m.get(), d.get());
      return SumFlexConstraintFz(m.get(), d.get(), "top");
    };
    EXPECT_LT(fz_at(static_cast<mjtNum>(0.0044)), -0.05)
        << "base_adh=" << base_adh << " sticky_on_bottom=" << sticky_on_bottom;
    EXPECT_NEAR(fz_at(static_cast<mjtNum>(0.0050)), 0.0, MjTol(1e-12, 1e-6))
        << "base_adh=" << base_adh << " sticky_on_bottom=" << sticky_on_bottom;
  };
  check_zero_rad(/*base_adh=*/0.0, /*base_gap=*/0.0,
                 /*sticky_on_bottom=*/false);
  check_zero_rad(/*base_adh=*/0.0, /*base_gap=*/0.0, /*sticky_on_bottom=*/true);
  check_zero_rad(/*base_adh=*/1000.0, /*base_gap=*/0.002,
                 /*sticky_on_bottom=*/false);

  // 2. 1D rod + dim-2 sheet: ipc_buildAdhParams zeroes force (varea == 0 for
  // 1D vertices), but ipc_candAdhRange admits bonded VERT_TRI candidates up to
  // ipc_pairStandoff1d + da_f. Check peak arena against the unbonded baseline
  // (ncand == 0) to confirm admission inside the window and absence beyond it.
  auto check_1d_2d = [&](bool sticky_1d, double r_sheet, mjtNum z_in,
                         mjtNum z_out) {
    std::ostringstream ss;
    ss << R"(
    <mujoco>
      <option timestep="0.0005" integrator="discrete" gravity="0 0 0"/>
      <default>
        <flex>
          <contact ipc="true"/>
        </flex>
      </default>
      <worldbody>
        <flexcomp name="sheet" type="grid" count="3 3 1"
                  spacing="0.02 0.02 0.02" mass="0.09" radius=")"
       << r_sheet << R"(">
          <elasticity young="5e5" poisson="0.2" thickness="1e-3"
                      elastic2d="both"/>
          <contact selfcollide="none" adhesion=")"
       << (sticky_1d ? 0.0 : 4000.0) << R"(" gap="0.004"/>
          <pin id="0 1 2 3 4 5 6 7 8"/>
        </flexcomp>
        <flexcomp name="rod" type="grid" dim="1" count="3 1 1"
                  spacing="0.01 1 1" mass="0.05" radius="0.004">
          <elasticity young="1e5"/>
          <contact selfcollide="none" adhesion=")"
       << (sticky_1d ? 4000.0 : 0.0) << R"(" gap="0.004"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    MjModelPtr m(Load(ss.str().c_str()));
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    auto peak_at = [&](mjtNum z, bool bonded) {
      mj_resetData(m.get(), d.get());
      SetFlexOffsetZ(m.get(), d.get(), "rod", z);
      for (int v = 0; v < m->nflexvert; v++) {
        d->flexvert_lambda[v] = bonded ? -1 : 0;
      }
      d->maxuse_arena = 0;
      mj_step(m.get(), d.get());
      return d->maxuse_arena;
    };
    const size_t base_peak = peak_at(z_in, /*bonded=*/false);
    EXPECT_GT(peak_at(z_in, /*bonded=*/true), base_peak)
        << "sticky_1d=" << sticky_1d;
    EXPECT_EQ(peak_at(z_out, /*bonded=*/true), base_peak)
        << "sticky_1d=" << sticky_1d;
  };
  // Sticky 2D (r=0.5 mm, st=0.5 mm, da=4 mm) + non-sticky 1D (r=4 mm):
  // delta=4.5 mm, delta+da=8.5 mm, old reach=max(5.0, 4.5)=5.0 mm.
  check_1d_2d(/*sticky_1d=*/false, /*r_sheet=*/0.0005,
              static_cast<mjtNum>(0.0070), static_cast<mjtNum>(0.0095));
  // Sticky 1D (r=4 mm, da=4 mm) + non-sticky 2D (r=1 mm, st=1 mm):
  // delta=5.0 mm, delta+da=9.0 mm, old reach=max(6.0, 8.0)=8.0 mm.
  check_1d_2d(/*sticky_1d=*/true, /*r_sheet=*/0.001,
              static_cast<mjtNum>(0.0085), static_cast<mjtNum>(0.0095));
}

// Long-idle flexvert_conage values are clamped in decay/aging and cannot
// trigger unbounded stiffness-decay loops or divide-by-zero R on new contacts.
TEST_F(IpcTest, HugeConageSaturatesAndStepsCleanly) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002" solver="Newton" gravity="0 0 0">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="1 1 0.1"/>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
        pos="0 0 0.0005" mass="0.05" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3" elastic2d="both"/>
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="idle" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
        pos="0 0 0.5" mass="0.05" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3" elastic2d="both"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  for (int v = 0; v < m->nflexvert; v++) {
    d->flexvert_conage[v] = (v % 2 == 0) ? 2000000 : -2000000;
  }
  for (int s = 0; s < 3; s++) mj_step(m, d);
  for (int i = 0; i < m->nv; i++) EXPECT_FALSE(mju_isBad(d->qvel[i]));
  for (int v = 0; v < m->nflexvert; v++) {
    EXPECT_LE(std::abs(d->flexvert_conage[v]), 1000) << "vert " << v;
  }
  EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);

  // Starting from zero, quiet aging across many steps also stays saturated.
  mj_resetData(m, d);
  for (int s = 0; s < 1200; s++) mj_step(m, d);
  for (int v = 0; v < m->nflexvert; v++) {
    EXPECT_LE(std::abs(d->flexvert_conage[v]), 1000) << "long vert " << v;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// A diverging IPC inner solve skips mj_commit and leaves the real bad qacc for
// post-IPC mj_checkAcc (without fabricating 2 * mjMAXVAL or advancing time when
// mjDSBL_AUTORESET is set, and auto-resetting otherwise).
TEST_F(IpcTest, BadInnerSolveAccPropagatesWithoutCommit) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" gravity="0 0 0">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="1 1 0.1"/>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
                pos="0 0 0.0005" mass="0.05" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3" elastic2d="both"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  mjModel* m = Load(xml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  MockWarningHandler warning_handler;
  warning_handler.ExpectWarnings("QACC");
  for (int entry = 0; entry < 3; entry++) {
    for (bool autoreset : {false, true}) {
      mj_resetData(m, d);
      if (autoreset) {
        m->opt.disableflags &= ~mjDSBL_AUTORESET;
      } else {
        m->opt.disableflags |= mjDSBL_AUTORESET;
      }
      const mjtNum t0 = static_cast<mjtNum>(0.25);
      d->time = t0;
      std::vector<mjtNum> qpos0(d->qpos, d->qpos + m->nq);
      std::vector<mjtNum> qvel0(d->qvel, d->qvel + m->nv);
      for (int v = 0; v < m->nflexvert; v++) {
        d->flexvert_lambda[v] = static_cast<mjtNum>(1e15);
      }
      if (entry == 0) {
        mj_step(m, d);
      } else if (entry == 1) {
        mj_step1(m, d);
        mj_step2(m, d);
      } else {
        mj_stepSkip(m, d, mjSTAGE_NONE, 0);
      }
      EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 1)
          << "entry=" << entry << " autoreset=" << autoreset;
      int idx = d->warning[mjWARN_BADQACC].lastinfo;
      ASSERT_GE(idx, 0);
      ASSERT_LT(idx, m->nv);
      for (int v = 0; v < m->nflexvert; v++) {
        EXPECT_EQ(d->flexvert_lambda[v], 0) << "vert " << v;
      }
      if (autoreset) {
        EXPECT_EQ(d->time, 0) << "entry=" << entry;
      } else {
        EXPECT_EQ(d->time, t0) << "entry=" << entry;
        EXPECT_TRUE(mju_isBad(d->qacc[idx])) << "entry=" << entry;
        EXPECT_NE(d->qacc[idx], 2 * mjMAXVAL) << "entry=" << entry;
        EXPECT_EQ(std::vector<mjtNum>(d->qpos, d->qpos + m->nq), qpos0);
        EXPECT_EQ(std::vector<mjtNum>(d->qvel, d->qvel + m->nv), qvel0);
      }
    }
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// When forward-stage qacc is already bad and mjDSBL_AUTORESET is set, the
// post-IPC check does not emit a second mjWARN_BADQACC on the same step.
TEST_F(IpcTest, BadForwardAccWarnsOnceWithAutoresetDisabled) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" gravity="0 0 0">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="1 1 0.1"/>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.03 0.03 0.03"
                pos="0 0 0.05" mass="0.05" radius="0.001">
        <elasticity young="1e5" poisson="0.2" thickness="1e-3" elastic2d="both"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  mjModel* m = Load(xml);
  ASSERT_THAT(m, NotNull());
  m->opt.disableflags |= mjDSBL_AUTORESET;
  mjData* d = mj_makeData(m);
  MockWarningHandler warning_handler;
  warning_handler.ExpectWarnings("QACC");
  for (int entry = 0; entry < 3; entry++) {
    mj_resetData(m, d);
    if (entry == 0) {
      d->qfrc_applied[0] = std::numeric_limits<mjtNum>::quiet_NaN();
      mj_step(m, d);
    } else if (entry == 1) {
      mj_step1(m, d);
      d->qfrc_applied[0] = std::numeric_limits<mjtNum>::quiet_NaN();
      mj_step2(m, d);
    } else {
      d->qfrc_applied[0] = std::numeric_limits<mjtNum>::quiet_NaN();
      mj_stepSkip(m, d, mjSTAGE_NONE, 0);
    }
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 1) << "entry=" << entry;
    EXPECT_TRUE(mju_isBad(d->qacc[0])) << "entry=" << entry;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// Register a stateless concave open-top hemispherical bowl plugin SDF:
// lower hemisphere (z <= 0) of radius R = 0.20, half-thickness h = 0.015.
static void RegisterConcaveBowlSdfPlugin() {
  static constexpr char kName[] = "mujoco.test.ipc_concave_bowl_sdf";
  if (mjp_getPlugin(kName, nullptr) != nullptr) {
    return;
  }
  static constexpr mjtNum kR = 0.20;
  static constexpr mjtNum kH = 0.015;

  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = kName;
  plugin.capabilityflags |= mjPLUGIN_SDF;
  plugin.nstate = +[](const mjModel*, int) { return 0; };
  plugin.init = +[](const mjModel*, mjData*, int) { return 0; };
  plugin.destroy = +[](mjData*, int) {};
  plugin.reset = +[](const mjModel*, mjtNum*, void*, int) {};
  plugin.compute = +[](const mjModel*, mjData*, int, int) {};
  plugin.sdf_distance = +[](const mjtNum p[3], const mjData*, int) {
    if (p[2] <= 0) {
      return mju_abs(mju_norm3(p) - kR) - kH;
    }
    mjtNum rxy = mju_sqrt(p[0] * p[0] + p[1] * p[1]);
    mjtNum dr = rxy - kR;
    return mju_sqrt(dr * dr + p[2] * p[2]) - kH;
  };
  plugin.sdf_gradient =
      +[](mjtNum g[3], const mjtNum p[3], const mjData*, int) {
        if (p[2] <= 0) {
          mjtNum r = mju_norm3(p);
          mjtNum s = r >= kR ? 1.0 : -1.0;
          if (r > mjMINVAL) {
            mju_scl3(g, p, s / r);
          } else {
            g[0] = 0;
            g[1] = 0;
            g[2] = 1;
          }
          return;
        }
        mjtNum rxy = mju_sqrt(p[0] * p[0] + p[1] * p[1]);
        mjtNum dr = rxy - kR;
        mjtNum d = mju_sqrt(dr * dr + p[2] * p[2]);
        if (d <= mjMINVAL) {
          g[0] = 0;
          g[1] = 0;
          g[2] = 1;
          return;
        }
        mjtNum cxy = rxy > mjMINVAL ? (dr / (d * rxy)) : 0;
        g[0] = p[0] * cxy;
        g[1] = p[1] * cxy;
        g[2] = p[2] / d;
      };
  plugin.sdf_staticdistance = +[](const mjtNum p[3], const mjtNum*) {
    if (p[2] <= 0) {
      return mju_abs(mju_norm3(p) - kR) - kH;
    }
    mjtNum rxy = mju_sqrt(p[0] * p[0] + p[1] * p[1]);
    mjtNum dr = rxy - kR;
    return mju_sqrt(dr * dr + p[2] * p[2]) - kH;
  };
  plugin.sdf_aabb = +[](mjtNum aabb[6], const mjtNum*) {
    aabb[0] = 0;
    aabb[1] = 0;
    aabb[2] = -0.5 * (kR + kH) + 0.5 * kH;
    aabb[3] = kR + kH;
    aabb[4] = kR + kH;
    aabb[5] = 0.5 * (kR + 2 * kH);
  };
  plugin.sdf_attribute = +[](mjtNum[], const char*[], const char*[]) {};
  mjp_registerPlugin(&plugin);
}

// A 2D cloth dropped into a concave plugin SDF bowl enters the interior cavity
// (well below the rim, where a convex hull would block it), generates zero
// native contacts, and stays strictly outside the SDF on every step.
TEST_F(IpcTest, ClothDropsIntoConcavePluginSdfBowl) {
  RegisterConcaveBowlSdfPlugin();
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton">
      <flag ipc="enable"/>
    </option>
    <extension>
      <plugin plugin="mujoco.test.ipc_concave_bowl_sdf">
        <instance name="bowl"/>
      </plugin>
    </extension>
    <asset>
      <mesh name="bowl_mesh"><plugin instance="bowl"/></mesh>
    </asset>
    <worldbody>
      <geom name="bowl" type="sdf" mesh="bowl_mesh" pos="0 0 0.25">
        <plugin instance="bowl"/>
      </geom>
      <flexcomp name="cloth" type="grid" dim="2" count="7 7 1"
                spacing=".022 .022 1" radius=".003" mass=".05" pos="0 0 0.27">
        <edge equality="true" solref=".004 1"/>
        <contact selfcollide="none" contype="1" conaffinity="1"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  int gi = mj_name2id(m, mjOBJ_GEOM, "bowl");
  ASSERT_GE(gi, 0);

  mjtNum min_sdf = 1e30;
  int native_con = 0;
  for (int s = 0; s < 250; s++) {
    mj_step(m, d);
    native_con += d->ncon;
    for (int v = 0; v < m->nflexvert; v++) {
      mjtNum n[3];
      mjtNum dist = GeomDist(m, d, gi, d->flexvert_xpos + 3 * v, n);
      min_sdf = mju_min(min_sdf, dist);
    }
  }
  mjtNum zmin = 1e30;
  for (int v = 0; v < m->nflexvert; v++) {
    zmin = mju_min(zmin, d->flexvert_xpos[3 * v + 2]);
  }
  EXPECT_EQ(native_con, 0);
  EXPECT_GT(min_sdf, 0.0) << "flex vertices must not penetrate SDF";
  // Bowl rim is at z = 0.25, inner floor is at z = 0.25 - 0.185 = 0.065.
  EXPECT_LT(zmin, 0.15) << "cloth should fall into the concave interior";
  EXPECT_GT(zmin, 0.05) << "cloth should rest on the bowl floor";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// A 3D deformable block dropped into a concave watertight mesh-SDF U-trough
// enters the trough interior below the rim with zero native contacts and zero
// penetration.
TEST_F(IpcTest, Dim3FlexDropsIntoConcaveMeshSdfTrough) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton">
      <flag ipc="enable"/>
    </option>
    <asset>
      <mesh name="trough"
            vertex="-0.20 -0.20 0.00   0.20 -0.20 0.00   0.20 -0.20 0.16   0.12 -0.20 0.16
                     0.12 -0.20 0.05  -0.12 -0.20 0.05  -0.12 -0.20 0.16  -0.20 -0.20 0.16
                    -0.20  0.20 0.00   0.20  0.20 0.00   0.20  0.20 0.16   0.12  0.20 0.16
                     0.12  0.20 0.05  -0.12  0.20 0.05  -0.12  0.20 0.16  -0.20  0.20 0.16"
            face="0 1 4  0 4 5  1 2 3  1 3 4  0 5 6  0 6 7
                  8 12 9  8 13 12  9 11 10  9 12 11  8 14 13  8 15 14
                  0 8 9  0 9 1   1 9 10  1 10 2   2 10 11  2 11 3
                  3 11 12  3 12 4   4 12 13  4 13 5   5 13 14  5 14 6
                  6 14 15  6 15 7   7 15 8  7 8 0"/>
    </asset>
    <worldbody>
      <geom name="trough" type="sdf" mesh="trough" pos="0 0 0"/>
      <flexcomp name="block" type="grid" dim="3" dof="trilinear" count="3 3 3"
                spacing=".03 .03 .03" radius=".003" mass=".08" pos="0 0 0.21">
        <elasticity young="1e4" poisson="0.2" damping="1e-3"/>
        <contact selfcollide="none" contype="1" conaffinity="1"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  int gi = mj_name2id(m, mjOBJ_GEOM, "trough");
  ASSERT_GE(gi, 0);

  mjtNum min_sdf = 1e30;
  int native_con = 0;
  for (int s = 0; s < 200; s++) {
    mj_step(m, d);
    native_con += d->ncon;
    for (int v = 0; v < m->nflexvert; v++) {
      mjtNum n[3];
      mjtNum dist = GeomDist(m, d, gi, d->flexvert_xpos + 3 * v, n);
      min_sdf = mju_min(min_sdf, dist);
    }
  }
  mjtNum zmin = 1e30;
  for (int v = 0; v < m->nflexvert; v++) {
    zmin = mju_min(zmin, d->flexvert_xpos[3 * v + 2]);
  }
  EXPECT_EQ(native_con, 0);
  EXPECT_GT(min_sdf, 0.0) << "flex vertices must not penetrate mesh SDF";
  // Trough rim is at z = 0.16, inner floor is at z = 0.05.
  EXPECT_LT(zmin, 0.10) << "block should enter the concave trough interior";
  EXPECT_GT(zmin, 0.04) << "block should rest on the trough floor";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Per-flex <contact ipc="true|false"/> parsing, XML round-trip, validation,
// ownership rules, and deprecated <flag ipc="enable"/> override.
TEST_F(PerFlexIpcTest, PerFlexIpcParsingAndOwnership) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1"/>
        <flexcomp name="cloth_on" type="grid" count="3 3 1"
          spacing="0.05 0.05 0.05" pos="0 0 0.1" mass="0.1">
          <contact ipc="true"/>
          <elasticity young="5e3" poisson="0.2" thickness="1e-3"
            elastic2d="both"/>
        </flexcomp>
        <flexcomp name="cloth_off" type="grid" count="3 3 1"
          spacing="0.05 0.05 0.05" pos="0.5 0 0.1" mass="0.1">
          <elasticity young="5e3" poisson="0.2" thickness="1e-3"
            elastic2d="both"/>
        </flexcomp>
        <flexcomp name="rope_on" type="grid" dim="1" count="4 1 1"
          spacing="0.05 0.05 0.05" pos="-0.5 0 0.1" mass="0.1">
          <contact ipc="true"/>
          <edge equality="true"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjSpec* spec = mj_parseXMLString(kXml, nullptr, nullptr, 0);
  ASSERT_THAT(spec, NotNull());
  mjModel* m = mj_compile(spec, nullptr);
  ASSERT_THAT(m, NotNull());

  int f_on = mj_name2id(m, mjOBJ_FLEX, "cloth_on");
  int f_off = mj_name2id(m, mjOBJ_FLEX, "cloth_off");
  int f_rope = mj_name2id(m, mjOBJ_FLEX, "rope_on");
  int g_floor = mj_name2id(m, mjOBJ_GEOM, "floor");

  EXPECT_EQ(m->flex_ipc[f_on], 1);
  EXPECT_EQ(m->flex_ipc[f_off], 0);
  EXPECT_EQ(m->flex_ipc[f_rope], 1);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_on, f_on), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_on, f_rope), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_on, g_floor), 1);

  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_off, f_off), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_on, f_off), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_off, f_rope), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_off, g_floor), 0);

  // Deprecated global flag overrides flex_ipc == 0 on all flexes.
  m->opt.enableflags |= mjENBL_IPC;
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_off, f_off), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexFlex(m, f_on, f_off), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_off, g_floor), 1);
  m->opt.enableflags &= ~mjENBL_IPC;

  // Per-flex ipc="true" enforces discrete + Newton/CG + no fwdinv/sleep.
  mjData* d = mj_makeData(m);
  auto forward_error = MjuErrorMessageFrom(mj_forward);
  m->opt.integrator = mjINT_EULER;
  EXPECT_THAT(forward_error(m, d),
              HasSubstr("IPC flex contact requires integrator='discrete'"));
  m->opt.integrator = mjINT_DISCRETE;
  m->opt.solver = mjSOL_PGS;
  EXPECT_THAT(forward_error(m, d),
              HasSubstr("IPC flex contact requires solver='Newton' or 'CG'"));
  m->opt.solver = mjSOL_NEWTON;
  mj_deleteData(d);

  // XML save / reload round-trip preserves flex_ipc on <deformable><flex>.
  char xml_out[32768];
  char err[512] = "";
  ASSERT_EQ(mj_saveXMLString(spec, xml_out, sizeof(xml_out), err, sizeof(err)),
            0)
      << err;
  mjModel* m2 = Load(xml_out);
  ASSERT_THAT(m2, NotNull());
  EXPECT_EQ(m2->flex_ipc[mj_name2id(m2, mjOBJ_FLEX, "cloth_on")], 1);
  EXPECT_EQ(m2->flex_ipc[mj_name2id(m2, mjOBJ_FLEX, "cloth_off")], 0);
  EXPECT_EQ(m2->flex_ipc[mj_name2id(m2, mjOBJ_FLEX, "rope_on")], 1);

  // Removed "auto" keyword is rejected by XML parser.
  static constexpr char kBadXml[] = R"(
    <mujoco>
      <worldbody>
        <flexcomp name="c" type="grid" count="2 2 1" spacing="0.1 0.1 0.1">
          <contact ipc="auto"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjSpec* bad = mj_parseXMLString(kBadXml, nullptr, err, sizeof(err));
  EXPECT_EQ(bad, nullptr);

  // Explicit ipc="true" on unsupported flex types is a compile error.
  for (const char* unsupported_xml : {
           // non-interpolated 3D flex
           R"(
             <mujoco>
               <option integrator="discrete"/>
               <worldbody>
                 <flexcomp name="f" type="grid" dim="3" count="2 2 2"
                   spacing="0.05 0.05 0.05" mass="0.1">
                   <contact ipc="true"/>
                   <elasticity young="1e4" poisson="0.2"/>
                 </flexcomp>
               </worldbody>
             </mujoco>
           )",
           // zero-radius 1D flex
           R"(
             <mujoco>
               <option integrator="discrete"/>
               <worldbody>
                 <flexcomp name="f" type="grid" dim="1" count="3 1 1"
                   spacing="0.05 0.05 0.05" radius="0" mass="0.1">
                   <contact ipc="true"/>
                   <edge equality="true"/>
                 </flexcomp>
               </worldbody>
             </mujoco>
           )",
           // box-section 1D flex
           R"(
             <mujoco>
               <option integrator="discrete"/>
               <worldbody>
                 <flexcomp name="f" type="grid" dim="1" count="3 1 1"
                   spacing="0.05 0.05 0.05" radius="0.005" mass="0.1">
                   <contact ipc="true"/>
                   <elasticity young="1e5" section="box"
                     sectionsize="0.005 0.005"/>
                 </flexcomp>
               </worldbody>
             </mujoco>
           )",
       }) {
    mjSpec* unsup =
        mj_parseXMLString(unsupported_xml, nullptr, err, sizeof(err));
    ASSERT_THAT(unsup, NotNull()) << err;
    EXPECT_EQ(mj_compile(unsup, nullptr), nullptr);
    EXPECT_THAT(mjs_getError(unsup),
                HasSubstr("ipc=\"true\" is only supported"));
    mj_deleteSpec(unsup);
  }

  mj_deleteModel(m2);
  mj_deleteModel(m);
  mj_deleteSpec(spec);
}

// Mixed model without <flag ipc="enable"/>: an IPC cloth (ipc="true") and a
// native constraint-solved cloth (default ipc="false") coexist on the same
// static floor, and stacking the native cloth onto the IPC cloth resolves their
// cross-contact via native efc rows without penetration.
TEST_F(PerFlexIpcTest, PerFlexIpcMixedClothAndNativeCloth) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1"/>
        <flexcomp name="cloth_ipc" type="grid" count="4 4 1"
          spacing="0.06 0.06 0.06" pos="-0.25 0 0.025" mass="0.1">
          <contact ipc="true"/>
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01"/>
        </flexcomp>
        <flexcomp name="cloth_efc" type="grid" count="4 4 1"
          spacing="0.06 0.06 0.06" pos="0.25 0 0.025" mass="0.1">
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);

  int f_ipc = mj_name2id(m, mjOBJ_FLEX, "cloth_ipc");
  int f_efc = mj_name2id(m, mjOBJ_FLEX, "cloth_efc");

  for (int s = 0; s < 80; s++) mj_step(m, d);

  // Native contacts must exist for cloth_efc and never involve cloth_ipc.
  EXPECT_GT(d->ncon, 0);
  int ncon_efc = 0, ncon_ipc = 0;
  for (int c = 0; c < d->ncon; c++) {
    const mjContact& con = d->contact[c];
    if (con.flex[0] == f_efc || con.flex[1] == f_efc) ncon_efc++;
    if (con.flex[0] == f_ipc || con.flex[1] == f_ipc) ncon_ipc++;
  }
  EXPECT_GT(ncon_efc, 0);
  EXPECT_EQ(ncon_ipc, 0);

  // IPC multipliers must be nonzero on cloth_ipc and zero on cloth_efc.
  mjtNum max_lam_ipc = 0, max_lam_efc = 0;
  for (int lv = 0; lv < m->flex_vertnum[f_ipc]; lv++) {
    max_lam_ipc = std::max(
        max_lam_ipc, std::abs(d->flexvert_lambda[m->flex_vertadr[f_ipc] + lv]));
  }
  for (int lv = 0; lv < m->flex_vertnum[f_efc]; lv++) {
    max_lam_efc = std::max(
        max_lam_efc, std::abs(d->flexvert_lambda[m->flex_vertadr[f_efc] + lv]));
  }
  EXPECT_GT(max_lam_ipc, 0.0);
  EXPECT_EQ(max_lam_efc, 0.0);

  // Both cloths must settle stably above the floor.
  for (int f : {f_ipc, f_efc}) {
    int va = m->flex_vertadr[f];
    for (int lv = 0; lv < m->flex_vertnum[f]; lv++) {
      EXPECT_GT(d->flexvert_xpos[3 * (va + lv) + 2], -0.002);
      EXPECT_LT(d->flexvert_xpos[3 * (va + lv) + 2], 0.05);
    }
  }
  mj_deleteData(d);
  mj_deleteModel(m);

  // Stacked cross-contact: cloth_efc dropped directly on top of cloth_ipc.
  static constexpr char kStackedXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1"/>
        <flexcomp name="cloth_ipc" type="grid" count="4 4 1"
          spacing="0.06 0.06 0.06" pos="0 0 0.015" mass="0.1">
          <contact ipc="true" selfcollide="none"/>
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01"/>
        </flexcomp>
        <flexcomp name="cloth_efc" type="grid" count="3 3 1"
          spacing="0.05 0.05 0.05" pos="0 0 0.045" mass="0.05">
          <contact ipc="false" selfcollide="none"/>
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  mjModel* ms = Load(kStackedXml);
  ASSERT_THAT(ms, NotNull());
  mjData* ds = mj_makeData(ms);
  int fs_ipc = mj_name2id(ms, mjOBJ_FLEX, "cloth_ipc");
  int fs_efc = mj_name2id(ms, mjOBJ_FLEX, "cloth_efc");

  int cross_contacts = 0;
  for (int s = 0; s < 100; s++) {
    mj_step(ms, ds);
    for (int c = 0; c < ds->ncon; c++) {
      const mjContact& con = ds->contact[c];
      if ((con.flex[0] == fs_ipc && con.flex[1] == fs_efc) ||
          (con.flex[0] == fs_efc && con.flex[1] == fs_ipc)) {
        cross_contacts++;
      }
    }
  }
  EXPECT_GT(cross_contacts, 0);

  // cloth_efc stays above cloth_ipc on average.
  mjtNum z_ipc = 0, z_efc = 0;
  for (int lv = 0; lv < ms->flex_vertnum[fs_ipc]; lv++) {
    z_ipc += ds->flexvert_xpos[3 * (ms->flex_vertadr[fs_ipc] + lv) + 2];
  }
  for (int lv = 0; lv < ms->flex_vertnum[fs_efc]; lv++) {
    z_efc += ds->flexvert_xpos[3 * (ms->flex_vertadr[fs_efc] + lv) + 2];
  }
  z_ipc /= ms->flex_vertnum[fs_ipc];
  z_efc /= ms->flex_vertnum[fs_efc];
  EXPECT_GT(z_efc, z_ipc + 0.003);

  mj_deleteData(ds);
  mj_deleteModel(ms);
}

// Deprecated <flag ipc="enable"/> emits a deprecation warning naming removal
// in a future release and overrides per-flex ipc="false" so trajectories match
// per-flex <contact ipc="true"/>.
TEST_F(PerFlexIpcTest, DeprecatedFlagOverridesIpcFalseAndWarns) {
  static constexpr char kFlagXml[] = R"(
    <mujoco>
      <option integrator="discrete">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1"/>
        <flexcomp name="cloth" type="grid" count="3 3 1"
          spacing="0.05 0.05 0.05" pos="0 0 0.025" mass="0.1">
          <contact ipc="false"/>
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  static constexpr char kPerFlexXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1"/>
        <flexcomp name="cloth" type="grid" count="3 3 1"
          spacing="0.05 0.05 0.05" pos="0 0 0.025" mass="0.1">
          <contact ipc="true"/>
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";

  mock_warning_handler.ExpectWarnings("will be removed in a future release");
  mjSpec* s_flag = mj_parseXMLString(kFlagXml, nullptr, nullptr, 0);
  ASSERT_THAT(s_flag, NotNull());
  mjModel* m_flag = mj_compile(s_flag, nullptr);
  ASSERT_THAT(m_flag, NotNull());
  std::string warnings;
  for (int i = 0; const char* w = mjs_getWarning(s_flag, i); i++) {
    warnings += w;
    warnings += '\n';
  }
  EXPECT_THAT(warnings, HasSubstr("flag 'ipc' is deprecated"));
  EXPECT_THAT(warnings, HasSubstr("will be removed in a future release"));

  mjModel* m_flex = Load(kPerFlexXml);
  ASSERT_THAT(m_flex, NotNull());

  mjData* d_flag = mj_makeData(m_flag);
  mjData* d_flex = mj_makeData(m_flex);
  for (int s = 0; s < 60; s++) {
    mj_step(m_flag, d_flag);
    mj_step(m_flex, d_flex);
  }
  EXPECT_EQ(d_flag->ncon, 0);
  EXPECT_GT(mju_norm(d_flag->flexvert_lambda, m_flag->nflexvert), 0.0);
  for (int i = 0; i < m_flag->nq; i++) {
    EXPECT_NEAR(d_flag->qpos[i], d_flex->qpos[i], MjTol(1e-9, 1e-5));
  }
  for (int i = 0; i < m_flag->nv; i++) {
    EXPECT_NEAR(d_flag->qvel[i], d_flex->qvel[i], MjTol(1e-9, 1e-5));
  }
  mj_deleteData(d_flex);
  mj_deleteData(d_flag);
  mj_deleteModel(m_flex);
  mj_deleteModel(m_flag);
  mj_deleteSpec(s_flag);
}

// Per-flex ipc="true" emits the 1D short-edge IPC warning without the global
// flag, while default ipc="false" does not.
TEST_F(PerFlexIpcTest, PerFlexIpc1dShortEdgeWarning) {
  auto compile_warnings = [](const char* ipc_attr) {
    std::string xml = std::string(R"(
      <mujoco>
        <option integrator="discrete"/>
        <worldbody>
          <flexcomp name="rope" type="direct" dim="1"
            point="0 0 0.1  0.01 0 0.1  0.02 0 0.1  0.03 0 0.1"
            element="0 1  1 2  2 3" radius="0.01" mass="0.1">
            <contact ipc=")") +
                      ipc_attr + R"("/>
            <edge equality="true"/>
          </flexcomp>
        </worldbody>
      </mujoco>
    )";
    std::string warnings;
    mjSpec* s = mj_parseXMLString(xml.c_str(), nullptr, nullptr, 0);
    EXPECT_THAT(s, NotNull());
    mjModel* m = s ? mj_compile(s, nullptr) : nullptr;
    EXPECT_THAT(m, NotNull());
    if (s) {
      for (int i = 0; const char* w = mjs_getWarning(s, i); i++) {
        warnings += w;
        warnings += '\n';
      }
    }
    if (m) mj_deleteModel(m);
    if (s) mj_deleteSpec(s);
    return warnings;
  };

  mock_warning_handler.ExpectWarnings("IPC mode: 1D flex");
  EXPECT_NE(compile_warnings("true").find("IPC mode: 1D flex"),
            std::string::npos);
  EXPECT_EQ(compile_warnings("false").find("IPC mode: 1D flex"),
            std::string::npos);
}

// <default><flex> (main, named, nested, and body childclass) applies to both
// <flexcomp> and <flex>, allows per-flex <contact ipc="false"/> opt-out, and
// round-trips cleanly through XML saving and reloading.
TEST_F(PerFlexIpcTest, DefaultFlexInheritanceAndRoundtrip) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <default>
        <flex radius="0.004" rgba="0.2 0.4 0.6 1">
          <contact ipc="true" margin="0.002" friction="0.7 0.005 0.0001"/>
          <elasticity young="5e3" poisson="0.2" thickness="1.5e-3"
            elastic2d="both" damping="0.01" yield="0.05"/>
        </flex>
        <default class="efc_flex">
          <flex radius="0.006">
            <contact ipc="false"/>
          </flex>
          <default class="efc_sticky">
            <flex>
              <contact friction="0.9 0.005 0.0001"/>
            </flex>
          </default>
        </default>
        <default class="vol_3d">
          <flex>
            <elasticity elastic2d="none"/>
          </flex>
        </default>
      </default>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1"/>
        <flexcomp name="fc_main" type="grid" count="2 2 1"
          spacing="0.05 0.05 0.05" pos="0 0 0.05" mass="0.1"/>
        <flexcomp name="fc_optout" type="grid" count="2 2 1"
          spacing="0.05 0.05 0.05" pos="0.2 0 0.05" mass="0.1">
          <contact ipc="false"/>
        </flexcomp>
        <flexcomp name="fc_3d" class="vol_3d" type="grid" dim="3"
          dof="trilinear" count="2 2 2" cellcount="1 1 1"
          spacing="0.05 0.05 0.05" pos="0.6 0 0.05" mass="0.1"/>
        <body name="holder" childclass="efc_sticky" pos="0.4 0 0.05">
          <flexcomp name="fc_childclass" type="grid" count="2 2 1"
            spacing="0.05 0.05 0.05" mass="0.1"/>
        </body>
        <body name="v0" pos="0 0.3 0.05">
          <joint type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
        </body>
        <body name="v1" pos="0.05 0.3 0.05">
          <joint type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
        </body>
        <body name="v2" pos="0 0.35 0.05">
          <joint type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
        </body>
        <body name="u0" pos="0.2 0.3 0.05">
          <joint type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
        </body>
        <body name="u1" pos="0.25 0.3 0.05">
          <joint type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
        </body>
        <body name="u2" pos="0.2 0.35 0.05">
          <joint type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
        </body>
      </worldbody>
      <deformable>
        <flex name="fl_main" dim="2" body="v0 v1 v2" element="0 1 2"/>
        <flex name="fl_class" class="efc_flex" dim="2" body="u0 u1 u2"
          element="0 1 2"/>
      </deformable>
    </mujoco>
  )";

  auto check_model = [](const mjModel* m) {
    ASSERT_THAT(m, NotNull());
    ASSERT_EQ(m->nflex, 6);
    int id_fc_main = mj_name2id(m, mjOBJ_FLEX, "fc_main");
    int id_fc_optout = mj_name2id(m, mjOBJ_FLEX, "fc_optout");
    int id_fc_3d = mj_name2id(m, mjOBJ_FLEX, "fc_3d");
    int id_fc_cc = mj_name2id(m, mjOBJ_FLEX, "fc_childclass");
    int id_fl_main = mj_name2id(m, mjOBJ_FLEX, "fl_main");
    int id_fl_class = mj_name2id(m, mjOBJ_FLEX, "fl_class");
    ASSERT_GE(id_fc_main, 0);
    ASSERT_GE(id_fc_optout, 0);
    ASSERT_GE(id_fc_3d, 0);
    ASSERT_GE(id_fc_cc, 0);
    ASSERT_GE(id_fl_main, 0);
    ASSERT_GE(id_fl_class, 0);

    EXPECT_EQ(m->flex_ipc[id_fc_main], 1);
    EXPECT_EQ(m->flex_ipc[id_fc_optout], 0);
    EXPECT_EQ(m->flex_ipc[id_fc_3d], 1);
    EXPECT_EQ(m->flex_ipc[id_fc_cc], 0);
    EXPECT_EQ(m->flex_ipc[id_fl_main], 1);
    EXPECT_EQ(m->flex_ipc[id_fl_class], 0);

    EXPECT_MJTNUM_EQ(m->flex_radius[id_fc_main], 0.004);
    EXPECT_MJTNUM_EQ(m->flex_radius[id_fc_cc], 0.006);
    EXPECT_MJTNUM_EQ(m->flex_radius[id_fl_main], 0.004);
    EXPECT_MJTNUM_EQ(m->flex_radius[id_fl_class], 0.006);

    EXPECT_MJTNUM_EQ(m->flex_margin[id_fc_main], 0.002);
    EXPECT_MJTNUM_EQ(m->flex_margin[id_fl_class], 0.002);
    EXPECT_MJTNUM_EQ(m->flex_friction[3 * id_fc_main], 0.7);
    EXPECT_MJTNUM_EQ(m->flex_friction[3 * id_fc_cc], 0.9);
    EXPECT_MJTNUM_EQ(m->flex_damping[id_fl_main], 0.01);
    EXPECT_FLOAT_EQ(m->flex_rgba[4 * id_fl_main + 0], 0.2f);
  };

  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(kXml, nullptr, nullptr, 0), mj_deleteSpec);
  ASSERT_THAT(spec.get(), NotNull());
  MjModelPtr m(mj_compile(spec.get(), nullptr));
  ASSERT_THAT(m.get(), NotNull()) << mjs_getError(spec.get());
  check_model(m.get());

  // Round-trip through XML writer and verify identical compiled model.
  char saved[16384];
  char err[512] = "";
  int len =
      mj_saveXMLString(spec.get(), saved, sizeof(saved), err, sizeof(err));
  ASSERT_EQ(len, 0) << err;
  EXPECT_THAT(saved, HasSubstr("<flex radius=\"0.004\""));
  EXPECT_THAT(saved, HasSubstr("ipc=\"true\""));
  EXPECT_THAT(saved, HasSubstr("class=\"efc_flex\""));

  MjModelPtr m2(Load(saved));
  ASSERT_THAT(m2.get(), NotNull());
  check_model(m2.get());
}

// A velocity spike on a quadratic 2D flex must not pull perpendicular static
// background geoms into the broad-phase candidate set, while still detecting a
// static obstacle directly along the sweep direction.
TEST_F(IpcTest, SweptBroadphaseCullsPerpendicularStaticGeoms) {
  std::ostringstream oss;
  oss << R"(
    <mujoco>
      <option integrator="discrete" gravity="0 0 0"/>
      <worldbody>
        <flexcomp name="tab" type="box" dim="2" dof="quadratic"
                  count="7 3 2" cellcount="3 1 1" spacing="0.01 0.01 0.004"
                  pos="0 0 0.05" radius="0.001" mass="0.02">
          <elasticity young="1e5" poisson="0.2" damping="0.005"/>
          <contact ipc="true" selfcollide="none" contype="1" conaffinity="7"/>
        </flexcomp>
  )";
  // 40 static boxes arranged off to the sides in X/Y at distance 0.25..0.60 m.
  for (int i = 0; i < 40; i++) {
    double angle = (2.0 * mjPI * i) / 40.0;
    double r = 0.25 + 0.01 * (i % 10);
    double x = r * std::cos(angle);
    double y = r * std::sin(angle);
    oss << "        <geom name=\"bg_" << i << "\" type=\"box\" "
        << "pos=\"" << x << " " << y << " 0.05\" size=\"0.02 0.02 0.02\" "
        << "contype=\"1\" conaffinity=\"1\"/>\n";
  }
  // One static obstacle directly above the flex along the +Z sweep path.
  oss << R"(
        <geom name="overhead" type="box" pos="0 0 0.50" size="0.05 0.05 0.02"
              contype="1" conaffinity="1"/>
      </worldbody>
    </mujoco>
  )";

  MjModelPtr m(Load(oss.str().c_str()));
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d(mj_makeData(m.get()));
  mj_forward(m.get(), d.get());

  // Build static geom feature tables matching mj_ipc.
  std::vector<mjtNum> gv, ge;
  std::vector<int> gvgeom, gegeom;
  int overhead_id = mj_name2id(m.get(), mjOBJ_GEOM, "overhead");
  ASSERT_GE(overhead_id, 0);
  for (int gi = 0; gi < m->ngeom; gi++) {
    mjtNum vbuf[3 * 8], ebuf[6 * 12];
    int nv = mjc_GeomVerts(m.get(), gi, d->geom_xpos + 3 * gi,
                           d->geom_xmat + 9 * gi, vbuf);
    int ne = mjc_GeomEdges(m.get(), gi, d->geom_xpos + 3 * gi,
                           d->geom_xmat + 9 * gi, ebuf);
    for (int i = 0; i < nv; i++) {
      gv.insert(gv.end(), vbuf + 3 * i, vbuf + 3 * i + 3);
      gvgeom.push_back(gi);
    }
    for (int i = 0; i < ne; i++) {
      ge.insert(ge.end(), ebuf + 6 * i, ebuf + 6 * i + 6);
      gegeom.push_back(gi);
    }
  }

  // Sweep the flex +1.0 m strictly along +Z (exceeding the 0.25..0.60 m lateral
  // distance to all 40 side boxes, and crossing the overhead box at z = 0.50).
  int nfv = m->nflexvert;
  std::vector<mjtNum> xold(d->flexvert_xpos, d->flexvert_xpos + 3 * nfv);
  std::vector<mjtNum> xtil = xold;
  for (int v = 0; v < nfv; v++) {
    xtil[3 * v + 2] += 1.0;
  }
  std::vector<mjtNum> radii(nfv, m->flex_radius[0]);
  std::vector<int> fidx(nfv), pt2flex(nfv, 0);
  for (int v = 0; v < nfv; v++) fidx[v] = v;
  int flist[1] = {0}, fxadr[1] = {0};

  mjcFlexPair* cand = nullptr;
  int nc = mjc_candidates(
      m.get(), d.get(), xold.data(), gv.data(), ge.data(), gvgeom.data(),
      gegeom.data(), static_cast<int>(gvgeom.size()),
      static_cast<int>(gegeom.size()), radii.data(), 0.009, 0.003, xold.data(),
      xtil.data(), 0.003, nfv, nfv, fidx.data(), nullptr, flist, fxadr, 1,
      pt2flex.data(), &cand);
  EXPECT_GT(nc, 0) << "overhead obstacle along sweep path must be detected";
  for (int c = 0; c < nc; c++) {
    EXPECT_EQ(cand[c].g, overhead_id)
        << "perpendicular background geom should be culled by swept AABB";
  }

  // Full step with a strong +Z velocity spike completes cleanly without OOM or
  // passing through the overhead box.
  for (int i = 2; i < m->nv; i += 3) d->qvel[i] = 250.0;  // 0.5 m/step in +Z
  mj_step(m.get(), d.get());
  EXPECT_EQ(d->pstack, 0);
  EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 0);
  EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
  mj_kinematics(m.get(), d.get());
  mj_flex(m.get(), d.get());
  for (int v = 0; v < nfv; v++) {
    EXPECT_LT(d->flexvert_xpos[3 * v + 2], 0.48)
        << "flex penetrated overhead box during fast sweep";
  }
}

// Even when many static geoms sit directly along the sweep path inside a tight
// arena, sizing the inner-solve row arrays by the working set keeps memory low
// and capping gracefully with mjWARN_CONTACTFULL avoids a fatal mj_stackAlloc
// overflow.
TEST_F(IpcTest, StackBudgetCapsGracefullyWithoutFatalError) {
  auto make_xml = [](const char* memory_str) {
    std::ostringstream oss;
    oss << "<mujoco>\n"
        << "  <size memory=\"" << memory_str << "\"/>\n"
        << R"(
      <option integrator="discrete" gravity="0 0 0"/>
      <worldbody>
        <flexcomp name="tab" type="box" dim="2" dof="quadratic"
                  count="7 5 2" cellcount="3 1 1" spacing="0.01 0.01 0.004"
                  pos="0 0 0.05" radius="0.001" mass="0.02">
          <elasticity young="1e5" poisson="0.2" damping="0.005"/>
          <contact ipc="true" selfcollide="none" contype="1" conaffinity="1"/>
        </flexcomp>
    )";
    // Stack 30 static boxes directly along the +Z sweep path.
    for (int i = 0; i < 30; i++) {
      double z = 0.08 + 0.025 * i;
      oss << "        <geom name=\"obs_" << i << "\" type=\"box\" "
          << "pos=\"0 0 " << z << "\" size=\"0.05 0.05 0.005\" "
          << "contype=\"1\" conaffinity=\"1\"/>\n";
    }
    oss << "      </worldbody>\n</mujoco>\n";
    return oss.str();
  };

  // With working-set-sized row arrays, a 16M arena handles the 30-box sweep
  // cleanly with zero contact-full warnings.
  {
    std::string xml = make_xml("16M");
    MjModelPtr m(Load(xml.c_str()));
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d(mj_makeData(m.get()));
    mj_forward(m.get(), d.get());
    for (int i = 2; i < m->nv; i += 3) d->qvel[i] = 400.0;  // 0.8 m/step in +Z
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->pstack, 0);
    EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 0);
  }

  // In an intentionally tight 512K arena, IPC caps gracefully via
  // mjWARN_CONTACTFULL instead of triggering a fatal mj_stackAlloc overflow.
  {
    std::string xml = make_xml("512K");
    MjModelPtr m(Load(xml.c_str()));
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d(mj_makeData(m.get()));
    mj_forward(m.get(), d.get());
    mock_warning_handler.ExpectWarnings("Too many contacts");
    EXPECT_CALL(mock_warning_handler,
                Warn(::testing::HasSubstr("IPC: CCD stalled")))
        .Times(::testing::AnyNumber())
        .WillRepeatedly(::testing::Return());
    EXPECT_CALL(mock_warning_handler,
                Warn(::testing::HasSubstr("Insufficient arena memory")))
        .Times(::testing::AnyNumber())
        .WillRepeatedly(::testing::Return());
    for (int i = 2; i < m->nv; i += 3) d->qvel[i] = 400.0;  // 0.8 m/step in +Z
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->pstack, 0);
    EXPECT_GT(d->warning[mjWARN_CONTACTFULL].number, 0);
  }
}

// An already-unstable free-flight predictor (huge qacc_smooth or wtil) aborts
// inside mj_ipc before broadphase, skipping mj_commit and leaving a bad qacc
// for post-IPC mj_checkAcc instead of sweeping huge displacements into OOM.
TEST_F(IpcTest, UnstablePredictorAbortsBeforeBroadphase) {
  std::ostringstream oss;
  oss << R"(
    <mujoco>
      <size memory="512K"/>
      <option timestep="0.01" gravity="0 0 0" integrator="discrete">
        <flag autoreset="disable"/>
      </option>
      <worldbody>
        <flexcomp name="tab" type="box" dim="2" dof="quadratic"
                  count="5 3 2" cellcount="2 1 1" spacing="0.02 0.02 0.005"
                  pos="0 0 0.05" radius="0.001" mass="0.02">
          <elasticity young="1e5" poisson="0.2" damping="0"/>
          <contact ipc="true" selfcollide="none" contype="1" conaffinity="1"/>
        </flexcomp>
  )";
  for (int i = 0; i < 30; i++) {
    double z = 0.08 + 0.025 * i;
    oss << "        <geom name=\"obs_" << i << "\" type=\"box\" "
        << "pos=\"0 0 " << z << "\" size=\"0.05 0.05 0.005\" "
        << "contype=\"1\" conaffinity=\"1\"/>\n";
  }
  oss << "      </worldbody>\n</mujoco>\n";

  std::string xml = oss.str();
  MjModelPtr m(Load(xml.c_str()));
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d(mj_makeData(m.get()));

  // Case 1: uniform +Z velocity and gravity keep both qvel and qacc_smooth
  // strictly below mjMAXVAL (passing pre-IPC checkVel and checkAcc) while
  // wtil = qvel + dt * qacc_smooth > mjMAXVAL triggers mj_ipc's early abort.
  {
    mj_resetData(m.get(), d.get());
    const mjtNum t0 = static_cast<mjtNum>(0.25);
    d->time = t0;
    m->opt.gravity[2] = static_cast<mjtNum>(7.0e9);
    for (int i = 2; i < m->nv; i += 3) {
      d->qvel[i] = static_cast<mjtNum>(9.95e9);
    }
    mj_forward(m.get(), d.get());
    ASSERT_FALSE(mju_isBad(d->qvel[2]));
    ASSERT_FALSE(mju_isBad(d->qacc_smooth[2]));
    ASSERT_TRUE(mju_isBad(d->qvel[2] + m->opt.timestep * d->qacc_smooth[2]));

    MockWarningHandler warning_handler;
    warning_handler.ExpectWarnings("Nan, Inf or huge value in QACC");
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->pstack, 0);
    EXPECT_EQ(d->time, t0);
    EXPECT_EQ(d->warning[mjWARN_BADQVEL].number, 0);
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 1);
    EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 0);
    EXPECT_TRUE(mju_isBad(d->qacc[d->warning[mjWARN_BADQACC].lastinfo]));
    m->opt.gravity[2] = 0;
  }

  // Case 2: qacc_smooth > mjMAXVAL with autoreset disabled reaches mj_ipc and
  // still aborts before broadphase without sweeping the 30 obstacles.
  {
    mj_resetData(m.get(), d.get());
    const mjtNum t0 = static_cast<mjtNum>(0.5);
    d->time = t0;
    d->qfrc_applied[2] = static_cast<mjtNum>(1e15);
    MockWarningHandler warning_handler;
    warning_handler.ExpectWarnings("Nan, Inf or huge value in QACC");
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->pstack, 0);
    EXPECT_EQ(d->time, t0);
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 1);
    EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 0);
  }
}

// Deferring the post-friction mj_effSolve (warmstart enabled) matches the eager
// solve (warmstart disabled) under both Newton and CG, including the lazy
// fallback when a resting contact lifts off with nefc == 0.
TEST_F(IpcTest, DeferredFrictionSmoothMatchesEager) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" iterations="1000"
            tolerance="1e-12" gravity="5 0 -9.81">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1" friction="0.6" condim="3"/>
      <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                spacing=".04 .04 1" radius=".004" mass=".09" pos="0 0 .001">
        <elasticity young="1e4" damping="0.01" thickness="0.005"/>
        <contact selfcollide="none" friction="0.6" condim="3"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    MjModelPtr m_def(Load(xml));
    MjModelPtr m_eag(Load(xml));
    ASSERT_THAT(m_def.get(), NotNull());
    m_def->opt.solver = solver;
    m_eag->opt.solver = solver;
    m_eag->opt.disableflags |= mjDSBL_WARMSTART;
    if (sizeof(mjtNum) == 4) {
      m_def->opt.tolerance = 1e-5;
      m_eag->opt.tolerance = 1e-5;
    }

    MjDataPtr d_def(mj_makeData(m_def.get()));
    MjDataPtr d_eag(mj_makeData(m_eag.get()));
    mj_forward(m_def.get(), d_def.get());
    mj_forward(m_eag.get(), d_eag.get());

    // Phase 1: sustained sliding friction with active contacts (nefc > 0).
    for (int step = 0; step < 30; step++) {
      mj_step(m_def.get(), d_def.get());
      mj_step(m_eag.get(), d_eag.get());
    }
    EXPECT_EQ(d_def->pstack, 0);
    EXPECT_EQ(d_def->warning[mjWARN_BADQACC].number, 0);
    EXPECT_EQ(d_def->warning[mjWARN_INERTIA].number, 0);
    mjtNum max_lam = 0;
    for (int i = 0; i < m_def->nflexvert; i++) {
      max_lam = std::max(max_lam, d_def->flexvert_lambda[i]);
    }
    ASSERT_GT(max_lam, 0);
    const mjtNum q_tol = MjTol(1e-8, 1e-3);
    const mjtNum v_tol = MjTol(1e-6, 1e-2);
    for (int i = 0; i < m_def->nq; i++) {
      EXPECT_NEAR(d_def->qpos[i], d_eag->qpos[i], q_tol);
    }
    for (int i = 0; i < m_def->nv; i++) {
      EXPECT_NEAR(d_def->qvel[i], d_eag->qvel[i], v_tol);
      EXPECT_NEAR(d_def->qacc_smooth[i], d_eag->qacc_smooth[i], v_tol);
      EXPECT_MJTNUM_EQ(d_def->efm_c[i], 0);
    }

    // Phase 2: sudden upward pull lifts the cloth off while seeded lambda > 0
    // still emits resting friction rows, exercising the lazy nefc == 0 solve.
    m_def->opt.gravity[2] = 1e4;
    m_eag->opt.gravity[2] = 1e4;
    mj_step(m_def.get(), d_def.get());
    mj_step(m_eag.get(), d_eag.get());
    EXPECT_EQ(d_def->nefc, 0);
    EXPECT_EQ(d_def->pstack, 0);
    EXPECT_EQ(d_def->warning[mjWARN_BADQACC].number, 0);
    EXPECT_EQ(d_def->warning[mjWARN_INERTIA].number, 0);
    mjtNum fx_total = 0;
    for (int i = 0; i < m_def->nq; i++) {
      EXPECT_NEAR(d_def->qpos[i], d_eag->qpos[i], q_tol);
    }
    for (int i = 0; i < m_def->nv; i++) {
      EXPECT_NEAR(d_def->qvel[i], d_eag->qvel[i], v_tol);
      EXPECT_NEAR(d_def->qacc_smooth[i], d_eag->qacc_smooth[i], v_tol);
      if (i % 3 == 0) fx_total += d_def->qfrc_constraint[i];
    }
    EXPECT_LT(fx_total, -0.01);  // lagged friction still opposed the slide
  }
}

// Pure-2D adhered cross-tape friction with warmstart disabled (so
// ipc_solveSmooth runs after ipc_friction appends efm_con) and no stub tendon:
// effCholCoversMetric returns 0 for d->nefmcon > 0 and emits no mjWARN_INERTIA.
TEST_F(IpcTest, Pure2DAdheredCrossTapeFrictionNoInertiaWarn) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" iterations="50" tolerance="1e-10"
            gravity="8 0 -9.81">
      <flag warmstart="disable"/>
    </option>
    <default>
      <flex>
        <contact ipc="true"/>
      </flex>
    </default>
    <worldbody>
      <flexcomp name="base" type="grid" count="3 3 1" spacing=".04 .04 1"
                radius=".002" mass=".09" pos="0 0 0.05">
        <elasticity young="5e4" poisson="0.2" damping="0.01" thickness="0.002"
                    elastic2d="both"/>
        <contact selfcollide="none"/>
        <pin id="0 2 6 8"/>
      </flexcomp>
      <flexcomp name="tape" type="grid" count="3 3 1" spacing=".04 .04 1"
                radius=".002" mass=".09" pos="0 0 0.0545">
        <elasticity young="5e4" poisson="0.2" damping="0.01" thickness="0.002"
                    elastic2d="both"/>
        <contact selfcollide="none" adhesion="8000" gap="0.004"
                 adhesionside="neg"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m(Load(xml));
  ASSERT_THAT(m.get(), NotNull());
  if (sizeof(mjtNum) == 4) {
    m->opt.tolerance = 1e-5;
  }
  MjDataPtr d(mj_makeData(m.get()));
  mj_forward(m.get(), d.get());
  ASSERT_EQ(3 * d->nefmdof, m->nv);
  for (int step = 0; step < 25; step++) {
    mj_step(m.get(), d.get());
  }
  EXPECT_EQ(d->pstack, 0);
  EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);
  EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
  mjtNum max_lam = 0;
  for (int i = 0; i < m->nflexvert; i++) {
    max_lam = std::max(max_lam, d->flexvert_lambda[i]);
  }
  EXPECT_GT(max_lam, 0);
}

// Deferring ipc_solveSmooth when softening adhesion rows are active (nsoft > 0)
// matches the eager warmstart-disabled solve across frictionless (condim=1) and
// frictional (condim=3) contacts under both Newton and CG, covering both
// constrained peel steps (nefc > 0) and unconstrained uniform softening
// lift-off (nefc == 0 lazy fallback).
TEST_F(IpcTest, DeferredSofteningAdhesionSmoothMatchesEager) {
  auto make_xml = [](int condim) {
    std::ostringstream oss;
    oss << R"(
    <mujoco>
      <option timestep="0.001" integrator="discrete" iterations="1000"
              tolerance="1e-12" gravity="3 0 -9.81"/>
      <worldbody>
        <geom type="plane" size="5 5 .1" friction="0.6" condim=")"
        << condim << R"("/>
        <flexcomp name="tape" type="grid" count="3 3 1" spacing=".02 .02 1"
                  radius=".001" mass=".09" pos="0 0 .001">
          <elasticity young="5e3" poisson="0.2" damping="0.01" thickness="0.003"
                      elastic2d="both"/>
          <contact ipc="true" selfcollide="none" friction="0.6" condim=")"
        << condim << R"(" adhesion="4000" gap="0.004" adhesionside="neg"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    return oss.str();
  };

  for (int condim : {1, 3}) {
    const std::string xml = make_xml(condim);
    for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
      for (bool partial_lift : {false, true}) {
        MjModelPtr m_def(Load(xml.c_str()));
        MjModelPtr m_eag(Load(xml.c_str()));
        ASSERT_THAT(m_def.get(), NotNull());
        m_def->opt.solver = solver;
        m_eag->opt.solver = solver;
        m_eag->opt.disableflags |= mjDSBL_WARMSTART;
        if (sizeof(mjtNum) == 4) {
          m_def->opt.tolerance = 1e-5;
          m_eag->opt.tolerance = 1e-5;
        }
        ASSERT_EQ(m_def->nq, m_def->nv);
        ASSERT_EQ(m_def->nflexvert, 9);

        MjDataPtr d_def(mj_makeData(m_def.get()));
        MjDataPtr d_eag(mj_makeData(m_eag.get()));
        mj_forward(m_def.get(), d_def.get());
        mj_forward(m_eag.get(), d_eag.get());

        // Seat and bond the tape at delta = 0.001 (IPC_DELTACAP) and build
        // lagged friction when condim == 3.
        for (int step = 0; step < 5; step++) {
          mj_step(m_def.get(), d_def.get());
          mj_step(m_eag.get(), d_eag.get());
        }
        for (int v = 0; v < 9; v++) {
          ASSERT_GT(d_def->flexvert_lambda[v], 0) << "v=" << v;
        }

        // Lift either all vertices (nefc == 0 softening-only lazy fallback) or
        // only the right column (nefc > 0 constrained peel with left column
        // still pressing the plane) into the softening band dp < s0 < da
        // (0.002 < z < 0.005 for delta = 0.001, da = 0.004, dp = 0.001).
        const int v_start = partial_lift ? 6 : 0;
        for (int v = v_start; v < 9; v++) {
          int dz = m_def->body_dofadr[m_def->flex_vertbodyid[v]] + 2;
          d_def->qpos[dz] += 0.002;
          d_eag->qpos[dz] += 0.002;
          d_def->qvel[dz] = 0;
          d_eag->qvel[dz] = 0;
        }
        m_def->opt.gravity[2] = partial_lift ? -25.0 : 0.0;
        m_eag->opt.gravity[2] = partial_lift ? -25.0 : 0.0;
        // Start both from the exact same shifted pre-step state.
        mju_copy(d_eag->qacc_warmstart, d_def->qacc_warmstart, m_def->nv);

        bool saw_soft_free = false;
        bool saw_soft_constrained = false;
        const mjtNum q_tol = MjTol(1e-7, 1e-6);
        const mjtNum v_tol = MjTol(1e-5, 5e-4);
        const mjtNum f_tol = MjTol(1e-3, 2e-2);
        const mjtNum c_tol = MjTol(1e-10, 5e-7);
        for (int step = 0; step < 10; step++) {
          mj_kinematics(m_def.get(), d_def.get());
          mj_flex(m_def.get(), d_def.get());
          bool all_in_soft = true;
          bool right_in_soft = true;
          for (int v = 0; v < 9; v++) {
            mjtNum z = d_def->flexvert_xpos[3 * v + 2];
            if (!(z > 0.0021 && z < 0.0049)) {
              all_in_soft = false;
              if (v >= 6) right_in_soft = false;
            }
          }
          mj_step(m_def.get(), d_def.get());
          mj_step(m_eag.get(), d_eag.get());
          EXPECT_EQ(d_def->pstack, 0);
          EXPECT_EQ(d_def->warning[mjWARN_INERTIA].number, 0);
          EXPECT_EQ(d_def->warning[mjWARN_BADQACC].number, 0);

          mjtNum fz_left = 0;
          mjtNum fz_right = 0;
          mjtNum fz_total = 0;
          for (int v = 0; v < 9; v++) {
            int dz = m_def->body_dofadr[m_def->flex_vertbodyid[v]] + 2;
            mjtNum fz = d_def->qfrc_constraint[dz];
            fz_total += fz;
            if (v < 3) fz_left += fz;
            if (v >= 6) fz_right += fz;
          }
          if (!partial_lift && all_in_soft && d_def->nefc == 0 &&
              fz_total < -0.05) {
            saw_soft_free = true;
          }
          if (partial_lift && right_in_soft && fz_left > 0.01 &&
              fz_right < -0.01) {
            saw_soft_constrained = true;
          }

          for (int i = 0; i < m_def->nq; i++) {
            EXPECT_NEAR(d_def->qpos[i], d_eag->qpos[i], q_tol);
          }
          for (int i = 0; i < m_def->nv; i++) {
            EXPECT_NEAR(d_def->qvel[i], d_eag->qvel[i], v_tol);
            EXPECT_NEAR(d_def->qacc_smooth[i], d_eag->qacc_smooth[i], v_tol);
            EXPECT_NEAR(d_def->qfrc_constraint[i], d_eag->qfrc_constraint[i],
                        f_tol);
            EXPECT_NEAR(d_def->efm_c[i], d_eag->efm_c[i], c_tol);
          }
        }
        if (partial_lift) {
          EXPECT_TRUE(saw_soft_constrained)
              << "condim=" << condim << " solver=" << solver;
        } else {
          EXPECT_TRUE(saw_soft_free)
              << "condim=" << condim << " solver=" << solver;
        }
      }
    }
  }
}

// Non-rigid 1D bending rods stay on the eager post-friction mj_effSolve path
// under CG (matching mj_effSkipQaccSmooth), so warmstart() runs and rejects a
// poor qacc_warmstart in favor of the solved post-friction qacc_smooth.
TEST_F(IpcTest, DeferredFrictionSmoothKeepsEagerFor1DBendingRodCG) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG" iterations="500"
            tolerance="1e-10" gravity="5 0 -9.81">
      <flag ipc="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1" friction="0.6" condim="3"/>
      <flexcomp name="rod" type="grid" dim="1" count="8 1 1" spacing=".04 1 1"
                radius=".004" mass=".1" pos="0 0 .0045">
        <elasticity young="1e5"/>
        <contact selfcollide="none" friction="0.6" condim="3"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m_ws(Load(xml));
  MjModelPtr m_nows(Load(xml));
  ASSERT_THAT(m_ws.get(), NotNull());
  ASSERT_GE(m_ws->flex_bendingadr[0], 0);
  EXPECT_FALSE(m_ws->flex_rigid[0]);
  m_nows->opt.disableflags |= mjDSBL_WARMSTART;
  if (sizeof(mjtNum) == 4) {
    m_ws->opt.tolerance = 1e-5;
    m_nows->opt.tolerance = 1e-5;
  }

  MjDataPtr d_nows(mj_makeData(m_nows.get()));
  for (int step = 0; step < 20; step++) {
    mj_step(m_nows.get(), d_nows.get());
  }
  mjtNum max_lam = 0;
  for (int i = 0; i < m_nows->nflexvert; i++) {
    max_lam = std::max(max_lam, d_nows->flexvert_lambda[i]);
  }
  ASSERT_GT(max_lam, 0);

  MjDataPtr d_ws(mj_makeData(m_ws.get()));
  mj_copyData(d_ws.get(), m_ws.get(), d_nows.get());
  for (int i = 0; i < m_ws->nv; i++) {
    d_ws->qacc_warmstart[i] = 1e4;
  }
  mj_step(m_ws.get(), d_ws.get());
  mj_step(m_nows.get(), d_nows.get());
  EXPECT_EQ(d_ws->solver_niter[0], d_nows->solver_niter[0]);
  for (int i = 0; i < m_ws->nq; i++) {
    EXPECT_MJTNUM_EQ(d_ws->qpos[i], d_nows->qpos[i]);
  }
  for (int i = 0; i < m_ws->nv; i++) {
    EXPECT_MJTNUM_EQ(d_ws->qvel[i], d_nows->qvel[i]);
    EXPECT_MJTNUM_EQ(d_ws->qacc_warmstart[i], 1e4);
  }
}

void ExpectPoseMatches(const mjModel* m, const mjData* a, const mjData* b) {
  for (int i = 0; i < 3 * m->nbody; i++) {
    EXPECT_MJTNUM_EQ(a->xpos[i], b->xpos[i]) << "xpos[" << i << "]";
    EXPECT_MJTNUM_EQ(a->subtree_com[i], b->subtree_com[i])
        << "subtree_com[" << i << "]";
  }
  for (int i = 0; i < 9 * m->nbody; i++) {
    EXPECT_MJTNUM_EQ(a->xmat[i], b->xmat[i]) << "xmat[" << i << "]";
  }
  for (int i = 0; i < 3 * m->ngeom; i++) {
    EXPECT_MJTNUM_EQ(a->geom_xpos[i], b->geom_xpos[i])
        << "geom_xpos[" << i << "]";
  }
  for (int i = 0; i < 3 * m->nflexvert; i++) {
    EXPECT_MJTNUM_EQ(a->flexvert_xpos[i], b->flexvert_xpos[i])
        << "flexvert_xpos[" << i << "]";
  }
}

void Solve3x3Cols(const mjtNum c0[3], const mjtNum c1[3], const mjtNum c2[3],
                  const mjtNum rhs[3], mjtNum out[3]) {
  mjtNum r0[3], r1[3], r2[3];
  mju_cross(r0, c1, c2);
  mju_cross(r1, c2, c0);
  mju_cross(r2, c0, c1);
  const mjtNum det = mju_dot3(c0, r0);
  ASSERT_GT(mju_abs(det), static_cast<mjtNum>(0.2));
  out[0] = mju_dot3(r0, rhs) / det;
  out[1] = mju_dot3(r1, rhs) / det;
  out[2] = mju_dot3(r2, rhs) / det;
}

// Pinned direct flex vertices on a nested rotated 3-slide chain (with
// non-orthogonal axes and a second free flex): linear slide-chain Jacobian
// updates match plain discrete motion during free flight, prevent penetration
// under fast impact forcing multi-outer-iter CCD cuts, match mj_kinematics at
// q_{n+1}, and leave d->xpos/xmat/geom_xpos/subtree_com at q_n after mj_step.
TEST_F(IpcTest, RotatedMultiSlideChainLinearPointsAndPoseAtQn) {
  auto make_xml = [](const char* ipc_attr) {
    std::ostringstream oss;
    oss << R"(
    <mujoco>
      <option integrator="discrete" iterations="400" tolerance="1e-12"/>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1" friction="0.6"/>
        <body name="mount" pos="0.1 -0.2 0.5" euler="25 -35 40">
          <body name="stage1" pos="0.03 -0.02 0.01" euler="15 -10 20">
            <inertial pos="0 0 0" mass="0.05" diaginertia="1e-4 1e-4 1e-4"/>
            <joint name="s1" type="slide" axis="1 0.3 0" damping="0.1"/>
            <joint name="s2" type="slide" axis="0 1 -0.25" damping="0.1"/>
            <body name="carrier" pos="-0.01 0.02 -0.015" euler="-20 12 -30">
              <inertial pos="0 0 0" mass="0.2" diaginertia="2e-4 2e-4 2e-4"/>
              <joint name="s3" type="slide" axis="-0.2 0.15 1" damping="0.1"/>
              <geom name="carrier_geom" type="sphere" size="0.005"
                    pos="0 0 0.02" contype="0" conaffinity="0"/>
              <flexcomp name="paddle" type="grid" dim="2" count="2 2 1"
                        spacing="0.04 0.04 1" radius="0.003" mass="0.05"
                        pos="0.02 -0.01 0">
                <contact )"
        << ipc_attr << R"( selfcollide="none" friction="0.6"/>
                <pin id="0 1 2 3"/>
              </flexcomp>
            </body>
          </body>
        </body>
        <flexcomp name="free_patch" type="grid" dim="2" count="2 2 1"
                  spacing="0.04 0.04 1" radius="0.003" mass="0.04"
                  pos="2 0 1.0">
          <edge equality="true"/>
          <contact )"
        << ipc_attr << R"( selfcollide="none"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    return oss.str();
  };

  const std::string xml_ipc = make_xml("ipc=\"true\"");
  const std::string xml_plain = make_xml("");
  MjModelPtr m(Load(xml_ipc.c_str()));
  MjModelPtr mp(Load(xml_plain.c_str()));
  ASSERT_THAT(m.get(), NotNull());
  ASSERT_THAT(mp.get(), NotNull());
  ASSERT_EQ(m->nq, mp->nq);
  ASSERT_EQ(m->nv, mp->nv);
  if (sizeof(mjtNum) == 4) {
    m->opt.tolerance = static_cast<mjtNum>(1e-5);
    mp->opt.tolerance = static_cast<mjtNum>(1e-5);
  }
  const int b_mount = mj_name2id(m.get(), mjOBJ_BODY, "mount");
  const int b_car = mj_name2id(m.get(), mjOBJ_BODY, "carrier");
  const int f_pad = mj_name2id(m.get(), mjOBJ_FLEX, "paddle");
  const int jid[3] = {
      mj_name2id(m.get(), mjOBJ_JOINT, "s1"),
      mj_name2id(m.get(), mjOBJ_JOINT, "s2"),
      mj_name2id(m.get(), mjOBJ_JOINT, "s3"),
  };
  ASSERT_GE(b_mount, 0);
  ASSERT_GE(b_car, 0);
  ASSERT_GE(f_pad, 0);
  int qadr[3], vadr[3];
  for (int j = 0; j < 3; j++) {
    ASSERT_GE(jid[j], 0);
    qadr[j] = m->jnt_qposadr[jid[j]];
    vadr[j] = m->jnt_dofadr[jid[j]];
  }
  const int nv_pad = m->flex_vertnum[f_pad];
  const int v0_pad = m->flex_vertadr[f_pad];
  ASSERT_EQ(nv_pad, 4);

  MjDataPtr d(mj_makeData(m.get()));
  MjDataPtr d_ref(mj_makeData(m.get()));
  MjDataPtr d_next(mj_makeData(m.get()));
  MjDataPtr dp(mj_makeData(mp.get()));

  auto check_pinned_and_pose =
      [&](const std::vector<std::array<mjtNum, 3>>& local_off,
          const std::vector<std::array<mjtNum, 3>>& x0, const mjtNum q0[3],
          const mjtNum axis_w[3][3], mjtNum* out_zmin) {
        ExpectPoseMatches(m.get(), d.get(), d_ref.get());
        mju_copy(d_next->qpos, d->qpos, m->nq);
        mj_kinematics(m.get(), d_next.get());
        mj_flex(m.get(), d_next.get());
        const mjtNum pos_tol = MjTol(1e-12, 1e-5);
        mjtNum zmin = static_cast<mjtNum>(1e30);
        for (int k = 0; k < nv_pad; k++) {
          const mjtNum* xv = d_next->flexvert_xpos + 3 * (v0_pad + k);
          mjtNum x_par[3];
          mju_mulMatVec3(x_par, d_next->xmat + 9 * b_car, local_off[k].data());
          mju_addTo3(x_par, d_next->xpos + 3 * b_car);
          mjtNum x_lin[3] = {x0[k][0], x0[k][1], x0[k][2]};
          for (int j = 0; j < 3; j++) {
            mju_addToScl3(x_lin, axis_w[j], d->qpos[qadr[j]] - q0[j]);
          }
          for (int c = 0; c < 3; c++) {
            EXPECT_NEAR(xv[c], x_par[c], pos_tol) << "v=" << k << " c=" << c;
            EXPECT_NEAR(xv[c], x_lin[c], pos_tol) << "v=" << k << " c=" << c;
          }
          zmin = std::min(zmin, xv[2]);
        }
        if (out_zmin) *out_zmin = zmin;
      };

  auto capture_basis = [&](std::vector<std::array<mjtNum, 3>>& local_off,
                           std::vector<std::array<mjtNum, 3>>& x0, mjtNum q0[3],
                           mjtNum axis_w[3][3]) {
    mj_kinematics(m.get(), d.get());
    mj_flex(m.get(), d.get());
    for (int j = 0; j < 3; j++) {
      q0[j] = d->qpos[qadr[j]];
      mju_copy3(axis_w[j], d->xaxis + 3 * jid[j]);
    }
    local_off.resize(nv_pad);
    x0.resize(nv_pad);
    for (int k = 0; k < nv_pad; k++) {
      const mjtNum* xv = d->flexvert_xpos + 3 * (v0_pad + k);
      mju_copy3(x0[k].data(), xv);
      mjtNum rel[3];
      mju_sub3(rel, xv, d->xpos + 3 * b_car);
      mju_mulMatTVec3(local_off[k].data(), d->xmat + 9 * b_car, rel);
    }
  };

  // Phase 1: non-contact motion (ncand == 0) with both pinned slide-chain DOFs
  // and free flex DOFs moving.
  std::vector<std::array<mjtNum, 3>> local_off, x0;
  mjtNum q0[3], axis_w[3][3];
  capture_basis(local_off, x0, q0, axis_w);
  const mjtNum v_init[3] = {static_cast<mjtNum>(1.2), static_cast<mjtNum>(-0.8),
                            static_cast<mjtNum>(0.5)};
  for (int j = 0; j < 3; j++) {
    d->qvel[vadr[j]] = v_init[j];
    dp->qvel[mp->jnt_dofadr[mj_name2id(
        mp.get(), mjOBJ_JOINT, mj_id2name(m.get(), mjOBJ_JOINT, jid[j]))]] =
        v_init[j];
  }
  for (int step = 0; step < 5; step++) {
    mj_copyData(d_ref.get(), m.get(), d.get());
    mj_forward(m.get(), d_ref.get());
    mj_step(m.get(), d.get());
    mj_step(mp.get(), dp.get());
    ASSERT_EQ(d->pstack, 0);
    ASSERT_EQ(d->warning[mjWARN_BADQACC].number, 0);
    mjtNum zmin = 0;
    check_pinned_and_pose(local_off, x0, q0, axis_w, &zmin);
    EXPECT_GT(zmin, static_cast<mjtNum>(0.2));
  }
  for (int i = 0; i < m->nq; i++) {
    EXPECT_NEAR(d->qpos[i], dp->qpos[i], MjTol(1e-10, 1e-4)) << "q=" << i;
  }
  for (int i = 0; i < m->nv; i++) {
    EXPECT_NEAR(d->qvel[i], dp->qvel[i], MjTol(1e-9, 1e-3)) << "v=" << i;
  }

  // Phase 2: lower mount so lowest pinned corner starts 8 mm above the floor
  // and dive at -8 m/s (-16 mm free flight per step) to force multi-outer-iter
  // CCD cuts and tight IPC contact, including an eager-friction step.
  mj_resetData(m.get(), d.get());
  mj_kinematics(m.get(), d.get());
  mj_flex(m.get(), d.get());
  mjtNum zmin0 = static_cast<mjtNum>(1e30);
  for (int k = 0; k < nv_pad; k++) {
    zmin0 = std::min(zmin0, d->flexvert_xpos[3 * (v0_pad + k) + 2]);
  }
  m->body_pos[3 * b_mount + 2] -= (zmin0 - static_cast<mjtNum>(0.008));
  mj_setConst(m.get(), d.get());
  mj_resetData(m.get(), d.get());
  capture_basis(local_off, x0, q0, axis_w);
  mjtNum zcheck = static_cast<mjtNum>(1e30);
  for (int k = 0; k < nv_pad; k++) zcheck = std::min(zcheck, x0[k][2]);
  ASSERT_NEAR(zcheck, static_cast<mjtNum>(0.008), MjTol(1e-12, 1e-6));

  const mjtNum v_world[3] = {static_cast<mjtNum>(0.4),
                             static_cast<mjtNum>(-0.3),
                             static_cast<mjtNum>(-8.0)};
  mjtNum qv[3];
  Solve3x3Cols(axis_w[0], axis_w[1], axis_w[2], v_world, qv);
  for (int j = 0; j < 3; j++) d->qvel[vadr[j]] = qv[j];

  mjtNum max_lam = 0;
  for (int step = 0; step < 15; step++) {
    if (step == 3) {
      // Force eager ipc_solveSmooth with lagged friction and npa > 0.
      m->opt.disableflags |= mjDSBL_WARMSTART;
    } else if (step == 4) {
      m->opt.disableflags &= ~mjDSBL_WARMSTART;
    }
    mj_copyData(d_ref.get(), m.get(), d.get());
    mj_forward(m.get(), d_ref.get());
    mj_step(m.get(), d.get());
    ASSERT_EQ(d->pstack, 0) << "step=" << step;
    ASSERT_EQ(d->warning[mjWARN_BADQACC].number, 0) << "step=" << step;
    mjtNum zmin = 0;
    check_pinned_and_pose(local_off, x0, q0, axis_w, &zmin);
    EXPECT_GT(zmin, 0) << "step=" << step;
    if (step == 0) {
      // Free flight would reach -8 mm; CCD must hold it above the floor.
      EXPECT_LT(zmin, static_cast<mjtNum>(0.008));
    }
    for (int k = 0; k < nv_pad; k++) {
      max_lam = std::max(max_lam, d->flexvert_lambda[v0_pad + k]);
    }
  }
  EXPECT_GT(max_lam, 0);
}

// Both init_bad (predictor overflow) and inner-solve bad_dof aborts preserve
// pre-step qpos/qvel and kinematic poses at q_n without exit FK restores.
TEST_F(IpcTest, BadAbortPreservesPreStepPose) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" iterations="200" tolerance="1e-12"/>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1" friction="0.5"
            solref="0.002 1" solimp="0.99 0.999 0.0001"/>
      <body name="box" pos="0 0 0.049">
        <freejoint name="bj"/>
        <geom name="box_g" type="box" size="0.05 0.05 0.05" mass="1.0"
              friction="0.5" solref="0.002 1" solimp="0.99 0.999 0.0001"/>
      </body>
      <body name="mount" pos="0 0 2.0" euler="25 -20 15">
        <body name="car">
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
          <joint name="s1" type="slide" axis="1 0 0"/>
          <joint name="s2" type="slide" axis="0 1 0"/>
          <flexcomp name="pad" type="grid" dim="2" count="2 2 1"
                    spacing="0.03 0.03 1" radius="0.002" mass="0.02">
            <contact ipc="true" selfcollide="none"/>
            <pin id="0 1 2 3"/>
          </flexcomp>
        </body>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  if (sizeof(mjtNum) == 4) {
    m->opt.tolerance = static_cast<mjtNum>(1e-5);
  }
  const int j_box = mj_name2id(m.get(), mjOBJ_JOINT, "bj");
  const int j_s1 = mj_name2id(m.get(), mjOBJ_JOINT, "s1");
  ASSERT_GE(j_box, 0);
  ASSERT_GE(j_s1, 0);
  const int vz = m->jnt_dofadr[j_box] + 2;
  const int vs1 = m->jnt_dofadr[j_s1];
  MjDataPtr d(mj_makeData(m.get()));
  MjDataPtr d_ref(mj_makeData(m.get()));

  m->opt.disableflags |= mjDSBL_AUTORESET;
  for (bool trigger_bad_dof : {false, true}) {
    mj_resetData(m.get(), d.get());
    const mjtNum t0 = static_cast<mjtNum>(0.25);
    d->time = t0;
    d->qvel[vs1] = static_cast<mjtNum>(0.5);
    if (trigger_bad_dof) {
      m->opt.timestep = static_cast<mjtNum>(0.002);
      m->opt.gravity[2] = 0;
      d->qvel[vz] = static_cast<mjtNum>(-5.0e9);
    } else {
      m->opt.timestep = static_cast<mjtNum>(0.01);
      m->opt.gravity[2] = static_cast<mjtNum>(7.0e9);
      d->qvel[vz] = static_cast<mjtNum>(9.95e9);
    }
    std::vector<mjtNum> qpos0(d->qpos, d->qpos + m->nq);
    std::vector<mjtNum> qvel0(d->qvel, d->qvel + m->nv);
    mj_copyData(d_ref.get(), m.get(), d.get());
    mj_forward(m.get(), d_ref.get());
    ASSERT_GT(d_ref->nefc, 0) << "bad_dof=" << trigger_bad_dof;
    ASSERT_FALSE(mju_isBad(d_ref->qvel[vz]));
    ASSERT_FALSE(mju_isBad(d_ref->qacc_smooth[vz]));
    if (trigger_bad_dof) {
      for (int i = 0; i < m->nv; i++) {
        ASSERT_FALSE(mju_isBad(d_ref->qvel[i]));
        ASSERT_FALSE(mju_isBad(d_ref->qacc_smooth[i]));
        ASSERT_FALSE(
            mju_isBad(d_ref->qvel[i] + m->opt.timestep * d_ref->qacc_smooth[i]))
            << "i=" << i;
      }
    } else {
      ASSERT_TRUE(mju_isBad(d_ref->qvel[vz] +
                            m->opt.timestep * d_ref->qacc_smooth[vz]));
    }

    MockWarningHandler warning_handler;
    warning_handler.ExpectWarnings("Nan, Inf or huge value in QACC");
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->pstack, 0) << "bad_dof=" << trigger_bad_dof;
    EXPECT_EQ(d->time, t0) << "bad_dof=" << trigger_bad_dof;
    EXPECT_EQ(d->warning[mjWARN_BADQVEL].number, 0);
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 1);
    EXPECT_EQ(std::vector<mjtNum>(d->qpos, d->qpos + m->nq), qpos0);
    EXPECT_EQ(std::vector<mjtNum>(d->qvel, d->qvel + m->nv), qvel0);
    if (trigger_bad_dof) {
      EXPECT_GT(d->solver_niter[0], 0);
    }
    ExpectPoseMatches(m.get(), d.get(), d_ref.get());
  }
}

// A multi-outer-iter IPC impact step (fast rotated slide-chain paddle hitting a
// floor) alongside a decoupled spinning standalone free body keeps
// d->xpos/xmat/geom_xpos/subtree_com at q_n (consistent with mjd_freeBias_vel /
// mjd_freeMhat), stays finite, and matches a standalone discrete rollout.
TEST_F(IpcTest, MultiOuterIterWithSpinningFreeBodyStaysConsistent) {
  static constexpr char kWithIpc[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" iterations="400"
            tolerance="1e-12"/>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1" friction="0.5"/>
      <body name="mount" pos="0 0 0.5" euler="20 -15 25">
        <body name="carrier">
          <inertial pos="0 0 0" mass="0.2" diaginertia="2e-4 2e-4 2e-4"/>
          <joint name="s1" type="slide" axis="1 0 0"/>
          <joint name="s2" type="slide" axis="0 1 0"/>
          <joint name="s3" type="slide" axis="0 0 1"/>
          <flexcomp name="paddle" type="grid" dim="2" count="2 2 1"
                    spacing="0.05 0.05 1" radius="0.002" mass="0.05">
            <contact ipc="true" selfcollide="none" friction="0.5"/>
            <pin id="0 1 2 3"/>
          </flexcomp>
        </body>
      </body>
      <body name="spinner" pos="2 0 1">
        <freejoint name="spin"/>
        <inertial pos="0.05 -0.03 0.02" mass="1.0"
                  diaginertia="2e-3 3e-3 4e-3"/>
      </body>
    </worldbody>
  </mujoco>)";
  static constexpr char kFreeOnly[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete"/>
    <worldbody>
      <body name="spinner" pos="2 0 1">
        <freejoint name="spin"/>
        <inertial pos="0.05 -0.03 0.02" mass="1.0"
                  diaginertia="2e-3 3e-3 4e-3"/>
      </body>
    </worldbody>
  </mujoco>)";

  MjModelPtr mf(Load(kWithIpc));
  MjModelPtr mr(Load(kFreeOnly));
  ASSERT_THAT(mf.get(), NotNull());
  ASSERT_THAT(mr.get(), NotNull());
  if (sizeof(mjtNum) == 4) {
    mf->opt.tolerance = static_cast<mjtNum>(1e-5);
    mr->opt.tolerance = static_cast<mjtNum>(1e-5);
  }
  MjDataPtr df(mj_makeData(mf.get()));
  MjDataPtr df_ref(mj_makeData(mf.get()));
  MjDataPtr df_next(mj_makeData(mf.get()));
  MjDataPtr dr(mj_makeData(mr.get()));

  const int b_mount = mj_name2id(mf.get(), mjOBJ_BODY, "mount");
  const int f_pad = mj_name2id(mf.get(), mjOBJ_FLEX, "paddle");
  const int v0_pad = mf->flex_vertadr[f_pad];
  const int nv_pad = mf->flex_vertnum[f_pad];
  const int jid[3] = {
      mj_name2id(mf.get(), mjOBJ_JOINT, "s1"),
      mj_name2id(mf.get(), mjOBJ_JOINT, "s2"),
      mj_name2id(mf.get(), mjOBJ_JOINT, "s3"),
  };
  mj_kinematics(mf.get(), df.get());
  mj_flex(mf.get(), df.get());
  mjtNum zmin0 = static_cast<mjtNum>(1e30);
  for (int k = 0; k < nv_pad; k++) {
    zmin0 = std::min(zmin0, df->flexvert_xpos[3 * (v0_pad + k) + 2]);
  }
  mf->body_pos[3 * b_mount + 2] -= (zmin0 - static_cast<mjtNum>(0.006));
  mj_setConst(mf.get(), df.get());
  mj_resetData(mf.get(), df.get());
  mj_kinematics(mf.get(), df.get());

  mjtNum axis_w[3][3], qv[3];
  for (int j = 0; j < 3; j++) mju_copy3(axis_w[j], df->xaxis + 3 * jid[j]);
  const mjtNum v_world[3] = {static_cast<mjtNum>(0.5),
                             static_cast<mjtNum>(-0.2),
                             static_cast<mjtNum>(-6.0)};
  Solve3x3Cols(axis_w[0], axis_w[1], axis_w[2], v_world, qv);
  for (int j = 0; j < 3; j++) df->qvel[mf->jnt_dofadr[jid[j]]] = qv[j];

  const int jf = mj_name2id(mf.get(), mjOBJ_JOINT, "spin");
  const int jr = mj_name2id(mr.get(), mjOBJ_JOINT, "spin");
  const int qf = mf->jnt_qposadr[jf], vf = mf->jnt_dofadr[jf];
  const int qr = mr->jnt_qposadr[jr], vr = mr->jnt_dofadr[jr];
  const mjtNum spin_v0[6] = {
      static_cast<mjtNum>(1.0),   static_cast<mjtNum>(-2.0),
      static_cast<mjtNum>(3.0),   static_cast<mjtNum>(20.0),
      static_cast<mjtNum>(-15.0), static_cast<mjtNum>(10.0),
  };
  for (int i = 0; i < 6; i++) {
    df->qvel[vf + i] = spin_v0[i];
    dr->qvel[vr + i] = spin_v0[i];
  }

  mjtNum max_lam = 0;
  for (int step = 0; step < 20; step++) {
    mj_copyData(df_ref.get(), mf.get(), df.get());
    mj_forward(mf.get(), df_ref.get());
    mj_step(mf.get(), df.get());
    mj_step(mr.get(), dr.get());
    ASSERT_EQ(df->pstack, 0) << "step=" << step;
    ASSERT_EQ(df->warning[mjWARN_BADQACC].number, 0) << "step=" << step;
    ExpectPoseMatches(mf.get(), df.get(), df_ref.get());
    for (int i = 0; i < mf->nq; i++) {
      EXPECT_TRUE(std::isfinite(df->qpos[i])) << "step=" << step << " q=" << i;
    }
    for (int i = 0; i < mf->nv; i++) {
      EXPECT_TRUE(std::isfinite(df->qvel[i])) << "step=" << step << " v=" << i;
      EXPECT_TRUE(std::isfinite(df->qacc[i])) << "step=" << step << " a=" << i;
    }
    mju_copy(df_next->qpos, df->qpos, mf->nq);
    mj_kinematics(mf.get(), df_next.get());
    mj_flex(mf.get(), df_next.get());
    for (int k = 0; k < nv_pad; k++) {
      EXPECT_GT(df_next->flexvert_xpos[3 * (v0_pad + k) + 2], 0)
          << "step=" << step << " v=" << k;
      max_lam = std::max(max_lam, df->flexvert_lambda[v0_pad + k]);
    }
  }
  EXPECT_GT(max_lam, 0);
  for (int i = 0; i < 7; i++) {
    EXPECT_NEAR(df->qpos[qf + i], dr->qpos[qr + i], MjTol(1e-10, 1e-4))
        << "qpos[" << i << "]";
  }
  for (int i = 0; i < 6; i++) {
    EXPECT_NEAR(df->qvel[vf + i], dr->qvel[vr + i], MjTol(1e-9, 1e-3))
        << "qvel[" << i << "]";
  }
}

// Reusing Call 1's candidate set and gaps on outer == 0 must stay bit-identical
// to an independent non-reused Call 2 reference (and between serial and
// threaded execution) on settled/slow-contact 2D flexes, and must still run
// Call 2 to catch fast impacts exceeding 0.79*m0.
TEST_F(IpcTest, Outer0BroadphaseReuseSettledAndFastImpact) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.1"/>
        <flexcomp name="bottom" type="grid" count="3 3 1"
                  spacing="0.04 0.04 0.01" pos="0 0 0.004" radius="0.002"
                  mass="0.02">
          <elasticity young="1e5" poisson="0.2" damping="0.01"/>
          <contact ipc="true"/>
        </flexcomp>
        <flexcomp name="top" type="grid" count="3 3 1"
                  spacing="0.04 0.04 0.01" pos="0 0 0.010" radius="0.002"
                  mass="0.02">
          <elasticity young="1e5" poisson="0.2" damping="0.01"/>
          <contact ipc="true"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  // Reference model sets flex_adhesion > 0 with gap = mjMINVAL so adh != NULL
  // forces cand0_valid == 0 (Call 2 runs every step) while ipc_adhValidRange
  // returns 0 (zero adhesion force or reach).
  MjModelPtr m_ref(mj_copyModel(nullptr, m.get()));
  m_ref->flex_adhesion[0] = 1;
  m_ref->flex_gap[0] = mjMINVAL;

  MjDataPtr ds(mj_makeData(m.get()));
  MjDataPtr dt(mj_makeData(m.get()));
  MjDataPtr dr(mj_makeData(m_ref.get()));
  mju_threadpool(dt.get(), 2);

  // Settle under gravity (exercises outer == 0 Call-1 reuse on slow steps).
  int reused_s = 0, reused_t = 0, reused_r = 0;
  _mjPRIVATE_ipcResetCand0ReuseCount();
  for (int s = 0; s < 40; s++) {
    mj_step(m.get(), ds.get());
    reused_s += _mjPRIVATE_ipcResetCand0ReuseCount();
    mj_step(m.get(), dt.get());
    reused_t += _mjPRIVATE_ipcResetCand0ReuseCount();
    mj_step(m_ref.get(), dr.get());
    reused_r += _mjPRIVATE_ipcResetCand0ReuseCount();
    ASSERT_EQ(ds->pstack, 0);
    ASSERT_EQ(dt->pstack, 0);
  }
  EXPECT_GT(reused_s, 0);
  EXPECT_EQ(reused_t, reused_s);
  EXPECT_EQ(reused_r, 0);
  for (int i = 0; i < m->nq; i++) {
    EXPECT_EQ(ds->qpos[i], dr->qpos[i])
        << "settled reuse vs ref qpos[" << i << "]";
    EXPECT_EQ(ds->qpos[i], dt->qpos[i])
        << "settled serial vs thr qpos[" << i << "]";
  }
  for (int i = 0; i < m->nv; i++) {
    EXPECT_EQ(ds->qvel[i], dr->qvel[i])
        << "settled reuse vs ref qvel[" << i << "]";
    EXPECT_EQ(ds->qvel[i], dt->qvel[i])
        << "settled serial vs thr qvel[" << i << "]";
  }

  // Lift top sheet clear of m0 = 3*r = 0.006 m and slam downward fast so
  // dx > 0.79*m0 forces a fresh Call 2 query and prevents tunneling through
  // the bottom sheet and floor.
  int f_top = mj_name2id(m.get(), mjOBJ_FLEX, "top");
  int f_bot = mj_name2id(m.get(), mjOBJ_FLEX, "bottom");
  int va_top = m->flex_vertadr[f_top], nv_top = m->flex_vertnum[f_top];
  int va_bot = m->flex_vertadr[f_bot], nv_bot = m->flex_vertnum[f_bot];
  for (int lv = 0; lv < nv_top; lv++) {
    int b = m->flex_vertbodyid[va_top + lv];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    int da = m->body_dofadr[b];
    ds->qpos[qa + 2] += 0.02;
    ds->qvel[da + 2] = -6.0;
    dt->qpos[qa + 2] += 0.02;
    dt->qvel[da + 2] = -6.0;
    dr->qpos[qa + 2] += 0.02;
    dr->qvel[da + 2] = -6.0;
  }
  _mjPRIVATE_ipcResetCand0ReuseCount();
  for (int s = 0; s < 20; s++) {
    mj_step(m.get(), ds.get());
    int reused_impact = _mjPRIVATE_ipcResetCand0ReuseCount();
    if (s == 0) {
      EXPECT_EQ(reused_impact, 0) << "fast impact must run Call 2";
    }
    mj_step(m.get(), dt.get());
    _mjPRIVATE_ipcResetCand0ReuseCount();
    mj_step(m_ref.get(), dr.get());
    EXPECT_EQ(_mjPRIVATE_ipcResetCand0ReuseCount(), 0);
    ASSERT_EQ(ds->pstack, 0);
    mjtNum top_zmin = 1e30, bot_zmax = -1e30;
    for (int lv = 0; lv < nv_top; lv++) {
      top_zmin = std::min(top_zmin, ds->flexvert_xpos[3 * (va_top + lv) + 2]);
    }
    for (int lv = 0; lv < nv_bot; lv++) {
      bot_zmax = std::max(bot_zmax, ds->flexvert_xpos[3 * (va_bot + lv) + 2]);
    }
    EXPECT_GT(top_zmin, bot_zmax - static_cast<mjtNum>(1e-4))
        << "top tunneled past bottom at step " << s;
    EXPECT_GT(top_zmin, 0) << "top tunneled through floor at step " << s;
  }
  for (int i = 0; i < m->nq; i++) {
    EXPECT_EQ(ds->qpos[i], dr->qpos[i])
        << "impact reuse vs ref qpos[" << i << "]";
    EXPECT_EQ(ds->qpos[i], dt->qpos[i])
        << "impact serial vs thr qpos[" << i << "]";
  }
}

// Verify outer == 0 reuse respects 1D cable standoff margins (both fast drop
// onto a static obstacle and slow rest) and matches non-reused Call 2.
TEST_F(IpcTest, Outer0BroadphaseReuse1dCableStandoff) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <geom name="bar" type="box" size="0.15 0.01 0.01"/>
        <flexcomp name="cable" type="grid" dim="1" count="7 1 1"
                  spacing="0.03 0.01 0.01" pos="0 0 0.025" radius="0.003"
                  mass="0.02">
          <elasticity young="1e6" poisson="0.3" damping="0.01"/>
          <contact ipc="true" selfcollide="none"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  MjModelPtr m_ref(mj_copyModel(nullptr, m.get()));
  m_ref->flex_adhesion[0] = 1;
  m_ref->flex_gap[0] = mjMINVAL;

  MjDataPtr d(mj_makeData(m.get()));
  MjDataPtr dr(mj_makeData(m_ref.get()));

  // Give a downward velocity exceeding 0.98*pb so Call 2 runs during impact,
  // then let it settle so outer == 0 reuses Call 1 at rest.
  for (int i = 0; i < m->nv; i += 3) {
    d->qvel[i + 2] = -3.0;
    dr->qvel[i + 2] = -3.0;
  }
  int nv = m->flex_vertnum[0];
  int reused_1d = 0;
  _mjPRIVATE_ipcResetCand0ReuseCount();
  for (int s = 0; s < 50; s++) {
    mj_step(m.get(), d.get());
    int r = _mjPRIVATE_ipcResetCand0ReuseCount();
    if (s == 0) {
      EXPECT_EQ(r, 0) << "fast 1D drop must run Call 2";
    }
    reused_1d += r;
    mj_step(m_ref.get(), dr.get());
    EXPECT_EQ(_mjPRIVATE_ipcResetCand0ReuseCount(), 0);
    ASSERT_EQ(d->pstack, 0);
    ASSERT_EQ(d->warning[mjWARN_BADQACC].number, 0);
    for (int lv = 0; lv < nv; lv++) {
      EXPECT_GT(d->flexvert_xpos[3 * lv + 2], static_cast<mjtNum>(0.011))
          << "cable vertex penetrated bar at step " << s << " lv=" << lv;
    }
  }
  EXPECT_GT(reused_1d, 0);
  for (int i = 0; i < m->nq; i++) {
    EXPECT_EQ(d->qpos[i], dr->qpos[i]) << "1d reuse vs ref qpos[" << i << "]";
  }
}

// Verify zero-radius IPC flexes (m0 = 0 in Call 1) never skip Call 2 when
// moving by less than 0.79*ghat into a static geom that Call 1 missed.
TEST_F(IpcTest, Outer0BroadphaseReuseZeroRadiusNoTunnel) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete" gravity="0 0 0"/>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.1"/>
        <body name="puller" pos="0 0 -0.001">
          <joint type="slide" axis="0 0 1"/>
          <geom type="sphere" size="0.001" mass="10" contype="0"
                conaffinity="0"/>
        </body>
        <flexcomp name="patch" type="grid" count="2 2 1"
                  spacing="0.04 0.04 0.01" pos="0 0 0.0005" radius="0"
                  mass="0.01">
          <elasticity young="1e5" poisson="0.2" damping="0.01"/>
          <contact ipc="true" selfcollide="none"/>
        </flexcomp>
      </worldbody>
      <equality>
        <connect body1="puller" body2="patch_0" anchor="0 0 0"
                 solref="0.002 1"/>
      </equality>
    </mujoco>
  )";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  MjModelPtr m_ref(mj_copyModel(nullptr, m.get()));
  m_ref->flex_adhesion[0] = 1;
  m_ref->flex_gap[0] = mjMINVAL;

  MjDataPtr d(mj_makeData(m.get()));
  MjDataPtr dr(mj_makeData(m_ref.get()));
  // Initial upward velocity pushes free-flight xtil away from floor (so Call 1
  // with m0 = 0 finds zero floor pairs), while the equality pulls vertex 0
  // downward by ~0.0015 m (< 0.79 * IPC_GHAT) into the floor on outer == 0.
  for (int i = 1; i < m->nv; i += 3) {
    d->qvel[i + 2] = 0.5;
    dr->qvel[i + 2] = 0.5;
  }
  _mjPRIVATE_ipcResetCand0ReuseCount();
  for (int s = 0; s < 5; s++) {
    mj_step(m.get(), d.get());
    EXPECT_EQ(_mjPRIVATE_ipcResetCand0ReuseCount(), 0);
    mj_step(m_ref.get(), dr.get());
    EXPECT_EQ(_mjPRIVATE_ipcResetCand0ReuseCount(), 0);
    ASSERT_EQ(d->pstack, 0);
    for (int lv = 0; lv < m->flex_vertnum[0]; lv++) {
      EXPECT_GE(d->flexvert_xpos[3 * lv + 2], static_cast<mjtNum>(-1e-6))
          << "zero-radius vertex tunneled through floor at step " << s
          << " lv=" << lv;
    }
  }
  for (int i = 0; i < m->nq; i++) {
    EXPECT_EQ(d->qpos[i], dr->qpos[i]) << "zero-radius qpos[" << i << "]";
  }
}

// Verify outer == 0 reuse stays safe under adhesion (where reuse must be
// disabled because adh_reach updates from post-solve lambda).
TEST_F(IpcTest, Outer0BroadphaseReuseDisabledWithAdhesion) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <option integrator="discrete" gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.1"/>
        <flexcomp name="patch" type="grid" count="3 3 1"
                  spacing="0.04 0.04 0.01" pos="0 0 0.0025" radius="0.001"
                  mass="0.001">
          <elasticity young="1e5" poisson="0.2" damping="0.01"/>
          <contact ipc="true" selfcollide="none" adhesion="5e4" gap="0.004"/>
        </flexcomp>
      </worldbody>
    </mujoco>
  )";
  MjModelPtr m(Load(kXml));
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d(mj_makeData(m.get()));
  // Drop from outside m0 = 2*radius = 0.002 m so contact builds lambda and
  // expands adh_reach, then reverse gravity upward.
  _mjPRIVATE_ipcResetCand0ReuseCount();
  for (int s = 0; s < 15; s++) {
    mj_step(m.get(), d.get());
    EXPECT_EQ(_mjPRIVATE_ipcResetCand0ReuseCount(), 0);
    ASSERT_EQ(d->pstack, 0);
  }
  m->opt.gravity[2] = 2.0;
  for (int s = 0; s < 25; s++) {
    mj_step(m.get(), d.get());
    EXPECT_EQ(_mjPRIVATE_ipcResetCand0ReuseCount(), 0);
    ASSERT_EQ(d->pstack, 0);
    for (int i = 0; i < m->nq; i++) {
      EXPECT_TRUE(std::isfinite(d->qpos[i])) << "step=" << s;
    }
  }
  // Adhesion should keep the patch stuck to the floor against upward gravity.
  mjtNum zmax = -1e30;
  for (int lv = 0; lv < m->flex_vertnum[0]; lv++) {
    zmax = std::max(zmax, d->flexvert_xpos[3 * lv + 2]);
  }
  EXPECT_LT(zmax, static_cast<mjtNum>(0.002));
}

}  // namespace
}  // namespace mujoco
