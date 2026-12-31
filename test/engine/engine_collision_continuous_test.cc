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

// Tests for engine/engine_collision_continuous.c: the distance kernels, the
// per-pair gap and its gradient (finite-difference checked), the swept
// candidate generation, and the conservative advancement. Everything is
// exercised directly on hand-built pairs or tiny flex models; no contact solver
// is involved.

#include "src/engine/engine_collision_continuous.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_collision_convex.h"
#include "src/engine/engine_collision_gjk.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

// convenience shims over the MJAPI geometry kernels (pose taken from d,
// scratch dropped)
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

using ::testing::NotNull;
using ContinuousCollisionTest = MujocoTest;

static mjModel* Load(const char* xml) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(model.get(), NotNull()) << error;
  return model.release();
}

// id of the first geom in the model
static int FirstGeom(const mjModel* m) { return 0; }

// ----------------------------- element distances -----------------------------

// point-triangle distance: interior (perpendicular), edge region, vertex region
TEST_F(ContinuousCollisionTest, PointTriangleDistance) {
  mjtNum a[3] = {0, 0, 0}, b[3] = {1, 0, 0}, c[3] = {0, 1, 0};

  mjtNum p_above[3] = {0.2, 0.2, 0.5};  // over the interior
  EXPECT_NEAR(PtTri(p_above, a, b, c), 0.5, MjTol(1e-12, 1e-5));

  mjtNum p_edge[3] = {-1, 0.5, 0};  // nearest the x=0 edge
  EXPECT_NEAR(PtTri(p_edge, a, b, c), 1.0, MjTol(1e-12, 1e-5));

  mjtNum p_vert[3] = {-3, -4, 0};  // nearest vertex a
  EXPECT_NEAR(PtTri(p_vert, a, b, c), 5.0, MjTol(1e-12, 1e-5));

  mjtNum p_on[3] = {0.25, 0.25, 0};  // on the triangle
  EXPECT_NEAR(PtTri(p_on, a, b, c), 0.0, MjTol(1e-12, 1e-5));
}

// segment-segment distance: perpendicular crossing, collinear gap, parallel
// offset
TEST_F(ContinuousCollisionTest, SegmentSegmentDistance) {
  mjtNum p1[3] = {-1, 0, 0}, p2[3] = {1, 0, 0};

  // perpendicular, 0.3 above
  mjtNum q1[3] = {0, -1, 0.3}, q2[3] = {0, 1, 0.3};
  EXPECT_NEAR(SegSeg(p1, p2, q1, q2), 0.3, MjTol(1e-12, 1e-5));

  mjtNum r1[3] = {2, 0, 0}, r2[3] = {3, 0, 0};  // collinear, gap 1
  EXPECT_NEAR(SegSeg(p1, p2, r1, r2), 1.0, MjTol(1e-12, 1e-5));

  mjtNum s1[3] = {-1, 0, 0.5}, s2[3] = {1, 0, 0.5};  // parallel, 0.5 above
  EXPECT_NEAR(SegSeg(p1, p2, s1, s2), 0.5, MjTol(1e-12, 1e-5));
}

// ------------------------------- geom distance -------------------------------

constexpr char kPrimitivesXml[] = R"(
<mujoco>
  <worldbody>
    <geom name="box" type="box" size="0.1 0.2 0.3" pos="0 0 0"/>
    <geom name="sphere" type="sphere" size="0.1" pos="1 0 0"/>
    <geom name="plane" type="plane" size="0 0 1" pos="0 0 -1"/>
  </worldbody>
</mujoco>
)";

TEST_F(ContinuousCollisionTest, GeomDistance) {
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
  EXPECT_NEAR(GeomDist(m, d, box, px, n), 0.4, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[0], 1, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[1], 0, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[2], 0, MjTol(1e-12, 1e-5));

  // interior point -> negative signed distance
  mjtNum pc[3] = {0, 0, 0};
  EXPECT_LT(GeomDist(m, d, box, pc, n), 0);

  // sphere radius 0.1 at (1,0,0): point at (1.3,0,0) -> 0.2, normal +x
  mjtNum ps[3] = {1.3, 0, 0};
  EXPECT_NEAR(GeomDist(m, d, sphere, ps, n), 0.2, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[0], 1, MjTol(1e-12, 1e-5));

  // plane at z=-1: point at z=0 -> 1.0, normal +z
  mjtNum pp[3] = {0.3, -0.2, 0};
  EXPECT_NEAR(GeomDist(m, d, plane, pp, n), 1.0, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[2], 1, MjTol(1e-12, 1e-5));

  mj_deleteData(d);
  mj_deleteModel(m);
}

// ---------------------------- geom sharp features ----------------------------

// a box exposes its 8 corners (at +/-size) and 12 edges
TEST_F(ContinuousCollisionTest, BoxFeatures) {
  constexpr char xml[] = R"(
  <mujoco><worldbody>
    <geom type="box" size="0.1 0.2 0.3"/>
  </worldbody></mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjtNum verts[8 * 3], edges[12 * 6];
  int nv = GeomVerts(m, d, FirstGeom(m), verts);
  int ne = GeomEdges(m, d, FirstGeom(m), edges);
  EXPECT_EQ(nv, 8);
  EXPECT_EQ(ne, 12);
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(std::fabs(verts[3 * i + 0]), 0.1, MjTol(1e-12, 1e-5));
    EXPECT_NEAR(std::fabs(verts[3 * i + 1]), 0.2, MjTol(1e-12, 1e-5));
    EXPECT_NEAR(std::fabs(verts[3 * i + 2]), 0.3, MjTol(1e-12, 1e-5));
  }
  // every box edge has unit length along exactly one axis (here 0.2, 0.4, or
  // 0.6)
  for (int i = 0; i < ne; i++) {
    mjtNum dx = edges[6 * i + 3] - edges[6 * i + 0];
    mjtNum dy = edges[6 * i + 4] - edges[6 * i + 1];
    mjtNum dz = edges[6 * i + 5] - edges[6 * i + 2];
    mjtNum len = std::sqrt(dx * dx + dy * dy + dz * dz);
    EXPECT_TRUE(std::fabs(len - 0.2) < MjTol(1e-12, 1e-5) ||
                std::fabs(len - 0.4) < MjTol(1e-12, 1e-5) ||
                std::fabs(len - 0.6) < MjTol(1e-12, 1e-5))
        << "edge " << i << " length " << len;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// a convex mesh exposes its vertices and its (deduplicated) hull edges;
// a tetrahedron has 4 and 6
TEST_F(ContinuousCollisionTest, MeshFeatures) {
  constexpr char xml[] = R"(
  <mujoco>
    <asset><mesh name="tet" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/></asset>
    <worldbody><geom type="mesh" mesh="tet"/></worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjtNum verts[64 * 3], edges[256 * 6];
  int nv = GeomVerts(m, d, FirstGeom(m), verts);
  int ne = GeomEdges(m, d, FirstGeom(m), edges);
  EXPECT_EQ(nv, 4);  // tetrahedron vertices
  EXPECT_EQ(ne, 6);  // tetrahedron edges (each shared hull edge emitted once)
  mj_deleteData(d);
  mj_deleteModel(m);
}

// --------------------------------- pair gap ----------------------------------

// vertex-triangle pair: the gap is the point-triangle distance (midsurface:
// radii not subtracted), and (n, cw) is its exact gradient, checked by central
// differences at every involved vertex
TEST_F(ContinuousCollisionTest, PairGapVertexTriangleGradient) {
  mjModel* m = Load(kPrimitivesXml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  // free points: vertex 0 above the interior of triangle (1, 2, 3)
  mjtNum x[12] = {0.2, 0.2, 0.5, 0, 0, 0, 1, 0, 0, 0, 1, 0};
  mjtNum radii[4] = {0.005, 0.005, 0.005, 0.005};
  mjcFlexPair pair;
  pair.type = mjcFLEX_VERT_TRI;
  pair.idx[0] = 0;
  pair.idx[1] = 1;
  pair.idx[2] = 2;
  pair.idx[3] = 3;
  pair.g = -1;

  mjtNum n[3], cw[4];
  int idv[4], nidx = 0;
  mjtNum g = mjc_pairGap(&pair, m, d, x, nullptr, nullptr, radii, n, idv, cw,
                         &nidx, 1e30);
  // midsurface distance, radii not subtracted
  EXPECT_NEAR(g, 0.5, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[0], 0, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(n[1], 0, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(std::fabs(n[2]), 1, MjTol(1e-12, 1e-5));
  EXPECT_GT(nidx, 0);

  // dg/d(vertex idv[p]) = cw[p]*n, by central differences
  mjtNum eps = MjEps(1e-6, 1e-3);
  for (int p = 0; p < nidx; p++) {
    for (int k = 0; k < 3; k++) {
      mjtNum saved = x[3 * idv[p] + k];
      x[3 * idv[p] + k] = saved + eps;
      mjtNum gp = mjc_pairGap(&pair, m, d, x, nullptr, nullptr, radii, n, idv,
                              cw, &nidx, 1e30);
      x[3 * idv[p] + k] = saved - eps;
      mjtNum gm = mjc_pairGap(&pair, m, d, x, nullptr, nullptr, radii, n, idv,
                              cw, &nidx, 1e30);
      x[3 * idv[p] + k] = saved;
      mjtNum g0 = mjc_pairGap(&pair, m, d, x, nullptr, nullptr, radii, n, idv,
                              cw, &nidx, 1e30);
      EXPECT_NEAR(cw[p] * n[k], (gp - gm) / (2 * eps), MjTol(1e-6, 1e-3))
          << "gradient mismatch at involved vertex " << p << " axis " << k
          << " (gap " << g0 << ")";
    }
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// ------------------------- conservative advancement --------------------------

// a vertex sweeping through a triangle: the advance caps alpha so the gap keeps
// 20% of its value, reports the pair's own time of impact, and flags it as
// approaching; motion away is uncapped
TEST_F(ContinuousCollisionTest, AdvanceCapsCrossing) {
  mjModel* m = Load(kPrimitivesXml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjtNum x[12] = {0.2, 0.2, 0.5, 0, 0, 0, 1, 0, 0, 0, 1, 0};
  mjtNum radii[4] = {0.005, 0.005, 0.005, 0.005};
  // cross-flex pair: no coherent-motion mean removal
  int pt2flex[4] = {0, 1, 1, 1};
  mjcFlexPair cand;
  cand.type = mjcFLEX_VERT_TRI;
  cand.idx[0] = 0;
  cand.idx[1] = 1;
  cand.idx[2] = 2;
  cand.idx[3] = 3;
  cand.g = -1;

  mjtNum n[3], cw[4];
  int idv[4], nidx = 0;
  mjtNum cgap[1];
  cgap[0] = mjc_pairGap(&cand, m, d, x, nullptr, nullptr, radii, n, idv, cw,
                        &nidx, 1e30);
  ASSERT_NEAR(cgap[0], 0.5, MjTol(1e-12, 1e-5));

  // vertex 0 moves straight down by 1: the full step would end 0.5 below the
  // triangle
  mjtNum dxw[12] = {0, 0, -1};
  int appr[1];
  mjtNum toi[1];
  mjtNum alpha = mjc_advance(m, d, x, dxw, nullptr, nullptr, radii, 4, &cand, 1,
                             cgap, pt2flex, appr, toi);
  // the advance stops when the gap has dropped to 20% of its value:
  // alpha = (0.5 - 0.1)/1 = 0.4
  EXPECT_NEAR(alpha, 0.4, 1e-3);
  EXPECT_LT(toi[0], 1.0);
  EXPECT_EQ(appr[0], 1);

  // moving away at speed 1: directed conservative advancement projects onto
  // the certified separating normal, so the separating step skips bisection
  // with appr[0] == 0 and no impact
  mjtNum dxw_up[12] = {0, 0, +1};
  alpha = mjc_advance(m, d, x, dxw_up, nullptr, nullptr, radii, 4, &cand, 1,
                      cgap, pt2flex, appr, toi);
  EXPECT_NEAR(alpha, 1.0, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(toi[0], 1.0, MjTol(1e-12, 1e-5));
  EXPECT_EQ(appr[0], 0);

  // slow motion (well under 80% of the gap): absorbed by the 20% floor without
  // any bisection, whatever its direction
  mjtNum dxw_slow[12] = {0, 0, -0.1};
  alpha = mjc_advance(m, d, x, dxw_slow, nullptr, nullptr, radii, 4, &cand, 1,
                      cgap, pt2flex, appr, toi);
  EXPECT_NEAR(alpha, 1.0, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(toi[0], 1.0, MjTol(1e-12, 1e-5));
  EXPECT_EQ(appr[0], 0);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// --------------------------- candidate generation ----------------------------

// two stacked 2x2 cloths, the upper one dz above the lower
static constexpr char kTwoClothsXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="lower" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 1" radius="0.005" mass="0.05" pos="0 0 0.5"/>
      <flexcomp name="upper" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 1" radius="0.005" mass="0.05" pos="0 0 %g"/>
    </worldbody>
  </mujoco>)";

// the candidate pairs of the two cloths at their current positions: a static
// query (no sweep) with reach 3*band, band 3 mm; all are flex-flex pairs
static int TwoClothCandidates(const mjModel* m, mjData* d) {
  // free-point arrays over the two dim-2 flexes, in flex order
  int nfd = m->nflex;
  EXPECT_EQ(nfd, 2);
  int flist[2], fxadr[2], nfv = 0;
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  EXPECT_EQ(nfv, 8);
  mjtNum x[8 * 3], radii[8];
  int fidx[8], pt2flex[8];
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      radii[pt] = m->flex_radius[k];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }
  mjtNum band = 0.003;
  mjcFlexPair* cand = nullptr;
  int ncand = mjc_candidates(m, d, x, nullptr, nullptr, nullptr, nullptr, 0, 0,
                             radii, 3 * band, 3 * band, x, x, band, nfv, nfv,
                             fidx, nullptr, flist, fxadr, nfd, pt2flex, &cand);
  for (int c = 0; c < ncand; c++) {
    EXPECT_TRUE(cand[c].type == mjcFLEX_VERT_TRI ||
                cand[c].type == mjcFLEX_EDGE_EDGE)
        << "flex-flex pair types only";
  }
  return ncand;
}

// the swept broad phase finds cross-flex pairs when the cloths are within the
// detection reach and none when they are far apart
TEST_F(ContinuousCollisionTest, CandidatesFindApproachingPairs) {
  for (mjtNum dz : {0.002, 0.5}) {
    char xml_filled[1024];
    snprintf(xml_filled, sizeof(xml_filled), kTwoClothsXml, 0.5 + dz);
    mjModel* m = Load(xml_filled);
    mjData* d = mj_makeData(m);
    mj_forward(m, d);
    int ncand = TwoClothCandidates(m, d);
    if (dz < 0.01) {
      EXPECT_GT(ncand, 0) << "2 mm apart, within reach: pairs expected";
    } else {
      EXPECT_EQ(ncand, 0) << "0.5 m apart, beyond reach: no pairs expected";
    }
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// the broad phase applies the native collision filtering: no pairs with the
// contact flag disabled, and the contype/conaffinity rule between the flexes
TEST_F(ContinuousCollisionTest, CandidatesFollowCollisionFiltering) {
  char xml_filled[1024];
  snprintf(xml_filled, sizeof(xml_filled), kTwoClothsXml, 0.502);
  mjModel* m = Load(xml_filled);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);
  int lower = mj_name2id(m, mjOBJ_FLEX, "lower");
  int upper = mj_name2id(m, mjOBJ_FLEX, "upper");
  EXPECT_GT(TwoClothCandidates(m, d), 0) << "default masks: pairs expected";

  // contact disabled
  m->opt.disableflags |= mjDSBL_CONTACT;
  EXPECT_EQ(TwoClothCandidates(m, d), 0) << "contact disabled";
  m->opt.disableflags &= ~mjDSBL_CONTACT;

  // the upper's masks zero
  m->flex_contype[upper] = 0;
  m->flex_conaffinity[upper] = 0;
  EXPECT_EQ(TwoClothCandidates(m, d), 0) << "masks zero";

  // type 2 does not meet the lower's affinity 1, and the lower's type 1 does
  // not meet affinity 2
  m->flex_contype[upper] = 2;
  m->flex_conaffinity[upper] = 2;
  EXPECT_EQ(TwoClothCandidates(m, d), 0) << "incompatible masks";

  // one side's type meeting the other's affinity is enough
  m->flex_conaffinity[lower] = 3;
  EXPECT_GT(TwoClothCandidates(m, d), 0) << "compatible masks";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// the candidates of all the model's flexes for the sweep that moves every point
// of flex `mover` by dz in z (base reach 3*band, band 3 mm, no geom features),
// and in *alpha the fraction of that sweep the CCD allows over them
static int SweptCandidates(const mjModel* m, mjData* d, int mover, mjtNum dz,
                           mjtNum* alpha) {
  int nfd = m->nflex, nfv = 0;
  std::vector<int> flist(nfd), fxadr(nfd);
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x(3 * nfv), dto(3 * nfv), dxw(3 * nfv), radii(nfv);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) {
        x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
        dto[3 * pt + c] = x[3 * pt + c] + (k == mover && c == 2 ? dz : 0);
        dxw[3 * pt + c] = dto[3 * pt + c] - x[3 * pt + c];
      }
      radii[pt] = m->flex_radius[k];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }
  mjtNum band = 0.003;
  mjcFlexPair* cand = nullptr;
  int ncand = mjc_candidates(
      m, d, x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0, radii.data(),
      3 * band, 3 * band, x.data(), dto.data(), band, nfv, nfv, fidx.data(),
      nullptr, flist.data(), fxadr.data(), nfd, pt2flex.data(), &cand);
  std::vector<mjtNum> cgap(ncand > 0 ? ncand : 1);
  for (int c = 0; c < ncand; c++) {
    mjtNum n[3], cw[4];
    int idv[4], nidx;
    cgap[c] = mjc_pairGap(&cand[c], m, d, x.data(), nullptr, nullptr,
                          radii.data(), n, idv, cw, &nidx, 1e30);
  }
  *alpha = mjc_advance(m, d, x.data(), dxw.data(), nullptr, nullptr,
                       radii.data(), nfv, cand, ncand, cgap.data(),
                       pt2flex.data(), nullptr, nullptr);
  return ncand;
}

// the sweep extends the reach: a pair whose gap at the query configuration is
// far outside the band is a candidate when the sweep crosses it, and the CCD
// then bounds the motion. Static queries of the same configurations find
// nothing
TEST_F(ContinuousCollisionTest, CandidatesCoverTheSweep) {
  // a 2x2 cloth 5 cm above the floor, swept 10 cm down through it
  constexpr char kFloor[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="0 0 1"/>
      <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 1" radius="0.005" mass="0.05" pos="0 0 0.05"/>
    </worldbody>
  </mujoco>)";
  {
    mjModel* m = Load(kFloor);
    mjData* d = mj_makeData(m);
    mj_forward(m, d);
    mjtNum alpha;
    EXPECT_EQ(SweptCandidates(m, d, 0, 0, &alpha), 0)
        << "at rest: beyond reach";
    EXPECT_EQ(alpha, 1);
    EXPECT_EQ(SweptCandidates(m, d, 0, -0.1, &alpha), 4)
        << "every vertex crosses the floor";
    EXPECT_LT(alpha, 1);
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  // two 2x2 cloths 5 cm apart, the upper swept 10 cm down through the lower
  {
    char xml_filled[1024];
    snprintf(xml_filled, sizeof(xml_filled), kTwoClothsXml, 0.55);
    mjModel* m = Load(xml_filled);
    mjData* d = mj_makeData(m);
    mj_forward(m, d);
    int upper = mj_name2id(m, mjOBJ_FLEX, "upper");
    mjtNum alpha;
    EXPECT_EQ(SweptCandidates(m, d, upper, 0, &alpha), 0)
        << "at rest: beyond reach";
    EXPECT_EQ(alpha, 1);
    EXPECT_GT(SweptCandidates(m, d, upper, -0.1, &alpha), 0)
        << "the sweep crosses the lower cloth";
    EXPECT_LT(alpha, 1);
    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// a sphere and a capsule expose their centre and axis as features carrying the
// geom's radius: the corner-vs-triangle gap is the centre's distance to the
// triangle less the radius
TEST_F(ContinuousCollisionTest, SmoothGeomFeatures) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="ball" type="sphere" size="0.1" pos="0 0 0.5"/>
      <geom name="pill" type="capsule" size="0.05 0.2" pos="1 0 0" euler="0 90 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 1" radius="0.005" mass="0.05" pos="0 0 0"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);
  int ball = mj_name2id(m, mjOBJ_GEOM, "ball");
  int pill = mj_name2id(m, mjOBJ_GEOM, "pill");
  mjtNum verts[2 * 3], edges[6];

  // the sphere: one feature at its centre, no edge
  EXPECT_EQ(GeomVerts(m, d, ball, verts), 1);
  EXPECT_EQ(GeomEdges(m, d, ball, edges), 0);
  EXPECT_NEAR(verts[2], 0.5, MjTol(1e-12, 1e-5));

  // the capsule: its two axis endpoints, half-length 0.2 along its axis (x
  // after the rotation), and the axis as one edge
  EXPECT_EQ(GeomVerts(m, d, pill, verts), 2);
  EXPECT_EQ(GeomEdges(m, d, pill, edges), 1);
  EXPECT_NEAR(std::fabs(verts[0] - 1), 0.2, MjTol(1e-9, 1e-5));
  EXPECT_NEAR(std::fabs(verts[3] - 1), 0.2, MjTol(1e-9, 1e-5));
  EXPECT_NEAR(std::fabs(edges[3] - edges[0]), 0.4, MjTol(1e-9, 1e-5));

  // the sphere's centre against the cloth's first triangle (the cloth lies in
  // the plane z=0 under the centre): distance 0.5 less the radius 0.1
  GeomVerts(m, d, ball, verts);
  mjtNum x[4 * 3], radii[4] = {0.005, 0.005, 0.005, 0.005};
  for (int v = 0; v < 4; v++)
    for (int c = 0; c < 3; c++) x[3 * v + c] = d->flexvert_xpos[3 * v + c];
  const int* el = m->flex_elem + m->flex_elemdataadr[0];
  mjcFlexPair pair = {mjcGEOM_CORNER_TRI, {0, el[0], el[1], el[2]}, ball};
  mjtNum n[3], cw[4];
  int idv[4], nidx;
  mjtNum g = mjc_pairGap(&pair, m, d, x, verts, nullptr, radii, n, idv, cw,
                         &nidx, 1e30);
  EXPECT_NEAR(g, 0.4, MjTol(1e-9, 1e-5));
  EXPECT_EQ(nidx, 3);
  EXPECT_NEAR(n[2], 1,
              MjTol(1e-9, 1e-5));  // from the triangle up to the centre

  mj_deleteData(d);
  mj_deleteModel(m);
}

// a cylinder and an ellipsoid get the features of a wireframe inscribed in
// them: every point lies on the surface and no line leaves the geom, and the
// flats between the lines are no deeper than documented
TEST_F(ContinuousCollisionTest, CurvedGeomFeatures) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="cyl" type="cylinder" size="0.1 0.3" pos="1 2 3"
            euler="20 40 60"/>
      <geom name="ell" type="ellipsoid" size="0.1 0.2 0.3" pos="-1 0 2"
            euler="70 10 -30"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(xml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  // scale at which the geom's surface passes through world point x
  auto surface_scale = [&](int gi, const mjtNum* x) {
    const mjtNum* size = m->geom_size + 3 * gi;
    mjtNum dx[3], p[3];
    mju_sub3(dx, x, d->geom_xpos + 3 * gi);
    mju_mulMatTVec3(p, d->geom_xmat + 9 * gi, dx);
    if (m->geom_type[gi] == mjGEOM_CYLINDER) {
      return mju_max(mju_sqrt(p[0] * p[0] + p[1] * p[1]) / size[0],
                     mju_abs(p[2]) / size[1]);
    }
    for (int k = 0; k < 3; k++) p[k] /= size[k];
    return mju_norm3(p);
  };

  struct {
    const char* name;
    int nvert, nedge;
    mjtNum depth;
  } cases[] = {{"cyl", 32, 48, 0.02}, {"ell", 114, 240, 0.04}};
  for (const auto& c : cases) {
    int gi = mj_name2id(m, mjOBJ_GEOM, c.name);
    std::vector<mjtNum> gv(3 * c.nvert), ge(6 * c.nedge);
    ASSERT_EQ(GeomVerts(m, d, gi, gv.data()), c.nvert);
    ASSERT_EQ(GeomEdges(m, d, gi, ge.data()), c.nedge);
    const mjtNum tol = MjTol(1e-12, 1e-5);
    for (int v = 0; v < c.nvert; v++) {
      EXPECT_NEAR(surface_scale(gi, &gv[3 * v]), 1, tol) << c.name << v;
    }

    // every edge joins two different corners, and every corner has an edge
    std::vector<int> degree(c.nvert, 0);
    for (int e = 0; e < c.nedge; e++) {
      int end[2] = {-1, -1};
      for (int q = 0; q < 2; q++) {
        for (int v = 0; v < c.nvert; v++) {
          if (mju_dist3(&gv[3 * v], &ge[6 * e + 3 * q]) < tol) end[q] = v;
        }
        ASSERT_GE(end[q], 0) << c.name << " edge " << e;
        degree[end[q]]++;
      }
      EXPECT_NE(end[0], end[1]) << c.name << " edge " << e;
      mjtNum mid[3];
      mju_add3(mid, &ge[6 * e], &ge[6 * e + 3]);
      mju_scl3(mid, mid, 0.5);
      EXPECT_LE(surface_scale(gi, mid), 1 + tol) << c.name << " edge " << e;
      EXPECT_GE(surface_scale(gi, mid), 1 - c.depth) << c.name << " " << e;
    }
    for (int v = 0; v < c.nvert; v++) EXPECT_GE(degree[v], 3) << c.name << v;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// corner and edge pairs of a curved geom push a cloth out of it, also a cloth
// that starts across its surface: the features it has already passed would
// push it further in, so they get no pair
TEST_F(ContinuousCollisionTest, CandidatesSkipCrossedCurvedGeomFeatures) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="bar" %s pos="0 0 %g" euler="90 0 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                spacing="0.2 0.2 1" radius="0.005" mass="0.05">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  for (const char* type : {"type=\"cylinder\" size=\"0.05 0.5\"",
                           "type=\"cylinder\" size=\"0.05 0.05\"",
                           "type=\"ellipsoid\" size=\"0.05 0.05 0.5\""}) {
    // the cloth lies in the plane z=0, and the highest line of the bar 2 mm
    // below it or 10 mm above it
    for (mjtNum top : {-0.002, 0.01}) {
      char xml[1024];
      snprintf(xml, sizeof(xml), kXml, type, top - 0.05);
      MjModelPtr m = LoadModelFromString(xml);
      ASSERT_THAT(m.get(), NotNull());
      MjDataPtr d = MakeData(m);
      mj_forward(m.get(), d.get());
      int nfv = m->flex_vertnum[0], flist[1] = {0}, fxadr[1] = {0};
      std::vector<mjtNum> x(d->flexvert_xpos, d->flexvert_xpos + 3 * nfv);
      std::vector<mjtNum> radii(nfv, m->flex_radius[0]);
      std::vector<int> fidx(nfv), pt2flex(nfv, 0);
      for (int v = 0; v < nfv; v++) fidx[v] = v;
      std::vector<mjtNum> gv(3 * 114), ge(6 * 240);
      int ngv = GeomVerts(m.get(), d.get(), 0, gv.data());
      int nge = GeomEdges(m.get(), d.get(), 0, ge.data());
      std::vector<int> gvgeom(ngv, 0), gegeom(nge, 0);
      mj_markStack(d.get());
      mjcFlexPair* cand = nullptr;
      int n = mjc_candidates(m.get(), d.get(), x.data(), gv.data(), ge.data(),
                             gvgeom.data(), gegeom.data(), ngv, nge,
                             radii.data(), 0.02, 0.02, x.data(), x.data(),
                             0.01, nfv, nfv, fidx.data(), nullptr, flist,
                             fxadr, 1, pt2flex.data(), &cand);
      EXPECT_GT(n, 0) << type << " at " << top;
      for (int c = 0; c < n; c++) {
        mjtNum normal[3], cw[4];
        int idv[4], nidx;
        mjc_pairGap(&cand[c], m.get(), d.get(), x.data(), gv.data(), ge.data(),
                    radii.data(), normal, idv, cw, &nidx, 1e30);
        for (int q = 0; q < nidx; q++) {
          EXPECT_GE(cw[q] * normal[2], -MjTol(1e-9, 1e-5))
              << type << " at " << top << ": pair " << c << " pushes down";
        }
      }
      mj_freeStack(d.get());
    }
  }
}

// the closing-bound prune stays conservative under deformation: the closest
// points of a pair can move to another region of the features during the step,
// so the bound must cover every pair of vertices, not the closest points'
// weights at the query configuration. A triangle turned a quarter turn about an
// in-plane axis through the closest point to a vertex above it leaves that
// closest point in place, so the weighted bound reads zero, and sweeps the
// triangle through the vertex
TEST_F(ContinuousCollisionTest, CandidatesCoverARotatingTriangle) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="tri" type="direct" dim="2" point="0 0 0  1 0 0  0 1 0" element="0 1 2"
                radius="0.001" mass="0.03"/>
      <flexcomp name="pt" type="direct" dim="2" point="0.3 0.3 0.05  -1.7 -1.7 3  -1.7 0.3 3"
                element="0 1 2" radius="0.001" mass="0.03"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  mj_forward(m, d);
  int nfd = m->nflex, nfv = 0;
  std::vector<int> flist(nfd), fxadr(nfd);
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  ASSERT_EQ(nfv, 6);
  std::vector<mjtNum> x(3 * nfv), dto(3 * nfv), dxw(3 * nfv), radii(nfv);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  // the triangle turns about the axis through Q = (0.3, 0.3, 0), the closest
  // point to the vertex P = (0.3, 0.3, 0.05), along (1, -1, 0): it ends
  // vertical in the plane x + y = 0.6 with P inside
  // (a literal root: MSVC has no M_SQRT1_2 without _USE_MATH_DEFINES)
  const mjtNum r2 = mju_sqrt(0.5);
  const mjtNum Q[3] = {0.3, 0.3, 0}, ax[3] = {r2, -r2, 0};
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      mju_copy3(&x[3 * pt], d->flexvert_xpos + 3 * vg);
      if (k == 0) {
        mjtNum r[3], axr[3];
        mju_sub3(r, &x[3 * pt], Q);
        mju_cross(axr, ax, r);
        mjtNum along = mju_dot3(ax, r);
        for (int c = 0; c < 3; c++)
          dto[3 * pt + c] = Q[c] + axr[c] + along * ax[c];
      } else {
        mju_copy3(&dto[3 * pt], &x[3 * pt]);
      }
      mju_sub3(&dxw[3 * pt], &dto[3 * pt], &x[3 * pt]);
      radii[pt] = m->flex_radius[k];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }
  mjtNum band = 0.003;
  mjcFlexPair* cand = nullptr;
  int ncand = mjc_candidates(
      m, d, x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0, radii.data(),
      3 * band, 3 * band, x.data(), dto.data(), band, nfv, nfv, fidx.data(),
      nullptr, flist.data(), fxadr.data(), nfd, pt2flex.data(), &cand);
  int found = 0;
  for (int c = 0; c < ncand; c++) {
    if (cand[c].type == mjcFLEX_VERT_TRI && cand[c].idx[0] == 3) found++;
  }
  EXPECT_EQ(found, 1)
      << "the vertex the triangle sweeps through is a candidate among "
      << ncand;
  std::vector<mjtNum> cgap(ncand > 0 ? ncand : 1);
  for (int c = 0; c < ncand; c++) {
    mjtNum n[3], cw[4];
    int idv[4], nidx;
    cgap[c] = mjc_pairGap(&cand[c], m, d, x.data(), nullptr, nullptr,
                          radii.data(), n, idv, cw, &nidx, 1e30);
  }
  mjtNum alpha = mjc_advance(m, d, x.data(), dxw.data(), nullptr, nullptr,
                             radii.data(), nfv, cand, ncand, cgap.data(),
                             pt2flex.data(), nullptr, nullptr);
  EXPECT_LT(alpha, 1) << "the sweep through the vertex is capped";
  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, GjkDistPositiveDistanceAndWarmstart) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="box" type="box" size="0.1 0.2 0.3" pos="0 0 0"/>
      <geom name="capsule" type="capsule" size="0.05 0.1" pos="0 0 0.6"/>
      <geom name="cylinder" type="cylinder" size="0.1 0.15" pos="0.5 0 0"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kXml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  mjCCDObj obj1, obj2;
  mjc_initCCDObj(&obj1, m, d, 0, 0);
  mjc_initCCDObj(&obj2, m, d, 1, 0);

  mjtNum x1[3], x2[3];
  mjc_center(x1, &obj1);
  mjc_center(x2, &obj2);

  // box top is at z = 0.3, capsule bottom is at z = 0.6 - (0.1 + 0.05) = 0.45
  // -> gap = 0.15
  mjtNum dist_cold = mjc_gjk(&obj1, &obj2, x1, x2, 10.0, 1e-6, 35);
  EXPECT_NEAR(dist_cold, 0.15, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(x1[2], 0.30, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(x2[2], 0.45, MjTol(1e-6, 1e-4));

  // shift capsule (and its witness point) by dz = -0.02 -> gap = 0.13, query
  // warm-started
  obj2.pos[2] -= 0.02;
  x2[2] -= 0.02;
  mjtNum dist_warm = mjc_gjk(&obj1, &obj2, x1, x2, 10.0, 1e-6, 35);
  EXPECT_NEAR(dist_warm, 0.13, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(x2[2], 0.43, MjTol(1e-6, 1e-4));

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, EllipsoidCylinderAndMeshGeomDist) {
  constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tet" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
    </asset>
    <worldbody>
      <geom name="cyl" type="cylinder" size="0.2 0.3" pos="0 0 0"/>
      <geom name="ell" type="ellipsoid" size="0.1 0.2 0.3" pos="1 0 0"/>
      <geom name="tet" type="mesh" mesh="tet" pos="-2 0 0"/>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kXml);
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  EXPECT_TRUE(mjc_GeomSupported(mjGEOM_CYLINDER));
  EXPECT_TRUE(mjc_GeomSupported(mjGEOM_ELLIPSOID));
  EXPECT_TRUE(mjc_GeomSupported(mjGEOM_MESH));

  mjtNum n[3];
  mjtNum p_cyl_top[3] = {0, 0, 0.5};
  EXPECT_NEAR(GeomDist(m, d, 0, p_cyl_top, n), 0.2, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(n[2], 1.0, MjTol(1e-5, 1e-3));

  mjtNum p_ell_side[3] = {1.25, 0, 0};
  EXPECT_NEAR(GeomDist(m, d, 1, p_ell_side, n), 0.15, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(n[0], 1.0, MjTol(1e-5, 1e-3));

  // point below the z = 0 base of the tetrahedron at (-2, 0, 0)
  mjtNum p_tet_below[3] = {-1.8, 0.2, -0.3};
  EXPECT_NEAR(GeomDist(m, d, 2, p_tet_below, n), 0.3, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(n[2], -1.0, MjTol(1e-5, 1e-3));

  // point inside the tetrahedron
  mjtNum p_tet_inside[3] = {-1.8, 0.2, 0.1};
  EXPECT_NEAR(GeomDist(m, d, 2, p_tet_inside, n), -0.1, MjTol(1e-6, 1e-4));

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, EllipsoidCenterUnitNormal) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="ellipsoid" size="0.1 0.2 0.3"/>
      <geom type="ellipsoid" size="0.1 0.2 0.3" pos="1 2 3" quat="0.5 0.5 0.5 0.5"/>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // at the center the fallback normal must remain unit length under rotation
  for (int g = 0; g < model->ngeom; g++) {
    mjtNum n[3];
    const mjtNum* center = data->geom_xpos + 3 * g;
    EXPECT_NEAR(GeomDist(model.get(), data.get(), g, center, n), -0.1,
                MjTol(1e-15, 1e-8));
    EXPECT_NEAR(mju_norm3(n), 1.0, MjTol(1e-15, 1e-7));
  }
}

TEST_F(ContinuousCollisionTest, AdvanceGeomPairFindsTimeOfImpact) {
  constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01"/>
    <default>
      <geom solref="0.1 1"/>
    </default>
    <worldbody>
      <geom name="ground" type="plane" size="2 2 0.01" pos="0 0 -1"/>
      <geom name="wall" type="box" size="0.5 0.5 0.02" pos="0 0 0"/>
      <body name="ball" pos="0 0 0.27">
        <freejoint/>
        <geom name="sphere" type="sphere" size="0.05"/>
      </body>
      <body name="box1" pos="2 0 0.5">
        <freejoint/>
        <geom name="b1" type="box" size="0.05 0.05 0.05" mass="100"/>
      </body>
      <body name="box2" pos="2 0 0.8">
        <freejoint/>
        <geom name="b2" type="box" size="0.05 0.05 0.05"/>
      </body>
      <body name="rod" pos="-2 0 -0.90">
        <freejoint/>
        <geom name="cap" type="capsule" size="0.02 0.2" quat="0.70710678 0 0.70710678 0"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kXml);
  mjData* d = mj_makeData(m);

  // initial distance is 0.27 - 0.02 - 0.05 = 0.20 m
  // downward speed -50 m/s over dt = 0.01 s -> step travel 0.50 m -> TOI around
  // 0.20 / 0.50 = 0.40
  // With dt = 0.01 and solref = (0.1, 1): k0 = 0.01, b0 = 0.2, so
  // dist = -((0.8 - t) / 0.01) * 0.50 = -50 * (0.8 - t) -> t = 0.8 + dist / 50
  d->qvel[2] = -50.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  int ncon = mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data());
  EXPECT_EQ(ncon, 1);
  EXPECT_NEAR(0.8 + con[0].dist / 50.0, 0.392, MjTol(0.02, 0.02));
  EXPECT_NEAR(con[0].pos[2], 0.22, MjTol(1e-4, 1e-4));
  EXPECT_NEAR(con[0].normal[2], 1.0, MjTol(1e-4, 1e-4));
  EXPECT_LT(con[0].dist, 0.0);

  // moving upward (+50 m/s) -> no collision
  d->qvel[2] = 50.0;
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 0);

  // grazing near-miss (skimming 1 cm above the box top at 50 m/s) -> no
  // collision
  d->qpos[0] = -0.8;
  d->qpos[2] = 0.08;
  d->qvel[0] = 50.0;
  d->qvel[2] = 0.0;
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 0);

  // plane vs. moving sphere (both g1 = plane and g2 = plane)
  mj_resetData(m, d);
  d->qpos[2] = -0.75;  // 0.20 m above ground plane at z = -1 (radius 0.05)
  d->qvel[2] = -50.0;
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 2, 0.0, con, buffer.data()), 1);
  EXPECT_NEAR(0.8 + con[0].dist / 50.0, 0.392, MjTol(0.02, 0.02));
  EXPECT_NEAR(con[0].normal[2], 1.0, MjTol(1e-4, 1e-4));
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 2, 0, 0.0, con, buffer.data()), 1);
  EXPECT_NEAR(0.8 + con[0].dist / 50.0, 0.392, MjTol(0.02, 0.02));
  EXPECT_NEAR(con[0].normal[2], -1.0, MjTol(1e-4, 1e-4));

  // two moving boxes traveling in the same direction at different speeds
  // initial distance is (0.8 - 0.05) - (0.5 + 0.05) = 0.20 m;
  // b1 moves at -10 m/s, b2 catches up at -60 m/s (relative closing 0.50 m)
  mj_resetData(m, d);
  d->qvel[8] = -10.0;
  d->qvel[14] = -60.0;
  mj_fwdPosition(m, d);
  ncon = mjc_advanceGeomPair(m, d, 3, 4, 0.0, con, buffer.data());
  EXPECT_EQ(ncon, 4);
  for (int i = 0; i < ncon; i++) {
    EXPECT_NEAR(std::abs(con[i].pos[0] - 2.0), 0.05, MjTol(1e-4, 1e-4));
    EXPECT_NEAR(std::abs(con[i].pos[1]), 0.05, MjTol(1e-4, 1e-4));
    EXPECT_NEAR(con[i].pos[2], (0.1 * 0.55 + 0.6 * 0.75) / 0.7,
                MjTol(1e-4, 1e-4));
    EXPECT_NEAR(con[i].normal[2], 1.0, MjTol(1e-4, 1e-4));
  }

  // frictionless sphere (g = 2) hitting a free box (b1, g = 3) obliquely at
  // 45 deg: pulled-back contact point lies directly beneath the sphere's t = 0
  // center (1.85, 0, 0.75)
  mj_resetData(m, d);
  d->qpos[0] = 1.85;
  d->qpos[2] = 0.75;  // 0.15 m left and 0.15 m above b1 top (2.0, 0, 0.55)
  d->qvel[0] = 30.0;
  d->qvel[2] = -30.0;
  mj_fwdPosition(m, d);
  ncon = mjc_advanceGeomPair(m, d, 3, 2, 0.0, con, buffer.data());
  ASSERT_EQ(ncon, 1);
  EXPECT_NEAR(con[0].pos[0], 1.85, MjTol(1e-4, 1e-4));
  EXPECT_NEAR(con[0].pos[2], 0.70, MjTol(1e-4, 1e-4));

  // horizontal capsule falling onto box wall -> 2 edge-face contacts
  mj_resetData(m, d);
  d->qpos[21] = 0.0;
  d->qpos[22] = 0.0;
  d->qpos[23] = 0.24;
  d->qvel[20] = -50.0;
  mj_fwdPosition(m, d);
  ncon = mjc_advanceGeomPair(m, d, 1, 5, 0.0, con, buffer.data());
  EXPECT_EQ(ncon, 2);
  for (int i = 0; i < ncon; i++) {
    EXPECT_NEAR(std::abs(con[i].pos[0]), 0.2, MjTol(1e-4, 1e-4));
    EXPECT_NEAR(con[i].pos[1], 0.0, MjTol(1e-4, 1e-4));
    EXPECT_NEAR(con[i].normal[2], 1.0, MjTol(1e-4, 1e-4));
  }

  // horizontal capsule falling onto ground plane -> 2 edge-face contacts
  mj_resetData(m, d);
  d->qvel[20] = -50.0;
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 5, 0.0, con, buffer.data()), 2);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 5, 0, 0.0, con, buffer.data()), 2);

  // rotational motion (dw != 0): horizontal capsule at z = -0.90 rotating about
  // y-axis so its +x tip swings down into the ground plane at z = -1
  mj_resetData(m, d);
  d->qvel[22] = 100.0;  // wy = 100 rad/s -> 1 rad over dt = 0.01 s
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 5, 0.0, con, buffer.data()), 1);
  EXPECT_NEAR(con[0].normal[2], 1.0, MjTol(1e-4, 1e-4));

  // line-of-sight ray occlusion: ball at (0, 0, 0.27) falling at -200 m/s
  // hits wall (g = 1, at z = 0), which occludes ground (g = 0, at z = -1)
  mj_resetData(m, d);
  d->qvel[2] = -200.0;
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 1);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 2, 0.0, con, buffer.data()), 0);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 2, 0, 0.0, con, buffer.data()), 0);

  // oblique impact at ~76 deg from normal (d0 = 0.02 m, dz = -0.05 m,
  // dx = 0.20 m) and with large spin (dw dominating sweep)
  mj_resetData(m, d);
  d->qpos[0] = -0.10;
  d->qpos[2] = 0.09;  // dist0 = 0.09 - 0.02 - 0.05 = 0.02 m above wall
  d->qvel[0] = 20.0;  // dx = 0.20 m
  d->qvel[2] = -5.0;  // dz = -0.05 m (TOI = 0.4)
  mj_fwdPosition(m, d);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 1);
  EXPECT_NEAR(0.8 + con[0].dist / 5.0, 0.392, MjTol(0.02, 0.02));
  EXPECT_NEAR(con[0].normal[2], 1.0, MjTol(1e-4, 1e-4));

  // box spinning rapidly about vertical z-axis (rot_sweep >> vn, hitting
  // 16-step cap and exercising linear extrapolation fallback)
  d->qpos[7] = -0.10;
  d->qpos[9] = 0.09;    // dist0 = 0.09 - 0.02 - 0.05 = 0.02 m above wall
  d->qvel[6] = 20.0;    // dx = 0.20 m
  d->qvel[8] = -5.0;    // dz = -0.05 m (TOI = 0.4)
  d->qvel[11] = 500.0;  // large wz spin inflating rot_sweep beyond 16-step cap
  mj_fwdPosition(m, d);
  EXPECT_GT(mjc_advanceGeomPair(m, d, 1, 3, 0.0, con, buffer.data()), 0);
  EXPECT_NEAR(0.8 + con[0].dist / 5.0, 0.392, MjTol(0.02, 0.02));
  EXPECT_NEAR(con[0].normal[2], 1.0, MjTol(1e-4, 1e-4));

  // t > 1 - b0 (signed delta < 0, dist > margin):
  // With default solref = (0.02, 1) and dt = 0.01: b0 = 1.0, k0 = 0.25,
  // rem = 1 - t - b0 = -t < 0, so dist = -delta = (t / 0.25) * 0.50 = 2 * t.
  m->geom_solref[mjNREF * 1 + 0] = 0.02;
  m->geom_solref[mjNREF * 2 + 0] = 0.02;
  mj_resetData(m, d);
  d->qvel[2] = -50.0;
  mj_fwdPosition(m, d);
  ASSERT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 1);
  EXPECT_NEAR(con[0].dist, 0.784, MjTol(0.04, 0.04));

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, HighSpeedConvexGeomsDoNotTunnelInMjStep) {
  constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <worldbody>
      <geom name="ground" type="plane" size="2 2 0.01" pos="0 0 -2"/>
      <geom name="thin_wall" type="box" size="1.0 1.0 0.02" pos="0 0 0"/>
      <body name="fast_sphere" pos="-0.4 0 0.25">
        <freejoint/>
        <geom type="sphere" size="0.04" gap="0.05" mass="1"/>
      </body>
      <body name="fast_box" pos="0 0 0.25">
        <freejoint/>
        <geom type="box" size="0.04 0.04 0.04" gap="0.20" mass="1"/>
      </body>
      <body name="fast_capsule" pos="0.4 0 0.25">
        <freejoint/>
        <geom type="capsule" size="0.03 0.02" mass="1"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kXml);
  mjData* d = mj_makeData(m);
  EXPECT_TRUE(m->opt.enableflags & mjENBL_SPECULATIVE);

  // First verify that with mjENBL_SPECULATIVE disabled, all 3 fast geoms tunnel
  // straight through z = 0
  m->opt.enableflags &= ~mjENBL_SPECULATIVE;
  mj_resetData(m, d);
  d->qvel[2] =
      -50.0;  // sphere vz = -50 m/s (0.50 m/step vs 0.04 m wall thickness)
  d->qvel[8] = -50.0;   // box vz = -50 m/s
  d->qvel[14] = -50.0;  // capsule vz = -50 m/s
  mj_step(m, d);
  EXPECT_LT(d->qpos[2], -0.20)
      << "sphere tunnels when speculative contacts are off";
  EXPECT_LT(d->qpos[9], -0.20)
      << "box tunnels when speculative contacts are off";
  EXPECT_LT(d->qpos[16], -0.20)
      << "capsule tunnels when speculative contacts are off";

  // Re-enable mjENBL_SPECULATIVE and verify all 3 fast convex geoms are caught
  // and stay above the wall under both mjINT_EULER and mjINT_DISCRETE
  m->opt.enableflags |= mjENBL_SPECULATIVE;
  for (int integrator : {mjINT_EULER, mjINT_DISCRETE}) {
    m->opt.integrator = integrator;
    mj_resetData(m, d);
    d->qvel[2] = -50.0;
    d->qvel[8] = -50.0;
    d->qvel[14] = -50.0;
    for (int step = 0; step < 5; step++) {
      mj_step(m, d);
      if (step == 0) {
        EXPECT_NEAR(d->qpos[2], 0.06, 0.02) << "sphere lands on wall";
        EXPECT_NEAR(d->qpos[9], 0.06, 0.02) << "box lands on wall";
        EXPECT_NEAR(d->qpos[16], 0.07, 0.02) << "capsule lands on wall";
      }
      EXPECT_GT(d->qpos[2], 0.02) << "sphere arrested at step " << step;
      EXPECT_GT(d->qpos[9], 0.02) << "box arrested at step " << step;
      EXPECT_GT(d->qpos[16], 0.02) << "capsule arrested at step " << step;
    }
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, SlightlyTiltedThinCardGetsFourFaceContacts) {
  constexpr char kTiltedCardXml[] = R"(
  <mujoco>
    <option timestep="0.008" gravity="0 0 0"/>
    <worldbody>
      <geom name="pad" type="box" size="0.026 0.014 0.0032" pos="0 0 0"/>
      <body name="card" pos="0 0 0.00385" euler="0.2 0 0">
        <freejoint/>
        <geom name="card_geom" type="box" size="0.032 0.047 0.00035"
              mass="0.002"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kTiltedCardXml);
  mjData* d = mj_makeData(m);
  d->qvel[2] = -2.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 1, 0.0, con, buffer.data()), 4);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, CachedStepMotionMatchesAdvanceGeomPair) {
  // The collision driver takes step motion from a per-geom cache filled in one
  // pass over the bodies, mjc_advanceGeomPair computes it for its two geoms.
  // For a geom with two moving ancestors the two sum joint velocities in a
  // different order, so their speculative contacts agree up to rounding.
  constexpr char kArmXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0">
      <flag speculative="enable"/>
    </option>
    <worldbody>
      <geom name="wall" type="box" size="0.5 0.01 0.5" pos="0 0.20 0"/>
      <body>
        <joint axis="0 0 1"/>
        <geom size="0.02" mass="1"/>
        <body pos="0.2 0 0">
          <joint axis="0 0 1"/>
          <geom size="0.02" mass="1"/>
          <body pos="0.2 0 0">
            <geom name="tip" type="box" size="0.02 0.02 0.02" mass="0.5"/>
          </body>
        </body>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kArmXml);
  mjData* d = mj_makeData(m);
  d->qvel[0] = 60.0;
  d->qvel[1] = 60.0;
  mj_fwdPosition(m, d);

  int wall = mj_name2id(m, mjOBJ_GEOM, "wall");
  int tip = mj_name2id(m, mjOBJ_GEOM, "tip");
  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  int ncon = mjc_advanceGeomPair(m, d, wall, tip, 0.0, con, buffer.data());
  ASSERT_GT(ncon, 0);

  // the driver's contacts for the pair, in order
  int nfound = 0;
  for (int i = 0; i < d->ncon; i++) {
    const mjContact& c = d->contact[i];
    if (c.geom[0] != wall || c.geom[1] != tip) {
      continue;
    }
    ASSERT_LT(nfound, ncon);
    EXPECT_NEAR(c.dist, con[nfound].dist, MjTol(1e-10, 1e-4));
    for (int k = 0; k < 3; k++) {
      EXPECT_NEAR(c.pos[k], con[nfound].pos[k], MjTol(1e-10, 1e-4));
      EXPECT_NEAR(c.frame[k], con[nfound].normal[k], MjTol(1e-10, 1e-4));
    }
    nfound++;
  }
  EXPECT_EQ(nfound, ncon);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, RayOcclusionRespectsContactExclude) {
  constexpr char kExcludeXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <geom name="wall" type="box" size="1 1 0.02" pos="0 0 0"/>
      <body name="shield" pos="0 0 0.15">
        <geom name="shield_geom" type="box" size="0.5 0.5 0.02"/>
      </body>
      <body name="ball" pos="0 0 0.30">
        <freejoint/>
        <geom name="ball_geom" type="sphere" size="0.03" mass="1"/>
      </body>
    </worldbody>
    <contact>
      <exclude body1="ball" body2="shield"/>
    </contact>
  </mujoco>)";
  mjModel* m = Load(kExcludeXml);
  mjData* d = mj_makeData(m);
  d->qvel[2] = -50.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 2, 0.0, con, buffer.data()), 1);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, RayOcclusionRespectsExplicitPair) {
  constexpr char kPairXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body name="wall1_body" mocap="true" pos="0 0 0">
        <geom name="wall1" type="box" size="1 1 0.02"
              contype="0" conaffinity="0"/>
      </body>
      <body name="wall2_body" mocap="true" pos="0 0 -0.15">
        <geom name="wall2" type="box" size="1 1 0.02"
              contype="0" conaffinity="0"/>
      </body>
      <body name="ball" pos="0 0 0.25">
        <freejoint/>
        <geom name="ball_geom" type="sphere" size="0.03"
              contype="0" conaffinity="0" mass="1"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="ball_geom" geom2="wall1"/>
      <pair geom1="ball_geom" geom2="wall2"/>
    </contact>
  </mujoco>)";
  mjModel* m = Load(kPairXml);
  mjData* d = mj_makeData(m);
  d->qvel[2] = -60.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 0, 2, 0.0, con, buffer.data()), 1);
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 0);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, RayOcclusionSkipsSameMovingWeld) {
  constexpr char kRotorXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <geom name="target_fin" type="box" pos="0.1864 0.0725 0"
            euler="0 0 -68.75" size="0.005 0.0015 0.02"/>
      <body name="rotor" pos="0 0 0">
        <joint name="spin" type="hinge" axis="0 0 1"/>
        <geom name="paddle" type="capsule" fromto="0 -0.20 0 0 0.20 0"
              size="0.003" mass="0.05"/>
        <geom name="hub" type="cylinder" pos="0 0 0" size="0.175 0.02"
              mass="0.1"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kRotorXml);
  mjData* d = mj_makeData(m);
  d->qvel[0] = -150.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  EXPECT_GE(mjc_advanceGeomPair(m, d, 0, 1, 0.0, con, buffer.data()), 1);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest,
       RayOcclusionUsesSweptTrajectoriesForOrthogonalCatch) {
  constexpr char kOrthogonalCatchXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <geom name="overhang" type="box" size="0.05 0.004 0.004"
            pos="0 -0.01 0.01"/>
      <body name="finger" pos="0 -0.02 0">
        <joint name="slide_y" type="slide" axis="0 1 0"/>
        <geom name="finger_geom" type="sphere" size="0.004" mass="0.2"/>
      </body>
      <body name="card" pos="0 0 0.02">
        <joint name="slide_z" type="slide" axis="0 0 1"/>
        <geom name="card_geom" type="box" size="0.03 0.02 0.00035" mass="0.01"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kOrthogonalCatchXml);
  mjData* d = mj_makeData(m);
  d->qvel[0] = 4.0;
  d->qvel[1] = -4.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  EXPECT_GE(mjc_advanceGeomPair(m, d, 1, 2, 0.0, con, buffer.data()), 1);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest,
       RayOcclusionIgnoresSupportingFloorWhenPlateSlidesIntoWall) {
  constexpr char kSlideXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 -9.81"/>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.01" margin="0.001"
            friction="0 0 0"/>
      <geom name="wall" type="box" size="0.02 0.5 0.2" pos="0.155 0 0"/>
      <body name="plate" pos="-0.06 0 0.0035">
        <freejoint/>
        <geom name="plate_geom" type="box" size="0.05 0.05 0.00035"
              margin="0.001" friction="0 0 0" mass="0.1"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kSlideXml);
  mjData* d = mj_makeData(m);

  // step twice under gravity so plate settles into floor's margin with vz < 0
  d->qvel[0] = 5.0;
  mj_step(m, d);
  mj_step(m, d);
  mj_fwdPosition(m, d);
  EXPECT_LT(d->qvel[2], 0.0);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));
  EXPECT_EQ(mjc_advanceGeomPair(m, d, 1, 2, 0.001, con, buffer.data()), 4);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest,
       DISABLED_ThickMovingGeomCatchesThinStationaryGeomAndCardVsMesh) {
  constexpr char kAsymmetricXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <asset>
      <mesh name="wedge"
            vertex="-0.04 -0.04 0  0.04 -0.04 0  0 0.04 0
                    -0.04 -0.04 0.02  0.04 -0.04 0.02  0 0.04 0.01"/>
    </asset>
    <worldbody>
      <geom name="stationary_card" type="box" size="0.045 0.032 0.00035"
            pos="0 0 0"/>
      <body name="moving_finger" pos="0 0 0.012">
        <freejoint/>
        <geom name="finger_pad" type="sphere" size="0.010" mass="0.2"/>
      </body>
      <geom name="wedge_geom" type="mesh" mesh="wedge" pos="0.3 0 0.02"/>
      <body name="fast_card" pos="0.3 0 0.045">
        <freejoint/>
        <geom name="fast_card_geom" type="box" size="0.03 0.02 0.00035"
              mass="0.005"/>
      </body>
    </worldbody>
  </mujoco>)";
  mjModel* m = Load(kAsymmetricXml);
  mjData* d = mj_makeData(m);
  d->qvel[2] = -0.8;
  d->qvel[8] = -4.0;
  mj_step1(m, d);
  EXPECT_GE(d->ncon, 2)
      << "both thick-finger-vs-thin-card and fast-card-vs-mesh must be caught";
  mj_step2(m, d);
  EXPECT_GT(d->qpos[2], 0.008)
      << "moving finger arrested above stationary 0.7 mm card";
  EXPECT_GT(d->qpos[9], 0.010)
      << "fast 0.7 mm card arrested above convex mesh wedge";

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, ArenaExhaustionIPC) {
  auto make_xml = [](const std::string& size_tag) {
    return R"(
    <mujoco>
      )" + size_tag +
           R"(
      <option timestep="0.01">
        <flag multiccd="enable"/>
      </option>
      <worldbody>
        <flexcomp name="f1" type="grid" count="5 5 1" spacing="0.05 0.05 0.05"
                  dim="2" mass="1" pos="0 0 0.05"/>
        <flexcomp name="f2" type="grid" count="5 5 1" spacing="0.05 0.05 0.05"
                  dim="2" mass="1" pos="0 0 0.06"/>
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
  mj_kinematics(m_full.get(), d_full.get());
  mj_flex(m_full.get(), d_full.get());

  std::string tight_xml = make_xml("<size memory=\"16K\"/>");
  MjModelPtr m = LoadModelFromString(tight_xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());
  mj_kinematics(m.get(), d.get());
  mj_flex(m.get(), d.get());

  int nfd = m->nflex;
  int flist[2], fxadr[2], nfv = 0;
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x(3 * nfv), radii(nfv);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      radii[pt] = m->flex_radius[k];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }

  mjcFlexPair* cand_full = nullptr;
  int nfull = mjc_candidates(
      m_full.get(), d_full.get(), x.data(), nullptr, nullptr, nullptr, nullptr,
      0, 0, radii.data(), 0.2, 0.2, x.data(), x.data(), 0.1, nfv, nfv,
      fidx.data(), nullptr, flist, fxadr, nfd, pt2flex.data(), &cand_full);
  ASSERT_GT(nfull, 100);
  EXPECT_EQ(d_full->warning[mjWARN_CONTACTFULL].number, 0);

  mock_warning_handler.ExpectWarnings("IPC: arena full after");
  mock_warning_handler.ExpectWarnings("Too many contacts");
  mjcFlexPair* cand = nullptr;
  int npart = mjc_candidates(m.get(), d.get(), x.data(), nullptr, nullptr,
                             nullptr, nullptr, 0, 0, radii.data(), 0.2, 0.2,
                             x.data(), x.data(), 0.1, nfv, nfv, fidx.data(),
                             nullptr, flist, fxadr, nfd, pt2flex.data(), &cand);

  EXPECT_GT(npart, 0);
  EXPECT_LT(npart, nfull);
  EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_EQ(d->warning[mjWARN_CONTACTFULL].lastinfo, npart + 1);
}

TEST_F(ContinuousCollisionTest, ArenaExhaustionIPCMergeActiveSet) {
  constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG"
            iterations="5" gravity="0 0 0"/>
    <size memory="220K"/>
    <worldbody>
      <geom type="plane" pos="0 0 0.08" size="1 1 0.01"/>
      <flexcomp name="s1" type="grid" dim="2" count="6 6 1"
                spacing="0.02 0.02 0.02" pos="0 0 0.05"
                radius="0.004" mass="0.1">
        <contact ipc="true" selfcollide="none"/>
      </flexcomp>
      <flexcomp name="s2" type="grid" dim="2" count="6 6 1"
                spacing="0.02 0.02 0.02" pos="0 0 0.085"
                radius="0.004" mass="0.1">
        <contact ipc="true" selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  // mark s2 vertices at the active-set age limit so ipc_mergeActiveSet evicts
  // their initial plane pairs in place when amerge allocation fails
  for (int v = m->flex_vertadr[1]; v < m->nflexvert; v++) {
    d->flexvert_conage[v] = 25;
  }

  mock_warning_handler.ExpectWarnings("Too many contacts");
  mj_step(m.get(), d.get());

  EXPECT_GE(d->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_GT(d->warning[mjWARN_CONTACTFULL].lastinfo, 1000);
  EXPECT_GT(d->flexvert_conage[m->nflexvert - 1], 25);
}

TEST_F(ContinuousCollisionTest, WitnessTransportPreservesToiAndMulticontact) {
  constexpr char kTransportXml[] = R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <asset>
      <mesh name="octa"
            vertex=" 0.06  0.00  0.00  -0.06  0.00  0.00
                     0.00  0.06  0.00   0.00 -0.06  0.00
                     0.00  0.00  0.06   0.00  0.00 -0.06
                     0.04  0.04  0.02  -0.04  0.04  0.02
                     0.04 -0.04  0.02  -0.04 -0.04  0.02"/>
    </asset>
    <worldbody>
      <geom name="floor_box" type="box" size="1.0 1.0 0.02" pos="0 0 0"/>
      <body name="moving_box" pos="0 0 0.12">
        <freejoint/>
        <geom name="box_geom" type="box" size="0.05 0.05 0.02" mass="0.5"/>
      </body>
      <body name="moving_cap" pos="0.5 0 0.12">
        <freejoint/>
        <geom name="cap_geom" type="capsule" size="0.02 0.04"
              euler="0 90 0" mass="0.5"/>
      </body>
      <geom name="target_ell" type="ellipsoid" size="0.08 0.05 0.03"
            pos="-3.0 0 0"/>
      <body name="moving_ell" pos="-3.0 0 0.10" euler="15 -10 25">
        <freejoint/>
        <geom name="ell_geom" type="ellipsoid" size="0.03 0.06 0.02"
              mass="0.5"/>
      </body>
      <geom name="target_mesh" type="mesh" mesh="octa" pos="3.0 0 0"/>
      <body name="moving_mesh" pos="3.0 0 0.18" euler="10 20 -15">
        <freejoint/>
        <geom name="mesh_geom" type="mesh" mesh="octa" mass="0.5"/>
      </body>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(kTransportXml);
  mjData* d = mj_makeData(m);

  // Set downward linear velocity + angular spin on all 4 moving bodies
  d->qvel[2] = -25.0;
  d->qvel[5] = 8.0;
  d->qvel[8] = -25.0;
  d->qvel[11] = 10.0;
  d->qvel[14] = -25.0;
  d->qvel[15] = 6.0;
  d->qvel[20] = -25.0;
  d->qvel[22] = 8.0;
  mj_fwdPosition(m, d);

  mjPreContact con[4];
  std::vector<char> buffer(mjc_ccdSize(m->npolygonmax, m->nmeshdegmax, 0));

  int g_floor = mj_name2id(m, mjOBJ_GEOM, "floor_box");
  int g_box = mj_name2id(m, mjOBJ_GEOM, "box_geom");
  int g_cap = mj_name2id(m, mjOBJ_GEOM, "cap_geom");
  int g_target_ell = mj_name2id(m, mjOBJ_GEOM, "target_ell");
  int g_ell = mj_name2id(m, mjOBJ_GEOM, "ell_geom");
  int g_target_mesh = mj_name2id(m, mjOBJ_GEOM, "target_mesh");
  int g_mesh = mj_name2id(m, mjOBJ_GEOM, "mesh_geom");

  // 1. Box vs floor_box recovers all 4 face contacts with witness transport
  int ncon_box =
      mjc_advanceGeomPair(m, d, g_floor, g_box, 0.0, con, buffer.data());
  EXPECT_EQ(ncon_box, 4);

  // 2. Capsule (inflated line core r > 0) vs floor_box recovers 2 line contacts
  int ncon_cap =
      mjc_advanceGeomPair(m, d, g_floor, g_cap, 0.0, con, buffer.data());
  EXPECT_EQ(ncon_cap, 2);

  // 3. Ellipsoid vs ellipsoid under converged reference and default (35)
  //    ccd_iterations
  mjPreContact con_ref[4], con_full[4];
  mjtNum orig_tol = m->opt.ccd_tolerance;
  m->opt.ccd_iterations = 100;
  m->opt.ccd_tolerance = 1e-10;
  int ncon_ell_ref = mjc_advanceGeomPair(m, d, g_target_ell, g_ell, 0.0,
                                         con_ref, buffer.data());
  EXPECT_EQ(ncon_ell_ref, 1);

  m->opt.ccd_tolerance = orig_tol;
  m->opt.ccd_iterations = 35;
  int ncon_ell_full = mjc_advanceGeomPair(m, d, g_target_ell, g_ell, 0.0,
                                          con_full, buffer.data());
  EXPECT_EQ(ncon_ell_full, 1);
  if (ncon_ell_full == 1 && ncon_ell_ref == 1) {
    EXPECT_NEAR(con_full[0].dist, con_ref[0].dist, MjTol(1e-5, 1e-3));
  }

  // 4. Convex mesh vs convex mesh with meshindex persistence + witness
  // transport matches converged reference
  m->opt.ccd_iterations = 100;
  m->opt.ccd_tolerance = 1e-10;
  int ncon_mesh_ref = mjc_advanceGeomPair(m, d, g_target_mesh, g_mesh, 0.0,
                                          con_ref, buffer.data());
  EXPECT_GE(ncon_mesh_ref, 1);

  m->opt.ccd_tolerance = orig_tol;
  m->opt.ccd_iterations = 35;
  int ncon_mesh =
      mjc_advanceGeomPair(m, d, g_target_mesh, g_mesh, 0.0, con, buffer.data());
  EXPECT_EQ(ncon_mesh, ncon_mesh_ref);
  if (ncon_mesh >= 1 && ncon_mesh_ref >= 1) {
    EXPECT_NEAR(con[0].dist, con_ref[0].dist, MjTol(1e-5, 1e-3));
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Static-vs-static flex pairs and static-flex-vs-static-geom pairs emit zero
// candidates; making one flex dynamic restores both its flex-flex and
// flex-geom candidates without emitting candidates for the remaining static
// flex against static geoms.
TEST_F(ContinuousCollisionTest, CandidatesSkipStaticFlexes) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.01" pos="0 0 0"/>
      <geom name="box" type="box" size="0.03 0.03 0.002" pos="0.02 0.02 0.002"/>
      <flexcomp name="lower" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 1" radius="0.005" mass="0.05"
                pos="0 0 0.006"/>
      <flexcomp name="upper" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 1" radius="0.005" mass="0.05"
                pos="0 0 0.008"/>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nfd = m->nflex;
  ASSERT_EQ(nfd, 2);
  int flist[2], fxadr[2], nfv = 0;
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x(3 * nfv), radii(nfv);
  std::vector<int> fidx(nfv, -1), pt2flex(nfv);
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      radii[pt] = m->flex_radius[k];
      pt2flex[pt] = k;
    }
  }
  int box = mj_name2id(m.get(), mjOBJ_GEOM, "box");
  mjtNum gv[8 * 3], ge[12 * 6];
  int ngv = GeomVerts(m.get(), d.get(), box, gv);
  int nge = GeomEdges(m.get(), d.get(), box, ge);
  std::vector<int> gvgeom(ngv, box), gegeom(nge, box);

  mjtNum band = 0.005;
  mjcFlexPair* cand = nullptr;
  // Both flexes static: zero flex-flex and zero flex-geom candidates.
  int ncand_static = mjc_candidates(
      m.get(), d.get(), x.data(), gv, ge, gvgeom.data(), gegeom.data(), ngv,
      nge, radii.data(), 3 * band, band, x.data(), x.data(), band, nfv, nfv,
      fidx.data(), nullptr, flist, fxadr, nfd, pt2flex.data(), &cand);
  EXPECT_EQ(ncand_static, 0);

  // Make lower (flex 0) dynamic while upper (flex 1) remains static.
  for (int v = 0; v < m->flex_vertnum[0]; v++) fidx[fxadr[0] + v] = v;
  int ncand_mixed = mjc_candidates(
      m.get(), d.get(), x.data(), gv, ge, gvgeom.data(), gegeom.data(), ngv,
      nge, radii.data(), 3 * band, band, x.data(), x.data(), band, nfv, nfv,
      fidx.data(), nullptr, flist, fxadr, nfd, pt2flex.data(), &cand);
  EXPECT_GT(ncand_mixed, 0);
  int n_flex_flex = 0, n_flex0_geom = 0, n_flex1_geom = 0;
  for (int c = 0; c < ncand_mixed; c++) {
    if (cand[c].type <= mjcFLEX_EDGE_EDGE) {
      n_flex_flex++;
    } else {
      int v0 =
          cand[c].type == mjcFLEX_VERT_GEOM ? cand[c].idx[0] : cand[c].idx[1];
      if (pt2flex[v0] == 0) {
        n_flex0_geom++;
      } else {
        n_flex1_geom++;
      }
    }
  }
  EXPECT_GT(n_flex_flex, 0);
  EXPECT_GT(n_flex0_geom, 0);
  EXPECT_EQ(n_flex1_geom, 0);
}

// Per-step mjcCandTopo builds dim-3 boundary surface tables lazily on first
// overlap and produces the exact same candidate list as standalone
// mjc_candidates across separated, swept, and perturbed queries.
TEST_F(ContinuousCollisionTest, CandidatesTopoMatchesStandaloneLazyDim3Surf) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.01" pos="0 0 0"/>
      <flexcomp name="b1" type="grid" dim="3" count="3 3 3"
                spacing="0.04 0.04 0.04" radius="0.005" mass="0.2"
                pos="0 0 0.20">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="b2" type="grid" dim="3" count="3 3 3"
                spacing="0.04 0.04 0.04" radius="0.005" mass="0.2"
                pos="0 0 0.60">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nfd = m->nflex;
  ASSERT_EQ(nfd, 2);
  int flist[2], fxadr[2], nfv = 0;
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x0(3 * nfv), radii(nfv);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) x0[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      radii[pt] = m->flex_radius[k];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }
  mjtNum band = 0.005;

  size_t pstack0 = d->pstack;
  mj_markStack(d.get());
  mjcCandTopo topo;
  mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr, flist,
                   fxadr, nfd);
  EXPECT_EQ(topo.surf[0].built, 0);
  EXPECT_EQ(topo.surf[1].built, 0);

  auto verify_match = [&](const std::vector<mjtNum>& qx,
                          const std::vector<mjtNum>& dto, int expect_nonzero) {
    mjcFlexPair* c_topo = nullptr;
    int n_topo = mjc_candidatesTopo(
        m.get(), d.get(), qx.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
        radii.data(), 3 * band, band, qx.data(), dto.data(), band, nfv, nfv,
        fidx.data(), nullptr, flist, fxadr, nfd, pt2flex.data(), &topo,
        &c_topo);
    std::vector<mjcFlexPair> got(c_topo, c_topo + n_topo);

    mjcFlexPair* c_ref = nullptr;
    int n_ref = mjc_candidates(
        m.get(), d.get(), qx.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
        radii.data(), 3 * band, band, qx.data(), dto.data(), band, nfv, nfv,
        fidx.data(), nullptr, flist, fxadr, nfd, pt2flex.data(), &c_ref);
    ASSERT_EQ(n_topo, n_ref);
    if (expect_nonzero) {
      EXPECT_GT(n_topo, 0);
    } else {
      EXPECT_EQ(n_topo, 0);
    }
    for (int i = 0; i < n_topo; i++) {
      EXPECT_EQ(got[i].type, c_ref[i].type) << "at " << i;
      EXPECT_EQ(got[i].g, c_ref[i].g) << "at " << i;
      for (int q = 0; q < 4; q++) {
        EXPECT_EQ(got[i].idx[q], c_ref[i].idx[q]) << "at " << i << "," << q;
      }
    }
  };

  // 1) Separated at rest: dim-3 surface tables remain lazily unbuilt.
  verify_match(x0, x0, /*expect_nonzero=*/0);
  EXPECT_EQ(topo.surf[0].built, 0);
  EXPECT_EQ(topo.surf[1].built, 0);

  // 2) Sweep upper block down through lower block: lazily builds both tables.
  std::vector<mjtNum> dto = x0;
  for (int v = 0; v < m->flex_vertnum[1]; v++) {
    dto[3 * (fxadr[1] + v) + 2] -= 0.45;
  }
  verify_match(x0, dto, /*expect_nonzero=*/1);
  EXPECT_EQ(topo.surf[0].built, 1);
  EXPECT_EQ(topo.surf[1].built, 1);

  // 3) Perturbed query position (nonzero fstale) reusing already-built tables.
  std::vector<mjtNum> x1 = x0;
  for (int v = 0; v < m->flex_vertnum[1]; v++) {
    x1[3 * (fxadr[1] + v) + 2] -= 0.315;
  }
  verify_match(x1, x1, /*expect_nonzero=*/1);

  mj_freeStack(d.get());
  EXPECT_EQ(d->pstack, pstack0);
}

// Register a stateless analytic sphere plugin SDF: phi(p) = scale * (|p| - r).
static void RegisterScaledSphereSdfPlugin(const char* name, mjtNum radius,
                                          mjtNum scale) {
  if (mjp_getPlugin(name, nullptr) != nullptr) {
    return;
  }
  // Store radius/scale in static slots indexed by name.
  struct Params {
    const char* name;
    mjtNum radius;
    mjtNum scale;
  };
  static Params kSlots[2];
  static int kCount = 0;
  ASSERT_LT(kCount, 2);
  int slot = kCount++;
  kSlots[slot] = {name, radius, scale};

  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = name;
  plugin.capabilityflags |= mjPLUGIN_SDF;
  plugin.nstate = +[](const mjModel*, int) { return 0; };
  plugin.init = +[](const mjModel* m, mjData* d, int instance) {
    const mjpPlugin* p = mjp_getPluginAtSlot(m->plugin[instance]);
    for (int i = 0; i < kCount; i++) {
      if (strcmp(p->name, kSlots[i].name) == 0) {
        d->plugin_data[instance] = static_cast<uintptr_t>(i);
        return 0;
      }
    }
    return -1;
  };
  plugin.destroy = +[](mjData*, int) {};
  plugin.reset = +[](const mjModel*, mjtNum*, void*, int) {};
  plugin.compute = +[](const mjModel*, mjData*, int, int) {};
  plugin.sdf_distance = +[](const mjtNum p[3], const mjData* d, int instance) {
    const Params& pr = kSlots[static_cast<int>(d->plugin_data[instance])];
    return pr.scale * (mju_norm3(p) - pr.radius);
  };
  plugin.sdf_gradient =
      +[](mjtNum g[3], const mjtNum p[3], const mjData* d, int instance) {
        const Params& pr = kSlots[static_cast<int>(d->plugin_data[instance])];
        mjtNum r = mju_norm3(p);
        if (r > mjMINVAL) {
          mju_scl3(g, p, pr.scale / r);
        } else {
          mju_zero3(g);
        }
      };
  if (slot == 0) {
    plugin.sdf_staticdistance = +[](const mjtNum p[3], const mjtNum*) {
      return kSlots[0].scale * (mju_norm3(p) - kSlots[0].radius);
    };
    plugin.sdf_aabb = +[](mjtNum aabb[6], const mjtNum*) {
      aabb[0] = aabb[1] = aabb[2] = 0;
      aabb[3] = aabb[4] = aabb[5] = kSlots[0].radius;
    };
  } else {
    plugin.sdf_staticdistance = +[](const mjtNum p[3], const mjtNum*) {
      return kSlots[1].scale * (mju_norm3(p) - kSlots[1].radius);
    };
    plugin.sdf_aabb = +[](mjtNum aabb[6], const mjtNum*) {
      aabb[0] = aabb[1] = aabb[2] = 0;
      aabb[3] = aabb[4] = aabb[5] = kSlots[1].radius;
    };
  }
  plugin.sdf_attribute = +[](mjtNum[], const char*[], const char*[]) {};
  mjp_registerPlugin(&plugin);
}

TEST_F(ContinuousCollisionTest, SdfGeomDistAndOwnership) {
  RegisterScaledSphereSdfPlugin("mujoco.test.unit_sphere_sdf", 0.25, 1.0);
  EXPECT_TRUE(mjc_GeomSupported(mjGEOM_SDF));

  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <extension>
      <plugin plugin="mujoco.test.unit_sphere_sdf">
        <instance name="sph"/>
      </plugin>
    </extension>
    <asset>
      <mesh name="cube" vertex="-0.2 -0.2 -0.2  0.2 -0.2 -0.2
                                -0.2  0.2 -0.2  0.2  0.2 -0.2
                                -0.2 -0.2  0.2  0.2 -0.2  0.2
                                -0.2  0.2  0.2  0.2  0.2  0.2"/>
      <mesh name="sph_mesh"><plugin instance="sph"/></mesh>
    </asset>
    <worldbody>
      <geom name="mesh_sdf" type="sdf" mesh="cube" pos="1 0 0" euler="0 0 90"/>
      <geom name="plugin_sdf" type="sdf" mesh="sph_mesh" pos="-1 0 0">
        <plugin instance="sph"/>
      </geom>
      <body name="dyn" pos="0 2 0">
        <freejoint/>
        <geom name="dyn_sdf" type="sdf" mesh="cube" mass="1"/>
      </body>
      <flexcomp name="rod" type="grid" dim="1" count="3 1 1" spacing=".05 1 1"
                radius=".005" pos="0 -2 0.5">
        <contact ipc="true"/>
      </flexcomp>
      <flexcomp name="sheet" type="grid" dim="2" count="3 3 1"
                spacing=".05 .05 1" radius=".005" pos="0 -2 1.0">
        <contact ipc="true"/>
      </flexcomp>
      <flexcomp name="solid" type="grid" dim="3" dof="trilinear" count="2 2 2"
                spacing=".05 .05 .05" radius=".005" pos="0 -2 1.5">
        <contact ipc="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  int g_mesh = mj_name2id(m, mjOBJ_GEOM, "mesh_sdf");
  int g_plug = mj_name2id(m, mjOBJ_GEOM, "plugin_sdf");
  int g_dyn = mj_name2id(m, mjOBJ_GEOM, "dyn_sdf");
  int f_rod = mj_name2id(m, mjOBJ_FLEX, "rod");
  int f_sheet = mj_name2id(m, mjOBJ_FLEX, "sheet");
  int f_solid = mj_name2id(m, mjOBJ_FLEX, "solid");

  // IPC owns static SDF for dim 2 and dim 3, not dim 1 or dynamic SDF.
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_rod, g_mesh), 0);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_sheet, g_mesh), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_solid, g_mesh), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_sheet, g_plug), 1);
  EXPECT_EQ(mjc_ipcOwnsFlexGeom(m, f_sheet, g_dyn), 0);

  // Mesh octree SDF: exterior, interior, distmax culling, null normal, null d.
  mjtNum n[3];
  mjtNum p_ext[3] = {1.35, 0, 0};
  mjtNum d_ext = GeomDist(m, d, g_mesh, p_ext, n);
  EXPECT_NEAR(d_ext, 0.15, MjTol(1e-3, 2e-3));
  EXPECT_NEAR(n[0], 1.0, MjTol(1e-2, 2e-2));
  EXPECT_NEAR(mju_norm3(n), 1.0, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(mjc_GeomDist(m, nullptr, g_mesh, d->geom_xpos + 3 * g_mesh,
                           d->geom_xmat + 9 * g_mesh, p_ext, nullptr, 1e30),
              d_ext, MjTol(1e-6, 1e-4));
  EXPECT_GT(mjc_GeomDist(m, d, g_mesh, d->geom_xpos + 3 * g_mesh,
                         d->geom_xmat + 9 * g_mesh, p_ext, n, 0.05),
            1e29);

  mjtNum p_in[3] = {1.10, 0, 0};
  mjtNum d_in = GeomDist(m, d, g_mesh, p_in, n);
  EXPECT_NEAR(d_in, -0.10, MjTol(1e-3, 2e-3));
  EXPECT_NEAR(n[0], 1.0, MjTol(1e-2, 2e-2));

  // Plugin SDF: exterior, interior, center fallback normal, null d safety.
  mjtNum p_plug_ext[3] = {-1.0, 0.40, 0.0};
  EXPECT_NEAR(GeomDist(m, d, g_plug, p_plug_ext, n), 0.15, MjTol(1e-6, 1e-4));
  EXPECT_NEAR(n[1], 1.0, MjTol(1e-6, 1e-4));
  EXPECT_GT(mjc_GeomDist(m, d, g_plug, d->geom_xpos + 3 * g_plug,
                         d->geom_xmat + 9 * g_plug, p_plug_ext, n, 0.05),
            1e29);
  EXPECT_GT(mjc_GeomDist(m, nullptr, g_plug, d->geom_xpos + 3 * g_plug,
                         d->geom_xmat + 9 * g_plug, p_plug_ext, n, 1e30),
            1e29);

  mjtNum p_plug_center[3] = {-1.0, 0.0, 0.0};
  EXPECT_NEAR(GeomDist(m, d, g_plug, p_plug_center, n), -0.25,
              MjTol(1e-6, 1e-4));
  EXPECT_NEAR(mju_norm3(n), 1.0, MjTol(1e-6, 1e-4));

  // Rigid-body speculative advancement rejects SDF pairs cleanly.
  mjPreContact con[4];
  EXPECT_EQ(mjc_advanceGeomPair(m, d, g_dyn, g_mesh, 0.01, con, nullptr), 0);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, SpeculativeRigidCcdSkipsSdfInOcclusionCheck) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01"><flag speculative="enable"/></option>
    <asset>
      <mesh name="cube" vertex="-0.1 -0.1 -0.1  0.1 -0.1 -0.1
                                -0.1  0.1 -0.1  0.1  0.1 -0.1
                                -0.1 -0.1  0.1  0.1 -0.1  0.1
                                -0.1  0.1  0.1  0.1  0.1  0.1"/>
    </asset>
    <worldbody>
      <body name="ball" pos="0 0 0">
        <freejoint/>
        <geom name="ball" type="sphere" size="0.05" mass="1"/>
      </body>
      <geom name="mid_sdf" type="sdf" mesh="cube" pos="0.4 0 0"/>
      <geom name="wall" type="box" size="0.05 0.5 0.5" pos="0.8 0 0"/>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  d->qvel[0] = 100.0;  // sweeps ball past mid_sdf and into wall in one step
  mj_forward(m, d);

  int g_ball = mj_name2id(m, mjOBJ_GEOM, "ball");
  int g_wall = mj_name2id(m, mjOBJ_GEOM, "wall");
  mjPreContact con[4];
  int ncon = mjc_advanceGeomPair(m, d, g_ball, g_wall, 0.0, con, nullptr);
  EXPECT_GT(ncon, 0);

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, SdfAdvanceNonUnitGradientNoTunneling) {
  // Non-unit-gradient plugin SDF: phi(p) = 5 * (|p| - 0.2), |grad phi| = 5.
  RegisterScaledSphereSdfPlugin("mujoco.test.scaled_sphere_sdf", 0.20, 5.0);
  static constexpr char kXml[] = R"(
  <mujoco>
    <extension>
      <plugin plugin="mujoco.test.scaled_sphere_sdf">
        <instance name="sph"/>
      </plugin>
    </extension>
    <asset>
      <mesh name="sph_mesh"><plugin instance="sph"/></mesh>
    </asset>
    <worldbody>
      <geom name="sdf" type="sdf" mesh="sph_mesh" pos="0 0 0">
        <plugin instance="sph"/>
      </geom>
    </worldbody>
  </mujoco>)";

  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  int gi = mj_name2id(m, mjOBJ_GEOM, "sdf");
  mjtNum x[3] = {0.30, 0.0, 0.0};
  mjtNum n[3];
  mjtNum g0 = GeomDist(m, d, gi, x, n);
  ASSERT_NEAR(g0, 0.50, MjTol(1e-6, 1e-4));

  mjcFlexPair pair = {mjcFLEX_VERT_GEOM, {0, 0, 0, 0}, gi};
  mjtNum rad = 0.0;
  int pt2flex = 0;

  // 1) Step where 2 * |dx| = 0.30 <= 0.8 * g0 = 0.40, yet x + dx = 0.15 is
  // inside the sphere (g(1) = -0.25): early-out must catch this and backtrack.
  mjtNum dx_early[3] = {-0.15, 0.0, 0.0};
  int appr = 0;
  mjtNum toi = 1.0;
  mjtNum alpha1 = mjc_advance(m, d, x, dx_early, nullptr, nullptr, &rad, 1,
                              &pair, 1, &g0, &pt2flex, &appr, &toi);
  EXPECT_EQ(appr, 1);
  EXPECT_GT(alpha1, 0.0);
  EXPECT_LT(alpha1, 1.0);
  mjtNum x1[3] = {x[0] + alpha1 * dx_early[0], 0.0, 0.0};
  EXPECT_GT(GeomDist(m, d, gi, x1, n), 0.0);

  // 2) Larger step where 2 * |dx| = 0.60 > 0.8 * g0: exercises loop backtrack.
  mjtNum dx_loop[3] = {-0.30, 0.0, 0.0};
  mjtNum alpha2 = mjc_advance(m, d, x, dx_loop, nullptr, nullptr, &rad, 1,
                              &pair, 1, &g0, &pt2flex, &appr, &toi);
  EXPECT_EQ(appr, 1);
  EXPECT_GT(alpha2, 0.0);
  EXPECT_LT(alpha2, 1.0);
  mjtNum x2[3] = {x[0] + alpha2 * dx_loop[0], 0.0, 0.0};
  EXPECT_GT(GeomDist(m, d, gi, x2, n), 0.0);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Canonical candidate key independent of geom feature buffer ordering (replaces
// idx[0] with the referenced corner/edge coordinates for feature-backed pairs).
struct CandPairKey {
  int type;
  int g;
  std::array<int, 4> idx;
  std::array<mjtNum, 6> feat;
  bool operator==(const CandPairKey& o) const {
    return type == o.type && g == o.g && idx == o.idx && feat == o.feat;
  }
  bool operator<(const CandPairKey& o) const {
    if (type != o.type) return type < o.type;
    if (g != o.g) return g < o.g;
    if (idx != o.idx) return idx < o.idx;
    return feat < o.feat;
  }
};

std::vector<CandPairKey> SortedCandKeys(const mjcFlexPair* pairs, int n,
                                        const mjtNum* gv, const mjtNum* ge) {
  std::vector<CandPairKey> keys;
  keys.reserve(n);
  for (int i = 0; i < n; i++) {
    const mjcFlexPair& p = pairs[i];
    CandPairKey k{static_cast<int>(p.type),
                  p.g,
                  {p.idx[0], p.idx[1], p.idx[2], p.idx[3]},
                  {0, 0, 0, 0, 0, 0}};
    if (p.type == mjcGEOM_CORNER_TRI || p.type == mjcGEOM_CORNER_EDGE) {
      k.idx[0] = 0;
      for (int c = 0; c < 3; c++) k.feat[c] = gv[3 * p.idx[0] + c];
    } else if (p.type == mjcGEOM_EDGE_EDGE) {
      k.idx[0] = 0;
      for (int c = 0; c < 6; c++) k.feat[c] = ge[6 * p.idx[0] + c];
    }
    keys.push_back(k);
  }
  std::sort(keys.begin(), keys.end());
  return keys;
}

// Lazy static-geom extraction appends newly overlapping geoms without moving
// previously extracted feature indices, while still emitting candidates in the
// exact ascending geom-id order of eager mjc_candidates (even when a smaller
// geom id enters on a later widened call).
TEST_F(ContinuousCollisionTest, CandidatesTopoLazyGeomExpansionAndOrder) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.01" pos="0 0 -0.5"/>
      <geom name="box_lo" type="box" size="0.03 0.03 0.03" pos="0 0 0.20"
            euler="10 20 30"/>
      <geom name="box_mask" type="box" size="0.03 0.03 0.03" pos="0 0 0.0"
            contype="2" conaffinity="2"/>
      <body name="welded" pos="0 0 0">
        <geom name="box_hi" type="box" size="0.03 0.03 0.03" euler="15 -25 5"/>
      </body>
      <geom name="box_far" type="box" size="0.03 0.03 0.03" pos="5 5 5"/>
      <body name="dyn" pos="0 0 0.03">
        <freejoint/>
        <geom name="box_dyn" type="box" size="0.02 0.02 0.02" mass="0.1"/>
      </body>
      <flexcomp name="sheet" type="grid" dim="2" count="2 2 1"
                spacing="0.04 0.04 0.01" radius="0.005" mass="0.1"
                pos="0 0 0.04">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int gi_lo = mj_name2id(m.get(), mjOBJ_GEOM, "box_lo");
  int gi_mask = mj_name2id(m.get(), mjOBJ_GEOM, "box_mask");
  int gi_hi = mj_name2id(m.get(), mjOBJ_GEOM, "box_hi");
  int gi_far = mj_name2id(m.get(), mjOBJ_GEOM, "box_far");
  int gi_dyn = mj_name2id(m.get(), mjOBJ_GEOM, "box_dyn");
  ASSERT_LT(gi_lo, gi_hi);

  int flist[1] = {0}, fxadr[1] = {0}, nfv = m->flex_vertnum[0];
  std::vector<mjtNum> x0(3 * nfv), radii(nfv, m->flex_radius[0]);
  std::vector<int> fidx(nfv), pt2flex(nfv, 0);
  for (int v = 0; v < nfv; v++) {
    for (int c = 0; c < 3; c++) x0[3 * v + c] = d->flexvert_xpos[3 * v + c];
    fidx[v] = v;
  }

  // Eagerly extract all static collidable geoms for reference parity.
  std::vector<mjtNum> gv_ref(3 * 64), ge_ref(6 * 96);
  std::vector<int> gvg_ref, geg_ref;
  int ngv_ref = 0, nge_ref = 0;
  for (int gi = 0; gi < m->ngeom; gi++) {
    if (m->body_weldid[m->geom_bodyid[gi]] != 0) continue;
    int nv = GeomVerts(m.get(), d.get(), gi, gv_ref.data() + 3 * ngv_ref);
    int ne = GeomEdges(m.get(), d.get(), gi, ge_ref.data() + 6 * nge_ref);
    for (int i = 0; i < nv; i++) gvg_ref.push_back(gi);
    for (int i = 0; i < ne; i++) geg_ref.push_back(gi);
    ngv_ref += nv;
    nge_ref += ne;
  }
  std::vector<mjtNum> gv_lazy(3 * 64, 0), ge_lazy(6 * 96, 0);
  std::vector<int> gvg_lazy(64, -1), geg_lazy(96, -1);

  auto find_sg = [](const mjcCandTopo& topo, int gi) {
    for (int s = 0; s < topo.nsg; s++) {
      if (topo.sg_id[s] == gi) return s;
    }
    return -1;
  };
  auto check_parity = [&](const std::vector<mjtNum>& dto, mjtNum thresh_g,
                          const mjcFlexPair* got, int ngot) {
    mjcFlexPair* ref = nullptr;
    int nref = mjc_candidates(
        m.get(), d.get(), x0.data(), gv_ref.data(), ge_ref.data(),
        gvg_ref.data(), geg_ref.data(), ngv_ref, nge_ref, radii.data(), 0.03,
        thresh_g, x0.data(), dto.data(), 0.01, nfv, nfv, fidx.data(), nullptr,
        flist, fxadr, 1, pt2flex.data(), &ref);
    ASSERT_EQ(ngot, nref);
    for (int i = 0; i < ngot; i++) {
      ASSERT_EQ(got[i].type, ref[i].type) << "at " << i;
      ASSERT_EQ(got[i].g, ref[i].g) << "at " << i;
      int vg[4], vr[4];
      int nvg = mjc_pairVerts(vg, &got[i]);
      ASSERT_EQ(nvg, mjc_pairVerts(vr, &ref[i]));
      for (int q = 0; q < nvg; q++) EXPECT_EQ(vg[q], vr[q]);
      if (got[i].type == mjcGEOM_CORNER_TRI ||
          got[i].type == mjcGEOM_CORNER_EDGE) {
        EXPECT_EQ(gvg_lazy[got[i].idx[0]], got[i].g);
        for (int c = 0; c < 3; c++) {
          EXPECT_EQ(gv_lazy[3 * got[i].idx[0] + c],
                    gv_ref[3 * ref[i].idx[0] + c]);
        }
      } else if (got[i].type == mjcGEOM_EDGE_EDGE) {
        EXPECT_EQ(geg_lazy[got[i].idx[0]], got[i].g);
        for (int c = 0; c < 6; c++) {
          EXPECT_EQ(ge_lazy[6 * got[i].idx[0] + c],
                    ge_ref[6 * ref[i].idx[0] + c]);
        }
      }
      mjtNum ng[3], nr[3], cg[4], cr[4];
      int ig[4], ir[4], nig, nir;
      mjtNum gg =
          mjc_pairGap(&got[i], m.get(), d.get(), x0.data(), gv_lazy.data(),
                      ge_lazy.data(), radii.data(), ng, ig, cg, &nig, 1e30);
      mjtNum gr =
          mjc_pairGap(&ref[i], m.get(), d.get(), x0.data(), gv_ref.data(),
                      ge_ref.data(), radii.data(), nr, ir, cr, &nir, 1e30);
      EXPECT_EQ(gg, gr) << "at " << i;
    }
  };

  size_t pstack0 = d->pstack;
  mj_markStack(d.get());
  mjcCandTopo topo;
  mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr, flist,
                   fxadr, 1);
  mjc_candTopoBindGeomBuf(&topo, gv_lazy.data(), ge_lazy.data(),
                          gvg_lazy.data(), geg_lazy.data(), 64, 96);

  int s_lo = find_sg(topo, gi_lo);
  int s_hi = find_sg(topo, gi_hi);
  int s_far = find_sg(topo, gi_far);
  ASSERT_GE(s_lo, 0);
  ASSERT_GT(s_hi, s_lo);
  ASSERT_GE(s_far, 0);
  EXPECT_EQ(find_sg(topo, gi_mask), -1);
  EXPECT_EQ(find_sg(topo, gi_dyn), -1);

  // Call 1: tight sweep hits only box_hi (larger gi, on a welded static body).
  mjcFlexPair* c1_ptr = nullptr;
  int n1 = mjc_candidatesTopo(m.get(), d.get(), x0.data(), gv_lazy.data(),
                              ge_lazy.data(), gvg_lazy.data(), geg_lazy.data(),
                              0, 0, radii.data(), 0.03, 0.03, x0.data(),
                              x0.data(), 0.01, nfv, nfv, fidx.data(), nullptr,
                              flist, fxadr, 1, pt2flex.data(), &topo, &c1_ptr);
  std::vector<mjcFlexPair> c1(c1_ptr, c1_ptr + n1);
  ASSERT_GT(n1, 0);
  EXPECT_EQ(topo.sg_extracted[s_hi], 1);
  EXPECT_EQ(topo.sg_extracted[s_lo], 0);
  EXPECT_EQ(topo.sg_extracted[s_far], 0);
  check_parity(x0, 0.03, c1.data(), n1);

  int hi_gvadr = topo.sg_gvadr[s_hi], hi_gvnum = topo.sg_gvnum[s_hi];
  int hi_geadr = topo.sg_geadr[s_hi], hi_genum = topo.sg_genum[s_hi];
  ASSERT_EQ(hi_gvnum, 8);
  ASSERT_EQ(hi_genum, 12);
  std::vector<mjtNum> hi_gv_snap(gv_lazy.begin() + 3 * hi_gvadr,
                                 gv_lazy.begin() + 3 * (hi_gvadr + hi_gvnum));
  std::vector<mjtNum> hi_ge_snap(ge_lazy.begin() + 6 * hi_geadr,
                                 ge_lazy.begin() + 6 * (hi_geadr + hi_genum));

  // Call 2: widened sweep brings box_lo (smaller gi) into range; box_lo must be
  // appended after box_hi while box_hi's indices and candidate order hold.
  std::vector<mjtNum> dto = x0;
  for (int v = 0; v < nfv; v++) dto[3 * v + 2] += 0.25;
  mjcFlexPair* c2_ptr = nullptr;
  int n2 = mjc_candidatesTopo(m.get(), d.get(), x0.data(), gv_lazy.data(),
                              ge_lazy.data(), gvg_lazy.data(), geg_lazy.data(),
                              0, 0, radii.data(), 0.03, 0.03, x0.data(),
                              dto.data(), 0.01, nfv, nfv, fidx.data(), nullptr,
                              flist, fxadr, 1, pt2flex.data(), &topo, &c2_ptr);
  std::vector<mjcFlexPair> c2(c2_ptr, c2_ptr + n2);
  ASSERT_GT(n2, n1);
  EXPECT_EQ(topo.sg_extracted[s_lo], 1);
  EXPECT_EQ(topo.sg_extracted[s_far], 0);
  EXPECT_EQ(topo.sg_gvadr[s_hi], hi_gvadr);
  EXPECT_EQ(topo.sg_geadr[s_hi], hi_geadr);
  EXPECT_GE(topo.sg_gvadr[s_lo], hi_gvadr + hi_gvnum);
  EXPECT_GE(topo.sg_geadr[s_lo], hi_geadr + hi_genum);
  for (int i = 0; i < 3 * hi_gvnum; i++) {
    EXPECT_EQ(gv_lazy[3 * hi_gvadr + i], hi_gv_snap[i]);
  }
  for (int i = 0; i < 6 * hi_genum; i++) {
    EXPECT_EQ(ge_lazy[6 * hi_geadr + i], hi_ge_snap[i]);
  }
  int seen_lo_corner = 0, seen_hi_corner = 0;
  for (const mjcFlexPair& p : c2) {
    if (p.type == mjcGEOM_CORNER_TRI) {
      if (p.g == gi_lo) {
        EXPECT_EQ(seen_hi_corner, 0) << "box_lo must precede box_hi";
        seen_lo_corner++;
      } else if (p.g == gi_hi) {
        seen_hi_corner++;
      }
    }
  }
  EXPECT_GT(seen_lo_corner, 0);
  EXPECT_GT(seen_hi_corner, 0);
  check_parity(dto, 0.03, c2.data(), n2);

  // Reversed (non-monotonic) caller-supplied features fall back to the legacy
  // unindexed path and produce the same candidate multiset.
  std::vector<mjtNum> gv_rev(3 * ngv_ref), ge_rev(6 * nge_ref);
  std::vector<int> gvg_rev(ngv_ref), geg_rev(nge_ref);
  for (int i = 0; i < ngv_ref; i++) {
    gvg_rev[i] = gvg_ref[ngv_ref - 1 - i];
    for (int c = 0; c < 3; c++) {
      gv_rev[3 * i + c] = gv_ref[3 * (ngv_ref - 1 - i) + c];
    }
  }
  for (int i = 0; i < nge_ref; i++) {
    geg_rev[i] = geg_ref[nge_ref - 1 - i];
    for (int c = 0; c < 6; c++) {
      ge_rev[6 * i + c] = ge_ref[6 * (nge_ref - 1 - i) + c];
    }
  }
  mjcFlexPair* c_rev = nullptr;
  int n_rev = mjc_candidates(m.get(), d.get(), x0.data(), gv_rev.data(),
                             ge_rev.data(), gvg_rev.data(), geg_rev.data(),
                             ngv_ref, nge_ref, radii.data(), 0.03, 0.03,
                             x0.data(), dto.data(), 0.01, nfv, nfv, fidx.data(),
                             nullptr, flist, fxadr, 1, pt2flex.data(), &c_rev);
  EXPECT_EQ(n_rev, n2);
  EXPECT_EQ(SortedCandKeys(c_rev, n_rev, gv_rev.data(), ge_rev.data()),
            SortedCandKeys(c2.data(), n2, gv_lazy.data(), ge_lazy.data()));

  mj_freeStack(d.get());
  EXPECT_EQ(d->pstack, pstack0);
}

// When all dynamic flexes are 1D, lazy static-geom extraction skips non-sphere
// vertices (boxes, capsules) and excludes cylinders while matching eager
// mjc_candidates identically.
TEST_F(ContinuousCollisionTest, CandidatesTopoLazyGeom1DSkipsNonSphereVerts) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="box" type="box" size="0.02 0.02 0.02" pos="0 0 0"/>
      <geom name="cap" type="capsule" size="0.01 0.02" pos="0.04 0 0"/>
      <geom name="sph" type="sphere" size="0.015" pos="0.055 0 0.02"/>
      <geom name="sph_far" type="sphere" size="0.015" pos="0.08 0 0"/>
      <geom name="cyl" type="cylinder" size="0.015 0.02" pos="0.04 0 0"/>
      <flexcomp name="rod" type="grid" dim="1" count="3 1 1"
                spacing="0.04 0.01 0.01" radius="0.005" mass="0.1"
                pos="0 0 0.025">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int flist[1] = {0}, fxadr[1] = {0}, nfv = m->flex_vertnum[0];
  std::vector<mjtNum> x0(3 * nfv), radii(nfv, m->flex_radius[0]);
  std::vector<int> fidx(nfv), pt2flex(nfv, 0);
  for (int v = 0; v < nfv; v++) {
    for (int c = 0; c < 3; c++) x0[3 * v + c] = d->flexvert_xpos[3 * v + c];
    fidx[v] = v;
  }

  std::vector<mjtNum> gv_ref(3 * 64), ge_ref(6 * 64);
  std::vector<int> gvg_ref, geg_ref;
  int ngv_ref = 0, nge_ref = 0;
  for (int gi = 0; gi < m->ngeom; gi++) {
    int nv = GeomVerts(m.get(), d.get(), gi, gv_ref.data() + 3 * ngv_ref);
    int ne = GeomEdges(m.get(), d.get(), gi, ge_ref.data() + 6 * nge_ref);
    for (int i = 0; i < nv; i++) gvg_ref.push_back(gi);
    for (int i = 0; i < ne; i++) geg_ref.push_back(gi);
    ngv_ref += nv;
    nge_ref += ne;
  }

  // Exact sphere-only vertex capacity (1) proves non-sphere verts are skipped.
  std::vector<mjtNum> gv_lazy(3, 0), ge_lazy(6 * 16, 0);
  std::vector<int> gvg_lazy(1, -1), geg_lazy(16, -1);
  mj_markStack(d.get());
  mjcCandTopo topo;
  mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr, flist,
                   fxadr, 1);
  EXPECT_EQ(topo.any_non1d, 0);
  mjc_candTopoBindGeomBuf(&topo, gv_lazy.data(), ge_lazy.data(),
                          gvg_lazy.data(), geg_lazy.data(), 1, 16);

  mjcFlexPair* got_ptr = nullptr;
  int ngot = mjc_candidatesTopo(
      m.get(), d.get(), x0.data(), gv_lazy.data(), ge_lazy.data(),
      gvg_lazy.data(), geg_lazy.data(), 0, 0, radii.data(), 0.02, 0.02,
      x0.data(), x0.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist, fxadr,
      1, pt2flex.data(), &topo, &got_ptr);
  std::vector<mjcFlexPair> got(got_ptr, got_ptr + ngot);

  auto find_sg = [&](const char* name) {
    int gi = mj_name2id(m.get(), mjOBJ_GEOM, name);
    for (int s = 0; s < topo.nsg; s++) {
      if (topo.sg_id[s] == gi) return s;
    }
    return -1;
  };
  int sb = find_sg("box"), sc = find_sg("cap"), ss = find_sg("sph"),
      sf = find_sg("sph_far");
  ASSERT_GE(sb, 0);
  ASSERT_GE(sc, 0);
  ASSERT_GE(ss, 0);
  ASSERT_GE(sf, 0);
  EXPECT_EQ(find_sg("cyl"), -1);
  EXPECT_EQ(topo.sg_extracted[sb], 1);
  EXPECT_EQ(topo.sg_gvnum[sb], 0);
  EXPECT_EQ(topo.sg_genum[sb], 12);
  EXPECT_EQ(topo.sg_extracted[sc], 1);
  EXPECT_EQ(topo.sg_gvnum[sc], 0);
  EXPECT_EQ(topo.sg_genum[sc], 1);
  EXPECT_EQ(topo.sg_extracted[ss], 1);
  EXPECT_EQ(topo.sg_gvnum[ss], 1);
  EXPECT_EQ(topo.sg_genum[ss], 0);
  // sph_far sits 0.020 away (> pairBand 0.005, though < old threshGeom + rk).
  EXPECT_EQ(topo.sg_extracted[sf], 0);
  EXPECT_EQ(topo.ngv_cur, 1);

  mjcFlexPair* ref = nullptr;
  int nref = mjc_candidates(m.get(), d.get(), x0.data(), gv_ref.data(),
                            ge_ref.data(), gvg_ref.data(), geg_ref.data(),
                            ngv_ref, nge_ref, radii.data(), 0.02, 0.02,
                            x0.data(), x0.data(), 0.01, nfv, nfv, fidx.data(),
                            nullptr, flist, fxadr, 1, pt2flex.data(), &ref);
  ASSERT_EQ(ngot, nref);
  ASSERT_GT(ngot, 0);
  for (int i = 0; i < ngot; i++) {
    EXPECT_EQ(got[i].type, ref[i].type) << "at " << i;
    EXPECT_EQ(got[i].g, ref[i].g) << "at " << i;
    int vg[4], vr[4];
    int nvg = mjc_pairVerts(vg, &got[i]);
    ASSERT_EQ(nvg, mjc_pairVerts(vr, &ref[i]));
    for (int q = 0; q < nvg; q++) EXPECT_EQ(vg[q], vr[q]);
    if (got[i].type == mjcGEOM_CORNER_EDGE) {
      for (int c = 0; c < 3; c++) {
        EXPECT_EQ(gv_lazy[3 * got[i].idx[0] + c],
                  gv_ref[3 * ref[i].idx[0] + c]);
      }
    } else if (got[i].type == mjcGEOM_EDGE_EDGE) {
      for (int c = 0; c < 6; c++) {
        EXPECT_EQ(ge_lazy[6 * got[i].idx[0] + c],
                  ge_ref[6 * ref[i].idx[0] + c]);
      }
    }
  }
  // Reversed caller-supplied features force the legacy unindexed path so the
  // 1D lazy-indexed output is also checked against the legacy path.
  std::vector<mjtNum> gv_rev(3 * ngv_ref), ge_rev(6 * nge_ref);
  std::vector<int> gvg_rev(ngv_ref), geg_rev(nge_ref);
  for (int i = 0; i < ngv_ref; i++) {
    gvg_rev[i] = gvg_ref[ngv_ref - 1 - i];
    for (int c = 0; c < 3; c++) {
      gv_rev[3 * i + c] = gv_ref[3 * (ngv_ref - 1 - i) + c];
    }
  }
  for (int i = 0; i < nge_ref; i++) {
    geg_rev[i] = geg_ref[nge_ref - 1 - i];
    for (int c = 0; c < 6; c++) {
      ge_rev[6 * i + c] = ge_ref[6 * (nge_ref - 1 - i) + c];
    }
  }
  mjcFlexPair* rev = nullptr;
  int nrev = mjc_candidates(m.get(), d.get(), x0.data(), gv_rev.data(),
                            ge_rev.data(), gvg_rev.data(), geg_rev.data(),
                            ngv_ref, nge_ref, radii.data(), 0.02, 0.02,
                            x0.data(), x0.data(), 0.01, nfv, nfv, fidx.data(),
                            nullptr, flist, fxadr, 1, pt2flex.data(), &rev);
  EXPECT_EQ(SortedCandKeys(rev, nrev, gv_rev.data(), ge_rev.data()),
            SortedCandKeys(got.data(), ngot, gv_lazy.data(), ge_lazy.data()));
  mj_freeStack(d.get());
}

// Static SDF geoms are skipped from the eligible table when all dynamic flexes
// are dim == 1, and retained (without lazy corner/edge extraction) for dim
// == 2.
TEST_F(ContinuousCollisionTest, CandidatesTopoStaticSdfEligibility) {
  RegisterScaledSphereSdfPlugin("mujoco.test.unit_sphere_sdf", 0.25, 1.0);
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <extension>
      <plugin plugin="mujoco.test.unit_sphere_sdf">
        <instance name="sph"/>
      </plugin>
    </extension>
    <asset>
      <mesh name="sph_mesh"><plugin instance="sph"/></mesh>
    </asset>
    <worldbody>
      <geom name="plugin_sdf" type="sdf" mesh="sph_mesh" pos="0 0 0">
        <plugin instance="sph"/>
      </geom>
      <flexcomp name="rod" type="grid" dim="1" count="3 1 1"
                spacing="0.05 0.05 0.05" radius="0.005" mass="0.1"
                pos="0 0 0.26">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="sheet" type="grid" dim="2" count="2 2 1"
                spacing="0.04 0.04 0.01" radius="0.001" mass="0.1"
                pos="0 0 0.256">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int gi_sdf = mj_name2id(m.get(), mjOBJ_GEOM, "plugin_sdf");
  int f_rod = mj_name2id(m.get(), mjOBJ_FLEX, "rod");
  int f_sheet = mj_name2id(m.get(), mjOBJ_FLEX, "sheet");

  // 1D-only dynamic flex excludes static SDF.
  {
    int flist[1] = {f_rod}, fxadr[1] = {0}, nfv = m->flex_vertnum[f_rod];
    std::vector<int> fidx(nfv);
    for (int i = 0; i < nfv; i++) fidx[i] = i;
    mj_markStack(d.get());
    mjcCandTopo topo;
    mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr, flist,
                     fxadr, 1);
    EXPECT_EQ(topo.nsg, 0);
    mj_freeStack(d.get());
  }

  // 2D dynamic flex keeps static SDF without extracting features and emits
  // the expected mjcFLEX_VERT_GEOM pair.
  {
    int flist[1] = {f_sheet}, fxadr[1] = {0}, nfv = m->flex_vertnum[f_sheet];
    std::vector<int> fidx(nfv), pt2flex(nfv, 0);
    std::vector<mjtNum> x(3 * nfv), radii(nfv, m->flex_radius[f_sheet]);
    for (int i = 0; i < nfv; i++) {
      fidx[i] = i;
      int gv = m->flex_vertadr[f_sheet] + i;
      for (int c = 0; c < 3; c++) x[3 * i + c] = d->flexvert_xpos[3 * gv + c];
    }
    x[0] = 0;
    x[1] = 0;
    x[2] = (mjtNum)0.2515;  // g = 0.0015 < rv + pb = 0.002
    size_t a0 = d->parena;
    mj_markStack(d.get());
    mjcCandTopo topo;
    mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr, flist,
                     fxadr, 1);
    ASSERT_EQ(topo.nsg, 1);
    EXPECT_EQ(topo.sg_id[0], gi_sdf);
    mjc_candTopoBindGeomBuf(&topo, nullptr, nullptr, nullptr, nullptr, 0, 0);
    mjcFlexPair* cand = nullptr;
    int nc = mjc_candidatesTopo(
        m.get(), d.get(), x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
        radii.data(), 0.009, 0.009, x.data(), x.data(), 0.003, nfv, nfv,
        fidx.data(), nullptr, flist, fxadr, 1, pt2flex.data(), &topo, &cand);
    EXPECT_EQ(topo.ngv_cur, 0);
    EXPECT_EQ(topo.nge_cur, 0);
    EXPECT_EQ(topo.sg_extracted[0], 0);
    EXPECT_GT(nc, 0);
    mj_freeStack(d.get());
    d->parena = a0;
  }
}

// Verify tight boxG across penetrating (dd2 == 0, g < 0),
// adhesion-inflated (radii > flex_radius), zero-radius, mixed zero/positive
// radius, exact boundary, and rectangular-section rod pairs against a direct
// brute-force mjc_pairGap reference.
TEST_F(ContinuousCollisionTest, CandidatesTightBoxGAndPenetratingEdges) {
  constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="box" type="box" size="0.02 0.02 0.02" pos="0 0 0"/>
      <geom name="cap" type="capsule" size="0.015 0.02" pos="0.10 0 0"
            euler="0 90 0"/>
      <flexcomp name="rod_box" type="direct" dim="1" radius="0.005" mass="0.05"
                point="-0.03 0.02 0.02  0.03 0.02 0.02" element="0 1"/>
      <flexcomp name="rod_cap" type="direct" dim="1" radius="0.005" mass="0.05"
                point="0.10 -0.02 0.005  0.10 0.02 0.005" element="0 1"/>
      <flexcomp name="rod_adh" type="direct" dim="1" radius="0.005" mass="0.05"
                point="-0.03 0.02 0.042  0.03 0.02 0.042" element="0 1"/>
      <flexcomp name="rod_zero" type="direct" dim="1" radius="0" mass="0.05"
                point="-0.03 0.02 0.0205  0.03 0.02 0.0205" element="0 1"/>
      <flexcomp name="rod_rect" type="grid" dim="1" count="3 1 1"
                spacing="0.02 1 1" radius="0.002" pos="-0.02 0.02 0.0235"
                mass="0.05">
        <elasticity young="1e6" shear="5e5" section="box"
                    sectionsize="0.01 0.002"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nfd = m->nflex;
  ASSERT_EQ(nfd, 5);
  std::vector<int> flist(nfd), fxadr(nfd);
  int nfv = 0;
  for (int k = 0; k < nfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x0(3 * nfv), radii(nfv);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  for (int k = 0; k < nfd; k++) {
    for (int v = 0; v < m->flex_vertnum[k]; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) x0[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      radii[pt] = m->flex_radius[k];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }
  // Inflate rod_adh vertex radii well above m->flex_radius (dr_k = 0.015).
  int f_adh = mj_name2id(m.get(), mjOBJ_FLEX, "rod_adh");
  int f_zero = mj_name2id(m.get(), mjOBJ_FLEX, "rod_zero");
  int f_box = mj_name2id(m.get(), mjOBJ_FLEX, "rod_box");
  int f_cap = mj_name2id(m.get(), mjOBJ_FLEX, "rod_cap");
  int f_rect = mj_name2id(m.get(), mjOBJ_FLEX, "rod_rect");
  for (int v = 0; v < m->flex_vertnum[f_adh]; v++)
    radii[fxadr[f_adh] + v] = 0.02;

  std::vector<mjtNum> gv_ref(3 * 32), ge_ref(6 * 32);
  std::vector<int> gvg_ref, geg_ref;
  int ngv_ref = 0, nge_ref = 0;
  for (int gi = 0; gi < m->ngeom; gi++) {
    int nv = GeomVerts(m.get(), d.get(), gi, gv_ref.data() + 3 * ngv_ref);
    int ne = GeomEdges(m.get(), d.get(), gi, ge_ref.data() + 6 * nge_ref);
    for (int i = 0; i < nv; i++) gvg_ref.push_back(gi);
    for (int i = 0; i < ne; i++) geg_ref.push_back(gi);
    ngv_ref += nv;
    nge_ref += ne;
  }

  auto count_ge_for_flex = [&](const mjcFlexPair* pairs, int np, int f) {
    int cnt = 0;
    for (int i = 0; i < np; i++) {
      if (pairs[i].type == mjcGEOM_EDGE_EDGE && pt2flex[pairs[i].idx[1]] == f) {
        cnt++;
      }
    }
    return cnt;
  };
  auto check_bruteforce_ge =
      [&](const std::vector<mjtNum>& qx, const std::vector<mjtNum>& dto,
          const std::vector<mjtNum>& rad, mjtNum tg, mjtNum ghat) {
        std::vector<mjtNum> gv_l(3 * 32, 0), ge_l(6 * 32, 0);
        std::vector<int> gvg_l(32, -1), geg_l(32, -1);
        mj_markStack(d.get());
        mjcCandTopo topo;
        mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr,
                         flist.data(), fxadr.data(), nfd);
        mjc_candTopoBindGeomBuf(&topo, gv_l.data(), ge_l.data(), gvg_l.data(),
                                geg_l.data(), 32, 32);
        size_t saved_parena = d->parena;
        mjcFlexPair* got_ptr = nullptr;
        int ngot = mjc_candidatesTopo(
            m.get(), d.get(), qx.data(), gv_l.data(), ge_l.data(), gvg_l.data(),
            geg_l.data(), 0, 0, rad.data(), 3 * ghat, tg, qx.data(), dto.data(),
            ghat, nfv, nfv, fidx.data(), nullptr, flist.data(), fxadr.data(),
            nfd, pt2flex.data(), &topo, &got_ptr);
        std::vector<mjcFlexPair> got(got_ptr, got_ptr + ngot);
        d->parena = saved_parena;
        mj_freeStack(d.get());

        // Direct brute-force mjc_pairGap acceptance matching addCand.
        int nref_ge = 0;
        for (int k = 0; k < nfd; k++) {
          mjtNum fsweep = 0;
          for (int v = 0; v < m->flex_vertnum[k]; v++) {
            int pt = fxadr[k] + v;
            mjtNum dd[3];
            mju_sub3(dd, &dto[3 * pt], &qx[3 * pt]);
            fsweep = mju_max(fsweep, mju_norm3(dd));
          }
          const int* edge = m->flex_edge + 2 * m->flex_edgeadr[k];
          for (int c = 0; c < nge_ref; c++) {
            for (int e = 0; e < m->flex_edgenum[k]; e++) {
              int a = fxadr[k] + edge[2 * e], b = fxadr[k] + edge[2 * e + 1];
              mjcFlexPair con = {mjcGEOM_EDGE_EDGE, {c, a, b, 0}, geg_ref[c]};
              mjtNum n[3], cw[4];
              int idv[4], ni;
              mjtNum g =
                  mjc_pairGap(&con, m.get(), d.get(), qx.data(), gv_ref.data(),
                              ge_ref.data(), rad.data(), n, idv, cw, &ni, 1e30);
              mjtNum da[3], db[3];
              mju_sub3(da, &dto[3 * a], &qx[3 * a]);
              mju_sub3(db, &dto[3 * b], &qx[3 * b]);
              mjtNum bnd = mju_max(mju_norm3(da), mju_norm3(db));
              mjtNum pb = mjc_pairBand(&con, rad.data(), ghat);
              if (g < rad[a] + tg + fsweep && g < rad[a] + pb + bnd) nref_ge++;
            }
          }
        }
        int ngot_ge = 0;
        for (const mjcFlexPair& p : got) {
          if (p.type == mjcGEOM_EDGE_EDGE) ngot_ge++;
        }
        EXPECT_EQ(ngot_ge, nref_ge);
        return got;
      };

  mjtNum ghat = 0.003;
  // Static query with threshGeom = 3 * ghat (tests clamping to pb_k).
  auto got = check_bruteforce_ge(x0, x0, radii, 3 * ghat, ghat);
  EXPECT_GT(count_ge_for_flex(got.data(), got.size(), f_box), 0);   // dd2 == 0
  EXPECT_GT(count_ge_for_flex(got.data(), got.size(), f_cap), 0);   // g < 0
  EXPECT_GT(count_ge_for_flex(got.data(), got.size(), f_adh), 0);   // dr_k > 0
  EXPECT_EQ(count_ge_for_flex(got.data(), got.size(), f_zero), 0);  // static 0
  EXPECT_GT(count_ge_for_flex(got.data(), got.size(), f_rect), 0);  // box rod

  // Swept zero-radius rod enters band (g = 0.0005 < dl = 0.001).
  std::vector<mjtNum> dto = x0;
  for (int v = 0; v < 2; v++) dto[3 * (fxadr[f_zero] + v) + 2] -= 0.001;
  auto got_sw = check_bruteforce_ge(x0, dto, radii, 3 * ghat, ghat);
  EXPECT_GT(count_ge_for_flex(got_sw.data(), got_sw.size(), f_zero), 0);

  // Mixed zero/positive radius ignores zero in pairBand (bo=0, pb=0.003).
  std::vector<mjtNum> rad_mix = radii;
  rad_mix[fxadr[f_zero] + 1] = 0.005;
  auto got_mix = check_bruteforce_ge(x0, x0, rad_mix, 3 * ghat, ghat);
  EXPECT_GT(count_ge_for_flex(got_mix.data(), got_mix.size(), f_zero), 0);

  // Boundary queries near g = bo + min(tg, pb) + dl with tg > pb and tg < pb.
  mjtNum eps = MjEps(1e-7, 1e-4);
  for (mjtNum tg : {(mjtNum)(3 * ghat), (mjtNum)0.001}) {
    mjtNum dl_z = 0.002;
    mjtNum eff = mju_min(tg, ghat);
    std::vector<mjtNum> qx = x0, qdto = x0;
    for (int v = 0; v < 2; v++) {
      qx[3 * (fxadr[f_box] + v) + 2] = 0.02 + 0.005 + eff + dl_z - eps;
      qdto[3 * (fxadr[f_box] + v) + 2] = 0.02 + 0.005 + eff - eps;
    }
    auto g_in = check_bruteforce_ge(qx, qdto, radii, tg, ghat);
    EXPECT_GT(count_ge_for_flex(g_in.data(), g_in.size(), f_box), 0);
    for (int v = 0; v < 2; v++) {
      qx[3 * (fxadr[f_box] + v) + 2] = 0.02 + 0.005 + eff + dl_z + eps;
      qdto[3 * (fxadr[f_box] + v) + 2] = 0.02 + 0.005 + eff + eps;
    }
    check_bruteforce_ge(qx, qdto, radii, tg, ghat);
  }

  // Negative ghat never flips broad-phase boxes inverted on penetrating pairs.
  auto got_neg = check_bruteforce_ge(x0, x0, radii, 0.01, -0.01);
  EXPECT_GT(count_ge_for_flex(got_neg.data(), got_neg.size(), f_cap), 0);
}

// Verify multi-word fg_bits (nfd > 64), serial execution (nthread == 1),
// threaded per-geom units (nthread == 2), legacy reversed-feature fallback,
// nfd = 0/1, and nfd_e = 1 (with fg_bits reserved) all match identically.
TEST_F(ContinuousCollisionTest, CandidatesBitsetMultiWordThreadedAndFallback) {
  std::string xml = "<mujoco><worldbody>\n";
  // Boxes use contype=2/conaffinity=1 and rods use 1/2 so only rod-box pairs
  // are active (no O(nfd^2) flex-flex units).
  xml +=
      "<geom name='b0' type='box' size='0.02 0.02 0.02' pos='0 0 0'"
      " contype='2' conaffinity='1'/>\n";
  xml +=
      "<geom name='b1' type='box' size='0.02 0.02 0.02' pos='0.2 0 0'"
      " contype='2' conaffinity='1'/>\n";
  xml +=
      "<geom name='b2' type='box' size='0.02 0.02 0.02' pos='0.4 0 0'"
      " contype='2' conaffinity='1'/>\n";
  // Far-away collidable boxes verify unextracted static geoms do not trigger
  // extraction while fg_bits stays within the 64 KiB model-size cap.
  constexpr int kFar = 400;
  for (int i = 0; i < kFar; i++) {
    xml += "<geom name='far" + std::to_string(i) +
           "' type='box' size='0.01 0.01 0.01' pos='100 100 0'"
           " contype='2' conaffinity='1'/>\n";
  }
  constexpr int kNfd = 70;
  for (int k = 0; k < kNfd; k++) {
    double bx = 0.2 * (k % 3);
    double z = 0.023 + 0.0002 * (k / 3);
    xml += "<flexcomp name='r" + std::to_string(k) +
           "' type='direct' dim='1' radius='0.004' mass='0.02' point='" +
           std::to_string(bx - 0.025) + " 0.02 " + std::to_string(z) + " " +
           std::to_string(bx + 0.025) + " 0.02 " + std::to_string(z) +
           "' element='0 1'><contact selfcollide='none' contype='" +
           std::to_string(k == 65 ? 4 : 1) + "' conaffinity='" +
           std::to_string(k == 65 ? 4 : 2) + "'/></flexcomp>\n";
  }
  xml += "</worldbody></mujoco>";
  MjModelPtr m = LoadModelFromString(xml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  MjDataPtr dt = MakeData(m);
  mj_forward(m.get(), d.get());
  mj_forward(m.get(), dt.get());
  mju_threadpool(dt.get(), 2);

  std::vector<int> flist(kNfd), fxadr(kNfd);
  int nfv = 0;
  for (int k = 0; k < kNfd; k++) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x(3 * nfv), radii(nfv, 0.004);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  for (int k = 0; k < kNfd; k++) {
    for (int v = 0; v < 2; v++) {
      int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
      for (int c = 0; c < 3; c++) x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      fidx[pt] = (k == 66) ? -1 : pt;  // one static flex so nfd_e < nfd
      pt2flex[pt] = k;
    }
  }
  std::vector<mjtNum> gv_ref(3 * 8 * m->ngeom), ge_ref(6 * 12 * m->ngeom);
  std::vector<int> gvg_ref, geg_ref;
  int ngv_ref = 0, nge_ref = 0;
  for (int gi = 0; gi < m->ngeom; gi++) {
    int nv = GeomVerts(m.get(), d.get(), gi, gv_ref.data() + 3 * ngv_ref);
    int ne = GeomEdges(m.get(), d.get(), gi, ge_ref.data() + 6 * nge_ref);
    for (int i = 0; i < nv; i++) gvg_ref.push_back(gi);
    for (int i = 0; i < ne; i++) geg_ref.push_back(gi);
    ngv_ref += nv;
    nge_ref += ne;
  }

  auto run_lazy = [&](mjData* data, const int* fl, const int* fx, int nfd_sub,
                      bool expect_fg_bits, std::vector<mjtNum>& ge_out) {
    std::vector<mjtNum> gv_l(3 * 24, 0);
    ge_out.assign(6 * 36, 0);
    std::vector<int> gvg_l(24, -1), geg_l(36, -1);
    size_t p0 = data->pstack, a0 = data->parena;
    mj_markStack(data);
    mjcCandTopo topo;
    mjc_candTopoInit(m.get(), data, &topo, nfv, fidx.data(), nullptr, fl, fx,
                     nfd_sub);
    if (expect_fg_bits) {
      EXPECT_NE(topo.fg_bits, nullptr);
      EXPECT_EQ(topo.fg_words, static_cast<size_t>((nfd_sub + 63) / 64));
    } else {
      EXPECT_EQ(topo.fg_bits, nullptr);
      EXPECT_EQ(topo.fg_words, 0u);
    }
    size_t p_init = data->pstack;
    mjc_candTopoBindGeomBuf(&topo, gv_l.data(), ge_out.data(), gvg_l.data(),
                            geg_l.data(), 24, 36);
    mjcFlexPair* ptr = nullptr;
    int nc = mjc_candidatesTopo(m.get(), data, x.data(), gv_l.data(),
                                ge_out.data(), gvg_l.data(), geg_l.data(), 0, 0,
                                radii.data(), 0.03, 0.03, x.data(), x.data(),
                                0.01, nfv, nfv, fidx.data(), nullptr, fl, fx,
                                nfd_sub, pt2flex.data(), &topo, &ptr);
    EXPECT_EQ(data->pstack, p_init);
    std::vector<mjcFlexPair> out(ptr, ptr + nc);
    mj_freeStack(data);
    EXPECT_EQ(data->pstack, p0);
    data->parena = a0;
    return out;
  };
  auto assert_same =
      [](const std::vector<mjcFlexPair>& a, const std::vector<mjtNum>& gea,
         const std::vector<mjcFlexPair>& b, const std::vector<mjtNum>& geb) {
        ASSERT_EQ(a.size(), b.size());
        for (size_t i = 0; i < a.size(); i++) {
          ASSERT_EQ(a[i].type, b[i].type) << "at " << i;
          ASSERT_EQ(a[i].g, b[i].g) << "at " << i;
          int va[4], vb[4];
          int nv = mjc_pairVerts(va, &a[i]);
          ASSERT_EQ(nv, mjc_pairVerts(vb, &b[i]));
          for (int q = 0; q < nv; q++) EXPECT_EQ(va[q], vb[q]);
          if (a[i].type == mjcGEOM_EDGE_EDGE) {
            for (int c = 0; c < 6; c++) {
              EXPECT_EQ(gea[6 * a[i].idx[0] + c], geb[6 * b[i].idx[0] + c]);
            }
          }
        }
      };

  std::vector<mjtNum> ge_ser, ge_thr;
  auto c_ser =
      run_lazy(d.get(), flist.data(), fxadr.data(), kNfd, true, ge_ser);
  auto c_thr =
      run_lazy(dt.get(), flist.data(), fxadr.data(), kNfd, true, ge_thr);
  ASSERT_GT(c_ser.size(), 0u);
  int cnt65 = 0, cnt66 = 0, cnt67 = 0;
  for (const mjcFlexPair& p : c_ser) {
    if (p.type != mjcGEOM_EDGE_EDGE) continue;
    int fk = pt2flex[p.idx[1]];
    if (fk == 65) cnt65++;
    if (fk == 66) cnt66++;
    if (fk == 67) cnt67++;
  }
  EXPECT_EQ(cnt65, 0);
  EXPECT_EQ(cnt66, 0);
  EXPECT_GT(cnt67, 0);
  assert_same(c_ser, ge_ser, c_thr, ge_thr);

  // Eager standalone mjc_candidates matches exact order.
  size_t a0 = d->parena;
  mjcFlexPair* ref_ptr = nullptr;
  int nref = mjc_candidates(
      m.get(), d.get(), x.data(), gv_ref.data(), ge_ref.data(), gvg_ref.data(),
      geg_ref.data(), ngv_ref, nge_ref, radii.data(), 0.03, 0.03, x.data(),
      x.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
      fxadr.data(), kNfd, pt2flex.data(), &ref_ptr);
  std::vector<mjcFlexPair> ref(ref_ptr, ref_ptr + nref);
  assert_same(c_ser, ge_ser, ref, ge_ref);
  d->parena = a0;

  // Reversed gegeom triggers legacy unindexed fallback (same pair multiset).
  std::vector<mjtNum> ge_rev(6 * nge_ref);
  std::vector<int> geg_rev(nge_ref);
  for (int i = 0; i < nge_ref; i++) {
    geg_rev[i] = geg_ref[nge_ref - 1 - i];
    for (int c = 0; c < 6; c++) {
      ge_rev[6 * i + c] = ge_ref[6 * (nge_ref - 1 - i) + c];
    }
  }
  mjcFlexPair* rev_ptr = nullptr;
  int nrev = mjc_candidates(
      m.get(), d.get(), x.data(), gv_ref.data(), ge_rev.data(), gvg_ref.data(),
      geg_rev.data(), ngv_ref, nge_ref, radii.data(), 0.03, 0.03, x.data(),
      x.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
      fxadr.data(), kNfd, pt2flex.data(), &rev_ptr);
  EXPECT_EQ(nrev, nref);
  EXPECT_EQ(SortedCandKeys(rev_ptr, nrev, gv_ref.data(), ge_rev.data()),
            SortedCandKeys(ref.data(), nref, gv_ref.data(), ge_ref.data()));
  d->parena = a0;

  // nfd == 0 and nfd == 1 leave fg_bits NULL; nfd == 2 with one static flex
  // reserves fg_bits (model-size gate) and skips fbox_e when nfd_e < 2.
  std::vector<mjtNum> ge_0, ge_1, ge_1d;
  EXPECT_EQ(
      run_lazy(d.get(), flist.data(), fxadr.data(), 0, false, ge_0).size(), 0u);
  auto c_1 = run_lazy(d.get(), flist.data(), fxadr.data(), 1, false, ge_1);
  mjcFlexPair* r1_ptr = nullptr;
  int nr1 = mjc_candidates(
      m.get(), d.get(), x.data(), gv_ref.data(), ge_ref.data(), gvg_ref.data(),
      geg_ref.data(), ngv_ref, nge_ref, radii.data(), 0.03, 0.03, x.data(),
      x.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
      fxadr.data(), 1, pt2flex.data(), &r1_ptr);
  assert_same(c_1, ge_1, std::vector<mjcFlexPair>(r1_ptr, r1_ptr + nr1),
              ge_ref);
  d->parena = a0;

  // flist[0] made static, flist[1] dynamic -> nfd == 2 reserves fg_bits, while
  // nfd_e == 1 skips fbox_e and uses the fallback scan.
  fidx[0] = -1;
  fidx[1] = -1;
  auto c_1d = run_lazy(d.get(), flist.data(), fxadr.data(), 2, true, ge_1d);
  EXPECT_GT(c_1d.size(), 0u);
  mjcFlexPair* r1d_ptr = nullptr;
  int nr1d = mjc_candidates(
      m.get(), d.get(), x.data(), gv_ref.data(), ge_ref.data(), gvg_ref.data(),
      geg_ref.data(), ngv_ref, nge_ref, radii.data(), 0.03, 0.03, x.data(),
      x.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
      fxadr.data(), 2, pt2flex.data(), &r1d_ptr);
  assert_same(c_1d, ge_1d, std::vector<mjcFlexPair>(r1d_ptr, r1d_ptr + nr1d),
              ge_ref);
  fidx[0] = 0;
  fidx[1] = 1;
  d->parena = a0;
}

// Verify fg_bits falls back to NULL strictly when nsg * ceil(nfd/64) * 8
// exceeds the 64 KiB model-size cap, and stays active alongside an unbuilt
// dim-3 flex without colliding with lazy dim-3 surface table allocations.
TEST_F(ContinuousCollisionTest, CandidatesBitsetCapFallbackAndUnbuiltDim3) {
  // Part 1: model-size > 64 KiB fallback (4097 static geoms x 2 words = 65552
  // bytes for nfd == 65, vs. 32776 bytes for nfd == 64).
  {
    std::string xml = "<mujoco><size memory='16M'/><worldbody>\n";
    xml +=
        "<geom name='b0' type='box' size='0.02 0.02 0.02' pos='0 0 0'"
        " contype='2' conaffinity='1'/>\n";
    for (int i = 0; i < 4096; i++) {
      xml += "<geom name='f" + std::to_string(i) +
             "' type='box' size='0.01 0.01 0.01' pos='100 100 0'"
             " contype='2' conaffinity='1'/>\n";
    }
    constexpr int kNfd = 65;
    for (int k = 0; k < kNfd; k++) {
      double z = (k == 0 || k == kNfd - 1) ? 0.023 : 50.0 + 0.1 * k;
      xml += "<flexcomp name='r" + std::to_string(k) +
             "' type='direct' dim='1' radius='0.004' mass='0.02' point='-0.025"
             " 0.02 " +
             std::to_string(z) + " 0.025 0.02 " + std::to_string(z) +
             "' element='0 1'><contact selfcollide='none' contype='1'"
             " conaffinity='2'/></flexcomp>\n";
    }
    xml += "</worldbody></mujoco>";
    MjModelPtr m = LoadModelFromString(xml);
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());

    std::vector<int> flist(kNfd), fxadr(kNfd);
    int nfv = 0;
    for (int k = 0; k < kNfd; k++) {
      flist[k] = k;
      fxadr[k] = nfv;
      nfv += m->flex_vertnum[k];
    }
    std::vector<mjtNum> x(3 * nfv), radii(nfv, 0.004);
    std::vector<int> fidx(nfv), pt2flex(nfv);
    for (int k = 0; k < kNfd; k++) {
      for (int v = 0; v < 2; v++) {
        int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
        for (int c = 0; c < 3; c++) {
          x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
        }
        fidx[pt] = pt;
        pt2flex[pt] = k;
      }
    }
    // nfd == 64 -> 4097 * 8 = 32776 B <= 65536 B (bitset allocated).
    mj_markStack(d.get());
    mjcCandTopo topo64;
    mjc_candTopoInit(m.get(), d.get(), &topo64, nfv, fidx.data(), nullptr,
                     flist.data(), fxadr.data(), 64);
    EXPECT_EQ(topo64.nsg, 4097);
    EXPECT_NE(topo64.fg_bits, nullptr);
    EXPECT_EQ(topo64.fg_words, 1u);
    mj_freeStack(d.get());

    // nfd == 65 -> 4097 * 16 = 65552 B > 65536 B (falls back to NULL).
    std::vector<mjtNum> gv_l(3 * 16, 0), ge_l(6 * 16, 0);
    std::vector<int> gvg_l(16, -1), geg_l(16, -1);
    size_t a0 = d->parena;
    mj_markStack(d.get());
    mjcCandTopo topo65;
    mjc_candTopoInit(m.get(), d.get(), &topo65, nfv, fidx.data(), nullptr,
                     flist.data(), fxadr.data(), kNfd);
    EXPECT_EQ(topo65.fg_bits, nullptr);
    EXPECT_EQ(topo65.fg_words, 0u);
    mjc_candTopoBindGeomBuf(&topo65, gv_l.data(), ge_l.data(), gvg_l.data(),
                            geg_l.data(), 16, 16);
    mjcFlexPair* got_ptr = nullptr;
    int ngot = mjc_candidatesTopo(
        m.get(), d.get(), x.data(), gv_l.data(), ge_l.data(), gvg_l.data(),
        geg_l.data(), 0, 0, radii.data(), 0.03, 0.03, x.data(), x.data(), 0.01,
        nfv, nfv, fidx.data(), nullptr, flist.data(), fxadr.data(), kNfd,
        pt2flex.data(), &topo65, &got_ptr);
    std::vector<mjcFlexPair> got(got_ptr, got_ptr + ngot);
    mj_freeStack(d.get());
    d->parena = a0;

    // Compare against legacy unindexed path (prepend one f0 edge so geom ids
    // decrease, rejecting indexExternalGeomFeats).
    int b0 = mj_name2id(m.get(), mjOBJ_GEOM, "b0");
    int f0 = mj_name2id(m.get(), mjOBJ_GEOM, "f0");
    ASSERT_GT(f0, b0);
    std::vector<mjtNum> ge_b0(6 * 12), ge_f0(6 * 12);
    int ne_b0 = GeomEdges(m.get(), d.get(), b0, ge_b0.data());
    ASSERT_GT(GeomEdges(m.get(), d.get(), f0, ge_f0.data()), 0);
    std::vector<mjtNum> ge_rev(6 * (ne_b0 + 1));
    std::vector<int> geg_rev(ne_b0 + 1, b0);
    for (int c = 0; c < 6; c++) ge_rev[c] = ge_f0[c];
    geg_rev[0] = f0;
    for (int i = 0; i < ne_b0; i++) {
      for (int c = 0; c < 6; c++) ge_rev[6 * (i + 1) + c] = ge_b0[6 * i + c];
    }
    mjcFlexPair* ref_ptr = nullptr;
    int nref = mjc_candidates(
        m.get(), d.get(), x.data(), nullptr, ge_rev.data(), nullptr,
        geg_rev.data(), 0, ne_b0 + 1, radii.data(), 0.03, 0.03, x.data(),
        x.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
        fxadr.data(), kNfd, pt2flex.data(), &ref_ptr);
    EXPECT_GT(ngot, 0);
    EXPECT_EQ(SortedCandKeys(got.data(), ngot, gv_l.data(), ge_l.data()),
              SortedCandKeys(ref_ptr, nref, nullptr, ge_rev.data()));
    d->parena = a0;
  }

  // Part 2: unbuilt dim-3 flex keeps fg_bits enabled and lazily builds its
  // boundary surface table on the caller's stack frame after fbox_e is freed.
  {
    static constexpr char kXml[] = R"(
    <mujoco>
      <worldbody>
        <geom name="b0" type="box" size="0.02 0.02 0.02" pos="0 0 0"/>
        <geom name="b_far" type="box" size="0.02 0.02 0.02" pos="100 100 0"/>
        <flexcomp name="r0" type="direct" dim="1" radius="0.004" mass="0.02"
                  point="-0.025 0.02 0.023  0.025 0.02 0.023" element="0 1">
          <contact selfcollide="none"/>
        </flexcomp>
        <flexcomp name="r1" type="direct" dim="1" radius="0.004" mass="0.02"
                  point="-0.025 0.02 0.024  0.025 0.02 0.024" element="0 1">
          <contact selfcollide="none"/>
        </flexcomp>
        <flexcomp name="solid" type="grid" dim="3" count="2 2 2"
                  spacing="0.03 0.03 0.03" radius="0.004" pos="10 10 0"
                  mass="0.1">
          <contact selfcollide="none"/>
        </flexcomp>
      </worldbody>
    </mujoco>)";
    MjModelPtr m = LoadModelFromString(kXml);
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());

    int nfd = m->nflex;
    ASSERT_EQ(nfd, 3);
    std::vector<int> flist(nfd), fxadr(nfd);
    int nfv = 0;
    for (int k = 0; k < nfd; k++) {
      flist[k] = k;
      fxadr[k] = nfv;
      nfv += m->flex_vertnum[k];
    }
    std::vector<mjtNum> x(3 * nfv), radii(nfv, 0.004);
    std::vector<int> fidx(nfv), pt2flex(nfv);
    for (int k = 0; k < nfd; k++) {
      for (int v = 0; v < m->flex_vertnum[k]; v++) {
        int pt = fxadr[k] + v, vg = m->flex_vertadr[k] + v;
        for (int c = 0; c < 3; c++) {
          x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
        }
        fidx[pt] = pt;
        pt2flex[pt] = k;
      }
    }
    int b0 = mj_name2id(m.get(), mjOBJ_GEOM, "b0");
    std::vector<mjtNum> gv_b0(3 * 8), ge_b0(6 * 12);
    int nv_b0 = GeomVerts(m.get(), d.get(), b0, gv_b0.data());
    int ne_b0 = GeomEdges(m.get(), d.get(), b0, ge_b0.data());
    std::vector<int> gvg_b0(nv_b0, b0), geg_b0(ne_b0, b0);

    std::vector<mjtNum> gv_l(3 * 32, 0), ge_l(6 * 32, 0);
    std::vector<int> gvg_l(32, -1), geg_l(32, -1);
    size_t p0 = d->pstack, a0 = d->parena;
    mj_markStack(d.get());
    mjcCandTopo topo;
    mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr,
                     flist.data(), fxadr.data(), nfd);
    EXPECT_NE(topo.fg_bits, nullptr);
    EXPECT_EQ(topo.fg_words, 1u);
    ASSERT_EQ(topo.surf[2].is_dim3, 1);
    ASSERT_EQ(topo.surf[2].built, 0);
    size_t p_init = d->pstack;
    mjc_candTopoBindGeomBuf(&topo, gv_l.data(), ge_l.data(), gvg_l.data(),
                            geg_l.data(), 32, 32);

    // Call 1: dim-3 flex stays unbuilt, fg_bits is active, fbox_e is popped.
    mjcFlexPair* p1 = nullptr;
    int n1 = mjc_candidatesTopo(
        m.get(), d.get(), x.data(), gv_l.data(), ge_l.data(), gvg_l.data(),
        geg_l.data(), 0, 0, radii.data(), 0.03, 0.03, x.data(), x.data(), 0.01,
        nfv, nfv, fidx.data(), nullptr, flist.data(), fxadr.data(), nfd,
        pt2flex.data(), &topo, &p1);
    EXPECT_EQ(topo.surf[2].built, 0);
    EXPECT_EQ(d->pstack, p_init);
    EXPECT_GT(n1, 0);
    auto k1 = SortedCandKeys(p1, n1, gv_l.data(), ge_l.data());
    d->parena = a0;

    // Call 2: shift dim-3 flex onto b0 so step 3 lazily builds its shell.
    std::vector<mjtNum> x_near = x;
    for (int v = 0; v < m->flex_vertnum[2]; v++) {
      int pt = fxadr[2] + v;
      x_near[3 * pt + 0] -= 10.0;
      x_near[3 * pt + 1] -= 10.0;
    }
    mjcFlexPair* p2 = nullptr;
    int n2 = mjc_candidatesTopo(
        m.get(), d.get(), x_near.data(), gv_l.data(), ge_l.data(), gvg_l.data(),
        geg_l.data(), 0, 0, radii.data(), 0.03, 0.03, x_near.data(),
        x_near.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
        fxadr.data(), nfd, pt2flex.data(), &topo, &p2);
    EXPECT_EQ(topo.surf[2].built, 1);
    EXPECT_GT(d->pstack, p_init);
    size_t p_built = d->pstack;
    auto k2 = SortedCandKeys(p2, n2, gv_l.data(), ge_l.data());
    d->parena = a0;

    // Call 3: subsequent call reuses both fg_bits and the built dim-3 shell.
    mjcFlexPair* p3 = nullptr;
    int n3 = mjc_candidatesTopo(
        m.get(), d.get(), x_near.data(), gv_l.data(), ge_l.data(), gvg_l.data(),
        geg_l.data(), 0, 0, radii.data(), 0.03, 0.03, x_near.data(),
        x_near.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
        fxadr.data(), nfd, pt2flex.data(), &topo, &p3);
    EXPECT_EQ(d->pstack, p_built);
    EXPECT_EQ(SortedCandKeys(p3, n3, gv_l.data(), ge_l.data()), k2);
    mj_freeStack(d.get());
    EXPECT_EQ(d->pstack, p0);
    d->parena = a0;

    // Verify Call 1 and Call 2 match standalone mjc_candidates.
    mjcFlexPair* r1 = nullptr;
    int nr1 = mjc_candidates(
        m.get(), d.get(), x.data(), gv_b0.data(), ge_b0.data(), gvg_b0.data(),
        geg_b0.data(), nv_b0, ne_b0, radii.data(), 0.03, 0.03, x.data(),
        x.data(), 0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
        fxadr.data(), nfd, pt2flex.data(), &r1);
    EXPECT_EQ(k1, SortedCandKeys(r1, nr1, gv_b0.data(), ge_b0.data()));
    d->parena = a0;

    mjcFlexPair* r2 = nullptr;
    int nr2 = mjc_candidates(
        m.get(), d.get(), x_near.data(), gv_b0.data(), ge_b0.data(),
        gvg_b0.data(), geg_b0.data(), nv_b0, ne_b0, radii.data(), 0.03, 0.03,
        x_near.data(), x_near.data(), 0.01, nfv, nfv, fidx.data(), nullptr,
        flist.data(), fxadr.data(), nfd, pt2flex.data(), &r2);
    EXPECT_GT(nr2, nr1);
    EXPECT_EQ(k2, SortedCandKeys(r2, nr2, gv_b0.data(), ge_b0.data()));
    d->parena = a0;
  }
}

// Verify candGEOMVERT accounts for sg_eps on float32-narrowed static meshes and
// coordinate-scaled geomBoxEps on large-coordinate planes for zero-radius
// dim == 2 flex vertices with dl == 0, and propagates NaN thresh/threshGeom.
TEST_F(ContinuousCollisionTest, CandidatesCandGeomVertBoundarySliver) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option ccd_tolerance="1e-12"/>
    <asset>
      <mesh name="boxm" scale="10.0000006 2 1"
            vertex="1 1 1  1 1 -1  1 -1 1  1 -1 -1
                    -1 1 1  -1 1 -1  -1 -1 1  -1 -1 -1"/>
    </asset>
    <worldbody>
      <geom name="mesh_g" type="mesh" mesh="boxm" pos="0 0 0"/>
      <geom name="plane_g" type="plane" size="10 10 0.1"
            pos="0 0 1000" euler="12 23 0"/>
      <flexcomp name="cloth" type="grid" dim="2" count="2 2 1"
                spacing="0.05 0.05 0.05" pos="20 0 0" radius="0" mass="0.1">
        <contact selfcollide="none"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int gi_mesh = mj_name2id(m.get(), mjOBJ_GEOM, "mesh_g");
  int gi_plane = mj_name2id(m.get(), mjOBJ_GEOM, "plane_g");
  ASSERT_GE(gi_mesh, 0);
  ASSERT_GE(gi_plane, 0);

  // Locate the mesh vertex with maximum world x after float32 narrowing.
  int mid = m->geom_dataid[gi_mesh];
  const mjtNum* mgp = d->geom_xpos + 3 * gi_mesh;
  const mjtNum* mgR = d->geom_xmat + 9 * gi_mesh;
  mjtNum tip[3] = {-1e30, 0, 0};
  for (int i = 0; i < m->mesh_vertnum[mid]; i++) {
    mjtNum lv[3] = {m->mesh_vert[3 * (m->mesh_vertadr[mid] + i) + 0],
                    m->mesh_vert[3 * (m->mesh_vertadr[mid] + i) + 1],
                    m->mesh_vert[3 * (m->mesh_vertadr[mid] + i) + 2]};
    mjtNum wv[3];
    mju_mulMatVec3(wv, mgR, lv);
    for (int c = 0; c < 3; c++) wv[c] += mgp[c];
    if (wv[0] > tip[0]) {
      for (int c = 0; c < 3; c++) tip[c] = wv[c];
    }
  }
  const mjtNum* la = m->geom_aabb + 6 * gi_mesh;
  mjtNum aabb_max_x = mgp[0] + mgR[0] * la[0] + mgR[1] * la[1] +
                      mgR[2] * la[2] + mju_abs(mgR[0]) * la[3] +
                      mju_abs(mgR[1]) * la[4] + mju_abs(mgR[2]) * la[5];
#ifndef mjUSESINGLE
  // 10.0000006 rounds up to 10 + 2^-20 (~10.00000095) in float32, protruding
  // ~3.5e-7 beyond the double geom_aabb (well past the 1e-9 unscaled slack).
  ASSERT_GT(tip[0], aabb_max_x + 1e-7);
#else
  (void)aabb_max_x;
#endif

  int nfv = m->flex_vertnum[0];
  int flist[1] = {0}, fxadr[1] = {0};
  std::vector<int> fidx(nfv), pt2flex(nfv, 0);
  std::vector<mjtNum> radii(nfv, 0), x(3 * nfv, 0);
  for (int v = 0; v < nfv; v++) fidx[v] = v;

  auto has_vert_geom = [&](const std::vector<mjtNum>& qx, mjtNum thresh,
                           mjtNum thresh_geom, int v_want, int gi_want,
                           int* total_vg) {
    size_t a0 = d->parena;
    mjcFlexPair* out = nullptr;
    int nc = mjc_candidates(
        m.get(), d.get(), qx.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
        radii.data(), thresh, thresh_geom, qx.data(), qx.data(), 0.01, nfv, nfv,
        fidx.data(), nullptr, flist, fxadr, 1, pt2flex.data(), &out);
    bool found = false;
    int nvg = 0;
    for (int i = 0; i < nc; i++) {
      if (out[i].type == mjcFLEX_VERT_GEOM) {
        nvg++;
        if (out[i].idx[0] == v_want && out[i].g == gi_want) found = true;
      }
    }
    d->parena = a0;
    if (total_vg) *total_vg = nvg;
    return found;
  };

  // Place vertex 0 slightly inside the float32-narrowed +x face (and strictly
  // outside the double geom_aabb in f64) with zero radius and dl == 0; keep
  // other vertices well outside so pglo/pghi, fbox, and aabbHit all need
  // sg_eps.
  for (int v = 0; v < nfv; v++) {
    x[3 * v + 0] = tip[0] + (mjtNum)0.5 * (v + 1);
    x[3 * v + 1] = mgp[1];
    x[3 * v + 2] = mgp[2];
  }
#ifndef mjUSESINGLE
  x[0] = (mjtNum)0.5 * (aabb_max_x + tip[0]);
#else
  x[0] = tip[0] - 1e-4f;
#endif
  mjcFlexPair p_mesh = {mjcFLEX_VERT_GEOM, {0, 0, 0, 0}, gi_mesh};
  mjtNum nrm[3], cw[4];
  int idv[4], nidx = 0;
  mjtNum g_mesh = mjc_pairGap(&p_mesh, m.get(), d.get(), x.data(), nullptr,
                              nullptr, radii.data(), nrm, idv, cw, &nidx, 1e30);
  ASSERT_LT(g_mesh, 0);
  EXPECT_TRUE(has_vert_geom(x, 0.03, 0.03, 0, gi_mesh, nullptr));

  // NaN thresh rejects all FLEX_VERT_GEOM candidates instead of clamping to pb.
  const mjtNum kNan = std::numeric_limits<mjtNum>::quiet_NaN();
  int nvg = -1;
  EXPECT_FALSE(has_vert_geom(x, kNan, 0.03, 0, gi_mesh, &nvg));
  EXPECT_EQ(nvg, 0);

  // Place vertex 0 slightly below the tilted plane at z = 1000, with remaining
  // vertices above the plane so the flex AABB straddles the boundary at large
  // coordinates.
  const mjtNum* pgp = d->geom_xpos + 3 * gi_plane;
  const mjtNum* pgR = d->geom_xmat + 9 * gi_plane;
  mjtNum pn[3] = {pgR[2], pgR[5], pgR[8]};
  for (int c = 0; c < 3; c++) x[c] = pgp[c] - MjEps(1e-8, 1e-3f) * pn[c];
  for (int v = 1; v < nfv; v++) {
    for (int c = 0; c < 3; c++)
      x[3 * v + c] = pgp[c] + (mjtNum)(0.1 * v) * pn[c];
  }
  mjcFlexPair p_plane = {mjcFLEX_VERT_GEOM, {0, 0, 0, 0}, gi_plane};
  mjtNum g_plane =
      mjc_pairGap(&p_plane, m.get(), d.get(), x.data(), nullptr, nullptr,
                  radii.data(), nrm, idv, cw, &nidx, 1e30);
  ASSERT_LT(g_plane, 0);
  EXPECT_TRUE(has_vert_geom(x, 0.03, 0.03, 0, gi_plane, nullptr));
  EXPECT_FALSE(has_vert_geom(x, kNan, 0.03, 0, gi_plane, &nvg));
  EXPECT_EQ(nvg, 0);

  // NaN threshGeom produces zero static-geom feature candidates.
  std::vector<mjtNum> gv(3 * 32), ge(6 * 32);
  int ngv = GeomVerts(m.get(), d.get(), gi_mesh, gv.data());
  int nge = GeomEdges(m.get(), d.get(), gi_mesh, ge.data());
  std::vector<int> gvg(ngv, gi_mesh), geg(nge, gi_mesh);
  for (int v = 0; v < nfv; v++) {
    x[3 * v + 0] = tip[0] - (mjtNum)0.01 * v;
    x[3 * v + 1] = tip[1];
    x[3 * v + 2] = tip[2];
  }
  size_t a0 = d->parena;
  mjcFlexPair* out = nullptr;
  int nc = mjc_candidates(m.get(), d.get(), x.data(), gv.data(), ge.data(),
                          gvg.data(), geg.data(), ngv, nge, radii.data(), 0.03,
                          kNan, x.data(), x.data(), 0.01, nfv, nfv, fidx.data(),
                          nullptr, flist, fxadr, 1, pt2flex.data(), &out);
  for (int i = 0; i < nc; i++) {
    EXPECT_NE(out[i].type, mjcGEOM_CORNER_TRI);
    EXPECT_NE(out[i].type, mjcGEOM_EDGE_EDGE);
    EXPECT_NE(out[i].type, mjcGEOM_CORNER_EDGE);
  }
  d->parena = a0;
}

// Verify candGEOMVERT preserves static SDF pairs admitted only by the 2*dl[v]
// Lipschitz closing bound (pb + dl[v] + rv < g < pb + 2*dl[v] + rv).
TEST_F(ContinuousCollisionTest, CandidatesStaticSdfLipschitzBound) {
  RegisterScaledSphereSdfPlugin("mujoco.test.unit_sphere_sdf", 0.25, 1.0);
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <extension>
      <plugin plugin="mujoco.test.unit_sphere_sdf">
        <instance name="sph"/>
      </plugin>
    </extension>
    <asset>
      <mesh name="sph_mesh"><plugin instance="sph"/></mesh>
    </asset>
    <worldbody>
      <geom name="plugin_sdf" type="sdf" mesh="sph_mesh" pos="0 0 0">
        <plugin instance="sph"/>
      </geom>
      <flexcomp name="sheet" type="grid" dim="2" count="2 2 1"
                spacing="0.04 0.04 0.01" radius="0.001" mass="0.1"
                pos="0 0 0.40">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int gi_sdf = mj_name2id(m.get(), mjOBJ_GEOM, "plugin_sdf");
  int nfv = m->flex_vertnum[0];
  int flist[1] = {0}, fxadr[1] = {0};
  std::vector<int> fidx(nfv), pt2flex(nfv, 0);
  std::vector<mjtNum> x(3 * nfv), dto(3 * nfv), radii(nfv, 0.001);
  for (int i = 0; i < nfv; i++) {
    fidx[i] = i;
    for (int c = 0; c < 3; c++) x[3 * i + c] = d->flexvert_xpos[3 * i + c];
  }
  dto = x;
  // g = 0.008, rv = 0.001, pb = 0.001, dl = 0.004, thresh = 0.009:
  // pb + dl + rv = 0.006 < 0.008 < 0.010 = bo + pb + 2*dl.
  x[0] = 0;
  x[1] = 0;
  x[2] = (mjtNum)0.258;
  dto[0] = 0;
  dto[1] = 0;
  dto[2] = (mjtNum)0.254;

  size_t a0 = d->parena;
  mjcFlexPair* out = nullptr;
  int nc = mjc_candidates(m.get(), d.get(), x.data(), nullptr, nullptr, nullptr,
                          nullptr, 0, 0, radii.data(), 0.009, 0.009, x.data(),
                          dto.data(), 0.003, nfv, nfv, fidx.data(), nullptr,
                          flist, fxadr, 1, pt2flex.data(), &out);
  bool found = false;
  for (int i = 0; i < nc; i++) {
    if (out[i].type == mjcFLEX_VERT_GEOM && out[i].idx[0] == 0 &&
        out[i].g == gi_sdf) {
      found = true;
    }
  }
  EXPECT_TRUE(found);
  d->parena = a0;
}

// Verify threaded mjc_candidatesTopo keeps maxuse_arena bounded instead of
// reserving half of a large arena, retries cleanly when the initial block slab
// overflows (matching serial output bit-for-bit and updating cand_block_hint),
// and emits mjWARN_CONTACTFULL when the arena is exhausted (both zero-block and
// partial-block).
TEST_F(ContinuousCollisionTest, CandidatesThreadedSlabBoundedRetryAndFull) {
  static_assert(sizeof(mjcFlexPair) == 6 * sizeof(int),
                "mjcFlexPair has unexpected padding");
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <size memory="64M"/>
    <worldbody>
      <flexcomp name="a" type="grid" dim="2" count="7 7 1"
                spacing="0.01 0.01 0.01" radius="0.004" mass="0.1"
                pos="0 0 0.05">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="b" type="grid" dim="2" count="7 7 1"
                spacing="0.01 0.01 0.01" radius="0.004" mass="0.1"
                pos="0.002 0.002 0.051">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr ds = MakeData(m);
  MjDataPtr dt = MakeData(m);
  mj_forward(m.get(), ds.get());
  mj_forward(m.get(), dt.get());
  mju_threadpool(dt.get(), 4);

  int nfv = m->nflexvert;
  int flist[2] = {0, 1};
  int fxadr[2] = {0, m->flex_vertnum[0]};
  std::vector<int> fidx(nfv), pt2flex(nfv);
  std::vector<mjtNum> x(3 * nfv), radii(nfv, (mjtNum)0.004);
  for (int v = 0; v < nfv; v++) {
    fidx[v] = v;
    pt2flex[v] = v >= fxadr[1] ? 1 : 0;
    for (int c = 0; c < 3; c++) x[3 * v + c] = ds->flexvert_xpos[3 * v + c];
  }

  // 1. Small query keeps peak arena usage well below 10% of the 64M arena.
  size_t a0 = dt->parena;
  dt->maxuse_arena = 0;
  mjcFlexPair* small_ptr = nullptr;
  int n_small =
      mjc_candidates(m.get(), dt.get(), x.data(), nullptr, nullptr, nullptr,
                     nullptr, 0, 0, radii.data(), (mjtNum)0.009, (mjtNum)0.003,
                     x.data(), x.data(), (mjtNum)0.003, nfv, nfv, fidx.data(),
                     nullptr, flist, fxadr, 2, pt2flex.data(), &small_ptr);
  EXPECT_GT(n_small, 0);
  EXPECT_LT(dt->maxuse_arena, dt->narena / 10);
  dt->parena = a0;

  // 2. Large query overflows the initial slab, retries bit-exactly vs serial,
  // and caches the hint on mjcCandTopo for subsequent calls.
  std::vector<mjtNum> radii_big(nfv, (mjtNum)0.1);
  size_t as0 = ds->parena;
  mjcFlexPair* ser_ptr = nullptr;
  int n_ser =
      mjc_candidates(m.get(), ds.get(), x.data(), nullptr, nullptr, nullptr,
                     nullptr, 0, 0, radii_big.data(), (mjtNum)0.2, (mjtNum)0.2,
                     x.data(), x.data(), (mjtNum)0.2, nfv, nfv, fidx.data(),
                     nullptr, flist, fxadr, 2, pt2flex.data(), &ser_ptr);
  ASSERT_GT(n_ser, 10000);
  std::vector<mjcFlexPair> ser_copy(ser_ptr, ser_ptr + n_ser);
  ds->parena = as0;

  mj_markStack(dt.get());
  mjcCandTopo topo;
  mjc_candTopoInit(m.get(), dt.get(), &topo, nfv, fidx.data(), nullptr, flist,
                   fxadr, 2);
  EXPECT_EQ(topo.cand_block_hint, 0u);
  dt->maxuse_arena = 0;
  mjcFlexPair* thr_ptr = nullptr;
  int n_thr = mjc_candidatesTopo(
      m.get(), dt.get(), x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
      radii_big.data(), (mjtNum)0.2, (mjtNum)0.2, x.data(), x.data(),
      (mjtNum)0.2, nfv, nfv, fidx.data(), nullptr, flist, fxadr, 2,
      pt2flex.data(), &topo, &thr_ptr);
  ASSERT_EQ(n_thr, n_ser);
  EXPECT_EQ(std::memcmp(ser_copy.data(), thr_ptr,
                        sizeof(mjcFlexPair) * static_cast<size_t>(n_ser)),
            0);
  EXPECT_GT(topo.cand_block_hint, 128u);
  size_t peak_after_retry = dt->maxuse_arena;
  EXPECT_LT(peak_after_retry, dt->narena / 10);
  EXPECT_EQ(dt->warning[mjWARN_CONTACTFULL].number, 0);
  dt->parena = a0;

  // Second call reuses the cached hint. If `used` landed in (cap - nu, cap],
  // cand_block_hint = used + nu can grow the slab by up to nu - 1 blocks.
  size_t hint_after_retry = topo.cand_block_hint;
  mjcFlexPair* thr_ptr2 = nullptr;
  int n_thr2 = mjc_candidatesTopo(
      m.get(), dt.get(), x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
      radii_big.data(), (mjtNum)0.2, (mjtNum)0.2, x.data(), x.data(),
      (mjtNum)0.2, nfv, nfv, fidx.data(), nullptr, flist, fxadr, 2,
      pt2flex.data(), &topo, &thr_ptr2);
  ASSERT_EQ(n_thr2, n_ser);
  EXPECT_EQ(std::memcmp(ser_copy.data(), thr_ptr2,
                        sizeof(mjcFlexPair) * static_cast<size_t>(n_ser)),
            0);
  EXPECT_EQ(topo.cand_block_hint, hint_after_retry);
  constexpr size_t kCandBlockBytes =
      (64 * sizeof(mjcFlexPair) + 2 * sizeof(int) + alignof(mjcFlexPair) - 1) &
      ~(alignof(mjcFlexPair) - 1);
  EXPECT_LE(dt->maxuse_arena,
            peak_after_retry + static_cast<size_t>(nfv) * kCandBlockBytes);
  dt->parena = a0;
  mj_freeStack(dt.get());

  // 3. Partial-block exhaustion under tight arena emits mjWARN_CONTACTFULL and
  // still merges the collected candidates.
  mock_warning_handler.ExpectWarnings("IPC: arena full after");
  mock_warning_handler.ExpectWarnings("Too many contacts");
  dt->warning[mjWARN_CONTACTFULL].number = 0;
  mj_markStack(dt.get());
  size_t avail = dt->narena - dt->pstack - dt->parena;
  constexpr size_t kPartialKeep = 32768;
  ASSERT_GT(avail, kPartialKeep);
  mj_stackAllocByte(dt.get(), avail - kPartialKeep, 1);
  mjcFlexPair* part_ptr = nullptr;
  int n_part =
      mjc_candidates(m.get(), dt.get(), x.data(), nullptr, nullptr, nullptr,
                     nullptr, 0, 0, radii_big.data(), (mjtNum)0.2, (mjtNum)0.2,
                     x.data(), x.data(), (mjtNum)0.2, nfv, nfv, fidx.data(),
                     nullptr, flist, fxadr, 2, pt2flex.data(), &part_ptr);
  mj_freeStack(dt.get());
  dt->parena = a0;
  EXPECT_GT(n_part, 0);
  EXPECT_LT(n_part, n_ser);
  EXPECT_NE(part_ptr, nullptr);
  EXPECT_EQ(dt->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_EQ(dt->warning[mjWARN_CONTACTFULL].lastinfo, n_part + 1);

  // 4. Zero-block exhaustion (maxblocks == 0) emits mjWARN_CONTACTFULL cleanly.
  // Step keep down by 2048 B (< 2*sizeof(candBlock) + frame) on a 1-worker pool
  // so the loop lands inside the maxblocks == 0 window in both opt and ASan.
  MjDataPtr dt1 = MakeData(m);
  mj_forward(m.get(), dt1.get());
  mju_threadpool(dt1.get(), 1);
  size_t a1 = dt1->parena;
  mj_markStack(dt1.get());
  mjcCandTopo topo1;
  mjc_candTopoInit(m.get(), dt1.get(), &topo1, nfv, fidx.data(), nullptr, flist,
                   fxadr, 2);
  int n_zero = -1;
  mjcFlexPair* zero_ptr = nullptr;
  for (size_t keep = 18432; keep >= 6144; keep -= 2048) {
    dt1->warning[mjWARN_CONTACTFULL].number = 0;
    mj_markStack(dt1.get());
    size_t cur_avail = dt1->narena - dt1->pstack - dt1->parena;
    ASSERT_GT(cur_avail, keep);
    mj_stackAllocByte(dt1.get(), cur_avail - keep, 1);
    n_zero = mjc_candidatesTopo(
        m.get(), dt1.get(), x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
        radii_big.data(), (mjtNum)0.2, (mjtNum)0.2, x.data(), x.data(),
        (mjtNum)0.2, nfv, nfv, fidx.data(), nullptr, flist, fxadr, 2,
        pt2flex.data(), &topo1, &zero_ptr);
    mj_freeStack(dt1.get());
    dt1->parena = a1;
    if (n_zero == 0) break;
  }
  mj_freeStack(dt1.get());
  EXPECT_EQ(n_zero, 0);
  EXPECT_EQ(zero_ptr, nullptr);
  EXPECT_EQ(dt1->warning[mjWARN_CONTACTFULL].number, 1);
  EXPECT_EQ(dt1->warning[mjWARN_CONTACTFULL].lastinfo, 1);
}

// Verify mjc_candTopoBindAdhReach expands only VERT_TRI and VERT_GEOM to
// max(bo + pb, adh) without inflating EDGE_EDGE, CORNER_TRI, or GEOM_EDGE_EDGE,
// preserves non-sticky third-flex VERT_TRI occlusion candidates, handles
// single-vertex B/C triangle reach and large (> thresh) adhesive reach, stays
// bit-exact when NULL or all-zero, and preserves pairBandUpper soundness when
// a non-uniform target flex contains zero-radius triangles.
TEST_F(ContinuousCollisionTest, CandidatesAdhReachDecoupledAndPairBandUpper) {
  static_assert(sizeof(mjcFlexPair) == 6 * sizeof(int),
                "mjcFlexPair has unexpected padding");
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.1"/>
      <geom name="block" type="box" size="0.05 0.05 0.01" pos="0.2 0 -0.01"/>
      <flexcomp name="t1" type="grid" dim="2" count="3 3 1"
                spacing="0.01 0.01 0.01" radius="0.0006" mass="0.05"
                pos="0 0 0.003">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="t2" type="grid" dim="2" count="3 3 1"
                spacing="0.01 0.01 0.01" radius="0.0006" mass="0.05"
                pos="0.002 0.002 0.006">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="boxf" type="grid" dim="2" count="3 3 1"
                spacing="0.01 0.01 0.01" radius="0.001" mass="0.05"
                pos="0.25 0.05 0.003">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nfd = 3;
  int flist[3] = {0, 1, 2};
  int fxadr[3] = {0, m->flex_vertnum[0],
                  m->flex_vertnum[0] + m->flex_vertnum[1]};
  int nfv = fxadr[2] + m->flex_vertnum[2];
  std::vector<int> fidx(nfv), pt2flex(nfv);
  std::vector<mjtNum> x(3 * nfv), rad(nfv);
  for (int k = 0; k < nfd; k++) {
    int va = m->flex_vertadr[k];
    for (int lv = 0; lv < m->flex_vertnum[k]; lv++) {
      int v = fxadr[k] + lv;
      fidx[v] = v;
      pt2flex[v] = k;
      rad[v] = m->flex_radius[k];
      for (int c = 0; c < 3; c++)
        x[3 * v + c] = d->flexvert_xpos[3 * (va + lv) + c];
    }
  }

  auto query = [&](const mjtNum* adh_ptr, const mjtNum* r_ptr, mjtNum thresh,
                   mjtNum tg, mjtNum ghat) {
    size_t a0 = d->parena;
    mj_markStack(d.get());
    mjcCandTopo topo;
    mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr, flist,
                     fxadr, nfd);
    if (adh_ptr) mjc_candTopoBindAdhReach(&topo, adh_ptr);
    std::vector<mjtNum> gv(3 * 64), ge(6 * 64);
    std::vector<int> gvg(64), geg(64);
    mjc_candTopoBindGeomBuf(&topo, gv.data(), ge.data(), gvg.data(), geg.data(),
                            64, 64);
    mjcFlexPair* ptr = nullptr;
    int nc = mjc_candidatesTopo(
        m.get(), d.get(), x.data(), nullptr, nullptr, nullptr, nullptr, 0, 0,
        r_ptr, thresh, tg, x.data(), x.data(), ghat, nfv, nfv, fidx.data(),
        nullptr, flist, fxadr, nfd, pt2flex.data(), &topo, &ptr);
    std::vector<mjcFlexPair> out(ptr, ptr + nc);
    mj_freeStack(d.get());
    d->parena = a0;
    return out;
  };

  // All-zero adh_reach matches NULL bit-for-bit.
  std::vector<mjtNum> adh_zero(nfv, 0);
  auto c_null =
      query(nullptr, rad.data(), (mjtNum)0.009, (mjtNum)0.003, (mjtNum)0.003);
  auto c_zero = query(adh_zero.data(), rad.data(), (mjtNum)0.009, (mjtNum)0.003,
                      (mjtNum)0.003);
  ASSERT_EQ(c_null.size(), c_zero.size());
  if (!c_null.empty()) {
    EXPECT_EQ(std::memcmp(c_null.data(), c_zero.data(),
                          c_null.size() * sizeof(mjcFlexPair)),
              0);
  }

  // t1 and t2 are 3 mm apart (> 1.8 mm normal cutoff, < 4.6 mm adhesive reach);
  // t1 is 3 mm above floor; boxf is 3 mm above static box and 3 mm above floor.
  // With adh_reach = 4.6 mm on t1 (and boxf), VERT_TRI and VERT_GEOM are
  // emitted, while EDGE_EDGE, CORNER_TRI, and GEOM_EDGE_EDGE stay 0.
  std::vector<mjtNum> adh(nfv, (mjtNum)0.0046);
  // Leave t2 unbonded (0) to verify non-sticky third-flex VERT_TRI is still
  // emitted against bonded t1 up to 4.6 mm.
  for (int lv = 0; lv < m->flex_vertnum[1]; lv++) adh[fxadr[1] + lv] = 0;
  auto c_adh = query(adh.data(), rad.data(), (mjtNum)0.009, (mjtNum)0.003,
                     (mjtNum)0.003);
  int n_vt = 0, n_ee = 0, n_vg_plane = 0, n_vg_box = 0, n_ct = 0, n_ge = 0;
  for (const mjcFlexPair& p : c_adh) {
    if (p.type == mjcFLEX_VERT_TRI) n_vt++;
    if (p.type == mjcFLEX_EDGE_EDGE) n_ee++;
    if (p.type == mjcFLEX_VERT_GEOM && p.g == 0) n_vg_plane++;
    if (p.type == mjcFLEX_VERT_GEOM && p.g == 1) n_vg_box++;
    if (p.type == mjcGEOM_CORNER_TRI) n_ct++;
    if (p.type == mjcGEOM_EDGE_EDGE) n_ge++;
  }
  EXPECT_GT(n_vt, 0);
  EXPECT_EQ(n_ee, 0);
  EXPECT_GT(n_vg_plane, 0);
  EXPECT_GT(n_vg_box, 0);
  EXPECT_EQ(n_ct, 0);
  EXPECT_EQ(n_ge, 0);

  // Compare against legacy radii inflation (crad = rad + 0.004): decoupled
  // reach eliminates the spurious EDGE_EDGE, CORNER_TRI, and GEOM_EDGE_EDGE
  // inflation (boxf straddles block's top corner and edges, so these checks are
  // non-vacuous).
  std::vector<mjtNum> crad(nfv);
  for (int v = 0; v < nfv; v++)
    crad[v] = rad[v] + (adh[v] > 0 ? (mjtNum)0.004 : 0);
  auto c_old =
      query(nullptr, crad.data(), (mjtNum)0.009, (mjtNum)0.005, (mjtNum)0.005);
  int n_ee_old = 0, n_ct_old = 0, n_ge_old = 0;
  for (const mjcFlexPair& p : c_old) {
    if (p.type == mjcFLEX_EDGE_EDGE) n_ee_old++;
    if (p.type == mjcGEOM_CORNER_TRI) n_ct_old++;
    if (p.type == mjcGEOM_EDGE_EDGE) n_ge_old++;
  }
  EXPECT_GT(n_ee_old, 0);
  EXPECT_GT(n_ct_old, 0);
  EXPECT_GT(n_ge_old, 0);
  EXPECT_LT(c_adh.size(), c_old.size());

  // Asymmetric single-vertex reach on a B or C vertex of t1's center triangles
  // (with vertex A and all of t2 at 0) still emits VERT_TRI against t2 at 3 mm.
  std::vector<mjtNum> adh_bc(nfv, 0);
  const int t1_center = fxadr[0] + 4;
  adh_bc[t1_center] = (mjtNum)0.0046;
  auto c_bc = query(adh_bc.data(), rad.data(), (mjtNum)0.009, (mjtNum)0.003,
                    (mjtNum)0.003);
  bool found_bc_vt = false;
  for (const mjcFlexPair& p : c_bc) {
    if (p.type == mjcFLEX_VERT_TRI && pt2flex[p.idx[0]] == 1 &&
        adh_bc[p.idx[1]] == 0 &&
        (p.idx[2] == t1_center || p.idx[3] == t1_center)) {
      found_bc_vt = true;
    }
  }
  EXPECT_TRUE(found_bc_vt);

  // Moving t2 to 6 mm above t1 (> 4.6 mm, < 13.8 mm legacy cutoff) drops VT.
  for (int lv = 0; lv < m->flex_vertnum[1]; lv++) {
    x[3 * (fxadr[1] + lv) + 2] = (mjtNum)0.009;
  }
  auto c_far = query(adh.data(), rad.data(), (mjtNum)0.009, (mjtNum)0.003,
                     (mjtNum)0.003);
  int n_vt_far = 0;
  for (const mjcFlexPair& p : c_far) {
    if (p.type == mjcFLEX_VERT_TRI) n_vt_far++;
  }
  EXPECT_EQ(n_vt_far, 0);

  // Raising t1 to 15 mm above floor with adh_reach = 20 mm (> thresh = 9 mm)
  // still emits VERT_GEOM against plane (and boxf at 15 mm against box).
  for (int lv = 0; lv < m->flex_vertnum[0]; lv++) {
    x[3 * (fxadr[0] + lv) + 2] = (mjtNum)0.015;
    adh[fxadr[0] + lv] = (mjtNum)0.020;
  }
  for (int lv = 0; lv < m->flex_vertnum[2]; lv++) {
    x[3 * (fxadr[2] + lv) + 2] = (mjtNum)0.015;
    adh[fxadr[2] + lv] = (mjtNum)0.020;
  }
  auto c_long = query(adh.data(), rad.data(), (mjtNum)0.009, (mjtNum)0.003,
                      (mjtNum)0.003);
  int n_vg_long_plane = 0, n_vg_long_box = 0;
  for (const mjcFlexPair& p : c_long) {
    if (p.type == mjcFLEX_VERT_GEOM && p.g == 0) n_vg_long_plane++;
    if (p.type == mjcFLEX_VERT_GEOM && p.g == 1) n_vg_long_box++;
  }
  EXPECT_GT(n_vg_long_plane, 0);
  EXPECT_GT(n_vg_long_box, 0);

  // Non-uniform target flex with one tiny positive vertex and zero-radius
  // triangles: pairBand4 ignores zero radii, so a 5 mm query vertex keeps band
  // 5 mm (m0 = 10 mm) and must not be clipped to min(5, 1) = 1 mm (m0 = 6 mm).
  std::vector<mjtNum> x_nu(3 * nfv), r_nu(nfv, 0);
  for (int k = 0; k < nfd; k++) {
    int va = m->flex_vertadr[k];
    for (int lv = 0; lv < m->flex_vertnum[k]; lv++) {
      int v = fxadr[k] + lv;
      for (int c = 0; c < 3; c++) {
        x_nu[3 * v + c] = d->flexvert_xpos[3 * (va + lv) + c];
      }
    }
  }
  for (int lv = 0; lv < m->flex_vertnum[0]; lv++)
    r_nu[fxadr[0] + lv] = (mjtNum)0.005;
  r_nu[fxadr[1] + 0] = (mjtNum)0.001;  // all other vertices of t2 stay 0
  for (int lv = 0; lv < m->flex_vertnum[1]; lv++) {
    x_nu[3 * (fxadr[1] + lv) + 2] =
        (mjtNum)0.011;  // 8 mm above t1 (6 < 8 < 10)
  }
  x = x_nu;
  auto c_nu =
      query(nullptr, r_nu.data(), (mjtNum)0.05, (mjtNum)0.05, (mjtNum)0.02);
  bool found_zero_tri = false;
  for (const mjcFlexPair& p : c_nu) {
    if (p.type == mjcFLEX_VERT_TRI && pt2flex[p.idx[0]] == 0 &&
        pt2flex[p.idx[1]] == 1 && r_nu[p.idx[1]] == 0 && r_nu[p.idx[2]] == 0 &&
        r_nu[p.idx[3]] == 0) {
      found_zero_tri = true;
    }
  }
  EXPECT_TRUE(found_zero_tri);
}

TEST_F(ContinuousCollisionTest, SpeculativePlaneLargeMeshMulticcdDisabled) {
  // 400-gon prism whose multicontact scratch far exceeds mjc_ccdSize(0, 0, 35).
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.01">
      <flag speculative="enable" multiccd="disable"/>
    </option>
    <asset>
      <mesh name="disk" builtin="cone" params="400 1" scale="0.5 0.5 0.1"/>
    </asset>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1"/>
      <body pos="0 0 0.3">
        <freejoint/>
        <geom name="disk" type="mesh" mesh="disk"/>
      </body>
      <body pos="3 0 0.3">
        <freejoint/>
        <geom name="box" type="box" size="0.1 0.1 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  mjModel* m = Load(kXml);
  ASSERT_THAT(m, NotNull());
  ASSERT_GE(m->npolygonmax, 400);
  mjData* d = mj_makeData(m);
  ASSERT_THAT(d, NotNull());

  // Move disk toward the floor without current overlap to hit speculative CCD.
  d->qvel[2] = -50;
  mj_step(m, d);
  EXPECT_GE(d->ncon, 1);
  EXPECT_LE(d->ncon, 4);

  // Direct mjc_advanceGeomPair on a plane-box pair with a primitive-sized
  // buffer must not write past the buffer even when the model has a large mesh.
  mj_resetData(m, d);
  int g_floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  int g_box = mj_name2id(m, mjOBJ_GEOM, "box");
  d->qvel[8] = -50;
  mj_kinematics(m, d);
  mj_comPos(m, d);

  constexpr size_t kCanaryBytes = 256;
  constexpr uint8_t kCanary = 0xA5;
  size_t prim_size = mjc_ccdSize(0, 0, m->opt.ccd_iterations);
  std::vector<uint8_t> ccd_buf(prim_size + kCanaryBytes, kCanary);
  mjPreContact con[4];
  int ncon = mjc_advanceGeomPair(m, d, g_floor, g_box, 0, con, ccd_buf.data());
  EXPECT_EQ(ncon, 4);
  for (size_t i = prim_size; i < ccd_buf.size(); ++i) {
    EXPECT_EQ(ccd_buf[i], kCanary) << "canary overwritten at byte " << i;
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST_F(ContinuousCollisionTest, DirectedConservativeAdvancement) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="box" type="box" size="0.01 0.01 0.005" pos="0 0 -0.005045"/>
      <geom name="cyl" type="cylinder" size="0.01 0.005" pos="0.1 0 -0.005045"/>
      <geom name="plane" type="plane" size="1 1 0.01" pos="0 0 -0.000045"/>
      <geom name="sphere" type="sphere" size="0.005" pos="0.2 0 -0.005045"/>
      <geom name="capsule" type="capsule" size="0.005 0.01" pos="0.3 0 -0.005045"
            quat="0.7071068 0 0.7071068 0"/>
      <flexcomp name="a" type="grid" count="2 2 1" spacing="0.01 0.01 1"
                radius="0.000018" mass="0.01">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="b" type="grid" count="2 2 1" spacing="0.01 0.01 1"
                radius="0.000018" mass="0.01" pos="0 0 0.000045">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // 4 vertices of flex 0 (z = 0) and 4 vertices of flex 1 (z = 45 um).
  // GridData iterates ix outer, iy inner, so edges (0, 2) and (4, 6) are
  // X-aligned along y = -0.005 and stay overlapping under a +5 mm +X slide.
  const int nfv = m->nflexvert;
  ASSERT_EQ(nfv, 8);
  std::vector<mjtNum> x(3 * nfv), radii(nfv, 0.000018);
  std::vector<int> pt2flex(nfv);
  for (int v = 0; v < nfv; ++v) {
    for (int c = 0; c < 3; ++c) x[3 * v + c] = d->flexvert_xpos[3 * v + c];
    pt2flex[v] = (v < 4) ? 0 : 1;
  }

  // Test both FLEX_VERT_TRI (v4 over tri 0-1-2) and FLEX_EDGE_EDGE (X-aligned
  // e 4-6 over e 0-2) at g0 = 45 um.
  mjcFlexPair cand[2] = {
      {mjcFLEX_VERT_TRI, {4, 0, 1, 2}, -1},
      {mjcFLEX_EDGE_EDGE, {4, 6, 0, 2}, -1},
  };
  mjtNum cgap[2] = {0.000045, 0.000045};
  int appr[2] = {0, 0};
  mjtNum toi[2] = {0, 0};

  // 1) Parallel sliding: flex 1 moves +5 mm along +X (l_iso >> 0.8*g0,
  // l_dir=0).
  std::vector<mjtNum> dxw(3 * nfv, 0);
  for (int v = 4; v < 8; ++v) dxw[3 * v + 0] = 0.005;
  mjtNum alpha =
      mjc_advance(m.get(), d.get(), x.data(), dxw.data(), nullptr, nullptr,
                  radii.data(), nfv, cand, 2, cgap, pt2flex.data(), appr, toi);
  EXPECT_MJTNUM_EQ(alpha, 1);
  EXPECT_EQ(appr[0], 0);
  EXPECT_EQ(appr[1], 0);
  EXPECT_MJTNUM_EQ(toi[0], 1);
  EXPECT_MJTNUM_EQ(toi[1], 1);

  // 2) Separating along +Z by 5 mm.
  std::fill(dxw.begin(), dxw.end(), 0);
  for (int v = 4; v < 8; ++v) dxw[3 * v + 2] = 0.005;
  alpha =
      mjc_advance(m.get(), d.get(), x.data(), dxw.data(), nullptr, nullptr,
                  radii.data(), nfv, cand, 2, cgap, pt2flex.data(), appr, toi);
  EXPECT_MJTNUM_EQ(alpha, 1);
  EXPECT_EQ(appr[0], 0);
  EXPECT_EQ(appr[1], 0);

  // 3) Coherent inter-flex motion: both flexes move (+5 mm, 0, +5 mm).
  std::fill(dxw.begin(), dxw.end(), 0);
  for (int v = 0; v < 8; ++v) {
    dxw[3 * v + 0] = 0.005;
    dxw[3 * v + 2] = 0.005;
  }
  alpha =
      mjc_advance(m.get(), d.get(), x.data(), dxw.data(), nullptr, nullptr,
                  radii.data(), nfv, cand, 2, cgap, pt2flex.data(), appr, toi);
  EXPECT_MJTNUM_EQ(alpha, 1);
  EXPECT_EQ(appr[0], 0);
  EXPECT_EQ(appr[1], 0);

  // 4) Oblique approach: flex 1 moves +5 mm along +X and -40 um along -Z into
  // the 45 um gap (both candidates stay overlapped and throttle near 0.90).
  std::fill(dxw.begin(), dxw.end(), 0);
  for (int v = 4; v < 8; ++v) {
    dxw[3 * v + 0] = 0.005;
    dxw[3 * v + 2] = -0.000040;
  }
  alpha =
      mjc_advance(m.get(), d.get(), x.data(), dxw.data(), nullptr, nullptr,
                  radii.data(), nfv, cand, 2, cgap, pt2flex.data(), appr, toi);
  EXPECT_EQ(appr[0], 1);
  EXPECT_EQ(appr[1], 1);
  EXPECT_GT(toi[0], 0.85);
  EXPECT_LT(toi[0], 0.95);
  EXPECT_GT(toi[1], 0.85);
  EXPECT_LT(toi[1], 0.95);
  EXPECT_GT(alpha, 0.85);
  EXPECT_LT(alpha, 0.95);
  // Gap at alpha stays at or above the 20% floor (9 um).
  EXPECT_GE(0.000045 - alpha * 0.000040, 0.2 * 0.000045 - MjTol(1e-12, 1e-7));

  // 4b) Asymmetric per-vertex dxw in a tilted (non-axis-aligned) frame:
  // exercises min/max normal projections in dirClosingRate.
  const mjtNum cs = std::cos(0.6), sn = std::sin(0.6);
  std::vector<mjtNum> x_rot(3 * nfv), dx_rot(3 * nfv, 0);
  for (int v = 0; v < nfv; ++v) {
    mjtNum px = x[3 * v + 0], py = x[3 * v + 1], pz = x[3 * v + 2];
    x_rot[3 * v + 0] = cs * px - sn * pz;
    x_rot[3 * v + 1] = py;
    x_rot[3 * v + 2] = sn * px + cs * pz;
  }
  // Rotate tangential +5 mm slide into tilted frame, plus asymmetric normal
  // motion (vertex 2 moves +80 um and vertex 4 moves -20 um along tilted
  // normal) so both candidates genuinely close past the 20% floor.
  for (int v = 4; v < 8; ++v) {
    dx_rot[3 * v + 0] = cs * 0.005;
    dx_rot[3 * v + 2] = sn * 0.005;
  }
  dx_rot[3 * 2 + 0] -= sn * 0.000080;
  dx_rot[3 * 2 + 2] += cs * 0.000080;
  dx_rot[3 * 4 + 0] += sn * 0.000020;
  dx_rot[3 * 4 + 2] -= cs * 0.000020;
  alpha = mjc_advance(m.get(), d.get(), x_rot.data(), dx_rot.data(), nullptr,
                      nullptr, radii.data(), nfv, cand, 2, cgap, pt2flex.data(),
                      appr, toi);
  EXPECT_EQ(appr[0], 1);
  EXPECT_EQ(appr[1], 1);
  EXPECT_LT(toi[0], 1.0);
  EXPECT_LT(toi[1], 1.0);

  // 5) Static-geom pair types: FLEX_VERT_GEOM (box/plane/sphere/capsule),
  // GEOM_CORNER_TRI, GEOM_EDGE_EDGE, GEOM_CORNER_EDGE (all 45 um below flex 0,
  // positioned inside the +5 mm +X swept overlap).
  mjtNum gv[6] = {0.001, -0.004, -0.000045, 0.002, -0.005, -0.000045};
  mjtNum ge[6] = {0.001, -0.005, -0.000045, 0.004, -0.005, -0.000045};
  mjcFlexPair gcand[4] = {
      {mjcFLEX_VERT_GEOM, {0, -1, -1, -1}, 0},
      {mjcGEOM_CORNER_TRI, {0, 0, 1, 2}, 0},
      {mjcGEOM_EDGE_EDGE, {0, 0, 2, -1}, 0},
      {mjcGEOM_CORNER_EDGE, {1, 0, 2, -1}, 0},
  };
  mjtNum gcgap[4] = {0.000045, 0.000045, 0.000045, 0.000045};
  int gappr[4] = {0, 0, 0, 0};
  mjtNum gtoi[4] = {0, 0, 0, 0};
  // Parallel sliding of flex 0 (+5 mm in +X): all 4 skip without throttling.
  std::fill(dxw.begin(), dxw.end(), 0);
  for (int v = 0; v < 4; ++v) dxw[3 * v + 0] = 0.005;
  alpha =
      mjc_advance(m.get(), d.get(), x.data(), dxw.data(), gv, ge, radii.data(),
                  nfv, gcand, 4, gcgap, pt2flex.data(), gappr, gtoi);
  EXPECT_MJTNUM_EQ(alpha, 1);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(gappr[i], 0);
    EXPECT_MJTNUM_EQ(gtoi[i], 1);
  }
  // Oblique approach of flex 0 (+5 mm in +X, -40 um in -Z): all 4 throttle.
  for (int v = 0; v < 4; ++v) dxw[3 * v + 2] = -0.000040;
  alpha =
      mjc_advance(m.get(), d.get(), x.data(), dxw.data(), gv, ge, radii.data(),
                  nfv, gcand, 4, gcgap, pt2flex.data(), gappr, gtoi);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(gappr[i], 1);
    EXPECT_GT(gtoi[i], 0.85);
    EXPECT_LT(gtoi[i], 0.95);
  }

  // 5b) Additional closed-form convex geoms: plane (g=2), sphere (g=3),
  // capsule (g=4). Place v0, v1, v2 directly 45 um above each apex.
  std::vector<mjtNum> x_g = x;
  x_g[0] = 0.0;
  x_g[1] = 0.0;
  x_g[2] = 0.0;
  x_g[3] = 0.2;
  x_g[4] = 0.0;
  x_g[5] = 0.0;
  x_g[6] = 0.3;
  x_g[7] = 0.0;
  x_g[8] = 0.0;
  mjcFlexPair pcand[3] = {
      {mjcFLEX_VERT_GEOM, {0, -1, -1, -1}, 2},
      {mjcFLEX_VERT_GEOM, {1, -1, -1, -1}, 3},
      {mjcFLEX_VERT_GEOM, {2, -1, -1, -1}, 4},
  };
  mjtNum pcgap[3] = {0.000045, 0.000045, 0.000045};
  int pappr[3] = {0, 0, 0};
  mjtNum ptoi[3] = {0, 0, 0};
  // Tangential +X slide (along capsule axis, tangent to plane and sphere apex):
  std::fill(dxw.begin(), dxw.end(), 0);
  dxw[0] = 0.005;
  dxw[3] = 0.005;
  dxw[6] = 0.005;
  alpha = mjc_advance(m.get(), d.get(), x_g.data(), dxw.data(), nullptr,
                      nullptr, radii.data(), nfv, pcand, 3, pcgap,
                      pt2flex.data(), pappr, ptoi);
  EXPECT_MJTNUM_EQ(alpha, 1);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(pappr[i], 0);
  // Oblique approach: plane & capsule drop -40 um with +5 mm +X slide and
  // throttle near 0.90; sphere drops -50 um with +0.2 mm +X slide (accounting
  // for curvature) so it genuinely impacts and throttles.
  dxw[3] = 0.0002;
  dxw[2] = -0.000040;
  dxw[5] = -0.000050;
  dxw[8] = -0.000040;
  alpha = mjc_advance(m.get(), d.get(), x_g.data(), dxw.data(), nullptr,
                      nullptr, radii.data(), nfv, pcand, 3, pcgap,
                      pt2flex.data(), pappr, ptoi);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(pappr[i], 1);
    EXPECT_LT(ptoi[i], 1.0);
  }
  EXPECT_GT(ptoi[0], 0.85);
  EXPECT_LT(ptoi[0], 0.95);
  EXPECT_GT(ptoi[2], 0.85);
  EXPECT_LT(ptoi[2], 0.95);

  // 6) Iterative GJK geom (cylinder): falls back to isotropic l.
  std::vector<mjtNum> x_cyl = x;
  x_cyl[0] = 0.1;
  x_cyl[1] = 0.0;
  x_cyl[2] = 0.0;
  mjcFlexPair cyl_cand = {mjcFLEX_VERT_GEOM, {0, -1, -1, -1}, 1};
  mjtNum cyl_gap = 0.000045;
  int cyl_appr = 0;
  std::fill(dxw.begin(), dxw.end(), 0);
  dxw[0] = 0.005;
  alpha = mjc_advance(m.get(), d.get(), x_cyl.data(), dxw.data(), nullptr,
                      nullptr, radii.data(), nfv, &cyl_cand, 1, &cyl_gap,
                      pt2flex.data(), &cyl_appr, nullptr);
  EXPECT_EQ(cyl_appr, 1);
  EXPECT_LT(alpha, 1.0);

  // 7) Tight-gap & far-from-origin PtTri guards (strictly interior point):
  // world-coordinate closest-point rounding must never let crossing steps exit
  // at alpha = 1, while parallel slides still stay on the fast path.
  std::vector<mjtNum> x_far = x;
  const mjtNum x_off = MjEps(1.0, 0.5);
  const mjtNum far_gap = MjEps(1e-11, 1e-5);
  const mjtNum far_dz = MjEps(-2e-8, -1.5e-5);
  const mjtNum far_dx = MjEps(0.002, 0.003);
  for (int v = 0; v < nfv; ++v) x_far[3 * v + 0] += x_off;
  // Place v4 strictly inside triangle 0-1-2 at gap far_gap.
  x_far[3 * 4 + 0] = x_off - 0.002;
  x_far[3 * 4 + 1] = -0.002;
  x_far[3 * 4 + 2] = far_gap;
  int far_appr = 0;
  std::fill(dxw.begin(), dxw.end(), 0);
  dxw[3 * 4 + 0] = far_dx;
  // Parallel slide stays at alpha = 1 thanks to interior face-normal cert.
  alpha = mjc_advance(m.get(), d.get(), x_far.data(), dxw.data(), nullptr,
                      nullptr, radii.data(), nfv, &cand[0], 1, &far_gap,
                      pt2flex.data(), &far_appr, nullptr);
  EXPECT_MJTNUM_EQ(alpha, 1);
  EXPECT_EQ(far_appr, 0);
  // Crossing step must throttle and preserve the 20% floor.
  dxw[3 * 4 + 2] = far_dz;
  alpha = mjc_advance(m.get(), d.get(), x_far.data(), dxw.data(), nullptr,
                      nullptr, radii.data(), nfv, &cand[0], 1, &far_gap,
                      pt2flex.data(), &far_appr, nullptr);
  EXPECT_EQ(far_appr, 1);
  EXPECT_LT(alpha, 1.0);
  EXPECT_GE(far_gap + alpha * far_dz,
            (mjtNum)0.2 * far_gap - MjTol(1e-18, 5e-7));

  // 7b) Near-parallel SegSeg guard: when mjc_SegSeg hits the det <= 1e-8*a*e
  // parallel branch (picking s = 0 while the far end is 10x closer), the g_n
  // separation certificate detects the closer far end and refuses alpha = 1.
#ifndef mjUSESINGLE
  std::vector<mjtNum> x_par(3 * nfv, 0);
  x_par[3 * 0 + 0] = 0.0;
  x_par[3 * 0 + 1] = 0.0;
  x_par[3 * 0 + 2] = 0.0;
  x_par[3 * 2 + 0] = 0.01;
  x_par[3 * 2 + 1] = 0.0;
  x_par[3 * 2 + 2] = 0.0;
  x_par[3 * 4 + 0] = 0.0;
  x_par[3 * 4 + 1] = 0.0;
  x_par[3 * 4 + 2] = 1e-6;
  x_par[3 * 6 + 0] = 0.01;
  x_par[3 * 6 + 1] = 0.0;
  x_par[3 * 6 + 2] = 1e-7;
  mjtNum par_gap = 1e-6;
  int par_appr = 0;
  std::fill(dxw.begin(), dxw.end(), 0);
  dxw[3 * 4 + 0] = 0.005;
  dxw[3 * 4 + 2] = -2e-7;
  dxw[3 * 6 + 0] = 0.005;
  dxw[3 * 6 + 2] = -2e-7;
  alpha = mjc_advance(m.get(), d.get(), x_par.data(), dxw.data(), nullptr,
                      nullptr, radii.data(), nfv, &cand[1], 1, &par_gap,
                      pt2flex.data(), &par_appr, nullptr);
  EXPECT_EQ(par_appr, 1);
  EXPECT_LT(alpha, 0.5);
  EXPECT_GT(1e-7 - alpha * 2e-7, 0.0);
#endif

  // 8) Fast-translating same-flex cancellation guard: large coherent motion
  // plus small relative closing must still preserve the 20% gap floor.
  std::vector<int> same_flex(nfv, 0);
  std::fill(dxw.begin(), dxw.end(), 0);
  for (int v = 0; v < 8; ++v) {
    dxw[3 * v + 0] = 1.0;
    dxw[3 * v + 2] = 1.0;
  }
  for (int v = 4; v < 8; ++v) dxw[3 * v + 2] -= 0.000040;
  alpha = mjc_advance(m.get(), d.get(), x.data(), dxw.data(), nullptr, nullptr,
                      radii.data(), nfv, cand, 2, cgap, same_flex.data(), appr,
                      toi);
  EXPECT_EQ(appr[0], 1);
  EXPECT_EQ(appr[1], 1);
  EXPECT_GE(0.000045 - alpha * 0.000040, 0.2 * 0.000045 - MjTol(1e-12, 1e-7));
}

TEST_F(ContinuousCollisionTest, SweptAABBCullsPerpendicularFlexFlex) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <flexcomp name="mover" type="grid" count="2 2 1" spacing="0.001 0.001 1"
                radius="0.000018" mass="0.01">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="side" type="grid" count="2 2 1" spacing="0.001 0.001 1"
                radius="0.000018" mass="0.01" pos="0 0.003 0">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="ahead" type="grid" count="2 2 1" spacing="0.001 0.001 1"
                radius="0.000018" mass="0.01" pos="0.003 0 0">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="wide" type="grid" count="2 4 1" spacing="0.001 0.003 1"
                radius="0.000018" mass="0.01" pos="0.003 0 0.003">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="behind" type="grid" count="2 2 1" spacing="0.001 0.001 1"
                radius="0.000018" mass="0.01" pos="-0.003 0 0">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  const int nfd = m->nflex;
  ASSERT_EQ(nfd, 5);
  std::vector<int> flist = {0, 1, 2, 3, 4}, fxadr(nfd);
  int nfv = 0;
  for (int k = 0; k < nfd; ++k) {
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<mjtNum> x(3 * nfv), radii(nfv, 0.000018);
  std::vector<int> fidx(nfv), pt2flex(nfv);
  for (int k = 0; k < nfd; ++k) {
    for (int lv = 0; lv < m->flex_vertnum[k]; ++lv) {
      int pt = fxadr[k] + lv, vg = m->flex_vertadr[k] + lv;
      for (int c = 0; c < 3; ++c) x[3 * pt + c] = d->flexvert_xpos[3 * vg + c];
      fidx[pt] = pt;
      pt2flex[pt] = k;
    }
  }

  // Sweep mover +5 mm along +X: crosses ahead (x=3 mm), misses side (y=3 mm),
  // wide (z=3 mm), and behind (x=-3 mm).
  std::vector<mjtNum> dto = x;
  for (int lv = 0; lv < m->flex_vertnum[0]; ++lv) {
    dto[3 * (fxadr[0] + lv) + 0] += 0.005;
  }
  size_t a0 = d->parena;
  mj_markStack(d.get());
  mjcCandTopo topo;
  mjc_candTopoInit(m.get(), d.get(), &topo, nfv, fidx.data(), nullptr,
                   flist.data(), fxadr.data(), nfd);
  mjcFlexPair* cand = nullptr;
  int nc = mjc_candidatesTopo(m.get(), d.get(), x.data(), nullptr, nullptr,
                              nullptr, nullptr, 0, 0, radii.data(), 0.009,
                              0.003, x.data(), dto.data(), 0.003, nfv, nfv,
                              fidx.data(), nullptr, flist.data(), fxadr.data(),
                              nfd, pt2flex.data(), &topo, &cand);
  int hit_side = 0, hit_ahead = 0, hit_wide = 0, hit_behind = 0;
  for (int i = 0; i < nc; ++i) {
    int f0 = pt2flex[cand[i].idx[0]];
    int f1 = pt2flex[cand[i].type == mjcFLEX_VERT_TRI ? cand[i].idx[1]
                                                      : cand[i].idx[2]];
    if (f0 == 1 || f1 == 1) hit_side++;
    if (f0 == 2 || f1 == 2) hit_ahead++;
    if (f0 == 3 || f1 == 3) hit_wide++;
    if (f0 == 4 || f1 == 4) hit_behind++;
  }
  EXPECT_EQ(hit_side, 0);
  EXPECT_GT(hit_ahead, 0);
  EXPECT_EQ(hit_wide, 0);
  EXPECT_EQ(hit_behind, 0);
  d->parena = a0;

  // Sub-root-AABB overlap + stale BVH (x != d->flexvert_xpos): shift all flexes
  // by +20 mm in X while keeping BVH at flexvert_xpos, pull wide's outermost
  // negative-Y row (y = -0.0045) down to z = 0 so wide's root AABB overlaps
  // mover on X, Y, and Z (forcing fok_live == 1 and exercising dirBvhQueryBox,
  // fstale_{lo,hi}, and sweptAABBFFSep) while every triangle stays >= 1 mm from
  // mover's swept path in either Y or Z.
  std::vector<mjtNum> x_stale = x;
  for (int pt = 0; pt < nfv; ++pt) x_stale[3 * pt + 0] += 0.020;
  for (int lv = 0; lv < m->flex_vertnum[3]; ++lv) {
    int pt = fxadr[3] + lv;
    if (x_stale[3 * pt + 1] < -0.003) x_stale[3 * pt + 2] = 0.0;
  }
  std::vector<mjtNum> dto_stale = x_stale;
  for (int lv = 0; lv < m->flex_vertnum[0]; ++lv) {
    dto_stale[3 * (fxadr[0] + lv) + 0] += 0.005;
  }
  nc = mjc_candidatesTopo(m.get(), d.get(), x_stale.data(), nullptr, nullptr,
                          nullptr, nullptr, 0, 0, radii.data(), 0.009, 0.003,
                          x_stale.data(), dto_stale.data(), 0.003, nfv, nfv,
                          fidx.data(), nullptr, flist.data(), fxadr.data(), nfd,
                          pt2flex.data(), &topo, &cand);
  EXPECT_EQ(topo.fok_live[0 * nfd + 3], 1);
  hit_side = 0;
  hit_ahead = 0;
  hit_wide = 0;
  hit_behind = 0;
  for (int i = 0; i < nc; ++i) {
    int f0 = pt2flex[cand[i].idx[0]];
    int f1 = pt2flex[cand[i].type == mjcFLEX_VERT_TRI ? cand[i].idx[1]
                                                      : cand[i].idx[2]];
    if (f0 == 1 || f1 == 1) hit_side++;
    if (f0 == 2 || f1 == 2) hit_ahead++;
    if (f0 == 3 || f1 == 3) hit_wide++;
    if (f0 == 4 || f1 == 4) hit_behind++;
  }
  EXPECT_EQ(hit_side, 0);
  EXPECT_GT(hit_ahead, 0);
  EXPECT_EQ(hit_wide, 0);
  EXPECT_EQ(hit_behind, 0);
  d->parena = a0;

  // Coherent translation: all 5 flexes move +5 mm along +X -> 0 candidates.
  for (int pt = 0; pt < nfv; ++pt) dto[3 * pt + 0] = x[3 * pt + 0] + 0.005;
  nc = mjc_candidatesTopo(m.get(), d.get(), x.data(), nullptr, nullptr, nullptr,
                          nullptr, 0, 0, radii.data(), 0.009, 0.003, x.data(),
                          dto.data(), 0.003, nfv, nfv, fidx.data(), nullptr,
                          flist.data(), fxadr.data(), nfd, pt2flex.data(),
                          &topo, &cand);
  EXPECT_EQ(nc, 0);
  mj_freeStack(d.get());
  d->parena = a0;
}

// Runs eager descending-gi mjc_candidates as an oracle (bypassing bvhHasHit)
// and verifies lazy mjc_candidatesTopo parity, leaf-miss extraction skipping,
// and stack restoration on both single-threaded and threadpool mjData.
void VerifyStaticBroadphaseLeafPrecheck(const mjModel* m, mjData* d, mjData* dt,
                                        int g_inside, int g_near,
                                        bool test_clear_fg_bits) {
  int nfd = m->nflex;
  std::vector<int> flist(nfd), fxadr(nfd);
  int nfv = 0;
  for (int k = 0; k < nfd; ++k) {
    flist[k] = k;
    fxadr[k] = nfv;
    nfv += m->flex_vertnum[k];
  }
  std::vector<int> fidx(nfv), pt2flex(nfv);
  std::vector<mjtNum> x(3 * nfv), radii(nfv);
  for (int k = 0; k < nfd; ++k) {
    int va = m->flex_vertadr[k];
    for (int lv = 0; lv < m->flex_vertnum[k]; ++lv) {
      int pt = fxadr[k] + lv;
      fidx[pt] = pt;
      pt2flex[pt] = k;
      radii[pt] = m->flex_radius[k];
      for (int c = 0; c < 3; ++c) {
        x[3 * pt + c] = d->flexvert_xpos[3 * (va + lv) + c];
      }
    }
  }

  constexpr int gvcap = 64, gecap = 64;
  std::vector<mjtNum> egv(3 * gvcap, 0), ege(6 * gecap, 0);
  std::vector<int> egvg, egeg;
  int engv = 0, enge = 0;
  // Descending gi bypasses indexExternalGeomFeats so the reference skips
  // bvhHasHit.
  for (int gi = m->ngeom - 1; gi >= 0; --gi) {
    int nv = GeomVerts(m, d, gi, egv.data() + 3 * engv);
    int ne = GeomEdges(m, d, gi, ege.data() + 6 * enge);
    for (int i = 0; i < nv; ++i) egvg.push_back(gi);
    for (int i = 0; i < ne; ++i) egeg.push_back(gi);
    engv += nv;
    enge += ne;
  }
  size_t a0 = d->parena;
  mjcFlexPair* eptr = nullptr;
  int enc = mjc_candidates(m, d, x.data(), egv.data(), ege.data(), egvg.data(),
                           egeg.data(), engv, enge, radii.data(), (mjtNum)0.02,
                           (mjtNum)0.02, x.data(), x.data(), (mjtNum)0.01, nfv,
                           nfv, fidx.data(), nullptr, flist.data(),
                           fxadr.data(), nfd, pt2flex.data(), &eptr);
  ASSERT_GT(enc, 0);
  auto ekeys = SortedCandKeys(eptr, enc, egv.data(), ege.data());
  d->parena = a0;

  std::vector<bool> fg_modes = test_clear_fg_bits
                                   ? std::vector<bool>{false, true}
                                   : std::vector<bool>{false};
  for (bool clear_fg_bits : fg_modes) {
    for (mjData* cur : {d, dt}) {
      size_t p0 = cur->pstack;
      size_t ca0 = cur->parena;
      mj_markStack(cur);
      mjcCandTopo topo;
      mjc_candTopoInit(m, cur, &topo, nfv, fidx.data(), nullptr, flist.data(),
                       fxadr.data(), nfd);
      if (clear_fg_bits) {
        topo.fg_bits = nullptr;
        topo.fg_words = 0;
      }
      std::vector<mjtNum> lgv(3 * gvcap, 0), lge(6 * gecap, 0);
      std::vector<int> lgvg(gvcap, -1), lgeg(gecap, -1);
      mjc_candTopoBindGeomBuf(&topo, lgv.data(), lge.data(), lgvg.data(),
                              lgeg.data(), gvcap, gecap);
      mjcFlexPair* lptr = nullptr;
      int lnc = mjc_candidatesTopo(
          m, cur, x.data(), lgv.data(), lge.data(), lgvg.data(), lgeg.data(), 0,
          0, radii.data(), (mjtNum)0.02, (mjtNum)0.02, x.data(), x.data(),
          (mjtNum)0.01, nfv, nfv, fidx.data(), nullptr, flist.data(),
          fxadr.data(), nfd, pt2flex.data(), &topo, &lptr);
      EXPECT_EQ(lnc, enc);
      EXPECT_EQ(SortedCandKeys(lptr, lnc, lgv.data(), lge.data()), ekeys);
      for (int k = 0; k < nfd; ++k) {
        EXPECT_EQ(topo.geom_live[k], 1);
      }
      int s_inside = -1, s_near = -1;
      for (int s = 0; s < topo.nsg; ++s) {
        if (topo.sg_id[s] == g_inside) s_inside = s;
        if (g_near >= 0 && topo.sg_id[s] == g_near) s_near = s;
      }
      ASSERT_GE(s_inside, 0);
      EXPECT_EQ(topo.sg_extracted[s_inside], 0);
      if (g_near >= 0) {
        ASSERT_GE(s_near, 0);
        EXPECT_EQ(topo.sg_extracted[s_near], 1);
      }
      mj_freeStack(cur);
      EXPECT_EQ(cur->pstack, p0);
      cur->parena = ca0;
    }
  }
}

// Static-geom step-2 leaf-level BVH pre-check: a static mesh inside an
// L-shaped 1D rod's root AABB that misses every rod leaf is not lazily
// extracted, while a leaf-hitting box still matches eager mjc_candidates on
// 1 and 4 threads (exercising nfd == 1 buildFgList direct copy).
TEST_F(ContinuousCollisionTest, CandidatesStaticBroadphaseLeafPrecheckMiss) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tet" vertex="0 0 0  0.02 0 0  0 0.02 0  0 0 0.02"/>
    </asset>
    <worldbody>
      <geom name="inside_root" type="mesh" mesh="tet" pos="0.15 0.35 0"/>
      <geom name="near_box" type="box" size="0.01 0.01 0.01"
            pos="0.25 0.015 0"/>
      <geom name="far_box" type="box" size="0.01 0.01 0.01" pos="10 10 10"/>
      <flexcomp name="lrod" type="direct" dim="1" radius="0.004" mass="0.05"
                point="0 0 0  0.125 0 0  0.25 0 0  0.375 0 0  0.5 0 0
                       0.5 0.125 0  0.5 0.25 0  0.5 0.375 0  0.5 0.5 0"
                element="0 1  1 2  2 3  3 4  4 5  5 6  6 7  7 8">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  MjDataPtr dt = MakeData(m);
  mj_forward(m.get(), d.get());
  mj_forward(m.get(), dt.get());
  mju_threadpool(dt.get(), 4);

  int g_inside = mj_name2id(m.get(), mjOBJ_GEOM, "inside_root");
  int g_near = mj_name2id(m.get(), mjOBJ_GEOM, "near_box");
  int bvhadr = m->flex_bvhadr[0];
  ASSERT_GE(bvhadr, 0);
  const mjtNum* root = d->bvh_aabb_dyn + 6 * (bvhadr - m->nbvhstatic);
  for (int c = 0; c < 3; ++c) {
    EXPECT_LE(std::fabs(d->geom_xpos[3 * g_inside + c] - root[c]),
              root[3 + c] + 0.02);
  }

  VerifyStaticBroadphaseLeafPrecheck(m.get(), d.get(), dt.get(), g_inside,
                                     g_near, /*test_clear_fg_bits=*/false);
}

// Multi-flex (1D L-rod + 2D sheet) exercises both fg_bits != NULL and the
// fg_bits == NULL (nfd_live >= 2) buildFgList fallback on 1 and 4 threads, plus
// single-leaf BVH (nodeid[0] >= 0) handling in bvhHasHit.
TEST_F(ContinuousCollisionTest,
       CandidatesStaticBroadphaseMultiFlexAndFallback) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tet" vertex="0 0 0  0.02 0 0  0 0.02 0  0 0 0.02"/>
    </asset>
    <worldbody>
      <geom name="inside_root" type="mesh" mesh="tet" pos="0.15 0.35 0"/>
      <geom name="near_rod" type="box" size="0.01 0.01 0.01"
            pos="0.25 0.015 0"/>
      <geom name="near_tri" type="box" size="0.01 0.01 0.01"
            pos="0 -0.25 -0.014"/>
      <flexcomp name="lrod" type="direct" dim="1" radius="0.004" mass="0.05"
                point="0 0 0  0.125 0 0  0.25 0 0  0.375 0 0  0.5 0 0
                       0.5 0.125 0  0.5 0.25 0  0.5 0.375 0  0.5 0.5 0"
                element="0 1  1 2  2 3  3 4  4 5  5 6  6 7  7 8">
        <contact selfcollide="none"/>
      </flexcomp>
      <flexcomp name="tri" type="direct" dim="2" radius="0.002" mass="0.05"
                point="-0.03 -0.28 0  0.03 -0.28 0  0 -0.22 0"
                element="0 1 2">
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);
  MjDataPtr dt = MakeData(m);
  mj_forward(m.get(), d.get());
  mj_forward(m.get(), dt.get());
  mju_threadpool(dt.get(), 4);
  ASSERT_EQ(m->flex_elemnum[1], 1);  // single-leaf BVH

  int g_inside = mj_name2id(m.get(), mjOBJ_GEOM, "inside_root");
  VerifyStaticBroadphaseLeafPrecheck(m.get(), d.get(), dt.get(), g_inside,
                                     /*g_near=*/-1,
                                     /*test_clear_fg_bits=*/true);
}
}  // namespace
}  // namespace mujoco
