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

// Deterministic property-based tests for mjc_ccd (GJK/EPA), complementing the
// targeted unit tests in engine_collision_gjk_test.cc with randomized poses
// and independent analytical/dual invariants (mirroring
// engine_collision_box_fuzz_test.cc).
//
// Invariants checked (all under 0xA5-poisoned, canary-guarded scratch buffers):
//  - Dual support (KKT) optimality on separated pairs, witness containment,
//    swap symmetry, and dist_cutoff early exit across all 6 convex geom types.
//  - Translation bracketing on penetrating pairs: shifting along the returned
//    normal by 1.02*|d| separates and by 0.98*|d| stays overlapping.
//  - Depth continuity and normal stability across the margin-shrink GJK to EPA
//    transition for sphere-hull and capsule-hull sweeps.
//  - Oblique nearly-parallel box tilts, guaranteed-overlap boxes/box-meshes,
//    and thin crossed beams (up to 20:1) against exact 15-axis SAT.
//
// Also holds the targeted canary-guarded regression and edge-case tests (direct
// mjc_gjk, default 35-iteration budget, open-source suite vectors, additional
// geom pairs, and reachable mjEPAStatus codes).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_collision_convex.h"
#include "src/engine/engine_collision_gjk.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::AnyOf;
using ::testing::NotNull;

using MjCollisionGjkFuzzTest = MujocoTest;
using Vec3d = std::array<double, 3>;

constexpr uint8_t kPoisonByte = 0xA5;
constexpr size_t kCanaryBytes = 64;
constexpr mjtNum kTolerance = 1e-6;
constexpr int kDefaultCcdIter = 35;  // default mjOption.ccd_iterations
constexpr double kNegInf = -std::numeric_limits<double>::infinity();

// double-precision 3-vector helpers keep the reference oracle independent of
// mjUSESINGLE and mju_* code under test
Vec3d ToDouble3(const mjtNum v[3]) { return {v[0], v[1], v[2]}; }

double Dot3(const Vec3d& a, const Vec3d& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double Norm3(const Vec3d& v) { return std::sqrt(Dot3(v, v)); }

Vec3d Cross3(const Vec3d& a, const Vec3d& b) {
  return {
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
  };
}

// row-major 3x3 matrix-vector products matching mjCCDObj::mat
Vec3d MulMatVec3(const mjtNum m[9], const Vec3d& v) {
  return {
      m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
      m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
      m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
  };
}

Vec3d MulMatTVec3(const mjtNum m[9], const Vec3d& v) {
  return {
      m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
      m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
      m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
  };
}

bool IsFinite3(const mjtNum v[3]) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

std::array<mjtNum, 3> ScaledVec(const Vec3d& dir, double s) {
  return {
      static_cast<mjtNum>(dir[0] * s),
      static_cast<mjtNum>(dir[1] * s),
      static_cast<mjtNum>(dir[2] * s),
  };
}

std::array<mjtNum, 4> AxisAngleQuat(const Vec3d& axis, double angle) {
  mjtNum ax[3] = {static_cast<mjtNum>(axis[0]), static_cast<mjtNum>(axis[1]),
                  static_cast<mjtNum>(axis[2])};
  mju_normalize3(ax);
  mjtNum q[4];
  mju_axisAngle2Quat(q, ax, static_cast<mjtNum>(angle));
  return {q[0], q[1], q[2], q[3]};
}

// portable SplitMix64 generator (avoids stdlib-dependent std::uniform_* /
// std::normal_distribution sequences across Linux, macOS, and Windows)
struct SplitMix64 {
  uint64_t state;

  explicit SplitMix64(uint64_t seed)
      : state(seed ? seed : 0x9e3779b97f4a7c15ULL) {}

  uint64_t Next() {
    uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
  }

  double Uniform01() { return (Next() >> 11) * (1.0 / 9007199254740992.0); }

  double Uniform(double lo, double hi) { return lo + (hi - lo) * Uniform01(); }

  int Int(int n) { return static_cast<int>(Next() % static_cast<uint64_t>(n)); }

  Vec3d UnitDir() {
    while (true) {
      Vec3d v = {Uniform(-1.0, 1.0), Uniform(-1.0, 1.0), Uniform(-1.0, 1.0)};
      double n2 = Dot3(v, v);
      if (n2 > 1e-12 && n2 <= 1.0) {
        double inv = 1.0 / std::sqrt(n2);
        return {v[0] * inv, v[1] * inv, v[2] * inv};
      }
    }
  }

  // Haar-uniform unit quaternion (w, x, y, z) via Shoemake's subgroup mapping
  std::array<mjtNum, 4> UnitQuat() {
    double u1 = Uniform01();
    double u2 = 2.0 * mjPI * Uniform01();
    double u3 = 2.0 * mjPI * Uniform01();
    double a = std::sqrt(1.0 - u1);
    double b = std::sqrt(u1);
    return {
        static_cast<mjtNum>(b * std::cos(u3)),
        static_cast<mjtNum>(a * std::sin(u2)),
        static_cast<mjtNum>(a * std::cos(u2)),
        static_cast<mjtNum>(b * std::sin(u3)),
    };
  }
};

// 16-byte-aligned mjc_ccd scratch buffer filled with 0xA5 and flanked by
// canary bands to catch both uninitialized reads and out-of-bounds writes
class PoisonedCcdBuffer {
 public:
  void Prepare(int npolygonmax, int nmeshdegmax, int max_iter) {
    need_ = mjc_ccdSize(npolygonmax, nmeshdegmax, max_iter);
    raw_.resize(kCanaryBytes + 16 + need_ + kCanaryBytes);
    std::memset(raw_.data(), kPoisonByte, raw_.size());
    uintptr_t base = reinterpret_cast<uintptr_t>(raw_.data() + kCanaryBytes);
    uintptr_t aligned = (base + 15) & ~uintptr_t{15};
    offset_ =
        static_cast<size_t>(aligned - reinterpret_cast<uintptr_t>(raw_.data()));
  }

  void* Data() { return raw_.data() + offset_; }

  bool CheckCanaries() const {
    auto intact = [](uint8_t b) { return b == kPoisonByte; };
    return std::all_of(raw_.begin(), raw_.begin() + offset_, intact) &&
           std::all_of(raw_.begin() + offset_ + need_, raw_.end(), intact);
  }

 private:
  std::vector<uint8_t> raw_;
  size_t offset_ = 0;
  size_t need_ = 0;
};

// runs mjc_ccd on copies of o1_in/o2_in inside a fresh poisoned scratch buffer
mjtNum RunCcdInBuffer(PoisonedCcdBuffer& buf, const mjCCDObj& o1_in,
                      const mjCCDObj& o2_in, mjCCDStatus& status, int max_iter,
                      mjtNum tol, int max_contacts, mjtNum dist_cutoff,
                      int npoly, int ndeg) {
  buf.Prepare(npoly, ndeg, max_iter);

  mjCCDConfig config = {};
  config.max_iterations = max_iter;
  config.tolerance = tol;
  config.max_contacts = max_contacts;
  config.dist_cutoff = dist_cutoff;
  config.buffer = buf.Data();
  config.npolygonmax = npoly;
  config.nmeshdegmax = ndeg;

  mjCCDObj o1 = o1_in;
  mjCCDObj o2 = o2_in;
  status = {};
  mjtNum dist = mjc_ccd(&config, &status, &o1, &o2);
  EXPECT_TRUE(buf.CheckCanaries()) << "mjc_ccd overwrote buffer canary";
  return dist;
}

mjtNum RunCcdPoisoned(PoisonedCcdBuffer& buf, const mjModel* m,
                      const mjCCDObj& o1_in, const mjCCDObj& o2_in,
                      mjCCDStatus& status, int max_iter, int max_contacts,
                      mjtNum dist_cutoff = mjMAX_LIMIT,
                      mjtNum tol = kTolerance) {
  // floor at 16 for cylinder cap polygon clipping in multicontact
  int npoly = std::max(static_cast<int>(m->npolygonmax), 16);
  int ndeg = std::max(static_cast<int>(m->nmeshdegmax), 16);
  return RunCcdInBuffer(buf, o1_in, o2_in, status, max_iter, tol, max_contacts,
                        dist_cutoff, npoly, ndeg);
}

mjtNum RunCcdWithCanary(const mjCCDObj& o1_in, const mjCCDObj& o2_in,
                        mjCCDStatus& status, int max_iter = kDefaultCcdIter,
                        mjtNum tol = kTolerance, int max_contacts = 1,
                        mjtNum dist_cutoff = mjMAX_LIMIT, int npoly = 64,
                        int ndeg = 64) {
  PoisonedCcdBuffer buf;
  return RunCcdInBuffer(buf, o1_in, o2_in, status, max_iter, tol, max_contacts,
                        dist_cutoff, npoly, ndeg);
}

MjModelPtr LoadXml(const char* xml) {
  char error[512];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(m.get(), NotNull()) << error;
  return m;
}

void SetFreeBodyPose(mjData* d, int body_idx, const std::array<mjtNum, 3>& pos,
                     const std::array<mjtNum, 4>& quat) {
  int adr = 7 * body_idx;
  mju_copy3(d->qpos + adr, pos.data());
  mju_copy4(d->qpos + adr + 3, quat.data());
}

// independent support value h_obj(unit_dir); mjc_ccd inflates each geom by
// margin/2 so the pair-wise margin equals obj.margin
double SupportValue(const mjCCDObj& obj, const Vec3d& unit_dir) {
  Vec3d dloc = MulMatTVec3(obj.mat, unit_dir);
  double r = 0.0;
  switch (obj.geom_type) {
    case mjGEOM_SPHERE:
      r = obj.size[0];
      break;
    case mjGEOM_CAPSULE:
      r = obj.size[0] + obj.size[1] * std::abs(dloc[2]);
      break;
    case mjGEOM_BOX:
      r = obj.size[0] * std::abs(dloc[0]) + obj.size[1] * std::abs(dloc[1]) +
          obj.size[2] * std::abs(dloc[2]);
      break;
    case mjGEOM_CYLINDER:
      r = obj.size[0] * std::hypot(dloc[0], dloc[1]) +
          obj.size[1] * std::abs(dloc[2]);
      break;
    case mjGEOM_ELLIPSOID:
      r = Norm3({obj.size[0] * dloc[0], obj.size[1] * dloc[1],
                 obj.size[2] * dloc[2]});
      break;
    case mjGEOM_MESH: {
      const float* verts = obj.data.mesh.vert;
      double best = kNegInf;
      for (int i = 0; i < obj.data.mesh.nvert; ++i) {
        best = std::max(
            best,
            Dot3({verts[3 * i], verts[3 * i + 1], verts[3 * i + 2]}, dloc));
      }
      r = best;
      break;
    }
    default:
      ADD_FAILURE() << "unexpected geom_type " << obj.geom_type;
      return 0.0;
  }
  return Dot3(ToDouble3(obj.pos), unit_dir) + r +
         0.5 * static_cast<double>(obj.margin);
}

// signed-distance lower bound outside the margin-inflated shape (<= 0 inside)
double OutsideExcess(const mjCCDObj& obj, const mjtNum pt[3]) {
  Vec3d p = ToDouble3(pt);
  Vec3d loc = MulMatTVec3(
      obj.mat, {p[0] - obj.pos[0], p[1] - obj.pos[1], p[2] - obj.pos[2]});
  double mhalf = 0.5 * static_cast<double>(obj.margin);
  switch (obj.geom_type) {
    case mjGEOM_SPHERE:
      return Norm3(loc) - (obj.size[0] + mhalf);
    case mjGEOM_CAPSULE: {
      double z = std::clamp(loc[2], -static_cast<double>(obj.size[1]),
                            static_cast<double>(obj.size[1]));
      return Norm3({loc[0], loc[1], loc[2] - z}) - (obj.size[0] + mhalf);
    }
    case mjGEOM_BOX:
      return Norm3({std::max(std::abs(loc[0]) - obj.size[0], 0.0),
                    std::max(std::abs(loc[1]) - obj.size[1], 0.0),
                    std::max(std::abs(loc[2]) - obj.size[2], 0.0)}) -
             mhalf;
    case mjGEOM_CYLINDER:
      return std::hypot(std::max(std::hypot(loc[0], loc[1]) - obj.size[0], 0.0),
                        std::max(std::abs(loc[2]) - obj.size[1], 0.0)) -
             mhalf;
    case mjGEOM_ELLIPSOID: {
      // by convexity, p.u - h(u) <= dist(p, K) for any unit u; choosing u along
      // the outward quadratic gradient is exact on the boundary
      Vec3d g = {loc[0] / (obj.size[0] * obj.size[0]),
                 loc[1] / (obj.size[1] * obj.size[1]),
                 loc[2] / (obj.size[2] * obj.size[2])};
      double gn = Norm3(g);
      if (gn < 1e-15) return -1.0;
      Vec3d uw = MulMatVec3(obj.mat, {g[0] / gn, g[1] / gn, g[2] / gn});
      return Dot3(p, uw) - SupportValue(obj, uw);
    }
    case mjGEOM_MESH: {
      // half-space excess against every compiled convex hull face normal
      double worst = kNegInf;
      for (int i = 0; i < obj.data.mesh.mesh_polynum; ++i) {
        Vec3d nw =
            MulMatVec3(obj.mat, ToDouble3(obj.data.mesh.polynormal + 3 * i));
        double nn = Norm3(nw);
        if (nn < 1e-12) continue;
        Vec3d u = {nw[0] / nn, nw[1] / nn, nw[2] / nn};
        worst = std::max(worst, Dot3(p, u) - SupportValue(obj, u));
      }
      return worst;
    }
    default:
      ADD_FAILURE() << "unexpected geom_type " << obj.geom_type;
      return 0.0;
  }
}

// closed-form 15-axis SAT signed separation between two oriented boxes
double ExactBoxSatSep(const mjtNum pos1[3], const mjtNum mat1[9],
                      const mjtNum size1[3], const mjtNum pos2[3],
                      const mjtNum mat2[9], const mjtNum size2[3]) {
  Vec3d dp = {
      static_cast<double>(pos2[0]) - pos1[0],
      static_cast<double>(pos2[1]) - pos1[1],
      static_cast<double>(pos2[2]) - pos1[2],
  };
  auto col = [](const mjtNum m[9], int c) -> Vec3d {
    return {m[c], m[3 + c], m[6 + c]};
  };
  Vec3d ax1[3] = {col(mat1, 0), col(mat1, 1), col(mat1, 2)};
  Vec3d ax2[3] = {col(mat2, 0), col(mat2, 1), col(mat2, 2)};

  double best = kNegInf;
  auto test = [&](const Vec3d& raw) {
    double n = Norm3(raw);
    if (n < 1e-12) return;
    Vec3d a = {raw[0] / n, raw[1] / n, raw[2] / n};
    double r1 = 0.0, r2 = 0.0;
    for (int k = 0; k < 3; ++k) {
      r1 += size1[k] * std::abs(Dot3(a, ax1[k]));
      r2 += size2[k] * std::abs(Dot3(a, ax2[k]));
    }
    best = std::max(best, std::abs(Dot3(a, dp)) - (r1 + r2));
  };

  for (int i = 0; i < 3; ++i) {
    test(ax1[i]);
    test(ax2[i]);
    for (int j = 0; j < 3; ++j) test(Cross3(ax1[i], ax2[j]));
  }
  return best;
}

constexpr int kNumShapes = 9;

// two independent sets of kNumShapes convex geoms (slightly different primitive
// sizes so same-type pairs are asymmetric); each hangs from a freejoint so
// poses go through mj_kinematics and preserve compiled mesh principal axes
MjModelPtr LoadCatalogModel() {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="mbox" scale="0.24 0.16 0.28"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
      <mesh name="mhex" builtin="cone" params="6 1" scale="0.24 0.24 0.22"/>
      <mesh name="mico" scale="0.14 0.14 0.14"
        vertex="-1  1.618 0   1  1.618 0  -1 -1.618 0   1 -1.618 0
                 0 -1  1.618  0  1  1.618  0 -1 -1.618  0  1 -1.618
                 1.618 0 -1   1.618 0  1  -1.618 0 -1  -1.618 0  1"/>
      <mesh name="mtet"
        vertex="-0.22 -0.18 -0.20   0.25 -0.14 -0.16
                -0.06  0.26 -0.12   0.04  0.03  0.28"/>
    </asset>
    <worldbody>
      <body>
        <freejoint/>
        <geom size="0.25"/>
      </body>
      <body>
        <freejoint/>
        <geom type="capsule" size="0.14 0.26"/>
      </body>
      <body>
        <freejoint/>
        <geom type="box" size="0.22 0.28 0.18"/>
      </body>
      <body>
        <freejoint/>
        <geom type="cylinder" size="0.20 0.26"/>
      </body>
      <body>
        <freejoint/>
        <geom type="ellipsoid" size="0.26 0.18 0.22"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mbox"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mhex"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mico"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mtet"/>
      </body>
      <body>
        <freejoint/>
        <geom size="0.21"/>
      </body>
      <body>
        <freejoint/>
        <geom type="capsule" size="0.12 0.24"/>
      </body>
      <body>
        <freejoint/>
        <geom type="box" size="0.19 0.24 0.16"/>
      </body>
      <body>
        <freejoint/>
        <geom type="cylinder" size="0.17 0.23"/>
      </body>
      <body>
        <freejoint/>
        <geom type="ellipsoid" size="0.23 0.16 0.20"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mbox"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mhex"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mico"/>
      </body>
      <body>
        <freejoint/>
        <geom type="mesh" mesh="mtet"/>
      </body>
    </worldbody>
  </mujoco>)";
  return LoadXml(kXml);
}

// sweeps a radius-0.15 sphere or capsule from separated (y=0.67, gap 0.02),
// through the margin-shrink GJK band [0.65, 0.50], into deep EPA (y=0.10)
// against the +Y face (y=0.5) of a unit cube mesh
void SweepHullSeam(const char* label, const mjModel* model, mjData* data,
                   PoisonedCcdBuffer& buf, const mjCCDObj& hull, int body_idx,
                   int geom_id, const std::array<mjtNum, 4>& quat,
                   int max_contacts) {
  constexpr int kSteps = 300;
  constexpr double kRadius = 0.15;
  constexpr double kY0 = 0.5 + kRadius + 0.02;
  constexpr double kY1 = 0.1;
  constexpr double kDy = (kY0 - kY1) / kSteps;
  const mjtNum err_tol = MjTol(1e-6, 1e-5);

  double prev = 0.0;
  for (int i = 0; i <= kSteps; ++i) {
    SCOPED_TRACE(::testing::Message() << label << " step " << i);
    double y = kY0 - i * kDy;
    SetFreeBodyPose(data, body_idx, {0, static_cast<mjtNum>(y), 0}, quat);
    mj_kinematics(model, data);
    mjCCDObj obj;
    mjc_initCCDObj(&obj, model, data, geom_id, 0);
    mjCCDStatus status;
    mjtNum d = RunCcdPoisoned(buf, model, hull, obj, status, kDefaultCcdIter,
                              max_contacts);
    double expected = (y - 0.5) - kRadius;
    EXPECT_NEAR(static_cast<double>(d), expected, err_tol);
    if (i > 0) {
      EXPECT_NEAR(prev - static_cast<double>(d), kDy, err_tol);
    }
    if (d < -1e-4) {
      EXPECT_GT(status.normal[1], 0.999);
    }
    prev = static_cast<double>(d);
  }
}

// checks swap symmetry, KKT dual optimality, witness containment, and
// dist_cutoff pruning across 400 random separated and penetrating pairs
TEST_F(MjCollisionGjkFuzzTest, DualCertificateAndWitnessBound) {
  MjModelPtr model = LoadCatalogModel();
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);

  SplitMix64 rng(0x4D4A474A4BULL);
  PoisonedCcdBuffer buf;
  int separated_count = 0;
  int colliding_count = 0;
  constexpr int kMaxIter = 100;
  constexpr int kSamples = 400;

  for (int i = 0; i < kSamples; ++i) {
    SCOPED_TRACE(::testing::Message() << "sample " << i);
    int g1 = rng.Int(kNumShapes);
    int g2 = kNumShapes + rng.Int(kNumShapes);
    double r = (i % 2 == 0) ? rng.Uniform(0.75, 1.30) : rng.Uniform(0.08, 0.32);
    SetFreeBodyPose(data.get(), g1, {0, 0, 0}, rng.UnitQuat());
    SetFreeBodyPose(data.get(), g2, ScaledVec(rng.UnitDir(), r),
                    rng.UnitQuat());
    mj_kinematics(model.get(), data.get());

    mjtNum margin = (i % 4 == 0) ? 0.02 : 0;
    mjCCDObj o1, o2;
    mjc_initCCDObj(&o1, model.get(), data.get(), g1, margin);
    mjc_initCCDObj(&o2, model.get(), data.get(), g2, margin);

    mjCCDStatus s12, s21;
    mjtNum d12 = RunCcdPoisoned(buf, model.get(), o1, o2, s12, kMaxIter,
                                /*max_contacts=*/1);
    ASSERT_TRUE(std::isfinite(d12));
    ASSERT_GE(s12.nx, 0);
    ASSERT_LE(s12.nx, 1);

    mjtNum d21 = RunCcdPoisoned(buf, model.get(), o2, o1, s21, kMaxIter,
                                /*max_contacts=*/1);
    ASSERT_TRUE(std::isfinite(d21));
    if (s12.epa_iterations < kMaxIter && s21.epa_iterations < kMaxIter) {
      EXPECT_NEAR(d12, d21, MjTol(5e-4, 2e-3));
    }

    if (d12 > 1e-3) {
      ++separated_count;
      ASSERT_EQ(s12.nx, 1);
      ASSERT_TRUE(IsFinite3(s12.x1));
      ASSERT_TRUE(IsFinite3(s12.x2));

      Vec3d x1 = ToDouble3(s12.x1);
      Vec3d x2 = ToDouble3(s12.x2);
      Vec3d wdiff = {x2[0] - x1[0], x2[1] - x1[1], x2[2] - x1[2]};
      double wlen = Norm3(wdiff);
      ASSERT_GT(wlen, 0.0);
      EXPECT_NEAR(static_cast<double>(d12), wlen, MjTol(1e-5, 2e-4));

      // KKT certificate: u = (x2-x1)/||x2-x1|| must attain support on both
      // shapes at the returned witness points
      Vec3d u = {wdiff[0] / wlen, wdiff[1] / wlen, wdiff[2] / wlen};
      Vec3d u_neg = {-u[0], -u[1], -u[2]};
      const double dual_tol = MjTol(2e-4, 2e-3);
      EXPECT_LT(SupportValue(o1, u) - Dot3(x1, u), dual_tol);
      EXPECT_LT(SupportValue(o2, u_neg) - Dot3(x2, u_neg), dual_tol);

      const double contain_tol = MjTol(1e-5, 2e-4);
      EXPECT_LT(OutsideExcess(o1, s12.x1), contain_tol);
      EXPECT_LT(OutsideExcess(o2, s12.x2), contain_tol);

      // dist_cutoff must prune strictly below d12 and pass through above it
      mjCCDStatus scut;
      EXPECT_EQ(RunCcdPoisoned(buf, model.get(), o1, o2, scut, kMaxIter,
                               /*max_contacts=*/1, d12 / 2),
                mjMAX_LIMIT);
      mjtNum d_hi =
          RunCcdPoisoned(buf, model.get(), o1, o2, scut, kMaxIter,
                         /*max_contacts=*/1, static_cast<mjtNum>(1.5) * d12);
      EXPECT_NEAR(d_hi, d12, MjTol(1e-5, 1e-4));
    } else if (d12 < -1e-3 && s12.epa_status == mjEPA_SUCCESS) {
      ++colliding_count;
      ASSERT_EQ(s12.nx, 1);
      ASSERT_TRUE(IsFinite3(s12.normal));
      ASSERT_TRUE(IsFinite3(s12.x1));
      ASSERT_TRUE(IsFinite3(s12.x2));

      EXPECT_NEAR(mju_norm3(s12.normal), 1.0, MjTol(1e-5, 1e-4));
      mjtNum xdiff[3];
      mju_sub3(xdiff, s12.x2, s12.x1);
      EXPECT_NEAR(mju_dot3(xdiff, s12.normal), d12, MjTol(1e-4, 5e-4));

      if (s12.epa_iterations < kMaxIter) {
        const double contain_tol = MjTol(2e-4, 1e-3);
        EXPECT_LT(OutsideExcess(o1, s12.x1), contain_tol);
        EXPECT_LT(OutsideExcess(o2, s12.x2), contain_tol);
      }
    }
  }
  EXPECT_GT(separated_count, 100);
  EXPECT_GT(colliding_count, 100);
}

// verifies penetration depth and normal by translating o2 along s.normal by
// 1.02*|d| (must separate) and 0.98*|d| (must remain overlapping); skips pairs
// shallower than 5e-3 (so +-2% exceeds bracket_tol) or unconverged in EPA
TEST_F(MjCollisionGjkFuzzTest, TranslationBracketInvariant) {
  MjModelPtr model = LoadCatalogModel();
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);

  SplitMix64 rng(0xB4AC8E72026ULL);
  PoisonedCcdBuffer buf;
  int checked = 0;
  constexpr int kMaxIter = 100;
  constexpr int kSamples = 250;

  for (int i = 0; i < kSamples; ++i) {
    int g1 = rng.Int(kNumShapes);
    int g2 = kNumShapes + rng.Int(kNumShapes);
    SetFreeBodyPose(data.get(), g1, {0, 0, 0}, rng.UnitQuat());
    SetFreeBodyPose(data.get(), g2,
                    ScaledVec(rng.UnitDir(), rng.Uniform(0.05, 0.28)),
                    rng.UnitQuat());
    mj_kinematics(model.get(), data.get());

    mjCCDObj o1, o2;
    mjc_initCCDObj(&o1, model.get(), data.get(), g1, 0);
    mjc_initCCDObj(&o2, model.get(), data.get(), g2, 0);

    mjCCDStatus s;
    mjtNum d = RunCcdPoisoned(buf, model.get(), o1, o2, s, kMaxIter,
                              /*max_contacts=*/1);
    if (d >= -5e-3 || s.epa_status != mjEPA_SUCCESS ||
        s.epa_iterations >= kMaxIter) {
      continue;
    }

    SCOPED_TRACE(::testing::Message() << "sample=" << i << " g1=" << g1
                                      << " g2=" << g2 << " d=" << d);
    ASSERT_NEAR(mju_norm3(s.normal), 1.0, MjTol(1e-5, 1e-4));
    mjtNum pen = -d;
    const mjtNum bracket_tol = MjTol(1e-4, 2e-4);

    mjCCDObj o2_out = o2;
    mju_addToScl3(o2_out.pos, s.normal, static_cast<mjtNum>(1.02) * pen);
    mjCCDStatus sout;
    EXPECT_GT(RunCcdPoisoned(buf, model.get(), o1, o2_out, sout, kMaxIter,
                             /*max_contacts=*/1),
              -bracket_tol);

    mjCCDObj o2_in = o2;
    mju_addToScl3(o2_in.pos, s.normal, static_cast<mjtNum>(0.98) * pen);
    mjCCDStatus sin;
    EXPECT_LT(RunCcdPoisoned(buf, model.get(), o1, o2_in, sin, kMaxIter,
                             /*max_contacts=*/1),
              bracket_tol);
    ++checked;
  }
  EXPECT_GT(checked, 150);
}

// shallow-to-deep sweep across the shrink-GJK to EPA transition (box3d seam)
TEST_F(MjCollisionGjkFuzzTest, SeamContinuitySweep) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" scale="0.5 0.5 0.5"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <geom name="hull" type="mesh" mesh="cube"/>
      <body>
        <freejoint/>
        <geom name="sphere" size="0.15"/>
      </body>
      <body>
        <freejoint/>
        <geom name="capsule" type="capsule" size="0.15 0.3"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadXml(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);
  mj_kinematics(model.get(), data.get());

  PoisonedCcdBuffer buf;
  mjCCDObj hull;
  mjc_initCCDObj(&hull, model.get(), data.get(),
                 mj_name2id(model.get(), mjOBJ_GEOM, "hull"), 0);

  SweepHullSeam("sphere", model.get(), data.get(), buf, hull, 0,
                mj_name2id(model.get(), mjOBJ_GEOM, "sphere"), {1, 0, 0, 0},
                /*max_contacts=*/1);
  // capsule axis aligned with X (parallel to +Y cube face)
  SweepHullSeam("capsule", model.get(), data.get(), buf, hull, 1,
                mj_name2id(model.get(), mjOBJ_GEOM, "capsule"),
                AxisAngleQuat({0, 1, 0}, mjPI / 2), /*max_contacts=*/4);
}

// oblique axis tilt sweep against 15-axis SAT (box3d ParallelEdgeTest); angles
// cluster around 0.004..0.006 rad to straddle the face-vs-edge threshold
TEST_F(MjCollisionGjkFuzzTest, ParallelEdgeTiltSweep) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="a" type="box" size="0.5 0.5 0.5"/>
      <body>
        <freejoint/>
        <geom name="b" type="box" size="0.5 0.5 0.5"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadXml(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);

  const Vec3d axes[] = {
      {0.57735027, 0.57735027, 0.57735027},
      {0.70710678, 0.0, 0.70710678},
      {0.26726124, 0.53452248, 0.80178373},
      {-0.48507125, 0.72760688, -0.48507125},
  };
  const double angles[] = {0.0,   1e-7,  1e-6,  1e-5, 1e-4, 1e-3,
                           0.004, 0.005, 0.006, 0.01, 0.05};
  PoisonedCcdBuffer buf;

  for (size_t i = 0; i < std::size(axes); ++i) {
    for (double angle : angles) {
      SCOPED_TRACE(::testing::Message() << "axis=" << i << " angle=" << angle);
      SetFreeBodyPose(data.get(), 0, {0, static_cast<mjtNum>(0.99), 0},
                      AxisAngleQuat(axes[i], angle));
      mj_kinematics(model.get(), data.get());

      mjCCDObj oa, ob;
      mjc_initCCDObj(&oa, model.get(), data.get(), 0, 0);
      mjc_initCCDObj(&ob, model.get(), data.get(), 1, 0);

      double sat =
          ExactBoxSatSep(oa.pos, oa.mat, oa.size, ob.pos, ob.mat, ob.size);
      mjCCDStatus status;
      mjtNum d = RunCcdPoisoned(buf, model.get(), oa, ob, status,
                                kDefaultCcdIter, /*max_contacts=*/8);
      EXPECT_EQ(status.epa_status, mjEPA_SUCCESS);
      EXPECT_GE(status.nx, 1);
      EXPECT_LE(status.nx, 8);
      EXPECT_NEAR(static_cast<double>(d), sat, MjTol(1e-4, 2e-4));
      EXPECT_GT(status.normal[1], 0.995);
    }
  }
}

// guaranteed-overlap boxes and matching box-meshes (box3d OverlapNeverEmpty);
// center offset 0.4 is strictly below the inscribed-sphere sum 0.5 + 0.4 = 0.9
TEST_F(MjCollisionGjkFuzzTest, BoxMeshOverlapNeverEmpty) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="ma" scale="0.5 0.5 0.5"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
      <mesh name="mb" scale="0.4 0.6 0.5"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <body>
        <freejoint/>
        <geom name="ba" type="box" size="0.5 0.5 0.5"/>
      </body>
      <body>
        <freejoint/>
        <geom name="bb" type="box" size="0.4 0.6 0.5"/>
      </body>
      <body>
        <freejoint/>
        <geom name="ma" type="mesh" mesh="ma"/>
      </body>
      <body>
        <freejoint/>
        <geom name="mb" type="mesh" mesh="mb"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadXml(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);

  PoisonedCcdBuffer buf;
  SplitMix64 rng(0xB03D2026ULL);
  constexpr int kNumPairs = 600;
  const double err_tol = MjTol(1e-5, 2e-4);

  auto check_pair = [&](const mjCCDObj& a, const mjCCDObj& b, double sat) {
    mjCCDStatus st;
    mjtNum d = RunCcdPoisoned(buf, model.get(), a, b, st, kDefaultCcdIter,
                              /*max_contacts=*/1);
    EXPECT_LT(d, 0);
    EXPECT_EQ(st.epa_status, mjEPA_SUCCESS);
    EXPECT_NEAR(mju_norm3(st.normal), 1.0, MjTol(1e-5, 1e-4));
    EXPECT_NEAR(static_cast<double>(d), sat, err_tol);
  };

  for (int i = 0; i < kNumPairs; ++i) {
    SCOPED_TRACE(::testing::Message() << "pair " << i);
    // alternate small near-aligned tilts with Haar-uniform rotations
    auto qb = (i & 1) ? AxisAngleQuat(rng.UnitDir(), rng.Uniform(-0.01, 0.01))
                      : rng.UnitQuat();
    auto off = ScaledVec(rng.UnitDir(), 0.4);
    SetFreeBodyPose(data.get(), 0, {0, 0, 0}, {1, 0, 0, 0});
    SetFreeBodyPose(data.get(), 1, off, qb);
    SetFreeBodyPose(data.get(), 2, {0, 0, 0}, {1, 0, 0, 0});
    SetFreeBodyPose(data.get(), 3, off, qb);
    mj_kinematics(model.get(), data.get());

    mjCCDObj ba, bb, ma, mb;
    mjc_initCCDObj(&ba, model.get(), data.get(), 0, 0);
    mjc_initCCDObj(&bb, model.get(), data.get(), 1, 0);
    mjc_initCCDObj(&ma, model.get(), data.get(), 2, 0);
    mjc_initCCDObj(&mb, model.get(), data.get(), 3, 0);

    double sat =
        ExactBoxSatSep(ba.pos, ba.mat, ba.size, bb.pos, bb.mat, bb.size);
    ASSERT_LT(sat, -1e-4);
    check_pair(ba, bb, sat);
    check_pair(ma, mb, sat);
  }
}

// overlapping thin crossed beams (aspect ratio up to 20:1) vs exact 15-axis SAT
TEST_F(MjCollisionGjkFuzzTest, ThinBeamOverlapMatchesSat) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <worldbody>
      <body>
        <freejoint/>
        <geom type="box" size="1 0.1 0.1"/>
      </body>
      <body>
        <freejoint/>
        <geom type="box" size="1 0.1 0.1"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadXml(kXml);
  ASSERT_THAT(model.get(), NotNull());
  MjDataPtr data = MakeData(model);

  PoisonedCcdBuffer buf;
  SplitMix64 rng(0xBE4A2026ULL);
  int checked = 0;

  for (int i = 0; i < 300; ++i) {
    SCOPED_TRACE(::testing::Message() << "beam " << i);
    for (int b = 0; b < 2; ++b) {
      model->geom_size[3 * b + 0] = static_cast<mjtNum>(rng.Uniform(1.0, 1.6));
      model->geom_size[3 * b + 1] =
          static_cast<mjtNum>(rng.Uniform(0.08, 0.15));
      model->geom_size[3 * b + 2] =
          static_cast<mjtNum>(rng.Uniform(0.08, 0.15));
    }
    SetFreeBodyPose(data.get(), 0, {0, 0, 0}, rng.UnitQuat());
    SetFreeBodyPose(data.get(), 1,
                    ScaledVec(rng.UnitDir(), rng.Uniform(0.0, 0.30)),
                    rng.UnitQuat());
    mj_kinematics(model.get(), data.get());

    mjCCDObj ba, bb;
    mjc_initCCDObj(&ba, model.get(), data.get(), 0, 0);
    mjc_initCCDObj(&bb, model.get(), data.get(), 1, 0);
    double sat =
        ExactBoxSatSep(ba.pos, ba.mat, ba.size, bb.pos, bb.mat, bb.size);
    if (sat >= -1e-4) continue;

    mjCCDStatus st;
    mjtNum d = RunCcdPoisoned(buf, model.get(), ba, bb, st, kDefaultCcdIter,
                              /*max_contacts=*/1);
    EXPECT_LT(d, 0);
    EXPECT_EQ(st.epa_status, mjEPA_SUCCESS);
    EXPECT_NEAR(mju_norm3(st.normal), 1.0, MjTol(1e-5, 1e-4));
    EXPECT_NEAR(static_cast<double>(d), sat, MjTol(1e-5, 2e-4));
    ++checked;
  }
  EXPECT_GT(checked, 100);
}

void SetFreePose(mjModel* m, mjData* d, int body_idx, mjtNum px, mjtNum py,
                 mjtNum pz, const mjtNum quat[4] = nullptr) {
  int adr = 7 * body_idx;
  d->qpos[adr + 0] = px;
  d->qpos[adr + 1] = py;
  d->qpos[adr + 2] = pz;
  if (quat) {
    mju_copy4(d->qpos + adr + 3, quat);
  } else {
    d->qpos[adr + 3] = 1;
    mju_zero3(d->qpos + adr + 4);
  }
  mj_kinematics(m, d);
}

void AxisAngle(mjtNum q[4], mjtNum ax, mjtNum ay, mjtNum az, mjtNum angle) {
  mjtNum axis[3] = {ax, ay, az};
  mju_normalize3(axis);
  mju_axisAngle2Quat(q, axis, angle);
}

void MatToQuat(mjtNum q[4], const std::array<double, 9>& r) {
  mjtNum mat[9];
  for (int i = 0; i < 9; ++i) mat[i] = static_cast<mjtNum>(r[i]);
  mju_mat2Quat(q, mat);
}

// reusable two-body primitive model for direct mjc_ccd pose setup
struct PrimitivePair {
  MjModelPtr model;
  MjDataPtr data;

  PrimitivePair() {
    static constexpr char kXml[] = R"(
    <mujoco>
      <worldbody>
        <body>
          <freejoint/>
          <geom type="box" size="1 1 1"/>
        </body>
        <body>
          <freejoint/>
          <geom type="box" size="1 1 1"/>
        </body>
      </worldbody>
    </mujoco>)";
    model = LoadModelFromString(kXml);
    data = MakeData(model);
  }

  mjCCDObj Make(int idx, mjtGeom type, mjtNum s0, mjtNum s1, mjtNum s2,
                mjtNum px, mjtNum py, mjtNum pz, const mjtNum quat[4] = nullptr,
                mjtNum margin = 0) {
    model->geom_type[idx] = type;
    model->geom_size[3 * idx + 0] = s0;
    model->geom_size[3 * idx + 1] = s1;
    model->geom_size[3 * idx + 2] = s2;
    SetFreePose(model.get(), data.get(), idx, px, py, pz, quat);
    mjCCDObj obj = {};
    mjc_initCCDObj(&obj, model.get(), data.get(), idx, margin);
    return obj;
  }
};

// flex-element backing storage for point, segment, and triangle CCD queries
struct FlexSimplex {
  int dim = 2;
  int elem_idx[4] = {0, 1, 2, 3};
  int zero = 0;
  mjtNum verts[12] = {};
  mjtNum aabb[6] = {};
  mjtNum radius = 0;

  void SetVertices(int d, std::initializer_list<Vec3d> vs) {
    dim = d;
    int n = 0;
    for (const Vec3d& v : vs) {
      for (int k = 0; k < 3; ++k) verts[3 * n + k] = static_cast<mjtNum>(v[k]);
      ++n;
    }
    for (int k = 0; k < 3; ++k) {
      mjtNum lo = verts[k], hi = verts[k];
      for (int i = 1; i < n; ++i) {
        lo = std::min(lo, verts[3 * i + k]);
        hi = std::max(hi, verts[3 * i + k]);
      }
      aabb[k] = (lo + hi) / 2;
      aabb[3 + k] = (hi - lo) / 2;
    }
  }

  void SetPoint(const Vec3d& p) { SetVertices(0, {p}); }
  void SetSegment(const Vec3d& a, const Vec3d& b) { SetVertices(1, {a, b}); }
  void SetTriangle(const Vec3d& a, const Vec3d& b, const Vec3d& c) {
    SetVertices(2, {a, b, c});
  }

  mjCCDObj Obj(const PrimitivePair& pp, mjtNum margin = 0) {
    mjCCDObj obj = {};
    mjc_initCCDObj(&obj, pp.model.get(), pp.data.get(), -1, margin);
    obj.flex = 0;
    obj.elem = (dim == 0) ? -1 : 0;
    obj.vert = (dim == 0) ? 0 : -1;
    obj.data.flex.dim = &dim;
    obj.data.flex.elem = elem_idx;
    obj.data.flex.elemadr = &zero;
    obj.data.flex.elemdataadr = &zero;
    obj.data.flex.vertadr = &zero;
    obj.data.flex.vert_xpos = verts;
    obj.data.flex.xradius = &radius;
    obj.data.flex.aabb = aabb;
    return obj;
  }
};

std::string FormatVerts(const std::vector<Vec3d>& verts) {
  std::string out;
  char buf[96];
  for (size_t i = 0; i < verts.size(); ++i) {
    if (i > 0) out.push_back(' ');
    std::snprintf(buf, sizeof(buf), "%.10g %.10g %.10g", verts[i][0],
                  verts[i][1], verts[i][2]);
    out += buf;
  }
  return out;
}

// two free-jointed inline convex meshes (skips mesh inertia for extreme scales)
struct TwoMeshPair {
  MjModelPtr model;
  MjDataPtr data;

  TwoMeshPair(const std::vector<Vec3d>& va, const std::vector<Vec3d>& vb) {
    static constexpr char kFmt[] = R"(
    <mujoco>
      <compiler inertiafromgeom="false"/>
      <asset>
        <mesh name="ma" maxhullvert="-1" vertex="%s"/>
        <mesh name="mb" maxhullvert="-1" vertex="%s"/>
      </asset>
      <worldbody>
        <body>
          <freejoint/>
          <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
          <geom type="mesh" mesh="ma"/>
        </body>
        <body>
          <freejoint/>
          <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
          <geom type="mesh" mesh="mb"/>
        </body>
      </worldbody>
    </mujoco>)";
    std::string sa = FormatVerts(va);
    std::string sb = FormatVerts(vb);
    std::vector<char> buf(sizeof(kFmt) + sa.size() + sb.size() + 16);
    std::snprintf(buf.data(), buf.size(), kFmt, sa.c_str(), sb.c_str());
    char error[512];
    model = LoadModelFromString(buf.data(), error, sizeof(error));
    EXPECT_NE(model, nullptr) << error;
    if (model) {
      data = MakeData(model);
      mj_kinematics(model.get(), data.get());
    }
  }

  void SetBody(int idx, mjtNum px, mjtNum py, mjtNum pz,
               const mjtNum quat[4] = nullptr) {
    SetFreePose(model.get(), data.get(), idx, px, py, pz, quat);
  }

  mjCCDObj Obj(int idx, mjtNum margin = 0) const {
    mjCCDObj obj = {};
    mjc_initCCDObj(&obj, model.get(), data.get(), idx, margin);
    return obj;
  }
};

double PointSegDist(const Vec3d& p, const Vec3d& a, const Vec3d& b) {
  Vec3d ab = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  Vec3d ap = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
  double l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
  double t =
      l2 > 0 ? std::clamp((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / l2,
                          0.0, 1.0)
             : 0.0;
  double dx = p[0] - (a[0] + ab[0] * t);
  double dy = p[1] - (a[1] + ab[1] * t);
  double dz = p[2] - (a[2] + ab[2] * t);
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// independent closest-point distance to a triangle (Ericson, RTCD 5.1.5)
double PointTriDist(const Vec3d& p, const Vec3d& a, const Vec3d& b,
                    const Vec3d& c) {
  auto dot = [](const Vec3d& u, const Vec3d& v) {
    return u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
  };
  auto sub = [](const Vec3d& u, const Vec3d& v) -> Vec3d {
    return {u[0] - v[0], u[1] - v[1], u[2] - v[2]};
  };
  auto dist_to = [&](const Vec3d& q) {
    Vec3d r = sub(p, q);
    return std::sqrt(dot(r, r));
  };
  Vec3d ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
  double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return std::sqrt(dot(ap, ap));
  Vec3d bp = sub(p, b);
  double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return std::sqrt(dot(bp, bp));
  double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    double v = d1 / (d1 - d3);
    return dist_to({a[0] + ab[0] * v, a[1] + ab[1] * v, a[2] + ab[2] * v});
  }
  Vec3d cp = sub(p, c);
  double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return std::sqrt(dot(cp, cp));
  double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    double w = d2 / (d2 - d6);
    return dist_to({a[0] + ac[0] * w, a[1] + ac[1] * w, a[2] + ac[2] * w});
  }
  double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return dist_to({b[0] + (c[0] - b[0]) * w, b[1] + (c[1] - b[1]) * w,
                    b[2] + (c[2] - b[2]) * w});
  }
  double denom = va + vb + vc;
  if (denom == 0) {
    return std::min(
        {PointSegDist(p, a, b), PointSegDist(p, b, c), PointSegDist(p, c, a)});
  }
  double v = vb / denom, w = vc / denom;
  return dist_to({a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w,
                  a[2] + ab[2] * v + ac[2] * w});
}

// verifies a penetrating result (d < 0) by shifting ob along normal by
// 1.02*|d| (separates) and 0.98*|d| (stays overlapping)
void CheckTranslationBracket(const mjCCDObj& oa, const mjCCDObj& ob, mjtNum d,
                             const mjtNum normal[3], mjtNum bracket_tol = 0) {
  mjtNum pen = -d;
  mjCCDObj ob_out = ob;
  mju_addToScl3(ob_out.pos, normal, static_cast<mjtNum>(1.02) * pen);
  mjCCDStatus sb;
  EXPECT_GT(RunCcdWithCanary(oa, ob_out, sb), -bracket_tol);

  mjCCDObj ob_in = ob;
  mju_addToScl3(ob_in.pos, normal, static_cast<mjtNum>(0.98) * pen);
  EXPECT_LT(RunCcdWithCanary(oa, ob_in, sb), bracket_tol);
}

void CheckFrustumPair(const std::vector<Vec3d>& a, const std::vector<Vec3d>& b,
                      mjtNum bracket_tol) {
  TwoMeshPair pair(a, b);
  ASSERT_NE(pair.model, nullptr);
  mjCCDObj oa = pair.Obj(0), ob = pair.Obj(1);

  mjCCDStatus s1, s8;
  mjtNum d1 = RunCcdWithCanary(oa, ob, s1, kDefaultCcdIter, kTolerance, 1);
  ASSERT_LT(d1, 0);
  EXPECT_EQ(s1.epa_status, mjEPA_SUCCESS);
  ASSERT_GT(mju_norm3(s1.normal), 0.99);
  CheckTranslationBracket(oa, ob, d1, s1.normal, bracket_tol);

  mjtNum d8 = RunCcdWithCanary(oa, ob, s8, kDefaultCcdIter, kTolerance, 8);
  EXPECT_LT(d8, 0);
  EXPECT_NEAR(d8, d1, MjTol(0.05, 0.05) * mju_abs(d1) + MjTol(1e-2, 1e-2));
}

// --- direct mjc_gjk API and default iteration budget ---

// verifies mjc_gjk cold start, exact/perturbed warm starts, and dist_cutoff
// against mjc_ccd at the default 35-iteration budget
TEST_F(MjCollisionGjkFuzzTest, DirectGjkColdAndWarmStartParity) {
  PrimitivePair pp;
  mjtNum q1[4], q2[4];
  AxisAngle(q1, 0.3, -0.7, 0.6, 0.8);
  AxisAngle(q2, -0.5, 0.4, 0.7, 1.1);

  const struct {
    const char* label;
    mjtGeom t1, t2;
    double s1[3], s2[3], p2[3];
  } pairs[] = {
      {"sphere-sphere",
       mjGEOM_SPHERE,
       mjGEOM_SPHERE,
       {0.3, 0, 0},
       {0.2, 0, 0},
       {1.1, 0.2, -0.3}},
      {"box-box",
       mjGEOM_BOX,
       mjGEOM_BOX,
       {0.2, 0.3, 0.15},
       {0.25, 0.18, 0.22},
       {0.9, -0.4, 0.3}},
      {"cylinder-box",
       mjGEOM_CYLINDER,
       mjGEOM_BOX,
       {0.2, 0.35, 0},
       {0.18, 0.24, 0.2},
       {0.75, 0.5, -0.2}},
      {"ellipsoid-capsule",
       mjGEOM_ELLIPSOID,
       mjGEOM_CAPSULE,
       {0.3, 0.18, 0.22},
       {0.15, 0.25, 0},
       {-0.8, 0.35, 0.45}},
  };

  for (const auto& sp : pairs) {
    SCOPED_TRACE(sp.label);
    mjCCDObj o1 = pp.Make(0, sp.t1, sp.s1[0], sp.s1[1], sp.s1[2], 0, 0, 0, q1);
    mjCCDObj o2 = pp.Make(1, sp.t2, sp.s2[0], sp.s2[1], sp.s2[2], sp.p2[0],
                          sp.p2[1], sp.p2[2], q2);
    auto run_gjk = [&](const mjtNum i1[3], const mjtNum i2[3], mjtNum x1[3],
                       mjtNum x2[3], mjtNum cutoff = mjMAX_LIMIT) {
      mju_copy3(x1, i1);
      mju_copy3(x2, i2);
      mjCCDObj a = o1, b = o2;
      return mjc_gjk(&a, &b, x1, x2, cutoff, kTolerance, kDefaultCcdIter);
    };

    mjCCDStatus st;
    mjtNum d_ccd = RunCcdWithCanary(o1, o2, st, kDefaultCcdIter, kTolerance, 0);
    ASSERT_GT(d_ccd, 0);

    mjtNum x1[3], x2[3], w1[3], w2[3], mid1[3], mid2[3];
    mjtNum d_cold = run_gjk(o1.pos, o2.pos, x1, x2);
    EXPECT_NEAR(d_cold, d_ccd, MjTol(1e-5, 2e-4));

    // exact warm start and perturbed midpoint warm start
    EXPECT_NEAR(run_gjk(x1, x2, w1, w2), d_cold, MjTol(1e-6, 1e-4));
    for (int k = 0; k < 3; ++k) {
      mid1[k] = (x1[k] + o1.pos[k]) / 2;
      mid2[k] = (x2[k] + o2.pos[k]) / 2;
    }
    EXPECT_NEAR(run_gjk(mid1, mid2, w1, w2), d_cold, MjTol(1e-5, 2e-4));

    // dist_cutoff early exit below and passthrough above exact gap
    EXPECT_EQ(run_gjk(o1.pos, o2.pos, w1, w2, d_cold / 2), mjMAX_LIMIT);
    EXPECT_NEAR(run_gjk(o1.pos, o2.pos, w1, w2, 2 * d_cold), d_cold,
                MjTol(1e-5, 2e-4));
  }

  // overlapping pair converges within tolerance of zero
  mjCCDObj b1 = pp.Make(0, mjGEOM_BOX, 0.5, 0.5, 0.5, 0, 0, 0);
  mjCCDObj b2 = pp.Make(1, mjGEOM_BOX, 0.5, 0.5, 0.5, 0.4, 0, 0);
  mjtNum x1[3] = {0, 0, 0}, x2[3] = {static_cast<mjtNum>(0.4), 0, 0};
  EXPECT_LE(mjc_gjk(&b1, &b2, x1, x2, mjMAX_LIMIT, kTolerance, kDefaultCcdIter),
            kTolerance);
}

TEST_F(MjCollisionGjkFuzzTest, DefaultIterationBudgetMeshPair) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="cube" scale="0.2 0.2 0.2"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <geom type="mesh" mesh="cube"/>
      <geom type="mesh" mesh="cube" pos="0.32 0 0"/>
      <geom type="mesh" mesh="cube" pos="0.6 0 0"/>
    </worldbody>
  </mujoco>)";
  MjModelPtr model = LoadModelFromString(kXml);
  MjDataPtr data = MakeData(model);
  mj_kinematics(model.get(), data.get());

  mjCCDObj m1, m2, m3;
  mjc_initCCDObj(&m1, model.get(), data.get(), 0, 0);
  mjc_initCCDObj(&m2, model.get(), data.get(), 1, 0);
  mjc_initCCDObj(&m3, model.get(), data.get(), 2, 0);

  mjCCDStatus s;
  EXPECT_NEAR(RunCcdWithCanary(m1, m2, s, kDefaultCcdIter, kTolerance, 4),
              -0.08, MjTol(1e-5, 1e-4));
  EXPECT_EQ(s.epa_status, mjEPA_SUCCESS);
  EXPECT_EQ(s.nx, 4);
  EXPECT_LE(s.gjk_iterations, kDefaultCcdIter);
  EXPECT_LE(s.epa_iterations, kDefaultCcdIter);
  EXPECT_NEAR(s.normal[0], 1.0, MjTol(1e-5, 1e-4));

  EXPECT_NEAR(RunCcdWithCanary(m1, m3, s, kDefaultCcdIter, kTolerance, 1), 0.2,
              MjTol(1e-5, 1e-4));
  EXPECT_EQ(s.epa_status, mjEPA_NOCONTACT);
  EXPECT_LE(s.gjk_iterations, kDefaultCcdIter);
}

TEST_F(MjCollisionGjkFuzzTest, DefaultIterationBudgetPrimitives) {
  PrimitivePair pp;
  mjCCDStatus s;
  for (mjtNum margin : {static_cast<mjtNum>(0), static_cast<mjtNum>(0.05)}) {
    SCOPED_TRACE(::testing::Message() << "margin=" << margin);
    auto sp = pp.Make(0, mjGEOM_SPHERE, 0.2, 0, 0, 0, 0, 0, nullptr, margin);
    auto bx =
        pp.Make(1, mjGEOM_BOX, 0.2, 0.2, 0.2, 0.35, 0, 0, nullptr, margin);
    EXPECT_NEAR(RunCcdWithCanary(sp, bx, s), -0.05 - margin, MjTol(1e-5, 2e-4));
    EXPECT_NEAR(s.normal[0], 1.0, MjTol(1e-4, 1e-3));

    auto cyl =
        pp.Make(0, mjGEOM_CYLINDER, 0.2, 0.3, 0, 0, 0, 0, nullptr, margin);
    auto bx2 =
        pp.Make(1, mjGEOM_BOX, 0.2, 0.2, 0.2, 0, 0, 0.45, nullptr, margin);
    EXPECT_NEAR(RunCcdWithCanary(cyl, bx2, s, kDefaultCcdIter, kTolerance, 4),
                -0.05 - margin, MjTol(1e-5, 2e-4));
    EXPECT_NEAR(s.normal[2], 1.0, MjTol(1e-4, 1e-3));
  }
}

// --- regression cases from open-source CCD suites ---

// shallow/deep overlapping boxes at default iteration budget (parry epa3)
TEST_F(MjCollisionGjkFuzzTest, ParryEpaBoxOverlap) {
  PrimitivePair pp;
  mjCCDStatus s;
  auto b = pp.Make(1, mjGEOM_BOX, 2, 1, 1, 0, 0, 0);

  auto shallow = pp.Make(0, mjGEOM_BOX, 2, 1, 1, 3.5, 0, 0);
  EXPECT_NEAR(RunCcdWithCanary(shallow, b, s), -0.5, MjTol(1e-5, 1e-4));
  EXPECT_LT(s.normal[0], -0.999);

  auto deep = pp.Make(0, mjGEOM_BOX, 2, 1, 1, 0, 0.2, 0);
  EXPECT_NEAR(RunCcdWithCanary(deep, b, s), -1.8, MjTol(1e-5, 1e-4));
  EXPECT_LT(s.normal[1], -0.999);
}

// overlapping cuboids with multicontact (parry #315)
TEST_F(MjCollisionGjkFuzzTest, ParryCuboidOverlapMulticontact) {
  PrimitivePair pp;
  mjCCDStatus s;
  auto a = pp.Make(0, mjGEOM_BOX, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5);
  auto b = pp.Make(1, mjGEOM_BOX, 0.5, 0.5, 0.5, 1.2, 0.5, 0.5);
  EXPECT_NEAR(RunCcdWithCanary(a, b, s, kDefaultCcdIter, kTolerance, 4, 1.0),
              -0.3, MjTol(1e-5, 1e-4));
  EXPECT_EQ(s.nx, 4);
  EXPECT_GT(s.normal[0], 0.999);
}

// grazing triangle-triangle contact (parry #246/#253)
TEST_F(MjCollisionGjkFuzzTest, ParryGrazingTriTri) {
  PrimitivePair pp;
  mjCCDStatus s;
  FlexSimplex fa, fb;
  const Vec3d a0 = {-13.174434, 1.0, 8.736801};
  const Vec3d a1 = {3.5251038, 1.0, 12.1};
  const Vec3d a2 = {3.2048466, 1.0, 12.218325};
  const Vec3d b2 = {-2.349647, 1.0, 11.037681};
  fa.SetTriangle(a0, a1, a2);
  fb.SetTriangle({-1.63, 0.0, 11.19}, {-2.349647, 0.0, 11.037681}, b2);
  double gap = PointTriDist(b2, a0, a1, a2);
  EXPECT_NEAR(RunCcdWithCanary(fa.Obj(pp), fb.Obj(pp), s, kDefaultCcdIter,
                               kTolerance, 1, 1.0),
              gap, MjTol(1e-5, 5e-5));
  EXPECT_NEAR(RunCcdWithCanary(fa.Obj(pp, 0.01), fb.Obj(pp, 0.01), s),
              gap - 0.01, MjTol(5e-4, 5e-4));
}

// off-origin cylinder-cuboid contact (parry #157)
TEST_F(MjCollisionGjkFuzzTest, ParryOffOriginCylinderBox) {
  PrimitivePair pp;
  mjCCDStatus s;
  mjtNum qy[4];
  AxisAngle(qy, 1, 0, 0, mjPI / 2);
  auto c = pp.Make(0, mjGEOM_CYLINDER, 0.5, 0.925, 0, 10.97, 0.925, 61.02, qy);
  auto b = pp.Make(1, mjGEOM_BOX, 0.05, 0.75, 0.5, 11.50, 0.75, 60.5);
  double expected = std::hypot(11.45 - 10.97, 61.02 - 61.0) - 0.5;
  mjtNum d = RunCcdWithCanary(c, b, s, kDefaultCcdIter, kTolerance, 1, 10.0);
  EXPECT_LT(d, 0);
  EXPECT_NEAR(d, expected, MjTol(5e-4, 5e-4));
}

// degenerate view frustums up to 5e5:1 dynamic range (parry #157)
TEST_F(MjCollisionGjkFuzzTest, ParryViewFrustums) {
  CheckFrustumPair({{-0.7938391, 5.1101756, 0.1773476},
                    {-5.293839, 0.6101756, -4.3226523},
                    {-5.293839, 0.6101756, 5.6773477},
                    {-0.7938391, 5.1101756, 1.1773477},
                    {-0.7938391, 6.1101756, 0.1773476},
                    {-5.293839, 10.610176, -4.3226523},
                    {-5.293839, 10.610176, 5.6773477},
                    {-0.7938391, 6.1101756, 1.1773477}},
                   {{8.114634, 4.6308937, 0.76987207},
                    {-18.83664, -53.96347, -649.29565},
                    {-608.7832, -53.96347, -208.59384},
                    {6.93474, 4.6308937, 1.6512758},
                    {8.253552, 5.426136, 0.9558364},
                    {50.62288, 343.65768, -556.3136},
                    {-539.3237, 343.65768, -115.611725},
                    {7.073659, 5.426136, 1.8372401}},
                   MjTol(1e-2, 1e-2));

  CheckFrustumPair({{0.45838028, 5.7372417, 0.61019015},
                    {1000.35846, -994.1628, 1000.51013},
                    {1000.35834, -994.1628, -999.48987},
                    {0.45838028, 5.7372417, 0.41019014},
                    {0.45838028, 5.9372416, 0.61019015},
                    {1000.35846, 1005.8372, 1000.51013},
                    {1000.35834, 1005.8372, -999.48987},
                    {0.45838028, 5.9372416, 0.41019014}},
                   {{-0.4522132, 8.780189, 15.508082},
                    {72537.12, -72390.1, -81439.88},
                    {-74725.21, -72390.1, -79438.195},
                    {-0.45368585, 8.780189, 15.508101},
                    {-0.45221695, 8.780969, 15.507806},
                    {72161.625, 5710.25, -109064.305},
                    {-75100.7, 5710.25, -107062.62},
                    {-0.4536896, 8.780969, 15.507825}},
                   MjTol(0.1, 0.1));
}

// coaxial, offset, rotated, and disjoint 100:1 cylinders (parry #396)
TEST_F(MjCollisionGjkFuzzTest, ParryCoaxialCylinders) {
  PrimitivePair pp;
  auto big = pp.Make(0, mjGEOM_CYLINDER, 100.0, 50.0, 0, 0, 0, 0);
  auto z_ext = [](double ax) { return 1.5 * std::cos(ax) + std::sin(ax); };
  const struct {
    const char* name;
    double dx, dy, dz, ax, expected;
  } cases[] = {
      {"coax_origin", 0, 0, 0, 0, -51.5},
      {"offset_x", 0.01, 0, 0, 0, -51.5},
      {"offset_z", 0, 0, 0.01, 0, -51.49},
      {"offset_y", 0, -0.01, 0, 0, -51.5},
      {"offset_diag", 3, -2, 5, 0, -46.5},
      {"rot_small", 0, 0, 0, 0.01, -(50.0 + z_ext(0.01))},
      {"rot_half", 0, 0, 0, 0.5, -(50.0 + z_ext(0.5))},
      {"rot_pi2", 0, 0, 0, mjPI / 2, -51.0},
      {"sep_z51.6", 0, 0, 51.6, 0, 0.1},
      {"sep_z60", 0, 0, 60.0, 0, 8.5},
      {"sep_z200", 0, 0, 200.0, 0, 148.5},
      {"sep_x101.1", 101.1, 0, 0, 0, 0.1},
      {"sep_x110", 110.0, 0, 0, 0, 9.0},
      {"sep_x500", 500.0, 0, 0, 0, 399.0},
      {"sep_rot_z53", 0, 0, 53.0, 0.7, 53.0 - 50.0 - z_ext(0.7)},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    mjtNum q[4];
    AxisAngle(q, 1, 0, 0, c.ax);
    auto sm = pp.Make(1, mjGEOM_CYLINDER, 1.0, 1.5, 0, c.dx, c.dy, c.dz, q);
    mjCCDStatus s;
    mjtNum d = RunCcdWithCanary(big, sm, s);
    EXPECT_EQ(d < 0, c.expected < 0);
    EXPECT_NEAR(d, c.expected, MjTol(1e-3, 1e-2));
  }
}

// large-coordinate segment and capsule vs tall box (parry #415)
TEST_F(MjCollisionGjkFuzzTest, ParryLargeCoordSegmentVsBox) {
  PrimitivePair pp;
  mjCCDStatus s;
  FlexSimplex seg;
  seg.SetSegment({60, 10, 0}, {10, 0, 0});
  auto oseg = seg.Obj(pp);

  auto box_z10 = pp.Make(1, mjGEOM_BOX, 10, 100, 10, 50, 50, 0);
  EXPECT_NEAR(RunCcdWithCanary(oseg, box_z10, s), -10.0, MjTol(1e-4, 1e-3));

  auto box_z500 = pp.Make(1, mjGEOM_BOX, 10, 100, 500, 50, 50, 0);
  EXPECT_NEAR(RunCcdWithCanary(oseg, box_z500, s), -20.0, MjTol(1e-3, 5e-2));

  double len = std::hypot(50.0, 10.0);
  mjtNum qz[4], qy[4], qcap[4];
  AxisAngle(qz, 0, 0, 1, std::atan2(10.0, 50.0));
  AxisAngle(qy, 0, 1, 0, mjPI / 2);
  mju_mulQuat(qcap, qz, qy);
  auto ocap = pp.Make(0, mjGEOM_CAPSULE, 0.01, len / 2, 0, 35, 5, 0, qcap);
  EXPECT_NEAR(RunCcdWithCanary(ocap, box_z500, s), -20.01, MjTol(1e-3, 5e-2));
}

// 100:1 capsule and sphere vertical sweep vs 100 m floor box (parry #70)
TEST_F(MjCollisionGjkFuzzTest, ParryFloorSweep100To1) {
  PrimitivePair pp;
  mjCCDStatus s;
  auto floor = pp.Make(1, mjGEOM_BOX, 50, 50, 50, 0, 0, -50);
  for (int i = 0; i < 60; ++i) {
    double z = -0.5 + (1.0 / 60.0) * i;
    SCOPED_TRACE(::testing::Message() << "deep step " << i);
    auto cap = pp.Make(0, mjGEOM_CAPSULE, 0.5, 0.5, 0, 0, 0, z);
    EXPECT_NEAR(RunCcdWithCanary(cap, floor, s), z - 1.0, MjTol(1e-6, 1e-4));
    auto sph = pp.Make(0, mjGEOM_SPHERE, 0.5, 0, 0, 0, 0, z);
    EXPECT_NEAR(RunCcdWithCanary(sph, floor, s), z - 0.5, MjTol(1e-6, 1e-4));
  }
  for (int i = 0; i < 60; ++i) {
    double z = 0.5 + (0.5 / 60.0) * i;
    SCOPED_TRACE(::testing::Message() << "grazing step " << i);
    auto cap = pp.Make(0, mjGEOM_CAPSULE, 0.5, 0.5, 0, 0, 0, z);
    EXPECT_NEAR(RunCcdWithCanary(cap, floor, s), z - 1.0, MjTol(1e-6, 1e-4));
  }
}

// cuboid swap symmetry on overhanging, rotated, and edge-touch poses
// (parry #431)
TEST_F(MjCollisionGjkFuzzTest, ParryCuboidSwapSymmetry) {
  PrimitivePair pp;
  auto c1 = pp.Make(0, mjGEOM_BOX, 1, 1, 1, 0, 0, 0);
  mjtNum q45[4], q30[4];
  AxisAngle(q45, 0, 0, 1, mjPI / 4);
  double a30 = mjPI / 6;
  AxisAngle(q30, 0, 1, 0, a30);

  const struct {
    const char* name;
    double sx, sy, sz, px, py, pz;
    const mjtNum* q;
    double expected;
    mjtNum tol;
  } cases[] = {
      {"overhang", 1, 2, 2, -5.573167, 0, 0, nullptr, 3.573167,
       MjTol(1e-5, 1e-4)},
      {"diag45", 1, 1, 1, 4, 4, 0, q45, 3.0 * std::sqrt(2.0) - 1.0,
       MjTol(1e-5, 1e-4)},
      {"edge30", 1, 1, 1, 5, 0, 5, q30,
       std::hypot(4.0 - std::cos(a30) - std::sin(a30),
                  4.0 - std::cos(a30) + std::sin(a30)),
       MjTol(1e-5, 1e-4)},
      {"edge_touch", 1, 1, 1, 2.0 + 1e-4, 2.0 + 5e-5, 2.0, nullptr,
       std::hypot(1e-4, 5e-5), MjTol(1e-6, 1e-5)},
  };
  mjCCDStatus s;
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    auto b = pp.Make(1, mjGEOM_BOX, c.sx, c.sy, c.sz, c.px, c.py, c.pz, c.q);
    mjtNum d12 = RunCcdWithCanary(c1, b, s);
    mjtNum d21 = RunCcdWithCanary(b, c1, s);
    EXPECT_NEAR(d12, c.expected, c.tol);
    EXPECT_NEAR(d21, d12, MjTol(1e-6, 1e-5));
  }
}

// dist_cutoff pruning symmetry for cylinder-triangle pair (parry #79)
TEST_F(MjCollisionGjkFuzzTest, ParryCutoffSymmetry) {
  PrimitivePair pp;
  mjCCDStatus s;
  auto cyl = pp.Make(0, mjGEOM_CYLINDER, 1.0, 0.5, 0, 0, 0, 0);
  FlexSimplex tri;
  tri.SetTriangle({1, 0, -1}, {-1, 0, -1}, {0, 1, -1});
  auto otri = tri.Obj(pp);
  EXPECT_EQ(
      RunCcdWithCanary(cyl, otri, s, kDefaultCcdIter, kTolerance, 1, 0.49),
      mjMAX_LIMIT);
  EXPECT_EQ(
      RunCcdWithCanary(otri, cyl, s, kDefaultCcdIter, kTolerance, 1, 0.49),
      mjMAX_LIMIT);
  EXPECT_NEAR(
      RunCcdWithCanary(cyl, otri, s, kDefaultCcdIter, kTolerance, 1, 0.6), 0.5,
      MjTol(1e-5, 1e-4));
  EXPECT_NEAR(
      RunCcdWithCanary(otri, cyl, s, kDefaultCcdIter, kTolerance, 1, 0.6), 0.5,
      MjTol(1e-5, 1e-4));
}

// duplicate-vertex and collinear triangles (parry #76, #111)
TEST_F(MjCollisionGjkFuzzTest, ParryDegenerateTriangles) {
  PrimitivePair pp;
  mjCCDStatus s;
  FlexSimplex tri, pt;

  Vec3d a = {2.27699995, -7.9000001, 16.3180008};
  Vec3d b = {-0.569999993, -8.10000038, 16.6070004};
  Vec3d p = {1.10000002, -7.9000001, 16.5879993};
  tri.SetTriangle(a, b, b);
  pt.SetPoint(p);
  EXPECT_NEAR(RunCcdWithCanary(tri.Obj(pp), pt.Obj(pp), s),
              PointSegDist(p, a, b), MjTol(1e-5, 1e-4));

  tri.SetTriangle({1.811, -2.871, 17.464}, {1.811, 1.629, 17.464},
                  {1.811, -1.521, 17.464});
  pt.SetPoint({2.811, 0.0, 17.464});
  EXPECT_NEAR(RunCcdWithCanary(tri.Obj(pp), pt.Obj(pp), s), 1.0,
              MjTol(1e-5, 1e-4));

  tri.SetTriangle({0, 0, 0}, {100, 0, 0}, {160, 0, 0});
  pt.SetPoint({10, 10, 0});
  EXPECT_NEAR(RunCcdWithCanary(tri.Obj(pp), pt.Obj(pp), s), 10.0,
              MjTol(1e-5, 1e-3));

  pt.SetPoint({10, 0, 0});
  mjtNum on_seg = RunCcdWithCanary(tri.Obj(pp), pt.Obj(pp), s);
  EXPECT_TRUE(std::isfinite(on_seg));
  EXPECT_NEAR(on_seg, 0.0, MjTol(1e-5, 1e-4));
}

// NaN box position must terminate within max_iterations without hanging
// (parry #395)
TEST_F(MjCollisionGjkFuzzTest, ParryNanInputTerminates) {
  PrimitivePair pp;
  mjCCDStatus s;
  mjtNum qnan = std::numeric_limits<mjtNum>::quiet_NaN();
  auto b_nan = pp.Make(0, mjGEOM_BOX, 1, 1, 1, qnan, 0, 0);
  auto b_ok = pp.Make(1, mjGEOM_BOX, 1, 1, 1, 0, 0, 0);
  RunCcdWithCanary(b_nan, b_ok, s, kDefaultCcdIter);
  EXPECT_LE(s.gjk_iterations, kDefaultCcdIter);
  EXPECT_LE(s.epa_iterations, kDefaultCcdIter);
  EXPECT_GE(s.nx, 0);
}

// 1000:1 box size ratio at yaw=1.1 rad (genesis)
TEST_F(MjCollisionGjkFuzzTest, GenesisSizeRatio1000) {
  PrimitivePair pp;
  const double yaw = 1.1;
  const double c = std::cos(yaw), sn = std::sin(yaw);
  mjtNum qyaw[4];
  AxisAngle(qyaw, 0, 0, 1, yaw);
  auto big = pp.Make(0, mjGEOM_BOX, 8.0, 8.0, 8.0, 0, 0, 8.0, qyaw);

  auto make_small = [&](double depth, double ly, double lz) {
    double lx = 8.0 + 0.008 - depth;
    return pp.Make(1, mjGEOM_BOX, 0.008, 0.008, 0.008, c * lx - sn * ly,
                   sn * lx + c * ly, 8.0 + lz, qyaw);
  };

  mjCCDStatus st;
  auto sm_graz = make_small(0.0, -3.36, 0.8);
  EXPECT_NEAR(
      RunCcdWithCanary(big, sm_graz, st, kDefaultCcdIter, kTolerance, 1, 1.0),
      0.0, MjTol(1e-6, 1e-4));

  auto sm_press = make_small(0.004, -3.3, 0.8);
  EXPECT_NEAR(
      RunCcdWithCanary(big, sm_press, st, kDefaultCcdIter, kTolerance, 1, 1.0),
      -0.004, MjTol(1e-6, 1e-4));
  EXPECT_GT(st.normal[0] * c + st.normal[1] * sn, 0.999);

  EXPECT_NEAR(
      RunCcdWithCanary(big, sm_press, st, kDefaultCcdIter, kTolerance, 4, 1.0),
      -0.004, MjTol(1e-6, 1e-4));
  EXPECT_EQ(st.nx, 4);

  EXPECT_NEAR(
      RunCcdWithCanary(sm_press, big, st, kDefaultCcdIter, kTolerance, 4, 1.0),
      -0.004, MjTol(1e-6, 1e-4));
}

// near-contact boxes at origin and (100, -80, 3) m offset (newton)
TEST_F(MjCollisionGjkFuzzTest, NewtonNearContactOffOrigin) {
  PrimitivePair pp;
  mjCCDStatus st;
  const double gaps[] = {-0.001, 0.0, 5e-5, 9.5e-5, 0.001};
  const double origins[2][3] = {{0, 0, 0}, {100, -80, 3}};
  const mjtNum margin = 0.002;

  for (const auto& orig : origins) {
    for (double ang : {0.0, 0.63}) {
      double dx = std::cos(ang), dy = std::sin(ang);
      mjtNum q[4];
      AxisAngle(q, 0, 0, 1, ang);
      for (int sw : {0, 1}) {
        for (double gap : gaps) {
          SCOPED_TRACE(::testing::Message()
                       << "orig=" << orig[0] << " ang=" << ang << " sw=" << sw
                       << " gap=" << gap);
          double shift = 0.02 + gap;
          double p0[3] = {orig[0], orig[1], orig[2]};
          double p1[3] = {orig[0] + dx * shift, orig[1] + dy * shift, orig[2]};
          const double* pa = sw ? p1 : p0;
          const double* pb = sw ? p0 : p1;
          auto a = pp.Make(0, mjGEOM_BOX, 0.01, 0.02, 0.03, pa[0], pa[1], pa[2],
                           q, margin);
          auto b = pp.Make(1, mjGEOM_BOX, 0.01, 0.02, 0.03, pb[0], pb[1], pb[2],
                           q, margin);
          EXPECT_NEAR(
              RunCcdWithCanary(a, b, st, kDefaultCcdIter, kTolerance, 4, 0.01),
              gap - margin, MjTol(1e-6, 5e-5));
          double sign = sw ? -1.0 : 1.0;
          EXPECT_GT(st.normal[0] * sign * dx + st.normal[1] * sign * dy, 0.999);
        }
      }
    }
  }
}

// 17 cm off-origin convex hull vs tiny triangle (newton)
TEST_F(MjCollisionGjkFuzzTest, NewtonOffOriginConvexHull) {
  std::vector<Vec3d> hull = {
      {0.14592893421649933, -0.17731179296970367, -0.15459845960140228},
      {0.30726319551467896, -0.17731179296970367, -0.15459845960140228},
      {0.14592893421649933, -0.17731179296970367, -0.08912084996700287},
      {0.30726319551467896, -0.17731179296970367, -0.08912084996700287},
      {0.14592893421649933, 0.25302475690841675, -0.08912088721990585},
      {0.30726319551467896, 0.25302475690841675, -0.08912088721990585},
      {0.14592893421649933, 0.25302475690841675, -0.15459850430488586},
      {0.30726319551467896, 0.25302475690841675, -0.15459850430488586},
  };
  TwoMeshPair hm(hull, hull);
  ASSERT_NE(hm.model, nullptr);
  hm.SetBody(0, 0, 0, 0.20000000298023224);

  const double bx = 0.18269123136997223;
  const double by = -0.1676918864250183;
  const double bz = 0.18899677693843842;
  FlexSimplex tri;
  tri.SetTriangle({bx - 0.0022889524698257446, by - 0.0025248676538467407,
                   bz - 0.07601077854633331},
                  {bx - 0.0016302913427352905, by - 0.002526000142097473,
                   bz - 0.07601077854633331},
                  {bx - 0.0022889524698257446, by - 0.003824576735496521,
                   bz - 0.07669369876384735});
  // reference Euclidean separation for the Newton fixture
  constexpr double kHullGap = 0.0014239252;
  PrimitivePair pp;
  mjCCDStatus st;
  EXPECT_NEAR(RunCcdWithCanary(tri.Obj(pp), hm.Obj(0), st, kDefaultCcdIter,
                               kTolerance, 1, 1.0),
              kHullGap, MjTol(1e-5, 5e-5));
  EXPECT_NEAR(RunCcdWithCanary(tri.Obj(pp, 0.002), hm.Obj(0, 0.002), st,
                               kDefaultCcdIter, kTolerance, 1, 1.0),
              kHullGap - 0.002, MjTol(1e-5, 5e-5));
}

// 0.7 mm thin slab vs tilted triangle with 0.8 um dip (newton)
TEST_F(MjCollisionGjkFuzzTest, NewtonThinSlabSubMicron) {
  PrimitivePair pp;
  mjCCDStatus st;
  auto slab = pp.Make(0, mjGEOM_BOX, 0.0007, 2.0, 0.1, 0, 0, 0);
  FlexSimplex tri;
  tri.SetTriangle({0.0006992, -0.999, -0.05}, {0.0006992, -0.999, 0.05},
                  {0.0007006, -1.001, -0.05});
  auto ot = tri.Obj(pp);
  EXPECT_NEAR(RunCcdWithCanary(slab, ot, st), -8e-7, MjTol(2e-6, 2e-6));
  EXPECT_NEAR(RunCcdWithCanary(ot, slab, st), -8e-7, MjTol(2e-6, 2e-6));
  EXPECT_NEAR(RunCcdWithCanary(slab, ot, st, kDefaultCcdIter, 1e-9), -8e-7,
              MjTol(1e-7, 5e-7));
  EXPECT_GT(st.normal[0], 0.99);
}

// high-aspect triangle distance invariance across all 6 vertex permutations
// (jolt)
TEST_F(MjCollisionGjkFuzzTest, JoltNeedleTrianglePermutations) {
  PrimitivePair pp;
  FlexSimplex origin;
  origin.SetPoint({0, 0, 0});
  auto op = origin.Obj(pp);

  const Vec3d tris[3][3] = {
      {{100, 1, 0}, {100, 1, 1}, {-100, 1, 0}},
      {{99.9999847, 0.946687222, 99.9999847},
       {-100.010002, 0.977360725, -100.010002},
       {-100.000137, 0.977310658, -100.000137}},
      {{-0.132395342, -0.294095188, -0.164812326},
       {-0.126054004, -0.283950001, -0.159065604},
       {-0.154956535, -0.284792334, -0.160523415}},
  };
  constexpr int kPerms[6][3] = {
      {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0},
  };
  for (int t = 0; t < 3; ++t) {
    SCOPED_TRACE(::testing::Message() << "case " << t);
    double exact = PointTriDist({0, 0, 0}, tris[t][0], tris[t][1], tris[t][2]);
    double lo = 1e30, hi = -1e30;
    for (const auto& p : kPerms) {
      FlexSimplex tri;
      tri.SetTriangle(tris[t][p[0]], tris[t][p[1]], tris[t][p[2]]);
      mjCCDStatus s;
      double d = RunCcdWithCanary(tri.Obj(pp), op, s);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
      EXPECT_NEAR(d, exact, MjTol(1e-6, 1e-4));
    }
    EXPECT_LT(hi - lo, MjTol(1e-10, 1e-5));
  }
}

// long capsule (h=75) vs embedded rotated box with 1.02/0.98 bracket (jolt)
TEST_F(MjCollisionGjkFuzzTest, JoltLongCapsuleVsBox) {
  PrimitivePair pp;
  mjtNum qb[4];
  MatToQuat(qb,
            {0.516170502, 0.815010250, -0.263298869, -0.803887904, 0.354940295,
             -0.477264702, -0.295520246, 0.458012700, 0.838386655});
  auto box = pp.Make(0, mjGEOM_BOX, 1.5, 0.75, 1.25, -10.2214508, -18.6808319,
                     40.7468987, qb);
  auto cap = pp.Make(1, mjGEOM_CAPSULE, 1.5, 75.0, 0, -9.68538570, -18.0328083,
                     41.3212280);
  mjCCDStatus s;
  mjtNum d = RunCcdWithCanary(cap, box, s);
  ASSERT_LT(d, 0);
  ASSERT_GT(mju_norm3(s.normal), 0.99);
  CheckTranslationBracket(cap, box, d, s.normal);
}

// tiny triangle in the exterior Voronoi region of corner obox[2] of a ~375 m
// oriented cube (jolt)
TEST_F(MjCollisionGjkFuzzTest, JoltSmallTriVsOrientedBox) {
  const std::vector<Vec3d> obox = {
      {125.932892, -374.712250, 364.192169},
      {319.492218, -73.2614441, 475.009613},
      {-122.277550, -152.200287, 192.441437},
      {71.2817841, 149.250519, 303.258881},
      {-77.8921967, -359.410797, 678.579712},
      {115.667137, -57.9600067, 789.397095},
      {-326.102631, -136.898834, 506.828949},
      {-132.543304, 164.551971, 617.646362},
  };
  TwoMeshPair om(obox, obox);
  ASSERT_NE(om.model, nullptr);
  const Vec3d t0 = {-81.5637589, -126.987244, -146.771729};
  const Vec3d t1 = {-81.8749924, -127.270691, -146.544403};
  const Vec3d t2 = {-81.6972275, -127.383545, -146.773254};
  PrimitivePair pp;
  FlexSimplex tri;
  tri.SetTriangle(t0, t1, t2);
  mjCCDStatus s;
  EXPECT_NEAR(RunCcdWithCanary(om.Obj(0), tri.Obj(pp), s),
              PointTriDist(obox[2], t0, t1, t2), MjTol(1e-3, 1e-2));
}

// parallel triangle edge near cylinder gap with tight cutoff (jolt #1008)
TEST_F(MjCollisionGjkFuzzTest, JoltParallelTriVsCylinder) {
  PrimitivePair pp;
  mjtNum qy[4];
  AxisAngle(qy, 1, 0, 0, mjPI / 2);
  FlexSimplex tri;
  tri.SetTriangle({-42.7954292, -0.647318780, 12.4227943},
                  {-29.9111290, -0.647318780, 12.4227943},
                  {-42.7954292, -4.86970234, 12.4227943});
  auto cyl = pp.Make(0, mjGEOM_CYLINDER, 0.25, 0.85, 0, -42.8155518,
                     -4.32299995, 12.1734285, qy);
  double expected_gap =
      std::hypot(-42.7954292 + 42.8155518, 12.4227943 - 12.1734285) - 0.25;
  mjCCDStatus s;
  EXPECT_NEAR(RunCcdWithCanary(cyl, tri.Obj(pp), s, kDefaultCcdIter, kTolerance,
                               1, 0.001),
              expected_gap, MjTol(1e-5, 1e-5));
}

// triangle piercing triangle and near-concentric spheres (jolt)
TEST_F(MjCollisionGjkFuzzTest, JoltPiercingTrianglesAndSpheres) {
  PrimitivePair pp;
  mjCCDStatus s;
  FlexSimplex t1, t2;
  t1.SetTriangle({-1, 0, 1}, {1, 0, 1}, {0, 0, -1});
  t2.SetTriangle({-1, 1, 0}, {1, 1, 0}, {0, -0.01, 0});
  EXPECT_NEAR(RunCcdWithCanary(t1.Obj(pp), t2.Obj(pp), s), -0.01,
              MjTol(1e-4, 1e-4));

  auto s1 = pp.Make(0, mjGEOM_SPHERE, 2.0, 0, 0, 1, 2, 3);
  auto s2 = pp.Make(1, mjGEOM_SPHERE, 1.8, 0, 0, 1.1, 2, 3);
  EXPECT_NEAR(RunCcdWithCanary(s1, s2, s), -3.7, MjTol(1e-5, 1e-4));
}

// full 360 deg yaw sweep (0.75 deg steps) of box mesh hovering 0.5 mm above a
// hull with dist_cutoff=1 mm (jolt)
TEST_F(MjCollisionGjkFuzzTest, JoltHullBoxYawSweep) {
  const std::vector<Vec3d> hv = {
      {-2.5, -0.25, -1.5}, {-2.5, 0.25, -1.5}, {2.5, -0.25, -1.5},
      {-2.5, -0.25, 1.5},  {-2.5, 0.25, 1.5},  {2.5, 0.25, -1.5},
      {2.5, -0.25, 1.5},   {2.5, 0.25, 1.5},
  };
  const std::vector<Vec3d> bv = {
      {-0.25, -0.75, -0.375}, {-0.25, -0.75, 0.375}, {-0.25, 0.75, -0.375},
      {-0.25, 0.75, 0.375},   {0.25, -0.75, -0.375}, {0.25, -0.75, 0.375},
      {0.25, 0.75, -0.375},   {0.25, 0.75, 0.375},
  };
  TwoMeshPair pair(bv, hv);
  ASSERT_NE(pair.model, nullptr);
  mjtNum qoff[4];
  AxisAngle(qoff, 0, 1, 0, -mjPI / 4);

  for (int i = 0; i < 481; ++i) {
    SCOPED_TRACE(::testing::Message() << "angle index " << i);
    double ang = (i + 1) * (mjPI / 4) / 60.0;
    mjtNum qh[4], qb[4];
    AxisAngle(qh, 0, 1, 0, ang);
    mju_mulQuat(qb, qh, qoff);
    double c = std::cos(ang), sn = std::sin(ang);
    double lx = 0.1, ly = 1.0005, lz = -0.5;
    pair.SetBody(1, 0, 0, 0, qh);
    pair.SetBody(0, c * lx + sn * lz, ly, -sn * lx + c * lz, qb);
    mjCCDStatus st;
    mjtNum dist = RunCcdWithCanary(pair.Obj(0), pair.Obj(1), st,
                                   kDefaultCcdIter, kTolerance, 1, 0.001);
    ASSERT_NE(dist, mjMAX_LIMIT);
    EXPECT_NEAR(dist, 0.0005, MjTol(1e-5, 1e-4));
  }
}

// security-margin early-stop for near-touching cylinder and hull (coal)
TEST_F(MjCollisionGjkFuzzTest, CoalSecurityMarginEarlyStop) {
  const std::vector<Vec3d> hull = {
      {0.046375, 0.00757772228, 0.005},
      {0.0431722777, 0.004375, 0.015},
      {0.0431722777, 0.004375, 0.005},
      {0.046375, 0.00757772228, 0.015},
      {0.0481618095, 0.00448287736, 0.005},
      {0.0481618095, 0.00448287736, 0.015},
      {0.0462671226, 0.00258819045, 0.005},
      {0.0462671226, 0.00258819045, 0.015},
  };
  TwoMeshPair hm(hull, hull);
  ASSERT_NE(hm.model, nullptr);
  mjtNum q1[4], q2[4];
  MatToQuat(q2,
            {-0.942218055883911, -0.3349404191567146, 0.006328568674450093,
             0.3342530662571469, -0.9412098876665993, -0.04897790375590779,
             0.022361191024590513, -0.044032521773706874, 0.9987798126525235});
  hm.SetBody(0, 0.6923012889989508, -0.04651300446098569, 0.017245576511945117,
             q2);

  PrimitivePair pp;
  MatToQuat(q1, {0, 1, 0, -1, 0, 0, 0, 0, 1});
  auto ocyl = pp.Make(0, mjGEOM_CYLINDER, 0.00475, 0.00975, 0, 0.644559564,
                      -0.0300441924, 0.02398013223, q1);
  mjCCDStatus s;
  EXPECT_TRUE(std::isfinite(
      RunCcdWithCanary(ocyl, hm.Obj(0), s, kDefaultCcdIter, kTolerance, 1, 0)));
  EXPECT_NEAR(RunCcdWithCanary(ocyl, hm.Obj(0), s), 0.0, MjTol(1e-5, 1e-4));
}

// rotated touching/overlapping box-box under tight tolerance eps^0.75 (fcl)
TEST_F(MjCollisionGjkFuzzTest, FclRotatedBoxBox) {
  PrimitivePair pp;
  mjtNum qwf[4], mwf[9], qfb2[4], qb2[4];
  AxisAngle(qwf, 1, 2, -2, 0.1 * mjPI);
  mju_quat2Mat(mwf, qwf);
  MatToQuat(qfb2, {0.6, -0.8, 0, 0.8, 0.6, 0, 0, 0, 1});
  mju_mulQuat(qb2, qwf, qfb2);
  mjtNum tight_tol = std::pow(
      static_cast<double>(std::numeric_limits<mjtNum>::epsilon()), 0.75);

  mjCCDStatus s;
  for (double x : {-1.0, -0.9}) {
    double expected = -x - 1.0;
    for (double y : {0.0, 0.1, -0.05, -0.1}) {
      SCOPED_TRACE(::testing::Message() << "x=" << x << " y=" << y);
      mjtNum p1l[3] = {0, 0, static_cast<mjtNum>(0.5)};
      mjtNum p2l[3] = {static_cast<mjtNum>(x), static_cast<mjtNum>(y),
                       static_cast<mjtNum>(0.5)};
      mjtNum p1[3], p2[3];
      mju_mulMatVec3(p1, mwf, p1l);
      mju_mulMatVec3(p2, mwf, p2l);
      auto b1 = pp.Make(0, mjGEOM_BOX, 0.5, 0.5, 0.5, p1[0], p1[1], p1[2], qwf);
      auto b2 = pp.Make(1, mjGEOM_BOX, 0.3, 0.4, 0.5, p2[0], p2[1], p2[2], qb2);
      EXPECT_NEAR(RunCcdWithCanary(b1, b2, s), expected, MjTol(1e-5, 1e-4));
      EXPECT_NEAR(RunCcdWithCanary(b1, b2, s, kDefaultCcdIter, tight_tol),
                  expected, MjTol(1e-5, 1e-4));
    }
  }
}

// extreme segment aspect ratios (up to 1e10:1) vs point (fcl doSimplex2)
TEST_F(MjCollisionGjkFuzzTest, FclExtremeAspectSegment) {
  PrimitivePair pp;
  mjCCDStatus s;
  FlexSimplex seg, pt;

  pt.SetPoint({0, 1.0, 0});
  seg.SetSegment({-1e10, 0, 0}, {3.0, 0, 0});
  EXPECT_NEAR(RunCcdWithCanary(seg.Obj(pp), pt.Obj(pp), s), 1.0,
              MjTol(1e-4, 1e-2));
  seg.SetSegment({-1e5, 0, 0}, {3.0, 0, 0});
  EXPECT_NEAR(RunCcdWithCanary(seg.Obj(pp), pt.Obj(pp), s), 1.0,
              MjTol(1e-4, 1e-2));

  double eps2 = 2.0 * std::numeric_limits<mjtNum>::epsilon();
  seg.SetSegment({-1.0, eps2, 0}, {1.0, eps2, 0});
  pt.SetPoint({0, 0, 0});
  mjtNum d = RunCcdWithCanary(seg.Obj(pp), pt.Obj(pp), s);
  EXPECT_TRUE(std::isfinite(d));
  EXPECT_NEAR(d, eps2, MjTol(1e-10, 1e-6));
}

// --- geom-pair coverage, sloped heightfields, and EPA status codes ---

// analytic depth and normal checks for ellipsoid and cylinder-mesh pairs
TEST_F(MjCollisionGjkFuzzTest, GeomPairNormalAndDepthSmoke) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="box" scale="0.2 0.2 0.2"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <geom name="sphere" size="0.2"/>
      <geom name="ellip1" type="ellipsoid" size="0.25 0.15 0.2" pos="0.35 0 0"/>
      <geom name="ellip2" type="ellipsoid" size="0.2 0.3 0.18"/>
      <geom name="cyl" type="cylinder" size="0.2 0.25" pos="0.3 0 0"/>
      <geom name="mesh" type="mesh" mesh="box" pos="0.3 0 0"/>
      <geom name="cyl_hit" type="cylinder" size="0.2 0.25" pos="0.65 0 0"/>
      <geom name="cyl_far" type="cylinder" size="0.2 0.25" pos="1.0 0 0"/>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_NE(m, nullptr);
  MjDataPtr d = MakeData(m);
  mj_kinematics(m.get(), d.get());

  const struct {
    const char* a;
    const char* b;
    double expected;
  } pairs[] = {
      {"sphere", "ellip1", -0.1}, {"ellip2", "cyl", -0.1},
      {"ellip2", "mesh", -0.1},   {"mesh", "cyl_hit", -0.05},
      {"cyl_far", "mesh", 0.3},
  };
  for (const auto& p : pairs) {
    SCOPED_TRACE(::testing::Message() << p.a << "-" << p.b);
    mjCCDObj o1, o2;
    mjc_initCCDObj(&o1, m.get(), d.get(), mj_name2id(m.get(), mjOBJ_GEOM, p.a),
                   0);
    mjc_initCCDObj(&o2, m.get(), d.get(), mj_name2id(m.get(), mjOBJ_GEOM, p.b),
                   0);
    mjCCDStatus st;
    mjtNum dist = RunCcdWithCanary(o1, o2, st);
    EXPECT_NEAR(dist, p.expected, MjTol(1e-4, 5e-4));
    if (p.expected < 0) {
      EXPECT_LT(dist, 0);
      EXPECT_NEAR(mju_norm3(st.normal), 1.0, MjTol(1e-5, 1e-4));
      EXPECT_GT(st.normal[0], 0.99);
    } else {
      EXPECT_GT(dist, 0);
    }
  }
}

// sloped heightfield collisions against ellipsoid, cylinder, and mesh geoms
TEST_F(MjCollisionGjkFuzzTest, SlopedHfieldSmoke) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <asset>
      <hfield name="ramp" nrow="3" ncol="3" size="1 1 0.5 0.1"
        elevation="0 0.5 1  0 0.5 1  0 0.5 1"/>
      <mesh name="cube" scale="0.1 0.1 0.1"
        vertex="-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1
                -1 -1  1  1 -1  1  1 1  1  -1 1  1"/>
    </asset>
    <worldbody>
      <geom name="hf" type="hfield" hfield="ramp"/>
      <body pos="0 -0.5 0.32">
        <freejoint/>
        <geom name="ellip" type="ellipsoid" size="0.12 0.12 0.1"/>
      </body>
      <body pos="0 0 0.31">
        <freejoint/>
        <geom name="cyl" type="cylinder" size="0.1 0.1"/>
      </body>
      <body pos="0 0.5 0.31">
        <freejoint/>
        <geom name="mesh" type="mesh" mesh="cube"/>
      </body>
    </worldbody>
  </mujoco>)";
  MjModelPtr m = LoadModelFromString(kXml);
  ASSERT_NE(m, nullptr);
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // ramp normal for linear elevation rise of 0.5 over length 2
  double nlen = std::hypot(0.25, 1.0);
  mjtNum expected_n[3] = {static_cast<mjtNum>(-0.25 / nlen), 0,
                          static_cast<mjtNum>(1.0 / nlen)};
  const int g_ellip = mj_name2id(m.get(), mjOBJ_GEOM, "ellip");
  const int g_cyl = mj_name2id(m.get(), mjOBJ_GEOM, "cyl");
  const int g_mesh = mj_name2id(m.get(), mjOBJ_GEOM, "mesh");
  bool seen_ellip = false, seen_cyl = false, seen_mesh = false;
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& c = d->contact[i];
    SCOPED_TRACE(::testing::Message()
                 << "contact " << i << " geom2=" << c.geom2);
    EXPECT_LT(c.dist, 0);
    EXPECT_GT(mju_dot3(c.frame, expected_n), 0.99);
    seen_ellip |= (c.geom2 == g_ellip);
    seen_cyl |= (c.geom2 == g_cyl);
    seen_mesh |= (c.geom2 == g_mesh);
  }
  EXPECT_TRUE(seen_ellip);
  EXPECT_TRUE(seen_cyl);
  EXPECT_TRUE(seen_mesh);
}

// reachable mjEPAStatus codes via mjc_ccd
TEST_F(MjCollisionGjkFuzzTest, ReachableEpaStatusCodes) {
  PrimitivePair pp;
  mjCCDStatus s;

  // separated pair does not run EPA
  auto a = pp.Make(0, mjGEOM_BOX, 0.5, 0.5, 0.5, 0, 0, 0);
  auto b = pp.Make(1, mjGEOM_BOX, 0.5, 0.5, 0.5, 2.0, 0, 0);
  EXPECT_NEAR(RunCcdWithCanary(a, b, s), 1.0, MjTol(1e-6, 1e-5));
  EXPECT_EQ(s.epa_status, mjEPA_NOCONTACT);

  // overlapping boxes succeed
  auto c = pp.Make(1, mjGEOM_BOX, 0.5, 0.5, 0.5, 0.8, 0, 0);
  EXPECT_NEAR(RunCcdWithCanary(a, c, s), -0.2, MjTol(1e-6, 1e-5));
  EXPECT_EQ(s.epa_status, mjEPA_SUCCESS);

  // degenerate 1D collinear triangle vs point on segment
  FlexSimplex col, pt;
  col.SetTriangle({0, 0, 0}, {100, 0, 0}, {160, 0, 0});
  pt.SetPoint({10, 0, 0});
  RunCcdWithCanary(col.Obj(pp), pt.Obj(pp), s);
  EXPECT_EQ(s.epa_status, mjEPA_P3_BAD_NORMAL);

  // coplanar 2D triangle containing origin has zero normal thickness
  FlexSimplex t1, t2;
  t1.SetTriangle({-1, -1, 0}, {2, -1, 0}, {0, 2, 0});
  t2.SetPoint({0, 0, 0});
  RunCcdWithCanary(t1.Obj(pp), t2.Obj(pp), s);
  EXPECT_THAT(s.epa_status, AnyOf(mjEPA_P3_ORIGIN_ON_FACE, mjEPA_P3_INVALID_V4,
                                  mjEPA_P3_INVALID_V5));
}

}  // namespace
}  // namespace mujoco
