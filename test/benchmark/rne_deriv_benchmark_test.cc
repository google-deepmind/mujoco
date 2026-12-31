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

// Microbenchmarks for RNE derivatives and implicit-in-velocity integration.

#include <algorithm>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <benchmark/benchmark.h>
#include "absl/base/attributes.h"
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_derivative.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

std::string MakeSerialChainXml(int n) {
  std::ostringstream os;
  os << "<mujoco><size memory=\"64M\"/>"
        "<option gravity=\"0.3 -0.5 -9.81\">"
        "<flag contact=\"disable\"/></option><worldbody>\n";
  for (int i = 0; i < n; i++) {
    int ax = i % 3;
    os << "<body pos=\"0 0 0.25\" euler=\"" << (13 * i % 37 - 18) << " "
       << (7 * i % 29 - 14) << " " << (11 * i % 31 - 15) << "\">\n"
       << "<joint axis=\"" << (ax == 0) << " " << (ax == 1) << " " << (ax == 2)
       << "\"/>\n"
       << "<geom type=\"capsule\" fromto=\"0 0 0 0 0 0.25\" size=\"0.03\" "
          "mass=\"1\"/>\n";
  }
  for (int i = 0; i < n; i++) os << "</body>\n";
  os << "</worldbody></mujoco>\n";
  return os.str();
}

void EmitTreeBody(std::ostringstream& os, int& rem, int id, int bf) {
  int ax = id % 3;
  os << "<body pos=\"" << (0.1 * ((id % 3) - 1)) << " 0.05 0.15\" euler=\""
     << (17 * id % 41 - 20) << " " << (9 * id % 23 - 11) << " 5\">\n"
     << "<joint axis=\"" << (ax == 0) << " " << (ax == 1) << " " << (ax == 2)
     << "\"/>\n"
     << "<geom type=\"box\" size=\"0.03 0.04 0.08\" mass=\"0.8\"/>\n";
  int children = std::min(bf, rem);
  rem -= children;
  for (int c = 0; c < children; c++) {
    int share = rem / (children - c);
    rem -= share;
    EmitTreeBody(os, share, id * bf + c + 1, bf);
  }
  os << "</body>\n";
}

std::string MakeBranchedTreeXml(int n, int bf) {
  std::ostringstream os;
  os << "<mujoco><size memory=\"64M\"/>"
        "<option><flag contact=\"disable\"/></option><worldbody>\n";
  int rem = n - 1;
  EmitTreeBody(os, rem, 1, bf);
  os << "</worldbody></mujoco>\n";
  return os.str();
}

struct BenchModel {
  mjModel* m = nullptr;
  mjData* d = nullptr;

  BenchModel(const std::string& xml_or_path, bool is_path, bool rne_only) {
    if (is_path) {
      m = LoadModelFromPath(xml_or_path.c_str());
    } else {
      char err[1024] = "";
      m = LoadModelFromString(xml_or_path.c_str(), err, sizeof(err)).release();
    }
    if (rne_only) {
      m->opt.disableflags |= mjDSBL_SPRING | mjDSBL_DAMPER | mjDSBL_ACTUATION;
    }
    d = mj_makeData(m);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(-1.5, 1.5);
    std::vector<mjtNum> dq(m->nv);
    for (int i = 0; i < m->nv; i++) {
      dq[i] = static_cast<mjtNum>(0.5 * u(rng));
      d->qvel[i] = static_cast<mjtNum>(2.0 * u(rng));
    }
    if (m->nv) mj_integratePos(m, d->qpos, dq.data(), 1);
    mj_forward(m, d);
  }

  ~BenchModel() {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
};

void RunRneVel(benchmark::State& state, const std::string& xml_or_path,
               bool is_path) {
  BenchModel fx(xml_or_path, is_path, /*rne_only=*/true);
  for (auto _ : state) {
    mjd_smooth_vel(fx.m, fx.d, /*flg_bias=*/1);
    benchmark::DoNotOptimize(fx.d->qDeriv[0]);
  }
}

void RunImplicit(benchmark::State& state, const std::string& xml_or_path,
                 bool is_path, bool full, bool full_step) {
  BenchModel fx(xml_or_path, is_path, /*rne_only=*/false);
  fx.m->opt.integrator = full ? mjINT_IMPLICIT : mjINT_IMPLICITFAST;
  unsigned int spec = mjSTATE_FULLPHYSICS | mjSTATE_CTRL;
  std::vector<mjtNum> saved(mj_stateSize(fx.m, spec));
  mj_getState(fx.m, fx.d, saved.data(), spec);
  mj_forward(fx.m, fx.d);
  std::vector<mjtNum> qpos0(fx.d->qpos, fx.d->qpos + fx.m->nq);
  std::vector<mjtNum> qvel0(fx.d->qvel, fx.d->qvel + fx.m->nv);
  for (auto _ : state) {
    if (full_step) {
      mj_setState(fx.m, fx.d, saved.data(), spec);
      mj_step(fx.m, fx.d);
    } else {
      mj_implicit(fx.m, fx.d);
      mju_copy(fx.d->qpos, qpos0.data(), fx.m->nq);
      mju_copy(fx.d->qvel, qvel0.data(), fx.m->nv);
    }
    benchmark::DoNotOptimize(fx.d->qacc[0]);
  }
}

// Control benchmark (unaffected by mjd_rne_vel changes).
ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_Control_Rne_humanoid(
    benchmark::State& state) {
  BenchModel fx("../model/humanoid/humanoid.xml", /*is_path=*/true,
                /*rne_only=*/true);
  std::vector<mjtNum> res(fx.m->nv);
  for (auto _ : state) {
    mj_rne(fx.m, fx.d, /*flg_acc=*/0, res.data());
    benchmark::DoNotOptimize(res[0]);
  }
}
BENCHMARK(BM_Control_Rne_humanoid);

#define REG_RNE_VEL(tag, xml, is_path)                                        \
  ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_RneVel_##tag(benchmark::State& state) { \
    RunRneVel(state, xml, is_path);                                           \
  }                                                                           \
  BENCHMARK(BM_RneVel_##tag)

REG_RNE_VEL(serial10, MakeSerialChainXml(10), false);
REG_RNE_VEL(serial30, MakeSerialChainXml(30), false);
REG_RNE_VEL(serial50, MakeSerialChainXml(50), false);
REG_RNE_VEL(serial100, MakeSerialChainXml(100), false);
REG_RNE_VEL(bf2_31, MakeBranchedTreeXml(31, 2), false);
REG_RNE_VEL(bf2_127, MakeBranchedTreeXml(127, 2), false);
REG_RNE_VEL(humanoid, "../model/humanoid/humanoid.xml", true);
REG_RNE_VEL(boxpile, "../test/benchmark/testdata/boxpile.xml", true);
REG_RNE_VEL(inertia, "../test/benchmark/testdata/inertia.xml", true);

#define REG_IMPLICIT(tag, xml, is_path)                      \
  ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_Implicit_##tag##_full( \
      benchmark::State& state) {                             \
    RunImplicit(state, xml, is_path, /*full=*/true, false);  \
  }                                                          \
  BENCHMARK(BM_Implicit_##tag##_full);                       \
  ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_Implicit_##tag##_fast( \
      benchmark::State& state) {                             \
    RunImplicit(state, xml, is_path, /*full=*/false, false); \
  }                                                          \
  BENCHMARK(BM_Implicit_##tag##_fast);                       \
  ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_Step_##tag##_imp(      \
      benchmark::State& state) {                             \
    RunImplicit(state, xml, is_path, /*full=*/true, true);   \
  }                                                          \
  BENCHMARK(BM_Step_##tag##_imp);                            \
  ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_Step_##tag##_impfast(  \
      benchmark::State& state) {                             \
    RunImplicit(state, xml, is_path, /*full=*/false, true);  \
  }                                                          \
  BENCHMARK(BM_Step_##tag##_impfast)

REG_IMPLICIT(humanoid, "../model/humanoid/humanoid.xml", true);
REG_IMPLICIT(serial50, MakeSerialChainXml(50), false);
REG_IMPLICIT(serial100, MakeSerialChainXml(100), false);

}  // namespace
}  // namespace mujoco
