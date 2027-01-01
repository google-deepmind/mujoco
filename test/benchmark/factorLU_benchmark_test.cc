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

// Microbenchmarks for mju_factorLUSparse and mju_solveLUSparse, with
// mj_factorI controls.

#include <cmath>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <benchmark/benchmark.h>
#include "absl/base/attributes.h"
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_core_smooth.h"
#include "src/engine/engine_derivative.h"
#include "src/engine/engine_util_blas.h"
#include "src/engine/engine_util_misc.h"
#include "src/engine/engine_util_solve.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

constexpr int kBatch = 16;

const char* AxisForIndex(int k) {
  switch (k % 3) {
    case 0:
      return "1 0 0";
    case 1:
      return "0 1 0";
    default:
      return "0 0 1";
  }
}

std::string BuildSerialXml(int n) {
  std::ostringstream out;
  out << "<mujoco>\n  <option integrator=\"implicit\"/>\n  <worldbody>\n";
  for (int i = 0; i < n; i++) {
    out << "    <body pos=\"0.1 0.02 0\">\n"
        << "      <joint type=\"hinge\" axis=\"" << AxisForIndex(i)
        << "\" damping=\"1\"/>\n"
        << "      <geom type=\"sphere\" size=\"0.05\" mass=\"1\""
        << " contype=\"0\" conaffinity=\"0\"/>\n";
  }
  for (int i = 0; i < n; i++) {
    out << "    </body>\n";
  }
  out << "  </worldbody>\n</mujoco>\n";
  return out.str();
}

void AppendBinaryTree(std::ostringstream& out, int count, int depth) {
  if (count <= 0) return;
  int rem = count - 1;
  int left = rem / 2;
  int right = rem - left;
  out << "  <body pos=\"0.1 0.05 0.02\">\n"
      << "    <joint type=\"hinge\" axis=\"" << AxisForIndex(depth)
      << "\" damping=\"1\"/>\n"
      << "    <geom type=\"sphere\" size=\"0.05\" mass=\"1\""
      << " contype=\"0\" conaffinity=\"0\"/>\n";
  AppendBinaryTree(out, left, depth + 1);
  AppendBinaryTree(out, right, depth + 1);
  out << "  </body>\n";
}

std::string BuildBinaryTreeXml(int n) {
  std::ostringstream out;
  out << "<mujoco>\n  <option integrator=\"implicit\"/>\n  <worldbody>\n";
  AppendBinaryTree(out, n, 0);
  out << "  </worldbody>\n</mujoco>\n";
  return out.str();
}

struct FactorLUData {
  MjModelPtr model;
  MjDataPtr data;
  std::vector<mjtNum> A;        // M - h*qDeriv in full D sparsity (nD)
  std::vector<mjtNum> LU;       // working buffer (nD)
  std::vector<mjtNum> LU_fact;  // factored LU for solve benchmarks (nD)
  std::vector<mjtNum> M;        // mass matrix copy for mj_factorI (nC)
  std::vector<mjtNum> vec;      // RHS vector (nv)
  std::vector<mjtNum> res;      // solution vector (nv)
  std::vector<int> scratch;     // factorization workspace (nv)
  std::vector<int> half_index;  // every other tree's DOFs (simulates sleep)

  explicit FactorLUData(MjModelPtr m_in) : model(std::move(m_in)) {
    mjModel* m = model.get();
    m->opt.integrator = mjINT_IMPLICIT;
    data = MakeData(model);
    mjData* d = data.get();
    for (int i = 0; i < m->nv; i++) {
      d->qvel[i] = static_cast<mjtNum>(0.5 * std::sin(i + 1.0));
    }
    mj_forward(m, d);
    mjd_smooth_vel(m, d, /*flg_bias=*/1);

    A.resize(m->nD);
    mju_gatherMasked(A.data(), d->M, m->mapM2D, m->nD);
    mju_addToScl(A.data(), d->qDeriv, -m->opt.timestep, m->nD);

    LU.resize(m->nD);
    LU_fact = A;
    scratch.resize(m->nv);
    mju_factorLUSparse(LU_fact.data(), m->nv, scratch.data(), m->D_rownnz,
                       m->D_rowadr, m->D_colind, nullptr);

    M.assign(d->M, d->M + m->nC);
    vec.resize(m->nv);
    res.resize(m->nv);
    for (int i = 0; i < m->nv; i++) {
      vec[i] = static_cast<mjtNum>(0.2 + 0.3 * i);
    }

    // select alternating kinematic trees to exercise index != nullptr
    for (int i = 0; i < m->nv; i++) {
      if (m->dof_treeid[i] % 2 == 0) {
        half_index.push_back(i);
      }
    }
  }
};

MjModelPtr LoadByPath(const char* path) {
  return MjModelPtr(LoadModelFromPath(path));
}

void RunFactorLU(benchmark::State& state, FactorLUData& f,
                 bool use_half_index) {
  const mjModel* m = f.model.get();
  const int nv = m->nv;
  const int nD = m->nD;
  const int n = use_half_index ? static_cast<int>(f.half_index.size()) : nv;
  const int* index = use_half_index ? f.half_index.data() : nullptr;

  while (state.KeepRunningBatch(kBatch)) {
    for (int i = 0; i < kBatch; i++) {
      mju_copy(f.LU.data(), f.A.data(), nD);
      int clamped =
          mju_factorLUSparse(f.LU.data(), n, f.scratch.data(), m->D_rownnz,
                             m->D_rowadr, m->D_colind, index);
      benchmark::DoNotOptimize(clamped);
      benchmark::DoNotOptimize(f.LU.data());
    }
  }
  state.SetItemsProcessed(state.iterations());
}

void RunSolveLU(benchmark::State& state, FactorLUData& f) {
  const mjModel* m = f.model.get();
  const int nv = m->nv;

  while (state.KeepRunningBatch(kBatch)) {
    for (int i = 0; i < kBatch; i++) {
      mju_solveLUSparse(f.res.data(), f.LU_fact.data(), f.vec.data(), nv,
                        m->D_rownnz, m->D_rowadr, m->D_diag, m->D_colind,
                        nullptr);
      benchmark::DoNotOptimize(f.res.data());
    }
  }
  state.SetItemsProcessed(state.iterations());
}

void RunFactorI(benchmark::State& state, FactorLUData& f) {
  const mjModel* m = f.model.get();
  mjData* d = f.data.get();

  while (state.KeepRunningBatch(kBatch)) {
    for (int i = 0; i < kBatch; i++) {
      mju_copy(d->qLD, f.M.data(), m->nC);
      int clamped = mj_factorI(d->qLD, d->qLDiagInv, m->nv, m->M_rownnz,
                               m->M_rowadr, m->M_colind, nullptr);
      benchmark::DoNotOptimize(clamped);
      benchmark::DoNotOptimize(d->qLD);
    }
  }
  state.SetItemsProcessed(state.iterations());
}

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_humanoid(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("humanoid/humanoid.xml"));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_humanoid);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_serial10(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildSerialXml(10)));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_serial10);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_serial30(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildSerialXml(30)));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_serial30);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_serial50(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildSerialXml(50)));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_serial50);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_serial100(
    benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildSerialXml(100)));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_serial100);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_bf2_31(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildBinaryTreeXml(31)));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_bf2_31);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_bf2_127(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildBinaryTreeXml(127)));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_bf2_127);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_boxpile(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("../test/benchmark/testdata/boxpile.xml"));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_boxpile);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_boxpile_half(
    benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("../test/benchmark/testdata/boxpile.xml"));
  RunFactorLU(state, f, /*use_half_index=*/true);
}
BENCHMARK(BM_factorLU_boxpile_half);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorLU_inertia(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("../test/benchmark/testdata/inertia.xml"));
  RunFactorLU(state, f, /*use_half_index=*/false);
}
BENCHMARK(BM_factorLU_inertia);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_solveLU_humanoid(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("humanoid/humanoid.xml"));
  RunSolveLU(state, f);
}
BENCHMARK(BM_solveLU_humanoid);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_solveLU_serial100(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildSerialXml(100)));
  RunSolveLU(state, f);
}
BENCHMARK(BM_solveLU_serial100);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_solveLU_bf2_127(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildBinaryTreeXml(127)));
  RunSolveLU(state, f);
}
BENCHMARK(BM_solveLU_bf2_127);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_solveLU_boxpile(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("../test/benchmark/testdata/boxpile.xml"));
  RunSolveLU(state, f);
}
BENCHMARK(BM_solveLU_boxpile);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_solveLU_inertia(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("../test/benchmark/testdata/inertia.xml"));
  RunSolveLU(state, f);
}
BENCHMARK(BM_solveLU_inertia);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorI_humanoid_ctrl(
    benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadByPath("humanoid/humanoid.xml"));
  RunFactorI(state, f);
}
BENCHMARK(BM_factorI_humanoid_ctrl);

ABSL_ATTRIBUTE_NO_TAIL_CALL void BM_factorI_serial100_ctrl(
    benchmark::State& state) {
  MujocoErrorTestGuard guard;
  FactorLUData f(LoadModelFromString(BuildSerialXml(100)));
  RunFactorI(state, f);
}
BENCHMARK(BM_factorI_serial100_ctrl);

}  // namespace
}  // namespace mujoco
