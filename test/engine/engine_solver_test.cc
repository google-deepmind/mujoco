// Copyright 2023 DeepMind Technologies Limited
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

// Tests for engine/engine_solver.c

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_metric.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::max;
using ::testing::NotNull;

using SolverTest = MujocoTest;

static const char* const kModelPath = "engine/testdata/solver/model.xml";
static const char* const kHumanoidPath = "engine/testdata/solver/humanoid.xml";

// compare accelerations produced by CG solver with and without islands
TEST_F(SolverTest, IslandsEquivalent) {
  const std::string xml_path = GetTestDataFilePath(kModelPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  model->opt.solver = mjSOL_CG;                // use CG solver
  model->opt.jacobian = mjJAC_SPARSE;          // use sparse
  model->opt.tolerance = 0;                    // set tolerance to 0
  model->opt.ls_tolerance = 0;                 // set ls_tolerance to 0
  model->opt.ccd_tolerance = 0;                // set ccd_tolerance to 0
  model->opt.disableflags |= mjDSBL_MULTICCD;  // disable multiccd

  int nv = model->nv;

  int state_size = mj_stateSize(model, mjSTATE_INTEGRATION);
  mjtNum* state = (mjtNum*)mju_malloc(sizeof(mjtNum) * state_size);

  mjData* data_island = mj_makeData(model);
  mjData* data_noisland = mj_makeData(model);

  constexpr int kNumTol = 3;
  mjtNum maxiter[kNumTol] = {30, 40, 60};
  // Below are 3 tolerances associated with 3 different iteration counts.
  // Tolerances are set with generous headroom (~2.5-12x above failure
  // thresholds). The point of this test is to show that CG convergence is
  // actually not very precise, simply changing whether islands are used changes
  // the solution by quite a lot, even at high iteration count and zero
  // {ls_}tolerance. Increasing the iteration count higher than 60 does not
  // improve convergence.
  // clang-format off
  mjtNum rtol[kNumTol] = {
      MjTol(2.5e-1, 2.5e-1),
      MjTol(3e-2, 2e-2),
      MjTol(1.3e-5, 2.8e-3)
  };
  // clang-format on

  for (int i = 0; i < kNumTol; ++i) {
    model->opt.iterations = maxiter[i];
    model->opt.ls_iterations = maxiter[i];

    for (bool coldstart : {true, false}) {
      mj_resetDataKeyframe(model, data_noisland, 0);

      if (coldstart) {
        model->opt.disableflags |= mjDSBL_WARMSTART;
      } else {
        model->opt.disableflags &= ~mjDSBL_WARMSTART;
      }

      mjtNum max_ratio = 0;
      mjtNum worst_diff = 0;
      mjtNum worst_scale = 1.0;
      mjtNum worst_expected = 0;
      mjtNum worst_actual = 0;
      std::string worst_time = "";
      int worst_dof = -1;

      while (data_noisland->time < .1) {
        mj_getState(model, data_noisland, state, mjSTATE_INTEGRATION);
        mj_setState(model, data_island, state, mjSTATE_INTEGRATION);

        model->opt.disableflags &= ~mjDSBL_ISLAND;  // enable islands
        mj_forward(model, data_island);

        model->opt.disableflags |= mjDSBL_ISLAND;  // disable islands
        mj_forward(model, data_noisland);

        for (int j = 0; j < nv; j++) {
          mjtNum diff = std::abs(data_noisland->qacc[j] - data_island->qacc[j]);
          mjtNum scale = 0.5 * max(static_cast<mjtNum>(2.0),
                                   std::abs(data_noisland->qacc[j]) +
                                       std::abs(data_island->qacc[j]));
          mjtNum ratio = diff / scale;
          if (ratio > max_ratio) {
            max_ratio = ratio;
            worst_diff = diff;
            worst_scale = scale;
            worst_expected = data_island->qacc[j];
            worst_actual = data_noisland->qacc[j];
            worst_time = std::to_string(data_noisland->time);
            worst_dof = j;
          }
        }

        mj_step(model, data_noisland);
      }

      // Assert once per condition with the worst offender.
      // rtol[i] is already scaled by MjTolScale() at initialization.
      mjtNum allowed_tol = worst_scale * rtol[i];
      EXPECT_NEAR(worst_actual, worst_expected, allowed_tol)
          << "Worst offender info:\n"
          << "time: " << worst_time << '\n'
          << "dof: " << worst_dof << '\n'
          << "maxiter: " << maxiter[i] << '\n'
          << "coldstart: " << coldstart << '\n'
          << "rtol: " << worst_scale * rtol[i] << '\n'
          << "actual diff: " << worst_diff << " (allowed: " << allowed_tol
          << ")";
    }
  }

  mj_deleteData(data_noisland);
  mj_deleteData(data_island);
  mju_free(state);
  mj_deleteModel(model);
}

// compare accelerations produced by CG/Newton solver with and without islands
TEST_F(SolverTest, IslandsEquivalentForward) {
  const std::string xml_path = GetTestDataFilePath(kModelPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  int nv = model->nv;

  // set tolerance to 0 so opt.iterations are always run
  model->opt.tolerance = 0;

  mjData* data_island = mj_makeData(model);
  mjData* data_noisland = mj_makeData(model);

  for (bool warmstart : {false, true}) {
    for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
      for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
        for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
          if (warmstart) {
            model->opt.disableflags &= ~mjDSBL_WARMSTART;
          } else {
            model->opt.disableflags |= mjDSBL_WARMSTART;
          }
          model->opt.jacobian = jacobian;
          model->opt.solver = solver;
          model->opt.cone = cone;

          // disable islands, reset and step both datas to populate warmstart
          model->opt.disableflags |= mjDSBL_ISLAND;
          mj_resetDataKeyframe(model, data_island, 0);
          mj_resetDataKeyframe(model, data_noisland, 0);
          mj_step(model, data_island);
          mj_step(model, data_noisland);

          // forward with islands disabled
          mj_forward(model, data_noisland);

          // forward with islands enabled
          model->opt.disableflags &= ~mjDSBL_ISLAND;  // enable islands
          mj_forward(model, data_island);

          mjtNum max_diff = 0;
          mjtNum worst_expected = 0;
          mjtNum worst_actual = 0;
          int worst_idx = -1;
          mjtNum scale = 0.5 * (mju_norm(data_noisland->qacc, nv) +
                                mju_norm(data_island->qacc, nv));
          mjtNum rtol =
              solver == mjSOL_CG ? MjTol(1e-8, 1e-4) : MjTol(1e-13, 1e-3);
          mjtNum worst_allowed = scale * rtol;

          for (int j = 0; j < nv; j++) {
            mjtNum diff =
                std::abs(data_island->qacc[j] - data_noisland->qacc[j]);
            if (diff > max_diff) {
              max_diff = diff;
              worst_expected = data_noisland->qacc[j];
              worst_actual = data_island->qacc[j];
              worst_idx = j;
            }
          }

          EXPECT_NEAR(worst_actual, worst_expected, worst_allowed)
              << "Worst offender in IslandsEquivalentForward:\n"
              << "idx: " << worst_idx << '\n'
              << "warmstart: " << warmstart << '\n'
              << "jacobian: " << (jacobian ? "sparse" : "dense") << '\n'
              << "solver: " << (solver == mjSOL_CG ? "CG" : "Newton") << '\n'
              << "cone: " << (cone == 1 ? "elliptic" : "pyramidal") << '\n'
              << "actual diff: " << max_diff << " (allowed: " << worst_allowed
              << ")";
        }
      }
    }
  }

  mj_deleteData(data_noisland);
  mj_deleteData(data_island);
  mj_deleteModel(model);
}

TEST_F(SolverTest, SolversEquivalent) {
  struct SolverTolerances {
    mjtNum newton;
    mjtNum cg;
    mjtNum pgs_pyramidal;
    mjtNum pgs_elliptic;
  };

  // Relative tolerances: 10x above failure thresholds on Linux, clang, x86-64.
  // MjTol(f64, f32) selects the appropriate tolerance for the current build.
  const struct {
    const char* path;
    SolverTolerances tolerances;
  } kConfigs[] = {
      {.path = kModelPath,
       .tolerances = {
           .newton = MjTol(1e-13, 1e-5),
           .cg = MjTol(1e-13, 1e-5),
           .pgs_pyramidal = MjTol(1e-13, 1e-5),
           .pgs_elliptic = MjTol(1e-3, 1e-3),
       }},
      {.path = kHumanoidPath,
       .tolerances = {
           .newton = MjTol(1e-13, 1e-5),
           .cg = MjTol(1e-12, 1e-5),
           .pgs_pyramidal = MjTol(1e-12, 1e-5),
           .pgs_elliptic = MjTol(1e-8, 1e-4),
       }},
  };

  for (const auto& config : kConfigs) {
    const std::string xml_path = GetTestDataFilePath(config.path);
    char error[1024];
    mjModel* model =
        mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
    ASSERT_THAT(model, NotNull()) << error;

    model->opt.tolerance = 0;                     // set tolerance to 0
    model->opt.iterations = 500;                  // set iterations to 500
    model->opt.disableflags |= mjDSBL_WARMSTART;  // disable warmstart
    int nv = model->nv;

    mjData* data = mj_makeData(model);
    mjData* data_truth = mj_makeData(model);

    for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
      model->opt.cone = cone;

      // use Newton Dense as ground truth
      model->opt.solver = mjSOL_NEWTON;
      model->opt.jacobian = mjJAC_DENSE;
      mj_resetDataKeyframe(model, data_truth, 0);
      mj_forward(model, data_truth);

      mjtNum scale = mju_norm(data_truth->qfrc_constraint, nv);

      for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG, mjSOL_PGS}) {
        mjtNum rtol;
        switch (solver) {
          case mjSOL_NEWTON:
            rtol = config.tolerances.newton;
            break;
          case mjSOL_CG:
            rtol = config.tolerances.cg;
            break;
          case mjSOL_PGS:
            rtol = cone == mjCONE_PYRAMIDAL ? config.tolerances.pgs_pyramidal
                                            : config.tolerances.pgs_elliptic;
            break;
        }

        mjtNum tolerance = scale * rtol;

        for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
          model->opt.solver = solver;
          model->opt.jacobian = jacobian;

          mj_resetDataKeyframe(model, data, 0);
          mj_forward(model, data);

          const char* cone_str =
              (cone == mjCONE_PYRAMIDAL ? "pyramidal" : "elliptic");
          const char* solver_str =
              (solver == mjSOL_NEWTON ? "Newton"
                                      : (solver == mjSOL_CG ? "CG" : "PGS"));
          const char* jacobian_str =
              (jacobian == mjJAC_DENSE ? "dense" : "sparse");

          mjtNum max_diff = 0;
          mjtNum worst_expected = 0;
          mjtNum worst_actual = 0;
          int worst_idx = -1;

          for (int j = 0; j < nv; j++) {
            mjtNum diff = std::abs(data->qfrc_constraint[j] -
                                   data_truth->qfrc_constraint[j]);
            if (diff > max_diff) {
              max_diff = diff;
              worst_expected = data_truth->qfrc_constraint[j];
              worst_actual = data->qfrc_constraint[j];
              worst_idx = j;
            }
          }

          EXPECT_NEAR(worst_actual, worst_expected, tolerance)
              << "Worst offender in SolversEquivalent:\n"
              << "idx: " << worst_idx << '\n'
              << "model: " << config.path << "\n"
              << "cone: " << cone_str << "\n"
              << "solver: " << solver_str << "\n"
              << "jacobian: " << jacobian_str << "\n"
              << "actual diff: " << max_diff << " (allowed: " << tolerance
              << ")";
        }
      }
    }

    mj_deleteData(data_truth);
    mj_deleteData(data);
    mj_deleteModel(model);
  }
}

TEST_F(SolverTest, EllipticLineSearchPrecisionDiagnostics) {
  std::string xml = R"(
  <mujoco>
    <option cone="elliptic" solver="Newton"/>
    <worldbody>
      <geom name="floor" type="plane" size="10 10 1"/>
      <body name="box" pos="0 0 0.499">
        <joint type="free"/>
        <geom type="box" size="0.5 0.5 0.5" mass="1" friction="0.5"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Set gravity to 0
  model->opt.gravity[0] = 0;
  model->opt.gravity[1] = 0;
  model->opt.gravity[2] = 0;

  for (double fn : {1e2, 1e4, 1e6, 1e8}) {
    mj_resetData(model.get(), data.get());

    // Apply large downward force
    data->qfrc_applied[2] = -fn;

    // Apply large lateral force (dynamic friction limit is 0.5 * fn)
    double ft = fn * 1.5;
    data->qfrc_applied[0] = ft;

    mj_forward(model.get(), data.get());

    int niter = std::min(data->solver_niter[0], mjNSOLVER);
    for (int i = 0; i < niter; ++i) {
      const mjSolverStat& stat = data->solver[i];
      EXPECT_GE(stat.improvement, -MjTol(1e-5, 100.0));
    }
  }
}

TEST_F(SolverTest, EllipticLineSearchCancellation) {
  std::string xml = R"(
  <mujoco>
    <option timestep="0.016" integrator="discrete" cone="elliptic" impratio="10"
            noslip_iterations="2">
      <flag refsafe="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .1" solref="0.002 1"/>
      <body pos="0 0 0.05">
        <freejoint/>
        <geom type="box" size=".05 .05 .05" mass="1" solref="0.002 1" condim="6"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Sliding box decelerating to rest across slightly perturbed initial
  // velocities: when the Newton step cancels the tangential velocity in the
  // elliptic cone middle zone, the linesearch second derivative must remain
  // positive without triggering a non-convexity warning.
  for (double v0 : {1.95, 1.97, 1.99, 2.01, 2.03, 2.05}) {
    mj_resetData(model.get(), data.get());
    data->qvel[0] = v0;
    data->qvel[1] = 1e-6;
    for (int i = 0; i < 120; ++i) {
      mj_step(model.get(), data.get());
    }
  }
}

// Newton terminates early when the decrement predicts sub-tolerance improvement
TEST_F(SolverTest, NewtonDecrementTermination) {
  const std::string xml_path = GetTestDataFilePath(kHumanoidPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  model->opt.solver = mjSOL_NEWTON;
  model->opt.disableflags |= mjDSBL_ISLAND;  // monolithic solve
  model->opt.iterations = 100;
  const mjtNum tolerance = MjTol(1e-6, 1e-4);

  int state_size = mj_stateSize(model, mjSTATE_FULLPHYSICS);
  mjtNum* state = (mjtNum*)mju_malloc(sizeof(mjtNum) * state_size);

  mjData* data = mj_makeData(model);
  mjData* data_test = mj_makeData(model);
  mjData* data_deep = mj_makeData(model);
  mj_resetDataKeyframe(model, data, 0);

  int nfired = 0;
  mjtNum max_leftover = 0;
  for (int step = 0; step < 200; step++) {
    model->opt.tolerance = tolerance;
    mj_step(model, data);
    mj_getState(model, data, state, mjSTATE_FULLPHYSICS);

    // solve with the test tolerance
    mj_setState(model, data_test, state, mjSTATE_FULLPHYSICS);
    mj_forward(model, data_test);

    // reference: tolerance 0 runs until the line search finds no improvement
    model->opt.tolerance = 0;
    mj_setState(model, data_deep, state, mjSTATE_FULLPHYSICS);
    mj_forward(model, data_deep);

    // accuracy: both runs produce identical iterates up to the test run's
    // stopping point, so the cost improvement forgone by early termination is
    // the sum of the deep run's remaining (scaled) improvements
    int niter = data_test->solver_niter[0];
    int niter_deep = std::min(data_deep->solver_niter[0], mjNSOLVER);
    mjtNum leftover = 0;
    for (int i = niter; i < niter_deep; i++) {
      leftover += max(static_cast<mjtNum>(0), data_deep->solver[i].improvement);
    }
    max_leftover = max(max_leftover, leftover);

    // count decrement terminations: the test run stopped while both existing
    // criteria were above tolerance, and the deep run shows that the next
    // iteration would have improved the cost by less than tolerance
    if (niter > 0 && niter < std::min(model->opt.iterations, mjNSOLVER) &&
        data_deep->solver_niter[0] > niter) {
      const mjSolverStat& last = data_test->solver[niter - 1];
      const mjSolverStat& next = data_deep->solver[niter];
      if (last.improvement >= tolerance && last.gradient >= tolerance &&
          next.improvement < tolerance) {
        nfired++;
      }
    }
  }

  EXPECT_LT(max_leftover, 10 * tolerance)
      << "early termination forgoes more than a small multiple of tolerance";
  EXPECT_GT(nfired, 0)
      << "no state exercised the Newton decrement termination criterion";

  mj_deleteData(data_deep);
  mj_deleteData(data_test);
  mj_deleteData(data);
  mju_free(state);
  mj_deleteModel(model);
}

// a settled, warmstarted scene certifies convergence and solves in zero
// iterations
TEST_F(SolverTest, WarmstartZeroIterations) {
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="1 1 .1"/>
      <body pos="0 0 0.1">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  MjDataPtr data = MakeData(model);
  model->opt.disableflags |=
      mjDSBL_ISLAND;  // monolithic solve: stats in slot 0
  model->opt.enableflags |= mjENBL_FWDINV;

  int nv = model->nv;
  int state_size = mj_stateSize(model.get(), mjSTATE_FULLPHYSICS);
  std::vector<mjtNum> state(state_size);
  std::vector<mjtNum> qacc(nv), qfrc(nv);

  // float32 cannot resolve the default tolerance: use a resolvable one
  const mjtNum tolerance = MjTol(1e-8, 1e-6);

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
      for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
        std::string config =
            std::string(solver == mjSOL_CG ? "CG" : "Newton") +
            (cone == mjCONE_ELLIPTIC ? "/elliptic" : "/pyramidal") +
            (jacobian == mjJAC_SPARSE ? "/sparse" : "/dense");
        model->opt.solver = solver;
        model->opt.cone = cone;
        model->opt.jacobian = jacobian;
        model->opt.tolerance = tolerance;

        // settle the box on the plane
        mj_resetData(model.get(), data.get());
        for (int i = 0; i < 500; i++) {
          mj_step(model.get(), data.get());
        }
        mj_getState(model.get(), data.get(), state.data(), mjSTATE_FULLPHYSICS);

        // solve once more: certificate fires, forward/inverse stay consistent
        mj_forward(model.get(), data.get());
        EXPECT_EQ(data->solver_niter[0], 0) << config;

        // thresholds here and below are ~10x above measured, per precision
        EXPECT_LT(data->solver_fwdinv[0], MjTol(1e-12, 1e-4)) << config;
        EXPECT_LT(data->solver_fwdinv[1], MjTol(1e-2, 2e-1)) << config;
        mju_copy(qacc.data(), data->qacc, nv);
        mju_copy(qfrc.data(), data->qfrc_constraint, nv);

        // control arm: tolerance = 0 disables the certificate, full solve from
        // the same state must agree with the skipped solve
        model->opt.tolerance = 0;
        mj_setState(model.get(), data.get(), state.data(), mjSTATE_FULLPHYSICS);
        mj_forward(model.get(), data.get());
        mjtNum dqacc = 0, dqfrc = 0;
        for (int j = 0; j < nv; j++) {
          dqacc = max(dqacc, std::abs(qacc[j] - data->qacc[j]));
          dqfrc = max(dqfrc, std::abs(qfrc[j] - data->qfrc_constraint[j]));
        }
        EXPECT_LT(dqacc, MjTol(2e-4, 1.5e-3)) << config;
        EXPECT_LT(dqfrc, MjTol(2e-2, 4e-1)) << config;

        // guard: a perturbed scene does not certify
        model->opt.tolerance = tolerance;
        mj_setState(model.get(), data.get(), state.data(), mjSTATE_FULLPHYSICS);
        data->qfrc_applied[0] = 5;
        mj_forward(model.get(), data.get());
        EXPECT_GT(data->solver_niter[0], 0) << config;
        data->qfrc_applied[0] = 0;
      }
    }
  }
}

// per-island certificates: settled islands solve in zero iterations while
// islands with new loads solve normally
TEST_F(SolverTest, WarmstartZeroIterationsIslands) {
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="2 2 .1"/>
      <body pos="-0.5 0 0.1">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
      <body pos="0.5 0 0.1">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // float32 cannot resolve the default tolerance: use a resolvable one
  model->opt.tolerance = MjTol(1e-8, 2e-6);

  // settle both boxes, islands enabled (default)
  for (int i = 0; i < 500; i++) {
    mj_step(model.get(), data.get());
  }

  // both islands certify: zero iterations everywhere
  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->nisland, 2);
  EXPECT_EQ(data->solver_niter[0], 0);
  EXPECT_EQ(data->solver_niter[1], 0);

  // kick the second box: its island solves, the settled island still certifies
  data->qfrc_applied[6] = 5;
  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->nisland, 2);
  int island1 = data->dof_island[0];
  int island2 = data->dof_island[6];
  ASSERT_GE(island1, 0);
  ASSERT_GE(island2, 0);
  ASSERT_NE(island1, island2);
  EXPECT_EQ(data->solver_niter[island1], 0);
  EXPECT_GT(data->solver_niter[island2], 0);
}

// warmstart compares costs independently per island and excludes unconstrained
// dofs from the Gauss term
TEST_F(SolverTest, WarmstartSelectedPerIsland) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <body pos="-0.5 0 0.095">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="100"/>
      </body>
      <body pos="0.5 0 0.045">
        <freejoint/>
        <geom type="box" size="0.06 0.08 0.05" mass="0.1"/>
      </body>
      <body pos="0 0 2">
        <freejoint/>
        <geom size="0.05" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  int nv = model->nv;
  ASSERT_EQ(nv, 18);

  for (mjtIntegrator integrator : {mjINT_EULER, mjINT_DISCRETE}) {
    for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG, mjSOL_PGS}) {
      for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
        SCOPED_TRACE(testing::Message()
                     << "integrator=" << integrator << " solver=" << solver
                     << " jacobian=" << jacobian);
        model->opt.integrator = integrator;
        model->opt.solver = solver;
        model->opt.jacobian = jacobian;
        model->opt.iterations = 100;
        model->opt.disableflags &= ~mjDSBL_ISLAND;
        mj_resetData(model.get(), data.get());
        mj_forward(model.get(), data.get());
        ASSERT_EQ(data->nisland, 2);
        ASSERT_EQ(data->nidof, 12);

        std::vector<mjtNum> opt = AsVector(data->qacc, nv);
        std::vector<mjtNum> sm = AsVector(data->qacc_smooth, nv);
        std::vector<mjtNum> opt0(opt.begin(), opt.begin() + 6);
        std::vector<mjtNum> sm1(sm.begin() + 6, sm.begin() + 12);
        std::vector<mjtNum> sm_free(sm.begin() + 12, sm.end());

        model->opt.iterations = 0;
        auto set_warmstart = [&](mjtNum box1_az) {
          mju_copy(data->qacc_warmstart, opt.data(), 6);
          mju_copy(data->qacc_warmstart + 6, sm.data() + 6, 12);
          data->qacc_warmstart[8] = box1_az;
        };

        // Mildly bad island 1: monolithic keeps both, per-island keeps only 0.
        mjtNum mild_az = (solver == mjSOL_PGS) ? opt[8] - 1 : sm[8] - 5;
        set_warmstart(mild_az);
        model->opt.disableflags |= mjDSBL_ISLAND;
        mj_forward(model.get(), data.get());
        ASSERT_NE(data->qacc[2], sm[2]);
        ASSERT_NE(data->qacc[8], sm[8]);
        std::vector<mjtNum> kept0 =
            (solver == mjSOL_PGS) ? AsVector(data->qacc, 6) : opt0;

        auto check_split = [&](const std::vector<int>* expected_state) {
          model->opt.disableflags &= ~mjDSBL_ISLAND;
          mj_forward(model.get(), data.get());
          ASSERT_EQ(data->nisland, 2);
          ASSERT_EQ(data->nidof, 12);
          int isl0 = data->dof_island[0];
          int isl1 = data->dof_island[6];
          ASSERT_GE(isl0, 0);
          ASSERT_GE(isl1, 0);
          ASSERT_NE(isl0, isl1);
          EXPECT_EQ(data->dof_island[12], -1);
          EXPECT_EQ(AsVector(data->qacc, 6), kept0);
          EXPECT_EQ(AsVector(data->qacc + 6, 6), sm1);
          EXPECT_EQ(AsVector(data->qacc + 12, 6), sm_free);
          if (solver == mjSOL_PGS) {
            bool any_nonzero0 = false;
            for (int e = 0; e < data->nefc; ++e) {
              if (data->efc_island[e] == isl0) {
                any_nonzero0 = any_nonzero0 || (data->efc_force[e] != 0);
              } else if (data->efc_island[e] == isl1) {
                EXPECT_EQ(data->efc_force[e], 0) << "efc " << e;
              }
            }
            EXPECT_TRUE(any_nonzero0);
          } else if (expected_state) {
            EXPECT_EQ(AsVector(data->efc_state, data->nefc), *expected_state);
          }
        };
        check_split(nullptr);

        // Hugely bad island 1: monolithic drops both, per-island keeps 0.
        set_warmstart(sm[8] - 10000);
        model->opt.disableflags |= mjDSBL_ISLAND;
        mj_forward(model.get(), data.get());
        ASSERT_EQ(data->qacc[2], sm[2]);
        ASSERT_EQ(data->qacc[8], sm[8]);
        std::vector<int> smooth_state = AsVector(data->efc_state, data->nefc);
        check_split(&smooth_state);

        // Single island with unconstrained dofs (nidof < nv): a huge warmstart
        // on the free body must not reject island 0's primal warmstart.
        if (solver != mjSOL_PGS) {
          data->qpos[9] = 2;
          mju_copy(data->qacc_warmstart, opt.data(), 6);
          mju_copy(data->qacc_warmstart + 6, sm.data() + 6, 12);
          data->qacc_warmstart[14] = sm[14] + 100000;

          model->opt.disableflags |= mjDSBL_ISLAND;
          mj_forward(model.get(), data.get());
          ASSERT_EQ(data->qacc[2], sm[2]);

          model->opt.disableflags &= ~mjDSBL_ISLAND;
          mj_forward(model.get(), data.get());
          ASSERT_EQ(data->nisland, 1);
          ASSERT_EQ(data->nidof, 6);
          EXPECT_EQ(AsVector(data->qacc, 6), opt0);
          EXPECT_EQ(AsVector(data->qacc + 6, 12),
                    AsVector(data->qacc_smooth + 6, 12));
        }
      }
    }
  }
}

// tolerance == 0 disables early termination, including the Newton decrement
TEST_F(SolverTest, ZeroToleranceDisablesTermination) {
  const std::string xml_path = GetTestDataFilePath(kHumanoidPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  model->opt.solver = mjSOL_NEWTON;
  model->opt.disableflags |= mjDSBL_ISLAND | mjDSBL_WARMSTART;
  model->opt.tolerance = 0;
  model->opt.iterations = 3;

  mjData* data = mj_makeData(model);
  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;
    mj_resetDataKeyframe(model, data, 0);
    mj_forward(model, data);
    EXPECT_EQ(data->solver_niter[0], 3)
        << "cone: " << (cone == mjCONE_ELLIPTIC ? "elliptic" : "pyramidal");
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

// With condim 6 and the default friction (1, 0.005, 0.0001) the local
// elliptic-cone Hessian spans the friction ratios squared, a condition number
// around 1e9, which exhausts the single-precision mantissa. Newton factorizes
// it per contact and folds the factor into the full Hessian with rank-1
// updates, so a Cholesky that responds to a vanishing pivot by clamping the
// diagonal and then dividing the rest of the column by it -- scaling that
// column by 1/sqrt(mindiag) -- injects enormous coupling where there is no
// curvature. This pose reached rank 4 of 6 one step before qacc went to NaN.
TEST_F(SolverTest, EllipticConeHessianSurvivesFrictionRatios) {
  constexpr char xml[] = R"(
  <mujoco>
    <default>
      <geom condim="6"/>
    </default>
    <worldbody>
      <geom name="floor" type="plane" size=".5 1 .01"/>
      <body name="b1" pos="0 0 .4" euler="5 4 3">
        <freejoint/>
        <geom type="box" pos="0 0 .06" size=".15 .15 .03"/>
        <geom type="box" pos="-.05 0 .005" size=".04 .04 .025" euler="1 1 1"/>
        <geom size=".05" pos=".1 -.1 .04"/>
      </body>
      <body name="b2" pos="0 0 .2">
        <joint type="ball" springdamper="0.1 1"/>
        <geom type="box" size=".2 .2 .05"/>
        <geom size=".05" pos=".1 .1 .05"/>
        <geom type="box" size=".05 .05 .01" pos=".1 -.1 .06" euler="2 2 2"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.cone = mjCONE_ELLIPTIC;
  model->opt.solver = mjSOL_NEWTON;

  // both factorizations reach the same pivot, at different steps
  for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
    model->opt.jacobian = jacobian;
    MjDataPtr data = MakeData(model);

    // bounded by step count, not by data->time: a divergence resets mjData and
    // rewinds the clock, so a time-based loop would never terminate
    for (int step = 0; step < 200; step++) {
      mj_step(model.get(), data.get());
      for (int i = 0; i < mjNWARNING; i++) {
        ASSERT_EQ(data->warning[i].number, 0)
            << "warning " << i << " at step " << step << ", jacobian "
            << jacobian;
      }
    }
  }
}

// With many sliding contacts, the sparse elliptic Newton solver rebuilds the
// cone-augmented factor with one refactorization instead of per-contact rank-1
// updates (cone folding). The folded factor must match the incremental one, so
// sparse and dense (which always uses rank-1 updates) must agree. The scene is
// a walled corner where a pile of 29 boxes clumps under diagonal gravity and
// slides steadily, holding most contacts in cone state; mixed condim exercises
// contact dim 3, 4 and 6.
TEST_F(SolverTest, ConeFoldEquivalent) {
  constexpr char xml[] = R"(
  <mujoco>
    <option cone="elliptic" solver="Newton" gravity="-8 -8 -10">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 .01"/>
      <geom name="wallx" type="box" size=".02 .5 .1" pos="-.5 0 .1"/>
      <geom name="wally" type="box" size=".5 .02 .1" pos="0 -.5 .1"/>
      <replicate count="2" offset="0 .11 0">
        <replicate count="2" offset=".11 0 0">
          <replicate count="2" offset="0 0 .11">
            <body pos="-.35 -.35 .06">
              <freejoint/>
              <geom type="box" size=".05 .05 .05"/>
            </body>
          </replicate>
        </replicate>
      </replicate>
      <body pos="-.1 -.1 .06">
        <freejoint/>
        <geom type="box" size=".05 .05 .05" condim="4" friction="1 .01 .01"/>
      </body>
      <body pos="-.1 -.25 .06">
        <freejoint/>
        <geom type="box" size=".05 .05 .05" condim="6" friction="1 .01 .0001"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.tolerance = 0;  // run all iterations for tight convergence
  int nv = model->nv;

  model->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr data_sparse = MakeData(model);
  MjDataPtr data_dense = MakeData(model);

  // let the pile fall and clump against the walls (sparse drives the state)
  for (int step = 0; step < 40; step++) {
    mj_step(model.get(), data_sparse.get());
  }

  int state_size = mj_stateSize(model.get(), mjSTATE_PHYSICS);
  std::vector<mjtNum> state(state_size);

  // compare sparse (folding) and dense (rank-1 updates) accelerations while
  // the clump slides
  for (int step = 0; step < 15; step++) {
    mj_getState(model.get(), data_sparse.get(), state.data(), mjSTATE_PHYSICS);

    model->opt.jacobian = mjJAC_SPARSE;
    mj_forward(model.get(), data_sparse.get());

    model->opt.jacobian = mjJAC_DENSE;
    mj_setState(model.get(), data_dense.get(), state.data(), mjSTATE_PHYSICS);
    mj_forward(model.get(), data_dense.get());

    for (int j = 0; j < nv; j++) {
      mjtNum scale = max(static_cast<mjtNum>(1), std::abs(data_dense->qacc[j]));
      EXPECT_NEAR(data_sparse->qacc[j] / scale, data_dense->qacc[j] / scale,
                  MjTol(1e-6, 1e-3))
          << "dof " << j << " at step " << step;
    }
    for (int i = 0; i < mjNWARNING; i++) {
      ASSERT_EQ(data_sparse->warning[i].number, 0)
          << "warning " << i << " at step " << step;
    }

    model->opt.jacobian = mjJAC_SPARSE;
    mj_step(model.get(), data_sparse.get());
  }
}

// A chain of thin capsules whose tip is connected to a slider: the connect
// fills H = M + J'*D*J, and once the chain sags, the twist pivots of the
// reverse factorization (the capsules' tiny axial inertia) are five orders of
// magnitude below their diagonals. In single precision rounding loses one:
// Newton must clamp and decouple it and continue, not abort or diverge.
TEST_F(SolverTest, NewtonHessianSurvivesLostPivot) {
  std::string xml = "<mujoco><worldbody>";
  for (int i = 0; i < 40; i++) {
    xml += (i == 0)    ? "<body pos='0 0 0'>"
           : (i == 39) ? "<body name='B_last' pos='.025 0 0'>"
                       : "<body pos='.025 0 0'>";
    xml += "<joint type='ball' damping='.015'/>";
    xml +=
        "<geom type='capsule' size='.005' fromto='0 0 0 .025 0 0' "
        "contype='0' conaffinity='0'/>";
  }
  for (int i = 0; i < 40; i++) {
    xml += "</body>";
  }
  xml += R"(
      <body name="slider" pos="1 0 0">
        <joint type="slide" axis="1 0 0" damping=".1"/>
        <geom size=".01" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <equality>
      <connect body1="B_last" body2="slider" anchor=".025 0 0"/>
    </equality>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.solver = mjSOL_NEWTON;

  for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
    for (int disableflags : {0, (int)mjDSBL_ISLAND}) {
      model->opt.jacobian = jacobian;
      model->opt.disableflags = disableflags;
      MjDataPtr data = MakeData(model);

      // bounded by step count: a divergence resets mjData and rewinds the clock
      for (int step = 0; step < 200; step++) {
        mj_step(model.get(), data.get());
      }
      EXPECT_EQ(data->warning[mjWARN_BADQACC].number, 0)
          << "jacobian " << jacobian << ", disableflags " << disableflags;
    }
  }
}

// When the arena has enough room for PrimalAllocate and CG but not for Newton's
// sparse Hessian/Cholesky factor, MakeHessian warns (mjWARN_CNSTRFULL) and
// mj_solPrimal falls back to CG instead of aborting in mj_stackAlloc.
TEST_F(SolverTest, NewtonFallsBackToCGOnArenaExhaustion) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast" solver="Newton"/>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <flexcomp name="cloth" type="grid" dim="2" count="20 20 1"
                spacing=".01 .01 .01" pos="0 0 .001" radius=".002" mass="1">
        <contact selfcollide="none"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // first run with ample arena to measure full Newton vs CG arena usage
  MjDataPtr data_full = MakeData(model);
  mj_step(model.get(), data_full.get());
  ASSERT_EQ(data_full->warning[mjWARN_CNSTRFULL].number, 0);

  model->opt.solver = mjSOL_CG;
  MjDataPtr data_cg = MakeData(model);
  mj_step(model.get(), data_cg.get());
  ASSERT_LT(data_cg->maxuse_arena, data_full->maxuse_arena);

  // set narena large enough for PrimalAllocate + CG, but too small for Newton's
  // L factor
  model->opt.solver = mjSOL_NEWTON;
  model->narena = (data_cg->maxuse_arena + data_full->maxuse_arena) / 2;
  MjDataPtr data_tight = MakeData(model);
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  mj_step(model.get(), data_tight.get());
  EXPECT_GT(data_tight->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(data_tight->warning[mjWARN_BADQACC].number, 0);

  // also test dense Newton with discrete flex metric (flg_metric && !is_sparse)
  static constexpr char xml_dense[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" jacobian="dense">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <flexcomp name="rod" type="grid" dim="1" count="12 1 1"
                spacing=".02 .02 .02" pos="0 0 .001" radius=".005" mass="1">
        <contact selfcollide="none"/>
        <elasticity young="1e3" damping="1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model_dense = LoadModelFromString(xml_dense, error, sizeof(error));
  ASSERT_THAT(model_dense.get(), NotNull()) << error;

  MjDataPtr dense_full = MakeData(model_dense);
  mj_step(model_dense.get(), dense_full.get());
  ASSERT_EQ(dense_full->warning[mjWARN_CNSTRFULL].number, 0);

  // set narena just above dense_full->maxuse_arena so PrimalAllocate + cg_buf
  // fit, but MakeHessian's metric_bytes reserve check fails and falls back to
  // CG (the margin scales with the precision, as the reserve does)
  model_dense->narena = dense_full->maxuse_arena + 128 * sizeof(mjtNum);
  MjDataPtr dense_tight = MakeData(model_dense);
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  mj_step(model_dense.get(), dense_tight.get());
  EXPECT_GT(dense_tight->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(dense_tight->warning[mjWARN_BADQACC].number, 0);

  // discrete 2D flex (flg_metric && is_sparse) where primalTryReorder adopts
  // perm and MakeHessian then runs out of arena for L and falls back to CG
  static constexpr char xml_disc[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <flexcomp name="sheet" type="grid" dim="2" count="10 10 1"
                spacing=".015 .015 .015" pos="0 0 .001" radius=".003" mass="1">
        <contact selfcollide="none"/>
        <elasticity young="1e3" damping="1" thickness=".004" elastic2d="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model_disc = LoadModelFromString(xml_disc, error, sizeof(error));
  ASSERT_THAT(model_disc.get(), NotNull()) << error;

  MjDataPtr disc_full = MakeData(model_disc);
  mj_forward(model_disc.get(), disc_full.get());
  ASSERT_EQ(disc_full->warning[mjWARN_CNSTRFULL].number, 0);

  MjDataPtr disc_cg = MakeData(model_disc);
  mj_forward(model_disc.get(), disc_cg.get());
  model_disc->opt.solver = mjSOL_CG;
  mj_fwdConstraint(model_disc.get(), disc_cg.get());
  ASSERT_EQ(disc_cg->warning[mjWARN_CNSTRFULL].number, 0);

  model_disc->opt.solver = mjSOL_NEWTON;
  MjDataPtr disc_tight = MakeData(model_disc);
  mj_forward(model_disc.get(), disc_tight.get());
  ASSERT_EQ(disc_tight->warning[mjWARN_CNSTRFULL].number, 0);
  // tighten narena right before mj_fwdConstraint so primalTryReorder adopts
  // perm and MakeHessian runs out of room for L, falling back to CG cleanly
  disc_tight->narena = disc_full->maxuse_arena - 4096;
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  mj_fwdConstraint(model_disc.get(), disc_tight.get());
  EXPECT_GT(disc_tight->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(disc_tight->warning[mjWARN_BADQACC].number, 0);
  for (int i = 0; i < model_disc->nv; i++) {
    EXPECT_NEAR(disc_tight->qacc[i], disc_cg->qacc[i], MjTol(1e-7, 1e-3))
        << "dof " << i;
  }
}

// primalTryReorder must reserve ctx->L_super (the second nv ints matching
// MakeHessian) so tight arenas decline reordering instead of permuting and then
// failing with mjWARN_CNSTRFULL.
TEST_F(SolverTest, PrimalTryReorderAccountsForLSuper) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="Euler" solver="Newton" jacobian="sparse">
      <flag island="disable"/>
    </option>
    <worldbody>
      <flexcomp name="cloth" type="grid" dim="2" count="20 20 1"
                spacing=".02 .02 .02" pos="0 0 1" euler="15 25 35"
                radius=".002" mass="1">
        <contact selfcollide="none"/>
        <edge equality="true"/>
        <pin id="0"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  MjDataPtr probe = MakeData(model);
  mj_forward(model.get(), probe.get());
  ASSERT_EQ(probe->warning[mjWARN_CNSTRFULL].number, 0);
  const mjtSize orig_narena = probe->narena;
  const mjtSize full_max = probe->maxuse_arena;

  auto run_with_narena = [&](mjtSize narena) {
    probe->narena = orig_narena;
    mj_forward(model.get(), probe.get());
    probe->warning[mjWARN_CNSTRFULL].number = 0;
    probe->narena = narena;
    probe->maxuse_arena = 0;
    probe->maxuse_stack = 0;
    mj_fwdConstraint(model.get(), probe.get());
  };

  // Find the smallest narena for which MakeHessian succeeds without warning.
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  mjtSize lo = full_max / 2;
  const mjtSize hi_init = std::min(orig_narena, full_max + 256 * model->nv);
  mjtSize hi = hi_init;
  while (lo < hi) {
    mjtSize mid = lo + (hi - lo) / 2;
    run_with_narena(mid);
    if (probe->warning[mjWARN_CNSTRFULL].number == 0) {
      hi = mid;
    } else {
      lo = mid + 1;
    }
  }
  const mjtSize min_ok = lo;
  ASSERT_LT(min_ok, hi_init);

  // Just below min_ok (inside the nv * sizeof(int) margin for ctx->L_super),
  // primalTryReorder must decline permutation instead of allocating permuted
  // scratch before MakeHessian fails.
  const mjtSize slack = (model->nv * sizeof(int)) / 2;
  run_with_narena((min_ok - slack) & ~mjtSize{63});
  const mjtSize stack_just_below = probe->maxuse_stack;

  // Well below min_ok (outside that margin), reordering is declined regardless.
  run_with_narena((min_ok - 4 * model->nv * sizeof(int)) & ~mjtSize{63});
  const mjtSize stack_well_below = probe->maxuse_stack;

  EXPECT_EQ(stack_just_below, stack_well_below)
      << "min_ok=" << min_ok << " full_max=" << full_max;
}

// Elliptic cone Hessian and PrimalEval remain finite when the initial iterate
// has a tangential residual T > 0 small enough that T^3 underflows to zero.
TEST_F(SolverTest, EllipticConeSmallTangentNoNaN) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option cone="elliptic"/>
    <worldbody>
      <geom type="plane" size="1 1 .1"/>
      <body pos="0 0 .099">
        <freejoint/>
        <geom size=".1" condim="6" friction="1 .01 .001" solref="-0 -1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // zero contact stiffness at rest so efc_aref == 0: a tiny x warmstart gives
  // N == 0 and T^2 normal but T^3 == 0, i.e. the middle zone of the cone at
  // alpha = 0 (CG reaches it only via PrimalEval, Newton also via the Hessian)
  const mjtNum tiny_ax = MjEps(1e-130, 1e-18);
  for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG}) {
    for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
      model->opt.solver = solver;
      model->opt.jacobian = jacobian;
      MjDataPtr data = MakeData(model);
      data->qacc_warmstart[0] = tiny_ax;

      mj_step(model.get(), data.get());
      EXPECT_EQ(data->warning[mjWARN_BADQACC].number, 0)
          << "solver " << solver << ", jacobian " << jacobian;
      for (int j = 0; j < model->nv; j++) {
        EXPECT_FALSE(mju_isBad(data->qacc[j]))
            << "dof " << j << ", solver " << solver << ", jacobian "
            << jacobian;
      }
    }
  }
}

TEST_F(SolverTest, UnconstrainedMetricIslandBeyondMaxStat) {
  std::string xml = R"(
  <mujoco>
    <option integrator="discrete" solver="CG"/>
    <default><geom size=".1" contype="0" conaffinity="0"/></default>
    <worldbody>)";
  for (int i = 0; i < mjNISLAND; i++) {
    xml += "<body><joint type='slide' frictionloss='1'/><geom/></body>";
  }
  xml += R"(
      <body><joint name="ja" type="slide"/><geom/></body>
      <body><joint name="jb" type="slide"/><geom/></body>
    </worldbody>
    <tendon>
      <fixed damping="1"><joint joint="ja" coef="1"/><joint joint="jb" coef="1"/></fixed>
    </tendon>
  </mujoco>)";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Island 0 sets solver_nnz[0] = 1 (nJ). Because solver_nnz immediately
  // follows solver_niter[mjNISLAND] in mjData, an out-of-range write to
  // solver_niter[mjNISLAND] for island 20 (nefc == 0) would land on and
  // clobber solver_nnz[0].
  mj_forward(model.get(), data.get());

  ASSERT_EQ(data->nisland, mjNISLAND + 1);
  ASSERT_EQ(data->island_nefc[mjNISLAND], 0);
  EXPECT_EQ(data->solver_nnz[0], 1);
}

// under integrator="discrete", CG does not false-certify at 0 iterations when
// a stiff coupled tendon suppresses P^-1*grad along a zero-strain mode
TEST_F(SolverTest, DiscreteCGCoupledTendonConverges) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.01" gravity="0 0 0"
      iterations="50"/>
    <worldbody>
      <body>
        <joint name="j1" type="slide"/>
        <geom size="0.1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body>
        <joint name="j2" type="slide"/>
        <geom size="0.1" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed stiffness="1e9">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="-1"/>
      </fixed>
    </tendon>
    <equality>
      <joint joint1="j1" solimp="0.01 0.01 0.01" solref="0 -1e-6"/>
      <joint joint1="j2" solimp="0.01 0.01 0.01" solref="0 -1e-6"/>
    </equality>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;

  const mjtNum tolerance = MjTol(1e-8, 1e-5);

  // reference solution via Newton with tolerance = 0
  model->opt.solver = mjSOL_NEWTON;
  model->opt.tolerance = 0;
  MjDataPtr data_ref = MakeData(model);
  data_ref->qfrc_applied[1] = 0.2;
  mj_forward(model.get(), data_ref.get());

  for (bool disable_island : {true, false}) {
    for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
      if (disable_island) {
        model->opt.disableflags |= mjDSBL_ISLAND;
      } else {
        model->opt.disableflags &= ~mjDSBL_ISLAND;
      }
      model->opt.solver = mjSOL_CG;
      model->opt.jacobian = jacobian;
      model->opt.tolerance = tolerance;

      MjDataPtr data = MakeData(model);
      data->qfrc_applied[1] = 0.2;
      mj_forward(model.get(), data.get());

      EXPECT_GT(data->solver_niter[0], 0);
      EXPECT_NEAR(data->qacc[0], data_ref->qacc[0], MjTol(1e-7, 1e-5));
      EXPECT_NEAR(data->qacc[1], data_ref->qacc[1], MjTol(1e-7, 1e-5));

#ifndef mjUSESINGLE
      // exact warmstart still certifies in 0 iterations
      mju_copy(data->qacc_warmstart, data_ref->qacc, model->nv);
      mj_forward(model.get(), data.get());
      EXPECT_EQ(data->solver_niter[0], 0);
#endif
    }
  }
}

// Sparse Newton on a 2D continuum flex with discrete metric uses sparse metric
// Cholesky for qacc_smooth, reorders DOFs to reduce fill, and matches dense
// Newton under both pyramidal and elliptic friction cones.
TEST_F(SolverTest, Discrete2DFlexNewtonSparseMatchesDense) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" timestep="0.005"
            gravity="2 1 -9.81" iterations="100"/>
    <worldbody>
      <geom type="sphere" pos="0 0 -0.05" size="0.08"
        friction="0.8 0.01 0.001"/>
      <flexcomp name="cloth" type="grid" dim="2" count="14 14 1"
                spacing="0.015 0.015 0.015" pos="0 0 0.025"
                radius="0.004" mass="0.5">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" damping="5"
                    thickness="0.005" elastic2d="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_GT(model->nefmCvert, 0);
  model->opt.tolerance = MjTol(1e-10, 1e-5);

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    for (bool disable_island : {false, true}) {
      model->opt.cone = cone;
      if (disable_island) {
        model->opt.disableflags |= mjDSBL_ISLAND;
      } else {
        model->opt.disableflags &= ~mjDSBL_ISLAND;
      }

      model->opt.jacobian = mjJAC_DENSE;
      MjDataPtr data_dense = MakeData(model);
      mj_step(model.get(), data_dense.get());
      mj_forward(model.get(), data_dense.get());

      model->opt.jacobian = mjJAC_SPARSE;
      MjDataPtr data_sparse = MakeData(model);
      mj_step(model.get(), data_sparse.get());
      mj_forward(model.get(), data_sparse.get());

      ASSERT_GT(data_sparse->nefc, 0);
      // Constrained discrete Newton skips qacc_smooth, so effChol is not
      // reserved eagerly (efm_L holds island lists or is empty when
      // monolithic).
      EXPECT_TRUE(data_sparse->nefmL == 0 || data_sparse->efm_L[0] < 0);
      EXPECT_EQ(data_sparse->warning[mjWARN_INERTIA].number, 0);
      EXPECT_EQ(data_sparse->warning[mjWARN_BADQACC].number, 0);
      EXPECT_EQ(data_sparse->warning[mjWARN_CNSTRFULL].number, 0);

      // natural row-major 2-ring bandwidth ~84 on nv=588 gives >40k L nonzeros
      // per factor plus nH; reordered solver_nnz is well below that bound
      int num_factors = (cone == mjCONE_ELLIPTIC) ? 2 : 1;
      EXPECT_GT(data_sparse->solver_nnz[0], data_sparse->nJ);
      EXPECT_LT(data_sparse->solver_nnz[0], num_factors * 37000 + 20000);

      for (int i = 0; i < model->nv; i++) {
        EXPECT_NEAR(data_sparse->qacc_smooth[i], data_dense->qacc_smooth[i],
                    MjTol(1e-9, 5e-3))
            << "cone=" << cone << " noisland=" << disable_island << " i=" << i;
        EXPECT_NEAR(data_sparse->qacc[i], data_dense->qacc[i],
                    MjTol(1e-7, 1e-2))
            << "cone=" << cone << " noisland=" << disable_island << " i=" << i;
      }
      for (int i = 0; i < data_sparse->nefc; i++) {
        EXPECT_NEAR(data_sparse->efc_force[i], data_dense->efc_force[i],
                    MjTol(1e-7, 1e-2))
            << "cone=" << cone << " noisland=" << disable_island << " i=" << i;
      }
    }
  }
}

// Sparse Newton on a 2D edge-equality flex reorders DOFs and matches dense
// Newton under both pyramidal and elliptic friction cones.
TEST_F(SolverTest, EdgeEquality2DFlexNewtonSparseMatchesDense) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast" solver="Newton" timestep="0.005"
            gravity="2 1 -9.81" iterations="100" tolerance="0"/>
    <worldbody>
      <geom type="sphere" pos="0 0 -0.05" size="0.08"
        friction="0.8 0.01 0.001"/>
      <flexcomp name="cloth" type="grid" dim="2" count="14 14 1"
                spacing="0.015 0.015 0.015" pos="0 0 0.025"
                radius="0.004" mass="0.5">
        <contact selfcollide="none" condim="3"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;

    model->opt.jacobian = mjJAC_DENSE;
    MjDataPtr data_dense = MakeData(model);
    mj_step(model.get(), data_dense.get());
    mj_forward(model.get(), data_dense.get());

    model->opt.jacobian = mjJAC_SPARSE;
    MjDataPtr data_sparse = MakeData(model);
    mj_step(model.get(), data_sparse.get());
    mj_forward(model.get(), data_sparse.get());

    EXPECT_EQ(data_sparse->warning[mjWARN_BADQACC].number, 0);
    EXPECT_EQ(data_sparse->warning[mjWARN_CNSTRFULL].number, 0);
    int num_factors = (cone == mjCONE_ELLIPTIC) ? 2 : 1;
    EXPECT_GT(data_sparse->solver_nnz[0], data_sparse->nJ);
    EXPECT_LT(data_sparse->solver_nnz[0], num_factors * 22000 + 16000);

    for (int i = 0; i < model->nv; i++) {
      EXPECT_NEAR(data_sparse->qacc[i], data_dense->qacc[i], MjTol(1e-7, 1e-2))
          << "cone=" << cone << " i=" << i;
    }
    for (int i = 0; i < data_sparse->nefc; i++) {
      EXPECT_NEAR(data_sparse->efc_force[i], data_dense->efc_force[i],
                  MjTol(1e-7, 1e-2))
          << "cone=" << cone << " i=" << i;
    }
  }
}

// Multi-threaded discrete 2D flex under Newton pre-factors the sparse metric
// in mj_effSolve (even when bn <= mjMINVAL) before parallel island dispatch,
// reorders each island (island >= 0 && ctx->perm != NULL) with offset dof_ind,
// and falls back safely in effCholSolveIsland if EFF_CHOL_PENDING is seen
// while d->threadlock is held.
TEST_F(SolverTest, Discrete2DFlexNewtonThreadPool) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" timestep="0.005"
            gravity="0 0 0" iterations="80" tolerance="1e-10"/>
    <worldbody>
      <body pos="0 1 0.5">
        <freejoint/>
        <geom size="0.02" contype="0" conaffinity="0"/>
      </body>
      <geom type="sphere" pos="-0.25 0 0.04" size="0.06"/>
      <geom type="sphere" pos="0.25 0 0.04" size="0.06"/>
      <flexcomp name="c1" type="grid" dim="2" count="8 8 1"
                spacing="0.02 0.02 0.02" pos="-0.25 0 0.02"
                radius="0.005" mass="0.2">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" damping="5"
                    thickness="0.005" elastic2d="both"/>
      </flexcomp>
      <flexcomp name="c2" type="grid" dim="2" count="8 8 1"
                spacing="0.02 0.02 0.02" pos="0.25 0 0.02"
                radius="0.005" mass="0.2">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" damping="5"
                    thickness="0.005" elastic2d="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.tolerance = MjTol(1e-10, 1e-5);

  MjDataPtr data_single = MakeData(model);
  MjDataPtr data_threaded = MakeData(model);
  mju_threadpool(data_threaded.get(), 4);

  // Zero-RHS step (bn == 0 <= mjMINVAL): the rigid-tail per-island skip leaves
  // effChol unreserved during mj_forward because the only unconstrained body
  // is a free rigid sphere. Explicit mj_fwdAcceleration still reserves and
  // pre-factors efm_L when d->threadpool is bound.
  mj_forward(model.get(), data_single.get());
  mj_forward(model.get(), data_threaded.get());
  ASSERT_EQ(data_threaded->nisland, 2);
  EXPECT_TRUE(data_threaded->nefmL == 0 || data_threaded->efm_L[0] < 0);
  // Both 8x8 islands (nv = 192 each, offset after 6 freejoint DOFs) adopt
  // nontrivial perm and have solver_nnz well below natural-order fill (~17.5k)
  for (int isl = 0; isl < 2; isl++) {
    EXPECT_GT(data_single->solver_nnz[isl], 0);
    EXPECT_LT(data_single->solver_nnz[isl], 13500);
  }
  for (int i = 0; i < model->nv; i++) {
    EXPECT_MJTNUM_EQ(data_threaded->qacc[i], data_single->qacc[i]);
  }
  mj_fwdAcceleration(model.get(), data_threaded.get());
  ASSERT_GT(data_threaded->nefmL, 0);
  EXPECT_EQ(data_threaded->efm_L[0], 1);

  // Nonzero gravity step: single-threaded, multi-threaded, no-island, and dense
  // Newton all match.
  model->opt.gravity[2] = -9.81;
  mj_step(model.get(), data_single.get());
  mj_step(model.get(), data_threaded.get());
  mj_forward(model.get(), data_single.get());
  mj_forward(model.get(), data_threaded.get());

  model->opt.disableflags |= mjDSBL_ISLAND;
  model->opt.jacobian = mjJAC_DENSE;
  MjDataPtr data_dense = MakeData(model);
  mj_step(model.get(), data_dense.get());
  mj_forward(model.get(), data_dense.get());
  model->opt.disableflags &= ~mjDSBL_ISLAND;
  model->opt.jacobian = mjJAC_SPARSE;

  for (int i = 0; i < model->nv; i++) {
    EXPECT_MJTNUM_EQ(data_threaded->qacc_smooth[i],
                     data_single->qacc_smooth[i]);
    EXPECT_MJTNUM_EQ(data_threaded->qacc[i], data_single->qacc[i]);
    EXPECT_NEAR(data_single->qacc[i], data_dense->qacc[i], MjTol(1e-7, 1e-2))
        << "dof " << i;
  }
  for (int i = 0; i < data_single->nefc; i++) {
    EXPECT_MJTNUM_EQ(data_threaded->efc_force[i], data_single->efc_force[i]);
    EXPECT_NEAR(data_single->efc_force[i], data_dense->efc_force[i],
                MjTol(1e-7, 1e-2))
        << "efc " << i;
  }

  // If EFF_CHOL_PENDING (2) is encountered while d->threadlock is active during
  // parallel island dispatch, effCholReady returns 0 without racing.
  data_threaded->efm_L[0] = 2;
  mj_fwdConstraint(model.get(), data_threaded.get());
  EXPECT_EQ(data_threaded->efm_L[0], 2);
  EXPECT_EQ(data_threaded->warning[mjWARN_BADQACC].number, 0);
}

// Sparse Newton on a discrete 2D flex together with a free body, in one system
// (islands disabled), matches dense Newton in two reordering regimes:
//  - cloth and box rest on the plane apart: no contact couples blocks that M,
//    S and the equality rows leave apart, so the model ordering seeds the flex
//    blocks and the free body's blocks are placed first (unseeded > 0);
//  - the cloth drapes on the box: contacts couple box and vertex blocks, so the
//    model ordering does not apply and minimum degree runs at step time.
TEST_F(SolverTest, Discrete2DFlexNewtonSparseReorderWithFreeBody) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" timestep="0.005"
            iterations="100">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <body pos="%s .05">
        <freejoint/>
        <geom type="box" size=".05 .05 .05" mass=".2"/>
      </body>
      <flexcomp name="cloth" type="grid" dim="2" count="14 14 1"
                spacing="0.015 0.015 0.015" pos="0 0 %s"
                radius="0.004" mass="0.5">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" damping="5"
                    thickness="0.005" elastic2d="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  // box beside the cloth on the plane, then right under it
  struct Case {
    const char* box;
    const char* cloth_z;
  };
  for (const Case& c : {Case{"1 1", "0.002"}, Case{"0 0", "0.102"}}) {
    SCOPED_TRACE(c.box);
    char buf[2048];
    snprintf(buf, sizeof(buf), xml, c.box, c.cloth_z);
    char error[1024];
    MjModelPtr model = LoadModelFromString(buf, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    ASSERT_GT(model->nefmCvert, 0);
    model->opt.tolerance = MjTol(1e-10, 1e-5);

    model->opt.jacobian = mjJAC_DENSE;
    MjDataPtr data_dense = MakeData(model);
    mj_step(model.get(), data_dense.get());
    mj_forward(model.get(), data_dense.get());

    model->opt.jacobian = mjJAC_SPARSE;
    MjDataPtr data_sparse = MakeData(model);
    mj_step(model.get(), data_sparse.get());
    mj_forward(model.get(), data_sparse.get());

    ASSERT_GT(data_sparse->nefc, 0);
    EXPECT_EQ(data_sparse->warning[mjWARN_BADQACC].number, 0);
    EXPECT_EQ(data_sparse->warning[mjWARN_CNSTRFULL].number, 0);
    for (int i = 0; i < model->nv; i++) {
      EXPECT_NEAR(data_sparse->qacc[i], data_dense->qacc[i], MjTol(1e-7, 1e-2))
          << "dof " << i;
    }
    for (int i = 0; i < data_sparse->nefc; i++) {
      EXPECT_NEAR(data_sparse->efc_force[i], data_dense->efc_force[i],
                  MjTol(1e-7, 1e-2))
          << "efc " << i;
    }
  }
}

// When a 2D flex sheet impacts and slides across a tilted floor under diagonal
// gravity, hundreds of contact rows flip between SATISFIED, QUADRATIC, and CONE
// within a single Newton solve, exercising incremental H updates/downdates,
// batch L refactorization (10*U_quad > 3*Lflops), and incremental cone folding
// across condim=3 and condim=6 contacts. Sparse and dense Newton must agree.
TEST_F(SolverTest, FlexNewtonIncrementalRefactorAndConeFold) {
  static constexpr char xml[] = R"(
  <mujoco>
    <size memory="64M"/>
    <option integrator="discrete" solver="Newton" cone="elliptic"
            timestep="0.004" gravity="4 -3 -9.81" iterations="100">
      <flag warmstart="disable"/>
    </option>
    <worldbody>
      <geom type="plane" pos="0 0 0.01" size="2 2 0.01" condim="3"
            solref="0.08 1" friction="0.6 0.01 0.001"/>
      <geom type="box" pos="0 0 0.005" size="0.15 0.15 0.005"
            condim="6" solref="0.004 1" friction="0.6 0.01 0.001"/>
      <flexcomp name="cloth" type="grid" dim="2" count="10 10 1"
                spacing="0.02 0.02 0.02" pos="0 0 0.014"
                radius="0.005" mass="0.4">
        <contact selfcollide="none" condim="6"/>
        <elasticity young="2e4" poisson="0.3" damping="2"
                    thickness="0.004" elastic2d="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.tolerance = MjTol(1e-10, 1e-5);
  int nv = model->nv;

  model->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr data_sparse = MakeData(model);
  MjDataPtr data_dense = MakeData(model);

  int state_size = mj_stateSize(model.get(), mjSTATE_PHYSICS);
  std::vector<mjtNum> state(state_size);

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;
    mj_resetData(model.get(), data_sparse.get());
    mj_resetData(model.get(), data_dense.get());

    bool saw_incremental_update = false;
    bool saw_batch_change = false;
    bool saw_full_recompute = false;

    for (int step = 0; step < 8; step++) {
      // Impart spatially varying velocities so vertices across the 10x10 sheet
      // span SATISFIED, QUADRATIC, and CONE states simultaneously; on step 4,
      // pull most vertices upward so >32 quadratic rows release in one solve
      // and exercise the PRIMAL_MAX_DOWNDATE full-H rebuild path.
      if (step == 0) {
        for (int v = 0; v < nv / 3; v++) {
          data_sparse->qvel[3 * v + 0] = 0.3 * (v % 10 - 4.5);
          data_sparse->qvel[3 * v + 1] = -0.2 * (v / 10 - 4.5);
          data_sparse->qvel[3 * v + 2] = -0.4 + 0.015 * v;
        }
      } else if (step == 4) {
        mj_resetData(model.get(), data_sparse.get());
        for (int v = 0; v < nv / 3; v++) {
          data_sparse->qvel[3 * v + 2] = -0.5;
        }
      }
      mj_getState(model.get(), data_sparse.get(), state.data(),
                  mjSTATE_PHYSICS);

      model->opt.jacobian = mjJAC_SPARSE;
      mj_forward(model.get(), data_sparse.get());

      model->opt.jacobian = mjJAC_DENSE;
      mj_setState(model.get(), data_dense.get(), state.data(), mjSTATE_PHYSICS);
      mj_forward(model.get(), data_dense.get());

      EXPECT_EQ(data_sparse->warning[mjWARN_BADQACC].number, 0)
          << "cone " << cone << " step " << step;
      EXPECT_EQ(data_sparse->warning[mjWARN_CNSTRFULL].number, 0)
          << "cone " << cone << " step " << step;

      int niter = data_sparse->solver_niter[0];
      for (int it = 0; it < niter; it++) {
        const mjSolverStat& st = data_sparse->solver[it];
        if (st.nchange > 0 && st.nupdate > 0 &&
            st.nupdate < data_sparse->nefc) {
          saw_incremental_update = true;
        }
        if (st.nchange >= 20) {
          saw_batch_change = true;
        }
        if (st.nchange > 0 && st.nupdate >= data_sparse->nefc) {
          saw_full_recompute = true;
        }
      }

      for (int i = 0; i < nv; i++) {
        mjtNum scale =
            max(static_cast<mjtNum>(1), std::abs(data_dense->qacc[i]));
        EXPECT_NEAR(data_sparse->qacc[i] / scale, data_dense->qacc[i] / scale,
                    MjTol(1e-7, 1e-2))
            << "cone " << cone << " step " << step << " dof " << i;
      }

      model->opt.jacobian = mjJAC_SPARSE;
      mj_step(model.get(), data_sparse.get());
    }

    EXPECT_TRUE(saw_incremental_update) << "cone " << cone;
    EXPECT_TRUE(saw_batch_change) << "cone " << cone;
    EXPECT_TRUE(saw_full_recompute) << "cone " << cone;
  }
}

// Closed-form rank-(dim-1) elliptic cone factor avoids unpivoted Cholesky
// cancellation on near-axis-aligned tangent slip across condim=3, 4, and 6,
// performs (dim-1) rank-1 updates per cone contact, and matches converged CG.
TEST_F(SolverTest, EllipticConeClosedFormFactorAccuracy) {
  static constexpr char xml_tmpl[] = R"(
  <mujoco>
    <option cone="elliptic" iterations="200"/>
    <worldbody>
      <geom type="plane" size="2 2 0.01" condim="%d"
        friction="0.8 0.01 0.001"/>
      <body pos="0 0 0.099">
        <freejoint/>
        <geom size="0.1" mass="1.0" condim="%d"
          friction="0.8 0.01 0.001"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  const mjtNum slips[][3] = {
      {2.0, 1e-5, 0.0},
      {-2.0, 1e-5, 0.0},
      {1.5, -0.9, 0.8},
  };

  for (int condim : {3, 4, 6}) {
    char xml[1024], error[1024];
    snprintf(xml, sizeof(xml), xml_tmpl, condim, condim);
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    model->opt.tolerance = 0;

    for (const mjtNum* slip : slips) {
      model->opt.solver = mjSOL_CG;
      model->opt.jacobian = mjJAC_DENSE;
      model->opt.iterations = 200;
      MjDataPtr data_cg = MakeData(model);
      data_cg->qvel[0] = slip[0];
      data_cg->qvel[1] = slip[1];
      data_cg->qvel[5] = slip[2];
      mj_forward(model.get(), data_cg.get());
      ASSERT_EQ(data_cg->nefc, condim);
      ASSERT_EQ(data_cg->efc_state[0], mjCNSTRSTATE_CONE);

      for (mjtJacobian jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
        model->opt.solver = mjSOL_NEWTON;
        model->opt.jacobian = jac;
        model->opt.iterations = 20;
        MjDataPtr data_nt = MakeData(model);
        data_nt->qvel[0] = slip[0];
        data_nt->qvel[1] = slip[1];
        data_nt->qvel[5] = slip[2];
        mj_forward(model.get(), data_nt.get());

        EXPECT_EQ(data_nt->warning[mjWARN_BADQACC].number, 0)
            << "condim " << condim << " jac " << jac;
        for (int it = 0; it < data_nt->solver_niter[0]; it++) {
          if (data_nt->solver[it].nchange == 0 &&
              data_nt->solver[it].nupdate > 0) {
            EXPECT_EQ(data_nt->solver[it].nupdate, condim - 1)
                << "condim " << condim << " jac " << jac << " iter " << it;
          }
        }
        for (int i = 0; i < model->nv; i++) {
          mjtNum scale = max(mjtNum{1}, mju_abs(data_cg->qacc[i]));
          EXPECT_NEAR(data_nt->qacc[i] / scale, data_cg->qacc[i] / scale,
                      MjTol(2e-13, 2e-4))
              << "condim " << condim << " jac " << jac << " dof " << i;
        }
        for (int i = 0; i < condim; i++) {
          mjtNum scale = max(mjtNum{1}, mju_abs(data_cg->efc_force[i]));
          EXPECT_NEAR(data_nt->efc_force[i] / scale,
                      data_cg->efc_force[i] / scale, MjTol(2e-13, 2e-4))
              << "condim " << condim << " jac " << jac << " efc " << i;
        }
      }
    }
  }
}

// Dense elliptic cone folding (contiguous single-body and scattered two-body
// contacts across condim=3, 4, 6) must match sparse Newton.
TEST_F(SolverTest, DenseEllipticConeFold) {
  static constexpr char xml_tmpl[] = R"(
  <mujoco>
    <option cone="elliptic" iterations="50">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 0.01" condim="%d"
        friction="0.6 0.01 0.001"/>
      <body pos="-0.098 0 0.099">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1.0" condim="%d"
          friction="0.6 0.01 0.001"/>
      </body>
      <body pos="0.098 0 0.099">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1.0" condim="%d"
          friction="0.6 0.01 0.001"/>
      </body>
      <body pos="0 0 0.296">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1.0" condim="%d"
          friction="0.6 0.01 0.001"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  for (int condim : {3, 4, 6}) {
    char xml[1024], error[1024];
    snprintf(xml, sizeof(xml), xml_tmpl, condim, condim, condim, condim);
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    model->opt.tolerance = MjTol(1e-11, 1e-5);

    auto init_vel = [](mjData* d) {
      d->qvel[0] = 2.0;
      d->qvel[1] = -0.8;
      d->qvel[5] = 0.7;
      d->qvel[6] = -1.5;
      d->qvel[7] = 1.2;
      d->qvel[11] = -0.6;
      d->qvel[12] = 0.5;
      d->qvel[13] = 1.8;
      d->qvel[17] = 0.9;
    };

    model->opt.jacobian = mjJAC_SPARSE;
    MjDataPtr data_sp = MakeData(model);
    init_vel(data_sp.get());
    mj_forward(model.get(), data_sp.get());
    ASSERT_GT(data_sp->ncon, 4);

    int ncone = 0;
    for (int i = 0; i < data_sp->nefc; i++) {
      ncone += (data_sp->efc_state[i] == mjCNSTRSTATE_CONE);
    }
    ASSERT_GT(ncone, 2) << "condim " << condim;

    model->opt.jacobian = mjJAC_DENSE;
    MjDataPtr data_dn = MakeData(model);
    init_vel(data_dn.get());
    mj_forward(model.get(), data_dn.get());
    EXPECT_EQ(data_dn->warning[mjWARN_BADQACC].number, 0)
        << "condim " << condim;

    for (int i = 0; i < model->nv; i++) {
      mjtNum scale = max(mjtNum{1}, mju_abs(data_sp->qacc[i]));
      EXPECT_NEAR(data_dn->qacc[i] / scale, data_sp->qacc[i] / scale,
                  MjTol(1e-10, 1e-4))
          << "condim " << condim << " dof " << i;
    }
  }
}

// float32 cannot resolve the cost at the default tolerance
#ifndef mjUSESINGLE

// stiff discrete CG models at rest in contact with a plane
static const char* const kDiscreteRod = R"(
<mujoco>
  <option integrator="discrete" solver="CG" timestep="0.002"/>
  <worldbody>
    <geom type="plane" size="1 1 .1"/>
    <flexcomp name="rod" type="grid" dim="1" count="8 1 1"
              spacing="0.05 0.05 0.05" pos="0 0 0.011" radius="0.01" mass="0.1">
      <contact selfcollide="none"/>
      <elasticity young="1e7" damping="0.01"/>
    </flexcomp>
  </worldbody>
</mujoco>
)";

static const char* const kDiscreteCloth = R"(
<mujoco>
  <option integrator="discrete" solver="CG" timestep="0.002"/>
  <worldbody>
    <geom type="plane" size="1 1 .1"/>
    <flexcomp name="cloth" type="grid" dim="2" count="6 6 1"
              spacing="0.05 0.05 0.05" pos="0 0 0.006" radius="0.005"
              mass="0.2">
      <contact selfcollide="none"/>
      <elasticity young="1e6" poisson="0.3" damping="0.01" thickness="0.005"
                  elastic2d="both"/>
    </flexcomp>
  </worldbody>
</mujoco>
)";

static const char* const kDiscreteTrilinear = R"(
<mujoco>
  <option integrator="discrete" solver="CG" timestep="0.002"/>
  <worldbody>
    <geom type="plane" size="1 1 .1"/>
    <flexcomp name="soft" type="grid" dim="3" count="3 3 3"
              spacing="0.05 0.05 0.05" pos="0 0 0.061" radius="0.01" mass="0.5"
              dof="trilinear">
      <contact selfcollide="none"/>
      <elasticity young="1e6" poisson="0.3" damping="0.01"/>
    </flexcomp>
  </worldbody>
</mujoco>
)";

// a tendon spring pulls a box onto the plane, a position actuator presses a
// sphere onto it (ctrl < 0)
static const char* const kDiscreteTendonActuator = R"(
<mujoco>
  <option integrator="discrete" solver="CG" timestep="0.002"/>
  <default>
    <geom solref="0.004 1"/>
  </default>
  <worldbody>
    <geom type="plane" size="1 1 .1"/>
    <site name="anchor" pos="0 0 -0.25"/>
    <body pos="0 0 0.05">
      <freejoint/>
      <geom type="box" size="0.05 0.05 0.05" mass="0.05"/>
      <site name="box"/>
    </body>
    <body pos="0.3 0 0.05">
      <joint name="press" type="slide" axis="0 0 1"/>
      <geom type="sphere" size="0.05" mass="0.02"/>
    </body>
  </worldbody>
  <tendon>
    <spatial stiffness="1e5" damping="1" springlength="0.2999">
      <site site="anchor"/>
      <site site="box"/>
    </spatial>
  </tendon>
  <actuator>
    <position joint="press" kp="1e5" kv="10"/>
  </actuator>
</mujoco>
)";

static const mjtNum kPressCtrl = -1e-4;

// iterations of the last constraint solve, over all islands
static int SolverIterations(const mjData* d) {
  int niter = 0;
  for (int i = 0; i < mjNISLAND; i++) {
    niter += d->solver_niter[i];
  }
  return niter;
}

// trace of the inertia, the inverse of the solver's cost scale
static mjtNum InertiaTrace(const mjModel* m, const mjData* d) {
  mjtNum trace = 0;
  for (int i = 0; i < m->nv; i++) {
    trace += d->M[m->M_rowadr[i] + m->M_rownnz[i] - 1];
  }
  return trace;
}

// cost(qacc1) - cost(qacc2) of the primal problem at the state of d, with
//   cost(a) = 0.5*a'*Mtilde*a - a'*qfrc_eff + s(J*a - aref)
// overwrites the constraint state of d
static mjtNum PrimalCostDiff(const mjModel* m, mjData* d, const mjtNum* qacc1,
                             const mjtNum* qacc2) {
  int nv = m->nv, nefc = d->nefc;
  std::vector<mjtNum> dif(nv), mid(nv), res(nv), jar(nefc);

  // Gauss: (a1 - a2)' * (Mtilde*(a1 + a2)/2 - qfrc_eff), free of cancellation
  for (int i = 0; i < nv; i++) {
    dif[i] = qacc1[i] - qacc2[i];
    mid[i] = 0.5 * (qacc1[i] + qacc2[i]);
  }
  mj_mulM(m, d, res.data(), mid.data());
  mju_subFrom(res.data(), d->qfrc_smooth, nv);
  if (d->efm_active) {
    mj_effMulAdd(m, d, res.data(), mid.data(), /*flg_contact=*/1);
    mju_subFrom(res.data(), d->efm_c, nv);
    if (d->efm_ca) {
      mju_subFrom(res.data(), d->efm_ca, nv);
    }
  }
  mjtNum diff = mju_dot(dif.data(), res.data(), nv);

  // constraint: s(J*a1 - aref) - s(J*a2 - aref)
  mjtNum cost[2];
  const mjtNum* qacc[2] = {qacc1, qacc2};
  for (int k = 0; k < 2; k++) {
    mj_mulJacVec(m, d, jar.data(), qacc[k]);
    mju_subFrom(jar.data(), d->efc_aref, nefc);
    mj_constraintUpdate(m, d, jar.data(), &cost[k]);
  }
  return diff + cost[0] - cost[1];
}

// minimizer of the primal cost at the state of d: the constraint stage from the
// same qacc_smooth, metric and warmstart, with early termination disabled.
// (mj_forward would also converge qacc_smooth to opt.tolerance = 0)
static std::vector<mjtNum> ConvergedQacc(mjModel* m, const mjData* d,
                                         mjData* scratch) {
  mjtNum tolerance = m->opt.tolerance;
  int iterations = m->opt.iterations;
  m->opt.tolerance = 0;
  m->opt.iterations = 2000;
  mj_copyData(scratch, m, d);
  mj_fwdConstraint(m, scratch);
  m->opt.tolerance = tolerance;
  m->opt.iterations = iterations;
  return std::vector<mjtNum>(scratch->qacc, scratch->qacc + m->nv);
}

// under integrator="discrete", zero-iteration exits of CG are within tolerance
// of the converged cost: cost(qacc) - cost* <= tolerance/scale
TEST_F(SolverTest, DiscreteZeroIterationsWithinTolerance) {
  struct Case {
    const char* name;
    const char* xml;
    bool fires;  // returns in zero iterations at rest
  };
  const Case cases[] = {{"rod", kDiscreteRod, true},
                        {"cloth", kDiscreteCloth, true},
                        {"trilinear", kDiscreteTrilinear, true},
                        {"tendon_actuator", kDiscreteTendonActuator, false}};
  const int kSettle = 250, kCheckSteps = 10;

  for (const Case& tc : cases) {
    for (bool island : {false, true}) {
      SCOPED_TRACE(std::string(tc.name) + (island ? "/island" : "/monolithic"));
      char error[1024];
      MjModelPtr model = LoadModelFromString(tc.xml, error, sizeof(error));
      ASSERT_THAT(model, NotNull()) << error;
      if (!island) {
        model->opt.disableflags |= mjDSBL_ISLAND;
      }

      mjtNum tolerance = model->opt.tolerance;
      MjDataPtr data = MakeData(model);
      MjDataPtr scratch = MakeData(model);
      mju_fill(data->ctrl, kPressCtrl, model->nu);

      for (int step = 0; step < kSettle; step++) {
        mj_step(model.get(), data.get());
      }

      int nzero = 0;
      for (int step = 0; step < kCheckSteps; step++) {
        mj_forward(model.get(), data.get());
        if (data->nefc && SolverIterations(data.get()) == 0) {
          nzero++;
          std::vector<mjtNum> qacc =
              ConvergedQacc(model.get(), data.get(), scratch.get());
          mj_copyData(scratch.get(), model.get(), data.get());
          mjtNum diff = PrimalCostDiff(model.get(), scratch.get(), data->qacc,
                                       qacc.data());
          mjtNum bound = tolerance * InertiaTrace(model.get(), data.get());
          EXPECT_LE(diff, bound * (1 + 1e-6)) << "step " << (kSettle + step);
        }
        mj_step(model.get(), data.get());
      }

      // the certificate fires at rest
      if (tc.fires) {
        EXPECT_GT(nzero, 0);
      }
    }
  }
}

#endif  // !mjUSESINGLE

// PGS with warmstart disabled (uninitialized efc_state on entry) must be
// MSAN-clean and write valid states across cones, jacobians, islands >
// mjNISLAND, iterations > mjNSOLVER, and NoSlip.
TEST_F(SolverTest, PGSWarmstartDisabled) {
  std::string xml = R"(
  <mujoco>
    <option solver="PGS" iterations="210" tolerance="0" noslip_iterations="2">
      <flag warmstart="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="20 20 0.1" condim="1"
        friction="0.1 0.001 0.0001"/>
      <body pos="0 0 0.095">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" condim="3"
          friction="1 0.005 0.0001"/>
      </body>
      <body pos="0.5 0 0.095">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" condim="4"
          friction="0.7 0.02 0.002"/>
      </body>
      <body pos="1.0 0 0.095">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" condim="6"
          friction="0.6 0.03 0.003"/>
      </body>
      <body pos="1.5 0 0.5">
        <joint name="j_eq" type="slide" axis="1 0 0" frictionloss="0.5"
          limited="true" range="-0.1 0.1"/>
        <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
      </body>)";

  // add extra islands beyond mjNISLAND to cover unrecorded-stats post-loop path
  // and both unit and non-unit friction on dim == 3 contacts
  for (int i = 0; i < mjNISLAND; ++i) {
    xml += "\n      <body pos=\"" + std::to_string(2.5 + 0.5 * i) +
           " 0 0.095\">\n"
           "        <freejoint/>\n"
           "        <geom type=\"sphere\" size=\"0.1\" condim=\"3\" "
           "friction=\"" +
           std::string(i % 2 == 0 ? "0.7 0.005 0.0001" : "1 0.005 0.0001") +
           "\"/>\n"
           "      </body>";
  }

  xml += R"(
    </worldbody>
    <equality>
      <joint joint1="j_eq" polycoef="0.05 0 0 0 0"/>
    </equality>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    for (mjtJacobian jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
      model->opt.cone = cone;
      model->opt.jacobian = jac;
      MjDataPtr data = MakeData(model);
      data->qvel[0] = 1.5;
      data->qvel[6] = -1.2;
      data->qvel[12] = 0.8;
      mj_step(model.get(), data.get());

      ASSERT_GT(data->nisland, mjNISLAND);
      ASSERT_GT(data->nefc, 0);
      int n_dim3 = 0, n_dim4 = 0, n_dim6 = 0;
      for (int c = 0; c < data->ncon; ++c) {
        int dim = data->contact[c].dim;
        n_dim3 += (dim == 3);
        n_dim4 += (dim == 4);
        n_dim6 += (dim == 6);
      }
      EXPECT_GT(n_dim3, 0) << "cone=" << cone << " jac=" << jac;
      EXPECT_GT(n_dim4, 0) << "cone=" << cone << " jac=" << jac;
      EXPECT_GT(n_dim6, 0) << "cone=" << cone << " jac=" << jac;
      for (int i = 0; i < data->nefc; ++i) {
        EXPECT_GE(data->efc_state[i], mjCNSTRSTATE_SATISFIED)
            << "cone=" << cone << " jac=" << jac << " i=" << i;
        EXPECT_LE(data->efc_state[i], mjCNSTRSTATE_CONE)
            << "cone=" << cone << " jac=" << jac << " i=" << i;
      }
      for (int isl = 0; isl < mjNISLAND; ++isl) {
        int niter = mjMIN(data->solver_niter[isl], mjNSOLVER);
        for (int it = 0; it < niter; ++it) {
          const mjSolverStat& st = data->solver[isl * mjNSOLVER + it];
          EXPECT_GE(st.nactive, 0);
          EXPECT_GE(st.nchange, 0);
        }
      }
    }
  }
}

// Verify 4-wide batched PrimalEvalFriction across all 3 Huber zones, zone
// crossings, and scalar remainder (nf = 11) under Newton and CG.
TEST_F(SolverTest, PrimalFrictionLossBatchAndZones) {
  std::string xml = R"(
  <mujoco>
    <option timestep="0.01" iterations="100" tolerance="1e-12"/>
    <worldbody>)";
  for (int i = 0; i < 11; ++i) {
    xml +=
        "\n      <body pos=\"" + std::to_string(0.5 * i) +
        " 0 1\">\n"
        "        <joint type=\"slide\" axis=\"1 0 0\" frictionloss=\"" +
        std::to_string(0.5 + 0.2 * (i % 4)) +
        "\"/>\n"
        "        <geom type=\"sphere\" size=\"0.05\" mass=\"1\" contype=\"0\""
        " conaffinity=\"0\"/>\n"
        "      </body>";
  }
  xml += R"(
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  model->opt.enableflags |= mjENBL_FWDINV;
  model->opt.tolerance = MjTol(1e-12, 1e-6);

  // drives quadratic (near zero), linear negative, linear positive, and
  // crossings during linesearch
  const double qfrc[11] = {-5.0, 0.05, 6.0, -0.02, -4.0, 5.5,
                           0.01, -6.5, 4.5, -0.03, 7.0};
  const double qvel[11] = {0.2, -0.01, -0.3, 0.01, 0.4, -0.2,
                           0.0, 0.3,   -0.4, 0.02, -0.5};

  for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG}) {
    for (mjtJacobian jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
      model->opt.solver = solver;
      model->opt.jacobian = jac;
      MjDataPtr data = MakeData(model);
      mju_d2n(data->qfrc_applied, qfrc, 11);
      mju_d2n(data->qvel, qvel, 11);
      mj_forward(model.get(), data.get());
      mj_compareFwdInv(model.get(), data.get());

      ASSERT_EQ(data->nf, 11);
      EXPECT_EQ(data->warning[mjWARN_BADQACC].number, 0);
      int n_quad = 0, n_neg = 0, n_pos = 0;
      for (int i = 0; i < data->nf; ++i) {
        n_quad += (data->efc_state[i] == mjCNSTRSTATE_QUADRATIC);
        n_neg += (data->efc_state[i] == mjCNSTRSTATE_LINEARNEG);
        n_pos += (data->efc_state[i] == mjCNSTRSTATE_LINEARPOS);
      }
      EXPECT_GT(n_quad, 0);
      EXPECT_GT(n_neg, 0);
      EXPECT_GT(n_pos, 0);

      // verify against mj_inverse (solver_fwdinv[0])
      mjtNum fwdinv = data->solver_fwdinv[0];
      EXPECT_LT(fwdinv, MjTol(1e-12, 2e-6))
          << "solver=" << solver << " jac=" << jac;
    }
  }
}

// Verify multi-span dim=3 and 4-wide dim=4/6 elliptic PrimalPrepare/PrimalEval
// across all 3 cone zones and scalar remainders under Newton and CG.
TEST_F(SolverTest, PrimalEllipticMultiSpanAndCondim46) {
  std::string xml = R"(
  <mujoco>
    <option cone="elliptic" timestep="0.01" iterations="100" tolerance="1e-12"/>
    <worldbody>
      <geom type="plane" size="20 20 0.1" condim="1" friction="0.6 0.02 0.002"/>)";
  // interleaved condim runs: 5x dim=3, 5x dim=4, 5x dim=6, 5x dim=3
  const int condims[] = {3, 3, 3, 3, 3, 4, 4, 4, 4, 4,
                         6, 6, 6, 6, 6, 3, 3, 3, 3, 3};
  for (int i = 0; i < 20; ++i) {
    xml += "\n      <body pos=\"" + std::to_string(0.5 * i) +
           " 0 0.095\">\n"
           "        <freejoint/>\n"
           "        <geom type=\"sphere\" size=\"0.1\" mass=\"1\" condim=\"" +
           std::to_string(condims[i]) +
           "\" friction=\"0.6 0.02 0.002\"/>\n"
           "      </body>";
  }
  xml += R"(
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  model->opt.enableflags |= mjENBL_FWDINV;
  model->opt.tolerance = MjTol(1e-11, 1e-5);
  // keep all 20 contacts in one solver pass so 4-wide batching triggers
  model->opt.disableflags |= mjDSBL_ISLAND;

  auto setup_state = [](const MjModelPtr& m, MjDataPtr& d) {
    for (int i = 0; i < 20; ++i) {
      // mix sliding, sticking, spinning, and separating contacts
      d->qvel[6 * i + 0] = (i % 3 == 0) ? 2.5 : (i % 3 == 1 ? 0.02 : -1.8);
      d->qvel[6 * i + 1] = (i % 2 == 0) ? -1.0 : 0.05;
      d->qvel[6 * i + 2] = (i % 5 == 4) ? 1.5 : -0.2;
      d->qvel[6 * i + 3] = 0.8 * ((i % 3) - 1);
      d->qvel[6 * i + 4] = -0.6 * ((i % 2) ? 1 : -1);
      d->qvel[6 * i + 5] = 1.2 * ((i % 2) ? -1 : 1);
    }
    mj_forward(m.get(), d.get());
    mj_compareFwdInv(m.get(), d.get());
  };

  for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG}) {
    model->opt.solver = solver;
    model->opt.jacobian = mjJAC_DENSE;
    MjDataPtr d_dense = MakeData(model);
    setup_state(model, d_dense);

    model->opt.jacobian = mjJAC_SPARSE;
    MjDataPtr d_sparse = MakeData(model);
    setup_state(model, d_sparse);

    ASSERT_EQ(d_dense->ncon, 20);
    ASSERT_EQ(d_dense->nefc, d_sparse->nefc);
    EXPECT_EQ(d_dense->warning[mjWARN_BADQACC].number, 0);
    EXPECT_EQ(d_sparse->warning[mjWARN_BADQACC].number, 0);

    // confirm cone-state contacts occurred across all three batched dims
    int cone_by_dim[7] = {0};
    for (int c = 0; c < d_dense->ncon; ++c) {
      int adr = d_dense->contact[c].efc_address;
      if (adr >= 0 && d_dense->efc_state[adr] == mjCNSTRSTATE_CONE) {
        cone_by_dim[d_dense->contact[c].dim]++;
      }
    }
    EXPECT_GT(cone_by_dim[3], 0);
    EXPECT_GT(cone_by_dim[4], 0);
    EXPECT_GT(cone_by_dim[6], 0);
    EXPECT_LT(d_dense->solver_fwdinv[0], MjTol(5e-11, 4e-2))
        << "solver=" << solver;
    EXPECT_LT(d_sparse->solver_fwdinv[0], MjTol(5e-11, 4e-2))
        << "solver=" << solver;

    for (int i = 0; i < model->nv; ++i) {
      mjtNum scale = std::max(mjtNum{1}, mju_abs(d_dense->qacc[i]));
      EXPECT_NEAR(d_dense->qacc[i] / scale, d_sparse->qacc[i] / scale,
                  MjTol(5e-14, 2e-5))
          << "solver=" << solver << " dof=" << i;
    }
  }
}

// Verify dense elliptic Newton does not latch cone folding on a single small
// late-column cone contact (10*U << Lflops) after refactor_L fires on earlier
// DOFs. On iteration 0, boxes 0..2 transition SATISFIED -> QUADRATIC with
// 10*U_quad > Lflops while sphere 3 slides on DOFs 18..23 (10*U = 1050 vs
// Lflops = 4900). Continuing to iteration 1 must stay on rank-1 cone updates
// and match restarting from iteration 0's qacc (where FactorizeHessian passes
// cost_L = 0), rather than latching folded Cholesky on H + V'*V.
TEST_F(SolverTest, DenseEllipticConeFoldDoesNotLatch) {
  constexpr char xml[] = R"(
  <mujoco>
    <option cone="elliptic" solver="Newton" jacobian="dense"
            timestep="0.01" tolerance="0">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="20 20 0.1" condim="1"/>
      <body pos="-2 0 0.049">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" condim="1"/>
      </body>
      <body pos="0 0 0.049">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" condim="1"/>
      </body>
      <body pos="2 0 0.049">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" condim="1"/>
      </body>
      <body pos="4 0 0.095">
        <freejoint/>
        <geom type="sphere" size="0.1" condim="6" priority="1"
              solimp="0.9999 0.9999 0.001" friction="0.5 0.05 0.01"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  ASSERT_EQ(model->nv, 24);

  auto init_state = [](MjDataPtr& d) {
    // small upward box qvel makes aref slightly negative so qacc=0 is
    // SATISFIED (accepted over qacc_smooth=-9.81) and flips QUADRATIC on iter 0
    for (int b = 0; b < 3; ++b) {
      d->qvel[6 * b + 2] = 0.03;
    }
    d->qvel[18] = 2.5;
    d->qvel[19] = -1.3;
    d->qvel[20] = -0.2;
    d->qvel[21] = 1.7;
    d->qvel[22] = -0.9;
    d->qvel[23] = 2.1;
  };

  // two continuous Newton iterations: iter 0 triggers refactor_L on boxes 0..2
  model->opt.iterations = 2;
  MjDataPtr d_cont = MakeData(model);
  init_state(d_cont);
  mj_forward(model.get(), d_cont.get());
  ASSERT_EQ(d_cont->solver_niter[0], 2);
  ASSERT_EQ(d_cont->solver[0].nchange, 12);
  ASSERT_EQ(d_cont->solver[0].nupdate, 17);

  // 1 + 1 restart: pass 2 starts at iter 0's qacc where FactorizeHessian
  // passes cost_L = 0 and therefore uses rank-1 HessianConeUpdate
  model->opt.iterations = 1;
  MjDataPtr d_step1 = MakeData(model);
  init_state(d_step1);
  mj_forward(model.get(), d_step1.get());
  int sphere_adr = d_step1->contact[d_step1->ncon - 1].efc_address;
  ASSERT_EQ(d_step1->efc_state[sphere_adr], mjCNSTRSTATE_CONE);

  MjDataPtr d_step2 = MakeData(model);
  init_state(d_step2);
  mju_copy(d_step2->qacc_warmstart, d_step1->qacc, model->nv);
  mj_forward(model.get(), d_step2.get());
  ASSERT_EQ(d_cont->efc_state[sphere_adr], mjCNSTRSTATE_CONE);

  // sphere 3 (DOFs 18..23) is decoupled from boxes 0..2; stiff solimp separates
  // folded cholFactor(H + V'*V) (~7.7e-13 / ~1.0e-4) from rank-1
  // cholUpdate(L, V) (~7.1e-14 / ~7.3e-7)
  for (int i = 18; i < 24; ++i) {
    mjtNum scale = std::max(mjtNum{1}, mju_abs(d_step2->qacc[i]));
    EXPECT_NEAR(d_cont->qacc[i] / scale, d_step2->qacc[i] / scale,
                MjTol(2e-13, 2e-5))
        << "dof=" << i;
  }
}

// Cone-zone boundaries make the line-search objective piecewise smooth. If a
// Newton line search spends its fixed budget on out-of-bracket Newton steps,
// it can return a non-stationary acceleration which warmstart then accepts.
TEST_F(SolverTest, NewtonLineSearchCrossesEllipticConeBoundaries) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.0025" cone="elliptic" impratio="10"
            integrator="implicitfast"/>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body pos="0 0 .3">
        <freejoint/>
        <geom type="box" size=".2 .1 .05" mass="5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  constexpr mjtNum qpos[] = {
      static_cast<mjtNum>(-0.38228398123211904),
      static_cast<mjtNum>(-1.5617372196006747),
      static_cast<mjtNum>(0.14420735808017446),
      static_cast<mjtNum>(-0.3039178177313174),
      static_cast<mjtNum>(0.6782960782869877),
      static_cast<mjtNum>(-0.6545711847046525),
      static_cast<mjtNum>(-0.1381483058176044),
  };
  constexpr mjtNum qvel[] = {
      static_cast<mjtNum>(-2.5320433011146646),
      static_cast<mjtNum>(0.4435273997725518),
      static_cast<mjtNum>(-3.833483970428372),
      static_cast<mjtNum>(20.58784610158961),
      static_cast<mjtNum>(-4.891237201965733),
      static_cast<mjtNum>(-1.521169201653485),
  };
  constexpr mjtNum warmstart[] = {
      static_cast<mjtNum>(196.2178511861834),
      static_cast<mjtNum>(185.09984762860262),
      static_cast<mjtNum>(456.16231234940415),
      static_cast<mjtNum>(-2622.9781161564592),
      static_cast<mjtNum>(1990.857671015227),
      static_cast<mjtNum>(-729.4643685817738),
  };

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  auto solve = [&](int ls_iterations, const mjtNum* initial) {
    model->opt.ls_iterations = ls_iterations;
    MjDataPtr data = MakeData(model);
    mju_copy(data->qpos, qpos, model->nq);
    mju_copy(data->qvel, qvel, model->nv);
    mju_copy(data->qacc_warmstart, initial, model->nv);
    mj_forward(model.get(), data.get());
    return data;
  };

  MjDataPtr reference = solve(200, warmstart);
  MjDataPtr limited = solve(20, warmstart);
  MjDataPtr restarted = solve(20, limited->qacc);

  EXPECT_GT(limited->solver_niter[0], 2);
  for (int i = 0; i < model->nv; i++) {
    EXPECT_NEAR(limited->qacc[i], reference->qacc[i], MjTol(1e-10, 5e-3))
        << "dof " << i;
    EXPECT_NEAR(restarted->qacc[i], reference->qacc[i], MjTol(1e-10, 5e-3))
        << "dof " << i;
  }
}

// Primal proximal NoSlip holds all five discrete coupled reproducers without
// climbing or energy gain, and skips efc_AR assembly for Newton and CG.
TEST_F(SolverTest, PrimalNoSlipDiscreteCoupled) {
  static constexpr char kJntFloss[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" noslip_iterations="10">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <body name="block">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <joint name="jz" type="slide" axis="0 0 1" frictionloss="2"/>
        <joint name="jx" type="slide" axis="1 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed damping="500">
        <joint joint="jz" coef="1"/>
        <joint joint="jx" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";

  static constexpr char kSpatialStiff[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" noslip_iterations="10">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <site name="anchor" pos="-1 0 -1"/>
      <body name="block" pos="0 0 0">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <joint name="jz" type="slide" axis="0 0 1" frictionloss="3"/>
        <joint name="jx" type="slide" axis="1 0 0"/>
        <site name="attach" pos="0 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="80000" springlength="1.4142">
        <site site="anchor"/>
        <site site="attach"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  static constexpr char kTendonFloss[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" noslip_iterations="10">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <body name="block">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <joint name="jz" type="slide" axis="0 0 1"/>
        <joint name="jx" type="slide" axis="1 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t_fric" frictionloss="2">
        <joint joint="jz" coef="1"/>
      </fixed>
      <fixed name="t_couple" stiffness="40000" damping="500" springlength="0">
        <joint joint="jz" coef="1"/>
        <joint joint="jx" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";

  static constexpr char kContactRamp[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" noslip_iterations="10">
      <flag energy="enable"/>
    </option>
    <worldbody>
      <frame euler="0 20 0">
        <geom type="plane" size="2 2 0.01" friction="0.8 0.8 0.01"/>
        <site name="anchor" pos="-1 -1 0.025"/>
        <body name="box" pos="0 0 0.025">
          <freejoint/>
          <geom type="box" size="0.05 0.05 0.025" mass="0.1"
                friction="0.8 0.8 0.01"/>
          <site name="attach" pos="0 0 0"/>
        </body>
      </frame>
    </worldbody>
    <tendon>
      <spatial stiffness="20000" damping="40" springlength="1.4142">
        <site site="anchor"/>
        <site site="attach"/>
      </spatial>
    </tendon>
  </mujoco>
  )";

  struct Case {
    const char* name;
    const char* xml;
    int cone;
    mjtNum max_dq;
  };
  const Case cases[] = {
      {"jnt_floss", kJntFloss, mjCONE_PYRAMIDAL, MjTol(1e-6, 5e-4)},
      {"spatial_stiff", kSpatialStiff, mjCONE_PYRAMIDAL, MjTol(5e-5, 5e-4)},
      {"tendon_floss", kTendonFloss, mjCONE_PYRAMIDAL, MjTol(1e-6, 5e-4)},
      {"contact_pyr", kContactRamp, mjCONE_PYRAMIDAL, MjTol(2e-4, 5e-4)},
      {"contact_ell", kContactRamp, mjCONE_ELLIPTIC, MjTol(2e-4, 5e-4)},
  };

  for (const Case& c : cases) {
    for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
      char error[1024];
      MjModelPtr model = LoadModelFromString(c.xml, error, sizeof(error));
      ASSERT_THAT(model.get(), NotNull()) << c.name << ": " << error;
      model->opt.solver = solver;
      model->opt.cone = c.cone;
      model->opt.enableflags |= mjENBL_PRIMALNOSLIP;
      model->opt.noslip_tolerance = MjTol(1e-12, 1e-6);

      MjDataPtr data = MakeData(model);
      mj_forward(model.get(), data.get());
      EXPECT_EQ(data->efc_AR, nullptr) << c.name << " solver " << solver;
      mjtNum E0 = data->energy[0] + data->energy[1];
      std::vector<mjtNum> q0(data->qpos, data->qpos + model->nq);

      for (int s = 0; s < 200; s++) {
        mj_step(model.get(), data.get());
      }

      mjtNum max_dq = 0, max_v = 0;
      for (int i = 0; i < model->nq; i++) {
        max_dq = max(max_dq, mju_abs(data->qpos[i] - q0[i]));
      }
      for (int i = 0; i < model->nv; i++) {
        max_v = max(max_v, mju_abs(data->qvel[i]));
      }
      mjtNum dE = (data->energy[0] + data->energy[1]) - E0;
      EXPECT_LT(max_dq, c.max_dq) << c.name << " solver " << solver;
      EXPECT_LT(max_v, MjTol(1e-5, 2e-3)) << c.name << " solver " << solver;
      EXPECT_LE(dE, MjTol(1e-6, 1e-4)) << c.name << " solver " << solver;
    }
  }
}

// Primal proximal NoSlip holds cleanly just inside the friction cone edge.
TEST_F(SolverTest, PrimalNoSlipConeEdge) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" solver="Newton"
            cone="elliptic" impratio="1" gravity="4.905 0 -9.81"
            noslip_iterations="10" noslip_tolerance="1e-10">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="50 50 0.1" friction="0.501 0.501 0.01"/>
      <body pos="0 0 0.0499">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="1.0"
              friction="0.501 0.501 0.01"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // settle normal contact first, then apply tangential gravity (tan = 0.5)
  model->opt.gravity[0] = 0;
  for (int s = 0; s < 100; s++) {
    mj_step(model.get(), data.get());
  }
  model->opt.gravity[0] = 4.905;
  mjtNum x_mid = 0;
  for (int s = 0; s < 200; s++) {
    mj_step(model.get(), data.get());
    if (s == 99) {
      x_mid = data->qpos[0];
    }
  }
  EXPECT_LT(mju_abs(data->qpos[0] - x_mid), MjTol(1e-6, 2e-4));
  EXPECT_LT(mju_abs(data->qvel[0]), MjTol(1e-5, 2e-3));
}

// Active sliding contacts are shifted and counted in outer stopping: elliptic
// sliding normal force becomes impratio-invariant (matching the R_t -> 0
// limit), and a 2-island sliding+sticking scene agrees with mjDSBL_ISLAND.
TEST_F(SolverTest, PrimalNoSlipSlidingConsistency) {
  static constexpr char kSlideXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" noslip_iterations="10"
            noslip_tolerance="1e-6">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="50 50 0.1" friction="0.4 0.4 0.001"/>
      <body pos="0 0 0.199">
        <freejoint/>
        <geom type="sphere" size="0.2" mass="1.0" friction="0.4 0.4 0.001"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    MjModelPtr model = LoadModelFromString(kSlideXml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    model->opt.solver = solver;
    model->opt.cone = mjCONE_ELLIPTIC;
    model->opt.tolerance = MjTol(1e-10, 1e-6);

    // Reference soft normal force at large impratio (R_t -> 0).
    model->opt.impratio = 100.0;
    model->opt.noslip_iterations = 0;
    MjDataPtr d_ref = MakeData(model);
    d_ref->qvel[0] = 10.0;
    d_ref->qvel[1] = 7.0;
    mj_forward(model.get(), d_ref.get());
    mjtNum fn_ref = d_ref->efc_force[0];

    model->opt.noslip_iterations = 10;
    mjtNum fn_min = 1e30, fn_max = -1e30;
    for (mjtNum ir : {mjtNum{0.1}, mjtNum{1.0}, mjtNum{10.0}, mjtNum{100.0}}) {
      model->opt.impratio = ir;
      MjDataPtr d = MakeData(model);
      d->qvel[0] = 10.0;
      d->qvel[1] = 7.0;
      mj_forward(model.get(), d.get());
      ASSERT_GT(d->nefc, 0);
      mjtNum fn = d->efc_force[0];
      fn_min = std::min(fn_min, fn);
      fn_max = std::max(fn_max, fn);
      EXPECT_NEAR(fn, fn_ref, MjTol(0.02, 0.05))
          << "solver " << solver << " impratio " << ir;
    }
    EXPECT_LT(fn_max - fn_min, MjTol(1e-2, 5e-2)) << "solver " << solver;
  }

  // 2-island sliding + sticking scene: islands ON agrees with mjDSBL_ISLAND.
  static constexpr char kTwoIslXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" impratio="1"
            noslip_iterations="10" noslip_tolerance="1e-6">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="20 20 0.1" friction="0.4 0.1 0.01"/>
      <body pos="-3 0 0.199">
        <freejoint/>
        <geom type="sphere" size="0.2" mass="1" friction="0.4 0.1 0.01"/>
      </body>
      <body pos="0 0 0.049">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="1" friction="0.8 0.1 0.01"/>
        <site name="s0"/>
      </body>
      <body pos="0.3 0 0.049">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="1" friction="0.8 0.1 0.01"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="20" damping="2" springlength="0.25">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    for (int cone : {mjCONE_ELLIPTIC, mjCONE_PYRAMIDAL}) {
      MjModelPtr m_isl = LoadModelFromString(kTwoIslXml, error, sizeof(error));
      ASSERT_THAT(m_isl.get(), NotNull()) << error;
      m_isl->opt.solver = solver;
      m_isl->opt.cone = cone;
      m_isl->opt.tolerance = MjTol(1e-10, 1e-6);

      MjModelPtr m_mono = LoadModelFromString(kTwoIslXml, error, sizeof(error));
      ASSERT_THAT(m_mono.get(), NotNull()) << error;
      m_mono->opt.solver = solver;
      m_mono->opt.cone = cone;
      m_mono->opt.tolerance = MjTol(1e-10, 1e-6);
      m_mono->opt.disableflags |= mjDSBL_ISLAND;

      MjDataPtr d_isl = MakeData(m_isl);
      MjDataPtr d_mono = MakeData(m_mono);
      d_isl->qvel[0] = d_mono->qvel[0] = 10.0;
      d_isl->qvel[1] = d_mono->qvel[1] = 7.0;
      d_isl->xfrc_applied[6 * 2 + 0] = d_mono->xfrc_applied[6 * 2 + 0] = 2.0;
      mj_forward(m_isl.get(), d_isl.get());
      mj_forward(m_mono.get(), d_mono.get());

      ASSERT_EQ(d_isl->nisland, 2);
      const mjtNum tol = MjTol(solver == mjSOL_CG ? 5e-3 : 1e-3, 2e-2);
      for (int i = 0; i < m_isl->nv; i++) {
        EXPECT_NEAR(d_isl->qacc[i], d_mono->qacc[i], tol)
            << "solver " << solver << " cone " << cone << " dof " << i;
      }
    }
  }
}

// opt.iterations strictly caps total inner iterations across all outer passes,
// leaving efc_aref untouched and qfrc_constraint == J^T * efc_force consistent;
// with adequate budget, the final pass converges to full opt.tolerance.
TEST_F(SolverTest, PrimalNoSlipIterationCapAndConsistency) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" cone="elliptic"
            impratio="1" noslip_iterations="10" noslip_tolerance="1e-12">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.1" friction="0.6 0.1 0.01"/>
      <body pos="0 0 0.049">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="1"/>
        <site name="s0" pos="0 0 0.05"/>
      </body>
      <body pos="0 0 0.148">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="0.8"/>
        <site name="s1" pos="0 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="200" damping="10" frictionloss="2">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    // Under discrete, mj_effSolve also shares opt.iterations, so test cap=0..2
    // under implicitfast and cap=5..20 (including DIAG_1C cap=20) under
    // discrete.
    for (int use_discrete : {0, 1}) {
      std::vector<int> caps = use_discrete ? std::vector<int>{5, 10, 20}
                                           : std::vector<int>{0, 1, 2, 5, 10};
      for (int cap : caps) {
        MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
        ASSERT_THAT(model.get(), NotNull()) << error;
        model->opt.integrator =
            use_discrete ? mjINT_DISCRETE : mjINT_IMPLICITFAST;
        model->opt.solver = solver;
        model->opt.iterations = cap;

        // reference efc_aref before solver runs
        MjDataPtr d_ref = MakeData(model);
        d_ref->xfrc_applied[6] = 4.0;
        d_ref->qvel[0] = 0.2;
        d_ref->qvel[6] = -0.3;
        model->opt.noslip_iterations = 0;
        mj_forward(model.get(), d_ref.get());
        std::vector<mjtNum> aref_ref(d_ref->efc_aref,
                                     d_ref->efc_aref + d_ref->nefc);

        MjDataPtr data = MakeData(model);
        data->xfrc_applied[6] = 4.0;
        data->qvel[0] = 0.2;
        data->qvel[6] = -0.3;
        model->opt.noslip_iterations = 10;
        mj_forward(model.get(), data.get());

        EXPECT_LE(data->solver_niter[0], cap) << "solver " << solver << " disc "
                                              << use_discrete << " cap " << cap;
        ASSERT_EQ(data->nefc, static_cast<int>(aref_ref.size()));
        for (int i = 0; i < data->nefc; i++) {
          EXPECT_EQ(data->efc_aref[i], aref_ref[i]);
        }

        // qfrc_constraint must equal J^T * efc_force and qacc must be finite
        std::vector<mjtNum> jtf(model->nv, 0);
        mj_mulJacTVec(model.get(), data.get(), jtf.data(), data->efc_force);
        for (int i = 0; i < model->nv; i++) {
          EXPECT_TRUE(std::isfinite(data->qacc[i]));
          EXPECT_NEAR(data->qfrc_constraint[i], jtf[i], MjTol(1e-11, 1e-4));
        }

        // at cap=20 Newton finishes well before cap with full-precision grad
        if (use_discrete && solver == mjSOL_NEWTON && cap == 20) {
          ASSERT_GT(data->solver_niter[0], 0);
          EXPECT_LT(data->solver_niter[0], cap);
          EXPECT_LT(data->solver[data->solver_niter[0] - 1].gradient,
                    MjTol(1e-8, 1e-4));
        }
      }
    }
  }
}

// Dense vs sparse, islands on vs off, and sleeping tree isolation under primal
// proximal NoSlip.
TEST_F(SolverTest, PrimalNoSlipDenseSparseIslandsSleep) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.004" integrator="discrete" noslip_iterations="5">
      <flag sleep="enable" primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.1" friction="0.6 0.1 0.01"/>
      <body pos="-2 0 0.05" sleep="init">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="0.2"/>
      </body>
      <body pos="0 0 0.05" sleep="never">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="0.2"/>
        <site name="s0"/>
      </body>
      <body pos="0.3 0 0.05" sleep="never">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="0.2"/>
        <site name="s1"/>
      </body>
      <body pos="2 0 0.05" sleep="never">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="0.2"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="1000" damping="10" springlength="0.25">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];

  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    // 1. Sleep enabled (with islands): tree 0 stays asleep; dense == sparse
    std::vector<mjtNum> q_dense, q_sparse;
    for (int sparse : {0, 1}) {
      MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
      ASSERT_THAT(model.get(), NotNull()) << error;
      model->opt.solver = solver;
      model->opt.cone = mjCONE_ELLIPTIC;
      model->opt.jacobian = sparse ? mjJAC_SPARSE : mjJAC_DENSE;
      MjDataPtr data = MakeData(model);
      for (int s = 0; s < 30; s++) {
        mj_step(model.get(), data.get());
      }
      EXPECT_GE(data->tree_asleep[0], 0) << "solver " << solver;
      if (sparse) {
        q_sparse.assign(data->qpos, data->qpos + model->nq);
      } else {
        q_dense.assign(data->qpos, data->qpos + model->nq);
      }
    }
    const mjtNum tol_dbl = (solver == mjSOL_CG) ? 1e-6 : 1e-10;
    const mjtNum tol_f32 = (solver == mjSOL_CG) ? 1e-3 : 5e-4;
    EXPECT_THAT(q_sparse, testing::Pointwise(MjNear(tol_dbl, tol_f32), q_dense))
        << "dense vs sparse, solver " << solver;

    // 2. Islands on vs off (without sleep) agree
    std::vector<mjtNum> q_isl, q_mono;
    for (int use_isl : {0, 1}) {
      MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
      ASSERT_THAT(model.get(), NotNull()) << error;
      model->opt.solver = solver;
      model->opt.cone = mjCONE_ELLIPTIC;
      model->opt.enableflags &= ~mjENBL_SLEEP;
      if (!use_isl) {
        model->opt.disableflags |= mjDSBL_ISLAND;
      }
      MjDataPtr data = MakeData(model);
      for (int s = 0; s < 30; s++) {
        mj_step(model.get(), data.get());
      }
      if (use_isl) {
        q_isl.assign(data->qpos, data->qpos + model->nq);
      } else {
        q_mono.assign(data->qpos, data->qpos + model->nq);
      }
    }
    // Islands vs monolithic scale prox_imp by per-island vs global inertia
    // trace, so stopping at noslip_tolerance=1e-6 can differ by one pass.
    const mjtNum isl_tol_dbl = (solver == mjSOL_CG) ? 1e-6 : 1e-6;
    EXPECT_THAT(q_isl, testing::Pointwise(MjNear(isl_tol_dbl, tol_f32), q_mono))
        << "islands vs monolithic, solver " << solver;
  }
}

// Flex with discrete integrator and noslip_iterations > 0 runs cleanly under
// Newton and CG now that primal solvers do not build efc_AR.
TEST_F(SolverTest, PrimalNoSlipDiscreteFlex) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" cone="elliptic"
            noslip_iterations="2">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <flexcomp name="box" type="grid" count="3 3 3" spacing="0.08 0.08 0.08"
                dim="3" radius="0.01" mass="0.2" pos="0 0 0.12">
        <elasticity young="5e3" poisson="0.2"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    model->opt.solver = solver;
    MjDataPtr data = MakeData(model);
    for (int s = 0; s < 20; s++) {
      mj_step(model.get(), data.get());
    }
    EXPECT_EQ(data->efc_AR, nullptr);
    for (int i = 0; i < model->nv; i++) {
      EXPECT_TRUE(std::isfinite(data->qacc[i]))
          << "solver " << solver << " dof " << i;
    }
  }
}

// mjENBL_PRIMALNOSLIP is opt-in for Newton and CG, ignored by PGS, and reports
// expected fwdinv discrepancy on sticking friction (like stock NoSlip).
TEST_F(SolverTest, PrimalNoSlipFlagBehavior) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="implicitfast" noslip_iterations="5">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.1" friction="0.6 0.1 0.01"/>
      <body pos="0 0 0.0499">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="1.0"
              friction="0.6 0.1 0.01"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  EXPECT_TRUE(model->opt.enableflags & mjENBL_PRIMALNOSLIP);

  // Flag clear: Newton/CG use dual solNoSlip (mj_isDual == 1, efc_AR != null)
  // Flag set: Newton/CG use primal proximal loop (mj_isDual == 0, efc_AR ==
  // null)
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    model->opt.solver = solver;
    model->opt.enableflags &= ~mjENBL_PRIMALNOSLIP;
    EXPECT_EQ(mj_isDual(model.get()), 1);
    MjDataPtr d_dual = MakeData(model);
    d_dual->xfrc_applied[6] = 2.0;
    mj_forward(model.get(), d_dual.get());
    EXPECT_NE(d_dual->efc_AR, nullptr);
    mj_compareFwdInv(model.get(), d_dual.get());
    mjtNum dual_fwdinv0 = d_dual->solver_fwdinv[0];

    model->opt.enableflags |= mjENBL_PRIMALNOSLIP;
    EXPECT_EQ(mj_isDual(model.get()), 0);
    MjDataPtr d_prox = MakeData(model);
    d_prox->xfrc_applied[6] = 2.0;
    mj_forward(model.get(), d_prox.get());
    EXPECT_EQ(d_prox->efc_AR, nullptr);
    mj_compareFwdInv(model.get(), d_prox.get());
    EXPECT_TRUE(std::isfinite(d_prox->solver_fwdinv[0]));
    EXPECT_TRUE(std::isfinite(d_prox->solver_fwdinv[1]));
    // Both hard-friction NoSlip modes disagree with soft mj_invConstraint by
    // roughly the same tangential force magnitude (~2 N).
    EXPECT_GT(d_prox->solver_fwdinv[0], 0.5);
    EXPECT_NEAR(d_prox->solver_fwdinv[0], dual_fwdinv0, MjTol(0.1, 0.2));
  }

  // PGS ignores mjENBL_PRIMALNOSLIP: bit-identical state with flag clear vs
  // set.
  model->opt.solver = mjSOL_PGS;
  model->opt.enableflags &= ~mjENBL_PRIMALNOSLIP;
  EXPECT_EQ(mj_isDual(model.get()), 1);
  MjDataPtr d_pgs_off = MakeData(model);
  d_pgs_off->xfrc_applied[6] = 2.0;
  for (int s = 0; s < 10; s++) {
    mj_step(model.get(), d_pgs_off.get());
  }

  model->opt.enableflags |= mjENBL_PRIMALNOSLIP;
  EXPECT_EQ(mj_isDual(model.get()), 1);
  MjDataPtr d_pgs_on = MakeData(model);
  d_pgs_on->xfrc_applied[6] = 2.0;
  for (int s = 0; s < 10; s++) {
    mj_step(model.get(), d_pgs_on.get());
  }
  EXPECT_NE(d_pgs_on->efc_AR, nullptr);
  for (int i = 0; i < model->nq; i++) {
    EXPECT_EQ(d_pgs_on->qpos[i], d_pgs_off->qpos[i]);
  }
  for (int i = 0; i < model->nv; i++) {
    EXPECT_EQ(d_pgs_on->qvel[i], d_pgs_off->qvel[i]);
    EXPECT_EQ(d_pgs_on->qacc[i], d_pgs_off->qacc[i]);
  }
  ASSERT_EQ(d_pgs_on->nefc, d_pgs_off->nefc);
  for (int i = 0; i < d_pgs_on->nefc; i++) {
    EXPECT_EQ(d_pgs_on->efc_force[i], d_pgs_off->efc_force[i]);
  }
}

// Primal proximal NoSlip works across all five integrators (Euler, RK4,
// implicit, implicitfast, discrete) for both Newton and CG: holds sticking
// frictionloss and ramp contact, respects iteration cap, and stays finite.
TEST_F(SolverTest, PrimalNoSlipAllIntegrators) {
  static constexpr char kFlossXml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -9.81" noslip_iterations="5">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 1">
        <inertial pos="0 0 0" mass="0.05" diaginertia="1e-4 1e-4 1e-4"/>
        <joint type="slide" axis="0 0 1" damping="0.5" frictionloss="5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  static constexpr char kRampXml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="2.539 0 -9.476" noslip_iterations="5">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.1" friction="0.6 0.1 0.01"/>
      <body pos="0 0 0.0499">
        <freejoint/>
        <geom type="box" size="0.05 0.05 0.05" mass="0.5"
              friction="0.6 0.1 0.01"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  const int integrators[] = {mjINT_EULER, mjINT_RK4, mjINT_IMPLICIT,
                             mjINT_IMPLICITFAST, mjINT_DISCRETE};
  char error[1024];

  for (int integ : integrators) {
    for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
      // 1. Sticking frictionloss hold (50 steps)
      {
        MjModelPtr model = LoadModelFromString(kFlossXml, error, sizeof(error));
        ASSERT_THAT(model.get(), NotNull()) << error;
        model->opt.integrator = integ;
        model->opt.solver = solver;
        model->opt.noslip_tolerance = MjTol(1e-12, 1e-6);
        MjDataPtr data = MakeData(model);
        data->qfrc_applied[0] = -2.0;
        for (int s = 0; s < 50; s++) {
          mj_step(model.get(), data.get());
        }
        EXPECT_EQ(data->efc_AR, nullptr);
        EXPECT_TRUE(std::isfinite(data->qpos[0]));
        EXPECT_LT(mju_abs(data->qpos[0]), MjTol(1e-5, 5e-4))
            << "floss integ " << integ << " solver " << solver;
        EXPECT_LT(mju_abs(data->qvel[0]), MjTol(1e-4, 2e-3))
            << "floss integ " << integ << " solver " << solver;
      }

      // 2. Resting ramp contact hold + iteration cap + J^T*f consistency
      for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
        MjModelPtr model = LoadModelFromString(kRampXml, error, sizeof(error));
        ASSERT_THAT(model.get(), NotNull()) << error;
        model->opt.integrator = integ;
        model->opt.solver = solver;
        model->opt.cone = cone;
        model->opt.noslip_tolerance = MjTol(1e-10, 1e-5);
        MjDataPtr data = MakeData(model);
        // settle first without tangential gravity
        model->opt.gravity[0] = 0;
        for (int s = 0; s < 50; s++) {
          mj_step(model.get(), data.get());
        }
        model->opt.gravity[0] = 2.539;
        mjtNum x0 = data->qpos[0];
        for (int s = 0; s < 50; s++) {
          mj_step(model.get(), data.get());
        }
        EXPECT_EQ(data->efc_AR, nullptr);
        EXPECT_LT(mju_abs(data->qpos[0] - x0), MjTol(5e-4, 2e-3))
            << "ramp integ " << integ << " solver " << solver << " cone "
            << cone;
        EXPECT_LT(mju_abs(data->qvel[0]), MjTol(5e-3, 2e-2))
            << "ramp integ " << integ << " solver " << solver << " cone "
            << cone;

        // verify strict iteration cap and qfrc_constraint == J^T * efc_force
        model->opt.iterations = 5;
        mj_forward(model.get(), data.get());
        EXPECT_LE(data->solver_niter[0], 5)
            << "cap integ " << integ << " solver " << solver;
        std::vector<mjtNum> jtf(model->nv, 0);
        mj_mulJacTVec(model.get(), data.get(), jtf.data(), data->efc_force);
        for (int i = 0; i < model->nv; i++) {
          EXPECT_TRUE(std::isfinite(data->qacc[i]));
          EXPECT_NEAR(data->qfrc_constraint[i], jtf[i], MjTol(1e-10, 1e-4));
        }
      }
    }
  }
}

// A shifted pass that already satisfies tolerance (zero inner iterations) must
// revert the un-solved shift instead of drifting efc_force at frozen qacc.
TEST_F(SolverTest, PrimalNoSlipZeroStepForceBalance) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="implicitfast" gravity="0 0 0"
            solver="CG" noslip_iterations="8" noslip_tolerance="0">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 0">
        <joint name="j0" type="hinge" axis="0 0 1" frictionloss="20"
               solimpfriction="0.9 0.9 0.001 0.5 2"/>
        <geom type="capsule" fromto="0 0 0 2 0 0" size="0.05" mass="100"/>
        <body pos="2 0 0">
          <joint name="j1" type="hinge" axis="0 0 1"/>
          <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" mass="0.01"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  data->qfrc_applied[0] = 10.0;
  mj_forward(model.get(), data.get());
  ASSERT_EQ(data->nefc, 1);

  std::vector<mjtNum> Ma(model->nv, 0);
  mj_mulM(model.get(), data.get(), Ma.data(), data->qacc);
  for (int i = 0; i < model->nv; i++) {
    mjtNum bal = Ma[i] - data->qfrc_smooth[i] - data->qfrc_constraint[i];
    EXPECT_LT(mju_abs(bal), MjTol(1e-3, 1e-2)) << "dof " << i;
  }
  EXPECT_LE(mju_abs(data->efc_force[0]), 10.001);
}

// When Newton falls back to CG on arena exhaustion during a pass that already
// satisfies the CG gap certificate (*flg_done == 1), a subsequent proximal
// outer shift clears flg_done and enters CG; CG vectors must be initialized.
TEST_F(SolverTest, PrimalNoSlipArenaFallbackCG) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="implicitfast" solver="Newton" gravity="2 0 -9.81"
            tolerance="1e-6" noslip_iterations="3" noslip_tolerance="0">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .01" friction="0.8 0.1 0.01"/>
      <flexcomp name="cloth" type="grid" dim="2" count="14 14 1"
                spacing=".01 .01 .01" pos="0 0 .001" radius=".002" mass="100">
        <contact selfcollide="none" friction="0.8 0.1 0.01"/>
        <edge equality="true"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // measure full Newton vs CG arena usage with proximal enabled
  MjDataPtr data_full = MakeData(model);
  mj_forward(model.get(), data_full.get());
  ASSERT_EQ(data_full->warning[mjWARN_CNSTRFULL].number, 0);

  model->opt.solver = mjSOL_CG;
  MjDataPtr data_cg = MakeData(model);
  mj_forward(model.get(), data_cg.get());
  ASSERT_EQ(data_cg->warning[mjWARN_CNSTRFULL].number, 0);
  ASSERT_LT(data_cg->maxuse_arena, data_full->maxuse_arena);

  // get exact soft-solve qacc (noslip_iterations=0) and perturb one DOF so pass
  // 0 has flg_gap == 1 (cost gap < tol) while flg_gradient == 0 (||grad|| >
  // tol)
  model->opt.solver = mjSOL_NEWTON;
  model->opt.noslip_iterations = 0;
  model->opt.tolerance = 1e-12;
  MjDataPtr data_soft = MakeData(model);
  mj_forward(model.get(), data_soft.get());

  model->opt.tolerance = 1e-6;
  model->opt.noslip_iterations = 3;
  model->narena = (data_cg->maxuse_arena + data_full->maxuse_arena) / 2;
  MjDataPtr data_tight = MakeData(model);
  mju_copy(data_tight->qacc_warmstart, data_soft->qacc, model->nv);
  data_tight->qacc_warmstart[0] += 1e-3;
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  mj_forward(model.get(), data_tight.get());

  EXPECT_GT(data_tight->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(data_tight->warning[mjWARN_BADQACC].number, 0);
  EXPECT_GT(data_tight->solver_niter[0], 0);
  for (int i = 0; i < model->nv; i++) {
    EXPECT_TRUE(std::isfinite(data_tight->qacc[i])) << "dof " << i;
  }
}

// When opt.tolerance > 1e-3, the relaxed inner_tol schedule must never drop
// below opt.tolerance (regression test for mju_clip with min > max).
TEST_F(SolverTest, PrimalNoSlipLargeTolerance) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="implicitfast" gravity="0 0 0"
            solver="CG" tolerance="1e-2" noslip_iterations="5"
            noslip_tolerance="0">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 0">
        <joint name="j0" type="hinge" axis="0 0 1" frictionloss="50"
               solimpfriction="0.8 0.8 0.001 0.5 2"/>
        <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.02" mass="0.1"/>
        <body pos="0.5 0 0">
          <joint name="j1" type="hinge" axis="0 0 1" frictionloss="50"
                 solimpfriction="0.8 0.8 0.001 0.5 2"/>
          <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.02" mass="0.1"/>
          <body pos="0.5 0 0">
            <joint name="j2" type="hinge" axis="0 0 1" frictionloss="50"
                   solimpfriction="0.8 0.8 0.001 0.5 2"/>
            <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.02" mass="0.1"/>
            <body pos="0.5 0 0">
              <joint name="j3" type="hinge" axis="0 0 1" frictionloss="50"
                     solimpfriction="0.8 0.8 0.001 0.5 2"/>
              <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.02" mass="0.1"/>
            </body>
          </body>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  data->qfrc_applied[0] = 40.0;
  data->qfrc_applied[1] = -30.0;
  data->qfrc_applied[2] = 20.0;
  data->qfrc_applied[3] = -10.0;
  mj_forward(model.get(), data.get());

  int niter = data->solver_niter[0];
  ASSERT_GT(niter, 1);
  // Every inner pass must terminate as soon as improvement < opt.tolerance or
  // gradient < opt.tolerance; if the next iteration exists, it must be the
  // start of a new outer pass (higher gradient after shifting Jaref), not a
  // continuation below 1e-2 toward 1e-3.
  int capped = std::min(niter, static_cast<int>(mjNSOLVER));
  for (int it = 0; it + 1 < capped; it++) {
    const mjSolverStat& cur = data->solver[it];
    const mjSolverStat& nxt = data->solver[it + 1];
    if ((cur.improvement > 0 && cur.improvement < 1e-2) ||
        cur.gradient < 1e-2) {
      EXPECT_GT(nxt.gradient, cur.gradient)
          << "inner pass continued past opt.tolerance=1e-2 at iter " << it;
    }
  }
}

// On a tight arena under discrete CG with proximal NoSlip, PrimalAllocate's
// stack-budget check for the CG folded diagonal epL must account for the
// proximal shift buffers and drop epL cleanly instead of overflowing the stack.
TEST_F(SolverTest, PrimalNoSlipTightArena) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.005" integrator="discrete" solver="CG" cone="elliptic"
            noslip_iterations="3">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <flexcomp name="box" type="grid" count="4 4 4" spacing="0.06 0.06 0.06"
                dim="3" radius="0.01" mass="0.5" pos="0 0 0.08">
        <elasticity young="5e3" poisson="0.2"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  // run full forward first so mj_fwdPosition (flex stiffness assembly) finishes
  // with ample arena, then measure the peak arena of mj_fwdConstraint itself
  MjDataPtr data_full = MakeData(model);
  mj_forward(model.get(), data_full.get());
  ASSERT_GT(data_full->nefc, 0);
  ASSERT_EQ(data_full->warning[mjWARN_CNSTRFULL].number, 0);
  data_full->maxuse_arena = 0;
  mj_fwdConstraint(model.get(), data_full.get());
  ASSERT_EQ(data_full->warning[mjWARN_CNSTRFULL].number, 0);

  // trim narena right before mj_fwdConstraint so epL no longer fits alongside
  // the proximal shift buffers and scratch; PrimalAllocate must drop epL
  // cleanly with mjWARN_CNSTRFULL instead of overflowing the stack
  MjDataPtr data_tight = MakeData(model);
  mj_forward(model.get(), data_tight.get());
  ASSERT_EQ(data_tight->warning[mjWARN_CNSTRFULL].number, 0);
  data_tight->narena = data_full->maxuse_arena - 64;
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");
  mj_fwdConstraint(model.get(), data_tight.get());
  EXPECT_GT(data_tight->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(data_tight->warning[mjWARN_BADQACC].number, 0);
  for (int i = 0; i < model->nv; i++) {
    EXPECT_TRUE(std::isfinite(data_tight->qacc[i])) << "dof " << i;
  }
}

// Primal NoSlip handles condim 4 (torsional) and condim 6 (torsional + rolling)
// contacts across elliptic/pyramidal cones and Newton/CG: sticking tangential,
// torsional, and rolling slip all shrink with passes, and dense/sparse and
// islands/monolithic agree.
TEST_F(SolverTest, PrimalNoSlipCondim46) {
  static constexpr char kXmlFmt[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" iterations="200"
            noslip_tolerance="0">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.1" condim="%d" friction="0.6 0.1 0.02"/>
      <body pos="0 0 0.1">
        <freejoint/>
        <geom type="sphere" size="0.1" mass="1" condim="%d"
              friction="0.6 0.1 0.02"/>
      </body>
      <body pos="2 0 0.1">
        <freejoint/>
        <geom type="sphere" size="0.1" mass="1" condim="%d"
              friction="0.6 0.1 0.02"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char xml[1024];
  char error[1024] = {0};

  for (int condim : {4, 6}) {
    snprintf(xml, sizeof(xml), kXmlFmt, condim, condim, condim);
    for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
      for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
        auto run = [&](int nsi, int jacobian, int disable_island,
                       std::vector<mjtNum>* qvel_out,
                       std::vector<mjtNum>* force_out) {
          MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
          ASSERT_THAT(model.get(), NotNull()) << error;
          model->opt.cone = cone;
          model->opt.solver = solver;
          model->opt.jacobian = jacobian;
          model->opt.noslip_iterations = nsi;
          model->opt.tolerance = MjTol(1e-10, 1e-6);
          if (disable_island) {
            model->opt.disableflags |= mjDSBL_ISLAND;
          }
          MjDataPtr data = MakeData(model);
          for (int s = 0; s < 5; s++) {
            mj_step(model.get(), data.get());
          }
          mju_zero(data->qvel, model->nv);
          mju_zero(data->qacc_warmstart, model->nv);
          // Body 1 and body 2 loads keep every friction edge strictly sticking
          // in both elliptic and pyramidal cones; bodies sit in separate
          // islands.
          data->xfrc_applied[6 * 1 + 0] = 0.2;
          data->xfrc_applied[6 * 1 + 1] = 0.15;
          data->xfrc_applied[6 * 1 + 5] = 0.1;
          data->xfrc_applied[6 * 2 + 0] = -0.15;
          data->xfrc_applied[6 * 2 + 1] = 0.18;
          data->xfrc_applied[6 * 2 + 5] = -0.08;
          for (int s = 0; s < 5; s++) {
            mj_step(model.get(), data.get());
          }
          int expected_rows =
              2 * (cone == mjCONE_ELLIPTIC ? condim : 2 * (condim - 1));
          EXPECT_EQ(data->nefc, expected_rows);
          if (!disable_island) {
            EXPECT_EQ(data->nisland, 2);
          }
          qvel_out->assign(data->qvel, data->qvel + model->nv);
          force_out->assign(data->efc_force, data->efc_force + data->nefc);
        };

        std::vector<mjtNum> v_soft, f_soft;
        std::vector<mjtNum> v_dense_isl, f_dense_isl;
        std::vector<mjtNum> v_sparse_isl, f_sparse_isl;
        std::vector<mjtNum> v_dense_mono, f_dense_mono;
        run(/*nsi=*/0, mjJAC_DENSE, /*disable_island=*/0, &v_soft, &f_soft);
        run(/*nsi=*/10, mjJAC_DENSE, /*disable_island=*/0, &v_dense_isl,
            &f_dense_isl);
        run(/*nsi=*/10, mjJAC_SPARSE, /*disable_island=*/0, &v_sparse_isl,
            &f_sparse_isl);
        run(/*nsi=*/10, mjJAC_DENSE, /*disable_island=*/1, &v_dense_mono,
            &f_dense_mono);

        // Contact-point tangential slip, torsional spin, and (for condim 6)
        // rolling angular velocity must all shrink strictly vs soft.
        const mjtNum r = 0.1;
        for (int b = 0; b < 2; b++) {
          int o = 6 * b;
          auto tan_slip = [&](const std::vector<mjtNum>& v) {
            mjtNum vx = v[o + 0] - r * v[o + 4];
            mjtNum vy = v[o + 1] + r * v[o + 3];
            return mju_sqrt(vx * vx + vy * vy);
          };
          EXPECT_LT(tan_slip(v_dense_isl), 0.1 * tan_slip(v_soft))
              << "tangential condim=" << condim << " cone=" << cone
              << " solver=" << solver << " body=" << b;
          EXPECT_LT(mju_abs(v_dense_isl[o + 5]), 0.5 * mju_abs(v_soft[o + 5]))
              << "torsional condim=" << condim << " cone=" << cone
              << " solver=" << solver << " body=" << b;
          if (condim == 6) {
            mjtNum roll_soft = mju_sqrt(v_soft[o + 3] * v_soft[o + 3] +
                                        v_soft[o + 4] * v_soft[o + 4]);
            mjtNum roll_prox =
                mju_sqrt(v_dense_isl[o + 3] * v_dense_isl[o + 3] +
                         v_dense_isl[o + 4] * v_dense_isl[o + 4]);
            EXPECT_LT(roll_prox, 0.7 * roll_soft)
                << "rolling condim=6 cone=" << cone << " solver=" << solver
                << " body=" << b;
          }
        }

        // Dense vs sparse and islands vs monolithic agree (islands vs mono
        // uses slightly looser tol because per-island vs monolithic prox_imp
        // sets intermediate forcing tolerances differently).
        const mjtNum vtol = MjTol(solver == mjSOL_CG ? 1e-4 : 1e-9, 1e-3);
        const mjtNum ftol = MjTol(solver == mjSOL_CG ? 5e-4 : 1e-8,
                                  solver == mjSOL_CG ? 1e-2 : 2e-3);
        const mjtNum ivtol = MjTol(solver == mjSOL_CG ? 1e-4 : 1e-6, 1e-3);
        const mjtNum iftol = MjTol(solver == mjSOL_CG ? 5e-4 : 1e-5,
                                   solver == mjSOL_CG ? 1e-2 : 2e-3);
        EXPECT_THAT(v_sparse_isl,
                    testing::Pointwise(MjNear(vtol, vtol), v_dense_isl))
            << "dense vs sparse qvel condim=" << condim << " cone=" << cone
            << " solver=" << solver;
        EXPECT_THAT(f_sparse_isl,
                    testing::Pointwise(MjNear(ftol, ftol), f_dense_isl))
            << "dense vs sparse force condim=" << condim << " cone=" << cone
            << " solver=" << solver;
        EXPECT_THAT(v_dense_mono,
                    testing::Pointwise(MjNear(ivtol, ivtol), v_dense_isl))
            << "islands vs mono qvel condim=" << condim << " cone=" << cone
            << " solver=" << solver;
        EXPECT_THAT(f_dense_mono,
                    testing::Pointwise(MjNear(iftol, iftol), f_dense_isl))
            << "islands vs mono force condim=" << condim << " cone=" << cone
            << " solver=" << solver;
      }
    }
  }
}

// Under Newton, the zero-iteration duality-gap certificate requires the
// gradient criterion. When the initial gradient is above tolerance,
// mj_solPrimal must skip the CG preconditioner solve (avoiding lazy effChol
// fills under discrete metric) while preserving zero-iteration exits when the
// warmstart is already converged.
TEST_F(SolverTest, NewtonSkipsCgPreconditionerWhenGradientNotSmall) {
  constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" timestep="0.002"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="5 5 1" spacing="0.05 0.05 0.05"
                pos="0 0 1" euler="15 10 0" radius="0.01" dim="2"
                mass="0.5" dof="full">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <edge equality="true"/>
        <elasticity young="1e3" poisson="0.2" damping="0.05" elastic2d="bend"
                    thickness="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  model->opt.tolerance = MjTol(1e-8, 1e-4);
  MjDataPtr data = MakeData(model);

  // Give vertices opposing velocities so edge constraints are strongly active
  // and neither qacc_warmstart=0 nor qacc_smooth is near the constrained
  // optimum (in both double and single precision across platforms).
  for (int i = 0; i < model->nv; i++) {
    data->qvel[i] = (i % 2 == 0 ? 1.0 : -1.0) * (1 + (i % 5));
  }
  mj_forward(model.get(), data.get());
  mj_fwdAcceleration(model.get(), data.get());
  ASSERT_GT(data->nefc, 0);
  ASSERT_GT(data->nefmL, 0);

  // Mark the lazy 3x3 sparse Cholesky factor pending and start far from the
  // solution: Newton must skip PrimalUpdateMgrad(0) and leave efm_L pending.
  mju_zero(data->qacc_warmstart, model->nv);
  data->efm_L[0] = 2;
  mj_fwdConstraint(model.get(), data.get());
  EXPECT_GT(data->solver_niter[0], 0);
  EXPECT_EQ(data->efm_L[0], 2);

  // Obtain a solution whose gradient is strictly below test_tol (in float32,
  // stopping on improvement < test_tol can leave scale*||grad|| slightly above
  // test_tol on the first solve).
  const mjtNum test_tol = MjTol(1e-8, 1e-4);
  model->opt.tolerance = MjTol(1e-10, 1e-6);
  mju_copy(data->qacc_warmstart, data->qacc, model->nv);
  mj_fwdConstraint(model.get(), data.get());
  std::vector<mjtNum> qacc_star(data->qacc, data->qacc + model->nv);
  model->opt.tolerance = test_tol;

  // Starting from the converged solution via mj_forwardSkip (qacc_smooth
  // skipped): the zero-iteration certificate uses the backbone factor without
  // filling efm_L.
  mju_copy(data->qacc_warmstart, qacc_star.data(), model->nv);
  data->efm_L[0] = 2;
  mj_forwardSkip(model.get(), data.get(), mjSTAGE_VEL, /*skipsensor=*/1);
  EXPECT_EQ(data->solver_niter[0], 0);
  EXPECT_EQ(data->efm_L[0], 2);

  // Public mj_fwdConstraint does not skip qacc_smooth: a converged start runs
  // the full zero-iteration certificate (filling efm_L).
  mj_fwdAcceleration(model.get(), data.get());
  mju_copy(data->qacc_warmstart, qacc_star.data(), model->nv);
  data->efm_L[0] = 2;
  mj_fwdConstraint(model.get(), data.get());
  EXPECT_EQ(data->solver_niter[0], 0);
  EXPECT_EQ(data->efm_L[0], 1);

  // Under coldstart (mjDSBL_WARMSTART), a non-converged start still skips
  // PrimalUpdateMgrad(0), whereas a converged start fills efm_L.
  model->opt.disableflags |= mjDSBL_WARMSTART;
  data->efm_L[0] = 2;
  mju_zero(data->qacc_smooth, model->nv);
  mj_fwdConstraint(model.get(), data.get());
  EXPECT_GT(data->solver_niter[0], 0);
  EXPECT_EQ(data->efm_L[0], 2);

  mju_copy(data->qacc_smooth, qacc_star.data(), model->nv);
  mj_fwdConstraint(model.get(), data.get());
  EXPECT_EQ(data->solver_niter[0], 0);
  EXPECT_EQ(data->efm_L[0], 1);
}

// A frictionloss row in its linear zone at both ends of a line-search bracket
// makes the Newton step from one end land on the other end, up to rounding. If
// the search spends an evaluation there, a small ls_iterations budget makes the
// result depend on rounding: a 1-ulp change in qvel moves qacc by O(1).
TEST_F(SolverTest, NewtonLineSearchSkipsStepOntoBracketEnd) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 0" integrator="implicitfast"
            iterations="3" ls_iterations="5" tolerance="1e-8"/>
    <default>
      <joint armature="0.0004" damping="0.01" frictionloss="0.01"/>
      <geom type="capsule" size="0.008" contype="0" conaffinity="0"/>
      <position kp="2" kv="0.1"/>
    </default>
    <worldbody>
      <body>
        <joint name="j1" axis="1 0 0"/>
        <geom fromto="0 0 0 0 0 0.02"/>
        <body pos="0 0 0.02">
          <joint name="j2" axis="0 1 0"/>
          <geom fromto="0 0 0 0 0 0.045"/>
          <body pos="0 0 0.045">
            <joint name="j3" axis="0 1 0"/>
            <geom fromto="0 0 0 0 0 0.03"/>
          </body>
        </body>
      </body>
    </worldbody>
    <actuator>
      <position joint="j1"/>
      <position joint="j2"/>
      <position joint="j3"/>
    </actuator>
  </mujoco>
  )";
  constexpr mjtNum qpos[] = {
      static_cast<mjtNum>(0.008105850269110499),
      static_cast<mjtNum>(0.03650937152215876),
      static_cast<mjtNum>(0.21402005306264466),
  };
  constexpr mjtNum qvel[] = {
      static_cast<mjtNum>(0.5449021889697508),
      static_cast<mjtNum>(0.3856235244536516),
      static_cast<mjtNum>(0.5241472677207901),
  };
  constexpr mjtNum ctrl[] = {
      static_cast<mjtNum>(0.02907687627244686),
      static_cast<mjtNum>(0.06962093582898732),
      static_cast<mjtNum>(0.2354957926775919),
  };
  constexpr mjtNum warmstart[] = {
      static_cast<mjtNum>(-60.626062350343446),
      static_cast<mjtNum>(33.49921712874748),
      static_cast<mjtNum>(-60.95025626816017),
  };

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  auto solve = [&](mjtNum qvel2) {
    MjDataPtr data = MakeData(model);
    mju_copy(data->qpos, qpos, model->nq);
    mju_copy(data->qvel, qvel, model->nv);
    mju_copy(data->ctrl, ctrl, model->nu);
    mju_copy(data->qacc_warmstart, warmstart, model->nv);
    data->qvel[2] = qvel2;
    mj_forward(model.get(), data.get());
    return data;
  };

  MjDataPtr data = solve(qvel[2]);
  MjDataPtr nudged = solve(std::nextafter(qvel[2], mjMAXVAL));
  for (int i = 0; i < model->nv; i++) {
    EXPECT_NEAR(nudged->qacc[i], data->qacc[i], MjTol(1e-13, 2e-4))
        << "dof " << i;
  }
}

// The same frictionloss structure in a stiffer chain puts a Newton step back
// from the first trial point onto alpha = 0, a Newton step in the bracket onto
// an evaluated end, or a secant step onto the bracket midpoint, up to errors
// that the ill-conditioned Newton step amplifies far beyond a few ulps. None of
// these near ties may decide the result.
TEST_F(SolverTest, NewtonLineSearchNearTiesDoNotDependOnRounding) {
  constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 0" integrator="implicitfast"
            iterations="3" ls_iterations="5" tolerance="1e-8"/>
    <default>
      <joint armature="4e-5" damping="0.01" frictionloss="0.01"/>
      <geom type="capsule" size="0.008" contype="0" conaffinity="0"/>
      <position kp="200" kv="2"/>
    </default>
    <worldbody>
      <body>
        <joint name="j0" axis="1 0 0"/>
        <geom fromto="0 0 0 0 0 0.03"/>
        <body pos="0 0 0.03">
          <joint name="j1" axis="0 1 0"/>
          <geom fromto="0 0 0 0 0 0.03"/>
          <body pos="0 0 0.03">
            <joint name="j2" axis="0 1 0"/>
            <geom fromto="0 0 0 0 0 0.03"/>
            <body pos="0 0 0.03">
              <joint name="j3" axis="1 0 0"/>
              <geom fromto="0 0 0 0 0 0.03"/>
            </body>
          </body>
        </body>
      </body>
    </worldbody>
    <actuator>
      <position joint="j0"/>
      <position joint="j1"/>
      <position joint="j2"/>
      <position joint="j3"/>
    </actuator>
  </mujoco>
  )";

  struct State {
    double qpos[4], qvel[4], ctrl[4], warmstart[4];
    int dof;  // qvel entry moved by one ulp
  };
  constexpr State kStates[] = {
      // Newton step back onto alpha = 0 in the overshoot loop
      {{1.0119395458916849, -0.013653267582358224, -0.066805846870077151,
        0.76391593737075536},
       {-0.00030357513779962061, 1.5093304900623099, -1.4507850127678672,
        -1.4999998283779739},
       {1.0119376726672014, 0.0014530654026853815, -0.078426872498037703,
        0.74879096547476598},
       {0.098497836128427885, -401.79293810491845, 1964.8936815019483,
        1.4923069615850864},
       1},
      // Newton step onto an evaluated bracket end
      {{0.22093592862537356, -0.13507242095715499, 0.68333729588417302,
        0.031474317637833107},
       {1.5004646911577333, 0.00021270736817016698, 1.4999977367620441,
        1.3517234995032441},
       {0.23605946044722695, -0.13507271876907834, 0.69846264135792779,
        0.042289650041749782},
       {507.69411679762999, -0.56448391159802824, -0.51382676296650232,
        -7140.6271317421788},
       0},
      // secant step onto the bracket midpoint
      {{0.30762522058244751, 0.30390146802407125, 0.69847818781501769,
        0.12485820520509794},
       {1.500118973300189, 1.4999877534065247, 1.499991850651893,
        -0.16731035855602142},
       {0.32266417061175756, 0.3190265251847072, 0.71360358994190254,
        0.12356557788120948},
       {-162.15638652826885, 7.836669773469227, -2.2609518499536563,
        2005.7532462485631},
       0},
  };

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  auto solve = [&](const State& state, int ulps) {
    MjDataPtr data = MakeData(model);
    for (int i = 0; i < model->nv; i++) {
      data->qpos[i] = state.qpos[i];
      data->qvel[i] = state.qvel[i];
      data->ctrl[i] = state.ctrl[i];
      data->qacc_warmstart[i] = state.warmstart[i];
    }
    if (ulps) {
      data->qvel[state.dof] =
          std::nextafter(data->qvel[state.dof], ulps*mjMAXVAL);
    }
    mj_forward(model.get(), data.get());
    return data;
  };

  for (int s = 0; s < 3; s++) {
    MjDataPtr data = solve(kStates[s], 0);
    for (int ulps : {-1, 1}) {
      MjDataPtr nudged = solve(kStates[s], ulps);
      for (int i = 0; i < model->nv; i++) {
        EXPECT_NEAR(nudged->qacc[i], data->qacc[i], MjTol(1e-10, 5e-2))
            << "state " << s << ", " << ulps << " ulp, dof " << i;
      }
    }
  }
}

// primalTryReorder must reserve space for Lcone when capstan rows are present
// with pyramidal cones; otherwise it adopts perm and MakeHessian runs out of
// stack and falls back to CG even though natural-order Newton fits.
TEST_F(SolverTest, CapstanPrimalReorderReservesLcone) {
  std::string xml = R"(
  <mujoco>
    <size memory="20M"/>
    <option timestep="0.002" jacobian="sparse" solver="Newton"
            cone="pyramidal" integrator="discrete">
      <flag island="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="50 5 0.1"/>
      <flexcomp name="f" type="grid" count="5 5 5" spacing="0.15 0.15 0.15"
                pos="0 0 0.5" dim="3">
        <elasticity young="1e4" poisson="0.3" damping="0.1"/>
        <contact selfcollide="none"/>
      </flexcomp>
  )";
  for (int i = 0; i < 100; i++) {
    xml += "<body pos=\"" + std::to_string(2.0 + 0.3 * i) +
           " 0 0.04\">"
           "<freejoint/><geom type=\"box\" size=\"0.05 0.05 0.05\" mass=\"1\"/>"
           "</body>";
  }
  xml += R"(
      <body pos="-1 2 0.5">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1" contype="0" conaffinity="0"/>
        <site name="s0"/>
      </body>
      <site name="peg" pos="0 2 1.2"/>
      <body pos="1 2 0.5">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="2.5" contype="0" conaffinity="0"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="500" damping="5" springlength="1.5">
        <site site="s0"/>
        <site site="peg" capstan="0.4"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  // measure reordered Newton's peak arena usage with ample memory
  MjDataPtr d_full = MakeData(m);
  mj_forward(m.get(), d_full.get());
  ASSERT_EQ(d_full->warning[mjWARN_CNSTRFULL].number, 0);
  mjtSize peak = d_full->maxuse_arena;

  // below reordered Newton's peak, primalTryReorder must see that L+Lcone
  // does not fit and decline reordering, letting natural-order Newton succeed
  // without mjWARN_CNSTRFULL or falling back to CG
  m->narena = peak - 8192;
  MjDataPtr d_tight = MakeData(m);
  mj_forward(m.get(), d_tight.get());
  EXPECT_EQ(d_tight->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(d_tight->warning[mjWARN_BADQACC].number, 0);
  EXPECT_LE(d_tight->solver_niter[0], d_full->solver_niter[0] + 2);
}

// capstanCostDif scales its same-face tolerance by the actual force scale,
// avoiding stale alpha=0 quadratic evaluations when forces are tiny.
TEST_F(SolverTest, CapstanCostDifSmallForceScale) {
  const bool single = sizeof(mjtNum) == sizeof(float);
  const double Tref = single ? 1e-5 : 1e-10;
  const double mass = 0.01 * Tref;  // step v = f0 / mass ~ 170 >> |aref|
  char xml[1024], error[1024] = "";
  std::snprintf(xml, sizeof(xml), R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0" tolerance="1e-15">
      <flag warmstart="disable"/>
    </option>
    <worldbody>
      <site name="s0" pos="-1 0 0"/>
      <site name="peg" pos="0 0 0"/>
      <body pos="0 -1 0">
        <inertial pos="0 0 0" mass="%.17g" diaginertia="1 1 1"/>
        <joint type="slide" axis="0 -1 0"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="%.17g" springlength="1" tensionref="first"
               solimpfriction="0.99 0.99 0.001">
        <site site="s0"/>
        <site site="peg" capstan="0.6366197723675814"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)",
                mass, Tref);
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    m->opt.solver = solver;
    m->opt.iterations = 100;
    m->opt.ls_iterations = 50;
    MjDataPtr d = MakeData(m);
    d->qvel[0] = -0.2;
    d->qfrc_applied[0] = Tref;  // cancel passive tension so qacc_smooth = 0
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->nefc, 1) << solver;
    ASSERT_GT(d->solver_niter[0], 0) << solver;

    double beta = d->cap_beta[0], R = d->efc_R[0];
    double f_lo = std::expm1(-beta) * Tref, f_hi = std::expm1(beta) * Tref;
    auto cost = [&](const mjData* dd, double qacc) {
      double x = dd->efc_J[0] * qacc - dd->efc_aref[0];
      double f = std::clamp(-x / R, f_lo, f_hi);
      double dq = qacc - dd->qacc_smooth[0];
      return 0.5 * mass * dq * dq - (x * f + 0.5 * R * f * f);
    };
    double c0 = cost(d.get(), d->qacc_smooth[0]);
    double true_imp = c0 - cost(d.get(), d->qacc[0]);
    double reported = 0;
    for (int it = 0; it < d->solver_niter[0]; it++) {
      reported += d->solver[it].improvement * mass;
    }
    EXPECT_NEAR(reported, true_imp, MjTol(1e-7, 1e-3) * true_imp) << solver;

    // 1-step alpha=1 overshoot flips across the band and must be rejected
    m->opt.iterations = 1;
    m->opt.ls_iterations = 1;
    MjDataPtr d1 = MakeData(m);
    d1->qvel[0] = -0.2;
    d1->qfrc_applied[0] = Tref;
    mj_forward(m.get(), d1.get());
    EXPECT_LE(cost(d1.get(), d1->qacc[0]),
              c0 + MjTol(1e-11, 1e-5) * std::abs(c0))
        << solver;
  }
}

// capstanCostDif detects same-face steps by exact active-set identity so a
// high-tension bend cannot mask a bound reversal on an attenuated bend.
TEST_F(SolverTest, CapstanCostDifSameFace) {
  const bool single = sizeof(mjtNum) == sizeof(float);
  const double Tref = single ? 2.7e5 : 1e5;
  const double beta0 = single ? 10.2 : 22.0;
  const double T1 = Tref * std::exp(-beta0);
  const double f0_lo = -Tref * (1.0 - std::exp(-beta0));
  const mjtNum qv0 = static_cast<mjtNum>(single ? -1e5 : -1e9);
  char xml[1024], error[1024] = "";
  std::snprintf(xml, sizeof(xml), R"(
  <mujoco>
    <option timestep="0.01" gravity="0 0 0" tolerance="1e-15"/>
    <worldbody>
      <site name="s0" pos="-1 0 0"/>
      <body pos="0 0 0">
        <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <joint type="slide" axis="0 1 0"/>
        <site name="p0"/>
      </body>
      <site name="p1" pos="0 -1 0"/>
      <body pos="1 -1 0">
        <inertial pos="0 0 0" mass="%.17g" diaginertia="1 1 1"/>
        <joint type="slide" axis="1 0 0"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="%.17g" springlength="2" tensionref="first"
               solimpfriction="0.99 0.99 0.001">
        <site site="s0"/>
        <site site="p0" capstan="%.17g"/>
        <site site="p1" capstan="%.17g"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)",
                0.01 * T1, Tref, beta0 / (mjPI / 2.0), 1.0 / (mjPI / 2.0));
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  auto run = [&](int iters, int ls_iters) {
    m->opt.iterations = iters;
    m->opt.ls_iterations = ls_iters;
    mj_resetData(m.get(), d.get());
    d->qfrc_applied[0] = d->qfrc_applied[1] = static_cast<mjtNum>(Tref + f0_lo);
    d->qvel[0] = qv0;
    d->qvel[1] = 1;
    mj_forward(m.get(), d.get());
  };
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    m->opt.solver = solver;
    run(1, 1);
    ASSERT_EQ(d->nefc, 2) << solver;
    EXPECT_EQ(d->qacc[1], 0) << solver;
    EXPECT_EQ(d->solver[0].improvement, 0) << solver;
    EXPECT_NEAR(d->efc_force[1], T1 * std::expm1(1.0), MjTol(1e-10, 1e-3) * T1)
        << solver;

    run(100, 50);
    EXPECT_LT(d->solver_niter[0], 20) << solver;
    EXPECT_TRUE(std::isfinite(d->qacc[1])) << solver;
    EXPECT_LT(std::abs(d->qacc[1]), 120.0) << solver;
  }
}

TEST_F(SolverTest, FluidPrimalMomentumForceBalanceInverseAndUnilateral) {
  // 3x3x3 dim=0 fluid cloud in zero gravity compressed via qpos to 0.8x
  // spacing: verify linear/angular momentum conservation, exact force balance
  // M*qacc = qfrc_smooth + qfrc_constraint, exact mj_inverse / solver_fwdinv,
  // solver diagnostics, opt.iterations == 0, and unilateral zero-tension
  // behavior when expanded.
  static constexpr char kCompressedXml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 0" integrator="discrete"
            iterations="100" tolerance="1e-10"/>
    <worldbody>
      <flexcomp name="water" type="grid" dim="0" count="3 3 3"
                spacing="0.02 0.02 0.02" radius="0.01" mass="0.216">
        <contact contype="0" conaffinity="0" selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  mjSpec* spec =
      mj_parseXMLString(kCompressedXml, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();
  mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "water"));
  ASSERT_THAT(flex, NotNull());
  flex->restdensity = 1000.0;
  MjModelPtr m(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);

  // Compress the cloud to 0.8x nominal spacing (rho > rho0).
  for (int i = 0; i < m->flex_vertnum[0]; i++) {
    int b = m->flex_vertbodyid[i];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    for (int c = 0; c < 3; c++) {
      d->qpos[qa + c] = -0.2 * m->body_pos[3 * b + c];
    }
  }
  mj_forward(m.get(), d.get());

  // Non-trivial repulsive pressure must act on the compressed cloud with zero
  // efc rows allocated.
  EXPECT_EQ(d->nefc, 0);
  mjtNum fnorm = mju_norm(d->qfrc_constraint, m->nv);
  EXPECT_GT(fnorm, 1.0);

  // Convergence within opt.iterations and populated d->solver statistics.
  EXPECT_GT(d->solver_niter[0], 0);
  EXPECT_LT(d->solver_niter[0], m->opt.iterations);
  EXPECT_GT(d->solver[0].nactive, 0);

  // Exact linear and angular momentum conservation of internal fluid forces.
  mjtNum sum_f[3] = {0, 0, 0}, sum_tau[3] = {0, 0, 0};
  for (int i = 0; i < m->flex_vertnum[0]; i++) {
    int b = m->flex_vertbodyid[i];
    int da = m->body_dofadr[b];
    const mjtNum* fi = d->qfrc_constraint + da;
    const mjtNum* xi = d->flexvert_xpos + 3 * i;
    mju_addTo3(sum_f, fi);
    mjtNum tau[3];
    mju_cross(tau, xi, fi);
    mju_addTo3(sum_tau, tau);
  }
  EXPECT_NEAR(mju_norm3(sum_f), 0.0, MjTol(1e-10, 1e-4));
  EXPECT_NEAR(mju_norm3(sum_tau), 0.0, MjTol(1e-10, 1e-4));

  // Exact primal force balance: M * qacc == qfrc_smooth + qfrc_constraint.
  std::vector<mjtNum> Ma(m->nv);
  mj_mulM(m.get(), d.get(), Ma.data(), d->qacc);
  for (int i = 0; i < m->nv; i++) {
    EXPECT_NEAR(Ma[i], d->qfrc_smooth[i] + d->qfrc_constraint[i],
                MjTol(1e-5, 1e-2));
  }

  // Exact inverse dynamics consistency (stateless fluid force reconstruction).
  mj_compareFwdInv(m.get(), d.get());
  EXPECT_LT(d->solver_fwdinv[0], MjTol(1e-10, 1e-3));
  EXPECT_LT(d->solver_fwdinv[1], MjTol(1e-5, 1e-2));

  // opt.iterations == 0 leaves qacc at qacc_smooth (with warmstart disabled),
  // reports 0 iterations, and keeps qfrc_constraint consistent with mj_inverse.
  m->opt.iterations = 0;
  m->opt.disableflags |= mjDSBL_WARMSTART;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->solver_niter[0], 0);
  for (int i = 0; i < m->nv; i++) {
    EXPECT_EQ(d->qacc[i], d->qacc_smooth[i]);
  }
  mj_compareFwdInv(m.get(), d.get());
  EXPECT_LT(d->solver_fwdinv[0], MjTol(1e-10, 1e-4));
  m->opt.iterations = 100;
  m->opt.disableflags &= ~mjDSBL_WARMSTART;

  // Unilateral check: sparse cloud (1.6x spacing) must receive zero tensile
  // fluid force.
  for (int i = 0; i < m->flex_vertnum[0]; i++) {
    int b = m->flex_vertbodyid[i];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    for (int c = 0; c < 3; c++) {
      d->qpos[qa + c] = 0.6 * m->body_pos[3 * b + c];
    }
  }
  mju_zero(d->qvel, m->nv);
  mj_forward(m.get(), d.get());
  EXPECT_EQ(mju_norm(d->qfrc_constraint, m->nv), 0.0);

  // Discrete + SPH viscosity + islands enabled + nefc == 0: exercises
  // effIslandBuild with zero efc rows and per-island metric matvec.
  m->flex_viscosity[0] = 0.05;
  for (int i = 0; i < m->flex_vertnum[0]; i++) {
    int b = m->flex_vertbodyid[i];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    int da = m->body_dofadr[b];
    for (int c = 0; c < 3; c++) {
      d->qpos[qa + c] = -0.2 * m->body_pos[3 * b + c];
      d->qvel[da + c] = (c == 0 ? 0.5 : -0.25) * (i % 3 - 1);
    }
  }
  mj_step(m.get(), d.get());
  EXPECT_EQ(d->nefc, 0);
  EXPECT_GT(d->nisland, 0);
  EXPECT_GT(d->solver_niter[0], 0);
  EXPECT_LT(d->solver_niter[0], m->opt.iterations);
  EXPECT_GT(mju_norm(d->qfrc_constraint, m->nv), 1.0);
  mj_forward(m.get(), d.get());
  mj_compareFwdInv(m.get(), d.get());
  EXPECT_LT(d->solver_fwdinv[0], MjTol(1e-10, 1e-4));
  EXPECT_LT(d->solver_fwdinv[1], MjTol(1e-5, 1e-2));
}

TEST_F(SolverTest, FluidPrimalSealedPistonAndDensityBound) {
  // 4x4x4 water column inside a sealed box compressed by a 2 kg rigid piston
  // with 25 N at dt = 5 ms under both implicitfast and discrete (+ SPH
  // viscosity). Verify tight volume preservation, SPH density bound,
  // convergence within opt.iterations, and exact contact+fluid mj_inverse.
  static constexpr char kPistonXml[] = R"(
  <mujoco>
    <size memory="50M"/>
    <option timestep="0.005" integrator="discrete" solver="Newton"
            iterations="100" gravity="0 0 -9.81"/>
    <worldbody>
      <geom name="floor" type="box" pos="0 0 -0.01" size="0.06 0.06 0.01" condim="1"/>
      <geom name="px" type="box" pos="0.051 0 0.1" size="0.01 0.06 0.1" condim="1"/>
      <geom name="nx" type="box" pos="-0.051 0 0.1" size="0.01 0.06 0.1" condim="1"/>
      <geom name="py" type="box" pos="0 0.051 0.1" size="0.06 0.01 0.1" condim="1"/>
      <geom name="ny" type="box" pos="0 -0.051 0.1" size="0.06 0.01 0.1" condim="1"/>
      <flexcomp name="water" type="grid" dim="0" count="4 4 4"
                spacing="0.02 0.02 0.02" pos="0 0 0.041" radius="0.01" mass="0.512">
        <contact selfcollide="none" condim="1" priority="1"/>
      </flexcomp>
      <body name="piston" pos="0 0 0.097">
        <joint name="pz" type="slide" axis="0 0 1"/>
        <geom type="box" size="0.0405 0.0405 0.015" mass="2.0" condim="1"/>
      </body>
    </worldbody>
    <actuator>
      <motor name="press" joint="pz" gear="1"/>
    </actuator>
  </mujoco>
  )";
  // Baseline without incompressibility collapses to a single sphere diameter
  // (~0.02 m).
  mjtNum collapsed_bottom = 0;
  {
    std::array<char, 1024> error;
    mjSpec* spec =
        mj_parseXMLString(kPistonXml, nullptr, error.data(), error.size());
    ASSERT_THAT(spec, NotNull()) << error.data();
    MjModelPtr m(mj_compile(spec, nullptr));
    mj_deleteSpec(spec);
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);
    int piston_bid = mj_name2id(m.get(), mjOBJ_BODY, "piston");
    for (int st = 0; st < 60; st++) {
      d->ctrl[0] = -25.0;
      mj_step(m.get(), d.get());
    }
    collapsed_bottom = d->xpos[3 * piston_bid + 2] - 0.015;
    EXPECT_LT(collapsed_bottom, 0.025);
  }

  for (int integ : {mjINT_IMPLICITFAST, mjINT_DISCRETE}) {
    std::array<char, 1024> error;
    mjSpec* spec =
        mj_parseXMLString(kPistonXml, nullptr, error.data(), error.size());
    ASSERT_THAT(spec, NotNull()) << error.data();
    spec->option.integrator = integ;
    mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "water"));
    ASSERT_THAT(flex, NotNull());
    flex->restdensity = 1000.0;
    if (integ == mjINT_DISCRETE) {
      flex->viscosity = 0.01;
    }
    MjModelPtr m(mj_compile(spec, nullptr));
    mj_deleteSpec(spec);
    ASSERT_THAT(m.get(), NotNull());
    MjDataPtr d = MakeData(m);

    int piston_bid = mj_name2id(m.get(), mjOBJ_BODY, "piston");
    ASSERT_GE(piston_bid, 0);

    for (int st = 0; st < 60; st++) {
      d->ctrl[0] = -25.0;
      mj_step(m.get(), d.get());
    }
    // Trapped incompressible fluid must support the 25 N + 2 kg piston well
    // above the collapsed monolayer baseline (~0.02 m); for a 4x4x4 box where
    // all particles touch walls without boundary volume compensation, the
    // equilibrium height is ~0.037 m.
    mjtNum piston_bottom = d->xpos[3 * piston_bid + 2] - 0.015;
    EXPECT_GT(piston_bottom, 0.033) << "integrator=" << integ;
    EXPECT_LT(piston_bottom, 0.045) << "integrator=" << integ;
    for (int i = 0; i < m->nv; i++) {
      EXPECT_TRUE(std::isfinite(d->qvel[i]));
    }

    // Check SPH rollout density bound: peak particle density stays within 10%
    // of restdensity even under 25 N + 2 kg squeeze.
    const int nvert = m->flex_vertnum[0];
    const mjtNum h = 4.0 * m->flex_radius[0];
    const mjtNum w_norm = 8.0 / (mjPI * h * h * h);
    mjtNum max_rho = 0;
    for (int i = 0; i < nvert; i++) {
      int bi = m->flex_vertbodyid[i];
      mjtNum rho_i = m->body_mass[bi] * w_norm;
      for (int j = 0; j < nvert; j++) {
        if (i == j) continue;
        mjtNum dif[3];
        mju_sub3(dif, d->flexvert_xpos + 3 * i, d->flexvert_xpos + 3 * j);
        mjtNum r = mju_norm3(dif);
        if (r < h) {
          mjtNum q = r / h;
          mjtNum w = q <= 0.5 ? (6 * (q * q * q - q * q) + 1)
                              : (2 * (1 - q) * (1 - q) * (1 - q));
          rho_i += m->body_mass[m->flex_vertbodyid[j]] * w_norm * w;
        }
      }
      if (rho_i > max_rho) max_rho = rho_i;
    }
    EXPECT_LT(max_rho, 1120.0) << "integrator=" << integ;

    // Verify contact + fluid force balance and inverse dynamics consistency.
    mj_forward(m.get(), d.get());
    EXPECT_GT(d->nefc, 0) << "integrator=" << integ;
    EXPECT_LE(d->solver_niter[0], m->opt.iterations) << "integrator=" << integ;
    mj_compareFwdInv(m.get(), d.get());
    EXPECT_LT(d->solver_fwdinv[0], MjTol(1e-9, 1e-3)) << "integrator=" << integ;
    EXPECT_LT(d->solver_fwdinv[1], MjTol(5e-2, 5e-1)) << "integrator=" << integ;
  }
}

TEST_F(SolverTest, FluidPrimalMultiFlexIslandsAndSleep) {
  // Two fluid flexes with different restdensities, one non-fluid dim=0 flex,
  // an independent rigid box on the floor (own island, solved by Newton), and
  // a sleeping fluid flex that stays asleep until woken.
  static constexpr char kMultiXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton" gravity="0 0 -9.81">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom name="floor" type="box" pos="0 0 -0.01" size="1 1 0.01" condim="1"/>
      <body name="box" pos="-0.5 0 0.019">
        <freejoint/>
        <geom type="box" size="0.02 0.02 0.02" mass="0.5" condim="1"/>
      </body>
      <flexcomp name="dry" type="grid" dim="0" count="2 2 1"
                spacing="0.02 0.02 0.02" pos="-0.25 0 0.03" radius="0.01" mass="0.032">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
      </flexcomp>
      <flexcomp name="light_fluid" type="grid" dim="0" count="2 2 2"
                spacing="0.02 0.02 0.02" pos="0 0 0.08" radius="0.01" mass="0.064">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
      </flexcomp>
      <flexcomp name="heavy_fluid" type="grid" dim="0" count="2 2 2"
                spacing="0.02 0.02 0.02" pos="0.3 0 0.08" radius="0.01" mass="0.128">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
      </flexcomp>
      <body name="s0" pos="0.6 0 0.05" gravcomp="1">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.002" diaginertia="1e-6 1e-6 1e-6"/>
      </body>
      <body name="s1" pos="0.61 0 0.05" gravcomp="1">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.002" diaginertia="1e-6 1e-6 1e-6"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="sleep_fluid" dim="0" radius="0.01"
            body="s0 s1" vertex="0 0 0  0 0 0" element="0 1">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
      </flex>
    </deformable>
  </mujoco>
  )";
  std::array<char, 1024> error;
  mjSpec* spec =
      mj_parseXMLString(kMultiXml, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();
  mjsFlex* light_fl =
      mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "light_fluid"));
  mjsFlex* heavy_fl =
      mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "heavy_fluid"));
  mjsFlex* sleep_fl =
      mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "sleep_fluid"));
  ASSERT_THAT(light_fl, NotNull());
  ASSERT_THAT(heavy_fl, NotNull());
  ASSERT_THAT(sleep_fl, NotNull());
  light_fl->restdensity = 500.0;
  heavy_fl->restdensity = 1000.0;
  sleep_fl->restdensity = 1000.0;

  MjModelPtr m(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);

  int box_bid = mj_name2id(m.get(), mjOBJ_BODY, "box");
  int dry_id = mj_name2id(m.get(), mjOBJ_FLEX, "dry");
  int light_id = mj_name2id(m.get(), mjOBJ_FLEX, "light_fluid");
  int heavy_id = mj_name2id(m.get(), mjOBJ_FLEX, "heavy_fluid");
  int sleep_id = mj_name2id(m.get(), mjOBJ_FLEX, "sleep_fluid");

  // Compress light_fluid and heavy_fluid by 20% around their centers so both
  // exceed their respective restdensities (500 and 1000).
  const mjtNum light_c[3] = {0.0, 0.0, 0.08};
  const mjtNum heavy_c[3] = {0.3, 0.0, 0.08};
  for (int k = 0; k < m->flex_vertnum[light_id]; k++) {
    int b = m->flex_vertbodyid[m->flex_vertadr[light_id] + k];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    for (int c = 0; c < 3; c++) {
      d->qpos[qa + c] = -0.2 * (m->body_pos[3 * b + c] - light_c[c]);
    }
  }
  for (int k = 0; k < m->flex_vertnum[heavy_id]; k++) {
    int b = m->flex_vertbodyid[m->flex_vertadr[heavy_id] + k];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    for (int c = 0; c < 3; c++) {
      d->qpos[qa + c] = -0.2 * (m->body_pos[3 * b + c] - heavy_c[c]);
    }
  }

  // Run one forward step: box, light_fluid, heavy_fluid, and sleep_fluid live
  // in separate islands; box island must run Newton (dense/Cholesky nnz > nJ)
  // while fluid islands run CG and dry non-fluid flex gets zero fluid force.
  mj_forward(m.get(), d.get());
  ASSERT_GE(d->nisland, 3);
  int box_isl = d->tree_island[m->body_treeid[box_bid]];
  int light_isl =
      d->tree_island
          [m->body_treeid[m->flex_vertbodyid[m->flex_vertadr[light_id]]]];
  int heavy_isl =
      d->tree_island
          [m->body_treeid[m->flex_vertbodyid[m->flex_vertadr[heavy_id]]]];
  ASSERT_GE(box_isl, 0);
  ASSERT_GE(light_isl, 0);
  ASSERT_GE(heavy_isl, 0);
  EXPECT_NE(box_isl, light_isl);
  EXPECT_NE(box_isl, heavy_isl);
  EXPECT_NE(light_isl, heavy_isl);
  // Box island solved by Newton reports Cholesky factor nnz > 0.
  EXPECT_GT(d->solver_nnz[box_isl], 0);
  // Fluid-only islands solved by CG report 0 Jacobian nnz (no efc rows) and
  // non-zero constraint force; heavier fluid has ~2x force norm.
  EXPECT_EQ(d->solver_nnz[light_isl], 0);
  EXPECT_EQ(d->solver_nnz[heavy_isl], 0);
  mjtNum dry_f = 0, light_f = 0, heavy_f = 0;
  for (int k = 0; k < m->flex_vertnum[dry_id]; k++) {
    int da = m->body_dofadr[m->flex_vertbodyid[m->flex_vertadr[dry_id] + k]];
    dry_f += mju_norm3(d->qfrc_constraint + da);
  }
  for (int k = 0; k < m->flex_vertnum[light_id]; k++) {
    int da = m->body_dofadr[m->flex_vertbodyid[m->flex_vertadr[light_id] + k]];
    light_f += mju_norm3(d->qfrc_constraint + da);
  }
  for (int k = 0; k < m->flex_vertnum[heavy_id]; k++) {
    int da = m->body_dofadr[m->flex_vertbodyid[m->flex_vertadr[heavy_id] + k]];
    heavy_f += mju_norm3(d->qfrc_constraint + da);
  }
  EXPECT_EQ(dry_f, 0.0);
  EXPECT_GT(light_f, 0.1);
  EXPECT_GT(heavy_f, 1.5 * light_f);

  // Let sleep_fluid settle to sleep, lower its restdensity below current rho,
  // verify it stays asleep with zero force, then wake via applied force.
  int s0_tree = m->body_treeid[m->flex_vertbodyid[m->flex_vertadr[sleep_id]]];
  int s1_tree =
      m->body_treeid[m->flex_vertbodyid[m->flex_vertadr[sleep_id] + 1]];
  for (int st = 0; st < 30; st++) {
    mj_step(m.get(), d.get());
    if (d->tree_asleep[s0_tree] >= 0 && d->tree_asleep[s1_tree] >= 0) break;
  }
  ASSERT_GE(d->tree_asleep[s0_tree], 0);
  ASSERT_GE(d->tree_asleep[s1_tree], 0);

  m->flex_restdensity[sleep_id] = 100.0;
  mj_forward(m.get(), d.get());
  int s0_da = m->body_dofadr[m->flex_vertbodyid[m->flex_vertadr[sleep_id]]];
  EXPECT_EQ(mju_norm3(d->qfrc_constraint + s0_da), 0.0);

  // Perturb s0 with an applied force: wakes both particles of sleep_fluid and
  // activates fluid repulsion.
  d->qfrc_applied[s0_da] = 1.0;
  mj_step(m.get(), d.get());
  EXPECT_LT(d->tree_asleep[s0_tree], 0);
  EXPECT_LT(d->tree_asleep[s1_tree], 0);
  EXPECT_GT(mju_norm3(d->qfrc_constraint + s0_da), 0.0);
}

TEST_F(SolverTest, FluidPrimalAssembledJParity) {
  // Verify exact algebraic equivalence between the matrix-free SPH pressure
  // rows and an explicitly assembled unilateral constraint (J, aref, D) solved
  // by dense active-set Newton, on a 3D cloud where the solve both activates an
  // initially inactive row and deactivates an initially active row.
  static constexpr char kCloudXml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 0" integrator="discrete"
            solver="CG" iterations="300" tolerance="1e-15" ls_tolerance="1e-12">
      <flag warmstart="disable"/>
    </option>
    <worldbody>
      <flexcomp name="water" type="grid" dim="0" count="4 1 1"
                spacing="0.02 0.02 0.02" radius="0.01" mass="0.032">
        <contact contype="0" conaffinity="0" selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  mjSpec* spec =
      mj_parseXMLString(kCloudXml, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();
  mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "water"));
  ASSERT_THAT(flex, NotNull());
  flex->restdensity = 466.0;
  MjModelPtr m(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);

  // Place 4 particles in 3D with p0-p1 compressed (r01=0.012), p1-p2 at 0.021,
  // and p2-p3 at 0.020: at qacc_smooth=0, p0 (rho~518) and p1 (rho~581) are
  // active while p2 (rho~465.98) is inactive. Strong repulsion at p1 pushes p0
  // outward (deactivating p0) and drives p1 into p2 (activating p2).
  const int nvert = m->flex_vertnum[0];
  const int nv = m->nv;
  const mjtNum pos[4][3] = {
      {0.000, 0.000, 0.000},
      {0.012, 0.001, -0.001},
      {0.033, -0.001, 0.001},
      {0.053, 0.001, 0.000},
  };
  for (int i = 0; i < nvert; i++) {
    int b = m->flex_vertbodyid[i];
    int qa = m->jnt_qposadr[m->body_jntadr[b]];
    for (int c = 0; c < 3; c++) {
      d->qpos[qa + c] = pos[i][c] - m->body_pos[3 * b + c];
    }
  }
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nefc, 0);
  ASSERT_GT(d->solver_niter[0], 0);
  ASSERT_LT(d->solver_niter[0], m->opt.iterations);

  // Explicitly assemble J = -G (nvert x nv), aref (nvert), and D (nvert)
  // directly from the 3D cubic-spline SPH kernel.
  const mjtNum dt = m->opt.timestep;
  const mjtNum h = 4.0 * m->flex_radius[0];
  const mjtNum w_norm = 8.0 / (mjPI * h * h * h);
  const mjtNum dw_norm = 48.0 / (mjPI * h * h * h * h);
  const mjtNum h8 = (h * h * h * h) * (h * h * h * h);
  const mjtNum rho0 = m->flex_restdensity[0];
  const mjtNum gamma = 10.0;

  std::vector<mjtNum> mass(nvert), inv_m(nvert);
  mjtNum mref = 0;
  for (int i = 0; i < nvert; i++) {
    int b = m->flex_vertbodyid[i];
    mass[i] = m->body_mass[b];
    inv_m[i] = 1.0 / mass[i];
    if (mass[i] > mref) mref = mass[i];
  }
  const mjtNum A_floor = 1e-5 * mref / h8;

  std::vector<mjtNum> J(nvert * nv, 0.0);
  std::vector<mjtNum> D(nvert, 0.0);
  std::vector<mjtNum> aref(nvert, 0.0);
  for (int i = 0; i < nvert; i++) {
    const mjtNum* xi = d->flexvert_xpos + 3 * i;
    int dai = m->body_dofadr[m->flex_vertbodyid[i]];
    mjtNum rho_i = mass[i] * w_norm;
    for (int j = 0; j < nvert; j++) {
      if (i == j) continue;
      mjtNum dif[3];
      mju_sub3(dif, xi, d->flexvert_xpos + 3 * j);
      mjtNum r = mju_norm3(dif);
      if (r >= h) continue;
      mjtNum q = r / h;
      mjtNum w = q <= 0.5 ? (6 * (q * q * q - q * q) + 1)
                          : (2 * (1 - q) * (1 - q) * (1 - q));
      rho_i += mass[j] * w_norm * w;
      if (r > mjMINVAL) {
        mjtNum g_tilde = q <= 0.5 ? q * (2 - 3 * q) : (1 - q) * (1 - q);
        mjtNum dw = dw_norm * g_tilde / r;
        int daj = m->body_dofadr[m->flex_vertbodyid[j]];
        for (int c = 0; c < 3; c++) {
          mjtNum gwc = mass[j] * dw * dif[c];
          J[i * nv + dai + c] += gwc;
          J[i * nv + daj + c] -= gwc;
        }
      }
    }
    mjtNum Ai = 0;
    for (int k = 0; k < nvert; k++) {
      int dak = m->body_dofadr[m->flex_vertbodyid[k]];
      for (int c = 0; c < 3; c++) {
        mjtNum v = J[i * nv + dak + c];
        Ai += inv_m[k] * v * v;
      }
    }
    if (Ai > A_floor) {
      D[i] = gamma / Ai;
      mjtNum Jv = 0;
      for (int k = 0; k < nv; k++) Jv += J[i * nv + k] * d->qvel[k];
      aref[i] = (rho_i - rho0) / (dt * dt) - Jv / dt;
    }
  }

  // Verify the solve both activated an initially inactive row and deactivated
  // an initially active row between qacc_smooth and the solution qacc.
  auto eval_jar = [&](const mjtNum* a, std::vector<mjtNum>* out) {
    out->assign(nvert, 0.0);
    for (int i = 0; i < nvert; i++) {
      if (D[i] <= 0) continue;
      mjtNum s = -aref[i];
      for (int k = 0; k < nv; k++) s += J[i * nv + k] * a[k];
      (*out)[i] = s;
    }
  };
  std::vector<mjtNum> jar0, jar_sol;
  eval_jar(d->qacc_smooth, &jar0);
  eval_jar(d->qacc, &jar_sol);
  int n_activated = 0, n_deactivated = 0;
  for (int i = 0; i < nvert; i++) {
    if (D[i] <= 0) continue;
    if (jar0[i] >= 0 && jar_sol[i] < 0) n_activated++;
    if (jar0[i] < 0 && jar_sol[i] >= 0) n_deactivated++;
  }
  EXPECT_GT(n_activated, 0);
  EXPECT_GT(n_deactivated, 0);

  // Evaluate qfrc_at_qacc = J^T f from the independently assembled (J, aref, D)
  // and verify both exact operator identity and KKT first-order optimality
  // M * (qacc - qacc_smooth) == qfrc_at_qacc (which uniquely determines qacc
  // since the objective is strictly convex).
  std::vector<mjtNum> qfrc_at_qacc(nv, 0.0);
  for (int i = 0; i < nvert; i++) {
    if (D[i] <= 0) continue;
    mjtNum x_sol = -aref[i];
    for (int k = 0; k < nv; k++) {
      x_sol += J[i * nv + k] * d->qacc[k];
    }
    if (x_sol < 0) {
      mjtNum fi = -D[i] * x_sol;
      for (int k = 0; k < nv; k++) qfrc_at_qacc[k] += J[i * nv + k] * fi;
    }
  }
  const mjtNum kkt_rtol = MjTol(1e-9, 1e-3);
  for (int i = 0; i < nvert; i++) {
    int da = m->body_dofadr[m->flex_vertbodyid[i]];
    for (int c = 0; c < 3; c++) {
      int k = da + c;
      EXPECT_NEAR(d->qfrc_constraint[k], qfrc_at_qacc[k], MjTol(1e-11, 1e-4))
          << "operator dof=" << k;
      mjtNum m_dqacc = mass[i] * (d->qacc[k] - d->qacc_smooth[k]);
      EXPECT_NEAR(m_dqacc, qfrc_at_qacc[k],
                  kkt_rtol * (1.0 + std::abs(qfrc_at_qacc[k])))
          << "kkt dof=" << k;
    }
  }
}

TEST_F(SolverTest, FluidPrimalDiluteTwoParticlesNoBraking) {
  // Two dilute particles approaching at 1 m/s in vacuum (d = 36 mm, r = 10 mm,
  // h = 40 mm, rho ~ 319 kg/m^3 < 1000 kg/m^3): clamping only the predicted
  // density error lets them close unimpeded instead of braking to u / (1+2*g).
  static constexpr char kPairXml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 0" integrator="discrete"
            solver="CG" iterations="100" tolerance="1e-12">
      <flag warmstart="disable"/>
    </option>
    <worldbody>
      <flexcomp name="pair" type="grid" dim="0" count="2 1 1"
                spacing="0.036 0.036 0.036" radius="0.01" mass="0.016">
        <contact contype="0" conaffinity="0" selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  mjSpec* spec =
      mj_parseXMLString(kPairXml, nullptr, error.data(), error.size());
  ASSERT_THAT(spec, NotNull()) << error.data();
  mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "pair"));
  ASSERT_THAT(flex, NotNull());
  flex->restdensity = 1000.0;
  MjModelPtr m(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(m.get(), NotNull());
  MjDataPtr d = MakeData(m);

  int b0 = m->flex_vertbodyid[0];
  int b1 = m->flex_vertbodyid[1];
  int da0 = m->body_dofadr[b0];
  int da1 = m->body_dofadr[b1];
  d->qvel[da0] = 0.5;
  d->qvel[da1] = -0.5;

  // Step 1: predicted density (~320 kg/m^3 at 36 mm) stays below restdensity
  // (1000), so pressure force is zero and closing speed remains 1.0 m/s.
  mj_step(m.get(), d.get());
  EXPECT_EQ(mju_norm(d->qfrc_constraint, m->nv), 0.0);
  EXPECT_NEAR(d->qvel[da0] - d->qvel[da1], 1.0, MjTol(1e-12, 1e-6));

  // After 8 steps total (16 ms), refresh flexvert_xpos via mj_forward and
  // verify the particles close the full 16 mm surface gap (center distance
  // 20 mm) rather than stalling at 0.1 mm.
  for (int st = 1; st < 8; st++) {
    mj_step(m.get(), d.get());
  }
  mj_forward(m.get(), d.get());
  mjtNum dist = mju_abs(d->flexvert_xpos[3 * 1 + 0] - d->flexvert_xpos[0]);
  EXPECT_NEAR(dist, 0.020, MjTol(1e-12, 1e-6));
}

}  // namespace
}  // namespace mujoco
