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

// Tests for engine/engine_inverse.c.

#include "src/engine/engine_inverse.h"

#include <string>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::NotNull;
using InverseTest = MujocoTest;

const int kSteps = 70;
static const char* const kModelPath = "testdata/model.xml";

// test standard continuous-time inverse dynamics
TEST_F(InverseTest, ForwardInverseMatch) {
  const std::string xml_path = GetTestDataFilePath(kModelPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjData* data = mj_makeData(model);

  // set small tolerance and enough iterations for all solvers to converge
  model->opt.iterations = 500;
  model->opt.tolerance = 0;

  // solver names for diagnostics
  const char* solver_name[] = {"PGS", "CG", "Newton"};

  for (int diagexact = 0; diagexact < 2; diagexact++) {
    if (diagexact) {
      model->opt.enableflags |= mjENBL_DIAGEXACT;
    } else {
      model->opt.enableflags &= ~mjENBL_DIAGEXACT;
    }

    for (mjtSolver solver : {mjSOL_PGS, mjSOL_CG, mjSOL_NEWTON}) {
      model->opt.solver = solver;
      mj_resetData(model, data);

      // simulate, call mj_forward
      for (int i = 0; i < kSteps; ++i) {
        mj_step(model, data);
      }
      mj_forward(model, data);

      // call built-in testing function
      mj_compareFwdInv(model, data);

      // per-solver tolerances
      mjtNum epsilon;
      switch (solver) {
        case mjSOL_PGS:
          epsilon = MjTol(1e-6, 1e-2);
          break;
        case mjSOL_CG:
          epsilon = MjTol(1e-9, 1e-1);
          break;
        case mjSOL_NEWTON:
          epsilon = MjTol(1e-10, 3e-2);
          break;
      }
      EXPECT_LT(data->solver_fwdinv[0], epsilon)
          << solver_name[solver] << " diagexact=" << diagexact;
      EXPECT_LT(data->solver_fwdinv[1], epsilon)
          << solver_name[solver] << " diagexact=" << diagexact;
    }
  }

  mj_deleteData(data);
  mj_deleteModel(model);
}

// test discrete-time inverse dynamics
TEST_F(InverseTest, DiscreteInverseMatch) {
  // load and allocate
  const std::string xml_path = GetTestDataFilePath(kModelPath);
  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  int nv = model->nv;
  mjData* data = mj_makeData(model);
  int nstate = mj_stateSize(model, mjSTATE_INTEGRATION);
  mjtNum* state = (mjtNum*)mju_malloc(nstate * sizeof(mjtNum));
  mjtNum* qvel_next = (mjtNum*)mju_malloc(nv * sizeof(mjtNum));
  mjtNum* qacc_fd = (mjtNum*)mju_malloc(nv * sizeof(mjtNum));

  for (auto integrator :
       {mjINT_EULER, mjINT_IMPLICIT, mjINT_IMPLICITFAST, mjINT_DISCRETE}) {
    model->opt.integrator = integrator;
    for (bool invdiscrete : {false, true}) {
      // set/unset mjENBL_INVDISCRETE flag (affects both forward and inverse)
      if (invdiscrete) {
        model->opt.enableflags |= mjENBL_INVDISCRETE;
      } else {
        model->opt.enableflags &= ~mjENBL_INVDISCRETE;
      }

      // simulate
      mj_resetData(model, data);
      for (int i = 0; i < kSteps; ++i) {
        mj_step(model, data);
      }

      // save state
      mj_getState(model, data, state, mjSTATE_INTEGRATION);

      // call step, save new qvel
      mj_step(model, data);
      mju_copy(qvel_next, data->qvel, nv);

      // reset the state, compute discrete-time (finite-differenced) qacc
      mj_setState(model, data, state, mjSTATE_INTEGRATION);
      mju_sub(qacc_fd, qvel_next, data->qvel, nv);
      mju_scl(qacc_fd, qacc_fd, 1 / model->opt.timestep, nv);

      // call mj_forward, overwrite qacc with qacc_fd
      mj_forward(model, data);
      mju_copy(data->qacc, qacc_fd, nv);

      // call built-in testing function
      mj_compareFwdInv(model, data);

      // under the discrete integrator qacc is natively the step map and the
      // inverse consumes it directly: invdiscrete is implied and has no effect;
      // the roundtrip through the effective metric accumulates more roundoff
      if (invdiscrete || integrator == mjINT_DISCRETE) {
        mjtNum epsilon = integrator == mjINT_DISCRETE ? MjTol(1e-8, 0.05)
                                                      : MjTol(1e-9, 0.05);
        EXPECT_LT(data->solver_fwdinv[0], epsilon);
        EXPECT_LT(data->solver_fwdinv[1], epsilon);
      } else {
        EXPECT_GT(data->solver_fwdinv[0], 1.0);
        EXPECT_GT(data->solver_fwdinv[1], 1.0);
      }
    }
  }

  // deallocate
  mju_free(qacc_fd);
  mju_free(qvel_next);
  mju_free(state);
  mj_deleteData(data);
  mj_deleteModel(model);
}

// discrete-time inverse dynamics for a spinning free body under implicitfast:
// exercises the local unsymmetric block (bias derivative) in discreteAcc
TEST_F(InverseTest, DiscreteInverseFreeBody) {
  // spinning box resting on a plane: standalone free body with active contacts
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast" timestep="0.002">
      <flag invdiscrete="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .1" friction="0.2"/>
      <body pos="0 0 .1">
        <joint type="free" damping="0.01"/>
        <geom type="box" size=".2 .15 .1" mass="2" pos=".02 -.01 .03" friction="0.2"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  int nv = m->nv;

  // spin about the vertical, small tumble components
  mj_resetData(m, d);
  d->qvel[3] = 0.5;
  d->qvel[4] = -0.3;
  d->qvel[5] = 20;

  // settle into persistent contact while still spinning
  for (int i = 0; i < kSteps; i++) {
    mj_step(m, d);
  }

  // save state, step, compute finite-differenced acceleration
  int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
  std::vector<mjtNum> state(nstate), qvel_next(nv), qacc_fd(nv);
  mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
  mj_step(m, d);
  mju_copy(qvel_next.data(), d->qvel, nv);
  mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
  mju_sub(qacc_fd.data(), qvel_next.data(), d->qvel, nv);
  mju_scl(qacc_fd.data(), qacc_fd.data(), 1 / m->opt.timestep, nv);

  // forward, overwrite qacc with finite-differenced acceleration, compare
  mj_forward(m, d);
  ASSERT_GT(d->ncon, 0) << "body should be in contact";
  ASSERT_GT(mju_abs(d->qvel[5]), 1) << "body should still be spinning";
  mju_copy(d->qacc, qacc_fd.data(), nv);
  mj_compareFwdInv(m, d);

  // measured residuals: ~6e-12 double, ~1.5e-2 single (float solver
  // convergence)
  mjtNum epsilon = MjTol(5e-7, 0.05);
  EXPECT_LT(d->solver_fwdinv[0], epsilon);
  EXPECT_LT(d->solver_fwdinv[1], epsilon);
}

// forward/inverse consistency for a free joint with stiffness and damping in
// the metric: covers the diagonal classes on free-joint dofs and the local
// gyroscopic treatment (discreteGyro) together with its inverse mirror
TEST_F(InverseTest, DiscreteFreeJointInverseConsistency) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.005"/>
    <worldbody>
      <geom type="plane" size="2 2 .1"/>
      <body pos="0 0 .5">
        <joint type="free" stiffness="30" damping="2"/>
        <geom type="box" size=".2 .15 .1" mass="2" pos=".02 -.01 .03"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  int nv = m->nv;

  // phase 1, in flight: tumbling spin, no constraints. The local gyroscopic
  // treatment is active (discreteGyro) and mj_inverse mirrors it: the
  // trajectory is passive, so the recovered applied force must vanish
  mj_resetData(m, d);
  d->qvel[0] = 0.3;
  d->qvel[2] = -0.2;
  d->qvel[3] = 0.5;
  d->qvel[4] = -0.3;
  d->qvel[5] = 8;
  for (int i = 0; i < 20; i++) {
    mj_step(m, d);
  }
  mj_forward(m, d);
  ASSERT_EQ(d->ncon, 0);
  mj_inverse(m, d);
  // measured: 3.6e-15 double, 1.9e-6 single
  mjtNum scale = 1 + mju_norm(d->qfrc_passive, nv);
  EXPECT_LT(mju_norm(d->qfrc_inverse, nv), MjTol(5e-14, 5e-6) * scale);

  // phase 2, resting on the floor: force-carrying contact plus the free-joint
  // metric
  for (int i = 0; i < 400; i++) {
    mj_step(m, d);
  }
  mj_forward(m, d);
  ASSERT_GT(d->ncon, 0);
  ASSERT_GT(mju_norm(d->efc_force, d->nefc), 1);
  mj_compareFwdInv(m, d);

  // measured residuals: 3.6e-8 double (solver convergence), 1.5e-7 single
  mjtNum epsilon = MjTol(5e-7, 2e-6);
  EXPECT_LT(d->solver_fwdinv[0], epsilon);
  EXPECT_LT(d->solver_fwdinv[1], epsilon);
}

// discrete inverse dynamics must not overwrite the forward factorizations
TEST_F(InverseTest, CompareFwdInvPreservesFactoredMass) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" integrator="implicit">
      <flag invdiscrete="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 1">
        <joint name="j1" type="hinge" axis="1 0 0" damping="0.5"/>
        <geom type="capsule" size="0.05 0.2" mass="1"/>
        <body pos="0 0.2 0">
          <joint name="j2" type="hinge" axis="1 0 0" damping="0.5"/>
          <geom type="capsule" size="0.05 0.2" mass="1"/>
        </body>
      </body>
    </worldbody>
    <equality>
      <joint joint1="j1" joint2="j2" polycoef="0 1 0 0 0"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  d->qvel[0] = 1.0;

  // implicit: factored qLU
  mj_step(m, d);
  ASSERT_GT(d->nefc, 0);
  std::vector<mjtNum> qLU(d->qLU, d->qLU + m->nD);
  mj_compareFwdInv(m, d);
  for (int i = 0; i < m->nD; i++) {
    EXPECT_EQ(d->qLU[i], qLU[i]) << "qLU[" << i << "]";
  }

  // implicitfast: factored qH
  m->opt.integrator = mjINT_IMPLICITFAST;
  mj_step(m, d);
  ASSERT_GT(d->nefc, 0);
  std::vector<mjtNum> qH(d->qH, d->qH + m->nC);
  mj_compareFwdInv(m, d);
  for (int i = 0; i < m->nC; i++) {
    EXPECT_EQ(d->qH[i], qH[i]) << "qH[" << i << "]";
  }
}

// with damping disabled, Euler integrates without the implicit damping term, so
// discrete inverse dynamics must not add it either
TEST_F(InverseTest, DiscreteInverseEulerDamperDisabled) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="Euler" timestep="0.01">
      <flag invdiscrete="enable" damper="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="slide" type="slide" damping="5"/>
        <geom type="sphere" size="0.1" mass="1"/>
      </body>
    </worldbody>
    <equality>
      <joint joint1="slide"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  int nv = m->nv;

  d->qvel[0] = 1.0;
  d->qfrc_applied[0] = 3.0;

  // finite-differenced discrete acceleration of one step
  int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
  std::vector<mjtNum> state(nstate), qvel_next(nv), qacc_fd(nv);
  mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
  mj_step(m, d);
  mju_copy(qvel_next.data(), d->qvel, nv);
  mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
  mju_sub(qacc_fd.data(), qvel_next.data(), d->qvel, nv);
  mju_scl(qacc_fd.data(), qacc_fd.data(), 1 / m->opt.timestep, nv);

  mj_forward(m, d);
  ASSERT_GT(d->nefc, 0);
  mju_copy(d->qacc, qacc_fd.data(), nv);
  mj_compareFwdInv(m, d);

  mjtNum epsilon = MjTol(1e-9, 1e-4);
  EXPECT_LT(d->solver_fwdinv[0], epsilon);
  EXPECT_LT(d->solver_fwdinv[1], epsilon);
}

// discrete inverse dynamics self-consistency guard for cross-branch terms,
// plus check that inverse qDeriv retains only joint damping
TEST_F(InverseTest, DiscreteInverseCrossBranchTendonAndActuator) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option>
      <flag invdiscrete="enable"/>
    </option>
    <worldbody>
      <body pos="0 0 1">
        <joint name="j0" type="slide" axis="0 0 1" damping="1"/>
        <geom size=".05" mass="1"/>
        <site name="s0"/>
      </body>
      <body pos="0.3 0 1.2">
        <joint name="j1" type="slide" axis="0 0 1" damping="2"/>
        <geom size=".05" mass="1"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="ts" stiffness="50" damping="15" springlength="0 0.1">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <fixed name="tf" damping="10">
        <joint joint="j0" coef="0.5"/>
        <joint joint="j1" coef="0.5"/>
      </fixed>
    </tendon>
    <equality>
      <joint joint1="j0"/>
    </equality>
    <actuator>
      <general tendon="tf" biastype="affine" biasprm="0 -20 -8"/>
      <general site="s0" refsite="s1" gear="0 0 1 0 0 0"
               biastype="affine" biasprm="0 0 -6"/>
    </actuator>
  </mujoco>
  )";

  for (mjtIntegrator integ : {mjINT_IMPLICIT, mjINT_IMPLICITFAST}) {
    char error[1024] = "";
    MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    mjModel* m = model.get();
    m->opt.integrator = integ;
    MjDataPtr data = MakeData(model);
    mjData* d = data.get();
    int nv = m->nv;
    d->qvel[0] = 0.7;
    d->qvel[1] = -0.3;
    d->qfrc_applied[0] = 1.5;

    int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
    std::vector<mjtNum> state(nstate), qvel_next(nv), qacc_fd(nv);
    mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
    mj_step(m, d);
    mju_copy(qvel_next.data(), d->qvel, nv);
    mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
    mju_sub(qacc_fd.data(), qvel_next.data(), d->qvel, nv);
    mju_scl(qacc_fd.data(), qacc_fd.data(), 1 / m->opt.timestep, nv);

    mj_forward(m, d);
    ASSERT_GT(d->nefc, 0);
    mju_copy(d->qacc, qacc_fd.data(), nv);
    mj_compareFwdInv(m, d);
    mjtNum tol = MjTol(1e-9, 5e-4);
    EXPECT_LT(d->solver_fwdinv[0], tol);
    EXPECT_LT(d->solver_fwdinv[1], tol);

    // fwdinv passes regardless of whether cross-branch terms are in qDeriv;
    // verify discreteAcc used only joint damping [-1, -2]
    EXPECT_NEAR(d->qDeriv[m->D_rowadr[0] + m->D_diag[0]], -1, tol);
    EXPECT_NEAR(d->qDeriv[m->D_rowadr[1] + m->D_diag[1]], -2, tol);
  }
}

// forward/inverse dynamics consistency with active capstan friction rows
TEST_F(InverseTest, CapstanForwardInverseMatch) {
  auto make_xml = [](int nbends, const char* tref) {
    std::string body_sites, wrap_sites;
    for (int k = 0; k < nbends; k++) {
      std::string s = "peg" + std::to_string(k);
      std::string pos = std::to_string(0.25 * (k + 1)) +
                        (k % 2 == 0 ? " 0.35 0" : " -0.15 0");
      if (nbends > 1 && k == 1) {
        body_sites += "      <body pos=\"" + pos +
                      "\">\n        <joint type=\"slide\" axis=\"1 0 0\" "
                      "damping=\"0.3\"/>\n        <geom size=\"0.05\" "
                      "mass=\"0.5\"/>\n        <site name=\"" +
                      s + "\"/>\n      </body>\n";
      } else {
        body_sites += "      <site name=\"" + s + "\" pos=\"" + pos + "\"/>\n";
      }
      wrap_sites += "        <site site=\"" + s + "\" capstan=\"0.6\"/>\n";
    }
    return std::string(R"(<mujoco>
    <option timestep="0.005" iterations="500" tolerance="0"/>
    <worldbody>
      <body pos="0 0 0">
        <joint type="slide" axis="1 0 0" damping="0.5"/>
        <geom size="0.05" mass="1"/>
        <site name="s0"/>
      </body>
)") + body_sites +
           "      <body pos=\"" + std::to_string(0.25 * (nbends + 1)) +
           R"( 0 0">
        <joint type="slide" axis="1 0 0" damping="0.5"/>
        <geom size="0.05" mass="1"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" stiffness="20" damping="1" springlength="0.2"
               tensionref=")" +
           tref + "\">\n        <site site=\"s0\"/>\n" + wrap_sites +
           R"(        <site site="s1"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="t"/>
    </actuator>
  </mujoco>)";
  };

  for (int nbends : {1, 3}) {
    for (const char* tref : {"first", "last", "mean"}) {
      char error[1024] = "";
      MjModelPtr model = LoadModelFromString(make_xml(nbends, tref).c_str(),
                                             error, sizeof(error));
      ASSERT_THAT(model.get(), NotNull()) << error;
      MjDataPtr data = MakeData(model);
      mjModel* m = model.get();
      mjData* d = data.get();
      int nv = m->nv;
      std::vector<mjtNum> state(mj_stateSize(m, mjSTATE_INTEGRATION));
      std::vector<mjtNum> qvel_next(nv), qacc_fd(nv), qfrc_con_fwd(nv),
          qforce_fwd(nv), dif(nv);

      for (auto [integ, invdisc] : {std::pair{mjINT_IMPLICITFAST, false},
                                    std::pair{mjINT_IMPLICITFAST, true},
                                    std::pair{mjINT_DISCRETE, true}}) {
        m->opt.integrator = integ;
        m->opt.enableflags = invdisc
                                 ? (m->opt.enableflags | mjENBL_INVDISCRETE)
                                 : (m->opt.enableflags & ~mjENBL_INVDISCRETE);
        for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG}) {
          m->opt.solver = solver;
          for (bool slipping : {false, true}) {
            mj_resetData(m, d);
            d->ctrl[0] = -10.0;
            if (slipping) {
              d->qvel[0] = d->qvel[nv - 1] = -2.0;
              d->qfrc_applied[0] = -250.0;
              d->qfrc_applied[nv - 1] = -10.0;
            } else {
              d->qfrc_applied[0] = -18.0;
              d->qfrc_applied[nv - 1] = 16.0;
            }
            for (int step = 0; step < 5; step++) mj_step(m, d);
            if (invdisc) {
              mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
              mj_step(m, d);
              mju_copy(qvel_next.data(), d->qvel, nv);
              mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
              mju_sub(qacc_fd.data(), qvel_next.data(), d->qvel, nv);
              mju_scl(qacc_fd.data(), qacc_fd.data(), 1 / m->opt.timestep, nv);
            }
            mj_forward(m, d);
            int efc0 = d->ne;
            ASSERT_EQ(d->nf, nbends);
            ASSERT_GT(d->ten_tref[0], 1.0);
            ASSERT_GT(mju_norm(d->efc_force, d->nefc), 1e-2);

            mjtNum T = d->ten_tref[0], max_ratio = 0;
            for (int k = 0; k < nbends; k++) {
              T -= d->cap_weight[d->efc_id[efc0 + k]] * d->efc_force[efc0 + k];
            }
            for (int k = 0; k < nbends; k++) {
              int c = d->efc_id[efc0 + k];
              mjtNum Tnext = T + d->efc_force[efc0 + k];
              ASSERT_GT(T, 0);
              ASSERT_GT(Tnext, 0);
              max_ratio = mju_max(max_ratio,
                                  mju_abs(mju_log(Tnext / T)) / d->cap_beta[c]);
              T = Tnext;
            }
            EXPECT_TRUE(slipping ? max_ratio > 0.999 : max_ratio < 0.9);

            mjtNum tref_fwd = d->ten_tref[0];
            mju_copy(qfrc_con_fwd.data(), d->qfrc_constraint, nv);
            mju_add(qforce_fwd.data(), d->qfrc_applied, d->qfrc_actuator, nv);
            if (invdisc) mju_copy(d->qacc, qacc_fd.data(), nv);

            mj_compareFwdInv(m, d);
            mjtNum tol = MjTol(1e-7, 5e-2);
            EXPECT_LT(d->solver_fwdinv[0], tol);
            EXPECT_LT(d->solver_fwdinv[1], tol);

            d->ten_tref[0] = -1;
            mj_inverse(m, d);
            EXPECT_EQ(d->ten_tref[0], tref_fwd);
            mju_sub(dif.data(), qfrc_con_fwd.data(), d->qfrc_constraint, nv);
            EXPECT_LT(mju_norm(dif.data(), nv), tol);
            mju_sub(dif.data(), qforce_fwd.data(), d->qfrc_inverse, nv);
            EXPECT_LT(mju_norm(dif.data(), nv), tol);
          }
        }
      }
    }
  }
}

// mj_inverse reads actuator_force as given (not ctrl) and excludes disabled
// actuation flags and actuator groups even with stale actuator_force.
TEST_F(InverseTest, CapstanInverseActuatorForceAndDisable) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body pos="-1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1"/>
        <site name="s0"/>
      </body>
      <site name="peg" pos="0 0 1"/>
      <site name="s1" pos="1 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="t">
        <site site="s0"/>
        <site site="peg" capstan="0.4"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    <actuator>
      <motor name="m0" tendon="t" group="0"/>
      <motor name="m1" tendon="t" group="1"/>
    </actuator>
  </mujoco>)";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  const mjtNum tol = MjTol(1e-12, 1e-5);

  d->ctrl[0] = -20;
  d->ctrl[1] = -30;
  d->qvel[0] = 0.5;
  mj_forward(m, d);
  ASSERT_NEAR(d->ten_tref[0], 50, tol);
  const mjtNum qacc = d->qacc[0], qfrc_con = d->qfrc_constraint[0];
  ASSERT_GT(mju_abs(qfrc_con), 1);

  // fresh data without mj_fwdActuation yields zero tension; calling it matches
  mj_resetData(m, d);
  d->ctrl[0] = -20;
  d->ctrl[1] = -30;
  d->qvel[0] = 0.5;
  d->qacc[0] = qacc;
  mj_inverse(m, d);
  EXPECT_EQ(d->ten_tref[0], 0);
  EXPECT_EQ(d->qfrc_constraint[0], 0);
  mj_fwdActuation(m, d);
  mj_inverse(m, d);
  EXPECT_NEAR(d->ten_tref[0], 50, tol);
  EXPECT_NEAR(d->qfrc_constraint[0], qfrc_con, MjTol(1e-8, 1e-4));

  // disable group 1 with stale actuator_force: matches clean actuation pass
  m->opt.disableactuator = 1 << 1;
  mj_inverse(m, d);
  EXPECT_NEAR(d->ten_tref[0], 20, tol);
  MjDataPtr d_ref = MakeData(model);
  d_ref->ctrl[0] = -20;
  d_ref->ctrl[1] = -30;
  d_ref->qvel[0] = 0.5;
  mj_fwdPosition(m, d_ref.get());
  mj_fwdVelocity(m, d_ref.get());
  mj_fwdActuation(m, d_ref.get());
  d_ref->qacc[0] = qacc;
  mj_inverse(m, d_ref.get());
  EXPECT_NEAR(d->qfrc_constraint[0], d_ref->qfrc_constraint[0], tol);
  EXPECT_NEAR(d->qfrc_inverse[0], d_ref->qfrc_inverse[0], tol);

  // disable all actuation; spring tension still contributes to ten_tref
  m->opt.disableactuator = 0;
  m->opt.disableflags |= mjDSBL_ACTUATION;
  mj_inverse(m, d);
  EXPECT_EQ(d->ten_tref[0], 0);
  EXPECT_EQ(d->qfrc_constraint[0], 0);
  m->tendon_stiffness[0] = 40;
  m->tendon_lengthspring[0] = m->tendon_lengthspring[1] = d->ten_length[0] - 1;
  mj_inverse(m, d);
  EXPECT_NEAR(d->ten_tref[0], 40, MjTol(1e-12, 1e-4));
  m->opt.disableflags &= ~mjDSBL_ACTUATION;
  m->opt.disableactuator = 1 << 1;
  mj_inverse(m, d);
  EXPECT_NEAR(d->ten_tref[0], 60, MjTol(1e-12, 1e-4));
}

TEST_F(InverseTest, ActuatorEfficiencyForwardInverseAndCost) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" tolerance="1e-12"/>
    <worldbody>
      <body>
        <joint name="j0" type="slide" axis="1 0 0" damping="0.5"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body pos="0 1 0">
        <joint name="j1" type="slide" axis="1 0 0" frictionloss="0.5"/>
        <geom size="0.1" mass="2"/>
      </body>
      <body pos="0 2 0">
        <joint name="j2" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1.5"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="-0.5"/>
      </fixed>
    </tendon>
    <actuator>
      <position name="p0" joint="j0" kp="20" kv="5" efficiency="0.6 0.333"/>
      <motor name="m1" joint="j1" gear="-2" efficiency="0.7 0.57"/>
      <motor name="mt" tendon="t" efficiency="0.8"/>
    </actuator>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mjModel* m = model.get();
  mjData* d = data.get();
  const int nv = m->nv;
  const int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
  std::vector<mjtNum> state(nstate), qvel_next(nv), qacc_fd(nv);

  // Continuous-time forward/inverse match for both sticking and sliding.
  for (bool sliding : {false, true}) {
    for (int solver : {mjSOL_PGS, mjSOL_CG, mjSOL_NEWTON}) {
      m->opt.solver = solver;
      m->opt.iterations = solver == mjSOL_PGS ? 500 : 100;
      m->opt.tolerance = solver == mjSOL_PGS ? 0 : static_cast<mjtNum>(1e-12);
      for (int integrator :
           {mjINT_EULER, mjINT_IMPLICIT, mjINT_IMPLICITFAST, mjINT_DISCRETE}) {
        m->opt.integrator = integrator;
        m->opt.enableflags &= ~mjENBL_INVDISCRETE;
        mj_resetData(m, d);
        d->ctrl[0] = 0.5;
        d->ctrl[1] = -3;
        d->ctrl[2] = 4;
        if (sliding) {
          d->qvel[0] = -2;  // backdriving
          d->qvel[1] = 2;   // forward driving
          d->qvel[2] = -1;
        } else {
          d->qfrc_applied[0] = static_cast<mjtNum>(-10.5);
          d->qfrc_applied[1] = static_cast<mjtNum>(-10.2);
          d->qfrc_applied[2] = 2;
        }
        mj_forward(m, d);
        mj_compareFwdInv(m, d);
        const mjtNum tol = MjTol(1e-7, 5e-2);
        EXPECT_LT(d->solver_fwdinv[0], tol)
            << "sliding=" << sliding << " solver=" << solver
            << " int=" << integrator;
        EXPECT_LT(d->solver_fwdinv[1], tol)
            << "sliding=" << sliding << " solver=" << solver
            << " int=" << integrator;
      }
    }
  }

  // Discrete-time inverse dynamics (mjENBL_INVDISCRETE) with qacc_fd.
  m->opt.solver = mjSOL_NEWTON;
  m->opt.iterations = 100;
  m->opt.enableflags |= mjENBL_INVDISCRETE;
  for (int integrator :
       {mjINT_EULER, mjINT_IMPLICIT, mjINT_IMPLICITFAST, mjINT_DISCRETE}) {
    m->opt.integrator = integrator;
    for (bool sliding : {false, true}) {
      mj_resetData(m, d);
      d->ctrl[0] = 0.5;
      d->ctrl[1] = -3;
      d->ctrl[2] = 4;
      d->qvel[0] = sliding ? -2 : 0;
      d->qvel[1] = sliding ? 2 : 0;
      d->qvel[2] = sliding ? -1 : 0;
      if (!sliding) {
        d->qfrc_applied[0] = static_cast<mjtNum>(-10.5);
        d->qfrc_applied[1] = static_cast<mjtNum>(-10.2);
        d->qfrc_applied[2] = 2;
      }
      mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
      mj_step(m, d);
      mju_copy(qvel_next.data(), d->qvel, nv);

      mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
      mju_sub(qacc_fd.data(), qvel_next.data(), d->qvel, nv);
      mju_scl(qacc_fd.data(), qacc_fd.data(), 1 / m->opt.timestep, nv);

      mj_forward(m, d);
      mju_copy(d->qacc, qacc_fd.data(), nv);
      mj_compareFwdInv(m, d);
      const mjtNum tol = MjTol(1e-7, 5e-2);
      EXPECT_LT(d->solver_fwdinv[0], tol)
          << "invdiscrete int=" << integrator << " sliding=" << sliding;
      EXPECT_LT(d->solver_fwdinv[1], tol)
          << "invdiscrete int=" << integrator << " sliding=" << sliding;
    }
  }

  // Fresh mjData without mj_fwdActuation uses only base frictionloss; calling
  // mj_fwdActuation first matches forward constraint forces.
  m->opt.integrator = mjINT_EULER;
  m->opt.enableflags &= ~mjENBL_INVDISCRETE;
  mj_resetData(m, d);
  d->ctrl[0] = 0.5;
  d->ctrl[1] = -3;
  d->ctrl[2] = 4;
  d->qvel[0] = -2;
  d->qvel[1] = 2;
  d->qvel[2] = -1;
  mj_forward(m, d);
  ASSERT_EQ(d->nf, 3);
  const std::vector<mjtNum> qacc_ref(d->qacc, d->qacc + nv);
  const std::vector<mjtNum> qfrc_ref(d->qfrc_constraint,
                                     d->qfrc_constraint + nv);

  // A nonzero fill exposes any inverse inputs left uninitialized by reset.
  mj_resetDataDebug(m, d, 0x3f);
  d->ctrl[0] = 0.5;
  d->ctrl[1] = -3;
  d->ctrl[2] = 4;
  d->qvel[0] = -2;
  d->qvel[1] = 2;
  d->qvel[2] = -1;
  mju_copy(d->qacc, qacc_ref.data(), nv);
  mj_inverse(m, d);
  EXPECT_EQ(d->efc_frictionloss[0], 0);
  EXPECT_MJTNUM_EQ(d->efc_frictionloss[1], 0.5);
  EXPECT_EQ(d->efc_frictionloss[2], 0);
  EXPECT_EQ(d->efc_force[0], 0);
  EXPECT_NEAR(d->efc_force[1], -0.5, MjTol(1e-12, 1e-5));
  EXPECT_EQ(d->efc_force[2], 0);

  mj_fwdActuation(m, d);
  mj_inverse(m, d);
  for (int i = 0; i < nv; ++i) {
    EXPECT_NEAR(d->qfrc_constraint[i], qfrc_ref[i], MjTol(1e-8, 1e-3));
  }

  // mj_constraintUpdate cost: s_asym(0) == 0 and d(cost)/d(jar) == -efc_force
  // across quadratic and both linear (saturated) branches.
  std::vector<mjtNum> jar(d->nefc, 0);
  mjtNum cost0 = 0;
  mj_constraintUpdate(m, d, jar.data(), &cost0);
  EXPECT_NEAR(cost0, 0, MjTol(1e-12, 1e-5));
  for (int r = 0; r < d->nf; ++r) {
    EXPECT_NEAR(d->efc_force[r], 0, MjTol(1e-12, 1e-5));
  }

  const mjtNum eps = MjTol(1e-6, 1e-3);
  for (mjtNum r0 : {static_cast<mjtNum>(-50), static_cast<mjtNum>(-0.2),
                    static_cast<mjtNum>(0.2), static_cast<mjtNum>(50)}) {
    mju_zero(jar.data(), jar.size());
    jar[0] = r0;
    mjtNum c = 0, cp = 0, cm = 0;
    mj_constraintUpdate(m, d, jar.data(), &c);
    const mjtNum f0 = d->efc_force[0];
    jar[0] = r0 + eps;
    mj_constraintUpdate(m, d, jar.data(), &cp);
    jar[0] = r0 - eps;
    mj_constraintUpdate(m, d, jar.data(), &cm);
    EXPECT_NEAR((cp - cm) / (2 * eps), -f0, MjTol(1e-5, 0.2)) << "r0=" << r0;
  }
}

}  // namespace
}  // namespace mujoco
