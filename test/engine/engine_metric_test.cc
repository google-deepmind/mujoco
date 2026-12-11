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

// Tests for engine/engine_metric.c.

#include "src/engine/engine_metric.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_core_util.h"
#include "src/engine/engine_derivative.h"
#include "src/engine/engine_util_blas.h"
#include "src/engine/engine_util_sparse.h"
#include "test/engine/flex_test_fixture.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::vector;
using ::testing::NotNull;
using ::testing::Pointwise;
using MetricTest = MujocoTest;

TEST_P(FlexFrameTest, BendingSolve) {
  ASSERT_NO_FATAL_FAILURE(LoadPatch("bend"));
  ExpectBendingSolveInverse();
}

TEST_P(FlexFrameTest, BendingSolveAfterFrameChange) {
  ASSERT_NO_FATAL_FAILURE(LoadPatch("bend"));
  int body = mj_name2id(model.get(), mjOBJ_BODY, "v1");
  const mjtNum rotation[4] = {0.5, 0.5, 0.5, 0.5};
  mju_copy4(model->body_quat + 4 * body, rotation);
  mj_setConst(model.get(), data.get());
  mj_forward(model.get(), data.get());
  ExpectBendingSolveInverse();
}

INSTANTIATE_TEST_SUITE_P(Frames, FlexFrameTest, FlexFrameCases(),
                         FlexFrameCaseName);

// twist-twist block of the metric (1D DER rods with per-edge twist joints): the
// torsion tridiagonal 2 kt plus the bending stiffness of each twist angle
// (mj_rodChain), against central differences of the spring force in the
// twist angles. Exact at rest (straight, helix, vee and a curved box ribbon,
// whose material curvatures give the twist angles bending stiffness); away from
// rest (a bent box ribbon) the off-diagonals stay exact and the diagonal only
// gains where a hinge side's second derivative is negative and clamped to 0
TEST_F(MetricTest, FlexRodTwistHessian) {
  static const char* const kBoxArc = R"(
  <mujoco>
    <option integrator="discrete" gravity="0 0 0"/>
    <worldbody>
      <flexcomp name="arc" type="direct" dim="1" radius="0.005" mass="0.1"
                element="0 1  1 2  2 3  3 4  4 5"
                point="0.2 0 0  0.190211 0.0618034 0  0.161803 0.117557 0
                       0.117557 0.161803 0  0.0618034 0.190211 0  0 0.2 0">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e7" shear="4e6" section="box"
                    sectionsize="0.012 0.003"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  struct Case {
    const char* xml;
    bool bend;  // deform the vertices away from rest
  };
  for (Case c : {Case{kRodStraightPinned, false}, Case{kRodHelixPinned, false},
                 Case{kRodVeePinned, false}, Case{kBoxArc, false},
                 Case{kBoxArc, true}}) {
    char error[1024];
    MjModelPtr model = LoadModelFromString(c.xml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    SCOPED_TRACE(std::string(model->names + model->name_flexadr[0]) +
                 (c.bend ? " bent" : " rest"));
    model->flex_damping[0] = 0;  // the stiffness part only: B = h^2 K
    const mjtNum h = model->opt.timestep;
    int nv = model->nv;
    MjDataPtr data = MakeData(model);
    if (c.bend) {
      for (int j = 0; j < model->njnt; j++) {
        if (model->jnt_type[j] == mjJNT_SLIDE) {
          int qadr = model->jnt_qposadr[j];
          data->qpos[qadr] = 0.004 * std::sin(1.3 * qadr + 0.4);
        }
      }
    }
    mj_forward(model.get(), data.get());
    for (int f = 0; f < model->nflex; f++) {
      if (model->flex_plasticadr[f] >= 0) {
        mj_rodChain(model.get(), data.get(), f, nullptr, nullptr, nullptr,
                    nullptr, nullptr, nullptr,
                    data->plastic + model->flex_plasticadr[f]);
      }
    }
    mj_forward(model.get(), data.get());

    int nedge =
        static_cast<int>(model->flex_bending[model->flex_bendingadr[0]]) + 1;
    vector<int> dofs;
    for (int e = 0; e < nedge; e++) {
      int jnt = mj_rodChainTwistJnt(model.get(), 0, e);
      ASSERT_GE(jnt, 0) << "edge " << e;
      dofs.push_back(model->jnt_dofadr[jnt]);
    }
    int n = dofs.size();

    // metric columns and central differences of the spring force
    mjtNum eps = MjEps(1e-6, 1e-3), scale = 0, max_err = 0, kbend = 0;
    vector<mjtNum> vec(nv), res(nv);
    for (int j = 0; j < n; j++) {
      mju_zero(vec.data(), nv);
      mju_zero(res.data(), nv);
      vec[dofs[j]] = 1;
      mj_effMulAdd(model.get(), data.get(), res.data(), vec.data(), 0);
      int qadr = model->jnt_qposadr[model->dof_jntid[dofs[j]]];
      mjData* plus = mj_copyData(NULL, model.get(), data.get());
      mjData* minus = mj_copyData(NULL, model.get(), data.get());
      plus->qpos[qadr] += eps;
      minus->qpos[qadr] -= eps;
      mj_forward(model.get(), plus);
      mj_forward(model.get(), minus);
      for (int i = 0; i < n; i++) {
        mjtNum fd =
            -(plus->qfrc_spring[dofs[i]] - minus->qfrc_spring[dofs[i]]) /
            (2 * eps);
        mjtNum ana = res[dofs[i]] / (h * h);
        mjtNum err = ana - fd;
        if (c.bend && i == j) {
          err = mju_min(0, err);  // PSD clamp: the diagonal may only gain
        }
        max_err = mju_max(max_err, mju_abs(err));
        scale = mju_max(scale, mju_abs(fd));
      }
      kbend = mju_max(kbend, data->efm_ck[dofs[j]] / h);
      mj_deleteData(plus);
      mj_deleteData(minus);
    }
    EXPECT_GT(scale, 0);
    EXPECT_LT(max_err, MjTol(1e-6, 1e-2) * scale);

    // curved and bent rods exercise the bending stiffness of the twist angles
    bool straight = (c.xml == kRodStraightPinned) && !c.bend;
    if (straight) {
      EXPECT_LT(kbend, MjTol(1e-9, 1e-4) * scale);
    } else {
      EXPECT_GT(kbend, 1e-3 * scale);
    }
  }
}

// verify passive contact metric and velocity shift on interpolated flexes
// (trilinear volumetric, trilinear shell elastic2d="bend", quadratic, and with
// pinned cage nodes) against central finite differences of qfrc_spring. The
// contact is frictionless (condim 1): its metric is then the stiffness of the
// normal law alone, where friction would add a velocity-dependent damping
TEST_F(MetricTest, FlexInterpPassiveContactDerivatives) {
  struct Case {
    const char* name;
    const char* dof;
    const char* elasticity;
    const char* pin;
  };
  const Case cases[] = {
      {"trilinear_vol", "trilinear",
       R"(<elasticity young="1e3" poisson="0.3" damping="0"/>)", ""},
      {"trilinear_shell_bend", "trilinear",
       R"(<elasticity young="1e3" poisson="0.3" damping="0" thickness="0.01" elastic2d="bend"/>)",
       ""},
      {"quadratic_vol", "quadratic",
       R"(<elasticity young="1e3" poisson="0.3" damping="0"/>)", ""},
      {"trilinear_pinned", "trilinear",
       R"(<elasticity young="1e3" poisson="0.3" damping="0"/>)",
       R"(<pin id="1 3 5 7"/>)"},
  };

  for (const Case& tc : cases) {
    SCOPED_TRACE(tc.name);
    std::string xml = std::string(R"(
    <mujoco>
      <option integrator="discrete" gravity="0 0 0" timestep="0.002"/>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 0.1" condim="1"/>
        <flexcomp name="box" type="grid" count="3 3 3" cellcount="1 1 1"
                  spacing="0.1 0.1 0.1" radius="0.01" dim="3" mass="1.0"
                  pos="0 0 0.09" dof=")") +
                      tc.dof + R"(">
          <contact selfcollide="none" passive="true" condim="1"/>
          )" + tc.elasticity +
                      "\n" + tc.pin + R"(
        </flexcomp>
      </worldbody>
    </mujoco>
    )";

    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());

    ASSERT_GT(d->nefmcon, 0);
    ASSERT_EQ(d->nefc, 0);

    // At rest qpos = 0, elastic force is zero so qfrc_spring equals the
    // contact force interpolated onto cage nodes via mj_contactBodyWeight.
    std::vector<mjtNum> expected_qfrc(m->nv, 0);
    for (int i = 0; i < d->ncon; i++) {
      const mjContact* con = d->contact + i;
      if (con->exclude != 4 || con->dist >= 0) continue;
      mjtNum k = mjd_flexContactStiffness(m.get(), d.get(), con, nullptr,
                                          nullptr, nullptr, nullptr);
      ASSERT_GT(k, 0);
      mjtNum fn = -k * con->dist;
      mjtNum force[3] = {fn * con->frame[0], fn * con->frame[1],
                         fn * con->frame[2]};
      for (int side = 0; side < 2; side++) {
        if (con->flex[side] < 0) continue;
        int body[128];
        mjtNum weight[128];
        int nb =
            mj_contactBodyWeight(m.get(), d.get(), con, side, body, weight);
        mjtNum sign = (side == 0) ? -1.0 : 1.0;
        for (int j = 0; j < nb; j++) {
          int b = m->body_weldid[body[j]];
          if (m->body_dofnum[b] == 3) {
            int da = m->body_dofadr[b];
            expected_qfrc[da + 0] += sign * weight[j] * force[0];
            expected_qfrc[da + 1] += sign * weight[j] * force[1];
            expected_qfrc[da + 2] += sign * weight[j] * force[2];
          }
        }
      }
    }
    for (int i = 0; i < m->nv; i++) {
      EXPECT_NEAR(d->qfrc_spring[i], expected_qfrc[i],
                  MjTol(1e-9, 1e-3) * mju_max(1.0, mju_abs(expected_qfrc[i])))
          << "dof " << i;
    }

    int nv = m->nv;
    mjtNum h = m->opt.timestep;
    std::vector<mjtNum> vec(nv), res_with_con(nv, 0), res_no_con(nv, 0);
    for (int i = 0; i < nv; i++) {
      vec[i] = mju_Halton(i, 3) - 0.5;
    }
    mj_effMulAdd(m.get(), d.get(), res_with_con.data(), vec.data(),
                 /*flg_contact=*/1);
    mj_effMulAdd(m.get(), d.get(), res_no_con.data(), vec.data(),
                 /*flg_contact=*/0);

    // Isolate the contact-only spring force by comparing against a copy with
    // contact disabled, perturbed by +/- eps*vec (small enough that active
    // contacts remain penetrating with constant plane normal).
    mjtNum eps = MjEps(1e-7, 1e-5);
    MjDataPtr d_plus(mj_copyData(nullptr, m.get(), d.get()));
    MjDataPtr d_minus(mj_copyData(nullptr, m.get(), d.get()));
    mju_addToScl(d_plus->qpos, vec.data(), eps, nv);
    mju_addToScl(d_minus->qpos, vec.data(), -eps, nv);
    mj_forward(m.get(), d_plus.get());
    mj_forward(m.get(), d_minus.get());

    m->opt.disableflags |= mjDSBL_CONTACT;
    MjDataPtr d_plus_nocon(mj_copyData(nullptr, m.get(), d_plus.get()));
    MjDataPtr d_minus_nocon(mj_copyData(nullptr, m.get(), d_minus.get()));
    mj_forward(m.get(), d_plus_nocon.get());
    mj_forward(m.get(), d_minus_nocon.get());
    m->opt.disableflags &= ~mjDSBL_CONTACT;

    mjtNum max_err = 0, scale = 0;
    for (int i = 0; i < nv; i++) {
      mjtNum f_plus = d_plus->qfrc_spring[i] - d_plus_nocon->qfrc_spring[i];
      mjtNum f_minus = d_minus->qfrc_spring[i] - d_minus_nocon->qfrc_spring[i];
      mjtNum fd_h2K = -h * h * (f_plus - f_minus) / (2 * eps);
      mjtNum analytic_h2K = res_with_con[i] - res_no_con[i];
      max_err = mju_max(max_err, mju_abs(analytic_h2K - fd_h2K));
      scale = mju_max(scale, mju_abs(fd_h2K));
    }
    EXPECT_GT(scale, 1e-2);
    EXPECT_LT(max_err, MjTol(1e-6, 1e-3) * scale);

    // Also verify velocity shift d->efm_c: setting qvel = vec must shift efm_c
    // by -(1/h) * (h^2 K_total * vec) = -h * K_total * vec.
    mju_copy(d->qvel, vec.data(), nv);
    mj_forward(m.get(), d.get());
    for (int i = 0; i < nv; i++) {
      EXPECT_NEAR(
          d->efm_c[i], -res_with_con[i] / h,
          MjTol(1e-9, 1e-3) * mju_max(1.0, mju_abs(res_with_con[i] / h)))
          << "shift mismatch at DOF " << i;
    }
  }
}

TEST_P(FlexAttachmentTest, MatrixFreeMetric) { ExpectMetric(false); }
TEST_P(FlexAttachmentTest, MixedAssembledAndMatrixFreeMetric) {
  ExpectMetric(true);
}

TEST_P(FlexAttachmentTest, EffectiveSolveResidual) {
  ASSERT_NO_FATAL_FAILURE(Load("both", true));
  Deform();
  auto rhs = Direction(3);
  std::vector<mjtNum> solution(model->nv), product(model->nv);
  mj_effSolve(model.get(), data.get(), solution.data(), rhs.data());
  mj_mulM(model.get(), data.get(), product.data(), solution.data());
  mj_effMulAdd(model.get(), data.get(), product.data(), solution.data(), 1);
  EXPECT_THAT(product, Pointwise(MjNear(2e-8, 2e-5), rhs));
}

TEST_P(FlexAttachmentTest, MetricIsSymmetricAndPositive) {
  Deform();
  auto u = Direction(3), v = Direction(5);
  std::vector<mjtNum> Ku(model->nv, 0), Kv(model->nv, 0);
  mj_effMulAdd(model.get(), data.get(), Ku.data(), u.data(), 1);
  mj_effMulAdd(model.get(), data.get(), Kv.data(), v.data(), 1);
  EXPECT_THAT(mju_dot(u.data(), Kv.data(), model->nv),
              MjNear(mju_dot(v.data(), Ku.data(), model->nv), 1e-12, 1e-7));
  EXPECT_GE(mju_dot(u.data(), Ku.data(), model->nv), -MjTol(1e-12, 1e-7));
}

TEST_P(FlexAttachmentTest, SupportsNewtonForDiscreteIntegrator) {
  for (bool mixed : {false, true}) {
    std::string xml = Xml(false, "both", mixed);
    const std::string solver_str = "solver=\"CG\"";
    xml.replace(xml.find(solver_str), solver_str.size(),
                "solver=\"CG\" tolerance=\"1e-14\"");
    const std::string wb_str = "<worldbody>";
    xml.replace(xml.find(wb_str), wb_str.size(),
                "<worldbody><geom type='plane' pos='0 0 -.05' size='2 2 .1'/>");
    const std::string nocontact = "contype=\"0\" conaffinity=\"0\" ";
    for (size_t pos = 0;
         (pos = xml.find(nocontact, pos)) != std::string::npos;) {
      xml.erase(pos, nocontact.size());
    }

    char error[1024];
    auto m_test = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m_test.get(), NotNull()) << error;
    auto d_test = MakeData(m_test);
    int nv = m_test->nv;

    std::vector<mjtNum> dir(nv);
    for (int i = 0; i < nv; i++) dir[i] = mju_Halton(i, 2) - .5;
    mj_integratePos(m_test.get(), d_test->qpos, dir.data(), .05);
    mju_copy(d_test->qvel, dir.data(), nv);

    m_test->opt.solver = mjSOL_CG;
    mj_forward(m_test.get(), d_test.get());
    std::vector<mjtNum> qacc_cg(d_test->qacc, d_test->qacc + nv);

    m_test->opt.solver = mjSOL_NEWTON;
    mj_forward(m_test.get(), d_test.get());
    EXPECT_GT(d_test->nefmK, 0);
    EXPECT_EQ(d_test->efm_active, 2);

    // the carrier's joint dofs have rows: the articulated pull-back is in the
    // CSR
    int carrier = mj_name2id(m_test.get(), mjOBJ_BODY, "carrier");
    EXPECT_GT(d_test->efm_K_rownnz[m_test->body_dofadr[carrier]], 0);

    std::vector<mjtNum> rhs(nv), sol(nv), prod(nv);
    for (int i = 0; i < nv; i++) rhs[i] = mju_Halton(i, 3) - .5;
    mj_effSolve(m_test.get(), d_test.get(), sol.data(), rhs.data());
    mj_mulM(m_test.get(), d_test.get(), prod.data(), sol.data());
    mj_effMulAdd(m_test.get(), d_test.get(), prod.data(), sol.data(), 1);
    EXPECT_THAT(prod, Pointwise(MjNear(2e-8, 2e-5), rhs));

    mjtNum scale = mju_norm(qacc_cg.data(), nv) / mju_sqrt((mjtNum)nv) + 1;
    EXPECT_THAT(AsVector(d_test->qacc, nv),
                Pointwise(MjNear(1e-12 * scale, 1e-4 * scale), qacc_cg));
  }
}

INSTANTIATE_TEST_SUITE_P(Attachments, FlexAttachmentTest, FlexAttachmentCases(),
                         FlexAttachmentCaseName);

// an interpolated node on a jointless child of a moving body moves with that
// body: it is not a fixed node, so the stiffness must reach the body's dofs
// under both solvers
TEST_F(MetricTest, InterpNodeOnWeldedChild) {
  static const char* const kXml = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" tolerance="1e-14" iterations="2000"/>
    <worldbody>
      <body name="arm">
        <joint name="hinge" type="hinge" axis="0 1 0"/>
        <geom type="sphere" size=".02" pos="-.1 0 0" mass=".3"/>
        <body name="welded"/>
      </body>
      <flexcomp name="pad" type="grid" count="3 3 3" spacing=".05 .05 .05"
                pos=".1 0 0" radius=".005" dim="3" mass=".5" dof="trilinear"
                cellcount="1 1 1">
        <pin id="0"/>
        <contact contype="0" conaffinity="0" selfcollide="none"/>
        <elasticity young="1e4" poisson=".2" damping=".1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  // move the pinned node from the world to the welded child, whose frame is the
  // world frame at qpos0, so its local coordinates are unchanged
  mjSpec* spec = mj_parseXMLString(kXml, nullptr, nullptr, 0);
  ASSERT_THAT(spec, NotNull());
  mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "pad"));
  ASSERT_THAT(flex, NotNull());
  ASSERT_EQ((*flex->nodebody)[0], "world");
  (*flex->nodebody)[0] = "welded";
  MjModelPtr model(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(model.get(), NotNull());
  int welded = mj_name2id(model.get(), mjOBJ_BODY, "welded");
  ASSERT_EQ(model->flex_nodebodyid[model->flex_nodeadr[0]], welded);
  EXPECT_EQ(mjd_flexInterpAssemblable(model.get()), 0);

  int nv = model->nv;
  int hinge = model->jnt_dofadr[mj_name2id(model.get(), mjOBJ_JOINT, "hinge")];
  MjDataPtr data = MakeData(model);
  std::vector<mjtNum> dir(nv);
  for (int i = 0; i < nv; i++) dir[i] = mju_Halton(i, 2) - .5;
  mj_integratePos(model.get(), data->qpos, dir.data(), .02);
  mju_copy(data->qvel, dir.data(), nv);

  // reference: the matrix-free interp operator, which follows the node's body
  // chain
  mj_forward(model.get(), data.get());
  std::vector<mjtNum> vec(nv), expected(nv, 0);
  for (int i = 0; i < nv; i++) vec[i] = mju_Halton(i, 3) - .5;
  mjtNum h = model->opt.timestep;
  mjd_flexInterp_mul(model.get(), data.get(), expected.data(), vec.data(),
                     -h * h, -h, data->flexelem_krot);
  EXPECT_NE(expected[hinge], 0);

  // CG applies the operator matrix-free, Newton assembles the general CSR
  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    model->opt.solver = solver;
    mj_forward(model.get(), data.get());
    std::vector<mjtNum> actual(nv, 0);
    mj_effMulAdd(model.get(), data.get(), actual.data(), vec.data(), 1);
    mjtNum scale = mju_norm(expected.data(), nv) / mju_sqrt((mjtNum)nv) + 1;
    EXPECT_THAT(actual,
                Pointwise(MjNear(1e-12 * scale, 1e-5 * scale), expected))
        << "solver " << solver;
    if (solver == mjSOL_NEWTON) {
      EXPECT_EQ(data->efm_active, 2);
      EXPECT_GT(data->efm_K_rownnz[hinge], 0);
    }
  }
}

TEST_F(MetricTest, EffSolve) {
  // relative residual of (M+K)x - b after mj_effSolve
  auto solve_residual = [](const mjModel* m, mjData* d) {
    int nv = m->nv;
    std::vector<mjtNum> b(nv), x(nv), r(nv);
    for (int i = 0; i < nv; i++) {
      b[i] = mju_Halton(i, 3) - 0.5;
    }
    mj_effSolve(m, d, x.data(), b.data());
    mju_mulSymVecSparse(r.data(), d->M, x.data(), nv, m->M_rownnz, m->M_rowadr,
                        m->M_colind);
    mj_effMulAdd(m, d, r.data(), x.data(), /*flg_contact=*/1);
    mju_subFrom(r.data(), b.data(), nv);
    return mju_norm(r.data(), nv) / mju_norm(b.data(), nv);
  };

  // stretch + bending cloth on world: per-step factor, exact
  static const char* const kXmlBoth = R"(
  <mujoco>
    <option solver="CG" integrator="discrete"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="6 6 1" spacing="0.05 0.05 0.05"
                radius=".005" dim="2" mass="0.5" pos="0 0 1" dof="full">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e3" poisson="0.2" damping="0.1" elastic2d="both" thickness="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXmlBoth, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GE(data->efm_active, 1);
  EXPECT_GT(data->nefmK, 0);
  EXPECT_GT(data->nefmdof, 0);
  EXPECT_LT(solve_residual(model.get(), data.get()), MjTol(1e-8, 1e-4));

  // bending-only cloth: assembles into the standard efm_K CSR and solves within
  // tolerance
  static const char* const kXmlBend = R"(
  <mujoco>
    <option solver="CG" integrator="discrete"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="6 6 1" spacing="0.05 0.05 0.05"
                radius=".005" dim="2" mass="0.5" pos="0 0 1" dof="full">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e3" poisson="0.2" damping="0.1" elastic2d="bend" thickness="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  model = LoadModelFromString(kXmlBend, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GE(data->efm_active, 1);
  EXPECT_GT(data->nefmK, 0);
  EXPECT_GT(data->nefmdof, 0);
  EXPECT_LT(solve_residual(model.get(), data.get()), MjTol(1e-8, 1e-4));

  // A cloth under a jointed parent uses the matrix-free attachment mapping;
  // the iterative solve must still meet its tolerance.
  static const char* const kXmlMoving = R"(
  <mujoco>
    <option solver="CG" integrator="discrete"/>
    <worldbody>
      <body name="base" pos="0 0 1">
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".01" mass="1" contype="0" conaffinity="0"/>
        <flexcomp name="cloth" type="grid" count="6 6 1" spacing="0.05 0.05 0.05"
                  radius=".005" dim="2" mass="0.5" pos="0 0 0" dof="full">
          <contact selfcollide="none" contype="0" conaffinity="0"/>
          <elasticity young="1e3" poisson="0.2" damping="0.1" elastic2d="stretch" thickness="0.01"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  model = LoadModelFromString(kXmlMoving, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GE(data->efm_active, 1);
  EXPECT_LT(solve_residual(model.get(), data.get()), 1e-4);
}

// Verify mj_effSolve's Eisenstat SGS path (and articulated fallback) on 3D
// flexes against an exact dense Cholesky solve of (M + B) x = b, covering
// uncovered trees, fluid drag, in-place aliasing, non-CSR rank-1 couplings
// (tendon, actuator, passive flex contact), and sleeping trees.
TEST_F(MetricTest, EffSolve3DFlexExact) {
  auto verify_exact = [](const mjModel* m, mjData* d) {
    int nv = m->nv;
    ASSERT_GT(nv, 0);
    ASSERT_GE(d->efm_active, 1);
    ASSERT_GT(d->nefmK, 0);

    // assemble dense A = M + B via mj_effMulAdd
    vector<mjtNum> A(nv * nv, 0);
    vector<mjtNum> ej(nv, 0), col(nv, 0);
    for (int j = 0; j < nv; j++) {
      ej[j] = 1;
      mju_mulSymVecSparse(col.data(), d->M, ej.data(), nv, m->M_rownnz,
                          m->M_rowadr, m->M_colind);
      mj_effMulAdd(m, d, col.data(), ej.data(), /*flg_contact=*/1);
      for (int i = 0; i < nv; i++) A[i * nv + j] = col[i];
      ej[j] = 0;
    }

    // dense Cholesky reference solve A * x_ref = b
    vector<mjtNum> L = A;
    ASSERT_EQ(mju_cholFactor(L.data(), nv, 0), nv);
    vector<mjtNum> b(nv), x_ref(nv), x(nv), Ax(nv);
    for (int i = 0; i < nv; i++) {
      b[i] = 1.0 + 0.1 * ((i * 7) % 13) - 0.5;
    }
    mju_cholSolve(x_ref.data(), L.data(), b.data(), nv);

    mj_effSolve(m, d, x.data(), b.data());
    EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);

    // verify true residual and agreement with dense Cholesky
    mju_mulSymVecSparse(Ax.data(), d->M, x.data(), nv, m->M_rownnz, m->M_rowadr,
                        m->M_colind);
    mj_effMulAdd(m, d, Ax.data(), x.data(), /*flg_contact=*/1);
    mjtNum r2 = 0, b2 = 0, e2 = 0, xr2 = 0;
    for (int i = 0; i < nv; i++) {
      mjtNum ri = b[i] - Ax[i];
      mjtNum ei = x[i] - x_ref[i];
      r2 += ri * ri;
      b2 += b[i] * b[i];
      e2 += ei * ei;
      xr2 += x_ref[i] * x_ref[i];
    }
    EXPECT_LT(mju_sqrt(r2 / b2), MjTol(1e-7, 5e-4));
    EXPECT_LT(mju_sqrt(e2 / xr2), MjTol(1e-6, 1e-3));

    // in-place aliasing x == b must produce the same result
    vector<mjtNum> x_inplace = b;
    mj_effSolve(m, d, x_inplace.data(), x_inplace.data());
    mjtNum d2 = 0;
    for (int i = 0; i < nv; i++) {
      mjtNum di = x_inplace[i] - x[i];
      d2 += di * di;
    }
    EXPECT_LT(mju_sqrt(d2 / xr2), MjTol(1e-12, 1e-6));
  };

  char error[1024];

  // Case 1: simple 3D FEM + uncovered articulated hinge + fluid drag.
  static const char* const kXmlSimple = R"(
  <mujoco>
    <option solver="CG" integrator="discrete" tolerance="1e-10" iterations="200"
            viscosity="0.5" density="1.2"/>
    <worldbody>
      <body name="pend" pos="0.5 0 0.5">
        <joint type="hinge" axis="0 1 0" stiffness="5" damping="0.2"/>
        <geom type="capsule" size="0.02 0.1" mass="0.3" contype="0" conaffinity="0"/>
        <body pos="0 0 -0.2">
          <joint type="hinge" axis="1 0 0" damping="0.1"/>
          <geom type="sphere" size="0.03" mass="0.2" contype="0" conaffinity="0"/>
        </body>
      </body>
      <flexcomp name="block" type="box" count="3 3 2" spacing="0.04 0.04 0.04"
                radius="0.005" dim="3" mass="0.3" pos="0 0 0.5" dof="full">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="5e3" poisson="0.25" damping="0.05"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  {
    auto model = LoadModelFromString(kXmlSimple, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    auto data = MakeData(model);
    data->qvel[0] = 0.7;
    data->qvel[1] = -0.4;
    mj_forward(model.get(), data.get());
    EXPECT_TRUE(data->nefmL == 0 || (data->nefmL == 1 && data->efm_L[0] < 0));
    verify_exact(model.get(), data.get());
  }

  // Case 2: simple 3D flex with passive contact, free body, tendon, actuator.
  static const char* const kXmlCouplings = R"(
  <mujoco>
    <option solver="CG" integrator="discrete" tolerance="1e-10" iterations="200"/>
    <worldbody>
      <geom type="plane" size="1 1 0.1"/>
      <body name="arm" pos="0.4 0 0.3">
        <joint name="h1" type="hinge" axis="0 1 0"/>
        <geom type="sphere" size="0.03" mass="0.2" contype="0" conaffinity="0"/>
        <body pos="0.1 0 0">
          <joint name="h2" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size="0.03" mass="0.2" contype="0" conaffinity="0"/>
        </body>
      </body>
      <body name="freeb" pos="-0.4 0 0.3">
        <freejoint/>
        <geom type="box" size="0.04 0.04 0.04" mass="0.4" contype="0" conaffinity="0"/>
      </body>
      <flexcomp name="block" type="box" count="3 3 2" spacing="0.04 0.04 0.04"
                radius="0.015" dim="3" mass="0.3" pos="0 0 0.018" dof="full">
        <contact selfcollide="none" passive="true"/>
        <elasticity young="5e3" poisson="0.25" damping="0.05"/>
      </flexcomp>
    </worldbody>
    <tendon>
      <fixed name="t1" stiffness="20" damping="1">
        <joint joint="h1" coef="1"/>
        <joint joint="h2" coef="-0.5"/>
      </fixed>
    </tendon>
    <actuator>
      <position name="act" tendon="t1" kp="30" kv="2"/>
    </actuator>
  </mujoco>
  )";
  {
    auto model = LoadModelFromString(kXmlCouplings, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    auto data = MakeData(model);
    data->qpos[0] = 0.2;
    data->ctrl[0] = 0.1;
    mj_forward(model.get(), data.get());
    ASSERT_GT(data->nefmT, 0);
    ASSERT_GT(data->nefmA, 0);
    ASSERT_GT(data->nefmcon, 0);
    verify_exact(model.get(), data.get());
  }

  // Case 3: articulated 3D flex under Newton (general CSR fallback).
  static const char* const kXmlArticulated = R"(
  <mujoco>
    <option solver="Newton" integrator="discrete" tolerance="1e-10" iterations="200"/>
    <worldbody>
      <body name="base" pos="0 0 0.3">
        <joint type="slide" axis="0 0 1" stiffness="10" damping="0.5"/>
        <geom type="sphere" size="0.01" mass="0.5" contype="0" conaffinity="0"/>
        <flexcomp name="block" type="box" count="3 3 2" spacing="0.04 0.04 0.04"
                  radius="0.005" dim="3" mass="0.3" pos="0 0 0" dof="full">
          <contact selfcollide="none" contype="0" conaffinity="0"/>
          <elasticity young="5e3" poisson="0.25" damping="0.05"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  {
    auto model = LoadModelFromString(kXmlArticulated, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    auto data = MakeData(model);
    mj_forward(model.get(), data.get());
    verify_exact(model.get(), data.get());
  }

  // Case 4: awake 3D flex + sleeping rigid body (sleep_filter active).
  static const char* const kXmlSleep = R"(
  <mujoco>
    <option solver="CG" integrator="discrete" tolerance="1e-10" iterations="200">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="sleeper" pos="1 0 0.5" sleep="init">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.5" contype="0" conaffinity="0"/>
      </body>
      <flexcomp name="block" type="box" count="3 3 2" spacing="0.04 0.04 0.04"
                radius="0.005" dim="3" mass="0.3" pos="0 0 0.5" dof="full">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="5e3" poisson="0.25" damping="0.05"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  {
    auto model = LoadModelFromString(kXmlSleep, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    auto data = MakeData(model);
    mj_forward(model.get(), data.get());
    ASSERT_LT(data->nv_awake, model->nv);
    verify_exact(model.get(), data.get());
  }

  // Case 5: tilted passive contact on 3D flex under tight tolerance and budget
  // (folding efm_con diagonals into SGS D without off-diagonal contact terms
  // crushes orthogonal-mode eigenvalues and stalls convergence).
  static const char* const kXmlTiltedPassive = R"(
  <mujoco>
    <option timestep="0.01" solver="Newton" integrator="discrete"
            tolerance="1e-12" iterations="100"/>
    <worldbody>
      <geom type="plane" size="1 1 0.1" euler="25 35 0"/>
      <flexcomp name="block" type="grid" count="3 3 2" spacing="0.03 0.03 0.03"
                radius="0.004" dim="3" mass="0.3" pos="0 0 0.02" dof="full">
        <contact selfcollide="none" passive="true"/>
        <elasticity young="1e3" poisson="0.2" damping="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  {
    auto model = LoadModelFromString(kXmlTiltedPassive, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    auto data = MakeData(model);
    for (int step = 0; step < 5; step++) {
      mj_step(model.get(), data.get());
    }
    EXPECT_EQ(data->warning[mjWARN_INERTIA].number, 0);
    ASSERT_GT(data->nefmcon, 0);
    EXPECT_TRUE(data->nefmL == 0 || (data->nefmL == 1 && data->efm_L[0] < 0));
    verify_exact(model.get(), data.get());
  }
}

// Verify Eisenstat SGS converges substantially faster than qH diagonal PCG on
// a stiff 3D FEM flex within a tight iteration budget.
TEST_F(MetricTest, EffSolve3DFlexConvergence) {
  static const char* const kXmlStiff3D = R"(
  <mujoco>
    <option timestep="0.003" solver="CG" integrator="discrete"
            tolerance="1e-5" iterations="35"/>
    <worldbody>
      <flexcomp name="clay" type="grid" dim="3" count="8 8 4"
                spacing="0.02 0.02 0.025" radius="0.002" mass="1.0"
                pos="0 0 0.1">
        <pin gridrange="0 0 0 7 7 0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="2e5" poisson="0.2" damping="0.02"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  auto model = LoadModelFromString(kXmlStiff3D, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  auto data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GT(data->nefmK, 0);
  ASSERT_TRUE(data->nefmL == 0 || (data->nefmL == 1 && data->efm_L[0] < 0));

  int nv = model->nv;
  vector<mjtNum> b(nv), x(nv), Ax(nv);
  for (int i = 0; i < nv; i++) {
    b[i] = 1.0 + 0.3 * ((i * 5) % 11) - 1.5;
  }

  // SGS PCG must converge within 35 iterations without warning.
  mj_effSolve(model.get(), data.get(), x.data(), b.data());
  EXPECT_EQ(data->warning[mjWARN_INERTIA].number, 0);
  mju_mulSymVecSparse(Ax.data(), data->M, x.data(), nv, model->M_rownnz,
                      model->M_rowadr, model->M_colind);
  mj_effMulAdd(model.get(), data.get(), Ax.data(), x.data(), /*flg_contact=*/1);
  mjtNum r2 = 0, b2 = 0;
  for (int i = 0; i < nv; i++) {
    mjtNum ri = b[i] - Ax[i];
    r2 += ri * ri;
    b2 += b[i] * b[i];
  }
  EXPECT_LT(mju_sqrt(r2 / b2), MjTol(1e-5, 2e-5));

  // Reference qH-preconditioned PCG (using mj_effPrec) does not converge in 35
  // iterations on the same problem.
  vector<mjtNum> r = b, z(nv), p(nv), Ap(nv);
  mj_effPrec(model.get(), data.get(), z.data(), r.data());
  p = z;
  mjtNum rz = mju_dot(r.data(), z.data(), nv);
  for (int it = 0; it < model->opt.iterations; it++) {
    mju_mulSymVecSparse(Ap.data(), data->M, p.data(), nv, model->M_rownnz,
                        model->M_rowadr, model->M_colind);
    mj_effMulAdd(model.get(), data.get(), Ap.data(), p.data(),
                 /*flg_contact=*/1);
    mjtNum pAp = mju_dot(p.data(), Ap.data(), nv);
    ASSERT_GT(pAp, 0);
    mjtNum alpha = rz / pAp;
    mju_addToScl(r.data(), Ap.data(), -alpha, nv);
    mj_effPrec(model.get(), data.get(), z.data(), r.data());
    mjtNum rznew = mju_dot(r.data(), z.data(), nv);
    mju_addScl(p.data(), z.data(), p.data(), rznew / rz, nv);
    rz = rznew;
  }
  mjtNum qh_relres = mju_sqrt(mju_dot(r.data(), r.data(), nv) / b2);
  EXPECT_GT(qh_relres, 10 * model->opt.tolerance);
}

// A cloth with per-step stretch stiffness, used by the two tests below.
// Independent flex slides with an articulated descendant: the mass matrix
// couples the covered vertex triple to an uncovered hinge in the same kinematic
// tree.
static const char* const kStretchCloth = R"(
<mujoco>
  <option solver="CG" integrator="discrete"/>
  <default>
    <geom type="sphere" size=".01" mass=".1" contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <body name="v0">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom/>
      <body pos=".02 0 0">
        <joint axis="0 1 0"/>
        <geom pos=".1 0 0"/>
      </body>
    </body>
    <body name="v1" pos=".1 0 0">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom/>
    </body>
    <body name="v2" pos="0 .1 0">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom/>
    </body>
    <body name="v3" pos=".1 .1 0">
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="slide" axis="0 0 1"/>
      <geom/>
    </body>
  </worldbody>
  <deformable>
    <flex dim="2" body="v0 v1 v2 v3" element="0 1 2 1 3 2">
      <contact selfcollide="none" contype="0" conaffinity="0"/>
      <elasticity young="1e3" poisson=".2" damping=".1" elastic2d="stretch" thickness=".01"/>
    </flex>
  </deformable>
</mujoco>
)";

// A metric too ill-conditioned for the 3x3 blocks exhausts mj_effSolve's
// iteration budget; it must report that rather than return an under-converged
// qacc_smooth silently. Forced by conditioning rather than by an unreachable
// opt.tolerance, which cannot be expressed in single precision: there the
// residual reaches exactly zero and CG breaks down on a converged solve.
TEST_F(MetricTest, EffSolveCapWarns) {
  static const char* const kStiffCloth = R"(
  <mujoco>
    <option solver="CG" integrator="discrete"/>
    <worldbody>
      <body name="base" pos="0 0 1">
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".01" mass="1" contype="0" conaffinity="0"/>
        <flexcomp name="cloth" type="grid" count="24 24 1" dim="2"
                  spacing="0.02 0.02 0.02" radius=".002" mass="0.02" dof="full">
          <contact selfcollide="none" contype="0" conaffinity="0"/>
          <elasticity young="1e9" poisson="0.45" damping="0" elastic2d="stretch"
                      thickness="0.02"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kStiffCloth, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  // Excite in-plane stretch modes; gravity alone translates this flat cloth.
  for (int i = 0; i < model->nv; i++) {
    data->qfrc_applied[i] = mju_Halton(i, 2) - 0.5;
  }

  MockWarningHandler warning_handler;
  // both: the specific cause, then the mjWARN_INERTIA it is reported through
  warning_handler.ExpectWarnings("Flex stiffness is too ill-conditioned");
  warning_handler.ExpectWarnings("Inertia matrix is too close to singular");
  mj_forward(model.get(), data.get());
  testing::Mock::VerifyAndClearExpectations(&warning_handler);
}

// effCholFill includes efm_diag and efm_fluid on covered triples, and
// mj_effShift invalidates a previously factored effChol so mj_forwardSkip
// re-factors with updated velocity-dependent fluid drag.
TEST_F(MetricTest, EffCholDiagFluidAndSkip) {
  static const char* const kFluidClothXml = R"(
  <mujoco>
    <option timestep="0.01" integrator="discrete" solver="CG"
            iterations="2" tolerance="1e-8" viscosity="1" density="10"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="4 4 1" spacing="0.05 0.05 1"
                pos="0 0 0.5" radius="0.005" mass="0.1" dim="2">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e3" poisson="0.2" thickness="2e-3"
                    elastic2d="stretch"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kFluidClothXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  auto check_exact = [&](const mjModel* m, mjData* d) {
    int nv = m->nv;
    std::vector<mjtNum> b(nv), x(nv), r(nv);
    for (int i = 0; i < nv; i++) {
      b[i] = mju_Halton(i, 5) - 0.5;
    }
    mj_effSolve(m, d, x.data(), b.data());
    EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);
    mju_mulSymVecSparse(r.data(), d->M, x.data(), nv, m->M_rownnz, m->M_rowadr,
                        m->M_colind);
    mj_effMulAdd(m, d, r.data(), x.data(), /*flg_contact=*/1);
    mju_subFrom(r.data(), b.data(), nv);
    EXPECT_LT(mju_norm(r.data(), nv) / mju_norm(b.data(), nv),
              MjTol(1e-8, 1e-4));
  };

  mj_forward(model.get(), data.get());
  ASSERT_THAT(data->efm_diag, NotNull());
  ASSERT_THAT(data->efm_fluid, NotNull());
  EXPECT_GT(mju_norm(data->efm_fluid, model->nC), 0);
  ASSERT_GT(data->nefmL, 0);
  EXPECT_EQ(data->efm_L[0], 1);
  check_exact(model.get(), data.get());

  // Change qvel and re-run from the velocity stage only: fluid drag changes
  // efm_fluid/efm_diag without rebuilding efm_L, so mj_effShift must
  // invalidate the factor.
  for (int i = 0; i < model->nv; i++) {
    data->qvel[i] = 10.0 * (mju_Halton(i, 7) - 0.5);
  }
  mj_forwardSkip(model.get(), data.get(), mjSTAGE_POS, 0);
  EXPECT_EQ(data->efm_L[0], 1);
  check_exact(model.get(), data.get());
}

// Passive flex contacts between covered 2D cloths (and static geoms) are
// factored into effChol with dynamic minimum-degree reordering, so mj_effSolve
// converges in a few iterations without warning even under tight budgets, and
// tight arena limits fall back cleanly without overflow.
TEST_F(MetricTest, EffSolvePassiveFlexContact) {
  static const char* const kDrapeXml = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG"
            iterations="5" tolerance="1e-8"/>
    <worldbody>
      <geom type="sphere" pos="0 0 0" size="0.08"/>
      <flexcomp name="c0" type="grid" count="5 5 1" spacing="0.04 0.04 1"
                pos="0 0 0.09" radius="0.005" mass="0.05" dim="2">
        <contact selfcollide="auto" passive="true"/>
        <elasticity young="1e4" poisson="0.2" thickness="1e-3"
                    elastic2d="both" damping="1e-4"/>
      </flexcomp>
      <flexcomp name="c1" type="grid" count="5 5 1" spacing="0.04 0.04 1"
                pos="0.005 0 0.105" radius="0.005" mass="0.05" dim="2">
        <contact selfcollide="auto" passive="true"/>
        <elasticity young="1e4" poisson="0.2" thickness="1e-3"
                    elastic2d="both" damping="1e-4"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kDrapeXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  int saw_con = 0;
  for (int s = 0; s < 50; s++) {
    mj_step(model.get(), data.get());
    ASSERT_EQ(data->warning[mjWARN_INERTIA].number, 0) << "step " << s;
    if (data->nefmcon > 0) {
      saw_con++;
    }
  }
  ASSERT_GT(saw_con, 0);
  ASSERT_GT(data->nefmcon, 0);
  ASSERT_GT(data->nefmL, 0);
  EXPECT_EQ(data->efm_L[0], 1);

  int nv = model->nv;
  std::vector<mjtNum> b(nv), x(nv), r(nv);
  for (int i = 0; i < nv; i++) {
    b[i] = mju_Halton(i, 3) - 0.5;
  }
  mj_effSolve(model.get(), data.get(), x.data(), b.data());
  EXPECT_EQ(data->warning[mjWARN_INERTIA].number, 0);
  mju_mulSymVecSparse(r.data(), data->M, x.data(), nv, model->M_rownnz,
                      model->M_rowadr, model->M_colind);
  mj_effMulAdd(model.get(), data.get(), r.data(), x.data(), /*flg_contact=*/1);
  mju_subFrom(r.data(), b.data(), nv);
  EXPECT_LT(mju_norm(r.data(), nv) / mju_norm(b.data(), nv), MjTol(1e-8, 1e-4));

  // Sweep narena from the non-effChol peak up to the sparse-factor peak across
  // the passive-contact effCholReserve budget: tight arenas may warn and fall
  // back, but must never overflow the arena.
  {
    MockWarningHandler warning_handler;
    warning_handler.ExpectWarnings("Insufficient arena memory");
    warning_handler.ExpectWarnings("Flex stiffness is too ill-conditioned");
    warning_handler.ExpectWarnings("Inertia matrix is too close to singular");
    int saved_perm0 = model->efmC_perm[0];
    model->efmC_perm[0] = -1;
    MjDataPtr db = MakeData(model);
    mju_copy(db->qpos, data->qpos, model->nq);
    mju_copy(db->qvel, data->qvel, model->nv);
    mj_forward(model.get(), db.get());
    size_t lo = db->maxuse_arena + 4096;
    model->efmC_perm[0] = saved_perm0;

    size_t orig = model->narena;
    size_t hi = data->maxuse_arena + 4096;
    for (int k = 0; k <= 16; k++) {
      model->narena = lo + (hi > lo ? ((hi - lo) * k) / 16 : 0);
      MjDataPtr dt = MakeData(model);
      mju_copy(dt->qpos, data->qpos, model->nq);
      mju_copy(dt->qvel, data->qvel, model->nv);
      mj_forward(model.get(), dt.get());
      EXPECT_LE(dt->maxuse_arena, dt->narena);
    }
    model->narena = orig;
  }
}

// Stiff 2D bending-only flex under Newton includes 2-hop bending flap pairs in
// the per-step sparse factor so mj_effSolve converges in one shot.
TEST_F(MetricTest, EffSolveBendFlapsNewton) {
  static const char* const kPaperXml = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"
            iterations="2" tolerance="1e-8"/>
    <worldbody>
      <flexcomp name="paper" type="grid" count="6 6 1" spacing="0.04 0.04 1"
                pos="0 0 0.2" radius="0.002" mass="0.02" dim="2">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e7" poisson="0.2" thickness="2e-3"
                    elastic2d="bend" damping="1e-4"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kPaperXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GT(data->nefmK, 0);
  ASSERT_GT(data->nefmL, 0);
  EXPECT_EQ(data->efm_L[0], 1);
  EXPECT_EQ(data->warning[mjWARN_INERTIA].number, 0);

  int nv = model->nv;
  std::vector<mjtNum> b(nv), x(nv), r(nv);
  for (int i = 0; i < nv; i++) {
    b[i] = mju_Halton(i, 3) - 0.5;
  }
  mj_effSolve(model.get(), data.get(), x.data(), b.data());
  EXPECT_EQ(data->warning[mjWARN_INERTIA].number, 0);
  mju_mulSymVecSparse(r.data(), data->M, x.data(), nv, model->M_rownnz,
                      model->M_rowadr, model->M_colind);
  mj_effMulAdd(model.get(), data.get(), r.data(), x.data(), /*flg_contact=*/1);
  mju_subFrom(r.data(), b.data(), nv);
  EXPECT_LT(mju_norm(r.data(), nv) / mju_norm(b.data(), nv), MjTol(1e-8, 1e-4));
}

// PCG requires a symmetric preconditioner. mj_effPrec must satisfy
// u.P(v) == v.P(u); it did not when the covered and uncovered dofs shared a
// kinematic tree, which is what the articulated vertex body here exercises.
TEST_F(MetricTest, EffPrecIsSymmetric) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kStretchCloth, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GE(data->efm_active, 1);
  ASSERT_EQ(data->nefmdof, 4);
  ASSERT_EQ(model->nv, 13);

  int nv = model->nv;
  std::vector<mjtNum> u(nv), v(nv), Pu(nv), Pv(nv);
  for (int trial = 0; trial < 5; trial++) {
    for (int i = 0; i < nv; i++) {
      u[i] = mju_Halton(i + trial * nv, 2) - 0.5;
      v[i] = mju_Halton(i + trial * nv, 5) - 0.5;
    }
    mj_effPrec(model.get(), data.get(), Pu.data(), u.data());
    mj_effPrec(model.get(), data.get(), Pv.data(), v.data());
    mjtNum a = mju_dot(v.data(), Pu.data(), nv);
    mjtNum b = mju_dot(u.data(), Pv.data(), nv);
    EXPECT_THAT(a, MjNear(b, 1e-10, 1e-4))
        << "preconditioner is not symmetric, trial " << trial;
  }
}

// Per-island and monolithic CG agree for both 3D flexes (effIslandStep) and 2D
// flexes + sleep (effCholReserved).
TEST_F(MetricTest, EffPrecFoldMultiIsland) {
  static constexpr char kXml3D[] = R"(
  <mujoco>
    <option solver="CG" integrator="discrete" tolerance="1e-12" iterations="300"/>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <flexcomp name="cube0" type="grid" dim="3" count="2 2 2" spacing=".05 .05 .05"
                radius=".008" mass=".2" pos="-.3 0 .025">
        <contact selfcollide="none"/>
        <elasticity young="2e4" poisson=".3" damping=".01"/>
      </flexcomp>
      <flexcomp name="cube1" type="grid" dim="3" count="2 2 2" spacing=".05 .05 .05"
                radius=".008" mass=".3" pos=".3 0 .025">
        <contact selfcollide="none"/>
        <elasticity young="5e4" poisson=".25" damping=".01"/>
      </flexcomp>
      <body name="box" pos="0 .4 .04">
        <freejoint/>
        <geom type="box" size=".05 .05 .05" mass=".4"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml3D, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  for (mjtJacobian jac : {mjJAC_SPARSE, mjJAC_DENSE}) {
    model->opt.jacobian = jac;
    model->opt.disableflags &= ~mjDSBL_ISLAND;
    MjDataPtr data = MakeData(model);
    mjModel* m = model.get();
    mjData* d = data.get();
    mj_forward(m, d);

    ASSERT_EQ(d->nisland, 3);
    ASSERT_EQ(d->nefmdof, 16);

    model->opt.disableflags |= mjDSBL_ISLAND;
    MjDataPtr data_mono = MakeData(model);
    mj_forward(m, data_mono.get());
    for (int i = 0; i < m->nv; i++) {
      EXPECT_THAT(d->qacc[i], MjNear(data_mono->qacc[i], 1e-4, 1e-2))
          << "jac=" << jac << " dof=" << i;
    }
  }

  // 2D flexes with sleep="enable": effCholReserved holds so per-island CG
  // exercises the !has_isl fallback in mj_effPrecIsland.
  static constexpr char kXml2DSleep[] = R"(
  <mujoco>
    <option solver="CG" integrator="discrete" tolerance="1e-12" iterations="300">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <flexcomp name="s0" type="grid" dim="2" count="3 3 1" spacing=".05 .05 1"
                radius=".005" mass=".1" pos="-.3 0 .004">
        <contact selfcollide="none"/>
        <elasticity young="1e4" poisson=".3" thickness="2e-3" elastic2d="stretch"/>
      </flexcomp>
      <flexcomp name="s1" type="grid" dim="2" count="3 3 1" spacing=".05 .05 1"
                radius=".005" mass=".15" pos=".3 0 .004">
        <contact selfcollide="none"/>
        <elasticity young="2e4" poisson=".3" thickness="2e-3" elastic2d="stretch"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model2d = LoadModelFromString(kXml2DSleep, error, sizeof(error));
  ASSERT_THAT(model2d.get(), NotNull()) << error;
  MjDataPtr data2d_isl = MakeData(model2d);
  mj_forward(model2d.get(), data2d_isl.get());
  ASSERT_EQ(data2d_isl->nisland, 2);

  model2d->opt.enableflags &= ~mjENBL_SLEEP;
  model2d->opt.disableflags |= mjDSBL_ISLAND;
  MjDataPtr data2d_mono = MakeData(model2d);
  mj_forward(model2d.get(), data2d_mono.get());
  for (int i = 0; i < model2d->nv; i++) {
    EXPECT_THAT(data2d_isl->qacc[i], MjNear(data2d_mono->qacc[i], 1e-4, 1e-2))
        << "2d sleep dof=" << i;
  }
}

TEST_F(MetricTest, EffUseQHDiagExactAndGeneralKDiag) {
  // 1. Undamped 3D flex with diagexact="enable": efm_diag is NULL while
  // nefmK > 0, so mj_effUseQH ensures mj_makeYNumeric whitens against qH.
  static constexpr char kXmlDiagExact[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.01">
      <flag diagexact="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .01"/>
      <flexcomp name="cube" type="grid" dim="3" count="2 2 2"
                spacing=".05 .05 .05" radius=".01" mass=".2" pos="0 0 .025">
        <contact selfcollide="none"/>
        <elasticity young="1e5" poisson=".3" damping="0"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m_stiff = LoadModelFromString(kXmlDiagExact, error, sizeof(error));
  ASSERT_THAT(m_stiff.get(), testing::NotNull()) << error;
  MjDataPtr d_stiff = MakeData(m_stiff);
  mj_forward(m_stiff.get(), d_stiff.get());
  ASSERT_EQ(d_stiff->efm_diag, nullptr);
  ASSERT_GT(d_stiff->nefmK, 0);
  ASSERT_GT(d_stiff->nefc, 0);

  MjModelPtr m_soft = LoadModelFromString(kXmlDiagExact, error, sizeof(error));
  ASSERT_THAT(m_soft.get(), testing::NotNull()) << error;
  m_soft->flex_stiffness[0] = 0;
  for (int i = 0; i < m_soft->nflexstiffness; ++i) {
    m_soft->flex_stiffness[i] = 0;
  }
  MjDataPtr d_soft = MakeData(m_soft);
  mj_forward(m_soft.get(), d_soft.get());
  ASSERT_EQ(d_soft->nefc, d_stiff->nefc);
  EXPECT_LT(d_stiff->efc_diagA[0], d_soft->efc_diagA[0]);

  // 2. Articulated flex under Newton (general CSR, nefmdof == 0, nefmK > 0):
  // articulated trees omit diag(efm_K) from qH so parent-child inertia
  // couplings are not distorted without efm_K's off-diagonals, keeping qH ==
  // qLD when undamped; standalone 3-DOF slider trees (including trilinear
  // nodes) include diag(efm_K).
  static constexpr char kXmlNonSimple[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" timestep="0.01"/>
    <worldbody>
      <body name="base" pos="0 0 1">
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".01" mass="1" contype="0" conaffinity="0"/>
        <flexcomp name="cloth" type="grid" count="3 3 1" spacing=".05 .05 .05"
                  radius=".005" dim="2" mass="0.5" pos="0 0 0" dof="full">
          <pin id="0"/>
          <contact selfcollide="none" contype="0" conaffinity="0"/>
          <elasticity young="1e4" poisson="0.2" damping="0" elastic2d="stretch"
                      thickness="0.01"/>
        </flexcomp>
      </body>
      <flexcomp name="tri" type="grid" count="2 2 2" spacing=".05 .05 .05"
                radius=".005" dim="3" mass="0.5" pos="0.5 0 1" dof="trilinear">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e4" poisson="0.2" damping="0"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m_gen = LoadModelFromString(kXmlNonSimple, error, sizeof(error));
  ASSERT_THAT(m_gen.get(), testing::NotNull()) << error;
  MjDataPtr d_gen = MakeData(m_gen);
  mj_forward(m_gen.get(), d_gen.get());
  ASSERT_GT(d_gen->nefmK, 0);
  int cloth_dof = 1;
  int child_diag = m_gen->M_rowadr[cloth_dof] + m_gen->M_rownnz[cloth_dof] - 1;
  EXPECT_MJTNUM_EQ(d_gen->qH[child_diag], d_gen->qLD[child_diag]);
  int tri_dof = m_gen->nv - 3;
  int tri_diag = m_gen->M_rowadr[tri_dof] + m_gen->M_rownnz[tri_dof] - 1;
  EXPECT_GT(d_gen->qH[tri_diag], d_gen->qLD[tri_diag]);
}

// Newton solver solves (M + S) * qacc_smooth = rhs directly by sparse or dense
// Cholesky whenever 3x3-block effChol does not cover the metric (uncovered 3D
// passive flex contacts, articulated/interpolated flexes, or 3D tetrahedral
// flexes), without hitting mjWARN_INERTIA at iterations=1, and falls back
// safely under tight stack.
TEST_F(MetricTest, EffSolveNewtonDirect) {
  auto check_residual = [](const mjModel* m, mjData* d) {
    std::vector<mjtNum> rhs(m->nv), lhs(m->nv);
    mju_add(rhs.data(), d->qfrc_smooth, d->efm_c, m->nv);
    if (d->efm_ca) {
      mju_addTo(rhs.data(), d->efm_ca, m->nv);
    }
    mj_mulM(m, d, lhs.data(), d->qacc_smooth);
    mj_effMulAdd(m, d, lhs.data(), d->qacc_smooth, /*flg_contact=*/1);
    mjtNum err = 0, norm = mju_norm(rhs.data(), m->nv);
    ASSERT_GT(norm, 0);
    for (int i = 0; i < m->nv; i++) {
      mjtNum diff = lhs[i] - rhs[i];
      err += diff * diff;
    }
    EXPECT_NEAR(mju_sqrt(err) / norm, 0.0, MjTol(1e-12, 5e-5));
  };

  auto rel_err = [](const mjtNum* a, const mjtNum* b, int n) {
    mjtNum num = 0, den = 0;
    for (int i = 0; i < n; i++) {
      mjtNum diff = a[i] - b[i];
      num += diff * diff;
      den += b[i] * b[i];
    }
    return mju_sqrt(num / mju_max(mjMINVAL, den));
  };

  // 1. Uncovered passive flex contacts (3D tet + 2D cloth): sparse, dense,
  // aliasing (x == b), and tight-stack fallback.
  static constexpr char kUncoveredPassiveXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" iterations="1"
            tolerance="1e-10"/>
    <worldbody>
      <geom type="plane" size="1 1 0.1" friction="0.6"/>
      <flexcomp name="lower" type="grid" count="3 3 2" spacing="0.04 0.04 0.04"
                pos="0 0 0.024" radius="0.006" mass="0.3" dim="3">
        <contact selfcollide="none" passive="true" condim="3" friction="0.6"/>
        <elasticity young="5e3" poisson="0.3" damping="1e-2"/>
      </flexcomp>
      <flexcomp name="upper" type="grid" count="4 4 1" spacing="0.04 0.04 0.04"
                pos="0.01 0.01 0.052" radius="0.006" mass="0.2" dim="2">
        <contact selfcollide="auto" passive="true" condim="3" friction="0.6"/>
        <elasticity young="5e3" poisson="0.3" thickness="2e-3"
                    elastic2d="both" damping="1e-2"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m =
      LoadModelFromString(kUncoveredPassiveXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  for (int i = 0; i < m->nv; i++) {
    d->qvel[i] = 0.2 * mju_sin(0.9 * i + 0.3) - 0.1 * (i % 3 == 2);
  }
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->nefmcon, 0);
  EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);
  ASSERT_NO_FATAL_FAILURE(check_residual(m.get(), d.get()));

  // in-place aliasing (x == b) matches out-of-place solve
  std::vector<mjtNum> rhs(m->nv);
  mju_add(rhs.data(), d->qfrc_smooth, d->efm_c, m->nv);
  if (d->efm_ca) {
    mju_addTo(rhs.data(), d->efm_ca, m->nv);
  }
  std::vector<mjtNum> alias_buf = rhs;
  mj_effSolve(m.get(), d.get(), alias_buf.data(), alias_buf.data());
  for (int i = 0; i < m->nv; i++) {
    EXPECT_MJTNUM_EQ(alias_buf[i], d->qacc_smooth[i]);
  }

  // dense Jacobian path (!mj_isSparse) matches sparse path
  m->opt.jacobian = mjJAC_DENSE;
  MjDataPtr d_dense = MakeData(m);
  mju_copy(d_dense->qvel, d->qvel, m->nv);
  mj_forward(m.get(), d_dense.get());
  EXPECT_EQ(d_dense->warning[mjWARN_INERTIA].number, 0);
  EXPECT_NEAR(rel_err(d_dense->qacc_smooth, d->qacc_smooth, m->nv), 0.0,
              MjTol(1e-12, 2e-4));
  m->opt.jacobian = mjJAC_AUTO;

  // tight-stack fallback: restrict available stack so effSolveNewton backs off
  // to PCG (which expectedly warns at iterations=1) without crashing
  {
    MockWarningHandler warning_handler;
    warning_handler.ExpectWarnings("Flex stiffness is too ill-conditioned");
    warning_handler.ExpectWarnings("Inertia matrix is too close to singular");
    mj_markStack(d.get());
    size_t keep = 8 * static_cast<size_t>(m->nv) * sizeof(mjtNum) + 4096;
    size_t avail = d->narena - d->pstack - d->parena;
    if (avail > keep) {
      mj_stackAllocByte(d.get(), avail - keep, 8);
    }
    std::vector<mjtNum> fallback(m->nv);
    mj_effSolve(m.get(), d.get(), fallback.data(), rhs.data());
    mj_freeStack(d.get());
    EXPECT_GT(d->warning[mjWARN_INERTIA].number, 0);
  }

  // 2. Stiff interpolated (quadratic) flex under Newton: direct Cholesky solves
  // in one shot at iterations=1 without mjWARN_INERTIA.
  static constexpr char kInterpXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" iterations="1"
            tolerance="1e-10" timestep="0.001"/>
    <worldbody>
      <body name="base" pos="0 0 0.5">
        <joint type="hinge" axis="0 1 0"/>
        <geom type="box" size="0.02 0.02 0.02" mass="0.1"
              contype="0" conaffinity="0"/>
        <flexcomp name="beam" type="grid" count="5 2 2"
                  spacing="0.04 0.03 0.03" pos="0.1 0 0" dim="3"
                  dof="quadratic" mass="0.2" radius="0.002">
          <elasticity young="1e7" poisson="0.3" damping="0.002"/>
          <contact selfcollide="none" contype="0" conaffinity="0"/>
          <pin id="0 1 2 3"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m_interp = LoadModelFromString(kInterpXml, error, sizeof(error));
  ASSERT_THAT(m_interp.get(), NotNull()) << error;
  MjDataPtr d_interp = MakeData(m_interp);
  mj_forward(m_interp.get(), d_interp.get());
  EXPECT_EQ(d_interp->warning[mjWARN_INERTIA].number, 0);
  ASSERT_NO_FATAL_FAILURE(check_residual(m_interp.get(), d_interp.get()));

  // 3. Stiff standalone 3D tet with nefmcon=0: solved directly by Cholesky
  // under Newton at iterations=1 without invoking iterative SGS.
  static constexpr char kStiffTetXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" iterations="1"
            tolerance="1e-10" timestep="0.002"/>
    <worldbody>
      <flexcomp name="tet" type="grid" count="3 3 3" spacing="0.04 0.04 0.04"
                pos="0 0 0.5" radius="0.002" mass="0.3" dim="3">
        <elasticity young="1e6" poisson="0.3" damping="0.01"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <pin id="0 1 2"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m_tet = LoadModelFromString(kStiffTetXml, error, sizeof(error));
  ASSERT_THAT(m_tet.get(), NotNull()) << error;
  MjDataPtr d_tet = MakeData(m_tet);
  for (int i = 0; i < m_tet->nv; i++) {
    d_tet->qvel[i] = 0.1 * mju_sin(0.7 * i + 0.2);
  }
  mj_forward(m_tet.get(), d_tet.get());
  ASSERT_EQ(d_tet->nefmcon, 0);
  EXPECT_EQ(d_tet->warning[mjWARN_INERTIA].number, 0);
  ASSERT_NO_FATAL_FAILURE(check_residual(m_tet.get(), d_tet.get()));

  // 4. Covered 2D cloth alongside a multi-DOF stiff tendon at iterations=0:
  // effCholCoversMetric routes directly to effSolveNewton without reserving or
  // filling efm_L.
  static constexpr char kClothTendonXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" iterations="0"
            tolerance="1e-10" timestep="0.002"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="4 4 1" spacing="0.05 0.05 1"
                pos="0 0 0.5" radius="0.002" mass="0.2" dim="2">
        <elasticity young="1e4" poisson="0.2" thickness="0.002"
                    elastic2d="both" damping="0.01"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <pin id="0 3"/>
      </flexcomp>
      <body pos="1 0 0.5">
        <joint name="j1" type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.02" mass="0.2" contype="0" conaffinity="0"/>
      </body>
      <body pos="1.2 0 0.5">
        <joint name="j2" type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.02" mass="0.2" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t" stiffness="1e5" damping="10">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="-1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  MjModelPtr m_ten = LoadModelFromString(kClothTendonXml, error, sizeof(error));
  ASSERT_THAT(m_ten.get(), NotNull()) << error;
  MjDataPtr d_ten = MakeData(m_ten);
  d_ten->qpos[m_ten->nq - 2] = 0.05;
  mj_forward(m_ten.get(), d_ten.get());
  // effChol not reserved when effSolveNewton runs (1-word EFF_NOMF_TAG).
  ASSERT_EQ(d_ten->nefmL, 1);
  EXPECT_EQ(d_ten->efm_L[0], -3);
  ASSERT_GT(d_ten->nefmT, 0);
  EXPECT_EQ(d_ten->warning[mjWARN_INERTIA].number, 0);
  ASSERT_NO_FATAL_FAILURE(check_residual(m_ten.get(), d_ten.get()));
}

// Moving rigid partners in passive flex contact:
// 1. Exact (M + S) qacc_smooth = rhs residual under Newton (sparse and dense)
//    and CG with friction, ensuring effCholCoversMetric falls through to
//    effSolveNewton when a contact spans covered flex and uncovered body DOFs.
// 2. mjd_freeGyroJoints excludes a free body in active passive flex contact and
//    re-includes it once separated.
// 3. mjd_flexContactStiffness scales by the lighter moving rigid body via
//    1 / body_invweight0, and falls back to body_subtreemass when a pure-hinge
//    body has its CoM on the hinge axis (body_invweight0 == 0).
TEST_F(MetricTest, PassiveFlexContactMovingBodyMetric) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" iterations="1"
            tolerance="1e-10" timestep="0.002"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.008" mass="0.36" dim="2">
        <contact selfcollide="none" passive="true" condim="3" friction="0.6"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0.01"/>
        <pin id="0 2 6 8"/>
      </flexcomp>
      <body name="light_ball" pos="0 0 0.218">
        <freejoint name="ball_jnt"/>
        <geom type="sphere" size="0.015" mass="0.002" condim="3"
              friction="0.6"/>
      </body>
      <body name="hinge_bar" pos="0.04 0 0.218">
        <joint name="bar_jnt" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 -0.01 0 0 0.01" size="0.01"
              mass="0.05" condim="3" friction="0.6"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  int ball_jnt = mj_name2id(m.get(), mjOBJ_JOINT, "ball_jnt");
  int ball_dof = m->jnt_dofadr[ball_jnt];
  int ball_qpos = m->jnt_qposadr[ball_jnt];
  int ball_body = mj_name2id(m.get(), mjOBJ_BODY, "light_ball");
  int bar_body = mj_name2id(m.get(), mjOBJ_BODY, "hinge_bar");

  // Confirm test preconditions: ball is much lighter than a cloth vertex
  // (0.002 vs 0.04 kg), and hinge_bar has CoM on its hinge axis.
  ASSERT_GT(m->body_invweight0[2 * ball_body], 0);
  ASSERT_EQ(m->body_invweight0[2 * bar_body], 0);
  ASSERT_GT(m->body_subtreemass[bar_body], 0);

  // Give tangential and angular velocities so friction rows are active.
  d->qvel[ball_dof + 0] = 0.2;
  d->qvel[ball_dof + 4] = 1.0;
  d->qvel[m->nv - 1] = 0.5;
  mj_forward(m.get(), d.get());

  ASSERT_GT(d->nefmcon, 0);
  EXPECT_EQ(d->nefc, 0);
  EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);

  // Check exact Newton residual: (M + S) qacc_smooth == qfrc_smooth + efm_c.
  int nv = m->nv;
  std::vector<mjtNum> lhs(nv, 0), rhs(nv, 0);
  mj_mulM(m.get(), d.get(), lhs.data(), d->qacc_smooth);
  mj_effMulAdd(m.get(), d.get(), lhs.data(), d->qacc_smooth, /*flg_contact=*/1);
  mju_add(rhs.data(), d->qfrc_smooth, d->efm_c, nv);
  mjtNum err2 = 0, rhs2 = 0;
  for (int i = 0; i < nv; i++) {
    mjtNum diff = lhs[i] - rhs[i];
    err2 += diff * diff;
    rhs2 += rhs[i] * rhs[i];
  }
  EXPECT_LT(mju_sqrt(err2 / mju_max(mjMINVAL, rhs2)), MjTol(1e-10, 1e-3));

  // Dense Jacobian path matches sparse Newton solution.
  m->opt.jacobian = mjJAC_DENSE;
  MjDataPtr d_dense = MakeData(m);
  mju_copy(d_dense->qvel, d->qvel, nv);
  mj_forward(m.get(), d_dense.get());
  EXPECT_EQ(d_dense->warning[mjWARN_INERTIA].number, 0);
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(d_dense->qacc_smooth[i], d->qacc_smooth[i],
                MjTol(1e-9, 1e-2) * mju_max(1.0, mju_abs(d->qacc_smooth[i])));
  }
  m->opt.jacobian = mjJAC_AUTO;

  // Stiffness of light_ball contact is scaled by the ball's effective mass
  // (0.002 kg), not the much heavier cloth vertex mass (~0.04 kg).
  bool checked_ball_k = false;
  for (int i = 0; i < d->ncon; i++) {
    const mjContact* con = d->contact + i;
    if (con->exclude != 4) continue;
    int g = con->geom[0] >= 0 ? con->geom[0] : con->geom[1];
    if (g >= 0 && m->geom_bodyid[g] == ball_body) {
      mjtNum k = mjd_flexContactStiffness(m.get(), d.get(), con, nullptr,
                                          nullptr, nullptr, nullptr);
      mjtNum expected_k =
          mjFLEXCONTACT_OMEGA2 / m->body_invweight0[2 * ball_body];
      EXPECT_NEAR(k, expected_k, MjTol(1e-6, 1e-2) * expected_k);
      checked_ball_k = true;
    }
  }
  EXPECT_TRUE(checked_ball_k);

  // mjd_freeGyroJoints excludes ball_jnt while in active passive contact...
  std::vector<int> gyro_jnts(m->ntree);
  int ng = mjd_freeGyroJoints(m.get(), d.get(), gyro_jnts.data());
  for (int k = 0; k < ng; k++) {
    EXPECT_NE(gyro_jnts[k], ball_jnt);
  }

  // ...and includes ball_jnt again once lifted out of contact.
  d->qpos[ball_qpos + 2] = 0.5;
  mj_forward(m.get(), d.get());
  ng = mjd_freeGyroJoints(m.get(), d.get(), gyro_jnts.data());
  bool found_ball = false;
  for (int k = 0; k < ng; k++) {
    if (gyro_jnts[k] == ball_jnt) found_ball = true;
  }
  EXPECT_TRUE(found_ball);

  // Verify pure-hinge CoM-on-axis fallback (body_invweight0 == 0) produces
  // positive stiffness against a pinned flex corner.
  mjContact synthetic_con = {};
  synthetic_con.geom[0] = m->body_geomadr[bar_body];
  synthetic_con.geom[1] = -1;
  synthetic_con.flex[0] = -1;
  synthetic_con.flex[1] = 0;
  synthetic_con.elem[0] = -1;
  synthetic_con.elem[1] = -1;
  synthetic_con.vert[0] = -1;
  synthetic_con.vert[1] = 0;  // pinned vertex (flex mass == 0)
  mjtNum k_bar = mjd_flexContactStiffness(m.get(), d.get(), &synthetic_con,
                                          nullptr, nullptr, nullptr, nullptr);
  EXPECT_NEAR(
      k_bar, mjFLEXCONTACT_OMEGA2 * m->body_subtreemass[bar_body],
      MjTol(1e-6, 1e-2) * mjFLEXCONTACT_OMEGA2 * m->body_subtreemass[bar_body]);
}

// Verify that aggregated passive-contact CSR (d->efm_conK) matches the raw
// rank-1 contact rows to machine precision across mj_effMulAdd,
// mj_effMulAddIsland, mj_effLower, mj_effPrecFold, mj_forwardSkip(mjSTAGE_POS),
// mj_copyData, dense Jacobians, and multithreaded island solves.
TEST_F(MetricTest, ContactAggregationExactness) {
  struct Case {
    const char* name;
    const char* xml;
    int steps;
    bool use_threadpool;
    bool expect_asleep;
    bool expect_compressed;
  };
  static const Case cases[] = {
      {"trilinear_rotated_box",
       R"(
       <mujoco>
         <option timestep="0.002" integrator="discrete" solver="CG" tolerance="1e-10"/>
         <worldbody>
           <geom type="plane" size="2 2 0.1" condim="3"/>
           <body name="box" pos="0 0 0.155">
             <freejoint/>
             <geom type="box" size="0.12 0.12 0.05" mass="1.0" condim="3"/>
           </body>
           <flexcomp name="pad" type="grid" count="7 7 3" cellcount="2 2 1"
                     spacing="0.03 0.03 0.04" radius="0.005" dim="3" mass="0.5"
                     pos="0 0 0.055" euler="15 25 35" dof="trilinear">
             <contact selfcollide="none" passive="true" condim="3"/>
             <elasticity young="5e3" poisson="0.2" damping="0.01"/>
           </flexcomp>
         </worldbody>
       </mujoco>
       )",
       5, false, false, true},
      {"quadratic_friction_box",
       R"(
       <mujoco>
         <option timestep="0.001" integrator="discrete" solver="Newton" tolerance="1e-10"/>
         <worldbody>
           <geom type="plane" size="2 2 0.1" condim="3"/>
           <body name="box" pos="0 0 0.125">
             <freejoint/>
             <geom type="box" size="0.12 0.12 0.05" mass="1.0" condim="3"/>
           </body>
           <flexcomp name="pad" type="grid" count="7 7 3" cellcount="1 1 1"
                     spacing="0.03 0.03 0.04" radius="0.005" dim="3" mass="0.5"
                     pos="0 0 0.04" dof="quadratic">
             <contact selfcollide="none" passive="true" condim="3"/>
             <elasticity young="5e3" poisson="0.2" damping="0.01"/>
           </flexcomp>
         </worldbody>
       </mujoco>
       )",
       5, false, false, true},
      {"multi_island_net_sphere",
       R"(
       <mujoco>
         <option timestep="0.002" integrator="discrete" solver="CG" tolerance="1e-10"/>
         <worldbody>
           <geom type="plane" size="5 5 .1"/>
           <flexcomp name="net" type="grid" dim="2" count="5 5 1" spacing=".04 .04 1"
                     radius=".004" mass=".1" pos="0 0 .2">
             <contact passive="true"/>
             <edge equality="true"/>
             <pin id="0 4 20 24"/>
           </flexcomp>
           <body pos="0.02 0.02 0.225">
             <freejoint/>
             <geom type="sphere" size=".02" mass=".05"/>
           </body>
           <body pos="2 0 .05">
             <freejoint/>
             <geom type="box" size=".05 .05 .05" mass=".2"/>
           </body>
         </worldbody>
       </mujoco>
       )",
       80, true, false, false},
      {"articulated_gripper_trilinear",
       R"(
       <mujoco>
         <option timestep="0.002" integrator="discrete" solver="Newton" tolerance="1e-10"/>
         <worldbody>
           <body name="hand" pos="0 0 0.115">
             <joint name="lift" type="slide" axis="0 0 1"/>
             <geom type="box" size="0.02 0.02 0.02" mass="0.5" contype="0" conaffinity="0"/>
             <flexcomp name="pad" type="grid" count="5 5 3" cellcount="1 1 1"
                       spacing="0.03 0.03 0.03" radius="0.005" dim="3" mass="0.3"
                       pos="0 0 -0.09" dof="trilinear">
               <contact selfcollide="none" passive="true" condim="3"/>
               <elasticity young="3e3" poisson="0.2" damping="0.01"/>
               <pin id="1 3 5 7"/>
             </flexcomp>
           </body>
           <geom type="plane" size="2 2 0.1" condim="3"/>
         </worldbody>
       </mujoco>
       )",
       5, false, false, true},
      {"dense_jacobian_trilinear",
       R"(
       <mujoco>
         <option timestep="0.002" integrator="discrete" solver="CG"
                 jacobian="dense" tolerance="1e-10"/>
         <worldbody>
           <geom type="plane" size="2 2 0.1" condim="3"/>
           <body name="box" pos="0 0 0.125">
             <freejoint/>
             <geom type="box" size="0.12 0.12 0.05" mass="1.0" condim="3"/>
           </body>
           <flexcomp name="pad" type="grid" count="5 5 3" cellcount="1 1 1"
                     spacing="0.03 0.03 0.04" radius="0.005" dim="3" mass="0.5"
                     pos="0 0 0.04" dof="trilinear">
             <contact selfcollide="none" passive="true" condim="3"/>
             <elasticity young="5e3" poisson="0.2" damping="0.01"/>
           </flexcomp>
         </worldbody>
       </mujoco>
       )",
       5, false, false, true},
      {"sleep_trilinear_with_sleeper",
       R"(
       <mujoco>
         <option timestep="0.002" integrator="discrete" solver="CG" tolerance="1e-10">
           <flag sleep="enable"/>
         </option>
         <worldbody>
           <geom type="plane" size="2 2 0.1" condim="3"/>
           <body name="sleeper" pos="1.5 0 0.5" sleep="init">
             <freejoint/>
             <geom type="sphere" size="0.05" mass="0.5" contype="0" conaffinity="0"/>
           </body>
           <body name="box" pos="0 0 0.125">
             <freejoint/>
             <geom type="box" size="0.12 0.12 0.05" mass="1.0" condim="3"/>
           </body>
           <flexcomp name="pad" type="grid" count="7 7 3" cellcount="1 1 1"
                     spacing="0.03 0.03 0.04" radius="0.005" dim="3" mass="0.5"
                     pos="0 0 0.04" dof="trilinear">
             <contact selfcollide="none" passive="true" condim="3"/>
             <elasticity young="5e3" poisson="0.2" damping="0.01"/>
           </flexcomp>
         </worldbody>
       </mujoco>
       )",
       5, false, true, true},
  };

  for (const Case& tc : cases) {
    SCOPED_TRACE(tc.name);
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(tc.xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    if (tc.use_threadpool) {
      mju_threadpool(d.get(), 2);
    }

    // Seed tangential velocity on awake DOFs so friction rows are active.
    for (int i = 0; i < m->nv; i++) {
      if (!tc.expect_asleep || d->tree_awake[m->dof_treeid[i]]) {
        d->qvel[i] = 0.05 * ((i % 3) - 1);
      }
    }
    for (int s = 0; s < tc.steps; s++) {
      mj_step(m.get(), d.get());
    }
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->nefmcon, 0);
    ASSERT_GT(d->nefmconK, 0);
    if (tc.expect_asleep) {
      ASSERT_LT(d->nv_awake, m->nv);
    }

    int nv = m->nv;
    std::vector<mjtNum> vec(nv);
    for (int i = 0; i < nv; i++) {
      vec[i] = mju_Halton(i + 1, 3) - 0.5;
    }

    // Compare mj_effMulAdd (with aggregated efm_conK) against raw rank-1 rows
    // (on a copy with efm_conK disabled), and check mj_copyData preserves
    // efm_conK cleanly.
    MjDataPtr d_copy(mj_copyData(nullptr, m.get(), d.get()));
    EXPECT_EQ(d_copy->nefmconK, d->nefmconK);
    MjDataPtr d_raw(mj_copyData(nullptr, m.get(), d.get()));
    d_raw->nefmconK = 0;
    d_raw->efm_conK = nullptr;

    // Also verify mj_effPrecFold matches raw rank-1 diagonal.
    int nfold = mj_effFoldDiagSize(m.get(), d.get(), /*island=*/-1);
    if (nfold > 0) {
      std::vector<mjtNum> L_agg(nfold), L_raw(nfold);
      EXPECT_EQ(mj_effPrecFold(m.get(), d.get(), L_agg.data(), nfold, -1, 0,
                               nullptr, 1, nullptr, nullptr, nullptr, nullptr),
                1);
      EXPECT_EQ(mj_effPrecFold(m.get(), d_raw.get(), L_raw.data(), nfold, -1, 0,
                               nullptr, 1, nullptr, nullptr, nullptr, nullptr),
                1);
      for (int i = 0; i < nfold; i++) {
        EXPECT_NEAR(L_agg[i], L_raw[i],
                    MjTol(1e-11, 1e-4) * mju_max(1.0, mju_abs(L_raw[i])))
            << "mj_effPrecFold mismatch at dof " << i;
      }
    }

    std::vector<mjtNum> res_agg(nv, 0), res_copy(nv, 0), res_raw(nv, 0);
    mj_effMulAdd(m.get(), d.get(), res_agg.data(), vec.data(),
                 /*flg_contact=*/1);
    mj_effMulAdd(m.get(), d_copy.get(), res_copy.data(), vec.data(),
                 /*flg_contact=*/1);
    mj_effMulAdd(m.get(), d_raw.get(), res_raw.data(), vec.data(),
                 /*flg_contact=*/1);
    mjtNum norm_raw = mju_max(1.0, mju_norm(res_raw.data(), nv));
    for (int i = 0; i < nv; i++) {
      EXPECT_NEAR(res_agg[i], res_raw[i], MjTol(1e-11, 1e-4) * norm_raw)
          << "mj_effMulAdd mismatch at dof " << i;
      EXPECT_MJTNUM_EQ(res_copy[i], res_agg[i])
          << "mj_copyData mismatch at dof " << i;
    }

    // Compare mj_effLower (global) between aggregated conK and raw rank-1.
    auto eval_lower = [&](mjData* data, int island, std::vector<mjtNum>& out) {
      int n = island >= 0 ? data->island_nv[island] : nv;
      int nr1 = 0, nR = 0, flg_conK = 0;
      int cap = mj_effLowerCap(m.get(), data, island, /*flg_addM=*/1, &nr1, &nR,
                               &flg_conK);
      std::vector<int> rownnz(n), rowadr(n), colind(cap);
      std::vector<mjtNum> val(cap);
      int nnz =
          mj_effLower(m.get(), data, island, /*flg_addM=*/1, nr1, nR, flg_conK,
                      rownnz.data(), rowadr.data(), colind.data(), val.data());
      EXPECT_LE(nnz, cap);
      out.assign(n, 0);
      std::vector<mjtNum> vloc(n);
      if (island >= 0) {
        int adr = data->island_idofadr[island];
        for (int k = 0; k < n; k++) vloc[k] = vec[data->map_idof2dof[adr + k]];
      } else {
        vloc = vec;
      }
      mju_mulSymVecSparse(out.data(), val.data(), vloc.data(), n, rownnz.data(),
                          rowadr.data(), colind.data());
    };
    std::vector<mjtNum> low_agg, low_raw;
    eval_lower(d.get(), -1, low_agg);
    eval_lower(d_raw.get(), -1, low_raw);
    EXPECT_EQ(d->efm_conK[0], 1);
    if (tc.expect_compressed) {
      const int* hdr = reinterpret_cast<const int*>(d->efm_conK + 1);
      EXPECT_LT(hdr[1], hdr[3])
          << "expected aggregated CSR nnz < raw rank-1 entries";
    }
    mjtNum norm_low = mju_max(1.0, mju_norm(low_raw.data(), nv));
    for (int i = 0; i < nv; i++) {
      EXPECT_NEAR(low_agg[i], low_raw[i], MjTol(1e-11, 1e-4) * norm_low)
          << "mj_effLower global mismatch at dof " << i;
    }

    // Compare per-island mj_effMulAddIsland and mj_effLower when islands exist.
    for (int isl = 0; isl < d->nisland; isl++) {
      int inv = d->island_nv[isl];
      int idofadr = d->island_idofadr[isl];
      std::vector<mjtNum> vloc(inv), r_agg(inv, 0), r_raw(inv, 0);
      for (int k = 0; k < inv; k++) {
        vloc[k] = vec[d->map_idof2dof[idofadr + k]];
      }
      mj_effMulAddIsland(m.get(), d.get(), r_agg.data(), vloc.data(), isl);
      mj_effMulAddIsland(m.get(), d_raw.get(), r_raw.data(), vloc.data(), isl);
      mjtNum nrm = mju_max(1.0, mju_norm(r_raw.data(), inv));
      for (int k = 0; k < inv; k++) {
        EXPECT_NEAR(r_agg[k], r_raw[k], MjTol(1e-11, 1e-4) * nrm)
            << "mj_effMulAddIsland mismatch island " << isl << " dof " << k;
      }
      std::vector<mjtNum> il_agg, il_raw;
      eval_lower(d.get(), isl, il_agg);
      eval_lower(d_raw.get(), isl, il_raw);
      mjtNum nrm_l = mju_max(1.0, mju_norm(il_raw.data(), inv));
      for (int k = 0; k < inv; k++) {
        EXPECT_NEAR(il_agg[k], il_raw[k], MjTol(1e-11, 1e-4) * nrm_l)
            << "mj_effLower island mismatch island " << isl << " dof " << k;
      }
    }

    // Verify mj_forwardSkip(mjSTAGE_POS) refreshes efm_conK cleanly in place
    // with zero arena growth and matches a fresh mj_forward.
    size_t parena_before = d->parena;
    MjDataPtr d_fresh = MakeData(m);
    mju_copy(d_fresh->qpos, d->qpos, m->nq);
    for (int i = 0; i < nv; i++) {
      if (!tc.expect_asleep || d->tree_awake[m->dof_treeid[i]]) {
        d->qvel[i] = -0.4 * d->qvel[i] + 0.08 * ((i % 5) - 2);
      }
      d_fresh->qvel[i] = d->qvel[i];
    }
    mj_forwardSkip(m.get(), d.get(), mjSTAGE_POS, 0);
    mj_forward(m.get(), d_fresh.get());
    EXPECT_EQ(d->parena, parena_before);
    for (int i = 0; i < nv; i++) {
      EXPECT_NEAR(
          d->qacc_smooth[i], d_fresh->qacc_smooth[i],
          MjTol(1e-10, 1e-3) * mju_max(1.0, mju_abs(d_fresh->qacc_smooth[i])))
          << "forwardSkip qacc_smooth mismatch at dof " << i;
    }
  }
}

// Verify edge-case contracts for passive-contact CSR aggregation:
// 1. Threaded PENDING fallback in both CG and Newton parallel island solves
//    (does not race or mutate efm_conK while d->threadlock is active).
// 2. Clean bailout under tight arena memory (nefmconK == 0, no overflow).
// 3. IPC skips efm_conK reservation (efm_conK == nullptr, nefmconK == 0).
TEST_F(MetricTest, ContactAggregationEdgeCases) {
  // 1. Threaded PENDING fallback (CG and Newton, multi-island).
  {
    static constexpr char xml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="CG"
              tolerance="1e-14" iterations="500">
        <flag warmstart="disable"/>
      </option>
      <worldbody>
        <geom type="plane" size="5 5 0.1" condim="3"/>
        <body name="box1" pos="0 0 0.125">
          <freejoint/>
          <geom type="box" size="0.12 0.12 0.05" mass="1.0" condim="3"/>
          <body name="cap" pos="0 0 0.06">
            <joint type="slide" axis="0 0 1" limited="true" range="0 0.1"/>
            <geom size="0.02" mass="0.5" contype="0" conaffinity="0"/>
          </body>
        </body>
        <flexcomp name="pad" type="grid" count="7 7 3" cellcount="1 1 1"
                  spacing="0.03 0.03 0.04" radius="0.005" dim="3" mass="0.5"
                  pos="0 0 0.04" dof="trilinear">
          <contact selfcollide="none" passive="true" condim="3"/>
          <elasticity young="5e3" poisson="0.2" damping="0.01"/>
        </flexcomp>
        <body name="box2" pos="2 0 0.045">
          <freejoint/>
          <geom type="box" size="0.05 0.05 0.05" mass="0.2" condim="3"/>
        </body>
      </worldbody>
    </mujoco>
    )";
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;

    for (int solver : {mjSOL_CG, mjSOL_NEWTON}) {
      SCOPED_TRACE(solver == mjSOL_CG ? "CG" : "Newton");
      m->opt.solver = solver;
      MjDataPtr d_single = MakeData(m);
      for (int s = 0; s < 10; s++) {
        mj_step(m.get(), d_single.get());
      }
      mj_forward(m.get(), d_single.get());
      ASSERT_GE(d_single->nisland, 2);
      ASSERT_GT(d_single->nefmcon, 0);
      ASSERT_GT(d_single->nefmconK, 0);
      ASSERT_GT(d_single->island_nefc[0], 0);
      ASSERT_GT(d_single->island_nefc[1], 0);
      EXPECT_EQ(d_single->efm_conK[0], 1);  // EFF_CONK_READY

      // With warmstart disabled, forcing EFF_CONK_PENDING (2) right before
      // parallel island mj_fwdConstraint makes workers enter effConKMulAdd
      // while d->threadlock is active; they must fall back to raw rank-1 rows
      // without mutating efm_conK.
      MjDataPtr d_threaded = MakeData(m);
      mju_threadpool(d_threaded.get(), 2);
      mju_copy(d_threaded->qpos, d_single->qpos, m->nq);
      mju_copy(d_threaded->qvel, d_single->qvel, m->nv);
      mj_forward(m.get(), d_threaded.get());
      ASSERT_GT(d_threaded->nefmconK, 0);
      d_threaded->efm_conK[0] = 2;  // EFF_CONK_PENDING
      mj_fwdConstraint(m.get(), d_threaded.get());
      EXPECT_EQ(d_threaded->efm_conK[0], 2);  // still PENDING under threadlock
      EXPECT_EQ(d_threaded->warning[mjWARN_BADQACC].number, 0);
      mjtNum norm = mju_max(1.0, mju_norm(d_single->qacc, m->nv));
      for (int i = 0; i < m->nv; i++) {
        EXPECT_NEAR(d_threaded->qacc[i], d_single->qacc[i],
                    MjTol(1e-7, 1e-3) * norm)
            << "dof " << i;
      }
    }
  }

  // 2. Tight arena memory bailout: effConKReserve skips efm_conK cleanly
  //    without starving effIslandBuild or downstream solver stack.
  {
    // Long kinematic chain resting on a single trilinear cell makes K_con dense
    // across all chain+pad DOFs (large conk_bytes) while keeping peak stack
    // small, so a tight arena fits the step cleanly while triggering bailout.
    std::string xml = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="CG"
              tolerance="1e-14" iterations="500"/>
      <worldbody>
        <geom type="plane" size="5 5 0.1" condim="3"/>
        <flexcomp name="pad" type="grid" count="7 7 3" cellcount="1 1 1"
                  spacing="0.03 0.03 0.04" radius="0.005" dim="3" mass="0.5"
                  pos="0 0 0.04" dof="trilinear">
          <contact selfcollide="none" passive="true" condim="3"/>
          <elasticity young="5e3" poisson="0.2" damping="0.01"/>
        </flexcomp>
    )";
    constexpr int kLinks = 80;
    xml +=
        "<body name=\"link0\" pos=\"0 0 0.125\">"
        "<inertial pos=\"0 0 0\" mass=\"0.01\" "
        "diaginertia=\"1e-3 1e-3 1e-3\"/>"
        "<joint name=\"slide0\" type=\"slide\" axis=\"0 0 1\" limited=\"true\" "
        "range=\"-0.0001 0.0001\" damping=\"1\"/>";
    for (int k = 1; k < kLinks; k++) {
      std::string ks = std::to_string(k);
      const char* axis = (k % 2 == 0) ? "1 0 0" : "0 1 0";
      xml += "<body name=\"link" + ks +
             "\" pos=\"0 0 0.0005\">"
             "<inertial pos=\"0 0 0\" mass=\"0.01\" "
             "diaginertia=\"1e-3 1e-3 1e-3\"/>"
             "<joint type=\"hinge\" axis=\"" +
             axis + "\" stiffness=\"100\" damping=\"10\"/>";
    }
    xml +=
        "<geom type=\"box\" size=\"0.12 0.12 0.05\" mass=\"1.0\" "
        "pos=\"0 0 -0.04\" condim=\"3\"/>";
    for (int k = 0; k < kLinks; k++) {
      xml += "</body>";
    }
    xml += "</worldbody></mujoco>";
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d_full = MakeData(m);
    // Activate the slide joint limit (nefc > 0) while keeping the end-effector
    // box in contact with the pad so K_con couples all chain + pad DOFs.
    int j_slide = mj_name2id(m.get(), mjOBJ_JOINT, "slide0");
    ASSERT_GE(j_slide, 0);
    d_full->qpos[m->jnt_qposadr[j_slide]] = -0.0002;
    d_full->maxuse_stack = 0;
    mj_forward(m.get(), d_full.get());
    ASSERT_GT(d_full->nefmconK, 0);
    ASSERT_GT(d_full->nefc, 0);

    // Measure peak stack needed during mj_forward (d_full->maxuse_stack is an
    // upper bound since it includes effConKReserve/Fill), then size arena so
    // the step fits while effConKReserve bails out under the headroom check.
    size_t conk_bytes = static_cast<size_t>(d_full->nefmconK) * sizeof(mjtNum);
    size_t base_arena = d_full->parena - conk_bytes;
    size_t need_stack = d_full->maxuse_stack;
    // Shrink narena to just above base_arena + need_stack; verify bailout.
    size_t tight_narena = (base_arena + need_stack + 256 + 7) & ~size_t{7};
    ASSERT_LT(tight_narena - base_arena, 2 * conk_bytes)
        << "test setup expects 2*conk_bytes > need_stack";
    m->narena = tight_narena;

    MjDataPtr d_tight = MakeData(m);
    mju_copy(d_tight->qpos, d_full->qpos, m->nq);
    mju_copy(d_tight->qvel, d_full->qvel, m->nv);
    mj_forward(m.get(), d_tight.get());
    EXPECT_EQ(d_tight->nefmconK, 0);
    EXPECT_EQ(d_tight->efm_conK, nullptr);
    EXPECT_EQ(d_tight->warning[mjWARN_CNSTRFULL].number, 0);
    EXPECT_EQ(d_tight->warning[mjWARN_BADQACC].number, 0);
    mjtNum norm = mju_max(1.0, mju_norm(d_full->qacc, m->nv));
    for (int i = 0; i < m->nv; i++) {
      EXPECT_NEAR(d_tight->qacc[i], d_full->qacc[i], MjTol(1e-7, 1e-3) * norm)
          << "dof " << i;
    }
  }

  // 3. IPC skips efm_conK reservation completely (no allocate-and-discard).
  {
    static constexpr char xml[] = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton">
        <flag ipc="enable"/>
      </option>
      <worldbody>
        <geom type="plane" size="2 2 0.1" condim="3"/>
        <flexcomp name="cloth" type="grid" dim="2" count="3 3 1"
                  spacing="0.04 0.04 1" radius="0.004" mass="0.09"
                  pos="0 0 0.004">
          <contact passive="true" selfcollide="none" condim="3"/>
          <elasticity young="1e3" poisson="0.2" thickness="0.002"
                      elastic2d="both" damping="0.01"/>
        </flexcomp>
      </worldbody>
    </mujoco>
    )";
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    for (int s = 0; s < 5; s++) {
      mj_step(m.get(), d.get());
    }
    mj_forward(m.get(), d.get());
    EXPECT_EQ(d->nefmconK, 0);
    EXPECT_EQ(d->efm_conK, nullptr);
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
  }
}

// Verify effContactBuild's inner stack weight cache matches the uncached
// fallback bit-for-bit on both vertex and element interpolated contacts, and
// evicts cleanly without starving EFMALLOC when arena headroom is tight.
TEST_F(MetricTest, ContactBuildWeightCacheBitExact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="CG"/>
    <worldbody>
      <geom type="plane" size="2 2 0.1" condim="3"/>
      <body name="box" pos="0 0 0.125">
        <freejoint/>
        <geom type="box" size="0.12 0.12 0.05" mass="1.0" condim="3"/>
      </body>
      <flexcomp name="pad" type="grid" count="9 9 3" cellcount="2 2 1"
                spacing="0.025 0.025 0.04" radius="0.005" dim="3" mass="0.5"
                pos="0 0 0.04" dof="trilinear">
        <contact selfcollide="none" passive="true" condim="3"/>
        <elasticity young="5e3" poisson="0.2" damping="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d_full = MakeData(m);
  mj_fwdPosition(m.get(), d_full.get());
  ASSERT_GT(d_full->ncon, 80);
  ASSERT_GT(d_full->nefmcon, 0);
  ASSERT_EQ(d_full->warning[mjWARN_CNSTRFULL].number, 0);

  // Size narena so efm_con + Pass-2 mj_jacSum scratch fit after evicting the
  // optional inner stack cache, while efm_con + cache exceeds available stack.
  size_t conk_bytes = static_cast<size_t>(d_full->nefmconK) * sizeof(mjtNum);
  size_t base_parena = d_full->parena - conk_bytes;
  size_t jac_stack = 10 * static_cast<size_t>(m->nv) * sizeof(mjtNum) + 4096;
  // Also ensure mj_fwdPosition's pre-effContactBuild stack (e.g. collision)
  // fits by taking max with a small margin; for this model base_parena already
  // exceeds collision stack so eviction triggers cleanly right before EFMALLOC.
  m->narena = (base_parena + jac_stack + 7) & ~size_t{7};

  MjDataPtr d_tight = MakeData(m);
  mj_fwdPosition(m.get(), d_tight.get());
  EXPECT_EQ(d_tight->warning[mjWARN_CNSTRFULL].number, 0);
  ASSERT_EQ(d_tight->nefmcon, d_full->nefmcon);
  for (int i = 0; i < d_full->nefmcon; i++) {
    EXPECT_EQ(d_tight->efm_con_ind[i], d_full->efm_con_ind[i]) << "ind " << i;
    EXPECT_EQ(d_tight->efm_con_val[i], d_full->efm_con_val[i]) << "val " << i;
  }

  // Sparse same-tree case: cage nodes mounted under a jointed parent share a
  // kinematic tree so Pass 1 enters mj_jacSumCount's stack-allocating path.
  // Use a tilted pad with in-gap contacts (large d->ncon, small d->nefmcon) so
  // tight arenas hit the exact Pass-1 boundary where allocating cache_adr +
  // cache_nb without reserving mj_jacSumCount scratch would overflow d->stack.
  static constexpr char same_tree_xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" jacobian="sparse"/>
    <worldbody>
      <geom type="plane" size="2 2 0.1" condim="1" margin="0.3" gap="0.3"/>
      <body name="carrier" pos="0 0 0.13" euler="10 10 0">
        <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
        <freejoint/>
        <flexcomp name="pad" type="grid" count="27 27 2" cellcount="2 2 1"
                  spacing="0.025 0.025 0.04" radius="0.005" dim="3" mass="0.5"
                  dof="trilinear">
          <contact selfcollide="none" passive="true" condim="1"/>
          <elasticity young="5e3" poisson="0.2" damping="0.01"/>
          <pin id="9"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr ms = LoadModelFromString(same_tree_xml, error, sizeof(error));
  ASSERT_THAT(ms.get(), NotNull()) << error;
  MjDataPtr ds_full = MakeData(ms);
  mj_fwdPosition(ms.get(), ds_full.get());
  ASSERT_GT(ds_full->ncon, 600);
  ASSERT_GT(ds_full->nefmcon, 0);
  ASSERT_EQ(ds_full->warning[mjWARN_CNSTRFULL].number, 0);

  size_t st_conk = static_cast<size_t>(ds_full->nefmconK) * sizeof(mjtNum);
  size_t st_base = ds_full->parena - st_conk;
  // Minimum stack needed by effContactBuild outer arrays + Pass-2 mj_jacSum
  // (including ASAN redzone margin). Sweep offsets across the Pass-1 cache
  // allocation threshold so both skip-cache and partial-cache regimes run.
  size_t st_min = 21 * static_cast<size_t>(ms->nv) * sizeof(mjtNum) +
                  3 * static_cast<size_t>(ms->nv) * sizeof(int) +
                  static_cast<size_t>(ds_full->ncon) * sizeof(mjtNum) + 4096;
  for (size_t extra : {size_t{0}, size_t{1024}, size_t{2048}, size_t{4096}}) {
    ms->narena = (st_base + st_min + extra + 7) & ~size_t{7};
    MjDataPtr ds_tight = MakeData(ms);
    mj_fwdPosition(ms.get(), ds_tight.get());
    EXPECT_EQ(ds_tight->warning[mjWARN_CNSTRFULL].number, 0)
        << "extra=" << extra;
    ASSERT_EQ(ds_tight->nefmcon, ds_full->nefmcon) << "extra=" << extra;
    for (int i = 0; i < ds_full->nefmcon; i++) {
      EXPECT_EQ(ds_tight->efm_con_ind[i], ds_full->efm_con_ind[i])
          << "extra=" << extra << " ind " << i;
      EXPECT_EQ(ds_tight->efm_con_val[i], ds_full->efm_con_val[i])
          << "extra=" << extra << " val " << i;
    }
  }
}

// Verify mj_effMulAddIsland matches mj_effMulAdd on single-island nidof==nv
// models both when no matrix-free flex exists (delegating to mj_effMulAdd with
// effCholReserved + passive contacts exercising stride-4 dense factorization)
// and when a matrix-free articulated flex shares the island (no_mf == 0).
TEST_F(MetricTest, EffMulAddIslandSingleAndMixedParity) {
  static constexpr char kXmlClothContact[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002" solver="CG">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="sphere" pos="0 0 0" size="0.12"/>
      <flexcomp name="cloth" type="grid" count="5 5 1" spacing="0.05 0.05 1"
                radius="0.005" dim="2" mass="0.2" pos="0 0 0.123">
        <contact selfcollide="none" passive="true" condim="3"/>
        <elasticity young="5e3" poisson="0.3" thickness="0.005" damping="0.01"
                    elastic2d="both"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m1 = LoadModelFromString(kXmlClothContact, error, sizeof(error));
  ASSERT_THAT(m1, NotNull()) << error;
  MjDataPtr d1 = MakeData(m1);
  for (int step = 0; step < 5; step++) {
    mj_step(m1.get(), d1.get());
  }
  mj_forward(m1.get(), d1.get());
  ASSERT_EQ(d1->nisland, 1);
  ASSERT_EQ(d1->nidof, m1->nv);
  ASSERT_GT(d1->nefmL, 0);
  ASSERT_GE(d1->efm_L[0], 0);  // effCholReserved holds

  int nv1 = m1->nv;
  std::vector<mjtNum> v1(nv1), r_full(nv1, 0), r_isl(nv1, 0);
  for (int i = 0; i < nv1; i++) {
    v1[i] = mju_Halton(i + 1, 2) - 0.5;
  }
  mj_effMulAdd(m1.get(), d1.get(), r_full.data(), v1.data(), /*flg_contact=*/1);
  mj_effMulAddIsland(m1.get(), d1.get(), r_isl.data(), v1.data(), 0);
  for (int i = 0; i < nv1; i++) {
    EXPECT_EQ(r_isl[i], r_full[i]) << "single-island cloth dof " << i;
  }

  // Also verify effChol numeric factorization solves (M + K) x = rhs cleanly.
  std::vector<mjtNum> rhs(nv1), x(nv1), Ax(nv1);
  for (int i = 0; i < nv1; i++) {
    rhs[i] = mju_Halton(i + 1, 3) - 0.5;
  }
  mj_effSolve(m1.get(), d1.get(), x.data(), rhs.data());
  mj_mulM(m1.get(), d1.get(), Ax.data(), x.data());
  mj_effMulAdd(m1.get(), d1.get(), Ax.data(), x.data(), /*flg_contact=*/1);
  mjtNum r_norm = 0, err_norm = 0;
  for (int i = 0; i < nv1; i++) {
    r_norm = mju_max(r_norm, mju_abs(rhs[i]));
    err_norm = mju_max(err_norm, mju_abs(Ax[i] - rhs[i]));
  }
  EXPECT_LE(err_norm, MjTol(1e-8, 1e-2) * r_norm);

  // Mixed simple 2D cloth + articulated (matrix-free) 2D cloth in one island:
  // mj_effMulAddIsland must still apply the matrix-free flex contribution.
  static constexpr char kXmlMixed[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002" solver="CG"/>
    <worldbody>
      <geom type="plane" size="2 2 0.01"/>
      <flexcomp name="simple_cloth" type="grid" count="3 3 1"
                spacing="0.06 0.06 1" radius="0.005" dim="2" mass="0.1"
                pos="0 0 0.004">
        <contact selfcollide="none"/>
        <elasticity young="4e3" poisson="0.3" thickness="0.005" damping="0.01"
                    elastic2d="both"/>
      </flexcomp>
      <body name="hinged" pos="0.03 0 0.012">
        <joint type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <flexcomp name="art_cloth" type="grid" count="3 3 1"
                  spacing="0.06 0.06 1" radius="0.005" dim="2" mass="0.1">
          <contact selfcollide="none"/>
          <elasticity young="4e3" poisson="0.3" thickness="0.005" damping="0.01"
                      elastic2d="both"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr m2 = LoadModelFromString(kXmlMixed, error, sizeof(error));
  ASSERT_THAT(m2, NotNull()) << error;
  MjDataPtr d2 = MakeData(m2);
  for (int i = 0; i < m2->nv; i++) {
    d2->qpos[i] += 0.003 * (mju_Halton(i + 1, 5) - 0.5);
  }
  mj_forward(m2.get(), d2.get());
  ASSERT_EQ(d2->nisland, 1);
  ASSERT_EQ(d2->nidof, m2->nv);
  ASSERT_GT(d2->nefmK, 0);

  int nv2 = m2->nv;
  std::vector<mjtNum> v2(nv2), rf2(nv2, 0), ri2(nv2, 0);
  for (int i = 0; i < nv2; i++) {
    v2[i] = mju_Halton(i + 1, 7) - 0.5;
  }
  mj_effMulAdd(m2.get(), d2.get(), rf2.data(), v2.data(), /*flg_contact=*/1);
  mj_effMulAddIsland(m2.get(), d2.get(), ri2.data(), v2.data(), 0);
  mjtNum norm2 = 0;
  for (int i = 0; i < nv2; i++) {
    norm2 = mju_max(norm2, mju_abs(rf2[i]));
  }
  ASSERT_GT(norm2, 0);
  for (int i = 0; i < nv2; i++) {
    EXPECT_NEAR(ri2[i], rf2[i], MjTol(1e-11, 1e-4) * norm2)
        << "mixed-island dof " << i;
  }
}

// mj_effSolve with tolerance="0" must not produce NaN or false mjWARN_INERTIA
TEST_F(MetricTest, EffSolveToleranceZeroNoNaNOrWarning) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" tolerance="0" timestep="0.002"/>
    <worldbody>
      <body pos="0 0 0">
        <joint name="j0" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02"
              contype="0" conaffinity="0"/>
        <body pos="0.2 0 0">
          <joint name="j1" type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02"
                contype="0" conaffinity="0"/>
          <body pos="0.2 0 0">
            <joint name="j2" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02"
                  contype="0" conaffinity="0"/>
          </body>
        </body>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t" stiffness="30" damping="1.324">
        <joint joint="j0" coef="1.0"/>
        <joint joint="j1" coef="1.3"/>
        <joint joint="j2" coef="1.6"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  MjDataPtr d = MakeData(m);

  for (mjtNum damp : {static_cast<mjtNum>(1.300), static_cast<mjtNum>(1.324)}) {
    m->tendon_damping[0] = damp;
    std::vector<mjtNum> ref(m->nv);
    m->opt.tolerance = 1e-8;
    mj_resetData(m.get(), d.get());
    for (int i = 0; i < m->nq; i++) {
      d->qpos[i] = 0.3 * mju_sin(1.0 + i);
      d->qvel[i] = mju_cos(2.0 + i);
    }
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->nefmT, 0);
    mju_copy(ref.data(), d->qacc_smooth, m->nv);

    m->opt.tolerance = 0;
    mj_resetData(m.get(), d.get());
    for (int i = 0; i < m->nq; i++) {
      d->qpos[i] = 0.3 * mju_sin(1.0 + i);
      d->qvel[i] = mju_cos(2.0 + i);
    }
    mj_forward(m.get(), d.get());
    EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);
    for (int i = 0; i < m->nv; i++) {
      EXPECT_TRUE(std::isfinite(d->qacc_smooth[i])) << "dof " << i;
      EXPECT_NEAR(d->qacc_smooth[i], ref[i], MjTol(1e-7, 1e-4)) << "dof " << i;
    }
  }
}

// Per-tree dense Cholesky blocks in mj_effPrecFold: verify exact inversion of
// M_t + S_t + J_t'*D*J_t on touched uncovered rigid trees (including fluid
// drag, joint damping, tendons, actuators, and condim=6 contacts without
// double-counting), untouched trees skipped, global SPD symmetry, sparse vs
// dense Jacobian equivalence, and island + sleep path equivalence.
TEST_F(MetricTest, EffPrecFoldUncoveredTreeBlockExactAndSymmetric) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.005"
            viscosity="0.5" density="1.2"/>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.01" condim="6"/>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing="0.08 0.08 1"
                radius="0.005" dim="2" mass="0.2" pos="0 0 0.004">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" thickness="0.005" damping="0.01"
                    elastic2d="both"/>
      </flexcomp>
      <body name="free_hit" pos="0.5 0 0.045">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
      <body name="free_air" pos="-0.5 0 1.5">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
      <body name="arm_root" pos="0 0.5 0.06">
        <joint name="j0" type="hinge" axis="0 1 0" damping="0.2" stiffness="10"/>
        <geom type="capsule" fromto="0 0 0 0.1 0 0" size="0.02" mass="0.2"
              condim="6"/>
        <body pos="0.1 0 0">
          <joint name="j1" type="hinge" axis="0 0 1" damping="0.3"
                 stiffness="15"/>
          <geom type="sphere" pos="0.08 0 0" size="0.07" mass="0.2" condim="6"/>
        </body>
      </body>
    </worldbody>
    <tendon>
      <fixed name="arm_ten" stiffness="40" damping="0.8">
        <joint joint="j0" coef="1.0"/>
        <joint joint="j1" coef="-1.5"/>
      </fixed>
    </tendon>
    <actuator>
      <position name="act_ten" tendon="arm_ten" kp="25" kv="1.2"/>
    </actuator>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  m->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d = MakeData(m);
  for (int i = 0; i < m->nv; i++) {
    d->qvel[i] = 0.2 * (mju_Halton(i + 1, 2) - 0.5);
  }
  d->ctrl[0] = 0.1;
  mj_forward(m.get(), d.get());

  int nv = m->nv;
  ASSERT_GT(d->nefmdof, 0);
  ASSERT_GT(d->nefc, 0);
  ASSERT_THAT(d->efm_fluid, NotNull());
  ASSERT_GT(d->nefmT, 0);
  ASSERT_GT(d->nefmA, 0);

  int t_hit = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "free_hit")];
  int t_air = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "free_air")];
  int t_arm = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "arm_root")];
  ASSERT_GE(t_hit, 0);
  ASSERT_GE(t_air, 0);
  ASSERT_GE(t_arm, 0);

  // Fold preconditioner (sparse J)
  int nfold = mj_effFoldDiagSize(m.get(), d.get(), /*island=*/-1);
  ASSERT_GT(nfold, nv + 1);
  std::vector<mjtNum> L(nfold);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L.data(), nfold, /*island=*/-1,
                           d->nefc, d->efc_D, /*is_sparse=*/1, d->efc_J,
                           d->efc_J_rownnz, d->efc_J_rowadr, d->efc_J_colind),
            1);
  // Exactly the two touched rigid trees (free_hit and arm_root), not free_air.
  EXPECT_EQ(static_cast<int>(L[nv]), 2);

  // Verify exactness on each touched tree t: (M + S + J'*D*J)_tt * (P * b)_t ==
  // b_t for RHS supported exclusively on tree t.
  std::vector<mjtNum> b(nv), x(nv), Ax(nv), Jx(d->nefc);
  for (int t : {t_hit, t_arm}) {
    int g0 = m->tree_dofadr[t];
    int bn = m->tree_dofnum[t];
    std::fill(b.begin(), b.end(), 0);
    for (int r = 0; r < bn; r++) {
      b[g0 + r] = mju_Halton(g0 + r + 1, 3) - 0.5;
    }
    mj_effPrecBlocks(m.get(), d.get(), x.data(), b.data(), L.data());
    // Out-of-tree DOFs must be zero.
    for (int i = 0; i < nv; i++) {
      if (i < g0 || i >= g0 + bn) {
        EXPECT_EQ(x[i], 0) << "tree " << t << " leaked into dof " << i;
      }
    }
    // Apply full operator A = M + S + J'*D*J to x.
    mj_mulM(m.get(), d.get(), Ax.data(), x.data());
    mj_effMulAdd(m.get(), d.get(), Ax.data(), x.data(), /*flg_contact=*/1);
    mj_mulJacVec(m.get(), d.get(), Jx.data(), x.data());
    for (int r = 0; r < d->nefc; r++) {
      Jx[r] *= d->efc_D[r];
    }
    std::vector<mjtNum> JtDJx(nv, 0);
    mj_mulJacTVec(m.get(), d.get(), JtDJx.data(), Jx.data());
    for (int r = 0; r < bn; r++) {
      mjtNum total = Ax[g0 + r] + JtDJx[g0 + r];
      EXPECT_NEAR(total, b[g0 + r],
                  MjTol(1e-10, 1e-3) * mju_max(1.0, mju_abs(b[g0 + r])))
          << "tree " << t << " local dof " << r;
    }
  }

  // Verify untouched tree free_air was not emitted as a block.
  {
    const mjtNum* p = L.data() + nv + 1;
    int g_air = m->tree_dofadr[t_air];
    for (int bi = 0; bi < static_cast<int>(L[nv]); bi++) {
      int loc0 = static_cast<int>(p[0]);
      int bn = static_cast<int>(p[1]);
      EXPECT_NE(loc0, g_air);
      p += 2 + bn * bn;
    }
  }

  // Verify global symmetry (u'*P*v == v'*P*u) and strict positive definiteness,
  // plus in-place aliasing safety (x == b).
  std::vector<mjtNum> u(nv), v(nv), Pu(nv), Pv(nv), Pu_alias(nv);
  for (int i = 0; i < nv; i++) {
    u[i] = mju_Halton(i + 1, 5) - 0.5;
    v[i] = mju_Halton(i + 1, 7) - 0.5;
  }
  mj_effPrecBlocks(m.get(), d.get(), Pu.data(), u.data(), L.data());
  mj_effPrecBlocks(m.get(), d.get(), Pv.data(), v.data(), L.data());
  mju_copy(Pu_alias.data(), u.data(), nv);
  mj_effPrecBlocks(m.get(), d.get(), Pu_alias.data(), Pu_alias.data(),
                   L.data());
  mjtNum uPv = mju_dot(u.data(), Pv.data(), nv);
  mjtNum vPu = mju_dot(v.data(), Pu.data(), nv);
  EXPECT_NEAR(uPv, vPu, MjTol(1e-11, 1e-4) * mju_max(1.0, mju_abs(uPv)));
  EXPECT_GT(mju_dot(u.data(), Pu.data(), nv), 0);
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(Pu_alias[i], Pu[i], MjTol(1e-13, 1e-6)) << "alias dof " << i;
  }

  // Sparse vs dense Jacobian equivalence.
  MjModelPtr m_dense(mj_copyModel(nullptr, m.get()));
  m_dense->opt.jacobian = mjJAC_DENSE;
  MjDataPtr d_dense = MakeData(m_dense);
  mju_copy(d_dense->qvel, d->qvel, nv);
  d_dense->ctrl[0] = d->ctrl[0];
  mj_forward(m_dense.get(), d_dense.get());
  int nfold_d = mj_effFoldDiagSize(m_dense.get(), d_dense.get(), /*island=*/-1);
  ASSERT_EQ(nfold_d, nfold);
  std::vector<mjtNum> L_dense(nfold_d);
  ASSERT_EQ(mj_effPrecFold(m_dense.get(), d_dense.get(), L_dense.data(),
                           nfold_d, /*island=*/-1, d_dense->nefc,
                           d_dense->efc_D, /*is_sparse=*/0, d_dense->efc_J,
                           nullptr, nullptr, nullptr),
            1);
  std::vector<mjtNum> Pu_dense(nv);
  mj_effPrecBlocks(m_dense.get(), d_dense.get(), Pu_dense.data(), u.data(),
                   L_dense.data());
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(Pu_dense[i], Pu[i],
                MjTol(1e-11, 1e-4) * mju_max(1.0, mju_abs(Pu[i])))
        << "dense vs sparse dof " << i;
  }

  // Island path + sleep: put a rigid sphere touching the cloth so they share
  // an island under sleep="enable", while a sleeping rigid sphere stays out.
  static constexpr char kXmlIsland[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.005">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 0.01" condim="6"/>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing="0.08 0.08 1"
                radius="0.005" dim="2" mass="0.2" pos="0 0 0.004">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" thickness="0.005" damping="0.01"
                    elastic2d="both"/>
      </flexcomp>
      <body name="ball_on_cloth" pos="0 0 0.05">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
      <body name="ball_sleep" pos="1.0 0 0.05" sleep="init">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mi = LoadModelFromString(kXmlIsland, error, sizeof(error));
  ASSERT_THAT(mi, NotNull()) << error;
  mi->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr di = MakeData(mi);
  mj_forward(mi.get(), di.get());
  int t_ball =
      mi->body_treeid[mj_name2id(mi.get(), mjOBJ_BODY, "ball_on_cloth")];
  int t_sleep = mi->body_treeid[mj_name2id(mi.get(), mjOBJ_BODY, "ball_sleep")];
  ASSERT_EQ(di->tree_awake[t_sleep], 0);
  int isl = di->tree_island[t_ball];
  ASSERT_GE(isl, 0);
  int inv = di->island_nv[isl];
  int inefc = di->island_nefc[isl];
  int idofadr = di->island_idofadr[isl];
  int iefcadr = di->island_iefcadr[isl];
  ASSERT_GT(inefc, 0);

  // Gather island-local dense J and efc_D, plus island qH/qHDiagInv.
  std::vector<mjtNum> iD(inefc), iJ(static_cast<size_t>(inefc) * inv, 0);
  for (int r = 0; r < inefc; r++) {
    int gr = di->map_iefc2efc[iefcadr + r];
    iD[r] = di->efc_D[gr];
    int adr = di->efc_J_rowadr[gr], nnz = di->efc_J_rownnz[gr];
    for (int a = 0; a < nnz; a++) {
      int lc = di->map_dof2idof[di->efc_J_colind[adr + a]] - idofadr;
      if (lc >= 0 && lc < inv) {
        iJ[static_cast<size_t>(r) * inv + lc] = di->efc_J[adr + a];
      }
    }
  }
  int nfold_i = mj_effFoldDiagSize(mi.get(), di.get(), isl);
  ASSERT_GT(nfold_i, inv + 1);
  std::vector<mjtNum> Li(nfold_i);
  ASSERT_EQ(mj_effPrecFold(mi.get(), di.get(), Li.data(), nfold_i, isl, inefc,
                           iD.data(), /*is_sparse=*/0, iJ.data(), nullptr,
                           nullptr, nullptr),
            1);
  EXPECT_EQ(static_cast<int>(Li[inv]), 1);

  // Gather island backbone qH for mj_effPrecIsland and compare against
  // monolithic mj_effPrecBlocks on the island DOFs.
  std::vector<int> iM_rownnz(inv), iM_rowadr(inv), iM_colind(mi->nC);
  std::vector<mjtNum> iqH(mi->nC), iqHDiagInv(inv);
  int iC = 0;
  for (int c = 0; c < inv; c++) {
    int g = di->map_idof2dof[idofadr + c];
    iM_rowadr[c] = iC;
    iM_rownnz[c] = mi->M_rownnz[g];
    iqHDiagInv[c] = di->qHDiagInv[g];
    for (int a = mi->M_rowadr[g]; a < mi->M_rowadr[g] + mi->M_rownnz[g]; a++) {
      iM_colind[iC] = di->map_dof2idof[mi->M_colind[a]] - idofadr;
      iqH[iC] = di->qH[a];
      iC++;
    }
  }
  int nfold_g = mj_effFoldDiagSize(mi.get(), di.get(), /*island=*/-1);
  std::vector<mjtNum> Lg(nfold_g);
  ASSERT_EQ(
      mj_effPrecFold(mi.get(), di.get(), Lg.data(), nfold_g, /*island=*/-1,
                     di->nefc, di->efc_D, /*is_sparse=*/1, di->efc_J,
                     di->efc_J_rownnz, di->efc_J_rowadr, di->efc_J_colind),
      1);
  // Sleeping sphere must NOT receive a tree block even in monolithic mode.
  EXPECT_EQ(static_cast<int>(Lg[mi->nv]), 1);

  std::vector<mjtNum> bg(mi->nv, 0), bi_vec(inv), xg(mi->nv), xi(inv);
  for (int c = 0; c < inv; c++) {
    mjtNum val = mju_Halton(c + 1, 11) - 0.5;
    bi_vec[c] = val;
    bg[di->map_idof2dof[idofadr + c]] = val;
  }
  mj_effPrecBlocks(mi.get(), di.get(), xg.data(), bg.data(), Lg.data());
  mj_effPrecIsland(mi.get(), di.get(), xi.data(), bi_vec.data(), isl, Li.data(),
                   iqH.data(), iqHDiagInv.data(), iM_rownnz.data(),
                   iM_rowadr.data(), iM_colind.data());
  for (int c = 0; c < inv; c++) {
    int g = di->map_idof2dof[idofadr + c];
    EXPECT_NEAR(xi[c], xg[g], MjTol(1e-11, 1e-4) * mju_max(1.0, mju_abs(xg[g])))
        << "island vs monolithic dof " << c;
  }
}

// 1D DER rod with per-edge twist DOFs coexisting with a constrained rigid body:
// rod twist trees stay handled by effTwistSolve (not overwritten by 1x1 blocks)
// while the rigid body receives its dense 6x6 block.
TEST_F(MetricTest, EffPrecFoldUncoveredTreeBlockWithRodTwist) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.005"/>
    <worldbody>
      <geom type="plane" size="2 2 0.01" condim="6"/>
      <flexcomp name="arc" type="direct" dim="1" radius="0.005" mass="0.1"
                element="0 1  1 2  2 3  3 4"
                point="0.2 0 0.1  0.19 0.06 0.1  0.16 0.12 0.1
                       0.12 0.16 0.1  0.06 0.19 0.1">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e6" shear="4e5" section="box"
                    sectionsize="0.012 0.003"/>
      </flexcomp>
      <body name="ball" pos="0 0 0.045">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  m->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nv = m->nv;
  ASSERT_GT(d->nefmdof, 0);
  ASSERT_GT(d->nefc, 0);
  int t_ball = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "ball")];
  int g_ball = m->tree_dofadr[t_ball];

  // Add synthetic efc curvature on the twist DOFs too so they would be
  // "touched" if not explicitly excluded from per-tree blocks.
  int ntw = 0;
  std::vector<int> tw_dofs;
  int nhinge = static_cast<int>(m->flex_bending[m->flex_bendingadr[0]]);
  for (int e = 0; e <= nhinge; e++) {
    int jnt = mj_rodChainTwistJnt(m.get(), 0, e);
    if (jnt >= 0) {
      tw_dofs.push_back(m->jnt_dofadr[jnt]);
      ntw++;
    }
  }
  ASSERT_GE(ntw, 2);

  int nefc_aug = d->nefc + ntw;
  std::vector<mjtNum> D_aug(nefc_aug);
  std::vector<mjtNum> J_aug(static_cast<size_t>(nefc_aug) * nv, 0);
  for (int r = 0; r < d->nefc; r++) {
    D_aug[r] = d->efc_D[r];
    int adr = d->efc_J_rowadr[r], nnz = d->efc_J_rownnz[r];
    for (int a = 0; a < nnz; a++) {
      J_aug[static_cast<size_t>(r) * nv + d->efc_J_colind[adr + a]] =
          d->efc_J[adr + a];
    }
  }
  for (int k = 0; k < ntw; k++) {
    D_aug[d->nefc + k] = 10.0;
    J_aug[static_cast<size_t>(d->nefc + k) * nv + tw_dofs[k]] = 1.0;
  }

  int nfold = mj_effFoldDiagSize(m.get(), d.get(), /*island=*/-1);
  std::vector<mjtNum> L(nfold);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L.data(), nfold, /*island=*/-1,
                           nefc_aug, D_aug.data(), /*is_sparse=*/0,
                           J_aug.data(), nullptr, nullptr, nullptr),
            1);
  // Only the 6-DOF ball gets a dense tree block; twist 1-DOF trees do not.
  EXPECT_EQ(static_cast<int>(L[nv]), 1);
  EXPECT_EQ(static_cast<int>(L[nv + 1]), g_ball);
  EXPECT_EQ(static_cast<int>(L[nv + 2]), 6);

  // Verify effTwistSolve still couples adjacent twist DOFs (tridiagonal solve).
  std::vector<mjtNum> b(nv, 0), x(nv, 0);
  b[tw_dofs[0]] = 1.0;
  mj_effPrecBlocks(m.get(), d.get(), x.data(), b.data(), L.data());
  EXPECT_GT(x[tw_dofs[0]], 0);
  EXPECT_GT(x[tw_dofs[1]], 0);  // tridiagonal coupling from twist hinge
}

// Mixed 2D cloth + condim=6 rigid spheres under discrete CG: matches discrete
// Newton accurately and converges cleanly with zero warnings.
TEST_F(MetricTest, EffPrecFoldUncoveredTreeBlockCGMatchesNewton) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" tolerance="1e-14"
            iterations="400" timestep="0.004"/>
    <worldbody>
      <geom type="plane" size="2 2 0.01" condim="6"/>
      <flexcomp name="cloth" type="grid" count="5 5 1" spacing="0.06 0.06 1"
                radius="0.005" dim="2" mass="0.2" pos="0 0 0.006">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="1e4" poisson="0.3" thickness="0.005" damping="0.01"
                    elastic2d="both"/>
      </flexcomp>
      <body name="s1" pos="-0.03 0 0.055">
        <freejoint/>
        <geom type="sphere" size="0.045" mass="0.3" condim="6"/>
      </body>
      <body name="s2" pos="0.04 0.02 0.055">
        <freejoint/>
        <geom type="sphere" size="0.045" mass="0.3" condim="6"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m_cg = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m_cg, NotNull()) << error;
  MjModelPtr m_nw(mj_copyModel(nullptr, m_cg.get()));
  m_nw->opt.solver = mjSOL_NEWTON;

  MjDataPtr d_cg = MakeData(m_cg);
  MjDataPtr d_nw = MakeData(m_nw);
  for (int step = 0; step < 10; step++) {
    mj_step(m_nw.get(), d_nw.get());
  }
  // Evaluate CG and Newton from the exact same loaded contact state.
  mju_copy(d_cg->qpos, d_nw->qpos, m_cg->nq);
  mju_copy(d_cg->qvel, d_nw->qvel, m_cg->nv);
  mj_forward(m_nw.get(), d_nw.get());
  mj_forward(m_cg.get(), d_cg.get());

  EXPECT_EQ(d_cg->warning[mjWARN_INERTIA].number, 0);
  EXPECT_GT(d_cg->nefc, 0);
  EXPECT_LT(d_cg->solver_niter[0], m_cg->opt.iterations);
  mjtNum qacc_scale = 1.0;
  for (int i = 0; i < m_cg->nv; i++) {
    qacc_scale = mju_max(qacc_scale, mju_abs(d_nw->qacc[i]));
  }
  for (int i = 0; i < m_cg->nv; i++) {
    EXPECT_NEAR(d_cg->qacc[i], d_nw->qacc[i], MjTol(1e-5, 1e-2) * qacc_scale)
        << "qacc mismatch at dof " << i;
  }
}

// Edge cases for uncovered rigid-tree blocks in mj_effPrecFold:
// 1. Cholesky-failure fallback + memmove compaction + tail zeroing.
// 2. Eligibility boundaries: >36-DOF tree excluded, mixed covered+uncovered
//    tree excluded, cap `continue` packs a smaller subsequent tree, and
//    trimmed nL = nv + 1 omits tree blocks while preserving flex fold.
// 3. Tight arena in mj_forward trims epL to nv + 1 without mjWARN_CNSTRFULL.
TEST_F(MetricTest, EffPrecFoldUncoveredTreeBlockFallbackAndBoundaries) {
  std::string xml = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.005"/>
    <worldbody>
      <geom type="plane" size="5 5 0.01" condim="6"/>
      <body name="v0" pos="0 0 0.3">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <body name="v0_child" pos="0 0 0.05">
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
          <joint name="j_mixed" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size="0.02" mass="0.1" contype="0"
                conaffinity="0"/>
        </body>
      </body>
      <body name="v1" pos="0.1 0 0.3">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
      </body>
      <body name="v2" pos="0 0.1 0.3">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
      </body>
      <body name="s1" pos="0.5 0 0.045">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
      <body name="s2" pos="0.8 0 0.045">
        <freejoint/>
        <geom type="sphere" size="0.05" mass="0.3" condim="6"/>
      </body>
      <body name="small_slider" pos="1.1 0 0.045">
        <joint name="j_small" type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.05" mass="0.3" condim="3"/>
      </body>
  )";
  // Add a 37-DOF chain (> EFF_TREE_BLK_MAX = 36) touching the floor.
  xml += R"(<body name="big_0" pos="-1.0 0 0.045">
              <joint type="hinge" axis="0 1 0"/>
              <geom type="sphere" size="0.05" mass="0.1" condim="3"/>)";
  for (int k = 1; k < 37; k++) {
    xml += "<body name=\"big_" + std::to_string(k) +
           "\" pos=\"0 0 0.02\"><joint type=\"hinge\" axis=\"0 1 0\"/>"
           "<geom type=\"sphere\" size=\"0.005\" mass=\"0.01\" "
           "contype=\"0\" conaffinity=\"0\"/>";
  }
  for (int k = 0; k < 37; k++) {
    xml += "</body>";
  }
  xml += R"(
    </worldbody>
    <deformable>
      <flex name="tri" dim="2" body="v0 v1 v2"
            vertex="0 0 0  0 0 0  0 0 0" element="0 1 2">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="5e3" poisson="0.3" thickness="0.005"
                    elastic2d="stretch" damping="0.01"/>
      </flex>
    </deformable>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  m->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nv = m->nv;
  ASSERT_GT(d->nefmdof, 0);
  ASSERT_GT(d->nefc, 0);
  int t_mix = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "v0")];
  int t_s1 = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "s1")];
  int t_s2 = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "s2")];
  int t_small = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "small_slider")];
  int t_big = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "big_0")];
  ASSERT_EQ(m->tree_dofnum[t_mix], 4);
  ASSERT_EQ(m->tree_dofnum[t_big], 37);
  int g_s1 = m->tree_dofadr[t_s1];
  int g_s2 = m->tree_dofadr[t_s2];
  int g_small = m->tree_dofadr[t_small];

  // Normal fold: s1, s2, small_slider pack; mixed tree & 37-DOF chain do not.
  int nfold = mj_effFoldDiagSize(m.get(), d.get(), /*island=*/-1);
  ASSERT_GT(nfold, nv + 1);
  std::vector<mjtNum> L(nfold);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L.data(), nfold, /*island=*/-1,
                           d->nefc, d->efc_D, /*is_sparse=*/1, d->efc_J,
                           d->efc_J_rownnz, d->efc_J_rowadr, d->efc_J_colind),
            1);
  EXPECT_EQ(static_cast<int>(L[nv]), 3);
  {
    const mjtNum* p = L.data() + nv + 1;
    std::vector<int> blk_starts;
    for (int bi = 0; bi < static_cast<int>(L[nv]); bi++) {
      blk_starts.push_back(static_cast<int>(p[0]));
      p += 2 + static_cast<int>(p[1]) * static_cast<int>(p[1]);
    }
    EXPECT_THAT(blk_starts, testing::ElementsAre(g_s1, g_s2, g_small));
  }

  // Cap `continue`: with cap = 4 (fits 1-DOF block = 3, not 6-DOF block = 38),
  // s1 and s2 are skipped via `continue` and small_slider still packs.
  int nL_cap = nv + 1 + 4;
  std::vector<mjtNum> L_cap(nL_cap);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L_cap.data(), nL_cap,
                           /*island=*/-1, d->nefc, d->efc_D, /*is_sparse=*/1,
                           d->efc_J, d->efc_J_rownnz, d->efc_J_rowadr,
                           d->efc_J_colind),
            1);
  EXPECT_EQ(static_cast<int>(L_cap[nv]), 1);
  EXPECT_EQ(static_cast<int>(L_cap[nv + 1]), g_small);
  EXPECT_EQ(static_cast<int>(L_cap[nv + 2]), 1);

  // Trimmed nL = nv + 1 omits tree blocks while preserving flex triple fold.
  std::vector<mjtNum> L_trim(nv + 1);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L_trim.data(), nv + 1,
                           /*island=*/-1, d->nefc, d->efc_D, /*is_sparse=*/1,
                           d->efc_J, d->efc_J_rownnz, d->efc_J_rowadr,
                           d->efc_J_colind),
            1);
  EXPECT_EQ(static_cast<int>(L_trim[nv]), 0);
  EXPECT_NEAR(L_trim[d->efm_dofid[0]], L[d->efm_dofid[0]], MjTol(1e-12, 1e-6));

  // Cholesky-failure fallback + memmove compaction: make s1's diagonal
  // indefinite so s1 fails Cholesky while s2 and small_slider succeed.
  int diag_s1 = m->M_rowadr[g_s1] + m->M_rownnz[g_s1] - 1;
  mjtNum saved_M = d->M[diag_s1];
  d->M[diag_s1] = -1e9;
  std::vector<mjtNum> L_fail(nfold, 7.0);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L_fail.data(), nfold,
                           /*island=*/-1, d->nefc, d->efc_D, /*is_sparse=*/1,
                           d->efc_J, d->efc_J_rownnz, d->efc_J_rowadr,
                           d->efc_J_colind),
            1);
  d->M[diag_s1] = saved_M;
  EXPECT_EQ(static_cast<int>(L_fail[nv]), 2);
  EXPECT_EQ(static_cast<int>(L_fail[nv + 1]), g_s2);
  EXPECT_EQ(static_cast<int>(L_fail[nv + 2]), 6);
  int small_off = nv + 1 + (2 + 36);
  EXPECT_EQ(static_cast<int>(L_fail[small_off]), g_small);
  EXPECT_EQ(static_cast<int>(L_fail[small_off + 1]), 1);
  int tail_start = small_off + 3;
  for (int i = tail_start; i < nfold; i++) {
    EXPECT_EQ(L_fail[i], 0) << "unzeroed tail at " << i;
  }

  // Verify s1 falls back to qHLD (same as L_trim) while s2 still uses its
  // compacted Cholesky block (same as L).
  std::vector<mjtNum> b(nv, 0), x_fail(nv), x_trim(nv), x_full(nv);
  for (int i = 0; i < 6; i++) {
    b[g_s1 + i] = mju_Halton(i + 1, 3) - 0.5;
    b[g_s2 + i] = mju_Halton(i + 1, 5) - 0.5;
  }
  mj_effPrecBlocks(m.get(), d.get(), x_fail.data(), b.data(), L_fail.data());
  mj_effPrecBlocks(m.get(), d.get(), x_trim.data(), b.data(), L_trim.data());
  mj_effPrecBlocks(m.get(), d.get(), x_full.data(), b.data(), L.data());
  for (int i = 0; i < 6; i++) {
    EXPECT_NEAR(x_fail[g_s1 + i], x_trim[g_s1 + i], MjTol(1e-12, 1e-5));
    EXPECT_NEAR(x_fail[g_s2 + i], x_full[g_s2 + i], MjTol(1e-12, 1e-5));
  }

  // Tight arena in mj_forward: build a scene with many rigid spheres so the
  // tree-block tail is large (~20 KB), then size narena so nv + 1 fits while
  // the full tree-block buffer does not. Verify zero mjWARN_CNSTRFULL and
  // matching qacc.
  std::string tight_xml = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" tolerance="1e-12"
            iterations="400" timestep="0.005"/>
    <worldbody>
      <geom type="plane" size="10 10 0.01" condim="3"/>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing="0.08 0.08 1"
                radius="0.005" dim="2" mass="0.2" pos="0 0 0.004">
        <contact selfcollide="none" condim="3"/>
        <elasticity young="5e3" poisson="0.3" thickness="0.005" damping="0.01"
                    elastic2d="both"/>
      </flexcomp>
  )";
  for (int k = 0; k < 40; k++) {
    tight_xml += "<body name=\"sp_" + std::to_string(k) + "\" pos=\"" +
                 std::to_string(0.5 + 0.2 * (k % 10)) + " " +
                 std::to_string(0.2 * (k / 10)) +
                 " 0.045\"><freejoint/><geom type=\"sphere\" size=\"0.05\" "
                 "mass=\"0.2\" condim=\"3\"/></body>";
  }
  tight_xml += "</worldbody></mujoco>";

  MjModelPtr m_ref = LoadModelFromString(tight_xml, error, sizeof(error));
  ASSERT_THAT(m_ref, NotNull()) << error;
  m_ref->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d_ref = MakeData(m_ref);
  mj_forward(m_ref.get(), d_ref.get());
  ASSERT_EQ(d_ref->warning[mjWARN_CNSTRFULL].number, 0);
  int nfold_ref = mj_effFoldDiagSize(m_ref.get(), d_ref.get(), /*island=*/-1);
  ASSERT_GT(nfold_ref, m_ref->nv + 1 + 1000);
  size_t tail_bytes =
      static_cast<size_t>(nfold_ref - (m_ref->nv + 1)) * sizeof(mjtNum);
  // Size narena below full-buffer peak by half the tree-block tail so the
  // full buffer overflows while trimming epL to nv + 1 still fits cleanly.
  size_t tight_arena = d_ref->maxuse_arena + d_ref->maxuse_stack;
  ASSERT_GT(tight_arena, tail_bytes);
  MjModelPtr m_tight(mj_copyModel(nullptr, m_ref.get()));
  m_tight->narena = tight_arena - tail_bytes / 2;
  MjDataPtr d_tight = MakeData(m_tight);
  mj_forward(m_tight.get(), d_tight.get());
  EXPECT_EQ(d_tight->warning[mjWARN_CNSTRFULL].number, 0);
  mjtNum qscale = 1.0;
  for (int i = 0; i < m_ref->nv; i++) {
    qscale = mju_max(qscale, mju_abs(d_ref->qacc[i]));
  }
  for (int i = 0; i < m_ref->nv; i++) {
    EXPECT_NEAR(d_tight->qacc[i], d_ref->qacc[i], MjTol(1e-6, 1e-2) * qscale)
        << "tight-arena qacc mismatch at dof " << i;
  }
}

// Passive flex-to-rigid contact on uncovered rigid trees (nefc == 0): verifies
// both aggregated efm_conK and raw rank-1 fallback populate the tree blocks
// and invert (M + S)_tt exactly.
TEST_F(MetricTest, EffPrecFoldUncoveredTreePassiveFlexContact) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.002"/>
    <worldbody>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.008" mass="0.36" dim="2">
        <contact selfcollide="none" passive="true" condim="3" friction="0.6"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0.01"/>
        <pin id="0 2 6 8"/>
      </flexcomp>
      <body name="light_ball" pos="0 0 0.218">
        <freejoint name="ball_jnt"/>
        <geom type="sphere" size="0.015" mass="0.002" condim="3"
              friction="0.6"/>
      </body>
      <body name="hinge_bar" pos="0.04 0 0.218">
        <joint name="bar_jnt" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 -0.01 0 0 0.01" size="0.01"
              mass="0.05" condim="3" friction="0.6"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  MjDataPtr d = MakeData(m);
  int ball_dof = m->jnt_dofadr[mj_name2id(m.get(), mjOBJ_JOINT, "ball_jnt")];
  d->qvel[ball_dof + 0] = 0.2;
  d->qvel[ball_dof + 4] = 1.0;
  d->qvel[m->nv - 1] = 0.5;
  mj_forward(m.get(), d.get());

  int nv = m->nv;
  ASSERT_GT(d->nefmdof, 0);
  ASSERT_GT(d->nefmcon, 0);
  ASSERT_EQ(d->nefc, 0);
  int t_ball = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "light_ball")];
  int t_bar = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "hinge_bar")];

  int nfold = mj_effFoldDiagSize(m.get(), d.get(), /*island=*/-1);
  ASSERT_GT(nfold, nv + 1);
  std::vector<mjtNum> L_agg(nfold), L_raw(nfold);
  ASSERT_EQ(mj_effPrecFold(m.get(), d.get(), L_agg.data(), nfold, /*island=*/-1,
                           0, nullptr, /*is_sparse=*/1, nullptr, nullptr,
                           nullptr, nullptr),
            1);
  EXPECT_EQ(static_cast<int>(L_agg[nv]), 2);

  MjDataPtr d_raw(mj_copyData(nullptr, m.get(), d.get()));
  d_raw->efm_conK = nullptr;
  ASSERT_EQ(mj_effPrecFold(m.get(), d_raw.get(), L_raw.data(), nfold,
                           /*island=*/-1, 0, nullptr, /*is_sparse=*/1, nullptr,
                           nullptr, nullptr, nullptr),
            1);
  EXPECT_EQ(static_cast<int>(L_raw[nv]), 2);
  for (int i = 0; i < nfold; i++) {
    EXPECT_NEAR(L_agg[i], L_raw[i],
                MjTol(1e-10, 1e-3) * mju_max(1.0, mju_abs(L_raw[i])))
        << "passive-contact fold mismatch at " << i;
  }

  // Exact inversion of (M + S)_tt on both uncovered trees touched only by
  // passive flex contacts.
  std::vector<mjtNum> b(nv), x(nv), Ax(nv);
  for (int t : {t_ball, t_bar}) {
    int g0 = m->tree_dofadr[t];
    int bn = m->tree_dofnum[t];
    std::fill(b.begin(), b.end(), 0);
    for (int r = 0; r < bn; r++) {
      b[g0 + r] = mju_Halton(g0 + r + 1, 3) - 0.5;
    }
    mj_effPrecBlocks(m.get(), d.get(), x.data(), b.data(), L_agg.data());
    mj_mulM(m.get(), d.get(), Ax.data(), x.data());
    mj_effMulAdd(m.get(), d.get(), Ax.data(), x.data(), /*flg_contact=*/1);
    for (int r = 0; r < bn; r++) {
      EXPECT_NEAR(Ax[g0 + r], b[g0 + r],
                  MjTol(1e-10, 1e-3) * mju_max(1.0, mju_abs(b[g0 + r])))
          << "passive-contact tree " << t << " dof " << r;
    }
  }
}

// Verify effShiftFlexCSR matches the matrix-free flex shift across all
// branches: uniform damping, distinct per-flex damping, shared-body damping
// conflict, 1D rod bailout (damped and undamped curved DER), and mixed
// assembled + matrix-free.
TEST_F(MetricTest, EffShiftFlexCSRBranches) {
  auto verify_shift = [](const char* xml, const char* label, bool expect_csr,
                         bool expect_mf) {
    char error[1024] = {0};
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << label << ": " << error;
    MjDataPtr d = MakeData(m);
    for (int i = 0; i < m->nv; i++) {
      d->qvel[i] = 0.5 * (mju_Halton(i + 1, 3) - 0.5);
    }
    mj_step(m.get(), d.get());
    for (int i = 0; i < m->nv; i++) {
      d->qvel[i] = 0.5 * (mju_Halton(i + 1, 5) - 0.5);
    }
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->efm_active, 1) << label;
    ASSERT_GT(d->nefmK, 0) << label;
    ASSERT_GT(d->nefmdof, 0) << label;

    // Reference: force matrix-free shift path by clearing d_ref->nefmK.
    MjDataPtr d_ref(mj_copyData(nullptr, m.get(), d.get()));
    d_ref->nefmK = 0;
    mj_effShift(m.get(), d_ref.get());

    // Confirm efm_c is non-trivial and matches reference across all DOFs.
    mjtNum max_ref = 0;
    mjtNum max_unassembled_ref = 0;
    for (int i = 0; i < m->nv; i++) {
      mjtNum abs_ref = mju_abs(d_ref->efm_c[i]);
      max_ref = mju_max(max_ref, abs_ref);
      if (d->efm_K_rownnz[i] == 0) {
        max_unassembled_ref = mju_max(max_unassembled_ref, abs_ref);
      }
      EXPECT_NEAR(d->efm_c[i], d_ref->efm_c[i],
                  MjTol(1e-11, 1e-4) * mju_max(1.0, abs_ref))
          << label << " dof " << i;
    }
    EXPECT_GT(max_ref, 1e-4) << label;
    if (expect_mf) {
      EXPECT_GT(max_unassembled_ref, 1e-4) << label;
    }

    // Probe: scale efm_K_val by 2 to verify whether effShiftFlexCSR took the
    // CSR path or bailed out to matrix-free.
    MjDataPtr d_probe(mj_copyData(nullptr, m.get(), d.get()));
    mju_scl(d_probe->efm_K_val, d_probe->efm_K_val, 2.0, d_probe->nefmK);
    mj_effShift(m.get(), d_probe.get());
    mjtNum max_probe_diff = 0;
    for (int i = 0; i < m->nv; i++) {
      max_probe_diff =
          mju_max(max_probe_diff, mju_abs(d_probe->efm_c[i] - d->efm_c[i]));
    }
    if (expect_csr) {
      EXPECT_GT(max_probe_diff, 1e-4) << label << " expected CSR path";
    } else {
      EXPECT_EQ(max_probe_diff, 0) << label << " expected CSR bailout";
    }
  };

  // 1. Uniform damping across two assembled flexes (2D cloth + 3D trilinear).
  verify_shift(R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002"/>
    <worldbody>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.005" mass="0.2" dim="2">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0.01"/>
        <pin id="0"/>
      </flexcomp>
      <flexcomp name="b" type="grid" count="2 2 2" spacing="0.05 0.05 0.05"
                pos="0.4 0 0.2" radius="0.005" mass="0.2" dim="3"
                dof="trilinear" cellcount="1 1 1">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" damping="0.01"/>
        <pin id="0"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )",
               "uniform_damping", /*expect_csr=*/true,
               /*expect_mf=*/false);

  // 2. Distinct damping across two assembled flexes.
  verify_shift(R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002"/>
    <worldbody>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.005" mass="0.2" dim="2">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0.01"/>
        <pin id="0"/>
      </flexcomp>
      <flexcomp name="b" type="grid" count="2 2 2" spacing="0.05 0.05 0.05"
                pos="0.4 0 0.2" radius="0.005" mass="0.2" dim="3"
                dof="trilinear" cellcount="1 1 1">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" damping="0.03"/>
        <pin id="0"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )",
               "distinct_damping", /*expect_csr=*/true,
               /*expect_mf=*/false);

  // 3. Shared-body damping conflict bailout: two differently-damped flexes
  // sharing a 3-slide vertex body.
  verify_shift(R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002"/>
    <worldbody>
      <body name="v0" pos="0 0 0.2">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="v1" pos="0.1 0 0.2">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="v2" pos="0 0.1 0.2">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="v3" pos="-0.1 0 0.2">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f0" dim="2" body="v0 v1 v2" vertex="0 0 0  0 0 0  0 0 0"
            element="0 1 2" radius="0.005">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="stretch" damping="0.01"/>
      </flex>
      <flex name="f1" dim="2" body="v0 v2 v3" vertex="0 0 0  0 0 0  0 0 0"
            element="0 1 2" radius="0.005">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="stretch" damping="0.04"/>
      </flex>
    </deformable>
  </mujoco>
  )",
               "shared_body_conflict", /*expect_csr=*/false,
               /*expect_mf=*/false);

  // 4. Damped 1D rod bailout alongside an assembled 2D cloth.
  verify_shift(R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002"/>
    <worldbody>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.005" mass="0.2" dim="2">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0.01"/>
        <pin id="0"/>
      </flexcomp>
      <flexcomp name="rod" type="grid" count="5 1 1" spacing="0.05 1 1"
                pos="0.4 0 0.2" radius="0.004" mass="0.05" dim="1">
        <contact selfcollide="none"/>
        <elasticity young="1e5" damping="0.01" section="circle"/>
        <pin id="0 1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )",
               "damped_1d_rod", /*expect_csr=*/false,
               /*expect_mf=*/false);

  // 5. Undamped curved 1D DER rod with torsion (shear > 0) bailout alongside an
  // assembled 2D cloth: d->efm_K includes the torsion block while the
  // matrix-free shift drops it when scale <= 0, so effShiftFlexCSR must bail.
  verify_shift(R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002"/>
    <worldbody>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.005" mass="0.2" dim="2">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0"/>
        <pin id="0"/>
      </flexcomp>
      <flexcomp name="coil" type="direct" dim="1" pos="0.4 0 0.2" radius="0.005"
                mass="0.05"
                point="0.05 0 0  0.035 0.035 0.01  0 0.05 0.02
                       -0.035 0.035 0.03  -0.05 0 0.04  -0.035 -0.035 0.05"
                element="0 1  1 2  2 3  3 4  4 5">
        <contact selfcollide="none"/>
        <elasticity young="1e6" shear="3e5" damping="0"/>
        <pin id="0 1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )",
               "undamped_curved_1d_rod_torsion", /*expect_csr=*/false,
               /*expect_mf=*/false);

  // 6. Mixed assembled (2D cloth) + matrix-free (jointed-parent trilinear),
  // under CG so simple CSR assembly runs alongside matrix-free fallback.
  verify_shift(R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.002"/>
    <worldbody>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.05 0.05 1"
                pos="0 0 0.2" radius="0.005" mass="0.2" dim="2">
        <contact selfcollide="none"/>
        <elasticity young="5e3" poisson="0.2" thickness="2e-3"
                    elastic2d="both" damping="0.01"/>
        <pin id="0"/>
      </flexcomp>
      <body name="arm" pos="0.4 0 0.2">
        <joint type="hinge" axis="0 1 0"/>
        <geom type="box" size="0.02 0.02 0.02" mass="0.1"/>
        <flexcomp name="pad" type="grid" count="2 2 2" spacing="0.04 0.04 0.04"
                  pos="0.05 0 0" radius="0.004" mass="0.1" dim="3"
                  dof="trilinear" cellcount="1 1 1">
          <contact selfcollide="none"/>
          <elasticity young="5e3" poisson="0.2" damping="0.02"/>
          <pin id="0"/>
        </flexcomp>
      </body>
    </worldbody>
  </mujoco>
  )",
               "mixed_assembled_and_matrix_free", /*expect_csr=*/true,
               /*expect_mf=*/true);
}

// Verify lazy effCholReserve lifecycle: deferred past mj_effBuild on
// constrained steps (holding EFF_ISLAND_TAG or NULL), allocated and factored
// on first demand with no redundant re-allocation across mj_forwardSkip, safe
// under mj_copyData, tight arenas, and multi-threaded island dispatch.
TEST_F(MetricTest, LazyEffCholLifecycle) {
  static constexpr char kTwoSheetsXml[] = R"(
  <mujoco>
    <option integrator="discrete" solver="Newton" timestep="0.002"
            viscosity="0.5" tolerance="1e-10"/>
    <worldbody>
      <flexcomp name="c0" type="grid" count="5 5 1" spacing="0.04 0.04 0.04"
                pos="-0.3 0 0.5" radius="0.005" dim="2" mass="0.3">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <edge equality="true"/>
        <elasticity young="5e3" poisson="0.2" damping="0.02" elastic2d="bend"
                    thickness="0.005"/>
      </flexcomp>
      <flexcomp name="c1" type="grid" count="5 5 1" spacing="0.04 0.04 0.04"
                pos="0.3 0 0.5" radius="0.005" dim="2" mass="0.3">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <edge equality="true"/>
        <elasticity young="5e3" poisson="0.2" damping="0.02" elastic2d="bend"
                    thickness="0.005"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kTwoSheetsXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  m->opt.tolerance = MjTol(1e-10, 1e-4);

  // 1. Constrained discrete Newton skips effCholReserve: efm_L holds per-island
  // lists (EFF_ISLAND_TAG = -1) with islands enabled, and NULL when disabled.
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nisland, 2);
  ASSERT_GT(d->nefmL, 0);
  EXPECT_EQ(d->efm_L[0], -1);
  int nefmL_island = d->nefmL;
  mjtSize parena_island = d->parena;

  // mj_copyData copies the unreserved island-list state cleanly.
  MjDataPtr d_copy(mj_copyData(nullptr, m.get(), d.get()));
  ASSERT_EQ(d_copy->nefmL, nefmL_island);
  EXPECT_EQ(d_copy->efm_L[0], -1);

  // Demanding qacc_smooth lazily reserves and fills effChol once, preserving
  // exact (M + S) x = b residual.
  mj_fwdAcceleration(m.get(), d.get());
  ASSERT_GT(d->nefmL, nefmL_island);
  EXPECT_EQ(d->efm_L[0], 1);
  EXPECT_EQ(d->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(d->warning[mjWARN_INERTIA].number, 0);
  const mjtNum* chol_ptr = d->efm_L;
  int chol_len = d->nefmL;
  mjtSize parena_after_chol = d->parena;
  EXPECT_GT(parena_after_chol, parena_island);

  // Re-running from mjSTAGE_POS invalidates and re-factors effChol in place
  // without re-reserving or growing d->parena.
  for (int i = 0; i < m->nv; i++) {
    d->qvel[i] = 0.2 * (mju_Halton(i + 1, 3) - 0.5);
  }
  mj_forwardSkip(m.get(), d.get(), mjSTAGE_POS, /*skipsensor=*/1);
  EXPECT_EQ(d->efm_L, chol_ptr);
  EXPECT_EQ(d->nefmL, chol_len);
  EXPECT_EQ(d->efm_L[0], 2);  // invalidated by viscosity update, not re-filled
  EXPECT_EQ(d->parena, parena_after_chol);
  mj_fwdAcceleration(m.get(), d.get());
  EXPECT_EQ(d->efm_L, chol_ptr);
  EXPECT_EQ(d->nefmL, chol_len);
  EXPECT_EQ(d->efm_L[0], 1);
  EXPECT_EQ(d->parena, parena_after_chol);

  // Transitioning the unreserved copy via coldstart mj_forwardSkip(mjSTAGE_VEL)
  // triggers lazy effCholReserve and matches d->qacc_smooth.
  m->opt.disableflags |= mjDSBL_WARMSTART;
  for (int i = 0; i < m->nv; i++) {
    d_copy->qvel[i] = d->qvel[i];
  }
  mj_forwardSkip(m.get(), d_copy.get(), mjSTAGE_POS, /*skipsensor=*/1);
  ASSERT_EQ(d_copy->nefmL, chol_len);
  EXPECT_EQ(d_copy->efm_L[0], 1);
  for (int i = 0; i < m->nv; i++) {
    EXPECT_MJTNUM_EQ(d_copy->qacc_smooth[i], d->qacc_smooth[i]);
  }
  m->opt.disableflags &= ~mjDSBL_WARMSTART;

  // 2. Multi-threaded constrained Newton skips effCholReserve on both islands
  // and matches single-threaded qacc identically without racing.
  MjDataPtr d_thr = MakeData(m);
  mju_threadpool(d_thr.get(), 2);
  MjDataPtr d_ref = MakeData(m);
  for (int step = 0; step < 5; step++) {
    mj_step(m.get(), d_thr.get());
    mj_step(m.get(), d_ref.get());
    ASSERT_GT(d_thr->nefmL, 0);
    EXPECT_EQ(d_thr->efm_L[0], -1);
  }
  for (int i = 0; i < m->nv; i++) {
    EXPECT_MJTNUM_EQ(d_thr->qacc[i], d_ref->qacc[i]);
  }

  // 3. Monolithic (islands disabled) caches the 1-word EFF_NOMF_TAG (-3)
  // sentinel until demanded; tight-arena exhaustion warns cleanly and flips it
  // in place to EFF_CHOL_FAILED_NOMF (-4) so repeated mj_effPrec calls do not
  // re-run symbolic analysis or overflow.
  m->opt.disableflags |= mjDSBL_ISLAND;
  MjDataPtr d_mono = MakeData(m);
  mj_forward(m.get(), d_mono.get());
  ASSERT_EQ(d_mono->nefmL, 1);
  EXPECT_EQ(d_mono->efm_L[0], -3);

  mjtSize full_eff_parena = d_mono->parena;
  std::vector<mjtNum> b(m->nv, 1.0), x(m->nv, 0.0);
  mj_effPrec(m.get(), d_mono.get(), x.data(), b.data());
  ASSERT_GT(d_mono->nefmL, 0);
  EXPECT_EQ(d_mono->efm_L[0], 1);
  mjtSize chol_delta = d_mono->parena - full_eff_parena;
  ASSERT_GT(chol_delta, 0);

  MjDataPtr d_tight = MakeData(m);
  mj_forward(m.get(), d_tight.get());
  ASSERT_EQ(d_tight->nefmL, 1);
  ASSERT_EQ(d_tight->efm_L[0], -3);
  // Leave room for the backbone preconditioner, not effChol.
  d_tight->narena = d_tight->parena + m->nv * sizeof(mjtNum) * 16 + 4096;
  d_tight->maxuse_arena = d_tight->parena;
  MockWarningHandler warning_handler;
  warning_handler.ExpectWarnings("Insufficient arena memory");
  mj_effPrec(m.get(), d_tight.get(), x.data(), b.data());
  int warn_after_first = d_tight->warning[mjWARN_CNSTRFULL].number;
  EXPECT_GT(warn_after_first, 0);
  ASSERT_EQ(d_tight->nefmL, 1);
  EXPECT_EQ(d_tight->efm_L[0], -4);
  // Subsequent calls hit the cached sentinel without emitting new warnings.
  mj_effPrec(m.get(), d_tight.get(), x.data(), b.data());
  EXPECT_EQ(d_tight->warning[mjWARN_CNSTRFULL].number, warn_after_first);
  EXPECT_LE(d_tight->maxuse_arena, d_tight->narena);
  for (int i = 0; i < m->nv; i++) {
    EXPECT_TRUE(std::isfinite(x[i]));
  }

  // 4. Per-island tight-arena failure keeps the EFF_ISLAND_TAG buffer valid and
  // caches the failure bit so repeated mj_effPrec calls do not re-warn.
  m->opt.disableflags &= ~mjDSBL_ISLAND;
  MjDataPtr d_isl_tight = MakeData(m);
  mj_forward(m.get(), d_isl_tight.get());
  ASSERT_GT(d_isl_tight->nefmL, 1);
  ASSERT_EQ(d_isl_tight->efm_L[0], -1);
  int nefmL_saved = d_isl_tight->nefmL;
  d_isl_tight->narena =
      d_isl_tight->parena + m->nv * sizeof(mjtNum) * 16 + 4096;
  d_isl_tight->maxuse_arena = d_isl_tight->parena;
  mj_effPrec(m.get(), d_isl_tight.get(), x.data(), b.data());
  int isl_warn = d_isl_tight->warning[mjWARN_CNSTRFULL].number;
  EXPECT_GT(isl_warn, 0);
  EXPECT_EQ(d_isl_tight->nefmL, nefmL_saved);
  EXPECT_EQ(d_isl_tight->efm_L[0], -1);
  mj_effPrec(m.get(), d_isl_tight.get(), x.data(), b.data());
  EXPECT_EQ(d_isl_tight->warning[mjWARN_CNSTRFULL].number, isl_warn);
  EXPECT_LE(d_isl_tight->maxuse_arena, d_isl_tight->narena);

  // 5. Large uncovered rigid tree alongside a small 2D cloth (nv >> 3*nb):
  // verify lazy effCholReserve reserves downstream stack headroom cleanly.
  std::string big_xml = R"(
  <mujoco>
    <option integrator="discrete" solver="CG" timestep="0.002"/>
    <worldbody>
      <flexcomp name="c" type="grid" count="3 3 1" spacing="0.05 0.05 0.05"
                pos="0 0 1" radius="0.005" dim="2" mass="0.2">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e3" poisson="0.2" damping="0.02" elastic2d="both"
                    thickness="0.005"/>
      </flexcomp>
  )";
  for (int k = 0; k < 40; k++) {
    big_xml += "<body pos=\"" + std::to_string(2 + k) +
               " 0 1\"><freejoint/><geom type=\"sphere\" size=\"0.05\" "
               "mass=\"0.1\" contype=\"0\" conaffinity=\"0\"/></body>";
  }
  big_xml += "</worldbody></mujoco>";
  MjModelPtr m_big = LoadModelFromString(big_xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m_big, NotNull()) << error;
  ASSERT_GT(m_big->nv, 240);
  MjDataPtr d_big_ref = MakeData(m_big);
  mj_forward(m_big.get(), d_big_ref.get());
  ASSERT_GT(d_big_ref->nefmL, 1);
  ASSERT_EQ(d_big_ref->efm_L[0], 1);
  EXPECT_EQ(d_big_ref->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(d_big_ref->warning[mjWARN_INERTIA].number, 0);
  int saved_perm0 = m_big->efmC_perm[0];
  m_big->efmC_perm[0] = -1;
  MjDataPtr d_big_base = MakeData(m_big);
  mj_forward(m_big.get(), d_big_base.get());
  m_big->efmC_perm[0] = saved_perm0;
  size_t lo = d_big_base->maxuse_arena + 1024;
  size_t hi = d_big_ref->maxuse_arena + 4096;
  for (int k = 0; k <= 8; k++) {
    m_big->narena = lo + (hi > lo ? ((hi - lo) * k) / 8 : 0);
    MjDataPtr d_sweep = MakeData(m_big);
    mj_forward(m_big.get(), d_sweep.get());
    EXPECT_LE(d_sweep->maxuse_arena, d_sweep->narena);
  }

  // 6. Monolithic CG skips effIslandBuild even with islands enabled and
  // caches EFF_NOMF_TAG (-3), lazily reserving effChol on mj_fwdAcceleration.
  m->opt.solver = mjSOL_CG;
  MjDataPtr d_cg = MakeData(m);
  mj_forward(m.get(), d_cg.get());
  ASSERT_EQ(d_cg->nisland, 2);
  ASSERT_EQ(d_cg->nefmL, 1);
  EXPECT_EQ(d_cg->efm_L[0], -3);
  mj_fwdAcceleration(m.get(), d_cg.get());
  ASSERT_GT(d_cg->nefmL, 1);
  EXPECT_EQ(d_cg->efm_L[0], 1);
}

template <typename T>
class ScopedSet {
 public:
  ScopedSet(T& global, T value) : global_(global), saved_(global) {
    global_ = value;
  }
  ~ScopedSet() { global_ = saved_; }

 private:
  T& global_;
  T saved_;
};
template <typename T>
ScopedSet(T&, T) -> ScopedSet<T>;

// Stepping a shrink-wrapped shell cage flex with bending stiffness must not
// perform heap allocations inside effCholBendFlaps.
TEST_F(MetricTest, EffCholBendFlapsCageNoHeapAlloc) {
  static const char* const kCageXml = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"/>
    <worldbody>
      <flexcomp name="box" type="grid" count="3 3 3" cellcount="1 1 1"
                spacing="0.1 0.1 0.1" radius="0.01" dim="3" mass="1.0"
                pos="0 0 0.2" dof="trilinear">
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e5" poisson="0.3" damping="1e-4" thickness="0.01"
                    elastic2d="bend"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kCageXml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_LT(model->flex_interp[0], 0);
  MjDataPtr data = MakeData(model);

  static int alloc_count = 0;
  alloc_count = 0;
  {
    ScopedSet malloc_hook(
        mju_user_malloc, +[](size_t size) -> void* {
          alloc_count++;
          return std::malloc(size);
        });
    mj_step(model.get(), data.get());
  }

  EXPECT_GT(data->nefmL, 1);
  EXPECT_EQ(data->efm_L[0], 1);
  EXPECT_EQ(alloc_count, 0);
}

// Multiply symmetric lower-triangular + optional-diagonal CSR (handles empty
// rows when flg_addM == 0, unlike mju_mulSymVecSparse).
void MulLowerSymCSR(std::vector<mjtNum>& out, const std::vector<mjtNum>& val,
                    const std::vector<mjtNum>& vec, int n,
                    const std::vector<int>& rownnz,
                    const std::vector<int>& rowadr,
                    const std::vector<int>& colind) {
  out.assign(n, 0);
  for (int i = 0; i < n; i++) {
    int a = rowadr[i], e = a + rownnz[i];
    for (int k = a; k < e; k++) {
      int j = colind[k];
      mjtNum v = val[k];
      out[i] += v * vec[j];
      if (j < i) {
        out[j] += v * vec[i];
      }
    }
  }
}

// Verify mj_effLower single-DOF (nnz == 1) diagonal rank-1 fast path,
// including duplicate actuators targeting the same DOF, across both
// flg_addM = 0/1 and global vs. per-island calls.
TEST_F(MetricTest, EffLowerSingleDofRank1FastPath) {
  constexpr int nact = 3;
  std::string xml = R"(
    <mujoco>
      <option timestep="0.002" integrator="discrete" solver="Newton"/>
      <worldbody>
        <geom type="plane" size="5 5 0.1"/>
        <flexcomp name="patch" type="grid" dim="2" count="3 3 1"
                  spacing="0.04 0.04 0.04" radius="0.004" mass="0.05"
                  pos="0 0 0.2">
          <contact selfcollide="none"/>
          <elasticity young="1e5" poisson="0.25" thickness="0.004"
                      elastic2d="bend" damping="0.002"/>
        </flexcomp>
    )";
  for (int i = 0; i < nact; i++) {
    std::string s = std::to_string(i);
    xml += "<body name=\"b" + s + "\" pos=\"" + std::to_string(0.5 + 0.2 * i) +
           " 0 0.019\"><joint name=\"j" + s +
           "\" type=\"slide\" axis=\"0 0 1\" damping=\"1\"/>"
           "<geom size=\"0.02\" mass=\"0.1\"/></body>";
  }
  xml += "</worldbody><actuator>";
  for (int i = 0; i < nact; i++) {
    std::string s = std::to_string(i);
    xml += "<position name=\"a" + s + "\" joint=\"j" + s +
           "\" kp=\"500\" kv=\"10\"/>";
  }
  // Duplicate actuator on j0 to verify coalescing of identical single-DOF
  // terms.
  xml += "<position name=\"a_dup\" joint=\"j0\" kp=\"250\" kv=\"5\"/>";
  xml += "</actuator></mujoco>";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  int nv = m->nv;
  std::vector<mjtNum> vec(nv), ref(nv), out(nv);
  for (int i = 0; i < nv; i++) {
    vec[i] = mju_Halton(i + 1, 2) - 0.5;
  }

  for (int flg_addM : {0, 1}) {
    int nr1 = -1, nR = -1, use_conK = 0;
    int cap = mj_effLowerCap(m.get(), d.get(), /*island=*/-1, flg_addM, &nr1,
                             &nR, &use_conK);
    EXPECT_EQ(nr1, 0);
    EXPECT_EQ(nR, nact + 1);

    std::vector<int> rownnz(nv), rowadr(nv), colind(cap);
    std::vector<mjtNum> val(cap);
    int nnz = mj_effLower(m.get(), d.get(), /*island=*/-1, flg_addM, nr1, nR,
                          use_conK, rownnz.data(), rowadr.data(), colind.data(),
                          val.data());
    EXPECT_LE(nnz, cap);
    // Verify strictly ascending, lower-triangular + diag CSR columns.
    for (int r = 0; r < nv; r++) {
      for (int k = 1; k < rownnz[r]; k++) {
        EXPECT_LT(colind[rowadr[r] + k - 1], colind[rowadr[r] + k]);
      }
      if (rownnz[r] > 0) {
        EXPECT_LE(colind[rowadr[r] + rownnz[r] - 1], r);
      }
    }

    if (flg_addM) {
      mj_mulM(m.get(), d.get(), ref.data(), vec.data());
    } else {
      std::fill(ref.begin(), ref.end(), 0);
    }
    mj_effMulAdd(m.get(), d.get(), ref.data(), vec.data(), /*flg_contact=*/1);
    MulLowerSymCSR(out, val, vec, nv, rownnz, rowadr, colind);
    mjtNum nrm = mju_max(1.0, mju_norm(ref.data(), nv));
    for (int i = 0; i < nv; i++) {
      EXPECT_NEAR(out[i], ref[i], MjTol(1e-11, 1e-4) * nrm)
          << "nact=" << nact << " addM=" << flg_addM << " dof=" << i;
    }
  }

  // Per-island check for every constrained island.
  for (int isl = 0; isl < d->nisland; isl++) {
    int inv = d->island_nv[isl];
    int adr = d->island_idofadr[isl];
    int nr1 = -1, nR = -1, use_conK = 0;
    int cap = mj_effLowerCap(m.get(), d.get(), isl, /*flg_addM=*/0, &nr1, &nR,
                             &use_conK);
    std::vector<int> rownnz(inv), rowadr(inv), colind(cap > 0 ? cap : 1);
    std::vector<mjtNum> val(cap > 0 ? cap : 1);
    int nnz =
        mj_effLower(m.get(), d.get(), isl, /*flg_addM=*/0, nr1, nR, use_conK,
                    rownnz.data(), rowadr.data(), colind.data(), val.data());
    EXPECT_LE(nnz, cap);
    std::vector<mjtNum> vloc(inv), rref(inv, 0), rout(inv, 0);
    for (int k = 0; k < inv; k++) {
      vloc[k] = vec[d->map_idof2dof[adr + k]];
    }
    mj_effMulAddIsland(m.get(), d.get(), rref.data(), vloc.data(), isl);
    MulLowerSymCSR(rout, val, vloc, inv, rownnz, rowadr, colind);
    mjtNum nrm = mju_max(1.0, mju_norm(rref.data(), inv));
    for (int k = 0; k < inv; k++) {
      EXPECT_NEAR(rout[k], rref[k], MjTol(1e-11, 1e-4) * nrm)
          << "island=" << isl << " k=" << k;
    }
  }
}

// Verify multi-DOF rank-1 transpose (with single-DOF e.nnz == 1 exclusion)
// matches mj_effMulAdd / mj_effMulAddIsland on 1D DER rod twist chains (both
// free and clamped root).
TEST_F(MetricTest, EffLowerMultiDofRank1Parity) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton"/>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <flexcomp name="free_rod" type="direct" dim="1" radius="0.005" mass="0.05"
                point="0 0 0.05  0.04 0 0.05  0.08 0.01 0.05  0.12 0 0.05  0.16 0 0.05"
                element="0 1  1 2  2 3  3 4">
        <contact selfcollide="none"/>
        <edge equality="true"/>
        <elasticity young="1e7" shear="4e6" damping="0.005"/>
      </flexcomp>
      <flexcomp name="pinned_rod" type="direct" dim="1" radius="0.005" mass="0.05"
                point="0 0.2 0.1  0.04 0.2 0.1  0.08 0.21 0.1  0.12 0.2 0.1  0.16 0.2 0.1"
                element="0 1  1 2  2 3  3 4">
        <contact selfcollide="none"/>
        <edge equality="true"/>
        <elasticity young="1e7" shear="4e6" damping="0.005"/>
        <pin id="0 1"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  MjDataPtr d = MakeData(m);
  for (int s = 0; s < 5; s++) {
    mj_step(m.get(), d.get());
  }
  mj_forward(m.get(), d.get());

  int nv = m->nv;
  std::vector<mjtNum> vec(nv), ref(nv, 0), out(nv, 0);
  for (int i = 0; i < nv; i++) {
    vec[i] = mju_Halton(i + 1, 3) - 0.5;
  }

  for (int flg_addM : {0, 1}) {
    int nr1 = 0, nR = 0, use_conK = 0;
    int cap = mj_effLowerCap(m.get(), d.get(), /*island=*/-1, flg_addM, &nr1,
                             &nR, &use_conK);
    EXPECT_GT(nr1, 0);
    std::vector<int> rownnz(nv), rowadr(nv), colind(cap);
    std::vector<mjtNum> val(cap);
    int nnz = mj_effLower(m.get(), d.get(), /*island=*/-1, flg_addM, nr1, nR,
                          use_conK, rownnz.data(), rowadr.data(), colind.data(),
                          val.data());
    EXPECT_LE(nnz, cap);
    for (int r = 0; r < nv; r++) {
      for (int k = 1; k < rownnz[r]; k++) {
        EXPECT_LT(colind[rowadr[r] + k - 1], colind[rowadr[r] + k]);
      }
      if (rownnz[r] > 0) {
        EXPECT_LE(colind[rowadr[r] + rownnz[r] - 1], r);
      }
    }
    if (flg_addM) {
      mj_mulM(m.get(), d.get(), ref.data(), vec.data());
    } else {
      std::fill(ref.begin(), ref.end(), 0);
    }
    mj_effMulAdd(m.get(), d.get(), ref.data(), vec.data(), /*flg_contact=*/1);
    MulLowerSymCSR(out, val, vec, nv, rownnz, rowadr, colind);
    mjtNum nrm = mju_max(1.0, mju_norm(ref.data(), nv));
    for (int i = 0; i < nv; i++) {
      EXPECT_NEAR(out[i], ref[i], MjTol(1e-11, 1e-4) * nrm)
          << "addM=" << flg_addM << " dof=" << i;
    }
  }

  for (int isl = 0; isl < d->nisland; isl++) {
    int inv = d->island_nv[isl];
    int adr = d->island_idofadr[isl];
    std::vector<mjtNum> vloc(inv), il_mul(inv, 0), il_low(inv, 0);
    for (int k = 0; k < inv; k++) {
      vloc[k] = vec[d->map_idof2dof[adr + k]];
    }
    mj_effMulAddIsland(m.get(), d.get(), il_mul.data(), vloc.data(), isl);
    int nr1 = 0, nR = 0, use_conK = 0;
    int cap = mj_effLowerCap(m.get(), d.get(), isl, /*flg_addM=*/0, &nr1, &nR,
                             &use_conK);
    std::vector<int> rownnz(inv), rowadr(inv), colind(cap);
    std::vector<mjtNum> val(cap);
    int nnz =
        mj_effLower(m.get(), d.get(), isl, /*flg_addM=*/0, nr1, nR, use_conK,
                    rownnz.data(), rowadr.data(), colind.data(), val.data());
    EXPECT_LE(nnz, cap);
    MulLowerSymCSR(il_low, val, vloc, inv, rownnz, rowadr, colind);
    mjtNum nrm = mju_max(1.0, mju_norm(il_mul.data(), inv));
    for (int k = 0; k < inv; k++) {
      EXPECT_NEAR(il_low[k], il_mul[k], MjTol(1e-11, 1e-4) * nrm)
          << "island=" << isl << " k=" << k;
    }
  }
}

// Verify IPC lagged-friction steps with a trilinear flex on a frictional plane
// engage friction, aggregate contact pairs via stack-resident efm_conK with
// zero retained parena growth, clear stale efm_conK on bailout, match raw
// rank-1 assembly, and leave no stale allocations after mj_step / mj_forward.
TEST_F(MetricTest, IpcFrictionConKCleanupAndParity) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" solver="Newton">
      <flag ipc="enable"/>
    </option>
    <size memory="16M"/>
    <worldbody>
      <geom type="plane" size="2 2 0.1" condim="3" friction="0.4"/>
      <flexcomp name="block" type="grid" count="5 5 2" cellcount="1 1 1"
                spacing="0.02 0.02 0.02" radius="0.002" dim="3" mass="0.2"
                pos="0 0 0.01" dof="trilinear">
        <contact condim="3" friction="0.4" selfcollide="none"/>
        <elasticity young="1e5" poisson="0.25" damping="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  MjDataPtr d = MakeData(m);
  for (int i = 0; i < m->nv; i += 3) {
    d->qvel[i] = 0.05;
  }
  for (int s = 0; s < 25; s++) {
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->nefmcon, 0);
    EXPECT_EQ(d->nefmconK, 0);
    EXPECT_EQ(d->efm_conK, nullptr);
    EXPECT_EQ(d->warning[mjWARN_CNSTRFULL].number, 0);
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
  }
  // Confirm lateral sliding actually decelerated under IPC friction.
  mjtNum mean_vx = 0;
  for (int i = 0; i < m->nv; i += 3) {
    mean_vx += d->qvel[i];
  }
  mean_vx /= (m->nv / 3);
  EXPECT_LT(mean_vx, 0.049);
  for (int i = 0; i < m->nv; i++) {
    EXPECT_TRUE(std::isfinite(d->qvel[i])) << "dof=" << i;
    EXPECT_TRUE(std::isfinite(d->qacc[i])) << "dof=" << i;
  }
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->nefmconK, 0);
  EXPECT_EQ(d->efm_conK, nullptr);

  // Directly exercise mj_effConKReserveStack on packed friction rows:
  // verify stack allocation with zero parena growth, mj_effLower parity vs.
  // unaggregated fallback, and clearing of stale efm_conK on tight-stack bail.
  int nv = m->nv;
  ASSERT_GE(nv, 6);
  std::vector<int> con_ind = {
      4, ~0, 0, 1, 3, 4, 4, ~0, 0, 1, 3, 4, 4, ~1, 2, 3, 4, 5,
  };
  std::vector<mjtNum> con_val = {
      3.5, 0.0, 0.7,  -0.4, 0.5, 0.2, 2.0, 0.0,  -0.3,
      0.8, 0.1, -0.6, 4.0,  0.0, 0.6, 0.2, -0.5, 0.4,
  };
  d->efm_con_ind = con_ind.data();
  d->efm_con_val = con_val.data();
  d->nefmcon = static_cast<int>(con_ind.size());

  mj_markStack(d.get());
  size_t parena_before = d->parena;
  mj_effConKReserveStack(m.get(), d.get());
  EXPECT_EQ(d->parena, parena_before);
  ASSERT_GT(d->nefmconK, 0);
  ASSERT_NE(d->efm_conK, nullptr);

  // Parity: mj_effLower using stack efm_conK matches unaggregated rank-1 path.
  int nr1_ck = 0, nR_ck = 0, use_ck = 0;
  int cap_ck =
      mj_effLowerCap(m.get(), d.get(), -1, 0, &nr1_ck, &nR_ck, &use_ck);
  ASSERT_EQ(use_ck, 1);
  std::vector<int> rnnz_ck(nv), radr_ck(nv), col_ck(cap_ck);
  std::vector<mjtNum> val_ck(cap_ck);
  int nnz_ck =
      mj_effLower(m.get(), d.get(), -1, 0, nr1_ck, nR_ck, use_ck,
                  rnnz_ck.data(), radr_ck.data(), col_ck.data(), val_ck.data());

  // Tight-stack bailout must clear the pre-existing efm_conK/nefmconK.
  mjtSize avail_now = d->narena - d->pstack - d->parena;
  if (avail_now > 1024) {
    (void)mj_stackAllocByte(d.get(), avail_now - 512, 8);
  }
  mj_effConKReserveStack(m.get(), d.get());
  EXPECT_EQ(d->efm_conK, nullptr);
  EXPECT_EQ(d->nefmconK, 0);
  EXPECT_EQ(d->parena, parena_before);
  mj_freeStack(d.get());

  // Compare assembled lower CSR against raw unaggregated rank-1 path.
  int nr1_raw = 0, nR_raw = 0, use_raw = 0;
  int cap_raw =
      mj_effLowerCap(m.get(), d.get(), -1, 0, &nr1_raw, &nR_raw, &use_raw);
  ASSERT_EQ(use_raw, 0);
  std::vector<int> rnnz_raw(nv), radr_raw(nv), col_raw(cap_raw);
  std::vector<mjtNum> val_raw(cap_raw);
  int nnz_raw = mj_effLower(m.get(), d.get(), -1, 0, nr1_raw, nR_raw, use_raw,
                            rnnz_raw.data(), radr_raw.data(), col_raw.data(),
                            val_raw.data());
  ASSERT_EQ(nnz_ck, nnz_raw);
  std::vector<mjtNum> vec(nv), out_ck(nv, 0), out_raw(nv, 0);
  for (int i = 0; i < nv; i++) {
    vec[i] = mju_Halton(i + 1, 3) - 0.5;
  }
  MulLowerSymCSR(out_ck, val_ck, vec, nv, rnnz_ck, radr_ck, col_ck);
  MulLowerSymCSR(out_raw, val_raw, vec, nv, rnnz_raw, radr_raw, col_raw);
  mjtNum nrm = mju_max(1.0, mju_norm(out_raw.data(), nv));
  for (int i = 0; i < nv; i++) {
    EXPECT_NEAR(out_ck[i], out_raw[i], MjTol(1e-11, 1e-4) * nrm) << "dof=" << i;
  }
  d->efm_con_ind = nullptr;
  d->efm_con_val = nullptr;
  d->nefmcon = 0;
}

// Verify sparse Newton reordering (zero-sort in-place permutation of discrete
// metric S in primalTryReorder) actually runs and matches dense Newton.
TEST_F(MetricTest, SparseNewtonPermutedMetricParity) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.004" integrator="discrete" solver="Newton"
            jacobian="sparse" tolerance="1e-12" iterations="200">
      <flag warmstart="disable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 0.1" condim="1"/>
      <flexcomp name="sheet" type="grid" dim="2" count="14 14 1"
                spacing="0.02 0.02 0.02" radius="0.002" mass="0.1"
                pos="0 0 0.001">
        <contact condim="1" selfcollide="none"/>
        <elasticity young="1e6" poisson="0.25" thickness="0.003"
                    elastic2d="both" damping="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024] = {0};
  MjModelPtr m_newton = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m_newton, NotNull()) << error;
  MjModelPtr m_dense = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m_dense, NotNull()) << error;
  m_dense->opt.jacobian = mjJAC_DENSE;

  MjDataPtr d_sparse = MakeData(m_newton);
  MjDataPtr d_dense = MakeData(m_dense);
  for (int i = 0; i < m_newton->nv; i++) {
    d_sparse->qvel[i] = d_dense->qvel[i] = 0.02 * (mju_Halton(i + 1, 2) - 0.5);
  }
  mj_forward(m_newton.get(), d_sparse.get());
  mj_forward(m_dense.get(), d_dense.get());
  ASSERT_GT(d_sparse->nefc, 0);
  EXPECT_EQ(d_sparse->warning[mjWARN_CNSTRFULL].number, 0);
  EXPECT_EQ(d_sparse->warning[mjWARN_BADQACC].number, 0);
  // Natural 2-ring bandwidth ~84 on nv=588 produces >40k L nonzeros plus nH
  // (~64k total); AMD reordering in primalTryReorder stays below 57k
  // (matching Discrete2DFlexNewtonSparseMatchesDense in engine_solver_test.cc).
  EXPECT_GT(d_sparse->solver_nnz[0], d_sparse->nJ);
  EXPECT_LT(d_sparse->solver_nnz[0], 57000);
  mjtNum nrm = mju_max(1.0, mju_norm(d_dense->qacc, m_dense->nv));
  for (int i = 0; i < m_newton->nv; i++) {
    EXPECT_NEAR(d_sparse->qacc[i], d_dense->qacc[i], MjTol(1e-7, 1e-2) * nrm)
        << "dof=" << i;
  }
}

}  // namespace
}  // namespace mujoco
