// Copyright 2025 DeepMind Technologies Limited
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

// Tests for engine/engine_sleep.c.

#include "src/engine/engine_sleep.h"

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest-spi.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::string;
using ::std::vector;
using ::testing::ElementsAre;
using ::testing::HasSubstr;
using ::testing::NotNull;

using SleepTest = MujocoTest;

static constexpr char kSimple[] = R"(
<mujoco>
  <option>
    <flag constraint="disable" contact="disable"/>
  </option>

  <default>
    <geom size="1"/>
  </default>

  <worldbody>
    <body>
      <joint type="ball"/>
      <geom/>
    </body>

    <body>
      <geom/>
    </body>

    <geom/>

    <body>
      <joint/>
      <geom/>
      <geom/>
      <body pos="1 0 0">
        <joint/>
        <geom/>
      </body>
    </body>
  </worldbody>
</mujoco>
)";

static constexpr int kAwake = -(1 + mjMINAWAKE);

TEST_F(SleepTest, MjSleepUpdate) {
  char error[1024];
  MjModelPtr m = LoadModelFromString(kSimple, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // ntree = 2, nbody = 5, nv = 5, njnt = 3, ngeom = 6
  // body 0: world, 1 geom
  // body 1: 1 ball join, 3 dofs, 1 geom
  // body 2: no joint, 1 geom
  // body 3: hinge joint, 1 dof, 2 geoms
  // body 4: child of body 2, hinge joint, 1 dof, 1 geom

  EXPECT_EQ(m->ntree, 2);
  EXPECT_EQ(m->nbody, 5);
  EXPECT_EQ(m->nv, 5);
  EXPECT_EQ(m->njnt, 3);
  EXPECT_EQ(m->ngeom, 6);

  EXPECT_THAT(AsVector(m->body_treeid, m->nbody), ElementsAre(-1, 0, -1, 1, 1));
  EXPECT_THAT(AsVector(m->dof_bodyid, m->nv), ElementsAre(1, 1, 1, 3, 4));
  EXPECT_THAT(AsVector(m->geom_bodyid, m->ngeom),
              ElementsAre(0, 1, 2, 3, 3, 4));
  EXPECT_THAT(AsVector(m->jnt_bodyid, m->njnt), ElementsAre(1, 3, 4));

  // Test Case 1: Initial state
  EXPECT_THAT(AsVector(d->tree_asleep, m->ntree), ElementsAre(kAwake, kAwake));
  EXPECT_EQ(d->ntree_awake, 2);
  EXPECT_EQ(d->nv_awake, 5);
  EXPECT_THAT(AsVector(d->dof_awake_ind, d->nv_awake),
              ElementsAre(0, 1, 2, 3, 4));
  EXPECT_THAT(AsVector(d->tree_awake, m->ntree), ElementsAre(1, 1));
  EXPECT_THAT(
      AsVector(d->body_awake, m->nbody),
      ElementsAre(mjS_STATIC, mjS_AWAKE, mjS_STATIC, mjS_AWAKE, mjS_AWAKE));

  // Test Case 2: Call mj_sleepUpdate, expect no changes
  mj_updateSleep(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, 2);
  EXPECT_EQ(d->nv_awake, 5);
  EXPECT_THAT(AsVector(d->dof_awake_ind, d->nv_awake),
              ElementsAre(0, 1, 2, 3, 4));
  EXPECT_THAT(
      AsVector(d->body_awake, m->nbody),
      ElementsAre(mjS_STATIC, mjS_AWAKE, mjS_STATIC, mjS_AWAKE, mjS_AWAKE));
  EXPECT_THAT(AsVector(d->tree_awake, m->ntree), ElementsAre(1, 1));

  // Test Case 3: Tree 0 asleep
  d->tree_asleep[0] = 0;
  d->tree_asleep[1] = -1;
  mj_updateSleep(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, 1);
  EXPECT_EQ(d->nv_awake, 2);
  EXPECT_THAT(AsVector(d->dof_awake_ind, d->nv_awake), ElementsAre(3, 4));
  EXPECT_THAT(AsVector(d->tree_awake, m->ntree), ElementsAre(0, 1));
  EXPECT_THAT(
      AsVector(d->body_awake, m->nbody),
      ElementsAre(mjS_STATIC, mjS_ASLEEP, mjS_STATIC, mjS_AWAKE, mjS_AWAKE));

  // Test Case 4: Tree 1 asleep
  d->tree_asleep[0] = -1;
  d->tree_asleep[1] = 1;
  mj_updateSleep(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, 1);
  EXPECT_EQ(d->nv_awake, 3);
  EXPECT_THAT(AsVector(d->dof_awake_ind, d->nv_awake), ElementsAre(0, 1, 2));
  EXPECT_THAT(AsVector(d->tree_awake, m->ntree), ElementsAre(1, 0));
  EXPECT_THAT(
      AsVector(d->body_awake, m->nbody),
      ElementsAre(mjS_STATIC, mjS_AWAKE, mjS_STATIC, mjS_ASLEEP, mjS_ASLEEP));

  // Test Case 5: All trees asleep
  d->tree_asleep[0] = 0;
  d->tree_asleep[1] = 1;
  mj_updateSleep(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, 0);
  EXPECT_EQ(d->nv_awake, 0);
  EXPECT_THAT(AsVector(d->dof_awake_ind, d->nv_awake), ElementsAre());
  EXPECT_THAT(AsVector(d->tree_awake, m->ntree), ElementsAre(0, 0));
  EXPECT_THAT(
      AsVector(d->body_awake, m->nbody),
      ElementsAre(mjS_STATIC, mjS_ASLEEP, mjS_STATIC, mjS_ASLEEP, mjS_ASLEEP));
}

TEST_F(SleepTest, MjWakeIsland) {
  // one awake tree and two cycles
  int asleep[] = {kAwake, 2, 1, 3};
  EXPECT_EQ(mj_wakeIsland(asleep, 4, 0, kAwake, nullptr, 0), 0);
  EXPECT_THAT(AsVector(asleep, 4), ElementsAre(kAwake, 2, 1, 3));
  EXPECT_EQ(mj_wakeIsland(asleep, 4, 1, kAwake, nullptr, 0), 2);
  EXPECT_THAT(AsVector(asleep, 4), ElementsAre(kAwake, kAwake, kAwake, 3));
  EXPECT_EQ(mj_wakeIsland(asleep, 4, 3, kAwake, nullptr, 0), 1);
  EXPECT_THAT(AsVector(asleep, 4), ElementsAre(kAwake, kAwake, kAwake, kAwake));
}

TEST_F(SleepTest, BadWakeIsland) {
  EXPECT_FATAL_FAILURE(([] {
                         int asleep_bad1[] = {-1, 0};
                         mj_wakeIsland(asleep_bad1, 2, 1, kAwake, nullptr, 0);
                       }()),
                       "invalid sleep state index -1 when waking tree 1");

  EXPECT_FATAL_FAILURE(([] {
                         int asleep_bad2[] = {-1, 2};
                         mj_wakeIsland(asleep_bad2, 2, 1, kAwake, nullptr, 0);
                       }()),
                       "invalid sleep state index 2 when waking tree 1");

  EXPECT_FATAL_FAILURE(([] {
                         int asleep_bad3[] = {1, 2, 1};
                         mj_wakeIsland(asleep_bad3, 3, 0, kAwake, nullptr, 0);
                       }()),
                       "tree 0 is not in a cycle");
}

static const char* const kStaticModel = "engine/testdata/sleep/static.xml";
static const char* const kMocapcModel = "engine/testdata/sleep/mocap.xml";
static const char* const kSmoothModel = "engine/testdata/sleep/smooth.xml";
static const char* const kInitModel = "engine/testdata/sleep/init.xml";
static const char* const kInitIslandModel =
    "engine/testdata/sleep/init_island.xml";
static const char* const kTendonModel = "engine/testdata/sleep/tendon.xml";
static const char* const kContactModel = "engine/testdata/sleep/contact.xml";
static const char* const kPairModel = "engine/testdata/sleep/contactpair.xml";
static const char* const kSensorModel = "engine/testdata/sleep/sensor.xml";

// roll out some models with sleeping enabled, valuable under ASAN and MSAN
TEST_F(SleepTest, KickTires) {
  for (const char* path :
       {kStaticModel, kMocapcModel, kInitModel, kInitIslandModel, kSensorModel,
        kTendonModel, kContactModel, kPairModel, kSmoothModel}) {
    const std::string xml_path = GetTestDataFilePath(path);
    char error[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << error;

    int duration_id = mj_name2id(m, mjOBJ_NUMERIC, "duration");
    ASSERT_GE(duration_id, 0);
    mjtNum duration = m->numeric_data[m->numeric_adr[duration_id]];

    mjData* d = mj_makeData(m);
    while (d->time < duration) {
      mj_step(m, d);
    }

    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// Test that sleeping does not affect the simulation of awake trees:
// Roll out kSmoothModel, where all trees go to sleep within `duration` seconds
// in two mjData's, one with sleeping enabled and one without; expect the same
// values (for selected arrays) in awake trees in both.
TEST_F(SleepTest, WakingUnaffectedBySleeping) {
  const std::string xml_path = GetTestDataFilePath(kSmoothModel);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;

  int duration_id = mj_name2id(m, mjOBJ_NUMERIC, "duration");
  ASSERT_GE(duration_id, 0);
  mjtNum duration = m->numeric_data[m->numeric_adr[duration_id]];

  for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jacobian;
    for (mjtIntegrator integrator :  // TODO: b/457674312 - Add support for RK4.
         {mjINT_EULER, mjINT_IMPLICITFAST, mjINT_IMPLICIT, mjINT_DISCRETE}) {
      m->opt.integrator = integrator;

      // make data with sleeping enabled
      m->opt.enableflags |= mjENBL_SLEEP;
      mjData* d_sleep = mj_makeData(m);

      // make data with sleeping disabled
      m->opt.enableflags &= ~mjENBL_SLEEP;
      mjData* d_nosleep = mj_makeData(m);

      // disable constraints, contacts
      m->opt.disableflags |= mjDSBL_CONSTRAINT | mjDSBL_CONTACT;

      ASSERT_EQ(d_sleep->nbody_awake, m->nbody);
      int nbody_awake = -1;

      while (d_nosleep->time < duration) {
        m->opt.enableflags |= mjENBL_SLEEP;
        mj_step(m, d_sleep);
        m->opt.enableflags &= ~mjENBL_SLEEP;
        mj_step(m, d_nosleep);

        // if nbody_awake is not changed, skip
        if (d_sleep->nbody_awake == nbody_awake) {
          continue;
        }

        // compare xpos
        for (int i = 0; i < m->nbody; i++) {
          if (d_sleep->body_awake[i] == mjS_ASLEEP) continue;
          auto xpos1 = AsVector(d_nosleep->xpos + 3 * i, 3);
          auto xpos2 = AsVector(d_sleep->xpos + 3 * i, 3);
          EXPECT_EQ(xpos1, xpos2)
              << " xpos[" << i << "] at time " << d_nosleep->time;
        }

        // compare M and qLD
        for (int i = 0; i < d_sleep->nv_awake; i++) {
          int j = d_sleep->dof_awake_ind[i];
          auto M1 = AsVector(d_nosleep->M + m->M_rowadr[j], m->M_rownnz[j]);
          auto M2 = AsVector(d_sleep->M + m->M_rowadr[j], m->M_rownnz[j]);
          EXPECT_EQ(M1, M2) << " M[" << j << ",:] at time " << d_nosleep->time;
          auto qLD1 = AsVector(d_nosleep->qLD + m->M_rowadr[j], m->M_rownnz[j]);
          auto qLD2 = AsVector(d_sleep->qLD + m->M_rowadr[j], m->M_rownnz[j]);
          EXPECT_EQ(qLD1, qLD2)
              << " qLD[" << j << ",:] at time " << d_nosleep->time;
        }

        // compare cvel
        for (int i = 0; i < d_sleep->nbody_awake; i++) {
          if (d_sleep->body_awake[i] == mjS_ASLEEP) continue;
          auto cvel1 = AsVector(d_nosleep->cvel + 6 * i, 6);
          auto cvel2 = AsVector(d_sleep->cvel + 6 * i, 6);
          EXPECT_EQ(cvel1, cvel2)
              << " cvel[" << i << "] at time " << d_nosleep->time;
        }

        // compare subtree_angmom, only for dynamic bodies
        for (int i = 0; i < d_sleep->nbody_awake; i++) {
          if (d_sleep->body_awake[i] != mjS_AWAKE) continue;
          auto subtree_angmom1 = AsVector(d_nosleep->subtree_angmom + 3 * i, 3);
          auto subtree_angmom2 = AsVector(d_sleep->subtree_angmom + 3 * i, 3);
          EXPECT_EQ(subtree_angmom1, subtree_angmom2)
              << " subtree_angmom[" << i << "] at time " << d_nosleep->time;
        }

        // compare qfrc/qacc arrays
        for (int i = 0; i < d_sleep->nv_awake; i++) {
          int j = d_sleep->dof_awake_ind[i];
          EXPECT_EQ(d_nosleep->qfrc_smooth[j], d_sleep->qfrc_smooth[j])
              << " qfrc_smooth[" << j << "] at time " << d_nosleep->time;
          EXPECT_EQ(d_nosleep->qacc_smooth[j], d_sleep->qacc_smooth[j])
              << " qacc_smooth[" << j << "] at time " << d_nosleep->time;
          EXPECT_EQ(d_nosleep->qacc[j], d_sleep->qacc[j])
              << " qacc[" << j << "] at time " << d_nosleep->time;
        }

        nbody_awake = d_sleep->nbody_awake;
      }

      mj_deleteData(d_sleep);
      mj_deleteData(d_nosleep);
    }
  }
  mj_deleteModel(m);
}

// Test that waking does not affect sleeping trees for pos/vel-dependent arrays.
// Roll out models where some trees wake and/or sleep. At kCompare intervals,
// copy the state from the mjData with sleeping enabled to another mjData and
// call mj_forward with sleeping disabled. Expect pos/vel-dependent arrays to be
// unchanged for all trees and frc/acc-dependent arrays to be the same for awake
// trees.
TEST_F(SleepTest, SleepingUnaffectedByWaking) {
  for (const char* path :
       {kInitModel, kMocapcModel, kInitIslandModel, kTendonModel, kContactModel,
        kSensorModel, kSmoothModel}) {
    const std::string xml_path = GetTestDataFilePath(path);
    char error[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << error;

    const int kCompare = 10;  // number of comparisons per rollout

    // for some sensors, the comparison is expected to fail (at least once)
    vector<bool> sensor_mismatch(m->nsensor, false);

    // TODO: b/457674312 - Add support for RK4.
    for (mjtIntegrator integrator :
         {mjINT_EULER, mjINT_IMPLICITFAST, mjINT_IMPLICIT, mjINT_DISCRETE}) {
      m->opt.integrator = integrator;

      // make data with sleeping enabled
      m->opt.enableflags |= mjENBL_SLEEP;
      mjData* d_sleep = mj_makeData(m);

      // make data with sleeping disabled
      m->opt.enableflags &= ~mjENBL_SLEEP;
      mjData* d_nosleep = mj_makeData(m);

      int duration_id = mj_name2id(m, mjOBJ_NUMERIC, "duration");
      ASSERT_GE(duration_id, 0);
      mjtNum duration = m->numeric_data[m->numeric_adr[duration_id]];

      int compare_interval = duration / (m->opt.timestep * kCompare);
      int nsteps = 0;
      while (d_sleep->time < duration) {
        // step d_sleep with sleeping enabled
        m->opt.enableflags |= mjENBL_SLEEP;
        mj_step(m, d_sleep);
        nsteps++;

        // every compare_interval steps, compare with d_nosleep
        if (nsteps % compare_interval != 0) {
          continue;
        }

        // call mj_forward to update d_sleep
        mj_forward(m, d_sleep);

        // copy state from d_sleep to d_nosleep
        mj_copyData(d_nosleep, m, d_sleep);

        // forward d_nosleep with sleeping disabled
        m->opt.enableflags &= ~mjENBL_SLEEP;
        mj_forward(m, d_nosleep);

        // ==== compare arrays for all dofs / bodies / sensors ====

        // compare xpos
        for (int i = 0; i < m->nbody; i++) {
          auto xpos1 = AsVector(d_sleep->xpos + 3 * i, 3);
          auto xpos2 = AsVector(d_nosleep->xpos + 3 * i, 3);
          EXPECT_EQ(xpos1, xpos2)
              << " xpos[" << i << "] at time " << d_sleep->time;
        }

        // compare M and qLD
        for (int i = 0; i < m->nv; i++) {
          auto M1 = AsVector(d_sleep->M + m->M_rowadr[i], m->M_rownnz[i]);
          auto M2 = AsVector(d_nosleep->M + m->M_rowadr[i], m->M_rownnz[i]);
          EXPECT_EQ(M1, M2) << " M[" << i << ",:] at time " << d_sleep->time;
          auto qLD1 = AsVector(d_sleep->qLD + m->M_rowadr[i], m->M_rownnz[i]);
          auto qLD2 = AsVector(d_nosleep->qLD + m->M_rowadr[i], m->M_rownnz[i]);
          EXPECT_EQ(qLD1, qLD2)
              << " qLD[" << i << ",:] at time " << d_sleep->time;
        }

        // compare cvel
        for (int i = 0; i < m->nbody; i++) {
          auto cvel1 = AsVector(d_sleep->cvel + 6 * i, 6);
          auto cvel2 = AsVector(d_nosleep->cvel + 6 * i, 6);
          EXPECT_EQ(cvel1, cvel2)
              << " cvel[" << i << "] at time " << d_sleep->time;
        }

        // compare qfrc arrays
        for (int i = 0; i < m->nv; i++) {
          EXPECT_EQ(d_sleep->qfrc_fluid[i], d_nosleep->qfrc_fluid[i])
              << " qfrc_fluid[" << i << "] at time " << d_sleep->time;
          EXPECT_EQ(d_sleep->qfrc_damper[i], d_nosleep->qfrc_damper[i])
              << " qfrc_damper[" << i << "] at time " << d_sleep->time;
          EXPECT_EQ(d_sleep->qfrc_spring[i], d_nosleep->qfrc_spring[i])
              << " qfrc_spring[" << i << "] at time " << d_sleep->time;
          EXPECT_EQ(d_sleep->qfrc_gravcomp[i], d_nosleep->qfrc_gravcomp[i])
              << " qfrc_gravcomp[" << i << "] at time " << d_sleep->time;
          EXPECT_EQ(d_sleep->qfrc_bias[i], d_nosleep->qfrc_bias[i])
              << " qfrc_bias[" << i << "] at time " << d_sleep->time;
        }

        // compare sensordata
        for (int i = 0; i < m->nsensor; i++) {
          int dim = m->sensor_dim[i];
          int adr = m->sensor_adr[i];
          auto data1 = AsVector(d_sleep->sensordata + adr, dim);
          auto data2 = AsVector(d_nosleep->sensordata + adr, dim);
          if (m->nuser_sensor == 1 && m->sensor_user[i] == 1) {
            // user=1 means sensor value cannot be determined at sleep time
            sensor_mismatch[i] = sensor_mismatch[i] || (data1 != data2);
            EXPECT_EQ(mj_sleepState(m, d_sleep, mjOBJ_SENSOR, i), mjS_AWAKE);
          } else {
            // otherwise expect perfect match
            EXPECT_EQ(data1, data2)
                << " sensor " << i << " at time " << d_sleep->time;
          }
        }

        // ==== compare arrays for awake dofs only ====

        // compare qacc arrays for awake dofs
        for (int j = 0; j < d_sleep->nv_awake; j++) {
          int i = d_sleep->dof_awake_ind[j];
          EXPECT_EQ(d_sleep->qacc_smooth[i], d_nosleep->qacc_smooth[i])
              << " qacc_smooth[" << i << "] at time " << d_sleep->time;
          EXPECT_EQ(d_sleep->qacc[i], d_nosleep->qacc[i])
              << " qacc[" << i << "] at time " << d_sleep->time;
        }
      }

      for (int i = 0; i < m->nsensor; i++) {
        if (m->nuser_sensor == 1 && m->sensor_user[i] == 1) {
          EXPECT_TRUE(sensor_mismatch[i])
              << "contact sensor " << i << " comparison was expected to fail";
        }
      }

      mj_deleteData(d_nosleep);
      mj_deleteData(d_sleep);
    }
    mj_deleteModel(m);
  }
}

// Waking a sleeping island with a large warmstart cost saving must not flip
// warmstart selection on an independent awake island.
TEST_F(SleepTest, WarmstartUnaffectedByWaking) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <body pos="-0.5 0 0.095" sleep="init">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="100"/>
      </body>
      <body pos="0.5 0 0.045">
        <freejoint/>
        <geom type="box" size="0.06 0.08 0.05" mass="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  for (mjtIntegrator integrator :
       {mjINT_EULER, mjINT_IMPLICITFAST, mjINT_IMPLICIT, mjINT_DISCRETE}) {
    for (mjtSolver solver : {mjSOL_NEWTON, mjSOL_CG, mjSOL_PGS}) {
      SCOPED_TRACE(testing::Message()
                   << "integrator=" << integrator << " solver=" << solver);
      m->opt.integrator = integrator;
      m->opt.solver = solver;
      m->opt.iterations = 100;

      // compute reference warmstart with both boxes awake
      m->opt.enableflags &= ~mjENBL_SLEEP;
      MjDataPtr d_nosleep = MakeData(m);
      mj_forward(m.get(), d_nosleep.get());
      vector<mjtNum> opt = AsVector(d_nosleep->qacc, m->nv);
      vector<mjtNum> sm = AsVector(d_nosleep->qacc_smooth, m->nv);

      // give the sleeping heavy box its optimal warmstart and the awake light
      // box a mildly worse warmstart that loses alone but wins globally
      m->opt.iterations = 0;
      m->opt.enableflags |= mjENBL_SLEEP;
      MjDataPtr d_sleep = MakeData(m);
      mju_copy(d_sleep->qacc_warmstart, opt.data(), 6);
      mju_copy(d_sleep->qacc_warmstart + 6, sm.data() + 6, 6);
      d_sleep->qacc_warmstart[8] =
          (solver == mjSOL_PGS) ? opt[8] - 1 : sm[8] - 5;

      mj_forward(m.get(), d_sleep.get());
      ASSERT_EQ(d_sleep->nisland, 1);
      ASSERT_EQ(d_sleep->nidof, 6);
      ASSERT_EQ(d_sleep->nv_awake, 6);

      mj_copyData(d_nosleep.get(), m.get(), d_sleep.get());
      m->opt.enableflags &= ~mjENBL_SLEEP;
      mj_forward(m.get(), d_nosleep.get());
      ASSERT_EQ(d_nosleep->nisland, 2);
      ASSERT_EQ(d_nosleep->nidof, 12);

      EXPECT_NE(d_nosleep->qacc[2], d_nosleep->qacc_smooth[2]);
      EXPECT_EQ(d_sleep->qacc[8], d_sleep->qacc_smooth[8]);
      EXPECT_EQ(AsVector(d_sleep->qacc + 6, 6),
                AsVector(d_nosleep->qacc + 6, 6));
    }
  }
}

static const char* const kEqualityModel = "engine/testdata/sleep/equality.xml";

// Activate equality between sleeping and awake trees, useful under ASAN/MSAN.
TEST_F(SleepTest, Equality) {
  const std::string xml_path = GetTestDataFilePath(kEqualityModel);
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;

  mjData* d = mj_makeData(m);
  while (d->ntree_awake == m->ntree) {
    mj_step(m, d);
  }

  int dd = mj_name2id(m, mjOBJ_EQUALITY, "dyn/dyn");
  ASSERT_GE(dd, 0);

  mj_step(m, d);
  d->eq_active[dd] = 1;
  mj_step(m, d);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Compare the first forward after a wake with the same state initially awake.
void ExpectWakeTendonData(const mjModel* m, const mjData* d, const mjData* ref) {
  EXPECT_EQ(d->ne, ref->ne);
  EXPECT_EQ(d->nf, ref->nf);
  EXPECT_EQ(d->nl, ref->nl);
  for (int i = 0; i < m->ntendon; i++) {
    EXPECT_NEAR(d->ten_length[i], ref->ten_length[i], MjTol(1e-12, 1e-5));
  }
  for (int i = 0; i < m->nJten; i++) {
    EXPECT_NEAR(d->ten_J[i], ref->ten_J[i], MjTol(1e-12, 1e-5));
  }
  for (int i = 0; i < m->nv; i++) {
    EXPECT_NEAR(d->qacc[i], ref->qacc[i], MjTol(1e-7, 5e-3));
    EXPECT_NEAR(d->qfrc_constraint[i], ref->qfrc_constraint[i], MjTol(1e-7, 5e-3));
  }
  ASSERT_EQ(d->nefc, ref->nefc);
  for (int i = 0; i < ref->nefc; i++) {
    EXPECT_EQ(d->efc_type[i], ref->efc_type[i]);
    EXPECT_EQ(d->efc_id[i], ref->efc_id[i]);
    EXPECT_NEAR(d->efc_force[i], ref->efc_force[i], MjTol(1e-7, 5e-3));
  }
}

TEST_F(SleepTest, RefreshTendonsAfterEqualityWake) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" sleep_tolerance=".01">
      <flag sleep="enable" warmstart="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="a" type="slide" frictionloss=".25"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body pos="1 0 0">
        <joint name="b" type="slide" frictionloss=".25"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed frictionloss="10" range=".2 .8"><joint joint="a" coef="1"/></fixed>
      <fixed frictionloss="10" range=".2 .8"><joint joint="b" coef="1"/></fixed>
    </tendon>
    <equality>
      <joint joint1="a" joint2="b" polycoef=".1 1 0 0 0" active="false"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  for (mjtIntegrator integrator : {mjINT_EULER, mjINT_IMPLICITFAST, mjINT_IMPLICIT, mjINT_DISCRETE}) {
    for (mjtJacobian jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
      SCOPED_TRACE(::testing::Message() << "integrator=" << integrator << " jacobian=" << jacobian);
      m->opt.integrator = integrator;
      m->opt.jacobian = jacobian;
      MjDataPtr d = MakeData(m);
      MjDataPtr ref = MakeData(m);
      d->qpos[0] = d->qpos[1] = .5;
      mj_forward(m.get(), d.get());
      for (int i = 0; i < mjMINAWAKE + 10; i++) {
        mj_step(m.get(), d.get());
      }
      ASSERT_EQ(d->ntree_awake, 0);
      ref->qpos[0] = d->qpos[0];
      ref->qpos[1] = d->qpos[1];
      ref->eq_active[0] = d->eq_active[0] = 1;
      mj_forward(m.get(), ref.get());
      mj_forward(m.get(), d.get());
      ASSERT_EQ(d->ntree_awake, 2);
      ASSERT_EQ(ref->ne, 1);
      ASSERT_EQ(ref->nf, 4);
      ASSERT_EQ(ref->nl, 0);
      EXPECT_GT(mju_abs(ref->efc_force[ref->ne + 2]), 1);
      EXPECT_GT(mju_abs(ref->efc_force[ref->ne + 3]), 1);
      ExpectWakeTendonData(m.get(), d.get(), ref.get());
    }
  }
}

TEST_F(SleepTest, RefreshTendonsAfterMocapContactWake) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" sleep_tolerance=".01">
      <flag sleep="enable" warmstart="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="j" type="slide" axis="1 0 0"/>
        <geom size=".1" mass="1"/>
      </body>
      <body mocap="true" pos="2 0 0">
        <geom size=".1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed frictionloss="10" range=".2 .8"><joint joint="j" coef="1"/></fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  MjDataPtr ref = MakeData(m);
  d->qpos[0] = .5;
  mj_forward(m.get(), d.get());
  for (int i = 0; i < mjMINAWAKE + 10; i++) {
    mj_step(m.get(), d.get());
  }
  ASSERT_EQ(d->ntree_awake, 0);
  ref->qpos[0] = d->qpos[0];
  ref->mocap_pos[0] = d->mocap_pos[0] = .65;
  mj_forward(m.get(), ref.get());
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ntree_awake, 1);
  ASSERT_GT(d->ncon, 0);
  ASSERT_EQ(ref->nl, 0);
  ExpectWakeTendonData(m.get(), d.get(), ref.get());
}

TEST_F(SleepTest, RefreshTendonsAfterTendonWake) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" sleep_tolerance=".01">
      <flag sleep="enable" warmstart="disable"/>
    </option>
    <worldbody>
      <body>
        <joint name="a" type="slide"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body pos="1 0 0">
        <joint name="b" type="slide"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="coupled">
        <joint joint="a" coef="1"/><joint joint="b" coef="-1"/>
      </fixed>
      <fixed name="local" frictionloss="10" range=".2 .8">
        <joint joint="b" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  MjDataPtr kin = MakeData(m);
  MjDataPtr ref = MakeData(m);
  for (mjData* data : {d.get(), kin.get()}) {
    data->qpos[0] = data->qpos[1] = .5;
    mj_forward(m.get(), data);
    for (int i = 0; i < mjMINAWAKE + 10; i++) {
      mj_step(m.get(), data);
    }
    ASSERT_EQ(data->ntree_awake, 0);
  }
  int coupled = mj_name2id(m.get(), mjOBJ_TENDON, "coupled");
  int local = mj_name2id(m.get(), mjOBJ_TENDON, "local");
  ASSERT_GE(coupled, 0);
  ASSERT_GE(local, 0);
  m->tendon_frictionloss[coupled] = 1;
  ref->qpos[0] = d->qpos[0];
  ref->qpos[1] = d->qpos[1];
  ref->qfrc_applied[0] = d->qfrc_applied[0] = kin->qfrc_applied[0] = 5;
  mj_fwdKinematics(m.get(), kin.get());
  ASSERT_EQ(kin->ntree_awake, 2);
  EXPECT_NEAR(kin->ten_length[local], .5, MjTol(1e-12, 1e-5));
  EXPECT_NEAR(kin->ten_J[m->ten_J_rowadr[local]], 1, MjTol(1e-12, 1e-5));
  mj_forward(m.get(), ref.get());
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ntree_awake, 2);
  ASSERT_EQ(ref->nl, 0);
  ExpectWakeTendonData(m.get(), d.get(), ref.get());
}


// Test that the free-body implicit (gyroscopic) solve doesn't break the sleep
// qvel=0 invariant. A standalone free body with high viscosity should
// eventually go to sleep, and after sleeping, qvel/qacc must be exactly zero.
TEST_F(SleepTest, FreeBodySleepZeroVelocity) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="implicitfast" viscosity="10"
            sleep_tolerance="0.01">
      <flag sleep="enable" gravity="disable" constraint="disable"
            contact="disable"/>
    </option>
    <worldbody>
      <body>
        <freejoint/>
        <geom type="box" size=".1 .2 .3" mass="1" euler="10 20 30"
              pos=".03 .02 .01"/>
      </body>
    </worldbody>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // give initial velocity (both translational and angular)
  d->qvel[0] = 0.5;
  d->qvel[1] = 0.5;
  d->qvel[2] = 0.5;
  d->qvel[3] = 1.0;
  d->qvel[4] = 2.0;
  d->qvel[5] = 3.0;

  // step until body goes to sleep
  for (int step = 0; step < 1000; step++) {
    mj_step(m.get(), d.get());
    if (d->ntree_awake == 0) break;
  }

  // body should have gone to sleep
  ASSERT_EQ(d->ntree_awake, 0) << "body did not go to sleep";

  // qvel and qacc must be exactly zero for sleeping body
  for (int i = 0; i < 6; i++) {
    EXPECT_EQ(d->qvel[i], 0.0) << "qvel[" << i << "] not zero after sleep";
    EXPECT_EQ(d->qacc[i], 0.0) << "qacc[" << i << "] not zero after sleep";
  }
}

static const char* const kInitIslandFailModel =
    "engine/testdata/sleep/init_island_fail.xml";

// trees marked sleep='init' that cannot be slept compile with a warning and
// start awake
TEST_F(SleepTest, InitIslandFail) {
  const std::string xml_path = GetTestDataFilePath(kInitIslandFailModel);
  mock_warning_handler.ExpectWarnings(
      "3 trees were marked as sleep='init' but only 0 could be slept. Body "
      "'asleep_init0' (id=1) is the root of the first tree that could not be "
      "slept.");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);
  ASSERT_THAT(d, NotNull());
  for (int i = 0; i < m->ntree; i++) {
    EXPECT_LT(d->tree_asleep[i], 0) << i;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}

// applied force keeps a tree awake
void PushControl(const mjModel* m, mjData* d) { d->qfrc_applied[0] = 1; }

// MuJoCo allocations not yet freed, counted by CountingMalloc and CountingFree
std::atomic<int> live_allocations = 0;

void* CountingMalloc(std::size_t size) {
  live_allocations++;
  return std::malloc(size);
}

void CountingFree(void* block) {
  live_allocations--;
  std::free(block);
}

// passive plugin whose instance data is allocated by init and read by compute
int RegisterDataPlugin() {
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = "mujoco.test.sleepdata";
  plugin.capabilityflags |= mjPLUGIN_PASSIVE;
  plugin.nstate = +[](const mjModel* m, int instance) { return 1; };
  plugin.init = +[](const mjModel* m, mjData* d, int instance) {
    d->plugin_data[instance] =
        reinterpret_cast<uintptr_t>(mju_malloc(sizeof(mjtNum)));
    return 0;
  };
  plugin.destroy = +[](mjData* d, int instance) {
    mju_free(reinterpret_cast<void*>(d->plugin_data[instance]));
    d->plugin_data[instance] = 0;
  };
  plugin.reset = +[](const mjModel* m, mjtNum* plugin_state, void* plugin_data,
                     int instance) { *static_cast<mjtNum*>(plugin_data) = 0; };
  plugin.compute = +[](const mjModel* m, mjData* d, int instance, int type) {
    *reinterpret_cast<mjtNum*>(d->plugin_data[instance]) += 1;
  };
  return mjp_registerPlugin(&plugin);
}

// a reset that cannot put sleep='init' trees to sleep warns and leaves them
// awake, allocating and freeing nothing
TEST_F(SleepTest, InitFailureWarnsAndLeavesTreesAwake) {
  static const int plugin_slot = RegisterDataPlugin();
  ASSERT_GE(plugin_slot, 0);
  static constexpr char xml[] = R"(
  <mujoco>
    <extension>
      <plugin plugin="mujoco.test.sleepdata">
        <instance name="data"/>
      </plugin>
    </extension>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body sleep="init">
        <freejoint/>
        <geom size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr model = LoadModelFromString(xml);
  ASSERT_THAT(model, NotNull());
  mju_user_malloc = CountingMalloc;
  mju_user_free = CountingFree;
  mjData* d = mj_makeData(model.get());
  int allocated = live_allocations;
  EXPECT_GE(d->tree_asleep[0], 0);
  mock_warning_handler.ExpectWarnings("could be slept");
  mjcb_control = PushControl;
  mj_resetData(model.get(), d);
  EXPECT_LT(d->tree_asleep[0], 0);
  EXPECT_EQ(live_allocations, allocated);
  mj_resetDataKeyframe(model.get(), d, -1);
  EXPECT_LT(d->tree_asleep[0], 0);
  EXPECT_EQ(live_allocations, allocated);
  mjData* d2 = mj_makeData(model.get());
  EXPECT_THAT(d2, NotNull());
  if (d2) {
    EXPECT_LT(d2->tree_asleep[0], 0);
    mj_step(model.get(), d2);
    mj_deleteData(d2);
  }
  EXPECT_EQ(live_allocations, allocated);
  mjcb_control = nullptr;
  mj_deleteData(d);
  EXPECT_EQ(live_allocations, 0);
  mju_user_malloc = nullptr;
  mju_user_free = nullptr;
}

// Test that a constrained flex eventually goes to sleep.
TEST_F(SleepTest, FlexEdgeSleep) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/flex_edge.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  EXPECT_GT(m->flex_edgeequality[0], 0);
  mjData* d = mj_makeData(m);

  // give initial velocity
  d->qvel[0] = 0.1;

  // step until body goes to sleep
  for (int step = 0; step < 2000; step++) {
    mj_step(m, d);
    if (d->ntree_awake == 0) break;
  }

  EXPECT_EQ(d->ntree_awake, 0) << "flex did not go to sleep";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Test that a constraint-free flex never sleeps.
TEST_F(SleepTest, FlexNoConstraintNeverSleeps) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/flex_nocnstr.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  EXPECT_EQ(m->flex_edgeequality[0], 0);
  mjData* d = mj_makeData(m);

  // step for a while
  for (int step = 0; step < 500; step++) {
    mj_step(m, d);
  }

  // tree should have AUTO_NEVER policy
  EXPECT_EQ(m->tree_sleep_policy[0], mjSLEEP_AUTO_NEVER);
  EXPECT_GT(d->ntree_awake, 0) << "constraint-free flex should not sleep";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Test that mj_sleepState returns correct values for flex objects.
TEST_F(SleepTest, FlexSleepState) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/flex_state.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);

  // initially awake
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, 0), mjS_AWAKE);

  // step until flex goes to sleep
  for (int step = 0; step < 1000; step++) {
    mj_step(m, d);
    if (d->ntree_awake == 0) break;
  }

  // flex should be asleep
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, 0), mjS_ASLEEP);

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Test that a sleeping flex wakes on contact with a falling ball,
// then both go back to sleep after the ball rolls off.
TEST_F(SleepTest, FlexWakeContact) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/flex_contact.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);

  int flexid = mj_name2id(m, mjOBJ_FLEX, "f1");
  ASSERT_GE(flexid, 0);

  // phase 1: flex settles and goes to sleep
  for (int step = 0; step < 5000; step++) {
    mj_step(m, d);
    if (mj_sleepState(m, d, mjOBJ_FLEX, flexid) == mjS_ASLEEP) break;
  }
  ASSERT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, flexid), mjS_ASLEEP)
      << "flex did not go to sleep";

  // phase 2: ball hits flex, flex wakes up
  for (int step = 0; step < 5000; step++) {
    mj_step(m, d);
    if (mj_sleepState(m, d, mjOBJ_FLEX, flexid) == mjS_AWAKE) break;
  }
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, flexid), mjS_AWAKE)
      << "flex should have been woken by ball contact";

  // phase 3: ball rolls off, everything goes back to sleep
  for (int step = 0; step < 10000; step++) {
    mj_step(m, d);
    if (d->ntree_awake == 0) break;
  }
  EXPECT_EQ(d->ntree_awake, 0) << "all trees should be asleep again";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Test full sleep/wake lifecycle with two grippers and two flex objects.
TEST_F(SleepTest, HollowVsSolidSleep) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/hollow_vs_solid.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);

  // look up flex IDs
  int solid_flex = mj_name2id(m, mjOBJ_FLEX, "soft_mesh");
  int hollow_flex = mj_name2id(m, mjOBJ_FLEX, "soft_mesh_2");
  ASSERT_GE(solid_flex, 0);
  ASSERT_GE(hollow_flex, 0);

  // look up actuator IDs
  int grasp_r = mj_name2id(m, mjOBJ_ACTUATOR, "grasp_r");
  int grasp_s = mj_name2id(m, mjOBJ_ACTUATOR, "grasp_s");
  ASSERT_GE(grasp_r, 0);
  ASSERT_GE(grasp_s, 0);

  // phase 1: everything starts awake
  mj_forward(m, d);
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, solid_flex), mjS_AWAKE);
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, hollow_flex), mjS_AWAKE);

  // phase 2: both flexes go to sleep within 500 steps
  for (int step = 0; step < 500; step++) {
    mj_step(m, d);
  }
  ASSERT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, solid_flex), mjS_ASLEEP)
      << "solid flex did not go to sleep";
  ASSERT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, hollow_flex), mjS_ASLEEP)
      << "hollow flex did not go to sleep";

  // phase 3: close gripper_solid (grasp_r), it wakes soft_mesh_2 (hollow)
  d->ctrl[grasp_r] = 1;
  for (int step = 0; step < 2000; step++) {
    mj_step(m, d);
    if (mj_sleepState(m, d, mjOBJ_FLEX, hollow_flex) == mjS_AWAKE) break;
  }
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, hollow_flex), mjS_AWAKE)
      << "hollow flex should be woken by gripper_solid";
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, solid_flex), mjS_ASLEEP)
      << "solid flex should still be asleep";

  // phase 4: close gripper_hollow (grasp_s), it wakes soft_mesh (solid)
  d->ctrl[grasp_s] = 1;
  for (int step = 0; step < 2000; step++) {
    mj_step(m, d);
    if (mj_sleepState(m, d, mjOBJ_FLEX, solid_flex) == mjS_AWAKE) break;
  }
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, solid_flex), mjS_AWAKE)
      << "solid flex should be woken by gripper_hollow";

  // phase 5: open gripper_solid (grasp_r=0), hollow flex goes back to sleep
  // (hollow_vs_solid.xml sets damping="0", so undamped cross-edge CR1 bending
  // modes ring down through floor contact alone and take ~4700 steps to settle)
  d->ctrl[grasp_r] = 0;
  for (int step = 0; step < 6000; step++) {
    mj_step(m, d);
    if (mj_sleepState(m, d, mjOBJ_FLEX, hollow_flex) == mjS_ASLEEP) break;
  }
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, hollow_flex), mjS_ASLEEP)
      << "hollow flex should go back to sleep after gripper release";

  // phase 6: open gripper_hollow (grasp_s=0), solid flex goes back to sleep
  d->ctrl[grasp_s] = 0;
  for (int step = 0; step < 2000; step++) {
    mj_step(m, d);
    if (mj_sleepState(m, d, mjOBJ_FLEX, solid_flex) == mjS_ASLEEP) break;
  }
  EXPECT_EQ(mj_sleepState(m, d, mjOBJ_FLEX, solid_flex), mjS_ASLEEP)
      << "solid flex should go back to sleep after gripper release";

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Test sleep/wake lifecycle with elastic flexes under the discrete integrator
// (both CG and Newton solvers).
TEST_F(SleepTest, FlexSleepDiscrete) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" viscosity="2" sleep_tolerance="0.1">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <flexcomp name="cloth" type="grid" count="3 3 1" spacing=".05 .05 .05"
                radius=".01" dim="2" mass=".3" pos="0 0 .01" dof="full">
        <contact selfcollide="none"/>
        <edge equality="true" solref="0.02 1"/>
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="bend" thickness="0.01"/>
      </flexcomp>
      <flexcomp name="hollow" type="grid" count="2 2 2" spacing=".05 .05 .05"
                radius=".01" dim="3" mass=".4" pos="0.5 0 .035" dof="trilinear">
        <contact selfcollide="none"/>
        <edge equality="strain" solref="0.02 1"/>
      </flexcomp>
      <body name="ball" pos="0 0.01 0.5">
        <freejoint/>
        <geom type="sphere" size=".03" mass=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int cloth_id = mj_name2id(m.get(), mjOBJ_FLEX, "cloth");
  int hollow_id = mj_name2id(m.get(), mjOBJ_FLEX, "hollow");
  ASSERT_GE(cloth_id, 0);
  ASSERT_GE(hollow_id, 0);

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    m->opt.solver = solver;
    MjDataPtr d = MakeData(m);

    // phase 1: cloth and hollow flexes settle onto the plane and fall asleep
    // before the ball reaches them
    for (int step = 0; step < 500; step++) {
      mj_step(m.get(), d.get());
      if (mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id) == mjS_ASLEEP &&
          mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, hollow_id) ==
              mjS_ASLEEP) {
        break;
      }
    }
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id), mjS_ASLEEP)
        << "solver " << solver;
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, hollow_id),
              mjS_ASLEEP)
        << "solver " << solver;

    // phase 2: falling ball impacts cloth and wakes it while hollow stays
    // asleep
    for (int step = 0; step < 2000; step++) {
      mj_step(m.get(), d.get());
      if (mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id) == mjS_AWAKE) {
        break;
      }
    }
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id), mjS_AWAKE)
        << "solver " << solver;
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, hollow_id),
              mjS_ASLEEP)
        << "solver " << solver;

    // phase 3: everything settles back to sleep
    for (int step = 0; step < 5000; step++) {
      mj_step(m.get(), d.get());
      if (d->ntree_awake == 0) {
        break;
      }
    }
    EXPECT_EQ(d->ntree_awake, 0) << "solver " << solver;
  }
}

// Test sleep/wake lifecycle with purely passive elastic flexes (no equality
// constraints, both non-interpolated and trilinear interpolated, including a
// pinned node 0 and a zero-contact floating flex) under the discrete
// integrator.
TEST_F(SleepTest, PassiveFlexSleepDiscrete) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" viscosity="2" sleep_tolerance="0.1">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <flexcomp name="passive_cloth" type="grid" count="3 3 1" spacing=".05 .05 .05"
                radius=".01" dim="2" mass=".3" pos="0 0 .01" dof="full">
        <pin id="0"/>
        <contact selfcollide="none"/>
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both" thickness="0.01"/>
      </flexcomp>
      <flexcomp name="passive_solid" type="grid" count="2 2 2" spacing=".05 .05 .05"
                radius=".01" dim="3" mass=".4" pos="0.5 0 .06" dof="trilinear">
        <pin id="0"/>
        <contact selfcollide="none"/>
        <elasticity young="2e3" poisson="0.2" damping="0.2"/>
      </flexcomp>
      <body name="ball_cloth" pos="0 0.01 0.5">
        <freejoint/>
        <geom type="sphere" size=".03" mass=".1"/>
      </body>
      <body name="ball_solid" pos="0.52 0.02 1.2">
        <freejoint/>
        <geom type="sphere" size=".03" mass=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int cloth_id = mj_name2id(m.get(), mjOBJ_FLEX, "passive_cloth");
  int solid_id = mj_name2id(m.get(), mjOBJ_FLEX, "passive_solid");
  ASSERT_GE(cloth_id, 0);
  ASSERT_GE(solid_id, 0);
  EXPECT_EQ(m->flex_edgeequality[cloth_id], 0);
  EXPECT_EQ(m->flex_edgeequality[solid_id], 0);

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    m->opt.solver = solver;
    MjDataPtr d = MakeData(m);

    // phase 1: both passive flexes settle and fall asleep before the balls
    // reach them
    for (int step = 0; step < 500; step++) {
      mj_step(m.get(), d.get());
      if (mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id) == mjS_ASLEEP &&
          mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, solid_id) == mjS_ASLEEP) {
        break;
      }
    }
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id), mjS_ASLEEP)
        << "solver " << solver;
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, solid_id), mjS_ASLEEP)
        << "solver " << solver;

    // phase 2: ball_cloth impacts passive_cloth and wakes all of its trees
    // while passive_solid stays asleep
    for (int step = 0; step < 2000; step++) {
      mj_step(m.get(), d.get());
      if (mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id) == mjS_AWAKE) {
        break;
      }
    }
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, cloth_id), mjS_AWAKE)
        << "solver " << solver;
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, solid_id), mjS_ASLEEP)
        << "solver " << solver;

    // phase 3: ball_solid impacts passive_solid (whose node 0 is pinned) and
    // wakes all of its dynamic node trees
    for (int step = 0; step < 2000; step++) {
      mj_step(m.get(), d.get());
      if (mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, solid_id) == mjS_AWAKE) {
        break;
      }
    }
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, solid_id), mjS_AWAKE)
        << "solver " << solver;

    // phase 4: everything settles back to sleep
    for (int step = 0; step < 5000; step++) {
      mj_step(m.get(), d.get());
      if (d->ntree_awake == 0) {
        break;
      }
    }
    EXPECT_EQ(d->ntree_awake, 0) << "solver " << solver;
  }

  // also verify a zero-contact floating passive flex sleeps and wakes as one
  // cycle when a single vertex is perturbed
  static constexpr char free_xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="discrete" viscosity="5" sleep_tolerance="0.05">
      <flag sleep="enable" gravity="disable" contact="disable"/>
    </option>
    <worldbody>
      <flexcomp name="free_cloth" type="grid" count="2 2 1" spacing=".05 .05 .05"
                radius=".01" dim="2" mass=".2" dof="full">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both" thickness="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mf = LoadModelFromString(free_xml, error, sizeof(error));
  ASSERT_THAT(mf.get(), NotNull()) << error;
  MjDataPtr df = MakeData(mf);
  df->qvel[0] = 0.01;
  for (int step = 0; step < 500; step++) {
    mj_step(mf.get(), df.get());
    if (df->ntree_awake == 0) {
      break;
    }
  }
  ASSERT_EQ(df->ntree_awake, 0);
  // Switching to a non-metric integrator at runtime wakes the passive flex and
  // prevents individual vertices from sleeping without the metric union
  mf->opt.integrator = mjINT_EULER;
  for (int step = 0; step < 200; step++) {
    mj_step(mf.get(), df.get());
  }
  EXPECT_EQ(df->ntree_awake, mf->ntree);

  // Switching back to discrete allows the passive flex to sleep again as one
  // cycle, and perturbing one vertex wakes all 4 vertex trees
  mf->opt.integrator = mjINT_DISCRETE;
  for (int step = 0; step < 500; step++) {
    mj_step(mf.get(), df.get());
    if (df->ntree_awake == 0) {
      break;
    }
  }
  ASSERT_EQ(df->ntree_awake, 0);
  df->qvel[0] = 1.0;
  mj_step(mf.get(), df.get());
  EXPECT_EQ(df->ntree_awake, mf->ntree);
}

// Test that a metric-coupled elastic flex under integrator="discrete" wakes all
// its dynamic trees as a unit when partially awake (via mj_wakePerturbed,
// mj_wakeCollision, mj_wakeTendon, and mj_wakeEquality), never coupling awake
// and sleeping DOFs.
TEST_F(SleepTest, MetricFlexPartialSleepDiscrete) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" viscosity="5" sleep_tolerance="0.05">
      <flag sleep="enable" gravity="disable" contact="disable"/>
    </option>
    <worldbody>
      <flexcomp name="cloth" count="2 2 1" spacing=".05 .05 .05"
                radius=".01" dim="2" mass=".2">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both"
          thickness="0.01"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->ntree, 4);

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    m->opt.solver = solver;

    // Reference step with all trees awake, perturbing a non-zero tree.
    const int dof1 = m->tree_dofadr[1];
    MjDataPtr d_ref = MakeData(m);
    d_ref->qvel[dof1] = 0.5;
    mj_step(m.get(), d_ref.get());

    // Put all 4 trees into separate sleeping self-cycles, then perturb tree 1.
    // Calling mj_kinematics isolates mj_wakePerturbed (including stale
    // tree_awake == 0 on tree 1) before mj_wakeEquality runs.
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    for (int t = 0; t < m->ntree; t++) {
      d->tree_asleep[t] = t;
    }
    mj_updateSleep(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 0);

    d->qvel[dof1] = 0.5;
    mj_kinematics(m.get(), d.get());
    EXPECT_EQ(d->ntree_awake, m->ntree) << "solver " << solver;

    // Re-sleep all 4 trees, perturb tree 1, and step to check qacc parity.
    for (int t = 0; t < m->ntree; t++) {
      d->tree_asleep[t] = t;
    }
    mj_updateSleep(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 0);
    d->qvel[dof1] = 0.5;
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->ntree_awake, m->ntree) << "solver " << solver;
    for (int i = 0; i < m->nv; i++) {
      EXPECT_NEAR(d->qacc[i], d_ref->qacc[i], MjTol(1e-10, 1e-3))
          << "solver " << solver << " dof " << i;
    }

    // All vertex trees settle and fall asleep together as one island.
    for (int step = 0; step < 500; step++) {
      mj_step(m.get(), d.get());
      if (d->ntree_awake == 0) {
        break;
      }
    }
    EXPECT_EQ(d->ntree_awake, 0) << "solver " << solver;
    for (int t = 0; t < m->ntree; t++) {
      EXPECT_EQ(mj_sleepCycle(d->tree_asleep, m->ntree, t), 0)
          << "solver " << solver << " tree " << t;
    }
  }

  // Verify collision-triggered partial wake: striker touches vertex 0 while a
  // static floor touches all vertices, so mj_wakeCollision must wake trees 1..3
  // before the second mj_collision or floor contacts on trees 1..3 are dropped.
  static constexpr char col_xml[] = R"(
  <mujoco>
    <option integrator="discrete">
      <flag sleep="enable" gravity="disable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" pos="0 0 -.008" size="1 1 .1"/>
      <flexcomp name="cloth" count="2 2 1" spacing=".05 .05 .05"
                radius=".01" dim="2" mass=".2">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both"
          thickness="0.01"/>
      </flexcomp>
      <body name="striker" pos="-.04 -.025 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".02" mass=".05"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mc = LoadModelFromString(col_xml, error, sizeof(error));
  ASSERT_THAT(mc.get(), NotNull()) << error;
  ASSERT_EQ(mc->neq, 0);
  ASSERT_EQ(mc->ntree, 5);
  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    mc->opt.solver = solver;

    MjDataPtr dc_ref = MakeData(mc);
    mj_step(mc.get(), dc_ref.get());
    ASSERT_GT(dc_ref->ncon, 0);

    MjDataPtr dc = MakeData(mc);
    mj_forward(mc.get(), dc.get());
    // Put all 4 flex vertex trees into separate sleeping self-cycles; striker
    // (tree 4) starts awake and overlapping vertex 0.
    for (int t = 0; t < 4; t++) {
      dc->tree_asleep[t] = t;
    }
    mj_updateSleep(mc.get(), dc.get());
    ASSERT_EQ(dc->ntree_awake, 1);

    mj_step(mc.get(), dc.get());
    EXPECT_EQ(dc->ntree_awake, mc->ntree) << "solver " << solver;
    ASSERT_GT(dc->ncon, 0);
    EXPECT_EQ(dc->ncon, dc_ref->ncon) << "solver " << solver;
    for (int i = 0; i < mc->nv; i++) {
      EXPECT_NEAR(dc->qacc[i], dc_ref->qacc[i], MjTol(1e-10, 1e-3))
          << "solver " << solver << " dof " << i;
    }
  }
}

// Test reverse-order multi-flex fixed-point waking, unrelated sleeping flex
// isolation, tendon-triggered partial wake, and shared non-metric flex
// equality waking under integrator="discrete".
TEST_F(SleepTest, MetricFlexChainTendonAndEqualityDiscrete) {
  // f0={b0,b1,b2} and f1={b1,b3,b4} are chained metric flexes; f2={b5,b6,b7}
  // is an unrelated sleeping metric flex; tendon couples awake puller (b8) to
  // b3 via frictionloss (zero stiffness/damping so it is allowed to sleep).
  static constexpr char chain_xml[] = R"(
  <mujoco>
    <option integrator="discrete">
      <flag sleep="enable" gravity="disable"/>
    </option>
    <worldbody>
      <body name="b0" pos="-.05 .05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b1">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b2" pos="-.05 -.05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b3" pos=".05 .05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
        <site name="s3"/>
      </body>
      <body name="b4" pos=".05 -.05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b5" pos="1 .05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b6" pos="1.05 0 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b7" pos="1 -.05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="puller" pos=".15 .05 0">
        <joint type="slide" axis="1 0 0"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
        <site name="sp"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f0" dim="2" radius=".01" body="b0 b1 b2"
            vertex="0 0 0  0 0 0  0 0 0" element="0 1 2">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both"
                    thickness="0.01"/>
      </flex>
      <flex name="f1" dim="2" radius=".01" body="b1 b3 b4"
            vertex="0 0 0  0 0 0  0 0 0" element="0 1 2">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both"
                    thickness="0.01"/>
      </flex>
      <flex name="f2" dim="2" radius=".01" body="b5 b6 b7"
            vertex="0 0 0  0 0 0  0 0 0" element="0 1 2">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both"
                    thickness="0.01"/>
      </flex>
    </deformable>
    <tendon>
      <spatial name="ten" frictionloss="1">
        <site site="s3"/><site site="sp"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(chain_xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->ntree, 9);
  ASSERT_EQ(m->nflex, 3);

  // Subtest 1: reverse-order wake via mj_wakePerturbed (perturbing b3 in f1
  // wakes f1 including shared b1 on pass 1, then f0 on pass 2; f2 and puller
  // remain asleep).
  {
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    for (int t = 0; t < m->ntree; t++) {
      d->tree_asleep[t] = t;
    }
    mj_updateSleep(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 0);

    d->qvel[m->tree_dofadr[3]] = 0.5;
    mj_kinematics(m.get(), d.get());
    for (int t = 0; t < 5; t++) {
      EXPECT_EQ(d->tree_awake[t], 1) << "tree " << t;
    }
    for (int t = 5; t < 9; t++) {
      EXPECT_EQ(d->tree_awake[t], 0) << "tree " << t;
    }
  }

  // Subtest 2: tendon-triggered partial wake via mj_fwdKinematics (awake puller
  // wakes b3 via frictionloss tendon -> mj_wakeTendon wakes f1 and f0 before
  // mj_collision; unrelated f2 remains asleep).
  {
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    for (int t = 0; t < 8; t++) {
      d->tree_asleep[t] = t;
    }
    mj_updateSleep(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 1);

    mj_fwdKinematics(m.get(), d.get());
    for (int t = 0; t < 5; t++) {
      EXPECT_EQ(d->tree_awake[t], 1) << "tree " << t;
    }
    for (int t = 5; t < 8; t++) {
      EXPECT_EQ(d->tree_awake[t], 0) << "tree " << t;
    }
    EXPECT_EQ(d->tree_awake[8], 1);

    // Full step succeeds with no sleeping-contact error and leaves f2 asleep.
    mj_step(m.get(), d.get());
    for (int t = 5; t < 8; t++) {
      EXPECT_EQ(d->tree_awake[t], 0) << "tree " << t;
    }
  }

  // Subtest 3: non-metric flex equality (f_eq={b0,b1,b2}) sharing b1 with a
  // metric flex (f_met={b1,b3,b4}) woken by a connect equality on b3.
  static constexpr char eq_xml[] = R"(
  <mujoco>
    <option integrator="discrete">
      <flag sleep="enable" gravity="disable" contact="disable"/>
    </option>
    <worldbody>
      <body name="b0" pos="-.05 .05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b1">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b2" pos="-.05 -.05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b3" pos=".05 .05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="b4" pos=".05 -.05 0">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
        <joint type="slide"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
      <body name="driver" pos=".05 .05 0">
        <joint type="slide" axis="1 0 0"/>
        <inertial pos="0 0 0" mass=".05" diaginertia="1e-4 1e-4 1e-4"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f_eq" dim="2" radius=".01" body="b0 b1 b2"
            vertex="0 0 0  0 0 0  0 0 0" element="0 1 2"/>
      <flex name="f_met" dim="2" radius=".01" body="b1 b3 b4"
            vertex="0 0 0  0 0 0  0 0 0" element="0 1 2">
        <elasticity young="1e3" poisson="0.2" damping="0.2" elastic2d="both"
                    thickness="0.01"/>
      </flex>
    </deformable>
    <equality>
      <flex flex="f_eq"/>
      <connect body1="driver" body2="b3" anchor="0 0 0"/>
    </equality>
  </mujoco>
  )";
  MjModelPtr meq = LoadModelFromString(eq_xml, error, sizeof(error));
  ASSERT_THAT(meq.get(), NotNull()) << error;
  ASSERT_EQ(meq->ntree, 6);
  MjDataPtr deq = MakeData(meq);
  mj_forward(meq.get(), deq.get());
  for (int t = 0; t < 5; t++) {
    deq->tree_asleep[t] = t;
  }
  mj_updateSleep(meq.get(), deq.get());
  ASSERT_EQ(deq->ntree_awake, 1);

  mj_step(meq.get(), deq.get());
  EXPECT_EQ(deq->ntree_awake, meq->ntree);
}

// Test that a dim="0" viscous flex under integrator="discrete" wakes all its
// dynamic trees as a unit when partially awake (both via mj_wakePerturbed and
// via mj_wakeCollision), never coupling awake and sleeping DOFs.
TEST_F(SleepTest, Dim0ViscousFlexMixedSleepDiscrete) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" sleep_tolerance="0.05">
      <flag sleep="enable" gravity="disable"/>
    </option>
    <worldbody>
      <body name="p0" pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
      </body>
      <body name="p1" pos="0.02 0 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
      </body>
      <body name="p2" pos="0 0.02 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="visc" dim="0" radius="0.01" body="world p0 p1 p2"
            vertex="0.01 0.01 0  0 0 0  0.02 0 0  0 0.02 0" element="0 1 2 3"/>
    </deformable>
  </mujoco>
  )";
  char error[1024];
  mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
  ASSERT_THAT(spec, NotNull()) << error;
  mjsFlex* flex = mjs_asFlex(mjs_findElement(spec, mjOBJ_FLEX, "visc"));
  ASSERT_THAT(flex, NotNull());
  flex->viscosity = 10;
  MjModelPtr m(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(m.get(), NotNull());

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    m->opt.solver = solver;

    // Reference step with all trees awake.
    MjDataPtr d_ref = MakeData(m);
    d_ref->qvel[0] = 0.5;
    mj_step(m.get(), d_ref.get());

    // Force p1 and p2 into sleeping self-cycles while p0 is awake and moving.
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    d->tree_asleep[1] = 1;
    d->tree_asleep[2] = 2;
    mj_updateSleep(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 1);

    d->qvel[0] = 0.5;
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->ntree_awake, m->ntree) << "solver " << solver;
    for (int i = 0; i < m->nv; i++) {
      EXPECT_NEAR(d->qacc[i], d_ref->qacc[i], MjTol(1e-10, 1e-3))
          << "solver " << solver << " dof " << i;
      EXPECT_NEAR(d->qfrc_damper[i], d_ref->qfrc_damper[i], MjTol(1e-10, 1e-3))
          << "solver " << solver << " dof " << i;
    }

    // All three particles settle and fall asleep together as one island.
    for (int step = 0; step < 500; step++) {
      mj_step(m.get(), d.get());
      if (d->ntree_awake == 0) {
        break;
      }
    }
    EXPECT_EQ(d->ntree_awake, 0) << "solver " << solver;
  }

  // Also test collision-triggered partial wake (separate sleeping cycles woken
  // via mj_wakeCollision -> mj_wakeEquality).
  static constexpr char col_xml[] = R"(
  <mujoco>
    <option integrator="discrete" sleep_tolerance="0.05">
      <flag sleep="enable" gravity="disable"/>
    </option>
    <worldbody>
      <body name="p0" pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
      </body>
      <body name="p1" pos="0.02 0 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>
      </body>
      <body name="striker" pos="-0.025 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.016" mass="0.05"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="visc" dim="0" radius="0.01" body="p0 p1"
            vertex="0 0 0  0.02 0 0" element="0 1"/>
    </deformable>
  </mujoco>
  )";
  mjSpec* spec_c = mj_parseXMLString(col_xml, nullptr, error, sizeof(error));
  ASSERT_THAT(spec_c, NotNull()) << error;
  mjsFlex* flex_c = mjs_asFlex(mjs_findElement(spec_c, mjOBJ_FLEX, "visc"));
  ASSERT_THAT(flex_c, NotNull());
  flex_c->viscosity = 10;
  MjModelPtr mc(mj_compile(spec_c, nullptr));
  mj_deleteSpec(spec_c);
  ASSERT_THAT(mc.get(), NotNull());
  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    mc->opt.solver = solver;
    MjDataPtr dc = MakeData(mc);
    mj_forward(mc.get(), dc.get());
    // Put p0 and p1 into separate sleeping cycles; striker starts awake and
    // overlapping p0 so mj_wakeCollision wakes only p0's cycle.
    dc->tree_asleep[0] = 0;
    dc->tree_asleep[1] = 1;
    mj_updateSleep(mc.get(), dc.get());
    ASSERT_EQ(dc->ntree_awake, 1);

    mj_step(mc.get(), dc.get());
    EXPECT_EQ(dc->ntree_awake, mc->ntree) << "solver " << solver;
    for (int i = 0; i < mc->nv; i++) {
      EXPECT_TRUE(std::isfinite(dc->qacc[i]))
          << "solver " << solver << " dof " << i;
    }
  }
}

// Test that a sleeping flex touching a non-world static body doesn't crash.
TEST_F(SleepTest, FlexStaticContact) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/flex_static.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);

  // step until flex goes to sleep, should not throw
  for (int step = 0; step < 1000; step++) {
    mj_step(m, d);
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

// Test that a sleeping flex near a mocap body doesn't crash.
TEST_F(SleepTest, FlexMocapContact) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/sleep/flex_mocap.xml");
  char error[1024];
  mjModel* m = mj_loadXML(xml_path.c_str(), 0, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  mjData* d = mj_makeData(m);

  for (int step = 0; step < 200; step++) {
    mj_step(m, d);
  }

  mj_deleteData(d);
  mj_deleteModel(m);
}

// mocap bodies are their own weld root: dragging into a sleeping tree wakes it
TEST_F(SleepTest, MocapWakes) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body name="hand" mocap="true" pos="2 0 .1">
        <geom type="sphere" size=".1"/>
        <body name="finger">
          <geom type="sphere" size=".05" pos=".1 0 0"/>
        </body>
      </body>
      <body name="box" pos="0 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  // mocap body is its own weld root, static child inherits it,
  // box is its own (jointed)
  int hand = mj_name2id(m.get(), mjOBJ_BODY, "hand");
  int finger = mj_name2id(m.get(), mjOBJ_BODY, "finger");
  EXPECT_EQ(m->body_weldid[hand], hand);
  EXPECT_EQ(m->body_weldid[finger], hand);

  // let the box fall asleep
  MjDataPtr d = MakeData(m);
  int steps = 0;
  while (d->ntree_awake > 0 && steps++ < 10000) {
    mj_step(m.get(), d.get());
  }
  ASSERT_EQ(d->ntree_awake, 0);

  // drag the mocap hand into the sleeping box: box wakes
  d->mocap_pos[0] = 0;
  mj_step(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, 1);
}

// mocap bodies do not generate contacts with static bodies or each other
TEST_F(SleepTest, MocapNoStaticContacts) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body mocap="true" pos="0 0 .05">
        <geom type="sphere" size=".1"/>
      </body>
      <body mocap="true" pos=".05 0 .05">
        <geom type="sphere" size=".1"/>
      </body>
      <geom type="box" size=".1 .1 .1" pos="-.05 0 .05"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // everything interpenetrates, nothing can move: no contacts
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->ncon, 0);
}

// a plane on a mocap body collides like a plane on a static body
TEST_F(SleepTest, MocapPlane) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body mocap="true">
        <geom type="plane" size="5 5 .1"/>
      </body>
      <body pos="0 0 .5">
        <freejoint/>
        <geom type="box" size=".1 .1 .1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // box falls onto the mocap plane and rests on it
  while (d->time < 2) {
    mj_step(m.get(), d.get());
  }
  EXPECT_GT(d->ncon, 0);
  EXPECT_NEAR(d->qpos[2], 0.1, 1e-3);
}

// a tree welded by equality to a mocap body is woken when asleep
TEST_F(SleepTest, MocapWeldEqualityWakes) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body name="target" mocap="true" pos="2 0 .5">
        <geom type="sphere" size=".05" contype="0" conaffinity="0"/>
      </body>
      <body name="box" pos="0 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1"/>
      </body>
    </worldbody>
    <equality>
      <weld name="grab" body1="target" body2="box" active="false"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  // equality inactive: box falls asleep on the floor
  int steps = 0;
  while (d->ntree_awake > 0 && steps++ < 10000) {
    mj_step(m.get(), d.get());
  }
  ASSERT_EQ(d->ntree_awake, 0);

  // activate the weld to the mocap body: box wakes
  d->eq_active[mj_name2id(m.get(), mjOBJ_EQUALITY, "grab")] = 1;
  mj_step(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, 1);
}

// plugin whose init runs kinematics before mj_resetData, like the cable plugin
// state: xpos of the last body, computed at init
void RegisterKinematicsPlugin() {
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = "mujoco.test.kinematics";
  plugin.nstate = +[](const mjModel* m, int instance) { return 3; };
  plugin.init = +[](const mjModel* m, mjData* d, int instance) {
    mju_copy(d->qpos, m->qpos0, m->nq);
    mj_kinematics(m, d);
    mju_copy3(d->plugin_state + m->plugin_stateadr[instance],
              d->xpos + 3 * (m->nbody - 1));
    return 0;
  };
  mjp_registerPlugin(&plugin);
}

// plugin init sees all trees awake and static bodies posed
TEST_F(SleepTest, PluginInitKinematics) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <extension>
      <plugin plugin="mujoco.test.kinematics">
        <instance name="kinematics"/>
      </plugin>
    </extension>
    <worldbody>
      <body>
        <joint/>
        <geom size=".1"/>
      </body>
      <body pos="0 0 1">
        <body pos="1 0 0">
          <joint/>
          <geom size=".1"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  RegisterKinematicsPlugin();
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  // zero-filled buffers: uninitialized sleep state would put both trees in one
  // sleep cycle through tree 0; mjData buffers must be 64-byte aligned
  mju_user_malloc = +[](size_t size) {
    void* ptr = ::operator new(size, std::align_val_t(64));
    std::memset(ptr, 0, size);
    return ptr;
  };
  mju_user_free =
      +[](void* ptr) { ::operator delete(ptr, std::align_val_t(64)); };
  mjData* d = mj_makeData(m.get());
  mj_forward(m.get(), d);
  EXPECT_EQ(AsVector(d->plugin_state, 3),
            AsVector(d->xpos + 3 * (m->nbody - 1), 3));
  mj_deleteData(d);
  mju_user_malloc = nullptr;
  mju_user_free = nullptr;
}

// tactile sensors reference mjOBJ_MESH without aborting in mj_sleepState
TEST_F(SleepTest, TactileSensorSleepState) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <asset>
      <mesh name="sensor_mesh"
            vertex="0 0 0  1 0 0  0 1 0  0 0 1"
            face="0 2 1  0 1 3  0 3 2  1 2 3"/>
    </asset>
    <worldbody>
      <geom name="static_sensor_geom" type="mesh" mesh="sensor_mesh"/>
      <body name="awake_collider" pos="0.1 0.1 0.05">
        <freejoint/>
        <geom type="sphere" size="0.2"/>
      </body>
      <body name="sleeping_body" pos="5 0 1" sleep="init">
        <freejoint/>
        <geom name="sleeping_sensor_geom" type="mesh" mesh="sensor_mesh"/>
      </body>
    </worldbody>
    <sensor>
      <tactile geom="static_sensor_geom" mesh="sensor_mesh"/>
      <tactile geom="sleeping_sensor_geom" mesh="sensor_mesh"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());
  EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_MESH, 0), mjS_STATIC);
  EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_SENSOR, 0), mjS_AWAKE);
  EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_SENSOR, 1), mjS_ASLEEP);

  // static tactile sensor still detects penetration from awake_collider
  MjDataPtr d_nosleep = MakeData(m);
  m->opt.enableflags &= ~mjENBL_SLEEP;
  mj_forward(m.get(), d_nosleep.get());
  for (int k = 0; k < m->sensor_dim[0]; k++) {
    EXPECT_EQ(d->sensordata[k], d_nosleep->sensordata[k]);
  }
}

// 2-tree tendon with frictionloss wakes sleeping tree when coupled tree moves
TEST_F(SleepTest, WakeTendonFrictionloss) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" timestep="0.01">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="b0" pos="0 0 0">
        <joint name="j0" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1"/>
      </body>
      <body name="b1" pos="0 1 0">
        <joint name="j1" type="slide" axis="1 0 0"/>
        <geom size="0.1" mass="1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t" frictionloss="5.0">
        <joint joint="j0" coef="1"/>
        <joint joint="j1" coef="-1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m_sleep = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m_sleep.get(), NotNull()) << error;
  MjDataPtr d_sleep = MakeData(m_sleep);
  mj_forward(m_sleep.get(), d_sleep.get());
  d_sleep->tree_asleep[1] = 1;
  mj_updateSleep(m_sleep.get(), d_sleep.get());
  ASSERT_EQ(d_sleep->tree_awake[1], 0);

  MjModelPtr m_nosleep = LoadModelFromString(xml, error, sizeof(error));
  m_nosleep->opt.enableflags &= ~mjENBL_SLEEP;
  MjDataPtr d_nosleep = MakeData(m_nosleep);

  d_sleep->qvel[0] = 2.0;
  d_nosleep->qvel[0] = 2.0;

  mj_step(m_sleep.get(), d_sleep.get());
  mj_step(m_nosleep.get(), d_nosleep.get());

  EXPECT_EQ(d_sleep->tree_awake[1], 1);
  EXPECT_NEAR(d_sleep->qvel[0], d_nosleep->qvel[0], MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d_sleep->qvel[1], d_nosleep->qvel[1], MjTol(1e-12, 1e-5));
}

// flex equality wakes all sleeping trees, and mj_sleepState(mjOBJ_FLEX) checks
// all vertices
TEST_F(SleepTest, WakeEqualityFlexMultipleSleepingTreesAndSleepState) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" timestep="0.01">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="v0" pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.05" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="v1" pos="1 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.05" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="v2" pos="2 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.05" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="chain" dim="1" body="v0 v1 v2" element="0 1 1 2"/>
    </deformable>
    <equality>
      <flex flex="chain"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  d->tree_asleep[0] = 0;
  d->tree_asleep[2] = 2;
  mj_updateSleep(m.get(), d.get());

  // before mj_wakeEquality: v0 and v2 are asleep, v1 is awake -> flex must
  // report AWAKE
  EXPECT_EQ(d->tree_awake[0], 0);
  EXPECT_EQ(d->tree_awake[1], 1);
  EXPECT_EQ(d->tree_awake[2], 0);
  EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, 0), mjS_AWAKE);

  // mj_forward triggers mj_wakeEquality, which must wake BOTH v0 and v2
  d->qvel[1] = 1.0;
  mj_step(m.get(), d.get());
  EXPECT_EQ(d->tree_awake[0], 1);
  EXPECT_EQ(d->tree_awake[1], 1);
  EXPECT_EQ(d->tree_awake[2], 1);
}

// site-transmission actuator with refsite checks sleep state of both site and
// refsite
TEST_F(SleepTest, SiteActuatorRefsiteSleepState) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0" timestep="0.01">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <site name="world_site1" pos="0 0 0"/>
      <site name="world_site2" pos="0 1 0"/>
      <body name="moving_ref" pos="0 0 0">
        <joint name="j_ref" type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.1" mass="1"/>
        <site name="ref_site" pos="0 0 0"/>
      </body>
      <body name="sleeper" pos="3 0 0" sleep="init">
        <freejoint/>
        <geom type="sphere" size="0.1" mass="1"/>
        <site name="sleep_site" pos="0 0 0"/>
      </body>
    </worldbody>
    <actuator>
      <general site="world_site1" refsite="ref_site" gear="1 0 0 0 0 0"/>
      <general site="world_site1" refsite="sleep_site" gear="1 0 0 0 0 0"/>
      <general site="world_site1" refsite="world_site2" gear="1 0 0 0 0 0"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d_sleep = MakeData(m);

  d_sleep->qpos[0] = 0.5;
  d_sleep->qvel[0] = 1.2;
  d_sleep->ctrl[0] = 3.0;
  mj_forward(m.get(), d_sleep.get());

  EXPECT_EQ(mj_sleepState(m.get(), d_sleep.get(), mjOBJ_ACTUATOR, 0),
            mjS_AWAKE);
  EXPECT_EQ(mj_sleepState(m.get(), d_sleep.get(), mjOBJ_ACTUATOR, 1),
            mjS_ASLEEP);
  EXPECT_EQ(mj_sleepState(m.get(), d_sleep.get(), mjOBJ_ACTUATOR, 2),
            mjS_STATIC);

  MjDataPtr d_nosleep = MakeData(m);
  mj_copyData(d_nosleep.get(), m.get(), d_sleep.get());
  m->opt.enableflags &= ~mjENBL_SLEEP;
  mj_forward(m.get(), d_nosleep.get());

  EXPECT_NEAR(d_sleep->actuator_length[0], d_nosleep->actuator_length[0],
              MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d_sleep->actuator_velocity[0], d_nosleep->actuator_velocity[0],
              MjTol(1e-12, 1e-5));
  EXPECT_NEAR(d_sleep->qfrc_actuator[0], d_nosleep->qfrc_actuator[0],
              MjTol(1e-12, 1e-5));
}

// subtree contact and insidesite sensors on a static parent body remain awake
// when a descendant kinematic tree is awake
TEST_F(SleepTest, SubtreeSensorStaticParentWithAwakeChild) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 .1"/>
      <site name="zone" type="box" size=".5 .5 .5" pos="0 0 .1"/>
      <body name="container" pos="0 0 1">
        <body name="ball" pos="0 0 0">
          <joint type="slide" axis="0 0 1"/>
          <geom type="sphere" size=".15"/>
        </body>
      </body>
      <body name="sleeper" pos="3 0 1" sleep="init">
        <freejoint/>
        <geom type="sphere" size=".1"/>
      </body>
    </worldbody>
    <sensor>
      <contact subtree1="container" geom2="floor"/>
      <insidesite site="zone" objtype="body" objname="container"/>
      <insidesite site="zone" objtype="xbody" objname="container" enclosed="true"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d_sleep = MakeData(m);
  ASSERT_EQ(d_sleep->ntree_awake, 1);
  ASSERT_LT(d_sleep->nbody_awake, m->nbody);

  // move awake child ball down into the site and into contact with the floor
  d_sleep->qpos[0] = -0.9;
  mj_forward(m.get(), d_sleep.get());

  EXPECT_EQ(mj_sleepState(m.get(), d_sleep.get(), mjOBJ_SENSOR, 0), mjS_AWAKE);
  EXPECT_EQ(mj_sleepState(m.get(), d_sleep.get(), mjOBJ_SENSOR, 1), mjS_AWAKE);
  EXPECT_EQ(mj_sleepState(m.get(), d_sleep.get(), mjOBJ_SENSOR, 2), mjS_AWAKE);

  MjDataPtr d_nosleep = MakeData(m);
  mj_copyData(d_nosleep.get(), m.get(), d_sleep.get());
  m->opt.enableflags &= ~mjENBL_SLEEP;
  mj_forward(m.get(), d_nosleep.get());

  EXPECT_EQ(d_nosleep->sensordata[0], 1);
  EXPECT_EQ(d_nosleep->sensordata[1], 1);
  EXPECT_EQ(d_sleep->sensordata[0], d_nosleep->sensordata[0]);
  EXPECT_EQ(d_sleep->sensordata[1], d_nosleep->sensordata[1]);
  EXPECT_NEAR(d_sleep->sensordata[2], d_nosleep->sensordata[2],
              MjTol(1e-12, 1e-5));
}

// mjTOPIC_SLEEP debug logging safely clamps buffer position when >300 trees
// sleep and wake
TEST_F(SleepTest, SleepTopicLoggingTruncatesSafelyWithManyTrees) {
  constexpr int kNumTrees = 350;
  string xml =
      R"(<mujoco><option gravity="0 0 0"><flag sleep="enable"/></option><worldbody>)";
  for (int i = 0; i < kNumTrees; i++) {
    xml += "<body pos=\"" + std::to_string(i) +
           " 0 0\">"
           "<joint name=\"j" +
           std::to_string(i) +
           "\" type=\"slide\" axis=\"1 0 0\"/>"
           "<geom type=\"sphere\" size=\"0.05\" mass=\"1\" contype=\"0\" "
           "conaffinity=\"0\"/>"
           "</body>";
  }
  xml += "</worldbody><equality>";
  for (int i = 0; i + 1 < kNumTrees; i++) {
    xml += "<joint joint1=\"j" + std::to_string(i) + "\" joint2=\"j" +
           std::to_string(i + 1) + "\"/>";
  }
  xml += "</equality></mujoco>";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  static vector<string>* subjects = nullptr;
  vector<string> captured;
  subjects = &captured;

  mjLogConfig orig_cfg = mju_getLogConfig();
  mjLogConfig cfg = orig_cfg;
  cfg.logto_console = false;
  cfg.logto_file = false;
  cfg.topics = (1 << (mjTOPIC_SLEEP - 1));
  mju_setLogConfig(cfg);
  mjfLogHandler prev_handler = mju_setLogHandler(+[](const mjLogMessage* msg) {
    if (subjects && msg->topic == mjTOPIC_SLEEP) {
      subjects->emplace_back(msg->subject);
    }
  });

  // mark all 350 coupled trees ready to sleep (-1); step 1 sleeps the 350-tree
  // island via mj_sleepTrees, step 2 wakes it via mj_wakeIsland
  for (int i = 0; i < kNumTrees; i++) {
    d->tree_asleep[i] = -1;
  }
  mj_step(m.get(), d.get());
  int ntree_after_sleep = d->ntree_awake;

  d->qvel[0] = 1.0;
  mj_step(m.get(), d.get());
  int ntree_after_wake = d->ntree_awake;

  mju_setLogHandler(prev_handler);
  mju_setLogConfig(orig_cfg);
  subjects = nullptr;

  EXPECT_EQ(ntree_after_sleep, 0);
  EXPECT_EQ(ntree_after_wake, kNumTrees);
#ifndef MJ_DISABLE_DEBUG_TRACING
  ASSERT_EQ(captured.size(), 2);
  EXPECT_THAT(captured[0], HasSubstr("slept trees 0 1 2"));
  EXPECT_THAT(captured[1], HasSubstr("woke due to perturbation trees 0 1 2"));
  EXPECT_LT(captured[0].size(), 1024u);
  EXPECT_LT(captured[1].size(), 1024u);
#endif
}

TEST_F(SleepTest, InlineHelpersMatchSleepState) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <site name="ws0" pos="0 0 0"/>
      <site name="ws1" pos="0 1 0"/>
      <body name="b0" pos="1 0 0">
        <joint name="j0" type="hinge"/>
        <geom type="sphere" size="0.1"/>
        <site name="s0" pos="0 0 0"/>
      </body>
      <body name="b1" pos="2 0 0" sleep="init">
        <joint name="j1" type="hinge"/>
        <geom type="sphere" size="0.1"/>
        <site name="s1" pos="0 0 0"/>
      </body>
      <body name="b2" pos="3 0 0" sleep="init">
        <joint name="j2" type="hinge"/>
        <geom type="sphere" size="0.1"/>
        <site name="s2" pos="0 0 0"/>
      </body>
      <body name="b3" pos="4 0 0" sleep="init">
        <joint name="j3" type="ball"/>
        <geom type="sphere" size="0.1"/>
        <site name="s3" pos="0 0 0"/>
      </body>
      <body name="b4" pos="5 0 0">
        <joint name="j4" type="hinge"/>
        <geom type="sphere" size="0.1"/>
      </body>
      <body name="b5" pos="6 0 0">
        <joint name="j5" type="hinge"/>
        <geom type="sphere" size="0.1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t_static">
        <site site="ws0"/>
        <site site="ws1"/>
      </spatial>
      <fixed name="t_one_awake">
        <joint joint="j0" coef="1"/>
      </fixed>
      <fixed name="t_one_asleep">
        <joint joint="j1" coef="1"/>
      </fixed>
      <fixed name="t_two_mixed">
        <joint joint="j0" coef="1"/>
        <joint joint="j1" coef="1"/>
      </fixed>
      <fixed name="t_two_asleep">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="1"/>
      </fixed>
      <fixed name="t_three">
        <joint joint="j0" coef="1"/>
        <joint joint="j4" coef="1"/>
        <joint joint="j5" coef="1"/>
      </fixed>
    </tendon>
    <actuator>
      <motor joint="j0"/>
      <motor joint="j1"/>
      <motor jointinparent="j3"/>
      <motor tendon="t_static"/>
      <motor tendon="t_one_awake"/>
      <motor tendon="t_one_asleep"/>
      <motor tendon="t_two_mixed"/>
      <motor tendon="t_two_asleep"/>
      <motor tendon="t_three"/>
      <motor site="s0"/>
      <motor site="s1" refsite="s2"/>
      <motor site="ws0" refsite="ws1"/>
      <adhesion body="b1" ctrlrange="0 1"/>
      <motor cranksite="s1" slidersite="s2" cranklength="1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  for (int i = 0; i < m->njnt; i++) {
    EXPECT_EQ(mj_jointSleepState(m.get(), d.get(), i),
              mj_sleepState(m.get(), d.get(), mjOBJ_JOINT, i));
  }
  for (int i = 0; i < m->nv; i++) {
    EXPECT_EQ(mj_dofSleepState(m.get(), d.get(), i),
              mj_sleepState(m.get(), d.get(), mjOBJ_DOF, i));
  }
  for (int i = 0; i < m->ntendon; i++) {
    EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), i),
              mj_sleepState(m.get(), d.get(), mjOBJ_TENDON, i));
  }
  for (int i = 0; i < m->nactuator; i++) {
    EXPECT_EQ(mj_actuatorSleepState(m.get(), d.get(), i),
              mj_sleepState(m.get(), d.get(), mjOBJ_ACTUATOR, i));
  }

  // verify expected tendon states across 0, 1, 2, >2 trees
  EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), 0), mjS_STATIC);
  EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), 1), mjS_AWAKE);
  EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), 2), mjS_ASLEEP);
  EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), 3), mjS_AWAKE);
  EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), 4), mjS_ASLEEP);
  EXPECT_EQ(mj_tendonSleepState(m.get(), d.get(), 5), mjS_AWAKE);
}

TEST_F(SleepTest, SleepingDofQaccZeroWithNoConstraints) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.0078125" sleep_tolerance="0.05">
      <flag sleep="enable" island="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.01"/>
      <body name="box" pos="0 0 0.1">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1"/>
        <site name="imu"/>
      </body>
      <body name="awake_box" pos="2 0 5">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1"/>
      </body>
    </worldbody>
    <sensor>
      <accelerometer site="imu"/>
    </sensor>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  for (int i = 0; i < 40 && d->tree_awake[0] != 0; i++) {
    mj_step(m.get(), d.get());
  }
  ASSERT_EQ(d->tree_awake[0], 0);
  ASSERT_EQ(d->tree_awake[1], 1);
  // post-sleep acceleration zeroing invalidates cached rnePostConstraint output
  EXPECT_EQ(d->flg_rnepost, 0);

  // step once more with no active constraints (0 < nv_awake < nv)
  mj_step(m.get(), d.get());
  ASSERT_EQ(d->nefc, 0);
  ASSERT_EQ(d->nv_awake, 6);
  for (int i = 0; i < 6; i++) {
    EXPECT_EQ(d->qacc_smooth[i], 0);
    EXPECT_EQ(d->qacc[i], 0);
  }
  EXPECT_MJTNUM_EQ(d->qacc[8], m->opt.gravity[2]);
  mj_rnePostConstraint(m.get(), d.get());
  EXPECT_THAT(AsVector(d->cacc + 6, 6),
              ElementsAre(0, 0, 0, 0, 0, -m->opt.gravity[2]));
}

void StepUntilAsleep(const mjModel* m, mjData* d) {
  for (int step = 0; d->ntree_awake > 0 && step < 5000; step++) {
    mj_step(m, d);
  }
  ASSERT_EQ(d->ntree_awake, 0);
}

// Two sleepable trees connected by an actuator-driven capstan tendon (site or
// wrapped cylinder): both sleep at rest, perturbing one wakes the other when
// friction is active, and leaves it asleep when zeroed or lifted off.
TEST_F(SleepTest, CapstanTwoTreeSleepWake) {
  static constexpr char kSiteXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body pos="-1 0 0" sleep="allowed">
        <joint type="slide" axis="-1 0 0" damping="10"/>
        <geom size="0.05" mass="1"/>
        <site name="s0"/>
      </body>
      <site name="peg" pos="0 0 1"/>
      <body pos="1 0 0" sleep="allowed">
        <joint type="slide" axis="1 0 0" damping="10"/>
        <geom size="0.05" mass="1"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t">
        <site site="s0"/>
        <site site="peg" capstan="0.4"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="t"/>
    </actuator>
  </mujoco>)";
  static constexpr char kGeomXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body pos="-1 0 0" sleep="allowed">
        <joint type="slide" axis="-1 0 0" damping="10"/>
        <geom size="0.05" mass="1"/>
        <site name="s0"/>
      </body>
      <body name="sheave" pos="0 0 0.5" sleep="allowed">
        <joint type="hinge" axis="0 1 0" damping="5"/>
        <geom name="cyl" type="cylinder" size="0.1 0.1" euler="90 0 0"
              mass="1"/>
      </body>
      <site name="side" pos="0 0 0.8"/>
      <site name="s1" pos="1 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="t">
        <site site="s0"/>
        <geom geom="cyl" sidesite="side" capstan="0.4"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    <actuator>
      <motor tendon="t"/>
    </actuator>
  </mujoco>)";

  char error[1024];
  for (bool is_geom : {false, true}) {
    MjModelPtr m = LoadModelFromString(is_geom ? kGeomXml : kSiteXml, error,
                                       sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);

    StepUntilAsleep(m.get(), d.get());
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->ntree_awake, 0);
    EXPECT_EQ(d->nf, 0);
    EXPECT_EQ(d->ten_tref[0], 0);
    EXPECT_EQ(d->qacc[0], 0);
    EXPECT_EQ(d->qacc_smooth[0], 0);

    d->qvel[0] = 0.5;
    mj_step(m.get(), d.get());
    EXPECT_GT(d->cap_beta[0], 0);
    EXPECT_EQ(d->ntree_awake, 2);
    EXPECT_EQ(d->nf, 1);

    // isolated sleeping singleton wakes via mj_wakeTendon, not mj_wakeIsland
    mj_resetData(m.get(), d.get());
    mj_forward(m.get(), d.get());
    d->tree_asleep[1] = 1;
    mj_updateSleep(m.get(), d.get());
    ASSERT_EQ(d->tree_awake[0], 1);
    ASSERT_EQ(d->tree_awake[1], 0);
    d->qvel[0] = 0.5;
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->tree_awake[1], 1);
    EXPECT_EQ(d->nf, 1);

    // disable friction: zero wrap_capstan (site) or lift off cylinder (geom)
    if (is_geom) {
      m->body_pos[3 * mj_name2id(m.get(), mjOBJ_BODY, "sheave") + 2] = -0.5;
      m->site_pos[3 * mj_name2id(m.get(), mjOBJ_SITE, "side") + 2] = -0.2;
      mj_resetData(m.get(), d.get());
    } else {
      m->wrap_capstan[1] = 0;
    }
    StepUntilAsleep(m.get(), d.get());
    d->qvel[0] = 0.5;
    mj_step(m.get(), d.get());
    EXPECT_EQ(d->tree_awake[0], 1);
    EXPECT_EQ(d->tree_awake[1], 0);
    EXPECT_EQ(d->nf, 0);
  }
}

// Tendon spanning 3 trees gets AUTO_NEVER and rejects explicit sleep="allowed".
TEST_F(SleepTest, CapstanThreeTreeSleepPolicy) {
  static constexpr char kXmlFmt[] = R"(
  <mujoco>
    <option integrator="%s" gravity="0 0 0">
      <flag sleep="enable" contact="disable"/>
    </option>
    <worldbody>
      <body pos="0 0 0" %s>
        <joint type="slide" axis="1 0 0"/>
        <geom size=".05" mass=".2"/>
        <site name="s0"/>
      </body>
      <body pos=".5 0 .3">
        <joint type="slide" axis="0 0 1"/>
        <geom size=".05" mass=".2"/>
        <site name="s1"/>
      </body>
      <body pos="1 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".05" mass=".2"/>
        <site name="s2"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="50" springlength="0 2">
        <site site="s0"/>
        <site site="s1" capstan="0.4"/>
        <site site="s2"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char xml[1024], error[1024];
  for (const char* integrator : {"Euler", "discrete"}) {
    std::snprintf(xml, sizeof(xml), kXmlFmt, integrator, "");
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    ASSERT_EQ(m->tendon_treenum[0], 3);
    MjDataPtr d = MakeData(m);
    for (int t = 0; t < 3; t++) {
      EXPECT_EQ(m->tree_sleep_policy[t], mjSLEEP_AUTO_NEVER);
      if (t > 0) {
        d->tree_asleep[t] = t;
        d->tree_awake[t] = 0;
      }
    }
    mj_forward(m.get(), d.get());
    for (int t = 0; t < 3; t++) EXPECT_EQ(d->tree_awake[t], 1);
  }

  std::snprintf(xml, sizeof(xml), kXmlFmt, "Euler", R"(sleep="allowed")");
  EXPECT_EQ(LoadModelFromString(xml, error, sizeof(error)).get(), nullptr);
  EXPECT_THAT(error, testing::HasSubstr("spans more than 2 trees"));
}

// trackcom and targetbodycom cameras and lights on or targeting static bodies
// (including worldbody) update and report accurate sleep states when their
// dynamic or mocap descendants move.
TEST_F(SleepTest, CamLightStaticSubtree) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <site name="ref" pos="0 0 1"/>
      <light name="world_trackcom" pos="0 0 3" mode="trackcom"/>
      <camera name="world_trackcom" pos="0 -3 2" mode="trackcom"/>
      <light name="world_tgt_base" pos="0 -4 3" mode="targetbodycom"
        target="base"/>
      <camera name="world_tgt_world" pos="0 -5 2" mode="targetbodycom"
        target="world"/>
      <light name="world_tgt_mover" pos="1 -3 2" mode="targetbody"
        target="mover"/>
      <camera name="world_fixed" pos="2 0 1"/>
      <body name="pedestal" pos="-4 0 0">
        <geom size=".1"/>
        <light name="ped_trackcom" pos="0 0 2" mode="trackcom"/>
        <camera name="ped_tgt_ped" pos="0 -2 1" mode="targetbodycom"
          target="pedestal"/>
      </body>
      <body name="base" pos="1 0 0">
        <geom size=".1"/>
        <light name="base_trackcom" pos="0 0 2" mode="trackcom"/>
        <camera name="base_trackcom" pos="0 -2 1" mode="trackcom"/>
        <camera name="base_track" pos="0 -2 2" mode="track"/>
        <body name="mover" sleep="init">
          <joint type="slide" axis="1 0 0"/>
          <geom size=".1" mass="1"/>
        </body>
      </body>
      <body name="sleeper" pos="0 3 0" sleep="init">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".1" mass="1"/>
        <light name="sleep_tgt_base" pos="0 -1 1" mode="targetbodycom"
          target="base"/>
        <camera name="sleep_tgt_base" pos="0 -1 2" mode="targetbodycom"
          target="base"/>
      </body>
    </worldbody>
    <sensor>
      <framepos name="cam_world_pos" objtype="camera" objname="world_trackcom"
        reftype="site" refname="ref"/>
      <framepos name="cam_base_pos" objtype="camera" objname="base_trackcom"
        reftype="site" refname="ref"/>
      <framezaxis name="cam_sleep_z" objtype="camera" objname="sleep_tgt_base"
        reftype="site" refname="ref"/>
    </sensor>
  </mujoco>
  )";

  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  MjDataPtr d_ref = MakeData(m);

  auto id = [&](mjtObj type, const char* name) {
    return mj_name2id(m.get(), type, name);
  };
  auto state = [&](mjtObj type, const char* name) {
    return mj_sleepState(m.get(), d.get(), type, id(type, name));
  };
  auto check_matches_nosleep = [&]() {
    mju_copy(d_ref->qpos, d->qpos, m->nq);
    m->opt.enableflags &= ~mjENBL_SLEEP;
    mj_forward(m.get(), d_ref.get());
    m->opt.enableflags |= mjENBL_SLEEP;
    for (int i = 0; i < 3 * m->nlight; i++) {
      EXPECT_MJTNUM_EQ(d->light_xpos[i], d_ref->light_xpos[i]) << i;
      EXPECT_MJTNUM_EQ(d->light_xdir[i], d_ref->light_xdir[i]) << i;
    }
    for (int i = 0; i < 3 * m->ncam; i++) {
      EXPECT_MJTNUM_EQ(d->cam_xpos[i], d_ref->cam_xpos[i]) << i;
    }
    for (int i = 0; i < 9 * m->ncam; i++) {
      EXPECT_MJTNUM_EQ(d->cam_xmat[i], d_ref->cam_xmat[i]) << i;
    }
    for (int i = 0; i < m->nsensordata; i++) {
      EXPECT_MJTNUM_EQ(d->sensordata[i], d_ref->sensordata[i]) << i;
    }
  };

  int l_world = id(mjOBJ_LIGHT, "world_trackcom");
  int l_base = id(mjOBJ_LIGHT, "base_trackcom");
  mjtNum init_world_x = d->light_xpos[3 * l_world];
  mjtNum init_base_x = d->light_xpos[3 * l_base];

  // both trees start asleep
  ASSERT_EQ(d->ntree_awake, 0);
  EXPECT_EQ(d->body_awake[0], mjS_STATIC);
  EXPECT_EQ(d->body_awake[id(mjOBJ_BODY, "base")], mjS_STATIC);
  for (const char* name : {"world_trackcom", "base_trackcom", "world_tgt_base",
                           "world_tgt_mover", "sleep_tgt_base"}) {
    EXPECT_EQ(state(mjOBJ_LIGHT, name), mjS_ASLEEP) << name;
  }
  for (const char* name : {"world_trackcom", "base_trackcom", "world_tgt_world",
                           "sleep_tgt_base"}) {
    EXPECT_EQ(state(mjOBJ_CAMERA, name), mjS_ASLEEP) << name;
  }
  EXPECT_EQ(state(mjOBJ_LIGHT, "ped_trackcom"), mjS_STATIC);
  EXPECT_EQ(state(mjOBJ_CAMERA, "ped_tgt_ped"), mjS_STATIC);
  EXPECT_EQ(state(mjOBJ_CAMERA, "world_fixed"), mjS_STATIC);
  EXPECT_EQ(state(mjOBJ_CAMERA, "base_track"), mjS_STATIC);
  for (const char* name : {"cam_world_pos", "cam_base_pos", "cam_sleep_z"}) {
    EXPECT_EQ(state(mjOBJ_SENSOR, name), mjS_ASLEEP) << name;
  }

  // wake mover only (nbody_awake < nbody): exercises sensorSleepState filtering
  d->qpos[0] = 2.5;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->tree_awake[0], 1);
  ASSERT_EQ(d->tree_awake[1], 0);
  ASSERT_LT(d->nbody_awake, m->nbody);
  EXPECT_GT(d->light_xpos[3 * l_world], init_world_x);
  EXPECT_GT(d->light_xpos[3 * l_base], init_base_x);
  for (const char* name : {"world_trackcom", "base_trackcom", "world_tgt_base",
                           "world_tgt_mover", "sleep_tgt_base"}) {
    EXPECT_EQ(state(mjOBJ_LIGHT, name), mjS_AWAKE) << name;
  }
  for (const char* name : {"world_trackcom", "base_trackcom", "world_tgt_world",
                           "sleep_tgt_base"}) {
    EXPECT_EQ(state(mjOBJ_CAMERA, name), mjS_AWAKE) << name;
  }
  EXPECT_EQ(state(mjOBJ_LIGHT, "ped_trackcom"), mjS_STATIC);
  EXPECT_EQ(state(mjOBJ_CAMERA, "ped_tgt_ped"), mjS_STATIC);
  EXPECT_EQ(state(mjOBJ_CAMERA, "world_fixed"), mjS_STATIC);
  EXPECT_EQ(state(mjOBJ_CAMERA, "base_track"), mjS_STATIC);
  for (const char* name : {"cam_world_pos", "cam_base_pos", "cam_sleep_z"}) {
    EXPECT_EQ(state(mjOBJ_SENSOR, name), mjS_AWAKE) << name;
  }
  check_matches_nosleep();

  // wake sleeper too (nbody_awake == nbody): mj_camlight still sleep-filters
  d->qpos[1] = -1.5;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nbody_awake, m->nbody);
  check_matches_nosleep();

  // wake sleeper only: base's subtree stays asleep while world's is awake
  mj_resetData(m.get(), d.get());
  d->qpos[1] = -1.5;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(state(mjOBJ_LIGHT, "world_trackcom"), mjS_AWAKE);
  EXPECT_EQ(state(mjOBJ_CAMERA, "world_trackcom"), mjS_AWAKE);
  EXPECT_EQ(state(mjOBJ_CAMERA, "world_tgt_world"), mjS_AWAKE);
  EXPECT_EQ(state(mjOBJ_LIGHT, "sleep_tgt_base"), mjS_AWAKE);
  EXPECT_EQ(state(mjOBJ_CAMERA, "sleep_tgt_base"), mjS_AWAKE);
  EXPECT_EQ(state(mjOBJ_LIGHT, "base_trackcom"), mjS_ASLEEP);
  EXPECT_EQ(state(mjOBJ_CAMERA, "base_trackcom"), mjS_ASLEEP);
  EXPECT_EQ(state(mjOBJ_LIGHT, "world_tgt_base"), mjS_ASLEEP);
  EXPECT_EQ(state(mjOBJ_LIGHT, "world_tgt_mover"), mjS_ASLEEP);
  EXPECT_EQ(state(mjOBJ_SENSOR, "cam_world_pos"), mjS_AWAKE);
  EXPECT_EQ(state(mjOBJ_SENSOR, "cam_base_pos"), mjS_ASLEEP);
  EXPECT_EQ(state(mjOBJ_SENSOR, "cam_sleep_z"), mjS_AWAKE);
  check_matches_nosleep();

  // moving mocap body with all dynamic trees asleep updates world trackcom
  static constexpr char kMocapXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <light name="top" pos="0 0 3" mode="trackcom"/>
      <body mocap="true">
        <geom size=".1" mass="1"/>
      </body>
      <body pos="2 0 0" sleep="init">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mm = LoadModelFromString(kMocapXml, error, sizeof(error));
  ASSERT_THAT(mm.get(), NotNull()) << error;
  MjDataPtr dm = MakeData(mm);
  MjDataPtr dm_ref = MakeData(mm);
  ASSERT_EQ(dm->ntree_awake, 0);
  EXPECT_EQ(mj_sleepState(mm.get(), dm.get(), mjOBJ_LIGHT, 0), mjS_AWAKE);
  dm->mocap_pos[0] = 3;
  mj_forward(mm.get(), dm.get());
  dm_ref->mocap_pos[0] = 3;
  mm->opt.enableflags &= ~mjENBL_SLEEP;
  mj_forward(mm.get(), dm_ref.get());
  EXPECT_GT(dm->light_xpos[0], 0);
  for (int i = 0; i < 3; i++) {
    EXPECT_MJTNUM_EQ(dm->light_xpos[i], dm_ref->light_xpos[i]) << i;
  }
}

TEST_F(SleepTest, FlexSkipPreservesSleepingState) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="awake_b" sleep="allowed">
        <joint name="awake_j" type="slide" axis="1 0 0"/>
        <geom size=".05" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="sleep_b" pos="0 2 0" sleep="allowed">
        <joint name="sleep_j" type="slide" axis="1 0 0"/>
        <geom size=".05" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="static_b" pos="0 4 0"/>
      <flexcomp name="awake_f" type="grid" count="2 2 1" spacing=".1 .1 .1"
                radius=".01" dim="2" mass=".2" pos="1 0 0" dof="full">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <edge equality="true"/>
      </flexcomp>
      <flexcomp name="sleep_f" type="grid" count="2 2 1" spacing=".1 .1 .1"
                radius=".01" dim="2" mass=".2" pos="1 2 0" dof="full">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <edge equality="true"/>
      </flexcomp>
      <flexcomp name="static_f" type="grid" count="2 2 1" spacing=".1 .1 .1"
                radius=".01" dim="2" mass=".2" pos="1 4 0" dof="full">
        <pin id="0 1 2 3"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
      </flexcomp>
    </worldbody>
    <tendon>
      <fixed name="awake_t">
        <joint joint="awake_j" coef="1"/>
      </fixed>
      <fixed name="sleep_t">
        <joint joint="sleep_j" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int fa = mj_name2id(m.get(), mjOBJ_FLEX, "awake_f");
  int fs = mj_name2id(m.get(), mjOBJ_FLEX, "sleep_f");
  int f0 = mj_name2id(m.get(), mjOBJ_FLEX, "static_f");
  int ta = mj_name2id(m.get(), mjOBJ_TENDON, "awake_t");
  int ts = mj_name2id(m.get(), mjOBJ_TENDON, "sleep_t");
  int ba = mj_name2id(m.get(), mjOBJ_BODY, "awake_b");
  int bs = mj_name2id(m.get(), mjOBJ_BODY, "sleep_b");
  ASSERT_GE(fa, 0);
  ASSERT_GE(fs, 0);
  ASSERT_GE(f0, 0);

  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // put sleep_f and sleep_b to sleep
  d->tree_asleep[m->body_treeid[bs]] = m->body_treeid[bs];
  for (int i = 0; i < m->flex_vertnum[fs]; i++) {
    int t = m->body_treeid[m->flex_vertbodyid[m->flex_vertadr[fs] + i]];
    if (t >= 0) d->tree_asleep[t] = t;
  }
  mj_updateSleep(m.get(), d.get());
  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, fa), mjS_AWAKE);
  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, fs), mjS_ASLEEP);
  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f0), mjS_STATIC);

  // perturb awake_b and one unpinned vertex of awake_f
  int va_dyn = m->flex_vertadr[fa] + 1;
  int ba_dyn = m->flex_vertbodyid[va_dyn];
  d->qpos[m->jnt_qposadr[m->body_jntadr[ba]]] = 0.3;
  d->qvel[m->body_dofadr[ba]] = 1.7;
  d->qpos[m->jnt_qposadr[m->body_jntadr[ba_dyn]]] = 0.04;
  d->qvel[m->body_dofadr[ba_dyn]] = -0.5;

  // reference without sleep
  MjDataPtr d_ref = MakeData(m);
  mju_copy(d_ref->qpos, d->qpos, m->nq);
  mju_copy(d_ref->qvel, d->qvel, m->nv);
  m->opt.enableflags &= ~mjENBL_SLEEP;
  mj_forward(m.get(), d_ref.get());
  m->opt.enableflags |= mjENBL_SLEEP;

  // sentinel sleeping flex outputs and NaN-poison sleeping flexedge_J
  const mjtNum kSentinel = 123.5;
  const mjtNum kNan = std::numeric_limits<mjtNum>::quiet_NaN();
  d->flex_hessian_valid[fa] = 1;
  d->flex_hessian_valid[fs] = 1;
  d->flexvert_xpos[3 * (m->flex_vertadr[fs] + 1)] = kSentinel;
  d->flexelem_aabb[6 * m->flex_elemadr[fs]] = kSentinel;
  d->flexedge_length[m->flex_edgeadr[fs]] = kSentinel;
  d->flexvert_xpos[3 * m->flex_vertadr[f0]] = kSentinel;
  int es = m->flex_edgeadr[fs];
  for (int e = 0; e < m->flex_edgenum[fs]; e++) {
    int nnz = m->flexedge_J_rownnz[es + e];
    int adr = m->flexedge_J_rowadr[es + e];
    for (int k = 0; k < nnz; k++) d->flexedge_J[adr + k] = kNan;
  }

  mj_forward(m.get(), d.get());

  // sleeping flex state preserved; NaN Jacobian did not pollute velocity
  EXPECT_EQ(d->flex_hessian_valid[fa], 0);
  EXPECT_EQ(d->flex_hessian_valid[fs], 1);
  EXPECT_EQ(d->flexvert_xpos[3 * (m->flex_vertadr[fs] + 1)], kSentinel);
  EXPECT_EQ(d->flexelem_aabb[6 * m->flex_elemadr[fs]], kSentinel);
  EXPECT_EQ(d->flexedge_length[es], kSentinel);
  bool saw_nan = false;
  for (int e = 0; e < m->flex_edgenum[fs]; e++) {
    EXPECT_EQ(d->flexedge_velocity[es + e], 0);
    int adr = m->flexedge_J_rowadr[es + e];
    for (int k = 0; k < m->flexedge_J_rownnz[es + e]; k++) {
      EXPECT_TRUE(std::isnan(d->flexedge_J[adr + k]));
      saw_nan = true;
    }
  }
  EXPECT_TRUE(saw_nan);

  // static flex still updated
  EXPECT_EQ(d->flexvert_xpos[3 * m->flex_vertadr[f0]],
            d_ref->flexvert_xpos[3 * m->flex_vertadr[f0]]);

  // awake flex and tendons match no-sleep bit-exactly
  for (int i = 0; i < 3 * m->flex_vertnum[fa]; i++) {
    EXPECT_EQ(d->flexvert_xpos[3 * m->flex_vertadr[fa] + i],
              d_ref->flexvert_xpos[3 * m->flex_vertadr[fa] + i]);
  }
  int ea = m->flex_edgeadr[fa];
  for (int e = 0; e < m->flex_edgenum[fa]; e++) {
    EXPECT_EQ(d->flexedge_length[ea + e], d_ref->flexedge_length[ea + e]);
    EXPECT_EQ(d->flexedge_velocity[ea + e], d_ref->flexedge_velocity[ea + e]);
  }
  EXPECT_EQ(d->ten_velocity[ta], d_ref->ten_velocity[ta]);
  EXPECT_EQ(d->ten_velocity[ts], 0);

  // NaN-poison sleeping tendon Jacobian and call mj_fwdVelocity directly
  for (int k = 0; k < m->ten_J_rownnz[ts]; k++) {
    d->ten_J[m->ten_J_rowadr[ts] + k] = kNan;
  }
  mj_fwdVelocity(m.get(), d.get());
  EXPECT_EQ(d->ten_velocity[ts], 0);

  // waking sleep_f recomputes geometry and clears flex_hessian_valid
  for (int i = 0; i < m->flex_vertnum[fs]; i++) {
    int t = m->body_treeid[m->flex_vertbodyid[m->flex_vertadr[fs] + i]];
    if (t >= 0) d->tree_asleep[t] = -(1 + mjMINAWAKE);
  }
  mj_updateSleep(m.get(), d.get());
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->flex_hessian_valid[fs], 0);
  EXPECT_EQ(d->flexvert_xpos[3 * (m->flex_vertadr[fs] + 1)],
            d_ref->flexvert_xpos[3 * (m->flex_vertadr[fs] + 1)]);
}

TEST_F(SleepTest, FlexSkipMocapAndResetData) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option integrator="discrete" gravity="0 0 0">
      <flag sleep="enable" contact="disable"/>
    </option>
    <worldbody>
      <body name="b0" pos="0 0 1"/>
      <body name="b1" pos="0.3 0 1" sleep="allowed">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02"/>
      </body>
      <body name="m0" mocap="true" pos="0 1 0.5">
        <body name="mc" pos="0 0 0.1"/>
      </body>
      <body name="d0" pos="0.2 1 0.6" sleep="allowed">
        <joint type="slide" axis="0 1 0"/>
        <geom size="0.02"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="dyn_f" dim="1" body="b0 b1"
            vertex="0 0 0  0 0 0" element="0 1"/>
      <flex name="mocap_f" dim="1" body="mc d0"
            vertex="0 0 0  0 0 0" element="0 1"/>
    </deformable>
    <equality>
      <flex flex="dyn_f"/>
      <flex flex="mocap_f"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_GT(m->nJfe, 0);
  int fd = mj_name2id(m.get(), mjOBJ_FLEX, "dyn_f");
  int fm = mj_name2id(m.get(), mjOBJ_FLEX, "mocap_f");
  ASSERT_GE(fd, 0);
  ASSERT_GE(fm, 0);

  MjModelPtr m_ref = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m_ref.get(), NotNull()) << error;
  m_ref->opt.enableflags &= ~mjENBL_SLEEP;

  auto expect_flex_matches = [&](const mjData* d, const mjData* ref, int f) {
    int vadr = 3 * m->flex_vertadr[f];
    for (int i = 0; i < 3 * m->flex_vertnum[f]; i++) {
      EXPECT_EQ(d->flexvert_xpos[vadr + i], ref->flexvert_xpos[vadr + i]);
    }
    int aadr = 6 * m->flex_elemadr[f];
    for (int i = 0; i < 6 * m->flex_elemnum[f]; i++) {
      EXPECT_EQ(d->flexelem_aabb[aadr + i], ref->flexelem_aabb[aadr + i]);
    }
    int eadr = m->flex_edgeadr[f];
    for (int e = 0; e < m->flex_edgenum[f]; e++) {
      EXPECT_EQ(d->flexedge_length[eadr + e], ref->flexedge_length[eadr + e]);
      int jadr = m->flexedge_J_rowadr[eadr + e];
      for (int k = 0; k < m->flexedge_J_rownnz[eadr + e]; k++) {
        EXPECT_EQ(d->flexedge_J[jadr + k], ref->flexedge_J[jadr + k]);
      }
    }
  };

  // mj_resetData initializes non-mocap flex arrays before any mj_forward
  // (d->mocap_pos is populated after the mj_kinematics block in resetData)
  MjDataPtr d = MakeData(m);
  MjDataPtr d_ref = MakeData(m_ref);
  mj_forward(m_ref.get(), d_ref.get());
  expect_flex_matches(d.get(), d_ref.get(), fd);

  // manually sleep all trees before the first mj_forward and move mocap_pos
  for (int t = 0; t < m->ntree; t++) d->tree_asleep[t] = t;
  mj_updateSleep(m.get(), d.get());
  ASSERT_EQ(d->ntree_awake, 0);
  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, fd), mjS_ASLEEP);
  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, fm), mjS_ASLEEP);

  d->mocap_pos[0] = 0.4;
  d->mocap_pos[1] = 1.25;
  d->mocap_pos[2] = 0.7;
  mju_copy(d_ref->mocap_pos, d->mocap_pos, 3 * m->nmocap);
  mj_forward(m.get(), d.get());
  mj_forward(m_ref.get(), d_ref.get());

  expect_flex_matches(d.get(), d_ref.get(), fd);
  expect_flex_matches(d.get(), d_ref.get(), fm);
  for (int i = 0; i < 6 * m->nbvhdynamic; i++) {
    EXPECT_EQ(d->bvh_aabb_dyn[i], d_ref->bvh_aabb_dyn[i]);
  }
}

TEST_F(SleepTest, DiscreteMetricAllAsleepAndPartialWake) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" integrator="discrete" viscosity="1.5">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="hinge_b" pos="-2 0 0" sleep="allowed">
        <joint name="hinge_j" stiffness="10" damping="2"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="slider_b" pos="-2 2 0" sleep="allowed">
        <joint name="slider_j" type="slide" axis="1 0 0"
               stiffness="8" damping="1.5"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <flexcomp name="cloth" type="grid" count="2 2 1" spacing=".1 .1 .1"
                radius=".01" dim="2" mass=".2" dof="full">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e3" poisson="0.2" damping="0.1"
                    elastic2d="both" thickness="0.01"/>
      </flexcomp>
      <flexcomp name="solid" type="grid" count="2 2 2" spacing=".1 .1 .1"
                radius=".01" dim="3" mass=".3" pos="1 0 0" dof="trilinear">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e3" poisson="0.2" damping="0.1"/>
      </flexcomp>
      <flexcomp name="rod" type="grid" count="3 1 1" spacing=".1 .1 .1"
                radius=".005" dim="1" mass=".05" pos="2 0 0">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e4" damping="0.01" section="circle"/>
      </flexcomp>
    </worldbody>
    <tendon>
      <fixed name="t_slider" stiffness="5" damping="1">
        <joint joint="slider_j" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int f_cloth = mj_name2id(m.get(), mjOBJ_FLEX, "cloth");
  int f_solid = mj_name2id(m.get(), mjOBJ_FLEX, "solid");
  int b_hinge = mj_name2id(m.get(), mjOBJ_BODY, "hinge_b");
  int b_slider = mj_name2id(m.get(), mjOBJ_BODY, "slider_b");
  int t_hinge = m->body_treeid[b_hinge];
  int d_hinge = m->body_dofadr[b_hinge];
  int d_slider = m->body_dofadr[b_slider];

  auto flex_trees = [&](int f) {
    vector<bool> mask(m->ntree, false);
    const int* bid = m->flex_interp[f]
                         ? (m->flex_nodebodyid + m->flex_nodeadr[f])
                         : (m->flex_vertbodyid + m->flex_vertadr[f]);
    int n = m->flex_interp[f] ? m->flex_nodenum[f] : m->flex_vertnum[f];
    for (int i = 0; i < n; i++) {
      int t = m->body_treeid[bid[i]];
      if (t >= 0) mask[t] = true;
    }
    return mask;
  };
  vector<bool> cloth_trees = flex_trees(f_cloth);
  vector<bool> solid_trees = flex_trees(f_solid);
  const mjtNum kSentinel = 42.25;
  int krot_adr = m->flex_stiffnessadr[f_solid];
  ASSERT_GE(krot_adr, 0);

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    m->opt.solver = solver;

    // 1. all asleep: mj_effBuild returns early with efm_active == 0
    {
      MjDataPtr d = MakeData(m);
      mj_forward(m.get(), d.get());
      for (int t = 0; t < m->ntree; t++) d->tree_asleep[t] = t;
      mj_updateSleep(m.get(), d.get());
      d->qH[m->M_rowadr[d_slider]] = kSentinel;
      d->qacc_smooth[d_slider] = kSentinel;
      d->flexelem_krot[krot_adr] = kSentinel;
      mj_forward(m.get(), d.get());
      EXPECT_EQ(d->ntree_awake, 0);
      EXPECT_EQ(d->efm_active, 0);
      EXPECT_EQ(d->nefmK, 0);
      EXPECT_EQ(d->nisland, 0);
      EXPECT_EQ(d->qH[m->M_rowadr[d_slider]], kSentinel);
      EXPECT_EQ(d->qacc_smooth[d_slider], kSentinel);
      EXPECT_EQ(d->flexelem_krot[krot_adr], kSentinel);
    }

    // 2. only hinge awake: all flexes skipped, nefmK == 0, within 1-2 ULPs
    {
      MjDataPtr d = MakeData(m);
      mj_forward(m.get(), d.get());
      for (int t = 0; t < m->ntree; t++) {
        if (t != t_hinge) d->tree_asleep[t] = t;
      }
      mj_updateSleep(m.get(), d.get());
      d->qpos[m->jnt_qposadr[m->body_jntadr[b_hinge]]] = 0.25;
      d->qvel[d_hinge] = -0.8;
      d->qH[m->M_rowadr[d_slider]] = kSentinel;
      d->flexelem_krot[krot_adr] = kSentinel;
      mj_forward(m.get(), d.get());

      MjDataPtr d_ref = MakeData(m);
      mju_copy(d_ref->qpos, d->qpos, m->nq);
      mju_copy(d_ref->qvel, d->qvel, m->nv);
      m->opt.enableflags &= ~mjENBL_SLEEP;
      mj_forward(m.get(), d_ref.get());
      m->opt.enableflags |= mjENBL_SLEEP;

      EXPECT_GT(d->efm_active, 0);
      EXPECT_EQ(d->nefmK, 0);
      EXPECT_EQ(d->nisland, 0);
      EXPECT_EQ(d->qH[m->M_rowadr[d_slider]], kSentinel);
      EXPECT_EQ(d->flexelem_krot[krot_adr], kSentinel);
      EXPECT_EQ(d->efm_ck[d_slider], 0);
      // backbone shortcut uses mj_solveLD while d_ref runs PCG / Cholesky
      EXPECT_NEAR(d->qacc_smooth[d_hinge], d_ref->qacc_smooth[d_hinge],
                  MjTol(1e-12, 1e-4));
      EXPECT_NEAR(d->qacc[d_hinge], d_ref->qacc[d_hinge], MjTol(1e-12, 1e-4));
    }

    // 3. cloth + hinge awake; solid + rod + slider asleep (exercises
    // effShiftFlexCSR with a sleeping 1D rod and sleeping interp flex)
    {
      MjDataPtr d = MakeData(m);
      mj_forward(m.get(), d.get());
      for (int t = 0; t < m->ntree; t++) {
        if (t != t_hinge && !cloth_trees[t]) d->tree_asleep[t] = t;
      }
      mj_updateSleep(m.get(), d.get());
      int bc_dyn = m->flex_vertbodyid[m->flex_vertadr[f_cloth] + 1];
      d->qpos[m->jnt_qposadr[m->body_jntadr[bc_dyn]]] = 0.03;
      d->qvel[m->body_dofadr[bc_dyn]] = 0.4;
      d->qpos[m->jnt_qposadr[m->body_jntadr[b_hinge]]] = -0.2;
      d->qvel[d_hinge] = 0.6;
      d->qH[m->M_rowadr[d_slider]] = kSentinel;
      d->flexelem_krot[krot_adr] = kSentinel;
      mj_forward(m.get(), d.get());

      MjDataPtr d_ref = MakeData(m);
      mju_copy(d_ref->qpos, d->qpos, m->nq);
      mju_copy(d_ref->qvel, d->qvel, m->nv);
      m->opt.enableflags &= ~mjENBL_SLEEP;
      mj_forward(m.get(), d_ref.get());
      m->opt.enableflags |= mjENBL_SLEEP;

      EXPECT_GT(d->nefmK, 0);
      EXPECT_EQ(d->qH[m->M_rowadr[d_slider]], kSentinel);
      EXPECT_EQ(d->flexelem_krot[krot_adr], kSentinel);
      EXPECT_EQ(d->efm_ck[d_slider], 0);
      // sleeping rod lets effShiftFlexCSR stay on the CSR path (1-2 ULP vs
      // d_ref's matrix-free fallback)
      for (int i = 0; i < d->nv_awake; i++) {
        int dof = d->dof_awake_ind[i];
        EXPECT_NEAR(d->qacc_smooth[dof], d_ref->qacc_smooth[dof],
                    MjTol(1e-13, 1e-5));
        EXPECT_NEAR(d->qacc[dof], d_ref->qacc[dof], MjTol(1e-13, 1e-5));
      }
    }

    // 4. solid awake; cloth + rod + hinge + slider asleep
    {
      MjDataPtr d = MakeData(m);
      mj_forward(m.get(), d.get());
      for (int t = 0; t < m->ntree; t++) {
        if (!solid_trees[t]) d->tree_asleep[t] = t;
      }
      mj_updateSleep(m.get(), d.get());
      int bs_dyn = m->flex_nodebodyid[m->flex_nodeadr[f_solid] + 1];
      d->qpos[m->jnt_qposadr[m->body_jntadr[bs_dyn]]] = 0.02;
      d->qvel[m->body_dofadr[bs_dyn]] = -0.3;
      mj_forward(m.get(), d.get());

      MjDataPtr d_ref = MakeData(m);
      mju_copy(d_ref->qpos, d->qpos, m->nq);
      mju_copy(d_ref->qvel, d->qvel, m->nv);
      m->opt.enableflags &= ~mjENBL_SLEEP;
      mj_forward(m.get(), d_ref.get());
      m->opt.enableflags |= mjENBL_SLEEP;

      EXPECT_GT(d->nefmK, 0);
      // sleeping rod lets effShiftFlexCSR stay on the CSR path (1-2 ULP vs
      // d_ref's matrix-free fallback)
      for (int i = 0; i < d->nv_awake; i++) {
        int dof = d->dof_awake_ind[i];
        EXPECT_NEAR(d->qacc_smooth[dof], d_ref->qacc_smooth[dof],
                    MjTol(1e-13, 1e-5));
        EXPECT_NEAR(d->qacc[dof], d_ref->qacc[dof], MjTol(1e-13, 1e-5));
      }
    }
  }
}

TEST_F(SleepTest, DiscreteMetricConstrainedAndSleepTransition) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" integrator="discrete" viscosity="1.5"
      sleep_tolerance="1e-2">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body name="hinge_b" pos="-2 0 .5" sleep="allowed">
        <joint name="hinge_j" stiffness="10" damping="2"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="slider_b" pos="-2 2 .5" sleep="never">
        <joint name="slider_j" type="slide" axis="1 0 0" stiffness="8"
          damping="1.5" limited="true" range="-.02 .02"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <flexcomp name="cloth" type="grid" count="2 2 1" spacing=".1 .1 .1"
        radius=".01" dim="2" mass=".2" pos="0 0 .02" dof="full">
        <pin id="0"/>
        <contact selfcollide="none"/>
        <elasticity young="1e3" poisson="0.2" damping="0.1"
          elastic2d="both" thickness="0.01"/>
      </flexcomp>
      <flexcomp name="rod" type="grid" count="3 1 1" spacing=".1 .1 .1"
        radius=".005" dim="1" mass=".05" pos="2 0 .1">
        <pin id="0"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
        <elasticity young="1e4" damping="0.01" section="circle"/>
      </flexcomp>
    </worldbody>
    <tendon>
      <fixed name="t_slider" stiffness="5" damping="1">
        <joint joint="slider_j" coef="1"/>
      </fixed>
    </tendon>
    <actuator>
      <general name="a_slider" tendon="t_slider" biastype="affine"
        gainprm="4" biasprm="0 -4 -1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int f_cloth = mj_name2id(m.get(), mjOBJ_FLEX, "cloth");
  int f_rod = mj_name2id(m.get(), mjOBJ_FLEX, "rod");
  int b_hinge = mj_name2id(m.get(), mjOBJ_BODY, "hinge_b");
  int b_slider = mj_name2id(m.get(), mjOBJ_BODY, "slider_b");
  int q_slider = m->jnt_qposadr[m->body_jntadr[b_slider]];
  int d_slider = m->body_dofadr[b_slider];
  int d_hinge = m->body_dofadr[b_hinge];
  int bc_dyn = m->flex_vertbodyid[m->flex_vertadr[f_cloth] + 1];
  int qc_z = m->jnt_qposadr[m->body_jntadr[bc_dyn] + 2];
  int dc_z = m->body_dofadr[bc_dyn] + 2;

  auto step_and_compare = [&](mjData* d, mjtNum tol, bool check_smooth) {
    MjDataPtr d_ref = MakeData(m);
    mju_copy(d_ref->qpos, d->qpos, m->nq);
    mju_copy(d_ref->qvel, d->qvel, m->nv);
    mju_copy(d_ref->qacc_warmstart, d->qacc_warmstart, m->nv);
    mju_copy(d_ref->ctrl, d->ctrl, m->nu);
    d_ref->time = d->time;
    m->opt.enableflags &= ~mjENBL_SLEEP;
    mj_forward(m.get(), d_ref.get());
    m->opt.enableflags |= mjENBL_SLEEP;

    mj_step(m.get(), d);
    for (int i = 0; i < d->nv_awake; i++) {
      int dof = d->dof_awake_ind[i];
      if (check_smooth) {
        EXPECT_NEAR(d->qacc_smooth[dof], d_ref->qacc_smooth[dof], tol) << dof;
      }
      EXPECT_NEAR(d->qacc[dof], d_ref->qacc[dof], tol) << dof;
    }
  };

  for (mjtSolver solver : {mjSOL_CG, mjSOL_NEWTON}) {
    SCOPED_TRACE(solver == mjSOL_CG ? "CG" : "NEWTON");
    m->opt.solver = solver;
    MjDataPtr d = MakeData(m);

    // let hinge, cloth, and rod sleep naturally while slider stays awake
    for (int i = 0; i < mjMINAWAKE + 3; i++) {
      mj_step(m.get(), d.get());
    }
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_hinge), mjS_ASLEEP);
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f_cloth), mjS_ASLEEP);
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f_rod), mjS_ASLEEP);
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_slider), mjS_AWAKE);
    EXPECT_GT(d->efm_active, 0);
    EXPECT_EQ(d->nefmK, 0);
    EXPECT_GT(d->nefmT, 0);
    EXPECT_GT(d->nefmA, 0);
    EXPECT_EQ(d->nefc, 0);
    ASSERT_THAT(d->efm_ck, NotNull());
    EXPECT_EQ(d->efm_ck[d_hinge], 0);
    if (solver == mjSOL_CG) {
      ASSERT_EQ(d->nefmL, 1);
      EXPECT_EQ(d->efm_L[0], -3);  // EFF_NOMF_TAG
    }

    // constrained slider with islands while all flexes remain asleep
    // (mj_effSkipQaccSmooth skips qacc_smooth when all awake DOFs are
    // constrained)
    d->qpos[q_slider] = 0.03;
    d->qvel[d_slider] = 0.5;
    d->ctrl[0] = 0.5;
    for (int step = 0; step < 3; step++) {
      if (step > 0) {
        EXPECT_NE(d->qacc_warmstart[d_slider], 0);
      }
      step_and_compare(d.get(), MjTol(2e-13, 1e-4), /*check_smooth=*/false);
      EXPECT_GT(d->nefc, 0);
      EXPECT_GT(d->nisland, 0);
      EXPECT_EQ(d->nefmK, 0);
      EXPECT_EQ(d->efm_ck[d_hinge], 0);
    }

    // wake cloth without contact while slider is constrained: an unconstrained
    // flex island disables mj_effSkipQaccSmooth so warmstart() -> mj_effMulAdd
    // and qacc_smooth both run with rod and hinge still asleep
    d->qpos[qc_z] = 0.005;
    d->qvel[dc_z] = 0.2;
    d->qpos[q_slider] = 0.03;
    d->ctrl[0] = 0.5;
    EXPECT_NE(d->qacc_warmstart[d_slider], 0);
    mjtNum cg_wake_tol = MjTol(6e-5, 6e-5);
    mjtNum newt_tol = MjTol(1e-13, 1e-4);
    step_and_compare(d.get(), solver == mjSOL_CG ? cg_wake_tol : newt_tol,
                     /*check_smooth=*/true);
    EXPECT_NE(d->qacc_smooth[dc_z], 0);
    ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f_cloth), mjS_AWAKE);
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f_rod), mjS_ASLEEP);
    EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_hinge), mjS_ASLEEP);
    EXPECT_GT(d->nefc, 0);
    EXPECT_GT(d->nefmK, 0);
    EXPECT_EQ(d->efm_ck[d_hinge], 0);

    // push cloth into plane contact while rod and hinge stay asleep (two
    // constrained islands; per-island CG with skip_smooth differs from
    // monolithic d_ref at solver tolerance)
    d->qpos[qc_z] = -0.015;
    d->qvel[dc_z] = -0.2;
    d->qpos[q_slider] = 0.03;
    d->ctrl[0] = 0.5;
    for (int step = 0; step < 3; step++) {
      step_and_compare(d.get(), solver == mjSOL_CG ? cg_wake_tol : newt_tol,
                       /*check_smooth=*/false);
      EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f_cloth),
                mjS_AWAKE);
      EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_FLEX, f_rod), mjS_ASLEEP);
      EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_hinge),
                mjS_ASLEEP);
      EXPECT_GT(d->nefmK, 0);
      EXPECT_GT(d->nefc, 0);
      if (step == 0) {
        EXPECT_GE(d->nisland, 2);
      }
      EXPECT_EQ(d->efm_ck[d_hinge], 0);
    }
  }
}

TEST_F(SleepTest, DiscreteMetricMultiTreeActuatorSleep) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0" integrator="discrete">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="awake_b" sleep="never">
        <joint name="j_awake" type="slide" axis="1 0 0"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
      <body name="sleep_b" pos="1 0 0" sleep="allowed">
        <joint name="j_sleep" type="slide" axis="1 0 0"/>
        <geom size=".1" mass="1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t_pair">
        <joint joint="j_awake" coef="1"/>
        <joint joint="j_sleep" coef="1"/>
      </fixed>
    </tendon>
    <actuator>
      <general name="a_pair" tendon="t_pair" biastype="affine"
        gainprm="4" biasprm="0 -4 -1"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  int b_awake = mj_name2id(m.get(), mjOBJ_BODY, "awake_b");
  int b_sleep = mj_name2id(m.get(), mjOBJ_BODY, "sleep_b");
  int t_sleep = m->body_treeid[b_sleep];
  int d_awake = m->body_dofadr[b_awake];
  int d_sleep = m->body_dofadr[b_sleep];
  int qh_sleep = m->M_rowadr[d_sleep] + m->M_rownnz[d_sleep] - 1;
  const mjtNum kSentinel = 42.25;

  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  d->tree_asleep[t_sleep] = t_sleep;
  mj_updateSleep(m.get(), d.get());
  d->qvel[d_awake] = 0.5;
  d->qH[qh_sleep] = kSentinel;
  mj_forward(m.get(), d.get());

  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_awake), mjS_AWAKE);
  ASSERT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_sleep), mjS_ASLEEP);
  ASSERT_GT(d->efm_active, 0);
  ASSERT_THAT(d->efm_ca, NotNull());
  ASSERT_EQ(d->nefmA, 1);
  mjtNum ca_awake = d->efm_ca[d_awake];
  mjtNum ca_sleep = d->efm_ca[d_sleep];
  ASSERT_NE(ca_sleep, 0);
  EXPECT_EQ(d->qH[qh_sleep], kSentinel);

  // skip calls re-run mj_effActuation without mj_effBuild
  mj_forwardSkip(m.get(), d.get(), mjSTAGE_VEL, 0);
  EXPECT_EQ(d->efm_ca[d_awake], ca_awake);
  EXPECT_EQ(d->efm_ca[d_sleep], ca_sleep);
  EXPECT_EQ(d->qH[qh_sleep], kSentinel);

  mj_inverseSkip(m.get(), d.get(), mjSTAGE_VEL, 0);
  EXPECT_EQ(d->efm_ca[d_sleep], ca_sleep);
  EXPECT_EQ(d->qH[qh_sleep], kSentinel);

  // repeated steps must not drift sleeping qH diagonals
  mj_step(m.get(), d.get());
  mj_step(m.get(), d.get());
  EXPECT_EQ(mj_sleepState(m.get(), d.get(), mjOBJ_BODY, b_sleep), mjS_ASLEEP);
  EXPECT_EQ(d->qH[qh_sleep], kSentinel);
}

TEST_F(SleepTest, WakeObjectsAndTransmissions) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option timestep="0.005" gravity="0 0 0" sleep_tolerance="0.01">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="b_static" pos="-2 0 0">
        <geom type="sphere" size="0.05"/>
        <site name="s_static"/>
      </body>
      <body name="b0" pos="0 0 0" sleep="init">
        <joint name="j0" type="hinge"/>
        <geom name="g0" type="sphere" size="0.05" mass="1"/>
        <site name="s0"/>
      </body>
      <body name="b1" pos="1 0 0" sleep="init">
        <joint name="j1" type="hinge"/>
        <geom type="sphere" size="0.05" mass="1"/>
        <site name="s1" pos="0.2 0 0"/>
      </body>
      <body name="b2" pos="3 0 0" sleep="init">
        <joint name="j2" type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.05" mass="1"/>
        <site name="s2"/>
      </body>
      <body name="b3" pos="5 0 0" sleep="init">
        <joint name="j3" type="ball"/>
        <geom type="sphere" size="0.05" mass="1"/>
      </body>
      <body name="b4" pos="6 0 0" sleep="init">
        <joint name="j4" type="hinge"/>
        <geom type="sphere" size="0.05" mass="1"/>
      </body>
      <body name="b5" pos="7 0 0" sleep="init">
        <joint name="j5" type="hinge"/>
        <geom type="sphere" size="0.05" mass="1"/>
      </body>
      <body name="bf0" pos="0 2 0" sleep="init">
        <joint type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.02" mass="1"/>
      </body>
      <body name="bf1" pos="0.2 2 0" sleep="init">
        <joint type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.02" mass="1"/>
      </body>
      <body name="b_idle" pos="0 -2 0" sleep="init">
        <joint type="hinge"/>
        <geom type="sphere" size="0.05" mass="1"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f0" dim="1" body="bf0 bf1" vertex="0 0 0 0 0 0"
        element="0 1"/>
    </deformable>
    <tendon>
      <fixed name="t1">
        <joint joint="j0" coef="1"/>
      </fixed>
      <fixed name="t2">
        <joint joint="j1" coef="1"/>
        <joint joint="j2" coef="1"/>
      </fixed>
    </tendon>
    <equality>
      <flex flex="f0"/>
      <joint name="eq_jnt" joint1="j4" joint2="j5" active="false"/>
      <connect name="eq_site" site1="s0" site2="s1" active="false"/>
    </equality>
    <actuator>
      <motor name="a_jnt" joint="j0"/>
      <motor name="a_ten1" tendon="t1"/>
      <motor name="a_ten2" tendon="t2"/>
      <motor name="a_site" site="s1" refsite="s2" gear="1 0 0 0 0 0"/>
      <motor name="a_crank" cranksite="s1" slidersite="s2" cranklength="2.0"/>
      <adhesion name="a_body" body="b0" ctrlrange="0 1"/>
      <orientation name="a_so3_jnt" joint="j3" kp="1" input="expmap"/>
      <orientation name="a_so3_site" site="s1" refsite="s2" kp="1"
        input="expmap"/>
    </actuator>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  int t_idle = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "b_idle")];

  auto expect_wakes = [&](int type, const char* name, int expected) {
    mj_resetData(m.get(), d.get());
    ASSERT_EQ(d->ntree_awake, 0);
    int id = name ? mj_name2id(m.get(), type, name) : 0;
    if (name) {
      ASSERT_GE(id, 0) << name;
    }
    EXPECT_EQ(mj_wake(m.get(), d.get(), type, id), expected)
        << "type=" << type << " name=" << (name ? name : "null");
    EXPECT_EQ(mj_wake(m.get(), d.get(), type, id), 0);
    EXPECT_EQ(d->ntree_awake, 0);  // deferred until position stage
    mj_forward(m.get(), d.get());
    EXPECT_EQ(d->ntree_awake, expected);
    if (type != mjOBJ_MODEL) {
      EXPECT_GE(d->tree_asleep[t_idle], 0);
    }
  };

  expect_wakes(mjOBJ_BODY, "b_static", 0);
  expect_wakes(mjOBJ_SITE, "s_static", 0);
  expect_wakes(mjOBJ_BODY, "b0", 1);
  expect_wakes(mjOBJ_XBODY, "b0", 1);
  expect_wakes(mjOBJ_JOINT, "j0", 1);
  expect_wakes(mjOBJ_DOF, nullptr, 1);
  expect_wakes(mjOBJ_GEOM, "g0", 1);
  expect_wakes(mjOBJ_SITE, "s0", 1);
  expect_wakes(mjOBJ_TENDON, "t1", 1);
  expect_wakes(mjOBJ_TENDON, "t2", 2);
  expect_wakes(mjOBJ_FLEX, "f0", 2);
  expect_wakes(mjOBJ_EQUALITY, "eq_jnt", 2);
  expect_wakes(mjOBJ_EQUALITY, "eq_site", 2);
  expect_wakes(mjOBJ_ACTUATOR, "a_jnt", 1);
  expect_wakes(mjOBJ_ACTUATOR, "a_ten1", 1);
  expect_wakes(mjOBJ_ACTUATOR, "a_ten2", 2);
  expect_wakes(mjOBJ_ACTUATOR, "a_site", 2);
  expect_wakes(mjOBJ_ACTUATOR, "a_crank", 2);
  expect_wakes(mjOBJ_ACTUATOR, "a_body", 1);
  expect_wakes(mjOBJ_ACTUATOR, "a_so3_jnt", 1);
  expect_wakes(mjOBJ_ACTUATOR, "a_so3_site", 2);

  // mjOBJ_MODEL wakes all trees and ignores id.
  mj_resetData(m.get(), d.get());
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_MODEL, -42), m->ntree);
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_MODEL, 99), 0);
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->ntree_awake, m->ntree);
}

TEST_F(SleepTest, WakeIslandCountdownStepSplitAndErrors) {
  static constexpr char kStackXml[] = R"(
  <mujoco>
    <option timestep="0.005" gravity="0 0 -9.81" sleep_tolerance="0.05">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <body name="b0" pos="0 0 0.1" sleep="allowed">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1"/>
      </body>
      <body name="b1" pos="0 0 0.3" sleep="allowed">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr ms = LoadModelFromString(kStackXml, error, sizeof(error));
  ASSERT_THAT(ms.get(), NotNull()) << error;
  MjDataPtr ds = MakeData(ms);
  for (int i = 0; i < 2000 && ds->ntree_awake > 0; ++i) {
    mj_step(ms.get(), ds.get());
  }
  ASSERT_EQ(ds->ntree_awake, 0);
  int b0 = mj_name2id(ms.get(), mjOBJ_BODY, "b0");
  int b1 = mj_name2id(ms.get(), mjOBJ_BODY, "b1");
  int t0 = ms->body_treeid[b0];
  int t1 = ms->body_treeid[b1];
  ASSERT_EQ(ds->tree_asleep[t0], t1);
  ASSERT_EQ(ds->tree_asleep[t1], t0);

  // Waking one tree in a 2-tree sleeping island schedules both once, and
  // mjOBJ_MODEL visits the cycle once and frees its stack marker on error.
  MjDataPtr ds2 = MakeData(ms);
  mj_copyData(ds2.get(), ms.get(), ds.get());
  EXPECT_EQ(mj_wake(ms.get(), ds.get(), mjOBJ_BODY, b0), 2);
  EXPECT_EQ(mj_wake(ms.get(), ds.get(), mjOBJ_BODY, b1), 0);
  mj_forward(ms.get(), ds.get());
  EXPECT_EQ(ds->ntree_awake, 2);

  EXPECT_EQ(mj_wake(ms.get(), ds2.get(), mjOBJ_MODEL, 0), 2);
  EXPECT_EQ(mj_wake(ms.get(), ds2.get(), mjOBJ_MODEL, 0), 0);
  ds2->qvel[ms->tree_dofadr[t0]] = 0;
  ds2->qvel[ms->tree_dofadr[t1]] = -(mjtNum)0.0;
  EXPECT_EQ(mj_wake(ms.get(), ds2.get(), mjOBJ_MODEL, 0), 0);
  size_t pstack0 = ds2->pstack;
  ds2->tree_asleep[t0] = t1;
  ds2->tree_asleep[t1] = t1;
  EXPECT_THAT(MjuErrorMessageFrom(mj_wake)(ms.get(), ds2.get(), mjOBJ_MODEL, 0),
              HasSubstr("invalid sleep state cycle"));
  EXPECT_EQ(ds2->pstack, pstack0);

  // Countdown reset, mj_step1/mj_step2 survival, nonzero qvel, sleep off, and
  // errors.
  static constexpr char kPairXml[] = R"(
  <mujoco>
    <option timestep="0.005" gravity="0 0 0" sleep_tolerance="0.01">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="p0" sleep="init">
        <joint name="jp0" type="hinge"/>
        <geom type="sphere" size="0.05" mass="1"/>
      </body>
      <body name="p1" pos="1 0 0" sleep="allowed">
        <joint name="jp1" type="hinge"/>
        <geom type="sphere" size="0.05" mass="1"/>
      </body>
      <body name="n0" pos="2 0 0">
        <joint name="jn0"/>
        <geom size="0.05" mass="1"/>
      </body>
      <body name="n1" pos="3 0 0">
        <joint name="jn1"/>
        <geom size="0.05" mass="1"/>
      </body>
      <body name="n2" pos="4 0 0">
        <joint name="jn2"/>
        <geom size="0.05" mass="1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t3">
        <joint joint="jn0" coef="1"/>
        <joint joint="jn1" coef="1"/>
        <joint joint="jn2" coef="1"/>
      </fixed>
    </tendon>
  </mujoco>
  )";
  MjModelPtr m = LoadModelFromString(kPairXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  int p0 = mj_name2id(m.get(), mjOBJ_BODY, "p0");
  int p1 = mj_name2id(m.get(), mjOBJ_BODY, "p1");
  int tp0 = m->body_treeid[p0];
  int tp1 = m->body_treeid[p1];
  ASSERT_GE(d->tree_asleep[tp0], 0);
  ASSERT_LT(d->tree_asleep[tp1], 0);

  // >2-tree tendon cannot sleep: no-op.
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_TENDON, 0), 0);

  // Already-awake countdown reset keeps p1 awake across a step.
  d->tree_asleep[tp1] = -2;
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_BODY, p1), 0);
  EXPECT_EQ(d->tree_asleep[tp1], -(1 + mjMINAWAKE));
  mj_step(m.get(), d.get());
  EXPECT_LT(d->tree_asleep[tp1], 0);

  // Calling mj_wake between mj_step1 and mj_step2 keeps tree_awake consistent
  // and survives mj_updateSleep when p1 falls asleep during mj_step2.
  d->tree_asleep[tp1] = -2;
  mj_step1(m.get(), d.get());
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_BODY, p0), 1);
  EXPECT_EQ(d->tree_awake[tp0], 0);
  mj_step2(m.get(), d.get());
  EXPECT_GE(d->tree_asleep[tp1], 0);
  EXPECT_EQ(d->tree_awake[tp0], 0);
  mj_step1(m.get(), d.get());
  EXPECT_LT(d->tree_asleep[tp0], 0);
  EXPECT_GE(d->tree_asleep[tp1], 0);

  // Nonzero qvel is not overwritten with -0.0.
  int dof1 = m->tree_dofadr[tp1];
  d->qvel[dof1] = 0.25;
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_BODY, p1), 0);
  EXPECT_EQ(d->qvel[dof1], 0.25);

  // Sleep disabled: no-op and leaves qvel positive zero; invalid args still
  // error.
  mj_resetData(m.get(), d.get());
  m->opt.enableflags &= ~mjENBL_SLEEP;
  int dof0 = m->tree_dofadr[tp0];
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_BODY, p0), 0);
  EXPECT_FALSE(std::signbit(d->qvel[dof0]));

  auto wake_err = MjuErrorMessageFrom(mj_wake);
  EXPECT_THAT(wake_err(m.get(), d.get(), mjOBJ_CAMERA, 0),
              HasSubstr("unsupported object type 'camera'"));
  EXPECT_THAT(wake_err(m.get(), d.get(), mjOBJ_UNKNOWN, 0),
              HasSubstr("unsupported object type 0"));
  EXPECT_THAT(wake_err(m.get(), d.get(), 999, 0),
              HasSubstr("unsupported object type 999"));
  EXPECT_THAT(wake_err(m.get(), d.get(), mjOBJ_BODY, -1),
              HasSubstr("invalid body id -1"));
  EXPECT_THAT(wake_err(m.get(), d.get(), mjOBJ_BODY, m->nbody),
              HasSubstr("invalid body id 6"));
  EXPECT_THAT(wake_err(m.get(), d.get(), mjOBJ_ACTUATOR, 0),
              HasSubstr("invalid actuator id 0"));
}

TEST_F(SleepTest, ActuatorEfficiencyJointAndTwoTreeTendon) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <body name="solo" sleep="init">
        <joint name="js" type="slide" axis="1 0 0"/>
        <geom size="0.05" mass="1"/>
      </body>
      <body name="t0" pos="0 1 0" sleep="init">
        <joint name="j0" type="slide" axis="1 0 0"/>
        <geom size="0.05" mass="1"/>
      </body>
      <body name="t1" pos="0 2 0" sleep="init">
        <joint name="j1" type="slide" axis="1 0 0"/>
        <geom size="0.05" mass="1"/>
      </body>
      <body name="a0" pos="0 3 0" sleep="allowed">
        <joint name="ja0" type="slide" axis="1 0 0"/>
        <geom size="0.05" mass="1"/>
      </body>
      <body name="a1" pos="0 4 0" sleep="allowed">
        <joint name="ja1" type="slide" axis="1 0 0"/>
        <geom size="0.05" mass="1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="ten_init" frictionloss="0">
        <joint joint="j0" coef="1"/>
        <joint joint="j1" coef="-1"/>
      </fixed>
      <fixed name="ten_mixed" frictionloss="0">
        <joint joint="ja0" coef="1"/>
        <joint joint="ja1" coef="-1"/>
      </fixed>
    </tendon>
    <actuator>
      <motor name="ms" joint="js" efficiency="0.7 0.5"/>
      <motor name="mt" tendon="ten_init" efficiency="0.7 0.5"/>
      <motor name="ma" tendon="ten_mixed" efficiency="0.7 0.5"/>
    </actuator>
  </mujoco>
  )";

  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  EXPECT_EQ(m->flg_efficiency, 1);
  MjDataPtr d = MakeData(m);

  int ts = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "solo")];
  int bt0 = mj_name2id(m.get(), mjOBJ_BODY, "t0");
  int tt0 = m->body_treeid[bt0];
  int tt1 = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "t1")];
  int ta0 = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "a0")];
  int ta1 = m->body_treeid[mj_name2id(m.get(), mjOBJ_BODY, "a1")];

  // solo, t0, and t1 start asleep; only awake ten_mixed gets a friction row.
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->tree_awake[ts], 0);
  EXPECT_EQ(d->tree_awake[tt0], 0);
  EXPECT_EQ(d->tree_awake[tt1], 0);
  EXPECT_EQ(d->tree_awake[ta0], 1);
  EXPECT_EQ(d->tree_awake[ta1], 1);
  EXPECT_EQ(d->nf, 1);

  // Put a1 asleep independently while a0 stays awake: mj_wakeTendon wakes a1
  // across the zero-base-frictionloss efficiency tendon.
  d->tree_asleep[ta1] = ta1;
  mj_updateSleep(m.get(), d.get());
  ASSERT_EQ(d->tree_awake[ta1], 0);
  mj_fwdKinematics(m.get(), d.get());
  EXPECT_EQ(d->tree_awake[ta1], 1);
  EXPECT_EQ(d->tree_awake[ts], 0);
  EXPECT_EQ(d->tree_awake[tt0], 0);
  EXPECT_EQ(d->tree_awake[tt1], 0);

  // t0 and t1 share a sleeping island via ten_init; waking t0 wakes both.
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_BODY, bt0), 2);
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->tree_awake[ts], 0);
  EXPECT_EQ(d->tree_awake[tt0], 1);
  EXPECT_EQ(d->tree_awake[tt1], 1);
  EXPECT_EQ(d->nf, 2);

  // Waking the sleeping joint actuator instantiates its row and applies loss.
  d->ctrl[0] = 10;
  EXPECT_EQ(mj_wake(m.get(), d.get(), mjOBJ_ACTUATOR, 0), 1);
  mj_step(m.get(), d.get());
  EXPECT_EQ(d->tree_awake[ts], 1);
  EXPECT_EQ(d->nf, 3);
  EXPECT_NEAR(d->qacc[m->tree_dofadr[ts]], 7.0, MjTol(1e-6, 1e-3));
}

}  // namespace
}  // namespace mujoco
