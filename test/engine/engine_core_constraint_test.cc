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

// Tests for engine/engine_core_constraint.c.

#include "src/engine/engine_core_constraint.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <set>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_core_util.h"
#include "src/engine/engine_support.h"
#include "src/engine/engine_util_misc.h"
#include "src/engine/engine_util_sparse.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::HasSubstr;
using ::testing::NotNull;
using ::testing::Pointwise;

using CoreConstraintTest = MujocoTest;

// test formulas for penetration at rest
TEST_F(CoreConstraintTest, RestPenetration) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="1 1 1"/>
      <body pos="0 0 .2">
        <joint type="slide" axis="0 0 1"/>
        <geom size=".1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  mjtNum gravity = -model->opt.gravity[2];
  mjtNum damping_ratio = 0.8;
  MjDataPtr data = MakeData(model);

  for (const mjtNum reference : {-100.0, -10.0, 0.1, 0.01}) {
    for (const mjtNum impedance : {0.3, 0.9, 0.99}) {
      // set solimp
      for (int i = 0; i < model->ngeom; i++) {
        model->geom_solimp[i * mjNIMP + 0] = impedance;
        model->geom_solimp[i * mjNIMP + 1] = impedance;
      }

      // set solref
      for (int i = 0; i < model->ngeom; i++) {
        model->geom_solref[i * mjNREF + 0] = reference;
        model->geom_solref[i * mjNREF + 1] =
            reference < 0 ? -10 : damping_ratio;
      }

      // simulate for 50 seconds
      mj_resetData(model.get(), data.get());
      while (data->time < 50) {
        mjtNum time = data->time;
        mj_step(model.get(), data.get());
        ASSERT_GT(data->time, time) << "Divergence detected";
      }

      mjtNum depth = -data->contact[0].dist;
      mjtNum expected_depth;
      if (reference < 0) {
        expected_depth = gravity * (1 - impedance) / -reference;
      } else {
        mjtNum tc_dr = reference * damping_ratio;
        expected_depth = gravity * (1 - impedance) * tc_dr * tc_dr;
      }

      EXPECT_THAT(depth, MjNear(expected_depth, 1e-10, 1e-3));
    }
  }
}

// surfacevel: conveyor belt drags a box to belt speed
TEST_F(CoreConstraintTest, SurfaceVelocityConveyor) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="belt" type="plane" size="5 5 .1" surfacevel=".5 0 0  0 0 0"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  for (const mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;
    mj_resetData(model.get(), data.get());
    while (data->time < 2) {
      mj_step(model.get(), data.get());
    }

    // box is transported at belt speed, no lateral or angular motion
    EXPECT_NEAR(data->qvel[0], 0.5, 1e-3);
    EXPECT_NEAR(data->qvel[1], 0.0, 1e-3);
    EXPECT_NEAR(data->qvel[5], 0.0, 1e-3);
  }
}

// surfacevel: turntable spins a centered box via the torsional friction row
TEST_F(CoreConstraintTest, SurfaceVelocityTurntable) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="table" type="plane" size="5 5 .1" condim="6"
            surfacevel="0 0 0  0 0 1"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1" condim="6"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  for (const mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model->opt.cone = cone;
    mj_resetData(model.get(), data.get());
    while (data->time < 4) {
      mj_step(model.get(), data.get());
    }

    // box spins up to the table's angular velocity, stays in place
    EXPECT_NEAR(data->qvel[5], 1.0, 1e-3);
    EXPECT_NEAR(data->qvel[0], 0.0, 1e-3);
    EXPECT_NEAR(data->qvel[1], 0.0, 1e-3);
  }
}

// surfacevel: the normal component is projected out, normal-only is inert
TEST_F(CoreConstraintTest, SurfaceVelocityNormalProjected) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="5 5 .1" surfacevel="0 0 1  0 0 0"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  while (data->time < 2) {
    mj_step(model.get(), data.get());
  }

  // box rests as if the floor were plain
  for (int i = 0; i < 6; i++) {
    EXPECT_NEAR(data->qvel[i], 0.0, 1e-6);
  }
}

// surfacevel: two facing belts launch a squeezed plank at belt speed
TEST_F(CoreConstraintTest, SurfaceVelocityFacingBelts) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="box" size=".05 .3 .5" pos="-.152 0 .5" surfacevel="0 0 1  0 0 0"/>
      <geom type="box" size=".05 .3 .5" pos=".152 0 .5" surfacevel="0 0 1  0 0 0"/>
      <body pos="0 0 .5">
        <freejoint/>
        <geom type="box" size=".103 .1 .1" mass=".2"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mjtNum vmax = 0;
  while (data->time < 2) {
    mj_step(model.get(), data.get());
    vmax = mju_max(vmax, data->qvel[2]);
  }
  EXPECT_NEAR(vmax, 1.0, 5e-3);
}

// surfacevel: belt on a moving vehicle, cargo vel composes with body vel
TEST_F(CoreConstraintTest, SurfaceVelocityComposition) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="10 10 .1" friction="0 0 0" condim="1" priority="1"/>
      <body name="vehicle" pos="0 0 .15">
        <freejoint/>
        <geom type="box" size=".5 .3 .04" mass="10"/>
        <geom type="box" size=".4 .25 .01" pos="0 0 .05" mass=".01"
              surfacevel=".3 0 0  0 0 0"/>
      </body>
      <body name="cargo" pos="0 0 .3">
        <freejoint/>
        <geom type="box" size=".08 .08 .08" mass=".1"/>
      </body>
    </worldbody>
    <keyframe>
      <key qvel=".2 0 0 0 0 0  0 0 0 0 0 0"/>
    </keyframe>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_resetDataKeyframe(model.get(), data.get(), 0);

  // measure while the cargo is still riding the belt (exits the far end later)
  while (data->time < 1) {
    mj_step(model.get(), data.get());
  }
  EXPECT_NEAR(data->qvel[6] - data->qvel[0], 0.3, 1e-3);
}

// surfacevel: interpreted in the authored geom frame, including for mesh geoms
// whose compiled frame absorbs the mesh's centering/principal-axes transform
TEST_F(CoreConstraintTest, SurfaceVelocityMeshFrame) {
  constexpr char xml[] = R"(
  <mujoco>
    <asset>
      <mesh name="ring" builtin="supertorus" params="32 .3 .2 1" scale="1.6 1.6 .8"/>
    </asset>
    <worldbody>
      <geom name="carousel" type="mesh" mesh="ring" pos="0 0 .24"
            surfacevel="0 0 0  0 0 .4"/>
      <body pos="1.6 0 .6">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());

  // the compiled angular surfacevel, rotated by the compiled geom orientation,
  // recovers the authored world-frame spin (0, 0, .4)
  int carousel = mj_name2id(model.get(), mjOBJ_GEOM, "carousel");
  mjtNum w_world[3];
  mju_mulMatVec3(w_world, data->geom_xmat + 9 * carousel,
                 model->geom_surfacevel + 6 * carousel + 3);
  EXPECT_NEAR(w_world[0], 0.0, MjTol(1e-10, 1e-6));
  EXPECT_NEAR(w_world[1], 0.0, MjTol(1e-10, 1e-6));
  EXPECT_NEAR(w_world[2], 0.4, MjTol(1e-10, 1e-6));

  // functionally: the box is dragged around the ring at speed omega * r
  while (data->time < 3) {
    mj_step(model.get(), data.get());
  }
  mjtNum x = data->qpos[0], y = data->qpos[1];
  mjtNum r = mju_sqrt(x * x + y * y);
  mjtNum speed =
      mju_sqrt(data->qvel[0] * data->qvel[0] + data->qvel[1] * data->qvel[1]);
  EXPECT_NEAR(speed, 0.4 * r, 5e-3);
}

// surfacevel: writing mjContact.surfacevel directly matches geom_surfacevel
TEST_F(CoreConstraintTest, SurfaceVelocityExternalContact) {
  constexpr char xml_geom[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="5 5 .1" condim="4" surfacevel=".5 -.2 0  0 0 1"/>
      <body pos=".3 .4 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1" condim="4"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  constexpr char xml_plain[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="5 5 .1" condim="4"/>
      <body pos=".3 .4 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1" condim="4"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model_a = LoadModelFromString(xml_geom, error, sizeof(error));
  ASSERT_THAT(model_a.get(), testing::NotNull()) << error;
  MjDataPtr data_a = MakeData(model_a);

  MjModelPtr model_b = LoadModelFromString(xml_plain, error, sizeof(error));
  ASSERT_THAT(model_b.get(), testing::NotNull()) << error;
  MjDataPtr data_b = MakeData(model_b);

  for (const mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    model_a->opt.cone = cone;
    model_b->opt.cone = cone;
    model_b->flg_surfacevel = 0;

    mj_resetData(model_a.get(), data_a.get());
    mj_forward(model_a.get(), data_a.get());
    ASSERT_EQ(data_a->ncon, 4);

    mj_resetData(model_b.get(), data_b.get());
    mj_fwdPosition(model_b.get(), data_b.get());
    ASSERT_EQ(data_b->ncon, data_a->ncon);

    // contacts on plain model have zero-initialized surfacevel
    for (int i = 0; i < data_b->ncon; i++) {
      EXPECT_EQ(data_b->contact[i].surfacevel[0], 0);
      EXPECT_EQ(data_b->contact[i].surfacevel[1], 0);
      EXPECT_EQ(data_b->contact[i].surfacevel[2], 0);
      mju_copy3(data_b->contact[i].surfacevel, data_a->contact[i].surfacevel);
    }

    // gated off when flg_surfacevel == 0
    mj_forwardSkip(model_b.get(), data_b.get(), mjSTAGE_POS, 0);
    EXPECT_NEAR(data_b->qacc[0], 0.0, MjTol(1e-12, 1e-6));
    EXPECT_NEAR(data_b->qacc[1], 0.0, MjTol(1e-12, 1e-6));
    EXPECT_NEAR(data_b->qacc[5], 0.0, MjTol(1e-12, 1e-6));

    // enabling flg_surfacevel matches geom_surfacevel exactly
    model_b->flg_surfacevel = 1;
    mj_forwardSkip(model_b.get(), data_b.get(), mjSTAGE_POS, 0);
    for (int i = 0; i < data_a->nefc; i++) {
      EXPECT_NEAR(data_b->efc_vel[i], data_a->efc_vel[i], MjTol(1e-12, 1e-6));
    }
    for (int i = 0; i < model_a->nv; i++) {
      EXPECT_NEAR(data_b->qacc[i], data_a->qacc[i], MjTol(1e-11, 1e-5));
    }
  }
}

static const char* const kDoflessContactPath =
    "engine/testdata/core_constraint/dofless_contact.xml";
static const char* const kDoflessTendonFrictionalPath =
    "engine/testdata/core_constraint/dofless_tendon_frictional.xml";
static const char* const kDoflessTendonLimitedPath =
    "engine/testdata/core_constraint/dofless_tendon_limited.xml";
static const char* const kDoflessTendonLimitedMarginPath =
    "engine/testdata/core_constraint/dofless_tendon_limitedmargin.xml";
static const char* const kDoflessWeldPath =
    "engine/testdata/core_constraint/dofless_weld.xml";
static const char* const kJointLimitedBilateralMarginPath =
    "engine/testdata/core_constraint/joint_limited_bilateral_margin.xml";
static const char* const kTendonLimitedBilateralMarginPath =
    "engine/testdata/core_constraint/tendon_limited_bilateral_margin.xml";

TEST_F(CoreConstraintTest, JacobianPreAllocate) {
  for (const char* local_path :
       {kDoflessContactPath, kDoflessTendonFrictionalPath,
        kDoflessTendonLimitedPath, kDoflessTendonLimitedMarginPath,
        kDoflessWeldPath, kJointLimitedBilateralMarginPath,
        kTendonLimitedBilateralMarginPath}) {
    const std::string xml_path = GetTestDataFilePath(local_path);

    // iterate through dense and sparse
    for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
      char error[1024];
      mjModel* model =
          mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
      ASSERT_THAT(model, NotNull()) << error;
      model->opt.jacobian = sparsity;
      mjData* data = mj_makeData(model);

      mj_step(model, data);

      mj_deleteData(data);
      mj_deleteModel(model);
    }
  }
}

TEST_F(CoreConstraintTest, DoflessContactsExcluded) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 .1"/>
      <body name="static">
        <geom name="static" size=".05" pos="-.13 -.13 0"/>
      </body>
      <body name="mocap" mocap="true">
        <geom name="mocap" size=".05" pos="-.13 -.13 .09"/>
      </body>
      <flexcomp name="cloth" type="grid" count="5 5 1" spacing=".1 .1 .1" dim="2" mass="1">
        <pin id="0 1 2 3 4 5 6 7 8 9"/>
        <edge equality="true"/>
      </flexcomp>
      <body name="moving" pos="1 0 0">
        <freejoint/>
        <body name="weld1">
          <geom name="weld1" size=".05" pos="-.13 -.13 0"/>
        </body>
        <body name="weld2">
          <geom name="weld2" size=".05" pos="-.13 -.13 .09"/>
        </body>
        <flexcomp name="cloth2" type="grid" count="5 5 1" spacing=".1 .1 .1" dim="2" mass="1">
          <pin id="0 1 2 3 4 5 6 7 8 9"/>
          <edge equality="true"/>
        </flexcomp>
      </body>
    </worldbody>
    <contact>
      <pair geom1="static" geom2="mocap"/>
      <pair geom1="weld1" geom2="weld2"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  ASSERT_THAT(d, NotNull());

  // contacts which affect no dofs are excluded, in dense and sparse
  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;
    mj_forward(m.get(), d.get());

    int ngeom = 0, nvert = 0, nelem = 0;
    for (int i = 0; i < d->ncon; i++) {
      const mjContact& con = d->contact[i];
      if (con.exclude != 3) {
        continue;
      }
      EXPECT_EQ(con.efc_address, -1);
      if (con.geom[1] >= 0) {
        ngeom++;
      } else if (con.vert[1] >= 0) {
        nvert++;
      } else {
        nelem++;
      }
    }

    // the explicit pairs of (static, mocap) and (weld1, weld2) geoms
    EXPECT_EQ(ngeom, 2);

    // the world-pinned vertices on the floor
    EXPECT_EQ(nvert, 10);

    // the elements with only pinned vertices touching the static or welded geom
    // (two shared-diagonal triangles merge to 1, plus the distinct corner
    // vertex hit, per cloth)
    EXPECT_EQ(nelem, 4);
  }
}

TEST_F(CoreConstraintTest, EqualityBodySite) {
  const std::string xml_path =
      GetTestDataFilePath("engine/testdata/equality_site_body_compare.xml");

  char error[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjData* data = mj_makeData(model);

  // simulate, get diag(A)
  while (data->time < 0.1) {
    mjtNum time = data->time;
    mj_step(model, data);
    ASSERT_GT(data->time, time) << "Divergence detected";
  }
  int nefc_site = data->nefc;
  std::vector<mjtNum> dA = AsVector(data->efc_diagA, nefc_site);

  // reset
  mj_resetData(model, data);

  // turn site-defined equalities off, equivalent body-defined equalities on
  for (int e = 0; e < 4; e++) data->eq_active[e] = 1 - data->eq_active[e];

  // simulate again, get diag(A)
  while (data->time < 0.1) {
    mjtNum time = data->time;
    mj_step(model, data);
    ASSERT_GT(data->time, time) << "Divergence detected";
  }

  // compare
  EXPECT_EQ(nefc_site, data->nefc);
  EXPECT_THAT(AsVector(data->efc_diagA, data->nefc),
              Pointwise(MjNear(1e-12, 1e-4), dA));

  mj_deleteData(data);
  mj_deleteModel(model);
}

static const char* const kIlslandEfcPath =
    "engine/testdata/island/island_efc.xml";

// validate mj_constraintUpdate_impl
TEST_F(CoreConstraintTest, ConstraintUpdateImpl) {
  const std::string xml_path = GetTestDataFilePath(kIlslandEfcPath);
  char err[1024];
  mjModel* model = mj_loadXML(xml_path.c_str(), 0, err, 1024);
  ASSERT_THAT(model, NotNull()) << err;
  mjData* d1 = mj_makeData(model);
  mjData* d2 = mj_makeData(model);

  // iterate over sparsity and cone
  for (mjtJacobian sparsity : {mjJAC_SPARSE, mjJAC_DENSE}) {
    for (mjtCone cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
      model->opt.jacobian = sparsity;
      model->opt.cone = cone;

      // simulate for 0.2 seconds
      mj_resetData(model, d1);
      mj_resetData(model, d2);
      while (d1->time < 0.2) {
        mjtNum time1 = d1->time;
        mjtNum time2 = d2->time;
        mj_step(model, d1);
        ASSERT_GT(d1->time, time1) << "Divergence detected";
        mj_step(model, d2);
        ASSERT_GT(d2->time, time2) << "Divergence detected";
      }
      mj_forward(model, d1);
      mj_forward(model, d2);

      // get sizes
      int nefc = d1->nefc;
      int nv = model->nv;
      int nisland = d1->nisland;
      EXPECT_GT(nisland, 0);

      // get jar = J*a - aref
      mjtNum* jar = (mjtNum*)mju_malloc(sizeof(mjtNum) * nefc);
      mj_mulJacVec(model, d1, jar, d1->qacc);
      mju_subFrom(jar, d1->efc_aref, nefc);

      // constraint update for data1 given jar
      mjtNum cost1;
      mj_constraintUpdate(model, d1, jar, &cost1);

      // iterate over islands, check match
      mjtNum cost2 = 0;
      for (int island = 0; island < nisland; island++) {
        // clear outputs from data2
        for (int i = 0; i < nefc; i++) d2->efc_state[i] = -1;
        mju_zero(d2->efc_force, nefc);
        mju_zero(d2->qfrc_constraint, nv);

        // sizes and indices, in this island
        int efcnum = d2->island_nefc[island];

        // gather values into jari
        mjtNum* jari = (mjtNum*)mju_malloc(sizeof(mjtNum) * efcnum);
        int* map2efc = d2->map_iefc2efc + d2->island_iefcadr[island];
        mju_gather(jari, jar, map2efc, efcnum);

        // update constraints for this island
        mjtNum cost2i;
        int ne = d2->island_ne[island];
        int nf = d2->island_nf[island];
        int adr = d2->island_iefcadr[island];
        int* state = d2->iefc_state + adr;
        mjtNum* force = d2->iefc_force + adr;
        mj_constraintUpdate_impl(ne, nf, efcnum, d2->iefc_D + adr,
                                 d2->iefc_R + adr, d2->iefc_frictionloss + adr,
                                 jari, d2->iefc_type + adr, d2->iefc_id + adr,
                                 d2->contact, state, force, &cost2i);

        // compare nefc vectors
        for (int c = 0; c < efcnum; c++) {
          int i = map2efc[c];
          EXPECT_EQ(d2->efc_island[i], island);
          EXPECT_EQ(state[c], d1->efc_state[i]);
          EXPECT_THAT(force[c], MjNear(d1->efc_force[i], 1e-12, 1e-4));
        }

        // add island cost to total cost
        cost2 += cost2i;

        mju_free(jari);
      }

      // expect monolithic total cost
      EXPECT_THAT(cost1, MjNear(cost2, 1e-12, 1e-4));

      mju_free(jar);
    }
  }

  mj_deleteData(d2);
  mj_deleteData(d1);
  mj_deleteModel(model);
}

// the 4-wide batched dim=3 elliptic path must match the scalar path exactly
TEST_F(CoreConstraintTest, ConstraintUpdateEllipticBatchMatchesScalar) {
  // 9 contiguous dim=3 cones (two 4-wide batches + scalar tail), a dim=4 cone
  // that ends batching, and two more dim=3 cones handled by the scalar loop
  const std::vector<int> dims = {3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3};
  // per-cone (normal, tangent) jar: top, bottom, middle (N > 0 and N < 0),
  // and T == 0 with N of both signs
  const mjtNum kJar[6][2] = {{1, 0.1},  {-1, 0.05}, {0.1, 0.8},
                             {-0.1, 1}, {0.5, 0},   {-0.5, 0}};
  constexpr int kLead = 2;  // leading frictionless contact rows

  int ncon = dims.size();
  std::vector<mjContact> con(ncon);
  std::vector<int> adr(ncon);
  int nefc = kLead;
  for (int k = 0; k < ncon; k++) {
    con[k].dim = dims[k];
    con[k].mu = 0.5 + 0.1 * k;
    for (int j = 0; j < 5; j++) con[k].friction[j] = 1 + 0.2 * j + 0.05 * k;
    adr[k] = nefc;
    nefc += dims[k];
  }

  std::vector<mjtNum> D(nefc), R(nefc, 0), floss(nefc, 0), jar(nefc);
  std::vector<int> type(nefc), id(nefc, 0);
  for (int i = 0; i < kLead; i++) {
    type[i] = mjCNSTR_CONTACT_FRICTIONLESS;
    jar[i] = i ? 0.3 : -0.3;
    D[i] = 2 + i;
  }
  for (int k = 0; k < ncon; k++) {
    for (int j = 0; j < dims[k]; j++) {
      int i = adr[k] + j;
      type[i] = mjCNSTR_CONTACT_ELLIPTIC;
      id[i] = k;
      D[i] = 1 + 0.1 * i;
      jar[i] = j ? kJar[k % 6][1] * (j % 2 ? 1 : -0.7) : kJar[k % 6][0];
    }
  }

  // batched: all rows at once
  std::vector<int> state(nefc, -1);
  std::vector<mjtNum> force(nefc, -1);
  mjtNum cost = 0;
  mj_constraintUpdate_impl(0, 0, nefc, D.data(), R.data(), floss.data(),
                           jar.data(), type.data(), id.data(), con.data(),
                           state.data(), force.data(), &cost);

  // scalar reference: leading rows via contact == nullptr fast path,
  // then one cone per call
  std::vector<int> state_ref(nefc, -1);
  std::vector<mjtNum> force_ref(nefc, -1);
  mjtNum cost_ref = 0, c = 0;
  mj_constraintUpdate_impl(0, 0, kLead, D.data(), R.data(), floss.data(),
                           jar.data(), type.data(), id.data(), nullptr,
                           state_ref.data(), force_ref.data(), &c);
  cost_ref += c;
  for (int k = 0; k < ncon; k++) {
    int a = adr[k];
    mj_constraintUpdate_impl(0, 0, dims[k], D.data() + a, R.data() + a,
                             floss.data() + a, jar.data() + a, type.data() + a,
                             id.data() + a, con.data(), state_ref.data() + a,
                             force_ref.data() + a, &c);
    cost_ref += c;
  }

  EXPECT_EQ(state, state_ref);
  EXPECT_EQ(force, force_ref);
  EXPECT_NEAR(cost, cost_ref, MjTol(1e-12, 1e-5) * std::abs(cost_ref));

  // all three zones are exercised
  for (int s :
       {mjCNSTRSTATE_SATISFIED, mjCNSTRSTATE_QUADRATIC, mjCNSTRSTATE_CONE}) {
    EXPECT_NE(std::find(state.begin(), state.end(), s), state.end()) << s;
  }

  // cost == nullptr gives the same forces
  std::vector<mjtNum> force_nocost(nefc, -1);
  mj_constraintUpdate_impl(0, 0, nefc, D.data(), R.data(), floss.data(),
                           jar.data(), type.data(), id.data(), con.data(),
                           state.data(), force_nocost.data(), nullptr);
  EXPECT_EQ(force_nocost, force);

  // NaN parity: leading non-elliptic row and batched dim=3 cones propagate NaN
  // the same way as the scalar paths (including T == 0 with N == NaN)
  const mjtNum qnan = std::numeric_limits<mjtNum>::quiet_NaN();
  {
    const mjtNum d_lead = 2, r_lead = 0, fl_lead = 0, j_lead = qnan;
    const int t_lead = mjCNSTR_CONTACT_FRICTIONLESS, id_lead = 0;
    int s_batch = -1, s_ref = -1;
    mjtNum f_batch = 0, f_ref = 0, c_batch = 0, c_ref = 0;
    mj_constraintUpdate_impl(0, 0, 1, &d_lead, &r_lead, &fl_lead, &j_lead,
                             &t_lead, &id_lead, con.data(), &s_batch, &f_batch,
                             &c_batch);
    mj_constraintUpdate_impl(0, 0, 1, &d_lead, &r_lead, &fl_lead, &j_lead,
                             &t_lead, &id_lead, nullptr, &s_ref, &f_ref,
                             &c_ref);
    EXPECT_EQ(s_batch, mjCNSTRSTATE_QUADRATIC);
    EXPECT_EQ(s_batch, s_ref);
    EXPECT_TRUE(std::isnan(f_batch));
    EXPECT_TRUE(std::isnan(f_ref));
    EXPECT_TRUE(std::isnan(c_batch));
    EXPECT_TRUE(std::isnan(c_ref));
  }
  {
    constexpr int kN = 12;
    std::vector<mjtNum> jn = {qnan, 0,    0, qnan, 0.2, 0.3,
                              0.5,  qnan, 0, 1,    0.1, 0.1};
    std::vector<mjtNum> dn(kN, 1), rn(kN, 0), fn(kN, 0);
    std::vector<int> tn(kN, mjCNSTR_CONTACT_ELLIPTIC);
    std::vector<int> idn = {0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3};
    std::vector<int> sb(kN, -1), sr(kN, -1);
    std::vector<mjtNum> fb(kN, 0), fr(kN, 0);
    mjtNum cb = 0, cr = 0;
    mj_constraintUpdate_impl(0, 0, kN, dn.data(), rn.data(), fn.data(),
                             jn.data(), tn.data(), idn.data(), con.data(),
                             sb.data(), fb.data(), &cb);
    for (int k = 0; k < 4; k++) {
      int a = 3 * k;
      mj_constraintUpdate_impl(0, 0, 3, dn.data() + a, rn.data() + a,
                               fn.data() + a, jn.data() + a, tn.data() + a,
                               idn.data() + a, con.data(), sr.data() + a,
                               fr.data() + a, &cr);
      if (k < 3) {
        EXPECT_TRUE(std::isnan(cr)) << "cone " << k;
      }
    }
    EXPECT_EQ(sb, sr);
    EXPECT_TRUE(std::isnan(cb));
    for (int r = 0; r < kN; r++) {
      if (r < 9) {
        EXPECT_TRUE(std::isnan(fb[r])) << "r=" << r;
        EXPECT_TRUE(std::isnan(fr[r])) << "r=" << r;
      } else {
        EXPECT_EQ(fb[r], fr[r]) << "r=" << r;
      }
    }
  }
}

// exact scalar reference matching the unbatched elliptic loop (using mju_norm)
void ConstraintUpdateScalarRef(int ne, int nf, int nefc, const mjtNum* D,
                               const mjtNum* R, const mjtNum* floss,
                               const mjtNum* jar, const int* type,
                               const int* id, const mjContact* contact,
                               int* state, mjtNum* force, mjtNum* cost) {
  mjtNum s = 0;
  for (int i = 0; i < ne; i++) {
    force[i] = -D[i] * jar[i];
    if (cost) s += 0.5 * D[i] * jar[i] * jar[i];
    state[i] = mjCNSTRSTATE_QUADRATIC;
  }
  for (int i = ne; i < ne + nf; i++) {
    if (jar[i] <= -R[i] * floss[i]) {
      if (cost) s += -0.5 * R[i] * floss[i] * floss[i] - floss[i] * jar[i];
      force[i] = floss[i];
      state[i] = mjCNSTRSTATE_LINEARNEG;
    } else if (jar[i] >= R[i] * floss[i]) {
      if (cost) s += -0.5 * R[i] * floss[i] * floss[i] + floss[i] * jar[i];
      force[i] = -floss[i];
      state[i] = mjCNSTRSTATE_LINEARPOS;
    } else {
      force[i] = -D[i] * jar[i];
      if (cost) s += 0.5 * D[i] * jar[i] * jar[i];
      state[i] = mjCNSTRSTATE_QUADRATIC;
    }
  }
  for (int i = ne + nf; i < nefc; i++) {
    if (type[i] != mjCNSTR_CONTACT_ELLIPTIC) {
      if (jar[i] >= 0) {
        force[i] = 0;
        state[i] = mjCNSTRSTATE_SATISFIED;
      } else {
        force[i] = -D[i] * jar[i];
        if (cost) s += 0.5 * D[i] * jar[i] * jar[i];
        state[i] = mjCNSTRSTATE_QUADRATIC;
      }
    } else {
      const mjContact* con = contact + id[i];
      mjtNum mu = con->mu;
      const mjtNum* friction = con->friction;
      int dim = con->dim;
      mjtNum U[6];
      U[0] = jar[i] * mu;
      for (int j = 1; j < dim; j++) U[j] = jar[i + j] * friction[j - 1];
      mjtNum N = U[0];
      mjtNum T = mju_norm(U + 1, dim - 1);
      if (N >= mu * T || (T <= 0 && N >= 0)) {
        for (int j = 0; j < dim; j++) force[i + j] = 0;
        state[i] = mjCNSTRSTATE_SATISFIED;
      } else if (mu * N + T <= 0 || (T <= 0 && N < 0)) {
        for (int j = 0; j < dim; j++) force[i + j] = -D[i + j] * jar[i + j];
        if (cost) {
          for (int j = 0; j < dim; j++) {
            s += (mjtNum)0.5 * D[i + j] * jar[i + j] * jar[i + j];
          }
        }
        state[i] = mjCNSTRSTATE_QUADRATIC;
      } else {
        mjtNum Dm = D[i] / (mu * mu * (1 + mu * mu));
        mjtNum NmT = N - mu * T;
        if (cost) s += (mjtNum)0.5 * Dm * NmT * NmT;
        mjtNum Uhat[5];
        for (int j = 1; j < dim; j++) Uhat[j - 1] = U[j] / T;
        force[i] = -Dm * NmT * mu;
        for (int j = 1; j < dim; j++) {
          force[i + j] = -force[i] * Uhat[j - 1] * friction[j - 1];
        }
        state[i] = mjCNSTRSTATE_CONE;
      }
      for (int j = 1; j < dim; j++) state[i + j] = state[i];
      i += (dim - 1);
    }
  }
  if (cost) *cost = s;
}

TEST_F(CoreConstraintTest, ConstraintUpdateEllipticSimdMatchesScalar) {
  struct Block {
    int dim;
    int zone;
    int count;
  };
  const std::vector<Block> blocks = {
      {1, 3, 5}, {3, 0, 4}, {3, 1, 4}, {3, 2, 4}, {3, 3, 7},
      {1, 3, 1}, {4, 0, 4}, {4, 1, 4}, {4, 2, 4}, {4, 3, 7},
      {6, 0, 4}, {6, 1, 4}, {6, 2, 4}, {6, 3, 7},
  };

  // seed non-zero equality and friction rows so s != 0 entering every batch
  constexpr int kNe = 2;
  constexpr int kNf = 2;
  std::vector<mjContact> con;
  std::vector<int> type, id;
  std::vector<mjtNum> D, R, floss, jar;
  for (int i = 0; i < kNe; i++) {
    type.push_back(mjCNSTR_EQUALITY);
    id.push_back(i);
    D.push_back(1.3 + 0.2 * i);
    R.push_back(1.0 / D.back());
    floss.push_back(0);
    jar.push_back(0.7 - 1.1 * i);
  }
  for (int i = 0; i < kNf; i++) {
    type.push_back(mjCNSTR_FRICTION_DOF);
    id.push_back(i);
    D.push_back(2.0 + 0.3 * i);
    R.push_back(1.0 / D.back());
    floss.push_back(0.4);
    jar.push_back(i ? 0.1 : -0.9);
  }

  auto push_zone = [&](int dim, int zone, int k) {
    int base = jar.size();
    if (dim == 1) {
      type.push_back(mjCNSTR_CONTACT_FRICTIONLESS);
      id.push_back(0);
      D.push_back(1.2 + 0.1 * k);
      R.push_back(0);
      floss.push_back(0);
      jar.push_back((k % 2) ? 0.4 : -0.4);
      return;
    }
    int cid = con.size();
    mjContact c = {};
    c.dim = dim;
    c.mu = 0.55 + 0.03 * (cid % 7);
    for (int j = 0; j < 5; j++) {
      c.friction[j] = 0.9 + 0.15 * j + 0.02 * (cid % 5);
    }
    con.push_back(c);
    int z = (zone == 3) ? (k % 3) : zone;
    mjtNum jn = (z == 0) ? 1.2 : (z == 1 ? -1.5 : -0.1);
    mjtNum jt = (z == 0) ? 0.05 : (z == 1 ? 0.02 : 0.9);
    for (int j = 0; j < dim; j++) {
      type.push_back(mjCNSTR_CONTACT_ELLIPTIC);
      id.push_back(cid);
      D.push_back(1.0 + 0.07 * (base + j));
      R.push_back(0);
      floss.push_back(0);
      jar.push_back(j == 0 ? jn : jt * ((j % 2) ? 1.0 : -0.6));
    }
  };

  for (const Block& b : blocks) {
    for (int k = 0; k < b.count; k++) {
      push_zone(b.dim, b.zone, k);
    }
  }

  int nefc = jar.size();
  std::vector<int> state(nefc, -1), state_ref(nefc, -1);
  std::vector<mjtNum> force(nefc, -1), force_ref(nefc, -1);
  mjtNum cost = 0, cost_ref = 0;
  mj_constraintUpdate_impl(kNe, kNf, nefc, D.data(), R.data(), floss.data(),
                           jar.data(), type.data(), id.data(), con.data(),
                           state.data(), force.data(), &cost);
  ConstraintUpdateScalarRef(kNe, kNf, nefc, D.data(), R.data(), floss.data(),
                            jar.data(), type.data(), id.data(), con.data(),
                            state_ref.data(), force_ref.data(), &cost_ref);

  EXPECT_EQ(state, state_ref);
  EXPECT_EQ(force, force_ref);
  EXPECT_EQ(std::memcmp(force.data(), force_ref.data(), nefc * sizeof(mjtNum)),
            0);
  EXPECT_EQ(cost, cost_ref);
  EXPECT_EQ(std::memcmp(&cost, &cost_ref, sizeof(mjtNum)), 0);

  std::vector<int> state_nc(nefc, -1);
  std::vector<mjtNum> force_nc(nefc, -1);
  mj_constraintUpdate_impl(kNe, kNf, nefc, D.data(), R.data(), floss.data(),
                           jar.data(), type.data(), id.data(), con.data(),
                           state_nc.data(), force_nc.data(), nullptr);
  EXPECT_EQ(state_nc, state);
  EXPECT_EQ(std::memcmp(force_nc.data(), force.data(), nefc * sizeof(mjtNum)),
            0);
}

// Test flex strain constraint with pinned nodes attached to freejoint parent
TEST_F(CoreConstraintTest, BoxShellPinnedParentWithFreejoint) {
#ifdef mjUSESINGLE
  GTEST_SKIP() << "FD Jacobian mismatch due to float32 precision";
#endif
  static constexpr char xml[] = R"(
  <mujoco>
  <option integrator="discrete" jacobian="dense" gravity="0 0 0"/>
  <worldbody>
    <geom type="plane" size="10 10 1" pos="0 0 -.1"/>
    <body>
      <joint type="free"/>
      <geom type="box" size="0.13 0.18 0.036"/>
      <body name="parent">
        <flexcomp name="test" type="box"
                  spacing=".1 .02 .1" radius="0.001"
                  pos="0 0 .2" dof="trilinear" xyaxes="0 1 0 0 0 1" mass="1" dim="3">
          <contact selfcollide="none"/>
          <edge equality="strain"/>
          <pin id="0 2 4 6"/>
        </flexcomp>
      </body>
    </body>
  </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  mj_resetData(m.get(), d.get());
  mj_forward(m.get(), d.get());

  // Check that we have constraints
  EXPECT_GT(d->nefc, 0) << "No constraints generated";
  EXPECT_GT(d->ne, 0) << "Expected some strain constraints";

  // Check qacc and forces at rest with gravity=0
  EXPECT_NEAR(d->qacc_smooth[6], 0, 1e-6) << "qacc_smooth should be 0 at rest";
  EXPECT_NEAR(d->qacc[6], 0, 1e-6) << "qacc should be 0 at rest";

  // Check initial constraint values (efc_pos)
  bool has_bad_constraint = false;
  for (int i = 0; i < d->nefc; i++) {
    if (d->efc_type[i] == mjCNSTR_EQUALITY) {
      if (mju_abs(d->efc_pos[i]) > 1.0) {
        has_bad_constraint = true;
      }
    }
  }
  EXPECT_FALSE(has_bad_constraint)
      << "Some constraint values are too large at rest";

  // Check Jacobian values - look for NaN or huge values
  int nv = m->nv;
  bool has_bad_jacobian = false;
  for (int i = 0; i < d->nefc; i++) {
    if (d->efc_type[i] == mjCNSTR_EQUALITY) {
      for (int j = 0; j < nv; j++) {
        mjtNum val = d->efc_J[i * nv + j];
        if (mju_isBad(val) || mju_abs(val) > 1e10) {
          has_bad_jacobian = true;
        }
      }
    }
  }
  EXPECT_FALSE(has_bad_jacobian) << "Jacobian contains NaN or huge values";

  // Verify Jacobian with finite differences for first few constraints
  mjtNum eps = 1e-6;
  std::vector<mjtNum> qpos0(m->nq);
  mju_copy(qpos0.data(), d->qpos, m->nq);

  // Store original constraint values
  std::vector<mjtNum> efc_pos0(d->nefc);
  mju_copy(efc_pos0.data(), d->efc_pos, d->nefc);

  int num_constraints_to_check = mju_min(3, d->ne);
  bool has_jacobian_mismatch = false;
  for (int j = 0; j < nv && j < 6; j++) {
    mju_copy(d->qpos, qpos0.data(), m->nq);
    mjtNum dqpos[100] = {0};
    dqpos[j] = eps;
    mj_integratePos(m.get(), d->qpos, dqpos, 1);
    mj_forward(m.get(), d.get());

    for (int i = 0; i < num_constraints_to_check; i++) {
      mjtNum fd = (d->efc_pos[i] - efc_pos0[i]) / eps;
      mjtNum analytic = d->efc_J[i * nv + j];
      // Use relative tolerance with absolute floor to handle near-zero values
      mjtNum tol = mju_max(1e-8, 0.1 * (mju_abs(fd) + mju_abs(analytic)));
      if (mju_abs(fd - analytic) > tol) {
        has_jacobian_mismatch = true;
      }
    }
  }
  EXPECT_FALSE(has_jacobian_mismatch)
      << "Jacobian FD mismatch at initial config";

  // Test rotation invariance: rotate via freejoint quaternion
  mju_copy(d->qpos, qpos0.data(), m->nq);
  mjtNum angle = 0.785398;          // 45 degrees
  d->qpos[3] = mju_cos(angle / 2);  // w
  d->qpos[4] = 0;
  d->qpos[5] = 0;
  d->qpos[6] = mju_sin(angle / 2);  // z
  mj_forward(m.get(), d.get());

  mjtNum max_strain_rotated = 0;
  for (int i = 0; i < d->ne; i++) {
    if (mju_abs(d->efc_pos[i]) > max_strain_rotated) {
      max_strain_rotated = mju_abs(d->efc_pos[i]);
    }
  }
  EXPECT_LT(max_strain_rotated, 1e-6)
      << "Strain should remain ~0 after rigid rotation";

  // Check Jacobian in rotated configuration via FD
  std::vector<mjtNum> qpos_rot(m->nq);
  mju_copy(qpos_rot.data(), d->qpos, m->nq);
  std::vector<mjtNum> efc_pos_rot(d->nefc);
  mju_copy(efc_pos_rot.data(), d->efc_pos, d->nefc);

  bool has_rotated_jacobian_mismatch = false;
  for (int j = 0; j < nv; j++) {
    mju_copy(d->qpos, qpos_rot.data(), m->nq);
    mjtNum dqpos[100] = {0};
    dqpos[j] = eps;
    mj_integratePos(m.get(), d->qpos, dqpos, 1);
    mj_forward(m.get(), d.get());

    mjtNum fd = (d->efc_pos[0] - efc_pos_rot[0]) / eps;
    mjtNum analytic = d->efc_J[0 * nv + j];
    mjtNum tol = 0.1 * (mju_abs(fd) + mju_abs(analytic) + 1e-8);
    if ((mju_abs(fd) > 1e-8 || mju_abs(analytic) > 1e-8) &&
        mju_abs(fd - analytic) > tol) {
      has_rotated_jacobian_mismatch = true;
    }
  }
  EXPECT_FALSE(has_rotated_jacobian_mismatch)
      << "Jacobian FD mismatch in rotated config";

  // Reset for simulation
  mju_copy(d->qpos, qpos0.data(), m->nq);
  mj_forward(m.get(), d.get());

  // Run simulation only if checks pass
  if (!has_bad_constraint && !has_bad_jacobian) {
    for (int i = 0; i < 2000; i++) {
      mj_step(m.get(), d.get());

      ASSERT_FALSE(mju_isBad(d->qpos[0]))
          << "Simulation became unstable at step " << i;
      ASSERT_FALSE(mju_isBad(d->qvel[0]))
          << "Velocity became unstable at step " << i;

      for (int j = 0; j < m->nv; j++) {
        ASSERT_LT(mju_abs(d->qvel[j]), 1000.0)
            << "Velocity exploded at step " << i << ", qvel[" << j
            << "]=" << d->qvel[j];
      }
    }
  }
}

// Test flex strain constraint WITHOUT pinned nodes (simpler case)
TEST_F(CoreConstraintTest, StrainConstraintNoPinning) {
  static constexpr char xml[] = R"(
  <mujoco>
  <option integrator="discrete" jacobian="dense"/>
  <worldbody>
    <body name="parent">
      <flexcomp name="test" type="box"
                spacing=".1 .1 .1" radius="0.001"
                pos="0 0 .5" dof="trilinear" mass="1" dim="3">
        <contact selfcollide="none"/>
        <edge equality="strain"/>
      </flexcomp>
    </body>
  </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  mj_resetData(m.get(), d.get());
  mj_forward(m.get(), d.get());

  // Check constraints
  EXPECT_GT(d->ne, 0) << "Expected strain constraints";

  // Check no contacts
  EXPECT_EQ(d->ncon, 0);

  // Check that initial strain is ~0
  mjtNum max_pos = 0;
  for (int i = 0; i < d->ne; i++) {
    if (mju_abs(d->efc_pos[i]) > max_pos) {
      max_pos = mju_abs(d->efc_pos[i]);
    }
  }
  EXPECT_LT(max_pos, 1e-6) << "Initial strain should be ~0";

  // Check Jacobian for NaN
  int nv = m->nv;
  bool has_bad_jacobian = false;
  for (int i = 0; i < d->ne; i++) {
    for (int j = 0; j < nv; j++) {
      if (mju_isBad(d->efc_J[i * nv + j])) {
        has_bad_jacobian = true;
      }
    }
  }
  EXPECT_FALSE(has_bad_jacobian) << "Jacobian has NaN";

  // Test rigid rotation: rotate flex nodes by 45 degrees around Z axis and
  // check strain still ~0
  std::vector<mjtNum> qpos0(m->nq);
  mju_copy(qpos0.data(), d->qpos, m->nq);
  mjtNum angle = 0.785398;  // 45 degrees
  mjtNum c = mju_cos(angle), s = mju_sin(angle);
  for (int n = 0; n < m->nflexnode; n++) {
    int b = m->flex_nodebodyid[n];
    mjtNum x0 = m->body_pos[3 * b + 0];
    mjtNum y0 = m->body_pos[3 * b + 1];
    d->qpos[3 * n + 0] = (c * x0 - s * y0) - x0;
    d->qpos[3 * n + 1] = (s * x0 + c * y0) - y0;
  }
  mj_forward(m.get(), d.get());

  mjtNum max_strain_rotated = 0;
  for (int i = 0; i < d->ne; i++) {
    if (mju_abs(d->efc_pos[i]) > max_strain_rotated) {
      max_strain_rotated = mju_abs(d->efc_pos[i]);
    }
  }
  EXPECT_LT(max_strain_rotated, 1e-6)
      << "Strain should remain ~0 after rigid rotation";

  // Run simulation for a few steps to check stability
  mju_copy(d->qpos, qpos0.data(), m->nq);
  mj_forward(m.get(), d.get());

  for (int i = 0; i < 100; i++) {
    mj_step(m.get(), d.get());
    ASSERT_FALSE(mju_isBad(d->qpos[0])) << "Simulation unstable at step " << i;
  }
}

// Test flex strain constraint with quadratic interpolation
TEST_F(CoreConstraintTest, StrainConstraintQuadratic) {
  static constexpr char xml[] = R"(
  <mujoco>
  <option integrator="discrete" jacobian="dense"/>
  <worldbody>
    <body name="parent">
      <flexcomp name="test" type="box"
                spacing=".1 .1 .1" radius="0.001"
                pos="0 0 .5" dof="quadratic" mass="1" dim="3">
        <contact selfcollide="none"/>
        <edge equality="strain"/>
      </flexcomp>
    </body>
  </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  mj_resetData(m.get(), d.get());
  mj_forward(m.get(), d.get());

  // Check constraints generated
  EXPECT_GT(d->ne, 0) << "Expected strain constraints";

  // Check that initial strain is ~0
  mjtNum max_pos = 0;
  for (int i = 0; i < d->ne; i++) {
    if (mju_abs(d->efc_pos[i]) > max_pos) {
      max_pos = mju_abs(d->efc_pos[i]);
    }
  }
  EXPECT_LT(max_pos, 1e-6) << "Initial strain should be ~0";

  // Check Jacobian for NaN
  int nv = m->nv;
  bool has_bad_jacobian = false;
  for (int i = 0; i < d->ne; i++) {
    for (int j = 0; j < nv; j++) {
      if (mju_isBad(d->efc_J[i * nv + j])) {
        has_bad_jacobian = true;
      }
    }
  }
  EXPECT_FALSE(has_bad_jacobian) << "Jacobian has NaN";

  // Run simulation for a few steps
  for (int i = 0; i < 100; i++) {
    mj_step(m.get(), d.get());
    ASSERT_FALSE(mju_isBad(d->qpos[0])) << "Simulation unstable at step " << i;
  }
}

TEST_F(CoreConstraintTest, ShellModeRejectsStrainEquality) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <flexcomp type="grid" count="8 8 8" spacing=".07 .07 .07" pos="0 0 1"
                dim="3" cellcount="1 1 1" radius=".001" rgba="0 .7 .7 1"
                mass="5" name="softbody" dof="trilinear">
        <elasticity young="0" poisson="0.1" damping="0.01"
                    elastic2d="bend" thickness="0.02"/>
        <edge equality="strain"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(m.get(), testing::IsNull());
  EXPECT_THAT(error, testing::HasSubstr("equality='strain' is not supported"));

  static constexpr char xml_eq[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <flexcomp type="grid" count="4 4 4" spacing=".07 .07 .07" pos="0 0 1"
                dim="3" cellcount="1 1 1" radius=".001" mass="5"
                name="softbody" dof="trilinear">
        <elasticity young="1e3" poisson="0.1" elastic2d="bend" thickness="0.02"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
    <equality>
      <flexstrain flex="softbody"/>
    </equality>
  </mujoco>
  )";

  error[0] = '\0';
  MjModelPtr m_eq = LoadModelFromString(xml_eq, error, sizeof(error));
  EXPECT_THAT(m_eq.get(), testing::IsNull());
  EXPECT_THAT(error,
              testing::HasSubstr("flex strain equality is not supported"));
}

// Test quadratic passive forces (no constraints) for stability
TEST_F(CoreConstraintTest, QuadraticPassiveForceStability) {
  static constexpr char xml[] = R"(
  <mujoco>
  <option integrator="discrete" solver="CG" tolerance="1e-6"/>
  <worldbody>
    <geom type="plane" size="10 10 1"/>
    <flexcomp name="test" type="grid" count="3 3 3"
              spacing=".05 .05 .05" radius="0.001"
              pos="0 0 .3" dof="quadratic" mass="1" dim="3">
      <contact selfcollide="none"/>
      <elasticity young="1e4" damping="0.01"/>
    </flexcomp>
  </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  // Run for 500 steps — should stay stable
  for (int i = 0; i < 500; i++) {
    mj_step(m.get(), d.get());
    ASSERT_FALSE(mju_isBad(d->qpos[0]))
        << "Passive quadratic unstable at step " << i;
    for (int j = 0; j < m->nv; j++) {
      ASSERT_LT(mju_abs(d->qvel[j]), 1000.0)
          << "Velocity exploded at step " << i;
    }
  }
}

// Test quadratic with anisotropic cells (like what mesh bounding box creates)
TEST_F(CoreConstraintTest, QuadraticAnisotropicStrain) {
  static constexpr char xml[] = R"(
  <mujoco>
  <option integrator="discrete" solver="CG" tolerance="1e-6"/>
  <size memory="50M"/>
  <worldbody>
    <geom type="plane" size="10 10 1"/>
    <body name="parent">
      <flexcomp name="test" type="grid" count="3 3 3"
                spacing=".1 .05 .08" radius="0.001"
                pos="0 0 .5" dof="quadratic" mass="1" dim="3">
        <contact selfcollide="none"/>
        <edge equality="strain"/>
      </flexcomp>
    </body>
  </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());
  EXPECT_GT(d->ne, 0) << "Expected strain constraints";

  // Run for 200 steps with gravity + contact
  for (int i = 0; i < 200; i++) {
    mj_step(m.get(), d.get());
    ASSERT_FALSE(mju_isBad(d->qpos[0]))
        << "Anisotropic quadratic unstable at step " << i;
    for (int j = 0; j < m->nv; j++) {
      ASSERT_LT(mju_abs(d->qvel[j]), 1000.0)
          << "Velocity exploded at step " << i << ", qvel[" << j
          << "]=" << d->qvel[j];
    }
  }
}

TEST_F(CoreConstraintTest, ContactSharedDofJacobian) {
  constexpr char xml[] = R"(
  <mujoco>
    <option jacobian="sparse"/>
    <worldbody>
      <body pos="0 0 0.5">
        <joint type="slide" axis="0 0 1"/>
        <geom size="0.01"/>
        <body pos="0 0.04 0">
          <joint type="slide" axis="0 1 0"/>
          <geom type="sphere" size="0.05" condim="1"/>
        </body>
        <body pos="0 -0.04 0">
          <joint type="slide" axis="0 1 0"/>
          <geom type="sphere" size="0.05" condim="1"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->nv, 3);
  ASSERT_TRUE(mj_isSparse(model.get()));
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());

  ASSERT_EQ(data->ncon, 1);
  ASSERT_GE(data->nefc, 1);

  EXPECT_EQ(data->efc_J_rownnz[0], 2);
}

// Tendon friction and limit constraints skip sleeping trees.
TEST_F(CoreConstraintTest, SleepingTendonFrictionAndLimit) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option>
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <site name="s0" pos="0 0 0"/>
      <site name="s0_b" pos="2 0 0"/>
      <body name="body1" pos="0 0 0.2" sleep="init">
        <joint name="jnt1" type="slide" axis="0 0 1"/>
        <geom size=".1" contype="0" conaffinity="0"/>
        <site name="s1" pos="0 0 0"/>
      </body>
      <body name="body2" pos="2 0 0.2">
        <joint name="jnt2" type="slide" axis="0 0 1"/>
        <geom size=".1" contype="0" conaffinity="0"/>
        <site name="s2" pos="0 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="ten_friction" frictionloss="1">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <spatial name="ten_limit" range="0.5 1.0">
        <site site="s0"/>
        <site site="s1"/>
      </spatial>
      <spatial name="ten_awake_friction" frictionloss="1">
        <site site="s0_b"/>
        <site site="s2"/>
      </spatial>
      <spatial name="ten_awake_limit" range="0.5 1.0">
        <site site="s0_b"/>
        <site site="s2"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;

  for (mjtJacobian jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    model->opt.jacobian = jac;
    MjDataPtr data = MakeData(model);

    ASSERT_EQ(model->ntree, 2);
    ASSERT_EQ(data->ntree_awake, 1);
    ASSERT_EQ(data->tree_awake[0], 0);
    ASSERT_EQ(data->tree_awake[1], 1);

    mj_forward(model.get(), data.get());

    // Sleeping tendons skip friction and limit; awake tendons instantiate both.
    EXPECT_EQ(data->nf, 1);
    EXPECT_EQ(data->nl, 1);
    EXPECT_EQ(data->tendon_efcadr[0], -1);
    EXPECT_EQ(data->tendon_efcadr[1], -1);
    EXPECT_GE(data->tendon_efcadr[2], 0);
    EXPECT_GE(data->tendon_efcadr[3], 0);
  }
}

static const char* const kJdotvConnect2dPath =
    "engine/testdata/core_constraint/jdotv_connect_2d.xml";
static const char* const kJdotvConnect3dPath =
    "engine/testdata/core_constraint/jdotv_connect_3d.xml";
static const char* const kJdotvWeld3dPath =
    "engine/testdata/core_constraint/jdotv_weld_3d.xml";

// validate mj_Jdotv against finite-differenced constraint Jacobian
TEST_F(CoreConstraintTest, JdotvFiniteDifference) {
  for (const char* path :
       {kJdotvConnect2dPath, kJdotvConnect3dPath, kJdotvWeld3dPath}) {
    const std::string xml_path = GetTestDataFilePath(path);
    char err[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, err, sizeof(err));
    ASSERT_THAT(m, NotNull()) << err << " for " << path;
    int nv = m->nv;
    mjData* d = mj_makeData(m);

    // simulate for 1 second to accumulate velocity
    while (d->time < 1.0) {
      mj_step(m, d);
    }

    // forward to populate constraints
    mj_forward(m, d);
    ASSERT_GT(d->ne, 0) << "no equality constraints for " << path;
    int ne = d->ne;

    // get dense J_0 (ne x nv)
    std::vector<mjtNum> J0(ne * nv);
    if (mj_isSparse(m)) {
      mju_sparse2dense(J0.data(), d->efc_J, ne, nv, d->efc_J_rownnz,
                       d->efc_J_rowadr, d->efc_J_colind);
    } else {
      mju_copy(J0.data(), d->efc_J, ne * nv);
    }

    // compute mj_Jdotv at current state
    std::vector<mjtNum> jdv(ne, 0);
    mj_Jdotv(m, d, jdv.data());

    // save qpos and qvel
    std::vector<mjtNum> qpos0(m->nq), qvel0(nv);
    mju_copy(qpos0.data(), d->qpos, m->nq);
    mju_copy(qvel0.data(), d->qvel, nv);

    // integrate qpos forward by h using qvel
    const mjtNum h = MjTol(1e-7, 5e-4);
    mj_integratePos(m, d->qpos, d->qvel, h);
    mj_forward(m, d);

    // get dense J_h (ne x nv)
    ASSERT_EQ(d->ne, ne) << "constraint count changed after integration";
    std::vector<mjtNum> Jh(ne * nv);
    if (mj_isSparse(m)) {
      mju_sparse2dense(Jh.data(), d->efc_J, ne, nv, d->efc_J_rownnz,
                       d->efc_J_rowadr, d->efc_J_colind);
    } else {
      mju_copy(Jh.data(), d->efc_J, ne * nv);
    }

    // FD: Jdotv_fd[i] = -sum_j (Jh[i,j] - J0[i,j]) / h * qvel[j]
    // (negated because mj_Jdotv subtracts)
    std::vector<mjtNum> jdv_fd(ne, 0);
    for (int i = 0; i < ne; i++) {
      for (int j = 0; j < nv; j++) {
        jdv_fd[i] -= (Jh[i * nv + j] - J0[i * nv + j]) / h * qvel0[j];
      }
    }

    // compare
    EXPECT_THAT(AsVector(jdv.data(), ne),
                Pointwise(MjNear(1e-4, 1e-2), AsVector(jdv_fd.data(), ne)))
        << "Jdotv FD mismatch for " << path;

    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// Test 2: forward-inverse identity preserved with Jdot*v correction
TEST_F(CoreConstraintTest, JdotvFwdInvIdentity) {
  for (const char* path :
       {kJdotvConnect2dPath, kJdotvConnect3dPath, kJdotvWeld3dPath}) {
    const std::string xml_path = GetTestDataFilePath(path);
    char err[1024];
    mjModel* m = mj_loadXML(xml_path.c_str(), nullptr, err, sizeof(err));
    ASSERT_THAT(m, NotNull()) << err;
    mjData* d = mj_makeData(m);

    // give initial velocity
    for (int i = 0; i < m->nv; i++) d->qvel[i] = 0.5 * (i + 1);

    // forward (with correction ON by default)
    mj_forward(m, d);
    mj_compareFwdInv(m, d);
    mjtNum fwdinv = d->solver_fwdinv[0];

    mjtNum epsilon = MjTol(1e-10, 1e-2);
    EXPECT_LT(fwdinv, epsilon)
        << "fwdinv broken for " << path << " (fwdinv=" << fwdinv << ")";

    mj_deleteData(d);
    mj_deleteModel(m);
  }
}

// discrete Jdot*v uses the chord-consistent midpoint factor -(1 + 1/f)/2 for
// connect and weld rows, keeps jdv == 0 and non-equality rows unchanged, avoids
// fp32 cancellation at stiff solref, and preserves forward-inverse consistency
TEST_F(CoreConstraintTest, JdotvDiscreteMidpointFactor) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.02" integrator="discrete">
      <flag contact="disable"/>
    </option>
    <worldbody>
      <body name="b1" pos="0 0 1">
        <freejoint/>
        <geom type="box" size="0.1 0.15 0.2" mass="1.2"/>
      </body>
      <body name="b2" pos="0.4 0.1 1">
        <joint type="ball"/>
        <geom type="box" size="0.12 0.08 0.15" mass="0.8"/>
      </body>
      <body name="b3" pos="2 0 1">
        <joint name="j1" axis="0 1 0" frictionloss="0.5"/>
        <geom size="0.1" pos="0.2 0 0" mass="0.5"/>
      </body>
      <body name="b4" pos="3 0 1">
        <joint name="j2" axis="0 1 0"/>
        <geom size="0.1" pos="0.2 0 0" mass="0.5"/>
      </body>
    </worldbody>
    <equality>
      <joint joint1="j1" joint2="j2"/>
      <connect body1="b1" body2="b2" anchor="0.2 0.05 -0.1"/>
      <weld body1="b1" body2="b2" anchor="0.2 0.05 -0.1" torquescale="0.7"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);
  MjDataPtr d_inv = MakeData(m);

  // small position offset and asymmetric 3D angular velocities (nq != nv)
  const std::vector<mjtNum> qvel0 = {
      static_cast<mjtNum>(0.05), static_cast<mjtNum>(-0.04),
      static_cast<mjtNum>(0.03), static_cast<mjtNum>(2.0),
      static_cast<mjtNum>(-1.5), static_cast<mjtNum>(3.0),
      static_cast<mjtNum>(-1.0), static_cast<mjtNum>(2.5),
      static_cast<mjtNum>(-2.0), static_cast<mjtNum>(0.7),
      static_cast<mjtNum>(-0.3),
  };
  ASSERT_EQ(m->nv, static_cast<int>(qvel0.size()));
  ASSERT_NE(m->nq, m->nv);

  auto set_state = [&](mjData* data, mjtNum vel_scale) {
    mj_resetData(m.get(), data);
    data->qpos[0] += static_cast<mjtNum>(1e-4);
    data->qpos[1] -= static_cast<mjtNum>(2e-4);
    // slightly tilt b2 so weld rotational error is nonzero
    mjtNum axis[3] = {1, -1, 1};
    mju_normalize3(axis);
    mju_axisAngle2Quat(data->qpos + 7, axis, static_cast<mjtNum>(2e-3));
    data->qpos[11] = static_cast<mjtNum>(0.03);
    data->qpos[12] = static_cast<mjtNum>(-0.01);
    mju_scl(data->qvel, qvel0.data(), vel_scale, m->nv);
  };

  // reference -Jdot*v from the even-in-v part of Euler efc_aref (independent of
  // the discrete branch; Jdot*v is quadratic in qvel, spring-damper is affine)
  m->opt.integrator = mjINT_EULER;
  for (int e = 0; e < m->neq; e++) {
    m->eq_solref[2 * e] = static_cast<mjtNum>(0.5);
    m->eq_solref[2 * e + 1] = 1;
  }
  auto eval_aref = [&](mjtNum vel_scale) {
    set_state(d.get(), vel_scale);
    mj_forward(m.get(), d.get());
    return std::vector<mjtNum>(d->efc_aref, d->efc_aref + d->nefc);
  };
  const std::vector<mjtNum> euler_0 = eval_aref(0);
  const std::vector<mjtNum> euler_p = eval_aref(1);
  const std::vector<mjtNum> euler_m = eval_aref(-1);
  ASSERT_EQ(d->ne, 10);    // 1 joint + 3 connect + 6 weld
  ASSERT_EQ(d->nefc, 11);  // + 1 frictionloss
  std::vector<double> neg_jdv(d->nefc, 0);
  for (int i = 0; i < d->nefc; i++) {
    neg_jdv[i] = 0.5 * (euler_p[i] + euler_m[i]) - euler_0[i];
  }
  // confirm connect, weld translational, and weld rotational Jdot*v are active
  EXPECT_GT(std::abs(neg_jdv[1]) + std::abs(neg_jdv[2]) + std::abs(neg_jdv[3]),
            1.0);
  EXPECT_GT(std::abs(neg_jdv[4]) + std::abs(neg_jdv[5]) + std::abs(neg_jdv[6]),
            1.0);
  EXPECT_GT(std::abs(neg_jdv[7]) + std::abs(neg_jdv[8]) + std::abs(neg_jdv[9]),
            1.0);
  EXPECT_NEAR(neg_jdv[0], 0, MjTol(4e-15, 2e-6));
  EXPECT_EQ(neg_jdv[10], 0);

  // soft (f ~ 1.08), moderate (f ~ 4.3), and very stiff (f ~ 3.8e11; at
  // tc = 1e-9, |aref0| ~ 1e13 >> |Jdot*v| so saved - efc_aref cancels in fp32)
  m->opt.integrator = mjINT_DISCRETE;
  const double h = m->opt.timestep;
  for (mjtJacobian jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jac;
    for (double tc : {0.5, 0.02, 1e-9}) {
      for (int e = 0; e < m->neq; e++) {
        m->eq_solref[2 * e] = static_cast<mjtNum>(tc);
        m->eq_solref[2 * e + 1] = 1;
      }
      const std::vector<mjtNum> aref_0 = eval_aref(0);
      const std::vector<mjtNum> aref_m = eval_aref(-1);
      const std::vector<mjtNum> aref_p = eval_aref(1);
      ASSERT_EQ(d->ne, 10);
      ASSERT_EQ(d->nefc, 11);

      for (int i = 0; i < d->nefc; i++) {
        const mjtNum* kbip = d->efc_KBIP + 4 * i;
        const double f = 1.0 + h * kbip[1] + h * h * kbip[0] * kbip[2];
        ASSERT_TRUE(std::isfinite(aref_p[i])) << "tc=" << tc << " row=" << i;
        if (i == 0 || i == 10) {
          // jdv == 0 equality row and non-equality frictionloss row
          const mjtNum aref0 =
              -kbip[1] * d->efc_vel[i] - kbip[0] * kbip[2] *
                                             (d->efc_pos[i] - d->efc_margin[i] +
                                              m->opt.timestep * d->efc_vel[i]);
          const mjtNum fm =
              1 + m->opt.timestep * kbip[1] +
              m->opt.timestep * m->opt.timestep * kbip[0] * kbip[2];
          EXPECT_MJTNUM_EQ(aref_p[i], aref0 / fm)
              << "jac=" << jac << " tc=" << tc << " row=" << i;
          continue;
        }
        const double even = 0.5 * (aref_p[i] + aref_m[i]) - aref_0[i];
        const double expected = 0.5 * (1.0 + 1.0 / f) * neg_jdv[i];
        EXPECT_NEAR(even, expected, MjTol(2e-13, 4e-5))
            << "jac=" << jac << " tc=" << tc << " row=" << i;
        if (std::abs(neg_jdv[i]) > 0.5) {
          // distinguish from old -1/f (at moderate/stiff f) and bare -0.5
          // (at soft/moderate f)
          if (tc <= 0.02) {
            EXPECT_LT(std::abs(even - expected),
                      0.01 * std::abs(even - neg_jdv[i] / f));
          }
          if (tc >= 0.02) {
            EXPECT_LT(std::abs(even - expected),
                      0.01 * std::abs(even - 0.5 * neg_jdv[i]));
          }
        }
      }

      // inverse dynamics uses the same discrete efc_aref and matches forward
      set_state(d_inv.get(), 1);
      mju_copy(d_inv->qacc, d->qacc, m->nv);
      mj_inverse(m.get(), d_inv.get());
      for (int i = 0; i < d->nefc; i++) {
        EXPECT_MJTNUM_EQ(d_inv->efc_aref[i], d->efc_aref[i])
            << "jac=" << jac << " tc=" << tc << " row=" << i;
      }
      if (tc >= 0.02) {
        mj_compareFwdInv(m.get(), d.get());
        EXPECT_LT(d->solver_fwdinv[0], MjTol(2e-11, 1e-2))
            << "jac=" << jac << " tc=" << tc;
        EXPECT_LT(d->solver_fwdinv[1], MjTol(5e-11, 1e-2))
            << "jac=" << jac << " tc=" << tc;
      }
    }
  }
}

// 2D rotating body pinned at the origin: verifies no fp32 overflow/cancellation
// at extreme stiffness, O(h^4) single-step radial chord closure, and the
// discrete midpoint row equation at moderate f
TEST_F(CoreConstraintTest, JdotvDiscreteCircleChordAndStiff) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.02" integrator="discrete" gravity="0 0 0">
      <flag contact="disable"/>
    </option>
    <worldbody>
      <body name="rod" pos="1 0 0">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.2 0.2 0.2"/>
      </body>
    </worldbody>
    <equality>
      <connect body1="rod" anchor="-1 0 0" solref="1e-6 1"
               solimp="0.9999 0.9999 0.001"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  // extreme direct-format damping: f ~ 1e36, Jdot*v = (1600, 0, 0), so
  // 0.5 * (f - 1) * Jdot*v > FLT_MAX would overflow in fp32
  {
    m->opt.timestep = static_cast<mjtNum>(0.1);
    m->eq_solref[0] = 0;
    m->eq_solref[1] = static_cast<mjtNum>(-1e37);
    m->eq_solimp[0] = m->eq_solimp[1] = static_cast<mjtNum>(0.95);
    mj_resetData(m.get(), d.get());
    const mjtNum w = 40;
    d->qvel[1] = w;
    d->qvel[2] = w;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->ne, 3);
    ASSERT_EQ(d->efc_pos[0], 0);
    ASSERT_EQ(d->efc_vel[0], 0);
    ASSERT_EQ(d->efc_vel[1], 0);
    ASSERT_TRUE(std::isfinite(d->efc_aref[0]));
    EXPECT_MJTNUM_EQ(d->efc_aref[0], -w * w / 2);
  }

  // stiff standard solref with small radial offset: |aref0| ~ 1e11 >> Jdot*v=4,
  // while aref0/f ~ -1 and midpoint Jdot*v term is -2 (total ~ -3, not -1)
  {
    m->opt.timestep = static_cast<mjtNum>(0.01);
    m->eq_solref[0] = static_cast<mjtNum>(1e-9);
    m->eq_solref[1] = 1;
    m->eq_solimp[0] = m->eq_solimp[1] = static_cast<mjtNum>(0.95);
    mj_resetData(m.get(), d.get());
    const mjtNum w = 2;
    d->qpos[0] = static_cast<mjtNum>(1e-4);
    d->qvel[1] = w;
    d->qvel[2] = w;
    mj_forward(m.get(), d.get());
    const mjtNum* kbip = d->efc_KBIP;
    const double h = m->opt.timestep;
    const double f = 1.0 + h * kbip[1] + h * h * kbip[0] * kbip[2];
    const double expected =
        -static_cast<double>(kbip[0]) * kbip[2] * d->efc_pos[0] / f -
        0.5 * (1.0 + 1.0 / f) * w * w;
    EXPECT_NEAR(d->efc_aref[0], expected, MjTol(4e-15, 1e-6));
    EXPECT_LT(d->efc_aref[0], -2.9);
  }

  // stiff 1-step radial curvature gap: p_x^+ = 1 - 0.5*(h*w)^2 - cos(h*w) =
  // O(h^4), instead of 0.5*(h*w)^2 = O(h^2) for -1/f (or -1)
  auto radial_gap = [&](mjtNum h, mjtNum w) {
    m->opt.timestep = h;
    m->eq_solref[0] = static_cast<mjtNum>(1e-6);
    m->eq_solref[1] = 1;
    m->eq_solimp[0] = m->eq_solimp[1] = static_cast<mjtNum>(0.9999);
    mj_resetData(m.get(), d.get());
    d->qvel[1] = w;
    d->qvel[2] = w;
    mj_step(m.get(), d.get());
    mj_fwdPosition(m.get(), d.get());
    return std::abs(static_cast<double>(d->efc_pos[0]));
  };
  const mjtNum w = 2;
  const double gap_coarse = radial_gap(static_cast<mjtNum>(0.1), w);
  const double gap_fine = radial_gap(static_cast<mjtNum>(0.05), w);
  const double old_gap_fine = 0.5 * (0.05 * w) * (0.05 * w);  // 5e-3
  EXPECT_LT(gap_fine, 1e-2 * old_gap_fine);
  EXPECT_GT(gap_coarse / gap_fine, 10.0);

  // moderate f: verify the discrete chord-consistent row law directly against
  // the actual post-step anchor position p_x^+ (both -1/f and bare -0.5 fail
  // this identity by O(1): ~6 and ~2 respectively)
  {
    const mjtNum h = static_cast<mjtNum>(0.02);
    m->opt.timestep = h;
    m->eq_solref[0] = static_cast<mjtNum>(0.02);
    m->eq_solref[1] = 1;
    m->eq_solimp[0] = m->eq_solimp[1] = static_cast<mjtNum>(0.9);
    mj_resetData(m.get(), d.get());
    d->qvel[1] = w;
    d->qvel[2] = w;
    mj_forward(m.get(), d.get());
    const double K = d->efc_KBIP[0];
    const double B = d->efc_KBIP[1];
    const double imp = d->efc_KBIP[2];
    const double f = 1.0 + h * B + h * h * K * imp;
    const double R0 = f * d->efc_R[0];  // unclamped at imp = 0.9, f ~ 4.3
    const double lhs = R0 * d->efc_force[0];
    const double ax = d->qacc[0];
    const double jdv_x = w * w;
    mj_step(m.get(), d.get());
    mj_fwdPosition(m.get(), d.get());
    const double px_plus = d->efc_pos[0];
    const double rhs = -(ax + jdv_x) - B * (px_plus / h) - K * imp * px_plus;
    // remaining error is the O(h^2) cos(h*w) quartic tail
    const double tail = (f - 1.0) * jdv_x * (h * w) * (h * w) / 24.0;
    EXPECT_NEAR(lhs - rhs, -tail, MjTol(5e-7, 3e-3));
    EXPECT_LT(std::abs(lhs - rhs), 0.01);
  }
}

// --------------------------- strain constraint rotated parent ----------------

struct StrainConstraintTestCase {
  std::string test_name;
  std::string body_pos;
  std::string body_quat;
  std::string flex_spacing;
  std::string flex_xyaxes;
};

class StrainConstraintRotatedTest
    : public CoreConstraintTest,
      public ::testing::WithParamInterface<StrainConstraintTestCase> {};

TEST_P(StrainConstraintRotatedTest, ResidualIsZero) {
  auto param = GetParam();
  std::string xml = R"(
  <mujoco>
  <option integrator="discrete" jacobian="dense" gravity="0 0 0"/>
  <worldbody>
    <body name="parent" )";

  if (!param.body_pos.empty()) {
    xml += "pos=\"" + param.body_pos + "\" ";
  }
  if (!param.body_quat.empty()) {
    xml += "quat=\"" + param.body_quat + "\" ";
  }
  xml += R"(>
      <flexcomp name="test" type="box" )";

  if (!param.flex_spacing.empty()) {
    xml += "spacing=\"" + param.flex_spacing + "\" ";
  }
  if (!param.flex_xyaxes.empty()) {
    xml += "xyaxes=\"" + param.flex_xyaxes + "\" ";
  }

  xml += R"(radius="0.001"
                pos="0 0 0" dof="trilinear" mass="1" dim="3">
        <contact selfcollide="none"/>
        <edge equality="strain"/>
      </flexcomp>
    </body>
  </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml.c_str(), error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());

  // Check we have strain constraints
  EXPECT_GT(d->ne, 0) << "Expected strain constraints";

  // The critical check: constraint residuals must be ~0 at the initial
  // (undeformed) configuration, even though the body is rotated.
  mjtNum max_pos = 0;
  for (int i = 0; i < d->ne; i++) {
    max_pos = mju_max(max_pos, mju_abs(d->efc_pos[i]));
  }
  EXPECT_LT(max_pos, MjTol(1e-6, 1e-5))
      << "Strain constraint residual should be ~0"
      << " (max_pos=" << max_pos << ")";

  // Verify stability
  for (int i = 0; i < 200; i++) {
    mj_step(m.get(), d.get());
    ASSERT_FALSE(mju_isBad(d->qpos[0])) << "Simulation unstable at step " << i;
    for (int j = 0; j < m->nv; j++) {
      ASSERT_LT(mju_abs(d->qvel[j]), 1000.0)
          << "Velocity exploded at step " << i << ", qvel[" << j
          << "]=" << d->qvel[j];
    }
  }
}

// clang-format off
INSTANTIATE_TEST_SUITE_P(
  StrainConstraintRotatedTests, StrainConstraintRotatedTest,
  testing::ValuesIn<StrainConstraintTestCase>({
      // Test strain constraint with a rotated parent body.
      // The flexcomp is placed inside a parent body that has a non-identity
      // initial rotation. This reproduces the "grocery scene" bug where the
      // stiffness matrix eigenvectors and reference positions were computed
      // in world frame instead of the unrotated local frame, causing
      // spurious constraint forces.
      {
          "RotatedParent",
          "1 2 3",
          "0.707107 0 0.707107 0",
          ".1 .1 .1",
          ""
      },
      // Same test with an anisotropic box (different spacing per axis) and
      // arbitrary rotation (combined 45-deg Y + 30-deg X).
      {
          "RotatedParentAnisotropic",
          "0.5 -1 2",
          "0.8924 0.2392 0.3696 -0.0990",
          ".15 .08 .05",
          ""
      },
      // Test strain constraint with flexcomp-level xyaxes rotation.
      // This is the "grocery scene" pattern where the flexcomp grid itself is
      // rotated via xyaxes="0 1 0 0 0 1" (X->Y, Y->Z).
      {
          "FlexcompXyaxes",
          "",
          "",
          ".1 .02 .1",
          "0 1 0 0 0 1"
      },
      // Test combining parent body rotation with flexcomp xyaxes rotation.
      // The total rotation is the composition of both.
      {
          "RotatedParentPlusXyaxes",
          "1 2 3",
          "0.707107 0 0.707107 0",
          ".15 .08 .05",
          "0 1 0 0 0 1"
      }
  }),
  [](const testing::TestParamInfo<
      StrainConstraintRotatedTest::ParamType>& info) {
    return info.param.test_name;
  }
);
// clang-format on

TEST_F(CoreConstraintTest, ShellModeContactJacobian) {
  constexpr char xml[] = R"(
  <mujoco>
    <option jacobian="dense"/>
    <worldbody>
      <flexcomp name="flex" type="grid" count="3 3 3" spacing=".1 .1 .1" dim="3" dof="trilinear">
        <elasticity elastic2d="stretch" thickness="0.01"/>
        <contact selfcollide="none"/>
      </flexcomp>
      <geom type="plane" size="1 1 1" pos="0 0 -1"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mj_forward(model.get(), data.get());

  // find central vertex index (13 for 3x3x3 grid)
  int central_idx = 13;

  // verify it is interior
  int nx = 3, ny = 3, nz = 3;
  int k = central_idx / (nx * ny);
  int rest = central_idx % (nx * ny);
  int j = rest / nx;
  int i = rest % nx;
  ASSERT_TRUE(i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 &&
              k < nz - 1);

  // create manual contact with central vertex
  mjContact con;
  memset(&con, 0, sizeof(mjContact));
  con.flex[0] = -1;
  con.flex[1] = -1;
  con.vert[0] = -1;
  con.vert[1] = -1;
  con.geom[0] = model->ngeom - 1;  // plane geom
  con.geom[1] = -1;  // must be -1 to trigger flex branch in mj_contactJacobian
  con.flex[1] = 0;
  con.vert[1] = central_idx;
  con.dim = 1;
  mju_copy3(con.pos, data->flexvert_xpos + 3 * central_idx);
  con.frame[0] = 0;
  con.frame[1] = 0;
  con.frame[2] = 1;  // normal

  // buffer for Jacobian
  std::vector<mjtNum> jacdif(3 * model->nv, 0.0);

  mj_contactJacobian(model.get(), data.get(), &con, 1, jacdif.data(), nullptr,
                     nullptr, nullptr, nullptr, nullptr, nullptr);

  // check that boundary nodes have non-zero entries, and central node has zero

  bool boundary_has_dof = false;
  bool interior_has_dof = false;

  for (int n = 0; n < model->flex_nodenum[0]; n++) {
    int b = model->flex_nodebodyid[model->flex_nodeadr[0] + n];
    int dofadr = model->body_dofadr[b];
    int dofnum = model->body_dofnum[b];

    bool has_jac = false;
    if (dofadr >= 0) {
      for (int d = 0; d < dofnum; d++) {
        if (mju_abs(jacdif[dofadr + d]) > 1e-6) {
          has_jac = true;
        }
      }
    }

    int kn = n / (nx * ny);
    int restn = n % (nx * ny);
    int jn = restn / nx;
    int in = restn % nx;
    bool is_interior = (in > 0 && in < nx - 1 && jn > 0 && jn < ny - 1 &&
                        kn > 0 && kn < nz - 1);

    if (is_interior) {
      if (has_jac) interior_has_dof = true;
    } else {
      if (has_jac) boundary_has_dof = true;
    }
  }

  EXPECT_TRUE(boundary_has_dof)
      << "Boundary nodes should receive contact force";
  EXPECT_FALSE(interior_has_dof)
      << "Interior nodes should not receive contact force";
}

// flex element contact Jacobian interpolates the closest point on the element
TEST_F(CoreConstraintTest, FlexElementContactJacobianBarycentric) {
  constexpr char xml[] = R"(
  <mujoco>
    <option jacobian="dense">
      <flag contact="disable" gravity="disable"/>
    </option>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 .1" pos="0 0 -1"/>
      <flexcomp name="seg" type="direct" dim="1" radius=".01"
                point="0 0 0  1 0 0" element="0 1"/>
      <flexcomp name="tri" type="direct" dim="2" radius=".01"
                point="0 0 0  1 0 0  0 1 0" element="0 1 2"/>
      <flexcomp name="tet" type="direct" dim="3" radius=".01"
                point="0 0 0  1 0 0  0 1 0  0 0 1" element="0 1 2 3"/>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  ASSERT_EQ(model->nflex, 3);
  int floor_id = mj_name2id(model.get(), mjOBJ_GEOM, "floor");
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  int nv = model->nv;

  struct TestCase {
    int flex;           // flex id: 0 segment, 1 triangle, 2 tetrahedron
    int vert;           // excluded vertex of the same flex, or -1
    mjtNum pos[3];      // contact position
    mjtNum closest[3];  // expected closest point on the element or fragment
  };
  const TestCase cases[] = {
      // segment: interior, beyond endpoint
      {0, -1, {.3, .2, 0}, {.3, 0, 0}},
      {0, -1, {1.5, 0, 0}, {1, 0, 0}},

      // triangle: above interior, vertex region, edge region
      {1, -1, {.25, .25, .1}, {.25, .25, 0}},
      {1, -1, {-.5, -.5, 0}, {0, 0, 0}},
      {1, -1, {.5, -.2, .1}, {.5, 0, 0}},

      // tetrahedron: interior, below bottom face, outside slanted face
      {2, -1, {.1, .2, .3}, {.1, .2, .3}},
      {2, -1, {.2, .3, -.05}, {.2, .3, 0}},
      {2, -1, {.5, .5, .5}, {1.0 / 3, 1.0 / 3, 1.0 / 3}},

      // tetrahedron without vertex (0, 0, 1): closest point on bottom face
      {2, 3, {.2, .3, .4}, {.2, .3, 0}},
  };

  for (const TestCase& c : cases) {
    SCOPED_TRACE(testing::Message()
                 << "flex " << c.flex << ", pos (" << c.pos[0] << ", "
                 << c.pos[1] << ", " << c.pos[2] << ")");

    // contact of the floor or a flex vertex (side 0) with element 0 (side 1)
    mjContact con = {};
    con.geom[0] = c.vert >= 0 ? -1 : floor_id;
    con.geom[1] = -1;
    con.flex[0] = c.vert >= 0 ? c.flex : -1;
    con.vert[0] = c.vert;
    con.elem[0] = -1;
    con.flex[1] = c.flex;
    con.vert[1] = -1;
    con.elem[1] = 0;
    mju_copy3(con.pos, c.pos);

    std::vector<mjtNum> jacdif(3 * nv, 0);
    mj_contactJacobian(model.get(), data.get(), &con, 1, jacdif.data(), nullptr,
                       nullptr, nullptr, nullptr, nullptr, nullptr);

    // vertex weights are the x-row entries of the vertex x-slider dofs
    int vertadr = model->flex_vertadr[c.flex];
    mjtNum sum = 0;
    mjtNum point[3] = {0, 0, 0};
    for (int v = 0; v < model->flex_vertnum[c.flex]; v++) {
      int dofadr = model->body_dofadr[model->flex_vertbodyid[vertadr + v]];
      mjtNum weight = jacdif[dofadr];

      // excluded vertex is side 0 only
      if (v == c.vert) {
        EXPECT_EQ(weight, -1) << "excluded vertex " << v;
        continue;
      }
      EXPECT_GE(weight, 0) << "vertex " << v;
      sum += weight;
      mju_addToScl3(point, data->flexvert_xpos + 3 * (vertadr + v), weight);
    }

    // weights are a partition of unity which interpolates the closest point
    EXPECT_THAT(sum, MjNear(1, 1e-12, 1e-6));
    EXPECT_THAT(point, Pointwise(MjNear(1e-12, 1e-6), c.closest));
  }
}

// ------------------------------- adhesion ------------------------------------

static const char* kAdhereCeiling = R"(
<mujoco>
  <worldbody>
    <geom type="box" size=".2 .2 .02" pos="0 0 1" gap=".05" adhesion="20"/>
    <body pos="0 0 .93">
      <freejoint/>
      <geom type="box" size=".1 .1 .05" mass="1"/>
    </body>
  </worldbody>
</mujoco>
)";

// a box sticks to an adhesive ceiling, holds up to ncon*delta, then detaches
TEST_F(CoreConstraintTest, AdhesionPulloff) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kAdhereCeiling, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // hangs at rest
  while (data->time < 2) {
    mj_step(model.get(), data.get());
  }
  ASSERT_EQ(data->ncon, 4);
  EXPECT_GT(data->qpos[2], 0.9);

  // holds a load below 4*delta - mg
  data->xfrc_applied[6 * 1 + 2] = -60;
  while (data->time < 4) {
    mj_step(model.get(), data.get());
  }
  EXPECT_GT(data->qpos[2], 0.9);

  // detaches above 4*delta
  data->xfrc_applied[6 * 1 + 2] = -85;
  while (data->time < 5) {
    mj_step(model.get(), data.get());
  }
  EXPECT_LT(data->qpos[2], 0.5);
}

// under tension the box hangs at positive separation which grows with load
TEST_F(CoreConstraintTest, AdhesionTether) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(kAdhereCeiling, error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  mjtNum dist[2];
  for (int k = 0; k < 2; k++) {
    data->xfrc_applied[6 * 1 + 2] = k ? -50 : 0;
    mjtNum tend = data->time + 3;
    while (data->time < tend) {
      mj_step(model.get(), data.get());
    }
    ASSERT_GT(data->ncon, 0);
    dist[k] = data->contact[0].dist;
  }
  EXPECT_GT(dist[0], 0);        // hanging in tension at positive separation
  EXPECT_GT(dist[1], dist[0]);  // separation grows with load
}

// a box released inside the adhesion band is captured into steady contact
TEST_F(CoreConstraintTest, AdhesionCapture) {
  std::string xml = kAdhereCeiling;
  size_t pos = xml.find("0 0 .93");
  xml.replace(pos, 7, "0 0 .89");
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model.get(), NotNull()) << error;
  MjDataPtr data = MakeData(model);

  while (data->time < 3) {
    mj_step(model.get(), data.get());
  }
  mjtNum zmin = 10, zmax = -10;
  while (data->time < 4) {
    mj_step(model.get(), data.get());
    zmin = mju_min(zmin, data->qpos[2]);
    zmax = mju_max(zmax, data->qpos[2]);
  }
  EXPECT_GT(zmax, 0.928);        // captured up to the ceiling
  EXPECT_LT(zmax - zmin, 1e-4);  // and steady
}

// resting penetration is independent of adhesion (the R*delta correction)
TEST_F(CoreConstraintTest, AdhesionRestingPenetration) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="2 2 .1" adhesion="ADH"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  mjtNum depth[2];
  for (int k = 0; k < 2; k++) {
    std::string xml2 = xml;
    size_t pos = xml2.find("ADH");
    xml2.replace(pos, 3, k ? "50" : "0");
    MjModelPtr model = LoadModelFromString(xml2.c_str(), error, sizeof(error));
    ASSERT_THAT(model.get(), testing::NotNull()) << error;
    MjDataPtr data = MakeData(model);
    while (data->time < 3) {
      mj_step(model.get(), data.get());
    }
    ASSERT_GT(data->ncon, 0);
    depth[k] = -data->contact[0].dist;

    // net reported force sums to the weight
    if (k) {
      mjtNum total = 0, f[6];
      for (int i = 0; i < data->ncon; i++) {
        mj_contactForce(model.get(), data.get(), i, f);
        total += f[0];
      }
      EXPECT_NEAR(total, 9.81, 1e-2);
    }
  }
  EXPECT_NEAR(depth[0], depth[1], MjTol(1e-9, 1e-6));
}

// adhesion combines by sum, with pair override
TEST_F(CoreConstraintTest, AdhesionCombination) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 .1" adhesion="10"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom name="box" type="box" size=".1 .1 .1" mass="1" adhesion="5"/>
      </body>
    </worldbody>
    <contact>
      <pair geom1="floor" geom2="box" adhesion="7"/>
    </contact>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GT(data->ncon, 0);

  // explicit pair overrides: 7, not 10+5
  EXPECT_EQ(data->contact[0].adhesion, 7);
}

TEST_F(CoreConstraintTest, AdhesionPriority) {
  constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="2 2 .1" adhesion="10" priority="1"/>
      <body pos="0 0 .1">
        <freejoint/>
        <geom name="box" type="box" size=".1 .1 .1" mass="1" adhesion="5"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(model.get(), testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);
  mj_forward(model.get(), data.get());
  ASSERT_GT(data->ncon, 0);

  // higher-priority geom wins: 10, not 10+5
  EXPECT_EQ(data->contact[0].adhesion, 10);
}

// Verify that the rotational Jacobian from mj_jacSum in the sparse path matches
// the dense path. This is a regression test for the bug where the sparse path
// wrote rotational rows at offset 3*NV inside a packed buffer, but the caller
// expected them at offset 3*nv.
TEST_F(CoreConstraintTest, SparseRotationalJacobianMatchesDense) {
  // XML template with a %s placeholder for the jacobian type
  constexpr char xml_template[] = R"(
  <mujoco>
    <option jacobian="%s"/>
    <worldbody>
      <body name="parent" pos="0 0 1">
        <freejoint/>
        <geom size=".01" mass="1"/>
        <flexcomp name="flex" type="grid" count="3 3 3" spacing=".1 .1 .1" dim="3" dof="trilinear">
          <elasticity elastic2d="stretch" thickness="0.01"/>
          <contact selfcollide="none"/>
          <pin id="0"/>
        </flexcomp>
      </body>
      <geom name="plane" type="plane" size="1 1 1" pos="0 0 -1"/>
    </worldbody>
  </mujoco>
  )";

  auto run_contact_jacobian = [&](const char* jacobian_type,
                                  std::vector<mjtNum>& jacdifp_dense_out,
                                  std::vector<mjtNum>& jacdifr_dense_out) {
    char xml[1024];
    snprintf(xml, sizeof(xml), xml_template, jacobian_type);
    char error[1024];
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model.get(), testing::NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mj_forward(model.get(), data.get());

    int nv = model->nv;

    // pick a boundary vertex so the Jacobian is non-trivial
    int vert_idx = 0;

    int plane_geom_id = mj_name2id(model.get(), mjOBJ_GEOM, "plane");
    ASSERT_GE(plane_geom_id, 0);

    // create a frictional contact with dim=6 (normal + 2 tangent + 3 torsional)
    mjContact con;
    memset(&con, 0, sizeof(mjContact));
    con.flex[0] = -1;
    con.flex[1] = -1;
    con.vert[0] = -1;
    con.vert[1] = -1;
    con.geom[0] = plane_geom_id;  // plane geom (world body)
    con.geom[1] = -1;             // trigger flex branch in mj_contactJacobian
    con.flex[1] = 0;
    con.vert[1] = vert_idx;
    con.dim = 6;  // full frictional contact: exercises rotational Jacobian
    mju_copy3(con.pos, data->flexvert_xpos + 3 * vert_idx);
    // set contact frame to identity
    mju_zero(con.frame, 9);
    con.frame[0] = 1;
    con.frame[4] = 1;
    con.frame[8] = 1;

    // allocate output buffers
    std::vector<mjtNum> jacdifp(3 * nv, 0.0);
    std::vector<mjtNum> jacdifr(3 * nv, 0.0);
    std::vector<int> chain(nv, 0);

    int NV = mj_contactJacobian(model.get(), data.get(), &con, con.dim,
                                jacdifp.data(), jacdifr.data(), nullptr,
                                nullptr, nullptr, nullptr, chain.data());
    ASSERT_GT(NV, 0);

    // for sparse: unpack to dense using chain indices
    if (strcmp(jacobian_type, "sparse") == 0) {
      std::vector<mjtNum> jacdifp_full(3 * nv, 0.0);
      std::vector<mjtNum> jacdifr_full(3 * nv, 0.0);
      for (int row = 0; row < 3; row++) {
        for (int j = 0; j < NV; j++) {
          jacdifp_full[row * nv + chain[j]] = jacdifp[row * NV + j];
          jacdifr_full[row * nv + chain[j]] = jacdifr[row * NV + j];
        }
      }
      jacdifp_dense_out = std::move(jacdifp_full);
      jacdifr_dense_out = std::move(jacdifr_full);
    } else {
      jacdifp_dense_out = std::move(jacdifp);
      jacdifr_dense_out = std::move(jacdifr);
    }
  };

  // compute Jacobians with dense and sparse paths
  std::vector<mjtNum> dense_jacdifp, dense_jacdifr;
  std::vector<mjtNum> sparse_jacdifp, sparse_jacdifr;

  run_contact_jacobian("dense", dense_jacdifp, dense_jacdifr);
  ASSERT_FALSE(HasFatalFailure());
  run_contact_jacobian("sparse", sparse_jacdifp, sparse_jacdifr);
  ASSERT_FALSE(HasFatalFailure());

  ASSERT_EQ(dense_jacdifp.size(), sparse_jacdifp.size());
  ASSERT_EQ(dense_jacdifr.size(), sparse_jacdifr.size());

  // verify positional Jacobian matches
  const mjtNum tol = MjTol(1e-10, 1e-5);
  for (int i = 0; i < dense_jacdifp.size(); i++) {
    EXPECT_NEAR(dense_jacdifp[i], sparse_jacdifp[i], tol)
        << "jacdifp mismatch at index " << i;
  }

  // verify rotational Jacobian matches (this is where the bug was)
  bool has_nonzero_rot = false;
  for (int i = 0; i < dense_jacdifr.size(); i++) {
    EXPECT_NEAR(dense_jacdifr[i], sparse_jacdifr[i], tol)
        << "jacdifr mismatch at index " << i;
    if (mju_abs(dense_jacdifr[i]) > tol) {
      has_nonzero_rot = true;
    }
  }
  EXPECT_TRUE(has_nonzero_rot)
      << "Rotational Jacobian should have non-zero entries";
}

// rows touching some but not all dofs of a simple body (friction loss on a free
// joint, a limit and an equality on a second slide): simple dofs have diagonal
// rows in M, so the sparse Y follows M's pattern rather than the dof tree, and
// matches the dense Y
TEST_F(CoreConstraintTest, SparseYSimpleBodyMatchesDense) {
  static constexpr char xml_template[] = R"(
  <mujoco>
    <option solver="PGS" jacobian="%s"/>
    <worldbody>
      <body>
        <joint type="free" frictionloss=".01"/>
        <geom size=".1"/>
      </body>
      <body pos="1 0 0">
        <joint axis="0 1 0"/>
        <geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/>
        <body pos=".3 0 0">
          <joint name="hinge" axis="0 1 0"/>
          <geom type="capsule" size=".05" fromto="0 0 0 .3 0 0"/>
        </body>
      </body>
      <body pos="0 1 0">
        <joint type="slide" axis="1 0 0"/>
        <joint name="slide" type="slide" axis="0 1 0" range=".05 .1"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <equality>
      <joint joint1="slide" joint2="hinge"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  char xml[2048];

  // Y in dense layout, from the dense and sparse Jacobian paths
  std::vector<mjtNum> Y[2];
  for (int s = 0; s < 2; s++) {
    std::snprintf(xml, sizeof(xml), xml_template, s ? "sparse" : "dense");
    MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(model.get(), NotNull()) << error;
    MjDataPtr data = MakeData(model);
    mj_forward(model.get(), data.get());
    int nv = model->nv;
    int nefc = data->nefc;

    // one equality, six friction rows, one limit
    ASSERT_EQ(data->ne, 1);
    ASSERT_EQ(data->nf, 6);
    ASSERT_EQ(data->nl, 1);

    Y[s].resize(nefc * nv);
    if (s) {
      mju_sparse2dense(Y[s].data(), data->efc_Y, nefc, nv, data->efc_Y_rownnz,
                       data->efc_Y_rowadr, data->efc_Y_colind);
    } else {
      mju_copy(Y[s].data(), data->efc_Y, nefc * nv);
    }
  }
  EXPECT_THAT(Y[1], Pointwise(MjNear(1e-12, 1e-6), Y[0]));
}

// reference for the sparse dual projection, computed as one row at a time with sparse merges:
// Y = J*M^{-1/2} (pattern: the union of M's row patterns over the columns of J), then
// AR = Y*Y' + diag(R) with separate symbolic and numeric phases and a scan for the diagonal
static void ReferenceProjection(const mjModel* m, mjData* d,
                                std::vector<int>& Y_rownnz, std::vector<int>& Y_rowadr,
                                std::vector<int>& Y_colind, std::vector<mjtNum>& Y,
                                std::vector<int>& AR_rownnz, std::vector<int>& AR_rowadr,
                                std::vector<int>& AR_colind, std::vector<mjtNum>& AR) {
  int nv = m->nv, nefc = d->nefc;

  // Y pattern and values from J
  Y_rownnz.assign(nefc, 0);
  Y_rowadr.assign(nefc, 0);
  Y_colind.clear();
  Y.clear();
  for (int r = 0; r < nefc; r++) {
    std::vector<int> cols;
    for (int i = 0; i < d->efc_J_rownnz[r]; i++) {
      int j = d->efc_J_colind[d->efc_J_rowadr[r] + i];
      for (int k = 0; k < m->M_rownnz[j]; k++) {
        cols.push_back(m->M_colind[m->M_rowadr[j] + k]);
      }
    }
    std::sort(cols.begin(), cols.end());
    cols.erase(std::unique(cols.begin(), cols.end()), cols.end());
    Y_rowadr[r] = Y_colind.size();
    Y_rownnz[r] = cols.size();
    for (int c : cols) {
      mjtNum val = 0;
      for (int i = 0; i < d->efc_J_rownnz[r]; i++) {
        if (d->efc_J_colind[d->efc_J_rowadr[r] + i] == c) {
          val = d->efc_J[d->efc_J_rowadr[r] + i];
        }
      }
      Y_colind.push_back(c);
      Y.push_back(val);
    }
  }

  // Y <- Y * M^{-1/2}, one row at a time
  std::vector<mjtNum> sqrtInvD(nv);
  for (int i = 0; i < nv; i++) {
    sqrtInvD[i] = 1 / mju_sqrt(d->qLD[m->M_rowadr[i] + m->M_rownnz[i] - 1]);
  }
  for (int r = 0; r < nefc; r++) {
    int adr = Y_rowadr[r], nnz = Y_rownnz[r];
    for (int i = adr + nnz - 1; i >= adr; i--) {
      mjtNum val = Y[i];
      if (val == 0) {
        continue;
      }
      int j = Y_colind[i];
      mju_addToSclSparseInc(Y.data() + adr, d->qLD + m->M_rowadr[j], nnz,
                            Y_colind.data() + adr, m->M_rownnz[j] - 1,
                            m->M_colind + m->M_rowadr[j], -val);
    }
    for (int i = adr; i < adr + nnz; i++) {
      Y[i] *= sqrtInvD[Y_colind[i]];
    }
  }

  // AR symbolic phase: Y transposed (pattern), count, fill with diagonal positions
  int nY = Y.size();
  const int* Y_rowsuper = d->efc_J_rowsuper;
  std::vector<int> YT_rownnz(nv), YT_rowadr(nv), YT_colind(nY), YT_rowsuper(nv);
  mju_transposeSparse(nullptr, nullptr, nefc, nv, YT_rownnz.data(), YT_rowadr.data(),
                      YT_colind.data(), YT_rowsuper.data(), Y_rownnz.data(), Y_rowadr.data(),
                      Y_colind.data(), Y_rowsuper);
  AR_rownnz.assign(nefc, 0);
  AR_rowadr.assign(nefc, 0);
  std::vector<int> diagind(nefc);
  int nA = mju_sqrMatTDSparseSymbolic(
      AR_rownnz.data(), AR_rowadr.data(), nullptr, diagind.data(), nv, nefc,
      YT_rownnz.data(), YT_rowadr.data(), YT_colind.data(), YT_rowsuper.data(),
      Y_rownnz.data(), Y_rowadr.data(), Y_colind.data(), Y_rowsuper, d);
  AR_colind.assign(nA, 0);
  AR.assign(nA, 0);
  mju_sqrMatTDSparseSymbolic(
      AR_rownnz.data(), AR_rowadr.data(), AR_colind.data(), diagind.data(), nv, nefc,
      YT_rownnz.data(), YT_rowadr.data(), YT_colind.data(), YT_rowsuper.data(),
      Y_rownnz.data(), Y_rowadr.data(), Y_colind.data(), Y_rowsuper, d);

  // AR numeric phase: Y transposed (values), diagonal positions by scan, square, add R
  std::vector<mjtNum> YT(nY);
  mju_transposeSparse(YT.data(), Y.data(), nefc, nv, YT_rownnz.data(), YT_rowadr.data(),
                      YT_colind.data(), nullptr, Y_rownnz.data(), Y_rowadr.data(),
                      Y_colind.data(), Y_rowsuper);
  for (int i = 0; i < nefc; i++) {
    int adr = AR_rowadr[i];
    int end = adr + AR_rownnz[i];
    while (adr < end && AR_colind[adr] < i) {
      adr++;
    }
    diagind[i] = adr;
  }
  mju_sqrMatTDSparseNumeric(
      AR.data(), nefc, AR_rownnz.data(), AR_rowadr.data(), AR_colind.data(), diagind.data(),
      YT.data(), YT_rownnz.data(), YT_rowadr.data(), YT_colind.data(), Y.data(),
      Y_rownnz.data(), Y_rowadr.data(), Y_colind.data(), Y_rowsuper, nullptr, d);
  for (int i = 0; i < nefc; i++) {
    AR[diagind[i]] += d->efc_R[i];
  }
}

// bitwise equality of an array in mjData with a reference vector
template <typename T>
static bool SameBits(const T* data, const std::vector<T>& ref) {
  return ref.empty() || !std::memcmp(data, ref.data(), ref.size() * sizeof(T));
}

// the sparse dual projection (efc_Y, efc_AR, their patterns) used by NoSlip and PGS is
// bitwise equal to the row-by-row reference, along a trajectory with contacts of every condim
// under both cones, friction loss, joint limits, an equality and sleeping bodies
TEST_F(CoreConstraintTest, SparseProjectionMatchesReference) {
  static constexpr char xml_template[] = R"(
  <mujoco>
    <option cone="%s" solver="%s" jacobian="sparse" noslip_iterations="3">
      <flag sleep="enable"/>
    </option>
    <worldbody>
      <geom type="plane" size="2 2 .1"/>
      <body pos="0 0 .5">
        <joint name="j0" axis="0 0 1"/>
        <geom type="capsule" fromto="0 0 0 .2 0 0" size=".03"/>
        <body pos=".2 0 0">
          <joint name="j1" axis="0 1 0" range="-.5 .5" frictionloss=".1"/>
          <geom type="capsule" fromto="0 0 0 .2 0 0" size=".03"/>
          <body pos=".2 0 0">
            <joint name="j2" axis="0 1 0" range="-.2 1.2"/>
            <geom type="capsule" fromto="0 0 0 0 0 -.35" size=".03" condim="6"
                  friction="1 .01 .001"/>
          </body>
        </body>
      </body>
      <body pos=".4 0 .1">
        <freejoint/>
        <geom type="box" size=".1 .1 .1" condim="4" friction="1 .01 .001"/>
      </body>
      <body pos="1 1 .05">
        <freejoint/>
        <geom size=".05" condim="1" priority="1"/>
      </body>
      <body pos="1 1 .151">
        <freejoint/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
      <body pos="-1 -1 .05">
        <freejoint/>
        <geom type="box" size=".05 .05 .05"/>
      </body>
    </worldbody>
    <equality>
      <joint joint1="j0"/>
    </equality>
  </mujoco>
  )";
  char error[1024];
  char xml[4096];
  for (const char* cone : {"elliptic", "pyramidal"}) {
    for (const char* solver : {"Newton", "PGS"}) {
      std::snprintf(xml, sizeof(xml), xml_template, cone, solver);
      MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
      ASSERT_THAT(model.get(), NotNull()) << error;
      MjDataPtr data = MakeData(model);
      mjModel* m = model.get();
      mjData* d = data.get();

      int checked = 0, nsleep = 0;
      std::set<int> has_type;
      for (int step = 0; step < 400; step++) {
        mj_step(m, d);
        if (step % 20) {
          continue;
        }

        // projection from the current state
        mj_forward(m, d);
        if (!d->nefc) {
          continue;
        }
        std::vector<int> Y_rownnz, Y_rowadr, Y_colind, AR_rownnz, AR_rowadr, AR_colind;
        std::vector<mjtNum> Y, AR;
        ReferenceProjection(m, d, Y_rownnz, Y_rowadr, Y_colind, Y,
                            AR_rownnz, AR_rowadr, AR_colind, AR);
        ASSERT_EQ(d->nY, (int)Y.size());
        ASSERT_EQ(d->nA, (int)AR.size());
        EXPECT_TRUE(SameBits(d->efc_Y_rownnz, Y_rownnz)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_Y_rowadr, Y_rowadr)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_Y_colind, Y_colind)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_Y, Y)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_AR_rownnz, AR_rownnz)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_AR_rowadr, AR_rowadr)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_AR_colind, AR_colind)) << cone << solver << step;
        EXPECT_TRUE(SameBits(d->efc_AR, AR)) << cone << solver << step;
        for (int i = 0; i < d->nefc; i++) {
          has_type.insert(d->efc_type[i]);
        }
        nsleep += (d->ntree_awake < m->ntree);
        checked++;
      }

      // the trajectory covered what it is meant to
      EXPECT_GT(checked, 10);
      EXPECT_GT(nsleep, 0);
      EXPECT_TRUE(has_type.count(mjCNSTR_EQUALITY));
      EXPECT_TRUE(has_type.count(mjCNSTR_FRICTION_DOF));
      EXPECT_TRUE(has_type.count(mjCNSTR_LIMIT_JOINT));
      EXPECT_TRUE(has_type.count(std::strcmp(cone, "elliptic") ? mjCNSTR_CONTACT_PYRAMIDAL
                                                               : mjCNSTR_CONTACT_ELLIPTIC));
      if (!std::strcmp(cone, "elliptic")) {
        EXPECT_TRUE(has_type.count(mjCNSTR_CONTACT_FRICTIONLESS));
      }
    }
  }
}

// an arena overflow after the constraint rows are instantiated drops all rows:
// the per-type row counts must clear with the arrays, which consumers such as
// mj_Jdotv index by them
TEST_F(CoreConstraintTest, ArenaOverflowClearsRowCounts) {
  mock_warning_handler.ExpectWarnings("Insufficient arena memory");

  // 100 contacts under PGS: the dense AR (nefc x nefc) does not fit the arena
  static constexpr char xml[] = R"(
  <mujoco>
    <size memory="512K"/>
    <option solver="PGS"/>
    <worldbody>
      <geom type="plane" size="1 1 .1"/>
      <body name="grid" pos="0 0 .049">
        <freejoint/>
        <replicate count="10" offset=".1 0 0">
          <replicate count="10" offset="0 .1 0">
            <geom size=".05"/>
          </replicate>
        </replicate>
      </body>
      <body pos="0 0 1">
        <joint type="slide" axis="0 0 1" range="-1 -0.1" frictionloss="1"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <equality>
      <weld body1="grid"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  // classic integrators consume the rows at the velocity stage, discrete at the
  // actuation stage
  for (mjtIntegrator integrator : {mjINT_EULER, mjINT_DISCRETE}) {
    m->opt.integrator = integrator;
    mj_resetData(m.get(), d.get());
    mj_step(m.get(), d.get());

    // rows were instantiated, then dropped
    EXPECT_GT(d->warning[mjWARN_CNSTRFULL].number, 0);
    EXPECT_GT(d->maxuse_efc, 0);
    EXPECT_EQ(d->nefc, 0);
    EXPECT_EQ(d->ne, 0);
    EXPECT_EQ(d->nf, 0);
    EXPECT_EQ(d->nl, 0);
    EXPECT_EQ(d->nidof, 0);
    if (integrator == mjINT_EULER) {
      EXPECT_EQ(d->parena, d->ncon * sizeof(mjContact));
    }
  }
}

// tiny tangential residual T where T^3 underflows must not poison constraint
// force/cost
TEST_F(CoreConstraintTest, EllipticConeSmallTangent) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option cone="elliptic"/>
    <worldbody>
      <geom type="plane" size="1 1 .1"/>
      <body pos="0 0 .099">
        <freejoint/>
        <geom size=".1" condim="6" friction="1 .01 .001"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ncon, 1);
  ASSERT_EQ(d->nefc, 6);

  const mjContact& con = d->contact[0];
  const mjtNum mu = con.mu;

  // T > 0 where T^2 is normal but T^3 underflows to 0 (even with subnormals),
  // while orthogonal tangent components are 0 so Inf * 0 would produce NaN
  const mjtNum T = MjEps(1e-110, 1e-17);
  const mjtNum N = -0.5 * T / mu;
  mjtNum jar[6] = {N / mu, T / con.friction[0], 0, 0, 0, 0};

  mjtNum cost = 0;
  mj_constraintUpdate(m.get(), d.get(), jar, &cost);

  EXPECT_EQ(d->efc_state[0], mjCNSTRSTATE_CONE);
  EXPECT_FALSE(mju_isBad(cost));
  for (int j = 0; j < 6; j++) {
    EXPECT_FALSE(mju_isBad(d->efc_force[j])) << "row " << j;
  }
}

TEST_F(CoreConstraintTest, TendonEqualitySetsEfcadr) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="b1" pos="0 0 1">
        <joint name="j1" type="slide" axis="1 0 0"/>
        <geom size=".1"/>
      </body>
      <body name="b2" pos="1 0 1">
        <joint name="j2" type="slide" axis="1 0 0"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <tendon>
      <fixed name="t1"><joint joint="j1" coef="1"/></fixed>
      <fixed name="t2"><joint joint="j2" coef="1"/></fixed>
    </tendon>
    <equality>
      <connect body1="b1" anchor="0 0 0"/>
      <tendon tendon1="t1" tendon2="t2"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  // connect adds 3 efc rows (0..2); tendon equality (eq index 1) starts at
  // efcadr 3
  EXPECT_EQ(d->tendon_efcadr[0], 3);
  EXPECT_EQ(d->tendon_efcadr[1], 3);
}

TEST_F(CoreConstraintTest, ZeroJacobianTendonDoesNotSetEfcadr) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <site name="s1" pos="0 0 0"/>
      <site name="s2" pos="1 0 0"/>
      <body pos="0 0 1">
        <joint type="slide" axis="0 0 1"/>
        <geom size=".1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t_eq">
        <site site="s1"/>
        <site site="s2"/>
      </spatial>
      <spatial name="t_fric" frictionloss="1">
        <site site="s1"/>
        <site site="s2"/>
      </spatial>
      <spatial name="t_lim" limited="true" range="0 0.5">
        <site site="s1"/>
        <site site="s2"/>
      </spatial>
    </tendon>
    <equality>
      <tendon tendon1="t_eq"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  for (int jacobian : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jacobian;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());

    EXPECT_EQ(d->nefc, 0);
    EXPECT_EQ(d->tendon_efcadr[0], -1);
    EXPECT_EQ(d->tendon_efcadr[1], -1);
    EXPECT_EQ(d->tendon_efcadr[2], -1);
  }
}

// A mode supported only on pinned nodes has no dense row. The next equality
// must start immediately after the surviving modes.
TEST_F(CoreConstraintTest, DroppedFlexStrainRowKeepsAlignment) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option jacobian="dense"/>
    <worldbody>
      <flexcomp name="f" type="grid" dim="3" dof="trilinear" mass="1"
                count="3 3 3" spacing=".1 .1 .1" radius=".001">
        <pin id="0 1"/>
      </flexcomp>
      <body name="welded" pos="0 0 1">
        <freejoint/>
        <geom size=".05" mass="7"/>
      </body>
    </worldbody>
    <equality>
      <flexstrain flex="f" cell="0 0 0"/>
      <weld body1="welded"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // Make the first mode stretch only the pinned edge, independent of the
  // eigenbasis chosen by the compiler.
  ASSERT_EQ(m->flex_nodenum[0], 8);
  ASSERT_EQ(m->flex_nodebodyid[0], 0);
  ASSERT_EQ(m->flex_nodebodyid[1], 0);
  ASSERT_GE(m->flex_stiffnessadr[0], 0);
  mjtNum* modes = m->flex_stiffness + m->flex_stiffnessadr[0];
  int neig = static_cast<int>(modes[0]);
  ASSERT_GT(neig, 1);
  mjtNum* mode = modes + 1;
  mju_zero(mode, 3 * m->flex_nodenum[0]);
  mode[2] = -1;
  mode[5] = 1;

  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ne, neig - 1 + 6);
  const int welded = mj_name2id(m.get(), mjOBJ_BODY, "welded");
  ASSERT_GE(welded, 0);
  EXPECT_EQ(d->efc_diagA[d->ne - 6], m->body_invweight0[2 * welded]);
}

// The static and mocap vertices have distinct weld IDs but neither has DOFs.
TEST_F(CoreConstraintTest, SparseFlexEdgeWithoutDofs) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option jacobian="sparse"/>
    <worldbody>
      <body name="anchor" mocap="true" pos=".1 0 0"/>
      <body name="tip" pos=".2 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size=".01" mass="2"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f" dim="1" body="world anchor tip" element="0 1 1 2">
        <contact contype="0" conaffinity="0"/>
      </flex>
    </deformable>
    <equality>
      <flex flex="f"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->ne, 1);
  EXPECT_EQ(d->efc_J_rownnz[0], 1);
  EXPECT_EQ(d->efc_diagA[0], m->flexedge_invweight0[1]);
}

// Dense mode drops flex edge rows whose Jacobian is all zeros: efc_diagA and
// cfrc_ext must stay aligned with the remaining edges and later constraints.
TEST_F(CoreConstraintTest, DroppedFlexEdgeRowsKeepAlignment) {
  static constexpr char xml[] = R"(
  <mujoco>
    <default>
      <geom size=".01" contype="0" conaffinity="0"/>
    </default>
    <worldbody>
      <body name="v0" pos="0 0 0">
        <joint type="slide" axis="0 0 1"/>
        <geom mass="1"/>
      </body>
      <body name="v1" pos=".1 0 0">
        <joint type="slide" axis="0 0 1"/>
        <geom mass="2"/>
      </body>
      <body name="v2" pos=".2 0 0">
        <joint type="slide" axis="0 0 1"/>
        <geom mass="3"/>
      </body>
      <body name="v3" pos=".3 0 0">
        <joint type="slide" axis="0 0 1"/>
        <geom mass="4"/>
      </body>
      <body name="v4" pos=".4 0 0">
        <joint type="slide" axis="0 0 1"/>
        <geom mass="5"/>
      </body>
      <body name="welded" pos="0 1 0">
        <freejoint/>
        <geom size=".05" mass="7"/>
      </body>
    </worldbody>
    <deformable>
      <flex name="f" dim="1" radius=".001" body="v0 v1 v2 v3 v4"
            vertex="0 0 0  0 0 0  0 0 0  0 0 0  0 0 0"
            element="0 1  1 2  2 3  3 4">
        <contact contype="0" conaffinity="0"/>
      </flex>
    </deformable>
    <equality>
      <flex flex="f"/>
      <weld body1="welded"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  ASSERT_EQ(m->nflexedge, 4);

  // expect the weights of the given edges, followed by those of the weld, and
  // the weld force on the welded body
  const int welded = mj_name2id(m.get(), mjOBJ_BODY, "welded");
  const mjtNum* edge = m->flexedge_invweight0;
  const mjtNum* body = m->body_invweight0 + 2 * welded;
  auto expect_aligned = [&](mjData* d, const std::vector<int>& edges) {
    std::vector<mjtNum> dA;
    for (int e : edges) dA.push_back(edge[e]);
    dA.insert(dA.end(), 3, body[0]);
    dA.insert(dA.end(), 3, body[1]);
    EXPECT_THAT(AsVector(d->efc_diagA, d->nefc),
                Pointwise(MjNear(1e-10, 1e-4), dA));

    mj_rnePostConstraint(m.get(), d);
    const mjtNum* weld_force = d->efc_force + d->nefc - 6;
    EXPECT_GT(weld_force[2], 0);
    EXPECT_THAT(AsVector(d->cfrc_ext + 6 * welded + 3, 3),
                Pointwise(MjNear(1e-10, 1e-4), AsVector(weld_force, 3)));
  };

  // flat: vertices slide orthogonally to every edge, dense drops all edge rows
  m->opt.jacobian = mjJAC_DENSE;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  expect_aligned(d.get(), {});

  // middle vertex raised: dense keeps only the two edges touching it
  d->qpos[2] = 0.05;
  mj_forward(m.get(), d.get());
  expect_aligned(d.get(), {1, 2});

  // sparse keeps all edge rows
  m->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d_sparse = MakeData(m);
  d_sparse->qpos[2] = 0.05;
  mj_forward(m.get(), d_sparse.get());
  expect_aligned(d_sparse.get(), {0, 1, 2, 3});
}

TEST_F(CoreConstraintTest, DiscreteCoarseTimestepTangentialStiction) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.02" integrator="discrete" cone="elliptic" impratio="10"/>
    <worldbody>
      <geom type="plane" size="2 2 .1" euler="0 20 0" friction="0.5 0.5 0.01"
            solref="0.002 1"/>
      <body pos="0.03386 0 0.09303" euler="0 20 0">
        <freejoint/>
        <geom type="box" size="0.1 0.1 0.1" mass="1" friction="0.5 0.5 0.01"
              solref="0.002 1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);

  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ncon, 0);

  // compare normal R[0] (clamped by refsafe excess > 1) vs tangential R[1]
  // (unclamped)
  int adr = d->contact[0].efc_address;
  mjtNum R_normal_safe = d->efc_R[adr];
  mjtNum R_tan_safe = d->efc_R[adr + 1];

  m->opt.disableflags |= mjDSBL_REFSAFE;
  mj_forward(m.get(), d.get());
  mjtNum R_normal_unclamped = d->efc_R[adr];
  mjtNum R_tan_unclamped = d->efc_R[adr + 1];

  // normal R is softened by refsafe to prevent coarse-h rebound,
  // while tangential R matches the unclamped completed weight
  EXPECT_GT(R_normal_safe, 10.0 * R_normal_unclamped);
  EXPECT_NEAR(R_tan_safe, R_tan_unclamped, MjTol(1e-12, 1e-6));

  // re-enable refsafe and simulate 50 coarse steps (1.0 s): block stays in
  // stiction
  m->opt.disableflags &= ~mjDSBL_REFSAFE;
  mj_resetData(m.get(), d.get());
  for (int step = 0; step < 50; ++step) {
    mj_step(m.get(), d.get());
  }
  EXPECT_LT(mju_norm3(d->qvel), MjTol(1e-3, 5e-3));
}

TEST_F(CoreConstraintTest, DenseContactMatchesSparseExact) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 .1"/>
      <body name="root" pos="0 0 .15">
        <freejoint/>
        <geom type="sphere" size=".16" mass="1"/>
        <body name="arm1" pos=".1 0 .05">
          <joint type="hinge" axis="0 1 0"/>
          <geom type="sphere" size=".12" mass=".5"/>
          <body name="welded_tip" pos=".05 0 0">
            <geom type="sphere" size=".09" mass=".1"/>
          </body>
        </body>
        <body name="arm2" pos=".15 0 .05">
          <joint type="hinge" axis="1 0 0"/>
          <joint type="hinge" axis="0 0 1"/>
          <geom type="sphere" size=".12" mass=".5"/>
        </body>
      </body>
      <body name="other" pos=".25 0 .15">
        <freejoint/>
        <geom type="sphere" size=".16" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  for (int condim : {1, 3, 4, 6}) {
    for (int i = 0; i < m->ngeom; ++i) {
      m->geom_condim[i] = condim;
    }
    for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
      m->opt.cone = cone;

      m->opt.jacobian = mjJAC_DENSE;
      MjDataPtr d_dense = MakeData(m);
      mj_forward(m.get(), d_dense.get());

      m->opt.jacobian = mjJAC_SPARSE;
      MjDataPtr d_sparse = MakeData(m);
      mj_forward(m.get(), d_sparse.get());

      ASSERT_GE(d_dense->ncon, 3) << "condim=" << condim << " cone=" << cone;
      ASSERT_EQ(d_dense->nefc, d_sparse->nefc);

      int nv = m->nv;
      std::vector<mjtNum> J_sparse_dense(d_sparse->nefc * nv, 0);
      for (int r = 0; r < d_sparse->nefc; ++r) {
        int adr = d_sparse->efc_J_rowadr[r];
        int nnz = d_sparse->efc_J_rownnz[r];
        for (int k = 0; k < nnz; ++k) {
          J_sparse_dense[r * nv + d_sparse->efc_J_colind[adr + k]] =
              d_sparse->efc_J[adr + k];
        }
      }

      for (int r = 0; r < d_dense->nefc; ++r) {
        EXPECT_EQ(d_dense->efc_type[r], d_sparse->efc_type[r]);
        EXPECT_EQ(d_dense->efc_id[r], d_sparse->efc_id[r]);
        EXPECT_EQ(d_dense->efc_pos[r], d_sparse->efc_pos[r]);
        EXPECT_EQ(d_dense->efc_margin[r], d_sparse->efc_margin[r]);
        EXPECT_EQ(d_dense->efc_frictionloss[r], d_sparse->efc_frictionloss[r]);
        for (int c = 0; c < nv; ++c) {
          EXPECT_EQ(d_dense->efc_J[r * nv + c], J_sparse_dense[r * nv + c])
              << "condim=" << condim << " cone=" << cone << " r=" << r
              << " c=" << c;
        }
      }
    }
  }
}

TEST_F(CoreConstraintTest, MakeImpedanceCacheAndEdgeCases) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01"/>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 .1"/>
      <body pos="0 0 .0996">
        <joint type="slide" axis="0 0 1" limited="true" range="0 1"
               frictionloss="0.5"/>
        <geom name="s1" type="sphere" size=".1" mass="1"
              friction="1 0.005 0.0001"/>
      </body>
      <body pos="0.5 0 .0992">
        <joint type="slide" axis="0 0 1" limited="true" range="0 1"
               frictionloss="0.5"/>
        <geom name="s2" type="sphere" size=".1" mass="1"
              friction="0.8 0.01 0.002"/>
      </body>
      <body pos="1.0 0 .095">
        <freejoint/>
        <geom name="s3" type="sphere" size=".1" mass="1"
              friction="1 0.005 0.0001"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // spheres take priority over the floor so their solref/solimp are used as-is
  m->geom_priority[1] = m->geom_priority[2] = m->geom_priority[3] = 1;

  // s2 uses direct solref (stiffness, damping)
  m->geom_solref[2 * mjNREF + 0] = -1000;
  m->geom_solref[2 * mjNREF + 1] = -50;

  // vary solimp power, midpoint and width across geoms to exercise cache hits
  // and misses: s1 interior x <= mid (power 2), s2 interior x > mid (power 3),
  // s3 interior with power 1 (wider width keeps it unsaturated)
  m->geom_solimp[1 * mjNIMP + 3] = 0.5;
  m->geom_solimp[1 * mjNIMP + 4] = 2.0;
  m->geom_solimp[2 * mjNIMP + 3] = 0.3;
  m->geom_solimp[2 * mjNIMP + 4] = 3.0;
  m->geom_solimp[3 * mjNIMP + 2] = 0.01;
  m->geom_solimp[3 * mjNIMP + 3] = 0.5;
  m->geom_solimp[3 * mjNIMP + 4] = 1.0;

  // exercise condim 1/3/4/6, pyramidal/elliptic, euler/discrete, impratio 1 vs
  // 5, power 1/2/3, midpoint 0.5 vs 0.3, and direct vs standard solref
  for (int integrator : {mjINT_EULER, mjINT_DISCRETE}) {
    m->opt.integrator = integrator;
    for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
      m->opt.cone = cone;
      for (mjtNum impratio : {1.0, 5.0}) {
        m->opt.impratio = impratio;
        for (int condim : {1, 3, 4, 6}) {
          for (int g = 0; g < m->ngeom; g++) {
            m->geom_condim[g] = condim;
          }
          MjDataPtr d = MakeData(m);
          mj_forward(m.get(), d.get());
          ASSERT_GE(d->ncon, 3);
          for (int i = 0; i < d->nefc; i++) {
            EXPECT_GT(d->efc_R[i], 0);
            EXPECT_NEAR(d->efc_D[i], 1 / d->efc_R[i],
                        MjTol(1e-12, 1e-5) * d->efc_D[i]);
            EXPECT_FALSE(mju_isBad(d->efc_diagA[i]));
            for (int k = 0; k < 4; k++) {
              EXPECT_FALSE(mju_isBad(d->efc_KBIP[4 * i + k]));
            }
          }
          if (condim > 1 && cone == mjCONE_ELLIPTIC) {
            for (int c = 0; c < d->ncon; c++) {
              const mjContact& con = d->contact[c];
              int adr = con.efc_address;
              ASSERT_GE(adr, 0);
              mjtNum f0 = con.friction[0];
              EXPECT_NEAR(con.mu,
                          f0 * mju_sqrt(d->efc_R[adr + 1] / d->efc_R[adr]),
                          MjTol(1e-12, 1e-5) * (1 + con.mu));
              for (int j = 1; j < condim - 1; j++) {
                mjtNum fj = con.friction[j];
                mjtNum expected_R = d->efc_R[adr + 1] * f0 * f0 / (fj * fj);
                EXPECT_NEAR(d->efc_R[adr + j + 1], expected_R,
                            MjTol(1e-11, 1e-4) * expected_R);
              }
            }
          }
        }
      }
    }
  }

  // mixed-sign solref on two consecutive constraints must NOT be cached: both
  // must emit warnings and fall back to default solref
  m->opt.integrator = mjINT_EULER;
  m->opt.cone = mjCONE_ELLIPTIC;
  for (int g = 0; g < m->ngeom; g++) {
    m->geom_condim[g] = 3;
  }
  m->geom_solref[1 * mjNREF + 0] = -10;
  m->geom_solref[1 * mjNREF + 1] = 1;
  m->geom_solref[2 * mjNREF + 0] = -10;
  m->geom_solref[2 * mjNREF + 1] = 1;
  m->geom_priority[1] = 1;
  m->geom_priority[2] = 1;

  EXPECT_CALL(mock_warning_handler,
              Warn(::testing::HasSubstr("mixed solref format")))
      .Times(2)
      .WillRepeatedly(::testing::Return());
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
}

// Compute expected dense contact Jacobian rows independently via
// mj_contactJacobian + mju_mulMatMat + friction cone construction.
std::vector<mjtNum> ReferenceContactRows(const mjModel* m, mjData* d,
                                         const mjContact* con, int ispyramid,
                                         int* nrows_out) {
  int nv = m->nv;
  int dim = con->dim;
  int issparse = mj_isSparse(m);

  std::vector<mjtNum> jac(6 * nv, 0);
  std::vector<mjtNum> jacdifp(3 * nv, 0);
  std::vector<mjtNum> jacdifr(3 * nv, 0);
  std::vector<mjtNum> jac1p(3 * nv, 0);
  std::vector<mjtNum> jac2p(3 * nv, 0);
  std::vector<mjtNum> jac1r(3 * nv, 0);
  std::vector<mjtNum> jac2r(3 * nv, 0);
  std::vector<int> chain(nv, 0);

  int NV = mj_contactJacobian(m, d, con, dim, jacdifp.data(), jacdifr.data(),
                              jac1p.data(), jac2p.data(), jac1r.data(),
                              jac2r.data(), issparse ? chain.data() : nullptr);
  if (NV == 0) {
    *nrows_out = 0;
    return {};
  }

  mju_mulMatMat(jac.data(), con->frame, jacdifp.data(), dim > 1 ? 3 : 1, 3, NV);
  if (dim > 3) {
    mju_mulMatMat(jac.data() + 3 * NV, con->frame, jacdifr.data(), dim - 3, 3,
                  NV);
  }

  int nrows = dim == 1 ? 1 : (ispyramid ? 2 * (dim - 1) : dim);
  *nrows_out = nrows;
  std::vector<mjtNum> rows(nrows * NV, 0);
  if (dim == 1 || !ispyramid) {
    std::memcpy(rows.data(), jac.data(), nrows * NV * sizeof(mjtNum));
  } else {
    for (int k = 1; k < dim; ++k) {
      mju_addScl(rows.data() + (2 * (k - 1)) * NV, jac.data(),
                 jac.data() + k * NV, con->friction[k - 1], NV);
      mju_addScl(rows.data() + (2 * (k - 1) + 1) * NV, jac.data(),
                 jac.data() + k * NV, -con->friction[k - 1], NV);
    }
  }

  // unpack sparse columns to dense [nrows x nv] for uniform comparison
  std::vector<mjtNum> dense(nrows * nv, 0);
  for (int r = 0; r < nrows; ++r) {
    for (int k = 0; k < NV; ++k) {
      int col = issparse ? chain[k] : k;
      dense[r * nv + col] = rows[r * NV + k];
    }
  }
  return dense;
}

// Verify instantiated contact metadata, sparse colind monotonicity, and
// Jacobian rows match ReferenceContactRows (identical up to the sign of zero).
void ExpectContactRowsMatchReference(const mjModel* m, const mjData* d,
                                     int conid,
                                     const std::vector<mjtNum>& ref_J,
                                     int ref_nrows, int jac_mode, int condim,
                                     int cone) {
  const mjContact& con = d->contact[conid];
  int nv = m->nv;
  int issparse = mj_isSparse(m);
  int ispyramid = mj_isPyramidal(m);
  int expected_type = condim == 1 ? mjCNSTR_CONTACT_FRICTIONLESS
                                  : (ispyramid ? mjCNSTR_CONTACT_PYRAMIDAL
                                               : mjCNSTR_CONTACT_ELLIPTIC);

  for (int r = 0; r < ref_nrows; ++r) {
    int er = con.efc_address + r;
    EXPECT_EQ(d->efc_type[er], expected_type);
    EXPECT_EQ(d->efc_id[er], conid);
    EXPECT_EQ(d->efc_frictionloss[er], 0);
    mjtNum expected_pos =
        (expected_type == mjCNSTR_CONTACT_ELLIPTIC && r > 0) ? 0 : con.dist;
    mjtNum expected_margin =
        (expected_type == mjCNSTR_CONTACT_ELLIPTIC && r > 0)
            ? 0
            : con.includemargin;
    EXPECT_EQ(d->efc_pos[er], expected_pos);
    EXPECT_EQ(d->efc_margin[er], expected_margin);

    std::vector<mjtNum> actual_row(nv, 0);
    if (issparse) {
      int adr = d->efc_J_rowadr[er];
      int nnz = d->efc_J_rownnz[er];
      ASSERT_GT(nnz, 0);
      for (int k = 0; k < nnz; ++k) {
        int col = d->efc_J_colind[adr + k];
        if (k > 0) {
          EXPECT_GT(col, d->efc_J_colind[adr + k - 1]);
        }
        actual_row[col] = d->efc_J[adr + k];
      }
    } else {
      std::memcpy(actual_row.data(), d->efc_J + er * nv, nv * sizeof(mjtNum));
    }

    // use EXPECT_EQ rather than memcmp because negFrame and the freejoint I_3
    // copy can preserve -0.0 where mju_mulMatMat sums produce +0.0
    for (int col = 0; col < nv; ++col) {
      EXPECT_EQ(actual_row[col], ref_J[r * nv + col])
          << "jac=" << jac_mode << " condim=" << condim << " cone=" << cone
          << " con=" << conid << " r=" << r << " col=" << col;
    }
  }
}

TEST_F(CoreConstraintTest, ContactInstantiationMatchesReferenceExact) {
  // covers: simple sliders (body_simple == 2), freejoints (body_simple == 1),
  // simple ball (body_simple == 1), deep articulated chains (>= 6 DOFs),
  // same-tree self-collision, cross-tree, welded child, and welded-pair
  // zero-DOF exclusion (exclude == 3)
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 .1"/>
      <body name="slider1" pos="-1 0 .09">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".1" mass="1"/>
      </body>
      <body name="slider2" pos="-0.85 0 .09">
        <joint type="slide" axis="1 0 0"/>
        <joint type="slide" axis="0 1 0"/>
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size=".1" mass="1"/>
      </body>
      <body name="free1" pos="0 0 .09">
        <freejoint/>
        <geom type="sphere" size=".1" mass="1"/>
      </body>
      <body name="free2" pos=".15 0 .09">
        <freejoint/>
        <geom type="sphere" size=".1" mass="1"/>
      </body>
      <body name="simple_ball" pos="-.35 0 .09">
        <joint type="ball"/>
        <geom type="sphere" size=".1" mass="1"/>
      </body>
      <body name="chain_root" pos=".4 0 .15">
        <freejoint/>
        <geom type="sphere" size=".16" mass="1"/>
        <body name="link1" pos=".05 0 0">
          <inertial pos="0 0 0" mass=".2" diaginertia=".01 .01 .01"/>
          <joint type="hinge" axis="0 1 0"/>
          <body name="link2" pos=".05 0 0">
            <inertial pos="0 0 0" mass=".2" diaginertia=".01 .01 .01"/>
            <joint type="hinge" axis="1 0 0"/>
            <body name="link3" pos=".05 0 0">
              <inertial pos="0 0 0" mass=".2" diaginertia=".01 .01 .01"/>
              <joint type="hinge" axis="0 0 1"/>
              <body name="link4" pos=".05 0 0">
                <joint type="hinge" axis="0 1 0"/>
                <geom name="g_link4" type="sphere" size=".16" mass=".5"/>
                <body name="welded_leaf" pos=".03 0 0">
                  <geom name="g_leaf" type="sphere" size=".14" mass=".2"/>
                </body>
              </body>
            </body>
          </body>
        </body>
        <body name="branch2" pos=".18 0 0">
          <joint type="hinge" axis="1 0 0"/>
          <joint type="hinge" axis="0 1 0"/>
          <geom type="sphere" size=".16" mass=".5"/>
        </body>
      </body>
    </worldbody>
    <contact>
      <pair geom1="g_link4" geom2="g_leaf"/>
    </contact>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  // verify every body class compiled with the expected body_simple level
  int b_slider1 = mj_name2id(m.get(), mjOBJ_BODY, "slider1");
  int b_free1 = mj_name2id(m.get(), mjOBJ_BODY, "free1");
  int b_ball = mj_name2id(m.get(), mjOBJ_BODY, "simple_ball");
  int b_leaf = mj_name2id(m.get(), mjOBJ_BODY, "welded_leaf");
  EXPECT_EQ(m->body_simple[b_slider1], 2);
  EXPECT_EQ(m->body_simple[b_free1], 1);
  EXPECT_EQ(m->body_simple[b_ball], 1);
  EXPECT_EQ(m->body_simple[b_leaf], 0);

  std::vector<mjtNum> vel(m->nv);
  for (int v = 0; v < m->nv; ++v) {
    vel[v] = 0.2 * ((v % 5) - 2);
  }

  for (int jac_mode : {mjJAC_SPARSE, mjJAC_DENSE}) {
    m->opt.jacobian = jac_mode;
    for (int condim : {1, 3, 4, 6}) {
      for (int g = 0; g < m->ngeom; ++g) {
        m->geom_condim[g] = condim;
      }
      for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
        m->opt.cone = cone;
        MjDataPtr d = MakeData(m);
        mj_integratePos(m.get(), d->qpos, vel.data(), 0.05);
        mj_forward(m.get(), d.get());
        ASSERT_GE(d->ncon, 8)
            << "jac=" << jac_mode << " condim=" << condim << " cone=" << cone;

        int ispyramid = mj_isPyramidal(m.get());
        int checked_contacts = 0;
        int excluded_nodof = 0;
        for (int c = 0; c < d->ncon; ++c) {
          const mjContact& con = d->contact[c];
          if (con.exclude && con.exclude != 3) {
            continue;
          }
          int ref_nrows = 0;
          std::vector<mjtNum> ref_J = ReferenceContactRows(
              m.get(), d.get(), &con, ispyramid, &ref_nrows);
          if (ref_nrows == 0) {
            EXPECT_EQ(con.efc_address, -1);
            EXPECT_EQ(con.exclude, 3);
            excluded_nodof++;
            continue;
          }
          ASSERT_GE(con.efc_address, 0);
          checked_contacts++;
          ExpectContactRowsMatchReference(m.get(), d.get(), c, ref_J, ref_nrows,
                                          jac_mode, condim, cone);
        }
        EXPECT_GE(checked_contacts, 7);
        EXPECT_GE(excluded_nodof, 1);
      }
    }
  }
}

TEST_F(CoreConstraintTest, FlexContactMatchesReferenceExact) {
  // exercises instantiateContactGeneral, lazy mjContactScratch reuse, and
  // rotateJac3 for dim 1, 3, 4, 6
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 .1"/>
      <flexcomp name="box" type="grid" count="2 2 2" spacing=".2 .2 .2"
        pos="0 0 .15" dim="3" mass="1">
        <contact condim="3"/>
      </flexcomp>
      <body name="probe1" pos="-.05 0 .28">
        <freejoint/>
        <geom type="sphere" size=".05" mass="1"/>
      </body>
      <body name="probe2" pos=".05 0 .28">
        <freejoint/>
        <geom type="sphere" size=".05" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  for (int jac_mode : {mjJAC_SPARSE, mjJAC_DENSE}) {
    m->opt.jacobian = jac_mode;
    for (int condim : {1, 3, 4, 6}) {
      m->flex_condim[0] = condim;
      for (int g = 0; g < m->ngeom; ++g) {
        m->geom_condim[g] = condim;
      }
      for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
        m->opt.cone = cone;
        MjDataPtr d = MakeData(m);
        mj_forward(m.get(), d.get());
        ASSERT_GT(d->ncon, 0);

        int ispyramid = mj_isPyramidal(m.get());
        int elem_contacts = 0;
        for (int c = 0; c < d->ncon; ++c) {
          const mjContact& con = d->contact[c];
          if (con.exclude) {
            continue;
          }
          if (con.elem[0] >= 0 || con.elem[1] >= 0) {
            elem_contacts++;
          }
          int ref_nrows = 0;
          std::vector<mjtNum> ref_J = ReferenceContactRows(
              m.get(), d.get(), &con, ispyramid, &ref_nrows);
          ASSERT_GT(ref_nrows, 0);
          ExpectContactRowsMatchReference(m.get(), d.get(), c, ref_J, ref_nrows,
                                          jac_mode, condim, cone);
        }
        EXPECT_GE(elem_contacts, 2);
      }
    }
  }
}

TEST_F(CoreConstraintTest, RegularizeConstraintMetricDenseMatchesSparseExact) {
  // nv = 10 exercises 4-wide chunks, scalar remainder, all-zero chunks,
  // undamped DOFs (freejoint, dms == dm) and damped/stiff DOFs (dms != dm).
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.01" integrator="discrete"/>
    <worldbody>
      <geom type="plane" size="5 5 .1"/>
      <body pos="0 0 .14">
        <freejoint/>
        <geom type="sphere" size=".15" mass="1"/>
        <body pos=".1 0 .02">
          <joint type="hinge" axis="0 1 0" damping="2" stiffness="50"
            limited="true" range="-0.1 0.1"/>
          <geom type="sphere" size=".12" mass=".5"/>
          <body pos=".1 0 0">
            <joint type="hinge" axis="1 0 0" damping="1" stiffness="20"/>
            <joint type="hinge" axis="0 0 1"/>
            <geom type="sphere" size=".1" mass=".3"/>
          </body>
        </body>
      </body>
      <body pos="1.5 0 .095">
        <joint type="slide" axis="0 0 1" damping="3"/>
        <geom type="sphere" size=".1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  ASSERT_EQ(m->nv, 10);

  // pass 0: damped/stiff DOFs (nonzero efm_sdiag); pass 1: all-zero efm_sdiag
  std::vector<mjtNum> diagA_damp;
  std::vector<mjtNum> expected_ratio;
  for (int zero_sdiag : {0, 1}) {
    if (zero_sdiag) {
      mju_zero(m->dof_damping, m->nv);
      mju_zero(m->jnt_stiffness, m->njnt);
      // polynomial damping keeps efm_sdiag allocated with zero entries at rest
      m->dof_dampingpoly[0] = 1;
    }

    m->opt.jacobian = mjJAC_DENSE;
    MjDataPtr d_dense = MakeData(m);
    mj_forward(m.get(), d_dense.get());

    m->opt.jacobian = mjJAC_SPARSE;
    MjDataPtr d_sparse = MakeData(m);
    mj_forward(m.get(), d_sparse.get());

    ASSERT_GT(d_dense->nefc, 0);
    ASSERT_EQ(d_dense->nefc, d_sparse->nefc);
    int nefc = d_dense->nefc;
    EXPECT_EQ(std::memcmp(d_dense->efc_diagA, d_sparse->efc_diagA,
                          nefc * sizeof(mjtNum)),
              0)
        << "zero_sdiag=" << zero_sdiag;
    EXPECT_EQ(
        std::memcmp(d_dense->efc_R, d_sparse->efc_R, nefc * sizeof(mjtNum)), 0)
        << "zero_sdiag=" << zero_sdiag;
    EXPECT_EQ(
        std::memcmp(d_dense->efc_D, d_sparse->efc_D, nefc * sizeof(mjtNum)), 0)
        << "zero_sdiag=" << zero_sdiag;
    EXPECT_EQ(std::memcmp(d_dense->efc_KBIP, d_sparse->efc_KBIP,
                          4 * nefc * sizeof(mjtNum)),
              0)
        << "zero_sdiag=" << zero_sdiag;

    // damped pass: confirm mixed zero/nonzero efm_sdiag and compute reference
    if (!zero_sdiag) {
      ASSERT_THAT(d_dense->efm_sdiag, NotNull());
      int n_nonzero = 0;
      for (int c = 0; c < m->nv; ++c) {
        n_nonzero += (d_dense->efm_sdiag[c] != 0);
      }
      EXPECT_GT(n_nonzero, 0);
      EXPECT_LT(n_nonzero, m->nv);

      diagA_damp.assign(d_dense->efc_diagA, d_dense->efc_diagA + nefc);
      expected_ratio.resize(nefc);
      for (int r = 0; r < nefc; ++r) {
        mjtNum num = 0, den = 0;
        for (int c = 0; c < m->nv; ++c) {
          mjtNum J = d_dense->efc_J[r * m->nv + c];
          if (!J) continue;
          mjtNum Mdiag = d_dense->M[m->M_rowadr[c] + m->M_rownnz[c] - 1];
          num += J * J / mju_max(mjMINVAL, Mdiag + d_dense->efm_sdiag[c]);
          den += J * J / mju_max(mjMINVAL, Mdiag);
        }
        expected_ratio[r] = (den > mjMINVAL) ? num / den : 1;
      }
    } else {
      // all-zero pass: confirm efm_sdiag is allocated and all zero
      ASSERT_THAT(d_dense->efm_sdiag, NotNull());
      EXPECT_TRUE(mju_isZero(d_dense->efm_sdiag, m->nv));
      ASSERT_EQ(static_cast<int>(diagA_damp.size()), nefc);
      for (int r = 0; r < nefc; ++r) {
        // for multi-row contacts, mj_makeImpedance derives all rows from row 0
        if (r > 0 && d_dense->efc_type[r] == d_dense->efc_type[r - 1] &&
            d_dense->efc_id[r] == d_dense->efc_id[r - 1]) {
          continue;
        }
        // mj_makeImpedance rescales efc_diagA via R * imp / (1-imp)
        EXPECT_NEAR(diagA_damp[r], d_dense->efc_diagA[r] * expected_ratio[r],
                    MjTol(3e-15, 2e-6) * diagA_damp[r])
            << "row " << r;
      }
    }
  }

  // also verify elliptic contacts dense == sparse
  m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  m->opt.cone = mjCONE_ELLIPTIC;
  m->opt.jacobian = mjJAC_DENSE;
  MjDataPtr d_ell_dense = MakeData(m);
  mj_forward(m.get(), d_ell_dense.get());
  m->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d_ell_sparse = MakeData(m);
  mj_forward(m.get(), d_ell_sparse.get());
  ASSERT_GT(d_ell_dense->nefc, 0);
  ASSERT_EQ(d_ell_dense->nefc, d_ell_sparse->nefc);
  EXPECT_EQ(std::memcmp(d_ell_dense->efc_diagA, d_ell_sparse->efc_diagA,
                        d_ell_dense->nefc * sizeof(mjtNum)),
            0);
}

TEST_F(CoreConstraintTest, ContactParamFricMix) {
  EXPECT_EQ(mjFRICMIX_MAX, 0);
  EXPECT_EQ(mjFRICMIX_GEOMETRIC, 1);
  EXPECT_EQ(mjFRICMIX_MIN, 2);

  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="g1" size=".1" friction="0.16 0.04 0.01"/>
      <body pos="0 0 0.05">
        <freejoint/>
        <geom name="g2" size=".1" friction="0.64 0.16 0.09"/>
      </body>
      <geom name="g_flex" pos="2 0 0" size=".1" friction="0.16 0.04 0.01"/>
      <body name="fb1" pos="1.8 0 0.05">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <freejoint/>
      </body>
      <body name="fb2" pos="2.2 0 0.05">
        <inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/>
        <freejoint/>
      </body>
      <flexcomp name="fc1" type="direct" dim="1" radius=".02"
                point="4.8 0 0  5.2 0 0" element="0 1">
        <contact friction="0.64 0.16 0.09"/>
      </flexcomp>
      <flexcomp name="fc2" type="direct" dim="1" radius=".02"
                point="5.0 -0.2 0.01  5.0 0.2 0.01" element="0 1">
        <contact friction="0.16 0.04 0.01"/>
      </flexcomp>
    </worldbody>
    <deformable>
      <flex name="fl" dim="1" radius=".02" body="fb1 fb2" element="0 1">
        <contact friction="0.64 0.16 0.09"/>
      </flex>
    </deformable>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  EXPECT_EQ(m->opt.fricmix, mjFRICMIX_MAX);
  MjDataPtr d = MakeData(m);

  auto expect_fri = [](const mjtNum* f, mjtNum s, mjtNum sp, mjtNum r) {
    EXPECT_MJTNUM_EQ(f[0], s);
    EXPECT_MJTNUM_EQ(f[1], s);
    EXPECT_MJTNUM_EQ(f[2], sp);
    EXPECT_MJTNUM_EQ(f[3], r);
    EXPECT_MJTNUM_EQ(f[4], r);
  };

  int fl_id = mj_name2id(m.get(), mjOBJ_FLEX, "fl");
  int fc1_id = mj_name2id(m.get(), mjOBJ_FLEX, "fc1");
  int fc2_id = mj_name2id(m.get(), mjOBJ_FLEX, "fc2");
  int g1_id = mj_name2id(m.get(), mjOBJ_GEOM, "g1");
  int g2_id = mj_name2id(m.get(), mjOBJ_GEOM, "g2");
  int g_flex_id = mj_name2id(m.get(), mjOBJ_GEOM, "g_flex");
  ASSERT_GE(fl_id, 0);
  ASSERT_GE(fc1_id, 0);
  ASSERT_GE(fc2_id, 0);
  ASSERT_GE(g1_id, 0);
  ASSERT_GE(g2_id, 0);
  ASSERT_GE(g_flex_id, 0);

  struct ModeCase {
    mjtFricMix mode;
    mjtNum s, sp, r;
  };
  const ModeCase cases[] = {
      {mjFRICMIX_MAX, 0.64, 0.16, 0.09},
      {mjFRICMIX_GEOMETRIC, 0.32, 0.08, 0.03},
      {mjFRICMIX_MIN, 0.16, 0.04, 0.01},
  };
  for (const auto& c : cases) {
    m->opt.fricmix = c.mode;
    mj_forward(m.get(), d.get());

    int found_geom_geom = 0, found_geom_flex = 0, found_flex_flex = 0;
    for (int i = 0; i < d->ncon; i++) {
      const mjContact& con = d->contact[i];
      if ((con.geom[0] == g1_id && con.geom[1] == g2_id) ||
          (con.geom[1] == g1_id && con.geom[0] == g2_id)) {
        found_geom_geom++;
        expect_fri(con.friction, c.s, c.sp, c.r);
      } else if ((con.geom[0] == g_flex_id && con.flex[1] == fl_id) ||
                 (con.geom[1] == g_flex_id && con.flex[0] == fl_id)) {
        found_geom_flex++;
        expect_fri(con.friction, c.s, c.sp, c.r);
      } else if ((con.flex[0] == fc1_id && con.flex[1] == fc2_id) ||
                 (con.flex[0] == fc2_id && con.flex[1] == fc1_id)) {
        found_flex_flex++;
        expect_fri(con.friction, c.s, c.sp, c.r);
      }
    }
    EXPECT_EQ(found_geom_geom, 1);
    EXPECT_EQ(found_geom_flex, 1);
    EXPECT_EQ(found_flex_flex, 1);
  }

  int condim;
  mjtNum solref[mjNREF], solimp[mjNIMP], friction[5], adhesion;

  // zero and negative friction operands clamp safely for GEOMETRIC
  m->geom_friction[3 * g1_id + 0] = -0.25;
  m->geom_friction[3 * g1_id + 1] = 0.0;
  m->geom_friction[3 * g1_id + 2] = 0.0;
  m->geom_friction[3 * g2_id + 0] = -0.25;
  m->opt.fricmix = mjFRICMIX_GEOMETRIC;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, g1_id,
                  g2_id, -1, -1);
  expect_fri(friction, 0.0, 0.0, 0.0);

  // priority override ignores opt.fricmix (geom-geom, geom-flex, and flex-flex)
  m->geom_friction[3 * g1_id + 0] = 0.16;
  m->geom_friction[3 * g1_id + 1] = 0.04;
  m->geom_friction[3 * g1_id + 2] = 0.01;
  m->geom_friction[3 * g2_id + 0] = 0.64;
  m->opt.fricmix = mjFRICMIX_MIN;
  m->geom_priority[g1_id] = 1;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, g1_id,
                  g2_id, -1, -1);
  expect_fri(friction, 0.16, 0.04, 0.01);

  m->flex_priority[fl_id] = 1;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion,
                  g_flex_id, -1, -1, fl_id);
  expect_fri(friction, 0.64, 0.16, 0.09);

  m->flex_priority[fc1_id] = 1;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, -1, -1,
                  fc1_id, fc2_id);
  expect_fri(friction, 0.64, 0.16, 0.09);

  // out-of-range runtime opt.fricmix values fall back to max
  m->geom_priority[g1_id] = 0;
  m->flex_priority[fl_id] = 0;
  m->flex_priority[fc1_id] = 0;
  for (int bad : {-1, 99}) {
    m->opt.fricmix = bad;
    mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion,
                    g1_id, g2_id, -1, -1);
    expect_fri(friction, 0.64, 0.16, 0.09);
    mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, -1,
                    -1, fc1_id, fc2_id);
    expect_fri(friction, 0.64, 0.16, 0.09);
  }

  // mjENBL_OVERRIDE supersedes opt.fricmix mixing
  m->opt.fricmix = mjFRICMIX_MIN;
  m->opt.enableflags |= mjENBL_OVERRIDE;
  m->opt.o_friction[0] = 0.25;
  m->opt.o_friction[1] = 0.25;
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ncon, 0);
  for (int i = 0; i < d->ncon; i++) {
    EXPECT_MJTNUM_EQ(d->contact[i].friction[0], 0.25);
  }
}

TEST_F(CoreConstraintTest, SolMix) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <geom name="g0" type="plane" size="5 5 0.1"
            solref="0.02 1" solimp="0.9 0.95 0.001 0.5 2"/>
      <body pos="0 0 0.09">
        <freejoint/>
        <geom name="g1" type="sphere" size="0.1"
              solref="0.004 0.5" solimp="0.5 0.8 0.005 0.3 4"/>
      </body>
      <body pos="1 0 0.09">
        <freejoint/>
        <geom name="g2" type="sphere" size="0.1" priority="1"
              solref="0.01 0.8" solimp="0.6 0.85 0.002 0.4 3"/>
      </body>
      <flexcomp name="f0" type="grid" count="2 2 1" spacing="0.1 0.1 0.1"
                pos="2 0 0.5" dim="2">
        <edge equality="true"/>
        <contact solref="0.008 1" solimp="0.0 0.9 0.01 0.5 2"/>
      </flexcomp>
      <flexcomp name="f1" type="grid" count="2 2 1" spacing="0.1 0.1 0.1"
                pos="3 0 0.5" dim="2">
        <edge equality="true"/>
        <contact solref="-1000 -20" solimp="0.8 0.96 0.0 0.5 2"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";

  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  EXPECT_EQ(m->opt.solmix, mjSOLMIX_AVERAGE);

  const mjtNum tol = MjTol(1e-12, 1e-5);
  int condim = 0;
  mjtNum solref[mjNREF], solimp[mjNIMP], friction[5], adhesion = 0;

  // AVERAGE (default): arithmetic mean for standard solref and solimp
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  EXPECT_NEAR(solref[0], 0.012, tol);
  EXPECT_NEAR(solref[1], 0.75, tol);
  EXPECT_NEAR(solimp[0], 0.7, tol);
  EXPECT_NEAR(solimp[1], 0.875, tol);
  EXPECT_NEAR(solimp[2], 0.003, tol);
  EXPECT_NEAR(solimp[3], 0.4, tol);
  EXPECT_NEAR(solimp[4], 3.0, tol);

  // SERIES: standard + standard stays in standard format with harmonic k
  // and strain-energy-weighted zeta
  m->opt.solmix = mjSOLMIX_SERIES;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  const mjtNum c0 = (0.02 * 1.0) * (0.02 * 1.0);
  const mjtNum c1 = (0.004 * 0.5) * (0.004 * 0.5);
  const mjtNum expected_zeta = (c0 * 1.0 + c1 * 0.5) / (c0 + c1);
  const mjtNum expected_tc = mju_sqrt(0.5 * (c0 + c1)) / expected_zeta;
  EXPECT_NEAR(solref[0], expected_tc, tol);
  EXPECT_NEAR(solref[1], expected_zeta, tol);
  EXPECT_NEAR(solimp[0], 2 * 0.9 * 0.5 / (0.9 + 0.5), tol);
  EXPECT_NEAR(solimp[1], 2 * 0.95 * 0.8 / (0.95 + 0.8), tol);
  EXPECT_NEAR(solimp[2], 0.003, tol);
  EXPECT_NEAR(solimp[3], 0.4, tol);
  EXPECT_NEAR(solimp[4], 3.0, tol);

  // Symmetry: swapping geoms produces identical solref and solimp
  mjtNum solref_swap[mjNREF], solimp_swap[mjNIMP];
  mj_contactParam(m.get(), &condim, solref_swap, solimp_swap, friction,
                  &adhesion, 1, 0, -1, -1);
  for (int i = 0; i < mjNREF; ++i) {
    EXPECT_NEAR(solref_swap[i], solref[i], tol);
  }
  for (int i = 0; i < mjNIMP; ++i) {
    EXPECT_NEAR(solimp_swap[i], solimp[i], tol);
  }

  // Idempotence: identical geoms reproduce their own parameters
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 1, 1,
                  -1, -1);
  EXPECT_NEAR(solref[0], 0.004, tol);
  EXPECT_NEAR(solref[1], 0.5, tol);
  EXPECT_NEAR(solimp[0], 0.5, tol);
  EXPECT_NEAR(solimp[1], 0.8, tol);

  // Priority override still wins under SERIES
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 2,
                  -1, -1);
  EXPECT_NEAR(solref[0], 0.01, tol);
  EXPECT_NEAR(solref[1], 0.8, tol);
  EXPECT_NEAR(solimp[0], 0.6, tol);
  EXPECT_NEAR(solimp[1], 0.85, tol);

  // Differentiability preservation on flex-geom and flex-flex:
  // f0 has d0=0, width=0.01; f1 has d0=0.8, width=0 -> combined d0=0,
  // width=0.005
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, -1,
                  -1, 0);
  EXPECT_EQ(solimp[0], 0);
  EXPECT_NEAR(solimp[2], 0.0055, tol);
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, -1, -1,
                  0, 1);
  EXPECT_EQ(solimp[0], 0);
  EXPECT_NEAR(solimp[2], 0.005, tol);
  EXPECT_LT(solref[0], 0);  // mixed standard + direct outputs direct (-k, -b)
  EXPECT_LT(solref[1], 0);

  // Direct + direct and standard + equivalent direct unification
  m->geom_solref[0] = 0.02;
  m->geom_solref[1] = 1.0;  // k=2500, b=100
  m->geom_solref[2] = -2500.0;
  m->geom_solref[3] = -100.0;  // equivalent direct
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  EXPECT_NEAR(solref[0], -2500.0, MjTol(1e-9, 1e-2));
  EXPECT_NEAR(solref[1], -100.0, MjTol(1e-9, 1e-3));

  // Bouncy direct ball (-1000, 0) on rigid damped floor (0.002, 1) -> low
  // damping
  m->geom_solref[0] = 0.002;
  m->geom_solref[1] = 1.0;
  m->geom_solref[2] = -1000.0;
  m->geom_solref[3] = 0.0;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  const mjtNum k_rigid = 1.0 / (0.002 * 0.002);
  const mjtNum k_ball = 1000.0;
  const mjtNum k_comb = 2 * k_rigid * k_ball / (k_rigid + k_ball);
  const mjtNum z_comb = k_ball / (k_rigid + k_ball);
  EXPECT_NEAR(solref[0], -k_comb, MjTol(1e-9, 1e-2));
  EXPECT_NEAR(solref[1], -2 * mju_sqrt(k_comb) * z_comb, MjTol(1e-9, 1e-3));

  // Pure-damper edge cases (k == 0)
  m->geom_solref[0] = 0.0;
  m->geom_solref[1] = -10.0;
  m->geom_solref[2] = 0.0;
  m->geom_solref[3] = -30.0;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  EXPECT_EQ(solref[0], 0);
  EXPECT_NEAR(solref[1], -15.0, tol);

  m->geom_solref[2] = -1000.0;
  m->geom_solref[3] = -20.0;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  EXPECT_EQ(solref[0], 0);
  EXPECT_NEAR(solref[1], -10.0, tol);

  // Out-of-range runtime solmix falls back cleanly to AVERAGE
  m->geom_solref[0] = 0.02;
  m->geom_solref[1] = 1.0;
  m->geom_solref[2] = 0.004;
  m->geom_solref[3] = 0.5;
  m->opt.solmix = 99;
  mj_contactParam(m.get(), &condim, solref, solimp, friction, &adhesion, 0, 1,
                  -1, -1);
  EXPECT_NEAR(solref[0], 0.012, tol);
  EXPECT_NEAR(solref[1], 0.75, tol);
  EXPECT_NEAR(solimp[0], 0.7, tol);

  // End-to-end contact impedance near contact onset (pos = -1e-7):
  // d0=0 on ball vs default d0=0.9 on floor gives imp==mjMINIMP under SERIES
  // vs 0.45 under AVERAGE.
  static constexpr char onset_xml[] = R"(
  <mujoco>
    <worldbody>
      <geom type="plane" size="1 1 0.1" solimp="0.9 0.95 0 0.5 2"/>
      <body pos="0 0 0.0999999">
        <freejoint/>
        <geom type="sphere" size="0.1" solimp="0 0.95 0.01 0.5 2"/>
      </body>
    </worldbody>
  </mujoco>
  )";
  MjModelPtr mo = LoadModelFromString(onset_xml, error.data(), error.size());
  ASSERT_THAT(mo.get(), NotNull()) << error.data();
  MjDataPtr d_avg = MakeData(mo);
  mj_forward(mo.get(), d_avg.get());
  ASSERT_EQ(d_avg->ncon, 1);
  ASSERT_GT(d_avg->nefc, 0);
  EXPECT_NEAR(d_avg->efc_KBIP[2], 0.45, MjTol(1e-8, 1e-5));

  mo->opt.solmix = mjSOLMIX_SERIES;
  MjDataPtr d_ser = MakeData(mo);
  mj_forward(mo.get(), d_ser.get());
  ASSERT_EQ(d_ser->ncon, 1);
  ASSERT_GT(d_ser->nefc, 0);
  EXPECT_NEAR(d_ser->efc_KBIP[2], mjMINIMP, MjTol(1e-8, 1e-5));
}

// Verify con_diag reuse and mj_regularizeConstraint(flg_diag) never
// double-scale efc_diagA across mj_forward, mj_forwardSkip, mj_step1/mj_step2,
// mj_forward + mj_step2 (batch continuation), and mj_inverse / mj_inverseSkip.
TEST_F(CoreConstraintTest, FlexContactDiagApproxSkipAndStep2) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002"/>
    <worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <flexcomp name="pad" type="grid" count="2 2 2" spacing="0.1 0.1 0.1"
                pos="0 0 0.045" dim="3" mass="1" radius="0.01" dof="trilinear"
                cellcount="1 1 1">
        <elasticity young="1e4" poisson="0.2" damping="1.0"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();

  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    for (int diagexact : {0, 1}) {
      m->opt.jacobian = jac;
      if (diagexact) {
        m->opt.enableflags |= mjENBL_DIAGEXACT;
      } else {
        m->opt.enableflags &= ~mjENBL_DIAGEXACT;
      }

      // Full forward vs skip re-entries from POS and VEL stages.
      MjDataPtr d_fwd = MakeData(m);
      mj_forward(m.get(), d_fwd.get());
      ASSERT_GT(d_fwd->ncon, 0);
      ASSERT_GT(d_fwd->nefc, 0);

      MjDataPtr d_skip = MakeData(m);
      mj_forward(m.get(), d_skip.get());
      mj_forwardSkip(m.get(), d_skip.get(), mjSTAGE_POS, 0);
      EXPECT_EQ(std::memcmp(d_fwd->efc_diagA, d_skip->efc_diagA,
                            d_fwd->nefc * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(d_fwd->efc_R, d_skip->efc_R,
                            d_fwd->nefc * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(d_fwd->qacc, d_skip->qacc, m->nv * sizeof(mjtNum)),
                0);

      mj_forwardSkip(m.get(), d_skip.get(), mjSTAGE_VEL, 0);
      EXPECT_EQ(std::memcmp(d_fwd->efc_diagA, d_skip->efc_diagA,
                            d_fwd->nefc * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(d_fwd->qacc, d_skip->qacc, m->nv * sizeof(mjtNum)),
                0);

      // mj_step vs mj_step1 + mj_step2 vs mj_forward + mj_step2.
      MjDataPtr d_step = MakeData(m);
      mj_step(m.get(), d_step.get());

      MjDataPtr d_split = MakeData(m);
      mj_step1(m.get(), d_split.get());
      mj_step2(m.get(), d_split.get());
      EXPECT_EQ(
          std::memcmp(d_step->qpos, d_split->qpos, m->nq * sizeof(mjtNum)), 0);
      EXPECT_EQ(
          std::memcmp(d_step->qvel, d_split->qvel, m->nv * sizeof(mjtNum)), 0);

      MjDataPtr d_cont = MakeData(m);
      mj_forward(m.get(), d_cont.get());
      mj_step2(m.get(), d_cont.get());
      EXPECT_EQ(std::memcmp(d_step->qpos, d_cont->qpos, m->nq * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(d_step->qvel, d_cont->qvel, m->nv * sizeof(mjtNum)),
                0);

      // mj_inverse vs mj_inverseSkip(mjSTAGE_VEL).
      MjDataPtr d_inv = MakeData(m);
      mju_copy(d_inv->qacc, d_fwd->qacc, m->nv);
      mj_inverse(m.get(), d_inv.get());

      MjDataPtr d_inv_skip = MakeData(m);
      mju_copy(d_inv_skip->qacc, d_fwd->qacc, m->nv);
      mj_inverse(m.get(), d_inv_skip.get());
      mj_inverseSkip(m.get(), d_inv_skip.get(), mjSTAGE_VEL, 0);
      EXPECT_EQ(std::memcmp(d_inv->efc_diagA, d_inv_skip->efc_diagA,
                            d_inv->nefc * sizeof(mjtNum)),
                0);
      EXPECT_EQ(std::memcmp(d_inv->qfrc_inverse, d_inv_skip->qfrc_inverse,
                            m->nv * sizeof(mjtNum)),
                0);
    }
  }
}

// Verify mjEQ_FLEXSTRAIN fast path (distinct simple 3-DOF slider bodies, both
// identity and rotated slide frames, 3D volume and 2D shell) matches the
// general cell_pos_and_jac / cell_strain_jacobian path in sparse and dense
// mode.
TEST_F(CoreConstraintTest, FlexStrainFastPathMatchesGeneral) {
  static constexpr const char* kXmls[] = {
      // 3D trilinear volume, identity node frames (all_eye == 1)
      R"(
      <mujoco>
        <option jacobian="sparse"/>
        <worldbody>
          <flexcomp name="vol_eye" type="grid" count="2 2 2" spacing="0.1 0.1 0.1"
                    dim="3" dof="trilinear" mass="1">
            <edge equality="strain" solref="0.001 1"/>
          </flexcomp>
        </worldbody>
      </mujoco>
      )",
      // 3D trilinear volume, rotated node frames (all_eye == 0)
      R"(
      <mujoco>
        <option jacobian="sparse"/>
        <worldbody>
          <flexcomp name="vol_rot" type="grid" count="2 2 2" spacing="0.1 0.1 0.1"
                    euler="90 30 0" dim="3" dof="trilinear" mass="1">
            <edge equality="strain" solref="0.001 1"/>
          </flexcomp>
        </worldbody>
      </mujoco>
      )",
  };

  for (const char* xml : kXmls) {
    for (int jac : {mjJAC_SPARSE, mjJAC_DENSE}) {
      std::array<char, 1024> error;
      MjModelPtr m_fast = LoadModelFromString(xml, error.data(), error.size());
      ASSERT_THAT(m_fast.get(), NotNull()) << error.data();
      MjModelPtr m_gen = LoadModelFromString(xml, error.data(), error.size());
      ASSERT_THAT(m_gen.get(), NotNull()) << error.data();

      m_fast->opt.jacobian = jac;
      m_gen->opt.jacobian = jac;
      for (int b = 1; b < m_gen->nbody; b++) {
        m_gen->body_simple[b] = 0;
      }

      MjDataPtr d_fast = MakeData(m_fast);
      MjDataPtr d_gen = MakeData(m_gen);
      for (int i = 0; i < m_fast->nq; i++) {
        mjtNum delta = 0.01 * (mju_Halton(i + 1, 2) - 0.5);
        d_fast->qpos[i] += delta;
        d_gen->qpos[i] += delta;
      }

      mj_forward(m_fast.get(), d_fast.get());
      mj_forward(m_gen.get(), d_gen.get());
      ASSERT_GT(d_fast->nefc, 0);
      ASSERT_EQ(d_fast->nefc, d_gen->nefc);

      int nv = m_fast->nv;
      int nefc = d_fast->nefc;
      for (int r = 0; r < nefc; r++) {
        EXPECT_NEAR(d_fast->efc_pos[r], d_gen->efc_pos[r], MjTol(1e-13, 1e-6))
            << "row " << r;
      }

      // Compare full Jacobian matrix (reconstructed from sparse or dense).
      std::vector<mjtNum> J_fast(nefc * nv, 0), J_gen(nefc * nv, 0);
      if (jac == mjJAC_SPARSE) {
        for (int r = 0; r < nefc; r++) {
          EXPECT_EQ(d_fast->efc_J_rownnz[r], d_gen->efc_J_rownnz[r]);
          for (int k = 0; k < d_fast->efc_J_rownnz[r]; k++) {
            int adr = d_fast->efc_J_rowadr[r] + k;
            J_fast[r * nv + d_fast->efc_J_colind[adr]] = d_fast->efc_J[adr];
          }
          for (int k = 0; k < d_gen->efc_J_rownnz[r]; k++) {
            int adr = d_gen->efc_J_rowadr[r] + k;
            J_gen[r * nv + d_gen->efc_J_colind[adr]] = d_gen->efc_J[adr];
          }
        }
      } else {
        mju_copy(J_fast.data(), d_fast->efc_J, nefc * nv);
        mju_copy(J_gen.data(), d_gen->efc_J, nefc * nv);
      }
      for (int i = 0; i < nefc * nv; i++) {
        EXPECT_NEAR(J_fast[i], J_gen[i], MjTol(1e-13, 1e-6)) << "idx " << i;
      }
    }
  }
}

// Verify diagApprox logs eq_type (not efc_type) for an unknown equality type.
TEST_F(CoreConstraintTest, DiagApproxUnknownEqualityTypeLogsEqType) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete"/>
    <worldbody>
      <body name="b">
        <freejoint/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <equality>
      <connect body1="b" anchor="0 0 0"/>
    </equality>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->nefc, 0);
  ASSERT_EQ(d->efc_type[0], mjCNSTR_EQUALITY);

  m->eq_type[0] = 99;
  std::string message = MjuErrorMessageFrom(mj_inverseSkip)(
      m.get(), d.get(), mjSTAGE_POS, /*skipsensor=*/1);

  // Clear the markStack frame skipped by longjmp before MjDataPtr destruction.
  mj_resetData(m.get(), d.get());

  EXPECT_THAT(message, HasSubstr("unknown constraint type 99"));
}

// Quadratic interpolation has negative shape weights at off-node points. When
// high-positive-weight nodes are pinned to the world (body_invweight0 == 0)
// and negative-weight nodes are light and free, a naive signed linear sum in
// diagApprox yields dA <= 0 and clamps R to mjMINVAL (D ~ 1e15..1e16).
TEST_F(CoreConstraintTest, QuadraticPinnedFlexDiagApproxPositive) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option integrator="discrete" timestep="0.002" cone="elliptic" impratio="10"/>
    <worldbody>
      <body pos="0 0 -0.025">
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.02" mass="10"/>
      </body>
      <flexcomp name="pad" type="grid" count="5 5 5" spacing="0.02 0.02 0.02"
                pos="0 0 0" dim="3" mass="0.002" radius="0.001"
                dof="quadratic" cellcount="1 1 1">
        <elasticity young="1e6" poisson="0.2" damping="0.01"/>
        <contact selfcollide="none"/>
        <pin id="0 1 3 4 6 7 9 10 12 13 15 16 18 19 21 22 24 25"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jac;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->ncon, 0);
    ASSERT_GT(d->nefc, 0);
    bool saw_neg_linear = false;
    for (int c = 0; c < d->ncon; c++) {
      if (d->contact[c].exclude) continue;
      mjtNum lin = 0;
      for (int side = 0; side < 2; side++) {
        int bid[mjMAXFLEXINTERPW];
        mjtNum bw[mjMAXFLEXINTERPW];
        int nb = mj_contactBodyWeight(m.get(), d.get(), d->contact + c, side,
                                      bid, bw);
        for (int k = 0; k < nb; k++)
          lin += m->body_invweight0[2 * bid[k]] * bw[k];
      }
      if (lin < 0) saw_neg_linear = true;
    }
    EXPECT_TRUE(saw_neg_linear);
    for (int i = 0; i < d->nefc; i++) {
      EXPECT_EQ(d->efc_type[i], mjCNSTR_CONTACT_ELLIPTIC);
      EXPECT_GT(d->efc_diagA[i], 0) << "efc " << i;
      EXPECT_LT(d->efc_D[i], 1e10) << "efc " << i;
    }
    // Check fallback diagApprox (con_diag == NULL) via vel-skip re-entry.
    mj_forwardSkip(m.get(), d.get(), mjSTAGE_VEL, 0);
    for (int i = 0; i < d->nefc; i++) {
      EXPECT_GT(d->efc_diagA[i], 0) << "skip efc " << i;
      EXPECT_LT(d->efc_D[i], 1e10) << "skip efc " << i;
    }
  }
}

// Shrink-wrapped shell cages (flex_interp < 0) also produce negative weights.
// Even when signed linear tran cancels to a tiny positive residual (bypassing a
// tran <= 0 fallback), squaring weights on the shell side keeps diagA matching
// sum(invweight * w^2) and avoids a stiffness spike.
TEST_F(CoreConstraintTest, ShellCageNegativeWeightNearCancelUsesSquaredDiag) {
  static constexpr char xml[] = R"(
  <mujoco>
    <worldbody>
      <body name="probe" pos="0 0 -0.081">
        <joint type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.03" mass="1" condim="1"/>
      </body>
      <flexcomp name="shell" type="grid" count="2 2 2" spacing="0.1 0.1 0.1"
                dim="3" mass="0.08" radius="0.001" dof="trilinear"
                cellcount="1 1 1">
        <elasticity young="1e4" poisson="0.2" thickness="0.01" elastic2d="both"/>
        <contact selfcollide="none" condim="1"/>
        <pin id="0 2 4 6"/>
      </flexcomp>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> error;
  MjModelPtr m = LoadModelFromString(xml, error.data(), error.size());
  ASSERT_THAT(m.get(), NotNull()) << error.data();
  ASSERT_LT(m->flex_interp[0], 0);

  // Find the pinned bottom nodes (body_invweight0 == 0) and one free top node.
  int free_node = -1;
  mjtNum free_invw = 0;
  for (int n = 0; n < m->flex_nodenum[0]; n++) {
    int b = m->flex_nodebodyid[m->flex_nodeadr[0] + n];
    if (m->body_invweight0[2 * b] > 0) {
      free_node = n;
      free_invw = m->body_invweight0[2 * b];
      break;
    }
  }
  ASSERT_GE(free_node, 0);
  int probe_body = mj_name2id(m.get(), mjOBJ_BODY, "probe");
  ASSERT_GT(probe_body, 0);
  mjtNum probe_invw = m->body_invweight0[2 * probe_body];

  // Assign valid affine weights (sum == 1) to every bottom-face vertex so that
  // linear tran = probe_invw + w_neg * free_invw cancels to a tiny positive eps
  // while staying within BindVerticesToCage's Lebesgue bound (<= 4).
  constexpr mjtNum eps = sizeof(mjtNum) == sizeof(double)
                             ? static_cast<mjtNum>(1e-8)
                             : static_cast<mjtNum>(1e-5);
  const mjtNum w_neg = -(probe_invw - eps) / free_invw;
  ASSERT_LT(w_neg, 0);
  ASSERT_GT(w_neg, -1);
  int cvadr = m->flex_cagevertadr[0];
  int assigned = 0;
  for (int v = 0; v < m->flex_vertnum[0]; v++) {
    int n0 = m->flex_vertnode[4 * (cvadr + v)];
    mjtNum best_w = m->flex_vertweight[4 * (cvadr + v)];
    for (int k = 1; k < 4; k++) {
      mjtNum wk = m->flex_vertweight[4 * (cvadr + v) + k];
      if (wk > best_w) {
        best_w = wk;
        n0 = m->flex_vertnode[4 * (cvadr + v) + k];
      }
    }
    int b0 = m->flex_nodebodyid[m->flex_nodeadr[0] + n0];
    if (m->body_invweight0[2 * b0] == 0) {
      m->flex_vertnode[4 * (cvadr + v) + 0] = n0;
      m->flex_vertnode[4 * (cvadr + v) + 1] = free_node;
      m->flex_vertnode[4 * (cvadr + v) + 2] = n0;
      m->flex_vertnode[4 * (cvadr + v) + 3] = n0;
      m->flex_vertweight[4 * (cvadr + v) + 0] = 1 - w_neg;
      m->flex_vertweight[4 * (cvadr + v) + 1] = w_neg;
      m->flex_vertweight[4 * (cvadr + v) + 2] = 0;
      m->flex_vertweight[4 * (cvadr + v) + 3] = 0;
      assigned++;
    }
  }
  ASSERT_EQ(assigned, 4);
  const mjtNum expected_diag = probe_invw + w_neg * w_neg * free_invw;

  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jac;
    MjDataPtr d = MakeData(m);
    mj_forward(m.get(), d.get());
    ASSERT_GT(d->ncon, 0);
    ASSERT_GT(d->nefc, 0);
    bool saw_near_zero_pos_lin = false;
    for (int c = 0; c < d->ncon; c++) {
      if (d->contact[c].exclude) continue;
      mjtNum lin = 0;
      for (int side = 0; side < 2; side++) {
        int bid[mjMAXFLEXINTERPW];
        mjtNum bw[mjMAXFLEXINTERPW];
        int nb = mj_contactBodyWeight(m.get(), d.get(), d->contact + c, side,
                                      bid, bw);
        for (int k = 0; k < nb; k++) {
          lin += m->body_invweight0[2 * bid[k]] * bw[k];
        }
      }
      if (lin > 0 && lin < 2 * eps) saw_near_zero_pos_lin = true;
    }
    EXPECT_TRUE(saw_near_zero_pos_lin);
    for (int i = 0; i < d->nefc; i++) {
      EXPECT_EQ(d->efc_type[i], mjCNSTR_CONTACT_FRICTIONLESS);
      EXPECT_NEAR(d->efc_diagA[i], expected_diag, MjTol(1e-12, 1e-5))
          << "efc " << i;
    }
    mj_forwardSkip(m.get(), d.get(), mjSTAGE_VEL, 0);
    for (int i = 0; i < d->nefc; i++) {
      EXPECT_NEAR(d->efc_diagA[i], expected_diag, MjTol(1e-12, 1e-5))
          << "skip efc " << i;
    }
  }
}

// Helper: reconstruct segment tensions T[0..M] from Tref, cap_weight, and
// solver capstan friction forces f[0..M-1] for a single tendon block.
std::vector<mjtNum> ReconstructCapstanTensions(const mjModel* m,
                                               const mjData* d, int tid,
                                               double* fout = nullptr) {
  int capadr = m->tendon_capadr[tid];
  int M = m->tendon_capnum[tid];
  std::vector<mjtNum> f(M, 0);
  mjtNum Tref = d->ten_tref[tid];
  for (int r = d->ne; r < d->ne + d->nf; r++) {
    if (d->efc_type[r] == mjCNSTR_FRICTION_CAPSTAN) {
      int c = d->efc_id[r];
      if (m->cap_tendonid[c] == tid) {
        f[c - capadr] = d->efc_force[r];
        if (fout) fout[c - capadr] = d->efc_force[r];
        EXPECT_EQ(d->efc_frictionloss[r], 0);
      }
    }
  }
  std::vector<mjtNum> T(M + 1, Tref);
  mjtNum t0 = Tref;
  for (int b = 0; b < M; b++) {
    t0 -= d->cap_weight[capadr + b] * f[b];
  }
  T[0] = t0;
  for (int b = 0; b < M; b++) {
    T[b + 1] = T[b] + f[b];
  }
  return T;
}

// Helper: single 90-degree fixed-peg capstan model with customizable masses,
// slide axes, tendon attributes, and optional actuator section.
std::string MakeCapstanPegXml(const char* opt, const char* axis0, double m0,
                              const char* axis1, double m1,
                              const char* ten_attrs, double mu,
                              const char* act = "") {
  char buf[1024];
  std::snprintf(buf, sizeof(buf), R"(
  <mujoco>
    <option %s/>
    <worldbody>
      <body pos="-1 0 0">
        <joint type="slide" axis="%s"/>
        <geom size="0.05" mass="%.6f"/>
        <site name="s0"/>
      </body>
      <site name="peg" pos="0 0 1"/>
      <body pos="1 0 0">
        <joint type="slide" axis="%s"/>
        <geom size="0.05" mass="%.6f"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" %s>
        <site site="s0"/>
        <site site="peg" capstan="%.6f"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    %s
  </mujoco>)",
                opt, axis0, m0, axis1, m1, ten_attrs, mu, act);
  return buf;
}

// Helper: slip velocity J_slip[b] * qvel for frictional bend b of tendon tid.
mjtNum CapstanBendSlip(const mjModel* m, const mjData* d, int tid, int b) {
  int nnz = m->ten_J_rownnz[tid];
  const int* col = m->ten_J_colind + m->ten_J_rowadr[tid];
  const mjtNum* row = d->ten_Jslip + m->tendon_slipadr[tid] + b * nnz;
  mjtNum v = 0;
  for (int k = 0; k < nnz; k++) v += row[k] * d->qvel[col[k]];
  return v;
}

// Two weights hanging over a fixed 90-degree peg: holds below exp(mu*theta)
// and slips above exp(mu*theta), in both directions.
TEST_F(CoreConstraintTest, CapstanHoldBoundary) {
  const double ratio_crit = std::exp(0.5 * 0.5 * mjPI);
  auto run_case = [&](double m0, double m1, double* vel, double* tratio) {
    std::string xml = MakeCapstanPegXml(
        R"(gravity="0 0 -10" tolerance="1e-12")", "0 0 -1", m0, "0 0 -1", m1,
        R"(stiffness="5000" damping="10" springlength="2.8" )"
        R"(solreffriction="0.004 1" solimpfriction="0.99 0.999 0.0001")",
        0.5);
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    for (int step = 0; step < 300; step++) mj_step(m.get(), d.get());
    mj_forward(m.get(), d.get());
    *vel = d->qvel[1] - d->qvel[0];
    auto T = ReconstructCapstanTensions(m.get(), d.get(), 0);
    ASSERT_EQ(T.size(), 2u);
    *tratio = T[1] / T[0];
  };

  double vel = 0, tratio = 0;
  run_case(1.0, 0.95 * ratio_crit, &vel, &tratio);
  EXPECT_LT(std::abs(vel), MjTol(1e-3, 0.08));
  run_case(1.0, 1.05 * ratio_crit, &vel, &tratio);
  EXPECT_GT(vel, 0.1);
  EXPECT_NEAR(tratio, ratio_crit, MjTol(0.03, 0.08));
  run_case(0.95 * ratio_crit, 1.0, &vel, &tratio);
  EXPECT_LT(std::abs(vel), MjTol(1e-3, 0.08));
  run_case(1.05 * ratio_crit, 1.0, &vel, &tratio);
  EXPECT_LT(vel, -0.1);
  EXPECT_NEAR(tratio, 1.0 / ratio_crit, MjTol(0.015, 0.04));
}

// Multi-bend chains (M=3, M=5, M=8) obey Euler-Eytelwein tension ratios in
// both slip directions and stay within bounds at rest.
TEST_F(CoreConstraintTest, CapstanMultiBendTensionRatios) {
  for (int M : {3, 5, 8}) {
    std::string xml =
        "<mujoco><option timestep=\"0.001\" gravity=\"0 0 0\" "
        "iterations=\"100\" tolerance=\"1e-11\"/><worldbody>";
    xml +=
        "<body name=\"b0\" pos=\"0 0 0\">"
        "<joint name=\"j0\" type=\"slide\" axis=\"-1 0 0\"/>"
        "<geom size=\"0.02\" mass=\"1\"/><site name=\"s0\" pos=\"0 0 0\"/>"
        "</body>";
    // Zig-zag interior sites with uniform bend angles
    for (int i = 1; i <= M; i++) {
      double x = 0.2 * i;
      double y = (i % 2 == 1) ? 0.1 : 0.0;
      xml += "<site name=\"p" + std::to_string(i) + "\" pos=\"" +
             std::to_string(x) + " " + std::to_string(y) + " 0\"/>";
    }
    double xend = 0.2 * (M + 1);
    double yend = ((M + 1) % 2 == 1) ? 0.1 : 0.0;
    double l0 = (M + 1) * std::hypot(0.2, 0.1);
    double springlen = l0 - 0.2;  // Tref = 500 * 0.2 = 100 N
    xml += "<body name=\"b1\" pos=\"" + std::to_string(xend) + " " +
           std::to_string(yend) + " 0\">";
    xml +=
        "<joint name=\"j1\" type=\"slide\" axis=\"1 0 0\"/>"
        "<geom size=\"0.02\" mass=\"1\"/><site name=\"s1\" pos=\"0 0 0\"/>"
        "</body></worldbody><tendon>"
        "<spatial name=\"t\" stiffness=\"500\" springlength=\"" +
        std::to_string(springlen) +
        "\" solreffriction=\"0.002 1\" solimpfriction=\"0.99 0.999 0.0001\">"
        "<site site=\"s0\"/>";
    double mu = (M == 8) ? 0.1 : 0.15;
    for (int i = 1; i <= M; i++) {
      xml += "<site site=\"p" + std::to_string(i) + "\" capstan=\"" +
             std::to_string(mu) + "\"/>";
    }
    xml += "<site site=\"s1\"/></spatial></tendon></mujoco>";

    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << "M=" << M << " " << error;
    ASSERT_EQ(m->ncap, M);
    MjDataPtr d = MakeData(m);

    // Test slipping in + direction, - direction, and at rest
    for (int dir : {1, -1, 0}) {
      mj_resetData(m.get(), d.get());
      if (dir != 0) {
        d->qvel[0] = -2.0 * dir;
        d->qvel[1] = 2.0 * dir;
        d->qfrc_applied[0] = -1000.0 * dir;
        d->qfrc_applied[1] = 1000.0 * dir;
      }
      mj_forward(m.get(), d.get());
      EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0) << "M=" << M;
      auto T = ReconstructCapstanTensions(m.get(), d.get(), 0);
      ASSERT_EQ(static_cast<int>(T.size()), M + 1);
      for (int b = 0; b < M; b++) {
        mjtNum beta = d->cap_beta[b];
        ASSERT_GT(beta, 0);
        mjtNum ratio = T[b + 1] / T[b];
        mjtNum hi = mju_exp(beta);
        mjtNum lo = mju_exp(-beta);
        if (dir == 1) {
          EXPECT_NEAR(ratio, hi, MjTol(1e-4, 2e-2) * hi)
              << "M=" << M << " b=" << b;
        } else if (dir == -1) {
          EXPECT_NEAR(ratio, lo, MjTol(1e-4, 2e-2) * hi)
              << "M=" << M << " b=" << b;
        } else {
          EXPECT_GE(ratio, lo - MjTol(1e-6, 1e-3));
          EXPECT_LE(ratio, hi + MjTol(1e-6, 1e-3));
        }
      }
    }
  }
}

// Path-reversal invariance under tensionref="mean", and asymmetric bounds for
// tensionref="first" vs "last".
TEST_F(CoreConstraintTest, CapstanTensionRefAndPathReversal) {
  auto make_xml = [](bool reversed, const char* ref) {
    std::string sites = reversed ? "<site site=\"s1\"/>"
                                   "<site site=\"p2\" capstan=\"0.35\"/>"
                                   "<site site=\"p1\" capstan=\"0.25\"/>"
                                   "<site site=\"s0\"/>"
                                 : "<site site=\"s0\"/>"
                                   "<site site=\"p1\" capstan=\"0.25\"/>"
                                   "<site site=\"p2\" capstan=\"0.35\"/>"
                                   "<site site=\"s1\"/>";
    return std::string(R"(
      <mujoco>
        <option timestep="0.002" gravity="0 0 0" iterations="100" tolerance="1e-12"/>
        <worldbody>
          <body name="b0" pos="-1 0 0">
            <joint name="j0" type="slide" axis="-1 0 0"/>
            <geom size="0.05" mass="1"/>
            <site name="s0" pos="0 0 0"/>
          </body>
          <site name="p1" pos="-0.3 0.5 0"/>
          <site name="p2" pos="0.4 -0.4 0"/>
          <body name="b1" pos="1.2 0.2 0">
            <joint name="j1" type="slide" axis="1 0 0"/>
            <geom size="0.05" mass="1.5"/>
            <site name="s1" pos="0 0 0"/>
          </body>
        </worldbody>
        <tendon>
          <spatial name="t" stiffness="400" springlength="1.0" tensionref=")") +
           ref + "\">" + sites + "</spatial></tendon></mujoco>";
  };

  char error[1024];
  // Path-reversal invariance under tensionref="mean"
  MjModelPtr mf = LoadModelFromString(make_xml(false, "mean").c_str(), error,
                                      sizeof(error));
  ASSERT_THAT(mf.get(), NotNull()) << error;
  MjModelPtr mr =
      LoadModelFromString(make_xml(true, "mean").c_str(), error, sizeof(error));
  ASSERT_THAT(mr.get(), NotNull()) << error;
  MjDataPtr df = MakeData(mf);
  MjDataPtr dr = MakeData(mr);
  df->qvel[0] = -0.8;
  df->qvel[1] = 1.1;
  dr->qvel[0] = -0.8;
  dr->qvel[1] = 1.1;
  df->qfrc_applied[0] = -50;
  df->qfrc_applied[1] = 120;
  dr->qfrc_applied[0] = -50;
  dr->qfrc_applied[1] = 120;
  mj_forward(mf.get(), df.get());
  mj_forward(mr.get(), dr.get());

  for (int i = 0; i < mf->nv; i++) {
    // relative: |qacc| is in the hundreds, a few float ulps
    EXPECT_NEAR(df->qacc[i], dr->qacc[i],
                MjTol(1e-9, 1e-4) * std::max(1.0, std::abs(1.0 * df->qacc[i])))
        << "dof " << i;
    EXPECT_NEAR(df->qfrc_constraint[i], dr->qfrc_constraint[i],
                MjTol(1e-8, 1e-3))
        << "dof " << i;
  }
  auto Tf = ReconstructCapstanTensions(mf.get(), df.get(), 0);
  auto Tr = ReconstructCapstanTensions(mr.get(), dr.get(), 0);
  ASSERT_EQ(Tf.size(), 3u);
  ASSERT_EQ(Tr.size(), 3u);
  for (int k = 0; k < 3; k++) {
    EXPECT_NEAR(Tf[k], Tr[2 - k], MjTol(1e-8, 1e-3)) << "seg " << k;
  }

  // tensionref="first" vs "last" anchors T[0] vs T[M] at Tref
  MjModelPtr m_first = LoadModelFromString(make_xml(false, "first").c_str(),
                                           error, sizeof(error));
  MjModelPtr m_last = LoadModelFromString(make_xml(false, "last").c_str(),
                                          error, sizeof(error));
  ASSERT_THAT(m_first.get(), NotNull()) << error;
  ASSERT_THAT(m_last.get(), NotNull()) << error;
  MjDataPtr d_first = MakeData(m_first);
  MjDataPtr d_last = MakeData(m_last);
  d_first->qvel[1] = d_last->qvel[1] = 2.0;
  d_first->qfrc_applied[1] = d_last->qfrc_applied[1] = 500.0;
  mj_forward(m_first.get(), d_first.get());
  mj_forward(m_last.get(), d_last.get());
  auto T_first = ReconstructCapstanTensions(m_first.get(), d_first.get(), 0);
  auto T_last = ReconstructCapstanTensions(m_last.get(), d_last.get(), 0);
  mjtNum Tref_first = d_first->ten_tref[0];
  mjtNum Tref_last = d_last->ten_tref[0];
  EXPECT_EQ(d_first->efc_frictionloss[d_first->ne], 0);
  EXPECT_EQ(d_last->efc_frictionloss[d_last->ne], 0);

  // endpoint tension from the generalized force on the endpoint's own joint:
  // only the end segment touches that body, so qfrc = -T_end * dlength/dq
  auto end_tension = [](const mjModel* m, const mjData* d, int dof) {
    mjtNum J = 0;
    for (int k = 0; k < m->ten_J_rownnz[0]; k++) {
      if (m->ten_J_colind[m->ten_J_rowadr[0] + k] == dof) {
        J = d->ten_J[m->ten_J_rowadr[0] + k];
      }
    }
    EXPECT_GT(std::abs(J), 0.1);
    return -(d->qfrc_passive[dof] + d->qfrc_constraint[dof]) / J;
  };
  EXPECT_NEAR(end_tension(m_first.get(), d_first.get(), 0), Tref_first,
              MjTol(1e-8, 1e-3) * Tref_first);
  EXPECT_NEAR(end_tension(m_last.get(), d_last.get(), 1), Tref_last,
              MjTol(1e-8, 1e-3) * Tref_last);

  // the other end carries the tension amplified by the bends
  EXPECT_GT(end_tension(m_first.get(), d_first.get(), 1), 1.1 * Tref_first);
  EXPECT_LT(end_tension(m_last.get(), d_last.get(), 0), Tref_last / 1.1);

  // With + slip, T grows along the path: anchoring first gives larger T[2]
  EXPECT_GT(T_first[2], T_last[2]);
}

// Spring + actuator cancellation to zero tension and runtime stiffness=0
// cleanly disable capstan friction.
TEST_F(CoreConstraintTest, CapstanZeroTensionAndCancellation) {
  std::string xml =
      MakeCapstanPegXml(R"(gravity="0 0 0")", "-1 0 0", 1, "1 0 0", 1,
                        R"(stiffness="100" springlength="2.0")", 0.6,
                        R"(<actuator><motor tendon="t"/></actuator>)");
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());

  mjtNum T_spring = 100.0 * (d->ten_length[0] - 2.0);
  ASSERT_GT(T_spring, 10.0);
  d->ctrl[0] = T_spring;
  d->qvel[1] = 1.0;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nf, 1);
  EXPECT_NEAR(d->ten_tref[0], 0, MjTol(1e-10, 1e-4));
  EXPECT_EQ(d->efc_state[0], mjCNSTRSTATE_SATISFIED);
  EXPECT_EQ(d->efc_force[0], 0);

  d->ctrl[0] = 0;
  m->tendon_stiffness[0] = 0;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nf, 1);
  EXPECT_EQ(d->ten_tref[0], 0);
  EXPECT_EQ(d->efc_state[0], mjCNSTRSTATE_SATISFIED);
  EXPECT_EQ(d->efc_force[0], 0);
}

// Composition with pull-only cable (springlength="0 L"): slack -> no friction,
// taut -> capstan friction active.
TEST_F(CoreConstraintTest, CapstanCableComposition) {
  std::string xml = MakeCapstanPegXml(
      R"(gravity="0 0 0")", "-1 0 0", 1, "1 0 0", 1,
      R"(stiffness="500" damping="5" springlength="0 3.0")", 0.5);
  char error[1024];
  MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  MjDataPtr d = MakeData(m);

  d->qvel[1] = 1.0;
  mj_forward(m.get(), d.get());
  ASSERT_LT(d->ten_length[0], 3.0);
  ASSERT_EQ(d->nf, 1);
  EXPECT_EQ(d->ten_tref[0], 0);
  EXPECT_EQ(d->efc_state[0], mjCNSTRSTATE_SATISFIED);
  EXPECT_EQ(d->efc_force[0], 0);

  d->qpos[1] = 0.5;
  mj_forward(m.get(), d.get());
  ASSERT_GT(d->ten_length[0], 3.0);
  EXPECT_GT(d->ten_tref[0], 10.0);
  EXPECT_EQ(d->efc_state[0], mjCNSTRSTATE_CONE);
  EXPECT_GT(std::abs(d->efc_force[0]), 1.0);
}

// Multiple frictional tendons sharing bodies plus contacts (pyramidal and
// elliptic): Newton, CG, and PGS agree across dense and sparse Jacobians.
TEST_F(CoreConstraintTest, CapstanMultipleTendonsAndContacts) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" iterations="400" tolerance="1e-11"/>
    <worldbody>
      <geom type="plane" size="5 5 0.1"/>
      <body name="base" pos="0 0 0.25">
        <freejoint/>
        <geom type="box" size="0.2 0.2 0.25" mass="2"/>
        <site name="p_flex" pos="0.15 0 0.15"/>
        <site name="p_ext" pos="-0.15 0 0.15"/>
        <body name="arm" pos="0 0 0.25">
          <joint name="elbow" type="hinge" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 0.4" size="0.04" mass="0.5"/>
          <site name="a_flex" pos="0.05 0 0.3"/>
          <site name="a_ext" pos="-0.05 0 0.3"/>
        </body>
      </body>
      <site name="w_flex" pos="0.5 0 0.2"/>
      <site name="w_ext" pos="-0.5 0 0.2"/>
    </worldbody>
    <tendon>
      <spatial name="flexor" stiffness="200" springlength="0.4">
        <site site="w_flex"/>
        <site site="p_flex" capstan="0.4"/>
        <site site="a_flex"/>
      </spatial>
      <spatial name="extensor" stiffness="200" springlength="0.4">
        <site site="w_ext"/>
        <site site="p_ext" capstan="0.3"/>
        <site site="a_ext"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->ncap, 2);

  for (int cone : {mjCONE_PYRAMIDAL, mjCONE_ELLIPTIC}) {
    m->opt.cone = cone;
    m->opt.solver = mjSOL_NEWTON;
    m->opt.jacobian = mjJAC_SPARSE;
    MjDataPtr ref = MakeData(m);
    ref->qpos[2] = 0.245;  // slight floor contact
    ref->qvel[6] = 1.2;    // moving elbow
    mj_forward(m.get(), ref.get());
    ASSERT_GT(ref->ncon, 0);
    ASSERT_EQ(ref->nf, 2);

    for (int solver : {mjSOL_NEWTON, mjSOL_CG, mjSOL_PGS}) {
      for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
        m->opt.solver = solver;
        m->opt.jacobian = jac;
        MjDataPtr d = MakeData(m);
        d->qpos[2] = 0.245;
        d->qvel[6] = 1.2;
        mj_forward(m.get(), d.get());
        EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0)
            << "cone=" << cone << " solver=" << solver << " jac=" << jac;
        mjtNum tol =
            (solver == mjSOL_PGS)
                ? MjTol(1e-3, 2e-2)
                : (solver == mjSOL_CG ? MjTol(1e-5, 5e-3) : MjTol(1e-9, 1e-4));
        for (int i = 0; i < m->nv; i++) {
          mjtNum scale = std::max<mjtNum>(1.0, mju_abs(ref->qacc[i]));
          EXPECT_NEAR(d->qacc[i] / scale, ref->qacc[i] / scale, tol)
              << "cone=" << cone << " solver=" << solver << " jac=" << jac
              << " dof=" << i;
        }
      }
    }
  }
}

// Islands vs monolithic agreement (multi-tree capstan tendon + second
// independent capstan island), plus noslip leaving capstan rows intact.
TEST_F(CoreConstraintTest, CapstanSolversIslandsAndNoSlip) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -10" iterations="300" tolerance="1e-11"/>
    <worldbody>
      <!-- Island A: two trees coupled by a 2-bend capstan tendon -->
      <body name="a0" pos="-1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1.0"/>
        <site name="sa0" pos="0 0 0"/>
      </body>
      <site name="pa1" pos="-0.3 0 0.8"/>
      <site name="pa2" pos="0.3 0 0.8"/>
      <body name="a1" pos="1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="2.5"/>
        <site name="sa1" pos="0 0 0"/>
      </body>
      <!-- Island B: independent 1-bend capstan rig -->
      <body name="b0" pos="5 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1.5"/>
        <site name="sb0" pos="0 0 0"/>
      </body>
      <site name="pb" pos="6 0 1"/>
      <site name="sb1" pos="7 0 0"/>
    </worldbody>
    <tendon>
      <spatial name="ta" stiffness="800" springlength="2.0">
        <site site="sa0"/>
        <site site="pa1" capstan="0.4"/>
        <site site="pa2" capstan="0.3"/>
        <site site="sa1"/>
      </spatial>
      <spatial name="tb" stiffness="600" springlength="2.0">
        <site site="sb0"/>
        <site site="pb" capstan="0.5"/>
        <site site="sb1"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  // Monolithic Newton reference
  m->opt.disableflags |= mjDSBL_ISLAND;
  m->opt.solver = mjSOL_NEWTON;
  m->opt.jacobian = mjJAC_SPARSE;
  MjDataPtr d_mono = MakeData(m);
  d_mono->qvel[1] = 1.5;
  d_mono->qvel[2] = -0.8;
  mj_forward(m.get(), d_mono.get());
  ASSERT_EQ(d_mono->nf, 3);

  // Island mode: trees of tendon A must land in one island, separate from B
  m->opt.disableflags &= ~mjDSBL_ISLAND;
  for (int solver : {mjSOL_NEWTON, mjSOL_CG, mjSOL_PGS}) {
    for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
      m->opt.solver = solver;
      m->opt.jacobian = jac;
      m->opt.noslip_iterations = (solver == mjSOL_NEWTON) ? 5 : 0;
      MjDataPtr d = MakeData(m);
      d->qvel[1] = 1.5;
      d->qvel[2] = -0.8;
      mj_forward(m.get(), d.get());
      EXPECT_EQ(d->nisland, 2);
      EXPECT_EQ(d->tree_island[0], d->tree_island[1]);
      EXPECT_NE(d->tree_island[0], d->tree_island[2]);
      mjtNum tol =
          (solver == mjSOL_PGS) ? MjTol(1e-3, 1e-2) : MjTol(1e-7, 2e-3);
      for (int i = 0; i < m->nv; i++) {
        mjtNum scale = std::max<mjtNum>(1.0, mju_abs(d_mono->qacc[i]));
        EXPECT_NEAR(d->qacc[i] / scale, d_mono->qacc[i] / scale, tol)
            << "solver=" << solver << " jac=" << jac << " dof=" << i;
      }
    }
  }
}

// Integrators (discrete, implicitfast) and per-segment cfrc_ext balance via
// mj_rnePostConstraint.
TEST_F(CoreConstraintTest, CapstanIntegratorsAndCfrcExt) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -10" iterations="100" tolerance="1e-12"/>
    <worldbody>
      <body name="b0" pos="-1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1"/>
        <site name="s0" pos="0 0 0"/>
      </body>
      <body name="peg_body" pos="0 0 1">
        <joint name="peg_x" type="slide" axis="1 0 0" stiffness="500"/>
        <joint name="peg_z" type="slide" axis="0 0 1" stiffness="500"/>
        <geom size="0.05" mass="1"/>
        <site name="peg" pos="0 0 0"/>
      </body>
      <body name="b1" pos="1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="3"/>
        <site name="s1" pos="0 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" stiffness="1000" damping="5" springlength="2.0">
        <site site="s0"/>
        <site site="peg" capstan="0.5"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;

  for (int integ : {mjINT_EULER, mjINT_IMPLICITFAST, mjINT_DISCRETE}) {
    m->opt.integrator = integ;
    MjDataPtr d = MakeData(m);
    for (int step = 0; step < 50; step++) {
      mj_step(m.get(), d.get());
    }
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0) << "integ=" << integ;
    for (int i = 0; i < m->nv; i++) {
      EXPECT_FALSE(mju_isBad(d->qvel[i])) << "integ=" << integ;
    }

    // per-segment cfrc_ext: the peg is pulled toward s0 and s1 by the tensions
    // of the segments on either side of the bend
    mj_forward(m.get(), d.get());
    mj_rnePostConstraint(m.get(), d.get());
    int peg_id = mj_name2id(m.get(), mjOBJ_BODY, "peg_body");
    ASSERT_GT(peg_id, 0);
    auto T = ReconstructCapstanTensions(m.get(), d.get(), 0);
    ASSERT_GT(std::abs(T[1] - T[0]), 1.0);
    const mjtNum* xpeg =
        d->site_xpos + 3 * mj_name2id(m.get(), mjOBJ_SITE, "peg");
    mjtNum u0[3], u1[3], frc[3];
    mju_sub3(u0, d->site_xpos + 3 * mj_name2id(m.get(), mjOBJ_SITE, "s0"),
             xpeg);
    mju_sub3(u1, d->site_xpos + 3 * mj_name2id(m.get(), mjOBJ_SITE, "s1"),
             xpeg);
    mju_normalize3(u0);
    mju_normalize3(u1);
    for (int k = 0; k < 3; k++) {
      frc[k] = T[0] * u0[k] + T[1] * u1[k];
      EXPECT_NEAR(d->cfrc_ext[6 * peg_id + 3 + k], frc[k], MjTol(1e-6, 1e-2))
          << "integ=" << integ << " k=" << k;
    }
    EXPECT_GT(std::abs(frc[0]), 0.5);
    // Exact RNE balance on Euler and implicitfast (discrete shifts qacc by the
    // implicit h^2*K spring metric, which is not in explicit qfrc_jnt).
    if (integ != mjINT_DISCRETE) {
      for (int dof = 0; dof < m->nv; dof++) {
        int body = m->dof_bodyid[dof];
        mjtNum tau_int = mju_dot(d->cdof + 6 * dof, d->cfrc_int + 6 * body, 6);
        mjtNum qfrc_jnt = -m->jnt_stiffness[m->dof_jntid[dof]] *
                          (d->qpos[m->jnt_qposadr[m->dof_jntid[dof]]] -
                           m->qpos_spring[m->jnt_qposadr[m->dof_jntid[dof]]]);
        EXPECT_NEAR(tau_int, qfrc_jnt, MjTol(1e-7, 5e-3))
            << "integ=" << integ << " dof=" << dof;
      }
    }
  }
}

// Runtime edits to wrap_capstan: raising a site compiled with capstan=0 to >0
// on a frictional tendon must not write past the compiled capstan arrays (extra
// bends are ignored); zeroing and restoring a compiled bend works cleanly.
TEST_F(CoreConstraintTest, CapstanRuntimeWrapCapstanEdit) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -10"/>
    <worldbody>
      <body name="b0" pos="-1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1"/>
        <site name="s0" pos="0 0 0"/>
      </body>
      <site name="p0" pos="-0.4 0 0.8"/>
      <site name="p1" pos="0.0 0 1.0"/>
      <site name="p2" pos="0.4 0 0.8"/>
      <body name="b1" pos="1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="2"/>
        <site name="s1" pos="0 0 0"/>
      </body>
    </worldbody>
    <tendon>
      <!-- Only p1 is compiled with capstan > 0 (tendon_capnum = 1). -->
      <spatial name="t" stiffness="500" springlength="2.0">
        <site site="s0"/>
        <site site="p0"/>
        <site site="p1" capstan="0.4"/>
        <site site="p2"/>
        <site site="s1"/>
      </spatial>
    </tendon>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->ncap, 1);
  ASSERT_EQ(m->tendon_capnum[0], 1);
  MjDataPtr d = MakeData(m);

  // Baseline with compiled bend active
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nf, 1);
  const mjtNum qacc0 = d->qacc[0];
  const mjtNum qacc1 = d->qacc[1];

  // Zeroing the compiled bend disables friction (no rows); restoring matches
  m->wrap_capstan[2] = 0;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->nf, 0);
  m->wrap_capstan[2] = 0.4;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->nf, 1);
  EXPECT_EQ(d->qacc[0], qacc0);
  EXPECT_EQ(d->qacc[1], qacc1);

  // turning angle at interior site k of the path s0, p0, p1, p2, s1
  auto site_angle = [&](int k) {
    const char* names[] = {"s0", "p0", "p1", "p2", "s1"};
    mjtNum x[5][3];
    for (int i = 0; i < 5; i++) {
      int id = mj_name2id(m.get(), mjOBJ_SITE, names[i]);
      mju_copy3(x[i], d->site_xpos + 3 * id);
    }
    mjtNum a[3], b[3];
    mju_sub3(a, x[k], x[k - 1]);
    mju_sub3(b, x[k + 1], x[k]);
    mju_normalize3(a);
    mju_normalize3(b);
    return std::acos(mju_dot3(a, b));
  };
  EXPECT_NEAR(d->cap_beta[0], 0.4 * site_angle(2), MjTol(1e-12, 1e-5));

  // the slot goes to the first interior site with positive capstan in path
  // order: raising p0 moves friction from p1 to p0
  m->wrap_capstan[1] = 0.5;
  mj_forward(m.get(), d.get());
  EXPECT_EQ(d->nf, 1);
  EXPECT_NEAR(d->cap_beta[0], 0.5 * site_angle(1), MjTol(1e-12, 1e-5));
  EXPECT_GT(std::abs(site_angle(1) - site_angle(2)), 0.1);
  m->wrap_capstan[1] = 0;
  mj_forward(m.get(), d.get());
  EXPECT_NEAR(d->cap_beta[0], 0.4 * site_angle(2), MjTol(1e-12, 1e-5));

  // Raising sites compiled with capstan=0 (and even an endpoint) beyond
  // tendon_capnum must never write out of bounds or emit > tendon_capnum rows.
  m->wrap_capstan[0] = 0.3;  // endpoint: ignored
  m->wrap_capstan[1] = 0.5;
  m->wrap_capstan[3] = 0.6;
  m->wrap_capstan[4] = 0.3;  // endpoint: ignored
  mj_forward(m.get(), d.get());
  mj_rnePostConstraint(m.get(), d.get());
  EXPECT_LE(d->nf, 1);
  EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
  for (int step = 0; step < 5; step++) {
    mj_step(m.get(), d.get());
  }
  EXPECT_LE(d->nf, 1);
  EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
}

double CapViol(double b, double a, double c, double f, double u = 0) {
  double e = std::exp(-b), d = -std::expm1(-b), A = std::abs(a),
         F = std::abs(f);
  double q = u ? std::numeric_limits<mjtNum>::epsilon() : 0;
  auto r = [](double v, double s, double t) { return s > 0 ? (v - t) / s : 0; };
  if (e > 0.5)
    return std::max({0.0, r(e * f - d * a, d * A + e * F, q * (d * u + e * F)),
                     r(-f - d * a, F + d * A, q * (F + d * u))});
  return std::max({0.0, r(e * c - a, A + e * std::abs(c), q * (1 + e) * u),
                   r(e * a - c, std::abs(c) + e * A, q * (1 + e) * u)});
}

// Brute-force minimizer of 0.5*f'*A*f + x'*f over the capstan polytope, in
// double precision, by enumeration of all faces. Returns the minimal objective
// and writes the minimizer to fopt.
double CapstanOracle(int M, const double* beta, const double* weight,
                     double Tref, const double* x, const double* A,
                     double* fopt) {
  const int N = M + 1;
  double w[mjMAXCAPBEND + 1], wsum = 0;
  w[0] = std::max(0.0, 1 - weight[0]);
  for (int g = 1; g < M; g++) w[g] = std::max(0.0, weight[g - 1] - weight[g]);
  w[M] = std::max(0.0, weight[M - 1]);
  for (int g = 0; g < N; g++) wsum += w[g];
  for (int g = 0; g < N; g++) w[g] = wsum > mjMINVAL ? w[g] / wsum : 1.0 / N;

  double best = std::numeric_limits<double>::infinity();
  int nface = 1;
  for (int m = 0; m < M; m++) nface *= 3;
  for (int code = 0; code < nface; code++) {
    // bend m is free (0), at its upper (1) or lower (2) ratio bound;
    // zero-angle bends are always linked with ratio 1
    int act[mjMAXCAPBEND], c = code;
    bool skip = false;
    for (int m = 0; m < M; m++) {
      act[m] = c % 3;
      c /= 3;
      skip = skip || (beta[m] <= 0 && act[m]);
    }
    if (skip) continue;

    // clusters of tensions joined by linked bends, log-scaled basis u
    int cid[mjMAXCAPBEND + 1], G = 1;
    double logu[mjMAXCAPBEND + 1], u[mjMAXCAPBEND + 1];
    cid[0] = 0;
    logu[0] = 0;
    for (int g = 1; g < N; g++) {
      int m = g - 1;
      if (beta[m] <= 0 || act[m]) {
        cid[g] = cid[g - 1];
        double b = beta[m] <= 0 ? 0 : beta[m];
        logu[g] = logu[g - 1] + (act[m] == 2 ? -b : b);
      } else {
        cid[g] = G++;
        logu[g] = 0;
      }
    }
    for (int k = 0; k < G; k++) {
      double top = -std::numeric_limits<double>::infinity();
      for (int g = 0; g < N; g++) {
        if (cid[g] == k) top = std::max(top, logu[g]);
      }
      for (int g = 0; g < N; g++) {
        if (cid[g] == k) u[g] = std::exp(logu[g] - top);
      }
    }

    // jumps f = DU*tau, constraint a'*tau = Tref
    double DU[mjMAXCAPBEND][mjMAXCAPBEND + 1] = {};
    double a[mjMAXCAPBEND + 1] = {};
    for (int g = 0; g < N; g++) a[cid[g]] += w[g] * u[g];
    for (int m = 0; m < M; m++) {
      DU[m][cid[m + 1]] += u[m + 1];
      DU[m][cid[m]] -= u[m];
    }

    // KKT system of the face, Gaussian elimination with partial pivoting
    const int n = G + 1;
    double K[mjMAXCAPBEND + 2][mjMAXCAPBEND + 3] = {};
    for (int i = 0; i < G; i++) {
      for (int j = 0; j < G; j++) {
        for (int m = 0; m < M; m++) {
          for (int l = 0; l < M; l++) {
            K[i][j] += DU[m][i] * A[m * M + l] * DU[l][j];
          }
        }
      }
      for (int m = 0; m < M; m++) K[i][n] -= DU[m][i] * x[m];
      K[i][G] = K[G][i] = a[i];
    }
    K[G][n] = Tref;
    bool singular = false;
    for (int i = 0; i < n && !singular; i++) {
      int p = i;
      for (int r = i + 1; r < n; r++) {
        if (std::abs(K[r][i]) > std::abs(K[p][i])) p = r;
      }
      for (int j = 0; j <= n; j++) std::swap(K[i][j], K[p][j]);
      if (std::abs(K[i][i]) < 1e-300) {
        singular = true;
        break;
      }
      for (int r = 0; r < n; r++) {
        if (r == i) continue;
        double s = K[r][i] / K[i][i];
        for (int j = i; j <= n; j++) K[r][j] -= s * K[i][j];
      }
    }
    if (singular) continue;

    // tensions, feasibility of the free bends in the e^-beta form
    double T[mjMAXCAPBEND + 1], sc = Tref;
    for (int g = 0; g < N; g++) {
      T[g] = K[cid[g]][n] / K[cid[g]][cid[g]] * u[g];
      sc = std::max(sc, std::abs(T[g]));
    }
    bool feasible = true;
    for (int g = 0; g < N; g++) feasible = feasible && T[g] >= -1e-9 * sc;
    for (int m = 0; m < M; m++) {
      if (beta[m] > 0 && !act[m]) {
        feasible &= CapViol(beta[m], T[m], T[m + 1], T[m + 1] - T[m]) <= 1e-9;
      }
    }
    if (!feasible) continue;

    double f[mjMAXCAPBEND], obj = 0;
    for (int m = 0; m < M; m++) f[m] = T[m + 1] - T[m];
    for (int m = 0; m < M; m++) {
      obj += x[m] * f[m];
      for (int l = 0; l < M; l++) obj += 0.5 * f[m] * A[m * M + l] * f[l];
    }
    if (obj < best) {
      best = obj;
      for (int m = 0; m < M; m++) fopt[m] = f[m];
    }
  }
  return best;
}

// Largest relative violation of positive tensions and ratio bounds across all
// active capstan blocks.
double CapstanInfeasibility(const mjModel* m, const mjData* d) {
  double worst = 0;
  for (int t = 0; t < m->ntendon; t++) {
    int M = m->tendon_capnum[t];
    if (!M) continue;
    double f[mjMAXCAPBEND] = {};
    auto T = ReconstructCapstanTensions(m, d, t, f);
    double sc = std::max<double>(1.0, d->ten_tref[t]), v = 0;
    for (mjtNum tg : T) {
      sc = std::max<double>(sc, std::abs(tg));
      v = std::max<double>(v, -tg);
    }
    int adr = m->tendon_capadr[t];
    for (int k = 0; k < M; k++) {
      worst = std::max(worst, CapViol(d->cap_beta[adr + k], T[k], T[k + 1],
                                      f[k], (M + 1) * sc));
    }
    worst = std::max(worst, v / sc);
  }
  return worst;
}

// PGS, which solves capstan blocks with their dense metric, keeps the tension
// ratios within their bounds and converges to the Newton solution, on a tendon
// with a nearly straight frictional site and on one with large bend exponents.
TEST_F(CoreConstraintTest, CapstanPgsDenseMetric) {
  static constexpr char xml_straight[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="0.1"/>
        <site name="s0"/>
      </body>
      <body pos="1 1e-14 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="0.1"/>
        <site name="s1"/>
      </body>
      <body pos="2 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="0.1"/>
        <site name="s2"/>
      </body>
      <body pos="2.5 0.6 0">
        <joint type="slide" axis="0 1 0"/>
        <geom size="0.02" mass="0.1"/>
        <site name="s3"/>
      </body>
      <body pos="3.2 0.2 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="0.2"/>
        <site name="s4"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" springlength="0.5" stiffness="100" damping="1"
               tensionref="mean" solreffriction="0.004 1"
               solimpfriction="0.99 0.995 0.001">
        <site site="s0"/>
        <site site="s1" capstan="0.5"/>
        <site site="s2" capstan="1.2"/>
        <site site="s3" capstan="0.8"/>
        <site site="s4"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  static constexpr char xml_large_beta[] = R"(
  <mujoco>
    <worldbody>
      <body pos="0 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="0.1"/>
        <site name="s0"/>
      </body>
      <body pos="0.5 0.5 0">
        <joint type="slide" axis="0 1 0"/>
        <geom size="0.02" mass="0.05"/>
        <site name="s1"/>
      </body>
      <body pos="1 0 0">
        <joint type="slide" axis="0 1 0"/>
        <geom size="0.02" mass="0.05"/>
        <site name="s2"/>
      </body>
      <body pos="1.5 0.5 0">
        <joint type="slide" axis="0 1 0"/>
        <geom size="0.02" mass="0.05"/>
        <site name="s3"/>
      </body>
      <body pos="2 0 0">
        <joint type="slide" axis="1 0 0"/>
        <geom size="0.02" mass="0.1"/>
        <site name="s4"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" springlength="0.5" stiffness="10" damping="0.1"
               tensionref="first" solreffriction="0.004 1"
               solimpfriction="0.99 0.995 0.001">
        <site site="s0"/>
        <site site="s1" capstan="15"/>
        <site site="s2" capstan="18"/>
        <site site="s3" capstan="15"/>
        <site site="s4"/>
      </spatial>
    </tendon>
  </mujoco>
  )";
  const bool single = std::numeric_limits<mjtNum>::epsilon() > 1e-10;
  const double tol = MjTol(1e-6, 1e-3);

  // force agreement is limited by the conditioning of tension ratios up to e^28
  const double ftol = MjTol(1e-5, 1e-3);
  for (const char* xml : {xml_straight, xml_large_beta}) {
    const bool straight = xml == xml_straight;

    // float32 Newton does not converge with tension ratios up to e^28
    if (single && !straight) continue;
    char error[1024];
    MjModelPtr mn = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(mn, NotNull()) << error;
    MjModelPtr mp(mj_copyModel(nullptr, mn.get()));
    mn->opt.solver = mjSOL_NEWTON;
    mp->opt.solver = mjSOL_PGS;
    for (mjModel* m : {mn.get(), mp.get()}) {
      m->opt.tolerance = single ? 1e-6 : 1e-12;
      m->opt.iterations = 5000;
      m->opt.jacobian = mjJAC_DENSE;
    }
    MjDataPtr dn(mj_makeData(mn.get()));
    MjDataPtr dp(mj_makeData(mp.get()));
    uint64_t rng = 99;
    auto uniform = [&rng](double lo, double hi) {
      rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
      return lo + (hi - lo) * ((rng >> 11) & ((1ULL << 53) - 1)) /
                      static_cast<double>(1ULL << 53);
    };
    for (int trial = 0; trial < 30; trial++) {
      for (int i = 0; i < mn->nv; i++) {
        dn->qvel[i] = dp->qvel[i] = uniform(-5, 5);
        dn->qfrc_applied[i] = dp->qfrc_applied[i] = uniform(-500, 500);
      }
      mj_forward(mp.get(), dp.get());
      EXPECT_LE(CapstanInfeasibility(mp.get(), dp.get()), tol)
          << (straight ? "straight" : "large beta") << " trial " << trial;
      mj_forward(mn.get(), dn.get());
      ASSERT_EQ(dn->nefc, dp->nefc);
      double df = 0, fmax = 1;
      for (int i = 0; i < dn->nefc; i++) {
        df = std::max(df, std::abs(1.0 * dp->efc_force[i] - dn->efc_force[i]));
        fmax = std::max(fmax, std::abs(1.0 * dn->efc_force[i]));
      }
      EXPECT_LE(df / fmax, ftol)
          << (straight ? "straight" : "large beta") << " trial " << trial;
    }
  }
}

// End-to-end PGS capstan invariants: band-brake with tiny Tref and fast drum
// slip, plus M=4 chain feasibility, monotone dual cost, and Newton parity.
TEST_F(CoreConstraintTest, CapstanPgsMajorisedInvariants) {
  const bool single = std::numeric_limits<mjtNum>::epsilon() > 1e-10;
  const double tol = MjTol(1e-9, 1e-4);

  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.0005" gravity="0 0 0" solver="PGS"/>
    <default>
      <geom contype="0" conaffinity="0"/>
    </default>
    <worldbody>
      <site name="side" pos="0 0 1.35"/>
      <site name="s_anchor" pos="-0.25 0 0.38"/>
      <body pos="0 0 1.0">
        <inertial pos="0 0 0" mass="16" diaginertia="0.5 0.5 0.5"/>
        <joint type="hinge" axis="0 1 0"/>
        <geom name="drum_g" type="cylinder" euler="90 0 0" size="0.25 0.05"/>
      </body>
      <body pos="0.25 0 0.38">
        <joint type="slide" axis="0 0 1"/>
        <geom type="box" size="0.03 0.03 0.03" mass="0.5"/>
        <site name="s_pull"/>
      </body>
    </worldbody>
    <tendon>
      <spatial springlength="0 2.025389163397448" stiffness="100">
        <site site="s_anchor"/>
        <geom geom="drum_g" sidesite="side" capstan="0.25"/>
        <site site="s_pull"/>
      </spatial>
    </tendon>
  </mujoco>)";
  char error[1024] = "";
  MjModelPtr mp = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(mp, NotNull()) << error;
  MjModelPtr mn(mj_copyModel(nullptr, mp.get()));
  mn->opt.solver = mjSOL_NEWTON;
  MjDataPtr dp = MakeData(mp), dn = MakeData(mn);
  for (double w0 : {10.0, 500.0}) {
    mj_resetData(mp.get(), dp.get());
    mj_resetData(mn.get(), dn.get());
    dp->qvel[0] = dn->qvel[0] = w0;
    mj_forward(mp.get(), dp.get());
    mj_forward(mn.get(), dn.get());
    ASSERT_GT(dp->nefc, 0);
    auto T = ReconstructCapstanTensions(mp.get(), dp.get(), 0);
    EXPECT_GT(T[0], 0) << "w0=" << w0;
    EXPECT_GT(T[1], 0) << "w0=" << w0;
    double f = dp->efc_force[0], fn = dn->efc_force[0];
    EXPECT_NEAR(f, fn, tol * std::max<double>(dp->ten_tref[0], std::abs(fn)))
        << "w0=" << w0;
    EXPECT_LE(CapstanInfeasibility(mp.get(), dp.get()), tol) << "w0=" << w0;
  }

  // Multi-bend M=4 chain under mean/first/last: monotone dual cost and Newton
  // parity.
  static constexpr char kChainFmt[] = R"(
  <mujoco>
    <option gravity="0 0 -9.81" integrator="Euler"/>
    <worldbody>
      <body pos="0 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.02" mass="2"/>
        <site name="s0"/>
      </body>
      <body pos="0.3 0 0.8">
        <joint type="slide" axis="0 0 1"/>
        <geom size="0.02" mass="0.2"/>
        <site name="s1"/>
      </body>
      <body pos="0.6 0 0.4">
        <joint type="slide" axis="0 0 1"/>
        <geom size="0.02" mass="0.2"/>
        <site name="s2"/>
      </body>
      <body pos="0.9 0 0.8">
        <joint type="slide" axis="0 0 1"/>
        <geom size="0.02" mass="0.2"/>
        <site name="s3"/>
      </body>
      <body pos="1.2 0 0.4">
        <joint type="slide" axis="0 0 1"/>
        <geom size="0.02" mass="0.2"/>
        <site name="s4"/>
      </body>
      <body pos="1.5 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.02" mass="1"/>
        <site name="s5"/>
      </body>
    </worldbody>
    <tendon>
      <spatial stiffness="2000" damping="5" springlength="0 2.0"
               tensionref="%s" solreffriction="0.004 1">
        <site site="s0"/>
        <site site="s1" capstan="0.4"/>
        <site site="s2" capstan="0.6"/>
        <site site="s3" capstan="0.5"/>
        <site site="s4" capstan="0.3"/>
        <site site="s5"/>
      </spatial>
    </tendon>
  </mujoco>)";
  for (const char* tref : {"mean", "first", "last"}) {
    char cxml[2048];
    std::snprintf(cxml, sizeof(cxml), kChainFmt, tref);
    MjModelPtr m = LoadModelFromString(cxml, error, sizeof(error));
    ASSERT_THAT(m, NotNull()) << error;
    m->opt.jacobian = mjJAC_DENSE;
    m->opt.disableflags |= mjDSBL_WARMSTART;
    MjDataPtr ref = MakeData(m);
    m->opt.solver = mjSOL_NEWTON;
    m->opt.iterations = 200;
    m->opt.tolerance = single ? 1e-6 : 1e-12;
    ref->qvel[0] = 0.8;
    ref->qvel[5] = -0.4;
    mj_forward(m.get(), ref.get());

    m->opt.solver = mjSOL_PGS;
    m->opt.tolerance = 0;
    MjDataPtr d = MakeData(m);
    double prev_dual = std::numeric_limits<double>::infinity();
    for (int k : {1, 2, 5, 10, 20, 50, 100, 250}) {
      m->opt.iterations = k;
      mj_resetData(m.get(), d.get());
      d->qvel[0] = 0.8;
      d->qvel[5] = -0.4;
      mj_forward(m.get(), d.get());
      EXPECT_LE(CapstanInfeasibility(m.get(), d.get()), tol)
          << tref << " k=" << k;
      int nstat = std::min(d->solver_niter[0], mjNSOLVER);
      for (int it = 0; it < nstat; it++) {
        EXPECT_GE(d->solver[it].improvement, 0)
            << tref << " k=" << k << " it=" << it;
      }
      double dual = 0, dmag = 0;
      for (int r = 0; r < d->nefc; r++) {
        double arf = 0;
        for (int j = 0; j < d->nefc; j++) {
          arf += (double)d->efc_AR[r * d->nefc + j] * (double)d->efc_force[j];
        }
        dual += (double)d->efc_force[r] * ((double)d->efc_b[r] + 0.5 * arf);
        dmag += std::abs((double)d->efc_force[r] * (double)d->efc_b[r]) +
                std::abs((double)d->efc_force[r] * arf);
      }
      if (k > 1) {
        EXPECT_LE(dual, prev_dual + MjTol(1e-8, 1e-3) * (dmag + 1.0))
            << tref << " k=" << k;
      }
      prev_dual = dual;
    }
    double df = 0, fn = 1;
    for (int r = 0; r < ref->nefc; r++) {
      df = std::max(df, std::abs(1.0 * d->efc_force[r] - ref->efc_force[r]));
      fn = std::max(fn, std::abs(1.0 * ref->efc_force[r]));
    }
    EXPECT_LE(df / fn, MjTol(1e-6, 1e-3)) << tref;
  }
}

// PGS termination on a stiff two-idler belt near saturation and parity with
// Newton on strongly attenuated M=2 and M=3 chains (no wrong-sign freeze).
TEST_F(CoreConstraintTest, CapstanPgsNoDeadbandOrWobbleCycle) {
  constexpr bool single = sizeof(mjtNum) == sizeof(float);
  const double tol = MjTol(1e-12, 1e-5);

  // Small-inertia two-idler belt near saturation (high inertiaScale, large
  // residual): check tight-tol termination with non-negative, non-spiking
  // improvement and Newton parity in both single and double precision.
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.002" integrator="implicit" gravity="0 0 -9.81"/>
    <default><geom contype="0" conaffinity="0"/></default>
    <worldbody>
      <body pos="-0.30 0 0.50">
        <joint name="s" type="hinge" axis="0 -1 0" armature="0.001"/>
        <geom name="dA" type="cylinder" size=".08 .02" zaxis="0 1 0" mass=".5"/>
        <geom name="dB" type="cylinder" size=".08 .02" zaxis="0 1 0" mass=".5"/>
        <site name="aA" pos="-0.027339445047 0 0.075183473879"/>
        <site name="aB" pos="-0.027339445047 0 -0.075183473879"/>
      </body>
      <body pos="0.25 0 0.70">
        <joint name="i1" type="hinge" axis="0 -1 0"/>
        <geom name="g1" type="cylinder" size=".08 .02" zaxis="0 1 0" mass="1"/>
      </body>
      <body pos="0.25 0 0.30">
        <joint name="i2" type="hinge" axis="0 -1 0"/>
        <geom name="g2" type="cylinder" size=".08 .02" zaxis="0 1 0" mass="1"/>
      </body>
      <site name="side1" pos="0.33 0 0.84"/>
      <site name="side2" pos="0.39 0 0.22"/>
      <site name="eye" pos="0.1662729495 0 0.2453211099"/>
    </worldbody>
    <tendon>
      <spatial stiffness="2000" springlength="0 11.88069725541991"
               tensionref="mean" solreffriction="0.004 1"
               solimpfriction="0.9 0.95">
        <site site="aA"/><geom geom="dA" turns="10"/>
        <geom geom="g1" sidesite="side1" capstan="0.5"/>
        <geom geom="g2" sidesite="side2" capstan="0.5"/>
        <site site="eye"/><site site="aB"/><geom geom="dB" turns="-10"/>
        <site site="eye"/>
      </spatial>
    </tendon>
    <actuator>
      <velocity joint="s" kv="50"/>
      <motor joint="i1"/>
      <motor joint="i2"/>
    </actuator>
  </mujoco>)";
  char error[1024] = "";
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m, NotNull()) << error;
  m->opt.iterations = 100;
  m->opt.disableflags |= mjDSBL_WARMSTART;
  MjDataPtr dn = MakeData(m);
  m->opt.solver = mjSOL_NEWTON;
  m->opt.tolerance = single ? 1e-7f : 1e-13;
  dn->ctrl[0] = 5;
  dn->ctrl[2] = -2;
  mj_forward(m.get(), dn.get());

  m->opt.solver = mjSOL_PGS;
  m->opt.tolerance = single ? 1e-6f : 1e-12;
  MjDataPtr dp = MakeData(m);
  dp->ctrl[0] = 5;
  dp->ctrl[2] = -2;
  mj_forward(m.get(), dp.get());
  int nit = dp->solver_niter[0];
  EXPECT_LT(nit, 80);
  EXPECT_LT(dp->solver[nit - 1].improvement, m->opt.tolerance);
  for (int it = 0; it < nit; it++) {
    EXPECT_GE(dp->solver[it].improvement, 0) << "it=" << it;
  }
  EXPECT_LE(CapstanInfeasibility(m.get(), dp.get()), tol);
  double dq = 0, qn = 1;
  for (int i = 0; i < m->nv; i++) {
    dq = std::max(dq, std::abs(double(dp->qacc[i] - dn->qacc[i])));
    qn = std::max(qn, std::abs(double(dn->qacc[i])));
  }
  EXPECT_LE(dq / qn, MjTol(1e-6, 1e-4));

  // Also test dynamic steps (warm-started) hit zero maxiter loops.
  m->opt.disableflags &= ~mjDSBL_WARMSTART;
  for (int s = 0; s < 50; s++) {
    mj_step(m.get(), dp.get());
    EXPECT_LT(dp->solver_niter[0], 100) << "step=" << s;
    EXPECT_LE(CapstanInfeasibility(m.get(), dp.get()), tol) << "step=" << s;
  }

  // Strongly attenuated M=2 and M=3 chains (local-tension scaling prevents
  // freezing downstream bends at the wrong sign after a limit reverses slip).
  auto check_atten = [&](int M, double mu_up, mjtNum qp, mjtNum qv) {
    std::string body = R"(<site name="s0"/><site name="s1" pos="0 1 0"/>)";
    std::string path = R"(<site site="s0"/><site site="s1" capstan=")" +
                       std::to_string(mu_up) + "\"/>";
    const char* pos[2][2] = {{"1 1 0", "1 0 0"}, {"1 2 0", "2 2 0"}};
    const char* axis[2][2] = {{"1 0 0", "0 -1 0"}, {"0 1 0", "1 0 0"}};
    for (int k = 0; k < M - 1; k++) {
      std::string sn = "s" + std::to_string(k + 2);
      body += std::string("<body pos=\"") + pos[k][0] +
              "\"><joint type=\"slide\" axis=\"" + axis[k][0] +
              "\"/><geom size=\"0.05\" mass=\"100\"/><site name=\"" + sn +
              "\"/></body>";
      double mu = (k == M - 2) ? 0.5 : mu_up;
      path +=
          "<site site=\"" + sn + "\" capstan=\"" + std::to_string(mu) + "\"/>";
    }
    std::string send = "s" + std::to_string(M + 1);
    body += std::string("<body pos=\"") + pos[M - 2][1] +
            "\"><joint type=\"slide\" axis=\"" + axis[M - 2][1] +
            "\" limited=\"true\" range=\"0 1\"/>"
            "<geom size=\"0.05\" mass=\"1\"/><site name=\"" +
            send + "\"/></body>";
    std::string axml =
        "<mujoco><option gravity=\"0 0 0\"><flag contact=\"disable\"/></option>"
        "<worldbody>" +
        body +
        "</worldbody><tendon><spatial tensionref=\"first\" stiffness=\"1000\" "
        "springlength=\"0 " +
        std::to_string(M) + "\">" + path + "<site site=\"" + send +
        "\"/></spatial></tendon></mujoco>";
    MjModelPtr ma = LoadModelFromString(axml.c_str(), error, sizeof(error));
    ASSERT_THAT(ma, NotNull()) << error;
    MjDataPtr d_n = MakeData(ma), d_p = MakeData(ma);
    d_n->qpos[M - 1] = d_p->qpos[M - 1] = qp;
    for (int k = 0; k < M - 1; k++) d_n->qvel[k] = d_p->qvel[k] = -100;
    d_n->qvel[M - 1] = d_p->qvel[M - 1] = qv;
    ma->opt.solver = mjSOL_NEWTON;
    ma->opt.tolerance = single ? 1e-7f : 1e-13;
    mj_forward(ma.get(), d_n.get());
    ma->opt.solver = mjSOL_PGS;
    ma->opt.tolerance = single ? 1e-6f : 1e-12;
    ma->opt.disableflags |= mjDSBL_WARMSTART;
    mj_forward(ma.get(), d_p.get());
    for (int r = 0; r < M; r++) {
      double ref_f = d_n->efc_force[r], got_f = d_p->efc_force[r];
      EXPECT_GT(ref_f * got_f, 0) << "M=" << M << " mu=" << mu_up << " r=" << r;
      EXPECT_NEAR(got_f, ref_f, MjTol(1e-6, 1e-3) * std::abs(ref_f))
          << "M=" << M << " mu=" << mu_up << " r=" << r;
    }
  };
  for (double mu0 : {10.0, 22.9}) {
    check_atten(2, mu0, -0.005, -1.0);
    check_atten(2, mu0, -0.05, -10.0);
  }
  check_atten(3, 5.0, -0.005, -1.0);
  if (!single) check_atten(3, 11.4, -0.005, -1.0);
}

// Verify d->ten_tref is refreshed (not stale) in both mj_forward and
// mj_inverse even when nefc == 0 (e.g. frictionloss/constraint disabled or
// capstan zeroed at run time).
TEST_F(CoreConstraintTest, CapstanRefTensionWhenNoConstraints) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body name="b0" pos="-1 0 0">
        <joint type="slide" axis="0 0 -1"/>
        <geom size="0.05" mass="1"/>
        <site name="s0" pos="0 0 0"/>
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
      <motor tendon="t"/>
    </actuator>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->ncap, 1);
  MjDataPtr d = MakeData(m);

  // Active capstan row: ten_tref == 50
  d->ctrl[0] = -50;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nefc, 1);
  EXPECT_NEAR(d->ten_tref[0], 50, MjTol(1e-12, 1e-5));

  // Disable frictionloss (nefc == 0) and change ctrl: ten_tref updates
  m->opt.disableflags |= mjDSBL_FRICTIONLOSS;
  d->ctrl[0] = -12;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nefc, 0);
  EXPECT_NEAR(d->ten_tref[0], 12, MjTol(1e-12, 1e-5));

  // mj_inverse with nefc == 0 also refreshes ten_tref (from
  // actuator_force)
  d->actuator_force[0] = -7;
  mj_inverse(m.get(), d.get());
  ASSERT_EQ(d->nefc, 0);
  EXPECT_NEAR(d->ten_tref[0], 7, MjTol(1e-12, 1e-5));

  // Pushing actuator (no pulling tension) with mjDSBL_CONSTRAINT -> 0
  m->opt.disableflags = mjDSBL_CONSTRAINT;
  d->ctrl[0] = 20;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nefc, 0);
  EXPECT_EQ(d->ten_tref[0], 0);
}

// The O(M) chain solve matches the brute-force oracle for diagonal metrics R
// in force and cost, and returns the active-face rank even when Hfac is NULL.
TEST_F(CoreConstraintTest, CapstanSolveBlockChainMatchesOracle) {
  const double tol = MjTol(1e-7, 2e-3);
  unsigned int seed = 12345;
  auto uniform = [&seed](mjtNum lo, mjtNum hi) {
    seed = 1664525u * seed + 1013904223u;
    return lo + (hi - lo) * (mjtNum)(seed >> 8) / (mjtNum)(1u << 24);
  };
  int nrank = 0;
  for (int trial = 0; trial < 400; trial++) {
    int M = 1 + trial % 5;
    mjtNum beta[mjMAXCAPBEND], weight[mjMAXCAPBEND], x[mjMAXCAPBEND],
        R[mjMAXCAPBEND];
    double beta_d[mjMAXCAPBEND], weight_d[mjMAXCAPBEND], x_d[mjMAXCAPBEND];
    double A_d[mjMAXCAPBEND * mjMAXCAPBEND] = {0}, f_ref[mjMAXCAPBEND];
    mjtNum Tref = uniform(0.5, 5);
    mjtNum tail = 1;
    for (int k = 0; k < M; k++) {
      beta[k] = uniform(0.05, 1.2);
      tail *= uniform(0.3, 1);
      weight[k] = trial % 3 == 0 ? 1 : (trial % 3 == 1 ? 0 : tail);
      R[k] = uniform(0.1, 10);
      x[k] = uniform(-20, 20);
      beta_d[k] = beta[k];
      weight_d[k] = weight[k];
      x_d[k] = x[k];
      A_d[k * M + k] = R[k];
    }
    double cost_ref =
        -CapstanOracle(M, beta_d, weight_d, Tref, x_d, A_d, f_ref);
    mjtNum f_chain[mjMAXCAPBEND], c_chain;
    int r_chain = mj_capstanSolveBlock(f_chain, &c_chain, nullptr, M, beta,
                                       weight, Tref, x, R);
    nrank += (r_chain > 0);
    double fmax = 1;
    for (int k = 0; k < M; k++) fmax = std::max(fmax, std::abs(f_ref[k]));
    for (int k = 0; k < M; k++) {
      EXPECT_NEAR(f_chain[k], f_ref[k], tol * fmax)
          << "trial " << trial << " bend " << k;
    }
    EXPECT_NEAR(c_chain, cost_ref,
                tol * std::max<double>(1, std::abs(cost_ref)))
        << "trial " << trial;
  }

  // The face rank is returned also when Hfac is NULL.
  EXPECT_GT(nrank, 0);

  // Large bend exponents (beyond float32 exp range) clamp cleanly on 1 bend.
  for (double b : {6.0, 20.0, 100.0}) {
    mjtNum beta1[1] = {static_cast<mjtNum>(b)}, w1[1] = {0}, R1[1] = {0.5};
    double lo = 2 * std::expm1(-b), hi = 2 * std::expm1(b);
    for (double x : {-1000.0, -0.1, 0.1, 1000.0}) {
      mjtNum x1[1] = {static_cast<mjtNum>(x)}, f1[1], c1;
      mj_capstanSolveBlock(f1, &c1, nullptr, 1, beta1, w1, 2, x1, R1);
      double expect = std::clamp(-x / 0.5, lo, hi);
      EXPECT_NEAR(f1[0], expect,
                  MjTol(1e-12, 1e-5) * std::max(1.0, std::abs(expect)));
      EXPECT_TRUE(std::isfinite(c1));
    }
  }
}

TEST_F(CoreConstraintTest, CapstanSmallBetaTermScale) {
  mjtNum b = MjTol(1e-13, 1e-6), w = 0.5, R = 1, f, *z = nullptr;
  double fm = 200 * std::tanh(0.5 * b);
  for (int s : {-1, 1}) {
    mjtNum x = s * MjTol(2.1e-10, 2.1e-3);
    EXPECT_EQ(mj_capstanSolveBlock(&f, z, z, 1, &b, &w, 100, &x, &R), 0);
    EXPECT_NEAR(f, -s * fm, MjTol(1e-11, 1e-4) * fm);
  }
}

// The chain solve matches the oracle on linked bends up to M=8 near the
// exponent clamp (36 in f64, 16 in f32), including single-group weights.
TEST_F(CoreConstraintTest, CapstanSolveBlockChainLinkedLargeBeta) {
  const bool single = std::numeric_limits<mjtNum>::epsilon() > 1e-10;
  const double clamp = single ? 16 : 36;
  const double tol = MjTol(1e-8, 1e-3);
  auto check = [&](int M, const mjtNum* beta, const mjtNum* weight, mjtNum Tref,
                   const mjtNum* x, const mjtNum* R, int trial) {
    double bd[mjMAXCAPBEND], wd[mjMAXCAPBEND], xd[mjMAXCAPBEND];
    double Ad[mjMAXCAPBEND * mjMAXCAPBEND] = {0}, f_ref[mjMAXCAPBEND];
    mjtNum f[mjMAXCAPBEND];
    for (int k = 0; k < M; k++) {
      bd[k] = std::min<double>(beta[k], clamp);
      wd[k] = weight[k];
      xd[k] = x[k];
      Ad[k * M + k] = R[k];
    }
    CapstanOracle(M, bd, wd, Tref, xd, Ad, f_ref);
    mj_capstanSolveBlock(f, nullptr, nullptr, M, beta, weight, Tref, x, R);
    double scale = Tref;
    for (int k = 0; k < M; k++) scale = std::max(scale, std::abs(f_ref[k]));
    for (int k = 0; k < M; k++) {
      ASSERT_TRUE(std::isfinite(f[k])) << "trial " << trial << " bend " << k;
      EXPECT_NEAR(f[k], f_ref[k], tol * scale)
          << "trial " << trial << " bend " << k;
    }
  };

  unsigned int seed = 777;
  auto uniform = [&seed](double lo, double hi) {
    seed = 1664525u * seed + 1013904223u;
    return lo + (hi - lo) * (seed >> 8) / static_cast<double>(1u << 24);
  };
  for (int mode = 0; mode < 2; mode++) {
    for (int trial = 0; trial < 100; trial++) {
      int M = mode == 0 ? 4 + trial % 5 : 6 + trial % 3;
      int g = trial % (M + 1);
      mjtNum beta[mjMAXCAPBEND], weight[mjMAXCAPBEND], x[mjMAXCAPBEND];
      mjtNum R[mjMAXCAPBEND];
      mjtNum Tref = uniform(0.5, 5), tail = 1;
      for (int k = 0; k < M; k++) {
        beta[k] = (mode == 1 || trial % 2 || uniform(0, 1) < 0.5)
                      ? uniform(clamp / 2, clamp)
                      : uniform(0, 2);
        tail *= uniform(0.3, 1);
        weight[k] = mode == 1
                        ? (k < g)
                        : (trial % 3 == 0 ? 1 : (trial % 3 == 1 ? 0 : tail));
        R[k] = uniform(0.1, 10);
        x[k] = uniform(-200, 200);
      }
      check(M, beta, weight, Tref, x, R, mode * 100 + trial);
    }
  }
}

// CG converges on sticking capstan blocks in single and double precision: the
// line search uses exact cost increments of the block instead of differences of
// block costs.
TEST_F(CoreConstraintTest, CapstanCGStickingConverges) {
  const double beta = 1.0, mu = beta / (mjPI / 2), T_lo = 10;
  for (int nbend = 1; nbend <= 3; nbend++) {
    for (int contact = 0; contact < 2; contact++) {
      // right-angle bends at the corners of a unit square, load held at 98% of
      // its limit
      std::string sites, path;
      const char* corner[3] = {"0 0 0", "0 -1 0", "1 -1 0"};
      const char* load[3] = {"0 -1 0", "1 -1 0", "1 0 0"};
      const char* axis[3] = {"0 -1 0", "1 0 0", "0 1 0"};
      for (int b = 0; b < nbend; b++) {
        sites +=
            "<site name='p" + std::to_string(b) + "' pos='" + corner[b] + "'/>";
        path += "<site site='p" + std::to_string(b) + "' capstan='" +
                std::to_string(mu) + "'/>";
      }
      std::string xml =
          std::string(
              "<mujoco><option timestep='0.002' integrator='discrete' "
              "solver='CG'/>") +
          "<worldbody>" + sites +
          (contact ? "<geom type='plane' size='5 5 .1' pos='0 0 -1'/>"
                     "<body pos='3 3 -.9'><freejoint/><geom size='.1'/></body>"
                   : "") +
          "<body pos='-1 0 0'><joint type='slide' axis='-1 0 0'/>"
          "<geom size='.05' mass='1' contype='0' conaffinity='0'/><site "
          "name='s0'/></body>"
          "<body pos='" +
          load[nbend - 1] + "'><joint type='slide' axis='" + axis[nbend - 1] +
          "'/><geom size='.05' mass='1' contype='0' conaffinity='0'/><site "
          "name='s1'/></body>"
          "</worldbody><tendon><spatial name='t' tensionref='first'><site "
          "site='s0'/>" +
          path +
          "<site site='s1'/></spatial></tendon>"
          "<actuator><motor tendon='t' gear='1'/></actuator></mujoco>";
      char error[1024];
      MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
      ASSERT_THAT(m.get(), NotNull()) << error;
      MjDataPtr d = MakeData(m);
      d->ctrl[0] = -T_lo;
      int dof_load = m->jnt_dofadr[m->njnt - 1], dof_tail = dof_load - 1;
      int total = 0, ncap = 0;
      for (int step = 0; step < 200; step++) {
        d->qfrc_applied[dof_tail] = T_lo;
        d->qfrc_applied[dof_load] = 0.98 * std::exp(nbend * beta) * T_lo;
        mj_step(m.get(), d.get());
        total += d->solver_niter[0];
        ncap += d->solver_niter[0] >= m->opt.iterations;
      }

      // float32 gradients can stay above the tolerance at a zero improvement,
      // rarely
      EXPECT_LE(ncap, 2) << nbend << " bends, contact " << contact;
      EXPECT_LT(total / 200.0, 3) << nbend << " bends, contact " << contact;
    }
  }
}

// Primal NoSlip removes the creep of capstan holds, converges to the
// hard-friction limit of the coupled block (also when some bends slide), and
// does not depend on uncoupled friction rows in the same solve.
TEST_F(CoreConstraintTest, CapstanPrimalNoSlip) {
  // nbend = 1: hold of 16 N by 10 N over one bend (sticks); nbend = 3: 5 N,
  // 40 N, 15 N under bends with mu = 0.05, 0.9, 0.9 (the first bends slide)
  auto make = [](int nbend, const char* tref, const char* integ, bool aux,
                 bool hard) {
    // hard: impedance near 1 with the same damping B = 2 / (dmax * timeconst)
    std::string fric = hard ? "solreffriction='0.0380038 1' "
                              "solimpfriction='0.9999 0.9999 0.001 0.5 2'"
                            : "solreffriction='0.04 1' "
                              "solimpfriction='0.9 0.95 0.001 0.5 2'";
    std::string body =
        "<body pos='%s'><joint type='slide' axis='0 0 -1' damping='2'/>"
        "<geom size='.04' mass='%s' contype='0' conaffinity='0'/>"
        "<site name='%s'/></body>";
    auto make_body = [&](const char* pos, const char* mass, const char* name) {
      char buf[512];
      std::snprintf(buf, sizeof(buf), body.c_str(), pos, mass, name);
      return std::string(buf);
    };
    std::string world, path;
    if (nbend == 1) {
      world = make_body("-.5 0 0", "1", "s0") +
              "<site name='p0' pos='0 0 .5'/>" +
              make_body(".5 0 0", "1.6", "s1");
      path =
          "<site site='s0'/><site site='p0' capstan='0.6'/><site site='s1'/>";
    } else {
      world =
          make_body("-1 0 0", ".5", "s0") + "<site name='p0' pos='-.5 0 .5'/>" +
          make_body("0 0 0", "4", "s1") + "<site name='p1' pos='.5 0 .5'/>" +
          make_body("1 0 0", "1.5", "s2");
      path =
          "<site site='s0'/><site site='p0' capstan='0.05'/>"
          "<site site='s1' capstan='0.9'/><site site='p1' capstan='0.9'/>"
          "<site site='s2'/>";
    }
    if (aux) {
      world +=
          "<body pos='0 3 0'><joint type='slide' axis='0 0 1' "
          "frictionloss='20' " +
          fric +
          "/><geom size='.04' mass='1' "
          "contype='0' conaffinity='0'/></body>";
    }
    return std::string(
               "<mujoco><option timestep='0.002' gravity='0 0 -10' "
               "integrator='") +
           integ + "' tolerance='1e-10' iterations='1000'/><worldbody>" +
           world +
           "</worldbody><tendon><spatial stiffness='400' springlength='" +
           (nbend == 1 ? "1.38" : "2.76") + "' tensionref='" + tref + "' " +
           fric + ">" + path + "</spatial></tendon></mujoco>";
  };

  // final qpos of the bodies on the tendon, bend slips and max ratio violation
  struct Result {
    std::vector<mjtNum> qpos, slip;
    mjtNum viol = 0;
  };
  auto run = [&](int nbend, const char* tref, const char* integ, bool aux,
                 bool hard, int solver, bool islands, int noslip,
                 mjtNum noslip_tol) {
    std::string xml = make(nbend, tref, integ, aux, hard);
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_THAT(m.get(), NotNull()) << error;
    Result res;
    if (!m) return res;
    m->opt.solver = solver;
    if (!islands) m->opt.disableflags |= mjDSBL_ISLAND;
    m->opt.noslip_iterations = noslip;
    m->opt.noslip_tolerance = noslip_tol;
    if (noslip) m->opt.enableflags |= mjENBL_PRIMALNOSLIP;
    MjDataPtr d = MakeData(m);
    for (int s = 0; s < 300; s++) {
      mj_step(m.get(), d.get());
      res.viol =
          std::max<mjtNum>(res.viol, CapstanInfeasibility(m.get(), d.get()));
    }
    mj_forward(m.get(), d.get());
    for (int i = 0; i < m->nq - (aux ? 1 : 0); i++) {
      res.qpos.push_back(d->qpos[i]);
    }
    for (int b = 0; b < m->tendon_capnum[0]; b++) {
      res.slip.push_back(CapstanBendSlip(m.get(), d.get(), 0, b));
    }
    return res;
  };
  auto max_diff = [](const std::vector<mjtNum>& a,
                     const std::vector<mjtNum>& b) {
    mjtNum r = 0;
    for (int i = 0; i < a.size(); i++) r = std::max(r, mju_abs(a[i] - b[i]));
    return r;
  };

  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    for (const char* integ : {"implicitfast", "discrete"}) {
      // hold: the soft solve creeps, a few primal passes stop the creep
      Result soft = run(1, "mean", integ, false, false, solver, true, 0, 0);
      Result prim = run(1, "mean", integ, false, false, solver, true, 5, 1e-6);
      EXPECT_GT(mju_abs(soft.slip[0]), 1e-3) << solver << integ;
      EXPECT_LT(mju_abs(prim.slip[0]), MjTol(1e-4, 1e-3)) << solver << integ;
      EXPECT_LT(prim.viol, MjTol(1e-12, 1e-5)) << solver << integ;

      // partially sliding chain: the converged loop matches hard friction
      for (const char* tref : {"mean", "first", "last"}) {
        Result lim = run(3, tref, integ, false, false, solver, true, 100, 0);
        Result ref = run(3, tref, integ, false, true, solver, true, 0, 0);
        EXPECT_LT(max_diff(lim.qpos, ref.qpos), MjTol(3e-4, 5e-3))
            << solver << integ << tref;
        EXPECT_LT(lim.viol, MjTol(1e-12, 1e-5)) << solver << integ << tref;
      }

      // an uncoupled sticking joint in the same solve does not change the
      // capstan trajectory, and islands match the monolithic solve
      Result alone = run(3, "mean", integ, false, false, solver, false, 20, 0);
      Result mono = run(3, "mean", integ, true, false, solver, false, 20, 0);
      Result isl = run(3, "mean", integ, true, false, solver, true, 20, 0);
      EXPECT_LT(max_diff(alone.qpos, mono.qpos), MjTol(1e-7, 1e-4))
          << solver << integ;
      EXPECT_LT(max_diff(isl.qpos, mono.qpos), MjTol(1e-7, 1e-4))
          << solver << integ;
    }
  }
}

// Euler-Eytelwein hold and slip on fixed cylinder wraps (pi/2 and pi),
// disable flag, and runtime wrap_capstan zeroing/restoring on a geom.
TEST_F(CoreConstraintTest, CapstanGeomHoldAndSlip) {
  const mjtNum mu = 0.5;
  const mjtNum r = 0.2;
  for (mjtNum theta_target : {mjPI / 2, mjPI}) {
    const mjtNum exact_ratio = mju_exp(mu * theta_target);
    mjtNum a0 = mjtNum(0.5) * mjPI + mjtNum(0.5) * theta_target;
    mjtNum a1 = mjtNum(0.5) * mjPI - mjtNum(0.5) * theta_target;
    mjtNum p0x = r * mju_cos(a0), p0y = r * mju_sin(a0);
    mjtNum t0x = mju_sin(a0), t0y = -mju_cos(a0);
    mjtNum s0x = p0x - t0x, s0y = p0y - t0y;
    mjtNum p1x = r * mju_cos(a1), p1y = r * mju_sin(a1);
    mjtNum t1x = mju_sin(a1), t1y = -mju_cos(a1);
    mjtNum s1x = p1x + t1x, s1y = p1y + t1y;

    auto run = [&](mjtNum ratio, mjtNum* out_vslip, mjtNum* out_ratio) {
      char xml[4096];
      mjtNum F0 = 10, F1 = 10 * ratio;
      std::snprintf(
          xml, sizeof(xml),
          R"(
          <mujoco>
            <option timestep="0.001" gravity="0 0 0" integrator="implicitfast"
                    solver="Newton" tolerance="1e-10" iterations="100"/>
            <worldbody>
              <geom name="cyl" type="cylinder" pos="0 0 0" size="%.10f 0.2"/>
              <site name="side" pos="0 %.10f 0"/>
              <body name="b0" pos="%.10f %.10f 0">
                <joint name="j0" type="slide" axis="%.10f %.10f 0"/>
                <geom type="sphere" size="0.02" mass="1"/>
                <site name="s0"/>
              </body>
              <body name="b1" pos="%.10f %.10f 0">
                <joint name="j1" type="slide" axis="%.10f %.10f 0"/>
                <geom type="sphere" size="0.02" mass="1"/>
                <site name="s1"/>
              </body>
            </worldbody>
            <tendon>
              <spatial name="t" stiffness="10000" damping="50"
                       springlength="0 %.10f"
                       solreffriction="0.002 1"
                       solimpfriction="0.99 0.999 0.0001 0.5 2">
                <site site="s0"/>
                <geom geom="cyl" sidesite="side" capstan="%.10f"/>
                <site site="s1"/>
              </spatial>
            </tendon>
            <actuator>
              <general joint="j0" gear="1"/>
              <general joint="j1" gear="1"/>
            </actuator>
          </mujoco>)",
          (double)r, (double)(r + 0.3), (double)s0x, (double)s0y,
          (double)(-t0x), (double)(-t0y), (double)s1x, (double)s1y, (double)t1x,
          (double)t1y,
          (double)(2.0 + r * theta_target - 0.5 * (F0 + F1) / 10000.0),
          (double)mu);
      char error[1024];
      MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
      ASSERT_THAT(m.get(), NotNull()) << error;
      MjDataPtr d = MakeData(m);
      d->ctrl[0] = F0;
      d->ctrl[1] = F1;
      for (int s = 0; s < 250; s++) mj_step(m.get(), d.get());
      mj_forward(m.get(), d.get());
      std::vector<mjtNum> T = ReconstructCapstanTensions(m.get(), d.get(), 0);
      ASSERT_EQ(T.size(), 2);
      *out_ratio = T[1] / T[0];
      *out_vslip = CapstanBendSlip(m.get(), d.get(), 0, 0);

      // mjDSBL_FRICTIONLOSS and runtime wrap_capstan zeroing on a geom
      if (ratio > exact_ratio && theta_target > 2.0) {
        ASSERT_EQ(d->nf, 1);
        m->opt.disableflags |= mjDSBL_FRICTIONLOSS;
        mj_forward(m.get(), d.get());
        EXPECT_EQ(d->nf, 0);
        m->opt.disableflags &= ~mjDSBL_FRICTIONLOSS;
        m->wrap_capstan[1] = 0;
        mj_forward(m.get(), d.get());
        EXPECT_EQ(d->nf, 0);
        m->wrap_capstan[1] = mu;
        mj_forward(m.get(), d.get());
        EXPECT_EQ(d->nf, 1);
      }
    };

    mjtNum vs_h = 0, r_h = 0, vs_s = 0, r_s = 0;
    run(mjtNum(0.95) * exact_ratio, &vs_h, &r_h);
    run(mjtNum(1.15) * exact_ratio, &vs_s, &r_s);
    EXPECT_LT(mju_abs(vs_h), MjTol(2e-3, 1e-2));
    EXPECT_NEAR(r_s / exact_ratio, 1.0, MjTol(1e-4, 5e-3));
    EXPECT_GT(mju_abs(vs_s), 0.1);
  }
}

// Hinged sheave under integrator="discrete": free bearing rolls with cable,
// bearing frictionloss resists without slip below capstan limit, braked bearing
// slips at Euler-Eytelwein ratio, and fixed-ends spinning drum (planar and
// helical) satisfies J_slip = r*cos(gamma) and cfrc_ext torque balance.
TEST_F(CoreConstraintTest, CapstanHingedSheave) {
  const mjtNum r = 0.2, g = 9.81, m0 = 1.0, m1 = 2.0, I = 0.04;

  auto run_sheave = [&](mjtNum bear_floss, mjtNum mu, mjtNum* out_a0,
                        mjtNum* out_alpha, mjtNum* out_vslip,
                        mjtNum* out_ratio) {
    char xml[4096];
    std::snprintf(xml, sizeof(xml),
                  R"(
        <mujoco>
          <option timestep="0.0005" gravity="0 %.6f 0" integrator="discrete"
                  solver="Newton" tolerance="1e-10" iterations="100"/>
          <worldbody>
            <body name="sheave" pos="0 0 0">
              <inertial pos="0 0 0" mass="1" diaginertia="0.025 0.025 %.10f"/>
              <joint name="hinge" type="hinge" axis="0 0 1"
                     frictionloss="%.10f"
                     solreffriction="0.001 1"
                     solimpfriction="0.999 0.9999 0.0001 0.5 2"/>
              <geom name="drum" type="cylinder" size="%.10f 0.05"/>
            </body>
            <site name="side" pos="0 0.5 0"/>
            <body name="b0" pos="%.10f -1.0 0">
              <joint name="j0" type="slide" axis="0 1 0"/>
              <geom type="sphere" size="0.03" mass="%.10f"/>
              <site name="s0"/>
            </body>
            <body name="b1" pos="%.10f -1.0 0">
              <joint name="j1" type="slide" axis="0 1 0"/>
              <geom type="sphere" size="0.03" mass="%.10f"/>
              <site name="s1"/>
            </body>
          </worldbody>
          <tendon>
            <spatial name="cable" stiffness="200000" damping="200"
                     springlength="0 %.10f"
                     solreffriction="0.001 1"
                     solimpfriction="0.999 0.9999 0.0001 0.5 2">
              <site site="s0"/>
              <geom geom="drum" sidesite="side" capstan="%.10f"/>
              <site site="s1"/>
            </spatial>
          </tendon>
        </mujoco>)",
                  (double)(-g), (double)I, (double)bear_floss, (double)r,
                  (double)(-r), (double)m0, (double)r, (double)m1,
                  (double)(2.0 + r * mjPI), (double)mu);
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    for (int s = 0; s < 300; s++) mj_step(m.get(), d.get());
    mj_forward(m.get(), d.get());
    *out_alpha = d->qacc[0];
    *out_a0 = d->qacc[1];
    *out_vslip = CapstanBendSlip(m.get(), d.get(), 0, 0);
    std::vector<mjtNum> T = ReconstructCapstanTensions(m.get(), d.get(), 0);
    ASSERT_EQ(T.size(), 2);
    *out_ratio = T[1] / T[0];
  };

  mjtNum a0, alpha, vslip, ratio;

  // Free bearing: cable sticks to sheave, a = (m1-m0)g / (m0 + m1 + I/r^2).
  run_sheave(0, 0.5, &a0, &alpha, &vslip, &ratio);
  mjtNum a_free = (m1 - m0) * g / (m0 + m1 + I / (r * r));
  EXPECT_NEAR(a0, a_free, MjTol(0.02, 0.08));
  EXPECT_NEAR(a0 + r * alpha, 0, MjTol(0.02, 0.08));

  // Bearing frictionloss = 0.6 N*m: bearing drags, cable stays stuck to sheave.
  mjtNum tau_b = 0.6;
  run_sheave(tau_b, 0.5, &a0, &alpha, &vslip, &ratio);
  mjtNum a_bear = ((m1 - m0) * g - tau_b / r) / (m0 + m1 + I / (r * r));
  EXPECT_NEAR(a0, a_bear, MjTol(0.02, 0.08));
  EXPECT_LT(mju_abs(vslip), MjTol(2e-3, 2e-2));

  // Braked bearing (tau_b = 50 N*m), mu = 0.15: sheave locks, cable slips at
  // exact Euler-Eytelwein ratio exp(0.15 * pi).
  run_sheave(50.0, 0.15, &a0, &alpha, &vslip, &ratio);
  mjtNum exp_b = mju_exp(mjtNum(0.15) * mjPI);
  mjtNum a_slip = (m1 - exp_b * m0) * g / (m1 + exp_b * m0);
  EXPECT_LT(mju_abs(alpha), MjTol(2e-3, 2e-2));
  EXPECT_NEAR(ratio / exp_b, 1.0, MjTol(5e-4, 1e-2));
  EXPECT_NEAR(a0, a_slip, MjTol(0.02, 0.08));

  // Fixed ends + spinning drum (planar dz=0 and helical dz=0.6):
  // ten_J == 0, |J_slip| == r*cos(gamma), cfrc_ext torque == qfrc_constraint.
  for (mjtNum dz : {mjtNum(0.0), mjtNum(0.6)}) {
    char xml[2048];
    std::snprintf(xml, sizeof(xml),
                  R"(
        <mujoco>
          <option timestep="0.001" gravity="0 0 0" solver="Newton"
                  tolerance="1e-10"/>
          <worldbody>
            <body name="drum" pos="0 0 0">
              <inertial pos="0 0 0" mass="1" diaginertia="0.025 0.025 0.04"/>
              <joint name="hinge" type="hinge" axis="0 0 1"/>
              <geom name="cyl" type="cylinder" size="0.2 1.0"/>
            </body>
            <site name="side" pos="0 0.5 0"/>
            <site name="s0" pos="-0.2 -1.0 %.6f"/>
            <site name="s1" pos="0.2 -1.0 %.6f"/>
          </worldbody>
          <tendon>
            <spatial name="t" stiffness="1000" springlength="0 2.0">
              <site site="s0"/>
              <geom geom="cyl" sidesite="side" capstan="0.4"/>
              <site site="s1"/>
            </spatial>
          </tendon>
        </mujoco>)",
                  (double)(-0.5 * dz), (double)(0.5 * dz));
    char error[1024];
    MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
    ASSERT_THAT(m.get(), NotNull()) << error;
    MjDataPtr d = MakeData(m);
    d->qvel[0] = 3.0;
    mj_forward(m.get(), d.get());
    mj_rnePostConstraint(m.get(), d.get());
    mjtNum L2d = 2.0 + r * mjPI;
    mjtNum cos_g = L2d / mju_sqrt(L2d * L2d + dz * dz);
    EXPECT_NEAR(d->ten_J[0], 0, MjTol(1e-12, 1e-6));
    EXPECT_NEAR(mju_abs(d->ten_Jslip[0]), r * cos_g, MjTol(1e-10, 1e-5));
    EXPECT_NEAR(d->cfrc_ext[6 * 1 + 2], d->qfrc_constraint[0],
                MjTol(1e-9, 1e-3));
  }
}

// 3-idler wrapping chain with capstan friction: lifting off the middle idler
// drops its row continuously (no qacc jump) and dynamic lift-off/re-wrap steps
// cleanly with warmstart.
TEST_F(CoreConstraintTest, CapstanWrappingChainLiftoff) {
  static constexpr char xml[] = R"(
  <mujoco>
    <option timestep="0.001" gravity="0 0 0" solver="Newton"
            tolerance="1e-10" iterations="100"/>
    <worldbody>
      <geom name="id0" type="cylinder" pos="-0.5 0 0" size="0.1 0.1"/>
      <site name="sd0" pos="-0.5 0.3 0"/>
      <body name="mid" pos="0 0 0">
        <joint name="jmid" type="slide" axis="0 1 0"/>
        <geom name="id1" type="cylinder" size="0.1 0.1" mass="1"/>
        <site name="sd1" pos="0 0.3 0"/>
      </body>
      <geom name="id2" type="cylinder" pos="0.5 0 0" size="0.1 0.1"/>
      <site name="sd2" pos="0.5 0.3 0"/>
      <body name="b0" pos="-0.8 -0.4 0">
        <joint name="j0" type="slide" axis="0 -1 0"/>
        <geom type="sphere" size="0.03" mass="1"/>
        <site name="s0"/>
      </body>
      <body name="b1" pos="0.8 -0.4 0">
        <joint name="j1" type="slide" axis="0 -1 0"/>
        <geom type="sphere" size="0.03" mass="1"/>
        <site name="s1"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="t" stiffness="5000" springlength="0 1.5">
        <site site="s0"/>
        <geom geom="id0" sidesite="sd0" capstan="0.3"/>
        <geom geom="id1" sidesite="sd1" capstan="0.5"/>
        <geom geom="id2" sidesite="sd2" capstan="0.3"/>
        <site site="s1"/>
      </spatial>
    </tendon>
    <actuator>
      <general joint="j0" gear="1"/>
      <general joint="j1" gear="1"/>
    </actuator>
  </mujoco>)";

  char error[1024];
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  ASSERT_THAT(m.get(), NotNull()) << error;
  ASSERT_EQ(m->ncap, 3);
  MjDataPtr d = MakeData(m);

  // Evaluate just above and just below lift-off (y = +1e-5 vs -1e-5)
  auto eval_y = [&](mjtNum y, int* out_nf, mjtNum* out_beta1, mjtNum* out_qacc1,
                    mjtNum* out_qacc2) {
    mj_resetData(m.get(), d.get());
    d->qpos[0] = y;
    d->qvel[1] = -0.5;
    d->qvel[2] = 0.5;
    d->ctrl[0] = 10.0;
    d->ctrl[1] = 25.0;
    mj_forward(m.get(), d.get());
    *out_nf = d->nf;
    *out_beta1 = d->cap_beta[1];
    *out_qacc1 = d->qacc[1];
    *out_qacc2 = d->qacc[2];
  };

  int nf_hi, nf_lo;
  mjtNum beta1_hi, beta1_lo, a1_hi, a2_hi, a1_lo, a2_lo;
  eval_y(1e-5, &nf_hi, &beta1_hi, &a1_hi, &a2_hi);
  eval_y(-1e-5, &nf_lo, &beta1_lo, &a1_lo, &a2_lo);
  EXPECT_EQ(nf_hi, 3);
  EXPECT_GT(beta1_hi, 0);
  EXPECT_EQ(nf_lo, 2);
  EXPECT_EQ(beta1_lo, 0);
  EXPECT_NEAR(a1_hi, a1_lo, MjTol(1e-4, 2e-3) * mju_abs(a1_lo));
  EXPECT_NEAR(a2_hi, a2_lo, MjTol(1e-4, 2e-3) * mju_abs(a2_lo));

  // Dynamic trajectory crossing lift-off and re-wrapping
  mj_resetData(m.get(), d.get());
  d->qpos[0] = 0.05;
  d->qvel[0] = -1.0;
  d->ctrl[0] = 10.0;
  d->ctrl[1] = 25.0;
  int prev_nf = -1, toggles = 0;
  for (int s = 0; s < 120; s++) {
    mj_step(m.get(), d.get());
    if (prev_nf >= 0 && d->nf != prev_nf) toggles++;
    prev_nf = d->nf;
    EXPECT_EQ(d->warning[mjWARN_BADQACC].number, 0);
  }
  EXPECT_GE(toggles, 1);
}

// Plain convex primal NoSlip: coupled slip on a non-saturated bend under "mean"
// matches the hard convex limit (vanishing under "last" adjacent to the sliding
// bend), and the 4-bend belay "last" model stays passive, chatter-free, and
// stopped.
TEST_F(CoreConstraintTest, CapstanPrimalNoSlipCoupledAndBelayPassivity) {
  auto block_power = [](const mjModel* m, const mjData* d) {
    std::vector<mjtNum> jq(d->nefc);
    mj_mulJacVec(m, d, jq.data(), d->qacc);
    mjtNum pwr = 0;
    for (int r = d->ne; r < d->ne + d->nf; r++) {
      if (d->efc_type[r] == mjCNSTR_FRICTION_CAPSTAN) {
        pwr += d->efc_force[r] * (jq[r] - d->efc_aref[r]);
      }
    }
    return pwr;
  };

  // Two-bend winch: hinged sheave inside its bound + fixed sliding
  // fairlead. Under "mean", primalnoslip still exhibits coupled slip matching
  // the hard convex model (solimp=0.9999); under "last" (sliding side) it
  // vanishes.
  static constexpr char kWinch[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -9.81" integrator="discrete"
            iterations="400" tolerance="1e-10"/>
    <default><geom contype="0" conaffinity="0"/><site size="0.01"/></default>
    <worldbody>
      <body name="sh1" pos="0.05 0 1.0">
        <joint name="j_sh1" type="hinge" axis="0 1 0" damping="0.02"/>
        <geom name="sheave1" type="cylinder" euler="90 0 0"
              size="0.05 0.04" mass="0.2"/>
      </body>
      <site name="ss1" pos="0.0 0 1.05"/>
      <geom name="sheave2" type="cylinder" pos="1.0 0 1.0" euler="90 0 0"
            size="0.05 0.04"/>
      <site name="ss2" pos="1.05 0 1.05"/>
      <body name="b_mot" pos="0 0 0">
        <joint name="j_mot" type="slide" axis="0 0 -1" damping="2.0"/>
        <geom type="sphere" size="0.04" mass="2.0"/><site name="s_mot"/>
      </body>
      <body name="b_load" pos="1.05 0 0">
        <joint name="j_load" type="slide" axis="0 0 -1" damping="1.0"/>
        <geom type="box" size="0.06 0.06 0.06" mass="1.0"/><site name="s_load"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="hoist" stiffness="4000" damping="15"
               springlength="0 3.107" tensionref="%s" %s>
        <site site="s_mot"/>
        <geom geom="sheave1" sidesite="ss1" capstan="0.3"/>
        <geom geom="sheave2" sidesite="ss2" capstan="0.4"/>
        <site site="s_load"/>
      </spatial>
    </tendon>
    <actuator><motor name="winch" joint="j_mot" gear="1"/></actuator>
  </mujoco>)";
  auto run_winch = [&](const char* tref, bool hard, int solver, int noslip,
                       mjtNum* drift0, std::vector<mjtNum>* qpos,
                       mjtNum* b0_ratio, mjtNum* b1_slack) {
    char xml[4096], err[1024];
    const char* imp =
        hard ? "solreffriction='0.004 1' solimpfriction='0.9999 0.9999 0.001'"
             : "";
    std::snprintf(xml, sizeof(xml), kWinch, tref, imp);
    MjModelPtr m = LoadModelFromString(xml, err, sizeof(err));
    ASSERT_THAT(m.get(), NotNull()) << err;
    m->opt.solver = solver;
    if (noslip > 0) {
      m->opt.enableflags |= mjENBL_PRIMALNOSLIP;
      m->opt.noslip_iterations = noslip;
      m->opt.noslip_tolerance = MjTol(1e-10, 1e-6);
    }
    MjDataPtr d = MakeData(m);
    d->qpos[2] = 0.003;
    mjtNum drift = 0, viol = 0;
    const mjtNum mg_m = 2.0 * 9.81;
    for (int s = 0; s < 500; s++) {
      d->ctrl[0] = (10.0 + 25.0 * (s * 0.002 / 1.0)) - mg_m;
      mj_step(m.get(), d.get());
      viol = std::max<mjtNum>(viol, CapstanInfeasibility(m.get(), d.get()));
      drift += CapstanBendSlip(m.get(), d.get(), 0, 0) * 0.002;
    }
    mj_forward(m.get(), d.get());
    // Under solimp=0.9999 in float32, reconstructing T from efc_force via Tref
    // carries ~FLT_EPSILON * (x/R) tension offset (~1.5e-4 relative violation).
    EXPECT_LT(viol, hard ? MjTol(1e-12, 3e-4) : MjTol(1e-12, 1e-4))
        << tref << " hard=" << hard;
    std::vector<mjtNum> T = ReconstructCapstanTensions(m.get(), d.get(), 0);
    mjtNum eb0 = mju_exp(d->cap_beta[m->tendon_capadr[0]]);
    mjtNum eb1 = mju_exp(d->cap_beta[m->tendon_capadr[0] + 1]);
    *b0_ratio = std::max(T[0] / T[1], T[1] / T[0]) / eb0;
    *b1_slack =
        std::min(mju_abs(T[1] / T[2] - eb1), mju_abs(T[2] / T[1] - eb1)) / eb1;
    *drift0 = drift;
    qpos->assign(d->qpos, d->qpos + m->nq);
  };
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    mjtNum d_mean = 0, d_hard = 0, d_last = 0;
    mjtNum r0_mean = 0, s1_mean = 0, r0_hard = 0, s1_hard = 0, r0_last = 0,
           s1_last = 0;
    std::vector<mjtNum> q_mean, q_hard, q_last;
    run_winch("mean", false, solver, 20, &d_mean, &q_mean, &r0_mean, &s1_mean);
    run_winch("mean", true, solver, 0, &d_hard, &q_hard, &r0_hard, &s1_hard);
    run_winch("last", false, solver, 20, &d_last, &q_last, &r0_last, &s1_last);
    // Bend 0 strictly inside its ratio bound while bend 1 slides on its bound
    EXPECT_LT(r0_mean, 0.85) << solver;
    EXPECT_LT(s1_mean, MjTol(1e-6, 1e-3)) << solver;
    // Coupled convex slip under "mean" is present and matches hard convex limit
    EXPECT_GT(mju_abs(d_mean), 0.025) << solver;
    EXPECT_NEAR(d_mean, d_hard, MjTol(2e-3, 1e-2)) << solver;
    for (int i = 0; i < 3; i++) {
      EXPECT_NEAR(q_mean[i], q_hard[i], MjTol(2e-2, 5e-2))
          << "solver=" << solver << " i=" << i;
    }
    // Reference on the sliding side ("last") eliminates the coupled slip
    EXPECT_LT(mju_abs(d_last), MjTol(3e-3, 6e-3)) << solver;
  }

  // 4-bend belay brake rack under tensionref="last" (Euler, primalnoslip,
  // noslip_iterations=12): passive every step, zero chatter, climber stops.
  static constexpr char kBelay[] = R"(
  <mujoco>
    <option timestep="0.002" gravity="0 0 -9.81" integrator="Euler"
            solver="Newton" iterations="100" noslip_iterations="12">
      <flag primalnoslip="enable"/>
    </option>
    <worldbody>
      <site name="b1" pos="0.40 0 200"/>
      <site name="b2" pos="0.10 0 200"/>
      <site name="b3" pos="0.10 0 199.65"/>
      <site name="b4" pos="-0.20 0 199.65"/>
      <body name="hand" pos="-0.20 0 100">
        <joint name="hand_j" type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.04" mass="0.5" contype="0" conaffinity="0"/>
        <site name="s_hand"/>
      </body>
      <body name="climber" pos="0.40 0 100">
        <joint name="climber_j" type="slide" axis="0 0 1"/>
        <geom type="sphere" size="0.08" mass="8.0" contype="0" conaffinity="0"/>
        <site name="s_climber"/>
      </body>
    </worldbody>
    <tendon>
      <spatial name="rope" springlength="0 200.60" stiffness="4000" damping="40"
               tensionref="last">
        <site site="s_hand"/>
        <site site="b4" capstan="0.36"/>
        <site site="b3" capstan="0.36"/>
        <site site="b2" capstan="0.36"/>
        <site site="b1" capstan="0.36"/>
        <site site="s_climber"/>
      </spatial>
    </tendon>
    <actuator><motor name="hand_m" joint="hand_j" gear="1"/></actuator>
  </mujoco>)";
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    char err[1024];
    MjModelPtr m = LoadModelFromString(kBelay, err, sizeof(err));
    ASSERT_THAT(m.get(), NotNull()) << err;
    m->opt.solver = solver;
    MjDataPtr d = MakeData(m);
    d->ctrl[0] = -5.095;
    mjtNum max_pwr = -1e30, viol = 0, prev_T0 = 0, max_dT0 = 0;
    for (int s = 0; s < 1000; s++) {
      mj_forward(m.get(), d.get());
      max_pwr = std::max(max_pwr, block_power(m.get(), d.get()));
      viol = std::max<mjtNum>(viol, CapstanInfeasibility(m.get(), d.get()));
      std::vector<mjtNum> T = ReconstructCapstanTensions(m.get(), d.get(), 0);
      if (s >= 500) max_dT0 = std::max(max_dT0, mju_abs(T[0] - prev_T0));
      prev_T0 = T[0];
      mj_step2(m.get(), d.get());
    }
    EXPECT_LE(max_pwr, MjTol(1e-9, 1e-2)) << "solver=" << solver;
    EXPECT_LT(viol, MjTol(1e-12, 1e-4)) << "solver=" << solver;
    EXPECT_LT(max_dT0, 0.05) << "solver=" << solver;
    EXPECT_LT(mju_abs(d->qvel[1]), 1e-3) << "solver=" << solver;
    EXPECT_GT(d->qpos[1], -0.05) << "solver=" << solver;
  }
}

// Mixed frictionloss and capstan blocks are grouped in [ne, ne+nf) with plain
// scalar friction rows followed by capstan rows (verified below), and checked
// for solver, island, and Jacobian parity.
TEST_F(CoreConstraintTest, CapstanMixedFrictionlossRange) {
  std::string bodies, tendons;
  auto add_plain = [&](const char* pfx, int y, double mass, double f0,
                       double df) {
    for (int i = 0; i < 5; i++) {
      std::string k = pfx + std::to_string(i);
      std::string x = std::to_string(i * 0.2), ys = std::to_string(y);
      bodies += "<body pos='" + x + " " + ys +
                " 0'><joint type='slide' axis='0 0 1' damping='0.4'/>"
                "<geom mass='" +
                std::to_string(mass) + "'/><site name='" + k +
                "'/></body><site name='" + k + "w' pos='" + x + " " + ys +
                " 1'/>";
      tendons +=
          "<spatial stiffness='500' damping='5' springlength='0.8' "
          "frictionloss='" +
          std::to_string(f0 + df * i) + "'><site site='" + k +
          "'/><site site='" + k + "w'/></spatial>";
    }
  };
  for (int i = 0; i < 5; i++) {
    bodies += "<body pos='" + std::to_string(i * 0.2) +
              " 0 0'><joint type='slide' axis='0 0 1' frictionloss='" +
              std::to_string(2.0 + 0.4 * i) + "' damping='0.5'/><geom mass='" +
              std::to_string(1.0 + 0.1 * i) + "'/></body>";
  }
  bodies +=
      "<body pos='0 1 0'><joint type='slide' axis='0 0 -1' frictionloss='1.5' "
      "damping='1'/><geom mass='2'/><site name='c0a'/></body>"
      "<site name='w01' pos='0.4 1 1.4'/><site name='w02' pos='0.8 1 1.4'/>"
      "<body pos='1.2 1 0'><joint type='slide' axis='0 0 -1' "
      "frictionloss='0.7' damping='1'/><geom mass='1'/><site name='c0b'/>"
      "</body>";
  tendons +=
      "<spatial stiffness='4000' damping='15' springlength='0 2.5' "
      "frictionloss='2.5'><site site='c0a'/><site site='w01' capstan='0.25'/>"
      "<site site='w02' capstan='0.35'/><site site='c0b'/></spatial>";
  add_plain("m", 2, 1.1, 1.2, 0.3);
  bodies +=
      "<body pos='0 3 0'><joint type='slide' axis='0 0 -1' damping='1'/>"
      "<geom mass='1.8'/><site name='c1a'/></body>"
      "<site name='w1m' pos='0.5 3 1.3'/>"
      "<body pos='1 3 0'><joint type='slide' axis='0 0 -1' damping='1'/>"
      "<geom mass='1'/><site name='c1b'/></body>"
      "<body pos='0 4 0'><joint type='slide' axis='0 0 -1' damping='1'/>"
      "<geom mass='2.2'/><site name='c2a'/></body>"
      "<site name='w21' pos='0.4 4 1.4'/><site name='w22' pos='0.8 4 1.4'/>"
      "<body pos='1.2 4 0'><joint type='slide' axis='0 0 -1' damping='1'/>"
      "<geom mass='0.9'/><site name='c2b'/></body>";
  tendons +=
      "<spatial stiffness='3500' damping='12' springlength='0 2.0' "
      "tensionref='first'><site site='c1a'/><site site='w1m' capstan='0.3'/>"
      "<site site='c1b'/></spatial>"
      "<spatial stiffness='3800' damping='12' springlength='0 2.5' "
      "tensionref='last'><site site='c2a'/><site site='w21' capstan='0.2'/>"
      "<site site='w22' capstan='0.4'/><site site='c2b'/></spatial>";
  add_plain("p", 5, 0.9, 1.0, 0.4);
  std::string xml =
      "<mujoco><option gravity='0 0 -9.81' integrator='Euler' iterations='500' "
      "tolerance='1e-12'/><default><geom contype='0' conaffinity='0' "
      "size='0.03'/><site size='0.01'/></default><worldbody>" +
      bodies + "</worldbody><tendon>" + tendons + "</tendon></mujoco>";

  char err[1024] = "";
  MjModelPtr m = LoadModelFromString(xml.c_str(), err, sizeof(err));
  ASSERT_THAT(m.get(), NotNull()) << err;
  auto run = [&](int solver, bool island, bool sparse) {
    m->opt.solver = solver;
    m->opt.jacobian = sparse ? mjJAC_SPARSE : mjJAC_DENSE;
    m->opt.disableflags = island ? (m->opt.disableflags & ~mjDSBL_ISLAND)
                                 : (m->opt.disableflags | mjDSBL_ISLAND);
    MjDataPtr d = MakeData(m);
    for (int i = 0; i < m->nv; i++) {
      d->qvel[i] = 0.4 * ((i % 7) - 3);
      d->qfrc_applied[i] = 3.0 * ((i % 5) - 2);
    }
    mj_forward(m.get(), d.get());
    return d;
  };

  // grouped layout: 18 scalar friction rows followed by 5 capstan rows
  MjDataPtr pgs = run(mjSOL_PGS, false, true);
  ASSERT_EQ(pgs->nf, 23);
  for (int i = 0; i < 23; i++) {
    bool is_cap = i >= 18;
    EXPECT_EQ(pgs->efc_type[i] == mjCNSTR_FRICTION_CAPSTAN, is_cap) << i;
  }
  for (int solver : {mjSOL_NEWTON, mjSOL_CG}) {
    for (bool island : {false, true}) {
      for (bool sparse : {false, true}) {
        MjDataPtr d = run(solver, island, sparse);
        for (int i = 0; i < m->nv; i++) {
          EXPECT_NEAR(d->qacc[i], pgs->qacc[i], MjTol(1e-5, 2e-2));
        }
        for (int i = 0; i < d->nefc; i++) {
          EXPECT_NEAR(d->efc_force[i], pgs->efc_force[i], MjTol(1e-4, 5e-2));
        }
      }
    }
  }
}
// A zero-slip bend (Jslip == 0, beta > 0) inside a multi-bend tendon with at
// least one slipping bend must stay in the coupled capstan block; dropping it
// collapses its tension ratio to 1 and cuts the other bends' holding capacity.
TEST_F(CoreConstraintTest, CapstanZeroSlipCoupledBend) {
  const double mu0 = 2.0 / (mjPI / 4.0);
  const double mu1 = 0.5 / (mjPI / 2.0);
  const double L0 = 1.0 + 2.0 * std::sqrt(2.0);
  char xml_buf[2048];
  std::snprintf(xml_buf, sizeof(xml_buf), R"(
    <mujoco>
      <option timestep="0.002" gravity="0 0 0"
              tolerance="1e-10" iterations="200">
        <flag warmstart="disable"/>
      </option>
      <worldbody>
        <site name="s0" pos="0 1 0"/>
        <site name="peg0" pos="0 0 0"/>
        <body name="b1" pos="1 -1 0">
          <joint name="jx" type="slide" axis="1 0 0"/>
          <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
          <site name="peg1" pos="0 0 0"/>
        </body>
        <site name="s1" pos="2 0 0"/>
      </worldbody>
      <tendon>
        <spatial stiffness="100" springlength="%.17g" tensionref="first">
          <site site="s0"/>
          <site site="peg0" capstan="%.17g"/>
          <site site="peg1" capstan="%.17g"/>
          <site site="s1"/>
        </spatial>
      </tendon>
    </mujoco>)",
                L0 - 1.0, mu0, mu1);

  char err[1024];
  MjModelPtr m = LoadModelFromString(xml_buf, err, sizeof(err));
  ASSERT_THAT(m.get(), NotNull()) << err;
  MjDataPtr d = MakeData(m);

  // At exact q = 0 (Jslip[0] == 0), peg0 stays in the block across solvers,
  // sparse/dense, and exact/approx diagonal.
  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jac;
    for (int solver : {mjSOL_NEWTON, mjSOL_CG, mjSOL_PGS}) {
      m->opt.solver = solver;
      for (bool diagexact : {false, true}) {
        if (diagexact) {
          m->opt.enableflags |= mjENBL_DIAGEXACT;
        } else {
          m->opt.enableflags &= ~mjENBL_DIAGEXACT;
        }
        mj_resetData(m.get(), d.get());
        d->qfrc_applied[0] = 100;
        mj_forward(m.get(), d.get());
        ASSERT_EQ(d->nefc, 2)
            << "jac=" << jac << " solver=" << solver << " de=" << diagexact;
        ASSERT_EQ(d->nf, 2);
        EXPECT_EQ(d->ten_Jslip[0], 0);
        EXPECT_NEAR(d->qfrc_constraint[0], -90.0, MjTol(1e-7, 2e-2))
            << "jac=" << jac << " solver=" << solver << " de=" << diagexact;
        EXPECT_NEAR(d->qacc[0], 10.0, MjTol(1e-7, 2e-2))
            << "jac=" << jac << " solver=" << solver << " de=" << diagexact;
        EXPECT_NEAR(
            d->efc_force[0],
            100.0 * (90.0 / (100.0 * (1.0 - std::exp(-0.5)) / std::sqrt(2.0)) -
                     1.0),
            MjTol(1e-5, 0.2));

        // Saturation holding limits match Euler-Eytelwein: e^2 * Tref on peg0.
        const double cap_pos =
            100.0 * std::exp(2.0) * (1.0 - std::exp(-0.5)) / std::sqrt(2.0);
        const double cap_neg =
            100.0 * std::exp(2.0) * (std::exp(0.5) - 1.0) / std::sqrt(2.0);
        mj_resetData(m.get(), d.get());
        d->qfrc_applied[0] = 500;
        mj_forward(m.get(), d.get());
        EXPECT_NEAR(d->qfrc_constraint[0], -cap_pos, MjTol(1e-6, 0.1))
            << "jac=" << jac << " solver=" << solver;
        mj_resetData(m.get(), d.get());
        d->qfrc_applied[0] = -500;
        mj_forward(m.get(), d.get());
        EXPECT_NEAR(d->qfrc_constraint[0], cap_neg, MjTol(1e-6, 0.1))
            << "jac=" << jac << " solver=" << solver;
      }
    }
  }
  m->opt.enableflags &= ~mjENBL_DIAGEXACT;

  // Continuity across q = 0: q = 0 matches q = +-1e-4 and q = 1e-8 (where
  // float32 rounds Jslip[0] to exact 0), including primalnoslip over 5 steps.
  m->opt.jacobian = mjJAC_SPARSE;
  m->opt.solver = mjSOL_NEWTON;
  m->opt.enableflags |= mjENBL_PRIMALNOSLIP;
  m->opt.noslip_iterations = 20;
  for (double load : {100.0, -150.0}) {
    for (double q : {0.0, 1e-8, 1e-4, -1e-4}) {
      mj_resetData(m.get(), d.get());
      d->qpos[0] = (mjtNum)q;
      d->qfrc_applied[0] = (mjtNum)load;
      for (int step = 0; step < 5; step++) {
        mj_step(m.get(), d.get());
      }
      EXPECT_LT(mju_abs(d->qvel[0]), MjTol(1e-3, 1e-2))
          << "load=" << load << " q=" << q;
    }
  }
  m->opt.enableflags &= ~mjENBL_PRIMALNOSLIP;
  m->opt.noslip_iterations = 0;

  // RNE post-constraint wrench on body b1 carries both T2 - T1 (Fx) and
  // T1 + T2 (Fy) through the retained bend-0 tension jump.
  mj_resetData(m.get(), d.get());
  d->qfrc_applied[0] = 100;
  mj_forward(m.get(), d.get());
  mj_rnePostConstraint(m.get(), d.get());
  const double T1_eq = 100.0 + (double)d->efc_force[0];
  const double T2_eq = T1_eq + (double)d->efc_force[1];
  EXPECT_NEAR(d->cfrc_ext[6 * 1 + 3], d->qfrc_constraint[0], MjTol(1e-8, 0.05));
  EXPECT_NEAR(d->cfrc_ext[6 * 1 + 4], (T1_eq + T2_eq) / std::sqrt(2.0),
              MjTol(1e-6, 0.2));

  // Classic dual NoSlip (without primalnoslip) skips capstan rows cleanly even
  // when a zero-slip row sits in the block with R[0] = mjMINVAL.
  m->opt.noslip_iterations = 5;
  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jac;
    mj_resetData(m.get(), d.get());
    d->qfrc_applied[0] = 100;
    mj_forward(m.get(), d.get());
    EXPECT_TRUE(std::isfinite(d->qacc[0])) << "noslip jac=" << jac;
    EXPECT_NEAR(d->qfrc_constraint[0], -90.0, MjTol(1e-7, 2e-2))
        << "noslip jac=" << jac;
  }
  m->opt.noslip_iterations = 0;

  // tensionref="mean" couples T0/T1/T2 through peg0 too (holding > dropped).
  m->tendon_tensionref[0] = mjTENREF_MEAN;
  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = jac;
    mj_resetData(m.get(), d.get());
    d->qfrc_applied[0] = 100;
    mj_forward(m.get(), d.get());
    ASSERT_EQ(d->nefc, 2) << "mean jac=" << jac;
    double w0 = 1.0 / L0, w1 = std::sqrt(2.0) / L0, w2 = std::sqrt(2.0) / L0;
    double T1_cap = 100.0 / (w0 * std::exp(-2.0) + w1 + w2 * std::exp(-0.5));
    double cap_mean = T1_cap * (1.0 - std::exp(-0.5)) / std::sqrt(2.0);
    EXPECT_NEAR(d->qfrc_constraint[0], -cap_mean, MjTol(1e-5, 0.2))
        << "mean jac=" << jac;
  }

  // tensionref="last" keeps peg0 with zero jump (unweighted upstream end).
  m->tendon_tensionref[0] = mjTENREF_LAST;
  mj_resetData(m.get(), d.get());
  d->qfrc_applied[0] = 100;
  mj_forward(m.get(), d.get());
  ASSERT_EQ(d->nefc, 2);
  EXPECT_NEAR(d->efc_force[0], 0.0, MjTol(1e-10, 1e-4));

  // Single-bend and all-zero-slip multi-bend tendons emit zero constraint rows
  // and remain inactive/sleepable.
  static constexpr char kAllZero[] = R"(
    <mujoco>
      <option gravity="0 0 0"><flag sleep="enable"/></option>
      <worldbody>
        <site name="a0" pos="0 1 0"/>
        <site name="a1" pos="0 0 0"/>
        <site name="a2" pos="1 -1 0"/>
        <body pos="2 0 0">
          <joint type="slide" axis="1 0 0"/>
          <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
          <site name="a3"/>
        </body>
      </worldbody>
      <tendon>
        <spatial stiffness="100" springlength="1" tensionref="last">
          <site site="a0"/>
          <site site="a1" capstan="0.5"/>
          <site site="a2" capstan="0.5"/>
          <site site="a3"/>
        </spatial>
      </tendon>
    </mujoco>)";
  MjModelPtr mz = LoadModelFromString(kAllZero, err, sizeof(err));
  ASSERT_THAT(mz.get(), NotNull()) << err;
  MjDataPtr dz = MakeData(mz);
  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    mz->opt.jacobian = jac;
    mj_forward(mz.get(), dz.get());
    EXPECT_GT(dz->cap_beta[0], 0);
    EXPECT_GT(dz->cap_beta[1], 0);
    EXPECT_TRUE(mju_isZero(dz->ten_Jslip, mz->nJtenslip));
    EXPECT_EQ(dz->nefc, 0) << "jac=" << jac;
    EXPECT_EQ(dz->nisland, 0) << "jac=" << jac;
  }

  // Straight (beta == 0) bend inside a multi-bend block is still skipped while
  // the curved zero-slip bend is retained alongside the slipping bend.
  static constexpr char kMixed[] = R"(
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <site name="s0" pos="0 2 0"/>
        <site name="mid" pos="0 1 0"/>
        <site name="p0" pos="0 0 0"/>
        <body pos="1 -1 0">
          <joint type="slide" axis="1 0 0"/>
          <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
          <site name="p1"/>
        </body>
        <site name="s1" pos="2 0 0"/>
      </worldbody>
      <tendon>
        <spatial stiffness="100" springlength="1" tensionref="first">
          <site site="s0"/>
          <site site="mid" capstan="0.5"/>
          <site site="p0" capstan="0.5"/>
          <site site="p1" capstan="0.5"/>
          <site site="s1"/>
        </spatial>
      </tendon>
    </mujoco>)";
  MjModelPtr mm = LoadModelFromString(kMixed, err, sizeof(err));
  ASSERT_THAT(mm.get(), NotNull()) << err;
  MjDataPtr dm = MakeData(mm);
  for (int jac : {mjJAC_DENSE, mjJAC_SPARSE}) {
    mm->opt.jacobian = jac;
    mj_forward(mm.get(), dm.get());
    ASSERT_EQ(dm->nefc, 2) << "jac=" << jac;
    EXPECT_EQ(dm->efc_id[0], 1);
    EXPECT_EQ(dm->efc_id[1], 2);
    EXPECT_EQ(dm->nisland, 1);
    EXPECT_EQ(dm->efc_island[0], 0);
    EXPECT_EQ(dm->efc_island[1], 0);
  }
}

// Fast-sliding capstan bend next to a free bend under tensionref="mean" keeps
// positive tensions and accurate Euler-Eytelwein ratios without cancellation.
TEST_F(CoreConstraintTest, CapstanMeanFastSlipCancellation) {
  static constexpr char kXml[] = R"(
  <mujoco>
    <option gravity="0 0 0"/>
    <default>
      <geom contype="0" conaffinity="0"/>
    </default>
    <worldbody>
      <site name="a" pos="0 0 0"/>
      <body pos="0.08 0 0.5">
        <joint type="hinge" axis="0 1 0"/>
        <geom name="g1" type="cylinder" size="0.08 0.02" euler="90 0 0"
              mass="1"/>
      </body>
      <site name="ss1" pos="0.08 0 0.65"/>
      <body pos="0.58 0 0.5">
        <joint type="hinge" axis="0 1 0"/>
        <geom name="g2" type="cylinder" size="0.08 0.02" euler="90 0 0"
              mass="1"/>
      </body>
      <site name="ss2" pos="0.58 0 0.65"/>
      <site name="c" pos="0.66 0 0"/>
    </worldbody>
    <tendon>
      <spatial stiffness="2000" springlength="0 1.7013274122871834"
               solreffriction="0.004 1" solimpfriction="0.9999 0.9999 0.001">
        <site site="a"/>
        <geom geom="g1" sidesite="ss1" capstan="0.5"/>
        <geom geom="g2" sidesite="ss2" capstan="0.5"/>
        <site site="c"/>
      </spatial>
    </tendon>
  </mujoco>)";
  char err[512] = "";
  MjModelPtr m = LoadModelFromString(kXml, err, sizeof(err));
  ASSERT_THAT(m.get(), NotNull()) << err;
  MjDataPtr d = MakeData(m);
  mj_forward(m.get(), d.get());
  double E1 = std::exp(static_cast<double>(d->cap_beta[1]));
  double cw2 = d->cap_weight[1], cw1 = d->cap_weight[0] - cw2;
  double cw0 = 1.0 - d->cap_weight[0];
  double slope_m = cw0 * (1.0 - 1.0 / E1) / (cw0 + cw1 + cw2 / E1);

  for (int integ : {mjINT_DISCRETE, mjINT_EULER}) {
    for (int sol : {mjSOL_NEWTON, mjSOL_CG}) {
      m->opt.integrator = integ;
      m->opt.solver = sol;
      for (double qv2 : {100.0, 2000.0}) {
        mj_resetData(m.get(), d.get());
        d->qvel[0] = static_cast<mjtNum>(slope_m * qv2);
        d->qvel[1] = static_cast<mjtNum>(qv2);
        mj_forward(m.get(), d.get());
        ASSERT_EQ(d->nefc, 2);
        auto T = ReconstructCapstanTensions(m.get(), d.get(), 0);
        EXPECT_GT(T[0], 0);
        EXPECT_GT(T[1], 0);
        EXPECT_GT(T[2], 0);
        EXPECT_NEAR(T[1] / T[2], E1, E1 * MjTol(1e-12, 1e-5))
            << integ << " " << sol << " " << qv2;
      }
    }
  }
}

// Truncated pivoted Cholesky in capstanFaceFactor reports the achieved rank,
// not the nominal number of free bends.
TEST_F(CoreConstraintTest, CapstanFaceFactorTruncatedRank) {
  {
    const mjtNum beta[1] = {1};
    const mjtNum w[1] = {0.5f};
    const mjtNum R[1] = {(mjtNum)1e16};
    const mjtNum x[1] = {0};
    mjtNum f[1], Hfac[1] = {-1};
    int rk = mj_capstanSolveBlock(f, nullptr, Hfac, 1, beta, w, 10, x, R);
    EXPECT_EQ(rk, 0);
    EXPECT_EQ(Hfac[0], 0);
  }
  {
    const mjtNum beta[2] = {1, 1};
    const mjtNum w[2] = {0.5f, 0.25f};
    const mjtNum R[2] = {1, (mjtNum)1e16};
    const mjtNum x[2] = {0, 0};
    mjtNum f[2], Hfac[4] = {-1, -1, -1, -1};
    int rk = mj_capstanSolveBlock(f, nullptr, Hfac, 2, beta, w, 10, x, R);
    EXPECT_EQ(rk, 1);
    EXPECT_MJTNUM_EQ(Hfac[0], 1);
    EXPECT_EQ(Hfac[1], 0);
    EXPECT_EQ(Hfac[2], 0);
    EXPECT_EQ(Hfac[3], 0);
  }
}

// Compact regression table pinning moderate-input capstan block-solver guards
// (local dual tolerance, free-bend floor, two-sided selection, valley drops,
// sweep cancellation guards, multi-bend beta clamp, and unsettled strict exit).
TEST_F(CoreConstraintTest, CapstanBlockSolverRegressions) {
  const bool single = std::numeric_limits<mjtNum>::epsilon() > 1e-10;
  const double bm = single ? 16.0 : 36.0, vs = single ? 100.0 : 1e8;
  struct Case {
    const char* name;
    int f32_only, M;
    double beta[8], w[8], R[8], x[8], tref;
    int rk, srk;
    double cost, ctol, wttol;
  };
  // clang-format off
  const Case kCases[] = {
      {"free_2cycle", 0, 6,
       {13.309329, 10.4515753, 12.9532633, 10.2770081, 14.4186029, 7.25123119}, {1, 1, 1, 1, 1, 1},
       {0.9501279, 9.57865996e-6, 9.4849147e-6, 1403495.88, 0.0398833789, 7.89335047e-7},
       {-124.146492, -0.308917016, 877.688049, -4060.27222, -7860.64648, 0.00105513236},
       341.737305, 5, 5, 4.13831e10, 1e6, 0},
      {"free_eps", 0, 5,
       {11.6302795, 12.3143597, 11.7250566, 1.25614452, 1.17615891}, {1, 1, 1, 1, 1},
       {2601.67578, 4.15593786e-6, 8.9979294e-6, 1.90595747e-5, 37790.3906},
       {-26.0169678, 0.937784493, -25.5899105, 6.11752081, 127.391983},
       669.557556, 3, 3, 176188.82, MjTol(0.1, 2.0), 0},
      {"two_sided_base_s", 0, 3,
       {14.6624146, 9.7530489, 8.18336391}, {0},
       {0.00413657492, 3.29588402e-5, 1.88029037e-6}, {1770.72058, 0.000219473382, -0.0110690743},
       0.00288452557, 1, 1, 37.519522, MjTol(1e-4, 1e-2), 0},
      {"valley_single", 0, 5,
       {bm, bm, bm, bm, bm}, {1, 1, 1, 1, 1},
       {44.8256639 * vs, 1.53381224e-4, 5.78858604e-3, 0.162562857, 6.09537378e-4},
       {-222.179094 * vs, 0.0470403768, -1.22821635, 196.745702, -6.00213919},
       1.0, 4, 4, single ? 174263.375 : 5.50618244e10, MjTol(1e3, 10.0), 0},
      {"valley_double", 0, 5,
       {8.95565796, 9.04329491, 0, 0.267706841, 9.8775959},
       {1, 0.86446631, 0.808893681, 0.804810822, 0.794076085},
       {0.000965656654, 394.815552, 1.01940191e-6, 37185.1719, 1.32414743e-5},
       {0.00198036036, -1.11099362, 0.0109825982, 262041.969, -5167.85889},
       261.467041, 3, 3, 2474350.8, MjTol(1.0, 20.0), 0},
      {"sens_sweep", 0, 3, {16, 16, 1}, {0.999, 0.999, 0}, {1e-4, 1e-4, 1e4}, {-1e4, 0, 1e6},
       10, 1, 1, 2.5000615e11, MjTol(1e5, 1e7), MjTol(1e-10, 1e-3)},
      {"large_beta_3bend", 0, 3, {100, 0.5, 100}, {0.8, 0.5, 0.1}, {0.5, 2, 1}, {-1e3, -30, -1e3},
       2, 0, 0, 19800, MjTol(1e-3, 0.1), 0},
      {"maxit_unsettled", 1, 8, {16, 16, 16, 16, 16, 16, 16, 16},
       {0.999963, 0.999871, 0.998447, 0.00691618, 0.00686374, 0.00686345, 0.006641, 0.000943142},
       {0.567533, 0.567533, 0.567533, 0.567533, 0.567533, 0.567533, 0.567533, 0.567533},
       {23669.5, 0.0080459, -0.00010543, -7.51795, -3.88375, 0.0968384, 0.369785, 0.0005647},
       0.120867, 0, -1, 74264544, 1e3, 0},
  };
  // clang-format on
  for (const Case& c : kCases) {
    if (c.f32_only && !single) continue;
    mjtNum b[8], w[8], R[8], x[8], f[8], fs[8], T[9], cost = -1;
    for (int k = 0; k < c.M; k++) {
      b[k] = c.beta[k];
      w[k] = c.w[k];
      R[k] = c.R[k];
      x[k] = c.x[k];
    }
    EXPECT_EQ(mj_capstanSolveBlock(f, &cost, nullptr, c.M, b, w, c.tref, x, R),
              c.rk)
        << c.name;
    EXPECT_NEAR(cost, c.cost, c.ctol) << c.name;
    EXPECT_EQ(mj_capstanProjectStrict(fs, T, c.M, b, w, c.tref, x, R), c.srk)
        << c.name;
    if (c.wttol > 0) {
      double wT = (1 - c.w[0]) * T[0] + c.w[c.M - 1] * T[c.M];
      for (int g = 1; g < c.M; g++) wT += (c.w[g - 1] - c.w[g]) * T[g];
      EXPECT_NEAR(wT, c.tref, c.wttol) << c.name;
    }
  }
}

}  // namespace
}  // namespace mujoco
