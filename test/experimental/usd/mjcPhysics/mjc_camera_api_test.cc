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

#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/experimental/usd/mjcPhysics/cameraAPI.h>
#include <mujoco/experimental/usd/mjcPhysics/tokens.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"
#include <pxr/base/gf/vec2i.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/camera.h>
#include <pxr/usd/usdGeom/xform.h>

namespace mujoco {
namespace {

using pxr::MjcPhysicsCameraAPI;
using pxr::MjcPhysicsTokens;
using pxr::SdfPath;
using MjcCameraApiTest = MujocoTest;

TEST_F(MjcCameraApiTest, AppliesToCamerasOnly) {
  auto stage = pxr::UsdStage::CreateInMemory();
  auto camera = pxr::UsdGeomCamera::Define(stage, SdfPath("/World/Camera"));
  auto xform = pxr::UsdGeomXform::Define(stage, SdfPath("/World/Xform"));

  EXPECT_TRUE(MjcPhysicsCameraAPI::CanApply(camera.GetPrim()));
  std::string why_not;
  EXPECT_FALSE(MjcPhysicsCameraAPI::CanApply(xform.GetPrim(), &why_not));
  EXPECT_FALSE(why_not.empty());

  MjcPhysicsCameraAPI api = MjcPhysicsCameraAPI::Apply(camera.GetPrim());
  EXPECT_TRUE(api);
  EXPECT_TRUE(camera.GetPrim().HasAPI<MjcPhysicsCameraAPI>());
}

TEST_F(MjcCameraApiTest, FallbackValuesMatchMuJoCoDefaults) {
  auto stage = pxr::UsdStage::CreateInMemory();
  auto camera = pxr::UsdGeomCamera::Define(stage, SdfPath("/World/Camera"));
  MjcPhysicsCameraAPI api = MjcPhysicsCameraAPI::Apply(camera.GetPrim());

  mjsCamera defaults;
  mjs_defaultCamera(&defaults);

  pxr::GfVec2i resolution;
  ASSERT_TRUE(api.GetResolutionAttr().Get(&resolution));
  EXPECT_EQ(resolution[0], defaults.resolution[0]);
  EXPECT_EQ(resolution[1], defaults.resolution[1]);

  double ipd;
  ASSERT_TRUE(api.GetIpdAttr().Get(&ipd));
  EXPECT_DOUBLE_EQ(ipd, defaults.ipd);

  pxr::TfToken mode;
  ASSERT_TRUE(api.GetModeAttr().Get(&mode));
  EXPECT_EQ(mode, MjcPhysicsTokens->fixed);

  pxr::VtArray<pxr::TfToken> output;
  ASSERT_TRUE(api.GetOutputAttr().Get(&output));
  ASSERT_EQ(output.size(), 1);
  EXPECT_EQ(output[0], pxr::TfToken("rgb"));

  pxr::TfToken projection;
  ASSERT_TRUE(api.GetProjectionAttr().Get(&projection));
  EXPECT_EQ(projection, MjcPhysicsTokens->auto_);

  pxr::VtArray<float> coef;
  ASSERT_TRUE(api.GetDistortionAttr().Get(&coef));
  EXPECT_TRUE(coef.empty());
}

}  // namespace
}  // namespace mujoco
