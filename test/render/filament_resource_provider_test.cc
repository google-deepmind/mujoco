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

#include <array>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "src/render/filament/support/filament_util.h"
#include "src/render/filament/support/mjrf_ptr.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::IsNull;
using ::testing::NotNull;

mjrfContextConfig MakeOffscreenConfig() {
  mjrfContextConfig config;
  mjrf_defaultContextConfig(&config);
  config.native_window = nullptr;
  config.software_rendering = true;
  config.graphics_api = mjGRAPHICS_API_VULKAN;
  return config;
}

using FilamentResourceProviderTest = MujocoTest;

TEST_F(FilamentResourceProviderTest, RegistersAndLoadsAssets) {
  // Constructing a Filament context registers the default "filament:" provider
  // and caches the resolved assets directory in provider->data.
  {
    UniquePtr<mjrfContext> context = CreateContext(MakeOffscreenConfig());
    ASSERT_THAT(context.get(), NotNull());
  }
  const mjpResourceProvider* provider = mjp_findProvider("filament:");
  ASSERT_THAT(provider, NotNull());
  EXPECT_THAT(provider->data, NotNull());

  const std::string asset_uri = ResolveFilamentAssetPath("pbr.filamat");
  EXPECT_EQ(asset_uri, "filament:pbr.filamat");

  // Creating a second context leaves the registered provider intact.
  {
    UniquePtr<mjrfContext> second_context =
        CreateContext(MakeOffscreenConfig());
    ASSERT_THAT(second_context.get(), NotNull());
  }
  const mjpResourceProvider* provider_after = mjp_findProvider("filament:");
  ASSERT_THAT(provider_after, NotNull());
  EXPECT_EQ(provider_after->data, provider->data);

  std::array<char, 256> error{};
  mjResource* resource = mju_openResource("", asset_uri.c_str(), nullptr,
                                          error.data(), error.size());
  ASSERT_THAT(resource, NotNull()) << error.data();
  const void* buffer = nullptr;
  int bytes_read = mju_readResource(resource, &buffer);
  EXPECT_GT(bytes_read, 0);
  EXPECT_THAT(buffer, NotNull());

  // Repeated reads on the same open resource return the cached payload.
  const void* buffer_again = nullptr;
  EXPECT_EQ(mju_readResource(resource, &buffer_again), bytes_read);
  EXPECT_EQ(buffer_again, buffer);
  mju_closeResource(resource);

  // Empty, directory, traversal, absolute, and missing URIs fail cleanly.
  for (const char* invalid_uri : {
           "filament:",
           "filament:.",
           "filament:../pbr.filamat",
           "filament:..\\pbr.filamat",
           "filament:/etc/hosts",
           "filament:nonexistent.filamat",
       }) {
    error.fill('\0');
    EXPECT_THAT(
        mju_openResource("", invalid_uri, nullptr, error.data(), error.size()),
        IsNull())
        << invalid_uri;
  }
}

}  // namespace
}  // namespace mujoco
