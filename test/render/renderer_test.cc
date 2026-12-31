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

#include "src/render/filament/support/renderer.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "src/render/filament/support/mesh_util.h"
#include "src/render/filament/support/mjrf_ptr.h"
#include "src/render/filament/support/model_resources.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::HasSubstr;
using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::Return;
using RendererTest = MujocoTest;

TEST_F(RendererTest, ModelRenderOptsRestoresBloomFogAndColorGrading) {
  static constexpr char kXml[] = R"(
    <mujoco>
      <custom>
        <numeric name="filament.bloom.dirt_strength" data="0.7"/>
        <numeric name="filament.bloom.resolution" data="512"/>
        <numeric name="filament.fog.in_scattering_start" data="3"/>
        <numeric name="filament.fog.in_scattering_size" data="8"/>
        <numeric name="filament.cg.luminance_scaling" data="1"/>
        <numeric name="filament.cg.gamut_mapping" data="1"/>
      </custom>
    </mujoco>
  )";
  char error[1024];
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_NE(model, nullptr) << error;
  MjModelPtr empty = LoadModelFromString("<mujoco/>", error, sizeof(error));
  ASSERT_NE(empty, nullptr) << error;

  mjrfRenderOpts opts;
  mjrf_modelRenderOpts(&opts, model.get());
  EXPECT_FLOAT_EQ(opts.bloom.dirt_strength, 0.7f);
  EXPECT_EQ(opts.bloom.resolution, 512);
  EXPECT_FLOAT_EQ(opts.fog.in_scattering_start, 3.0f);
  EXPECT_FLOAT_EQ(opts.fog.in_scattering_size, 8.0f);
  EXPECT_TRUE(opts.color_grading.luminance_scaling);
  EXPECT_TRUE(opts.color_grading.gamut_mapping);

  // Unset keys keep the same defaults even after a prior model set them.
  mjrf_modelRenderOpts(&opts, empty.get());
  EXPECT_FLOAT_EQ(opts.bloom.dirt_strength, 0.2f);
  EXPECT_EQ(opts.bloom.resolution, 384);
  EXPECT_FLOAT_EQ(opts.fog.in_scattering_start, 0.0f);
  EXPECT_FLOAT_EQ(opts.fog.in_scattering_size, -1.0f);
  EXPECT_FALSE(opts.color_grading.luminance_scaling);
  EXPECT_FALSE(opts.color_grading.gamut_mapping);
}

static constexpr uint8_t kRed[3] = {255, 0, 0};
static constexpr uint8_t kGreen[3] = {0, 255, 0};
static constexpr uint8_t kBlue[3] = {0, 0, 255};
static constexpr uint8_t kWhite[3] = {255, 255, 255};

static UniquePtr<mjrfTexture> MakeTexture(mjrfContext* ctx,
                                          const uint8_t* color) {
  mjrfTextureConfig config;
  mjrf_defaultTextureConfig(&config);
  config.width = 1;
  config.height = 1;
  config.format = mjPIXEL_FORMAT_RGB8;
  UniquePtr<mjrfTexture> texture = CreateTexture(ctx, config);

  mjrfTextureData data;
  mjrf_defaultTextureData(&data);
  data.bytes = color;
  data.num_bytes = 3;
  mjrf_uploadTexture(texture.get(), &data);
  return texture;
}

static UniquePtr<mjrfMesh> MakeQuadMesh(mjrfContext* ctx, bool small = false) {
  static const float vertices[] = {
      -256.0f, -256.0f, 256.0f, -256.0f, -256.0f, 256.0f, 256.0f, 256.0f,
  };
  static const float small_vertices[] = {
      -4.0f, -4.0f, 4.0f, -4.0f, -4.0f, 4.0f, 4.0f, 4.0f,
  };
  static const float uvs[] = {
      0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f,
  };
  static const uint8_t colors[] = {
      255, 255, 255, 255, 255, 255, 255, 255,
      255, 255, 255, 255, 255, 255, 255, 255,
  };
  static const uint16_t indices[] = {0, 1, 2, 1, 3, 2};

  mjrfMeshConfig config;
  mjrf_defaultMeshConfig(&config);
  config.num_attributes = 3;
  config.attributes[0].usage = mjVERTEX_ATTRIBUTE_USAGE_POSITION;
  config.attributes[0].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT2;
  config.attributes[1].usage = mjVERTEX_ATTRIBUTE_USAGE_UV;
  config.attributes[1].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT2;
  config.attributes[2].usage = mjVERTEX_ATTRIBUTE_USAGE_COLOR;
  config.attributes[2].type = mjVERTEX_ATTRIBUTE_TYPE_UBYTE4;
  config.max_vertices = 4;
  config.max_indices = 6;
  config.interleaved = false;
  config.index_type = mjINDEX_TYPE_U16;
  config.primitive_type = mjMESH_PRIMITIVE_TYPE_TRIANGLES;
  UniquePtr<mjrfMesh> mesh = CreateMesh(ctx, config);

  mjrfMeshData data;
  mjrf_defaultMeshData(&data);
  data.num_vertices = 4;
  data.vertices[0] = small ? small_vertices : vertices;
  data.vertices[1] = uvs;
  data.vertices[2] = colors;
  data.num_indices = 6;
  data.indices = indices;
  mjrf_uploadMesh(mesh.get(), &data);

  return mesh;
}

static UniquePtr<mjrfRenderable> MakeRenderable(mjrfContext* ctx,
                                                mjrfMesh* mesh,
                                                mjrfTexture* texture) {
  mjrfMaterial material;
  mjrf_defaultMaterial(&material);
  material.decor = true;
  material.color_texture = texture;

  mjrfRenderableParams params;
  mjrf_defaultRenderableParams(&params);
  params.cast_shadow = false;
  params.receive_shadow = false;
  auto renderable = CreateRenderable(ctx, params);
  mjrf_setRenderableMesh(renderable.get(), mesh, 0, 0);
  mjrf_setRenderableMaterial(renderable.get(), &material);
  return renderable;
}

mjrfContextConfig MakeOffscreenConfig() {
  mjrfContextConfig config;
  mjrf_defaultContextConfig(&config);
  config.native_window = nullptr;
  config.software_rendering = true;
  config.graphics_api = mjGRAPHICS_API_VULKAN;
  return config;
}

void SetupView(Renderer::View* view, Renderer::SceneHandle scene,
               Renderer::RenderTargetHandle target, int width, int height) {
  view->scene = scene;
  view->render_target = target;
  view->render_opts.post_processing = false;
  view->render_opts.shadow.type = mjSHADOW_TYPE_NONE;
  view->render_opts.reflection.enable = false;
  view->camera.orthographic = true;
  view->camera.pos[0] = 0.0f;
  view->camera.pos[1] = 0.0f;
  view->camera.pos[2] = 1.0f;
  view->camera.forward[0] = 0.0f;
  view->camera.forward[1] = 0.0f;
  view->camera.forward[2] = -1.0f;
  view->camera.up[0] = 0.0f;
  view->camera.up[1] = 1.0f;
  view->camera.up[2] = 0.0f;
  view->camera.frustum_top = 0.0f;
  view->camera.frustum_near = 0.0f;
  view->camera.frustum_far = 1.0f;
  view->camera.frustum_center = width / 2.0f;
  view->camera.frustum_width = width / 2.0f;
  view->camera.frustum_bottom = height;
}

TEST_F(RendererTest, ContextCreationAndDefaults) {
  Renderer renderer(MakeOffscreenConfig());
  ASSERT_NE(renderer.GetContext(), nullptr);
  mjrf_flush(renderer.GetContext());
  EXPECT_FLOAT_EQ(renderer.GetGpuFrameMs(), 0.0f);
}

TEST_F(RendererTest, SceneManagement) {
  Renderer renderer(MakeOffscreenConfig());

  // Unknown scene names and invalid handles return invalid/null results.
  EXPECT_EQ(renderer.GetSceneHandle("main"), Renderer::kInvalidScene);
  EXPECT_EQ(renderer.GetScene(Renderer::kInvalidScene), nullptr);
  EXPECT_EQ(renderer.GetScene(Renderer::SceneHandle{-5}), nullptr);
  EXPECT_EQ(renderer.GetScene(Renderer::SceneHandle{0}), nullptr);
  EXPECT_EQ(renderer.GetScene(Renderer::SceneHandle{100}), nullptr);

  // GetScene lazily creates a scene and assigns a valid handle.
  mjrfScene* scene_a = renderer.GetScene("scene_a");
  ASSERT_NE(scene_a, nullptr);
  Renderer::SceneHandle handle_a = renderer.GetSceneHandle("scene_a");
  EXPECT_NE(handle_a, Renderer::kInvalidScene);
  EXPECT_EQ(renderer.GetScene(handle_a), scene_a);

  // Requesting the same scene name again returns the existing scene instance.
  EXPECT_EQ(renderer.GetScene("scene_a"), scene_a);
  EXPECT_EQ(renderer.GetSceneHandle("scene_a"), handle_a);

  // Creating a second scene produces a distinct handle and pointer.
  mjrfScene* scene_b = renderer.GetScene("scene_b");
  ASSERT_NE(scene_b, nullptr);
  EXPECT_NE(scene_b, scene_a);
  Renderer::SceneHandle handle_b = renderer.GetSceneHandle("scene_b");
  EXPECT_NE(handle_b, Renderer::kInvalidScene);
  EXPECT_NE(handle_b, handle_a);
  EXPECT_EQ(renderer.GetScene(handle_b), scene_b);
  EXPECT_EQ(renderer.GetScene(handle_a), scene_a);
}

TEST_F(RendererTest, RenderTargetLifecycleAndResize) {
  Renderer renderer(MakeOffscreenConfig());

  EXPECT_EQ(renderer.GetRenderTargetHandle("color"),
            Renderer::kInvalidRenderTarget);
  EXPECT_TRUE(renderer.GetPixels(Renderer::kInvalidRenderTarget).empty());
  EXPECT_TRUE(renderer.GetPixels(Renderer::kWindowRenderTarget).empty());
  EXPECT_TRUE(renderer.GetPixels(Renderer::RenderTargetHandle{42}).empty());

  // Resizing invalid or out-of-bounds handles is a safe no-op.
  renderer.ResizeRenderTarget(Renderer::kInvalidRenderTarget, 64, 64);
  renderer.ResizeRenderTarget(Renderer::RenderTargetHandle{42}, 64, 64);
  renderer.ResizeRenderTarget(Renderer::kWindowRenderTarget, 128, 128);
  EXPECT_TRUE(renderer.GetPixels(Renderer::kWindowRenderTarget).empty());

  // Creating a target with positive dimensions immediately allocates buffer.
  mjrfRenderTargetConfig config;
  mjrf_defaultRenderTargetConfig(&config);
  config.width = 64;
  config.height = 32;
  config.color_format = mjPIXEL_FORMAT_RGBA8;
  config.depth_format = mjPIXEL_FORMAT_DEPTH32F;

  Renderer::RenderTargetHandle color_target =
      renderer.CreateRenderTarget("color", config);
  EXPECT_NE(color_target, Renderer::kInvalidRenderTarget);
  EXPECT_EQ(renderer.GetRenderTargetHandle("color"), color_target);
  EXPECT_EQ(renderer.GetPixels(color_target).size(), 64 * 32 * 4);

  // Resizing updates the pixel buffer capacity accordingly.
  renderer.ResizeRenderTarget(color_target, 128, 64);
  EXPECT_EQ(renderer.GetPixels(color_target).size(), 128 * 64 * 4);

  renderer.ResizeRenderTarget(color_target, 16, 8);
  EXPECT_EQ(renderer.GetPixels(color_target).size(), 16 * 8 * 4);

  renderer.ResizeRenderTarget(color_target, 0, 0);
  EXPECT_TRUE(renderer.GetPixels(color_target).empty());

  // Creating a target with zero initial dimensions defers pixel allocation
  // until ResizeRenderTarget is called.
  mjrfRenderTargetConfig deferred_config;
  mjrf_defaultRenderTargetConfig(&deferred_config);
  deferred_config.width = 0;
  deferred_config.height = 0;
  deferred_config.color_format = mjPIXEL_FORMAT_RGB8;

  Renderer::RenderTargetHandle deferred_target =
      renderer.CreateRenderTarget("deferred", deferred_config);
  EXPECT_NE(deferred_target, Renderer::kInvalidRenderTarget);
  EXPECT_NE(deferred_target, color_target);
  EXPECT_TRUE(renderer.GetPixels(deferred_target).empty());

  renderer.ResizeRenderTarget(deferred_target, 32, 24);
  EXPECT_EQ(renderer.GetPixels(deferred_target).size(), 32 * 24 * 3);
}

TEST_F(RendererTest, RenderTargetPixelFormatsAndDuplicateNames) {
  Renderer renderer(MakeOffscreenConfig());

  struct FormatCase {
    const char* name;
    mjrPixelFormat format;
    size_t bytes_per_pixel;
  };
  constexpr FormatCase kFormats[] = {
      {"r8", mjPIXEL_FORMAT_R8, 1},
      {"rgb8", mjPIXEL_FORMAT_RGB8, 3},
      {"rgba8", mjPIXEL_FORMAT_RGBA8, 4},
      {"r32f", mjPIXEL_FORMAT_R32F, 4},
  };

  constexpr int kWidth = 20;
  constexpr int kHeight = 10;
  for (const FormatCase& tc : kFormats) {
    mjrfRenderTargetConfig config;
    mjrf_defaultRenderTargetConfig(&config);
    config.width = kWidth;
    config.height = kHeight;
    config.color_format = tc.format;

    Renderer::RenderTargetHandle handle =
        renderer.CreateRenderTarget(tc.name, config);
    EXPECT_NE(handle, Renderer::kInvalidRenderTarget) << tc.name;
    EXPECT_EQ(renderer.GetRenderTargetHandle(tc.name), handle) << tc.name;
    EXPECT_EQ(renderer.GetPixels(handle).size(),
              kWidth * kHeight * tc.bytes_per_pixel)
        << tc.name;
  }

  // Creating a render target with an already-registered name raises mju_error.
  EXPECT_THAT(MjuErrorMessageFrom(+[](Renderer* r) {
                mjrfRenderTargetConfig cfg;
                mjrf_defaultRenderTargetConfig(&cfg);
                r->CreateRenderTarget("rgb8", cfg);
              })(&renderer),
              HasSubstr("Render target 'rgb8' already exists"));
}

TEST_F(RendererTest, RenderFullscreen) {
  Renderer renderer(MakeOffscreenConfig());

  mjrfContext* ctx = renderer.GetContext();
  UniquePtr<mjrfMesh> mesh = MakeQuadMesh(ctx);
  UniquePtr<mjrfTexture> texture = MakeTexture(ctx, kRed);
  UniquePtr<mjrfRenderable> renderable =
      MakeRenderable(ctx, mesh.get(), texture.get());

  mjrfRenderTargetConfig target_config;
  mjrf_defaultRenderTargetConfig(&target_config);
  target_config.width = 32;
  target_config.height = 32;
  target_config.color_format = mjPIXEL_FORMAT_RGB8;
  target_config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
  Renderer::RenderTargetHandle target =
      renderer.CreateRenderTarget("offscreen", target_config);
  ASSERT_NE(target, Renderer::kInvalidRenderTarget);

  mjrfScene* scene = renderer.GetScene("scene");
  ASSERT_NE(scene, nullptr);
  mjrf_addSceneRenderable(scene, renderable.get());

  Renderer::View views[1];
  SetupView(&views[0], renderer.GetSceneHandle("scene"), target, 32, 32);

  renderer.Render(views);

  std::span<const std::byte> pixels = renderer.GetPixels(target);
  EXPECT_EQ(pixels.size(), target_config.width * target_config.height * 3);
  EXPECT_NE(pixels.data(), nullptr);
  for (int i = 0; i < pixels.size(); i += 3) {
    EXPECT_EQ((uint8_t)pixels[i + 0], kRed[0]);
    EXPECT_EQ((uint8_t)pixels[i + 1], kRed[1]);
    EXPECT_EQ((uint8_t)pixels[i + 2], kRed[2]);
  }
  mjrf_removeSceneRenderable(scene, renderable.get());
}

TEST_F(RendererTest, RenderGrid) {
  Renderer renderer(MakeOffscreenConfig());

  mjrfContext* ctx = renderer.GetContext();

  UniquePtr<mjrfMesh> mesh = MakeQuadMesh(ctx);
  std::vector<UniquePtr<mjrfTexture>> textures;
  textures.push_back(MakeTexture(ctx, kRed));
  textures.push_back(MakeTexture(ctx, kGreen));
  textures.push_back(MakeTexture(ctx, kBlue));
  textures.push_back(MakeTexture(ctx, kWhite));

  std::vector<UniquePtr<mjrfRenderable>> renderables;
  for (int i = 0; i < textures.size(); ++i) {
    renderables.push_back(MakeRenderable(ctx, mesh.get(), textures[i].get()));
  }

  mjrfRenderTargetConfig target_config;
  mjrf_defaultRenderTargetConfig(&target_config);
  target_config.width = 32;
  target_config.height = 32;
  target_config.color_format = mjPIXEL_FORMAT_RGB8;
  target_config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
  Renderer::RenderTargetHandle target =
      renderer.CreateRenderTarget("offscreen", target_config);
  ASSERT_NE(target, Renderer::kInvalidRenderTarget);

  mjrfScene* scene0 = renderer.GetScene("scene0");
  mjrf_addSceneRenderable(scene0, renderables[0].get());
  mjrfScene* scene1 = renderer.GetScene("scene1");
  mjrf_addSceneRenderable(scene1, renderables[1].get());
  mjrfScene* scene2 = renderer.GetScene("scene2");
  mjrf_addSceneRenderable(scene2, renderables[2].get());
  mjrfScene* scene3 = renderer.GetScene("scene3");
  mjrf_addSceneRenderable(scene3, renderables[3].get());

  Renderer::View views[4];

  SetupView(&views[0], renderer.GetSceneHandle("scene0"), target, 32, 32);
  views[0].render_target = target;
  views[0].scene = renderer.GetSceneHandle("scene0");
  views[0].rel_viewport[0] = 0.0f;
  views[0].rel_viewport[1] = 0.0f;
  views[0].rel_viewport[2] = 0.5f;
  views[0].rel_viewport[3] = 0.5f;

  SetupView(&views[1], renderer.GetSceneHandle("scene1"), target, 32, 32);
  views[1].rel_viewport[0] = 0.0f;
  views[1].rel_viewport[1] = 0.5f;
  views[1].rel_viewport[2] = 0.5f;
  views[1].rel_viewport[3] = 0.5f;

  SetupView(&views[2], renderer.GetSceneHandle("scene2"), target, 32, 32);
  views[2].rel_viewport[0] = 0.5f;
  views[2].rel_viewport[1] = 0.0f;
  views[2].rel_viewport[2] = 0.5f;
  views[2].rel_viewport[3] = 0.5f;

  SetupView(&views[3], renderer.GetSceneHandle("scene3"), target, 32, 32);
  views[3].rel_viewport[0] = 0.5f;
  views[3].rel_viewport[1] = 0.5f;
  views[3].rel_viewport[2] = 0.5f;
  views[3].rel_viewport[3] = 0.5f;

  renderer.Render(views);

  std::span<const std::byte> pixels = renderer.GetPixels(target);
  EXPECT_EQ(pixels.size(), target_config.width * target_config.height * 3);
  EXPECT_NE(pixels.data(), nullptr);
  auto get_pixel = [&](int x, int y) {
    int index = (y * target_config.width + x) * 3;
    return std::make_tuple((uint8_t)pixels[index + 0],
                           (uint8_t)pixels[index + 1],
                           (uint8_t)pixels[index + 2]);
  };

  for (int x = 0; x < 16; ++x) {
    for (int y = 0; y < 16; ++y) {
      auto pixel = get_pixel(x, y);
      EXPECT_EQ(std::get<0>(pixel), kGreen[0]);
      EXPECT_EQ(std::get<1>(pixel), kGreen[1]);
      EXPECT_EQ(std::get<2>(pixel), kGreen[2]);
    }
  }
  for (int x = 16; x < 32; ++x) {
    for (int y = 0; y < 16; ++y) {
      auto pixel = get_pixel(x, y);
      EXPECT_EQ(std::get<0>(pixel), kWhite[0]);
      EXPECT_EQ(std::get<1>(pixel), kWhite[1]);
      EXPECT_EQ(std::get<2>(pixel), kWhite[2]);
    }
  }
  for (int x = 0; x < 16; ++x) {
    for (int y = 16; y < 32; ++y) {
      auto pixel = get_pixel(x, y);
      EXPECT_EQ(std::get<0>(pixel), kRed[0]);
      EXPECT_EQ(std::get<1>(pixel), kRed[1]);
      EXPECT_EQ(std::get<2>(pixel), kRed[2]);
    }
  }
  for (int x = 16; x < 32; ++x) {
    for (int y = 16; y < 32; ++y) {
      auto pixel = get_pixel(x, y);
      EXPECT_EQ(std::get<0>(pixel), kBlue[0]);
      EXPECT_EQ(std::get<1>(pixel), kBlue[1]);
      EXPECT_EQ(std::get<2>(pixel), kBlue[2]);
    }
  }
  mjrf_removeSceneRenderable(scene0, renderables[0].get());
  mjrf_removeSceneRenderable(scene1, renderables[1].get());
  mjrf_removeSceneRenderable(scene2, renderables[2].get());
  mjrf_removeSceneRenderable(scene3, renderables[3].get());
}

// a texture with an unsupported number of channels is skipped with a warning,
// rather than an mju_error which would longjmp past the objects being built
TEST_F(RendererTest, UnsupportedTextureChannelsSkipped) {
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(mj_makeSpec(),
                                                         mj_deleteSpec);
  mjsTexture* texture = mjs_addTexture(spec.get(), nullptr);
  mjs_setName(texture->element, "texture");
  texture->type = mjTEXTURE_2D;
  texture->width = 2;
  texture->height = 2;
  texture->nchannel = 2;
  const std::vector<uint8_t> data(8, 255);
  mjs_setBuffer(texture->data, data.data(), data.size());
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_compile(spec.get(), nullptr), mj_deleteModel);
  ASSERT_NE(model, nullptr) << mjs_getError(spec.get());
  ASSERT_EQ(model->tex_nchannel[0], 2);

  Renderer renderer(MakeOffscreenConfig());
  mock_warning_handler.ExpectWarnings("2-channel");
  ModelResources resources(model.get(), renderer.GetContext());
  EXPECT_EQ(resources.GetTexture(0), nullptr);
}

TEST_F(RendererTest, TextureGeneratesMipmaps) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();

  // 64x64 texture where 1 in every 4x4 block is 240 and all other texels are 0.
  // The box-filtered mip average at level >= 2 is 240 / 16 = 15, whereas
  // sampling level 0 at the 4x4 render target pixel centers (u = 8, 24, 40, 56)
  // would bilinearly sample one 240 texel and three 0 texels (240 / 4 = 60).
  constexpr int kTexSize = 64;
  std::vector<uint8_t> tex_bytes(kTexSize * kTexSize * 3, 0);
  for (int y = 0; y < kTexSize; y += 4) {
    for (int x = 0; x < kTexSize; x += 4) {
      int idx = (y * kTexSize + x) * 3;
      tex_bytes[idx + 0] = 240;
      tex_bytes[idx + 1] = 240;
      tex_bytes[idx + 2] = 240;
    }
  }

  mjrfTextureConfig tex_config;
  mjrf_defaultTextureConfig(&tex_config);
  tex_config.width = kTexSize;
  tex_config.height = kTexSize;
  tex_config.format = mjPIXEL_FORMAT_RGB8;
  tex_config.color_space = mjCOLORSPACE_LINEAR;
  UniquePtr<mjrfTexture> texture = CreateTexture(ctx, tex_config);

  mjrfTextureData tex_data;
  mjrf_defaultTextureData(&tex_data);
  tex_data.bytes = tex_bytes.data();
  tex_data.num_bytes = tex_bytes.size();
  mjrf_uploadTexture(texture.get(), &tex_data);

  UniquePtr<mjrfMesh> mesh = MakeQuadMesh(ctx, /*small=*/true);
  mjrfMaterial material;
  mjrf_defaultMaterial(&material);
  material.metallic = 0.0f;
  material.emissive_texture = texture.get();

  mjrfRenderableParams params;
  mjrf_defaultRenderableParams(&params);
  params.cast_shadow = false;
  params.receive_shadow = false;
  UniquePtr<mjrfRenderable> renderable = CreateRenderable(ctx, params);
  mjrf_setRenderableMesh(renderable.get(), mesh.get(), 0, 0);
  mjrf_setRenderableMaterial(renderable.get(), &material);

  mjrfRenderTargetConfig target_config;
  mjrf_defaultRenderTargetConfig(&target_config);
  target_config.width = 4;
  target_config.height = 4;
  target_config.color_format = mjPIXEL_FORMAT_RGB8;
  target_config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
  Renderer::RenderTargetHandle target =
      renderer.CreateRenderTarget("offscreen", target_config);
  ASSERT_NE(target, Renderer::kInvalidRenderTarget);

  mjrfScene* scene = renderer.GetScene("scene");
  mjrf_addSceneRenderable(scene, renderable.get());

  Renderer::View views[1];
  SetupView(&views[0], renderer.GetSceneHandle("scene"), target, 4, 4);
  views[0].camera.frustum_bottom = 0.0f;
  views[0].camera.frustum_top = 4.0f;
  renderer.Render(views);

  std::span<const std::byte> pixels = renderer.GetPixels(target);
  ASSERT_EQ(pixels.size(), 4 * 4 * 3);
  for (size_t i = 0; i < pixels.size(); ++i) {
    EXPECT_NEAR(static_cast<uint8_t>(pixels[i]), 15, 2);
  }

  // UI (decor) materials sample level 0 directly without mipmapping.
  mjrf_removeSceneRenderable(scene, renderable.get());
  UniquePtr<mjrfRenderable> decor_renderable =
      MakeRenderable(ctx, mesh.get(), texture.get());
  mjrf_addSceneRenderable(scene, decor_renderable.get());
  SetupView(&views[0], renderer.GetSceneHandle("scene"), target, 4, 4);
  renderer.Render(views);

  pixels = renderer.GetPixels(target);
  ASSERT_EQ(pixels.size(), 4 * 4 * 3);
  for (size_t i = 0; i < pixels.size(); ++i) {
    EXPECT_NEAR(static_cast<uint8_t>(pixels[i]), 60, 2);
  }
  mjrf_removeSceneRenderable(scene, decor_renderable.get());
}
// A texture destroyed before Filament has read its data releases the data once,
// after the upload, without touching the destroyed texture.
TEST_F(RendererTest, TextureDestroyedBeforeUploadReleasesData) {
  static int released;
  released = 0;
  {
    Renderer renderer(MakeOffscreenConfig());
    mjrfTextureConfig config;
    mjrf_defaultTextureConfig(&config);
    config.width = 4;
    config.height = 4;
    config.format = mjPIXEL_FORMAT_RGB8;
    UniquePtr<mjrfTexture> texture =
        CreateTexture(renderer.GetContext(), config);

    auto* bytes = new std::vector<uint8_t>(4 * 4 * 3, 255);
    mjrfTextureData data;
    mjrf_defaultTextureData(&data);
    data.bytes = bytes->data();
    data.num_bytes = bytes->size();
    data.user_data = bytes;
    data.release = +[](void* user_data) {
      delete static_cast<std::vector<uint8_t>*>(user_data);
      released++;
    };
    mjrf_uploadTexture(texture.get(), &data);
    texture.reset();
  }
  EXPECT_EQ(released, 1);
}

TEST_F(RendererTest, WaitForFrameFlushesSubmittedFrame) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();
  mjrfScene* scene = renderer.GetScene("scene");

  mjrfTextureConfig tex_config;
  mjrf_defaultTextureConfig(&tex_config);
  tex_config.width = 4;
  tex_config.height = 4;
  tex_config.format = mjPIXEL_FORMAT_RGB8;
  UniquePtr<mjrfTexture> texture = CreateTexture(ctx, tex_config);

  std::vector<uint8_t> tex_bytes(4 * 4 * 3, 255);
  int released = 0;
  mjrfTextureData tex_data;
  mjrf_defaultTextureData(&tex_data);
  tex_data.bytes = tex_bytes.data();
  tex_data.num_bytes = tex_bytes.size();
  tex_data.user_data = &released;
  tex_data.release =
      +[](void* user_data) { (*static_cast<int*>(user_data))++; };
  mjrf_uploadTexture(texture.get(), &tex_data);

  mjrfRenderRequest req;
  mjrf_defaultRenderRequest(&req);
  req.scene = scene;
  req.target = nullptr;
  req.viewport = {0, 0, 16, 16};
  req.render_opts.post_processing = false;
  req.render_opts.shadow.type = mjSHADOW_TYPE_NONE;
  req.render_opts.reflection.enable = false;
  req.camera.orthographic = true;
  req.camera.pos[2] = 1.0f;
  req.camera.forward[2] = -1.0f;
  req.camera.up[1] = 1.0f;
  req.camera.frustum_near = 0.0f;
  req.camera.frustum_far = 1.0f;
  req.camera.frustum_center = 8.0f;
  req.camera.frustum_width = 8.0f;
  req.camera.frustum_bottom = 16.0f;

  mjrfFrameHandle frame = mjrf_render(ctx, &req, 1, nullptr, 0);
  EXPECT_GT(frame, 0);

  mjrf_waitForFrame(ctx, frame);
  EXPECT_EQ(released, 1);

  // Waiting again on an already-completed or zero handle is a safe no-op.
  mjrf_waitForFrame(ctx, frame);
  mjrf_waitForFrame(ctx, 0);
  EXPECT_EQ(released, 1);
}

TEST_F(RendererTest, MeshReuploadReleasesResources) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();
  UniquePtr<mjrfMesh> mesh = MakeQuadMesh(ctx);

  static const float vertices[] = {
      -256.0f, -256.0f, 256.0f, -256.0f, -256.0f, 256.0f, 256.0f, 256.0f,
  };
  static const float uvs[] = {
      0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f,
  };
  static const uint8_t colors[] = {
      255, 255, 255, 255, 255, 255, 255, 255,
      255, 255, 255, 255, 255, 255, 255, 255,
  };
  static const uint16_t indices[] = {0, 1, 2, 1, 3, 2};

  UniquePtr<mjrfTexture> texture = MakeTexture(ctx, kRed);
  UniquePtr<mjrfRenderable> renderable =
      MakeRenderable(ctx, mesh.get(), texture.get());

  mjrfRenderTargetConfig target_config;
  mjrf_defaultRenderTargetConfig(&target_config);
  target_config.width = 32;
  target_config.height = 32;
  target_config.color_format = mjPIXEL_FORMAT_RGB8;
  target_config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
  Renderer::RenderTargetHandle target =
      renderer.CreateRenderTarget("offscreen_mesh", target_config);
  ASSERT_NE(target, Renderer::kInvalidRenderTarget);

  mjrfScene* scene = renderer.GetScene("scene");
  ASSERT_NE(scene, nullptr);
  mjrf_addSceneRenderable(scene, renderable.get());

  Renderer::View views[1];
  SetupView(&views[0], renderer.GetSceneHandle("scene"), target, 32, 32);

  int release_count_1 = 0;
  mjrfMeshData data1;
  mjrf_defaultMeshData(&data1);
  data1.num_vertices = 4;
  data1.vertices[0] = vertices;
  data1.vertices[1] = uvs;
  data1.vertices[2] = colors;
  data1.num_indices = 6;
  data1.indices = indices;
  data1.release = +[](void* user) { (*static_cast<int*>(user))++; };
  data1.user_data = &release_count_1;
  mjrf_uploadMesh(mesh.get(), &data1);

  renderer.Render(views);
  EXPECT_EQ(release_count_1, 1);

  int release_count_2 = 0;
  mjrfMeshData data2;
  mjrf_defaultMeshData(&data2);
  data2.num_vertices = 4;
  data2.vertices[0] = vertices;
  data2.vertices[1] = uvs;
  data2.vertices[2] = colors;
  data2.num_indices = 6;
  data2.indices = indices;
  data2.release = +[](void* user) { (*static_cast<int*>(user))++; };
  data2.user_data = &release_count_2;
  mjrf_uploadMesh(mesh.get(), &data2);

  renderer.Render(views);
  EXPECT_EQ(release_count_2, 1);

  mjrf_removeSceneRenderable(scene, renderable.get());
}

// Submits an empty frame and blocks until Filament has executed every queued
// command and dispatched the resulting BufferDescriptor release callbacks.
static void RenderEmptyFrameAndWait(mjrfContext* ctx, mjrfScene* scene) {
  mjrfRenderRequest req;
  mjrf_defaultRenderRequest(&req);
  req.scene = scene;
  req.target = nullptr;
  req.viewport = {0, 0, 16, 16};
  req.render_opts.post_processing = false;
  req.render_opts.shadow.type = mjSHADOW_TYPE_NONE;
  req.render_opts.reflection.enable = false;
  req.camera.orthographic = true;
  req.camera.pos[2] = 1.0f;
  req.camera.forward[2] = -1.0f;
  req.camera.up[1] = 1.0f;
  req.camera.frustum_near = 0.0f;
  req.camera.frustum_far = 1.0f;
  req.camera.frustum_center = 8.0f;
  req.camera.frustum_width = 8.0f;
  req.camera.frustum_bottom = 16.0f;
  mjrfFrameHandle frame = mjrf_render(ctx, &req, 1, nullptr, 0);
  mjrf_waitForFrame(ctx, frame);
}

// Regression test for a use-after-free: mjrf_uploadMesh only queues the vertex
// and index buffers on Filament's command stream, which references the caller's
// memory (and Mesh-internal index/orientation scratch buffers) until the
// backend copies it. Destroying the mesh before that happens (e.g. when
// ModelResources re-creates meshes) used to run data.release and free the
// internal buffers synchronously in ~Mesh, so the backend later read freed
// memory. The release must be deferred until Filament has consumed the buffers.
TEST_F(RendererTest, MeshDestroyedBeforeFlushDefersRelease) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();

  // Separate normals and implicit indices exercise every internal allocation:
  // orientations, the index sequence and the wireframe indices.
  mjrfMeshConfig config;
  mjrf_defaultMeshConfig(&config);
  config.num_attributes = 2;
  config.attributes[0].usage = mjVERTEX_ATTRIBUTE_USAGE_POSITION;
  config.attributes[0].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;
  config.attributes[1].usage = mjVERTEX_ATTRIBUTE_USAGE_NORMAL;
  config.attributes[1].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;
  config.max_vertices = 3;
  config.max_indices = 3;
  config.interleaved = false;
  config.index_type = mjINDEX_TYPE_U16;
  config.primitive_type = mjMESH_PRIMITIVE_TYPE_TRIANGLES;
  UniquePtr<mjrfMesh> mesh = CreateMesh(ctx, config);

  struct HeapPayload {
    std::vector<float> positions = {
        -1.0f, -1.0f, 0.0f, 1.0f, -1.0f, 0.0f, 0.0f, 1.0f, 0.0f,
    };
    std::vector<float> normals = {
        0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f,
    };
    int* release_count = nullptr;
  };

  int release_count = 0;
  auto* payload = new HeapPayload{.release_count = &release_count};

  mjrfMeshData data;
  mjrf_defaultMeshData(&data);
  data.num_vertices = 3;
  data.vertices[0] = payload->positions.data();
  data.vertices[1] = payload->normals.data();
  data.num_indices = 3;
  data.indices = nullptr;
  data.user_data = payload;
  data.release = +[](void* user) {
    auto* p = static_cast<HeapPayload*>(user);
    (*p->release_count)++;
    delete p;
  };
  EXPECT_EQ(release_count, 0);
  mjrf_uploadMesh(mesh.get(), &data);
  EXPECT_EQ(release_count, 0);
  mesh.reset();

  // Filament has not executed the queued uploads yet, so the payload must
  // still be alive.
  EXPECT_EQ(release_count, 0);

  RenderEmptyFrameAndWait(ctx, renderer.GetScene("scene"));
  EXPECT_EQ(release_count, 1);
}

// Two uploads queued on the same mesh before a flush each own their buffers
// until Filament consumes them; the second upload must not drop or release the
// first upload's data early.
TEST_F(RendererTest, MeshReuploadBeforeFlushReleasesBothUploads) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();
  UniquePtr<mjrfMesh> mesh = MakeQuadMesh(ctx);

  struct HeapQuad {
    std::vector<float> vertices = {
        -256.0f, -256.0f, 256.0f, -256.0f, -256.0f, 256.0f, 256.0f, 256.0f,
    };
    std::vector<float> uvs = {
        0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f,
    };
    std::vector<uint8_t> colors = std::vector<uint8_t>(16, 255);
    std::vector<uint16_t> indices = {0, 1, 2, 1, 3, 2};
    int* release_count = nullptr;
  };

  auto upload = [&](int* count) {
    auto* quad = new HeapQuad{.release_count = count};
    mjrfMeshData data;
    mjrf_defaultMeshData(&data);
    data.num_vertices = 4;
    data.vertices[0] = quad->vertices.data();
    data.vertices[1] = quad->uvs.data();
    data.vertices[2] = quad->colors.data();
    data.num_indices = 6;
    data.indices = quad->indices.data();
    data.user_data = quad;
    data.release = +[](void* user) {
      auto* q = static_cast<HeapQuad*>(user);
      (*q->release_count)++;
      delete q;
    };
    mjrf_uploadMesh(mesh.get(), &data);
  };

  int release_count_1 = 0;
  int release_count_2 = 0;
  upload(&release_count_1);
  upload(&release_count_2);
  EXPECT_EQ(release_count_1, 0);
  EXPECT_EQ(release_count_2, 0);

  RenderEmptyFrameAndWait(ctx, renderer.GetScene("scene"));
  EXPECT_EQ(release_count_1, 1);
  EXPECT_EQ(release_count_2, 1);
}

TEST_F(RendererTest, MeshWireframeValidationAndRender) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();

  mjrfMeshConfig cfg;
  mjrf_defaultMeshConfig(&cfg);
  cfg.max_vertices = 3;
  cfg.max_indices = 3;
  cfg.index_type = mjINDEX_TYPE_U16;
  cfg.primitive_type = mjMESH_PRIMITIVE_TYPE_TRIANGLES;
  cfg.num_attributes = 3;
  cfg.attributes[0] = {mjVERTEX_ATTRIBUTE_USAGE_POSITION,
                       mjVERTEX_ATTRIBUTE_TYPE_FLOAT3};
  cfg.attributes[1] = {mjVERTEX_ATTRIBUTE_USAGE_UV,
                       mjVERTEX_ATTRIBUTE_TYPE_FLOAT2};
  cfg.attributes[2] = {mjVERTEX_ATTRIBUTE_USAGE_COLOR,
                       mjVERTEX_ATTRIBUTE_TYPE_UBYTE4};

  // Negative, odd, overflowing, and line-primitive max_wireframe_indices are
  // rejected.
  const struct {
    mjtSize value;
    const char* warning;
  } kBadMaxCases[] = {
      {-1, "Invalid max_wireframe_indices"},
      {static_cast<mjtSize>(std::numeric_limits<int>::max()) + 1,
       "exceeds INT_MAX"},
      {3, "must be even"},
  };
  for (const auto& [bad_max, warning] : kBadMaxCases) {
    cfg.max_wireframe_indices = bad_max;
    EXPECT_CALL(mock_warning_handler, Warn(HasSubstr(warning)))
        .WillOnce(Return());
    EXPECT_THAT(CreateMesh(ctx, cfg), IsNull());
  }
  cfg.max_wireframe_indices = 2;
  cfg.primitive_type = mjMESH_PRIMITIVE_TYPE_LINES;
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("triangle primitive type")))
      .WillOnce(Return());
  EXPECT_THAT(CreateMesh(ctx, cfg), IsNull());
  cfg.primitive_type = mjMESH_PRIMITIVE_TYPE_TRIANGLES;

  static const float kPos[] = {2, 2, 0, 14, 2, 0, 2, 14, 0};
  static const float kUv[] = {0, 0, 1, 0, 0, 1};
  static const uint8_t kCol[] = {
      255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
  };
  static const uint16_t kIdx[] = {0, 1, 2};
  static const uint16_t kWire[] = {0, 1, 1, 2};
  static const uint32_t kIdx32[] = {0, 1, 2};
  static const uint32_t kWire32[] = {0, 1, 1, 2};

  int released = 0;
  mjrfMeshData data;
  mjrf_defaultMeshData(&data);
  data.num_vertices = 3;
  data.vertices[0] = kPos;
  data.vertices[1] = kUv;
  data.vertices[2] = kCol;
  data.num_indices = 3;
  data.indices = kIdx;
  data.bounds_min[0] = 2.0f;
  data.bounds_min[1] = 2.0f;
  data.bounds_min[2] = -0.01f;
  data.bounds_max[0] = 14.0f;
  data.bounds_max[1] = 14.0f;
  data.bounds_max[2] = 0.01f;
  data.user_data = &released;
  data.release = +[](void* u) { (*static_cast<int*>(u))++; };

  // max_wireframe_indices == 0 rejects non-zero uploads and invokes release.
  cfg.max_wireframe_indices = 0;
  UniquePtr<mjrfMesh> zero_cap = CreateMesh(ctx, cfg);
  ASSERT_THAT(zero_cap, NotNull());
  data.num_wireframe_indices = 4;
  data.wireframe_indices = kWire;
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Wireframe index count does not match config")))
      .WillOnce(Return());
  mjrf_uploadMesh(zero_cap.get(), &data);
  EXPECT_EQ(released, 1);

  // Initial upload on custom-wireframe mesh must supply wireframe indices, and
  // non-matching counts or null data are rejected.
  cfg.max_wireframe_indices = 4;
  UniquePtr<mjrfMesh> cap4 = CreateMesh(ctx, cfg);
  ASSERT_THAT(cap4, NotNull());
  for (mjtSize bad_count : {mjtSize{0}, mjtSize{6}, mjtSize{-2}, mjtSize{2}}) {
    data.num_wireframe_indices = bad_count;
    data.wireframe_indices = bad_count == 0 ? nullptr : kWire;
    EXPECT_CALL(mock_warning_handler,
                Warn(HasSubstr("Wireframe index count does not match config")))
        .WillOnce(Return());
    mjrf_uploadMesh(cap4.get(), &data);
  }
  EXPECT_EQ(released, 5);

  data.num_wireframe_indices = 4;
  data.wireframe_indices = nullptr;
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Invalid (null) wireframe index data")))
      .WillOnce(Return());
  mjrf_uploadMesh(cap4.get(), &data);
  EXPECT_EQ(released, 6);

  // Rendering in wireframe mode before wireframe buffer initialization is safe
  // (does not reinterpret triangle indices as lines).
  UniquePtr<mjrfTexture> white_tex = MakeTexture(ctx, kWhite);
  UniquePtr<mjrfRenderable> renderable =
      MakeRenderable(ctx, cap4.get(), white_tex.get());
  mjrfScene* scene = renderer.GetScene("wf");
  mjrf_addSceneRenderable(scene, renderable.get());

  mjrfRenderTargetConfig tcfg;
  mjrf_defaultRenderTargetConfig(&tcfg);
  tcfg.width = 16;
  tcfg.height = 16;
  tcfg.color_format = mjPIXEL_FORMAT_RGB8;
  tcfg.depth_format = mjPIXEL_FORMAT_DEPTH32F;
  Renderer::RenderTargetHandle target =
      renderer.CreateRenderTarget("wf_target", tcfg);

  auto has_nonzero = [&]() {
    for (std::byte b : renderer.GetPixels(target)) {
      if (b != std::byte{0}) return true;
    }
    return false;
  };
  Renderer::View views[1];
  SetupView(&views[0], renderer.GetSceneHandle("wf"), target, 16, 16);
  views[0].camera.frustum_far = 2.0f;
  views[0].draw_mode = mjDRAW_MODE_WIREFRAME;
  renderer.Render(views);
  EXPECT_FALSE(has_nonzero());
  renderer.Render(views);
  EXPECT_FALSE(has_nonzero());

  // Valid U16 upload populates the wireframe buffer and renders on the next
  // wireframe frame without toggling draw_mode; subsequent vertex-only update
  // (0) leaves it intact.
  data.num_wireframe_indices = 4;
  data.wireframe_indices = kWire;
  mjrf_uploadMesh(cap4.get(), &data);
  renderer.Render(views);
  EXPECT_TRUE(has_nonzero());
  EXPECT_EQ(released, 7);

  data.num_indices = 0;
  data.indices = nullptr;
  data.num_wireframe_indices = 0;
  data.wireframe_indices = nullptr;
  mjrf_uploadMesh(cap4.get(), &data);
  renderer.Render(views);
  EXPECT_EQ(released, 8);

  // Sub-range render on a custom wireframe mesh warns and renders safely.
  mjrf_setRenderableMesh(renderable.get(), cap4.get(), 0, 2);
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Wireframe sub-range rendering is unsupported")))
      .WillOnce(Return());
  renderer.Render(views);

  // Valid U32 custom wireframe upload and render.
  cfg.index_type = mjINDEX_TYPE_U32;
  UniquePtr<mjrfMesh> cap4_u32 = CreateMesh(ctx, cfg);
  ASSERT_THAT(cap4_u32, NotNull());
  data.num_indices = 3;
  data.indices = kIdx32;
  data.num_wireframe_indices = 4;
  data.wireframe_indices = kWire32;
  mjrf_uploadMesh(cap4_u32.get(), &data);
  mjrf_setRenderableMesh(renderable.get(), cap4_u32.get(), 0, 0);
  renderer.Render(views);
  EXPECT_EQ(released, 9);

  views[0].draw_mode = mjDRAW_MODE_DEFAULT;
  renderer.Render(views);
  mjrf_removeSceneRenderable(scene, renderable.get());
}

TEST_F(RendererTest, WireframeOverlayDefaultAndLifecycle) {
  mjrfRenderRequest default_req;
  mjrf_defaultRenderRequest(&default_req);
  EXPECT_EQ(default_req.render_opts.wireframe.mode, mjWIREFRAME_MODE_DISABLED);

  Renderer::View default_view;
  EXPECT_EQ(default_view.render_opts.wireframe.mode, mjWIREFRAME_MODE_DISABLED);

  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();
  mjrfScene* scene = renderer.GetScene("scene");
  Renderer::SceneHandle scene_handle = renderer.GetSceneHandle("scene");

  mjrfRenderTargetConfig target_cfg;
  mjrf_defaultRenderTargetConfig(&target_cfg);
  target_cfg.width = 16;
  target_cfg.height = 16;
  target_cfg.color_format = mjPIXEL_FORMAT_RGB8;
  Renderer::RenderTargetHandle target =
      renderer.CreateRenderTarget("out", target_cfg);

  mjrfRenderableParams params;
  mjrf_defaultRenderableParams(&params);
  mjrfMaterial mat;
  mjrf_defaultMaterial(&mat);

  auto capsule = CreateRenderable(ctx, params);
  mjrf_setRenderableGeomMesh(capsule.get(), mjGEOM_CAPSULE, 4, 6, 1);
  mjrf_setRenderableMaterial(capsule.get(), &mat);
  mjrf_addSceneRenderable(scene, capsule.get());

  auto plane = CreateRenderable(ctx, params);
  mjrf_setRenderableGeomMesh(plane.get(), mjGEOM_PLANE, 1, 6, 2);
  mjrf_setRenderableMaterial(plane.get(), &mat);
  const float inf_size[3] = {0.0f, 0.0f, 0.1f};
  mjrf_setRenderableSize(plane.get(), inf_size);
  mjrf_addSceneRenderable(scene, plane.get());

  auto line = CreateRenderable(ctx, params);
  mjrf_setRenderableGeomMesh(line.get(), mjGEOM_LINE, 1, 1, 1);
  mjrf_setRenderableMaterial(line.get(), &mat);
  mjrf_addSceneRenderable(scene, line.get());

  // MakeQuadMesh has no bounding box, so Filament requires shadows disabled.
  mjrfRenderableParams quad_params = params;
  quad_params.cast_shadow = false;
  quad_params.receive_shadow = false;
  UniquePtr<mjrfMesh> mesh1 = MakeQuadMesh(ctx, /*small=*/true);
  UniquePtr<mjrfMesh> mesh2 = MakeQuadMesh(ctx, /*small=*/false);
  static const float line_verts[] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
  static const uint16_t line_indices[] = {0, 1};
  mjrfMeshConfig line_cfg;
  mjrf_defaultMeshConfig(&line_cfg);
  line_cfg.num_attributes = 1;
  line_cfg.attributes[0].usage = mjVERTEX_ATTRIBUTE_USAGE_POSITION;
  line_cfg.attributes[0].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;
  line_cfg.max_vertices = 2;
  line_cfg.max_indices = 2;
  line_cfg.index_type = mjINDEX_TYPE_U16;
  line_cfg.primitive_type = mjMESH_PRIMITIVE_TYPE_LINES;
  UniquePtr<mjrfMesh> line_mesh = CreateMesh(ctx, line_cfg);
  mjrfMeshData line_data;
  mjrf_defaultMeshData(&line_data);
  line_data.num_vertices = 2;
  line_data.vertices[0] = line_verts;
  line_data.num_indices = 2;
  line_data.indices = line_indices;
  mjrf_uploadMesh(line_mesh.get(), &line_data);
  auto custom = CreateRenderable(ctx, quad_params);
  mjrf_setRenderableMesh(custom.get(), mesh1.get(), 0, 0);
  mjrf_setRenderableMaterial(custom.get(), &mat);
  mjrf_addSceneRenderable(scene, custom.get());

  Renderer::View view;
  SetupView(&view, scene_handle, target, 16, 16);
  view.render_opts.wireframe.mode = mjWIREFRAME_MODE_OVERLAY;
  renderer.Render({&view, 1});

  // Replace mesh, switch plane to finite, toggle transparency, and re-render.
  mjrf_setRenderableMesh(custom.get(), mesh2.get(), 0, 0);
  const float finite_size[3] = {1.0f, 1.0f, 0.1f};
  mjrf_setRenderableSize(plane.get(), finite_size);
  mat.color[3] = 0.5f;
  mjrf_setRenderableMaterial(capsule.get(), &mat);
  mjrf_setRenderableMaterial(plane.get(), &mat);
  mjrf_setRenderableMaterial(custom.get(), &mat);
  renderer.Render({&view, 1});

  // Replace mesh on translucent renderable and toggle back opaque ->
  // translucent to verify wireframe_depth_entity updates, deactivates, and
  // reactivates.
  mjrf_setRenderableMesh(custom.get(), mesh1.get(), 0, 0);
  renderer.Render({&view, 1});
  mat.color[3] = 1.0f;
  mjrf_setRenderableMaterial(capsule.get(), &mat);
  renderer.Render({&view, 1});
  mat.color[3] = 0.5f;
  mjrf_setRenderableMaterial(capsule.get(), &mat);
  renderer.Render({&view, 1});

  // Toggle across draw modes, batch overlay-on and overlay-off views together,
  // swap a triangle mesh to a line mesh, and turn overlay off before destroy.
  view.draw_mode = mjDRAW_MODE_WIREFRAME;
  renderer.Render({&view, 1});
  view.draw_mode = mjDRAW_MODE_DEFAULT;
  Renderer::View view_on = view;
  view_on.rel_viewport[2] = 0.5f;
  Renderer::View view_off;
  SetupView(&view_off, scene_handle, target, 16, 16);
  view_off.rel_viewport[0] = 0.5f;
  view_off.rel_viewport[2] = 0.5f;
  const Renderer::View batch[] = {view_on, view_off};
  renderer.Render(batch);
  mjrf_setRenderableMesh(custom.get(), line_mesh.get(), 0, 0);
  renderer.Render({&view, 1});
  // Exercise mjWIREFRAME_MODE_EXCLUSIVE, disable overlay so unused overlay
  // material instances are reclaimed, then re-enable overlay and disable again.
  view.render_opts.wireframe.mode = mjWIREFRAME_MODE_EXCLUSIVE;
  renderer.Render({&view, 1});
  view.render_opts.wireframe.mode = mjWIREFRAME_MODE_DISABLED;
  renderer.Render({&view, 1});
  view.render_opts.wireframe.mode = mjWIREFRAME_MODE_OVERLAY;
  renderer.Render({&view, 1});
  view.render_opts.wireframe.mode = mjWIREFRAME_MODE_DISABLED;
  renderer.Render({&view, 1});

  EXPECT_EQ(renderer.GetPixels(target).size(), 16u * 16u * 3u);
  custom.reset();
  line.reset();
  plane.reset();
  capsule.reset();
  line_mesh.reset();
  mesh1.reset();
  mesh2.reset();
}

}  // namespace
}  // namespace mujoco
