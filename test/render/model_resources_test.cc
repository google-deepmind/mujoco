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

#include "src/render/filament/support/model_resources.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "absl/strings/substitute.h"
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "src/render/filament/private/types.h"
#include "src/render/filament/support/mjrf_ptr.h"
#include "src/render/filament/support/model_lights.h"
#include "src/render/filament/support/model_renderables.h"
#include "src/render/filament/support/renderer.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::HasSubstr;
using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::Return;

mjrfContextConfig MakeOffscreenConfig() {
  mjrfContextConfig config;
  mjrf_defaultContextConfig(&config);
  config.native_window = nullptr;
  config.software_rendering = true;
  config.graphics_api = mjGRAPHICS_API_VULKAN;
  return config;
}

// A model whose texture files are in test/render/testdata, compiled eager or
// with <compiler passthrough="textures"/>.
static MjModelPtr LoadTexturedModel(std::string_view assets,
                                    std::string_view body, bool by_reference) {
  std::string xml =
      absl::Substitute(R"(
  <mujoco>
    <compiler texturedir="$0" passthrough="$1"/>
    <asset>
      $2
    </asset>
    <worldbody>
      $3
    </worldbody>
  </mujoco>
  )",
                       GetTestDataFilePath("render/testdata"),
                       by_reference ? "textures" : "none", assets, body);
  std::array<char, 1024> error;
  MjModelPtr model = LoadModelFromString(xml, error.data(), error.size());
  EXPECT_THAT(model, NotNull()) << error.data();
  return model;
}

// Renders the model of the given resources into a 64x64 RGB image, from a
// camera on the -y axis looking at the origin.
static std::vector<uint8_t> RenderModel(Renderer& renderer,
                                        ModelResources& resources) {
  const mjModel* model = resources.GetModel();
  mjData* data = mj_makeData(model);
  mj_forward(model, data);

  mjrfScene* scene = renderer.GetScene("scene");
  ModelRenderables renderables(scene, &resources);
  ModelLights lights(scene, &resources);
  renderables.Update(data);
  lights.Update(data);
  mj_deleteData(data);

  Renderer::RenderTargetHandle target =
      renderer.GetRenderTargetHandle("target");
  if (target == Renderer::kInvalidRenderTarget) {
    mjrfRenderTargetConfig config;
    mjrf_defaultRenderTargetConfig(&config);
    config.width = 64;
    config.height = 64;
    config.color_format = mjPIXEL_FORMAT_RGB8;
    config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
    target = renderer.CreateRenderTarget("target", config);
  }

  Renderer::View views[1];
  Renderer::View& view = views[0];
  view.render_target = target;
  view.scene = renderer.GetSceneHandle("scene");
  view.camera.pos[1] = -4.0f;
  view.camera.forward[1] = 1.0f;
  view.camera.up[2] = 1.0f;
  view.camera.frustum_bottom = -0.05f;
  view.camera.frustum_top = 0.05f;
  view.camera.frustum_near = 0.1f;
  view.camera.frustum_far = 50.0f;
  view.render_opts.post_processing = false;
  view.render_opts.shadow.type = mjSHADOW_TYPE_NONE;
  view.render_opts.reflection.enable = false;
  renderer.Render(views);
  std::span<const std::byte> pixels = renderer.GetPixels(target);
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(pixels.data());
  return std::vector<uint8_t>(bytes, bytes + pixels.size());
}

using ModelTextureTest = MujocoTest;

static constexpr char kPngAndKtxAssets[] = R"(
      <texture name="pattern" type="2d" file="test-pattern.png"/>
      <texture name="ibl" type="2d" file="ibl.ktx"/>
      <material name="pattern" texture="pattern"/>
)";
static constexpr char kPngAndKtxBody[] = R"(
      <light type="image" texture="ibl" intensity="10000"/>
      <geom type="box" size="1 1 1" material="pattern"/>
)";

// A PNG texture loaded with mj_loadTexture and a KTX read as bytes from the
// resource system render the same image as their eager counterparts.
TEST_F(ModelTextureTest, ByReferenceRendersLikeEager) {
  MjModelPtr eager = LoadTexturedModel(kPngAndKtxAssets, kPngAndKtxBody, false);
  MjModelPtr byref = LoadTexturedModel(kPngAndKtxAssets, kPngAndKtxBody, true);
  ASSERT_THAT(eager, NotNull());
  ASSERT_THAT(byref, NotNull());
  ASSERT_EQ(byref->tex_adr[0], -1);
  ASSERT_EQ(byref->tex_adr[1], -1);

  Renderer renderer(MakeOffscreenConfig());
  ModelResources eager_resources(eager.get(), renderer.GetContext());
  std::vector<uint8_t> expected = RenderModel(renderer, eager_resources);

  ModelResources byref_resources(byref.get(), renderer.GetContext());
  EXPECT_THAT(byref_resources.GetTexture(0), NotNull());
  EXPECT_THAT(byref_resources.GetTexture(1), NotNull());
  std::vector<uint8_t> actual = RenderModel(renderer, byref_resources);

  // the box fills the image with the pattern, which is not a flat color
  EXPECT_NE(std::count(expected.begin(), expected.end(), expected[0]),
            static_cast<std::ptrdiff_t>(expected.size()));
  EXPECT_EQ(actual, expected);
}

// A 1x1 single-channel decoded texture is uploaded as R8, not misclassified as
// a KTX blob, and KTX content_type detection strips MIME parameters.
TEST_F(ModelTextureTest, SingleChannel1x1IsNotKtx) {
  Renderer renderer(MakeOffscreenConfig());
  mjSpec* spec = mj_makeSpec();
  mjsTexture* r8 = mjs_addTexture(spec, nullptr);
  mjs_setName(r8->element, "r8");
  r8->type = mjTEXTURE_2D;
  r8->width = 1;
  r8->height = 1;
  r8->nchannel = 1;
  const std::byte px[1] = {std::byte{128}};
  mjs_setBuffer(r8->data, px, 1);
  MjModelPtr r8_model(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  ASSERT_THAT(r8_model, NotNull());
  ModelResources r8_resources(r8_model.get(), renderer.GetContext());
  const mjrfTexture* r8_tex = r8_resources.GetTexture(0);
  ASSERT_THAT(r8_tex, NotNull());
  EXPECT_EQ(mjrf_getTextureWidth(r8_tex), 1);
  EXPECT_EQ(mjrf_getTextureHeight(r8_tex), 1);

  static constexpr char kParamMime[] = R"(
      <texture name="ibl" type="2d" file="ibl.ktx"
          content_type="image/ktx;version=1"/>
  )";
  MjModelPtr ktx = LoadTexturedModel(kParamMime, "", false);
  ASSERT_THAT(ktx, NotNull());
  ModelResources ktx_resources(ktx.get(), renderer.GetContext());
  const mjrfTexture* ktx_tex = ktx_resources.GetTexture(0);
  ASSERT_THAT(ktx_tex, NotNull());
  EXPECT_GT(mjrf_getTextureHeight(ktx_tex), 1);
}

// Raw embedded PNG and KTX textures (width == height == 0, verbatim bytes in
// tex_data) render identically to eager decoded textures.
TEST_F(ModelTextureTest, RawEmbeddedRendersLikeEager) {
  static constexpr char kRawAssets[] = R"(
      <texture name="pattern" type="2d" file="test-pattern.png" embed="raw"/>
      <texture name="ibl" type="2d" file="ibl.ktx" embed="raw"/>
      <material name="pattern" texture="pattern"/>
  )";
  MjModelPtr eager = LoadTexturedModel(kPngAndKtxAssets, kPngAndKtxBody, false);
  MjModelPtr raw = LoadTexturedModel(kRawAssets, kPngAndKtxBody, false);
  ASSERT_THAT(eager, NotNull());
  ASSERT_THAT(raw, NotNull());
  EXPECT_GE(raw->tex_adr[0], 0);
  EXPECT_EQ(raw->tex_width[0], 0);
  EXPECT_EQ(raw->tex_height[0], 0);
  EXPECT_GT(raw->tex_datanum[0], 0);
  EXPECT_LT(raw->tex_datanum[0], eager->tex_datanum[0]);
  EXPECT_EQ(eager->tex_width[1], 0);
  EXPECT_EQ(eager->tex_height[1], 0);
  EXPECT_EQ(raw->tex_datanum[1], eager->tex_datanum[1]);

  Renderer renderer(MakeOffscreenConfig());
  ModelResources eager_resources(eager.get(), renderer.GetContext());
  ModelResources raw_resources(raw.get(), renderer.GetContext());
  EXPECT_THAT(raw_resources.GetTexture(0), NotNull());
  EXPECT_THAT(raw_resources.GetTexture(1), NotNull());
  EXPECT_EQ(RenderModel(renderer, raw_resources),
            RenderModel(renderer, eager_resources));
}
// A by-reference PNG authored colorspace="auto" keeps auto in the model; the
// renderer uploads it with the colorspace the file resolves to (sRGB here).
TEST_F(ModelTextureTest, ByReferenceResolvesAutoColorspace) {
  static constexpr char kAuto[] = R"(
      <texture name="pattern" type="2d" file="test-pattern.png"/>
      <material name="pattern" texture="pattern"/>
  )";
  static constexpr char kLinear[] = R"(
      <texture name="pattern" type="2d" file="test-pattern.png"
          colorspace="linear"/>
      <material name="pattern" texture="pattern"/>
  )";
  static constexpr char kBody[] = R"(
      <geom type="box" size="1 1 1" material="pattern"/>
  )";
  MjModelPtr eager = LoadTexturedModel(kAuto, kBody, false);
  MjModelPtr byref = LoadTexturedModel(kAuto, kBody, true);
  MjModelPtr linear = LoadTexturedModel(kLinear, kBody, true);
  ASSERT_THAT(eager, NotNull());
  ASSERT_THAT(byref, NotNull());
  ASSERT_THAT(linear, NotNull());
  ASSERT_EQ(eager->tex_colorspace[0], mjCOLORSPACE_SRGB);
  ASSERT_EQ(byref->tex_colorspace[0], mjCOLORSPACE_AUTO);

  Renderer renderer(MakeOffscreenConfig());
  ModelResources eager_resources(eager.get(), renderer.GetContext());
  ModelResources byref_resources(byref.get(), renderer.GetContext());
  ModelResources linear_resources(linear.get(), renderer.GetContext());
  std::vector<uint8_t> expected = RenderModel(renderer, eager_resources);
  EXPECT_EQ(RenderModel(renderer, byref_resources), expected);
  EXPECT_NE(RenderModel(renderer, linear_resources), expected);
}

// Two by-reference textures with the same file and decode parameters share one
// GPU texture; different parameters or embedded textures do not.
TEST_F(ModelTextureTest, ByReferenceSharesUploads) {
  static constexpr char kAssets[] = R"(
      <texture name="a" type="2d" file="test-pattern.png"/>
      <texture name="b" type="2d" file="test-pattern.png"/>
      <texture name="rgba" type="2d" file="test-pattern.png" nchannel="4"/>
      <texture name="linear" type="2d" file="test-pattern.png"
          colorspace="linear"/>
      <texture name="ktx" type="2d" file="ibl.ktx"/>
      <texture name="ktx2" type="2d" file="ibl.ktx" content_type="image/ktx"/>
  )";
  MjModelPtr eager = LoadTexturedModel(kAssets, "", false);
  MjModelPtr byref = LoadTexturedModel(kAssets, "", true);
  ASSERT_THAT(eager, NotNull());
  ASSERT_THAT(byref, NotNull());

  Renderer renderer(MakeOffscreenConfig());
  ModelResources eager_resources(eager.get(), renderer.GetContext());
  EXPECT_NE(eager_resources.GetTexture(0), eager_resources.GetTexture(1));

  ModelResources byref_resources(byref.get(), renderer.GetContext());
  const mjrfTexture* a = byref_resources.GetTexture(0);
  ASSERT_THAT(a, NotNull());
  EXPECT_EQ(byref_resources.GetTexture(1), a);
  EXPECT_NE(byref_resources.GetTexture(2), a);
  EXPECT_NE(byref_resources.GetTexture(3), a);
  // a KTX file is uploaded as the file's bytes; the content type is part of the
  // key as authored, so an explicit one is a different key
  EXPECT_THAT(byref_resources.GetTexture(4), NotNull());
  EXPECT_THAT(byref_resources.GetTexture(5), NotNull());
  EXPECT_NE(byref_resources.GetTexture(5), byref_resources.GetTexture(4));

  // re-uploading an id reads the file again, for every id which shares it
  byref_resources.UploadTexture(byref.get(), 0);
  const mjrfTexture* reloaded = byref_resources.GetTexture(0);
  EXPECT_THAT(reloaded, NotNull());
  EXPECT_NE(reloaded, a);
  EXPECT_EQ(byref_resources.GetTexture(1), reloaded);
  EXPECT_NE(byref_resources.GetTexture(2), reloaded);

  // an id whose key changed leaves the ids of its old key
  byref->tex_colorspace[1] = mjCOLORSPACE_LINEAR;
  byref_resources.UploadTexture(byref.get(), 1);
  EXPECT_THAT(byref_resources.GetTexture(1), NotNull());
  EXPECT_NE(byref_resources.GetTexture(1), reloaded);
  EXPECT_EQ(byref_resources.GetTexture(0), reloaded);
  byref_resources.UploadTexture(byref.get(), 0);
  EXPECT_NE(byref_resources.GetTexture(0), byref_resources.GetTexture(1));
}

// A by-reference texture whose file is missing warns once and leaves the
// material untextured, rendering as if the material had no texture.
TEST_F(ModelTextureTest, MissingByReferenceTextureWarns) {
  static constexpr char kMissing[] = R"(
      <texture name="missing" type="2d" file="missing.png"/>
      <material name="mat" texture="missing"/>
  )";
  static constexpr char kUntextured[] = R"(
      <material name="mat"/>
  )";
  static constexpr char kBody[] = R"(
      <geom type="box" size="1 1 1" material="mat"/>
  )";
  MjModelPtr missing = LoadTexturedModel(kMissing, kBody, true);
  MjModelPtr untextured = LoadTexturedModel(kUntextured, kBody, false);
  ASSERT_THAT(missing, NotNull());
  ASSERT_THAT(untextured, NotNull());

  Renderer renderer(MakeOffscreenConfig());
  ModelResources untextured_resources(untextured.get(), renderer.GetContext());
  std::vector<uint8_t> expected = RenderModel(renderer, untextured_resources);

  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("texture 0 not loaded, left untextured")))
      .WillOnce(Return());
  ModelResources missing_resources(missing.get(), renderer.GetContext());
  EXPECT_THAT(missing_resources.GetTexture(0), IsNull());
  EXPECT_EQ(RenderModel(renderer, missing_resources), expected);
}

TEST_F(ModelTextureTest, InvalidObjectConfigsWarnAndReturnNull) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();

  // Default texture config has 0x0 dimensions.
  mjrfTextureConfig tex_cfg;
  mjrf_defaultTextureConfig(&tex_cfg);
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Invalid texture dimensions")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createTexture(ctx, &tex_cfg), IsNull());

  // Unknown pixel format.
  tex_cfg.width = 4;
  tex_cfg.height = 4;
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Unsupported format")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createTexture(ctx, &tex_cfg), IsNull());

  // Non-RGB cubemap and non-1x6 cubemap dimensions.
  tex_cfg.sampler_type = mjTEXTURE_CUBE;
  tex_cfg.format = mjPIXEL_FORMAT_RGBA8;
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Only support RGB cubemaps")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createTexture(ctx, &tex_cfg), IsNull());

  tex_cfg.format = mjPIXEL_FORMAT_RGB8;
  tex_cfg.height = 8;
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Cube maps must contain 6 square images")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createTexture(ctx, &tex_cfg), IsNull());

  // Invalid mesh configs: 0 vertices, no positions, normals + interleaved.
  mjrfMeshConfig mesh_cfg;
  mjrf_defaultMeshConfig(&mesh_cfg);
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Mesh has no vertices")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createMesh(ctx, &mesh_cfg), IsNull());

  mesh_cfg.max_vertices = 3;
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Mesh has no positions")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createMesh(ctx, &mesh_cfg), IsNull());

  mesh_cfg.num_attributes = 2;
  mesh_cfg.interleaved = true;
  mesh_cfg.attributes[0] = {mjVERTEX_ATTRIBUTE_USAGE_POSITION,
                            mjVERTEX_ATTRIBUTE_TYPE_FLOAT3};
  mesh_cfg.attributes[1] = {mjVERTEX_ATTRIBUTE_USAGE_NORMAL,
                            mjVERTEX_ATTRIBUTE_TYPE_FLOAT3};
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr(
                  "Cannot support normals with interleaved vertex attributes")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createMesh(ctx, &mesh_cfg), IsNull());

  // Invalid render target config and light params.
  mjrfRenderTargetConfig rt_cfg;
  mjrf_defaultRenderTargetConfig(&rt_cfg);
  rt_cfg.color_format = mjPIXEL_FORMAT_KTX;
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Unsupported render target color format")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createRenderTarget(ctx, &rt_cfg), IsNull());

  mjrfLightParams light_params;
  mjrf_defaultLightParams(&light_params);
  light_params.type = 99;
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Unsupported light type")))
      .WillOnce(Return());
  EXPECT_THAT(mjrf_createLight(ctx, &light_params), IsNull());
}

TEST_F(ModelTextureTest, MismatchedUploadsWarnAndReleasePayload) {
  Renderer renderer(MakeOffscreenConfig());
  mjrfContext* ctx = renderer.GetContext();

  mjrfTextureConfig tex_cfg;
  mjrf_defaultTextureConfig(&tex_cfg);
  tex_cfg.width = 2;
  tex_cfg.height = 2;
  tex_cfg.format = mjPIXEL_FORMAT_RGB8;
  UniquePtr<mjrfTexture> tex = CreateTexture(ctx, tex_cfg);
  ASSERT_THAT(tex.get(), NotNull());

  int tex_released = 0;
  auto* heap_bytes = new uint8_t[3]{1, 2, 3};
  struct ReleaseCtx {
    uint8_t* ptr;
    int* count;
  } tex_release_ctx{heap_bytes, &tex_released};

  mjrfTextureData tex_data;
  mjrf_defaultTextureData(&tex_data);
  tex_data.bytes = heap_bytes;
  tex_data.num_bytes = 3;  // Expected 2 * 2 * 3 = 12.
  tex_data.user_data = &tex_release_ctx;
  tex_data.release = +[](void* user) {
    auto* c = static_cast<ReleaseCtx*>(user);
    delete[] c->ptr;
    ++(*c->count);
  };

  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Texture size does not match data size")))
      .WillOnce(Return());
  mjrf_uploadTexture(tex.get(), &tex_data);
  EXPECT_EQ(tex_released, 1);

  mjrfMeshConfig mesh_cfg;
  mjrf_defaultMeshConfig(&mesh_cfg);
  mesh_cfg.max_vertices = 3;
  mesh_cfg.max_indices = 3;
  mesh_cfg.num_attributes = 1;
  mesh_cfg.attributes[0] = {mjVERTEX_ATTRIBUTE_USAGE_POSITION,
                            mjVERTEX_ATTRIBUTE_TYPE_FLOAT3};
  UniquePtr<mjrfMesh> mesh = CreateMesh(ctx, mesh_cfg);
  ASSERT_THAT(mesh.get(), NotNull());

  int mesh_released = 0;
  auto* heap_verts = new uint8_t[36]{};
  ReleaseCtx mesh_release_ctx{heap_verts, &mesh_released};

  mjrfMeshData mesh_data;
  mjrf_defaultMeshData(&mesh_data);
  mesh_data.num_vertices = 2;  // Mismatch with max_vertices = 3.
  mesh_data.vertices[0] = heap_verts;
  mesh_data.user_data = &mesh_release_ctx;
  mesh_data.release = +[](void* user) {
    auto* c = static_cast<ReleaseCtx*>(user);
    delete[] c->ptr;
    ++(*c->count);
  };

  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Vertex count does not match config")))
      .WillOnce(Return());
  mjrf_uploadMesh(mesh.get(), &mesh_data);
  EXPECT_EQ(mesh_released, 1);
}

TEST_F(ModelTextureTest, InvalidUploadIndicesAndModelMismatchWarn) {
  static constexpr char kAssets[] = R"(
      <texture name="srgb_r8" type="2d" file="test-pattern.png"
          nchannel="1" colorspace="sRGB"/>
      <hfield name="hf" nrow="2" ncol="2" size="1 1 1 0.1"/>
  )";
  MjModelPtr model = LoadTexturedModel(kAssets, "", false);
  MjModelPtr other = LoadTexturedModel("", "", false);
  ASSERT_THAT(model, NotNull());
  ASSERT_THAT(other, NotNull());

  Renderer renderer(MakeOffscreenConfig());
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Unsupported format")))
      .WillOnce(Return());
  ModelResources resources(model.get(), renderer.GetContext());
  EXPECT_THAT(resources.GetTexture(0), IsNull());

  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Model mismatch")))
      .Times(3)
      .WillRepeatedly(Return());
  resources.UploadMesh(other.get(), 0);
  resources.UploadTexture(other.get(), 0);
  resources.UploadHeightField(other.get(), 0);

  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Invalid mesh index")))
      .WillOnce(Return());
  resources.UploadMesh(model.get(), -1);
  EXPECT_CALL(mock_warning_handler, Warn(HasSubstr("Invalid texture index")))
      .WillOnce(Return());
  resources.UploadTexture(model.get(), 99);
  EXPECT_CALL(mock_warning_handler,
              Warn(HasSubstr("Invalid height field index")))
      .WillOnce(Return());
  resources.UploadHeightField(model.get(), -1);
}

using ModelResourcesTest = MujocoTest;

MjModelPtr MakeHFieldModel(int nrow, int ncol, int numquads,
                           const double size[4]) {
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(mj_makeSpec(),
                                                         mj_deleteSpec);
  spec->visual.quality.numquads = numquads;
  mjsHField* hf = mjs_addHField(spec.get());
  mjs_setName(hf->element, "hf");
  hf->nrow = nrow;
  hf->ncol = ncol;
  for (int i = 0; i < 4; ++i) {
    hf->size[i] = size[i];
  }
  std::vector<float> elev(nrow * ncol);
  for (int r = 0; r < nrow; ++r) {
    for (int c = 0; c < ncol; ++c) {
      elev[r * ncol + c] =
          0.2f + 0.8f * static_cast<float>((r * 3 + c * 5) % 11) / 10.0f;
    }
  }
  mjs_setFloat(hf->userdata, elev.data(), elev.size());
  mjsGeom* geom = mjs_addGeom(mjs_findBody(spec.get(), "world"), nullptr);
  geom->type = mjGEOM_HFIELD;
  mjs_setString(geom->hfieldname, "hf");
  MjModelPtr model(mj_compile(spec.get(), nullptr));
  EXPECT_THAT(model, NotNull()) << mjs_getError(spec.get());
  return model;
}

using Vec3 = std::array<float, 3>;

struct CapturedMesh {
  mjrfMeshConfig config{};
  std::vector<Vec3> positions;
  std::vector<uint32_t> wireframe_indices;
  bool has_wireframe = false;
};

struct CaptureMesh : mjrfMesh_ {
  struct CaptureContext* owner = nullptr;
  size_t record_index = 0;
};

struct CaptureContext : mjrfContext_ {
  mjrfVtable_ table{};
  std::vector<CapturedMesh> meshes;
  int live_meshes = 0;

  CaptureContext() {
    table.createMesh =
        +[](mjrfContext* ctx, const mjrfMeshConfig* config) -> mjrfMesh* {
      auto* self = static_cast<CaptureContext*>(ctx);
      auto* mesh = new CaptureMesh();
      mesh->vtable = ctx->vtable;
      mesh->owner = self;
      mesh->record_index = self->meshes.size();
      CapturedMesh rec;
      rec.config = *config;
      self->meshes.push_back(std::move(rec));
      self->live_meshes++;
      return mesh;
    };
    table.uploadMesh = +[](mjrfMesh* raw, const mjrfMeshData* data) {
      auto* mesh = static_cast<CaptureMesh*>(raw);
      CapturedMesh& rec = mesh->owner->meshes[mesh->record_index];
      rec.positions.resize(data->num_vertices);
      if (data->num_vertices > 0 && data->vertices[0] != nullptr) {
        std::memcpy(rec.positions.data(), data->vertices[0],
                    data->num_vertices * sizeof(Vec3));
      }
      rec.has_wireframe = (data->wireframe_indices != nullptr &&
                           data->num_wireframe_indices > 0);
      rec.wireframe_indices.clear();
      if (rec.has_wireframe) {
        rec.wireframe_indices.reserve(data->num_wireframe_indices);
        if (rec.config.index_type == mjINDEX_TYPE_U16) {
          const auto* src =
              static_cast<const uint16_t*>(data->wireframe_indices);
          for (mjtSize i = 0; i < data->num_wireframe_indices; ++i) {
            rec.wireframe_indices.push_back(src[i]);
          }
        } else {
          const auto* src =
              static_cast<const uint32_t*>(data->wireframe_indices);
          for (mjtSize i = 0; i < data->num_wireframe_indices; ++i) {
            rec.wireframe_indices.push_back(src[i]);
          }
        }
      }
      if (data->release) {
        data->release(data->user_data);
      }
    };
    table.destroyMesh = +[](mjrfMesh* raw) {
      auto* mesh = static_cast<CaptureMesh*>(raw);
      mesh->owner->live_meshes--;
      delete mesh;
    };
    vtable = &table;
  }
};

using QPos = std::tuple<int64_t, int64_t, int64_t>;
using QEdge = std::pair<QPos, QPos>;

QEdge MakeQEdge(const Vec3& a, const Vec3& b, double scale) {
  auto q = [scale](const Vec3& p) -> QPos {
    return {std::llround(p[0] * scale), std::llround(p[1] * scale),
            std::llround(p[2] * scale)};
  };
  QPos qa = q(a);
  QPos qb = q(b);
  if (qb < qa) std::swap(qa, qb);
  return {qa, qb};
}

int ExpectedHFieldEdges(int nrow, int ncol, int numquads) {
  const int r = nrow - 1;
  const int c = ncol - 1;
  // Top grid + (a, c) diagonals, skirt posts + bottom rim, interior base grid.
  return (3 * r * c + r + c) + 4 * (r + c) + 2 * numquads * (numquads - 1);
}

TEST_F(ModelResourcesTest, HeightFieldWireframeEdgesMatchTopology) {
  const double size[4] = {1.5, 0.9, 0.4, 0.12};

  // Asymmetric grid with numquads != nrow - 1 and != ncol - 1.
  {
    constexpr int kRows = 4;
    constexpr int kCols = 6;
    constexpr int kQuads = 3;
    MjModelPtr model = MakeHFieldModel(kRows, kCols, kQuads, size);
    CaptureContext ctx;
    {
      ModelResources resources(model.get(), &ctx);
      ASSERT_EQ(ctx.meshes.size(), 1);
    }
    EXPECT_EQ(ctx.live_meshes, 0);

    const CapturedMesh& captured = ctx.meshes[0];
    EXPECT_EQ(captured.config.index_type, mjINDEX_TYPE_U16);
    EXPECT_TRUE(captured.has_wireframe);
    const int expected_edges = ExpectedHFieldEdges(kRows, kCols, kQuads);
    EXPECT_EQ(captured.config.max_wireframe_indices, 2 * expected_edges);
    ASSERT_EQ(captured.wireframe_indices.size(),
              static_cast<size_t>(2 * expected_edges));

    constexpr double kScale = 1e4;
    const float base_z = -static_cast<float>(size[3]);
    std::set<QEdge> edge_set;
    for (size_t i = 0; i < captured.wireframe_indices.size(); i += 2) {
      ASSERT_LT(captured.wireframe_indices[i], captured.positions.size());
      ASSERT_LT(captured.wireframe_indices[i + 1], captured.positions.size());
      const Vec3& a = captured.positions[captured.wireframe_indices[i]];
      const Vec3& b = captured.positions[captured.wireframe_indices[i + 1]];
      QEdge e = MakeQEdge(a, b, kScale);
      EXPECT_NE(e.first, e.second) << "degenerate edge at " << i;
      EXPECT_TRUE(edge_set.insert(e).second) << "duplicate edge at " << i;

      const bool a_base = std::abs(a[2] - base_z) < 1e-5f;
      const bool b_base = std::abs(b[2] - base_z) < 1e-5f;
      if (a_base != b_base) {
        EXPECT_NEAR(a[0], b[0], 1e-5f);
        EXPECT_NEAR(a[1], b[1], 1e-5f);
      } else if (a_base && b_base) {
        EXPECT_TRUE(std::abs(a[0] - b[0]) < 1e-5f ||
                    std::abs(a[1] - b[1]) < 1e-5f);
      }
    }

    const float* data = model->hfield_data + model->hfield_adr[0];
    const float height = 0.5f * (kRows - 1);
    const float width = 0.5f * (kCols - 1);
    auto get_pos = [&](int r, int c) {
      return Vec3{
          static_cast<float>(size[0]) * (c / width - 1.0f),
          static_cast<float>(size[1]) * (r / height - 1.0f),
          static_cast<float>(size[2]) * data[r * kCols + c],
      };
    };
    for (int r = 0; r < kRows - 1; ++r) {
      for (int c = 0; c < kCols - 1; ++c) {
        const Vec3 a = get_pos(r, c);
        const Vec3 b = get_pos(r, c + 1);
        const Vec3 cc = get_pos(r + 1, c + 1);
        const Vec3 d = get_pos(r + 1, c);
        EXPECT_TRUE(edge_set.contains(MakeQEdge(a, b, kScale)));
        EXPECT_TRUE(edge_set.contains(MakeQEdge(b, cc, kScale)));
        EXPECT_TRUE(edge_set.contains(MakeQEdge(cc, d, kScale)));
        EXPECT_TRUE(edge_set.contains(MakeQEdge(d, a, kScale)));
        EXPECT_TRUE(edge_set.contains(MakeQEdge(a, cc, kScale)));
        EXPECT_FALSE(edge_set.contains(MakeQEdge(b, d, kScale)));
      }
    }
  }

  // Matching numquads, smoke 16x16, 64x64, U32-sized 106x106, and thin skirts.
  struct Case {
    int nrow;
    int ncol;
    int numquads;
    mjrIndexType index_type;
    double size[4];
  };
  for (const Case& tc : {
           Case{5, 5, 4, mjINDEX_TYPE_U16, {1.5, 0.9, 0.4, 0.12}},
           Case{16, 16, 4, mjINDEX_TYPE_U16, {1.5, 0.9, 0.4, 0.12}},
           Case{64, 64, 4, mjINDEX_TYPE_U16, {1.5, 0.9, 0.4, 0.12}},
           Case{106, 106, 4, mjINDEX_TYPE_U32, {1.5, 0.9, 0.4, 0.12}},
           Case{4, 4, 2, mjINDEX_TYPE_U16, {1000.0, 1000.0, 1.0, 0.001}},
       }) {
    MjModelPtr model = MakeHFieldModel(tc.nrow, tc.ncol, tc.numquads, tc.size);
    CaptureContext ctx;
    {
      ModelResources resources(model.get(), &ctx);
      ASSERT_EQ(ctx.meshes.size(), 1);
    }
    const CapturedMesh& captured = ctx.meshes[0];
    EXPECT_EQ(captured.config.index_type, tc.index_type)
        << tc.nrow << "x" << tc.ncol;
    const int expected = ExpectedHFieldEdges(tc.nrow, tc.ncol, tc.numquads);
    EXPECT_EQ(captured.config.max_wireframe_indices, 2 * expected)
        << tc.nrow << "x" << tc.ncol;
    EXPECT_EQ(captured.wireframe_indices.size(),
              static_cast<size_t>(2 * expected))
        << tc.nrow << "x" << tc.ncol;
  }

  // Regular mjGEOM_MESH keeps auto-generated wireframe (no custom indices).
  static constexpr char kMeshXml[] = R"(
  <mujoco>
    <asset>
      <mesh name="tet" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
    </asset>
    <worldbody>
      <geom type="mesh" mesh="tet"/>
    </worldbody>
  </mujoco>
  )";
  std::array<char, 1024> err;
  MjModelPtr mesh_model = LoadModelFromString(kMeshXml, err.data(), err.size());
  ASSERT_THAT(mesh_model, NotNull()) << err.data();
  CaptureContext ctx;
  {
    ModelResources resources(mesh_model.get(), &ctx);
    ASSERT_GE(ctx.meshes.size(), 1);
  }
  EXPECT_EQ(ctx.meshes[0].config.max_wireframe_indices, 0);
  EXPECT_FALSE(ctx.meshes[0].has_wireframe);
}

}  // namespace
}  // namespace mujoco
