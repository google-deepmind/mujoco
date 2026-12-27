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

#include "studio/render/sdf_section.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>  // NOLINT

#include "testing/base/public/gunit.h"
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/mesh_util.h"
#include "render/filament/support/renderer.h"
#include "studio/render/batched_model_scene.h"
#include "studio/render/model_scene.h"
#include "studio/sim/model_holder.h"

namespace mujoco::studio {
namespace {

constexpr int kSize = 128;

// Orthographic top-down camera at z = 4 with fovy = 2 maps world (x, y) in
// [-1, +1]^2 linearly across the 128x128 image.
constexpr const char* kTorusXml = R"xml(
<mujoco model="sdf_section_torus">
  <extension>
    <plugin plugin="mujoco.sdf.torus">
      <instance name="torus">
        <config key="radius1" value="0.35"/>
        <config key="radius2" value="0.15"/>
      </instance>
    </plugin>
  </extension>
  <asset>
    <mesh name="torus_mesh">
      <plugin instance="torus"/>
    </mesh>
  </asset>
  <visual>
    <headlight ambient="1 1 1" diffuse="1 1 1" specular="0 0 0"/>
  </visual>
  <worldbody>
    <camera name="top" pos="0 0 4" xyaxes="1 0 0 0 1 0"
            projection="orthographic" fovy="2"/>
    <camera name="bottom" pos="0 0 -4" xyaxes="1 0 0 0 -1 0"
            projection="orthographic" fovy="2"/>
    <body name="torus_body" pos="0 0 0">
      <joint name="slide_x" type="slide" axis="1 0 0"/>
      <geom name="torus_geom" type="sdf" mesh="torus_mesh" rgba="0.5 0.5 0.5 1">
        <plugin instance="torus"/>
      </geom>
    </body>
  </worldbody>
</mujoco>
)xml";

// Asymmetric prism mesh (octree SDF) whose right-triangle base has its interior
// concentrated in the (+X, +Y) quadrant so any UV flip or transpose is caught.
constexpr const char* kAsymmetricMeshXml = R"xml(
<mujoco model="sdf_section_asym_mesh">
  <asset>
    <mesh name="wedge"
          vertex="0.0 0.0 -0.4  0.8 0.0 -0.4  0.8 0.8 -0.4
                  0.0 0.0  0.4  0.8 0.0  0.4  0.8 0.8  0.4"
          face="0 2 1  3 4 5  0 1 4  0 4 3  1 2 5  1 5 4  2 0 3  2 3 5"/>
  </asset>
  <visual>
    <headlight ambient="1 1 1" diffuse="1 1 1" specular="0 0 0"/>
  </visual>
  <worldbody>
    <camera name="top" pos="0.4 0.3 4" xyaxes="1 0 0 0 1 0"
            projection="orthographic" fovy="2"/>
    <geom name="wedge_geom" type="sdf" mesh="wedge"/>
  </worldbody>
</mujoco>
)xml";

mjrfContextConfig MakeOffscreenConfig() {
  mjrfContextConfig config;
  mjrf_defaultContextConfig(&config);
  config.native_window = nullptr;
  config.software_rendering = true;
  config.graphics_api = mjGRAPHICS_API_VULKAN;
  return config;
}

std::unique_ptr<ModelHolder> LoadXml(const char* xml) {
  char error[512] = "";
  mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
  EXPECT_NE(spec, nullptr) << error;
  if (!spec) {
    return nullptr;
  }
  auto holder = ModelHolder::FromSpec(spec);
  EXPECT_TRUE(holder->ok()) << holder->error();
  return holder;
}

// Converts world (x, y) around camera center (cx, cy) to image pixel
// coordinates for the orthographic top-down camera (fovy = 2).
std::array<uint8_t, 3> SampleWorldXY(std::span<const std::byte> pixels, double world_x,
                                     double world_y, double cx = 0.0, double cy = 0.0) {
  const int px = static_cast<int>(((world_x - cx) * 0.5 + 0.5) * kSize);
  const int py = static_cast<int>((0.5 - (world_y - cy) * 0.5) * kSize);
  const int idx = (py * kSize + px) * 3;
  return {
      static_cast<uint8_t>(pixels[idx + 0]),
      static_cast<uint8_t>(pixels[idx + 1]),
      static_cast<uint8_t>(pixels[idx + 2]),
  };
}

class SdfSectionTest : public ::testing::Test {
 protected:
  void SetUp() override {
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&vis_options_);

    renderer_ = std::make_unique<Renderer>(MakeOffscreenConfig());
    ASSERT_NE(renderer_->GetScene("studio"), nullptr);

    mjrfRenderTargetConfig target_cfg;
    mjrf_defaultRenderTargetConfig(&target_cfg);
    target_cfg.width = kSize;
    target_cfg.height = kSize;
    target_cfg.color_format = mjPIXEL_FORMAT_RGB8;
    target_cfg.depth_format = mjPIXEL_FORMAT_DEPTH32F;
    target_ = renderer_->CreateRenderTarget("offscreen", target_cfg);
    ASSERT_NE(target_, Renderer::kInvalidRenderTarget);
  }

  std::span<const std::byte> RenderScene(const mjModel* m, const mjData* d,
                                         const char* cam_name = "top") {
    const int cam_id = mj_name2id(m, mjOBJ_CAMERA, cam_name);
    EXPECT_GE(cam_id, 0);
    camera_.type = mjCAMERA_FIXED;
    camera_.fixedcamid = cam_id;

    Renderer::View view;
    view.scene = renderer_->GetSceneHandle("studio");
    view.render_target = target_;
    view.camera = mjv_camera2GLCamera(m, d, &camera_);
    mjrf_modelRenderOpts(&view.render_opts, m);
    view.render_opts.post_processing = false;
    view.render_opts.shadow.type = mjSHADOW_TYPE_NONE;
    view.render_opts.reflection.enable = false;
    const Renderer::View views[1] = {view};
    renderer_->Render(views);
    return renderer_->GetPixels(target_);
  }

  std::unique_ptr<Renderer> renderer_;
  Renderer::RenderTargetHandle target_ = Renderer::kInvalidRenderTarget;
  mjvCamera camera_{};
  mjvOption vis_options_{};
};

TEST_F(SdfSectionTest, DetectsSdfAndOctreeMeshesOnly) {
  EXPECT_EQ(vis_options_.flags[mjVIS_SDF], 0);
  EXPECT_EQ(vis_options_.sdf_axis, 2);
  EXPECT_FLOAT_EQ(vis_options_.sdf_position, 0.5f);
  EXPECT_FLOAT_EQ(vis_options_.sdf_opacity, 0.75f);
  vis_options_.flags[mjVIS_SDF] = 1;

  auto count_uploads = [&](const char* xml) {
    auto holder = LoadXml(xml);
    EXPECT_NE(holder, nullptr);
    mjModel* m = holder->model();
    mjData* d = holder->data();
    mj_forward(m, d);
    mjrfScene* scene = renderer_->GetScene("studio");
    SdfSection section(renderer_->GetContext(), scene, m);
    section.Update(d, &vis_options_);
    return section.upload_count();
  };

  constexpr const char* kPlainXml = R"xml(
    <mujoco>
      <worldbody>
        <geom type="box" size="0.1 0.1 0.1"/>
      </worldbody>
    </mujoco>
  )xml";
  EXPECT_EQ(count_uploads(kPlainXml), 0);
  EXPECT_EQ(count_uploads(kTorusXml), 1);
  EXPECT_EQ(count_uploads(kAsymmetricMeshXml), 1);
}

TEST_F(SdfSectionTest, TorusSliceColorsAndLazyUploads) {
  auto holder = LoadXml(kTorusXml);
  ASSERT_NE(holder, nullptr);
  mjModel* m = holder->model();
  mjData* d = holder->data();
  mj_forward(m, d);

  mjrfScene* scene = renderer_->GetScene("studio");
  SdfSection section(renderer_->GetContext(), scene, m);

  vis_options_.flags[mjVIS_SDF] = 0;
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 0);

  // Enable Z-midplane slice (z = 0): origin is inside the hole (large positive
  // distance -> warm yellow/red in Turbo), while tube center at x = 0.35 is the
  // deepest interior (minimum distance -> dark blue/violet in Turbo).
  vis_options_.flags[mjVIS_SDF] = 1;
  vis_options_.sdf_axis = 2;
  vis_options_.sdf_position = 0.5f;
  vis_options_.sdf_opacity = 1.0f;
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 1);

  auto pixels = RenderScene(m, d);
  const auto hole = SampleWorldXY(pixels, 0.0, 0.0);
  const auto tube = SampleWorldXY(pixels, 0.35, 0.0);
  EXPECT_GT(hole[0], hole[2] + 30) << "High-distance exterior should be warm";
  EXPECT_GT(tube[2], tube[0]) << "Deep interior should be cool blue/violet";
  EXPECT_GT(hole[0], tube[0] + 50) << "Exterior should be much redder than interior";

  // Moving the body should only update the renderable pose, not re-upload.
  d->qpos[0] = 0.25;
  mj_forward(m, d);
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 1);

  pixels = RenderScene(m, d);
  const auto shifted_hole = SampleWorldXY(pixels, 0.25, 0.0);
  const auto shifted_tube = SampleWorldXY(pixels, 0.60, 0.0);
  EXPECT_GT(shifted_hole[0], shifted_hole[2] + 30);
  EXPECT_GT(shifted_tube[2], shifted_tube[0]);
  EXPECT_GT(shifted_hole[0], shifted_tube[0] + 50);

  // Changing opacity updates material without re-uploading texture.
  vis_options_.sdf_opacity = 0.6f;
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 1);

  // Changing plane position or axis triggers a single re-upload each.
  vis_options_.sdf_position = 0.75f;
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 2);

  vis_options_.sdf_axis = 0;
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 3);

  // Non-finite position/opacity fall back to defaults without per-frame re-uploads.
  vis_options_.sdf_position = std::numeric_limits<float>::quiet_NaN();
  vis_options_.sdf_opacity = std::numeric_limits<float>::quiet_NaN();
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 4);
  section.Update(d, &vis_options_);
  EXPECT_EQ(section.upload_count(), 4);

  // Disabling removes the slice from the scene (black background).
  vis_options_.flags[mjVIS_SDF] = 0;
  section.Update(d, &vis_options_);
  pixels = RenderScene(m, d);
  const auto bg = SampleWorldXY(pixels, 0.25, 0.0);
  EXPECT_EQ(bg[0], 0);
  EXPECT_EQ(bg[1], 0);
  EXPECT_EQ(bg[2], 0);
}

TEST_F(SdfSectionTest, AsymmetricMeshOrientationMatchesWorldSpace) {
  auto holder = LoadXml(kAsymmetricMeshXml);
  ASSERT_NE(holder, nullptr);
  mjModel* m = holder->model();
  mjData* d = holder->data();
  mj_forward(m, d);

  mjrfScene* scene = renderer_->GetScene("studio");
  SdfSection section(renderer_->GetContext(), scene, m);

  vis_options_.flags[mjVIS_SDF] = 1;
  vis_options_.sdf_axis = 2;
  vis_options_.sdf_position = 0.5f;
  vis_options_.sdf_opacity = 1.0f;
  section.Update(d, &vis_options_);

  auto pixels = RenderScene(m, d);

  // The compiled wedge mesh is centered at its CoM; evaluate mjc_distance at
  // two symmetric probe points in world XY and verify the rendered colors match
  // the sign of the SDF in world space (catching any U/V flip or transpose).
  const mjtNum* gpos = d->geom_xpos;
  const mjtNum* gmat = d->geom_xmat;
  mjtGeom geom_type = mjGEOM_SDF;
  const mjpPlugin* null_plugin = nullptr;
  int mesh_id = m->geom_dataid[0];
  mjSDF sdf;
  sdf.id = &mesh_id;
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.plugin = &null_plugin;
  sdf.geomtype = &geom_type;

  // Compare the deepest interior point against the farthest exterior corner
  // of the asymmetric wedge in world space. Any U/V flip or transpose swaps
  // the warm (high-distance) corner with the cool (interior) region.
  const mjtNum* aabb = m->geom_aabb;
  mjtNum min_dist = 1e9;
  mjtNum max_dist = -1e9;
  std::array<uint8_t, 3> min_rgb = {0, 0, 0};
  std::array<uint8_t, 3> max_rgb = {0, 0, 0};
  for (mjtNum sx : {-0.95f, -0.45f, 0.45f, 0.95f}) {
    for (mjtNum sy : {-0.95f, -0.45f, 0.45f, 0.95f}) {
      mjtNum local_p[3] = {aabb[0] + sx * aabb[3], aabb[1] + sy * aabb[4], aabb[2]};
      const mjtNum dist = mjc_distance(m, d, &sdf, local_p);
      mjtNum world_p[3];
      mju_mulMatVec3(world_p, gmat, local_p);
      mju_addTo3(world_p, gpos);
      const auto rgb = SampleWorldXY(pixels, world_p[0], world_p[1], 0.4, 0.3);
      if (dist < min_dist) {
        min_dist = dist;
        min_rgb = rgb;
      }
      if (dist > max_dist) {
        max_dist = dist;
        max_rgb = rgb;
      }
    }
  }
  EXPECT_LT(min_dist, -0.05);
  EXPECT_GT(max_dist, 0.2);
  EXPECT_GT(max_rgb[0], max_rgb[2] + 30) << "Farthest corner should be warm in Turbo";
  EXPECT_GT(min_rgb[2], min_rgb[0]) << "Deepest interior should be cool in Turbo";
  EXPECT_GT(max_rgb[0], min_rgb[0] + 50);
}

TEST_F(SdfSectionTest, ModelSceneSyncRendersSdfSection) {
  auto holder = LoadXml(kTorusXml);
  ASSERT_NE(holder, nullptr);
  mjModel* m = holder->model();
  mjData* d = holder->data();
  mj_forward(m, d);

  mjrfScene* scene = renderer_->GetScene("studio");
  ModelScene model_scene(renderer_->GetContext(), scene, m);

  vis_options_.flags[mjVIS_SDF] = 1;
  vis_options_.sdf_axis = 2;
  vis_options_.sdf_position = 0.5f;
  vis_options_.sdf_opacity = 0.8f;

  model_scene.Sync(m, d, {0, 0, kSize, kSize}, &vis_options_, nullptr, &camera_, {});
  auto pixels = RenderScene(m, d);

  // The torus hole at (0, 0) has no 3D geom, so the translucent SDF slice
  // should paint warm orange there when enabled.
  const auto hole = SampleWorldXY(pixels, 0.0, 0.0);
  EXPECT_GT(hole[0], hole[2] + 20);

  // Viewing from the opposite (-Z) side should also render the slice brightly.
  const auto back_pixels = RenderScene(m, d, "bottom");
  const auto back_hole = SampleWorldXY(back_pixels, 0.0, 0.0);
  EXPECT_GT(back_hole[0], back_hole[2] + 20);
}

TEST_F(SdfSectionTest, BatchedModelSceneSyncRendersSdfSection) {
  auto holder = LoadXml(kTorusXml);
  ASSERT_NE(holder, nullptr);
  mjModel* m = holder->model();
  mjData* d = holder->data();
  mj_forward(m, d);

  mjrfScene* scene = renderer_->GetScene("studio");
  BatchedModelScene batched_scene(renderer_->GetContext(), scene, m);

  vis_options_.flags[mjVIS_SDF] = 1;
  vis_options_.sdf_axis = 2;
  vis_options_.sdf_position = 0.5f;
  vis_options_.sdf_opacity = 0.8f;

  batched_scene.Sync(m, d, {0, 0, kSize, kSize}, &vis_options_, nullptr, &camera_, {}, nullptr);
  const auto pixels = RenderScene(m, d);
  const auto hole = SampleWorldXY(pixels, 0.0, 0.0);
  EXPECT_GT(hole[0], hole[2] + 20);
}

TEST_F(SdfSectionTest, CreateDoubleSidedQuadRejectsNonPositiveResolution) {
  EXPECT_EQ(CreateDoubleSidedQuad(renderer_->GetContext(), 0), nullptr);
  EXPECT_EQ(CreateDoubleSidedQuad(renderer_->GetContext(), -4), nullptr);
}

}  // namespace
}  // namespace mujoco::studio
