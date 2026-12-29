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

#include "studio/render/batched_model_scene.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>  // NOLINT
#include <string>
#include <utility>
#include <vector>

#include "testing/base/public/gunit.h"
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/sim/batch_view.h"
#include "studio/sim/batched_model.h"
#include "studio/sim/model_holder.h"
#include "render/filament/support/renderer.h"

namespace mujoco::studio {
namespace {

constexpr int kSize = 64;

// Orthographic top-down camera at z = 6 with fovy = 4 maps world X in [-2, +2]
// linearly across the 64-pixel horizontal centerline (py = 32).
constexpr const char* kSceneXml = R"xml(
<mujoco model="batched_scene_test">
  <visual>
    <headlight ambient="1 1 1" diffuse="1 1 1" specular="0 0 0"/>
  </visual>
  <worldbody>
    <camera name="top" pos="0 0 6" xyaxes="1 0 0 0 1 0"
            projection="orthographic" fovy="4"/>
    <geom name="floor" type="plane" pos="0 0 -1" size="0 0 1" rgba="0 0 1 1"/>
    <body name="box_body" pos="0 0 0">
      <joint name="slide_x" type="slide" axis="1 0 0"/>
      <geom name="box" type="box" size="0.2 0.2 0.2" rgba="1 0 0 1"/>
    </body>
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

int WorldXToPixel(double world_x) { return static_cast<int>((world_x / 4.0 + 0.5) * kSize); }

class BatchedModelSceneTest : public ::testing::Test {
 protected:
  void SetUp() override {
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&vis_options_);

    renderer_ = std::make_unique<Renderer>(MakeOffscreenConfig());
    mjrfScene* scene = renderer_->GetScene("studio");
    ASSERT_NE(scene, nullptr);

    mjrfRenderTargetConfig target_cfg;
    mjrf_defaultRenderTargetConfig(&target_cfg);
    target_cfg.width = kSize;
    target_cfg.height = kSize;
    target_cfg.color_format = mjPIXEL_FORMAT_RGB8;
    target_cfg.depth_format = mjPIXEL_FORMAT_DEPTH32F;
    target_ = renderer_->CreateRenderTarget("offscreen", target_cfg);
    ASSERT_NE(target_, Renderer::kInvalidRenderTarget);

    LoadModel(kSceneXml);
    mjModel* m = holder_->model();
    floor_id_ = mj_name2id(m, mjOBJ_GEOM, "floor");
    box_id_ = mj_name2id(m, mjOBJ_GEOM, "box");
    ASSERT_GE(floor_id_, 0);
    ASSERT_GE(box_id_, 0);
  }

  void LoadModel(const char* xml, BatchedModelScene::DrawTextAtFn draw_text_at_fn = nullptr) {
    char error[256] = "";
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
    ASSERT_NE(spec, nullptr) << error;
    batched_scene_.reset();
    holder_ = ModelHolder::FromSpec(spec);
    ASSERT_TRUE(holder_->ok()) << holder_->error();

    mjModel* m = holder_->model();
    cam_id_ = mj_name2id(m, mjOBJ_CAMERA, "top");
    ASSERT_GE(cam_id_, 0);
    camera_.type = mjCAMERA_FIXED;
    camera_.fixedcamid = cam_id_;

    mjrfScene* scene = renderer_->GetScene("studio");
    batched_scene_ = std::make_unique<BatchedModelScene>(renderer_->GetContext(), scene, m,
                                                         std::move(draw_text_at_fn));
  }

  std::array<uint8_t, 3> PixelAtX(std::span<const std::byte> pixels, double world_x) const {
    const int px = WorldXToPixel(world_x);
    const int py = kSize / 2;
    const int idx = (py * kSize + px) * 3;
    return {
        static_cast<uint8_t>(pixels[idx + 0]),
        static_cast<uint8_t>(pixels[idx + 1]),
        static_cast<uint8_t>(pixels[idx + 2]),
    };
  }

  std::span<const std::byte> SyncAndRender(const BatchView* batch) {
    mjModel* m = holder_->model();
    mjData* d = holder_->data();
    const mjrRect viewport = {0, 0, kSize, kSize};
    batched_scene_->Sync(m, d, viewport, &vis_options_, nullptr, &camera_, {}, batch);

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

  std::unique_ptr<ModelHolder> holder_;
  std::unique_ptr<Renderer> renderer_;
  Renderer::RenderTargetHandle target_ = Renderer::kInvalidRenderTarget;
  std::unique_ptr<BatchedModelScene> batched_scene_;
  mjvCamera camera_{};
  mjvOption vis_options_{};
  int floor_id_ = -1;
  int box_id_ = -1;
  int cam_id_ = -1;
};

TEST_F(BatchedModelSceneTest, DrawsSimsWithPerSimColorsShapesAndExcludesExtraInfinitePlanes) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  ASSERT_EQ(m->nq, 1);

  // Sim 0 (active) has its box at x = -1.2; sim 1 has qpos = 0 and offset
  // (+1.2, 0, +2.0). Raising sim 1's Z offset above the box verifies that
  // sim 1's infinite floor plane (z = -1 + 2 = +1) is excluded rather than
  // occluding sim 0's box at z = 0.
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 2.0f};
  const mjtNum states[2] = {-1.2, 0.0};

  std::vector<float> geom_rgba(2 * 4 * m->ngeom, 0.0f);
  for (int w = 0; w < 2; ++w) {
    float* row = geom_rgba.data() + w * 4 * m->ngeom;
    // Keep floor blue in both rows.
    row[4 * floor_id_ + 2] = 1.0f;
    row[4 * floor_id_ + 3] = 1.0f;
  }
  // Sim 0 box is red; sim 1 box is green.
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 0] = 1.0f;
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 1] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;

  std::vector<mjtNum> geom_size(2 * 3 * m->ngeom, 0.0);
  for (int w = 0; w < 2; ++w) {
    std::copy(m->geom_size, m->geom_size + 3 * m->ngeom, geom_size.data() + w * 3 * m->ngeom);
  }

  BatchedModelField fields[2] = {
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom) * sizeof(float)},
      {"geom_size", geom_size.data(), static_cast<size_t>(3 * m->ngeom) * sizeof(mjtNum)},
  };

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  std::span<const std::byte> pixels = SyncAndRender(&batch);
  ASSERT_EQ(pixels.size(), static_cast<size_t>(kSize * kSize * 3));

  const auto left = PixelAtX(pixels, -1.2);
  const auto mid = PixelAtX(pixels, 0.0);
  const auto right = PixelAtX(pixels, +1.2);
  const auto near_right = PixelAtX(pixels, +0.6);

  // Active simulation at x = -1.2 is red; floor at x = 0 is blue; sim 1 at
  // x = +1.2 is green; x = +0.6 is outside sim 1's 0.2 half-size box.
  // Non-dominant channels have a small (~23/255) PBR dielectric Fresnel term.
  EXPECT_GT(left[0], 100);
  EXPECT_LT(left[1], 30);
  EXPECT_LT(left[2], 30);

  EXPECT_LT(mid[0], 30);
  EXPECT_LT(mid[1], 30);
  EXPECT_GT(mid[2], 100);

  EXPECT_LT(right[0], 30);
  EXPECT_GT(right[1], 100);
  EXPECT_LT(right[2], 30);

  EXPECT_LT(near_right[1], 30);
  EXPECT_GT(near_right[2], 100);

  // Active simulation's fields must be restored into `model` after Sync().
  EXPECT_FLOAT_EQ(m->geom_rgba[4 * box_id_ + 0], 1.0f);
  EXPECT_FLOAT_EQ(m->geom_rgba[4 * box_id_ + 1], 0.0f);

  // Widen sim 1's box X half-size from 0.2 to 0.75 (a shape field), so it now
  // covers x = +0.6 and triggers a renderables rebuild.
  geom_size[1 * 3 * m->ngeom + 3 * box_id_ + 0] = 0.75;
  pixels = SyncAndRender(&batch);
  const auto widened = PixelAtX(pixels, +0.6);
  EXPECT_GT(widened[1], 100);
  EXPECT_LT(widened[2], 30);
}

TEST_F(BatchedModelSceneTest, AppliesPerSimGeomPosDespiteSameFrameShortcut) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();

  // The compiled box has an identity local frame, so mj_kinematics copies its
  // body's pose and never reads geom_pos until geom_sameframe is cleared.
  ASSERT_NE(m->geom_sameframe[box_id_], static_cast<mjtByte>(mjSAMEFRAME_NONE));

  d->qpos[0] = -1.2;
  mj_forward(m, d);

  // Sim 1 has scene offset +0.2 in X and geom_pos +1.0 in X, placing its box
  // at x = +1.2 only if geom_pos is applied.
  const float offsets[6] = {0.0f, 0.0f, 0.0f, 0.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {-1.2, 0.0};

  std::vector<mjtNum> geom_pos(2 * 3 * m->ngeom, 0.0);
  for (int w = 0; w < 2; ++w) {
    std::copy(m->geom_pos, m->geom_pos + 3 * m->ngeom, geom_pos.data() + w * 3 * m->ngeom);
  }
  geom_pos[1 * 3 * m->ngeom + 3 * box_id_ + 0] = 1.0;

  BatchedModelField fields[1] = {
      {"geom_pos", geom_pos.data(), static_cast<size_t>(3 * m->ngeom) * sizeof(mjtNum)},
  };

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  // Blue floor at x = +0.2, sim 1's red box at x = +1.2.
  const std::span<const std::byte> pixels = SyncAndRender(&batch);
  EXPECT_LT(PixelAtX(pixels, +0.2)[0], 30);
  EXPECT_GT(PixelAtX(pixels, +0.2)[2], 100);
  EXPECT_GT(PixelAtX(pixels, +1.2)[0], 100);
  EXPECT_LT(PixelAtX(pixels, +1.2)[2], 30);
  EXPECT_EQ(m->geom_sameframe[box_id_], static_cast<mjtByte>(mjSAMEFRAME_NONE));
}

TEST_F(BatchedModelSceneTest, RePosesOtherSimsWhenTheirInputsChange) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 0.0f};
  mjtNum states[2] = {-1.2, 0.0};

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;

  // Sim 1's box at x = +1.2; syncing again with the same inputs (a paused
  // sim) keeps it there.
  EXPECT_GT(PixelAtX(SyncAndRender(&batch), +1.2)[0], 100);
  EXPECT_GT(PixelAtX(SyncAndRender(&batch), +1.2)[0], 100);

  // A change in sim 1's state row moves it (x = 0.0 + 1.2 -> 0.6 + 1.2).
  states[1] = 0.6;
  auto pixels = SyncAndRender(&batch);
  EXPECT_LT(PixelAtX(pixels, +1.2)[0], 30);
  EXPECT_GT(PixelAtX(pixels, +1.8)[0], 100);

  // So does a change in its offset (x = 0.6 + 0.6).
  offsets[3] = 0.6f;
  pixels = SyncAndRender(&batch);
  EXPECT_LT(PixelAtX(pixels, +1.8)[0], 30);
  EXPECT_GT(PixelAtX(pixels, +1.2)[0], 100);

  // And a change in the render options (ghosting makes it translucent).
  batch.others_visibility = BatchView::OthersVisibility::kTransparent;
  const auto ghosted = PixelAtX(SyncAndRender(&batch), +1.2);
  EXPECT_LT(ghosted[0], 200);
  EXPECT_GT(ghosted[2], 40);  // The blue floor shows through.
}

TEST_F(BatchedModelSceneTest, HidesAndRestoresOtherSims) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {-1.2, 0.0};

  std::vector<float> geom_rgba(2 * 4 * m->ngeom, 0.0f);
  for (int w = 0; w < 2; ++w) {
    geom_rgba[w * 4 * m->ngeom + 4 * floor_id_ + 2] = 1.0f;
    geom_rgba[w * 4 * m->ngeom + 4 * floor_id_ + 3] = 1.0f;
  }
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 0] = 1.0f;
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 1] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;

  BatchedModelField fields[1] = {
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom) * sizeof(float)},
  };

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  // Initial sync draws sim 1.
  EXPECT_GT(PixelAtX(SyncAndRender(&batch), +1.2)[1], 100);

  // Hiding non-active sims hides sim 1 while keeping active sim 0 visible.
  batch.others_visibility = BatchView::OthersVisibility::kHidden;
  auto pixels = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels, -1.2)[0], 100);
  EXPECT_LT(PixelAtX(pixels, +1.2)[1], 30);

  // Restoring visibility draws sim 1 again even with identical states.
  batch.others_visibility = BatchView::OthersVisibility::kVisible;
  EXPECT_GT(PixelAtX(SyncAndRender(&batch), +1.2)[1], 100);

  // Passing nullptr removes the non-active simulations from the scene.
  EXPECT_LT(PixelAtX(SyncAndRender(nullptr), +1.2)[1], 30);
}

TEST_F(BatchedModelSceneTest, AppliesActiveSimCameraFields) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {-1.2, 0.0};

  // Shift sim 0's orthographic top camera to x = +1.2 so sim 1's green box
  // at x = +1.2 projects onto the center of the rendered viewport.
  std::vector<mjtNum> cam_pos(2 * 3 * m->ncam, 0.0);
  for (int w = 0; w < 2; ++w) {
    std::copy(m->cam_pos, m->cam_pos + 3 * m->ncam, cam_pos.data() + w * 3 * m->ncam);
  }
  cam_pos[0 * 3 * m->ncam + 3 * cam_id_ + 0] = 1.2;

  std::vector<float> geom_rgba(2 * 4 * m->ngeom, 0.0f);
  for (int w = 0; w < 2; ++w) {
    geom_rgba[w * 4 * m->ngeom + 4 * floor_id_ + 2] = 1.0f;
    geom_rgba[w * 4 * m->ngeom + 4 * floor_id_ + 3] = 1.0f;
  }
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 0] = 1.0f;
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 1] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;

  BatchedModelField fields[2] = {
      {"cam_pos", cam_pos.data(), static_cast<size_t>(3 * m->ncam) * sizeof(mjtNum)},
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom) * sizeof(float)},
  };

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  const std::span<const std::byte> pixels = SyncAndRender(&batch);
  const auto center = PixelAtX(pixels, 0.0);
  EXPECT_LT(center[0], 30);
  EXPECT_GT(center[1], 100);
  EXPECT_LT(center[2], 30);
}

TEST_F(BatchedModelSceneTest, IgnoresFieldsNotSizedForTheModel) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  // Green boxes in every row, but one float short per sim: dropped, and the
  // compiled red stays.
  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {-1.2, 0.0};
  std::vector<float> geom_rgba(2 * 4 * m->ngeom, 1.0f);
  BatchedModelField fields[1] = {
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom - 1) * sizeof(float)},
  };
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  const std::span<const std::byte> pixels = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels, -1.2)[0], 100);
  EXPECT_LT(PixelAtX(pixels, -1.2)[1], 30);
  EXPECT_GT(PixelAtX(pixels, +1.2)[0], 100);
  EXPECT_LT(PixelAtX(pixels, +1.2)[1], 30);
  EXPECT_FLOAT_EQ(m->geom_rgba[4 * box_id_ + 1], 0.0f);
}

TEST_F(BatchedModelSceneTest, DrawsEveryRowWhenTheModelIsNotOne) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  mj_forward(m, d);  // The viewer's own box, red, at x = 0.

  // active_sim == -1: both rows are drawn, green, at x = -1.2 and +1.2; the
  // model keeps its own colors afterwards.
  const float offsets[6] = {-1.2f, 0.0f, 0.0f, 1.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.0};
  std::vector<float> geom_rgba(2 * 4 * m->ngeom, 0.0f);
  for (int w = 0; w < 2; ++w) {
    float* row = geom_rgba.data() + w * 4 * m->ngeom;
    row[4 * floor_id_ + 2] = 1.0f;
    row[4 * floor_id_ + 3] = 1.0f;
    row[4 * box_id_ + 1] = 1.0f;
    row[4 * box_id_ + 3] = 1.0f;
  }
  BatchedModelField fields[1] = {
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom) * sizeof(float)},
  };
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = -1;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  const std::span<const std::byte> pixels = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels, 0.0)[0], 100);
  EXPECT_LT(PixelAtX(pixels, 0.0)[1], 30);
  EXPECT_GT(PixelAtX(pixels, -1.2)[1], 100);
  EXPECT_GT(PixelAtX(pixels, +1.2)[1], 100);
  EXPECT_FLOAT_EQ(m->geom_rgba[4 * box_id_ + 0], 1.0f);
  EXPECT_FLOAT_EQ(m->geom_rgba[4 * box_id_ + 1], 0.0f);
}

TEST_F(BatchedModelSceneTest, GhostsFailedSims) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {-1.2, 0.0};
  int status[2] = {0, 0};
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.status = status;

  const auto opaque = PixelAtX(SyncAndRender(&batch), +1.2);
  EXPECT_GT(opaque[0], 100);
  EXPECT_LT(opaque[2], 30);
  status[1] = 1;  // Sim 1's last call raised: drawn translucent.
  const auto ghosted = PixelAtX(SyncAndRender(&batch), +1.2);
  EXPECT_LT(ghosted[0], opaque[0]);
  EXPECT_GT(ghosted[2], opaque[2] + 20);  // The blue floor shows through.
  status[1] = 0;
  const auto again = PixelAtX(SyncAndRender(&batch), +1.2);
  EXPECT_GT(again[0], 100);
  EXPECT_LT(again[2], 30);
}

TEST_F(BatchedModelSceneTest, KeepsInfiniteFloorAtLocalPoseWithLargeAndVerticalBatchOffsets) {
  constexpr const char* kTexturedFloorXml = R"xml(
  <mujoco model="large_offset_floor_test">
    <visual>
      <headlight ambient="1 1 1" diffuse="1 1 1" specular="0 0 0"/>
    </visual>
    <asset>
      <texture name="grid" type="2d" builtin="checker"
               rgb1="0.2 0.8 0.2" rgb2="0.2 0.2 0.9" width="64" height="64"/>
      <material name="grid" texture="grid" texrepeat="1 1" texuniform="true"/>
    </asset>
    <worldbody>
      <camera name="top" pos="0 0 6" xyaxes="1 0 0 0 1 0"
              projection="orthographic" fovy="4"/>
      <geom name="floor" type="plane" pos="0 0 -1" size="0 0 1"
            material="grid"/>
      <body name="box_body" pos="0 0 0">
        <joint name="slide_x" type="slide" axis="1 0 0"/>
        <geom name="box" type="box" size="0.2 0.2 0.2" rgba="1 0 0 1"/>
      </body>
    </worldbody>
  </mujoco>
  )xml";

  LoadModel(kTexturedFloorXml);
  mjModel* m = holder_->model();
  mjData* d = holder_->data();

  d->qpos[0] = 0.0;
  mj_forward(m, d);
  const mjtNum states[2] = {0.0, 0.0};

  // Active sim 1 sits at the origin while cell 0 is 150.3m away (> half of
  // mjMAXPLANEGRID = 200m) and +5m higher in Z. Keeping the infinite plane mesh
  // at its local world pose keeps the floor visible under sim 1 (not shifted
  // out of range into black clear color) and below sim 1's box at z = 0 (not
  // shifted up to z = +4).
  const float offsets_z5[6] = {-150.3f, 0.0f, 5.0f, 0.0f, 0.0f, 0.0f};
  BatchView batch_z5;
  batch_z5.nsim = 2;
  batch_z5.active_sim = 1;
  batch_z5.offsets = offsets_z5;
  batch_z5.state_sig = mjSTATE_QPOS;
  batch_z5.states = states;
  const std::span<const std::byte> span_z5 = SyncAndRender(&batch_z5);
  const std::vector<std::byte> frame_z5(span_z5.begin(), span_z5.end());

  const auto box_px = PixelAtX(frame_z5, 0.0);
  const auto floor_px = PixelAtX(frame_z5, 1.0);
  EXPECT_GT(box_px[0], 100);
  EXPECT_LT(box_px[1], 30);
  EXPECT_LT(box_px[2], 30);
  EXPECT_GT(std::max(floor_px[1], floor_px[2]), 80);

  // Changing cell 0's Z offset along the plane normal must not move the floor
  // mesh or shift its world-space UVs.
  const float offsets_z0[6] = {-150.3f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  BatchView batch_z0 = batch_z5;
  batch_z0.offsets = offsets_z0;
  const std::span<const std::byte> span_z0 = SyncAndRender(&batch_z0);
  const std::vector<std::byte> frame_z0(span_z0.begin(), span_z0.end());
  EXPECT_EQ(frame_z5, frame_z0);
}

TEST_F(BatchedModelSceneTest, AppliesPerSimGeomGroupAndKeepsHiddenPlanesHiddenAcrossGroupChanges) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = -1.2;
  mj_forward(m, d);

  // Raise sim 1's Z offset above sim 0's box so if sim 1's hidden static
  // floor plane (group 0) were ever re-shown by SetOptions(), it would occlude
  // sim 0's red box at x = -1.2 with blue.
  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.2f, 0.0f, 2.0f};
  const mjtNum states[2] = {-1.2, 0.0};

  std::vector<float> geom_rgba(2 * 4 * m->ngeom, 0.0f);
  for (int w = 0; w < 2; ++w) {
    geom_rgba[w * 4 * m->ngeom + 4 * floor_id_ + 2] = 1.0f;
    geom_rgba[w * 4 * m->ngeom + 4 * floor_id_ + 3] = 1.0f;
  }
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 0] = 1.0f;
  geom_rgba[0 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 1] = 1.0f;
  geom_rgba[1 * 4 * m->ngeom + 4 * box_id_ + 3] = 1.0f;

  // Put sim 1's box in group 3 (disabled by default in mjv_defaultOption).
  std::vector<int> geom_group(2 * m->ngeom, 0);
  geom_group[1 * m->ngeom + box_id_] = 3;

  BatchedModelField fields[2] = {
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom) * sizeof(float)},
      {"geom_group", geom_group.data(), static_cast<size_t>(m->ngeom) * sizeof(int)},
  };

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  // Group 3 is hidden initially: sim 0's red box is drawn, sim 1's green box is
  // hidden (blue floor shows at x = +1.2).
  auto pixels = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels, -1.2)[0], 100);
  EXPECT_LT(PixelAtX(pixels, +1.2)[1], 30);
  EXPECT_GT(PixelAtX(pixels, +1.2)[2], 100);

  // Toggle group 0 off and back on, and enable group 3: sim 1's green box
  // appears while sim 1's hidden static floor plane stays hidden.
  vis_options_.geomgroup[0] = 0;
  SyncAndRender(&batch);
  vis_options_.geomgroup[0] = 1;
  vis_options_.geomgroup[3] = 1;
  pixels = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels, -1.2)[0], 100);
  EXPECT_LT(PixelAtX(pixels, -1.2)[2], 30);
  EXPECT_GT(PixelAtX(pixels, +1.2)[1], 100);

  // Moving active sim 0's box into hidden group 4 while vis_options_ is
  // unchanged rebuilds renderables (geom_group is a shape field) and hides it.
  geom_group[0 * m->ngeom + box_id_] = 4;
  pixels = SyncAndRender(&batch);
  EXPECT_LT(PixelAtX(pixels, -1.2)[0], 30);
  EXPECT_GT(PixelAtX(pixels, -1.2)[2], 100);
}

TEST_F(BatchedModelSceneTest, UpdatesActiveSimStaticGeomsAndOtherSimsAsleepTrees) {
  constexpr const char* kSleepXml = R"xml(
  <mujoco model="sleep_batch_test">
    <option>
      <flag sleep="enable"/>
    </option>
    <visual>
      <headlight ambient="1 1 1" diffuse="1 1 1" specular="0 0 0"/>
    </visual>
    <worldbody>
      <camera name="top" pos="0 0 6" xyaxes="1 0 0 0 1 0"
              projection="orthographic" fovy="4"/>
      <geom name="floor" type="plane" pos="0 0 -1" size="0 0 1" rgba="0 0 1 1"/>
      <geom name="pillar" type="box" pos="0 0 0" size="0.18 0.18 0.18"
            rgba="1 1 0 1"/>
      <body name="sleeper" pos="0 0 0" sleep="init">
        <joint name="slide_x" type="slide" axis="1 0 0"/>
        <geom name="sleeper_box" type="box" size="0.18 0.18 0.18"
              rgba="0 1 0 1"/>
      </body>
    </worldbody>
  </mujoco>
  )xml";

  LoadModel(kSleepXml);
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  const int pillar_id = mj_name2id(m, mjOBJ_GEOM, "pillar");
  const int sleeper_body = mj_name2id(m, mjOBJ_BODY, "sleeper");
  ASSERT_GE(pillar_id, 0);
  ASSERT_GE(sleeper_body, 0);

  mj_forward(m, d);
  ASSERT_EQ(d->body_awake[0], mjS_STATIC);
  ASSERT_EQ(d->body_awake[sleeper_body], mjS_ASLEEP);

  // Sim 0 (active): static yellow pillar shifted to x = -1.4 via geom_pos,
  // while its sleeping green box remains asleep at x = 0.0 on live `d`.
  // Sim 1 (offset +1.0 in X): static yellow pillar at local x = -0.4 (world
  // x = +0.6), and initially-asleep green box at qpos = +0.5 (world x = +1.5).
  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.5};

  std::vector<mjtNum> geom_pos(2 * 3 * m->ngeom, 0.0);
  for (int w = 0; w < 2; ++w) {
    std::copy(m->geom_pos, m->geom_pos + 3 * m->ngeom, geom_pos.data() + w * 3 * m->ngeom);
  }
  geom_pos[0 * 3 * m->ngeom + 3 * pillar_id + 0] = -1.4;
  geom_pos[1 * 3 * m->ngeom + 3 * pillar_id + 0] = -0.4;

  BatchedModelField fields[1] = {
      {"geom_pos", geom_pos.data(), static_cast<size_t>(3 * m->ngeom) * sizeof(mjtNum)},
  };

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  const std::span<const std::byte> pixels = SyncAndRender(&batch);
  // Active sim 0's static yellow pillar moved to x = -1.4 without waking its
  // sleeping dynamic body at x = 0.0, and body 0 stays mjS_STATIC.
  EXPECT_EQ(d->body_awake[0], mjS_STATIC);
  EXPECT_EQ(d->body_awake[sleeper_body], mjS_ASLEEP);
  const auto sim0_pillar = PixelAtX(pixels, -1.4);
  EXPECT_GT(sim0_pillar[0], 100);
  EXPECT_GT(sim0_pillar[1], 100);
  EXPECT_LT(sim0_pillar[2], 30);

  // Sim 1 is on an offset cell, so its static yellow pillar (x = +0.6) and its
  // sleep="init" green box (x = +1.5) are both updated via scratch_data_ and
  // drawn.
  const auto sim1_pillar = PixelAtX(pixels, +0.6);
  EXPECT_GT(sim1_pillar[0], 100);
  EXPECT_GT(sim1_pillar[1], 100);
  EXPECT_LT(sim1_pillar[2], 30);

  const auto sim1_sleeper = PixelAtX(pixels, +1.5);
  EXPECT_LT(sim1_sleeper[0], 30);
  EXPECT_GT(sim1_sleeper[1], 100);
  EXPECT_LT(sim1_sleeper[2], 30);
}

TEST_F(BatchedModelSceneTest, SuperimposedHidesStaticAndOffsetCellsHideOnlyInfinitePlanes) {
  constexpr const char* kStaticPillarXml = R"xml(
  <mujoco model="superimposed_static_test">
    <visual>
      <headlight ambient="1 1 1" diffuse="1 1 1" specular="0 0 0"/>
    </visual>
    <worldbody>
      <camera name="top" pos="0 0 6" xyaxes="1 0 0 0 1 0"
              projection="orthographic" fovy="4"/>
      <geom name="floor" type="plane" pos="0 0 -1" size="0 0 1" rgba="0 0 1 1"/>
      <geom name="pillar" type="box" pos="-0.6 0 0" size="0.18 0.18 0.18"
            rgba="1 1 0 1"/>
      <body name="box_body" pos="0 0 0">
        <joint name="slide_x" type="slide" axis="1 0 0"/>
        <geom name="box" type="box" size="0.18 0.18 0.18" rgba="1 0 0 1"/>
      </body>
    </worldbody>
  </mujoco>
  )xml";

  LoadModel(kStaticPillarXml);
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  floor_id_ = mj_name2id(m, mjOBJ_GEOM, "floor");
  const int pillar_id = mj_name2id(m, mjOBJ_GEOM, "pillar");
  box_id_ = mj_name2id(m, mjOBJ_GEOM, "box");
  ASSERT_GE(floor_id_, 0);
  ASSERT_GE(pillar_id, 0);
  ASSERT_GE(box_id_, 0);

  mj_forward(m, d);

  // Give the passive rollout sim a magenta static pillar (raised slightly in Z
  // via geom_pos so it would occlude the primary yellow pillar if drawn) and a
  // green dynamic box at qpos = +0.8.
  std::vector<mjtNum> geom_pos(3 * m->ngeom, 0.0);
  std::copy(m->geom_pos, m->geom_pos + 3 * m->ngeom, geom_pos.data());
  geom_pos[3 * pillar_id + 2] = 0.2;

  std::vector<float> geom_rgba(4 * m->ngeom, 0.0f);
  geom_rgba[4 * floor_id_ + 2] = 1.0f;
  geom_rgba[4 * floor_id_ + 3] = 1.0f;
  geom_rgba[4 * pillar_id + 0] = 1.0f;
  geom_rgba[4 * pillar_id + 2] = 1.0f;
  geom_rgba[4 * pillar_id + 3] = 1.0f;
  geom_rgba[4 * box_id_ + 1] = 1.0f;
  geom_rgba[4 * box_id_ + 3] = 1.0f;

  BatchedModelField fields[2] = {
      {"geom_pos", geom_pos.data(), static_cast<size_t>(3 * m->ngeom) * sizeof(mjtNum)},
      {"geom_rgba", geom_rgba.data(), static_cast<size_t>(4 * m->ngeom) * sizeof(float)},
  };

  const float zero_offset[3] = {0.0f, 0.0f, 0.0f};
  const mjtNum state[1] = {0.8};
  BatchView batch;
  batch.nsim = 1;
  batch.active_sim = -1;
  batch.offsets = zero_offset;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = state;
  batch.model_fields = fields;

  // Superimposed at the origin (spacing == 0 / MPC rollouts): mjVIS_STATIC is
  // cleared on the passive sim, so the primary yellow pillar at x = -0.6 is not
  // occluded by the passive sim's magenta pillar, while the passive sim's green
  // dynamic box still renders at x = +0.8.
  std::span<const std::byte> pixels = SyncAndRender(&batch);
  const auto origin_pillar = PixelAtX(pixels, -0.6);
  EXPECT_GT(origin_pillar[0], 100);
  EXPECT_GT(origin_pillar[1], 100);
  EXPECT_LT(origin_pillar[2], 30);
  const auto rollout_box = PixelAtX(pixels, +0.8);
  EXPECT_LT(rollout_box[0], 30);
  EXPECT_GT(rollout_box[1], 100);
  EXPECT_LT(rollout_box[2], 30);

  // Shifted onto a grid cell at (1.4, 0, +2.0): finite static geometry is drawn
  // (magenta pillar at -0.6 + 1.4 = +0.8) along with the green dynamic box at
  // 0.2 + 1.4 = +1.6, while the passive sim's infinite floor plane (which would
  // sit at z = +1 and occlude the primary yellow pillar at x = -0.6) is
  // excluded.
  const float cell_offset[3] = {1.4f, 0.0f, 2.0f};
  const mjtNum cell_state[1] = {0.2};
  batch.offsets = cell_offset;
  batch.states = cell_state;
  pixels = SyncAndRender(&batch);
  const auto primary_pillar = PixelAtX(pixels, -0.6);
  EXPECT_GT(primary_pillar[0], 100);
  EXPECT_GT(primary_pillar[1], 100);
  EXPECT_LT(primary_pillar[2], 30);
  const auto cell_pillar = PixelAtX(pixels, +0.8);
  EXPECT_GT(cell_pillar[0], 100);
  EXPECT_LT(cell_pillar[1], 30);
  EXPECT_GT(cell_pillar[2], 100);
  const auto cell_box = PixelAtX(pixels, +1.6);
  EXPECT_LT(cell_box[0], 30);
  EXPECT_GT(cell_box[1], 100);
  EXPECT_LT(cell_box[2], 30);

  // Toggling mjVIS_STATIC off hides the passive sim's finite static pillar too,
  // and turning it back on restores the pillar while keeping the infinite floor
  // plane excluded.
  vis_options_.flags[mjVIS_STATIC] = 0;
  pixels = SyncAndRender(&batch);
  const auto hidden_pillar = PixelAtX(pixels, +0.8);
  EXPECT_LT(hidden_pillar[0], 30);
  EXPECT_LT(hidden_pillar[2], 30);
  EXPECT_GT(PixelAtX(pixels, +1.6)[1], 100);

  vis_options_.flags[mjVIS_STATIC] = 1;
  pixels = SyncAndRender(&batch);
  const auto restored_primary = PixelAtX(pixels, -0.6);
  EXPECT_GT(restored_primary[0], 100);
  EXPECT_GT(restored_primary[1], 100);
  EXPECT_LT(restored_primary[2], 30);
  const auto restored_cell_pillar = PixelAtX(pixels, +0.8);
  EXPECT_GT(restored_cell_pillar[0], 100);
  EXPECT_LT(restored_cell_pillar[1], 30);
  EXPECT_GT(restored_cell_pillar[2], 100);

  // Moving back to a zero offset hides the passive sim's static pillar again.
  batch.offsets = zero_offset;
  batch.states = state;
  pixels = SyncAndRender(&batch);
  const auto origin_again = PixelAtX(pixels, -0.6);
  EXPECT_GT(origin_again[0], 100);
  EXPECT_GT(origin_again[1], 100);
  EXPECT_LT(origin_again[2], 30);
}

TEST_F(BatchedModelSceneTest, DrawsActiveSimAtItsGridPose) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = 0.0;
  mj_forward(m, d);

  // Place passive sim 0 at x = -1.0 and active sim 1 at x = +1.0.
  const float offsets[6] = {-1.0f, 0.0f, 0.0f, +1.0f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.0};
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 1;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;

  std::span<const std::byte> pixels = SyncAndRender(&batch);
  // Active sim 1's red box is at x = +1.0, passive sim 0's red box at x = -1.0,
  // and the origin x = 0.0 is bare blue floor.
  EXPECT_GT(PixelAtX(pixels, +1.0)[0], 100);
  EXPECT_GT(PixelAtX(pixels, -1.0)[0], 100);
  EXPECT_LT(PixelAtX(pixels, 0.0)[0], 30);
  EXPECT_GT(PixelAtX(pixels, 0.0)[2], 100);
}

TEST_F(BatchedModelSceneTest, DrawsOthersDecorationsWhenEnabled) {
  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  d->qpos[0] = 0.0;
  mj_forward(m, d);

  // Hide all geoms so only mjFRAME_BODY decoration axes render over the clear
  // color, making active vs. passive decorations unambiguous.
  vis_options_.geomgroup[0] = 0;
  vis_options_.frame = mjFRAME_BODY;

  const float offsets[6] = {-1.0f, 0.0f, 0.0f, +1.0f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.0};
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;

  // By default (others_decorated = false), only active sim 0's frame renders
  // at x = -1.0; passive sim 1 at x = +1.0 has no decoration.
  batch.others_decorated = false;
  std::span<const std::byte> pixels_off = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels_off, -0.85)[0], 80);
  EXPECT_LT(PixelAtX(pixels_off, +1.15)[0], 10);

  // Enabling others_decorated draws passive sim 1's frame at x = +1.0 too.
  batch.others_decorated = true;
  std::span<const std::byte> pixels_on = SyncAndRender(&batch);
  EXPECT_GT(PixelAtX(pixels_on, -0.85)[0], 80);
  EXPECT_GT(PixelAtX(pixels_on, +1.15)[0], 80);

  // Disabling others_decorated removes passive sim 1's decoration again.
  batch.others_decorated = false;
  std::span<const std::byte> pixels_off2 = SyncAndRender(&batch);
  EXPECT_LT(PixelAtX(pixels_off2, +1.15)[0], 10);
}

TEST_F(BatchedModelSceneTest, PosesActiveSimulationLightsAtActiveSimCell) {
  constexpr const char* kSpotLightXml = R"xml(
  <mujoco model="batch_spot_light_test">
    <visual>
      <headlight active="0"/>
    </visual>
    <worldbody>
      <camera name="top" pos="0 0 6" xyaxes="1 0 0 0 1 0"
              projection="perspective" fovy="45"/>
      <light name="spot" type="spot" pos="0 0 1.5" dir="0 0 -1"
             cutoff="30" diffuse="1 1 1" intensity="200000"/>
      <geom name="floor" type="plane" pos="0 0 0" size="0 0 1"
            rgba="0.8 0.8 0.8 1"/>
      <body name="marker" pos="0 0 0.05">
        <joint name="slide_x" type="slide" axis="1 0 0"/>
        <geom name="pad" type="box" size="0.3 0.3 0.05" rgba="0.8 0.8 0.8 1"/>
      </body>
    </worldbody>
  </mujoco>
  )xml";

  LoadModel(kSpotLightXml);
  mjModel* m = holder_->model();
  mjData* d = holder_->data();

  mj_forward(m, d);

  // Active sim 0 at x = -1.2, passive sim 1 at x = +1.2.
  const float offsets[6] = {-1.2f, 0.0f, 0.0f, +1.2f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.0};
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;

  // Perspective camera at z = 6, fovy = 45 -> half-width at z = 0 is 6*tan(22.5)
  // ~= 2.485. Map world x to pixel x.
  auto pixel_at_persp_x = [](std::span<const std::byte> pixels, double x) {
    const double half_w = 6.0 * std::tan(22.5 * mjPI / 180.0);
    const int px = static_cast<int>((x / (2.0 * half_w) + 0.5) * kSize);
    const int py = kSize / 2;
    const size_t offset = (static_cast<size_t>(py) * kSize + px) * 3;
    return std::array<uint8_t, 3>{
        std::to_integer<uint8_t>(pixels[offset + 0]),
        std::to_integer<uint8_t>(pixels[offset + 1]),
        std::to_integer<uint8_t>(pixels[offset + 2]),
    };
  };

  // Active sim 0's pad at x = -1.2 is lit while passive sim 1's pad at x = +1.2
  // stays unlit by local spotlights.
  std::span<const std::byte> pixels_sim0 = SyncAndRender(&batch);
  EXPECT_GT(pixel_at_persp_x(pixels_sim0, -1.2)[0], 80);
  EXPECT_LT(pixel_at_persp_x(pixels_sim0, +1.2)[0], 25);

  // Switching active_sim to 1 moves the spotlight over to x = +1.2.
  batch.active_sim = 1;
  std::span<const std::byte> pixels_sim1 = SyncAndRender(&batch);
  EXPECT_LT(pixel_at_persp_x(pixels_sim1, -1.2)[0], 25);
  EXPECT_GT(pixel_at_persp_x(pixels_sim1, +1.2)[0], 80);
}

TEST_F(BatchedModelSceneTest, ProjectsOtherSimLabelsWithPrimaryCameraAcrossPausedFrames) {
  struct DrawnLabel {
    std::string text;
    float x;
  };
  std::vector<DrawnLabel> labels;
  LoadModel(kSceneXml, [&](const char* text, float x, float /*y*/, float /*z*/) {
    labels.push_back({text, x});
  });

  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  mj_forward(m, d);

  // Active sim 0 is at x = 0 with its camera at x = +1.0; passive sim 1 is at
  // x = +1.0 with its own camera at x = -1.0. Sim 1's box label must project
  // with active sim 0's camera (landing at clip x = 0), not sim 1's own camera.
  const float offsets[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.0};
  std::vector<mjtNum> cam_pos(2 * 3 * m->ncam, 0.0);
  for (int w = 0; w < 2; ++w) {
    std::copy(m->cam_pos, m->cam_pos + 3 * m->ncam, cam_pos.data() + w * 3 * m->ncam);
  }
  cam_pos[0 * 3 * m->ncam + 3 * cam_id_ + 0] = +1.0;
  cam_pos[1 * 3 * m->ncam + 3 * cam_id_ + 0] = -1.0;

  BatchedModelField fields[1] = {
      {"cam_pos", cam_pos.data(), static_cast<size_t>(3 * m->ncam) * sizeof(mjtNum)},
  };

  vis_options_.label = mjLABEL_BODY;
  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 0;
  batch.others_decorated = true;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;
  batch.model_fields = fields;

  auto box_label_xs = [&]() {
    std::vector<float> xs;
    for (const DrawnLabel& l : labels) {
      if (l.text == "box_body") {
        xs.push_back(l.x);
      }
    }
    return xs;
  };

  // First sync: sim 0 at x = 0 projects to clip x = -0.5; sim 1 at x = +1.0
  // projects to clip x = 0.0 under active sim 0's camera at x = +1.0.
  SyncAndRender(&batch);
  auto first_xs = box_label_xs();
  ASSERT_EQ(first_xs.size(), 2);
  EXPECT_NEAR(first_xs[0], -0.5f, 1e-3f);
  EXPECT_NEAR(first_xs[1], 0.0f, 1e-3f);

  // Paused second sync with identical batch inputs still re-projects labels.
  labels.clear();
  SyncAndRender(&batch);
  auto paused_xs = box_label_xs();
  ASSERT_EQ(paused_xs.size(), 2);
  EXPECT_NEAR(paused_xs[0], -0.5f, 1e-3f);
  EXPECT_NEAR(paused_xs[1], 0.0f, 1e-3f);
}

TEST_F(BatchedModelSceneTest, OffsetsLabelProjectionCameraForFixedAndTrackingCameras) {
  struct DrawnLabel {
    std::string text;
    float x;
  };
  std::vector<DrawnLabel> labels;
  LoadModel(kSceneXml, [&](const char* text, float x, float /*y*/, float /*z*/) {
    labels.push_back({text, x});
  });

  mjModel* m = holder_->model();
  mjData* d = holder_->data();
  mj_forward(m, d);

  // Passive sim 0 is at x = -1.0 and active sim 1 is at x = +1.0.
  const float offsets[6] = {-1.0f, 0.0f, 0.0f, +1.0f, 0.0f, 0.0f};
  const mjtNum states[2] = {0.0, 0.0};
  vis_options_.label = mjLABEL_BODY;

  BatchView batch;
  batch.nsim = 2;
  batch.active_sim = 1;
  batch.others_decorated = true;
  batch.offsets = offsets;
  batch.state_sig = mjSTATE_QPOS;
  batch.states = states;

  auto box_label_xs = [&]() {
    std::vector<float> xs;
    for (const DrawnLabel& l : labels) {
      if (l.text == "box_body") {
        xs.push_back(l.x);
      }
    }
    return xs;
  };

  // Fixed orthographic camera (half-width 2.0) lifts with active sim 1 to
  // x = +1.0, so active sim 1 lands at clip x = 0.0 and passive sim 0 (at
  // x = -1.0) lands at clip x = -1.0.
  SyncAndRender(&batch);
  auto fixed_xs = box_label_xs();
  ASSERT_EQ(fixed_xs.size(), 2);
  EXPECT_NEAR(fixed_xs[0], 0.0f, 1e-3f);
  EXPECT_NEAR(fixed_xs[1], -1.0f, 1e-3f);

  // Paused second sync keeps projecting both labels with the offset camera.
  labels.clear();
  SyncAndRender(&batch);
  auto paused_xs = box_label_xs();
  ASSERT_EQ(paused_xs.size(), 2);
  EXPECT_NEAR(paused_xs[0], 0.0f, 1e-3f);
  EXPECT_NEAR(paused_xs[1], -1.0f, 1e-3f);

  // Tracking camera on box_body also lifts with active sim 1, keeping active
  // sim 1 centered at clip x = 0.0 and passive sim 0 to its left.
  mjvCamera tracking_cam;
  mjv_defaultCamera(&tracking_cam);
  tracking_cam.type = mjCAMERA_TRACKING;
  tracking_cam.trackbodyid = mj_name2id(m, mjOBJ_BODY, "box_body");
  tracking_cam.distance = 6.0;
  tracking_cam.azimuth = 90.0;
  tracking_cam.elevation = -90.0;
  camera_ = tracking_cam;
  labels.clear();
  SyncAndRender(&batch);
  auto tracking_xs = box_label_xs();
  ASSERT_EQ(tracking_xs.size(), 2);
  EXPECT_NEAR(tracking_xs[0], 0.0f, 1e-3f);
  EXPECT_LT(tracking_xs[1], -0.1f);

  // Free camera stays in scene world space (centered at x = 0.0), so active
  // sim 1 (+1.0) and passive sim 0 (-1.0) project symmetrically around 0.
  mjvCamera free_cam;
  mjv_defaultFreeCamera(m, &free_cam);
  free_cam.lookat[0] = 0.0;
  free_cam.lookat[1] = 0.0;
  free_cam.lookat[2] = 0.0;
  free_cam.distance = 6.0;
  free_cam.azimuth = 90.0;
  free_cam.elevation = -90.0;
  camera_ = free_cam;
  labels.clear();
  SyncAndRender(&batch);
  auto free_xs = box_label_xs();
  ASSERT_EQ(free_xs.size(), 2);
  EXPECT_GT(free_xs[0], 0.1f);
  EXPECT_NEAR(free_xs[0], -free_xs[1], 1e-3f);
}

}  // namespace
}  // namespace mujoco::studio
