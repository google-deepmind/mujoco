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

#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "src/render/filament/support/model_lights.h"
#include "src/render/filament/support/model_renderables.h"
#include "src/render/filament/support/model_resources.h"
#include "src/render/filament/support/renderer.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using SceneViewTest = MujocoTest;

constexpr int kSize = 128;

// Sixteen pairs of boxes, each box in a color of its own. The top faces of a
// pair lie in one plane, so where they overlap, a pixel shows whichever face
// is drawn last. With `blue_first`, each pair lists its blue box first.
std::string CoplanarBoxes(bool blue_first = false) {
  std::string geoms;
  for (int i = 0; i < 16; ++i) {
    const double x = (i % 4 - 1.5) * 0.5;
    const double y = (i / 4 - 1.5) * 0.5;
    const std::string g = std::to_string(0.1 + 0.05 * i);
    const std::string red = "<geom type='box' pos='" + std::to_string(x) + " " +
                            std::to_string(y) +
                            " 0' size='.2 .2 .1' rgba='.9 " + g + " .1 1'/>";
    const std::string blue = "<geom type='box' pos='" +
                             std::to_string(x + 0.05) + " " +
                             std::to_string(y + 0.05) +
                             " 0' size='.1 .1 .1' rgba='.1 " + g + " .9 1'/>";
    geoms += blue_first ? blue + red : red + blue;
  }
  return "<mujoco><worldbody>"
         "<light directional='true' pos='0 0 3' dir='0 0 -1'/>" +
         geoms + "</worldbody></mujoco>";
}

// A renderer of its own, with a scene of each model, all drawn side by side
// in one frame.
class ModelRenderer {
 public:
  ModelRenderer(const mjrfContextConfig& config,
                const std::vector<MjModelPtr>& models,
                const std::vector<MjDataPtr>& data)
      : renderer_(config) {
    for (int i = 0; i < models.size(); ++i) {
      scenes_.push_back(
          std::make_unique<ModelScene>(&renderer_, "scene" + std::to_string(i),
                                       models[i].get(), data[i].get()));
    }
    mjrfRenderTargetConfig target;
    mjrf_defaultRenderTargetConfig(&target);
    target.width = kSize * models.size();
    target.height = kSize;
    target.color_format = mjPIXEL_FORMAT_RGB8;
    renderer_.CreateRenderTarget("target", target);
  }

  std::vector<std::byte> Draw(const mjrCamera& camera) {
    std::vector<Renderer::View> views(scenes_.size());
    for (int i = 0; i < views.size(); ++i) {
      views[i].scene = renderer_.GetSceneHandle(scenes_[i]->name);
      views[i].render_target = renderer_.GetRenderTargetHandle("target");
      views[i].camera = camera;
      views[i].rel_viewport[0] = static_cast<float>(i) / views.size();
      views[i].rel_viewport[2] = 1.0f / views.size();
    }
    renderer_.Render(views);
    auto pixels = renderer_.GetPixels(views[0].render_target);
    return {pixels.begin(), pixels.end()};
  }

 private:
  // A scene of the renderer with the lights and renderables of a model.
  struct ModelScene {
    ModelScene(Renderer* renderer, std::string name, const mjModel* model,
               const mjData* data)
        : name(std::move(name)),
          resources(model, renderer->GetContext()),
          lights(renderer->GetScene(this->name), &resources),
          renderables(renderer->GetScene(this->name), &resources) {
      lights.Update(data);
      renderables.Update(data);
    }

    std::string name;
    ModelResources resources;
    ModelLights lights;
    ModelRenderables renderables;
  };

  Renderer renderer_;
  std::vector<std::unique_ptr<ModelScene>> scenes_;
};

// The number of RGB pixels whose channel `a` exceeds their channel `b` by more
// than 100.
int CountPixelsWhere(const std::vector<std::byte>& rgb, int a, int b) {
  int count = 0;
  for (size_t i = 0; i + 2 < rgb.size(); i += 3) {
    const int excess =
        std::to_integer<int>(rgb[i + a]) - std::to_integer<int>(rgb[i + b]);
    count += excess > 100;
  }
  return count;
}

int CountDifferentBytes(const std::vector<std::byte>& a,
                        const std::vector<std::byte>& b) {
  int count = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    count += a[i] != b[i];
  }
  return count;
}

// Builds a renderer for each frame, all alive at once so that none of them
// reuses another's memory, and expects them to draw identically. A frame lists
// the models that its renderer draws side by side.
void ExpectRenderersDrawAlike(
    const std::vector<std::vector<std::string>>& frames) {
  std::vector<std::vector<MjModelPtr>> models(frames.size());
  std::vector<std::vector<MjDataPtr>> data(frames.size());
  for (int i = 0; i < frames.size(); ++i) {
    for (const std::string& xml : frames[i]) {
      models[i].push_back(LoadModelFromString(xml));
      ASSERT_NE(models[i].back(), nullptr);
      data[i].push_back(MakeData(models[i].back()));
      mj_forward(models[i].back().get(), data[i].back().get());
    }
  }
  mjvCamera view;
  mjv_defaultFreeCamera(models[0][0].get(), &view);
  view.lookat[2] = 0.1;
  view.distance = 3;
  view.azimuth = 90;
  view.elevation = -90;
  const mjrCamera camera =
      mjv_camera2GLCamera(models[0][0].get(), data[0][0].get(), &view);

  mjrfContextConfig config;
  mjrf_defaultContextConfig(&config);
  config.software_rendering = true;
  config.graphics_api = mjGRAPHICS_API_VULKAN;
  std::vector<std::unique_ptr<ModelRenderer>> renderers;
  for (int i = 0; i < frames.size(); ++i) {
    renderers.push_back(
        std::make_unique<ModelRenderer>(config, models[i], data[i]));
  }

  const std::vector<std::byte> first = renderers[0]->Draw(camera);
  ASSERT_EQ(first.size(),
            static_cast<size_t>(kSize * kSize * 3 * frames[0].size()));
  EXPECT_GT(CountPixelsWhere(first, 0, 2), 0);  // Red faces show.
  EXPECT_GT(CountPixelsWhere(first, 2, 0), 0);  // Blue faces show.
  for (int i = 1; i < renderers.size(); ++i) {
    EXPECT_EQ(CountDifferentBytes(renderers[i]->Draw(camera), first), 0)
        << "renderer " << i;
  }
}

TEST_F(SceneViewTest, RenderersBuiltAlikeDrawCoplanarFacesAlike) {
  const std::vector<std::string> frame = {CoplanarBoxes()};
  ExpectRenderersDrawAlike({frame, frame, frame, frame});
}

// The scenes of a frame share their material instances, which the scene that
// is prepared first creates. Scenes are prepared in the order the frame lists
// them, so the first scene orders the coplanar faces of every scene, however
// the other scenes list the pairs.
TEST_F(SceneViewTest, FirstSceneOrdersCoplanarFacesOfAllScenes) {
  const std::string red_first = CoplanarBoxes();
  const std::string blue_first = CoplanarBoxes(true);
  const std::vector<std::string> frame = {red_first, blue_first, blue_first,
                                          blue_first};
  ExpectRenderersDrawAlike(
      {{red_first, red_first, red_first, red_first}, frame, frame, frame});
}

}  // namespace
}  // namespace mujoco
