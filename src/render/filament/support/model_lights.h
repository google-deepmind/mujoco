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

#ifndef MUJOCO_SRC_RENDER_FILAMENT_SUPPORT_MODEL_LIGHTS_H_
#define MUJOCO_SRC_RENDER_FILAMENT_SUPPORT_MODEL_LIGHTS_H_

#include <vector>

#include <mujoco/mjexport.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/mjrf_ptr.h"
#include "render/filament/support/model_resources.h"

namespace mujoco {

// Manages Light entities in an mjrfScene for an mjModel.
class ModelLights {
 public:
  MJRFAPI ModelLights(mjrfScene* scene, ModelResources* model_resources);
  MJRFAPI ~ModelLights();

  // Updates the state of the lights in the scene.
  MJRFAPI void Update(const mjData* data = nullptr);

  // Sets the visualization options for lights, applied on the next Update().
  MJRFAPI void SetOptions(const mjvOption& opt);

  // Returns the light with the given index in the mjModel.
  MJRFAPI mjrfLight* GetLight(int index);

  // Returns the intensity the headlight should be given, in lux. The headlight
  // is a render request option rather than a scene light, so callers pass this
  // to mjrfRenderRequest. Non-zero only for models with no physical lights.
  float GetHeadlightIntensity() const { return headlight_intensity_; }

  ModelLights(const ModelLights&) = delete;
  ModelLights& operator=(const ModelLights&) = delete;

 private:
  void Prepare();

  // Applies changes of mjVisual quality.shadowsize to the lights' shadow
  // maps. A filament.shadows.map_size custom element remains in effect until
  // shadowsize is edited.
  void UpdateShadowMapSize();

  mjrfScene* scene_ = nullptr;
  ModelResources* model_resources_ = nullptr;
  mjvOption vopts_;

  UniquePtr<mjrfLight> fallback_ibl_{nullptr, nullptr};
  UniquePtr<mjrfTexture> fallback_ibl_texture_{nullptr, nullptr};
  std::vector<UniquePtr<mjrfLight>> lights_;
  int shadowsize_ = 0;
  int shadow_map_size_ = 0;
  float fallback_head_light_intensity_ = 150'000.f;
  float headlight_intensity_ = 0.f;
  float fallback_scene_light_intensity_ = 120'000.f;
  float fallback_intensity_ = 0.f;
  float fallback_environment_light_intensity_ = 30'000.f;
  float fallback_environment_light_diffuse_scale_ = 0.2f;
};

}  // namespace mujoco

#endif  // MUJOCO_SRC_RENDER_FILAMENT_SUPPORT_MODEL_LIGHTS_H_
