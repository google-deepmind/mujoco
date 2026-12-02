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

#ifndef MUJOCO_STUDIO_RENDER_BATCHED_MODEL_SCENE_H_
#define MUJOCO_STUDIO_RENDER_BATCHED_MODEL_SCENE_H_

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <span>  // NOLINT
#include <vector>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/model_decorations.h"
#include "render/filament/support/model_lights.h"
#include "render/filament/support/model_renderables.h"
#include "render/filament/support/model_resources.h"
#include "studio/sim/batch_view.h"

namespace mujoco::studio {

// Populates an mjrfScene with the primary (model, data) and the other
// simulations of an optional BatchView.
class BatchedModelScene {
 public:
  using DrawTextAtFn = std::function<void(const char*, float, float, float)>;

  BatchedModelScene(mjrfContext* ctx, mjrfScene* scene, mjModel* model,
                    DrawTextAtFn draw_text_at_fn = nullptr);

  // Syncs the primary (model, data) into the scene and draws the other
  // simulations of `batch` (or removes them if `batch` is null). `model` must
  // be the model this scene was created with. `perturb` and `extra_geoms` apply
  // to the primary (active) simulation's `data`; clicking another simulation
  // activates it first so subsequent perturbations act on it.
  void Sync(mjModel* model, mjData* data, mjrRect viewport, const mjvOption* vis_options,
            const mjvPerturb* perturb, mjvCamera* camera, std::span<const mjvGeom> extra_geoms,
            const BatchView* batch);

  // Returns the headlight intensity computed for the current scene lights.
  float GetHeadlightIntensity() const { return model_lights_.GetHeadlightIntensity(); }

 private:
  struct Sim {
    // Heap-allocated because ModelRenderables and ModelDecorations are
    // non-movable while sims_ resizes with the batch.
    std::unique_ptr<ModelRenderables> renderables;
    std::unique_ptr<ModelDecorations> decorations;
    // Cached values of the fields the renderables are built from.
    std::vector<std::byte> shape_row;
  };

  struct DataDeleter {
    void operator()(mjData* data) const { mj_deleteData(data); }
  };

  // Cached inputs for the simulations other than the active one, used to skip
  // re-posing and re-updating N - 1 simulations on paused frames.
  struct BatchInputs {
    int nsim = 0;
    int active_sim = 0;
    int state_sig = 0;
    bool others_decorated = false;
    std::vector<int> status;
    mjvOption options{};
    float vis_alpha = 0.0f;
    int numstacks = 0;
    int numslices = 0;
    int numquads = 0;
    std::vector<float> offsets;
    std::vector<mjtNum> states;
    std::vector<std::byte> fields;  // supported model_fields, packed

    bool operator==(const BatchInputs& other) const;
  };

  // Syncs the primary simulation and returns the GL camera used for label
  // projection when labels are active.
  std::optional<mjrCamera> SyncPrimary(const mjModel* model, mjData* data, mjrRect viewport,
                                       const mjvOption* vis_options, const mjvPerturb* perturb,
                                       mjvCamera* camera, std::span<const mjvGeom> extra_geoms);

  mjrfContext* ctx_;
  mjrfScene* scene_;
  // Destruction order matters: lights, renderables, and per-sim renderables
  // borrow model_resources_, so model_resources_ must outlive them.
  ModelResources model_resources_;
  ModelLights model_lights_;
  std::optional<ModelRenderables> model_renderables_;
  ModelDecorations model_decorations_;
  DrawTextAtFn draw_text_at_fn_;
  int offsamples_ = -1;
  std::unique_ptr<mjData, DataDeleter> scratch_data_;
  std::vector<Sim> sims_;  // one per sim; the active one's is unused
  std::vector<std::byte> active_shape_row_;
  std::vector<std::byte> own_fields_;      // the model's, when it is not a row
  std::optional<BatchInputs> last_batch_;  // what sims_ was synced from
};

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_RENDER_BATCHED_MODEL_SCENE_H_
