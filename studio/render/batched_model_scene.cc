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
#include <cstddef>
#include <cstring>
#include <memory>
#include <optional>
#include <span>  // NOLINT
#include <string_view>
#include <utility>
#include <vector>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/model_decorations.h"
#include "render/filament/support/model_lights.h"
#include "render/filament/support/model_renderables.h"
#include "render/filament/support/model_resources.h"
#include "studio/sim/batch_view.h"
#include "studio/sim/batched_model.h"
#include "studio/ux/interaction.h"

namespace mujoco::studio {
namespace {

// Runs mj_fwdKinematics across every body, including static and sleeping ones,
// on viewer-owned scratch data.
void FwdKinematicsAll(mjModel* model, mjData* data) {
  const int enableflags = model->opt.enableflags;
  model->opt.enableflags &= ~mjENBL_SLEEP;
  mj_fwdKinematics(model, data);
  model->opt.enableflags = enableflags;
}

// Runs mj_fwdKinematics on live simulation `data`, updating static bodies and
// elements attached to them when sleeping is enabled without waking unchanged
// sleeping trees.
void FwdKinematicsWithStatic(const mjModel* model, mjData* data) {
  if (!(model->opt.enableflags & mjENBL_SLEEP)) {
    mj_fwdKinematics(model, data);
    return;
  }
  std::vector<int> static_bodies;
  static_bodies.reserve(model->nbody);
  for (int b = 0; b < model->nbody; ++b) {
    if (data->body_awake[b] == mjS_STATIC) {
      static_bodies.push_back(b);
      data->body_awake[b] = mjS_AWAKE;
    }
  }
  mj_fwdKinematics(model, data);
  // If mj_wake / mj_wakeTendon called mj_updateSleep, static bodies were reset
  // to mjS_STATIC before mj_kinematics2 and mj_camlight ran; re-run once so
  // static geoms, sites, cameras and lights also reflect the new model fields.
  if (!static_bodies.empty() && data->body_awake[static_bodies[0]] == mjS_STATIC) {
    for (int b : static_bodies) {
      data->body_awake[b] = mjS_AWAKE;
    }
    mj_fwdKinematics(model, data);
  }
  for (int b : static_bodies) {
    data->body_awake[b] = mjS_STATIC;
  }
}

// Returns visibility options that hide every renderable.
mjvOption AllHiddenOptions() {
  mjvOption opt;
  mjv_defaultOption(&opt);
  for (int i = 0; i < mjNGROUP; ++i) {
    opt.geomgroup[i] = 0;
    opt.sitegroup[i] = 0;
    opt.skingroup[i] = 0;
    opt.flexgroup[i] = 0;
    opt.tendongroup[i] = 0;
    opt.actuatorgroup[i] = 0;
  }
  return opt;
}

// Returns true if two 3D offsets are identical.
bool OffsetsEqual(const float a[3], const float b[3]) {
  return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

// Returns true if `geom_id` is an infinite plane geom.
bool IsInfinitePlane(const mjModel* model, int geom_id) {
  return model->geom_type[geom_id] == mjGEOM_PLANE &&
         (model->geom_size[3 * geom_id + 0] <= 0 || model->geom_size[3 * geom_id + 1] <= 0);
}

// Removes all infinite plane geom renderables from `scene`.
void RemoveInfinitePlanes(mjrfScene* scene, const mjModel* model, ModelRenderables* renderables) {
  for (int g = 0; g < model->ngeom; ++g) {
    if (IsInfinitePlane(model, g)) {
      if (mjrfRenderable* r = renderables->GetRenderable(mjOBJ_GEOM, g)) {
        mjrf_removeSceneRenderable(scene, r);
      }
    }
  }
}

// Returns true if `a` and `b` have identical visualization settings.
bool OptionsEqual(const mjvOption& a, const mjvOption& b) {
  return a.label == b.label && a.frame == b.frame &&
         std::memcmp(a.geomgroup, b.geomgroup, sizeof(a.geomgroup)) == 0 &&
         std::memcmp(a.sitegroup, b.sitegroup, sizeof(a.sitegroup)) == 0 &&
         std::memcmp(a.jointgroup, b.jointgroup, sizeof(a.jointgroup)) == 0 &&
         std::memcmp(a.tendongroup, b.tendongroup, sizeof(a.tendongroup)) == 0 &&
         std::memcmp(a.actuatorgroup, b.actuatorgroup, sizeof(a.actuatorgroup)) == 0 &&
         std::memcmp(a.flexgroup, b.flexgroup, sizeof(a.flexgroup)) == 0 &&
         std::memcmp(a.skingroup, b.skingroup, sizeof(a.skingroup)) == 0 &&
         std::memcmp(a.flags, b.flags, sizeof(a.flags)) == 0 && a.bvh_depth == b.bvh_depth &&
         a.flex_layer == b.flex_layer && OffsetsEqual(a.offset, b.offset);
}

// Packs supported fields from `batch.model_fields` into `out` for change
// detection.
void PackSupportedFields(const BatchView& batch, std::vector<std::byte>* out) {
  out->clear();
  const auto append = [out](const void* src, size_t n) {
    const auto* bytes = static_cast<const std::byte*>(src);
    out->insert(out->end(), bytes, bytes + n);
  };
  for (const BatchedModelField& field : batch.model_fields) {
    if (!IsBatchedModelField(field.name) || field.data == nullptr) {
      continue;
    }
    const size_t name_len = field.name.size();
    const size_t total_bytes = static_cast<size_t>(batch.nsim) * field.sim_bytes;
    append(&name_len, sizeof(name_len));
    append(field.name.data(), name_len);
    append(&field.sim_bytes, sizeof(field.sim_bytes));
    append(field.data, total_bytes);
  }
}

}  // namespace

bool BatchedModelScene::BatchInputs::operator==(const BatchInputs& other) const {
  return nsim == other.nsim && active_sim == other.active_sim && state_sig == other.state_sig &&
         others_decorated == other.others_decorated && status == other.status &&
         OptionsEqual(options, other.options) && vis_alpha == other.vis_alpha &&
         numstacks == other.numstacks && numslices == other.numslices &&
         numquads == other.numquads && offsets == other.offsets && states == other.states &&
         fields == other.fields;
}

// Constructor and SyncPrimary mirror ModelScene; kept independent so
// ModelScene does not need hooks for rebuilding renderables.
BatchedModelScene::BatchedModelScene(mjrfContext* ctx, mjrfScene* scene, mjModel* model,
                                     DrawTextAtFn draw_text_at_fn)
    : ctx_(ctx),
      scene_(scene),
      model_resources_(model, ctx),
      model_lights_(scene, &model_resources_),
      model_renderables_(std::in_place, scene, &model_resources_),
      model_decorations_(ctx, scene, model),
      draw_text_at_fn_(std::move(draw_text_at_fn)),
      offsamples_(model->vis.quality.offsamples) {
  float clear_color[4] = {0.0f, 0.0f, 0.0f, 1.0f};
  const int id = mj_name2id(model, mjOBJ_NUMERIC, "filament.clear_color");
  if (id >= 0 && model->numeric_size[id] == 4) {
    const mjtNum* ptr = model->numeric_data + model->numeric_adr[id];
    for (int i = 0; i < 4; ++i) {
      clear_color[i] = static_cast<float>(ptr[i]);
    }
  }
  mjrf_setClearColor(ctx, &clear_color[0]);
  mjrf_configureSceneFromModel(scene, model);
}

std::optional<mjrCamera> BatchedModelScene::SyncPrimary(
    const mjModel* model, mjData* data, mjrRect viewport, const mjvOption* vis_options,
    const mjvPerturb* perturb, mjvCamera* camera, std::span<const mjvGeom> extra_geoms) {
  if (model->vis.quality.offsamples != offsamples_) {
    offsamples_ = model->vis.quality.offsamples;
    mjrf_setSceneMsaa(scene_, offsamples_);
  }

  if (vis_options) {
    model_lights_.SetOptions(*vis_options);
    model_renderables_->SetOptions(*vis_options);
  }
  model_lights_.Update(data);
  if (perturb && perturb->select > 0) {
    model_renderables_->MarkAsSelected(mjOBJ_BODY, perturb->select);
  } else if (perturb && perturb->flexselect >= 0) {
    model_renderables_->MarkAsSelected(mjOBJ_FLEX, perturb->flexselect);
  } else if (perturb && perturb->skinselect >= 0) {
    model_renderables_->MarkAsSelected(mjOBJ_SKIN, perturb->skinselect);
  } else {
    model_renderables_->MarkAsSelected(mjOBJ_UNKNOWN, -1);
  }
  model_renderables_->Update(data);

  model_decorations_.Update(data, vis_options, perturb, camera, viewport,
                            /*draw_text_at_fn=*/nullptr, extra_geoms);
  if (draw_text_at_fn_ && camera && viewport.height > 0) {
    const float aspect = static_cast<float>(viewport.width) / static_cast<float>(viewport.height);
    mjrCamera gl_camera = ViewCamera(model, data, camera, aspect);
    if (vis_options != nullptr && camera->type != mjCAMERA_FREE) {
      gl_camera.pos[0] += vis_options->offset[0];
      gl_camera.pos[1] += vis_options->offset[1];
      gl_camera.pos[2] += vis_options->offset[2];
    }
    model_decorations_.ProjectLabels(gl_camera, viewport, draw_text_at_fn_);
    return gl_camera;
  }
  return std::nullopt;
}

void BatchedModelScene::Sync(mjModel* model, mjData* data, mjrRect viewport,
                             const mjvOption* vis_options, const mjvPerturb* perturb,
                             mjvCamera* camera, std::span<const mjvGeom> extra_geoms,
                             const BatchView* batch) {
  if (model != model_resources_.GetModel()) {
    mju_error("BatchedModelScene::Sync called with a different mjModel.");
  }

  // Other simulations share model_resources_ and get one ModelRenderables each.
  // Each frame, for every other simulation, its model fields are written into
  // `model`, its state row is loaded into `scratch_data_`, kinematics are run,
  // and its renderables are updated with its offset in their mjvOption.
  // Afterwards `model` is left holding the active simulation's fields (or its
  // own if `active_sim == -1`).
  const bool valid = batch != nullptr && batch->nsim > 0 && batch->active_sim >= -1 &&
                     batch->active_sim < batch->nsim;
  if (!valid) {
    sims_.clear();
    active_shape_row_.clear();
    last_batch_.reset();
    SyncPrimary(model, data, viewport, vis_options, perturb, camera, extra_geoms);
    return;
  }
  const bool has_active = batch->active_sim >= 0;

  // Without an active sim every row is drawn; with one, the others.
  const bool draw_others = batch->others_visibility != BatchView::OthersVisibility::kHidden &&
                           batch->nsim > (has_active ? 1 : 0) && batch->states != nullptr &&
                           batch->offsets != nullptr;

  // The active simulation is drawn at its own offset, which replaces any
  // offset in `vis_options`.
  mjvOption active_options;
  const mjvOption* primary_options = vis_options;
  if (has_active && batch->offsets != nullptr) {
    if (vis_options) {
      active_options = *vis_options;
    } else {
      mjv_defaultOption(&active_options);
    }
    std::copy_n(batch->offsets + 3 * batch->active_sim, 3, active_options.offset);
    primary_options = &active_options;
  }

  if (has_active) {
    // The active sim's fields are the model's own (e.g. the sim side mirrors
    // them when it syncs); writing them here also undoes last frame's
    // other-sim writes, and picks up a change of shape or group made since the
    // renderables were built.
    if (ApplyBatchedModelFields(model, batch->model_fields, batch->active_sim,
                                &active_shape_row_)) {
      model_renderables_.reset();
      model_renderables_.emplace(scene_, &model_resources_);
    }
    if (!batch->model_fields.empty()) {
      FwdKinematicsWithStatic(model, data);
    }
  }
  const std::optional<mjrCamera> label_camera =
      SyncPrimary(model, data, viewport, primary_options, perturb, camera, extra_geoms);

  sims_.resize(batch->nsim);
  const int state_size = draw_others ? mj_stateSize(model, batch->state_sig) : 0;
  if (state_size <= 0) {
    last_batch_.reset();
    const mjvOption hidden = AllHiddenOptions();
    for (Sim& sim : sims_) {
      if (sim.renderables) {
        sim.renderables->SetOptions(hidden);
      }
      sim.decorations.reset();
    }
    return;
  }

  if (!scratch_data_) {
    scratch_data_.reset(mj_makeData(model));
  }

  const std::span<const float> offsets(batch->offsets, 3 * batch->nsim);

  BatchInputs inputs;
  inputs.nsim = batch->nsim;
  inputs.active_sim = batch->active_sim;
  inputs.state_sig = batch->state_sig;
  inputs.others_decorated = batch->others_decorated;
  if (batch->status != nullptr) {
    inputs.status.assign(batch->status, batch->status + batch->nsim);
  }
  if (vis_options) {
    inputs.options = *vis_options;
  } else {
    mjv_defaultOption(&inputs.options);
  }
  if (batch->others_visibility == BatchView::OthersVisibility::kTransparent) {
    inputs.options.flags[mjVIS_TRANSPARENT] = 1;
  }
  inputs.vis_alpha = model->vis.map.alpha;
  inputs.numstacks = model->vis.quality.numstacks;
  inputs.numslices = model->vis.quality.numslices;
  inputs.numquads = model->vis.quality.numquads;
  inputs.offsets.assign(offsets.begin(), offsets.end());
  inputs.states.assign(batch->states,
                       batch->states + static_cast<size_t>(batch->nsim) * state_size);
  PackSupportedFields(*batch, &inputs.fields);
  if (last_batch_.has_value() && *last_batch_ == inputs) {
    if (label_camera && inputs.others_decorated && inputs.options.label != mjLABEL_NONE) {
      for (const Sim& sim : sims_) {
        if (sim.decorations) {
          sim.decorations->ProjectLabels(*label_camera, viewport, draw_text_at_fn_);
        }
      }
    }
    return;
  }

  const mjvOption hidden = AllHiddenOptions();

  // A failed sim (its last call raised, so its row is stale) is ghosted.
  mjvOption failed = inputs.options;
  failed.flags[mjVIS_TRANSPARENT] = 1;

  float primary_offset[3] = {0.0f, 0.0f, 0.0f};
  if (primary_options != nullptr) {
    std::copy_n(primary_options->offset, 3, primary_offset);
  }

  // The model's own fields are put back afterwards when it is not a row.
  if (!has_active) {
    SaveBatchedModelFields(model, batch->model_fields, &own_fields_);
  }

  for (int i = 0; i < batch->nsim; ++i) {
    Sim& sim = sims_[i];
    if (i == batch->active_sim) {
      if (sim.renderables) {
        sim.renderables->SetOptions(hidden);
      }
      sim.decorations.reset();
      continue;
    }

    // Build the renderables with this sim's shape/group fields in the model.
    const bool shape_changed =
        ApplyBatchedModelFields(model, batch->model_fields, i, &sim.shape_row);
    if (!sim.renderables || shape_changed) {
      sim.renderables.reset();
      sim.renderables = std::make_unique<ModelRenderables>(scene_, &model_resources_);
    }

    mj_setState(model, scratch_data_.get(), batch->states + i * state_size, batch->state_sig);
    FwdKinematicsAll(model, scratch_data_.get());

    const bool has_failed = !inputs.status.empty() && inputs.status[i] != 0;
    mjvOption sim_options = has_failed ? failed : inputs.options;
    const float* sim_offset = offsets.data() + 3 * i;
    const bool superimposed = OffsetsEqual(sim_offset, primary_offset);
    if (superimposed) {
      // Hide static geometry when superimposed with the primary simulation so
      // duplicate static objects do not z-fight.
      sim_options.flags[mjVIS_STATIC] = 0;
    }
    std::copy_n(sim_offset, 3, sim_options.offset);
    sim.renderables->SetOptions(sim_options);
    if (!superimposed) {
      // Keep finite static objects visible on offset cells, and exclude only
      // infinite floor planes that would overlap across cells.
      RemoveInfinitePlanes(scene_, model, sim.renderables.get());
    }
    sim.renderables->Update(scratch_data_.get());

    if (batch->others_decorated) {
      if (!sim.decorations) {
        sim.decorations = std::make_unique<ModelDecorations>(ctx_, scene_, model);
      }
      sim.decorations->Update(scratch_data_.get(), &sim_options,
                              /*perturb=*/nullptr, camera, viewport);
      if (label_camera) {
        sim.decorations->ProjectLabels(*label_camera, viewport, draw_text_at_fn_);
      }
    } else {
      sim.decorations.reset();
    }
  }

  // Leave the model holding the active simulation's fields, or its own.
  if (has_active) {
    ApplyBatchedModelFields(model, batch->model_fields, batch->active_sim);
  } else if (!RestoreBatchedModelFields(model, batch->model_fields, own_fields_)) {
    mju_error("BatchedModelScene::Sync failed to restore model fields.");
  }

  last_batch_ = std::move(inputs);
}

}  // namespace mujoco::studio
