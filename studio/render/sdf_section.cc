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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/mesh_util.h"
#include "render/filament/support/mjrf_ptr.h"

namespace mujoco::studio {
namespace {

constexpr double kExteriorMarginFraction = 0.05;

// Turbo colormap polynomial approximation (x in [0, 1]).
// Adapted from https://gist.github.com/mikhailov-work/0d177465a8151eb6ede1768d51d476c7
void TurboColormap(float x, uint8_t rgb[3]) {
  static constexpr float kRedVec4[4] = {0.13572138f, 4.61539260f, -42.66032258f, 132.13108234f};
  static constexpr float kGreenVec4[4] = {0.09140261f, 2.19418839f, 4.84296658f, -14.18503333f};
  static constexpr float kBlueVec4[4] = {0.10667330f, 12.64194608f, -60.58204836f, 110.36276771f};
  static constexpr float kRedVec2[2] = {-152.94239396f, 59.28637943f};
  static constexpr float kGreenVec2[2] = {4.27729857f, 2.82956604f};
  static constexpr float kBlueVec2[2] = {-89.90310912f, 27.34824973f};

  x = std::clamp(x, 0.0f, 1.0f);
  const float x2 = x * x;
  const float x3 = x2 * x;
  const float x4 = x2 * x2;
  const float x5 = x4 * x;

  const float r = kRedVec4[0] + kRedVec4[1] * x + kRedVec4[2] * x2 + kRedVec4[3] * x3 +
                  kRedVec2[0] * x4 + kRedVec2[1] * x5;
  const float g = kGreenVec4[0] + kGreenVec4[1] * x + kGreenVec4[2] * x2 + kGreenVec4[3] * x3 +
                  kGreenVec2[0] * x4 + kGreenVec2[1] * x5;
  const float b = kBlueVec4[0] + kBlueVec4[1] * x + kBlueVec4[2] * x2 + kBlueVec4[3] * x3 +
                  kBlueVec2[0] * x4 + kBlueVec2[1] * x5;

  rgb[0] = static_cast<uint8_t>(std::clamp(r, 0.0f, 1.0f) * 255.0f + 0.5f);
  rgb[1] = static_cast<uint8_t>(std::clamp(g, 0.0f, 1.0f) * 255.0f + 0.5f);
  rgb[2] = static_cast<uint8_t>(std::clamp(b, 0.0f, 1.0f) * 255.0f + 0.5f);
}

bool IsGeomVisible(const mjModel* model, int geom_id, const mjvOption* vis_options) {
  if (!vis_options) {
    return true;
  }
  const int group = model->geom_group[geom_id];
  if (group >= 0 && group < mjNGROUP && !vis_options->geomgroup[group]) {
    return false;
  }
  if (!vis_options->flags[mjVIS_STATIC] && model->body_weldid[model->geom_bodyid[geom_id]] == 0) {
    return false;
  }
  return true;
}

bool GeomHasSdf(const mjModel* model, int geom_id) {
  if (!model || geom_id < 0 || geom_id >= model->ngeom) {
    return false;
  }
  const int type = model->geom_type[geom_id];
  if (type == mjGEOM_SDF) {
    if (model->geom_plugin[geom_id] >= 0) {
      return true;
    }
    const int mesh_id = model->geom_dataid[geom_id];
    return mesh_id >= 0 && model->mesh_octadr[mesh_id] >= 0;
  }
  if (type == mjGEOM_MESH) {
    const int mesh_id = model->geom_dataid[geom_id];
    return mesh_id >= 0 && model->mesh_octadr[mesh_id] >= 0;
  }
  return false;
}

}  // namespace

SdfSection::SdfSection(mjrfContext* ctx, mjrfScene* scene, const mjModel* model)
    : ctx_(ctx), scene_(scene), model_(model) {}

void SdfSection::EnsureInitialized() {
  if (initialized_ || !ctx_ || !scene_ || !model_) {
    return;
  }
  initialized_ = true;

  std::vector<int> sdf_geoms;
  for (int g = 0; g < model_->ngeom; ++g) {
    if (GeomHasSdf(model_, g)) {
      sdf_geoms.push_back(g);
    }
  }
  if (sdf_geoms.empty()) {
    return;
  }

  quad_mesh_ = CreateDoubleSidedQuad(ctx_, kResolution);
  if (!quad_mesh_) {
    return;
  }

  mjrfTextureConfig tex_cfg;
  mjrf_defaultTextureConfig(&tex_cfg);
  tex_cfg.width = kResolution;
  tex_cfg.height = kResolution;
  tex_cfg.format = mjPIXEL_FORMAT_RGB8;
  tex_cfg.color_space = mjCOLORSPACE_SRGB;
  tex_cfg.sampler_type = mjTEXTURE_2D;

  mjrfRenderableParams params;
  mjrf_defaultRenderableParams(&params);
  params.cast_shadow = false;
  params.receive_shadow = false;
  params.blend_order = 1;

  slices_.reserve(sdf_geoms.size());
  for (int g : sdf_geoms) {
    Slice slice;
    slice.geom_id = g;
    slice.texture = CreateTexture(ctx_, tex_cfg);
    slice.renderable = CreateRenderable(ctx_, params);
    if (!slice.texture || !slice.renderable) {
      continue;
    }
    mjrf_setRenderableMesh(slice.renderable.get(), quad_mesh_.get(), 0, 0);

    mjrfMaterial mat;
    mjrf_defaultMaterial(&mat);
    mat.color[0] = 1.0f;
    mat.color[1] = 1.0f;
    mat.color[2] = 1.0f;
    mat.color[3] = 1.0f;
    mat.specular = 0.0f;
    mat.glossiness = 0.0f;
    mat.emissive = 0.0f;
    mat.color_texture = slice.texture.get();
    mjrf_setRenderableMaterial(slice.renderable.get(), &mat);

    slices_.push_back(std::move(slice));
  }
}

void SdfSection::UploadSliceTexture(Slice& slice, const mjData* data, int axis, float position) {
  const int g = slice.geom_id;
  const mjtNum* aabb = model_->geom_aabb + 6 * g;
  const double center[3] = {aabb[0], aabb[1], aabb[2]};
  const double half[3] = {aabb[3], aabb[4], aabb[5]};

  const double max_half = std::max({half[0], half[1], half[2], 1e-6});
  const double pad = kExteriorMarginFraction * max_half;

  // Cyclic right-handed basis (u, v, w) in geom local frame.
  const int w = std::clamp(axis, 0, 2);
  const int u = (w + 1) % 3;
  const int v = (w + 2) % 3;

  const double t = std::clamp<double>(position, 0.0, 1.0);
  const double ext_u = half[u] + pad;
  const double ext_v = half[v] + pad;

  slice.local_center[u] = static_cast<mjtNum>(center[u]);
  slice.local_center[v] = static_cast<mjtNum>(center[v]);
  slice.local_center[w] = static_cast<mjtNum>(center[w] + (2.0 * t - 1.0) * half[w]);

  slice.size[0] = static_cast<float>(ext_u);
  slice.size[1] = static_cast<float>(ext_v);
  slice.size[2] = 1.0f;

  // Local rotation matrix whose columns are e_u, e_v, e_w.
  for (int i = 0; i < 9; ++i) {
    slice.local_rot[i] = static_cast<mjtNum>(0);
  }
  slice.local_rot[3 * u + 0] = static_cast<mjtNum>(1);
  slice.local_rot[3 * v + 1] = static_cast<mjtNum>(1);
  slice.local_rot[3 * w + 2] = static_cast<mjtNum>(1);

  // Set up mjSDF query for either plugin SDF or mesh octree SDF.
  mjtGeom geom_type = static_cast<mjtGeom>(model_->geom_type[g]);
  const mjpPlugin* plugin = nullptr;
  int sdf_id = -1;
  if (geom_type == mjGEOM_SDF && model_->geom_plugin[g] >= 0) {
    const int instance = model_->geom_plugin[g];
    plugin = mjp_getPluginAtSlot(model_->plugin[instance]);
    sdf_id = instance;
  } else {
    sdf_id = model_->geom_dataid[g];
  }

  mjSDF sdf;
  sdf.id = &sdf_id;
  sdf.type = mjSDFTYPE_SINGLE;
  sdf.plugin = &plugin;
  sdf.geomtype = &geom_type;

  // Plugin SDFs evaluate in the original mesh frame if a mesh transform exists.
  const int mesh_id = model_->geom_dataid[g];
  const bool apply_mesh_frame = (plugin != nullptr && mesh_id >= 0);
  mjtNum mesh_mat[9];
  const mjtNum* mesh_pos = nullptr;
  if (apply_mesh_frame) {
    mju_quat2Mat(mesh_mat, model_->mesh_quat + 4 * mesh_id);
    mesh_pos = model_->mesh_pos + 3 * mesh_id;
  }

  const mjtSize num_texels = static_cast<mjtSize>(kResolution) * kResolution;
  std::vector<float> dists(num_texels);
  float min_dist = std::numeric_limits<float>::infinity();
  float max_dist = -std::numeric_limits<float>::infinity();
  const double step = 2.0 / static_cast<double>(kResolution - 1);

  for (int row = 0; row < kResolution; ++row) {
    const double sv = -1.0 + step * row;
    for (int col = 0; col < kResolution; ++col) {
      const double su = -1.0 + step * col;
      mjtNum p[3];
      p[u] = slice.local_center[u] + su * ext_u;
      p[v] = slice.local_center[v] + sv * ext_v;
      p[w] = slice.local_center[w];

      if (apply_mesh_frame) {
        mjtNum q[3];
        mju_mulMatVec3(q, mesh_mat, p);
        mju_addTo3(q, mesh_pos);
        mju_copy3(p, q);
      }

      const float dist = static_cast<float>(mjc_distance(model_, data, &sdf, p));
      dists[row * kResolution + col] = dist;
      min_dist = std::min(min_dist, dist);
      max_dist = std::max(max_dist, dist);
    }
  }

  const mjtSize num_bytes = num_texels * 3;
  uint8_t* pixels = new uint8_t[num_bytes];
  const float range = max_dist - min_dist;
  const float inv_range = range > 1e-6f ? 1.0f / range : 0.0f;
  for (mjtSize i = 0; i < num_texels; ++i) {
    const float t = inv_range > 0.0f ? (dists[i] - min_dist) * inv_range : 0.5f;
    TurboColormap(t, pixels + 3 * i);
  }

  mjrfTextureData tex_data;
  mjrf_defaultTextureData(&tex_data);
  tex_data.bytes = pixels;
  tex_data.num_bytes = num_bytes;
  tex_data.release = [](void* ptr) { delete[] static_cast<uint8_t*>(ptr); };
  tex_data.user_data = pixels;
  mjrf_uploadTexture(slice.texture.get(), &tex_data);
  ++upload_count_;
}

void SdfSection::SetSliceVisible(Slice& slice, bool visible) {
  if (visible == slice.in_scene) {
    return;
  }
  if (visible) {
    mjrf_addSceneRenderable(scene_, slice.renderable.get());
  } else {
    mjrf_removeSceneRenderable(scene_, slice.renderable.get());
  }
  slice.in_scene = visible;
}

void SdfSection::HideAll() {
  for (Slice& slice : slices_) {
    SetSliceVisible(slice, false);
  }
}

void SdfSection::Update(const mjData* data, const mjvOption* vis_options) {
  if (!data || !model_ || !vis_options || !vis_options->flags[mjVIS_SDF]) {
    HideAll();
    return;
  }

  EnsureInitialized();
  if (slices_.empty()) {
    return;
  }

  const int axis = std::clamp(vis_options->sdf_axis, 0, 2);
  const float raw_position =
      std::isfinite(vis_options->sdf_position) ? vis_options->sdf_position : 0.5f;
  const float raw_opacity =
      std::isfinite(vis_options->sdf_opacity) ? vis_options->sdf_opacity : 0.75f;
  const float position = std::clamp(raw_position, 0.0f, 1.0f);
  const float opacity = std::clamp(raw_opacity, 0.0f, 1.0f);

  const bool need_upload = axis != cached_axis_ || position != cached_position_;
  const bool need_material = opacity != cached_opacity_;

  for (Slice& slice : slices_) {
    if (need_upload) {
      UploadSliceTexture(slice, data, axis, position);
    }
    if (need_material) {
      mjrfMaterial mat;
      mjrf_getRenderableMaterial(slice.renderable.get(), &mat);
      mat.color[3] = opacity;
      mjrf_setRenderableMaterial(slice.renderable.get(), &mat);
    }

    const bool visible = IsGeomVisible(model_, slice.geom_id, vis_options);
    SetSliceVisible(slice, visible);
    if (!visible) {
      continue;
    }

    const mjtNum* gpos = data->geom_xpos + 3 * slice.geom_id;
    const mjtNum* gmat = data->geom_xmat + 9 * slice.geom_id;

    mjtNum world_offset[3];
    mju_mulMatVec3(world_offset, gmat, slice.local_center);
    const float pos[3] = {
        static_cast<float>(gpos[0] + world_offset[0]) + vis_options->offset[0],
        static_cast<float>(gpos[1] + world_offset[1]) + vis_options->offset[1],
        static_cast<float>(gpos[2] + world_offset[2]) + vis_options->offset[2],
    };

    mjtNum world_rot_d[9];
    mju_mulMatMat(world_rot_d, gmat, slice.local_rot, 3, 3, 3);
    float rot[9];
    for (int i = 0; i < 9; ++i) {
      rot[i] = static_cast<float>(world_rot_d[i]);
    }

    mjrf_setRenderablePose(slice.renderable.get(), pos, rot);
    mjrf_setRenderableSize(slice.renderable.get(), slice.size);
  }

  cached_axis_ = axis;
  cached_position_ = position;
  cached_opacity_ = opacity;
}

}  // namespace mujoco::studio
