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

#include "render/filament/core/renderable.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <numbers>
#include <span>
#include <utility>

#include <filament/Box.h>
#include <filament/Engine.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/RenderableManager.h>
#include <filament/Scene.h>
#include <filament/TransformManager.h>
#include <math/TMatHelpers.h>
#include <math/TVecHelpers.h>
#include <math/mat3.h>
#include <math/mat4.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/EntityManager.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "engine/engine_vis_visualize.h"
#include "render/filament/core/builtins.h"
#include "render/filament/core/material_manager.h"
#include "render/filament/core/mesh.h"
#include "render/filament/core/reflection_manager.h"
#include "render/filament/support/filament_util.h"

namespace mujoco {

using filament::math::float2;
using filament::math::float3;
using filament::math::float4;
using filament::math::mat3f;
using filament::math::mat4f;

// An arbitrary scale factor for arrows.
static constexpr float kArrowScale = 1.f / 6.f;
static constexpr float kArrowHeadSize = 1.75f;

// Planes are either squares or disks. A plane Renderable will store both meshes
// as separate parts, but only one should be visible at a time.
static constexpr std::uint8_t kHideDiskPlane = 0x02;
static constexpr std::uint8_t kHideSquarePlane = 0x01;

namespace {

// Polygon offset pushing filled triangles slightly away from wireframe overlay
// lines (Filament negates arguments internally for reversed Z).
constexpr float kWireframePolygonOffsetSlope = 1.5f;
constexpr float kWireframePolygonOffsetConstant = 2.0f;

std::pair<int, int> ResolveWireframeRange(const Mesh& mesh, int elem_offset,
                                          int elem_count) {
  auto range = mesh.GetWireframeRange(elem_offset, elem_count);
  if (range.second == 0 && elem_count > 0) {
    mju_warning(
        "Wireframe sub-range rendering is unsupported for meshes with "
        "custom wireframe indices.");
  }
  return range;
}

void ApplyBounds(filament::RenderableManager& rm,
                 filament::RenderableManager::Instance ri, const Mesh& mesh) {
  rm.setCulling(ri, mesh.HasBounds());
  if (mesh.HasBounds()) {
    rm.setAxisAlignedBoundingBox(ri, mesh.GetBounds());
  }
}

bool SupportsWireframeOverlay(mjtGeom geom_type, bool infinite_plane,
                              const mjrfMaterial& material) {
  // Skip decorations/UI, haze, invisible geoms, and infinite planes (whose
  // camera-centered horizon disk would draw sliding radial spokes).
  if (material.decor || material.haze_ratio >= 0 || infinite_plane ||
      material.color[3] <= 0.0f) {
    return false;
  }
  switch (geom_type) {
    case mjGEOM_PLANE:
    case mjGEOM_HFIELD:
    case mjGEOM_SPHERE:
    case mjGEOM_CAPSULE:
    case mjGEOM_ELLIPSOID:
    case mjGEOM_CYLINDER:
    case mjGEOM_CONE:
    case mjGEOM_BOX:
    case mjGEOM_MESH:
    case mjGEOM_SDF:
    case mjGEOM_TRIANGLE:
    case mjGEOM_DISC:
    case mjGEOM_FLEX:
    case mjGEOM_SKIN:
      return true;
    default:
      return false;
  }
}

mjrfMaterial MakeWireframeOverlayMaterial() {
  mjrfMaterial material;
  mjrf_defaultMaterial(&material);
  material.decor = true;
  // 0.65 matches Classic's 0.45 because Classic's GL_LINE draws shared edges
  // twice, whereas Filament deduplicates builtin and heightfield edges.
  material.color[0] = 0.05f;
  material.color[1] = 0.05f;
  material.color[2] = 0.08f;
  material.color[3] = 0.65f;
  material.depth_write = 0;
  material.depth_culling = 1;
  return material;
}

mjrfMaterial MakeWireframeDepthMaterial() {
  mjrfMaterial material;
  mjrf_defaultMaterial(&material);
  material.decor = true;
  // Alpha < 1 selects kDecorFade so Filament schedules the depth pre-pass in
  // Pass::BLENDED between translucent fills and wireframe overlay lines.
  material.color[0] = 0.0f;
  material.color[1] = 0.0f;
  material.color[2] = 0.0f;
  material.color[3] = 0.0f;
  material.color_write = 0;
  material.depth_write = 1;
  material.depth_culling = 1;
  material.polygon_offset[0] = kWireframePolygonOffsetSlope;
  material.polygon_offset[1] = kWireframePolygonOffsetConstant;
  return material;
}

utils::Entity CreateAuxiliaryEntity(
    filament::Engine* engine, filament::Scene* scene, utils::Entity parent,
    const Mesh& mesh, filament::RenderableManager::PrimitiveType primitive,
    filament::IndexBuffer* index_buffer, int offset, int count,
    std::uint16_t blend_order, std::uint8_t priority,
    std::uint8_t layer_mask) {
  utils::Entity entity = utils::EntityManager::get().create();
  if (entity.isNull()) {
    mju_error("Failed to create wireframe overlay entity.");
  }
  filament::RenderableManager::Builder builder(1);
  builder.geometry(0, primitive, mesh.GetFilamentVertexBuffer(), index_buffer,
                   offset, count);
  if (mesh.HasBounds()) {
    builder.boundingBox(mesh.GetBounds());
  } else {
    builder.culling(false);
  }
  builder.castShadows(false);
  builder.receiveShadows(false);
  builder.screenSpaceContactShadows(false);
  builder.lightChannel(0, false);
  builder.blendOrder(0, blend_order);
  builder.priority(priority);
  builder.layerMask(0xff, layer_mask);
  builder.build(*engine, entity);
  filament::TransformManager& tm = engine->getTransformManager();
  tm.setTransform(tm.getInstance(entity),
                  tm.getTransform(tm.getInstance(parent)));
  if (scene) {
    scene->addEntity(entity);
  }
  return entity;
}
}  // namespace

Renderable::Renderable(filament::Engine* engine,
                       const mjrfRenderableParams& params,
                       MaterialManager* material_mgr)
    : material_mgr_(material_mgr), params_(params) {
  mjrf_defaultMaterial(&material_);
  curr_state_.cast_shadow = params_.cast_shadow;
  curr_state_.receive_shadow = params_.receive_shadow;
}

Renderable::~Renderable() noexcept {
  if (remove_from_scene_fn_) {
    auto on_destroy = std::move(remove_from_scene_fn_);
    on_destroy(this);
  }
  ClearParts();
}

void Renderable::ClearParts() {
  filament::Engine* engine = GetEngine();
  utils::EntityManager& em = utils::EntityManager::get();
  for (Part& part : parts_) {
    DestroyWireframeEntities(part);
    if (assigned_scene_) {
      assigned_scene_->remove(part.entity);
    }
    engine->destroy(part.entity);
    em.destroy(part.entity);
  }
  parts_.clear();
  get_transform_fn_ = nullptr;
  infinite_plane_ = false;
  curr_state_ = DrawState{};
  curr_state_.cast_shadow = params_.cast_shadow;
  curr_state_.receive_shadow = params_.receive_shadow;
}

void Renderable::RebindPartMesh(Part& part, const Mesh* mesh, int elem_offset,
                                int elem_count) {
  filament::VertexBuffer* vertex_buffer = mesh->GetFilamentVertexBuffer();
  filament::IndexBuffer* index_buffer = mesh->GetFilamentIndexBuffer();
  part.mesh = mesh;
  part.elem_offset = elem_offset;
  part.elem_count = elem_count;

  filament::RenderableManager& rm = GetEngine()->getRenderableManager();
  auto ri = rm.getInstance(part.entity);
  rm.setGeometryAt(ri, 0, part.mesh->GetPrimitiveType(), vertex_buffer,
                   index_buffer, part.elem_offset, part.elem_count);
  ApplyBounds(rm, ri, *part.mesh);
  filament::IndexBuffer* wireframe_ib =
      (!part.wireframe_entity.isNull() ||
       !part.wireframe_depth_entity.isNull())
          ? part.mesh->GetWireframeIndexBuffer()
          : nullptr;
  if (!part.wireframe_entity.isNull()) {
    if (wireframe_ib) {
      auto [offset, count] = ResolveWireframeRange(
          *part.mesh, part.elem_offset, part.elem_count);
      auto wri = rm.getInstance(part.wireframe_entity);
      rm.setGeometryAt(wri, 0,
                       filament::RenderableManager::PrimitiveType::LINES,
                       vertex_buffer, wireframe_ib, offset, count);
      ApplyBounds(rm, wri, *part.mesh);
    } else {
      DestroyAuxiliaryEntity(part.wireframe_entity);
    }
  }
  if (!part.wireframe_depth_entity.isNull()) {
    if (wireframe_ib) {
      auto dri = rm.getInstance(part.wireframe_depth_entity);
      rm.setGeometryAt(dri, 0, part.mesh->GetPrimitiveType(), vertex_buffer,
                       index_buffer, part.elem_offset, part.elem_count);
      ApplyBounds(rm, dri, *part.mesh);
    } else {
      DestroyAuxiliaryEntity(part.wireframe_depth_entity);
    }
  }
}

void Renderable::SetMesh(const Mesh* mesh, int elem_offset, int elem_count) {
  if (mesh == nullptr) {
    mju_error("Cannot set mesh to nullptr.");
  }

  // We use MESH, even though it could be any mesh-like geom type, e.g.
  // heightfields, flex, skin, sdf, etc.
  geom_type_ = mjGEOM_MESH;

  filament::VertexBuffer* vertex_buffer = mesh->GetFilamentVertexBuffer();
  if (vertex_buffer == nullptr) {
    mju_error("Invalid (null) vertex buffer.");
  }
  filament::IndexBuffer* index_buffer = mesh->GetFilamentIndexBuffer();
  if (index_buffer == nullptr) {
    mju_error("Invalid (null) index buffer.");
  }

  if (elem_count == 0) {
    elem_count = index_buffer->getIndexCount() - elem_offset;
  }

  if (parts_.empty()) {
    Part& part = parts_.emplace_back();
    part.mesh = mesh;
    part.elem_offset = elem_offset;
    part.elem_count = elem_count;
    InitPartEntity(part);
  } else if (parts_.size() == 1) {
    RebindPartMesh(parts_[0], mesh, elem_offset, elem_count);
  } else {
    mju_error("Cannot set mesh for renderable with multiple parts.");
  }
  if (curr_state_.wireframe == WireframeMode::kExclusive ||
      curr_state_.wireframe == WireframeMode::kPending) {
    curr_state_.wireframe = WireframeMode::kDisabled;
  }
}

void Renderable::InitPartEntity(Part& part) {
  part.entity = utils::EntityManager::get().create();
  if (part.entity.isNull()) {
    mju_error("Failed to create entity.");
  }

  filament::VertexBuffer* vertex_buffer = part.mesh->GetFilamentVertexBuffer();
  filament::IndexBuffer* index_buffer = part.mesh->GetFilamentIndexBuffer();

  filament::RenderableManager::Builder builder(1);
  builder.geometry(0, part.mesh->GetPrimitiveType(), vertex_buffer,
                   index_buffer, part.elem_offset, part.elem_count);
  if (part.mesh->HasBounds()) {
    builder.boundingBox(part.mesh->GetBounds());
  } else {
    builder.culling(false);
  }
  builder.castShadows(curr_state_.cast_shadow);
  builder.receiveShadows(curr_state_.receive_shadow);
  builder.blendOrder(0, params_.blend_order);
  builder.priority(priority_);
  builder.screenSpaceContactShadows(true);
  if (layer_mask_ != 0 || curr_state_.hidden_parts != 0) {
    const int part_index = &part - parts_.data();
    builder.layerMask(0xff, GetPartLayerMask(part_index));
  }

  builder.build(*GetEngine(), part.entity);
  if (assigned_scene_) {
    assigned_scene_->addEntity(part.entity);
  }
}

void Renderable::SetTransform(const float3& position, const mat3f& rotation) {
  trs_.translation = position;
  trs_.rotation = rotation;
  UpdateTransform();
}

void Renderable::SetSize(const float3& size) {
  trs_.size = size;
  if (geom_type_ == mjGEOM_CONE && !parts_.empty()) {
    UpdateConeMesh();
  }
  UpdateTransform();
}

void Renderable::UpdateTransform() {
  if (parts_.empty()) {
    transform_ = trs_.ToTransform();
    return;
  }

  filament::TransformManager& tm = GetEngine()->getTransformManager();
  auto set_transform = [&tm](const Part& part, const mat4f& transform) {
    tm.setTransform(tm.getInstance(part.entity), transform);
    if (!part.wireframe_entity.isNull()) {
      tm.setTransform(tm.getInstance(part.wireframe_entity), transform);
    }
    if (!part.wireframe_depth_entity.isNull()) {
      tm.setTransform(tm.getInstance(part.wireframe_depth_entity), transform);
    }
  };
  infinite_plane_ =
      geom_type_ == mjGEOM_PLANE && (trs_.size[0] <= 0 || trs_.size[1] <= 0);
  if (infinite_plane_) {
    static constexpr float kInfiniteScale = 0.5f * mjMAXPLANEGRID;
    const mat4f scaling =
        mat4f::scaling(float3{kInfiniteScale, kInfiniteScale, 1.0f});
    const mat4f transform =
        filament::math::mat4f(trs_.rotation, trs_.translation) * scaling;
    for (Part& part : parts_) {
      set_transform(part, transform);
    }
  } else if (get_transform_fn_) {
    infinite_plane_ = false;
    for (int i = 0; i < parts_.size(); ++i) {
      const mat4f transform = get_transform_fn_(i, trs_);
      set_transform(parts_[i], transform);
    }
  } else {
    infinite_plane_ = false;
    const mat4f transform = trs_.ToTransform();
    for (Part& part : parts_) {
      set_transform(part, transform);
    }
  }
  transform_ = tm.getTransform(tm.getInstance(parts_[0].entity));
}

const mat4f& Renderable::GetTransform() const { return transform_; }

bool Renderable::IsBehindPlane(const filament::math::double4& plane) {
  if (parts_.empty()) {
    return false;
  }
  const filament::TransformManager& tm = GetEngine()->getTransformManager();
  const filament::math::double3 normal = plane.xyz;
  for (const Part& part : parts_) {
    if (!part.mesh || !part.mesh->HasBounds()) {
      return false;
    }
    // Support function of the part's oriented bounding box along the normal.
    const filament::Box box = part.mesh->GetBounds();
    const filament::math::mat4 xform(
        tm.getTransform(tm.getInstance(part.entity)));
    const filament::math::double3 center =
        (xform * filament::math::double4(box.center, 1.0)).xyz;
    double extent = 0.0;
    for (int i = 0; i < 3; ++i) {
      extent += std::abs(dot(xform[i].xyz, normal)) * box.halfExtent[i];
    }
    if (dot(normal, center) + plane.w + extent >= 0.0) {
      return false;
    }
  }
  return true;
}

void Renderable::SetPartTransform(int index, const mat4f& transform) {
  filament::TransformManager& tm = GetEngine()->getTransformManager();
  tm.setTransform(tm.getInstance(parts_[index].entity), transform);
  if (!parts_[index].wireframe_entity.isNull()) {
    tm.setTransform(tm.getInstance(parts_[index].wireframe_entity), transform);
  }
  if (!parts_[index].wireframe_depth_entity.isNull()) {
    tm.setTransform(tm.getInstance(parts_[index].wireframe_depth_entity),
                    transform);
  }
}

void Renderable::AppendMesh(const Mesh* mesh) {
  if (parts_.size() >= 8) {
    mju_error("Renderables support at most 8 parts.");
  }
  Part& part = parts_.emplace_back();
  part.mesh = Mesh::downcast(mesh);
  part.elem_offset = 0;
  part.elem_count = part.mesh->GetFilamentIndexBuffer()->getIndexCount();
  InitPartEntity(part);
}

void Renderable::AddToScene(filament::Scene* scene,
                            std::function<void(Renderable*)> on_destroy) {
  if (assigned_scene_) {
    if (assigned_scene_ != scene) {
      mju_error("Cannot add renderable to multiple scenes.");
    }
    // Entities are already added to the scene.
    return;
  }
  for (Part& part : parts_) {
    scene->addEntity(part.entity);
    if (!part.wireframe_entity.isNull()) {
      scene->addEntity(part.wireframe_entity);
    }
    if (!part.wireframe_depth_entity.isNull()) {
      scene->addEntity(part.wireframe_depth_entity);
    }
  }
  assigned_scene_ = scene;
  remove_from_scene_fn_ = std::move(on_destroy);
}

void Renderable::RemoveFromScene(filament::Scene* scene) {
  if (assigned_scene_ != scene) {
    mju_error("Attempting to remove renderable from wrong scene.");
  }
  SetMaterialInstance(0);
  SetWireframeMaterialInstance(0);
  SetWireframeDepthMaterialInstance(0);
  for (Part& part : parts_) {
    scene->remove(part.entity);
    if (!part.wireframe_entity.isNull()) {
      scene->remove(part.wireframe_entity);
    }
    if (!part.wireframe_depth_entity.isNull()) {
      scene->remove(part.wireframe_depth_entity);
    }
  }
  assigned_scene_ = nullptr;
  remove_from_scene_fn_ = nullptr;
}

void Renderable::UpdateMaterial(const mjrfMaterial& material) {
  uint8_t layer_mask = kLayerMask_Object;
  if (material.haze_ratio >= 0) {
    layer_mask = kLayerMask_Haze;
  } else if (material.decor) {
    layer_mask = kLayerMask_Decor;
  }
  if (material.selected) {
    layer_mask |= kLayerMask_Outline;
  }
  SetLayerMask(layer_mask);
  material_ = material;
}

const mjrfMaterial& Renderable::GetMaterial() const { return material_; }

void Renderable::Prepare(std::span<const mjrfRenderRequest*> requests,
                         ReflectionManager* reflection_mgr) {
  const bool scene_has_skybox =
      assigned_scene_ && assigned_scene_->getSkybox() != nullptr;
  // Ensure the renderable has no material instances set from the previous
  // frame. This will allow us to recycle material instances if needed.
  SetMaterialInstance(0);
  SetWireframeMaterialInstance(0);
  SetWireframeDepthMaterialInstance(0);
  // We assume BindMaterialInstance will be called with the same requests in
  // the same order. As such, we'll just store the draw state in a deque rather
  // than trying to perform any kind of matching with the requests.
  draw_queue_.clear();
  bool need_wireframe_entities = false;
  bool need_wireframe_depth_entities = false;
  std::uint8_t last_wireframe_priority = curr_state_.wireframe_priority;
  std::uint8_t last_wireframe_depth_priority =
      curr_state_.wireframe_depth_priority;

  for (const mjrfRenderRequest* request : requests) {
    mjrfMaterial material = material_;
    // Selected materials are handled in a separate pass, so clear the value
    // here to take advantage of shared materials.
    material.selected = false;

    if (material.haze_ratio >= 0.0f) {
      material.haze_ratio =
          std::clamp(request->render_opts.haze.ratio, 0.0f, 1.0f);
      material.color[0] = request->render_opts.haze.color[0];
      material.color[1] = request->render_opts.haze.color[1];
      material.color[2] = request->render_opts.haze.color[2];
      material.color[3] = request->render_opts.haze.color[3];
    }

    const bool is_exclusive = IsExclusiveWireframe(*request);
    DrawState draw_state;
    draw_state.cast_shadow = material.decor ? false : params_.cast_shadow;
    draw_state.receive_shadow = material.decor ? false : params_.receive_shadow;
    draw_state.wireframe = is_exclusive ? WireframeMode::kExclusive
                                        : WireframeMode::kDisabled;

    if (request->draw_mode == mjDRAW_MODE_SEGMENTATION_BY_COLOR) {
      constexpr double phi1 = 1.61803398874989484820;  // Cached Phi(1).
      constexpr double coef1 = 1.0 / phi1;
      const double index = static_cast<double>(material.segmentation_id);
      const double sample = std::fmod(0.5 + coef1 * index, 1.0);
      material.segmentation_id = 0x01000000 * sample;
    } else if (request->draw_mode != mjDRAW_MODE_SEGMENTATION_BY_ID) {
      // Clear out the segmentation color in order to take advantage of shared
      // materials.
      material.segmentation_id = 0;
    }

    if (request->draw_mode == mjDRAW_MODE_ISLANDS &&
        material.sleep_state != mjS_STATIC) {
      float hue = 1.0f;
      float saturation = 0.0f;
      float value = 0.7f;
      if (material.island_id >= 0) {
        const double h = static_cast<double>(material.island_id) + 1.0;
        hue = mju_Halton(h, 7);
        saturation = 0.5 + 0.5 * mju_Halton(h, 3);
        value = 0.6 + 0.4 * mju_Halton(h, 5);
      }
      if (material.sleep_state == mjS_ASLEEP) {
        value *= 0.6;
        saturation *= 0.7;
      }
      mjv_hsv2rgb(material.color, hue, saturation, value);
      material.color[3] = 1;

      // Remove textures so they don't interfere with the island color.
      material.color_texture = nullptr;
      material.metallic_texture = nullptr;
      material.roughness_texture = nullptr;
      material.occlusion_texture = nullptr;
      material.orm_texture = nullptr;
    }

    if (request->draw_mode == mjDRAW_MODE_DEFAULT_NO_TEXTURES ||
        !request->render_opts.material.enable_textures) {
      material.color_texture = nullptr;
      material.metallic_texture = nullptr;
      material.roughness_texture = nullptr;
      material.occlusion_texture = nullptr;
      material.orm_texture = nullptr;
    }

    if (geom_type_ == mjGEOM_PLANE) {
      const float3 camera_pos = ReadFloat3(request->camera.pos);
      const float3 plane_normal = normalize(trs_.rotation[2]);
      const float elevation = dot(camera_pos - trs_.translation, plane_normal);
      if (elevation < 0.0f) {
        material.color[3] *= 0.3f;
        draw_state.receive_shadow = false;
      }

      // By default, assume we want a square plane.
      draw_state.hidden_parts = kHideDiskPlane;

      if (infinite_plane_) {
        // When rendered with a skybox, infinite planes are drawn as a horizon
        // disk centered beneath the camera; otherwise they draw the base square
        // centered at trs_.translation.
        const bool use_horizon_disk = scene_has_skybox && ShowsSkybox(*request);
        if (use_horizon_disk) {
          draw_state.hidden_parts = kHideSquarePlane;
        }
        if (material.color_texture) {
          static constexpr float kBasePlaneScale = 0.5f * mjMAXPLANEGRID;
          const float3 plane_center =
              use_horizon_disk ? camera_pos - elevation * plane_normal
                               : trs_.translation;
          const float plane_scale =
              use_horizon_disk ? kHorizonFarRatio * request->camera.frustum_far
                               : kBasePlaneScale;
          // DiskBuilder uses v = 0.5 + 0.5*y whereas PlaneBuilder uses
          // v = 0.5 - 0.5*y; flip V on the disk so world-space UVs match.
          const float v_sign = use_horizon_disk ? -1.0f : 1.0f;
          const double tex_repeat_x = material.uv_scale[0];
          const double tex_repeat_y = material.uv_scale[1];
          const double cx = dot(plane_center, trs_.rotation[0]);
          const double cy = dot(plane_center, trs_.rotation[1]);
          double offset_x =
              (0.5 * cx - 0.5 * plane_scale) * tex_repeat_x - 0.5;
          double offset_y =
              (-0.5 * cy - 0.5 * v_sign * plane_scale) * tex_repeat_y - 0.5;
          if (!material.decor) {
            offset_x = std::fmod(offset_x, 1.0);
            offset_y = std::fmod(offset_y, 1.0);
          }
          material.uv_scale[0] =
              static_cast<float>(plane_scale * tex_repeat_x);
          material.uv_scale[1] =
              static_cast<float>(v_sign * plane_scale * tex_repeat_y);
          material.uv_offset[0] = static_cast<float>(offset_x);
          material.uv_offset[1] = static_cast<float>(offset_y);
        }
      }
    }

    if (geom_type_ == mjGEOM_CONE) {
      // Hide the end disk at the apex of a cone.
      draw_state.hidden_parts = (trs_.size.y <= 0 ? 0x02 : 0) |
                                (trs_.size.x <= 0 ? 0x04 : 0);
    }

    const Mesh* mesh = !parts_.empty() ? parts_[0].mesh : nullptr;
    const auto draw_mode = static_cast<mjrDrawMode>(request->draw_mode);
    const bool show_overlay = ShowsWireframeOverlay(*request);
    if (show_overlay && !material.decor && material.haze_ratio < 0) {
      // Bias all non-decor, non-haze surfaces (not just
      // SupportsWireframeOverlay) so infinite planes do not z-fight with
      // coplanar wireframe edges on them.
      material.polygon_offset[0] = kWireframePolygonOffsetSlope;
      material.polygon_offset[1] = kWireframePolygonOffsetConstant;
    }
    const bool reflective =
        request->draw_mode == mjDRAW_MODE_DEFAULT && !is_exclusive &&
        request->render_opts.reflection.enable &&
        (geom_type_ == mjGEOM_PLANE || geom_type_ == mjGEOM_BOX) &&
        material.reflectance > 0.0;
    if (reflective) {
      // The mirror plane normal is the geom's local +Z (transform_[2], whose
      // scale carries the geom size -- normalize it). The reflect shader uses
      // it to apply the reflection only on the front face, so box mirrors don't
      // show the reflection on their back/side faces. The shader gates on
      // getWorldGeometricNormalVector(), which is expressed in filament's Y-up
      // frame, so rotate this normal out of mujoco's Z-up frame to match
      const float3 refl_normal =
          geom_type_ == mjGEOM_PLANE
              ? float3(0.0f, 0.0f, 0.0f)
              : ToFilamentFrame(normalize(transform_[2].xyz));
      reflection_mgr->Register(this, mesh, material, geom_type_, refl_normal,
                               request);
    }

    // Bind the non-reflective material by default so secondary reflection
    // bounces are suppressed during reflection passes. Geoms that are not
    // registered mirrors have no reflection texture, and the reflect shaders
    // would darken them by the Fresnel weight.
    material.reflectance = 0.0f;

    const auto rgb_color_type = static_cast<mjrColorSpace>(
        request->render_opts.material.rgb_color_type);
    draw_state.material_key = material_mgr_->PrepareMaterialInstance(
        material, draw_mode, geom_type_, mesh, rgb_color_type);

    draw_state.wireframe_priority = last_wireframe_priority;
    draw_state.wireframe_depth_priority = last_wireframe_depth_priority;
    if (show_overlay &&
        SupportsWireframeOverlay(geom_type_, infinite_plane_, material)) {
      draw_state.wireframe = WireframeMode::kOverlay;
      need_wireframe_entities = true;
      draw_state.wireframe_material_key =
          material_mgr_->PrepareMaterialInstance(
              MakeWireframeOverlayMaterial(), mjDRAW_MODE_DEFAULT, mjGEOM_NONE,
              /*mesh=*/nullptr, mjCOLORSPACE_SRGB);
      const filament::MaterialInstance* mat_instance =
          material_mgr_->GetInstance(draw_state.material_key);
      const auto blending = mat_instance
                                ? mat_instance->getMaterial()->getBlendingMode()
                                : filament::Material::BlendingMode::OPAQUE;
      const bool is_transparent =
          blending != filament::Material::BlendingMode::OPAQUE &&
          blending != filament::Material::BlendingMode::MASKED;
      if (is_transparent) {
        need_wireframe_depth_entities = true;
        draw_state.wireframe_depth = true;
        const mjtGeom depth_geom =
            (geom_type_ == mjGEOM_PLANE || geom_type_ == mjGEOM_TRIANGLE)
                ? mjGEOM_PLANE
                : mjGEOM_NONE;
        draw_state.wireframe_depth_material_key =
            material_mgr_->PrepareMaterialInstance(
                MakeWireframeDepthMaterial(), mjDRAW_MODE_DEFAULT, depth_geom,
                /*mesh=*/nullptr, mjCOLORSPACE_SRGB);
        // In Pass::BLENDED, keep translucent shaded fills at priority_ so back-
        // to-front color blending is preserved, then write biased front-face
        // depth at priority_ + 1 before drawing translucent wireframe lines at
        // priority_ + 2 so only front-facing edges pass the depth test.
        draw_state.wireframe_depth_priority =
            static_cast<std::uint8_t>(std::min<int>(priority_ + 1, 7));
        draw_state.wireframe_priority =
            static_cast<std::uint8_t>(std::min<int>(priority_ + 2, 7));
        last_wireframe_depth_priority = draw_state.wireframe_depth_priority;
      } else {
        // Draw opaque overlays before translucent geoms so translucent surfaces
        // tint edges behind them.
        draw_state.wireframe_depth = false;
        draw_state.wireframe_priority = priority_ > 0 ? priority_ - 1 : 0;
      }
      last_wireframe_priority = draw_state.wireframe_priority;
    }
    draw_queue_.push_back(draw_state);
  }

  if (need_wireframe_entities) {
    EnsureWireframeEntities();
  }
  if (need_wireframe_depth_entities) {
    EnsureWireframeDepthEntities();
  }
}

void Renderable::BindMaterialInstance(const mjrfRenderRequest& request) {
  if (draw_queue_.empty()) {
    mju_error("No material instances to bind.");
  }

  const DrawState& state = draw_queue_.front();
  // Each setter updates curr_state_; SetWireframe may set kPending.
  SetHiddenParts(state.hidden_parts);
  ApplyCastShadows(state.cast_shadow);
  ApplyReceiveShadows(state.receive_shadow);
  SetWireframe(state.wireframe, state.wireframe_depth, state.wireframe_priority,
               state.wireframe_depth_priority);
  SetMaterialInstance(state.material_key);
  SetWireframeMaterialInstance(state.wireframe_material_key);
  SetWireframeDepthMaterialInstance(state.wireframe_depth_material_key);
  draw_queue_.pop_front();
}

void Renderable::SetMaterialInstance(MaterialManager::MaterialKey key) {
  if (key != curr_state_.material_key) {
    curr_state_.material_key = key;
    const filament::MaterialInstance* instance =
        material_mgr_->GetInstance(key);
    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      filament::RenderableManager::Instance ri = rm.getInstance(part.entity);
      rm.setMaterialInstanceAt(ri, 0, instance);
    }
  }
}

void Renderable::SetWireframeMaterialInstance(
    MaterialManager::MaterialKey key) {
  if (key != curr_state_.wireframe_material_key) {
    curr_state_.wireframe_material_key = key;
    const filament::MaterialInstance* instance =
        material_mgr_->GetInstance(key);
    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      if (!part.wireframe_entity.isNull()) {
        rm.setMaterialInstanceAt(rm.getInstance(part.wireframe_entity), 0,
                                 instance);
      }
    }
  }
}

void Renderable::SetWireframeDepthMaterialInstance(
    MaterialManager::MaterialKey key) {
  if (key != curr_state_.wireframe_depth_material_key) {
    curr_state_.wireframe_depth_material_key = key;
    const filament::MaterialInstance* instance =
        material_mgr_->GetInstance(key);
    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      if (!part.wireframe_depth_entity.isNull()) {
        rm.setMaterialInstanceAt(rm.getInstance(part.wireframe_depth_entity), 0,
                                 instance);
      }
    }
  }
}

std::uint8_t Renderable::SetLayerMask(std::uint8_t mask) {
  std::uint8_t prev = layer_mask_;
  if (mask != layer_mask_) {
    layer_mask_ = mask;
    UpdatePartLayerMasks();
  }
  return prev;
}

std::uint8_t Renderable::GetPartLayerMask(int index) const {
  return (curr_state_.hidden_parts >> index) & 1 ? 0 : layer_mask_;
}

std::uint8_t Renderable::GetWireframePartLayerMask(int index) const {
  if (curr_state_.wireframe != WireframeMode::kOverlay ||
      ((curr_state_.hidden_parts >> index) & 1) ||
      !(layer_mask_ & kLayerMask_Object)) {
    return 0;
  }
  return kLayerMask_WireframeOverlay;
}

std::uint8_t Renderable::GetWireframeDepthPartLayerMask(int index) const {
  return curr_state_.wireframe_depth ? GetWireframePartLayerMask(index) : 0;
}

void Renderable::UpdatePartLayerMasks() {
  filament::RenderableManager& rm = GetEngine()->getRenderableManager();
  for (int i = 0; i < parts_.size(); ++i) {
    rm.setLayerMask(rm.getInstance(parts_[i].entity), 0xff,
                    GetPartLayerMask(i));
    if (!parts_[i].wireframe_entity.isNull()) {
      rm.setLayerMask(rm.getInstance(parts_[i].wireframe_entity), 0xff,
                      GetWireframePartLayerMask(i));
    }
    if (!parts_[i].wireframe_depth_entity.isNull()) {
      rm.setLayerMask(rm.getInstance(parts_[i].wireframe_depth_entity), 0xff,
                      GetWireframeDepthPartLayerMask(i));
    }
  }
}

void Renderable::SetHiddenParts(std::uint8_t hidden_parts) {
  if (hidden_parts != curr_state_.hidden_parts) {
    curr_state_.hidden_parts = hidden_parts;
    UpdatePartLayerMasks();
  }
}

std::uint16_t Renderable::SetBlendOrder(std::uint16_t blend_order) {
  std::uint16_t prev = params_.blend_order;
  if (blend_order != params_.blend_order) {
    params_.blend_order = blend_order;

    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      rm.setBlendOrderAt(rm.getInstance(part.entity), 0, params_.blend_order);
    }
  }
  return prev;
}

std::uint8_t Renderable::SetPriority(std::uint8_t priority) {
  std::uint8_t prev = priority_;
  if (priority != priority_) {
    priority_ = priority;

    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      rm.setPriority(rm.getInstance(part.entity), priority_);
    }
  }
  return prev;
}

void Renderable::SetCastShadows(bool cast_shadow) {
  params_.cast_shadow = cast_shadow;
}

void Renderable::SetReceiveShadows(bool receive_shadow) {
  params_.receive_shadow = receive_shadow;
}

void Renderable::ApplyCastShadows(bool cast_shadow) {
  if (curr_state_.cast_shadow != cast_shadow) {
    curr_state_.cast_shadow = cast_shadow;

    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      rm.setCastShadows(rm.getInstance(part.entity), curr_state_.cast_shadow);
    }
  }
}

void Renderable::ApplyReceiveShadows(bool receive_shadow) {
  if (curr_state_.receive_shadow != receive_shadow) {
    curr_state_.receive_shadow = receive_shadow;

    filament::RenderableManager& rm = GetEngine()->getRenderableManager();
    for (Part& part : parts_) {
      rm.setReceiveShadows(rm.getInstance(part.entity),
                           curr_state_.receive_shadow);
    }
  }
}

void Renderable::SetWireframe(WireframeMode mode, bool depth_pass,
                              std::uint8_t priority,
                              std::uint8_t depth_priority) {
  static constexpr auto kWireframeType =
      filament::RenderableManager::PrimitiveType::LINES;

  if (mode == WireframeMode::kPending) {
    mju_error("Cannot request WireframeMode::kPending.");
  }
  const WireframeMode prev = curr_state_.wireframe;
  const bool was_depth_active =
      (prev == WireframeMode::kOverlay && curr_state_.wireframe_depth);
  const bool is_depth_active = (mode == WireframeMode::kOverlay && depth_pass);
  const bool depth_mask_changed = (was_depth_active != is_depth_active);
  const bool priority_changed = (priority != curr_state_.wireframe_priority);
  const bool depth_priority_changed =
      (depth_priority != curr_state_.wireframe_depth_priority);
  if (mode == prev && !depth_mask_changed && !priority_changed &&
      !depth_priority_changed) {
    return;
  }
  const bool was_pending = (prev == WireframeMode::kPending);
  const bool was_exclusive =
      (prev == WireframeMode::kExclusive || was_pending);
  const bool is_exclusive = (mode == WireframeMode::kExclusive);
  const bool overlay_changed =
      ((prev == WireframeMode::kOverlay) != (mode == WireframeMode::kOverlay));
  curr_state_.wireframe = mode;
  curr_state_.wireframe_depth = is_depth_active;
  curr_state_.wireframe_priority = priority;
  curr_state_.wireframe_depth_priority = depth_priority;

  filament::RenderableManager& rm = GetEngine()->getRenderableManager();
  if (mode != prev && (was_exclusive || is_exclusive)) {
    for (Part& part : parts_) {
      filament::VertexBuffer* vertex_buffer =
          part.mesh->GetFilamentVertexBuffer();
      filament::IndexBuffer* wireframe_index_buffer =
          part.mesh->GetWireframeIndexBuffer();
      if (is_exclusive && wireframe_index_buffer) {
        // Triangle meshes have a dedicated line index buffer (either custom or
        // enumerating the three edges of each triangle).
        auto [offset, count] = ResolveWireframeRange(
            *part.mesh, part.elem_offset, part.elem_count);
        rm.setGeometryAt(rm.getInstance(part.entity), 0, kWireframeType,
                         vertex_buffer, wireframe_index_buffer, offset, count);
      } else if (!is_exclusive ||
                 part.mesh->GetPrimitiveType() == kWireframeType) {
        // Line meshes are drawn as-is in both modes.
        rm.setGeometryAt(rm.getInstance(part.entity), 0,
                         part.mesh->GetPrimitiveType(), vertex_buffer,
                         part.mesh->GetFilamentIndexBuffer(), part.elem_offset,
                         part.elem_count);
      } else {
        // Triangle mesh without a wireframe buffer yet: draw nothing rather
        // than reinterpreting triangle indices as lines, and retry once
        // uploaded. The buffer is never destroyed until ~Mesh, so binding
        // (0, 0) once on entering kPending avoids redundant calls.
        if (!was_pending) {
          rm.setGeometryAt(rm.getInstance(part.entity), 0, kWireframeType,
                           vertex_buffer, part.mesh->GetFilamentIndexBuffer(),
                           0, 0);
        }
        curr_state_.wireframe = WireframeMode::kPending;
      }
    }
  }

  if (overlay_changed || depth_mask_changed || priority_changed ||
      depth_priority_changed) {
    for (int i = 0; i < parts_.size(); ++i) {
      Part& part = parts_[i];
      if (!part.wireframe_entity.isNull()) {
        auto ri = rm.getInstance(part.wireframe_entity);
        if (overlay_changed) {
          rm.setLayerMask(ri, 0xff, GetWireframePartLayerMask(i));
        }
        if (priority_changed) {
          rm.setPriority(ri, priority);
        }
      }
      if (!part.wireframe_depth_entity.isNull()) {
        auto dri = rm.getInstance(part.wireframe_depth_entity);
        if (depth_mask_changed) {
          rm.setLayerMask(dri, 0xff, GetWireframeDepthPartLayerMask(i));
        }
        if (depth_priority_changed) {
          rm.setPriority(dri, depth_priority);
        }
      }
    }
  }
}

void Renderable::EnsureWireframeEntities() {
  filament::Engine* engine = GetEngine();
  for (int i = 0; i < parts_.size(); ++i) {
    Part& part = parts_[i];
    if (!part.wireframe_entity.isNull() || !part.mesh) {
      continue;
    }
    filament::IndexBuffer* wireframe_ib = part.mesh->GetWireframeIndexBuffer();
    if (!wireframe_ib) {
      continue;
    }
    auto [offset, count] =
        ResolveWireframeRange(*part.mesh, part.elem_offset, part.elem_count);
    // Blend order 1 breaks ties after wireframe_depth_entity (0) at priority 7.
    part.wireframe_entity = CreateAuxiliaryEntity(
        engine, assigned_scene_, part.entity, *part.mesh,
        filament::RenderableManager::PrimitiveType::LINES, wireframe_ib, offset,
        count, /*blend_order=*/1, curr_state_.wireframe_priority,
        GetWireframePartLayerMask(i));
  }
}

void Renderable::EnsureWireframeDepthEntities() {
  filament::Engine* engine = GetEngine();
  for (int i = 0; i < parts_.size(); ++i) {
    Part& part = parts_[i];
    if (!part.wireframe_depth_entity.isNull() || !part.mesh ||
        !part.mesh->GetWireframeIndexBuffer()) {
      continue;
    }
    part.wireframe_depth_entity = CreateAuxiliaryEntity(
        engine, assigned_scene_, part.entity, *part.mesh,
        part.mesh->GetPrimitiveType(), part.mesh->GetFilamentIndexBuffer(),
        part.elem_offset, part.elem_count, /*blend_order=*/0,
        curr_state_.wireframe_depth_priority, GetWireframeDepthPartLayerMask(i));
  }
}

void Renderable::DestroyAuxiliaryEntity(utils::Entity& entity) {
  if (entity.isNull()) {
    return;
  }
  if (assigned_scene_) {
    assigned_scene_->remove(entity);
  }
  GetEngine()->destroy(entity);
  utils::EntityManager::get().destroy(entity);
  entity = utils::Entity();
}

void Renderable::DestroyWireframeEntities(Part& part) {
  DestroyAuxiliaryEntity(part.wireframe_entity);
  DestroyAuxiliaryEntity(part.wireframe_depth_entity);
}

const Mesh* Renderable::GetConeMesh() const {
  Builtins* builtins = material_mgr_->GetObjectManager()->GetBuiltins();
  return builtins->Frustum(Builtins::Stacks{cone_nstack_},
                           Builtins::Slices{cone_nslice_}, trs_.size.x,
                           trs_.size.y);
}

void Renderable::UpdateConeMesh() {
  // The lateral surface of a cone depends on the ratio of its radii, so swap
  // in the matching mesh when the size changes it.
  const Mesh* mesh = GetConeMesh();
  Part& part = parts_[0];
  if (mesh != part.mesh) {
    RebindPartMesh(part, mesh, 0,
                   mesh->GetFilamentIndexBuffer()->getIndexCount());
    // The main entity now draws triangles: let the next SetWireframe rebind
    // the line geometry of an exclusive wireframe.
    if (curr_state_.wireframe == WireframeMode::kExclusive ||
        curr_state_.wireframe == WireframeMode::kPending) {
      curr_state_.wireframe = WireframeMode::kDisabled;
    }
  }
}

void Renderable::SetGeomMesh(mjtGeom type, int nstack, int nslice, int nquad) {
  ClearParts();

  Builtins::Quads num_quads{nquad};
  Builtins::Stacks num_stacks{nstack};
  Builtins::Slices num_slices{nslice};
  Builtins* builtins = material_mgr_->GetObjectManager()->GetBuiltins();

  geom_type_ = type;

  switch (type) {
    case mjGEOM_PLANE:
      AppendMesh(builtins->Plane(num_quads));
      AppendMesh(builtins->Disk(num_slices, num_quads));
      SetHiddenParts(kHideDiskPlane);
      break;
    case mjGEOM_SPHERE:
      AppendMesh(builtins->Sphere(num_stacks, num_slices));
      break;
    case mjGEOM_ELLIPSOID:
      AppendMesh(builtins->Sphere(num_stacks, num_slices));
      break;
    case mjGEOM_BOX:
      AppendMesh(builtins->Box(num_quads));
      break;
    case mjGEOM_CAPSULE:
      // Capsules are a tube with two domes at the ends.
      AppendMesh(builtins->Tube(num_stacks, num_slices));
      AppendMesh(builtins->DomeTop(num_stacks, num_slices));
      AppendMesh(builtins->DomeBottom(num_stacks, num_slices));

      get_transform_fn_ = [](int index, const Trs& trs) {
        // We apply an inverse scale to the domes to counteract the capsule's
        // overall scale so that the domes remain spherical in shape.
        const float xz_size = 0.5f * (trs.size.x + trs.size.y);
        if (index == 0) {
          return trs.ToTransform();
        } else if (index == 1) {
          // Move the first dome to the top of the capsule.
          mat4f top = mat4f(trs.rotation, trs.translation);
          top *= mat4f::translation(float3{0, 0, trs.size.z});
          top *= mat4f::scaling(float3{trs.size.x, trs.size.y, xz_size});
          return top;
        } else if (index == 2) {
          // Move the second dome to the bottom of the capsule and rotate it 180
          // degrees so that it's facing the right way.
          mat4f bottom = mat4f(trs.rotation, trs.translation);
          bottom *= mat4f::translation(float3{0, 0, -trs.size.z});
          bottom *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          bottom *= mat4f::scaling(float3{trs.size.x, trs.size.y, xz_size});
          return bottom;
        } else {
          mju_error("Invalid index for capsule geom: %d (expected [0,2])",
                    index);
          return trs.ToTransform();
        }
      };
      break;
    case mjGEOM_CYLINDER:
      // Cylinders are a tube with two disks at the ends.
      AppendMesh(builtins->Tube(num_stacks, num_slices));
      AppendMesh(builtins->Disk(num_slices, num_quads));
      AppendMesh(builtins->Disk(num_slices, num_quads));

      get_transform_fn_ = [](int index, const Trs& trs) {
        if (index == 0) {
          return trs.ToTransform();
        } else if (index == 1) {
          // Move the first disk to the top of the cylinder.
          mat4f top = mat4f(trs.rotation, trs.translation);
          top *= mat4f::translation(float3{0, 0, trs.size.z});
          top *= mat4f::scaling(trs.size);
          return top;
        } else if (index == 2) {
          // Move the second disk to the bottom of the cylinder. Rotate the disk
          // 180 degrees so that the normals point outwards.
          mat4f bottom = mat4f(trs.rotation, trs.translation);
          bottom *= mat4f::translation(float3{0, 0, -trs.size.z});
          bottom *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          bottom *= mat4f::scaling(trs.size);
          return bottom;
        } else {
          mju_error("Invalid index for cylinder geom: %d (expected [0,2])",
                    index);
          return trs.ToTransform();
        }
      };
      break;
    case mjGEOM_CONE:
      // Cones are a frustum-shaped tube with two disks at the ends. The size is
      // (bottom radius, top radius, half-height).
      cone_nstack_ = nstack;
      cone_nslice_ = nslice;
      AppendMesh(GetConeMesh());
      AppendMesh(builtins->Disk(num_slices, num_quads));
      AppendMesh(builtins->Disk(num_slices, num_quads));

      get_transform_fn_ = [](int index, const Trs& trs) {
        const float bottom = trs.size.x;
        const float top = trs.size.y;
        const float height = trs.size.z;
        mat4f base = mat4f(trs.rotation, trs.translation);
        if (index == 0) {
          const float radius = std::max(top, bottom);
          return base * mat4f::scaling(float3{radius, radius, height});
        } else if (index == 1) {
          // Move the first disk to the top of the cone.
          base *= mat4f::translation(float3{0, 0, height});
          return base * mat4f::scaling(float3{top, top, height});
        } else if (index == 2) {
          // Move the second disk to the bottom of the cone. Rotate the disk 180
          // degrees so that the normals point outwards.
          base *= mat4f::translation(float3{0, 0, -height});
          base *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          return base * mat4f::scaling(float3{bottom, bottom, height});
        } else {
          mju_error("Invalid index for cone geom: %d (expected [0,2])", index);
          return trs.ToTransform();
        }
      };
      break;
    case mjGEOM_ARROW:
      AppendMesh(builtins->Tube(num_stacks, num_slices));
      AppendMesh(builtins->Cone(num_stacks, num_slices));
      AppendMesh(builtins->Disk(num_slices, num_quads));
      AppendMesh(builtins->Disk(num_slices, num_quads));

      get_transform_fn_ = [](int index, const Trs& trs) {
        mat4f base = mat4f(trs.rotation, trs.translation);
        base *= mat4f::scaling(float3{1, 1, kArrowScale});
        base *= mat4f::translation(float3{0, 0, trs.size.z});
        if (index == 0) {
          return base * mat4f::scaling(trs.size);
        } else if (index == 1) {
          mat4f top = base;
          top *= mat4f::translation(float3{0, 0, trs.size.z});
          top *= mat4f::scaling(float3{kArrowHeadSize, kArrowHeadSize, 1.0f});
          return top * mat4f::scaling(trs.size);
        } else if (index == 2) {
          mat4f top_disk = base;
          top_disk *= mat4f::translation(float3{0, 0, trs.size.z});
          top_disk *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          top_disk *=
              mat4f::scaling(float3{kArrowHeadSize, kArrowHeadSize, 1.0f});
          return top_disk * mat4f::scaling(trs.size);
        } else if (index == 3) {
          mat4f bottom = base;
          bottom *= mat4f::translation(float3{0, 0, -trs.size.z});
          bottom *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          return bottom * mat4f::scaling(trs.size);
        } else {
          mju_error("Invalid index for arrow geom: %d (expected [0,3])", index);
          return trs.ToTransform();
        }
      };
      break;
    case mjGEOM_ARROW1:
      AppendMesh(builtins->Tube(num_stacks, num_slices));
      AppendMesh(builtins->Cone(num_stacks, num_slices));
      AppendMesh(builtins->Disk(num_slices, num_quads));

      get_transform_fn_ = [](int index, const Trs& trs) {
        mat4f base = mat4f(trs.rotation, trs.translation);
        base *= mat4f::scaling(float3{1, 1, kArrowScale});
        base *= mat4f::translation(float3{0, 0, trs.size.z});
        if (index == 0) {
          return base * mat4f::scaling(trs.size);
        } else if (index == 1) {
          mat4f top = base;
          top *= mat4f::translation(float3{0, 0, trs.size.z});
          return top * mat4f::scaling(trs.size);
        } else if (index == 2) {
          mat4f bottom = base;
          bottom *= mat4f::translation(float3{0, 0, -trs.size.z});
          bottom *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          return bottom * mat4f::scaling(trs.size);
        } else {
          mju_error("Invalid index for arrow1 geom: %d (expected [0,2])",
                    index);
          return trs.ToTransform();
        }
      };
      break;
    case mjGEOM_ARROW2:
      AppendMesh(builtins->Tube(num_stacks, num_slices));
      AppendMesh(builtins->Cone(num_stacks, num_slices));
      AppendMesh(builtins->Cone(num_stacks, num_slices));
      AppendMesh(builtins->Disk(num_slices, num_quads));
      AppendMesh(builtins->Disk(num_slices, num_quads));

      get_transform_fn_ = [](int index, const Trs& trs) {
        mat4f base = mat4f(trs.rotation, trs.translation);
        base *= mat4f::scaling(float3{1, 1, kArrowScale});
        base *= mat4f::translation(float3{0, 0, trs.size.z});
        if (index == 0) {
          return base * mat4f::scaling(trs.size);
        } else if (index == 1) {
          mat4f top = base;
          top *= mat4f::translation(float3{0, 0, trs.size.z});
          top *= mat4f::scaling(float3{kArrowHeadSize, kArrowHeadSize, 1.0f});
          return top * mat4f::scaling(trs.size);
        } else if (index == 2) {
          mat4f bottom = base;
          bottom *= mat4f::translation(float3{0, 0, -trs.size.z});
          bottom *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          bottom *=
              mat4f::scaling(float3{kArrowHeadSize, kArrowHeadSize, 1.0f});
          return bottom * mat4f::scaling(trs.size);
        } else if (index == 3) {
          mat4f top_disk = base;
          top_disk *= mat4f::translation(float3{0, 0, trs.size.z});
          top_disk *= mat4f::rotation(std::numbers::pi, float3{1, 0, 0});
          top_disk *=
              mat4f::scaling(float3{kArrowHeadSize, kArrowHeadSize, 1.0f});
          return top_disk * mat4f::scaling(trs.size);
        } else if (index == 4) {
          mat4f bottom_disk = base;
          bottom_disk *= mat4f::translation(float3{0, 0, -trs.size.z});
          bottom_disk *=
              mat4f::scaling(float3{kArrowHeadSize, kArrowHeadSize, 1.0f});
          return bottom_disk * mat4f::scaling(trs.size);
        } else {
          mju_error("Invalid index for arrow2 geom: %d (expected [0,4])",
                    index);
          return trs.ToTransform();
        }
      };
      break;
    case mjGEOM_LINE:
      AppendMesh(builtins->Line());
      break;
    case mjGEOM_LINEBOX:
      AppendMesh(builtins->LineBox());
      break;
    case mjGEOM_TRIANGLE:
      AppendMesh(builtins->Triangle());
      break;
    default:
      mju_error("Unsupported geom type: %d", type);
      break;
  }
  UpdateTransform();
}

filament::Engine* Renderable::GetEngine() { return material_mgr_->GetEngine(); }

}  // namespace mujoco
