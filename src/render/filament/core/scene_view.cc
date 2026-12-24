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

#include "render/filament/core/scene_view.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <span>
#include <unordered_set>
#include <utility>
#include <vector>

#include <filament/ColorGrading.h>
#include <filament/ColorSpace.h>
#include <filament/LightManager.h>
#include <filament/Material.h>
#include <filament/Options.h>
#include <filament/RenderTarget.h>
#include <filament/Renderer.h>
#include <filament/Skybox.h>
#include <filament/ToneMapper.h>
#include <filament/TransformManager.h>
#include <filament/View.h>
#include <filament/Viewport.h>
#include <math/TMatHelpers.h>
#include <math/TVecHelpers.h>
#include <math/mat3.h>
#include <math/mat4.h>
#include <math/mathfwd.h>
#include <math/scalar.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/EntityManager.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/core/builtins.h"
#include "render/filament/core/light.h"
#include "render/filament/core/material_manager.h"
#include "render/filament/core/mesh.h"
#include "render/filament/core/object_manager.h"
#include "render/filament/core/outliner.h"
#include "render/filament/core/reflection_manager.h"
#include "render/filament/core/render_target.h"
#include "render/filament/core/renderable.h"
#include "render/filament/core/texture.h"
#include "render/filament/support/filament_util.h"

namespace mujoco {

using filament::math::double3;
using filament::math::double4;
using filament::math::float3;
using filament::math::float4;
using filament::math::mat3f;
using filament::math::mat4;
using filament::math::mat4f;

static filament::ColorGrading* BuildFilamentColorGrading(
    filament::Engine* engine, const mjrfColorGradingOpts& opts) {
  static constexpr filament::color::ColorSpace REC709_LINEAR_D65 =
      filament::color::Rec709 - filament::color::Linear - filament::color::D65;
  static constexpr filament::color::ColorSpace REC709_SRGB_D65 =
      filament::color::Rec709 - filament::color::sRGB - filament::color::D65;

  filament::color::ColorSpace output_color_space = REC709_SRGB_D65;
  if (opts.output_color_space == mjCOLORSPACE_LINEAR) {
    output_color_space = REC709_LINEAR_D65;
  }

  const float3 out_red = ReadFloat3(opts.out_red);
  const float3 out_green = ReadFloat3(opts.out_green);
  const float3 out_blue = ReadFloat3(opts.out_blue);
  const float4 shadows = ReadFloat4(opts.shadows);
  const float4 midtones = ReadFloat4(opts.midtones);
  const float4 highlights = ReadFloat4(opts.highlights);
  const float4 ranges = ReadFloat4(opts.tonal_ranges);
  const float3 slope = ReadFloat3(opts.slope);
  const float3 offset = ReadFloat3(opts.offset);
  const float3 power = ReadFloat3(opts.power);
  const float3 shadow_gamma = ReadFloat3(opts.shadow_gamma);
  const float3 mid_point = ReadFloat3(opts.mid_point);
  const float3 highlight_scale = ReadFloat3(opts.highlight_scale);

  std::unique_ptr<filament::ToneMapper> tone_mapper;
  switch (opts.tone_mapper) {
    case mjTONE_MAPPER_PBR_NEUTRAL:
      tone_mapper = std::make_unique<filament::PBRNeutralToneMapper>();
      break;
    case mjTONE_MAPPER_ACES:
      tone_mapper = std::make_unique<filament::ACESToneMapper>();
      break;
    case mjTONE_MAPPER_ACES_LEGACY:
      tone_mapper = std::make_unique<filament::ACESLegacyToneMapper>();
      break;
    case mjTONE_MAPPER_FILMIC:
      tone_mapper = std::make_unique<filament::FilmicToneMapper>();
      break;
    case mjTONE_MAPPER_LINEAR:
      tone_mapper = std::make_unique<filament::LinearToneMapper>();
      break;
    default:
      mju_error("Unsupported tone mapper type %d", opts.tone_mapper);
      return nullptr;
  }

  return filament::ColorGrading::Builder()
      .toneMapper(tone_mapper.get())
      .outputColorSpace(output_color_space)
      .exposure(opts.exposure)
      .nightAdaptation(opts.night_adaptation)
      .contrast(opts.contrast)
      .vibrance(opts.vibrance)
      .saturation(opts.saturation)
      .whiteBalance(opts.temperature, opts.tint)
      .channelMixer(out_red, out_green, out_blue)
      .shadowsMidtonesHighlights(shadows, midtones, highlights, ranges)
      .slopeOffsetPower(slope, offset, power)
      .curves(shadow_gamma, mid_point, highlight_scale)
      .build(*engine);
}

static filament::QualityLevel ToFilamentQuality(mjrQuality quality) {
  switch (quality) {
    case mjQUALITY_LOW:
      return filament::QualityLevel::LOW;
    case mjQUALITY_MEDIUM:
      return filament::QualityLevel::MEDIUM;
    case mjQUALITY_HIGH:
      return filament::QualityLevel::HIGH;
    case mjQUALITY_ULTRA:
      return filament::QualityLevel::ULTRA;
    default:
      mju_error("Unsupported quality level");
  }
  return filament::QualityLevel::LOW;
}

static void SetupCamera(const mjrfRenderRequest& request,
                        filament::Camera* camera) {
  const mjrCamera& cam = request.camera;
  const filament::Camera::Projection type =
      cam.orthographic ? filament::Camera::Projection::ORTHO
                       : filament::Camera::Projection::PERSPECTIVE;
  const float3 cam_pos(cam.pos[0], cam.pos[1], cam.pos[2]);
  const float3 cam_fwd(cam.forward[0], cam.forward[1], cam.forward[2]);
  const float3 cam_up(cam.up[0], cam.up[1], cam.up[2]);
  const float3 cam_at = cam_pos + cam_fwd;
  const float aspect_ratio =
      (float)request.viewport.width / (float)request.viewport.height;
  const float halfwidth =
      cam.frustum_width
          ? cam.frustum_width
          : 0.5f * aspect_ratio * (cam.frustum_top - cam.frustum_bottom);
  camera->lookAt(cam_pos, cam_at, cam_up);
  camera->setProjection(type, cam.frustum_center - halfwidth,
                        cam.frustum_center + halfwidth, cam.frustum_bottom,
                        cam.frustum_top, cam.frustum_near, cam.frustum_far);
  if (request.draw_mode == mjDRAW_MODE_DEPTH) {
    // Filament's setProjection puts the perspective far plane at infinity; use
    // the finite-far culling frustum so depth maps span [near, far].
    const mat4 proj = camera->getCullingProjectionMatrix();
    camera->setCustomProjection(proj, proj, cam.frustum_near, cam.frustum_far);
  }
}

// Sets up the `reflection_camera` as a reflection of `src_camera` across the
// plane defined by `surface_xform`, so the reflection texture can be applied to
// the plane with screen-space uvs. The projection's near plane lies on the
// mirror, so geometry behind the mirror is clipped out of the reflection.
static void SetupReflectionCamera(const mat4& surface_xform,
                                  const filament::Camera* src_camera,
                                  filament::Camera* reflection_camera) {
  const mat4 model =
      ToReflectionMatrix(surface_xform) * src_camera->getModelMatrix();
  const mat4 projection = src_camera->getCullingProjectionMatrix();
  reflection_camera->setModelMatrix(model);

  // The mirror plane in the reflection camera's view space, positive in front
  // of the mirror. A camera in front of the mirror reflects to a camera behind
  // it, on the negative side.
  const double3 normal = normalize(surface_xform[2].xyz);
  const double4 world_plane(normal, -dot(normal, surface_xform[3].xyz));
  double4 plane = transpose(model) * world_plane;

  // Clipping opens solids that cross the mirror, and the cut would show as a
  // seam where a solid meets its reflection. Keep a sliver behind the mirror,
  // in proportion to the camera's distance, so the cut is hidden.
  plane.w *= 1.0 - 5e-3;

  const mat4 render_projection =
      plane.w < 0 ? CalculateObliqueProjection(projection, plane) : projection;
  reflection_camera->setCustomProjection(render_projection, projection,
                                         src_camera->getNear(),
                                         src_camera->getCullingFar());
}

SceneView::SceneView(ObjectManager* object_mgr, MaterialManager* material_mgr,
                     const mjrfSceneParams& params)
    : object_mgr_(object_mgr), material_mgr_(material_mgr) {
  mjrf_defaultRenderOpts(&main_render_opts_);

  filament::Engine* engine = object_mgr_->GetEngine();
  reflection_mgr_ = std::make_unique<ReflectionManager>(engine, material_mgr);

  scene_ = engine->createScene();
  camera_ = engine->createCamera(utils::EntityManager::get().create());
  reflect_camera_ = engine->createCamera(utils::EntityManager::get().create());

  main_view_ = engine->createView();
  main_view_->setScene(scene_);
  main_view_->setCamera(camera_);
  main_view_->setVisibleLayers(0xff, kLayerMask_All);

  depth_segment_view_ = engine->createView();
  depth_segment_view_->setScene(scene_);
  depth_segment_view_->setCamera(camera_);
  depth_segment_view_->setVisibleLayers(0xff, kLayerMask_Object);
  depth_segment_view_->setShadowingEnabled(false);
  depth_segment_view_->setPostProcessingEnabled(false);

  reflect_view_ = engine->createView();
  reflect_view_->setScene(scene_);
  reflect_view_->setCamera(reflect_camera_);
  reflect_view_->setShadowingEnabled(true);
  reflect_view_->setPostProcessingEnabled(false);
  reflect_view_->setFrontFaceWindingInverted(true);
  reflect_view_->setVisibleLayers(0xff, kLayerMask_Object | kLayerMask_Skybox);
  reflect_view_->setMultiSampleAntiAliasingOptions({.enabled = false});

  // The headlight is aimed at each request's camera in Render(). It is created
  // black and disabled; requests that ask for it supply color and intensity.
  mjrfLightParams headlight_params;
  mjrf_defaultLightParams(&headlight_params);
  headlight_params.type = mjLIGHT_DIRECTIONAL;
  headlight_params.cast_shadow = 0;
  headlight_params.intensity = 0.0f;
  headlight_ = std::make_unique<Light>(engine, headlight_params);
  headlight_->Disable();
  AddToScene(headlight_.get());

  // Rotate the fog to align with mujoco's +Z up space.
  auto fog = main_view_->getFogEntity();
  auto& tm = engine->getTransformManager();
  tm.create(fog);
  tm.setTransform(tm.getInstance(fog),
                  mat4::rotation(filament::math::f::PI / 2, float3{-1, 0, 0}));

  mjrfRenderableParams haze_params;
  mjrf_defaultRenderableParams(&haze_params);
  haze_params.cast_shadow = false;
  haze_params.receive_shadow = false;
  haze_ = std::make_unique<Renderable>(engine, haze_params, material_mgr_);
  haze_->SetPriority(0);

  mjrfMaterial material = haze_->GetMaterial();
  material.haze_ratio = main_render_opts_.haze.ratio;
  material.color[0] = main_render_opts_.haze.color[0];
  material.color[1] = main_render_opts_.haze.color[1];
  material.color[2] = main_render_opts_.haze.color[2];
  material.color[3] = 1.0f;
  haze_->UpdateMaterial(material);
  const Builtins::Slices haze_slices{main_render_opts_.haze.slices};
  const Mesh* haze_mesh = object_mgr_->GetBuiltins()->Haze(haze_slices);
  haze_->SetMesh(haze_mesh);
  AddToScene(haze_.get());

  Apply(main_render_opts_.ambient_occlusion);
  Apply(main_render_opts_.antialiasing);
  Apply(main_render_opts_.bloom);
  Apply(main_render_opts_.depth_of_field);
  Apply(main_render_opts_.dithering);
  Apply(main_render_opts_.fog);
  Apply(main_render_opts_.headlight);
  Apply(main_render_opts_.shadow);
  Apply(main_render_opts_.vignette);
}

SceneView::~SceneView() {
  filament::Engine* engine = object_mgr_->GetEngine();

  outliner_.reset();
  if (skybox_) {
    scene_->setSkybox(nullptr);
    engine->destroy(skybox_);
  }
  for (auto& light : lights_) {
    light->RemoveFromScene(scene_);
  }
  for (auto& renderable : renderables_) {
    renderable->RemoveFromScene(scene_);
  }
  lights_.clear();
  renderables_.clear();
  renderable_positions_.clear();
  headlight_.reset();
  haze_.reset();
  engine->destroyCameraComponent(reflect_camera_->getEntity());
  engine->destroy(reflect_view_);
  engine->destroyCameraComponent(camera_->getEntity());
  for (auto& it : color_gradings_) {
    engine->destroy(it.second);
  }
  engine->destroy(scene_);
  engine->destroy(depth_segment_view_);
  engine->destroy(main_view_);
}

void SceneView::AddToScene(Light* light) {
  if (lights_.insert(light).second) {
    light->AddToScene(scene_, [this](Light* light) { RemoveFromScene(light); });
  }
}

void SceneView::RemoveFromScene(Light* light) {
  if (lights_.erase(light)) {
    light->RemoveFromScene(scene_);
  }
}

void SceneView::AddToScene(Renderable* renderable) {
  auto [it, inserted] = renderable_positions_.try_emplace(renderable);
  if (inserted) {
    it->second = renderables_.insert(renderables_.end(), renderable);
    renderable->AddToScene(
        scene_, [this](Renderable* renderable) { RemoveFromScene(renderable); });
  }
}

void SceneView::RemoveFromScene(Renderable* renderable) {
  auto it = renderable_positions_.find(renderable);
  if (it != renderable_positions_.end()) {
    renderables_.erase(it->second);
    renderable_positions_.erase(it);
    renderable->RemoveFromScene(scene_);
  }
}

void SceneView::SetSkybox(const Texture* skybox_texture) {
  if (skybox_) {
    scene_->setSkybox(nullptr);
    GetEngine()->destroy(skybox_);
    skybox_ = nullptr;
  }
  if (skybox_texture) {
    filament::Skybox::Builder builder;
    builder.environment(skybox_texture->GetFilamentTexture());
    skybox_ = builder.build(*GetEngine());
    scene_->setSkybox(skybox_);
  }
}

void SceneView::PrepareToRender(std::span<const mjrfRenderRequest*> requests) {
  for (const mjrfRenderRequest* request : requests) {
    if (request->scene != this) {
      mju_error("Invalid scene for SceneView::PrepareToRender.");
    }
  }

  bool has_selected = false;
  reflection_mgr_->ClearRenderables();
  for (Renderable* renderable : renderables_) {
    renderable->Prepare(requests, reflection_mgr_.get());
    if (renderable->GetMaterial().selected) {
      has_selected = true;
    }
  }

  if (has_selected) {
    mjrfMaterial material;
    mjrf_defaultMaterial(&material);
    material.selected = true;
    outline_material_key_ = material_mgr_->PrepareMaterialInstance(
        material, mjDRAW_MODE_DEFAULT, mjGEOM_NONE, nullptr);
  }

  std::unordered_set<uint64_t> unused_keys;
  for (const auto& it : color_gradings_) {
    unused_keys.insert(it.first);
  }

  for (const mjrfRenderRequest* request : requests) {
    if (request->render_opts.haze.enable) {
      const Builtins::Slices haze_slices{request->render_opts.haze.slices};
      object_mgr_->GetBuiltins()->Haze(haze_slices);
    }

    const uint64_t key = StructHash(request->render_opts.color_grading);
    unused_keys.erase(key);

    if (auto it = color_gradings_.find(key); it == color_gradings_.end()) {
      color_gradings_[key] = BuildFilamentColorGrading(
          GetEngine(), request->render_opts.color_grading);
    }
  }

  for (const auto& unused : unused_keys) {
    auto it = color_gradings_.find(unused);
    if (it != color_gradings_.end()) {
      GetEngine()->destroy(it->second);
      color_gradings_.erase(it);
    }
  }
}

void SceneView::Render(filament::Renderer* renderer,
                       const mjrfRenderRequest& request) {
  if (request.scene != this) {
    mju_error("Invalid scene for SceneView::Render.");
  }

  filament::Viewport viewport(request.viewport.left, request.viewport.bottom,
                              request.viewport.width, request.viewport.height);
  filament::View* view = main_view_;
  if (request.draw_mode == mjDRAW_MODE_DEPTH ||
      request.draw_mode == mjDRAW_MODE_SEGMENTATION_BY_ID ||
      request.draw_mode == mjDRAW_MODE_SEGMENTATION_BY_COLOR) {
    view = depth_segment_view_;
    headlight_->Disable();
    main_render_opts_.headlight.enable = false;
  } else {
    ApplyRenderOpts(request);
  }
  view->setViewport(viewport);

  filament::MultiSampleAntiAliasingOptions options =
      view->getMultiSampleAntiAliasingOptions();

  RenderTarget* render_target = RenderTarget::downcast(request.target);
  if (render_target) {
    // We need to disable msaa in order to render to texture.
    view->setMultiSampleAntiAliasingOptions({.enabled = false});
  }

  SetupCamera(request, camera_);
  camera_->setFocusDistance(request.render_opts.depth_of_field.focus_distance);

  // Aim the headlight along this request's camera. Sit it slightly behind the
  // eye to avoid clipping artifacts.
  const float3 forward = ReadFloat3(request.camera.forward);
  const float3 position = ReadFloat3(request.camera.pos) - 0.05f * forward;
  headlight_->SetTransform(position, forward);

  // with a skybox, center the horizon disks of infinite planes beneath the
  // camera and place the haze on the nearest plane below it
  const bool show_skybox = skybox_ != nullptr && ShowsSkybox(request);
  const float3 cam_pos = ReadFloat3(request.camera.pos);
  const float horizon = kHorizonFarRatio * request.camera.frustum_far;
  float haze_elevation = std::numeric_limits<float>::infinity();
  float3 haze_center;
  mat3f haze_rotation;

  std::vector<Renderable*> selected_renderables;
  for (Renderable* renderable : renderables_) {
    renderable->BindMaterialInstance(request);
    if (renderable->GetMaterial().selected &&
        request.draw_mode == mjDRAW_MODE_DEFAULT) {
      selected_renderables.push_back(renderable);
    }
    if (show_skybox && renderable->IsInfinitePlane()) {
      const mat4f& transform = renderable->GetTransform();
      const float3 normal = normalize(transform[2].xyz);
      const float elevation = dot(cam_pos - transform[3].xyz, normal);
      const float3 center = cam_pos - elevation * normal;
      const mat3f rotation(normalize(transform[0].xyz),
                           normalize(transform[1].xyz), normal);
      // part 1 of an infinite plane is its horizon disk
      renderable->SetPartTransform(
          1, mat4f(rotation, center) *
                 mat4f::scaling(float3{horizon, horizon, 1.0f}));
      if (elevation > 0.0f && elevation < haze_elevation) {
        haze_elevation = elevation;
        haze_center = center;
        haze_rotation = rotation;
      }
    }
  }

  const bool show_haze =
      show_skybox && request.render_opts.haze.enable &&
      haze_elevation < std::numeric_limits<float>::infinity();
  if (show_haze) {
    haze_->SetTransform(haze_center, haze_rotation);
    haze_->SetSize(float3{horizon, horizon, haze_elevation});
  }

  const bool show_wireframe_overlay = ShowsWireframeOverlay(request);
  main_view_->setVisibleLayers(
      kLayerMask_Skybox | kLayerMask_Haze | kLayerMask_WireframeOverlay,
      (show_skybox ? kLayerMask_Skybox : 0) |
          (show_haze ? kLayerMask_Haze : 0) |
          (show_wireframe_overlay ? kLayerMask_WireframeOverlay : 0));
  reflect_view_->setVisibleLayers(
      0xff, kLayerMask_Object | (show_skybox ? kLayerMask_Skybox : 0));

  const int num_reflective = reflection_mgr_->GetNumRenderables();
  if (num_reflective > 0) {
    // Filament assigns lights to depth slices of its froxel grid by window
    // depth, assuming a standard projection, which the oblique one is not.
    // Collapse the slices: with the light depth range squeezed against the far
    // plane, the first slice spans the whole scene, so every fragment and light
    // falls in it, leaving a 2D grid that the oblique projection does not
    // disturb. Culling and shadow cascades keep the un-skewed projection.
    const double far = camera_->getCullingFar();
    reflect_view_->setDynamicLightingOptions(0.999 * far, far);
  }
  for (int i = 0; i < num_reflective; ++i) {
    Renderable* renderable =
        Renderable::downcast(reflection_mgr_->GetRenderable(i));
    mat4 transform(renderable->GetTransform());

    // A box mirror reflects at its front face (local +Z), not its center.
    if (renderable->GetGeomType() == mjGEOM_BOX) {
      transform[3].xyz += transform[2].xyz;
    }
    SetupReflectionCamera(transform, camera_, reflect_camera_);

    // Hide reflective surface from its own reflection pass.
    std::uint8_t prev_layer_mask = renderable->SetLayerMask(kLayerMask_None);

    // Hide geoms entirely behind the mirror. The clip plane keeps a sliver
    // behind the mirror (see SetupReflectionCamera) that grows with camera
    // distance and would otherwise show geoms flush against the mirror's back.
    const double3 normal = normalize(transform[2].xyz);
    const double4 plane(normal, -dot(normal, transform[3].xyz));
    std::vector<std::pair<Renderable*, std::uint8_t>> hidden_behind;
    for (Renderable* other : renderables_) {
      if (other != renderable && other->IsBehindPlane(plane)) {
        hidden_behind.emplace_back(other, other->SetLayerMask(kLayerMask_None));
      }
    }

    // Render the reflection to its render target.
    viewport.left = 0;
    viewport.bottom = 0;
    reflect_view_->setViewport(viewport);
    const RenderTarget* target = reflection_mgr_->GetRenderTarget(i);
    reflect_view_->setRenderTarget(target->GetFilamentRenderTarget());
    renderer->render(reflect_view_);
    reflect_view_->setRenderTarget(nullptr);

    // Restore the behind-mirror geometry and the reflective surface.
    for (const auto& [other, mask] : hidden_behind) {
      other->SetLayerMask(mask);
    }
    renderable->SetLayerMask(prev_layer_mask);
  }
  for (int i = 0; i < num_reflective; ++i) {
    Renderable::downcast(reflection_mgr_->GetRenderable(i))
        ->SetMaterialInstance(reflection_mgr_->GetMaterialKey(i));
  }

  filament::RenderTarget* filament_render_target =
      render_target ? render_target->GetFilamentRenderTarget() : nullptr;
  view->setRenderTarget(filament_render_target);
  renderer->render(view);
  view->setRenderTarget(nullptr);

  if (!selected_renderables.empty()) {
    if (!outliner_) {
      outliner_ = std::make_unique<Outliner>(
          object_mgr_, kLayerMask_Outline, kLayerMask_Object,
          float4{0.9f, 0.9f, 0.2f, 0.7f}, 6.0f, 0.25f);
    }

    for (Renderable* renderable : selected_renderables) {
      renderable->SetMaterialInstance(outline_material_key_);
    }
    outliner_->Render(renderer, view, filament_render_target);
  }

  if (request.target) {
    view->setMultiSampleAntiAliasingOptions(options);
  }
}

void SceneView::ApplyRenderOpts(const mjrfRenderRequest& request) {
  if (request.draw_mode == mjDRAW_MODE_DEPTH ||
      request.draw_mode == mjDRAW_MODE_SEGMENTATION_BY_ID ||
      request.draw_mode == mjDRAW_MODE_SEGMENTATION_BY_COLOR) {
    return;
  }

  main_view_->setPostProcessingEnabled(request.render_opts.post_processing);

  auto it = color_gradings_.find(StructHash(request.render_opts.color_grading));
  if (it != color_gradings_.end()) {
    main_view_->setColorGrading(it->second);
  }

  // Apply render options if they have changed. We assume all options have been
  // initialized to their defaults which includes memsetting the entire struct
  // to zero.
#define UPDATE_IF_CHANGED(field)                                        \
  if (std::memcmp(&request.render_opts.field, &main_render_opts_.field, \
                  sizeof(request.render_opts.field))) {                 \
    Apply(request.render_opts.field);                                   \
  }
  UPDATE_IF_CHANGED(ambient_occlusion);
  UPDATE_IF_CHANGED(antialiasing);
  UPDATE_IF_CHANGED(bloom);
  UPDATE_IF_CHANGED(depth_of_field);
  UPDATE_IF_CHANGED(dithering);
  UPDATE_IF_CHANGED(fog);
  UPDATE_IF_CHANGED(haze);
  UPDATE_IF_CHANGED(headlight);
  UPDATE_IF_CHANGED(shadow);
  UPDATE_IF_CHANGED(vignette);
#undef UPDATE_IF_CHANGED

  main_render_opts_ = request.render_opts;
}

void SceneView::Apply(const mjrfAmbientOcclusionOpts& opts) {
  auto ao = main_view_->getAmbientOcclusionOptions();
  ao.enabled = opts.type != mjAMBIENT_OCCLUSION_TYPE_NONE;
  ao.aoType = opts.type == mjAMBIENT_OCCLUSION_TYPE_SCALABLE
                  ? filament::AmbientOcclusionOptions::AmbientOcclusionType::SAO
                  : filament::AmbientOcclusionOptions::AmbientOcclusionType::GTAO;
  ao.radius = opts.radius;
  ao.intensity = opts.strength;
  ao.power = opts.power;
  ao.bentNormals = opts.bent_normals;
  ao.ssct.enabled = opts.ssct_enable;
  ao.quality = ToFilamentQuality((mjrQuality)opts.quality);
  ao.lowPassFilter = ToFilamentQuality((mjrQuality)opts.low_pass_filter);
  ao.upsampling = ToFilamentQuality((mjrQuality)opts.upsampling);
  main_view_->setAmbientOcclusionOptions(ao);
}

void SceneView::Apply(const mjrfAntialiasingOpts& opts) {
  main_view_->setAntiAliasing(opts.fxaa_enable ? filament::AntiAliasing::FXAA
                                               : filament::AntiAliasing::NONE);

  auto maa = main_view_->getMultiSampleAntiAliasingOptions();
  maa.enabled = opts.msaa_samples > 1;
  maa.sampleCount = std::clamp(opts.msaa_samples, 1, 255);
  main_view_->setMultiSampleAntiAliasingOptions(maa);

  auto taa = main_view_->getTemporalAntiAliasingOptions();
  taa.enabled = opts.tsaa_enable;
  main_view_->setTemporalAntiAliasingOptions(taa);
}

void SceneView::Apply(const mjrfBloomOpts& opts) {
  auto bloom = main_view_->getBloomOptions();
  bloom.enabled = opts.enable;
  bloom.strength = opts.strength;
  bloom.quality = ToFilamentQuality((mjrQuality)opts.quality);
  bloom.levels = opts.levels;
  bloom.lensFlare = opts.lens_flare;
  bloom.starburst = opts.starburst;
  main_view_->setBloomOptions(bloom);
}

void SceneView::Apply(const mjrfDepthOfFieldOpts& opts) {
  auto dof = main_view_->getDepthOfFieldOptions();
  dof.enabled = opts.enable;
  dof.cocScale = opts.blur_strength;
  dof.maxApertureDiameter = opts.max_aperture_diameter;
  dof.cocAspectRatio = opts.aspect_ratio;
  main_view_->setDepthOfFieldOptions(dof);
}

void SceneView::Apply(const mjrfDitheringOpts& opts) {
  auto dither = main_view_->getDithering();
  switch (opts.type) {
    case mjDITHERING_TYPE_NONE:
      dither = filament::Dithering::NONE;
      break;
    case mjDITHERING_TYPE_TEMPORAL:
      dither = filament::Dithering::TEMPORAL;
      break;
    default:
      mju_error("Unknown dithering type: %d", opts.type);
      break;
  }
  main_view_->setDithering(dither);
}

void SceneView::Apply(const mjrfFogOpts& opts) {
  auto fog = main_view_->getFogOptions();
  fog.enabled = opts.enable;
  fog.color = ReadFloat3(opts.color);
  fog.distance = opts.distance;
  fog.density = opts.density;
  fog.cutOffDistance = opts.cutoff;
  fog.maximumOpacity = opts.max_opacity;
  fog.height = opts.height;
  fog.heightFalloff = opts.height_falloff;
  main_view_->setFogOptions(fog);
}

void SceneView::Apply(const mjrfHazeOpts& opts) {
  if (opts.slices != main_render_opts_.haze.slices) {
    const Builtins::Slices haze_slices{opts.slices};
    const Mesh* haze_mesh = object_mgr_->GetBuiltins()->Haze(haze_slices);
    haze_->SetMesh(haze_mesh);
  }
}

void SceneView::Apply(const mjrfHeadlightOpts& opts) {
  if (opts.enable) {
    headlight_->SetColor(float3{1.0f, 1.0f, 1.0f});
    headlight_->SetIntensity(opts.intensity);
    headlight_->Enable();
  } else {
    headlight_->Disable();
  }
}

void SceneView::Apply(const mjrfShadowOpts& opts) {
  main_view_->setShadowingEnabled(opts.type != mjSHADOW_TYPE_NONE);

  auto shadow_type = main_view_->getShadowType();
  if (opts.type == mjSHADOW_TYPE_SOFT) {
    shadow_type = filament::View::ShadowType::PCSS;
  } else {
    shadow_type = filament::View::ShadowType::PCF;
  }
  main_view_->setShadowType(shadow_type);
}

void SceneView::Apply(const mjrfVignetteOpts& opts) {
  auto vignette = main_view_->getVignetteOptions();
  vignette.enabled = opts.enable;
  vignette.midPoint = opts.mid_point;
  vignette.color = ReadFloat4(opts.color);
  vignette.feather = opts.feather;
  vignette.roundness = opts.roundness;
  main_view_->setVignetteOptions(vignette);
}
}  // namespace mujoco
