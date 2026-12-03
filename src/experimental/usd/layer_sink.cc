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

#include <mujoco/experimental/usd/layer_sink.h>

#include <algorithm>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatd.h>
#include <pxr/base/gf/rotation.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/tf/staticTokens.h>
#include <pxr/base/vt/types.h>
#include <pxr/base/vt/value.h>
#include <pxr/pxr.h>
#include <pxr/usd/sdf/attributeSpec.h>
#include <pxr/usd/sdf/changeBlock.h>
#include <pxr/usd/sdf/layer.h>  // IWYU pragma: keep
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/sdf/valueTypeName.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/tokens.h>
#include <pxr/usd/usdGeom/xformCache.h>

PXR_NAMESPACE_OPEN_SCOPE
TF_DEFINE_PRIVATE_TOKENS(_layer_sink_tokens,
                         ((xformOpTranslate, "xformOp:translate:mujoco"))
                         ((xformOpOrient, "xformOp:orient:mujoco")));
PXR_NAMESPACE_CLOSE_SCOPE

namespace {

// Returns the attribute spec at `path`, creating it (and any missing prim
// specs) if the layer does not have it yet.
pxr::SdfAttributeSpecHandle GetOrCreateAttribute(
    const pxr::SdfLayerHandle& layer, const pxr::SdfPath& path,
    const pxr::SdfValueTypeName& type, pxr::SdfVariability variability) {
  if (pxr::SdfAttributeSpecHandle attr = layer->GetAttributeAtPath(path)) {
    return attr;
  }
  return pxr::SdfCreatePrimAttributeInLayer(layer, path, type, variability);
}

}  // namespace

namespace mujoco {
namespace usd {

LayerSink::LayerSink(pxr::UsdStageRefPtr stage,
                     std::vector<pxr::SdfPath> body_paths)
    : stage_(std::move(stage)) {
  Bind(std::move(body_paths));
}

void LayerSink::Bind(std::vector<pxr::SdfPath> body_paths) {
  body_paths_ = std::move(body_paths);
  bodies_.clear();

  // Visit bodies ancestors-first so that children can refer to their simulated
  // parent's data.
  std::vector<int> body_ids;
  for (int i = 0; i < static_cast<int>(body_paths_.size()); ++i) {
    if (!body_paths_[i].IsEmpty()) {
      body_ids.push_back(i);
    }
  }
  if (body_ids.empty()) {
    return;
  }
  std::stable_sort(body_ids.begin(), body_ids.end(), [&](int a, int b) {
    return body_paths_[a].GetPathElementCount() <
           body_paths_[b].GetPathElementCount();
  });

  std::unordered_map<pxr::SdfPath, int, pxr::SdfPath::Hash> body_index;
  pxr::UsdGeomXformCache xform_cache;
  for (int body_id : body_ids) {
    const pxr::SdfPath& path = body_paths_[body_id];
    Body body{
        body_id,
        path.AppendProperty(pxr::_layer_sink_tokens->xformOpTranslate),
        path.AppendProperty(pxr::_layer_sink_tokens->xformOpOrient)};

    // Collect the static prims up to the nearest simulated ancestor.
    for (pxr::SdfPath ancestor = path.GetParentPath();
         !ancestor.IsEmpty() && ancestor != pxr::SdfPath::AbsoluteRootPath();
         ancestor = ancestor.GetParentPath()) {
      if (auto it = body_index.find(ancestor); it != body_index.end()) {
        body.parent = it->second;
        break;
      }
      bool ancestor_resets = false;
      body.static_xform *= xform_cache.GetLocalTransformation(
          stage_->GetPrimAtPath(ancestor), &ancestor_resets);
      if (ancestor_resets) {
        break;
      }
    }

    body_index[path] = static_cast<int>(bodies_.size());
    bodies_.push_back(std::move(body));
  }
}

void LayerSink::Update(const mjData* data,
                       const std::vector<pxr::SdfPath>& body_paths) {
  if (body_paths != body_paths_) {
    Bind(body_paths);
  }
  WriteToLayer(data, stage_->GetEditTarget().GetLayer());
}

void LayerSink::WriteToLayer(const mjData* data,
                             const pxr::SdfLayerHandle& target_layer,
                             std::optional<double> time_code) const {
  double resolved_time_code =
      time_code.value_or(data->time * target_layer->GetTimeCodesPerSecond());

  // Composed USD local-to-world transforms, indexed like `bodies_`.
  std::vector<pxr::GfMatrix4d> world_xforms(bodies_.size());
  pxr::SdfChangeBlock change_block;
  for (int i = 0; i < static_cast<int>(bodies_.size()); ++i) {
    const Body& body = bodies_[i];
    const mjtNum* xpos = &data->xpos[body.body_id * 3];
    const mjtNum* xquat = &data->xquat[body.body_id * 4];
    pxr::GfVec3d translation(xpos[0], xpos[1], xpos[2]);
    pxr::GfQuatd orient =
        pxr::GfQuatd(xquat[0], xquat[1], xquat[2], xquat[3]).GetNormalized();
    pxr::GfMatrix4d world_xform(pxr::GfRotation(orient), translation);
    pxr::GfMatrix4d parent_xform =
        body.parent < 0 ? body.static_xform
                        : body.static_xform * world_xforms[body.parent];

    if (parent_xform != pxr::GfMatrix4d(1.0)) {
      pxr::GfMatrix4d relative_xform = world_xform * parent_xform.GetInverse();
      translation = relative_xform.ExtractTranslation();
      orient = relative_xform.RemoveScaleShear()
                   .ExtractRotationQuat()
                   .GetNormalized();
      world_xform =
          pxr::GfMatrix4d(pxr::GfRotation(orient), translation) * parent_xform;
    }
    world_xforms[i] = world_xform;

    if (!target_layer->HasSpec(body.translate_path)) {
      GetOrCreateAttribute(target_layer, body.translate_path,
                           pxr::SdfValueTypeNames->Double3,
                           pxr::SdfVariabilityVarying);
      GetOrCreateAttribute(target_layer, body.orient_path,
                           pxr::SdfValueTypeNames->Quatd,
                           pxr::SdfVariabilityVarying);
      GetOrCreateAttribute(
          target_layer,
          body_paths_[body.body_id].AppendProperty(
              pxr::UsdGeomTokens->xformOpOrder),
          pxr::SdfValueTypeNames->TokenArray, pxr::SdfVariabilityUniform)
          ->SetDefaultValue(pxr::VtValue(
              pxr::VtTokenArray{pxr::_layer_sink_tokens->xformOpTranslate,
                                pxr::_layer_sink_tokens->xformOpOrient}));
    }
    target_layer->SetTimeSample(body.translate_path, resolved_time_code,
                                translation);
    target_layer->SetTimeSample(body.orient_path, resolved_time_code, orient);
  }
}

}  // namespace usd
}  // namespace mujoco
