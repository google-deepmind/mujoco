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
#include <cmath>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include <pxr/base/gf/math.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatd.h>
#include <pxr/base/gf/rotation.h>
#include <pxr/base/gf/transform.h>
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
#include <pxr/usd/usdGeom/xformOp.h>

PXR_NAMESPACE_OPEN_SCOPE
TF_DEFINE_PRIVATE_TOKENS(_layer_sink_tokens,
                         ((xformOpParentInv,
                           "xformOp:transform:mujocoParentInv"))
                         ((xformOpTranslate, "xformOp:translate:mujoco"))
                         ((xformOpOrient, "xformOp:orient:mujoco"))
                         ((xformOpScale, "xformOp:scale:mujoco")));
PXR_NAMESPACE_CLOSE_SCOPE

namespace {

constexpr double kScaleTolerance = 1e-6;

bool IsUniform(const pxr::GfVec3d& scale) {
  double tolerance = kScaleTolerance * std::abs(scale[0]);
  return pxr::GfIsClose(scale[1], scale[0], tolerance) &&
         pxr::GfIsClose(scale[2], scale[0], tolerance);
}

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
  std::vector<pxr::GfVec3d> world_scales;
  pxr::UsdGeomXformCache xform_cache;
  for (int body_id : body_ids) {
    const pxr::SdfPath& path = body_paths_[body_id];
    Body body{
        body_id,
        path.AppendProperty(pxr::_layer_sink_tokens->xformOpTranslate),
        path.AppendProperty(pxr::_layer_sink_tokens->xformOpOrient)};
    pxr::UsdPrim prim = stage_->GetPrimAtPath(path);
    bool resets_xform_stack = false;
    pxr::GfMatrix4d local_xform =
        xform_cache.GetLocalTransformation(prim, &resets_xform_stack);

    // Collect the static prims up to the nearest simulated ancestor.
    int parent = -1;
    pxr::GfMatrix4d static_xform(1.0);
    for (pxr::SdfPath ancestor = path.GetParentPath();
         !resets_xform_stack && !ancestor.IsEmpty() &&
         ancestor != pxr::SdfPath::AbsoluteRootPath();
         ancestor = ancestor.GetParentPath()) {
      if (auto it = body_index.find(ancestor); it != body_index.end()) {
        parent = it->second;
        break;
      }
      bool ancestor_resets = false;
      static_xform *= xform_cache.GetLocalTransformation(
          stage_->GetPrimAtPath(ancestor), &ancestor_resets);
      if (ancestor_resets) {
        break;
      }
    }

    bool use_world_scale = resets_xform_stack;
    if (resets_xform_stack) {
      body.reset_xform_stack = true;
    } else {
      if (parent >= 0) {
        static_xform *= pxr::GfMatrix4d(1.0).SetScale(world_scales[parent]);
      }
      // `GfMatrix4d::Factor` clamps eigenvalues < 1e-10 to 1e-10, so check
      // both the determinant and all scale components to detect singular
      // static parent transforms.
      double det = 0.0;
      pxr::GfMatrix4d static_xform_inv = static_xform.GetInverse(&det);
      pxr::GfVec3d parent_scale = pxr::GfTransform(static_xform).GetScale();
      bool parent_singular = !std::isfinite(det) || det == 0.0 ||
                             std::abs(parent_scale[0]) <= kScaleTolerance ||
                             std::abs(parent_scale[1]) <= kScaleTolerance ||
                             std::abs(parent_scale[2]) <= kScaleTolerance;
      if (parent_singular) {
        body.reset_xform_stack = true;
        use_world_scale = true;
      } else if (IsUniform(parent_scale)) {
        body.parent = parent;
        body.static_xform = static_xform;
        body.parent_scale = parent_scale[0];
      } else {
        // Cancel non-uniform scale or shear with a time-invariant inverse
        // transform op so outer references and simulated parent links remain
        // intact while keeping subframe SLERP shear-free.
        body.parent = parent;
        body.parent_inv = static_xform_inv;
        use_world_scale = true;
      }
    }
    pxr::GfVec3d scale =
        pxr::GfTransform(use_world_scale
                             ? xform_cache.GetLocalToWorldTransform(prim)
                             : local_xform)
            .GetScale();
    world_scales.push_back(use_world_scale ? scale : scale * body.parent_scale);
    if (!pxr::GfIsClose(scale, pxr::GfVec3d(1.0), kScaleTolerance)) {
      body.scale = scale;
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

  // Rigid MuJoCo world transforms, indexed like `bodies_`.
  std::vector<pxr::GfMatrix4d> world_xforms(bodies_.size());
  pxr::SdfChangeBlock change_block;
  for (int i = 0; i < static_cast<int>(bodies_.size()); ++i) {
    const Body& body = bodies_[i];
    const mjtNum* xpos = &data->xpos[body.body_id * 3];
    const mjtNum* xquat = &data->xquat[body.body_id * 4];
    pxr::GfVec3d translation(xpos[0], xpos[1], xpos[2]);
    pxr::GfQuatd orient =
        pxr::GfQuatd(xquat[0], xquat[1], xquat[2], xquat[3]).GetNormalized();
    world_xforms[i] = pxr::GfMatrix4d(pxr::GfRotation(orient), translation);

    if (body.parent >= 0 || body.static_xform != pxr::GfMatrix4d(1.0)) {
      pxr::GfMatrix4d parent_xform =
          body.parent < 0 ? body.static_xform
                          : body.static_xform * world_xforms[body.parent];
      pxr::GfMatrix4d relative_xform =
          world_xforms[i] * parent_xform.GetInverse();
      translation = relative_xform.ExtractTranslation();
      orient =
          (pxr::GfMatrix4d(1.0).SetScale(body.parent_scale) * relative_xform)
              .ExtractRotationQuat()
              .GetNormalized();
    }

    if (!target_layer->HasSpec(body.translate_path)) {
      const pxr::SdfPath& path = body_paths_[body.body_id];
      GetOrCreateAttribute(target_layer, body.translate_path,
                           pxr::SdfValueTypeNames->Double3,
                           pxr::SdfVariabilityVarying);
      GetOrCreateAttribute(target_layer, body.orient_path,
                           pxr::SdfValueTypeNames->Quatd,
                           pxr::SdfVariabilityVarying);
      pxr::VtTokenArray op_order;
      if (body.reset_xform_stack) {
        op_order.push_back(pxr::UsdGeomXformOpTypes->resetXformStack);
      } else if (body.parent_inv) {
        GetOrCreateAttribute(
            target_layer,
            path.AppendProperty(pxr::_layer_sink_tokens->xformOpParentInv),
            pxr::SdfValueTypeNames->Matrix4d, pxr::SdfVariabilityUniform)
            ->SetDefaultValue(pxr::VtValue(*body.parent_inv));
        op_order.push_back(pxr::_layer_sink_tokens->xformOpParentInv);
      }
      op_order.push_back(pxr::_layer_sink_tokens->xformOpTranslate);
      op_order.push_back(pxr::_layer_sink_tokens->xformOpOrient);
      if (body.scale) {
        GetOrCreateAttribute(
            target_layer,
            path.AppendProperty(pxr::_layer_sink_tokens->xformOpScale),
            pxr::SdfValueTypeNames->Double3, pxr::SdfVariabilityUniform)
            ->SetDefaultValue(pxr::VtValue(*body.scale));
        op_order.push_back(pxr::_layer_sink_tokens->xformOpScale);
      }
      GetOrCreateAttribute(
          target_layer, path.AppendProperty(pxr::UsdGeomTokens->xformOpOrder),
          pxr::SdfValueTypeNames->TokenArray, pxr::SdfVariabilityUniform)
          ->SetDefaultValue(pxr::VtValue(op_order));
    }
    target_layer->SetTimeSample(body.translate_path, resolved_time_code,
                                translation);
    target_layer->SetTimeSample(body.orient_path, resolved_time_code, orient);
  }
}

}  // namespace usd
}  // namespace mujoco
