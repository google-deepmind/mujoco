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

#ifndef MUJOCO_SRC_EXPERIMENTAL_USD_LAYER_SINK_H_
#define MUJOCO_SRC_EXPERIMENTAL_USD_LAYER_SINK_H_

#include <optional>
#include <vector>

#include <mujoco/mujoco.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/usd/common.h>

namespace mujoco {
namespace usd {

// A sink for writing simulated body poses to an SDF layer.
//
// Static ancestor transforms are captured once when body paths are bound, so
// writing poses never queries the source stage.
class LayerSink {
 public:
  // Constructs a sink bound to an optional body-ID-to-prim-path mapping (empty
  // paths are skipped, e.g. worldbody or static bodies).
  explicit LayerSink(pxr::UsdStageRefPtr stage,
                     std::vector<pxr::SdfPath> body_paths = {});

  // Writes poses onto the stage's current edit target layer, (re)binding
  // `body_paths` if they differ from the currently bound paths.
  void Update(const mjData* data, const std::vector<pxr::SdfPath>& body_paths);

  // Writes poses of the bound bodies onto `target_layer`. When `time_code` is
  // omitted, derives it from
  // `data->time * target_layer->GetTimeCodesPerSecond()`.
  // `xformOpOrder` is authored only on first write when
  // `xformOp:translate:mujoco` is absent.
  void WriteToLayer(const mjData* data,
                    const pxr::SdfLayerHandle& target_layer,
                    std::optional<double> time_code = std::nullopt) const;

 private:
  struct Body {
    int body_id = 0;
    pxr::SdfPath translate_path;
    pxr::SdfPath orient_path;
    // Index into `bodies_` of the nearest simulated ancestor, or -1.
    int parent = -1;
    // Transform of the static prims between the body and `parent`.
    pxr::GfMatrix4d static_xform{1.0};
  };

  void Bind(std::vector<pxr::SdfPath> body_paths);

  pxr::UsdStageRefPtr stage_;
  std::vector<pxr::SdfPath> body_paths_;
  std::vector<Body> bodies_;
};
}  // namespace usd
}  // namespace mujoco

#endif  // MUJOCO_SRC_EXPERIMENTAL_USD_LAYER_SINK_H_
