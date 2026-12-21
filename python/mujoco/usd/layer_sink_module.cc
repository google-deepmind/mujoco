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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/experimental/usd/layer_sink.h>
#include <mujoco/mjdata.h>  // IWYU pragma: keep
#include <mujoco/mujoco.h>
#include "pybind.h"  // IWYU pragma: keep
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/editTarget.h>
#include <pxr/usd/usd/stage.h>

namespace py = ::pybind11;

namespace mujoco::usd::python {
namespace {

struct MjDataRef {
  const mjData* ptr;
  int nbody;
};

MjDataRef CastMjData(py::handle data) {
  py::object cls = py::module_::import("mujoco._structs").attr("MjData");
  if (!py::type::of(data).is(cls)) {
    throw py::type_error("Expected mujoco._structs.MjData");
  }
  const auto* ptr = reinterpret_cast<const mjData*>(
      data.attr("_address").cast<std::uintptr_t>());
  if (ptr == nullptr) {
    throw py::value_error("MjData has null pointer");
  }
  return {ptr, data.attr("model").attr("nbody").cast<int>()};
}

std::size_t ValidateBodyPaths(const std::vector<pxr::SdfPath>& body_paths) {
  std::size_t required = 0;
  for (std::size_t i = 0; i < body_paths.size(); ++i) {
    const pxr::SdfPath& path = body_paths[i];
    if (path.IsEmpty()) {
      continue;
    }
    if (!path.IsAbsolutePath() || !path.IsPrimPath() ||
        path.ContainsPrimVariantSelection()) {
      throw py::value_error("body_paths[" + std::to_string(i) +
                            "] must be an empty or absolute prim path, got: " +
                            path.GetAsString());
    }
    required = i + 1;
  }
  return required;
}

void CheckBodyCount(std::size_t required, int nbody) {
  if (nbody < 0 || required > static_cast<std::size_t>(nbody)) {
    throw py::value_error("body_paths requires at least " +
                          std::to_string(required) +
                          " bodies, but MjData has nbody=" +
                          std::to_string(nbody));
  }
}

void CheckWritableLayer(const pxr::SdfLayerHandle& layer) {
  if (!layer) {
    throw py::value_error("layer must be a valid Sdf.Layer");
  }
  if (!layer->PermissionToEdit()) {
    throw py::value_error("layer is not editable");
  }
}

void CheckFiniteTimeCode(const mjData* data, const pxr::SdfLayerHandle& layer,
                         std::optional<double> time_code = std::nullopt) {
  double resolved =
      time_code.value_or(data->time * layer->GetTimeCodesPerSecond());
  if (!std::isfinite(resolved)) {
    throw py::value_error("time_code must be finite");
  }
}

pxr::UsdStageRefPtr CheckStage(const pxr::UsdStagePtr& stage) {
  pxr::UsdStageRefPtr ref(stage);
  if (!ref) {
    throw py::value_error("stage must be a valid Usd.Stage");
  }
  return ref;
}

class PyLayerSink {
 public:
  PyLayerSink(pxr::UsdStagePtr stage, std::vector<pxr::SdfPath> body_paths)
      : stage_(CheckStage(stage)),
        min_nbody_(ValidateBodyPaths(body_paths)),
        sink_(stage_, std::move(body_paths)) {}

  void Update(py::handle data, const std::vector<pxr::SdfPath>& body_paths) {
    MjDataRef mj_data = CastMjData(data);
    pxr::SdfLayerHandle layer = stage_->GetEditTarget().GetLayer();
    CheckWritableLayer(layer);
    CheckFiniteTimeCode(mj_data.ptr, layer);
    std::size_t required = ValidateBodyPaths(body_paths);
    CheckBodyCount(required, mj_data.nbody);
    sink_.Update(mj_data.ptr, body_paths);
    min_nbody_ = required;
  }

  void WriteToLayer(py::handle data, const pxr::SdfLayerHandle& layer,
                    std::optional<double> time_code) const {
    CheckWritableLayer(layer);
    MjDataRef mj_data = CastMjData(data);
    CheckFiniteTimeCode(mj_data.ptr, layer, time_code);
    CheckBodyCount(min_nbody_, mj_data.nbody);
    sink_.WriteToLayer(mj_data.ptr, layer, time_code);
  }

 private:
  pxr::UsdStageRefPtr stage_;
  std::size_t min_nbody_ = 0;
  mujoco::usd::LayerSink sink_;
};

}  // namespace

PYBIND11_MODULE(layer_sink, m, pybind11::mod_gil_not_used()) {
  py::module::import("mujoco._usd");
  py::module::import("mujoco._structs");

  m.doc() =
      "Defines a LayerSink that writes pose data to an SDF layer or the "
      "stage's current edit target layer.";

  py::class_<PyLayerSink>(m, "LayerSink")
      .def(py::init<pxr::UsdStagePtr, std::vector<pxr::SdfPath>>(),
           py::arg("stage").none(false),
           py::arg("body_paths") = std::vector<pxr::SdfPath>{})
      .def("update", &PyLayerSink::Update, py::arg("data"),
           py::arg("body_paths"))
      .def("write_to_layer", &PyLayerSink::WriteToLayer, py::arg("data"),
           py::arg("layer").none(false), py::arg("time_code") = std::nullopt);
}
}  // namespace mujoco::usd::python
