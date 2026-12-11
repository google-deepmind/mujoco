// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Reads a Python batch.BatchView into a C++ BatchView, for the pybind
// extensions that pass one to the batched scene or to batch picking.

#ifndef MUJOCO_PYTHON_STUDIO_BATCH_VIEW_PY_H_
#define MUJOCO_PYTHON_STUDIO_BATCH_VIEW_PY_H_

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include <mujoco/studio/sim/batch_view.h>
#include <mujoco/studio/sim/batched_model.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>

namespace mujoco::studio {

// A BatchView read from a Python batch.BatchView, holding references to its
// arrays for as long as the batch is in use. Non-copyable because `fields`
// and `batch.model_fields` hold views into `field_names` and `fields`.
struct PyBatchView {
  PyBatchView() = default;
  PyBatchView(const PyBatchView&) = delete;
  PyBatchView& operator=(const PyBatchView&) = delete;

  pybind11::array_t<float> offsets;
  pybind11::array_t<double> states;
  pybind11::array_t<int> status;
  std::vector<pybind11::array> field_arrays;
  std::vector<std::string> field_names;
  std::vector<BatchedModelField> fields;
  BatchView batch;
};

namespace detail {

// Emits one RuntimeWarning per process so a mismatched view does not spam on
// every rendered frame.
inline void WarnInvalidBatchViewOnce(const std::string& message) {
  static bool warned = false;
  if (warned) {
    return;
  }
  warned = true;
  if (PyErr_WarnEx(PyExc_RuntimeWarning, message.c_str(), /*stack_level=*/1) <
      0) {
    throw pybind11::error_already_set();
  }
}

}  // namespace detail

// Returns a PyBatchView read from `obj` (a Python batch.BatchView, or None)
// with the GIL held, or nullptr for None, an empty batch, or an invalid view
// (emitting a one-time RuntimeWarning when a non-empty view is rejected).
inline std::unique_ptr<PyBatchView> ReadBatchView(pybind11::handle obj,
                                                  const mjModel* model) {
  namespace py = pybind11;
  if (obj.is_none() || model == nullptr) {
    return nullptr;
  }

  // Read scalar metadata and validate state_sig before calling mj_stateSize.
  auto out = std::make_unique<PyBatchView>();
  BatchView& batch = out->batch;
  batch.nsim = obj.attr("nsim").cast<int>();
  if (batch.nsim <= 0) {
    return nullptr;
  }
  batch.active_sim = obj.attr("active_sim").cast<int>();
  batch.others_visibility =
      obj.attr("others_visibility").cast<BatchView::OthersVisibility>();
  batch.others_decorated =
      py::getattr(obj, "others_decorated", py::bool_(false)).cast<bool>();
  batch.state_sig = obj.attr("state_sig").cast<int>();
  constexpr int kMaxStateSig = 1 << mjNSTATE;
  if (batch.state_sig < 0 || batch.state_sig >= kMaxStateSig) {
    detail::WarnInvalidBatchViewOnce(
        "Ignoring BatchView: state_sig=" + std::to_string(batch.state_sig) +
        " is outside [0, " + std::to_string(kMaxStateSig) + ").");
    return nullptr;
  }

  // Coerce offsets and states to contiguous arrays and check their dimensions.
  out->offsets = py::array_t<float, py::array::c_style | py::array::forcecast>(
      obj.attr("offsets"));
  out->states = py::array_t<double, py::array::c_style | py::array::forcecast>(
      obj.attr("states"));
  const int state_size = mj_stateSize(model, batch.state_sig);
  const size_t min_offsets = static_cast<size_t>(batch.nsim) * 3;
  if (static_cast<size_t>(out->offsets.size()) < min_offsets) {
    detail::WarnInvalidBatchViewOnce(
        "Ignoring BatchView: offsets has " +
        std::to_string(out->offsets.size()) + " elements, expected at least " +
        std::to_string(min_offsets) +
        " for nsim=" + std::to_string(batch.nsim) + ".");
    return nullptr;
  }
  if (out->states.ndim() != 2 || out->states.shape(0) != batch.nsim ||
      out->states.shape(1) != state_size) {
    detail::WarnInvalidBatchViewOnce(
        "Ignoring BatchView: states shape does not match expected (" +
        std::to_string(batch.nsim) + ", " + std::to_string(state_size) +
        ") for state_sig=" + std::to_string(batch.state_sig) + ".");
    return nullptr;
  }
  batch.offsets = out->offsets.data();
  batch.states = out->states.data();

  // Optional per-simulation warning status array.
  py::object status_obj = py::getattr(obj, "status", py::none());
  if (!status_obj.is_none()) {
    out->status =
        py::array_t<int, py::array::c_style | py::array::forcecast>(status_obj);
    if (static_cast<size_t>(out->status.size()) >=
        static_cast<size_t>(batch.nsim)) {
      batch.status = out->status.data();
    }
  }

  // Keep valid per-simulation model-field arrays and build C++ field views.
  py::dict model_fields = obj.attr("model_fields").cast<py::dict>();
  out->field_arrays.reserve(model_fields.size());
  out->field_names.reserve(model_fields.size());
  for (auto item : model_fields) {
    py::array array = py::array::ensure(item.second, py::array::c_style);
    if (!array || array.ndim() < 1 || array.shape(0) != batch.nsim ||
        array.nbytes() % batch.nsim != 0) {
      continue;
    }
    out->field_names.push_back(py::cast<std::string>(item.first));
    out->field_arrays.push_back(array);
  }
  out->fields.reserve(out->field_names.size());
  for (size_t i = 0; i < out->field_names.size(); ++i) {
    out->fields.push_back(BatchedModelField{
        out->field_names[i], out->field_arrays[i].data(),
        static_cast<size_t>(out->field_arrays[i].nbytes()) / batch.nsim});
  }
  batch.model_fields = out->fields;
  return out;
}

}  // namespace mujoco::studio

#endif  // MUJOCO_PYTHON_STUDIO_BATCH_VIEW_PY_H_
