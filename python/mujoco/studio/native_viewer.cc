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

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include <mujoco/render/filament/support/imgui_bridge.h>
#include <mujoco/studio/hal/graphics_mode.h>
#include <mujoco/studio/render/batched_model_scene.h>
#include <mujoco/studio/ux/imgui_widgets.h>
#include "render_filament.h"
#include "structs.h"
#include "studio/batch_view_py.h"
#include <pybind11/eval.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

using namespace mujoco;          // NOLINT(build/namespaces)
using namespace mujoco::python;  // NOLINT(build/namespaces)
using namespace mujoco::studio;  // NOLINT(build/namespaces)

namespace {

std::unique_ptr<ImguiBridge> MakeImguiBridge(mujoco::python::PyContext& ctx,
                                             PyScene& scene) {
  return std::make_unique<ImguiBridge>(ctx.get(), scene.get());
}

PyMesh CreatePointCloud(mujoco::python::PyContext& ctx,
                        std::string vertices) {
  // XYZ float3, RGBA ubyte4, size in UV.x. Filament reads asynchronously.
  constexpr size_t kStride = 6 * sizeof(float);
  const size_t count = vertices.size() / kStride;
  if (!count || vertices.size() % kStride ||
      count > std::numeric_limits<int>::max() / sizeof(uint32_t)) {
    throw py::value_error("Invalid point cloud buffer size.");
  }
  mjrfMeshConfig config;
  mjrf_defaultMeshConfig(&config);
  config.primitive_type = mjMESH_PRIMITIVE_TYPE_POINTS;
  config.max_vertices = config.max_indices = count;
  config.index_type = mjINDEX_TYPE_U32;
  config.interleaved = true;
  config.num_attributes = 3;
  config.attributes[0] = {mjVERTEX_ATTRIBUTE_USAGE_POSITION,
                          mjVERTEX_ATTRIBUTE_TYPE_FLOAT3};
  config.attributes[1] = {mjVERTEX_ATTRIBUTE_USAGE_COLOR,
                          mjVERTEX_ATTRIBUTE_TYPE_UBYTE4};
  config.attributes[2] = {mjVERTEX_ATTRIBUTE_USAGE_UV,
                          mjVERTEX_ATTRIBUTE_TYPE_FLOAT2};
  PyMesh mesh(ctx.get(), &config);
  mjrfMeshData data;
  mjrf_defaultMeshData(&data);
  data.num_vertices = data.num_indices = count;  // Generate sequential indices.
  auto* buffer = new std::string(std::move(vertices));
  data.vertices[0] = buffer->data();
  data.user_data = buffer;
  data.release = [](void* p) { delete static_cast<std::string*>(p); };
  mjrf_uploadMesh(mesh.get(), &data);
  return mesh;
}

intptr_t UploadImage(ImguiBridge& imgui_bridge, intptr_t tex_id,
                     const std::string img, int width, int height, int bpp) {
  py::gil_scoped_release no_gil;
  auto bytes = reinterpret_cast<const std::byte*>(img.data());
  const size_t num_bytes = img.size();
  return imgui_bridge.UploadImage(tex_id, {bytes, num_bytes}, width, height);
}

std::vector<mjvGeom> ExtractExtraGeoms(const py::iterable& extra_geoms) {
  std::vector<mjvGeom> geoms;
  geoms.reserve(py::len_hint(extra_geoms));
  for (py::handle item : extra_geoms) {
    const auto& geom_wrapper =
        py::cast<const mujoco::python::MjvGeomWrapper&>(item);
    if (geom_wrapper.get()) {
      geoms.push_back(*geom_wrapper.get());
    }
  }
  return geoms;
}

bool RenderToPixels(int gfx_mode) {
  return IsHeadless(static_cast<mujoco::studio::GraphicsMode>(gfx_mode));
}

std::unique_ptr<BatchedModelScene> MakeBatchedModelScene(
    mujoco::python::PyContext& ctx, PyScene& scene, MjModelWrapper& model,
    bool draw_labels) {
  BatchedModelScene::DrawTextAtFn draw_fn = draw_labels ? &DrawTextAt : nullptr;
  return std::make_unique<BatchedModelScene>(ctx.get(), scene.get(),
                                             model.get(), std::move(draw_fn));
}

void SyncBatchedModelScene(BatchedModelScene& model_scene, int width,
                           int height, MjModelWrapper& model,
                           MjDataWrapper& data,
                           const MjvPerturbWrapper* perturb,
                           MjvCameraWrapper& camera,
                           const MjvOptionWrapper* vis_options,
                           const py::iterable& extra_geoms, py::handle batch) {
  std::vector<mjvGeom> geoms = ExtractExtraGeoms(extra_geoms);
  std::unique_ptr<PyBatchView> view = ReadBatchView(batch, model.get());

  py::gil_scoped_release no_gil;
  model_scene.Sync(model.get(), data.get(), {0, 0, width, height},
                   vis_options ? vis_options->get() : nullptr,
                   perturb ? perturb->get() : nullptr, camera.get(), geoms,
                   view ? &view->batch : nullptr);
}

}  // namespace

namespace mujoco::python::studio {

void InitNativeViewer(pybind11::module_& m) {
  pybind11::module_::import("mujoco._structs");
  // Pre-import _render_filament when available so PyContext and PyScene are
  // registered in pybind11 before ImguiBridge and ModelScene bind them.
  try {
    pybind11::module_::import("mujoco._render_filament");
  } catch (const pybind11::error_already_set& e) {
    if (!e.matches(PyExc_ModuleNotFoundError)) {
      throw;
    }
  }
  {
    py::class_<ImguiBridge> cls(m, "ImguiBridge", py::module_local());
    cls.def(py::init(&MakeImguiBridge), py::arg("ctx"), py::arg("scene"),
            py::keep_alive<1, 2>(), py::keep_alive<1, 3>());
    cls.def("update", &ImguiBridge::Update);
    cls.def("upload_image", &UploadImage, py::arg("tex_id"), py::arg("img"),
            py::arg("width"), py::arg("height"), py::arg("bpp"));
  }
  {
    py::class_<BatchedModelScene> cls(m, "BatchedModelScene",
                                      py::module_local());
    cls.def(py::init(&MakeBatchedModelScene), py::arg("ctx"), py::arg("scene"),
            py::arg("model"), py::arg("draw_labels") = false,
            py::keep_alive<1, 2>(), py::keep_alive<1, 3>(),
            py::keep_alive<1, 4>());
    cls.def("sync", &SyncBatchedModelScene, py::arg("width"), py::arg("height"),
            py::arg("model"), py::arg("data"), py::arg("perturb"),
            py::arg("camera"), py::arg("vis_options"),
            py::arg("extra_geoms") = py::tuple(),
            py::arg("batch") = py::none());
  }
  m.def("create_point_cloud", &CreatePointCloud);
  m.def("render_to_pixels", &RenderToPixels);
}

}  // namespace mujoco::python::studio

#ifndef MUJOCO_STUDIO_COMBINED_MODULE
PYBIND11_MODULE(native_viewer_cc, m, pybind11::mod_gil_not_used()) {
  pybind11::module_::import("mujoco._render_filament");
  mujoco::python::studio::InitNativeViewer(m);
}
#endif
