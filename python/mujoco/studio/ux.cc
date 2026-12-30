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

// Python bindings for MuJoCo platform UX components.

#include <array>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>
#include <implot_internal.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include <mujoco/studio/sim/sim_history.h>
#include <mujoco/studio/sim/step_control.h>
#include <mujoco/studio/ux/camera_control.h>
#include <mujoco/studio/ux/console.h>
#include <mujoco/studio/ux/gui.h>
#include <mujoco/studio/ux/gui_helpers.h>
#include <mujoco/studio/ux/imgui_widgets.h>
#include <mujoco/studio/ux/ini_settings.h>
#include <mujoco/studio/ux/interaction.h>
#include <mujoco/studio/ux/picture_gui.h>
#include <mujoco/studio/ux/status_bar.h>
#include <mujoco/studio/ux/theme.h>
#include "specs_wrapper.h"
#include "structs.h"
#include "studio/batch_view_py.h"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;

namespace {

struct UxState {
  // Read/edited by playbar_gui
  int speed_index = 0;

  // Read/edited by state_gui
  std::vector<mjtNum> state;
  int state_sig = 0;

  // Read/edited by watch_gui
  char watch_field_name[256] = {0};
  int watch_field_index = 0;

  // Read/edited by camera_selection_gui
  int camera_index = mujoco::studio::kTumbleCameraIdx;

  // Read/edited by view_gizmo_gui.
  mujoco::studio::ViewGizmoAnimation view_gizmo_animation;

  // Read/edited by simulation_gui.
  int key_idx = -1;
  int nthread = 0;
  bool update_threadpool = false;

  // Read/edited by playbar_gui and timeline_scrubber_gui.
  mujoco::studio::SimulationTimelineState timeline;
};

struct RenderFlags {
  std::array<uint8_t, mjNRNDFLAG> flags = {0};
};

// Unwinds every ImGui and ImPlot Begin*/Push* left open since NewFrame()
// without asserting or spamming debug logs, so the stacks are as they were
// right after NewFrame() and later UI code and EndFrame() run normally.
bool UnwindImGuiFrame() {
  ImGuiContext* ctx = ImGui::GetCurrentContext();
  if (ctx == nullptr || !ctx->WithinFrameScope) return false;
  ImGuiIO& io = ctx->IO;
  const bool enable_assert = io.ConfigErrorRecoveryEnableAssert;
  const bool enable_debug_log = io.ConfigErrorRecoveryEnableDebugLog;
  const bool enable_tooltip = io.ConfigErrorRecoveryEnableTooltip;
  io.ConfigErrorRecoveryEnableAssert = false;
  io.ConfigErrorRecoveryEnableDebugLog = false;
  io.ConfigErrorRecoveryEnableTooltip = false;
  ImGui::ErrorRecoveryTryToRecoverState(&ctx->StackSizesInNewFrame);
  io.ConfigErrorRecoveryEnableAssert = enable_assert;
  io.ConfigErrorRecoveryEnableDebugLog = enable_debug_log;
  io.ConfigErrorRecoveryEnableTooltip = enable_tooltip;

  if (ImPlotContext* plot_ctx = ImPlot::GetCurrentContext();
      plot_ctx != nullptr) {
    if (plot_ctx->CurrentPlot != nullptr) {
      ImPlotItemGroup& items = plot_ctx->CurrentPlot->Items;
      for (int i = 0; i < items.GetItemCount(); ++i) {
        items.GetItemByIndex(i)->SeenThisFrame = false;
      }
    }
    if (plot_ctx->CurrentSubplot != nullptr) {
      ImPlotItemGroup& items = plot_ctx->CurrentSubplot->Items;
      for (int i = 0; i < items.GetItemCount(); ++i) {
        items.GetItemByIndex(i)->SeenThisFrame = false;
      }
    }
    ImPlot::ResetCtxForNextPlot(plot_ctx);
    ImPlot::ResetCtxForNextSubplot(plot_ctx);
    ImPlot::ResetCtxForNextAlignedPlots(plot_ctx);
    plot_ctx->CurrentItems = nullptr;
    if (plot_ctx->ColorModifiers.Size > 0) {
      ImPlot::PopStyleColor(plot_ctx->ColorModifiers.Size);
    }
    if (plot_ctx->StyleModifiers.Size > 0) {
      ImPlot::PopStyleVar(plot_ctx->StyleModifiers.Size);
    }
    if (plot_ctx->ColormapModifiers.Size > 0) {
      ImPlot::PopColormap(plot_ctx->ColormapModifiers.Size);
    }
  }
  return true;
}

using RgbaTuple = std::tuple<float, float, float, float>;
using ButtonColorTuple = std::tuple<RgbaTuple, RgbaTuple, RgbaTuple>;

RgbaTuple ColorTuple(const ImVec4& c) {
  return {c.x, c.y, c.z, c.w};
}

ButtonColorTuple ButtonColorTuples(const mujoco::studio::ButtonColors& c) {
  return {ColorTuple(c.text), ColorTuple(c.hover), ColorTuple(c.active)};
}

// Reports a bad radio selection to Python; the C++ widgets abort on one.
void CheckRadioSelection(int selected, size_t count) {
  if (selected < 0 || static_cast<size_t>(selected) >= count) {
    throw py::index_error("selected index " + std::to_string(selected) +
                          " is not one of the " + std::to_string(count) +
                          " segments");
  }
}

// Binds mujoco::studio::IniSettings.
void RegisterIniSettings(py::module_& m) {
  using mujoco::studio::IniSettings;
  const auto no_gil = py::call_guard<py::gil_scoped_release>();

  m.attr("DEFAULT_INI_PATH") = std::string(mujoco::studio::kDefaultIniPath);

  py::class_<IniSettings>(
      m, "IniSettings",
      "Shared INI persistence for Dear ImGui layout and [Studio][*] sections.")
      .def(py::init([](std::string ini_path, std::string default_ini_path) {
             return IniSettings({
                 .ini_path = std::move(ini_path),
                 .default_ini_path = std::move(default_ini_path),
             });
           }),
           py::arg("ini_path") = std::string(mujoco::studio::kDefaultIniPath),
           py::arg("default_ini_path") = "")
      .def("load", &IniSettings::Load, no_gil,
           "Loads settings from ini_path or default_ini_path; returns True if "
           "loaded.")
      .def("save", &IniSettings::Save, no_gil,
           "Writes Dear ImGui layout and Studio sections to ini_path.")
      .def("reset", &IniSettings::Reset, no_gil,
           "Deletes ini_path, clears open-window state, and reloads any "
           "fallback.")
      .def("apply_window_state_storage", &IniSettings::ApplyWindowStateStorage,
           no_gil,
           "Applies pending collapsing-header state to submitted windows.")
      .def("get", &IniSettings::Get, py::arg("section"), py::arg("key"),
           py::arg("default"),
           "Returns a numeric value from [Studio][section], or default.")
      .def("set", &IniSettings::Set, py::arg("section"), py::arg("key"),
           py::arg("value"), "Stores a numeric value in [Studio][section].")
      .def("get_theme", &IniSettings::GetTheme, py::arg("default"),
           "Returns the theme from [Studio][UX], or default.")
      .def("set_theme", &IniSettings::SetTheme, py::arg("theme"),
           "Stores the theme in [Studio][UX].");
}

}  // namespace

namespace mujoco::python::studio {

void InitUx(py::module_& m) {
  py::module_::import("mujoco._structs");
  py::class_<RenderFlags>(m, "RenderFlags")
      .def(py::init<>())
      .def_readwrite("flags", &RenderFlags::flags);

  m.doc() = "MuJoCo platform UX components.";

  py::enum_<mujoco::studio::GuiTheme>(m, "GuiTheme")
      .value("LIGHT", mujoco::studio::GuiTheme::kLight)
      .value("DARK", mujoco::studio::GuiTheme::kDark)
      .value("CLASSIC", mujoco::studio::GuiTheme::kClassic);

  py::class_<UxState>(m, "UxState")
      .def(py::init<>())
      .def_readwrite("speed_index", &UxState::speed_index)
      .def_readwrite("state", &UxState::state)
      .def_readwrite("state_sig", &UxState::state_sig)
      .def_readwrite("watch_field_index", &UxState::watch_field_index)
      .def_readwrite("camera_index", &UxState::camera_index)
      .def_readwrite("key_idx", &UxState::key_idx)
      .def_readwrite("nthread", &UxState::nthread)
      .def_readwrite("update_threadpool", &UxState::update_threadpool)
      .def_property(
          "sim_head_time",
          [](const UxState& self) { return self.timeline.sim_head_time; },
          [](UxState& self, double val) { self.timeline.sim_head_time = val; })
      .def_property(
          "history_size",
          [](const UxState& self) { return self.timeline.history_size; },
          [](UxState& self, int val) { self.timeline.SetHistorySize(val); })
      .def_property(
          "history_index",
          [](const UxState& self) { return self.timeline.history_index; },
          [](UxState& self, int val) { self.timeline.SetHistoryIndex(val); })
      .def_property(
          "watch_field_name",
          [](const UxState& self) {
            return std::string(self.watch_field_name);
          },
          [](UxState& self, const std::string& val) {
            std::snprintf(self.watch_field_name, sizeof(self.watch_field_name),
                          "%s", val.c_str());
          });

  m.def(
      "setup_theme",
      [](mujoco::studio::GuiTheme theme) {
        py::gil_scoped_release no_gil;
        mujoco::studio::SetupTheme(theme);
      },
      py::arg("theme"), "Set up Dear ImGui visual theme.");

  m.def(
      "has_light_background",
      []() {
        py::gil_scoped_release no_gil;
        return mujoco::studio::HasLightBackground();
      },
      "Returns True when the active ImGui style has a light background "
      "(False if no ImGui context is current).");

  m.def(
      "log_level_color",
      [](int level) {
        if (level < mjLOG_DEBUG || level > mjLOG_ERROR) {
          throw py::value_error("Invalid mjtLogLevel value: " +
                                std::to_string(level));
        }
        py::gil_scoped_release no_gil;
        return ColorTuple(
            mujoco::studio::LogLevelColor(static_cast<mjtLogLevel>(level)));
      },
      py::arg("level"),
      "Returns the theme-adapted RGBA color (r, g, b, a) for an mjtLogLevel.");

  py::class_<mujoco::studio::ButtonColors>(m, "ButtonColors")
      .def_property_readonly(
          "text",
          [](const mujoco::studio::ButtonColors& c) {
            return ColorTuple(c.text);
          },
          "Text RGBA color tuple.")
      .def_property_readonly(
          "hover",
          [](const mujoco::studio::ButtonColors& c) {
            return ColorTuple(c.hover);
          },
          "Hover background RGBA color tuple.")
      .def_property_readonly(
          "active",
          [](const mujoco::studio::ButtonColors& c) {
            return ColorTuple(c.active);
          },
          "Active background RGBA color tuple.")
      .def(
          "__eq__",
          [](const mujoco::studio::ButtonColors& a,
             const mujoco::studio::ButtonColors& b) {
            return ButtonColorTuples(a) == ButtonColorTuples(b);
          },
          py::is_operator());

  m.def(
      "positive_button_colors",
      []() {
        py::gil_scoped_release no_gil;
        return mujoco::studio::PositiveButtonColors();
      },
      "Returns ButtonColors (text, hover, active RGBA tuples) for a quiet "
      "green button.");

  m.def(
      "destructive_button_colors",
      []() {
        py::gil_scoped_release no_gil;
        return mujoco::studio::DestructiveButtonColors();
      },
      "Returns ButtonColors (text, hover, active RGBA tuples) for a quiet "
      "red button.");

  m.def(
      "text_disabled",
      [](const std::string& text, bool wrapped) {
        py::gil_scoped_release no_gil;
        mujoco::studio::ImGui_TextDisabled(text.c_str(), wrapped);
      },
      py::arg("text"), py::kw_only(), py::arg("wrapped") = false,
      "Draws muted text using ImGui's TextDisabled color.");

  m.def(
      "set_item_tooltip",
      [](const std::string& text, bool immediate) {
        py::gil_scoped_release no_gil;
        mujoco::studio::ImGui_SetItemTooltip(text.c_str(), immediate);
      },
      py::arg("text"), py::kw_only(), py::arg("immediate") = false,
      "Shows a tooltip when the previous item is hovered, even if that item "
      "is disabled; with immediate it appears without ImGui's hover delay.");

  m.def(
      "shortcut_button",
      [](const std::string& id, const std::string& label,
         const std::string& shortcut, const std::string& icon, float pad_x) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::ImGui_ShortcutButton(
            id.c_str(), label.c_str(), shortcut.c_str(), icon.c_str(), pad_x);
      },
      py::arg("id"), py::arg("label"), py::kw_only(), py::arg("shortcut") = "",
      py::arg("icon") = "", py::arg("pad_x") = 6.0f,
      "Draws a full-width, frame-height button with optional left icon, "
      "label, and right-aligned shortcut pill. Returns True when clicked.");

  py::class_<mujoco::studio::RadioSegment>(m, "RadioSegment")
      .def(py::init<std::string, std::string, std::string, bool>(),
           py::arg("label") = "", py::arg("tooltip") = "",
           py::arg("disabled_tooltip") = "", py::arg("enabled") = true)
      .def_readwrite("label", &mujoco::studio::RadioSegment::label)
      .def_readwrite("tooltip", &mujoco::studio::RadioSegment::tooltip)
      .def_readwrite("disabled_tooltip",
                     &mujoco::studio::RadioSegment::disabled_tooltip)
      .def_readwrite("enabled", &mujoco::studio::RadioSegment::enabled);

  m.def(
      "segmented_radio",
      [](const std::string& id,
         const std::vector<mujoco::studio::RadioSegment>& segments,
         int selected) {
        CheckRadioSelection(selected, segments.size());
        py::gil_scoped_release no_gil;
        const bool changed = mujoco::studio::ImGui_SegmentedRadio(
            id.c_str(), segments, &selected);
        return std::make_tuple(changed, selected);
      },
      py::arg("id"), py::arg("segments"), py::arg("selected"),
      "Draws the segments as a row of joined text buttons, exactly one of "
      "which is selected. Clicking an enabled segment selects it. Returns "
      "(changed, selected).");

  m.def(
      "segmented_icon_radio",
      [](const std::string& id,
         const std::vector<mujoco::studio::RadioSegment>& segments,
         int selected, std::pair<float, float> size, py::function draw_icon) {
        CheckRadioSelection(selected, segments.size());
        if (!(size.first > 0.0f && size.second > 0.0f)) {
          throw py::value_error("size dimensions must be positive");
        }
        // The GIL is held throughout: draw_icon calls back into Python.
        // Capture any exception instead of unwinding through the C++ widget
        // library, which may be built with exceptions disabled, and let the
        // radio finish closing its ImGui group and ID scopes first.
        std::exception_ptr callback_error;
        const bool changed = mujoco::studio::ImGui_SegmentedIconRadio(
            id.c_str(), segments, &selected, ImVec2(size.first, size.second),
            [&draw_icon, &callback_error](int index, const ImRect& rect,
                                          ImU32 fg, ImU32 bg) {
              if (callback_error) return;
              try {
                draw_icon(index, std::make_pair(rect.Min.x, rect.Min.y),
                          std::make_pair(rect.Max.x, rect.Max.y), fg, bg);
              } catch (...) {
                callback_error = std::current_exception();
              }
            });
        if (callback_error) {
          std::rethrow_exception(callback_error);
        }
        return std::make_tuple(changed, selected);
      },
      py::arg("id"), py::arg("segments"), py::arg("selected"), py::arg("size"),
      py::arg("draw_icon"),
      "Like segmented_radio, but every segment has the given (width, height) "
      "size and is painted by draw_icon(index, rect_min, rect_max, fg, bg). "
      "The rect corners are (x, y) tuples; fg and bg are packed ImGui colors "
      "for the content and for the segment's fill. Returns (changed, "
      "selected).");

  m.def(
      "title_bar_icon_button",
      [](const std::string& id, const std::string& icon, bool active,
         const std::string& tooltip) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::ImGui_TitleBarIconButton(
            id.c_str(), icon.c_str(), active, tooltip.c_str());
      },
      py::arg("id"), py::arg("icon"), py::kw_only(), py::arg("active") = false,
      py::arg("tooltip") = "",
      "Draws a compact square icon button on the right edge of the current "
      "window's title bar (or dock tab bar when docked), beside any close "
      "button. Returns True when clicked.");

  // FontAwesome 4 glyphs from Studio's bundled icon font (imgui_widgets.h).
  m.attr("ICON_FA_CHEVRON_LEFT") = mujoco::studio::ICON_FA_CHEVRON_LEFT;
  m.attr("ICON_FA_CHEVRON_RIGHT") = mujoco::studio::ICON_FA_CHEVRON_RIGHT;
  m.attr("ICON_FA_COMMENT") = mujoco::studio::ICON_FA_COMMENT;
  m.attr("ICON_FA_DESKTOP") = mujoco::studio::ICON_FA_DESKTOP;
  m.attr("ICON_FA_EXCLAMATION_TRIANGLE") =
      mujoco::studio::ICON_FA_EXCLAMATION_TRIANGLE;
  m.attr("ICON_FA_PHOTO_CAMERA") = mujoco::studio::ICON_FA_PHOTO_CAMERA;
  m.attr("ICON_FA_QUESTION_CIRCLE") = mujoco::studio::ICON_FA_QUESTION_CIRCLE;

  m.def(
      "set_imgui_context",
      [](intptr_t ptr) {
        ImGui::SetCurrentContext(reinterpret_cast<ImGuiContext*>(ptr));
      },
      py::arg("ptr"), "Set ImGui context pointer.");

  // Each pybind extension module holds its own copy of the ImGui/ImPlot
  // globals (extension modules are loaded RTLD_LOCAL), so the viewer that
  // owns the contexts must share the pointers with this module. Without
  // this, the plotting GUIs would dereference a null ImPlot context.
  m.def(
      "set_implot_context",
      [](intptr_t ptr) {
        ImPlot::SetCurrentContext(reinterpret_cast<ImPlotContext*>(ptr));
      },
      py::arg("ptr"), "Set ImPlot context pointer.");

  m.def(
      "unwind_imgui_frame",
      []() {
        py::gil_scoped_release no_gil;
        return UnwindImGuiFrame();
      },
      "Unwinds every ImGui and ImPlot Begin*/Push* left open since NewFrame() "
      "without asserting; returns whether a frame was in progress.");

  m.def(
      "configure_docking_layout",
      [](bool show_playbar, float status_bar_height) {
        py::gil_scoped_release no_gil;
        ImVec4 r = mujoco::studio::ConfigureDockingLayout(show_playbar,
                                                          status_bar_height);
        return std::make_tuple(r.x, r.y, r.z, r.w);
      },
      py::arg("show_playbar") = false, py::arg("status_bar_height") = 0.0f,
      "Configure the docking layout with Options (left) and Inspector (right) "
      "panes, reserving status_bar_height pixels at the bottom (0 when "
      "hidden) and placing the PlayBar window above it when show_playbar is "
      "true. Returns (x, y, w, h) of the central workspace area.");

  m.def(
      "get_dock_nodes",
      []() {
        mujoco::studio::DockNodes nodes;
        {
          py::gil_scoped_release no_gil;
          nodes = mujoco::studio::GetDockNodes();
        }
        // Omit zero (absent) dock IDs from the returned dict.
        py::dict result;
        auto add = [&](const char* key, ImGuiID id) {
          if (id != 0) result[py::str(key)] = id;
        };
        add("root", nodes.root);
        add("main", nodes.main);
        add("options", nodes.options);
        add("inspector", nodes.inspector);
        add("properties", nodes.properties);
        add("console", nodes.console);
        add("profiler", nodes.profiler);
        return result;
      },
      "Returns a dict mapping standard Studio dock node names ('root', 'main', "
      "'options', 'inspector', 'properties', 'console', 'profiler') to their "
      "non-zero Dear ImGui dock IDs.");

  m.def(
      "cycle_wireframe_mode",
      [](mjrfRenderOpts& render_opts, mjrDrawMode draw_mode) -> mjrDrawMode {
        mujoco::studio::CycleWireframeMode(render_opts.wireframe.mode,
                                           draw_mode);
        return draw_mode;
      },
      py::arg("render_opts"), py::arg("draw_mode"),
      "Cycle wireframe rendering (disabled, exclusive, overlay), modifying "
      "render_opts. Returns the new draw mode.");

  m.def(
      "viewport_overlay_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvCameraWrapper& camera, UxState& ux_state,
         mujoco::python::MjvOptionWrapper& vis_options,
         mjrfRenderOpts& render_opts, mjrDrawMode draw_mode,
         const std::array<float, 4>& workspace_rect) -> mjrDrawMode {
        py::gil_scoped_release no_gil;
        mujoco::studio::ViewportOverlayGui(
            model.get(), *camera.get(), ux_state.camera_index,
            vis_options.get(), &render_opts, &draw_mode,
            ImVec4(workspace_rect[0], workspace_rect[1], workspace_rect[2],
                   workspace_rect[3]));
        return draw_mode;
      },
      py::arg("model"), py::arg("camera"), py::arg("ux_state"),
      py::arg("vis_options"), py::arg("render_opts"), py::arg("draw_mode"),
      py::arg("workspace_rect"),
      "Render the viewport overlay (camera/align split pill and quick toggles "
      "for common visualization flags, modifying vis_options and render_opts) "
      "in the top-left corner of workspace_rect (x, y, w, h) as returned by "
      "configure_docking_layout. Modifies ux_state.camera_index and returns "
      "the new draw mode.");

  m.def(
      "reset_history",
      [](mujoco::studio::SimHistory* history, UxState& ux_state,
         py::object model_obj, py::object data_obj) {
        mjModel* model =
            py::cast<mujoco::python::MjModelWrapper&>(model_obj).get();
        mjData* data = py::cast<mujoco::python::MjDataWrapper&>(data_obj).get();
        py::gil_scoped_release no_gil;
        mujoco::studio::ResetHistory(*history, ux_state.timeline, model, data);
      },
      py::arg("history"), py::arg("ux_state"), py::arg("model"),
      py::arg("data"),
      "(Re)initialize the history buffer for the model, reset the timeline and "
      "record the current state as the first frame. Call on model load and "
      "after a reset.");

  m.def(
      "record_history",
      [](mujoco::studio::SimHistory* history, UxState& ux_state,
         py::object model_obj, py::object data_obj) {
        mjModel* model =
            py::cast<mujoco::python::MjModelWrapper&>(model_obj).get();
        mjData* data = py::cast<mujoco::python::MjDataWrapper&>(data_obj).get();
        py::gil_scoped_release no_gil;
        mujoco::studio::RecordHistoryFrame(*history, ux_state.timeline, model,
                                           data);
      },
      py::arg("history"), py::arg("ux_state"), py::arg("model"),
      py::arg("data"),
      "Append the current state to the history buffer and move the head of the "
      "timeline to it. Call whenever the simulation has advanced.");

  m.def(
      "load_history_frame",
      [](mujoco::studio::SimHistory* history, py::object model_obj,
         py::object data_obj, int index) {
        mjModel* model =
            py::cast<mujoco::python::MjModelWrapper&>(model_obj).get();
        mjData* data = py::cast<mujoco::python::MjDataWrapper&>(data_obj).get();
        py::gil_scoped_release no_gil;
        mujoco::studio::LoadHistoryFrame(*history, model, data, index);
      },
      py::arg("history"), py::arg("model"), py::arg("data"), py::arg("index"),
      "Load the history frame at `index` (0 is the most recent state) into "
      "`data`. A no-op if the frame is empty.");

  m.def(
      "simulation_gui",
      [](py::object model_obj, py::object data_obj, UxState& ux_state,
         py::function reset, py::function save_keyframe) {
        mjModel* model =
            py::cast<mujoco::python::MjModelWrapper&>(model_obj).get();
        mjData* data = py::cast<mujoco::python::MjDataWrapper&>(data_obj).get();
        // The GIL is held throughout: the callbacks call back into Python.
        mujoco::studio::SimulationGuiContext ctx;
        ctx.model = model;
        ctx.data = data;
        ctx.key_idx = &ux_state.key_idx;
        ctx.nthread = &ux_state.nthread;
        ctx.update_threadpool = &ux_state.update_threadpool;
        ctx.reset = [&reset]() { reset(); };
        ctx.save_keyframe = [&save_keyframe]() { save_keyframe(); };
        mujoco::studio::SimulationGui(ctx);
      },
      py::arg("model"), py::arg("data"), py::arg("ux_state"), py::arg("reset"),
      py::arg("save_keyframe"),
      "Render the Simulation panel: keyframes and thread count (reset, reload "
      "and the transport controls are in playbar_gui). `reset` is called when "
      "a keyframe is picked, `save_keyframe` for its button.");

  m.def(
      "playbar_height",
      [](float viewport_width, float dpi_scale) {
        return mujoco::studio::PlaybarHeight(viewport_width, dpi_scale);
      },
      py::arg("viewport_width"), py::arg("dpi_scale") = 1.0f,
      "Height (in pixels) of the PlayBar window for the given viewport width "
      "and DPI scale.");

  m.def(
      "playbar_gui",
      [](py::object model_obj, py::object data_obj,
         mujoco::studio::StepControl& step_control, UxState& ux_state,
         py::function reset, py::function reload) {
        mjModel* model =
            py::cast<mujoco::python::MjModelWrapper&>(model_obj).get();
        mjData* data = py::cast<mujoco::python::MjDataWrapper&>(data_obj).get();
        // The GIL is held throughout: the callbacks call back into Python.
        mujoco::studio::PlaybarGui(
            model, data, step_control, ux_state.timeline, ux_state.speed_index,
            [&reset]() { reset(); }, [&reload]() { reload(); });
      },
      py::arg("model"), py::arg("data"), py::arg("step_control"),
      py::arg("ux_state"), py::arg("reset"), py::arg("reload"),
      "Render the playbar: reset and reload, transport buttons, the speed "
      "selector and the timeline scrubber. Modifies ux_state.history_index and "
      "ux_state.speed_index; calls `reset` and `reload` for their buttons.");

  m.def(
      "timeline_scrubber_gui",
      [](py::object model_obj, py::object data_obj,
         mujoco::studio::StepControl* step_control, UxState& ux_state) {
        mjModel* model =
            py::cast<mujoco::python::MjModelWrapper&>(model_obj).get();
        mjData* data = py::cast<mujoco::python::MjDataWrapper&>(data_obj).get();
        py::gil_scoped_release no_gil;
        mujoco::studio::TimelineScrubberGui(model, data, *step_control,
                                            ux_state.timeline);
      },
      py::arg("model"), py::arg("data"), py::arg("step_control"),
      py::arg("ux_state"),
      "Render the timeline scrubber widget (spine + draggable knob).");

  m.def(
      "theme_select_gui",
      [](mujoco::studio::GuiTheme theme) {
        py::gil_scoped_release no_gil;
        bool changed = mujoco::studio::ThemeSelectGui(&theme);
        return std::make_tuple(changed, theme);
      },
      py::arg("theme"),
      "Render the GUI theme selector. Returns (changed, theme).");

  m.def(
      "theme_menu_gui",
      [](mujoco::studio::GuiTheme theme) {
        py::gil_scoped_release no_gil;
        bool changed = mujoco::studio::ThemeMenuGui(&theme);
        return std::make_tuple(changed, theme);
      },
      py::arg("theme"), "Render the Theme menu. Returns (changed, theme).");

  RegisterIniSettings(m);

  m.def(
      "label_selection_gui",
      [](mujoco::python::MjvOptionWrapper& vis_options) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::LabelSelectionGui(vis_options.get());
      },
      py::arg("vis_options"), "Render the visualization label selection GUI.");

  m.def(
      "frame_selection_gui",
      [](mujoco::python::MjvOptionWrapper& vis_options) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::FrameSelectionGui(vis_options.get());
      },
      py::arg("vis_options"), "Render the visualization frame selection GUI.");

  m.def(
      "camera_selection_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data,
         mujoco::python::MjvCameraWrapper& camera, UxState& ux_state) {
        py::gil_scoped_release no_gil;
        bool changed = mujoco::studio::CameraSelectionGui(
            model.get(), data.get(), *camera.get(), ux_state.camera_index);
        return changed;
      },
      py::arg("model"), py::arg("data"), py::arg("camera"), py::arg("ux_state"),
      "Render the camera selection GUI. Modifies ux_state.camera_index. "
      "Returns true if camera changed.");

  m.def(
      "view_gizmo_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data,
         mujoco::python::MjvCameraWrapper& camera, UxState& ux_state,
         const std::array<float, 4>& workspace_rect) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::ViewGizmoGui(
            model.get(), data.get(), *camera.get(), ux_state.camera_index,
            ux_state.view_gizmo_animation,
            ImVec4(workspace_rect[0], workspace_rect[1], workspace_rect[2],
                   workspace_rect[3]));
      },
      py::arg("model"), py::arg("data"), py::arg("camera"), py::arg("ux_state"),
      py::arg("workspace_rect"),
      "Renders the XYZ view gizmo in workspace_rect, the (x, y, w, h) from "
      "configure_docking_layout. May modify ux_state.camera_index. Returns "
      "true if the camera changed.");

  m.def(
      "set_camera",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvCameraWrapper& camera, int request_idx) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::SetCamera(model.get(), camera.get(),
                                         request_idx);
      },
      py::arg("model"), py::arg("camera"), py::arg("request_idx"),
      "Set the camera index and update the camera object.");

  m.def(
      "align_camera",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvCameraWrapper& camera, int camera_idx) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::AlignCamera(model.get(), camera.get(),
                                           camera_idx);
      },
      py::arg("model"), py::arg("camera"), py::arg("camera_idx"),
      "Recenter the camera on the model's home camera if valid, else the "
      "default free camera (switching fixed or tracking cameras to tumble). "
      "Returns the new camera index.");

  m.def(
      "is_chord_just_pressed",
      [](int chord) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::ImGui_IsChordJustPressed(
            static_cast<ImGuiKeyChord>(chord));
      },
      py::arg("chord"),
      "Returns true if the key chord was just pressed this frame and is not "
      "owned by an active widget or focused shortcut.");

  m.def(
      "set_speed_index",
      [](mujoco::studio::StepControl* step_control, int speed_index,
         int request_idx) {
        {
          py::gil_scoped_release no_gil;
          mujoco::studio::SetSpeedIndex(step_control, speed_index, request_idx);
        }
        return speed_index;
      },
      py::arg("step_control"), py::arg("speed_index"), py::arg("request_idx"),
      "Set the simulation speed index. Returns new_speed_index.");

  m.def(
      "physics_gui",
      [](mujoco::python::MjModelWrapper& model, mujoco::python::MjSpec* spec,
         float min_width) {
        py::gil_scoped_release no_gil;
        mujoco::studio::PhysicsGui(model.get(), spec ? spec->ptr : nullptr,
                                   min_width);
      },
      py::arg("model"), py::arg("spec") = nullptr,
      py::arg("min_width") = 150.0f, "Render the physics settings UI.");

  m.def(
      "rendering_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvOptionWrapper& vis_options) {
        py::gil_scoped_release no_gil;
        mujoco::studio::RenderingGui(model.get(), vis_options.get(), nullptr,
                                     150.0f);
      },
      py::arg("model"), py::arg("vis_options"),
      "Render the rendering settings UI.");

  m.def(
      "render_opts_gui",
      [](mjrfRenderOpts& render_opts, mjrDrawMode draw_mode) -> mjrDrawMode {
        py::gil_scoped_release no_gil;
        mujoco::studio::RenderOptsGui(&render_opts, &draw_mode);
        return draw_mode;
      },
      py::arg("render_opts"), py::arg("draw_mode"),
      "Render the render options UI. Returns the new draw mode.");

  m.def(
      "groups_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvOptionWrapper& vis_options, float min_width) {
        py::gil_scoped_release no_gil;
        mujoco::studio::GroupsGui(model.get(), vis_options.get(), min_width);
      },
      py::arg("model"), py::arg("vis_options"), py::arg("min_width") = 150.0f,
      "Render the visibility groups UI.");

  m.def(
      "visualization_gui",
      [](mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvOptionWrapper& vis_options,
         mujoco::python::MjvCameraWrapper& camera, float min_width) {
        py::gil_scoped_release no_gil;
        mujoco::studio::VisualizationGui(model.get(), vis_options.get(),
                                         camera.get(), min_width);
      },
      py::arg("model"), py::arg("vis_options"), py::arg("camera"),
      py::arg("min_width") = 150.0f, "Render the visualization settings UI.");

  m.def(
      "controls_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data,
         mujoco::python::MjvOptionWrapper& vis_options) {
        py::gil_scoped_release no_gil;
        mujoco::studio::ControlsGui(model.get(), data.get(), vis_options.get());
      },
      py::arg("model"), py::arg("data"), py::arg("vis_options"),
      "Render the actuator controls UI.");

  m.def(
      "joints_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data,
         mujoco::python::MjvOptionWrapper& vis_options) {
        py::gil_scoped_release no_gil;
        mujoco::studio::JointsGui(model.get(), data.get(), vis_options.get());
      },
      py::arg("model"), py::arg("data"), py::arg("vis_options"),
      "Render the joints UI.");

  m.def(
      "sensor_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data) {
        py::gil_scoped_release no_gil;
        mujoco::studio::SensorGui(model.get(), data.get());
      },
      py::arg("model"), py::arg("data"), "Render the sensor data plot.");

  m.def(
      "state_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data, UxState& ux_state,
         float min_width) {
        py::gil_scoped_release no_gil;
        mujoco::studio::StateGui(model.get(), data.get(), ux_state.state,
                                 ux_state.state_sig, min_width);
      },
      py::arg("model"), py::arg("data"), py::arg("ux_state"),
      py::arg("min_width") = 150.0f,
      "Render the state UI. Modifies ux_state.state and ux_state.state_sig.");

  m.def(
      "watch_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data, UxState& ux_state) {
        py::gil_scoped_release no_gil;
        mujoco::studio::WatchGui(
            model.get(), data.get(), ux_state.watch_field_name,
            sizeof(ux_state.watch_field_name), ux_state.watch_field_index);
      },
      py::arg("model"), py::arg("data"), py::arg("ux_state"),
      "Render the watch UI. Modifies ux_state.watch_field_name and "
      "ux_state.watch_field_index.");

  m.def(
      "noise_gui",
      [](mujoco::studio::StepControl* step_control) {
        py::gil_scoped_release no_gil;
        mujoco::studio::NoiseGui(step_control);
      },
      py::arg("step_control"), "Render the noise UI.");

  m.def(
      "convergence_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data) {
        py::gil_scoped_release no_gil;
        mujoco::studio::ConvergenceGui(model.get(), data.get());
      },
      py::arg("model"), py::arg("data"),
      "Render the solver convergence chart.");

  m.def(
      "counts_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data) {
        py::gil_scoped_release no_gil;
        mujoco::studio::CountsGui(model.get(), data.get());
      },
      py::arg("model"), py::arg("data"), "Render the solver counts chart.");

  m.def(
      "info_gui",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjDataWrapper& data, bool paused, float fps,
         float gpu_ms) {
        py::gil_scoped_release no_gil;
        mujoco::studio::InfoGui(model.get(), data.get(), paused, fps, gpu_ms);
      },
      py::arg("model"), py::arg("data"), py::arg("paused"), py::arg("fps"),
      py::arg("gpu_ms") = 0.0f, "Render the simulation info UI.");

  m.def(
      "init_console",
      []() {
        py::gil_scoped_release no_gil;
        mujoco::studio::Console::Init();
      },
      "Installs a MuJoCo log handler that adds messages to the Studio "
      "Console and passes them on to the previous handler. Only the first "
      "call installs it.");

  m.def(
      "clear_console",
      []() {
        py::gil_scoped_release no_gil;
        mujoco::studio::Console::Get().Clear();
      },
      "Clears all messages and resets counts in the Studio Console.");

  m.def(
      "add_console_message",
      [](int level, const std::string& message) {
        py::gil_scoped_release no_gil;
        mujoco::studio::Console::Get().Add(static_cast<mjtLogLevel>(level),
                                           message);
      },
      py::arg("level"), py::arg("message"),
      "Adds a message at the given mjtLogLevel to the Studio Console (not "
      "printed).");

  py::class_<mujoco::studio::ConsoleCounts>(m, "ConsoleCounts")
      .def_readonly("messages", &mujoco::studio::ConsoleCounts::messages)
      .def_readonly("warnings", &mujoco::studio::ConsoleCounts::warnings)
      .def_readonly("errors", &mujoco::studio::ConsoleCounts::errors);

  m.def(
      "get_console_counts",
      []() {
        py::gil_scoped_release no_gil;
        return mujoco::studio::Console::Get().GetCounts();
      },
      "Returns ConsoleCounts (messages, warnings, errors) for the Studio "
      "Console.");

  m.def(
      "get_console_lines",
      []() {
        py::gil_scoped_release no_gil;
        return mujoco::studio::Console::Get().GetLines();
      },
      "Returns a list of log lines currently in the Studio Console. It "
      "copies every line, so call it on demand, e.g. in tests and scripts, "
      "rather than every frame.");

  m.def(
      "console_gui",
      []() {
        py::gil_scoped_release no_gil;
        mujoco::studio::Console::Get().WindowGui();
      },
      "Renders the Studio Console table.");

  m.def(
      "console_status_gui",
      [](bool show_console) {
        py::gil_scoped_release no_gil;
        mujoco::studio::Console::Get().StatusGui(&show_console);
        return show_console;
      },
      py::arg("show_console"),
      "Renders the Console summary button in the status bar; returns whether "
      "the Console window should be shown.");

  m.def(
      "status_bar_height",
      []() {
        py::gil_scoped_release no_gil;
        return mujoco::studio::StatusBarHeight();
      },
      "Returns the DPI- and font-scaled height of the native status bar in "
      "logical pixels.");

  m.def(
      "status_bar_separator",
      []() {
        py::gil_scoped_release no_gil;
        mujoco::studio::StatusBarSeparator();
      },
      "Draws a dot separator between status bar items on the current line.");

  py::enum_<mujoco::studio::StatusBarAlignment>(m, "StatusBarAlignment")
      .value("LEFT", mujoco::studio::StatusBarAlignment::kLeft)
      .value("RIGHT", mujoco::studio::StatusBarAlignment::kRight);

  m.def(
      "begin_status_bar_window",
      [](mujoco::studio::StatusBarAlignment align,
         std::optional<std::array<float, 4>> status_bar_window) {
        py::gil_scoped_release no_gil;
        if (status_bar_window.has_value()) {
          const ImVec4 rect((*status_bar_window)[0], (*status_bar_window)[1],
                            (*status_bar_window)[2], (*status_bar_window)[3]);
          return mujoco::studio::BeginStatusBarWindow(align, &rect);
        }
        return mujoco::studio::BeginStatusBarWindow(align, nullptr);
      },
      py::arg("align") = mujoco::studio::StatusBarAlignment::kLeft,
      py::arg("status_bar_window") = std::nullopt,
      "Opens (or appends to) the StatusBar window on the requested side; "
      "call end_status_bar_window() only when this returns True.");

  m.def(
      "end_status_bar_window",
      []() {
        py::gil_scoped_release no_gil;
        mujoco::studio::EndStatusBarWindow();
      },
      "Closes a StatusBar section opened by begin_status_bar_window().");

  m.attr("FREE_CAMERA_IDX") = mujoco::studio::kFreeCameraIdx;
  m.attr("TUMBLE_CAMERA_IDX") = mujoco::studio::kTumbleCameraIdx;
  m.attr("TRACKING_CAMERA_IDX") = mujoco::studio::kTrackingCameraIdx;

  py::enum_<mujoco::studio::CameraMotion>(m, "CameraMotion")
      .value("ZOOM", mujoco::studio::CameraMotion::ZOOM)
      .value("ORBIT", mujoco::studio::CameraMotion::ORBIT)
      .value("TRUCK_PEDESTAL", mujoco::studio::CameraMotion::TRUCK_PEDESTAL)
      .value("TRUCK_DOLLY", mujoco::studio::CameraMotion::TRUCK_DOLLY)
      .value("PAN_TILT", mujoco::studio::CameraMotion::PAN_TILT)
      .value("PLANAR_MOVE_H", mujoco::studio::CameraMotion::PLANAR_MOVE_H)
      .value("PLANAR_MOVE_V", mujoco::studio::CameraMotion::PLANAR_MOVE_V)
      .export_values();

  m.def(
      "MoveCamera",
      [](const mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         mujoco::python::MjvCameraWrapper& cam,
         mujoco::studio::CameraMotion motion, mjtNum dx, mjtNum dy,
         float aspect_ratio) {
        py::gil_scoped_release no_gil;
        mujoco::studio::MoveCamera(model.get(), data.get(), cam.get(), motion,
                                   dx, dy, aspect_ratio);
      },
      py::arg("model"), py::arg("data"), py::arg("cam"), py::arg("motion"),
      py::arg("dx"), py::arg("dy"), py::arg("aspect_ratio") = 1.0f,
      "Moves the given camera.");

  m.attr("MIN_FLY_SPEED") = mujoco::studio::kMinFlySpeed;
  m.attr("TOUCH_PICK_TOLERANCE_PX") = mujoco::studio::kTouchPickTolerancePx;
  m.def(
      "is_touch_screen",
      []() {
        return ImGui::GetCurrentContext() != nullptr &&
               ImGui::GetIO().MouseSource == ImGuiMouseSource_TouchScreen;
      },
      "Returns True when Dear ImGui's current mouse input source is a direct "
      "touchscreen.");

  m.def(
      "view_camera",
      [](const mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvCameraWrapper& camera, float aspect_ratio) {
        const mjrCamera gl_camera = mujoco::studio::ViewCamera(
            model.get(), data.get(), camera.get(), aspect_ratio);
        py::object py_cam = py::module_::import("mujoco").attr("MjvGLCamera")();
        *py_cam.cast<mujoco::python::MjvGLCameraWrapper*>()->get() = gl_camera;
        return py_cam;
      },
      py::arg("model"), py::arg("data"), py::arg("camera"),
      py::arg("aspect_ratio"),
      "Derives the GL camera for a Studio primary viewport, applying fovy "
      "along the shorter viewport axis for free and tracking cameras.");

  m.def(
      "move_camera_with_mouse",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvCameraWrapper& camera, bool fly_camera) {
        const mujoco::studio::CameraInput input =
            mujoco::studio::ReadImGuiCameraInput();
        py::gil_scoped_release no_gil;
        return mujoco::studio::MoveCameraWithMouse(model.get(), camera.get(),
                                                   fly_camera, input);
      },
      py::arg("model"), py::arg("camera"), py::arg("fly_camera"),
      "Moves the camera with this frame's ImGui mouse drags and wheel as "
      "Studio maps them. Returns whether it moved.");

  m.def(
      "move_camera_with_keys",
      [](const mujoco::python::MjModelWrapper& model,
         mujoco::python::MjvCameraWrapper& camera, float speed) {
        const mujoco::studio::CameraInput input =
            mujoco::studio::ReadImGuiCameraInput();
        py::gil_scoped_release no_gil;
        const bool moved = mujoco::studio::MoveCameraWithKeys(
            model.get(), camera.get(), input, &speed);
        return std::make_tuple(moved, speed);
      },
      py::arg("model"), py::arg("camera"), py::arg("speed"),
      "Flies the fly camera with this frame's ImGui WASD/QE keys as Studio "
      "does. Returns (moved, speed), with the fly speed for the next frame.");

  m.def(
      "InitPerturb",
      [](const mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvCameraWrapper& cam,
         mujoco::python::MjvPerturbWrapper& pert, int active) {
        py::gil_scoped_release no_gil;
        mujoco::studio::InitPerturb(model.get(), data.get(), cam.get(),
                                    pert.get(),
                                    static_cast<mjtPertBit>(active));
      },
      py::arg("model"), py::arg("data"), py::arg("cam"), py::arg("pert"),
      py::arg("active"), "Initializes mouse perturbation.");

  m.def(
      "MovePerturb",
      [](const mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvCameraWrapper& cam,
         mujoco::python::MjvPerturbWrapper& pert, int action, mjtNum reldx,
         mjtNum reldy, float aspect_ratio) {
        py::gil_scoped_release no_gil;
        mujoco::studio::MovePerturb(model.get(), data.get(), cam.get(),
                                    pert.get(), static_cast<mjtMouse>(action),
                                    reldx, reldy, aspect_ratio);
      },
      py::arg("model"), py::arg("data"), py::arg("cam"), py::arg("pert"),
      py::arg("action"), py::arg("reldx"), py::arg("reldy"),
      py::arg("aspect_ratio") = 1.0f, "Moves mouse perturbation.");

  py::class_<mujoco::studio::PickResult>(m, "PickResult")
      .def_readwrite("dist", &mujoco::studio::PickResult::dist)
      .def_readwrite("body", &mujoco::studio::PickResult::body)
      .def_readwrite("geom", &mujoco::studio::PickResult::geom)
      .def_readwrite("flex", &mujoco::studio::PickResult::flex)
      .def_readwrite("skin", &mujoco::studio::PickResult::skin)
      .def_property(
          "point",
          [](const mujoco::studio::PickResult& res) {
            return py::make_tuple(res.point[0], res.point[1], res.point[2]);
          },
          [](mujoco::studio::PickResult& res, const py::tuple& t) {
            res.point[0] = t[0].cast<mjtNum>();
            res.point[1] = t[1].cast<mjtNum>();
            res.point[2] = t[2].cast<mjtNum>();
          });

  m.def(
      "Pick",
      [](const mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvGLCameraWrapper& cam, float x, float y,
         float aspect_ratio, const mujoco::python::MjvOptionWrapper& opt,
         float tolerance) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::Pick(model.get(), data.get(), *cam.get(), x, y,
                                    aspect_ratio, opt.get(), tolerance);
      },
      py::arg("model"), py::arg("data"), py::arg("cam"), py::arg("x"),
      py::arg("y"), py::arg("aspect_ratio"), py::arg("opt"),
      py::arg("tolerance") = 0.0f,
      "Picks object under cursor using an explicit GL camera.");

  m.def(
      "Pick",
      [](const mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvCameraWrapper& cam, float x, float y,
         float aspect_ratio, const mujoco::python::MjvOptionWrapper& opt,
         float tolerance) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::Pick(model.get(), data.get(), cam.get(), x, y,
                                    aspect_ratio, opt.get(), tolerance);
      },
      py::arg("model"), py::arg("data"), py::arg("cam"), py::arg("x"),
      py::arg("y"), py::arg("aspect_ratio"), py::arg("opt"),
      py::arg("tolerance") = 0.0f, "Picks object under cursor.");

  m.def(
      "PickBatch",
      [](mujoco::python::MjModelWrapper& model,
         const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvCameraWrapper& cam, float x, float y,
         float aspect_ratio, const mujoco::python::MjvOptionWrapper& opt,
         py::handle batch) {
        std::unique_ptr<mujoco::studio::PyBatchView> view =
            mujoco::studio::ReadBatchView(batch, model.get());
        int sim = -1;
        mujoco::studio::PickResult picked;
        if (view == nullptr) {
          py::gil_scoped_release no_gil;
          picked = mujoco::studio::Pick(
              model.get(), data.get(),
              mujoco::studio::ViewCamera(model.get(), data.get(), cam.get(),
                                         aspect_ratio),
              x, y, aspect_ratio, opt.get());
        } else {
          py::gil_scoped_release no_gil;
          sim = view->batch.active_sim;
          std::unique_ptr<mjData, void (*)(mjData*)> scratch_data(
              mj_makeData(model.get()), mj_deleteData);
          picked = mujoco::studio::PickBatch(
              model.get(), data.get(), scratch_data.get(), view->batch,
              cam.get(), x, y, aspect_ratio, opt.get(), &sim);
        }
        return py::make_tuple(picked, sim);
      },
      py::arg("model"), py::arg("data"), py::arg("cam"), py::arg("x"),
      py::arg("y"), py::arg("aspect_ratio"), py::arg("opt"), py::arg("batch"),
      "Picks the object under the cursor across the simulations of a batch "
      "(a batch.BatchView, or None for the active simulation only); returns "
      "the pick result and the index of the simulation it is in.");

  m.def(
      "camera_to_string",
      [](const mujoco::python::MjDataWrapper& data,
         const mujoco::python::MjvCameraWrapper& camera) {
        py::gil_scoped_release no_gil;
        return mujoco::studio::CameraToString(data.get(), camera.get());
      },
      py::arg("data"), py::arg("camera"),
      "Returns an XML string representation of the camera.");

  // Picture-in-picture state and GUI binding for Python viewer plugins.
  py::class_<mujoco::studio::PipSource>(m, "PipSource")
      .def(py::init<std::string, ImTextureID, float>(), py::arg("name") = "",
           py::arg("texture") = ImTextureID_Invalid,
           py::arg("aspect_ratio") = 1.0f)
      .def_readwrite("name", &mujoco::studio::PipSource::name)
      .def_readwrite("texture", &mujoco::studio::PipSource::texture)
      .def_readwrite("aspect_ratio", &mujoco::studio::PipSource::aspect_ratio);

  py::class_<mujoco::studio::PipState>(m, "PipState")
      .def(py::init<>())
      .def_readwrite("camera", &mujoco::studio::PipState::camera)
      .def_readwrite("texture", &mujoco::studio::PipState::texture);

  m.def(
      "pip_gui",
      [](const std::vector<mujoco::studio::PipSource>& sources,
         std::vector<mujoco::studio::PipState> pips) {
        py::gil_scoped_release no_gil;
        mujoco::studio::PipGui(sources, &pips);
        return pips;
      },
      py::arg("sources"), py::arg("pips"));
}
}  // namespace mujoco::python::studio

#ifndef MUJOCO_STUDIO_COMBINED_MODULE
PYBIND11_MODULE(ux, m, pybind11::mod_gil_not_used()) {
  mujoco::python::studio::InitUx(m);
}
#endif
