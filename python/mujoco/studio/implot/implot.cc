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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>
#define NAMESPACE ImPlot
#include "dear_imgui_macros.h"
#include <implot.h>
#include <pybind11/eval.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

// NOLINTBEGIN(whitespace/line_length)

namespace py = pybind11;

// Non-null C-string wrapper: rejects Python None with TypeError (unlike raw
// `const char*`, which pybind11 converts from None to nullptr) while forwarding
// implicitly to `const char*` in C++ calls. Mirrors DearImGuiString in
// dear_imgui.cc; kept distinct to avoid cross-extension type_caster clashes.
struct ImPlotString {
  std::string value;
  const char* c_str() const { return value.c_str(); }
  operator const char*() const { return value.c_str(); }  // NOLINT(runtime/explicit)
};

PYBIND11_NAMESPACE_BEGIN(PYBIND11_NAMESPACE)
namespace detail {
template <>
struct type_caster<ImPlotString> {
  PYBIND11_TYPE_CASTER(ImPlotString, const_name("str"));

  bool load(handle src, bool convert) {
    string_caster<std::string> caster;
    if (!caster.load(src, convert)) {
      return false;
    }
    value.value = std::move(static_cast<std::string&>(caster));
    return true;
  }

  static handle cast(const ImPlotString& src, return_value_policy policy,
                     handle parent) {
    return string_caster<std::string>::cast(src.value, policy, parent);
  }
};
}  // namespace detail
PYBIND11_NAMESPACE_END(PYBIND11_NAMESPACE)

using ImString = ImPlotString;
using ImNullableString = const char*;
static constexpr const ImVec2 ImVec2_Zero = ImVec2(0.0f, 0.0f);
static constexpr const ImVec2 ImVec2_One = ImVec2(1.0f, 1.0f);
static constexpr const ImVec2 ImVec2_NegOne_Zero = ImVec2(-1.0f, 0.0f);
static constexpr const ImVec4 ImVec4_One = ImVec4(1.0f, 1.0f, 1.0f, 1.0f);

namespace {

// ImPlot::SetupAxisFormat copies fmt into a 16-byte buffer (15 bytes + NUL) and
// passes it to vsnprintf with a single double argument.
void ValidateAxisFormatSpec(const char* fmt) {
  if (fmt == nullptr) {
    return;
  }
  constexpr size_t kMaxLen = 15;
  const size_t len = std::strlen(fmt);
  if (len > kMaxLen) {
    throw py::value_error("SetupAxisFormat fmt is " + std::to_string(len) +
                          " bytes; ImPlot allows at most " +
                          std::to_string(kMaxLen));
  }
  bool saw_spec = false;
  for (const char* p = fmt; (p = std::strchr(p, '%')) != nullptr; ++p) {
    ++p;
    if (*p == '%') {
      continue;
    }
    if (saw_spec) {
      throw py::value_error("SetupAxisFormat fmt '" + std::string(fmt) +
                            "' allows at most one conversion specifier");
    }
    saw_spec = true;
    p += std::strspn(p, "-+ #0");  // flags
    p += std::strspn(p, "0123456789");  // width
    if (*p == '.') {
      ++p;
      p += std::strspn(p, "0123456789");  // precision
    }
    if (std::string_view("fFeEgGaA").find(*p) == std::string_view::npos) {
      throw py::value_error(
          "SetupAxisFormat fmt '" + std::string(fmt) +
          "' must use only literals, '%%', and at most one floating-point "
          "specifier (%[flags][width][.precision][fFeEgGaA])");
    }
  }
}

ImPlotSpec MakePlotSpec(
    int flags, int offset, int stride, size_t count,
    std::initializer_list<std::pair<const char*, size_t>> arrays) {
  const int eff_stride =
      (stride == IMPLOT_AUTO) ? static_cast<int>(sizeof(double)) : stride;
  if (eff_stride < 0 ||
      eff_stride % static_cast<int>(sizeof(double)) != 0) {
    throw py::value_error(
        "stride must be IMPLOT_AUTO (-1) or a non-negative multiple of " +
        std::to_string(sizeof(double)) + ", got " + std::to_string(stride));
  }
  if (count > static_cast<size_t>(std::numeric_limits<int>::max() / 2)) {
    throw py::value_error("array length " + std::to_string(count) +
                          " exceeds supported maximum");
  }
  const uint64_t stride_elems =
      static_cast<uint64_t>(eff_stride) / sizeof(double);
  const uint64_t required_elems =
      count == 0 ? 0 : static_cast<uint64_t>(count - 1) * stride_elems + 1;
  for (const auto& [name, size] : arrays) {
    if (size < count) {
      throw py::value_error(std::string(name) + " has " + std::to_string(size) +
                            " elements, need at least " +
                            std::to_string(count) + " to match xs");
    }
    if (required_elems > size) {
      throw py::value_error(
          std::string(name) + " has " + std::to_string(size) +
          " elements, need at least " + std::to_string(required_elems) +
          " for count=" + std::to_string(count) +
          " with stride=" + std::to_string(eff_stride));
    }
  }
  // ImPlot wraps spec.Offset modulo count via ImPosMod, so any int is safe.
  ImPlotSpec spec;
  spec.Flags = flags;
  spec.Offset = offset;
  spec.Stride = stride;
  return spec;
}

void ValidateSubplotRatios(const char* name, const std::vector<float>& ratios,
                           int count) {
  if (ratios.size() != static_cast<size_t>(count)) {
    throw py::value_error(std::string(name) + " must have exactly " +
                          std::to_string(count) + " elements, got " +
                          std::to_string(ratios.size()));
  }
  float sum = 0.0f;
  for (int i = 0; i < count; ++i) {
    const float v = ratios[i];
    if (!std::isfinite(v) || v < 0.0f) {
      throw py::value_error(std::string(name) + "[" + std::to_string(i) +
                            "] must be finite and non-negative, got " +
                            std::to_string(v));
    }
    sum += v;
  }
  if (!std::isfinite(sum) || sum <= 0.0f) {
    throw py::value_error(std::string(name) +
                          " must have a finite positive sum, got " +
                          std::to_string(sum));
  }
}

}  // namespace

PYBIND11_MODULE(implot, m) {
  // Import dear_imgui to make types like ImVec2 available.
  py::module_::import("mujoco.studio.dear_imgui.dear_imgui");

  // Each pybind module holds its own ImGui/ImPlot context globals
  m.def(
      "set_imgui_context",
      [](intptr_t ptr) {
        ImGui::SetCurrentContext(reinterpret_cast<ImGuiContext*>(ptr));
      },
      py::arg("ptr"), "Set ImGui context pointer.");
  m.def(
      "set_implot_context",
      [](intptr_t ptr) {
        ImPlot::SetCurrentContext(reinterpret_cast<ImPlotContext*>(ptr));
      },
      py::arg("ptr"), "Set ImPlot context pointer.");
  m.def(
      "CreateContext",
      []() { return reinterpret_cast<uintptr_t>(ImPlot::CreateContext()); },
      "Creates a context and makes it current; returns its handle.");
  m.def(
      "DestroyContext",
      [](uintptr_t ptr) {
        ImPlot::DestroyContext(reinterpret_cast<ImPlotContext*>(ptr));
      },
      py::arg("ptr") = 0, "Destroys the given context (0: the current one).");

  // Types.
  py::class_<ImPlotPoint>(m, "Point")
      .def(py::init<>())
      .def(py::init<double, double>(), py::arg("_x"), py::arg("_y"))
      .def(py::init([](std::tuple<double, double> v) {
        return ImPlotPoint(std::get<0>(v), std::get<1>(v));
      }))
      .def_readwrite("x", &ImPlotPoint::x)
      .def_readwrite("y", &ImPlotPoint::y);
  py::implicitly_convertible<py::tuple, ImPlotPoint>();
  py::implicitly_convertible<py::list, ImPlotPoint>();

  py::class_<ImPlotRange>(m, "Range")
      .def(py::init<>())
      .def(py::init<double, double>(), py::arg("_min"), py::arg("_max"))
      .def(py::init([](std::tuple<double, double> v) {
        return ImPlotRange(std::get<0>(v), std::get<1>(v));
      }))
      .def_readwrite("min", &ImPlotRange::Min)
      .def_readwrite("max", &ImPlotRange::Max);
  py::implicitly_convertible<py::tuple, ImPlotRange>();
  py::implicitly_convertible<py::list, ImPlotRange>();

  py::class_<ImPlotRect>(m, "Rect")
      .def(py::init<>())
      .def(py::init<double, double, double, double>(),
           py::arg("x_min"), py::arg("x_max"), py::arg("y_min"), py::arg("y_max"))
      .def(py::init([](const ImPlotRange& x, const ImPlotRange& y) {
        return ImPlotRect(x.Min, x.Max, y.Min, y.Max);
      }), py::arg("x"), py::arg("y"))
      .def_readwrite("x", &ImPlotRect::X)
      .def_readwrite("y", &ImPlotRect::Y)
      .def("Contains", static_cast<bool (ImPlotRect::*)(const ImPlotPoint&) const>(&ImPlotRect::Contains), py::arg("p"))
      .def("Contains", static_cast<bool (ImPlotRect::*)(double, double) const>(&ImPlotRect::Contains), py::arg("x"), py::arg("y"))
      .def("Size", &ImPlotRect::Size)
      .def("Clamp", static_cast<ImPlotPoint (ImPlotRect::*)(const ImPlotPoint&) const>(&ImPlotRect::Clamp), py::arg("p"))
      .def("Clamp", static_cast<ImPlotPoint (ImPlotRect::*)(double, double) const>(&ImPlotRect::Clamp), py::arg("x"), py::arg("y"))
      .def("Min", &ImPlotRect::Min)
      .def("Max", &ImPlotRect::Max);

  // Enumerations.
  // Each enum that defines a C++ *_None value binds "None_" instead of the
  // reserved Python keyword "None".

  py::enum_<ImAxis_>(m, "Axis")
      .value("X1", ImAxis_X1)
      .value("X2", ImAxis_X2)
      .value("X3", ImAxis_X3)
      .value("Y1", ImAxis_Y1)
      .value("Y2", ImAxis_Y2)
      .value("Y3", ImAxis_Y3);

  py::enum_<ImPlotFlags_>(m, "Flags")
      .value("None_", ImPlotFlags_None)
      .value("NoTitle", ImPlotFlags_NoTitle)
      .value("NoLegend", ImPlotFlags_NoLegend)
      .value("NoMouseText", ImPlotFlags_NoMouseText)
      .value("NoInputs", ImPlotFlags_NoInputs)
      .value("NoMenus", ImPlotFlags_NoMenus)
      .value("NoBoxSelect", ImPlotFlags_NoBoxSelect)
      .value("NoFrame", ImPlotFlags_NoFrame)
      .value("Equal", ImPlotFlags_Equal)
      .value("Crosshairs", ImPlotFlags_Crosshairs)
      .value("CanvasOnly", ImPlotFlags_CanvasOnly);

  py::enum_<ImPlotAxisFlags_>(m, "AxisFlags")
      .value("None_", ImPlotAxisFlags_None)
      .value("NoLabel", ImPlotAxisFlags_NoLabel)
      .value("NoGridLines", ImPlotAxisFlags_NoGridLines)
      .value("NoTickMarks", ImPlotAxisFlags_NoTickMarks)
      .value("NoTickLabels", ImPlotAxisFlags_NoTickLabels)
      .value("NoInitialFit", ImPlotAxisFlags_NoInitialFit)
      .value("NoMenus", ImPlotAxisFlags_NoMenus)
      .value("NoSideSwitch", ImPlotAxisFlags_NoSideSwitch)
      .value("NoHighlight", ImPlotAxisFlags_NoHighlight)
      .value("Opposite", ImPlotAxisFlags_Opposite)
      .value("Foreground", ImPlotAxisFlags_Foreground)
      .value("Invert", ImPlotAxisFlags_Invert)
      .value("AutoFit", ImPlotAxisFlags_AutoFit)
      .value("RangeFit", ImPlotAxisFlags_RangeFit)
      .value("PanStretch", ImPlotAxisFlags_PanStretch)
      .value("LockMin", ImPlotAxisFlags_LockMin)
      .value("LockMax", ImPlotAxisFlags_LockMax)
      .value("Lock", ImPlotAxisFlags_Lock)
      .value("NoDecorations", ImPlotAxisFlags_NoDecorations)
      .value("AuxDefault", ImPlotAxisFlags_AuxDefault);

  py::enum_<ImPlotSubplotFlags_>(m, "SubplotFlags")
      .value("None_", ImPlotSubplotFlags_None)
      .value("NoTitle", ImPlotSubplotFlags_NoTitle)
      .value("NoLegend", ImPlotSubplotFlags_NoLegend)
      .value("NoMenus", ImPlotSubplotFlags_NoMenus)
      .value("NoResize", ImPlotSubplotFlags_NoResize)
      .value("NoAlign", ImPlotSubplotFlags_NoAlign)
      .value("ShareItems", ImPlotSubplotFlags_ShareItems)
      .value("LinkRows", ImPlotSubplotFlags_LinkRows)
      .value("LinkCols", ImPlotSubplotFlags_LinkCols)
      .value("LinkAllX", ImPlotSubplotFlags_LinkAllX)
      .value("LinkAllY", ImPlotSubplotFlags_LinkAllY)
      .value("ColMajor", ImPlotSubplotFlags_ColMajor);

  py::enum_<ImPlotLegendFlags_>(m, "LegendFlags")
      .value("None_", ImPlotLegendFlags_None)
      .value("NoButtons", ImPlotLegendFlags_NoButtons)
      .value("NoHighlightItem", ImPlotLegendFlags_NoHighlightItem)
      .value("NoHighlightAxis", ImPlotLegendFlags_NoHighlightAxis)
      .value("NoMenus", ImPlotLegendFlags_NoMenus)
      .value("Outside", ImPlotLegendFlags_Outside)
      .value("Horizontal", ImPlotLegendFlags_Horizontal)
      .value("Sort", ImPlotLegendFlags_Sort)
      .value("Reverse", ImPlotLegendFlags_Reverse);

  py::enum_<ImPlotMouseTextFlags_>(m, "MouseTextFlags")
      .value("None_", ImPlotMouseTextFlags_None)
      .value("NoAuxAxes", ImPlotMouseTextFlags_NoAuxAxes)
      .value("NoFormat", ImPlotMouseTextFlags_NoFormat)
      .value("ShowAlways", ImPlotMouseTextFlags_ShowAlways);

  py::enum_<ImPlotDragToolFlags_>(m, "DragToolFlags")
      .value("None_", ImPlotDragToolFlags_None)
      .value("NoCursors", ImPlotDragToolFlags_NoCursors)
      .value("NoFit", ImPlotDragToolFlags_NoFit)
      .value("NoInputs", ImPlotDragToolFlags_NoInputs)
      .value("Delayed", ImPlotDragToolFlags_Delayed);

  py::enum_<ImPlotColormapScaleFlags_>(m, "ColormapScaleFlags")
      .value("None_", ImPlotColormapScaleFlags_None)
      .value("NoLabel", ImPlotColormapScaleFlags_NoLabel)
      .value("Opposite", ImPlotColormapScaleFlags_Opposite)
      .value("Invert", ImPlotColormapScaleFlags_Invert);

  py::enum_<ImPlotItemFlags_>(m, "ItemFlags")
      .value("None_", ImPlotItemFlags_None)
      .value("NoLegend", ImPlotItemFlags_NoLegend)
      .value("NoFit", ImPlotItemFlags_NoFit);

  py::enum_<ImPlotLineFlags_>(m, "LineFlags")
      .value("None_", ImPlotLineFlags_None)
      .value("Segments", ImPlotLineFlags_Segments)
      .value("Loop", ImPlotLineFlags_Loop)
      .value("SkipNaN", ImPlotLineFlags_SkipNaN)
      .value("NoClip", ImPlotLineFlags_NoClip)
      .value("Shaded", ImPlotLineFlags_Shaded);

  py::enum_<ImPlotScatterFlags_>(m, "ScatterFlags")
      .value("None_", ImPlotScatterFlags_None)
      .value("NoClip", ImPlotScatterFlags_NoClip);

  py::enum_<ImPlotStairsFlags_>(m, "StairsFlags")
      .value("None_", ImPlotStairsFlags_None)
      .value("PreStep", ImPlotStairsFlags_PreStep)
      .value("Shaded", ImPlotStairsFlags_Shaded);

  py::enum_<ImPlotShadedFlags_>(m, "ShadedFlags")
      .value("None_", ImPlotShadedFlags_None);

  py::enum_<ImPlotBarsFlags_>(m, "BarsFlags")
      .value("None_", ImPlotBarsFlags_None)
      .value("Horizontal", ImPlotBarsFlags_Horizontal);

  py::enum_<ImPlotBarGroupsFlags_>(m, "BarGroupsFlags")
      .value("None_", ImPlotBarGroupsFlags_None)
      .value("Horizontal", ImPlotBarGroupsFlags_Horizontal)
      .value("Stacked", ImPlotBarGroupsFlags_Stacked);

  py::enum_<ImPlotErrorBarsFlags_>(m, "ErrorBarsFlags")
      .value("None_", ImPlotErrorBarsFlags_None)
      .value("Horizontal", ImPlotErrorBarsFlags_Horizontal);

  py::enum_<ImPlotStemsFlags_>(m, "StemsFlags")
      .value("None_", ImPlotStemsFlags_None)
      .value("Horizontal", ImPlotStemsFlags_Horizontal);

  py::enum_<ImPlotInfLinesFlags_>(m, "InfLinesFlags")
      .value("None_", ImPlotInfLinesFlags_None)
      .value("Horizontal", ImPlotInfLinesFlags_Horizontal);

  py::enum_<ImPlotPieChartFlags_>(m, "PieChartFlags")
      .value("None_", ImPlotPieChartFlags_None)
      .value("Normalize", ImPlotPieChartFlags_Normalize)
      .value("IgnoreHidden", ImPlotPieChartFlags_IgnoreHidden)
      .value("Exploding", ImPlotPieChartFlags_Exploding);

  py::enum_<ImPlotHeatmapFlags_>(m, "HeatmapFlags")
      .value("None_", ImPlotHeatmapFlags_None)
      .value("ColMajor", ImPlotHeatmapFlags_ColMajor);

  py::enum_<ImPlotHistogramFlags_>(m, "HistogramFlags")
      .value("None_", ImPlotHistogramFlags_None)
      .value("Horizontal", ImPlotHistogramFlags_Horizontal)
      .value("Cumulative", ImPlotHistogramFlags_Cumulative)
      .value("Density", ImPlotHistogramFlags_Density)
      .value("NoOutliers", ImPlotHistogramFlags_NoOutliers)
      .value("ColMajor", ImPlotHistogramFlags_ColMajor);

  py::enum_<ImPlotDigitalFlags_>(m, "DigitalFlags")
      .value("None_", ImPlotDigitalFlags_None);

  py::enum_<ImPlotImageFlags_>(m, "ImageFlags")
      .value("None_", ImPlotImageFlags_None);

  py::enum_<ImPlotTextFlags_>(m, "TextFlags")
      .value("None_", ImPlotTextFlags_None)
      .value("Vertical", ImPlotTextFlags_Vertical);

  py::enum_<ImPlotDummyFlags_>(m, "DummyFlags")
      .value("None_", ImPlotDummyFlags_None);

  py::enum_<ImPlotCond_>(m, "Cond")
      .value("None_", ImPlotCond_None)
      .value("Always", ImPlotCond_Always)
      .value("Once", ImPlotCond_Once);

  py::enum_<ImPlotCol_>(m, "Col")
      .value("FrameBg", ImPlotCol_FrameBg)
      .value("PlotBg", ImPlotCol_PlotBg)
      .value("PlotBorder", ImPlotCol_PlotBorder)
      .value("LegendBg", ImPlotCol_LegendBg)
      .value("LegendBorder", ImPlotCol_LegendBorder)
      .value("LegendText", ImPlotCol_LegendText)
      .value("TitleText", ImPlotCol_TitleText)
      .value("InlayText", ImPlotCol_InlayText)
      .value("AxisText", ImPlotCol_AxisText)
      .value("AxisGrid", ImPlotCol_AxisGrid)
      .value("AxisTick", ImPlotCol_AxisTick)
      .value("AxisBg", ImPlotCol_AxisBg)
      .value("AxisBgHovered", ImPlotCol_AxisBgHovered)
      .value("AxisBgActive", ImPlotCol_AxisBgActive)
      .value("Selection", ImPlotCol_Selection)
      .value("Crosshairs", ImPlotCol_Crosshairs);

  py::enum_<ImPlotStyleVar_>(m, "StyleVar")
      .value("DigitalSpacing", ImPlotStyleVar_DigitalSpacing)
      .value("PlotBorderSize", ImPlotStyleVar_PlotBorderSize)
      .value("MinorAlpha", ImPlotStyleVar_MinorAlpha)
      .value("MajorTickLen", ImPlotStyleVar_MajorTickLen)
      .value("MinorTickLen", ImPlotStyleVar_MinorTickLen)
      .value("MajorTickSize", ImPlotStyleVar_MajorTickSize)
      .value("MinorTickSize", ImPlotStyleVar_MinorTickSize)
      .value("MajorGridSize", ImPlotStyleVar_MajorGridSize)
      .value("MinorGridSize", ImPlotStyleVar_MinorGridSize)
      .value("PlotPadding", ImPlotStyleVar_PlotPadding)
      .value("LabelPadding", ImPlotStyleVar_LabelPadding)
      .value("LegendPadding", ImPlotStyleVar_LegendPadding)
      .value("LegendInnerPadding", ImPlotStyleVar_LegendInnerPadding)
      .value("LegendSpacing", ImPlotStyleVar_LegendSpacing)
      .value("MousePosPadding", ImPlotStyleVar_MousePosPadding)
      .value("AnnotationPadding", ImPlotStyleVar_AnnotationPadding)
      .value("FitPadding", ImPlotStyleVar_FitPadding)
      .value("PlotDefaultSize", ImPlotStyleVar_PlotDefaultSize)
      .value("PlotMinSize", ImPlotStyleVar_PlotMinSize)
      .value("DigitalPadding", ImPlotStyleVar_DigitalPadding);

  py::enum_<ImPlotScale_>(m, "Scale")
      .value("ImPlotScale_Linear", ImPlotScale_Linear)
      .value("ImPlotScale_Time", ImPlotScale_Time)
      .value("ImPlotScale_Log10", ImPlotScale_Log10)
      .value("ImPlotScale_SymLog", ImPlotScale_SymLog);

  py::enum_<ImPlotMarker_>(m, "Marker")
      .value("None_", ImPlotMarker_None)
      .value("Circle", ImPlotMarker_Circle)
      .value("Square", ImPlotMarker_Square)
      .value("Diamond", ImPlotMarker_Diamond)
      .value("Up", ImPlotMarker_Up)
      .value("Down", ImPlotMarker_Down)
      .value("Left", ImPlotMarker_Left)
      .value("Right", ImPlotMarker_Right)
      .value("Cross", ImPlotMarker_Cross)
      .value("Plus", ImPlotMarker_Plus)
      .value("Asterisk", ImPlotMarker_Asterisk);

  py::enum_<ImPlotLocation_>(m, "Location")
      .value("Center", ImPlotLocation_Center)
      .value("North", ImPlotLocation_North)
      .value("South", ImPlotLocation_South)
      .value("West", ImPlotLocation_West)
      .value("East", ImPlotLocation_East)
      .value("NorthWest", ImPlotLocation_NorthWest)
      .value("NorthEast", ImPlotLocation_NorthEast)
      .value("SouthWest", ImPlotLocation_SouthWest)
      .value("SouthEast", ImPlotLocation_SouthEast);

  // Functions.

  DEF3(BeginPlot, (ImString, title_id, ), (const ImVec2&, size, = ImVec2_NegOne_Zero), (ImPlotFlags, flags, = 0));
  DEF0(EndPlot);
  // Returns bool for ergonomics in conditionals; ImPlot's write-back of dragged
  // ratios into the by-value buffers is discarded (see docstring).
  m.def(
      "BeginSubplots",
      [](ImString title_id, int rows, int cols, const ImVec2& size,
         ImPlotSubplotFlags flags,
         std::optional<std::vector<float>> row_ratios,
         std::optional<std::vector<float>> col_ratios) {
        if (rows <= 0 || cols <= 0) {
          throw py::value_error("rows and cols must be positive, got rows=" +
                                std::to_string(rows) + ", cols=" +
                                std::to_string(cols));
        }
        if (rows > std::numeric_limits<int>::max() / cols) {
          throw py::value_error("rows * cols overflows int, got rows=" +
                                std::to_string(rows) + ", cols=" +
                                std::to_string(cols));
        }
        if (row_ratios.has_value()) {
          ValidateSubplotRatios("row_ratios", *row_ratios, rows);
        }
        if (col_ratios.has_value()) {
          ValidateSubplotRatios("col_ratios", *col_ratios, cols);
        }
        return ImPlot::BeginSubplots(
            title_id, rows, cols, size, flags,
            row_ratios.has_value() ? row_ratios->data() : nullptr,
            col_ratios.has_value() ? col_ratios->data() : nullptr);
      },
      py::arg("title_id"), py::arg("rows"), py::arg("cols"), py::arg("size"),
      py::arg("flags") = 0, py::arg("row_ratios") = std::nullopt,
      py::arg("col_ratios") = std::nullopt,
      "Begin a grid of subplots. When provided, row_ratios and col_ratios "
      "are applied as read-only per-frame overrides (splitter drags are not "
      "written back); pass them only on the initial frame for interactive "
      "resizing, or combine with SubplotFlags.NoResize.");
  DEF0(EndSubplots);
  DEF3(SetupAxis, (ImAxis, axis, ), (ImNullableString, label, = nullptr), (ImPlotAxisFlags, flags, = 0));
  DEF4(SetupAxisLimits, (ImAxis, axis, ), (double, v_min, ), (double, v_max, ), (ImPlotCond, cond, = ImPlotCond_Once));
  DEF4_F(SetupAxisTicks, (ImAxis, axis, ), (const std::vector<double>&, values, ), (const std::vector<std::string>&, labels, = std::vector<std::string>()), (bool, keep_default, = false), {
    if (!labels.empty() && labels.size() < values.size()) {
      throw py::value_error("labels must be empty or have at least " +
                            std::to_string(values.size()) + " elements, got " +
                            std::to_string(labels.size()));
    }
    if (values.size() > static_cast<size_t>(std::numeric_limits<int>::max())) {
      throw py::value_error("values length " + std::to_string(values.size()) +
                            " exceeds max int");
    }
    std::vector<const char*> c_labels;
    c_labels.reserve(labels.size());
    for (const auto& l : labels) {
      c_labels.push_back(l.c_str());
    }
    ImPlot::SetupAxisTicks(axis, values.data(), static_cast<int>(values.size()), c_labels.empty() ? nullptr : c_labels.data(), keep_default);
  });
  // SetupAxisLinks and SetNextAxisLinks are intentionally omitted: ImPlot
  // retains the raw double* pointers until EndPlot(), which cannot be safely
  // backed by immutable Python floats. Use BeginSubplots() with
  // SubplotFlags.LinkRows/LinkCols/LinkAllX/LinkAllY instead.
  DEF2_F(SetupAxisFormat, (ImAxis, axis, ), (ImNullableString, fmt, ), {
    ValidateAxisFormatSpec(fmt);
    ImPlot::SetupAxisFormat(axis, fmt);
  });
  DEF2(SetupAxisScale, (ImAxis, axis, ), (ImPlotScale, scale, ));
  DEF3(SetupAxisLimitsConstraints, (ImAxis, axis, ), (double, v_min, ), (double, v_max, ));
  DEF3(SetupAxisZoomConstraints, (ImAxis, axis, ), (double, z_min, ), (double, z_max, ));
  DEF4(SetupAxes, (ImNullableString, x_label, ), (ImNullableString, y_label, ), (ImPlotAxisFlags, x_flags, = 0), (ImPlotAxisFlags, y_flags, = 0));
  DEF5(SetupAxesLimits, (double, x_min, ), (double, x_max, ), (double, y_min, ), (double, y_max, ), (ImPlotCond, cond, = ImPlotCond_Once));
  DEF2(SetupLegend, (ImPlotLocation, location, ), (ImPlotLegendFlags, flags, = 0));
  DEF2(SetupMouseText, (ImPlotLocation, location, ), (ImPlotMouseTextFlags, flags, = 0));
  DEF0(SetupFinish);
  DEF4(SetNextAxisLimits, (ImAxis, axis, ), (double, v_min, ), (double, v_max, ), (ImPlotCond, cond, = ImPlotCond_Once));
  DEF1(SetNextAxisToFit, (ImAxis, axis, ));
  DEF5(SetNextAxesLimits, (double, x_min, ), (double, x_max, ), (double, y_min, ), (double, y_max, ), (ImPlotCond, cond, = ImPlotCond_Once));
  DEF0_F(SetNextAxesToFit, {
    return ImPlot::SetNextAxesToFit();
  });
  DEF6_F(PlotLine, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (ImPlotLineFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotLine(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), spec);
  });
  DEF6_F(PlotScatter, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (ImPlotScatterFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotScatter(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), spec);
  });
  DEF6_F(PlotStairs, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (ImPlotStairsFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotStairs(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), spec);
  });
  DEF7_F(PlotShaded, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (double, yref, = 0), (ImPlotShadedFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotShaded(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), yref, spec);
  });
  DEF7_F(PlotShaded, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys1, ), (const std::vector<double>&, ys2, ), (ImPlotShadedFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys1", ys1.size()}, {"ys2", ys2.size()}});
    return ImPlot::PlotShaded(label_id, xs.data(), ys1.data(), ys2.data(), static_cast<int>(xs.size()), spec);
  });
  DEF7_F(PlotBars, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (double, bar_size, ), (ImPlotBarsFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotBars(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), bar_size, spec);
  });
  DEF7_F(PlotErrorBars, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (const std::vector<double>&, err, ), (ImPlotErrorBarsFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}, {"err", err.size()}});
    return ImPlot::PlotErrorBars(label_id, xs.data(), ys.data(), err.data(), static_cast<int>(xs.size()), spec);
  });
  DEF8_F(PlotErrorBars, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (const std::vector<double>&, neg, ), (const std::vector<double>&, pos, ), (ImPlotErrorBarsFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}, {"neg", neg.size()}, {"pos", pos.size()}});
    return ImPlot::PlotErrorBars(label_id, xs.data(), ys.data(), neg.data(), pos.data(), static_cast<int>(xs.size()), spec);
  });
  DEF7_F(PlotStems, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (double, ref, = 0), (ImPlotStemsFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotStems(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), ref, spec);
  });
  DEF6_F(PlotDigital, (ImString, label_id, ), (const std::vector<double>&, xs, ), (const std::vector<double>&, ys, ), (ImPlotDigitalFlags, flags, = 0), (int, offset, = 0), (int, stride, = sizeof(double)), {
    const ImPlotSpec spec = MakePlotSpec(flags, offset, stride, xs.size(), {{"xs", xs.size()}, {"ys", ys.size()}});
    return ImPlot::PlotDigital(label_id, xs.data(), ys.data(), static_cast<int>(xs.size()), spec);
  });
  DEF8_F(PlotImage, (ImString, label_id, ), (ImTextureID, tex_ref, ), (const ImPlotPoint&, bounds_min, ), (const ImPlotPoint&, bounds_max, ), (const ImVec2&, uv0, = ImVec2_Zero), (const ImVec2&, uv1, = ImVec2_One), (const ImVec4&, tint_col, = ImVec4_One), (ImPlotImageFlags, flags, = 0), {
    ImPlotSpec spec;
    spec.Flags = flags;
    return ImPlot::PlotImage(label_id, ImTextureRef(tex_ref), bounds_min, bounds_max, uv0, uv1, tint_col, spec);
  });
  DEF5_F(PlotText, (ImString, text, ), (double, x, ), (double, y, ), (const ImVec2&, pix_offset, = ImVec2_Zero), (ImPlotTextFlags, flags, = 0), {
    ImPlotSpec spec;
    spec.Flags = flags;
    return ImPlot::PlotText(text, x, y, pix_offset, spec);
  });
  DEF2_F(PlotDummy, (ImString, label_id, ), (ImPlotDummyFlags, flags, = 0), {
    ImPlotSpec spec;
    spec.Flags = flags;
    return ImPlot::PlotDummy(label_id, spec);
  });
  DEF6_F(DragPoint, (int, id, ), (double, x, ), (double, y, ), (const ImVec4&, col, ), (float, size, = 4), (ImPlotDragToolFlags, flags, = 0), {
    bool clicked = false;
    bool hovered = false;
    bool held = false;
    const bool modified = ImPlot::DragPoint(id, &x, &y, col, size, flags, &clicked, &hovered, &held);
    return std::make_tuple(modified, x, y, clicked, hovered, held);
  });
  DEF5_F(DragLineX, (int, id, ), (double, x, ), (const ImVec4&, col, ), (float, thickness, = 1), (ImPlotDragToolFlags, flags, = 0), {
    bool clicked = false;
    bool hovered = false;
    bool held = false;
    const bool modified = ImPlot::DragLineX(id, &x, col, thickness, flags, &clicked, &hovered, &held);
    return std::make_tuple(modified, x, clicked, hovered, held);
  });
  DEF5_F(DragLineY, (int, id, ), (double, y, ), (const ImVec4&, col, ), (float, thickness, = 1), (ImPlotDragToolFlags, flags, = 0), {
    bool clicked = false;
    bool hovered = false;
    bool held = false;
    const bool modified = ImPlot::DragLineY(id, &y, col, thickness, flags, &clicked, &hovered, &held);
    return std::make_tuple(modified, y, clicked, hovered, held);
  });
  DEF7_F(DragRect, (int, id, ), (double, x1, ), (double, y1, ), (double, x2, ), (double, y2, ), (const ImVec4&, col, ), (ImPlotDragToolFlags, flags, = 0), {
    bool clicked = false;
    bool hovered = false;
    bool held = false;
    const bool modified = ImPlot::DragRect(id, &x1, &y1, &x2, &y2, col, flags, &clicked, &hovered, &held);
    return std::make_tuple(modified, x1, y1, x2, y2, clicked, hovered, held);
  });
  DEF6(Annotation, (double, x, ), (double, y, ), (const ImVec4&, col, ), (const ImVec2&, pix_offset, ), (bool, clamp, ), (bool, round, = false));
  DEF6_F(Annotation, (double, x, ), (double, y, ), (const ImVec4&, col, ), (const ImVec2&, pix_offset, ), (bool, clamp, ), (ImString, txt, ), {
    return ImPlot::Annotation(x, y, col, pix_offset, clamp, "%s", txt.c_str());
  });
  DEF3(TagX, (double, x, ), (const ImVec4&, col, ), (bool, round, = false));
  DEF3_F(TagX, (double, x, ), (const ImVec4&, col, ), (ImString, txt, ), {
    return ImPlot::TagX(x, col, "%s", txt.c_str());
  });
  DEF3(TagY, (double, y, ), (const ImVec4&, col, ), (bool, round, = false));
  DEF3_F(TagY, (double, y, ), (const ImVec4&, col, ), (ImString, txt, ), {
    return ImPlot::TagY(y, col, "%s", txt.c_str());
  });
  DEF1(SetAxis, (ImAxis, axis, ));
  DEF2(SetAxes, (ImAxis, x_axis, ), (ImAxis, y_axis, ));
  DEF3(PixelsToPlot, (const ImVec2&, pix, ), (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF4(PixelsToPlot, (float, x, ), (float, y, ), (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF3(PlotToPixels, (const ImPlotPoint&, plt, ), (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF4(PlotToPixels, (double, x, ), (double, y, ), (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF0(GetPlotPos);
  DEF0(GetPlotSize);
  DEF2(GetPlotMousePos, (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF2(GetPlotLimits, (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF0(IsPlotHovered);
  DEF1(IsAxisHovered, (ImAxis, axis, ));
  DEF0(IsSubplotsHovered);
  DEF0(IsPlotSelected);
  DEF2(GetPlotSelection, (ImAxis, x_axis, = IMPLOT_AUTO), (ImAxis, y_axis, = IMPLOT_AUTO));
  DEF0(CancelPlotSelection);
  DEF2(HideNextItem, (bool, hidden, = true), (ImPlotCond, cond, = ImPlotCond_Once));
  DEF2(BeginAlignedPlots, (ImString, group_id, ), (bool, vertical, = true));
  DEF0(EndAlignedPlots);
  DEF2(BeginLegendPopup, (ImString, label_id, ), (ImGuiMouseButton, mouse_button, = 1));
  DEF0(EndLegendPopup);
  DEF1(IsLegendEntryHovered, (ImString, label_id, ));
  DEF0(BeginDragDropTargetPlot);
  DEF1(BeginDragDropTargetAxis, (ImAxis, axis, ));
  DEF0(BeginDragDropTargetLegend);
  DEF0(EndDragDropTarget);
  DEF1(BeginDragDropSourcePlot, (ImGuiDragDropFlags, flags, = 0));
  DEF2(BeginDragDropSourceAxis, (ImAxis, axis, ), (ImGuiDragDropFlags, flags, = 0));
  DEF2(BeginDragDropSourceItem, (ImString, label_id, ), (ImGuiDragDropFlags, flags, = 0));
  DEF0(EndDragDropSource);
  DEF2(PushStyleColor, (ImPlotCol, idx, ), (ImU32, col, ));
  DEF2(PushStyleColor, (ImPlotCol, idx, ), (const ImVec4&, col, ));
  DEF1(PopStyleColor, (int, count, = 1));
  // Register int before float so Python int values reach the int overload
  // (which accepts both S32 and float style vars in ImPlot) instead of being
  // converted to float and triggering an assertion on integer style vars.
  DEF2(PushStyleVar, (ImPlotStyleVar, idx, ), (int, val, ));
  DEF2(PushStyleVar, (ImPlotStyleVar, idx, ), (float, val, ));
  DEF2(PushStyleVar, (ImPlotStyleVar, idx, ), (const ImVec2&, val, ));
  DEF1(PopStyleVar, (int, count, = 1));
  // four functions obsoleted in v1.0 of ImPlot:
  // SetNextLineStyle, SetNextFillStyle, SetNextMarkerStyle, SetNextErrorBarStyle
  DEF1(PushPlotClipRect, (float, expand, = 0));
  DEF0(PopPlotClipRect);
}

// NOLINTEND(whitespace/line_length)
