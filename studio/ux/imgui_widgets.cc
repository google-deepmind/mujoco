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

#include "studio/ux/imgui_widgets.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>
#include <mujoco/mujoco.h>
#include "studio/ux/theme.h"

namespace mujoco::studio {

void AppendIniSection(std::string& ini, const std::string& section, const KeyValues& key_values) {
  if (section.front() != '[' || section.back() != ']') {
    mju_error("Section must be enclosed in square brackets.");
  }
  ini += "\n" + std::string(section) + "\n";
  for (auto& [key, value] : key_values) {
    ini += key + "=" + value + "\n";
  }
}

KeyValues ReadIniSection(const std::string& contents, const std::string& section) {
  if (section.front() != '[' || section.back() != ']') {
    mju_error("Section must be enclosed in square brackets.");
  }
  bool in_section = false;

  KeyValues key_values;
  std::istringstream f(contents);
  std::string line;
  while (std::getline(f, line)) {
    if (line[0] == '[') {
      in_section = (line == section);
    } else if (in_section) {
      std::string::size_type pos = line.find('=');
      if (pos != std::string::npos) {
        key_values[line.substr(0, pos)] = line.substr(pos + 1);
      }
    }
  }
  return key_values;
}

ImGui_DataPtrTable::ImGui_DataPtrTable(float w1, float w2) {
  ImGui::BeginTable("##PropertiesTable", 2, ImGuiTableFlags_RowBg);
  const float width = GetStableAvailWidth();
  ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, width * w1);
  ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, width * w2);
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(3.0f, 0.0f));
}
ImGui_DataPtrTable::~ImGui_DataPtrTable() {
  ImGui::PopStyleVar();
  ImGui::EndTable();
}

void ImGui_DataPtrTable::SetPrefix(const char* prefix) { prefix_ = strlen(prefix); }

void ImGui_DataPtrTable::DataPtr(const char* label, const uintptr_t* ptr, int index, int n) {
  for (int i = 0; i < n; ++i) {
    MakeLabel(label, i, n);
    ImGui::Text("(%s)", &ptr[index + i] ? "[ptr]" : "null");
  }
}

void ImGui_DataPtrTable::DataPtr(const char* label, const char* ptr, int index, int n) {
  MakeLabel(label);
  ScopedStyle style;
  style.Color(ImGuiCol_Text, ImColor(255, 0, 0, 255));
  ImGui::Text("%s", "(char not implemented, please report bug)");
}

void ImGui_DataPtrTable::DataPtr(const char* label, const mjtByte* ptr, int index, int n) {
  for (int i = 0; i < n; ++i) {
    MakeLabel(label, i, n);
    ImGui::Text("%s", ptr[index + i] ? "true" : "false");
  }
}

void ImGui_DataPtrTable::DataPtr(const char* label, const mjtBool* ptr, int index, int n) {
  for (int i = 0; i < n; ++i) {
    MakeLabel(label, i, n);
    ImGui::Text("%s", ptr[index + i] ? "true" : "false");
  }
}

void ImGui_DataPtrTable::DataPtr(const char* label, const mjtSize* ptr, int index, int n) {
  Numeric(label, ptr, index, n);
}

void ImGui_DataPtrTable::DataPtr(const char* label, const int* ptr, int index, int n) {
  Numeric(label, ptr, index, n);
}

void ImGui_DataPtrTable::DataPtr(const char* label, const float* ptr, int index, int n) {
  Numeric(label, ptr, index, n);
}

void ImGui_DataPtrTable::DataPtr(const char* label, const double* ptr, int index, int n) {
  Numeric(label, ptr, index, n);
}

template <typename T>
void ImGui_DataPtrTable::Numeric(const char* label, const T* ptr, int index, int n) {
  const T* addr = ptr + index * n;

  using U = std::conditional_t<std::is_floating_point_v<T>, float, int>;

  // special treatment for NaNs.
  if constexpr (std::is_same_v<U, float>) {
    if (*addr != *addr) {
      MakeLabel(label);
      ImGui::Text("nan");
      return;
    }
  }

  constexpr const char* fmt1 = std::is_floating_point_v<U> ? "%f" : "%d";
  constexpr const char* fmt2 = std::is_floating_point_v<U> ? "%f  %f" : "%d  %d";
  constexpr const char* fmt3 = std::is_floating_point_v<U> ? "%f  %f  %f" : "%d  %d  %d";
  constexpr const char* fmt4 = std::is_floating_point_v<U> ? "%f  %f  %f  %f" : "%d  %d  %d  %d";

  auto text1 = [&](int offset) { ImGui::Text(fmt1, (U)(addr[offset])); };
  auto text2 = [&](int offset) { ImGui::Text(fmt2, (U)(addr[offset + 0]), (U)(addr[offset + 1])); };
  auto text3 = [&](int offset) {
    ImGui::Text(fmt3, (U)(addr[offset + 0]), (U)(addr[offset + 1]), (U)(addr[offset + 2]));
  };
  auto text4 = [&](int offset) {
    ImGui::Text(fmt4, (U)(addr[offset + 0]), (U)(addr[offset + 1]), (U)(addr[offset + 2]),
                (U)(addr[offset + 3]));
  };

  if (n == 1) {
    MakeLabel(label);
    text1(0);
  } else if (n == 2) {
    MakeLabel(label);
    text2(0);
  } else if (n == 3) {
    MakeLabel(label);
    text3(0);
  } else if (n == 4) {
    MakeLabel(label);
    text4(0);
  } else if (n == 6) {
    MakeLabel(label);
    text3(0);
    ImGui::TableNextColumn();
    ImGui::TableNextColumn();
    text3(3);
  } else if (n == 9) {
    MakeLabel(label);
    text3(0);
    ImGui::TableNextColumn();
    ImGui::TableNextColumn();
    text3(3);
    ImGui::TableNextColumn();
    ImGui::TableNextColumn();
    text3(6);
  } else {
    for (int i = 0; i < n; ++i) {
      MakeLabel(label, i, n);
      text1(i);
    }
  }
}

void ImGui_DataPtrTable::MakeLabel(const char* label, int index, int total) {
  if (total == 1) {
    ImGui::TableNextColumn();
    ImGui::Text("%s", &label[prefix_]);
    ImGui::TableNextColumn();
  } else {
    const std::string tmp = std::string(&label[prefix_]) + "[" + std::to_string(index) + "]";
    ImGui::TableNextColumn();
    ImGui::Text("%s", tmp.c_str());
    ImGui::TableNextColumn();
  }
}

void ImGui_SpecElementTable::operator()(const char* label, mjtByte& val, const mjtByte& ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(val, ref);
}

void ImGui_SpecElementTable::operator()(const char* label, bool& val, const bool& ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(val, ref);
}

void ImGui_SpecElementTable::operator()(const char* label, mjtSize& val, const mjtSize& ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(val, ref);
}

void ImGui_SpecElementTable::operator()(const char* label, int& val, const int& ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(val, ref);
}

void ImGui_SpecElementTable::operator()(const char* label, float& val, const float& ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(val, ref);
}

void ImGui_SpecElementTable::operator()(const char* label, double& val, const double& ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(val, ref);
}

void ImGui_SpecElementTable::operator()(const char* label, std::string* ptr, const std::string* ref,
                                        const char* tooltip) {
  Label(label, tooltip);
  Input(*ptr, *ref);
}

void ImGui_SpecElementTable::operator()(const char* label, std::vector<int>* ptr,
                                        const std::vector<int>* ref, const char* tooltip) {
  Label(label, tooltip);
  if (ptr == nullptr || ptr->empty()) {
    ImGui::Text("[empty]");
  } else {
    ImGui::Text("[%zu values]", ptr->size());
  }
}

void ImGui_SpecElementTable::operator()(const char* label, std::vector<double>* ptr,
                                        const std::vector<double>* ref, const char* tooltip) {
  Label(label, tooltip);
  if (ptr == nullptr || ptr->empty()) {
    ImGui::Text("[empty]");
  } else {
    ImGui::Text("[%zu values]", ptr->size());
  }
}

void ImGui_SpecElementTable::operator()(const char* label, std::vector<std::string>* ptr,
                                        const std::vector<std::string>* ref, const char* tooltip) {
  for (int i = 0; i < ptr->size(); ++i) {
    Label(label, tooltip, i, ptr->size());
    Input(ptr->at(i));
  }
}

void ImGui_SpecElementTable::operator()(const char* name, const char* alt_name, double (&quat)[4],
                                        const double (&ref_quat)[4], mjsOrientation& alt,
                                        const mjsOrientation& ref_alt, const char* tooltip) {
  auto aname = [&](const char* label) { return std::string(alt_name) + "." + label; };

  switch (alt.type) {
    case mjORIENTATION_QUAT:
      (*this)(name, quat, ref_quat, tooltip);
      break;
    case mjORIENTATION_AXISANGLE:
      (*this)(aname("axisangle").c_str(), alt.axisangle, ref_alt.axisangle, tooltip);
      break;
    case mjORIENTATION_XYAXES:
      (*this)(aname("xyaxes").c_str(), alt.xyaxes, ref_alt.xyaxes, tooltip);
      break;
    case mjORIENTATION_ZAXIS:
      (*this)(aname("zaxis").c_str(), alt.zaxis, ref_alt.zaxis, tooltip);
      break;
    case mjORIENTATION_EULER:
      (*this)(aname("euler").c_str(), alt.euler, ref_alt.euler, tooltip);
      break;
  }
}

void ImGui_SpecElementTable::Label(const char* label, const char* tooltip, int i, int n) {
  MakeLabel(label, i, n);
  ImGui::SetItemTooltip("%s", tooltip);
}

bool ImGui_Slider(const char* name, mjtNum* value, mjtNum min, mjtNum max) {
  float f = *value;
  const bool res = ImGui::SliderFloat(name, &f, min, max);
  if (res) {
    *value = mju_clip(f, min, max);
  }
  return res;
}

bool ImGui_SliderLog(const char* name, mjtNum* value, mjtNum min, mjtNum max) {
  constexpr ImGuiDataType type =
      sizeof(mjtNum) == sizeof(double) ? ImGuiDataType_Double : ImGuiDataType_Float;
  return ImGui::SliderScalar(name, type, value, &min, &max, "%.3g", ImGuiSliderFlags_Logarithmic);
}

bool ImGui_ResetButton(const char* id, const char* icon, const char* tooltip) {
  const float size = ImGui::GetFrameHeight();
  ImGui::SameLine();
  ImGui::SetCursorPosX(ImGui::GetWindowContentRegionMax().x - size);
  ImGui::PushID(id);
  const bool clicked = ImGui::SmallButton(icon);
  ImGui::PopID();
  ImGui::SetItemTooltip("%s", tooltip);
  return clicked;
}

void ImGui_TextDisabled(const char* text, bool wrapped) {
  ScopedStyle style;
  style.Color(ImGuiCol_Text, ImGuiCol_TextDisabled);
  if (wrapped) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(text);
    ImGui::PopTextWrapPos();
  } else {
    ImGui::TextUnformatted(text);
  }
}

void ImGui_SetItemTooltip(const char* text, bool immediate) {
  const ImGuiHoveredFlags flags =
      ImGuiHoveredFlags_AllowWhenDisabled |
      (immediate ? ImGuiHoveredFlags_None : ImGuiHoveredFlags_ForTooltip);
  if (ImGui::IsItemHovered(flags)) {
    ImGui::SetTooltip("%s", text);
  }
}

bool ImGui_ShortcutButton(const char* id, const char* label, const char* shortcut, const char* icon,
                          float pad_x) {
  if (ImGui::GetCurrentWindow()->SkipItems) {
    return false;
  }
  const float btn_h = ImGui::GetFrameHeight();
  ImGui::PushID(id);
  const bool clicked = ImGui::Button("##", ImVec2(-1.0f, btn_h));
  ImGui::PopID();
  const ImVec2 rmin = ImGui::GetItemRectMin();
  const ImVec2 rmax = ImGui::GetItemRectMax();
  const float cy = (rmin.y + rmax.y) * 0.5f;
  ImDrawList* dl = ImGui::GetWindowDrawList();

  const std::string left_text =
      icon[0] != '\0' ? std::string(icon) + "  " + label : std::string(label);
  const ImVec2 left_sz = ImGui::CalcTextSize(left_text.c_str());

  dl->PushClipRect(rmin, rmax, true);
  dl->AddText(ImVec2(rmin.x + pad_x, cy - left_sz.y * 0.5f), ImGui::GetColorU32(ImGuiCol_Text),
              left_text.c_str());
  if (shortcut[0] != '\0') {
    const ImVec2 key_sz = ImGui::CalcTextSize(shortcut);
    constexpr float kPillPadX = 4.0f;
    const float pill_w = key_sz.x + kPillPadX * 2.0f;
    const float pill_h = std::min(std::max(1.0f, btn_h - 4.0f), key_sz.y + 2.0f);
    const float pill_x = rmax.x - pad_x - pill_w;
    if (pill_x > rmin.x + pad_x + left_sz.x + 6.0f) {
      const float pill_y = cy - pill_h * 0.5f;
      dl->AddRectFilled(ImVec2(pill_x - 1.0f, pill_y - 1.0f),
                        ImVec2(pill_x + pill_w + 1.0f, pill_y + pill_h + 1.0f),
                        ImGui::GetColorU32(ImGuiCol_Border), 2.5f);
      dl->AddRectFilled(ImVec2(pill_x, pill_y), ImVec2(pill_x + pill_w, pill_y + pill_h),
                        ImGui::GetColorU32(ImGuiCol_WindowBg), 2.0f);
      dl->AddText(ImVec2(pill_x + kPillPadX, cy - key_sz.y * 0.5f),
                  ImGui::GetColorU32(ImGuiCol_TextDisabled), shortcut);
    }
  }
  dl->PopClipRect();
  return clicked;
}

namespace {

// Returns black or white, whichever reads better on `bg`.
ImVec4 ContrastTextColor(const ImVec4& bg) {
  // Switching at 0.36 instead of the WCAG midpoint of 0.179 keeps white text on
  // saturated mid-tone accent colors.
  return RelativeLuminance(bg) > 0.36f ? ImVec4(0.0f, 0.0f, 0.0f, 1.0f)
                                       : ImVec4(1.0f, 1.0f, 1.0f, 1.0f);
}

// Keeps ImGui's ID and group stacks balanced if a segment draw callback throws.
struct ScopedRadioGroup {
  explicit ScopedRadioGroup(const char* id) {
    ImGui::PushID(id);
    ImGui::BeginGroup();
  }
  ~ScopedRadioGroup() {
    ImGui::EndGroup();
    ImGui::PopID();
  }
};

// Shared body of the text and icon radios. Every segment is `size.x` wide, or
// as wide as its padded label when `size.x` is 0.
bool SegmentedRadio(const char* id, std::span<const RadioSegment> segments, int* selected,
                    ImVec2 size, const RadioSegmentDrawFn& draw) {
  if (selected == nullptr) {
    mju_error("Segmented radio '%s': selected pointer must not be null.", id);
  }
  if (!draw) {
    mju_error("Segmented radio '%s': draw callback must not be empty.", id);
  }
  const int count = static_cast<int>(segments.size());
  // Segments are painted from the selection as it was before any click this frame.
  const int previous = *selected;
  if (previous < 0 || previous >= count) {
    mju_error("Segmented radio '%s': selected index %d is not one of its %d segments.", id,
              previous, count);
  }
  if (ImGui::GetCurrentWindow()->SkipItems) {
    return false;
  }
  const ImGuiStyle& style = ImGui::GetStyle();
  const ImVec4& button = style.Colors[ImGuiCol_Button];
  const ImVec4& active = style.Colors[ImGuiCol_ButtonActive];
  const ImU32 border = ImGui::GetColorU32(ImGuiCol_Border);
  ImDrawList* dl = ImGui::GetWindowDrawList();

  ScopedRadioGroup group(id);
  const ImVec2 origin = ImGui::GetCursorScreenPos();
  float x = origin.x;
  for (int i = 0; i < count; ++i) {
    const RadioSegment& segment = segments[i];
    const float width =
        size.x > 0.0f ? size.x
                      : ImGui::CalcTextSize(segment.label.c_str()).x + 4.0f * style.FramePadding.x;
    const ImRect rect(x, origin.y, x + width, origin.y + size.y);

    // Click target and tooltip.
    ImGui::SetCursorScreenPos(rect.Min);
    ImGui::PushID(i);
    ImGui::BeginDisabled(!segment.enabled);
    if (ImGui::InvisibleButton("##segment", rect.GetSize())) {
      *selected = i;
    }
    const bool hovered = ImGui::IsItemHovered();  // Never true while disabled.
    ImGui::EndDisabled();
    ImGui::PopID();
    const std::string& tooltip = !segment.enabled && !segment.disabled_tooltip.empty()
                                     ? segment.disabled_tooltip
                                     : segment.tooltip;
    if (!tooltip.empty()) {
      // A disabled segment explains itself without the hover delay.
      ImGui_SetItemTooltip(tooltip.c_str(), /*immediate=*/!segment.enabled);
    }

    // Fill, then the content on top of it.
    ImVec4 bg = button;
    ImVec4 fg = style.Colors[segment.enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled];
    if (i == previous) {
      // A disabled selection fades toward the button color. Lowering its alpha
      // instead would show through icons that erase parts of themselves with `bg`.
      bg = segment.enabled ? active : ImLerp(button, active, style.DisabledAlpha);
      fg = ContrastTextColor(bg);
    } else if (hovered) {
      bg = style.Colors[ImGuiCol_ButtonHovered];
    }
    const ImU32 bg_col = ImGui::GetColorU32(bg);
    const ImDrawFlags corners = (i == 0 ? ImDrawFlags_RoundCornersLeft : 0) |
                                (i == count - 1 ? ImDrawFlags_RoundCornersRight : 0);
    dl->AddRectFilled(rect.Min, rect.Max, bg_col, style.FrameRounding,
                      corners != 0 ? corners : ImDrawFlags_RoundCornersNone);
    if (i > 0) {
      // One-pixel seam between this segment and the previous one.
      dl->AddRectFilled(ImVec2(rect.Min.x, rect.Min.y + 1.0f),
                        ImVec2(rect.Min.x + 1.0f, rect.Max.y - 1.0f), border);
    }
    draw(i, rect, ImGui::GetColorU32(fg), bg_col);
    x += width;
  }
  dl->AddRect(origin, ImVec2(x, origin.y + size.y), border, style.FrameRounding);
  return *selected != previous;
}

}  // namespace

bool ImGui_SegmentedRadio(const char* id, std::span<const RadioSegment> segments, int* selected) {
  const auto draw_label = [&segments](int index, const ImRect& rect, ImU32 fg, ImU32 /*bg*/) {
    const char* label = segments[index].label.c_str();
    const ImVec2 text = ImGui::CalcTextSize(label);
    ImGui::GetWindowDrawList()->AddText(ImVec2((rect.Min.x + rect.Max.x - text.x) * 0.5f,
                                               (rect.Min.y + rect.Max.y - text.y) * 0.5f),
                                        fg, label);
  };
  return SegmentedRadio(id, segments, selected, ImVec2(0.0f, ImGui::GetFrameHeight()), draw_label);
}

bool ImGui_SegmentedIconRadio(const char* id, std::span<const RadioSegment> segments, int* selected,
                              ImVec2 size, const RadioSegmentDrawFn& draw_icon) {
  if (!(size.x > 0.0f && size.y > 0.0f)) {
    mju_error("Segmented icon radio '%s': size (%g, %g) must be positive.", id, size.x, size.y);
  }
  return SegmentedRadio(id, segments, selected, size, draw_icon);
}

bool ImGui_TitleBarIconButton(const char* id, const char* icon, bool active, const char* tooltip) {
  ImGuiContext& g = *GImGui;
  ImGuiWindow* window = ImGui::GetCurrentWindow();
  if (window->SkipItems) {
    return false;
  }
  const ImGuiStyle& style = g.Style;
  const float btn_sz = g.FontSize;

  // A docked window shares its title bar with the other tabs.
  ImRect bar_rect;
  ImGuiWindow* hit_window = window;
  bool has_close = window->HasCloseButton;
  bool has_menu = !(window->Flags & ImGuiWindowFlags_NoCollapse);
  float border_x = 0.0f;
  float min_x = 0.0f;
  if (window->DockIsActive) {
    ImGuiDockNode* node = window->DockNode;
    if (node == nullptr || node->HostWindow == nullptr || node->IsHiddenTabBar() ||
        node->IsNoTabBar() || node->VisibleWindow != window) {
      return false;
    }
    hit_window = node->HostWindow;
    border_x = style.WindowBorderSize;
    const float bar_h = ImGui::GetFrameHeight();
    bar_rect = ImRect(node->Pos, ImVec2(node->Pos.x + node->Size.x, node->Pos.y + bar_h));
    min_x = bar_rect.Min.x + border_x + style.FramePadding.x;
    if (node->TabBar != nullptr && !node->TabBar->Tabs.empty()) {
      const ImGuiTabItem& last = node->TabBar->Tabs.back();
      min_x = std::max(
          min_x, node->TabBar->BarRect.Min.x + last.Offset + last.Width + style.ItemInnerSpacing.x);
    }
    has_close = node->HasCloseButton;
    has_menu = node->HasWindowMenuButton;
  } else {
    if ((window->Flags & ImGuiWindowFlags_NoTitleBar) != 0) {
      return false;
    }
    bar_rect = window->TitleBarRect();
    border_x = window->WindowBorderSize;
    // Match ImGui::RenderWindowTitleBarContents so the button hides before hitting
    // a left-aligned collapse button or the visible window title.
    float pad_l = style.FramePadding.x;
    if (has_menu && style.WindowMenuButtonPosition == ImGuiDir_Left) {
      pad_l += btn_sz + style.ItemInnerSpacing.x;
    }
    const float marker_w =
        (window->Flags & ImGuiWindowFlags_UnsavedDocument) ? btn_sz * 0.80f : 0.0f;
    const float title_w =
        ImGui::CalcTextSize(window->Name, nullptr, /*hide_text_after_double_hash=*/true).x +
        marker_w;
    if (title_w > 0.0f) {
      if (pad_l > style.FramePadding.x) {
        pad_l += style.ItemInnerSpacing.x;
      }
      pad_l += title_w + style.ItemInnerSpacing.x;
    }
    min_x = bar_rect.Min.x + border_x + pad_l;
  }

  // Leave room for the window's border and its own controls on the right.
  float right = bar_rect.Max.x - border_x - style.FramePadding.x;
  if (has_close) {
    right -= btn_sz + style.ItemInnerSpacing.x;
  }
  if (has_menu && style.WindowMenuButtonPosition == ImGuiDir_Right) {
    right -= btn_sz + style.ItemInnerSpacing.x;
  }
  const float top = bar_rect.Min.y + style.FramePadding.y;
  const ImRect bb(right - btn_sz, top, right, top + btn_sz);
  if (bb.Min.x <= min_x) {
    return false;
  }

  const ImGuiID item_id = window->GetID(id);
  // Target the dock HostWindow for hit-testing and drawing when docked, since
  // a docked window's outer clip rect starts below the tab bar.
  g.CurrentWindow = hit_window;
  ImGui::PushClipRect(bar_rect.Min, bar_rect.Max, false);
  ImGui::ItemAdd(bb, item_id, nullptr, ImGuiItemFlags_NoNav);
  bool hovered = false;
  bool held = false;
  const bool pressed = ImGui::ButtonBehavior(bb, item_id, &hovered, &held);
  ImDrawList* dl = hit_window->DrawList;
  if (active || held) {
    dl->AddRectFilled(bb.Min, bb.Max, ImGui::GetColorU32(ImGuiCol_ButtonActive));
  } else if (hovered) {
    dl->AddRectFilled(bb.Min, bb.Max, ImGui::GetColorU32(ImGuiCol_ButtonHovered));
  }
  const ImVec2 glyph_sz = ImGui::CalcTextSize(icon);
  dl->AddText(
      ImVec2(bb.Min.x + (btn_sz - glyph_sz.x) * 0.5f, bb.Min.y + (btn_sz - glyph_sz.y) * 0.5f),
      ImGui::GetColorU32(ImGuiCol_Text), icon);
  // Pop before showing the tooltip: ImGui::End() inside the tooltip restores
  // g.CurrentWindow from CurrentWindowStack back to `window`.
  ImGui::PopClipRect();
  if (tooltip[0] != '\0') {
    ImGui_SetItemTooltip(tooltip);
  }
  g.CurrentWindow = window;
  return pressed;
}

bool ImGui_BeginHSplit(const char* id, float* height, bool* open) {
  const ImVec2 region = ImGui::GetContentRegionAvail();
  if (*height < 0 && region.y > 0) {
    *height = region.y / 2;
  }
  // If the split is closed, use the full region height.
  const float h = *open ? std::max(0.0f, *height) : region.y;
  return ImGui::BeginChild(id, ImVec2(0, h), 0);
}

bool ImGui_HSplit(const char* id, float* height, bool* open) {
  // End the parent child.
  ImGui::EndChild();

  const ImVec2 region = ImGui::GetContentRegionAvail();
  if (*open) {
    // Just to make the splitter bar centered.
    ImGui::InvisibleButton("##empty", ImVec2(10.0f, 8.0f));

    // The splitter bar; drag to change the height.
    ImGui::SameLine();
    ImGui::Button(id, ImVec2(region.x - 30.0f, 8.0f));
    if (ImGui::IsItemActive()) {
      *height += ImGui::GetIO().MouseDelta.y;
      if (*height < 0) *height = 0;
    }

    // The collapse button.
    ImGui::SameLine();
    if (ImGui::Button("x", ImVec2(10.0f, 8.0f))) {
      *open = false;
    }
  }
  if (*open) {
    return ImGui::BeginChild(id, ImVec2(region.x, 0), 1);
  } else {
    return false;
  }
}

void ImGui_EndHSplit(bool open) {
  if (open) {
    ImGui::EndChild();
  }
}

float GetExpectedLabelWidth() {
  static float expected_label_width = 0;
  if (expected_label_width == 0) {
    int longest = 0;
    const char* longest_label = "";
    for (int i = 0; i < mjNVISFLAG; ++i) {
      int length = static_cast<int>(std::strlen(mjVISSTRING[i][0]));
      if (length > longest) {
        longest_label = mjVISSTRING[i][0];
        longest = length;
      }
    }
    expected_label_width = ImGui::CalcTextSize(longest_label).x + 16;
  }
  return expected_label_width;
}

ImPlotFlags ImPlot_SetupPlotFlags(ImVec2 plot_size) {
  ImPlotFlags flags = ImPlotFlags_None;
  if (plot_size.x > 0 && plot_size.y > 0) {
    const float min_dim = std::min(plot_size.x, plot_size.y);
    if (min_dim < 150) {
      flags |= ImPlotFlags_NoTitle;
    }
    if (min_dim < 140) {
      flags |= ImPlotFlags_NoLegend;
    }
  }
  return flags;
}

void ImPlot_SetupTimeAxis(ImVec2 plot_size, const char* label, ImPlotAxisFlags extra_flags) {
  ImPlotAxisFlags flags = extra_flags;
  if (plot_size.x > 0 && plot_size.x < 180) {
    flags |= ImPlotAxisFlags_NoTickLabels;
  }
  ImPlot::SetupAxis(ImAxis_X1, label, flags);
}

void ImPlot_SetupValueAxis(ImVec2 plot_size, const char* label, const char* format,
                           ImPlotAxisFlags extra_flags) {
  ImPlotAxisFlags flags = extra_flags;
  if (plot_size.y > 0 && plot_size.y < 90) {
    flags |= ImPlotAxisFlags_NoTickLabels;
  }
  ImPlot::SetupAxis(ImAxis_Y1, label, flags);
  if (format) {
    ImPlot::SetupAxisFormat(ImAxis_Y1, format);
  }
}

void ImPlot_SetupFixedAxis(ImVec2 plot_size, double y_min, double y_max, const char* label,
                           const char* format, const double* tick_values,
                           const char* const* tick_labels, int n_ticks) {
  ImPlotAxisFlags flags = ImPlotAxisFlags_None;
  if (plot_size.y > 0 && plot_size.y < 90) {
    flags |= ImPlotAxisFlags_NoTickLabels;
  }
  ImPlot::SetupAxis(ImAxis_Y1, label, flags);
  ImPlot::SetupAxisLimits(ImAxis_Y1, y_min, y_max, ImPlotCond_Always);
  if (format) {
    ImPlot::SetupAxisFormat(ImAxis_Y1, format);
  }
  if (tick_values && n_ticks > 0) {
    ImPlot::SetupAxisTicks(ImAxis_Y1, tick_values, n_ticks, tick_labels);
  }
}

ImPlotPairLayout ImPlot_ComputePairLayout() {
  ImVec2 avail = ImGui::GetContentRegionAvail();
  bool is_wide = avail.x > avail.y;

  const float item_spacing = ImGui::GetStyle().ItemSpacing.y;
  ImVec2 plot_size(is_wide ? (avail.x - item_spacing) * 0.5f : avail.x,
                   is_wide ? avail.y : (avail.y - item_spacing) * 0.5f);

  return {
      plot_size,
      is_wide ? ImPlotLayoutDirection::kHorizontal : ImPlotLayoutDirection::kVertical,
  };
}

static ImVec2 ClipSpaceToRectCoordinates(float x, float y, const ImVec4& rect) {
  const float pos_x = rect.x + rect.z * ((x + 1) * 0.5f);
  const float pos_y = rect.y + rect.w * (1.0f - ((y + 1) * 0.5f));
  return ImVec2(pos_x, pos_y);
}

void DrawTextAt(const char* text, float x, float y, float z) {
  if (!ImGui::GetCurrentContext()) {
    return;
  }
  const ImVec2& display_size = ImGui::GetIO().DisplaySize;
  DrawTextAtInRect(text, x, y, z, ImVec4(0.0f, 0.0f, display_size.x, display_size.y));
}

void DrawTextAtInRect(const char* text, float x, float y, float z, const ImVec4& rect) {
  if (!ImGui::GetCurrentContext()) {
    return;
  }
  if (text == nullptr || text[0] == '\0' || rect.z <= 0.0f || rect.w <= 0.0f) {
    return;
  }
  // Negated bounds checks also reject NaNs.
  if (!(x >= -1.0f && x <= 1.0f && y >= -1.0f && y <= 1.0f && z >= -1.0f && z <= 1.0f)) {
    return;
  }

  const ImVec2 center_pos = ClipSpaceToRectCoordinates(x, y, rect);
  const ImVec2 size = ImGui::CalcTextSize(text);
  const ImVec2 pos(center_pos.x - size.x * 0.5f, center_pos.y);
  const ImVec2 shadow_pos(pos.x + 2.0f, pos.y + 2.0f);

  constexpr ImGuiWindowFlags kFlags =
      ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoFocusOnAppearing |
      ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs |
      ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoDocking |
      ImGuiWindowFlags_NoSavedSettings;

  const ImGuiViewport* viewport = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(viewport->Pos, ImGuiCond_Always);
  ImGui::SetNextWindowSize(viewport->Size, ImGuiCond_Always);

  // Keep the window name "labels": web_client.cc matches list->_OwnerName
  // against "labels" so 3D scene labels stay behind streamed remote UI.
  if (ImGui::Begin("labels", nullptr, kFlags)) {
    ImGuiWindow* win = ImGui::GetCurrentWindow();
    if (GImGui->Windows[0] != win) {
      ImGui::BringWindowToDisplayBack(win);
    }
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    draw_list->PushClipRect(ImVec2(rect.x, rect.y), ImVec2(rect.x + rect.z, rect.y + rect.w),
                            false);
    draw_list->AddText(shadow_pos, IM_COL32_BLACK, text);
    draw_list->AddText(pos, IM_COL32_WHITE, text);
    draw_list->PopClipRect();
  }
  ImGui::End();
}
namespace {

void SetNextWindowPosInside(OverlayPos pos, ImVec4 rect) {
  // compute anchor point and pivot from position enum
  ImVec2 anchor, pivot;
  float x = rect.x, y = rect.y, w = rect.z, h = rect.w;
  float scale = ImGui::GetWindowDpiScale();
  float margin = 8.0f * scale;
  switch (pos) {
    case OverlayPos::kTopLeft:
      anchor = {x + margin, y + margin};
      pivot = {0.0f, 0.0f};
      break;
    case OverlayPos::kTop:
      anchor = {x + w * 0.5f, y + margin};
      pivot = {0.5f, 0.0f};
      break;
    case OverlayPos::kTopRight:
      anchor = {x + w - margin, y + margin};
      pivot = {1.0f, 0.0f};
      break;
    case OverlayPos::kBottomLeft:
      anchor = {x + margin, y + h - margin};
      pivot = {0.0f, 1.0f};
      break;
    case OverlayPos::kBottom:
      anchor = {x + w * 0.5f, y + h - margin};
      pivot = {0.5f, 1.0f};
      break;
    case OverlayPos::kBottomRight:
      anchor = {x + w - margin, y + h - margin};
      pivot = {1.0f, 1.0f};
      break;
  }

  ImGui::SetNextWindowPos(anchor, ImGuiCond_Always, pivot);
}

}  // namespace

bool BeginOverlay(const char* id, OverlayPos pos, ImVec4 rect, float min_width, float alpha) {
  SetNextWindowPosInside(pos, rect);

  if (min_width > 0.0f) {
    ImGui::SetNextWindowSizeConstraints(ImVec2(min_width, -1.0f), ImVec2(FLT_MAX, -1.0f));
  }

  constexpr ImGuiWindowFlags kFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                      ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                      ImGuiWindowFlags_AlwaysAutoResize |
                                      ImGuiWindowFlags_NoSavedSettings;

  ImGui::PushStyleVar(ImGuiStyleVar_Alpha, alpha);
  return ImGui::Begin(id, nullptr, kFlags);
}

void EndOverlay() {
  ImGui::End();
  ImGui::PopStyleVar();
}

void TextOverlay(const char* id, OverlayPos pos, ImVec4 workspace_rect, const char* text,
                 ImVec4 color, float font_scale, float alpha, float min_width) {
  float scale = ImGui::GetWindowDpiScale();
  float padding = 30.0f * scale;
  float max_width = std::max(0.0f, workspace_rect.z - 20.0f);
  float text_width = ImGui::CalcTextSize(text).x * font_scale;
  float min_target = std::min(min_width * scale, max_width);
  float target = 0.0f;
  if (text_width + padding > max_width || min_width > 0.0f) {
    target = std::clamp(text_width + padding, min_target, max_width);
  }

  if (BeginOverlay(id, pos, workspace_rect, target, alpha)) {
    if (font_scale != 1.0f) {
      ImGui::SetWindowFontScale(font_scale);
    }
    bool has_color = color.x != 0 || color.y != 0 || color.z != 0 || color.w != 0;
    if (has_color) {
      ImGui::PushStyleColor(ImGuiCol_Text, color);
    }
    if (text_width + padding > max_width) {
      ImGui::PushTextWrapPos(max_width - padding);
      ImGui::TextUnformatted(text);
      ImGui::PopTextWrapPos();
    } else {
      ImGui::TextUnformatted(text);
    }
    if (has_color) {
      ImGui::PopStyleColor();
    }
    if (font_scale != 1.0f) {
      ImGui::SetWindowFontScale(1.0f);
    }
  }
  EndOverlay();
}

void StripUnconsumedTouchMousePress() {
  ImGuiContext* ctx = ImGui::GetCurrentContext();
  if (ctx == nullptr || ctx->IO.MouseDown[ImGuiMouseButton_Left]) {
    return;
  }
  int dst = 0;
  for (int src = 0; src < ctx->InputEventsQueue.Size; ++src) {
    const ImGuiInputEvent& ev = ctx->InputEventsQueue[src];
    if (ev.Type == ImGuiInputEventType_MouseButton &&
        ev.MouseButton.Button == ImGuiMouseButton_Left) {
      continue;
    }
    if (dst != src) {
      ctx->InputEventsQueue[dst] = ev;
    }
    ++dst;
  }
  ctx->InputEventsQueue.resize(dst);
}

bool HitTestImGuiWindows(ImVec2 pos) {
  ImGuiContext* ctx = ImGui::GetCurrentContext();
  if (ctx == nullptr) {
    return false;
  }
  const ImGuiContext& g = *ctx;
  if (g.IO.ConfigFlags & ImGuiConfigFlags_NoMouse) {
    return false;
  }
  if (g.OpenPopupStack.Size > 0 || ImGui::GetTopMostPopupModal() != nullptr) {
    return true;
  }
  if (!std::isfinite(pos.x) || !std::isfinite(pos.y)) {
    return false;
  }
  ImGuiWindow* hovered = nullptr;
  ImGui::FindHoveredWindowEx(pos, /*find_first_and_in_any_viewport=*/true, &hovered, nullptr);
  return hovered != nullptr;
}

}  // namespace mujoco::studio
