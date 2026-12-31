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

#include "studio/ux/gui.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iterator>
#include <limits>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "studio/sim/sim_history.h"
#include "studio/sim/sim_profiler.h"
#include "studio/sim/step_control.h"
#include "studio/ux/clipboard.h"
#include "studio/ux/gui_helpers.h"
#include "studio/ux/icons.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/interaction.h"
#include "studio/ux/theme.h"

namespace mujoco::studio {
namespace {
struct SpeedStatus {
  bool misaligned;
  float measured;
};

// Reports whether the measured step speed has drifted from the desired speed
// enough for the playbar to surface it, plus the measured value itself.
static SpeedStatus IsSpeedMisaligned(const StepControl& step_control) {
  static bool misaligned = false;

  const float desired = step_control.GetSpeed();
  const float measured = step_control.GetSpeedMeasured();
  if (measured < 0.0f) {
    misaligned = false;
    return {false, measured};
  }
  const float deviation = std::abs(measured - desired);

  // Hysteresis: a raw threshold flips at exactly the 10% band edge, and
  // measurement noise straddling it would toggle the preview text (and with it
  // the combo width) every few frames causing layout flicker. Require the state
  // to leave a wider band before switching back: become misaligned past 12%,
  // return to aligned only under 8%, and follow an extreme deviation (>20%)
  // immediately.
  const bool misaligned_now = deviation > 0.1f * desired;
  misaligned = misaligned ? (deviation > 0.08f * desired) : (deviation > 0.12f * desired);
  if (misaligned_now != misaligned && deviation > 0.2f * desired) {
    misaligned = misaligned_now;  // far outside both bands: follow immediately
  }

  return {misaligned, measured};
}
}  // namespace

static ImVec2 GetFlexElementSize(int num_cols) {
  const float width = (GetStableAvailWidth() / num_cols) - ImGui::GetStyle().FramePadding.x * 2;
  return ImVec2(width, 0);
}

bool SectionHeader(const char* label, ImGuiTreeNodeFlags flags, float arrow_scale) {
  const bool is_framed = (flags & ImGuiTreeNodeFlags_Framed) != 0;

  ImGuiContext& g = *GImGui;
  ImGuiWindow* window = ImGui::GetCurrentWindow();
  if (window->SkipItems) return false;

  const ImGuiStyle& style = g.Style;
  const ImGuiID id = window->GetID(label);

  // Control the bar height via FramePadding.y.
  // Main (framed): a bit of padding. Sub (unframed): less padding to be
  // visually thinner.
  const float pad_y = (is_framed ? 3.0f : 2.0f) * style.FontScaleDpi;
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x, pad_y));

  // Push transparent text color to hide the default arrow and label rendered by
  // TreeNodeBehavior.
  ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(0, 0, 0, 0));

  // Record cursor position before the widget so we can compute the arrow
  // position.
  const ImVec2 cursor_before = ImGui::GetCursorScreenPos();

  // Use TreeNodeBehavior (the same function CollapsingHeader uses internally).
  // This gives us proper click-to-toggle and open/close state management.
  // We do NOT add _Leaf here so toggling works, and we don't add
  // _NoTreePushOnOpen so the callers' TreePop() still works.
  //
  // For unframed nodes, add _FramePadding so TreeNodeBehavior uses
  // FramePadding.y for layout (making arrow Y position predictable = cursor.y +
  // pad_y). Also add _SpanAvailWidth for consistent full-width hit testing.
  ImGuiTreeNodeFlags effective_flags = flags;
  if (!is_framed) {
    effective_flags |= ImGuiTreeNodeFlags_FramePadding | ImGuiTreeNodeFlags_SpanAvailWidth;
  }
  bool is_open = ImGui::TreeNodeBehavior(id, effective_flags, label);

  // Restore style state before manual rendering (so we get the correct text
  // color).
  ImGui::PopStyleColor();
  ImGui::PopStyleVar();

  // --- Render custom arrow and text manually ---
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);

  // Match position offsets used by TreeNodeBehavior.
  // Arrow coordinate: (cursor_before.x + FramePadding.x, cursor_before.y +
  // pad_y)
  const float pad_x = style.FramePadding.x;
  const float arrow_x = cursor_before.x + pad_x;
  const float arrow_y = cursor_before.y + pad_y;
  const float full_arrow_size = g.FontSize;

  // Draw the custom smaller arrow, centered within the same region.
  const float custom_size = full_arrow_size * arrow_scale;
  const float offset = (full_arrow_size - custom_size) * 0.5f;
  const ImGuiDir arrow_dir = is_open ? ImGuiDir_Down : ImGuiDir_Right;
  ImGui::RenderArrow(dl, ImVec2(arrow_x + offset, arrow_y + offset), text_col, arrow_dir,
                     arrow_scale);

  // Render text manually.
  // text_offset_x = FontSize + padding.x * (display_frame ? 3 : 2)
  const float text_offset_x = full_arrow_size + pad_x * (is_framed ? 3.0f : 2.0f);
  ImGui::RenderText(ImVec2(cursor_before.x + text_offset_x, cursor_before.y + pad_y), label);

  return is_open;
}

void RescaleDock(float ratio) {
  if (ratio == 1) return;
  ImGuiID root = ImGui::GetID("Root");
  ImGuiDockNode* root_node = ImGui::DockBuilderGetNode(root);
  if (root_node) {
    struct ScaleNodes {
      static void Apply(ImGuiDockNode* node, float r) {
        node->SizeRef.x *= r;
        if (node->ChildNodes[0]) Apply(node->ChildNodes[0], r);
        if (node->ChildNodes[1]) Apply(node->ChildNodes[1], r);
      }
    };
    ScaleNodes::Apply(root_node, ratio);
  }
}

namespace {

// Below this DPI-independent width, docked panels drop their pixel floors and
// the playbar stacks the timeline scrubber above the transport controls so the
// scrubber gets the full bar width.
constexpr float kCompactViewportWidth = 720.f;
constexpr float kPlayBarSingleRowHeight = 44.f;
constexpr float kPlayBarTwoRowHeight = 76.f;

bool IsPlaybarCompact(float width, float dpi_scale) {
  return dpi_scale > 0.0f && width < kCompactViewportWidth * dpi_scale;
}

}  // namespace

float PlaybarHeight(float viewport_width, float dpi_scale) {
  return (IsPlaybarCompact(viewport_width, dpi_scale) ? kPlayBarTwoRowHeight
                                                      : kPlayBarSingleRowHeight) *
         dpi_scale;
}

ImVec4 ConfigureDockingLayout(bool show_playbar, float status_bar_height) {
  ImGuiViewport* viewport = ImGui::GetMainViewport();
  const float scale = ImGui::GetWindowDpiScale();
  const float font_scale = ImGui::GetIO().FontGlobalScale;
  const float dpi_scale = scale * font_scale;

  const float kPropertiesRelHeight = 0.3f;
  const float reserved_bottom = std::max(0.0f, status_bar_height);
  const float kPlayBarHeight = show_playbar ? PlaybarHeight(viewport->Size.x, dpi_scale) : 0.0f;

  // Lay out from the absolute viewport origin with an explicitly computed
  // menu bar height, NOT from WorkPos/WorkSize: the work area only reflects
  // the menu bar's reservation from the previous frame, so any hiccup in
  // that reservation shifts the whole dock layout by a menu-bar height for
  // a frame and every docked window re-clips (visible as UI-wide flicker).
  // The menu bar's height equals the frame height by definition.
  const float menu_bar_height = ImGui::GetFrameHeight();
  const ImVec2 dockspace_pos{viewport->Pos.x, viewport->Pos.y + menu_bar_height};
  const ImVec2 dockspace_size{
      viewport->Size.x, viewport->Size.y - menu_bar_height - kPlayBarHeight - reserved_bottom};
  // Apply DPI-scaled pixel floors only when the viewport can fit both panels
  // and the 3D scene (>= 720 dp leaves > 30% for the central viewport).
  constexpr float kMinOptionsWidth = 248.f;
  constexpr float kMinInspectorWidth = 255.f;
  float options_rel_width = 0.15f;
  float inspector_rel_width = 0.22f;
  if (dockspace_size.x > 0.0f && dockspace_size.x >= kCompactViewportWidth * dpi_scale) {
    options_rel_width =
        std::max(options_rel_width, (kMinOptionsWidth * dpi_scale) / dockspace_size.x);
    const float remaining_width = dockspace_size.x * (1.0f - options_rel_width);
    inspector_rel_width =
        std::max(inspector_rel_width, (kMinInspectorWidth * dpi_scale) / remaining_width);
  }

  ImGuiID root = ImGui::GetID("Root");
  const bool first_time = (ImGui::DockBuilderGetNode(root) == nullptr);
  DockNodes created_nodes;
  created_nodes.root = root;

  const ImGuiID dpi_scale_key = ImHashStr("DockDpiScale");
  if (ImGuiWindow* dock_win = ImGui::FindWindowByName("Dockspace")) {
    const float prev_scale = dock_win->StateStorage.GetFloat(dpi_scale_key, 0.0f);
    if (!first_time && prev_scale > 0.0f && scale > 0.0f && std::abs(scale - prev_scale) > 1e-3f) {
      RescaleDock(scale / prev_scale);
    }
  }

  if (first_time) {
    ImGui::DockBuilderRemoveNode(root);
    ImGui::DockBuilderAddNode(root, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(root, dockspace_size);

    // Slice up the main dock space.
    ImGuiID main = root;

    ImGuiID options = 0;
    ImGui::DockBuilderSplitNode(main, ImGuiDir_Left, options_rel_width, &options, &main);

    ImGuiID inspector = 0;
    ImGui::DockBuilderSplitNode(main, ImGuiDir_Right, inspector_rel_width, &inspector, &main);

    ImGuiID properties = 0;
    ImGui::DockBuilderSplitNode(inspector, ImGuiDir_Down, kPropertiesRelHeight, &properties,
                                &inspector);

    ImGuiID console = 0;
    ImGui::DockBuilderSplitNode(main, ImGuiDir_Down, 0.25f, &console, &main);

    ImGuiID profiler = 0;
    ImGui::DockBuilderSplitNode(main, ImGuiDir_Right, 0.42f, &profiler, &main);

    ImGui::DockBuilderDockWindow("Dockspace", main);
    ImGui::DockBuilderDockWindow("Options", options);
    ImGui::DockBuilderDockWindow("Explorer", inspector);
    ImGui::DockBuilderDockWindow("Editor", inspector);
    ImGui::DockBuilderDockWindow("Inspector", inspector);
    ImGui::DockBuilderDockWindow("Properties", properties);
    ImGui::DockBuilderDockWindow("Console", console);
    ImGui::DockBuilderDockWindow("Profiler", profiler);
    ImGui::DockBuilderFinish(root);

    created_nodes.main = main;
    created_nodes.options = options;
    created_nodes.inspector = inspector;
    created_nodes.properties = properties;
    created_nodes.console = console;
    created_nodes.profiler = profiler;
  }

  // Create a dummy window filling the entire workspace in which we can perform
  // docking.
  ImGui::SetNextWindowPos(dockspace_pos);
  ImGui::SetNextWindowSize(dockspace_size);
  ImGui::SetNextWindowViewport(viewport->ID);

  const ImGuiWindowFlags kWorkspaceFlags =
      ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize |
      ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoDocking |
      ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus |
      ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings;

  const ImGuiWindowFlags kFixedFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove |
                                       ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoScrollbar |
                                       ImGuiWindowFlags_NoDocking;

  // Main workspace area in which we can dock other windows.
  {
    ScopedStyle style;
    style.Var(ImGuiStyleVar_WindowRounding, 0.0f);
    style.Var(ImGuiStyleVar_WindowBorderSize, 0.0f);
    style.Var(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin("Dockspace", nullptr, kWorkspaceFlags);
    const ImGuiDockNodeFlags kDockSpaceFlags =
        ImGuiDockNodeFlags_PassthruCentralNode | ImGuiDockNodeFlags_NoDockingOverCentralNode;
    ImGui::DockSpace(root, ImVec2(0.0f, 0.0f), kDockSpaceFlags);
    // Persist initial dock node IDs in Dockspace storage for GetDockNodes().
    ImGuiStorage* storage = ImGui::GetStateStorage();
    storage->SetFloat(dpi_scale_key, scale);
    storage->SetInt(ImHashStr("DockNodeRoot"), static_cast<int>(root));
    if (first_time) {
      storage->SetInt(ImHashStr("DockNodeMain"), static_cast<int>(created_nodes.main));
      storage->SetInt(ImHashStr("DockNodeOptions"), static_cast<int>(created_nodes.options));
      storage->SetInt(ImHashStr("DockNodeInspector"), static_cast<int>(created_nodes.inspector));
      storage->SetInt(ImHashStr("DockNodeProperties"), static_cast<int>(created_nodes.properties));
      storage->SetInt(ImHashStr("DockNodeConsole"), static_cast<int>(created_nodes.console));
      storage->SetInt(ImHashStr("DockNodeProfiler"), static_cast<int>(created_nodes.profiler));
    }
    ImGui::End();
  }

  // PlayBar is fixed at the bottom, above the status bar.
  if (show_playbar) {
    ScopedStyle style;
    style.Var(ImGuiStyleVar_WindowBorderSize, 1.0f);
    style.Var(ImGuiStyleVar_WindowRounding, 0.0f);
    style.Var(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    // No vertical padding: PlaybarGui centers its row in the bar.
    style.Var(ImGuiStyleVar_WindowPadding, ImVec2(6 * dpi_scale, 0));
    ImGui::SetNextWindowPos(ImVec2(viewport->Pos.x, viewport->Pos.y + viewport->Size.y -
                                                        reserved_bottom - kPlayBarHeight),
                            ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(viewport->Size.x, kPlayBarHeight), ImGuiCond_Always);
    ImGui::Begin("PlayBar", nullptr, kFixedFlags);
    ImGui::End();
  }

  ImGuiDockNode* central = ImGui::DockBuilderGetCentralNode(root);
  if (central) {
    return ImVec4(central->Pos.x, central->Pos.y, central->Size.x, central->Size.y);
  }
  const int settings_width = dockspace_size.x * options_rel_width;
  const int inspector_width = (dockspace_size.x - settings_width) * inspector_rel_width;
  const float workspace_x = dockspace_pos.x + settings_width;
  const float workspace_y = dockspace_pos.y;
  const float workspace_w = dockspace_size.x - settings_width - inspector_width;
  const float workspace_h = dockspace_size.y;
  return ImVec4(workspace_x, workspace_y, workspace_w, workspace_h);
}

DockNodes GetDockNodes() {
  DockNodes nodes;
  if (ImGui::GetCurrentContext() == nullptr) return nodes;

  ImGuiWindow* dock_win = ImGui::FindWindowByName("Dockspace");

  // Look up a live dock node ID stored during initial layout creation.
  auto stored_node = [&](const char* key) -> ImGuiID {
    if (dock_win == nullptr) return 0;
    const ImGuiID id = static_cast<ImGuiID>(dock_win->StateStorage.GetInt(ImHashStr(key), 0));
    return (id != 0 && ImGui::DockBuilderGetNode(id) != nullptr) ? id : 0;
  };

  // Prefer the live window or INI-restored dock ID, falling back to storage.
  auto pane_node = [&](const char* window_name, const char* storage_key) -> ImGuiID {
    if (ImGuiWindow* win = ImGui::FindWindowByName(window_name);
        win != nullptr && win->DockId != 0 && ImGui::DockBuilderGetNode(win->DockId) != nullptr) {
      return win->DockId;
    }
    if (ImGuiWindowSettings* s = ImGui::FindWindowSettingsByID(ImHashStr(window_name));
        s != nullptr && s->DockId != 0 && ImGui::DockBuilderGetNode(s->DockId) != nullptr) {
      return s->DockId;
    }
    return stored_node(storage_key);
  };

  // Resolve root and central viewport nodes, then each built-in pane.
  nodes.root = stored_node("DockNodeRoot");
  if (nodes.root != 0) {
    if (ImGuiDockNode* central = ImGui::DockBuilderGetCentralNode(nodes.root)) {
      nodes.main = central->ID;
    }
  }
  if (nodes.main == 0) {
    nodes.main = stored_node("DockNodeMain");
  }
  nodes.options = pane_node("Options", "DockNodeOptions");
  nodes.inspector = pane_node("Inspector", "DockNodeInspector");
  nodes.properties = pane_node("Properties", "DockNodeProperties");
  nodes.console = pane_node("Console", "DockNodeConsole");
  nodes.profiler = pane_node("Profiler", "DockNodeProfiler");
  return nodes;
}

namespace {

// Returns `model`'s home camera ID when valid, or -1 otherwise.
int HomeCameraId(const mjModel* model) {
  const int home = model->vis.global.cameraid;
  return (home >= 0 && home < model->ncam) ? home : -1;
}

// Returns whether `camera` already matches the pose AlignCamera would set.
bool IsCameraAligned(const mjModel* model, const mjvCamera& camera, int camera_index) {
  if (const int home = HomeCameraId(model); home >= 0) {
    return camera_index == home && camera.type == mjCAMERA_FIXED && camera.fixedcamid == home;
  }
  if (camera_index != kTumbleCameraIdx && camera_index != kFreeCameraIdx) {
    return false;
  }
  mjvCamera def;
  mjv_defaultFreeCamera(model, &def);
  if (camera.type != def.type || camera.orthographic != def.orthographic) {
    return false;
  }
  const double pos_tol = std::max(1e-4, 1e-3 * std::abs(def.distance));
  constexpr double kAngleTolDeg = 1e-2;
  for (int i = 0; i < 3; ++i) {
    if (std::abs(camera.lookat[i] - def.lookat[i]) > pos_tol) return false;
  }
  return std::abs(camera.distance - def.distance) <= pos_tol &&
         std::abs(std::remainder(camera.azimuth - def.azimuth, 360.0)) <= kAngleTolDeg &&
         std::abs(camera.elevation - def.elevation) <= kAngleTolDeg;
}

// Populates an open camera combo popup and updates `camera`/`index` on selection.
bool CameraSelectionItems(const mjModel* model, mjvCamera& camera, int& index) {
  if (model == nullptr) return false;
  bool changed = false;
  auto add_item = [&](int id) {
    if (ImGui::Selectable(GetCameraName(model, camera, id).c_str(), id == index)) {
      index = SetCamera(model, &camera, id);
      changed = true;
    }
  };
  add_item(kTumbleCameraIdx);
  add_item(kFreeCameraIdx);
  add_item(kTrackingCameraIdx);
  for (int cam = 0; cam < model->ncam; ++cam) {
    add_item(cam);
  }
  return changed;
}

// Draws a hairline divider between the halves of a joined control.
void DrawPillDivider(ImDrawList* dl, float x, float min_y, float max_y) {
  const float fb_scale = std::max(1.0f, ImGui::GetIO().DisplayFramebufferScale.x);
  const float pad = std::round((max_y - min_y) * 0.22f);
  ImVec4 col = ImGui::GetStyle().Colors[ImGuiCol_TextDisabled];
  col.w *= 0.4f;
  dl->AddRectFilled(ImVec2(x, min_y + pad), ImVec2(x + 1.0f / fb_scale, max_y - pad),
                    ImGui::GetColorU32(col));
}

// Renders the camera selector and Align action as one continuous split pill.
// The Align reticle rests muted while already aligned and brightens once the
// camera moves or switches away from its home/default view.
void CameraPillGui(const mjModel* model, mjvCamera& camera, int& camera_index, float scale) {
  const ImGuiStyle& s = ImGui::GetStyle();
  const float frame_h = ImGui::GetFrameHeight();
  const float pad_x = std::max(s.FramePadding.x, std::round(6.0f * scale));
  const float chevron_size = std::round(frame_h * 0.5f);
  const float chevron_pad = std::round(4.0f * scale);
  const float chevron_gap = std::round(2.0f * scale);

  // Keep the selector width stable across camera switches so adjacent toggles
  // do not jump sideways.
  const float default_text_w =
      ImGui::CalcTextSize((std::string(ICON_FA_CAMERA) + " Free: tumble").c_str()).x;
  const float min_combo_w =
      default_text_w + pad_x + chevron_gap + chevron_size + 2.0f * chevron_pad;
  const float combo_w = std::round(std::max(GetExpectedLabelWidth(), min_combo_w));

  const ImVec2 pill_min = ImGui::GetCursorScreenPos();
  const float split_x = pill_min.x + combo_w;
  const ImVec2 pill_max(split_x + frame_h, pill_min.y + frame_h);
  const ImVec2 chevron_pos(split_x - chevron_pad - chevron_size,
                           pill_min.y + std::round((frame_h - chevron_size) * 0.5f));
  const float text_min_x = pill_min.x + pad_x;
  const float text_max_x = chevron_pos.x - chevron_gap;

  // Left half: transparent native combo for popup behavior and sizing, spanning
  // at least the full pill width when open.
  ImGui::SetNextItemWidth(combo_w);
  ImGui::SetNextWindowSizeConstraints(ImVec2(combo_w + frame_h, 0.0f),
                                      ImVec2(std::numeric_limits<float>::max(), frame_h * 10.0f));
  bool popup_open = false;
  {
    ScopedStyle combo_style;
    combo_style.Color(ImGuiCol_FrameBg, ImColor(0, 0, 0, 0));
    combo_style.Color(ImGuiCol_FrameBgHovered, ImColor(0, 0, 0, 0));
    combo_style.Var(ImGuiStyleVar_FrameBorderSize, 0.0f);
    popup_open = ImGui::BeginCombo("##Camera", nullptr, ImGuiComboFlags_NoArrowButton);
  }
  if (popup_open) {
    CameraSelectionItems(model, camera, camera_index);
    ImGui::EndCombo();
  }
  const bool cam_hovered = !popup_open && ImGui::IsItemHovered();
  const bool cam_active = !popup_open && ImGui::IsItemActive();

  std::string cam_name;
  std::string preview;
  ImVec2 preview_size;
  auto refresh_preview = [&]() {
    cam_name = GetCameraName(model, camera, camera_index);
    preview = std::string(ICON_FA_CAMERA) + " " + cam_name;
    preview_size = ImGui::CalcTextSize(preview.c_str());
  };
  refresh_preview();
  if (!popup_open) {
    if (preview_size.x > text_max_x - text_min_x) {
      ImGui::SetItemTooltip("Camera: %s\nSwitch camera ([ / ])", cam_name.c_str());
    } else {
      ImGui::SetItemTooltip("%s", "Switch camera ([ / ])");
    }
  }

  // Right half: integrated Align action (kept clickable when aligned so drifts
  // smaller than IsCameraAligned's tolerance still snap back).
  ImGui::SameLine(0.0f, 0.0f);
  const bool align_clicked = ImGui::InvisibleButton("##align", ImVec2(frame_h, frame_h));
  const bool align_hovered = ImGui::IsItemHovered();
  const bool align_active = ImGui::IsItemActive();
  if (align_clicked) {
    camera_index = AlignCamera(model, &camera, camera_index);
    refresh_preview();
  }
  const bool has_home = HomeCameraId(model) >= 0;
  const bool aligned = IsCameraAligned(model, camera, camera_index);
  const char* mod = ImGui::GetIO().ConfigMacOSXBehaviors ? "Cmd" : "Ctrl";
  const char* hint = has_home ? "Return to home camera" : "Recenter on the model";
  if (aligned) {
    hint = has_home ? "Already at home camera" : "Already at default view";
  }
  ImGui::SetItemTooltip("Align camera (%s+A)\n%s", mod, hint);

  // Paint the unified pill back-to-front.
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float rounding = s.FrameRounding;
  dl->AddRectFilled(pill_min, pill_max, ImGui::GetColorU32(ImGuiCol_Button), rounding);

  const bool cam_lit = popup_open || cam_hovered || cam_active;
  const bool align_lit = align_hovered || align_active;
  auto fill_half = [&](float x0, float x1, bool lit, bool active, ImDrawFlags corners) {
    if (!lit) return;
    const ImU32 col = ImGui::GetColorU32(active ? ImGuiCol_ButtonActive : ImGuiCol_ButtonHovered);
    dl->AddRectFilled(ImVec2(x0, pill_min.y), ImVec2(x1, pill_max.y), col, rounding, corners);
  };
  fill_half(pill_min.x, split_x, cam_lit, cam_active, ImDrawFlags_RoundCornersLeft);
  fill_half(split_x, pill_max.x, align_lit, align_active, ImDrawFlags_RoundCornersRight);
  if (!cam_lit && !align_lit) {
    DrawPillDivider(dl, split_x, pill_min.y, pill_max.y);
  }

  ImGui::RenderTextEllipsis(dl, ImVec2(text_min_x, pill_min.y + s.FramePadding.y),
                            ImVec2(text_max_x, pill_max.y), text_max_x, preview.c_str(), nullptr,
                            &preview_size);
  DrawIcon(dl, popup_open ? Icon::kChevronUp : Icon::kChevronDown, chevron_pos, chevron_size,
           ImGui::GetColorU32(cam_lit ? ImGuiCol_Text : ImGuiCol_TextDisabled));

  const float icon_size = std::round(frame_h * 0.66f);
  const float icon_inset = std::round((frame_h - icon_size) * 0.5f);
  const ImU32 align_col =
      ImGui::GetColorU32((!aligned || align_lit) ? ImGuiCol_Text : ImGuiCol_TextDisabled);
  DrawIcon(dl, Icon::kAlign, ImVec2(split_x + icon_inset, pill_min.y + icon_inset), icon_size,
           align_col);

  if (s.FrameBorderSize > 0.0f) {
    dl->AddRect(pill_min, pill_max, ImGui::GetColorU32(ImGuiCol_Border), rounding,
                s.FrameBorderSize);
  }
}

// Returns true if the draw mode renders shaded geometry. Twin of
// IsShadedDrawMode in src/render/filament/core/renderable.h; no default case, so
// that the compiler flags new draw modes.
bool IsShadedDrawMode(mjrDrawMode mode) {
  switch (mode) {
    case mjDRAW_MODE_DEFAULT:
    case mjDRAW_MODE_DEFAULT_NO_TEXTURES:
    case mjDRAW_MODE_ISLANDS:
      return true;
    case mjDRAW_MODE_WIREFRAME:
    case mjDRAW_MODE_DEPTH:
    case mjDRAW_MODE_SEGMENTATION_BY_ID:
    case mjDRAW_MODE_SEGMENTATION_BY_COLOR:
      return false;
  }
  return false;
}

// Returns the visible wireframe mode: mjDRAW_MODE_WIREFRAME counts as exclusive,
// and other non-shaded draw modes ignore `wireframe_mode`.
int VisibleWireframeMode(int wireframe_mode, mjrDrawMode draw_mode) {
  if (draw_mode == mjDRAW_MODE_WIREFRAME) return mjWIREFRAME_MODE_EXCLUSIVE;
  return IsShadedDrawMode(draw_mode) ? wireframe_mode : mjWIREFRAME_MODE_DISABLED;
}

// Sets the wireframe mode, leaving non-shaded draw modes so that it is visible.
void SetWireframeMode(int new_mode, int& wireframe_mode, mjrDrawMode& draw_mode) {
  if (!IsShadedDrawMode(draw_mode)) draw_mode = mjDRAW_MODE_DEFAULT;
  wireframe_mode = new_mode;
}

// Renders the wireframe and wireframe overlay toggles as one joined, mutually
// exclusive pair; clicking the active one turns it off. Returns true if clicked.
bool WireframePairGui(int& wireframe_mode, mjrDrawMode& draw_mode, const char* shortcut) {
  struct Half {
    int mode;
    Icon icon;
    const char* id;
    const char* tooltip;
  };
  constexpr Half kHalves[] = {
      {mjWIREFRAME_MODE_EXCLUSIVE, Icon::kWireframe, "##wireframe", "Wireframe\nEdges only"},
      {mjWIREFRAME_MODE_OVERLAY, Icon::kWireframeOverlay, "##wireframe_overlay",
       "Wireframe overlay\nEdges over shaded geometry"},
  };
  const ImGuiStyle& s = ImGui::GetStyle();
  const float size = ImGui::GetFrameHeight();
  const ImVec2 pair_min = ImGui::GetCursorScreenPos();
  const float split_x = pair_min.x + size;
  const ImVec2 pair_max(split_x + size, pair_min.y + size);

  bool clicked = false;
  bool hovered[2];
  bool held[2];
  for (int i = 0; i < 2; ++i) {
    const Half& half = kHalves[i];
    if (i > 0) ImGui::SameLine(0.0f, 0.0f);
    if (ImGui::InvisibleButton(half.id, ImVec2(size, size))) {
      const bool on = VisibleWireframeMode(wireframe_mode, draw_mode) == half.mode;
      SetWireframeMode(on ? mjWIREFRAME_MODE_DISABLED : half.mode, wireframe_mode, draw_mode);
      clicked = true;
    }
    hovered[i] = ImGui::IsItemHovered();
    held[i] = ImGui::IsItemActive();
    if (shortcut != nullptr && shortcut[0] != '\0') {
      ImGui::SetItemTooltip("%s (%s cycles)", half.tooltip, shortcut);
    } else {
      ImGui::SetItemTooltip("%s", half.tooltip);
    }
  }

  // Paint the pair back-to-front, after both clicks are resolved.
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(pair_min, pair_max, ImGui::GetColorU32(ImGuiCol_Button), s.FrameRounding);
  const int visible_mode = VisibleWireframeMode(wireframe_mode, draw_mode);
  const float icon_size = std::round(size * 0.66f);
  const float icon_inset = std::round((size - icon_size) * 0.5f);
  bool any_filled = false;
  for (int i = 0; i < 2; ++i) {
    const bool on = visible_mode == kHalves[i].mode;
    const float x = pair_min.x + i * size;
    if (on || hovered[i] || held[i]) {
      dl->AddRectFilled(
          ImVec2(x, pair_min.y), ImVec2(x + size, pair_max.y),
          ImGui::GetColorU32(on || held[i] ? ImGuiCol_ButtonActive : ImGuiCol_ButtonHovered),
          s.FrameRounding, i == 0 ? ImDrawFlags_RoundCornersLeft : ImDrawFlags_RoundCornersRight);
      any_filled = true;
    }
    // Match IconToggle's dimmed icon while off.
    const ImVec4 icon_color =
        on ? s.Colors[ImGuiCol_Text]
           : ImLerp(s.Colors[ImGuiCol_TextDisabled], s.Colors[ImGuiCol_Text], 0.5f);
    DrawIcon(dl, kHalves[i].icon, ImVec2(x + icon_inset, pair_min.y + icon_inset), icon_size,
             ImGui::GetColorU32(icon_color));
  }
  if (!any_filled) {
    DrawPillDivider(dl, split_x, pair_min.y, pair_max.y);
  }
  if (s.FrameBorderSize > 0.0f) {
    dl->AddRect(pair_min, pair_max, ImGui::GetColorU32(ImGuiCol_Border), s.FrameRounding,
                s.FrameBorderSize);
  }
  return clicked;
}

}  // namespace

void CycleWireframeMode(int& wireframe_mode, mjrDrawMode& draw_mode) {
  int next = mjWIREFRAME_MODE_DISABLED;
  switch (VisibleWireframeMode(wireframe_mode, draw_mode)) {
    case mjWIREFRAME_MODE_DISABLED:
      next = mjWIREFRAME_MODE_EXCLUSIVE;
      break;
    case mjWIREFRAME_MODE_EXCLUSIVE:
      next = mjWIREFRAME_MODE_OVERLAY;
      break;
  }
  SetWireframeMode(next, wireframe_mode, draw_mode);
}

float ViewportOverlayGui(const mjModel* model, mjvCamera& camera, int& camera_index,
                         mjvOption* vis_options, mjrfRenderOpts* render_opts,
                         mjrDrawMode* draw_mode, const ImVec4& workspace_rect) {
  if (model == nullptr) return 0.0f;
  const float scale = ImGui::GetWindowDpiScale();
  const float margin = 8.0f * scale;
  constexpr ImGuiWindowFlags kOverlayFlags =
      ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove |
      ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
      ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoBackground;
  ImGui::SetNextWindowPos(ImVec2(workspace_rect.x + margin, workspace_rect.y + margin),
                          ImGuiCond_Always);
  // Scope zero padding/border to Begin so the combo popup and tooltips keep
  // their default padding and border.
  bool open = false;
  {
    ScopedStyle window_style;
    window_style.Var(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    window_style.Var(ImGuiStyleVar_WindowBorderSize, 0.0f);
    open = ImGui::Begin("##ViewportOverlay", nullptr, kOverlayFlags);
  }
  float height = 0.0f;
  if (open) {
    // Composite translucent hover fills (e.g. Light theme) over Button so
    // hovered overlay controls stay opaque over the 3D scene.
    ScopedStyle overlay_style;
    const ImVec4 btn = ImGui::GetStyleColorVec4(ImGuiCol_Button);
    const ImVec4 hover = ImGui::GetStyleColorVec4(ImGuiCol_ButtonHovered);
    if (hover.w < 1.0f) {
      ImVec4 opaque_hover = ImLerp(btn, hover, hover.w);
      opaque_hover.w = btn.w;
      overlay_style.Color(ImGuiCol_ButtonHovered, ImColor(opaque_hover));
    }

    CameraPillGui(model, camera, camera_index, scale);

    // Quick toggles for the most used visualization flags.
    const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
    bool first = true;
    auto next_toggle = [&]() {
      ImGui::SameLine(0, first ? 2.0f * spacing : spacing);
      first = false;
    };
    auto add_toggle = [&](Icon icon, const char* label, const char* shortcut, bool on) {
      next_toggle();
      ImGui::PushID(label);
      const bool clicked = IconToggle("##toggle", icon, &on);
      if (shortcut != nullptr && shortcut[0] != '\0') {
        ImGui::SetItemTooltip("%s (%s)", label, shortcut);
      } else {
        ImGui::SetItemTooltip("%s", label);
      }
      ImGui::PopID();
      return clicked;
    };
    auto add_vis_toggle = [&](Icon icon, const char* label, int flag) {
      if (vis_options == nullptr) return;
      mjtByte& value = vis_options->flags[flag];
      if (add_toggle(icon, label, mjVISSTRING[flag][2], value != 0)) {
        value = value ? 0 : 1;
      }
    };
    const bool is_wasd = camera_index == kFreeCameraIdx;
    add_vis_toggle(Icon::kContactPoints, "Contact points", mjVIS_CONTACTPOINT);
    add_vis_toggle(Icon::kContactForces, "Contact forces", mjVIS_CONTACTFORCE);
    add_vis_toggle(Icon::kJoints, "Joints", mjVIS_JOINT);
    add_vis_toggle(Icon::kConvexHull, "Convex hull", mjVIS_CONVEXHULL);
    add_vis_toggle(Icon::kTransparent, "Transparent", mjVIS_TRANSPARENT);
    if (draw_mode != nullptr && render_opts != nullptr) {
      // W flies the camera in WASD mode instead of cycling wireframe.
      const char* shortcut = is_wasd ? nullptr : mjRNDSTRING[mjRND_WIREFRAME][2];
      next_toggle();
      if (WireframePairGui(render_opts->wireframe.mode, *draw_mode, shortcut)) {
        if (vis_options != nullptr) {
          vis_options->flags[mjVIS_ISLAND] = *draw_mode == mjDRAW_MODE_ISLANDS ? 1 : 0;
        }
      }
    }
    add_vis_toggle(Icon::kCenterOfMass, "Center of mass", mjVIS_COM);
    height = ImGui::GetWindowSize().y;
  }
  ImGui::End();
  return margin + height;
}

namespace {

float SpeedComboExtraPadX(bool compact) {
  return compact ? 0.f : 5.f * ImGui::GetStyle().FontScaleDpi;
}

// Worst-case width of SpeedComboGui so toggling the measured-speed suffix (or
// its digit count changing) never shifts the surrounding layout. In compact
// mode, omits the measured-speed suffix so the combo fits beside centered
// transport controls on narrow screens.
float SpeedComboWidth(int speed_index, bool compact = false) {
  const int idx = std::clamp<int>(speed_index, 0, kPercentRealTime.size() - 1);
  const char* suffix = compact ? "" : " (-99.9%)";
  char speed_sizing[64];
  std::snprintf(speed_sizing, sizeof(speed_sizing), "%s %s%s", ICON_FA_TACHOMETER,
                kPercentRealTime[idx], suffix);
  const float pad_x = ImGui::GetStyle().FramePadding.x + SpeedComboExtraPadX(compact);
  return ImGui::CalcTextSize(speed_sizing).x + pad_x * 2.f;
}

// The speed selector: a combo of kPercentRealTime speeds, showing the measured
// speed too when the simulation can't keep up (unless `compact` is true).
void SpeedComboGui(StepControl& step_control, int& speed_index, bool compact = false) {
  const int idx = std::clamp<int>(speed_index, 0, kPercentRealTime.size() - 1);
  const float combo_width = SpeedComboWidth(idx, compact);
  const ImVec2 frame_pad = ImGui::GetStyle().FramePadding;
  const auto [misaligned, measured] = IsSpeedMisaligned(step_control);

  char speed_preview[64];
  if (misaligned && !compact) {
    std::snprintf(speed_preview, sizeof(speed_preview), "%s %s (%-4.1f%%)", ICON_FA_TACHOMETER,
                  kPercentRealTime[idx], measured);
  } else {
    std::snprintf(speed_preview, sizeof(speed_preview), "%s %s", ICON_FA_TACHOMETER,
                  kPercentRealTime[idx]);
  }

  {
    ScopedStyle style;
    style.Var(ImGuiStyleVar_FramePadding,
              ImVec2(frame_pad.x + SpeedComboExtraPadX(compact), frame_pad.y));
    ImGui::SetNextItemWidth(combo_width);
    if (ImGui::BeginCombo("##Speed", speed_preview, ImGuiComboFlags_NoArrowButton)) {
      for (int n = 0; n < kPercentRealTime.size(); n++) {
        if (ImGui::Selectable(kPercentRealTime[n], (idx == n))) {
          SetSpeedIndex(&step_control, speed_index, n);
        }
      }
      ImGui::EndCombo();
    }
  }

  if (misaligned && compact) {
    ImGui::SetItemTooltip("Desired Speed (Measured: %.1f%%)", measured);
  } else if (misaligned) {
    ImGui::SetItemTooltip("%s", "Desired Speed (Measured Speed)");
  } else {
    ImGui::SetItemTooltip("%s", "Desired Speed");
  }
}

}  // namespace

void SetSpeedIndex(StepControl* step_control, int& speed_index, int request_idx) {
  if (!step_control || request_idx == speed_index || kPercentRealTime.empty()) {
    return;
  }

  speed_index = std::clamp<int>(request_idx, 0, kPercentRealTime.size() - 1);
  float speed = std::stof(kPercentRealTime[speed_index]);
  step_control->SetSpeed(speed);
}

void LoadHistoryFrame(SimHistory& history, const mjModel* model, mjData* data, int index) {
  if (model == nullptr || data == nullptr) {
    return;
  }
  std::span<mjtNum> state = history.SetIndex(index);
  if (!state.empty()) {
    mj_setState(model, data, state.data(), mjSTATE_INTEGRATION);
    mj_forward(model, data);
  }
}

void RecordHistoryFrame(SimHistory& history, SimulationTimelineState& timeline,
                        const mjModel* model, const mjData* data) {
  if (model == nullptr || data == nullptr) {
    return;
  }
  std::span<mjtNum> state = history.AddToHistory();
  if (!state.empty()) {
    mj_getState(model, data, state.data(), mjSTATE_INTEGRATION);
    timeline.sim_head_time = data->time;
    timeline.SetHistorySize(history.Size());
    timeline.SetHistoryIndex(history.GetIndex());
  }
}

void ResetHistory(SimHistory& history, SimulationTimelineState& timeline, const mjModel* model,
                  const mjData* data) {
  if (model == nullptr) {
    return;
  }
  history.Init(mj_stateSize(model, mjSTATE_INTEGRATION));
  timeline = SimulationTimelineState();
  RecordHistoryFrame(history, timeline, model, data);
}

static std::string FormatTimelineTime(double time_in_s) {
  if (time_in_s < 0.0) time_in_s = 0.0;
  char buf[64];
  if (time_in_s == 0.0) {
    return "0.00s";
  } else if (time_in_s < 1e-3) {
    // Microseconds range.
    const double t_us = time_in_s * 1e6;
    if (t_us >= 100.0) {
      std::snprintf(buf, sizeof(buf), "%.0f\xC2\xB5s", t_us);
    } else if (t_us >= 10.0) {
      std::snprintf(buf, sizeof(buf), "%.1f\xC2\xB5s", t_us);
    } else {
      std::snprintf(buf, sizeof(buf), "%.2f\xC2\xB5s", t_us);
    }
  } else if (time_in_s < 1.0) {
    // Milliseconds range.
    const double t_ms = time_in_s * 1e3;
    if (t_ms >= 100.0) {
      std::snprintf(buf, sizeof(buf), "%.0fms", t_ms);
    } else if (t_ms >= 10.0) {
      std::snprintf(buf, sizeof(buf), "%.1fms", t_ms);
    } else {
      std::snprintf(buf, sizeof(buf), "%.2fms", t_ms);
    }
  } else {
    // Seconds range.
    if (time_in_s >= 100.0) {
      std::snprintf(buf, sizeof(buf), "%.0fs", time_in_s);
    } else if (time_in_s >= 10.0) {
      std::snprintf(buf, sizeof(buf), "%.1fs", time_in_s);
    } else {
      std::snprintf(buf, sizeof(buf), "%.2fs", time_in_s);
    }
  }
  return buf;
}

namespace {

constexpr float kScrubberFontScale = 0.9f;
constexpr float kScrubberLineSpacing = 1.0f;
constexpr float kScrubberMinHeight = 24.0f;

// Two lines of scaled label text, or the 24 dp hit row if taller. Must be
// called at the window's unscaled (1.0) font scale.
float TimelineScrubberHeight() {
  const float dpi_scale = ImGui::GetWindowDpiScale() * ImGui::GetIO().FontGlobalScale;
  const float text_2lines_h =
      ImGui::GetTextLineHeight() * kScrubberFontScale * 2.0f + kScrubberLineSpacing;
  return std::max(kScrubberMinHeight * dpi_scale, text_2lines_h);
}

}  // namespace

void TimelineScrubberGui(const mjModel* model, mjData* data, StepControl& step_control,
                         SimulationTimelineState& timeline) {
  // Timeline scrubber: spine + sliding knob widget.
  const double max_time = timeline.sim_head_time;
  const int hist_size = timeline.history_size;
  const int hist_min = 1 - hist_size;  // most negative index (oldest)
  const int hist_max = 0;              // index 0 = most recent
  int current_index = timeline.history_index;
  const bool locked = (hist_size <= 1);

  // Compute current timestamp for LH label.
  const double timestep = (model != nullptr) ? model->opt.timestep : 0.002;
  double curr_time = (data != nullptr) ? data->time : (max_time + current_index * timestep);
  if (curr_time < 0.0) curr_time = 0.0;

  const int curr_step = ((model != nullptr) && model->opt.timestep > 0)
                            ? static_cast<int>(std::round(curr_time / model->opt.timestep))
                            : 0;
  const int max_step = ((model != nullptr) && model->opt.timestep > 0)
                           ? static_cast<int>(std::round(max_time / model->opt.timestep))
                           : 0;

  // Both LH and RH labels aim to be at 3 digits, switching units
  // independently.
  std::string lh_top_str = FormatTimelineTime(curr_time);
  std::string rh_top_str = FormatTimelineTime(max_time);
  std::string lh_bot_str = "(" + std::to_string(curr_step) + ")";
  std::string rh_bot_str = "(" + std::to_string(max_step) + ")";
  const char* lh_top_label = lh_top_str.c_str();
  const char* rh_top_label = rh_top_str.c_str();
  const char* lh_bot_label = lh_bot_str.c_str();
  const char* rh_bot_label = rh_bot_str.c_str();

  const float total_h = TimelineScrubberHeight();

  // Use slightly smaller text for timeline labels (e.g. 90% scale).
  ImGui::SetWindowFontScale(kScrubberFontScale);

  const ImVec2 cursor = ImGui::GetCursorScreenPos();
  const float spacing = ImGui::GetStyle().ItemSpacing.x;
  const float base_label_w =
      std::max(ImGui::CalcTextSize("88.8 ms").x, ImGui::CalcTextSize("88.8 \xC2\xB5s").x);
  const float curr_lh_w = std::max(
      {base_label_w, ImGui::CalcTextSize(lh_top_label).x, ImGui::CalcTextSize(lh_bot_label).x});
  if (curr_lh_w > timeline.lh_width) {
    timeline.lh_width = curr_lh_w;
  }
  const float curr_rh_w = std::max(
      {base_label_w, ImGui::CalcTextSize(rh_top_label).x, ImGui::CalcTextSize(rh_bot_label).x});
  if (curr_rh_w > timeline.rh_width) {
    timeline.rh_width = curr_rh_w;
  }
  const float lh_box_w = timeline.lh_width;
  const float rh_box_w = timeline.rh_width;
  const float track_w =
      std::max(10.0f, ImGui::GetContentRegionAvail().x - lh_box_w - rh_box_w - spacing * 2.0f);

  const float dpi_scale = ImGui::GetWindowDpiScale() * ImGui::GetIO().FontGlobalScale;
  const float spine_h = 4.0f * dpi_scale;
  const float knob_w = 6.0f * dpi_scale;
  const float knob_h = 18.0f * dpi_scale;
  const float text_line_h = ImGui::GetTextLineHeight();
  const float text_2lines_h = text_line_h * 2.0f + kScrubberLineSpacing;

  // Vertical center of the track row.
  const float row_center_y = cursor.y + total_h * 0.5f;
  const float track_x0 = cursor.x + lh_box_w + spacing;
  const float spine_y0 = row_center_y - spine_h * 0.5f;
  const float spine_y1 = row_center_y + spine_h * 0.5f;
  const float spine_x0 = track_x0;
  const float spine_x1 = track_x0 + track_w;

  // Compute knob position [0,1] along the spine.
  float t = 1.0f;  // Default: pinned to right end.
  if (!locked) {
    t = static_cast<float>(current_index - hist_min) / static_cast<float>(hist_max - hist_min);
  }
  const float knob_cx = spine_x0 + t * (track_w - knob_w) + knob_w * 0.5f;

  // Invisible interaction button over the full track area.
  ImGui::SetCursorScreenPos(ImVec2(track_x0, row_center_y - total_h * 0.5f));
  ImGui::InvisibleButton("##Scrubber", ImVec2(track_w, total_h));
  const bool hovered = ImGui::IsItemHovered();
  const bool active = ImGui::IsItemActive();

  // Handle dragging.
  if (!locked && (active || (hovered && ImGui::IsMouseDown(ImGuiMouseButton_Left)))) {
    const float mouse_x = ImGui::GetIO().MousePos.x;
    if (!timeline.scrubber_active) {
      timeline.scrubber_active = true;
      if (std::abs(mouse_x - knob_cx) <= knob_w) {
        timeline.scrubber_grab_offset = mouse_x - knob_cx;
      } else {
        timeline.scrubber_grab_offset = 0.0f;
      }
    }

    const float effective_mouse_x = mouse_x - timeline.scrubber_grab_offset;
    const float raw_t =
        (effective_mouse_x - spine_x0 - knob_w * 0.5f) / std::max(1.0f, track_w - knob_w);
    const float clamped_t = std::clamp(raw_t, 0.0f, 1.0f);

    int new_index = current_index;
    const float snap_eps =
        std::max(0.02f, std::min(0.05f, 8.0f / std::max(1.0f, track_w - knob_w)));
    if (clamped_t <= snap_eps || effective_mouse_x <= spine_x0 + knob_w * 0.5f + 6.0f) {
      new_index = hist_min;
    } else if (clamped_t >= 1.0f - snap_eps ||
               effective_mouse_x >= spine_x1 - knob_w * 0.5f - 6.0f) {
      new_index = hist_max;
    } else {
      const float inner_t = (clamped_t - snap_eps) / (1.0f - 2.0f * snap_eps);
      new_index = hist_min + static_cast<int>(std::round(inner_t * (hist_max - hist_min)));
    }

    if (new_index != current_index) {
      timeline.SetHistoryIndex(new_index);
      step_control.SetPauseState(StepControl::PauseState::kNormalPaused);
      current_index = timeline.history_index;
      t = static_cast<float>(current_index - hist_min) / static_cast<float>(hist_max - hist_min);
      curr_time = max_time + current_index * timestep;
      if (curr_time < 0.0) curr_time = 0.0;
      lh_top_str = FormatTimelineTime(curr_time);
      lh_top_label = lh_top_str.c_str();
      const int updated_curr_step =
          ((model != nullptr) && model->opt.timestep > 0)
              ? static_cast<int>(std::round(curr_time / model->opt.timestep))
              : 0;
      lh_bot_str = "(" + std::to_string(updated_curr_step) + ")";
      lh_bot_label = lh_bot_str.c_str();
      const float updated_lh_w = std::max(
          {base_label_w, ImGui::CalcTextSize(lh_top_label).x, ImGui::CalcTextSize(lh_bot_label).x});
      if (updated_lh_w > timeline.lh_width) {
        timeline.lh_width = updated_lh_w;
      }
    }
  } else {
    timeline.scrubber_active = false;
  }

  // Draw LH labels (two lines, both right-aligned; step count muted).
  const float text_y0 = row_center_y - text_2lines_h * 0.5f;
  const float text_y1 = text_y0 + text_line_h + kScrubberLineSpacing;

  const float lh_top_x = cursor.x + lh_box_w - ImGui::CalcTextSize(lh_top_label).x;
  ImGui::SetCursorScreenPos(ImVec2(lh_top_x, text_y0));
  ImGui::TextUnformatted(lh_top_label);
  ImGui::SetItemTooltip("%s", "Current simulation time");

  const float lh_bot_x = cursor.x + lh_box_w - ImGui::CalcTextSize(lh_bot_label).x;
  ImGui::SetCursorScreenPos(ImVec2(lh_bot_x, text_y1));
  ImGui::TextDisabled("%s", lh_bot_label);
  ImGui::SetItemTooltip("%s", "Current simulation step");

  // Draw RH labels (two lines, both left-aligned; step count muted).
  const float rh_x0 = track_x0 + track_w + spacing;
  ImGui::SetCursorScreenPos(ImVec2(rh_x0, text_y0));
  ImGui::TextUnformatted(rh_top_label);
  ImGui::SetItemTooltip("%s", "Latest recorded time");

  ImGui::SetCursorScreenPos(ImVec2(rh_x0, text_y1));
  ImGui::TextDisabled("%s", rh_bot_label);
  ImGui::SetItemTooltip("%s", "Latest recorded step");

  // Restore window font scale.
  ImGui::SetWindowFontScale(1.0f);

  // Draw spine, filled progress track, and sleek capsule playhead.
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImGuiStyle& style = ImGui::GetStyle();

  // Spine.
  const ImVec4 scrollbar_bg = style.Colors[ImGuiCol_ScrollbarBg];
  ImGuiCol bg_col_idx;
  if (active) {
    bg_col_idx = ImGuiCol_FrameBgActive;
  } else if (hovered) {
    bg_col_idx = ImGuiCol_FrameBgHovered;
  } else {
    bg_col_idx = (scrollbar_bg.w > 0.01f) ? ImGuiCol_ScrollbarBg : ImGuiCol_FrameBg;
  }
  const ImU32 spine_col = ImGui::GetColorU32(bg_col_idx);
  dl->AddRectFilled(ImVec2(spine_x0, spine_y0), ImVec2(spine_x1, spine_y1), spine_col,
                    spine_h * 0.5f);

  // Filled progress portion to the left of the playhead.
  ImVec4 fill_col = style.Colors[active ? ImGuiCol_SliderGrabActive : ImGuiCol_SliderGrab];
  fill_col.w *= (hovered || active) ? 0.85f : 0.6f;
  if (knob_cx > spine_x0) {
    dl->AddRectFilled(ImVec2(spine_x0, spine_y0), ImVec2(knob_cx, spine_y1),
                      ImGui::GetColorU32(fill_col), spine_h * 0.5f);
  }

  // Capsule playhead (slightly wider when hovered or dragged).
  const float draw_knob_w = (hovered || active) ? (knob_w + 2.0f * dpi_scale) : knob_w;
  const float knob_x0 = knob_cx - draw_knob_w * 0.5f;
  const float knob_x1 = knob_cx + draw_knob_w * 0.5f;
  const float knob_y0 = row_center_y - knob_h * 0.5f;
  const float knob_y1 = row_center_y + knob_h * 0.5f;

  const ImU32 knob_col =
      ImGui::GetColorU32((hovered || active) ? ImGuiCol_SliderGrabActive : ImGuiCol_SliderGrab);
  dl->AddRectFilled(ImVec2(knob_x0, knob_y0), ImVec2(knob_x1, knob_y1), knob_col,
                    draw_knob_w * 0.5f);

  // Advance layout cursor past this row.
  ImGui::SetCursorScreenPos(ImVec2(cursor.x, cursor.y + total_h));
  ImGui::Dummy(ImVec2(0.0f, 0.0f));
}

void PlaybarGui(const mjModel* model, mjData* data, StepControl& step_control,
                SimulationTimelineState& timeline, int& speed_index,
                const std::function<void()>& reset, const std::function<void()>& reload) {
  using PauseState = StepControl::PauseState;
  ImGui::PushID("Playbar");

  const float dpi_scale = ImGui::GetWindowDpiScale() * ImGui::GetIO().FontGlobalScale;
  const float start_x = ImGui::GetCursorPosX();
  const float row_y = ImGui::GetCursorPosY();
  const float avail_w = ImGui::GetContentRegionAvail().x;
  const float row_h = std::max(ImGui::GetContentRegionAvail().y, ImGui::GetFrameHeight());
  const bool compact = IsPlaybarCompact(ImGui::GetWindowWidth(), dpi_scale);

  const float frame_h = ImGui::GetFrameHeight();
  const float tight_sp = ImGui::GetStyle().ItemInnerSpacing.x;
  const float group_spacing = frame_h * 0.8f;
  const ImVec2 button(frame_h * 1.35f, frame_h);
  const float play_w = frame_h * 2.1f;
  const float scrubber_h = TimelineScrubberHeight();

  const int oldest = std::min(0, 1 - timeline.history_size);
  const bool at_oldest = timeline.history_index <= oldest;
  const bool at_latest = timeline.history_index >= 0;
  const bool running = step_control.GetPauseState() == PauseState::kUnpaused;
  // Viewing history needs the simulation paused, as for the scrubber.
  auto load_frame = [&](int index) {
    timeline.SetHistoryIndex(index);
    step_control.SetPauseState(PauseState::kNormalPaused);
  };

  auto draw_divider = [&]() {
    ImGui::SameLine(0, group_spacing * 0.5f);
    ImGui::SeparatorEx(ImGuiSeparatorFlags_Vertical);
    ImGui::SameLine(0, group_spacing * 0.5f);
  };

  bool show_jump = true;
  float transport_x = 0.0f;
  float speed_x = 0.0f;
  float controls_y = row_y + std::max(0.0f, (row_h - frame_h) * 0.5f);
  if (compact) {
    // Place Reset/Reload on the left, Speed on the right, and center the
    // symmetric transport group on Play/Pause. Drop the jump-to-end buttons if
    // they would collide with the left or right group.
    const float left_w = 2.0f * button.x + tight_sp;
    const float speed_w = SpeedComboWidth(speed_index, /*compact=*/true);
    const float base_transport_w = play_w + 2.0f * (button.x + tight_sp);
    const float full_transport_w = base_transport_w + 2.0f * (button.x + tight_sp);
    const float min_side_clearance = std::max(left_w, speed_w) + group_spacing;
    show_jump = full_transport_w * 0.5f + min_side_clearance <= avail_w * 0.5f;
    const float transport_w = show_jump ? full_transport_w : base_transport_w;
    transport_x =
        std::max(start_x + left_w + group_spacing, start_x + (avail_w - transport_w) * 0.5f);
    speed_x = std::max(transport_x + transport_w + group_spacing, start_x + avail_w - speed_w);

    const float row_gap = 6.0f * dpi_scale;
    const float total_h = scrubber_h + row_gap + frame_h;
    const float top_y = row_y + std::max(0.0f, (row_h - total_h) * 0.5f);
    ImGui::SetCursorPosY(top_y);
    TimelineScrubberGui(model, data, step_control, timeline);
    controls_y = top_y + scrubber_h + row_gap;
  }

  // Borderless at rest, hover/press fill from theme, so Play/Pause and the
  // scrubber carry the visual focus. Use a stable "###id" suffix so icon swaps
  // do not change the ImGui item ID.
  auto ghost_button = [&](const char* icon, const char* id, const char* tooltip,
                          bool disabled = false) {
    char label[32];
    std::snprintf(label, sizeof(label), "%s###%s", icon, id);
    ScopedStyle ghost;
    ghost.Var(ImGuiStyleVar_FrameBorderSize, 0.0f);
    ghost.Color(ImGuiCol_Button, ImColor(0, 0, 0, 0));
    ImGui::BeginDisabled(disabled);
    const bool clicked = ImGui::Button(label, button);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled)) {
      ImGui::SetTooltip("%s", tooltip);
    }
    return clicked;
  };

  ImGui::SetCursorPos(ImVec2(start_x, controls_y));
  if (ghost_button(ICON_FA_UNDO, "Reset", "Reset (Backspace)")) {
    reset();
  }
  ImGui::SameLine(0, tight_sp);
  if (ghost_button(ICON_FA_REFRESH, "Reload", "Reload model")) {
    reload();
  }

  if (compact) {
    ImGui::SetCursorPos(ImVec2(transport_x, controls_y));
  } else {
    draw_divider();
  }
  if (show_jump) {
    if (ghost_button(ICON_FA_FAST_BACKWARD, "JumpOldest", "Jump to the oldest recorded frame",
                     at_oldest)) {
      load_frame(oldest);
    }
    ImGui::SameLine(0, tight_sp);
  }
  if (ghost_button(ICON_FA_CARET_LEFT, "StepBack", "Step back one frame (Left)", at_oldest)) {
    load_frame(timeline.history_index - 1);
  }

  // Play / pause toggle, green while running. Use "###" so the ImGui ID stays
  // stable when the icon flips between play and pause.
  ImGui::SameLine(0, tight_sp);
  const bool is_dark = ImGui::GetStyle().Colors[ImGuiCol_WindowBg].x < 0.5f;
  const ImColor green = is_dark ? ImColor(40, 125, 60, 255) : ImColor(40, 180, 40, 255);
  char play_label[32];
  std::snprintf(play_label, sizeof(play_label), "%s###PlayPause",
                running ? ICON_FA_PAUSE : ICON_FA_PLAY);
  if (ImGui_ColorButton(play_label, running, green, ImVec2(play_w, frame_h))) {
    step_control.SetPauseState(running ? PauseState::kNormalPaused : PauseState::kUnpaused);
  }
  ImGui::SetItemTooltip("%s", running ? "Pause (Space)" : "Play (Space)");

  // Disable single-stepping while running: StepControl only consumes a single
  // step request once paused, so clicking it while running would defer a step.
  ImGui::SameLine(0, tight_sp);
  const char* step_fwd_tooltip =
      !at_latest ? "Step forward one frame (Right)"
                 : (running ? "Pause to single step (Right)" : "Single step (Right)");
  if (ghost_button(ICON_FA_CARET_RIGHT, "StepForward", step_fwd_tooltip,
                   /*disabled=*/running && at_latest)) {
    if (at_latest) {
      step_control.RequestSingleStep();
    } else {
      load_frame(timeline.history_index + 1);
    }
  }
  if (show_jump) {
    ImGui::SameLine(0, tight_sp);
    if (ghost_button(ICON_FA_FAST_FORWARD, "JumpLatest", "Jump to the latest frame", at_latest)) {
      load_frame(0);
    }
  }

  if (compact) {
    ImGui::SetCursorPos(ImVec2(speed_x, controls_y));
  } else {
    draw_divider();
  }
  SpeedComboGui(step_control, speed_index, compact);

  if (!compact) {
    draw_divider();
    // The scrubber fills the rest of the row.
    ImGui::SetCursorPosY(row_y + std::max(0.0f, (row_h - scrubber_h) * 0.5f));
    TimelineScrubberGui(model, data, step_control, timeline);
  }

  ImGui::PopID();
}

void SimulationGui(const SimulationGuiContext& ctx) {
  const ImGuiChildFlags child_flags =
      ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize;
  const ImGuiTreeNodeFlags node_flags =
      ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_Framed;

  ImGui::BeginChild("SimulationGui", {0, 0}, child_flags);
  if (SectionHeader("Simulation", node_flags | ImGuiTreeNodeFlags_DefaultOpen, 0.65f)) {
    ImGui::PushID("SimSection");

    const float slider_w =
        -ImGui::CalcTextSize(" Keyframe").x - ImGui::GetStyle().ItemInnerSpacing.x;

    // Keyframe controls.
    if (ctx.model->nkey > 0) {
      {
        if (*ctx.key_idx >= ctx.model->nkey || *ctx.key_idx < -1) {
          *ctx.key_idx = -1;
        }
        std::string key_name = GetKeyframeName(ctx.model, *ctx.key_idx);
        ImGui::SetNextItemWidth(slider_w);
        if (ImGui::BeginCombo("Keyframe", key_name.c_str())) {
          if (ImGui::Selectable("\xE2\x80\x94", (*ctx.key_idx == -1))) {
            *ctx.key_idx = -1;
            ctx.reset();
          }
          for (int k = 0; k < ctx.model->nkey; k++) {
            std::string item_name = GetKeyframeName(ctx.model, k);
            ImGui::PushID(k);
            if (ImGui::Selectable(item_name.c_str(), (*ctx.key_idx == k))) {
              *ctx.key_idx = k;
              ctx.reset();
            }
            ImGui::PopID();
          }
          ImGui::EndCombo();
        }
      }

      // Keyframe buttons.
      {
        char save_label[32];
        std::snprintf(save_label, sizeof(save_label), "%s Save keyframe", ICON_FA_UPLOAD);
        char copy_label[32];
        std::snprintf(copy_label, sizeof(copy_label), "%s Copy keyframe", ICON_FA_COPY);

        const float avail = ImGui::GetContentRegionAvail().x;
        const float spacing = ImGui::GetStyle().ItemSpacing.x;
        const float btn_w = (avail - spacing) / 2.0f;

        ImGui::BeginDisabled(*ctx.key_idx < 0 || *ctx.key_idx >= ctx.model->nkey);
        if (ImGui::Button(save_label, ImVec2(btn_w, 0))) {
          ctx.save_keyframe();
        }
        ImGui::SetItemTooltip("%s", "Save active state to selected keyframe");
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button(copy_label, ImVec2(btn_w, 0))) {
          std::string str = KeyframeToString(ctx.model, ctx.data, false);
          MaybeSaveToClipboard(str);
        }
        ImGui::SetItemTooltip("%s", "Copy active state to clipboard as MJCF XML");
      }

      ImGui::Spacing();
      ImGui::Separator();
      ImGui::Spacing();
    }

    // Thread control.
    ImGui::SetNextItemWidth(slider_w);
    ImGui::BeginDisabled(std::thread::hardware_concurrency() <= 1);
    if (ImGui::SliderInt("Threads", &(*ctx.nthread), 0, 8, "%d worker threads")) {
      (*ctx.update_threadpool) = true;
    }
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("%s", "Number of worker threads in threadpool");
    ImGui::Spacing();

    ImGui::PopID();
    ImGui::TreePop();
  }
  ImGui::EndChild();
}

bool ThemeSelectGui(GuiTheme* theme, const ImVec2& size) {
  static constexpr const char* ICON_DARKMODE = ICON_FA_CIRCLE;
  static constexpr const char* ICON_LIGHTMODE = ICON_FA_CIRCLE_O;
  static constexpr const char* ICON_CLASSICMODE = ICON_FA_ADJUST;
  const char* theme_icons[] = {ICON_LIGHTMODE, ICON_DARKMODE, ICON_CLASSICMODE};

  int theme_idx = static_cast<int>(*theme);
  if (ImGui::Button(theme_icons[theme_idx], size)) {
    theme_idx = (theme_idx + 1) % IM_ARRAYSIZE(theme_icons);
    *theme = static_cast<GuiTheme>(theme_idx);
    return true;
  }
  ImGui::SetItemTooltip("%s", "Toggle theme");

  return false;
}

bool ThemeMenuGui(GuiTheme* theme) {
  bool changed = false;
  if (ImGui::BeginMenu("Theme")) {
    if (ImGui::MenuItem("Light", nullptr, *theme == GuiTheme::kLight)) {
      *theme = GuiTheme::kLight;
      SetupTheme(*theme);
      ImGui::GetIO().WantSaveIniSettings = true;
      changed = true;
    }
    if (ImGui::MenuItem("Dark", nullptr, *theme == GuiTheme::kDark)) {
      *theme = GuiTheme::kDark;
      SetupTheme(*theme);
      ImGui::GetIO().WantSaveIniSettings = true;
      changed = true;
    }
    if (ImGui::MenuItem("Classic", nullptr, *theme == GuiTheme::kClassic)) {
      *theme = GuiTheme::kClassic;
      SetupTheme(*theme);
      ImGui::GetIO().WantSaveIniSettings = true;
      changed = true;
    }
    ImGui::EndMenu();
  }
  return changed;
}

bool LabelSelectionGui(mjvOption* opts) {
  static constexpr const char* ICON_LABEL = ICON_FA_COMMENT;
  static constexpr const char* kLabelNames[] = {
      "None",      "Body",    "Joint",    "Geom",       "Site",  "Camera",
      "Light",     "Tendon",  "Actuator", "Constraint", "Flex",  "Skin",
      "Selection", "Sel Pnt", "Contact",  "Force",      "Island"};

  bool changed = false;
  const std::string label_preview = opts->label == 0
                                        ? std::string(ICON_LABEL) + " Label"
                                        : std::string(ICON_LABEL) + " " + kLabelNames[opts->label];
  ImGui::SetNextItemWidth(GetExpectedLabelWidth());
  if (ImGui::BeginCombo("##Label", label_preview.c_str(), ImGuiComboFlags_NoArrowButton)) {
    for (int n = 0; n < IM_ARRAYSIZE(kLabelNames); n++) {
      if (ImGui::Selectable(kLabelNames[n], (opts->label == n))) {
        changed = true;
        opts->label = n;
      }
    }
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("%s", "Label");
  return changed;
}

bool FrameSelectionGui(mjvOption* opts) {
  static constexpr const char* ICON_FRAME = ICON_FA_ARROWS;
  static constexpr const char* kFrameNames[] = {"None",   "Body",  "Geom",    "Site",
                                                "Camera", "Light", "Contact", "World"};

  bool changed = false;
  const std::string frame_preview = opts->frame == 0
                                        ? std::string(ICON_FRAME) + " Frame"
                                        : std::string(ICON_FRAME) + " " + kFrameNames[opts->frame];
  ImGui::SetNextItemWidth(GetExpectedLabelWidth());
  if (ImGui::BeginCombo("##Frame", frame_preview.c_str(), ImGuiComboFlags_NoArrowButton)) {
    for (int n = 0; n < IM_ARRAYSIZE(kFrameNames); n++) {
      if (ImGui::Selectable(kFrameNames[n], (opts->frame == n))) {
        opts->frame = n;
        changed = true;
      }
    }
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("%s", "Frame");
  return changed;
}

std::string GetKeyframeName(const mjModel* model, int index) {
  if (index < 0) {
    return "\xE2\x80\x94";
  }
  if (model && index < model->nkey) {
    if (const char* key_name = mj_id2name(model, mjOBJ_KEY, index)) {
      return key_name;
    }
  }
  return "Key " + std::to_string(index);
}

std::string GetCameraName(const mjModel* model, const mjvCamera& camera, int index) {
  static constexpr char kCameraTumbleName[] = "Free: tumble";
  static constexpr char kCameraWasdName[] = "Free: wasd";
  static constexpr char kCameraUnnamedName[] = "Unnamed";

  if (index == kTumbleCameraIdx) {
    return kCameraTumbleName;
  } else if (index == kFreeCameraIdx) {
    return kCameraWasdName;
  } else if (index == kTrackingCameraIdx) {
    return "Tracking (" + std::to_string(camera.trackbodyid) + ")";
  } else if (const char* cam_name = mj_id2name(model, mjOBJ_CAMERA, index)) {
    return cam_name;
  } else {
    return kCameraUnnamedName;
  }
}

bool CameraSelectionGui(const mjModel* model, mjData* data, mjvCamera& camera, int& index) {
  static constexpr const char* ICON_CAMERA = ICON_FA_CAMERA;
  static constexpr const char* ICON_COPY_CAMERA = ICON_FA_COPY;

  // Copy camera button.
  const float btn_size = ImGui::GetFrameHeight();
  const ImVec2 square_size(btn_size, btn_size);
  if (ImGui::Button(ICON_COPY_CAMERA, square_size)) {
    std::string camera_string = CameraToString(data, &camera);
    MaybeSaveToClipboard(camera_string);
  }
  ImGui::SetItemTooltip("%s", "Copy Camera");
  ImGui::SameLine(0, 0);

  ImGui::SetNextItemWidth(GetExpectedLabelWidth());

  bool changed = false;
  const std::string preview = std::string(ICON_CAMERA) + " " + GetCameraName(model, camera, index);
  if (ImGui::BeginCombo("##Camera", preview.c_str(), ImGuiComboFlags_NoArrowButton)) {
    changed = CameraSelectionItems(model, camera, index);
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("%s", "Camera");
  return changed;
}

bool ViewGizmoGui(const mjModel* model, const mjData* data, mjvCamera& camera, int& camera_index,
                  ViewGizmoAnimation& animation, const ImVec4& workspace_rect) {
  if (model == nullptr || data == nullptr) {
    return false;
  }
  // Axis colors and labels.
  static constexpr ImU32 kAxisColors[3] = {IM_COL32(245, 63, 82, 255), IM_COL32(139, 220, 0, 255),
                                           IM_COL32(44, 143, 255, 255)};
  static constexpr const char* kAxisLabels[3] = {"X", "Y", "Z"};
  static constexpr const char* kNegativeAxisLabels[3] = {"-X", "-Y", "-Z"};
  constexpr double kAnimationSec = 0.25;
  constexpr double kDragDegPerPixel = 0.4;

  const float scale = ImGui::GetWindowDpiScale();
  const float axis_length = 40.0f * scale;
  const float bubble_radius = 9.0f * scale;
  const float half_extent = axis_length + bubble_radius;
  const float margin = 8.0f * scale;
  const ImVec2 size(2.0f * half_extent, 2.0f * half_extent);

  ImGui::SetNextWindowPos(
      ImVec2(workspace_rect.x + workspace_rect.z - margin, workspace_rect.y + margin),
      ImGuiCond_Always, ImVec2(1.0f, 0.0f));
  ImGui::SetNextWindowSize(size, ImGuiCond_Always);
  constexpr ImGuiWindowFlags kFlags =
      ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove |
      ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
      ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoScrollWithMouse;
  ScopedStyle style;
  style.Var(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
  style.Var(ImGuiStyleVar_WindowBorderSize, 0.0f);
  style.Var(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
  bool changed = false;
  if (!ImGui::Begin("##ViewGizmo", nullptr, kFlags)) {
    ImGui::End();
    return false;
  }

  const ImVec2 origin = ImGui::GetCursorScreenPos();
  const ImVec2 center(origin.x + half_extent, origin.y + half_extent);
  ImGui::InvisibleButton("##Gizmo", size);
  const bool hovered = ImGui::IsItemHovered();
  const bool active = ImGui::IsItemActive();
  const bool released = ImGui::IsItemDeactivated();

  // Project the world axes onto the view (x right, y down, depth away).
  mjtNum forward[3], up[3], right[3];
  mjv_cameraFrame(nullptr, forward, up, right, data, &camera);
  struct Bubble {
    int axis;
    int sign;
    ImVec2 pos;
    float depth;
  };
  Bubble bubbles[6];
  for (int i = 0; i < 6; ++i) {
    const int axis = i / 2;
    const int sign = (i % 2 == 0) ? 1 : -1;
    bubbles[i] = {axis, sign,
                  ImVec2(center.x + sign * axis_length * static_cast<float>(right[axis]),
                         center.y - sign * axis_length * static_cast<float>(up[axis])),
                  sign * static_cast<float>(forward[axis])};
  }
  std::sort(std::begin(bubbles), std::end(bubbles),
            [](const Bubble& a, const Bubble& b) { return a.depth > b.depth; });

  // The front-most bubble under the mouse.
  int hot = -1;
  if (hovered || active) {
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    for (int i = 5; i >= 0; --i) {
      const float dx = mouse.x - bubbles[i].pos.x;
      const float dy = mouse.y - bubbles[i].pos.y;
      if (dx * dx + dy * dy <= bubble_radius * bubble_radius) {
        hot = i;
        break;
      }
    }
  }

  const double now = ImGui::GetTime();

  // Fixed cameras ignore azimuth/elevation, so switch to the tumble camera.
  auto release_fixed_camera = [&] {
    if (camera.type == mjCAMERA_FIXED) {
      camera_index = SetCamera(model, &camera, kTumbleCameraIdx);
      mjv_defaultFreeCamera(model, &camera);
    }
  };

  // Dragging orbits the camera.
  const float drag_threshold = ImGui::GetIO().MouseDragThreshold;
  const bool dragged = ImGui::GetIO().MouseDragMaxDistanceSqr[0] > drag_threshold * drag_threshold;
  if (active && dragged) {
    const ImVec2 delta = ImGui::GetIO().MouseDelta;
    if (delta.x != 0.0f || delta.y != 0.0f) {
      release_fixed_camera();
      camera.azimuth -= delta.x * kDragDegPerPixel;
      camera.elevation = std::clamp(camera.elevation - delta.y * kDragDegPerPixel, -90.0, 90.0);
      animation.start_time = -1.0;  // A drag cancels the animation.
      changed = true;
    }
  }

  // Clicking an axis looks along it, or from the other side if it already does.
  if (released && !dragged && hot >= 0) {
    double f[3] = {0, 0, 0};  // The new forward direction.
    f[bubbles[hot].axis] = -bubbles[hot].sign;
    if (forward[0] * f[0] + forward[1] * f[1] + forward[2] * f[2] > 0.9999) {
      f[bubbles[hot].axis] = -f[bubbles[hot].axis];
    }
    release_fixed_camera();
    const double el = std::asin(std::clamp(f[2], -1.0, 1.0)) * 180.0 / mjPI;
    // Looking straight down (up), keep +Y pointing up the screen.
    const double az =
        std::abs(f[2]) > 0.5 ? (f[2] < 0 ? 90.0 : -90.0) : std::atan2(f[1], f[0]) * 180.0 / mjPI;
    animation = {.start_time = now,
                 .start_azimuth = camera.azimuth,
                 .start_elevation = camera.elevation,
                 .target_azimuth = az,
                 .target_elevation = el};
  }

  // Animate to the target, the short way around in azimuth.
  if (animation.start_time >= 0.0) {
    const double u = std::clamp((now - animation.start_time) / kAnimationSec, 0.0, 1.0);
    const double ease = u * u * (3.0 - 2.0 * u);  // Smoothstep.
    const double daz = std::remainder(animation.target_azimuth - animation.start_azimuth, 360.0);
    camera.azimuth = animation.start_azimuth + daz * ease;
    camera.elevation =
        animation.start_elevation + (animation.target_elevation - animation.start_elevation) * ease;
    if (u >= 1.0) {
      animation.start_time = -1.0;
    }
    changed = true;
  }

  // Draw back to front, over a faint disc while hovered.
  ImDrawList* dl = ImGui::GetWindowDrawList();
  if (hovered || active) {
    dl->AddCircleFilled(center, half_extent, ImGui::GetColorU32(ImGuiCol_Text, 0.12f), 48);
  }
  const ImU32 label_color = IM_COL32(20, 20, 20, 255);
  for (int i = 0; i < 6; ++i) {
    const Bubble& b = bubbles[i];
    const ImU32 color = kAxisColors[b.axis];
    const bool is_hot = (i == hot);
    if (b.sign > 0) {
      dl->AddLine(center, b.pos, color, 2.0f * scale);
      dl->AddCircleFilled(b.pos, bubble_radius, color, 24);
      const ImVec2 text = ImGui::CalcTextSize(kAxisLabels[b.axis]);
      dl->AddText(ImVec2(b.pos.x - text.x * 0.5f, b.pos.y - text.y * 0.5f), label_color,
                  kAxisLabels[b.axis]);
    } else {
      dl->AddCircleFilled(b.pos, bubble_radius, (color & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 80),
                          24);
      dl->AddCircle(b.pos, bubble_radius, color, 24, 1.5f * scale);
      if (is_hot) {
        const char* label = kNegativeAxisLabels[b.axis];
        const ImVec2 text = ImGui::CalcTextSize(label);
        dl->AddText(ImVec2(b.pos.x - text.x * 0.5f, b.pos.y - text.y * 0.5f),
                    ImGui::GetColorU32(ImGuiCol_Text), label);
      }
    }
    if (is_hot) {
      dl->AddCircle(b.pos, bubble_radius + 1.0f * scale, IM_COL32_WHITE, 24, 1.5f * scale);
    }
  }
  if (hot >= 0) {
    ImGui::SetTooltip("View from %s%s", bubbles[hot].sign > 0 ? "+" : "-",
                      kAxisLabels[bubbles[hot].axis]);
  }

  ImGui::End();
  return changed;
}

void SensorGui(const mjModel* model, const mjData* data) {
  if (model->nsensor == 0) {
    return;
  }

  ImPlot::PushStyleVar(ImPlotStyleVar_FitPadding, ImVec2(0.1f, 0.1f));
  if (ImPlot::BeginPlot("Sensors", ImVec2(-1, 0), ImPlotFlags_NoLegend | ImPlotFlags_NoMouseText)) {
    ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_None);

    ImPlot::SetupAxis(ImAxis_X1, "sensor", ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_NoLabel);
    ImPlot::SetupAxisLimits(ImAxis_X1, 0, 5, ImPlotCond_Once);

    ImPlot::SetupAxis(ImAxis_Y1, "value", ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_NoLabel);
    ImPlot::SetupAxisFormat(ImAxis_Y1, "%.1f");
    ImPlot::SetupAxisLimits(ImAxis_Y1, -100, 100, ImPlotCond_Once);
    ImPlot::SetupFinish();

    // The values to be plotted.
    std::vector<ImPlotPoint> sensor_values;

    // The x-value of the bar to be plotted. Multiple bars will belong to the
    // same sensor (i.e. the sensor_dim), but each group of bars will be appear
    // in sequence along the x-axis.
    float x_value = 0.f;

    // The index of the sensor being plotted, based on sensor_type.
    int sensor_index = 0;

    // Function that plots the current group of sensor bars.
    auto plot_lines = [](int sensor_idx, const ImPlotPoint* values, int count) {
      constexpr float bar_weight = 5.0f;
      std::string sensor_label = "Sensor " + std::to_string(sensor_idx);
      ImPlot::PlotLine(sensor_label.c_str(), &values->x, &values->y, count,
                       ImPlotSpec(ImPlotProp_Flags, ImPlotLineFlags_Segments, ImPlotProp_Stride,
                                  2 * sizeof(double), ImPlotProp_LineWeight, bar_weight));
    };

    for (int n = 0; n < model->nsensor; n++) {
      if (n > 0 && model->sensor_type[n] != model->sensor_type[n - 1]) {
        plot_lines(sensor_index, sensor_values.data(), sensor_values.size());
        sensor_values.clear();
        ++sensor_index;
      }

      const int adr = model->sensor_adr[n];
      const int dim = model->sensor_dim[n];
      const mjtNum cutoff = (model->sensor_cutoff[n] > 0 ? model->sensor_cutoff[n] : 1);
      for (int i = 0; i < dim; ++i) {
        sensor_values.push_back({x_value, 0});
        sensor_values.push_back({x_value, data->sensordata[adr + i] / cutoff});
        x_value += 1.f;
      }
    }

    // Ensure the last group of sensors is plotted.
    plot_lines(sensor_index, sensor_values.data(), sensor_values.size());
    ImPlot::EndPlot();
  }
  ImPlot::PopStyleVar();
}

void StateGui(const mjModel* model, mjData* data, std::vector<mjtNum>& state, int& state_sig,
              float min_width) {
  const float available_width = GetStableAvailWidth() - ImGui::GetTreeNodeToLabelSpacing();
  const int num_cols = std::clamp(static_cast<int>(std::floor(available_width / min_width)), 1, 4);
  const ImVec2 size = GetFlexElementSize(num_cols);

  ImGui::Unindent(0.5f * ImGui::GetTreeNodeToLabelSpacing());
  // State component names and tooltips.
  static constexpr const char* name_and_tooltip[mjNSTATE][2] = {
      {"TIME", "Time"},
      {"QPOS", "Position"},
      {"QVEL", "Velocity"},
      {"ACT", "Actuator activation"},
      {"HISTORY", "History buffers (control, sensor)"},
      {"WARMSTART", "Acceleration used for warmstart"},
      {"CTRL", "Control"},
      {"QFRC_APPLIED", "Applied generalized force"},
      {"XFRC_APPLIED", "Applied Cartesian force/torque"},
      {"EQ_ACTIVE", "Enable/disable constraints"},
      {"MOCAP_POS", "Positions of mocap bodies"},
      {"MOCAP_QUAT", "Orientations of mocap bodies"},
      {"USERDATA", "User data"},
      {"PLUGIN", "Plugin state"},
      {"PLASTIC", "Plastic state"},
  };
  static_assert(
      [] {
        for (const auto& row : name_and_tooltip) {
          if (row[0] == nullptr || row[1] == nullptr) return false;
        }
        return true;
      }(),
      "name_and_tooltip is missing a row for an mjtState component");
  static_assert(mjSTATE_INTEGRATION == (1 << mjNSTATE) - 1,
                "mjNSTATE does not match the number of mjtState components");

  int prev_state_sig = state_sig;

  // State component checkboxes.
  if (ImGui::BeginTable("##StateSignature", num_cols)) {
    for (int i = 0; i < mjNSTATE; ++i) {
      ImGui::TableNextColumn();
      bool checked = state_sig & (1 << i);
      ImGui::Checkbox(name_and_tooltip[i][0], &checked);
      if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", name_and_tooltip[i][1]);
      }
      state_sig = checked ? (state_sig | (1 << i)) : (state_sig & ~(1 << i));
    }
    ImGui::EndTable();
  }

  // Buttons to select commonly used state signatures.
  if (ImGui::BeginTable("##CommonSignatures", num_cols)) {
    ImGui::TableNextColumn();
    if (ImGui::Button("Physics", size)) {
      state_sig = (state_sig == mjSTATE_PHYSICS) ? 0 : mjSTATE_PHYSICS;
    }
    ImGui::TableNextColumn();
    if (ImGui::Button("Full Physics", size)) {
      state_sig = (state_sig == mjSTATE_FULLPHYSICS) ? 0 : mjSTATE_FULLPHYSICS;
    }
    ImGui::TableNextColumn();
    if (ImGui::Button("User", size)) {
      state_sig = (state_sig == mjSTATE_USER) ? 0 : mjSTATE_USER;
    }
    ImGui::TableNextColumn();
    if (ImGui::Button("Integration", size)) {
      state_sig = (state_sig == mjSTATE_INTEGRATION) ? 0 : mjSTATE_INTEGRATION;
    }
    ImGui::EndTable();
  }

  if (state_sig != prev_state_sig) {
    const int size = mj_stateSize(model, state_sig);
    state.resize(size);
  }

  if (state.empty()) {
    // The state size is 0, let the user know why.
    ImGui::Separator();
    ImGui::BeginDisabled();
    ImGui::TextWrapped(state_sig == 0 ? "No state components are selected."
                                      : "Selected state components do not exist in the model.");
    ImGui::EndDisabled();
  } else {
    mj_getState(model, data, state.data(), state_sig);
    bool changed = false;

    if (ImGui::BeginTable("State", 3,
                          ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersOuter |
                              ImGuiTableFlags_BordersV | ImGuiTableFlags_Resizable |
                              ImGuiTableFlags_ScrollY,
                          ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * 20))) {
      ImGui::TableSetupColumn("Index");
      ImGui::TableSetupColumn("Name");
      ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch);
      ImGui::TableSetupScrollFreeze(0, 1);
      ImGui::TableHeadersRow();

      ImGuiListClipper clipper;
      clipper.Begin(state.size());
      while (clipper.Step()) {
        int global = 0;
        for (int i = 0; i < mjNSTATE; ++i) {
          if (state_sig & (1 << i)) {
            for (int local = 0; local < mj_stateSize(model, (1 << i)); ++local, ++global) {
              if (global < clipper.DisplayStart) {
                continue;
              }
              if (global >= clipper.DisplayEnd) {
                break;
              }
              ImGui::TableNextRow();

              ImGui::TableNextColumn();
              ImGui::Text("%d", global);

              ImGui::TableNextColumn();
              ImGui::Text("%s[%d]", name_and_tooltip[i][0], local);

              ImGui::TableNextColumn();
              float value = state[global];
              ImGui::PushItemWidth(-std::numeric_limits<float>::min());
              ImGui::PushID(global);
              if (ImGui::DragFloat("##value", &value, 0.01f, 0, 0, "%.3f")) {
                changed = true;
              }
              ImGui::PopID();
              ImGui::PopItemWidth();
              state[global] = value;
            }
          }
        }
      }
      ImGui::EndTable();
    }

    if (changed) {
      mj_setState(model, data, state.data(), state_sig);
    }
  }

  ImGui::Indent(0.5f * ImGui::GetTreeNodeToLabelSpacing());
}

void WatchGui(const mjModel* model, const mjData* data, char* field_name, int field_len,
              int& field_index) {
  const float item_width = ImGui::GetWindowWidth() * .6f;
  ImGui::PushItemWidth(item_width);

  ImGui::InputText("Field", field_name, field_len);
  ImGui::InputInt("Index", &field_index);
  const mjtNum* value = static_cast<const mjtNum*>(GetValue(model, data, field_name, field_index));

  ScopedStyle style;
  style.Color(ImGuiCol_FrameBg, ImGui::GetStyle().Colors[ImGuiCol_WindowBg]);

  if (value) {
    char buf[100];
    int size = std::snprintf(buf, sizeof(buf), "%0.3f", *value);
    ImGui::InputText("Value", buf, size, ImGuiInputTextFlags_ReadOnly);
  } else {
    ImGui::BeginDisabled();
    style.Color(ImGuiCol_Text, ImColor(255, 0, 0, 255));
    char buf[] = "Invalid field/index!";
    ImGui::InputText("Value", buf, sizeof(buf), ImGuiInputTextFlags_ReadOnly);
    ImGui::EndDisabled();
  }

  ImGui::PopItemWidth();
}

void PhysicsGui(mjModel* model, mjSpec* spec, float min_width) {
  if (!model && !spec) {
    return;
  }

  const float available_width = GetStableAvailWidth() - ImGui::GetTreeNodeToLabelSpacing();
  const int num_cols = std::clamp(static_cast<int>(std::floor(available_width / min_width)), 1, 6);

  const float item_width = ImGui::GetWindowWidth() * .6f;
  ImGui::PushItemWidth(item_width);

  auto& opt = spec ? spec->option : model->opt;

  const char* opts0[] = {"Euler", "RK4", "implicit", "implicitfast", "discrete"};
  ImGui::Combo("Integrator", &opt.integrator, opts0, IM_ARRAYSIZE(opts0));

  const char* opts1[] = {"Pyramidal", "Elliptic"};
  ImGui::Combo("Cone", &opt.cone, opts1, IM_ARRAYSIZE(opts1));

  const char* opts2[] = {"Dense", "Sparse", "Auto"};
  ImGui::Combo("Jacobian", &opt.jacobian, opts2, IM_ARRAYSIZE(opts2));

  const char* opts3[] = {"PGS", "CG", "Newton"};
  ImGui::Combo("Solver", &opt.solver, opts3, IM_ARRAYSIZE(opts3));

  const char* opts_fricmix[] = {"Max", "Geometric", "Min"};
  ImGui::Combo("FricMix", &opt.fricmix, opts_fricmix, IM_ARRAYSIZE(opts_fricmix));

  const char* opts_solmix[] = {"Average", "Series"};
  ImGui::Combo("SolMix", &opt.solmix, opts_solmix, IM_ARRAYSIZE(opts_solmix));

  if (SectionHeader("Algorithmic Parameters", ImGuiTreeNodeFlags_DefaultOpen)) {
    ImGui_LogStepper("Timestep", &opt.timestep, {0, 1});
    ImGui_Input("Iterations", &opt.iterations, {0, 1000, 1, 10});
    ImGui_LogStepper("Tolerance", &opt.tolerance, {.min = 0.0, .max = 1.0, .zero_below = 1e-10});
    ImGui_Input("LS Iter", &opt.ls_iterations, {0, 100, 1, 0.1});
    ImGui_LogStepper("LS Tol", &opt.ls_tolerance, {.min = 0.0, .max = 0.1, .zero_below = 1e-4});
    ImGui_Input("Noslip Iter", &opt.noslip_iterations, {0, 1000, 1, 100});
    ImGui_LogStepper("Noslip Tol", &opt.noslip_tolerance,
                     {.min = 0.0, .max = 1.0, .zero_below = 1e-8});
    ImGui_Input("CCD Iter", &opt.ccd_iterations, {0, 1000, 1, 100});
    ImGui_LogStepper("CCD Tol", &opt.ccd_tolerance, {.min = 0.0, .max = 1.0, .zero_below = 1e-8});
    ImGui_LogStepper("Sleep Tol", &opt.sleep_tolerance,
                     {.min = 0.0, .max = 1.0, .zero_below = 1e-6});
    ImGui_Input("SDF Iter", &opt.sdf_iterations, {0, 3, 1, 1});
    ImGui::TreePop();
  }

  if (SectionHeader("Physical Parameters")) {
    // Viscous posing mode toggle: disables gravity and passive springs, adds
    // viscosity. All changes are directly visible in the parameters below.
    {
      constexpr mjtNum kPosingViscosity = 10;
      bool active = (opt.disableflags & mjDSBL_GRAVITY) && (opt.disableflags & mjDSBL_SPRING) &&
                    (opt.viscosity >= kPosingViscosity);
      if (ImGui_ButtonToggle("Viscous posing mode", &active)) {
        if (active) {
          opt.disableflags |= mjDSBL_GRAVITY;
          opt.disableflags |= mjDSBL_SPRING;
          opt.viscosity += kPosingViscosity;
        } else {
          opt.disableflags &= ~mjDSBL_GRAVITY;
          opt.disableflags &= ~mjDSBL_SPRING;
          opt.viscosity = std::max<mjtNum>(0, opt.viscosity - kPosingViscosity);
        }
      }
      ImGui::SetItemTooltip(
          "Disable gravity and passive springs,\n"
          "add viscosity for easier posing.");
    }
    ImGui::Spacing();

    ImGui_InputN("Gravity", opt.gravity, 3);
    ImGui_InputN("Wind", opt.wind, 3);
    ImGui_InputN("Magnetic", opt.magnetic, 3);
    ImGui_Input("Density", &opt.density, {.min = 0.0});
    ImGui_Input("Viscosity", &opt.viscosity, {.min = 0.0});
    ImGui_LogStepper("Imp Ratio", &opt.impratio, {.min = 0.0});
    ImGui::TreePop();
  };

  if (SectionHeader("Flags", ImGuiTreeNodeFlags_DefaultOpen)) {
    if (ImGui::BeginTable("##PhysicsFlagsTable", num_cols)) {
      const ImVec2 size = GetFlexElementSize(num_cols);
      for (int i = 0; i < mjNDISABLE; ++i) {
        ImGui::TableNextColumn();
        int flipped = ~opt.disableflags;
        ImGui_BitToggle(mjDISABLESTRING[i], &flipped, 1 << i, size);
        opt.disableflags = ~flipped;
      }
      for (int i = 0; i < mjNENABLE; ++i) {
        ImGui::TableNextColumn();
        ImGui_BitToggle(mjENABLESTRING[i], &opt.enableflags, 1 << i, size);
      }
      ImGui::EndTable();
    }
    ImGui::TreePop();
  }

  if (SectionHeader("Contact Override")) {
    ImGui_Input("Margin", &opt.o_margin, {.min = 0.0});
    ImGui_InputN("Sol Imp", opt.o_solimp, 5, {.format = "%0.3f"});
    ImGui_InputN("Sol Ref", opt.o_solref, 2, {.format = "%0.3f"});
    ImGui_InputN("Friction", opt.o_friction, 5, {.format = "%.3f"});
    ImGui::TreePop();
  }

  if (SectionHeader("Actuator Groups")) {
    if (ImGui::BeginTable("##ActuatorGroupsTable", num_cols)) {
      const ImVec2 size = GetFlexElementSize(num_cols);
      for (int i = 0; i < 6; ++i) {
        char label[64];
        std::snprintf(label, sizeof(label), "Act Group %d", i);
        ImGui::TableNextColumn();
        int flipped = ~opt.disableactuator;
        ImGui_BitToggle(label, &flipped, 1 << i, size);
        opt.disableactuator = ~flipped;
      }
      ImGui::EndTable();
    }
    ImGui::TreePop();
  }

  ImGui::PopItemWidth();

  if (spec && model) {
    model->opt = spec->option;
  }
}

void VisualizationGui(mjModel* model, mjvOption* vis_options, mjvCamera* camera, float min_width) {
  auto& vis = model->vis;
  auto& stat = model->stat;

  const float item_width = ImGui::GetWindowWidth() * .6f;
  ImGui::PushItemWidth(item_width);

  ImGui::SliderInt("Tree depth", &vis_options->bvh_depth, 0, 20);
  ImGui::SliderInt("Flex layer", &vis_options->flex_layer, 0, 10);

  const char* axes[] = {"X", "Y", "Z"};
  ImGui::Combo("SDF axis", &vis_options->sdf_axis, axes, IM_ARRAYSIZE(axes));
  ImGui::SliderFloat("SDF plane", &vis_options->sdf_position, 0.0f, 1.0f, "%.2f");
  ImGui::SliderFloat("SDF opacity", &vis_options->sdf_opacity, 0.0f, 1.0f, "%.2f");

  if (SectionHeader("Headlight")) {
    const char* opts[] = {"Off", "On", "Auto"};
    ImGui::Combo("Active", &vis.headlight.active, opts, IM_ARRAYSIZE(opts));
    ImGui::ColorEdit3("Ambient", vis.headlight.ambient);
    ImGui::ColorEdit3("Diffuse", vis.headlight.diffuse);
    ImGui::ColorEdit3("Specular", vis.headlight.specular);
    ImGui::TreePop();
  }
  if (SectionHeader("Free Camera")) {
    if (ImGui_SwitchToggle("Orthographic", &camera->orthographic)) {
      vis.global.orthographic = camera->orthographic;
    }
    if (camera->orthographic) {
      // In orthographic mode, FOV is the vertical view height (distance
      // between the top and bottom frustum planes, matching the perspective
      // view height at the lookat point). Editing it updates camera->distance
      // so vis.global.fovy stays in degrees when toggling back to perspective.
      const double half_tan = mju_tan(vis.global.fovy * mjPI / 360.0);
      double height = 2.0 * camera->distance * half_tan;
      const double min_height = 2.0 * 0.01 * stat.extent * half_tan;
      const double max_height = 2.0 * 100.0 * stat.extent * half_tan;
      if (ImGui_Input("FOV", &height, {.min = min_height, .max = max_height, .format = "%0.2f"}) &&
          half_tan > mjMINVAL) {
        camera->distance = height / (2.0 * half_tan);
      }
      ImGui::SetItemTooltip("%s", "Vertical view height in length units");
    } else {
      ImGui_Input("FOV", &vis.global.fovy, {.format = "%0.2f"});
      ImGui::SetItemTooltip("%s", "Vertical field of view in degrees");
    }
    ImGui_InputN("Center", stat.center, 3, {.format = "%0.2f"});
    ImGui_Input("Azimuth", &vis.global.azimuth, {.format = "%0.2f"});
    ImGui_Input("Elevation", &vis.global.elevation, {.format = "%0.2f"});
    if (ImGui::Button("Align")) {
      mjv_defaultFreeCamera(model, camera);
    }
    ImGui::TreePop();
  }
  if (SectionHeader("Global")) {
    ImGui_Input("Extent", &stat.extent);
    const char* opts[] = {"Box", "Ellipsoid"};
    ImGui::SliderInt("Inertia", &vis.global.ellipsoidinertia, 0, 1,
                     opts[vis.global.ellipsoidinertia]);
    ImGui_ButtonToggle("BVH active", &vis.global.bvactive);
    ImGui::TreePop();
  }
  if (SectionHeader("Quality")) {
    ImGui_LogStepper("Shadow size", &vis.quality.shadowsize, {.min = 8});
    ImGui_Input("Offsamples", &vis.quality.offsamples, {.min = 0});
    ImGui_Input("Slices", &vis.quality.numslices, {.min = 1});
    ImGui_Input("Stacks", &vis.quality.numstacks, {.min = 1});
    ImGui_Input("Quads", &vis.quality.numquads, {.min = 1});
    ImGui::TreePop();
  }
  if (SectionHeader("Mapping")) {
    ImGui::PushItemWidth(ImGui::GetWindowWidth() * 0.3f);
    ImGui_Input("Stiffness", &vis.map.stiffness);
    ImGui_Input("Rot stiffness", &vis.map.stiffnessrot);
    ImGui_Input("Force", &vis.map.force);
    ImGui_Input("Torque", &vis.map.torque);
    ImGui_Input("Alpha", &vis.map.alpha);
    ImGui_Input("Fog start", &vis.map.fogstart);
    ImGui_Input("Fog end", &vis.map.fogend);
    ImGui_Input("Z near", &vis.map.znear);
    ImGui_Input("Z far", &vis.map.zfar);
    ImGui_Input("Haze", &vis.map.haze);
    ImGui_Input("Shadow clip", &vis.map.shadowclip);
    ImGui_Input("Shadow scale", &vis.map.shadowscale);
    ImGui::PopItemWidth();
    ImGui::TreePop();
  }
  if (SectionHeader("Scale")) {
    ImGui::PushItemWidth(ImGui::GetWindowWidth() * 0.3f);
    ImGui_Input("All (meansize)", &stat.meansize, {.format = "%0.3f"});
    ImGui_Input("Force width", &vis.scale.forcewidth);
    ImGui_Input("Contact width", &vis.scale.contactwidth);
    ImGui_Input("Contact height", &vis.scale.contactheight);
    ImGui_Input("Connect", &vis.scale.connect);
    ImGui_Input("Com", &vis.scale.com);
    ImGui_Input("Camera", &vis.scale.camera);
    ImGui_Input("Light", &vis.scale.light);
    ImGui_Input("Select point", &vis.scale.selectpoint);
    ImGui_Input("Joint length", &vis.scale.jointlength);
    ImGui_Input("Joint width", &vis.scale.jointwidth);
    ImGui_Input("Actuator length", &vis.scale.actuatorlength);
    ImGui_Input("Actuator width", &vis.scale.actuatorwidth);
    ImGui_Input("Frame length", &vis.scale.framelength);
    ImGui_Input("Frame width", &vis.scale.framewidth);
    ImGui_Input("Constraint", &vis.scale.constraint);
    ImGui_Input("Slider-crank", &vis.scale.slidercrank);
    ImGui::PopItemWidth();
    ImGui::TreePop();
  }
  if (ImGui::TreeNodeEx("Colors")) {
    ImGui::ColorEdit4("Fog", vis.rgba.fog);
    ImGui::ColorEdit4("Haze", vis.rgba.haze);
    ImGui::ColorEdit4("Force", vis.rgba.force);
    ImGui::ColorEdit4("Inertia", vis.rgba.inertia);
    ImGui::ColorEdit4("Joint", vis.rgba.joint);
    ImGui::ColorEdit4("Actuator", vis.rgba.actuator);
    ImGui::ColorEdit4("Act. Negative", vis.rgba.actuatornegative);
    ImGui::ColorEdit4("Act. Positive", vis.rgba.actuatorpositive);
    ImGui::ColorEdit4("Center of Mass", vis.rgba.com);
    ImGui::ColorEdit4("Camera", vis.rgba.camera);
    ImGui::ColorEdit4("Light", vis.rgba.light);
    ImGui::ColorEdit4("Select Point", vis.rgba.selectpoint);
    ImGui::ColorEdit4("Auto Connect", vis.rgba.connect);
    ImGui::ColorEdit4("Contact Point", vis.rgba.contactpoint);
    ImGui::ColorEdit4("Contact Force", vis.rgba.contactforce);
    ImGui::ColorEdit4("Contact Friction", vis.rgba.contactfriction);
    ImGui::ColorEdit4("Contact Torque", vis.rgba.contacttorque);
    ImGui::ColorEdit4("Contact Gap", vis.rgba.contactgap);
    ImGui::ColorEdit4("Range Finder", vis.rgba.rangefinder);
    ImGui::ColorEdit4("Constraint", vis.rgba.constraint);
    ImGui::ColorEdit4("Slider Crank", vis.rgba.slidercrank);
    ImGui::ColorEdit4("Crank Broken", vis.rgba.crankbroken);
    ImGui::ColorEdit4("Frustum", vis.rgba.frustum);
    ImGui::ColorEdit4("Bounding Vol.", vis.rgba.bv);
    ImGui::ColorEdit4("BV Active", vis.rgba.bvactive);
    ImGui::TreePop();
  }

  ImGui::PopItemWidth();
}

void RenderingGui(const mjModel* model, mjvOption* vis_options, mjtByte* render_flags,
                  float min_width) {
  const float available_width = GetStableAvailWidth() - ImGui::GetTreeNodeToLabelSpacing();
  const int num_cols = std::clamp(static_cast<int>(std::floor(available_width / min_width)), 1, 6);

  if (vis_options) {
    if (ImGui::TreeNodeEx("Visualization Flags", ImGuiTreeNodeFlags_DefaultOpen)) {
      if (ImGui::BeginTable("##ModelElementsTable", num_cols)) {
        const ImVec2 size = GetFlexElementSize(num_cols);
        for (int i = 0; i < mjNVISFLAG; ++i) {
          ImGui::TableNextColumn();
          ImGui_ButtonToggle(mjVISSTRING[i][0], &vis_options->flags[i], size);
        }
        ImGui::EndTable();
      }
      ImGui::TreePop();
    }
  }

  if (render_flags) {
    if (ImGui::TreeNodeEx("Render Flags", ImGuiTreeNodeFlags_DefaultOpen)) {
      if (ImGui::BeginTable("##RenderFlagsTable", num_cols)) {
        const ImVec2 size = GetFlexElementSize(num_cols);
        for (int i = 0; i < mjNRNDFLAG; ++i) {
          ImGui::TableNextColumn();
          ImGui_ButtonToggle(mjRNDSTRING[i][0], &render_flags[i], size);
        }
        ImGui::EndTable();
      }
      ImGui::TreePop();
    }
  }
}

void RenderOptsGui(mjrfRenderOpts* render_opts, mjrDrawMode* draw_mode) {
  if (!render_opts || !draw_mode) {
    return;
  }

  const float item_width = ImGui::GetWindowWidth() * .6f;
  ImGui::PushItemWidth(item_width);

  ImGui_EnumCombo("Draw Mode", *draw_mode);

  ImGui_Checkbox("Post Processing", render_opts->post_processing);
  ImGui_EnumCombo<mjrWireframeMode>("Wireframe", render_opts->wireframe.mode);

  if (SectionHeader("Ambient Occlusion")) {
    auto& ao = render_opts->ambient_occlusion;
    ImGui_EnumCombo<mjrAmbientOcclusionType>("Type", ao.type);
    ImGui_Checkbox("SSCT", ao.ssct_enable);
    ImGui::SliderFloat("Strength", &ao.strength, 0.0f, 1.0f);
    ImGui_Input("Power", &ao.power, {.min = 0.0f});
    ImGui_EnumCombo<mjrQuality>("Quality", ao.quality);
    ImGui_EnumCombo<mjrQuality>("Low Pass", ao.low_pass_filter);
    ImGui_EnumCombo<mjrQuality>("Upsampling", ao.upsampling);
    ImGui::SliderFloat("Radius", &ao.radius, 0.0f, 10.0f);
    ImGui_Checkbox("Bent Normals", ao.bent_normals);
    ImGui_Input("Bilateral Threshold", &ao.bilateral_threshold, {.min = 0.0f});
    ImGui::TreePop();
  }

  if (SectionHeader("Antialiasing")) {
    auto& aa = render_opts->antialiasing;
    ImGui_Checkbox("FXAA", aa.fxaa_enable);
    ImGui_Checkbox("TSAA", aa.tsaa_enable);
    ImGui_Input("MSAA Samples", &aa.msaa_samples, {.min = 0, .max = 64});
    ImGui::TreePop();
  }

  if (SectionHeader("Bloom")) {
    auto& bloom = render_opts->bloom;
    ImGui_Checkbox("Enable", bloom.enable);
    ImGui_EnumCombo<mjrQuality>("Quality", bloom.quality);
    ImGui::SliderFloat("Strength", &bloom.strength, 0.0f, 1.0f);
    ImGui::SliderInt("Levels", &bloom.levels, 1, 11);
    ImGui_Checkbox("Lens Flare", bloom.lens_flare);
    ImGui_Checkbox("Starburst", bloom.starburst);
    ImGui::TreePop();
  }

  if (SectionHeader("Color Grading")) {
    auto& cg = render_opts->color_grading;
    ImGui_EnumCombo<mjrToneMapper>("Tone Mapper", cg.tone_mapper);
    ImGui_EnumCombo<mjrColorSpace>("Output Color Space", cg.output_color_space);
    ImGui_Input("Exposure", &cg.exposure);
    ImGui::SliderFloat("Night Adaptation", &cg.night_adaptation, 0.0f, 1.0f);
    ImGui::SliderFloat("Contrast", &cg.contrast, 0.0f, 2.0f);
    ImGui::SliderFloat("Vibrance", &cg.vibrance, 0.0f, 2.0f);
    ImGui::SliderFloat("Saturation", &cg.saturation, 0.0f, 2.0f);
    ImGui::SliderFloat("Temperature", &cg.temperature, -1.0f, 1.0f);
    ImGui::SliderFloat("Tint", &cg.tint, -1.0f, 1.0f);
    ImGui_InputN("Out Red", cg.out_red, 3);
    ImGui_InputN("Out Green", cg.out_green, 3);
    ImGui_InputN("Out Blue", cg.out_blue, 3);
    ImGui_InputN("Shadows", cg.shadows, 4);
    ImGui_InputN("Midtones", cg.midtones, 4);
    ImGui_InputN("Highlights", cg.highlights, 4);
    ImGui_InputN("Tonal Ranges", cg.tonal_ranges, 4);
    ImGui_InputN("Slope", cg.slope, 3);
    ImGui_InputN("Offset", cg.offset, 3);
    ImGui_InputN("Power", cg.power, 3);
    ImGui_InputN("Shadow Gamma", cg.shadow_gamma, 3);
    ImGui_InputN("Mid Point", cg.mid_point, 3);
    ImGui_InputN("Highlight Scale", cg.highlight_scale, 3);
    ImGui::TreePop();
  }

  if (SectionHeader("Depth of Field")) {
    auto& dof = render_opts->depth_of_field;
    ImGui_Checkbox("Enable", dof.enable);
    ImGui::SliderFloat("Blur Strength", &dof.blur_strength, 0.0f, 1.0f);
    ImGui_Input("Focus Distance", &dof.focus_distance, {.min = 0.0f});
    ImGui_Input("Aspect Ratio", &dof.aspect_ratio, {.min = 0.0f});
    ImGui_Input("Max Aperture", &dof.max_aperture_diameter, {.min = 0.0f});
    ImGui::TreePop();
  }

  if (SectionHeader("Dithering")) {
    auto& dithering = render_opts->dithering;
    ImGui_EnumCombo<mjrDitheringType>("Type", dithering.type);
    ImGui::TreePop();
  }

  if (SectionHeader("Fog")) {
    auto& fog = render_opts->fog;
    ImGui_Checkbox("Enable", fog.enable);
    ImGui::ColorEdit3("Color", fog.color);
    ImGui_Input("Density", &fog.density, {.min = 0.0f});
    ImGui::SliderFloat("Max Opacity", &fog.max_opacity, 0.0f, 1.0f);
    ImGui_Input("Distance", &fog.distance, {.min = 0.0f});
    ImGui_Input("Cutoff", &fog.cutoff, {.min = 0.0f});
    ImGui_Input("Height", &fog.height);
    ImGui_Input("Height Falloff", &fog.height_falloff, {.min = 0.0f});
    ImGui::TreePop();
  }

  if (SectionHeader("Haze")) {
    auto& haze = render_opts->haze;
    ImGui_Checkbox("Enable", haze.enable);
    ImGui::ColorEdit4("Color", haze.color);
    ImGui::SliderFloat("Ratio", &haze.ratio, 0.0f, 1.0f);
    ImGui_Input("Slices", &haze.slices, {.min = 3});
    ImGui::TreePop();
  }

  if (SectionHeader("Headlight")) {
    auto& headlight = render_opts->headlight;
    ImGui_Checkbox("Enable", headlight.enable);
    ImGui_Input("Strength", &headlight.intensity, {.min = 0.0f});
    ImGui::TreePop();
  }

  if (SectionHeader("Material")) {
    auto& material = render_opts->material;
    ImGui_EnumCombo<mjrColorSpace>("RGB Color Type", material.rgb_color_type);
    ImGui_Checkbox("Enable Textures", material.enable_textures);
    ImGui::TreePop();
  }

  if (SectionHeader("Reflection")) {
    auto& reflection = render_opts->reflection;
    ImGui_Checkbox("Enable", reflection.enable);
    ImGui::TreePop();
  }

  if (SectionHeader("Shadow")) {
    auto& shadow = render_opts->shadow;
    ImGui_EnumCombo<mjrShadowType>("Type", shadow.type);
    ImGui::TreePop();
  }

  if (SectionHeader("Skybox")) {
    auto& skybox = render_opts->skybox;
    ImGui_Checkbox("Enable", skybox.enable);
    ImGui::TreePop();
  }

  if (SectionHeader("Vignette")) {
    auto& vignette = render_opts->vignette;
    ImGui_Checkbox("Enable", vignette.enable);
    ImGui::ColorEdit4("Color", vignette.color);
    ImGui::SliderFloat("Mid Point", &vignette.mid_point, 0.0f, 1.0f);
    ImGui::SliderFloat("Roundness", &vignette.roundness, 0.0f, 1.0f);
    ImGui::SliderFloat("Feather", &vignette.feather, 0.0f, 1.0f);
    ImGui::TreePop();
  }

  ImGui::PopItemWidth();
}

void GroupsGui(const mjModel* model, mjvOption* vis_options, float min_width) {
  const float available_width = GetStableAvailWidth();
  // We limit the number of columns to 1, 2, 3, or 6 depending on how much
  // space the window has available.
  int num_cols = std::clamp(static_cast<int>(std::floor(available_width / min_width)), 1, 6);
  if (num_cols == 4 || num_cols == 5) {
    num_cols = 3;
  }

  auto GroupGui = [&](const char* name, mjtByte* group) {
    if (ImGui::TreeNodeEx(name, ImGuiTreeNodeFlags_DefaultOpen)) {
      char label[64];
      std::snprintf(label, sizeof(label), "##%s", name);
      if (ImGui::BeginTable(label, num_cols)) {
        const ImVec2 size = GetFlexElementSize(num_cols);
        for (int i = 0; i < 6; ++i) {
          ImGui::TableNextColumn();
          std::snprintf(label, sizeof(label), "%s %d", name, i);
          ImGui_ButtonToggle(label, &group[i], size);
        }

        ImGui::EndTable();
      }
      ImGui::TreePop();
    }
  };

  GroupGui("Geoms", vis_options->geomgroup);
  GroupGui("Sites", vis_options->sitegroup);
  GroupGui("Joints", vis_options->jointgroup);
  GroupGui("Tendons", vis_options->tendongroup);
  GroupGui("Actuators", vis_options->actuatorgroup);
  GroupGui("Flexes", vis_options->flexgroup);
  GroupGui("Skins", vis_options->skingroup);
}

void NoiseGui(StepControl* step_control) {
  float noise_scale, noise_rate;
  step_control->GetNoiseParameters(noise_scale, noise_rate);
  const float item_width = ImGui::GetWindowWidth() * .6f;
  ImGui::PushItemWidth(item_width);
  ImGui::SliderFloat("Noise scale", &noise_scale, 0, 1);
  ImGui::SliderFloat("Noise rate", &noise_rate, 0, 4);
  ImGui::PopItemWidth();
  step_control->SetNoiseParameters(noise_scale, noise_rate);
}

// Slider row with a clipped label and a right-aligned reset button; the
// button is disabled while the value is at its reset target. Returns true if
// the user changed the value via the slider or reset button.
static bool SliderRowWithReset(const char* name, mjtNum* value, mjtNum min, mjtNum max,
                               mjtNum reset) {
  const float btn = ImGui::GetFrameHeight();
  const float spacing = ImGui::GetStyle().ItemSpacing.x;
  const float usable_end = ImGui::GetWindowContentRegionMax().x - btn - spacing;
  const float usable = usable_end - ImGui::GetCursorPosX();
  ImGui::SetNextItemWidth(usable * 0.5f);
  char hidden[104];
  std::snprintf(hidden, sizeof(hidden), "##%s", name);
  bool changed = ImGui_Slider(hidden, value, min, max);
  ImGui::SameLine();
  const ImVec2 clip_min = ImGui::GetCursorScreenPos();
  const ImVec2 clip_max(ImGui::GetWindowPos().x + usable_end, clip_min.y + ImGui::GetFrameHeight());
  ImGui::PushClipRect(clip_min, clip_max, true);
  ImGui::TextUnformatted(name);
  ImGui::PopClipRect();
  ImGui::BeginDisabled(*value == reset);
  if (ImGui_ResetButton(name)) {
    *value = reset;
    changed = true;
  }
  ImGui::EndDisabled();
  return changed;
}

void JointsGui(const mjModel* model, const mjData* data, const mjvOption* vis_options) {
  char name[100];
  for (int i = 0; i < model->njnt; ++i) {
    if (model->jnt_type[i] != mjJNT_HINGE && model->jnt_type[i] != mjJNT_SLIDE) {
      continue;
    }
    const int group = std::clamp(model->jnt_group[i], 0, mjNGROUP - 1);
    if (!vis_options->jointgroup[group]) {
      continue;
    }

    const char* jnt_name = mj_id2name(model, mjOBJ_JOINT, i);
    if (jnt_name) {
      std::snprintf(name, sizeof(name), "%s", jnt_name);
    } else {
      std::snprintf(name, sizeof(name), "joint %d", i);
    }

    double min = -1.0;
    double max = 1.0;
    if (model->jnt_limited[i]) {
      min = model->jnt_range[2 * i + 0];
      max = model->jnt_range[2 * i + 1];
    } else if (model->jnt_type[i] == mjJNT_SLIDE) {
      min = -1.0;
      max = 1.0;
    } else {
      min = -3.1416;
      max = 3.1416;
    }

    const int data_adr = model->jnt_qposadr[i];
    SliderRowWithReset(name, &data->qpos[data_adr], min, max, model->qpos0[data_adr]);
  }
}

void ControlsGui(const mjModel* model, mjData* data, const mjvOption* vis_options) {
  if (ImGui::Button("Clear All")) {
    if (model->nu > 0 && (model->opt.enableflags & mjENBL_SLEEP)) {
      std::vector<mjtNum> prev_ctrl(data->ctrl, data->ctrl + model->nu);
      mj_resetCtrl(model, data);
      for (int i = 0; i < model->nactuator; ++i) {
        int uadr = model->actuator_ctrladr[i];
        int unum = model->actuator_ctrlnum[i];
        for (int k = 0; k < unum; ++k) {
          if (data->ctrl[uadr + k] != prev_ctrl[uadr + k]) {
            mj_wake(model, data, mjOBJ_ACTUATOR, i);
            break;
          }
        }
      }
    } else {
      mj_resetCtrl(model, data);
    }
  }

  char name[100];
  for (int i = 0; i < model->nactuator; i++) {
    int group = std::clamp(model->actuator_group[i], 0, mjNGROUP - 1);
    if (!vis_options->actuatorgroup[group]) {
      continue;
    }
    if (group >= 0 && group <= 30 && model->opt.disableactuator & (1 << group)) {
      continue;
    }

    // one slider per control; multi-input actuators suffix the input name
    const char* act_name = mj_id2name(model, mjOBJ_ACTUATOR, i);
    int ctrlnum = model->actuator_ctrlnum[i];
    for (int k = 0; k < ctrlnum; k++) {
      int j = model->actuator_ctrladr[i] + k;
      if (act_name && ctrlnum > 1) {
        const char* input_name = mj_actuatorInputName(model, i, k);
        if (input_name) {
          std::snprintf(name, sizeof(name), "%s/%s", act_name, input_name);
        } else {
          std::snprintf(name, sizeof(name), "%s/%d", act_name, k);
        }
      } else if (act_name) {
        std::snprintf(name, sizeof(name), "%s", act_name);
      } else {
        std::snprintf(name, sizeof(name), "control %d", j);
      }

      double min = -1.0;
      double max = 1.0;
      // a defined ctrlrange sets the slider range, even when ctrl is not
      // clamped
      if (model->actuator_ctrlrange[2 * j] < model->actuator_ctrlrange[2 * j + 1]) {
        min = model->actuator_ctrlrange[2 * j + 0];
        max = model->actuator_ctrlrange[2 * j + 1];
      }
      if (SliderRowWithReset(name, &data->ctrl[j], min, max, mju_clip(0.0, min, max))) {
        mj_wake(model, data, mjOBJ_ACTUATOR, i);
      }
    }
  }
}

static int GetPlotXLimit(const mjData* data) {
  int max_niter = 0;
  const int nisland0 = data->nefc ? mjMAX(1, mjMIN(data->nisland, mjNISLAND)) : 0;
  for (int k = 0; k < nisland0; k++) {
    max_niter = mjMAX(max_niter, data->solver_niter[k]);
  }
  return max_niter <= 10 ? 10 : ((max_niter + 59) / 60) * 60;
}

void ConvergenceGui(const mjModel* model, mjData* data, ImVec2 plot_size) {
  ScopedStyle style;
  style.Font(ScopedFont::kMono);

  int xlim = GetPlotXLimit(data);
  ImPlotFlags flags = ImPlot_SetupPlotFlags(plot_size) | ImPlotFlags_NoMouseText;
  if (ImPlot::BeginPlot("Convergence vs iter", plot_size, flags)) {
    ImPlot::SetupAxis(ImAxis_X1, "", ImPlotAxisFlags_AutoFit);
    ImPlot::SetupAxisLimits(ImAxis_X1, 0, xlim, ImPlotCond_Always);
    ImPlot::SetupAxisFormat(ImAxis_Y1, "%.0e");
    ImPlot::SetupAxisLimits(ImAxis_Y1, 1e-15, 1e0, ImPlotCond_Always);
    ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
    const double ticks[] = {1e-15, 1e-12, 1e-9, 1e-6, 1e-3, 1e0};
    ImPlot::SetupAxisTicks(ImAxis_Y1, ticks, 6);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast);
    ImPlot::SetupFinish();
    ImPlotSpec spec(ImPlotProp_LineWeight, 2.0f);

    const int nisland = data->nefc ? mjMAX(1, mjMIN(data->nisland, mjNISLAND)) : 0;
    for (int k = 0; k < nisland; k++) {
      mjSolverStat* stats = data->solver + k * mjNSOLVER;
      const int npoints = mjMIN(mjMIN(data->solver_niter[k], mjNSOLVER), mjMAXLINEPNT);

      ImPlot::PlotLineG(
          "improvement",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = mju_max(mjMINVAL, stats[i].improvement);
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);

      if (model->opt.solver == mjSOL_PGS) {
        continue;
      }

      ImPlot::PlotLineG(
          "gradient",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = mju_max(mjMINVAL, stats[i].gradient);
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);

      ImPlot::PlotLineG(
          "lineslope",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = mju_max(mjMINVAL, stats[i].lineslope);
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);
    }

    ImPlot::EndPlot();
  }
}

void CountsGui(const mjModel* model, mjData* data, ImVec2 plot_size) {
  ScopedStyle style;
  style.Font(ScopedFont::kMono);

  int xlim = GetPlotXLimit(data);
  ImPlotFlags flags = ImPlot_SetupPlotFlags(plot_size) | ImPlotFlags_NoMouseText;
  if (ImPlot::BeginPlot("Counts vs iter", plot_size, flags)) {
    ImPlot::SetupAxis(ImAxis_X1, "", ImPlotAxisFlags_AutoFit);
    ImPlot::SetupAxisLimits(ImAxis_X1, 0, xlim, ImPlotCond_Always);
    ImPlot::SetupAxisFormat(ImAxis_Y1, "%.0f");
    ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 80, ImPlotCond_Always);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast);
    ImPlot::SetupFinish();
    ImPlotSpec spec(ImPlotProp_LineWeight, 2.0f);

    const int nisland = data->nefc ? mjMAX(1, mjMIN(data->nisland, mjNISLAND)) : 0;
    for (int k = 0; k < nisland; k++) {
      const int npoints = mjMIN(mjMIN(data->solver_niter[k], mjNSOLVER), mjMAXLINEPNT);

      mjSolverStat* stats = data->solver + k * mjNSOLVER;

      int nefc = nisland == 1 ? data->nefc : data->island_nefc[k];

      ImPlot::PlotLineG(
          "total",
          +[](int i, void* user_data) {
            const float x = static_cast<float>(i);
            const float y = *(static_cast<int*>(user_data));
            return ImPlotPoint{x, y};
          },
          &nefc, npoints, spec);

      ImPlot::PlotLineG(
          "active",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = stats[i].nactive;
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);

      ImPlot::PlotLineG(
          "changed",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = stats[i].nchange;
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);

      if (model->opt.solver == mjSOL_PGS) {
        continue;
      }

      ImPlot::PlotLineG(
          "evals",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = stats[i].neval;
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);

      if (model->opt.solver == mjSOL_CG) {
        continue;
      }

      ImPlot::PlotLineG(
          "updates",
          +[](int i, void* user_data) {
            const mjSolverStat* stats = static_cast<const mjSolverStat*>(user_data);
            const float x = static_cast<float>(i);
            const float y = stats[i].nupdate;
            return ImPlotPoint{x, y};
          },
          stats, npoints, spec);
    }

    ImPlot::EndPlot();
  }
}

void InfoGui(const mjModel* model, const mjData* data, bool paused, float fps, float gpu_ms,
             const mjTimerStat* timer_prev) {
  const int num_islands = std::clamp(data->nisland, 1, mjNISLAND);

  // compute solver error (maximum over islands)
  mjtNum solver_err = 0;
  int solver_iter = 0;
  for (int i = 0; i < num_islands; i++) {
    solver_iter += data->solver_niter[i];

    mjtNum solerr_i = 0;
    if (data->solver_niter[i]) {
      const int ind = mjMIN(data->solver_niter[i], mjNSOLVER) - 1;
      const mjSolverStat* stat = data->solver + i * mjNSOLVER + ind;
      solerr_i = mju_min(stat->improvement, stat->gradient);
      if (solerr_i == 0) {
        solerr_i = mju_max(stat->improvement, stat->gradient);
      }
    }
    solver_err = mju_max(solver_err, solerr_i);
  }
  solver_err = mju_log10(mju_max(mjMINVAL, solver_err));

  auto type = paused ? mjTIMER_FORWARD : mjTIMER_STEP;
  mjtNum duration = data->timer[type].duration;
  int number = data->timer[type].number;
  if (timer_prev) {
    duration -= timer_prev[type].duration;
    number -= timer_prev[type].number;
  }
  auto cpu = duration / mjMAX(1, number);
  auto mempct = 100 * data->maxuse_arena / (double)(data->narena);
  auto memlimit = mju_writeNumBytes(data->narena);

  ImGui::Columns(2);
  ImGui::SetColumnWidth(0, ImGui::GetWindowWidth() * 0.4f);
  ImGui::SetColumnWidth(1, ImGui::GetWindowWidth() * 0.6f);

  ImGui::Text("Time");
  ImGui::Text("Size");
  ImGui::Text("CPU");
  ImGui::Text("Solver");
  ImGui::Text("FPS");
  ImGui::Text("GPU");
  ImGui::Text("Memory");
  if (model->opt.enableflags & mjENBL_ENERGY) {
    ImGui::Text("Energy");
  }
  if (model->opt.enableflags & mjENBL_FWDINV) {
    ImGui::Text("FwdInv");
  }
  if (!(model->opt.disableflags & mjDSBL_ISLAND)) {
    ImGui::Text("Islands");
  }

  ImGui::NextColumn();
  ImGui::Text("%-9.3f", data->time);
  ImGui::Text("%d (%d con)", data->nefc, data->ncon);
  ImGui::Text("%.3f", cpu);
  ImGui::Text("%.1f (%d it)", solver_err, solver_iter);
  ImGui::Text("%0.1f", fps);
  ImGui::Text("%.2f ms", gpu_ms);
  ImGui::Text("%.1f%% of %s", mempct, memlimit);
  if (model->opt.enableflags & mjENBL_ENERGY) {
    ImGui::Text("%.3f", data->energy[0] + data->energy[1]);
  }
  if (model->opt.enableflags & mjENBL_FWDINV) {
    ImGui::Text("%.1f %.1f", mju_log10(mju_max(mjMINVAL, data->solver_fwdinv[0])),
                mju_log10(mju_max(mjMINVAL, data->solver_fwdinv[1])));
  }
  if (!(model->opt.disableflags & mjDSBL_ISLAND)) {
    ImGui::Text("%d", data->nisland);
  }
  ImGui::Columns();
}

void ProfilerGui(const mjModel* model, mjData* data, SimProfiler* profiler, bool show_iter) {
  ImVec2 avail = ImGui::GetContentRegionAvail();
  const float pad = ImGui::GetStyle().ItemSpacing.x;
  const float aspect = avail.y > 0 ? avail.x / avail.y : 1.0f;

  ImVec2 plot_size;
  int cols;

  int current_col = 0;
  auto advance = [&]() {
    current_col++;
    if (current_col < cols) {
      ImGui::SameLine();
    } else {
      current_col = 0;
    }
  };

  if (!show_iter) {
    if (aspect < 0.8f) {
      plot_size.x = avail.x;
      plot_size.y = (avail.y - pad) * 0.5f;
      cols = 1;
    } else {
      plot_size.x = (avail.x - pad) * 0.5f;
      plot_size.y = avail.y;
      cols = 2;
    }
    profiler->DimensionsGraph(plot_size);
    advance();
    profiler->CpuTimeGraph(plot_size);
  } else {
    if (aspect < 0.8f) {
      plot_size.x = avail.x;
      plot_size.y = (avail.y - pad * 3.0f) * 0.25f;
      cols = 1;
    } else if (aspect < 1.8f) {
      plot_size.x = (avail.x - pad) * 0.5f;
      plot_size.y = (avail.y - pad) * 0.5f;
      cols = 2;
    } else {
      plot_size.x = (avail.x - pad * 3.0f) * 0.25f;
      plot_size.y = avail.y;
      cols = 4;
    }

    if (cols == 2) {
      // In 2x2 layout, vertically stack charts with the same x-axis.
      CountsGui(model, data, plot_size);
      advance();
      profiler->DimensionsGraph(plot_size);
      advance();
      ConvergenceGui(model, data, plot_size);
      advance();
      profiler->CpuTimeGraph(plot_size);
    } else {
      CountsGui(model, data, plot_size);
      advance();
      ConvergenceGui(model, data, plot_size);
      advance();
      profiler->DimensionsGraph(plot_size);
      advance();
      profiler->CpuTimeGraph(plot_size);
    }
  }
}

}  // namespace mujoco::studio
