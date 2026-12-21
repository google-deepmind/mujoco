// Copyright 2026 DeepMind Technologies Limited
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

#include "studio/ux/status_bar.h"

#include <algorithm>
#include <cmath>

#include <imgui.h>
#include <imgui_internal.h>  // ImHashStr

namespace mujoco::studio {
namespace {

// Number of style vars pushed by BeginStatusBarWindow() and popped by
// EndStatusBarWindow(). Both native and embedded modes push the same count.
constexpr int kStatusBarStyleVarCount = 5;

// Keys for per-frame layout state stored in the "StatusBar" window's
// ImGuiStorage, hashed once via ImHashStr so they do not depend on the active
// ID stack or collide with widget IDs.
struct StorageKeys {
  ImGuiID last_frame = ImHashStr("StatusBar::LastFrame");
  ImGuiID left_cursor_x = ImHashStr("StatusBar::LeftCursorX");
  ImGuiID right_cursor_x = ImHashStr("StatusBar::RightCursorX");
  ImGuiID prev_right_width = ImHashStr("StatusBar::PrevRightWidth");
  ImGuiID cur_right_width = ImHashStr("StatusBar::CurRightWidth");
  ImGuiID active_align = ImHashStr("StatusBar::ActiveAlign");
};

const StorageKeys& GetStorageKeys() {
  static const StorageKeys kKeys;
  return kKeys;
}

float BarScale() {
  if (ImGui::GetCurrentContext() == nullptr) {
    return 1.0f;
  }
  const ImGuiViewport* vp = ImGui::GetMainViewport();
  const float dpi = vp != nullptr && vp->DpiScale > 0.0f ? vp->DpiScale : 1.0f;
  return dpi * ImGui::GetIO().FontGlobalScale;
}

constexpr float kSeparatorGap = 6.0f;
constexpr char kSeparatorText[] = "\xC2\xB7";

void DrawSeparator(bool leading) {
  const float gap = kSeparatorGap * BarScale();
  if (leading) {
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + gap);
  } else {
    ImGui::SameLine(0.0f, gap);
  }
  ImGui::AlignTextToFramePadding();
  ImGui::TextDisabled("%s", kSeparatorText);
  ImGui::SameLine(0.0f, gap);
}

}  // namespace

float StatusBarHeight() { return std::floor(kStatusBarHeight * BarScale()); }

void StatusBarSeparator() { DrawSeparator(/*leading=*/false); }

float StatusBarSeparatorWidth() {
  return 2.0f * kSeparatorGap * BarScale() + ImGui::CalcTextSize(kSeparatorText).x;
}

bool BeginStatusBarWindow(StatusBarAlignment align, const ImVec4* status_bar_window) {
  const bool embedded = status_bar_window != nullptr;
  if (embedded && (status_bar_window->z <= 0.0f || status_bar_window->w <= 0.0f)) {
    return false;
  }

  const float scale = BarScale();

  // Push FramePadding first so GetFrameHeight() reflects the bar's padding.
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                      ImVec2((embedded ? kStatusBarEmbeddedFramePadding.x : 8.0f) * scale,
                             kStatusBarEmbeddedFramePadding.y * scale));
  const float bar_h = embedded ? status_bar_window->w : StatusBarHeight();
  const float vpad = std::floor(
      std::max(0.0f, (bar_h - 2.0f * kStatusBarBorder - ImGui::GetFrameHeight()) * 0.5f));
  if (embedded) {
    ImGui::SetNextWindowPos(ImVec2(status_bar_window->x, status_bar_window->y + kStatusBarBorder),
                            ImGuiCond_Always);
    ImGui::SetNextWindowSize(
        ImVec2(status_bar_window->z, std::max(1.0f, bar_h - 2.0f * kStatusBarBorder)),
        ImGuiCond_Always);
  } else {
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(vp->Pos.x, vp->Pos.y + vp->Size.y - bar_h), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(vp->Size.x, bar_h), ImGuiCond_Always);
  }
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, embedded ? 0.0f : kStatusBarBorder);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(embedded ? 0.0f : 8.0f * scale, vpad));

  constexpr ImGuiWindowFlags kBaseFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove |
                                          ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoScrollbar |
                                          ImGuiWindowFlags_NoDocking;
  constexpr ImGuiWindowFlags kEmbeddedFlags =
      kBaseFlags | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoSavedSettings |
      ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoBackground;

  if (!ImGui::Begin("StatusBar", nullptr, embedded ? kEmbeddedFlags : kBaseFlags)) {
    ImGui::End();
    ImGui::PopStyleVar(kStatusBarStyleVarCount);
    return false;
  }

  ImGuiStorage* storage = ImGui::GetStateStorage();
  const StorageKeys& keys = GetStorageKeys();
  const int frame = ImGui::GetFrameCount();
  if (storage->GetInt(keys.last_frame, -1) != frame) {
    storage->SetInt(keys.last_frame, frame);
    storage->SetFloat(keys.prev_right_width, storage->GetFloat(keys.cur_right_width, 0.0f));
    storage->SetFloat(keys.cur_right_width, 0.0f);
    storage->SetFloat(keys.left_cursor_x, -1.0f);
    storage->SetFloat(keys.right_cursor_x, -1.0f);
  }

  const ImVec2 start_pos = ImGui::GetCursorStartPos();
  const float content_min_x = start_pos.x;
  const float content_y = start_pos.y;
  const float content_max_x = std::max(content_min_x, ImGui::GetWindowWidth() - start_pos.x);
  const float prev_right_width = storage->GetFloat(keys.prev_right_width, 0.0f);

  float cursor_x = content_min_x;
  bool draw_separator = false;
  if (align == StatusBarAlignment::kLeft) {
    const float prev_x = storage->GetFloat(keys.left_cursor_x, -1.0f);
    if (prev_x < 0.0f) {
      cursor_x = content_min_x;
      draw_separator = embedded;
    } else {
      cursor_x = prev_x;
      draw_separator = true;
    }
    const float right_reserve = prev_right_width > 0.0f ? prev_right_width + 6.0f * scale : 0.0f;
    const ImVec2 win_pos = ImGui::GetWindowPos();
    const float clip_max_x =
        std::max(win_pos.x + content_min_x, win_pos.x + content_max_x - right_reserve);
    ImGui::PushClipRect(ImVec2(win_pos.x + content_min_x, win_pos.y),
                        ImVec2(clip_max_x, win_pos.y + ImGui::GetWindowHeight()),
                        /*intersect_with_current_clip_rect=*/true);
  } else {
    const float prev_x = storage->GetFloat(keys.right_cursor_x, -1.0f);
    if (prev_x < 0.0f) {
      cursor_x = std::max(content_min_x, content_max_x - prev_right_width);
    } else {
      cursor_x = prev_x;
      draw_separator = true;
    }
  }

  storage->SetInt(keys.active_align, static_cast<int>(align));

  ImGui::SetCursorPos(ImVec2(cursor_x, content_y));
  ImGui::BeginGroup();
  if (draw_separator) {
    DrawSeparator(/*leading=*/true);
  }
  ImGui::AlignTextToFramePadding();
  return true;
}

void EndStatusBarWindow() {
  ImGui::EndGroup();

  ImGuiStorage* storage = ImGui::GetStateStorage();
  const StorageKeys& keys = GetStorageKeys();
  const float end_x = std::max(0.0f, ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x);
  const auto align = static_cast<StatusBarAlignment>(
      storage->GetInt(keys.active_align, static_cast<int>(StatusBarAlignment::kLeft)));
  if (align == StatusBarAlignment::kLeft) {
    storage->SetFloat(keys.left_cursor_x, end_x);
    ImGui::PopClipRect();
  } else {
    const float start_x = ImGui::GetCursorStartPos().x;
    const float content_max_x = std::max(start_x, ImGui::GetWindowWidth() - start_x);
    const float right_start_x =
        std::max(start_x, content_max_x - storage->GetFloat(keys.prev_right_width, 0.0f));
    storage->SetFloat(keys.right_cursor_x, end_x);
    storage->SetFloat(keys.cur_right_width, std::max(0.0f, end_x - right_start_x));
  }
  ImGui::End();
  ImGui::PopStyleVar(kStatusBarStyleVarCount);
}

}  // namespace mujoco::studio
