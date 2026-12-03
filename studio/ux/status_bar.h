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

// Shared Dear ImGui helpers for Studio's bottom status bar.
//
// Architecture
// ------------
// Studio builds its status items inside one Dear ImGui window named
// "StatusBar" along the bottom of the viewer. Multiple callers (Studio and
// plugins) can open and append to the left or right side of "StatusBar" within
// the same frame via BeginStatusBarWindow() / EndStatusBarWindow(), similarly
// to ImGui::BeginMainMenuBar(). Docked panels stay above the bar by passing
// the bar's height to ConfigureDockingLayout().
//
// - Native mode (BeginStatusBarWindow(align, nullptr)):
//   The "StatusBar" window IS the whole bottom bar, placed opaque and bordered
//   across the entire bottom strip (0, H - bar_h, W, bar_h):
//
//     y = H - bar_h +--------------------------------------------------------+
//                   | "StatusBar" (full-width opaque window, left / right)   |
//     y = H         +--------------------------------------------------------+
//
// - Embedded mode (BeginStatusBarWindow(align, &status_bar_window)):
//   Opens the same "StatusBar" window, but transparent and borderless inside
//   an explicit (x, y, width, height) rectangle (inset by 1 px top and bottom
//   so a host bar's border stays visible), with a leading dot separator before
//   the first left-aligned item.

#ifndef MUJOCO_STUDIO_UX_STATUS_BAR_H_
#define MUJOCO_STUDIO_UX_STATUS_BAR_H_

#include <imgui.h>

namespace mujoco::studio {

// Which side of the status bar a BeginStatusBarWindow() section appends to.
enum class StatusBarAlignment {
  kLeft = 0,
  kRight = 1,
};

// Height of Studio's status bar (and of the web viewer's role bar, which
// hosts it) in logical pixels, before DPI and font scaling.
inline constexpr float kStatusBarHeight = 32.0f;

// Returns the DPI- and font-scaled height of Studio's native status bar in
// logical pixels.
float StatusBarHeight();

// Draws the dot separator between status bar items on the current line.
void StatusBarSeparator();

// Opens (or appends to) the "StatusBar" window on the requested side. Can be
// called multiple times per frame; each call continues horizontally after
// earlier items on the same side with a dot separator and clips left-side items
// before right-side items. Only call this when emitting at least one widget.
//
// When `status_bar_window` is non-null with positive width and height
// (embedded inside the web viewer's browser bar), places a transparent
// borderless window at that rectangle (x, y, width, height in logical pixels)
// and inserts a leading dot before the first left-side item. When
// `status_bar_window` is non-null with non-positive width or height, returns
// false without opening the window. When null, places Studio's full-width
// opaque bottom status bar.
//
// Returns true if open; call EndStatusBarWindow() if and only if this returns
// true.
bool BeginStatusBarWindow(StatusBarAlignment align = StatusBarAlignment::kLeft,
                          const ImVec4* status_bar_window = nullptr);

// Closes a status bar section opened by BeginStatusBarWindow().
void EndStatusBarWindow();

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_UX_STATUS_BAR_H_
