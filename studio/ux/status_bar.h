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

// Shared Dear ImGui helpers for Studio's bottom status bar, used in native C++
// Studio, Python NativeViewer, and Python WebViewer.
//
// Architecture
// ------------
// Every viewer builds Studio's status items inside one Dear ImGui window named
// "StatusBar" along the bottom of the viewer. Multiple callers (Studio and
// plugins) can open and append to the left or right side of "StatusBar" within
// the same frame via BeginStatusBarWindow() / EndStatusBarWindow(), similarly
// to ImGui::BeginMainMenuBar(). Docked panels stay above the bar by passing
// the bar's height to ConfigureDockingLayout().
//
// 1. Native viewers (C++ Studio and Python NativeViewer):
//    The "StatusBar" window IS the whole bottom bar. Calling
//    BeginStatusBarWindow(align, nullptr) places an opaque, bordered
//    "StatusBar" window across the entire bottom strip (0, H - bar_h, W,
//    bar_h):
//
//      y = H - bar_h +--------------------------------------------------------+
//                    | "StatusBar" (full-width opaque window, left / right)   |
//      y = H         +--------------------------------------------------------+
//
// 2. Web viewer (controller):
//    The bottom bar mixes browser-local controls with server-side ImGui widgets
//    streamed over /ui in the middle. A single full-width local window would
//    capture mouse input across the whole strip and keep clicks from reaching
//    the remote status bar, so the browser splits the bar into three local
//    windows around an input-free middle opening (`status_bar_window`):
//
//      y = H - bar_h +-------------------------------------------------------+
//                    | ##RoleBarBg (opaque backdrop + border, NoInputs)      |
//                    |+----------------+-------------------+----------------+|
//                    || ##RoleBarLeft  | "StatusBar"       | ##RoleBarRight ||
//                    || (local,        | (remote via /ui,  | (local,        ||
//                    ||  NoBackground) |  NoBackground)    |  NoBackground) ||
//                    |+----------------+-------------------+----------------+|
//      y = H         +-------------------------------------------------------+
//                     <-- local GUI --><-status_bar_window-><-- local GUI -->
//
//    - Input routing: ##RoleBarBg sets NoInputs, while ##RoleBarLeft and
//      ##RoleBarRight capture mouse events locally. Hovering or clicking inside
//      `status_bar_window` leaves local WantCaptureMouse false, so the browser
//      forwards input and the `status_bar_window` rect (x, y, w, h) over /ui.
//    - Server layout: BeginStatusBarWindow(align, &status_bar_window) opens
//      the same "StatusBar" window, but transparent and borderless inside that
//      rectangle (inset by the 1 px top/bottom border of ##RoleBarBg), with a
//      leading dot separator before the first left-aligned item.
//    - Clipping and compositing: The UI codec tags "StatusBar" with
//      kFlagStatusBar and remote popups/tooltips with kFlagOverlay. The browser
//      clips regular remote windows above the bar, clips kFlagStatusBar to the
//      current `status_bar_window` (dropping it when width <= 0 so resizes
//      never spill onto local clusters), leaves kFlagOverlay unclipped, and
//      composites draw lists back-to-front:
//        1. 3D scene labels
//        2. ##RoleBarBg (opaque bar backdrop)
//        3. Regular remote windows and embedded remote "StatusBar"
//        4. Local bar clusters (##RoleBarLeft, ##RoleBarRight, or ##RoleBar)
//        5. Remote overlays (popups and tooltips from Studio or "StatusBar")
//        6. Local overlays (local combo popups, toasts, disconnect notices)
//    - Fallback: When spectating, downloading, or too narrow to fit both
//      clusters plus a gap, the browser draws one regular ##RoleBar window and
//      reports `status_bar_window` width 0, so BeginStatusBarWindow() returns
//      false without opening "StatusBar" while docking still reserves the bar's
//      height.
//
// Why an embedded ImGui window instead of a status-item data API?
// ---------------------------------------------------------------
// An alternative is to model status bar items as structured data (text, tone,
// tooltip, click callback) collected via a dedicated event, serialized to the
// browser, and drawn locally inside ##RoleBar. That avoids splitting the local
// bar into three windows, but forces every status bar item through a custom,
// fixed schema and a separate event/callback path. Streaming "StatusBar" as a
// regular remote ImGui window inside `status_bar_window` lets Studio and
// plugins write plain Dear ImGui code with any widget (text, buttons, combos,
// progress bars, tooltips, popups) in their normal GUI builder, with no
// separate API for adding items to the status bar.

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

// Shared layout constants kept in sync between BeginStatusBarWindow() and the
// web viewer's local role bar so embedded remote widgets align with local ones.
inline constexpr float kStatusBarBorder = 1.0f;
inline constexpr ImVec2 kStatusBarEmbeddedFramePadding(6.0f, 2.0f);

// Returns the DPI- and font-scaled height of Studio's native status bar in
// logical pixels.
float StatusBarHeight();

// Draws the dot separator between status bar items on the current line.
void StatusBarSeparator();

// Returns the scaled horizontal width of StatusBarSeparator() in logical
// pixels.
float StatusBarSeparatorWidth();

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
