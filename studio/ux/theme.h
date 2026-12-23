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

#ifndef MUJOCO_STUDIO_UX_THEME_H_
#define MUJOCO_STUDIO_UX_THEME_H_

// The Studio ImGui themes. Kept apart from gui.h so that a client that only
// needs to look like Studio (the web viewer's browser-side UI) can depend on
// this without pulling in the full GUI library.

#include <optional>
#include <string_view>

#include <imgui.h>
#include <mujoco/mujoco.h>

namespace mujoco::studio {

// Standard default UX themes for MuJoCo applications.
// Explicit values are persisted in Studio INI files ([Studio][UX] theme=); do
// not renumber or reuse them.
enum class GuiTheme {
  kLight = 0,
  kDark = 1,
  kClassic = 2,
};

// Updates the ImGui internal style state to match the requested theme. Sizes
// are derived from the current style's FontScaleDpi, so set that first.
void SetupTheme(GuiTheme theme);

// "Light", "Dark" or "Classic".
const char* ThemeName(GuiTheme theme);

// Lowercase key for storage and wire protocols: "light", "dark" or "classic".
const char* ThemeKey(GuiTheme theme);

// Parses a lowercase theme key, or std::nullopt if unrecognized.
std::optional<GuiTheme> ParseTheme(std::string_view key);

// Returns the linearized sRGB (WCAG) relative luminance of `color` in [0, 1].
float RelativeLuminance(const ImVec4& color);

// Returns true when the active ImGui style has a light window background
// (relative luminance > 0.214, matching 50% sRGB gray). Returns false if no
// ImGui context is current.
bool HasLightBackground();

// Returns the themed text color for a MuJoCo log level. Debug and info read
// directly from the active ImGui style (ImGuiCol_TextDisabled / ImGuiCol_Text);
// warnings and errors adapt to the active theme's window background luminance
// because Dear ImGui has no dedicated warning or error color slot.
ImVec4 LogLevelColor(mjtLogLevel level);

// Theme-adapted foreground and interactive background colors for a quiet
// tinted action button (keeping the default resting ImGuiCol_Button fill).
struct ButtonColors {
  ImVec4 text;
  ImVec4 hover;
  ImVec4 active;
};

// Returns theme-adapted colors for a quiet green positive action button.
ButtonColors PositiveButtonColors();

// Returns theme-adapted colors for a quiet red destructive action button.
ButtonColors DestructiveButtonColors();
}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_UX_THEME_H_
