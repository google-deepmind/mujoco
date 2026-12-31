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

#ifndef MUJOCO_STUDIO_UX_INI_SETTINGS_H_
#define MUJOCO_STUDIO_UX_INI_SETTINGS_H_

#include <map>
#include <string>
#include <string_view>

#include "studio/ux/theme.h"

namespace mujoco::studio {

// Default user settings file. A leading "~" stands for the home directory.
inline constexpr std::string_view kDefaultIniPath = "~/.mujoco_studio.ini";

// Settings that C++ Studio and Python studio_app keep in one INI file: the Dear ImGui layout,
// followed by `[Studio][<section>]` blocks of `key=number` lines. Each app keeps the sections and
// keys that only the other one uses.
class IniSettings {
 public:
  struct Config {
    // File the settings are saved to. A leading "~" stands for the home directory. An empty path
    // disables reading and writing it.
    std::string ini_path = std::string(kDefaultIniPath);
    // Read-only fallback, such as a layout shared by a team, loaded when `ini_path` is empty,
    // missing or blank. A leading "~" stands for the home directory.
    std::string default_ini_path;
  };

  explicit IniSettings(Config config);

  // Replaces the settings held here, and Dear ImGui's if it has a context, with those in the INI
  // file. Returns false if there was nothing to load.
  bool Load();

  // Writes Dear ImGui's settings and every section to `ini_path`.
  void Save();

  // Deletes `ini_path`, clears the state of open windows and calls Load().
  bool Reset();

  // Restores collapsing-header state, which Dear ImGui does not save. A window can only take its
  // state once it has been submitted, so call this every frame after submitting windows and
  // before saving.
  void ApplyWindowStateStorage();

  // Returns the number stored as `key` in `[Studio][<section>]`, or `def` if there is none. Warns
  // and returns `def` if the value is not a finite number in [-1e9, 1e9] (so callers can safely
  // cast it to int).
  double Get(const std::string& section, const std::string& key, double def) const;
  void Set(const std::string& section, const std::string& key, double value);

  // The `theme` key of `[Studio][UX]`. Warns and returns `def` if it is not a known theme.
  GuiTheme GetTheme(GuiTheme def) const;
  void SetTheme(GuiTheme theme);

 private:
  Config config_;
  // Section name, such as "UX", to its keys and values. Sorted so that saved files are stable.
  // "WindowStateStorage" entries are keyed "<window name>/<hex id>" and stay only until their
  // window is first submitted.
  std::map<std::string, std::map<std::string, std::string>> sections_;
};

}  // namespace mujoco::studio

#endif  // MUJOCO_STUDIO_UX_INI_SETTINGS_H_
