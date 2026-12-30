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

#include "studio/ux/ini_settings.h"

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <ios>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include <imgui.h>
#include <imgui_internal.h>
#include <mujoco/mujoco.h>
#include "studio/ux/theme.h"

namespace mujoco::studio {
namespace {

constexpr std::string_view kSectionPrefix = "[Studio][";
constexpr char kWindowState[] = "WindowStateStorage";

// Get() treats larger numbers as malformed, so that callers can cast its result to int.
constexpr double kMaxNumber = 1e9;

// Replaces a leading "~" with HOME, or with USERPROFILE on Windows.
std::string ExpandHome(const std::string& path) {
  if (path != "~" && !path.starts_with("~/") && !path.starts_with("~\\")) return path;
  const char* home = std::getenv("HOME");
  if (home == nullptr || *home == '\0') home = std::getenv("USERPROFILE");
  if (home == nullptr || *home == '\0') home = ".";
  return home + path.substr(1);
}

// Returns the text of an INI file, or "" if `path` is empty or the file is missing or blank.
std::string ReadIniFile(const std::string& path) {
  if (path.empty()) return "";
  std::ifstream file(ExpandHome(path), std::ios::binary);
  std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  return text.find_first_not_of(" \t\r\n") == std::string::npos ? "" : text;
}

}  // namespace

IniSettings::IniSettings(Config config) : config_(std::move(config)) {}

bool IniSettings::Load() {
  sections_.clear();
  if (ImGui::GetCurrentContext() != nullptr) ImGui::ClearIniSettings();

  // Read the user file, falling back to the read-only default when missing or blank.
  std::string text = ReadIniFile(config_.ini_path);
  if (text.empty() && !config_.default_ini_path.empty()) {
    text = ReadIniFile(config_.default_ini_path);
    if (text.empty()) {
      mju_warning("default_ini_path '%s' is missing or empty; using the built-in layout.",
                  config_.default_ini_path.c_str());
    }
  }
  if (text.empty()) return false;

  // Keep the Studio sections. Dear ImGui parses its own sections below and skips these.
  std::map<std::string, std::string>* section = nullptr;
  std::istringstream lines(text);
  for (std::string line; std::getline(lines, line);) {
    line.erase(line.find_last_not_of(" \t\r") + 1);
    if (line.starts_with(kSectionPrefix) && line.ends_with(']')) {
      const size_t name_size = line.size() - kSectionPrefix.size() - 1;
      section = &sections_[line.substr(kSectionPrefix.size(), name_size)];
    } else if (line.starts_with('[') && line.ends_with(']')) {
      section = nullptr;
    } else if (const size_t eq = line.find('='); section != nullptr && eq != std::string::npos) {
      (*section)[line.substr(0, eq)] = line.substr(eq + 1);
    }
  }
  if (ImGui::GetCurrentContext() != nullptr) {
    ImGui::LoadIniSettingsFromMemory(text.data(), text.size());
  }
  return true;
}

void IniSettings::Save() {
  if (config_.ini_path.empty()) return;
  ImGuiContext* context = ImGui::GetCurrentContext();
  std::string text = context != nullptr ? ImGui::SaveIniSettingsToMemory() : "";

  // Window state that is still pending belongs to windows that were not opened in this session.
  // Keep it, and add the state of the open windows. Merge into a copy: sections_ must hold only
  // pending state, or a stale value could later be applied over a newer one.
  auto sections = sections_;
  if (context != nullptr) {
    for (const ImGuiWindow* window : context->Windows) {
      if (window->Flags & ImGuiWindowFlags_NoSavedSettings) continue;
      for (const ImGuiStoragePair& pair : window->StateStorage.Data) {
        char id[16];
        std::snprintf(id, sizeof(id), "/%08X", pair.key);
        sections[kWindowState][window->Name + std::string(id)] = std::to_string(pair.val_i);
      }
    }
  }

  // Append every non-empty [Studio][*] section in sorted order.
  for (const auto& [name, values] : sections) {
    if (values.empty()) continue;
    text += "\n" + std::string(kSectionPrefix) + name + "]\n";
    for (const auto& [key, value] : values) text += key + "=" + value + "\n";
  }

  // Write the combined INI text to disk.
  const std::string path = ExpandHome(config_.ini_path);
  std::ofstream file(path, std::ios::binary);
  file << text;
  file.close();
  if (!file) mju_warning("Could not write INI settings to '%s'.", path.c_str());
}

bool IniSettings::Reset() {
  if (!config_.ini_path.empty()) {
    const std::string path = ExpandHome(config_.ini_path);
    if (std::remove(path.c_str()) != 0 && errno != ENOENT) {
      mju_warning("Could not remove INI settings '%s': %s.", path.c_str(), std::strerror(errno));
    }
  }
  // Load() resets what Dear ImGui saves. Collapsing-header state and FirstUseEver allow flags live
  // in the open windows; re-enable FirstUseEver before Load() so windows absent from any fallback
  // INI accept their initial placement again, while windows present in the fallback clear it.
  ImGuiContext* context = ImGui::GetCurrentContext();
  if (context != nullptr) {
    for (ImGuiWindow* window : context->Windows) {
      if (window->Flags & ImGuiWindowFlags_NoSavedSettings) continue;
      window->StateStorage.Clear();
      window->SetWindowPosAllowFlags |= ImGuiCond_FirstUseEver;
      window->SetWindowSizeAllowFlags |= ImGuiCond_FirstUseEver;
      window->SetWindowCollapsedAllowFlags |= ImGuiCond_FirstUseEver;
      window->SetWindowDockAllowFlags |= ImGuiCond_FirstUseEver;
    }
  }
  const bool loaded = Load();
  if (context != nullptr) {
    context->IO.WantSaveIniSettings = false;
    context->SettingsDirtyTimer = 0.0f;
  }
  return loaded;
}

void IniSettings::ApplyWindowStateStorage() {
  const auto section = sections_.find(kWindowState);
  if (section == sections_.end() || ImGui::GetCurrentContext() == nullptr) return;
  std::erase_if(section->second, [](const auto& entry) {
    const auto& [key, value] = entry;
    // The key is "<window name>/<hex id>". Child windows are named "<parent>/<child>_<id>", so the
    // id follows the last '/'.
    const size_t slash = key.rfind('/');
    if (slash == std::string::npos) return true;  // Not a key that Save() writes.
    ImGuiWindow* window = ImGui::FindWindowByName(key.substr(0, slash).c_str());
    if (window == nullptr) return false;  // Not submitted yet. Try again next frame.

    // Windows that opt out of saved settings may keep other state in their storage.
    if (!(window->Flags & ImGuiWindowFlags_NoSavedSettings)) {
      ImGuiID id = 0;
      const char* id_end = key.data() + key.size();
      const auto [ptr, ec] = std::from_chars(key.data() + slash + 1, id_end, id, 16);
      if (ec == std::errc{} && ptr == id_end) {
        window->StateStorage.SetInt(id, value != "0");
      }
    }
    return true;
  });
}

double IniSettings::Get(const std::string& section, const std::string& key, double def) const {
  const auto values = sections_.find(section);
  if (values == sections_.end()) return def;
  const auto value = values->second.find(key);
  if (value == values->second.end()) return def;
  const char* text = value->second.c_str();
  char* end = nullptr;
  const double number = std::strtod(text, &end);
  if (end != text && *end == '\0' && std::abs(number) <= kMaxNumber) return number;
  mju_warning("Ignoring INI value [Studio][%s] %s=%s: expected a number.", section.c_str(),
              key.c_str(), text);
  return def;
}

void IniSettings::Set(const std::string& section, const std::string& key, double value) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.9g", value);
  sections_[section][key] = text;
}

GuiTheme IniSettings::GetTheme(GuiTheme def) const {
  const double value = Get("UX", "theme", static_cast<int>(def));
  const int raw = static_cast<int>(value);
  if (raw == value) {
    const auto theme = static_cast<GuiTheme>(raw);
    switch (theme) {  // No default, so adding a GuiTheme warns at compile time.
      case GuiTheme::kLight:
      case GuiTheme::kDark:
      case GuiTheme::kClassic:
        return theme;
    }
  }
  mju_warning("Ignoring INI value [Studio][UX] theme=%g: expected 0, 1 or 2.", value);
  return def;
}

void IniSettings::SetTheme(GuiTheme theme) { Set("UX", "theme", static_cast<int>(theme)); }

}  // namespace mujoco::studio
