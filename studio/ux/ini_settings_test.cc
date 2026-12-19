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

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "testing/base/public/gunit.h"
#include <imgui.h>
#include <imgui_internal.h>
#include <mujoco/mujoco.h>
#include "studio/ux/gui.h"
#include "studio/ux/theme.h"

namespace mujoco::studio {
namespace {

class ScopedImGuiContext {
 public:
  ScopedImGuiContext() : ctx_(ImGui::CreateContext()) {
    ImGui::SetCurrentContext(ctx_);
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1280.0f, 720.0f);
    io.DeltaTime = 1.0f / 60.0f;
    io.IniFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.ConfigErrorRecoveryEnableAssert = true;
    io.ConfigErrorRecoveryEnableDebugLog = true;
    unsigned char* pixels = nullptr;
    int width = 0;
    int height = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
  }
  ~ScopedImGuiContext() { ImGui::DestroyContext(ctx_); }

  ScopedImGuiContext(const ScopedImGuiContext&) = delete;
  ScopedImGuiContext& operator=(const ScopedImGuiContext&) = delete;

 private:
  ImGuiContext* ctx_;
};

class ScopedWarningCapture {
 public:
  ScopedWarningCapture() : prev_(mju_user_warning) {
    active_ = &warnings_;
    mju_user_warning = [](const char* msg) {
      if (active_) active_->emplace_back(msg);
    };
  }
  ~ScopedWarningCapture() {
    mju_user_warning = prev_;
    active_ = nullptr;
  }

  ScopedWarningCapture(const ScopedWarningCapture&) = delete;
  ScopedWarningCapture& operator=(const ScopedWarningCapture&) = delete;

  const std::vector<std::string>& warnings() const { return warnings_; }

 private:
  static inline std::vector<std::string>* active_ = nullptr;
  void (*prev_)(const char*);
  std::vector<std::string> warnings_;
};

std::string ReadFile(const std::string& path) {
  std::ifstream file(path);
  return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}

void WriteFile(const std::string& path, const std::string& text) {
  std::ofstream file(path);
  file.write(text.data(), text.size());
}

std::string TempPath(const std::string& filename) {
  return std::string(::testing::TempDir()) + "/" + filename;
}

TEST(IniSettingsTest, TildeExpansionUsesHomeForDefaultAndExplicitPaths) {
  const char* prev_home = std::getenv("HOME");
  struct RestoreHome {
    bool had_value;
    std::string value;
    ~RestoreHome() {
      if (had_value) {
        setenv("HOME", value.c_str(), /*overwrite=*/1);
      } else {
        unsetenv("HOME");
      }
    }
  } restore_home{prev_home != nullptr, prev_home != nullptr ? prev_home : ""};
  setenv("HOME", ::testing::TempDir().c_str(), /*overwrite=*/1);
  const std::string default_file = TempPath(".mujoco_studio.ini");
  std::remove(default_file.c_str());
  WriteFile(TempPath("tilde_default.ini"), "[Studio][UX]\ntheme=2\n");

  // Default Config uses "~/.mujoco_studio.ini" and expands "~/" on default_ini_path.
  IniSettings settings({.default_ini_path = "~/tilde_default.ini"});
  EXPECT_TRUE(settings.Load());
  EXPECT_EQ(settings.GetTheme(GuiTheme::kLight), GuiTheme::kClassic);

  settings.SetTheme(GuiTheme::kDark);
  settings.Save();
  EXPECT_TRUE(std::ifstream(default_file).is_open());

  IniSettings reloaded({});
  EXPECT_TRUE(reloaded.Load());
  EXPECT_EQ(reloaded.GetTheme(GuiTheme::kLight), GuiTheme::kDark);

  std::remove(default_file.c_str());
}

TEST(IniSettingsTest, TildeExpansionFallsBackToUserProfileAndCurrentDir) {
  struct ScopedEnv {
    const char* name;
    bool had_value;
    std::string value;
    explicit ScopedEnv(const char* n) : name(n) {
      const char* prev = std::getenv(name);
      had_value = prev != nullptr;
      if (had_value) value = prev;
    }
    ~ScopedEnv() {
      if (had_value) {
        setenv(name, value.c_str(), /*overwrite=*/1);
      } else {
        unsetenv(name);
      }
    }
  };
  struct ScopedCurrentPath {
    std::filesystem::path prev = std::filesystem::current_path();
    ~ScopedCurrentPath() { std::filesystem::current_path(prev); }
  };

  ScopedEnv restore_home("HOME");
  ScopedEnv restore_userprofile("USERPROFILE");
  ScopedCurrentPath restore_cwd;

  const std::filesystem::path base = std::filesystem::path(::testing::TempDir());
  const std::filesystem::path profile_dir = base / "ini_test_userprofile";
  const std::filesystem::path cwd_dir = base / "ini_test_cwd";
  std::filesystem::create_directories(profile_dir);
  std::filesystem::create_directories(cwd_dir);
  WriteFile((profile_dir / "settings.ini").string(), "[Studio][UX]\ntheme=1\n");
  WriteFile((cwd_dir / "settings.ini").string(), "[Studio][UX]\ntheme=2\n");

  // Unset or empty HOME falls back to USERPROFILE.
  unsetenv("HOME");
  setenv("USERPROFILE", profile_dir.c_str(), /*overwrite=*/1);
  {
    IniSettings settings({.ini_path = "~/settings.ini"});
    EXPECT_TRUE(settings.Load());
    EXPECT_EQ(settings.GetTheme(GuiTheme::kLight), GuiTheme::kDark);
  }
  setenv("HOME", "", /*overwrite=*/1);
  {
    IniSettings settings({.ini_path = "~/settings.ini"});
    EXPECT_TRUE(settings.Load());
    EXPECT_EQ(settings.GetTheme(GuiTheme::kLight), GuiTheme::kDark);
  }

  // With both HOME and USERPROFILE unset, "~" falls back to ".".
  unsetenv("HOME");
  unsetenv("USERPROFILE");
  std::filesystem::current_path(cwd_dir);
  {
    IniSettings settings({.ini_path = "~/settings.ini"});
    EXPECT_TRUE(settings.Load());
    EXPECT_EQ(settings.GetTheme(GuiTheme::kLight), GuiTheme::kClassic);
  }
}

TEST(IniSettingsTest, EmptyIniPathDisablesDiskIoAndStillResetsInMemory) {
  ScopedImGuiContext ctx;
  ScopedWarningCapture capture;
  IniSettings settings({.ini_path = ""});
  EXPECT_FALSE(settings.Load());
  EXPECT_TRUE(capture.warnings().empty());
  EXPECT_EQ(settings.GetTheme(GuiTheme::kDark), GuiTheme::kDark);

  ImGui::NewFrame();
  ConfigureDockingLayout(/*show_toolbar=*/false);
  const ImGuiID root_id = ImGui::GetID("Root");
  ImGui::SetNextWindowPos(ImVec2(250.0f, 180.0f), ImGuiCond_FirstUseEver);
  ImGui::Begin("FloatingPanel");
  ImGui::GetStateStorage()->SetInt(ImGui::GetID("Section"), 1);
  ImGui::End();
  ImGui::EndFrame();

  // Save with empty ini_path is a no-op and must not crash or touch disk.
  settings.SetTheme(GuiTheme::kDark);
  settings.Save();

  // Reset clears live ImGui nodes, window settings, and StateStorage.
  EXPECT_FALSE(settings.Reset());
  EXPECT_TRUE(capture.warnings().empty());
  EXPECT_EQ(ImGui::DockBuilderGetNode(root_id), nullptr);
  ImGuiWindow* win = ImGui::FindWindowByName("FloatingPanel");
  ASSERT_NE(win, nullptr);
  EXPECT_EQ(win->StateStorage.GetInt(win->GetID("Section"), 0), 0);
  EXPECT_NE(win->SetWindowDockAllowFlags & ImGuiCond_FirstUseEver, 0);

  // FirstUseEver placement applies again on the next frame for existing windows.
  ImGui::NewFrame();
  ImGui::SetNextWindowPos(ImVec2(100.0f, 90.0f), ImGuiCond_FirstUseEver);
  ImGui::Begin("FloatingPanel");
  ImGui::End();
  ImGui::EndFrame();
  EXPECT_FLOAT_EQ(win->Pos.x, 100.0f);
  EXPECT_FLOAT_EQ(win->Pos.y, 90.0f);
}

TEST(IniSettingsTest, DefaultIniFallbackUserOverrideAndResetRoundTrip) {
  const std::string team_ini = TempPath("ini_test_team_default.ini");
  const std::string user_ini = TempPath("ini_test_user.ini");
  std::remove(team_ini.c_str());
  std::remove(user_ini.c_str());

  // Author creates team_ini with DARK theme, plugin active flag, collapsing
  // header state, extra [Studio][Custom] section, and a saved window position.
  {
    ScopedImGuiContext ctx;
    IniSettings author({.ini_path = team_ini});
    author.SetTheme(GuiTheme::kDark);
    author.Set("UX", "font_scale", 1.25);
    author.Set("Plugins", "TeamPanel", true);
    author.Set("Plugins", "HiddenPanel", false);

    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(320.0f, 140.0f), ImGuiCond_Always);
    ImGui::Begin("TeamPanel");
    ImGui::GetStateStorage()->SetInt(ImGui::GetID("HeaderA"), 1);
    ImGui::End();
    ImGui::EndFrame();

    author.Save();
  }
  WriteFile(team_ini, ReadFile(team_ini) + "\n[Studio][Custom]\nfoo=bar\n");
  const std::string team_bytes = ReadFile(team_ini);

  // Fresh user (no user_ini) inherits team_ini and preserves extra sections
  // when saving to user_ini without modifying team_ini.
  {
    ScopedImGuiContext ctx;
    IniSettings user({.ini_path = user_ini, .default_ini_path = team_ini});
    EXPECT_TRUE(user.Load());
    EXPECT_EQ(user.GetTheme(GuiTheme::kLight), GuiTheme::kDark);
    EXPECT_EQ(user.Get("UX", "font_scale", 0), 1.25);
    EXPECT_EQ(user.Get("Plugins", "TeamPanel", -1), 1);
    EXPECT_EQ(user.Get("Plugins", "HiddenPanel", -1), 0);
    EXPECT_EQ(user.Get("Plugins", "UnknownPanel", -1), -1);

    ImGui::NewFrame();
    ImGui::Begin("TeamPanel");
    ImGui::End();
    user.ApplyWindowStateStorage();
    ImGuiWindow* win = ImGui::FindWindowByName("TeamPanel");
    ASSERT_NE(win, nullptr);
    EXPECT_FLOAT_EQ(win->Pos.x, 320.0f);
    EXPECT_FLOAT_EQ(win->Pos.y, 140.0f);
    EXPECT_EQ(win->StateStorage.GetInt(win->GetID("HeaderA"), 0), 1);
    ImGui::EndFrame();

    // User switches theme to LIGHT, closes TeamPanel, and saves to user_ini.
    user.SetTheme(GuiTheme::kLight);
    user.Set("Plugins", "TeamPanel", false);
    user.Save();
  }

  EXPECT_EQ(ReadFile(team_ini), team_bytes);
  EXPECT_TRUE(std::ifstream(user_ini).is_open());

  // Returning user loads user_ini, and extra sections from team_ini survived
  // the first save.
  {
    ScopedImGuiContext ctx;
    IniSettings user({.ini_path = user_ini, .default_ini_path = team_ini});
    EXPECT_TRUE(user.Load());
    EXPECT_EQ(user.GetTheme(GuiTheme::kDark), GuiTheme::kLight);
    EXPECT_EQ(user.Get("UX", "font_scale", 0), 1.25);
    EXPECT_EQ(user.Get("Plugins", "TeamPanel", -1), 0);
    EXPECT_EQ(user.Get("Plugins", "HiddenPanel", -1), 0);
    EXPECT_NE(ReadFile(user_ini).find("[Studio][Custom]\nfoo=bar\n"), std::string::npos);

    // Mid-frame Reset() removes user_ini, clears live state and pending save
    // flags, and reloads team_ini cleanly without triggering Dear ImGui asserts.
    ImGui::NewFrame();
    ConfigureDockingLayout(/*show_toolbar=*/false);
    ImGui::GetIO().WantSaveIniSettings = true;
    ImGui::GetCurrentContext()->SettingsDirtyTimer = 5.0f;
    EXPECT_TRUE(user.Reset());
    EXPECT_FALSE(ImGui::GetIO().WantSaveIniSettings);
    EXPECT_FLOAT_EQ(ImGui::GetCurrentContext()->SettingsDirtyTimer, 0.0f);
    EXPECT_FALSE(std::ifstream(user_ini).is_open());
    EXPECT_EQ(user.GetTheme(GuiTheme::kLight), GuiTheme::kDark);
    EXPECT_EQ(user.Get("Plugins", "TeamPanel", -1), 1);
    ImGui::EndFrame();

    // Next frame rebuilds dock layout cleanly from team_ini.
    ImGui::NewFrame();
    ConfigureDockingLayout(/*show_toolbar=*/false);
    ImGui::Begin("TeamPanel");
    ImGui::End();
    user.ApplyWindowStateStorage();
    ImGuiWindow* win = ImGui::FindWindowByName("TeamPanel");
    ASSERT_NE(win, nullptr);
    EXPECT_EQ(win->StateStorage.GetInt(win->GetID("HeaderA"), 0), 1);
    ImGui::EndFrame();
  }

  EXPECT_EQ(ReadFile(team_ini), team_bytes);

  // A whitespace-only user_ini ("\n\n") also falls back to team_ini.
  WriteFile(user_ini, "\n\n");
  {
    IniSettings user({.ini_path = user_ini, .default_ini_path = team_ini});
    EXPECT_TRUE(user.Load());
    EXPECT_EQ(user.GetTheme(GuiTheme::kLight), GuiTheme::kDark);
  }
}

TEST(IniSettingsTest, ReadOnlyPresetModeLoadsDefaultWithoutWritingDisk) {
  const std::string team_ini = TempPath("ini_test_readonly_team.ini");
  WriteFile(team_ini, "[Studio][UX]\ntheme=1\n");

  IniSettings preset({.ini_path = "", .default_ini_path = team_ini});
  EXPECT_TRUE(preset.Load());
  EXPECT_EQ(preset.GetTheme(GuiTheme::kLight), GuiTheme::kDark);

  preset.SetTheme(GuiTheme::kClassic);
  preset.Save();  // No-op when ini_path is empty.
  EXPECT_EQ(ReadFile(team_ini), "[Studio][UX]\ntheme=1\n");

  EXPECT_TRUE(preset.Reset());
  EXPECT_EQ(preset.GetTheme(GuiTheme::kLight), GuiTheme::kDark);
}

TEST(IniSettingsTest, MissingDefaultWriteFailureAndMalformedValuesWarn) {
  const std::string missing = TempPath("ini_test_does_not_exist.ini");
  std::remove(missing.c_str());

  {
    ScopedWarningCapture capture;
    IniSettings settings({.ini_path = "", .default_ini_path = missing});
    EXPECT_FALSE(settings.Load());
    ASSERT_EQ(capture.warnings().size(), 1u);
    EXPECT_NE(capture.warnings()[0].find(missing), std::string::npos);
  }

  {
    ScopedWarningCapture capture;
    const std::string bad_dir = TempPath("no_such_ini_dir/settings.ini");
    IniSettings settings({.ini_path = bad_dir});
    settings.SetTheme(GuiTheme::kDark);
    settings.Save();
    ASSERT_EQ(capture.warnings().size(), 1u);
    EXPECT_NE(capture.warnings()[0].find(bad_dir), std::string::npos);
  }

  {
    ScopedWarningCapture capture;
    const std::string malformed = TempPath("ini_test_malformed.ini");
    WriteFile(malformed,
              "[Studio][UX]\ntheme=99\nnthread=abc\nfont_scale=nan\nwindow_width=1e30\n"
              "[Studio][Plugins]\nMyPanel=maybe\nTrailingSpace=1 \r\n");
    IniSettings settings({.ini_path = malformed});
    EXPECT_TRUE(settings.Load());
    EXPECT_EQ(settings.GetTheme(GuiTheme::kLight), GuiTheme::kLight);
    EXPECT_EQ(settings.Get("UX", "nthread", 7), 7);
    EXPECT_EQ(settings.Get("UX", "font_scale", 1), 1);
    EXPECT_EQ(settings.Get("UX", "window_width", 640), 640);
    EXPECT_EQ(settings.Get("Plugins", "MyPanel", 1), 1);
    ASSERT_EQ(capture.warnings().size(), 5u);
    EXPECT_NE(capture.warnings()[0].find("theme=99"), std::string::npos);
    EXPECT_NE(capture.warnings()[1].find("nthread=abc"), std::string::npos);
    EXPECT_NE(capture.warnings()[4].find("MyPanel=maybe"), std::string::npos);

    // Trailing whitespace and a carriage return are not errors.
    EXPECT_EQ(settings.Get("Plugins", "TrailingSpace", 0), 1);
    EXPECT_EQ(capture.warnings().size(), 5u);
  }
}

TEST(IniSettingsTest, PendingWindowStateStorageSurvivesSaveForUnopenedWindows) {
  const std::string user_ini = TempPath("ini_test_pending_storage.ini");
  WriteFile(user_ini,
            "[Studio][WindowStateStorage]\n"
            "UnopenedWin/00001234=1\n"
            "OpenedWin/=1\n"
            "OpenedWin/FFFFFFFFFFFF=1\n");

  ScopedImGuiContext ctx;
  IniSettings settings({.ini_path = user_ini});
  EXPECT_TRUE(settings.Load());

  ImGui::NewFrame();
  ImGui::Begin("OpenedWin");
  ImGui::GetStateStorage()->SetInt(ImGui::GetID("OpenSec"), 1);
  ImGui::End();
  settings.ApplyWindowStateStorage();
  // Empty and overflowing hex IDs must not be written under ID 0.
  ImGuiWindow* opened = ImGui::FindWindowByName("OpenedWin");
  ASSERT_NE(opened, nullptr);
  EXPECT_EQ(opened->StateStorage.GetInt(0, -1), -1);
  ImGui::EndFrame();

  settings.Save();
  const std::string saved = ReadFile(user_ini);
  EXPECT_NE(saved.find("UnopenedWin/00001234=1"), std::string::npos);
  EXPECT_NE(saved.find("OpenedWin/"), std::string::npos);
}

}  // namespace
}  // namespace mujoco::studio
